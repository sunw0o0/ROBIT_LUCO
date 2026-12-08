#include "luco_monitor/nav_display.hpp"

#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/LinearMath/Transform.h>

#include <algorithm>
#include <cmath>

namespace
{
constexpr qint64 kTfStaleMs = 1000;
constexpr qint64 kPlanStaleMs = 2000;
constexpr qint64 kCloudStaleMs = 1500;

double yawOf(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

tf2::Transform toTf(const geometry_msgs::msg::Transform & t)
{
  return tf2::Transform(
    tf2::Quaternion(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w),
    tf2::Vector3(t.translation.x, t.translation.y, t.translation.z));
}
}  // namespace

NavDisplay::NavDisplay(rclcpp::Node::SharedPtr node, MapView * view)
: node_(std::move(node)), view_(view), tf_buffer_(node_->get_clock()),
  tf_listener_(tf_buffer_, node_, false)   // 콜백은 main의 spin_some에서 처리
{
  map_frame_ = node_->declare_parameter<std::string>("map_frame", "map");
  // 로봇 정면 = 카메라 쪽 (base_front, /front/plan: 로봇의 front_drive가 냄). Nav2는 라이다 쪽으로 달림
  base_frame_ = node_->declare_parameter<std::string>("base_frame", "base_front");
  lio_frame_ = node_->declare_parameter<std::string>("lio_frame", "lio_world");
  const auto map_topic = node_->declare_parameter<std::string>("map_topic", "/map");
  const auto plan_topic = node_->declare_parameter<std::string>("plan_topic", "/front/plan");
  const auto cloud_topic =
    node_->declare_parameter<std::string>("cloud_topic", "/fastlio2/body_cloud_nav");
  // 로봇 바닥 기준 이 높이의 점만 표시
  cloud_min_z_ = node_->declare_parameter<double>("cloud_min_z", 0.15);
  cloud_max_z_ = node_->declare_parameter<double>("cloud_max_z", 0.8);

  map_sub_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
    map_topic, rclcpp::QoS(1).reliable().transient_local(),
    [this](const nav_msgs::msg::OccupancyGrid & m) {onMap(m);});
  plan_sub_ = node_->create_subscription<nav_msgs::msg::Path>(
    plan_topic, rclcpp::QoS(1), [this](const nav_msgs::msg::Path & m) {onPlan(m);});
  if (!cloud_topic.empty()) {
    cloud_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
      cloud_topic, rclcpp::SensorDataQoS().keep_last(1),
      [this](const sensor_msgs::msg::PointCloud2 & m) {onCloud(m);});
  }
}

void NavDisplay::onMap(const nav_msgs::msg::OccupancyGrid & msg)
{
  const int w = static_cast<int>(msg.info.width);
  const int h = static_cast<int>(msg.info.height);
  if (w <= 0 || h <= 0 || msg.data.size() < static_cast<size_t>(w) * h) {
    return;
  }
  QImage image(w, h, QImage::Format_RGB32);
  for (int y = 0; y < h; ++y) {
    auto * line = reinterpret_cast<QRgb *>(image.scanLine(y));
    for (int x = 0; x < w; ++x) {
      const int v = msg.data[static_cast<size_t>(y) * w + x];
      const int g = v < 0 ? 0x70 : 255 - std::min(v, 100) * 255 / 100;   // 모름: 회색
      line[x] = qRgb(g, g, g);
    }
  }
  const auto & o = msg.info.origin;
  view_->setMap(image, msg.info.resolution, {o.position.x, o.position.y, yawOf(o.orientation)});
}

void NavDisplay::onPlan(const nav_msgs::msg::Path & msg)
{
  if (msg.poses.empty() || msg.header.frame_id != map_frame_) {
    return;
  }
  QPolygonF path;
  for (const auto & p : msg.poses) {
    path << QPointF(p.pose.position.x, p.pose.position.y);
  }
  const auto & g = msg.poses.back().pose;
  view_->setPath(path, {g.position.x, g.position.y, yawOf(g.orientation)});
  plan_age_.start();
}

void NavDisplay::onCloud(const sensor_msgs::msg::PointCloud2 & msg)
{
  std::string why;   // 받아 두지 않으면 TF가 없을 때마다 터미널에 경고가 찍힘
  if (!localized_ || !tf_buffer_.canTransform(map_frame_, base_frame_, tf2::TimePointZero, &why)) {
    return;
  }
  tf2::Transform cloud_tf;
  double floor_z = 0.0;
  try {
    const tf2::TimePoint stamp = tf2_ros::fromMsg(msg.header.stamp);
    const bool exact = tf_buffer_.canTransform(map_frame_, msg.header.frame_id, stamp, &why);
    cloud_tf = toTf(tf_buffer_.lookupTransform(
          map_frame_, msg.header.frame_id, exact ? stamp : tf2::TimePointZero).transform);
    floor_z = tf_buffer_.lookupTransform(
      map_frame_, base_frame_, tf2::TimePointZero).transform.translation.z;
  } catch (const tf2::TransformException &) {
    return;
  }
  QVector<QPointF> points;
  try {
    sensor_msgs::PointCloud2ConstIterator<float> it(msg, "x");
    for (; it != it.end(); ++it) {
      if (!std::isfinite(it[0]) || !std::isfinite(it[1]) || !std::isfinite(it[2])) {
        continue;
      }
      const tf2::Vector3 p = cloud_tf * tf2::Vector3(it[0], it[1], it[2]);
      const double z = p.z() - floor_z;
      if (z >= cloud_min_z_ && z <= cloud_max_z_) {
        points << QPointF(p.x(), p.y());
      }
    }
  } catch (const std::runtime_error &) {
    return;   // x 필드가 없는 점군
  }
  view_->setScan(points);
  cloud_age_.start();
}

// localizer는 시작 위치를 찾기 전에 map -> lio_world를 정확히 0으로 내보냄 -> 아직 위치를 모르는 상태
bool NavDisplay::stillAtIdentity() const
{
  std::string why;
  if (!tf_buffer_.canTransform(map_frame_, lio_frame_, tf2::TimePointZero, &why)) {
    return false;
  }
  const auto t = tf_buffer_.lookupTransform(map_frame_, lio_frame_, tf2::TimePointZero).transform;
  return std::abs(t.translation.x) < 1e-9 && std::abs(t.translation.y) < 1e-9 &&
         std::abs(t.rotation.z) < 1e-9;
}

void NavDisplay::update(bool nav_active)
{
  if (!nav_active && plan_age_.isValid() && plan_age_.elapsed() > kPlanStaleMs) {
    view_->clearPath();
    plan_age_.invalidate();
  }
  if (cloud_age_.isValid() && cloud_age_.elapsed() > kCloudStaleMs) {
    view_->setScan({});
    cloud_age_.invalidate();
  }

  localized_ = false;
  std::string why;
  try {
    if (!tf_buffer_.canTransform(map_frame_, base_frame_, tf2::TimePointZero, &why)) {
      view_->setRobot({}, MapView::RobotState::None);
      view_->setNotice("위치 정보 없음 (TF map → base)");
      return;
    }
    if (stillAtIdentity()) {
      view_->setRobot({}, MapView::RobotState::None);
      view_->setNotice("시작 위치 찾는 중");
      return;
    }
    const auto tf = tf_buffer_.lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
    const tf2::TimePoint stamp = tf2_ros::fromMsg(tf.header.stamp);
    if (stamp != last_tf_stamp_ || !tf_age_.isValid()) {
      last_tf_stamp_ = stamp;
      tf_age_.start();
    }
    localized_ = tf_age_.elapsed() < kTfStaleMs;
    const auto & t = tf.transform;
    view_->setRobot(
      {t.translation.x, t.translation.y, yawOf(t.rotation)},
      localized_ ? MapView::RobotState::Ok : MapView::RobotState::Stale);
    view_->setNotice(localized_ ? QString() : QString("위치 갱신 멈춤 (LIO / IMU 확인)"));
  } catch (const tf2::TransformException &) {
    view_->setNotice("위치 정보 없음 (TF)");
  }
}
