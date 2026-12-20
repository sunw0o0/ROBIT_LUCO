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
constexpr qint64 kCloudHoldMs = 5000;   // 3D 주행이 끝나도 이만큼은 유지 (목표 사이, 재시도 때 구독이 껐다 켜지는 것 방지)
constexpr qint64 kLaneStaleMs = 2000;

// a 기준 자세 b 를 바깥 좌표로 (SE(2) 곱)
MapView::Pose compose(const MapView::Pose & a, const MapView::Pose & b)
{
  const double c = std::cos(a.yaw), s = std::sin(a.yaw);
  return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, a.yaw + b.yaw};
}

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
  // 차선 지도 좌표. lucoCV lane_nav 기본이 lio_world (FAST-LIO) 라서 같게 (2026-12-21). 휠 odom 이면 odom
  odom_frame_ = node_->declare_parameter<std::string>("odom_frame", "lio_world");
  const auto map_topic = node_->declare_parameter<std::string>("map_topic", "/map");
  const auto plan_topic = node_->declare_parameter<std::string>("plan_topic", "/front/plan");
  cloud_topic_ = node_->declare_parameter<std::string>("cloud_topic", "/fastlio2/gui_cloud");
  // false(기본): 3D 주행(Nav2 / 3D Nav 미션) 중에만 라이다 점을 받음. 다른 미션 때 와이파이를 안 씀
  cloud_always_ = node_->declare_parameter<bool>("cloud_always", false);
  // 로봇 바닥 기준 이 높이의 점만 표시
  cloud_min_z_ = node_->declare_parameter<double>("cloud_min_z", 0.15);
  cloud_max_z_ = node_->declare_parameter<double>("cloud_max_z", 0.8);

  map_sub_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
    map_topic, rclcpp::QoS(1).reliable().transient_local(),
    [this](const nav_msgs::msg::OccupancyGrid & m) {onMap(m);});
  plan_sub_ = node_->create_subscription<nav_msgs::msg::Path>(
    plan_topic, rclcpp::QoS(1), [this](const nav_msgs::msg::Path & m) {onPlan(m);});
  // 2D 차선 주행 (lucoCV lane_nav): 차선 지도 + 본 칸 + 경로. ""면 끔
  const auto lane_grid_topic =
    node_->declare_parameter<std::string>("lane_grid_topic", "/lane_grid");
  const auto lane_known_topic =
    node_->declare_parameter<std::string>("lane_known_topic", "/lane/known");
  const auto lane_path_topic =
    node_->declare_parameter<std::string>("lane_path_topic", "/lane/path");
  const auto latched = rclcpp::QoS(1).reliable().transient_local();
  if (!lane_grid_topic.empty()) {
    lane_grid_sub_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
      lane_grid_topic, latched, [this](const nav_msgs::msg::OccupancyGrid & m) {
        lane_grid_ = m;
        onLaneGrid();
      });
  }
  if (!lane_known_topic.empty()) {
    lane_known_sub_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
      lane_known_topic, latched,
      [this](const nav_msgs::msg::OccupancyGrid & m) {lane_known_ = m;});
  }
  if (!lane_path_topic.empty()) {
    lane_path_sub_ = node_->create_subscription<nav_msgs::msg::Path>(
      lane_path_topic, rclcpp::QoS(5), [this](const nav_msgs::msg::Path & m) {
        lane_path_.clear();
        for (const auto & ps : m.poses) {
          lane_path_ << QPointF(ps.pose.position.x, ps.pose.position.y);
        }
      });
  }
  setCloudWanted(cloud_always_);
}

void NavDisplay::setCloudWanted(bool wanted)
{
  wanted = (wanted || cloud_always_) && !cloud_topic_.empty();
  if (wanted) {
    cloud_unwanted_.invalidate();
    cloud_active_ = true;
  } else if (cloud_active_) {
    if (!cloud_unwanted_.isValid()) {
      cloud_unwanted_.start();
    }
    if (cloud_unwanted_.elapsed() >= kCloudHoldMs) {
      cloud_active_ = false;
      cloud_unwanted_.invalidate();
    }
  }

  const bool subscribe = cloud_active_ && !cloud_paused_;
  if (subscribe && !cloud_sub_) {
    cloud_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
      cloud_topic_, rclcpp::SensorDataQoS().keep_last(1),
      [this](const sensor_msgs::msg::PointCloud2 & m) {onCloud(m);});
    RCLCPP_INFO(node_->get_logger(), "라이다 점 받기 시작: %s", cloud_topic_.c_str());
  } else if (!subscribe && cloud_sub_) {
    cloud_sub_.reset();
    cloud_age_.invalidate();
    view_->setScan({});
    RCLCPP_INFO(node_->get_logger(), "라이다 점 받기 멈춤 (%s)",
      cloud_active_ ? "RViz 화면이 받음" : "3D 주행 아님");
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

void NavDisplay::onLaneGrid()
{
  const auto & g = lane_grid_;
  const int w = static_cast<int>(g.info.width);
  const int h = static_cast<int>(g.info.height);
  if (w <= 0 || h <= 0 || g.data.size() < static_cast<size_t>(w) * h) {
    return;
  }
  const bool has_known = lane_known_.info.width == g.info.width &&
    lane_known_.info.height == g.info.height && lane_known_.data.size() == g.data.size();
  QImage image(w, h, QImage::Format_ARGB32);
  for (int y = 0; y < h; ++y) {
    auto * line = reinterpret_cast<QRgb *>(image.scanLine(y));
    for (int x = 0; x < w; ++x) {
      const size_t i = static_cast<size_t>(y) * w + x;
      if (g.data[i] >= 50) {
        line[x] = qRgba(0xff, 0x8c, 0x00, 0xff);                // 차선 벽
      } else if (has_known && lane_known_.data[i] > 0) {
        line[x] = qRgba(0x50, 0x90, 0xff, 0x50);                // 본 칸
      } else {
        line[x] = qRgba(0, 0, 0, 0);
      }
    }
  }
  lane_image_ = image;
  lane_res_ = g.info.resolution;
  const auto & o = g.info.origin;
  lane_origin_ = {o.position.x, o.position.y, yawOf(o.orientation)};
  lane_age_.start();
}

// 차선 지도 / 경로를 MapView 로. map -> odom 을 알면 map 기준(3D 지도 위), 모르면 odom 기준 화면
bool NavDisplay::updateLane(bool lane_active)
{
  const bool fresh = lane_active && lane_age_.isValid() && lane_age_.elapsed() < kLaneStaleMs &&
    !lane_image_.isNull();
  if (!fresh) {
    if (lane_shown_) {
      view_->setOverlay(QImage(), lane_res_, {});
      view_->setMapVisible(true);
      view_->clearPath();
      lane_shown_ = false;
    }
    return false;
  }
  lane_shown_ = true;
  std::string why;
  const bool in_map = !stillAtIdentity() &&
    tf_buffer_.canTransform(map_frame_, odom_frame_, tf2::TimePointZero, &why) &&
    tf_buffer_.canTransform(map_frame_, base_frame_, tf2::TimePointZero, &why);
  MapView::Pose T;   // 표시 좌표 <- odom
  if (in_map) {
    const auto t = tf_buffer_.lookupTransform(map_frame_, odom_frame_, tf2::TimePointZero).transform;
    T = {t.translation.x, t.translation.y, yawOf(t.rotation)};
  } else if (!tf_buffer_.canTransform(odom_frame_, base_frame_, tf2::TimePointZero, &why)) {
    view_->setNotice("차선 지도: TF odom → base 없음");
    return true;
  }
  view_->setMapVisible(in_map);
  view_->setOverlay(lane_image_, lane_res_, compose(T, lane_origin_));
  if (lane_path_.size() > 1) {
    QPolygonF path;
    for (const auto & q : lane_path_) {
      const auto p = compose(T, {q.x(), q.y(), 0.0});
      path << QPointF(p.x, p.y);
    }
    const auto g = compose(T, {lane_path_.back().x(), lane_path_.back().y(), 0.0});
    const QPointF d = lane_path_.back() - lane_path_[lane_path_.size() - 2];
    view_->setPath(path, {g.x, g.y, T.yaw + std::atan2(d.y(), d.x())});
  } else {
    view_->clearPath();
  }
  if (in_map) {
    return false;   // 로봇 / 라이다 점은 원래대로 map 기준
  }
  try {
    const auto t = tf_buffer_.lookupTransform(odom_frame_, base_frame_, tf2::TimePointZero).transform;
    view_->setRobot({t.translation.x, t.translation.y, yawOf(t.rotation)}, MapView::RobotState::Ok);
    view_->setScan({});
    view_->setNotice("차선 지도 (odom 기준, 3D 위치 추정 없음)");
  } catch (const tf2::TransformException &) {
    view_->setNotice("차선 지도: TF odom → base 없음");
  }
  return true;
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

void NavDisplay::update(bool nav_active, bool lane_active)
{
  if (updateLane(lane_active)) {
    localized_ = false;
    return;
  }
  if (!lane_shown_ && !nav_active && plan_age_.isValid() && plan_age_.elapsed() > kPlanStaleMs) {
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
