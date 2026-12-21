#include "luco_monitor/camera_feed.hpp"

#include <QImage>
#include <QPixmap>

namespace
{
constexpr qint64 kSignalTimeoutMs = 2000;   // 이 시간 동안 영상이 없으면 NO SIGNAL
}

CameraFeed::CameraFeed(
  rclcpp::Node::SharedPtr node, const std::string & topic, const QString & name,
  QGroupBox * box, QLabel * view)
: node_(std::move(node)), name_(name), box_(box), view_(view)
{
  box_->setTitle(name_);
  setTopic(topic);
}

void CameraFeed::setTopic(const std::string & topic)
{
  if (sub_ && topic == topic_) {
    return;
  }
  topic_ = topic;
  sub_.reset();
  frame_age_.invalidate();
  fps_window_.invalidate();
  box_->setTitle(name_);
  if (topic.empty()) {
    view_->setToolTip("토픽이 설정되지 않음");
    return;
  }
  // 토픽 이름은 길어서 제목에 넣으면 창이 넓어짐 -> 마우스를 올리면 표시
  view_->setToolTip(QString::fromStdString(topic));
  // 최신 영상만: 와이파이가 느릴 때 지난 영상이 쌓여 늦게 보이는 것 방지
  sub_ = node_->create_subscription<sensor_msgs::msg::CompressedImage>(
    topic, rclcpp::QoS(1).best_effort(),
    [this](const sensor_msgs::msg::CompressedImage & msg) {onImage(msg);});
}

void CameraFeed::setName(const QString & name)
{
  if (name != name_) {
    name_ = name;
    box_->setTitle(overlayShown() ? name_ + "  " + overlay_tag_ : name_);
  }
}

void CameraFeed::addOverlayTopic(const std::string & topic, const QString & tag, qint64 hold_ms)
{
  if (topic.empty()) {
    return;
  }
  for (const auto & o : overlays_) {
    if (o->topic == topic) {
      return;
    }
  }
  auto overlay = std::make_unique<Overlay>(Overlay{topic, tag, hold_ms, nullptr});
  const Overlay * raw = overlay.get();
  overlay->sub = node_->create_subscription<sensor_msgs::msg::CompressedImage>(
    topic, rclcpp::QoS(1).best_effort(),
    [this, raw](const sensor_msgs::msg::CompressedImage & msg) {onOverlay(*raw, msg);});
  overlays_.push_back(std::move(overlay));
}

bool CameraFeed::overlayShown() const
{
  return overlay_age_.isValid() && overlay_age_.elapsed() < overlay_hold_ms_;
}

void CameraFeed::onOverlay(const Overlay & overlay, const sensor_msgs::msg::CompressedImage & msg)
{
  if (show(msg, overlay.topic.c_str())) {
    overlay_age_.start();
    overlay_tag_ = overlay.tag;
    overlay_hold_ms_ = overlay.hold_ms;
    box_->setTitle(name_ + "  " + overlay_tag_);
  }
}

bool CameraFeed::show(const sensor_msgs::msg::CompressedImage & msg, const char * topic)
{
  const QImage image = QImage::fromData(msg.data.data(), static_cast<int>(msg.data.size()));
  if (image.isNull()) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 5000, "%s: 영상을 풀 수 없음 (format: %s)",
      topic, msg.format.c_str());
    return false;
  }
  const qreal ratio = view_->devicePixelRatioF();
  QPixmap pixmap = QPixmap::fromImage(
    image.scaled(view_->contentsRect().size() * ratio, Qt::KeepAspectRatio,
    Qt::SmoothTransformation));
  pixmap.setDevicePixelRatio(ratio);
  view_->setPixmap(pixmap);
  return true;
}

void CameraFeed::onImage(const sensor_msgs::msg::CompressedImage & msg)
{
  // 검출 결과를 띄워 둔 동안은 원본을 그리지 않음 (받은 건 fps / NO SIGNAL 판단에만)
  if (!overlayShown() && !show(msg, topic_.c_str())) {
    return;
  }

  frame_age_.start();
  if (!fps_window_.isValid()) {
    fps_window_.start();
    frames_ = 0;
  } else {
    ++frames_;
  }
}

void CameraFeed::update()
{
  if (overlay_age_.isValid() && !overlayShown()) {   // 검출 결과 보여 주기 끝 -> 다음 원본부터 다시
    overlay_age_.invalidate();
    box_->setTitle(name_);
  }
  if (!frame_age_.isValid()) {
    return;
  }
  if (frame_age_.elapsed() > kSignalTimeoutMs && !overlayShown()) {
    if (hold_last_) {
      box_->setTitle(name_ + "  (마지막 화면)");   // 화면은 그대로 둠
    } else {
      view_->setText("NO SIGNAL");
      box_->setTitle(name_);
    }
    frame_age_.invalidate();
    fps_window_.invalidate();
    return;
  }
  if (fps_window_.elapsed() >= 1000) {
    const double fps = frames_ * 1000.0 / static_cast<double>(fps_window_.restart());
    box_->setTitle(QString("%1  %2 fps").arg(name_).arg(fps, 0, 'f', 0) +
      (overlayShown() ? "  " + overlay_tag_ : QString()));
    frames_ = 0;
  }
}
