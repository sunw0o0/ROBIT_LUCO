#include "luco_monitor/map_view.hpp"

#include <QMouseEvent>
#include <QPainter>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>

namespace
{
constexpr double kMinScale = 4.0;
constexpr double kMaxScale = 400.0;
constexpr double kPickMinDrag = 0.2;   // [m] 이보다 짧게 끌면 방향 없이 찍은 것으로 봄
// Nav2 footprint (luco3dnav_navigation/params/nav2.yaml)를 정면(카메라 쪽) 기준으로: 앞 0.37, 뒤 -0.31, 옆 ±0.23 m
const QRectF kFootprint(-0.31, -0.23, 0.68, 0.46);

double degrees(double rad) {return rad * 180.0 / M_PI;}

QPen cosmetic(const QColor & color, double width)
{
  QPen pen(color, width);
  pen.setCosmetic(true);   // 확대해도 선 두께 유지
  return pen;
}
}  // namespace

MapView::MapView(QWidget * parent)
: QWidget(parent)
{
  setToolTip("휠: 확대/축소   드래그: 이동   오른쪽 클릭: 로봇 따라가기   더블 클릭: 크게/작게");
}

void MapView::setMap(const QImage & image, double resolution, const Pose & origin)
{
  map_ = image;
  resolution_ = resolution;
  origin_ = origin;
  if (robot_state_ == RobotState::None && follow_) {
    const double hx = image.width() * resolution / 2.0;
    const double hy = image.height() * resolution / 2.0;
    center_ = QPointF(
      origin.x + hx * std::cos(origin.yaw) - hy * std::sin(origin.yaw),
      origin.y + hx * std::sin(origin.yaw) + hy * std::cos(origin.yaw));
  }
  update();
}

void MapView::setRobot(const Pose & pose, RobotState state)
{
  robot_ = pose;
  robot_state_ = state;
  update();
}

void MapView::setPath(const QPolygonF & path, const Pose & goal)
{
  path_ = path;
  goal_ = goal;
  update();
}

void MapView::clearPath()
{
  if (!path_.isEmpty()) {
    path_.clear();
    update();
  }
}

void MapView::setScan(const QVector<QPointF> & points)
{
  scan_ = points;
  update();
}

void MapView::setOverlay(const QImage & image, double resolution, const Pose & origin)
{
  overlay_ = image;
  overlay_res_ = resolution;
  overlay_origin_ = origin;
  update();
}

void MapView::setMapVisible(bool visible)
{
  if (visible != map_visible_) {
    map_visible_ = visible;
    update();
  }
}

void MapView::setNotice(const QString & text)
{
  if (notice_ != text) {
    notice_ = text;
    update();
  }
}

void MapView::fitView()
{
  if (!follow_) {
    return;
  }
  scale_ = zoom_;
  if (robot_state_ == RobotState::None) {
    return;
  }
  center_ = QPointF(robot_.x, robot_.y);
  if (!path_.isEmpty()) {
    const double m = 1.0;   // 여백 [m]
    const QRectF robot_area(robot_.x, robot_.y, 0.01, 0.01);
    const QRectF area = path_.boundingRect().united(robot_area).adjusted(-m, -m, m, m);
    center_ = area.center();
    scale_ = std::min({zoom_, width() / area.width(), height() / area.height()});
  }
}

QTransform MapView::worldToScreen() const
{
  QTransform t;
  t.translate(width() / 2.0, height() / 2.0);
  t.scale(scale_, -scale_);   // map은 y가 위쪽
  t.translate(-center_.x(), -center_.y());
  return t;
}

void MapView::paintEvent(QPaintEvent *)
{
  QPainter p(this);
  p.fillRect(rect(), Qt::black);
  fitView();
  const QTransform world = worldToScreen();

  if ((map_.isNull() || !map_visible_) && overlay_.isNull() && robot_state_ == RobotState::None) {
    p.setPen(QColor(0x8c, 0x8c, 0x8c));
    p.drawText(rect(), Qt::AlignCenter, "NO SIGNAL");
    return;
  }

  // 지도
  if (!map_.isNull() && map_visible_) {
    p.setTransform(world);
    p.translate(origin_.x, origin_.y);
    p.rotate(degrees(origin_.yaw));
    p.scale(resolution_, resolution_);
    p.drawImage(QPointF(0, 0), map_);
  }

  // 차선 지도 (lucoCV /lane_grid: 본 칸 옅게, 벽 주황)
  if (!overlay_.isNull()) {
    p.setTransform(world);
    p.translate(overlay_origin_.x, overlay_origin_.y);
    p.rotate(degrees(overlay_origin_.yaw));
    p.scale(overlay_res_, overlay_res_);
    p.drawImage(QPointF(0, 0), overlay_);
  }

  p.setTransform(world);
  p.setRenderHint(QPainter::Antialiasing);

  // 라이다 점
  if (!scan_.isEmpty()) {
    p.setPen(cosmetic(QColor(0xe0, 0x30, 0x30), 2.0));
    p.drawPoints(scan_.constData(), static_cast<int>(scan_.size()));
  }

  // 경로 + 목표 (원 + 도착 방향)
  if (!path_.isEmpty()) {
    p.setPen(cosmetic(QColor(0x10, 0x90, 0x30), 3.0));
    p.drawPolyline(path_);
    p.save();
    p.translate(goal_.x, goal_.y);
    p.rotate(degrees(goal_.yaw));
    p.setPen(cosmetic(QColor(0xd0, 0x00, 0xa0), 3.0));
    p.drawEllipse(QPointF(0, 0), 0.25, 0.25);
    p.drawLine(QPointF(0, 0), QPointF(0.6, 0));
    p.drawLine(QPointF(0.6, 0), QPointF(0.45, 0.12));
    p.drawLine(QPointF(0.6, 0), QPointF(0.45, -0.12));
    p.restore();
  }

  // 로봇 (외곽 + 정면(카메라 쪽) 화살표)
  if (robot_state_ != RobotState::None) {
    const QColor color =
      robot_state_ == RobotState::Ok ? QColor(0x20, 0x60, 0xe0) : QColor(0x80, 0x80, 0x80);
    p.save();
    p.translate(robot_.x, robot_.y);
    p.rotate(degrees(robot_.yaw));
    p.setPen(cosmetic(color.darker(150), 2.0));
    p.setBrush(color);
    p.drawRect(kFootprint);
    p.setBrush(Qt::white);
    p.drawPolygon(QPolygonF({QPointF(0.27, 0.0), QPointF(0.0, 0.15), QPointF(0.0, -0.15)}));
    p.restore();
  }

  // GOTO 목표 찍는 중 (주황 화살표)
  if (picking_) {
    p.setPen(cosmetic(QColor(0xff, 0x80, 0x00), 3.0));
    p.drawEllipse(pick_from_, 0.25, 0.25);
    const QPointF d = pick_to_ - pick_from_;
    if (std::hypot(d.x(), d.y()) > kPickMinDrag) {
      p.drawLine(pick_from_, pick_to_);
    }
  }

  p.resetTransform();

  // 왼쪽 아래: 좌표
  const auto label = [&p](const QRect & area, int flags, const QString & text, const QColor & bg) {
      const QRect r = p.boundingRect(area, flags, text);
      p.fillRect(r.adjusted(-4, -2, 4, 2), bg);
      p.setPen(Qt::white);
      p.drawText(r, Qt::AlignLeft | Qt::AlignTop, text);
    };
  const QRect inner = rect().adjusted(8, 6, -8, -6);
  QString info = "robot --";
  if (robot_state_ != RobotState::None) {
    info = QString("robot x %1  y %2  yaw %3°")
      .arg(robot_.x, 0, 'f', 2).arg(robot_.y, 0, 'f', 2).arg(degrees(robot_.yaw), 0, 'f', 0);
  }
  if (!path_.isEmpty()) {
    info += QString("\ngoal  x %1  y %2").arg(goal_.x, 0, 'f', 2).arg(goal_.y, 0, 'f', 2);
  }
  label(inner, Qt::AlignLeft | Qt::AlignBottom, info, QColor(0, 0, 0, 170));
  if (!notice_.isEmpty()) {
    label(inner, Qt::AlignHCenter | Qt::AlignTop, notice_, QColor(0xb0, 0x20, 0x20, 220));
  }
}

void MapView::wheelEvent(QWheelEvent * event)
{
  const double next =
    std::clamp(scale_ * std::pow(1.0015, event->angleDelta().y()), kMinScale, kMaxScale);
  zoom_ = next;
  if (!follow_) {
    // 마우스가 가리키는 지점을 고정하고 확대
    const QPointF before = worldToScreen().inverted().map(event->position());
    scale_ = next;
    center_ += before - worldToScreen().inverted().map(event->position());
  }
  update();
  event->accept();
}

void MapView::setPickMode(bool enabled)
{
  pick_mode_ = enabled;
  picking_ = false;
  setCursor(enabled ? Qt::CrossCursor : Qt::ArrowCursor);
  update();
}

void MapView::mousePressEvent(QMouseEvent * event)
{
  drag_from_ = event->pos();
  if (pick_mode_ && event->button() == Qt::LeftButton) {
    picking_ = true;
    pick_from_ = pick_to_ = worldToScreen().inverted().map(QPointF(event->pos()));
    update();
    return;
  }
  if (event->button() == Qt::RightButton) {
    follow_ = true;
    update();
  }
}

void MapView::mouseMoveEvent(QMouseEvent * event)
{
  if (picking_) {
    pick_to_ = worldToScreen().inverted().map(QPointF(event->pos()));
    update();
    return;
  }
  // 왼쪽 드래그: 지도 이동. 목표 찍기 모드에서는 가운데 버튼으로
  if (!(event->buttons() & (pick_mode_ ? Qt::MiddleButton : Qt::LeftButton))) {
    return;
  }
  const QPointF d = QPointF(event->pos()) - drag_from_;
  if (follow_ && d.manhattanLength() < 5.0) {
    return;   // 클릭할 때 살짝 흔들린 것
  }
  if (follow_) {
    follow_ = false;
    zoom_ = scale_;   // 지금 보이는 배율에서 이어서
  }
  drag_from_ = event->pos();
  center_ += QPointF(-d.x() / scale_, d.y() / scale_);
  update();
}

void MapView::mouseReleaseEvent(QMouseEvent * event)
{
  if (!picking_ || event->button() != Qt::LeftButton) {
    return;
  }
  picking_ = false;
  pick_to_ = worldToScreen().inverted().map(QPointF(event->pos()));
  QPointF d = pick_to_ - pick_from_;
  if (std::hypot(d.x(), d.y()) <= kPickMinDrag) {
    d = pick_from_ - QPointF(robot_.x, robot_.y);   // 안 끌었음: 로봇에서 그 점을 보는 방향
  }
  update();
  emit goalPicked(pick_from_.x(), pick_from_.y(), std::atan2(d.y(), d.x()));
}

void MapView::mouseDoubleClickEvent(QMouseEvent * event)
{
  if (event->button() == Qt::LeftButton && !pick_mode_) {
    emit doubleClicked();
  }
}
