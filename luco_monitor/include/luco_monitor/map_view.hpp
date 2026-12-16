#pragma once

#include <QImage>
#include <QPointF>
#include <QPolygonF>
#include <QString>
#include <QTransform>
#include <QVector>
#include <QWidget>

// 위에서 내려다본 지도 화면 (RViz 대용). ROS와 무관하게 그리기만 함. 좌표는 모두 map 프레임 [m], [rad].
//  휠: 확대/축소, 드래그: 이동, 오른쪽 클릭: 다시 로봇 따라가기 (주행 중에는 목표까지 보이게), 더블 클릭: 크게/작게 (doubleClicked)
class MapView : public QWidget
{
  Q_OBJECT

public:
  struct Pose { double x = 0.0, y = 0.0, yaw = 0.0; };
  enum class RobotState { None, Ok, Stale };   // Stale: 위치가 더 이상 갱신되지 않음 (회색)

  explicit MapView(QWidget * parent = nullptr);

  // image의 (0, 0) 픽셀이 origin 칸 (OccupancyGrid와 같은 순서, 뒤집지 않음)
  void setMap(const QImage & image, double resolution, const Pose & origin);
  void setRobot(const Pose & pose, RobotState state);
  void setPath(const QPolygonF & path, const Pose & goal);
  void clearPath();
  void setScan(const QVector<QPointF> & points);
  // 차선 지도 겹침 (투명 바탕 이미지, setMap 과 같은 규칙). 빈 이미지면 지움
  void setOverlay(const QImage & image, double resolution, const Pose & origin);
  void setMapVisible(bool visible);   // false: /map 을 안 그림 (차선 지도만 odom 기준으로 볼 때)
  void setNotice(const QString & text);   // 가운데 위 경고 글 (빈 문자열이면 없음)
  // GOTO 목표 찍기: 왼쪽 누른 곳 = 위치, 끌어서 놓은 쪽 = 도착했을 때 정면(카메라) 방향 -> goalPicked.
  //  거의 안 끌었으면 방향 = 로봇에서 그 점을 보는 쪽. 켜져 있는 동안 왼쪽 드래그로 지도 이동은 안 됨 (가운데 버튼으로)
  void setPickMode(bool enabled);

signals:
  void doubleClicked();
  void goalPicked(double x, double y, double yaw);

protected:
  void paintEvent(QPaintEvent * event) override;
  void wheelEvent(QWheelEvent * event) override;
  void mousePressEvent(QMouseEvent * event) override;
  void mouseMoveEvent(QMouseEvent * event) override;
  void mouseReleaseEvent(QMouseEvent * event) override;
  void mouseDoubleClickEvent(QMouseEvent * event) override;

private:
  void fitView();   // 따라가기 중이면 로봇(주행 중에는 경로와 목표까지)이 보이게
  QTransform worldToScreen() const;

  QImage map_;
  double resolution_ = 0.05;
  Pose origin_;
  Pose robot_;
  RobotState robot_state_ = RobotState::None;
  QPolygonF path_;
  Pose goal_;
  QVector<QPointF> scan_;
  QImage overlay_;
  double overlay_res_ = 0.02;
  Pose overlay_origin_;
  bool map_visible_ = true;
  QString notice_;

  QPointF center_;            // 화면 가운데의 map 좌표
  double zoom_ = 40.0;        // 사용자가 정한 배율 (1 m = 몇 픽셀)
  double scale_ = 40.0;       // 실제 배율. 따라가기 중 경로가 안 들어가면 zoom_보다 작아짐
  bool follow_ = true;
  QPointF drag_from_;
  bool pick_mode_ = false;
  bool picking_ = false;
  QPointF pick_from_, pick_to_;   // map 좌표
};
