#pragma once

#include <rviz_common/window_manager_interface.hpp>

#include <QString>
#include <QWidget>

#include <memory>

namespace rviz_common
{
class Display;
class RenderPanel;
class VisualizationManager;
namespace ros_integration
{
class RosNodeAbstraction;
}  // namespace ros_integration
}  // namespace rviz_common

// 지도 칸에 넣는 진짜 RViz 화면 (rviz_common 의 RenderPanel). 표시 항목은 .rviz 파일의 "Visualization Manager" 부분을 읽음.
//  RViz 는 자기 ROS 노드(luco_monitor_rviz)를 따로 만들어 토픽을 받음 -> main 의 spin_some 과 무관
//  마우스: 왼쪽 드래그 회전, 가운데(Shift+왼쪽) 드래그 이동, 휠 확대·축소 (RViz Orbit 시점). 더블 클릭: doubleClicked
//  GOTO(목표 찍기) 중: 왼쪽 = 목표, 오른쪽 드래그 회전, Shift+오른쪽 / 가운데 드래그 이동, 휠 확대·축소
class RvizView : public QWidget, public rviz_common::WindowManagerInterface
{
  Q_OBJECT

public:
  explicit RvizView(const QString & config_path, QWidget * parent = nullptr);
  ~RvizView() override;

  // .rviz 파일의 Name 으로 표시 항목을 찾음. 없으면 false
  bool setDisplayEnabled(const QString & name, bool enabled);
  // 표시 항목의 토픽 바꾸기 (파라미터로 받은 토픽 이름을 .rviz 파일보다 우선)
  bool setDisplayTopic(const QString & name, const QString & topic);
  void setFixedFrame(const QString & frame);
  void setFollowFrame(const QString & frame);   // 시점이 따라갈 프레임 (Orbit 의 Target Frame)
  // GOTO 목표 찍기: RViz 2D Goal Pose 도구(SetGoal, 누른 곳 = 위치, 끈 쪽 = 방향)를 고름. 한 번 찍으면 RViz 가
  // 기본 도구로 돌아가므로 다시 찍게 하려면 다시 부름. false: 기본 도구(Interact)
  void setGoalTool(bool on);
  // .rviz 파일 Views/Saved 의 이름으로 시점 바꾸기 (예: Map, Robot). 그 뒤 따라갈 프레임은 setFollowFrame 값을 유지
  bool setViewPreset(const QString & name);

  // WindowManagerInterface: RViz 가 패널을 붙이려 할 때 부름 (여기서는 패널 없음)
  QWidget * getParentWindow() override;
  rviz_common::PanelDockWidget * addPane(
    const QString & name, QWidget * pane, Qt::DockWidgetArea area, bool floating) override;
  void setStatus(const QString & message) override;

signals:
  void doubleClicked();

protected:
  bool eventFilter(QObject * obj, QEvent * event) override;

private:
  rviz_common::Display * findDisplay(const QString & name) const;
  bool goalToolActive() const;
  // GOTO 중 오른쪽 / 가운데 / 휠 입력을 시점(뷰 컨트롤러)으로 보냄 (RViz 2D Goal 도구는 왼쪽 말고는 버림)
  bool forwardToView(QEvent * event);

  std::shared_ptr<rviz_common::ros_integration::RosNodeAbstraction> ros_node_;
  rviz_common::RenderPanel * panel_ = nullptr;
  rviz_common::VisualizationManager * manager_ = nullptr;
  QString follow_frame_;
  int last_x_ = 0;   // 렌더 창에서 마지막 마우스 위치 (시점 드래그 계산용)
  int last_y_ = 0;
};
