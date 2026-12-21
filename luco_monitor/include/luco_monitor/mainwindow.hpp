#pragma once

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include <QElapsedTimer>
#include <QComboBox>
#include <QLabel>
#include <QMap>
#include <QMainWindow>
#include <QPushButton>
#include <QSet>
#include <QStringList>
#include <QTableWidget>
#include <QTimer>

#include <memory>
#include <utility>
#include <vector>

#include "luco_monitor/camera_feed.hpp"
#include "luco_monitor/nav_display.hpp"
#include "luco_monitor/robot_link.hpp"

class RvizView;

QT_BEGIN_NAMESPACE
namespace Ui { class MainWindow; }
QT_END_NAMESPACE

class MainWindow : public QMainWindow
{
  Q_OBJECT

public:
  explicit MainWindow(rclcpp::Node::SharedPtr node, QWidget * parent = nullptr);
  ~MainWindow() override;

protected:
  // 창 어디에 포커스가 있든 W/A/S/D/Space 키를 가로채기 위해 사용
  bool eventFilter(QObject * obj, QEvent * event) override;

private:
  // ---- 화면 갱신 도우미 (토픽 구독 콜백에서 사용) ----
  // 상태 램프. state: "off"(정보 없음) "ok"(정상) "warn"(경고) "error"(에러)
  void setLamp(QLabel * label, const QString & state, const QString & text);
  // 표의 한 줄을 통째로 채우기 (CAN 표, Dynamixel 표). highlight=true면 회색 배경 + 굵게
  void setTableRow(QTableWidget * table, int row, const QStringList & cells, bool highlight = false);
  // 이벤트 로그. level: "INFO" "WARN" "ERROR"
  void logEvent(const QString & level, const QString & text);

  // ---- 키보드 조종 ----
  void onTeleopToggled(bool enabled);
  void publishTeleop();                 // 20 Hz 타이머에서 호출
  void releaseAllKeys(const QString & reason);
  void updateKeyCaps();

  void stopAll(const QString & reason);   // 키보드 + Nav2 + 미션 모두 정지
  void updateRobotStatus();               // 10 Hz: 지도, 영상, 상단 상태줄, 하트비트, 미션 글
  QString stepName(int row) const;        // 단계 목록 한 줄의 이름 (예: NAV_3D)
  void showMissionStep(const QString & state);    // Task Planner 의 지금 단계를 굵게
  void updateCan();                       // CAN0 탭: /can0/diagnostics (로봇의 can_monitor)
  // 큰 칸(MAIN): VIEW 가 AUTO 면 미션에 맞춰 (3D 주행·GOTO·대기 = 지도, 차선 주행 = LANE, 그 밖의 미션 = ARM).
  // 지도는 2D(MapView) 또는 RViz (빌드에 rviz_common 이 있을 때, 오른쪽 2D / RVIZ 목록)
  void applyMainView();                   // 10 Hz + 목록을 바꿀 때. 바뀐 게 있을 때만 화면을 바꿈
  QString autoMainView() const;
  void createRviz();
  void fitCameraBoxes();                  // 오른쪽 카메라 칸을 영상 비율에 맞춤                      // 처음 RViz 지도를 보일 때 (Ogre 초기화가 무거움)
  // ---- GOTO (지도에서 찍은 곳으로) ----
  void onGotoToggled(bool on);
  void onGoalPicked(double x, double y, double yaw);
  void updateGoto();                      // 10 Hz: 상태 글, 끝나면 버튼 끄기
  void syncNavConfig();                   // CTRL / PLAN 목록을 로봇 값으로 (미션 노드가 없으면 끔)
  void setPickMode(bool on);              // 2D 지도 / RViz 에서 목표 찍기 켜기
  // ---- GOSTART (시작점으로): 로봇 mission 노드가 goals_file 의 시작점으로 GOTO (/mission/gostart/start) ----
  void onGoStartClicked();
  // ---- 카메라 장착 보정 (CAM CALIB) ----
  void onCalibClicked(const QString & mode);   // camera / mount / quick (RobotLink::startCalib)
  void updateCalib();                     // 10 Hz: 상태 글, 재는 중에는 버튼 끄기
  // 2D DRIVE: CTRL (RPP / MPPI) + MPPI (STOP ONLY / LANE MAP) -> 로봇 lane_drive drive_mode
  void onLaneDrivePicked();               // 사람이 목록에서 고름
  void updateLaneDrive();                 // 10 Hz: 로봇 값으로 목록 맞추기, 주행 중에는 끄기
  // ---- 상자 위치추정 (box_pose_node active) ----
  // 10 Hz: 헤드 칸 = 차선 주행 중 LANE (차선 검출 영상) / 상자 위치추정 중 BOX DEBUG / 그 밖엔 원본
  void updateHeadView();
  // 10 Hz: 차선 주행(S2, 2D)이 시작되면 지도를 2D 로 (차선 지도가 겹쳐 보임), 끝나면 전에 쓰던 지도로 원복
  void updateLaneMode();
  bool laneMode() const;                  // Task Planner 단계 LANE_DRIVE 또는 lane_drive 진행 중
  bool victimSearchActive() const;        // luco3dnav 가 victim box 를 찾아 다가가는 중 (S4 처음)

  Ui::MainWindow * ui;
  rclcpp::Node::SharedPtr node_;

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  QTimer teleop_timer_;
  QSet<int> pressed_keys_;   // 지금 눌려 있는 키 (W/A/S/D)
  bool space_down_ = false;  // Space 키 표시용
  int zero_burst_ = 0;       // 키를 뗀 뒤 보낼 남은 정지(0) 명령 수
  bool stamp_with_now_ = false;

  std::unique_ptr<RobotLink> link_;
  std::unique_ptr<NavDisplay> nav_display_;
  std::vector<std::unique_ptr<CameraFeed>> cameras_;
  std::vector<std::pair<QString, std::string>> main_sources_;   // (이름, 토픽)
  QTimer status_timer_;
  QComboBox * view_combo_ = nullptr;   // AUTO MAP LANE ARM HEAD
  QComboBox * map_combo_ = nullptr;    // 2D RVIZ
  QString main_shown_;                 // 지금 큰 칸에 보이는 것
  bool main_auto_ = false;
  bool want_rviz_ = false;
  double camera_aspect_ = 4.0 / 3.0;   // 카메라 영상 가로 / 세로
  RvizView * rviz_view_ = nullptr;   // 처음 RVIZ 를 고를 때 만듦 (Ogre 초기화가 무거움)
  bool rviz_shown_ = false;
  bool rviz_cloud_on_ = false;       // RViz 의 LidarCloud 를 켰는지
  bool rviz_failed_ = false;
  bool rviz_view_just_made_ = false;
  QPushButton * goto_button_ = nullptr;
  QLabel * goto_label_ = nullptr;
  bool goto_seen_ = false;           // 버튼을 켠 뒤 로봇이 GOTO 상태를 낸 적 있음
  QElapsedTimer goto_since_;         // 버튼을 켠 뒤 지난 시간
  QPushButton * gostart_button_ = nullptr;
  QComboBox * ctrl_combo_ = nullptr;   // 3D 주행 컨트롤러: RPP MPPI (/mission/controller)
  QComboBox * plan_combo_ = nullptr;   // 전역 플래너: SMAC2D LATTICE (/mission/planner)
  QPushButton * vision_button_ = nullptr;   // 4단계: 탐지 시작 (Task Planner 가 VICTIM_BOX 일 때만 켬)
  // 탐지가 성공으로 끝난 판정 화면을 AUTO 큰 칸에 붙잡아 둠. RESET / START / STEP / VISION 시작을 누르면 풂
  bool vision_hold_ = false;
  QString vision_held_status_;   // 붙잡은 성공 글 (같은 글로 다시 붙잡지 않게. 새 작업이 시작되면 비움)
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pick_sub_;   // RViz 2D Goal Pose
  int mission_row_ = 0;      // 마지막으로 실행한 단계 (목록의 줄 번호)
  QString calib_shown_;      // 상태 글에 보인 /camera_calib/status
  QElapsedTimer calib_since_;   // 버튼을 누른 뒤 (로봇이 running 을 낼 때까지 버튼을 끔)
  QString lane_mode_wanted_;    // 고른 drive_mode (로봇이 바꿔 줄 때까지 목록을 로봇 값으로 되돌리지 않음)
  QElapsedTimer lane_mode_since_;
  QString lane_mode_shown_;     // 상태 글에 보인 것
  std::string head_topic_, box_debug_topic_;
  bool rviz_box_on_ = false;   // RViz 의 BoxCloud / BoxMarkers 를 켰는지
  bool rviz_victim_on_ = false;   // RViz 의 VictimDetections / VictimTarget 을 켰는지
  std::string lane_topic_;     // 차선 검출 영상 (lane_debug_topic)
  bool lane_mode_ = false;     // 차선 주행 화면 (updateLaneMode)
  int map_before_lane_ = -1;   // 차선 주행 전 지도 목록 (2D / RVIZ). 끝나면 이것으로 원복
  bool fitting_ = false;       // fitCameraBoxes 안 (너비를 바꾸면 다시 Resize 가 와서 무한 재귀)
  int fit_prev_ = -1;          // 바로 전 너비: A -> B -> A 로 오가면 멈춤 (레이아웃 진동)

  // ---- CAN0 탭 ----
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr can_sub_;
  diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr can_msg_;   // 아직 화면에 안 그린 최신 메시지
  QElapsedTimer can_age_;              // 마지막 수신 후 시간
  bool can_stale_ = true;              // 화면이 NO DATA 상태인지
  QMap<QString, int> can_levels_;      // 줄 이름 -> 마지막 level (바뀔 때만 로그)
  QString can_topic_;

  QTimer uptime_timer_;
  QElapsedTimer uptime_;
};
