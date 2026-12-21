#pragma once

#include <action_msgs/msg/goal_status_array.hpp>
#include <action_msgs/srv/cancel_goal.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <QElapsedTimer>
#include <QObject>
#include <QString>
#include <QTimer>

#include <map>
#include <string>
#include <vector>

// 로봇 상태 구독 + 정지(Task Planner, Nav2, 3D 미션 취소) + Task Planner 시작
class RobotLink : public QObject
{
  Q_OBJECT

public:
  explicit RobotLink(rclcpp::Node::SharedPtr node, QObject * parent = nullptr);

  // Task Planner, 3D 미션, Nav2 목표를 모두 취소. 실제로 멈춘 게 상태 토픽으로 확인될 때까지 다시 요청함.
  // 그동안 stopping() == true 이고, 호출한 쪽은 속도 0을 계속 보내야 함
  void stopAll();
  void startMission();   // /task_planner/start: 처음부터 끝까지 (GRASP_SUPPLY -> ... -> VICTIM_BOX)
  // 한 단계만 실행하고 멈춤: /task_planner/step/<소문자 이름> (std_srvs/Trigger)
  void addStep(const QString & name);
  void runStep(const QString & name);
  void resetPlanner();   // /task_planner/cancel: 실행 중 / FAILED -> IDLE
  // 4단계(VICTIM_BOX): 사람이 팔로 손목 카메라 위치를 잡은 뒤 탐지 시작 (/task_planner/vision/start, FlexBE 플래너)
  void startVision();
  // GOTO (지도에서 찍은 곳으로, 미션 목록과 별개): /mission/goto/start 로 위치추정 + Nav2 를 켜고,
  // 준비되면(gotoState() == "ready") sendGoto 로 목표. 도착하면 로봇이 스택을 끔. 취소는 stopAll
  void startGoto();
  // GOSTART: GOTO 와 같은데 목표 = 로봇 mission 노드의 goals_file 에 적힌 시작점 (/mission/gostart/start).
  // 상태는 GOTO 와 같음 (gotoState). 시작점이 비었으면 로봇이 거부 (로그에 이유)
  void startGostart();
  // map 좌표, yaw = 도착했을 때 정면(카메라 쪽) 방향
  void sendGoto(double x, double y, double yaw);
  bool gotoActive() const;           // GOTO 켜는 중 ~ 이동 중
  // 3D 주행 컨트롤러 / 전역 플래너 고르기 (luco3dnav mission 노드). kind = "controller" | "planner".
  // /mission/<kind> 로 이름을 보내면 로봇이 다음에 Nav2 를 띄울 때 적용 (주행 중이면 다음 출발부터).
  // 로봇의 현재 값은 /mission/nav_config ("controller=rpp planner=smac2d"). 미션 노드가 없으면 빈 문자열
  void setNavConfig(const QString & kind, const QString & name);
  QString navConfig(const QString & kind) const;
  QString gotoState() const;         // GOTO 상태 ('goto ' 뺀 것). GOTO 가 아니면 빈 문자열

  bool stopping() const {return stop_timer_.isValid();}
  bool navActive() const;
  bool missionActive() const;
  // 3D 주행 중: Nav2 주행 중이거나 3D Nav 미션이 위치 확인 ~ 구역까지 주행 단계 (PRECHECK, NAV_TO_ZONE)
  bool nav3dActive() const;
  QString missionStatus() const;     // 미션 노드가 없으면 빈 문자열
  // 2D 차선 주행 (lucoCV lane_drive): /lane_drive/status. 노드가 없으면 빈 문자열
  QString laneStatus() const;
  bool laneActive() const;           // 출발 준비 ~ 정리 중 (waiting_start / succeeded / failed 가 아님)
  // 2D 차선 주행 제어기 (lane_drive 의 drive_mode 파라미터): rpp / mppi / mppi_lane.
  // laneDriveMode: /lane_drive/drive_mode (마지막 값 유지). 보내는 노드가 없으면 빈 문자열
  QString laneDriveMode() const;
  bool laneDriveAvailable() const;   // /lane_drive 파라미터 서비스가 있음
  // ros2 param set /lane_drive drive_mode <mode> 와 같음. 주행 중이면 로봇이 거절 (로그에 이유)
  void setLaneDriveMode(const QString & mode);
  QString guardState() const;        // IDLE START RUN STOP LOCKOUT, 안 들어오면 빈 문자열
  // 카메라 장착 보정 (lucoCV lane_nav camera_calib_tf, 로봇이 pan_node 를 켜서 돌리며 잼):
  //  mode "camera" = 각도 (/camera_calib_tf/calibrate_camera, pan 축 보정은 그대로)
  //       "mount"  = 축 + 각도 (/camera_calib_tf/calibrate_mount)
  //       "quick"  = 지금 pan 그대로 각도만 (/camera_calib_tf/calibrate, pan_node 안 켬)
  void startCalib(const QString & mode);
  bool calibAvailable(const QString & mode) const;   // 서비스가 있음
  // /camera_calib/status: running[: 단계] / ok: .. / saved: .. / not_saved: .. / failed: ..
  // camera_calib_tf 가 없으면 빈 문자열
  QString calibStatus() const;
  bool calibRunning() const;
  // 상자 위치추정 중 (lucoCV box_pose_node 가 active, /box_pose_node/state)
  bool boxActive() const;
  // 탐지 미션 중 (lucoCV victim_box_node 가 active, /victim_box_node/state). 상태 글은 /victim_box/status
  bool visionActive() const;
  QString visionStatus() const;      // 노드가 없으면 빈 문자열
  bool baseAlive() const;
  bool joystickActive() const;
  // Task Planner 상태 (IDLE / 단계 이름 / DONE / FAILED / ESTOP). 플래너가 안 떠 있으면 빈 문자열
  QString plannerState() const;
  QString plannerDetail() const {return planner_detail_;}
  bool plannerActive() const;        // 단계를 실행 중
  qint64 plannerStateMs() const;     // 지금 Task Planner 상태가 된 뒤 지난 시간 [ms]
  // /estop (Bool, planner 와 같은 토픽): -1 = 보내는 노드 없음, 0 = 풀림, 1 = 눌림
  int estop() const;

signals:
  void log(const QString & level, const QString & text);
  void navConfigChanged();   // /mission/nav_config 가 바뀜

private:
  using CancelGoal = action_msgs::srv::CancelGoal;
  using Trigger = std_srvs::srv::Trigger;

  struct NavAction
  {
    std::string status_topic;
    rclcpp::Client<CancelGoal>::SharedPtr cancel;
    rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr status_sub;
    bool active = false;
  };

  void tickStop();
  void sendCancels();
  void callStart(const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr & client, const QString & what);

  rclcpp::Node::SharedPtr node_;
  std::vector<NavAction> actions_;
  rclcpp::Client<Trigger>::SharedPtr mission_cancel_, mission_start_, goto_start_, gostart_start_;
  rclcpp::Client<Trigger>::SharedPtr planner_start_, planner_cancel_, vision_start_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr planner_state_sub_, planner_detail_sub_;
  QString planner_state_, planner_detail_;
  QElapsedTimer planner_age_, planner_since_;
  rclcpp::Client<Trigger>::SharedPtr lane_cancel_;   // planner 없이 /lane_drive/start 로 시작한 차선 주행도 STOP
  rclcpp::AsyncParametersClient::SharedPtr lane_params_;   // /lane_drive drive_mode
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr lane_mode_sub_;
  QString lane_mode_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  bool estop_pressed_ = false;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goto_pub_;
  std::map<QString, rclcpp::Publisher<std_msgs::msg::String>::SharedPtr> nav_config_pub_;   // kind ->
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr nav_config_sub_;
  std::map<QString, QString> nav_config_;   // 로봇이 알려준 현재 값 (kind -> 이름)
  std::map<QString, rclcpp::Client<Trigger>::SharedPtr> steps_;
  std::map<QString, rclcpp::Client<Trigger>::SharedPtr> calib_;   // mode -> 서비스
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr calib_sub_, box_sub_;
  QString calib_status_, box_state_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr vision_state_sub_, vision_status_sub_,
    vision_result_sub_;
  QString vision_state_, vision_status_, vision_result_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mission_sub_, guard_sub_, lane_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr joy_sub_;

  QString mission_status_, guard_state_, lane_status_;
  QElapsedTimer guard_age_, odom_age_, joy_age_;

  QTimer timer_;
  QElapsedTimer stop_timer_;     // stopAll() 뒤 지난 시간
  QElapsedTimer resend_timer_;
  bool stop_had_target_ = false;
};
