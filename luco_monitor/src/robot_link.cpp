#include "luco_monitor/robot_link.hpp"

#include <cmath>
#include <cstring>

namespace
{
constexpr int kTickMs = 50;
constexpr qint64 kResendMs = 300;       // 취소 요청 다시 보내는 간격
// 미션이 목표를 막 보내는 순간에 취소하면 그 목표가 뒤늦게 시작될 수 있어서 최소 이만큼은 지켜봄
constexpr qint64 kStopMinMs = 1000;
constexpr qint64 kStopTimeoutMs = 5000;
constexpr qint64 kAliveMs = 1000;

const char * const kMissionTopic = "/mission/status";
const char * const kLaneTopic = "/lane_drive/status";
const char * const kLaneModeTopic = "/lane_drive/drive_mode";   // rpp / mppi / mppi_lane (마지막 값 유지)
const char * const kPlannerStateTopic = "/task_planner/state";   // 10 Hz
constexpr qint64 kPlannerAliveMs = 1500;
const char * const kCalibTopic = "/camera_calib/status";   // lucoCV lane_nav camera_calib_tf
const char * const kBoxStateTopic = "/box_pose_node/state";  // lucoCV box_pose (라이프사이클 상태)
// lucoCV victim_box_node (탐지 미션): 라이프사이클 상태 / 작업 상태 (태스크 플래너 규약) / 확정 결과 한 줄
const char * const kVisionStateTopic = "/victim_box_node/state";
const char * const kVisionStatusTopic = "/victim_box/status";
const char * const kVisionResultTopic = "/victim_box/result";
const char * const kNavConfigTopic = "/mission/nav_config";   // "controller=rpp planner=smac2d"
const char * const kGotoPrefix = "goto ";   // GOTO 중 미션 상태 앞에 붙음 (mission.py)

// 진행 중인 상태인지 (대기 / 끝 / 실패가 아님). GOTO 상태는 'goto ' 를 뺀 뒤 봄
bool runningState(QString s)
{
  if (s.startsWith(kGotoPrefix)) {
    s.remove(0, static_cast<int>(std::strlen(kGotoPrefix)));
  }
  return !s.isEmpty() && s != "waiting_start" && !s.startsWith("succeeded") && !s.startsWith("failed");
}

bool fresh(const QElapsedTimer & t, qint64 ms) {return t.isValid() && t.elapsed() < ms;}
}  // namespace

RobotLink::RobotLink(rclcpp::Node::SharedPtr node, QObject * parent)
: QObject(parent), node_(std::move(node))
{
  // 취소 순서: 바깥쪽(여러 목표)부터
  const std::vector<std::string> names =
  {"/follow_waypoints", "/navigate_through_poses", "/navigate_to_pose"};
  actions_.resize(names.size());
  for (size_t i = 0; i < names.size(); ++i) {
    auto & a = actions_[i];
    a.status_topic = names[i] + "/_action/status";
    a.cancel = node_->create_client<CancelGoal>(names[i] + "/_action/cancel_goal");
    a.status_sub = node_->create_subscription<action_msgs::msg::GoalStatusArray>(
      a.status_topic, rclcpp::QoS(1).reliable().transient_local(),
      [this, i](const action_msgs::msg::GoalStatusArray & m) {
        using S = action_msgs::msg::GoalStatus;
        bool active = false;
        for (const auto & s : m.status_list) {
          active |= s.status == S::STATUS_ACCEPTED || s.status == S::STATUS_EXECUTING ||
          s.status == S::STATUS_CANCELING;
        }
        actions_[i].active = active;
      });
  }

  mission_cancel_ = node_->create_client<Trigger>("/mission/cancel");
  mission_start_ = node_->create_client<Trigger>("/mission/start");
  goto_start_ = node_->create_client<Trigger>("/mission/goto/start");
  gostart_start_ = node_->create_client<Trigger>("/mission/gostart/start");
  goto_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/mission/goto", rclcpp::QoS(1).reliable());
  // 컨트롤러 / 플래너 고르기: mission.py 는 기본 QoS(reliable, volatile)로 구독
  for (const char * kind : {"controller", "planner"}) {
    nav_config_pub_[kind] = node_->create_publisher<std_msgs::msg::String>(
      std::string("/mission/") + kind, rclcpp::QoS(1).reliable());
  }
  nav_config_sub_ = node_->create_subscription<std_msgs::msg::String>(
    kNavConfigTopic, rclcpp::QoS(1).reliable().transient_local(),
    [this](const std_msgs::msg::String & m) {
      std::map<QString, QString> c;
      for (const QString & kv : QString::fromStdString(m.data).split(' ', Qt::SkipEmptyParts)) {
        const int eq = kv.indexOf('=');
        if (eq > 0) {
          c[kv.left(eq)] = kv.mid(eq + 1);
        }
      }
      if (c != nav_config_) {
        if (!nav_config_.empty()) {   // 처음 받는 값(지금 설정)은 로그에 안 남김
          emit log("INFO", "주행 설정: " + QString::fromStdString(m.data) + " (다음 Nav2 출발부터)");
        }
        nav_config_ = c;
        emit navConfigChanged();
      }
    });
  mission_sub_ = node_->create_subscription<std_msgs::msg::String>(
    kMissionTopic, rclcpp::QoS(1).reliable().transient_local(),
    [this](const std_msgs::msg::String & m) {
      const QString s = QString::fromStdString(m.data);
      if (s != mission_status_) {
        emit log(s.startsWith("failed") ? "WARN" : "INFO", "mission: " + s);
      }
      mission_status_ = s;
    });

  lane_sub_ = node_->create_subscription<std_msgs::msg::String>(
    kLaneTopic, rclcpp::QoS(1).reliable().transient_local(),
    [this](const std_msgs::msg::String & m) {
      const QString s = QString::fromStdString(m.data);
      if (s != lane_status_) {
        emit log(s.startsWith("failed") ? "WARN" : "INFO", "lane: " + s);
      }
      lane_status_ = s;
    });

  // ---- Task Planner (luco_taskplanner) ----
  planner_start_ = node_->create_client<Trigger>("/task_planner/start");
  vision_start_ = node_->create_client<Trigger>("/task_planner/vision/start");
  planner_cancel_ = node_->create_client<Trigger>("/task_planner/cancel");
  planner_state_sub_ = node_->create_subscription<std_msgs::msg::String>(
    kPlannerStateTopic, rclcpp::QoS(10).reliable(),
    [this](const std_msgs::msg::String & m) {
      const QString s = QString::fromStdString(m.data);
      if (s != planner_state_) {
        planner_since_.start();
      }
      planner_state_ = s;
      planner_age_.start();
    });
  lane_cancel_ = node_->create_client<Trigger>("/lane_drive/cancel");
  lane_params_ = std::make_shared<rclcpp::AsyncParametersClient>(node_, "/lane_drive");
  lane_mode_sub_ = node_->create_subscription<std_msgs::msg::String>(
    kLaneModeTopic, rclcpp::QoS(1).reliable().transient_local(),
    [this](const std_msgs::msg::String & m) {
      const QString s = QString::fromStdString(m.data);
      if (s != lane_mode_ && !lane_mode_.isEmpty()) {
        emit log("INFO", "lane: 주행 모드 " + s);
      }
      lane_mode_ = s;
    });
  estop_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
    "/estop", rclcpp::QoS(10), [this](const std_msgs::msg::Bool & m) {estop_pressed_ = m.data;});
  planner_detail_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/task_planner/detail", rclcpp::QoS(1).reliable().transient_local(),
    [this](const std_msgs::msg::String & m) {
      const QString s = QString::fromStdString(m.data);
      if (s != planner_detail_) {
        const bool bad = s.contains("failed") || s.contains("not available") || s.contains("timeout") ||
          s.contains("rejected") || s.contains("no response") || s.startsWith("E-STOP pressed");
        emit log(bad ? "WARN" : "INFO", "planner: " + s);
      }
      planner_detail_ = s;
    });

  // 카메라 장착 보정
  calib_["camera"] = node_->create_client<Trigger>("/camera_calib_tf/calibrate_camera");
  calib_["mount"] = node_->create_client<Trigger>("/camera_calib_tf/calibrate_mount");
  calib_["quick"] = node_->create_client<Trigger>("/camera_calib_tf/calibrate");
  calib_sub_ = node_->create_subscription<std_msgs::msg::String>(
    kCalibTopic, rclcpp::QoS(1).reliable().transient_local(),
    [this](const std_msgs::msg::String & m) {
      const QString s = QString::fromStdString(m.data);
      if (s != calib_status_ && !calib_status_.isEmpty() && !s.startsWith("running")) {
        // 처음 받는 값(지난 결과)은 로그에 안 남김
        emit log(s.startsWith("ok") || s.startsWith("saved") ? "INFO" : "WARN", "보정: " + s);
      }
      calib_status_ = s;
    });
  box_sub_ = node_->create_subscription<std_msgs::msg::String>(
    kBoxStateTopic, rclcpp::QoS(1).reliable().transient_local(),
    [this](const std_msgs::msg::String & m) {
      const QString s = QString::fromStdString(m.data);
      if (s != box_state_) {
        emit log("INFO", "box_pose: " + s);
      }
      box_state_ = s;
    });
  // 탐지 미션 (lucoCV victim_box_node): 상태 / 결과를 로그 칸에. running 은 확정 개수만 바뀌므로 안 남김
  vision_state_sub_ = node_->create_subscription<std_msgs::msg::String>(
    kVisionStateTopic, rclcpp::QoS(1).reliable().transient_local(),
    [this](const std_msgs::msg::String & m) {vision_state_ = QString::fromStdString(m.data);});
  vision_status_sub_ = node_->create_subscription<std_msgs::msg::String>(
    kVisionStatusTopic, rclcpp::QoS(1).reliable().transient_local(),
    [this](const std_msgs::msg::String & m) {
      const QString s = QString::fromStdString(m.data);
      if (s != vision_status_ && !s.startsWith("running")) {
        emit log(s.startsWith("failed") ? "WARN" : "INFO", "victim_box: " + s);
      }
      vision_status_ = s;
    });
  vision_result_sub_ = node_->create_subscription<std_msgs::msg::String>(
    kVisionResultTopic, rclcpp::QoS(1).reliable().transient_local(),
    [this](const std_msgs::msg::String & m) {
      const QString s = QString::fromStdString(m.data);
      // 작업 결과는 status 와 같은 글이라 status 쪽에서 이미 남김. 자유 실행 중 확정만
      if (s != vision_result_ && !s.startsWith("succeeded") && !s.startsWith("failed")) {
        emit log("INFO", "victim_box 확정: " + s);
      }
      vision_result_ = s;
    });

  guard_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/drive_guard/state", rclcpp::SensorDataQoS().keep_last(1),
    [this](const std_msgs::msg::String & m) {
      const QString s = QString::fromStdString(m.data);
      if (s != guard_state_ && (s == "STOP" || s == "LOCKOUT")) {
        emit log("ERROR", "drive_guard: " + s + " (바퀴가 명령을 못 따라옴)");
      }
      guard_state_ = s;
      guard_age_.start();
    });
  odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
    "/diff_drive_controller/odom", rclcpp::SensorDataQoS().keep_last(1),
    [this](const nav_msgs::msg::Odometry &) {odom_age_.start();});
  joy_sub_ = node_->create_subscription<geometry_msgs::msg::TwistStamped>(
    "/drive_guard/joy_cmd_vel", rclcpp::SensorDataQoS().keep_last(1),
    [this](const geometry_msgs::msg::TwistStamped & m) {
      // drive_guard와 같은 기준: 0이 아닐 때만 조이스틱이 우선
      if (std::abs(m.twist.linear.x) > 1e-3 || std::abs(m.twist.angular.z) > 1e-3) {
        joy_age_.start();
      }
    });

  connect(&timer_, &QTimer::timeout, this, &RobotLink::tickStop);
  timer_.start(kTickMs);
}

bool RobotLink::navActive() const
{
  for (const auto & a : actions_) {
    // 주행 중에 Nav2가 꺼지면 마지막 상태가 '주행 중'으로 남으므로 발행자가 있는지도 확인
    if (a.active && node_->count_publishers(a.status_topic) > 0) {
      return true;
    }
  }
  return false;
}

QString RobotLink::missionStatus() const
{
  return node_->count_publishers(kMissionTopic) > 0 ? mission_status_ : QString();
}

bool RobotLink::missionActive() const
{
  return runningState(missionStatus());
}

QString RobotLink::gotoState() const
{
  const QString s = missionStatus();
  return s.startsWith(kGotoPrefix) ? s.mid(static_cast<int>(std::strlen(kGotoPrefix))) : QString();
}

bool RobotLink::gotoActive() const
{
  return missionStatus().startsWith(kGotoPrefix) && missionActive();
}

QString RobotLink::navConfig(const QString & kind) const
{
  if (node_->count_publishers(kNavConfigTopic) == 0) {
    return QString();
  }
  const auto it = nav_config_.find(kind);
  return it == nav_config_.end() ? QString() : it->second;
}

void RobotLink::setNavConfig(const QString & kind, const QString & name)
{
  const auto it = nav_config_pub_.find(kind);
  if (it == nav_config_pub_.end()) {
    return;
  }
  if (it->second->get_subscription_count() == 0) {
    emit log("WARN", QString("/mission/%1 를 받는 노드가 없음 (로봇 luco3dnav 가 컨트롤러 선택 추가 버전인지 확인)")
      .arg(kind));
    emit navConfigChanged();   // 목록을 로봇 값으로 되돌림
    return;
  }
  std_msgs::msg::String m;
  m.data = name.toStdString();
  it->second->publish(m);
}

void RobotLink::startGoto()
{
  if (!goto_start_->service_is_ready()) {
    emit log("WARN", "GOTO: /mission/goto/start 없음 (로봇 bringup_luco / luco3dnav 2026-12-16 이후 버전인지 확인)");
    return;
  }
  callStart(goto_start_, "GOTO");
}

void RobotLink::startGostart()
{
  if (!gostart_start_->service_is_ready()) {
    emit log("WARN", "GOSTART: /mission/gostart/start 없음 (로봇 luco3dnav 가 GOSTART 추가 버전인지 확인)");
    return;
  }
  callStart(gostart_start_, "GOSTART");
}

void RobotLink::sendGoto(double x, double y, double yaw)
{
  if (goto_pub_->get_subscription_count() == 0) {
    emit log("WARN", "GOTO: /mission/goto 를 받는 노드가 없음");
    return;
  }
  geometry_msgs::msg::PoseStamped p;
  p.header.frame_id = "map";
  p.header.stamp = node_->now();
  p.pose.position.x = x;
  p.pose.position.y = y;
  p.pose.orientation.z = std::sin(yaw / 2.0);
  p.pose.orientation.w = std::cos(yaw / 2.0);
  goto_pub_->publish(p);
  emit log("INFO", QString("GOTO 목표: x %1  y %2  정면 %3°")
    .arg(x, 0, 'f', 2).arg(y, 0, 'f', 2).arg(yaw * 180.0 / M_PI, 0, 'f', 0));
}

bool RobotLink::nav3dActive() const
{
  if (navActive()) {
    return true;
  }
  QString s = missionStatus();
  if (s.startsWith(kGotoPrefix)) {
    s = gotoState();
    return s == "localizing" || s == "waiting_nav" || s == "ready" || s.startsWith("navigating");
  }
  return s == "localizing" || s == "waiting_nav" || s.startsWith("navigating");
}

QString RobotLink::laneStatus() const
{
  return node_->count_publishers(kLaneTopic) > 0 ? lane_status_ : QString();
}

bool RobotLink::laneActive() const
{
  return runningState(laneStatus());
}

QString RobotLink::plannerState() const
{
  return fresh(planner_age_, kPlannerAliveMs) ? planner_state_ : QString();
}

bool RobotLink::plannerActive() const
{
  const QString s = plannerState();
  return !s.isEmpty() && s != "IDLE" && s != "DONE" && s != "FAILED" && s != "ESTOP";
}

qint64 RobotLink::plannerStateMs() const
{
  return planner_since_.isValid() ? planner_since_.elapsed() : 0;
}

int RobotLink::estop() const
{
  if (node_->count_publishers("/estop") == 0) {
    return -1;
  }
  return estop_pressed_ ? 1 : 0;
}

QString RobotLink::guardState() const
{
  return fresh(guard_age_, kAliveMs) ? guard_state_ : QString();
}

void RobotLink::startCalib(const QString & mode)
{
  const auto it = calib_.find(mode);
  if (it == calib_.end()) {
    return;
  }
  if (calibRunning()) {
    emit log("WARN", "보정: 이미 재는 중");
  } else if (!it->second->service_is_ready()) {
    emit log("WARN", QString("보정: %1 없음 (로봇 lane_nav camera_calib_tf / bringup lane_calib_tf 확인)")
      .arg(it->second->get_service_name()));
  } else {
    callStart(it->second, "보정");
  }
}

bool RobotLink::calibAvailable(const QString & mode) const
{
  const auto it = calib_.find(mode);
  return it != calib_.end() && it->second->service_is_ready();
}

QString RobotLink::calibStatus() const
{
  return node_->count_publishers(kCalibTopic) > 0 ? calib_status_ : QString();
}

bool RobotLink::calibRunning() const
{
  return calibStatus().startsWith("running");
}

bool RobotLink::boxActive() const
{
  return node_->count_publishers(kBoxStateTopic) > 0 && box_state_ == "active";
}

bool RobotLink::visionActive() const
{
  return node_->count_publishers(kVisionStateTopic) > 0 && vision_state_ == "active";
}

QString RobotLink::visionStatus() const
{
  return node_->count_publishers(kVisionStatusTopic) > 0 ? vision_status_ : QString();
}

QString RobotLink::laneDriveMode() const
{
  return node_->count_publishers(kLaneModeTopic) > 0 ? lane_mode_ : QString();
}

bool RobotLink::laneDriveAvailable() const {return lane_params_->service_is_ready();}

void RobotLink::setLaneDriveMode(const QString & mode)
{
  if (!lane_params_->service_is_ready()) {
    emit log("WARN", "lane: /lane_drive 없음 (로봇 lane_nav drive.launch.py / bringup with_lane 확인)");
    return;
  }
  lane_params_->set_parameters(
    {rclcpp::Parameter("drive_mode", mode.toStdString())},
    [this, mode](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> f) {
      const auto r = f.get();
      if (r.empty() || !r[0].successful) {
        emit log("WARN", QString("lane: 주행 모드 %1 거절: %2").arg(
          mode, r.empty() ? QString("응답 없음") : QString::fromStdString(r[0].reason)));
      }
    });
}

bool RobotLink::baseAlive() const {return fresh(odom_age_, kAliveMs);}

bool RobotLink::joystickActive() const {return fresh(joy_age_, 300);}

void RobotLink::sendCancels()
{
  // 바깥쪽부터: Task Planner -> 3D 미션 -> Nav2 목표
  // (Nav2 목표만 취소하면 미션이 실패로 보고 다시 보내고, 미션만 취소하면 플래너가 FAILED 로 감)
  if (plannerActive() && planner_cancel_->service_is_ready()) {
    planner_cancel_->async_send_request(
      std::make_shared<Trigger::Request>(), [](rclcpp::Client<Trigger>::SharedFuture) {});
    stop_had_target_ = true;
  }
  // planner 없이 /lane_drive/start 로 시작한 차선 주행 (planner 가 돌리는 중이면 planner cancel 이 멈춤)
  if (!plannerActive() && laneActive() && lane_cancel_->service_is_ready()) {
    lane_cancel_->async_send_request(
      std::make_shared<Trigger::Request>(), [](rclcpp::Client<Trigger>::SharedFuture) {});
    stop_had_target_ = true;
  }
  if (missionActive() && mission_cancel_->service_is_ready()) {
    mission_cancel_->async_send_request(
      std::make_shared<Trigger::Request>(), [](rclcpp::Client<Trigger>::SharedFuture) {});
    stop_had_target_ = true;
  }
  for (auto & a : actions_) {
    if (a.cancel->service_is_ready()) {
      // goal_id와 stamp가 모두 0이면 모든 목표 취소
      a.cancel->async_send_request(
        std::make_shared<CancelGoal::Request>(), [](rclcpp::Client<CancelGoal>::SharedFuture) {});
    }
  }
  stop_had_target_ |= navActive();
  resend_timer_.start();
}

void RobotLink::stopAll()
{
  planner_cancel_->prune_pending_requests();
  lane_cancel_->prune_pending_requests();
  mission_cancel_->prune_pending_requests();
  for (auto & a : actions_) {
    a.cancel->prune_pending_requests();
  }
  stop_had_target_ = false;
  stop_timer_.start();
  sendCancels();
}

void RobotLink::tickStop()
{
  if (!stopping()) {
    return;
  }
  const bool active = navActive() || missionActive() || plannerActive() || laneActive();
  if (!active && stop_timer_.elapsed() >= kStopMinMs) {
    stop_timer_.invalidate();
    emit log("INFO", stop_had_target_ ? "STOP 완료: Task Planner / 미션 / Nav2 취소 확인" :
      "STOP: 취소할 Task Planner / 미션 / Nav2 목표 없음");
    return;
  }
  if (stop_timer_.elapsed() >= kStopTimeoutMs) {
    stop_timer_.invalidate();
    emit log("ERROR", "STOP 실패: Task Planner / 미션 / Nav2 가 아직 동작 중! 조이스틱이나 비상정지를 쓰세요");
    return;
  }
  if (active && resend_timer_.elapsed() >= kResendMs) {
    sendCancels();
  }
}

void RobotLink::startMission()
{
  if (!planner_start_->service_is_ready()) {
    emit log("WARN", "START: Task Planner 없음 (로봇에서 ros2 run luco_taskplanner planner)");
    return;
  }
  callStart(planner_start_, "START");
}

void RobotLink::startVision()
{
  if (!vision_start_->service_is_ready()) {
    emit log("WARN", "VISION: /task_planner/vision/start 없음 (FlexBE 플래너: ros2 launch luco_taskplanner flexbe_mission.launch.py)");
    return;
  }
  callStart(vision_start_, "VISION");   // 4단계가 아니거나 이미 탐지 중이면 로봇이 거절 (로그에 이유)
}

void RobotLink::resetPlanner()
{
  if (!planner_cancel_->service_is_ready()) {
    emit log("WARN", "RESET: Task Planner 없음");
    return;
  }
  planner_cancel_->async_send_request(
    std::make_shared<Trigger::Request>(), [this](rclcpp::Client<Trigger>::SharedFuture f) {
      emit log("INFO", "RESET: " + QString::fromStdString(f.get()->message));
    });
}

void RobotLink::addStep(const QString & name)
{
  steps_[name] = node_->create_client<Trigger>("/task_planner/step/" + name.toLower().toStdString());
}

void RobotLink::runStep(const QString & name)
{
  const auto it = steps_.find(name);
  if (it == steps_.end()) {
    emit log("WARN", "STEP: 목록에서 실행할 단계를 고르세요");
  } else if (!it->second->service_is_ready()) {
    emit log("WARN", QString("STEP %1: Task Planner 없음 (%2)").arg(name, it->second->get_service_name()));
  } else {
    callStart(it->second, "STEP " + name);
  }
}

void RobotLink::callStart(const rclcpp::Client<Trigger>::SharedPtr & client, const QString & what)
{
  if (stopping()) {
    emit log("WARN", what + ": STOP 처리 중, 잠시 뒤 다시 누르세요");
    return;
  }
  client->async_send_request(
    std::make_shared<Trigger::Request>(), [this, what](rclcpp::Client<Trigger>::SharedFuture f) {
      const auto r = f.get();
      emit log(r->success ? "INFO" : "WARN", what + ": " + QString::fromStdString(r->message));
    });
}
