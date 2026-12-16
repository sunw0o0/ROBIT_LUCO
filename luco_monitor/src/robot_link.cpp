#include "luco_monitor/robot_link.hpp"

#include <cmath>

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
  const QString s = missionStatus();
  return !s.isEmpty() && s != "waiting_start" && !s.startsWith("succeeded") && !s.startsWith("failed");
}

bool RobotLink::nav3dActive() const
{
  if (navActive()) {
    return true;
  }
  const QString s = missionStatus();
  return s == "localizing" || s == "waiting_nav" || s.startsWith("navigating");
}

QString RobotLink::laneStatus() const
{
  return node_->count_publishers(kLaneTopic) > 0 ? lane_status_ : QString();
}

bool RobotLink::laneActive() const
{
  const QString s = laneStatus();
  return !s.isEmpty() && s != "waiting_start" && !s.startsWith("succeeded") && !s.startsWith("failed");
}

QString RobotLink::guardState() const
{
  return fresh(guard_age_, kAliveMs) ? guard_state_ : QString();
}

bool RobotLink::baseAlive() const {return fresh(odom_age_, kAliveMs);}

bool RobotLink::joystickActive() const {return fresh(joy_age_, 300);}

void RobotLink::sendCancels()
{
  // 미션 먼저: Nav2 목표만 취소하면 미션이 실패로 보고 다시 보냄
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
  const bool active = navActive() || missionActive();
  if (!active && stop_timer_.elapsed() >= kStopMinMs) {
    stop_timer_.invalidate();
    emit log("INFO", stop_had_target_ ? "STOP 완료: Nav2 / 미션 취소 확인" :
      "STOP: 취소할 Nav2 목표 / 미션 없음");
    return;
  }
  if (stop_timer_.elapsed() >= kStopTimeoutMs) {
    stop_timer_.invalidate();
    emit log("ERROR", "STOP 실패: Nav2 / 미션이 아직 동작 중! 조이스틱이나 비상정지를 쓰세요");
    return;
  }
  if (active && resend_timer_.elapsed() >= kResendMs) {
    sendCancels();
  }
}

void RobotLink::startMission()
{
  if (!mission_start_->service_is_ready()) {
    emit log("WARN", "START: 대기 중인 미션 없음 (로봇에서 bringup_luco 가 켜져 있는지 확인)");
    return;
  }
  callStart(mission_start_, "START");
}

void RobotLink::addStep(const QString & name)
{
  steps_[name] = node_->create_client<Trigger>("/mission/step/" + name.toLower().toStdString());
}

void RobotLink::runStep(const QString & name)
{
  const auto it = steps_.find(name);
  if (it == steps_.end()) {
    emit log("WARN", "STEP: 목록에서 실행할 단계를 고르세요");
  } else if (!it->second->service_is_ready()) {
    emit log("WARN", QString("STEP %1: 연결된 노드 없음 (%2)").arg(name, it->second->get_service_name()));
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
