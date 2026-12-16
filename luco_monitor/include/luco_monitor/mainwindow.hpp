#pragma once

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include <QElapsedTimer>
#include <QLabel>
#include <QMainWindow>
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
  QString stepName(int row) const;        // 단계 목록 한 줄의 이름 (예: NAV_TO_ZONE)
  void showMissionStep(const QString & status);   // 실행 중인 단계를 굵게
  void swapMapAndMain();                  // 지도 더블 클릭: CAM_MAIN과 자리 바꾸기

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
  // 큰 칸(CAM_MAIN)에 보일 영상: 0 = 차선 검출(LANE), 1 = 손목(ARM), 2 = 헤드(HEAD). 아래 두 칸은 항상 헤드 / 손목 원본
  void setMainView(int index);
  std::vector<std::pair<QString, std::string>> main_sources_;   // (이름, 토픽)
  QTimer status_timer_;
  bool map_large_ = false;
  int mission_row_ = 0;      // 마지막으로 실행한 단계 (목록의 줄 번호)

  QTimer uptime_timer_;
  QElapsedTimer uptime_;
};
