#include <rclcpp/rclcpp.hpp>

#include <QApplication>
#include <QTimer>

#include <csignal>

#include "luco_monitor/mainwindow.hpp"
#include "luco_monitor/theme.hpp"

namespace
{
volatile std::sig_atomic_t g_quit = 0;
void onSignal(int) {g_quit = 1;}
}  // namespace

int main(int argc, char * argv[])
{
  // Ctrl+C를 rclcpp가 처리하면 창보다 ROS가 먼저 닫혀서 화면 타이머가 예외로 죽음 -> 직접 받아 창부터 닫음
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);
#ifdef LUCO_WITH_RVIZ
  // RViz(Ogre)는 Wayland 창에 못 그림 -> rviz2 처럼 XWayland(xcb)로 띄움
  if (!qEnvironmentVariableIsSet("QT_QPA_PLATFORM") && qEnvironmentVariableIsSet("WAYLAND_DISPLAY")) {
    qputenv("QT_QPA_PLATFORM", "xcb");
  }
#endif
  QApplication app(argc, argv);

  // 바탕화면이 다크 모드여도 항상 같은 밝은 회색 화면으로 표시
  luco_monitor::applyLightTheme(app);

  auto node = std::make_shared<rclcpp::Node>("luco_monitor");

  MainWindow window(node);
  window.show();

  // Qt 화면과 ROS를 함께 돌리기: 20 ms마다 ROS 콜백(토픽 수신 등)을 처리
  // 터미널에서 Ctrl+C를 누르면 창을 닫고 ROS를 종료
  QTimer ros_timer;
  QObject::connect(&ros_timer, &QTimer::timeout, [&app, node]() {
    if (g_quit || !rclcpp::ok()) {
      app.quit();
      return;
    }
    rclcpp::spin_some(node);
  });
  ros_timer.start(20);

  const int ret = app.exec();
  rclcpp::shutdown();
  return ret;
}
