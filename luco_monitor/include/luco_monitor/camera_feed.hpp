#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>

#include <QElapsedTimer>
#include <QGroupBox>
#include <QLabel>
#include <QString>

#include <string>

// 압축 영상(JPEG/PNG) 토픽 하나를 구독해서 영상 칸(QLabel)에 표시
class CameraFeed
{
public:
  // topic이 비어 있으면 구독하지 않음. name은 칸 제목 (예: CAM_MAIN)
  CameraFeed(
    rclcpp::Node::SharedPtr node, const std::string & topic, const QString & name,
    QGroupBox * box, QLabel * view);

  // 주기적으로 호출 (10 Hz): 영상이 끊기면 NO SIGNAL, 1초마다 제목의 fps 갱신
  void update();
  // 구독 토픽 / 칸 제목 바꾸기 (같으면 아무것도 안 함). 예: 차선 주행 중에는 CAM_MAIN 을 차선 디버그 영상으로
  void setTopic(const std::string & topic);
  void setName(const QString & name);
  // true: 영상이 끊겨도 NO SIGNAL 대신 마지막 화면을 그대로 둠 (예: VISION 판정이 끝난 화면)
  void setHoldLast(bool hold) {hold_last_ = hold;}

private:
  void onImage(const sensor_msgs::msg::CompressedImage & msg);

  rclcpp::Node::SharedPtr node_;
  QString name_;
  std::string topic_;
  QGroupBox * box_;
  QLabel * view_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr sub_;

  QElapsedTimer frame_age_;   // 마지막 영상을 받은 뒤 지난 시간 (이 PC 시계)
  QElapsedTimer fps_window_;
  int frames_ = 0;
  bool hold_last_ = false;
};
