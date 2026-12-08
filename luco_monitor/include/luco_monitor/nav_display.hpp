#pragma once

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <QElapsedTimer>

#include <memory>
#include <string>

#include "luco_monitor/map_view.hpp"

// 지도, 위치(TF), 경로, 라이다 점을 구독해서 MapView에 넘김
class NavDisplay
{
public:
  NavDisplay(rclcpp::Node::SharedPtr node, MapView * view);

  // 주기적으로 호출 (10 Hz). nav_active: Nav2가 주행 중인지 (아니면 지난 경로를 지움)
  void update(bool nav_active);
  bool localized() const {return localized_;}

private:
  void onMap(const nav_msgs::msg::OccupancyGrid & msg);
  void onPlan(const nav_msgs::msg::Path & msg);
  void onCloud(const sensor_msgs::msg::PointCloud2 & msg);
  bool stillAtIdentity() const;

  rclcpp::Node::SharedPtr node_;
  MapView * view_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  std::string map_frame_, base_frame_, lio_frame_;
  double cloud_min_z_, cloud_max_z_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;

  tf2::TimePoint last_tf_stamp_{};
  QElapsedTimer tf_age_;      // 위치(TF)가 마지막으로 바뀐 뒤 지난 시간 (이 PC 시계 -> 로봇과 시계가 달라도 됨)
  QElapsedTimer plan_age_;
  QElapsedTimer cloud_age_;
  bool localized_ = false;
};
