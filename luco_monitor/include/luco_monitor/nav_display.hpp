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
  // lane_active: 2D 차선 주행 중 (lucoCV lane_drive). 차선 지도(/lane_grid)와 경로(/lane/path)를 겹쳐 그림.
  //   map -> odom TF 가 있으면 3D 지도 위에, 없으면(차선 구역이 3D 지도 밖 등) odom 기준으로 차선 지도만
  void update(bool nav_active, bool lane_active = false);
  // 라이다 점 구독 켜기 / 끄기 (3D 주행 중에만 켜서 와이파이를 아낌, 약 1 MB/s).
  // 끄면 구독 자체를 없애므로 로봇도 이 PC로 보내지 않음. 꺼질 때는 kCloudHoldMs 동안 기다렸다가 끔
  void setCloudWanted(bool wanted);
  // true: 라이다 점을 여기서 받지 않음 (RViz 화면이 대신 받음 -> 같은 점을 두 번 받지 않게)
  void setCloudPaused(bool paused) {cloud_paused_ = paused;}
  // 지금 라이다 점을 받아야 하는 때인지 (3D 주행 중 + 끝난 뒤 kCloudHoldMs). RViz 의 LidarCloud 를 이것에 맞춰 켬
  bool cloudActive() const {return cloud_active_;}
  bool localized() const {return localized_;}

private:
  void onMap(const nav_msgs::msg::OccupancyGrid & msg);
  void onPlan(const nav_msgs::msg::Path & msg);
  void onCloud(const sensor_msgs::msg::PointCloud2 & msg);
  void onLaneGrid();
  bool updateLane(bool lane_active);   // true: odom 기준 화면을 그렸음 (나머지 갱신 건너뜀)
  bool stillAtIdentity() const;

  rclcpp::Node::SharedPtr node_;
  MapView * view_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  std::string map_frame_, base_frame_, lio_frame_, odom_frame_;
  double cloud_min_z_, cloud_max_z_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  std::string cloud_topic_;
  bool cloud_always_ = false;
  bool cloud_active_ = false;
  bool cloud_paused_ = false;   // true: 미션과 상관없이 항상 받음 (파라미터 cloud_always)
  QElapsedTimer cloud_unwanted_;   // 3D 주행이 끝난 뒤 지난 시간
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr lane_grid_sub_, lane_known_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr lane_path_sub_;
  nav_msgs::msg::OccupancyGrid lane_grid_, lane_known_;
  QImage lane_image_;          // 투명 바탕: 본 칸 옅은 파랑, 벽 주황
  MapView::Pose lane_origin_;  // odom 기준
  double lane_res_ = 0.02;
  QPolygonF lane_path_;        // odom 기준
  QElapsedTimer lane_age_;
  bool lane_shown_ = false;

  tf2::TimePoint last_tf_stamp_{};
  QElapsedTimer tf_age_;      // 위치(TF)가 마지막으로 바뀐 뒤 지난 시간 (이 PC 시계 -> 로봇과 시계가 달라도 됨)
  QElapsedTimer plan_age_;
  QElapsedTimer cloud_age_;
  bool localized_ = false;
};
