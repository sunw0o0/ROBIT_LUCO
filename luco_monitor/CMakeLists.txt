cmake_minimum_required(VERSION 3.16)
project(luco_monitor LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Qt: .ui 파일과 Q_OBJECT 자동 처리
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTOUIC_SEARCH_PATHS ${CMAKE_CURRENT_SOURCE_DIR}/ui)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
set(MSG_PACKAGES action_msgs geometry_msgs nav_msgs sensor_msgs std_msgs std_srvs)
foreach(pkg ${MSG_PACKAGES})
  find_package(${pkg} REQUIRED)
endforeach()
find_package(QT NAMES Qt6 Qt5 REQUIRED COMPONENTS Widgets)
find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Widgets)

add_executable(luco_monitor
  src/main.cpp
  src/camera_feed.cpp
  src/mainwindow.cpp
  src/map_view.cpp
  src/nav_display.cpp
  src/robot_link.cpp
  src/video_letterbox.cpp
  include/luco_monitor/camera_feed.hpp
  include/luco_monitor/mainwindow.hpp
  include/luco_monitor/map_view.hpp
  include/luco_monitor/nav_display.hpp
  include/luco_monitor/robot_link.hpp
  include/luco_monitor/theme.hpp
  include/luco_monitor/video_letterbox.hpp
  ui/mainwindow.ui
)
target_include_directories(luco_monitor PRIVATE include)
target_link_libraries(luco_monitor
  Qt${QT_VERSION_MAJOR}::Widgets
  rclcpp::rclcpp
  tf2::tf2
  tf2_ros::tf2_ros
)
foreach(pkg ${MSG_PACKAGES})
  target_link_libraries(luco_monitor ${${pkg}_TARGETS})
endforeach()
if(APPLE)
  # 메시지 패키지의 파이썬용 라이브러리까지 링크되면 맥에서는 실행하자마자 죽음 -> 안 쓰는 라이브러리 제외
  target_link_options(luco_monitor PRIVATE -Wl,-dead_strip_dylibs)
endif()

install(TARGETS luco_monitor DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
