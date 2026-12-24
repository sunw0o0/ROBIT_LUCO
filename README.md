# ROBIT_LUCO

## Zenoh 통신 (rmw_zenoh)

### 설치 (처음 한 번, 로봇과 노트북 둘 다)

```bash
sudo apt update
sudo apt install ros-jazzy-rmw-zenoh-cpp
```

### 로봇 터미널 1: router

```bash
source /opt/ros/jazzy/setup.bash
ros2 run rmw_zenoh_cpp rmw_zenohd
```

### 로봇 터미널 2: bringup

```bash
can_luco
sb_luco
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
bringup_luco
```

### 노트북 터미널 1: router

```bash
source /opt/ros/jazzy/setup.bash
export ZENOH_CONFIG_OVERRIDE='connect/endpoints=["tcp/192.168.0.68:7447"]'
ros2 run rmw_zenoh_cpp rmw_zenohd
```

### 노트북 터미널 2: UI (새 터미널)

```bash
source /opt/ros/jazzy/setup.bash
source ~/test_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ROS_DOMAIN_ID=79
ros2 run luco_monitor luco_monitor
```
