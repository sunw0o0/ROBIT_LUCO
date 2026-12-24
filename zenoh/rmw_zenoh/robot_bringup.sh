#!/bin/bash
# [rmw_zenoh] 로봇에서 실행: Zenoh router 를 켜고 bringup_luco 를 rmw_zenoh 로 실행.
# 기존 설정(~/.bashrc, cyclonedds_wifi.xml, luco_bringup)은 하나도 안 바꿈. 이 터미널만 Zenoh.
#
#   ./robot_bringup.sh                 bringup (luco.launch.py 인자 그대로 넘김, 예: pan_dxl:=false)
#
# 주의
#   - 이 bringup 은 Cyclone 을 쓰는 팀원에게 안 보임. 쓰기 전에 팀에 알릴 것
#   - Cyclone bringup 이 켜져 있으면 먼저 끌 것 (모터, 카메라를 동시에 못 잡음)
#   - 재부팅 뒤에는 CAN 먼저: can_luco
#   - bringup 을 꺼도 router 는 남겨 둠 (다시 켤 때 그대로 씀). 끄려면: pkill -x rmw_zenohd

source /opt/ros/jazzy/setup.bash
source ~/luco_ws/install/setup.bash
LOG=/tmp/luco_rmw_zenohd.log

if ip link show can0 2>/dev/null | grep -q "state DOWN"; then
  echo "can0 가 꺼져 있음 (재부팅 후?). 먼저 can_luco 를 실행하세요"; exit 1
fi

# 1) router: 없으면 켬 (bringup 과 따로 살아 있게 setsid)
if pgrep -x rmw_zenohd >/dev/null; then
  echo "router 가 이미 켜져 있음 (pid $(pgrep -x rmw_zenohd))"
else
  setsid /opt/ros/jazzy/lib/rmw_zenoh_cpp/rmw_zenohd > "$LOG" 2>&1 < /dev/null &
  for i in $(seq 1 10); do ss -ltn | grep -q ":7447 " && break; sleep 0.5; done
  ss -ltn | grep -q ":7447 " || { echo "router 가 안 켜짐. 로그:"; tail -5 "$LOG"; exit 1; }
  echo "router 켬 (로그: $LOG)"
fi

# 2) bringup 을 rmw_zenoh 로 (도메인은 ~/.bashrc 의 79)
unset ZENOH_CONFIG_OVERRIDE
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
echo "bringup_luco 실행: RMW=$RMW_IMPLEMENTATION, ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
exec ros2 launch luco_bringup luco.launch.py "$@"
