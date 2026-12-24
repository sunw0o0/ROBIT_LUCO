#!/bin/bash
# [rmw_zenoh] 노트북에서 실행: Zenoh router 를 켜고(로봇 router 에 접속) luco_monitor 를 rmw_zenoh 로 띄움.
# 로봇에서 robot_bringup.sh (router + bringup) 이 먼저 켜져 있어야 함.
#
#   ./laptop_ui.sh            UI 실행 (UI 를 닫으면 이 스크립트가 켠 router 도 꺼짐)
#   ./laptop_ui.sh --check    연결 확인만 하고 끝냄 (UI 안 띄움)
#
# 바꿀 수 있는 값 (먼저 export):
#   LUCO_ROBOT_IP   로봇 IP            (기본 192.168.0.68)
#   LUCO_DOMAIN_ID  ROS_DOMAIN_ID      (기본 79, 로봇 ~/.bashrc 와 같아야 함)
#   LUCO_WS         UI 워크스페이스    (기본: 이 저장소가 들어 있는 워크스페이스, 예 ~/test_ws)
# luco_net.sh 를 source 한 터미널에서도 돌아감 (Cyclone 설정을 이 스크립트 안에서만 지움).

ROBOT_IP=${LUCO_ROBOT_IP:-192.168.0.68}
DOMAIN=${LUCO_DOMAIN_ID:-79}
D="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS=${LUCO_WS:-$(cd "$D/../../../.." && pwd)}
LOG=/tmp/luco_laptop_router.log
CHECK_ONLY=0
[ "$1" = "--check" ] && { CHECK_ONLY=1; shift; }

source /opt/ros/jazzy/setup.bash

# 0) rmw_zenoh 설치 확인
if [ ! -d /opt/ros/jazzy/share/rmw_zenoh_cpp ]; then
  echo "rmw_zenoh 가 없음. 설치: sudo apt update && sudo apt install ros-jazzy-rmw-zenoh-cpp"
  exit 1
fi

# 1) 로봇 router 가 열려 있나 (7447)
if ! timeout 3 bash -c "</dev/tcp/$ROBOT_IP/7447" 2>/dev/null; then
  echo "로봇 $ROBOT_IP:7447 에 연결 안 됨. 확인할 것:"
  echo "  - ping $ROBOT_IP 가 되나 (같은 와이파이인가)"
  echo "  - 로봇에서 robot_bringup.sh (또는 ros2 run rmw_zenoh_cpp rmw_zenohd) 가 켜져 있나"
  exit 1
fi

# 2) 노트북 router: 이미 있으면 그대로 쓰고, 없으면 켬 (로봇 router 에 접속)
STARTED_ROUTER=""
if pgrep -x rmw_zenohd >/dev/null; then
  echo "노트북 router 가 이미 켜져 있음 (pid $(pgrep -x rmw_zenohd)). 그대로 씀"
else
  # ros2 run 을 거치지 않고 router 프로그램을 직접 실행 (그래야 끝날 때 router 까지 확실히 꺼짐)
  ZENOH_CONFIG_OVERRIDE="connect/endpoints=[\"tcp/$ROBOT_IP:7447\"]" \
    /opt/ros/jazzy/lib/rmw_zenoh_cpp/rmw_zenohd > "$LOG" 2>&1 &
  STARTED_ROUTER=$!
  trap 'kill $STARTED_ROUTER 2>/dev/null' EXIT
  echo "노트북 router 켬 (로그: $LOG)"
fi

# 3) router 끼리 연결될 때까지 기다림
for i in $(seq 1 15); do
  ss -tn 2>/dev/null | grep -q "$ROBOT_IP:7447" && break
  sleep 1
done
if ! ss -tn 2>/dev/null | grep -q "$ROBOT_IP:7447"; then
  echo "15 초 동안 로봇 router 와 연결 안 됨. 노트북 router 로그:"; tail -5 "$LOG" 2>/dev/null
  exit 1
fi
echo "로봇 router 와 연결됨 ($ROBOT_IP:7447)"

# 4) UI 환경: rmw_zenoh + 도메인. router 용 설정과 Cyclone 설정은 지움 (섞이면 UI 에 아무것도 안 뜸)
unset ZENOH_CONFIG_OVERRIDE CYCLONEDDS_URI ROS_AUTOMATIC_DISCOVERY_RANGE ROS_LOCALHOST_ONLY
export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=$DOMAIN

if [ $CHECK_ONLY = 1 ]; then
  n=$(timeout 15 ros2 node list --no-daemon 2>/dev/null | wc -l)
  echo "로봇 쪽 노드 ${n}개 보임 (도메인 $DOMAIN). bringup 이 켜져 있으면 수십 개가 정상"
  exit 0
fi

if [ ! -f "$WS/install/setup.bash" ]; then
  echo "$WS/install/setup.bash 가 없음. luco_monitor 를 빌드했는지, LUCO_WS 가 맞는지 확인"
  exit 1
fi
source "$WS/install/setup.bash"
echo "luco_monitor 실행 (rmw_zenoh, 도메인 $DOMAIN)"
ros2 run luco_monitor luco_monitor "$@"
