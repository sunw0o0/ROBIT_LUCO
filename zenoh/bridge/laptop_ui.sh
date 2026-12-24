#!/bin/bash
# [bridge] 노트북에서 실행: tf_static 모음 노드 -> zenoh bridge -> luco_monitor 순서로 띄움. UI 를 닫으면 다 꺼짐.
# 로봇에서 bringup(평소대로) 과 robot_bridge.sh 가 켜져 있어야 함.
# luco_net.sh 를 source 한 터미널이면 안 됨 (도메인 79 로 로봇에 직접도 붙어서 데이터가 두 길로 옴) -> 새 터미널에서
#
# 바꿀 수 있는 값: LUCO_ROBOT_IP (기본 192.168.0.68), LUCO_WS (기본: 이 저장소가 든 워크스페이스)
# bridge 프로그램: PATH 에 없으면 이 폴더에 복사해 둘 것
#   scp robit@192.168.0.68:/usr/bin/zenoh-bridge-ros2dds .
D="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROBOT_IP=${LUCO_ROBOT_IP:-192.168.0.68}
WS=${LUCO_WS:-$(cd "$D/../../../.." && pwd)}
if [ "$ROS_DOMAIN_ID" = "79" ]; then echo "이 터미널은 도메인 79 (luco_net.sh?). 새 터미널에서 실행하세요"; exit 1; fi
BRIDGE_BIN=$(command -v zenoh-bridge-ros2dds || echo "$D/zenoh-bridge-ros2dds")
[ -x "$BRIDGE_BIN" ] || { echo "zenoh-bridge-ros2dds 가 없음. 위 주석의 scp 로 이 폴더에 복사"; exit 1; }

source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash" || { echo "$WS/install/setup.bash 없음 (LUCO_WS 확인)"; exit 1; }
# 노트북 안에서만 쓰는 도메인 80 (로봇 79 와 DDS 로 직접 붙지 않게)
export ROS_DOMAIN_ID=80 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset CYCLONEDDS_URI

# 로봇 IP 를 설정에 넣은 임시 복사본
CFG=$(mktemp --suffix=.json5)
sed "s#tcp/192.168.0.68:7447#tcp/$ROBOT_IP:7447#" "$D/laptop_bridge.json5" > "$CFG"

# 1) /tf_static 모음 노드를 bridge 보다 먼저 (bridge 연결 순간 들어오는 /tf_static 을 전부 받으려고)
python3 "$D/tf_static_relay.py" > /tmp/luco_tf_static_relay.log 2>&1 &
RELAY=$!
sleep 2
# 2) bridge
ROS_DISTRO=jazzy RUST_LOG=warn "$BRIDGE_BIN" -c "$CFG" > /tmp/luco_laptop_bridge.log 2>&1 &
BRIDGE=$!
trap 'kill $BRIDGE $RELAY 2>/dev/null; sleep 1; kill -9 $BRIDGE $RELAY 2>/dev/null; rm -f "$CFG"' EXIT
echo "bridge pid=$BRIDGE, tf_static_relay pid=$RELAY (로그: /tmp/luco_*.log). 로봇 bridge 연결 대기..."
for i in $(seq 1 60); do
  kill -0 $BRIDGE 2>/dev/null || { echo "bridge 가 종료됨:"; tail -3 /tmp/luco_laptop_bridge.log; exit 1; }
  ss -tn 2>/dev/null | grep -q "$ROBOT_IP:7447" && { echo "로봇 bridge 연결됨"; break; }
  [ $((i % 5)) = 0 ] && echo "  아직 연결 안 됨 (로봇에서 robot_bridge.sh 켰나?) ${i}s"
  sleep 1
done
ss -tn 2>/dev/null | grep -q "$ROBOT_IP:7447" || { echo "60 초 동안 로봇 bridge 에 연결 못 함"; exit 1; }
sleep 3
tail -1 /tmp/luco_tf_static_relay.log
# 3) UI
ros2 run luco_monitor luco_monitor "$@"
