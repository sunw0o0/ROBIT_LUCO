#!/bin/bash
# [bridge] 로봇에서 실행: 평소 bringup(Cyclone) 을 켠 다음, 다른 터미널에서. 끄기 = Ctrl+C (안 꺼지면 kill -9 <pid>)
# 기존 설정은 안 바꿈. 이 bridge 만 cyclonedds_bridge.xml(멀티캐스트 끈 복사본)을 씀.
# bringup 을 껐다 켜면 이 bridge 와 노트북 bridge 도 다시 켤 것 (안 그러면 데이터가 중복됨)
D="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
command -v zenoh-bridge-ros2dds >/dev/null || { echo "zenoh-bridge-ros2dds 가 없음"; exit 1; }
export ROS_DOMAIN_ID=79 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DISTRO=jazzy
export CYCLONEDDS_URI=file://$D/cyclonedds_bridge.xml
export RUST_LOG=${RUST_LOG:-warn}
exec zenoh-bridge-ros2dds -c "$D/robot_bridge.json5"
