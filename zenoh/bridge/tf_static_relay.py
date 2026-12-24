#!/usr/bin/env python3
"""노트북 쪽 /tf_static 모음 노드 (zenoh bridge 용).

문제: 로봇에서는 /tf_static 을 노드 6개가 각자 1개씩 저장(TRANSIENT_LOCAL)해 두는데,
      bridge 를 거치면 노트북 쪽 대리 publisher 하나가 마지막 1개만 저장한다.
      -> 늦게 켜진 RViz 는 프레임 18개 중 일부만 받는다.
해결: 이 노드를 bridge 보다 먼저 켜 두면, bridge 가 연결되는 순간 로봇에 저장된
      /tf_static 이 전부 들어온다. 그걸 프레임별로 모아서 메시지 하나로 합쳐
      다시 /tf_static 으로 내보낸다 (저장 1칸이어도 전부 들어 있음).

- 노트북 bridge 설정의 publishers 에 /tf_static 이 없으므로 로봇으로 되돌아가지 않는다.
- 자기가 보낸 메시지도 다시 받지만 새 프레임이 없으면 다시 보내지 않는다.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from tf2_msgs.msg import TFMessage


class TfStaticRelay(Node):
    def __init__(self):
        super().__init__('tf_static_relay')
        latched_in = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=ReliabilityPolicy.RELIABLE)
        latched_out = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
        self.frames = {}  # child_frame_id -> TransformStamped
        self.pub = self.create_publisher(TFMessage, '/tf_static', latched_out)
        self.create_subscription(TFMessage, '/tf_static', self.on_msg, latched_in)

    def on_msg(self, msg):
        changed = False
        for t in msg.transforms:
            old = self.frames.get(t.child_frame_id)
            if old is None or old.header.frame_id != t.header.frame_id or old.transform != t.transform:
                self.frames[t.child_frame_id] = t
                changed = True
        if changed:
            self.pub.publish(TFMessage(transforms=list(self.frames.values())))
            self.get_logger().info(f'/tf_static 프레임 {len(self.frames)}개 모아서 다시 보냄')


def main():
    rclpy.init()
    node = TfStaticRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
