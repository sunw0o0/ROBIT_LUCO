"""
가짜 팔 노드 (mock_arm) - 진짜 팔 노드가 생기기 전에 task planner 흐름을 시험하는 용도.

★ 로봇팔은 전혀 움직이지 않음. U2D2 / 모터 / 토픽 /arm_controller 등 아무것도 건드리지 않음.
  서비스와 상태 토픽만 진짜 팔 노드인 "척" 한다.

팔 담당에게: 진짜 노드도 아래 약속(서비스 2개 + 상태 토픽 1개)만 똑같이 지키면 planner 에 바로 붙는다.
  이 파일의 run_steps 안 "time.sleep 으로 기다리는 부분" 을 진짜 팔 동작으로 바꾸면 됨.
  자세한 약속: ARM_INTERFACE.md

제공하는 미션 (planner STAGES 와 같은 주소)
  /arm/grasp_supply/start   (std_srvs/Trigger)  구호물품 상자 파지 시작
  /arm/grasp_supply/cancel  (std_srvs/Trigger)  취소
  /arm/grasp_supply/status  (std_msgs/String, TRANSIENT_LOCAL)
  /arm/victim_box/start | cancel | status       victim box 미션 (같은 형식)

파라미터
  step_sec (1.0)        중간 단계 하나에 걸리는 가짜 시간(s)
  result ('succeeded')  마지막에 낼 결과. 'failed' 로 두면 실패 흐름 시험 ('failed: mock failure' 를 냄)
  reject (false)        true 면 start 요청을 거절 (success=False) -> planner 의 '시작 거절' 흐름 시험

실행 예
  ros2 run luco_taskplanner mock_arm
  ros2 run luco_taskplanner mock_arm --ros-args -p result:=failed
  ros2 run luco_taskplanner mock_arm --ros-args -p step_sec:=3.0
"""
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger

# 미션 이름 -> 진행 중에 차례로 낼 상태 글 (마지막에 result 를 붙임)
#   planner 는 'succeeded' / 'failed' 로 시작하는 글만 판단에 쓰고, 나머지는 UI 에 보여주기만 한다.
MISSIONS = {
    'grasp_supply': ['detecting', 'approaching', 'grasping', 'lifting'],
    'victim_box':   ['detecting', 'approaching', 'placing', 'retracting'],
}


class Mission:
    """미션 하나 (= 서비스 2개 + 상태 토픽 1개) 의 상태"""

    def __init__(self, node, name, steps):
        self.node, self.name, self.steps = node, name, steps
        base = f'/arm/{name}'
        # 상태 토픽: TRANSIENT_LOCAL = 마지막 글을 보관 (나중에 구독한 쪽도 지금 상태를 바로 볼 수 있음)
        self.pub = node.create_publisher(
            String, f'{base}/status', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_service(Trigger, f'{base}/start', self.on_start, callback_group=node.cb)
        node.create_service(Trigger, f'{base}/cancel', self.on_cancel, callback_group=node.cb)
        self.lock = threading.Lock()
        self.run_id = 0          # start 할 때마다 +1. 옛 실행 스레드가 끼어들지 못하게 하는 번호
        self.busy = False
        self.status('idle')

    def status(self, text):
        self.pub.publish(String(data=text))
        self.node.get_logger().info(f'[{self.name}] {text}')

    def on_start(self, req, res):
        # 약속 1: start 는 "바로" 응답한다. 동작은 응답한 뒤 따로(스레드) 진행.
        if self.node.get_parameter('reject').value:
            res.success, res.message = False, 'mock: rejected (reject:=true)'
            return res
        with self.lock:
            if self.busy:
                res.success, res.message = False, 'already running'
                return res
            self.busy = True
            self.run_id += 1
            rid = self.run_id
        threading.Thread(target=self.run_steps, args=(rid,), daemon=True).start()
        res.success, res.message = True, 'mock arm started'
        return res

    def on_cancel(self, req, res):
        # 약속 3: cancel 을 받으면 멈추고 'failed: cancelled' 를 냄 (진짜 팔은 여기서 안전 자세로)
        with self.lock:
            was_busy = self.busy
            self.run_id += 1     # 돌고 있던 run_steps 가 번호가 바뀐 걸 보고 스스로 그만둠
            self.busy = False
        if was_busy:
            self.status('failed: cancelled')
        res.success, res.message = True, 'cancelled' if was_busy else 'not running'
        return res

    def alive(self, rid):
        with self.lock:
            return rid == self.run_id

    def run_steps(self, rid):
        step_sec = float(self.node.get_parameter('step_sec').value)
        for s in self.steps:                      # 약속 2: 새 실행은 처음 상태부터 다시 보냄
            if not self.alive(rid):
                return
            self.status(s)
            # ↓↓↓ 진짜 팔 노드에서는 여기를 실제 동작으로 바꿈 (box_pose 호출, 궤적 실행, 그리퍼 등)
            t_end = time.monotonic() + step_sec
            while time.monotonic() < t_end:
                if not self.alive(rid):
                    return
                time.sleep(0.05)
        with self.lock:
            if rid != self.run_id:
                return
            self.busy = False
        result = str(self.node.get_parameter('result').value)
        # 약속 4: 끝나면 반드시 'succeeded...' 또는 'failed: <이유>' 중 하나
        self.status('succeeded' if result.startswith('succeeded') else 'failed: mock failure')


class MockArm(Node):
    def __init__(self):
        super().__init__('mock_arm')
        self.declare_parameter('step_sec', 1.0)
        self.declare_parameter('result', 'succeeded')
        self.declare_parameter('reject', False)
        self.cb = ReentrantCallbackGroup()
        self.missions = [Mission(self, n, s) for n, s in MISSIONS.items()]
        self.get_logger().warn('MOCK ARM: 진짜 팔은 움직이지 않음. /arm/grasp_supply, /arm/victim_box 흉내만 냄')


def main():
    rclpy.init()
    node = MockArm()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
