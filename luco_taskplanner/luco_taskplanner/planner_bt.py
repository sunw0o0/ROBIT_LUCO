"""
planner_bt: task planner 의 행동 트리(Behavior Tree, py_trees) 버전.

planner.py (직접 짠 상태 머신) 와 "밖에서 보이는 것" 은 똑같다.
  - 서비스  /task_planner/start, /task_planner/step/<단계 소문자>, /task_planner/cancel
  - 토픽    /task_planner/state (10Hz), /task_planner/detail, /estop (구독)
  - 단계 목록 STAGES / 모듈 약속(start, cancel, status) 은 planner.py 의 것을 그대로 import 해서 씀
  그래서 UI 는 둘 중 어느 쪽이 떠 있어도 똑같이 동작한다.
  ★ planner 와 planner_bt 를 동시에 켜면 안 됨 (같은 서비스 이름). 시작할 때 검사해서 이미 있으면 꺼짐.

추가로 /task_planner/tree (String) 에 지금 트리 모양 + 각 노드 상태를 글로 보냄:
  ros2 topic echo /task_planner/tree --field data

------------------------------------------------------------------------------------------
[행동 트리 읽는 법]

  매 tick(0.1초)마다 트리를 맨 위부터 훑는다. 각 노드는 셋 중 하나를 돌려줌:
     SUCCESS (끝, 성공)   FAILURE (끝, 실패)   RUNNING (아직 하는 중)

  START 를 누르면 만들어지는 트리:

    [-] Root                 Sequence(memory=False)  ← 매 tick 첫 자식부터 다시 확인 (= Reactive)
        --> EStopOK          조건: E-stop 안 눌림이면 SUCCESS. 눌리면 FAILURE -> 아래 Mission 전체 중단
        [-] Mission          Sequence(memory=True)   ← 어디까지 했는지 기억. 앞 단계 성공 -> 다음 단계
            -^- GRASP_SUPPLY (120s)  Timeout 데코레이터: 시간 넘기면 자식을 중단(cancel)시키고 FAILURE
                --> GRASP_SUPPLY     Action: 모듈 start -> status 감시 -> succeeded/failed
            -^- LANE_DRIVE (300s)
                --> LANE_DRIVE
            -^- NAV_3D (900s)
                --> NAV_3D
            -^- VICTIM_BOX (180s)
                --> VICTIM_BOX

  STEP 이면 Mission 아래에 그 단계 하나만 들어감.

  상태 머신(planner.py) 과 비교:
    planner.py  : state / phase 변수 + if/elif 로 "다음에 뭘 할지" 를 직접 결정
    planner_bt  : 흐름은 트리 모양이 결정. 코드는 "단계 하나를 실행하는 Action" 만 짜면 됨
                  재시도 / 시간 제한 / 대체 동작은 데코레이터나 Selector 를 끼워 넣어서 해결
                  (예: retries:=1 파라미터 -> 각 단계에 Retry 데코레이터가 붙음)

  취소가 전달되는 길 (py_trees 규칙):
    RUNNING 중인 노드가 중단되면 terminate(INVALID) 가 불림 -> ModuleAction.terminate 에서 모듈 cancel 호출.
    그래서 Timeout, E-stop, /task_planner/cancel 모두 같은 길로 모듈에 취소가 간다.
------------------------------------------------------------------------------------------

파라미터 (planner.py 와 같음 + retries)
  simulate (false), simulate_sec (3.0), service_wait_sec (5.0), estop_topic ('/estop')
  retries (0)   단계마다 실패하면 몇 번 더 시도할지 (0 = planner.py 와 같음: 실패하면 바로 FAILED)

설치: py_trees 가 필요함 (로봇)  sudo apt install ros-jazzy-py-trees
실행: ros2 run luco_taskplanner planner_bt
"""
import py_trees
from py_trees.common import Status

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from luco_taskplanner.planner import ORDER, STAGES   # 단계 목록과 모듈 주소는 planner.py 와 공유


# =========================================================================================
# Action 노드: 모듈 작업(Job) 하나 실행 = planner.py 의 step_job 하나와 같은 일
# =========================================================================================
class ModuleAction(py_trees.behaviour.Behaviour):
    """모듈의 start 를 부르고, status 가 succeeded / failed 를 낼 때까지 RUNNING.

    phase (planner.py 와 같은 이름)
      WAIT_SERVICE -> WAIT_ACCEPT -> RUNNING        (simulate 면 WAIT_SERVICE -> SIMULATE)
    """

    def __init__(self, ros, stage, job, label):
        super().__init__(name=label)
        self.ros, self.stage, self.job, self.label = ros, stage, job, label
        self.phase = None

    def initialise(self):
        """이 노드가 처음 tick 될 때 (또는 Retry 로 다시 시작될 때) 한 번"""
        self.phase, self.t0 = 'WAIT_SERVICE', self.ros.now()
        self.ros.fail_reason = None     # Retry 로 다시 시작될 때 지난 실패 이유 지움
        self.ros.current_stage = self.stage
        self.ros.set_state(self.stage)   # 로그 순서: 'A -> B' 를 먼저 찍고 'B: waiting ...'
        self.ros.set_detail(f'{self.label}: waiting for {self.job.start}')

    def update(self):
        """매 tick. 절대 기다리지 않고 지금 상태만 보고 바로 돌려줌"""
        ros, job, t = self.ros, self.job, self.ros.now()
        ros.current_stage = self.stage          # /task_planner/state 에 낼 단계 이름

        if self.phase == 'WAIT_SERVICE':
            client = ros.srv_clients[job.start]
            if client.service_is_ready():
                self.start_seq = ros.seq                 # 이 번호 뒤에 온 status 만 이번 실행 결과로 봄
                self.future = client.call_async(Trigger.Request())
                self.phase, self.t0 = 'WAIT_ACCEPT', t
                ros.set_detail(f'{self.label}: call {job.start}')
            elif t - self.t0 > ros.service_wait:
                if ros.simulate:
                    self.phase, self.t0 = 'SIMULATE', t
                    ros.set_detail(f'{self.label}: {job.start} not available -> simulate {ros.simulate_sec:.0f}s')
                else:
                    return self.failed(f'{self.label}: {job.start} not available (module not running?)')
            return Status.RUNNING

        if self.phase == 'WAIT_ACCEPT':
            if self.future.done():
                r = self.future.result()
                if r is None or not r.success:
                    return self.failed(f'{self.label}: start rejected ({r.message if r else "no response"})')
                self.phase, self.t0 = 'RUNNING', t
                ros.set_detail(f'{self.label}: running ({r.message})')
            elif t - self.t0 > ros.service_wait:
                return self.failed(f'{self.label}: no response from {job.start}')
            return Status.RUNNING

        if self.phase == 'RUNNING':
            seq, text = ros.last_status[job.status]
            if seq > self.start_seq:
                if text.startswith('succeeded'):
                    self.phase = None
                    return Status.SUCCESS
                if text.startswith('failed'):
                    self.phase = None
                    return self.failed(f'{self.label}: {text}')
                ros.set_detail(f'{self.label}: {text}')
            return Status.RUNNING

        if self.phase == 'SIMULATE':
            if t - self.t0 >= ros.simulate_sec:
                self.phase = None
                return Status.SUCCESS
            return Status.RUNNING

        return Status.FAILURE

    def failed(self, reason):
        self.phase = None
        self.ros.fail_reason = reason
        self.feedback_message = reason
        return Status.FAILURE

    def terminate(self, new_status):
        """끝날 때 항상 불림. INVALID = 다 끝나기 전에 위에서 중단시킴 (Timeout / E-stop / cancel)
        -> 모듈이 이미 start 를 받았다면 cancel 을 보내 멈추게 함 (planner.py 의 cancel_module)"""
        if new_status == Status.INVALID and self.phase in ('WAIT_ACCEPT', 'RUNNING'):
            client = self.ros.srv_clients[self.job.cancel]
            if client.service_is_ready():
                client.call_async(Trigger.Request())
                self.ros.get_logger().info(f'{self.label}: cancel -> {self.job.cancel}')
            else:
                self.ros.get_logger().warn(f'{self.job.cancel} not available, module may still be running')
        self.phase = None


class EStopOK(py_trees.behaviour.Behaviour):
    """조건 노드: E-stop 안 눌림 = SUCCESS, 눌림 = FAILURE"""

    def __init__(self, ros):
        super().__init__(name='EStopOK')
        self.ros = ros

    def update(self):
        return Status.FAILURE if self.ros.estop else Status.SUCCESS


# =========================================================================================
# ROS 노드: 서비스 / 토픽은 planner.py 와 같고, "진행" 은 트리가 함
# =========================================================================================
class TaskPlannerBT(Node):
    def __init__(self):
        super().__init__('task_planner')     # planner.py 와 같은 노드 이름 (UI 가 그대로 씀)
        self.simulate = self.declare_parameter('simulate', False).value
        self.simulate_sec = self.declare_parameter('simulate_sec', 3.0).value
        self.service_wait = self.declare_parameter('service_wait_sec', 5.0).value
        self.retries = int(self.declare_parameter('retries', 0).value)
        estop_topic = self.declare_parameter('estop_topic', '/estop').value

        self.state = 'IDLE'          # IDLE / 단계 이름 / DONE / FAILED / ESTOP
        self.detail = ''
        self.estop = False
        self.tree = None             # 실행 중인 py_trees.trees.BehaviourTree (없으면 None)
        self.current_stage = None
        self.fail_reason = None
        self.tree_text = ''

        # 모듈 서비스 클라이언트 / status 구독 (planner.py 와 같음: 모든 단계 것을 미리 만들어 둠)
        self.srv_clients, self.last_status, self.seq = {}, {}, 0
        for jobs in STAGES.values():
            for job in jobs:
                for srv in (job.start, job.cancel):
                    self.srv_clients[srv] = self.create_client(Trigger, srv)
                self.last_status[job.status] = (0, '')
                self.create_subscription(
                    String, job.status, lambda m, topic=job.status: self.on_status(topic, m), 10)

        self.state_pub = self.create_publisher(String, '/task_planner/state', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.detail_pub = self.create_publisher(String, '/task_planner/detail', latched)
        self.tree_pub = self.create_publisher(String, '/task_planner/tree', latched)

        self.create_service(Trigger, '/task_planner/start', lambda req, res: self.on_start(ORDER, res))
        for name in ORDER:
            self.create_service(Trigger, f'/task_planner/step/{name.lower()}',
                                lambda req, res, n=name: self.on_start([n], res))
        self.create_service(Trigger, '/task_planner/cancel', self.on_cancel)
        self.create_subscription(Bool, estop_topic, self.on_estop, 10)

        self.create_timer(0.1, self.tick)
        self.dup_timer = self.create_timer(1.5, self.check_duplicate)
        self.get_logger().info('planner_bt (py_trees %s), order: %s'
                               % (py_trees.version.__version__, ' -> '.join(ORDER)))

    # ---------------------------------------------------------------- 도우미
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_status(self, topic, msg):
        self.seq += 1
        self.last_status[topic] = (self.seq, msg.data)

    def set_state(self, state):
        if state != self.state:
            self.get_logger().info(f'{self.state} -> {state}')
            self.state = state

    def set_detail(self, text, warn=False):
        if text == self.detail:
            return
        self.detail = text
        self.detail_pub.publish(String(data=text))
        (self.get_logger().warn if warn else self.get_logger().info)(text)

    def check_duplicate(self):
        """planner 가 이미 떠 있으면 (같은 서비스 이름 충돌) 스스로 꺼짐"""
        self.dup_timer.cancel()
        if self.count_publishers('/task_planner/state') > 1:
            self.get_logger().error('다른 task planner 가 이미 실행 중 (/task_planner/state 발행자 2개). 종료합니다.')
            raise SystemExit(1)

    # ---------------------------------------------------------------- 트리 만들기
    def build_tree(self, names):
        """실행할 단계 목록으로 트리를 만든다 (위 docstring 그림 참고)"""
        stages = []
        for name in names:
            jobs = STAGES[name]
            actions = [ModuleAction(self, name, job, f'{name} {i + 1}/{len(jobs)}')
                       for i, job in enumerate(jobs)]
            # 한 단계에 Job 이 여러 개면 그것도 Sequence 로 (지금은 전부 1개)
            body = actions[0] if len(actions) == 1 else py_trees.composites.Sequence(
                name=name, memory=True, children=actions)
            if self.retries > 0:
                body = py_trees.decorators.Retry(
                    name=f'Retry x{self.retries}', child=body, num_failures=self.retries + 1)
            limit = sum(job.timeout for job in jobs)
            stages.append(py_trees.decorators.Timeout(
                name=f'{name} ({limit:.0f}s)', child=body, duration=limit))
        mission = py_trees.composites.Sequence(name='Mission', memory=True, children=stages)
        root = py_trees.composites.Sequence(name='Root', memory=False, children=[EStopOK(self), mission])
        return py_trees.trees.BehaviourTree(root)

    def stop_tree(self):
        """실행 중인 트리를 중단 -> RUNNING 중이던 ModuleAction.terminate(INVALID) -> 모듈 cancel"""
        if self.tree is not None:
            self.tree.root.stop(Status.INVALID)
            self.publish_tree()
            self.tree = None
        self.current_stage = None

    def publish_tree(self):
        if self.tree is None:
            return
        text = py_trees.display.unicode_tree(self.tree.root, show_status=True)
        if text != self.tree_text:
            self.tree_text = text
            self.tree_pub.publish(String(data=text))

    # ---------------------------------------------------------------- 콜백
    def on_start(self, names, res):
        if self.estop:
            res.success, res.message = False, 'E-STOP pressed'
            return res
        if self.tree is not None:
            res.success, res.message = False, f'already running ({self.state})'
            return res
        self.fail_reason = None
        self.tree = self.build_tree(names)
        self.set_state(names[0])
        res.success, res.message = True, 'start: ' + ' -> '.join(names)
        return res

    def on_cancel(self, req, res):
        self.stop_tree()
        if not self.estop:
            self.set_state('IDLE')
            self.set_detail('cancelled')
        res.success, res.message = True, 'cancelled'
        return res

    def on_estop(self, msg):
        pressed = bool(msg.data)
        if pressed == self.estop:
            return
        self.estop = pressed
        if pressed:
            # 트리가 돌고 있으면 다음 tick 에서 EStopOK 가 FAILURE -> Mission 중단 -> 모듈 cancel.
            # 기다리지 않고 바로 멈추려고 여기서도 한 번 tick
            if self.tree is not None:
                self.tree.tick()
                self.stop_tree()
            self.set_state('ESTOP')
            self.set_detail('E-STOP pressed', warn=True)
        else:
            self.set_state('IDLE')
            self.set_detail('E-STOP released (call start / step to run again)')

    # ---------------------------------------------------------------- 10Hz
    def tick(self):
        if self.tree is not None:
            self.tree.tick()
            self.publish_tree()
            status = self.tree.root.status
            if status == Status.RUNNING:
                if self.current_stage:
                    self.set_state(self.current_stage)
            elif status == Status.SUCCESS:
                self.tree = None
                self.current_stage = None
                self.set_state('DONE')
                self.set_detail('mission done')
            elif status == Status.FAILURE:
                reason = self.fail_reason
                if reason is None:      # Action 이 이유를 안 남김 = Timeout 데코레이터가 끊음
                    timed_out = [n for n in self.tree.root.iterate()
                                 if isinstance(n, py_trees.decorators.Timeout) and n.status == Status.FAILURE]
                    reason = f'{timed_out[0].name}: timeout' if timed_out else 'failed'
                self.tree = None
                self.current_stage = None
                if not self.estop:
                    self.set_state('FAILED')
                    self.set_detail(reason, warn=True)
        self.state_pub.publish(String(data=self.state))


def main():
    rclpy.init()
    node = TaskPlannerBT()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
