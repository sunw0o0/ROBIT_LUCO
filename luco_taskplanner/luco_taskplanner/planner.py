"""
미션 순서 (ORDER)
  IDLE -> GRASP_SUPPLY -> LANE_DRIVE -> NAV_3D -> VICTIM_BOX -> DONE
  어느 단계든 실패하면 FAILED, 취소하면 IDLE 로 돌아감.
  E-stop 이 눌리면 (어느 상태에서든) 지금 모듈에 취소를 보내고 ESTOP.
  E-stop 을 풀면 IDLE 로만 돌아감 (자동으로 이어서 하지 않음 -> 사람이 start / step 을 다시 눌러야 움직임).

모듈과의 약속 (luco3dnav 의 mission.py 가 이미 쓰는 방식과 같음):
  시작 서비스  std_srvs/Trigger : 요청하면 바로 응답. success=False 면 시작 못 한 것
  상태 토픽    std_msgs/String  : 진행 상황. 끝나면 'succeeded...' 또는 'failed: <이유>'
  취소 서비스  std_srvs/Trigger : 중간에 멈춤
  planner 는 상태 글의 첫 단어만 봄: 'succeeded' 로 시작 = 성공, 'failed' 로 시작 = 실패, 그 외 = UI 표시만.
  팔 미션(GRASP_SUPPLY, VICTIM_BOX)의 자세한 약속: 패키지 안 ARM_INTERFACE.md

서비스 / 토픽
  /task_planner/start                  처음(GRASP_SUPPLY)부터 끝까지
  /task_planner/step/<단계 소문자>      그 단계만 (예: /task_planner/step/nav_3d)
  /task_planner/cancel                 지금 단계의 모듈에 취소를 보내고 IDLE 로
  /task_planner/state   (String, 10Hz) 지금 상태 이름
  /task_planner/detail  (String)       진행 상황 / 실패 이유 (바뀔 때만, 마지막 값 유지)
  /estop                (Bool, 구독)    true = E-stop 눌림. 발행하는 쪽은 아직 없음 (하드웨어 신호 연결 예정).
                                        아무도 안 보내면 안 눌린 것으로 봄. 손으로 시험:
                                        ros2 topic pub --once /estop std_msgs/msg/Bool "{data: true}"

파라미터
  simulate (false)        true 면 시작 서비스가 안 뜬 모듈은 simulate_sec 뒤 성공한 것으로 침
                          (모듈이 다 만들어지기 전에 상태 머신 흐름만 시험할 때)
  simulate_sec (3.0)
  service_wait_sec (5.0)  시작 서비스가 이 시간 안에 안 보이면 실패 (simulate 면 대신 simulate)
  estop_topic ('/estop')

  ros2 run luco_taskplanner planner
  ros2 run luco_taskplanner planner --ros-args -p simulate:=true

===========================================================================================
[읽는 법] 이 파일 전체 흐름을 먼저 잡고 코드를 보면 쉬움
===========================================================================================

1) 이 노드는 "직접 로봇을 움직이지 않는다".
   각 단계를 맡은 다른 노드(모듈)에게 "시작해" 라고 서비스로 부르고,
   그 모듈이 상태 토픽으로 'succeeded' / 'failed' 를 낼 때까지 지켜보다가 다음 단계로 넘김.
   -> 지휘자 역할. 실제 연주(주행, 팔)는 각 모듈이 함.

2) 상태(state) 는 두 단계로 되어 있음
   - 큰 상태 self.state : 지금 미션 어디인지
       IDLE        아무것도 안 하는 중 (처음 / 취소 후)
       GRASP_SUPPLY, LANE_DRIVE, NAV_3D, VICTIM_BOX   해당 단계 실행 중  (= STAGES 의 키)
       DONE        전부 끝남
       FAILED      어느 단계가 실패해서 멈춤
       ESTOP       E-stop 눌림
   - 작은 상태 self.phase : 한 단계 안에서 모듈과 주고받는 진행 상황
       WAIT_SERVICE  모듈의 start 서비스가 켜져 있는지 확인하는 중
       WAIT_ACCEPT   start 를 불렀고, 응답(받아들였다 / 거절했다)을 기다리는 중
       RUNNING       모듈이 실행 중. 상태 토픽에 succeeded / failed 가 오길 기다리는 중
       SIMULATE      (simulate:=true 일 때만) 모듈이 없어서 몇 초 기다렸다가 성공으로 침

   한 단계의 흐름:
       WAIT_SERVICE --(서비스 보임, start 호출)--> WAIT_ACCEPT --(success=True)--> RUNNING
            |                                          |                            |
            | 5초 넘게 안 보임                          | 거절 / 응답 없음            | 'succeeded' -> 다음 단계 (job_done)
            v                                          v                            | 'failed'    -> FAILED   (fail)
          FAILED (simulate 면 SIMULATE)              FAILED                         | 시간 초과   -> 모듈 취소 + FAILED

3) 이 노드는 "절대 기다리지(블로킹) 않는다".
   0.1초마다 tick() 이 불리고, 그때마다 "지금 phase 에서 할 일" 을 한 번 확인만 하고 바로 끝냄.
   (예: 서비스 응답이 아직 안 왔으면 그냥 넘어가고, 0.1초 뒤 다시 확인)
   -> 그래서 기다리는 동안에도 cancel / E-stop 서비스를 바로 받을 수 있음.
   반대로 여기서 time.sleep() 이나 응답을 붙잡고 기다리면 노드 전체가 멈춰서 취소도 못 받음.

4) 실행 순서 요약
   main() -> TaskPlanner() 생성(__init__: 파라미터, 서비스, 토픽, 타이머 준비) -> rclpy.spin()
   이후는 전부 "콜백" 으로 움직임:
     - 타이머 0.1초마다          -> tick()        상태 머신 한 칸 진행 + /task_planner/state 발행
     - /task_planner/start 호출  -> on_start()    전체 미션 시작
     - /task_planner/step/xxx    -> on_start()    그 단계만 시작
     - /task_planner/cancel      -> on_cancel()   취소
     - /estop 메시지             -> on_estop()    E-stop 처리
     - 각 모듈 상태 토픽 메시지   -> on_status()   마지막 값을 저장만 해 둠 (판단은 tick 에서)
"""
# dataclass: 값만 담는 작은 클래스를 짧게 만드는 파이썬 기능 (아래 Job 에서 사용)
from dataclasses import dataclass

import rclpy                                            # ROS 2 파이썬 라이브러리
from rclpy.node import Node                             # 모든 ROS 노드의 부모 클래스
from rclpy.qos import DurabilityPolicy, QoSProfile      # 토픽 전송 방식(QoS) 설정
from std_msgs.msg import Bool, String                   # 메시지 형식: Bool(true/false), String(글자)
from std_srvs.srv import Trigger                        # 서비스 형식: 요청 내용 없음, 응답 = success + message
from lane_nav.lifecycle_group import LifecycleGroup     # 여러 라이프사이클 노드를 목표 상태로 맞추는 도우미 (비동기)


# -----------------------------------------------------------------------------------------
# Job: "모듈 하나에게 일을 맡기는 방법" 을 적어 둔 카드
#   어느 서비스로 시작시키고, 어느 토픽으로 진행 상황을 보고, 어느 서비스로 취소하는지,
#   그리고 최대 몇 초까지 기다릴지.
#   @dataclass 를 붙이면 __init__ 을 안 써도 Job(start, status, cancel, timeout) 으로 만들 수 있음.
# -----------------------------------------------------------------------------------------
@dataclass
class Job:
    start: str      # 시작 서비스 (std_srvs/Trigger)
    status: str     # 상태 토픽 (std_msgs/String)
    cancel: str     # 취소 서비스 (std_srvs/Trigger)
    timeout: float  # 이 시간(s) 안에 안 끝나면 취소하고 실패


# -----------------------------------------------------------------------------------------
# STAGES: 미션 단계 목록. { 단계 이름: [Job, Job, ...] }
#   - 딕셔너리에 적은 순서 = 실행 순서 (파이썬 3.7+ 딕셔너리는 넣은 순서를 지킴)
#   - 한 단계에 Job 을 여러 개 넣으면 그 단계 안에서 차례로 실행함 (지금은 전부 1개씩)
#   - 단계를 추가/삭제/순서 변경하려면 여기만 고치면 됨.
#     UI 의 단계 목록(S0~S5)과 /task_planner/step/<이름> 서비스도 이 이름을 따라감.
# -----------------------------------------------------------------------------------------
STAGES = {
    # 1. 구호물품 상자 파지 (비전으로 상자 찾고 로봇팔로 잡기)
    #    -> 진짜 모듈은 아직 없음 (팔 담당이 만들 예정). 약속은 ARM_INTERFACE.md 참고.
    #       그 전까지는 가짜 팔 노드로 흐름 시험:  ros2 run luco_taskplanner mock_arm
    #    'succeeded' = 상자를 들고 주행해도 안전한 자세까지 끝남 (바로 다음 단계 LANE_DRIVE 가 출발하므로)
    'GRASP_SUPPLY': [
        Job('/arm/grasp_supply/start', '/arm/grasp_supply/status', '/arm/grasp_supply/cancel', 120.0),
    ],
    # 2. 2D 차선 자율주행
    #    -> lucoCV/lane_nav 의 lane_drive.py 가 이 약속대로 만들어져 있음 (bringup_luco 에 포함)
    #       노란 선(결승선) 앞에 도착하면 'succeeded', 15초 넘게 막히면 'failed: ...'
    'LANE_DRIVE': [
        Job('/lane_drive/start', '/lane_drive/status', '/lane_drive/cancel', 300.0),
    ],
    # 3. 3D 자율주행: luco3dnav 의 mission.py (완성됨). bringup_luco 가 wait_start:=true 로 대기 상태로 띄워 둠.
    #    /mission/start 한 번이면 위치추정 + Nav2 준비 -> mission_goals.yaml 목표들로 주행 -> 'succeeded' 로 스스로 끝남
    #    (mission.py 안에서 위치추정 120 s, Nav2 대기 90 s, 목표마다 재시도 2번 -> 넉넉하게 900 s)
    'NAV_3D': [
        Job('/mission/start', '/mission/status', '/mission/cancel', 900.0),
    ],
    # 4. victim box 미션 (로봇팔). 2026-12-16: /victim_box -> /arm/victim_box (팔 미션은 /arm/ 아래로 모음)
    #    -> 진짜 모듈은 아직 없음 (팔 담당이 만들 예정). 약속은 ARM_INTERFACE.md 참고. 가짜: mock_arm
    #    'succeeded' = 상자 놓고 팔이 접힌 자세로 돌아옴 (마지막 단계라 이게 끝나면 DONE)
    'VICTIM_BOX': [
        Job('/arm/victim_box/start', '/arm/victim_box/status', '/arm/victim_box/cancel', 180.0),
    ],
}
# -----------------------------------------------------------------------------------------
# LIFECYCLE: 단계마다 라이프사이클 노드를 어떤 상태로 둘지. 그 단계의 모듈을 start 하기 전에 맞춘다.
#   { 단계 이름: { 노드 이름: 'active' 또는 'inactive' } }. 적지 않은 단계는 아무것도 안 바꿈.
#   - arm_hardware (luco_arm_grasp): 팔 전원. inactive = 팔을 ○ home 으로 접고 전원을 끔 -> U2D2 를 카메라 팬에 비켜 줌.
#     그리퍼가 닫혀 있으면(상자를 쥔 채면) 팔이 끄기를 거절 -> 이 단계 FAILED (상자를 떨어뜨리지 않게)
#   노드가 아예 없으면: simulate 면 건너뜀, 아니면 FAILED
# -----------------------------------------------------------------------------------------
LIFECYCLE = {
    'GRASP_SUPPLY': {'arm_hardware': 'active'},
    'LANE_DRIVE': {'arm_hardware': 'inactive'},
    'NAV_3D': {'arm_hardware': 'inactive'},
    'VICTIM_BOX': {'arm_hardware': 'active'},
}
LIFECYCLE_NODES = sorted({n for targets in LIFECYCLE.values() for n in targets})

# ORDER: 단계 이름만 순서대로 뽑은 목록
#   = ['GRASP_SUPPLY', 'LANE_DRIVE', 'NAV_3D', 'VICTIM_BOX']
ORDER = list(STAGES)


class TaskPlanner(Node):
    # =====================================================================================
    # __init__: 노드가 처음 만들어질 때 한 번 실행. 여기서는 "준비" 만 하고 아무것도 실행하지 않음.
    #   1) 파라미터 읽기   2) 상태 변수 초기화   3) 모듈 서비스 클라이언트 / 상태 토픽 구독 만들기
    #   4) 내가 제공할 서비스 / 발행할 토픽 만들기   5) 10Hz 타이머 등록
    # =====================================================================================
    def __init__(self):
        super().__init__('task_planner')  # 노드 이름 : task_planner  (ros2 node list 에 /task_planner 로 보임)

        # ---- 1) 파라미터: 실행할 때 --ros-args -p 이름:=값 으로 바꿀 수 있는 설정 ----
        #   declare_parameter(이름, 기본값).value -> 넘겨준 값이 있으면 그 값, 없으면 기본값
        self.simulate = self.declare_parameter('simulate', False).value
        self.simulate_sec = self.declare_parameter('simulate_sec', 3.0).value
        self.service_wait = self.declare_parameter('service_wait_sec', 5.0).value
        estop_topic = self.declare_parameter('estop_topic', '/estop').value
        # 라이프사이클 전환을 기다리는 최대 시간 (팔은 접는 데 몇 초 걸림)
        self.lifecycle_wait = self.declare_parameter('lifecycle_wait_sec', 60.0).value

        # ---- 2) 상태 변수 (위 docstring 의 "큰 상태 / 작은 상태" 참고) ----
        self.state = 'IDLE'      # 지금 상태: IDLE / 단계 이름 / DONE / FAILED / ESTOP
        self.estop = False       # E-stop 눌림 여부 (estop_topic 으로 받음)
        self.queue = []          # 실행할 단계 이름 목록 (지금 단계가 맨 앞)
                                 #   start 면 ORDER 전체, step 이면 [그 단계 하나]. 끝난 단계는 앞에서부터 뺌
        self.job_idx = 0         # 지금 단계에서 몇 번째 작업인지
        # 작업 하나의 진행: WAIT_SERVICE -> WAIT_ACCEPT -> RUNNING (서비스가 없고 simulate 면 SIMULATE)
        self.phase = None        # None = 실행 중인 작업 없음
        self.phase_t0 = 0.0      # 지금 phase 에 들어온 시각 (서비스 대기 시간 재는 용도)
        self.job_t0 = 0.0        # 지금 작업을 시작한 시각 (Job.timeout 용)
        self.accept_future = None  # start 서비스를 비동기로 부른 결과를 받을 "예약표" (call_async 의 반환값)
        self.start_seq = 0       # 시작 요청을 보낼 때의 상태 메시지 번호
        self.detail = ''         # 마지막으로 보낸 detail 글 (같은 글을 반복해서 보내지 않으려고 기억)

        # ---- 3) 모듈 쪽 연결: 서비스 클라이언트(내가 부를 서비스), 상태 토픽 구독(내가 들을 토픽) ----
        # 모듈 서비스 클라이언트, 상태 토픽 구독 (같은 이름은 한 번만 만듦)
        # (Node 에 이미 clients 라는 속성이 있어서 이름을 srv_clients 로 씀)
        self.srv_clients = {}    # 서비스 이름 -> 클라이언트.  예: '/lane_drive/start' -> 클라이언트
        self.last_status = {}    # 상태 토픽 -> (메시지 번호, 내용). 번호로 '시작한 뒤에 온 메시지'인지 구분
        self.seq = 0             # 상태 메시지를 받을 때마다 1씩 늘어나는 번호 (모든 상태 토픽 공통)
        #   왜 번호가 필요하나?
        #   mission.py, lane_drive 는 상태를 "마지막 값 유지" 로 보냄. 그래서 지난번 실행의 'succeeded' 가
        #   남아 있다가 이번에 시작하자마자 들어올 수 있음. 그걸 이번 결과로 착각하면 바로 다음 단계로 넘어가 버림.
        #   -> start 를 부를 때의 번호(start_seq)를 기억하고, 그보다 큰 번호(= 그 뒤에 온 메시지)만 믿음.
        for jobs in STAGES.values():           # 모든 단계의
            for job in jobs:                   # 모든 작업(Job)에 대해
                for srv in (job.start, job.cancel):
                    if srv not in self.srv_clients:
                        # create_client(서비스 형식, 서비스 이름): 이 서비스를 부를 수 있는 손잡이를 만듦
                        # (상대 서비스가 지금 없어도 만들어 둘 수 있음. 부를 때 service_is_ready() 로 확인)
                        self.srv_clients[srv] = self.create_client(Trigger, srv)
                if job.status not in self.last_status:
                    self.last_status[job.status] = (0, '')
                    # 기본 QoS(volatile): 마지막 값을 유지하는 발행자(mission.py)와도, 일반 발행자와도 연결됨
                    # create_subscription(메시지 형식, 토픽 이름, 받았을 때 부를 함수, 큐 크기)
                    #   lambda 의 topic=job.status 는 "지금 이 토픽 이름" 을 고정해 두는 파이썬 요령
                    #   (안 쓰면 반복문이 끝난 뒤의 마지막 job.status 하나로 전부 바뀌어 버림)
                    self.create_subscription(
                        String, job.status, lambda msg, topic=job.status: self.on_status(topic, msg), 10)

        # 라이프사이클 노드마다 도우미 하나. 처음 목표가 'inactive' 라서, 단계가 목표를 정하기 전에는 tick 하지 않음
        # (안 그러면 planner 를 켜자마자 팔 전원을 꺼 버림) -> lc_used 에 든 것만 tick
        self.lc = {n: LifecycleGroup(self, [n]) for n in LIFECYCLE_NODES}
        self.lc_used = set()

        # ---- 4) 내가 밖(UI, 사람)에 제공하는 것 ----
        # /task_planner/state : 지금 상태 이름 (tick 에서 0.1초마다 보냄)
        self.state_pub = self.create_publisher(String, '/task_planner/state', 10)
        # /task_planner/detail : 진행 상황 글. TRANSIENT_LOCAL = 마지막 값을 보관해서
        #   UI 를 나중에 켜도 바로 마지막 글을 받을 수 있음
        self.detail_pub = self.create_publisher(
            String, '/task_planner/detail', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # /task_planner/start : 부르면 ORDER 전체를 실행
        #   create_service(서비스 형식, 이름, 불렸을 때 실행할 함수(요청, 응답))
        self.create_service(Trigger, '/task_planner/start', lambda req, res: self.on_start(ORDER, res))
        # /task_planner/step/<단계> : 단계마다 하나씩 만들어서, 부르면 그 단계만 실행
        #   예: /task_planner/step/grasp_supply, /lane_drive, /nav_3d, /victim_box
        #   n=name 도 위의 topic=job.status 와 같은 이유 (반복문 변수 고정)
        for name in ORDER:
            self.create_service(Trigger, f'/task_planner/step/{name.lower()}',
                                lambda req, res, n=name: self.on_start([n], res))
        # /task_planner/cancel : 지금 실행 중인 모듈 취소 + IDLE 로
        self.create_service(Trigger, '/task_planner/cancel', self.on_cancel)
        # 기본 QoS(volatile): 마지막 값을 유지하는 발행자와도 연결됨
        self.create_subscription(Bool, estop_topic, self.on_estop, 10)

        # ---- 5) 심장 박동: 0.1초마다 tick() 실행 ----
        self.create_timer(0.1, self.tick)   # 10Hz 로 상태 머신 한 칸씩 진행

        self.get_logger().info(
            'mission order: ' + ' -> '.join(ORDER) + ('  [simulate]' if self.simulate else ''))

    # =====================================================================================
    # 도우미: 여러 곳에서 쓰는 작은 함수들
    # =====================================================================================
    def now(self):
        """지금 시각(초). ROS 시계를 나노초로 받아 초로 바꿈"""
        return self.get_clock().now().nanoseconds * 1e-9

    def on_status(self, topic, msg):
        """모듈 상태 토픽 콜백: 받은 글에 번호를 붙여 저장만 함 (판단은 step_job 의 RUNNING 에서)"""
        self.seq += 1
        self.last_status[topic] = (self.seq, msg.data)

    def set_state(self, state):
        """큰 상태 바꾸기. 바뀔 때만 로그 (예: 'LANE_DRIVE -> NAV_3D')"""
        if state != self.state:
            self.get_logger().info(f'{self.state} -> {state}')
            self.state = state

    def set_detail(self, text, warn=False):
        """진행 상황 글을 /task_planner/detail 로 보내고 로그에도 남김. 같은 글이면 다시 안 보냄"""
        if text == self.detail:
            return
        self.detail = text
        self.detail_pub.publish(String(data=text))
        # rclpy 는 한 줄에서 로그 등급을 바꿔 부르면 ValueError -> 따로 호출
        if warn:
            self.get_logger().warn(text)
        else:
            self.get_logger().info(text)

    def current_job(self):
        """지금 실행 중인 Job (지금 단계의 job_idx 번째)"""
        return STAGES[self.state][self.job_idx]

    def job_label(self):
        """로그용 이름. 예: 'LANE_DRIVE 1/1'"""
        return f'{self.state} {self.job_idx + 1}/{len(STAGES[self.state])}'

    # =====================================================================================
    # 서비스 / 토픽 콜백: 밖에서 요청이 오면 실행되는 함수들
    #   (모두 바로 끝남. 실제 진행은 tick 이 함)
    # =====================================================================================
    def on_estop(self, msg):
        """/estop 토픽 콜백. true = 눌림, false = 풀림"""
        pressed = bool(msg.data)
        if pressed == self.estop:      # 같은 값이 반복해서 오면 무시 (바뀔 때만 처리)
            return
        self.estop = pressed
        if pressed:
            # 모터는 하드웨어 E-stop 이 이미 멈춤. 여기서는 모듈이 E-stop 을 풀었을 때 다시 움직이지 않게 취소
            if self.state in STAGES:            # 어떤 단계를 실행 중이었다면
                self.cancel_module()            #   그 모듈에 취소
            self.queue, self.phase = [], None   # 남은 단계 전부 지움
            self.set_state('ESTOP')
            self.set_detail('E-STOP pressed', warn=True)
        else:
            # 풀렸을 때는 IDLE 로만. 이어서 하지 않음 (사람이 다시 start / step 을 눌러야 함)
            self.set_state('IDLE')
            self.set_detail('E-STOP released (call start / step to run again)')

    def on_start(self, names, res):
        """/task_planner/start 와 /task_planner/step/<단계> 가 같이 쓰는 함수.
        names = 실행할 단계 목록 (start 면 ORDER 전체, step 이면 [그 단계])
        res   = 서비스 응답 (success, message 를 채워서 돌려줌)"""
        if self.estop:                          # E-stop 눌려 있으면 거절
            res.success, res.message = False, 'E-STOP pressed'
            return res
        if self.state in STAGES:                # 이미 어떤 단계를 실행 중이면 거절 (두 번 시작 방지)
            res.success, res.message = False, f'already running ({self.state})'
            return res
        # IDLE / DONE / FAILED 상태면 시작 가능
        self.queue = list(names)                # 할 일 목록 채우고
        self.begin_stage()                      # 첫 단계 시작 (실제 서비스 호출은 다음 tick 에서)
        res.success, res.message = True, 'start: ' + ' -> '.join(names)
        return res

    def on_cancel(self, req, res):
        """/task_planner/cancel: 지금 모듈 취소 + 남은 단계 지우고 IDLE"""
        if self.state in STAGES:
            self.cancel_module()
        self.queue, self.phase = [], None
        if not self.estop:       # E-stop 이 눌려 있으면 ESTOP 그대로 (풀어야 IDLE)
            self.set_state('IDLE')
            self.set_detail('cancelled')
        res.success, res.message = True, 'cancelled'
        return res

    def cancel_module(self):
        """지금 작업을 맡은 모듈에 취소 요청 (시작 요청을 보낸 뒤에만)"""
        # 아직 start 를 안 불렀으면(WAIT_SERVICE / SIMULATE) 모듈은 시작도 안 했으니 취소할 것도 없음
        if self.phase not in ('WAIT_ACCEPT', 'RUNNING'):
            return
        client = self.srv_clients[self.current_job().cancel]
        if client.service_is_ready():
            # call_async: 요청만 보내고 응답은 기다리지 않음 (노드가 멈추지 않게)
            client.call_async(Trigger.Request())
        else:
            self.get_logger().warn(f'{client.srv_name} not available, module may still be running')

    # =====================================================================================
    # 상태 전환: 단계 / 작업을 시작하거나 끝낼 때 부르는 함수들
    # =====================================================================================
    def begin_stage(self):
        """queue 맨 앞 단계를 시작: 큰 상태를 그 단계 이름으로 바꾸고 첫 번째 작업부터"""
        self.set_state(self.queue[0])
        self.job_idx = 0
        targets = LIFECYCLE.get(self.state, {})
        if not targets:
            self.begin_job()
            return
        # 라이프사이클 노드부터 맞추고(WAIT_LIFECYCLE) 그다음 첫 작업
        for name, target in targets.items():
            self.lc[name].set_target(target)
            self.lc_used.add(name)
        self.phase = 'WAIT_LIFECYCLE'
        self.phase_t0 = self.job_t0 = self.now()
        self.set_detail(f'{self.state}: lifecycle ' + ', '.join(f'{n} -> {t}' for n, t in targets.items()))

    def begin_job(self):
        """작업 하나 시작: phase 를 WAIT_SERVICE 로 두고 시각 기록.
        (여기서 바로 서비스를 부르지 않음. 다음 tick 의 step_job 이 서비스를 확인하고 부름)"""
        self.phase = 'WAIT_SERVICE'
        self.phase_t0 = self.job_t0 = self.now()
        self.set_detail(f'{self.job_label()}: waiting for {self.current_job().start}')

    def job_done(self):
        """작업 하나가 성공했을 때: 같은 단계의 다음 작업 -> 다음 단계 -> 없으면 DONE"""
        self.job_idx += 1
        if self.job_idx < len(STAGES[self.state]):     # 같은 단계의 다음 작업
            self.begin_job()
            return
        self.queue.pop(0)                               # 이 단계는 끝 -> 목록에서 뺌
        if self.queue:                                  # 다음 단계
            self.begin_stage()                          #   예: LANE_DRIVE 성공 -> NAV_3D 시작
        else:                                           # 남은 단계 없음 -> 미션 끝
            self.phase = None
            self.set_state('DONE')
            self.set_detail('mission done')

    def fail(self, reason):
        """실패: 남은 단계 지우고 FAILED. 이유는 detail 로 (UI 에 표시됨)"""
        self.queue, self.phase = [], None
        self.set_state('FAILED')
        self.set_detail(reason, warn=True)

    # =====================================================================================
    # 상태 머신 본체
    # =====================================================================================
    def tick(self):
        """타이머가 0.1초마다 부름. 단계 실행 중이면 한 칸 진행하고, 항상 지금 상태를 발행"""
        for name in self.lc_used:       # 라이프사이클 전환 진행 (기다리지 않음)
            self.lc[name].tick(self.now())
        if self.state in STAGES:        # IDLE / DONE / FAILED / ESTOP 이면 할 일 없음
            self.step_job()
        self.state_pub.publish(String(data=self.state))

    def step_job(self):
        """지금 작업을 한 칸 진행. 여기서는 절대 기다리지 않음 (기다리면 노드 전체가 멈춤)"""
        job, label, t = self.current_job(), self.job_label(), self.now()

        # ---- phase 0: 이 단계의 라이프사이클 노드가 목표 상태가 됐나? (LIFECYCLE) ----
        if self.phase == 'WAIT_LIFECYCLE':
            groups = [self.lc[n] for n in LIFECYCLE[self.state]]
            desc = ', '.join(g.describe() for g in groups)
            if all(g.done() for g in groups):
                self.begin_job()
            elif any(it.error.endswith('실패') for g in groups for it in g.items):   # 노드가 전환을 거절
                self.fail(f'{self.state}: lifecycle failed ({desc})')
            elif any(g.missing() for g in groups) and t - self.phase_t0 > self.service_wait:
                if self.simulate:
                    self.set_detail(f'{self.state}: lifecycle node not running -> skip (simulate)')
                    self.begin_job()
                else:
                    self.fail(f'{self.state}: lifecycle node not running ({desc})')
            elif t - self.phase_t0 > self.lifecycle_wait:
                self.fail(f'{self.state}: lifecycle timeout {self.lifecycle_wait:.0f}s ({desc})')

        # ---- phase 1: 모듈의 start 서비스가 켜져 있나? ----
        elif self.phase == 'WAIT_SERVICE':        # 모듈의 시작 서비스가 뜰 때까지
            client = self.srv_clients[job.start]
            if client.service_is_ready():       # 서비스가 보이면
                self.start_seq = self.seq       # 이 번호 뒤에 온 상태 메시지만 이번 실행의 결과로 봄
                self.accept_future = client.call_async(Trigger.Request())   # start 호출 (응답은 안 기다림)
                self.phase, self.phase_t0 = 'WAIT_ACCEPT', t
                self.set_detail(f'{label}: call {job.start}')
            elif t - self.phase_t0 > self.service_wait:     # service_wait_sec(5초) 넘게 안 보이면
                if self.simulate:                           #   simulate 모드: 가짜로 성공 처리하러
                    self.phase, self.phase_t0 = 'SIMULATE', t
                    self.set_detail(f'{label}: {job.start} not available -> simulate {self.simulate_sec:.0f}s')
                else:                                       #   보통: 모듈이 안 켜져 있음 -> 실패
                    self.fail(f'{label}: {job.start} not available (module not running?)')

        # ---- phase 2: start 요청에 모듈이 뭐라고 대답했나? ----
        elif self.phase == 'WAIT_ACCEPT':       # 시작 요청의 응답
            if self.accept_future.done():       # 응답이 왔으면
                r = self.accept_future.result()
                if r is None or not r.success:  # 거절 (예: lane_drive 가 '이미 실행 중')
                    self.fail(f'{label}: start rejected ({r.message if r else "no response"})')
                else:                           # 받아들임 -> 이제 결과를 기다림
                    self.phase, self.phase_t0 = 'RUNNING', t
                    self.set_detail(f'{label}: running ({r.message})')
            elif t - self.phase_t0 > self.service_wait:     # 5초 넘게 응답이 없으면 실패
                self.fail(f'{label}: no response from {job.start}')

        # ---- phase 3: 모듈이 일하는 중. 상태 토픽으로 끝났다고 알려 주길 기다림 ----
        elif self.phase == 'RUNNING':           # 모듈이 'succeeded' / 'failed' 를 보낼 때까지
            seq, text = self.last_status[job.status]        # on_status 가 저장해 둔 마지막 상태
            if seq > self.start_seq:                        # start 이후에 온 메시지일 때만 판단
                if text.startswith('succeeded'):            #   성공 -> 다음 작업/단계로
                    self.job_done()
                    return
                if text.startswith('failed'):               #   실패 -> FAILED
                    self.fail(f'{label}: {text}')
                    return
                # 그 밖의 글(running, navigating 1/1 ... 등)은 진행 상황으로 UI 에 보여 주기만 함
                self.set_detail(f'{label}: {text}')
            if t - self.job_t0 > job.timeout:               # Job.timeout 을 넘기면
                self.cancel_module()                        #   모듈에 취소 보내고
                self.fail(f'{label}: timeout {job.timeout:.0f}s')   # 실패

        # ---- (simulate 전용) 모듈이 없을 때 몇 초 뒤 성공한 것으로 침 ----
        elif self.phase == 'SIMULATE':
            if t - self.phase_t0 >= self.simulate_sec:
                self.job_done()


def main():
    """ros2 run luco_taskplanner planner 로 실행하면 여기서 시작 (setup.py 의 entry_points)"""
    rclpy.init()                 # ROS 2 통신 시작
    node = TaskPlanner()         # 노드 생성 (__init__ 실행 = 준비)
    try:
        rclpy.spin(node)         # 여기서 계속 돌면서 타이머 / 서비스 / 토픽 콜백을 처리 (Ctrl+C 전까지)
    except KeyboardInterrupt:    # Ctrl+C
        pass
    finally:
        node.destroy_node()      # 노드 정리
        rclpy.try_shutdown()     # ROS 2 통신 종료 (이미 종료됐으면 그냥 넘어감)
