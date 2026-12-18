# 팔 미션 ↔ task planner 약속 (2026-12-16)

planner(`luco_taskplanner`)가 팔 미션을 실행하는 방법입니다.
2D(`lane_drive`), 3D(`mission.py`)와 **같은 형식**입니다.
팔 노드는 아래 주소만 맞추면 planner에 바로 붙습니다.

## 미션 두 개

| planner 단계 | 주소 앞부분 | 제한시간 | `succeeded`를 보내는 시점 |
|---|---|---|---|
| GRASP_SUPPLY (1번째) | `/arm/grasp_supply` | 120 s | 구호물품 상자를 잡아 **라이다 위에 내려놓고, 팔이 접힌 자세(○ home)로 돌아왔을 때** (바로 다음에 팔 전원을 끄고 2D 주행이 출발함. 아래 "팔 전원") |
| VICTIM_BOX (마지막) | `/arm/victim_box` | 180 s | 상자를 놓고 **팔이 접힌 자세**로 돌아왔을 때 (이게 끝나면 전체 미션 DONE) |

제한시간은 임시값입니다. GRASP_SUPPLY 의 성공 기준은 2026-12-16 팔 담당과 정함 (주행 중 팔 전원을 끄므로 상자를 들고 갈 수 없음).

팔 쪽 구현: `luco_arm` 저장소의 `luco_arm_grasp` (`grasp_supply` 노드). VICTIM_BOX 는 아직 없음.

## 팔 전원 (`arm_hardware` 라이프사이클 노드)

팔과 카메라 팬 모터(ID 0)는 같은 U2D2 를 씁니다. 주행 중 팬(`pan_node`)이 U2D2 를 쓰려면 팔이 버스를 비켜 줘야 합니다.
그래서 팔 전원은 `luco_arm_grasp` 의 **라이프사이클 노드 `/arm_hardware`** 의 상태로 둡니다.
planner(`planner.py`)는 단계를 시작하기 전에 `LIFECYCLE` 표대로 이 노드를 맞춥니다 (`lane_nav` 의 `LifecycleGroup` 사용).

| 단계 | `/arm_hardware` |
|---|---|
| GRASP_SUPPLY | active |
| LANE_DRIVE | inactive |
| NAV_3D | inactive |
| VICTIM_BOX | active |

| 상태 | 팔 |
|---|---|
| active | 팔 하드웨어(`LucoArmSystem`) active + `arm_controller`, `gripper_controller` 켬 |
| inactive | 팔을 ○ home(몸체에 얹히는 자세)으로 접음 → 컨트롤러 끔 → 하드웨어 unconfigured (토크 꺼짐, U2D2 읽기·쓰기 멈춤). `joint_state_broadcaster` 는 다시 켜서 바퀴·팬 관절 상태는 계속 나감 |

- **그리퍼가 닫혀 있으면(상자를 쥔 채면) 팔이 끄기를 거절**합니다 → planner 는 그 단계를 FAILED 로 멈춥니다 (`lifecycle failed (...)`). 상자를 떨어뜨리지 않게.
- 전환이 60 s(`lifecycle_wait_sec`) 안에 안 끝나도 FAILED.
- `/arm_hardware` 가 아예 없으면: `simulate:=true` 면 건너뛰고, 아니면 FAILED (`lifecycle node not running`).
- 그래서 `lane_drive` 의 `arm_release_service` / `arm_acquire_service` 는 쓰지 않습니다 (비워 둠).
- 손으로 확인: `ros2 lifecycle get /arm_hardware`, `ros2 lifecycle set /arm_hardware deactivate` / `activate`

## 미션마다 만들 것 (3개)

| 주소 | 형식 | 규칙 |
|---|---|---|
| `<앞부분>/start` | `std_srvs/srv/Trigger` | **바로 응답**합니다. 시작할 수 있으면 `success=True`, 못 하면 `success=False`와 `message`에 이유를 넣습니다. 실제 동작은 응답한 다음에 진행합니다. 서비스 안에서 동작이 끝날 때까지 기다리면 안 됩니다. |
| `<앞부분>/cancel` | `std_srvs/srv/Trigger` | 동작을 멈추고 안전한 상태로 갑니다. planner가 취소, 제한시간 초과, E-stop 때 부릅니다. |
| `<앞부분>/status` | `std_msgs/msg/String`, QoS **TRANSIENT_LOCAL** (depth 1) | 진행 상황 글입니다. 상태가 바뀔 때마다 보냅니다. |

## status 글 규칙

planner는 **글의 첫 단어만** 봅니다.

| 글의 시작 | planner의 반응 |
|---|---|
| `succeeded` | 이 단계 성공 → 다음 단계로 넘어감 |
| `failed` | 실패 → 미션 전체를 FAILED로 멈춤. 글 전체가 UI에 실패 이유로 보임 |
| 그 외 | 판단에는 쓰지 않음. UI에 진행 상황으로 보여주기만 함 |

1. 끝날 때는 **반드시** `succeeded…` 또는 `failed: <이유>` 중 하나를 보냅니다. 안 보내면 planner는 제한시간까지 기다립니다.
2. `start`를 받으면 새 실행이므로 처음 상태부터 다시 보냅니다.
3. `failed:` 뒤에는 이유를 적어 주세요. 예: `failed: box not found`, `failed: grasp slipped`

중간 글은 자유롭게 정해도 됩니다. 예시:

```
grasp_supply: detecting → approaching → grasping → lifting → succeeded
victim_box:   detecting → approaching → placing → retracting → succeeded
```

## 같이 정할 것

- 성공 기준과 제한시간 (위 표)
- cancel이나 E-stop 때 팔이 할 일: 지금 `grasp_supply` 는 MoveIt 이동을 취소하고 그 자리에 멈춥니다 (토크는 켜 둠).
- 상자 위치: 팔 노드(`grasp_supply`)가 `box_pose_node` 를 activate 하고 `~/get_pose` 를 직접 부릅니다. 끝나면 다시 inactive. planner는 관여하지 않습니다.

## 시험 방법 (팔 없이)

가짜 팔 노드 `mock_arm`이 위 약속을 그대로 흉내 냅니다. 팔은 움직이지 않습니다.

```bash
ros2 run luco_taskplanner mock_arm                                # 단계마다 1초, 끝나면 succeeded
ros2 run luco_taskplanner mock_arm --ros-args -p result:=failed   # 실패 흐름
ros2 run luco_taskplanner mock_arm --ros-args -p reject:=true     # start 거절 흐름

# 팔 미션만 따로 실행 (planner가 켜져 있어야 함)
ros2 service call /task_planner/step/grasp_supply std_srvs/srv/Trigger
ros2 service call /task_planner/step/victim_box   std_srvs/srv/Trigger
ros2 topic echo /arm/grasp_supply/status
```

진짜 팔 노드를 만들 때는 `mock_arm.py`의 `run_steps` 안 "기다리는 부분"을 실제 동작으로 바꾸면 됩니다.
진짜 노드와 mock을 **동시에 켜면 안 됩니다.** 같은 서비스 이름이 두 개 생깁니다.

`mock_arm` 은 `/arm_hardware` 를 흉내 내지 않습니다. mock_arm 으로 흐름만 볼 때는 planner 를 `simulate:=true` 로 켜면
팔 전원 단계는 건너뜁니다. 진짜 팔 노드로 할 때는 `ros2 run luco_arm_grasp arm_hardware` 도 켜야 합니다.
