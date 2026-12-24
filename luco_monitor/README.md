# luco_monitor

LUCO 모니터링 화면(Qt): 카메라 영상, 지도 위 위치·목표·경로, WASD 키보드 조종, Nav2·미션 정지.

## 빌드와 실행

```bash
cd ~/test_ws && colcon build --packages-select luco_monitor && source install/setup.bash
ros2 run luco_monitor luco_monitor
```

화면이 있는 PC(노트북, 운영 PC)에서 실행합니다. SSH 접속 상태에서는 창이 뜨지 않습니다.
로봇 PC와 `ROS_DOMAIN_ID`와 DDS 설정이 같아야 합니다(상단 `DOMAIN` 칸에서 확인).
luco3dnav를 쓰는 로봇이면 양쪽 터미널에서 `luco_net.sh`를 source (맥은 `luco_net`)한 뒤 실행합니다.
Zenoh 통신으로 실행하려면 [../zenoh/README.md](../zenoh/README.md) 참고 (기존 설정은 그대로, 스크립트 하나로 실행).

## 파라미터

| 이름 | 기본값 | 설명 |
|---|---|---|
| `cmd_vel_topic` | `/front/cmd_vel` | 키보드 명령을 보낼 토픽 (정면 = 카메라 쪽 기준, 아래 "정면" 참고) |
| `stamp_with_now` | `false` | `false`면 stamp를 0으로 보내고 컨트롤러가 수신 시각으로 채움 (PC 간 시계 차이 영향 없음) |
| `max_linear` | `1.0` | 직진 속도 입력 상한 [m/s] |
| `max_angular` | `1.2` | 회전 속도 입력 상한 [rad/s] |
| `map_topic`, `plan_topic` | `/map`, `/front/plan` | 지도, Nav2 경로 (방향은 정면 기준) |
| `cloud_topic` | `/fastlio2/gui_cloud` | 라이다 점 (로봇 gui_cloud 가 2 Hz, 점 1/2 로 줄여 냄. Nav2 용 body_cloud_nav 를 직접 받으면 WiFi 전송이 막혀 로봇 충돌 감시가 늦어졌음). 3D 주행(Nav2, 3D Nav 미션 PRECHECK~NAV_TO_ZONE) 중에만 받고, 끝나고 5초 뒤 구독을 없앰. `""`면 아예 끔 |
| `cloud_always` | `false` | `true`면 3D 주행이 아닐 때도 라이다 점을 받음 |
| `cloud_min_z`, `cloud_max_z` | `0.15`, `0.8` | 표시할 점의 높이 (로봇 바닥 기준) [m] |
| `head_image_topic` | `/head/camera/color/image_raw/compressed` | `CAM_HEAD` 영상 (헤드 원본, 아래 왼쪽 칸). 압축 영상(`CompressedImage`)만 됨, `""`면 끔 |
| `arm_image_topic` | `/camera/camera/color/image_raw/compressed` | `CAM_ARM` 영상 (손목 원본, 아래 오른쪽 칸) |
| `map_frame`, `base_frame`, `lio_frame` | `map`, `base_front`, `lio_world` | TF 프레임 |
| `lane_debug_topic` | `/lane/debug/image/compressed` | 차선 주행 중 헤드 칸 / 큰 칸 `LANE` 영상 (차선 색 검출) |
| `main_view` | `auto` | 처음 큰 칸에 보일 것: `auto`(미션에 맞춰), `map`, `robot`, `lane`, `arm`, `head` (실행 중에는 큰 칸 위 `VIEW` 목록으로) |
| `map_view` | `rviz` | 지도를 `rviz`(RViz 화면 그대로) / `2d`(직접 그린 지도)로. 실행 중에는 `VIEW` 옆 목록으로 |
| `rviz_config` | `""` | RViz 지도 설정 파일. 빈 값이면 패키지의 `rviz/monitor.rviz` |
| `camera_aspect` | `1.333` | 왼쪽 카메라 칸 비율 (가로 / 세로, 640x480 = 4:3) |
| `lane_grid_topic`, `lane_known_topic`, `lane_path_topic` | `/lane_grid`, `/lane/known`, `/lane/path` | 차선 주행 중 지도에 겹칠 차선 지도 / 본 칸 / 경로 |
| `odom_frame` | `lio_world` | 차선 지도 좌표 (lucoCV lane_nav 기본 = FAST-LIO). 차선 주행을 `odom_frame:=odom`(휠)으로 켰으면 `odom` |
| `box_debug_topic` | `/box_pose_node/debug/compressed` | 상자 위치추정 중 헤드 칸 영상 (검출 박스) |
| `box_cloud_topic`, `box_markers_topic` | `/box_pose_node/cloud`, `/box_pose_node/markers` | `BOX` 화면의 컬러 점군 / 상자 |
| `vision_debug_topic` | `/victim_box/debug/image/compressed` | `VISION` 화면 (lucoCV victim_box_node: 원형 표적 / 회전 원판 / QR / 하즈맷 판정) |

```bash
ros2 run luco_monitor luco_monitor --ros-args -p cloud_topic:='""'   # 라이다 점 끄기
```

## 정면

로봇 정면은 **카메라가 보는 쪽**입니다. W가 카메라 쪽이고, 지도의 로봇·도착 방향 화살표도 카메라 쪽을 가리킵니다.
Nav2(`START`, `STEP`의 S2)만 **라이다 쪽**을 앞세워 달리므로, 미션 중에는 로봇이 화살표 반대쪽으로 움직이는 것이 정상입니다.

- 방향 변환은 로봇의 `front_drive`(`luco3dnav_navigation`)가 하고 `bringup_luco`가 같이 켭니다. 로봇의 `luco3dnav`가 2026-12-09 이후 버전이어야 합니다.
- `front_drive`가 없으면 WASD가 안 먹고(로그에 `/front/cmd_vel 을 받는 노드가 없음`) 지도에 `위치 정보 없음`이 뜹니다.
- `cmd_vel_topic`을 `/drive_guard/cmd_vel`이나 `/diff_drive_controller/cmd_vel`로 바꾸면 W가 라이다 쪽이 됩니다.

## 카메라

화면은 세 칸: 왼쪽에 카메라 두 칸 (위 `CAM_HEAD` 헤드, 아래 `CAM_ARM` 손목, 항상 원본, 4:3), 그 오른쪽 가운데에 큰 칸 `MAIN`.

- 큰 칸 `MAIN`은 위 `VIEW` 목록으로: `AUTO`(기본) = 미션에 맞춰 바뀜
  - 3D 주행(Nav2, 3D Nav 미션) · GOTO · 대기 중 → 지도 (`MAP`)
  - 2D 차선 주행 → 2D 지도 (`MAP`, 차선 지도 겹침). 차선 검출 영상은 헤드 칸으로
  - 탐지 미션 (`victim_box_node` active) → 판정 화면 (`VISION`).
    상태(`/victim_box/status`)와 확정 결과(`/victim_box/result`)는 로그 칸에
  - 상자 파지 (Task Planner `GRASP_SUPPLY`) → 단계 내내 `BOX` (위치추정 중엔 헤드 칸 `BOX DEBUG`,
    손목 카메라는 `CAM_ARM` 칸)
  - 상자 위치추정 (`box_pose_node` active, 다른 단계) → RViz 상자 + 컬러 점군 (`BOX`)
  - 그 밖의 미션 단계 (매니퓰레이터: 팔 준비, 파지 등) → RViz 로봇 모델 가까이 (`ROBOT`). RViz 가 없으면 손목 카메라
- 직접 고르기: `MAP`, `ROBOT`, `LANE`, `ARM`, `HEAD`, `BOX`, `VISION`. 칸 제목에 지금 보이는 것과 `(AUTO)` 표시
- 지도가 아닐 때는 지도를, 지도일 때는 큰 칸 영상 구독을 끔

`bringup_luco`가 카메라도 같이 켭니다 (끄려면 `with_cameras:=false`). 카메라만 따로 켤 때는 로봇 PC에서:

```bash
ros2 launch luco3dnav_bringup cameras.launch.py              # 헤드 + 손목, 640x480 15 fps
ros2 launch luco3dnav_bringup cameras.launch.py head:=false  # 손목만
```

- 칸 제목에 받는 속도(fps), 마우스를 올리면 토픽 이름. 2초 넘게 영상이 없으면 `NO SIGNAL`
- 영상이 안 나오면 카메라 로그에서 `Device USB type`이 3.x인지 확인 (2.1이면 케이블 / 포트 교체)
- 와이파이 사용량은 손목 카메라 1대에 약 0.4 MB/s

## 2D 차선 주행 (lucoCV lane_nav)

`/lane_drive/status` 가 출발 준비 ~ 정리 중이면 (태스크 플래너 `LANE_DRIVE` 또는 `/lane_drive/start`):

- 큰 칸 (AUTO) `MAIN · MAP`, 지도 목록이 자동으로 `2D` 로 바뀜. 헤드 칸은 `CAM_HEAD · LANE` 차선 검출 영상
  (초록 = 흰 선, 빨강 = 노란 선). 차선 주행이 끝나면 지도 목록 / 헤드 칸이 원래대로 돌아감
- 지도(`MAP`)에 차선 지도 겹침: 주황 = 차선 벽, 옅은 파랑 = 본 칸, 초록 = 차선 경로.
  map → odom 을 알면 3D 지도 위에, 모르면(차선 구역이 3D 지도 밖) odom 기준으로 차선 지도만
- 상단 `AUTO`, 주행 소스 `LANE`, 미션 글 `차선 주행: <상태>`

### 2D DRIVE (차선 주행 제어기)

`CONTROL` 옆 칸. 로봇 `lane_drive` 의 `drive_mode` 파라미터를 바꿈 (다음 출발부터, 주행 중에는 목록이 꺼짐).

| CTRL | MPPI | drive_mode | 동작 |
|---|---|---|---|
| `RPP` | (꺼짐) | `rpp` | RPP, 장애물 앞에서 멈춤 |
| `MPPI` | `STOP ONLY` | `mppi` | MPPI, 지역 지도 = 헤드 깊이 장애물 (정지는 로봇 collision_monitor) |
| `MPPI` | `LANE MAP` | `mppi_lane` | MPPI, 회피 없음 + MPPI 지역 지도에 흰 선 벽 |
| `MPPI` | `12-18` | `mppi_1218` | 12-18 처음 MPPI 그대로 (비교용) |

- 아래 글: 로봇이 알려 준 지금 모드 (`/lane_drive/drive_mode`). 로봇이 거절하면 로그 칸에 이유
- `lane_drive 없음`: 로봇에 lucoCV lane_nav 가 2026-12-21 이후 버전이 아니거나 차선 주행 스택이 안 떠 있음

## 상자 위치추정 (BOX, lucoCV box_pose)

`/box_pose_node/state` 가 `active` 이면 (태스크 플래너가 상자 단계에서 activate):

- 큰 칸 `MAIN · BOX` (AUTO): RViz 로 로봇 모델 + 추정에 쓴 헤드 카메라 **컬러 점군** + **상자** (와이어프레임,
  꼭짓점, 쓴 점, 이름. 초록 = 검증 통과, 빨강 = NG). 로봇 뒤 위에서 카메라 앞 바닥을 보는 시점 (`monitor.rviz` 의 `Box`),
  기준 프레임은 `base_front` (위치추정이 꺼져 있어도 보임). 점군 / 상자는 추정할 때마다 (`box_auto_period`) 갱신
- 헤드 칸 `CAM_HEAD · BOX DEBUG`: 검출 박스(마스크 윤곽 + 이름 / 점수) + 상자 와이어프레임이 그려진 디버그 영상 (약 2 fps)
- `active` 가 아니면 원래대로 (헤드 원본, 점군 / 상자 구독 끔). RViz 가 없으면 `BOX` 큰 칸 = 디버그 영상
- 로봇의 `box_pose` 가 2026-12-16 모니터 연동 버전이어야 함 (`~/state`, `~/cloud`)

## 카메라 장착 보정 (CAM CALIB)

아래 줄 `CONTROL` 옆. 헤드 카메라 장착 각도를 로봇이 바닥으로 재서 저장하고 바로 TF 에 넣음 (lucoCV `camera_calib_tf`).
**로봇을 평평한 바닥에 두고 카메라 앞 1 m 를 비운 뒤** 누르고, 확인 창에서 `Yes`.

| 버튼 | 하는 일 |
|---|---|
| `ANGLE` | 로봇이 pan_node 를 켜서 카메라를 −40 / 0 / +40° 로 돌리며 재고 **카메라 각도**(피치, 롤)만 맞춤 |
| `AXIS+ANGLE` | 같이 돌리며 **pan 축 기울기 + 카메라 각도**를 같이 맞춤 |
| `ANGLE (PAN FIXED)` | pan 을 돌리지 않고 지금 pan 으로 카메라 각도만 (팔이 U2D2 를 쓰고 있어 pan_node 를 못 켤 때) |

- 끝나면 pan 을 가운데로 두고 pan_node 를 끔. 재는 중(15~40 초)에는 버튼이 꺼지고 아래 글에 단계 표시
- 결과: `저장 → TF 적용` (새 값) / `OK` (지금 값이 맞음) / `저장 안 함: 이유` / `실패: 이유`. 마우스를 올리면 전체 글
- 차선 주행 중에는 로봇이 거절함. pan_node 와 팔은 같은 U2D2 라 팔 드라이버가 포트를 쥐고 있으면 `실패`
- 로봇의 `lane_nav` 가 2026-12-16 보정 버튼 버전이어야 함 (`/camera_calib_tf/calibrate_camera`, `calibrate_mount`)

## 지도 (MAP)

위치 추정은 로봇(`luco3dnav`)이 하고 여기서는 표시만 합니다. `VIEW` 옆 목록으로 `RVIZ` / `2D`.

**RVIZ (기본)**: RViz 화면을 그대로 넣음 (`rviz_common`, 별도 노드 `luco_monitor_rviz`). 표시 항목은 `rviz/monitor.rviz`
(지도, 로봇 모델 + 축, 경로 `/front/plan`, 차선 지도 / 경로, 라이다 점). 이 파일을 `rviz2 -d` 로 열어 고쳐 저장해도 됨.

- 왼쪽 드래그: 회전 / 가운데(Shift+왼쪽) 드래그: 이동 / 휠: 확대·축소. 시점은 로봇(`base_front`)을 따라감
- 라이다 점(`LidarCloud`)은 3D 주행 중에만 켬 (2D 와 같은 규칙, 한 번만 받음)
- Wayland 에서는 RViz 처럼 XWayland(xcb)로 뜸. `rviz_common` 이 없거나(맥) Qt6 이면 `2D` 만 빌드됨

**ROBOT**: 같은 RViz 화면을 로봇 가까이 (`monitor.rviz` 의 Saved 시점 `Robot`). 로봇 모델의 팔 / 그리퍼 자세가
지금 로봇 상태대로 보임 → 매니퓰레이터 미션 중 확인용. 로봇이 `/robot_description`(robot_state_publisher)과
팔 `/joint_states` 를 내야 하고, 이 PC 에 `luco_description`(메시 파일)이 있어야 함 (Luco3DNav_ws source).
MAP ↔ ROBOT 을 바꿀 때만 시점이 바뀜 (같은 보기에서 돌려 놓은 시점은 유지).

**2D**: 파랑 = 로봇, 초록 = 경로, 분홍 = 목표와 도착 방향, 빨강 = 라이다 점.

- 휠: 확대·축소 / 드래그: 이동 / 오른쪽 클릭: 다시 로봇 따라가기
- `시작 위치 찾는 중`: 아직 위치 추정 전. `위치 갱신 멈춤`(로봇 회색): TF가 1초 넘게 안 바뀜 → IMU / LIO 확인

## GOTO (지도에서 찍은 곳으로)

미션 목록과 별개인 특별 기능. 큰 칸 왼쪽 위 `GOTO` 버튼.

1. `GOTO` 켬 (파랑) → 로봇이 위치추정 + Nav2 를 켬 (`/mission/goto/start`). 글: `위치추정 켜는 중` → `Nav2 준비 중`
2. `지도를 눌러 끌기` 가 뜨면 지도에서 **누른 곳 = 목표 위치, 끈 쪽 = 도착했을 때 정면(카메라) 방향**.
   RViz 는 2D Goal Pose 도구, 2D 지도는 주황 화살표 (거의 안 끌면 로봇에서 그 점을 보는 방향). **로봇이 바로 움직입니다.**
3. 이동 중에 다시 찍으면 목표가 바뀜. 도착하면 로봇이 위치추정 + Nav2 를 끄고 버튼도 꺼짐 (`GOTO 도착`)

- 끄기 / `STOP` / `SPACE`: 취소 (스택도 꺼짐). 미션 실행 중에는 켜지지 않음
- 준비된 뒤 `stack_idle_stop`(기본 300초) 동안 목표를 안 찍으면 로봇이 끔
- 로봇의 `luco3dnav` 가 2026-12-16 GOTO 추가 버전이어야 함 (`mission.py` 의 `/mission/goto/start`, `/mission/goto`)
- RViz 에서 GOTO 중 시점: **오른쪽 드래그 회전, Shift+오른쪽 / 가운데 드래그 이동, 휠 확대·축소** (왼쪽은 목표 찍기)
- 2D 지도에서 GOTO 중에는 지도 이동이 가운데 버튼 드래그
- RViz 에 로봇 메시 없이 좌표축만 보이면 이 PC 에 `luco_description` 이 없는 것 (`Luco3DNav_ws/install/setup.bash` 먼저 source)

## GOSTART (시작점으로)

`GOTO` 옆 버튼. 로봇 mission 노드의 `/mission/gostart/start` 를 부름 → GOTO 와 같이 위치추정 + Nav2 를 켜고,
준비되면 **로봇 쪽 `luco3dnav_navigation/params/mission_goals.yaml` 의 `start: {x, y, yaw_deg}`** 로 바로 이동.
상태 / 취소 / 도착하면 꺼짐은 GOTO 와 같음 (GOTO 버튼도 같이 켜짐). 이동 중 지도에서 찍으면 그쪽으로 바뀜.

- 시작점 좌표는 GUI 가 아니라 Luco3DNav 레포에서 관리 (`goals` 와 같은 좌표 / `yaw_deg` 기준).
  `start` 가 `null` 이면 로봇이 거부하고 로그에 `GOSTART: 시작점 좌표 미설정` 이 뜸
- 로봇의 `luco3dnav` 가 GOSTART 추가 버전이어야 함 (`mission.py` 의 `/mission/gostart/start`)

## CTRL / PLAN (3D 주행 컨트롤러 / 플래너 고르기)

GOSTART 옆 목록 두 개. 로봇 mission 노드가 **다음에 Nav2 를 띄울 때** 적용 (3D 미션, GOTO, GOSTART 모두).
주행 중에 바꾸면 다음 출발부터. 목록은 로봇의 현재 값(`/mission/nav_config`)을 보여주고, 미션 노드가 없으면 꺼짐.

| 목록 | 토픽 (std_msgs/String) | 고를 것 |
|---|---|---|
| `CTRL` | `/mission/controller` | `MPPI` (기본, 10 Hz, 상한 1.0 m/s, CPU 많이 씀) / `RPP` (20 Hz, 순항 0.9 m/s) |
| `PLAN` | `/mission/planner` | `LATTICE` (기본, 방향까지 탐색, 좁은 곳에서 실패할 수 있음) / `SMAC2D` (격자 A*) |

- 이름은 로봇 `luco3dnav_navigation/params/controllers/`, `params/planners/` 의 파일 이름. 없는 이름은 로봇이 거부
- 목표 0.8 m 안에서는 컨트롤러와 상관없이 Graceful 로 접근 (luco3dnav README "도착 접근")
- 로봇의 `luco3dnav` 가 컨트롤러 선택 추가 버전이어야 함. 아니면 로그에 `/mission/controller 를 받는 노드가 없음`

## 미션 (Task Planner)

로봇의 `luco_taskplanner`(`planner` 또는 `planner_bt`, 둘 중 하나만)와 연결. 단계 이름과 순서는 planner 의 `STAGES`:

`S0 IDLE` → `S1 GRASP_SUPPLY`(구호물품 상자 파지, 팔) → `S2 LANE_DRIVE`(2D 차선) → `S3 NAV_3D`(3D 자율주행) → `S4 VICTIM_BOX`(팔) → `S5 DONE`

- `START`: `/task_planner/start` (처음부터 끝까지). planner 가 없으면 로그에 안내만. **로봇이 바로 움직입니다.**
- `STEP`: `MISSION` 목록에서 클릭해 고른 단계만 → `/task_planner/step/<소문자 이름>` (예: `nav_3d`)
- `RESET`: `/task_planner/cancel` (실행 중이면 그 모듈도 취소, `FAILED` / `DONE` / `ESTOP` → `IDLE`)
- `PAUSE`: planner 에 일시정지가 없음 (로그 안내만)
- 표시: 단계 이름(`/task_planner/state`), 진행 글 / 실패 이유(`/task_planner/detail`, 길면 잘림 → 마우스를 올리면 전체),
  `t_state` = 지금 상태가 된 뒤 지난 시간. `FAILED` / `ESTOP` 이면 멈춘 단계를 굵게 둔 채 표시
- 큰 칸 `AUTO`: `LANE_DRIVE` = 2D 지도 (헤드 칸 = 차선 검출 영상), `NAV_3D` = 지도, `GRASP_SUPPLY` = 단계 내내 `BOX`,
  그 밖의 팔 단계 = 상자 위치추정 중이면 `BOX`, 아니면 `ROBOT`
- `PLANNER` 램프: planner 가 떠 있으면 켜짐 (`FAILED` 주황, `ESTOP` 빨강). 상단 `E-STOP`: `/estop`(Bool) 을 보내는 노드가 없으면 `N/A`
- `GOTO` 는 planner 가 단계를 실행 중이면 켜지지 않음

## 정지

- `STOP` 버튼, `SPACE`(조종을 안 켰어도): 키보드 명령, Task Planner(`/task_planner/cancel`), 3D 미션(`/mission/cancel`),
  planner 없이 시작한 차선 주행(`/lane_drive/cancel`), Nav2 목표를 모두 취소.
  취소가 상태 토픽으로 확인될 때까지 다시 요청하고 속도 0을 보냄. 5초 안에 확인이 안 되면 로그에 `STOP 실패`
- **비상정지가 아닙니다.** 통신이 끊기면 로봇에 전달되지 않고, 조이스틱 명령은 막지 못합니다.

## 키보드 조종 (TELEOP)

- `ENABLE` 체크 후 W/S(전진 = 카메라 쪽 / 후진), A/D(좌/우 회전). 누르고 있는 동안만 명령을 보냄 (20 Hz)
- 키를 떼면 0 명령 5회(0.25 s) 후 아무것도 보내지 않음 → 다른 주행 소스와 충돌하지 않음
- Nav2나 미션이 주행 중일 때 키를 누르면 먼저 취소하고, 취소가 확인된 뒤에 키보드로 움직임
- 명령은 `front_drive`와 `luco_drive_guard`를 거침 (느리게 출발, 바퀴가 안 돌면 정지). 조이스틱을 움직이면 조이스틱이 우선
- 창 포커스를 잃으면 자동 정지
- 한/영 키가 한글이면 키가 안 먹을 수 있음

**처음 시험할 때는 바퀴를 띄운 상태에서 방향을 먼저 확인하세요.**

## 화면 갱신 도우미 (mainwindow.cpp)

토픽 구독 콜백에서 아래 함수로 화면을 바꿉니다.

```cpp
setLamp(ui->hbArm, "ok", "ARM");                   // off / ok / warn / error
setTableRow(ui->canTable, 0, {"VESC_L", "110/0x6E", "50.0", "18", "OK"});
setTableRow(ui->dxlTable, 4, {"J5", "15", "TIMEOUT", "--", "--", "--", "-"}, true);  // true = 강조
logEvent("WARN", "DXL J5 (ID 15) no response");
```

| 위젯 | 내용 |
|---|---|
| `runStatePill`, `driveSourceValue`, `batteryValue`, `estopPill`, `domainValue`, `uptimeValue` | 상단 상태줄 |
| `mainView`, `lineView`, `armView` | 영상 칸 (`camera_feed.cpp`가 갱신). `mainView` 는 큰 칸이 지도가 아닐 때 |
| `mapView` | 2D 지도 (`MapView`, `nav_display.cpp`가 갱신). 큰 칸 안. RViz 지도는 `RvizView` (`rviz_view.cpp`) |
| `missionStateLabel`, `missionDescLabel`, `missionTimeLabel`, `missionRetryLabel`, `missionProgress`, `missionStepList` | 미션 |
| `hbBase`, `hbNav`, `hbDrive`, `hbVision`, `hbArm`, `hbPlanner` | 하트비트 램프 (BASE, NAV3D, DRIVE, PLANNER 는 연결됨) |
| `canStatePill`, `canTable`, `canBusStats` | CAN0 탭 |
| `dxlSummaryPill`, `dxlTable` | Dynamixel 탭 (J1~J7, 실제 이름으로 수정) |
| `eventLog` | 이벤트 로그 |
