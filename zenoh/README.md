# Zenoh 통신으로 LUCO 쓰기

평소 통신(Cyclone DDS, `luco_net.sh`)은 **그대로 두고**, 원하는 사람만 Zenoh로 로봇과 UI를 연결하는 방법.
`~/.bashrc`, `cyclonedds_wifi.xml`, `luco_bringup` 은 하나도 안 바꾼다. 터미널(스크립트) 안에서만 설정이 바뀐다.

> 평소 연구실에서는 **기존 Cyclone 을 쓰면 된다.** 측정해 보니 성능이 비슷했다 (아래 7).
> Zenoh 는 대회장처럼 와이파이가 혼잡하거나 멀티캐스트가 문제될 때 쓸 수 있게 연습해 두는 용도.

---

## 1. 두 가지 방법

```
A. rmw_zenoh (모든 노드가 Zenoh)
   로봇 노드들 ─Zenoh─ [router] ══ 와이파이 ══ [router] ─Zenoh─ 노트북 UI

B. bridge (로봇 안은 Cyclone 그대로, 와이파이 구간만 Zenoh)
   로봇 노드들 ─DDS─ [bridge] ══ 와이파이 ══ [bridge] ─DDS─ 노트북 UI
```

| | A. rmw_zenoh | B. bridge |
|---|---|---|
| 로봇 bringup | **Zenoh 로 다시 켜야 함** (`robot_bringup.sh`) | 평소 `bringup_luco` 그대로 |
| Cyclone 쓰는 팀원 | **로봇이 안 보임** (쓰기 전에 팀에 알리기) | 계속 보임 |
| 품질 (카메라 흔들림) | Cyclone 과 비슷 | Cyclone 의 약 2배 |
| 보이는 토픽 | 전부 | 설정에 넣은 것만 |
| 언제 | 팀 전체가 Zenoh 로 연습할 때 | 나만 써 볼 때, 팀원이 로봇 쓰는 중일 때 |

---

## 2. 준비 (처음 한 번)

### rmw_zenoh 설치 (A 를 쓸 PC 전부: 로봇, 노트북)

```bash
sudo apt update                               # 목록부터 (안 하면 404 로 실패할 수 있음)
apt-get -s install ros-jazzy-rmw-zenoh-cpp    # 미리 보기: "0 upgraded, 2 newly installed" 면 안전
sudo apt install ros-jazzy-rmw-zenoh-cpp
```

로봇에는 이미 설치되어 있음 (2026-12-23).

### 이 폴더를 로봇에 복사

스크립트는 이 저장소(노트북)에 있으니 로봇 쪽 스크립트는 복사해서 쓴다.

```bash
cd ~/test_ws/src/ROBIT_LUCO          # 각자 UI 워크스페이스 위치
scp -r zenoh robit@192.168.0.68:~/luco_zenoh
```

### UI 의 RViz 화면이 검은색이면 (Zenoh 와 무관, 빌드 문제)

UI 시작할 때 `rviz_common 없이 빌드됨 -> 2D 지도만 표시` 가 뜨면, 노트북에 Qt6 가 깔려 있어서 Qt6 로 빌드된 것.
Qt5 로 다시 빌드:

```bash
cd ~/test_ws
colcon build --packages-select luco_monitor --cmake-clean-cache \
  --cmake-args -DQT_DIR=/usr/lib/x86_64-linux-gnu/cmake/Qt5
```

---

## 3. A. rmw_zenoh 로 쓰기

순서: **로봇 (router + bringup) → 노트북 (router + UI)**

### 로봇

```bash
ssh robit@192.168.0.68
can_luco                         # 재부팅 후라면 CAN 먼저 (안 하면 ros2_control 이 죽고 팔 토크가 남음)
~/luco_zenoh/rmw_zenoh/robot_bringup.sh          # 인자는 bringup 과 같음, 예: pan_dxl:=false
```

+ Cyclone bringup 이 켜져 있으면 먼저 끄기 (모터, 카메라를 동시에 못 잡음)
+ router 가 없으면 켜고, bringup 을 `RMW_IMPLEMENTATION=rmw_zenoh_cpp` 로 실행
+ bringup 을 꺼도 router 는 남아 있다 (다시 켤 때 그대로 씀). 완전히 끄기: `pkill -x rmw_zenohd`

### 노트북 (각자)

```bash
~/test_ws/src/ROBIT_LUCO/zenoh/rmw_zenoh/laptop_ui.sh            # UI 실행
~/test_ws/src/ROBIT_LUCO/zenoh/rmw_zenoh/laptop_ui.sh --check    # 연결 확인만
```

+ 노트북 router 를 켜서 로봇 router 에 붙이고, UI 를 rmw_zenoh + 도메인 79 로 띄운다
+ UI 를 닫으면 이 스크립트가 켠 router 도 꺼진다
+ 팀원 여러 명이 각자 실행해도 된다 (로봇 router 가 노트북 여러 대를 받음). 다만 UI 마다 카메라 영상을 따로 받아서 와이파이 부담이 늘어남 (UI 하나에 약 5 MB/s)
+ 로봇 IP 가 바뀌면: `LUCO_ROBOT_IP=192.168.0.70 ./laptop_ui.sh`

### 원래대로

로봇 bringup Ctrl+C → 로봇 새 터미널에서 평소처럼 `bringup_luco`. 설정 파일은 바뀐 게 없다.

---

## 4. B. bridge 로 쓰기

순서: **로봇 bringup (평소대로) → 로봇 bridge → 노트북 bridge + UI**

### 로봇

```bash
bringup_luco                                    # 평소대로 (터미널 1)
~/luco_zenoh/bridge/robot_bridge.sh             # 터미널 2, bringup 이 다 뜬 뒤 (약 30 초)
```

### 노트북

```bash
# bridge 프로그램 (처음 한 번): 로봇에 있는 것을 복사
scp robit@192.168.0.68:/usr/bin/zenoh-bridge-ros2dds ~/test_ws/src/ROBIT_LUCO/zenoh/bridge/

# luco_net.sh 를 source 하지 않은 새 터미널에서
~/test_ws/src/ROBIT_LUCO/zenoh/bridge/laptop_ui.sh
```

+ `/tf_static` 모음 노드(`tf_static_relay.py`) → bridge → UI 순서로 켠다
+ **bringup 을 껐다 켜면 bridge 두 개도 다시 켤 것.** 안 그러면 데이터가 2배, 4배로 중복된다
+ UI 에 보낼 토픽을 추가하려면 `robot_bridge.json5` 와 `laptop_bridge.json5` **둘 다** 고친다 (방향이 반대, 같은 토픽을 양쪽 방향에 넣으면 루프)

---

## 5. 안 될 때

| 증상 | 원인 / 확인 |
|---|---|
| `Package 'rmw_zenoh_cpp' not found` | 설치 안 됨 (2) |
| 설치할 때 `404 Not Found` | `sudo apt update` 먼저 |
| `Package 'luco_bringup' not found` | `~/luco_ws` 를 source 안 함 (`robot_bringup.sh` 는 자동으로 함) |
| `Address already in use` (7447) | router 가 이미 켜져 있음. 무시해도 됨. 단 **bridge 와 rmw_zenoh 는 둘 다 7447 을 써서 동시에 못 씀** |
| UI 에 아무것도 안 뜸 (A) | 스크립트 없이 직접 켰다면: UI 터미널에 `ZENOH_CONFIG_OVERRIDE` 가 남아 있지 않나 (`unset ZENOH_CONFIG_OVERRIDE`), `ROS_DOMAIN_ID=79` 인가, `RMW_IMPLEMENTATION=rmw_zenoh_cpp` 인가 |
| 연결은 됐는데 데이터가 안 옴 (A) | 도메인 번호가 다름. rmw_zenoh 는 도메인을 주소 앞에 붙여서 79 와 0 은 서로 안 보임 |
| `ros2 topic list` 결과가 이상함 | 예전 설정으로 켜진 daemon. `ros2 topic list --no-daemon` 또는 `ros2 daemon stop` |
| bringup 이 Cyclone 으로 켜짐 | export 를 다른 터미널에서 함. 확인: `tr '\0' '\n' < /proc/<launch pid>/environ \| grep RMW` |
| RViz 로봇 모델이 깨짐 (B) | `/tf_static` 이 일부만 옴 → `laptop_ui.sh` 로 켰나 (모음 노드가 bridge 보다 먼저 떠야 함) |
| 카메라가 30 Hz 로 옴 (B) | 중복. bridge 두 개 다시 켜기 |
| bridge 가 Ctrl+C 로 안 꺼짐 | `kill -9 <pid>` |
| 지도 / 로봇 모델이 안 뜨고 bringup 에 `No CAN status from VESC` | Zenoh 문제 아님. `can_luco` 안 함 |

---

## 6. 원리 (짧게)

+ **rmw_zenoh** : 각 PC 의 router(`rmw_zenohd`, TCP 7447)가 안내 데스크. 노드는 자기 PC router 에 등록해서 상대를 소개받고, 같은 PC 안에서는 노드끼리 직접 TCP 로 주고받는다. PC 사이는 router 끼리 연결로 오간다. 멀티캐스트를 안 쓴다
+ **bridge** : `zenoh-bridge-ros2dds` 가 DDS 참가자이면서 Zenoh 세션. 로봇 DDS 토픽을 대신 구독해서 바이트 그대로 Zenoh 로 보내고, 노트북 bridge 가 노트북 안에서 DDS 로 다시 내보낸다. 노트북은 도메인 80 + LOCALHOST 로 로봇과 DDS 로 직접 붙지 않게 한다
+ 공유기, IP 는 그대로다. Zenoh 의 "router" 는 기계가 아니라 프로그램

---

## 7. 측정 결과 (2026-12-22 ~ 23, 노트북 1대, 카메라 + 점군 + 상태 동시 30 초)

| | Cyclone (원래) | bridge | rmw_zenoh |
|---|---|---|---|
| 카메라 / 점군 / 상태 주기 | 15 / 9.9 / 10 Hz | 같음 | 같음 |
| 카메라 흔들림 (std dev) | 6.0 ms | 14.3 ms | 5.8 ms |
| 점군 흔들림 | 8.1 ms | 12.6 ms | 10.7 ms |
| 노트북 와이파이 송신 | 90 KB/s | 11 KB/s | 15 KB/s |
| 로봇 CPU | 약 15 % | – | 16 % (router 1.8 %) |

+ 측정 시각과 와이파이 상태가 달라서 1 ~ 3 ms 차이는 의미 있게 보기 어렵다
+ 지연(RTT)은 아직 안 쟀다
+ rmw_zenoh 로 GOSTART 했을 때 Nav2 가 MPPI `Optimizer fail to compute path` 로 실패한 적이 있음. Zenoh 탓인지는 같은 조건의 Cyclone 과 비교가 필요 (미확인)

---

## 파일

| 파일 | 어디서 | 하는 일 |
|---|---|---|
| `rmw_zenoh/robot_bringup.sh` | 로봇 | router 켜기 + bringup 을 rmw_zenoh 로 |
| `rmw_zenoh/laptop_ui.sh` | 노트북 | router 켜기 (로봇에 접속) + UI 를 rmw_zenoh 로. `--check` = 연결 확인만 |
| `bridge/robot_bridge.sh` | 로봇 | 로봇 bridge (bringup 은 평소대로) |
| `bridge/robot_bridge.json5` | 로봇 | 로봇 bridge 설정: 어떤 토픽을 어느 방향으로 |
| `bridge/cyclonedds_bridge.xml` | 로봇 | 로봇 bridge 전용 Cyclone 설정 (멀티캐스트만 끈 복사본) |
| `bridge/laptop_ui.sh` | 노트북 | tf_static 모음 노드 + 노트북 bridge + UI |
| `bridge/laptop_bridge.json5` | 노트북 | 노트북 bridge 설정 (로봇 쪽과 방향 반대) |
| `bridge/tf_static_relay.py` | 노트북 | bridge 를 거치면 `/tf_static` 이 일부만 오는 문제를 모아서 해결 |
