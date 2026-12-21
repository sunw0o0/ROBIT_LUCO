#include "luco_monitor/mainwindow.hpp"
#include "ui_mainwindow.h"

#include <QAbstractItemView>
#include <QApplication>
#include <QComboBox>
#include <QHBoxLayout>
#include <QDateTime>
#include <QHeaderView>
#include <QKeyEvent>
#include <QMessageBox>
#include <QSignalBlocker>
#include <QStyle>

#include <cmath>
#include <tuple>

#ifdef LUCO_WITH_RVIZ
#include <ament_index_cpp/get_package_share_directory.hpp>

#include "luco_monitor/rviz_view.hpp"
#endif

namespace
{
constexpr int kTeleopPeriodMs = 50;   // 20 Hz (cmd_vel_timeout 0.5 s보다 충분히 짧게)
constexpr int kZeroBurstCount = 5;    // 키를 떼면 정지 명령을 5번(0.25 s) 보내고 멈춤
constexpr qint64 kCanStaleMs = 3000;  // can_monitor는 2 Hz. 이만큼 안 오면 NO DATA

void repolish(QWidget * w)
{
  w->style()->unpolish(w);
  w->style()->polish(w);
}

QString signedFixed(double value)
{
  return QString("%1%2").arg(value >= 0.0 ? "+" : "").arg(value, 0, 'f', 2);
}
}  // namespace

MainWindow::MainWindow(rclcpp::Node::SharedPtr node, QWidget * parent)
: QMainWindow(parent), ui(new Ui::MainWindow), node_(std::move(node))
{
  ui->setupUi(this);

  // ---- ROS 파라미터 ----
  // cmd_vel_topic : 키보드 명령을 보낼 토픽. 로봇 정면 = 카메라 쪽이라 기본은 /front/cmd_vel:
  //                 로봇의 front_drive(luco3dnav)가 전진 부호를 바꿔 바퀴 감시 노드(luco_drive_guard)로 넘김.
  //                 조이스틱 입력(/drive_guard/joy_cmd_vel)은 luco_joy가 0을 계속 보내서 같이 쓸 수 없음
  // stamp_with_now: true면 이 PC 시각으로 stamp를 찍음.
  //                 false(기본)면 stamp를 비워 보내고, 받는 쪽 컨트롤러가 수신 시각으로 채움
  //                 → 운영 PC와 로봇 PC 시계가 어긋나도 명령이 버려지지 않음
  const auto topic = node_->declare_parameter<std::string>(
    "cmd_vel_topic", "/front/cmd_vel");
  stamp_with_now_ = node_->declare_parameter<bool>("stamp_with_now", false);
  const double max_linear = node_->declare_parameter<double>("max_linear", 1.0);
  const double max_angular = node_->declare_parameter<double>("max_angular", 1.2);
  ui->linearSpeedSpin->setMaximum(max_linear);
  ui->angularSpeedSpin->setMaximum(max_angular);

  cmd_pub_ = node_->create_publisher<geometry_msgs::msg::TwistStamped>(topic, 10);
  const QString qtopic = QString::fromStdString(topic);
  ui->teleopBox->setTitle(QString("TELEOP (WASD) → %1").arg(qtopic));

  // ---- 상단 상태줄 / 아래 상태 줄 ----
  const QByteArray domain = qgetenv("ROS_DOMAIN_ID");
  const QString domain_text = domain.isEmpty() ? QString("0") : QString::fromUtf8(domain);
  ui->domainValue->setText(domain_text);
  if (domain.isEmpty()) {
    ui->domainValue->setToolTip("ROS_DOMAIN_ID가 설정되지 않아 기본값 0을 사용 중");
  }
  const QByteArray rmw = qgetenv("RMW_IMPLEMENTATION");
  const QString node_name = QString::fromStdString(node_->get_fully_qualified_name());
  ui->statusbar->showMessage(
    QString("node=%1   ROS_DOMAIN_ID=%2   rmw=%3   cmd_vel=%4   stamp=%5")
    .arg(node_name, domain.isEmpty() ? QString("0(default)") : domain_text,
    rmw.isEmpty() ? QString("default") : QString::fromUtf8(rmw), qtopic,
    stamp_with_now_ ? QString("now") : QString("zero")));

  uptime_.start();
  connect(&uptime_timer_, &QTimer::timeout, this, [this]() {
      const qint64 s = uptime_.elapsed() / 1000;
      ui->uptimeValue->setText(QString("%1:%2:%3")
        .arg(s / 3600, 2, 10, QChar('0'))
        .arg((s / 60) % 60, 2, 10, QChar('0'))
        .arg(s % 60, 2, 10, QChar('0')));
    });
  uptime_timer_.start(1000);

  // ---- 표: 글자 길이에 맞춰 열 너비, 마지막 열은 남은 공간 채우기 ----
  for (QTableWidget * t : {ui->canTable, ui->dxlTable}) {
    t->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    t->horizontalHeader()->setStretchLastSection(true);
  }

  // ---- 키보드 조종 ----
  qApp->installEventFilter(this);
  connect(ui->teleopEnableCheck, &QCheckBox::toggled, this, &MainWindow::onTeleopToggled);
  connect(&teleop_timer_, &QTimer::timeout, this, &MainWindow::publishTeleop);
  teleop_timer_.start(kTeleopPeriodMs);

  // 다른 창을 클릭하는 등 이 창이 포커스를 잃으면 키를 뗀 것으로 처리 (계속 달리는 것 방지)
  connect(qApp, &QGuiApplication::applicationStateChanged, this,
    [this](Qt::ApplicationState state) {
      if (state != Qt::ApplicationActive && !pressed_keys_.isEmpty()) {
        releaseAllKeys("focus lost -> STOP");
      }
    });

  // ---- 로봇 연결: 지도 화면, Nav2 / 미션 상태와 취소 ----
  link_ = std::make_unique<RobotLink>(node_);
  connect(link_.get(), &RobotLink::log, this, &MainWindow::logEvent);
  nav_display_ = std::make_unique<NavDisplay>(node_, ui->mapView);

  camera_aspect_ = node_->declare_parameter<double>("camera_aspect", 4.0 / 3.0);
  ui->lineViewBox->installEventFilter(this);

  // ---- 큰 칸(MAIN): 미션에 맞춰 지도 또는 영상. 아래 두 칸은 항상 헤드 / 손목 원본 ----
  const auto head_topic = node_->declare_parameter<std::string>(
    "head_image_topic", "/head/camera/color/image_raw/compressed");
  const auto arm_topic = node_->declare_parameter<std::string>(
    "arm_image_topic", "/camera/camera/color/image_raw/compressed");
  const auto lane_topic = node_->declare_parameter<std::string>(
    "lane_debug_topic", "/lane/debug/image/compressed");   // 차선 색 검출 영상 (lucoCV lane_grid_node)
  // 상자 위치추정(box_pose_node active) 때 헤드 칸에 보일 검출 디버그 영상 (lucoCV box_pose)
  box_debug_topic_ = node_->declare_parameter<std::string>(
    "box_debug_topic", "/box_pose_node/debug/compressed");
  // 탐지 미션(원형 표적 / 회전 원판 / QR / 하즈맷) 화면 (lucoCV victim_box_node, all_live 화면)
  const auto vision_topic = node_->declare_parameter<std::string>(
    "vision_debug_topic", "/victim_box/debug/image/compressed");
  head_topic_ = head_topic;
  lane_topic_ = lane_topic;
  // BOX: RViz 에서 상자 + 컬러 점군. RViz 가 없으면 큰 칸에 상자 디버그 영상 (applyMainView)
  main_sources_ = {{"LANE", lane_topic}, {"ARM", arm_topic}, {"HEAD", head_topic},
    {"BOX", box_debug_topic_}, {"VISION", vision_topic}};
  cameras_.push_back(std::make_unique<CameraFeed>(
    node_, "", "MAIN", ui->mainViewBox, ui->mainView));   // 토픽은 applyMainView 가 정함
  cameras_.push_back(std::make_unique<CameraFeed>(
    node_, head_topic, "CAM_HEAD", ui->lineViewBox, ui->lineView));
  cameras_.push_back(std::make_unique<CameraFeed>(
    node_, arm_topic, "CAM_ARM", ui->armViewBox, ui->armView));
  // victim box 찾기 (luco3dnav mission VICTIM): 검출할 때마다 결과(마스크 + 점수 + 정면)를 손목 / 헤드 칸에 4 초 띄움.
  // 검출할 때만 나오는 토픽이라 늘 구독해 둬도 평소엔 대역폭 안 씀
  const auto victim_debug = node_->declare_parameter<std::string>(
    "victim_detector_ns", "/victim_detector");
  if (!victim_debug.empty()) {
    cameras_[1]->addOverlayTopic(victim_debug + "/head/debug/compressed", "· VICTIM DETECT");
    cameras_[2]->addOverlayTopic(victim_debug + "/wrist/debug/compressed", "· VICTIM DETECT");
  }
  // victim box 위에서 내려다보기 (lucoCV box_pose ~/estimate_top): 부를 때마다 손목 칸에 결과를 8 초.
  // 상자 / 칸막이 + 가운데(+) + 그리퍼 접근축이 닿는 곳(○) → 화살표 + 옮길 양 (그리퍼 기준 cm)
  const auto box_top_debug = node_->declare_parameter<std::string>(
    "box_top_debug_topic", "/box_pose_node/top/debug/compressed");
  cameras_[2]->addOverlayTopic(box_top_debug, "· BOX TOP", 8000);

  // 큰 칸 위 줄: GOTO 버튼 + 상태 글 ... VIEW 목록 (+ 지도일 때 2D / RVIZ)
  auto * main_row = new QHBoxLayout();
  main_row->setContentsMargins(0, 0, 0, 0);
  goto_button_ = new QPushButton("GOTO", ui->mainViewBox);
  goto_button_->setObjectName("gotoButton");
  goto_button_->setCheckable(true);
  goto_button_->setStyleSheet(
    "QPushButton#gotoButton:checked { background: #1f6fd0; color: white; border-color: #1f6fd0; }");
  goto_button_->setFocusPolicy(Qt::NoFocus);   // WASD 키를 버튼이 먹지 않게
  goto_button_->setToolTip(
    "지도에서 찍은 곳으로 이동 (미션과 별개).\n켜면 로봇이 위치추정 + Nav2 를 켜고, 준비되면 지도를 눌러 끌기"
    "(누른 곳 = 위치, 끈 쪽 = 도착 때 정면).\n도착하면 다 끄고 버튼도 꺼짐. 끄거나 STOP: 취소");
  gostart_button_ = new QPushButton("GOSTART", ui->mainViewBox);
  gostart_button_->setObjectName("gostartButton");
  gostart_button_->setCheckable(true);
  gostart_button_->setStyleSheet(
    "QPushButton#gostartButton:checked { background: #1f6fd0; color: white; border-color: #1f6fd0; }");
  gostart_button_->setFocusPolicy(Qt::NoFocus);
  gostart_button_->setToolTip(
    "시작점으로 이동 (GOTO 와 같은 방식).\n켜면 로봇이 위치추정 + Nav2 를 켜고, 준비되면 로봇 mission 노드의\n"
    "mission_goals.yaml 에 적힌 start 로 자동 이동. 도착하면 꺼짐. 끄거나 STOP: 취소");
  vision_button_ = new QPushButton("VISION 시작", ui->mainViewBox);
  vision_button_->setObjectName("visionButton");
  vision_button_->setStyleSheet(
    "QPushButton#visionButton:enabled { background: #1f9d55; color: white; border-color: #1f9d55; }");
  vision_button_->setFocusPolicy(Qt::NoFocus);
  vision_button_->setEnabled(false);
  vision_button_->setToolTip(
    "4단계(VICTIM_BOX): DualSense 로 손목 카메라를 표적에 맞춘 뒤 누르면 탐지 시작 (lucoCV victim_box_node).\n"
    "Task Planner 가 VICTIM_BOX 일 때만 눌림. 판정 실패면 다시 위치 잡고 다시 누르기, 건너뛰기는 OPTIONS 2초");
  goto_label_ = new QLabel(ui->mainViewBox);
  main_row->addWidget(goto_button_);
  main_row->addWidget(gostart_button_);
  main_row->addWidget(vision_button_);
  // 3D 주행 컨트롤러 / 전역 플래너 (luco3dnav params/controllers/, params/planners/ 파일 이름).
  // 로봇 mission 노드가 다음에 Nav2 를 띄울 때 적용 (3D 미션, GOTO, GOSTART 모두). 주행 중이면 다음 출발부터
  ctrl_combo_ = new QComboBox(ui->mainViewBox);
  ctrl_combo_->setObjectName("ctrlCombo");
  ctrl_combo_->addItem("MPPI", "mppi");   // 로봇 기본 (luco3dnav 2026-12-18)
  ctrl_combo_->addItem("RPP", "rpp");
  ctrl_combo_->setToolTip(
    "3D 주행 로컬 컨트롤러 (/mission/controller)\n"
    "MPPI: 샘플링 최적화, 10 Hz, 상한 1.0 m/s. 장애물 피해 부드럽게, CPU 많이 씀 (기본)\n"
    "RPP: Regulated Pure Pursuit, 20 Hz, 순항 0.9 m/s. 가볍고 경로를 그대로 따라감\n"
    "다음에 Nav2 를 띄울 때 적용 (주행 중이면 다음 출발부터). 목표 0.8 m 안은 둘 다 Graceful 로 접근");
  plan_combo_ = new QComboBox(ui->mainViewBox);
  plan_combo_->setObjectName("planCombo");
  plan_combo_->addItem("LATTICE", "lattice");   // 로봇 기본 (luco3dnav 2026-12-18)
  plan_combo_->addItem("SMAC2D", "smac2d");
  plan_combo_->setToolTip(
    "3D 주행 전역 플래너 (/mission/planner)\n"
    "LATTICE: 로봇 방향까지 탐색, 곡선이 매끄러움. 좁은 곳에서 경로 실패할 수 있음 (기본)\n"
    "SMAC2D: 격자 A*, 빠르고 안정적\n"
    "다음에 Nav2 를 띄울 때 적용 (주행 중이면 다음 출발부터)");
  for (auto [label, combo, kind] : {std::tuple{"CTRL", ctrl_combo_, "controller"},
      std::tuple{"PLAN", plan_combo_, "planner"}})
  {
    combo->setFocusPolicy(Qt::NoFocus);   // WASD 키를 목록이 먹지 않게
    main_row->addWidget(new QLabel(label, ui->mainViewBox));
    main_row->addWidget(combo);
    const QString k = kind;
    connect(combo, qOverload<int>(&QComboBox::activated), this, [this, combo, k](int) {
        const QString name = combo->currentData().toString();
        if (name != link_->navConfig(k)) {
          link_->setNavConfig(k, name);
        }
      });
  }
  connect(link_.get(), &RobotLink::navConfigChanged, this, &MainWindow::syncNavConfig);
  main_row->addWidget(goto_label_, 1);
  main_row->addWidget(new QLabel("VIEW", ui->mainViewBox));
  view_combo_ = new QComboBox(ui->mainViewBox);
  view_combo_->setObjectName("mainViewCombo");
  view_combo_->setFocusPolicy(Qt::NoFocus);   // WASD 키를 목록이 먹지 않게
  view_combo_->setToolTip(
    "AUTO: 3D 주행·GOTO·대기 = 지도, 차선 주행 = 2D 지도, 상자 파지(S1) = BOX, 상자 위치추정 = BOX,\n"
    "      탐지 미션(victim_box_node active) = VISION, 그 밖의 미션 단계(매니퓰레이터) = ROBOT\n"
    "VISION: 원형 표적 / 회전 원판 / QR / 하즈맷 판정 화면 (결과 글은 아래 로그 칸에도)\n"
    "ROBOT: RViz 로 로봇 모델(팔 자세)을 가까이서\n"
    "BOX: RViz 로 상자(초록 = 검증 통과, 빨강 = NG) + 헤드 카메라 컬러 점군 + 상자 위치\n"
    "VICTIM: victim box 찾기(S4 처음, 3D Nav) - RViz 지도 + 로봇(팔) + 찾은 상자 / 정면 / 접근 목표.\n"
    "        손목 / 헤드 칸에는 검출할 때마다 검출 결과가 잠깐 뜸");
  view_combo_->addItem("AUTO");
  view_combo_->addItem("MAP");
#ifdef LUCO_WITH_RVIZ
  view_combo_->addItem("ROBOT");
  view_combo_->addItem("VICTIM");
#endif
  for (const auto & source : main_sources_) {
    view_combo_->addItem(source.first);
  }
  main_row->addWidget(view_combo_);
  ui->mainViewBoxLayout->insertLayout(0, main_row);
  connect(view_combo_, qOverload<int>(&QComboBox::currentIndexChanged), this,
    [this](int) {applyMainView();});
  const auto main_view = QString::fromStdString(
    node_->declare_parameter<std::string>("main_view", "auto")).toUpper();
  view_combo_->setCurrentIndex(std::max(0, view_combo_->findText(main_view)));

  connect(goto_button_, &QPushButton::toggled, this, &MainWindow::onGotoToggled);
  connect(gostart_button_, &QPushButton::clicked, this, &MainWindow::onGoStartClicked);
  connect(vision_button_, &QPushButton::clicked, this, [this]() {
      vision_hold_ = false;   // 다시 시작: 지난 판정 화면을 놓음
      link_->startVision();
    });
  connect(ui->mapView, &MapView::goalPicked, this, &MainWindow::onGoalPicked);
  goal_pick_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/luco_monitor/goal_pick", rclcpp::QoS(1).reliable(),
    [this](const geometry_msgs::msg::PoseStamped & m) {
      const auto & q = m.pose.orientation;
      onGoalPicked(m.pose.position.x, m.pose.position.y,
        std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)));
    });

  // 지도: 2D(직접 그린 지도) / RVIZ(RViz 화면 그대로). rviz_common 없이 빌드됐으면 2D만
  const auto map_view = QString::fromStdString(
    node_->declare_parameter<std::string>("map_view", "rviz")).toUpper();
#ifdef LUCO_WITH_RVIZ
  map_combo_ = new QComboBox(ui->mainViewBox);
  map_combo_->setObjectName("mapViewCombo");
  map_combo_->setFocusPolicy(Qt::NoFocus);
  map_combo_->addItems({"2D", "RVIZ"});
  map_combo_->setCurrentIndex(map_view == "2D" ? 0 : 1);
  main_row->addWidget(map_combo_);
  connect(map_combo_, qOverload<int>(&QComboBox::currentIndexChanged), this,
    [this](int) {applyMainView();});
#else
  if (map_view == "RVIZ") {
    RCLCPP_WARN(node_->get_logger(), "rviz_common 없이 빌드됨 -> 2D 지도만 표시");
  }
#endif
  // RViz(Ogre) 화면은 창이 실제로 뜬 뒤에 만들어야 그려짐 -> 이벤트 루프가 돌 때
  QTimer::singleShot(0, this, [this]() {applyMainView();});

  // ---- CAN0 탭: 로봇에서 sunwoo_bringup can_monitor 가 보내는 진단 ----
  can_topic_ = QString::fromStdString(
    node_->declare_parameter<std::string>("can_diag_topic", "/can0/diagnostics"));
  if (!can_topic_.isEmpty()) {
    can_sub_ = node_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      can_topic_.toStdString(), 10,
      [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr m) {
        can_msg_ = std::move(m);
        can_age_.start();
      });
  }
  ui->canStatePill->setToolTip(can_topic_.isEmpty() ? QString("can_diag_topic 꺼짐") :
    "구독: " + can_topic_ + "\n로봇에서: ros2 launch sunwoo_bringup can_monitor.launch.py");

  connect(&status_timer_, &QTimer::timeout, this, &MainWindow::updateRobotStatus);
  status_timer_.start(100);

  // ---- 카메라 장착 보정 (CAM CALIB) ----
  for (auto [button, mode] : {std::pair{ui->calibAngleButton, "camera"},
      std::pair{ui->calibAxisButton, "mount"}, std::pair{ui->calibQuickButton, "quick"}})
  {
    button->setFocusPolicy(Qt::NoFocus);   // WASD 키를 버튼이 먹지 않게
    const QString m = mode;
    connect(button, &QPushButton::clicked, this, [this, m]() {onCalibClicked(m);});
  }
  updateCalib();

  // ---- 2D DRIVE (차선 주행 제어기) ----
  for (QComboBox * c : {ui->laneCtrlCombo, ui->laneMppiCombo}) {
    c->setFocusPolicy(Qt::NoFocus);   // WASD 키를 목록이 먹지 않게
    // activated: 사람이 고를 때만 (updateLaneDrive 가 로봇 값으로 맞출 때는 안 불림)
    connect(c, qOverload<int>(&QComboBox::activated), this, [this](int) {onLaneDrivePicked();});
  }
  updateLaneDrive();

  // ---- 버튼 ----
  connect(ui->stopButton, &QPushButton::clicked, this, [this]() {
      ui->teleopEnableCheck->setChecked(false);
      stopAll("STOP button");
    });
  // START: Task Planner 로 미션 처음부터 끝까지 (GRASP_SUPPLY -> LANE_DRIVE -> NAV_3D -> VICTIM_BOX)
  connect(ui->startButton, &QPushButton::clicked, this, [this]() {
      vision_hold_ = false;
      link_->startMission();
    });
  // 단계별 실행: 목록에서 고른 단계만 실행하고 멈춤 (첫 줄 IDLE, 마지막 줄 DONE은 실행할 것이 없음)
  for (int row = 1; row < ui->missionStepList->count() - 1; ++row) {
    link_->addStep(stepName(row));
  }
  connect(ui->missionStepList, &QListWidget::currentRowChanged, this, [this](int row) {
      const bool runnable = row > 0 && row < ui->missionStepList->count() - 1;
      ui->stepButton->setText(runnable ? QString("STEP S%1").arg(row) : QString("STEP"));
    });
  connect(ui->stepButton, &QPushButton::clicked, this, [this]() {
      vision_hold_ = false;
      link_->runStep(stepName(ui->missionStepList->currentRow()));
    });
  // TODO: Task Planner 에 일시정지가 생기면 연결
  connect(ui->pauseButton, &QPushButton::clicked, this, [this]() {
      logEvent("WARN", "PAUSE: Task Planner 에 일시정지 없음 (STOP 또는 RESET 사용)");
    });
  // 진행 글이 길어도 MISSION 칸이 넓어지지 않게 (넘치면 잘림, 마우스를 올리면 전체). 안 하면 큰 칸이 줄어듦
  ui->missionDescLabel->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
  ui->missionStateLabel->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
  // RESET: Task Planner 취소 (실행 중이면 그 모듈도 취소, FAILED -> IDLE)
  connect(ui->resetButton, &QPushButton::clicked, this, [this]() {
      vision_hold_ = false;   // 판정 화면도 놓음
      link_->resetPlanner();
    });

  logEvent("INFO", QString("monitor started  node=%1  domain=%2").arg(node_name, domain_text));
  RCLCPP_INFO(node_->get_logger(), "LUCO monitor started (cmd_vel: %s)", topic.c_str());

  // TODO: 여기에 토픽 구독을 추가해서 화면을 갱신하세요.
  //  예) Task Planner 상태 → updateRobotStatus() 에서 /task_planner/state, detail 로 채움 (완료)
  //      하트비트   → setLamp(ui->hbArm, "ok", "ARM")
  //      CAN        → updateCan() 에서 /can0/diagnostics 로 채움 (로봇: sunwoo_bringup can_monitor)
  //      Dynamixel  → setTableRow(ui->dxlTable, 4, {"J5", "15", "TIMEOUT", "--", "--", "--", "-"}, true)
}

MainWindow::~MainWindow()
{
  qApp->removeEventFilter(this);
  delete ui;
}

// ============================================================
// 키보드 조종
// ============================================================

bool MainWindow::eventFilter(QObject * obj, QEvent * event)
{
  if (obj == ui->lineViewBox && event->type() == QEvent::Resize) {
    fitCameraBoxes();
  } else if (obj == this && event->type() == QEvent::Resize) {
    fit_prev_ = -1;   // 창 크기가 바뀌면 다시 맞춤
  }
  const bool is_key_event =
    event->type() == QEvent::KeyPress || event->type() == QEvent::KeyRelease;
  if (!is_key_event || !isActiveWindow()) {
    return QMainWindow::eventFilter(obj, event);
  }

  auto * key_event = static_cast<QKeyEvent *>(event);
  const int key = key_event->key();
  const bool press = event->type() == QEvent::KeyPress;

  // Space: 즉시 정지 (키보드 조종을 안 켰어도 항상)
  if (key == Qt::Key_Space) {
    if (!key_event->isAutoRepeat()) {
      space_down_ = press;
      if (press) {
        stopAll("SPACE");
      } else {
        updateKeyCaps();
      }
    }
    return true;
  }

  const bool is_drive_key =
    key == Qt::Key_W || key == Qt::Key_A || key == Qt::Key_S || key == Qt::Key_D;
  if (!is_drive_key || !ui->teleopEnableCheck->isChecked()) {
    return QMainWindow::eventFilter(obj, event);
  }

  // 키를 꾹 누르고 있을 때 운영체제가 만드는 반복 입력은 무시
  if (key_event->isAutoRepeat()) {
    return true;
  }

  if (press) {
    pressed_keys_.insert(key);
  } else {
    pressed_keys_.remove(key);
    if (pressed_keys_.isEmpty()) {
      zero_burst_ = kZeroBurstCount;
    }
  }
  updateKeyCaps();
  return true;   // 다른 위젯(버튼, 입력칸)으로 키가 넘어가지 않게 함
}

void MainWindow::onTeleopToggled(bool enabled)
{
  if (enabled) {
    setLamp(ui->teleopStatePill, "ok", "ON");
    logEvent("INFO", QString("teleop ENABLED  v_max=%1  w_max=%2")
      .arg(ui->linearSpeedSpin->value(), 0, 'f', 2)
      .arg(ui->angularSpeedSpin->value(), 0, 'f', 2));
    if (cmd_pub_->get_subscription_count() == 0) {
      logEvent("WARN", QString("%1 을 받는 노드가 없음 (로봇 bringup / 도메인 확인)").arg(cmd_pub_->get_topic_name()));
    }
    setFocus();   // 입력칸에 커서가 있으면 키가 헷갈리지 않게 창으로 포커스 이동
  } else {
    setLamp(ui->teleopStatePill, "off", "OFF");
    releaseAllKeys("teleop DISABLED");
  }
}

void MainWindow::releaseAllKeys(const QString & reason)
{
  if (!pressed_keys_.isEmpty()) {   // 안 움직이고 있었으면 0도 안 보냄 (Nav2 주행을 방해하지 않게)
    zero_burst_ = kZeroBurstCount;
  }
  pressed_keys_.clear();
  updateKeyCaps();
  logEvent("INFO", reason);
}

void MainWindow::stopAll(const QString & reason)
{
  releaseAllKeys(reason + " -> STOP (키보드, Nav2, 미션)");
  zero_burst_ = kZeroBurstCount;
  link_->stopAll();
  publishTeleop();   // 타이머를 기다리지 않고 바로 0
}

void MainWindow::publishTeleop()
{
  if (!ui->teleopEnableCheck->isChecked()) {
    pressed_keys_.clear();
  }

  // Nav2 주행 중에 키를 누르면: 같은 토픽에 명령이 섞이지 않게 Nav2와 미션을 먼저 취소하고,
  // 취소가 확인될 때까지는 0만 보냄. 확인되면(키를 계속 누르고 있으면) 키보드 명령을 보냄
  const bool nav_busy = link_->navActive() || link_->missionActive() || link_->plannerActive();
  if (!pressed_keys_.isEmpty() && nav_busy && !link_->stopping()) {
    logEvent("WARN", "키보드 조종 -> Nav2 / 미션 취소");
    link_->stopAll();
  }

  double v = 0.0;   // 직진 속도 (m/s), + 앞
  double w = 0.0;   // 회전 속도 (rad/s), + 왼쪽(반시계)

  if (link_->stopping()) {
    // 정지 처리 중: 0만 보냄
  } else if (pressed_keys_.isEmpty()) {
    // 키를 안 누르고 있으면 아무것도 보내지 않음
    // (Nav나 Task Planner 등 다른 주행 소스와 명령이 섞이지 않게)
    // 단, 키를 막 뗐을 때는 정지 명령을 몇 번 보내서 확실히 멈춤
    if (zero_burst_ <= 0) {
      ui->teleopCmdLabel->setText("cmd: --");
      return;
    }
    --zero_burst_;
  } else {
    const double lin = ui->linearSpeedSpin->value();
    const double ang = ui->angularSpeedSpin->value();
    if (pressed_keys_.contains(Qt::Key_W)) {v += lin;}
    if (pressed_keys_.contains(Qt::Key_S)) {v -= lin;}
    if (pressed_keys_.contains(Qt::Key_A)) {w += ang;}
    if (pressed_keys_.contains(Qt::Key_D)) {w -= ang;}
  }

  geometry_msgs::msg::TwistStamped msg;
  if (stamp_with_now_) {
    msg.header.stamp = node_->now();
  }   // 아니면 stamp = 0 → 컨트롤러가 받은 시각으로 채움
  msg.twist.linear.x = v;
  msg.twist.angular.z = w;
  cmd_pub_->publish(msg);

  ui->teleopCmdLabel->setText(
    QString("cmd: v=%1 m/s  w=%2 rad/s").arg(signedFixed(v), signedFixed(w)));
}

void MainWindow::updateKeyCaps()
{
  const std::pair<QLabel *, bool> caps[] = {
    {ui->keyW, pressed_keys_.contains(Qt::Key_W)},
    {ui->keyA, pressed_keys_.contains(Qt::Key_A)},
    {ui->keyS, pressed_keys_.contains(Qt::Key_S)},
    {ui->keyD, pressed_keys_.contains(Qt::Key_D)},
    {ui->keySpace, space_down_}};
  for (const auto & [label, active] : caps) {
    label->setProperty("active", active);
    repolish(label);
  }
}

// ============================================================
// 로봇 상태
// ============================================================

void MainWindow::updateRobotStatus()
{
  const bool nav = link_->navActive();
  const bool lane = link_->laneActive();
  nav_display_->setCloudPaused(rviz_shown_);   // RViz 화면이면 점은 RViz 가 받음
  nav_display_->setCloudWanted(link_->nav3dActive() && !lane);
#ifdef LUCO_WITH_RVIZ
  if (rviz_view_ != nullptr) {
    const bool cloud = rviz_shown_ && nav_display_->cloudActive();
    if (cloud != rviz_cloud_on_) {
      rviz_cloud_on_ = cloud;
      rviz_view_->setDisplayEnabled("LidarCloud", cloud);
    }
  }
#endif
  nav_display_->update(nav, lane);
  updateLaneMode();
  // 탐지 성공(4개 다 확정)이 새로 오면 판정 화면을 붙잡음 (RESET / START / STEP / VISION 시작에서 풂)
  const QString vision_status = link_->visionStatus();
  if (vision_status.startsWith("succeeded")) {
    if (vision_status != vision_held_status_) {
      vision_held_status_ = vision_status;
      vision_hold_ = true;
    }
  } else if (!vision_status.isEmpty()) {
    vision_held_status_.clear();   // 새 작업이 시작됨: 다음 성공을 다시 붙잡을 수 있게
  }
  applyMainView();
  for (auto & camera : cameras_) {
    camera->update();
  }

  const bool keys = !pressed_keys_.isEmpty();
  const bool joy = link_->joystickActive();   // drive_guard에서 조이스틱이 가장 우선
  ui->driveSourceValue->setText(
    joy ? "JOYSTICK" : link_->stopping() ? "STOP" : keys ? "KEYBOARD" : nav ? "NAV2" :
    lane ? "LANE" : "NONE");
  const QString planner = link_->plannerState();
  vision_button_->setEnabled(planner == "VICTIM_BOX");
  if (planner == "ESTOP") {
    setLamp(ui->runStatePill, "error", "E-STOP");
  } else if (link_->stopping()) {
    setLamp(ui->runStatePill, "warn", "STOPPING");
  } else if (nav || link_->missionActive() || lane || link_->plannerActive()) {
    setLamp(ui->runStatePill, "ok", "AUTO");
  } else if (ui->teleopEnableCheck->isChecked()) {
    setLamp(ui->runStatePill, "ok", "TELEOP");
  } else {
    setLamp(ui->runStatePill, "off", "IDLE");
  }

  setLamp(ui->hbBase, link_->baseAlive() ? "ok" : "off", "BASE");
  setLamp(ui->hbPlanner, planner.isEmpty() ? "off" : planner == "FAILED" ? "warn" :
    planner == "ESTOP" ? "error" : "ok", "PLANNER");
  const int estop = link_->estop();
  setLamp(ui->estopPill, estop < 0 ? "off" : estop > 0 ? "error" : "ok",
    estop < 0 ? "N/A" : estop > 0 ? "PRESSED" : "OK");
  setLamp(ui->hbNav, nav_display_->localized() ? "ok" : "off", "NAV3D");
  const QString guard = link_->guardState();
  const bool guard_fault = guard == "STOP" || guard == "LOCKOUT";
  setLamp(ui->hbDrive, guard.isEmpty() ? "off" : guard_fault ? "error" : "ok",
    guard_fault ? "DRIVE " + guard : QString("DRIVE"));

  updateGoto();
  syncNavConfig();
  updateCalib();
  updateLaneDrive();
  updateHeadView();
  // 미션 패널: GOTO 중이면 GOTO 상태, 아니면 Task Planner 상태 + 진행 상황
  //   (LANE_DRIVE 중이면 차선 상태, NAV_3D 중이면 3D 미션 상태도 같이)
  const QString mission = link_->missionStatus();
  QString desc;
  if (!link_->gotoState().isEmpty()) {
    desc = "GOTO: " + link_->gotoState();
  } else if (planner.isEmpty()) {
    desc = "Task Planner 없음";
    if (lane) {
      desc += "  |  차선 주행: " + link_->laneStatus();
    } else if (!mission.isEmpty()) {
      desc += "  |  3D 미션: " + mission;
    } else if (nav) {
      desc += "  |  Nav2 주행 중";
    }
  } else {
    desc = link_->plannerDetail().isEmpty() ? QString("대기 중") : link_->plannerDetail();
    if (planner == "LANE_DRIVE" && !link_->laneStatus().isEmpty()) {
      desc += "  |  차선 주행: " + link_->laneStatus();
    } else if (planner == "NAV_3D" && !mission.isEmpty()) {
      desc += "  |  3D 미션: " + mission;
    }
  }
  ui->missionDescLabel->setText(desc);
  ui->missionDescLabel->setToolTip(desc);
  ui->missionTimeLabel->setText(planner.isEmpty() ? QString("--") :
    QString("%1 s").arg(link_->plannerStateMs() / 1000.0, 0, 'f', 1));
  ui->missionRetryLabel->setText("--");   // Task Planner 가 재시도 횟수를 내지 않음
  showMissionStep(planner);   // 단계 목록 = Task Planner 단계 (GOTO 는 별개)
  updateCan();
}

void MainWindow::updateCan()
{
  using diagnostic_msgs::msg::DiagnosticStatus;
  QTableWidget * table = ui->canTable;
  const auto row_of = [table](const QString & name) {
      for (int r = 0; r < table->rowCount(); ++r) {
        const auto * item = table->item(r, 0);
        if (item != nullptr && item->text() == name) {
          return r;
        }
      }
      return -1;
    };

  // 메시지가 끊김: 표를 비우고 NO DATA
  if (!can_age_.isValid() || can_age_.elapsed() > kCanStaleMs) {
    if (!can_stale_) {
      can_stale_ = true;
      can_levels_.clear();
      for (int r = 0; r < table->rowCount(); ++r) {
        const auto * item = table->item(r, 0);
        const auto * id = table->item(r, 1);
        setTableRow(table, r, {item ? item->text() : "--", id ? id->text() : "-", "--", "--", "--"});
        for (int col = 0; col < table->columnCount(); ++col) {
          if (auto * it = table->item(r, col)) {it->setToolTip(QString());}
        }
      }
      ui->canBusStats->setText("state --   tx_err --   rx_err --   bus_off --");
      if (can_age_.isValid()) {
        logEvent("WARN", "CAN: " + can_topic_ + " 수신 끊김 (로봇 can_monitor 확인)");
      }
    }
    setLamp(ui->canStatePill, "off", "NO DATA");
    return;
  }
  if (!can_msg_) {
    return;   // 새 메시지 없음 (이미 그림)
  }
  const auto msg = std::move(can_msg_);   // can_msg_는 비워짐 -> 다음 메시지 올 때까지 다시 안 그림
  can_stale_ = false;

  int worst = DiagnosticStatus::OK;
  QString worst_text;
  for (const auto & st : msg->status) {
    const QString full = QString::fromStdString(st.name);
    const QString name = full.section(": ", -1);   // "can0: VESC_L" -> "VESC_L"
    QMap<QString, QString> kv;
    QStringList tip;
    for (const auto & v : st.values) {
      kv[QString::fromStdString(v.key)] = QString::fromStdString(v.value);
      tip << QString::fromStdString(v.key + " = " + v.value);
    }
    const QString message = QString::fromStdString(st.message);
    const int level = st.level;

    const int row = row_of(name);
    if (row >= 0) {
      QStringList cells;
      if (name == "BUS") {
        // RX [Hz] 칸 = 버스 전체 수신 프레임/s
        cells = QStringList{name, "-", kv.value("rx_fps", "--"), "--", kv.value("state", message)};
      } else {
        const int id = kv.value("id", QString::fromStdString(st.hardware_id)).toInt();
        cells = QStringList{name, QString("%1/0x%2").arg(id).arg(QString::number(id, 16).toUpper().rightJustified(2, '0')),
          kv.value("rx_hz", "--"), kv.value("last_ms", "--"), message};
      }
      setTableRow(table, row, cells, level >= DiagnosticStatus::ERROR);
      for (int col = 0; col < table->columnCount(); ++col) {
        if (auto * it = table->item(row, col)) {it->setToolTip(tip.join("\n"));}
      }
    }

    if (name == "BUS") {
      ui->canBusStats->setText(
        QString("state %1   tx_err %2   rx_err %3   bus_off %4   drop %5")
        .arg(kv.value("state", "--"), kv.value("tx_errors", "--"), kv.value("rx_errors", "--"),
        kv.value("bus_off", "--"), kv.value("rx_dropped", "--")));
    }

    if (level > worst && level != DiagnosticStatus::STALE) {
      worst = level;
      worst_text = name == "BUS" ? message : name + " " + message;
    }
    const int prev = can_levels_.value(full, -1);
    if (prev != level) {
      if (level >= DiagnosticStatus::ERROR) {
        logEvent("ERROR", "CAN " + name + ": " + message);
      } else if (level == DiagnosticStatus::WARN) {
        logEvent("WARN", "CAN " + name + ": " + message);
      } else if (prev >= DiagnosticStatus::WARN) {
        logEvent("INFO", "CAN " + name + ": 복구 (" + message + ")");
      }
      can_levels_[full] = level;
    }
  }

  if (worst >= DiagnosticStatus::ERROR) {
    setLamp(ui->canStatePill, "error", worst_text);
  } else if (worst == DiagnosticStatus::WARN) {
    setLamp(ui->canStatePill, "warn", worst_text);
  } else {
    setLamp(ui->canStatePill, "ok", "LINK UP");
  }
}

QString MainWindow::stepName(int row) const
{
  const auto * item = ui->missionStepList->item(row);
  return item == nullptr ? QString() : item->text().simplified().section(' ', 1, 1);
}

void MainWindow::showMissionStep(const QString & state)
{
  // state = Task Planner 상태 (IDLE / 단계 이름 / DONE / FAILED / ESTOP), 플래너가 없으면 빈 문자열
  if (state == "FAILED" || state == "ESTOP") {
    // 멈춘 단계를 굵게 그대로 두고 상태만 표시
    ui->missionStateLabel->setText(
      QString("%1  (S%2 %3)").arg(state).arg(mission_row_).arg(stepName(mission_row_)));
    return;
  }
  const QString name = state.isEmpty() ? QString("IDLE") : state;
  for (int row = 0; row < ui->missionStepList->count(); ++row) {
    if (stepName(row) != name) {
      continue;
    }
    if (row != mission_row_) {
      for (int r : {mission_row_, row}) {
        QFont f = ui->missionStepList->item(r)->font();
        f.setBold(r == row);
        ui->missionStepList->item(r)->setFont(f);
      }
      mission_row_ = row;
      ui->missionProgress->setValue(row);
    }
    ui->missionStateLabel->setText(QString("S%1  %2").arg(row).arg(name));
    return;
  }
}

QString MainWindow::autoMainView() const
{
  // Task Planner 단계가 먼저 (모듈 상태가 오기 전에도 바로 바뀌게): 차선 / 3D = 지도.
  // 차선 주행 중엔 지도가 2D 로 바뀌고(차선 지도 겹침, updateLaneMode) 차선 검출 영상은 헤드 칸에.
  // 상자 파지(GRASP_SUPPLY): 단계 내내 BOX (RViz 로봇 모델 + 상자 + 컬러 점군. 위치추정 중엔
  // 헤드 칸이 BOX DEBUG). 손목 카메라는 아래 CAM_ARM 칸에 늘 보임.
  // 그 밖의 팔 단계: 상자 위치추정 중이면 BOX, 아니면 ROBOT
  const QString stage = link_->plannerState();
  if (laneMode() || stage == "NAV_3D") {
    return "MAP";
  }
  // victim box 찾기 (S4 처음 luco3dnav /mission/step/victim, 또는 victim_test): 지도 위 로봇 + 상자 마커.
  // 위치추정 / Nav2 준비 / 정렬 중 상태(localizing, navigating ..)도 S4 안이면 여기
  if (victimSearchActive()) {
    return rviz_failed_ || view_combo_->findText("VICTIM") < 0 ? "MAP" : "VICTIM";
  }
  if (goto_button_->isChecked() || link_->nav3dActive() || link_->gotoActive()) {
    return "MAP";
  }
  if (stage == "GRASP_SUPPLY") {
    return "BOX";
  }
  if (link_->visionActive()) {
    return "VISION";   // 탐지 미션: victim_box_node 판정 화면
  }
  if (vision_hold_) {
    // 4개 다 확정: 노드가 비활성이 돼도 판정 화면을 계속 보여 줌 (RESET / START / STEP / VISION 시작까지)
    return "VISION";
  }
  if (link_->boxActive()) {
    return "BOX";   // 상자 위치추정: RViz 상자 + 컬러 점군 (RViz 가 없으면 상자 디버그 영상)
  }
  if (link_->missionActive() || stage == "GRASP_SUPPLY" || stage == "VICTIM_BOX") {
    // 3D 주행이 아닌 미션 단계 (팔 준비, 파지 등): RViz 로봇 모델. RViz 가 없으면 손목 카메라
    return rviz_failed_ || view_combo_->findText("ROBOT") < 0 ? "ARM" : "ROBOT";
  }
  return "MAP";
}

void MainWindow::applyMainView()
{
  if (view_combo_ == nullptr || cameras_.empty()) {
    return;
  }
#ifdef LUCO_WITH_RVIZ
  if (map_combo_ == nullptr) {
    return;   // 생성자에서 목록을 만드는 중 (처음 화면은 생성자 끝의 singleShot 에서)
  }
#endif
  const bool is_auto = view_combo_->currentText() == "AUTO";
  const QString view = is_auto ? autoMainView() : view_combo_->currentText();
  QString view_name = view;
  bool want_rviz = false;
  bool rviz_ok = false;      // RViz 화면을 쓸 수 있음
#ifdef LUCO_WITH_RVIZ
  rviz_ok = !rviz_failed_;
  // ROBOT 은 늘 RViz (2D 지도로는 팔을 못 보여 줌). RViz 를 못 만들었으면 손목 카메라
  if (view == "ROBOT" && rviz_failed_) {
    view_name = "ARM";
  }
  if (view == "VICTIM" && rviz_failed_) {
    view_name = "MAP";
  }
  // BOX 도 늘 RViz (상자 + 점군)
  want_rviz = (view_name == "ROBOT" || view_name == "BOX" || view_name == "VICTIM" ||
    map_combo_->currentIndex() == 1) &&
    !rviz_failed_;
  map_combo_->setVisible(view_name == "MAP");
#endif
  if (view_name == main_shown_ && is_auto == main_auto_ && want_rviz == want_rviz_) {
    return;
  }
  const QString before = main_shown_;
  main_shown_ = view_name;
  main_auto_ = is_auto;
  want_rviz_ = want_rviz;
  const QString suffix = is_auto ? "  (AUTO)" : "";

  // RViz / 2D 지도 칸. BOX 는 RViz 가 없으면 영상 (상자 디버그)
  const bool map = view_name == "MAP" || view_name == "ROBOT" || view_name == "VICTIM" ||
    (view_name == "BOX" && rviz_ok);
  if (map) {
    cameras_[0]->setName("MAIN · " + view_name + suffix);
    cameras_[0]->setTopic("");   // 지도일 때는 영상 구독을 없앰 (와이파이 절약)
  } else {
    for (const auto & source : main_sources_) {
      if (source.first == view_name) {
        cameras_[0]->setName("MAIN · " + view_name + suffix);
        cameras_[0]->setTopic(source.second);
      }
    }
  }
  // VISION 은 영상이 끊겨도(판정 끝나고 노드 비활성) 마지막 화면 유지
  cameras_[0]->setHoldLast(!map && view_name == "VISION");
  ui->mainView->setVisible(!map);
#ifdef LUCO_WITH_RVIZ
  if (map && want_rviz && rviz_view_ == nullptr) {
    createRviz();
  }
  rviz_shown_ = want_rviz && rviz_view_ != nullptr;
  if (rviz_view_ != nullptr) {
    rviz_view_->setVisible(map && rviz_shown_);
    // MAP <-> ROBOT <-> BOX 사이에서만 시점을 바꿈 (같은 보기에서 사용자가 돌려 놓은 시점은 그대로)
    const bool box = map && rviz_shown_ && view_name == "BOX";
    if (map && (view_name != before || rviz_view_just_made_)) {
      // BOX 는 로봇 기준 (상자 단계에선 위치추정(map)이 꺼져 있을 수 있음)
      rviz_view_->setFixedFrame(QString::fromStdString(
        node_->get_parameter(box ? "base_frame" : "map_frame").as_string()));
      rviz_view_->setViewPreset(
        view_name == "ROBOT" ? "Robot" : view_name == "BOX" ? "Box" :
        view_name == "VICTIM" ? "Victim" : "Map");
    }
    rviz_view_just_made_ = false;
    if (box != rviz_box_on_) {   // 상자 점군 / 마커는 BOX 화면일 때만 받음 (와이파이 절약)
      rviz_box_on_ = box;
      rviz_view_->setDisplayEnabled("BoxCloud", box);
      rviz_view_->setDisplayEnabled("BoxMarkers", box);
    }
    const bool victim = map && rviz_shown_ && view_name == "VICTIM";
    if (victim != rviz_victim_on_) {   // 상자 찾기 마커도 그 화면일 때만
      rviz_victim_on_ = victim;
      rviz_view_->setDisplayEnabled("VictimDetections", victim);
      rviz_view_->setDisplayEnabled("VictimTarget", victim);
    }
  }
#endif
  ui->mapView->setVisible(map && !rviz_shown_);
}

// ============================================================
// GOTO: 지도에서 찍은 곳으로 (미션 목록과 별개)
// ============================================================

void MainWindow::onGotoToggled(bool on)
{
  if (on) {
    // Task Planner 가 다른 단계(차선, 팔)를 돌리는 중이어도 안 됨: GOTO 가 Nav2 로 따로 움직임
    if ((link_->missionActive() && !link_->gotoActive()) || link_->plannerActive()) {
      logEvent("WARN", "GOTO: 미션 실행 중. 끝나거나 STOP 한 뒤에");
      goto_button_->setChecked(false);
      return;
    }
    if (view_combo_->currentText() != "AUTO" && view_combo_->currentText() != "MAP") {
      view_combo_->setCurrentText("AUTO");   // 목표를 찍으려면 지도가 보여야 함
    }
    goto_seen_ = false;
    goto_since_.start();
    link_->startGoto();
    setPickMode(true);
  } else {
    setPickMode(false);
    goto_since_.invalidate();
    gostart_button_->setChecked(false);
    if (link_->gotoActive()) {
      logEvent("INFO", "GOTO 끔 -> 취소");
      link_->stopAll();
    }
  }
  updateGoto();
}

void MainWindow::onGoStartClicked()
{
  if (!gostart_button_->isChecked()) {   // 다시 누름 = 취소 (GOTO 끄기와 같음)
    goto_button_->setChecked(false);
    return;
  }
  if (goto_button_->isChecked() || (link_->missionActive() && !link_->gotoActive()) ||
    link_->plannerActive())
  {
    logEvent("WARN", "GOSTART: GOTO / 미션 실행 중. 끝나거나 STOP 한 뒤에");
    gostart_button_->setChecked(false);
    return;
  }
  if (view_combo_->currentText() != "AUTO" && view_combo_->currentText() != "MAP") {
    view_combo_->setCurrentText("AUTO");
  }
  // 로봇 쪽은 GOTO 와 같음 -> GOTO 버튼도 켠 상태로 (상태 글, 끝나면 끄기, 지도에서 찍어 바꾸기를 같이 씀)
  {
    QSignalBlocker block(goto_button_);
    goto_button_->setChecked(true);
  }
  goto_seen_ = false;
  goto_since_.start();
  link_->startGostart();   // 시작점이 비었으면 로봇이 거부 -> 10초 뒤 "시작하지 않음" 으로 버튼이 꺼짐
  setPickMode(true);
  updateGoto();
}

void MainWindow::setPickMode(bool on)
{
  ui->mapView->setPickMode(on);
#ifdef LUCO_WITH_RVIZ
  if (rviz_view_ != nullptr) {
    rviz_view_->setGoalTool(on);
  }
#endif
}

void MainWindow::onGoalPicked(double x, double y, double yaw)
{
  if (!goto_button_->isChecked()) {
    return;
  }
#ifdef LUCO_WITH_RVIZ
  if (rviz_view_ != nullptr && rviz_shown_) {
    rviz_view_->setGoalTool(true);   // RViz 는 한 번 찍으면 기본 도구로 돌아감 -> 다시 찍을 수 있게
  }
#endif
  if (link_->stopping()) {
    logEvent("WARN", "GOTO: STOP 처리 중");
    return;
  }
  link_->sendGoto(x, y, yaw);
}

void MainWindow::syncNavConfig()
{
  if (ctrl_combo_ == nullptr) {
    return;
  }
  for (auto [combo, kind] : {std::pair{ctrl_combo_, "controller"}, std::pair{plan_combo_, "planner"}}) {
    const QString v = link_->navConfig(kind);
    combo->setEnabled(!v.isEmpty());   // 미션 노드가 없으면 보낼 곳이 없음
    const int i = combo->findData(v);
    if (i >= 0 && i != combo->currentIndex()) {
      QSignalBlocker block(combo);
      combo->setCurrentIndex(i);
    }
  }
}

void MainWindow::updateGoto()
{
  if (goto_button_ == nullptr) {
    return;
  }
  const bool on = goto_button_->isChecked();
  const bool active = link_->gotoActive();
  const QString state = link_->gotoState();
  if (on && active) {
    goto_seen_ = true;
  }
  // 로봇이 끝냈거나(도착 / 실패 / 취소) 시작하지 못했으면 버튼 끄기
  if (on && ((goto_seen_ && !active) ||
    (!goto_seen_ && goto_since_.isValid() && goto_since_.elapsed() > 10000)))
  {
    if (!goto_seen_) {
      logEvent("WARN", "GOTO: 로봇이 시작하지 않음 (mission 노드 / 로그 확인)");
    }
    QSignalBlocker block(goto_button_);
    goto_button_->setChecked(false);
    setPickMode(false);
    goto_since_.invalidate();
    gostart_button_->setChecked(false);
  }

  QString text;
  if (goto_button_->isChecked()) {
    if (!goto_seen_ || state == "localizing") {
      text = "위치추정 켜는 중...";
    } else if (state == "waiting_nav") {
      text = "Nav2 준비 중...";
    } else if (state == "ready") {
      text = "지도를 눌러 끌기: 위치 + 정면 방향";
    } else if (state.startsWith("navigating")) {
      text = "이동 중 " + state.mid(10).trimmed() + " (다시 찍으면 바꿈)";
    } else {
      text = state;
    }
  } else if (state == "succeeded") {
    text = "GOTO 도착";
  } else if (state.startsWith("failed")) {
    text = "GOTO " + state;
  }
  if (goto_label_->text() != text) {
    goto_label_->setText(text);
  }
}

void MainWindow::createRviz()
{
#ifdef LUCO_WITH_RVIZ
  auto config = QString::fromStdString(
    node_->declare_parameter<std::string>("rviz_config", ""));
  try {
    if (config.isEmpty()) {
      config = QString::fromStdString(
        ament_index_cpp::get_package_share_directory("luco_monitor") + "/rviz/monitor.rviz");
    }
    rviz_view_ = new RvizView(config, ui->mainViewBox);
  } catch (const std::exception & e) {
    rviz_failed_ = true;
    logEvent("ERROR", QString("RViz 화면을 만들지 못함 -> 2D 지도: %1").arg(e.what()));
    QSignalBlocker block(map_combo_);
    map_combo_->setCurrentIndex(0);
    return;
  }
  rviz_view_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Ignored);
  rviz_view_->setMinimumSize(ui->mapView->minimumSize());
  ui->mainViewBoxLayout->addWidget(rviz_view_, 1);
  // 실행 파라미터(NavDisplay 가 선언)가 .rviz 파일보다 우선
  const auto param = [this](const char * name) {
      return QString::fromStdString(node_->get_parameter(name).as_string());
    };
  rviz_view_->setFixedFrame(param("map_frame"));
  rviz_view_->setFollowFrame(param("base_frame"));
  rviz_view_->setDisplayTopic("Map", param("map_topic"));
  rviz_view_->setDisplayTopic("Plan", param("plan_topic"));
  rviz_view_->setDisplayTopic("LidarCloud", param("cloud_topic"));
  rviz_view_->setDisplayTopic("LaneGrid", param("lane_grid_topic"));
  rviz_view_->setDisplayTopic("LanePath", param("lane_path_topic"));
  rviz_view_->setDisplayEnabled("LidarCloud", false);
  rviz_cloud_on_ = false;
  rviz_view_->setDisplayTopic("BoxCloud", QString::fromStdString(
    node_->declare_parameter<std::string>("box_cloud_topic", "/box_pose_node/cloud")));
  rviz_view_->setDisplayTopic("BoxMarkers", QString::fromStdString(
    node_->declare_parameter<std::string>("box_markers_topic", "/box_pose_node/markers")));
  rviz_view_->setDisplayEnabled("BoxCloud", false);
  rviz_view_->setDisplayEnabled("BoxMarkers", false);
  rviz_box_on_ = false;
  rviz_view_->setGoalTool(goto_button_->isChecked());
  rviz_view_just_made_ = true;
  logEvent("INFO", "RViz 화면 시작: " + config);
  // 로봇 모델 메시는 package://luco_description/... -> 이 PC 에 그 패키지가 없으면 좌표축만 보임
  try {
    ament_index_cpp::get_package_share_directory("luco_description");
  } catch (const std::exception &) {
    logEvent("WARN", "luco_description 패키지가 없어 로봇 메시를 못 그림 (좌표축만). "
      "Luco3DNav_ws/install/setup.bash 를 먼저 source");
  }
#endif
}

// ============================================================
// 카메라 장착 보정 (CAM CALIB): 로봇 camera_calib_tf 가 pan_node 를 켜서 돌리며 잼
// ============================================================

void MainWindow::onCalibClicked(const QString & mode)
{
  if (!link_->calibAvailable(mode)) {
    link_->startCalib(mode);   // 없다고 로그를 남김
    return;
  }
  const bool pan = mode != "quick";
  const QString what = mode == "camera" ? "ANGLE (카메라 각도)" :
    mode == "mount" ? "AXIS+ANGLE (pan 축 + 카메라 각도)" : "ANGLE (지금 pan 그대로)";
  const auto answer = QMessageBox::question(this, "카메라 장착 보정",
      QString("%1 보정을 시작할까요?\n\n"
      "- 로봇을 평평한 바닥에 두고 카메라 앞 1 m 를 비워 주세요 (테이프는 괜찮음)\n"
      "%2"
      "- 결과가 저장되면 바로 TF 에 들어갑니다 (차선 / 상자 계산에 적용)")
      .arg(what, pan ? "- 카메라가 좌우로 ±40° 돌아갑니다 (pan_node 를 켰다가 가운데로 두고 끔, 15~40 초)\n" :
      "- pan 을 돌리지 않습니다 (약 10~20 초)\n"),
      QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel);
  if (answer != QMessageBox::Yes) {
    return;
  }
  logEvent("INFO", "보정 시작: " + what);
  calib_since_.start();
  link_->startCalib(mode);
  updateCalib();
}

void MainWindow::updateCalib()
{
  const QString status = link_->calibStatus();
  const bool running = status.startsWith("running");
  // 버튼을 누른 뒤 로봇이 running 을 낼 때까지 (최대 3초) 다시 못 누르게
  if (running || (calib_since_.isValid() && calib_since_.elapsed() > 3000)) {
    calib_since_.invalidate();
  }
  const bool busy = running || calib_since_.isValid();
  for (QPushButton * b : {ui->calibAngleButton, ui->calibAxisButton, ui->calibQuickButton}) {
    if (b->isEnabled() == busy) {
      b->setEnabled(!busy);
    }
  }
  if (status == calib_shown_ && !ui->calibStatusLabel->text().isEmpty()) {
    return;
  }
  calib_shown_ = status;
  QString detail = status.section(':', 1, -1).trimmed();
  QString state = "off";
  QString text;
  if (status.isEmpty()) {
    text = "camera_calib_tf 없음";
  } else if (running) {
    state = "warn";
    text = "재는 중" + (detail.isEmpty() ? QString("...") : ": " + detail);
  } else if (status.startsWith("saved")) {
    state = "ok";
    text = "저장 → TF 적용\n" + detail.replace("_correction_deg", "");
  } else if (status.startsWith("ok")) {
    state = "ok";
    text = "OK: " + detail;
  } else if (status.startsWith("not_saved")) {
    state = "error";
    text = "저장 안 함: " + detail;
  } else if (status.startsWith("failed")) {
    state = "error";
    text = "실패: " + detail;
  } else {
    text = status;
  }
  setLamp(ui->calibStatusLabel, state, text);
  ui->calibStatusLabel->setToolTip(status.isEmpty() ?
    "로봇에서 camera_calib_tf 가 안 보임 (lane_nav.launch.py calib_tf / bringup lane_calib_tf)" :
    "/camera_calib/status: " + status);
}

// ============================================================
// 2D DRIVE: 차선 주행 제어기 (로봇 lane_drive 의 drive_mode 파라미터, 다음 출발부터 적용)
//   CTRL RPP              -> rpp
//   CTRL MPPI + STOP ONLY -> mppi       (지역 지도 = 장애물, 정지는 collision_monitor)
//   CTRL MPPI + LANE MAP  -> mppi_lane  (회피 없음 + MPPI 지역 지도에 흰 선 벽)
//   CTRL MPPI + 12-18     -> mppi_1218  (12-18 처음 MPPI 그대로, 비교용)
// ============================================================

namespace
{
QString laneModeFromUi(int ctrl, int mppi)
{
  return ctrl == 0 ? QString("rpp") : mppi == 1 ? QString("mppi_lane") :
         mppi == 2 ? QString("mppi_1218") : QString("mppi");
}

QString laneModeText(const QString & mode)
{
  return mode == "rpp" ? QString("RPP") : mode == "mppi" ? QString("MPPI · STOP ONLY") :
         mode == "mppi_lane" ? QString("MPPI · LANE MAP") :
         mode == "mppi_1218" ? QString("MPPI · 12-18") : mode;
}
}  // namespace

void MainWindow::onLaneDrivePicked()
{
  const QString mode = laneModeFromUi(ui->laneCtrlCombo->currentIndex(),
      ui->laneMppiCombo->currentIndex());
  ui->laneMppiCombo->setEnabled(ui->laneCtrlCombo->currentIndex() == 1);
  if (mode == link_->laneDriveMode()) {
    return;
  }
  lane_mode_wanted_ = mode;
  lane_mode_since_.start();
  logEvent("INFO", "2D DRIVE: " + laneModeText(mode) + " 요청");
  link_->setLaneDriveMode(mode);
  updateLaneDrive();
}

void MainWindow::updateLaneDrive()
{
  const QString mode = link_->laneDriveMode();
  const bool running = link_->laneActive();
  // 고른 뒤 로봇이 바꿔 주면(또는 2초 안에 안 바꾸면 = 거절) 로봇 값을 따름
  if (lane_mode_since_.isValid() && (mode == lane_mode_wanted_ || lane_mode_since_.elapsed() > 2000)) {
    lane_mode_since_.invalidate();
  }
  const bool pending = lane_mode_since_.isValid();
  const bool can_set = !mode.isEmpty() && !running && link_->laneDriveAvailable();
  if (ui->laneCtrlCombo->isEnabled() != can_set) {
    ui->laneCtrlCombo->setEnabled(can_set);
  }
  // 목록을 로봇 값으로 (펼쳐 놓은 중이거나 요청 중에는 그대로)
  if (!pending && !mode.isEmpty() && !ui->laneCtrlCombo->view()->isVisible() &&
    !ui->laneMppiCombo->view()->isVisible())
  {
    const int ctrl = mode == "rpp" ? 0 : 1;
    const int mppi = mode == "mppi_lane" ? 1 : mode == "mppi_1218" ? 2 : 0;
    for (auto [combo, index] : {std::pair{ui->laneCtrlCombo, ctrl}, std::pair{ui->laneMppiCombo, mppi}}) {
      if (combo->currentIndex() != index) {
        const QSignalBlocker block(combo);
        combo->setCurrentIndex(index);
      }
    }
  }
  const bool mppi_on = can_set && ui->laneCtrlCombo->currentIndex() == 1;
  if (ui->laneMppiCombo->isEnabled() != mppi_on) {
    ui->laneMppiCombo->setEnabled(mppi_on);
  }

  QString state = "off";
  QString text;
  if (mode.isEmpty()) {
    text = "lane_drive 없음";
  } else if (pending) {
    state = "warn";
    text = "바꾸는 중: " + laneModeText(lane_mode_wanted_);
  } else if (running) {
    state = "warn";
    text = laneModeText(mode) + "\n주행 중 (끝나면 바꿈)";
  } else {
    state = "ok";
    text = laneModeText(mode);
  }
  if (text == lane_mode_shown_ && !ui->laneModeLabel->text().isEmpty()) {
    return;
  }
  lane_mode_shown_ = text;
  setLamp(ui->laneModeLabel, state, text);
  ui->laneModeLabel->setToolTip(mode.isEmpty() ?
    "로봇에서 /lane_drive/drive_mode 가 안 보임 (lane_nav drive.launch.py / bringup with_lane)" :
    "/lane_drive/drive_mode: " + mode + "\n다음 출발부터 적용. 주행 중에는 못 바꿈");
}

// ============================================================
// 상자 위치추정: box_pose_node 가 active 면 헤드 칸 = 검출 디버그 영상, AUTO 큰 칸 = BOX (RViz)
// ============================================================

bool MainWindow::victimSearchActive() const
{
  // mission.py VICTIM 상태는 'victim ...' (origin / arm up / scanning / found / approaching / advancing / aligned).
  // S4 안에서 /mission/step/victim 이 도는 동안은 위치추정 / 정렬 상태('localizing', 'navigating .. 정렬')도 포함
  if (link_->missionStatus().startsWith("victim ")) {
    return true;
  }
  return link_->plannerState() == "VICTIM_BOX" && link_->missionActive() && !link_->gotoActive();
}

bool MainWindow::laneMode() const
{
  return link_->plannerState() == "LANE_DRIVE" || link_->laneActive();
}

void MainWindow::updateHeadView()
{
  // 차선 주행 중: 차선 검출 영상 (초록 = 흰 선, 빨강 = 노란 선). 큰 칸은 2D 지도
  if (lane_mode_ && !lane_topic_.empty()) {
    cameras_[1]->setName("CAM_HEAD · LANE");
    cameras_[1]->setTopic(lane_topic_);
    return;
  }
  const bool box = link_->boxActive() && !box_debug_topic_.empty();
  cameras_[1]->setName(box ? "CAM_HEAD · BOX DEBUG" : "CAM_HEAD");
  cameras_[1]->setTopic(box ? box_debug_topic_ : head_topic_);
}

void MainWindow::updateLaneMode()
{
  const bool lane = laneMode();
  if (lane == lane_mode_) {
    return;
  }
  lane_mode_ = lane;
  logEvent("INFO", lane ? "차선 주행: 큰 칸 = 2D 지도, CAM_HEAD = 차선 검출 영상" :
    "차선 주행 끝: 화면 원복");
#ifdef LUCO_WITH_RVIZ
  if (map_combo_ == nullptr) {
    return;
  }
  if (lane) {
    map_before_lane_ = map_combo_->currentIndex();
    map_combo_->setCurrentIndex(0);   // 2D (applyMainView 가 바로 반영)
  } else if (map_before_lane_ >= 0) {
    map_combo_->setCurrentIndex(map_before_lane_);
    map_before_lane_ = -1;
  }
#endif
}

// ============================================================
// 화면 갱신 도우미
// ============================================================

void MainWindow::fitCameraBoxes()
{
  // 왼쪽 카메라 두 칸(위 헤드, 아래 손목): 영상 비율(camera_aspect, 기본 4:3)에 맞춰 칸 너비를 정함
  // (높이는 창 크기로 정해짐). 나머지 너비는 가운데 큰 칸
  const int frame = ui->lineViewBox->width() - ui->lineView->width();   // 테두리 + 여백
  const int width = static_cast<int>(std::lround(ui->lineView->height() * camera_aspect_)) + frame;
  // 너비를 바꾸면 레이아웃이 다시 돌아 영상 칸 높이가 바뀌고 다시 여기로 옴 -> 안에서는 무시,
  // 두 너비를 번갈아 오가면(진동) 멈춤. 안 막으면 화면 크기에 따라 시작하자마자 스택이 넘쳐 죽음
  const int current = ui->lineViewBox->width();
  if (fitting_ || std::abs(current - width) <= 1 || std::abs(width - fit_prev_) <= 1) {
    return;
  }
  fitting_ = true;
  fit_prev_ = current;
  ui->lineViewBox->setFixedWidth(width);
  ui->armViewBox->setFixedWidth(width);
  fitting_ = false;
}

void MainWindow::setLamp(QLabel * label, const QString & state, const QString & text)
{
  if (label->text() == text && label->property("state").toString() == state) {
    return;
  }
  label->setText(text);
  label->setProperty("state", state);
  repolish(label);   // 스타일시트 다시 적용
}

void MainWindow::setTableRow(
  QTableWidget * table, int row, const QStringList & cells, bool highlight)
{
  if (row < 0 || row >= table->rowCount()) {
    return;
  }
  for (int col = 0; col < table->columnCount() && col < cells.size(); ++col) {
    auto * item = table->item(row, col);
    if (item == nullptr) {
      item = new QTableWidgetItem();
      table->setItem(row, col, item);
    }
    item->setText(cells.at(col));
    // 숫자 열은 오른쪽 정렬, 글자 열은 왼쪽 정렬
    bool is_number = false;
    cells.at(col).toDouble(&is_number);
    item->setTextAlignment(Qt::AlignVCenter | (is_number ? Qt::AlignRight : Qt::AlignLeft));
    item->setBackground(highlight ? QBrush(QColor(0xcf, 0xcf, 0xcf)) : QBrush());
    QFont f = item->font();
    f.setBold(highlight);
    item->setFont(f);
  }
}

void MainWindow::logEvent(const QString & level, const QString & text)
{
  ui->eventLog->appendPlainText(
    QString("[%1] [%2] %3")
    .arg(QDateTime::currentDateTime().toString("HH:mm:ss.zzz"), level.leftJustified(5), text));
}
