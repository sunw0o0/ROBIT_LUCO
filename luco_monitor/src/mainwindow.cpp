#include "luco_monitor/mainwindow.hpp"
#include "ui_mainwindow.h"

#include <QApplication>
#include <QComboBox>
#include <QHBoxLayout>
#include <QDateTime>
#include <QHeaderView>
#include <QKeyEvent>
#include <QStyle>

namespace
{
constexpr int kTeleopPeriodMs = 50;   // 20 Hz (cmd_vel_timeout 0.5 s보다 충분히 짧게)
constexpr int kZeroBurstCount = 5;    // 키를 떼면 정지 명령을 5번(0.25 s) 보내고 멈춤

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
  connect(ui->mapView, &MapView::doubleClicked, this, &MainWindow::swapMapAndMain);

  // ---- 카메라: 압축 영상 토픽 (""이면 끔) ----
  // 아래 두 칸: 카메라 원본 (헤드, 손목)
  const auto head_topic = node_->declare_parameter<std::string>(
    "head_image_topic", "/head/camera/color/image_raw/compressed");
  const auto arm_topic = node_->declare_parameter<std::string>(
    "arm_image_topic", "/camera/camera/color/image_raw/compressed");
  // 큰 칸: 차선 색 검출 영상 (lucoCV lane_grid_node) 또는 매니퓰레이터(손목) 카메라. 위 VIEW 목록으로 바꿈
  const auto lane_topic = node_->declare_parameter<std::string>(
    "lane_debug_topic", "/lane/debug/image/compressed");
  main_sources_ = {{"LANE", lane_topic}, {"ARM", arm_topic}, {"HEAD", head_topic}};
  cameras_.push_back(std::make_unique<CameraFeed>(
    node_, lane_topic, "CAM_MAIN · LANE", ui->mainViewBox, ui->mainView));
  cameras_.push_back(std::make_unique<CameraFeed>(
    node_, head_topic, "CAM_HEAD", ui->lineViewBox, ui->lineView));
  cameras_.push_back(std::make_unique<CameraFeed>(
    node_, arm_topic, "CAM_ARM", ui->armViewBox, ui->armView));

  auto * view_row = new QHBoxLayout();
  view_row->setContentsMargins(0, 0, 0, 0);
  view_row->addStretch(1);
  view_row->addWidget(new QLabel("VIEW", ui->mainViewBox));
  auto * view_combo = new QComboBox(ui->mainViewBox);
  view_combo->setObjectName("mainViewCombo");
  view_combo->setFocusPolicy(Qt::NoFocus);   // WASD 키를 목록이 먹지 않게
  for (const auto & source : main_sources_) {
    view_combo->addItem(source.first);
  }
  view_row->addWidget(view_combo);
  ui->mainViewBoxLayout->insertLayout(0, view_row);
  connect(view_combo, qOverload<int>(&QComboBox::currentIndexChanged), this, &MainWindow::setMainView);
  const auto main_view = QString::fromStdString(
    node_->declare_parameter<std::string>("main_view", "lane")).toUpper();
  const int start_index = view_combo->findText(main_view);
  view_combo->setCurrentIndex(start_index < 0 ? 0 : start_index);

  connect(&status_timer_, &QTimer::timeout, this, &MainWindow::updateRobotStatus);
  status_timer_.start(100);

  // ---- 버튼 ----
  connect(ui->stopButton, &QPushButton::clicked, this, [this]() {
      ui->teleopEnableCheck->setChecked(false);
      stopAll("STOP button");
    });
  connect(ui->startButton, &QPushButton::clicked, this, [this]() {link_->startMission();});
  // 단계별 실행: 목록에서 고른 단계만 (첫 줄 IDLE, 마지막 줄 DONE은 실행할 것이 없음)
  for (int row = 1; row < ui->missionStepList->count() - 1; ++row) {
    link_->addStep(stepName(row));
  }
  connect(ui->missionStepList, &QListWidget::currentRowChanged, this, [this](int row) {
      const bool runnable = row > 0 && row < ui->missionStepList->count() - 1;
      ui->stepButton->setText(runnable ? QString("STEP S%1").arg(row) : QString("STEP"));
    });
  connect(ui->stepButton, &QPushButton::clicked, this, [this]() {
      link_->runStep(stepName(ui->missionStepList->currentRow()));
    });
  // TODO: Task Planner와 연결되면 서비스/토픽 호출로 바꾸기
  connect(ui->pauseButton, &QPushButton::clicked, this, [this]() {
      logEvent("WARN", "PAUSE pressed (task planner not connected)");
    });
  connect(ui->resetButton, &QPushButton::clicked, this, [this]() {
      logEvent("WARN", "RESET pressed (task planner not connected)");
    });

  logEvent("INFO", QString("monitor started  node=%1  domain=%2").arg(node_name, domain_text));
  RCLCPP_INFO(node_->get_logger(), "LUCO monitor started (cmd_vel: %s)", topic.c_str());

  // TODO: 여기에 토픽 구독을 추가해서 화면을 갱신하세요.
  //  예) Task Planner 상태 → missionStateLabel, missionStepList, missionProgress
  //      하트비트   → setLamp(ui->hbArm, "ok", "ARM")
  //      CAN        → setTableRow(ui->canTable, 0, {"VESC_L", "110/0x6E", "50.0", "18", "OK"})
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
  const bool nav_busy = link_->navActive() || link_->missionActive();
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
  nav_display_->setCloudWanted(link_->nav3dActive() && !lane);
  nav_display_->update(nav, lane);
  for (auto & camera : cameras_) {
    camera->update();
  }

  const bool keys = !pressed_keys_.isEmpty();
  const bool joy = link_->joystickActive();   // drive_guard에서 조이스틱이 가장 우선
  ui->driveSourceValue->setText(
    joy ? "JOYSTICK" : link_->stopping() ? "STOP" : keys ? "KEYBOARD" : nav ? "NAV2" :
    lane ? "LANE" : "NONE");
  if (link_->stopping()) {
    setLamp(ui->runStatePill, "warn", "STOPPING");
  } else if (nav || link_->missionActive() || lane) {
    setLamp(ui->runStatePill, "ok", "AUTO");
  } else if (ui->teleopEnableCheck->isChecked()) {
    setLamp(ui->runStatePill, "ok", "TELEOP");
  } else {
    setLamp(ui->runStatePill, "off", "IDLE");
  }

  setLamp(ui->hbBase, link_->baseAlive() ? "ok" : "off", "BASE");
  setLamp(ui->hbNav, nav_display_->localized() ? "ok" : "off", "NAV3D");
  const QString guard = link_->guardState();
  const bool guard_fault = guard == "STOP" || guard == "LOCKOUT";
  setLamp(ui->hbDrive, guard.isEmpty() ? "off" : guard_fault ? "error" : "ok",
    guard_fault ? "DRIVE " + guard : QString("DRIVE"));

  const QString mission = link_->missionStatus();
  if (lane) {
    ui->missionDescLabel->setText("차선 주행: " + link_->laneStatus());
  } else {
    ui->missionDescLabel->setText(
      mission.isEmpty() ? (nav ? "Nav2 주행 중" : "대기 중") : "Nav 미션: " + mission);
  }
  showMissionStep(mission);
}

QString MainWindow::stepName(int row) const
{
  const auto * item = ui->missionStepList->item(row);
  return item == nullptr ? QString() : item->text().simplified().section(' ', 1, 1);
}

void MainWindow::showMissionStep(const QString & status)
{
  QString name;
  if (status.isEmpty() || status == "waiting_start") {
    name = "IDLE";
  } else if (status == "localizing" || status == "waiting_nav") {
    name = "PRECHECK";
  } else if (status.startsWith("navigating")) {
    name = "NAV_TO_ZONE";
  } else {
    return;   // succeeded / failed: 마지막으로 실행한 단계를 그대로 표시
  }
  for (int row = 0; row < ui->missionStepList->count(); ++row) {
    if (stepName(row) != name || row == mission_row_) {
      continue;
    }
    for (int r : {mission_row_, row}) {
      QFont f = ui->missionStepList->item(r)->font();
      f.setBold(r == row);
      ui->missionStepList->item(r)->setFont(f);
    }
    mission_row_ = row;
    ui->missionStateLabel->setText(QString("S%1  %2").arg(row).arg(name));
    ui->missionProgress->setValue(row);
    return;
  }
}

void MainWindow::setMainView(int index)
{
  if (index < 0 || index >= static_cast<int>(main_sources_.size()) || cameras_.empty()) {
    return;
  }
  const auto & source = main_sources_[index];
  cameras_[0]->setTopic(source.second);
  cameras_[0]->setName("CAM_MAIN · " + source.first);
}

void MainWindow::swapMapAndMain()
{
  map_large_ = !map_large_;
  QWidget * large = map_large_ ? ui->mapViewBox : ui->mainViewBox;
  QWidget * small = map_large_ ? ui->mainViewBox : ui->mapViewBox;
  // 작은 칸에 들어갈 때 CAM_MAIN의 최소 크기 때문에 창이 커지지 않게
  ui->mainView->setMinimumSize(map_large_ ? QSize(180, 120) : QSize(400, 225));
  ui->mapView->setMinimumSize(map_large_ ? QSize(400, 225) : QSize(180, 120));
  ui->viewGrid->removeWidget(large);
  ui->viewGrid->removeWidget(small);
  // 큰 칸: 왼쪽 위 (2열), 작은 칸: 오른쪽 세로 칸 (2행) — mainwindow.ui의 viewGrid 배치와 같게
  ui->viewGrid->addWidget(large, 0, 0, 1, 2);
  ui->viewGrid->addWidget(small, 0, 2, 2, 1);
}

// ============================================================
// 화면 갱신 도우미
// ============================================================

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
