#include "luco_monitor/rviz_view.hpp"

#include <rviz_common/config.hpp>
#include <rviz_common/display.hpp>
#include <rviz_common/display_group.hpp>
#include <rviz_common/logging.hpp>
#include <rviz_common/properties/property.hpp>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/tool.hpp>
#include <rviz_common/tool_manager.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction.hpp>
#include <rviz_common/view_controller.hpp>
#include <rviz_common/view_manager.hpp>
#include <rviz_common/viewport_mouse_event.hpp>
#include <rviz_common/visualization_manager.hpp>
#include <rviz_common/yaml_config_reader.hpp>
#include <rviz_rendering/render_window.hpp>

#include <QApplication>
#include <QEvent>
#include <QMouseEvent>
#include <QWheelEvent>
#include <QVBoxLayout>

namespace
{
// RViz 로그를 ROS 로그로 (기본은 debug 까지 화면에 다 찍힘). info 이하는 debug 로 내려 조용하게
void installRvizLogHandlers()
{
  static bool installed = false;
  if (installed) {
    return;
  }
  installed = true;
  const auto logger = rclcpp::get_logger("luco_monitor_rviz");
  const auto quiet = [logger](const std::string & msg, const std::string &, size_t) {
      RCLCPP_DEBUG(logger, "%s", msg.c_str());
    };
  rviz_common::set_logging_handlers(quiet, quiet,
    [logger](const std::string & msg, const std::string &, size_t) {
      RCLCPP_WARN(logger, "%s", msg.c_str());
    },
    [logger](const std::string & msg, const std::string &, size_t) {
      RCLCPP_ERROR(logger, "%s", msg.c_str());
    });
  rviz_common::install_rviz_rendering_log_handlers();
}
}  // namespace

RvizView::RvizView(const QString & config_path, QWidget * parent)
: QWidget(parent)
{
  installRvizLogHandlers();
  ros_node_ = std::make_shared<rviz_common::ros_integration::RosNodeAbstraction>(
    "luco_monitor_rviz");

  panel_ = new rviz_common::RenderPanel(this);
  auto * layout = new QVBoxLayout(this);
  layout->setContentsMargins(0, 0, 0, 0);
  layout->addWidget(panel_);
  panel_->installEventFilter(this);

  // librviz 예제와 같은 순서: 창이 만들어진 뒤 Ogre 창 초기화 -> 관리자 만들기
  QApplication::processEvents();
  panel_->getRenderWindow()->initialize();
  // 마우스는 렌더 창(QWindow)으로 먼저 옴 -> 여기서 GOTO 중 시점 조작을 가로챔 (eventFilter)
  panel_->getRenderWindow()->installEventFilter(this);
  auto clock = ros_node_->get_raw_node()->get_clock();
  manager_ = new rviz_common::VisualizationManager(panel_, ros_node_, this, clock);
  panel_->initialize(manager_);
  manager_->initialize();

  rviz_common::Config config;
  rviz_common::YamlConfigReader reader;
  reader.readFile(config, config_path);
  if (reader.error()) {
    RCLCPP_ERROR(ros_node_->get_raw_node()->get_logger(), "RViz 설정 읽기 실패: %s",
      reader.errorMessage().toStdString().c_str());
  } else {
    manager_->load(config.mapGetChild("Visualization Manager"));
  }
  manager_->startUpdate();
}

RvizView::~RvizView()
{
  delete manager_;   // 화면(panel_)보다 먼저 지움
  manager_ = nullptr;
}

rviz_common::Display * RvizView::findDisplay(const QString & name) const
{
  auto * group = manager_->getRootDisplayGroup();
  for (int i = 0; i < group->numDisplays(); ++i) {
    auto * display = group->getDisplayAt(i);
    if (display->getName() == name) {
      return display;
    }
  }
  return nullptr;
}

bool RvizView::setDisplayEnabled(const QString & name, bool enabled)
{
  auto * display = findDisplay(name);
  if (display == nullptr) {
    return false;
  }
  if (display->isEnabled() != enabled) {
    display->setEnabled(enabled);
  }
  return true;
}

bool RvizView::setDisplayTopic(const QString & name, const QString & topic)
{
  auto * display = findDisplay(name);
  if (display == nullptr || topic.isEmpty()) {
    return false;
  }
  display->subProp("Topic")->setValue(topic);
  return true;
}

void RvizView::setFixedFrame(const QString & frame)
{
  manager_->setFixedFrame(frame);
}

bool RvizView::setViewPreset(const QString & name)
{
  auto * views = manager_->getViewManager();
  for (int i = 0; i < views->getNumViews(); ++i) {
    if (views->getViewAt(i)->getName() == name) {
      views->setCurrentFrom(views->getViewAt(i));
      if (!follow_frame_.isEmpty()) {
        setFollowFrame(follow_frame_);
      }
      return true;
    }
  }
  return false;
}

void RvizView::setFollowFrame(const QString & frame)
{
  follow_frame_ = frame;
  auto * view = manager_->getViewManager()->getCurrent();
  if (view != nullptr) {
    view->subProp("Target Frame")->setValue(frame);
  }
}

void RvizView::setGoalTool(bool on)
{
  auto * tools = manager_->getToolManager();
  rviz_common::Tool * pick = tools->getDefaultTool();
  if (on) {
    for (int i = 0; i < tools->numTools(); ++i) {
      if (tools->getTool(i)->getClassId() == "rviz_default_plugins/SetGoal") {
        pick = tools->getTool(i);
      }
    }
  }
  if (pick != nullptr) {
    tools->setCurrentTool(pick);
  }
  panel_->setCursor(on ? Qt::CrossCursor : Qt::ArrowCursor);
}

QWidget * RvizView::getParentWindow()
{
  return this;
}

rviz_common::PanelDockWidget * RvizView::addPane(
  const QString &, QWidget *, Qt::DockWidgetArea, bool)
{
  return nullptr;
}

void RvizView::setStatus(const QString &)
{
}

bool RvizView::goalToolActive() const
{
  if (manager_ == nullptr) {
    return false;
  }
  auto * tool = manager_->getToolManager()->getCurrentTool();
  return tool != nullptr && tool->getClassId() == "rviz_default_plugins/SetGoal";
}

bool RvizView::forwardToView(QEvent * event)
{
  auto * view = manager_->getViewManager()->getCurrent();
  if (view == nullptr) {
    return false;
  }
  if (event->type() == QEvent::Wheel) {
    auto * wheel = static_cast<QWheelEvent *>(event);
    rviz_common::ViewportMouseEvent vme(panel_, wheel, last_x_, last_y_);
    view->handleMouseEvent(vme);
    return true;
  }
  auto * mouse = static_cast<QMouseEvent *>(event);
  const Qt::MouseButtons view_buttons = Qt::RightButton | Qt::MiddleButton;
  // 오른쪽 / 가운데 버튼으로 하는 동작만 (왼쪽은 목표 찍기). 움직임은 그 버튼을 누르고 있을 때만
  const bool ours = event->type() == QEvent::MouseMove ?
    (mouse->buttons() & view_buttons) && !(mouse->buttons() & Qt::LeftButton) :
    (mouse->button() & view_buttons);
  const int x = mouse->pos().x();
  const int y = mouse->pos().y();
  if (!ours) {
    last_x_ = x;
    last_y_ = y;
    return false;
  }
  rviz_common::ViewportMouseEvent vme(panel_, mouse, last_x_, last_y_);
  last_x_ = x;
  last_y_ = y;
  // Orbit: 왼쪽 = 회전, Shift+왼쪽 / 가운데 = 이동 -> 오른쪽 버튼을 왼쪽인 척 넘김 (Shift 는 그대로)
  const auto to_left = [](Qt::MouseButtons b) {
      if (b & Qt::RightButton) {
        b = (b & ~Qt::MouseButtons(Qt::RightButton)) | Qt::LeftButton;
      }
      return b;
    };
  vme.buttons_down = to_left(vme.buttons_down);
  if (vme.acting_button == Qt::RightButton) {
    vme.acting_button = Qt::LeftButton;
  }
  view->handleMouseEvent(vme);
  return true;
}

bool RvizView::eventFilter(QObject * obj, QEvent * event)
{
  if (obj == panel_ && event->type() == QEvent::MouseButtonDblClick) {
    emit doubleClicked();
  }
  if (panel_ != nullptr && obj == panel_->getRenderWindow() && goalToolActive()) {
    switch (event->type()) {
      case QEvent::MouseButtonPress:
      case QEvent::MouseButtonRelease:
      case QEvent::MouseMove:
      case QEvent::Wheel:
        if (forwardToView(event)) {
          return true;
        }
        break;
      default:
        break;
    }
  }
  return QWidget::eventFilter(obj, event);
}
