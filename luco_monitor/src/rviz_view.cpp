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
#include <rviz_common/visualization_manager.hpp>
#include <rviz_common/yaml_config_reader.hpp>
#include <rviz_rendering/render_window.hpp>

#include <QApplication>
#include <QEvent>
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

bool RvizView::eventFilter(QObject * obj, QEvent * event)
{
  if (obj == panel_ && event->type() == QEvent::MouseButtonDblClick) {
    emit doubleClicked();
  }
  return QWidget::eventFilter(obj, event);
}
