#include "luco_monitor/video_letterbox.hpp"

#include <QEvent>
#include <QPixmap>
#include <QStyle>
#include <QtGlobal>

VideoLetterbox::VideoLetterbox(QLabel * view)
: QObject(view), view_(view)
{
  view_->installEventFilter(this);
}

bool VideoLetterbox::eventFilter(QObject * obj, QEvent * event)
{
  // 영상이 바뀌거나 NO SIGNAL로 바뀌면 다시 그려지므로 그때 확인 (한 번에 몰아서)
  if (obj == view_ && event->type() == QEvent::Paint && !pending_) {
    pending_ = true;
    QMetaObject::invokeMethod(this, [this]() {update();}, Qt::QueuedConnection);
  }
  return QObject::eventFilter(obj, event);
}

void VideoLetterbox::update()
{
  pending_ = false;
#if QT_VERSION >= QT_VERSION_CHECK(6, 0, 0)
  const bool live = !view_->pixmap().isNull();
#else
  const bool live = !view_->pixmap(Qt::ReturnByValue).isNull();
#endif
  if (view_->property("live").toBool() == live) {
    return;
  }
  view_->setProperty("live", live);
  view_->style()->unpolish(view_);   // 스타일시트 다시 적용
  view_->style()->polish(view_);
}
