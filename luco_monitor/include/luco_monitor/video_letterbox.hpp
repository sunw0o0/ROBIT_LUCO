#pragma once

#include <QLabel>
#include <QObject>

// 영상 칸의 검은 여백 없애기.
//
// 영상은 비율을 유지한 채 칸에 맞춰 줄어들기 때문에(CameraFeed), 칸과 영상의 비율이 다르면
// 양옆이나 위아래에 검은 여백이 생긴다. 영상이 들어오면 칸의 검은 바탕과 테두리를 없애서
// 영상만 보이고 남는 곳은 창 배경색이 되게 한다. 영상이 없을 때(NO SIGNAL)는 원래대로 검은 칸.
//
// 스타일시트의 QLabel[role="video"][live="true"] 규칙(mainwindow.ui)과 같이 동작한다.
// QLabel이 부모(QObject 소유자)라서 칸이 없어질 때 같이 지워진다.
class VideoLetterbox : public QObject
{
  Q_OBJECT

public:
  explicit VideoLetterbox(QLabel * view);

protected:
  bool eventFilter(QObject * obj, QEvent * event) override;

private:
  void update();

  QLabel * view_;
  bool pending_ = false;
};
