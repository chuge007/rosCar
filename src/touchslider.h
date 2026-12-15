#pragma once

#include <QPointF>
#include <QSlider>

namespace pa1664::ui {

// 面向触屏的滑块：
// - 按下任意位置立即跳到该位置并继续拖动（不再要求先精确点中 14px 的滑块柄）；
// - 触摸事件直接在本控件内处理，不依赖系统把触摸合成为鼠标事件；
// - 结合 main.cpp 的笔输入桥接，触屏一体机上报的 QTabletEvent 拖动也能连续生效。
class TouchSlider : public QSlider {
  Q_OBJECT

 public:
  explicit TouchSlider(Qt::Orientation orientation, QWidget* parent = nullptr);

 protected:
  bool event(QEvent* event) override;
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;
  void mouseReleaseEvent(QMouseEvent* event) override;

 private:
  void beginDrag(const QPointF& position);
  void updateDrag(const QPointF& position);
  void endDrag();
  int activeTouchId_ = -1;
  bool dragging_ = false;
  qreal dragOffset_ = 0.0;
};

} // namespace pa1664::ui
