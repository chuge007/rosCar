#include "touchslider.h"

#include <QEvent>
#include <QMouseEvent>
#include <QStyle>
#include <QStyleOptionSlider>
#include <QTouchEvent>

#include <cmath>

namespace pa1664::ui {

TouchSlider::TouchSlider(Qt::Orientation orientation, QWidget* parent)
    : QSlider(orientation, parent)
{
    setAttribute(Qt::WA_AcceptTouchEvents, true);
}

bool TouchSlider::event(QEvent* event)
{
    switch (event->type()) {
    case QEvent::TouchBegin: {
        if (!isEnabled() || maximum() == minimum())
            break;
        auto* touch = static_cast<QTouchEvent*>(event);
        for (const QEventPoint& point : touch->points()) {
            if (activeTouchId_ >= 0)
                break;
            if (point.state() == QEventPoint::Released)
                continue;
            if (!rect().contains(point.position().toPoint()))
                continue;
            activeTouchId_ = point.id();
            beginDrag(point.position());
            event->accept();
            return true;
        }
        break;
    }
    case QEvent::TouchUpdate: {
        if (activeTouchId_ < 0)
            break;
        auto* touch = static_cast<QTouchEvent*>(event);
        for (const QEventPoint& point : touch->points()) {
            if (point.id() != activeTouchId_)
                continue;
            if (point.state() == QEventPoint::Released) {
                endDrag();
                activeTouchId_ = -1;
            } else {
                updateDrag(point.position());
            }
            event->accept();
            return true;
        }
        break;
    }
    case QEvent::TouchEnd:
    case QEvent::TouchCancel: {
        if (activeTouchId_ < 0)
            break;
        endDrag();
        activeTouchId_ = -1;
        event->accept();
        return true;
    }
    default:
        break;
    }
    return QSlider::event(event);
}

void TouchSlider::mousePressEvent(QMouseEvent* event)
{
    if (event->button() != Qt::LeftButton || !isEnabled() ||
        maximum() == minimum()) {
        QSlider::mousePressEvent(event);
        return;
    }
    beginDrag(event->position());
    event->accept();
}

void TouchSlider::mouseMoveEvent(QMouseEvent* event)
{
    if (!dragging_) {
        QSlider::mouseMoveEvent(event);
        return;
    }
    updateDrag(event->position());
    event->accept();
}

void TouchSlider::mouseReleaseEvent(QMouseEvent* event)
{
    if (!dragging_) {
        QSlider::mouseReleaseEvent(event);
        return;
    }
    endDrag();
    event->accept();
}

void TouchSlider::beginDrag(const QPointF& position)
{
    QStyleOptionSlider option;
    initStyleOption(&option);
    const QRect handle = style()->subControlRect(
        QStyle::CC_Slider, &option, QStyle::SC_SliderHandle, this);
    const bool horizontal = orientation() == Qt::Horizontal;
    const qreal coordinate = horizontal ? position.x() : position.y();
    const qreal handleCenter = horizontal ? handle.center().x() : handle.center().y();
    const qreal handleSize = horizontal ? handle.width() : handle.height();
    // 落在滑块柄附近时保持按下点与滑块柄的相对位置，避免起拖时跳一下；
    // 点在滑轨其他位置则直接把滑块柄跳到手指/鼠标位置并开始拖动。
    if (std::abs(coordinate - handleCenter) <= handleSize * 0.75 + 6.0)
        dragOffset_ = coordinate - handleCenter;
    else
        dragOffset_ = 0.0;
    dragging_ = true;
    if (!isSliderDown())
        setSliderDown(true);
    updateDrag(position);
}

void TouchSlider::updateDrag(const QPointF& position)
{
    if (!dragging_)
        return;
    QStyleOptionSlider option;
    initStyleOption(&option);
    const QRect groove = style()->subControlRect(
        QStyle::CC_Slider, &option, QStyle::SC_SliderGroove, this);
    const QRect handle = style()->subControlRect(
        QStyle::CC_Slider, &option, QStyle::SC_SliderHandle, this);
    const bool horizontal = orientation() == Qt::Horizontal;
    const int handleLength = horizontal ? handle.width() : handle.height();
    const int sliderMin = horizontal ? groove.x() : groove.y();
    const int sliderMax = horizontal
        ? groove.right() - handleLength + 1
        : groove.bottom() - handleLength + 1;
    if (sliderMax <= sliderMin)
        return;
    const qreal coordinate =
        (horizontal ? position.x() : position.y()) - dragOffset_;
    const int pixel = qRound(coordinate - handleLength / 2.0) - sliderMin;
    const int value = QStyle::sliderValueFromPosition(
        minimum(), maximum(), pixel, sliderMax - sliderMin, option.upsideDown);
    if (value != this->value())
        setValue(value);
}

void TouchSlider::endDrag()
{
    if (!dragging_ && !isSliderDown())
        return;
    dragging_ = false;
    if (isSliderDown())
        setSliderDown(false);
}

} // namespace pa1664::ui
