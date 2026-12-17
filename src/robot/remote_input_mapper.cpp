#include "remote_input_mapper.h"

#include <QDateTime>
#include <QSet>

namespace crawling {
namespace {

// 三档开关阈值、迟滞、失联时长随平台 profile 走（不同品牌落点不同），
// 这里只保留与平台无关的去重带宽。
constexpr int kPercentDedupeBand = 2;
// T6 持续调速：首次拨动立即响应，之后每 100 ms 再推进一格。
constexpr qint64 kDriveSpeedRepeatMs = 100;
// 斜推方向切换的容差：两轴偏差在 5% 内保持原方向，避免 45° 附近抖动。
constexpr int kDriveDominantHysteresisPercent = 5;

} // namespace

RemoteInputMapper::RemoteInputMapper(QObject *parent) : QObject(parent) {}

void RemoteInputMapper::setProfile(const RemotePlatformProfile &profile) {
  reset();
  profile_ = profile;
  deadzone_ = qBound(20, profile.tuning.deadzone, 300);
  lastInterlockBand_ = -2;
  lastSpeedPreset_ = -1;
  lastDriveSpeedStep_ = 0;
  lastDriveSpeedTickMs_ = 0;
  lastButton_.clear();
}

void RemoteInputMapper::setTakeoverEnabled(bool enabled) {
  if (takeover_ == enabled) return;
  takeover_ = enabled;
  if (!takeover_) reset();
  updateArmed(lastInterlockBand_);
}

void RemoteInputMapper::setDeadzone(int deadzone) {
  deadzone_ = qBound(20, deadzone, 300);
}

void RemoteInputMapper::setMotorLayout(
    const std::array<QVector<int>, 3> &motorIndicesByAxis,
    const std::array<bool, 3> &syncEnabled) {
  motorIndicesByAxis_ = motorIndicesByAxis;
  syncEnabled_ = syncEnabled;
}

void RemoteInputMapper::emitZeroForMotorTargets() {
  QVector<QPair<int, int>> targets;
  QSet<QString> seen;
  const auto add = [&targets, &seen](int axis, int index) {
    if (axis < 0 || axis > 2 || index < 0) return;
    const QString key = QStringLiteral("%1:%2").arg(axis).arg(index);
    if (seen.contains(key)) return;
    seen.insert(key);
    targets.append(qMakePair(axis, index));
  };
  for (int axis = 0; axis < 3; ++axis)
    for (int index : motorIndicesByAxis_[axis]) add(axis, index);
  for (const auto &motor : profile_.mapping.motorChannels)
    add(motor.axis, motor.index);
  for (const auto &pair : targets)
    emitMotorJog(pair.first, pair.second, 0);
}

void RemoteInputMapper::reset() {
  lastSampleMs_ = 0;
  suppressedChannels_.clear();
  stickDominant_.clear();
  lastButton_.clear();
  lastMotorPercent_.clear();
  lastSpeedPreset_ = -1;
  lastDriveSpeedStep_ = 0;
  lastDriveSpeedTickMs_ = 0;
  if (lastLinear_ != 0 || lastAngular_ != 0) {
    lastLinear_ = 0;
    lastAngular_ = 0;
    emit driveAxesChanged(0, 0);
  }
  emitZeroForMotorTargets();
  if (armed_) {
    armed_ = false;
    emit armedChanged(false);
  }
}

int RemoteInputMapper::axisLevel(const RemoteChannelSample &sample,
                                 const RemoteAxisMapping &mapping,
                                 int previous) const {
  if (!mapping.bound()) return 0;
  if (suppressedChannels_.contains(mapping.channel)) return 0;
  const RemoteChannel *channel = profile_.channel(mapping.channel);
  if (!channel || !sample.values.contains(channel->key)) return 0;
  const int value = sample.channelValue(channel->key, channel->center);
  const int delta = (value - channel->center) * (mapping.sign < 0 ? -1 : 1);
  const int threshold = deadzone_;
  const int release = qMax(1, deadzone_ - profile_.tuning.hysteresis);
  if (delta > threshold) return 1;
  if (delta < -threshold) return -1;
  if (previous > 0 && delta > release) return 1;
  if (previous < 0 && delta < -release) return -1;
  return 0;
}

void RemoteInputMapper::updateStickDominance(const RemoteChannelSample &sample) {
  suppressedChannels_.clear();
  QVector<const RemoteChannel *> axes;
  const RemotePlatformProfile &profile = profile_;
  for (const auto &channel : profile.channels) {
    if (channel.kind == RemoteChannelKind::Axis) axes.append(&channel);
  }
  // 物理通道按成对排列（如 T1/T2、T3/T4、T5/T6、T7/T8）：
  // 每对摇杆只让偏离更大的那个轴生效；两轴接近相等时保持上次主轴，
  // 避免在 45° 附近来回切换方向。
  for (int i = 0; i + 1 < axes.size(); i += 2) {
    const RemoteChannel *first = axes.at(i);
    const RemoteChannel *second = axes.at(i + 1);
    const QString pairKey = first->key + QLatin1Char('|') + second->key;
    if (!sample.values.contains(first->key) ||
        !sample.values.contains(second->key)) {
      stickDominant_.remove(pairKey);
      continue;
    }
    const int firstMagnitude =
        qAbs(sample.channelValue(first->key, first->center) - first->center);
    const int secondMagnitude =
        qAbs(sample.channelValue(second->key, second->center) - second->center);
    const int larger = qMax(firstMagnitude, secondMagnitude);
    const int tolerance = larger * kDriveDominantHysteresisPercent / 100;
    const QString previous = stickDominant_.value(pairKey);
    QString dominant;
    if (qAbs(firstMagnitude - secondMagnitude) <= tolerance &&
        !previous.isEmpty()) {
      dominant = previous;
    } else if (firstMagnitude >= secondMagnitude) {
      dominant = first->key;
    } else {
      dominant = second->key;
    }
    stickDominant_.insert(pairKey, dominant);
    suppressedChannels_.insert(dominant == first->key ? second->key : first->key);
  }
}

int RemoteInputMapper::axisPercent(const RemoteChannelSample &sample,
                                   const RemoteAxisMapping &mapping) const {
  if (!mapping.bound()) return 0;
  if (suppressedChannels_.contains(mapping.channel)) return 0;
  const RemoteChannel *channel = profile_.channel(mapping.channel);
  if (!channel || !sample.values.contains(channel->key)) return 0;
  const int value = sample.channelValue(channel->key, channel->center);
  const int delta = (value - channel->center) * (mapping.sign < 0 ? -1 : 1);
  const int magnitude = qAbs(delta);
  if (magnitude <= deadzone_) return 0;
  const int span = qMax(1, (channel->maximum - channel->center) - deadzone_);
  int percent = (magnitude - deadzone_) * 100 / span;
  percent = qBound(0, percent, 100);
  return delta > 0 ? percent : -percent;
}

int RemoteInputMapper::switchBand(const RemoteChannelSample &sample,
                                  const QString &key) const {
  if (key.trimmed().isEmpty()) return -2;
  const RemoteChannel *channel = profile_.channel(key);
  if (!channel || !sample.values.contains(channel->key)) return -2;
  const int value = sample.channelValue(channel->key, channel->center);
  if (value <= profile_.tuning.switchLowMax) return -1;
  if (value >= profile_.tuning.switchHighMin) return 1;
  return 0;
}

void RemoteInputMapper::updateArmed(int band) {
  int required = 1;
  if (profile_.mapping.interlockArmedBand == QStringLiteral("down"))
    required = -1;
  else if (profile_.mapping.interlockArmedBand == QStringLiteral("mid"))
    required = 0;
  // band == -2 表示该平台没绑定模式开关：此时只受“接管”控制，不再要求档位。
  const bool armed = takeover_ && (band == -2 || band == required);
  if (armed == armed_) return;
  armed_ = armed;
  emit armedChanged(armed);
  if (!armed_) {
    if (lastLinear_ != 0 || lastAngular_ != 0) {
      lastLinear_ = 0;
      lastAngular_ = 0;
      emit driveAxesChanged(0, 0);
    }
    emitZeroForMotorTargets();
  }
}

void RemoteInputMapper::emitMotorJog(int axis, int index, int percent) {
  const QString key = QStringLiteral("%1:%2").arg(axis).arg(index);
  const int previous = lastMotorPercent_.value(key, 0);
  if (percent == previous) return;
  if (percent != 0 && qAbs(percent - previous) < kPercentDedupeBand && previous != 0)
    return;
  lastMotorPercent_.insert(key, percent);
  emit motorJogChanged(axis, index, percent);
}

void RemoteInputMapper::handleButton(const RemoteChannelSample &sample,
                                     const QString &key, RemoteAction action,
                                     bool requireTakeover) {
  if (key.trimmed().isEmpty()) return;
  const RemoteButton *button = profile_.button(key);
  if (!button || !sample.buttons.contains(button->key)) return;
  const bool pressed = sample.buttonPressed(button->key);
  if (lastButton_.value(button->key, false) == pressed) return;
  lastButton_.insert(button->key, pressed);
  if (!pressed) return;
  if (requireTakeover && !takeover_) return;
  emit actionTriggered(static_cast<int>(action));
}

void RemoteInputMapper::applySample(const RemoteChannelSample &sample) {
  const qint64 now = QDateTime::currentMSecsSinceEpoch();
  if (lastSampleMs_ > 0 && now - lastSampleMs_ > profile_.tuning.staleMs) reset();
  lastSampleMs_ = now;
  updateStickDominance(sample);

  const int band = switchBand(sample, profile_.mapping.interlockSwitch);
  const bool bandChanged = band != lastInterlockBand_;
  lastInterlockBand_ = band;
  // 每帧校准：未绑定开关时也要在勾选“接管”后的下一帧生效，不能只靠档位变化触发。
  updateArmed(band);
  if (bandChanged && band == -2 && takeover_)
    emit statusMessage(QStringLiteral("平台未绑定模式开关，接管保持常开"));

  // 急停永远生效，不受接管与档位限制。
  handleButton(sample, profile_.mapping.buttonEmergencyStop, RemoteAction::EmergencyStop,
               false);
  handleButton(sample, profile_.mapping.buttonEnable, RemoteAction::Enable, true);
  handleButton(sample, profile_.mapping.buttonStartCorrection,
               RemoteAction::StartCorrection, true);
  handleButton(sample, profile_.mapping.buttonStopCorrection,
               RemoteAction::StopCorrection, true);
  handleButton(sample, profile_.mapping.buttonPauseToggle, RemoteAction::PauseToggle,
               true);
  handleButton(sample, profile_.mapping.buttonUltrasoundStart,
               RemoteAction::UltrasoundStart, true);
  handleButton(sample, profile_.mapping.buttonUltrasoundPause,
               RemoteAction::UltrasoundPause, true);
  handleButton(sample, profile_.mapping.buttonUltrasoundStop,
               RemoteAction::UltrasoundStop, true);
  handleButton(sample, profile_.mapping.buttonOneKeyReturn,
               RemoteAction::OneKeyReturn, true);

  if (profile_.mapping.speedSwitch.trimmed().isEmpty() == false) {
    const int speedBand = switchBand(sample, profile_.mapping.speedSwitch);
    const int preset = speedBand > 0   ? profile_.mapping.speedUp
                       : speedBand < 0 ? profile_.mapping.speedDown
                                       : profile_.mapping.speedMid;
    if (speedBand != -2 && preset != lastSpeedPreset_) {
      lastSpeedPreset_ = preset;
      emit speedPresetChanged(preset);
    }
  }

  if (!armed_) return;

  if (profile_.mapping.driveSpeed.bound()) {
    const int step =
        axisLevel(sample, profile_.mapping.driveSpeed, lastDriveSpeedStep_);
    if (step != lastDriveSpeedStep_) {
      lastDriveSpeedStep_ = step;
      lastDriveSpeedTickMs_ = now;
      if (step != 0) emit driveSpeedStepChanged(step);
    } else if (step != 0 &&
               now - lastDriveSpeedTickMs_ >= kDriveSpeedRepeatMs) {
      lastDriveSpeedTickMs_ = now;
      emit driveSpeedStepChanged(step);
    }
  }

  const int linear = axisLevel(sample, profile_.mapping.linear, lastLinear_);
  const int angular = axisLevel(sample, profile_.mapping.angular, lastAngular_);
  if (linear != lastLinear_ || angular != lastAngular_) {
    lastLinear_ = linear;
    lastAngular_ = angular;
    emit driveAxesChanged(linear, angular);
  }

  {
    // 逐台电机计算自身百分比；同轴勾选“同步运动”时，以该轴所有绑定电机中
    // 幅度最大的非零指令作为整轴指令，下发给该轴所有已配置电机（含未绑定电机）。
    QHash<QString, int> ownPercent;
    for (const auto &motor : profile_.mapping.motorChannels) {
      if (!motor.bound()) continue;
      RemoteAxisMapping binding;
      binding.channel = motor.channel;
      binding.sign = motor.sign;
      ownPercent.insert(QStringLiteral("%1:%2").arg(motor.axis).arg(motor.index),
                        axisPercent(sample, binding));
    }
    for (int axis = 0; axis < 3; ++axis) {
      QVector<int> indices;
      const auto addIndex = [&indices](int index) {
        if (index >= 0 && !indices.contains(index)) indices.append(index);
      };
      for (int index : motorIndicesByAxis_[axis]) addIndex(index);
      for (const auto &motor : profile_.mapping.motorChannels)
        if (motor.axis == axis) addIndex(motor.index);
      if (indices.isEmpty()) continue;
      int groupPercent = 0;
      if (syncEnabled_[axis]) {
        int bestAbs = 0;
        for (int index : indices) {
          const int percent =
              ownPercent.value(QStringLiteral("%1:%2").arg(axis).arg(index), 0);
          if (qAbs(percent) > bestAbs) {
            bestAbs = qAbs(percent);
            groupPercent = percent;
          }
        }
      }
      for (int index : indices) {
        const int percent =
            syncEnabled_[axis]
                ? groupPercent
                : ownPercent.value(QStringLiteral("%1:%2").arg(axis).arg(index), 0);
        emitMotorJog(axis, index, percent);
      }
    }
  }
}

} // namespace crawling
