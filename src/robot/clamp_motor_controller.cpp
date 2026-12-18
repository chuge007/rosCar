#include "clamp_motor_controller.h"
#include "candle_can_adapter.h"
#include "pcan_can_adapter.h"
#include "mwd_can_protocol.h"
#include "mwd_modbus_protocol.h"
#include "robot_app_logger.h"
#include "servo_protocol.h"
#include "zdt_can_protocol.h"

#include <QtEndian>
#include <QDateTime>
#include <QStringList>
#include <QThread>
#include <QTimer>

#include <algorithm>
#include <cmath>

namespace crawling {
namespace {
QString portKey(const QString& name) {
  const QString canonical = PcanCanAdapter::canonicalPort(name);
  return (canonical.isEmpty() ? name.trimmed() : canonical).toUpper();
}

QByteArray slcanBitrate(int rate) {
  switch (rate) {
    case 10000: return "S0\r";
    case 20000: return "S1\r";
    case 50000: return "S2\r";
    case 100000: return "S3\r";
    case 125000: return "S4\r";
    case 250000: return "S5\r";
    case 500000: return "S6\r";
    case 800000: return "S7\r";
    case 1000000: return "S8\r";
    default: return {};
  }
}

QString axisName(int axis) {
  return QString::fromLatin1(axis == 0 ? "X" : axis == 1 ? "Y" : "Z");
}

// 限位启用时，速度指令要先等到一次位置反馈才下发；等不到就放弃。
constexpr int kPositionWaitTimeoutMs = 600;
}

ClampMotorController::ClampMotorController(QObject* parent) : QObject(parent) {
  pollTimer_ = new QTimer(this);
  pollTimer_->setInterval(50);
  connect(pollTimer_, &QTimer::timeout, this, &ClampMotorController::pollPositions);
  zdtStallTimer_ = new QTimer(this);
  zdtStallTimer_->setInterval(120);
  connect(zdtStallTimer_, &QTimer::timeout, this, &ClampMotorController::pollZdtStall);
}

namespace {
bool sameRouting(const ClampMotorAxes& left, const ClampMotorAxes& right) {
  for (int axis = 0; axis < 3; ++axis) {
    if (left[axis].size() != right[axis].size()) return false;
    for (int index = 0; index < left[axis].size(); ++index) {
      ClampMotorSettings a = left[axis][index];
      ClampMotorSettings b = right[axis][index];
      // Display and travel parameters do not affect bus routing.
      b.alias = a.alias;
      b.gearRatio = a.gearRatio;
      b.maximumSpeedRpm = a.maximumSpeedRpm;
      b.upperLimit = a.upperLimit;
      b.lowerLimit = a.lowerLimit;
      b.upperLimitEnabled = a.upperLimitEnabled;
      b.lowerLimitEnabled = a.lowerLimitEnabled;
      // 原生 CAN（PCAN / candleLight）只按 canBitrate 通信，串口波特率不参与路由。
      // 操作端与主机保存的该字段历史值不同（如 500000 与 115200）时，若当成路由变化
      // 会关闭并重开适配器，表现就是每次下配置后前架电机要等数秒才恢复响应。
      if (PcanCanAdapter::isPcanPort(b.serialPort) ||
          CandleCanAdapter::isCandlePort(b.serialPort)) {
        b.serialBaudRate = a.serialBaudRate;
      }
      if (!(a == b)) return false;
    }
  }
  return true;
}
}  // namespace

ClampMotorController::~ClampMotorController() {
  stop();
  closePorts();
}

DriveSettings ClampMotorController::settings() const {
  QMutexLocker lock(&settingsMutex_);
  return settings_;
}

void ClampMotorController::setSettings(const DriveSettings& settings) {
  if (QThread::currentThread() != thread()) {
    const DriveSettings copy = settings;
    QMetaObject::invokeMethod(
        this, [this, copy] { setSettings(copy); }, Qt::QueuedConnection);
    return;
  }
  DriveSettings previous;
  {
    QMutexLocker settingsLock(&settingsMutex_);
    previous = settings_;
  }
  const bool changed = !sameRouting(previous.clampMotors, settings.clampMotors);
  if (changed) {
    // Stop with the old routing before replacing IDs or protocols.  Do not
    // keep settingsMutex_ while stopping or emitting: settingsChanged() slots may
    // synchronously call settings().
    stop();
    const bool hadPorts =
        !ports_.isEmpty() || !candlePorts_.isEmpty() || !pcanPorts_.isEmpty();
    closePorts();
    if (hadPorts) {
      connectionEnabled_ = false;
      resetMotorConnectionStates();
      emit connectionChanged(false, QStringLiteral("前架配置已更改，原连接已关闭"));
    }
  }
  const bool displayChanged =
      previous.clampMotorSyncEnabled != settings.clampMotorSyncEnabled ||
      (!changed && previous.clampMotors != settings.clampMotors);
  if (changed) {
    QMutexLocker positionLock(&positionMutex_);
    positions_.clear();
    movingPercent_.clear();
    pendingSpeedPercent_.clear();
    pendingSpeedTickets_.clear();
    moveTargets_.clear();
    moveDeadlines_.clear();
  }
  {
    QMutexLocker settingsLock(&settingsMutex_);
    settings_ = settings;
  }
  if (changed || displayChanged) emit settingsChanged();
}

void ClampMotorController::closePorts() {
  for (auto* port : ports_) {
    port->close();
    delete port;
  }
  ports_.clear();
  for (auto* adapter : candlePorts_) delete adapter;
  candlePorts_.clear();
  for (auto* adapter : pcanPorts_) delete adapter;
  pcanPorts_.clear();
  zdtEnabledMotors_.clear();
  zdtEnablePending_.clear();
  zdtProbePending_.clear();
  zdtRequestedPercent_.clear();
  zdtSpeedTickets_.clear();
  zdtReleaseTickets_.clear();
  zdtSpeedActive_.clear();
  if (zdtStallTimer_) zdtStallTimer_->stop();
  mwdBrakeReleased_.clear();
  mwdBrakeConfirmed_.clear();
  mwdBrakeQueryTickets_.clear();
  speedLogTime_.clear();
  pendingSpeedTickets_.clear();
  ++zdtSession_;
}

bool ClampMotorController::isMotorCommandAllowed(int axis, int index) const {
  if (!connectionEnabled_) return false;
  const auto it = motorConnectionState_.constFind(slot(axis, index));
  return it == motorConnectionState_.constEnd() || it.value();
}

void ClampMotorController::setMotorConnectionState(int axis, int index,
                                                   bool connected) {
  const int key = slot(axis, index);
  const auto it = motorConnectionState_.constFind(key);
  if (it != motorConnectionState_.constEnd() && it.value() == connected) return;
  motorConnectionState_.insert(key, connected);
  emit motorConnectionChanged(axis, index, connected);
}

void ClampMotorController::resetMotorConnectionStates() {
  const QHash<int, bool> previous = motorConnectionState_;
  motorConnectionState_.clear();
  for (auto it = previous.constBegin(); it != previous.constEnd(); ++it) {
    if (it.value())
      emit motorConnectionChanged(it.key() / 1000, it.key() % 1000, false);
  }
}

void ClampMotorController::connectDevice() {
  if (QThread::currentThread() != thread()) {
    QMetaObject::invokeMethod(this, [this] { connectDevice(); },
                              Qt::QueuedConnection);
    return;
  }
  const QString error = settings_.clampValidationError();
  if (!error.isEmpty()) {
    stop();
    closePorts();
    connectionEnabled_ = false;
    resetMotorConnectionStates();
    emit statusChanged(error);
    emit connectionChanged(false, error);
    return;
  }
  connectionEnabled_ = true;
  resetMotorConnectionStates();
  zdtEnabledMotors_.clear();
  zdtEnablePending_.clear();
  zdtProbePending_.clear();
  zdtRequestedPercent_.clear();
  zdtSpeedTickets_.clear();
  zdtReleaseTickets_.clear();
  zdtSpeedActive_.clear();
  if (zdtStallTimer_) zdtStallTimer_->stop();
  mwdBrakeReleased_.clear();
  mwdBrakeConfirmed_.clear();
  mwdBrakeQueryTickets_.clear();
  pendingSpeedTickets_.clear();
  ++zdtSession_;
  int configured = 0;
  int failedCount = 0;
  QStringList failedMotors;
  for (int axisIndex = 0; axisIndex < settings_.clampMotors.size(); ++axisIndex) {
    const auto& axis = settings_.clampMotors[axisIndex];
    for (int motorIndex = 0; motorIndex < axis.size(); ++motorIndex) {
      const auto& motor = axis[motorIndex];
      if (motor.serialPort.trimmed().isEmpty()) {
        const QString label = QStringLiteral("前架 %1%2 / ID %3 / %4")
            .arg(axisName(axisIndex)).arg(motorIndex + 1).arg(motor.motorId)
            .arg(clampModeName(motor.communicationMode));
        AppLogger::warning(QStringLiteral("CLAMP.CONNECTION"),
            QStringLiteral("event=port_not_configured %1")
                .arg(motorContext(motor, axisIndex, motorIndex)));
        emit statusChanged(label + QStringLiteral("：未配置端口，电机未连接"));
        continue;
      }
      ++configured;
      const QString context = motorContext(motor, axisIndex, motorIndex);
      const QString motorLabel = QStringLiteral("前架 %1%2 / ID %3 / %4（%5）")
          .arg(axisName(axisIndex)).arg(motorIndex + 1).arg(motor.motorId)
          .arg(clampModeName(motor.communicationMode), motor.serialPort);
      AppLogger::write(QStringLiteral("CLAMP.CONNECTION"),
          QStringLiteral("event=open_request %1").arg(context));
      QString openError;
      if (!ensureOpen(motor, &openError)) {
        AppLogger::error(QStringLiteral("CLAMP.CONNECTION"),
            QStringLiteral("event=open_failed %1").arg(context));
        ++failedCount;
        setMotorConnectionState(axisIndex, motorIndex, false);
        const QString detail = motorLabel + QStringLiteral("：") +
            (openError.isEmpty() ? QStringLiteral("端口打开失败") : openError);
        failedMotors.append(detail);
        emit statusChanged(detail + QStringLiteral("，电机未连接"));
      } else {
        AppLogger::write(QStringLiteral("CLAMP.CONNECTION"),
            QStringLiteral("event=open_ok %1").arg(context));
        const QString label = QStringLiteral("前架 %1%2 / ID %3 / %4 / %5 / %6")
            .arg(axisName(axisIndex)).arg(motorIndex + 1).arg(motor.motorId)
            .arg(clampModeName(motor.communicationMode), motor.serialPort)
            .arg(motor.communicationMode == ClampCommunicationMode::MwdRs485
                     ? QStringLiteral("串口 %1 baud").arg(motor.serialBaudRate)
                     : QStringLiteral("CAN %1 bit/s").arg(motor.canBitrate));
        if (motor.communicationMode == ClampCommunicationMode::MwdRs485 ||
            motor.communicationMode == ClampCommunicationMode::MwdCan) {
          if (!sendMotorCommand(motor, 0, axisIndex, motorIndex)) {
            AppLogger::error(QStringLiteral("CLAMP.CONNECTION"),
                QStringLiteral("event=stop_and_brake_lock_failed %1").arg(context));
            ++failedCount;
            setMotorConnectionState(axisIndex, motorIndex, false);
            const QString detail = label + QStringLiteral("：接口已打开，但停止/抱闸锁定失败");
            failedMotors.append(detail);
            emit statusChanged(detail);
            continue;
          }
          setMotorConnectionState(axisIndex, motorIndex, true);
          emit statusChanged(label + QStringLiteral("：接口已打开，已发送抱闸锁定指令，等待电机反馈"));
          continue;
        }
        if (motor.communicationMode != ClampCommunicationMode::ZdtCan) {
          setMotorConnectionState(axisIndex, motorIndex, true);
          emit statusChanged(label + QStringLiteral("：接口已打开，尚无电机应答验证"));
          continue;
        }
        const QString key = zdtMotorKey(motor, axisIndex, motorIndex);
        const auto frames = ZdtCanProtocol::packetize(motor.motorId,
                                                       QByteArray::fromHex("366B"));
        if (frames.size() != 1 ||
            !sendCanFrame(motor, frames[0].id, frames[0].data, true,
                          context + QStringLiteral(" protocol=ZDT command=probe"))) {
          const QString detail = label + QStringLiteral("：接口已打开，但电机探测帧写入失败");
          failedMotors.append(detail);
          emit statusChanged(detail);
          ++failedCount;
          setMotorConnectionState(axisIndex, motorIndex, false);
          continue;
        }
        zdtProbePending_.insert(key);
        // 探测应答前先按不可用处理，避免把无应答的电机当成可手动控制。
        setMotorConnectionState(axisIndex, motorIndex, false);
        emit statusChanged(label + QStringLiteral("：接口已打开；TX 扩展帧 ID=0x%1 DATA=36 6B，等待电机应答")
            .arg(static_cast<qulonglong>(frames[0].id), 0, 16));
        const quint64 session = zdtSession_;
        QTimer::singleShot(700, this, [this, key, label, session, axisIndex, motorIndex] {
          if (session != zdtSession_ || !zdtProbePending_.remove(key)) return;
          setMotorConnectionState(axisIndex, motorIndex, false);
          AppLogger::warning(QStringLiteral("CLAMP.ZDT"),
              QStringLiteral("event=probe_timeout motor=%1").arg(label));
          emit statusChanged(label + QStringLiteral("：电机探测超时；检查供电、CAN 接线/速率、地址和 0x6B 校验"));
        });
      }
    }
  }
  if (configured == 0) {
    connectionEnabled_ = false;
    emit connectionChanged(false, QStringLiteral("前架电机未配置通信端口"));
  } else if (failedCount >= configured) {
    stop();
    closePorts();
    connectionEnabled_ = false;
    const QString detail = failedMotors.isEmpty()
        ? QStringLiteral("前架电机连接失败，已关闭本次连接")
        : QStringLiteral("前架电机连接失败（%1）：%2；已关闭本次连接")
              .arg(failedMotors.size()).arg(failedMotors.join(QStringLiteral("；")));
    emit connectionChanged(false, detail);
  } else {
    connectionEnabled_ = true;
    const QString detail = failedMotors.isEmpty()
        ? QStringLiteral("前架通信端口已连接（%1 台电机，尚未确认电机应答）").arg(configured)
        : QStringLiteral("前架部分电机已连接（可用 %1/%2 台）：%3")
              .arg(configured - failedCount).arg(configured)
              .arg(failedMotors.join(QStringLiteral("；")));
    emit connectionChanged(true, detail);
  }
}

void ClampMotorController::disconnectDevice() {
  if (QThread::currentThread() != thread()) {
    QMetaObject::invokeMethod(this, [this] { disconnectDevice(); },
                              Qt::QueuedConnection);
    return;
  }
  stop();
  closePorts();
  connectionEnabled_ = false;
  resetMotorConnectionStates();
  AppLogger::write(QStringLiteral("CLAMP.CONNECTION"),
                   QStringLiteral("event=disconnect"));
  emit connectionChanged(false, QStringLiteral("前架电机已断开"));
}

QString ClampMotorController::motorContext(const ClampMotorSettings& motor,
                                            int axis, int index) const {
  QString port = motor.serialPort.trimmed();
  port.replace(QLatin1Char('"'), QLatin1Char('\''));
  const QString position = axis >= 0 && index >= 0
      ? QStringLiteral("axis=%1 motor_index=%2").arg(axisName(axis)).arg(index + 1)
      : QStringLiteral("axis=? motor_index=?");
  return QStringLiteral("%1 motor_id=%2 mode=%3 port=\"%4\" serial_baud=%5 "
                        "can_bitrate=%6 direction=%7")
      .arg(position)
      .arg(motor.motorId)
      .arg(clampModeName(motor.communicationMode))
      .arg(port)
      .arg(motor.serialBaudRate)
      .arg(motor.canBitrate)
      .arg(motor.sign);
}

QString ClampMotorController::zdtMotorKey(const ClampMotorSettings& motor,
                                           int axis, int index) const {
  return QStringLiteral("%1/%2/%3/%4/%5")
      .arg(axis)
      .arg(index)
      .arg(portKey(motor.serialPort))
      .arg(motor.motorId)
      .arg(static_cast<int>(motor.communicationMode));
}

void ClampMotorController::logSpeedStatus(const QString& key,
                                           const QString& message) {
  const qint64 now = QDateTime::currentMSecsSinceEpoch();
  if (now - speedLogTime_.value(key, 0) < 300) return;
  speedLogTime_.insert(key, now);
  emit statusChanged(message);
}

void ClampMotorController::onCanFrame(const QString& port, std::uint32_t id,
                                      const QByteArray& data, bool extended) {
  const bool commandId = id > ServoProtocol::kCommandIdBase &&
                         id <= ServoProtocol::kCommandIdBase + 32;
  const bool feedbackId = id > ServoProtocol::kFeedbackIdBase &&
                          id <= ServoProtocol::kFeedbackIdBase + 32;
  if (!extended && data.size() <= 8 && (commandId || feedbackId)) {
    for (int axis = 0; axis < 3; ++axis) {
      for (int index = 0; index < settings_.clampMotors[axis].size(); ++index) {
        const auto& motor = settings_.clampMotors[axis][index];
        if (motor.communicationMode != ClampCommunicationMode::MwdCan ||
            motor.motorId != int(commandId ? id - ServoProtocol::kCommandIdBase
                                           : id - ServoProtocol::kFeedbackIdBase) ||
            portKey(motor.serialPort) != port) continue;
        AppLogger::write(QStringLiteral("CLAMP.MWD"),
            QStringLiteral("event=can_frame_received %1 can_id=0x%2 dlc=%3 data=%4")
                .arg(motorContext(motor, axis, index))
                .arg(static_cast<qulonglong>(id), 0, 16)
                .arg(data.size())
                .arg(QString::fromLatin1(data.toHex().toUpper())));
        break;
      }
    }
  }
  if (!extended && data.size() == 8 && quint8(data[0]) == 0x92 &&
      (commandId || feedbackId)) {
    const int address = int(commandId ? id - ServoProtocol::kCommandIdBase
                                      : id - ServoProtocol::kFeedbackIdBase);
    // int64 multi-turn angle, 0.01 deg/LSB, little-endian in DATA[1..7].
    qint64 raw = 0;
    for (int byte = 7; byte >= 1; --byte) raw = (raw << 8) | quint8(data[byte]);
    if (raw & (qint64(1) << 55)) raw -= (qint64(1) << 56);
    for (int axis = 0; axis < 3; ++axis)
      for (int index = 0; index < settings_.clampMotors[axis].size(); ++index) {
        const auto& motor = settings_.clampMotors[axis][index];
        if (motor.communicationMode == ClampCommunicationMode::MwdCan &&
            motor.motorId == address && portKey(motor.serialPort) == port)
          handlePosition(axis, index, raw / 100.0);
      }
    return;
  }
  if (!extended && data.size() == 8 &&
      data[0] == char(MwdCanProtocol::kBrakeControl) &&
      (commandId || feedbackId)) {
    CanFrame frame;
    frame.id = id;
    std::copy(data.cbegin(), data.cend(), frame.data.begin());
    const auto brakeStatus = MwdCanProtocol::parseBrakeStatus(frame);
    if (!brakeStatus) return;
    const int address = int(commandId ? id - ServoProtocol::kCommandIdBase
                                      : id - ServoProtocol::kFeedbackIdBase);
    for (int axis = 0; axis < 3; ++axis) {
      for (int index = 0; index < settings_.clampMotors[axis].size(); ++index) {
        const auto& motor = settings_.clampMotors[axis][index];
        if (motor.communicationMode != ClampCommunicationMode::MwdCan ||
            motor.motorId != address || portKey(motor.serialPort) != port) continue;
        const QString key = zdtMotorKey(motor, axis, index);
        const QString context = motorContext(motor, axis, index);
        const bool pendingQuery = mwdBrakeQueryTickets_.contains(key);
        const bool removed = mwdBrakeQueryTickets_.remove(key) != 0;
        const bool actualBrakeReleased = brakeStatus.value();
        const bool requestedBrakeReleased =
            mwdBrakeReleased_.value(key, actualBrakeReleased);
        const QString state = actualBrakeReleased ? QStringLiteral("released")
                                                     : QStringLiteral("locked");
        const QString event = pendingQuery ? QStringLiteral("brake_feedback")
                                           : QStringLiteral("brake_response_unverified");
        AppLogger::write(QStringLiteral("CLAMP.MWD"),
            QStringLiteral("event=%1 %2 protocol=MWD_CAN can_id=0x%3 "
                           "query_pending=%4 query_command=0x%5 state=%6 temperature_c=%7 "
                           "error_state=0x%8 data=%9")
                .arg(event)
                .arg(context)
                .arg(static_cast<qulonglong>(id), 0, 16)
                .arg(pendingQuery ? QStringLiteral("1") : QStringLiteral("0"))
                .arg(static_cast<int>(quint8(data[0])), 0, 16)
                .arg(state)
                .arg(-1)
                .arg(0, 4, 16, QLatin1Char('0'))
                .arg(QString::fromLatin1(data.toHex().toUpper())));
        // 0x77/0x78 的回显本身就是驱动器的接收确认（官方 3.6.3），
        // 不必再等 0x9A 查询票才更新本地抱闸状态。
        {
          emit statusChanged(QStringLiteral("%1：抱闸指令已确认=%2（0=锁死，1=释放）")
              .arg(context, state));
          mwdBrakeReleased_.insert(key, actualBrakeReleased);
          mwdBrakeConfirmed_.insert(key, actualBrakeReleased);
          if (removed && actualBrakeReleased != requestedBrakeReleased) {
            AppLogger::warning(QStringLiteral("CLAMP.MWD"),
                QStringLiteral("event=brake_feedback_mismatch %1 requested=%2 actual=%3")
                    .arg(context)
                    .arg(requestedBrakeReleased ? QStringLiteral("released")
                                                 : QStringLiteral("locked"),
                         state));
          }
        }
        return;
      }
    }
    return;
  }
  if (!extended || (id & 0xFFU) != 0 || data.size() < 3 ||
      quint8(data.back()) != 0x6B) return;
  const int address = int(id >> 8);
  for (int axis = 0; axis < 3; ++axis) {
    for (int index = 0; index < settings_.clampMotors[axis].size(); ++index) {
      const auto& motor = settings_.clampMotors[axis][index];
      if (motor.communicationMode != ClampCommunicationMode::ZdtCan ||
          motor.motorId != address || portKey(motor.serialPort) != port) continue;
      const QString key = zdtMotorKey(motor, axis, index);
      const QString label = QStringLiteral("前架 %1%2 / ID %3 / %4")
          .arg(axisName(axis)).arg(index + 1).arg(address).arg(motor.serialPort);
      const quint8 command = quint8(data[0]);
      const quint8 result = quint8(data[1]);
      AppLogger::write(QStringLiteral("CLAMP.ZDT"),
          QStringLiteral("event=motor_response %1 can_id=0x%2 data=%3")
              .arg(motorContext(motor, axis, index))
              .arg(static_cast<qulonglong>(id), 0, 16)
              .arg(QString::fromLatin1(data.toHex().toUpper())));
      if (command == 0x36 && data.size() == 7) {
        // Sign byte + big-endian uint32. X: 0.1 deg/LSB; Emm: 65536 = 360 deg.
        const quint32 value = (quint32(quint8(data[2])) << 24) |
            (quint32(quint8(data[3])) << 16) | (quint32(quint8(data[4])) << 8) |
            quint32(quint8(data[5]));
        double degrees = motor.zdtFirmware == ZdtFirmware::X
            ? value / 10.0 : value * 360.0 / 65536.0;
        if (quint8(data[1]) == 0x01) degrees = -degrees;
        handlePosition(axis, index, degrees);
        if (zdtProbePending_.remove(key)) {
          setMotorConnectionState(axis, index, true);
          emit statusChanged(label + QStringLiteral("：RX ID=0x%1 DATA=%2；电机通信正常（不代表已使能）")
              .arg(static_cast<qulonglong>(id), 0, 16)
              .arg(QString::fromLatin1(data.toHex(' ').toUpper())));
        }
      } else if (command == 0x36 && data.size() == 3 &&
                 zdtProbePending_.remove(key)) {
        setMotorConnectionState(axis, index, true);
        emit statusChanged(label + QStringLiteral("：电机响应位置查询，但返回错误 36 %1")
            .arg(result, 2, 16, QLatin1Char('0')));
      } else if (command == 0xF3 && data.size() == 3 &&
                 zdtEnablePending_.remove(key)) {
        if (result == 0x02) {
          zdtEnabledMotors_.insert(key);
          emit statusChanged(label + QStringLiteral("：RX ID=0x%1 DATA=F3 02 6B；驱动板使能确认")
              .arg(static_cast<qulonglong>(id), 0, 16));
          const int requested = zdtRequestedPercent_.take(key);
          if (requested != 0) {
            if (sendMotorCommand(motor, requested, axis, index))
              emit statusChanged(label + QStringLiteral("：使能后速度指令已写入，等待电机应答"));
            else
              emit statusChanged(label + QStringLiteral("：使能成功，但速度指令写入失败"));
          }
        } else {
          zdtRequestedPercent_.remove(key);
          emit statusChanged(label + QStringLiteral("：驱动板拒绝使能（F3 %1），未发送速度")
              .arg(result, 2, 16, QLatin1Char('0')));
        }
      } else if (command == 0xF6 && data.size() == 3 &&
                 zdtSpeedTickets_.remove(key) != 0) {
        if (result == 0x02) {
          logSpeedStatus(key + QStringLiteral("/ack"),
                         label + QStringLiteral("：RX ID=0x%1 DATA=F6 02 6B；电机已接收速度指令")
                             .arg(static_cast<qulonglong>(id), 0, 16));
        } else {
          if (result == 0xE2 || result == 0xEE) {
            zdtEnabledMotors_.remove(key);
            zdtSpeedActive_.remove(key);
            if (zdtSpeedActive_.isEmpty() && zdtStallTimer_) zdtStallTimer_->stop();
          }
          emit statusChanged(label + QStringLiteral("：电机速度应答 F6 %1（02 为接收正确；12/22 为状态，E2/EE 为错误）")
              .arg(result, 2, 16, QLatin1Char('0')));
        }
      } else if (command == 0xFE && data.size() == 3) {
        if (result == 0x02)
          emit statusChanged(label + QStringLiteral("：RX FE 02 6B；停止指令已应答"));
        else
          emit statusChanged(label + QStringLiteral("：停止应答异常 FE %1")
              .arg(result, 2, 16, QLatin1Char('0')));
      } else if (command == 0x0E && data.size() == 3) {
        zdtReleaseTickets_.remove(key);
        if (result == 0x02) {
          AppLogger::write(QStringLiteral("CLAMP.ALARM"),
              QStringLiteral("event=release_stall_ack %1 result=02 cleared")
                  .arg(motorContext(motor, axis, index)));
          emit statusChanged(label + QStringLiteral("：RX ID=0x%1 DATA=0E 02 6B；堵转/过温/过流保护已解除")
              .arg(static_cast<qulonglong>(id), 0, 16));
        } else if (result == 0xE2) {
          AppLogger::write(QStringLiteral("CLAMP.ALARM"),
              QStringLiteral("event=release_stall_ack %1 result=E2 not_in_protection")
                  .arg(motorContext(motor, axis, index)));
          emit statusChanged(label + QStringLiteral("：RX ID=0x%1 DATA=0E E2 6B；当前未处于堵转保护（条件不满足）")
              .arg(static_cast<qulonglong>(id), 0, 16));
        } else {
          AppLogger::warning(QStringLiteral("CLAMP.ALARM"),
              QStringLiteral("event=release_stall_ack %1 result=%2 failed")
                  .arg(motorContext(motor, axis, index))
                  .arg(result, 2, 16, QLatin1Char('0')));
          emit statusChanged(label + QStringLiteral("：解除堵转保护应答异常 0E %1 6B（EE 为格式错误/命令不支持）")
              .arg(result, 2, 16, QLatin1Char('0')));
        }
      } else if (command == 0x3A && data.size() == 3) {
        // 状态字 bit2=Cgi_TF（转速低且电流大但保护计时未满），bit3=Cgp_TF（已触发保护）。
        // 运行中一旦看到 Cgi_TF 立即停，赶在驱动板锁存 Clogging Protect 前收手。
        const quint8 flags = result;
        const bool stallDetected = (flags & 0x04) != 0;
        const bool protectionLatched = (flags & 0x08) != 0;
        const int keyIndex = slot(axis, index);
        const bool motionActive =
            zdtSpeedActive_.contains(key) || moveTargets_.contains(keyIndex);
        if ((stallDetected || protectionLatched) && motionActive) {
          zdtSpeedActive_.remove(key);
          movingPercent_.remove(keyIndex);
          pendingSpeedPercent_.remove(keyIndex);
          pendingSpeedTickets_.remove(keyIndex);
          moveTargets_.remove(keyIndex);
          moveDeadlines_.remove(keyIndex);
          zdtRequestedPercent_.remove(key);
          zdtSpeedTickets_.remove(key);
          if (zdtSpeedActive_.isEmpty() && moveTargets_.isEmpty() && zdtStallTimer_)
            zdtStallTimer_->stop();
          const QString context = motorContext(motor, axis, index);
          AppLogger::write(QStringLiteral("CLAMP.ZDT"),
              QStringLiteral("event=stall_autostop %1 flag=0x%2 cgi_tf=%3 cgp_tf=%4")
                  .arg(context).arg(flags, 2, 16, QLatin1Char('0'))
                  .arg(stallDetected ? 1 : 0).arg(protectionLatched ? 1 : 0));
          for (const auto& frame : ZdtCanProtocol::stopCommand(motor.motorId))
            sendCanFrame(motor, frame.id, frame.data, true,
                         context + QStringLiteral(" protocol=ZDT command=stall_autostop"));
          if (!protectionLatched) {
            emit statusChanged(label + QStringLiteral("：检测到无法前进，已自动停机（未触发驱动板报错，可直接反向点动）"));
          } else {
            // 轮询间隙里驱动板已锁存保护：自动解除并复位使能缓存，下一次给速度重新 F3 使能。
            zdtEnabledMotors_.remove(key);
            zdtEnablePending_.remove(key);
            zdtReleaseTickets_.remove(key);
            for (const auto& frame : ZdtCanProtocol::releaseStallCommand(motor.motorId))
              sendCanFrame(motor, frame.id, frame.data, true,
                           context + QStringLiteral(" protocol=ZDT command=stall_auto_release"));
            emit statusChanged(label + QStringLiteral("：检测到无法前进，已自动停机并解除驱动板保护，无需清错可直接继续"));
          }
        }
      }
    }
  }
}

QByteArray ClampMotorController::encodeFrame(std::uint32_t id,
                                             const QByteArray& data,
                                             bool extended) const {
  if (id > (extended ? 0x1FFFFFFFU : 0x7FFU) || data.isEmpty() || data.size() > 8)
    return {};
  // SLCAN: lowercase t = standard, uppercase T = extended.
  QByteArray out(1, extended ? 'T' : 't');
  out += QByteArray::number(id, 16).rightJustified(extended ? 8 : 3, '0').toUpper();
  out += QByteArray::number(data.size(), 16).toUpper();
  out += data.toHex().toUpper();
  out += '\r';
  return out;
}

bool ClampMotorController::ensureOpen(const ClampMotorSettings& motor,
                                      QString* error) {
  const auto report = [this, error](const QString& message) {
    if (error) *error = message;
    emit statusChanged(message);
    return false;
  };
  if (!connectionEnabled_ || motor.serialPort.trimmed().isEmpty()) return false;
  const QString key = portKey(motor.serialPort);
  if (PcanCanAdapter::isPcanPort(motor.serialPort)) {
    if (motor.communicationMode == ClampCommunicationMode::MwdRs485) {
      return report(QStringLiteral("PCAN 是 CAN 适配器，不能用于 RS485"));
    }
    auto* adapter = pcanPorts_.value(key, nullptr);
    if (adapter && adapter->isOpen()) return true;
    if (!adapter) {
      adapter = new PcanCanAdapter(this);
      pcanPorts_.insert(key, adapter);
      connect(adapter, &PcanCanAdapter::frameReceived, this,
          [this, key](std::uint32_t id, const QByteArray& data, bool extended) {
            AppLogger::write(QStringLiteral("CLAMP.CAN"),
                QStringLiteral("event=can_frame_rx_raw port=%1 can_id=0x%2 extended=%3 dlc=%4 data=%5")
                    .arg(key)
                    .arg(static_cast<qulonglong>(id), 0, 16)
                    .arg(extended ? QStringLiteral("1") : QStringLiteral("0"))
                    .arg(data.size())
                    .arg(QString::fromLatin1(data.toHex().toUpper())));
            onCanFrame(key, id, data, extended);
          });
      connect(adapter, &PcanCanAdapter::faulted, this, [this](const QString& error) {
        connectionEnabled_ = false;
        // Attempt a stop on every initialized channel before inhibiting this adapter.
        stop();
        resetMotorConnectionStates();
        emit statusChanged(error);
        emit connectionChanged(false, error + QStringLiteral("；请检查后重新连接"));
      });
    }
    QString adapterError;
    if (adapter->open(motor.serialPort, motor.canBitrate, &adapterError)) return true;
    AppLogger::error(QStringLiteral("CLAMP.CONNECTION"),
        QStringLiteral("event=pcan_open_error port=\"%1\" can_bitrate=%2 detail=%3")
            .arg(motor.serialPort)
            .arg(motor.canBitrate)
            .arg(adapterError.isEmpty() ? QStringLiteral("(no detail)") : adapterError));
    return report(adapterError.isEmpty() ? QStringLiteral("PCAN 通道打开失败") : adapterError);
  }
  if (CandleCanAdapter::isCandlePort(motor.serialPort)) {
    if (motor.communicationMode == ClampCommunicationMode::MwdRs485) {
      return report(QStringLiteral("candleLight 是 CAN 适配器，不能用于 RS485"));
    }
    auto* adapter = candlePorts_.value(key, nullptr);
    if (adapter && adapter->isOpen()) return true;
    if (!adapter) {
      adapter = new CandleCanAdapter(this);
      candlePorts_.insert(key, adapter);
      connect(adapter, &CandleCanAdapter::frameReceived, this,
          [this, key](std::uint32_t id, const QByteArray& data, bool extended) {
            onCanFrame(key, id, data, extended);
          });
      connect(adapter, &CandleCanAdapter::faulted, this, [this](const QString& error) {
        connectionEnabled_ = false;
        resetMotorConnectionStates();
        emit statusChanged(error);
        emit connectionChanged(false, error + QStringLiteral("；请检查后重新连接"));
      });
    }
    QString adapterError;
    if (adapter->open(motor.serialPort, motor.canBitrate, &adapterError)) return true;
    AppLogger::error(QStringLiteral("CLAMP.CONNECTION"),
        QStringLiteral("event=candle_open_error port=\"%1\" can_bitrate=%2 detail=%3")
            .arg(motor.serialPort)
            .arg(motor.canBitrate)
            .arg(adapterError.isEmpty() ? QStringLiteral("(no detail)") : adapterError));
    return report(adapterError.isEmpty() ? QStringLiteral("candle 设备打开失败") : adapterError);
  }
  auto* port = ports_.value(key, nullptr);
  if (port && port->isOpen()) return true;
  if (!port) {
    port = new QSerialPort(this);
    ports_.insert(key, port);
    connect(port, &QSerialPort::readyRead, this, [this, port, key, buffer = QByteArray()]() mutable {
      buffer += port->readAll();
      while (true) {
        const int end = buffer.indexOf('\r');
        if (end < 0) break;
        const QByteArray line = buffer.left(end).trimmed();
        buffer.remove(0, end + 1);
        if (line.size() < 6 || line[0] != 'T') continue;
        bool idOk = false, lengthOk = false;
        const auto id = line.mid(1, 8).toUInt(&idOk, 16);
        const int length = line.mid(9, 1).toInt(&lengthOk, 16);
        const QByteArray data = QByteArray::fromHex(line.mid(10));
        if (idOk && lengthOk && length <= 8 && data.size() == length)
          onCanFrame(key, id, data, true);
      }
      if (buffer.size() > 1024) buffer.clear();
    });
  }
  port->setPortName(motor.serialPort.trimmed());
  port->setBaudRate(motor.serialBaudRate);
  port->setDataBits(QSerialPort::Data8);
  port->setParity(QSerialPort::NoParity);
  port->setStopBits(QSerialPort::OneStop);
  port->setFlowControl(QSerialPort::NoFlowControl);
  if (!port->open(QIODevice::ReadWrite)) {
    return report(QStringLiteral("串口 %1 打开失败：%2")
                      .arg(motor.serialPort, port->errorString()));
  }
  port->clear(QSerialPort::AllDirections);
  if (motor.communicationMode == ClampCommunicationMode::MwdRs485) return true;
  const QByteArray bitrate = slcanBitrate(motor.canBitrate);
  const auto writeControl = [port](const QByteArray& command) {
    // Auxiliary traffic runs on its own thread; never block it on OS write
    // completion. QSerialPort reports asynchronous errors separately.
    return !command.isEmpty() && port->write(command) == command.size();
  };
  if (bitrate.isEmpty() || !writeControl("C\r") || !writeControl(bitrate) ||
      !writeControl("O\r")) {
    port->close();
    return report(QStringLiteral("前架 CAN 适配器 %1 初始化失败").arg(motor.serialPort));
  }
  return true;
}

bool ClampMotorController::sendCanFrame(const ClampMotorSettings& motor,
                                        std::uint32_t id,
                                        const QByteArray& data, bool extended,
                                        const QString& context) {
  const QString frameContext = context.isEmpty()
      ? motorContext(motor, -1, -1) : context;
  const QString frameDetails = QStringLiteral(
      "event=can_frame %1 can_id=0x%2 extended=%3 dlc=%4 data=%5")
      .arg(frameContext)
      .arg(static_cast<qulonglong>(id), 0, 16)
      .arg(extended ? 1 : 0)
      .arg(data.size())
      .arg(QString::fromLatin1(data.toHex().toUpper()));
  const auto fail = [this, &frameDetails](const QString& error) {
    AppLogger::error(QStringLiteral("CLAMP.CAN"),
                     QStringLiteral("%1 result=FAILED error=%2")
                         .arg(frameDetails, error));
    emit statusChanged(error);
    return false;
  };
  const auto sent = [this, &frameDetails] {
    AppLogger::write(QStringLiteral("CLAMP.CAN"),
                     QStringLiteral("%1 result=OK").arg(frameDetails));
    return true;
  };
  if (PcanCanAdapter::isPcanPort(motor.serialPort)) {
    auto* adapter = pcanPorts_.value(portKey(motor.serialPort), nullptr);
    if (!adapter) return fail(QStringLiteral("PCAN 通道未初始化"));
    QString error;
    if (adapter->sendFrame(id, data, extended, &error)) return sent();
    return fail(error.isEmpty() ? QStringLiteral("PCAN CAN 帧发送失败") : error);
  }
  if (CandleCanAdapter::isCandlePort(motor.serialPort)) {
    auto* adapter = candlePorts_.value(portKey(motor.serialPort), nullptr);
    if (!adapter) return fail(QStringLiteral("candle CAN 通道未初始化"));
    QString error;
    if (adapter->sendFrame(id, data, extended, &error)) return sent();
    return fail(error.isEmpty() ? QStringLiteral("candle CAN 帧发送失败") : error);
  }
  auto* port = ports_.value(portKey(motor.serialPort), nullptr);
  if (!port || !port->isOpen()) return fail(QStringLiteral("串口未连接"));
  const QByteArray frame = encodeFrame(id, data, extended);
  if (frame.isEmpty()) return fail(QStringLiteral("SLCAN CAN 帧格式无效"));
  if (port->write(frame) == frame.size())
    return sent();
  return fail(QStringLiteral("SLCAN CAN 帧发送失败：%1").arg(port->errorString()));
}

bool ClampMotorController::sendMwdModbusFrame(QSerialPort* port,
                                              const QByteArray& frame,
                                              const QString& context) {
  const QString frameDetails = QStringLiteral("event=rs485_frame %1 data=%2")
      .arg(context.isEmpty() ? QStringLiteral("axis=? motor_index=?") : context)
      .arg(QString::fromLatin1(frame.toHex().toUpper()));
  if (!port || !port->isOpen()) {
    AppLogger::error(QStringLiteral("CLAMP.RS485"),
        QStringLiteral("%1 result=FAILED error=串口未连接").arg(frameDetails));
    return false;
  }
  if (!frame.isEmpty() && port->write(frame) == frame.size()) {
    AppLogger::write(QStringLiteral("CLAMP.RS485"),
                     QStringLiteral("%1 result=OK").arg(frameDetails));
    return true;
  }
  AppLogger::error(QStringLiteral("CLAMP.RS485"),
      QStringLiteral("%1 result=FAILED error=%2")
          .arg(frameDetails, port->errorString()));
  return false;
}

bool ClampMotorController::sendMwdModbusSpeed(QSerialPort* port, int motorId,
                                              int speed,
                                              const QString& context) {
  const auto slave = static_cast<std::uint8_t>(motorId);
  const auto commandContext = [&context](const QString& command) {
    return QStringLiteral("%1 protocol=MWD_RS485 command=%2").arg(context, command);
  };
  return sendMwdModbusFrame(port, MwdModbusProtocol::velocityModeCommand(slave),
                            commandContext(QStringLiteral("velocity_mode"))) &&
      sendMwdModbusFrame(port, MwdModbusProtocol::velocityCommand(slave, speed),
                         commandContext(QStringLiteral("velocity"))) &&
      sendMwdModbusFrame(port, MwdModbusProtocol::runCommand(slave),
                         commandContext(QStringLiteral("run")));
}

bool ClampMotorController::setMwdBrake(const ClampMotorSettings& motor,
                                       bool release, int axis, int index) {
  if (motor.communicationMode != ClampCommunicationMode::MwdRs485 &&
      motor.communicationMode != ClampCommunicationMode::MwdCan) {
    return true;
  }
  const QString key = zdtMotorKey(motor, axis, index);
  const bool confirmed = motor.communicationMode == ClampCommunicationMode::MwdCan
      ? mwdBrakeConfirmed_.value(key, false) == release &&
            mwdBrakeConfirmed_.contains(key)
      : mwdBrakeReleased_.value(key, false) == release &&
            mwdBrakeReleased_.contains(key);
  if (release && confirmed) {
    return true;
  }
  const QString context = motorContext(motor, axis, index);
  const QString action = release ? QStringLiteral("brake_release")
                                 : QStringLiteral("brake_lock");
  if (motor.communicationMode == ClampCommunicationMode::MwdCan) {
    mwdBrakeReleased_.insert(key, release);
    mwdBrakeConfirmed_.remove(key);
  }
  bool sent = false;
  if (motor.communicationMode == ClampCommunicationMode::MwdCan) {
    const auto frame = MwdCanProtocol::brakeCommand(
        static_cast<std::uint8_t>(motor.motorId), release);
    sent = sendCanFrame(
        motor, frame.id,
        QByteArray(reinterpret_cast<const char*>(frame.data.data()), 8), false,
        context + QStringLiteral(" protocol=MWD_CAN command=%1").arg(action));
    if (sent) {
      const QString queryKey = key;
      const quint64 session = zdtSession_;
      QTimer::singleShot(20, this, [this, motor, context, queryKey, session] {
        if (session != zdtSession_) return;
        const int ticket = ++nextMwdBrakeQueryTicket_;
        mwdBrakeQueryTickets_.insert(queryKey, ticket);
        const auto sendStatusQuery = [this, motor, context](const QString& retry) {
          const auto query = MwdCanProtocol::brakeStatusQuery(
              static_cast<std::uint8_t>(motor.motorId));
          return sendCanFrame(
              motor, query.id,
              QByteArray(reinterpret_cast<const char*>(query.data.data()), 8), false,
              context + QStringLiteral(
                  " protocol=MWD_CAN command=brake_status_query%1")
                  .arg(retry));
        };
        if (!sendStatusQuery(QString())) {
          mwdBrakeQueryTickets_.remove(queryKey);
          AppLogger::warning(QStringLiteral("CLAMP.MWD"),
              QStringLiteral("event=brake_feedback_query_failed %1 protocol=MWD_CAN")
                  .arg(context));
          return;
        }
        QTimer::singleShot(80, this, [this, queryKey, ticket, session,
                                       sendStatusQuery] {
          if (session != zdtSession_ ||
              mwdBrakeQueryTickets_.value(queryKey) != ticket) return;
          sendStatusQuery(QStringLiteral("_retry1"));
        });
        QTimer::singleShot(250, this, [this, queryKey, ticket, session,
                                       sendStatusQuery] {
          if (session != zdtSession_ ||
              mwdBrakeQueryTickets_.value(queryKey) != ticket) return;
          sendStatusQuery(QStringLiteral("_retry2"));
        });
        QTimer::singleShot(700, this, [this, queryKey, context, ticket, session] {
          if (session != zdtSession_ ||
              mwdBrakeQueryTickets_.value(queryKey) != ticket) return;
          mwdBrakeQueryTickets_.remove(queryKey);
          AppLogger::warning(QStringLiteral("CLAMP.MWD"),
              QStringLiteral("event=brake_feedback_timeout %1 protocol=MWD_CAN")
                  .arg(context));
          emit statusChanged(QStringLiteral(
              "%1：已发抱闸指令，但未收到 0x77/0x78 回执")
              .arg(context));
        });
      });
    }
  } else {
    auto* port = ports_.value(portKey(motor.serialPort), nullptr);
    const auto slave = static_cast<std::uint8_t>(motor.motorId);
    const int value = release ? MwdModbusProtocol::kBrakeDisabled
                              : MwdModbusProtocol::kBrakeEnabled;
    sent = sendMwdModbusFrame(
        port, MwdModbusProtocol::brakeEnableCommand(slave, !release),
        context + QStringLiteral(" protocol=MWD_RS485 command=%1 register=6004 value=%2")
            .arg(action).arg(value)) &&
        sendMwdModbusFrame(
            port, MwdModbusProtocol::brakeModeCommand(slave, release),
            context + QStringLiteral(" protocol=MWD_RS485 command=%1 register=6007 value=%2")
                .arg(action)
                .arg(release ? MwdModbusProtocol::kVelocityMode
                             : MwdModbusProtocol::kElectronicBrakeMode));
  }
  if (sent) {
    const bool awaitingFeedback = motor.communicationMode == ClampCommunicationMode::MwdCan;
    AppLogger::write(QStringLiteral("CLAMP.MWD"),
        QStringLiteral("event=brake_state %1 action=%2 result=%3")
            .arg(context, action,
                 awaitingFeedback ? QStringLiteral("TX_OK_awaiting_feedback")
                                   : QStringLiteral("OK")));
  } else {
    AppLogger::error(QStringLiteral("CLAMP.MWD"),
        QStringLiteral("event=brake_state %1 action=%2 result=FAILED")
            .arg(context, action));
  }
  return sent;
}

bool ClampMotorController::sendMotorCommand(const ClampMotorSettings& motor,
                                             int percent, int axis, int index) {
  const QString context = motorContext(motor, axis, index);
  AppLogger::write(QStringLiteral("CLAMP.MOTOR"),
      QStringLiteral("event=command_request %1 slider_percent=%2 max_rpm=%3")
          .arg(context).arg(percent).arg(motor.maximumSpeedRpm));
  // 三套协议都以电机最大转动速度作为手动滑块满量程：
  // - MWD CAN 的 0xA2 单位是 0.01°/s，由 MwdCanProtocol::speedCommand 换算；
  // - MWD RS485 Modbus / TT CANopen 沿用原来的 0.1 RPM 档位（100 RPM = 1000）。
  const int commandSpeed =
      qRound(percent * motor.sign * motor.maximumSpeedRpm / 10.0);
  const double mwdCanSpeedDps =
      percent * motor.sign * motor.maximumSpeedRpm * 6.0 / 100.0;
  if (motor.communicationMode == ClampCommunicationMode::MwdRs485) {
    auto* port = ports_.value(portKey(motor.serialPort), nullptr);
    if (!port || !port->isOpen()) {
      AppLogger::error(QStringLiteral("CLAMP.RS485"),
          QStringLiteral("event=command_failed %1 reason=串口未连接")
              .arg(context));
      return false;
    }
    if (percent == 0) {
      const bool stopped = sendMwdModbusFrame(
          port, MwdModbusProtocol::stopCommand(
                    static_cast<std::uint8_t>(motor.motorId)),
          context + QStringLiteral(" protocol=MWD_RS485 command=stop"));
      const bool locked = setMwdBrake(motor, false, axis, index);
      return stopped && locked;
    }
    if (!setMwdBrake(motor, true, axis, index)) return false;
    const bool sent = sendMwdModbusSpeed(port, motor.motorId, commandSpeed, context);
    if (!sent) {
      AppLogger::warning(QStringLiteral("CLAMP.MWD"),
          QStringLiteral("event=motion_failed %1 protocol=MWD_RS485 action=brake_lock_recovery")
              .arg(context));
      sendMwdModbusFrame(
          port, MwdModbusProtocol::stopCommand(
                    static_cast<std::uint8_t>(motor.motorId)),
          context + QStringLiteral(" protocol=MWD_RS485 command=stop_recovery"));
      setMwdBrake(motor, false, axis, index);
    }
    return sent;
  }
  if (motor.communicationMode == ClampCommunicationMode::ZdtCan) {
    const QString key = zdtMotorKey(motor, axis, index);
    const auto sendFrames = [this, &motor, &context](const QVector<ZdtCanFrame>& frames,
                                                     const QString& command) {
      if (frames.isEmpty()) {
        AppLogger::error(QStringLiteral("CLAMP.ZDT"),
            QStringLiteral("event=frame_build_failed %1 command=%2")
                .arg(context, command));
        return false;
      }
      for (const auto& frame : frames) {
        const QString frameContext = QStringLiteral("%1 protocol=ZDT command=%2")
            .arg(context, command);
        if (!sendCanFrame(motor, frame.id, frame.data, true, frameContext)) return false;
      }
      return true;
    };
    if (percent == 0) {
      zdtRequestedPercent_.remove(key);
      zdtSpeedTickets_.remove(key);
      zdtSpeedActive_.remove(key);
      if (zdtSpeedActive_.isEmpty() && zdtStallTimer_) zdtStallTimer_->stop();
      return sendFrames(ZdtCanProtocol::stopCommand(motor.motorId),
                        QStringLiteral("stop"));
    }
    if (!zdtEnabledMotors_.contains(key)) {
      zdtRequestedPercent_.insert(key, percent);
      if (zdtEnablePending_.contains(key)) return true;
      if (!sendFrames(ZdtCanProtocol::enableCommand(motor.motorId),
                      QStringLiteral("enable"))) {
        zdtRequestedPercent_.remove(key);
        AppLogger::error(QStringLiteral("CLAMP.ZDT"),
            QStringLiteral("event=enable_failed %1").arg(context));
        return false;
      }
      zdtEnablePending_.insert(key);
      AppLogger::write(QStringLiteral("CLAMP.ZDT"),
          QStringLiteral("event=enable_state %1 state=waiting_for_motor_ack").arg(context));
      emit statusChanged(QStringLiteral("前架 %1%2 / ID %3：TX 扩展帧 ID=0x%4 DATA=F3 AB 01 00 6B；等待驱动板使能确认")
          .arg(axisName(axis)).arg(index + 1).arg(motor.motorId)
          .arg(static_cast<qulonglong>(static_cast<std::uint32_t>(motor.motorId) << 8), 0, 16));
      const quint64 session = zdtSession_;
      QTimer::singleShot(700, this, [this, key, context, session] {
        if (session != zdtSession_ || !zdtEnablePending_.remove(key)) return;
        zdtRequestedPercent_.remove(key);
        AppLogger::error(QStringLiteral("CLAMP.ZDT"),
            QStringLiteral("event=enable_timeout %1").arg(context));
        emit statusChanged(QStringLiteral("前架 %1：驱动板使能应答超时，速度未发送；检查电源、CAN 线/速率、ID 和 0x6B")
            .arg(context));
      });
      return true;
    }
    const int signedTenthsRpm =
        qRound(percent * motor.sign * motor.maximumSpeedRpm / 10.0);
    AppLogger::write(QStringLiteral("CLAMP.ZDT"),
        QStringLiteral("event=speed_request %1 slider_percent=%2 signed_tenths_rpm=%3 "
                       "firmware=%4 acceleration=%5 enable_confirmed=1")
            .arg(context)
            .arg(percent)
            .arg(signedTenthsRpm)
            .arg(motor.zdtFirmware == ZdtFirmware::X ? QStringLiteral("X")
                                                      : QStringLiteral("Emm"))
            .arg(motor.zdtAcceleration));
    const bool sent = sendFrames(ZdtCanProtocol::speedCommand(
                                      motor.motorId, motor.zdtFirmware,
                                      signedTenthsRpm, motor.zdtAcceleration),
                                  QStringLiteral("speed"));
    if (!sent) {
      // The adapter may have failed after accepting the enable frame. Force a
      // fresh enable on the next non-zero command rather than assuming state.
      zdtEnabledMotors_.remove(key);
      zdtSpeedActive_.remove(key);
      if (zdtSpeedActive_.isEmpty() && zdtStallTimer_) zdtStallTimer_->stop();
      AppLogger::error(QStringLiteral("CLAMP.ZDT"),
          QStringLiteral("event=speed_failed %1 signed_tenths_rpm=%2")
              .arg(context).arg(signedTenthsRpm));
    } else {
      zdtSpeedActive_.insert(key);
      if (zdtStallTimer_ && !zdtStallTimer_->isActive()) zdtStallTimer_->start();
      const auto frames = ZdtCanProtocol::speedCommand(motor.motorId, motor.zdtFirmware,
                                                        signedTenthsRpm, motor.zdtAcceleration);
      if (!frames.isEmpty())
        logSpeedStatus(key + QStringLiteral("/tx"),
            QStringLiteral("前架 %1%2 / ID %3：TX 扩展帧 ID=0x%4 DATA=%5；速度 %6%，等待应答")
                .arg(axisName(axis)).arg(index + 1).arg(motor.motorId)
                .arg(static_cast<qulonglong>(frames[0].id), 0, 16)
                .arg(QString::fromLatin1(frames[0].data.toHex(' ').toUpper()))
                .arg(percent));
      const int ticket = ++nextSpeedTicket_;
      zdtSpeedTickets_.insert(key, ticket);
      const quint64 session = zdtSession_;
      QTimer::singleShot(700, this, [this, key, context, ticket, session] {
        if (session != zdtSession_ || zdtSpeedTickets_.value(key) != ticket) return;
        zdtSpeedTickets_.remove(key);
        AppLogger::warning(QStringLiteral("CLAMP.ZDT"),
            QStringLiteral("event=speed_ack_timeout %1").arg(context));
        emit statusChanged(QStringLiteral("前架 %1：速度帧已写入但电机未应答，不能确认已运行")
            .arg(context));
      });
    }
    return sent;
  }
  if (motor.communicationMode == ClampCommunicationMode::MwdCan) {
    const auto id = static_cast<std::uint8_t>(motor.motorId);
    if (percent == 0) {
      const auto stopFrame = MwdCanProtocol::simple(id, MwdCanProtocol::kMotorStop);
      const bool stopped = sendCanFrame(
          motor, stopFrame.id,
          QByteArray(reinterpret_cast<const char*>(stopFrame.data.data()), 8), false,
          context + QStringLiteral(" protocol=MWD_CAN command=stop"));
      const auto holdSpeedFrame = MwdCanProtocol::speedCommand(id, 0.0);
      const bool holdSpeed = sendCanFrame(
          motor, holdSpeedFrame.id,
          QByteArray(reinterpret_cast<const char*>(holdSpeedFrame.data.data()), 8), false,
          context + QStringLiteral(" protocol=MWD_CAN command=hold_speed_zero"));
      const bool locked = setMwdBrake(motor, false, axis, index);
      return stopped && holdSpeed && locked;
    }
    // 0x88 不在官方命令表里（只回显），夹爪的抱闸由 0x77 释放、0x78 锁死负责。
    if (!setMwdBrake(motor, true, axis, index)) return false;
    const auto speedFrame = MwdCanProtocol::speedCommand(id, mwdCanSpeedDps);
    const bool sent = sendCanFrame(
        motor, speedFrame.id,
        QByteArray(reinterpret_cast<const char*>(speedFrame.data.data()), 8), false,
        context + QStringLiteral(" protocol=MWD_CAN command=speed"));
    if (!sent) {
      AppLogger::warning(QStringLiteral("CLAMP.MWD"),
          QStringLiteral("event=motion_failed %1 protocol=MWD_CAN action=brake_lock_recovery")
              .arg(context));
      const auto stopFrame = MwdCanProtocol::simple(id, MwdCanProtocol::kMotorStop);
      sendCanFrame(
          motor, stopFrame.id,
          QByteArray(reinterpret_cast<const char*>(stopFrame.data.data()), 8),
          false, context + QStringLiteral(" protocol=MWD_CAN command=stop_recovery"));
      setMwdBrake(motor, false, axis, index);
    }
    return sent;
  }
  QByteArray data(8, '\0');
  data[0] = char(0x23);
  data[1] = char(0xFF);
  data[2] = char(0x60);
  qToLittleEndian<qint32>(commandSpeed, reinterpret_cast<uchar*>(data.data() + 4));
  return sendCanFrame(motor, 0x600U + static_cast<std::uint32_t>(motor.motorId), data,
                      false, context + QStringLiteral(" command=sdo_speed"));
}

void ClampMotorController::setMotorSpeed(int axis, int index, int percent) {
  if (QThread::currentThread() != thread()) {
    QMetaObject::invokeMethod(
        this, [this, axis, index, percent] {
          setMotorSpeed(axis, index, percent);
        },
        Qt::QueuedConnection);
    return;
  }
  if (axis < 0 || axis >= 3 || index < 0 || index >= settings_.clampMotors[axis].size())
    return;
  percent = qBound(-100, percent, 100);
  if (percent == 0) { stopMotor(axis, index); return; }
  const auto& motor = settings_.clampMotors[axis][index];
  const QString context = motorContext(motor, axis, index);
  const int key = slot(axis, index);
  moveTargets_.remove(key);
  moveDeadlines_.remove(key);
  if ((motor.upperLimitEnabled || motor.lowerLimitEnabled) &&
      isMotorCommandAllowed(axis, index)) {
    if (!supportsPosition(motor)) {
      emit statusChanged(QStringLiteral("%1：该协议不支持位置读取，限位无法生效").arg(context));
    } else if (!positions_.contains(key)) {
      // Never move toward an unknown position while limits are configured.
      pendingSpeedPercent_.insert(key, percent);
      requestPosition(axis, index);
      if (!pollTimer_->isActive()) pollTimer_->start();
      // 位置反馈可能永远不来：超时后放弃这条指令并在界面说明，
      // 否则命令会一直挂着、每 50 ms 轮询一次，操作端看着就是“没反应”。
      const int ticket = ++nextSpeedTicket_;
      pendingSpeedTickets_.insert(key, ticket);
      QTimer::singleShot(kPositionWaitTimeoutMs, this,
                         [this, key, ticket, context] {
        if (pendingSpeedTickets_.value(key) != ticket) return;
        pendingSpeedTickets_.remove(key);
        if (!pendingSpeedPercent_.remove(key)) return;
        AppLogger::warning(QStringLiteral("CLAMP.POSITION"),
            QStringLiteral("event=speed_position_timeout %1 timeout_ms=%2")
                .arg(context).arg(kPositionWaitTimeoutMs));
        emit statusChanged(
            QStringLiteral("%1：限位已启用但读不到当前位置，速度指令未下发")
                .arg(context));
      });
      return;
    } else {
      const int blocked = limitBlockedDirection(motor, axis, index, percent);
      if (blocked != 0) {
        AppLogger::warning(QStringLiteral("CLAMP.LIMIT"),
            QStringLiteral("event=limit_block %1 slider_percent=%2 direction=%3 "
                           "position=%4 upper=%5@%6 lower=%7@%8")
                .arg(context).arg(percent)
                .arg(blocked > 0 ? QStringLiteral("upper")
                                 : QStringLiteral("lower"))
                .arg(positions_.value(key), 0, 'f', 2)
                .arg(motor.upperLimitEnabled ? 1 : 0)
                .arg(motor.upperLimit, 0, 'f', 2)
                .arg(motor.lowerLimitEnabled ? 1 : 0)
                .arg(motor.lowerLimit, 0, 'f', 2));
        pendingSpeedPercent_.remove(key);
        pendingSpeedTickets_.remove(key);
        movingPercent_.remove(key);
        // 上一档速度可能仍在执行，必须显式停住，否则电机继续朝限位方向走。
        sendMotorCommand(motor, 0, axis, index);
        emit limitReached(axis, index, blocked > 0);
        emit statusChanged(QStringLiteral("%1：已到%2限位，电机已停止")
            .arg(context, blocked > 0 ? QStringLiteral("上")
                                      : QStringLiteral("下")));
        return;
      }
    }
  }
  pendingSpeedPercent_.remove(key);
  AppLogger::write(QStringLiteral("CLAMP.MOTOR"),
      QStringLiteral("event=slider_change %1 slider_percent=%2")
          .arg(context).arg(percent));
  if (!isMotorCommandAllowed(axis, index)) {
    AppLogger::warning(QStringLiteral("CLAMP.MOTOR"),
        QStringLiteral("event=command_rejected %1 reason=not_connected")
            .arg(context));
    emit statusChanged(QStringLiteral("前架 %1%2 未连接，请检查该电机后重新连接")
        .arg(axisName(axis)).arg(index + 1));
    return;
  }
  const QString error = settings_.clampValidationError();
  if (!error.isEmpty()) {
    AppLogger::error(QStringLiteral("CLAMP.MOTOR"),
        QStringLiteral("event=command_rejected %1 reason=invalid_settings error=%2")
            .arg(context, error));
    emit statusChanged(error);
    return;
  }
  const bool opened = ensureOpen(motor);
  const QString label = QStringLiteral("%1%2 / ID %3 / %4")
      .arg(QString::fromLatin1(axis == 0 ? "X" : axis == 1 ? "Y" : "Z"))
      .arg(index + 1).arg(motor.motorId).arg(clampModeName(motor.communicationMode));
  if (!opened || !sendMotorCommand(motor, percent, axis, index)) {
    if (opened) sendMotorCommand(motor, 0, axis, index);
    AppLogger::error(QStringLiteral("CLAMP.MOTOR"),
        QStringLiteral("event=command_failed %1 slider_percent=%2")
            .arg(context).arg(percent));
    emit statusChanged(QStringLiteral("前架 %1 指令发送失败，请检查连接").arg(label));
    return;
  }
  AppLogger::write(QStringLiteral("CLAMP.MOTOR"),
      QStringLiteral("event=command_complete %1 slider_percent=%2")
          .arg(context).arg(percent));
  if (supportsPosition(motor) && (motor.upperLimitEnabled || motor.lowerLimitEnabled)) {
    movingPercent_.insert(key, percent);
    if (!pollTimer_->isActive()) pollTimer_->start();
  }
  const QString zdtKey = zdtMotorKey(motor, axis, index);
  if (motor.communicationMode == ClampCommunicationMode::ZdtCan) {
    if (zdtEnablePending_.contains(zdtKey))
      logSpeedStatus(zdtKey, QStringLiteral("前架 %1：等待使能确认，暂缓速度 %2%")
          .arg(label).arg(percent));
  } else {
    logSpeedStatus(zdtKey, QStringLiteral("前架 %1：速度 %2% 已写入接口，电机未验证")
        .arg(label).arg(percent));
  }
}

void ClampMotorController::stopMotor(int axis, int index) {
  if (QThread::currentThread() != thread()) {
    QMetaObject::invokeMethod(
        this, [this, axis, index] { stopMotor(axis, index); },
        Qt::QueuedConnection);
    return;
  }
  if (axis < 0 || axis >= 3 || index < 0 || index >= settings_.clampMotors[axis].size())
    return;
  const auto& motor = settings_.clampMotors[axis][index];
  movingPercent_.remove(slot(axis, index));
  pendingSpeedPercent_.remove(slot(axis, index));
  pendingSpeedTickets_.remove(slot(axis, index));
  moveTargets_.remove(slot(axis, index));
  moveDeadlines_.remove(slot(axis, index));
  auto* port = ports_.value(portKey(motor.serialPort), nullptr);
  auto* adapter = candlePorts_.value(portKey(motor.serialPort), nullptr);
  auto* pcan = pcanPorts_.value(portKey(motor.serialPort), nullptr);
  // Stopping never opens an unconnected port or enables a motor.
  if (!((port && port->isOpen()) || (adapter && adapter->isOpen()) ||
        (pcan && pcan->isOpen()))) return;
  const QString label = QStringLiteral("前架 %1%2 / ID %3")
      .arg(axisName(axis)).arg(index + 1).arg(motor.motorId);
  if (!sendMotorCommand(motor, 0, axis, index))
    emit statusChanged(label + QStringLiteral("：停止指令写入失败"));
  else if (motor.communicationMode == ClampCommunicationMode::MwdRs485 ||
           motor.communicationMode == ClampCommunicationMode::MwdCan)
  emit statusChanged(label + QStringLiteral("：停止指令已写入，已发送抱闸锁定指令，等待反馈"));
  else
    emit statusChanged(label + (motor.communicationMode == ClampCommunicationMode::ZdtCan
        ? QStringLiteral("：TX FE 98 00 6B；停止帧已写入，等待电机应答")
        : QStringLiteral("：停止指令已写入接口，电机未验证")));
}

void ClampMotorController::move(int axis, int direction) { move(axis, direction, 100); }
void ClampMotorController::move(int axis, int direction, int speedPercent) {
  if (QThread::currentThread() != thread()) {
    QMetaObject::invokeMethod(
        this, [this, axis, direction, speedPercent] {
          move(axis, direction, speedPercent);
        },
        Qt::QueuedConnection);
    return;
  }
  setSpeed(axis, direction * qBound(0, speedPercent, 100));
}
void ClampMotorController::setSpeed(int axis, int percent) {
  if (QThread::currentThread() != thread()) {
    QMetaObject::invokeMethod(
        this, [this, axis, percent] { setSpeed(axis, percent); },
        Qt::QueuedConnection);
    return;
  }
  if (axis < 0 || axis >= 3) return;
  for (int index = 0; index < settings_.clampMotors[axis].size(); ++index)
    setMotorSpeed(axis, index, percent);
}
void ClampMotorController::stop() {
  if (QThread::currentThread() != thread()) {
    QMetaObject::invokeMethod(this, [this] { stop(); },
                              Qt::QueuedConnection);
    return;
  }
  for (int axis = 0; axis < 3; ++axis)
    for (int index = 0; index < settings_.clampMotors[axis].size(); ++index)
      stopMotor(axis, index);
  emit controlsResetRequested();
}
void ClampMotorController::clearAlarms() {
  if (QThread::currentThread() != thread()) {
    QMetaObject::invokeMethod(this, [this] { clearAlarms(); },
                              Qt::QueuedConnection);
    return;
  }
  int cleared = 0;
  int failed = 0;
  for (int axis = 0; axis < 3; ++axis) {
    for (int index = 0; index < settings_.clampMotors[axis].size(); ++index) {
      const auto& motor = settings_.clampMotors[axis][index];
      const QString context = motorContext(motor, axis, index);
      QString command;
      bool ok = false;
      switch (motor.communicationMode) {
        case ClampCommunicationMode::MwdCan: {
          // V2.35 的 0x9B：清除电机错误标志（电机状态未恢复正常时清不掉）。
          const auto id = static_cast<std::uint8_t>(motor.motorId);
          const auto frame =
              MwdCanProtocol::simple(id, MwdCanProtocol::kClearError);
          command = QStringLiteral("protocol=MWD_CAN command=clear_error_9B");
          ok = sendCanFrame(
              motor, frame.id,
              QByteArray(reinterpret_cast<const char*>(frame.data.data()), 8), false,
              context + QLatin1Char(' ') + command);
          break;
        }
        case ClampCommunicationMode::MwdRs485: {
          // MWD V5.0 Modbus：没有独立清错寄存器，写 6006=0 停机清运行态后重新抱闸。
          auto* port = ports_.value(portKey(motor.serialPort), nullptr);
          command = QStringLiteral(
              "protocol=MWD_RS485 command=stop register=6006 value=0");
          ok = port != nullptr && port->isOpen() &&
               sendMwdModbusFrame(
                   port,
                   MwdModbusProtocol::stopCommand(
                       static_cast<std::uint8_t>(motor.motorId)),
                   context + QLatin1Char(' ') + command);
          const QString key = zdtMotorKey(motor, axis, index);
          mwdBrakeReleased_.remove(key);
          mwdBrakeConfirmed_.remove(key);
          mwdBrakeQueryTickets_.remove(key);
          break;
        }
        case ClampCommunicationMode::ZdtCan: {
          // ZDT：0x0E 0x52 6B 解除堵转/过热/过流保护；同时复位本地缓存的使能/速度状态，
          // 下一次给速度重新走 F3 使能协商。CAN 单帧可能丢，这里补发并等 0x0E 应答。
          const QString key = zdtMotorKey(motor, axis, index);
          zdtRequestedPercent_.remove(key);
          zdtSpeedTickets_.remove(key);
          zdtEnablePending_.remove(key);
          zdtEnabledMotors_.remove(key);
          zdtReleaseTickets_.remove(key);
          command = QStringLiteral("protocol=ZDT command=release_stall_0E");
          const auto frames = ZdtCanProtocol::releaseStallCommand(motor.motorId);
          ok = !frames.isEmpty();
          for (const auto& frame : frames) {
            if (!sendCanFrame(motor, frame.id, frame.data, true,
                              context + QLatin1Char(' ') + command)) {
              ok = false;
            }
          }
          if (ok) {
            const int ticket = ++nextSpeedTicket_;
            const quint64 session = zdtSession_;
            zdtReleaseTickets_.insert(key, ticket);
            for (int attempt = 1; attempt <= 2; ++attempt) {
              const QString retryCommand =
                  command + QStringLiteral("_retry%1").arg(attempt);
              QTimer::singleShot(attempt * 160, this,
                  [this, motor, key, ticket, session, context, retryCommand] {
                if (session != zdtSession_ ||
                    zdtReleaseTickets_.value(key) != ticket) return;
                const auto retryFrames =
                    ZdtCanProtocol::releaseStallCommand(motor.motorId);
                for (const auto& frame : retryFrames) {
                  sendCanFrame(motor, frame.id, frame.data, true,
                               context + QLatin1Char(' ') + retryCommand);
                }
              });
            }
            const QString displayLabel = QStringLiteral("前架 %1%2 / ID %3")
                                             .arg(axisName(axis)).arg(index + 1).arg(motor.motorId);
            QTimer::singleShot(700, this, [this, key, ticket, session, context, displayLabel] {
              if (session != zdtSession_ ||
                  zdtReleaseTickets_.value(key) != ticket) return;
              zdtReleaseTickets_.remove(key);
              AppLogger::warning(QStringLiteral("CLAMP.ZDT"),
                  QStringLiteral("event=release_stall_timeout %1").arg(context));
              emit statusChanged(displayLabel + QStringLiteral("：解除堵转保护指令 3 次均无应答；检查驱动板供电、CAN 与固件"));
            });
          }
          break;
        }
        default: {
          // TT CANopen（CiA 402）：控制字 0x6040 写 0x0080 = bit7 故障复位。
          const auto id = static_cast<std::uint8_t>(motor.motorId);
          QByteArray data(8, '\0');
          data[0] = char(0x2B);
          data[1] = char(0x40);
          data[2] = char(0x60);
          qToLittleEndian<quint16>(0x0080,
                                   reinterpret_cast<uchar*>(data.data() + 4));
          command = QStringLiteral(
              "protocol=TT_CANOPEN command=fault_reset register=6040 value=0080");
          ok = sendCanFrame(motor, 0x600U + static_cast<std::uint32_t>(id), data,
                            false, context + QLatin1Char(' ') + command);
          break;
        }
      }
      if (ok) {
        ++cleared;
      } else {
        ++failed;
      }
      AppLogger::write(
          QStringLiteral("CLAMP.ALARM"),
          QStringLiteral("event=clear_alarm %1 %2 result=%3")
              .arg(context, command,
                   ok ? QStringLiteral("TX_OK") : QStringLiteral("FAILED")));
    }
  }
  AppLogger::write(
      QStringLiteral("CLAMP.ALARM"),
      QStringLiteral("event=clear_alarm_summary cleared=%1 failed=%2")
          .arg(cleared)
          .arg(failed));
  emit statusChanged(QStringLiteral("前架电机清错：成功 %1 台，失败 %2 台")
                         .arg(cleared)
                         .arg(failed));
}

void ClampMotorController::stopX(){setSpeed(0, 0);}
void ClampMotorController::stopY(){setSpeed(1, 0);}
void ClampMotorController::stopZ(){setSpeed(2, 0);}
void ClampMotorController::setXSpeed(int percent){setSpeed(0, percent);}
void ClampMotorController::setYSpeed(int percent){setSpeed(1, percent);}
void ClampMotorController::setZSpeed(int percent){setSpeed(2, percent);}
void ClampMotorController::moveXPositive(){move(0,1);} void ClampMotorController::moveXNegative(){move(0,-1);}
void ClampMotorController::moveYPositive(){move(1,1);} void ClampMotorController::moveYNegative(){move(1,-1);}
void ClampMotorController::moveZPositive(){move(2,1);} void ClampMotorController::moveZNegative(){move(2,-1);}

void ClampMotorController::requestPosition(int axis, int index) {
  if (QThread::currentThread() != thread()) {
    QMetaObject::invokeMethod(
        this, [this, axis, index] { requestPosition(axis, index); },
        Qt::QueuedConnection);
    return;
  }
  if (axis < 0 || axis >= 3 || index < 0 || index >= settings_.clampMotors[axis].size())
    return;
  const auto& motor = settings_.clampMotors[axis][index];
  if (!isMotorCommandAllowed(axis, index)) {
    // 未连接时以前是静默 return：上位机只看到“没有位置反馈”。
    AppLogger::warning(QStringLiteral("CLAMP.POSITION"),
        QStringLiteral("event=read_position_rejected %1 reason=not_connected")
            .arg(motorContext(motor, axis, index)));
    emit statusChanged(QStringLiteral("前架 %1%2 未连接，无法读取位置")
        .arg(axisName(axis)).arg(index + 1));
    return;
  }
  if (!ensureOpen(motor)) {
    AppLogger::error(QStringLiteral("CLAMP.POSITION"),
        QStringLiteral("event=read_position_rejected %1 reason=port_open_failed")
            .arg(motorContext(motor, axis, index)));
    emit statusChanged(QStringLiteral("前架电机端口未打开，读取位置失败"));
    return;
  }
  const QString context = motorContext(motor, axis, index);
  if (!sendPositionQuery(motor, axis, index, context)) {
    AppLogger::error(QStringLiteral("CLAMP.POSITION"),
        QStringLiteral("event=read_position_failed %1").arg(context));
    return;
  }
  // 位置应答经常丢首帧：同一查询补发 4 次，收到应答立即停止；
  // 全部无应答时明确写一条日志，避免上位机只看到“没有反馈”。
  const int key = slot(axis, index);
  const int ticket = ++nextPositionQueryTicket_;
  positionQueryTickets_.insert(key, ticket);
  const quint64 session = zdtSession_;
  for (int attempt = 1; attempt <= 4; ++attempt) {
    QTimer::singleShot(attempt * 150, this,
        [this, motor, key, ticket, session, context, attempt] {
          if (session != zdtSession_ || positionQueryTickets_.value(key) != ticket) return;
          sendPositionQuery(motor, key / 1000, key % 1000, context,
                            QStringLiteral("_retry%1").arg(attempt));
        });
  }
  QTimer::singleShot(900, this, [this, key, ticket, context] {
    if (positionQueryTickets_.value(key) != ticket) return;
    positionQueryTickets_.remove(key);
    AppLogger::warning(QStringLiteral("CLAMP.POSITION"),
        QStringLiteral("event=read_position_no_feedback %1 retries=4").arg(context));
    emit statusChanged(QStringLiteral("读取位置无反馈：检查前架电机 CAN 接线、ID 与波特率"));
  });
}

bool ClampMotorController::sendPositionQuery(const ClampMotorSettings& motor,
                                             int axis, int index,
                                             const QString& context,
                                             const QString& suffix) {
  Q_UNUSED(axis);
  Q_UNUSED(index);
  if (motor.communicationMode == ClampCommunicationMode::MwdCan) {
    QByteArray data(8, char(0));
    data[0] = char(MwdCanProtocol::kReadMultiTurnAngle);
    return sendCanFrame(motor, MwdCanProtocol::kCommandIdBase +
                            static_cast<std::uint32_t>(motor.motorId),
                        data, false,
                        context + QStringLiteral(" command=read_position%1").arg(suffix));
  }
  if (motor.communicationMode == ClampCommunicationMode::ZdtCan) {
    const auto frames = ZdtCanProtocol::packetize(motor.motorId, QByteArray::fromHex("366B"));
    bool sent = !frames.isEmpty();
    for (const auto& frame : frames)
      sent = sendCanFrame(motor, frame.id, frame.data, true,
                          context + QStringLiteral(" protocol=ZDT command=read_position%1")
                                       .arg(suffix)) && sent;
    return sent;
  }
  return false;
}

int ClampMotorController::limitBlockedDirection(const ClampMotorSettings& motor,
                                                int axis, int index,
                                                int percent) const {
  const int key = slot(axis, index);
  if (percent == 0 || !positions_.contains(key)) return 0;
  if (!motor.upperLimitEnabled && !motor.lowerLimitEnabled) return 0;
  // Speed commands are scaled by motor.sign; the reported angle is raw.
  const int rawDirection = (percent * motor.sign) > 0 ? 1 : -1;
  const double position = positions_.value(key);
  // Use a 1° tolerance so motors can move away from the limit without being blocked.
  // Both limits form an allowed interval; if only one exists, block that direction.
  if (motor.upperLimitEnabled && motor.lowerLimitEnabled) {
    const double minLimit = std::min(motor.upperLimit, motor.lowerLimit);
    const double maxLimit = std::max(motor.upperLimit, motor.lowerLimit);
    if (rawDirection > 0 && position >= maxLimit - 1.0) return 1;
    if (rawDirection < 0 && position <= minLimit + 1.0) return -1;
  } else {
    if (motor.upperLimitEnabled && rawDirection > 0 && position >= motor.upperLimit - 1.0) return 1;
    if (motor.lowerLimitEnabled && rawDirection < 0 && position <= motor.lowerLimit + 1.0) return -1;
  }
  return 0;
}

void ClampMotorController::handlePosition(int axis, int index, double degrees) {
  if (axis < 0 || axis >= 3 || index < 0 || index >= settings_.clampMotors[axis].size())
    return;
  const int key = slot(axis, index);
  {
    QMutexLocker positionLock(&positionMutex_);
    positions_.insert(key, degrees);
  }
  positionQueryTickets_.remove(key);
  emit positionReceived(axis, index, degrees);
  const auto& motor = settings_.clampMotors[axis][index];
  if (pendingSpeedPercent_.contains(key)) {
    pendingSpeedTickets_.remove(key);
    setMotorSpeed(axis, index, pendingSpeedPercent_.take(key));
    return;
  }
  if (movingPercent_.contains(key)) {
    const int blocked = limitBlockedDirection(motor, axis, index, movingPercent_.value(key));
    if (blocked != 0) {
      stopMotor(axis, index);
      emit limitReached(axis, index, blocked > 0);
      emit statusChanged(QStringLiteral("%1：已到%2限位，电机已停止")
          .arg(motorContext(motor, axis, index),
               blocked > 0 ? QStringLiteral("上") : QStringLiteral("下")));
    }
  }
  if (moveTargets_.contains(key)) {
    const double target = moveTargets_.value(key);
    const bool timedOut = QDateTime::currentMSecsSinceEpoch() > moveDeadlines_.value(key);
    if (qAbs(degrees - target) <= 0.5 || timedOut) {
      moveTargets_.remove(key);
      moveDeadlines_.remove(key);
      if (motor.communicationMode == ClampCommunicationMode::MwdCan)
        setMwdBrake(motor, false, axis, index);
      emit statusChanged(timedOut
          ? QStringLiteral("%1：定位超时，当前 %2°，目标 %3°")
                .arg(motorContext(motor, axis, index))
                .arg(degrees, 0, 'f', 2).arg(target, 0, 'f', 2)
          : QStringLiteral("%1：已到达目标位置 %2°")
                .arg(motorContext(motor, axis, index)).arg(degrees, 0, 'f', 2));
    }
  }
}

void ClampMotorController::pollPositions() {
  if (!connectionEnabled_ ||
      (movingPercent_.isEmpty() && pendingSpeedPercent_.isEmpty() && moveTargets_.isEmpty())) {
    pollTimer_->stop();
    return;
  }
  QSet<int> keys;
  for (auto it = movingPercent_.cbegin(); it != movingPercent_.cend(); ++it) keys.insert(it.key());
  for (auto it = pendingSpeedPercent_.cbegin(); it != pendingSpeedPercent_.cend(); ++it)
    keys.insert(it.key());
  for (auto it = moveTargets_.cbegin(); it != moveTargets_.cend(); ++it) keys.insert(it.key());
  for (const int key : keys) requestPosition(key / 1000, key % 1000);
}

void ClampMotorController::pollZdtStall() {
  if (!connectionEnabled_) {
    zdtSpeedActive_.clear();
    if (zdtStallTimer_) zdtStallTimer_->stop();
    return;
  }
  bool anyMotion = false;
  for (int axis = 0; axis < 3; ++axis) {
    for (int index = 0; index < settings_.clampMotors[axis].size(); ++index) {
      const auto& motor = settings_.clampMotors[axis][index];
      if (motor.communicationMode != ClampCommunicationMode::ZdtCan) continue;
      const QString key = zdtMotorKey(motor, axis, index);
      if (!zdtSpeedActive_.contains(key) &&
          !moveTargets_.contains(slot(axis, index))) continue;
      anyMotion = true;
      const QString context = motorContext(motor, axis, index);
      // 3A 6B：读取电机状态标志（bit2 Cgi_TF 堵转标志 / bit3 Cgp_TF 堵转保护）。
      const auto frames =
          ZdtCanProtocol::packetize(motor.motorId, QByteArray::fromHex("3A6B"));
      for (const auto& frame : frames)
        sendCanFrame(motor, frame.id, frame.data, true,
                     context + QStringLiteral(" protocol=ZDT command=read_status"));
    }
  }
  if (!anyMotion) {
    zdtSpeedActive_.clear();
    if (zdtStallTimer_) zdtStallTimer_->stop();
  }
}

void ClampMotorController::moveToPosition(int axis, int index, double targetDegrees) {
  if (QThread::currentThread() != thread()) {
    QMetaObject::invokeMethod(
        this, [this, axis, index, targetDegrees] {
          moveToPosition(axis, index, targetDegrees);
        },
        Qt::QueuedConnection);
    return;
  }
  if (axis < 0 || axis >= 3 || index < 0 || index >= settings_.clampMotors[axis].size())
    return;
  const auto& motor = settings_.clampMotors[axis][index];
  const QString context = motorContext(motor, axis, index);
  if (!isMotorCommandAllowed(axis, index)) {
    AppLogger::warning(QStringLiteral("CLAMP.POSITION"),
        QStringLiteral("event=move_to_position_rejected %1 reason=not_connected")
            .arg(context));
    emit statusChanged(QStringLiteral("前架 %1%2 未连接，无法移动到目标位置")
        .arg(axisName(axis)).arg(index + 1));
    return;
  }
  if (!supportsPosition(motor)) {
    emit statusChanged(QStringLiteral("%1：%2 暂不支持位置控制，请使用 MWD CAN 或 ZDT CAN")
        .arg(context, clampModeName(motor.communicationMode)));
    return;
  }
  // Check if target is outside the allowed limit interval.
  if (motor.upperLimitEnabled && motor.lowerLimitEnabled) {
    const double minLimit = std::min(motor.upperLimit, motor.lowerLimit);
    const double maxLimit = std::max(motor.upperLimit, motor.lowerLimit);
    if (targetDegrees < minLimit || targetDegrees > maxLimit) {
      emit statusChanged(QStringLiteral("%1：目标 %2° 超出限位范围 [%3°, %4°]，已取消")
          .arg(context).arg(targetDegrees, 0, 'f', 2)
          .arg(minLimit, 0, 'f', 2).arg(maxLimit, 0, 'f', 2));
      return;
    }
  } else if (motor.upperLimitEnabled && targetDegrees > motor.upperLimit) {
    emit statusChanged(QStringLiteral("%1：目标 %2° 超过上限位 %3°，已取消")
        .arg(context).arg(targetDegrees, 0, 'f', 2).arg(motor.upperLimit, 0, 'f', 2));
    return;
  } else if (motor.lowerLimitEnabled && targetDegrees < motor.lowerLimit) {
    emit statusChanged(QStringLiteral("%1：目标 %2° 低于下限位 %3°，已取消")
        .arg(context).arg(targetDegrees, 0, 'f', 2).arg(motor.lowerLimit, 0, 'f', 2));
    return;
  }
  if (!ensureOpen(motor)) {
    emit statusChanged(QStringLiteral("%1：端口打开失败").arg(context));
    return;
  }
  movingPercent_.remove(slot(axis, index));
  pendingSpeedPercent_.remove(slot(axis, index));
  if (motor.communicationMode == ClampCommunicationMode::MwdCan) {
    if (!setMwdBrake(motor, true, axis, index)) {
      emit statusChanged(QStringLiteral("%1：抱闸释放失败，未发送定位").arg(context));
      return;
    }
    // Give the brake time to release before the position loop starts.
    const quint64 session = zdtSession_;
    QTimer::singleShot(80, this, [this, axis, index, targetDegrees, session] {
      if (session == zdtSession_) sendPositionCommand(axis, index, targetDegrees);
    });
    return;
  }
  const QString key = zdtMotorKey(motor, axis, index);
  if (!zdtEnabledMotors_.contains(key)) {
    for (const auto& frame : ZdtCanProtocol::enableCommand(motor.motorId))
      sendCanFrame(motor, frame.id, frame.data, true,
                   context + QStringLiteral(" protocol=ZDT command=enable_for_position"));
    const quint64 session = zdtSession_;
    QTimer::singleShot(80, this, [this, axis, index, targetDegrees, session] {
      if (session == zdtSession_) sendPositionCommand(axis, index, targetDegrees);
    });
    return;
  }
  sendPositionCommand(axis, index, targetDegrees);
}

void ClampMotorController::sendPositionCommand(int axis, int index, double targetDegrees) {
  if (axis < 0 || axis >= 3 || index < 0 ||
      index >= settings_.clampMotors[axis].size())
    return;
  if (!isMotorCommandAllowed(axis, index)) return;
  const auto& motor = settings_.clampMotors[axis][index];
  const QString context = motorContext(motor, axis, index);
  bool sent = false;
  if (motor.communicationMode == ClampCommunicationMode::MwdCan) {
    // 0xA4: maxSpeed uint16 dps in DATA[2..3], angle int32 0.01 deg in DATA[4..7].
    const auto target = static_cast<std::int32_t>(std::llround(targetDegrees * 100.0));
    const std::uint16_t maxSpeed = 360;
    QByteArray data(8, char(0));
    data[0] = char(MwdCanProtocol::kMultiTurnPosition);
    data[2] = char(maxSpeed & 0xFF);
    data[3] = char((maxSpeed >> 8) & 0xFF);
    for (int byte = 0; byte < 4; ++byte)
      data[4 + byte] = char((static_cast<std::uint32_t>(target) >> (8 * byte)) & 0xFF);
    sent = sendCanFrame(motor, MwdCanProtocol::kCommandIdBase +
                            static_cast<std::uint32_t>(motor.motorId),
                        data, false, context + QStringLiteral(" command=move_to_position"));
  } else if (motor.communicationMode == ClampCommunicationMode::ZdtCan) {
    // FD absolute position, big-endian fields, direction byte carries the sign.
    const bool negative = targetDegrees < 0;
    const double magnitude = qAbs(targetDegrees);
    const auto appendWord = [](QByteArray& out, quint32 value) {
      out.append(char((value >> 8) & 0xFF));
      out.append(char(value & 0xFF));
    };
    const auto appendLong = [](QByteArray& out, quint32 value) {
      for (int shift = 24; shift >= 0; shift -= 8) out.append(char((value >> shift) & 0xFF));
    };
    QByteArray cmd;
    cmd.append(char(0xFD));
    cmd.append(char(negative ? 0x01 : 0x00));
    if (motor.zdtFirmware == ZdtFirmware::X) {
      const quint32 accel = quint32(qBound(1, motor.zdtAcceleration, 65535));
      appendWord(cmd, accel);
      appendWord(cmd, accel);
      appendWord(cmd, quint32(qBound(1, motor.maximumSpeedRpm * 10, 30000)));
      appendLong(cmd, quint32(std::llround(magnitude * 10.0)));
    } else {
      appendWord(cmd, quint32(qBound(1, motor.maximumSpeedRpm, 3000)));
      cmd.append(char(qBound(0, motor.zdtAcceleration, 255)));
      appendLong(cmd, quint32(std::llround(magnitude * 3200.0 / 360.0)));
    }
    cmd.append(char(0x01));  // Absolute to coordinate zero.
    cmd.append(char(0x00));  // Execute immediately.
    cmd.append(char(0x6B));
    const auto frames = ZdtCanProtocol::packetize(motor.motorId, cmd);
    sent = !frames.isEmpty();
    for (const auto& frame : frames)
      sent = sendCanFrame(motor, frame.id, frame.data, true,
                          context + QStringLiteral(" protocol=ZDT command=move_to_position")) && sent;
  }
  if (!sent) {
    emit statusChanged(QStringLiteral("%1：定位指令发送失败").arg(context));
    return;
  }
  const int key = slot(axis, index);
  moveTargets_.insert(key, targetDegrees);
  moveDeadlines_.insert(key, QDateTime::currentMSecsSinceEpoch() + 30000);
  if (motor.communicationMode == ClampCommunicationMode::ZdtCan &&
      zdtStallTimer_ && !zdtStallTimer_->isActive())
    zdtStallTimer_->start();
  if (!pollTimer_->isActive()) pollTimer_->start();
  emit statusChanged(QStringLiteral("%1：定位到 %2°").arg(context).arg(targetDegrees, 0, 'f', 2));
}
} // namespace crawling
