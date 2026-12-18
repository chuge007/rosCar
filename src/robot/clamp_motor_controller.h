#pragma once

#include "drive_settings.h"

#include <QHash>
#include <QMutex>
#include <QMutexLocker>
#include <QObject>
#include <QSerialPort>
#include <QSet>
#include <QTimer>
#include <cstdint>

namespace crawling {

class CandleCanAdapter;
class PcanCanAdapter;

class ClampMotorController final : public QObject {
  Q_OBJECT
 public:
  explicit ClampMotorController(QObject* parent = nullptr);
  ~ClampMotorController() override;
  void setSettings(const DriveSettings& settings);
  DriveSettings settings() const;
 public slots:
  void connectDevice();
  void disconnectDevice();
  void setMotorSpeed(int axis, int index, int percent);
  void stopMotor(int axis, int index);
  void moveXPositive(); void moveXNegative();
  void moveYPositive(); void moveYNegative();
  void moveZPositive(); void moveZNegative();
  void setXSpeed(int percent); void setYSpeed(int percent); void setZSpeed(int percent);
  void stopX(); void stopY(); void stopZ();
  void stop();
  // 按每台已配置电机自己的协议发送清错/复位指令：
  // MWD-CAN 0x80 系统复位、MWD-RS485 停机、ZDT 0x0E 解除堵转、TT CANopen 0x6040 故障复位。
  void clearAlarms();
  void requestPosition(int axis, int index);
  void moveToPosition(int axis, int index, double targetDegrees);
 public:
  bool hasPosition(int axis, int index) const {
    QMutexLocker lock(&positionMutex_);
    return positions_.contains(slot(axis, index));
  }
  double lastPosition(int axis, int index) const {
    QMutexLocker lock(&positionMutex_);
    return positions_.value(slot(axis, index));
  }
  static bool supportsPosition(const ClampMotorSettings& motor) {
    return motor.communicationMode == ClampCommunicationMode::MwdCan ||
           motor.communicationMode == ClampCommunicationMode::ZdtCan;
  }
 signals:
  void settingsChanged();
  void controlsResetRequested();
  void connectionChanged(bool connected, const QString& message);
  void motorConnectionChanged(int axis, int index, bool connected);
  void statusChanged(const QString& message);
  void positionReceived(int axis, int index, double degrees);
  void limitReached(int axis, int index, bool upper);
 private:
  void move(int axis, int direction);
  void move(int axis, int direction, int speedPercent);
  void setSpeed(int axis, int percent);
  // error 非空时写回底层失败原因，供连接状态显示具体电机与原因；旧调用可不传。
  bool ensureOpen(const ClampMotorSettings& motor, QString* error = nullptr);
  QByteArray encodeFrame(std::uint32_t id, const QByteArray& data,
                         bool extended = false) const;
  bool sendCanFrame(const ClampMotorSettings& motor, std::uint32_t id,
                    const QByteArray& data,
                    bool extended = false,
                    const QString& context = {});
  bool sendMwdModbusFrame(QSerialPort* port, const QByteArray& frame,
                          const QString& context = {});
  bool sendMwdModbusSpeed(QSerialPort* port, int motorId, int speed,
                          const QString& context = {});
  bool setMwdBrake(const ClampMotorSettings& motor, bool release,
                   int axis, int index);
  bool sendMotorCommand(const ClampMotorSettings& motor, int percent,
                        int axis = -1, int index = -1);
  QString motorContext(const ClampMotorSettings& motor, int axis,
                       int index) const;
  QString zdtMotorKey(const ClampMotorSettings& motor, int axis,
                      int index) const;
  void onCanFrame(const QString& port, std::uint32_t id,
                  const QByteArray& data, bool extended);
  void logSpeedStatus(const QString& key, const QString& message);
  void closePorts();
  static int slot(int axis, int index) { return axis * 1000 + index; }
  bool isMotorCommandAllowed(int axis, int index) const;
  void setMotorConnectionState(int axis, int index, bool connected);
  void resetMotorConnectionStates();
  QHash<int, bool> motorConnectionState_;
  int limitBlockedDirection(const ClampMotorSettings& motor, int axis, int index,
                            int percent) const;
  void handlePosition(int axis, int index, double degrees);
  bool sendPositionQuery(const ClampMotorSettings& motor, int axis, int index,
                         const QString& context, const QString& suffix = {});
  void pollPositions();
  // ZDT 速度模式运行中轮询状态字，检测到卡阻趋势/堵转保护时自动停机，
  // 赶在驱动板锁存 Clogging Protect 前处理，用户无需清错即可继续运动。
  void pollZdtStall();
  void sendPositionCommand(int axis, int index, double targetDegrees);
  QHash<int, double> positions_;
  QHash<int, int> positionQueryTickets_;
  QHash<int, int> movingPercent_;
  QHash<int, int> pendingSpeedPercent_;
  // 等待位置反馈后再下发的速度指令凭据：用于超时放弃，
  // 避免位置反馈不来时每 50 ms 一直轮询、指令永远挂着。
  QHash<int, int> pendingSpeedTickets_;
  QHash<int, double> moveTargets_;
  QHash<int, qint64> moveDeadlines_;
  QTimer* pollTimer_ = nullptr;
  QTimer* zdtStallTimer_ = nullptr;
  QHash<QString, QSerialPort*> ports_;
  QHash<QString, CandleCanAdapter*> candlePorts_;
  QHash<QString, PcanCanAdapter*> pcanPorts_;
  QSet<QString> zdtEnabledMotors_;
  QSet<QString> zdtEnablePending_;
  QSet<QString> zdtProbePending_;
  QHash<QString, int> zdtRequestedPercent_;
  QHash<QString, int> zdtSpeedTickets_;
  // 解除堵转保护（0x0E 0x52 6B）的待应答凭据：收到 0x0E 应答或重发超时后清除。
  QHash<QString, int> zdtReleaseTickets_;
  // 当前处于 ZDT 速度模式运动中的电机 key，用于卡阻轮询与自动停机。
  QSet<QString> zdtSpeedActive_;
  QHash<QString, bool> mwdBrakeReleased_;
  QHash<QString, bool> mwdBrakeConfirmed_;
  QHash<QString, int> mwdBrakeQueryTickets_;
  QHash<QString, qint64> speedLogTime_;
  quint64 zdtSession_ = 0;
  int nextSpeedTicket_ = 0;
  int nextMwdBrakeQueryTicket_ = 0;
  int nextPositionQueryTicket_ = 0;
  mutable QMutex settingsMutex_;
  mutable QMutex positionMutex_;
  DriveSettings settings_;
  bool connectionEnabled_ = true;
};
} // namespace crawling
