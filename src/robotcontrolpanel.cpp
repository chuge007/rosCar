#include "robotcontrolpanel.h"

#include "robot_profile_view.h"
#include "robot_app_logger.h"
#include "paramsliderfield.h"
#include "profile_weld_detector.h"
#include "robot_sensor_controller.h"
#include "robot_usb_camera_controller.h"
#include "clamp_motor_controller.h"
#include "clamp_motor_widgets.h"
#include "touchslider.h"
#include "remote_channel_reader.h"
#include "remote_input_mapper.h"
#include "remote_platform.h"
#include "synchronized_drive_controller.h"
#include "services/robot_json_codec.h"
#include "services/workbench_data_codec.h"

#include <QCheckBox>
#include <QComboBox>
#include <QCoreApplication>
#include <QFrame>
#include <QDateTime>
#include <QDesktopServices>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonValue>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QEvent>
#include <QFormLayout>
#include <QGuiApplication>
#include <QMetaObject>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QList>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPixmap>
#include <QProgressBar>
#include <QPushButton>
#include <QScrollArea>
#include <QScreen>
#include <QSerialPortInfo>
#include <QSettings>
#include <QShowEvent>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QStackedLayout>
#include <QStackedWidget>
#include <QSlider>
#include <QSpinBox>
#include <QStyle>
#include <QTabBar>
#include <QTabWidget>
#include <QThread>
#include <QUrl>
#include <QTimer>
#include <QTouchEvent>
#include <QVBoxLayout>
#include <QVariant>
#include <QResizeEvent>

#include <algorithm>
#include <array>
#include <cmath>

namespace {

constexpr double kMillimetersPerMeter = 1000.0;
constexpr double kDegreesPerRadian = 57.29577951308232;
constexpr double kRadiansPerDegree = 0.017453292519943295;
// 一键返回：低于 1 mm 视为没有有效纠偏里程；停到 3 mm 内即认为回到出发点；
// 超时或遥测断档时主动停车，不让底盘无限倒退。
constexpr double kReturnMinTravelM = 0.001;
constexpr qint64 kReturnTimeoutMs = 60000;
constexpr qint64 kReturnTelemetryTimeoutMs = 3000;

QPushButton *actionButton(const QString &text, const char *kind = "secondary")
{
    auto *button = new QPushButton(text);
    button->setProperty("kind", kind);
    button->setMinimumHeight(40);
    return button;
}

QLabel *metricLabel(QWidget *parent)
{
    auto *label = new QLabel(QStringLiteral("--"), parent);
    label->setObjectName(QStringLiteral("robotMetric"));
    label->setWordWrap(true);
    label->setTextInteractionFlags(Qt::TextSelectableByMouse);
    return label;
}

// 运行中会被异步状态文本更新的标签：固定两行高度，长文案换行时
// 不会把所在分组撑高、把下面其他配置组顶下去。
void makeStableStatusLabel(QLabel *label)
{
    if (!label)
        return;
    label->ensurePolished();
    label->setWordWrap(true);
    label->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    label->setFixedHeight(label->fontMetrics().lineSpacing() * 2 + 4);
}

QDoubleSpinBox *makeDouble(double minimum, double maximum, double step,
                           int decimals, QWidget *parent = nullptr)
{
    auto *box = new QDoubleSpinBox(parent);
    box->setRange(minimum, maximum);
    box->setSingleStep(step);
    box->setDecimals(decimals);
    return box;
}

// 统一改成滑轨拖动后，原来覆盖在数值框上的提示会挡住滑轨，改为滑轨下方的说明行。
QWidget *wrapWithHint(QDoubleSpinBox *box, const QString &hint)
{
    const QString range = QStringLiteral("%1~%2")
                              .arg(box->minimum(), 0, 'f', box->decimals())
                              .arg(box->maximum(), 0, 'f', box->decimals());
    return pa1664::ui::paramSliderField(
        box, QStringLiteral("范围 %1；%2").arg(range, hint));
}

void populateBaudRates(QComboBox *box)
{
    for (int baud : {115200, 500000, 1000000, 1500000, 2500000})
        box->addItem(QString::number(baud), baud);
}

void populateCombo(QComboBox *box, std::initializer_list<int> values)
{
    for (int value : values)
        box->addItem(QString::number(value), value);
}

void setComboValue(QComboBox *box, const QVariant &value)
{
    const int index = box->findData(value);
    if (index >= 0)
        box->setCurrentIndex(index);
}

void setComboText(QComboBox *box, const QString &value)
{
    if (!box || value.isEmpty())
        return;
    int index = box->findData(value);
    if (index < 0) {
        box->addItem(value, value);
        index = box->count() - 1;
    }
    box->setCurrentIndex(index);
}

struct HostPortOption
{
    QString id;
    QString label;
    QString description;
    QString kind;
};

QList<HostPortOption> hostPortsFromJson(const QJsonObject &data)
{
    QList<HostPortOption> result;
    const QJsonArray values = data.value(QStringLiteral("ports")).toArray();
    for (const QJsonValue &value : values) {
        const QJsonObject object = value.toObject();
        HostPortOption port;
        port.id = object.value(QStringLiteral("id")).toString().trimmed();
        port.label = object.value(QStringLiteral("label")).toString().trimmed();
        port.description =
            object.value(QStringLiteral("description")).toString().trimmed();
        port.kind = object.value(QStringLiteral("kind")).toString().trimmed();
        if (port.id.isEmpty())
            continue;
        if (port.label.isEmpty())
            port.label = port.id;
        if (port.kind != QStringLiteral("serial") &&
            port.kind != QStringLiteral("can"))
            continue;
        result.append(port);
    }
    return result;
}

void populateHostPortCombo(QComboBox *box, const QList<HostPortOption> &ports,
                           bool includeCan, const QString &selected,
                           const QString &configured)
{
    if (!box)
        return;
    QSignalBlocker blocker(box);
    box->clear();
    for (const HostPortOption &port : ports) {
        if (port.kind != QStringLiteral("serial") &&
            !(includeCan && port.kind == QStringLiteral("can")))
            continue;
        const int index = box->count();
        box->addItem(port.label, port.id);
        if (!port.description.isEmpty())
            box->setItemData(index, port.description, Qt::ToolTipRole);
    }
    const QString desired = selected.trimmed().isEmpty() ? configured : selected;
    if (!desired.trimmed().isEmpty())
        setComboText(box, desired.trimmed());
    else
        box->setCurrentIndex(-1);
}

void applyHostPortsToClampSettings(const QJsonObject &data,
                                   crawling::ClampMotorSettingsWidget *settings)
{
    if (!settings)
        return;
    QStringList ids;
    QStringList labels;
    QStringList tooltips;
    for (const HostPortOption &port : hostPortsFromJson(data)) {
        ids.append(port.id);
        labels.append(port.label);
        tooltips.append(port.description);
    }
    settings->setAvailablePorts(ids, labels, tooltips);
}

} // namespace

double RobotControlPanel::ParameterSlider::number() const
{
    return slider ? static_cast<double>(slider->value()) / scale : 0.0;
}

void RobotControlPanel::ParameterSlider::setNumber(double value)
{
    if (!slider)
        return;
    const int position = static_cast<int>(std::lround(value * scale));
    const QSignalBlocker blocker(slider);
    slider->setValue(std::clamp(position, slider->minimum(), slider->maximum()));
    refreshValueText();
}

void RobotControlPanel::ParameterSlider::refreshValueText()
{
    if (valueLabel)
        valueLabel->setText(QString::number(number(), 'f', decimals));
}

QWidget *RobotControlPanel::createParameterSlider(QWidget *parent,
                                                  ParameterSlider *param,
                                                  const QString &title,
                                                  const QString &hint,
                                                  int minimum, int maximum,
                                                  int decimals, double scale)
{
    auto *container = new QWidget(parent);
    auto *layout = new QVBoxLayout(container);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(2);

    auto *titleRow = new QHBoxLayout;
    titleRow->setContentsMargins(0, 0, 0, 0);
    titleRow->setSpacing(6);
    auto *titleLabel = new QLabel(title, container);
    titleLabel->setObjectName(QStringLiteral("robotParamTitle"));
    auto *valueLabel = new QLabel(container);
    valueLabel->setObjectName(QStringLiteral("robotParamValue"));
    valueLabel->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    valueLabel->setMinimumWidth(52);
    titleRow->addWidget(titleLabel, 1);
    titleRow->addWidget(valueLabel);
    layout->addLayout(titleRow);

    auto *slider = new pa1664::ui::TouchSlider(Qt::Horizontal, container);
    slider->setObjectName(QStringLiteral("robotParamSlider"));
    slider->setRange(minimum, maximum);
    slider->setPageStep(std::max(1, (maximum - minimum) / 10));
    slider->setMinimumHeight(38);
    slider->setMaximumHeight(38);
    layout->addWidget(slider);

    const QString range = QStringLiteral("范围 %1~%2；%3")
                              .arg(minimum / scale, 0, 'f', decimals)
                              .arg(maximum / scale, 0, 'f', decimals)
                              .arg(hint);
    auto *hintLabel = new QLabel(range, container);
    hintLabel->setObjectName(QStringLiteral("robotParamHint"));
    hintLabel->setWordWrap(true);
    layout->addWidget(hintLabel);

    param->slider = slider;
    param->valueLabel = valueLabel;
    param->scale = scale;
    param->decimals = decimals;
    QObject::connect(slider, &QSlider::valueChanged, container,
                     [param](int) { param->refreshValueText(); });
    param->refreshValueText();
    return container;
}

RobotControlPanel::RobotControlPanel(QWidget *parent)
    : RobotControlPanel(nullptr, nullptr, parent)
{
}

RobotControlPanel::RobotControlPanel(crawling::ClampMotorController *clampController,
                                     QWidget *parent)
    : RobotControlPanel(clampController, nullptr, parent)
{
}

RobotControlPanel::RobotControlPanel(
    crawling::ClampMotorController *clampController,
    pa1664::remote::RemoteWorkbenchSession *remoteSession,
    QWidget *parent)
    : QWidget(parent), m_remoteSession(remoteSession),
      m_clampController(clampController)
{
    qRegisterMetaType<crawling::DriveSettings>("crawling::DriveSettings");
    qRegisterMetaType<crawling::DriveState>("crawling::DriveState");
    qRegisterMetaType<crawling::DriveTelemetry>("crawling::DriveTelemetry");
    qRegisterMetaType<crawling::ImuSample>("crawling::ImuSample");
    qRegisterMetaType<QVector<QVector3D>>("QVector<QVector3D>");
    qRegisterMetaType<crawling::LaserGapDetection>(
        "crawling::LaserGapDetection");
    qRegisterMetaType<crawling::LaserCorrectionSettings>(
        "crawling::LaserCorrectionSettings");
    qRegisterMetaType<crawling::LaserCorrectionStatus>(
        "crawling::LaserCorrectionStatus");

    if (!m_clampController && !m_remoteSession)
        m_clampController = new crawling::ClampMotorController(this);
    if (m_clampController) {
        connect(m_clampController,
                &crawling::ClampMotorController::connectionChanged,
                this, &RobotControlPanel::updateClampConnection,
                Qt::QueuedConnection);
        connect(m_clampController,
                &crawling::ClampMotorController::statusChanged,
                this, &RobotControlPanel::updateClampStatus,
                Qt::QueuedConnection);
    }

    buildUi();
    loadSettings();
    refreshPorts();
    setupRemoteInput();

    if (m_remoteSession) {
        m_clampSettings->setRemoteMode(true);
        m_clampControls->setRemoteMode(true);
        m_clampSettings->setSettings(m_settings.clampMotors);
        for (int axis = 0; axis < 3; ++axis) {
            m_clampSettings->setSyncEnabled(
                axis, m_settings.clampMotorSyncEnabled[axis]);
        }
        m_clampControls->setRemoteSettings(m_settings.clampMotors,
                                           m_settings.clampMotorSyncEnabled);
        connect(m_clampSettings,
                &crawling::ClampMotorSettingsWidget::positionRequested, this,
                [this](int axis, int index) {
                    m_remoteSession->request(
                        QStringLiteral("robot.clamp.requestPosition"),
                        QJsonObject{{QStringLiteral("axis"), axis},
                                    {QStringLiteral("index"), index}});
                });
        connect(m_clampSettings,
                &crawling::ClampMotorSettingsWidget::limitsChanged, this,
                [this] { saveClampSettings(); });
        connect(m_clampControls,
                &crawling::ClampMotorControlWidget::motorSpeedRequested, this,
                [this](int axis, int index, int percent) {
                    m_remoteSession->request(
                        QStringLiteral("robot.clamp.setMotorSpeed"),
                        QJsonObject{{QStringLiteral("axis"), axis},
                                    {QStringLiteral("index"), index},
                                    {QStringLiteral("percent"), percent}});
                });
        connect(m_clampControls,
                &crawling::ClampMotorControlWidget::stopRequested, this, [this] {
                    m_remoteSession->request(QStringLiteral("robot.clamp.stop"));
                });
    }

    if (m_remoteSession) {
        m_remoteLinkReady = m_remoteSession->isReady();
        connect(m_remoteSession,
                &pa1664::remote::RemoteWorkbenchSession::stateChanged, this,
                &RobotControlPanel::onRemoteStateChanged);
        connect(m_remoteSession,
                &pa1664::remote::RemoteWorkbenchSession::responseReceived, this,
                &RobotControlPanel::onRemoteResponseReceived);
        connect(m_remoteSession,
                &pa1664::remote::RemoteWorkbenchSession::eventReceived, this,
                &RobotControlPanel::onRemoteEventReceived);
        connect(m_remoteSession,
                &pa1664::remote::RemoteWorkbenchSession::telemetryReceived, this,
                &RobotControlPanel::onRemoteTelemetry);
        connect(m_remoteSession,
                &pa1664::remote::RemoteWorkbenchSession::mediaMessageReceived,
                this, &RobotControlPanel::onRemoteMediaReceived);
        connect(m_remoteSession,
                &pa1664::remote::RemoteWorkbenchSession::protocolError, this,
                [this](const QString &detail) {
                    appendLog(QStringLiteral("远程协议错误：%1").arg(detail));
                });
        updateConnection(
            false,
            m_remoteSession
                ? QStringLiteral("等待远程小车主机链路 %1:%2")
                      .arg(m_remoteSession->host())
                      .arg(m_remoteSession->controlPort())
                : QStringLiteral("等待远程小车主机链路"));
        appendLog(QStringLiteral("小车控制已切换为远程模式：本机不创建底盘、IMU、激光和相机硬件线程"));
    } else {
        m_driveThread = new QThread(this);
    m_controller = new crawling::SynchronizedDriveController;
    m_controller->moveToThread(m_driveThread);
    connect(m_driveThread, &QThread::started, m_controller,
            &crawling::SynchronizedDriveController::startControlLoop);
    connect(m_driveThread, &QThread::finished, m_controller, &QObject::deleteLater);
    connect(m_controller, &crawling::SynchronizedDriveController::telemetryChanged,
            this, &RobotControlPanel::updateTelemetry, Qt::QueuedConnection);
    connect(m_controller, &crawling::SynchronizedDriveController::stateChanged,
            this, &RobotControlPanel::updateState, Qt::QueuedConnection);
    connect(m_controller, &crawling::SynchronizedDriveController::connectionChanged,
            this, &RobotControlPanel::updateConnection, Qt::QueuedConnection);
    connect(m_controller, &crawling::SynchronizedDriveController::logMessage,
            this, &RobotControlPanel::appendLog, Qt::QueuedConnection);
    m_driveThread->start(QThread::HighPriority);

    m_sensorThread = new QThread(this);
    m_sensorController = new crawling::RobotSensorController;
    m_sensorController->moveToThread(m_sensorThread);
    connect(m_sensorThread, &QThread::finished, m_sensorController, &QObject::deleteLater);
    connect(m_sensorController, &crawling::RobotSensorController::imuSampleChanged,
            this, &RobotControlPanel::updateImu, Qt::QueuedConnection);
    connect(m_sensorController, &crawling::RobotSensorController::imuConnectionChanged,
            this, &RobotControlPanel::updateImuConnection, Qt::QueuedConnection);
    connect(m_sensorController, &crawling::RobotSensorController::deviceDetectionChanged,
            this, &RobotControlPanel::updateSensorDetection, Qt::QueuedConnection);
    connect(m_sensorController, &crawling::RobotSensorController::cameraDevicesChanged,
            this, &RobotControlPanel::updateLaserDevices, Qt::QueuedConnection);
    connect(m_sensorController, &crawling::RobotSensorController::cameraConnectionChanged,
            this, &RobotControlPanel::updateLaserConnection, Qt::QueuedConnection);
    connect(m_sensorController, &crawling::RobotSensorController::cameraFrameChanged,
            this, &RobotControlPanel::updateLaserFrame, Qt::QueuedConnection);
    connect(m_sensorController,
            &crawling::RobotSensorController::cameraProfileModeChanged,
            this, [this](bool active) {
                if (m_laserView && active && m_correctionStatus)
                    m_correctionStatus->setText(QStringLiteral("SDK X/Z 轮廓流已切换"));
            }, Qt::QueuedConnection);
    connect(m_sensorController, &crawling::RobotSensorController::logMessage,
            this, &RobotControlPanel::appendLog, Qt::QueuedConnection);
    m_sensorThread->start();

    m_correctionThread = new QThread(this);
    m_correctionController = new crawling::LaserCorrectionController;
    if (m_profileDetectionMode) {
        m_correctionController->setProfileDetectionMode(
            static_cast<crawling::ProfileDetectionMode>(
                m_profileDetectionMode->currentData().toInt()));
    }
    m_correctionController->setProfileTuning(m_profileWeldTuning);
    m_correctionController->setProfileTemplates(m_profileTemplates);
    if (m_laserInputTimeout) {
        m_correctionController->setProfileInputTimeout(m_laserInputTimeout->value());
        m_laserView->setInputTimeoutMs(m_laserInputTimeout->value());
        connect(m_laserInputTimeout, QOverload<int>::of(&QSpinBox::valueChanged),
                m_correctionController,
                &crawling::LaserCorrectionController::setProfileInputTimeout,
                Qt::QueuedConnection);
    }
    connect(m_correctionController,
            &crawling::LaserCorrectionController::profileInputTimeoutChanged,
            m_laserView, &RobotProfileView::setInputTimeoutMs, Qt::QueuedConnection);
    m_correctionController->moveToThread(m_correctionThread);
    connect(m_correctionThread, &QThread::finished, m_correctionController,
            &QObject::deleteLater);
    m_profileDetectionLogThread = new QThread(this);
    m_profileDetectionLogWriter = new crawling::ProfileDetectionLogWriter;
    m_profileDetectionLogWriter->moveToThread(m_profileDetectionLogThread);
    connect(m_profileDetectionLogThread, &QThread::finished,
            m_profileDetectionLogWriter, &QObject::deleteLater);
    connect(m_correctionController,
            &crawling::LaserCorrectionController::profileDetectionTraceBatch,
            m_profileDetectionLogWriter,
            &crawling::ProfileDetectionLogWriter::appendBatch,
            Qt::QueuedConnection);
    connect(m_correctionController,
            &crawling::LaserCorrectionController::profileDiagnosticBatch,
            m_profileDetectionLogWriter,
            &crawling::ProfileDetectionLogWriter::appendDiagnosticBatch,
            Qt::QueuedConnection);
    m_profileDetectionLogThread->start(QThread::LowPriority);
    QMetaObject::invokeMethod(
        m_correctionController, "setProfileDetectionTraceEnabled",
        Qt::QueuedConnection, Q_ARG(bool, false));
    connect(m_sensorController,
            &crawling::RobotSensorController::correctionProfileFrameReady,
            m_correctionController,
            &crawling::LaserCorrectionController::submitProfileFrame,
            Qt::DirectConnection);
    connect(m_controller, &crawling::SynchronizedDriveController::telemetryChanged,
            m_correctionController,
            &crawling::LaserCorrectionController::processDriveTelemetry,
            Qt::QueuedConnection);
    connect(m_sensorController,
            &crawling::RobotSensorController::correctionProfilePrepared,
            this, [this](bool ready) {
                if (!m_autoCorrectionStartPending)
                    return;
                crawling::AppLogger::write(
                    QStringLiteral("CORRECTION.START"),
                    QStringLiteral(
                        "event=profile_prepare_complete ready=%1 pending=%2 executable=%3")
                        .arg(ready ? 1 : 0)
                        .arg(m_autoCorrectionStartPending ? 1 : 0)
                        .arg(QCoreApplication::applicationFilePath()));
                if (ready) {
                    m_autoCorrectionStartPending = false;
                    QMetaObject::invokeMethod(
                        m_correctionController, "setEnabled", Qt::QueuedConnection,
                        Q_ARG(bool, true));
                    if (m_autoCorrectionPaused)
                        QMetaObject::invokeMethod(
                            m_correctionController, "setPaused", Qt::QueuedConnection,
                            Q_ARG(bool, true));
                    appendLog(QStringLiteral("激光轮廓流已就绪，自动纠偏已启动"));
                } else {
                    m_autoCorrectionStartPending = false;
                    m_autoCorrectionActive = false;
                    setAutoCorrectionPaused(false);
                    finishProfileDetectionLogSession(
                        QStringLiteral("profile_prepare_failed"));
                    m_autoCorrectionStart->setEnabled(true);
                    m_autoCorrectionStop->setEnabled(false);
                    appendLog(QStringLiteral("激光轮廓流准备失败，自动纠偏未启动"));
                    m_correctionStatus->setText(QStringLiteral("启动失败：轮廓流准备失败"));
                }
            }, Qt::QueuedConnection);
    connect(m_correctionController,
            &crawling::LaserCorrectionController::profileObservationReady,
            this, [this](const QVector<QVector3D> &points,
                         const crawling::LaserGapDetection &detection,
                         quint32 frameNumber, qint64 receivedAtEpochMs) {
                if (m_laserView)
                    m_laserView->setProfileObservation(
                        points, detection, frameNumber, receivedAtEpochMs);
            }, Qt::QueuedConnection);
    connect(m_correctionController, &crawling::LaserCorrectionController::commandChanged,
            m_controller, &crawling::SynchronizedDriveController::setCorrectionCommand,
            Qt::QueuedConnection);
    connect(m_correctionController, &crawling::LaserCorrectionController::statusChanged,
            this, &RobotControlPanel::updateCorrectionStatus, Qt::QueuedConnection);
    connect(m_correctionController, &crawling::LaserCorrectionController::trackingPhaseStarted,
            this, &RobotControlPanel::autoCorrectionTrackingStarted, Qt::QueuedConnection);
    connect(m_correctionController, &crawling::LaserCorrectionController::logMessage,
            this, &RobotControlPanel::appendLog, Qt::QueuedConnection);
    connect(m_correctionController,
            &crawling::LaserCorrectionController::diagnosticLogMessage,
            this, [](const QString &message) {
                crawling::AppLogger::write(QStringLiteral("CORRECTION.RAW_IMAGE"),
                                           message);
            }, Qt::QueuedConnection);
    m_trajectoryThread = new QThread(this);
    m_trajectoryWriter = new crawling::LaserTrajectoryWriter;
    m_trajectoryWriter->moveToThread(m_trajectoryThread);
    connect(m_trajectoryThread, &QThread::finished, m_trajectoryWriter,
            &QObject::deleteLater);
    connect(m_correctionController,
            &crawling::LaserCorrectionController::trajectorySessionRequested,
            m_trajectoryWriter, &crawling::LaserTrajectoryWriter::beginSession,
            Qt::QueuedConnection);
    connect(m_correctionController,
            &crawling::LaserCorrectionController::trajectorySegmentReady,
            m_trajectoryWriter, &crawling::LaserTrajectoryWriter::saveSegment,
            Qt::QueuedConnection);
    connect(m_correctionController,
            &crawling::LaserCorrectionController::rawFrameReady,
            m_trajectoryWriter, &crawling::LaserTrajectoryWriter::saveRawFrame,
            Qt::QueuedConnection);
    connect(m_trajectoryWriter, &crawling::LaserTrajectoryWriter::sessionStarted,
            m_correctionController,
            &crawling::LaserCorrectionController::trajectorySessionStarted,
            Qt::QueuedConnection);
    connect(m_trajectoryWriter, &crawling::LaserTrajectoryWriter::imageSaved,
            m_correctionController,
            &crawling::LaserCorrectionController::trajectoryImageSaved,
            Qt::QueuedConnection);
    connect(m_trajectoryWriter, &crawling::LaserTrajectoryWriter::saveFailed,
            m_correctionController,
            &crawling::LaserCorrectionController::trajectorySaveFailed,
            Qt::QueuedConnection);
    connect(m_trajectoryWriter, &crawling::LaserTrajectoryWriter::rawFrameSaved,
            m_correctionController,
            &crawling::LaserCorrectionController::rawFrameSaved,
            Qt::QueuedConnection);
    m_correctionThread->start(QThread::HighPriority);
    m_trajectoryThread->start(QThread::LowPriority);

    m_usbCameraController = new crawling::RobotUsbCameraController;
    m_usbCameraThread = new QThread(this);
    m_usbCameraController->moveToThread(m_usbCameraThread);
    connect(m_usbCameraThread, &QThread::finished, m_usbCameraController,
            &QObject::deleteLater);
    connect(m_usbCameraController, &crawling::RobotUsbCameraController::devicesChanged,
            this, &RobotControlPanel::updateUsbDevices, Qt::QueuedConnection);
    connect(m_usbCameraController, &crawling::RobotUsbCameraController::connectionChanged,
            this, &RobotControlPanel::updateUsbConnection, Qt::QueuedConnection);
    connect(m_usbCameraController, &crawling::RobotUsbCameraController::frameChanged,
            this, &RobotControlPanel::setUsbCameraImage, Qt::QueuedConnection);
    connect(m_usbCameraController, &crawling::RobotUsbCameraController::logMessage,
            this, &RobotControlPanel::appendLog, Qt::QueuedConnection);
    m_usbCameraThread->start(QThread::LowPriority);
    }

    m_commandTimer = new QTimer(this);
    m_commandTimer->setInterval(80);
    connect(m_commandTimer, &QTimer::timeout, this, &RobotControlPanel::sendMotionCommand);
    m_commandTimer->start();

    // Qt 6 不再投递 QEvent::ApplicationDeactivate，退到后台（平板切走、锁屏、
    // Alt+Tab）只能通过 applicationStateChanged 感知。平板触摸一旦被系统抢走就
    // 收不到按键 release，而 80 ms 心跳会把“正在运动”一直重发，所以这里补上。
    if (auto *guiApp = qobject_cast<QGuiApplication *>(QCoreApplication::instance())) {
        connect(guiApp, &QGuiApplication::applicationStateChanged, this,
                [this](Qt::ApplicationState state) {
                    if (state != Qt::ApplicationActive)
                        releaseAllJog(QStringLiteral("application_inactive"));
                });
    }

    m_mediaDrainTimer = new QTimer(this);
    m_mediaDrainTimer->setInterval(30);
    connect(m_mediaDrainTimer, &QTimer::timeout, this,
            &RobotControlPanel::drainPendingMedia);
    m_mediaDrainTimer->start();

    // A media frame that arrives while the preview tab is hidden is cached but
    // never painted: displayUsbCameraImage() returns on !isVisible(). Re-apply
    // the cached frame on a 100 ms clock so switching back to the tab (or the
    // tab becoming visible) always shows the current picture immediately.
    m_cameraRepaintTimer = new QTimer(this);
    m_cameraRepaintTimer->setInterval(100);
    connect(m_cameraRepaintTimer, &QTimer::timeout, this, [this] {
        for (int slot = 0; slot < crawling::kUsbCameraChannelCount; ++slot) {
            QLabel* view = m_usbViews[slot];
            if (!view || !view->isVisible() || m_usbImages[slot].isNull())
                continue;
            applyUsbPreviewPixmap(slot, m_usbImages[slot]);
            view->update();
            ++m_mediaRepaints[slot];
        }
    });
    m_cameraRepaintTimer->start();

    QTimer::singleShot(0, this, [this] {
        if (m_remoteSession) return;
        if (m_autoConnectCheck && m_autoConnectCheck->isChecked()) {
            connectConfiguredDevices();
            return;
        }
        // Clamp controls are used independently of the chassis connection.
        // Keep their configured adapters available after startup even when the
        // optional "connect all" preference is disabled.
        bool anyAutoConnect = false;
        for (int slot = 0; slot < crawling::kUsbCameraChannelCount; ++slot) {
            if (m_usbCameraUi[slot].autoConnect && m_usbCameraUi[slot].autoConnect->isChecked()) {
                anyAutoConnect = true;
                break;
            }
        }
        if (anyAutoConnect) {
            appendLog(QStringLiteral("启动自动连接 USB 摄像头：已配置的网络地址或设备"));
            connectConfiguredUsbCamera();
        }
        appendLog(QStringLiteral("启动自动连接前架电机：已配置的接口"));
        connectConfiguredClampMotor();
    });
}

void RobotControlPanel::applyRemotePeripheralSnapshot(
    const QJsonObject &snapshot)
{
    QJsonObject settingsJson = snapshot.value(QStringLiteral("settings")).toObject();
    if (settingsJson.isEmpty() && snapshot.contains(QStringLiteral("iniBase64")))
        settingsJson = snapshot;
    if (!settingsJson.isEmpty()) {
        crawling::DriveSettings remote = m_settings;
        QString error;
        if (pa1664::remote::driveSettingsFromJson(settingsJson, &remote, &error)) {
            logGeometryOverride(QStringLiteral("robot.clamp.settingsChanged/外设快照"),
                                m_settings, remote);
            m_settings = remote;
            settingsToUi(m_settings);
            saveSettings();
            if (m_clampSettings) {
                m_clampSettings->setSettings(m_settings.clampMotors);
                for (int axis = 0; axis < 3; ++axis) {
                    m_clampSettings->setSyncEnabled(
                        axis, m_settings.clampMotorSyncEnabled[axis]);
                }
            }
            if (m_clampControls) {
                m_clampControls->setRemoteSettings(
                    m_settings.clampMotors,
                    m_settings.clampMotorSyncEnabled);
            }
        } else if (!error.isEmpty()) {
            appendLog(QStringLiteral("远程外设配置解析失败：%1").arg(error));
        }
    }

    if (snapshot.contains(QStringLiteral("imuConnected"))) {
        const bool connected =
            snapshot.value(QStringLiteral("imuConnected")).toBool(false);
        updateImuConnection(connected, connected ? QStringLiteral("IMU 已连接")
                                                 : QStringLiteral("IMU 未连接"));
    }
    if (snapshot.contains(QStringLiteral("laserConnected"))) {
        const bool connected =
            snapshot.value(QStringLiteral("laserConnected")).toBool(false);
        updateLaserConnection(connected,
                              connected ? QStringLiteral("激光相机已连接")
                                        : QStringLiteral("激光相机未连接"));
    }
    if (snapshot.contains(QStringLiteral("laserDevices"))) {
        QStringList devices;
        const QJsonArray laserDevices =
            snapshot.value(QStringLiteral("laserDevices")).toArray();
        for (const QJsonValue &value : laserDevices)
            devices.append(value.toString());
        updateLaserDevices(devices);
    }
    if (snapshot.contains(QStringLiteral("usbDevices"))) {
        QStringList devices;
        const QJsonArray usbDevices =
            snapshot.value(QStringLiteral("usbDevices")).toArray();
        for (const QJsonValue &value : usbDevices)
            devices.append(value.toString());
        updateUsbDevices(devices);
    }
    const QJsonArray usbConnected =
        snapshot.value(QStringLiteral("usbConnected")).toArray();
    for (int slot = 0; slot < crawling::kUsbCameraChannelCount; ++slot) {
        if (slot < usbConnected.size()) {
            updateUsbConnection(
                slot, usbConnected.at(slot).toBool(false),
                usbConnected.at(slot).toBool(false)
                    ? QStringLiteral("远程 USB 摄像头已连接")
                    : QStringLiteral("远程 USB 摄像头未连接"));
        }
    }
    if (snapshot.contains(QStringLiteral("clampConnected"))) {
        const bool connected =
            snapshot.value(QStringLiteral("clampConnected")).toBool(false);
        updateClampConnection(
            connected, snapshot.value(QStringLiteral("clampStatus")).toString(
                           connected ? QStringLiteral("前架电机已连接")
                                     : QStringLiteral("前架电机未连接")));
        if (m_clampControls)
            m_clampControls->setRemoteConnected(connected);
    }
    if (snapshot.contains(QStringLiteral("clampMotorConnected"))) {
        if (m_clampControls) {
            m_clampControls->clearMotorConnectedStates();
            const QJsonArray motors =
                snapshot.value(QStringLiteral("clampMotorConnected")).toArray();
            for (const QJsonValue &value : motors) {
                const QJsonObject motor = value.toObject();
                m_clampControls->setMotorConnectedState(
                    motor.value(QStringLiteral("axis")).toInt(-1),
                    motor.value(QStringLiteral("index")).toInt(-1),
                    motor.value(QStringLiteral("connected")).toBool(false));
            }
        }
    }
    const QJsonArray clampPositions =
        snapshot.value(QStringLiteral("clampPositions")).toArray();
    for (const QJsonValue &value : clampPositions) {
        const QJsonObject position = value.toObject();
        const int axis = position.value(QStringLiteral("axis")).toInt(-1);
        const int index = position.value(QStringLiteral("index")).toInt(-1);
        const double degrees =
            position.value(QStringLiteral("degrees")).toDouble(qQNaN());
        if (axis >= 0 && axis < 3 && index >= 0 && std::isfinite(degrees) &&
            m_clampSettings) {
            m_clampSettings->setPositionFeedback(axis, index, degrees);
        }
    }
    const QJsonObject correction =
        snapshot.value(QStringLiteral("correctionStatus")).toObject();
    if (!correction.isEmpty()) {
        crawling::LaserCorrectionStatus status;
        if (pa1664::remote::laserCorrectionStatusFromJson(
                correction, &status, nullptr)) {
            updateCorrectionStatus(status);
        }
    }
}

void RobotControlPanel::onRemoteStateChanged(
    pa1664::remote::WorkbenchConnectionState state, const QString &detail)
{
    const bool online =
        state == pa1664::remote::WorkbenchConnectionState::Online;
    m_remoteLinkReady = online;
    if (!online) {
        if (m_remoteSession) m_remoteSession->clearMotion();
        m_remoteAutoConnectAttempted = false;
        updateConnection(false, detail);
        if (m_state != crawling::DriveState::Disconnected)
            updateState(crawling::DriveState::Disconnected, detail);
        updateImuConnection(false, QStringLiteral("控制链路已断开"));
        updateLaserConnection(false, QStringLiteral("控制链路已断开"));
        for (int slot = 0; slot < crawling::kUsbCameraChannelCount; ++slot)
            updateUsbConnection(slot, false, QStringLiteral("控制链路已断开"));
        updateClampConnection(false, QStringLiteral("控制链路已断开"));
        if (m_clampControls)
            m_clampControls->setRemoteConnected(false);
        crawling::LaserCorrectionStatus stopped;
        stopped.active = false;
        stopped.paused = false;
        stopped.phase = QStringLiteral("stopped");
        stopped.reason = QStringLiteral("控制链路已断开");
        updateCorrectionStatus(stopped);
        appendLog(detail);
        return;
    }

    appendLog(QStringLiteral("远程主机已连接：%1").arg(detail));
    refreshPorts();
    if (m_remoteSession &&
        m_remoteSession->hasCapability(
            QString::fromLatin1(pa1664::remote::kCapabilityRobotControlV1))) {
        m_remoteSession->request(QStringLiteral("robot.snapshot"));
        if (m_remoteSession->hasCapability(
                QString::fromLatin1(pa1664::remote::kCapabilityRobotSensorsV1))) {
            m_remoteSession->request(
                QStringLiteral("robot.peripherals.snapshot"));
        }
    } else {
        appendLog(QStringLiteral("远程主机未声明机器人控制能力，控制功能已锁定"));
    }

    if (!m_remoteAutoConnectAttempted && m_autoConnectCheck &&
        m_autoConnectCheck->isChecked()) {
        m_remoteAutoConnectAttempted = true;
        QTimer::singleShot(250, this, [this] {
            if (m_remoteLinkReady) connectConfiguredDevices();
        });
    }
}

void RobotControlPanel::onRemoteResponseReceived(
    const QString &operation, quint64, bool ok, const QJsonObject &data,
    const QString &errorCode, const QString &errorText)
{
    // Config request/ack evidence: the operator must be able to see that the
    // host accepted a chassis or ultrasound parameter change, not only failures.
    // Log only the two commit points so the 8 ms parameter batching cannot
    // flood the panel.
    if (ok && (operation == QStringLiteral("robot.connect") ||
               operation == QStringLiteral("ultrasound.parameters.commit"))) {
        appendLog(QStringLiteral("配置回执 %1：已接受，返回字段=%2")
                      .arg(operation)
                      .arg(data.isEmpty() ? QStringLiteral("(none)")
                                          : data.keys().join(QLatin1Char(','))));
    }
    if (!ok) {
        appendLog(QStringLiteral("远程操作 %1 失败 [%2]：%3")
                      .arg(operation, errorCode, errorText));
        if (operation == QStringLiteral("robot.autoCorrection.start")) {
            crawling::LaserCorrectionStatus stopped;
            stopped.active = false;
            stopped.paused = false;
            stopped.phase = QStringLiteral("stopped");
            stopped.reason = errorText.isEmpty()
                ? QStringLiteral("小车主机拒绝启动自动纠偏")
                : errorText;
            updateCorrectionStatus(stopped);
        } else if (operation ==
                   QStringLiteral("robot.autoCorrection.returnStart")) {
            finishReturn(errorText.isEmpty()
                             ? QStringLiteral("小车主机拒绝一键返回")
                             : errorText,
                         false, false);
        } else if (operation == QStringLiteral("robot.autoCorrection.pause") ||
                   operation == QStringLiteral("robot.autoCorrection.stop") ||
                   operation == QStringLiteral("robot.autoCorrection.status")) {
            if (m_remoteSession)
                m_remoteSession->request(
                    QStringLiteral("robot.autoCorrection.status"));
        }
        if (operation.startsWith(QStringLiteral("robot.imu.")) &&
            m_imuConfigState) {
            m_imuConfigState->setText(errorText);
        } else if (operation.startsWith(QStringLiteral("robot.laser.")) &&
                   m_laserConfigState) {
            m_laserConfigState->setText(errorText);
        } else if (operation == QStringLiteral("robot.clamp.settings.update") ||
                   operation == QStringLiteral("robot.clamp.connect")) {
            if (m_clampConfigState) m_clampConfigState->setText(errorText);
            if (m_clampControls) m_clampControls->setEnabled(false);
        }
        if (operation == QStringLiteral("robot.connect"))
            updateConnection(false, errorText);
        return;
    }

    if (operation == QStringLiteral("robot.peripherals.serialPorts")) {
        const QList<HostPortOption> ports = hostPortsFromJson(data);
        const QString selectedLeft = m_leftPort->currentData().toString();
        const QString selectedRight = m_rightPort->currentData().toString();
        const QString selectedWheelCan = m_wheelCanPort->currentData().toString();
        const QString selectedImu = m_imuPort->currentData().toString();
        populateHostPortCombo(m_leftPort, ports, false, selectedLeft,
                              m_settings.leftMotorSerialPort);
        populateHostPortCombo(m_rightPort, ports, false, selectedRight,
                              m_settings.rightMotorSerialPort);
        populateHostPortCombo(m_wheelCanPort, ports, true, selectedWheelCan,
                              m_settings.wheelCanSerialPort);
        populateHostPortCombo(m_imuPort, ports, false, selectedImu,
                              m_settings.imuSerialPort);
        applyHostPortsToClampSettings(data, m_clampSettings);
        const QString pcanError =
            data.value(QStringLiteral("pcanError")).toString().trimmed();
        if (!pcanError.isEmpty())
            appendLog(QStringLiteral("小车主机 PCAN 枚举提示：%1").arg(pcanError));
        return;
    }

    if (operation == QStringLiteral("robot.snapshot") ||
        operation == QStringLiteral("robot.settings.get") ||
        operation == QStringLiteral("robot.settings.update")) {
        const QJsonObject snapshot = data.contains(QStringLiteral("settings"))
                                         ? data
                                         : data.value(QStringLiteral("snapshot")).toObject();
        const QJsonObject settingsJson =
            snapshot.value(QStringLiteral("settings")).toObject();
        crawling::DriveSettings remoteSettings = m_settings;
        QString settingsError;
        if (!settingsJson.isEmpty() &&
            pa1664::remote::driveSettingsFromJson(settingsJson, &remoteSettings,
                                                   &settingsError)) {
            logGeometryOverride(operation, m_settings, remoteSettings);
            m_settings = remoteSettings;
            settingsToUi(m_settings);
            saveSettings();
        } else if (!settingsError.isEmpty()) {
            appendLog(QStringLiteral("远程底盘配置解析失败：%1").arg(settingsError));
        }
        if (snapshot.contains(QStringLiteral("driveConnected"))) {
            updateConnection(snapshot.value(QStringLiteral("driveConnected")).toBool(),
                             QStringLiteral("已同步远程主机状态"));
        }
        return;
    }

    if (data.contains(QStringLiteral("imuConnected")) ||
        data.contains(QStringLiteral("laserConnected")) ||
        data.contains(QStringLiteral("usbConnected")) ||
        data.contains(QStringLiteral("clampConnected")) ||
        data.contains(QStringLiteral("correctionStatus"))) {
        applyRemotePeripheralSnapshot(data);
    }

    if (operation == QStringLiteral("robot.connect")) {
        appendLog(QStringLiteral("远程主机已接受底盘连接请求"));
        return;
    }
    if (operation == QStringLiteral("robot.disconnect")) {
        updateConnection(false, QStringLiteral("远程底盘已断开"));
        return;
    }
    if (operation == QStringLiteral("robot.enable")) {
        appendLog(QStringLiteral("远程主机已接受底盘使能请求"));
        return;
    }
    if (operation == QStringLiteral("robot.imu.connect")) {
        if (m_imuConfigState)
            m_imuConfigState->setText(QStringLiteral("正在请求主机连接 IMU"));
        return;
    }
    if (operation == QStringLiteral("robot.laser.connect")) {
        if (m_laserConfigState)
            m_laserConfigState->setText(QStringLiteral("正在请求主机连接激光相机"));
        return;
    }
    if (operation == QStringLiteral("robot.clamp.connect")) {
        if (m_clampConfigState)
            m_clampConfigState->setText(QStringLiteral("正在请求主机连接前架电机"));
        return;
    }
    if (operation == QStringLiteral("robot.clamp.settings.update")) {
        appendLog(QStringLiteral("远程前架配置已由主机保存"));
        return;
    }
    if (operation == QStringLiteral("robot.autoCorrection.start")) {
        m_autoCorrectionStartPending = true;
        m_autoCorrectionActive = false;
        if (m_autoCorrectionStart) m_autoCorrectionStart->setEnabled(false);
        if (m_autoCorrectionStop) m_autoCorrectionStop->setEnabled(true);
        if (m_correctionStatus)
            m_correctionStatus->setText(
                QStringLiteral("启动准备：主机正在准备激光轮廓流"));
        return;
    }
    if (operation == QStringLiteral("robot.autoCorrection.stop")) {
        crawling::LaserCorrectionStatus stopped;
        stopped.active = false;
        stopped.paused = false;
        stopped.phase = QStringLiteral("stopped");
        stopped.reason = QStringLiteral("操作员停止自动纠偏");
        updateCorrectionStatus(stopped);
        return;
    }
    if (operation == QStringLiteral("robot.emergencyStop") ||
        operation == QStringLiteral("robot.estop")) {
        appendLog(QStringLiteral("远程急停请求已送达并锁存"));
        return;
    }
}

void RobotControlPanel::onRemoteEventReceived(const QString &eventName,
                                              const QJsonObject &data)
{
    const auto applySnapshot = [this](const QJsonObject &snapshot,
                                      const QString &source) {
        const QJsonObject settingsJson =
            snapshot.value(QStringLiteral("settings")).toObject();
        crawling::DriveSettings remoteSettings = m_settings;
        QString error;
        if (!settingsJson.isEmpty() &&
            pa1664::remote::driveSettingsFromJson(settingsJson, &remoteSettings,
                                                   &error)) {
            logGeometryOverride(source, m_settings, remoteSettings);
            m_settings = remoteSettings;
            settingsToUi(m_settings);
            saveSettings();
        } else if (!error.isEmpty()) {
            appendLog(QStringLiteral("远程主机配置解析失败：%1").arg(error));
        }
        if (snapshot.contains(QStringLiteral("driveConnected"))) {
            updateConnection(snapshot.value(QStringLiteral("driveConnected")).toBool(),
                             QStringLiteral("远程主机状态已同步"));
        }
    };

    if (eventName == QStringLiteral("host.ready")) {
        const QJsonObject snapshot = data.value(
            QStringLiteral("snapshot")).toObject();
        applySnapshot(snapshot, eventName);
        if (data.contains(QStringLiteral("peripherals")))
            applyRemotePeripheralSnapshot(
                data.value(QStringLiteral("peripherals")).toObject());
        return;
    }
    if (eventName == QStringLiteral("host.sessionClaimed")) {
        const QJsonObject snapshot =
            data.contains(QStringLiteral("snapshot"))
                ? data.value(QStringLiteral("snapshot")).toObject()
                : data;
        applySnapshot(snapshot, eventName);
        if (data.contains(QStringLiteral("peripherals")))
            applyRemotePeripheralSnapshot(
                data.value(QStringLiteral("peripherals")).toObject());
        return;
    }
    if (eventName == QStringLiteral("host.peripheralsClaimed")) {
        applyRemotePeripheralSnapshot(data);
        return;
    }
    if (eventName == QStringLiteral("host.peripheralsReleased")) {
        const QString reason = data.value(QStringLiteral("reason")).toString(
            QStringLiteral("主机已释放外设会话"));
        updateImuConnection(false, QStringLiteral("远程主机已释放 IMU"));
        updateLaserConnection(false, QStringLiteral("远程主机已释放激光相机"));
        for (int slot = 0; slot < crawling::kUsbCameraChannelCount; ++slot)
            updateUsbConnection(slot, false, QStringLiteral("远程主机已释放 USB 摄像头"));
        updateClampConnection(false, QStringLiteral("远程主机已释放前架电机"));
        if (m_clampControls) m_clampControls->setRemoteConnected(false);
        crawling::LaserCorrectionStatus stopped;
        stopped.active = false;
        stopped.paused = false;
        stopped.phase = QStringLiteral("stopped");
        stopped.reason = reason;
        updateCorrectionStatus(stopped);
        return;
    }
    if (eventName == QStringLiteral("host.busy")) {
        appendLog(data.value(QStringLiteral("message")).toString(
            QStringLiteral("远程主机已被其他操作台占用")));
        m_remoteLinkReady = false;
        if (m_remoteSession) m_remoteSession->clearMotion();
        return;
    }
    if (eventName == QStringLiteral("robot.connectionChanged")) {
        updateConnection(data.value(QStringLiteral("connected")).toBool(false),
                         data.value(QStringLiteral("message")).toString());
        return;
    }
    if (eventName == QStringLiteral("robot.stateChanged")) {
        const int rawState = data.value(QStringLiteral("state")).toInt(-1);
        if (rawState >= static_cast<int>(crawling::DriveState::Disconnected) &&
            rawState <= static_cast<int>(crawling::DriveState::EmergencyStop)) {
            updateState(static_cast<crawling::DriveState>(rawState),
                        data.value(QStringLiteral("reason")).toString());
        }
        return;
    }
    if (eventName == QStringLiteral("robot.imu.connection")) {
        updateImuConnection(data.value(QStringLiteral("connected")).toBool(false),
                            data.value(QStringLiteral("message")).toString());
        return;
    }
    if (eventName == QStringLiteral("robot.imu.connecting")) {
        if (m_imuConfigState)
            m_imuConfigState->setText(
                QStringLiteral("正在连接 IMU %1 @ %2")
                    .arg(data.value(QStringLiteral("port")).toString())
                    .arg(data.value(QStringLiteral("baudRate")).toInt()));
        return;
    }
    if (eventName == QStringLiteral("robot.sensorSettingsDetected")) {
        const QString imuPort = data.value(QStringLiteral("imuPort")).toString();
        const int imuBaud = data.value(QStringLiteral("imuBaudRate")).toInt();
        const QString laserSerial =
            data.value(QStringLiteral("laserSerialNumber")).toString();
        if (!imuPort.isEmpty()) {
            setComboText(m_imuPort, imuPort);
            m_settings.imuSerialPort = imuPort;
        }
        if (imuBaud > 0) {
            setComboValue(m_imuBaud, imuBaud);
            m_settings.imuBaudRate = imuBaud;
        }
        if (!laserSerial.isEmpty()) {
            m_laserSerial->setText(laserSerial);
            m_settings.laserSerialNumber = laserSerial;
        }
        return;
    }
    if (eventName == QStringLiteral("robot.laser.devices")) {
        QStringList devices;
        for (const QJsonValue &value :
             data.value(QStringLiteral("devices")).toArray())
            devices.append(value.toString());
        updateLaserDevices(devices);
        return;
    }
    if (eventName == QStringLiteral("robot.laser.connection")) {
        updateLaserConnection(data.value(QStringLiteral("connected")).toBool(false),
                              data.value(QStringLiteral("message")).toString());
        return;
    }
    if (eventName == QStringLiteral("robot.laser.scanning")) {
        updateSensorDetection(data.value(QStringLiteral("running")).toBool(false),
                              data.value(QStringLiteral("message")).toString());
        return;
    }
    if (eventName == QStringLiteral("robot.laser.frame")) {
        updateLaserFrame(
            static_cast<quint32>(
                data.value(QStringLiteral("sequence")).toDouble()),
            static_cast<quint32>(data.value(QStringLiteral("width")).toInt()),
            static_cast<quint32>(data.value(QStringLiteral("height")).toInt()),
            static_cast<quint64>(
                data.value(QStringLiteral("pointCount")).toDouble()));
        return;
    }
    if (eventName == QStringLiteral("robot.camera.devices")) {
        QStringList devices;
        for (const QJsonValue &value :
             data.value(QStringLiteral("devices")).toArray())
            devices.append(value.toString());
        updateUsbDevices(devices);
        return;
    }
    if (eventName == QStringLiteral("robot.camera.connection")) {
        updateUsbConnection(data.value(QStringLiteral("slot")).toInt(-1),
                            data.value(QStringLiteral("connected")).toBool(false),
                            data.value(QStringLiteral("message")).toString());
        return;
    }
    if (eventName == QStringLiteral("robot.clamp.connection")) {
        const bool connected =
            data.value(QStringLiteral("connected")).toBool(false);
        updateClampConnection(connected,
                              data.value(QStringLiteral("message")).toString());
        if (m_clampControls)
            m_clampControls->setRemoteConnected(connected);
        return;
    }
    if (eventName == QStringLiteral("robot.clamp.motorConnection")) {
        if (m_clampControls)
            m_clampControls->setMotorConnectedState(
                data.value(QStringLiteral("axis")).toInt(-1),
                data.value(QStringLiteral("index")).toInt(-1),
                data.value(QStringLiteral("connected")).toBool(false));
        return;
    }
    if (eventName == QStringLiteral("robot.clamp.status")) {
        const QString message = data.value(QStringLiteral("message")).toString();
        if (m_clampConfigState) m_clampConfigState->setText(message);
        updateClampStatus(message);
        return;
    }
    if (eventName == QStringLiteral("robot.clamp.position")) {
        if (m_clampSettings) {
            m_clampSettings->setPositionFeedback(
                data.value(QStringLiteral("axis")).toInt(-1),
                data.value(QStringLiteral("index")).toInt(-1),
                data.value(QStringLiteral("degrees")).toDouble());
        }
        return;
    }
    if (eventName == QStringLiteral("robot.clamp.limitReached")) {
        if (m_clampControls) {
            m_clampControls->applyLimitReached(
                data.value(QStringLiteral("axis")).toInt(-1),
                data.value(QStringLiteral("index")).toInt(-1),
                data.value(QStringLiteral("upper")).toBool(false));
        }
        return;
    }
    if (eventName == QStringLiteral("robot.clamp.settingsChanged")) {
        applyRemotePeripheralSnapshot(data);
        return;
    }
    if (eventName == QStringLiteral("robot.returnToStart.started")) {
        appendLog(QStringLiteral("小车主机已开始一键返回纠偏起点：倒退 %1 mm，速度 %2 mm/s")
                      .arg(data.value(QStringLiteral("distanceM")).toDouble() *
                               kMillimetersPerMeter, 0, 'f', 1)
                      .arg(data.value(QStringLiteral("speedMps")).toDouble() *
                               kMillimetersPerMeter, 0, 'f', 1));
        return;
    }
    if (eventName == QStringLiteral("robot.returnToStart.finished")) {
        const bool completed =
            data.value(QStringLiteral("completed")).toBool(false);
        const QString reason =
            data.value(QStringLiteral("reason"))
                .toString(completed ? QStringLiteral("已返回纠偏起点")
                                    : QStringLiteral("一键返回已中止"));
        finishReturn(reason, completed, false);
        return;
    }
    if (eventName == QStringLiteral("robot.returnToStart.failed")) {
        const QString reason =
            data.value(QStringLiteral("reason"))
                .toString(QStringLiteral("小车主机一键返回失败"));
        finishReturn(reason, false, false);
        return;
    }
    if (eventName == QStringLiteral("robot.autoCorrection.starting")) {
        m_autoCorrectionStartPending = true;
        m_autoCorrectionActive = false;
        if (m_autoCorrectionStart) m_autoCorrectionStart->setEnabled(false);
        if (m_autoCorrectionStop) m_autoCorrectionStop->setEnabled(true);
        if (m_correctionStatus) {
            m_correctionStatus->setText(QStringLiteral("启动准备：%1")
                .arg(data.value(QStringLiteral("phase")).toString(
                    QStringLiteral("等待激光轮廓流"))));
        }
        return;
    }
    if (eventName == QStringLiteral("robot.autoCorrection.started")) {
        m_autoCorrectionStartPending = false;
        m_autoCorrectionActive = true;
        if (m_autoCorrectionStart) m_autoCorrectionStart->setEnabled(false);
        if (m_autoCorrectionStop) m_autoCorrectionStop->setEnabled(true);
        if (m_correctionStatus)
            m_correctionStatus->setText(QStringLiteral("自动纠偏已启动"));
        appendLog(QStringLiteral("小车主机已启动自动纠偏"));
        return;
    }
    if (eventName == QStringLiteral("robot.autoCorrection.paused")) {
        const bool paused = data.value(QStringLiteral("paused")).toBool(false);
        if (m_autoCorrectionPaused != paused) {
            m_autoCorrectionPaused = paused;
            if (m_stopMotionButton) {
                m_stopMotionButton->setText(
                    paused ? QStringLiteral("继续") : QStringLiteral("暂停"));
                m_stopMotionButton->setEnabled(
                    m_autoCorrectionActive || m_autoCorrectionStartPending);
            }
            emit autoCorrectionPausedChanged(paused);
        }
        return;
    }
    if (eventName == QStringLiteral("robot.autoCorrection.status")) {
        crawling::LaserCorrectionStatus status;
        if (pa1664::remote::laserCorrectionStatusFromJson(
                data.value(QStringLiteral("status")).toObject(), &status,
                nullptr)) {
            updateCorrectionStatus(status);
        }
        return;
    }
    if (eventName == QStringLiteral("robot.autoCorrection.stopped") ||
        eventName == QStringLiteral("robot.autoCorrection.failed")) {
        crawling::LaserCorrectionStatus stopped;
        stopped.active = false;
        stopped.paused = false;
        stopped.phase = QStringLiteral("stopped");
        stopped.reason = data.value(QStringLiteral("reason")).toString(
            eventName == QStringLiteral("robot.autoCorrection.failed")
                ? QStringLiteral("小车主机自动纠偏失败")
                : QStringLiteral("小车主机已停止自动纠偏"));
        updateCorrectionStatus(stopped);
        return;
    }
    if (eventName == QStringLiteral("robot.autoCorrection.trackingStarted")) {
        emit autoCorrectionTrackingStarted();
        appendLog(QStringLiteral("小车主机自动纠偏已进入跟踪阶段"));
        return;
    }
    if (eventName == QStringLiteral("robot.autoCorrection.calibrated")) {
        appendLog(QStringLiteral("小车主机激光中心已标定，偏移 %1 mm")
                      .arg(data.value(QStringLiteral("offset")).toDouble(),
                           0, 'f', 2));
        return;
    }
    if (eventName == QStringLiteral("robot.log")) {
        appendLog(data.value(QStringLiteral("message")).toString());
        return;
    }
    if (eventName == QStringLiteral("robot.peripheral.log")) {
        // Retained only for older hosts that still relay their log lines.
        // Current hosts keep diagnostics in robot_host.log on the car.
        appendLog(QStringLiteral("[外设] %1")
                      .arg(data.value(QStringLiteral("message")).toString()));
        return;
    }
    if (eventName == QStringLiteral("robot.motionStopped") ||
        eventName == QStringLiteral("robot.safetyStop")) {
        appendLog(QStringLiteral("远程安全停车：%1")
                      .arg(data.value(QStringLiteral("reason")).toString()));
        return;
    }
    if (eventName == QStringLiteral("robot.peripheralsSafetyStop")) {
        const QString reason = data.value(QStringLiteral("reason")).toString(
            QStringLiteral("主机外设安全停车"));
        if (m_clampConfigState)
            m_clampConfigState->setText(QStringLiteral("安全停车：%1").arg(reason));
        crawling::LaserCorrectionStatus stopped;
        stopped.active = false;
        stopped.paused = false;
        stopped.phase = QStringLiteral("stopped");
        stopped.reason = reason;
        updateCorrectionStatus(stopped);
        appendLog(QStringLiteral("小车主机外设安全停车：%1").arg(reason));
        return;
    }
    if (eventName == QStringLiteral("robot.emergencyStop")) {
        appendLog(QStringLiteral("远程急停已锁存"));
        return;
    }
    if (eventName == QStringLiteral("robot.canSettingsDetected")) {
        appendLog(QStringLiteral("远程 CAN 检测：%1")
                      .arg(data.value(QStringLiteral("details")).toString()));
        return;
    }
    if (eventName == QStringLiteral("realtime.recovered")) {
        appendLog(QStringLiteral("远程实时通道已恢复"));
        return;
    }
}

void RobotControlPanel::onRemoteMediaReceived(
    quint16 streamId, pa1664::remote::MediaStreamKind kind, quint64,
    quint64, const QByteArray &payload)
{
    if (payload.isEmpty())
        return;
    ++m_mediaRxCount;
    m_mediaRxBytes += static_cast<quint64>(payload.size());
    m_mediaRxStreamBytes[streamId] += static_cast<quint64>(payload.size());
    switch (kind) {
    case pa1664::remote::MediaStreamKind::LaserImage:
        ++m_mediaRxLaserImage;
        break;
    case pa1664::remote::MediaStreamKind::LaserProfileObservation:
        ++m_mediaRxLaserPoints;
        break;
    case pa1664::remote::MediaStreamKind::LaserPointCloud:
        ++m_mediaRxLaserPoints;
        break;
    case pa1664::remote::MediaStreamKind::UsbCameraImage:
        if (streamId >= pa1664::remote::kMediaStreamUsbCameraBase &&
            streamId < pa1664::remote::kMediaStreamUsbCameraBase +
                           crawling::kUsbCameraChannelCount) {
            ++m_mediaRxUsb[streamId - pa1664::remote::kMediaStreamUsbCameraBase];
        }
        break;
    case pa1664::remote::MediaStreamKind::ImuSample:
        ++m_mediaRxImu;
        break;
    default:
        break;
    }
    const qint64 mediaNowMs = QDateTime::currentMSecsSinceEpoch();
    if (m_mediaRxLastLogMs == 0) {
        m_mediaRxLastLogMs = mediaNowMs;
    } else if (mediaNowMs - m_mediaRxLastLogMs >= 5000) {
        // Per-stream breakdown mirrors the host MEDIA.TX log so the two sides
        // can be diffed directly; datagram loss appears as assembly timeouts.
        QList<quint16> streamIds = m_mediaRxStreamBytes.keys();
        std::sort(streamIds.begin(), streamIds.end());
        QStringList streams;
        streams.reserve(streamIds.size());
        for (quint16 streamId : streamIds) {
            streams << QStringLiteral("0x%1:%2")
                           .arg(streamId, 4, 16, QLatin1Char('0'))
                           .arg(m_mediaRxStreamBytes.value(streamId));
        }
        const pa1664::remote::MediaClientStats mediaStats =
            m_remoteSession ? m_remoteSession->mediaStats()
                            : pa1664::remote::MediaClientStats{};
        appendLog(QStringLiteral("媒体接收(5s) 包=%1 字节=%2 激光图=%3 点云=%4 "
                                 "相机1=%5 相机2=%6 IMU=%7 组装超时=%8 "
                                 "数据报=%9 完成=%10 解码OK=%11/%12 解码失败=%13/%14 "
                                 "视图隐藏=%15/%16 setPixmap=%17/%18 "
                                 "焊道观测=%19 观测解码失败=%20 重绘=%21/%22 流=%23")
                      .arg(m_mediaRxCount)
                      .arg(m_mediaRxBytes)
                      .arg(m_mediaRxLaserImage)
                      .arg(m_mediaRxLaserPoints)
                      .arg(m_mediaRxUsb[0])
                      .arg(m_mediaRxUsb[1])
                      .arg(m_mediaRxImu)
                      .arg(mediaStats.assemblyTimeouts)
                      .arg(mediaStats.datagrams)
                      .arg(mediaStats.messagesCompleted)
                      .arg(m_mediaDecodeOk[0])
                      .arg(m_mediaDecodeOk[1])
                      .arg(m_mediaDecodeFailed[0])
                      .arg(m_mediaDecodeFailed[1])
                      .arg(m_mediaViewHidden[0])
                      .arg(m_mediaViewHidden[1])
                      .arg(m_mediaPixmapSet[0])
                      .arg(m_mediaPixmapSet[1])
                      .arg(m_mediaProfileObservations)
                      .arg(m_mediaProfileDecodeFailed)
                      .arg(m_mediaRepaints[0])
                      .arg(m_mediaRepaints[1])
                      .arg(streams.join(QLatin1Char(','))));
        m_mediaRxCount = 0;
        m_mediaRxBytes = 0;
        m_mediaRxLaserImage = 0;
        m_mediaRxLaserPoints = 0;
        m_mediaRxUsb[0] = 0;
        m_mediaRxUsb[1] = 0;
        m_mediaRxImu = 0;
        m_mediaDecodeOk[0] = 0;
        m_mediaDecodeOk[1] = 0;
        m_mediaDecodeFailed[0] = 0;
        m_mediaDecodeFailed[1] = 0;
        m_mediaViewHidden[0] = 0;
        m_mediaViewHidden[1] = 0;
        m_mediaPixmapSet[0] = 0;
        m_mediaPixmapSet[1] = 0;
        m_mediaProfileObservations = 0;
        m_mediaProfileDecodeFailed = 0;
        m_mediaRepaints[0] = 0;
        m_mediaRepaints[1] = 0;
        m_mediaRxStreamBytes.clear();
        m_mediaRxLastLogMs = mediaNowMs;
    }
    switch (kind) {
    case pa1664::remote::MediaStreamKind::LaserImage:
        // No host publishes this stream any more; kept for mixed-version
        // compatibility and routed through the decode drain like the others.
        queueHeavyMediaPayload(streamId, kind, payload);
        return;
    case pa1664::remote::MediaStreamKind::LaserProfileObservation:
        queueHeavyMediaPayload(streamId, kind, payload);
        return;
    case pa1664::remote::MediaStreamKind::LaserPointCloud:
        queueHeavyMediaPayload(streamId, kind, payload);
        return;
    case pa1664::remote::MediaStreamKind::UsbCameraImage:
        if (streamId < pa1664::remote::kMediaStreamUsbCameraBase ||
            streamId >= pa1664::remote::kMediaStreamUsbCameraBase +
                           crawling::kUsbCameraChannelCount) {
            return;
        }
        queueHeavyMediaPayload(streamId, kind, payload);
        return;
    case pa1664::remote::MediaStreamKind::ImuSample: {
        crawling::ImuSample sample;
        if (pa1664::remote::decodeImuSample(payload, &sample))
            updateImu(sample);
        return;
    }
    case pa1664::remote::MediaStreamKind::CorrectionStatus: {
        const QJsonObject json = QJsonDocument::fromJson(payload).object();
        crawling::LaserCorrectionStatus status;
        if (pa1664::remote::laserCorrectionStatusFromJson(
                json, &status, nullptr)) {
            updateCorrectionStatus(status);
        }
        return;
    }
    default:
        return;
    }
}

void RobotControlPanel::queueHeavyMediaPayload(
    quint16 streamId, pa1664::remote::MediaStreamKind kind, const QByteArray &payload)
{
    // Latest-value mailbox: a newer frame for the same stream replaces the
    // queued one, so JPEG/qUncompress work is bounded to the drain cadence
    // (30 ms) and a burst can never backlog the UI thread with stale decodes.
    m_pendingMediaKinds[streamId] = kind;
    m_pendingMediaPayloads[streamId] = payload;
    if (m_mediaDrainTimer && !m_mediaDrainTimer->isActive())
        m_mediaDrainTimer->start();
}

void RobotControlPanel::drainPendingMedia()
{
    if (m_pendingMediaPayloads.isEmpty())
        return;
    const QHash<quint16, QByteArray> payloads = m_pendingMediaPayloads;
    const QHash<quint16, pa1664::remote::MediaStreamKind> kinds = m_pendingMediaKinds;
    m_pendingMediaPayloads.clear();
    m_pendingMediaKinds.clear();
    for (auto it = payloads.constBegin(); it != payloads.constEnd(); ++it) {
        const quint16 streamId = it.key();
        const QByteArray &payload = it.value();
        switch (kinds.value(streamId)) {
        case pa1664::remote::MediaStreamKind::LaserImage: {
            QImage image;
            if (pa1664::remote::decodeImagePayload(payload, &image))
                setLaserProfileImage(image);
            break;
        }
        case pa1664::remote::MediaStreamKind::LaserProfileObservation: {
            QVector<QVector3D> points;
            crawling::LaserGapDetection detection;
            quint32 frameNumber = 0;
            qint64 receivedAtEpochMs = 0;
            if (pa1664::remote::decodeProfileObservation(
                    payload, &points, &detection, &frameNumber,
                    &receivedAtEpochMs)) {
                if (m_laserView) {
                    // The host and console clocks are not synchronised (they
                    // differed by ~8.5 s in the field). Freshness must be
                    // measured against local arrival, otherwise the view gets
                    // a negative age and the status text never settles.
                    m_laserView->setProfileObservation(
                        points, detection, frameNumber,
                        QDateTime::currentMSecsSinceEpoch());
                }
                ++m_mediaProfileObservations;
            } else {
                ++m_mediaProfileDecodeFailed;
            }
            break;
        }
        case pa1664::remote::MediaStreamKind::LaserPointCloud: {
            QVector<QVector3D> points;
            if (pa1664::remote::decodePointCloud(payload, &points))
                setLaserProfilePoints(points);
            break;
        }
        case pa1664::remote::MediaStreamKind::UsbCameraImage: {
            if (streamId < pa1664::remote::kMediaStreamUsbCameraBase ||
                streamId >= pa1664::remote::kMediaStreamUsbCameraBase +
                               crawling::kUsbCameraChannelCount) {
                break;
            }
            const int slot =
                static_cast<int>(streamId - pa1664::remote::kMediaStreamUsbCameraBase);
            QImage image;
            if (pa1664::remote::decodeImagePayload(payload, &image) &&
                !image.isNull()) {
                ++m_mediaDecodeOk[slot];
                setUsbCameraImage(slot, image);
            } else {
                if (m_mediaDecodeFailed[slot] == 0)
                    appendLog(QStringLiteral("相机%1 图像解码失败：payload=%2 字节")
                                  .arg(slot + 1)
                                  .arg(payload.size()));
                ++m_mediaDecodeFailed[slot];
            }
            break;
        }
        default:
            break;
        }
    }
}

void RobotControlPanel::onRemoteTelemetry(const QJsonObject &telemetry)
{
    crawling::DriveTelemetry decoded;
    QString error;
    if (!pa1664::remote::driveTelemetryFromJson(telemetry, &decoded, &error))
        return;
    updateTelemetry(decoded);
    if (decoded.state != m_state || decoded.reason != m_reasonText)
        updateState(decoded.state, decoded.reason);
}

RobotControlPanel::~RobotControlPanel()
{
    if (m_remoteSession) {
        m_remoteSession->clearMotion();
        m_remoteSession->request(QStringLiteral("robot.motion.stop"));
    }
    // The clamp controller is owned by the workspace rather than this panel.
    // Disconnect it while the controller and its adapters are still alive so
    // serial, PCAN, and candle handles are released during application exit.
    if (!m_remoteSession && m_clampController)
        m_clampController->disconnectDevice();
    if (m_commandTimer)
        m_commandTimer->stop();
    if (m_mediaDrainTimer) {
        m_mediaDrainTimer->stop();
        m_pendingMediaPayloads.clear();
        m_pendingMediaKinds.clear();
    }
    // Drain the producer before deleting the receiver of the direct mailbox call.
    if (m_sensorController && m_correctionController)
        disconnect(m_sensorController,
                   &crawling::RobotSensorController::correctionProfileFrameReady,
                   m_correctionController,
                   &crawling::LaserCorrectionController::submitProfileFrame);
    if (m_correctionController) {
        QMetaObject::invokeMethod(m_correctionController, "setEnabled",
                                  Qt::BlockingQueuedConnection, Q_ARG(bool, false));
        QMetaObject::invokeMethod(m_correctionController, "shutdown",
                                  Qt::BlockingQueuedConnection);
    }
    if (m_sensorController)
        QMetaObject::invokeMethod(m_sensorController, "shutdown",
                                  Qt::BlockingQueuedConnection);
    finishProfileDetectionLogSession(QStringLiteral("application_shutdown"));
    if (m_trajectoryWriter)
        QMetaObject::invokeMethod(m_trajectoryWriter, "shutdown",
                                  Qt::BlockingQueuedConnection);
    if (m_trajectoryThread) {
        m_trajectoryThread->quit();
        m_trajectoryThread->wait();
    }
    if (m_correctionThread) {
        m_correctionThread->quit();
        m_correctionThread->wait();
    }
    if (m_profileDetectionLogThread) {
        m_profileDetectionLogThread->quit();
        m_profileDetectionLogThread->wait();
    }
    if (m_usbCameraController)
        QMetaObject::invokeMethod(m_usbCameraController, "shutdown",
                                  Qt::BlockingQueuedConnection);
    if (m_sensorThread) {
        m_sensorThread->quit();
        m_sensorThread->wait();
    }
    if (m_usbCameraThread) {
        m_usbCameraThread->quit();
        m_usbCameraThread->wait();
    }
    if (!m_driveThread || !m_driveThread->isRunning() || !m_controller)
        return;
    QMetaObject::invokeMethod(m_controller, "emergencyStop",
                              Qt::BlockingQueuedConnection);
    QMetaObject::invokeMethod(m_controller, "shutdown",
                              Qt::BlockingQueuedConnection);
    m_driveThread->quit();
    m_driveThread->wait();
    m_controller = nullptr;
}

void RobotControlPanel::buildUi()
{
    setObjectName(QStringLiteral("robotControlPanel"));
    setStyleSheet(QStringLiteral(R"(
        #robotControlPanel { background: #f3f6fa; }
        QScrollArea, #robotBody, #robotConfigPage { background: #f3f6fa; }
        #robotHeader { background: #13243a; border-radius: 8px; }
        #robotTitle { color: white; font-size: 21px; font-weight: 700; }
        #robotSubtitle { color: #b9c7d8; }
        QLabel[role="chip"] { color: white; background: #526174; border-radius: 10px;
                              padding: 5px 12px; font-weight: 600; }
        QGroupBox { color: #203247; background: white; border: 1px solid #d8e0ea;
                    border-radius: 7px; margin-top: 18px; padding-top: 12px;
                    font-weight: 600; }
        QGroupBox::title { color: #203247; background: white; subcontrol-origin: margin;
                           left: 12px; padding: 2px 6px; }
        QGroupBox QLabel { color: #203247; }
        QComboBox, QSpinBox, QDoubleSpinBox, QLineEdit {
            color: #203247; background: white; border: 1px solid #b9c5d3;
            border-radius: 4px; padding-left: 7px; min-height: 28px;
            selection-color: white; selection-background-color: #1769aa;
        }
        QComboBox QAbstractItemView { color: #203247; background: white;
                                      selection-color: white; selection-background-color: #1769aa; }
        QPushButton { color: #164568; border: 1px solid #a8c4dc; border-radius: 5px;
                      padding: 6px 12px; background: #eaf2fb; }
        QPushButton:hover { background: #dcecfb; border-color: #4f89c7; }
        QPushButton[kind="primary"] { color: white; background: #1769aa; border-color: #1769aa; }
        QPushButton[kind="primary"]:hover { background: #12578f; }
        QPushButton[kind="danger"] { color: white; background: #c62828; border-color: #c62828;
                                     font-weight: 700; font-size: 16px; }
        QPushButton[kind="danger"]:hover { background: #a91e1e; }
        QPushButton[kind="jog"] { font-size: 18px; font-weight: 700; min-width: 92px; min-height: 52px; }
        QPushButton[kind="jog"][latched="true"] { color: white; background: #1769aa;
                                                  border-color: #0e4d7c; }
        #robotBody QGroupBox { margin-top: 12px; padding-top: 8px; }
        #robotBody QGroupBox::title { left: 9px; padding: 1px 5px; }
        #robotBody QPushButton[kind="jog"] { font-size: 16px; min-width: 76px; min-height: 38px;
                                               padding: 4px 8px; }
        QSlider#clampMotorSpeed::groove:horizontal { height: 8px; background: #d7e2ee;
                                                      border-radius: 4px; }
        QSlider#clampMotorSpeed::handle:horizontal { width: 28px; margin: -10px 0;
                                                      background: #1769aa; border-radius: 14px;
                                                      border: 1px solid #0e4d7c; }
        QSlider#clampMotorSpeed::handle:horizontal:hover { background: #2586c8; }
        QSlider#robotParamSlider::groove:horizontal { height: 8px; background: #d7e2ee;
                                                     border-radius: 4px; }
        QSlider#robotParamSlider::sub-page:horizontal { height: 8px; background: #9dc3e6;
                                                       border-radius: 4px; }
        QSlider#robotParamSlider::handle:horizontal { width: 28px; margin: -10px 0;
                                                      background: #1769aa; border-radius: 14px;
                                                      border: 1px solid #0e4d7c; }
        QSlider#robotParamSlider::handle:horizontal:hover { background: #2586c8; }
        QSlider#manualSpeedSlider::groove:horizontal { height: 8px; background: #d7e2ee;
                                                      border-radius: 4px; }
        QSlider#manualSpeedSlider::sub-page:horizontal { height: 8px; background: #9dc3e6;
                                                        border-radius: 4px; }
        QSlider#manualSpeedSlider::handle:horizontal { width: 28px; margin: -10px 0;
                                                       background: #1769aa; border-radius: 14px;
                                                       border: 1px solid #0e4d7c; }
        QSlider#manualSpeedSlider::handle:horizontal:hover { background: #2586c8; }
        QLabel#robotParamTitle { color: #203247; font-weight: 600; }
        QLabel#robotParamValue { color: #0b4f6c; font-family: Consolas, monospace;
                                 font-weight: 700; }
        QLabel#robotParamHint { color: #8a94a6; font-size: 11px; }
        QPushButton:disabled { color: #607286; background: #e7edf3; border-color: #cbd5df; }
        QLabel#robotMetric { color: #0b4f6c; font-family: Consolas, monospace; }
        QPlainTextEdit { background: #101a26; color: #c7d4e3; border: 1px solid #26384d;
                         font-family: Consolas, "Microsoft YaHei UI"; }
        QTabWidget::pane { border: 1px solid #d8e0ea; background: #f8fafb; }
        QTabBar::tab { color: #203247; padding: 8px 14px; background: #e4e9ed;
                       border: 1px solid #cbd5df; }
        QTabBar::tab:selected { color: #1769aa; background: white; font-weight: 600; }
        #robotHeader QTabBar { background: transparent; }
        #robotHeader QTabBar::tab { color: #d7e3ef; background: #263b52;
                                    border: 1px solid #4b637b; padding: 7px 14px;
                                    min-height: 28px; }
        #robotHeader QTabBar::tab:selected { color: white; background: #1769aa;
                                             border-color: #1769aa; font-weight: 700; }
        #robotConfigPage { font-size: 12px; }
        #robotConfigPage QLabel { color: #203247; font-size: 12px; }
        #robotConfigPage QGroupBox { margin-top: 12px; padding-top: 8px;
                                    border-radius: 6px; }
        #robotConfigPage QGroupBox::title { left: 9px; padding: 1px 5px; }
        #robotConfigPage QComboBox,
        #robotConfigPage QSpinBox,
        #robotConfigPage QDoubleSpinBox,
        #robotConfigPage QLineEdit { min-height: 24px; max-height: 26px;
                                     padding: 1px 5px; font-size: 12px; }
        #robotConfigPage QPushButton { min-height: 26px; max-height: 30px;
                                       padding: 3px 8px; font-size: 12px; }
        #robotConfigPage QCheckBox { color: #203247; spacing: 6px;
                                     min-height: 21px; font-size: 12px; }
        #robotConfigPage QPlainTextEdit { font-size: 11px; background: white;
                                           color: #203247; border-color: #b9c5d3; }
    )"));

    auto *root = new QVBoxLayout(this);
    root->setContentsMargins(12, 10, 12, 10);
    root->setSpacing(10);

    auto *header = new QFrame;
    header->setObjectName(QStringLiteral("robotHeader"));
    auto *headerLayout = new QHBoxLayout(header);
    auto *titles = new QVBoxLayout;
    auto *title = new QLabel(QStringLiteral("爬行机器人控制台"));
    title->setObjectName(QStringLiteral("robotTitle"));
    auto *subtitle = new QLabel(QStringLiteral("轮廓定位 · USB 观察 · 底盘手动控制"));
    subtitle->setObjectName(QStringLiteral("robotSubtitle"));
    titles->addWidget(title);
    titles->addWidget(subtitle);
    headerLayout->addLayout(titles);
    auto *headerTabs = new QTabBar(header);
    headerTabs->setObjectName(QStringLiteral("robotHeaderTabs"));
    headerTabs->setExpanding(false);
    headerTabs->setDrawBase(false);
    headerTabs->addTab(QStringLiteral("底盘控制"));
    headerTabs->addTab(QStringLiteral("小车配置"));
    headerTabs->setCurrentIndex(0);
    headerLayout->addWidget(headerTabs);
    headerLayout->addStretch();
    m_connectionLabel = new QLabel(QStringLiteral("适配器未连接"));
    m_connectionLabel->setProperty("role", "chip");
    m_stateLabel = new QLabel(QStringLiteral("未连接"));
    m_stateLabel->setProperty("role", "chip");
    m_autoConnectCheck = new QCheckBox(
        QStringLiteral("启动时自动连接（前架电机始终连接）"));
    m_autoConnectCheck->setStyleSheet(QStringLiteral("color:white;"));
    m_connectAllButton = actionButton(QStringLiteral("连接全部接口"), "primary");
    auto *disconnectAll = actionButton(QStringLiteral("断开全部接口"));
    headerLayout->addWidget(m_connectionLabel);
    headerLayout->addWidget(m_autoConnectCheck);
    headerLayout->addWidget(m_connectAllButton);
    headerLayout->addWidget(disconnectAll);
    headerLayout->addWidget(m_stateLabel);
    root->addWidget(header);

    m_tabs = new QTabWidget;
    auto *controlScroll = new QScrollArea;
    controlScroll->setWidgetResizable(true);
    controlScroll->setFrameShape(QFrame::NoFrame);
    controlScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    auto *body = new QWidget;
    body->setObjectName(QStringLiteral("robotBody"));
    body->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    auto *columns = new QHBoxLayout(body);
    columns->setContentsMargins(4, 4, 4, 8);
    columns->setSpacing(12);

    auto *manual = new QGroupBox(QStringLiteral("手动运动"));
    auto *manualLayout = new QVBoxLayout(manual);
    auto *directionGrid = new QGridLayout;
    for (int column = 0; column < 3; ++column)
        directionGrid->setColumnStretch(column, 1);
    m_forwardButton = actionButton(QStringLiteral("▲ 前进"), "jog");
    m_reverseButton = actionButton(QStringLiteral("▼ 后退"), "jog");
    m_leftButton = actionButton(QStringLiteral("◀ 左转"), "jog");
    m_rightButton = actionButton(QStringLiteral("右转 ▶"), "jog");
    auto *forward = m_forwardButton;
    auto *reverse = m_reverseButton;
    auto *left = m_leftButton;
    auto *right = m_rightButton;
    directionGrid->addWidget(forward, 0, 1);
    directionGrid->addWidget(left, 1, 0);
    directionGrid->addWidget(right, 1, 2);
    directionGrid->addWidget(reverse, 2, 1);
    manualLayout->addLayout(directionGrid);
    auto *speedRow = new QHBoxLayout;
    speedRow->addWidget(new QLabel(QStringLiteral("手动输出")));
    m_speedSlider = new pa1664::ui::TouchSlider(Qt::Horizontal);
    m_speedSlider->setObjectName(QStringLiteral("manualSpeedSlider"));
    m_speedSlider->setMinimumHeight(38);
    m_speedSlider->setMaximumHeight(38);
    m_speedSlider->setRange(5, 100);
    m_speedLabel = new QLabel(QStringLiteral("30%"));
    m_speedLabel->setMinimumWidth(44);
    speedRow->addWidget(m_speedSlider, 1);
    speedRow->addWidget(m_speedLabel);
    manualLayout->addLayout(speedRow);
    auto *driveGrid = new QGridLayout;
    m_enableButton = actionButton(QStringLiteral("底盘使能"), "primary");
    m_stopMotionButton = actionButton(QStringLiteral("暂停"));
    m_stopMotionButton->setEnabled(false);
    m_stopMotionButton->setToolTip(QStringLiteral("暂停/继续自动纠偏"));
    m_returnButton = actionButton(QStringLiteral("一键返回纠偏起点"));
    m_returnButton->setObjectName(QStringLiteral("returnToStartButton"));
    m_returnButton->setEnabled(false);
    m_returnButton->setToolTip(QStringLiteral(
        "纠偏停止后按轮端里程倒退回出发点；返回过程中再次点击可中止"));
    connect(m_returnButton, &QPushButton::clicked,
            this, &RobotControlPanel::oneKeyReturn);
    m_emergencyButton = actionButton(QStringLiteral("紧急停止"), "danger");
    auto *emergency = m_emergencyButton;
    driveGrid->addWidget(m_enableButton, 0, 0);
    driveGrid->addWidget(m_stopMotionButton, 0, 1);
    driveGrid->addWidget(m_returnButton, 1, 0, 1, 2);
    driveGrid->addWidget(emergency, 2, 0, 1, 2);
    manualLayout->addLayout(driveGrid);

    auto *clampGroup = new QGroupBox(QStringLiteral("前架电机手动控制"));
    auto *clampLayout = new QVBoxLayout(clampGroup);
    m_clampControls = new crawling::ClampMotorControlWidget(m_clampController);
    clampLayout->addWidget(m_clampControls);
    if (m_clampController) {
        connect(m_clampController, &crawling::ClampMotorController::statusChanged,
                this, &RobotControlPanel::appendLog);
    }

    auto *correctionControls = new QGroupBox(QStringLiteral("激光自动纠偏"));
    auto *correctionControlsLayout = new QVBoxLayout(correctionControls);
    auto *correctionHint = new QLabel(
        QStringLiteral("纠偏速度/分段长度/Kp/Kd 在下方“车体控制”中拖动滑块调整。"));
    correctionHint->setWordWrap(true);
    correctionHint->setStyleSheet(QStringLiteral("color:#8a94a6;font-size:11px;"));
    correctionControlsLayout->addWidget(correctionHint);
    auto *correctionButtons = new QHBoxLayout;
    m_autoCorrectionStart = actionButton(QStringLiteral("启动自动纠偏"), "primary");
    m_autoCorrectionStop = actionButton(QStringLiteral("停止自动纠偏"));
    m_autoCorrectionStop->setEnabled(false);
    correctionButtons->addWidget(m_autoCorrectionStart);
    correctionButtons->addWidget(m_autoCorrectionStop);
    correctionControlsLayout->addLayout(correctionButtons);
    m_correctionStatus = new QLabel(QStringLiteral("未启动"), correctionControls);
    m_correctionStatus->setWordWrap(true);
    correctionControlsLayout->addWidget(m_correctionStatus);
    manualLayout->addWidget(correctionControls);
    manualLayout->addWidget(clampGroup);

    // 车体控制：滑块参数紧接「前架电机手动控制」下方。
    // 纠偏四项在「启动自动纠偏」时下发，内侧轮最小比例随「保存并应用纠偏参数」写入底盘配置。
    auto *vehicleControl = new QGroupBox(QStringLiteral("车体控制"));
    auto *vehicleControlLayout = new QVBoxLayout(vehicleControl);
    auto *vehicleControlHint = new QLabel(
        QStringLiteral("拖动滑块调整参数；"
                       "内侧轮最小比例需点“保存并应用纠偏参数”后生效。"),
        vehicleControl);
    vehicleControlHint->setObjectName(QStringLiteral("robotParamHint"));
    vehicleControlHint->setWordWrap(true);
    vehicleControlLayout->addWidget(vehicleControlHint);
    vehicleControlLayout->addWidget(
        createParameterSlider(vehicleControl, &m_correctionSpeed,
                              QStringLiteral("纠偏速度 (mm/s)"),
                              QStringLiteral("调大行走纠偏更快；调小更慢更稳"),
                              10, 1500, 1, 10.0));
    vehicleControlLayout->addWidget(
        createParameterSlider(vehicleControl, &m_correctionSegment,
                              QStringLiteral("分段长度 (mm)"),
                              QStringLiteral("调大拟合窗口更长更平滑；调小局部跟随更细"),
                              10, 300, 1, 10.0));
    vehicleControlLayout->addWidget(
        createParameterSlider(vehicleControl, &m_correctionKp, QStringLiteral("Kp"),
                              QStringLiteral("调大偏差修正更强但易振荡；调小更柔和"),
                              0, 2000, 2, 100.0));
    vehicleControlLayout->addWidget(
        createParameterSlider(vehicleControl, &m_correctionKd, QStringLiteral("Kd"),
                              QStringLiteral("调大抑制摆动更稳；调小响应更灵但易振荡"),
                              0, 500, 2, 100.0));
    vehicleControlLayout->addWidget(
        createParameterSlider(vehicleControl, &m_minimumInnerRatio,
                              QStringLiteral("内侧轮最小比例"),
                              QStringLiteral("调大转弯更稳；调小转弯更急"),
                              0, 1000, 3, 1000.0));
    auto *applyParams = actionButton(QStringLiteral("保存并应用纠偏参数"), "primary");
    applyParams->setMinimumHeight(30);
    applyParams->setMaximumHeight(32);
    applyParams->setToolTip(QStringLiteral(
        "保存纠偏参数并连接底盘；纠偏参数在启动自动纠偏时生效，底盘参数立即下发"));
    connect(applyParams, &QPushButton::clicked,
            this, &RobotControlPanel::applyConfigurationSettings);
    auto *applyRow = new QHBoxLayout;
    applyRow->addStretch();
    applyRow->addWidget(applyParams);
    vehicleControlLayout->addLayout(applyRow);
    // 「车体控制」滑块组整体迁到主窗口「状态」页展示：这里只构建并存为成员，
    // 通过 vehicleControlWidget() 暴露给主窗口嵌入，不再加入「手动运动」分组。
    // reparent 后不再继承本面板样式，故把滑块组需要的样式随身带上，保证外观一致。
    vehicleControl->setStyleSheet(QStringLiteral(R"(
        QGroupBox { color: #203247; background: white; border: 1px solid #d8e0ea;
                    border-radius: 7px; margin-top: 18px; padding-top: 12px;
                    font-weight: 600; }
        QGroupBox::title { color: #203247; background: white; subcontrol-origin: margin;
                           left: 12px; padding: 2px 6px; }
        QGroupBox QLabel { color: #203247; }
        QLabel#robotParamTitle { color: #203247; font-weight: 600; }
        QLabel#robotParamValue { color: #0b4f6c; font-family: Consolas, monospace;
                                 font-weight: 700; }
        QLabel#robotParamHint { color: #8a94a6; font-size: 11px; }
        QSlider#robotParamSlider::groove:horizontal { height: 8px; background: #d7e2ee;
                                                       border-radius: 4px; }
        QSlider#robotParamSlider::sub-page:horizontal { height: 8px; background: #9dc3e6;
                                                         border-radius: 4px; }
        QSlider#robotParamSlider::handle:horizontal { width: 28px; margin: -10px 0;
                                                      background: #1769aa; border-radius: 14px;
                                                      border: 1px solid #0e4d7c; }
        QSlider#robotParamSlider::handle:horizontal:hover { background: #2586c8; }
        QPushButton { color: #164568; border: 1px solid #a8c4dc; border-radius: 5px;
                      padding: 6px 12px; background: #eaf2fb; }
        QPushButton:hover { background: #dcecfb; border-color: #4f89c7; }
        QPushButton[kind="primary"] { color: white; background: #1769aa; border-color: #1769aa; }
        QPushButton[kind="primary"]:hover { background: #12578f; }
        QPushButton:disabled { color: #607286; background: #e7edf3; border-color: #cbd5df; }
    )"));
    m_vehicleControlGroup = vehicleControl;
    manualLayout->addStretch();

    auto *profileGroup = new QGroupBox(QStringLiteral("SDK 实时轮廓与焊道定位"));
    auto *profileLayout = new QVBoxLayout(profileGroup);
    // 四个控件合并为一行水平排列。
    auto *profileModeRow = new QHBoxLayout;
    profileModeRow->addWidget(new QLabel(QStringLiteral("轮廓显示方式")));
    auto *profileMode = new QComboBox(profileGroup);
    profileMode->addItem(QStringLiteral("XY"), static_cast<int>(RobotProfileView::ViewMode::XY));
    profileMode->addItem(QStringLiteral("XZ"), static_cast<int>(RobotProfileView::ViewMode::XZ));
    profileMode->addItem(QStringLiteral("YZ"), static_cast<int>(RobotProfileView::ViewMode::YZ));
    profileMode->setCurrentIndex(profileMode->findData(
        static_cast<int>(RobotProfileView::ViewMode::XZ)));
    profileModeRow->addWidget(profileMode);
    auto *templateButton = actionButton(QStringLiteral("建立/管理模板"));
    templateButton->setMinimumHeight(30);
    profileModeRow->addWidget(templateButton);

    profileModeRow->addWidget(new QLabel(QStringLiteral("定位算法"), profileGroup));
    m_profileDetectionMode = new QComboBox(profileGroup);
    m_profileDetectionMode->addItem(QStringLiteral("基线+肩部（默认）"),
                                    static_cast<int>(crawling::ProfileDetectionMode::BaselineShoulder));
    m_profileDetectionMode->addItem(QStringLiteral("纯模板匹配"),
                                    static_cast<int>(crawling::ProfileDetectionMode::TemplateOnly));
    m_profileDetectionMode->addItem(QStringLiteral("通用检测+模板"),
                                    static_cast<int>(crawling::ProfileDetectionMode::Hybrid));
    m_profileDetectionMode->setToolTip(
        QStringLiteral("选择 SDK X/Z 焊道定位方式；纯模板和混合模式需要至少一个已启用模板。"));
    profileModeRow->addWidget(m_profileDetectionMode);
    m_profileDetectionLogCheck = new QCheckBox(
        QStringLiteral("记录检测计算日志"), profileGroup);
    m_profileDetectionLogCheck->setToolTip(
        QStringLiteral("勾选后，每次点击开始都会覆盖旧日志，只记录本次自动纠偏"
                       "从开始到结束的轮廓点、基线、阈值、候选区域和淘汰原因。"));
    profileModeRow->addWidget(m_profileDetectionLogCheck);
    profileModeRow->addStretch();
    connect(m_profileDetectionMode, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this](int) {
                if (!m_profileDetectionMode) return;
                const auto mode = static_cast<crawling::ProfileDetectionMode>(
                    m_profileDetectionMode->currentData().toInt());
                QSettings persistent(crawling::DriveSettings::persistentFilePath(),
                                     QSettings::IniFormat);
                persistent.setValue(QStringLiteral("laserProfileTuning/profileDetectionMode"),
                                    static_cast<int>(mode));
                persistent.sync();
                if (m_correctionController) {
                    QMetaObject::invokeMethod(
                        m_correctionController,
                        [controller = m_correctionController, mode] {
                            controller->setProfileDetectionMode(mode);
                        }, Qt::QueuedConnection);
                }
                appendLog(QStringLiteral("实时焊道定位算法已切换：%1")
                              .arg(m_profileDetectionMode->currentText()));
            });
    connect(m_profileDetectionLogCheck, &QCheckBox::toggled,
            this, [this](bool enabled) {
                QSettings persistent(crawling::DriveSettings::persistentFilePath(),
                                     QSettings::IniFormat);
                persistent.setValue(QStringLiteral(
                    "laserProfileTuning/profileDetectionTraceEnabled"), enabled);
                persistent.sync();
                appendLog(enabled
                              ? QStringLiteral("已启用焊道检测计算日志；下次点击开始时覆盖旧日志")
                              : QStringLiteral("已关闭焊道检测计算日志；自动纠偏时不记录"));
            });
    profileLayout->addLayout(profileModeRow);
    m_laserView = new RobotProfileView;
    // 焊道显示框固定为原来一半高度（约 200 px），宽度随列宽不变；
    // 曲线、坐标范围和帧号信息照常完整绘制。
    m_laserView->setMinimumWidth(220);
    m_laserView->setMinimumHeight(200);
    m_laserView->setMaximumHeight(200);
    connect(profileMode,
            QOverload<int>::of(&QComboBox::currentIndexChanged),
            m_laserView, &RobotProfileView::setViewMode);
    connect(templateButton, &QPushButton::clicked,
            this, &RobotControlPanel::showProfileTemplateDialog);
    profileLayout->addWidget(m_laserView);
    columns->addWidget(manual, 1);

    auto *rightColumn = new QVBoxLayout;
    rightColumn->addWidget(profileGroup);
    // 「车体状态」已融合到主窗口「状态」页（经 vehicleStatusChanged 同步展示），
    // 这里不再重复构建状态分组；原占用的竖直空间用末尾 stretch 吸收，保证
    // 轮廓视图与 USB 摄像头画面上置、不被拉伸变形。

    auto *usbGroup = new QGroupBox(QStringLiteral("USB 摄像头画面"));
    auto *usbLayout = new QVBoxLayout(usbGroup);
    auto *usbViewRow = new QWidget(usbGroup);
    auto *usbViewRowLayout = new QHBoxLayout(usbViewRow);
    usbViewRowLayout->setContentsMargins(0, 0, 0, 0);
    usbViewRowLayout->setSpacing(8);
    for (int slot = 0; slot < crawling::kUsbCameraChannelCount; ++slot) {
        auto *cell = new QGroupBox(QStringLiteral("摄像头 %1").arg(slot + 1), usbGroup);
        auto *cellLayout = new QVBoxLayout(cell);
        auto *label = new QLabel(QStringLiteral("USB 摄像头 %1 未连接").arg(slot + 1));
        label->setAlignment(Qt::AlignCenter);
        label->setMinimumSize(180, 110);
        // 高度由 updateUsbPreviewHeight() 按画面宽高比固定，宽度始终跟随分组宽度，
        // 这样预览框不会再把剩余竖直空间全吃掉、留下上下大片空白。
        label->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
        label->installEventFilter(this);
        cellLayout->addWidget(label);
        usbViewRowLayout->addWidget(cell, 1);
        m_usbViews[slot] = label;
    }
    usbLayout->addWidget(usbViewRow);
    rightColumn->addWidget(usbGroup);
    rightColumn->addStretch(1);
    columns->addLayout(rightColumn, 2);
    controlScroll->setWidget(body);
    m_tabs->addTab(controlScroll, QStringLiteral("底盘控制"));
    m_tabs->addTab(buildConfigurationPage(), QStringLiteral("小车配置"));
    if (auto *contentTabs = m_tabs->findChild<QTabBar *>())
        contentTabs->hide();
    connect(headerTabs, &QTabBar::currentChanged, this, [this](int index) {
        if (m_tabs && m_tabs->currentIndex() != index)
            m_tabs->setCurrentIndex(index);
    });
    connect(m_tabs, &QTabWidget::currentChanged, headerTabs, &QTabBar::setCurrentIndex);
    connect(m_tabs, &QTabWidget::currentChanged, this, [this](int) {
        QTimer::singleShot(0, this, [this] { refreshVisibleUi(); });
    });
    root->addWidget(m_tabs, 1);

    connect(m_connectAllButton, &QPushButton::clicked,
            this, &RobotControlPanel::connectAllConfiguredDevices);
    connect(disconnectAll, &QPushButton::clicked,
            this, &RobotControlPanel::disconnectAllDevices);
    connect(m_autoConnectCheck, &QCheckBox::toggled,
            this, &RobotControlPanel::persistAutoConnectSetting);
    connect(m_enableButton, &QPushButton::clicked, this, [this] { requestEnable(true); });
    connect(m_stopMotionButton, &QPushButton::clicked,
            this, &RobotControlPanel::stopMotion);
    connect(emergency, &QPushButton::clicked, this, &RobotControlPanel::emergencyStop);
    connect(m_autoCorrectionStart, &QPushButton::clicked,
            this, &RobotControlPanel::startAutoCorrection);
    connect(m_autoCorrectionStop, &QPushButton::clicked, this, [this] {
        crawling::AppLogger::write(
            QStringLiteral("CORRECTION.STOP"),
            QStringLiteral("event=correction_stop_requested source=ui_stop_button active=%1 pending=%2")
                .arg(m_autoCorrectionActive ? 1 : 0)
                .arg(m_autoCorrectionStartPending ? 1 : 0));
        stopAutoCorrection();
    });
    connect(m_speedSlider, &QSlider::valueChanged, this, [this](int value) {
        m_speedLabel->setText(QStringLiteral("%1%").arg(value));
    });
    m_jogHoldTimer = new QTimer(this);
    m_jogHoldTimer->setSingleShot(true);
    m_jogHoldTimer->setInterval(3000);
    connect(m_jogHoldTimer, &QTimer::timeout, this, [this, forward, reverse] {
        if (!m_pressedJogButton || !m_pressedJogFlag || !*m_pressedJogFlag)
            return;
        if (m_pressedJogButton != forward && m_pressedJogButton != reverse)
            return;
        m_jogLatched = true;
        m_latchedJogButton = m_pressedJogButton;
        m_latchedJogFlag = m_pressedJogFlag;
        m_latchedJogButton->setProperty("latched", true);
        m_latchedJogButton->style()->unpolish(m_latchedJogButton);
        m_latchedJogButton->style()->polish(m_latchedJogButton);
        m_latchedJogButton->setToolTip(QStringLiteral("已锁定运动，点击其他方向键取消"));
        appendLog(QStringLiteral("方向键长按锁定：松开后继续保持，点击其他方向键取消"));
    });
    const auto bindJog = [this](QPushButton *button, bool *flag) {
        button->setAutoRepeat(false);
        button->setFocusPolicy(Qt::NoFocus);
        button->setToolTip(QStringLiteral("按住3秒可锁定该方向"));
        // 触屏一体机上手指输入不一定被 Qt 合成为鼠标事件（有的屏报成“笔”，
        // 有的触摸被容器吃掉），方向键必须自己接受触摸并走同一套按下/松开
        // 逻辑，否则鼠标能开车、手指按住毫无反应。见 eventFilter。
        button->setAttribute(Qt::WA_AcceptTouchEvents, true);
        button->installEventFilter(this);
        m_jogAxisFlags.insert(button, flag);
        connect(button, &QPushButton::pressed, this,
                [this, button, flag] { beginJog(button, flag); });
        connect(button, &QPushButton::released, this,
                [this, button, flag] { endJog(button, flag); });
    };
    bindJog(forward, &m_forward);
    bindJog(reverse, &m_reverse);
    bindJog(left, &m_left);
    bindJog(right, &m_right);
}

QWidget *RobotControlPanel::buildConfigurationPage()
{
    auto *scroll = new QScrollArea;
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    // 配置页内容放得下也保留纵向滚动条：避免滚动条出现/消失时视口宽度
    // 变化引起文字重新折行、整页组件跳动。
    scroll->setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOn);
    scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    auto *page = new QWidget;
    page->setObjectName(QStringLiteral("robotConfigPage"));
    page->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
    auto *layout = new QHBoxLayout(page);
    layout->setContentsMargins(10, 10, 10, 10);
    layout->setSpacing(10);
    auto *leftColumn = new QVBoxLayout;
    auto *rightColumn = new QVBoxLayout;
    leftColumn->setSpacing(8);
    rightColumn->setSpacing(8);
    leftColumn->setAlignment(Qt::AlignTop);
    rightColumn->setAlignment(Qt::AlignTop);
    // 左列承载 4 个配置组，右列承载 6 个配置组；按 2:3 分配宽度，
    // 避免左列表单占满过多横向空间。
    layout->addLayout(leftColumn, 2);
    layout->addLayout(rightColumn, 3);
    const auto compactGroup = [](QGroupBox *group) {
        group->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Maximum);
        if (group->layout()) {
            group->layout()->setContentsMargins(8, 5, 8, 6);
            group->layout()->setSpacing(4);
        }
    };
    const auto buttonRow = [](std::initializer_list<QPushButton *> buttons) {
        auto *row = new QWidget;
        auto *rowLayout = new QHBoxLayout(row);
        rowLayout->setContentsMargins(0, 0, 0, 0);
        rowLayout->setSpacing(6);
        for (QPushButton *button : buttons)
            rowLayout->addWidget(button, 1);
        return row;
    };
    QList<QCheckBox *> configurationLocks;
    // 锁定是操作端界面偏好：勾选/取消时立刻写进 config/drive_settings.ini，
    // 下次启动由 buildConfigurationPage 末尾统一恢复，避免"重启后又变回未锁定"。
    const auto addConfigurationLock = [&configurationLocks](QGroupBox *group,
                                                           const QString &lockId) {
        auto *row = new QWidget(group);
        auto *rowLayout = new QHBoxLayout(row);
        rowLayout->setContentsMargins(0, 0, 0, 0);
        rowLayout->addStretch();
        auto *lock = new QCheckBox(QStringLiteral("锁定"), row);
        lock->setToolTip(QStringLiteral("勾选后锁定该子项，取消勾选后才能修改参数"));
        rowLayout->addWidget(lock);
        row->setProperty("configLockExempt", true);

        const QString storageKey = QStringLiteral("robotConfigLocks/%1").arg(lockId);
        lock->setProperty("configLockKey", storageKey);

        if (auto *form = qobject_cast<QFormLayout *>(group->layout()))
            form->insertRow(0, row);
        else if (auto *box = qobject_cast<QBoxLayout *>(group->layout()))
            box->insertWidget(0, row);

        configurationLocks.append(lock);
        QObject::connect(lock, &QCheckBox::toggled, group, [group, row, storageKey](bool locked) {
            const auto children = group->findChildren<QWidget *>(
                QString(), Qt::FindDirectChildrenOnly);
            for (QWidget *child : children) {
                if (child == row || child->property("configLockExempt").toBool())
                    continue;
                if (locked) {
                    if (!child->property("configLockWasEnabled").isValid())
                        child->setProperty("configLockWasEnabled", child->isEnabled());
                    child->setEnabled(false);
                } else if (child->property("configLockWasEnabled").isValid()) {
                    child->setEnabled(child->property("configLockWasEnabled").toBool());
                    child->setProperty("configLockWasEnabled", QVariant());
                }
            }
            QSettings persistent(crawling::DriveSettings::persistentFilePath(),
                                 QSettings::IniFormat);
            persistent.setValue(storageKey, locked);
            persistent.sync();
        });
        return lock;
    };

    // 纠偏速度/分段长度/Kp/Kd 与内侧轮最小比例已移到「底盘控制 → 车体控制」
    // 的滑块上，这里只保留与通信、限幅、看门狗相关的配置项。
    auto *adapter = new QGroupBox(QStringLiteral("驱动轮"), page);
    auto *adapterForm = new QFormLayout(adapter);
    m_wheelCommunicationMode = new QComboBox(adapter);
    // 驱动轮电机品牌固定为 MD，通讯方式即协议：MD-can 走 V3.8 CAN 帧，
    // MD-rs485 走 V3.8 的 0x3E 串口帧。
    m_wheelCommunicationMode->addItem(QStringLiteral("MD-can（默认）"),
                                       QStringLiteral("can"));
    m_wheelCommunicationMode->addItem(QStringLiteral("MD-rs485"),
                                       QStringLiteral("rs485"));
    m_wheelCanPort = new QComboBox(adapter);
    m_wheelCanBaud = new QComboBox(adapter);
    for (int baud : {115200, 230400, 460800, 921600})
        m_wheelCanBaud->addItem(QString::number(baud), baud);
    m_wheelCanBitrate = new QComboBox(adapter);
    for (int bitrate : {125000, 250000, 500000, 800000, 1000000})
        m_wheelCanBitrate->addItem(QString::number(bitrate), bitrate);
    m_leftPort = new QComboBox(adapter);
    m_rightPort = new QComboBox(adapter);
    m_leftBaud = new QComboBox(adapter);
    m_rightBaud = new QComboBox(adapter);
    populateBaudRates(m_leftBaud);
    populateBaudRates(m_rightBaud);
    m_leftId = new QSpinBox(adapter);
    m_rightId = new QSpinBox(adapter);
    m_leftId->setRange(1, 32);
    m_rightId->setRange(1, 32);
    m_leftSign = new QComboBox(adapter);
    m_rightSign = new QComboBox(adapter);
    for (QComboBox *box : {m_leftSign, m_rightSign}) {
        box->addItem(QStringLiteral("+1 正向"), 1);
        box->addItem(QStringLiteral("-1 反向"), -1);
    }
    auto *refresh = actionButton(QStringLiteral("刷新串口"));
    auto *connectButton = actionButton(QStringLiteral("连接底盘"), "primary");
    auto *disconnectButton = actionButton(QStringLiteral("断开底盘"));
    adapterForm->addRow(QStringLiteral("驱动轮通信方式"), m_wheelCommunicationMode);
    auto addTransportRow = [adapterForm](const QString &label, QWidget *widget,
                                          QList<QWidget *> *rows) {
        adapterForm->addRow(label, widget);
        if (rows != nullptr) {
            rows->append(adapterForm->labelForField(widget));
            rows->append(widget);
        }
    };
    addTransportRow(QStringLiteral("CAN/SLCAN 串口"), m_wheelCanPort,
                    &m_wheelCanRows);
    addTransportRow(QStringLiteral("CAN 适配器波特率"), m_wheelCanBaud,
                    &m_wheelCanRows);
    addTransportRow(QStringLiteral("CAN 总线波特率"), m_wheelCanBitrate,
                    &m_wheelCanRows);
    addTransportRow(QStringLiteral("左轮串口"), m_leftPort, &m_wheelRs485Rows);
    addTransportRow(QStringLiteral("左轮波特率"), m_leftBaud, &m_wheelRs485Rows);
    // 电机 ID 是整数寻址，必须是整数滑轨（不能出现 1.5 号电机）。
    adapterForm->addRow(QStringLiteral("左轮 ID"), pa1664::ui::paramSliderField(m_leftId));
    adapterForm->addRow(QStringLiteral("左轮方向"), m_leftSign);
    addTransportRow(QStringLiteral("右轮串口"), m_rightPort, &m_wheelRs485Rows);
    addTransportRow(QStringLiteral("右轮波特率"), m_rightBaud, &m_wheelRs485Rows);
    adapterForm->addRow(QStringLiteral("右轮 ID"), pa1664::ui::paramSliderField(m_rightId));
    adapterForm->addRow(QStringLiteral("右轮方向"), m_rightSign);
    adapterForm->addRow(QString(), buttonRow({refresh, connectButton, disconnectButton}));
    connect(refresh, &QPushButton::clicked, this, &RobotControlPanel::refreshPorts);
    connect(connectButton, &QPushButton::clicked, this, &RobotControlPanel::connectDrive);
    connect(disconnectButton, &QPushButton::clicked, this, &RobotControlPanel::disconnectDrive);
    const auto updateWheelTransportUi = [this] {
        const bool can = m_wheelCommunicationMode->currentData().toString() == QStringLiteral("can");
        for (QWidget *widget : m_wheelCanRows) {
            widget->setVisible(can);
        }
        for (QWidget *widget : m_wheelRs485Rows) {
            widget->setVisible(!can);
        }
    };
    connect(m_wheelCommunicationMode, &QComboBox::currentIndexChanged,
            this, [updateWheelTransportUi](int) { updateWheelTransportUi(); });
    updateWheelTransportUi();
    {
        // 驱动轮通信方式在 CAN(3 行) 与 RS485(4 行) 之间切换时行数不同；
        // 分组按两种方式的较高者固定最小高度，切换时下方分组不再上下跳。
        const auto measureHeight = [this, adapter](bool can) {
            for (QWidget *widget : m_wheelCanRows) widget->setVisible(can);
            for (QWidget *widget : m_wheelRs485Rows) widget->setVisible(!can);
            if (adapter->layout()) adapter->layout()->invalidate();
            return adapter->sizeHint().height();
        };
        const int canHeight = measureHeight(true);
        const int rs485Height = measureHeight(false);
        updateWheelTransportUi();
        adapter->setMinimumHeight(qMax(canHeight, rs485Height));
    }
    addConfigurationLock(adapter, QStringLiteral("wheel_adapter"));
    compactGroup(adapter);
    leftColumn->addWidget(adapter);

    auto *mapping = new QGroupBox(QStringLiteral("轮子与底盘几何"), page);
    auto *mappingForm = new QFormLayout(mapping);
    m_wheelRadius = makeDouble(1.0, 500.0, 1.0, 2, mapping);
    m_trackWidth = makeDouble(10.0, 2000.0, 1.0, 1, mapping);
    m_ratio = makeDouble(0.001, 1000.0, 0.01, 4, mapping);
    m_ratio->setToolTip(QStringLiteral("只填写输出轴到车轮的外部传动比；直接带轮填 1，不包含电机内部减速比"));
    mappingForm->addRow(QStringLiteral("轮半径 (mm)"),
                        pa1664::ui::paramSliderField(m_wheelRadius));
    mappingForm->addRow(QStringLiteral("轮距 (mm)"),
                        pa1664::ui::paramSliderField(m_trackWidth));
    mappingForm->addRow(QStringLiteral("输出轴到车轮传动比"),
                        pa1664::ui::paramSliderField(m_ratio));
    addConfigurationLock(mapping, QStringLiteral("chassis_geometry"));
    compactGroup(mapping);
    rightColumn->addWidget(mapping);

    auto *imu = new QGroupBox(QStringLiteral("RIM302 IMU"), page);
    auto *imuForm = new QFormLayout(imu);
    m_imuPort = new QComboBox(imu);
    m_imuBaud = new QComboBox(imu);
    for (int baud : {9600, 19200, 38400, 57600, 115200, 256000})
        m_imuBaud->addItem(QString::number(baud), baud);
    m_imuDivider = new QComboBox(imu);
    for (int divider : {1, 2, 4, 8, 10, 20, 40, 200})
        m_imuDivider->addItem(QStringLiteral("分频 %1").arg(divider), divider);
    auto *imuScan = actionButton(QStringLiteral("连接配置中的 IMU"), "primary");
    auto *imuDisconnect = actionButton(QStringLiteral("断开 IMU"));
    m_imuConfigState = new QLabel(QStringLiteral("未连接"), imu);
    makeStableStatusLabel(m_imuConfigState);
    imuForm->addRow(QStringLiteral("串口"), m_imuPort);
    imuForm->addRow(QStringLiteral("波特率"), m_imuBaud);
    imuForm->addRow(QStringLiteral("输出分频"), m_imuDivider);
    imuForm->addRow(QString(), buttonRow({imuScan, imuDisconnect}));
    imuForm->addRow(QStringLiteral("连接状态"), m_imuConfigState);
    addConfigurationLock(imu, QStringLiteral("imu"));
    connect(imuScan, &QPushButton::clicked, this, &RobotControlPanel::connectConfiguredImu);
    connect(imuDisconnect, &QPushButton::clicked, this, [this] {
        if (m_remoteSession) {
            m_remoteSession->request(QStringLiteral("robot.imu.disconnect"));
        } else if (m_sensorController) {
            QMetaObject::invokeMethod(m_sensorController, "disconnectImu",
                                      Qt::QueuedConnection);
        }
    });
    compactGroup(imu);
    leftColumn->addWidget(imu);

    auto *laser = new QGroupBox(QStringLiteral("MV3DLP 激光相机"), page);
    auto *laserForm = new QFormLayout(laser);
    m_laserSerial = new QLineEdit(laser);
    m_laserSerial->setReadOnly(true);
    m_laserSerial->setPlaceholderText(QStringLiteral("扫描后自动选择"));
    m_laserDevice = new QComboBox(laser);
    auto *laserScan = actionButton(QStringLiteral("扫描激光相机"));
    auto *laserConnect = actionButton(QStringLiteral("连接配置中的激光相机"), "primary");
    auto *laserDisconnect = actionButton(QStringLiteral("断开激光相机"));
    m_laserConfigState = new QLabel(QStringLiteral("未连接"), laser);
    m_laserFrameState = new QLabel(QStringLiteral("暂无帧数据"), laser);
    makeStableStatusLabel(m_laserConfigState);
    makeStableStatusLabel(m_laserFrameState);
    laserForm->addRow(QStringLiteral("当前设备序列号"), m_laserSerial);
    laserForm->addRow(QStringLiteral("已发现设备"), m_laserDevice);
    laserForm->addRow(QString(), buttonRow({laserScan, laserConnect, laserDisconnect}));
    laserForm->addRow(QStringLiteral("连接状态"), m_laserConfigState);
    laserForm->addRow(QStringLiteral("最新帧"), m_laserFrameState);
    connect(laserScan, &QPushButton::clicked, this, [this] {
        if (m_remoteSession) {
            m_remoteSession->request(QStringLiteral("robot.laser.scan"));
        } else if (m_sensorController) {
            QMetaObject::invokeMethod(m_sensorController, "scanCamera",
                                      Qt::QueuedConnection);
        }
    });
    connect(laserConnect, &QPushButton::clicked, this,
            &RobotControlPanel::connectConfiguredLaser);
    connect(laserDisconnect, &QPushButton::clicked, this, [this] {
        if (m_remoteSession) {
            m_remoteSession->request(QStringLiteral("robot.laser.disconnect"));
        } else if (m_sensorController) {
            QMetaObject::invokeMethod(m_sensorController, "disconnectCamera",
                                      Qt::QueuedConnection);
        }
    });
    connect(m_laserDevice, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this](int index) {
        if (index >= 0)
            m_laserSerial->setText(m_laserDevice->itemText(index).section(QStringLiteral(" | "), 0, 0));
    });
    addConfigurationLock(laser, QStringLiteral("laser_camera"));
    compactGroup(laser);
    rightColumn->addWidget(laser);

    auto *usb = new QGroupBox(QStringLiteral("摄像头配置"), page);
    auto *usbOuterLayout = new QVBoxLayout(usb);
    usbOuterLayout->setContentsMargins(8, 12, 8, 8);
    usbOuterLayout->setSpacing(8);
    auto *usb1 = new QGroupBox(QStringLiteral("摄像头 %1").arg(1), usb);
    auto *usbForm1 = new QFormLayout(usb1);
    m_usbCameraUi[0].source = new QComboBox(usb1);
    m_usbCameraUi[0].source->addItem(QStringLiteral("USB 摄像头"),
                                     static_cast<int>(crawling::CameraSource::Usb));
    m_usbCameraUi[0].source->addItem(QStringLiteral("网络摄像头 (RTSP/HTTP)"),
                                     static_cast<int>(crawling::CameraSource::Network));
    m_usbCameraUi[0].device = new QComboBox(usb1);
    m_usbCameraUi[0].device->setCurrentIndex(-1);  // populated by updateUsbDevices().
    m_usbCameraUi[0].networkUrl = new QLineEdit(usb1);
    m_usbCameraUi[0].networkUrl->setPlaceholderText(QStringLiteral("例如 rtsp://192.168.1.50:554/stream 或 http://192.168.1.50/video"));
    m_usbCameraUi[0].fps = new QSpinBox(usb1);
    m_usbCameraUi[0].fps->setRange(1, 120);
    m_usbCameraUi[0].autoConnect = new QCheckBox(QStringLiteral("参与连接全部接口和启动时自动连接"), usb1);
    m_usbCameraUi[0].flipHorizontal = new QCheckBox(QStringLiteral("画面水平翻转"), usb1);
    m_usbCameraUi[0].flipVertical = new QCheckBox(QStringLiteral("画面竖直翻转"), usb1);
    for (QCheckBox *checkBox : {m_usbCameraUi[0].autoConnect, m_usbCameraUi[0].flipHorizontal, m_usbCameraUi[0].flipVertical}) {
        checkBox->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
        checkBox->setMinimumHeight(21);
    }
    m_usbCameraUi[0].scan = actionButton(QStringLiteral("扫描 USB 摄像头"));
    m_usbCameraUi[0].connect = actionButton(QStringLiteral("连接配置中的摄像头"), "primary");
    m_usbCameraUi[0].disconnect = actionButton(QStringLiteral("断开 USB 摄像头"));
    m_usbCameraUi[0].configState = new QLabel(QStringLiteral("未连接"), usb1);
    makeStableStatusLabel(m_usbCameraUi[0].configState);
    usbForm1->addRow(QStringLiteral("连接方式"), m_usbCameraUi[0].source);
    usbForm1->addRow(QStringLiteral("设备"), m_usbCameraUi[0].device);
    usbForm1->addRow(QStringLiteral("网络摄像头地址"), m_usbCameraUi[0].networkUrl);
    usbForm1->addRow(QStringLiteral("帧率 (fps)"),
                     pa1664::ui::paramSliderField(m_usbCameraUi[0].fps));
    usbForm1->addRow(QString(), buttonRow({m_usbCameraUi[0].scan, m_usbCameraUi[0].connect, m_usbCameraUi[0].disconnect}));
    auto *opts1 = new QWidget;
    auto *opts1Layout = new QHBoxLayout(opts1);
    opts1Layout->setContentsMargins(0, 0, 0, 0);
    opts1Layout->setSpacing(14);
    opts1Layout->addWidget(m_usbCameraUi[0].autoConnect);
    opts1Layout->addWidget(m_usbCameraUi[0].flipHorizontal);
    opts1Layout->addWidget(m_usbCameraUi[0].flipVertical);
    opts1Layout->addStretch();
    usbForm1->addRow(QString(), opts1);
    usbForm1->addRow(QStringLiteral("连接状态"), m_usbCameraUi[0].configState);
    const int slotIndex0 = 0;
    connect(m_usbCameraUi[0].source, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this, slotIndex0](int) { updateUsbCameraSourceUi(slotIndex0); });
    connect(m_usbCameraUi[0].scan, &QPushButton::clicked, this, [this] {
        if (m_remoteSession) {
            m_remoteSession->request(QStringLiteral("robot.camera.scan"));
        } else if (m_usbCameraController) {
            QMetaObject::invokeMethod(m_usbCameraController, "scanDevices",
                                      Qt::QueuedConnection);
        }
    });
    connect(m_usbCameraUi[0].connect, &QPushButton::clicked, this, [this, slotIndex0] {
        connectConfiguredUsbCameraSlot(slotIndex0);
    });
    connect(m_usbCameraUi[0].disconnect, &QPushButton::clicked, this, [this, slotIndex0] {
        if (m_remoteSession) {
            m_remoteSession->request(
                QStringLiteral("robot.camera.disconnect"),
                QJsonObject{{QStringLiteral("slot"), slotIndex0}});
        } else if (m_usbCameraController) {
            QMetaObject::invokeMethod(m_usbCameraController, "disconnectCamera",
                                      Qt::QueuedConnection, Q_ARG(int, slotIndex0));
        }
    });
    updateUsbCameraSourceUi(slotIndex0);
    usbOuterLayout->addWidget(usb1);
    compactGroup(usb1);
    auto *usb2 = new QGroupBox(QStringLiteral("摄像头 %1").arg(2), usb);
    auto *usbForm2 = new QFormLayout(usb2);
    m_usbCameraUi[1].source = new QComboBox(usb2);
    m_usbCameraUi[1].source->addItem(QStringLiteral("USB 摄像头"),
                                     static_cast<int>(crawling::CameraSource::Usb));
    m_usbCameraUi[1].source->addItem(QStringLiteral("网络摄像头 (RTSP/HTTP)"),
                                     static_cast<int>(crawling::CameraSource::Network));
    m_usbCameraUi[1].device = new QComboBox(usb2);
    m_usbCameraUi[1].device->setCurrentIndex(-1);  // populated by updateUsbDevices().
    m_usbCameraUi[1].networkUrl = new QLineEdit(usb2);
    m_usbCameraUi[1].networkUrl->setPlaceholderText(QStringLiteral("例如 rtsp://192.168.1.50:554/stream 或 http://192.168.1.50/video"));
    m_usbCameraUi[1].fps = new QSpinBox(usb2);
    m_usbCameraUi[1].fps->setRange(1, 120);
    m_usbCameraUi[1].autoConnect = new QCheckBox(QStringLiteral("参与连接全部接口和启动时自动连接"), usb2);
    m_usbCameraUi[1].flipHorizontal = new QCheckBox(QStringLiteral("画面水平翻转"), usb2);
    m_usbCameraUi[1].flipVertical = new QCheckBox(QStringLiteral("画面竖直翻转"), usb2);
    for (QCheckBox *checkBox : {m_usbCameraUi[1].autoConnect, m_usbCameraUi[1].flipHorizontal, m_usbCameraUi[1].flipVertical}) {
        checkBox->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
        checkBox->setMinimumHeight(21);
    }
    m_usbCameraUi[1].scan = actionButton(QStringLiteral("扫描 USB 摄像头"));
    m_usbCameraUi[1].connect = actionButton(QStringLiteral("连接配置中的摄像头"), "primary");
    m_usbCameraUi[1].disconnect = actionButton(QStringLiteral("断开 USB 摄像头"));
    m_usbCameraUi[1].configState = new QLabel(QStringLiteral("未连接"), usb2);
    makeStableStatusLabel(m_usbCameraUi[1].configState);
    usbForm2->addRow(QStringLiteral("连接方式"), m_usbCameraUi[1].source);
    usbForm2->addRow(QStringLiteral("设备"), m_usbCameraUi[1].device);
    usbForm2->addRow(QStringLiteral("网络摄像头地址"), m_usbCameraUi[1].networkUrl);
    usbForm2->addRow(QStringLiteral("帧率 (fps)"),
                     pa1664::ui::paramSliderField(m_usbCameraUi[1].fps));
    usbForm2->addRow(QString(), buttonRow({m_usbCameraUi[1].scan, m_usbCameraUi[1].connect, m_usbCameraUi[1].disconnect}));
    auto *opts2 = new QWidget;
    auto *opts2Layout = new QHBoxLayout(opts2);
    opts2Layout->setContentsMargins(0, 0, 0, 0);
    opts2Layout->setSpacing(14);
    opts2Layout->addWidget(m_usbCameraUi[1].autoConnect);
    opts2Layout->addWidget(m_usbCameraUi[1].flipHorizontal);
    opts2Layout->addWidget(m_usbCameraUi[1].flipVertical);
    opts2Layout->addStretch();
    usbForm2->addRow(QString(), opts2);
    usbForm2->addRow(QStringLiteral("连接状态"), m_usbCameraUi[1].configState);
    const int slotIndex1 = 1;
    connect(m_usbCameraUi[1].source, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this, slotIndex1](int) { updateUsbCameraSourceUi(slotIndex1); });
    connect(m_usbCameraUi[1].scan, &QPushButton::clicked, this, [this] {
        if (m_remoteSession) {
            m_remoteSession->request(QStringLiteral("robot.camera.scan"));
        } else if (m_usbCameraController) {
            QMetaObject::invokeMethod(m_usbCameraController, "scanDevices",
                                      Qt::QueuedConnection);
        }
    });
    connect(m_usbCameraUi[1].connect, &QPushButton::clicked, this, [this, slotIndex1] {
        connectConfiguredUsbCameraSlot(slotIndex1);
    });
    connect(m_usbCameraUi[1].disconnect, &QPushButton::clicked, this, [this, slotIndex1] {
        if (m_remoteSession) {
            m_remoteSession->request(
                QStringLiteral("robot.camera.disconnect"),
                QJsonObject{{QStringLiteral("slot"), slotIndex1}});
        } else if (m_usbCameraController) {
            QMetaObject::invokeMethod(m_usbCameraController, "disconnectCamera",
                                      Qt::QueuedConnection, Q_ARG(int, slotIndex1));
        }
    });
    updateUsbCameraSourceUi(slotIndex1);
    usbOuterLayout->addWidget(usb2);
    compactGroup(usb2);
    compactGroup(usb);
    // The outer box only wraps the two channel groups, so let it grow with them
    // instead of collapsing to a single row like the leaf configuration groups.
    usb->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
    addConfigurationLock(usb, QStringLiteral("usb_camera"));
    leftColumn->addWidget(usb);

    auto *clamp = new QGroupBox(QStringLiteral("前架电机通信"), page);
    auto *clampForm = new QFormLayout(clamp);
    m_clampSettings = new crawling::ClampMotorSettingsWidget(clamp);
    m_clampSettings->setController(m_clampController);
    clampForm->addRow(m_clampSettings);
    auto *clampSave = actionButton(QStringLiteral("保存前架配置"));
    auto *clampRefresh = actionButton(QStringLiteral("刷新串口"));
    clampForm->addRow(buttonRow({clampSave, clampRefresh}));
    connect(clampSave, &QPushButton::clicked, this, [this] { saveClampSettings(); });
    connect(clampRefresh, &QPushButton::clicked, this,
            &RobotControlPanel::refreshPorts);
    connect(m_clampSettings, &crawling::ClampMotorSettingsWidget::edited,
            this, [this] {
        if (m_remoteSession) {
            m_remoteSession->request(QStringLiteral("robot.clamp.stop"));
        } else if (m_clampController) {
            m_clampController->stop();
        }
        m_clampControls->setEnabled(false);
        m_clampConfigState->setText(QStringLiteral("配置已修改，请保存后控制"));
    });
    if (m_clampController) {
        connect(m_clampController, &crawling::ClampMotorController::settingsChanged,
                this, [this] {
            const crawling::DriveSettings snapshot = m_clampController->settings();
            m_settings.clampMotors = snapshot.clampMotors;
            m_settings.clampMotorSyncEnabled = snapshot.clampMotorSyncEnabled;
            m_clampSettings->setSettings(m_settings.clampMotors);
            for (int axis = 0; axis < 3; ++axis)
                m_clampSettings->setSyncEnabled(axis, m_settings.clampMotorSyncEnabled[axis]);
            pushRemoteMapperMotorLayout(m_settings);
            rebuildRemoteMappingRows();
            m_clampControls->setEnabled(true);
        });
    }
    auto *clampConnect = actionButton(QStringLiteral("连接前架电机"), "primary");
    auto *clampDisconnect = actionButton(QStringLiteral("断开前架电机"));
    m_clampConfigState = new QLabel(QStringLiteral("未连接"), clamp);
    makeStableStatusLabel(m_clampConfigState);
    clampForm->addRow(QString(), buttonRow({clampConnect, clampDisconnect}));
    clampForm->addRow(QStringLiteral("连接状态"), m_clampConfigState);
    m_clampDetectionState = metricLabel(clamp);
    clampForm->addRow(QStringLiteral("检测状态"), m_clampDetectionState);
    connect(clampConnect, &QPushButton::clicked,
            this, &RobotControlPanel::connectConfiguredClampMotor);
    connect(clampDisconnect, &QPushButton::clicked, this, [this] {
        if (m_remoteSession) {
            m_remoteSession->request(QStringLiteral("robot.clamp.disconnect"));
        } else if (m_clampController) {
            QMetaObject::invokeMethod(m_clampController, "disconnectDevice",
                                      Qt::QueuedConnection);
        }
    });
    addConfigurationLock(clamp, QStringLiteral("clamp_motor"));
    compactGroup(clamp);
    rightColumn->addWidget(clamp);

    auto *limits = new QGroupBox(QStringLiteral("速度与同步参数"), page);
    auto *limitsForm = new QFormLayout(limits);
    m_maxWheelSpeed = makeDouble(5.0, 2000.0, 5.0, 1, limits);
    m_maxLinearSpeed = makeDouble(5.0, 2000.0, 5.0, 1, limits);
    m_maxAngularSpeed = makeDouble(0.5, 573.0, 0.5, 1, limits);
    m_maxLinearAcceleration = makeDouble(10.0, 10000.0, 10.0, 1, limits);
    m_maxAngularAcceleration = makeDouble(0.5, 1146.0, 0.5, 1, limits);
    m_syncP = makeDouble(0.0, 5.0, 0.01, 3, limits);
    m_syncI = makeDouble(0.0, 5.0, 0.01, 3, limits);
    m_syncMaxCorrection = makeDouble(1.0, 300.0, 1.0, 1, limits);
    m_syncMinSpeed = makeDouble(1.0, 300.0, 1.0, 1, limits);
    limitsForm->addRow(QStringLiteral("最大轮速 (mm/s)"),
                       wrapWithHint(m_maxWheelSpeed,
                                    QStringLiteral("调大单轮允许更快；调小整体更保守")));
    limitsForm->addRow(QStringLiteral("最大线速度 (mm/s)"),
                       wrapWithHint(m_maxLinearSpeed,
                                    QStringLiteral("调大直行上限更高；调小行驶更保守")));
    limitsForm->addRow(QStringLiteral("最大角速度 (deg/s)"),
                       wrapWithHint(m_maxAngularSpeed,
                                    QStringLiteral("调大转向上限更高；调小转弯更缓")));
    limitsForm->addRow(QStringLiteral("线加速度 (mm/s²)"),
                       wrapWithHint(m_maxLinearAcceleration,
                                    QStringLiteral("调大起停更跟手；调小加减速更平顺")));
    limitsForm->addRow(QStringLiteral("角加速度 (deg/s²)"),
                       wrapWithHint(m_maxAngularAcceleration,
                                    QStringLiteral("调大转向响应更快；调小转向更平顺")));
    limitsForm->addRow(QStringLiteral("同步比例增益 P"),
                       wrapWithHint(m_syncP,
                                    QStringLiteral("调大响应快易抖；调小平滑但滞后")));
    limitsForm->addRow(QStringLiteral("同步积分增益 I"),
                       wrapWithHint(m_syncI,
                                    QStringLiteral("调大消偏差快易过冲；调小更稳收敛慢")));
    limitsForm->addRow(QStringLiteral("同步最大修正量 (mm/s)"),
                       wrapWithHint(m_syncMaxCorrection,
                                    QStringLiteral("调大同步强掉速多；调小修正温和")));
    limitsForm->addRow(QStringLiteral("同步最小受控速度 (mm/s)"),
                       wrapWithHint(m_syncMinSpeed,
                                    QStringLiteral("调大低速不同步；调小低速仍同步")));
    addConfigurationLock(limits, QStringLiteral("speed_limits"));
    compactGroup(limits);
    rightColumn->insertWidget(1, limits);

    auto *safety = new QGroupBox(QStringLiteral("安全看门狗"), page);
    auto *safetyForm = new QFormLayout(safety);
    m_commandTimeout = new QSpinBox(safety);
    m_feedbackTimeout = new QSpinBox(safety);
    m_armingTimeout = new QSpinBox(safety);
    m_laserInputTimeout = new QSpinBox(safety);
    for (QSpinBox *box : {m_commandTimeout, m_feedbackTimeout, m_armingTimeout,
                          m_laserInputTimeout}) {
        box->setRange(100, 10000);
        box->setSuffix(QStringLiteral(" ms"));
    }
    m_feedbackTimeout->setMinimum(crawling::DriveSettings::kMinimumFeedbackTimeoutMs);
    m_armingTimeout->setMinimum(crawling::DriveSettings::kMinimumFeedbackTimeoutMs);
    m_laserInputTimeout->setRange(50, 5000);
    safetyForm->addRow(QStringLiteral("命令超时"),
                       pa1664::ui::paramSliderField(m_commandTimeout));
    safetyForm->addRow(QStringLiteral("反馈超时"),
                       pa1664::ui::paramSliderField(m_feedbackTimeout));
    safetyForm->addRow(QStringLiteral("使能等待超时"),
                       pa1664::ui::paramSliderField(m_armingTimeout));
    safetyForm->addRow(QStringLiteral("激光轮廓输入超时"),
                       pa1664::ui::paramSliderField(m_laserInputTimeout));
    auto *save = actionButton(QStringLiteral("保存并应用全部参数"), "primary");
    save->setProperty("configLockExempt", true);
    safetyForm->addRow(QString(), save);
    addConfigurationLock(safety, QStringLiteral("safety_watchdog"));
    m_laserConfigState->setWordWrap(true);
    m_laserFrameState->setWordWrap(true);
    m_imuConfigState->setWordWrap(true);
    compactGroup(safety);
    leftColumn->addWidget(safety);

    auto *logGroup = new QGroupBox(QStringLiteral("接口日志"), page);
    auto *logLayout = new QVBoxLayout(logGroup);
    m_infoLog = new QPlainTextEdit(logGroup);
    m_infoLog->setReadOnly(true);
    m_infoLog->setMaximumBlockCount(400);
    m_infoLog->setMinimumHeight(170);
    m_infoLog->setMaximumHeight(230);
    logLayout->addWidget(m_infoLog);
    m_logFlushTimer = new QTimer(this);
    m_logFlushTimer->setSingleShot(true);
    m_logFlushTimer->setInterval(150);
    connect(m_logFlushTimer, &QTimer::timeout, this, &RobotControlPanel::flushLogUi);
    compactGroup(logGroup);
    rightColumn->addWidget(logGroup);

    connect(save, &QPushButton::clicked, this, [this, configurationLocks] {
        applyAllConfigurationSettings();
        for (QCheckBox *lock : configurationLocks)
            lock->setChecked(true);
    });
    const auto markDirty = [this] {
        if (m_infoLog)
            m_infoLog->setToolTip(QStringLiteral("参数已修改，点击“保存并应用全部参数”"));
    };
    for (QDoubleSpinBox *box : {m_wheelRadius, m_trackWidth, m_ratio, m_maxWheelSpeed,
                                m_maxLinearSpeed, m_maxAngularSpeed,
                                m_maxLinearAcceleration, m_maxAngularAcceleration,
                                m_syncP, m_syncI,
                                m_syncMaxCorrection, m_syncMinSpeed})
        connect(box, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, markDirty);
    for (ParameterSlider *param : {&m_correctionSpeed, &m_correctionSegment,
                                   &m_correctionKp, &m_correctionKd,
                                   &m_minimumInnerRatio}) {
        if (param->slider)
            connect(param->slider, &QSlider::valueChanged, this, markDirty);
    }
    for (QSpinBox *box : {m_leftId, m_rightId, m_commandTimeout, m_feedbackTimeout,
                          m_armingTimeout, m_laserInputTimeout})
        connect(box, QOverload<int>::of(&QSpinBox::valueChanged), this, markDirty);
    for (QComboBox *box : {m_wheelCommunicationMode, m_wheelCanPort,
                           m_wheelCanBaud, m_wheelCanBitrate, m_leftPort,
                           m_rightPort, m_leftBaud, m_rightBaud, m_leftSign,
                           m_rightSign})
        connect(box, QOverload<int>::of(&QComboBox::currentIndexChanged),
                this, [markDirty](int) { markDirty(); });
    connect(m_autoConnectCheck, &QCheckBox::toggled, this, markDirty);
    for (int slot = 0; slot < crawling::kUsbCameraChannelCount; ++slot) {
        for (QCheckBox *box : {m_usbCameraUi[slot].autoConnect,
                               m_usbCameraUi[slot].flipHorizontal,
                               m_usbCameraUi[slot].flipVertical}) {
            if (box)
                connect(box, &QCheckBox::toggled, this, markDirty);
        }
        if (m_usbCameraUi[slot].fps)
            connect(m_usbCameraUi[slot].fps,
                    QOverload<int>::of(&QSpinBox::valueChanged), this, markDirty);
    }
    for (QPushButton *button : page->findChildren<QPushButton *>()) {
        button->setMinimumHeight(26);
        button->setMaximumHeight(30);
        button->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    }
    // 所有子项都建好后再统一恢复锁定状态：提前恢复会把后面才创建的控件漏掉。
    // 正向遍历即可：本页各锁定组之间没有嵌套关系（摄像头分组只由外层锁统一管）。
    {
        QSettings persistent(crawling::DriveSettings::persistentFilePath(),
                             QSettings::IniFormat);
        QStringList restored;
        for (QCheckBox *lock : configurationLocks) {
            const QString key = lock->property("configLockKey").toString();
            if (key.isEmpty() || !persistent.value(key, false).toBool())
                continue;
            lock->setChecked(true);
            restored.append(key.section(QLatin1Char('/'), -1));
        }
        if (!restored.isEmpty()) {
            crawling::AppLogger::write(
                QStringLiteral("ROBOT.CONFIG"),
                QStringLiteral("event=restore_locks groups=%1")
                    .arg(restored.join(QLatin1Char(','))));
        }
    }
    scroll->setWidget(page);
    return scroll;
}

void RobotControlPanel::loadSettings()
{
    QSettings persistent(crawling::DriveSettings::persistentFilePath(),
                         QSettings::IniFormat);
    m_settings = crawling::DriveSettings::load(persistent);
    settingsToUi(m_settings);
    if (m_clampController)
        m_clampController->setSettings(m_settings);
    m_clampControls->setEnabled(true);
    loadProfileWeldTuning();
    loadProfileTemplates();
}

void RobotControlPanel::loadProfileWeldTuning()
{
    QSettings persistent(crawling::DriveSettings::persistentFilePath(),
                         QSettings::IniFormat);
    const auto loadDetectionMode = [this, &persistent] {
        if (!m_profileDetectionMode) return;
        QSignalBlocker blocker(m_profileDetectionMode);
        const int mode = persistent.value(
            QStringLiteral("laserProfileTuning/profileDetectionMode"),
            static_cast<int>(crawling::ProfileDetectionMode::BaselineShoulder)).toInt();
        const int row = m_profileDetectionMode->findData(mode);
        m_profileDetectionMode->setCurrentIndex(row >= 0 ? row : 0);
    };
    const int tuningVersion = persistent.value(
        QStringLiteral("laserProfileTuning/version"), 0).toInt();
    if (tuningVersion < 3) {
        m_profileWeldTuning = crawling::ProfileWeldTuning{};
        persistent.setValue(QStringLiteral("laserProfileTuning/version"), 4);
        persistent.sync();
        if (m_profileDetectionLogCheck) {
            QSignalBlocker blocker(m_profileDetectionLogCheck);
            m_profileDetectionLogCheck->setChecked(persistent.value(
                QStringLiteral("laserProfileTuning/profileDetectionTraceEnabled"),
                false).toBool());
        }
        loadDetectionMode();
        return;
    }
    m_profileWeldTuning.smoothingRadius = persistent.value(
        QStringLiteral("laserProfileTuning/smoothingRadius"), 2).toInt();
    m_profileWeldTuning.baselineEdgeRatio = persistent.value(
        QStringLiteral("laserProfileTuning/baselineEdgeRatio"), 0.10).toDouble();
    m_profileWeldTuning.growNoiseSigma = persistent.value(
        QStringLiteral("laserProfileTuning/growNoiseSigma"), 2.0).toDouble();
    m_profileWeldTuning.seedNoiseSigma = persistent.value(
        QStringLiteral("laserProfileTuning/seedNoiseSigma"), 3.0).toDouble();
    m_profileWeldTuning.minimumWidthRatio = persistent.value(
        QStringLiteral("laserProfileTuning/minimumWidthRatio"), 0.005).toDouble();
    m_profileWeldTuning.minimumSeedCount = persistent.value(
        QStringLiteral("laserProfileTuning/minimumSeedCount"), 2).toInt();
    m_profileWeldTuning.minimumSupportRatio = persistent.value(
        QStringLiteral("laserProfileTuning/minimumSupportRatio"), 0.20).toDouble();
    m_profileWeldTuning.maximumCandidateHoleRatio = persistent.value(
        QStringLiteral("laserProfileTuning/maximumCandidateHoleRatio"), 0.12).toDouble();
    m_profileWeldTuning.maximumInternalHoleRatio = persistent.value(
        QStringLiteral("laserProfileTuning/maximumInternalHoleRatio"), 0.70).toDouble();
    m_profileWeldTuning.shoulderRatio = persistent.value(
        QStringLiteral("laserProfileTuning/shoulderRatio"), 0.002).toDouble();
    m_profileWeldTuning.maximumWidthRatio = persistent.value(
        QStringLiteral("laserProfileTuning/maximumWidthRatio"), 0.75).toDouble();
    if (m_profileDetectionLogCheck) {
        QSignalBlocker blocker(m_profileDetectionLogCheck);
        m_profileDetectionLogCheck->setChecked(persistent.value(
            QStringLiteral("laserProfileTuning/profileDetectionTraceEnabled"),
            false).toBool());
    }
    loadDetectionMode();
}

void RobotControlPanel::persistProfileWeldTuning()
{
    QSettings persistent(crawling::DriveSettings::persistentFilePath(),
                         QSettings::IniFormat);
    persistent.setValue(QStringLiteral("laserProfileTuning/version"), 4);
    persistent.setValue(QStringLiteral("laserProfileTuning/smoothingRadius"),
                        m_profileWeldTuning.smoothingRadius);
    persistent.setValue(QStringLiteral("laserProfileTuning/baselineEdgeRatio"),
                        m_profileWeldTuning.baselineEdgeRatio);
    persistent.setValue(QStringLiteral("laserProfileTuning/growNoiseSigma"),
                        m_profileWeldTuning.growNoiseSigma);
    persistent.setValue(QStringLiteral("laserProfileTuning/seedNoiseSigma"),
                        m_profileWeldTuning.seedNoiseSigma);
    persistent.setValue(QStringLiteral("laserProfileTuning/minimumWidthRatio"),
                        m_profileWeldTuning.minimumWidthRatio);
    persistent.setValue(QStringLiteral("laserProfileTuning/minimumSeedCount"),
                        m_profileWeldTuning.minimumSeedCount);
    persistent.setValue(QStringLiteral("laserProfileTuning/minimumSupportRatio"),
                        m_profileWeldTuning.minimumSupportRatio);
    persistent.setValue(QStringLiteral("laserProfileTuning/maximumCandidateHoleRatio"),
                        m_profileWeldTuning.maximumCandidateHoleRatio);
    persistent.setValue(QStringLiteral("laserProfileTuning/maximumInternalHoleRatio"),
                        m_profileWeldTuning.maximumInternalHoleRatio);
    persistent.setValue(QStringLiteral("laserProfileTuning/shoulderRatio"),
                        m_profileWeldTuning.shoulderRatio);
    persistent.setValue(QStringLiteral("laserProfileTuning/maximumWidthRatio"),
                        m_profileWeldTuning.maximumWidthRatio);
    if (m_profileDetectionMode)
        persistent.setValue(QStringLiteral("laserProfileTuning/profileDetectionMode"),
                            m_profileDetectionMode->currentData().toInt());
    persistent.sync();
}

void RobotControlPanel::applyProfileWeldTuning()
{
    if (!m_correctionController)
        return;
    const crawling::ProfileWeldTuning tuning = m_profileWeldTuning;
    QMetaObject::invokeMethod(m_correctionController,
        [controller = m_correctionController, tuning] {
            controller->setProfileTuning(tuning);
        }, Qt::QueuedConnection);
}

void RobotControlPanel::loadProfileTemplates()
{
    QSettings persistent(crawling::DriveSettings::persistentFilePath(),
                         QSettings::IniFormat);
    m_profileTemplates.clear();
    const int count = persistent.value(QStringLiteral("laserProfileTemplates/count"), 0)
                          .toInt();
    for (int index = 0; index < count; ++index) {
        const QString prefix = QStringLiteral("laserProfileTemplates/%1/").arg(index);
        crawling::ProfileWeldTemplate profileTemplate;
        profileTemplate.name = persistent.value(prefix + QStringLiteral("name")).toString();
        const QStringList encoded = persistent.value(prefix + QStringLiteral("shape")).toStringList();
        for (const QString &value : encoded)
            profileTemplate.normalizedShape.append(value.toFloat());
        profileTemplate.widthRatio = persistent.value(prefix + QStringLiteral("widthRatio"), 0.0)
                                         .toDouble();
        profileTemplate.peakRatio = persistent.value(prefix + QStringLiteral("peakRatio"), -1.0)
                                        .toDouble();
        if (!std::isfinite(profileTemplate.peakRatio) ||
            profileTemplate.peakRatio < 0.0 || profileTemplate.peakRatio > 1.0) {
            int peak = 0;
            for (int sample = 1; sample < profileTemplate.normalizedShape.size(); ++sample) {
                if (profileTemplate.normalizedShape[sample] >
                    profileTemplate.normalizedShape[peak])
                    peak = sample;
            }
            profileTemplate.peakRatio = profileTemplate.normalizedShape.isEmpty()
                ? 0.5 : double(peak) /
                    std::max(1, static_cast<int>(profileTemplate.normalizedShape.size()) - 1);
        }
        profileTemplate.minimumWidthScale = persistent.value(
            prefix + QStringLiteral("minimumWidthScale"), 0.20).toDouble();
        profileTemplate.maximumWidthScale = persistent.value(
            prefix + QStringLiteral("maximumWidthScale"), 5.00).toDouble();
        profileTemplate.minimumSimilarity = persistent.value(
            prefix + QStringLiteral("minimumSimilarity"), 0.85).toDouble();
        profileTemplate.enabled = persistent.value(prefix + QStringLiteral("enabled"), true)
                                      .toBool();
        if (profileTemplate.normalizedShape.size() >= 41 &&
            profileTemplate.widthRatio > 0.0 &&
            profileTemplate.maximumWidthScale >= profileTemplate.minimumWidthScale) {
            if (profileTemplate.name.trimmed().isEmpty())
                profileTemplate.name = QStringLiteral("焊道模板 %1").arg(index + 1);
            m_profileTemplates.append(profileTemplate);
        }
    }
}

void RobotControlPanel::persistProfileTemplates()
{
    QSettings persistent(crawling::DriveSettings::persistentFilePath(),
                         QSettings::IniFormat);
    persistent.remove(QStringLiteral("laserProfileTemplates"));
    persistent.setValue(QStringLiteral("laserProfileTemplates/count"),
                        m_profileTemplates.size());
    for (int index = 0; index < m_profileTemplates.size(); ++index) {
        const crawling::ProfileWeldTemplate &profileTemplate = m_profileTemplates[index];
        const QString prefix = QStringLiteral("laserProfileTemplates/%1/").arg(index);
        QStringList encoded;
        encoded.reserve(profileTemplate.normalizedShape.size());
        for (float value : profileTemplate.normalizedShape)
            encoded.append(QString::number(value, 'g', 9));
        persistent.setValue(prefix + QStringLiteral("name"), profileTemplate.name);
        persistent.setValue(prefix + QStringLiteral("shape"), encoded);
        persistent.setValue(prefix + QStringLiteral("widthRatio"), profileTemplate.widthRatio);
        persistent.setValue(prefix + QStringLiteral("peakRatio"), profileTemplate.peakRatio);
        persistent.setValue(prefix + QStringLiteral("minimumWidthScale"),
                            profileTemplate.minimumWidthScale);
        persistent.setValue(prefix + QStringLiteral("maximumWidthScale"),
                            profileTemplate.maximumWidthScale);
        persistent.setValue(prefix + QStringLiteral("minimumSimilarity"),
                            profileTemplate.minimumSimilarity);
        persistent.setValue(prefix + QStringLiteral("enabled"), profileTemplate.enabled);
    }
    persistent.sync();
}

void RobotControlPanel::applyProfileTemplates()
{
    if (!m_correctionController)
        return;
    const QVector<crawling::ProfileWeldTemplate> templates = m_profileTemplates;
    QMetaObject::invokeMethod(m_correctionController,
        [controller = m_correctionController, templates] {
            controller->setProfileTemplates(templates);
        }, Qt::QueuedConnection);
}

void RobotControlPanel::showProfileTemplateDialog()
{
    if (m_profileTemplateDialog) {
        m_profileTemplateDialog->raise();
        m_profileTemplateDialog->activateWindow();
        return;
    }
    auto *dialog = new QDialog(this);
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->setModal(false);
    m_profileTemplateDialog = dialog;
    dialog->setWindowTitle(QStringLiteral("焊道轮廓模板"));
    dialog->setMinimumSize(700, 620);
    dialog->resize(760, 700);
    auto *layout = new QVBoxLayout(dialog);
    auto *description = new QLabel(
        QStringLiteral("先在 X/Z 图中按住鼠标拖出红色框选焊道区域，再采集模板。"
                       "框选采集不要求当前已经识别成功。所有数值参数均可用滑块调整。"), dialog);
    description->setWordWrap(true);
    layout->addWidget(description);

    auto *selector = new QComboBox(dialog);
    layout->addWidget(selector);
    auto *form = new QFormLayout;
    const auto slider = [dialog](int minimum, int maximum, int initial,
                                 int decimals, double scale) {
        auto *container = new QWidget(dialog);
        auto *row = new QHBoxLayout(container);
        row->setContentsMargins(0, 0, 0, 0);
        auto *control = new pa1664::ui::TouchSlider(Qt::Horizontal, container);
        control->setMinimumHeight(38);
        control->setMaximumHeight(38);
        auto *value = new QLabel(container);
        value->setMinimumWidth(62);
        control->setRange(minimum, maximum);
        control->setValue(std::clamp(initial, minimum, maximum));
        const auto updateValue = [control, value, decimals, scale] {
            value->setText(QString::number(control->value() * scale, 'f', decimals));
        };
        QObject::connect(control, &QSlider::valueChanged, container,
                         [updateValue](int) { updateValue(); });
        updateValue();
        row->addWidget(control, 1);
        row->addWidget(value);
        return control;
    };
    auto *name = new QLineEdit(dialog);
    auto *minimumSimilarity = slider(30, 95, 85, 0, 1.0);
    auto *widthTolerance = slider(10, 90, 50, 0, 1.0);
    auto *smoothingRadius = slider(1, 5, m_profileWeldTuning.smoothingRadius, 0, 1.0);
    auto *sensitivity = slider(5, 60,
        int((6.5 - m_profileWeldTuning.growNoiseSigma) * 10), 1, 0.1);
    auto *minimumWidthRatio = slider(1, 100, int(m_profileWeldTuning.minimumWidthRatio * 10000), 2, 0.01);
    auto *candidateHoleRatio = slider(0, 25, int(m_profileWeldTuning.maximumCandidateHoleRatio * 100), 0, 1.0);
    auto *maximumWidthRatio = slider(10, 90,
        int(m_profileWeldTuning.maximumWidthRatio * 100), 0, 1.0);
    auto *enabled = new QCheckBox(QStringLiteral("匹配时启用此模板"), dialog);
    form->addRow(QStringLiteral("模板名称"), name);
    form->addRow(QStringLiteral("形状匹配严格度 (%)"), minimumSimilarity);
    form->addRow(QStringLiteral("焊道宽度可变化（±%）"), widthTolerance);
    form->addRow(QStringLiteral("去噪强度（越大越平滑）"), smoothingRadius);
    form->addRow(QStringLiteral("低矮拱起灵敏度（越大越敏感）"), sensitivity);
    form->addRow(QStringLiteral("最小拱起宽度 (%)"), minimumWidthRatio);
    form->addRow(QStringLiteral("允许连续缺测跨度 (%)"), candidateHoleRatio);
    form->addRow(QStringLiteral("最大拱起宽度 (%)"), maximumWidthRatio);
    auto *hint = new QLabel(
        QStringLiteral("识别原理：先估计焊道两侧母材高度，再找高于基线的拱起段；"
                       "窄尖峰、宽斜坡、台阶或不连续拱起都会在某个尺度上显著，取最大的异常凸起区域。"
                       "缺测跨度只用于跨过没有数据的区域；轮廓回到母材后分开识别。"
                       "模板匹配模式会用归一化相关校验形状；混合模式由通用检测提供候选、模板做精定位。"), dialog);
    hint->setWordWrap(true);
    layout->addWidget(hint);
    form->addRow(QString(), enabled);
    layout->addLayout(form);
    auto *selectionStatus = new QLabel(dialog);
    selectionStatus->setWordWrap(true);
    selectionStatus->setText(QStringLiteral("请在 X/Z 图上拖拽红框选择焊道区域。"));
    layout->addWidget(selectionStatus);
    auto *status = new QLabel(dialog);
    status->setWordWrap(true);
    layout->addWidget(status);
    auto *buttons = new QHBoxLayout;
    auto *capture = actionButton(QStringLiteral("采集红框区域为模板"), "primary");
    auto *update = actionButton(QStringLiteral("更新匹配参数"));
    auto *reset = actionButton(QStringLiteral("恢复拱起默认值"));
    auto *remove = actionButton(QStringLiteral("删除选中模板"));
    buttons->addWidget(capture);
    buttons->addWidget(update);
    buttons->addWidget(reset);
    buttons->addWidget(remove);
    layout->addLayout(buttons);
    auto *close = new QDialogButtonBox(QDialogButtonBox::Close, dialog);
    close->button(QDialogButtonBox::Close)->setText(QStringLiteral("关闭"));
    layout->addWidget(close);

    const auto applyTuning = [this, smoothingRadius, sensitivity,
                              minimumWidthRatio, candidateHoleRatio,
                              maximumWidthRatio] {
        m_profileWeldTuning.smoothingRadius = smoothingRadius->value();
        m_profileWeldTuning.growNoiseSigma = 6.5 - sensitivity->value() / 10.0;
        m_profileWeldTuning.seedNoiseSigma = m_profileWeldTuning.growNoiseSigma * 1.5;
        m_profileWeldTuning.minimumWidthRatio = minimumWidthRatio->value() / 10000.0;
        m_profileWeldTuning.maximumCandidateHoleRatio = candidateHoleRatio->value() / 100.0;
        m_profileWeldTuning.maximumWidthRatio = maximumWidthRatio->value() / 100.0;
        m_profileWeldTuning.baselineEdgeRatio = 0.10;
        m_profileWeldTuning.minimumSeedCount = 2;
        m_profileWeldTuning.minimumSupportRatio = 0.20;
        m_profileWeldTuning.maximumInternalHoleRatio = 0.70;
        m_profileWeldTuning.shoulderRatio = 0.002;
        persistProfileWeldTuning();
        applyProfileWeldTuning();
    };
    const auto fillTemplate = [this, selector, name, minimumSimilarity,
                               widthTolerance, smoothingRadius, sensitivity,
                               minimumWidthRatio, candidateHoleRatio,
                               maximumWidthRatio, enabled, status] {
        const int index = selector->currentData().toInt();
        smoothingRadius->setValue(m_profileWeldTuning.smoothingRadius);
        sensitivity->setValue(int((6.5 - m_profileWeldTuning.growNoiseSigma) * 10));
        minimumWidthRatio->setValue(int(m_profileWeldTuning.minimumWidthRatio * 10000));
        candidateHoleRatio->setValue(int(m_profileWeldTuning.maximumCandidateHoleRatio * 100));
        maximumWidthRatio->setValue(int(m_profileWeldTuning.maximumWidthRatio * 100));
        if (index < 0 || index >= m_profileTemplates.size()) {
            name->setText(QStringLiteral("焊道模板 %1").arg(m_profileTemplates.size() + 1));
            minimumSimilarity->setValue(85);
            widthTolerance->setValue(50);
            enabled->setChecked(true);
            status->setText(QStringLiteral("尚未建立模板。先在主界面的 X/Z 轮廓上拖拽红框，再采集。"));
            return;
        }
        const crawling::ProfileWeldTemplate &profileTemplate = m_profileTemplates[index];
        name->setText(profileTemplate.name);
        minimumSimilarity->setValue(int(profileTemplate.minimumSimilarity * 100));
        widthTolerance->setValue(std::clamp(
            int(std::max(1.0 - profileTemplate.minimumWidthScale,
                         profileTemplate.maximumWidthScale - 1.0) * 100), 10, 90));
        enabled->setChecked(profileTemplate.enabled);
        status->setText(QStringLiteral("特征点 %1；基准宽度占扫描 %2；启用=%3。"
                                       "纯模板模式要求达到相似度阈值，混合模式用于候选确认。")
                            .arg(profileTemplate.normalizedShape.size())
                            .arg(profileTemplate.widthRatio, 0, 'f', 3)
                            .arg(profileTemplate.enabled ? QStringLiteral("是")
                                                         : QStringLiteral("否")));
    };
    for (QSlider *control : {smoothingRadius, sensitivity, minimumWidthRatio,
                             candidateHoleRatio, maximumWidthRatio}) {
        connect(control, &QSlider::valueChanged, dialog,
                [applyTuning](int) { applyTuning(); });
    }
    connect(reset, &QPushButton::clicked, dialog,
            [minimumSimilarity, widthTolerance, smoothingRadius, sensitivity,
             minimumWidthRatio, candidateHoleRatio, maximumWidthRatio,
             enabled, applyTuning] {
                minimumSimilarity->setValue(85);
                widthTolerance->setValue(50);
                smoothingRadius->setValue(2);
                sensitivity->setValue(45);
                minimumWidthRatio->setValue(50);
                candidateHoleRatio->setValue(12);
                maximumWidthRatio->setValue(75);
                enabled->setChecked(true);
                applyTuning();
            });
    const auto refresh = [this, selector, fillTemplate] {
        const int selected = selector->currentData().toInt();
        QSignalBlocker blocker(selector);
        selector->clear();
        for (int index = 0; index < m_profileTemplates.size(); ++index) {
            const crawling::ProfileWeldTemplate &profileTemplate = m_profileTemplates[index];
            selector->addItem(QStringLiteral("%1%2")
                                  .arg(profileTemplate.enabled ? QStringLiteral("● ")
                                                               : QStringLiteral("○ "))
                                  .arg(profileTemplate.name), index);
        }
        const int row = selector->findData(selected);
        selector->setCurrentIndex(row >= 0 ? row : (selector->count() ? 0 : -1));
        fillTemplate();
    };
    connect(selector, QOverload<int>::of(&QComboBox::currentIndexChanged),
            dialog, [fillTemplate](int) { fillTemplate(); });
    connect(capture, &QPushButton::clicked, dialog,
            [this, name, minimumSimilarity, widthTolerance,
             enabled, applyTuning, refresh, status] {
                if (!m_laserView || !m_laserView->hasTemplateSelection()) {
                    QMessageBox::warning(this, QStringLiteral("请先框选焊道"),
                        QStringLiteral("请保持模板窗口打开，并在主界面 X/Z 轮廓图上拖动鼠标框选焊道区域。"));
                    return;
                }
                crawling::ProfileWeldTemplate profileTemplate =
                    crawling::ProfileWeldDetector::captureTemplate(
                        m_laserView->rawPoints(), m_laserView->templateSelectionMinimumX(),
                        m_laserView->templateSelectionMaximumX(),
                        name->text().trimmed());
                if (profileTemplate.normalizedShape.size() < 41 ||
                    profileTemplate.widthRatio <= 0.0) {
                    QMessageBox::warning(this, QStringLiteral("无法建立模板"),
                        QStringLiteral("红框内没有足够的有效轮廓点。请扩大红框，"
                                       "并保证焊道两侧保留可见的母材轮廓。"));
                    return;
                }
                profileTemplate.name = profileTemplate.name.isEmpty()
                    ? QStringLiteral("焊道模板 %1").arg(m_profileTemplates.size() + 1)
                    : profileTemplate.name;
                profileTemplate.minimumSimilarity = minimumSimilarity->value() / 100.0;
                profileTemplate.minimumWidthScale =
                    1.0 - widthTolerance->value() / 100.0;
                profileTemplate.maximumWidthScale =
                    1.0 + widthTolerance->value() / 100.0;
                profileTemplate.enabled = enabled->isChecked();
                m_profileTemplates.append(profileTemplate);
                applyTuning();
                persistProfileTemplates();
                applyProfileTemplates();
                appendLog(QStringLiteral("已建立焊道模板：%1（相似度 ≥ %2）")
                              .arg(profileTemplate.name)
                              .arg(profileTemplate.minimumSimilarity, 0, 'f', 2));
                refresh();
                m_laserView->clearTemplateSelection();
                status->setText(QStringLiteral("已完成：模板“%1”已采集并启用。可继续调整参数，或关闭窗口。")
                                    .arg(profileTemplate.name));
            });
    connect(update, &QPushButton::clicked, dialog,
            [this, selector, name, minimumSimilarity, widthTolerance,
             enabled, applyTuning, refresh, status] {
                const int index = selector->currentData().toInt();
                if (index < 0 || index >= m_profileTemplates.size()) {
                    status->setText(QStringLiteral("没有可更新的模板，请先采集一个模板。"));
                    return;
                }
                crawling::ProfileWeldTemplate &profileTemplate = m_profileTemplates[index];
                profileTemplate.name = name->text().trimmed().isEmpty()
                    ? QStringLiteral("焊道模板 %1").arg(index + 1) : name->text().trimmed();
                profileTemplate.minimumSimilarity = minimumSimilarity->value() / 100.0;
                profileTemplate.minimumWidthScale =
                    1.0 - widthTolerance->value() / 100.0;
                profileTemplate.maximumWidthScale =
                    1.0 + widthTolerance->value() / 100.0;
                profileTemplate.enabled = enabled->isChecked();
                applyTuning();
                persistProfileTemplates();
                applyProfileTemplates();
                appendLog(QStringLiteral("已更新焊道模板：%1").arg(profileTemplate.name));
                refresh();
                status->setText(QStringLiteral("已完成：模板“%1”的匹配参数已更新并立即生效。")
                                    .arg(profileTemplate.name));
            });
    connect(remove, &QPushButton::clicked, dialog, [this, selector, refresh] {
        const int index = selector->currentData().toInt();
        if (index < 0 || index >= m_profileTemplates.size()) return;
        const QString name = m_profileTemplates[index].name;
        m_profileTemplates.removeAt(index);
        persistProfileTemplates();
        applyProfileTemplates();
        appendLog(QStringLiteral("已删除焊道模板：%1").arg(name));
        refresh();
    });
    if (m_laserView) {
        m_laserView->setTemplateSelectionEnabled(true);
        connect(m_laserView, &RobotProfileView::templateSelectionChanged, dialog,
                [selectionStatus](bool available, double minimumX, double maximumX) {
                    selectionStatus->setText(available
                        ? QStringLiteral("已框选 X=%1 至 %2；可点击“采集红框区域为模板”。")
                              .arg(minimumX, 0, 'f', 2).arg(maximumX, 0, 'f', 2)
                        : QStringLiteral("红框范围过窄，请重新拖拽。"));
                });
    }
    connect(close, &QDialogButtonBox::rejected, dialog,
            [dialog] { dialog->close(); });
    connect(dialog, &QObject::destroyed, this, [this] {
        m_profileTemplateDialog = nullptr;
        if (m_laserView) m_laserView->setTemplateSelectionEnabled(false);
    });
    refresh();
    dialog->show();
    dialog->raise();
    dialog->activateWindow();
}

void RobotControlPanel::applyConfigurationSettings()
{
    applyConfigurationSettingsToHost(false);
}

void RobotControlPanel::applyAllConfigurationSettings()
{
    applyConfigurationSettingsToHost(true);
}

bool RobotControlPanel::applyConfigurationSettingsToHost(bool includeClampSettings)
{
    const crawling::DriveSettings edited = settingsFromUi();
    const bool remoteMode = m_remoteSession && m_remoteLinkReady;
    const QString error = remoteMode ? edited.nonPortValidationError()
                                     : edited.validationError();
    if (!error.isEmpty()) {
        appendLog(error);
        QMessageBox::warning(this, QStringLiteral("配置无效"), error);
        return false;
    }
    saveSettings();
    if (m_remoteSession && m_remoteLinkReady &&
        m_remoteSession->hasCapability(QString::fromLatin1(
            pa1664::remote::kCapabilityRobotControlV1))) {
        // Remote mode: "保存并应用" used to write only the operator-side
        // ini, so watchdog changes never reached the host unless the drive
        // happened to reconnect. robot.connect carries the settings and the
        // host applies them to its controller.
        m_remoteSession->request(
            QStringLiteral("robot.connect"),
            QJsonObject{{QStringLiteral("settings"),
                         pa1664::remote::driveSettingsToJson(m_settings)}});
        if (includeClampSettings) {
            // 前架参数不随 robot.connect 应用到夹爪控制器，另发「保存前架配置」
            // 同一条 robot.clamp.settings.update 路径，让「保存并应用全部参数」
            // 真正保存并应用全部小车配置（含前架电机）。
            m_remoteSession->request(
                QStringLiteral("robot.clamp.settings.update"),
                QJsonObject{{QStringLiteral("settings"),
                             pa1664::remote::driveSettingsToJson(m_settings)}});
            appendLog(QStringLiteral("已把全部小车配置（含前架电机）下发到小车主机"));
        } else {
            appendLog(QStringLiteral("已把纠偏参数与底盘配置下发到小车主机"));
        }
    } else if (m_connected) {
        connectConfiguredDevices();
    }
    return true;
}

void RobotControlPanel::saveSettings()
{
    const crawling::DriveSettings current = settingsFromUi();
    // In remote mode the serial ports belong to the robot host. Rejecting the
    // whole save because this PC has no COM8 made the imported host
    // configuration (clamp axes, camera sources) revert on every restart.
    const bool remoteMode = m_remoteSession && m_remoteLinkReady;
    const QString error = remoteMode ? current.nonPortValidationError()
                                     : current.validationError();
    if (!error.isEmpty()) {
        appendLog(error);
        return;
    }
    QSettings persistent(crawling::DriveSettings::persistentFilePath(),
                         QSettings::IniFormat);
    current.save(persistent);
    persistent.setValue(QStringLiteral("laserCorrection/speed"),
                        m_correctionSpeed.number() / kMillimetersPerMeter);
    persistent.setValue(QStringLiteral("laserCorrection/segmentLength"),
                        m_correctionSegment.number() / kMillimetersPerMeter);
    persistent.setValue(QStringLiteral("laserCorrection/kp"),
                        m_correctionKp.number());
    persistent.setValue(QStringLiteral("laserCorrection/kd"),
                        m_correctionKd.number());
    persistent.setValue(QStringLiteral("laserCorrection/imageTimeoutMs"),
                        m_laserInputTimeout->value());
    persistent.sync();
    if (persistent.status() != QSettings::NoError) {
        appendLog(QStringLiteral("小车配置保存失败"));
        return;
    }
    m_settings = current;
    if (m_clampController)
        m_clampController->setSettings(m_settings);
    pushRemoteMapperMotorLayout(m_settings);
    rebuildRemoteMappingRows();
    m_clampControls->setEnabled(true);
    appendLog(QStringLiteral("小车配置已保存"));
}

void RobotControlPanel::restoreSettings()
{
    loadSettings();
    if (m_correctionController && m_profileDetectionMode) {
        const auto mode = static_cast<crawling::ProfileDetectionMode>(
            m_profileDetectionMode->currentData().toInt());
        QMetaObject::invokeMethod(
            m_correctionController,
            [controller = m_correctionController, mode] {
                controller->setProfileDetectionMode(mode);
            }, Qt::QueuedConnection);
    }
    applyProfileWeldTuning();
    applyProfileTemplates();
    appendLog(QStringLiteral("已恢复保存的小车配置"));
}

crawling::DriveSettings RobotControlPanel::settingsFromUi() const
{
    crawling::DriveSettings value = m_settings;
    const auto comboText = [](const QComboBox *box, const QString &fallback) {
        const QString result = box ? box->currentData().toString().trimmed() : QString();
        return result.isEmpty() ? fallback : result;
    };
    const auto comboInt = [](const QComboBox *box, int fallback) {
        return box && box->currentIndex() >= 0 ? box->currentData().toInt() : fallback;
    };
    value.leftMotorSerialPort = comboText(m_leftPort, value.leftMotorSerialPort);
    value.rightMotorSerialPort = comboText(m_rightPort, value.rightMotorSerialPort);
    value.leftMotorBaudRate = comboInt(m_leftBaud, value.leftMotorBaudRate);
    value.rightMotorBaudRate = comboInt(m_rightBaud, value.rightMotorBaudRate);
    value.leftMotorId = m_leftId->value();
    value.rightMotorId = m_rightId->value();
    value.leftMotorSign = comboInt(m_leftSign, value.leftMotorSign);
    value.rightMotorSign = comboInt(m_rightSign, value.rightMotorSign);
    value.wheelCommunicationMode =
        m_wheelCommunicationMode->currentData().toString() == QStringLiteral("rs485")
            ? crawling::WheelCommunicationMode::Rs485
            : crawling::WheelCommunicationMode::Can;
    value.wheelCanSerialPort = comboText(m_wheelCanPort, value.wheelCanSerialPort);
    value.wheelCanSerialBaudRate = comboInt(m_wheelCanBaud, value.wheelCanSerialBaudRate);
    value.wheelCanBitrate = comboInt(m_wheelCanBitrate, value.wheelCanBitrate);
    value.imuSerialPort = comboText(m_imuPort, value.imuSerialPort);
    value.imuBaudRate = comboInt(m_imuBaud, value.imuBaudRate);
    value.imuOutputDivider = comboInt(m_imuDivider, value.imuOutputDivider);
    // The serial number is selected from the discovery list, never typed by hand.
    value.laserSerialNumber = m_laserSerial->text().trimmed();
        for (int slot = 0; slot < crawling::kUsbCameraChannelCount; ++slot) {
        const auto& ui = m_usbCameraUi[slot];
        auto& cam = value.usbCameras[slot];
        if (ui.source && ui.source->currentIndex() >= 0)
            cam.cameraSource = static_cast<crawling::CameraSource>(ui.source->currentData().toInt());
        cam.usbCameraDeviceIndex = (ui.device && ui.device->currentIndex() >= 0)
                                       ? ui.device->currentData().toInt() : -1;
        cam.networkCameraUrl = ui.networkUrl ? ui.networkUrl->text().trimmed() : QString();
        cam.usbCameraFps = ui.fps ? ui.fps->value() : 30;
        cam.usbCameraAutoConnect = ui.autoConnect && ui.autoConnect->isChecked();
        cam.usbCameraFlipHorizontal = ui.flipHorizontal && ui.flipHorizontal->isChecked();
        cam.usbCameraFlipVertical = ui.flipVertical && ui.flipVertical->isChecked();
    }
    value.autoConnectOnStartup = m_autoConnectCheck->isChecked();
    value.manualJogPercent = m_speedSlider->value();
    value.clampMotors = m_clampSettings->settings();
    for (int axis = 0; axis < 3; ++axis) value.clampMotorSyncEnabled[axis] = m_clampSettings->syncEnabled(axis);
    value.wheelRadiusM = m_wheelRadius->value() / kMillimetersPerMeter;
    value.trackWidthM = m_trackWidth->value() / kMillimetersPerMeter;
    value.motorOutputToWheelRatio = m_ratio->value();
    value.maximumWheelSpeedMps = m_maxWheelSpeed->value() / kMillimetersPerMeter;
    value.maximumLinearSpeedMps = m_maxLinearSpeed->value() / kMillimetersPerMeter;
    value.maximumAngularSpeedRadps = m_maxAngularSpeed->value() * kRadiansPerDegree;
    value.maximumLinearAccelerationMps2 = m_maxLinearAcceleration->value() / kMillimetersPerMeter;
    value.maximumAngularAccelerationRadps2 = m_maxAngularAcceleration->value() * kRadiansPerDegree;
    value.minimumInnerWheelRatio = m_minimumInnerRatio.number();
    value.commandTimeoutMs = m_commandTimeout->value();
    value.feedbackTimeoutMs = m_feedbackTimeout->value();
    value.armingTimeoutMs = m_armingTimeout->value();
    value.synchronizer.proportionalGain = m_syncP->value();
    value.synchronizer.integralGain = m_syncI->value();
    value.synchronizer.maximumCorrectionMps = m_syncMaxCorrection->value() / kMillimetersPerMeter;
    value.synchronizer.minimumControlledSpeedMps = m_syncMinSpeed->value() / kMillimetersPerMeter;
    return value;
}

// 参数"自己变回去"时，只靠日志里的来源名去定位是哪条消息带回了旧值：
// 外设快照（robot.clamp.settingsChanged / host.peripheralsClaimed）、
// 底盘快照（host.ready / host.sessionClaimed / robot.snapshot）都在这里留痕。
void RobotControlPanel::logGeometryOverride(
    const QString &source, const crawling::DriveSettings &before,
    const crawling::DriveSettings &after)
{
    const auto same = [](double a, double b) {
        return qFuzzyCompare(a + 1.0, b + 1.0);
    };
    if (same(before.wheelRadiusM, after.wheelRadiusM) &&
        same(before.trackWidthM, after.trackWidthM) &&
        same(before.motorOutputToWheelRatio, after.motorOutputToWheelRatio))
        return;
    appendLog(QStringLiteral("底盘几何被远程配置覆盖 source=%1 轮半径 %2→%3 mm "
                            "轮距 %4→%5 mm 传动比 %6→%7")
                  .arg(source.isEmpty() ? QStringLiteral("(unknown)") : source)
                  .arg(before.wheelRadiusM * 1000.0, 0, 'f', 2)
                  .arg(after.wheelRadiusM * 1000.0, 0, 'f', 2)
                  .arg(before.trackWidthM * 1000.0, 0, 'f', 1)
                  .arg(after.trackWidthM * 1000.0, 0, 'f', 1)
                  .arg(before.motorOutputToWheelRatio, 0, 'f', 4)
                  .arg(after.motorOutputToWheelRatio, 0, 'f', 4));
}

void RobotControlPanel::settingsToUi(const crawling::DriveSettings &settings)
{
    setComboText(m_leftPort, settings.leftMotorSerialPort);
    setComboValue(m_leftBaud, settings.leftMotorBaudRate);
    setComboText(m_rightPort, settings.rightMotorSerialPort);
    setComboValue(m_rightBaud, settings.rightMotorBaudRate);
    setComboValue(m_leftSign, settings.leftMotorSign);
    setComboValue(m_rightSign, settings.rightMotorSign);
    m_leftId->setValue(settings.leftMotorId);
    m_rightId->setValue(settings.rightMotorId);
    setComboValue(m_wheelCommunicationMode,
                  settings.wheelCommunicationMode == crawling::WheelCommunicationMode::Can
                      ? QStringLiteral("can")
                      : QStringLiteral("rs485"));
    setComboText(m_wheelCanPort, settings.wheelCanSerialPort);
    setComboValue(m_wheelCanBaud, settings.wheelCanSerialBaudRate);
    setComboValue(m_wheelCanBitrate, settings.wheelCanBitrate);
    if (m_wheelCommunicationMode != nullptr) {
        const bool can = settings.wheelCommunicationMode ==
                         crawling::WheelCommunicationMode::Can;
        for (QWidget *widget : m_wheelCanRows)
            widget->setVisible(can);
        for (QWidget *widget : m_wheelRs485Rows)
            widget->setVisible(!can);
    }
    setComboText(m_imuPort, settings.imuSerialPort);
    setComboValue(m_imuBaud, settings.imuBaudRate);
    setComboValue(m_imuDivider, settings.imuOutputDivider);
    m_laserSerial->setText(settings.laserSerialNumber);
    for (int slot = 0; slot < crawling::kUsbCameraChannelCount; ++slot) {
        const auto& ui = m_usbCameraUi[slot];
        const auto& cam = settings.usbCameras[slot];
        if (ui.source) {
            const QSignalBlocker blocker(ui.source);
            const int index = ui.source->findData(static_cast<int>(cam.cameraSource));
            ui.source->setCurrentIndex(index >= 0 ? index : 0);
        }
        if (ui.device) {
            const QSignalBlocker blocker(ui.device);
            const int index = ui.device->findData(cam.usbCameraDeviceIndex);
            ui.device->setCurrentIndex(index >= 0 ? index : -1);
        }
        if (ui.networkUrl) ui.networkUrl->setText(cam.networkCameraUrl);
        if (ui.fps) ui.fps->setValue(cam.usbCameraFps);
        if (ui.autoConnect) ui.autoConnect->setChecked(cam.usbCameraAutoConnect);
        if (ui.flipHorizontal) ui.flipHorizontal->setChecked(cam.usbCameraFlipHorizontal);
        if (ui.flipVertical) ui.flipVertical->setChecked(cam.usbCameraFlipVertical);
        updateUsbCameraSourceUi(slot);
    }
    m_autoConnectCheck->setChecked(settings.autoConnectOnStartup);
    m_speedSlider->setValue(settings.manualJogPercent);
    QSettings persistent(crawling::DriveSettings::persistentFilePath(),
                         QSettings::IniFormat);
    m_correctionSpeed.setNumber(
        persistent.value(QStringLiteral("laserCorrection/speed"), 0.005)
            .toDouble() * kMillimetersPerMeter);
    m_correctionSegment.setNumber(
        persistent.value(QStringLiteral("laserCorrection/segmentLength"), 0.03)
            .toDouble() * kMillimetersPerMeter);
    m_correctionKp.setNumber(
        persistent.value(QStringLiteral("laserCorrection/kp"), 3.0).toDouble());
    m_correctionKd.setNumber(
        persistent.value(QStringLiteral("laserCorrection/kd"), 0.12).toDouble());
    m_laserInputTimeout->setValue(
        persistent.value(QStringLiteral("laserCorrection/imageTimeoutMs"), 500)
            .toInt());
    m_clampSettings->setSettings(settings.clampMotors);
    for (int axis = 0; axis < 3; ++axis) m_clampSettings->setSyncEnabled(axis, settings.clampMotorSyncEnabled[axis]);
    // The jog sliders must follow the host layout as well; otherwise the panel
    // keeps addressing axes the host does not have (Y vs Z) and every command
    // comes back as invalid_argument.
    if (m_clampControls)
        m_clampControls->setRemoteSettings(settings.clampMotors,
                                           settings.clampMotorSyncEnabled);
    pushRemoteMapperMotorLayout(settings);
    rebuildRemoteMappingRows();
    m_wheelRadius->setValue(settings.wheelRadiusM * kMillimetersPerMeter);
    m_trackWidth->setValue(settings.trackWidthM * kMillimetersPerMeter);
    m_ratio->setValue(settings.motorOutputToWheelRatio);
    m_maxWheelSpeed->setValue(settings.maximumWheelSpeedMps * kMillimetersPerMeter);
    m_maxLinearSpeed->setValue(settings.maximumLinearSpeedMps * kMillimetersPerMeter);
    m_maxAngularSpeed->setValue(settings.maximumAngularSpeedRadps * kDegreesPerRadian);
    m_maxLinearAcceleration->setValue(settings.maximumLinearAccelerationMps2 * kMillimetersPerMeter);
    m_maxAngularAcceleration->setValue(settings.maximumAngularAccelerationRadps2 * kDegreesPerRadian);
    m_minimumInnerRatio.setNumber(settings.minimumInnerWheelRatio);
    m_commandTimeout->setValue(settings.commandTimeoutMs);
    m_feedbackTimeout->setValue(settings.feedbackTimeoutMs);
    m_armingTimeout->setValue(settings.armingTimeoutMs);
    m_syncP->setValue(settings.synchronizer.proportionalGain);
    m_syncI->setValue(settings.synchronizer.integralGain);
    m_syncMaxCorrection->setValue(settings.synchronizer.maximumCorrectionMps * kMillimetersPerMeter);
    m_syncMinSpeed->setValue(settings.synchronizer.minimumControlledSpeedMps * kMillimetersPerMeter);
    m_speedLabel->setText(QStringLiteral("%1%").arg(settings.manualJogPercent));
}

void RobotControlPanel::refreshPorts()
{
    if (m_remoteSession) {
        if (!m_remoteLinkReady || !m_remoteSession->isReady())
            return;
        if (!m_remoteSession->hasCapability(
                QString::fromLatin1(pa1664::remote::kCapabilityRobotSensorsV1))) {
            appendLog(QStringLiteral("远程主机不支持硬件端口枚举"));
            return;
        }
        m_remoteSession->request(
            QStringLiteral("robot.peripherals.serialPorts"));
        return;
    }

    const auto ports = QSerialPortInfo::availablePorts();
    const auto repopulate = [&ports](QComboBox *box, const QString &selected,
                                     const QString &configured) {
        QSignalBlocker blocker(box);
        box->clear();
        for (const QSerialPortInfo &port : ports) {
            const QString description = port.description().isEmpty()
                                            ? QString()
                                            : QStringLiteral(" (%1)").arg(port.description());
            box->addItem(port.portName() + description, port.portName());
        }
        const QString desired = selected.isEmpty() ? configured : selected;
        if (!desired.isEmpty())
            setComboText(box, desired);
        else
            box->setCurrentIndex(-1);
    };
    const QString selectedLeft = m_leftPort->currentData().toString();
    const QString selectedRight = m_rightPort->currentData().toString();
    const QString selectedWheelCan = m_wheelCanPort->currentData().toString();
    const QString selectedImu = m_imuPort->currentData().toString();
    repopulate(m_leftPort, selectedLeft, m_settings.leftMotorSerialPort);
    repopulate(m_rightPort, selectedRight, m_settings.rightMotorSerialPort);
    repopulate(m_wheelCanPort, selectedWheelCan, m_settings.wheelCanSerialPort);
    repopulate(m_imuPort, selectedImu, m_settings.imuSerialPort);
    m_clampSettings->refreshPorts();
}

void RobotControlPanel::connectDrive()
{
    const auto settings = settingsFromUi();
    const QString error = settings.validationError();
    if (!error.isEmpty()) {
        appendLog(error);
        QMessageBox::warning(this, QStringLiteral("无法连接底盘"), error);
        return;
    }
    m_settings = settings;
    saveSettings();
    if (m_remoteSession) {
        if (!m_remoteLinkReady ||
            !m_remoteSession->hasCapability(
                QString::fromLatin1(pa1664::remote::kCapabilityRobotControlV1))) {
            appendLog(QStringLiteral("远程主机尚未就绪，底盘连接请求未发送"));
            return;
        }
        m_remoteSession->request(
            QStringLiteral("robot.connect"),
            QJsonObject{{QStringLiteral("settings"),
                         pa1664::remote::driveSettingsToJson(m_settings)}});
        appendLog(QStringLiteral("已发送远程底盘连接请求"));
        return;
    }
    requestEnable(false);
    if (m_controller)
        QMetaObject::invokeMethod(m_controller, "connectAdapter",
                                  Qt::QueuedConnection,
                                  Q_ARG(crawling::DriveSettings, m_settings));
}

void RobotControlPanel::disconnectDrive()
{
    if (m_remoteSession) {
        m_remoteSession->clearMotion();
        m_remoteSession->request(QStringLiteral("robot.disconnect"));
        return;
    }
    requestEnable(false);
    if (m_controller)
        QMetaObject::invokeMethod(m_controller, "disconnectAdapter",
                                  Qt::QueuedConnection);
}

void RobotControlPanel::connectAllConfiguredDevices()
{
    connectConfiguredDevices();
}

void RobotControlPanel::connectConfiguredDevices()
{
    m_settings = settingsFromUi();
    saveSettings();
    const bool canMode =
        m_settings.wheelCommunicationMode == crawling::WheelCommunicationMode::Can;
    if ((canMode && m_settings.wheelCanSerialPort.trimmed().isEmpty()) ||
        (!canMode &&
         (m_settings.leftMotorSerialPort.trimmed().isEmpty() ||
          m_settings.rightMotorSerialPort.trimmed().isEmpty()))) {
        appendLog(QStringLiteral("底盘连接已跳过：驱动轮通信端口配置不完整"));
    } else {
        connectDrive();
    }
    connectConfiguredImu();
    connectConfiguredLaser();
    connectConfiguredUsbCamera();
    connectConfiguredClampMotor();
}

void RobotControlPanel::connectConfiguredImu()
{
    m_settings = settingsFromUi();
    saveSettings();
    if (m_settings.imuSerialPort.trimmed().isEmpty()) {
        appendLog(QStringLiteral("IMU 连接已跳过：未配置串口"));
        return;
    }
    if (m_remoteSession) {
        m_remoteSession->request(
            QStringLiteral("robot.imu.connect"),
            QJsonObject{{QStringLiteral("port"), m_settings.imuSerialPort},
                        {QStringLiteral("baudRate"), m_settings.imuBaudRate},
                        {QStringLiteral("outputDivider"),
                         m_settings.imuOutputDivider}});
        return;
    }
    if (m_sensorController)
        QMetaObject::invokeMethod(m_sensorController, "connectImu",
                                  Qt::QueuedConnection,
                                  Q_ARG(QString, m_settings.imuSerialPort),
                                  Q_ARG(int, m_settings.imuBaudRate),
                                  Q_ARG(int, m_settings.imuOutputDivider));
}

void RobotControlPanel::connectConfiguredLaser()
{
    m_settings = settingsFromUi();
    QString serial = m_settings.laserSerialNumber.trimmed();
    if (serial.isEmpty() && m_laserDevice->currentIndex() >= 0) {
        serial = m_laserDevice->currentText()
                     .section(QStringLiteral(" | "), 0, 0)
                     .trimmed();
        if (!serial.isEmpty()) {
            m_settings.laserSerialNumber = serial;
            m_laserSerial->setText(serial);
        }
    }
    saveSettings();
    if (serial.isEmpty()) {
        appendLog(QStringLiteral("未填写激光序列号，将自动连接扫描到的第一台设备"));
    }
    if (m_remoteSession) {
        m_remoteSession->request(
            QStringLiteral("robot.laser.connect"),
            QJsonObject{{QStringLiteral("serialNumber"), serial}});
        return;
    }
    if (m_sensorController)
        QMetaObject::invokeMethod(m_sensorController, "connectCamera",
                                  Qt::QueuedConnection,
                                  Q_ARG(QString, serial));
}

void RobotControlPanel::connectConfiguredUsbCamera()
{
    m_settings = settingsFromUi();
    saveSettings();
    for (int slot = 0; slot < crawling::kUsbCameraChannelCount; ++slot) {
        connectConfiguredUsbCameraSlot(slot);
    }
}

void RobotControlPanel::connectConfiguredUsbCameraSlot(int slot)
{
    if (slot < 0 || slot >= crawling::kUsbCameraChannelCount)
        return;
    m_settings = settingsFromUi();
    saveSettings();
    const auto& cam = m_settings.usbCameras[slot];
    if (!cam.usbCameraAutoConnect) {
        appendLog(QStringLiteral("USB 摄像头 %1 连接已跳过：未勾选自动连接").arg(slot + 1));
        return;
    }
    if (cam.cameraSource == crawling::CameraSource::Network) {
        if (cam.networkCameraUrl.trimmed().isEmpty()) {
            appendLog(QStringLiteral("摄像头 %1 连接已跳过：已选择网络，但地址为空").arg(slot + 1));
            return;
        }
        if (m_remoteSession) {
            m_remoteSession->request(
                QStringLiteral("robot.camera.connect"),
                QJsonObject{{QStringLiteral("slot"), slot},
                            {QStringLiteral("source"), QStringLiteral("network")},
                            {QStringLiteral("url"), cam.networkCameraUrl},
                            {QStringLiteral("flipHorizontal"),
                             cam.usbCameraFlipHorizontal},
                            {QStringLiteral("flipVertical"),
                             cam.usbCameraFlipVertical}});
            pushUsbDisplaySize(slot, true);
            return;
        }
        if (m_usbCameraController)
            QMetaObject::invokeMethod(m_usbCameraController, "connectNetworkCamera",
                                      Qt::QueuedConnection,
                                      Q_ARG(int, slot),
                                      Q_ARG(QString, cam.networkCameraUrl),
                                      Q_ARG(bool, cam.usbCameraFlipHorizontal),
                                      Q_ARG(bool, cam.usbCameraFlipVertical));
        pushUsbDisplaySize(slot, true);
        return;
    }
    if (cam.usbCameraDeviceIndex < 0) {
        appendLog(QStringLiteral("摄像头 %1 连接已跳过：已选择 USB，但未配置设备，请先扫描并选择").arg(slot + 1));
        return;
    }
    if (m_remoteSession) {
        m_remoteSession->request(
            QStringLiteral("robot.camera.connect"),
            QJsonObject{{QStringLiteral("slot"), slot},
                        {QStringLiteral("source"), QStringLiteral("usb")},
                        {QStringLiteral("deviceIndex"),
                         cam.usbCameraDeviceIndex},
                        {QStringLiteral("fps"), cam.usbCameraFps},
                        {QStringLiteral("flipHorizontal"),
                         cam.usbCameraFlipHorizontal},
                        {QStringLiteral("flipVertical"),
                         cam.usbCameraFlipVertical}});
        pushUsbDisplaySize(slot, true);
        return;
    }
    if (m_usbCameraController)
        QMetaObject::invokeMethod(m_usbCameraController, "connectCamera",
                                  Qt::QueuedConnection,
                                  Q_ARG(int, slot),
                                  Q_ARG(int, cam.usbCameraDeviceIndex),
                                  Q_ARG(int, cam.usbCameraFps),
                                  Q_ARG(bool, cam.usbCameraFlipHorizontal),
                                  Q_ARG(bool, cam.usbCameraFlipVertical));
    pushUsbDisplaySize(slot, true);
}

bool RobotControlPanel::saveClampSettings()
{
    crawling::DriveSettings current = m_settings;
    current.clampMotors = m_clampSettings->settings();
    for (int axis = 0; axis < 3; ++axis) current.clampMotorSyncEnabled[axis] = m_clampSettings->syncEnabled(axis);
    const QString error = current.clampValidationError();
    if (!error.isEmpty()) {
        m_clampConfigState->setText(error);
        appendLog(error);
        return false;
    }
    if (m_remoteSession) {
        m_settings.clampMotors = current.clampMotors;
        m_settings.clampMotorSyncEnabled = current.clampMotorSyncEnabled;
        m_clampSettings->setSettings(m_settings.clampMotors);
        for (int axis = 0; axis < 3; ++axis) {
            m_clampSettings->setSyncEnabled(
                axis, m_settings.clampMotorSyncEnabled[axis]);
        }
        m_clampControls->setRemoteSettings(m_settings.clampMotors,
                                           m_settings.clampMotorSyncEnabled);
        pushRemoteMapperMotorLayout(m_settings);
        rebuildRemoteMappingRows();
        m_clampControls->setEnabled(true);
        m_remoteSession->request(
            QStringLiteral("robot.clamp.settings.update"),
            QJsonObject{{QStringLiteral("settings"),
                         pa1664::remote::driveSettingsToJson(m_settings)}});
        appendLog(QStringLiteral("前架配置已下发到主机（含限位设置）"));
        m_clampConfigState->setText(QStringLiteral("正在保存远程前架配置"));
        return true;
    }
    QSettings persistent(crawling::DriveSettings::persistentFilePath(), QSettings::IniFormat);
    auto latest = crawling::DriveSettings::load(persistent);
    latest.clampMotors = current.clampMotors;
    latest.clampMotorSyncEnabled = current.clampMotorSyncEnabled;
    latest.save(persistent);
    persistent.sync();
    if (persistent.status() != QSettings::NoError) {
        appendLog(QStringLiteral("前架配置保存失败"));
        return false;
    }
    m_settings.clampMotors = current.clampMotors;
    m_settings.clampMotorSyncEnabled = current.clampMotorSyncEnabled;
    if (m_clampController) m_clampController->setSettings(current);
    pushRemoteMapperMotorLayout(m_settings);
    rebuildRemoteMappingRows();
    m_clampControls->setEnabled(true);
    m_clampConfigState->setText(QStringLiteral("前架配置已保存"));
    appendLog(QStringLiteral("前架配置已保存"));
    return true;
}

void RobotControlPanel::connectConfiguredClampMotor()
{
    if (!saveClampSettings())
        return;
    if (m_remoteSession) {
        m_remoteSession->request(
            QStringLiteral("robot.clamp.connect"),
            QJsonObject{{QStringLiteral("settings"),
                         pa1664::remote::driveSettingsToJson(m_settings)}});
        return;
    }
    QMetaObject::invokeMethod(m_clampController, "connectDevice", Qt::QueuedConnection);
}

void RobotControlPanel::disconnectAllDevices()
{
    disconnectDrive();
    if (m_remoteSession) {
        m_remoteSession->clearMotion();
        m_remoteSession->request(QStringLiteral("robot.imu.disconnect"));
        m_remoteSession->request(QStringLiteral("robot.laser.disconnect"));
        m_remoteSession->request(QStringLiteral("robot.camera.disconnectAll"));
        m_remoteSession->request(QStringLiteral("robot.clamp.disconnect"));
        appendLog(QStringLiteral("已请求远程断开底盘、前架电机、IMU、激光相机和 USB 摄像头"));
        return;
    }
    if (m_clampController)
        QMetaObject::invokeMethod(m_clampController, "disconnectDevice",
                                  Qt::QueuedConnection);
    if (m_sensorController) {
        QMetaObject::invokeMethod(m_sensorController, "disconnectImu",
                                  Qt::QueuedConnection);
        QMetaObject::invokeMethod(m_sensorController, "disconnectCamera",
                                  Qt::QueuedConnection);
    }
    if (m_usbCameraController) {
        for (int slot = 0; slot < crawling::kUsbCameraChannelCount; ++slot)
            QMetaObject::invokeMethod(m_usbCameraController, "disconnectCamera",
                                      Qt::QueuedConnection, Q_ARG(int, slot));
    }
    appendLog(QStringLiteral("已请求断开底盘、前架电机、IMU、激光相机和 USB 摄像头"));
}

void RobotControlPanel::persistAutoConnectSetting(bool enabled)
{
    m_settings.autoConnectOnStartup = enabled;
    QSettings persistent(crawling::DriveSettings::persistentFilePath(),
                         QSettings::IniFormat);
    m_settings.save(persistent);
    persistent.sync();
}

void RobotControlPanel::setMotion(bool &flag, bool active)
{
    if (m_autoCorrectionActive)
        return;
    flag = active;
    sendMotionCommand();
}

void RobotControlPanel::beginJog(QPushButton *button, bool *flag)
{
    if (!button || !flag)
        return;
    if (m_returning)
        finishReturn(QStringLiteral("手动方向介入，一键返回已中止"), false);
    clearJogLatch();
    m_pressedJogButton = button;
    m_pressedJogFlag = flag;
    m_jogHoldTimer->start();
    setMotion(*flag, true);
}

void RobotControlPanel::endJog(QPushButton *button, bool *flag)
{
    if (!button || !flag)
        return;
    if (m_pressedJogButton == button) {
        m_jogHoldTimer->stop();
        m_pressedJogButton = nullptr;
        m_pressedJogFlag = nullptr;
        if (!m_jogLatched)
            setMotion(*flag, false);
        return;
    }
    if (!m_jogLatched)
        setMotion(*flag, false);
}

void RobotControlPanel::clearJogLatch()
{
    if (m_jogHoldTimer)
        m_jogHoldTimer->stop();
    m_jogLatched = false;
    if (m_latchedJogButton) {
        m_latchedJogButton->setProperty("latched", false);
        m_latchedJogButton->style()->unpolish(m_latchedJogButton);
        m_latchedJogButton->style()->polish(m_latchedJogButton);
        m_latchedJogButton->setToolTip(QStringLiteral("按住3秒可锁定该方向"));
    }
    bool *latchedFlag = m_latchedJogFlag;
    m_latchedJogButton = nullptr;
    m_latchedJogFlag = nullptr;
    if (latchedFlag && *latchedFlag) {
        *latchedFlag = false;
        sendMotionCommand();
    }
}

void RobotControlPanel::clearMotorAlarms()
{
    if (m_remoteSession) {
        if (!m_remoteLinkReady) {
            appendLog(QStringLiteral("远程链路未就绪，清除电机错误请求未发送"));
            return;
        }
        // 驱动轮走底盘服务（0x80 系统复位 / RS485 0x76），夹爪各轴走外设服务
        // （按 mwdCan / mwdRs485 / zdtCan / ttCanopen 各自的清错指令）。
        m_remoteSession->request(QStringLiteral("robot.clearAlarm"));
        m_remoteSession->request(QStringLiteral("robot.clamp.clearAlarm"));
        appendLog(QStringLiteral("已向远程主机发送清除电机错误（驱动轮 + 夹爪各轴）"));
        return;
    }
    if (m_controller) {
        QMetaObject::invokeMethod(m_controller, "clearAlarm", Qt::QueuedConnection);
    }
    if (m_clampController) {
        QMetaObject::invokeMethod(m_clampController, "clearAlarms",
                                  Qt::QueuedConnection);
    }
    appendLog(QStringLiteral("已向本机驱动轮与夹爪电机发送清除错误指令"));
}

void RobotControlPanel::requestEnable(bool enabled)
{
    if (m_remoteSession) {
        if (!m_remoteLinkReady) {
            appendLog(QStringLiteral("远程链路未就绪，底盘使能请求未发送"));
            return;
        }
        m_remoteSession->request(
            QStringLiteral("robot.enable"),
            QJsonObject{{QStringLiteral("enabled"), enabled}});
        return;
    }
    if (m_controller)
        QMetaObject::invokeMethod(m_controller, "requestEnable",
                                  Qt::QueuedConnection, Q_ARG(bool, enabled));
}

void RobotControlPanel::emergencyStop()
{
    if (m_returning)
        finishReturn(QStringLiteral("紧急停止，一键返回已中止"), false);
    crawling::AppLogger::write(
        QStringLiteral("CORRECTION.STOP"),
        QStringLiteral("event=correction_stop_requested source=emergency_stop active=%1 pending=%2")
            .arg(m_autoCorrectionActive ? 1 : 0)
            .arg(m_autoCorrectionStartPending ? 1 : 0));
    stopAutoCorrection();
    clearJogLatch();
    m_forward = m_reverse = m_left = m_right = false;
    for (QSlider *slider : findChildren<QSlider *>(QStringLiteral("clampMotorSpeed"))) {
        const QSignalBlocker blocker(slider);
        slider->setValue(0);
    }
    for (QLabel *label : findChildren<QLabel *>(QStringLiteral("clampMotorSpeedValue")))
        label->setText(QStringLiteral("0 RPM"));
    if (m_remoteSession) {
        m_remoteSession->emergencyStop();
        m_remoteSession->request(QStringLiteral("robot.clamp.stop"));
        appendLog(QStringLiteral("远程急停已通过 UDP/TCP 双通道发送并锁存"));
        return;
    }
    if (m_clampController)
        m_clampController->stop();
    if (m_controller)
        QMetaObject::invokeMethod(m_controller, "emergencyStop",
                                  Qt::QueuedConnection);
    appendLog(QStringLiteral("已紧急停止，底盘进入非使能状态；重新点击“底盘使能”后可继续控制"));
}

void RobotControlPanel::stopMotion()
{
    if (m_remoteSession && m_autoCorrectionStartPending &&
        !m_autoCorrectionActive) {
        stopAutoCorrection();
        return;
    }
    crawling::AppLogger::write(
        QStringLiteral("CORRECTION.STOP"),
        QStringLiteral("event=correction_pause_toggle source=pause_button active=%1 pending=%2 paused=%3")
            .arg(m_autoCorrectionActive ? 1 : 0)
            .arg(m_autoCorrectionStartPending ? 1 : 0)
            .arg(m_autoCorrectionPaused ? 1 : 0));
    setAutoCorrectionPaused(!m_autoCorrectionPaused);
}

void RobotControlPanel::setAutoCorrectionPaused(bool paused)
{
    const bool changed = m_autoCorrectionPaused != paused;
    m_autoCorrectionPaused = paused;
    if (m_stopMotionButton) {
        m_stopMotionButton->setText(paused ? QStringLiteral("继续")
                                           : QStringLiteral("暂停"));
        m_stopMotionButton->setEnabled(m_autoCorrectionActive ||
                                       m_autoCorrectionStartPending);
    }
    if (!changed)
        return;
    if (m_remoteSession &&
        (m_autoCorrectionActive || m_autoCorrectionStartPending)) {
        m_remoteSession->request(
            QStringLiteral("robot.autoCorrection.pause"),
            QJsonObject{{QStringLiteral("paused"), paused}});
    } else if (m_autoCorrectionActive && m_correctionController) {
        QMetaObject::invokeMethod(
            m_correctionController, "setPaused", Qt::QueuedConnection,
            Q_ARG(bool, paused));
    }
    emit autoCorrectionPausedChanged(paused);
}

void RobotControlPanel::sendMotionCommand()
{
    // 纠偏启动准备阶段同样禁止手动通道：启动按钮会清零方向状态，随后的
    // 松键/状态丢失事件会发出最后一个零速 MotionSetpoint 包，在主机端
    // 激活 200 ms 运动租约，租约到期触发的 motion_lease_expired 安全停车
    // 会把刚启动的纠偏一并停止。
    if (m_autoCorrectionActive || m_autoCorrectionStartPending || m_returning)
        return;
    if (m_remoteSession) {
        if (!m_remoteLinkReady || !m_connected) {
            m_remoteSession->clearMotion();
            return;
        }
    } else if (!m_controller) {
        return;
    }
    const auto settings = settingsFromUi();
    const double scale = m_speedSlider->value() / 100.0;
    const int forward = m_forward ? 1 : 0;
    const int reverse = m_reverse ? 1 : 0;
    const int left = m_left ? 1 : 0;
    const int right = m_right ? 1 : 0;
    const double synchronizedLimit =
        crawling::WheelMotorConfig::kMaximumSynchronizedMotorSpeedDps *
        settings.wheelRadiusM * kRadiansPerDegree /
        settings.motorOutputToWheelRatio;
    const double linearLimit = std::min(settings.maximumLinearSpeedMps, synchronizedLimit);
    // 手动通道专用：左转 / 右转的轮面线速度固定为前进 / 后退的 0.5 倍。
    // 原地转向时外轮线速度 = |角速度| * trackWidth / 2，故上限取
    // 0.5 * linearLimit * 2 / trackWidth，并继续受「最大角速度」参数约束。
    // 只影响本函数的手动方向键；自动纠偏走 setCorrectionCommand 独立通道，
    // 既不调用本函数，也不使用这个系数。
    static constexpr double kManualTurnWheelSpeedRatio = 0.5;
    const double manualTurnLimit =
        std::min(settings.maximumAngularSpeedRadps,
                 2.0 * kManualTurnWheelSpeedRatio * linearLimit / settings.trackWidthM);
    const double linear = (forward - reverse) * linearLimit * scale;
    const double angular = (right - left) * manualTurnLimit * scale;
    if (m_remoteSession) {
        if (qFuzzyIsNull(linear) && qFuzzyIsNull(angular))
            m_remoteSession->clearMotion();
        else
            m_remoteSession->setMotion(linear, angular);
        return;
    }
    QMetaObject::invokeMethod(m_controller, "setInputCommand",
                              Qt::QueuedConnection, Q_ARG(double, linear),
                              Q_ARG(double, angular));
}

void RobotControlPanel::updateReturnButtonState()
{
    if (!m_returnButton)
        return;
    const bool available = !m_autoCorrectionActive &&
                           !m_autoCorrectionStartPending && !m_returning &&
                           m_correctionTravelM > kReturnMinTravelM;
    m_returnButton->setEnabled(available || m_returning);
    m_returnButton->setText(m_returning ? QStringLiteral("中止返回")
                                        : QStringLiteral("一键返回纠偏起点"));
    m_returnButton->setToolTip(
        available
            ? QStringLiteral("已记录纠偏净行驶 %1 mm，点击后按轮端里程倒退回出发点")
                  .arg(m_correctionTravelM * kMillimetersPerMeter, 0, 'f', 1)
            : (m_returning ? QStringLiteral("正在倒退，点击可中途停车")
                           : QStringLiteral("纠偏停止并记录到行驶里程后可用")));
}

void RobotControlPanel::oneKeyReturn()
{
    if (m_returning) {
        finishReturn(QStringLiteral("操作员中止一键返回"), false);
        return;
    }
    if (m_autoCorrectionActive || m_autoCorrectionStartPending) {
        appendLog(QStringLiteral("自动纠偏尚未停止，不能一键返回"));
        return;
    }
    if (m_correctionTravelM <= kReturnMinTravelM) {
        appendLog(QStringLiteral("没有可用的纠偏行驶里程，无法一键返回"));
        return;
    }
    if (!m_connected || m_state != crawling::DriveState::Enabled) {
        appendLog(QStringLiteral("底盘未处于使能状态，请先点击“底盘使能”再一键返回"));
        return;
    }
    const auto settings = settingsFromUi();
    const double hostSpeedLimit =
        std::min(settings.maximumLinearSpeedMps, settings.maximumWheelSpeedMps);
    // 一键返回速度与前进自动纠偏保持一致，不再跟随手动速度滑轨。
    const double returnSpeedMps = std::max(
        0.001, std::min(m_correctionSpeed.number() / kMillimetersPerMeter,
                        std::max(0.001, hostSpeedLimit * 0.8)));

    clearJogLatch();
    m_forward = m_left = m_right = false;
    m_reverse = false;
    // 先清掉之前残留的手动运动指令，再切到主机/控制器的返回闭环通道。
    sendMotionCommand();
    m_returnTargetM = m_correctionTravelM;
    m_returnTravelM = 0.0;
    m_returnTelemetryMs = -1;
    m_returnClock.restart();
    m_returning = true;
    updateReturnButtonState();

    crawling::LaserCorrectionSettings correctionSettings;
    correctionSettings.targetSpeedMps =
        m_correctionSpeed.number() / kMillimetersPerMeter;
    correctionSettings.segmentLengthM =
        m_correctionSegment.number() / kMillimetersPerMeter;
    correctionSettings.proportionalGain = m_correctionKp.number();
    correctionSettings.derivativeGain = m_correctionKd.number();
    correctionSettings.imageTimeoutMs = m_laserInputTimeout->value();
    correctionSettings.wheelRadiusM = m_settings.wheelRadiusM;
    correctionSettings.trackWidthM = m_settings.trackWidthM;
    correctionSettings.minimumInnerWheelRatio =
        m_settings.minimumInnerWheelRatio;
    correctionSettings.detector.profileTuning = m_profileWeldTuning;
    correctionSettings.detector.profileTemplates = m_profileTemplates;
    correctionSettings.detector.profileDetectionMode = m_profileDetectionMode
        ? static_cast<crawling::ProfileDetectionMode>(
              m_profileDetectionMode->currentData().toInt())
        : crawling::ProfileDetectionMode::BaselineShoulder;

    if (m_remoteSession) {
        if (!m_remoteLinkReady) {
            finishReturn(QStringLiteral("小车主机链路未就绪，一键返回未启动"),
                         false, false);
            return;
        }
        m_remoteSession->request(
            QStringLiteral("robot.autoCorrection.returnStart"),
            QJsonObject{
                {QStringLiteral("settings"),
                 pa1664::remote::laserCorrectionSettingsToJson(
                     correctionSettings)},
                {QStringLiteral("speedMps"), returnSpeedMps},
                {QStringLiteral("distanceM"), m_returnTargetM}});
    } else if (m_correctionController) {
        QMetaObject::invokeMethod(m_correctionController, "setSettings",
                                  Qt::QueuedConnection,
                                  Q_ARG(crawling::LaserCorrectionSettings,
                                        correctionSettings));
        QMetaObject::invokeMethod(
            m_correctionController, "startReturnToStart", Qt::QueuedConnection,
            Q_ARG(double, returnSpeedMps),
            Q_ARG(double, m_returnTargetM));
    } else {
        finishReturn(QStringLiteral("一键返回控制器未就绪"), false, false);
        return;
    }
    if (m_correctionStatus)
        m_correctionStatus->setText(
            QStringLiteral("一键返回：正在返回上一次纠偏起点"));
    appendLog(QStringLiteral("一键返回已启动：按轮端里程倒退 %1 mm 回到上一次"
                             "自动纠偏起点（识别到焊道时沿焊道纠偏后退）")
                  .arg(m_returnTargetM * kMillimetersPerMeter, 0, 'f', 1));
}

void RobotControlPanel::finishReturn(const QString &reason, bool completed,
                                     bool stopController)
{
    if (!m_returning)
        return;
    const double targetM = m_returnTargetM;
    const double travelledM = m_returnTravelM;
    m_returning = false;
    m_reverse = false;
    m_returnTravelM = 0.0;
    m_returnTelemetryMs = -1;
    const bool wasCompleted = completed;
    if (stopController) {
        if (m_remoteSession) {
            if (m_remoteLinkReady)
                m_remoteSession->request(
                    QStringLiteral("robot.autoCorrection.returnStop"));
        } else if (m_correctionController) {
            QMetaObject::invokeMethod(
                m_correctionController, "requestStop", Qt::QueuedConnection,
                Q_ARG(QString, reason));
        }
    }
    sendMotionCommand();
    if (wasCompleted)
        m_correctionTravelM = 0.0;
    updateReturnButtonState();
    appendLog(reason);
    crawling::AppLogger::write(
        QStringLiteral("CORRECTION.RETURN"),
        QStringLiteral("event=one_key_return completed=%1 target_mm=%2 travelled_mm=%3 reason=%4")
            .arg(wasCompleted ? 1 : 0)
            .arg(targetM * kMillimetersPerMeter, 0, 'f', 1)
            .arg(travelledM * kMillimetersPerMeter, 0, 'f', 1)
            .arg(reason));
}

void RobotControlPanel::updateTelemetry(const crawling::DriveTelemetry &telemetry)
{
    if (m_telemetryUiClock.isValid() && m_telemetryUiClock.elapsed() < 100)
        return;
    m_telemetryUiClock.restart();

    // 里程直接取轮端速度反馈，与纠偏控制器 integrateWheelMotion 同一路信号：
    // 不改协议、不依赖电机绝对编码器标度。纠偏中的带符号净位移即相对出发点的
    // 位置，首段往返会自动抵消；返回阶段按实际倒退里程闭环停车。
    const qint64 nowMs = m_returnClock.isValid() ? m_returnClock.elapsed() : -1;
    const double meanWheelSpeedMps =
        (telemetry.left.wheelSpeedMps + telemetry.right.wheelSpeedMps) * 0.5;
    if (m_returnTelemetryMs >= 0 && nowMs > m_returnTelemetryMs) {
        const double dt = std::min(0.75, (nowMs - m_returnTelemetryMs) / 1000.0);
        if (m_autoCorrectionActive)
            m_correctionTravelM += meanWheelSpeedMps * dt;
        else if (m_returning)
            m_returnTravelM += std::abs(meanWheelSpeedMps) * dt;
    }
    m_returnTelemetryMs = nowMs;
    if (m_returning) {
        if (!m_connected || m_state != crawling::DriveState::Enabled ||
            telemetry.state == crawling::DriveState::EmergencyStop ||
            telemetry.state == crawling::DriveState::Fault) {
            finishReturn(QStringLiteral("底盘状态变化，一键返回已中止"), false);
        } else if (m_returnClock.elapsed() > kReturnTimeoutMs ||
                   (m_returnTelemetryMs >= 0 &&
                    m_returnClock.elapsed() - m_returnTelemetryMs >
                        kReturnTelemetryTimeoutMs)) {
            finishReturn(QStringLiteral("一键返回遥测中断或超时，已停车"), false);
        }
    }
    updateReturnButtonState();

    m_targetText = QStringLiteral("线速度 %1 mm/s，角速度 %2 deg/s")
                       .arg(telemetry.targetLinearMps * kMillimetersPerMeter, 0, 'f', 1)
                       .arg(telemetry.targetAngularRadps * kDegreesPerRadian, 0, 'f', 1);
    m_appliedText = QStringLiteral("线速度 %1 mm/s，角速度 %2 deg/s")
                        .arg(telemetry.appliedLinearMps * kMillimetersPerMeter, 0, 'f', 1)
                        .arg(telemetry.appliedAngularRadps * kDegreesPerRadian, 0, 'f', 1);
    m_leftWheelText = QStringLiteral("目标 %1，实际 %2 mm/s")
                          .arg(telemetry.leftTargetMps * kMillimetersPerMeter, 0, 'f', 1)
                          .arg(telemetry.left.wheelSpeedMps * kMillimetersPerMeter, 0, 'f', 1);
    m_rightWheelText = QStringLiteral("目标 %1，实际 %2 mm/s")
                           .arg(telemetry.rightTargetMps * kMillimetersPerMeter, 0, 'f', 1)
                           .arg(telemetry.right.wheelSpeedMps * kMillimetersPerMeter, 0, 'f', 1);
    m_feedbackText = QStringLiteral("命令 %1，反馈 %2")
                         .arg(telemetry.commandFresh ? QStringLiteral("正常") : QStringLiteral("超时"))
                         .arg(telemetry.feedbackFresh ? QStringLiteral("正常") : QStringLiteral("超时"));
    m_syncText = QStringLiteral("误差 %1，修正 %2 mm/s")
                     .arg(telemetry.synchronizationError, 0, 'f', 3)
                     .arg(telemetry.synchronizationCorrectionMps * kMillimetersPerMeter, 0, 'f', 1);
    updateInformationDialog();
}

void RobotControlPanel::updateState(crawling::DriveState state, const QString &reason)
{
    m_state = state;
    m_reasonText = reason;
    if (m_stateLabel)
        m_stateLabel->setText(crawling::driveStateText(state));
    if (m_infoState)
        m_infoState->setText(crawling::driveStateText(state));
    if (m_infoReason)
        m_infoReason->setText(reason);
    setStateStyle(state);
    if ((state == crawling::DriveState::Fault
         || state == crawling::DriveState::EmergencyStop)
        && m_autoCorrectionStartPending && !m_autoCorrectionActive) {
        // A safety transition invalidates the one-shot enable-then-correct request.
        // Do not restart correction automatically if the drive later recovers.
        m_autoCorrectionStartPending = false;
        setAutoCorrectionPaused(false);
        if (m_autoCorrectionStart)
            m_autoCorrectionStart->setEnabled(true);
        if (m_autoCorrectionStop)
            m_autoCorrectionStop->setEnabled(false);
        if (m_correctionStatus)
            m_correctionStatus->setText(QStringLiteral("未启动"));
    }
    if (state != crawling::DriveState::Enabled && m_jogLatched)
        clearJogLatch();
    const bool canEnable = m_connected && state != crawling::DriveState::Enabled &&
                           state != crawling::DriveState::Arming;
    m_enableButton->setEnabled(canEnable);
    appendLog(reason);
    emitVehicleStatus();
    if (state == crawling::DriveState::Enabled
        && m_autoCorrectionStartPending
        && !m_autoCorrectionActive) {
        QTimer::singleShot(0, this, &RobotControlPanel::startAutoCorrection);
    }
}

void RobotControlPanel::updateConnection(bool connected, const QString &message)
{
    m_connected = connected;
    if (!connected && m_jogLatched)
        clearJogLatch();
    if (!connected && m_autoCorrectionStartPending && !m_autoCorrectionActive) {
        m_autoCorrectionStartPending = false;
        setAutoCorrectionPaused(false);
        if (m_autoCorrectionStart)
            m_autoCorrectionStart->setEnabled(true);
        if (m_autoCorrectionStop)
            m_autoCorrectionStop->setEnabled(false);
        if (m_correctionStatus)
            m_correctionStatus->setText(QStringLiteral("未启动"));
    }
    m_connectionLabel->setText(connected ? QStringLiteral("适配器已连接")
                                          : QStringLiteral("适配器未连接"));
    if (m_infoConnection)
        m_infoConnection->setText(m_connectionLabel->text());
    updateInformationDialog();
    if (message.isEmpty())
        return;
    appendLog(message);
}

void RobotControlPanel::updateImu(const crawling::ImuSample &sample)
{
    if (m_imuUiClock.isValid() && m_imuUiClock.elapsed() < 100)
        return;
    m_imuUiClock.restart();
    m_imuText = QStringLiteral("姿态 R/P/Y %1 / %2 / %3°；角速度 %4 / %5 / %6°/s")
                    .arg(sample.rollRad * kDegreesPerRadian, 0, 'f', 2)
                    .arg(sample.pitchRad * kDegreesPerRadian, 0, 'f', 2)
                    .arg(sample.yawRad * kDegreesPerRadian, 0, 'f', 2)
                    .arg(sample.gyroXRadps * kDegreesPerRadian, 0, 'f', 2)
                    .arg(sample.gyroYRadps * kDegreesPerRadian, 0, 'f', 2)
                    .arg(sample.gyroZRadps * kDegreesPerRadian, 0, 'f', 2);
    if (m_imuStatus && m_imuStatus->isVisible())
        m_imuStatus->setText(m_imuText);
    updateInformationDialog();
}

void RobotControlPanel::updateImuConnection(bool connected, const QString &message)
{
    m_imuConnected = connected;
    m_imuText = message.isEmpty() ? (connected ? QStringLiteral("已连接")
                                               : QStringLiteral("未连接"))
                                  : message;
    if (m_imuStatus)
        m_imuStatus->setText(m_imuText);
    m_imuConfigState->setText(m_imuText);
    updateInformationDialog();
}

void RobotControlPanel::updateSensorDetection(bool running, const QString &message)
{
    if (!message.isEmpty())
        appendLog(running ? QStringLiteral("设备检测：%1").arg(message) : message);
}

void RobotControlPanel::updateLaserDevices(const QStringList &devices)
{
    const QString configured = m_laserSerial->text().trimmed();
    int selectedIndex = -1;
    {
        QSignalBlocker blocker(m_laserDevice);
        m_laserDevice->clear();
        m_laserDevice->addItems(devices);
        for (int index = 0; index < m_laserDevice->count(); ++index) {
            if (m_laserDevice->itemText(index).section(QStringLiteral(" | "), 0, 0) ==
                configured) {
                selectedIndex = index;
                break;
            }
        }
        if (selectedIndex < 0 && configured.isEmpty() &&
            m_laserDevice->count() > 0) {
            selectedIndex = 0;
        }
        m_laserDevice->setCurrentIndex(selectedIndex);
    }
    if (selectedIndex >= 0) {
        m_laserSerial->setText(
            m_laserDevice->itemText(selectedIndex)
                .section(QStringLiteral(" | "), 0, 0)
                .trimmed());
    }
}

void RobotControlPanel::updateLaserConnection(bool connected, const QString &message)
{
    m_laserConnected = connected;
    m_laserText = message.isEmpty() ? (connected ? QStringLiteral("已连接")
                                                : QStringLiteral("未连接"))
                                    : message;
    if (m_laserStatus)
        m_laserStatus->setText(m_laserText);
    m_laserConfigState->setText(m_laserText);
    updateInformationDialog();
}

void RobotControlPanel::updateLaserFrame(quint32 frame, quint32 width,
                                         quint32 height, quint64 points)
{
    m_laserFrameState->setText(QStringLiteral("帧 #%1，%2 x %3，数据点 %4")
                                   .arg(frame).arg(width).arg(height).arg(points));
}

bool RobotControlPanel::beginProfileDetectionLogSession()
{
    if (m_profileDetectionLogCheck)
        m_profileDetectionLogCheck->setEnabled(false);

    if (m_correctionController) {
        QMetaObject::invokeMethod(
            m_correctionController, "setProfileDetectionTraceEnabled",
            Qt::BlockingQueuedConnection, Q_ARG(bool, false));
    }

    m_profileDetectionLogSessionActive = false;
    if (!m_profileDetectionLogCheck ||
        !m_profileDetectionLogCheck->isChecked()) {
        return false;
    }

    bool writerStarted = false;
    const bool invoked = m_profileDetectionLogWriter &&
        QMetaObject::invokeMethod(
            m_profileDetectionLogWriter,
            [this, &writerStarted] {
                writerStarted = m_profileDetectionLogWriter->beginSession();
            },
            Qt::BlockingQueuedConnection);
    if (!invoked || !writerStarted) {
        appendLog(QStringLiteral(
            "焊道检测计算日志创建失败，本次自动纠偏继续运行但不记录日志"));
        return false;
    }

    const bool traceEnabled = QMetaObject::invokeMethod(
        m_correctionController, "setProfileDetectionTraceEnabled",
        Qt::BlockingQueuedConnection, Q_ARG(bool, true));
    if (!traceEnabled) {
        QMetaObject::invokeMethod(
            m_profileDetectionLogWriter,
            [this] {
                m_profileDetectionLogWriter->endSession(
                    QStringLiteral("trace_enable_failed"));
            },
            Qt::BlockingQueuedConnection);
        appendLog(QStringLiteral(
            "焊道检测计算日志启动失败，本次自动纠偏继续运行但不记录日志"));
        return false;
    }

    m_profileDetectionLogSessionActive = true;
    appendLog(QStringLiteral(
        "焊道检测计算日志已覆盖并开始记录：logs/profile_weld_detection.log"));
    return true;
}

void RobotControlPanel::finishProfileDetectionLogSession(const QString &reason)
{
    if (m_correctionController && m_correctionThread &&
        m_correctionThread->isRunning()) {
        QMetaObject::invokeMethod(
            m_correctionController, "setProfileDetectionTraceEnabled",
            Qt::BlockingQueuedConnection, Q_ARG(bool, false));
    }
    if (m_profileDetectionLogSessionActive && m_profileDetectionLogWriter &&
        m_profileDetectionLogThread && m_profileDetectionLogThread->isRunning()) {
        QMetaObject::invokeMethod(
            m_profileDetectionLogWriter,
            [this, reason] {
                m_profileDetectionLogWriter->endSession(reason);
            },
            Qt::BlockingQueuedConnection);
    }
    m_profileDetectionLogSessionActive = false;
    if (m_profileDetectionLogCheck)
        m_profileDetectionLogCheck->setEnabled(true);
}

void RobotControlPanel::startAutoCorrection()
{
    if (m_returning)
        finishReturn(QStringLiteral("纠偏重新启动，一键返回已中止"), false);
    m_correctionTravelM = 0.0;
    m_returnTargetM = 0.0;
    m_returnTravelM = 0.0;
    m_returnTelemetryMs = -1;
    m_returnClock.restart();
    updateReturnButtonState();
    if (m_remoteSession) {
        const auto fail = [this](const QString &reason) {
            m_autoCorrectionStartPending = false;
            m_autoCorrectionActive = false;
            m_autoCorrectionPaused = false;
            if (m_autoCorrectionStart) m_autoCorrectionStart->setEnabled(true);
            if (m_autoCorrectionStop) m_autoCorrectionStop->setEnabled(false);
            if (m_correctionStatus) m_correctionStatus->setText(reason);
            setAutoCorrectionPaused(false);
            appendLog(QStringLiteral("自动纠偏启动失败：%1").arg(reason));
        };
        if (!m_remoteLinkReady) {
            fail(QStringLiteral("小车主机链路未就绪"));
            return;
        }
        if (!m_connected) {
            fail(QStringLiteral("底盘未连接"));
            return;
        }
        if (m_state == crawling::DriveState::EmergencyStop ||
            m_state == crawling::DriveState::Fault) {
            fail(QStringLiteral("底盘处于紧急停止或安全故障状态，请先重新使能底盘"));
            return;
        }
        if (m_state != crawling::DriveState::Enabled) {
            fail(QStringLiteral("底盘尚未使能，请先点击“底盘使能”"));
            return;
        }
        if (!m_laserConnected) {
            fail(QStringLiteral("激光设备未连接"));
            return;
        }

        crawling::LaserCorrectionSettings settings;
        settings.targetSpeedMps =
            m_correctionSpeed.number() / kMillimetersPerMeter;
        settings.segmentLengthM =
            m_correctionSegment.number() / kMillimetersPerMeter;
        settings.proportionalGain = m_correctionKp.number();
        settings.derivativeGain = m_correctionKd.number();
        settings.imageTimeoutMs = m_laserInputTimeout->value();
        settings.wheelRadiusM = m_settings.wheelRadiusM;
        settings.trackWidthM = m_settings.trackWidthM;
        settings.minimumInnerWheelRatio = m_settings.minimumInnerWheelRatio;
        settings.detector.profileTuning = m_profileWeldTuning;
        settings.detector.profileTemplates = m_profileTemplates;
        settings.detector.profileDetectionMode = m_profileDetectionMode
            ? static_cast<crawling::ProfileDetectionMode>(
                  m_profileDetectionMode->currentData().toInt())
            : crawling::ProfileDetectionMode::BaselineShoulder;

        m_forward = m_reverse = m_left = m_right = false;
        m_autoCorrectionStartPending = true;
        m_autoCorrectionActive = false;
        if (m_autoCorrectionStart) m_autoCorrectionStart->setEnabled(false);
        if (m_autoCorrectionStop) m_autoCorrectionStop->setEnabled(true);
        setAutoCorrectionPaused(false);
        if (m_correctionStatus)
            m_correctionStatus->setText(QStringLiteral("启动准备：等待远程激光轮廓流"));
        m_remoteSession->request(
            QStringLiteral("robot.autoCorrection.start"),
            QJsonObject{{QStringLiteral("settings"),
                         pa1664::remote::laserCorrectionSettingsToJson(settings)}});
        appendLog(QStringLiteral("已请求小车主机启动自动纠偏（速度 %1 mm/s）")
                      .arg(m_correctionSpeed.number(), 0, 'f', 1));
        return;
    }
    if (!m_correctionController || !m_sensorController)
        return;
    if (!m_connected) {
        m_autoCorrectionStartPending = false;
        setAutoCorrectionPaused(false);
        appendLog(QStringLiteral("自动纠偏启动失败：底盘未连接"));
        return;
    }
    if (m_state == crawling::DriveState::EmergencyStop
        || m_state == crawling::DriveState::Fault) {
        m_autoCorrectionStartPending = false;
        setAutoCorrectionPaused(false);
        m_autoCorrectionStart->setEnabled(true);
        m_autoCorrectionStop->setEnabled(false);
        appendLog(QStringLiteral("自动纠偏启动失败：底盘处于紧急停止或安全故障状态，请先重新使能底盘"));
        return;
    }
    if (m_state != crawling::DriveState::Enabled) {
        if (!m_autoCorrectionStartPending) {
            m_autoCorrectionStartPending = true;
            m_autoCorrectionStart->setEnabled(false);
            m_autoCorrectionStop->setEnabled(true);
            setAutoCorrectionPaused(false);
            m_correctionStatus->setText(QStringLiteral("等待底盘使能后启动纠偏"));
            appendLog(QStringLiteral("已请求底盘使能，底盘就绪后自动启动纠偏"));
            QMetaObject::invokeMethod(m_controller, "requestEnable",
                                      Qt::QueuedConnection, Q_ARG(bool, true));
        }
        return;
    }
    if (!m_laserConnected) {
        m_autoCorrectionStartPending = false;
        setAutoCorrectionPaused(false);
        m_autoCorrectionStart->setEnabled(true);
        m_autoCorrectionStop->setEnabled(false);
        appendLog(QStringLiteral("自动纠偏启动失败：激光设备未连接"));
        return;
    }

    crawling::LaserCorrectionSettings settings;
    settings.targetSpeedMps = m_correctionSpeed.number() / kMillimetersPerMeter;
    settings.segmentLengthM = m_correctionSegment.number() / kMillimetersPerMeter;
    settings.proportionalGain = m_correctionKp.number();
    settings.derivativeGain = m_correctionKd.number();
    settings.imageTimeoutMs = m_laserInputTimeout->value();
    settings.wheelRadiusM = m_settings.wheelRadiusM;
    settings.trackWidthM = m_settings.trackWidthM;
    settings.detector.profileTuning = m_profileWeldTuning;
    settings.detector.profileTemplates = m_profileTemplates;
    settings.detector.profileDetectionMode = m_profileDetectionMode
        ? static_cast<crawling::ProfileDetectionMode>(
              m_profileDetectionMode->currentData().toInt())
        : crawling::ProfileDetectionMode::BaselineShoulder;
    settings.minimumInnerWheelRatio = m_settings.minimumInnerWheelRatio;

    const double synchronizedLimit =
        crawling::WheelMotorConfig::kMaximumSynchronizedMotorSpeedDps *
        settings.wheelRadiusM * kRadiansPerDegree /
        m_settings.motorOutputToWheelRatio;
    const double speedLimit =
        std::min({m_settings.maximumLinearSpeedMps,
                  m_settings.maximumWheelSpeedMps, synchronizedLimit});
    if (!std::isfinite(speedLimit) || settings.targetSpeedMps <= 0.0 ||
        settings.targetSpeedMps > speedLimit) {
        appendLog(QStringLiteral("自动纠偏速度超过当前底盘上限，未启动"));
        return;
    }

    beginProfileDetectionLogSession();
    crawling::AppLogger::write(
        QStringLiteral("CORRECTION.START"),
        QStringLiteral(
            "event=start_request state=%1 laser_connected=%2 ui_speed_mmps=%3 "
            "target_speed_mps=%4 segment_mm=%5 kp=%6 kd=%7 speed_limit_mps=%8 "
             "drive_linear_accel_mps2=%9 image_timeout_ms=%10 profile_detection_mode=%11 executable=%12")
            .arg(crawling::driveStateText(m_state))
            .arg(m_laserConnected ? 1 : 0)
            .arg(m_correctionSpeed.number(), 0, 'f', 1)
            .arg(settings.targetSpeedMps, 0, 'f', 6)
            .arg(m_correctionSegment.number(), 0, 'f', 1)
            .arg(settings.proportionalGain, 0, 'f', 3)
            .arg(settings.derivativeGain, 0, 'f', 3)
            .arg(speedLimit, 0, 'f', 6)
            .arg(m_settings.maximumLinearAccelerationMps2, 0, 'f', 4)
             .arg(settings.imageTimeoutMs)
             .arg(static_cast<int>(settings.detector.profileDetectionMode))
            .arg(QCoreApplication::applicationFilePath()));

    m_forward = m_reverse = m_left = m_right = false;
    const bool prestartStopQueued = QMetaObject::invokeMethod(
        m_controller, "setInputCommand", Qt::QueuedConnection,
        Q_ARG(double, 0.0), Q_ARG(double, 0.0));
    crawling::AppLogger::write(
        QStringLiteral("CORRECTION.START"),
        QStringLiteral("event=correction_prestart_stop result=%1 "
                       "reason=clear_previous_manual_motion target_thread=%2")
            .arg(prestartStopQueued ? QStringLiteral("QUEUED")
                                     : QStringLiteral("REJECTED"))
            .arg(reinterpret_cast<quintptr>(m_controller->thread()), 0, 16));
    m_autoCorrectionActive = true;
    m_autoCorrectionStartPending = true;
    m_autoCorrectionStart->setEnabled(false);
    m_autoCorrectionStop->setEnabled(true);
    setAutoCorrectionPaused(false);
    m_correctionStatus->setText(QStringLiteral("启动准备：等待激光轮廓流"));
    QMetaObject::invokeMethod(m_correctionController, "setSettings",
                              Qt::QueuedConnection,
                              Q_ARG(crawling::LaserCorrectionSettings, settings));
    QSettings persistent(crawling::DriveSettings::persistentFilePath(),
                         QSettings::IniFormat);
    persistent.setValue(QStringLiteral("laserCorrection/speed"),
                        settings.targetSpeedMps);
    persistent.setValue(QStringLiteral("laserCorrection/segmentLength"),
                        settings.segmentLengthM);
    persistent.setValue(QStringLiteral("laserCorrection/kp"),
                        settings.proportionalGain);
    persistent.setValue(QStringLiteral("laserCorrection/kd"),
                        settings.derivativeGain);
    persistent.setValue(QStringLiteral("laserCorrection/imageTimeoutMs"),
                        settings.imageTimeoutMs);
    persistent.sync();
    QMetaObject::invokeMethod(m_sensorController, "prepareCorrectionProfile",
                              Qt::QueuedConnection);
    appendLog(QStringLiteral("已请求启动自动纠偏（速度 %1 mm/s，A2 速度闭环），等待激光轮廓流")
                  .arg(m_correctionSpeed.number(), 0, 'f', 1));
}

void RobotControlPanel::stopAutoCorrection()
{
    if (m_remoteSession) {
        const bool wasActive = m_autoCorrectionActive;
        const bool wasPaused = m_autoCorrectionPaused;
        const bool wasPending = m_autoCorrectionStartPending;
        m_autoCorrectionStartPending = false;
        m_autoCorrectionActive = false;
        m_autoCorrectionPaused = false;
        if (m_autoCorrectionStart) m_autoCorrectionStart->setEnabled(true);
        if (m_autoCorrectionStop) m_autoCorrectionStop->setEnabled(false);
        if (wasPaused) emit autoCorrectionPausedChanged(false);
        if (m_correctionStatus)
            m_correctionStatus->setText(QStringLiteral("正在请求主机停止自动纠偏"));
        if (wasActive || wasPending) {
            m_remoteSession->request(
                QStringLiteral("robot.autoCorrection.stop"));
            appendLog(QStringLiteral("已请求小车主机停止自动纠偏"));
        }
        return;
    }
    if (!m_correctionController)
        return;
    m_autoCorrectionStartPending = false;
    const bool wasActive = m_autoCorrectionActive;
    m_autoCorrectionActive = false;
    const bool wasPaused = m_autoCorrectionPaused;
    m_autoCorrectionPaused = false;
    if (wasPaused)
        emit autoCorrectionPausedChanged(false);
    setAutoCorrectionPaused(false);
    finishProfileDetectionLogSession(QStringLiteral("operator_stop"));
    m_autoCorrectionStart->setEnabled(true);
    m_autoCorrectionStop->setEnabled(false);
    QMetaObject::invokeMethod(m_correctionController, "setEnabled",
                              Qt::QueuedConnection, Q_ARG(bool, false));
    if (m_sensorController)
        QMetaObject::invokeMethod(m_sensorController, "restoreOriginalPreview",
                                  Qt::QueuedConnection);
    if (wasActive)
        appendLog(QStringLiteral("自动纠偏已停止"));
    if (m_correctionStatus)
        m_correctionStatus->setText(QStringLiteral("未启动"));
}

void RobotControlPanel::updateCorrectionStatus(
    const crawling::LaserCorrectionStatus &status)
{
    if (status.returnToStart) {
        // 一键返回走独立的返回闭环：不切换“自动纠偏启动/运行”状态。
        if (status.active) {
            if (m_correctionStatus) {
                m_correctionStatus->setText(
                    status.reason.isEmpty()
                        ? QStringLiteral("正在返回上一次纠偏起点")
                        : status.reason);
            }
            return;
        }
        if (m_returning) {
            finishReturn(status.reason.isEmpty()
                             ? QStringLiteral("已返回纠偏起点")
                             : status.reason,
                         status.returnCompleted, false);
        }
        if (m_correctionStatus) {
            m_correctionStatus->setText(
                status.reason.isEmpty()
                    ? QStringLiteral("未启动")
                    : status.reason);
        }
        return;
    }
    if (!m_correctionStatus)
        return;
    if (!status.active) {
        if (m_remoteSession && m_autoCorrectionStartPending &&
            (status.phase == QStringLiteral("preparing") ||
             status.reason.contains(QStringLiteral("准备")))) {
            m_correctionStatus->setText(
                QStringLiteral("启动准备：%1").arg(
                    status.reason.isEmpty() ? QStringLiteral("等待激光轮廓流")
                                            : status.reason));
            return;
        }
        const bool wasRunning = m_autoCorrectionActive || m_autoCorrectionStartPending;
        if (wasRunning || m_profileDetectionLogSessionActive)
            finishProfileDetectionLogSession(
                status.reason.isEmpty() ? QStringLiteral("controller_stopped")
                                        : status.reason);
        m_autoCorrectionActive = false;
        m_autoCorrectionStartPending = false;
        const bool wasPaused = m_autoCorrectionPaused;
        m_autoCorrectionPaused = false;
        if (wasPaused)
            emit autoCorrectionPausedChanged(false);
        m_autoCorrectionPaused = false;
        if (m_autoCorrectionStart) m_autoCorrectionStart->setEnabled(true);
        m_autoCorrectionStop->setEnabled(false);
        if (m_sensorController)
            QMetaObject::invokeMethod(m_sensorController, "restoreOriginalPreview",
                                      Qt::QueuedConnection);
        if (wasRunning) {
            crawling::AppLogger::write(
                QStringLiteral("CORRECTION.START"),
                QStringLiteral("event=controller_stopped reason=%1")
                    .arg(status.reason));
            appendLog(QStringLiteral("自动纠偏结束：%1").arg(
                status.reason.isEmpty() ? QStringLiteral("控制器未给出原因")
                                        : status.reason));
        }
        m_correctionStatus->setText(status.reason.isEmpty()
                                         ? QStringLiteral("未启动")
                                         : status.reason);
        updateReturnButtonState();
        return;
    }
    if (m_remoteSession && m_autoCorrectionStartPending) {
        m_autoCorrectionStartPending = false;
        m_autoCorrectionActive = true;
        if (m_autoCorrectionStart) m_autoCorrectionStart->setEnabled(false);
        if (m_autoCorrectionStop) m_autoCorrectionStop->setEnabled(true);
    }
    if (status.paused != m_autoCorrectionPaused) {
        m_autoCorrectionPaused = status.paused;
        if (m_stopMotionButton) {
            m_stopMotionButton->setText(status.paused
                                            ? QStringLiteral("继续")
                                            : QStringLiteral("暂停"));
            m_stopMotionButton->setEnabled(m_autoCorrectionActive ||
                                           m_autoCorrectionStartPending);
        }
        emit autoCorrectionPausedChanged(status.paused);
    }
    if (!m_correctionStatus->isVisible())
        return;
    // 使用状态机的详细描述，而不是简单的"已定位/等待定位"
    QString seamStatusText;
    if (!status.seamStateDescription.isEmpty()) {
        seamStatusText = status.seamStateDescription;
        if (status.laserCenterCalibrated && status.gapValid) {
            seamStatusText += QStringLiteral("（偏移 %1 mm）")
                .arg(status.laserCenterOffset, 0, 'f', 2);
        }
    } else {
        // 向后兼容：如果status没有提供状态描述，使用旧逻辑
        seamStatusText = status.gapValid ? QStringLiteral("已定位") : QStringLiteral("等待定位");
    }

    m_correctionStatus->setText(
        QStringLiteral("%1%2；焊道%3；置信度 %4；线速度 %5 mm/s；角速度 %6 deg/s")
            .arg(status.phase.isEmpty() ? QStringLiteral("运行中") : status.phase)
            .arg(status.paused ? QStringLiteral("（已暂停）") : QString())
            .arg(seamStatusText)
            .arg(status.confidence, 0, 'f', 2)
            .arg(status.linearCommandMps * kMillimetersPerMeter, 0, 'f', 1)
            .arg(status.angularCommandRadps * kDegreesPerRadian, 0, 'f', 2));
}

void RobotControlPanel::updateUsbCameraSourceUi(int slot)
{
    if (slot < 0 || slot >= crawling::kUsbCameraChannelCount)
        return;
    const auto& ui = m_usbCameraUi[slot];
    const bool network =
        ui.source && ui.source->currentData().toInt() ==
                         static_cast<int>(crawling::CameraSource::Network);
    if (ui.device)
        ui.device->setEnabled(!network);
    if (ui.networkUrl)
        ui.networkUrl->setEnabled(network);
    if (ui.fps)
        ui.fps->setEnabled(!network);
    if (ui.scan)
        ui.scan->setEnabled(!network);
    if (ui.connect) {
        ui.connect->setText(network ? QStringLiteral("连接配置中的网络摄像头")
                                    : QStringLiteral("连接配置中的 USB 摄像头"));
    }
}

void RobotControlPanel::updateUsbDevices(const QStringList &devices)
{
    for (int slot = 0; slot < crawling::kUsbCameraChannelCount; ++slot) {
        QComboBox *combo = m_usbCameraUi[slot].device;
        if (!combo)
            continue;
        const int configured = combo->currentIndex() >= 0
                                 ? combo->currentData().toInt()
                                 : m_settings.usbCameras[slot].usbCameraDeviceIndex;
        QSignalBlocker blocker(combo);
        combo->clear();
        for (const QString &device : devices) {
            bool okay = false;
            const int index = device.section(QStringLiteral(" | "), 0, 0).toInt(&okay);
            if (okay)
                combo->addItem(device, index);
        }
        const int selected = combo->findData(configured);
        combo->setCurrentIndex(selected >= 0 ? selected : -1);
    }
}

void RobotControlPanel::updateUsbConnection(int slot, bool connected, const QString &message)
{
    if (slot < 0 || slot >= crawling::kUsbCameraChannelCount)
        return;
    m_usbConnectedSlot[slot] = connected;
    const QString statusText = message.isEmpty()
                                    ? (connected ? QStringLiteral("已连接")
                                                    : QStringLiteral("未连接"))
                                    : message;
    // The combined "USB status" label shows whichever channel is connected; if both are
    // connected, prefer the lower-numbered slot for stability in the snapshot.
    int snapshotSlot = -1;
    for (int i = 0; i < crawling::kUsbCameraChannelCount; ++i) {
        if (m_usbConnectedSlot[i]) { snapshotSlot = i; break; }
    }
    if (snapshotSlot < 0) {
        m_usbText = QStringLiteral("未连接");
    } else {
        m_usbText = QStringLiteral("%1 已连接").arg(snapshotSlot + 1);
    }
    if (m_usbStatus)
        m_usbStatus->setText(m_usbText);
    if (m_usbCameraUi[slot].configState)
        m_usbCameraUi[slot].configState->setText(statusText);
    if (!connected) {
        m_usbImages[slot] = QImage();
        if (m_usbViews[slot]) {
            m_usbViews[slot]->setPixmap(QPixmap());
            m_usbViews[slot]->setText(QStringLiteral("USB 摄像头 %1 未连接").arg(slot + 1));
        }
    }
    updateInformationDialog();
}

void RobotControlPanel::updateClampConnection(bool connected, const QString &message)
{
    const QString text = message.isEmpty()
        ? (connected ? QStringLiteral("已连接") : QStringLiteral("未连接"))
        : message;
    if (m_clampConfigState)
        m_clampConfigState->setText(text);
    if (m_clampDetectionState) {
        if (connected || text.contains(QStringLiteral("连接失败")) ||
            text.contains(QStringLiteral("未配置")))
            m_clampDetectionState->setText(text);
        else if (text.contains(QStringLiteral("控制链路已断开")) ||
                 text.contains(QStringLiteral("远程主机已释放")))
            m_clampDetectionState->setText(QStringLiteral("控制链路不可用，无法检测具体电机"));
        else
            m_clampDetectionState->setText(QStringLiteral("--"));
    }
}

void RobotControlPanel::updateClampStatus(const QString &message)
{
    if (!m_clampDetectionState || message.isEmpty())
        return;
    m_clampDetectionState->setText(message);
}

void RobotControlPanel::appendLog(const QString &message)
{
    if (message.isEmpty())
        return;
    const QString line = QDateTime::currentDateTime().toString(QStringLiteral("HH:mm:ss.zzz  ")) + message;
    // Mirror the operator-facing log into the on-disk console log. Without this
    // remote-mode diagnosis (drive faults, settings pushes, session changes) was
    // invisible to anyone outside the GUI.
    crawling::AppLogger::write(QStringLiteral("PANEL"), message);
    m_logLines.append(line);
    while (m_logLines.size() > 400)
        m_logLines.removeFirst();
    if (m_infoLog && m_infoLog->isVisible() && m_logFlushTimer) {
        m_pendingLogLines.append(line);
        while (m_pendingLogLines.size() > 400)
            m_pendingLogLines.removeFirst();
        if (!m_logFlushTimer->isActive())
            m_logFlushTimer->start();
    } else {
        m_logViewDirty = true;
    }
}

void RobotControlPanel::flushLogUi()
{
    if (!m_infoLog || !m_infoLog->isVisible()) {
        m_logViewDirty = true;
        m_pendingLogLines.clear();
        return;
    }
    if (m_logViewDirty) {
        m_infoLog->setPlainText(m_logLines.join(QStringLiteral("\n")));
        m_logViewDirty = false;
        m_pendingLogLines.clear();
        return;
    }
    if (m_pendingLogLines.isEmpty())
        return;
    m_infoLog->appendPlainText(m_pendingLogLines.join(QStringLiteral("\n")));
    m_pendingLogLines.clear();
}

void RobotControlPanel::refreshVisibleUi()
{
    if (m_imuStatus && m_imuStatus->isVisible())
        m_imuStatus->setText(m_imuText);
    updateInformationDialog();
    for (int slot = 0; slot < crawling::kUsbCameraChannelCount; ++slot) {
        if (!m_usbImages[slot].isNull())
            displayUsbCameraImage(slot, m_usbImages[slot]);
    }
    flushLogUi();
    if (m_laserView && m_laserView->isVisible())
        m_laserView->update();
}

void RobotControlPanel::setLaserProfilePoints(const QVector<QVector3D> &points)
{
    m_laserPoints = points;
    // When LaserProfileObservation (detection result) is active, ignore raw
    // LaserPointCloud to prevent overwriting detection state.
    if (m_laserView && !m_laserView->hasActiveDetection())
        m_laserView->setPoints(points);
}

void RobotControlPanel::setLaserProfileImage(const QImage &image)
{
    m_laserImage = image;
}

void RobotControlPanel::displayUsbCameraImage(int slot, const QImage &image)
{
    if (slot < 0 || slot >= crawling::kUsbCameraChannelCount || image.isNull() || !m_usbViews[slot])
        return;
    m_usbImages[slot] = image;
    // Do not gate on isVisible(): the previews live inside a scroll area /
    // stacked tab, and a frame arriving while the widget is hidden used to be
    // dropped for good (no repaint timer existed), which looked exactly like a
    // frozen camera. Setting a pixmap on a hidden QLabel is harmless and means
    // the newest frame is already there when the tab becomes visible.
    if (!m_usbViews[slot]->isVisible())
        ++m_mediaViewHidden[slot];
    // 分辨率/宽高比可能随分屏或重连变化，先按新画面比例校正预览框高度。
    updateUsbPreviewHeight(slot);
    applyUsbPreviewPixmap(slot, image);
    ++m_mediaPixmapSet[slot];
    m_usbViews[slot]->update();
}

void RobotControlPanel::applyUsbPreviewPixmap(int slot, const QImage &image)
{
    QLabel *view = m_usbViews[slot];
    if (!view || image.isNull())
        return;
    const qreal dpr = view->devicePixelRatioF();
    const QSize target(qRound(view->width() * dpr), qRound(view->height() * dpr));
    QImage shown = image;
    if (target.width() > 0 && target.height() > 0 && shown.size() != target) {
        // 短边先铺满标签、长边溢出部分由 QLabel 居中裁掉：画面不留白也不变形。
        // 采集端已按标签尺寸出图时两边尺寸一致，这里直接跳过缩放。
        shown = shown.scaled(target, Qt::KeepAspectRatioByExpanding,
                             Qt::SmoothTransformation);
    }
    QPixmap pix = QPixmap::fromImage(shown);
    pix.setDevicePixelRatio(dpr);
    view->setText(QString());
    view->setPixmap(pix);
}

void RobotControlPanel::updateUsbPreviewHeight(int slot)
{
    QLabel *view = m_usbViews[slot];
    if (!view || view->width() <= 0)
        return;
    const QImage &image = m_usbImages[slot];
    // 无画面时按 USB 摄像头常见的 4:3 估高；有画面后用真实宽高比，
    // 让预览框与画面同比例，框内自然没有上下空白。
    const qreal aspect = (image.isNull() || image.height() <= 0)
                             ? (4.0 / 3.0)
                             : qreal(image.width()) / qreal(image.height());
    const int height = qMax(90, qRound(qreal(view->width()) / aspect));
    if (view->minimumHeight() != height || view->maximumHeight() != height)
        view->setFixedHeight(height);
}

void RobotControlPanel::setUsbCameraImage(int slot, const QImage &image)
{
    if (slot < 0 || slot >= crawling::kUsbCameraChannelCount)
        return;
    displayUsbCameraImage(slot, image);
    // Acknowledge exactly one delivered camera frame. Resize repainting must
    // not release the capture backpressure as if a new frame had arrived.
    if (!m_remoteSession && m_usbCameraController) {
        QMetaObject::invokeMethod(m_usbCameraController, "frameConsumed",
                                  Qt::QueuedConnection, Q_ARG(int, slot));
    }
}

void RobotControlPanel::pushUsbDisplaySize(int slot, bool force)
{
    if (slot < 0 || slot >= crawling::kUsbCameraChannelCount ||
        !m_usbViews[slot]) {
        return;
    }
    const QWidget* view = m_usbViews[slot];
    const QSize logicalSize = view->size().expandedTo(QSize(260, 160));
    const qreal dpr = view->devicePixelRatioF();
    const int physicalWidth = qRound(logicalSize.width() * dpr);
    const int physicalHeight = qRound(logicalSize.height() * dpr);
    // 标签尺寸变化会多次触发 Resize，尺寸没变就不要重复下发；连接/重连后
    // 采集端的目标尺寸被重置，必须 force 一次。
    const QSize physicalSize(physicalWidth, physicalHeight);
    if (!force && physicalSize == m_usbPushedSizes[slot])
        return;
    m_usbPushedSizes[slot] = physicalSize;
    if (m_remoteSession) {
        m_remoteSession->request(
            QStringLiteral("robot.camera.displaySize"),
            QJsonObject{{QStringLiteral("slot"), slot},
                        {QStringLiteral("width"), physicalWidth},
                        {QStringLiteral("height"), physicalHeight}});
        return;
    }
    if (!m_usbCameraController) return;
    QMetaObject::invokeMethod(m_usbCameraController, "setDisplaySize",
                              Qt::QueuedConnection,
                              Q_ARG(int, slot),
                              Q_ARG(int, physicalWidth),
                              Q_ARG(int, physicalHeight));
}
void RobotControlPanel::setStateStyle(crawling::DriveState state)
{
    QString color = QStringLiteral("#526174");
    if (state == crawling::DriveState::Enabled)
        color = QStringLiteral("#16804b");
    else if (state == crawling::DriveState::Fault ||
             state == crawling::DriveState::EmergencyStop)
        color = QStringLiteral("#c62828");
    else if (state == crawling::DriveState::Arming)
        color = QStringLiteral("#b26a00");
    m_stateLabel->setStyleSheet(QStringLiteral("QLabel { color:white; background:%1; "
                                                "border-radius:10px; padding:5px 12px; "
                                                "font-weight:600; }").arg(color));
}

void RobotControlPanel::updateInformationDialog()
{
    emitVehicleStatus();
    if (!m_infoDialog || !m_infoDialog->isVisible())
        return;
    const auto setLabel = [](QLabel *label, const QString &text) {
        if (label)
            label->setText(text);
    };
    setLabel(m_infoState, crawling::driveStateText(m_state));
    setLabel(m_infoReason, m_reasonText);
    setLabel(m_infoTarget, m_targetText);
    setLabel(m_infoApplied, m_appliedText);
    setLabel(m_infoLeftWheel, m_leftWheelText);
    setLabel(m_infoRightWheel, m_rightWheelText);
    setLabel(m_infoFeedback, m_feedbackText);
    setLabel(m_infoSync, m_syncText);
    setLabel(m_dialogState, crawling::driveStateText(m_state));
    setLabel(m_dialogReason, m_reasonText);
    setLabel(m_dialogConnection, m_connected ? QStringLiteral("适配器已连接")
                                              : QStringLiteral("适配器未连接"));
}

void RobotControlPanel::emitVehicleStatus()
{
    // 顺序固定（12 项）：运行状态/状态说明/适配器/目标运动/实际运动/
    // 左轮/右轮/反馈看门狗/双轮同步/IMU/激光/USB。
    const QStringList metrics{
        crawling::driveStateText(m_state),
        m_reasonText,
        m_connected ? QStringLiteral("适配器已连接") : QStringLiteral("适配器未连接"),
        m_targetText,
        m_appliedText,
        m_leftWheelText,
        m_rightWheelText,
        m_feedbackText,
        m_syncText,
        m_imuText,
        m_laserText,
        m_usbStatus ? m_usbStatus->text() : m_usbText,
    };
    emit vehicleStatusChanged(metrics);
}

void RobotControlPanel::showInformationDialog(QWidget *parent)
{
    if (!m_infoDialog) {
        auto *dialog = new QDialog(parent ? parent : this);
        dialog->setWindowTitle(QStringLiteral("小车配置"));
        dialog->setAttribute(Qt::WA_DeleteOnClose, false);
        // 整个内容放进外层滚动区，并限制对话框不超过可用屏幕高度，
        // 避免窗口比屏幕还高导致下方监视区被任务栏/屏幕边缘截断。
        auto *dialogLayout = new QVBoxLayout(dialog);
        dialogLayout->setContentsMargins(0, 0, 0, 0);
        auto *outerScroll = new QScrollArea(dialog);
        outerScroll->setWidgetResizable(true);
        outerScroll->setFrameShape(QFrame::NoFrame);
        auto *content = new QWidget(outerScroll);
        auto *layout = new QFormLayout(content);
        m_dialogState = new QLabel(content);
        m_dialogReason = new QLabel(content);
        m_dialogConnection = new QLabel(content);
        const QList<QLabel *> dialogLabels = {
            m_dialogState.data(), m_dialogReason.data(), m_dialogConnection.data()};
        for (QLabel *label : dialogLabels) {
            label->setWordWrap(true);
            label->setTextInteractionFlags(Qt::TextSelectableByMouse);
        }
        layout->addRow(QStringLiteral("运行状态"), m_dialogState);
        layout->addRow(QStringLiteral("状态说明"), m_dialogReason);
        layout->addRow(QStringLiteral("适配器"), m_dialogConnection);
        layout->addRow(buildRemoteInputGroup(content));
        outerScroll->setWidget(content);
        dialogLayout->addWidget(outerScroll);
        const QScreen *screen = parent ? parent->screen() : nullptr;
        if (!screen) screen = QGuiApplication::primaryScreen();
        const QRect avail = screen ? screen->availableGeometry()
                                   : QRect(0, 0, 1280, 900);
        const int maxW = qMax(640, avail.width() - 40);
        const int maxH = qMax(480, avail.height() - 40);
        dialog->setMaximumSize(maxW, maxH);
        dialog->setMinimumSize(qMin(640, maxW), qMin(420, maxH));
        dialog->resize(qMin(1040, maxW), qMin(900, maxH));
        m_infoDialog = dialog;
        loadRemoteInputSettings();
    }
    m_infoDialog->show();
    updateInformationDialog();
    m_infoDialog->raise();
    m_infoDialog->activateWindow();
}

void RobotControlPanel::showConfigurationPage()
{
    if (m_tabs) {
        m_tabs->setCurrentIndex(1);
        show();
        raise();
        activateWindow();
    }
}

QWidget *RobotControlPanel::vehicleControlWidget() const
{
    return m_vehicleControlGroup;
}

bool RobotControlPanel::eventFilter(QObject *watched, QEvent *event)
{
    if (!event)
        return QWidget::eventFilter(watched, event);
    // 方向键自己接受触摸事件后，Qt 就不再为它合成鼠标事件，按下/松开必须
    // 由这里补上；逻辑与鼠标的 pressed/released 共用 beginJog/endJog。
    auto *jogButton = qobject_cast<QPushButton *>(watched);
    if (jogButton && m_jogAxisFlags.contains(jogButton)) {
        const QEvent::Type type = event->type();
        if (type == QEvent::TouchBegin) {
            const auto *touch = static_cast<QTouchEvent *>(event);
            for (const QEventPoint &point : touch->points()) {
                if (!jogButton->rect().contains(point.position().toPoint()))
                    continue;
                qInfo().noquote() << "JOG_TOUCH event=press"
                                  << jogButton->text().remove(QLatin1Char(' '));
                if (m_pressedJogButton != jogButton)
                    beginJog(jogButton, m_jogAxisFlags.value(jogButton));
                event->accept();
                return true;
            }
        } else if (type == QEvent::TouchEnd || type == QEvent::TouchCancel) {
            if (m_pressedJogButton == jogButton) {
                qInfo().noquote() << "JOG_TOUCH event=release"
                                  << jogButton->text().remove(QLatin1Char(' '));
                endJog(jogButton, m_jogAxisFlags.value(jogButton));
                event->accept();
                return true;
            }
        }
    }
    if (event->type() == QEvent::Resize) {
        for (int slot = 0; slot < crawling::kUsbCameraChannelCount; ++slot) {
            if (!m_usbViews[slot] || watched != m_usbViews[slot])
                continue;
            // 预览标签宽度变化时重新按画面比例定高，再按新尺寸重绘当前帧并把
            // 尺寸同步给采集端（隐藏状态下不推送，避免把尺寸退化成最小值）。
            updateUsbPreviewHeight(slot);
            if (!m_usbImages[slot].isNull())
                applyUsbPreviewPixmap(slot, m_usbImages[slot]);
            if (m_usbViews[slot]->isVisible())
                pushUsbDisplaySize(slot);
            break;
        }
    }
    return QWidget::eventFilter(watched, event);
}

void RobotControlPanel::resizeEvent(QResizeEvent *event)
{
    QWidget::resizeEvent(event);
    for (int slot = 0; slot < crawling::kUsbCameraChannelCount; ++slot) {
        if (!m_usbImages[slot].isNull())
            displayUsbCameraImage(slot, m_usbImages[slot]);
        pushUsbDisplaySize(slot);
    }
}

void RobotControlPanel::showEvent(QShowEvent *event)
{
    QWidget::showEvent(event);
    QTimer::singleShot(0, this, [this] { refreshVisibleUi(); });
}

void RobotControlPanel::changeEvent(QEvent *event)
{
    QWidget::changeEvent(event);
    if (event == nullptr)
        return;
    if (event->type() == QEvent::WindowDeactivate)
        releaseAllJog(QStringLiteral("window_deactivate"));
    else if (event->type() == QEvent::ApplicationDeactivate)
        releaseAllJog(QStringLiteral("application_deactivate"));
}

// 方向键是“按下即走、松开即停”的心跳式控制（sendMotionCommand 每 80 ms 重发
// 当前标志）。只要是按下状态被外部打断——窗口失焦、退到后台、页签切走、触摸
// 被系统抢走——就必须主动把标志清零并补发一次停车，否则车会一直朝原方向走。
bool RobotControlPanel::event(QEvent *event)
{
    const bool handled = QWidget::event(event);
    if (event == nullptr)
        return handled;
    switch (event->type()) {
    case QEvent::UngrabMouse:
    case QEvent::TouchCancel:
        releaseAllJog(QStringLiteral("pointer_grab_lost"));
        break;
    case QEvent::Hide:
        // 切到「超声检测」页签或折叠面板时按钮直接隐藏，不会再收到 release。
        releaseAllJog(QStringLiteral("panel_hidden"));
        break;
    case QEvent::WindowStateChange:
        if (isMinimized())
            releaseAllJog(QStringLiteral("window_minimized"));
        break;
    default:
        break;
    }
    return handled;
}

void RobotControlPanel::releaseAllJog(const QString &reason)
{
    // 方向键按下状态丢失只需要补发一次停车，跟自动纠偏没有关系：纠偏由
    // 主机内部闭环驱动，操作端切到「超声检测」页签、窗口失焦、最小化都会
    // 走到这里。以前顺带发 robot.autoCorrection.stop，现场显示"操作员停止
    // 自动纠偏"，但操作员并没有点停止。纠偏自身的停止路径仍然完整：显式
    // 停止按钮、急停、暂停按钮，以及主机侧的遥测/观测超时、连接断开、
    // 手动租约到期等安全停止。
    if (m_autoCorrectionActive) {
        crawling::AppLogger::write(
            QStringLiteral("CORRECTION.STOP"),
            QStringLiteral("event=correction_implicit_stop_ignored source=%1 active=1 pending=%2")
                .arg(reason)
                .arg(m_autoCorrectionStartPending ? 1 : 0));
    }
    clearJogLatch();
    const bool wasJogging = m_forward || m_reverse || m_left || m_right;
    m_forward = m_reverse = m_left = m_right = false;
    m_pressedJogButton = nullptr;
    m_pressedJogFlag = nullptr;
    if (wasJogging) {
        sendMotionCommand();
        appendLog(QStringLiteral("方向键按下状态丢失（%1），已停止行进").arg(reason));
    }
    for (QSlider *slider : findChildren<QSlider *>(QStringLiteral("clampMotorSpeed"))) {
        const QSignalBlocker blocker(slider);
        slider->setValue(0);
    }
    for (QLabel *label : findChildren<QLabel *>(QStringLiteral("clampMotorSpeedValue")))
        label->setText(QStringLiteral("0 RPM"));
    if (m_remoteSession)
        m_remoteSession->request(QStringLiteral("robot.clamp.stop"));
    else if (m_clampController)
        m_clampController->stop();
}


namespace {
QString remoteInputSettingsFile()
{
    const QDir base(QCoreApplication::applicationDirPath());
    base.mkpath(QStringLiteral("config"));
    return base.filePath(QStringLiteral("config/remote_input.ini"));
}
} // namespace

void RobotControlPanel::pushRemoteMapperMotorLayout(
    const crawling::DriveSettings &settings)
{
    if (!m_remoteMapper) return;
    std::array<QVector<int>, 3> motorIndices;
    std::array<bool, 3> syncEnabled{false, false, false};
    for (int axis = 0; axis < 3; ++axis) {
        const int count = settings.clampMotors[axis].size();
        for (int index = 0; index < count; ++index)
            motorIndices[axis].append(index);
        syncEnabled[axis] = settings.clampMotorSyncEnabled[axis];
    }
    m_remoteMapper->setMotorLayout(motorIndices, syncEnabled);
}

void RobotControlPanel::setupRemoteInput()
{
    crawling::RemotePlatformRegistry::instance().reload();
    loadRemoteInputSettings();
    m_remoteReader = new crawling::RemoteChannelReader(this);
    m_remoteMapper = new crawling::RemoteInputMapper(this);
    m_remoteMapper->setProfile(
        crawling::RemotePlatformRegistry::instance().profile(m_remotePlatformId));
    pushRemoteMapperMotorLayout(m_settings);

    // 接管复选框只在“小车信息”对话框里创建：构造阶段 loadRemoteInputSettings()
    // 执行到这里时 mapper 尚未 new，setTakeoverEnabled 无法生效，导致必须点开该
    // 页面手柄才会响应。这里按 ini 保存值补一次，实现启动即接管。
    {
        QSettings settings(remoteInputSettingsFile(), QSettings::IniFormat);
        m_remoteMapper->setTakeoverEnabled(
            settings.value(QStringLiteral("takeover"), false).toBool());
    }

    connect(m_remoteReader, &crawling::RemoteChannelReader::sampleReceived,
            this, &RobotControlPanel::updateRemoteMonitor);
    connect(m_remoteReader, &crawling::RemoteChannelReader::sampleReceived,
            m_remoteMapper, &crawling::RemoteInputMapper::applySample);
    connect(m_remoteReader, &crawling::RemoteChannelReader::linkStateChanged,
            this, &RobotControlPanel::updateRemoteLinkUi);
    connect(m_remoteReader, &crawling::RemoteChannelReader::logMessage,
            this, &RobotControlPanel::appendLog);

    connect(m_remoteMapper, &crawling::RemoteInputMapper::driveAxesChanged,
            this, &RobotControlPanel::applyRemoteDriveAxes);
    connect(m_remoteMapper, &crawling::RemoteInputMapper::motorJogChanged,
            this, &RobotControlPanel::applyRemoteMotorJog);
    connect(m_remoteMapper, &crawling::RemoteInputMapper::speedPresetChanged,
            this, [this](int percent) {
                if (!m_speedSlider) return;
                m_speedSlider->setValue(
                    qBound(m_speedSlider->minimum(), percent, m_speedSlider->maximum()));
            });
    connect(m_remoteMapper, &crawling::RemoteInputMapper::driveSpeedStepChanged,
            this, [this](int direction) {
                if (!m_speedSlider || direction == 0) return;
                const int next = m_speedSlider->value() +
                                 direction * m_speedSlider->singleStep();
                m_speedSlider->setValue(
                    qBound(m_speedSlider->minimum(), next, m_speedSlider->maximum()));
            });
    connect(m_remoteMapper, &crawling::RemoteInputMapper::actionTriggered,
            this, &RobotControlPanel::handleRemoteAction);
    connect(m_remoteMapper, &crawling::RemoteInputMapper::armedChanged,
            this, [this](bool armed) {
                appendLog(armed ? QStringLiteral("实体遥控器已接管：摇杆/按键开始驱动界面")
                                : QStringLiteral("实体遥控器已退出接管，输出已归零"));
            });
    connect(m_remoteMapper, &crawling::RemoteInputMapper::statusMessage,
            this, &RobotControlPanel::appendLog);

    // 启动即按保存的 HC10pro/串口配置自动连接，无需每次手动点“连接”。
    if (!m_remotePortName.isEmpty()) {
        QTimer::singleShot(0, this, [this] { connectRemoteInput(); });
    }
}

QWidget *RobotControlPanel::buildRemoteInputGroup(QWidget *parentFragment)
{
    auto *group = new QGroupBox(QStringLiteral("输入设备（实体遥控器）"), parentFragment);
    auto *layout = new QVBoxLayout(group);

    auto *firstRow = new QHBoxLayout;
    firstRow->addWidget(new QLabel(QStringLiteral("平台")));
    m_remotePlatformCombo = new QComboBox(group);
    m_remotePlatformCombo->setMinimumWidth(200);
    firstRow->addWidget(m_remotePlatformCombo, 1);
    firstRow->addWidget(new QLabel(QStringLiteral("串口")));
    m_remotePortCombo = new QComboBox(group);
    m_remotePortCombo->setEditable(true);
    m_remotePortCombo->setMinimumWidth(110);
    firstRow->addWidget(m_remotePortCombo);
    auto *refresh = new QPushButton(QStringLiteral("刷新"), group);
    auto *openDir = new QPushButton(QStringLiteral("配置目录"), group);
    openDir->setToolTip(
        QStringLiteral("打开 bin/config/remote_platforms：新增品牌只需放入一个 json，"
                       "点“刷新”后即可在平台下拉框选择"));
    m_remoteConnectButton = new QPushButton(QStringLiteral("连接"), group);
    m_remoteDisconnectButton = new QPushButton(QStringLiteral("断开"), group);
    m_remoteDisconnectButton->setEnabled(false);
    firstRow->addWidget(refresh);
    firstRow->addWidget(openDir);
    firstRow->addWidget(m_remoteConnectButton);
    firstRow->addWidget(m_remoteDisconnectButton);
    layout->addLayout(firstRow);

    auto *secondRow = new QHBoxLayout;
    m_remoteLinkLabel = new QLabel(QStringLiteral("○ 未连接"), group);
    m_remoteLinkLabel->setStyleSheet(QStringLiteral("color:#8a94a6;"));
    secondRow->addWidget(m_remoteLinkLabel, 1);
    m_remoteTakeoverCheck =
        new QCheckBox(QStringLiteral("接管（勾选后摇杆/按键才驱动）"), group);
    secondRow->addWidget(m_remoteTakeoverCheck);
    layout->addLayout(secondRow);

    m_remoteHintLabel = new QLabel(group);
    m_remoteHintLabel->setWordWrap(true);
    m_remoteHintLabel->setStyleSheet(QStringLiteral("color:#8a94a6;font-size:11px;"));
    layout->addWidget(m_remoteHintLabel);

    // 每个语义功能一行、下拉选择物理控件：现场换遥控器/改习惯直接在这里改。
    layout->addWidget(buildRemoteMappingEditor(group));

    m_remoteMonitorScroll = new QScrollArea(group);
    m_remoteMonitorScroll->setWidgetResizable(true);
    m_remoteMonitorScroll->setMinimumHeight(140);
    m_remoteMonitorScroll->setMaximumHeight(210);
    m_remoteMonitorScroll->setFrameShape(QFrame::NoFrame);
    layout->addWidget(m_remoteMonitorScroll);

    connect(refresh, &QPushButton::clicked, this, [this] {
        auto &registry = crawling::RemotePlatformRegistry::instance();
        registry.reload();
        refreshRemotePlatforms();
        refreshRemotePorts();
        const QString error = registry.lastError();
        appendLog(error.isEmpty()
                      ? QStringLiteral("实体遥控器平台已刷新，共 %1 个")
                            .arg(registry.profiles().size())
                      : QStringLiteral("实体遥控器平台刷新：%1").arg(error));
    });
    connect(openDir, &QPushButton::clicked, this, [] {
        QDesktopServices::openUrl(QUrl::fromLocalFile(
            crawling::RemotePlatformRegistry::instance().profileDir()));
    });
    connect(m_remoteConnectButton, &QPushButton::clicked, this,
            [this] { connectRemoteInput(); });
    connect(m_remoteDisconnectButton, &QPushButton::clicked, this,
            [this] { disconnectRemoteInput(QStringLiteral("operator_disconnect")); });
    connect(m_remotePlatformCombo, &QComboBox::currentIndexChanged, this,
            [this](int index) {
                if (index < 0 || index >= m_remotePlatformIds.size()) return;
                const QString id = m_remotePlatformIds.at(index);
                if (id == m_remotePlatformId) return;
                disconnectRemoteInput(QStringLiteral("platform_switch"));
                m_remotePlatformId = id;
                if (m_remoteMapper)
                    m_remoteMapper->setProfile(
                        crawling::RemotePlatformRegistry::instance().profile(id));
                refreshRemotePorts();
                rebuildRemoteMonitor();
                refreshRemoteMappingEditor();
                saveRemoteInputSettings();
                appendLog(QStringLiteral("实体遥控器平台已切换为 %1").arg(id));
            });
    connect(m_remoteTakeoverCheck, &QCheckBox::toggled, this, [this](bool checked) {
        if (m_remoteMapper) m_remoteMapper->setTakeoverEnabled(checked);
        if (!checked) resetRemoteOutputs(QStringLiteral("takeover_off"));
        saveRemoteInputSettings();
    });

    rebuildRemoteMonitor();
    refreshRemotePorts();
    return group;
}

namespace {

// 语义行：0=轴（摇杆/旋钮/滚轮），1=三档开关，2=按键。
struct RemoteMappingRow {
    const char *semantic;
    const char *label;
    int kind;
};

const RemoteMappingRow kRemoteMappingRows[] = {
    {"drive.linear", "底盘前后（线速度）", 0},
    {"drive.angular", "底盘转向（角速度）", 0},
    {"drive.speed", "底盘速度增减", 0},
    {"mode.interlock", "模式互锁（三档开关）", 1},
    {"speed.preset", "速度档（三档开关）", 1},
    {"action.enable", "底盘使能", 2},
    {"action.emergencyStop", "紧急停止", 2},
    {"action.oneKeyReturn", "一键返航", 2},
    {"action.ultrasoundStart", "超声启动", 2},
    {"action.ultrasoundPause", "超声暂停", 2},
    {"action.ultrasoundStop", "超声停止", 2},
    {"action.startCorrection", "启动自动纠偏", 2},
    {"action.stopCorrection", "停止自动纠偏", 2},
    {"action.pauseToggle", "暂停/继续纠偏", 2},
};

int remoteMappingKind(const QString &semantic)
{
    for (const auto &row : kRemoteMappingRows) {
        if (semantic == QLatin1String(row.semantic))
            return row.kind;
    }
    return 2;
}

QString remoteAxisLetter(int axis)
{
    return axis == 0 ? QStringLiteral("X")
                     : axis == 1 ? QStringLiteral("Y")
                                 : QStringLiteral("Z");
}

QString remoteAxisKey(const crawling::RemoteSemanticMapping &mapping,
                      const QString &semantic)
{
    if (semantic == QLatin1String("drive.linear")) return mapping.linear.channel;
    if (semantic == QLatin1String("drive.angular")) return mapping.angular.channel;
    if (semantic == QLatin1String("drive.speed")) return mapping.driveSpeed.channel;
    return QString();
}

int remoteAxisSign(const crawling::RemoteSemanticMapping &mapping,
                   const QString &semantic)
{
    if (semantic == QLatin1String("drive.linear")) return mapping.linear.sign;
    if (semantic == QLatin1String("drive.angular")) return mapping.angular.sign;
    if (semantic == QLatin1String("drive.speed")) return mapping.driveSpeed.sign;
    return 1;
}

void setRemoteAxis(crawling::RemoteSemanticMapping *mapping,
                   const QString &semantic, const QString &key, int sign)
{
    if (!mapping) return;
    crawling::RemoteAxisMapping *target = &mapping->linear;
    if (semantic == QLatin1String("drive.angular")) target = &mapping->angular;
    else if (semantic == QLatin1String("drive.speed")) target = &mapping->driveSpeed;
    target->channel = key.trimmed();
    target->sign = sign < 0 ? -1 : 1;
}

QString remoteSwitchKey(const crawling::RemoteSemanticMapping &mapping,
                        const QString &semantic)
{
    if (semantic == QLatin1String("mode.interlock")) return mapping.interlockSwitch;
    if (semantic == QLatin1String("speed.preset")) return mapping.speedSwitch;
    return QString();
}

void setRemoteSwitch(crawling::RemoteSemanticMapping *mapping,
                     const QString &semantic, const QString &key)
{
    if (!mapping) return;
    if (semantic == QLatin1String("mode.interlock"))
        mapping->interlockSwitch = key.trimmed();
    else if (semantic == QLatin1String("speed.preset"))
        mapping->speedSwitch = key.trimmed();
}

QString remoteButtonKey(const crawling::RemoteSemanticMapping &mapping,
                        const QString &semantic)
{
    if (semantic == QLatin1String("action.enable")) return mapping.buttonEnable;
    if (semantic == QLatin1String("action.emergencyStop"))
        return mapping.buttonEmergencyStop;
    if (semantic == QLatin1String("action.oneKeyReturn")) return mapping.buttonOneKeyReturn;
    if (semantic == QLatin1String("action.ultrasoundStart"))
        return mapping.buttonUltrasoundStart;
    if (semantic == QLatin1String("action.ultrasoundPause"))
        return mapping.buttonUltrasoundPause;
    if (semantic == QLatin1String("action.ultrasoundStop"))
        return mapping.buttonUltrasoundStop;
    if (semantic == QLatin1String("action.startCorrection"))
        return mapping.buttonStartCorrection;
    if (semantic == QLatin1String("action.stopCorrection"))
        return mapping.buttonStopCorrection;
    if (semantic == QLatin1String("action.pauseToggle")) return mapping.buttonPauseToggle;
    return QString();
}

void setRemoteButton(crawling::RemoteSemanticMapping *mapping,
                     const QString &semantic, const QString &key)
{
    if (!mapping) return;
    const QString value = key.trimmed();
    if (semantic == QLatin1String("action.enable")) mapping->buttonEnable = value;
    else if (semantic == QLatin1String("action.emergencyStop"))
        mapping->buttonEmergencyStop = value;
    else if (semantic == QLatin1String("action.oneKeyReturn"))
        mapping->buttonOneKeyReturn = value;
    else if (semantic == QLatin1String("action.ultrasoundStart"))
        mapping->buttonUltrasoundStart = value;
    else if (semantic == QLatin1String("action.ultrasoundPause"))
        mapping->buttonUltrasoundPause = value;
    else if (semantic == QLatin1String("action.ultrasoundStop"))
        mapping->buttonUltrasoundStop = value;
    else if (semantic == QLatin1String("action.startCorrection"))
        mapping->buttonStartCorrection = value;
    else if (semantic == QLatin1String("action.stopCorrection"))
        mapping->buttonStopCorrection = value;
    else if (semantic == QLatin1String("action.pauseToggle"))
        mapping->buttonPauseToggle = value;
}

} // namespace

QWidget *RobotControlPanel::buildRemoteMappingEditor(QWidget *parent)
{
    auto *box = new QGroupBox(QStringLiteral("通道映射（下拉选择后点“应用并保存”）"), parent);
    auto *outer = new QVBoxLayout(box);

    auto *scroll = new QScrollArea(box);
    scroll->setWidgetResizable(true);
    scroll->setMinimumHeight(150);
    scroll->setMaximumHeight(260);
    auto *body = new QWidget;
    auto *grid = new QGridLayout(body);
    grid->setContentsMargins(4, 4, 4, 4);
    grid->setHorizontalSpacing(8);
    grid->setVerticalSpacing(3);
    m_remoteMappingBody = body;
    m_remoteMappingGrid = grid;
    scroll->setWidget(body);
    outer->addWidget(scroll);

    auto *buttons = new QHBoxLayout;
    auto *apply = new QPushButton(QStringLiteral("应用并保存"), box);
    auto *revert = new QPushButton(QStringLiteral("恢复当前配置"), box);
    buttons->addWidget(apply);
    buttons->addWidget(revert);
    buttons->addStretch(1);
    outer->addLayout(buttons);

    connect(apply, &QPushButton::clicked, this,
            &RobotControlPanel::applyRemoteMappingEdits);
    connect(revert, &QPushButton::clicked, this,
            &RobotControlPanel::refreshRemoteMappingEditor);

    populateRemoteMappingRows();
    refreshRemoteMappingEditor();
    return box;
}

void RobotControlPanel::populateRemoteMappingRows()
{
    if (!m_remoteMappingGrid || !m_remoteMappingBody) return;
    const auto profile =
        m_remoteMapper ? m_remoteMapper->profile()
                       : crawling::RemotePlatformRegistry::instance().profile(
                             m_remotePlatformId);
    m_remoteMappingCombos.clear();
    m_remoteSignCombos.clear();
    int row = 0;
    const auto addRow = [this, &profile, &row](const QString &key,
                                               const QString &labelText, int kind) {
        auto *label = new QLabel(labelText, m_remoteMappingBody);
        auto *combo = new QComboBox(m_remoteMappingBody);
        combo->setMinimumWidth(210);
        combo->addItem(QStringLiteral("（不绑定）"), QString());
        if (kind == 0) {
            for (const auto &channel : profile.channels) {
                if (channel.kind == crawling::RemoteChannelKind::Switch3) continue;
                combo->addItem(QStringLiteral("%1 %2").arg(channel.key, channel.label),
                               channel.key);
            }
        } else if (kind == 1) {
            for (const auto &channel : profile.channels) {
                if (channel.kind != crawling::RemoteChannelKind::Switch3) continue;
                combo->addItem(QStringLiteral("%1 %2").arg(channel.key, channel.label),
                               channel.key);
            }
        } else {
            for (const auto &button : profile.buttons)
                combo->addItem(button.key, button.key);
        }
        auto *sign = new QComboBox(m_remoteMappingBody);
        sign->setMinimumWidth(72);
        if (kind == 0) {
            sign->addItem(QStringLiteral("正向"), 1);
            sign->addItem(QStringLiteral("反向"), -1);
        } else {
            sign->addItem(QStringLiteral("—"), 0);
            sign->setEnabled(false);
        }
        m_remoteMappingGrid->addWidget(label, row, 0);
        m_remoteMappingGrid->addWidget(combo, row, 1);
        m_remoteMappingGrid->addWidget(sign, row, 2);
        m_remoteMappingCombos.insert(key, combo);
        m_remoteSignCombos.insert(key, sign);
        ++row;
    };
    for (const auto &def : kRemoteMappingRows) {
        addRow(QString::fromLatin1(def.semantic), QString::fromUtf8(def.label), def.kind);
    }
    // 逐台已配置电机各占一行：每台可单独选通道与方向，不写死 Z1/Z2。
    for (int axis = 0; axis < 3; ++axis) {
        const auto &motors = m_settings.clampMotors[axis];
        for (int index = 0; index < motors.size(); ++index) {
            const QString defaultName =
                QStringLiteral("%1%2").arg(remoteAxisLetter(axis)).arg(index + 1);
            const QString alias = motors.at(index).alias.trimmed();
            const QString labelText =
                alias.isEmpty() ? defaultName
                                : QStringLiteral("%1（%2）").arg(defaultName, alias);
            addRow(QStringLiteral("motor:%1:%2").arg(axis).arg(index), labelText, 0);
        }
    }
    m_remoteMappingGrid->setRowStretch(row, 1);
}

void RobotControlPanel::rebuildRemoteMappingRows()
{
    if (!m_remoteMappingGrid || !m_remoteMappingBody) return;
    m_remoteMappingCombos.clear();
    m_remoteSignCombos.clear();
    while (QLayoutItem *item = m_remoteMappingGrid->takeAt(0)) {
        if (QWidget *widget = item->widget()) widget->deleteLater();
        delete item;
    }
    populateRemoteMappingRows();
    refreshRemoteMappingEditor();
}

void RobotControlPanel::refreshRemoteMappingEditor()
{
    if (m_remoteMappingCombos.isEmpty()) return;
    const auto profile =
        m_remoteMapper ? m_remoteMapper->profile()
                       : crawling::RemotePlatformRegistry::instance().profile(
                             m_remotePlatformId);
    for (auto it = m_remoteMappingCombos.constBegin();
         it != m_remoteMappingCombos.constEnd(); ++it) {
        const QString key = it.key();
        QComboBox *combo = it.value();
        QComboBox *sign = m_remoteSignCombos.value(key);
        if (!combo) continue;
        const QSignalBlocker comboBlocker(combo);
        const QSignalBlocker signBlocker(sign);
        QString channelKey;
        int direction = 1;
        if (key.startsWith(QStringLiteral("motor:"))) {
            const QStringList parts = key.split(QLatin1Char(':'));
            const int axis = parts.value(1).toInt();
            const int index = parts.value(2).toInt();
            for (const auto &motor : profile.mapping.motorChannels) {
                if (motor.axis == axis && motor.index == index) {
                    channelKey = motor.channel;
                    direction = motor.sign < 0 ? -1 : 1;
                    break;
                }
            }
        } else {
            const int kind = remoteMappingKind(key);
            if (kind == 0) {
                channelKey = remoteAxisKey(profile.mapping, key);
                direction = remoteAxisSign(profile.mapping, key);
            } else if (kind == 1) {
                channelKey = remoteSwitchKey(profile.mapping, key);
            } else {
                channelKey = remoteButtonKey(profile.mapping, key);
            }
        }
        if (sign) {
            const int signIndex = sign->findData(direction);
            if (signIndex >= 0) sign->setCurrentIndex(signIndex);
        }
        const int index = combo->findData(channelKey.trimmed());
        combo->setCurrentIndex(index >= 0 ? index : 0);
    }
}

void RobotControlPanel::applyRemoteMappingEdits()
{
    auto &registry = crawling::RemotePlatformRegistry::instance();
    auto profile = registry.profile(m_remotePlatformId);
    for (auto it = m_remoteMappingCombos.constBegin();
         it != m_remoteMappingCombos.constEnd(); ++it) {
        const QString key = it.key();
        QComboBox *combo = it.value();
        if (!combo) continue;
        const QString channelKey = combo->currentData().toString().trimmed();
        QComboBox *sign = m_remoteSignCombos.value(key);
        if (key.startsWith(QStringLiteral("motor:"))) {
            const QStringList parts = key.split(QLatin1Char(':'));
            const int axis = parts.value(1).toInt();
            const int index = parts.value(2).toInt();
            const int direction =
                sign ? (sign->currentData().toInt() < 0 ? -1 : 1) : 1;
            bool found = false;
            for (auto &motor : profile.mapping.motorChannels) {
                if (motor.axis == axis && motor.index == index) {
                    motor.channel = channelKey;
                    motor.sign = direction;
                    found = true;
                    break;
                }
            }
            if (!found) {
                crawling::RemoteMotorChannelMapping binding;
                binding.axis = axis;
                binding.index = index;
                binding.channel = channelKey;
                binding.sign = direction;
                profile.mapping.motorChannels.append(binding);
            }
            continue;
        }
        const int kind = remoteMappingKind(key);
        if (kind == 0) {
            const int direction = sign ? sign->currentData().toInt() : 1;
            setRemoteAxis(&profile.mapping, key, channelKey, direction);
        } else if (kind == 1) {
            setRemoteSwitch(&profile.mapping, key, channelKey);
        } else {
            setRemoteButton(&profile.mapping, key, channelKey);
        }
    }

    QString error;
    if (!registry.saveProfile(profile, &error)) {
        appendLog(QStringLiteral("实体遥控器映射保存失败：%1").arg(error));
        return;
    }
    registry.reload();
    if (m_remoteMapper) m_remoteMapper->setProfile(registry.profile(m_remotePlatformId));
    refreshRemoteMappingEditor();
    rebuildRemoteMonitor();
    appendLog(QStringLiteral("实体遥控器通道映射已保存：%1.json").arg(m_remotePlatformId));
}

void RobotControlPanel::refreshRemotePlatforms()
{
    const auto profiles = crawling::RemotePlatformRegistry::instance().profiles();
    m_remotePlatformIds.clear();
    for (const auto &profile : profiles) m_remotePlatformIds.append(profile.id);
    if (!m_remotePlatformCombo) return;

    const QSignalBlocker blocker(m_remotePlatformCombo);
    m_remotePlatformCombo->clear();
    int current = -1;
    for (int i = 0; i < profiles.size(); ++i) {
        m_remotePlatformCombo->addItem(QStringLiteral("%1 (%2)")
                                           .arg(profiles.at(i).displayName,
                                                profiles.at(i).id));
        if (profiles.at(i).id == m_remotePlatformId) current = i;
    }
    if (current >= 0) m_remotePlatformCombo->setCurrentIndex(current);
}

void RobotControlPanel::refreshRemotePorts()
{
    if (!m_remotePortCombo) return;
    const QString previous = m_remotePortCombo->currentText().trimmed();
    const QSignalBlocker blocker(m_remotePortCombo);
    m_remotePortCombo->clear();
    for (const auto &info : QSerialPortInfo::availablePorts())
        m_remotePortCombo->addItem(info.portName());
    const auto profile =
        crawling::RemotePlatformRegistry::instance().profile(m_remotePlatformId);
    const QString preferred = previous.isEmpty()
                                  ? (m_remotePortName.isEmpty() ? profile.defaultPort
                                                                : m_remotePortName)
                                  : previous;
    int index = m_remotePortCombo->findText(preferred, Qt::MatchFixedString);
    if (index < 0 && !preferred.isEmpty()) {
        m_remotePortCombo->addItem(preferred);
        index = m_remotePortCombo->count() - 1;
    }
    if (index >= 0) m_remotePortCombo->setCurrentIndex(index);
}

void RobotControlPanel::rebuildRemoteMonitor()
{
    if (!m_remoteMonitorScroll) return;
    // 旧监视区整块替换：原实现只删除顶层 QWidgetItem，子布局（按键行）
    // 里的 QLabel 仍留在 body 上并与新控件重叠，导致文字叠影。
    if (QWidget *oldBody = m_remoteMonitorScroll->takeWidget()) {
        oldBody->hide();
        oldBody->setParent(nullptr);
        oldBody->deleteLater();
    }
    m_remoteMonitorGrid = nullptr;
    m_remoteBars.clear();
    m_remoteIndicators.clear();

    auto *body = new QWidget;
    m_remoteMonitorGrid = new QGridLayout(body);
    m_remoteMonitorGrid->setContentsMargins(4, 4, 4, 4);
    m_remoteMonitorGrid->setHorizontalSpacing(8);
    m_remoteMonitorGrid->setVerticalSpacing(2);
    m_remoteMonitorScroll->setWidget(body);

    const auto profile = m_remoteMapper
                             ? m_remoteMapper->profile()
                             : crawling::RemotePlatformRegistry::instance().profile(
                                   m_remotePlatformId);
    int row = 0;
    for (const auto &channel : profile.channels) {
        auto *name = new QLabel(QStringLiteral("%1 %2").arg(channel.key, channel.label));
        name->setMinimumWidth(96);
        m_remoteMonitorGrid->addWidget(name, row, 0);
        if (channel.kind == crawling::RemoteChannelKind::Switch3) {
            auto *indicator = new QLabel(QStringLiteral("中"));
            indicator->setMinimumWidth(40);
            indicator->setStyleSheet(QStringLiteral("color:#8a94a6;"));
            m_remoteMonitorGrid->addWidget(indicator, row, 1, 1, 2);
            m_remoteIndicators.insert(channel.key, indicator);
        } else {
            auto *bar = new QProgressBar;
            bar->setRange(channel.minimum, channel.maximum);
            bar->setValue(channel.center);
            bar->setTextVisible(false);
            bar->setFixedHeight(12);
            m_remoteMonitorGrid->addWidget(bar, row, 1, 1, 2);
            m_remoteBars.insert(channel.key, bar);
        }
        ++row;
    }
    if (!profile.buttons.isEmpty()) {
        auto *buttonLabel = new QLabel(QStringLiteral("按键"));
        buttonLabel->setMinimumWidth(96);
        m_remoteMonitorGrid->addWidget(buttonLabel, row, 0);
        auto *buttonRow = new QHBoxLayout;
        for (const auto &button : profile.buttons) {
            auto *indicator = new QLabel(button.key + QStringLiteral(" ○"));
            indicator->setStyleSheet(QStringLiteral("color:#8a94a6;"));
            indicator->setMinimumWidth(52);
            buttonRow->addWidget(indicator);
            m_remoteIndicators.insert(button.key, indicator);
        }
        buttonRow->addStretch(1);
        m_remoteMonitorGrid->addLayout(buttonRow, row, 1, 1, 2);
        ++row;
    }
    m_remoteMonitorGrid->setRowStretch(row, 1);

    QStringList hints;
    const auto &mapping = profile.mapping;
    if (mapping.linear.bound() || mapping.angular.bound())
        hints << QStringLiteral("左摇杆 %1/%2 → 前进后退·左右")
                     .arg(mapping.linear.channel, mapping.angular.channel);
    // 逐电机绑定：同一通道绑多台电机时合并显示，例如 T3 → Z1+Z2。
    QHash<QString, QStringList> channelMotors;
    QStringList channelOrder;
    for (const auto &motor : mapping.motorChannels) {
        if (!motor.bound()) continue;
        const QString channel = motor.channel;
        if (!channelMotors.contains(channel)) {
            channelMotors.insert(channel, {});
            channelOrder.append(channel);
        }
        channelMotors[channel].append(
            QStringLiteral("%1%2").arg(remoteAxisLetter(motor.axis)).arg(motor.index + 1));
    }
    for (const QString &channel : channelOrder) {
        hints << QStringLiteral("%1 → %2")
                     .arg(channel, channelMotors.value(channel).join(QLatin1Char('+')));
    }
    if (mapping.driveSpeed.bound())
        hints << QStringLiteral("%1 → 左右拨动增减底盘速度")
                     .arg(mapping.driveSpeed.channel);
    if (!mapping.buttonEnable.isEmpty())
        hints << QStringLiteral("%1 → 使能").arg(mapping.buttonEnable);
    if (!mapping.buttonEmergencyStop.isEmpty())
        hints << QStringLiteral("%1 → 急停").arg(mapping.buttonEmergencyStop);
    if (!mapping.buttonOneKeyReturn.isEmpty())
        hints << QStringLiteral("%1 → 一键返回纠偏起点")
                     .arg(mapping.buttonOneKeyReturn);
    if (!mapping.buttonUltrasoundStart.isEmpty())
        hints << QStringLiteral("%1/%2/%3 → 超声启动/暂停/停止")
                     .arg(mapping.buttonUltrasoundStart,
                          mapping.buttonUltrasoundPause,
                          mapping.buttonUltrasoundStop);
    if (m_remoteHintLabel && !hints.isEmpty())
        m_remoteHintLabel->setText(hints.join(QStringLiteral("；")));
}

void RobotControlPanel::updateRemoteMonitor(
    const crawling::RemoteChannelSample &sample)
{
    if (!m_infoDialog || !m_infoDialog->isVisible()) return;
    for (auto it = m_remoteBars.constBegin(); it != m_remoteBars.constEnd(); ++it) {
        const int value = sample.channelValue(it.key(), -1);
        if (value >= 0) it.value()->setValue(value);
    }
    const auto &profile = m_remoteMapper ? m_remoteMapper->profile()
                                         : crawling::RemotePlatformProfile();
    for (const auto &channel : profile.channels) {
        if (channel.kind != crawling::RemoteChannelKind::Switch3) continue;
        auto indicator = m_remoteIndicators.value(channel.key);
        if (!indicator) continue;
        const int value = sample.channelValue(channel.key, channel.center);
        indicator->setText(value <= profile.tuning.switchLowMax
                               ? QStringLiteral("下")
                               : value >= profile.tuning.switchHighMin
                                     ? QStringLiteral("上")
                                     : QStringLiteral("中"));
    }
    for (const auto &button : profile.buttons) {
        auto indicator = m_remoteIndicators.value(button.key);
        if (!indicator) continue;
        const bool pressed = sample.buttonPressed(button.key);
        indicator->setText(button.key + (pressed ? QStringLiteral(" ●")
                                                 : QStringLiteral(" ○")));
        indicator->setStyleSheet(pressed ? QStringLiteral("color:#c62828;")
                                         : QStringLiteral("color:#8a94a6;"));
    }
}

void RobotControlPanel::updateRemoteLinkUi(bool connected, const QString &detail)
{
    if (m_remoteLinkLabel) {
        m_remoteLinkLabel->setText(connected
                                       ? QStringLiteral("● 已连接 %1").arg(detail)
                                       : QStringLiteral("○ 未连接 %1").arg(detail));
        m_remoteLinkLabel->setStyleSheet(connected ? QStringLiteral("color:#2e7d32;")
                                                   : QStringLiteral("color:#c62828;"));
    }
    if (m_remoteConnectButton) m_remoteConnectButton->setEnabled(!connected);
    if (m_remoteDisconnectButton)
        m_remoteDisconnectButton->setEnabled(m_remoteReader && m_remoteReader->isOpen());
    if (m_remotePlatformCombo) m_remotePlatformCombo->setEnabled(!connected);
    if (!connected) {
        if (m_remoteMapper) m_remoteMapper->reset();
        resetRemoteOutputs(QStringLiteral("link_down"));
        appendLog(QStringLiteral("实体遥控器链路断开：%1").arg(detail));
    }
}

bool RobotControlPanel::connectRemoteInput()
{
    if (!m_remoteReader || !m_remoteMapper) return false;
    if (m_remoteReader->isOpen()) return true;
    const QString port = m_remotePortCombo
                             ? m_remotePortCombo->currentText().trimmed()
                             : m_remotePortName;
    if (port.isEmpty()) {
        appendLog(QStringLiteral("实体遥控器：未选择串口"));
        return false;
    }

    QStringList used;
    const auto addPort = [&used](const QString &value) {
        if (!value.trimmed().isEmpty()) used.append(value.trimmed());
    };
    addPort(m_settings.imuSerialPort);
    addPort(m_settings.wheelCanSerialPort);
    addPort(m_settings.leftMotorSerialPort);
    addPort(m_settings.rightMotorSerialPort);
    for (int axis = 0; axis < 3; ++axis)
        for (const auto &motor : m_settings.clampMotors[axis]) addPort(motor.serialPort);
    if (used.contains(port, Qt::CaseInsensitive)) {
        appendLog(QStringLiteral("实体遥控器：%1 已被底盘/IMU/夹子电机占用，未连接").arg(port));
        return false;
    }

    const auto profile =
        crawling::RemotePlatformRegistry::instance().profile(m_remotePlatformId);
    m_remoteMapper->setProfile(profile);
    rebuildRemoteMonitor();
    QString error;
    if (!m_remoteReader->open(profile, port, &error)) {
        appendLog(QStringLiteral("实体遥控器打开失败：%1").arg(error));
        return false;
    }
    m_remotePortName = port;
    if (m_remoteConnectButton) m_remoteConnectButton->setEnabled(false);
    if (m_remoteDisconnectButton) m_remoteDisconnectButton->setEnabled(true);
    if (m_remotePlatformCombo) m_remotePlatformCombo->setEnabled(false);
    saveRemoteInputSettings();
    appendLog(QStringLiteral("实体遥控器已连接 %1（平台 %2，只读监视，需勾选接管才驱动）")
                  .arg(port, profile.displayName));
    return true;
}

void RobotControlPanel::disconnectRemoteInput(const QString &reason)
{
    if (!m_remoteReader) return;
    const bool wasOpen = m_remoteReader->isOpen();
    m_remoteReader->close();
    resetRemoteOutputs(reason);
    if (m_remoteConnectButton) m_remoteConnectButton->setEnabled(true);
    if (m_remoteDisconnectButton) m_remoteDisconnectButton->setEnabled(false);
    if (m_remotePlatformCombo) m_remotePlatformCombo->setEnabled(true);
    if (wasOpen)
        appendLog(QStringLiteral("实体遥控器已断开（%1）").arg(reason));
}

void RobotControlPanel::resetRemoteOutputs(const QString &reason)
{
    if (m_forward || m_reverse || m_left || m_right) {
        m_forward = m_reverse = m_left = m_right = false;
        for (QPushButton *button :
             {m_forwardButton, m_reverseButton, m_leftButton, m_rightButton}) {
            if (button) button->setDown(false);
        }
        sendMotionCommand();
    }
    for (int axis = 0; axis < 3; ++axis)
        if (m_clampControls) m_clampControls->applyExternalJogAxis(axis, 0);
    if (m_remoteMapper) m_remoteMapper->reset();
    appendLog(QStringLiteral("实体遥控器输出已归零（%1）").arg(reason));
}

void RobotControlPanel::applyRemoteDriveAxes(int linear, int angular)
{
    if (m_returning)
        finishReturn(QStringLiteral("遥控器方向介入，一键返回已中止"), false);
    if (m_autoCorrectionActive || m_autoCorrectionStartPending) {
        // 纠偏占用期间手动通道关闭：必须把标志清掉，否则纠偏停止后车会突然走。
        if (m_forward || m_reverse || m_left || m_right)
            resetRemoteOutputs(QStringLiteral("correction_active"));
        return;
    }
    // 操作员正在按界面方向键（或已长按锁定）时以界面为准，摇杆不抢。
    if (m_pressedJogButton || m_jogLatched) return;

    const bool forward = linear > 0;
    const bool reverse = linear < 0;
    const bool left = angular < 0;
    const bool right = angular > 0;
    if (forward == m_forward && reverse == m_reverse && left == m_left &&
        right == m_right)
        return;

    m_forward = forward;
    m_reverse = reverse;
    m_left = left;
    m_right = right;
    if (m_forwardButton) m_forwardButton->setDown(forward);
    if (m_reverseButton) m_reverseButton->setDown(reverse);
    if (m_leftButton) m_leftButton->setDown(left);
    if (m_rightButton) m_rightButton->setDown(right);
    sendMotionCommand();
}

void RobotControlPanel::applyRemoteMotorJog(int axis, int index, int percent)
{
    if (!m_clampControls) return;
    if (!m_remoteMapper || !m_remoteMapper->armed()) percent = 0;
    m_clampControls->applyExternalJog(axis, index, percent);
}

void RobotControlPanel::handleRemoteAction(int action)
{
    const auto kind = static_cast<crawling::RemoteAction>(action);
    QString name;
    switch (kind) {
    case crawling::RemoteAction::Enable:
        name = QStringLiteral("底盘使能");
        if (m_enableButton) m_enableButton->click();
        break;
    case crawling::RemoteAction::StartCorrection:
        name = QStringLiteral("启动自动纠偏");
        if (m_autoCorrectionStart) m_autoCorrectionStart->click();
        break;
    case crawling::RemoteAction::StopCorrection:
        name = QStringLiteral("停止自动纠偏");
        if (m_autoCorrectionStop) m_autoCorrectionStop->click();
        break;
    case crawling::RemoteAction::PauseToggle:
        name = QStringLiteral("暂停/继续");
        if (m_stopMotionButton) m_stopMotionButton->click();
        break;
    case crawling::RemoteAction::UltrasoundStart:
        name = QStringLiteral("超声启动");
        // 与 R2（暂停）一致走本地信号：MainWindow 的槽在远程模式下会转成
        // ultrasound.acquisition.start，同时同步“启动/停止”按钮状态；
        // 直接发远程请求会让 UI 按钮保持不变，看起来像按键没生效。
        emit remoteUltrasoundStartRequested();
        break;
    case crawling::RemoteAction::UltrasoundPause:
        name = QStringLiteral("超声暂停/继续");
        emit remoteUltrasoundPauseRequested();
        break;
    case crawling::RemoteAction::UltrasoundStop:
        name = QStringLiteral("超声停止");
        emit remoteUltrasoundStopRequested();
        break;
    case crawling::RemoteAction::OneKeyReturn:
        name = QStringLiteral("一键返回纠偏起点");
        oneKeyReturn();
        break;
    case crawling::RemoteAction::EmergencyStop:
        name = QStringLiteral("紧急停止");
        emergencyStop();
        break;
    }
    if (!name.isEmpty())
        appendLog(QStringLiteral("实体遥控器按键触发：%1").arg(name));
}

void RobotControlPanel::loadRemoteInputSettings()
{
    QSettings settings(remoteInputSettingsFile(), QSettings::IniFormat);
    const QString platformId =
        settings.value(QStringLiteral("platform"), QStringLiteral("hc10pro")).toString();
    const QString port = settings.value(QStringLiteral("port")).toString().trimmed();
    const bool takeover = settings.value(QStringLiteral("takeover"), false).toBool();

    m_remotePlatformId = platformId.isEmpty() ? QStringLiteral("hc10pro") : platformId;
    if (!port.isEmpty()) {
        m_remotePortName = port;
    } else if (m_remotePortName.isEmpty()) {
        // 首次启动没有 ini：回退到平台默认串口，让“启动即自动连接”真正生效。
        // 连接成功后 saveRemoteInputSettings() 写出 ini，后续按保存的端口连接。
        m_remotePortName =
            crawling::RemotePlatformRegistry::instance()
                .profile(m_remotePlatformId)
                .defaultPort;
    }

    if (m_remoteMapper) {
        const auto profile =
            crawling::RemotePlatformRegistry::instance().profile(m_remotePlatformId);
        if (m_remoteMapper->profile().id != profile.id)
            m_remoteMapper->setProfile(profile);
    }
    refreshRemotePlatforms();
    refreshRemotePorts();
    if (m_remoteTakeoverCheck) {
        const QSignalBlocker blocker(m_remoteTakeoverCheck);
        m_remoteTakeoverCheck->setChecked(takeover);
    }
    // 接管复选框只在“小车信息”对话框里创建；软件启动时对话框尚未打开，
    // 此时也必须把保存的接管状态应用到 mapper，否则手柄按键一直无效，
    // 表现为“必须点开小车信息页面才能控制”。
    if (m_remoteMapper) m_remoteMapper->setTakeoverEnabled(takeover);
    rebuildRemoteMonitor();
}

void RobotControlPanel::saveRemoteInputSettings()
{
    QSettings settings(remoteInputSettingsFile(), QSettings::IniFormat);
    settings.setValue(QStringLiteral("platform"), m_remotePlatformId);
    if (m_remotePortCombo)
        settings.setValue(QStringLiteral("port"),
                          m_remotePortCombo->currentText().trimmed());
    if (m_remoteTakeoverCheck)
        settings.setValue(QStringLiteral("takeover"), m_remoteTakeoverCheck->isChecked());
    settings.sync();
}
