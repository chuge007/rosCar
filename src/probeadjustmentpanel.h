#pragma once

#include "drive_settings.h"

#include <QHash>
#include <QPointer>
#include <QWidget>

class QComboBox;
class QLabel;
class QSpinBox;
class QDoubleSpinBox;
class QPushButton;

namespace pa1664::remote { class RemoteWorkbenchSession; }

namespace crawling {
class ClampMotorController;
class ClampMotorSettingsWidget;
class ClampMotorControlWidget;
}

class ProbeAdjustmentPanel final : public QWidget
{
    Q_OBJECT
public:
    explicit ProbeAdjustmentPanel(QWidget *parent = nullptr);
    ProbeAdjustmentPanel(crawling::ClampMotorController *controller,
                         QWidget *parent);
    ProbeAdjustmentPanel(crawling::ClampMotorController *controller,
                         pa1664::remote::RemoteWorkbenchSession *remoteSession,
                         QWidget *parent);
    ~ProbeAdjustmentPanel() override;

private:
    void refreshPorts();
    void loadSettings();
    void saveSettings();
    bool applySettings();

    QPointer<crawling::ClampMotorController> m_controller;
    pa1664::remote::RemoteWorkbenchSession *m_remoteSession = nullptr;
    crawling::DriveSettings m_settings;
    QHash<int, double> m_remotePositions;
    crawling::ClampMotorSettingsWidget *m_motorSettings = nullptr;
    crawling::ClampMotorControlWidget *m_motorControls = nullptr;
    QLabel *m_status = nullptr;
    QComboBox *m_spacingMotorCombo = nullptr;
    QDoubleSpinBox *m_spacingGearSpin = nullptr;
    QLabel *m_spacingProtocolLabel = nullptr;
    QComboBox *m_spacingDirectionCombo = nullptr;
    QDoubleSpinBox *m_minSpacingSpin = nullptr;
    QPushButton *m_resetZeroButton = nullptr;
    QDoubleSpinBox *m_targetSpacingSpin = nullptr;
    QPushButton *m_moveToSpacingButton = nullptr;
    QLabel *m_currentSpacingLabel = nullptr;
    QDoubleSpinBox *m_measuredTravelSpin = nullptr;
    QPushButton *m_calibrateRatioButton = nullptr;
    int m_spacingMotorAxis = -1;
    int m_spacingMotorIndex = -1;
    double m_spacingZeroDegrees = 0.0;
    bool m_spacingZeroValid = false;
    // 仅用于间距换算：+1 角度增大→间距变大，-1 角度增大→间距变小。
    // 与 ClampMotorSettings::sign（手动点动方向）完全独立。
    double m_spacingDirection = 1.0;
    // 本页独立的换算参数：电机转一圈丝杆前进多少 mm，不关联小车配置。
    double m_spacingGearRatio = 10.0;
    bool m_resetZeroPending = false;
    int m_resetZeroAttempts = 0;
    bool m_refreshingSpacingMotors = false;
    bool m_remoteClampConnected = false;

    void refreshSpacingMotors();
    void saveSpacingSettings();
    const crawling::ClampMotorSettings *spacingMotor() const;
    void onSpacingMotorChanged(int index);
    void onSpacingDirectionChanged(int index);
    bool ensureSpacingConnection();
    void requestSpacingPosition();
    void onResetZero();
    void onMoveToSpacing();
    void onCalibrateGearRatio();
    bool knownSpacingPosition(double *degrees) const;
    void onPositionReceived(int axis, int index, double degrees);
};
