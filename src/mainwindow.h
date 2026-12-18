#pragma once

#include "framedecoderworker.h"
#include "rawpacket.h"
#include "scanpalette.h"
#include <QColor>
#include <QJsonDocument>
#include <QJsonObject>
#include <QElapsedTimer>
#include <QHash>
#include <QMainWindow>
#include <QMutex>
#include <QQueue>

class AScanWidget;
class BScanWidget;
class CScanWidget;
class DeviceController;
class EScanWidget;
class FrameRecorder;
class FrameDecoderWorker;
class FramePlayer;
class ScanWaveformCache;
class QAction;
class QCloseEvent;
class QDockWidget;
class QLabel;
class QLineEdit;
class QProcess;
class QPushButton;
class QSpinBox;
class QDoubleSpinBox;
class QSlider;
class QStackedWidget;
class QThread;
class QTabWidget;
class QToolBar;
class ParameterPanel;
class RemoteControlServer;
class RobotControlPanel;
namespace crawling { class ClampMotorController; }
namespace pa1664::remote {
class RemoteUltrasoundSource;
class RemoteWorkbenchSession;
}

class MainWindow : public QMainWindow
{
    Q_OBJECT
public:
    explicit MainWindow(QWidget *parent = nullptr);
    explicit MainWindow(pa1664::remote::RemoteWorkbenchSession *remoteSession,
                        QWidget *parent = nullptr);
    ~MainWindow() override;

protected:
    void closeEvent(QCloseEvent *event) override;

private slots:
    void connectDevice();
    void acceptDecodedFrame(DecodedFrame frame, int groupId, int deviceId);
    void acceptGroupScanBatch(GroupScanFrameBatch frames, int deviceId);
    void updateStatus();
    void updateParametersForPlot();
    void saveConfig();
    void loadConfig();
    void openRecording();
    void toggleRecording();
    void openRemoteDesktop();
    void openRobotControl();
    void processPlaybackFrame(const QByteArray &packet, int pointCount, int beamCount);
    void saveScanSession();
    void loadScanSession();
    void exportScanImage(bool includeWaveform);
    void showScreenLayoutDialog();

private:
    enum ScreenLayoutMode {
        AutomaticScreenLayout = 0,
        SingleWindowLayout = 1,
        DualWindowLayout = 2
    };

    void applyScreenLayout();
    void buildUi();
    void buildMenus();
    void showPaletteDialog();
    void applyPaletteSettings();
    void showMessage(const QString &text, bool error);
    void renderCurrentFrame(bool newlyAcquired);
    void updateDecoderSettings();
    void updateImagingGates();
    void setScanView(int index);
    void synchronizeDepthCursor(double depth, bool visible);
    void showPanelSection(int index);
    int currentGroupId() const;
    int encoderCountsPerCellA(int groupId) const;
    int encoderCountsPerCellB(int groupId) const;
    void updateEncoderPrecisionDisplay();
    BScanWidget *ensureBScan(int groupId);
    CScanWidget *ensureCScan(int groupId);
    void selectCurrentGroupViews();
    void restoreCurrentGroupControls();
    void clearAllScanHistories();
    void updateEncoderCalibration();
    void setScanSessionActive(bool active);
    void setScanCachingPaused(bool paused);
    void startAcquisitionFromUi();
    void enqueueGroupScanBatch(const GroupScanFrameBatch &frames, int deviceId);
    void drainPendingGroupScanBatches();
    void applyRemoteStatus(const QJsonObject &status);
    // 状态页的运维动作：小车端卡死后，从这里把主机进程重启掉。
    void restartRobotHost();
    // 状态页的运维动作：选安装包上传到小车端并静默覆盖安装/重启。
    void updateRobotHost();
    // 状态页的运维动作：按每台已配置电机的协议清除其错误状态。
    void clearMotorAlarms();
    void stopAcquisition();
    void refreshGeometry();

signals:
    void decoderSettingsChanged(QVector<GroupScanSettings> groups,
                                int displayGroupId);
    void decoderRecordingChanged(bool enabled);
    void bWaveformRequested(int groupId, int column, double depth);
    void cWaveformRequested(int groupId, int gate, int x, int y);
    void waveformCacheReset();
    void waveformCacheGroupReset(int groupId, int mode);
    void waveformCacheStatisticsRequested();
    void waveformCachingChanged(bool enabled);

private:
    pa1664::remote::RemoteWorkbenchSession *m_remoteSession = nullptr;
    pa1664::remote::RemoteUltrasoundSource *m_remoteUltrasound = nullptr;
    QJsonObject m_remoteStatus;
    QJsonDocument m_remoteHardwareConfig;
    bool m_remoteMode = false;
    bool m_parameterSnapshotReady = false;
    DeviceController *m_device = nullptr;
    FrameRecorder *m_recorder = nullptr;
    QThread *m_recorderThread = nullptr;
    FrameDecoderWorker *m_decoder = nullptr;
    QThread *m_decoderThread = nullptr;
    ScanWaveformCache *m_waveformCache = nullptr;
    QThread *m_waveformCacheThread = nullptr;
    FramePlayer *m_player = nullptr;
    RemoteControlServer *m_remoteControl = nullptr;
    QProcess *m_remoteDesktopProcess = nullptr;
    RobotControlPanel *m_robotPanel = nullptr;
    crawling::ClampMotorController *m_clampController = nullptr;
    QThread *m_clampThread = nullptr;
    QTabWidget *m_workspace = nullptr;
    QMainWindow *m_robotWindow = nullptr;
    ScreenLayoutMode m_screenLayoutMode = AutomaticScreenLayout;
    QString m_ultrasoundScreenName;
    ParameterPanel *m_parameters = nullptr;
    AScanWidget *m_aScan = nullptr;
    EScanWidget *m_eScan = nullptr;
    BScanWidget *m_bScan = nullptr;
    CScanWidget *m_cScan = nullptr;
    QStackedWidget *m_bScanStack = nullptr;
    QStackedWidget *m_cScanStack = nullptr;
    QHash<int, BScanWidget *> m_bScans;
    QHash<int, CScanWidget *> m_cScans;
    QStackedWidget *m_mapTabs = nullptr;
    QLineEdit *m_address = nullptr;
    QSpinBox *m_deviceId = nullptr;
    QSpinBox *m_beam = nullptr;
    QDoubleSpinBox *m_cPrecision = nullptr;
    // 调色盘状态：色带、幅值上限、显示上下限与阈值分段由「工具 → 调色盘」统一设置。
    int m_paletteMode = 4;       // 默认 TOFD 灰阶
    int m_paletteScaleMode = 1;  // BScanWidget::DynamicScale
    double m_paletteFixedMaximum = 100.0;
    double m_paletteLower = 0.0;
    double m_paletteUpper = 100.0;
    double m_paletteGamma = 1.0;
    QColor m_customPaletteStart = QColor(0, 8, 70);
    QColor m_customPaletteEnd = QColor(255, 255, 255);
    int m_colorRuleMode = ScanPalette::ContinuousColorRule;
    QVector<ScanPalette::ThresholdColorBand> m_thresholdBands;
    QLabel *m_serviceStatus = nullptr;
    QLabel *m_hardwareStatus = nullptr;
    QLabel *m_groupStatus = nullptr;
    QLabel *m_encoderStatus = nullptr;
    QLabel *m_statusCaptureDetail = nullptr;
    QLabel *m_tailInfo = nullptr;
    QLabel *m_measurements = nullptr;
    QLabel *m_cacheStatus = nullptr;
    QLabel *m_cachePathLabel = nullptr;
    QLabel *m_cacheSizeLabel = nullptr;
    QLabel *m_cacheContentLabel = nullptr;
    QLabel *m_cacheUpdatedLabel = nullptr;
    QLabel *m_recordingPathLabel = nullptr;
    QVector<QLabel *> m_vehicleMetrics;
    QPushButton *m_restartHost = nullptr;
    QPushButton *m_updateHost = nullptr;
    QLabel *m_restartHostState = nullptr;
    QPushButton *m_clearMotorAlarm = nullptr;
    bool m_hostUpdatePending = false;
    QMetaObject::Connection m_hostUpdateOnlineConnection;
    QLabel *m_motorAlarmState = nullptr;
    QPushButton *m_connect = nullptr;
    QPushButton *m_record = nullptr;
    QPushButton *m_eViewButton = nullptr;
    QPushButton *m_bViewButton = nullptr;
    QToolBar *m_actionRail = nullptr;
    QDockWidget *m_panelDock = nullptr;
    QStackedWidget *m_panelPages = nullptr;
    QLabel *m_panelTitle = nullptr;
    QAction *m_startAction = nullptr;
    QAction *m_pauseAction = nullptr;
    QAction *m_stopAction = nullptr;
    QSlider *m_captureToggle = nullptr;
    bool m_panelPositioned = false;
    DecodedFrame m_lastFrame;
    QHash<int, DecodedFrame> m_groupLastFrames;
    QHash<int, int> m_groupScanModes;
    QHash<int, int> m_groupSelectedBeam;
    QHash<int, double> m_groupEncoderPrecision;
    QElapsedTimer m_auxUiClock;
    double m_rangeStart = 0;
    double m_rangeEnd = 50;
    double m_encoderMmPerCountA = 3.14159265358979323846 * 500.0 / 4096.0;
    double m_encoderMmPerCountB = 3.14159265358979323846 * 500.0 / 4096.0;
    quint64 m_encoderGeometryRevision = 0;
    bool m_restoringGroupControls = false;
    bool m_reviewingScanWaveform = false;
    bool m_decoderSdkReady = false;
    bool m_parameterPresetsLoaded = false;
    bool m_scanSessionActive = false;
    bool m_scanCachingPaused = false;
    bool m_encoderDebugPausedScan = false;
    bool m_waitingForTrackingStart = false;
    bool m_captureWasActiveBeforeApply = false;
    // 一次参数下发可能被连续补发（applyStarted/applyFinished 成对重复），
    // 只有首个 applyStarted 停采集、末个 applyFinished 恢复采集。
    bool m_applyTransactionActive = false;
    QMutex m_pendingScanMutex;
    QHash<GroupScanFrameKey, GroupScanFrame> m_pendingScanFrames;
    QHash<GroupScanFrameKey, int> m_pendingScanScores;
    QQueue<GroupScanFrameKey> m_pendingScanOrder;
    qint64 m_pendingScanBytes = 0;
    qint64 m_pendingScanPeakBytes = 0;
    quint64 m_pendingScanDropped = 0;
    int m_pendingScanDeviceId = -1;
    QHash<GroupScanFrameKey, GroupScanFrame> m_drainScanFrames;
    QHash<GroupScanFrameKey, int> m_drainScanScores;
    QQueue<GroupScanFrameKey> m_drainScanOrder;
    qint64 m_drainScanBytes = 0;
    int m_drainScanDeviceId = -1;
    QTimer *m_scanUiTimer = nullptr;
    QElapsedTimer m_scanUiTimerClock;
    qint64 m_lastScanUiGapMs = 0;
    qint64 m_lastDrainDurationUs = 0;
    qint64 m_lastAcceptDurationUs = 0;
    QElapsedTimer m_scanUiTelemetryClock;
    int m_activePresetId = 0;
    QString m_scanCachePath;
};
