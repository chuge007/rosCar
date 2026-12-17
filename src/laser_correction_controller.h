#pragma once

#include "drive_types.h"
#include "laser_gap_detector.h"
#include "laser_path_estimator.h"
#include "laser_seam_trajectory.h"
#include "enhanced_weld_locator.h"
#include "simple_weld_locator.h"  // 新增：极简焊道定位
#include "seam_state_machine.h"   // 新增：焊道状态机

#include <QElapsedTimer>
#include <QImage>
#include <QObject>
#include <QMutex>
#include <QTimer>
#include <QVector>
#include <QVector3D>
#include <QStringList>

namespace crawling {

struct LaserCorrectionSettings {
  // Nominal image scale; physical calibration cannot be inferred from a
  // monochrome camera image. Pixel/ratio logs remain the primary evidence.
  double imageLateralSpanM = 0.20;
  double segmentLengthM = 0.03;
  double sampleSpacingM = 0.004;
  int minimumFitSamples = 8;
  double minimumFitSpanRatio = 0.45;
  double maximumFitRmsErrorM = 0.015;
  double returnToleranceM = 0.004;
  int settleTimeMs = 300;

  double proportionalGain = 3.0;
  double derivativeGain = 0.12;
  double derivativeAlpha = 0.18;
  // Kept for source/configuration compatibility. The vehicle coordinate
  // convention is fixed in the controller; this is no longer a UI setting.
  int steeringSign = 1;
  double targetSpeedMps = 0.005;
  // Legacy configuration fields retained for compatibility. Cruise speed
  // no longer scales with heading, boundary margin or observation quality.
  double minSpeedScale = 0.60;
  double speedReductionGain = 0.5;
  // Blend each newly fitted path into the current target instead of changing
  // the requested vehicle heading in one step.
  double headingFitBlend = 0.25;
  // Geometry-based steering limit. The controller applies this to the
  // current forward speed, so the turn remains a translating turn instead of
  // a pivot while still allowing stale measurements to be corrected promptly.
  // Keep the correction gentle, but do not make a 10--20 mm/s vehicle
  // effectively unable to turn. The previous 0.35 rad/m cap limited a
  // 12 mm/s run to about 0.24 deg/s, which made stale measurements dominate.
  double maximumCurvatureRadPerM = 1.50;
  // Keep the weld near the optical scan center. The nominal lookahead
  // converts lateral image error into a gentle steering curvature.
  double laserCenterFeedbackGain = 0.60;
  double laserCenterLookaheadM = 0.25;
  // Fast raw-image lateral feedback gain. The gap position is the freshest
  // measure of whether the weld is leaving the laser's usable center region.
  // This drives the geometry-saturating lookahead loop, not the fitted path.
  double laserCenterAngularGain = 1.80;
  // Keep the inner wheel moving during correction. The previous 0.45 rad/s
  // cap was too aggressive at low speed and could turn almost in place.
  double minimumInnerWheelRatio = 0.45;
  double maxAngularRadps = 0.25;
  double maxAngularAccelerationRadps2 = 0.20;
  double maxLinearAccelerationMps2 = 0.05;

  double wheelRadiusM = 0.040;
  double trackWidthM = 0.300;
  // 激光原始帧采集超时阈值（毫秒）。提升至 500ms 以容忍短暂的处理延迟。
  // 在纠偏过程中，焊道检测可能正常但激光数据传输出现短暂波动（~200ms）。
  // 过低的阈值会导致误触发停止。与 detectionTimeoutMs 对齐。
  int imageTimeoutMs = 500;
  int telemetryTimeoutMs = 600;
  int detectionTimeoutMs = 500;
  int transientDetectionHoldMs = 500;
  // A rejected candidate or temporarily unusable SDK profile is not a camera
  // outage. Reduce stale steering authority while fresh source frames are
  // used to reacquire the main weld.
  int detectionRecoveryTimeoutMs = 1800;
  // Allow the low-speed chassis time to overcome static friction and return
  // its first measured wheel motion before declaring a true stall.
  int motionStallTimeoutMs = 8000;
  LaserGapDetectorConfig detector;

  // 焊道定位算法选择
  enum class WeldLocatorType {
      ORIGINAL,       // 原始ProfileWeldDetector算法
      ENHANCED,       // 增强型多尺度算法
      SIMPLE          // 极简算法（推荐）
  };
  WeldLocatorType weldLocatorType = WeldLocatorType::SIMPLE;  // 默认使用极简算法
};

struct LaserCorrectionStatus {
  bool active = false;
  bool paused = false;
  // 一键返回纠偏起点：后退过程中若识别到焊道则沿焊道反向纠偏，
  // 丢失焊道时继续直行后退，到达目标里程后停车。
  bool returnToStart = false;
  bool returnCompleted = false;
  double returnTravelM = 0.0;
  double returnTargetM = 0.0;
  bool gapValid = false;
  bool horizontalLaser = true;
  // Position in the full camera axis. gapCenterRatio remains the position
  // inside the currently visible laser-line span for diagnostics/tracking.
  double gapAbsoluteCenterRatio = 0.5;
  double gapCenterRatio = 0.5;
  double referenceGapAbsoluteCenterRatio = 0.5;
  bool edgeBreakFallback = false;
  // The current image supplied a sustained displaced laser contour rather
  // than a dark interruption in the fitted baseline band. It is a live,
  // lower-authority observation, not the same as a held previous frame.
  bool contourFallback = false;
  bool detectionHeld = false;
  bool baselineSupported = false;
  double baselineOffsetPx = 0.0;
  double baselineSlope = 0.0;
  double baselineHalfWidthPx = 0.0;
  // Full-image lateral coordinate converted into the vehicle frame. The
  // configured convention maps increasing raw-image X to positive vehicle
  // right-turn correction and is shared by the live loop and point cloud.
  double gapLateralM = 0.0;
  double leftEdgeLateralM = 0.0;
  double rightEdgeLateralM = 0.0;
  double confidence = 0.0;
  double segmentProgressM = 0.0;
  double fittedAngleRad = 0.0;
  double headingErrorRad = 0.0;
  double fitRmsErrorM = 0.0;
  double linearCommandMps = 0.0;
  double angularCommandRadps = 0.0;
  double laserCenterErrorM = 0.0;
  double laserCenterCorrectionRad = 0.0;

  // 焊道定位状态机相关
  SeamLocalizationState seamState = SeamLocalizationState::NotDetected;
  QString seamStateDescription;
  bool laserCenterCalibrated = false;
  double laserCenterOffset = 0.0;  // 激光中心偏移（mm）

  int gapStartPx = -1;
  int gapEndPx = -1;
  int supportingSamples = 0;
  int collectedSamples = 0;
  int cycleCount = 0;
  QString phase;
  QString reason;
  QString trajectoryDirectory;
  QString lastTrajectoryImage;
};

class LaserCorrectionController final : public QObject {
  Q_OBJECT

 public:
  explicit LaserCorrectionController(QObject* parent = nullptr);
  // Thread-safe mailbox entry; the sensor thread only replaces pending input.
  void submitProfileFrame(const QVector<QVector3D>& points, quint32 sourceFrameNumber,
                          qint64 receivedAtEpochMs);

 public slots:
  void setSettings(const crawling::LaserCorrectionSettings& settings);
  void setProfileTemplates(
      const QVector<crawling::ProfileWeldTemplate>& templates);
  void setProfileTuning(const crawling::ProfileWeldTuning& tuning);
  void setProfileDetectionMode(crawling::ProfileDetectionMode mode);
  void setProfileInputTimeout(int timeoutMs);
  void setProfileDetectionTraceEnabled(bool enabled);
  void setEnabled(bool enabled);
  // 带原因停止：Host 侧必须用这个入口，否则 setEnabled(false) 会把
  // operator_timeout / operator_stop 等真实原因覆盖成固定文案，
  // 现场无法区分"谁停的纠偏"。
  void requestStop(const QString& reason);
  void setPaused(bool paused);
  // 一键返回纠偏起点：以 speedMps 后退 distanceM，过程中按焊道检测做反向纠偏。
  void startReturnToStart(double speedMps, double distanceM);
  void shutdown();
  void processCameraImage(const QImage& image);
  void processProfileFrame(const QVector<QVector3D>& points, quint32 sourceFrameNumber,
                           qint64 receivedAtEpochMs);
  void processCameraFrame(const QImage& image, quint32 sourceFrameNumber,
                          qint64 receivedAtEpochMs);
  void processDriveTelemetry(const crawling::DriveTelemetry& telemetry);
  void trajectorySessionStarted(quint64 sessionId, const QString& directory);
  void trajectoryImageSaved(quint64 sessionId, const QString& path);
  void trajectorySaveFailed(quint64 sessionId, const QString& error);
  void rawFrameSaved(quint64 sessionId, quint64 frameSequence,
                     const QString& path, const QString& error);

 signals:
  void commandChanged(double linearMps, double angularRadps);
  void statusChanged(const crawling::LaserCorrectionStatus& status);
  void logMessage(const QString& message);
  // Emitted when tracking phase starts after survey completes.
  // Ultrasound data collection should wait for this signal.
  void trackingPhaseStarted();
  // High-rate structured diagnostics are written to disk but intentionally
  // kept out of the operator console.
  void diagnosticLogMessage(const QString& message);
  void profileDetectionTraceBatch(const QStringList& messages);
  void profileDiagnosticBatch(const QStringList& messages);
  void profileInputTimeoutChanged(int timeoutMs);
  void rawFrameReady(quint64 sessionId, quint64 frameSequence,
                      const QImage& image, const QString& metadataJson);
  void cameraObservationReady(const QImage& image,
                               const crawling::LaserGapDetection& detection);
  void profileObservationReady(const QVector<QVector3D>& points,
                               const crawling::LaserGapDetection& detection,
                               quint32 sourceFrameNumber, qint64 receivedAtEpochMs);
  void trajectorySessionRequested(quint64 sessionId);
  void trajectorySegmentReady(
      quint64 sessionId,
      const QVector<crawling::LaserEdgeSample>& scanSamples,
      const crawling::LaserPathFit& fit, double segmentLengthM,
      double lateralSpanM, const QString& label);

  // ========== 新增：焊道状态机信号 ==========
  void seamStateChanged(SeamLocalizationState state, QString description);
  void seamLocated();
  void seamLost();
  void calibrationCompleted(double offset);

 private slots:
  void watchdogTick();

 private:
  void consumeLatestProfileFrame();
  void recordProfileDiagnostic(quint32 frame, qint64 receivedAtEpochMs,
                               qint64 entryAgeMs, const LaserGapDetection* detection,
                               const QString& reason, qint64 processingMs,
                               ProfileWeldDetectionTrace& trace);
  void flushProfileDiagnostics(const QString& reason);
  void processObservation(const QImage& image,
                          const QVector<QVector3D>* profile,
                          ProfileWeldDetectionTrace* profileTrace = nullptr);
  enum class Phase {
    Idle,
    AwaitingInputs,
    SurveyForward,
    PauseBeforeReturn,
    SurveyReturn,
    PauseBeforeTracking,
    TrackingForward,
    ReturnToStart,
  };

  bool telemetryUsable(const crawling::DriveTelemetry& telemetry) const;
  // 区分“纠偏线程队列延迟”与“底盘真断流”的会话终止阈值：
  // telemetryTimeoutMs 内没有遥测只停车（保持会话），超过它才终止会话。
  qint64 telemetrySessionStopMs() const;
  bool phaseNeedsLaser() const;
  bool phaseMoves() const;
  bool wheelsStopped() const;
  void tryStartSurvey();
  void beginInitialSurvey();
  void beginTrackingSegment();
  void resetGapTracker();
  void beginSeamReacquisition(const QString& reason);
  void updateCenterErrorTrend(qint64 now);
  void resetPhaseTravel();
  void integrateWheelMotion(qint64 now, qint64 previousTelemetryMs,
                            double previousLeftSpeedMps,
                            double previousRightSpeedMps);
  bool stopIfMotionStalled(qint64 now);
  bool stopIfImageTimedOut(qint64 now);
  bool stopIfScanBoundaryUnsafe(qint64 now);
  void updateScanBoundaryObservation(const LaserGapDetection& detection,
                                     int axisLengthPx, qint64 receivedMs,
                                     bool identityConfirmed = true);
  void advanceFromTelemetry(qint64 now);
  void appendCurrentEdgeSample();
  void logRawFrameDiagnostic(const LaserRawFrameDiagnostic& diagnostic,
                             const LaserGapDetection& detection,
                             const LaserGapDetectorConfig& config, qint64 now);
  void queueRawFrame(const QImage& image, const LaserRawFrameDiagnostic& diagnostic,
                     const LaserGapDetection& detection,
                     const LaserGapDetectorConfig& config, qint64 now);
  bool fitCollectedPath(QString* error);
  void beginTrajectorySession();
  void queueTrajectoryImage(const LaserPathFit& fit, const QString& label);
  void resetControllerError();
  void logDetectionDiagnostic(const LaserGapDetection& detection, qint64 now);
  void resetSession();
  void setPhase(Phase phase, const QString& reason, bool writeLog = true);
  QString phaseName(Phase phase) const;
  QString runningReason() const;
  double updateForwardSpeedSupervisor(qint64 now, double deltaSeconds,
                                      double boundaryScale);
  double laserBoundaryMargin(qint64 now) const;
  double boundaryPredictionDisplacement(qint64 now) const;
  int boundaryReturnDirection(qint64 now) const;
  void applyCommand(double targetLinearMps, double targetAngularRadps,
                    double deltaSeconds,
                    double curvatureLimitRadPerM = -1.0);
  void commandImmediateStop(const QString& reason);
  void stop(const QString& reason);
  void publishStatus();
  void emitProfileDetectionTrace(
      crawling::ProfileWeldDetectionTrace& trace);

  LaserCorrectionSettings settings_;
  LaserCorrectionStatus status_;
  Phase phase_ = Phase::Idle;
  QElapsedTimer clock_;
  QTimer watchdog_;
  qint64 enabledAtMs_ = -1;
  qint64 phaseStartedMs_ = -1;
  qint64 lastImageMs_ = -1;
  qint64 lastValidDetectionMs_ = -1;
  double lastObservedGapAbsoluteCenterRatio_ = 0.5;
  // Detection-loss search starts toward the side the seam was leaving.
  qint64 searchBiasLossMs_ = -1;
  int searchBiasDirection_ = 1;
  bool lastObservedWasContour_ = false;
  qint64 lastTelemetryMs_ = -1;
  qint64 lastStartupDiagnosticMs_ = -1;
  qint64 lastInvalidTelemetryDiagnosticMs_ = -1;
  qint64 previousControlMs_ = -1;
  qint64 lastCommandMs_ = -1;
  qint64 lastPhaseCommandDiagnosticMs_ = -1;
  qint64 lastControlDiagnosticMs_ = -1;
  qint64 lastDetectionDiagnosticMs_ = -1;
  qint64 lastCenterTrendSampleMs_ = -1;
  qint64 lastRawFrameDiagnosticMs_ = -1;
  qint64 lastProfileFrameDiagnosticMs_ = -1;
  qint64 lastInactiveProfileProcessMs_ = -1;
  double profileAxisHalfSpanX_ = 0.0;
  qint64 lastRawFrameSaveMs_ = -1;
  bool rawFrameSavePending_ = false;
  bool rawArchiveDisabled_ = false;
  quint64 rawFramePendingSessionId_ = 0;
  quint64 rawFramePendingSequence_ = 0;
  qint64 sourceReceivedAtEpochMs_ = -1;
  quint32 sourceFrameNumber_ = 0;
  bool sourceFrameNumberValid_ = false;
  bool processingSourceFrame_ = false;
  qint64 lastSourceRejectLogMs_ = -1;
  qint64 lastDetectorDurationMs_ = -1;
  qint64 lastFrameQueueAgeMs_ = -1;
  qint64 lastWatchdogTickMs_ = -1;
  qint64 pausedAtMs_ = -1;
  bool paused_ = false;
  qint64 lastGuidanceFitMs_ = -1;
  bool profileDetectionTraceEnabled_ = false;
  QMutex profileInputMutex_;
  QVector<QVector3D> pendingProfilePoints_;
  quint32 pendingProfileFrame_ = 0;
  qint64 pendingProfileReceivedMs_ = 0;
  bool profileInputScheduled_ = false;
  bool profileInputClosed_ = false;
  quint64 pendingProfileReplaced_ = 0;
  quint64 lastProfileReplaced_ = 0;
  quint64 totalProfileReplaced_ = 0;
  LaserGapDetection lastProfileDetection_;
  qint64 lastProfileResultEpochMs_ = 0;
  bool lastProfileMeasurementAccepted_ = false;
  QString lastProfileControlDecision_;
  QStringList profileSummaryRing_;
  QString lastProfileSummarySignature_;
  qint64 lastProfileSummaryLogMs_ = -1;
  qint64 lastProfileDetailCaptureMs_ = -1;
  qint64 profileTraceNextFaultFlushMs_ = -1;
  QVector<QStringList> profileTraceRing_;
  int profileTraceBatchCounter_ = 0;
  qint64 profileTraceCaptureUntilMs_ = -1;

  bool haveTelemetry_ = false;
  double yawRad_ = 0.0;
  double leftSpeedMps_ = 0.0;
  double rightSpeedMps_ = 0.0;
  double driveAppliedLinearMps_ = 0.0;
  double driveAppliedAngularRadps_ = 0.0;
  double leftTargetMps_ = 0.0;
  double rightTargetMps_ = 0.0;
  double phaseTravelM_ = 0.0;
  double surveyTravelM_ = 0.0;
  double returnSpeedMps_ = 0.0;
  double returnTargetDistanceM_ = 0.0;
  double returnTravelM_ = 0.0;
  double returnSeamHeadingRad_ = 0.0;
  bool returnCompleted_ = false;
  double segmentStartYawRad_ = 0.0;
  qint64 lastMotionProgressMs_ = -1;
  double lastSampleLongitudinalM_ = -1.0;
  double latestLeftEdgeM_ = 0.0;
  double latestRightEdgeM_ = 0.0;
  double measuredLeftEdgeM_ = 0.0;
  double measuredRightEdgeM_ = 0.0;
  quint64 lastCloudCameraSequence_ = 0;
  double filteredLeftEdgeM_ = 0.0;
  double filteredRightEdgeM_ = 0.0;
  bool filteredEdgeValid_ = false;
  bool gapTrackerValid_ = false;
  bool trackedGapHorizontal_ = true;
  double trackedGapCenterRatio_ = 0.5;
  double trackedGapWidthRatio_ = 0.0;
  double trackedGapAbsoluteCenterRatio_ = 0.5;
  double referenceGapAbsoluteCenterRatio_ = -1.0;
  double trackedLineStartRatio_ = -1.0;
  double trackedLineEndRatio_ = -1.0;
  double trackedGapConfidence_ = 0.0;
  qint64 lastTrackedGapMs_ = -1;
  qint64 lastTwoEdgeDetectionMs_ = -1;
  qint64 lastDetectionRejectLogMs_ = -1;
  bool detectionHeld_ = false;
  bool detectionEdgeBreakFallback_ = false;
  bool trajectoryPredictionActive_ = false;
  double desiredHeadingRad_ = 0.0;
  double filteredYawRateRadps_ = 0.0;
  double smoothedTargetAngularRadps_ = 0.0;
  // Camera-center feedback is short-filtered and measured relative to the
  // optical scan center. Path heading comes from a longer odometry-
  // frame cloud retained across tracking segments.
  double filteredGapLateralM_ = 0.0;
  bool filteredGapValid_ = false;
  qint64 lastGapFilterMs_ = -1;
  double filteredCenterAngularRadps_ = 0.0;
  double lastCenterTrendErrorM_ = 0.0;
  double centerErrorDeltaM_ = 0.0;
  double filteredCenterErrorRateMps_ = 0.0;
  double filteredSignedCenterRateMps_ = 0.0;
  bool centerErrorTrendValid_ = false;
  double trackingReferenceGapCenterRatio_ = -1.0;
  double trackingReferenceGapAbsoluteCenterRatio_ = -1.0;
  double odometryLongitudinalM_ = 0.0;
  double odometryLateralM_ = 0.0;
  double trackingTravelM_ = 0.0;
  int lastAcceptedFitDirection_ = 0;
  int pendingFitDirection_ = 0;
  int pendingFitDirectionCount_ = 0;
  double currentLinearMps_ = 0.0;
  double currentAngularRadps_ = 0.0;
  // Cruise diagnostics remain compatible with older logs. All scale fields
  // stay at one; perception and boundary risk trigger the separate stop gate.
  double speedSupervisorScale_ = 1.0;
  double speedSupervisorBoundaryScale_ = 1.0;
  double speedSupervisorObservationScale_ = 1.0;
  qint64 speedSupervisorObservationAgeMs_ = -1;
  qint64 speedSupervisorRecoverySinceMs_ = -1;
  QString speedSupervisorReason_;
  bool angularLimitLogged_ = false;
  int trackingFitFailureCount_ = 0;
  int controlDiagnosticSequence_ = 0;
  int rawFrameDiagnosticSequence_ = 0;
  quint64 cameraFrameSequence_ = 0;
  int invalidDetectionCount_ = 0;
  int reusedDetectionCount_ = 0;
  int angularDirectionChangeCount_ = 0;
  int lastAngularDirection_ = 0;
  int steeringMismatchCount_ = 0;
  // Small center-error sign changes are usually image/encoder quantization,
  // not a real request to reverse the turn. Require persistence near center
  // while retaining immediate response for a large displacement.
  int centerControlDirection_ = 0;
  int pendingCenterControlDirection_ = 0;
  int pendingCenterControlDirectionCount_ = 0;
  quint64 lastCenterDirectionCameraSequence_ = 0;
  // The detector must see the same dominant two-sided gap repeatedly before
  // the first survey is allowed to move. This prevents a startup reflection
  // or one noisy frame from becoming the tracked weld identity.
  int initialGapConfirmationCount_ = 0;
  bool initialGapConfirmationHorizontal_ = true;
  bool initialGapConfirmationContour_ = false;
  double pendingInitialGapAbsoluteCenterRatio_ = 0.5;
  double pendingInitialGapWidthRatio_ = 0.0;
  int pendingWidthJumpConfirmationCount_ = 0;
  double pendingWidthJumpWidthRatio_ = 0.0;
  double pendingWidthJumpCenterRatio_ = 0.5;
  bool boundaryProtectionLogged_ = false;
  bool boundaryContainmentActive_ = false;
  // Independent raw-pixel safety observation. Reacquisition/segment changes
  // must not clear a known edge risk or let inferred centers renew its age.
  bool boundaryObservationReliable_ = false;
  bool boundaryStopLatched_ = false;
  // A rejected candidate, or a temporarily unusable SDK profile, still
  // carries continuity evidence from the live source stream. Keep the
  // boundary age gate aligned with its bounded reacquisition window instead
  // of treating it as a hard outage.
  bool boundaryCandidateRecoveryActive_ = false;
  qint64 boundaryCandidateRecoveryUntilMs_ = -1;
  qint64 boundaryObservationMs_ = -1;
  double boundaryLineStartRatio_ = 0.0;
  double boundaryLineEndRatio_ = 1.0;
  double boundaryGapStartRatio_ = 0.5;
  double boundaryGapEndRatio_ = 0.5;
  // Kept separately: inferred edges and trajectory predictions may widen
  // the warning envelope, but must not masquerade as a fresh measurement.
  double boundaryMeasuredMarginRatio_ = 0.5;
  double boundarySignedRateRatioPerS_ = 0.0;
  // A weak feature on the stripe can make the detector report the weld
  // candidate at the far end of the scan while the chassis barely moved. The
  // measured envelope only follows a physically plausible frame-to-frame
  // displacement; anything larger keeps the last trusted envelope and is
  // counted as a divergence, so one bad frame cannot latch
  // seam_outside_scan. A sustained divergence still parks the task.
  qint64 boundaryDivergedSinceMs_ = -1;
  // A weld that really left the scan stays outside on every frame. Requiring
  // a short confirmation window keeps a single rejected-candidate frame from
  // parking the task while the containment turn is still able to recover.
  qint64 boundaryOutOfScanSinceMs_ = -1;
  qint64 lastBoundaryJumpRejectLogMs_ = -1;
  int boundaryJumpRejectCount_ = 0;
  qint64 boundaryRecoveryStartedMs_ = -1;
  double boundaryRecoveryStartMargin_ = 0.0;
  int boundaryRecoveryDirection_ = 0;
  bool centerRecoveryWindowActive_ = false;
  bool centerRecoveryProtectionLogged_ = false;
  bool centerResponseUntrusted_ = false;
  bool detectionDegradedLogged_ = false;
  double centerRecoveryWindowStartTravelM_ = 0.0;
  double centerRecoveryWindowStartYawRad_ = 0.0;
  bool reacquisitionPending_ = false;
  double centerRecoveryWindowStartErrorM_ = 0.0;
  double centerRecoveryBestErrorM_ = 0.0;
  int latestImageAxisLengthPx_ = 0;
  int latestLineStartPx_ = -1;
  int latestLineEndPx_ = -1;
  QVector<LaserEdgeSample> samples_;
  QVector<LaserEdgeSample> visualSamples_;
  QVector<LaserEdgeSample> guidanceSamples_;
  QVector<double> guidanceTravelSamples_;
  // Independent association memory survives segment and detector recovery
  // resets. It contains real observations only and expires its own priors.
  LaserSeamTrajectory seamTrajectory_;
  LaserSeamPrediction seamPrediction_;
  double lastVisualLongitudinalM_ = -1.0;
  double lastGuidanceLongitudinalM_ = -1.0;
  quint64 trajectorySessionId_ = 0;

  // 焊道定位器
  EnhancedWeldLocator enhancedWeldLocator_;
  SimpleWeldLocator simpleWeldLocator_;
  qint64 lastEnhancedAlgorithmComparisonMs_ = -1;

  // ========== 新增：焊道跟踪优化组件 ==========
  SeamStateMachine seamStateMachine_;
  LaserCenterCalibration centerCalibration_;
  std::vector<double> calibrationSamples_;
  quint64 lastCalibrationCameraSequence_ = 0;
  qint64 lastCalibrationSampleMs_ = -1;
  qint64 lastSeamStateLogMs_ = 0;
};

}  // namespace crawling

Q_DECLARE_METATYPE(crawling::LaserCorrectionSettings)
Q_DECLARE_METATYPE(crawling::LaserCorrectionStatus)
