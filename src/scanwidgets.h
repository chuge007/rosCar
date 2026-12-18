#pragma once

#include "packetdecoder.h"
#include "scanpalette.h"
#include <QColor>
#include <QElapsedTimer>
#include <QImage>
#include <QHash>
#include <QPixmap>
#include <QPoint>
#include <QPointF>
#include <QRect>
#include <QWidget>
#include <memory>

class QMouseEvent;
class QWheelEvent;
class QDataStream;
class QShowEvent;
class QHideEvent;
class CScanRenderer;
class CScanRenderState;

class AScanWidget : public QWidget
{
    Q_OBJECT
public:
    explicit AScanWidget(QWidget *parent = nullptr);
    void setWaveform(const QVector<qint16> &samples, double scale, double rangeStart, double rangeEnd);
    void setGates(const QVector<QVector<double>> &gates);
    void setBipolar(bool bipolar);
    void setActiveGate(int gateIndex);
    void beginGatePlacement(int gateIndex);
    void beginSurfaceWindowPlacement();
    void cancelPlacement();
    void setSurfaceTracking(bool enabled, double windowStart, double windowEnd,
                            double thresholdPercent, bool holdMissing,
                            const QVector<bool> &trackedGates);
    void setReviewCursor(double range, bool visible);
    void setDepthCursor(double depth, bool visible);
    bool hasWaveform() const { return m_samples.size() >= 2; }
    QPair<double, double> displayDepthRange() const { return {m_rangeStart, m_rangeEnd}; }
    quint64 paintCount() const { return m_paintCount; }

signals:
    void gateSelected(int gateIndex);
    void gateRangeEdited(int gateIndex, double start, double end);
    void gateThresholdEdited(int gateIndex, double thresholdPercent);
    void surfaceWindowEdited(double start, double end);
    void surfaceTrackingUpdated(bool valid, double reference, double current);
    void interactionHint(const QString &text);
    void depthHovered(double depth, bool visible);

protected:
    void paintEvent(QPaintEvent *) override;
    void mousePressEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void leaveEvent(QEvent *event) override;

private:
    enum class PlacementMode { None, Gate, SurfaceWindow };
    enum class DragPart { None, GateStart, GateEnd, GateThreshold, GateBody };

    double positionToRange(qreal x) const;
    qreal rangeToPosition(double value) const;
    double positionToThreshold(qreal y) const;
    qreal thresholdToPosition(double threshold) const;
    QVector<double> displayedGate(int index) const;
    void updateSurfaceTracking();
    void updateHoverCursor(const QPointF &position);

    QVector<qint16> m_samples;
    QVector<QVector<double>> m_gates;
    double m_scale = 4096.0;
    double m_rangeStart = 0.0;
    double m_rangeEnd = 50.0;
    bool m_bipolar = false;
    QPixmap m_staticBackground;
    QRect m_waveformDirtyRect;
    quint64 m_paintCount = 0;
    int m_activeGate = -1;
    PlacementMode m_placementMode = PlacementMode::None;
    int m_placementGate = -1;
    bool m_placementHasStart = false;
    double m_placementStart = 0.0;
    QPointF m_mousePosition;
    DragPart m_dragPart = DragPart::None;
    int m_dragGate = -1;
    double m_dragAnchorRange = 0.0;
    double m_dragStart = 0.0;
    double m_dragEnd = 0.0;
    bool m_surfaceEnabled = false;
    double m_surfaceWindowStart = 0.0;
    double m_surfaceWindowEnd = 0.0;
    double m_surfaceThreshold = 20.0;
    bool m_surfaceHoldMissing = true;
    QVector<bool> m_surfaceTrackedGates;
    bool m_surfaceReferenceValid = false;
    bool m_surfaceCurrentValid = false;
    bool m_surfaceLastValid = false;
    double m_surfaceReference = 0.0;
    double m_surfaceCurrent = 0.0;
    double m_surfaceLast = 0.0;
    double m_reviewCursor = 0.0;
    bool m_reviewCursorVisible = false;
    double m_depthCursor = 0.0;
    bool m_depthCursorVisible = false;
};

class EScanWidget : public QWidget
{
    Q_OBJECT
public:
    enum PaletteMode {
        HeatPalette = 0,
        GrayscalePalette = 1,
        RfPalette = 2,
        CustomPalette = 3,
        TofdPalette = 4
    };

    explicit EScanWidget(QWidget *parent = nullptr);
    void setFrame(const DecodedFrame &frame, double scale);
    void setImagingGate(bool enabled, double start, double end,
                        double rangeStart, double rangeEnd);
    void setPaletteMode(int mode);
    void setPaletteSettings(int mode, double lowerPercent,
                            double upperPercent, double gamma);
    void setCustomPalette(const QColor &startColor, const QColor &endColor);
    void setThresholdColorSettings(int mode,
                                   const QVector<ScanPalette::ThresholdColorBand> &bands,
                                   int valueMode = ScanPalette::PercentageThresholdValues);
    int colorRuleMode() const;
    QVector<ScanPalette::ThresholdColorBand> thresholdColorBands() const;
    int thresholdValueMode() const;
    static QVector<ScanPalette::ThresholdColorBand> defaultThresholdColorBands();
    void setDepthCursor(double depth, bool visible);
    bool hasImage() const { return !m_image.isNull() && m_gateEnabled; }
    QPair<double, double> displayDepthRange() const { return {m_gateStart, m_gateEnd}; }
    QRectF imageTargetRect() const;

signals:
    void depthHovered(double depth, bool visible);

protected:
    void paintEvent(QPaintEvent *) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void leaveEvent(QEvent *event) override;

private:
    void rebuildColorTable();
    QColor thresholdBandColor(double value) const;

    QImage m_image;
    bool m_gateEnabled = true;
    double m_gateStart = 0.0;
    double m_gateEnd = 50.0;
    double m_rangeStart = 0.0;
    double m_rangeEnd = 50.0;
    int m_paletteMode = GrayscalePalette;
    double m_displayLower = 0.0;
    double m_displayUpper = 1.0;
    double m_displayGamma = 1.0;
    QColor m_customPaletteStart = QColor(0, 8, 70);
    QColor m_customPaletteEnd = QColor(255, 255, 255);
    int m_colorRuleMode = ScanPalette::ContinuousColorRule;
    QVector<ScanPalette::ThresholdColorBand> m_thresholdBands;
    int m_thresholdValueMode = ScanPalette::PercentageThresholdValues;
    double m_depthCursor = 0.0;
    bool m_depthCursorVisible = false;
};

class BScanWidget : public QWidget
{
    Q_OBJECT
public:
    enum ViewMode { AmplitudeView = 0, ProfileView = 1 };
    enum PaletteMode {
        HeatPalette = 0,
        GrayscalePalette = 1,
        RfPalette = 2,
        CustomPalette = 3,
        TofdPalette = 4
    };
    enum ScaleMode { FixedFullScale = 0, DynamicScale = 1 };

    explicit BScanWidget(QWidget *parent = nullptr);
    void appendFrame(const DecodedFrame &frame, double scale, int sourceBeam = 0);
    void appendFrameAtColumn(const DecodedFrame &frame, double scale, int column,
                             int sourceBeam = 0);
    bool appendFrameAtColumnDeferred(const DecodedFrame &frame, double scale,
                                     int column, int sourceBeam = 0);
    void appendFrames(const QVector<DecodedFrame> &frames, double scale,
                      int sourceBeam = 0);
    void beginBatchUpdate();
    void endBatchUpdate();
    void setEncoderPrecision(int countsPerColumn);
    void setMmPerCount(double mmPerCount);
    void setRange(double rangeStart, double rangeEnd);
    void setImagingGate(bool enabled, double start, double end,
                        double thresholdPercent = 0.0);
    void setSurfaceTracking(bool enabled, double windowStart, double windowEnd,
                            double thresholdPercent, bool holdMissing,
                            bool alignSelectedGate);
    void setViewMode(int mode);
    void setPaletteMode(int mode);
    void setCustomPalette(const QColor &startColor, const QColor &endColor);
    void setScaleMode(int mode);
    void setFixedScaleMaximum(double percent);
    void setDisplayLevels(double lowerPercent, double upperPercent, double gamma);
    void setDisplayReject(double percent);
    void setInterpolateMissing(bool enabled);
    void setThresholdColorSettings(int mode,
                                   const QVector<ScanPalette::ThresholdColorBand> &bands,
                                   int valueMode = ScanPalette::PercentageThresholdValues);
    int colorRuleMode() const;
    QVector<ScanPalette::ThresholdColorBand> thresholdColorBands() const;
    int thresholdValueMode() const;
    static QVector<ScanPalette::ThresholdColorBand> defaultThresholdColorBands();
    void setDepthCursor(double depth, bool visible);
    void showEncoderCell(int encoderCellA);
    void resetView();
    void clear();
    void saveTo(QDataStream &out) const;
    bool loadFrom(QDataStream &in, quint32 sessionVersion, bool validateOnly = false);
    bool hasImage() const { return !m_image.isNull() && m_usedColumns > 0 && m_gateEnabled; }
    QPair<double, double> displayDepthRange() const { return {m_gateStart, m_gateEnd}; }
    QRect imageTargetRect() const;

signals:
    void columnClicked(int column, double depth);
    void depthHovered(double depth, bool visible);

protected:
    void showEvent(QShowEvent *) override;
    void paintEvent(QPaintEvent *) override;
    void mousePressEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void leaveEvent(QEvent *event) override;
    void wheelEvent(QWheelEvent *event) override;

private:
    struct ColumnData {
        QVector<qint16> samples;
        double scale = 1.0;
        double surface = 0.0;
        int score = 0;
        bool valid = false;
        bool interpolated = false;
        bool surfaceValid = false;
    };

    void initializeImage(int sampleCount);
    bool appendFrameInternal(const DecodedFrame &frame, double scale,
                             int sourceBeam);
    bool appendFrameAtColumnInternal(const DecodedFrame &frame, double scale,
                                     int column, int sourceBeam);
    bool ensureImageWidth(int requiredColumn);
    ColumnData makeColumn(const QVector<qint16> &samples, double scale) const;
    void updateSurface(ColumnData &column);
    void interpolateGap(int previousColumn, int nextColumn,
                        const ColumnData &previous, const ColumnData &next);
    void rebuildImage();
    void rebuildColumn(int column);
    void rebuildColorTable();
    QColor thresholdBandColor(double value) const;
    double normalizedMagnitude(const ColumnData &column, int row) const;
    int sourceRowForDisplay(const ColumnData &column, int displayRow) const;
    int profileRow(const ColumnData &column, double *amplitude = nullptr) const;
    bool loadSignedColumns(QDataStream &in, bool validateOnly);
    QRect visibleSourceRect() const;

    QImage m_image;
    QVector<ColumnData> m_columns;
    int m_encoderPrecision = 10;
    double m_mmPerCount = 0.0;
    int m_direction = 0;
    int m_lastColumn = -1;
    int m_usedColumns = 0;
    qint64 m_originEncoder = 0;
    qint64 m_currentEncoder = 0;
    bool m_hasOrigin = false;
    double m_rangeStart = 0.0;
    double m_rangeEnd = 50.0;
    bool m_gateEnabled = true;
    double m_gateStart = 0.0;
    double m_gateEnd = 50.0;
    double m_gateThreshold = 0.0;
    bool m_surfaceEnabled = false;
    bool m_surfaceAlignGate = false;
    bool m_surfaceHoldMissing = true;
    double m_surfaceWindowStart = 0.0;
    double m_surfaceWindowEnd = 0.0;
    double m_surfaceThreshold = 20.0;
    double m_surfaceReference = 0.0;
    double m_surfaceLast = 0.0;
    bool m_surfaceReferenceValid = false;
    bool m_surfaceLastValid = false;
    int m_viewMode = AmplitudeView;
    int m_paletteMode = GrayscalePalette;
    int m_scaleMode = DynamicScale;
    double m_fixedScaleMaximum = 1.0;
    QColor m_customPaletteStart = QColor(0, 8, 70);
    QColor m_customPaletteEnd = QColor(255, 255, 255);
    double m_displayLower = 0.0;
    double m_displayUpper = 1.0;
    double m_displayGamma = 1.0;
    double m_displayReject = 0.0;
    double m_dynamicMaximum = 1.0;
    bool m_interpolateMissing = false;
    int m_colorRuleMode = ScanPalette::ContinuousColorRule;
    QVector<ScanPalette::ThresholdColorBand> m_thresholdBands;
    int m_thresholdValueMode = ScanPalette::PercentageThresholdValues;
    int m_acquiredColumns = 0;
    int m_interpolatedColumns = 0;
    int m_gapColumns = 0;
    int m_largestGap = 0;
    double m_zoom = 1.0;
    int m_viewLeft = 0;
    bool m_followLatest = true;
    int m_focusColumn = -1;
    QPointF m_mousePosition;
    bool m_hovering = false;
    double m_depthCursor = 0.0;
    bool m_depthCursorVisible = false;
    int m_batchUpdateDepth = 0;
    bool m_fullImageRebuildPending = false;
};

class CScanWidget : public QWidget
{
    Q_OBJECT
public:
    explicit CScanWidget(QWidget *parent = nullptr);
    ~CScanWidget() override;

    void appendFrame(const DecodedFrame &frame, double scale, int sourceBeam = 0);
    bool appendFrameDeferred(const DecodedFrame &frame, double scale,
                             int sourceBeam, int gateMask);
    void appendFrames(const QVector<DecodedFrame> &frames, double scale,
                      int sourceBeam = 0);
    void setCompactOverview(bool compact);
    void setEncoderPrecision(int countsPerCellA, int countsPerCellB);
    void setMmPerCount(double mmPerCountA, double mmPerCountB);
    void setImagingGate(int gateIndex, bool enabled, double thresholdPercent);
    int imagingGate() const { return m_imagingGate; }
    void clear();
    void saveTo(QDataStream &out) const;
    bool loadFrom(QDataStream &in, bool dualAxisCalibration = false);

signals:
    void cellClicked(int x, int y);

protected:
    void paintEvent(QPaintEvent *) override;
    void showEvent(QShowEvent *event) override;
    void hideEvent(QHideEvent *event) override;
    void mousePressEvent(QMouseEvent *event) override;

private:
    bool appendFrameInternal(const DecodedFrame &frame, double scale,
                             int sourceBeam, int gateMask);
    void scheduleRenderFlush();
    void flushRenderUpdates();
    void acceptRenderedImages(quint64 requestId, const QImage &image, int gate,
                              qint64 renderUs, int fullBuilds);

    friend class CScanRenderer;

    QVector<QHash<QPoint, quint32>> m_gateCells = QVector<QHash<QPoint, quint32>>(4);
    int m_imagingGate = 0;
    bool m_imagingGateEnabled = true;
    double m_imagingGateThreshold = 0.0;
    double m_amplitudeScale = 4096.0;
    int m_encoderPrecisionA = 10;
    int m_encoderPrecisionB = 10;
    double m_mmPerCountA = 0.0;
    double m_mmPerCountB = 0.0;
    bool m_compactOverview = false;
    qint64 m_originEncoderA = 0;
    qint64 m_originEncoderB = 0;
    qint64 m_currentEncoderA = 0;
    qint64 m_currentEncoderB = 0;
    bool m_hasOrigin = false;
    int m_minX = 0;
    int m_maxX = 0;
    int m_minY = 0;
    int m_maxY = 0;
    QImage m_raster;
    std::unique_ptr<CScanRenderState> m_renderState;
    quint64 m_appendCount = 0;
    quint64 m_paintCount = 0;
    quint64 m_rasterBuildCount = 0;
    qsizetype m_visibleCellCount = 0;
    qint64 m_lastRasterPaintUs = 0;
    qint64 m_lastRasterBuildUs = 0;
    QElapsedTimer m_rasterTelemetryClock;
};
