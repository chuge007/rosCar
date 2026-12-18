#include "scanwidgets.h"

#include <QPainter>
#include <QPainterPath>
#include <QMouseEvent>
#include <QShowEvent>
#include <QWheelEvent>
#include <QDataStream>
#include <QtEndian>
#include <QDebug>
#include <QPointer>
#include <QSet>
#include <QThread>
#include <QTimer>
#include <QtMath>
#include <algorithm>
#include <array>
#include <cstring>
#include <limits>
#include <utility>

namespace {
// C 扫热力图：0 幅值为深蓝（该格有数据但无回波），高幅值为亮红。
QColor amplitudeColor(double normalized)
{
    normalized = qBound(0.0, normalized, 1.0);
    const double hue = (1.0 - normalized) * 0.66;
    return QColor::fromHsvF(float(hue), 0.96f,
                            float(0.72 + normalized * 0.28));
}

// Full C-scan rebuilds can touch hundreds of thousands of cells. Convert the
// HSV ramp once at process start instead of constructing a QColor per cell.
const std::array<QRgb, 256> &amplitudeColorTable()
{
    static const std::array<QRgb, 256> table = [] {
        std::array<QRgb, 256> colors{};
        for (int i = 0; i < int(colors.size()); ++i) {
            const QColor color = amplitudeColor(i / 255.0);
            colors[i] = qRgb(color.red(), color.green(), color.blue());
        }
        return colors;
    }();
    return table;
}

// 与 PCIE Qt 示例调色盘一致的默认热力渐变。
QColor waveColor(double normalized)
{
    const double n = qBound(0.0, normalized, 1.0);
    if (n < 0.22) {
        const double t = n / 0.22;
        return QColor(0, qRound(8 + t * 67), qRound(70 + t * 185));
    }
    if (n < 0.45) {
        const double t = (n - 0.22) / 0.23;
        return QColor(0, qRound(75 + t * 180), 255);
    }
    if (n < 0.68) {
        const double t = (n - 0.45) / 0.23;
        return QColor(qRound(t * 255), 255, qRound(255 - t * 220));
    }
    if (n < 0.86) {
        const double t = (n - 0.68) / 0.18;
        return QColor(255, qRound(255 - t * 210), 0);
    }
    const double t = (n - 0.86) / 0.14;
    return QColor(qRound(255 - t * 105), qRound(45 - t * 40), 0);
}

// TOFD 灰阶：零信号=浅灰背景，负幅值→黑，正幅值→白。
QRgb tofdGray(int index)
{
    const double signedValue = (double(index) - 127.5) / 127.5;
    constexpr double zeroGray = 200.0;
    const double gray = signedValue < 0.0
        ? zeroGray * (1.0 + signedValue)
        : zeroGray + (255.0 - zeroGray) * signedValue;
    const int g = qBound(0, qRound(gray), 255);
    return QColor(g, g, g).rgb();
}

QRectF depthPlotRect(const QWidget *w, qreal leftMargin, qreal rightMargin)
{
    constexpr qreal topMargin = 8.0;
    constexpr qreal bottomMargin = 32.0;
    return QRectF(leftMargin, topMargin,
                  qMax<qreal>(1.0, w->width() - leftMargin - rightMargin),
                  qMax<qreal>(1.0, w->height() - topMargin - bottomMargin));
}

QRectF plotRect(const QWidget *w)
{
    // A 扫把唯一一套深度尺放在右侧，作为 A 扫与 E/B 扫之间的共用标尺。
    return depthPlotRect(w, 16.0, 70.0);
}

QVector<ScanPalette::ThresholdColorBand> scanDefaultThresholdBands()
{
    return {
        {0.00, 0.20, QColor(0, 18, 110)},
        {0.20, 0.40, QColor(0, 150, 255)},
        {0.40, 0.60, QColor(45, 210, 120)},
        {0.60, 0.80, QColor(255, 220, 30)},
        {0.80, 1.00, QColor(230, 45, 35)}
    };
}

QVector<ScanPalette::ThresholdColorBand> sanitizeThresholdBands(
    int valueMode, const QVector<ScanPalette::ThresholdColorBand> &bands)
{
    QVector<ScanPalette::ThresholdColorBand> normalizedBands;
    normalizedBands.reserve(bands.size());
    for (ScanPalette::ThresholdColorBand band : bands) {
        if (valueMode == ScanPalette::PercentageThresholdValues) {
            band.lower = qBound(0.0, band.lower, 1.0);
            band.upper = qBound(0.0, band.upper, 1.0);
        } else {
            band.lower = qMax(0.0, band.lower);
            band.upper = qMax(0.0, band.upper);
        }
        if (band.upper < band.lower)
            qSwap(band.lower, band.upper);
        if (band.upper - band.lower < 0.000001 || !band.color.isValid())
            continue;
        normalizedBands.append(band);
    }
    std::sort(normalizedBands.begin(), normalizedBands.end(),
              [](const ScanPalette::ThresholdColorBand &l,
                 const ScanPalette::ThresholdColorBand &r) {
        if (!qFuzzyCompare(l.lower + 1.0, r.lower + 1.0))
            return l.lower < r.lower;
        return l.upper < r.upper;
    });
    return normalizedBands.isEmpty() ? scanDefaultThresholdBands()
                                     : normalizedBands;
}

QColor thresholdBandColorFor(const QVector<ScanPalette::ThresholdColorBand> &bands,
                             double value)
{
    if (bands.isEmpty())
        return Qt::black;
    for (int index = 0; index < bands.size(); ++index) {
        const ScanPalette::ThresholdColorBand &band = bands.at(index);
        const bool lastBand = index == bands.size() - 1;
        if (value >= band.lower && (value < band.upper || (lastBand && value <= band.upper)))
            return band.color;
    }
    const ScanPalette::ThresholdColorBand &first = bands.first();
    const ScanPalette::ThresholdColorBand &last = bands.last();
    if (value < first.lower)
        return first.color;
    if (value > last.upper)
        return last.color;
    QColor nearestColor = Qt::black;
    double nearestDistance = std::numeric_limits<double>::max();
    for (const ScanPalette::ThresholdColorBand &band : bands) {
        const double distance = value < band.lower ? band.lower - value : value - band.upper;
        if (distance < nearestDistance) {
            nearestDistance = distance;
            nearestColor = band.color;
        }
    }
    return nearestColor;
}

constexpr int kCScanViewQuantum = 32;
constexpr int kCScanViewPadding = 4;

int alignCellDown(qint64 value, int quantum)
{
    const qint64 q = quantum;
    const qint64 aligned = value >= 0
                               ? (value / q) * q
                               : -((-value + q - 1) / q) * q;
    return int(qBound(qint64(std::numeric_limits<int>::min()),
                              qint64(aligned), qint64(std::numeric_limits<int>::max())));
}

int alignCellUp(qint64 value, int quantum)
{
    const qint64 q = quantum;
    const qint64 aligned = value >= 0
                               ? ((value + q - 1) / q) * q
                               : -((-value) / q) * q;
    return int(qBound(qint64(std::numeric_limits<int>::min()),
                              qint64(aligned), qint64(std::numeric_limits<int>::max())));
}

struct CScanViewGeometry
{
    int dataMinX = 0;
    int dataMaxX = 0;
    int dataMinY = 0;
    int dataMaxY = 0;
    int viewMinX = 0;
    int viewMaxX = 1;
    int viewMinY = 0;
    int viewMaxY = 1;
    bool flatX = true;
    bool flatY = true;
    QRectF target;
};

CScanViewGeometry cScanViewGeometry(const QRect &widgetRect, int minX, int maxX,
                                    int minY, int maxY, bool compactOverview = false)
{
    CScanViewGeometry geometry;
    geometry.dataMinX = minX;
    geometry.dataMaxX = maxX;
    geometry.dataMinY = minY;
    geometry.dataMaxY = maxY;
    geometry.flatX = minX == maxX;
    geometry.flatY = minY == maxY;

    // Quantized display bounds keep the mapping stable while the scan grows.
    // The data bounds remain encoder-exact; only presentation is padded.
    geometry.viewMinX = alignCellDown(qint64(minX) - kCScanViewPadding,
                                      kCScanViewQuantum);
    geometry.viewMaxX = alignCellUp(qint64(maxX) + kCScanViewPadding + 1,
                                    kCScanViewQuantum);
    geometry.viewMinY = alignCellDown(qint64(minY) - kCScanViewPadding,
                                      kCScanViewQuantum);
    geometry.viewMaxY = alignCellUp(qint64(maxY) + kCScanViewPadding + 1,
                                    kCScanViewQuantum);
    if (geometry.viewMaxX <= geometry.viewMinX)
        geometry.viewMaxX = geometry.viewMinX + kCScanViewQuantum;
    if (geometry.viewMaxY <= geometry.viewMinY)
        geometry.viewMaxY = geometry.viewMinY + kCScanViewQuantum;

    const QRect available = compactOverview
        ? widgetRect.adjusted(10, 26, -10, -8)
        : widgetRect.adjusted(82, 38, -32, -62);
    const double spanX = qMax(1, geometry.viewMaxX - geometry.viewMinX);
    const double spanY = qMax(1, geometry.viewMaxY - geometry.viewMinY);
    geometry.target = available;
    if (!geometry.flatX && !geometry.flatY) {
        const qreal pixelsPerCell = qMin(available.width() / spanX,
                                         available.height() / spanY);
        const QSizeF fitted(qMax<qreal>(1.0, spanX * pixelsPerCell),
                            qMax<qreal>(1.0, spanY * pixelsPerCell));
        geometry.target = QRectF(
            QPointF(available.center().x() - fitted.width() / 2.0,
                    available.center().y() - fitted.height() / 2.0),
            fitted);
    }
    return geometry;
}
}

struct CScanRenderConfig
{
    bool valid = false;
    QSize imageSize;
    int viewMinX = 0;
    int viewMaxX = 1;
    int viewMinY = 0;
    int viewMaxY = 1;
    bool flatY = false;
    int activeGate = 0;
    double amplitudeScale = 4096.0;
    double thresholdPercent = 0.0;
};

struct CScanRenderUpdate
{
    int gate = 0;
    QPoint cell;
    quint32 amplitude = 0;
};

bool sameCScanRenderLayout(const CScanRenderConfig &left,
                           const CScanRenderConfig &right)
{
    return left.valid == right.valid
           && left.imageSize == right.imageSize
           && left.viewMinX == right.viewMinX
           && left.viewMaxX == right.viewMaxX
           && left.viewMinY == right.viewMinY
           && left.viewMaxY == right.viewMaxY
           && left.flatY == right.flatY
           && qFuzzyCompare(left.amplitudeScale + 1.0,
                            right.amplitudeScale + 1.0)
           && qFuzzyCompare(left.thresholdPercent + 1.0,
                            right.thresholdPercent + 1.0);
}

bool sameCScanRenderConfig(const CScanRenderConfig &left,
                           const CScanRenderConfig &right)
{
    return sameCScanRenderLayout(left, right)
           && left.activeGate == right.activeGate;
}

class CScanRenderer final : public QObject
{
public:
    explicit CScanRenderer(CScanWidget *owner)
        : m_owner(owner)
    {
        m_gateCells = QVector<QHash<QPoint, quint32>>(4);
    }

    void submit(const CScanRenderConfig &config,
                const QVector<CScanRenderUpdate> &updates,
                bool reset, bool allowOverflow, quint64 requestId)
    {
        QElapsedTimer renderClock;
        renderClock.start();
        if (reset) {
            for (auto &cells : m_gateCells)
                cells.clear();
            m_image = QImage();
            m_renderedGate = -1;
            m_cacheValid = false;
        }

        QSet<int> changedGates;
        for (const CScanRenderUpdate &update : updates) {
            if (update.gate < 0 || update.gate >= m_gateCells.size())
                continue;
            auto &cells = m_gateCells[update.gate];
            auto existing = cells.find(update.cell);
            if (existing != cells.constEnd()) {
                if (*existing >= update.amplitude)
                    continue;
                *existing = update.amplitude;
            } else {
                if (!allowOverflow && cells.size() >= 262144)
                    continue;
                cells.insert(update.cell, update.amplitude);
            }
            changedGates.insert(update.gate);
        }

        const bool layoutChanged = !sameCScanRenderLayout(m_config, config);
        const bool activeGateChanged = m_config.activeGate != config.activeGate;
        m_config = config;
        if (!config.valid) {
            // Hidden pages still feed cells into this worker. Suppress raster
            // construction and result posting until the page is shown.
            m_cacheValid = false;
            return;
        }

        const bool needsRebuild =
            reset || layoutChanged || activeGateChanged || !m_cacheValid
            || m_renderedGate != config.activeGate || m_image.isNull()
            || m_image.size() != config.imageSize;
        if (needsRebuild) {
            rebuildActiveCache();
        } else if (changedGates.contains(config.activeGate)) {
            applyActiveUpdates(updates);
        } else {
            return;
        }
        postResult(requestId, renderClock.nsecsElapsed() / 1000,
                   needsRebuild ? 1 : 0);
    }

private:
    void paintCell(QImage &image, const QPoint &cell, quint32 amplitude) const
    {
        if (image.isNull() || image.format() != QImage::Format_RGB32)
            return;
        const double spanX = qMax(1, m_config.viewMaxX - m_config.viewMinX);
        const double spanY = qMax(1, m_config.viewMaxY - m_config.viewMinY);
        const qreal px = (cell.x() - m_config.viewMinX)
                         * (image.width() - 1) / spanX;
        const qreal py = m_config.flatY
                             ? (image.height() - 1) / 2.0
                             : (m_config.viewMaxY - cell.y())
                                   * (image.height() - 1) / spanY;
        const double thresholdAmplitude = m_config.amplitudeScale
                                          * m_config.thresholdPercent / 100.0;
        const double normalized = double(amplitude) >= thresholdAmplitude
            ? qBound(0.0, double(amplitude) / qMax(1.0, m_config.amplitudeScale),
                     1.0)
            : 0.0;
        const int colorIndex = qBound(0, qRound(normalized * 255.0), 255);
        const QRgb rgb = amplitudeColorTable()[colorIndex];
        const int centerX = qRound(px);
        const int centerY = qRound(py);
        const int left = qBound(0, centerX - 2, image.width() - 1);
        const int right = qBound(0, centerX + 2, image.width() - 1);
        const int top = qBound(0, centerY - 2, image.height() - 1);
        const int bottom = qBound(0, centerY + 2, image.height() - 1);
        for (int y = top; y <= bottom; ++y) {
            auto *line = reinterpret_cast<QRgb *>(image.scanLine(y));
            for (int x = left; x <= right; ++x)
                line[x] = rgb;
        }
    }

    void rebuildActiveCache()
    {
        m_image = QImage();
        m_renderedGate = -1;
        m_cacheValid = false;
        if (!m_config.valid || m_config.imageSize.isEmpty()
            || m_config.activeGate < 0
            || m_config.activeGate >= m_gateCells.size()) {
            return;
        }
        // Only the selected gate needs a raster. Other gate cells remain in
        // m_gateCells and are rasterized on demand when the operator switches.
        QImage image(m_config.imageSize, QImage::Format_RGB32);
        if (image.isNull())
            return;
        image.fill(Qt::white);
        const auto &cells = m_gateCells[m_config.activeGate];
        for (auto it = cells.constBegin(); it != cells.constEnd(); ++it)
            paintCell(image, it.key(), it.value());
        m_image = std::move(image);
        m_renderedGate = m_config.activeGate;
        m_cacheValid = true;
    }

    void applyActiveUpdates(const QVector<CScanRenderUpdate> &updates)
    {
        if (!m_cacheValid || m_image.isNull())
            return;
        const auto &cells = m_gateCells[m_config.activeGate];
        for (const CScanRenderUpdate &update : updates) {
            if (update.gate != m_config.activeGate)
                continue;
            const auto it = cells.constFind(update.cell);
            if (it != cells.constEnd())
                paintCell(m_image, update.cell, it.value());
        }
    }

    void postResult(quint64 requestId, qint64 renderUs, int fullBuilds)
    {
        if (!m_owner || m_config.activeGate < 0
            || m_config.activeGate >= m_gateCells.size() || m_image.isNull()) {
            return;
        }
        const int gate = m_config.activeGate;
        const QImage image = m_image;
        CScanWidget *owner = m_owner.data();
        QMetaObject::invokeMethod(
            owner,
            [owner, requestId, image, gate, renderUs, fullBuilds] {
                owner->acceptRenderedImages(requestId, image, gate, renderUs,
                                            fullBuilds);
            },
            Qt::QueuedConnection);
    }

    QPointer<CScanWidget> m_owner;
    QVector<QHash<QPoint, quint32>> m_gateCells;
    QImage m_image;
    int m_renderedGate = -1;
    CScanRenderConfig m_config;
    bool m_cacheValid = false;
};

struct CScanRenderState
{
    QThread *renderThread = nullptr;
    CScanRenderer *renderer = nullptr;
    QTimer *flushTimer = nullptr;
    QVector<QSet<QPoint>> dirtyCells = QVector<QSet<QPoint>>(4);
    QImage image;
    int renderedGate = -1;
    CScanRenderConfig lastConfig;
    CScanRenderConfig sentConfig;
    bool hasLastConfig = false;
    bool hasSentConfig = false;
    bool pendingFullCellSync = false;
    quint64 nextRequestId = 0;
    quint64 acceptedRequestId = 0;
};

namespace {
CScanRenderConfig makeCScanRenderConfig(const QRect &widgetRect, int minX,
                                        int maxX, int minY, int maxY,
                                        int activeGate, bool enabled,
                                        bool hasCells, double amplitudeScale,
                                        double thresholdPercent,
                                        bool compactOverview = false)
{
    CScanRenderConfig config;
    config.valid = enabled && hasCells;
    config.activeGate = activeGate;
    config.amplitudeScale = qMax(1.0, amplitudeScale);
    config.thresholdPercent = thresholdPercent;
    if (!config.valid)
        return config;
    const CScanViewGeometry geometry = cScanViewGeometry(widgetRect, minX, maxX,
                                                          minY, maxY,
                                                          compactOverview);
    config.imageSize = QSize(qMax(1, qRound(geometry.target.width())),
                             qMax(1, qRound(geometry.target.height())));
    config.viewMinX = geometry.viewMinX;
    config.viewMaxX = geometry.viewMaxX;
    config.viewMinY = geometry.viewMinY;
    config.viewMaxY = geometry.viewMaxY;
    config.flatY = geometry.flatY;
    return config;
}
}

AScanWidget::AScanWidget(QWidget *parent) : QWidget(parent)
{
    setMinimumSize(480, 300);
    // paintEvent covers the full widget; suppress Qt's separate background
    // erase to avoid a second full-surface paint and visible flicker.
    setAttribute(Qt::WA_OpaquePaintEvent);
    setMouseTracking(true);
}

void AScanWidget::setWaveform(const QVector<qint16> &samples, double scale,
                              double rangeStart, double rangeEnd)
{
    const bool axisChanged = !qFuzzyCompare(m_rangeStart + 1.0, rangeStart + 1.0)
                             || !qFuzzyCompare(m_rangeEnd + 1.0, rangeEnd + 1.0);
    m_samples = samples;
    m_scale = qMax(1.0, scale);
    m_rangeStart = rangeStart;
    m_rangeEnd = rangeEnd;
    updateSurfaceTracking();

    const QRectF pr = plotRect(this);
    const qreal baseX = m_bipolar ? pr.center().x() : pr.left();
    qreal minX = baseX;
    qreal maxX = baseX;
    for (qint16 sample : m_samples) {
        const double percent = qBound(-1.0, double(sample) / m_scale, 1.0);
        const qreal x = m_bipolar ? pr.center().x() + percent * pr.width() / 2.0
                                  : pr.left() + qMax(0.0, percent) * pr.width();
        minX = qMin(minX, x);
        maxX = qMax(maxX, x);
    }
    const QRect nextWaveformRect = QRectF(minX - 3.0, pr.top() - 3.0,
                                          qMax<qreal>(6.0, maxX - minX + 6.0),
                                          pr.height() + 6.0)
                                         .toAlignedRect().intersected(rect());
    if (axisChanged) {
        m_staticBackground = {};
        m_waveformDirtyRect = nextWaveformRect;
        update();
    } else if (m_surfaceEnabled) {
        // 表面点和跟踪闸门可能每帧纵向移动，需要刷新整个绘图区；静态网格仍复用缓存。
        m_waveformDirtyRect = nextWaveformRect;
        update();
    } else {
        const QRect dirty = m_waveformDirtyRect.isNull()
                                ? nextWaveformRect
                                : m_waveformDirtyRect.united(nextWaveformRect);
        m_waveformDirtyRect = nextWaveformRect;
        update(dirty);
    }
}

void AScanWidget::setGates(const QVector<QVector<double>> &gates)
{
    m_gates = gates;
    update();
}

void AScanWidget::setActiveGate(int gateIndex)
{
    m_activeGate = gateIndex;
    update();
}

void AScanWidget::beginGatePlacement(int gateIndex)
{
    if (gateIndex < 0 || gateIndex >= m_gates.size())
        return;
    m_activeGate = gateIndex;
    m_placementGate = gateIndex;
    m_placementMode = PlacementMode::Gate;
    m_placementHasStart = false;
    setCursor(Qt::CrossCursor);
    emit interactionHint(QStringLiteral("请在 A 扫图上依次点击闸门深度起点、终点；右键可取消"));
    update();
}

void AScanWidget::beginSurfaceWindowPlacement()
{
    m_placementMode = PlacementMode::SurfaceWindow;
    m_placementGate = -1;
    m_placementHasStart = false;
    setCursor(Qt::CrossCursor);
    emit interactionHint(QStringLiteral("请在 A 扫图上依次点击表面搜索区域的起点、终点；右键可取消"));
    update();
}

void AScanWidget::cancelPlacement()
{
    m_placementMode = PlacementMode::None;
    m_placementGate = -1;
    m_placementHasStart = false;
    unsetCursor();
    update();
}

void AScanWidget::setSurfaceTracking(bool enabled, double windowStart, double windowEnd,
                                     double thresholdPercent, bool holdMissing,
                                     const QVector<bool> &trackedGates)
{
    const bool windowChanged = !qFuzzyCompare(m_surfaceWindowStart + 1.0, windowStart + 1.0)
                               || !qFuzzyCompare(m_surfaceWindowEnd + 1.0, windowEnd + 1.0)
                               || !qFuzzyCompare(m_surfaceThreshold + 1.0, thresholdPercent + 1.0);
    m_surfaceEnabled = enabled;
    m_surfaceWindowStart = qMin(windowStart, windowEnd);
    m_surfaceWindowEnd = qMax(windowStart, windowEnd);
    m_surfaceThreshold = qBound(0.0, thresholdPercent, 100.0);
    m_surfaceHoldMissing = holdMissing;
    m_surfaceTrackedGates = trackedGates;
    if (!enabled || windowChanged) {
        m_surfaceReferenceValid = false;
        m_surfaceCurrentValid = false;
        m_surfaceLastValid = false;
    }
    updateSurfaceTracking();
    update();
}

void AScanWidget::setBipolar(bool bipolar)
{
    if (m_bipolar == bipolar)
        return;
    m_bipolar = bipolar;
    m_staticBackground = {};
    m_waveformDirtyRect = {};
    update();
}

void AScanWidget::setReviewCursor(double range, bool visible)
{
    m_reviewCursor = range;
    m_reviewCursorVisible = visible;
    update();
}

void AScanWidget::setDepthCursor(double depth, bool visible)
{
    const double bounded = qBound(qMin(m_rangeStart, m_rangeEnd), depth,
                                  qMax(m_rangeStart, m_rangeEnd));
    if (m_depthCursorVisible == visible
        && qFuzzyCompare(m_depthCursor + 1.0, bounded + 1.0))
        return;
    m_depthCursor = bounded;
    m_depthCursorVisible = visible;
    update();
}

double AScanWidget::positionToRange(qreal y) const
{
    const QRectF pr = plotRect(this);
    const double ratio = qBound(0.0, (y - pr.top()) / qMax<qreal>(1.0, pr.height()), 1.0);
    return m_rangeStart + ratio * (m_rangeEnd - m_rangeStart);
}

qreal AScanWidget::rangeToPosition(double value) const
{
    const QRectF pr = plotRect(this);
    const double span = qMax(0.001, m_rangeEnd - m_rangeStart);
    return pr.top() + (value - m_rangeStart) / span * pr.height();
}

double AScanWidget::positionToThreshold(qreal x) const
{
    const QRectF pr = plotRect(this);
    const qreal base = m_bipolar ? pr.center().x() : pr.left();
    const qreal width = m_bipolar ? pr.width() / 2.0 : pr.width();
    return qBound(0.0, (x - base) / qMax<qreal>(1.0, width) * 100.0, 100.0);
}

qreal AScanWidget::thresholdToPosition(double threshold) const
{
    const QRectF pr = plotRect(this);
    return m_bipolar ? pr.center().x() + threshold / 100.0 * pr.width() / 2.0
                     : pr.left() + threshold / 100.0 * pr.width();
}

QVector<double> AScanWidget::displayedGate(int index) const
{
    if (index < 0 || index >= m_gates.size())
        return {};
    QVector<double> gate = m_gates[index];
    if (gate.size() >= 4 && m_surfaceEnabled && m_surfaceCurrentValid
        && m_surfaceReferenceValid && index < m_surfaceTrackedGates.size()
        && m_surfaceTrackedGates[index]) {
        const double delta = m_surfaceCurrent - m_surfaceReference;
        gate[1] += delta;
        gate[2] += delta;
    }
    return gate;
}

void AScanWidget::updateSurfaceTracking()
{
    if (!m_surfaceEnabled || m_samples.isEmpty() || m_surfaceWindowEnd <= m_surfaceWindowStart) {
        m_surfaceCurrentValid = false;
        emit surfaceTrackingUpdated(false, m_surfaceReference, m_surfaceCurrent);
        return;
    }
    const double span = qMax(0.001, m_rangeEnd - m_rangeStart);
    const int count = m_samples.size();
    const double clippedStart = qMax(m_surfaceWindowStart, m_rangeStart);
    const double clippedEnd = qMin(m_surfaceWindowEnd, m_rangeEnd);
    const int first = clippedEnd >= clippedStart
        ? qBound(0, int((clippedStart - m_rangeStart) / span * (count - 1)), count - 1)
        : 1;
    const int last = clippedEnd >= clippedStart
        ? qBound(0, int(qCeil((clippedEnd - m_rangeStart) / span * (count - 1))), count - 1)
        : 0;
    const double trigger = m_scale * m_surfaceThreshold / 100.0;
    bool found = false;
    double current = 0.0;
    if (trigger > 0.0 && last >= first) {
        for (int i = first; i <= last; ++i) {
            if (qAbs(double(m_samples[i])) >= trigger) {
                current = m_rangeStart + span * i / qMax(1, count - 1);
                found = true;
                break;
            }
        }
    }
    if (found) {
        m_surfaceCurrent = current;
        m_surfaceCurrentValid = true;
        m_surfaceLast = current;
        m_surfaceLastValid = true;
        if (!m_surfaceReferenceValid) {
            m_surfaceReference = current;
            m_surfaceReferenceValid = true;
        }
    } else if (m_surfaceHoldMissing && m_surfaceLastValid) {
        m_surfaceCurrent = m_surfaceLast;
        m_surfaceCurrentValid = true;
    } else {
        m_surfaceCurrentValid = false;
    }
    emit surfaceTrackingUpdated(m_surfaceCurrentValid, m_surfaceReference, m_surfaceCurrent);
}

void AScanWidget::paintEvent(QPaintEvent *)
{
    ++m_paintCount;
    QPainter p(this);
    const QRectF pr = plotRect(this);

    if (m_staticBackground.isNull() || m_staticBackground.size() != size()) {
        m_staticBackground = QPixmap(size());
        m_staticBackground.fill(QColor("#ffffff"));
        QPainter background(&m_staticBackground);
        background.setPen(QColor("#d9e0e7"));
        for (int i = 0; i <= 4; ++i) {
            const qreal y = pr.top() + pr.height() * i / 4.0;
            background.drawLine(QPointF(pr.left(), y), QPointF(pr.right(), y));
            const double value = m_rangeStart
                                 + (m_rangeEnd - m_rangeStart) * i / 4.0;
            background.setPen(QColor("#52606d"));
            background.drawLine(QPointF(pr.right(), y),
                                QPointF(pr.right() + 8.0, y));
            const qreal labelY = qBound<qreal>(0.0, y - 10.0,
                                                qMax<qreal>(0.0, height() - 20.0));
            background.drawText(QRectF(pr.right() + 11.0, labelY, 57.0, 20.0),
                                Qt::AlignLeft | Qt::AlignVCenter,
                                QString::number(value, 'f', 1) + " mm");
            background.setPen(QColor("#d9e0e7"));
            if (i < 4) {
                background.setPen(QColor("#52606d"));
                for (int minor = 1; minor < 5; ++minor) {
                    const qreal minorY = y + pr.height() * minor / 20.0;
                    background.drawLine(QPointF(pr.right(), minorY),
                                        QPointF(pr.right() + 4.0, minorY));
                }
                background.setPen(QColor("#d9e0e7"));
            }
        }
        for (int i = 0; i <= 4; ++i) {
            const qreal x = pr.left() + pr.width() * i / 4.0;
            background.drawLine(QPointF(x, pr.top()), QPointF(x, pr.bottom()));
            const int amplitude = m_bipolar ? -100 + i * 50 : i * 25;
            background.setPen(QColor("#52606d"));
            background.drawLine(QPointF(x, pr.bottom()),
                                QPointF(x, pr.bottom() + 7.0));
            const qreal amplitudeLabelX = qBound<qreal>(0.0, x - 35.0,
                                                        qMax<qreal>(0.0, width() - 70.0));
            background.drawText(QRectF(amplitudeLabelX, pr.bottom() + 7, 70, 20),
                                Qt::AlignHCenter | Qt::AlignTop,
                                QString::number(amplitude) + "%");
            background.setPen(QColor("#d9e0e7"));
            if (i < 4) {
                background.setPen(QColor("#52606d"));
                for (int minor = 1; minor < 5; ++minor) {
                    const qreal minorX = x + pr.width() * minor / 20.0;
                    background.drawLine(QPointF(minorX, pr.bottom()),
                                        QPointF(minorX, pr.bottom() + 4.0));
                }
                background.setPen(QColor("#d9e0e7"));
            }
        }
        background.setPen(QPen(QColor("#22313f"), 1.2));
        background.drawRect(pr);
    }
    p.drawPixmap(0, 0, m_staticBackground);

    const QColor gateColors[] = { QColor("#e53935"), QColor("#fb8c00"),
                                  QColor("#8e24aa"), QColor("#43a047") };
    const double span = qMax(0.001, m_rangeEnd - m_rangeStart);

    if (m_surfaceEnabled) {
        const qreal sy = rangeToPosition(m_surfaceWindowStart);
        const qreal ey = rangeToPosition(m_surfaceWindowEnd);
        const QRectF windowRect(QPointF(pr.left(), qMin(sy, ey)),
                                QPointF(pr.right(), qMax(sy, ey)));
        p.fillRect(windowRect.intersected(pr), QColor(3, 169, 244, 25));
        p.setPen(QPen(QColor("#039be5"), 1.4, Qt::DashLine));
        p.drawLine(QPointF(pr.left(), sy), QPointF(pr.right(), sy));
        p.drawLine(QPointF(pr.left(), ey), QPointF(pr.right(), ey));
        const qreal thresholdX = thresholdToPosition(m_surfaceThreshold);
        p.setPen(QPen(QColor("#00acc1"), 1.2, Qt::DashDotLine));
        p.drawLine(QPointF(thresholdX, qMin(sy, ey)),
                   QPointF(thresholdX, qMax(sy, ey)));
        if (m_bipolar) {
            const qreal negativeThresholdX = pr.center().x()
                    - m_surfaceThreshold / 100.0 * pr.width() / 2.0;
            p.drawLine(QPointF(negativeThresholdX, qMin(sy, ey)),
                       QPointF(negativeThresholdX, qMax(sy, ey)));
        }
        p.drawText(QRectF(pr.left() + 5, qMin(sy, ey) + 4, 112, 20),
                   QStringLiteral("表面搜索区域"));
        if (m_surfaceReferenceValid) {
            p.setPen(QPen(QColor("#1565c0"), 1.3, Qt::DotLine));
            const qreal y = rangeToPosition(m_surfaceReference);
            p.drawLine(QPointF(pr.left(), y), QPointF(pr.right(), y));
        }
        if (m_surfaceCurrentValid) {
            p.setPen(QPen(QColor("#00a884"), 2.2));
            const qreal y = rangeToPosition(m_surfaceCurrent);
            p.drawLine(QPointF(pr.left(), y), QPointF(pr.right(), y));
            const qreal textY = qBound(pr.top(), y + 3.0, pr.bottom() - 20.0);
            p.drawText(QRectF(pr.left() + 5, textY, 140, 20),
                       QStringLiteral("表面 %1 mm").arg(m_surfaceCurrent, 0, 'f', 2));
        }
    }

    for (int i = 0; i < m_gates.size() && i < 4; ++i) {
        const QVector<double> gate = displayedGate(i);
        if (gate.size() < 4 || gate[0] < 0.5)
            continue;
        const qreal startY = pr.top() + (gate[1] - m_rangeStart) / span * pr.height();
        const qreal endY = pr.top() + (gate[2] - m_rangeStart) / span * pr.height();
        const qreal gateX = thresholdToPosition(gate[3]);
        const bool active = i == m_activeGate;
        p.setPen(QPen(gateColors[i], active ? 3.0 : 2.0));
        p.drawLine(QPointF(gateX, startY), QPointF(gateX, endY));
        p.drawLine(QPointF(gateX - 8, startY), QPointF(gateX + 8, startY));
        p.drawLine(QPointF(gateX - 8, endY), QPointF(gateX + 8, endY));
        if (active) {
            p.setBrush(Qt::white);
            p.drawEllipse(QPointF(gateX, startY), 4, 4);
            p.drawEllipse(QPointF(gateX, endY), 4, 4);
        }
        p.setBrush(Qt::NoBrush);
        const qreal labelX = qBound(pr.left(), gateX + 5.0, pr.right() - 130.0);
        const qreal labelY = qBound(pr.top(), qMin(startY, endY) + 4.0,
                                   pr.bottom() - 20.0);
        p.drawText(QRectF(labelX, labelY, 130, 20),
                   QStringLiteral("Gate %1  %2%").arg(QStringLiteral("ABCI").mid(i, 1))
                       .arg(gate[3], 0, 'f', 1));
    }

    if (m_placementMode != PlacementMode::None && m_placementHasStart) {
        const qreal startY = rangeToPosition(m_placementStart);
        const qreal currentY = qBound(pr.top(), m_mousePosition.y(), pr.bottom());
        p.setPen(QPen(QColor("#1976d2"), 1.5, Qt::DashLine));
        p.drawLine(QPointF(pr.left(), startY), QPointF(pr.right(), startY));
        p.drawLine(QPointF(pr.left(), currentY), QPointF(pr.right(), currentY));
    }

    if (m_depthCursorVisible) {
        const qreal y = rangeToPosition(m_depthCursor);
        p.setPen(QPen(QColor("#00a6c8"), 1.2, Qt::DashLine));
        p.drawLine(QPointF(pr.left(), y), QPointF(pr.right(), y));
        const qreal labelY = qBound<qreal>(0.0, y - 10.0,
                                           qMax<qreal>(0.0, height() - 20.0));
        const QRectF depthLabel(pr.right() + 7.0, labelY, 62.0, 20.0);
        p.fillRect(depthLabel, QColor("#00a6c8"));
        p.setPen(Qt::white);
        p.drawText(depthLabel, Qt::AlignCenter,
                   QString::number(m_depthCursor, 'f', 2) + " mm");
    }

    if (m_samples.size() < 2)
        return;
    QPainterPath path;
    auto appendSample = [&](int i, bool move) {
        const qreal y = pr.top() + pr.height() * i / qMax(1, m_samples.size() - 1);
        const double percent = qBound(-1.0, double(m_samples[i]) / m_scale, 1.0);
        const qreal x = m_bipolar ? pr.center().x() + percent * pr.width() / 2.0
                                  : pr.left() + qMax(0.0, percent) * pr.width();
        if (move) path.moveTo(x, y); else path.lineTo(x, y);
    };

    const int sampleCount = m_samples.size();
    const int rows = qMax(1, int(pr.height()));
    if (sampleCount <= rows * 2) {
        for (int i = 0; i < sampleCount; ++i)
            appendSample(i, i == 0);
    } else {
        // Min/max envelope per physical screen row.  Simple stride
        // decimation can erase a one-sample ultrasonic echo; preserving both
        // extrema keeps narrow positive and RF-negative peaks visible while
        // bounding the painted path to roughly twice the viewport height.
        bool firstPoint = true;
        for (int row = 0; row < rows; ++row) {
            const int begin = int((qint64(row) * sampleCount) / rows);
            const int end = int((qint64(row + 1) * sampleCount) / rows);
            if (end <= begin)
                continue;
            int minIndex = begin;
            int maxIndex = begin;
            for (int i = begin + 1; i < end; ++i) {
                if (m_samples[i] < m_samples[minIndex]) minIndex = i;
                if (m_samples[i] > m_samples[maxIndex]) maxIndex = i;
            }
            const int first = qMin(minIndex, maxIndex);
            const int second = qMax(minIndex, maxIndex);
            appendSample(first, firstPoint);
            firstPoint = false;
            if (second != first)
                appendSample(second, false);
        }
    }
    p.setClipRect(pr);
    p.setRenderHint(QPainter::Antialiasing);
    p.setPen(QPen(QColor("#0788d1"), 1.4));
    p.drawPath(path);
    if (m_reviewCursorVisible) {
        const qreal y = rangeToPosition(m_reviewCursor);
        p.setPen(QPen(QColor("#ff9800"), 1.6, Qt::DashLine));
        p.drawLine(QPointF(pr.left(), y), QPointF(pr.right(), y));
    }
}

void AScanWidget::mousePressEvent(QMouseEvent *event)
{
    const QRectF pr = plotRect(this);
    if (!pr.contains(event->position())) {
        QWidget::mousePressEvent(event);
        return;
    }
    if (event->button() == Qt::RightButton && m_placementMode != PlacementMode::None) {
        cancelPlacement();
        emit interactionHint(QStringLiteral("图上设置已取消"));
        return;
    }
    if (event->button() != Qt::LeftButton)
        return;

    m_mousePosition = event->position();
    const double value = positionToRange(event->position().y());
    if (m_placementMode != PlacementMode::None) {
        if (!m_placementHasStart) {
            m_placementStart = value;
            m_placementHasStart = true;
            emit interactionHint(QStringLiteral("已记录起点，请点击终点"));
            update();
            return;
        }
        const double start = qMin(m_placementStart, value);
        const double end = qMax(m_placementStart, value);
        if (m_placementMode == PlacementMode::Gate)
            emit gateRangeEdited(m_placementGate, start, qMax(start + 0.001, end));
        else
            emit surfaceWindowEdited(start, qMax(start + 0.001, end));
        cancelPlacement();
        return;
    }

    const qreal hit = 8.0;
    for (int i = m_gates.size() - 1; i >= 0; --i) {
        const QVector<double> gate = displayedGate(i);
        if (gate.size() < 4 || gate[0] < 0.5)
            continue;
        const qreal sy = rangeToPosition(gate[1]);
        const qreal ey = rangeToPosition(gate[2]);
        const qreal gx = thresholdToPosition(gate[3]);
        DragPart part = DragPart::None;
        if (qAbs(event->position().y() - sy) <= hit && qAbs(event->position().x() - gx) <= 16)
            part = DragPart::GateStart;
        else if (qAbs(event->position().y() - ey) <= hit && qAbs(event->position().x() - gx) <= 16)
            part = DragPart::GateEnd;
        else if (event->position().y() >= qMin(sy, ey) - hit
                 && event->position().y() <= qMax(sy, ey) + hit
                 && qAbs(event->position().x() - gx) <= hit)
            part = (event->modifiers() & Qt::ShiftModifier) ? DragPart::GateBody
                                                            : DragPart::GateThreshold;
        if (part != DragPart::None) {
            m_activeGate = i;
            m_dragGate = i;
            m_dragPart = part;
            m_dragAnchorRange = value;
            m_dragStart = m_gates[i][1];
            m_dragEnd = m_gates[i][2];
            emit gateSelected(i);
            update();
            return;
        }
    }
}

void AScanWidget::mouseMoveEvent(QMouseEvent *event)
{
    m_mousePosition = event->position();
    const QRectF pr = plotRect(this);
    if (pr.contains(event->position()))
        emit depthHovered(positionToRange(event->position().y()), true);
    else
        emit depthHovered(0.0, false);
    if (m_placementMode != PlacementMode::None) {
        update();
        return;
    }
    if (m_dragPart == DragPart::None) {
        updateHoverCursor(event->position());
        return;
    }
    if (m_dragGate < 0 || m_dragGate >= m_gates.size())
        return;
    double value = positionToRange(event->position().y());
    if (m_dragPart == DragPart::GateThreshold) {
        const double threshold = positionToThreshold(event->position().x());
        m_gates[m_dragGate][3] = threshold;
        emit gateThresholdEdited(m_dragGate, threshold);
    } else {
        double start = m_dragStart;
        double end = m_dragEnd;
        const double surfaceOffset = m_surfaceEnabled && m_surfaceCurrentValid
                && m_surfaceReferenceValid && m_dragGate < m_surfaceTrackedGates.size()
                && m_surfaceTrackedGates[m_dragGate]
            ? m_surfaceCurrent - m_surfaceReference : 0.0;
        if (m_dragPart == DragPart::GateStart) {
            value -= surfaceOffset;
            start = qMin(value, end - 0.001);
        } else if (m_dragPart == DragPart::GateEnd) {
            value -= surfaceOffset;
            end = qMax(value, start + 0.001);
        } else if (m_dragPart == DragPart::GateBody) {
            const double delta = value - m_dragAnchorRange;
            start += delta;
            end += delta;
            if (start < m_rangeStart) {
                end += m_rangeStart - start;
                start = m_rangeStart;
            }
            if (end > m_rangeEnd) {
                start -= end - m_rangeEnd;
                end = m_rangeEnd;
            }
        }
        m_gates[m_dragGate][1] = start;
        m_gates[m_dragGate][2] = end;
        emit gateRangeEdited(m_dragGate, start, end);
    }
    update();
}

void AScanWidget::mouseReleaseEvent(QMouseEvent *)
{
    m_dragPart = DragPart::None;
    m_dragGate = -1;
    updateHoverCursor(m_mousePosition);
}

void AScanWidget::leaveEvent(QEvent *event)
{
    emit depthHovered(0.0, false);
    if (m_placementMode == PlacementMode::None && m_dragPart == DragPart::None)
        unsetCursor();
    QWidget::leaveEvent(event);
}

void AScanWidget::updateHoverCursor(const QPointF &position)
{
    const qreal hit = 8.0;
    for (int i = m_gates.size() - 1; i >= 0; --i) {
        const QVector<double> gate = displayedGate(i);
        if (gate.size() < 4 || gate[0] < 0.5)
            continue;
        const qreal sy = rangeToPosition(gate[1]);
        const qreal ey = rangeToPosition(gate[2]);
        const qreal gx = thresholdToPosition(gate[3]);
        if ((qAbs(position.y() - sy) <= hit || qAbs(position.y() - ey) <= hit)
            && qAbs(position.x() - gx) <= 16) {
            setCursor(Qt::SizeVerCursor);
            return;
        }
        if (position.y() >= qMin(sy, ey) - hit && position.y() <= qMax(sy, ey) + hit
            && qAbs(position.x() - gx) <= hit) {
            setCursor(Qt::SizeHorCursor);
            return;
        }
    }
    unsetCursor();
}

EScanWidget::EScanWidget(QWidget *parent) : QWidget(parent)
{
    setMinimumSize(480, 300);
    setAttribute(Qt::WA_OpaquePaintEvent);
    setMouseTracking(true);
}

void EScanWidget::setFrame(const DecodedFrame &frame, double scale)
{
    if (!frame.eScanImage.isNull()) {
        m_image = frame.eScanImage;
        if (m_image.format() != QImage::Format_Indexed8)
            m_image = m_image.convertToFormat(QImage::Format_Indexed8);
        rebuildColorTable();
        update();
        return;
    }
    if (frame.beams.isEmpty() || frame.beams.first().isEmpty())
        return;
    const int beams = frame.beams.size();
    const int points = frame.beams.first().size();
    QImage image(beams, points, QImage::Format_Indexed8);
    for (int y = 0; y < points; ++y) {
        uchar *line = image.scanLine(y);
        for (int x = 0; x < beams; ++x) {
            // 与解码器一致的 127 中心带符号编码：零=127，正半周向白，负半周向黑。
            const qint16 sample = frame.beams[x][y];
            const double n = qMin(1.0, qAbs(double(sample)) / qMax(1.0, scale));
            const double sign = sample < 0 ? -1.0 : 1.0;
            line[x] = uchar(qBound(0, qRound(127.5 + sign * n * 127.5), 255));
        }
    }
    m_image = image;
    rebuildColorTable();
    update();
}

void EScanWidget::setImagingGate(bool enabled, double start, double end,
                                 double rangeStart, double rangeEnd)
{
    m_gateEnabled = enabled;
    m_gateStart = qMin(start, end);
    m_gateEnd = qMax(start, end);
    m_rangeStart = rangeStart;
    m_rangeEnd = rangeEnd;
    update();
}

void EScanWidget::setPaletteMode(int mode)
{
    m_paletteMode = qBound(int(HeatPalette), mode, int(TofdPalette));
    rebuildColorTable();
    update();
}

void EScanWidget::setPaletteSettings(int mode, double lowerPercent,
                                     double upperPercent, double gamma)
{
    m_paletteMode = qBound(int(HeatPalette), mode, int(TofdPalette));
    m_displayLower = qBound(0.0, lowerPercent / 100.0, 0.99);
    m_displayUpper = qBound(m_displayLower + 0.01,
                            upperPercent / 100.0, 1.0);
    m_displayGamma = qBound(0.2, gamma, 3.0);
    rebuildColorTable();
    update();
}

void EScanWidget::setCustomPalette(const QColor &startColor,
                                   const QColor &endColor)
{
    m_paletteMode = CustomPalette;
    m_customPaletteStart = startColor.isValid() ? startColor : QColor(0, 8, 70);
    m_customPaletteEnd = endColor.isValid() ? endColor : QColor(255, 255, 255);
    rebuildColorTable();
    update();
}

void EScanWidget::setThresholdColorSettings(
    int mode, const QVector<ScanPalette::ThresholdColorBand> &bands,
    int valueMode)
{
    m_colorRuleMode = mode == ScanPalette::ThresholdBandsColorRule
        ? ScanPalette::ThresholdBandsColorRule : ScanPalette::ContinuousColorRule;
    m_thresholdValueMode = valueMode == ScanPalette::AbsoluteThresholdValues
        ? ScanPalette::AbsoluteThresholdValues : ScanPalette::PercentageThresholdValues;
    m_thresholdBands = sanitizeThresholdBands(m_thresholdValueMode, bands);
    rebuildColorTable();
    update();
}

int EScanWidget::colorRuleMode() const
{
    return m_colorRuleMode;
}

QVector<ScanPalette::ThresholdColorBand> EScanWidget::thresholdColorBands() const
{
    return m_thresholdBands;
}

int EScanWidget::thresholdValueMode() const
{
    return m_thresholdValueMode;
}

QVector<ScanPalette::ThresholdColorBand> EScanWidget::defaultThresholdColorBands()
{
    return scanDefaultThresholdBands();
}

QColor EScanWidget::thresholdBandColor(double value) const
{
    return thresholdBandColorFor(m_thresholdBands, value);
}

void EScanWidget::setDepthCursor(double depth, bool visible)
{
    const double bounded = qBound(qMin(m_rangeStart, m_rangeEnd), depth,
                                  qMax(m_rangeStart, m_rangeEnd));
    if (m_depthCursorVisible == visible
        && qFuzzyCompare(m_depthCursor + 1.0, bounded + 1.0))
        return;
    m_depthCursor = bounded;
    m_depthCursorVisible = visible;
    update();
}

QRectF EScanWidget::imageTargetRect() const
{
    return depthPlotRect(this, 8.0, 16.0);
}

void EScanWidget::rebuildColorTable()
{
    if (m_image.isNull() || m_image.format() != QImage::Format_Indexed8)
        return;
    QVector<QRgb> palette(256);
    for (int i = 0; i < palette.size(); ++i) {
        // 解码索引是 127 中心的带符号值：幅值走单调色带，符号供 TOFD 双极使用。
        const double signedValue = (double(i) - 127.5) / 127.5;
        double normalized = qAbs(signedValue);
        if (m_colorRuleMode == ScanPalette::ThresholdBandsColorRule) {
            const double value = m_thresholdValueMode == ScanPalette::AbsoluteThresholdValues
                ? normalized * 100.0 : normalized;
            palette[i] = thresholdBandColor(value).rgb();
            continue;
        }
        normalized = qBound(0.0, (normalized - m_displayLower)
                                  / qMax(0.01, m_displayUpper - m_displayLower), 1.0);
        normalized = qPow(normalized, 1.0 / m_displayGamma);
        if (m_paletteMode == HeatPalette) {
            palette[i] = waveColor(normalized).rgb();
        } else if (m_paletteMode == CustomPalette) {
            palette[i] = QColor(
                qRound(m_customPaletteStart.red()
                       + (m_customPaletteEnd.red() - m_customPaletteStart.red()) * normalized),
                qRound(m_customPaletteStart.green()
                       + (m_customPaletteEnd.green() - m_customPaletteStart.green()) * normalized),
                qRound(m_customPaletteStart.blue()
                       + (m_customPaletteEnd.blue() - m_customPaletteStart.blue()) * normalized)).rgb();
        } else if (m_paletteMode == TofdPalette) {
            // 与 B 扫同一张双极色表：负半周压黑、零信号浅灰、正半周提白。
            const int index = qBound(0, qRound(127.5 + (signedValue < 0.0 ? -1.0 : 1.0)
                                                        * normalized * 127.5), 255);
            palette[i] = tofdGray(index);
        } else {
            // 灰度/黑-灰-白按幅值单调显示：零信号黑，回波越强越白。
            const int gray = qRound(normalized * 255.0);
            palette[i] = QColor(gray, gray, gray).rgb();
        }
    }
    m_image.setColorTable(palette);
}

void EScanWidget::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.fillRect(rect(), Qt::white);
    const QRectF target = imageTargetRect();
    const double span = qMax(0.001, m_rangeEnd - m_rangeStart);
    if (!m_image.isNull() && m_gateEnabled) {
        const int top = qBound(0, int((m_gateStart - m_rangeStart) / span
                                     * m_image.height()),
                               qMax(0, m_image.height() - 1));
        const int bottom = qBound(top + 1,
                                  int(qCeil((m_gateEnd - m_rangeStart) / span
                                            * m_image.height())),
                                  m_image.height());
        p.setRenderHint(QPainter::SmoothPixmapTransform, false);
        p.drawImage(target, m_image,
                    QRect(0, top, m_image.width(), qMax(1, bottom - top)));
    }

    const int beamCount = m_image.isNull() ? 0 : m_image.width();
    for (int i = 0; i <= 4; ++i) {
        const qreal x = target.left() + target.width() * i / 4.0;
        p.setPen(QColor("#52606d"));
        p.drawLine(QPointF(x, target.bottom()), QPointF(x, target.bottom() + 7.0));
        if (beamCount > 0) {
            const int beam = 1 + qRound((beamCount - 1) * i / 4.0);
            const qreal beamLabelX = qBound<qreal>(0.0, x - 32.0,
                                                   qMax<qreal>(0.0, width() - 64.0));
            p.drawText(QRectF(beamLabelX, target.bottom() + 7.0, 64.0, 20.0),
                       Qt::AlignHCenter | Qt::AlignTop, QString::number(beam));
        }
        if (i < 4) {
            for (int minor = 1; minor < 5; ++minor) {
                const qreal minorX = x + target.width() * minor / 20.0;
                p.drawLine(QPointF(minorX, target.bottom()),
                           QPointF(minorX, target.bottom() + 4.0));
            }
        }
    }
    p.setPen(QPen(QColor("#22313f"), 1.2));
    p.drawRect(target);

    if (m_image.isNull() || !m_gateEnabled) {
        p.setPen(m_gateEnabled ? QColor("#667788") : QColor("#b42318"));
        p.drawText(target, Qt::AlignCenter,
                   m_gateEnabled ? QStringLiteral("等待 E 扫数据")
                                 : QStringLiteral("当前成像范围未启用"));
    }
    if (m_depthCursorVisible) {
        const qreal y = target.top() + (m_depthCursor - m_rangeStart) / span
                                       * target.height();
        p.setPen(QPen(QColor("#00a6c8"), 1.2, Qt::DashLine));
        p.drawLine(QPointF(target.left(), y), QPointF(target.right(), y));
    }
}

void EScanWidget::mouseMoveEvent(QMouseEvent *event)
{
    const QRectF target = imageTargetRect();
    if (target.contains(event->position())) {
        const double ratio = qBound(0.0, (event->position().y() - target.top())
                                          / qMax<qreal>(1.0, target.height()), 1.0);
        emit depthHovered(m_rangeStart + ratio * (m_rangeEnd - m_rangeStart), true);
    } else {
        emit depthHovered(0.0, false);
    }
    QWidget::mouseMoveEvent(event);
}

void EScanWidget::leaveEvent(QEvent *event)
{
    emit depthHovered(0.0, false);
    QWidget::leaveEvent(event);
}

BScanWidget::BScanWidget(QWidget *parent) : QWidget(parent)
{
    setMinimumSize(480, 300);
    setAttribute(Qt::WA_OpaquePaintEvent);
    setMouseTracking(true);
}

void BScanWidget::setEncoderPrecision(int countsPerColumn)
{
    countsPerColumn = qMax(1, countsPerColumn);
    if (m_encoderPrecision == countsPerColumn)
        return;
    m_encoderPrecision = countsPerColumn;
    clear();
}

void BScanWidget::setMmPerCount(double mmPerCount)
{
    m_mmPerCount = qMax(0.0, mmPerCount);
    update();
}

void BScanWidget::setRange(double rangeStart, double rangeEnd)
{
    const double low = qMin(rangeStart, rangeEnd);
    const double high = qMax(rangeStart, rangeEnd);
    rangeStart = low;
    rangeEnd = qMax(low + 0.001, high);
    if (qFuzzyCompare(m_rangeStart + 1.0, rangeStart + 1.0)
        && qFuzzyCompare(m_rangeEnd + 1.0, rangeEnd + 1.0))
        return;
    // Old pixels cannot be relabelled with new acquisition geometry. Keeping
    // them would display correct amplitudes at incorrect depths.
    if (m_usedColumns > 0)
        clear();
    m_rangeStart = rangeStart;
    m_rangeEnd = rangeEnd;
    update();
}

void BScanWidget::setImagingGate(bool enabled, double start, double end,
                                 double thresholdPercent)
{
    m_gateEnabled = enabled;
    m_gateStart = qMin(start, end);
    m_gateEnd = qMax(start, end);
    m_gateThreshold = qBound(0.0, thresholdPercent, 100.0) / 100.0;
    rebuildImage();
    update();
}

void BScanWidget::setSurfaceTracking(bool enabled, double windowStart,
                                     double windowEnd, double thresholdPercent,
                                     bool holdMissing, bool alignSelectedGate)
{
    m_surfaceEnabled = enabled;
    m_surfaceWindowStart = qMin(windowStart, windowEnd);
    m_surfaceWindowEnd = qMax(windowStart, windowEnd);
    m_surfaceThreshold = qBound(0.0, thresholdPercent, 100.0) / 100.0;
    m_surfaceHoldMissing = holdMissing;
    m_surfaceAlignGate = alignSelectedGate;
    m_surfaceReferenceValid = false;
    m_surfaceLastValid = false;
    for (ColumnData &column : m_columns) {
        if (!column.valid || column.interpolated)
            continue;
        updateSurface(column);
    }
    rebuildImage();
    update();
}

void BScanWidget::setViewMode(int mode)
{
    m_viewMode = mode == ProfileView ? ProfileView : AmplitudeView;
    rebuildImage();
    update();
}

void BScanWidget::setPaletteMode(int mode)
{
    m_paletteMode = qBound(int(HeatPalette), mode, int(TofdPalette));
    rebuildColorTable();
    rebuildImage();
    update();
}

void BScanWidget::setCustomPalette(const QColor &startColor,
                                   const QColor &endColor)
{
    m_paletteMode = CustomPalette;
    m_customPaletteStart = startColor.isValid() ? startColor : QColor(0, 8, 70);
    m_customPaletteEnd = endColor.isValid() ? endColor : QColor(255, 255, 255);
    rebuildImage();
    update();
}

void BScanWidget::setScaleMode(int mode)
{
    m_scaleMode = mode == DynamicScale ? DynamicScale : FixedFullScale;
    rebuildImage();
    update();
}

void BScanWidget::setFixedScaleMaximum(double percent)
{
    m_fixedScaleMaximum = qBound(0.0001, percent / 100.0, 1.0);
    if (m_scaleMode == FixedFullScale)
        rebuildImage();
    update();
}

void BScanWidget::setDisplayLevels(double lowerPercent, double upperPercent,
                                   double gamma)
{
    m_displayLower = qBound(0.0, lowerPercent / 100.0, 0.99);
    m_displayUpper = qBound(m_displayLower + 0.01, upperPercent / 100.0, 1.0);
    m_displayGamma = qBound(0.2, gamma, 3.0);
    rebuildImage();
    update();
}

void BScanWidget::setDisplayReject(double percent)
{
    m_displayReject = qBound(0.0, percent, 100.0) / 100.0;
    rebuildImage();
    update();
}

void BScanWidget::setInterpolateMissing(bool enabled)
{
    m_interpolateMissing = enabled;
}

void BScanWidget::setThresholdColorSettings(
    int mode, const QVector<ScanPalette::ThresholdColorBand> &bands,
    int valueMode)
{
    m_colorRuleMode = mode == ScanPalette::ThresholdBandsColorRule
        ? ScanPalette::ThresholdBandsColorRule : ScanPalette::ContinuousColorRule;
    m_thresholdValueMode = valueMode == ScanPalette::AbsoluteThresholdValues
        ? ScanPalette::AbsoluteThresholdValues : ScanPalette::PercentageThresholdValues;
    m_thresholdBands = sanitizeThresholdBands(m_thresholdValueMode, bands);
    rebuildImage();
    update();
}

int BScanWidget::colorRuleMode() const
{
    return m_colorRuleMode;
}

QVector<ScanPalette::ThresholdColorBand> BScanWidget::thresholdColorBands() const
{
    return m_thresholdBands;
}

int BScanWidget::thresholdValueMode() const
{
    return m_thresholdValueMode;
}

QVector<ScanPalette::ThresholdColorBand> BScanWidget::defaultThresholdColorBands()
{
    return scanDefaultThresholdBands();
}

QColor BScanWidget::thresholdBandColor(double value) const
{
    return thresholdBandColorFor(m_thresholdBands, value);
}

void BScanWidget::setDepthCursor(double depth, bool visible)
{
    const double bounded = qBound(qMin(m_rangeStart, m_rangeEnd), depth,
                                  qMax(m_rangeStart, m_rangeEnd));
    if (m_depthCursorVisible == visible
        && qFuzzyCompare(m_depthCursor + 1.0, bounded + 1.0))
        return;
    m_depthCursor = bounded;
    m_depthCursorVisible = visible;
    update();
}

void BScanWidget::showEncoderCell(int encoderCellA)
{
    const qint64 signedColumn = qint64(encoderCellA);
    const quint64 distanceColumn = signedColumn >= 0
        ? quint64(signedColumn)
        : quint64(-(signedColumn + 1)) + 1;
    if (distanceColumn >= quint64(m_usedColumns)
        || distanceColumn > quint64(std::numeric_limits<int>::max()))
        return;
    const QRect source = visibleSourceRect();
    if (source.isEmpty())
        return;
    const int column = int(distanceColumn);
    const int maximumLeft = qMax(0, m_usedColumns - source.width());
    m_viewLeft = qBound(0, column - source.width() / 2, maximumLeft);
    m_followLatest = false;
    m_focusColumn = column;
    update();
}

void BScanWidget::resetView()
{
    m_zoom = 1.0;
    m_viewLeft = 0;
    m_followLatest = true;
    m_focusColumn = -1;
    update();
}

void BScanWidget::initializeImage(int sampleCount)
{
    const int imageHeight = qBound(1, sampleCount, 1024);
    m_image = QImage(4096, imageHeight, QImage::Format_Indexed8);
    rebuildColorTable();
    m_image.fill((m_paletteMode == RfPalette || m_paletteMode == TofdPalette) ? 127 : 0);
    m_columns.clear();
    m_columns.resize(m_image.width());
    m_lastColumn = -1;
    m_usedColumns = 0;
    m_acquiredColumns = 0;
    m_interpolatedColumns = 0;
    m_gapColumns = 0;
    m_largestGap = 0;
    m_dynamicMaximum = 1.0;
}

bool BScanWidget::ensureImageWidth(int requiredColumn)
{
    static constexpr int MaximumStoredColumns = 65536;
    if (requiredColumn < m_image.width())
        return true;
    if (requiredColumn >= MaximumStoredColumns)
        return false;

    const int newWidth = qMin(MaximumStoredColumns,
                              ((requiredColumn / 4096) + 1) * 4096);
    QImage expanded(newWidth, m_image.height(), QImage::Format_Indexed8);
    expanded.setColorTable(m_image.colorTable());
    expanded.fill((m_paletteMode == RfPalette || m_paletteMode == TofdPalette) ? 127 : 0);
    for (int y = 0; y < m_image.height(); ++y)
        std::memcpy(expanded.scanLine(y), m_image.constScanLine(y),
                    size_t(m_image.width()));
    m_image = std::move(expanded);
    m_columns.resize(newWidth);
    return true;
}

BScanWidget::ColumnData BScanWidget::makeColumn(const QVector<qint16> &samples,
                                                 double scale) const
{
    ColumnData result;
    result.valid = !samples.isEmpty();
    result.scale = qMax(1.0, scale);
    result.samples.resize(m_image.height());
    for (int y = 0; y < result.samples.size(); ++y) {
        const int begin = int(qint64(y) * samples.size() / result.samples.size());
        const int end = qMax(begin + 1,
            int(qint64(y + 1) * samples.size() / result.samples.size()));
        int selected = 0;
        for (int i = begin; i < end && i < samples.size(); ++i) {
            if (qAbs(int(samples[i])) > qAbs(selected))
                selected = int(samples[i]);
        }
        result.samples[y] = qint16(qBound(-32768, selected, 32767));
        result.score = qMax(result.score, qAbs(selected));
    }
    return result;
}

void BScanWidget::updateSurface(ColumnData &column)
{
    column.surfaceValid = false;
    if (!m_surfaceEnabled || column.samples.isEmpty()
        || m_surfaceWindowEnd <= m_surfaceWindowStart)
        return;
    const double span = qMax(0.001, m_rangeEnd - m_rangeStart);
    const double clippedStart = qMax(m_rangeStart, m_surfaceWindowStart);
    const double clippedEnd = qMin(m_rangeEnd, m_surfaceWindowEnd);
    if (clippedEnd < clippedStart)
        return;
    const int first = qBound(0, int((clippedStart - m_rangeStart)
                                    / span * column.samples.size()),
                             column.samples.size() - 1);
    const int last = qBound(first, int(qCeil((clippedEnd - m_rangeStart)
                                             / span * column.samples.size())),
                            column.samples.size() - 1);
    const double trigger = column.scale * m_surfaceThreshold;
    for (int i = first; i <= last; ++i) {
        if (qAbs(double(column.samples[i])) >= trigger) {
            column.surface = m_rangeStart + span * i
                / qMax(1, column.samples.size() - 1);
            column.surfaceValid = true;
            m_surfaceLast = column.surface;
            m_surfaceLastValid = true;
            if (!m_surfaceReferenceValid) {
                m_surfaceReference = column.surface;
                m_surfaceReferenceValid = true;
            }
            return;
        }
    }
    if (m_surfaceHoldMissing && m_surfaceLastValid) {
        column.surface = m_surfaceLast;
        column.surfaceValid = true;
    }
}

void BScanWidget::interpolateGap(int previousColumn, int nextColumn,
                                 const ColumnData &previous,
                                 const ColumnData &next)
{
    const int gap = nextColumn - previousColumn;
    if (!m_interpolateMissing || gap <= 1 || gap > 64
        || previous.samples.size() != next.samples.size())
        return;
    for (int column = previousColumn + 1; column < nextColumn; ++column) {
        if (column < 0 || column >= m_columns.size() || m_columns[column].valid)
            continue;
        const double alpha = double(column - previousColumn) / gap;
        ColumnData generated;
        generated.valid = true;
        generated.interpolated = true;
        generated.scale = 32767.0;
        generated.samples.resize(previous.samples.size());
        for (int y = 0; y < generated.samples.size(); ++y) {
            const double left = previous.samples[y] / previous.scale;
            const double right = next.samples[y] / next.scale;
            generated.samples[y] = qint16(qBound(-32767,
                qRound((left * (1.0 - alpha) + right * alpha) * 32767.0), 32767));
            generated.score = qMax(generated.score,
                                   qAbs(int(generated.samples[y])));
        }
        if (previous.surfaceValid && next.surfaceValid) {
            generated.surface = previous.surface * (1.0 - alpha)
                                + next.surface * alpha;
            generated.surfaceValid = true;
        }
        m_columns[column] = std::move(generated);
        ++m_interpolatedColumns;
        rebuildColumn(column);
    }
}

void BScanWidget::appendFrame(const DecodedFrame &frame, double scale, int sourceBeam)
{
    if (appendFrameInternal(frame, scale, sourceBeam) && isVisible())
        update();
}

void BScanWidget::appendFrameAtColumn(const DecodedFrame &frame, double scale,
                                      int column, int sourceBeam)
{
    if (appendFrameAtColumnInternal(frame, scale, column, sourceBeam) && isVisible())
        update();
}

bool BScanWidget::appendFrameAtColumnDeferred(const DecodedFrame &frame,
                                               double scale, int column,
                                               int sourceBeam)
{
    return appendFrameAtColumnInternal(frame, scale, column, sourceBeam);
}

void BScanWidget::appendFrames(const QVector<DecodedFrame> &frames, double scale,
                               int sourceBeam)
{
    if (frames.isEmpty())
        return;
    beginBatchUpdate();
    for (const DecodedFrame &frame : frames)
        appendFrameInternal(frame, scale, sourceBeam);
    endBatchUpdate();
}

void BScanWidget::beginBatchUpdate()
{
    ++m_batchUpdateDepth;
}

void BScanWidget::endBatchUpdate()
{
    if (m_batchUpdateDepth <= 0)
        return;
    --m_batchUpdateDepth;
    if (m_batchUpdateDepth > 0)
        return;
    if (m_fullImageRebuildPending && isVisible()) {
        m_fullImageRebuildPending = false;
        rebuildImage();
    }
    if (isVisible())
        update();
}

bool BScanWidget::appendFrameInternal(const DecodedFrame &frame, double scale,
                                      int sourceBeam)
{
    const qint64 encoder = frame.tail.encoder[0];
    m_currentEncoder = encoder;
    if (!m_hasOrigin) {
        m_originEncoder = encoder;
        m_hasOrigin = true;
    }
    const qint64 rawDelta = encoder - m_originEncoder;
    if (m_direction == 0 && rawDelta != 0)
        m_direction = rawDelta > 0 ? 1 : -1;
    const qint64 directedCounts = rawDelta * (m_direction == 0 ? 1 : m_direction);
    if (directedCounts < 0)
        return false;
    const qint64 absoluteColumn = directedCounts / m_encoderPrecision;
    if (absoluteColumn > std::numeric_limits<int>::max())
        return false;
    return appendFrameAtColumnInternal(frame, scale, int(absoluteColumn), sourceBeam);
}

bool BScanWidget::appendFrameAtColumnInternal(const DecodedFrame &frame,
                                              double scale, int column,
                                              int sourceBeam)
{
    if (column < 0 || frame.beams.isEmpty())
        return false;
    const int beamIndex = frame.selectedSourceBeam >= 0
                              ? 0
                              : qBound(0, sourceBeam, frame.beams.size() - 1);
    const QVector<qint16> &samples = frame.beams[beamIndex];
    if (samples.isEmpty())
        return false;
    const int expectedHeight = qBound(1, samples.size(), 1024);
    if (m_image.isNull() || m_image.height() != expectedHeight)
        initializeImage(samples.size());
    if (!ensureImageWidth(column))
        return false;

    m_currentEncoder = frame.tail.encoder[0];
    if (!m_hasOrigin) {
        m_originEncoder = m_currentEncoder;
        m_hasOrigin = true;
    }
    ColumnData incoming = makeColumn(samples, scale);
    updateSurface(incoming);
    ColumnData &stored = m_columns[column];
    // One complete representative A-scan owns the whole B-scan column. This
    // keeps pixel colours and click-to-review waveform strictly consistent.
    if (stored.valid && !stored.interpolated && incoming.score <= stored.score)
        return false;

    const bool wasValid = stored.valid;
    const bool wasInterpolated = stored.interpolated;
    const int previousColumn = m_lastColumn;
    ColumnData previous;
    if (previousColumn >= 0 && previousColumn < m_columns.size())
        previous = m_columns[previousColumn];
    stored = incoming;
    if (!wasValid)
        ++m_acquiredColumns;
    else if (wasInterpolated) {
        --m_interpolatedColumns;
        ++m_acquiredColumns;
    }

    if (previousColumn >= 0 && column > previousColumn + 1) {
        const int gap = column - previousColumn - 1;
        m_gapColumns += gap;
        m_largestGap = qMax(m_largestGap, gap);
        interpolateGap(previousColumn, column, previous, incoming);
    }
    m_lastColumn = column;
    m_usedColumns = qMax(m_usedColumns, column + 1);

    const double oldMaximum = m_dynamicMaximum;
    for (int y = 0; y < incoming.samples.size(); ++y)
        m_dynamicMaximum = qMax(m_dynamicMaximum == 1.0 && m_acquiredColumns == 1
                                    ? 0.0 : m_dynamicMaximum,
                                normalizedMagnitude(incoming, y));
    const bool maximumChanged = m_scaleMode == DynamicScale
        && !qFuzzyCompare(oldMaximum + 1.0, m_dynamicMaximum + 1.0);
    if (m_batchUpdateDepth > 0) {
        if (maximumChanged)
            m_fullImageRebuildPending = true;
        else if (!m_fullImageRebuildPending)
            rebuildColumn(column);
    } else if (maximumChanged) {
        if (isVisible()) {
            rebuildImage();
        } else {
            m_fullImageRebuildPending = true;
        }
    } else {
        rebuildColumn(column);
    }
    return true;
}

double BScanWidget::normalizedMagnitude(const ColumnData &column, int row) const
{
    if (!column.valid || row < 0 || row >= column.samples.size())
        return 0.0;
    return qBound(0.0, qAbs(double(column.samples[row])) / qMax(1.0, column.scale), 1.0);
}

int BScanWidget::sourceRowForDisplay(const ColumnData &column, int displayRow) const
{
    if (!m_surfaceEnabled || !m_surfaceAlignGate || !column.surfaceValid
        || !m_surfaceReferenceValid)
        return displayRow;
    const double span = qMax(0.001, m_rangeEnd - m_rangeStart);
    const double alignedDepth = m_rangeStart + span * displayRow
                                / qMax(1, m_image.height() - 1);
    const double sourceDepth = alignedDepth + column.surface - m_surfaceReference;
    const int sourceRow = qRound((sourceDepth - m_rangeStart) / span
                                 * qMax(1, m_image.height() - 1));
    return sourceRow >= 0 && sourceRow < m_image.height() ? sourceRow : -1;
}

int BScanWidget::profileRow(const ColumnData &column, double *amplitude) const
{
    if (!column.valid || column.samples.isEmpty())
        return -1;
    const double span = qMax(0.001, m_rangeEnd - m_rangeStart);
    const double delta = m_surfaceEnabled && m_surfaceAlignGate
                         && column.surfaceValid && m_surfaceReferenceValid
        ? column.surface - m_surfaceReference : 0.0;
    const int first = qBound(0, qFloor((m_gateStart + delta - m_rangeStart)
                                      / span * column.samples.size()),
                             column.samples.size() - 1);
    const int last = qBound(first, qCeil((m_gateEnd + delta - m_rangeStart)
                                        / span * column.samples.size()),
                            column.samples.size() - 1);
    for (int row = first; row <= last; ++row) {
        const double value = normalizedMagnitude(column, row);
        if (value >= m_gateThreshold) {
            if (amplitude)
                *amplitude = value;
            const double absoluteDepth = m_rangeStart + span * row
                                         / qMax(1, column.samples.size() - 1);
            const double alignedDepth = absoluteDepth - delta;
            return qBound(0, qRound((alignedDepth - m_rangeStart) / span
                                    * qMax(1, m_image.height() - 1)),
                          m_image.height() - 1);
        }
    }
    return -1;
}

void BScanWidget::rebuildColorTable()
{
    if (m_image.isNull())
        return;
    QVector<QRgb> palette(256);
    for (int i = 0; i < 256; ++i) {
        if (m_colorRuleMode == ScanPalette::ThresholdBandsColorRule) {
            const double normalized = double(i) / 255.0;
            const double value = m_thresholdValueMode == ScanPalette::AbsoluteThresholdValues
                ? normalized * 100.0 : normalized;
            palette[i] = thresholdBandColor(value).rgb();
            continue;
        }
        if (m_paletteMode == GrayscalePalette) {
            // 灰度：幅值越低越黑、越高越白（索引 0=空/低幅值，255=高幅值）。
            const int gray = i;
            palette[i] = QColor(gray, gray, gray).rgb();
        } else if (m_paletteMode == RfPalette) {
            const double signedValue = (i - 127.5) / 127.5;
            const double magnitude = qAbs(signedValue);
            palette[i] = (signedValue < 0.0
                ? QColor::fromRgbF(1.0 - magnitude, 1.0 - magnitude, 1.0)
                : QColor::fromRgbF(1.0, 1.0 - magnitude, 1.0 - magnitude)).rgb();
        } else if (m_paletteMode == TofdPalette) {
            palette[i] = tofdGray(i);
        } else if (m_paletteMode == CustomPalette) {
            const double normalized = double(i) / 255.0;
            palette[i] = QColor(
                qRound(m_customPaletteStart.red()
                       + (m_customPaletteEnd.red() - m_customPaletteStart.red()) * normalized),
                qRound(m_customPaletteStart.green()
                       + (m_customPaletteEnd.green() - m_customPaletteStart.green()) * normalized),
                qRound(m_customPaletteStart.blue()
                       + (m_customPaletteEnd.blue() - m_customPaletteStart.blue()) * normalized)).rgb();
        } else {
            palette[i] = waveColor(double(i) / 255.0).rgb();
        }
    }
    m_image.setColorTable(palette);
}

void BScanWidget::rebuildColumn(int column)
{
    if (m_image.isNull() || column < 0 || column >= m_image.width())
        return;
    const int emptyIndex = (m_paletteMode == RfPalette || m_paletteMode == TofdPalette) ? 127 : 0;
    const ColumnData &data = m_columns[column];
    for (int y = 0; y < m_image.height(); ++y)
        m_image.scanLine(y)[column] = uchar(emptyIndex);
    if (!data.valid)
        return;

    const double scaleMaximum = m_scaleMode == DynamicScale
        ? qMax(0.000001, m_dynamicMaximum) : m_fixedScaleMaximum;
    const double levelSpan = qMax(0.01, m_displayUpper - m_displayLower);
    if (m_viewMode == ProfileView) {
        double rawAmplitude = 0.0;
        const int row = profileRow(data, &rawAmplitude);
        if (row < 0)
            return;
        double normalized = qBound(0.0, rawAmplitude / scaleMaximum, 1.0);
        normalized = qBound(0.0, (normalized - m_displayLower) / levelSpan, 1.0);
        normalized = qPow(normalized, 1.0 / m_displayGamma);
        const int index = qBound(0, qRound(normalized * 255.0), 255);
        for (int y = qMax(0, row - 1); y <= qMin(m_image.height() - 1, row + 1); ++y)
            m_image.scanLine(y)[column] = uchar(index);
        return;
    }

    for (int y = 0; y < m_image.height(); ++y) {
        const int sourceRow = sourceRowForDisplay(data, y);
        if (sourceRow < 0)
            continue;
        const double rawMagnitude = normalizedMagnitude(data, sourceRow);
        if (rawMagnitude < m_displayReject)
            continue;
        double normalized = qBound(0.0, rawMagnitude / scaleMaximum, 1.0);
        if (m_colorRuleMode == ScanPalette::ThresholdBandsColorRule) {
            // 阈值分段：直接按显示值映射到分段颜色，跳过上下限/中间调节与 RF 极性。
            const int index = qBound(0, qRound(normalized * 255.0), 255);
            m_image.scanLine(y)[column] = uchar(index);
            continue;
        }
        normalized = qBound(0.0, (normalized - m_displayLower) / levelSpan, 1.0);
        normalized = qPow(normalized, 1.0 / m_displayGamma);
        int index = qBound(0, qRound(normalized * 255.0), 255);
        if (m_paletteMode == RfPalette || m_paletteMode == TofdPalette) {
            const double sign = data.samples[sourceRow] < 0 ? -1.0 : 1.0;
            index = qBound(0, qRound(127.5 + sign * normalized * 127.5), 255);
        }
        m_image.scanLine(y)[column] = uchar(index);
    }
}

void BScanWidget::rebuildImage()
{
    if (m_image.isNull())
        return;
    rebuildColorTable();
    for (int column = 0; column < m_usedColumns; ++column)
        rebuildColumn(column);
}

void BScanWidget::clear()
{
    m_image = {};
    m_columns.clear();
    m_direction = 0;
    m_lastColumn = -1;
    m_usedColumns = 0;
    m_originEncoder = 0;
    m_currentEncoder = 0;
    m_hasOrigin = false;
    m_surfaceReferenceValid = false;
    m_surfaceLastValid = false;
    m_acquiredColumns = 0;
    m_interpolatedColumns = 0;
    m_gapColumns = 0;
    m_largestGap = 0;
    m_dynamicMaximum = 1.0;
    m_fullImageRebuildPending = false;
    resetView();
}

void BScanWidget::showEvent(QShowEvent *event)
{
    QWidget::showEvent(event);
    if (m_fullImageRebuildPending) {
        m_fullImageRebuildPending = false;
        rebuildImage();
    }
    update();
}

void BScanWidget::saveTo(QDataStream &out) const
{
    out << qint32(m_encoderPrecision) << m_mmPerCount << qint32(m_direction)
        << qint32(m_usedColumns) << qint64(m_originEncoder) << qint64(m_currentEncoder)
        << bool(m_hasOrigin) << m_rangeStart << m_rangeEnd
        << bool(m_gateEnabled) << m_gateStart << m_gateEnd;

    out << qint32(m_image.height()) << qint32(m_viewMode) << qint32(m_paletteMode)
        << qint32(m_scaleMode) << m_fixedScaleMaximum << m_dynamicMaximum
        << m_displayLower << m_displayUpper << m_displayGamma << m_displayReject
        << m_customPaletteStart << m_customPaletteEnd
        << qint32(m_colorRuleMode) << qint32(m_thresholdValueMode)
        << quint32(m_thresholdBands.size());
    for (const auto &band : m_thresholdBands)
        out << band.lower << band.upper << band.color;
    out << m_gateThreshold << m_surfaceEnabled << m_surfaceAlignGate
        << m_surfaceWindowStart << m_surfaceWindowEnd << m_surfaceThreshold
        << m_surfaceReferenceValid << m_surfaceReference
        << m_surfaceLastValid << m_surfaceLast << m_surfaceHoldMissing
        << m_interpolateMissing << qint32(m_gapColumns) << qint32(m_largestGap);

    // Preserve the signed samples before display scaling or the TOFD color map.
    const int rows = m_image.height();
    if (m_usedColumns > m_columns.size() || m_usedColumns > 65536
        || (m_usedColumns > 0 && (rows < 1 || rows > 1024))) {
        out.setStatus(QDataStream::WriteFailed);
        return;
    }
    qint16 buffer[1024];
    for (int x = 0; x < m_usedColumns && out.status() == QDataStream::Ok; ++x) {
        const ColumnData &column = m_columns[x];
        if (!column.valid) {
            out << quint8(0);
            continue;
        }
        if (column.samples.size() != rows) {
            out.setStatus(QDataStream::WriteFailed);
            return;
        }
        const quint8 flags = 1 | (column.interpolated ? 2 : 0)
                              | (column.surfaceValid ? 4 : 0);
        out << flags << column.scale << column.surface;
        qToLittleEndian<qint16>(column.samples.constData(), rows, buffer);
        const int bytes = rows * int(sizeof(qint16));
        if (out.writeRawData(reinterpret_cast<const char *>(buffer), bytes) != bytes)
            out.setStatus(QDataStream::WriteFailed);
    }
}

bool BScanWidget::loadFrom(QDataStream &in, quint32 sessionVersion, bool validateOnly)
{
    qint32 encoderPrecision = 10, direction = 0, usedColumns = 0;
    double mmPerCount = 0.0, rangeStart = 0.0, rangeEnd = 50.0, gateStart = 0.0, gateEnd = 50.0;
    qint64 originEncoder = 0, currentEncoder = 0;
    bool hasOrigin = false, gateEnabled = true;
    in >> encoderPrecision >> mmPerCount >> direction >> usedColumns
       >> originEncoder >> currentEncoder >> hasOrigin >> rangeStart >> rangeEnd
       >> gateEnabled >> gateStart >> gateEnd;
    if (in.status() != QDataStream::Ok || encoderPrecision <= 0
        || usedColumns < 0 || usedColumns > 65536
        || !qIsFinite(mmPerCount) || mmPerCount < 0.0
        || !qIsFinite(rangeStart) || !qIsFinite(rangeEnd)
        || rangeEnd <= rangeStart)
        return false;

    m_encoderPrecision = qMax(1, int(encoderPrecision));
    m_mmPerCount = qMax(0.0, mmPerCount);
    m_direction = direction;
    m_usedColumns = qMax(0, int(usedColumns));
    m_originEncoder = originEncoder;
    m_currentEncoder = currentEncoder;
    m_hasOrigin = hasOrigin;
    m_rangeStart = rangeStart;
    m_rangeEnd = rangeEnd;
    m_gateEnabled = gateEnabled;
    m_gateStart = gateStart;
    m_gateEnd = gateEnd;
    m_lastColumn = m_usedColumns - 1;
    if (sessionVersion >= 4)
        return loadSignedColumns(in, validateOnly);

    QByteArray png;
    in >> png;
    if (in.status() != QDataStream::Ok || png.size() > 256 * 1024 * 1024)
        return false;
    const QImage storage = png.isEmpty() ? QImage() : QImage::fromData(png, "PNG");
    if (!png.isEmpty() && (storage.isNull() || storage.width() != m_usedColumns
                            || storage.height() > 1024))
        return false;
    if (validateOnly)
        return true;
    if (!storage.isNull()) {
        m_acquiredColumns = 0;
        m_interpolatedColumns = 0;
        m_dynamicMaximum = 0.0;
        m_image = QImage(qMax(4096, ((storage.width() + 4095) / 4096) * 4096),
                         storage.height(), QImage::Format_Indexed8);
        rebuildColorTable();
        m_image.fill((m_paletteMode == RfPalette || m_paletteMode == TofdPalette) ? 127 : 0);
        m_columns.clear();
        m_columns.resize(m_image.width());
        const bool hasAlpha = storage.hasAlphaChannel();
        for (int x = 0; x < qMin(m_usedColumns, storage.width()); ++x) {
            bool valid = !hasAlpha;
            bool interpolated = false;
            ColumnData column;
            column.scale = 255.0;
            column.samples.resize(storage.height());
            for (int y = 0; y < storage.height(); ++y) {
                const QColor pixel = storage.pixelColor(x, y);
                valid |= pixel.alpha() > 0;
                interpolated |= pixel.alpha() > 0 && pixel.alpha() < 255;
                column.samples[y] = qint16(qGray(pixel.rgb()));
                column.score = qMax(column.score, int(column.samples[y]));
            }
            column.valid = valid;
            column.interpolated = valid && interpolated;
            if (valid) {
                m_dynamicMaximum = qMax(m_dynamicMaximum,
                                        column.score / qMax(1.0, column.scale));
                if (interpolated)
                    ++m_interpolatedColumns;
                else
                    ++m_acquiredColumns;
            }
            m_columns[x] = std::move(column);
        }
        rebuildImage();
    } else {
        m_image = {};
        m_columns.clear();
    }
    resetView();
    return true;
}

bool BScanWidget::loadSignedColumns(QDataStream &in, bool validateOnly)
{
    qint32 rows = 0, viewMode = 0, paletteMode = 0, scaleMode = 0;
    qint32 colorRule = 0, thresholdMode = 0, gapColumns = 0, largestGap = 0;
    quint32 bandCount = 0;
    in >> rows >> viewMode >> paletteMode >> scaleMode
       >> m_fixedScaleMaximum >> m_dynamicMaximum
       >> m_displayLower >> m_displayUpper >> m_displayGamma >> m_displayReject
       >> m_customPaletteStart >> m_customPaletteEnd
       >> colorRule >> thresholdMode >> bandCount;
    if (in.status() != QDataStream::Ok || rows < 0 || rows > 1024
        || (m_usedColumns > 0 && rows == 0)
        || viewMode < AmplitudeView || viewMode > ProfileView
        || paletteMode < HeatPalette || paletteMode > TofdPalette
        || scaleMode < FixedFullScale || scaleMode > DynamicScale
        || colorRule < ScanPalette::ContinuousColorRule || colorRule > ScanPalette::ThresholdBandsColorRule
        || thresholdMode < ScanPalette::PercentageThresholdValues || thresholdMode > ScanPalette::AbsoluteThresholdValues
        || bandCount > 256)
        return false;
    m_thresholdBands.clear();
    for (quint32 i = 0; i < bandCount; ++i) {
        ScanPalette::ThresholdColorBand band;
        in >> band.lower >> band.upper >> band.color;
        if (!qIsFinite(band.lower) || !qIsFinite(band.upper) || !band.color.isValid())
            return false;
        m_thresholdBands.append(band);
    }
    in >> m_gateThreshold >> m_surfaceEnabled >> m_surfaceAlignGate
       >> m_surfaceWindowStart >> m_surfaceWindowEnd >> m_surfaceThreshold
       >> m_surfaceReferenceValid >> m_surfaceReference
       >> m_surfaceLastValid >> m_surfaceLast >> m_surfaceHoldMissing
       >> m_interpolateMissing >> gapColumns >> largestGap;
    const double displayValues[] = {
        m_fixedScaleMaximum, m_dynamicMaximum, m_displayLower, m_displayUpper,
        m_displayGamma, m_displayReject, m_gateStart, m_gateEnd, m_gateThreshold,
        m_surfaceWindowStart, m_surfaceWindowEnd, m_surfaceThreshold,
        m_surfaceReference, m_surfaceLast
    };
    for (double value : displayValues) {
        if (!qIsFinite(value))
            return false;
    }
    if (in.status() != QDataStream::Ok || m_fixedScaleMaximum <= 0.0
        || m_dynamicMaximum < 0.0 || m_displayGamma <= 0.0
        || gapColumns < 0 || largestGap < 0)
        return false;

    m_viewMode = viewMode;
    m_paletteMode = paletteMode;
    m_scaleMode = scaleMode;
    m_colorRuleMode = colorRule;
    m_thresholdValueMode = thresholdMode;
    m_gapColumns = gapColumns;
    m_largestGap = largestGap;
    m_acquiredColumns = 0;
    m_interpolatedColumns = 0;
    if (!validateOnly) {
        m_columns.clear();
        m_image = {};
        if (m_usedColumns > 0) {
            const int width = ((m_usedColumns + 4095) / 4096) * 4096;
            m_image = QImage(width, rows, QImage::Format_Indexed8);
            if (m_image.isNull())
                return false;
            m_image.fill((m_paletteMode == RfPalette || m_paletteMode == TofdPalette) ? 127 : 0);
            m_columns.resize(width);
        }
    }
    qint16 buffer[1024];
    const int bytes = rows * int(sizeof(qint16));
    for (int x = 0; x < m_usedColumns; ++x) {
        quint8 flags = 0;
        in >> flags;
        if (in.status() != QDataStream::Ok || (flags != 0 && (flags & 1) == 0)
            || flags > 7)
            return false;
        if (flags == 0)
            continue;
        double scale = 0.0, surface = 0.0;
        in >> scale >> surface;
        if (!qIsFinite(scale) || scale < 1.0 || !qIsFinite(surface)
            || in.readRawData(reinterpret_cast<char *>(buffer), bytes) != bytes)
            return false;
        if (validateOnly)
            continue;
        ColumnData &column = m_columns[x];
        column.valid = true;
        column.interpolated = (flags & 2) != 0;
        column.surfaceValid = (flags & 4) != 0;
        column.scale = scale;
        column.surface = surface;
        column.samples.resize(rows);
        qFromLittleEndian<qint16>(buffer, rows, column.samples.data());
        for (qint16 sample : column.samples)
            column.score = qMax(column.score, qAbs(int(sample)));
        if (column.interpolated)
            ++m_interpolatedColumns;
        else
            ++m_acquiredColumns;
    }
    if (!validateOnly) {
        m_fullImageRebuildPending = false;
        rebuildImage();
        resetView();
    }
    return in.status() == QDataStream::Ok;
}

QRect BScanWidget::imageTargetRect() const
{
    return depthPlotRect(this, 8.0, 56.0).toAlignedRect();
}

QRect BScanWidget::visibleSourceRect() const
{
    if (m_image.isNull())
        return {};
    // At the default zoom one acquired B-scan column maps to one logical
    // screen pixel. Once the viewport is full, follow the newest column rather
    // than squeezing the complete path into the same width.
    const int viewportColumns = qBound(2, imageTargetRect().width(), m_image.width());
    const int visible = qBound(2, qCeil(viewportColumns / m_zoom),
                               m_image.width());
    const int maximumLeft = qMax(0, m_usedColumns - visible);
    const int left = m_followLatest ? maximumLeft
                                    : qBound(0, m_viewLeft, maximumLeft);
    const double rangeSpan = qMax(0.001, m_rangeEnd - m_rangeStart);
    const int top = qBound(0, int((m_gateStart - m_rangeStart) / rangeSpan
                                  * m_image.height()), m_image.height() - 1);
    const int bottom = qBound(top + 1,
        int(qCeil((m_gateEnd - m_rangeStart) / rangeSpan * m_image.height())),
        m_image.height());
    return QRect(left, top, visible, qMax(1, bottom - top));
}

void BScanWidget::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.fillRect(rect(), Qt::white);
    const QRect target = imageTargetRect();
    const auto drawRulerFrame = [&](const QRect &source, bool showPathValues) {
        const int direction = m_direction == 0 ? 1 : m_direction;
        for (int i = 0; i <= 4; ++i) {
            const qreal x = target.left() + target.width() * i / 4.0;
            p.setPen(QColor("#52606d"));
            p.drawLine(QPointF(x, target.bottom()),
                       QPointF(x, target.bottom() + 7.0));
            if (showPathValues) {
                const qint64 logical = source.left()
                    + qint64(source.width() - 1) * i / 4;
                const double mm = direction
                    * double(logical * qint64(m_encoderPrecision)) * m_mmPerCount;
                const qreal pathLabelX = qBound<qreal>(0.0, x - 55.0,
                                                       qMax<qreal>(0.0, width() - 110.0));
                p.drawText(QRectF(pathLabelX, target.bottom() + 7.0, 110.0, 20.0),
                           Qt::AlignHCenter | Qt::AlignTop,
                           QString::number(mm, 'f', 1));
            }
            if (i < 4) {
                for (int minor = 1; minor < 5; ++minor) {
                    const qreal minorX = x + target.width() * minor / 20.0;
                    p.drawLine(QPointF(minorX, target.bottom()),
                               QPointF(minorX, target.bottom() + 4.0));
                }
            }
        }
        p.setPen(QPen(QColor("#22313f"), 1.2));
        p.drawRect(target);
    };
    const auto paletteColor = [this](int index) {
        index = qBound(0, index, 255);
        if (!m_image.isNull() && m_image.colorCount() > index)
            return QColor::fromRgb(m_image.color(index));
        if (m_paletteMode == GrayscalePalette)
            return QColor(index, index, index);
        if (m_paletteMode == RfPalette) {
            const double signedValue = (index - 127.5) / 127.5;
            const double magnitude = qAbs(signedValue);
            return signedValue < 0.0
                ? QColor::fromRgbF(1.0 - magnitude, 1.0 - magnitude, 1.0)
                : QColor::fromRgbF(1.0, 1.0 - magnitude, 1.0 - magnitude);
        }
        if (m_paletteMode == CustomPalette) {
            const double normalized = double(index) / 255.0;
            return QColor(
                qRound(m_customPaletteStart.red()
                       + (m_customPaletteEnd.red() - m_customPaletteStart.red()) * normalized),
                qRound(m_customPaletteStart.green()
                       + (m_customPaletteEnd.green() - m_customPaletteStart.green()) * normalized),
                qRound(m_customPaletteStart.blue()
                       + (m_customPaletteEnd.blue() - m_customPaletteStart.blue()) * normalized));
        }
        if (m_paletteMode == TofdPalette)
            return QColor(tofdGray(index));
        return waveColor(double(index) / 255.0);
    };
    const auto drawColorBar = [&] {
        const QRect colorBar(target.right() + 10, target.top(), 10, target.height());
        for (int y = colorBar.top(); y <= colorBar.bottom(); ++y) {
            const int index = qBound(0, qRound((1.0 - double(y - colorBar.top())
                                               / qMax(1, colorBar.height())) * 255.0),
                                     255);
            p.setPen(paletteColor(index));
            p.drawLine(colorBar.left(), y, colorBar.right(), y);
        }
        p.setPen(QColor("#52606d"));
        p.drawRect(colorBar);
        const double scaleMaximum = (m_scaleMode == DynamicScale
                                     ? m_dynamicMaximum : m_fixedScaleMaximum) * 100.0;
        p.drawText(QRect(colorBar.right() + 2, colorBar.top() - 6, 30, 18),
                   Qt::AlignLeft | Qt::AlignVCenter,
                   QString::number(scaleMaximum, 'f', 0) + "%");
        p.drawText(QRect(colorBar.right() + 2, colorBar.bottom() - 10, 30, 18),
                   Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("0%"));
    };
    const auto drawHoverDepth = [&] {
        if (!m_hovering || !target.contains(m_mousePosition.toPoint()))
            return;
        const double ratio = qBound(0.0, (m_mousePosition.y() - target.top())
                                          / qMax(1, target.height()), 1.0);
        const double depth = m_gateStart + ratio * (m_gateEnd - m_gateStart);
        p.setPen(QPen(QColor("#00a6c8"), 1.2, Qt::DashLine));
        p.drawLine(QPointF(target.left(), m_mousePosition.y()),
                   QPointF(target.right(), m_mousePosition.y()));
        const qreal labelX = qBound<qreal>(target.left(), m_mousePosition.x() + 10.0,
                                           qMax<qreal>(target.left(), target.right() - 104.0));
        const qreal labelY = qBound<qreal>(target.top(), m_mousePosition.y() - 25.0,
                                           qMax<qreal>(target.top(), target.bottom() - 22.0));
        const QRectF labelRect(labelX, labelY, 104.0, 22.0);
        p.fillRect(labelRect, QColor(0, 166, 200, 225));
        p.setPen(Qt::white);
        p.drawText(labelRect, Qt::AlignCenter,
                   QStringLiteral("深度 %1 mm").arg(depth, 0, 'f', 2));
    };
    if (m_image.isNull() || m_usedColumns <= 0) {
        drawRulerFrame({}, false);
        drawColorBar();
        p.setPen(QColor("#667788"));
        p.drawText(target, Qt::AlignCenter,
                   QStringLiteral("启动 B 扫后，转动编码器 A 开始成像"));
        drawHoverDepth();
        return;
    }
    if (!m_gateEnabled) {
        drawRulerFrame({}, false);
        drawColorBar();
        p.setPen(QColor("#b42318"));
        p.drawText(target, Qt::AlignCenter, QStringLiteral("当前成像闸门未启用"));
        drawHoverDepth();
        return;
    }
    const QRect source = visibleSourceRect();
    p.setRenderHint(QPainter::SmoothPixmapTransform, false);
    p.drawImage(target, m_image, source);

    // Missing acquisition cells are not the same as measured zero amplitude.
    for (int column = source.left(); column < source.right() + 1
         && column < m_columns.size(); ++column) {
        if (m_columns[column].valid && !m_columns[column].interpolated)
            continue;
        const qreal x1 = target.left() + (column - source.left())
                         * target.width() / qMax(1.0, double(source.width()));
        const qreal x2 = target.left() + (column + 1 - source.left())
                         * target.width() / qMax(1.0, double(source.width()));
        p.fillRect(QRectF(x1, target.top(), qMax(1.0, x2 - x1), target.height()),
                   m_columns[column].interpolated
                       ? QColor(255, 193, 7, 38) : QColor(95, 105, 115, 85));
    }

    if (m_focusColumn >= source.left() && m_focusColumn <= source.right()) {
        const qreal focusX = target.left()
            + (m_focusColumn - source.left() + 0.5)
                  * target.width() / qMax(1.0, double(source.width()));
        p.setPen(QPen(QColor("#ff9800"), 2.0));
        p.drawLine(QPointF(focusX, target.top()),
                   QPointF(focusX, target.bottom()));
    }

    if (m_depthCursorVisible) {
        const double span = qMax(0.001, m_gateEnd - m_gateStart);
        const qreal y = target.top() + (m_depthCursor - m_gateStart) / span
                                      * target.height();
        p.setPen(QPen(QColor("#00a6c8"), 1.2, Qt::DashLine));
        p.drawLine(QPointF(target.left(), y), QPointF(target.right(), y));
    }

    drawRulerFrame(source, true);
    drawColorBar();

    if (m_hovering && target.contains(m_mousePosition.toPoint())) {
        p.setPen(QPen(QColor(25, 118, 210, 190), 1));
        p.drawLine(QPointF(m_mousePosition.x(), target.top()),
                   QPointF(m_mousePosition.x(), target.bottom()));
        const double xr = qBound(0.0, (m_mousePosition.x() - target.left())
                                      / qMax(1, target.width()), 1.0);
        const double yr = qBound(0.0, (m_mousePosition.y() - target.top())
                                      / qMax(1, target.height()), 1.0);
        const int column = qBound(source.left(),
            source.left() + qRound(xr * qMax(0, source.width() - 1)),
            qMin(m_usedColumns - 1, source.right()));
        const double depth = m_gateStart + yr * (m_gateEnd - m_gateStart);
        double amplitude = 0.0;
        if (column >= 0 && column < m_columns.size() && m_columns[column].valid) {
            const int displayRow = qBound(0, qRound((depth - m_rangeStart)
                / qMax(0.001, m_rangeEnd - m_rangeStart) * (m_image.height() - 1)),
                m_image.height() - 1);
            const int sourceRow = sourceRowForDisplay(m_columns[column], displayRow);
            amplitude = sourceRow >= 0
                ? normalizedMagnitude(m_columns[column], sourceRow) * 100.0 : 0.0;
        }
        const QString tip = QStringLiteral("%1 mm  深度 %2 mm  幅值 %3%")
            .arg(column * m_encoderPrecision * m_mmPerCount, 0, 'f', 2)
            .arg(depth, 0, 'f', 2).arg(amplitude, 0, 'f', 1);
        const QRectF tipRect(m_mousePosition.x() + 10, m_mousePosition.y() - 26,
                             220, 22);
        p.fillRect(tipRect, QColor(255, 255, 255, 225));
        p.setPen(QColor("#174a75"));
        p.drawText(tipRect.adjusted(5, 0, -3, 0), Qt::AlignVCenter, tip);
    }
}

void BScanWidget::mousePressEvent(QMouseEvent *event)
{
    if (event->button() != Qt::LeftButton || m_image.isNull()
        || !m_gateEnabled || m_usedColumns <= 0) {
        QWidget::mousePressEvent(event);
        return;
    }
    const QRect target = imageTargetRect();
    if (!target.contains(event->position().toPoint())) {
        QWidget::mousePressEvent(event);
        return;
    }
    const QRect source = visibleSourceRect();
    const double xRatio = qBound(0.0,
        (event->position().x() - target.left()) / qMax(1, target.width()), 1.0);
    const double yRatio = qBound(0.0,
        (event->position().y() - target.top()) / qMax(1, target.height()), 1.0);
    const int column = qBound(source.left(),
        source.left() + qRound(xRatio * qMax(0, source.width() - 1)),
        qMin(m_usedColumns - 1, source.right()));
    const double depth = m_gateStart + yRatio * (m_gateEnd - m_gateStart);
    emit columnClicked(column, depth);
}

void BScanWidget::mouseMoveEvent(QMouseEvent *event)
{
    m_mousePosition = event->position();
    m_hovering = imageTargetRect().contains(event->position().toPoint());
    if (m_hovering) {
        const QRect target = imageTargetRect();
        const double ratio = qBound(0.0, (event->position().y() - target.top())
                                          / qMax(1, target.height()), 1.0);
        emit depthHovered(m_gateStart + ratio * (m_gateEnd - m_gateStart), true);
    } else {
        emit depthHovered(0.0, false);
    }
    update();
}

void BScanWidget::leaveEvent(QEvent *event)
{
    m_hovering = false;
    emit depthHovered(0.0, false);
    update();
    QWidget::leaveEvent(event);
}

void BScanWidget::wheelEvent(QWheelEvent *event)
{
    if (m_usedColumns <= 1) {
        QWidget::wheelEvent(event);
        return;
    }
    const QRect before = visibleSourceRect();
    if (before.isEmpty()) {
        QWidget::wheelEvent(event);
        return;
    }
    if (event->modifiers() & Qt::ShiftModifier) {
        const int maximumLeft = qMax(0, m_usedColumns - before.width());
        const int step = qMax(1, qRound(before.width() * 0.08));
        m_viewLeft = qBound(0, before.left()
            + (event->angleDelta().y() > 0 ? -step : step), maximumLeft);
        m_followLatest = m_viewLeft >= maximumLeft;
    } else {
        const QRect target = imageTargetRect();
        const double cursor = target.contains(event->position().toPoint())
            ? qBound(0.0, (event->position().x() - target.left())
                          / qMax(1, target.width()), 1.0) : 0.5;
        const double anchorColumn = before.left()
                                    + cursor * qMax(0, before.width() - 1);
        const bool wasFollowing = m_followLatest;
        m_zoom = qBound(1.0, m_zoom
            * (event->angleDelta().y() > 0 ? 1.25 : 0.8), 32.0);
        const int viewportColumns = qBound(2, target.width(), m_image.width());
        const int nextVisible = qBound(2, qCeil(viewportColumns / m_zoom),
                                       m_image.width());
        const int maximumLeft = qMax(0, m_usedColumns - nextVisible);
        const int anchoredLeft = qRound(anchorColumn
                                        - cursor * qMax(0, nextVisible - 1));
        m_viewLeft = wasFollowing ? maximumLeft
                                  : qBound(0, anchoredLeft, maximumLeft);
        m_followLatest = wasFollowing || m_viewLeft >= maximumLeft;
    }
    update();
    event->accept();
}

CScanWidget::CScanWidget(QWidget *parent) : QWidget(parent)
{
    setMinimumSize(480, 300);
    setAttribute(Qt::WA_OpaquePaintEvent);
    m_renderState = std::make_unique<CScanRenderState>();
    m_renderState->flushTimer = new QTimer(this);
    m_renderState->flushTimer->setSingleShot(true);
    m_renderState->flushTimer->setInterval(50);
    connect(m_renderState->flushTimer, &QTimer::timeout,
            this, &CScanWidget::flushRenderUpdates);
    m_rasterTelemetryClock.start();
}

CScanWidget::~CScanWidget()
{
    if (!m_renderState || !m_renderState->renderThread)
        return;
    m_renderState->renderThread->quit();
    m_renderState->renderThread->wait();
    m_renderState->renderer = nullptr;
    m_renderState->renderThread = nullptr;
}

void CScanWidget::scheduleRenderFlush()
{
    if (!m_renderState)
        return;
    if (!isVisible() && !m_renderState->renderThread) {
        // A page that has never been shown needs no worker. Keep its logical
        // cells only and synchronize them once if it is displayed later.
        m_renderState->flushTimer->stop();
        m_renderState->pendingFullCellSync = true;
        m_renderState->hasSentConfig = false;
        return;
    }
    if (!m_renderState->renderThread) {
        m_renderState->renderThread = new QThread(this);
        m_renderState->renderThread->setObjectName(
            QStringLiteral("CScanRenderer"));
        // Imaging must never outrank laser tracking, correction or wheel drive.
        m_renderState->renderThread->setPriority(QThread::LowPriority);
        m_renderState->renderer = new CScanRenderer(this);
        m_renderState->renderer->moveToThread(m_renderState->renderThread);
        connect(m_renderState->renderThread, &QThread::finished,
                m_renderState->renderer, &QObject::deleteLater);
        m_renderState->renderThread->start();
    }
    // Once a page has been shown, keep its worker's cell model current at
    // ~5 Hz while hidden. Raster construction remains suppressed, so switching
    // back only rebuilds the selected gate and does not replay a large queue.
    const int interval = isVisible() ? 50 : 200;
    if (m_renderState->flushTimer->interval() != interval) {
        m_renderState->flushTimer->stop();
        m_renderState->flushTimer->setInterval(interval);
    }
    if (!m_renderState->flushTimer->isActive())
        m_renderState->flushTimer->start();
}

void CScanWidget::flushRenderUpdates()
{
    if (!m_renderState)
        return;
    m_renderState->flushTimer->stop();
    if (!m_renderState->renderer)
        return;

    const bool reset = m_renderState->pendingFullCellSync;
    QVector<CScanRenderUpdate> updates;
    if (reset) {
        qsizetype totalCells = 0;
        for (const auto &cells : m_gateCells)
            totalCells += cells.size();
        updates.reserve(totalCells);
        for (int gate = 0; gate < m_gateCells.size(); ++gate) {
            const auto &cells = m_gateCells[gate];
            for (auto it = cells.constBegin(); it != cells.constEnd(); ++it)
                updates.append({gate, it.key(), it.value()});
        }
    } else {
        for (int gate = 0; gate < m_renderState->dirtyCells.size(); ++gate) {
            for (const QPoint &cell : m_renderState->dirtyCells[gate]) {
                const auto &cells = m_gateCells[gate];
                const auto it = cells.constFind(cell);
                if (it != cells.constEnd())
                    updates.append({gate, cell, it.value()});
            }
        }
    }
    for (auto &dirty : m_renderState->dirtyCells)
        dirty.clear();
    m_renderState->pendingFullCellSync = false;

    CScanRenderConfig config;
    if (isVisible()) {
        config = makeCScanRenderConfig(rect(), m_minX, m_maxX, m_minY, m_maxY,
                                       m_imagingGate, m_imagingGateEnabled,
                                       !m_gateCells[m_imagingGate].isEmpty(),
                                       m_amplitudeScale,
                                       m_imagingGateThreshold);
        if (config.valid) {
            m_renderState->lastConfig = config;
            m_renderState->hasLastConfig = true;
        } else {
            m_renderState->hasLastConfig = false;
        }
    } else {
        // Invalid config tells the renderer to update its cell model without
        // allocating or painting a raster while this page is hidden.
        config.activeGate = m_imagingGate;
        config.imageSize = rect().size();
        config.amplitudeScale = qMax(1.0, m_amplitudeScale);
        config.thresholdPercent = m_imagingGateThreshold;
        config.valid = false;
    }

    const bool configChanged = config.valid
        && (!m_renderState->hasSentConfig
            || !sameCScanRenderConfig(m_renderState->sentConfig, config));
    if (!config.valid)
        m_renderState->hasSentConfig = false;
    if (!reset && updates.isEmpty() && !configChanged)
        return;

    if (config.valid) {
        m_renderState->sentConfig = config;
        m_renderState->hasSentConfig = true;
    } else if (reset) {
        m_renderState->hasSentConfig = false;
    }

    const quint64 requestId = ++m_renderState->nextRequestId;
    CScanRenderer *renderer = m_renderState->renderer;
    const bool allowOverflow = reset;
    QMetaObject::invokeMethod(
        renderer,
        [renderer, config, updates, reset, allowOverflow, requestId] {
            renderer->submit(config, updates, reset, allowOverflow, requestId);
        },
        Qt::QueuedConnection);
}

void CScanWidget::acceptRenderedImages(quint64 requestId, const QImage &image,
                                       int gate, qint64 renderUs,
                                       int fullBuilds)
{
    if (!m_renderState || requestId < m_renderState->acceptedRequestId)
        return;
    m_renderState->acceptedRequestId = requestId;
    m_renderState->image = image;
    m_renderState->renderedGate = gate;
    if (gate == m_imagingGate)
        m_raster = image;
    m_lastRasterBuildUs = renderUs;
    m_rasterBuildCount += quint64(qMax(0, fullBuilds));
    if (isVisible() && gate == m_imagingGate)
        update();
}

void CScanWidget::setImagingGate(int gateIndex, bool enabled,
                                 double thresholdPercent)
{
    const int boundedGate = qBound(0, gateIndex, 3);
    const double boundedThreshold = qBound(0.0, thresholdPercent, 100.0);
    if (m_imagingGate == boundedGate
        && m_imagingGateEnabled == enabled
        && qFuzzyCompare(m_imagingGateThreshold + 1.0,
                         boundedThreshold + 1.0)) {
        return;
    }
    m_imagingGate = boundedGate;
    m_imagingGateEnabled = enabled;
    m_imagingGateThreshold = boundedThreshold;
    scheduleRenderFlush();
    update();
}

void CScanWidget::setCompactOverview(bool compact)
{
    if (m_compactOverview == compact)
        return;
    m_compactOverview = compact;
    setMinimumSize(compact ? QSize(320, 90) : QSize(480, 300));
    setMaximumHeight(compact ? 140 : QWIDGETSIZE_MAX);
    setSizePolicy(QSizePolicy::Expanding,
                  compact ? QSizePolicy::Fixed : QSizePolicy::Expanding);
    updateGeometry();
    update();
}

void CScanWidget::setEncoderPrecision(int countsPerCellA, int countsPerCellB)
{
    countsPerCellA = qMax(1, countsPerCellA);
    countsPerCellB = qMax(1, countsPerCellB);
    if (m_encoderPrecisionA == countsPerCellA
        && m_encoderPrecisionB == countsPerCellB) {
        return;
    }
    m_encoderPrecisionA = countsPerCellA;
    m_encoderPrecisionB = countsPerCellB;
    clear();
}

void CScanWidget::setMmPerCount(double mmPerCountA, double mmPerCountB)
{
    mmPerCountA = qMax(0.0, mmPerCountA);
    mmPerCountB = qMax(0.0, mmPerCountB);
    if (qFuzzyCompare(m_mmPerCountA + 1.0, mmPerCountA + 1.0)
        && qFuzzyCompare(m_mmPerCountB + 1.0, mmPerCountB + 1.0)) {
        return;
    }
    m_mmPerCountA = mmPerCountA;
    m_mmPerCountB = mmPerCountB;
    update();
}

void CScanWidget::appendFrame(const DecodedFrame &frame, double scale,
                              int sourceBeam)
{
    if (appendFrameInternal(frame, scale, sourceBeam, 0xF) && isVisible())
        update();
}

bool CScanWidget::appendFrameDeferred(const DecodedFrame &frame, double scale,
                                      int sourceBeam, int gateMask)
{
    return appendFrameInternal(frame, scale, sourceBeam, gateMask);
}

void CScanWidget::appendFrames(const QVector<DecodedFrame> &frames,
                               double scale, int sourceBeam)
{
    bool changed = false;
    for (const DecodedFrame &frame : frames)
        changed = appendFrameInternal(frame, scale, sourceBeam, 0xF) || changed;
    if (changed && isVisible())
        update();
}

bool CScanWidget::appendFrameInternal(const DecodedFrame &frame, double scale,
                                      int sourceBeam, int gateMask)
{
    if (frame.beams.isEmpty() && frame.measurements.isEmpty())
        return false;

    m_currentEncoderA = frame.tail.encoder[0];
    m_currentEncoderB = frame.tail.encoder[1];
    if (!m_hasOrigin) {
        m_originEncoderA = m_currentEncoderA;
        m_originEncoderB = m_currentEncoderB;
        m_hasOrigin = true;
    }

    auto cellForDelta = [](qint64 delta, int precision, bool *ok) {
        const qint64 cell = delta >= 0
                               ? delta / precision
                               : -((-delta + precision - 1) / precision);
        if (cell < std::numeric_limits<int>::min()
            || cell > std::numeric_limits<int>::max()) {
            *ok = false;
            return 0;
        }
        return int(cell);
    };
    bool validCell = true;
    const int x = cellForDelta(m_currentEncoderA - m_originEncoderA,
                               m_encoderPrecisionA, &validCell);
    const int y = cellForDelta(m_currentEncoderB - m_originEncoderB,
                               m_encoderPrecisionB, &validCell);
    if (!validCell)
        return false;

    const int beamIndex = frame.selectedSourceBeam >= 0
                              ? 0
                              : qBound(0, sourceBeam,
                                       qMax(frame.beams.size(),
                                            frame.measurements.size()) - 1);
    int amplitudes[4] = {0, 0, 0, 0};
    if (beamIndex >= 0 && beamIndex < frame.measurements.size()) {
        const BeamMeasurement &measurement = frame.measurements[beamIndex];
        amplitudes[0] = int(measurement.amplitudeA);
        amplitudes[1] = int(measurement.amplitudeB);
        amplitudes[2] = int(measurement.amplitudeC);
        amplitudes[3] = int(measurement.amplitudeI);
    }
    // C 扫必须严格使用 SDK 给出的各闸门测量幅值。不能在 Gate A 为 0 时
    // 从整条 A 扫重新找峰值，否则会越过 Gate A 的范围和阈值产生伪成像。
    const double nextAmplitudeScale = qMax(1.0, scale);
    const bool amplitudeScaleChanged =
        !qFuzzyCompare(m_amplitudeScale + 1.0, nextAmplitudeScale + 1.0);
    m_amplitudeScale = nextAmplitudeScale;
    const QPoint cell(x, y);
    bool hadAnyCell = false;
    for (const auto &gateCells : m_gateCells)
        hadAnyCell = hadAnyCell || !gateCells.isEmpty();
    bool changed = false;
    for (int gate = 0; gate < 4; ++gate) {
        if ((gateMask & (1 << gate)) == 0)
            continue;
        const quint32 amplitude = quint32(qMax(0, amplitudes[gate]));
        auto &cells = m_gateCells[gate];
        const auto existing = cells.constFind(cell);
        if (existing != cells.constEnd() && *existing >= amplitude)
            continue;
        // Each gate keeps the same path independently so switching the dropdown
        // does not discard already acquired C-scan data.
        if (existing == cells.constEnd() && cells.size() >= 262144)
            continue;
        cells.insert(cell, amplitude);
        if (m_renderState->renderThread) {
            m_renderState->dirtyCells[gate].insert(cell);
        } else {
            // There is no worker yet (the page has never been shown). A full
            // synchronization on first display is cheaper than retaining a
            // second dirty set for every acquired cell.
            m_renderState->pendingFullCellSync = true;
        }
        changed = true;
    }
    if (!changed) {
        if (amplitudeScaleChanged)
            scheduleRenderFlush();
        return amplitudeScaleChanged;
    }
    if (!hadAnyCell) {
        m_minX = m_maxX = x;
        m_minY = m_maxY = y;
    } else {
        m_minX = qMin(m_minX, x);
        m_maxX = qMax(m_maxX, x);
        m_minY = qMin(m_minY, y);
        m_maxY = qMax(m_maxY, y);
    }
    ++m_appendCount;
    scheduleRenderFlush();
    return true;
}

void CScanWidget::clear()
{
    for (auto &cells : m_gateCells)
        cells.clear();
    m_originEncoderA = 0;
    m_originEncoderB = 0;
    m_currentEncoderA = 0;
    m_currentEncoderB = 0;
    m_hasOrigin = false;
    m_minX = m_maxX = 0;
    m_minY = m_maxY = 0;
    m_raster = QImage();
    if (m_renderState) {
        for (auto &dirty : m_renderState->dirtyCells)
            dirty.clear();
        m_renderState->pendingFullCellSync = true;
        m_renderState->image = QImage();
        m_renderState->renderedGate = -1;
        m_renderState->hasLastConfig = false;
        m_renderState->hasSentConfig = false;
    }
    m_appendCount = 0;
    m_paintCount = 0;
    m_rasterBuildCount = 0;
    m_visibleCellCount = 0;
    m_lastRasterPaintUs = 0;
    m_lastRasterBuildUs = 0;
    m_rasterTelemetryClock.restart();
    scheduleRenderFlush();
    update();
}

void CScanWidget::saveTo(QDataStream &out) const
{
    out << qint32(m_encoderPrecisionA) << qint32(m_encoderPrecisionB)
        << m_mmPerCountA << m_mmPerCountB << qint32(m_imagingGate)
        << bool(m_imagingGateEnabled) << m_imagingGateThreshold
        << m_amplitudeScale
        << qint64(m_originEncoderA) << qint64(m_originEncoderB)
        << qint64(m_currentEncoderA) << qint64(m_currentEncoderB)
        << bool(m_hasOrigin) << qint32(m_minX) << qint32(m_maxX)
        << qint32(m_minY) << qint32(m_maxY);
    for (int gate = 0; gate < 4; ++gate) {
        const QHash<QPoint, quint32> &cells = m_gateCells.at(gate);
        out << quint32(cells.size());
        for (auto it = cells.constBegin(); it != cells.constEnd(); ++it) {
            out << qint32(it.key().x()) << qint32(it.key().y())
                << quint32(it.value());
        }
    }
}

bool CScanWidget::loadFrom(QDataStream &in, bool dualAxisCalibration)
{
    qint32 encoderPrecisionA = 10, encoderPrecisionB = 10, imagingGate = 0;
    qint32 minX = 0, maxX = 0, minY = 0, maxY = 0;
    double mmPerCountA = 0.0, mmPerCountB = 0.0, threshold = 0.0;
    double amplitudeScale = 4096.0;
    qint64 originA = 0, originB = 0, currentA = 0, currentB = 0;
    bool gateEnabled = true, hasOrigin = false;
    if (dualAxisCalibration) {
        in >> encoderPrecisionA >> encoderPrecisionB >> mmPerCountA >> mmPerCountB;
    } else {
        in >> encoderPrecisionA >> mmPerCountA;
        encoderPrecisionB = encoderPrecisionA;
        mmPerCountB = mmPerCountA;
    }
    in >> imagingGate >> gateEnabled
       >> threshold >> amplitudeScale >> originA >> originB >> currentA
       >> currentB >> hasOrigin >> minX >> maxX >> minY >> maxY;
    if (in.status() != QDataStream::Ok || encoderPrecisionA <= 0
        || encoderPrecisionB <= 0
        || !qIsFinite(mmPerCountA) || mmPerCountA < 0.0
        || !qIsFinite(mmPerCountB) || mmPerCountB < 0.0
        || imagingGate < 0 || imagingGate > 3
        || !qIsFinite(threshold) || !qIsFinite(amplitudeScale)
        || amplitudeScale <= 0.0 || minX > maxX || minY > maxY) {
        return false;
    }

    m_gateCells = QVector<QHash<QPoint, quint32>>(4);
    quint64 totalCells = 0;
    for (int gate = 0; gate < 4; ++gate) {
        quint32 count = 0;
        in >> count;
        totalCells += count;
        if (in.status() != QDataStream::Ok || totalCells > 1048576
            || (in.device()
                && qint64(count) * 12 > in.device()->bytesAvailable())) {
            return false;
        }
        QHash<QPoint, quint32> &cells = m_gateCells[gate];
        cells.reserve(int(count));
        for (quint32 i = 0; i < count; ++i) {
            qint32 x = 0, y = 0;
            quint32 amp = 0;
            in >> x >> y >> amp;
            cells.insert(QPoint(int(x), int(y)), amp);
        }
        if (in.status() != QDataStream::Ok)
            return false;
    }

    m_encoderPrecisionA = qMax(1, int(encoderPrecisionA));
    m_encoderPrecisionB = qMax(1, int(encoderPrecisionB));
    m_mmPerCountA = qMax(0.0, mmPerCountA);
    m_mmPerCountB = qMax(0.0, mmPerCountB);
    m_imagingGate = qBound(0, int(imagingGate), 3);
    m_imagingGateEnabled = gateEnabled;
    m_imagingGateThreshold = threshold;
    m_amplitudeScale = amplitudeScale;
    m_originEncoderA = originA;
    m_originEncoderB = originB;
    m_currentEncoderA = currentA;
    m_currentEncoderB = currentB;
    m_hasOrigin = hasOrigin;
    m_minX = minX;
    m_maxX = maxX;
    m_minY = minY;
    m_maxY = maxY;
    m_raster = QImage();
    if (m_renderState) {
        for (auto &dirty : m_renderState->dirtyCells)
            dirty.clear();
        m_renderState->pendingFullCellSync = true;
        m_renderState->image = QImage();
        m_renderState->renderedGate = -1;
        m_renderState->hasLastConfig = false;
        m_renderState->hasSentConfig = false;
    }
    m_appendCount = 0;
    m_paintCount = 0;
    m_rasterBuildCount = 0;
    m_visibleCellCount = 0;
    m_lastRasterPaintUs = 0;
    m_lastRasterBuildUs = 0;
    m_rasterTelemetryClock.restart();
    scheduleRenderFlush();
    update();
    return true;
}

void CScanWidget::showEvent(QShowEvent *event)
{
    QWidget::showEvent(event);
    scheduleRenderFlush();
}

void CScanWidget::hideEvent(QHideEvent *event)
{
    QWidget::hideEvent(event);
    // Drop back to the bounded model-sync rate immediately, or stop without
    // creating a worker when this page has never been visible.
    scheduleRenderFlush();
}

void CScanWidget::paintEvent(QPaintEvent *)
{
    QElapsedTimer paintClock;
    paintClock.start();
    ++m_paintCount;
    const auto finishPaint = [this, &paintClock] {
        m_lastRasterPaintUs = paintClock.nsecsElapsed() / 1000;
        if (!m_rasterTelemetryClock.isValid()
            || m_rasterTelemetryClock.elapsed() < 1000)
            return;
        m_rasterTelemetryClock.restart();
        qInfo().noquote()
            << QStringLiteral("SCAN_RENDER_TELEMETRY appends=%1 paints=%2 "
                              "builds=%3 visibleCells=%4 buildUs=%5 paintUs=%6")
                   .arg(m_appendCount)
                   .arg(m_paintCount)
                   .arg(m_rasterBuildCount)
                   .arg(m_visibleCellCount)
                   .arg(m_lastRasterBuildUs)
                   .arg(m_lastRasterPaintUs);
    };

    QPainter p(this);
    p.fillRect(rect(), Qt::white);
    if (!m_imagingGateEnabled) {
        p.setPen(QColor("#b42318"));
        p.drawText(rect(), Qt::AlignCenter,
                   QStringLiteral("当前成像闸门未启用"));
        finishPaint();
        return;
    }
    const QHash<QPoint, quint32> &cells = m_gateCells[m_imagingGate];
    if (cells.isEmpty()) {
        p.setPen(QColor("#667788"));
        p.drawText(rect(), Qt::AlignCenter,
                   QStringLiteral("启动 C 扫后，编码器 A/B 的位置将生成平面路径图"));
        finishPaint();
        return;
    }

    const CScanViewGeometry geometry = cScanViewGeometry(
        rect(), m_minX, m_maxX, m_minY, m_maxY, m_compactOverview);
    const CScanRenderConfig config = makeCScanRenderConfig(
        rect(), m_minX, m_maxX, m_minY, m_maxY, m_imagingGate,
        m_imagingGateEnabled, !cells.isEmpty(), m_amplitudeScale,
        m_imagingGateThreshold, m_compactOverview);
    if (m_renderState) {
        m_renderState->lastConfig = config;
        m_renderState->hasLastConfig = true;
        if (!m_renderState->hasSentConfig
            || !sameCScanRenderConfig(m_renderState->sentConfig, config)) {
            scheduleRenderFlush();
        }
    }

    m_visibleCellCount = cells.size();
    QImage image;
    if (m_renderState && m_renderState->renderedGate == m_imagingGate)
        image = m_renderState->image;
    if (!image.isNull()) {
        p.drawImage(geometry.target, image);
    } else {
        p.setPen(QColor("#667788"));
        p.drawText(rect(), Qt::AlignCenter,
                   QStringLiteral("C 扫图像正在后台生成…"));
    }

    p.setPen(QPen(QColor("#22313f"), 1.2));
    p.drawRect(geometry.target);
    p.setPen(QColor("#52606d"));
    const double spanX = qMax(1, geometry.viewMaxX - geometry.viewMinX);
    const double spanY = qMax(1, geometry.viewMaxY - geometry.viewMinY);
    for (int i = 0; i <= 4; ++i) {
        const qreal x = geometry.target.left()
                        + geometry.target.width() * i / 4.0;
        const qreal y = geometry.target.top()
                        + geometry.target.height() * i / 4.0;
        const qint64 countA = qRound64(
            (geometry.viewMinX + spanX * i / 4.0) * m_encoderPrecisionA);
        const qint64 countB = geometry.flatY
            ? qint64(m_minY) * m_encoderPrecisionB
            : qRound64((geometry.viewMaxY - spanY * i / 4.0)
                       * m_encoderPrecisionB);
        const double mmA = double(countA) * m_mmPerCountA;
        const double mmB = double(countB) * m_mmPerCountB;
        p.drawText(QRectF(x - 55, geometry.target.bottom() + 7, 110, 20),
                   Qt::AlignHCenter | Qt::AlignTop,
                   QString::number(mmA, 'f', 1));
        if (!geometry.flatY || i == 2) {
            p.drawText(QRectF(2, y - 10, 74, 20),
                       Qt::AlignRight | Qt::AlignVCenter,
                       QString::number(mmB, 'f', 1));
        }
    }
    p.drawText(QRectF(geometry.target.left(), 5,
                      geometry.target.width(), 28),
               Qt::AlignHCenter | Qt::AlignVCenter,
               QStringLiteral("路径总览　原点 A/B：%1/%2　当前 A/B：%3/%4　精度：%5/%6 计数/格（%7/%8 mm/格）")
                   .arg(m_originEncoderA).arg(m_originEncoderB)
                   .arg(m_currentEncoderA).arg(m_currentEncoderB)
                   .arg(m_encoderPrecisionA).arg(m_encoderPrecisionB)
                   .arg(double(m_encoderPrecisionA) * m_mmPerCountA, 0, 'f', 2)
                   .arg(double(m_encoderPrecisionB) * m_mmPerCountB, 0, 'f', 2));
    p.drawText(QRectF(2, geometry.target.top() - 4, 76, 22),
               Qt::AlignRight | Qt::AlignVCenter,
               QStringLiteral("B（mm）"));
    p.drawText(QRectF(geometry.target.left(), geometry.target.bottom() + 34,
                      geometry.target.width(), 20),
               Qt::AlignHCenter | Qt::AlignVCenter,
               QStringLiteral("A（mm）"));
    finishPaint();
}

void CScanWidget::mousePressEvent(QMouseEvent *event)
{
    if (event->button() != Qt::LeftButton || !m_imagingGateEnabled
        || m_gateCells[m_imagingGate].isEmpty()) {
        QWidget::mousePressEvent(event);
        return;
    }
    const CScanViewGeometry geometry = cScanViewGeometry(
        rect(), m_minX, m_maxX, m_minY, m_maxY, m_compactOverview);
    if (!geometry.target.contains(event->position())) {
        QWidget::mousePressEvent(event);
        return;
    }
    const double xRatio = qBound(
        0.0, (event->position().x() - geometry.target.left())
                 / qMax<qreal>(1.0, geometry.target.width()), 1.0);
    const double yRatio = qBound(
        0.0, (event->position().y() - geometry.target.top())
                 / qMax<qreal>(1.0, geometry.target.height()), 1.0);
    const double spanX = qMax(1, geometry.viewMaxX - geometry.viewMinX);
    const double spanY = qMax(1, geometry.viewMaxY - geometry.viewMinY);
    const int x = qRound(geometry.viewMinX + xRatio * spanX);
    const int y = geometry.flatY
        ? m_minY
        : qRound(geometry.viewMaxY - yRatio * spanY);
    if (m_gateCells[m_imagingGate].contains(QPoint(x, y)))
        emit cellClicked(x, y);
}

