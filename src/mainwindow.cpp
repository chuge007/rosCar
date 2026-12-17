#include "mainwindow.h"

#include "client.h"
#include "clamp_motor_controller.h"
#include "devicecontroller.h"
#include "framerecorder.h"
#include "framedecoderworker.h"
#include "frameplayer.h"
#include "parameterpanel.h"
#include "paramsliderfield.h"
#include "touchslider.h"
#include "parameterpresetstore.h"
#include "probeadjustmentpanel.h"
#include "remotecontrolserver.h"
#include "robotcontrolpanel.h"
#include "scanwidgets.h"
#include "scanwaveformcache.h"
#include "services/host_restart_client.h"
#include "services/host_update_client.h"
#include "services/remote_ultrasound_source.h"
#include "services/remote_workbench_session.h"
#include "services/ultrasound_parameter_service.h"
#include <QAction>
#include <QActionGroup>
#include <QAbstractSocket>
#include <QHostAddress>
#include <QNetworkInterface>
#include <QApplication>
#include <QClipboard>
#include <QCloseEvent>
#include <QComboBox>
#include <QCoreApplication>
#include <QDataStream>
#include <QDateTime>
#include <QDebug>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDesktopServices>
#include <QDir>
#include <QDockWidget>
#include <QFileDialog>
#include <QFile>
#include <QFileInfo>
#include <QFormLayout>
#include <QProgressDialog>
#include <QGroupBox>
#include <QGuiApplication>
#include <QHBoxLayout>
#include <QKeySequence>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QMetaObject>
#include <QProcess>
#include <QPushButton>
#include <QSaveFile>
#include <QSignalBlocker>
#include <QScreen>
#include <QScrollArea>
#include <QSet>
#include <QSettings>
#include <QSlider>
#include <QDoubleSpinBox>
#include <QSpinBox>
#include <QStackedWidget>
#include <QStandardPaths>
#include <QStatusBar>
#include <QTabWidget>
#include <QThread>
#include <QTemporaryFile>
#include <QTimer>
#include <QToolBar>
#include <QToolButton>
#include <QVBoxLayout>
#include <QUrl>
#include <QAbstractItemView>
#include <QColorDialog>
#include <QFrame>
#include <QHeaderView>
#include <QInputDialog>
#include <QJsonArray>
#include <QListWidget>
#include <QPainter>
#include <QPixmap>
#include <QTableWidget>
#include <QUuid>
#include <QtMath>
#include <algorithm>
#include <cmath>
#include <limits>

namespace {
QString readableBytes(qint64 bytes)
{
    static const char *units[] = {"B", "KB", "MB", "GB"};
    double value = qMax<qint64>(0, bytes);
    int unit = 0;
    while (value >= 1024.0 && unit < 3) {
        value /= 1024.0;
        ++unit;
    }
    return QStringLiteral("%1 %2").arg(value, 0, unit == 0 ? 'f' : 'f', unit == 0 ? 0 : 2)
        .arg(QString::fromLatin1(units[unit]));
}

constexpr quint32 kScanSessionMagic = 0x5041534E;
constexpr quint32 kScanSessionVersion = 4;

bool copyDeviceBytes(QIODevice &source, QIODevice &target, qint64 byteCount)
{
    QByteArray buffer;
    buffer.resize(1024 * 1024);
    qint64 remaining = byteCount;
    while (remaining > 0) {
        const qint64 chunk = qMin<qint64>(remaining, buffer.size());
        const qint64 read = source.read(buffer.data(), chunk);
        if (read != chunk || target.write(buffer.constData(), read) != read)
            return false;
        remaining -= read;
    }
    return true;
}

// 本机是否存在与远程目标同网段的 IPv4 地址。USB 网卡掉线后本机会直接掉出
// 小车所在的 192.168.66.x，此时“连不上”和“主机没开机”必须能区分开。
// 带 3 秒缓存：未连接时 updateStatus() 会被周期调用，枚举网卡不算便宜。
bool localSubnetReachable(const QString &remoteHost)
{
    static qint64 lastCheckMs = 0;
    static QString lastHost;
    static bool lastResult = false;
    const qint64 now = QDateTime::currentMSecsSinceEpoch();
    if (remoteHost == lastHost && now - lastCheckMs < 3000)
        return lastResult;
    const QHostAddress target(remoteHost);
    // 回环目标不需要同网段：127.0.0.1 永远“可达”，连不上只可能是本机
    // PA1664RobotHost 没启动。以前在这里直接回 false，换电脑首次运行时
    // 配置回落成 127.0.0.1，界面就误报“本机无同网段地址”，把人引到网卡排查。
    bool result = !target.isNull() && target.isLoopback();
    if (!target.isNull()) {
        const auto interfaces = QNetworkInterface::allInterfaces();
        for (const QNetworkInterface &iface : interfaces) {
            const auto flags = iface.flags();
            if (!(flags & QNetworkInterface::IsUp)
                || (flags & QNetworkInterface::IsLoopBack))
                continue;
            for (const QNetworkAddressEntry &entry : iface.addressEntries()) {
                const QHostAddress ip = entry.ip();
                if (ip.protocol() != QAbstractSocket::IPv4Protocol
                    || ip.isLoopback())
                    continue;
                if (entry.prefixLength() > 0
                    && target.isInSubnet(ip, entry.prefixLength())) {
                    result = true;
                    break;
                }
            }
            if (result) break;
        }
    }
    lastCheckMs = now;
    lastHost = remoteHost;
    lastResult = result;
    return result;
}

int waveformScore(const GroupScanFrame &item)
{
    if (item.frame.beams.isEmpty())
        return -1;
    int score = 0;
    for (qint16 sample : item.frame.beams.first())
        score = qMax(score, qAbs(int(sample)));
    return score;
}

struct CustomPaletteEntry
{
    QString name;
    QColor startColor;
    QColor endColor;
};

QVector<CustomPaletteEntry> loadCustomPalettes()
{
    QVector<CustomPaletteEntry> palettes;
    QSettings settings;
    const int count = settings.beginReadArray(QStringLiteral("palette/customPalettes"));
    for (int i = 0; i < count; ++i) {
        settings.setArrayIndex(i);
        CustomPaletteEntry entry;
        entry.name = settings.value(QStringLiteral("name")).toString().trimmed();
        entry.startColor = settings.value(QStringLiteral("startColor")).value<QColor>();
        entry.endColor = settings.value(QStringLiteral("endColor")).value<QColor>();
        if (!entry.name.isEmpty() && entry.startColor.isValid()
            && entry.endColor.isValid()) {
            palettes.append(entry);
        }
    }
    settings.endArray();
    return palettes;
}

void saveCustomPalettes(const QVector<CustomPaletteEntry> &palettes)
{
    QSettings settings;
    settings.remove(QStringLiteral("palette/customPalettes"));
    settings.beginWriteArray(QStringLiteral("palette/customPalettes"), palettes.size());
    for (int i = 0; i < palettes.size(); ++i) {
        settings.setArrayIndex(i);
        settings.setValue(QStringLiteral("name"), palettes.at(i).name);
        settings.setValue(QStringLiteral("startColor"), palettes.at(i).startColor);
        settings.setValue(QStringLiteral("endColor"), palettes.at(i).endColor);
    }
    settings.endArray();
    settings.sync();
}

QString nextCustomPaletteName(const QVector<CustomPaletteEntry> &palettes)
{
    int maximum = 0;
    const QString prefix = QStringLiteral("自定义色带");
    for (const CustomPaletteEntry &entry : palettes) {
        if (!entry.name.startsWith(prefix))
            continue;
        bool ok = false;
        const int number = entry.name.mid(prefix.size()).toInt(&ok);
        if (ok)
            maximum = qMax(maximum, number);
    }
    return prefix + QString::number(maximum + 1);
}

struct ThresholdPaletteScheme {
    QString id;
    QString name;
    double startValue = 0.0;
    double endValue = 100.0;
    double stepValue = 20.0;
    int paletteMode = BScanWidget::HeatPalette;
    QColor customStart;
    QColor customEnd;
    QVector<ScanPalette::ThresholdColorBand> bands;
};

QVector<ThresholdPaletteScheme> loadThresholdPaletteSchemes()
{
    QVector<ThresholdPaletteScheme> result;
    QSettings settings;
    const QByteArray stored = settings.value(
        QStringLiteral("palette/thresholdSchemes")).toByteArray();
    const QJsonArray array = QJsonDocument::fromJson(stored).array();
    for (const QJsonValue &value : array) {
        const QJsonObject object = value.toObject();
        ThresholdPaletteScheme scheme;
        scheme.id = object.value(QStringLiteral("id")).toString();
        scheme.name = object.value(QStringLiteral("name")).toString();
        scheme.startValue = object.value(QStringLiteral("start")).toDouble(0.0);
        scheme.endValue = object.value(QStringLiteral("end")).toDouble(100.0);
        scheme.stepValue = object.value(QStringLiteral("step")).toDouble(20.0);
        scheme.paletteMode = object.value(QStringLiteral("paletteMode")).toInt(
            BScanWidget::HeatPalette);
        scheme.customStart = QColor(object.value(QStringLiteral("customStart")).toString());
        scheme.customEnd = QColor(object.value(QStringLiteral("customEnd")).toString());
        for (const QJsonValue &bandValue : object.value(QStringLiteral("bands")).toArray()) {
            const QJsonObject bandObject = bandValue.toObject();
            ScanPalette::ThresholdColorBand band;
            band.lower = bandObject.value(QStringLiteral("lower")).toDouble();
            band.upper = bandObject.value(QStringLiteral("upper")).toDouble();
            band.color = QColor(bandObject.value(QStringLiteral("color")).toString());
            if (band.color.isValid() && band.upper > band.lower)
                scheme.bands.append(band);
        }
        if (!scheme.id.isEmpty() && !scheme.name.isEmpty() && !scheme.bands.isEmpty())
            result.append(scheme);
    }
    return result;
}

void saveThresholdPaletteSchemes(const QVector<ThresholdPaletteScheme> &schemes)
{
    QJsonArray array;
    for (const ThresholdPaletteScheme &scheme : schemes) {
        QJsonObject object;
        object.insert(QStringLiteral("id"), scheme.id);
        object.insert(QStringLiteral("name"), scheme.name);
        object.insert(QStringLiteral("start"), scheme.startValue);
        object.insert(QStringLiteral("end"), scheme.endValue);
        object.insert(QStringLiteral("step"), scheme.stepValue);
        object.insert(QStringLiteral("paletteMode"), scheme.paletteMode);
        object.insert(QStringLiteral("customStart"), scheme.customStart.name(QColor::HexArgb));
        object.insert(QStringLiteral("customEnd"), scheme.customEnd.name(QColor::HexArgb));
        QJsonArray bands;
        for (const ScanPalette::ThresholdColorBand &band : scheme.bands) {
            QJsonObject bandObject;
            bandObject.insert(QStringLiteral("lower"), band.lower);
            bandObject.insert(QStringLiteral("upper"), band.upper);
            bandObject.insert(QStringLiteral("color"), band.color.name(QColor::HexArgb));
            bands.append(bandObject);
        }
        object.insert(QStringLiteral("bands"), bands);
        array.append(object);
    }
    QSettings settings;
    settings.setValue(QStringLiteral("palette/thresholdSchemes"),
                      QJsonDocument(array).toJson(QJsonDocument::Compact));
}

QColor thresholdBandColorForBands(const QVector<ScanPalette::ThresholdColorBand> &bands,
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
    if (value < bands.first().lower)
        return bands.first().color;
    if (value > bands.last().upper)
        return bands.last().color;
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

QPixmap thresholdPreviewPixmap(const QVector<ScanPalette::ThresholdColorBand> &bands,
                               int valueMode, int width, int height)
{
    QPixmap pixmap(qMax(1, width), qMax(1, height));
    QPainter painter(&pixmap);
    const double span = valueMode == ScanPalette::AbsoluteThresholdValues ? 100.0 : 1.0;
    for (int x = 0; x < pixmap.width(); ++x) {
        const double value = double(x) / qMax(1, pixmap.width() - 1) * span;
        painter.setPen(thresholdBandColorForBands(bands, value));
        painter.drawLine(x, 0, x, pixmap.height());
    }
    return pixmap;
}

QColor paletteColorAt(int mode, const QColor &customStart,
                      const QColor &customEnd, double position)
{
    const double n = qBound(0.0, position, 1.0);
    if (mode == BScanWidget::GrayscalePalette) {
        const int gray = qRound(n * 255.0);
        return QColor(gray, gray, gray);
    }
    if (mode == BScanWidget::RfPalette) {
        const double signedValue = n * 2.0 - 1.0;
        const double magnitude = qAbs(signedValue);
        return signedValue < 0.0
            ? QColor::fromRgbF(1.0 - magnitude, 1.0 - magnitude, 1.0)
            : QColor::fromRgbF(1.0, 1.0 - magnitude, 1.0 - magnitude);
    }
    if (mode == BScanWidget::TofdPalette) {
        // 预览/自动生成按幅值 0..1 映射到正半轴（浅灰→白）。
        constexpr double zeroGray = 200.0;
        const int g = qBound(0, qRound(zeroGray + (255.0 - zeroGray) * n), 255);
        return QColor(g, g, g);
    }
    if (mode == BScanWidget::CustomPalette) {
        const QColor start = customStart.isValid() ? customStart : QColor(0, 8, 70);
        const QColor end = customEnd.isValid() ? customEnd : QColor(255, 255, 255);
        return QColor(qRound(start.red() + (end.red() - start.red()) * n),
                      qRound(start.green() + (end.green() - start.green()) * n),
                      qRound(start.blue() + (end.blue() - start.blue()) * n));
    }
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

QPixmap palettePreviewPixmap(int mode, const QColor &customStart,
                             const QColor &customEnd, double lowerPercent,
                             double upperPercent, double gamma,
                             int width, int height)
{
    QPixmap pixmap(qMax(1, width), qMax(1, height));
    QPainter painter(&pixmap);
    if (mode == BScanWidget::TofdPalette) {
        constexpr double zeroGray = 200.0;
        for (int x = 0; x < pixmap.width(); ++x) {
            const double signedValue = double(x) / qMax(1, pixmap.width() - 1) * 2.0 - 1.0;
            const double gray = signedValue < 0.0
                ? zeroGray * (1.0 + signedValue)
                : zeroGray + (255.0 - zeroGray) * signedValue;
            const int g = qBound(0, qRound(gray), 255);
            painter.setPen(QColor(g, g, g));
            painter.drawLine(x, 0, x, pixmap.height());
        }
        return pixmap;
    }
    const double lower = qBound(0.0, lowerPercent / 100.0, 0.99);
    const double upper = qBound(lower + 0.01, upperPercent / 100.0, 1.0);
    const double levelSpan = qMax(0.01, upper - lower);
    for (int x = 0; x < pixmap.width(); ++x) {
        double normalized = double(x) / qMax(1, pixmap.width() - 1);
        normalized = qBound(0.0, (normalized - lower) / levelSpan, 1.0);
        normalized = qPow(normalized, 1.0 / qBound(0.2, gamma, 3.0));
        painter.setPen(paletteColorAt(mode, customStart, customEnd, normalized));
        painter.drawLine(x, 0, x, pixmap.height());
    }
    return pixmap;
}

qint64 groupScanFrameBytes(const GroupScanFrame &item)
{
    qint64 bytes = qint64(sizeof(GroupScanFrame))
                   + qint64(item.frame.measurements.size())
                         * qint64(sizeof(BeamMeasurement));
    for (const QVector<qint16> &beam : item.frame.beams)
        bytes += qint64(beam.size()) * qint64(sizeof(qint16));
    if (!item.frame.eScanImage.isNull())
        bytes += qint64(item.frame.eScanImage.sizeInBytes());
    return qMax<qint64>(1, bytes);
}

GroupScanFrameKey scanBKey(int groupId, int column)
{
    GroupScanFrameKey key;
    key.groupId = groupId;
    key.mode = 0x2;
    key.column = column;
    return key;
}

GroupScanFrameKey scanCKey(int groupId, int gate, int x, int y)
{
    GroupScanFrameKey key;
    key.groupId = groupId;
    key.mode = 0x4;
    key.gate = gate;
    key.x = x;
    key.y = y;
    return key;
}
}

MainWindow::MainWindow(QWidget *parent)
    : MainWindow(nullptr, parent)
{
}

MainWindow::MainWindow(pa1664::remote::RemoteWorkbenchSession *remoteSession,
                       QWidget *parent)
    : QMainWindow(parent),
      m_remoteSession(remoteSession),
      m_remoteMode(remoteSession != nullptr)
{
    QString presetModeMessage;
    QString presetModeError;
    bool presetModeReady = true;
    if (m_remoteMode) {
        auto &parameterService =
            pa1664::remote::UltrasoundParameterService::instance();
        m_activePresetId = parameterService.currentPresetId();
    } else {
        presetModeReady = ParameterPresetStore::prepare(&presetModeMessage,
                                                         &presetModeError);
        m_activePresetId = ParameterPresetStore::currentPresetId();
        m_groupEncoderPrecision.insert(
            m_activePresetId,
            ParameterPresetStore::scanPrecisionMmPerCell(m_activePresetId));
    }
    if (!m_remoteMode)
        m_device = new DeviceController(this);
    m_recorderThread = new QThread(this);
    m_recorder = new FrameRecorder();
    m_recorder->moveToThread(m_recorderThread);
    connect(m_recorderThread, &QThread::finished,
            m_recorder, &QObject::deleteLater);
    m_recorderThread->start(QThread::LowPriority);
    m_player = new FramePlayer(this);
    if (m_remoteMode) {
        m_remoteUltrasound = new pa1664::remote::RemoteUltrasoundSource(this);
        m_remoteUltrasound->bindRemoteSession(m_remoteSession);
        pa1664::remote::UltrasoundParameterService::instance()
            .bindRemoteSession(m_remoteSession);
    }
    const QString defaultCacheDirectory =
        QDir(QCoreApplication::applicationDirPath()).filePath(QStringLiteral("scan_cache"));
    QSettings cacheSettings;
    QString cacheDirectory =
        cacheSettings.value(QStringLiteral("data/cacheDirectory"), defaultCacheDirectory)
            .toString().trimmed();
    if (cacheDirectory.isEmpty())
        cacheDirectory = defaultCacheDirectory;
    cacheDirectory = QDir::cleanPath(QFileInfo(cacheDirectory).absoluteFilePath());
    m_scanCachePath = QDir(cacheDirectory)
                          .filePath(QStringLiteral("latest_scan_ascan.bin"));
    buildUi();
    buildMenus();

    QSettings displaySettings;
    m_screenLayoutMode = static_cast<ScreenLayoutMode>(qBound(
        int(AutomaticScreenLayout),
        displaySettings.value(QStringLiteral("display/layoutMode"),
                              int(AutomaticScreenLayout)).toInt(),
        int(DualWindowLayout)));
    m_ultrasoundScreenName =
        displaySettings.value(QStringLiteral("display/ultrasoundScreen")).toString();

    connect(qGuiApp, &QGuiApplication::screenAdded, this, [this](QScreen *) {
        QTimer::singleShot(0, this, &MainWindow::applyScreenLayout);
    });
    connect(qGuiApp, &QGuiApplication::screenRemoved, this, [this](QScreen *) {
        QTimer::singleShot(0, this, &MainWindow::applyScreenLayout);
    });
    QTimer::singleShot(0, this, &MainWindow::applyScreenLayout);

    if (!presetModeReady)
        QTimer::singleShot(0, this, [this, presetModeError] {
            showMessage(QStringLiteral("参数预设模式初始化失败：%1").arg(presetModeError), true);
        });
    else if (!presetModeMessage.isEmpty())
        QTimer::singleShot(0, this, [this, presetModeMessage] {
            showMessage(presetModeMessage, false);
        });
    if (!m_remoteMode) {
        m_remoteControl = new RemoteControlServer(m_device, m_parameters, this, this);
        QString remoteControlError;
        if (!m_remoteControl->start(&remoteControlError)) {
            showMessage(QStringLiteral("远程控制服务启动失败：%1").arg(remoteControlError), true);
        }
    }
    m_auxUiClock.start();

    qRegisterMetaType<DecodedFrame>("DecodedFrame");
    qRegisterMetaType<DecodedFrameBatch>("DecodedFrameBatch");
    qRegisterMetaType<GroupScanFrameBatch>("GroupScanFrameBatch");
    qRegisterMetaType<QVector<GroupScanSettings>>("QVector<GroupScanSettings>");
    qRegisterMetaType<RawPacketBuffer>("RawPacketBuffer");

    m_scanUiTimer = new QTimer(this);
    m_scanUiTimer->setTimerType(Qt::CoarseTimer);
    // Display and raster refresh run at 20-30 FPS; draining at 33 FPS avoids
    // competing with the 60 Hz page animation while still hiding backlog.
    m_scanUiTimer->setInterval(30);
    connect(m_scanUiTimer, &QTimer::timeout,
            this, &MainWindow::drainPendingGroupScanBatches);
    m_scanUiTimer->start();
    m_scanUiTimerClock.start();
    m_scanUiTelemetryClock.start();

    m_waveformCacheThread = new QThread(this);
    m_waveformCache = new ScanWaveformCache(m_scanCachePath);
    m_waveformCache->moveToThread(m_waveformCacheThread);
    connect(m_waveformCacheThread, &QThread::started,
            m_waveformCache, &ScanWaveformCache::initialize);
    connect(m_waveformCacheThread, &QThread::finished,
            m_waveformCache, &QObject::deleteLater);
    connect(this, &MainWindow::bWaveformRequested,
            m_waveformCache, &ScanWaveformCache::requestBWaveform,
            Qt::QueuedConnection);
    connect(this, &MainWindow::cWaveformRequested,
            m_waveformCache, &ScanWaveformCache::requestCWaveform,
            Qt::QueuedConnection);
    connect(this, &MainWindow::waveformCacheReset,
            m_waveformCache, &ScanWaveformCache::resetAll,
            Qt::QueuedConnection);
    connect(this, &MainWindow::waveformCacheGroupReset,
            m_waveformCache, &ScanWaveformCache::resetGroupMode,
            Qt::QueuedConnection);
    connect(this, &MainWindow::waveformCacheStatisticsRequested,
            m_waveformCache, &ScanWaveformCache::requestStatistics,
            Qt::QueuedConnection);
    connect(this, &MainWindow::waveformCachingChanged,
            m_waveformCache, &ScanWaveformCache::setCachingEnabled,
            Qt::QueuedConnection);
    connect(m_waveformCache, &ScanWaveformCache::warning, this,
            [this](const QString &text) { showMessage(text, true); },
            Qt::QueuedConnection);
    connect(m_waveformCache, &ScanWaveformCache::waveformReady, this,
            [this](int groupId, QVector<qint16> samples, int amplitudeScale,
                   double rangeStart, double rangeEnd, double cursorRange,
                   const QString &sourceText) {
        if (groupId != currentGroupId())
            return;
        stopAcquisition();
        m_reviewingScanWaveform = true;
        m_aScan->setReviewCursor(cursorRange, std::isfinite(cursorRange));
        m_aScan->setWaveform(samples, PacketDecoder::amplitudeScale(amplitudeScale),
                             rangeStart, rangeEnd);
        showMessage(QStringLiteral("正在回看%1对应的 A 扫，采集已自动停止；需要实时波形时请点击右侧“开始采集”。")
                        .arg(sourceText), false);
    }, Qt::QueuedConnection);
    connect(m_waveformCache, &ScanWaveformCache::statisticsChanged, this,
            [this](const QString &path, bool enabled, qint64 bytes,
                   quint64 records, int bPoints, int cPoints,
                   const QString &groups, const QString &updatedAt) {
        if (m_cacheStatus) {
            if (!m_scanSessionActive) {
                m_cacheStatus->setText(QStringLiteral("● 缓存未启动"));
                m_cacheStatus->setStyleSheet(QStringLiteral("color:#77838f;font-weight:700"));
            } else if (m_scanCachingPaused) {
                m_cacheStatus->setText(QStringLiteral("● 缓存已暂停"));
                m_cacheStatus->setStyleSheet(QStringLiteral("color:#e68a00;font-weight:700"));
            } else if (enabled) {
                m_cacheStatus->setText(QStringLiteral("● 正在缓存"));
                m_cacheStatus->setStyleSheet(QStringLiteral("color:#0a9b55;font-weight:700"));
            } else {
                m_cacheStatus->setText(QStringLiteral("● 缓存不可用"));
                m_cacheStatus->setStyleSheet(QStringLiteral("color:#d94841;font-weight:700"));
            }
        }
        if (m_cachePathLabel) {
            m_cachePathLabel->setText(QDir::toNativeSeparators(path));
            m_cachePathLabel->setToolTip(QDir::toNativeSeparators(path));
        }
        if (m_cacheSizeLabel)
            m_cacheSizeLabel->setText(QStringLiteral("%1（%2 条波形记录）")
                                          .arg(readableBytes(bytes)).arg(records));
        if (m_cacheContentLabel)
            m_cacheContentLabel->setText(QStringLiteral("B 扫 %1 点，C 扫 %2 格\n%3")
                                             .arg(bPoints).arg(cPoints).arg(groups));
        if (m_cacheUpdatedLabel)
            m_cacheUpdatedLabel->setText(updatedAt);
    }, Qt::QueuedConnection);
    m_waveformCacheThread->start(QThread::LowPriority);

    if (!m_remoteMode) {
        m_decoderThread = new QThread(this);
        m_decoder = new FrameDecoderWorker(m_device);
        m_decoder->moveToThread(m_decoderThread);
        connect(m_decoderThread, &QThread::finished, m_decoder, &QObject::deleteLater);
        connect(m_decoderThread, &QThread::started,
                m_decoder, &FrameDecoderWorker::startPolling);
        connect(this, &MainWindow::decoderSettingsChanged,
                m_decoder, &FrameDecoderWorker::updateSettings,
                Qt::QueuedConnection);
        connect(this, &MainWindow::decoderRecordingChanged,
                m_decoder, &FrameDecoderWorker::setRecordingEnabled,
                Qt::QueuedConnection);
        connect(m_decoder, &FrameDecoderWorker::frameDecoded,
                this, &MainWindow::acceptDecodedFrame, Qt::QueuedConnection);
        connect(m_decoder, &FrameDecoderWorker::groupScanBatchDecoded,
                this, &MainWindow::enqueueGroupScanBatch, Qt::QueuedConnection);
        connect(m_decoder, &FrameDecoderWorker::groupScanBatchDecoded,
                m_waveformCache, &ScanWaveformCache::enqueueBatch,
                Qt::QueuedConnection);
        connect(m_decoder, &FrameDecoderWorker::decodeFailed, this,
                [this](const QString &error) {
                    statusBar()->showMessage(error, 2000);
                }, Qt::QueuedConnection);
        m_decoderThread->start(QThread::LowPriority);
        updateDecoderSettings();
        connect(m_decoder, &FrameDecoderWorker::recordingPacketReady,
                m_recorder, &FrameRecorder::append, Qt::DirectConnection);
        connect(m_device, &DeviceController::statusChanged, this, [this] {
            updateStatus();
            const bool decoderReady = m_device->captureReady()
                                      || m_device->capturing()
                                      || m_device->hardwareOnline();
            m_parameters->setEnabled(decoderReady);
            if (!decoderReady) {
                m_decoderSdkReady = false;
                updateDecoderSettings();
                return;
            }
            m_decoderSdkReady = true;
            if (!m_parameterPresetsLoaded) {
                m_parameterPresetsLoaded = true;
                m_parameters->refreshGroups();
            } else {
                updateDecoderSettings();
            }
        });
        connect(m_device, &DeviceController::message, this, &MainWindow::showMessage);
    } else {
        connect(m_remoteUltrasound, &pa1664::remote::RemoteUltrasoundSource::frameDecoded,
                this, &MainWindow::acceptDecodedFrame, Qt::QueuedConnection);
        connect(m_remoteUltrasound,
                &pa1664::remote::RemoteUltrasoundSource::groupScanBatchDecoded,
                this, &MainWindow::enqueueGroupScanBatch, Qt::QueuedConnection);
        connect(m_remoteUltrasound,
                &pa1664::remote::RemoteUltrasoundSource::groupScanBatchDecoded,
                m_waveformCache, &ScanWaveformCache::enqueueBatch,
                Qt::QueuedConnection);
        connect(m_remoteUltrasound,
                &pa1664::remote::RemoteUltrasoundSource::statusChanged,
                this, &MainWindow::applyRemoteStatus);
        connect(m_remoteUltrasound,
                &pa1664::remote::RemoteUltrasoundSource::message,
                this, &MainWindow::showMessage);
        connect(m_remoteUltrasound,
                &pa1664::remote::RemoteUltrasoundSource::readyChanged,
                this, [this](bool ready) {
                    if (!ready) {
                        m_parameterSnapshotReady = false;
                        m_decoderSdkReady = false;
                        m_parameters->setEnabled(false);
                        updateStatus();
                    }
                });
        connect(m_remoteUltrasound,
                &pa1664::remote::RemoteUltrasoundSource::decoderSettingsApplied,
                this, [] {});
        connect(m_remoteUltrasound,
                &pa1664::remote::RemoteUltrasoundSource::parametersInvalidated,
                this, [](const QJsonObject &event) {
                    // 本机发起 commit 后，响应里的 presetState 已带回完整
                    // configBase64，apply 响应也已带回每个变更字段的回读值；
                    // 再补一次全量快照只会让同一次修改把 84 个 getter 跑两遍。
                    if (event.value(QStringLiteral("reason")).toString() ==
                        QStringLiteral("parameters_committed"))
                        return;
                    pa1664::remote::UltrasoundParameterService::instance()
                        .requestSnapshot();
                });
        auto &parameterService =
            pa1664::remote::UltrasoundParameterService::instance();
        connect(&parameterService,
                &pa1664::remote::UltrasoundParameterService::parametersChanged,
                this, [this] {
                    if (m_remoteMode && m_parameterSnapshotReady)
                        m_parameters->reload();
                });
        connect(&parameterService,
                &pa1664::remote::UltrasoundParameterService::hardwareSnapshotReady,
                this, [this](const QJsonDocument &document) {
                    m_remoteHardwareConfig = document;
                    m_parameterSnapshotReady = true;
                    m_decoderSdkReady = true;
                    if (!m_parameterPresetsLoaded) {
                        m_parameterPresetsLoaded = true;
                        m_parameters->refreshGroups();
                    }
                    m_parameters->setEnabled(true);
                    m_parameters->reload();
                    updateDecoderSettings();
                    updateParametersForPlot();
                    updateStatus();
                });
        connect(&parameterService,
                &pa1664::remote::UltrasoundParameterService::message,
                this, &MainWindow::showMessage);
    }
    connect(m_parameters, &ParameterPanel::configurationChanged, this, &MainWindow::updateParametersForPlot);
    connect(m_parameters, &ParameterPanel::encoderCalibrationChanged,
            this, &MainWindow::updateEncoderCalibration);
    connect(m_parameters, &ParameterPanel::scanPrecisionChanged,
            this, [this](int presetId, double mmPerCell) {
        m_groupEncoderPrecision.insert(presetId, mmPerCell);
        if (!m_remoteMode || presetId != currentGroupId())
            return;
        const QSignalBlocker blocker(m_cPrecision);
        m_restoringGroupControls = true;
        m_cPrecision->setValue(mmPerCell);
        m_bScan->setEncoderPrecision(encoderCountsPerCellA(presetId));
        m_cScan->setEncoderPrecision(encoderCountsPerCellA(presetId),
                                     encoderCountsPerCellB(presetId));
        m_restoringGroupControls = false;
        emit waveformCacheGroupReset(presetId, 0x6);
        updateDecoderSettings();
    });
    connect(m_parameters, &ParameterPanel::groupChanged, this, [this] {
        m_activePresetId = m_parameters->currentPresetId();
        selectCurrentGroupViews();
        restoreCurrentGroupControls();
        updateParametersForPlot();
    });
    connect(m_parameters, &ParameterPanel::message, this, &MainWindow::showMessage);
    connect(m_parameters, &ParameterPanel::encoderDebugActiveChanged,
            this, [this](bool active) {
        if (active) {
            m_encoderDebugPausedScan = m_scanSessionActive && !m_scanCachingPaused;
            if (m_encoderDebugPausedScan)
                setScanCachingPaused(true);
        } else if (m_encoderDebugPausedScan) {
            m_encoderDebugPausedScan = false;
            setScanCachingPaused(false);
        }
    });
    connect(m_aScan, &AScanWidget::interactionHint, this,
            [this](const QString &text) { showMessage(text, false); });
    connect(m_parameters, &ParameterPanel::applyStarted, this, [this] {
        // 参数面板会把下发期间收到的输入补发一次，applyStarted/applyFinished
        // 因此可能成对出现多次。同一次停采窗口里只记录一次采集状态并只停一次，
        // 否则连续调参会反复启停采集，画面表现为卡住并带明显延时。
        if (m_applyTransactionActive)
            return;
        m_applyTransactionActive = true;
        if (m_remoteMode) {
            const QJsonObject device = m_remoteStatus.value(QStringLiteral("device")).toObject();
            // 采集开关和主机状态一起判断：刚点“开始采集”时主机状态还没回传，
            // 只看 capturing 会把这次采集判成未运行，随后不再恢复。
            const bool uiRequestsCapture = m_captureToggle && m_captureToggle->value() != 0;
            m_captureWasActiveBeforeApply =
                uiRequestsCapture ||
                device.value(QStringLiteral("capturing")).toBool() ||
                device.value(QStringLiteral("startPending")).toBool();
            showMessage(QStringLiteral("正在停止远程采集并应用参数修改…"), false);
            m_remoteUltrasound->stopAcquisition();
            return;
        }
        m_captureWasActiveBeforeApply =
            (m_captureToggle && m_captureToggle->value() != 0) ||
            m_device->capturing() || m_device->startPending();
        if (m_device->serviceConnected()) {
            showMessage(QStringLiteral("正在停止采集并应用参数修改…"), false);
            stopAcquisition();
        }
    });
    connect(m_parameters, &ParameterPanel::applyFinished, this,
            [this](bool, const QString &) {
        if (!m_applyTransactionActive)
            return;
        m_applyTransactionActive = false;
        // 失败或超时也必须恢复采集：写入被拒绝时让画面永久停在
        // “正在停止采集”，用户只能手动重启采集，这就是参数改完卡住的主因。
        const bool resume = m_captureWasActiveBeforeApply;
        m_captureWasActiveBeforeApply = false;
        if (m_remoteMode) {
            m_remoteUltrasound->refreshGeometry();
            updateDecoderSettings();
            if (resume) {
                // 参数写完不能立刻 start：SDK 正在重新映射 USB 端点，立即启动
                // 会撞上重配窗口，采集起不来又被断流看门狗判成故障（2.5 s
                // 无帧 → stop → 1.5 s 重试 → USB 恢复退避），画面就卡死。
                // 改为通知主机进入它自己的配置稳定期（停 → 800 ms → 自动启动）。
                QTimer::singleShot(0, this, [this] {
                    if (m_remoteUltrasound)
                        m_remoteUltrasound->requestParameterSettled(true);
                });
            }
            return;
        }
        refreshGeometry();
        if (m_device->serviceConnected()) {
            m_device->resumeAfterConfigurationChange(resume);
        }
    });
    connect(m_parameters, &ParameterPanel::presetSwitchFinished, this,
            [this](bool, const QString &) {
        // 切换预设同样会先发 applyStarted，这里一并结束该次停采窗口。
        m_applyTransactionActive = false;
        const bool resume = m_captureWasActiveBeforeApply;
        m_captureWasActiveBeforeApply = false;
        if (m_remoteMode) {
            m_remoteUltrasound->refreshGeometry();
            updateDecoderSettings();
            if (resume) {
                QTimer::singleShot(0, this, [this] {
                    if (m_remoteUltrasound) m_remoteUltrasound->startAcquisition();
                });
            }
            return;
        }
        refreshGeometry();
        updateDecoderSettings();
        if (m_device->serviceConnected())
            m_device->resumeAfterPresetChange(resume);
    });
    connect(m_recorder, &FrameRecorder::stateChanged, this, [this](bool recording, const QString &path) {
        emit decoderRecordingChanged(recording);
        m_record->setText(recording ? QStringLiteral("停止保存") : QStringLiteral("保存原始帧"));
        showMessage(recording ? QStringLiteral("正在保存：%1").arg(path)
                              : QStringLiteral("数据已保存：%1").arg(path), false);
        if (m_recordingPathLabel) {
            m_recordingPathLabel->setText(QDir::toNativeSeparators(path));
            m_recordingPathLabel->setToolTip(QDir::toNativeSeparators(path));
        }
    });
    connect(m_recorder, &FrameRecorder::error, this, [this](const QString &text) { showMessage(text, true); });
    connect(m_player, &FramePlayer::frameReady, this, &MainWindow::processPlaybackFrame);
    connect(m_player, &FramePlayer::positionChanged, this, [this](int current, int total) {
        statusBar()->showMessage(QStringLiteral("回放 %1 / %2").arg(current).arg(total));
    });
    connect(m_player, &FramePlayer::finished, this, [this] { showMessage(QStringLiteral("回放完成"), false); });

    setWindowTitle(QStringLiteral("PA-1664 超声检测工作台"));
    resize(1500, 900);
    setMinimumSize(960, 640);
    updateEncoderCalibration();
    updateStatus();
    // Group controls are populated after DeviceController reports its
    // configuration ready. Querying the vendor repository here used to race
    // its asynchronous Init/Connect sequence.
    // Do not cycle USB here.  At this point the vendor framework exists, but
    // Client::Connect() has not happened yet.  A simulated arrival in that
    // window is ignored by this SDK and leaves physical_device_id at -1.
    // DeviceController performs the one cold-start cycle only after the first
    // successful SDK connection.
    // In the supported workflow the application starts before USB is inserted.
    // Connect the local SDK service now so its hardware listener is active when
    // the BootLoader/Streamer arrival event occurs.
    if (m_remoteMode) {
        QTimer::singleShot(0, this, [this] {
            m_remoteUltrasound->requestStatus();
            showMessage(QStringLiteral("远程模式：正在等待小车主机四通道会话"), false);
        });
    } else {
        QTimer::singleShot(500, this, [this] {
            if (!m_device->serviceConnected())
                m_device->connectDevice(m_address->text().trimmed(), m_deviceId->value());
            m_device->start();
        });
    }
}

MainWindow::~MainWindow()
{
    if (m_scanUiTimer)
        m_scanUiTimer->stop();
    if (m_clampThread && m_clampThread->isRunning()) {
        if (m_clampController) {
            QMetaObject::invokeMethod(m_clampController, "disconnectDevice",
                                      Qt::BlockingQueuedConnection);
        }
        m_clampThread->quit();
        m_clampThread->wait();
    }
    m_clampController = nullptr;
    if (m_robotWindow) {
        m_robotWindow->hide();
        delete m_robotWindow;
        m_robotWindow = nullptr;
        m_robotPanel = nullptr;
    }
    if (m_remoteDesktopProcess && m_remoteDesktopProcess->state() != QProcess::NotRunning) {
        m_remoteDesktopProcess->terminate();
        if (!m_remoteDesktopProcess->waitForFinished(1500))
            m_remoteDesktopProcess->kill();
    }
    if (m_decoderThread) {
        m_decoderThread->quit();
        m_decoderThread->wait();
    }
    if (m_recorder && m_recorderThread && m_recorderThread->isRunning()) {
        QMetaObject::invokeMethod(m_recorder, "stop",
                                  Qt::BlockingQueuedConnection);
        m_recorderThread->quit();
        m_recorderThread->wait();
    }
    if (m_waveformCacheThread) {
        QMetaObject::invokeMethod(m_waveformCache, "close",
                                  Qt::BlockingQueuedConnection);
        m_waveformCacheThread->quit();
        m_waveformCacheThread->wait();
    }
    // 关闭软件即清掉本次扫描缓存文件，下次启动从空缓存开始。
    QFile::remove(m_scanCachePath);
}

void MainWindow::closeEvent(QCloseEvent *event)
{
    if (m_robotWindow)
        m_robotWindow->hide();

    QMainWindow::closeEvent(event);

    if (event->isAccepted())
        QTimer::singleShot(0, qApp, &QApplication::quit);
}

void MainWindow::buildUi()
{
    // 浅色主题：参考 TOFD 机器人系统的配色与控件样式。
    setStyleSheet(styleSheet() + QStringLiteral(R"(
        QMainWindow { background:#eef4f9; }
        #workspaceTabs::pane { border:1px solid #d7e2ee; background:white; border-radius:8px; }
        #workspaceTabs QTabBar::tab { min-width:126px; min-height:38px; padding:0 16px; color:#405874; font-weight:700; }
        #workspaceTabs QTabBar::tab:selected { background:#1677ff; color:white; border-radius:8px 8px 0 0; }
        #globalBar { background:white; border-bottom:1px solid #d7e2ee; padding:4px 10px; }
        #globalBar QLabel { color:#274967; font-size:13px; font-weight:600; padding:0 5px; }
        #scanCard, #mapCard { border:1px solid #d7e2ee; border-radius:8px; margin-top:12px; padding-top:10px; font-weight:600; }
        #mapTabs::pane { border:1px solid #d7e2ee; border-radius:6px; }
        #mapTabs QTabBar::tab { min-width:92px; min-height:30px; color:#405874; font-weight:600; padding:0 10px; }
        #mapTabs QTabBar::tab:selected { background:#1677ff; color:white; border-radius:6px 6px 0 0; }
        QPushButton { min-height:32px; border:1px solid #b9d5f2; border-radius:6px; background:#eef6ff; color:#1766b6; padding:0 12px; }
        QPushButton:hover { background:#dcecff; }
        QPushButton:checked { background:#1677ff; color:white; }
        #actionRail { spacing:8px; background:#eef4f9; border:0; padding:8px; }
        #actionRail QToolButton { width:66px; height:66px; border-radius:33px; border:1px solid #cbdbea; background:white; color:#123a68; font-size:15px; font-weight:700; }
        #actionRail QToolButton:hover { border:2px solid #1677ff; color:#1677ff; background:#f2f8ff; }
        #actionRail QToolButton:checked { background:#1677ff; color:white; }
        #actionRail QToolButton#startScanButton { background:#13ad58; color:white; border-color:#0f974c; }
        #actionRail QToolButton#startScanButton:disabled { background:#c9ced4; color:#8a939c; border-color:#c9ced4; }
        #actionRail QToolButton#stopScanButton { background:#d94141; color:white; border-color:#bd3030; }
        #actionRail QToolButton#stopScanButton:disabled { background:#c9ced4; color:#8a939c; border-color:#c9ced4; }
        #actionRail QToolButton:disabled { background:#c9ced4; color:#8a939c; border-color:#c9ced4; }
        #actionRail QToolButton#startCaptureButton { background:#1677ff; color:white; border-color:#0f63d5; font-size:13px; }
        #actionRail QToolButton#stopCaptureButton { background:#f59e0b; color:white; border-color:#d98600; font-size:13px; }
        #actionRail QToolButton#closeProgramButton { background:#fff4f4; color:#c73535; border-color:#e9aaaa; }
        #actionRail QToolButton#closeProgramButton:hover { background:#d94141; color:white; border-color:#bd3030; }
        #panelDock { background:white; border:1px solid #cddbe8; }
        #panelTitleBar { background:#f8fbff; border-bottom:1px solid #d7e2ee; }
        #panelTitleBar QLabel { color:#102b4e; font-size:17px; font-weight:700; }
        #collapsePanelButton { border:1px solid #d2dfeb; border-radius:17px; background:white; color:#194c85; font-size:20px; }
    )"));

    // ===== 顶部全局状态栏（连接 / 硬件 / 参数预设 / 编码器） =====
    auto *globalBar = new QToolBar(QStringLiteral("状态"), this);
    globalBar->setObjectName(QStringLiteral("globalBar"));
    globalBar->setMovable(false);
    globalBar->setFloatable(false);
    m_serviceStatus = new QLabel;
    m_hardwareStatus = new QLabel;
    m_groupStatus = new QLabel(QStringLiteral("参数预设 -- | 硬件组 0"));
    m_encoderStatus = new QLabel(QStringLiteral("编码器 A/B --"));
    globalBar->addWidget(m_serviceStatus);
    globalBar->addSeparator();
    globalBar->addWidget(m_hardwareStatus);
    globalBar->addSeparator();
    globalBar->addWidget(m_groupStatus);
    globalBar->addSeparator();
    globalBar->addWidget(m_encoderStatus);
    addToolBar(Qt::TopToolBarArea, globalBar);

    // ===== 超声检测页：左 A 扫卡片 + 右扫描图谱页签（E/B/C） =====
    auto *central = new QWidget;
    auto *outer = new QVBoxLayout(central);
    outer->setContentsMargins(10, 8, 10, 8);
    outer->setSpacing(8);
    auto *root = new QHBoxLayout;
    root->setSpacing(8);

    auto *aCard = new QGroupBox(QStringLiteral("A 扫波形"));
    aCard->setObjectName(QStringLiteral("scanCard"));
    auto *aLayout = new QVBoxLayout(aCard);
    aLayout->setContentsMargins(8, 6, 8, 8);
    aLayout->setSpacing(6);
    constexpr int scanHeaderHeight = 36;
    auto *aHeaderWidget = new QWidget;
    aHeaderWidget->setFixedHeight(scanHeaderHeight);
    auto *aHeader = new QHBoxLayout(aHeaderWidget);
    aHeader->setContentsMargins(0, 0, 0, 0);
    aHeader->addWidget(new QLabel(QStringLiteral("显示声束")));
    m_beam = new QSpinBox;
    m_beam->setRange(1, 1);
    m_beam->setMinimumHeight(30);
    auto *beamField = pa1664::ui::paramSliderField(m_beam);
    beamField->setMinimumWidth(150);
    aHeader->addWidget(beamField);
    m_measurements = new QLabel(QStringLiteral("峰值: --"));
    aHeader->addWidget(m_measurements, 1);
    aHeader->addWidget(new QLabel(QStringLiteral("采集")));
    m_captureToggle = new pa1664::ui::TouchSlider(Qt::Horizontal);
    m_captureToggle->setRange(0, 1);
    m_captureToggle->setFixedSize(64, 34);
    m_captureToggle->setToolTip(QStringLiteral("采集开关：右拨开始采集，左拨停止采集"));
    m_captureToggle->setStyleSheet(QStringLiteral(
        "QSlider::groove:horizontal { height:26px; border-radius:13px; background:#c0c4cc; }"
        "QSlider::sub-page:horizontal { border-radius:13px; background:#13ad58; }"
        "QSlider::handle:horizontal { width:24px; margin:1px 2px; border-radius:12px; background:white; }"));
    aHeader->addWidget(m_captureToggle);
    aLayout->addWidget(aHeaderWidget);
    m_aScan = new AScanWidget;
    aLayout->addWidget(m_aScan, 1);
    root->addWidget(aCard, 3);

    auto *mapCard = new QGroupBox(QStringLiteral("扫描图谱"));
    mapCard->setObjectName(QStringLiteral("mapCard"));
    auto *mapLayout = new QVBoxLayout(mapCard);
    mapLayout->setContentsMargins(8, 6, 8, 8);
    mapLayout->setSpacing(6);

    // E/B 扫视图用 QStackedWidget（无页签），切换由共享工具栏的 E/B 开关完成。
    m_mapTabs = new QStackedWidget;
    m_mapTabs->setObjectName(QStringLiteral("mapTabs"));
    m_eScan = new EScanWidget;
    m_mapTabs->addWidget(m_eScan);
    connect(m_aScan, &AScanWidget::depthHovered,
            this, &MainWindow::synchronizeDepthCursor);
    connect(m_eScan, &EScanWidget::depthHovered,
            this, &MainWindow::synchronizeDepthCursor);
    m_bScanStack = new QStackedWidget;
    m_bScan = ensureBScan(currentGroupId());
    auto *bPage = new QWidget;
    auto *bLayout = new QVBoxLayout(bPage);
    bLayout->setContentsMargins(0, 0, 0, 0);
    bLayout->setSpacing(0);

    // E/B 扫显示参数统一在「工具 → 调色盘」里设置，工具栏不再放配置入口。

    // 共享工具栏：E/B 视图切换 + 精度 + 复位视图（与 A 扫 header 同高，保证深度轴对齐）。
    auto *mapBarWidget = new QWidget;
    mapBarWidget->setFixedHeight(scanHeaderHeight);
    auto *mapBar = new QHBoxLayout(mapBarWidget);
    mapBar->setContentsMargins(0, 0, 0, 0);
    m_eViewButton = new QPushButton(QStringLiteral("E 扫"));
    m_eViewButton->setCheckable(true);
    m_bViewButton = new QPushButton(QStringLiteral("B 扫"));
    m_bViewButton->setCheckable(true);
    connect(m_eViewButton, &QPushButton::clicked, this, [this] { setScanView(0); });
    connect(m_bViewButton, &QPushButton::clicked, this, [this] { setScanView(1); });
    m_eViewButton->setChecked(true);
    mapBar->addWidget(new QLabel(QStringLiteral("精度")));
    m_cPrecision = new QDoubleSpinBox;
    // 精度是连续量，滑轨粗调 + 数值框精确输入。
    // 数值框允许到 100000（超出 10 的精度只能键盘输入），滑轨只映射 0.01~10：
    // 数值超过 10 时滑块停在最右端，避免整条刻度被 10 万压缩后 0~10 拖不动。
    m_cPrecision->setRange(0.01, 100000.0);
    m_cPrecision->setSingleStep(0.01);
    m_cPrecision->setDecimals(2);
    m_cPrecision->setValue(m_groupEncoderPrecision.value(currentGroupId(), 1.0));
    m_cPrecision->setSuffix(QStringLiteral(" mm/格"));
    m_cPrecision->setToolTip(QStringLiteral(
        "B 扫列和下方编码器路径的空间分辨率（毫米/格）。数值越小，空间采样越细。"));
    m_cPrecision->setMaximumWidth(120);
    auto *precisionField = pa1664::ui::paramSliderField(m_cPrecision);
    // 滑轨只覆盖常规精度段，大数值靠输入框直接敲。
    pa1664::ui::setParamSliderMaximum(m_cPrecision, 10.0);
    precisionField->setMinimumWidth(210);
    mapBar->addWidget(precisionField);
    mapBar->addWidget(m_bViewButton);
    mapBar->addWidget(m_eViewButton);
    mapBar->addStretch();
    auto *resetBView = new QPushButton(QStringLiteral("复位视图"));
    mapBar->addWidget(resetBView);
    auto *exportImageButton = new QPushButton(QStringLiteral("导出图片"));
    auto *exportImageMenu = new QMenu(exportImageButton);
    auto *exportChart = exportImageMenu->addAction(QStringLiteral("仅当前图谱"));
    auto *exportWithWaveform = exportImageMenu->addAction(QStringLiteral("当前图谱和 A 扫"));
    connect(exportChart, &QAction::triggered, this, [this] { exportScanImage(false); });
    connect(exportWithWaveform, &QAction::triggered, this, [this] { exportScanImage(true); });
    exportImageButton->setMenu(exportImageMenu);
    mapBar->addWidget(exportImageButton);

    m_eScan->setPaletteSettings(m_paletteMode, m_paletteLower,
                                m_paletteUpper, m_paletteGamma);
    applyPaletteSettings();
    bLayout->addWidget(m_bScanStack, 1);
    m_mapTabs->addWidget(bPage);
    m_bScan->setEncoderPrecision(encoderCountsPerCellA(currentGroupId()));
    mapLayout->addWidget(mapBarWidget);
    mapLayout->addWidget(m_mapTabs, 1);
    root->addWidget(mapCard, 7);

    // C 扫路径：横跨 A/B 扫底部的全宽横条，让 A/E/B 扫高度一致、深度轴对齐。
    outer->addLayout(root, 1);
    m_cScanStack = new QStackedWidget;
    m_cScanStack->setFixedHeight(80);
    m_cScan = ensureCScan(currentGroupId());
    m_cScan->setEncoderPrecision(encoderCountsPerCellA(currentGroupId()),
                                 encoderCountsPerCellB(currentGroupId()));
    outer->addWidget(m_cScanStack);

    m_workspace = new QTabWidget;
    m_workspace->setObjectName(QStringLiteral("workspaceTabs"));
    m_workspace->setDocumentMode(true);
    m_workspace->addTab(central, QStringLiteral("超声检测"));
    if (m_remoteMode) {
        // Remote mode owns no local clamp controller. All clamp commands are RPCs
        // executed by the robot-side host process.
        m_robotPanel = new RobotControlPanel(
            nullptr, m_remoteSession, nullptr);
    } else {
        m_clampThread = new QThread(this);
        m_clampThread->setObjectName(QStringLiteral("AuxMotorThread"));
        m_clampController = new crawling::ClampMotorController;
        m_clampController->moveToThread(m_clampThread);
        connect(m_clampThread, &QThread::finished,
                m_clampController, &QObject::deleteLater);
        m_clampThread->start(QThread::LowPriority);
        m_robotPanel = new RobotControlPanel(m_clampController, nullptr);
    }
    m_workspace->addTab(m_robotPanel, QStringLiteral("小车控制"));
    setCentralWidget(m_workspace);

    // ===== 右侧浮动面板（分区页：连接/状态/超声/数据） =====
    m_parameters = new ParameterPanel;
    m_parameters->setMinimumWidth(370);
    m_parameters->setEnabled(false);
    auto *probeAdjust = m_remoteMode
        ? new ProbeAdjustmentPanel(
              nullptr, m_remoteSession, nullptr)
        : new ProbeAdjustmentPanel(m_clampController, nullptr);

    m_panelPages = new QStackedWidget;

    auto *connectPage = new QWidget;
    auto *connectForm = new QFormLayout(connectPage);
    m_address = new QLineEdit(QStringLiteral("127.0.0.1"));
    m_address->setMaximumWidth(160);
    m_deviceId = new QSpinBox;
    m_deviceId->setRange(0, 63);
    m_connect = new QPushButton(QStringLiteral("连接 SDK"));
    auto *connectHint = new QLabel(QStringLiteral(
        "连接本机 SDK 服务后即可开始采集；采集命令会自动排队等待硬件就绪。"));
    connectHint->setWordWrap(true);
    connectHint->setStyleSheet(QStringLiteral("color:#52606d;padding:4px 0 8px 0"));
    connectForm->addRow(QStringLiteral("服务地址"), m_address);
    connectForm->addRow(QStringLiteral("设备 ID"), pa1664::ui::paramSliderField(m_deviceId));
    connectForm->addRow(m_connect);
    connectForm->addRow(connectHint);
    m_panelPages->addWidget(connectPage);

    auto *statusPage = new QWidget;
    auto *statusLayout = new QVBoxLayout(statusPage);
    auto *statusForm = new QFormLayout;
    m_statusCaptureDetail = new QLabel(QStringLiteral("--"));
    m_tailInfo = new QLabel(QStringLiteral("帧号 -- | 编码器 A/B -- | 时间戳 --"));
    m_tailInfo->setWordWrap(true);
    statusForm->addRow(QStringLiteral("采集状态"), m_statusCaptureDetail);
    statusForm->addRow(QStringLiteral("帧尾信息"), m_tailInfo);
    statusLayout->addLayout(statusForm);

    // 车体控制：从「小车控制」页整体迁来的滑块组（纠偏速度/分段/Kp/Kd/内侧轮
    // 最小比例），信号仍归属 RobotControlPanel，父窗口转移到「状态」页后照常生效。
    if (m_robotPanel && m_robotPanel->vehicleControlWidget()) {
        QWidget *vehicleControl = m_robotPanel->vehicleControlWidget();
        vehicleControl->setParent(statusPage);
        statusLayout->addWidget(vehicleControl);
    }

    // 车体状态：车体状态快照统一在此展示（数据经 vehicleStatusChanged 同步）。
    auto *vehicleGroup = new QGroupBox(QStringLiteral("车体状态"));
    auto *vehicleForm = new QFormLayout(vehicleGroup);
    const char *vehicleNames[] = {"运行状态", "状态说明", "适配器", "目标运动", "实际运动",
                                  "左轮", "右轮", "反馈看门狗", "双轮同步",
                                  "RIM302 IMU", "MV3DLP 激光", "USB 摄像头"};
    for (const char *name : vehicleNames) {
        auto *value = new QLabel(QStringLiteral("--"));
        value->setWordWrap(true);
        value->setTextInteractionFlags(Qt::TextSelectableByMouse);
        vehicleForm->addRow(QString::fromUtf8(name), value);
        m_vehicleMetrics.append(value);
    }
    statusLayout->addWidget(vehicleGroup);

    // 小车端程序卡死时，操作端不必再上小车手动重启：这一组按钮连的是主机
    // 独立线程上的运维端口（control + kAdminPortOffset），主机用它应答，
    // 不经过 Qt 事件循环，主线程被驱动/USB 调用堵死时仍然能把进程换掉。
    auto *restartGroup = new QGroupBox(QStringLiteral("小车端程序"));
    auto *restartLayout = new QVBoxLayout(restartGroup);
    auto *restartRow = new QHBoxLayout;
    m_restartHost = new QPushButton(QStringLiteral("重启小车端程序"));
    m_restartHost->setObjectName(QStringLiteral("restartHostButton"));
    m_restartHost->setToolTip(QStringLiteral(
        "向小车端主机发送重启指令：主机拉一个新进程接管，控制通道随后自动重连。"
        "小车端界面/数据无响应（主线程卡死）时同样可用。"));
    m_restartHost->setEnabled(m_remoteMode);
    // 远程更新：选 EncryptedPA1664RobotHost_Setup_vX.Y.Z.exe 上传到小车端，
    // 由主机静默覆盖安装并重启，不需要远程桌面登录小车。
    m_updateHost = new QPushButton(QStringLiteral("远程更新"));
    m_updateHost->setObjectName(QStringLiteral("updateHostButton"));
    m_updateHost->setToolTip(QStringLiteral(
        "选择小车端安装包（EncryptedPA1664RobotHost_Setup_v*.exe）上传到小车端主机：\n"
        "上传并校验后在车端静默覆盖安装、保留现场 config 配置，安装完成后自动重启主机并重连。"));
    m_updateHost->setEnabled(m_remoteMode);
    m_restartHostState = new QLabel(
        m_remoteMode ? QStringLiteral("等待指令")
                     : QStringLiteral("仅远程模式可用（本机模式没有小车端程序）"));
    m_restartHostState->setWordWrap(true);
    m_restartHostState->setTextInteractionFlags(Qt::TextSelectableByMouse);
    m_restartHostState->setStyleSheet(QStringLiteral("color:#52606d"));
    // 电机报错后不必重启主机：这一键按每台电机当前选择的通讯方式，
    // 用对应品牌的协议发清错指令。
    m_clearMotorAlarm = new QPushButton(QStringLiteral("清除电机错误"));
    m_clearMotorAlarm->setObjectName(QStringLiteral("clearMotorAlarmButton"));
    m_clearMotorAlarm->setToolTip(QStringLiteral(
        "按当前通讯方式，用对应电机品牌的协议发清错指令：\n"
        "· 驱动轮 MD-can / MD-rs485：0x76 系统复位，2.5 秒后补 0x77 释放抱闸\n"
        "· 前架电机 MWD-can：0x9B 清除电机错误标志\n"
        "· 前架电机 MWD-rs485：写 6006=0 停机\n"
        "· 前架电机 ZDT-can：0x0E 解除堵转保护\n"
        "· 前架电机 TT-CANopen：0x6040=0x0080 故障复位\n"
        "远程模式下由小车端主机执行，本机模式直接下本机总线。\n"
        "清错后底盘回到未使能状态，重新点「使能」时会先松抱闸并等待确认。"));
    m_motorAlarmState = new QLabel(QStringLiteral("等待指令"));
    m_motorAlarmState->setWordWrap(true);
    m_motorAlarmState->setTextInteractionFlags(Qt::TextSelectableByMouse);
    m_motorAlarmState->setStyleSheet(QStringLiteral("color:#52606d"));
    restartRow->addWidget(m_restartHost);
    restartRow->addWidget(m_updateHost);
    restartRow->addWidget(m_clearMotorAlarm);
    restartRow->addStretch();
    restartLayout->addLayout(restartRow);
    restartLayout->addWidget(m_restartHostState);
    restartLayout->addWidget(m_motorAlarmState);
    connect(m_restartHost, &QPushButton::clicked, this,
            &MainWindow::restartRobotHost);
    connect(m_updateHost, &QPushButton::clicked, this,
            &MainWindow::updateRobotHost);
    connect(m_clearMotorAlarm, &QPushButton::clicked, this,
            &MainWindow::clearMotorAlarms);
    statusLayout->addWidget(restartGroup);

    statusLayout->addStretch();

    // 状态页内容放入滚动区：加宽后超出高度可滚动查看。
    auto *statusScroll = new QScrollArea;
    statusScroll->setWidgetResizable(true);
    statusScroll->setFrameShape(QFrame::NoFrame);
    statusScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    statusScroll->setWidget(statusPage);
    m_panelPages->addWidget(statusScroll);

    auto *paramPage = new QWidget;
    auto *paramLayout = new QVBoxLayout(paramPage);
    paramLayout->setContentsMargins(0, 0, 0, 0);
    auto *paramTabs = new QTabWidget;
    paramTabs->setDocumentMode(true);
    paramTabs->addTab(m_parameters, QStringLiteral("超声设置"));
    paramTabs->addTab(probeAdjust, QStringLiteral("探头调节"));
    paramLayout->addWidget(paramTabs);
    m_panelPages->addWidget(paramPage);

    auto *dataPage = new QWidget;
    auto *dataLayout = new QVBoxLayout(dataPage);

    auto *cacheGroup = new QGroupBox(QStringLiteral("扫描点 A 扫缓存（随“启动/停止”控制）"));
    auto *cacheLayout = new QVBoxLayout(cacheGroup);
    auto *cacheForm = new QFormLayout;
    m_cacheStatus = new QLabel(QStringLiteral("● 正在初始化"));
    m_cacheStatus->setStyleSheet(QStringLiteral("color:#66788a;font-weight:700"));
    m_cachePathLabel = new QLabel(QDir::toNativeSeparators(m_scanCachePath));
    m_cachePathLabel->setWordWrap(true);
    m_cachePathLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
    m_cacheSizeLabel = new QLabel(QStringLiteral("0 B"));
    m_cacheContentLabel = new QLabel(QStringLiteral("尚未缓存扫描点"));
    m_cacheContentLabel->setWordWrap(true);
    m_cacheUpdatedLabel = new QLabel(QStringLiteral("--"));
    cacheForm->addRow(QStringLiteral("状态"), m_cacheStatus);
    cacheForm->addRow(QStringLiteral("文件"), m_cachePathLabel);
    cacheForm->addRow(QStringLiteral("大小"), m_cacheSizeLabel);
    cacheForm->addRow(QStringLiteral("内容"), m_cacheContentLabel);
    cacheForm->addRow(QStringLiteral("更新时间"), m_cacheUpdatedLabel);
    cacheLayout->addLayout(cacheForm);

    auto *cacheActions = new QHBoxLayout;
    auto *changeCacheFolder = new QPushButton(QStringLiteral("修改缓存目录…"));
    changeCacheFolder->setToolTip(QStringLiteral("选择扫描缓存文件保存的文件夹；扫描运行时不可修改"));
    auto *openCacheFolder = new QPushButton(QStringLiteral("打开缓存目录"));
    auto *copyCachePath = new QPushButton(QStringLiteral("复制文件路径"));
    auto *refreshCache = new QPushButton(QStringLiteral("刷新统计"));
    cacheActions->addWidget(openCacheFolder);
    cacheActions->addWidget(copyCachePath);
    cacheActions->addWidget(refreshCache);
    cacheLayout->addWidget(changeCacheFolder);
    cacheLayout->addLayout(cacheActions);
    dataLayout->addWidget(cacheGroup);

    auto *rawGroup = new QGroupBox(QStringLiteral("原始帧文件（手动保存）"));
    auto *rawLayout = new QVBoxLayout(rawGroup);
    m_record = new QPushButton(QStringLiteral("保存原始帧"));
    auto *playback = new QPushButton(QStringLiteral("打开原始帧回放…"));
    m_recordingPathLabel = new QLabel(QStringLiteral("尚未选择原始帧文件"));
    m_recordingPathLabel->setWordWrap(true);
    m_recordingPathLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
    rawLayout->addWidget(m_record);
    rawLayout->addWidget(playback);
    rawLayout->addWidget(m_recordingPathLabel);
    dataLayout->addWidget(rawGroup);

    auto *scanGroup = new QGroupBox(QStringLiteral("扫描管理"));
    auto *scanLayout = new QVBoxLayout(scanGroup);
    auto *saveScan = new QPushButton(QStringLiteral("保存当前扫查"));
    saveScan->setToolTip(QStringLiteral("把当前 B/C 扫图像和点选回看缓存保存成一份独立会话"));
    auto *openScan = new QPushButton(QStringLiteral("打开已保存扫查"));
    openScan->setToolTip(QStringLiteral("载入一份已保存的扫查会话，直接查看，无需重新扫"));
    auto *reset = new QPushButton(QStringLiteral("编码器复位"));
    scanLayout->addWidget(saveScan);
    scanLayout->addWidget(openScan);
    scanLayout->addWidget(reset);
    dataLayout->addWidget(scanGroup);
    dataLayout->addStretch();
    m_panelPages->addWidget(dataPage);

    m_panelDock = new QDockWidget(this);
    m_panelDock->setObjectName(QStringLiteral("panelDock"));
    // 纯浮动面板：不参与停靠，避免 show() 时落到屏幕左下角。
    m_panelDock->setAllowedAreas(Qt::NoDockWidgetArea);
    m_panelDock->setFeatures(QDockWidget::DockWidgetMovable
                             | QDockWidget::DockWidgetFloatable);
    m_panelDock->setMinimumSize(420, 460);
    m_panelDock->resize(500, 720);
    auto *titleBar = new QWidget(m_panelDock);
    titleBar->setObjectName(QStringLiteral("panelTitleBar"));
    auto *titleLayout = new QHBoxLayout(titleBar);
    titleLayout->setContentsMargins(10, 8, 8, 8);
    m_panelTitle = new QLabel(m_panelDock);
    m_panelTitle->setAlignment(Qt::AlignCenter);
    auto *collapse = new QPushButton(QStringLiteral("›"), titleBar);
    collapse->setObjectName(QStringLiteral("collapsePanelButton"));
    collapse->setToolTip(QStringLiteral("收起面板"));
    collapse->setFixedSize(34, 34);
    titleLayout->addWidget(m_panelTitle, 1);
    titleLayout->addWidget(collapse);
    m_panelDock->setTitleBarWidget(titleBar);
    m_panelDock->setWidget(m_panelPages);
    addDockWidget(Qt::RightDockWidgetArea, m_panelDock);
    m_panelDock->setFloating(true);
    connect(collapse, &QPushButton::clicked, this, [this] {
        m_panelDock->hide();
        // 收起面板时同时取消分区选中，保证“再次点击同一分区能重新弹出”。
        if (m_actionRail)
            for (QAction *a : m_actionRail->actions())
                if (a->isCheckable() && a->data().isValid())
                    a->setChecked(false);
    });

    // ===== 右侧圆形导航栏 =====
    m_actionRail = new QToolBar(QStringLiteral("功能导航"), this);
    m_actionRail->setObjectName(QStringLiteral("actionRail"));
    m_actionRail->setMovable(false);
    m_actionRail->setFloatable(false);
    m_actionRail->setOrientation(Qt::Vertical);
    m_actionRail->setToolButtonStyle(Qt::ToolButtonTextOnly);
    m_actionRail->setMinimumWidth(88);

    struct Section { const char *label; int index; };
    constexpr Section sections[] = {{"连接", 0}, {"状态", 1},
                                    {"超声", 2}, {"数据", 3}};
    // 分区按钮不做排他分组：点击未选中的分区弹出面板，再次点击当前分区收起面板。
    for (const Section &section : sections) {
        QAction *action = m_actionRail->addAction(QString::fromUtf8(section.label));
        action->setCheckable(true);
        action->setData(section.index);
        connect(action, &QAction::triggered, this, [this, index = section.index](bool checked) {
            if (!checked) {
                if (m_panelDock)
                    m_panelDock->hide();
                return;
            }
            showPanelSection(index);
        });
    }
    m_startAction = m_actionRail->addAction(QStringLiteral("启动"));
    m_pauseAction = m_actionRail->addAction(QStringLiteral("暂停"));
    m_stopAction = m_actionRail->addAction(QStringLiteral("停止"));
    m_actionRail->addSeparator();
    QAction *closeAction = m_actionRail->addAction(QStringLiteral("关闭"));
    m_actionRail->widgetForAction(m_startAction)->setObjectName(QStringLiteral("startScanButton"));
    m_actionRail->widgetForAction(m_pauseAction)->setObjectName(QStringLiteral("pauseScanButton"));
    m_actionRail->widgetForAction(m_stopAction)->setObjectName(QStringLiteral("stopScanButton"));
    m_actionRail->widgetForAction(closeAction)->setObjectName(QStringLiteral("closeProgramButton"));
    closeAction->setToolTip(QStringLiteral("关闭程序"));
    m_startAction->setShortcut(QKeySequence(Qt::Key_F5));
    m_stopAction->setShortcut(QKeySequence(Qt::Key_F6));
    m_startAction->setToolTip(QStringLiteral("使能小车、启动自动纠偏，并开始 B/C 扫描及点选 A 扫缓存"));
    m_pauseAction->setToolTip(QStringLiteral("暂停/继续当前扫描缓存，不覆盖已有数据"));
    m_stopAction->setToolTip(QStringLiteral("停止自动纠偏和 B/C 扫描缓存，硬件继续采集实时 A 扫"));
    connect(m_startAction, &QAction::triggered, this, [this] {
        setScanSessionActive(true);
        if (m_scanSessionActive && m_robotPanel) {
            m_robotPanel->startAutoCorrection();
        } else if (m_scanSessionActive && m_waitingForTrackingStart) {
            // No robot panel or auto-correction unavailable, start ultrasound immediately
            m_waitingForTrackingStart = false;
            emit waveformCachingChanged(true);
            showMessage(QStringLiteral("扫描缓存已启动（手动模式），B/C 扫数据和对应 A 扫开始保存。"), false);
        }
    });
    connect(m_pauseAction, &QAction::triggered, this, [this] {
        setScanCachingPaused(!m_scanCachingPaused);
    });
    connect(m_stopAction, &QAction::triggered, this, [this] {
        setScanSessionActive(false);
    });
    connect(closeAction, &QAction::triggered, this, &QWidget::close);

    auto *actionDock = new QDockWidget(this);
    actionDock->setFeatures(QDockWidget::NoDockWidgetFeatures);
    actionDock->setAllowedAreas(Qt::RightDockWidgetArea);
    actionDock->setTitleBarWidget(new QWidget(actionDock));
    actionDock->setWidget(m_actionRail);
    addDockWidget(Qt::RightDockWidgetArea, actionDock);

    // ===== 信号连接（沿用原有逻辑，控件位置变化不影响行为） =====
    connect(m_connect, &QPushButton::clicked, this, &MainWindow::connectDevice);
    connect(m_record, &QPushButton::clicked, this, &MainWindow::toggleRecording);
    connect(playback, &QPushButton::clicked, this, &MainWindow::openRecording);
    connect(changeCacheFolder, &QPushButton::clicked, this, [this] {
        if (m_scanSessionActive) {
            showMessage(QStringLiteral("请先停止扫描缓存，再修改缓存目录。"), true);
            return;
        }

        QString initialDirectory = QFileInfo(m_scanCachePath).absolutePath();
        if (!QDir(initialDirectory).exists())
            initialDirectory = QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation);
        const QString selectedDirectory = QFileDialog::getExistingDirectory(
            this, QStringLiteral("选择扫描缓存目录"), initialDirectory,
            QFileDialog::ShowDirsOnly | QFileDialog::DontResolveSymlinks);
        if (selectedDirectory.isEmpty())
            return;

        const QString normalizedDirectory =
            QDir::cleanPath(QFileInfo(selectedDirectory).absoluteFilePath());
        const QString newCachePath = QDir(normalizedDirectory)
                                         .filePath(QStringLiteral("latest_scan_ascan.bin"));
        bool changed = false;
        const bool invoked = QMetaObject::invokeMethod(
            m_waveformCache, "setFilePath", Qt::BlockingQueuedConnection,
            Q_RETURN_ARG(bool, changed), Q_ARG(QString, newCachePath));
        if (!invoked || !changed) {
            showMessage(QStringLiteral("缓存目录修改失败，请检查目录是否可写。"), true);
            return;
        }

        m_scanCachePath = newCachePath;
        if (m_cachePathLabel) {
            m_cachePathLabel->setText(QDir::toNativeSeparators(m_scanCachePath));
            m_cachePathLabel->setToolTip(QDir::toNativeSeparators(m_scanCachePath));
        }
        QSettings settings;
        settings.setValue(QStringLiteral("data/cacheDirectory"), normalizedDirectory);
        settings.sync();
        if (settings.status() != QSettings::NoError) {
            showMessage(QStringLiteral("缓存目录已切换，但无法保存设置；下次启动将恢复原目录。"), true);
            return;
        }
        showMessage(QStringLiteral("缓存目录已修改为：%1")
                        .arg(QDir::toNativeSeparators(normalizedDirectory)), false);
    });
    connect(openCacheFolder, &QPushButton::clicked, this, [this] {
        const QString directory = QFileInfo(m_scanCachePath).absolutePath();
        if (!QDesktopServices::openUrl(QUrl::fromLocalFile(directory)))
            showMessage(QStringLiteral("无法打开缓存目录：%1").arg(directory), true);
    });
    connect(copyCachePath, &QPushButton::clicked, this, [this] {
        QGuiApplication::clipboard()->setText(QDir::toNativeSeparators(m_scanCachePath));
        showMessage(QStringLiteral("缓存文件路径已复制"), false);
    });
    connect(refreshCache, &QPushButton::clicked,
            this, &MainWindow::waveformCacheStatisticsRequested);
    connect(saveScan, &QPushButton::clicked, this, &MainWindow::saveScanSession);
    connect(openScan, &QPushButton::clicked, this, &MainWindow::loadScanSession);
    connect(reset, &QPushButton::clicked, this, [this] {
        if (m_remoteMode) {
            if (m_remoteUltrasound) m_remoteUltrasound->resetEncoder();
        } else if (m_device) {
            m_device->resetEncoder();
        }
    });
    connect(reset, &QPushButton::clicked, this, [this] {
        clearAllScanHistories();
        emit waveformCacheReset();
    });
    connect(m_captureToggle, &QSlider::valueChanged, this, [this](int value) {
        if (value != 0)
            startAcquisitionFromUi();
        else
            stopAcquisition();
    });
    connect(m_beam, &QSpinBox::valueChanged, this, [this] {
        if (m_restoringGroupControls)
            return;
        const int groupId = currentGroupId();
        m_groupSelectedBeam[groupId] = qMax(0, m_beam->value() - 1);
        updateDecoderSettings();
        if ((m_groupScanModes.value(groupId, 0) & 0x2) != 0) {
            m_bScan->clear();
            m_cScan->clear();
            emit waveformCacheGroupReset(groupId, 0x6);
        }
        if (!m_lastFrame.beams.isEmpty()) renderCurrentFrame(false);
    });
    connect(m_cPrecision, &QDoubleSpinBox::valueChanged, this, [this](double mmPerCell) {
        if (m_restoringGroupControls)
            return;
        const int groupId = currentGroupId();
        m_groupEncoderPrecision[groupId] = mmPerCell;
        ++m_encoderGeometryRevision;
        if (m_remoteMode) {
            pa1664::remote::UltrasoundParameterService::instance()
                .saveScanPrecisionMmPerCell(groupId, mmPerCell);
        } else {
            QString error;
            if (!ParameterPresetStore::saveScanPrecisionMmPerCell(
                    groupId, mmPerCell, &error)) {
                showMessage(QStringLiteral("保存精度失败：%1").arg(error), true);
            }
        }
        const int countsA = encoderCountsPerCellA(groupId);
        const int countsB = encoderCountsPerCellB(groupId);
        m_bScan->setEncoderPrecision(countsA);
        m_cScan->setEncoderPrecision(countsA, countsB);
        updateEncoderPrecisionDisplay();
        emit waveformCacheGroupReset(groupId, 0x6);
        updateDecoderSettings();
    });
    connect(resetBView, &QPushButton::clicked, this, [this] {
        if (m_bScan)
            m_bScan->resetView();
    });
    connect(m_robotPanel, &RobotControlPanel::vehicleStatusChanged, this,
            [this](const QStringList &metrics) {
        const int count = qMin(metrics.size(), m_vehicleMetrics.size());
        for (int i = 0; i < count; ++i)
            m_vehicleMetrics[i]->setText(metrics.at(i));
    });
    connect(m_robotPanel, &RobotControlPanel::autoCorrectionPausedChanged,
            this, [this](bool paused) {
        if (m_scanSessionActive)
            setScanCachingPaused(paused);
    });
    connect(m_robotPanel, &RobotControlPanel::autoCorrectionTrackingStarted,
            this, [this]() {
        if (m_waitingForTrackingStart) {
            m_waitingForTrackingStart = false;
            emit waveformCachingChanged(true);
            showMessage(QStringLiteral("自动纠偏跟踪已开始，超声数据采集同步启动。"), false);
        }
    });
    // 手柄 R1/R2/R3 与界面“启动/暂停/停止”按钮完全等价：
    // 统一 trigger 这三个 QAction，副作用（扫描缓存、自动纠偏、按钮状态）一致。
    connect(m_robotPanel, &RobotControlPanel::remoteUltrasoundStartRequested,
            this, [this] {
        if (m_startAction && m_startAction->isEnabled())
            m_startAction->trigger();
        else
            startAcquisitionFromUi();
    });
    connect(m_robotPanel, &RobotControlPanel::remoteUltrasoundPauseRequested,
            this, [this] {
        if (m_pauseAction && m_pauseAction->isEnabled())
            m_pauseAction->trigger();
    });
    connect(m_robotPanel, &RobotControlPanel::remoteUltrasoundStopRequested,
            this, [this] {
        if (m_stopAction && m_stopAction->isEnabled())
            m_stopAction->trigger();
        else
            stopAcquisition();
    });

    // 初始定位到「超声」分区，但面板保持隐藏——与参考项目一致：
    // 只有点击右侧导航栏分区时才弹出浮动面板。
    m_panelPages->setCurrentIndex(2);
    if (m_panelTitle)
        m_panelTitle->setText(QStringLiteral("超声"));
    m_panelDock->hide();
}

void MainWindow::restartRobotHost()
{
    if (!m_remoteSession) {
        showMessage(QStringLiteral("本机模式没有小车端程序可重启"), true);
        return;
    }
    const QString host = m_remoteSession->host();
    if (host.isEmpty()) {
        showMessage(QStringLiteral("未配置小车主机地址，无法重启"), true);
        return;
    }
    const quint16 controlPort = m_remoteSession->controlPort();
    const quint16 adminPort = static_cast<quint16>(
        controlPort + pa1664::remote::kAdminPortOffset);

    // 重启会掐断控制通道并让底盘掉使能，属于不可撤销的现场动作，先确认。
    const auto answer = QMessageBox::warning(
        this, QStringLiteral("重启小车端程序"),
        QStringLiteral("将让小车端 PA1664RobotHost 换一个新进程：\n"
                       "· 控制与视频通道短时中断，随后自动重连\n"
                       "· 底盘退出使能，需要重新使能\n\n"
                       "确认现在重启？"),
        QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
    if (answer != QMessageBox::Yes) return;

    constexpr int kReconnectDelayMs = 12000;
    if (m_restartHost) m_restartHost->setEnabled(false);
    if (m_restartHostState)
        m_restartHostState->setText(
            QStringLiteral("已向 %1:%2 发送重启指令，等待主机应答…")
                .arg(host)
                .arg(static_cast<int>(adminPort)));
    qInfo().noquote() << "HOST_RESTART_REQUEST" << host << adminPort;

    auto *client = new pa1664::remote::HostRestartClient(this);
    connect(client, &pa1664::remote::HostRestartClient::finished, this,
            [this, client, host, controlPort](bool accepted, const QString &detail) {
                client->deleteLater();
                if (!accepted) {
                    if (m_restartHost) m_restartHost->setEnabled(true);
                    if (m_restartHostState) m_restartHostState->setText(detail);
                    showMessage(detail, true);
                    return;
                }
                showMessage(detail, false);
                // 主机退出后替代进程还要等锁与端口释放，这里主动断开再延时
                // 重连，比让看门狗按 10 秒节奏慢慢巡检更快回到可用状态。
                if (m_remoteSession) m_remoteSession->stop();
                if (m_restartHostState)
                    m_restartHostState->setText(
                        QStringLiteral("主机重启中：控制通道将在 %1 秒内自动重连")
                            .arg(kReconnectDelayMs / 1000));
                QTimer::singleShot(kReconnectDelayMs, this,
                                   [this, host, controlPort] {
                                       if (m_remoteSession)
                                           m_remoteSession->start(host, controlPort);
                                       if (m_restartHost) m_restartHost->setEnabled(true);
                                   });
            });
    client->request(host, adminPort);
}

void MainWindow::updateRobotHost()
{
    if (!m_remoteMode || !m_remoteSession) {
        showMessage(QStringLiteral("本机模式没有小车端程序可远程更新"), true);
        return;
    }
    const QString host = m_remoteSession->host();
    if (host.isEmpty()) {
        showMessage(QStringLiteral("未配置小车主机地址，无法远程更新"), true);
        return;
    }
    const quint16 controlPort = m_remoteSession->controlPort();
    const quint16 adminPort = static_cast<quint16>(
        controlPort + pa1664::remote::kAdminPortOffset);

    QSettings settings;
    const QString lastDir = settings
        .value(QStringLiteral("hostUpdate/lastDir"),
               QStandardPaths::writableLocation(QStandardPaths::DownloadLocation))
        .toString();
    const QString path = QFileDialog::getOpenFileName(
        this, QStringLiteral("选择小车端安装包（EncryptedPA1664RobotHost_Setup_v*.exe）"),
        lastDir, QStringLiteral("PA1664 小车端安装包 (*.exe)"));
    if (path.isEmpty()) return;
    const QFileInfo info(path);
    if (!info.exists() || !info.isFile() || info.size() <= 0) {
        showMessage(QStringLiteral("安装包文件无效或为空：%1").arg(path), true);
        return;
    }
    if (info.size() > pa1664::remote::kAdminUpdateMaxBytes) {
        showMessage(QStringLiteral("安装包过大（%1 MB，最大支持 %2 MB）")
                        .arg(info.size() / (1024 * 1024))
                        .arg(pa1664::remote::kAdminUpdateMaxBytes / (1024 * 1024)),
                    true);
        return;
    }
    {
        QFile probe(path);
        if (!probe.open(QIODevice::ReadOnly) || probe.read(2) != QByteArray("MZ")) {
            showMessage(QStringLiteral("所选文件不是有效的 Windows 安装程序：%1").arg(path),
                        true);
            return;
        }
    }
    settings.setValue(QStringLiteral("hostUpdate/lastDir"), info.absolutePath());
    const double sizeMb = info.size() / (1024.0 * 1024.0);
    const auto answer = QMessageBox::warning(
        this, QStringLiteral("远程更新小车端程序"),
        QStringLiteral("将把安装包上传到小车端并静默覆盖安装：\n"
                       "文件：%1\n大小：%2 MB\n"
                       "· 上传并校验后，小车端 PA1664RobotHost 会被结束并重新安装\n"
                       "· 控制与视频通道短时中断，底盘退出使能，装完自动重启并重连\n"
                       "· 车端 app\\config 会先备份、安装完成后恢复现场配置\n\n"
                       "确认现在远程更新？")
            .arg(info.fileName(), QString::number(sizeMb, 'f', 1)),
        QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
    if (answer != QMessageBox::Yes) return;

    if (m_restartHost) m_restartHost->setEnabled(false);
    if (m_updateHost) m_updateHost->setEnabled(false);
    if (m_restartHostState) {
        m_restartHostState->setText(
            QStringLiteral("正在准备上传 %1（%2 MB）…")
                .arg(info.fileName(), QString::number(sizeMb, 'f', 1)));
    }
    auto *progress = new QProgressDialog(
        QStringLiteral("正在校验安装包…"), QStringLiteral("取消上传"), 0, 1000, this);
    progress->setWindowTitle(QStringLiteral("远程更新小车端程序"));
    progress->setWindowModality(Qt::WindowModal);
    progress->setAutoClose(false);
    progress->setAutoReset(false);
    progress->setMinimumDuration(0);
    progress->setValue(0);
    auto *client = new pa1664::remote::HostUpdateClient(this);
    connect(client, &pa1664::remote::HostUpdateClient::progress, this,
            [this, progress, fileName = info.fileName()](qint64 sent, qint64 total) {
                if (!progress) return;
                const int permille =
                    total > 0 ? int(std::clamp<qint64>(sent * 1000 / total, 0, 1000))
                              : 0;
                progress->setValue(permille);
                progress->setLabelText(
                    QStringLiteral("正在上传 %1：%2 / %3 MB")
                        .arg(fileName,
                             QString::number(sent / (1024.0 * 1024.0), 'f', 1),
                             QString::number(total / (1024.0 * 1024.0), 'f', 1)));
                if (m_restartHostState) {
                    m_restartHostState->setText(
                        QStringLiteral("正在上传安装包 %1%").arg(permille / 10));
                }
            });
    connect(progress, &QProgressDialog::canceled, client,
            &pa1664::remote::HostUpdateClient::cancel);
    connect(client, &pa1664::remote::HostUpdateClient::finished, this,
            [this, client, progress, host, controlPort](bool accepted,
                                                        const QString &detail) {
                client->deleteLater();
                if (progress) {
                    progress->hide();
                    progress->deleteLater();
                }
                if (!accepted) {
                    if (m_restartHost) m_restartHost->setEnabled(true);
                    if (m_updateHost) m_updateHost->setEnabled(true);
                    if (m_restartHostState) m_restartHostState->setText(detail);
                    showMessage(detail, true);
                    return;
                }
                if (m_hostUpdateOnlineConnection) {
                    QObject::disconnect(m_hostUpdateOnlineConnection);
                }
                m_hostUpdatePending = true;
                m_hostUpdateOnlineConnection = connect(
                    m_remoteSession,
                    &pa1664::remote::RemoteWorkbenchSession::stateChanged, this,
                    [this](pa1664::remote::WorkbenchConnectionState state,
                           const QString &) {
                        if (state !=
                                pa1664::remote::WorkbenchConnectionState::Online ||
                            !m_hostUpdatePending) {
                            return;
                        }
                        m_hostUpdatePending = false;
                        QObject::disconnect(m_hostUpdateOnlineConnection);
                        if (m_restartHost) m_restartHost->setEnabled(true);
                        if (m_updateHost) m_updateHost->setEnabled(true);
                        if (m_restartHostState) {
                            m_restartHostState->setText(
                                QStringLiteral("小车端已更新并重新上线"));
                        }
                        showMessage(QStringLiteral("小车端远程更新完成，已重新连接"), false);
                    });
                showMessage(detail, false);
                if (m_remoteSession) m_remoteSession->stop();
                if (m_restartHostState) {
                    m_restartHostState->setText(
                        QStringLiteral("安装包已上传并通过校验，小车端正在覆盖安装并重启…"));
                }
                // 安装包解压+启动约需几十秒；控制客户端自身带 5 秒退避重连，
                // 这里先等待一小段再启动会话，避免安装期间刷无限连接失败日志。
                constexpr int kReconnectDelayMs = 15000;
                QTimer::singleShot(kReconnectDelayMs, this,
                                   [this, host, controlPort] {
                                       if (m_remoteSession)
                                           m_remoteSession->start(host, controlPort);
                                   });
                QTimer::singleShot(180000, this, [this] {
                    if (!m_hostUpdatePending) return;
                    m_hostUpdatePending = false;
                    QObject::disconnect(m_hostUpdateOnlineConnection);
                    if (m_restartHost) m_restartHost->setEnabled(true);
                    if (m_updateHost) m_updateHost->setEnabled(true);
                    if (m_restartHostState) {
                        m_restartHostState->setText(
                            QStringLiteral("等待小车端重新上线超时，请查看小车端 logs\\remote_update.log"));
                    }
                });
            });
    progress->show();
    client->start(host, adminPort, path);
}

void MainWindow::clearMotorAlarms()
{
    if (!m_robotPanel) {
        showMessage(QStringLiteral("小车控制面板尚未就绪，无法清除电机错误"), true);
        return;
    }
    if (m_remoteMode &&
        (!m_remoteSession || !m_remoteSession->isReady())) {
        showMessage(QStringLiteral("小车端链路未就绪，清除电机错误指令未发送"), true);
        return;
    }
    m_robotPanel->clearMotorAlarms();
    const QString text = m_remoteMode
        ? QStringLiteral("已发送到小车端：驱动轮请求松闸、夹爪各轴清错；请重新点「使能」")
        : QStringLiteral("已发送到本机总线：驱动轮请求松闸、夹爪各轴清错；请重新点「使能」");
    if (m_motorAlarmState) m_motorAlarmState->setText(text);
    showMessage(text, false);
}

void MainWindow::showPanelSection(int index)
{
    if (!m_panelPages || index < 0 || index >= m_panelPages->count())
        return;
    static const char *titles[] = {"连接", "状态", "超声", "数据"};
    m_panelPages->setCurrentIndex(index);
    if (m_panelTitle)
        m_panelTitle->setText(QString::fromUtf8(titles[index]));
    if (index == 3 && m_waveformCache)
        emit waveformCacheStatisticsRequested();
    if (m_panelDock) {
        // 参考项目 FloatingPanelController::showAtDefaultPosition 的弹出逻辑。
        if (!m_panelDock->isFloating())
            m_panelDock->setFloating(true);
        m_panelDock->show();
        m_panelDock->raise();
        m_panelDock->activateWindow();
        if (!m_panelPositioned) {
            const QPoint topRight = mapToGlobal(rect().topRight());
            m_panelDock->move(topRight.x() - m_panelDock->width() - 100,
                              topRight.y() + 96);
            m_panelPositioned = true;
        }
        // 约束在屏幕可用区域内，避免超出显示器边界。
        QScreen *screen = QGuiApplication::screenAt(m_panelDock->frameGeometry().center());
        if (!screen)
            screen = QGuiApplication::primaryScreen();
        if (screen) {
            const QRect available = screen->availableGeometry();
            QPoint pos = m_panelDock->pos();
            pos.setX(qBound(available.left(), pos.x(),
                            available.right() - m_panelDock->width() + 1));
            pos.setY(qBound(available.top(), pos.y(),
                            available.bottom() - m_panelDock->height() + 1));
            m_panelDock->move(pos);
        }
    }
    if (m_actionRail) {
        for (QAction *action : m_actionRail->actions())
            if (action->isCheckable() && action->data().isValid())
                action->setChecked(action->data().toInt() == index);
    }
}

void MainWindow::buildMenus()
{
    auto *file = menuBar()->addMenu(QStringLiteral("文件"));
    auto *load = file->addAction(QStringLiteral("加载设备配置…"));
    load->setShortcut(QKeySequence::Open);
    auto *save = file->addAction(QStringLiteral("保存设备配置…"));
    save->setShortcut(QKeySequence::Save);
    auto *play = file->addAction(QStringLiteral("打开原始帧回放…"));
    file->addSeparator();
    auto *quit = file->addAction(QStringLiteral("退出"));
    connect(load, &QAction::triggered, this, &MainWindow::loadConfig);
    connect(save, &QAction::triggered, this, &MainWindow::saveConfig);
    connect(play, &QAction::triggered, this, &MainWindow::openRecording);
    connect(quit, &QAction::triggered, qApp, &QApplication::quit);

    auto *tools = menuBar()->addMenu(QStringLiteral("工具"));
    auto *remoteDesktop = tools->addAction(QStringLiteral("打开远程桌面…"));
    remoteDesktop->setShortcut(QKeySequence(QStringLiteral("Ctrl+Shift+R")));
    connect(remoteDesktop, &QAction::triggered, this, &MainWindow::openRemoteDesktop);
    auto *robotControl = tools->addAction(QStringLiteral("切换到小车运动控制"));
    robotControl->setShortcut(QKeySequence(QStringLiteral("Ctrl+Shift+M")));
    connect(robotControl, &QAction::triggered, this, &MainWindow::openRobotControl);
    tools->addSeparator();
    auto *palette = tools->addAction(QStringLiteral("调色盘"));
    connect(palette, &QAction::triggered, this, &MainWindow::showPaletteDialog);
    auto *screenLayout = tools->addAction(QStringLiteral("屏幕布局…"));
    connect(screenLayout, &QAction::triggered,
            this, &MainWindow::showScreenLayoutDialog);

    auto *robotConfig = menuBar()->addAction(QStringLiteral("配置"));
    connect(robotConfig, &QAction::triggered, this, [this] {
        if (m_robotPanel)
            m_robotPanel->showInformationDialog(this);
    });
}

void MainWindow::applyPaletteSettings()
{
    if (m_eScan) {
        m_eScan->setPaletteSettings(m_paletteMode, m_paletteLower,
                                    m_paletteUpper, m_paletteGamma);
        if (m_paletteMode == EScanWidget::CustomPalette)
            m_eScan->setCustomPalette(m_customPaletteStart, m_customPaletteEnd);
        m_eScan->setThresholdColorSettings(m_colorRuleMode, m_thresholdBands,
                                           ScanPalette::PercentageThresholdValues);
    }
    for (BScanWidget *widget : qAsConst(m_bScans)) {
        if (!widget)
            continue;
        if (m_paletteMode == BScanWidget::CustomPalette)
            widget->setCustomPalette(m_customPaletteStart, m_customPaletteEnd);
        else
            widget->setPaletteMode(m_paletteMode);
        widget->setScaleMode(m_paletteScaleMode);
        widget->setFixedScaleMaximum(m_paletteFixedMaximum);
        widget->setDisplayLevels(m_paletteLower, m_paletteUpper, m_paletteGamma);
        widget->setThresholdColorSettings(m_colorRuleMode, m_thresholdBands,
                                          ScanPalette::PercentageThresholdValues);
    }
}

void MainWindow::showPaletteDialog()
{
    const int originalMode = m_paletteMode;
    const int originalScaleMode = m_paletteScaleMode;
    const double originalFixedMaximum = m_paletteFixedMaximum;
    const double originalLower = m_paletteLower;
    const double originalUpper = m_paletteUpper;
    const double originalGamma = m_paletteGamma;
    const QColor originalCustomStart = m_customPaletteStart;
    const QColor originalCustomEnd = m_customPaletteEnd;
    const int originalColorRuleMode = m_colorRuleMode;
    const QVector<ScanPalette::ThresholdColorBand> originalBands = m_thresholdBands;
    QVector<CustomPaletteEntry> customPalettes = loadCustomPalettes();
    QVector<ThresholdPaletteScheme> thresholdSchemes = loadThresholdPaletteSchemes();
    QSettings settings;
    const QString originalActiveThresholdSchemeId =
        settings.value(QStringLiteral("palette/activeThresholdSchemeId")).toString();

    // 当前分段编辑状态（临时设置）。
    QVector<ScanPalette::ThresholdColorBand> workingBands =
        m_thresholdBands.isEmpty() ? BScanWidget::defaultThresholdColorBands()
                                   : m_thresholdBands;
    double workingStart = 0.0;
    double workingEnd = 100.0;
    double workingStep = 20.0;
    int workingThresholdPaletteMode = BScanWidget::HeatPalette;
    QColor workingThresholdCustomStart;
    QColor workingThresholdCustomEnd;

    QDialog dialog(this);
    dialog.setWindowTitle(QStringLiteral("调色盘"));
    dialog.setModal(true);
    dialog.setMinimumWidth(680);
    auto *rootLayout = new QVBoxLayout(&dialog);
    rootLayout->setContentsMargins(12, 12, 12, 12);
    rootLayout->setSpacing(8);

    auto *preview = new QLabel(&dialog);
    preview->setFixedHeight(42);
    preview->setFrameShape(QFrame::StyledPanel);
    preview->setScaledContents(true);
    rootLayout->addWidget(preview);

    auto *colorRuleCombo = new QComboBox(&dialog);
    colorRuleCombo->addItem(QStringLiteral("连续渐变"), ScanPalette::ContinuousColorRule);
    colorRuleCombo->addItem(QStringLiteral("阈值分段"), ScanPalette::ThresholdBandsColorRule);
    colorRuleCombo->setCurrentIndex(qMax(0, colorRuleCombo->findData(m_colorRuleMode)));
    auto *colorRuleForm = new QFormLayout;
    colorRuleForm->setContentsMargins(0, 0, 0, 0);
    colorRuleForm->setVerticalSpacing(6);
    colorRuleForm->addRow(QStringLiteral("着色方式："), colorRuleCombo);
    rootLayout->addLayout(colorRuleForm);

    auto *scaleForm = new QFormLayout;
    scaleForm->setContentsMargins(0, 0, 0, 0);
    scaleForm->setVerticalSpacing(6);
    auto *valueScaleCombo = new QComboBox(&dialog);
    valueScaleCombo->addItem(QStringLiteral("动态最大值"), BScanWidget::DynamicScale);
    valueScaleCombo->addItem(QStringLiteral("固定最大值"), BScanWidget::FixedFullScale);
    valueScaleCombo->setCurrentIndex(qMax(
        0, valueScaleCombo->findData(m_paletteScaleMode)));
    auto *fixedMaximumSpin = new QDoubleSpinBox(&dialog);
    fixedMaximumSpin->setRange(0.01, 100.0);
    fixedMaximumSpin->setDecimals(2);
    fixedMaximumSpin->setSingleStep(1.0);
    fixedMaximumSpin->setSuffix(QStringLiteral(" %"));
    fixedMaximumSpin->setValue(m_paletteFixedMaximum);
    fixedMaximumSpin->setEnabled(m_paletteScaleMode == BScanWidget::FixedFullScale);
    scaleForm->addRow(QStringLiteral("幅值上限："), valueScaleCombo);
    scaleForm->addRow(QStringLiteral("固定最大值："),
                      pa1664::ui::paramSliderField(fixedMaximumSpin));
    rootLayout->addLayout(scaleForm);

    auto *continuousGroup = new QGroupBox(QStringLiteral("连续渐变设置"), &dialog);
    auto *continuousForm = new QFormLayout(continuousGroup);
    auto *paletteCombo = new QComboBox(continuousGroup);
    auto refillPaletteCombo = [&] {
        const int previousData = paletteCombo->currentData().toInt();
        const QString previousText = paletteCombo->currentText();
        const QSignalBlocker blocker(paletteCombo);
        paletteCombo->clear();
        paletteCombo->addItem(QStringLiteral("默认热力"), BScanWidget::HeatPalette);
        paletteCombo->addItem(QStringLiteral("黑-灰-白"), BScanWidget::GrayscalePalette);
        paletteCombo->addItem(QStringLiteral("TOFD 灰阶"), BScanWidget::TofdPalette);
        for (int i = 0; i < customPalettes.size(); ++i)
            paletteCombo->addItem(customPalettes.at(i).name, 100 + i);
        int index = paletteCombo->findData(previousData);
        if (index < 0)
            index = paletteCombo->findText(previousText);
        if (index < 0)
            index = paletteCombo->findData(BScanWidget::TofdPalette);
        paletteCombo->setCurrentIndex(qMax(0, index));
    };
    refillPaletteCombo();
    int initialPaletteIndex = paletteCombo->findData(m_paletteMode);
    if (m_paletteMode == BScanWidget::CustomPalette) {
        for (int i = 0; i < customPalettes.size(); ++i) {
            if (customPalettes.at(i).startColor == m_customPaletteStart
                && customPalettes.at(i).endColor == m_customPaletteEnd) {
                initialPaletteIndex = paletteCombo->findData(100 + i);
                break;
            }
        }
    }
    paletteCombo->setCurrentIndex(initialPaletteIndex >= 0
                                      ? initialPaletteIndex
                                      : paletteCombo->findData(BScanWidget::TofdPalette));

    auto *managePalettes = new QPushButton(QStringLiteral("自定义色带"), continuousGroup);
    auto *paletteRow = new QWidget(continuousGroup);
    auto *paletteRowLayout = new QHBoxLayout(paletteRow);
    paletteRowLayout->setContentsMargins(0, 0, 0, 0);
    paletteRowLayout->setSpacing(6);
    paletteRowLayout->addWidget(paletteCombo, 1);
    paletteRowLayout->addWidget(managePalettes);

    auto *lowerSpin = new QDoubleSpinBox(continuousGroup);
    auto *upperSpin = new QDoubleSpinBox(continuousGroup);
    for (QDoubleSpinBox *spin : {lowerSpin, upperSpin}) {
        spin->setRange(0.0, 100.0);
        spin->setDecimals(1);
        spin->setSingleStep(1.0);
        spin->setSuffix(QStringLiteral(" %"));
    }
    lowerSpin->setValue(m_paletteLower);
    upperSpin->setValue(m_paletteUpper);
    auto *gammaSpin = new QDoubleSpinBox(continuousGroup);
    gammaSpin->setRange(0.2, 3.0);
    gammaSpin->setDecimals(2);
    gammaSpin->setSingleStep(0.05);
    gammaSpin->setValue(m_paletteGamma);
    gammaSpin->setToolTip(QStringLiteral("大于 1 提亮中间层次，小于 1 压暗中间层次"));
    continuousForm->addRow(QStringLiteral("色带："), paletteRow);
    continuousForm->addRow(QStringLiteral("显示下限："),
                           pa1664::ui::paramSliderField(lowerSpin));
    continuousForm->addRow(QStringLiteral("显示上限："),
                           pa1664::ui::paramSliderField(upperSpin));
    continuousForm->addRow(QStringLiteral("中间调节："),
                           pa1664::ui::paramSliderField(gammaSpin));
    rootLayout->addWidget(continuousGroup);

    // 阈值分段方案
    auto *thresholdGroup = new QGroupBox(QStringLiteral("阈值分段方案"), &dialog);
    auto *thresholdLayout = new QVBoxLayout(thresholdGroup);
    thresholdLayout->setContentsMargins(8, 8, 8, 8);
    thresholdLayout->setSpacing(6);
    auto *thresholdSchemeCombo = new QComboBox(thresholdGroup);
    thresholdSchemeCombo->addItem(QStringLiteral("临时设置"), QString());
    for (const ThresholdPaletteScheme &scheme : thresholdSchemes)
        thresholdSchemeCombo->addItem(scheme.name, scheme.id);
    const int activeSchemeIndex = thresholdSchemeCombo->findData(originalActiveThresholdSchemeId);
    thresholdSchemeCombo->setCurrentIndex(activeSchemeIndex >= 0 ? activeSchemeIndex : 0);
    auto *newSchemeButton = new QPushButton(QStringLiteral("新建方案"), thresholdGroup);
    auto *editSchemeButton = new QPushButton(QStringLiteral("编辑方案"), thresholdGroup);
    auto *deleteSchemeButton = new QPushButton(QStringLiteral("删除方案"), thresholdGroup);
    auto *schemeRow = new QWidget(thresholdGroup);
    auto *schemeRowLayout = new QHBoxLayout(schemeRow);
    schemeRowLayout->setContentsMargins(0, 0, 0, 0);
    schemeRowLayout->addWidget(thresholdSchemeCombo, 1);
    schemeRowLayout->addWidget(newSchemeButton);
    schemeRowLayout->addWidget(editSchemeButton);
    schemeRowLayout->addWidget(deleteSchemeButton);
    thresholdLayout->addWidget(schemeRow);
    rootLayout->addWidget(thresholdGroup);

    const auto selectedPalette = [&] (int &mode, QColor &start, QColor &end) {
        const int data = paletteCombo->currentData().toInt();
        if (data >= 100) {
            const int index = data - 100;
            mode = BScanWidget::CustomPalette;
            if (index >= 0 && index < customPalettes.size()) {
                start = customPalettes.at(index).startColor;
                end = customPalettes.at(index).endColor;
            }
        } else {
            mode = data;
        }
    };

    const auto refreshPreview = [&] {
        if (m_colorRuleMode == ScanPalette::ThresholdBandsColorRule) {
            preview->setPixmap(thresholdPreviewPixmap(
                m_thresholdBands, ScanPalette::PercentageThresholdValues, 560, 36));
        } else {
            preview->setPixmap(palettePreviewPixmap(
                m_paletteMode, m_customPaletteStart, m_customPaletteEnd,
                m_paletteLower, m_paletteUpper, m_paletteGamma, 560, 36));
        }
    };

    const auto applyFromControls = [&] {
        int mode = BScanWidget::GrayscalePalette;
        QColor customStart = m_customPaletteStart;
        QColor customEnd = m_customPaletteEnd;
        selectedPalette(mode, customStart, customEnd);
        m_paletteMode = mode;
        m_paletteScaleMode = valueScaleCombo->currentData().toInt();
        m_paletteFixedMaximum = fixedMaximumSpin->value();
        m_paletteUpper = qMax(1.0, upperSpin->value());
        m_paletteLower = qBound(0.0, lowerSpin->value(), m_paletteUpper - 0.1);
        m_paletteGamma = gammaSpin->value();
        m_customPaletteStart = customStart;
        m_customPaletteEnd = customEnd;
        m_colorRuleMode = colorRuleCombo->currentData().toInt();
        m_thresholdBands = workingBands.isEmpty() ? BScanWidget::defaultThresholdColorBands()
                                                  : workingBands;
        fixedMaximumSpin->setEnabled(
            m_paletteScaleMode == BScanWidget::FixedFullScale);
        refreshPreview();
        applyPaletteSettings();
    };

    const auto updateRuleUi = [&] {
        const bool threshold = colorRuleCombo->currentData().toInt()
                               == ScanPalette::ThresholdBandsColorRule;
        continuousGroup->setEnabled(!threshold);
        thresholdGroup->setEnabled(threshold);
    };

    const auto loadSchemeToWorking = [&](const ThresholdPaletteScheme &scheme) {
        workingStart = scheme.startValue;
        workingEnd = scheme.endValue;
        workingStep = scheme.stepValue;
        workingThresholdPaletteMode = scheme.paletteMode;
        workingThresholdCustomStart = scheme.customStart;
        workingThresholdCustomEnd = scheme.customEnd;
        workingBands = scheme.bands;
    };

    const auto schemeFromWorking = [&](const QString &id, const QString &name) {
        ThresholdPaletteScheme scheme;
        scheme.id = id;
        scheme.name = name;
        scheme.startValue = workingStart;
        scheme.endValue = workingEnd;
        scheme.stepValue = workingStep;
        scheme.paletteMode = workingThresholdPaletteMode;
        scheme.customStart = workingThresholdCustomStart;
        scheme.customEnd = workingThresholdCustomEnd;
        scheme.bands = workingBands;
        return scheme;
    };

    // 自定义色带管理器：连续渐变与阈值分段共用，parent 决定它挂在哪个模态窗口下。
    const auto openCustomPaletteManager = [&](QWidget *parent) {
        QDialog manager(parent);
        manager.setWindowTitle(QStringLiteral("自定义色带"));
        manager.setModal(true);
        manager.setMinimumSize(480, 360);
        auto *managerLayout = new QVBoxLayout(&manager);
        auto *paletteList = new QListWidget(&manager);
        managerLayout->addWidget(paletteList, 1);
        const auto reloadList = [&] {
            paletteList->clear();
            for (const CustomPaletteEntry &entry : customPalettes)
                paletteList->addItem(entry.name);
        };
        reloadList();
        auto *managerButtons = new QHBoxLayout;
        auto *newPalette = new QPushButton(QStringLiteral("新建"), &manager);
        auto *deletePalette = new QPushButton(QStringLiteral("删除色带"), &manager);
        auto *closeManager = new QPushButton(QStringLiteral("关闭"), &manager);
        managerButtons->addWidget(newPalette);
        managerButtons->addWidget(deletePalette);
        managerButtons->addStretch(1);
        managerButtons->addWidget(closeManager);
        managerLayout->addLayout(managerButtons);

        connect(newPalette, &QPushButton::clicked, &manager, [&] {
            QDialog editor(&manager);
            editor.setWindowTitle(QStringLiteral("新建自定义色带"));
            auto *editorLayout = new QVBoxLayout(&editor);
            auto *editorForm = new QFormLayout;
            auto *nameEdit = new QLineEdit(nextCustomPaletteName(customPalettes), &editor);
            QColor startColor(0, 8, 70);
            QColor endColor(255, 255, 255);
            auto *startButton = new QPushButton(&editor);
            auto *endButton = new QPushButton(&editor);
            const auto styleColorButton = [] (QPushButton *button, const QColor &color) {
                const int luminance = qRound(0.299 * color.red()
                                             + 0.587 * color.green()
                                             + 0.114 * color.blue());
                button->setText(color.name(QColor::HexRgb).toUpper());
                button->setStyleSheet(
                    QStringLiteral("QPushButton { background:%1; color:%2; "
                                   "border:1px solid #7b8794; padding:6px; }")
                        .arg(color.name(QColor::HexRgb),
                             luminance < 135 ? QStringLiteral("white")
                                             : QStringLiteral("black")));
            };
            styleColorButton(startButton, startColor);
            styleColorButton(endButton, endColor);
            editorForm->addRow(QStringLiteral("名称："), nameEdit);
            editorForm->addRow(QStringLiteral("起始颜色："), startButton);
            editorForm->addRow(QStringLiteral("结束颜色："), endButton);
            editorLayout->addLayout(editorForm);
            auto *customPreview = new QLabel(&editor);
            customPreview->setFixedHeight(38);
            customPreview->setFrameShape(QFrame::StyledPanel);
            customPreview->setScaledContents(true);
            editorLayout->addWidget(customPreview);
            const auto updateCustomPreview = [&] {
                customPreview->setPixmap(palettePreviewPixmap(
                    BScanWidget::CustomPalette, startColor, endColor,
                    0.0, 100.0, 1.0, 420, 34));
            };
            updateCustomPreview();
            connect(startButton, &QPushButton::clicked, &editor, [&] {
                const QColor selected = QColorDialog::getColor(
                    startColor, &editor, QStringLiteral("选择起始颜色"));
                if (!selected.isValid())
                    return;
                startColor = selected;
                styleColorButton(startButton, startColor);
                updateCustomPreview();
            });
            connect(endButton, &QPushButton::clicked, &editor, [&] {
                const QColor selected = QColorDialog::getColor(
                    endColor, &editor, QStringLiteral("选择结束颜色"));
                if (!selected.isValid())
                    return;
                endColor = selected;
                styleColorButton(endButton, endColor);
                updateCustomPreview();
            });
            auto *editorButtons = new QDialogButtonBox(
                QDialogButtonBox::Save | QDialogButtonBox::Cancel, &editor);
            editorButtons->button(QDialogButtonBox::Save)->setText(QStringLiteral("保存"));
            editorButtons->button(QDialogButtonBox::Cancel)->setText(QStringLiteral("取消"));
            connect(editorButtons, &QDialogButtonBox::accepted, &editor, &QDialog::accept);
            connect(editorButtons, &QDialogButtonBox::rejected, &editor, &QDialog::reject);
            editorLayout->addWidget(editorButtons);
            if (editor.exec() != QDialog::Accepted)
                return;
            const QString name = nameEdit->text().trimmed();
            if (name.isEmpty()) {
                QMessageBox::warning(&manager, QStringLiteral("自定义色带"),
                                     QStringLiteral("请输入名称。"));
                return;
            }
            CustomPaletteEntry entry;
            entry.name = name;
            entry.startColor = startColor;
            entry.endColor = endColor;
            customPalettes.append(entry);
            saveCustomPalettes(customPalettes);
            refillPaletteCombo();
            reloadList();
        });
        connect(deletePalette, &QPushButton::clicked, &manager, [&] {
            const int row = paletteList->currentRow();
            if (row < 0 || row >= customPalettes.size()) {
                QMessageBox::information(&manager, QStringLiteral("自定义色带"),
                                         QStringLiteral("请先选择一个自定义色带。"));
                return;
            }
            if (QMessageBox::question(
                    &manager, QStringLiteral("自定义色带"),
                    QStringLiteral("确定删除“%1”吗？").arg(customPalettes.at(row).name))
                != QMessageBox::Yes) {
                return;
            }
            customPalettes.removeAt(row);
            saveCustomPalettes(customPalettes);
            refillPaletteCombo();
            reloadList();
            applyFromControls();
        });
        connect(closeManager, &QPushButton::clicked, &manager, &QDialog::accept);
        manager.exec();
    };

    // 分段设置编辑弹窗
    const auto openBandEditor = [&]() -> bool {
        QDialog editor(&dialog);
        editor.setWindowTitle(QStringLiteral("分段设置"));
        editor.setModal(true);
        editor.setMinimumSize(560, 560);
        auto *editorLayout = new QVBoxLayout(&editor);

        auto *startSpin = new QDoubleSpinBox(&editor);
        auto *endSpin = new QDoubleSpinBox(&editor);
        auto *stepSpin = new QDoubleSpinBox(&editor);
        for (QDoubleSpinBox *spin : {startSpin, endSpin, stepSpin}) {
            spin->setRange(0.0, 100.0);
            spin->setDecimals(1);
            spin->setSingleStep(1.0);
            spin->setSuffix(QStringLiteral(" %"));
        }
        startSpin->setValue(workingStart);
        endSpin->setValue(workingEnd);
        stepSpin->setMinimum(0.001);
        stepSpin->setValue(workingStep);

        auto *thresholdPaletteCombo = new QComboBox(&editor);
        const auto populateThresholdPalette = [&](int selectData) {
            const QSignalBlocker blocker(thresholdPaletteCombo);
            thresholdPaletteCombo->clear();
            thresholdPaletteCombo->addItem(QStringLiteral("默认热力"), BScanWidget::HeatPalette);
            thresholdPaletteCombo->addItem(QStringLiteral("黑-灰-白"), BScanWidget::GrayscalePalette);
            thresholdPaletteCombo->addItem(QStringLiteral("TOFD 灰阶"), BScanWidget::TofdPalette);
            for (int i = 0; i < customPalettes.size(); ++i)
                thresholdPaletteCombo->addItem(customPalettes.at(i).name, 100 + i);
            thresholdPaletteCombo->setCurrentIndex(qMax(
                0, thresholdPaletteCombo->findData(selectData)));
        };
        populateThresholdPalette(workingThresholdPaletteMode);
        if (workingThresholdPaletteMode == BScanWidget::CustomPalette) {
            for (int i = 0; i < customPalettes.size(); ++i) {
                if (customPalettes.at(i).startColor == workingThresholdCustomStart
                    && customPalettes.at(i).endColor == workingThresholdCustomEnd) {
                    thresholdPaletteCombo->setCurrentIndex(
                        thresholdPaletteCombo->findData(100 + i));
                    break;
                }
            }
        }

        auto *thresholdCustomPaletteButton = new QPushButton(QStringLiteral("自定义色带"), &editor);
        auto *thresholdPaletteRow = new QWidget(&editor);
        auto *thresholdPaletteRowLayout = new QHBoxLayout(thresholdPaletteRow);
        thresholdPaletteRowLayout->setContentsMargins(0, 0, 0, 0);
        thresholdPaletteRowLayout->setSpacing(6);
        thresholdPaletteRowLayout->addWidget(thresholdPaletteCombo, 1);
        thresholdPaletteRowLayout->addWidget(thresholdCustomPaletteButton);
        connect(thresholdCustomPaletteButton, &QPushButton::clicked, &editor, [&] {
            const int current = thresholdPaletteCombo->currentData().toInt();
            openCustomPaletteManager(&editor);
            populateThresholdPalette(current);
        });

        auto *generateButton = new QPushButton(QStringLiteral("自动生成分段"), &editor);
        auto *form = new QFormLayout;
        form->addRow(QStringLiteral("起始值："), pa1664::ui::paramSliderField(startSpin));
        form->addRow(QStringLiteral("结束值："), pa1664::ui::paramSliderField(endSpin));
        form->addRow(QStringLiteral("分段间隔："), pa1664::ui::paramSliderField(stepSpin));
        form->addRow(QStringLiteral("色带："), thresholdPaletteRow);
        form->addRow(QString(), generateButton);
        editorLayout->addLayout(form);

        auto *bandTable = new QTableWidget(0, 3, &editor);
        bandTable->setHorizontalHeaderLabels(
            {QStringLiteral("下限(%)"), QStringLiteral("上限(%)"), QStringLiteral("固定颜色")});
        bandTable->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
        bandTable->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
        bandTable->horizontalHeader()->setSectionResizeMode(2, QHeaderView::Stretch);
        bandTable->verticalHeader()->setVisible(false);
        bandTable->setSelectionBehavior(QAbstractItemView::SelectRows);
        bandTable->setSelectionMode(QAbstractItemView::SingleSelection);
        bandTable->setEditTriggers(QAbstractItemView::NoEditTriggers);
        bandTable->setMinimumHeight(200);
        editorLayout->addWidget(bandTable, 1);

        auto *statusLabel = new QLabel(&editor);
        statusLabel->setWordWrap(true);
        editorLayout->addWidget(statusLabel);

        auto *editorButtons = new QDialogButtonBox(&editor);
        auto *saveButton = editorButtons->addButton(QStringLiteral("保存"), QDialogButtonBox::AcceptRole);
        auto *cancelButton = editorButtons->addButton(QStringLiteral("取消"), QDialogButtonBox::RejectRole);
        editorLayout->addWidget(editorButtons);

        const auto setColorButton = [](QPushButton *button, const QColor &color) {
            const QColor valid = color.isValid() ? color : QColor(Qt::black);
            button->setProperty("bandColor", valid);
            button->setText(valid.name(QColor::HexRgb).toUpper());
            const int luminance = qRound(0.299 * valid.red()
                                         + 0.587 * valid.green()
                                         + 0.114 * valid.blue());
            button->setStyleSheet(QStringLiteral(
                "QPushButton { background:%1; color:%2; border:1px solid #7b8794; padding:4px; }")
                .arg(valid.name(QColor::HexRgb),
                     luminance < 135 ? QStringLiteral("white") : QStringLiteral("black")));
        };

        const auto readBands = [&] {
            QVector<ScanPalette::ThresholdColorBand> bands;
            bands.reserve(bandTable->rowCount());
            for (int row = 0; row < bandTable->rowCount(); ++row) {
                auto *lower = qobject_cast<QDoubleSpinBox *>(bandTable->cellWidget(row, 0));
                auto *upper = qobject_cast<QDoubleSpinBox *>(bandTable->cellWidget(row, 1));
                auto *colorButton = qobject_cast<QPushButton *>(bandTable->cellWidget(row, 2));
                if (!lower || !upper || !colorButton)
                    continue;
                ScanPalette::ThresholdColorBand band;
                band.lower = lower->value() / 100.0;
                band.upper = upper->value() / 100.0;
                band.color = colorButton->property("bandColor").value<QColor>();
                bands.append(band);
            }
            return bands;
        };

        const auto validateBands = [&](const QVector<ScanPalette::ThresholdColorBand> &bands) {
            if (bands.isEmpty())
                return QStringLiteral("请至少保留一个颜色区间。");
            QVector<ScanPalette::ThresholdColorBand> sorted = bands;
            std::sort(sorted.begin(), sorted.end(),
                      [](const ScanPalette::ThresholdColorBand &l,
                         const ScanPalette::ThresholdColorBand &r) {
                return l.lower < r.lower;
            });
            double previousUpper = -1.0;
            for (int i = 0; i < sorted.size(); ++i) {
                const auto &band = sorted.at(i);
                if (!band.color.isValid())
                    return QStringLiteral("第%1个区间尚未选择有效颜色。").arg(i + 1);
                if (band.upper - band.lower < 0.001)
                    return QStringLiteral("第%1个区间的上限必须大于下限。").arg(i + 1);
                if (band.lower < 0.0 || band.upper > 1.0)
                    return QStringLiteral("百分比分段必须位于0%到100%之间。");
                if (i > 0 && band.lower < previousUpper - 0.000001)
                    return QStringLiteral("颜色区间存在重叠，请调整上下限。");
                previousUpper = qMax(previousUpper, band.upper);
            }
            return QString();
        };

        const auto insertBandRow = [&](int row, double lowerValue, double upperValue,
                                       const QColor &color) {
            const int targetRow = qBound(0, row, bandTable->rowCount());
            bandTable->insertRow(targetRow);
            auto *lower = new QDoubleSpinBox(bandTable);
            auto *upper = new QDoubleSpinBox(bandTable);
            for (QDoubleSpinBox *spin : {lower, upper}) {
                spin->setRange(0.0, 100.0);
                spin->setDecimals(1);
                spin->setSingleStep(1.0);
                spin->setFrame(false);
            }
            lower->setValue(qMax(0.0, lowerValue));
            upper->setValue(qMax(0.0, upperValue));
            auto *colorButton = new QPushButton(bandTable);
            setColorButton(colorButton, color);
            bandTable->setCellWidget(targetRow, 0, lower);
            bandTable->setCellWidget(targetRow, 1, upper);
            bandTable->setCellWidget(targetRow, 2, colorButton);
            bandTable->setRowHeight(targetRow, 34);
            connect(colorButton, &QPushButton::clicked, &editor, [colorButton, &setColorButton] {
                const QColor current = colorButton->property("bandColor").value<QColor>();
                const QColor selected = QColorDialog::getColor(
                    current, nullptr, QStringLiteral("选择区间颜色"));
                if (selected.isValid())
                    setColorButton(colorButton, selected);
            });
        };

        const auto replaceBands = [&](const QVector<ScanPalette::ThresholdColorBand> &bands) {
            bandTable->setRowCount(0);
            for (const auto &band : bands) {
                insertBandRow(bandTable->rowCount(),
                              band.lower * 100.0, band.upper * 100.0, band.color);
            }
            if (bandTable->rowCount() > 0)
                bandTable->selectRow(0);
        };

        const auto generateBands = [&] {
            const double start = startSpin->value();
            const double end = endSpin->value();
            const double step = stepSpin->value();
            if (end <= start || step <= 0.0) {
                QMessageBox::warning(&editor, QStringLiteral("阈值分段"),
                                     QStringLiteral("结束值必须大于起始值，分段间隔必须大于0。"));
                return;
            }
            const int count = qCeil((end - start) / step);
            if (count <= 0 || count > 64) {
                QMessageBox::warning(&editor, QStringLiteral("阈值分段"),
                                     QStringLiteral("自动生成的分段数量必须在1到64之间。"));
                return;
            }
            int paletteData = thresholdPaletteCombo->currentData().toInt();
            int paletteMode = paletteData;
            QColor customStart, customEnd;
            if (paletteData >= 100) {
                const int ci = paletteData - 100;
                paletteMode = BScanWidget::CustomPalette;
                if (ci >= 0 && ci < customPalettes.size()) {
                    customStart = customPalettes.at(ci).startColor;
                    customEnd = customPalettes.at(ci).endColor;
                }
            }
            QVector<ScanPalette::ThresholdColorBand> generated;
            generated.reserve(count + 2);
            if (start > 0.0) {
                ScanPalette::ThresholdColorBand below;
                below.lower = 0.0;
                below.upper = start / 100.0;
                below.color = paletteColorAt(paletteMode, customStart, customEnd, 0.0);
                generated.append(below);
            }
            for (int index = 0; index < count; ++index) {
                ScanPalette::ThresholdColorBand band;
                const double lower = start + index * step;
                const double upper = qMin(end, lower + step);
                band.lower = lower / 100.0;
                band.upper = upper / 100.0;
                band.color = paletteColorAt(paletteMode, customStart, customEnd,
                                            (index + 0.5) / count);
                generated.append(band);
            }
            if (end < 100.0) {
                ScanPalette::ThresholdColorBand above;
                above.lower = end / 100.0;
                above.upper = 1.0;
                above.color = paletteColorAt(paletteMode, customStart, customEnd, 1.0);
                generated.append(above);
            }
            replaceBands(generated);
        };

        replaceBands(workingBands);

        connect(generateButton, &QPushButton::clicked, &editor, generateBands);

        connect(saveButton, &QPushButton::clicked, &editor, [&] {
            const QVector<ScanPalette::ThresholdColorBand> bands = readBands();
            const QString error = validateBands(bands);
            if (!error.isEmpty()) {
                statusLabel->setStyleSheet(QStringLiteral("color:#c0392b; font-weight:600;"));
                statusLabel->setText(error);
                return;
            }
            workingStart = startSpin->value();
            workingEnd = endSpin->value();
            workingStep = stepSpin->value();
            const int paletteData = thresholdPaletteCombo->currentData().toInt();
            if (paletteData >= 100) {
                workingThresholdPaletteMode = BScanWidget::CustomPalette;
                const int ci = paletteData - 100;
                if (ci >= 0 && ci < customPalettes.size()) {
                    workingThresholdCustomStart = customPalettes.at(ci).startColor;
                    workingThresholdCustomEnd = customPalettes.at(ci).endColor;
                }
            } else {
                workingThresholdPaletteMode = paletteData;
            }
            workingBands = bands;
            editor.accept();
        });
        connect(cancelButton, &QPushButton::clicked, &editor, &QDialog::reject);

        return editor.exec() == QDialog::Accepted;
    };

    connect(managePalettes, &QPushButton::clicked, &dialog, [&] {
        openCustomPaletteManager(&dialog);
    });

    connect(valueScaleCombo, &QComboBox::currentIndexChanged,
            &dialog, [&] (int) { applyFromControls(); });
    connect(paletteCombo, &QComboBox::currentIndexChanged,
            &dialog, [&] (int) { applyFromControls(); });
    connect(fixedMaximumSpin, &QDoubleSpinBox::valueChanged,
            &dialog, [&] (double) { applyFromControls(); });
    connect(lowerSpin, &QDoubleSpinBox::valueChanged,
            &dialog, [&] (double) { applyFromControls(); });
    connect(upperSpin, &QDoubleSpinBox::valueChanged,
            &dialog, [&] (double) { applyFromControls(); });
    connect(gammaSpin, &QDoubleSpinBox::valueChanged,
            &dialog, [&] (double) { applyFromControls(); });
    connect(colorRuleCombo, &QComboBox::currentIndexChanged,
            &dialog, [&] (int) { updateRuleUi(); applyFromControls(); });

    connect(newSchemeButton, &QPushButton::clicked, &dialog, [&] {
        bool nameOk = false;
        QString name = QInputDialog::getText(&dialog, QStringLiteral("新建分段方案"),
                                             QStringLiteral("方案名称："),
                                             QLineEdit::Normal, QString(), &nameOk).trimmed();
        if (!nameOk)
            return;
        if (name.isEmpty()) {
            int maxIndex = 0;
            for (const ThresholdPaletteScheme &scheme : thresholdSchemes) {
                if (scheme.name.startsWith(QStringLiteral("方案"))) {
                    bool ok = false;
                    const int index = scheme.name.mid(2).toInt(&ok);
                    if (ok)
                        maxIndex = qMax(maxIndex, index);
                }
            }
            name = QStringLiteral("方案%1").arg(maxIndex + 1);
        }
        workingStart = 0.0;
        workingEnd = 100.0;
        workingStep = 20.0;
        workingThresholdPaletteMode = BScanWidget::HeatPalette;
        workingBands = BScanWidget::defaultThresholdColorBands();
        if (!openBandEditor())
            return;
        ThresholdPaletteScheme scheme = schemeFromWorking(
            QUuid::createUuid().toString(QUuid::WithoutBraces), name);
        thresholdSchemes.append(scheme);
        saveThresholdPaletteSchemes(thresholdSchemes);
        thresholdSchemeCombo->addItem(scheme.name, scheme.id);
        thresholdSchemeCombo->setCurrentIndex(thresholdSchemeCombo->count() - 1);
        applyFromControls();
    });
    connect(editSchemeButton, &QPushButton::clicked, &dialog, [&] {
        const QString id = thresholdSchemeCombo->currentData().toString();
        int schemeIndex = -1;
        for (int i = 0; i < thresholdSchemes.size(); ++i) {
            if (thresholdSchemes.at(i).id == id) { schemeIndex = i; break; }
        }
        if (schemeIndex < 0) {
            newSchemeButton->click();
            return;
        }
        loadSchemeToWorking(thresholdSchemes.at(schemeIndex));
        if (!openBandEditor())
            return;
        thresholdSchemes[schemeIndex] = schemeFromWorking(
            id, thresholdSchemes.at(schemeIndex).name);
        saveThresholdPaletteSchemes(thresholdSchemes);
        applyFromControls();
    });
    connect(deleteSchemeButton, &QPushButton::clicked, &dialog, [&] {
        const QString id = thresholdSchemeCombo->currentData().toString();
        for (int i = 0; i < thresholdSchemes.size(); ++i) {
            if (thresholdSchemes.at(i).id != id)
                continue;
            if (QMessageBox::question(&dialog, QStringLiteral("删除分段方案"),
                                      QStringLiteral("确定删除“%1”吗？")
                                          .arg(thresholdSchemes.at(i).name))
                != QMessageBox::Yes) {
                return;
            }
            thresholdSchemes.removeAt(i);
            saveThresholdPaletteSchemes(thresholdSchemes);
            thresholdSchemeCombo->removeItem(thresholdSchemeCombo->currentIndex());
            thresholdSchemeCombo->setCurrentIndex(0);
            return;
        }
    });
    connect(thresholdSchemeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            &dialog, [&](int) {
        const QString id = thresholdSchemeCombo->currentData().toString();
        deleteSchemeButton->setEnabled(!id.isEmpty());
        for (const ThresholdPaletteScheme &scheme : thresholdSchemes) {
            if (scheme.id == id) {
                loadSchemeToWorking(scheme);
                applyFromControls();
                return;
            }
        }
        deleteSchemeButton->setEnabled(false);
    });

    auto *buttons = new QDialogButtonBox(
        QDialogButtonBox::Ok | QDialogButtonBox::Cancel
            | QDialogButtonBox::RestoreDefaults,
        &dialog);
    buttons->button(QDialogButtonBox::Ok)->setText(QStringLiteral("应用"));
    buttons->button(QDialogButtonBox::Cancel)->setText(QStringLiteral("取消"));
    buttons->button(QDialogButtonBox::RestoreDefaults)->setText(QStringLiteral("恢复默认"));
    connect(buttons, &QDialogButtonBox::accepted, &dialog, [&] {
        settings.setValue(QStringLiteral("palette/activeThresholdSchemeId"),
                          thresholdSchemeCombo->currentData().toString());
        dialog.accept();
    });
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    connect(buttons->button(QDialogButtonBox::RestoreDefaults), &QPushButton::clicked,
            &dialog, [&] {
                colorRuleCombo->setCurrentIndex(
                    colorRuleCombo->findData(ScanPalette::ContinuousColorRule));
                valueScaleCombo->setCurrentIndex(
                    valueScaleCombo->findData(BScanWidget::DynamicScale));
                paletteCombo->setCurrentIndex(
                    paletteCombo->findData(BScanWidget::TofdPalette));
                fixedMaximumSpin->setValue(100.0);
                lowerSpin->setValue(0.0);
                upperSpin->setValue(100.0);
                gammaSpin->setValue(1.0);
                workingStart = 0.0;
                workingEnd = 100.0;
                workingStep = 20.0;
                workingThresholdPaletteMode = BScanWidget::HeatPalette;
                workingBands = BScanWidget::defaultThresholdColorBands();
                updateRuleUi();
                applyFromControls();
            });
    rootLayout->addWidget(buttons);

    updateRuleUi();
    applyFromControls();
    if (dialog.exec() != QDialog::Accepted) {
        m_paletteMode = originalMode;
        m_paletteScaleMode = originalScaleMode;
        m_paletteFixedMaximum = originalFixedMaximum;
        m_paletteLower = originalLower;
        m_paletteUpper = originalUpper;
        m_paletteGamma = originalGamma;
        m_customPaletteStart = originalCustomStart;
        m_customPaletteEnd = originalCustomEnd;
        m_colorRuleMode = originalColorRuleMode;
        m_thresholdBands = originalBands;
        applyPaletteSettings();
    }
}

void MainWindow::openRemoteDesktop()
{
    if (m_remoteDesktopProcess && m_remoteDesktopProcess->state() != QProcess::NotRunning) {
        showMessage(QStringLiteral("远程桌面已经在运行。"), false);
        return;
    }

    QSettings settings;
    QString executable = settings.value(QStringLiteral("remoteDesktop/executablePath"))
                             .toString().trimmed();
    const QString appDir = QCoreApplication::applicationDirPath();
    const QStringList candidates = {
        QDir(appDir).filePath(QStringLiteral("RemoteDesktop/LanRemoteQt.exe")),
        QDir(appDir).filePath(QStringLiteral("LanRemoteQt.exe")),
        QStandardPaths::findExecutable(QStringLiteral("LanRemoteQt.exe"))
    };
    if (executable.isEmpty() || !QFileInfo::exists(executable)) {
        executable.clear();
        for (const QString &candidate : candidates) {
            if (!candidate.isEmpty() && QFileInfo::exists(candidate)) {
                executable = QFileInfo(candidate).absoluteFilePath();
                break;
            }
        }
    }
    if (executable.isEmpty()) {
        executable = QFileDialog::getOpenFileName(
            this, QStringLiteral("选择 LanRemoteQt 远程桌面程序"), appDir,
            QStringLiteral("远程桌面 (LanRemoteQt.exe);;可执行程序 (*.exe)"));
    }
    if (executable.isEmpty())
        return;
    if (QFileInfo(executable).fileName().compare(QStringLiteral("LanRemoteQt.exe"),
                                                Qt::CaseInsensitive) != 0) {
        showMessage(QStringLiteral("请选择 LanRemoteQt.exe。"), true);
        return;
    }

    settings.setValue(QStringLiteral("remoteDesktop/executablePath"), executable);
    if (!m_remoteDesktopProcess) {
        m_remoteDesktopProcess = new QProcess(this);
        connect(m_remoteDesktopProcess, &QProcess::errorOccurred, this,
                [this](QProcess::ProcessError) {
                    showMessage(QStringLiteral("远程桌面启动失败：%1")
                                    .arg(m_remoteDesktopProcess->errorString()), true);
                });
        connect(m_remoteDesktopProcess,
                qOverload<int, QProcess::ExitStatus>(&QProcess::finished), this,
                [this](int exitCode, QProcess::ExitStatus status) {
                    if (status == QProcess::CrashExit)
                        showMessage(QStringLiteral("远程桌面异常退出（%1）。").arg(exitCode), true);
                });
    }
    m_remoteDesktopProcess->setProgram(executable);
    m_remoteDesktopProcess->setWorkingDirectory(QFileInfo(executable).absolutePath());
    m_remoteDesktopProcess->start();
    showMessage(QStringLiteral("正在启动远程桌面；PA-1664 本机控制接口已就绪。"), false);
}

void MainWindow::openRobotControl()
{
    if (m_robotWindow && m_robotPanel
        && m_robotWindow->centralWidget() == m_robotPanel) {
        m_robotWindow->show();
        m_robotWindow->raise();
        m_robotWindow->activateWindow();
    } else if (m_workspace && m_robotPanel) {
        m_workspace->setCurrentWidget(m_robotPanel);
    }
    showMessage(QStringLiteral("已切换到小车运动控制页面。"), false);
}

void MainWindow::connectDevice()
{
    if (m_remoteMode) {
        const QJsonObject device =
            m_remoteStatus.value(QStringLiteral("device")).toObject();
        if (device.value(QStringLiteral("serviceConnected")).toBool())
            m_remoteUltrasound->disconnectDevice();
        else
            m_remoteUltrasound->connectDevice(m_address->text().trimmed(),
                                              m_deviceId->value());
        return;
    }
    if (m_device->serviceConnected()) {
        m_device->disconnectDevice();
        return;
    }
    m_device->connectDevice(m_address->text().trimmed(), m_deviceId->value());
}

void MainWindow::setScanSessionActive(bool active)
{
    m_waitingForTrackingStart = false;
    if (!active && m_robotPanel)
        m_robotPanel->stopAutoCorrection();
    const bool capturing = m_remoteMode
        ? m_remoteStatus.value(QStringLiteral("device")).toObject()
              .value(QStringLiteral("capturing")).toBool()
        : (m_device && m_device->capturing());
    if (active && !capturing) {
        showMessage(QStringLiteral("请先点击“开始采集”，硬件产生实时数据后再启动扫描缓存。"), true);
        return;
    }
    if (m_scanSessionActive == active) {
        updateStatus();
        return;
    }

    {
        QMutexLocker locker(&m_pendingScanMutex);
        m_pendingScanFrames.clear();
        m_pendingScanScores.clear();
        m_pendingScanOrder.clear();
        m_pendingScanBytes = 0;
        m_pendingScanPeakBytes = 0;
        m_pendingScanDropped = 0;
        m_pendingScanDeviceId = -1;
    }
    m_drainScanFrames.clear();
    m_drainScanScores.clear();
    m_drainScanOrder.clear();
    m_drainScanBytes = 0;
    m_drainScanDeviceId = -1;

    m_scanSessionActive = active;
    m_scanCachingPaused = false;
    if (m_robotPanel)
        m_robotPanel->setAutoCorrectionPaused(false);
    if (active) {
        // 新的一次缓存会话：先清掉上一次的 B 扫、路径图和 A 扫缓存，再启用缓存，
        // 避免新数据叠加在旧图像/旧缓存之上。
        clearAllScanHistories();
        emit waveformCacheReset();
        // Delay ultrasound start until auto-correction tracking phase begins
        m_waitingForTrackingStart = true;
        emit waveformCachingChanged(false);
        // 点击右侧“启动”即自动开启 B 扫和编码器路径记录，并切到 B 扫成像视图。
        m_groupScanModes[currentGroupId()] |= 0x6;
        setScanView(1);
        updateDecoderSettings();
        showMessage(QStringLiteral("已准备扫描缓存，等待小车自动纠偏跟踪开始后同步启动超声采集。"), false);
    } else {
        // 点击右侧“停止”即自动关闭 B 扫和路径记录；已采集的图像保留供查看。
        m_groupScanModes[currentGroupId()] &= ~0x6;
        updateDecoderSettings();
        emit waveformCachingChanged(false);
        showMessage(QStringLiteral("扫描缓存已停止，实时 A 扫采集继续运行。"), false);
    }
    updateStatus();
}

void MainWindow::setScanCachingPaused(bool paused)
{
    if (!m_scanSessionActive)
        return;
    if (m_scanCachingPaused == paused) {
        updateStatus();
        return;
    }
    m_scanCachingPaused = paused;
    // 暂停不自动切视图；继续时若还在 E 扫则切回 B 扫继续成像。
    if (!paused)
        setScanView(1);
    if (m_robotPanel)
        m_robotPanel->setAutoCorrectionPaused(paused);

    // 如果正在等待跟踪阶段开始，即使用户点击继续也不立即启动超声采集
    // 需要等待 autoCorrectionTrackingStarted 信号触发
    if (!paused && m_waitingForTrackingStart) {
        showMessage(QStringLiteral("扫描缓存已继续，等待自动纠偏进入跟踪阶段后同步启动超声采集。"), false);
    } else {
        emit waveformCachingChanged(!paused);
        showMessage(paused ? QStringLiteral("扫描缓存已暂停，点击【继续】接着当前会话追加保存。")
                           : QStringLiteral("扫描缓存已继续，接着当前会话追加保存。"), false);
    }
    updateStatus();
}

void MainWindow::startAcquisitionFromUi()
{
    m_reviewingScanWaveform = false;
    if (m_aScan)
        m_aScan->setReviewCursor(0.0, false);
    if (m_remoteMode)
        m_remoteUltrasound->startAcquisition();
    else
        m_device->start();
    showMessage(QStringLiteral("已请求开始超声采集；扫描缓存需另行点击“启动”。"), false);
}

void MainWindow::acceptDecodedFrame(DecodedFrame frame, int groupId, int deviceId)
{
    const int expectedDeviceId = m_remoteMode ? 0 : m_deviceId->value();
    if (deviceId != expectedDeviceId)
        return;
    if (m_parameters)
        m_parameters->setLiveEncoderCounts(frame.tail.encoder[0], frame.tail.encoder[1]);
    m_groupLastFrames.insert(groupId, frame);
    if (groupId != currentGroupId())
        return;
    m_lastFrame = std::move(frame);
    renderCurrentFrame(true);
}

void MainWindow::updateDecoderSettings()
{
    if (!m_beam || !m_cPrecision)
        return;

    const int logicalGroupId = currentGroupId();
    int pointCount = 1024;
    int beamCount = 1;
    int amplitudeScale = 4096;
    if (m_remoteMode) {
        const QJsonObject device =
            m_remoteStatus.value(QStringLiteral("device")).toObject();
        pointCount = qMax(1, device.value(QStringLiteral("pointCount")).toInt(1024));
        beamCount = qMax(1, device.value(QStringLiteral("beamCount")).toInt(1));
        amplitudeScale = qMax(
            1, device.value(QStringLiteral("maxAmplitudeValue")).toInt(4096));
    } else if (m_device && m_device->serviceConnected() &&
               (m_device->captureReady() || m_device->capturing() ||
                m_device->hardwareOnline())) {
        pointCount = qMax(1, m_device->pointCount());
        beamCount = qMax(1, m_device->beamCount());
        amplitudeScale = qMax(1, m_device->maxAmplitudeValue());
    }

    GroupScanSettings group;
    group.groupId = logicalGroupId;
    group.groupOffsetWords = 0;
    group.pointCount = pointCount;
    group.beamCount = beamCount;
    const int requestedModes = m_groupScanModes.value(logicalGroupId, 0);
    group.scanModes = m_scanSessionActive ? requestedModes : (requestedModes & 0x1);
    group.selectedBeam = qBound(0, m_groupSelectedBeam.value(logicalGroupId, 0),
                                beamCount - 1);
    group.amplitudeScale = amplitudeScale;
    group.encoderPrecisionA = encoderCountsPerCellA(logicalGroupId);
    group.encoderPrecisionB = encoderCountsPerCellB(logicalGroupId);
    group.encoderGeometryRevision = m_encoderGeometryRevision;
    auto &parameters = pa1664::remote::UltrasoundParameterService::instance();
    group.rangeStart = parameters.getRangeStart(0);
    group.rangeEnd = parameters.getRangeEnd(0);
    if (group.rangeEnd <= group.rangeStart)
        group.rangeEnd = group.rangeStart + 50.0;

    QVector<GroupScanSettings> settings{group};
    if (m_remoteMode) {
        if (m_remoteUltrasound)
            m_remoteUltrasound->updateDecoderSettings(settings, logicalGroupId);
    } else {
        emit decoderSettingsChanged(std::move(settings), logicalGroupId);
    }
}

void MainWindow::acceptGroupScanBatch(GroupScanFrameBatch frames, int deviceId)
{
    const int expectedDeviceId = m_remoteMode ? 0 : m_deviceId->value();
    if (!m_scanSessionActive || deviceId != expectedDeviceId || frames.isEmpty())
        return;
    if (m_parameters) {
        const PacketTail &tail = frames.constLast().frame.tail;
        m_parameters->setLiveEncoderCounts(tail.encoder[0], tail.encoder[1]);
    }
    QSet<BScanWidget *> touchedBScans;
    QSet<CScanWidget *> changedCScans;
    for (const GroupScanFrame &item : qAsConst(frames)) {
        const double scale = PacketDecoder::amplitudeScale(item.amplitudeScale);
        if (item.triggeredModes & 0x2) {
            BScanWidget *bScan = ensureBScan(item.groupId);
            if (!touchedBScans.contains(bScan)) {
                bScan->beginBatchUpdate();
                touchedBScans.insert(bScan);
            }
            bScan->setRange(item.rangeStart, item.rangeEnd);
            bScan->appendFrameAtColumnDeferred(item.frame, scale,
                                               item.bColumn, 0);
        }
        if (item.triggeredModes & 0x4) {
            CScanWidget *cScan = ensureCScan(item.groupId);
            if (cScan->appendFrameDeferred(item.frame, scale, 0,
                                           item.cGateMask))
                changedCScans.insert(cScan);
        }
        m_groupLastFrames.insert(item.groupId, item.frame);
        if (item.groupId == currentGroupId())
            m_lastFrame = item.frame;
    }

    for (BScanWidget *scan : qAsConst(touchedBScans))
        scan->endBatchUpdate();
    for (CScanWidget *scan : qAsConst(changedCScans)) {
        if (scan->isVisible())
            scan->update();
    }

    if (m_lastFrame.beams.isEmpty())
        return;

    if (m_auxUiClock.elapsed() >= 100) {
        m_auxUiClock.restart();
        if (!m_lastFrame.beams.isEmpty()) {
            int peak = 0;
            for (qint16 sample : m_lastFrame.beams[0])
                peak = qMax(peak, qAbs(int(sample)));
            m_measurements->setText(QStringLiteral("峰值 %1").arg(peak));
        }
        const auto &t = m_lastFrame.tail;
        m_tailInfo->setText(QStringLiteral("帧号 %1%2 | 编码器 A %3 / B %4 / C %5 | 时间戳 %6")
                                .arg(t.frameNumber)
                                .arg(t.frameError ? QStringLiteral("（帧错误）") : QString())
                                .arg(t.encoder[0]).arg(t.encoder[1])
                                .arg(t.encoder[2]).arg(t.timestamp));
        m_encoderStatus->setText(QStringLiteral("编码器 A %1 / B %2")
                                     .arg(t.encoder[0]).arg(t.encoder[1]));
    }
}

void MainWindow::enqueueGroupScanBatch(const GroupScanFrameBatch &frames,
                                       int deviceId)
{
    if (frames.isEmpty())
        return;
    static constexpr qint64 PendingByteCapacity = qint64(64) * 1024 * 1024;
    static constexpr int PendingKeyCapacity = 4096;

    QMutexLocker locker(&m_pendingScanMutex);
    if ((m_pendingScanDeviceId != -1 && m_pendingScanDeviceId != deviceId)
        || (m_drainScanDeviceId != -1 && m_drainScanDeviceId != deviceId)) {
        m_pendingScanFrames.clear();
        m_pendingScanScores.clear();
        m_pendingScanOrder.clear();
        m_pendingScanBytes = 0;
        m_drainScanFrames.clear();
        m_drainScanScores.clear();
        m_drainScanOrder.clear();
        m_drainScanBytes = 0;
        m_drainScanDeviceId = -1;
    }
    m_pendingScanDeviceId = deviceId;

    const auto merge = [this](const GroupScanFrameKey &key,
                              GroupScanFrame item, int score) {
        const qint64 itemBytes = groupScanFrameBytes(item);
        const auto existing = m_pendingScanFrames.find(key);
        if (existing != m_pendingScanFrames.end()) {
            if (score > m_pendingScanScores.value(key, -1)) {
                m_pendingScanBytes -= groupScanFrameBytes(existing.value());
                m_pendingScanBytes += itemBytes;
                m_pendingScanFrames.insert(key, std::move(item));
                m_pendingScanScores.insert(key, score);
                m_pendingScanPeakBytes = qMax(m_pendingScanPeakBytes,
                                              m_pendingScanBytes);
            }
            return;
        }
        while ((m_pendingScanFrames.size() >= PendingKeyCapacity
                || m_pendingScanBytes + itemBytes > PendingByteCapacity)
               && !m_pendingScanOrder.isEmpty()) {
            const GroupScanFrameKey oldest = m_pendingScanOrder.dequeue();
            const auto oldestItem = m_pendingScanFrames.find(oldest);
            if (oldestItem != m_pendingScanFrames.end()) {
                m_pendingScanBytes -= groupScanFrameBytes(oldestItem.value());
                m_pendingScanFrames.erase(oldestItem);
            }
            m_pendingScanScores.remove(oldest);
            ++m_pendingScanDropped;
        }
        if (m_pendingScanFrames.size() >= PendingKeyCapacity
            || m_pendingScanBytes + itemBytes > PendingByteCapacity) {
            ++m_pendingScanDropped;
            return;
        }
        m_pendingScanOrder.enqueue(key);
        m_pendingScanFrames.insert(key, std::move(item));
        m_pendingScanScores.insert(key, score);
        m_pendingScanBytes += itemBytes;
        m_pendingScanPeakBytes = qMax(m_pendingScanPeakBytes,
                                      m_pendingScanBytes);
    };

    for (const GroupScanFrame &source : frames) {
        if ((source.triggeredModes & 0x2) != 0 && source.bColumn >= 0) {
            GroupScanFrame item = source;
            item.triggeredModes = 0x2;
            item.cGateMask = 0;
            merge(scanBKey(item.groupId, item.bColumn), std::move(item),
                  waveformScore(source));
        }
        if ((source.triggeredModes & 0x4) == 0
            || source.frame.measurements.isEmpty())
            continue;
        const BeamMeasurement &measurement = source.frame.measurements.first();
        const int amplitudes[4] = {int(measurement.amplitudeA),
                                   int(measurement.amplitudeB),
                                   int(measurement.amplitudeC),
                                   int(measurement.amplitudeI)};
        for (int gate = 0; gate < 4; ++gate) {
            if ((source.cGateMask & (1 << gate)) == 0)
                continue;
            GroupScanFrame item = source;
            item.triggeredModes = 0x4;
            item.bColumn = -1;
            item.cGateMask = 1 << gate;
            merge(scanCKey(item.groupId, gate, item.cColumn, item.cRow),
                  std::move(item), amplitudes[gate]);
        }
    }
}

void MainWindow::drainPendingGroupScanBatches()
{
    // acceptGroupScanBatch() runs on the GUI thread after this loop. Keep the
    // selected input small enough that the full timer callback remains well
    // below one 60 Hz frame (16.7 ms); 64 frames >= 1.9k frames/s at 33 FPS.
    static constexpr int MaximumDrainFrames = 64;
    static constexpr qint64 DrainBudgetNs = 3000000;
    QElapsedTimer drainClock;
    drainClock.start();
    if (m_scanUiTimerClock.isValid())
        m_lastScanUiGapMs = m_scanUiTimerClock.restart();
    else
        m_scanUiTimerClock.start();

    if (m_drainScanOrder.isEmpty()) {
        QMutexLocker locker(&m_pendingScanMutex);
        if (!m_pendingScanOrder.isEmpty()) {
            m_drainScanFrames.swap(m_pendingScanFrames);
            m_drainScanScores.swap(m_pendingScanScores);
            m_drainScanOrder.swap(m_pendingScanOrder);
            m_drainScanBytes = m_pendingScanBytes;
            m_pendingScanBytes = 0;
            m_drainScanDeviceId = m_pendingScanDeviceId;
            m_pendingScanDeviceId = -1;
        }
    }
    if (m_drainScanOrder.isEmpty()) {
        m_lastDrainDurationUs = drainClock.nsecsElapsed() / 1000;
        return;
    }

    GroupScanFrameBatch batch;
    batch.reserve(qMin(MaximumDrainFrames, m_drainScanOrder.size()));
    while (!m_drainScanOrder.isEmpty()
           && batch.size() < MaximumDrainFrames
           && drainClock.nsecsElapsed() < DrainBudgetNs) {
        const GroupScanFrameKey key = m_drainScanOrder.dequeue();
        const auto it = m_drainScanFrames.find(key);
        if (it == m_drainScanFrames.end()) {
            m_drainScanScores.remove(key);
            continue;
        }
        GroupScanFrame item = std::move(it.value());
        m_drainScanBytes -= groupScanFrameBytes(item);
        batch.append(std::move(item));
        m_drainScanFrames.erase(it);
        m_drainScanScores.remove(key);
    }
    m_lastDrainDurationUs = drainClock.nsecsElapsed() / 1000;
    if (!batch.isEmpty()) {
        QElapsedTimer acceptClock;
        acceptClock.start();
        acceptGroupScanBatch(std::move(batch), m_drainScanDeviceId);
        m_lastAcceptDurationUs = acceptClock.nsecsElapsed() / 1000;
    }
    if (m_drainScanOrder.isEmpty()) {
        m_drainScanBytes = 0;
        m_drainScanDeviceId = -1;
    }

    if (m_scanUiTelemetryClock.elapsed() >= 1000) {
        m_scanUiTelemetryClock.restart();
        qsizetype pendingDepth = 0;
        qint64 pendingBytes = 0;
        quint64 dropped = 0;
        {
            QMutexLocker locker(&m_pendingScanMutex);
            pendingDepth = m_pendingScanOrder.size();
            pendingBytes = m_pendingScanBytes;
            dropped = m_pendingScanDropped;
        }
        qInfo().noquote()
            << QStringLiteral("SCAN_UI_TELEMETRY pending=%1/%2 bytes=%3/%4 "
                              "dropped=%5 peakBytes=%6 drainUs=%7 acceptUs=%8 "
                              "timerGapMs=%9 decoderDrop=%10")
                   .arg(pendingDepth)
                   .arg(m_drainScanOrder.size())
                   .arg(pendingBytes)
                   .arg(m_drainScanBytes)
                   .arg(dropped)
                   .arg(m_pendingScanPeakBytes)
                   .arg(m_lastDrainDurationUs)
                   .arg(m_lastAcceptDurationUs)
                   .arg(m_lastScanUiGapMs)
                   .arg(m_remoteMode
                              ? static_cast<quint64>(m_remoteStatus
                                    .value(QStringLiteral("device")).toObject()
                                    .value(QStringLiteral("scanDropped")).toDouble())
                              : (m_device ? m_device->cScanDroppedPackets() : 0));
    }
}

void MainWindow::renderCurrentFrame(bool newlyAcquired)
{
    const int sourceBeamCount = m_lastFrame.sourceBeamCount > 0
                                    ? m_lastFrame.sourceBeamCount
                                    : qMax(m_lastFrame.beams.size(), m_lastFrame.measurements.size());
    if (sourceBeamCount <= 0) return;
    m_beam->setMaximum(sourceBeamCount);
    pa1664::ui::refreshParamSlider(m_beam);
    const int index = m_lastFrame.selectedSourceBeam >= 0
                          ? 0
                          : qBound(0, m_beam->value() - 1, sourceBeamCount - 1);
    const int maximumAmplitude = m_remoteMode
        ? m_remoteStatus.value(QStringLiteral("device")).toObject()
              .value(QStringLiteral("maxAmplitudeValue")).toInt(4096)
        : (m_device ? m_device->maxAmplitudeValue() : 4096);
    const double scale = PacketDecoder::amplitudeScale(maximumAmplitude);
    if (m_aScan->isVisible() && index < m_lastFrame.beams.size())
        m_aScan->setWaveform(m_lastFrame.beams[index], scale, m_rangeStart, m_rangeEnd);
    if (newlyAcquired) {
        // E-scan decoding deliberately produces a ready-to-paint image without
        // retaining every beam waveform.  Requiring beams here discarded those
        // valid E-scan frames and left the widget on "waiting for data".
        if (!m_lastFrame.eScanImage.isNull() || !m_lastFrame.beams.isEmpty())
            m_eScan->setFrame(m_lastFrame, scale);
    }
    // Text shaping/layout for rapidly changing labels is surprisingly costly
    // on the GUI thread and adds no value at waveform refresh speed.  Keep the
    // waveform at 60 Hz while updating numeric diagnostics at 10 Hz.
    if (newlyAcquired && m_auxUiClock.elapsed() >= 100) {
        m_auxUiClock.restart();
        if (index < m_lastFrame.beams.size()) {
            int peak = 0;
            for (qint16 sample : m_lastFrame.beams[index])
                peak = qMax(peak, qAbs(int(sample)));
            m_measurements->setText(QStringLiteral("峰值 %1").arg(peak));
        }
        const auto &t = m_lastFrame.tail;
        m_tailInfo->setText(QStringLiteral("帧号 %1%2 | 编码器 A %3 / B %4 / C %5 | 时间戳 %6")
                                .arg(t.frameNumber).arg(t.frameError ? QStringLiteral("（帧错误）") : QString())
                                .arg(t.encoder[0]).arg(t.encoder[1]).arg(t.encoder[2]).arg(t.timestamp));
        m_encoderStatus->setText(QStringLiteral("编码器 A %1 / B %2")
                                     .arg(t.encoder[0]).arg(t.encoder[1]));
    }
}

void MainWindow::stopAcquisition()
{
    if (m_remoteMode) {
        if (m_remoteUltrasound) m_remoteUltrasound->stopAcquisition();
        return;
    }
    if (m_device) m_device->stop();
}

void MainWindow::refreshGeometry()
{
    if (m_remoteMode) {
        if (m_remoteUltrasound) m_remoteUltrasound->refreshGeometry();
        return;
    }
    if (m_device) m_device->refreshGeometry();
}

void MainWindow::applyRemoteStatus(const QJsonObject &status)
{
    m_remoteStatus = status;
    const QJsonObject device = status.value(QStringLiteral("device")).toObject();
    const bool serviceConnected =
        device.value(QStringLiteral("serviceConnected")).toBool();
    const bool capturing = device.value(QStringLiteral("capturing")).toBool();
    const bool captureReady = device.value(QStringLiteral("captureReady")).toBool();
    const bool hardwareOnline =
        device.value(QStringLiteral("hardwareOnline")).toBool();
    m_decoderSdkReady = serviceConnected && (captureReady || capturing || hardwareOnline);
    if (m_decoderSdkReady) {
        updateDecoderSettings();
        if (!m_parameterSnapshotReady) {
            pa1664::remote::UltrasoundParameterService::instance().requestSnapshot();
        }
    }
    updateStatus();
}

void MainWindow::updateStatus()
{
    bool connected = false;
    bool online = false;
    bool capturing = false;
    bool startPending = false;
    bool captureReady = false;
    quint64 scanDropped = 0;
    if (m_remoteMode) {
        connected = m_remoteSession && m_remoteSession->isReady() &&
                    m_remoteStatus.value(QStringLiteral("device")).toObject()
                        .value(QStringLiteral("serviceConnected")).toBool();
        const QJsonObject device =
            m_remoteStatus.value(QStringLiteral("device")).toObject();
        online = device.value(QStringLiteral("hardwareOnline")).toBool();
        capturing = device.value(QStringLiteral("capturing")).toBool();
        startPending = device.value(QStringLiteral("startPending")).toBool();
        captureReady = device.value(QStringLiteral("captureReady")).toBool();
        scanDropped = static_cast<quint64>(
            device.value(QStringLiteral("scanDropped")).toDouble());
    } else if (m_device) {
        connected = m_device->serviceConnected();
        online = m_device->hardwareOnline();
        capturing = m_device->capturing();
        startPending = m_device->startPending();
        captureReady = m_device->captureReady();
        scanDropped = m_device->cScanDroppedPackets();
    }

    m_connect->setText(connected ? QStringLiteral("断开 SDK") : QStringLiteral("连接 SDK"));
    // 远程模式必须把目标地址放在状态栏上：以前只写“等待小车主机”，
    // 地址被写成 127.0.0.1 时和“小车主机没开机”在界面上长得一模一样。
    const QString remoteHost =
        m_remoteSession ? m_remoteSession->host() : QString();
    const QString remoteTarget =
        m_remoteSession
            ? QStringLiteral("%1:%2").arg(remoteHost).arg(m_remoteSession->controlPort())
            : QStringLiteral("未指定地址");
    // 未连接时再区分一次“网络层就不可达”和“主机没起来”：前者本机根本没有
    // 同网段的地址（USB 网卡掉线、网线松了），不是点重连能解决的。
    const bool linkMissing =
        m_remoteMode && !connected && !localSubnetReachable(remoteHost);
    m_serviceStatus->setText(
        m_remoteMode
            ? (connected
                   ? QStringLiteral("● 主机在线 %1 / SDK 已连接").arg(remoteTarget)
                   : (linkMissing
                          ? QStringLiteral("● 网络不通 %1（本机无同网段地址）")
                                .arg(remoteTarget)
                          : QStringLiteral("● 等待小车主机 %1").arg(remoteTarget)))
            : (connected ? QStringLiteral("● SDK 已连接")
                         : QStringLiteral("● SDK 未连接")));
    if (m_remoteMode) {
        m_serviceStatus->setToolTip(
            connected
                ? QStringLiteral("操作台已连上小车主机 %1").arg(remoteTarget)
                : (linkMissing
                       ? QStringLiteral("本机没有与 %1 同网段的地址：USB 网卡未插好、"
                                        "网线松了或网卡被禁用。先恢复本机 IP，"
                                        "再谈重连。")
                             .arg(remoteHost)
                       : QStringLiteral("正在重连 %1。若地址是 127.0.0.1，只有本机运行 "
                                        "PA1664RobotHost 时才有数据；连接小车端请用 "
                                        "--remote <小车IP>:43100 启动。")
                             .arg(remoteTarget)));
    }
    m_serviceStatus->setStyleSheet(
        connected ? "color:#1976d2;font-weight:600"
                  : (linkMissing ? "color:#c62828;font-weight:700"
                                 : "color:#77838f"));
    m_hardwareStatus->setText(
        online ? QStringLiteral("● USB 硬件在线")
               : (capturing ? QStringLiteral("● 等待硬件帧")
                            : (startPending
                                   ? QStringLiteral("● 开始已排队")
                                   : (connected && !captureReady
                                          ? QStringLiteral("● SDK 初始化中")
                                          : QStringLiteral("● 硬件未确认")))));
    m_hardwareStatus->setStyleSheet(
        online ? "color:#159447;font-weight:700"
               : (capturing ? "color:#07a0a0;font-weight:700"
                            : "color:#77838f"));
    if (m_startAction)
        m_startAction->setEnabled(capturing && !m_scanSessionActive);
    if (m_pauseAction) {
        m_pauseAction->setEnabled(m_scanSessionActive);
        m_pauseAction->setText(m_scanCachingPaused ? QStringLiteral("继续")
                                                    : QStringLiteral("暂停"));
    }
    if (m_stopAction)
        m_stopAction->setEnabled(m_scanSessionActive);
    if (m_captureToggle) {
        QSignalBlocker blocker(m_captureToggle);
        m_captureToggle->setValue(capturing || startPending ? 1 : 0);
    }
    m_groupStatus->setText(
        QStringLiteral("参数预设 %1 | 硬件组 0 | 丢弃 %2")
            .arg(currentGroupId())
            .arg(scanDropped));
    m_statusCaptureDetail->setText(
        online ? (m_scanSessionActive
                      ? QStringLiteral("硬件在线，正在采集；扫描缓存已启动")
                      : QStringLiteral("硬件在线，正在采集；扫描缓存未启动"))
               : (capturing ? QStringLiteral("等待硬件帧")
                            : (startPending
                                   ? QStringLiteral("开始已排队")
                                   : (connected && !captureReady
                                          ? QStringLiteral("SDK 初始化中")
                                          : (connected ? QStringLiteral("已连接，未采集")
                                                       : QStringLiteral("未连接"))))));
}

void MainWindow::updateParametersForPlot()
{
    auto &parameters = pa1664::remote::UltrasoundParameterService::instance();
    m_rangeStart = parameters.getRangeStart(0);
    m_rangeEnd = parameters.getRangeEnd(0);
    if (m_rangeEnd <= m_rangeStart)
        m_rangeEnd = m_rangeStart + 50.0;
    m_bScan->setRange(m_rangeStart, m_rangeEnd);
    m_aScan->setBipolar(parameters.getRectifierMode(0) ==
                        RectifierType::Rectifier_RF);
    updateImagingGates();
    refreshGeometry();
    if (!m_lastFrame.beams.isEmpty()) renderCurrentFrame(false);
}

void MainWindow::updateImagingGates()
{
    // 闸门已移除：E/B 扫使用 A 扫完整深度范围，C 扫使用整段峰值幅值（Gate 0）。
    if (m_eScan)
        m_eScan->setImagingGate(true, m_rangeStart, m_rangeEnd,
                                m_rangeStart, m_rangeEnd);
    if (m_bScan)
        m_bScan->setImagingGate(true, m_rangeStart, m_rangeEnd, 0.0);
    if (m_cScan)
        m_cScan->setImagingGate(0, true, 0.0);
}

void MainWindow::setScanView(int index)
{
    if (m_mapTabs)
        m_mapTabs->setCurrentIndex(index);
    // E 扫随视图启停：E 视图开、B 视图关。
    const int groupId = currentGroupId();
    int modes = m_groupScanModes.value(groupId, 0);
    m_groupScanModes[groupId] = index == 0 ? (modes | 0x1) : (modes & ~0x1);
    if (m_eViewButton)
        m_eViewButton->setChecked(index == 0);
    if (m_bViewButton)
        m_bViewButton->setChecked(index == 1);
    updateDecoderSettings();
}

void MainWindow::synchronizeDepthCursor(double depth, bool visible)
{
    if (m_aScan)
        m_aScan->setDepthCursor(depth, visible);
    if (m_eScan)
        m_eScan->setDepthCursor(depth, visible);
    for (BScanWidget *widget : qAsConst(m_bScans)) {
        if (widget)
            widget->setDepthCursor(depth, visible);
    }
}

int MainWindow::currentGroupId() const
{
    return m_activePresetId;
}

int MainWindow::encoderCountsPerCellA(int groupId) const
{
    const double mmPerCell = m_groupEncoderPrecision.value(groupId, 1.0);
    return qMax(1, qRound(mmPerCell / m_encoderMmPerCountA));
}

int MainWindow::encoderCountsPerCellB(int groupId) const
{
    const double mmPerCell = m_groupEncoderPrecision.value(groupId, 1.0);
    return qMax(1, qRound(mmPerCell / m_encoderMmPerCountB));
}

void MainWindow::updateEncoderPrecisionDisplay()
{
    if (!m_cPrecision)
        return;
    const int groupId = currentGroupId();
    const int countsA = encoderCountsPerCellA(groupId);
    const int countsB = encoderCountsPerCellB(groupId);
    m_cPrecision->setToolTip(
        QStringLiteral("设定 %1 mm/格；实际 A：%2 计数/格 = %3 mm/格；实际 B：%4 计数/格 = %5 mm/格")
            .arg(m_groupEncoderPrecision.value(groupId, 1.0), 0, 'f', 2)
            .arg(countsA).arg(countsA * m_encoderMmPerCountA, 0, 'f', 4)
            .arg(countsB).arg(countsB * m_encoderMmPerCountB, 0, 'f', 4));
}

BScanWidget *MainWindow::ensureBScan(int groupId)
{
    BScanWidget *&slot = m_bScans[groupId];
    if (slot)
        return slot;
    auto *widget = new BScanWidget;
    widget->setEncoderPrecision(encoderCountsPerCellA(groupId));
    widget->setMmPerCount(m_encoderMmPerCountA);
    widget->setPaletteMode(m_paletteMode);
    if (m_paletteMode == BScanWidget::CustomPalette)
        widget->setCustomPalette(m_customPaletteStart, m_customPaletteEnd);
    widget->setScaleMode(m_paletteScaleMode);
    widget->setFixedScaleMaximum(m_paletteFixedMaximum);
    widget->setDisplayLevels(m_paletteLower, m_paletteUpper, m_paletteGamma);
    widget->setThresholdColorSettings(m_colorRuleMode, m_thresholdBands,
                                      ScanPalette::PercentageThresholdValues);
    if (m_bScanStack)
        m_bScanStack->addWidget(widget);
    connect(widget, &BScanWidget::columnClicked, this,
            [this, groupId](int column, double depth) {
        emit bWaveformRequested(groupId, column, depth);
    });
    connect(widget, &BScanWidget::depthHovered,
            this, &MainWindow::synchronizeDepthCursor);
    slot = widget;
    return widget;
}

CScanWidget *MainWindow::ensureCScan(int groupId)
{
    CScanWidget *&slot = m_cScans[groupId];
    if (slot)
        return slot;
    auto *widget = new CScanWidget;
    widget->setCompactOverview(true);
    widget->setEncoderPrecision(encoderCountsPerCellA(groupId),
                                encoderCountsPerCellB(groupId));
    widget->setMmPerCount(m_encoderMmPerCountA, m_encoderMmPerCountB);
    if (m_cScanStack)
        m_cScanStack->addWidget(widget);
    connect(widget, &CScanWidget::cellClicked, this,
            [this, groupId](int x, int) {
        BScanWidget *bScan = ensureBScan(groupId);
        bScan->showEncoderCell(x);
        if (groupId == currentGroupId()) {
            m_bScan = bScan;
            if (m_bScanStack)
                m_bScanStack->setCurrentWidget(bScan);
            if (m_mapTabs)
                m_mapTabs->setCurrentIndex(1);
        }
    });
    slot = widget;
    return widget;
}

void MainWindow::selectCurrentGroupViews()
{
    const int groupId = currentGroupId();
    m_bScan = ensureBScan(groupId);
    m_cScan = ensureCScan(groupId);
    if (m_bScanStack)
        m_bScanStack->setCurrentWidget(m_bScan);
    if (m_cScanStack)
        m_cScanStack->setCurrentWidget(m_cScan);
    if (m_groupLastFrames.contains(groupId)) {
        m_lastFrame = m_groupLastFrames.value(groupId);
        renderCurrentFrame(false);
    } else {
        m_lastFrame = DecodedFrame();
        m_aScan->setWaveform(QVector<qint16>(), 1.0, m_rangeStart, m_rangeEnd);
    }
}

void MainWindow::restoreCurrentGroupControls()
{
    const int groupId = currentGroupId();
    if (m_remoteMode) {
        if (!m_groupEncoderPrecision.contains(groupId))
            m_groupEncoderPrecision.insert(groupId, 1.0);
        pa1664::remote::UltrasoundParameterService::instance()
            .requestScanPrecision(groupId);
    } else {
        m_groupEncoderPrecision.insert(
            groupId, ParameterPresetStore::scanPrecisionMmPerCell(groupId));
    }
    m_restoringGroupControls = true;
    m_beam->setValue(m_groupSelectedBeam.value(groupId, 0) + 1);
    m_cPrecision->setValue(m_groupEncoderPrecision.value(groupId, 1.0));
    const int encoderPrecisionA = encoderCountsPerCellA(groupId);
    const int encoderPrecisionB = encoderCountsPerCellB(groupId);
    if (m_bScan)
        m_bScan->setEncoderPrecision(encoderPrecisionA);
    if (m_cScan)
        m_cScan->setEncoderPrecision(encoderPrecisionA, encoderPrecisionB);
    updateEncoderPrecisionDisplay();
    int modes = m_groupScanModes.value(groupId, 0);
    modes = (modes & 0x2) ? (modes | 0x4) : (modes & ~0x4);
    // E 扫随视图启停：E 视图开、B 视图关。
    if (m_mapTabs && m_mapTabs->currentIndex() == 0)
        modes |= 0x1;
    else
        modes &= ~0x1;
    m_groupScanModes[groupId] = modes;
    m_restoringGroupControls = false;
}

void MainWindow::clearAllScanHistories()
{
    for (BScanWidget *widget : qAsConst(m_bScans))
        if (widget)
            widget->clear();
    for (CScanWidget *widget : qAsConst(m_cScans))
        if (widget)
            widget->clear();
    m_lastFrame = DecodedFrame();
    m_groupLastFrames.clear();
}

void MainWindow::updateEncoderCalibration()
{
    if (!m_parameters)
        return;
    const double diameter = qMax(0.001, m_parameters->wheelDiameter());
    const int resolution = qMax(1, m_parameters->encoderResolution());
    const double theoreticalCountsPerMm = double(resolution)
                                          / (3.14159265358979323846 * diameter);
    const bool measured = m_parameters->encoderCalibrationMode() == 1;
    const double countsPerMmA = measured
        ? qMax(0.000001, m_parameters->measuredEncoderCountsPerMmA())
        : theoreticalCountsPerMm;
    const double countsPerMmB = measured
        ? qMax(0.000001, m_parameters->measuredEncoderCountsPerMmB())
        : theoreticalCountsPerMm;
    const double newMmPerCountA = 1.0 / countsPerMmA;
    const double newMmPerCountB = 1.0 / countsPerMmB;
    const bool geometryChanged =
        !qFuzzyCompare(m_encoderMmPerCountA + 1.0, newMmPerCountA + 1.0)
        || !qFuzzyCompare(m_encoderMmPerCountB + 1.0, newMmPerCountB + 1.0);
    m_encoderMmPerCountA = newMmPerCountA;
    m_encoderMmPerCountB = newMmPerCountB;
    if (m_remoteMode) {
        pa1664::remote::UltrasoundParameterService::instance()
            .saveEncoderCalibration(diameter, resolution, measured ? 1 : 0,
                                    m_parameters->measuredEncoderCountsPerMmA(),
                                    m_parameters->measuredEncoderCountsPerMmB());
    } else {
        QString calibrationError;
        if (!ParameterPresetStore::saveEncoderCalibration(
                diameter, resolution, measured ? 1 : 0,
                m_parameters->measuredEncoderCountsPerMmA(),
                m_parameters->measuredEncoderCountsPerMmB(),
                &calibrationError)) {
            showMessage(QStringLiteral("保存编码器标定失败：%1").arg(calibrationError), true);
        }
    }
    updateEncoderPrecisionDisplay();
    if (!geometryChanged)
        return;

    ++m_encoderGeometryRevision;
    for (auto it = m_bScans.constBegin(); it != m_bScans.constEnd(); ++it) {
        BScanWidget *widget = it.value();
        if (widget) {
            widget->setMmPerCount(m_encoderMmPerCountA);
            widget->setEncoderPrecision(encoderCountsPerCellA(it.key()));
            widget->clear();
        }
    }
    for (auto it = m_cScans.constBegin(); it != m_cScans.constEnd(); ++it) {
        CScanWidget *widget = it.value();
        if (widget) {
            widget->setMmPerCount(m_encoderMmPerCountA, m_encoderMmPerCountB);
            widget->setEncoderPrecision(encoderCountsPerCellA(it.key()),
                                        encoderCountsPerCellB(it.key()));
            widget->clear();
        }
    }
    emit waveformCacheReset();
    updateDecoderSettings();
}

void MainWindow::exportScanImage(bool includeWaveform)
{
    const bool bView = m_mapTabs && m_mapTabs->currentIndex() == 1;
    QWidget *chart = bView ? static_cast<QWidget *>(m_bScan) : m_eScan;
    const bool hasImage = bView ? m_bScan && m_bScan->hasImage()
                                : m_eScan && m_eScan->hasImage();
    if (!hasImage || !chart->isVisible() || chart->size().isEmpty()) {
        showMessage(QStringLiteral("当前图谱没有可导出的成像数据"), true);
        return;
    }
    if (includeWaveform && (!m_aScan || !m_aScan->hasWaveform() || !m_aScan->isVisible())) {
        showMessage(QStringLiteral("当前没有 A 扫波形，请先采集或选择一列 B 扫回看"), true);
        return;
    }

    const auto depth = bView ? m_bScan->displayDepthRange() : m_eScan->displayDepthRange();
    const QRectF plot = bView ? QRectF(m_bScan->imageTargetRect()) : m_eScan->imageTargetRect();
    const int chartY = chart->mapTo(this, QPoint()).y();
    const int waveY = includeWaveform ? m_aScan->mapTo(this, QPoint()).y() : chartY;
    const int top = qMin(chartY, waveY);
    const int waveformWidth = includeWaveform ? m_aScan->width() : 0;
    bool drawDepthRuler = true;
    if (includeWaveform && chartY == waveY && m_aScan->height() == chart->height()) {
        const auto waveDepth = m_aScan->displayDepthRange();
        drawDepthRuler = qAbs(waveDepth.first - depth.first) > 1e-6
            || qAbs(waveDepth.second - depth.second) > 1e-6;
    }
    const int rulerWidth = drawDepthRuler ? 84 : 0;
    const QPoint chartOrigin(waveformWidth + rulerWidth, chartY - top);
    const int height = qMax(chartY + chart->height(),
                           includeWaveform ? waveY + m_aScan->height() : chartY) - top;
    constexpr int exportScale = 2;
    QImage image(QSize(chartOrigin.x() + chart->width(), height) * exportScale,
                 QImage::Format_RGB32);
    if (image.isNull()) {
        showMessage(QStringLiteral("无法创建导出图片"), true);
        return;
    }
    image.fill(Qt::white);
    QPainter painter(&image);
    painter.scale(exportScale, exportScale);
    if (includeWaveform)
        m_aScan->render(&painter, QPoint(0, waveY - top));
    chart->render(&painter, chartOrigin);
    if (drawDepthRuler) {
        painter.setFont(chart->font());
        painter.setPen(QColor(QStringLiteral("#526475")));
        constexpr int divisions = 20;
        const qreal axisX = chartOrigin.x() + plot.left();
        for (int i = 0; i <= divisions; ++i) {
            const double fraction = double(i) / divisions;
            const qreal y = chartOrigin.y() + plot.top() + fraction * plot.height();
            const bool major = i % 5 == 0;
            painter.drawLine(QPointF(axisX - (major ? 9 : 5), y), QPointF(axisX, y));
            if (major) {
                const double value = depth.first + fraction * (depth.second - depth.first);
                painter.drawText(QRectF(waveformWidth, y - 10, axisX - waveformWidth - 12, 20),
                                 Qt::AlignRight | Qt::AlignVCenter,
                                 QStringLiteral("%1 mm").arg(value, 0, 'f', 1));
            }
        }
    }
    painter.end();

    const QString pictures = QStandardPaths::writableLocation(QStandardPaths::PicturesLocation);
    const QString fileName = (bView ? QStringLiteral("B_scan_") : QStringLiteral("E_scan_"))
        + QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd_HHmmss"))
        + QStringLiteral(".png");
    QString path = QFileDialog::getSaveFileName(
        this, QStringLiteral("导出成像图片"),
        QDir(pictures.isEmpty() ? QDir::homePath() : pictures).filePath(fileName),
        QStringLiteral("PNG 图片 (*.png)"));
    if (path.isEmpty())
        return;
    if (!path.endsWith(QStringLiteral(".png"), Qt::CaseInsensitive))
        path += QStringLiteral(".png");
    QSaveFile file(path);
    if (!file.open(QIODevice::WriteOnly) || !image.save(&file, "PNG") || !file.commit()) {
        showMessage(QStringLiteral("导出成像图片失败：%1").arg(QDir::toNativeSeparators(path)), true);
        return;
    }
    showMessage(QStringLiteral("已导出成像图片：%1").arg(QDir::toNativeSeparators(path)), false);
}

void MainWindow::saveScanSession()
{
    if (m_bScans.isEmpty() && m_cScans.isEmpty()) {
        showMessage(QStringLiteral("当前没有可保存的扫描数据"), true);
        return;
    }
    const QString sessionsDir = QDir(QCoreApplication::applicationDirPath())
                                    .filePath(QStringLiteral("scan_sessions"));
    QDir().mkpath(sessionsDir);
    const QString defaultPath = sessionsDir + QStringLiteral("/scan_")
        + QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd_HHmmss"))
        + QStringLiteral(".scn");
    const QString path = QFileDialog::getSaveFileName(
        this, QStringLiteral("保存扫查"), defaultPath, QStringLiteral("扫查会话 (*.scn)"));
    if (path.isEmpty())
        return;

    // 用固定临时文件名（保存前先删除残留），避免 QTemporaryFile 在 Windows
    // 关闭时按 DELETE_ON_CLOSE 语义删掉文件，导致后续快照/读取落空。
    const QString tempAscan = QDir::tempPath() + QStringLiteral("/pa1664_ascan_snapshot.bin");
    QFile::remove(tempAscan);

    bool snapshotOk = false;
    const bool invoked = m_waveformCache
        && QMetaObject::invokeMethod(m_waveformCache, "saveSnapshot",
                                     Qt::BlockingQueuedConnection,
                                     Q_RETURN_ARG(bool, snapshotOk),
                                     Q_ARG(QString, tempAscan));
    if (!invoked || !snapshotOk) {
        showMessage(QStringLiteral("保存扫查失败：A 扫缓存快照未生成"), true);
        return;
    }
    QFile cacheFile(tempAscan);
    if (!cacheFile.open(QIODevice::ReadOnly)) {
        showMessage(QStringLiteral("保存扫查失败：无法读取 A 扫缓存快照"), true);
        return;
    }

    QSaveFile file(path);
    if (!file.open(QIODevice::WriteOnly)) {
        showMessage(QStringLiteral("无法创建扫查文件：%1").arg(file.errorString()), true);
        return;
    }
    QDataStream out(&file);
    out.setByteOrder(QDataStream::LittleEndian);
    out << kScanSessionMagic << kScanSessionVersion;

    QSet<int> groupIds;
    for (auto it = m_bScans.constBegin(); it != m_bScans.constEnd(); ++it)
        groupIds.insert(it.key());
    for (auto it = m_cScans.constBegin(); it != m_cScans.constEnd(); ++it)
        groupIds.insert(it.key());

    out << quint32(groupIds.size());
    for (int groupId : groupIds) {
        const BScanWidget *b = m_bScans.value(groupId, nullptr);
        const CScanWidget *c = m_cScans.value(groupId, nullptr);
        out << qint32(groupId) << bool(b != nullptr) << bool(c != nullptr);
        if (b) b->saveTo(out);
        if (c) c->saveTo(out);
    }
    out << qint64(cacheFile.size());
    if (out.status() != QDataStream::Ok
        || !copyDeviceBytes(cacheFile, file, cacheFile.size())) {
        file.cancelWriting();
        showMessage(QStringLiteral("保存扫查失败：写入缓存数据时磁盘异常"), true);
        return;
    }
    if (!file.commit()) {
        showMessage(QStringLiteral("保存扫查失败：%1").arg(file.errorString()), true);
        return;
    }
    showMessage(QStringLiteral("已保存扫查：%1").arg(QDir::toNativeSeparators(path)), false);
}

void MainWindow::loadScanSession()
{
    const QString sessionsDir = QDir(QCoreApplication::applicationDirPath())
                                    .filePath(QStringLiteral("scan_sessions"));
    const QString path = QFileDialog::getOpenFileName(
        this, QStringLiteral("打开已保存扫查"), sessionsDir,
        QStringLiteral("扫查会话 (*.scn)"));
    if (path.isEmpty())
        return;

    QFile file(path);
    if (!file.open(QIODevice::ReadOnly)) {
        showMessage(QStringLiteral("无法打开扫查文件：%1").arg(file.errorString()), true);
        return;
    }
    QDataStream in(&file);
    in.setByteOrder(QDataStream::LittleEndian);
    quint32 magic = 0, version = 0;
    in >> magic >> version;
    if (magic != kScanSessionMagic || version < 1 || version > kScanSessionVersion) {
        showMessage(QStringLiteral("扫查会话文件格式不识别"), true);
        return;
    }

    quint32 groupCount = 0;
    in >> groupCount;
    if (in.status() != QDataStream::Ok || groupCount > 1024) {
        showMessage(QStringLiteral("扫查会话中的预设数量异常"), true);
        return;
    }
    const qint64 groupsOffset = file.pos();
    const auto validateGroups = [&](bool dualAxisCalibration) {
        if (!file.seek(groupsOffset))
            return false;
        in.resetStatus();
        QSet<int> loadedGroupIds;
        BScanWidget bValidator;
        CScanWidget cValidator;
        for (quint32 i = 0; i < groupCount; ++i) {
            qint32 groupId = 0;
            bool hasB = false, hasC = false;
            in >> groupId >> hasB >> hasC;
            if (in.status() != QDataStream::Ok || groupId < 0 || groupId > 1000000
                || loadedGroupIds.contains(int(groupId)))
                return false;
            loadedGroupIds.insert(int(groupId));
            if ((hasB && !bValidator.loadFrom(in, version, true))
                || (hasC && !cValidator.loadFrom(in, dualAxisCalibration)))
                return false;
        }
        if (version == 1)
            return true;

        // Version 2 was also used by a writer with dual-axis calibration.
        // A candidate layout must end exactly at the length-prefixed cache.
        const qint64 cacheOffset = file.pos();
        qint64 length = 0;
        in >> length;
        return in.status() == QDataStream::Ok && length >= 0
            && length == file.bytesAvailable() && file.seek(cacheOffset);
    };
    bool dualAxisCalibration = version >= 3;
    if (!validateGroups(dualAxisCalibration)) {
        if (version != 2 || !validateGroups(true)) {
            showMessage(QStringLiteral("扫查会话中的 B 扫、路径或 A 扫缓存数据不完整"), true);
            return;
        }
        dualAxisCalibration = true;
    }

    QTemporaryFile cacheSnapshot(
        QDir::tempPath() + QStringLiteral("/pa1664_ascan_XXXXXX.bin"));
    if (!cacheSnapshot.open()) {
        showMessage(QStringLiteral("无法建立扫查缓存临时文件：%1")
                        .arg(cacheSnapshot.errorString()), true);
        return;
    }
    qint64 cacheLength = 0;
    bool cacheExtracted = true;
    if (version == 1) {
        QByteArray legacyCache;
        in >> legacyCache;
        cacheLength = legacyCache.size();
        cacheExtracted = in.status() == QDataStream::Ok
                         && cacheSnapshot.write(legacyCache) == legacyCache.size();
    } else {
        in >> cacheLength;
        cacheExtracted = in.status() == QDataStream::Ok && cacheLength >= 0
                         && cacheLength <= file.bytesAvailable()
                         && copyDeviceBytes(file, cacheSnapshot, cacheLength);
    }
    cacheSnapshot.flush();
    cacheSnapshot.close();
    if (!cacheExtracted) {
        showMessage(QStringLiteral("扫查会话中的 A 扫缓存数据不完整"), true);
        return;
    }

    // Opening a completed scan is a review operation. Freeze live acquisition
    // and caching so the loaded image/cache cannot be modified underneath it.
    setScanSessionActive(false);
    stopAcquisition();

    if (m_waveformCache) {
        if (cacheLength > 0) {
            bool cacheLoaded = false;
            const bool cacheInvoked = QMetaObject::invokeMethod(
                m_waveformCache, "loadSnapshot", Qt::BlockingQueuedConnection,
                Q_RETURN_ARG(bool, cacheLoaded),
                Q_ARG(QString, cacheSnapshot.fileName()));
            if (!cacheInvoked || !cacheLoaded) {
                showMessage(QStringLiteral("扫查会话的 A 扫缓存校验失败，未替换当前数据"), true);
                return;
            }
        } else {
            QMetaObject::invokeMethod(m_waveformCache, "resetAll",
                                      Qt::BlockingQueuedConnection);
        }
    }

    // Validation and cache restoration succeeded. Re-read the B/C part
    // into the live views only now, so a damaged file never clears the current scan.
    in.setDevice(nullptr);
    if (!file.seek(0)) {
        showMessage(QStringLiteral("无法重新读取扫查会话"), true);
        return;
    }
    QDataStream liveIn(&file);
    liveIn.setByteOrder(QDataStream::LittleEndian);
    liveIn >> magic >> version >> groupCount;
    clearAllScanHistories();
    for (quint32 i = 0; i < groupCount; ++i) {
        qint32 groupId = 0;
        bool hasB = false, hasC = false;
        liveIn >> groupId >> hasB >> hasC;
        if ((hasB && !ensureBScan(int(groupId))->loadFrom(liveIn, version))
            || (hasC && !ensureCScan(int(groupId))->loadFrom(liveIn, dualAxisCalibration))) {
            showMessage(QStringLiteral("恢复 B 扫/路径视图失败"), true);
            return;
        }
    }
    selectCurrentGroupViews();
    if (m_bScan && m_bScan->hasImage()) {
        const auto depth = m_bScan->displayDepthRange();
        m_aScan->setWaveform({}, 1.0, depth.first, depth.second);
        setScanView(1);
    }
    showMessage(version < kScanSessionVersion
                    ? QStringLiteral("已加载旧版扫查会话，旧版 B 扫图像仅保留幅值")
                    : QStringLiteral("已加载扫查会话，可点击 B 扫或下方路径总览定位回看"),
                false);
}

void MainWindow::saveConfig()
{
    const QString path = QFileDialog::getSaveFileName(this, QStringLiteral("保存设备配置"),
                                                       QString(), QStringLiteral("JSON 配置 (*.json)"));
    if (path.isEmpty()) return;
    if (m_remoteMode) {
        pa1664::remote::UltrasoundParameterService::instance()
            .exportPresetFile(path);
        showMessage(QStringLiteral("已请求主机导出参数预设：%1").arg(path), false);
        return;
    }
    const bool ok = Client::getInstance().saveConfig(path.toStdString());
    showMessage(ok ? QStringLiteral("配置已保存：%1").arg(path) : QStringLiteral("保存配置失败"), !ok);
}

void MainWindow::loadConfig()
{
    const QString path = QFileDialog::getOpenFileName(this, QStringLiteral("加载设备配置"),
                                                       QString(), QStringLiteral("JSON 配置 (*.json);;所有文件 (*)"));
    if (path.isEmpty()) return;
    if (m_remoteMode) {
        const QFileInfo fileInfo(path);
        if (fileInfo.size() > pa1664::remote::kMaxPresetImportBytes) {
            showMessage(QStringLiteral("配置文件超过控制通道安全上限，"
                                       "请从主机侧导入或等待 Bulk 配置传输"),
                        true);
            return;
        }
        pa1664::remote::UltrasoundParameterService::instance()
            .importPresetFile(path);
        showMessage(QStringLiteral("已请求主机导入参数预设：%1").arg(path), false);
        return;
    }
    QString error;
    const QList<int> imported = ParameterPresetStore::importConfiguration(path, &error);
    if (imported.isEmpty()) {
        showMessage(error.isEmpty() ? QStringLiteral("导入参数预设失败") : error, true);
        return;
    }
    m_parameters->refreshGroups();
    QStringList ids;
    for (int id : imported)
        ids << QString::number(id);
    showMessage(QStringLiteral("已从配置文件导入 %1 个软件参数预设 [%2]；"
                               "硬件工作组仍保持为 0，请在参数预设下拉框中选择后下发。")
                    .arg(imported.size()).arg(ids.join(',')), false);
}

void MainWindow::toggleRecording()
{
    if (m_recorder->isRecording()) {
        // FrameRecorder owns its QTimer and QFile; all lifecycle calls must
        // execute in the recorder thread.  The UI waits for the bounded stop
        // path so the button state cannot race a subsequent start.
        if (m_recorderThread && m_recorderThread->isRunning()) {
            QMetaObject::invokeMethod(m_recorder, [recorder = m_recorder] {
                recorder->stop();
            }, Qt::BlockingQueuedConnection);
        } else {
            m_recorder->stop();
        }
        return;
    }
    const QString suggested = QStringLiteral("PA1664_%1.pa16raw").arg(QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss"));
    const QString path = QFileDialog::getSaveFileName(this, QStringLiteral("保存原始超声帧"), suggested,
                                                       QStringLiteral("PA1664 原始帧 (*.pa16raw)"));
    if (path.isEmpty())
        return;

    if (m_remoteMode) {
        showMessage(QStringLiteral("远程模式当前主机未提供原始帧录制流；请使用扫描会话保存。"), true);
        return;
    }
    bool started = false;
    const int pointCount = m_device ? m_device->pointCount() : 1024;
    const int beamCount = m_device ? m_device->beamCount() : 1;
    const int groupId = m_device ? m_device->currentGroup() : 0;
    if (m_recorderThread && m_recorderThread->isRunning()) {
        QMetaObject::invokeMethod(m_recorder, [recorder = m_recorder, path,
                                               pointCount, beamCount, groupId,
                                               &started] {
            started = recorder->start(path, pointCount, beamCount, groupId);
        }, Qt::BlockingQueuedConnection);
    } else {
        started = m_recorder->start(path, pointCount, beamCount, groupId);
    }
    if (started)
        Client::getInstance().saveConfig((path + ".json").toStdString());
}

void MainWindow::openRecording()
{
    const QString path = QFileDialog::getOpenFileName(this, QStringLiteral("打开原始超声帧"), QString(),
                                                       QStringLiteral("PA1664 原始帧 (*.pa16raw)"));
    if (path.isEmpty()) return;
    stopAcquisition();
    QString error;
    if (!m_player->open(path, &error)) {
        showMessage(QStringLiteral("无法打开回放：%1").arg(error), true);
        return;
    }
    m_bScan->clear();
    m_cScan->clear();
    showMessage(QStringLiteral("已载入 %1 帧，开始回放").arg(m_player->frameCount()), false);
    m_player->play();
}

void MainWindow::processPlaybackFrame(const QByteArray &packet, int pointCount, int beamCount)
{
    QString error;
    DecodedFrame frame;
    if (!PacketDecoder::decode(packet, 0, beamCount, pointCount, frame, &error)) {
        showMessage(QStringLiteral("回放帧解析失败：%1").arg(error), true);
        m_player->pause();
        return;
    }
    m_lastFrame = std::move(frame);
    m_beam->setMaximum(m_lastFrame.beams.size());
    pa1664::ui::refreshParamSlider(m_beam);
    const int index = qBound(0, m_beam->value() - 1, m_lastFrame.beams.size() - 1);
    const int maximumAmplitude = m_remoteMode
        ? m_remoteStatus.value(QStringLiteral("device")).toObject()
              .value(QStringLiteral("maxAmplitudeValue")).toInt(4096)
        : (m_device ? m_device->maxAmplitudeValue() : 4096);
    const double scale = PacketDecoder::amplitudeScale(maximumAmplitude);
    m_aScan->setWaveform(m_lastFrame.beams[index], scale, m_rangeStart, m_rangeEnd);
    m_eScan->setFrame(m_lastFrame, scale);
    m_bScan->appendFrame(m_lastFrame, scale, index);
    m_cScan->appendFrame(m_lastFrame, scale, index);
    const auto &t = m_lastFrame.tail;
    const double encoderAMm = double(t.encoder[0]) * m_encoderMmPerCountA;
    const double encoderBMm = double(t.encoder[1]) * m_encoderMmPerCountB;
    m_tailInfo->setText(QStringLiteral("回放帧 %1 | 位置 A %2 mm / B %3 mm | 时间戳 %4")
                            .arg(t.frameNumber).arg(encoderAMm, 0, 'f', 2)
                            .arg(encoderBMm, 0, 'f', 2).arg(t.timestamp));
    m_encoderStatus->setText(QStringLiteral("位置 A %1 mm / B %2 mm")
                                 .arg(encoderAMm, 0, 'f', 2)
                                 .arg(encoderBMm, 0, 'f', 2));
}

void MainWindow::showMessage(const QString &text, bool error)
{
    statusBar()->showMessage(text, error ? 8000 : 5000);
    if (error) statusBar()->setStyleSheet("QStatusBar{color:#b42318}");
    else statusBar()->setStyleSheet("QStatusBar{color:#245c38}");
}

void MainWindow::showScreenLayoutDialog()
{
    const QList<QScreen *> screens = QGuiApplication::screens();
    if (screens.isEmpty()) {
        showMessage(QStringLiteral("未检测到可用显示器。"), true);
        return;
    }

    QDialog dialog(this);
    dialog.setWindowTitle(QStringLiteral("屏幕布局"));
    dialog.setMinimumWidth(560);

    auto *layout = new QVBoxLayout(&dialog);
    auto *hint = new QLabel(QStringLiteral(
        "自动模式在连接两块及以上显示器时拆分为双窗口；"
        "单屏页签模式始终把“小车控制”保留在主窗口页签内。"));
    hint->setWordWrap(true);
    layout->addWidget(hint);

    auto *form = new QFormLayout;
    auto *mode = new QComboBox(&dialog);
    mode->addItem(QStringLiteral("自动（双屏时双窗口，单屏时页签）"),
                  int(AutomaticScreenLayout));
    mode->addItem(QStringLiteral("单屏页签模式"), int(SingleWindowLayout));
    mode->addItem(QStringLiteral("双窗口模式"), int(DualWindowLayout));
    const int savedMode = mode->findData(int(m_screenLayoutMode));
    mode->setCurrentIndex(savedMode >= 0 ? savedMode : 0);

    auto *ultrasoundScreen = new QComboBox(&dialog);
    for (int index = 0; index < screens.size(); ++index) {
        QScreen *screen = screens.at(index);
        const QSize logicalSize = screen->geometry().size();
        const qreal ratio = screen->devicePixelRatio();
        const QSize nativeSize(qRound(logicalSize.width() * ratio),
                               qRound(logicalSize.height() * ratio));
        ultrasoundScreen->addItem(
            QStringLiteral("屏幕 %1：%2（%3 × %4）")
                .arg(index + 1)
                .arg(screen->name())
                .arg(nativeSize.width())
                .arg(nativeSize.height()),
            screen->name());
    }

    int selectedScreen = ultrasoundScreen->findData(m_ultrasoundScreenName);
    if (selectedScreen < 0) {
        QScreen *currentScreen = QGuiApplication::screenAt(frameGeometry().center());
        if (currentScreen)
            selectedScreen = ultrasoundScreen->findData(currentScreen->name());
    }
    ultrasoundScreen->setCurrentIndex(qMax(0, selectedScreen));

    form->addRow(QStringLiteral("布局模式"), mode);
    form->addRow(QStringLiteral("超声检测窗口"), ultrasoundScreen);
    auto *robotScreenHint = new QLabel(
        QStringLiteral("自动使用第一块不同于超声检测窗口的显示器"), &dialog);
    robotScreenHint->setWordWrap(true);
    form->addRow(QStringLiteral("小车控制窗口"), robotScreenHint);
    layout->addLayout(form);

    auto *swapScreens = new QPushButton(QStringLiteral("交换两个屏幕"), &dialog);
    swapScreens->setEnabled(screens.size() >= 2);
    connect(swapScreens, &QPushButton::clicked, &dialog, [ultrasoundScreen] {
        ultrasoundScreen->setCurrentIndex(
            (ultrasoundScreen->currentIndex() + 1) % ultrasoundScreen->count());
    });
    layout->addWidget(swapScreens);

    auto *buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel,
                                         &dialog);
    buttons->button(QDialogButtonBox::Ok)->setText(QStringLiteral("应用"));
    buttons->button(QDialogButtonBox::Cancel)->setText(QStringLiteral("取消"));
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    layout->addWidget(buttons);

    if (dialog.exec() != QDialog::Accepted)
        return;

    m_screenLayoutMode = static_cast<ScreenLayoutMode>(mode->currentData().toInt());
    m_ultrasoundScreenName = ultrasoundScreen->currentData().toString();

    QSettings settings;
    settings.setValue(QStringLiteral("display/layoutMode"), int(m_screenLayoutMode));
    settings.setValue(QStringLiteral("display/ultrasoundScreen"), m_ultrasoundScreenName);
    settings.sync();

    applyScreenLayout();
}

void MainWindow::applyScreenLayout()
{
    if (!m_workspace || !m_robotPanel)
        return;

    const QList<QScreen *> screens = QGuiApplication::screens();
    if (screens.isEmpty())
        return;

    const bool useDualWindow =
        m_screenLayoutMode == DualWindowLayout
        || (m_screenLayoutMode == AutomaticScreenLayout && screens.size() >= 2);

    QScreen *ultrasoundScreen = nullptr;
    for (QScreen *screen : screens) {
        if (screen->name() == m_ultrasoundScreenName) {
            ultrasoundScreen = screen;
            break;
        }
    }
    if (!ultrasoundScreen)
        ultrasoundScreen = QGuiApplication::primaryScreen();
    if (!ultrasoundScreen)
        ultrasoundScreen = screens.first();

    if (!useDualWindow) {
        if (m_robotWindow && m_robotWindow->centralWidget() == m_robotPanel)
            m_robotWindow->takeCentralWidget();
        if (m_workspace->indexOf(m_robotPanel) < 0)
            m_workspace->addTab(m_robotPanel, QStringLiteral("小车控制"));
        if (m_robotWindow)
            m_robotWindow->hide();

        setWindowState(Qt::WindowNoState);
        setGeometry(ultrasoundScreen->availableGeometry());
        showMaximized();
        return;
    }

    const int robotTab = m_workspace->indexOf(m_robotPanel);
    if (robotTab >= 0)
        m_workspace->removeTab(robotTab);

    if (!m_robotWindow) {
        m_robotWindow = new QMainWindow;
        m_robotWindow->setAttribute(Qt::WA_QuitOnClose, false);
        m_robotWindow->setWindowTitle(QStringLiteral("PA-1664 小车运动控制"));
        m_robotWindow->setMinimumSize(960, 640);
        m_robotWindow->setStyleSheet(styleSheet());
    }

    if (m_robotWindow->centralWidget() != m_robotPanel)
        m_robotWindow->setCentralWidget(m_robotPanel);
    m_robotPanel->show();

    QScreen *robotScreen = ultrasoundScreen;
    for (QScreen *screen : screens) {
        if (screen != ultrasoundScreen) {
            robotScreen = screen;
            break;
        }
    }

    setWindowState(Qt::WindowNoState);
    setGeometry(ultrasoundScreen->availableGeometry());
    showMaximized();

    m_robotWindow->setWindowState(Qt::WindowNoState);
    m_robotWindow->setGeometry(robotScreen->availableGeometry());
    m_robotWindow->showMaximized();
}
