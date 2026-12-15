#pragma once

#include <QByteArray>
#include <QMetaType>
#include <QString>
#include <QtGlobal>

namespace pa1664::remote {

inline constexpr quint32 kWireMagic = 0x50413136u;  // "PA16" big-endian bytes
inline constexpr quint16 kProtocolVersion = 1;
inline constexpr quint32 kDefaultControlPort = 43100;
inline constexpr quint16 kDefaultRealtimePort = 43101;
inline constexpr quint16 kDefaultMediaPort = 43102;
inline constexpr quint32 kDefaultBulkPort = 43103;
// 运维重启通道（S 共享层）。刻意从控制端口偏移得到，两端用同一公式：
// 操作端只知道 control 端口，主机也按同一个偏移监听。这条通道由主机用
// 一个不经过 Qt 事件循环的线程处理，主线程卡死时控制通道已经失联，它仍然
// 能把主机进程换掉。端口冲突时主机只记警告，不影响主服务。
inline constexpr quint16 kAdminPortOffset = 4;
inline constexpr quint16 kDefaultAdminPort =
    static_cast<quint16>(kDefaultControlPort + kAdminPortOffset);
// 握手（逐字节固定，两端必须一致）：
//   host   -> "PA1664-RESTART <nonce-hex>\n"
//   client -> "RESTART <hmac-hex>\n"    hmac = HMAC-SHA256(secret, nonce-hex)
//   host   -> "OK <pid>\n" | "ERR <code>\n"
inline constexpr char kAdminRestartGreeting[] = "PA1664-RESTART";
inline constexpr char kAdminRestartCommand[] = "RESTART";
inline constexpr char kAdminRestartSecret[] = "PA1664-host-restart-v1";
// 运维远程更新（复用同一运维端口/非阻塞线程，大文件不允许走主线程控制通道）：
//   host   -> "PA1664-RESTART <nonce-hex>\n"
//   client -> "UPDATE <hmac-hex> <size> <sha256hex>\n"
//             hmac = HMAC-SHA256(secret, nonce-hex + ":" + size + ":" + sha256hex)
//   host   -> "READY\n"                      （客户端随后原样发送 size 字节）
//   client -> <installer bytes>
//   host   -> "OK <size>\n" | "ERR <code>\n"
inline constexpr char kAdminUpdateCommand[] = "UPDATE";
inline constexpr char kAdminUpdateReady[] = "READY";
inline constexpr int kAdminUpdateMaxBytes = 512 * 1024 * 1024;
inline constexpr int kAdminUpdateIdleTimeoutMs = 60000;
inline constexpr int kAdminNonceBytes = 16;
inline constexpr int kAdminHandshakeTimeoutMs = 2000;
inline constexpr int kAdminClientTimeoutMs = 5000;
// 旧进程给事件循环留的优雅退出时间，超时直接结束自身。超声 SDK、相机与
// CAN 适配器的正常关闭在实测里就要 5 s 以上，预算必须留够：走完优雅关闭
// 才能干净放开 USB/CAN 句柄，强杀会把设备留在半初始化的状态。
inline constexpr int kAdminGracefulStopMs = 15000;
// 新进程等待旧进程（含强制结束后）释放锁与端口的预算，要比上面的优雅退出
// 时间更长，否则新进程会先于旧进程放弃等待。
inline constexpr int kAdminPreviousExitMs = 30000;
inline constexpr int kAdminForcedKillMs = 4000;
// USB/CAN 设备句柄在进程退出后不是同步回收的，新进程初始化前留出余量。
inline constexpr int kAdminDeviceReleaseGraceMs = 600;
inline constexpr int kControlHeaderBytes = 50;
inline constexpr int kMaxControlPayloadBytes = 1024 * 1024;
// Preset files are Base64-wrapped in a JSON control request.  Keep the
// source file small enough that the complete request remains below the
// 1 MiB control-frame limit even with operation/data/JSON escaping overhead.
inline constexpr int kMaxPresetImportBytes = 640 * 1024;
inline constexpr int kMaxRealtimeDatagramBytes = 1200;
inline constexpr int kRealtimeAuthTagBytes = 16;
inline constexpr int kRealtimeHeaderBytes = 44;
inline constexpr int kMotionSendIntervalMs = 50;
inline constexpr int kMotionLeaseMs = 200;
inline constexpr int kHeartbeatIntervalMs = 250;
// 会话超时只决定"操作端是否还活着"，运动安全仍由 200 ms 租约独立保障。
// 1 s 的旧值在操作端渲染 2048 点轮廓（约 23 帧/秒）时会被一次界面卡顿打穿，
// Host 随即 safetyStop(operator_timeout) 掉自动纠偏；3 s 留出一次 GC/重绘余量，
// 同时不影响急停（走独立 UDP 分支）。
inline constexpr int kSessionTimeoutMs = 3000;

// Capabilities are negotiated during the control handshake.  The UI must
// gate optional operations on these values instead of assuming that every
// host build implements every message family.
inline constexpr char kCapabilityRobotControlV1[] = "robot.control.v1";
inline constexpr char kCapabilityRobotTelemetryV1[] = "robot.telemetry.v1";
inline constexpr char kCapabilityRobotSettingsV1[] = "robot.settings.v1";
inline constexpr quint16 kMediaHeaderBytes = 58;
// 28-byte wire header; the 16-byte HMAC tag is appended separately.
inline constexpr quint16 kBulkHeaderBytes = 28;
inline constexpr int kMediaAuthTagBytes = 16;
// Media fragments fill a standard Ethernet frame (1500 B MTU - 28 B IP/UDP
// header = 1472 B datagram). The previous 1200 B cap spent 74 B of header +
// HMAC on every 1126 B of payload (6.6% overhead); 1398 B of payload lowers
// that to 5.0% and cuts the fragment count (and per-fragment HMAC work) by
// ~20%. Both endpoints must be updated together: an older operator rejects
// oversized datagrams. The realtime channel keeps its conservative 1200 B cap.
inline constexpr int kMediaDatagramBytes = 1472;
inline constexpr int kMediaFragmentPayloadBytes =
    kMediaDatagramBytes - kMediaHeaderBytes - kMediaAuthTagBytes;
inline constexpr int kMediaHeartbeatIntervalMs = 500;
inline constexpr int kMediaAssemblyTimeoutMs = 1500;
inline constexpr int kMaxMediaMessageBytes = 8 * 1024 * 1024;
inline constexpr int kMaxMediaFragments = 8192;
inline constexpr int kMaxBulkPayloadBytes = 32 * 1024 * 1024;
inline constexpr int kBulkConnectTimeoutMs = 3000;
inline constexpr int kBulkWriteHighWaterBytes = 8 * 1024 * 1024;

inline constexpr char kCapabilityUltrasoundControlV1[] = "ultrasound.control.v1";
inline constexpr char kCapabilityUltrasoundParametersV1[] =
    "ultrasound.parameters.v1";
inline constexpr char kCapabilityUltrasoundMediaV1[] = "ultrasound.media.v1";
inline constexpr char kCapabilityUltrasoundBulkV1[] = "ultrasound.bulk.v1";
inline constexpr char kCapabilityRobotSensorsV1[] = "robot.sensors.v1";
inline constexpr char kCapabilityRobotMediaV1[] = "robot.media.v1";
inline constexpr char kCapabilityRobotBulkV1[] = "robot.bulk.v1";

// Stable media stream IDs.  IDs are intentionally grouped by producer so the
// operator can route payloads without parsing a second envelope.
inline constexpr quint16 kMediaStreamUltrasoundLiveBase = 0x0100;
inline constexpr quint16 kMediaStreamLaserImage = 0x0201;
inline constexpr quint16 kMediaStreamLaserPointCloud = 0x0202;
inline constexpr quint16 kMediaStreamImu = 0x0203;
// Full weld observation (points + gap detection + SDK frame number) for the
// operator's X/Z profile view. Kept separate from the decimated preview point
// cloud so the two producers cannot alternate inside one mailbox.
inline constexpr quint16 kMediaStreamProfileObservation = 0x0204;
inline constexpr quint16 kMediaStreamUsbCameraBase = 0x0300;
inline constexpr quint16 kMediaStreamCorrectionStatus = 0x0401;

enum class ControlMessageType : quint16 {
  Hello = 1,
  HelloAck = 2,
  Request = 3,
  Response = 4,
  Event = 5,
  Ping = 6,
  Pong = 7,
  Error = 8,
};

enum class ControlFlags : quint16 {
  None = 0,
  ResponseToRequest = 1u << 0,
  Urgent = 1u << 1,
};

inline ControlFlags operator|(ControlFlags left, ControlFlags right) {
  return static_cast<ControlFlags>(static_cast<quint16>(left) |
                                   static_cast<quint16>(right));
}

inline bool hasFlag(ControlFlags value, ControlFlags flag) {
  return (static_cast<quint16>(value) & static_cast<quint16>(flag)) != 0;
}

enum class RealtimePacketType : quint8 {
  Heartbeat = 1,
  MotionSetpoint = 2,
  Telemetry = 3,
  EmergencyStop = 4,
  Ack = 5,
};

enum class RealtimeFlags : quint8 {
  None = 0,
  AuthPresent = 1u << 0,
  Reply = 1u << 1,
};

inline RealtimeFlags operator|(RealtimeFlags left, RealtimeFlags right) {
  return static_cast<RealtimeFlags>(static_cast<quint8>(left) |
                                    static_cast<quint8>(right));
}

inline bool hasFlag(RealtimeFlags value, RealtimeFlags flag) {
  return (static_cast<quint8>(value) & static_cast<quint8>(flag)) != 0;
}

enum class DecodeResult {
  Ok,
  Incomplete,
  BadMagic,
  UnsupportedVersion,
  InvalidLength,
  ChecksumMismatch,
  AuthenticationFailed,
  InvalidPayload,
};

struct ControlFrame {
  ControlMessageType type = ControlMessageType::Request;
  ControlFlags flags = ControlFlags::None;
  quint64 sessionId = 0;
  quint64 sequence = 0;
  quint64 requestId = 0;
  quint64 timestampUs = 0;
  QByteArray payload;
};

struct RealtimePacket {
  RealtimePacketType type = RealtimePacketType::Heartbeat;
  RealtimeFlags flags = RealtimeFlags::None;
  quint64 sessionId = 0;
  quint64 sequence = 0;
  quint64 timestampUs = 0;
  quint16 ttlMs = 0;
  qint32 linearMilliMps = 0;
  qint32 angularMilliRadps = 0;
  QByteArray payload;
};


// Lower-latency media is intentionally independent from the control TCP
// stream.  Large frames are fragmented and every fragment is authenticated.
enum class MediaStreamKind : quint8 {
  Heartbeat = 1,
  UltrasoundFrame = 2,
  UltrasoundScanBatch = 3,
  LaserImage = 4,
  LaserPointCloud = 5,
  UsbCameraImage = 6,
  CorrectionStatus = 7,
  DeviceEvent = 8,
  ImuSample = 9,
  // Points + LaserGapDetection + frame metadata for the weld profile view.
  // Older operators ignore unknown kinds instead of aborting the session.
  LaserProfileObservation = 10,
};

enum class BulkStreamKind : quint16 {
  Heartbeat = 1,
  UltrasoundScanBatch = 2,
  RecordingPacket = 3,
  Configuration = 4,
  JsonEvent = 5,
};

struct MediaFragmentPacket {
  MediaStreamKind kind = MediaStreamKind::Heartbeat;
  quint8 flags = 0;
  quint64 sessionId = 0;
  quint16 streamId = 0;
  quint64 messageId = 0;
  quint64 sequence = 0;
  quint64 timestampUs = 0;
  quint32 totalBytes = 0;
  quint32 fragmentIndex = 0;
  quint32 fragmentCount = 0;
  QByteArray payload;
};

struct BulkFrame {
  BulkStreamKind kind = BulkStreamKind::Heartbeat;
  quint64 sessionId = 0;
  quint64 sequence = 0;
  QByteArray payload;
};
struct DecodeError {
  DecodeResult result = DecodeResult::Ok;
  QString detail;

  bool ok() const { return result == DecodeResult::Ok; }
};

QString decodeResultText(DecodeResult result);
QString controlMessageTypeText(ControlMessageType type);

}  // namespace pa1664::remote

Q_DECLARE_METATYPE(pa1664::remote::ControlFrame)
Q_DECLARE_METATYPE(pa1664::remote::RealtimePacket)


Q_DECLARE_METATYPE(pa1664::remote::MediaStreamKind)
Q_DECLARE_METATYPE(pa1664::remote::BulkStreamKind)
Q_DECLARE_METATYPE(pa1664::remote::MediaFragmentPacket)
Q_DECLARE_METATYPE(pa1664::remote::BulkFrame)

