#pragma once

#include "protocol/protocol_types.h"

#include <QByteArray>
#include <QFile>
#include <QObject>
#include <QString>

class QTcpSocket;
class QTimer;

namespace pa1664::remote {

// 操作端侧的“远程更新小车端程序”请求：走主机独立线程的运维端口，
// 校验握手后流式上传安装包（Inno Setup .exe），由主机校验 SHA-256
// 后拉起隐藏的更新脚本完成覆盖安装与重启。全程异步，界面不卡死。
class HostUpdateClient final : public QObject {
  Q_OBJECT
 public:
  explicit HostUpdateClient(QObject* parent = nullptr);

  // 一个实例只发一次更新请求；结束后 emits finished()。
  void start(const QString& host, quint16 port, const QString& installerPath);
  // 上传阶段取消：断开连接，主机侧会删除未完成的临时安装包。
  void cancel();

 signals:
  void progress(qint64 sentBytes, qint64 totalBytes);
  void finished(bool accepted, const QString& detail);

 private:
  void fail(const QString& detail);
  void settle(bool accepted, const QString& detail);
  void onReadyRead();
  void handleLine(const QByteArray& line);
  void beginUpload();
  void pumpUpload();
  void onBytesWritten(qint64 bytes);
  void resetTimeout();

  QTcpSocket* socket_ = nullptr;
  QTimer* timeout_ = nullptr;
  QFile file_;
  QByteArray buffer_;
  QByteArray nonceHex_;
  QByteArray sha256Hex_;
  qint64 total_ = 0;
  qint64 queued_ = 0;
  qint64 sent_ = 0;
  bool greeted_ = false;
  bool uploading_ = false;
  bool settled_ = false;
  bool cancelled_ = false;
};

} // namespace pa1664::remote
