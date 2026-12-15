#include "host_update_client.h"

#include <QCryptographicHash>
#include <QDebug>
#include <QFileInfo>
#include <QMessageAuthenticationCode>
#include <QTcpSocket>
#include <QTimer>

#include <algorithm>

namespace pa1664::remote {

HostUpdateClient::HostUpdateClient(QObject* parent) : QObject(parent) {
  socket_ = new QTcpSocket(this);
  timeout_ = new QTimer(this);
  timeout_->setSingleShot(true);
  timeout_->setInterval(kAdminClientTimeoutMs);

  connect(timeout_, &QTimer::timeout, this, [this] {
    fail(uploading_
             ? QStringLiteral("上传安装包超时：小车端长时间没有接收数据")
             : QStringLiteral("主机没有响应远程更新请求（%1 秒超时）")
                   .arg(kAdminClientTimeoutMs / 1000));
  });
  connect(socket_, &QTcpSocket::connected, this, [this] { resetTimeout(); });
  connect(socket_, &QTcpSocket::readyRead, this,
          &HostUpdateClient::onReadyRead);
  connect(socket_, &QTcpSocket::bytesWritten, this,
          &HostUpdateClient::onBytesWritten);
  connect(socket_, &QTcpSocket::errorOccurred, this,
          [this](QAbstractSocket::SocketError) {
            if (settled_) return;
            if (cancelled_) {
              fail(QStringLiteral("已取消上传安装包"));
            } else {
              fail(QStringLiteral("连不上主机运维端口：%1")
                       .arg(socket_->errorString()));
            }
          });
}

void HostUpdateClient::start(const QString& host, quint16 port,
                             const QString& installerPath) {
  if (settled_) return;
  const QFileInfo info(installerPath);
  if (!info.exists() || !info.isFile()) {
    fail(QStringLiteral("找不到安装包文件：%1").arg(installerPath));
    return;
  }
  total_ = info.size();
  if (total_ <= 0) {
    fail(QStringLiteral("安装包文件为空"));
    return;
  }
  if (total_ > kAdminUpdateMaxBytes) {
    fail(QStringLiteral("安装包过大（%1 MB，最大支持 %2 MB）")
             .arg(total_ / (1024 * 1024))
             .arg(kAdminUpdateMaxBytes / (1024 * 1024)));
    return;
  }
  file_.setFileName(installerPath);
  if (!file_.open(QIODevice::ReadOnly)) {
    fail(QStringLiteral("无法读取安装包：%1").arg(file_.errorString()));
    return;
  }
  // 先读 MZ 头确认是 Windows 可执行安装包。
  const QByteArray magic = file_.peek(2);
  if (magic != "MZ") {
    fail(QStringLiteral("所选文件不是有效的 Windows 安装程序（缺少 MZ 头）"));
    return;
  }
  // 传输前算好 SHA-256，主机按同一个值校验；本机读取 180 MB 约几百毫秒。
  QCryptographicHash hash(QCryptographicHash::Sha256);
  while (!file_.atEnd()) {
    const QByteArray chunk = file_.read(1024 * 1024);
    if (chunk.isEmpty()) break;
    hash.addData(chunk);
  }
  if (file_.error() != QFileDevice::NoError || file_.pos() != total_) {
    fail(QStringLiteral("读取安装包失败：%1").arg(file_.errorString()));
    return;
  }
  file_.seek(0);
  sha256Hex_ = hash.result().toHex().toLower();
  emit progress(0, total_);

  resetTimeout();
  qInfo().noquote() << "HOST_UPDATE_CLIENT: connecting"
                    << QStringLiteral("%1:%2").arg(host).arg(port)
                    << "size=" << total_
                    << "sha256=" << QString::fromLatin1(sha256Hex_);
  socket_->connectToHost(host, port);
}

void HostUpdateClient::cancel() {
  if (settled_) return;
  cancelled_ = true;
  fail(QStringLiteral("已取消上传安装包"));
}

void HostUpdateClient::resetTimeout() {
  if (settled_) return;
  if (timeout_->isActive()) timeout_->start();
  else timeout_->start();
}

void HostUpdateClient::onReadyRead() {
  buffer_ += socket_->readAll();
  resetTimeout();
  for (int end = buffer_.indexOf('\n'); end >= 0 && !settled_;
       end = buffer_.indexOf('\n')) {
    const QByteArray line = buffer_.left(end).trimmed();
    buffer_.remove(0, end + 1);
    handleLine(line);
  }
  if (!settled_ && buffer_.size() > 1024) {
    fail(QStringLiteral("主机运维端口应答异常（单行过长）"));
  }
}

void HostUpdateClient::handleLine(const QByteArray& line) {
  if (!greeted_) {
    const QByteArray prefix = QByteArray(kAdminRestartGreeting) + ' ';
    if (!line.startsWith(prefix)) {
      fail(QStringLiteral("主机运维端口握手格式异常"));
      return;
    }
    nonceHex_ = line.mid(prefix.size()).trimmed();
    if (nonceHex_.isEmpty()) {
      fail(QStringLiteral("主机运维端口握手格式异常"));
      return;
    }
    greeted_ = true;
    const QByteArray macInput = nonceHex_ + ':' + QByteArray::number(total_) +
                                ':' + sha256Hex_;
    const QByteArray mac = QMessageAuthenticationCode::hash(
                               macInput, QByteArray(kAdminRestartSecret),
                               QCryptographicHash::Sha256)
                               .toHex();
    const QByteArray request = QByteArray(kAdminUpdateCommand) + ' ' + mac + ' ' +
                               QByteArray::number(total_) + ' ' + sha256Hex_ + '\n';
    socket_->write(request);
    socket_->flush();
    resetTimeout();
    return;
  }
  if (line == QByteArray(kAdminUpdateReady)) {
    beginUpload();
    return;
  }
  if (line.startsWith("OK")) {
    if (uploading_) {
      sent_ = total_;
      emit progress(total_, total_);
    }
    settle(true, QStringLiteral("安装包已上传并通过校验，小车端正在覆盖安装并重启"
                                "（约 1 分钟内自动重连）"));
    return;
  }
  if (line.startsWith("ERR")) {
    const QByteArray code = line.mid(3).trimmed();
    QString detail;
    if (code == "auth") {
      detail = QStringLiteral(
          "主机拒绝了更新请求：小车端主机版本过旧（还不支持远程更新），或校验失败");
    } else if (code == "io_error") {
      detail = QStringLiteral("小车端无法保存安装包（磁盘空间或目录权限不足）");
    } else if (code == "not_pe") {
      detail = QStringLiteral("所选文件不是有效的 Windows 安装程序");
    } else if (code == "hash_mismatch") {
      detail = QStringLiteral("安装包传输校验失败，请重试");
    } else if (code == "size_mismatch" || code == "upload_aborted") {
      detail = QStringLiteral("安装包上传中断，未完成安装");
    } else if (code == "spawn_failed") {
      detail = QStringLiteral("小车端启动更新程序失败，请稍后重试");
    } else {
      detail = QStringLiteral("主机拒绝了远程更新：%1")
                   .arg(QString::fromLatin1(code));
    }
    fail(detail);
    return;
  }
  fail(QStringLiteral("主机返回了无法识别的应答：%1")
           .arg(QString::fromLatin1(line.left(64))));
}

void HostUpdateClient::beginUpload() {
  if (!greeted_ || uploading_ || settled_) return;
  if (!file_.isOpen() || !file_.seek(0)) {
    fail(QStringLiteral("无法重新读取安装包：%1").arg(file_.errorString()));
    return;
  }
  uploading_ = true;
  queued_ = 0;
  sent_ = 0;
  timeout_->setInterval(kAdminUpdateIdleTimeoutMs);
  resetTimeout();
  emit progress(0, total_);
  pumpUpload();
}

void HostUpdateClient::pumpUpload() {
  if (!uploading_ || settled_) return;
  constexpr qint64 kChunkBytes = 256 * 1024;
  constexpr qint64 kHighWaterBytes = 4 * 1024 * 1024;
  while (!file_.atEnd() && socket_->bytesToWrite() < kHighWaterBytes) {
    const QByteArray chunk = file_.read(kChunkBytes);
    if (chunk.isEmpty()) break;
    const qint64 accepted = socket_->write(chunk);
    if (accepted != chunk.size()) {
      fail(QStringLiteral("上传安装包失败：发送缓冲异常"));
      return;
    }
    queued_ += accepted;
  }
}

void HostUpdateClient::onBytesWritten(qint64 bytes) {
  if (settled_ || !uploading_) return;
  sent_ = std::min(total_, sent_ + bytes);
  emit progress(sent_, total_);
  resetTimeout();
  pumpUpload();
}

void HostUpdateClient::fail(const QString& detail) { settle(false, detail); }

void HostUpdateClient::settle(bool accepted, const QString& detail) {
  if (settled_) return;
  settled_ = true;
  timeout_->stop();
  if (file_.isOpen()) file_.close();
  qInfo().noquote() << "HOST_UPDATE_CLIENT:"
                    << (accepted ? "ACCEPTED" : "FAILED") << detail;
  socket_->abort();
  emit finished(accepted, detail);
}

} // namespace pa1664::remote
