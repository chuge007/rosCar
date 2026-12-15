#include "host_restart_server.h"

#include <QCoreApplication>
#include <QCryptographicHash>
#include <QDateTime>
#include <QDebug>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QMessageAuthenticationCode>
#include <QProcess>
#include <QRandomGenerator>
#include <QStringList>
#include <QTcpServer>
#include <QTcpSocket>

#include <chrono>
#include <cstdlib>
#include <future>
#include <memory>
#include <thread>
#include <vector>

#ifdef Q_OS_WIN
#include <windows.h>
#endif

namespace pa1664::remote {

namespace {

// 固定长度比较，避免按字节提前返回泄漏 HMAC 前缀（与其它通道保持一致）。
bool constantTimeEquals(const QByteArray& left, const QByteArray& right) {
  if (left.size() != right.size()) return false;
  unsigned char diff = 0;
  for (int i = 0; i < left.size(); ++i)
    diff |= static_cast<unsigned char>(left.at(i) ^ right.at(i));
  return diff == 0;
}

bool isSha256Hex(const QByteArray& value) {
  if (value.size() != 64) return false;
  for (char ch : value) {
    const bool digit = ch >= '0' && ch <= '9';
    const bool lower = ch >= 'a' && ch <= 'f';
    if (!digit && !lower) return false;
  }
  return true;
}

// 继承当前进程的完整命令行（监听地址与四个端口都沿用现场配置），只把
// “等待旧进程”参数换成当前 PID，避免重启几次后命令行无限累加。
QStringList replacementArguments(qint64 previousPid) {
  QStringList args = QCoreApplication::arguments().mid(1);
  for (int i = args.size() - 1; i >= 0; --i) {
    if (args.at(i) == QStringLiteral("--restart-after-pid")) {
      args.removeAt(i);
      if (i < args.size()) args.removeAt(i);
    } else if (args.at(i).startsWith(QStringLiteral("--restart-after-pid="))) {
      args.removeAt(i);
    }
  }
  args << QStringLiteral("--restart-after-pid") << QString::number(previousPid);
  return args;
}

bool spawnReplacement(qint64 previousPid) {
  return QProcess::startDetached(
      QCoreApplication::applicationFilePath(), replacementArguments(previousPid),
      QCoreApplication::applicationDirPath());
}

bool spawnHidden(const QString& program, const QString& arguments,
                 const QString& workingDirectory = QString()) {
#ifdef Q_OS_WIN
  const QString appPath = QDir::toNativeSeparators(program);
  std::wstring appW = appPath.toStdWString();
  std::wstring argsW = arguments.toStdWString();
  std::vector<wchar_t> cmdBuf(argsW.begin(), argsW.end());
  cmdBuf.push_back(L'\0');
  const QString workDir = QDir::toNativeSeparators(workingDirectory);
  const std::wstring workW = workDir.toStdWString();
  STARTUPINFOW startup{};
  startup.cb = sizeof(startup);
  PROCESS_INFORMATION process{};
  const BOOL ok = CreateProcessW(
      appW.c_str(), cmdBuf.data(), nullptr, nullptr, FALSE,
      CREATE_NO_WINDOW | CREATE_NEW_PROCESS_GROUP, nullptr,
      workDir.isEmpty() ? nullptr : workW.c_str(), &startup, &process);
  if (!ok) return false;
  CloseHandle(process.hThread);
  CloseHandle(process.hProcess);
  return true;
#else
  return QProcess::startDetached(program, QStringList{arguments}, workingDirectory);
#endif
}

bool spawnUpdateHelper(const QString& scriptPath) {
  const QString comspec = qEnvironmentVariable(
      "ComSpec", QStringLiteral("C:\\Windows\\System32\\cmd.exe"));
  const QString commandLine = QStringLiteral("\"%1\" /d /s /c \"\"%2\"\"")
                                  .arg(QDir::toNativeSeparators(comspec),
                                       QDir::toNativeSeparators(scriptPath));
  return spawnHidden(comspec, commandLine);
}

// 在主机日志目录生成更新脚本：等旧主机退出 -> 备份 config -> 静默安装
// -> 恢复 config -> 启动新主机；脚本执行细节写到 logs\remote_update.log，
// 现场即使没有远程桌面也能从日志判断更新是否完成。
QString writeUpdateHelperScript(const QString& installerPath, qint64 oldPid) {
  const QString appFilePath = QCoreApplication::applicationFilePath();
  const QString appDir = QFileInfo(appFilePath).absolutePath();
  const QString logDir = QDir(appDir).filePath(QStringLiteral("logs"));
  QDir().mkpath(logDir);
  const QString scriptPath =
      QDir(logDir).filePath(QStringLiteral("remote_update.cmd"));
  const QString helperLog =
      QDir(logDir).filePath(QStringLiteral("remote_update.log"));
  const QString installerLog =
      QDir(logDir).filePath(QStringLiteral("remote_update_installer.log"));
  const QString targetExe = QDir::toNativeSeparators(appFilePath);
  const QString targetDir = QDir::toNativeSeparators(appDir);
  const QString installer = QDir::toNativeSeparators(installerPath);
  // 现场小车端安装在当前用户 Local\Programs 目录，用 /CURRENTUSER 避免弹出
  // 无人值守时看不到的 UAC 提权窗口，Inno 的 UsePreviousAppDir 会复用原目录。
  const bool perUserInstall =
      appFilePath.contains(QStringLiteral("/appdata/local/"), Qt::CaseInsensitive) ||
      appFilePath.contains(QStringLiteral("\\appdata\\local\\"), Qt::CaseInsensitive);
  const QString privilegeFlag =
      perUserInstall ? QStringLiteral(" /CURRENTUSER") : QString();

  QString script = QStringLiteral(
      "@echo off\r\n"
      "setlocal EnableExtensions\r\n"
      "set \"OLDPID=@OLDPID@\"\r\n"
      "set \"TARGET=@TARGET@\"\r\n"
      "set \"TARGETDIR=@TARGETDIR@\"\r\n"
      "set \"INSTALLER=@INSTALLER@\"\r\n"
      "set \"LOGFILE=@LOGFILE@\"\r\n"
      "echo [%date% %time%] remote update helper start oldpid=%OLDPID% > \"%LOGFILE%\"\r\n"
      "for /L %%I in (1,1,25) do (\r\n"
      "  tasklist /FI \"PID eq %OLDPID%\" /NH 2>nul | find /I \"PA1664RobotHost.exe\" >nul\r\n"
      "  if errorlevel 1 goto install\r\n"
      "  ping -n 2 127.0.0.1 >nul\r\n"
      ")\r\n"
      "echo [%date% %time%] old host still alive, taskkill >> \"%LOGFILE%\"\r\n"
      "taskkill /F /PID %OLDPID% >> \"%LOGFILE%\" 2>&1\r\n"
      ":install\r\n"
      "taskkill /F /IM PA1664RobotHost.exe >> \"%LOGFILE%\" 2>&1\r\n"
      "ping -n 2 127.0.0.1 >nul\r\n"
      "if exist \"%TARGETDIR%\\config\" (\r\n"
      "  if exist \"%TARGETDIR%\\config.remote_update_backup\" rmdir /S /Q \"%TARGETDIR%\\config.remote_update_backup\" >nul 2>&1\r\n"
      "  xcopy /E /I /Y /Q \"%TARGETDIR%\\config\" \"%TARGETDIR%\\config.remote_update_backup\" >nul 2>&1\r\n"
      ")\r\n"
      "echo [%date% %time%] running installer >> \"%LOGFILE%\"\r\n"
      "\"%INSTALLER%\" /VERYSILENT /SUPPRESSMSGBOXES /NORESTART /SP- /CLOSEAPPLICATIONS@PRIVILEGEFLAG@ /LOG=\"@INSTALLERLOG@\" >> \"%LOGFILE%\" 2>&1\r\n"
      "echo [%date% %time%] installer exit=%errorlevel% >> \"%LOGFILE%\"\r\n"
      "if exist \"%TARGETDIR%\\config.remote_update_backup\" (\r\n"
      "  if exist \"%TARGETDIR%\\config\" (\r\n"
      "    xcopy /E /I /Y /Q \"%TARGETDIR%\\config.remote_update_backup\" \"%TARGETDIR%\\config\" >nul 2>&1\r\n"
      "  ) else (\r\n"
      "    move \"%TARGETDIR%\\config.remote_update_backup\" \"%TARGETDIR%\\config\" >nul 2>&1\r\n"
      "  )\r\n"
      "  rmdir /S /Q \"%TARGETDIR%\\config.remote_update_backup\" >nul 2>&1\r\n"
      ")\r\n"
      "ping -n 2 127.0.0.1 >nul\r\n"
      "if exist \"%TARGET%\" (\r\n"
      "  start \"\" /D \"%TARGETDIR%\" \"%TARGET%\"\r\n"
      "  echo [%date% %time%] started target >> \"%LOGFILE%\"\r\n"
      ") else (\r\n"
      "  echo [%date% %time%] target missing %TARGET% >> \"%LOGFILE%\"\r\n"
      ")\r\n"
      "del \"%INSTALLER%\" >nul 2>&1\r\n"
      "ping -n 2 127.0.0.1 >nul\r\n"
      "del \"%~f0\" >nul 2>&1\r\n");
  script.replace(QStringLiteral("@OLDPID@"), QString::number(oldPid));
  script.replace(QStringLiteral("@TARGET@"), targetExe);
  script.replace(QStringLiteral("@TARGETDIR@"), targetDir);
  script.replace(QStringLiteral("@INSTALLER@"), installer);
  script.replace(QStringLiteral("@LOGFILE@"), QDir::toNativeSeparators(helperLog));
  script.replace(QStringLiteral("@INSTALLERLOG@"),
                 QDir::toNativeSeparators(installerLog));
  script.replace(QStringLiteral("@PRIVILEGEFLAG@"), privilegeFlag);

  QFile file(scriptPath);
  if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate)) return {};
  const QByteArray bytes = script.toLocal8Bit();
  if (file.write(bytes) != bytes.size()) return {};
  file.close();
  return scriptPath;
}

bool receiveInstaller(QTcpSocket* socket, const QByteArray& initial,
                      qint64 expectedSize, const QByteArray& expectedSha,
                      const QString& destPath, QByteArray* errorCode) {
  QDir().mkpath(QFileInfo(destPath).absolutePath());
  QFile out(destPath);
  if (!out.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
    *errorCode = "io_error";
    return false;
  }
  QCryptographicHash hash(QCryptographicHash::Sha256);
  qint64 received = 0;
  qint64 lastActivity = QDateTime::currentMSecsSinceEpoch();
  auto writeData = [&](const QByteArray& data) -> bool {
    if (data.isEmpty()) return true;
    if (received + data.size() > expectedSize) {
      *errorCode = "size_mismatch";
      return false;
    }
    if (out.write(data) != data.size()) {
      *errorCode = "io_error";
      return false;
    }
    hash.addData(data);
    received += data.size();
    lastActivity = QDateTime::currentMSecsSinceEpoch();
    return true;
  };
  auto cleanup = [&] {
    out.close();
    QFile::remove(destPath);
  };
  if (!initial.isEmpty()) {
    QByteArray head = initial;
    if (head.size() > expectedSize) head.truncate(expectedSize);
    if (!writeData(head)) {
      cleanup();
      return false;
    }
  }
  while (received < expectedSize) {
    const qint64 available = socket->bytesAvailable();
    if (available > 0) {
      const QByteArray chunk =
          socket->read(qMin<qint64>(available, expectedSize - received));
      if (chunk.isEmpty()) break;
      if (!writeData(chunk)) {
        cleanup();
        return false;
      }
      continue;
    }
    if (socket->state() != QAbstractSocket::ConnectedState) {
      *errorCode = "upload_aborted";
      break;
    }
    if (QDateTime::currentMSecsSinceEpoch() - lastActivity >
        kAdminUpdateIdleTimeoutMs) {
      *errorCode = "upload_aborted";
      break;
    }
    if (!socket->waitForReadyRead(1000)) {
      if (socket->state() != QAbstractSocket::ConnectedState) {
        *errorCode = "upload_aborted";
        break;
      }
    }
  }
  out.flush();
  out.close();
  if (received != expectedSize) {
    if (errorCode->isEmpty()) *errorCode = "upload_aborted";
    QFile::remove(destPath);
    return false;
  }
  {
    QFile check(destPath);
    if (!check.open(QIODevice::ReadOnly) || check.read(2) != QByteArray("MZ")) {
      check.close();
      QFile::remove(destPath);
      *errorCode = "not_pe";
      return false;
    }
  }
  const QByteArray actualSha = hash.result().toHex().toLower();
  if (actualSha != expectedSha) {
    QFile::remove(destPath);
    *errorCode = "hash_mismatch";
    return false;
  }
  return true;
}

// 事件循环被卡死时 quit() 的 queued 调用永远不会被处理，这里必须有硬兜底：
// 超时直接结束本进程，新进程的等待逻辑才知道该接管了。
void armForcedExit() {
  static std::atomic<bool> armed{false};
  if (armed.exchange(true)) return;
  std::thread([] {
    std::this_thread::sleep_for(std::chrono::milliseconds(kAdminGracefulStopMs));
    qWarning().noquote()
        << "HOST_RESTART_FORCE_EXIT: event loop did not quit in time, "
           "terminating this process so the replacement can take over";
#ifdef Q_OS_WIN
    TerminateProcess(GetCurrentProcess(), 0);
#endif
    std::_Exit(0);
  }).detach();
}

} // namespace

HostRestartServer::~HostRestartServer() { stop(); }

bool HostRestartServer::start(const QHostAddress& address, quint16 port,
                              QString* error) {
  if (error) error->clear();
  if (running_.load()) return true;
  address_ = address;
  port_ = port;
  stopRequested_.store(false);
  running_.store(true);

  // 监听结果是同步返回给调用方的：主服务不该在“重启通道是否可用”上等，
  // 也不能假设它一定可用，所以这里只等 listen() 本身的结果。
  auto ready = std::make_shared<std::promise<bool>>();
  std::future<bool> listening = ready->get_future();
  thread_ = std::thread([this, ready] { runLoop(ready); });

  const bool ok = listening.get();
  running_.store(ok);
  if (!ok && error) {
    *error = QStringLiteral("运维重启端口 %1 监听失败").arg(port_);
    if (thread_.joinable()) thread_.join();
  }
  return ok;
}

void HostRestartServer::runLoop(std::shared_ptr<std::promise<bool>> ready) {
  QTcpServer server;
  const bool ok = server.listen(address_, port_);
  listening_.store(ok);
  // 监听结果必须在这里就交出去：runLoop 的循环要一直跑到进程退出，
  // 放在它之后 set_value 会让 start() 永久阻塞。
  ready->set_value(ok);
  if (!ok) return;

  // 500 ms 醒一次检查停止标志：stop() 不必等来一个连接才能退出。
  while (!stopRequested_.load()) {
    if (!server.waitForNewConnection(500)) continue;
    while (!stopRequested_.load()) {
      QTcpSocket* socket = server.nextPendingConnection();
      if (!socket) break;
      handleClient(socket);
    }
  }
  server.close();
  listening_.store(false);
}

void HostRestartServer::handleClient(QTcpSocket* socket) {
  const QString peer = QStringLiteral("%1:%2")
                           .arg(socket->peerAddress().toString())
                           .arg(socket->peerPort());

  QByteArray nonce(kAdminNonceBytes, Qt::Uninitialized);
  for (int i = 0; i < kAdminNonceBytes; ++i)
    nonce[i] = static_cast<char>(QRandomGenerator::global()->bounded(256));

  socket->write(QByteArray(kAdminRestartGreeting) + ' ' + nonce.toHex() + '\n');
  socket->flush();

  QByteArray buffered;
  QByteArray requestLine;
  QByteArray leftover;
  const qint64 deadline =
      QDateTime::currentMSecsSinceEpoch() + kAdminHandshakeTimeoutMs;
  while (QDateTime::currentMSecsSinceEpoch() < deadline) {
    const qint64 remain = deadline - QDateTime::currentMSecsSinceEpoch();
    if (remain <= 0) break;
    if (socket->bytesAvailable() <= 0 &&
        !socket->waitForReadyRead(static_cast<int>(remain))) {
      break;
    }
    buffered += socket->read(512);
    const int end = buffered.indexOf('\n');
    if (end >= 0) {
      requestLine = buffered.left(end);
      leftover = buffered.mid(end + 1);
      break;
    }
    if (buffered.size() > 512) break;
  }

  bool accepted = false;
  bool isUpdate = false;
  qint64 updateSize = 0;
  QByteArray updateSha;
  const QList<QByteArray> parts = requestLine.trimmed().simplified().split(' ');
  if (parts.size() == 2 && parts.at(0) == kAdminRestartCommand) {
    const QByteArray expected = QMessageAuthenticationCode::hash(
        nonce.toHex(), QByteArray(kAdminRestartSecret),
        QCryptographicHash::Sha256).toHex();
    accepted = constantTimeEquals(parts.at(1).toLower(), expected);
  } else if (parts.size() == 4 && parts.at(0) == kAdminUpdateCommand) {
    bool sizeOk = false;
    updateSize = parts.at(2).toLongLong(&sizeOk);
    updateSha = parts.at(3).toLower();
    if (sizeOk && updateSize > 0 && updateSize <= kAdminUpdateMaxBytes &&
        isSha256Hex(updateSha)) {
      const QByteArray macInput = nonce.toHex() + ':' +
                                  QByteArray::number(updateSize) + ':' +
                                  updateSha;
      const QByteArray expected = QMessageAuthenticationCode::hash(
          macInput, QByteArray(kAdminRestartSecret),
          QCryptographicHash::Sha256).toHex();
      accepted = constantTimeEquals(parts.at(1).toLower(), expected);
      isUpdate = accepted;
    }
  }

  if (!accepted) {
    qWarning().noquote() << "HOST_RESTART_REJECTED"
                         << QStringLiteral("peer=%1 reason=bad_handshake").arg(peer);
    socket->write("ERR auth\n");
    socket->flush();
    socket->waitForBytesWritten(500);
    delete socket;
    return;
  }

  const qint64 selfPid = QCoreApplication::applicationPid();

  if (isUpdate) {
    const QString updateDir = QDir(QCoreApplication::applicationDirPath())
                                  .filePath(QStringLiteral("update"));
    const QString installerPath =
        QDir(updateDir).filePath(QStringLiteral("PA1664RobotHost_Setup_update.exe"));
    socket->write("READY\n");
    socket->flush();
    socket->waitForBytesWritten(500);
    qInfo().noquote() << "HOST_UPDATE_RECEIVING"
                      << QStringLiteral("peer=%1 size=%2 sha256=%3")
                             .arg(peer)
                             .arg(updateSize)
                             .arg(QString::fromLatin1(updateSha));

    QByteArray errorCode;
    const bool received = receiveInstaller(
        socket, leftover, updateSize, updateSha, installerPath, &errorCode);
    if (!received) {
      const QByteArray reason =
          errorCode.isEmpty() ? QByteArray("upload_aborted") : errorCode;
      qWarning().noquote()
          << "HOST_UPDATE_REJECTED" << QStringLiteral("peer=%1 reason=%2")
                                         .arg(peer, QString::fromLatin1(reason));
      socket->write("ERR " + reason + "\n");
      socket->flush();
      socket->waitForBytesWritten(500);
      delete socket;
      return;
    }
    const QString scriptPath = writeUpdateHelperScript(installerPath, selfPid);
    const bool spawned = !scriptPath.isEmpty() && spawnUpdateHelper(scriptPath);
    if (!spawned) {
      qWarning().noquote()
          << "HOST_UPDATE_SPAWN_FAILED" << QStringLiteral("peer=%1 script=%2")
                                            .arg(peer, scriptPath);
      QFile::remove(installerPath);
      socket->write("ERR spawn_failed\n");
      socket->flush();
      socket->waitForBytesWritten(500);
      delete socket;
      return;
    }
    socket->write("OK " + QByteArray::number(updateSize) + '\n');
    socket->flush();
    socket->waitForBytesWritten(1000);
    delete socket;
    qWarning().noquote()
        << "HOST_UPDATE_REQUESTED"
        << QStringLiteral("peer=%1 pid=%2 size=%3 script=%4 spawn=OK")
               .arg(peer)
               .arg(selfPid)
               .arg(updateSize)
               .arg(scriptPath);
    if (QCoreApplication* app = QCoreApplication::instance()) {
      QMetaObject::invokeMethod(app, [] { QCoreApplication::quit(); },
                                Qt::QueuedConnection);
    }
    armForcedExit();
    return;
  }

  socket->write("OK " + QByteArray::number(selfPid) + '\n');
  socket->flush();
  socket->waitForBytesWritten(500);
  delete socket;

  // 先拉起替代进程再退出：如果替代进程根本没起来，自杀等于把主机彻底弄丢，
  // 这种情况宁可留在原地让现场还能手工处理。
  const bool spawned = spawnReplacement(selfPid);
  qWarning().noquote() << "HOST_RESTART_REQUESTED"
                       << QStringLiteral("peer=%1 pid=%2 spawn=%3")
                              .arg(peer)
                              .arg(selfPid)
                              .arg(spawned ? QStringLiteral("OK")
                                           : QStringLiteral("FAILED"));
  if (!spawned) return;

  if (QCoreApplication* app = QCoreApplication::instance()) {
    QMetaObject::invokeMethod(app, [] { QCoreApplication::quit(); },
                              Qt::QueuedConnection);
  }
  armForcedExit();
}

void HostRestartServer::stop() {
  stopRequested_.store(true);
  running_.store(false);
  if (thread_.joinable()) thread_.join();
  listening_.store(false);
}

} // namespace pa1664::remote
