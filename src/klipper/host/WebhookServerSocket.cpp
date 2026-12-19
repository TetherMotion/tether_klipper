// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file WebhookServerSocket.cpp
 * @brief Master port of klippy/webhooks.py ServerSocket + ClientConnection
 * (see WebhookServerSocket.hpp).
 */

#include "tether/klipper/host/WebhookServerSocket.hpp"

#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Webhooks.hpp"
#include "tether/klipper/klippy/JsonValue.hpp"
#include "tether/klipper/StatusJson.hpp"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <stdexcept>
#include <vector>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

namespace tether::klipper::host {
namespace {

/// Upstream sock.recv(4096) per fd wake.
constexpr size_t kRecvChunk = 4096;
constexpr char kFrameSep = '\x03';

void setNonBlocking(int fd)
{
    int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0)
        fcntl(fd, F_SETFL, flags | O_NONBLOCK);
}

std::string clientInfoRepr(const StatusMap& info)
{
    // Upstream logs repr(client_info); compact JSON is the closest
    // machine-readable equivalent for rollover info text.
    return statusMapToJson(info).dump();
}

} // namespace

// ---------------------------------------------------------------------------
// WebhookClientConnection (upstream ClientConnection)
// ---------------------------------------------------------------------------

WebhookClientConnection::WebhookClientConnection(
    WebhookServerSocket& server, int fd)
    : server_(server),
      printer_(server.printer_),
      webhooks_(server.webhooks_),
      reactor_(server.reactor_),
      uid_(server.nextUid_++),
      fd_(fd)
{
    fdHandle_ = reactor_.registerFd(
        fd_,
        [this](double eventtime) { processReceived(eventtime); },
        [this](double) { doSend(); });
    // Upstream set_client_info("?", "New connection").
    const std::string logId = "webhooks " + std::to_string(uid_);
    printer_.log("webhooks client " + std::to_string(uid_) +
                 ": New connection");
    printer_.setRolloverInfo(logId,
                             "webhooks client " + std::to_string(uid_) +
                                 ": '?'",
                             false);
}

WebhookClientConnection::~WebhookClientConnection()
{
    close();
}

void WebhookClientConnection::close()
{
    if (fdHandle_ == nullptr)
        return;
    // Upstream set_client_info(None, "Disconnected").
    printer_.log("webhooks client " + std::to_string(uid_) +
                 ": Disconnected");
    printer_.setRolloverInfo("webhooks " + std::to_string(uid_),
                             std::nullopt, false);
    reactor_.unregisterFd(fdHandle_);
    fdHandle_ = nullptr;
    if (fd_ >= 0)
    {
        ::close(fd_);
        fd_ = -1;
    }
    server_.popClient(uid_);
}

void WebhookClientConnection::setClientInfo(const StatusMap* info)
{
    const std::string uid = std::to_string(uid_);
    const std::string logId = "webhooks " + uid;
    if (!info)
    {
        printer_.setRolloverInfo(logId, std::nullopt, false);
        return;
    }
    const std::string repr = clientInfoRepr(*info);
    // Upstream: log "Client info <repr>", rollover "<repr>" only.
    printer_.log("webhooks client " + uid + ": Client info " + repr);
    printer_.setRolloverInfo(logId,
                             "webhooks client " + uid + ": " + repr,
                             false);
}

void WebhookClientConnection::dumpRequestLog() const
{
    std::string out = "Dumping " + std::to_string(requestLog_.size()) +
                      " requests for client " + std::to_string(uid_);
    for (const auto& [eventtime, request] : requestLog_)
    {
        char buf[64];
        std::snprintf(buf, sizeof(buf), "%f", eventtime);
        out += "\nReceived " + std::string(buf) + ": " + request;
    }
    printer_.log(out);
}

void WebhookClientConnection::processReceived(double eventtime)
{
    char buf[kRecvChunk];
    ssize_t n = ::recv(fd_, buf, sizeof(buf), 0);
    if (n < 0)
    {
        // Upstream: EBADF -> treat as closed; other errors -> ignore
        // (level-triggered poll refires).
        if (errno == EBADF)
            n = 0;
        else
            return;
    }
    if (n == 0)
    {
        // Socket closed.
        close();
        return;
    }
    const std::string data(buf, static_cast<size_t>(n));

    // Upstream data.split(b'\x03'): first piece joins partial_data, the
    // trailing piece becomes the new partial_data.
    std::vector<std::string> requests;
    size_t pos = 0;
    while (true)
    {
        size_t sep = data.find(kFrameSep, pos);
        if (sep == std::string::npos)
        {
            requests.push_back(data.substr(pos));
            break;
        }
        requests.push_back(data.substr(pos, sep - pos));
        pos = sep + 1;
    }
    requests.front() = partialData_ + requests.front();
    partialData_ = requests.back();
    requests.pop_back();

    for (auto& req : requests)
    {
        requestLog_.push_back({eventtime, req});
        while (requestLog_.size() > kWebhookRequestLogSize)
            requestLog_.pop_front();
        processFrameBytes(req);
    }
}

void WebhookClientConnection::processFrameBytes(const std::string& frame)
{
    // Upstream WebRequest(self, req): json_loads + dict/method/params
    // validation; malformed frames are logged and dropped with no reply.
    auto parsed = klippy::JsonValue::parse(frame);
    const auto bad = [&]() {
        printer_.log("webhooks: Error decoding Server Request " + frame);
    };
    if (!parsed || !parsed->isObject())
    {
        bad();
        return;
    }
    const auto* methodVal = parsed->find("method");
    if (!methodVal || !methodVal->isString())
    {
        bad();
        return;
    }
    StatusMap params;
    if (const auto* paramsVal = parsed->find("params"))
    {
        if (!paramsVal->isObject())
        {
            bad();
            return;
        }
        // jsonToStatusValue on an object always yields a StatusMap.
        StatusValue pv = jsonToStatusValue(*paramsVal);
        auto* m = std::get_if<std::unique_ptr<StatusMap>>(&pv.data);
        if (!m)
        {
            bad();
            return;
        }
        params = std::move(**m);
    }
    std::optional<StatusValue> id;
    if (const auto* idVal = parsed->find("id");
        idVal && !idVal->isNull())
        id = jsonToStatusValue(*idVal);

    // Upstream defers each request through reactor.register_callback so
    // requests are processed one per reactor iteration, in order. The
    // decoded payload is heap-held because StatusMap is move-only and
    // std::function callbacks must be copyable.
    struct DecodedRequest {
        std::string method;
        StatusMap params;
        std::optional<StatusValue> id;
    };
    auto req = std::make_shared<DecodedRequest>(DecodedRequest{
        methodVal->asString(), std::move(params), std::move(id)});
    auto self = shared_from_this();
    reactor_.registerCallback(
        [self, req](double) {
            self->webhooks_.handleRequest(
                self, req->method, std::move(req->params),
                std::move(req->id));
        });
}

void WebhookClientConnection::send(const StatusMap& data)
{
    try
    {
        // Upstream json_dumps(data) + b'\x03' appended to send_buffer.
        sendBuffer_ += statusMapToJson(data).dump();
        sendBuffer_ += kFrameSep;
    }
    catch (const std::exception& e)
    {
        const std::string msg =
            "json encoding error: " + std::string(e.what());
        printer_.log(msg);
        printer_.invokeShutdown(msg);
        return;
    }
    if (!isBlocking_)
        doSend();
}

void WebhookClientConnection::doSend()
{
    if (fdHandle_ == nullptr)
        return;
    ssize_t sent = ::send(fd_, sendBuffer_.data(), sendBuffer_.size(),
                          MSG_NOSIGNAL);
    if (sent < 0)
    {
        if (errno == EAGAIN || errno == EWOULDBLOCK)
            sent = 0;
        else
        {
            printer_.log("webhooks: socket write error " +
                         std::to_string(uid_));
            close();
            return;
        }
    }
    if (static_cast<size_t>(sent) < sendBuffer_.size())
    {
        if (!isBlocking_)
        {
            reactor_.setFdWake(fdHandle_, false, true);
            isBlocking_ = true;
            blockingCount_ = 5;
        }
    }
    else if (isBlocking_)
    {
        reactor_.setFdWake(fdHandle_, true, false);
        isBlocking_ = false;
    }
    sendBuffer_.erase(0, static_cast<size_t>(sent));
}

// ---------------------------------------------------------------------------
// WebhookServerSocket (upstream ServerSocket)
// ---------------------------------------------------------------------------

WebhookServerSocket::WebhookServerSocket(Webhooks& webhooks,
                                         Printer& printer)
    : webhooks_(webhooks),
      printer_(printer),
      reactor_(printer.reactor())
{
    const StartArgs& args = printer_.startArgs();
    // Upstream: disabled without apiserver or under debuginput file mode.
    if (args.apiserver.empty() || args.debuginput.has_value())
        return;

    socketPath_ = args.apiserver;
    removeSocketFile(socketPath_);

    listenFd_ = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (listenFd_ < 0)
        throw std::runtime_error("webhooks: socket() failed: " +
                                 std::string(std::strerror(errno)));
    setNonBlocking(listenFd_);

    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    if (socketPath_.size() >= sizeof(addr.sun_path))
    {
        ::close(listenFd_);
        listenFd_ = -1;
        throw std::runtime_error("webhooks: socket path too long: " +
                                 socketPath_);
    }
    std::strncpy(addr.sun_path, socketPath_.c_str(),
                 sizeof(addr.sun_path) - 1);
    if (::bind(listenFd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) <
        0)
    {
        const std::string err = std::strerror(errno);
        ::close(listenFd_);
        listenFd_ = -1;
        throw std::runtime_error("webhooks: bind(" + socketPath_ +
                                 ") failed: " + err);
    }
    if (::listen(listenFd_, 1) < 0)
    {
        const std::string err = std::strerror(errno);
        ::close(listenFd_);
        listenFd_ = -1;
        ::unlink(socketPath_.c_str());
        throw std::runtime_error("webhooks: listen() failed: " + err);
    }

    listenHandle_ = reactor_.registerFd(
        listenFd_, [this](double eventtime) { handleAccept(eventtime); });
    enabled_ = true;

    // Upstream registers klippy:disconnect / klippy:analyze_shutdown.
    printer_.registerEventHandler(
        "klippy:disconnect",
        [this](const EventArgs&) -> StatusValue {
            handleDisconnect();
            return statusNull();
        });
    printer_.registerEventHandler(
        "klippy:analyze_shutdown",
        [this](const EventArgs& args) -> StatusValue {
            handleAnalyzeShutdown(args);
            return statusNull();
        });
}

WebhookServerSocket::~WebhookServerSocket()
{
    // Upstream _handle_disconnect semantics on teardown.
    for (auto& [uid, client] : clients_)
        client->close();
    clients_.clear();
    if (listenHandle_)
    {
        reactor_.unregisterFd(listenHandle_);
        listenHandle_ = nullptr;
    }
    if (listenFd_ >= 0)
    {
        ::close(listenFd_);
        listenFd_ = -1;
    }
}

void WebhookServerSocket::removeSocketFile(const std::string& path)
{
    if (::unlink(path.c_str()) == 0 || errno == ENOENT)
        return;
    // Upstream os.remove: only real failures (existing path we cannot
    // remove) are fatal; a missing file is fine.
    struct stat st {};
    if (::lstat(path.c_str(), &st) == 0)
    {
        printer_.log("webhooks: Unable to delete socket file '" + path +
                     "'");
        throw std::runtime_error("webhooks: unable to remove socket file " +
                                 path);
    }
}

void WebhookServerSocket::handleAccept(double /*eventtime*/)
{
    if (listenFd_ < 0)
        return;
    int fd = ::accept(listenFd_, nullptr, nullptr);
    if (fd < 0)
        return; // EAGAIN or real error: upstream ignores both
    setNonBlocking(fd);
    auto client = std::make_shared<WebhookClientConnection>(*this, fd);
    clients_[client->uid()] = std::move(client);
}

void WebhookServerSocket::popClient(uint64_t uid)
{
    clients_.erase(uid);
}

void WebhookServerSocket::handleDisconnect()
{
    for (auto& [uid, client] : clients_)
        client->close();
    clients_.clear();
    if (listenHandle_)
    {
        reactor_.unregisterFd(listenHandle_);
        listenHandle_ = nullptr;
    }
    if (listenFd_ >= 0)
    {
        ::close(listenFd_);
        listenFd_ = -1;
    }
}

void WebhookServerSocket::handleAnalyzeShutdown(const EventArgs& /*args*/)
{
    for (auto& [uid, client] : clients_)
        client->dumpRequestLog();
}

void WebhookServerSocket::stats(double /*eventtime*/)
{
    // Upstream: once per second, close clients that stayed blocked on a
    // partial write for more than 5 stats ticks.
    for (auto& [uid, client] : clients_)
    {
        if (client->isBlocking_)
        {
            client->blockingCount_ -= 1;
            if (client->blockingCount_ < 0)
            {
                printer_.log("Closing unresponsive client " +
                             std::to_string(uid));
                client->close();
            }
        }
    }
}

} // namespace tether::klipper::host
