#pragma once

/**
 * @file WebhookServerSocket.hpp
 * @brief Master port of klippy/webhooks.py ServerSocket + ClientConnection:
 * the AF_UNIX 'apiserver' transport carrying WebRequest frames
 * (compact JSON + 0x03) between external clients and the Webhooks object.
 *
 * The socket self-disables exactly like upstream: no apiserver configured
 * or debuginput active -> no bind, no clients, stats() is a no-op.
 */

#include "Reactor.hpp"
#include "StatusTypes.hpp"
#include "Webhooks.hpp"

#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>

namespace tether::klipper::host {

class Webhooks;

/// Upstream webhooks.REQUEST_LOG_SIZE.
inline constexpr size_t kWebhookRequestLogSize = 20;

class WebhookServerSocket;

/**
 * Upstream webhooks.ClientConnection: one accepted AF_UNIX client.
 * Implements the WebhookClient transport interface used by Webhooks,
 * GCodeHelper and QueryStatusHelper.
 */
class WebhookClientConnection
    : public WebhookClient,
      public std::enable_shared_from_this<WebhookClientConnection> {
public:
    WebhookClientConnection(WebhookServerSocket& server, int fd);
    ~WebhookClientConnection() override;

    uint64_t uid() const override { return uid_; }
    bool isClosed() const override { return fdHandle_ == nullptr; }
    void send(const StatusMap& data) override;
    void setClientInfo(const StatusMap* info) override;

    /// Upstream close(): unregister fd, close socket, drop from server.
    void close();
    /// Upstream dump_request_log() for klippy:analyze_shutdown.
    void dumpRequestLog() const;

private:
    void processReceived(double eventtime);
    void doSend();
    void processFrameBytes(const std::string& frame);

    WebhookServerSocket& server_;
    Printer& printer_;
    Webhooks& webhooks_;
    Reactor& reactor_;
    const uint64_t uid_;
    int fd_ = -1;
    FdHandle fdHandle_;
    std::string partialData_;
    std::string sendBuffer_;
    bool isBlocking_ = false;
    int blockingCount_ = 0;
    /// Upstream request_log: deque[(eventtime, request-bytes)], cap 20.
    std::deque<std::pair<double, std::string>> requestLog_;

    friend class WebhookServerSocket;
};

/**
 * Upstream webhooks.ServerSocket: owns the listening AF_UNIX socket and
 * the live client set. Constructed by Webhooks (upstream __init__ order).
 */
class WebhookServerSocket {
public:
    WebhookServerSocket(Webhooks& webhooks, Printer& printer);
    ~WebhookServerSocket();

    WebhookServerSocket(const WebhookServerSocket&) = delete;
    WebhookServerSocket& operator=(const WebhookServerSocket&) = delete;

    /// True when the apiserver socket was actually bound.
    bool enabled() const { return enabled_; }

    /// Upstream stats(eventtime): once-per-second unresponsive-client
    /// check driven through the object stats path (PrinterStats).
    void stats(double eventtime);

private:
    void handleAccept(double eventtime);
    void handleDisconnect();
    void handleAnalyzeShutdown(const EventArgs& args);
    void removeSocketFile(const std::string& path);
    void popClient(uint64_t uid);

    Webhooks& webhooks_;
    Printer& printer_;
    Reactor& reactor_;
    int listenFd_ = -1;
    FdHandle listenHandle_;
    std::string socketPath_;
    bool enabled_ = false;
    std::map<uint64_t, std::shared_ptr<WebhookClientConnection>> clients_;
    uint64_t nextUid_ = 1;

    friend class WebhookClientConnection;
};

} // namespace tether::klipper::host
