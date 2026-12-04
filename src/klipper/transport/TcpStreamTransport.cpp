/**
 * @file TcpStreamTransport.cpp
 * @brief TCP/IP stream transport implementation.
 *
 * Delegates connection setup to `tether::platform::posixTcpConnect()` /
 * `posixTcpListenAccept()` and data transfer to `tether::io::TcpTransport`,
 * eliminating the duplicated POSIX socket code that previously existed here.
 */

#include "tether/klipper/transport/TcpStreamTransport.hpp"

#if !defined(ESP_PLATFORM)

#include <sys/ioctl.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <unistd.h>
#include <poll.h>

namespace tether::klipper::transport {

TcpStreamTransport::~TcpStreamTransport() {
    close();
}

bool TcpStreamTransport::open() {
    if (open_) return true;

    if (config_.mode == "server") {
        // Persistent server: keep the listen socket open for the lifetime of
        // the transport and (re-)accept clients lazily.  A Klipper host
        // reconnects on every restart/firmware_restart, so accepting exactly
        // one connection is not viable for a device emulation.
        listenFd_ = ::socket(AF_INET, SOCK_STREAM, 0);
        if (listenFd_ < 0) return false;
        int yes = 1;
        ::setsockopt(listenFd_, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
        struct sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = INADDR_ANY;
        addr.sin_port = htons(config_.port);
        if (::bind(listenFd_, reinterpret_cast<struct sockaddr*>(&addr),
                   sizeof(addr)) < 0 ||
            ::listen(listenFd_, config_.backlog) < 0) {
            ::close(listenFd_);
            listenFd_ = -1;
            return false;
        }
        open_ = true;
        acceptClient(config_.timeoutMs);
        return true;
    }

    int fd = tether::platform::posixTcpConnect(
        config_.host, config_.port, config_.timeoutMs);
    if (fd < 0) return false;

    transport_ = std::make_unique<tether::io::TcpTransport>(fd);
    open_ = true;
    return true;
}

void TcpStreamTransport::acceptClient(int timeoutMs) {
    if (listenFd_ < 0 || transport_) return;
    struct pollfd pfd{listenFd_, POLLIN, 0};
    if (::poll(&pfd, 1, timeoutMs) <= 0) return;
    int fd = ::accept(listenFd_, nullptr, nullptr);
    if (fd < 0) return;
    int one = 1;
    ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    transport_ = std::make_unique<tether::io::TcpTransport>(fd);
}

bool TcpStreamTransport::isOpen() const { return open_; }

void TcpStreamTransport::close() {
    if (!open_.exchange(false)) return;
    if (transport_) {
        transport_->close();
        transport_.reset();
    }
    if (listenFd_ >= 0) {
        ::close(listenFd_);
        listenFd_ = -1;
    }
}

size_t TcpStreamTransport::write(std::span<const uint8_t> data) {
    if (!open_ || data.empty()) return 0;
    if (!transport_ && listenFd_ >= 0) acceptClient(0);
    if (!transport_) return 0;
    if (!transport_->isConnected()) {
        // Client went away - drop it and wait for a reconnect.
        transport_->close();
        transport_.reset();
        return 0;
    }
    bool ok = transport_->send(data.data(), data.size());
    return ok ? data.size() : 0;
}

size_t TcpStreamTransport::available() const {
    if (!open_ || !transport_) return 0;
    // io::TcpTransport doesn't expose FIONREAD; use a zero-timeout poll via
    // isConnected() as a proxy.  The protocol layer will call read() which
    // handles the actual data retrieval.
    return transport_->isConnected() ? 1 : 0;
}

size_t TcpStreamTransport::read(uint8_t* out, size_t maxLen, bool canBlock) {
    if (!open_ || maxLen == 0) return 0;
    if (!transport_ && listenFd_ >= 0) acceptClient(0);
    if (!transport_) return 0;
    size_t n = canBlock ? transport_->receive(out, maxLen, 60000)
                        : transport_->receive(out, maxLen, 1);
    if (n == 0 && !transport_->isConnected()) {
        // Client disconnected (EOF or error): release the socket and wait
        // for the host to reconnect - a real MCU survives host restarts.
        transport_->close();
        transport_.reset();
    }
    return n;
}

} // namespace tether::klipper::transport

#else // ESP_PLATFORM

namespace tether::klipper::transport {

TcpStreamTransport::~TcpStreamTransport() { close(); }
bool TcpStreamTransport::open() { return false; }
bool TcpStreamTransport::isOpen() const { return false; }
void TcpStreamTransport::close() { open_ = false; }
size_t TcpStreamTransport::write(std::span<const uint8_t>) { return 0; }
size_t TcpStreamTransport::available() const { return 0; }
size_t TcpStreamTransport::read(uint8_t*, size_t, bool) { return 0; }

} // namespace tether::klipper::transport

#endif // ESP_PLATFORM
