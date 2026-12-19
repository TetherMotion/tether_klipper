// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_master_webhooks_socket.cpp
 * @brief Integration tests for the master AF_UNIX apiserver transport
 * (WebhookServerSocket/ClientConnection, upstream webhooks.py
 * ServerSocket/ClientConnection): real socket client, 0x03 framing,
 * partial frames, request batching, malformed-frame handling.
 */

#include <gtest/gtest.h>

#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/WebhookServerSocket.hpp"
#include "tether/klipper/host/Webhooks.hpp"
#include "tether/klipper/klippy/JsonValue.hpp"

#include <fcntl.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

#include <chrono>
#include <cstring>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using namespace tether::klipper::host;
using tether::klipper::klippy::JsonValue;

namespace {

std::string testSocketPath(int salt = 0)
{
    return "/tmp/tether_wh_sock_test_" + std::to_string(::getpid()) + "_" +
           std::to_string(salt) + ".sock";
}

/// Minimal blocking AF_UNIX client speaking the upstream 0x03 framing.
class SockClient {
public:
    ~SockClient() { close(); }

    bool connect(const std::string& path)
    {
        fd_ = ::socket(AF_UNIX, SOCK_STREAM, 0);
        if (fd_ < 0)
            return false;
        sockaddr_un addr{};
        addr.sun_family = AF_UNIX;
        if (path.size() >= sizeof(addr.sun_path))
            return false;
        std::strncpy(addr.sun_path, path.c_str(), sizeof(addr.sun_path) - 1);
        return ::connect(fd_, reinterpret_cast<sockaddr*>(&addr),
                         sizeof(addr)) == 0;
    }

    void close()
    {
        if (fd_ >= 0)
        {
            ::close(fd_);
            fd_ = -1;
        }
    }

    bool valid() const { return fd_ >= 0; }

    void sendAll(const std::string& data)
    {
        size_t off = 0;
        while (off < data.size())
        {
            ssize_t n = ::send(fd_, data.data() + off, data.size() - off, 0);
            if (n <= 0)
                throw std::runtime_error("client send failed");
            off += static_cast<size_t>(n);
        }
    }

    /// Receive bytes until the next 0x03 frame; empty optional on timeout.
    /// Stream-safe: bytes past the first separator stay buffered for the
    /// next call (responses may coalesce in one recv).
    std::optional<std::string> recvFrame(int timeoutMs = 3000)
    {
        auto deadline = std::chrono::steady_clock::now() +
                        std::chrono::milliseconds(timeoutMs);
        while (true)
        {
            size_t sep = rxBuf_.find('\x03');
            if (sep != std::string::npos)
            {
                std::string frame = rxBuf_.substr(0, sep);
                rxBuf_.erase(0, sep + 1);
                return frame;
            }
            auto remaining = std::chrono::duration_cast<
                std::chrono::milliseconds>(deadline -
                                           std::chrono::steady_clock::now());
            if (remaining.count() <= 0)
                return std::nullopt;
            pollfd pfd{fd_, POLLIN, 0};
            int rc = ::poll(&pfd, 1, static_cast<int>(remaining.count()));
            if (rc <= 0)
                return std::nullopt;
            char buf[4096];
            ssize_t n = ::recv(fd_, buf, sizeof(buf), 0);
            if (n <= 0)
                return std::nullopt;
            rxBuf_.append(buf, static_cast<size_t>(n));
        }
    }

private:
    int fd_ = -1;
    std::string rxBuf_;
};

struct Fixture {
    explicit Fixture(int salt = 0, bool withApi = true,
                     bool withDebugInput = false)
        : salt_(salt)
    {
        args.configFile = "/tmp/tether_wh_sock_test.cfg";
        if (withApi)
            args.apiserver = testSocketPath(salt);
        if (withDebugInput)
            args.debuginput = "/tmp/tether_wh_debug_in";
        printer = std::make_unique<Printer>(reactor, args);
        addEarlyPrinterObjects(*printer);
        addEarlyPrinterObjectsWebhooks(*printer);
        wh = std::static_pointer_cast<Webhooks>(
            printer->lookupObject("webhooks", nullptr));
        if (wh == nullptr)
            throw std::runtime_error("webhooks printer object missing");
    }

    ~Fixture() { ::unlink(testSocketPath(salt_).c_str()); }

    void pump(double seconds = 0.05)
    {
        reactor.pause(reactor.monotonic() + seconds);
    }

    int salt_;
    Reactor reactor;
    StartArgs args;
    std::unique_ptr<Printer> printer;
    std::shared_ptr<Webhooks> wh;
};

std::string requestJson(int64_t id, const std::string& method,
                        const std::string& params = "{}")
{
    return "{\"id\":" + std::to_string(id) + ",\"method\":\"" + method +
           "\",\"params\":" + params + "}";
}

JsonValue parseResponse(const std::optional<std::string>& frame)
{
    if (!frame.has_value())
        ADD_FAILURE() << "no 0x03 frame received";
    auto v = JsonValue::parse(frame.value_or(""));
    if (!v.has_value())
        ADD_FAILURE() << "unparseable frame: " << frame.value_or("");
    return v.value_or(JsonValue{});
}

// -- Enable/disable gating -----------------------------------------------------

TEST(WebhookSocket, DisabledWithoutApiserver)
{
    Fixture f(1, /*withApi=*/false);
    ASSERT_NE(f.wh->serverSocket(), nullptr);
    EXPECT_FALSE(f.wh->serverSocket()->enabled());
}

TEST(WebhookSocket, DisabledUnderDebugInput)
{
    Fixture f(2, /*withApi=*/true, /*withDebugInput=*/true);
    ASSERT_NE(f.wh->serverSocket(), nullptr);
    EXPECT_FALSE(f.wh->serverSocket()->enabled());
}

TEST(WebhookSocket, EnabledBindsSocketFile)
{
    Fixture f(3);
    ASSERT_NE(f.wh->serverSocket(), nullptr);
    EXPECT_TRUE(f.wh->serverSocket()->enabled());
    struct stat st {};
    EXPECT_EQ(::lstat(testSocketPath(3).c_str(), &st), 0);
    EXPECT_TRUE(S_ISSOCK(st.st_mode));
}

TEST(WebhookSocket, StaleSocketFileIsReplaced)
{
    // Pre-create a regular file at the socket path; upstream removes it
    // before bind (_remove_socket_file).
    const std::string path = testSocketPath(4);
    int fd = ::creat(path.c_str(), 0600);
    ASSERT_GE(fd, 0);
    ::close(fd);

    Fixture f(4);
    ASSERT_TRUE(f.wh->serverSocket()->enabled());

    SockClient c;
    ASSERT_TRUE(c.connect(path));
    c.sendAll(requestJson(1, "list_endpoints") + '\x03');
    f.pump();
    EXPECT_TRUE(c.recvFrame().has_value());
}

// -- Request/response -----------------------------------------------------------

TEST(WebhookSocket, ListEndpointsRoundTrip)
{
    Fixture f(5);
    SockClient c;
    ASSERT_TRUE(c.connect(testSocketPath(5)));

    c.sendAll(requestJson(1, "list_endpoints") + '\x03');
    f.pump();

    auto resp = parseResponse(c.recvFrame());
    ASSERT_TRUE(resp.isObject());
    const auto* id = resp.find("id");
    ASSERT_NE(id, nullptr);
    EXPECT_EQ(id->asInt(), 1);
    const auto* result = resp.find("result");
    ASSERT_NE(result, nullptr);
    ASSERT_TRUE(result->isObject());
    const auto* endpoints = result->find("endpoints");
    ASSERT_NE(endpoints, nullptr);
    ASSERT_TRUE(endpoints->isArray());
    EXPECT_FALSE(endpoints->asArray().empty());
}

TEST(WebhookSocket, PartialFrameAcrossWrites)
{
    Fixture f(6);
    SockClient c;
    ASSERT_TRUE(c.connect(testSocketPath(6)));

    const std::string req = requestJson(7, "list_endpoints") + '\x03';
    const size_t half = req.size() / 2;
    c.sendAll(req.substr(0, half));
    f.pump();
    // Nothing complete yet — the half frame stays in partial_data.
    c.sendAll(req.substr(half));
    f.pump();

    auto resp = parseResponse(c.recvFrame());
    const auto* id = resp.find("id");
    ASSERT_NE(id, nullptr);
    EXPECT_EQ(id->asInt(), 7);
}

TEST(WebhookSocket, MultipleRequestsInOneWrite)
{
    Fixture f(7);
    SockClient c;
    ASSERT_TRUE(c.connect(testSocketPath(7)));

    c.sendAll(requestJson(10, "list_endpoints") + '\x03' +
              requestJson(11, "list_endpoints") + '\x03');
    f.pump();
    f.pump(); // deferred per-request callbacks

    auto r1 = parseResponse(c.recvFrame());
    auto r2 = parseResponse(c.recvFrame());
    EXPECT_EQ(r1.find("id")->asInt(), 10);
    EXPECT_EQ(r2.find("id")->asInt(), 11);
}

TEST(WebhookSocket, UnknownMethodReturnsErrorEnvelope)
{
    Fixture f(8);
    SockClient c;
    ASSERT_TRUE(c.connect(testSocketPath(8)));

    c.sendAll(requestJson(3, "bogus/nope") + '\x03');
    f.pump();

    auto resp = parseResponse(c.recvFrame());
    const auto* err = resp.find("error");
    ASSERT_NE(err, nullptr);
    ASSERT_TRUE(err->isObject());
    EXPECT_EQ(err->find("error")->asString(), "WebRequestError");
    EXPECT_NE(err->find("message")->asString().find("No registered"),
              std::string::npos);
}

TEST(WebhookSocket, MalformedFrameDroppedValidStillAnswered)
{
    Fixture f(9);
    SockClient c;
    ASSERT_TRUE(c.connect(testSocketPath(9)));

    c.sendAll("this is not json\x03" + requestJson(5, "list_endpoints") +
              '\x03');
    f.pump();

    auto resp = parseResponse(c.recvFrame());
    const auto* id = resp.find("id");
    ASSERT_NE(id, nullptr);
    EXPECT_EQ(id->asInt(), 5);
    // No second frame: the malformed request produced no response.
    EXPECT_FALSE(c.recvFrame(150).has_value());
}

TEST(WebhookSocket, NotificationWithoutIdGetsNoResponse)
{
    Fixture f(10);
    SockClient c;
    ASSERT_TRUE(c.connect(testSocketPath(10)));

    // Unknown method but no id -> upstream still executes, sends nothing.
    c.sendAll("{\"method\":\"bogus/nope\",\"params\":{}}\x03");
    f.pump();
    EXPECT_FALSE(c.recvFrame(200).has_value());
}

TEST(WebhookSocket, NonDictRequestDropped)
{
    Fixture f(11);
    SockClient c;
    ASSERT_TRUE(c.connect(testSocketPath(11)));

    c.sendAll("[1,2,3]\x03" + requestJson(6, "list_endpoints") + '\x03');
    f.pump();

    auto resp = parseResponse(c.recvFrame());
    EXPECT_EQ(resp.find("id")->asInt(), 6);
}

TEST(WebhookSocket, ObjectsQueryRoundTrip)
{
    Fixture f(12);

    class FakeObj : public PrinterObject {
    public:
        explicit FakeObj(Printer* p) : PrinterObject(p) {}
        bool hasGetStatus() const override { return true; }
        StatusMap getStatus(double) override
        {
            StatusMap m;
            m.items["v"] = statusInt(99);
            return m;
        }
    };
    f.printer->addObject(
        "fakeobj", std::make_shared<FakeObj>(f.printer.get()));

    SockClient c;
    ASSERT_TRUE(c.connect(testSocketPath(12)));
    c.sendAll(requestJson(
                  20, "objects/query",
                  "{\"objects\":{\"fakeobj\":[\"v\"]}}") +
              '\x03');
    f.pump();

    auto resp = parseResponse(c.recvFrame());
    const auto* result = resp.find("result");
    ASSERT_NE(result, nullptr);
    const auto* status = result->find("status");
    ASSERT_NE(status, nullptr);
    ASSERT_TRUE(status->isObject());
    const auto* obj = status->find("fakeobj");
    ASSERT_NE(obj, nullptr);
    const auto* v = obj->find("v");
    ASSERT_NE(v, nullptr);
    EXPECT_EQ(v->asInt(), 99);
}

TEST(WebhookSocket, InfoEndpointResponds)
{
    Fixture f(13);
    SockClient c;
    ASSERT_TRUE(c.connect(testSocketPath(13)));

    c.sendAll(requestJson(30, "info") + '\x03');
    f.pump();

    auto resp = parseResponse(c.recvFrame());
    const auto* result = resp.find("result");
    ASSERT_NE(result, nullptr);
    ASSERT_TRUE(result->isObject());
    EXPECT_TRUE(result->has("hostname"));
    EXPECT_TRUE(result->has("state"));
    // master equivalents: source root + running test binary path.
    EXPECT_FALSE(result->find("klipper_path")->asString().empty());
    EXPECT_TRUE(result->find("python_path")->asString().find('/') !=
                std::string::npos);
}

TEST(WebhookSocket, ClientDisconnectThenReconnect)
{
    Fixture f(14);
    {
        SockClient c;
        ASSERT_TRUE(c.connect(testSocketPath(14)));
        c.sendAll(requestJson(1, "list_endpoints") + '\x03');
        f.pump();
        EXPECT_TRUE(c.recvFrame().has_value());
    } // client socket closed
    f.pump(0.1); // server observes POLLIN/HUP and closes its side

    SockClient c2;
    ASSERT_TRUE(c2.connect(testSocketPath(14)));
    c2.sendAll(requestJson(2, "list_endpoints") + '\x03');
    f.pump();
    auto resp = parseResponse(c2.recvFrame());
    EXPECT_EQ(resp.find("id")->asInt(), 2);
}

TEST(WebhookSocket, SubscribeReceivesNotification)
{
    Fixture f(15);

    class FakeObj : public PrinterObject {
    public:
        explicit FakeObj(Printer* p) : PrinterObject(p) {}
        bool hasGetStatus() const override { return true; }
        StatusMap getStatus(double) override
        {
            StatusMap m;
            m.items["tick"] = statusInt(tick_);
            return m;
        }
        int tick_ = 0;
    };
    auto obj = std::make_shared<FakeObj>(f.printer.get());
    f.printer->addObject("tickobj", obj);

    SockClient c;
    ASSERT_TRUE(c.connect(testSocketPath(15)));
    c.sendAll(requestJson(
                  40, "objects/subscribe",
                  "{\"objects\":{\"tickobj\":[\"tick\"]}}") +
              '\x03');
    f.pump();

    // First frame is the subscribe response snapshot.
    auto resp = parseResponse(c.recvFrame());
    EXPECT_EQ(resp.find("id")->asInt(), 40);

    // Mutate status; the 0.25s subscription timer pushes a notification.
    obj->tick_ = 1;
    f.pump(0.4);

    auto note = c.recvFrame(2000);
    ASSERT_TRUE(note.has_value()) << "no subscription notification";
    auto nv = JsonValue::parse(*note);
    ASSERT_TRUE(nv.has_value());
    // Notifications carry no id; params.status.tick == 1.
    EXPECT_FALSE(nv->has("id"));
    const auto* params = nv->find("params");
    ASSERT_NE(params, nullptr);
    const auto* status = params->find("status");
    ASSERT_NE(status, nullptr);
    const auto* o = status->find("tickobj");
    ASSERT_NE(o, nullptr);
    EXPECT_EQ(o->find("tick")->asInt(), 1);
}

} // namespace
