/**
 * @file test_klipper_uds.cpp
 * @brief Tests for the KlippyUdsServer (Moonraker UDS interface).
 */

#include "tether/klipper/klippy/KlippyUdsServer.hpp"
#include "tether/klipper/klippy/BedMeshPrinterObject.hpp"
#include "tether/klipper/objects/BedLevel.hpp"

#include <atomic>
#include <gtest/gtest.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <thread>
#include <unistd.h>

using namespace tether::klipper::klippy;

namespace {
/// @brief Helper to connect a client to the UDS server.
int connectClient(const std::string& path) {
    int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) return -1;
    struct sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    strncpy(addr.sun_path, path.c_str(), sizeof(addr.sun_path) - 1);
    if (::connect(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0) {
        ::close(fd);
        return -1;
    }
    return fd;
}

/// @brief Send a JSON frame (terminated by ETX) to a socket.
bool sendFrame(int fd, const std::string& json) {
    std::string data = json + "\x03";
    size_t total = 0;
    while (total < data.size()) {
        ssize_t n = ::write(fd, data.data() + total, data.size() - total);
        if (n <= 0) return false;
        total += n;
    }
    return true;
}

/// @brief Read a frame from a socket (blocking with timeout).
std::string readFrame(int fd, int timeoutMs = 2000) {
    // Set receive timeout
    struct timeval tv;
    tv.tv_sec = timeoutMs / 1000;
    tv.tv_usec = (timeoutMs % 1000) * 1000;
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    std::string result;
    char buf[4096];
    while (true) {
        ssize_t n = ::read(fd, buf, sizeof(buf));
        if (n <= 0) break;
        result.append(buf, n);
        if (result.find('\x03') != std::string::npos) break;
    }
    size_t etx = result.find('\x03');
    if (etx != std::string::npos) result = result.substr(0, etx);
    return result;
}

/// @brief Parse a JSON response frame.
std::optional<JsonValue> sendAndReceive(int fd, const std::string& json) {
    if (!sendFrame(fd, json)) return std::nullopt;
    auto resp = readFrame(fd);
    if (resp.empty()) return std::nullopt;
    return JsonValue::parse(resp);
}

} // anonymous namespace

// ============================================================================
// JSON value tests
// ============================================================================

TEST(KlippyUdsJson, ParseString) {
    auto v = JsonValue::parse("\"hello world\"");
    ASSERT_TRUE(v.has_value());
    EXPECT_TRUE(v->isString());
    EXPECT_EQ(v->asString(), "hello world");
}

TEST(KlippyUdsJson, ParseInt) {
    auto v = JsonValue::parse("42");
    ASSERT_TRUE(v.has_value());
    EXPECT_TRUE(v->isInt());
    EXPECT_EQ(v->asInt(), 42);
}

TEST(KlippyUdsJson, ParseDouble) {
    auto v = JsonValue::parse("3.14");
    ASSERT_TRUE(v.has_value());
    EXPECT_TRUE(v->isDouble());
    EXPECT_NEAR(v->asDouble(), 3.14, 0.001);
}

TEST(KlippyUdsJson, ParseBool) {
    auto v1 = JsonValue::parse("true");
    ASSERT_TRUE(v1.has_value());
    EXPECT_TRUE(v1->isBool());
    EXPECT_TRUE(v1->asBool());

    auto v2 = JsonValue::parse("false");
    ASSERT_TRUE(v2.has_value());
    EXPECT_TRUE(v2->asBool() == false);
}

TEST(KlippyUdsJson, ParseNull) {
    auto v = JsonValue::parse("null");
    ASSERT_TRUE(v.has_value());
    EXPECT_TRUE(v->isNull());
}

TEST(KlippyUdsJson, ParseArray) {
    auto v = JsonValue::parse("[1, 2, 3]");
    ASSERT_TRUE(v.has_value());
    EXPECT_TRUE(v->isArray());
    EXPECT_EQ(v->asArray().size(), 3u);
    EXPECT_EQ(v->asArray()[0].asInt(), 1);
    EXPECT_EQ(v->asArray()[1].asInt(), 2);
    EXPECT_EQ(v->asArray()[2].asInt(), 3);
}

TEST(KlippyUdsJson, ParseObject) {
    auto v = JsonValue::parse("{\"key\": \"value\", \"num\": 42}");
    ASSERT_TRUE(v.has_value());
    EXPECT_TRUE(v->isObject());
    EXPECT_EQ(v->asObject().size(), 2u);
    EXPECT_EQ(v->asObject()["key"].asString(), "value");
    EXPECT_EQ(v->asObject()["num"].asInt(), 42);
}

TEST(KlippyUdsJson, ParseNestedObject) {
    auto v = JsonValue::parse("{\"outer\": {\"inner\": \"val\"}}");
    ASSERT_TRUE(v.has_value());
    EXPECT_TRUE(v->isObject());
    EXPECT_TRUE(v->asObject()["outer"].isObject());
    EXPECT_EQ(v->asObject()["outer"].asObject().at("inner").asString(), "val");
}

TEST(KlippyUdsJson, DumpString) {
    JsonValue v("hello");
    EXPECT_EQ(v.dump(), "\"hello\"");
}

TEST(KlippyUdsJson, DumpObject) {
    std::map<std::string, JsonValue> obj;
    obj["a"] = JsonValue(1);
    obj["b"] = JsonValue("two");
    JsonValue v(obj);
    std::string dumped = v.dump();
    EXPECT_TRUE(dumped.find("\"a\":1") != std::string::npos);
    EXPECT_TRUE(dumped.find("\"b\":\"two\"") != std::string::npos);
}

TEST(KlippyUdsJson, RoundTrip) {
    std::string json = "{\"method\":\"info\",\"params\":{\"client_info\":{\"program\":\"test\"}},\"id\":1}";
    auto v = JsonValue::parse(json);
    ASSERT_TRUE(v.has_value());
    EXPECT_TRUE(v->isObject());
    EXPECT_EQ(v->asObject()["method"].asString(), "info");
    EXPECT_EQ(v->asObject()["id"].asInt(), 1);
    // Re-dump and re-parse
    auto v2 = JsonValue::parse(v->dump());
    ASSERT_TRUE(v2.has_value());
    EXPECT_EQ(v2->asObject()["method"].asString(), "info");
}

TEST(KlippyUdsJson, FindKey) {
    std::map<std::string, JsonValue> obj;
    obj["x"] = JsonValue(10);
    obj["y"] = JsonValue(20);
    JsonValue v(obj);
    auto* x = v.find("x");
    ASSERT_NE(x, nullptr);
    EXPECT_EQ(x->asInt(), 10);
    EXPECT_EQ(v.find("z"), nullptr);
    EXPECT_TRUE(v.has("x"));
    EXPECT_FALSE(v.has("z"));
}

TEST(KlippyUdsJson, EscapedString) {
    auto v = JsonValue::parse("\"hello\\nworld\"");
    ASSERT_TRUE(v.has_value());
    EXPECT_EQ(v->asString(), "hello\nworld");
}

// ============================================================================
// UDS server tests
// ============================================================================

class KlippyUdsTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Use a unique socket path per test
        socketPath_ = "/tmp/klippy_uds_test_" + std::to_string(getpid()) +
                       "_" + std::to_string(counter_++);
        UdsServerConfig cfg;
        cfg.socketPath = socketPath_;
        cfg.refreshIntervalMs = 50; // Fast refresh for tests
        server_ = std::make_unique<KlippyUdsServer>(cfg);
        ASSERT_TRUE(server_->start());
        // Give the server a moment to start
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    void TearDown() override {
        server_->stop();
        server_.reset();
        ::unlink(socketPath_.c_str());
    }

    int connectClient_() {
        int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
        if (fd < 0) return -1;
        struct sockaddr_un addr{};
        addr.sun_family = AF_UNIX;
        strncpy(addr.sun_path, socketPath_.c_str(), sizeof(addr.sun_path) - 1);
        // Retry connect a few times
        for (int i = 0; i < 10; ++i) {
            if (::connect(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) == 0)
                return fd;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        ::close(fd);
        return -1;
    }

    bool sendFrame_(int fd, const std::string& json) {
        std::string data = json + "\x03";
        size_t total = 0;
        while (total < data.size()) {
            ssize_t n = ::write(fd, data.data() + total, data.size() - total);
            if (n <= 0) return false;
            total += n;
        }
        return true;
    }

    std::string readFrame_(int fd, int timeoutMs = 2000) {
        struct timeval tv;
        tv.tv_sec = timeoutMs / 1000;
        tv.tv_usec = (timeoutMs % 1000) * 1000;
        ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

        std::string result;
        char buf[4096];
        while (true) {
            ssize_t n = ::read(fd, buf, sizeof(buf));
            if (n <= 0) break;
            result.append(buf, n);
            if (result.find('\x03') != std::string::npos) break;
        }
        size_t etx = result.find('\x03');
        if (etx != std::string::npos) result = result.substr(0, etx);
        return result;
    }

    std::optional<JsonValue> sendRecv_(int fd, const std::string& json) {
        if (!sendFrame_(fd, json)) return std::nullopt;
        auto resp = readFrame_(fd);
        if (resp.empty()) return std::nullopt;
        return JsonValue::parse(resp);
    }

    std::string socketPath_;
    std::unique_ptr<KlippyUdsServer> server_;
    static int counter_;
};

int KlippyUdsTest::counter_ = 0;

TEST_F(KlippyUdsTest, ServerStartsAndStops) {
    EXPECT_TRUE(server_->isRunning());
    server_->stop();
    EXPECT_FALSE(server_->isRunning());
}

TEST_F(KlippyUdsTest, ClientCanConnect) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);
    ::close(fd);
}

TEST_F(KlippyUdsTest, InfoEndpoint) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    auto resp = sendRecv_(fd, R"({"id":1,"method":"info","params":{"client_info":{"program":"test"}}})");
    ASSERT_TRUE(resp.has_value());
    EXPECT_TRUE(resp->isObject());
    EXPECT_TRUE(resp->has("id"));
    EXPECT_EQ(resp->find("id")->asInt(), 1);
    EXPECT_TRUE(resp->has("result"));
    auto& result = resp->find("result")->asObject();
    EXPECT_EQ(result.at("state").asString(), "startup");
    EXPECT_TRUE(result.at("state_message").isString());
    EXPECT_TRUE(result.at("software_version").isString());
    EXPECT_TRUE(result.at("process_id").isInt());

    ::close(fd);
}

TEST_F(KlippyUdsTest, ListEndpointsEndpoint) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    auto resp = sendRecv_(fd, R"({"id":2,"method":"list_endpoints"})");
    ASSERT_TRUE(resp.has_value());
    EXPECT_TRUE(resp->has("result"));
    auto& result = resp->find("result")->asObject();
    EXPECT_TRUE(result.at("endpoints").isArray());
    auto& endpoints = result.at("endpoints").asArray();
    // Should contain core endpoints
    bool foundInfo = false, foundGcodeScript = false, foundObjectsList = false;
    for (const auto& e : endpoints) {
        if (e.asString() == "info") foundInfo = true;
        if (e.asString() == "gcode/script") foundGcodeScript = true;
        if (e.asString() == "objects/list") foundObjectsList = true;
    }
    EXPECT_TRUE(foundInfo);
    EXPECT_TRUE(foundGcodeScript);
    EXPECT_TRUE(foundObjectsList);

    ::close(fd);
}

TEST_F(KlippyUdsTest, ObjectsListEndpoint) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    auto resp = sendRecv_(fd, R"({"id":3,"method":"objects/list"})");
    ASSERT_TRUE(resp.has_value());
    EXPECT_TRUE(resp->has("result"));
    auto& result = resp->find("result")->asObject();
    EXPECT_TRUE(result.at("objects").isArray());
    auto& objs = result.at("objects").asArray();
    // Should contain built-in objects
    bool foundWebhooks = false, foundToolhead = false, foundGcodeMove = false;
    for (const auto& o : objs) {
        if (o.asString() == "webhooks") foundWebhooks = true;
        if (o.asString() == "toolhead") foundToolhead = true;
        if (o.asString() == "gcode_move") foundGcodeMove = true;
    }
    EXPECT_TRUE(foundWebhooks);
    EXPECT_TRUE(foundToolhead);
    EXPECT_TRUE(foundGcodeMove);

    ::close(fd);
}

TEST_F(KlippyUdsTest, ObjectsQueryEndpoint) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    auto resp = sendRecv_(fd,
        R"({"id":4,"method":"objects/query","params":{"objects":{"webhooks":null}}})");
    ASSERT_TRUE(resp.has_value());
    EXPECT_TRUE(resp->has("result"));
    auto& result = resp->find("result")->asObject();
    EXPECT_TRUE(result.at("status").isObject());
    auto& status = result.at("status").asObject();
    EXPECT_TRUE(status.count("webhooks") > 0);
    auto& wh = status.at("webhooks").asObject();
    EXPECT_TRUE(wh.count("state") > 0);
    EXPECT_EQ(wh.at("state").asString(), "startup");

    ::close(fd);
}

TEST_F(KlippyUdsTest, ObjectsSubscribeEndpoint) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    auto resp = sendRecv_(fd,
        R"({"id":5,"method":"objects/subscribe","params":{"objects":{"webhooks":null},"response_template":{"method":"process_status_update"}}})");
    ASSERT_TRUE(resp.has_value());
    EXPECT_TRUE(resp->has("result"));
    auto& result = resp->find("result")->asObject();
    EXPECT_TRUE(result.at("status").isObject());
    EXPECT_TRUE(result.at("eventtime").isDouble());

    // Wait for subscription count to update
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    EXPECT_EQ(server_->subscriptionCount(), 1u);

    ::close(fd);
}

TEST_F(KlippyUdsTest, SubscriptionPushOnStateChange) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    // Subscribe to webhooks
    auto resp = sendRecv_(fd,
        R"({"id":6,"method":"objects/subscribe","params":{"objects":{"webhooks":null},"response_template":{"method":"process_status_update"}}})");
    ASSERT_TRUE(resp.has_value());

    // Change state to ready
    server_->server().setState(PrinterState::Ready, "Printer is ready");

    // Wait for push message
    auto pushed = readFrame_(fd, 1000);
    ASSERT_FALSE(pushed.empty());
    auto pv = JsonValue::parse(pushed);
    ASSERT_TRUE(pv.has_value());
    EXPECT_EQ(pv->find("method")->asString(), "process_status_update");
    auto& params = pv->find("params")->asObject();
    auto& status = params.at("status").asObject();
    auto& wh = status.at("webhooks").asObject();
    EXPECT_EQ(wh.at("state").asString(), "ready");

    ::close(fd);
}

TEST_F(KlippyUdsTest, GcodeScriptEndpoint) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    std::string receivedScript;
    server_->server().setGcodeScriptHandler([&](const std::string& script) {
        receivedScript = script;
    });

    auto resp = sendRecv_(fd,
        R"({"id":7,"method":"gcode/script","params":{"script":"G28\nG1 X100 F600"}})");
    ASSERT_TRUE(resp.has_value());
    EXPECT_TRUE(resp->has("result"));
    EXPECT_EQ(receivedScript, "G28\nG1 X100 F600");

    ::close(fd);
}

TEST_F(KlippyUdsTest, EmergencyStopEndpoint) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    bool stopCalled = false;
    server_->server().setEmergencyStopHandler([&]() { stopCalled = true; });

    auto resp = sendRecv_(fd, R"({"id":8,"method":"emergency_stop"})");
    ASSERT_TRUE(resp.has_value());
    EXPECT_TRUE(resp->has("result"));
    EXPECT_TRUE(stopCalled);
    EXPECT_EQ(server_->server().state(), PrinterState::Shutdown);

    ::close(fd);
}

TEST_F(KlippyUdsTest, GcodeSubscribeOutput) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    // Subscribe to G-code output
    auto resp = sendRecv_(fd,
        R"({"id":9,"method":"gcode/subscribe_output","params":{"response_template":{"method":"process_gcode_response"}}})");
    ASSERT_TRUE(resp.has_value());
    EXPECT_TRUE(resp->has("result"));

    // Emit a G-code response
    server_->server().emitGcodeResponse("// Hello from G-code");

    // Read the push
    auto pushed = readFrame_(fd, 1000);
    ASSERT_FALSE(pushed.empty());
    auto pv = JsonValue::parse(pushed);
    ASSERT_TRUE(pv.has_value());
    EXPECT_EQ(pv->find("method")->asString(), "process_gcode_response");
    EXPECT_EQ(pv->find("params")->asObject().at("response").asString(),
              "// Hello from G-code");

    ::close(fd);
}

TEST_F(KlippyUdsTest, RegisterRemoteMethod) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    // Register a remote method
    auto resp = sendRecv_(fd,
        R"({"id":10,"method":"register_remote_method","params":{"remote_method":"test_callback","response_template":{"method":"test_callback"}}})");
    ASSERT_TRUE(resp.has_value());
    EXPECT_TRUE(resp->has("result"));

    // Invoke the remote method
    std::map<std::string, JsonValue> params;
    params["value"] = JsonValue(42);
    server_->invokeRemoteMethod("test_callback", JsonValue(params));

    // Read the push
    auto pushed = readFrame_(fd, 1000);
    ASSERT_FALSE(pushed.empty());
    auto pv = JsonValue::parse(pushed);
    ASSERT_TRUE(pv.has_value());
    EXPECT_EQ(pv->find("method")->asString(), "test_callback");
    EXPECT_EQ(pv->find("params")->asObject().at("value").asInt(), 42);

    ::close(fd);
}

TEST_F(KlippyUdsTest, UnknownMethodReturnsError) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    auto resp = sendRecv_(fd, R"({"id":11,"method":"nonexistent/method"})");
    ASSERT_TRUE(resp.has_value());
    EXPECT_TRUE(resp->has("error"));
    auto& err = resp->find("error")->asObject();
    EXPECT_TRUE(err.at("message").isString());
    EXPECT_EQ(err.at("error").asString(), "WebRequestError");

    ::close(fd);
}

TEST_F(KlippyUdsTest, StateTransitions) {
    // Initial state is startup
    EXPECT_EQ(server_->server().state(), PrinterState::Startup);

    // Transition to ready
    server_->server().setState(PrinterState::Ready, "Printer is ready");
    EXPECT_EQ(server_->server().state(), PrinterState::Ready);
    EXPECT_EQ(server_->server().stateMessage(), "Printer is ready");

    // Transition to shutdown
    server_->server().setState(PrinterState::Shutdown, "Emergency stop");
    EXPECT_EQ(server_->server().state(), PrinterState::Shutdown);
    EXPECT_EQ(server_->server().stateMessage(), "Emergency stop");
}

TEST_F(KlippyUdsTest, InvalidStateTransitionIgnored) {
    EXPECT_EQ(server_->server().state(), PrinterState::Startup);

    // Cannot go from startup to ready then back to startup
    server_->server().setState(PrinterState::Ready);
    EXPECT_EQ(server_->server().state(), PrinterState::Ready);

    // Cannot go from ready back to startup
    server_->server().setState(PrinterState::Startup);
    EXPECT_EQ(server_->server().state(), PrinterState::Ready);
}

TEST_F(KlippyUdsTest, CustomEndpointRegistration) {
    // Register a custom endpoint
    server_->server().registerEndpoint("custom/test", [](const JsonValue& params) {
        std::map<std::string, JsonValue> result;
        result["echo"] = params;
        return JsonValue(result);
    });

    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    auto resp = sendRecv_(fd, R"({"id":12,"method":"custom/test","params":{"msg":"hello"}})");
    ASSERT_TRUE(resp.has_value());
    EXPECT_TRUE(resp->has("result"));
    auto& result = resp->find("result")->asObject();
    EXPECT_TRUE(result.at("echo").isObject());
    EXPECT_EQ(result.at("echo").asObject().at("msg").asString(), "hello");

    ::close(fd);
}

TEST_F(KlippyUdsTest, MultipleClients) {
    int fd1 = connectClient_();
    int fd2 = connectClient_();
    ASSERT_GE(fd1, 0);
    ASSERT_GE(fd2, 0);

    // Both should get responses
    auto r1 = sendRecv_(fd1, R"({"id":1,"method":"info"})");
    auto r2 = sendRecv_(fd2, R"({"id":1,"method":"info"})");
    ASSERT_TRUE(r1.has_value());
    ASSERT_TRUE(r2.has_value());
    EXPECT_EQ(r1->find("id")->asInt(), 1);
    EXPECT_EQ(r2->find("id")->asInt(), 1);

    ::close(fd1);
    ::close(fd2);
}

TEST_F(KlippyUdsTest, CustomPrinterObject) {
    class TestObject : public PrinterObject {
    public:
        std::string name() const override { return "test_obj"; }
        std::map<std::string, JsonValue> status(
            const std::vector<std::string>& fields) const override {
            std::map<std::string, JsonValue> result;
            result["value"] = JsonValue(123);
            result["name"] = JsonValue("test");
            return result;
        }
        std::vector<std::string> availableFields() const override {
            return {"value", "name"};
        }
    };

    server_->server().registerObject(std::make_shared<TestObject>());

    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    auto resp = sendRecv_(fd,
        R"({"id":13,"method":"objects/query","params":{"objects":{"test_obj":null}}})");
    ASSERT_TRUE(resp.has_value());
    auto& status = resp->find("result")->asObject().at("status").asObject();
    EXPECT_TRUE(status.count("test_obj") > 0);
    EXPECT_EQ(status.at("test_obj").asObject().at("value").asInt(), 123);

    ::close(fd);
}

TEST_F(KlippyUdsTest, GcodeHelpEndpoint) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    auto resp = sendRecv_(fd, R"({"id":14,"method":"gcode/help"})");
    ASSERT_TRUE(resp.has_value());
    EXPECT_TRUE(resp->has("result"));
    auto& result = resp->find("result")->asObject();
    EXPECT_TRUE(result.count("G28") > 0);
    EXPECT_TRUE(result.count("M112") > 0);

    ::close(fd);
}

TEST_F(KlippyUdsTest, RestartEndpoint) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    bool restartCalled = false;
    server_->server().setRestartHandler([&]() { restartCalled = true; });

    auto resp = sendRecv_(fd, R"({"id":15,"method":"gcode/restart"})");
    ASSERT_TRUE(resp.has_value());
    EXPECT_TRUE(resp->has("result"));
    EXPECT_TRUE(restartCalled);

    ::close(fd);
}

TEST_F(KlippyUdsTest, NotificationNoResponse) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    // Send a notification (no id) - should get no response
    EXPECT_TRUE(sendFrame_(fd, R"({"method":"some_notification","params":{}})"));

    // Try to read - should timeout (no response for notifications)
    auto resp = readFrame_(fd, 500);
    EXPECT_TRUE(resp.empty()); // No response expected

    ::close(fd);
}

TEST_F(KlippyUdsTest, MalformedFrameIgnored) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    // Send malformed JSON
    EXPECT_TRUE(sendFrame_(fd, "not valid json"));

    // Server should still work - send a valid request
    auto resp = sendRecv_(fd, R"({"id":16,"method":"info"})");
    ASSERT_TRUE(resp.has_value());
    EXPECT_TRUE(resp->has("result"));

    ::close(fd);
}

// ============================================================================
// KLIPPY-069: native klippy UDS endpoint parity (webhooks.py @ ce7002be)
// ============================================================================

namespace {

/// @brief Mutable printer object for subscription diff tests.
class MutableTestObject : public PrinterObject {
public:
    std::string name() const override { return "mutable_obj"; }

    std::map<std::string, JsonValue> status(
        const std::vector<std::string>& fields) const override {
        std::map<std::string, JsonValue> all;
        all["value"] = JsonValue(static_cast<int64_t>(value_.load()));
        if (emitTemp_) {
            all["temp"] = JsonValue(21.5);
        }
        std::map<std::string, JsonValue> result;
        if (fields.empty()) return all;
        for (const auto& f : fields) {
            auto it = all.find(f);
            if (it != all.end()) result[f] = it->second;
        }
        return result;
    }

    std::vector<std::string> availableFields() const override {
        return {"value", "temp"};
    }

    std::atomic<int> value_{1};
    std::atomic<bool> emitTemp_{true};
};

/// @brief Printer object exercising every JSON type for §22.2 shape tests.
class ShapeTestObject : public PrinterObject {
public:
    std::string name() const override { return "shape_obj"; }

    std::map<std::string, JsonValue> status(
        const std::vector<std::string>& fields) const override {
        std::map<std::string, JsonValue> all;
        all["arr"] = JsonValue(std::vector<JsonValue>{
            JsonValue(1), JsonValue(2.5)});
        all["num"] = JsonValue(1.25);
        all["flag"] = JsonValue(true);
        all["nothing"] = JsonValue();
        all["str"] = JsonValue("hello");
        all["count"] = JsonValue(static_cast<int64_t>(7));
        std::map<std::string, JsonValue> result;
        if (fields.empty()) return all;
        for (const auto& f : fields) {
            auto it = all.find(f);
            if (it != all.end()) result[f] = it->second;
        }
        return result;
    }

    std::vector<std::string> availableFields() const override {
        return {"arr", "num", "flag", "nothing", "str", "count"};
    }
};

std::vector<std::string> endpointNames(const JsonValue& resp) {
    std::vector<std::string> names;
    auto& eps = resp.find("result")->asObject().at("endpoints").asArray();
    for (const auto& e : eps) names.push_back(e.asString());
    return names;
}

bool hasEndpoint(const std::vector<std::string>& v, const std::string& s) {
    return std::find(v.begin(), v.end(), s) != v.end();
}

} // anonymous namespace

TEST_F(KlippyUdsTest, NativeModuleEndpointsFollowObjectRegistration) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    auto resp = sendRecv_(fd, R"({"id":1,"method":"list_endpoints"})");
    ASSERT_TRUE(resp.has_value());
    auto eps = endpointNames(*resp);

    // pause_resume is a built-in object → its endpoints exist.
    EXPECT_TRUE(hasEndpoint(eps, "pause_resume/pause"));
    EXPECT_TRUE(hasEndpoint(eps, "pause_resume/resume"));
    EXPECT_TRUE(hasEndpoint(eps, "pause_resume/cancel"));
    // bed_mesh / query_endstops objects are not registered by default.
    EXPECT_FALSE(hasEndpoint(eps, "bed_mesh/dump_mesh"));
    EXPECT_FALSE(hasEndpoint(eps, "query_endstops/status"));

    // Loading the modules registers the endpoints (upstream behaviour).
    auto mesh = std::make_shared<tether::klipper::objects::BedMesh>();
    mesh->configure(0, 200, 0, 200, 3, 3);
    server_->server().registerObject(
        std::make_shared<BedMeshObject>(mesh));
    server_->server().registerObject(std::make_shared<QueryEndstopsObject>(
        []() { return std::map<std::string, bool>{{"x", true}, {"y", false}}; }));

    resp = sendRecv_(fd, R"({"id":2,"method":"list_endpoints"})");
    ASSERT_TRUE(resp.has_value());
    eps = endpointNames(*resp);
    EXPECT_TRUE(hasEndpoint(eps, "bed_mesh/dump_mesh"));
    EXPECT_TRUE(hasEndpoint(eps, "query_endstops/status"));

    ::close(fd);
}

TEST_F(KlippyUdsTest, NativeModuleEndpointRemovedWithObject) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    // pause_resume is built in — remove the object, endpoint must vanish.
    server_->server().unregisterObject("pause_resume");

    auto resp = sendRecv_(fd, R"({"id":1,"method":"list_endpoints"})");
    ASSERT_TRUE(resp.has_value());
    EXPECT_FALSE(hasEndpoint(endpointNames(*resp), "pause_resume/pause"));

    resp = sendRecv_(fd, R"({"id":2,"method":"pause_resume/pause"})");
    ASSERT_TRUE(resp.has_value());
    ASSERT_TRUE(resp->has("error"));
    EXPECT_EQ(resp->find("error")->asObject().at("error").asString(),
              "WebRequestError");

    ::close(fd);
}

TEST_F(KlippyUdsTest, PauseResumeEndpointsRunGcodeScripts) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    std::vector<std::string> scripts;
    server_->server().setGcodeScriptHandler(
        [&](const std::string& s) { scripts.push_back(s); });

    // Upstream _handle_{pause,resume,cancel}_request run these scripts.
    for (const auto& [method, expected] :
         std::vector<std::pair<std::string, std::string>>{
             {"pause_resume/pause", "PAUSE"},
             {"pause_resume/resume", "RESUME"},
             {"pause_resume/cancel", "CANCEL_PRINT"}}) {
        auto resp = sendRecv_(fd,
            "{\"id\":1,\"method\":\"" + method + "\"}");
        ASSERT_TRUE(resp.has_value()) << method;
        EXPECT_TRUE(resp->has("result")) << method;
        EXPECT_TRUE(resp->find("result")->isObject());
        EXPECT_TRUE(resp->find("result")->asObject().empty()) << method;
    }
    ASSERT_EQ(scripts.size(), 3u);
    EXPECT_EQ(scripts[0], "PAUSE");
    EXPECT_EQ(scripts[1], "RESUME");
    EXPECT_EQ(scripts[2], "CANCEL_PRINT");

    ::close(fd);
}

TEST_F(KlippyUdsTest, BedMeshDumpMeshEndpoint) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    auto mesh = std::make_shared<tether::klipper::objects::BedMesh>();
    mesh->configure(0, 100, 0, 100, 3, 3);
    for (int x = 0; x < 3; ++x)
        for (int y = 0; y < 3; ++y)
            mesh->setPoint(x, y, 0.1 * (x + y));
    auto obj = std::make_shared<BedMeshObject>(mesh);
    obj->setProfileName("default");
    obj->setProfileNames({"default", "second"});
    obj->setProbeOffsets({1.0, 2.0, 3.0});
    obj->setAxisLimits({-1, -1, -1, 0, 0, 0}, {201, 201, 201, 1, 1, 1});
    server_->server().registerObject(obj);

    auto resp = sendRecv_(fd,
        R"({"id":1,"method":"bed_mesh/dump_mesh","params":{"mesh_args":{}}})");
    ASSERT_TRUE(resp.has_value());
    ASSERT_TRUE(resp->has("result"));
    auto& r = resp->find("result")->asObject();

    // Upstream keys: current_mesh, profiles, calibration, probe_offsets,
    // axis_minimum, axis_maximum.
    for (const char* k : {"current_mesh", "profiles", "calibration",
                          "probe_offsets", "axis_minimum", "axis_maximum"}) {
        EXPECT_TRUE(r.count(k) > 0) << k;
    }

    auto& cm = r.at("current_mesh").asObject();
    EXPECT_EQ(cm.at("name").asString(), "default");
    EXPECT_TRUE(cm.at("mesh_matrix").isArray());
    EXPECT_TRUE(cm.at("probed_matrix").isArray());
    auto& mm = cm.at("mesh_matrix").asArray();
    ASSERT_EQ(mm.size(), 3u);
    EXPECT_TRUE(mm[0].isArray());
    EXPECT_EQ(mm[0].asArray().size(), 3u);
    EXPECT_TRUE(mm[0].asArray()[0].isDouble() || mm[0].asArray()[0].isInt());
    auto& params = cm.at("mesh_params").asObject();
    EXPECT_EQ(params.at("x_count").asInt(), 3);
    EXPECT_EQ(params.at("y_count").asInt(), 3);
    EXPECT_TRUE(params.at("min_x").isDouble() || params.at("min_x").isInt());

    auto& profiles = r.at("profiles").asObject();
    EXPECT_TRUE(profiles.count("default") > 0);
    EXPECT_TRUE(profiles.count("second") > 0);
    EXPECT_TRUE(profiles.at("second").asObject().count("points") > 0);

    EXPECT_EQ(r.at("probe_offsets").asArray().size(), 3u);
    EXPECT_EQ(r.at("axis_minimum").asArray().size(), 6u);
    EXPECT_EQ(r.at("axis_maximum").asArray().size(), 6u);
    EXPECT_TRUE(r.at("calibration").isObject());

    ::close(fd);
}

TEST_F(KlippyUdsTest, BedMeshDumpMeshEmptyWhenNotProbed) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    auto mesh = std::make_shared<tether::klipper::objects::BedMesh>();
    mesh->configure(0, 100, 0, 100, 3, 3);
    server_->server().registerObject(std::make_shared<BedMeshObject>(mesh));

    auto resp = sendRecv_(fd, R"({"id":1,"method":"bed_mesh/dump_mesh"})");
    ASSERT_TRUE(resp.has_value());
    auto& cm = resp->find("result")->asObject().at("current_mesh");
    // No probed points → upstream reports "current_mesh": {}
    EXPECT_TRUE(cm.isObject());
    EXPECT_TRUE(cm.asObject().empty());

    ::close(fd);
}

TEST_F(KlippyUdsTest, QueryEndstopsStatusEndpoint) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    server_->server().registerObject(std::make_shared<QueryEndstopsObject>(
        []() { return std::map<std::string, bool>{{"x", true}, {"y", false}}; }));

    // Native endpoint: flat {name: "open"|"TRIGGERED"} like upstream.
    auto resp = sendRecv_(fd, R"({"id":1,"method":"query_endstops/status"})");
    ASSERT_TRUE(resp.has_value());
    ASSERT_TRUE(resp->has("result"));
    auto& r = resp->find("result")->asObject();
    EXPECT_EQ(r.at("x").asString(), "TRIGGERED");
    EXPECT_EQ(r.at("y").asString(), "open");

    ::close(fd);
}

// ---------------------------------------------------------------------------
// §22.2 status-shape tests: JSON types must survive the wire exactly
// ---------------------------------------------------------------------------

TEST_F(KlippyUdsTest, ObjectsQueryStatusShapeTypes) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    server_->server().registerObject(std::make_shared<ShapeTestObject>());

    auto resp = sendRecv_(fd,
        R"({"id":1,"method":"objects/query","params":{"objects":{"shape_obj":null}}})");
    ASSERT_TRUE(resp.has_value());
    auto& status = resp->find("result")->asObject().at("status").asObject();
    auto& obj = status.at("shape_obj").asObject();

    // arrays are arrays, floats numeric, null representable, bools bools
    EXPECT_TRUE(obj.at("arr").isArray());
    EXPECT_EQ(obj.at("arr").asArray().size(), 2u);
    EXPECT_TRUE(obj.at("num").isDouble());
    EXPECT_DOUBLE_EQ(obj.at("num").asDouble(), 1.25);
    EXPECT_TRUE(obj.at("flag").isBool());
    EXPECT_TRUE(obj.at("nothing").isNull());
    EXPECT_TRUE(obj.at("str").isString());
    EXPECT_TRUE(obj.at("count").isInt());
    EXPECT_EQ(obj.at("count").asInt(), 7);

    ::close(fd);
}

TEST_F(KlippyUdsTest, ObjectsQueryUnknownObjectAndMissingField) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    server_->server().registerObject(std::make_shared<ShapeTestObject>());

    // Unknown objects appear as {} and missing fields come back null —
    // upstream QueryStatusHelper semantics.
    auto resp = sendRecv_(fd,
        R"({"id":1,"method":"objects/query","params":{"objects":{"no_such_obj":null,"shape_obj":["arr","missing_field"]}}})");
    ASSERT_TRUE(resp.has_value());
    auto& status = resp->find("result")->asObject().at("status").asObject();
    EXPECT_TRUE(status.count("no_such_obj") > 0);
    EXPECT_TRUE(status.at("no_such_obj").isObject());
    EXPECT_TRUE(status.at("no_such_obj").asObject().empty());

    auto& obj = status.at("shape_obj").asObject();
    EXPECT_TRUE(obj.at("arr").isArray());
    EXPECT_TRUE(obj.at("missing_field").isNull());
    // Fields not requested must not appear.
    EXPECT_EQ(obj.count("num"), 0u);

    ::close(fd);
}

TEST_F(KlippyUdsTest, ObjectsQueryRequiresObjectsParam) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    // Upstream: web_request.get_dict('objects') → WebRequestError.
    auto resp = sendRecv_(fd, R"({"id":1,"method":"objects/query"})");
    ASSERT_TRUE(resp.has_value());
    ASSERT_TRUE(resp->has("error"));
    EXPECT_EQ(resp->find("error")->asObject().at("error").asString(),
              "WebRequestError");
    EXPECT_EQ(resp->find("error")->asObject().at("message").asString(),
              "Missing Argument [objects]");

    // objects present but not a dict → get_dict type check fails.
    resp = sendRecv_(fd,
        R"({"id":2,"method":"objects/query","params":{"objects":["x"]}})");
    ASSERT_TRUE(resp.has_value());
    ASSERT_TRUE(resp->has("error"));
    EXPECT_EQ(resp->find("error")->asObject().at("message").asString(),
              "Invalid Argument Type [objects]");

    ::close(fd);
}

TEST_F(KlippyUdsTest, SubscribeSnapshotIsUpstreamShaped) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    server_->server().registerObject(std::make_shared<ShapeTestObject>());

    auto resp = sendRecv_(fd,
        R"({"id":1,"method":"objects/subscribe","params":{"objects":{"shape_obj":["num","missing"],"no_such":null},"response_template":{"method":"process_status_update"}}})");
    ASSERT_TRUE(resp.has_value());
    auto& result = resp->find("result")->asObject();
    EXPECT_TRUE(result.at("eventtime").isDouble());
    auto& status = result.at("status").asObject();
    EXPECT_TRUE(status.count("no_such") > 0);
    EXPECT_TRUE(status.at("no_such").asObject().empty());
    auto& obj = status.at("shape_obj").asObject();
    EXPECT_TRUE(obj.at("num").isDouble());
    EXPECT_TRUE(obj.at("missing").isNull());

    ::close(fd);
}

TEST_F(KlippyUdsTest, SubscribePushOnFieldChangeAndRemoval) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    auto obj = std::make_shared<MutableTestObject>();
    server_->server().registerObject(obj);

    auto resp = sendRecv_(fd,
        R"({"id":1,"method":"objects/subscribe","params":{"objects":{"mutable_obj":["value","temp"]},"response_template":{"method":"process_status_update"}}})");
    ASSERT_TRUE(resp.has_value());

    // Change value and drop the "temp" field → upstream pushes both the
    // new value and temp:null.
    obj->value_ = 42;
    obj->emitTemp_ = false;
    server_->refreshSubscriptions();

    auto pushed = readFrame_(fd, 2000);
    ASSERT_FALSE(pushed.empty());
    auto pv = JsonValue::parse(pushed);
    ASSERT_TRUE(pv.has_value());
    EXPECT_EQ(pv->find("method")->asString(), "process_status_update");
    auto& status = pv->find("params")->asObject()
        .at("status").asObject();
    auto& mo = status.at("mutable_obj").asObject();
    EXPECT_EQ(mo.at("value").asInt(), 42);
    EXPECT_TRUE(mo.at("temp").isNull());

    ::close(fd);
}

TEST_F(KlippyUdsTest, NullIdExecutesButDoesNotRespond) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    // Upstream: id=null → request still runs, finish() returns None.
    EXPECT_TRUE(sendFrame_(fd,
        R"({"id":null,"method":"objects/subscribe","params":{"objects":{"webhooks":null},"response_template":{"method":"process_status_update"}}})"));
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    EXPECT_EQ(server_->subscriptionCount(), 1u);

    // No response frame may be sent for a null id.
    auto resp = readFrame_(fd, 300);
    EXPECT_TRUE(resp.empty());

    ::close(fd);
}

TEST_F(KlippyUdsTest, GcodeSubscribeOutputHonorsResponseTemplate) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    // Custom template keys are merged into every pushed message.
    auto resp = sendRecv_(fd,
        R"({"id":1,"method":"gcode/subscribe_output","params":{"response_template":{"method":"custom_gcode","tag":7}}})");
    ASSERT_TRUE(resp.has_value());

    server_->server().emitGcodeResponse("// custom");
    auto pushed = readFrame_(fd, 2000);
    ASSERT_FALSE(pushed.empty());
    auto pv = JsonValue::parse(pushed);
    ASSERT_TRUE(pv.has_value());
    EXPECT_EQ(pv->find("method")->asString(), "custom_gcode");
    EXPECT_EQ(pv->find("tag")->asInt(), 7);
    EXPECT_EQ(pv->find("params")->asObject().at("response").asString(),
              "// custom");

    ::close(fd);
}

TEST_F(KlippyUdsTest, GcodeSubscribeOutputDefaultTemplateHasNoMethod) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    // Upstream default template is {} → the push carries only "params".
    auto resp = sendRecv_(fd, R"({"id":1,"method":"gcode/subscribe_output"})");
    ASSERT_TRUE(resp.has_value());

    server_->server().emitGcodeResponse("ok");
    auto pushed = readFrame_(fd, 2000);
    ASSERT_FALSE(pushed.empty());
    auto pv = JsonValue::parse(pushed);
    ASSERT_TRUE(pv.has_value());
    EXPECT_FALSE(pv->has("method"));
    EXPECT_EQ(pv->find("params")->asObject().at("response").asString(), "ok");

    ::close(fd);
}

TEST_F(KlippyUdsTest, RegisterRemoteMethodTemplateMerge) {
    int fd = connectClient_();
    ASSERT_GE(fd, 0);

    // Upstream: out={'params':kwargs}; out.update(template) — template
    // keys win and no 'method' key is injected.
    auto resp = sendRecv_(fd,
        R"({"id":1,"method":"register_remote_method","params":{"remote_method":"cb","response_template":{"method":"cb","extra":"yes"}}})");
    ASSERT_TRUE(resp.has_value());
    EXPECT_TRUE(resp->has("result"));

    std::map<std::string, JsonValue> params;
    params["value"] = JsonValue(9);
    server_->invokeRemoteMethod("cb", JsonValue(params));

    auto pushed = readFrame_(fd, 2000);
    ASSERT_FALSE(pushed.empty());
    auto pv = JsonValue::parse(pushed);
    ASSERT_TRUE(pv.has_value());
    EXPECT_EQ(pv->find("method")->asString(), "cb");   // from template
    EXPECT_EQ(pv->find("extra")->asString(), "yes");
    EXPECT_EQ(pv->find("params")->asObject().at("value").asInt(), 9);

    ::close(fd);
}
