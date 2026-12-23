/**
 * @file test_klipper_audit_fixes.cpp
 * @brief Tests for audit-fix issues: state machine, callbacks, stubs, security.
 */

#include "tether/klipper/klippy/KlippyServer.hpp"
#include "tether/klipper/klippy/KlippyUdsServer.hpp"
#include "tether/klipper/protocol/Vlq.hpp"
#include "test_helpers.hpp"

#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <thread>
#include <unistd.h>

using namespace tether::klipper::klippy;

namespace {
/// @brief Generate a unique socket path.
std::string uniqueSocketPath() {
    auto pid = ::getpid();
    auto tid = std::this_thread::get_id();
    std::ostringstream ss;
    ss << "/tmp/tether_test_audit_" << pid << "_" << reinterpret_cast<uintptr_t>(&tid) << ".sock";
    return ss.str();
}
} // anonymous namespace

// ============================================================================
// State Machine Tests
// ============================================================================

class AuditStateMachineTest : public ::testing::Test {
protected:
    KlippyServer server_;

    void SetUp() override {
        server_.setState(PrinterState::Ready, "Test ready");
    }
};

TEST_F(AuditStateMachineTest, ReadyToPrintingTransition) {
    server_.setState(PrinterState::Printing, "Print started");
    EXPECT_EQ(server_.state(), PrinterState::Printing);
}

TEST_F(AuditStateMachineTest, PrintingToPausedTransition) {
    server_.setState(PrinterState::Printing);
    server_.setState(PrinterState::Paused, "Print paused");
    EXPECT_EQ(server_.state(), PrinterState::Paused);
}

TEST_F(AuditStateMachineTest, PausedToPrintingTransition) {
    server_.setState(PrinterState::Printing);
    server_.setState(PrinterState::Paused);
    server_.setState(PrinterState::Printing, "Print resumed");
    EXPECT_EQ(server_.state(), PrinterState::Printing);
}

TEST_F(AuditStateMachineTest, PrintingToReadyTransition) {
    server_.setState(PrinterState::Printing);
    server_.setState(PrinterState::Ready, "Print complete");
    EXPECT_EQ(server_.state(), PrinterState::Ready);
}

TEST_F(AuditStateMachineTest, PausedToReadyTransition) {
    server_.setState(PrinterState::Printing);
    server_.setState(PrinterState::Paused);
    server_.setState(PrinterState::Ready, "Print cancelled");
    EXPECT_EQ(server_.state(), PrinterState::Ready);
}

TEST_F(AuditStateMachineTest, ErrorToReadyRecovery) {
    server_.setState(PrinterState::Error, "Something went wrong");
    EXPECT_EQ(server_.state(), PrinterState::Error);
    server_.setState(PrinterState::Ready, "Recovered");
    EXPECT_EQ(server_.state(), PrinterState::Ready);
}

TEST_F(AuditStateMachineTest, AnyStateToShutdown) {
    server_.setState(PrinterState::Printing);
    server_.setState(PrinterState::Shutdown, "Shutdown");
    EXPECT_EQ(server_.state(), PrinterState::Shutdown);
}

TEST_F(AuditStateMachineTest, InvalidTransitionIgnored) {
    server_.setState(PrinterState::Ready);
    // Paused -> Printing is not valid from Ready
    server_.setState(PrinterState::Paused);
    EXPECT_EQ(server_.state(), PrinterState::Ready);
}

// ============================================================================
// Print Control State Tests
// ============================================================================

TEST_F(AuditStateMachineTest, PrintStartSetsPrintingState) {
    bool handlerCalled = false;
    server_.setPrintStartHandler([&]() { handlerCalled = true; });

    std::map<std::string, JsonValue> params;
    params["filename"] = JsonValue("test.gcode");
    auto result = server_.callEndpoint("printer/print/start", JsonValue(params));

    EXPECT_TRUE(handlerCalled);
    EXPECT_EQ(server_.state(), PrinterState::Printing);
}

TEST_F(AuditStateMachineTest, PrintPauseSetsPausedState) {
    server_.setState(PrinterState::Printing);
    server_.setPrintPauseHandler([]() {});

    auto result = server_.callEndpoint("printer/print/pause", JsonValue(std::map<std::string, JsonValue>{}));
    EXPECT_EQ(server_.state(), PrinterState::Paused);
}

TEST_F(AuditStateMachineTest, PrintResumeSetsPrintingState) {
    server_.setState(PrinterState::Printing);
    server_.setState(PrinterState::Paused);
    server_.setPrintResumeHandler([]() {});

    auto result = server_.callEndpoint("printer/print/resume", JsonValue(std::map<std::string, JsonValue>{}));
    EXPECT_EQ(server_.state(), PrinterState::Printing);
}

TEST_F(AuditStateMachineTest, PrintCancelSetsReadyState) {
    server_.setState(PrinterState::Printing);
    server_.setPrintCancelHandler([]() {});

    auto result = server_.callEndpoint("printer/print/cancel", JsonValue(std::map<std::string, JsonValue>{}));
    EXPECT_EQ(server_.state(), PrinterState::Ready);
}

// ============================================================================
// Callback Invocation Tests
// ============================================================================

class AuditCallbackTest : public ::testing::Test {
protected:
    KlippyServer server_;

    void SetUp() override {
        server_.setState(PrinterState::Ready);
    }
};

TEST_F(AuditCallbackTest, JobQueueChangedCallbackInvokedOnPost) {
    bool callbackInvoked = false;
    std::string receivedAction;
    server_.addJobQueueChangedCallback([&](const std::string& action) {
        callbackInvoked = true;
        receivedAction = action;
    });

    std::map<std::string, JsonValue> params;
    params["filename"] = JsonValue("test.gcode");
    server_.callEndpoint("job_queue/post_job", JsonValue(params));

    EXPECT_TRUE(callbackInvoked);
    EXPECT_EQ(receivedAction, "post");
}

TEST_F(AuditCallbackTest, JobQueueChangedCallbackInvokedOnDelete) {
    // Add a job first
    std::map<std::string, JsonValue> addParams;
    addParams["filename"] = JsonValue("test.gcode");
    server_.callEndpoint("job_queue/post_job", JsonValue(addParams));

    bool callbackInvoked = false;
    std::string receivedAction;
    server_.addJobQueueChangedCallback([&](const std::string& action) {
        callbackInvoked = true;
        receivedAction = action;
    });

    std::map<std::string, JsonValue> delParams;
    delParams["filename"] = JsonValue("test.gcode");
    server_.callEndpoint("job_queue/delete_job", JsonValue(delParams));

    EXPECT_TRUE(callbackInvoked);
    EXPECT_EQ(receivedAction, "delete");
}

TEST_F(AuditCallbackTest, JobQueueChangedCallbackInvokedOnPause) {
    bool callbackInvoked = false;
    server_.addJobQueueChangedCallback([&](const std::string& action) {
        callbackInvoked = true;
    });

    server_.callEndpoint("job_queue/pause", JsonValue(std::map<std::string, JsonValue>{}));
    EXPECT_TRUE(callbackInvoked);
}

TEST_F(AuditCallbackTest, JobQueueChangedCallbackInvokedOnStart) {
    bool callbackInvoked = false;
    server_.addJobQueueChangedCallback([&](const std::string& action) {
        callbackInvoked = true;
    });

    server_.callEndpoint("job_queue/start", JsonValue(std::map<std::string, JsonValue>{}));
    EXPECT_TRUE(callbackInvoked);
}

TEST_F(AuditCallbackTest, HistoryChangedCallbackInvokedOnAdd) {
    bool callbackInvoked = false;
    std::string receivedAction;
    int64_t receivedJobId = -1;
    server_.addHistoryChangedCallback([&](const std::string& action, int64_t jobId) {
        callbackInvoked = true;
        receivedAction = action;
        receivedJobId = jobId;
    });

    server_.jobHistoryAdd("test.gcode", "in_progress");

    EXPECT_TRUE(callbackInvoked);
    EXPECT_EQ(receivedAction, "add");
    EXPECT_GE(receivedJobId, 0);
}

TEST_F(AuditCallbackTest, PowerChangedCallbackInvokedFromEndpoint) {
    server_.registerPowerDevice("led", "off");

    bool callbackInvoked = false;
    std::string receivedDevice, receivedState;
    server_.addPowerChangedCallback([&](const std::string& device, const std::string& state) {
        callbackInvoked = true;
        receivedDevice = device;
        receivedState = state;
    });

    std::map<std::string, JsonValue> params;
    params["device"] = JsonValue("led");
    params["action"] = JsonValue("on");
    server_.callEndpoint("machine/device_power/state", JsonValue(params));

    EXPECT_TRUE(callbackInvoked);
    EXPECT_EQ(receivedDevice, "led");
    EXPECT_EQ(receivedState, "on");
}

// ============================================================================
// Stub Error Response Tests
// ============================================================================

class AuditStubTest : public ::testing::Test {
protected:
    KlippyServer server_;
    std::shared_ptr<tether::klipper::test::RecordingServiceBackend> svcBackend_ =
        std::make_shared<tether::klipper::test::RecordingServiceBackend>();

    void SetUp() override {
        server_.setState(PrinterState::Ready);
        // Service actions must never touch host systemd/docker in tests.
        svcBackend_->next = {false, "no such container", "inactive", "dead"};
        server_.setServiceBackend(svcBackend_);
    }
};

TEST_F(AuditStubTest, MachineServiceActionReturnsError) {
    // Register a service first
    auto result = server_.callEndpoint("machine/services/list", JsonValue(std::map<std::string, JsonValue>{}));

    std::map<std::string, JsonValue> params;
    params["service"] = JsonValue("klipper");
    params["action"] = JsonValue("restart");
    result = server_.callEndpoint("machine/services/restart", JsonValue(params));

    // Should return an error, not a success
    ASSERT_TRUE(result.isObject());
    EXPECT_TRUE(result.has("error"));
}

TEST_F(AuditStubTest, MachineUpdateRefreshSucceeds) {
    // Refresh is implemented: it re-polls tracked components that map to
    // local git checkouts.  With none configured it is a successful no-op.
    auto result = server_.callEndpoint("machine/update/refresh", JsonValue(std::map<std::string, JsonValue>{}));
    ASSERT_TRUE(result.isObject());
    EXPECT_TRUE(result.has("result"));
}

TEST_F(AuditStubTest, MachineUpdateUpdateReturnsError) {
    std::map<std::string, JsonValue> params;
    params["component"] = JsonValue("klipper");
    auto result = server_.callEndpoint("machine/update/update", JsonValue(params));
    ASSERT_TRUE(result.isObject());
    EXPECT_TRUE(result.has("error"));
}

TEST_F(AuditStubTest, MachineUpdateUpdateMissingComponentReturnsError) {
    auto result = server_.callEndpoint("machine/update/update", JsonValue(std::map<std::string, JsonValue>{}));
    ASSERT_TRUE(result.isObject());
    EXPECT_TRUE(result.has("error"));
}

TEST_F(AuditStubTest, ServerLogsRolloverReturnsError) {
    auto result = server_.callEndpoint("server/logs/rollover", JsonValue(std::map<std::string, JsonValue>{}));
    ASSERT_TRUE(result.isObject());
    EXPECT_TRUE(result.has("error"));
}

TEST_F(AuditStubTest, AnnouncementsUpdateReturnsError) {
    auto result = server_.callEndpoint("announcements/update", JsonValue(std::map<std::string, JsonValue>{}));
    ASSERT_TRUE(result.isObject());
    EXPECT_TRUE(result.has("error"));
}

TEST_F(AuditStubTest, ServerFilesThumbnailsReturnsError) {
    std::map<std::string, JsonValue> params;
    params["filename"] = JsonValue("test.gcode");
    auto result = server_.callEndpoint("server/files/thumbnails", JsonValue(params));
    ASSERT_TRUE(result.isObject());
    EXPECT_TRUE(result.has("error"));
}

// ============================================================================
// File Operation Error Handling Tests
// ============================================================================

class AuditFileOpsTest : public ::testing::Test {
protected:
    KlippyServer server_;
    std::string tempDir_;

    void SetUp() override {
        // Create a temporary directory for file operations
        tempDir_ = "/tmp/tether_audit_test_" + std::to_string(::getpid());
        std::filesystem::create_directories(tempDir_);
        server_.setFileRoot(tempDir_);
        server_.setState(PrinterState::Ready);
    }

    void TearDown() override {
        std::filesystem::remove_all(tempDir_);
    }
};

TEST_F(AuditFileOpsTest, MoveMissingParamsReturnsError) {
    auto result = server_.callEndpoint("server/files/move", JsonValue(std::map<std::string, JsonValue>{}));
    ASSERT_TRUE(result.isObject());
    EXPECT_TRUE(result.has("error"));
}

TEST_F(AuditFileOpsTest, DeleteMissingPathReturnsError) {
    auto result = server_.callEndpoint("server/files/delete_file", JsonValue(std::map<std::string, JsonValue>{}));
    ASSERT_TRUE(result.isObject());
    EXPECT_TRUE(result.has("error"));
}

TEST_F(AuditFileOpsTest, DirectoryInvalidActionReturnsError) {
    std::map<std::string, JsonValue> params;
    params["path"] = JsonValue("/");
    params["action"] = JsonValue("invalid_action");
    auto result = server_.callEndpoint("server/files/directory", JsonValue(params));
    ASSERT_TRUE(result.isObject());
    EXPECT_TRUE(result.has("error"));
}

TEST_F(AuditFileOpsTest, FilelistChangedCallbackInvokedOnUpload) {
    bool callbackInvoked = false;
    std::string receivedAction, receivedPath;
    server_.addFilelistChangedCallback([&](const std::string& action,
                                            const std::string& path,
                                            const std::string& root) {
        callbackInvoked = true;
        receivedAction = action;
        receivedPath = path;
    });

    std::map<std::string, JsonValue> params;
    params["path"] = JsonValue("test.gcode");
    params["content"] = JsonValue("G28\nG0 X10 Y10\n");
    server_.callEndpoint("server/files/upload", JsonValue(params));

    EXPECT_TRUE(callbackInvoked);
    EXPECT_EQ(receivedAction, "upload");
    EXPECT_EQ(receivedPath, "test.gcode");
}

// ============================================================================
// Oneshot Token Expiry Tests
// ============================================================================

TEST(AuditOneshotTokenTest, GenerateAndConsumeToken) {
    KlippyServer server;
    std::string token = server.generateOneshotToken();
    EXPECT_FALSE(token.empty());
    EXPECT_TRUE(server.consumeOneshotToken(token));
    // Double-consume should fail
    EXPECT_FALSE(server.consumeOneshotToken(token));
}

TEST(AuditOneshotTokenTest, ConsumeInvalidTokenFails) {
    KlippyServer server;
    EXPECT_FALSE(server.consumeOneshotToken("invalid_token"));
}

// ============================================================================
// Access Refresh JWT Tests
// ============================================================================

TEST(AuditAccessRefreshJwtTest, RefreshJwtForNonexistentUserFails) {
    KlippyServer server;
    std::map<std::string, JsonValue> params;
    params["username"] = JsonValue("nonexistent_user");
    auto result = server.callEndpoint("access/refresh_jwt", JsonValue(params));
    ASSERT_TRUE(result.isObject());
    EXPECT_TRUE(result.has("error"));
}

TEST(AuditAccessRefreshJwtTest, RefreshJwtMissingUsernameFails) {
    KlippyServer server;
    auto result = server.callEndpoint("access/refresh_jwt", JsonValue(std::map<std::string, JsonValue>{}));
    ASSERT_TRUE(result.isObject());
    EXPECT_TRUE(result.has("error"));
}

// ============================================================================
// UTF-8 Encoding Test
// ============================================================================

TEST(AuditUtf8Test, FourByteUtf8Encoding) {
    // Test parsing a JSON string with a 4-byte UTF-8 character (emoji: U+1F600 = 😀)
    auto v = JsonValue::parse("\"\\uD83D\\uDE00\"");
    ASSERT_TRUE(v.has_value());
    EXPECT_TRUE(v->isString());
    // The string should contain 4 bytes of UTF-8 encoding for the emoji
    auto s = v->asString();
    EXPECT_EQ(s.size(), 4u);
    EXPECT_EQ(static_cast<unsigned char>(s[0]), 0xF0);
    EXPECT_EQ(static_cast<unsigned char>(s[1]), 0x9F);
    EXPECT_EQ(static_cast<unsigned char>(s[2]), 0x98);
    EXPECT_EQ(static_cast<unsigned char>(s[3]), 0x80);
}

TEST(AuditUtf8Test, ThreeByteUtf8Encoding) {
    // Test a 3-byte UTF-8 character (U+2603 = ☃ snowman)
    auto v = JsonValue::parse("\"\\u2603\"");
    ASSERT_TRUE(v.has_value());
    EXPECT_TRUE(v->isString());
    auto s = v->asString();
    EXPECT_EQ(s.size(), 3u);
    EXPECT_EQ(static_cast<unsigned char>(s[0]), 0xE2);
    EXPECT_EQ(static_cast<unsigned char>(s[1]), 0x98);
    EXPECT_EQ(static_cast<unsigned char>(s[2]), 0x83);
}

// ============================================================================
// VLQ MsgId Overflow Test
// ============================================================================

TEST(AuditVlqTest, MsgIdMaxAccepted) {
    // msgids use the PT_int32 VLQ (upstream msgproto.py): 0x3FFF encodes
    // as three bytes {0x80, 0xFF, 0x7F}.
    uint8_t buf[] = {0x80, 0xFF, 0x7F};
    const uint8_t* p = buf;
    auto result = tether::klipper::protocol::decodeMsgId(p, buf + 3);
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(*result, 0x3FFF);
}

TEST(AuditVlqTest, MsgIdOverflowRejected) {
    // decodeMsgId accepts the signed int16 range (firmware dictionaries
    // assign negative ids to async messages; they are keyed by their
    // uint16 two's-complement wrap) and rejects anything outside it.
    // 65536 is outside int16: encodes as {0x84, 0x80, 0x00}.
    uint8_t buf[] = {0x84, 0x80, 0x00};
    const uint8_t* p = buf;
    auto result = tether::klipper::protocol::decodeMsgId(p, buf + 3);
    EXPECT_FALSE(result.has_value());
    // 32768 (first positive overflow) is rejected: {0x82, 0x80, 0x00}.
    uint8_t ovf[] = {0x82, 0x80, 0x00};
    p = ovf;
    EXPECT_FALSE(tether::klipper::protocol::decodeMsgId(p, ovf + 3)
                     .has_value());
    // 32767 (max positive) is accepted: {0x81, 0xFF, 0x7F}.
    uint8_t maxbuf[] = {0x81, 0xFF, 0x7F};
    p = maxbuf;
    auto maxres = tether::klipper::protocol::decodeMsgId(p, maxbuf + 3);
    ASSERT_TRUE(maxres.has_value());
    EXPECT_EQ(*maxres, 32767);
    // Negative ids are accepted and wrap: -1 encodes as {0x7F} -> 0xFFFF.
    uint8_t neg[] = {0x7F};
    p = neg;
    auto negres = tether::klipper::protocol::decodeMsgId(p, neg + 1);
    ASSERT_TRUE(negres.has_value());
    EXPECT_EQ(*negres, 0xFFFF);
}
