/**
 * @file test_klipper_tier_cd.cpp
 * @brief Tests for Moonraker API endpoints (KlippyServer) and polygon
 *        parsing.  (Stub/facade printer objects, extended-command
 *        parsing, and facade object-model tests were removed with the
 *        facade.)
 */

#include "tether/klipper/klippy/KlippyServer.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

using namespace tether::klipper::klippy;

// ============================================================================
// C1: Moonraker API endpoint tests (via public API)
// ============================================================================

TEST(TierC1MoonrakerEndpoints, NewEndpointsRegistered) {
    KlippyServer server;
    auto endpoints = server.listEndpoints();

    auto hasEndpoint = [&](const std::string& name) {
        return std::find(endpoints.begin(), endpoints.end(), name) != endpoints.end();
    };

    // C1 endpoints
    EXPECT_TRUE(hasEndpoint("server/config"));
    EXPECT_TRUE(hasEndpoint("server/files/roots"));
    EXPECT_TRUE(hasEndpoint("server/files/create_dir"));
    EXPECT_TRUE(hasEndpoint("server/files/metascan"));
    EXPECT_TRUE(hasEndpoint("server/files/thumbnails"));
    EXPECT_TRUE(hasEndpoint("server/logs/rollover"));
    EXPECT_TRUE(hasEndpoint("server/klippy_log"));
    EXPECT_TRUE(hasEndpoint("server/moonraker_log"));
    EXPECT_TRUE(hasEndpoint("machine/services/list"));
    EXPECT_TRUE(hasEndpoint("machine/services/restart"));
    EXPECT_TRUE(hasEndpoint("machine/services/stop"));
    EXPECT_TRUE(hasEndpoint("machine/services/start"));
    EXPECT_TRUE(hasEndpoint("machine/update/list"));
    EXPECT_TRUE(hasEndpoint("machine/update/refresh"));
    EXPECT_TRUE(hasEndpoint("machine/update/update"));
    EXPECT_TRUE(hasEndpoint("machine/update/recover"));
    EXPECT_TRUE(hasEndpoint("database/list"));
    EXPECT_TRUE(hasEndpoint("database/get"));
    EXPECT_TRUE(hasEndpoint("database/put"));
    EXPECT_TRUE(hasEndpoint("database/delete"));
    EXPECT_TRUE(hasEndpoint("job_queue/status"));
    EXPECT_TRUE(hasEndpoint("job_queue/post_job"));
    EXPECT_TRUE(hasEndpoint("job_queue/delete_job"));
    EXPECT_TRUE(hasEndpoint("job_history/list"));
    EXPECT_TRUE(hasEndpoint("job_history/get"));
    EXPECT_TRUE(hasEndpoint("announcements/list"));
    EXPECT_TRUE(hasEndpoint("announcements/update"));
    EXPECT_TRUE(hasEndpoint("announcements/dismiss"));
    EXPECT_TRUE(hasEndpoint("webcams/list"));
    EXPECT_TRUE(hasEndpoint("webcams/get"));
    EXPECT_TRUE(hasEndpoint("webcams/test"));
    EXPECT_TRUE(hasEndpoint("devices/list"));
    EXPECT_TRUE(hasEndpoint("devices/get"));
}

TEST(TierC1MoonrakerEndpoints, DatabaseOperations) {
    KlippyServer server;

    // Put a value
    server.databasePut("test_ns", "test_key", JsonValue(42));

    // Get the value
    auto val = server.databaseGet("test_ns", "test_key");
    ASSERT_TRUE(val.has_value());
    EXPECT_EQ(val->asInt(), 42);

    // Delete the value
    EXPECT_TRUE(server.databaseDelete("test_ns", "test_key"));

    // Verify it's gone
    EXPECT_FALSE(server.databaseGet("test_ns", "test_key").has_value());
}

TEST(TierC1MoonrakerEndpoints, JobQueueOperations) {
    KlippyServer server;

    server.jobQueueAdd("test.gcode");
    server.jobQueueAdd("test2.gcode");

    // Just verify it doesn't crash
    SUCCEED();
}

TEST(TierC1MoonrakerEndpoints, JobHistoryOperations) {
    KlippyServer server;

    int64_t jobId = server.jobHistoryAdd("test.gcode", "completed");
    EXPECT_GT(jobId, 0);

    int64_t jobId2 = server.jobHistoryAdd("test2.gcode", "cancelled");
    EXPECT_GT(jobId2, jobId);
}

TEST(TierC1MoonrakerEndpoints, AnnouncementsOperations) {
    KlippyServer server;

    server.announcementAdd("test-001", "Test Announcement", "This is a test", "info");
    server.announcementAdd("test-002", "Warning", "Warning test", "warning");

    // Just verify it doesn't crash
    SUCCEED();
}

TEST(TierC1MoonrakerEndpoints, WebcamRegistration) {
    KlippyServer server;

    server.registerWebcam("cam1", "http://localhost:8080/?action=stream", "mjpegstreamer");
    server.registerWebcam("cam2", "http://localhost:8081/?action=stream", "mjpegstreamer");

    // Just verify it doesn't crash
    SUCCEED();
}

TEST(TierC1MoonrakerEndpoints, ServiceRegistration) {
    KlippyServer server;

    server.registerService("custom_service", "active", "running");

    // Just verify it doesn't crash
    SUCCEED();
}

TEST(TierC1MoonrakerEndpoints, FileRootRegistration) {
    KlippyServer server;

    server.registerFileRoot("custom", "/tmp/custom_root", true);

    // Just verify it doesn't crash
    SUCCEED();
}

TEST(TierC1MoonrakerEndpoints, InitServerConfig) {
    KlippyServer server;

    // initServerConfig is called in constructor, just verify it doesn't crash
    server.initServerConfig();
    SUCCEED();
}

// ============================================================================
// C2: Polygon parsing tests
// ============================================================================

TEST(TierC2PolygonParsing, SimplePolygon) {
    // Test parsing a simple polygon string "10,10,50,10,50,50,10,50"
    std::string polygon = "10,10,50,10,50,50,10,50";
    // Remove brackets and parse
    std::string cleaned;
    for (char c : polygon) {
        if (c != '[' && c != ']' && c != ' ' && c != '\t') {
            cleaned += c;
        }
    }
    std::vector<double> nums;
    std::string current;
    for (char c : cleaned) {
        if (c == ',') {
            if (!current.empty()) {
                try { nums.push_back(std::stod(current)); } catch (...) {}
                current.clear();
            }
        } else {
            current += c;
        }
    }
    if (!current.empty()) {
        try { nums.push_back(std::stod(current)); } catch (...) {}
    }
    ASSERT_EQ(nums.size(), 8u);
    EXPECT_NEAR(nums[0], 10.0, 0.001);
    EXPECT_NEAR(nums[1], 10.0, 0.001);
    EXPECT_NEAR(nums[6], 10.0, 0.001);
    EXPECT_NEAR(nums[7], 50.0, 0.001);
}

TEST(TierC2PolygonParsing, BracketedPolygon) {
    // Test parsing "[[10,10],[50,10],[50,50],[10,50]]"
    std::string polygon = "[[10,10],[50,10],[50,50],[10,50]]";
    std::string cleaned;
    for (char c : polygon) {
        if (c != '[' && c != ']' && c != ' ' && c != '\t') {
            cleaned += c;
        }
    }
    std::vector<double> nums;
    std::string current;
    for (char c : cleaned) {
        if (c == ',') {
            if (!current.empty()) {
                try { nums.push_back(std::stod(current)); } catch (...) {}
                current.clear();
            }
        } else {
            current += c;
        }
    }
    if (!current.empty()) {
        try { nums.push_back(std::stod(current)); } catch (...) {}
    }
    ASSERT_EQ(nums.size(), 8u);
    EXPECT_NEAR(nums[0], 10.0, 0.001);
    EXPECT_NEAR(nums[2], 50.0, 0.001);
}

// ============================================================================
// E1-High: Additional Moonraker endpoint tests
// ============================================================================

TEST(TierE1HighEndpoints, JobQueuePauseStart) {
    KlippyServer server;
    auto endpoints = server.listEndpoints();
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(), "job_queue/pause"), endpoints.end());
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(), "job_queue/start"), endpoints.end());
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(), "job_queue/jump_to"), endpoints.end());
}

TEST(TierE1HighEndpoints, JobHistoryDelete) {
    KlippyServer server;
    auto endpoints = server.listEndpoints();
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(), "job_history/delete"), endpoints.end());
}

TEST(TierE1HighEndpoints, WebcamsUpdateDelete) {
    KlippyServer server;
    auto endpoints = server.listEndpoints();
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(), "webcams/update"), endpoints.end());
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(), "webcams/delete"), endpoints.end());
}

TEST(TierE1HighEndpoints, DevicePowerOnOffToggle) {
    KlippyServer server;
    server.registerPowerDevice("psu", "off");

    auto endpoints = server.listEndpoints();
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(), "machine/device_power/on"), endpoints.end());
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(), "machine/device_power/off"), endpoints.end());
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(), "machine/device_power/toggle"), endpoints.end());
}

TEST(TierE1HighEndpoints, SystemPerms) {
    KlippyServer server;
    server.setSystemPerms("read", {"read"});
    server.setSystemPerms("write", {"write"});

    auto endpoints = server.listEndpoints();
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(), "machine/system_perms"), endpoints.end());
}

TEST(TierE1HighEndpoints, AnnouncementsFeed) {
    KlippyServer server;
    server.announcementAdd("feed-001", "Feed Test", "Feed description", "info");

    auto endpoints = server.listEndpoints();
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(), "announcements/feed"), endpoints.end());
}

TEST(TierE1HighEndpoints, ServerFilesGet) {
    KlippyServer server;
    auto endpoints = server.listEndpoints();
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(), "server/files/get"), endpoints.end());
}

TEST(TierE1HighEndpoints, ServerLogsList) {
    KlippyServer server;
    server.addLogFile("klippy.log", "/tmp/klippy.log");

    auto endpoints = server.listEndpoints();
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(), "server/logs/list"), endpoints.end());
}

TEST(TierE1HighEndpoints, PrinterGcodeSubscribeOutputAlias) {
    KlippyServer server;
    auto endpoints = server.listEndpoints();
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(), "printer/gcode/subscribe_output"), endpoints.end());
}

// ============================================================================
// E1-Low: Access endpoint tests
// ============================================================================

TEST(TierE1LowAccess, AccessEndpointsRegistered) {
    KlippyServer server;
    auto endpoints = server.listEndpoints();
    auto has = [&](const std::string& n) {
        return std::find(endpoints.begin(), endpoints.end(), n) != endpoints.end();
    };
    EXPECT_TRUE(has("access/login"));
    EXPECT_TRUE(has("access/logout"));
    EXPECT_TRUE(has("access/user"));
    EXPECT_TRUE(has("access/refresh_jwt"));
    EXPECT_TRUE(has("access/api_key"));
    EXPECT_TRUE(has("access/oneshot_token"));
}

TEST(TierE1LowAccess, UserRegistration) {
    KlippyServer server;
    server.registerUser("admin", "password123", {"read", "write"});
    // Just verify it doesn't crash
    SUCCEED();
}

// ============================================================================
// E1-Low: Bot endpoint tests
// ============================================================================

TEST(TierE1LowBots, BotEndpointsRegistered) {
    KlippyServer server;
    auto endpoints = server.listEndpoints();
    auto has = [&](const std::string& n) {
        return std::find(endpoints.begin(), endpoints.end(), n) != endpoints.end();
    };
    EXPECT_TRUE(has("bot/list"));
    EXPECT_TRUE(has("bot/get"));
    EXPECT_TRUE(has("bot/update"));
    EXPECT_TRUE(has("bot/delete"));
}

TEST(TierE1LowBots, BotRegistration) {
    KlippyServer server;
    server.registerBot("telegram_bot", "telegram", "token123", true);
    SUCCEED();
}

// ============================================================================
// E1-Low: Notepad endpoint tests
// ============================================================================

TEST(TierE1LowNotepad, NotepadEndpointsRegistered) {
    KlippyServer server;
    auto endpoints = server.listEndpoints();
    auto has = [&](const std::string& n) {
        return std::find(endpoints.begin(), endpoints.end(), n) != endpoints.end();
    };
    EXPECT_TRUE(has("notepad/list"));
    EXPECT_TRUE(has("notepad/get"));
    EXPECT_TRUE(has("notepad/put"));
    EXPECT_TRUE(has("notepad/delete"));
}

TEST(TierE1LowNotepad, NotepadPutGet) {
    KlippyServer server;
    server.notepadPut("test_key", "test_value");
    auto val = server.notepadGet("test_key");
    ASSERT_TRUE(val.has_value());
    EXPECT_EQ(*val, "test_value");
}

// ============================================================================
// E1-Low: Spoolman endpoint tests
// ============================================================================

TEST(TierE1LowSpoolman, SpoolmanEndpointsRegistered) {
    KlippyServer server;
    auto endpoints = server.listEndpoints();
    auto has = [&](const std::string& n) {
        return std::find(endpoints.begin(), endpoints.end(), n) != endpoints.end();
    };
    EXPECT_TRUE(has("spoolman/info"));
    EXPECT_TRUE(has("spoolman/spool_id"));
    EXPECT_TRUE(has("spoolman/proxy"));
}

TEST(TierE1LowSpoolman, SpoolmanState) {
    KlippyServer server;
    server.setSpoolmanConnected(true, "http://localhost:8000");
    server.setSpoolId(42);
    SUCCEED();
}

// ============================================================================
// E1-Low: Device CRUD and database namespace endpoint tests
// ============================================================================

TEST(TierE1LowDevices, DeviceCrudEndpointsRegistered) {
    KlippyServer server;
    auto endpoints = server.listEndpoints();
    auto has = [&](const std::string& n) {
        return std::find(endpoints.begin(), endpoints.end(), n) != endpoints.end();
    };
    EXPECT_TRUE(has("devices/create"));
    EXPECT_TRUE(has("devices/delete"));
}

TEST(TierE1LowDatabase, DatabaseNsEndpointRegistered) {
    KlippyServer server;
    auto endpoints = server.listEndpoints();
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(), "database/ns"), endpoints.end());
}