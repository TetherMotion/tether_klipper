/**
 * @file test_klipper_tier_b.cpp
 * @brief Tests for Tier B features: UDS endpoints and
 *        MotionReconstructor.  (Extended-command parser tests and
 *        facade printer-object tests were removed with the facade.)
 */

#include "tether/klipper/klippy/KlippyServer.hpp"
#include "tether/klipper/motion/MotionReconstructor.hpp"
#include "tether/klipper/objects/Stepper.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

using namespace tether::klipper::klippy;
using namespace tether::klipper::motion;
using namespace tether::klipper::objects;

// ============================================================================
// B2: UDS endpoint tests
// ============================================================================

TEST(TierBUds, TemperatureStoreRecord) {
    KlippyServer server;
    server.recordTemperature("extruder", 25.0, 0.0);
    server.recordTemperature("extruder", 30.0, 200.0);
    server.recordTemperature("heater_bed", 60.0, 60.0);

    // Just verify it doesn't crash
    SUCCEED();
}

TEST(TierBUds, GcodeStoreRecord) {
    KlippyServer server;
    server.emitGcodeResponse("Test message 1");
    server.emitGcodeResponse("Test message 2");

    auto endpoints = server.listEndpoints();
    auto it = std::find(endpoints.begin(), endpoints.end(), "server/gcode_store");
    EXPECT_NE(it, endpoints.end());
}

TEST(TierBUds, PowerDevices) {
    KlippyServer server;
    server.registerPowerDevice("psu", "off");
    server.registerPowerDevice("light", "on");

    EXPECT_TRUE(server.setPowerDeviceState("psu", "on"));
    EXPECT_FALSE(server.setPowerDeviceState("nonexistent", "on"));
}

TEST(TierBUds, NewEndpointsRegistered) {
    KlippyServer server;
    auto endpoints = server.listEndpoints();

    auto hasEndpoint = [&](const std::string& name) {
        return std::find(endpoints.begin(), endpoints.end(), name) != endpoints.end();
    };

    EXPECT_TRUE(hasEndpoint("server/temperature_store"));
    EXPECT_TRUE(hasEndpoint("server/gcode_store"));
    EXPECT_TRUE(hasEndpoint("server/files/directory"));
    EXPECT_TRUE(hasEndpoint("server/files/move"));
    EXPECT_TRUE(hasEndpoint("server/files/copy"));
    EXPECT_TRUE(hasEndpoint("server/files/delete"));
    EXPECT_TRUE(hasEndpoint("server/files/upload"));
    EXPECT_TRUE(hasEndpoint("machine/reboot"));
    EXPECT_TRUE(hasEndpoint("machine/shutdown"));
    EXPECT_TRUE(hasEndpoint("machine/update/status"));
    EXPECT_TRUE(hasEndpoint("machine/device_power/devices"));
    EXPECT_TRUE(hasEndpoint("machine/device_power/state"));
    EXPECT_TRUE(hasEndpoint("printer/info"));
    EXPECT_TRUE(hasEndpoint("printer/subscriptions"));

    // Printer alias endpoints
    EXPECT_TRUE(hasEndpoint("printer/gcode/script"));
    EXPECT_TRUE(hasEndpoint("printer/objects/list"));
    EXPECT_TRUE(hasEndpoint("printer/objects/query"));
    EXPECT_TRUE(hasEndpoint("printer/objects/subscribe"));
    EXPECT_TRUE(hasEndpoint("printer/print/start"));
    EXPECT_TRUE(hasEndpoint("printer/print/cancel"));
    EXPECT_TRUE(hasEndpoint("printer/print/pause"));
    EXPECT_TRUE(hasEndpoint("printer/print/resume"));
}

TEST(TierBUds, FilesListWithTempDir) {
    std::string testDir = "/tmp/tether_test_files_" + std::to_string(getpid());
    std::filesystem::create_directories(testDir);
    std::ofstream f1(testDir + "/test1.gcode");
    f1 << "G28\nG1 X10 Y10\n";
    f1.close();

    KlippyServer server;
    server.setFileRoot(testDir);

    auto endpoints = server.listEndpoints();
    auto it = std::find(endpoints.begin(), endpoints.end(), "server/files/list");
    EXPECT_NE(it, endpoints.end());

    std::filesystem::remove_all(testDir);
}

TEST(TierBUds, UpdateStatus) {
    KlippyServer server;
    server.setUpdateStatus("klipper", "up_to_date");
    server.setUpdateStatus("moonraker", "update_available");
    SUCCEED();
}

// ============================================================================
// B6: MotionReconstructor tests
// ============================================================================

TEST(TierBMotionReconstructor, BasicReconstruction) {
    std::vector<StepCommand> steps;
    StepCommand cmd1;
    cmd1.interval = 1000;
    cmd1.add = 0;
    cmd1.count = 10;
    steps.push_back(cmd1);

    auto traj = MotionReconstructor::reconstruct(steps, 0, 100.0);
    EXPECT_EQ(traj.size(), 10u);
    EXPECT_NEAR(traj[0].velocity, 1.0 / 1000.0, 0.0001);
    EXPECT_NEAR(traj[9].velocity, 1.0 / 1000.0, 0.0001);
}

TEST(TierBMotionReconstructor, AccelerationComputation) {
    std::vector<StepCommand> steps;
    StepCommand cmd;
    cmd.interval = 500;
    cmd.add = 10;  // interval increases = deceleration
    cmd.count = 20;
    steps.push_back(cmd);

    auto traj = MotionReconstructor::reconstruct(steps, 0, 100.0);
    EXPECT_EQ(traj.size(), 20u);

    auto accel = MotionReconstructor::computeAcceleration(traj);
    EXPECT_EQ(accel.size(), 20u);
    EXPECT_NEAR(accel[0], 0.0, 0.0001);
    // With increasing intervals, velocity decreases -> negative acceleration
    EXPECT_LT(accel[10], 0.0);
}

TEST(TierBMotionReconstructor, VelocitySmoothing) {
    std::vector<StepCommand> steps;
    StepCommand cmd1{500, 5, 0};   // interval=500, count=5, add=0
    steps.push_back(cmd1);
    StepCommand cmd2{1000, 5, 0};  // interval=1000, count=5, add=0
    steps.push_back(cmd2);
    StepCommand cmd3{500, 5, 0};   // interval=500, count=5, add=0
    steps.push_back(cmd3);

    auto traj = MotionReconstructor::reconstruct(steps, 0, 100.0);
    EXPECT_EQ(traj.size(), 15u);

    double beforeMaxDiff = 0.0;
    for (size_t i = 1; i < traj.size(); ++i) {
        double diff = std::abs(traj[i].velocity - traj[i - 1].velocity);
        if (diff > beforeMaxDiff) beforeMaxDiff = diff;
    }

    MotionReconstructor::smoothVelocities(traj, 5);

    double afterMaxDiff = 0.0;
    for (size_t i = 1; i < traj.size(); ++i) {
        double diff = std::abs(traj[i].velocity - traj[i - 1].velocity);
        if (diff > afterMaxDiff) afterMaxDiff = diff;
    }

    EXPECT_LT(afterMaxDiff, beforeMaxDiff);
}

TEST(TierBMotionReconstructor, StatsComputation) {
    std::vector<StepCommand> steps;
    StepCommand cmd;
    cmd.interval = 1000;
    cmd.add = 0;
    cmd.count = 100;
    steps.push_back(cmd);

    auto traj = MotionReconstructor::reconstruct(steps, 0, 100.0);
    auto stats = MotionReconstructor::computeStats(traj);

    EXPECT_GT(stats.maxVelocity, 0.0);
    EXPECT_GE(stats.minVelocity, 0.0);
    EXPECT_GT(stats.avgVelocity, 0.0);
    EXPECT_GT(stats.totalDistance, 0.0);
    EXPECT_GT(stats.totalTime, 0.0);

    // For constant velocity, max == min == avg
    EXPECT_NEAR(stats.maxVelocity, stats.minVelocity, 0.0001);
    EXPECT_NEAR(stats.avgVelocity, stats.maxVelocity, 0.0001);
}

TEST(TierBMotionReconstructor, EmptyTrajectory) {
    std::vector<StepCommand> empty;
    auto traj = MotionReconstructor::reconstruct(empty, 0, 100.0);
    EXPECT_TRUE(traj.empty());

    auto stats = MotionReconstructor::computeStats(traj);
    EXPECT_NEAR(stats.maxVelocity, 0.0, 0.0001);
    EXPECT_NEAR(stats.totalDistance, 0.0, 0.0001);

    auto accel = MotionReconstructor::computeAcceleration(traj);
    EXPECT_TRUE(accel.empty());
}

TEST(TierBMotionReconstructor, SinglePoint) {
    std::vector<StepCommand> steps;
    StepCommand cmd;
    cmd.interval = 1000;
    cmd.add = 0;
    cmd.count = 1;
    steps.push_back(cmd);

    auto traj = MotionReconstructor::reconstruct(steps, 0, 100.0);
    EXPECT_EQ(traj.size(), 1u);

    auto accel = MotionReconstructor::computeAcceleration(traj);
    EXPECT_EQ(accel.size(), 1u);
    EXPECT_NEAR(accel[0], 0.0, 0.0001);
}
// ============================================================================

TEST(KlipperConfigLoading, LoadConfigFile) {
    std::string configPath = "/tmp/tether_test_config_" + std::to_string(getpid()) + ".cfg";
    {
        std::ofstream f(configPath);
        f << "[stepper_x]\nstep_pin: PA0\n";
        f << "[extruder]\nnozzle_diameter: 0.4\n";
    }

    UdsServerConfig cfg;
    cfg.socketPath = "/tmp/tether_test_uds_" + std::to_string(getpid());
    KlippyServer server(cfg);
    EXPECT_TRUE(server.loadConfigFile(configPath));
    auto& parser = server.configParser();
    EXPECT_TRUE(parser.hasSection("stepper_x"));
    EXPECT_TRUE(parser.hasSection("extruder"));

    std::filesystem::remove(configPath);
    ::unlink(cfg.socketPath.c_str());
}

TEST(KlipperConfigLoading, LoadNonexistentConfig) {
    UdsServerConfig cfg;
    cfg.socketPath = "/tmp/tether_test_uds2_" + std::to_string(getpid());
    KlippyServer server(cfg);
    EXPECT_FALSE(server.loadConfigFile("/nonexistent/path/printer.cfg"));
    ::unlink(cfg.socketPath.c_str());
}

TEST(KlipperConfigLoading, LoadConfigFromConfigPath) {
    std::string configPath = "/tmp/tether_test_config2_" + std::to_string(getpid()) + ".cfg";
    {
        std::ofstream f(configPath);
        f << "[printer]\nkinematics: cartesian\n";
    }

    UdsServerConfig cfg;
    cfg.socketPath = "/tmp/tether_test_uds3_" + std::to_string(getpid());
    cfg.configFile = configPath;
    KlippyServer server(cfg);
    EXPECT_TRUE(server.loadConfig());
    auto& parser = server.configParser();
    EXPECT_TRUE(parser.hasSection("printer"));

    std::filesystem::remove(configPath);
    ::unlink(cfg.socketPath.c_str());
}
