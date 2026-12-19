/**
 * @file test_klipper_e3_features.cpp
 * @brief Tests for E3 features: kinematics transforms, Spoolman proxy
 *        endpoints, and MotionTranslator kinematics wiring.
 */

#include "tether/klipper/klippy/KlippyServer.hpp"
#include "tether/klipper/motion/MotionTranslator.hpp"
#include "tether/kinematics/PrinterKinematics.hpp"
#include "tether/klipper/config/ConfigParser.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <filesystem>
#include <string>
#include <vector>

using namespace tether::klipper::klippy;
using namespace tether::klipper::motion;
using namespace tether::klipper::config;
using namespace tether::kinematics;

// ============================================================================
// Helper: create a unique socket path
// ============================================================================
static std::string uniqueSocketPath() {
    return "/tmp/tether_test_e3_" + std::to_string(getpid()) + ".sock";
}

// ============================================================================
// E3: KinematicsTransform tests
// ============================================================================

class E3KinematicsTest : public ::testing::Test {};

TEST_F(E3KinematicsTest, CartesianIdentity) {
    KinematicsTransform kt;
    kt.setKinematics(PrinterKinematics::Cartesian);
    auto result = kt.forwardActuatorKinematics(10.0, 20.0, 30.0);
    EXPECT_NEAR(result[0], 10.0, 1e-9);
    EXPECT_NEAR(result[1], 20.0, 1e-9);
    EXPECT_NEAR(result[2], 30.0, 1e-9);
}

TEST_F(E3KinematicsTest, CartesianInverseIdentity) {
    KinematicsTransform kt;
    auto result = kt.inverseActuatorKinematics(10.0, 20.0, 30.0);
    EXPECT_NEAR(result[0], 10.0, 1e-9);
    EXPECT_NEAR(result[1], 20.0, 1e-9);
    EXPECT_NEAR(result[2], 30.0, 1e-9);
}

TEST_F(E3KinematicsTest, CoreXYForward) {
    KinematicsTransform kt;
    kt.setKinematics(PrinterKinematics::CoreXY);
    auto result = kt.forwardActuatorKinematics(100.0, 50.0, 10.0);
    // A = X + Y = 150, B = X - Y = 50, C = Z = 10
    EXPECT_NEAR(result[0], 150.0, 1e-9);
    EXPECT_NEAR(result[1], 50.0, 1e-9);
    EXPECT_NEAR(result[2], 10.0, 1e-9);
}

TEST_F(E3KinematicsTest, CoreXYInverse) {
    KinematicsTransform kt;
    kt.setKinematics(PrinterKinematics::CoreXY);
    auto result = kt.inverseActuatorKinematics(150.0, 50.0, 10.0);
    // X = (A + B) / 2 = 100, Y = (A - B) / 2 = 50, Z = C = 10
    EXPECT_NEAR(result[0], 100.0, 1e-9);
    EXPECT_NEAR(result[1], 50.0, 1e-9);
    EXPECT_NEAR(result[2], 10.0, 1e-9);
}

TEST_F(E3KinematicsTest, CoreXYRoundTrip) {
    KinematicsTransform kt;
    kt.setKinematics(PrinterKinematics::CoreXY);
    double x = 73.5, y = -42.3, z = 15.7;
    auto fwd = kt.forwardActuatorKinematics(x, y, z);
    auto inv = kt.inverseActuatorKinematics(fwd[0], fwd[1], fwd[2]);
    EXPECT_NEAR(inv[0], x, 1e-9);
    EXPECT_NEAR(inv[1], y, 1e-9);
    EXPECT_NEAR(inv[2], z, 1e-9);
}

TEST_F(E3KinematicsTest, CoreXZForward) {
    KinematicsTransform kt;
    kt.setKinematics(PrinterKinematics::CoreXZ);
    auto result = kt.forwardActuatorKinematics(100.0, 50.0, 30.0);
    // A = X + Z = 130, B = X - Z = 70, C = Y = 50
    EXPECT_NEAR(result[0], 130.0, 1e-9);
    EXPECT_NEAR(result[1], 70.0, 1e-9);
    EXPECT_NEAR(result[2], 50.0, 1e-9);
}

TEST_F(E3KinematicsTest, CoreXZInverse) {
    KinematicsTransform kt;
    kt.setKinematics(PrinterKinematics::CoreXZ);
    auto result = kt.inverseActuatorKinematics(130.0, 70.0, 50.0);
    EXPECT_NEAR(result[0], 100.0, 1e-9);
    EXPECT_NEAR(result[1], 50.0, 1e-9);
    EXPECT_NEAR(result[2], 30.0, 1e-9);
}

TEST_F(E3KinematicsTest, CoreYZForward) {
    KinematicsTransform kt;
    kt.setKinematics(PrinterKinematics::CoreYZ);
    auto result = kt.forwardActuatorKinematics(100.0, 50.0, 30.0);
    // A = Y + Z = 80, B = Y - Z = 20, C = X = 100
    EXPECT_NEAR(result[0], 80.0, 1e-9);
    EXPECT_NEAR(result[1], 20.0, 1e-9);
    EXPECT_NEAR(result[2], 100.0, 1e-9);
}

TEST_F(E3KinematicsTest, CoreYZInverse) {
    KinematicsTransform kt;
    kt.setKinematics(PrinterKinematics::CoreYZ);
    auto result = kt.inverseActuatorKinematics(80.0, 20.0, 100.0);
    EXPECT_NEAR(result[0], 100.0, 1e-9);
    EXPECT_NEAR(result[1], 50.0, 1e-9);
    EXPECT_NEAR(result[2], 30.0, 1e-9);
}

TEST_F(E3KinematicsTest, DeltaForwardAtCenter) {
    KinematicsTransform kt;
    kt.setKinematics(PrinterKinematics::Delta);
    DeltaPrinter dp;
    DeltaGeometry geo;
    geo.deltaRadius = 100.0;
    geo.armLength = 200.0;
    dp.setGeometry(geo);
    kt.setDeltaPrinter(&dp);
    // At center (0, 0, 0), all towers should be equal
    auto result = kt.forwardActuatorKinematics(0.0, 0.0, 0.0);
    EXPECT_NEAR(result[0], result[1], 1e-6);
    EXPECT_NEAR(result[1], result[2], 1e-6);
}

TEST_F(E3KinematicsTest, DeltaRoundTrip) {
    KinematicsTransform kt;
    kt.setKinematics(PrinterKinematics::Delta);
    DeltaPrinter dp;
    DeltaGeometry geo;
    geo.deltaRadius = 100.0;
    geo.armLength = 200.0;
    dp.setGeometry(geo);
    kt.setDeltaPrinter(&dp);
    double x = 30.0, y = 20.0, z = 100.0;
    auto fwd = kt.forwardActuatorKinematics(x, y, z);
    auto inv = kt.inverseActuatorKinematics(fwd[0], fwd[1], fwd[2]);
    EXPECT_NEAR(inv[0], x, 1e-4);
    EXPECT_NEAR(inv[1], y, 1e-4);
    EXPECT_NEAR(inv[2], z, 1e-4);
}

TEST_F(E3KinematicsTest, GetKinematicsType) {
    KinematicsTransform kt;
    EXPECT_EQ(kt.kinematics(), PrinterKinematics::Cartesian);
    kt.setKinematics(PrinterKinematics::CoreXY);
    EXPECT_EQ(kt.kinematics(), PrinterKinematics::CoreXY);
    kt.setKinematics(PrinterKinematics::Delta);
    EXPECT_EQ(kt.kinematics(), PrinterKinematics::Delta);
}

// ============================================================================
// E3: MotionTranslator with kinematics tests
// ============================================================================

TEST_F(E3KinematicsTest, MotionTranslatorAcceptsKinematics) {
    std::array<AxisConfig, 4> configs = {{
        {80.0, false}, {80.0, false}, {400.0, false}, {500.0, false}
    }};
    std::array<uint8_t, 4> oids = {0, 1, 2, 3};
    MotionTranslator<4> mt(configs, oids);
    KinematicsTransform kt;
    kt.setKinematics(PrinterKinematics::CoreXY);
    mt.setKinematicsTransform(kt);
    EXPECT_EQ(mt.kinematicsTransform().kinematics(), PrinterKinematics::CoreXY);
}

// ============================================================================
// E3: Spoolman proxy tests
// ============================================================================

class E3SpoolmanTest : public ::testing::Test {
protected:
    void SetUp() override {
        socketPath = uniqueSocketPath();
        UdsServerConfig udsCfg;
        udsCfg.socketPath = socketPath;
        server = std::make_unique<KlippyServer>(udsCfg);
    }

    void TearDown() override {
        server.reset();
        ::unlink(socketPath.c_str());
    }

    std::string socketPath;
    std::unique_ptr<KlippyServer> server;
};

TEST_F(E3SpoolmanTest, ProxyReturnsNotConnectedWhenUrlEmpty) {
    // Without setting spoolman URL, proxy should return not_connected
    JsonValue params(std::map<std::string, JsonValue>{
        {"path", JsonValue(std::string("/spool"))}
    });
    // Call the spoolman proxy endpoint
    auto response = server->callEndpoint("spoolman/proxy", params);
    ASSERT_TRUE(response.isObject());
    const auto* result = response.find("result");
    ASSERT_NE(result, nullptr);
    ASSERT_TRUE(result->isObject());
    const auto* status = result->find("status");
    ASSERT_NE(status, nullptr);
    ASSERT_TRUE(status->isString());
    EXPECT_EQ(status->asString(), "not_connected");
}

TEST_F(E3SpoolmanTest, ProxyUrlConfigured) {
    UdsServerConfig udsCfg;
    udsCfg.socketPath = uniqueSocketPath() + "_2";
    udsCfg.spoolmanUrl = "http://localhost:8080";
    auto s = std::make_unique<KlippyServer>(udsCfg);
    s->callEndpoint("spoolman/info", JsonValue(std::map<std::string, JsonValue>{}));
    // Just verify it doesn't crash; the URL is stored internally
    SUCCEED();
    ::unlink(udsCfg.socketPath.c_str());
}

TEST_F(E3SpoolmanTest, SetSpoolmanConnected) {
    server->setSpoolmanConnected(true, "http://localhost:8080");
    // Verify info endpoint reflects connection
    auto response = server->callEndpoint("spoolman/info",
        JsonValue(std::map<std::string, JsonValue>{}));
    ASSERT_TRUE(response.isObject());
    const auto* result = response.find("result");
    ASSERT_NE(result, nullptr);
    ASSERT_TRUE(result->isObject());
    const auto* connected = result->find("connected");
    ASSERT_NE(connected, nullptr);
    ASSERT_TRUE(connected->isBool());
    EXPECT_TRUE(connected->asBool());
}