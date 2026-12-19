/**
 * @file test_klipper_e4_wiring.cpp
 * @brief Tests for hybrid and niche printer kinematics transforms
 *        (HybridCoreXY/XZ, Polar, Winch, RotaryDelta).
 *        (Reduced during facade test triage: KlippyInstance-bound
 *        registration/motion/gcode sections were removed; the pure
 *        tether::kinematics coverage is kept.)
 */

#include <gtest/gtest.h>

#include "tether/kinematics/KinematicsTransform.hpp"
#include "tether/kinematics/RotaryDeltaPrinter.hpp"
#include "tether/kinematics/PrinterKinematics.hpp"

#include <cmath>

using namespace tether::kinematics;

// ============================================================================
// E4: Hybrid kinematics transform tests
// ============================================================================

class E4HybridKinematicsTest : public ::testing::Test {};

TEST_F(E4HybridKinematicsTest, HybridCoreXYForward) {
    KinematicsTransform kt;
    kt.setKinematics(PrinterKinematics::HybridCoreXY);
    auto result = kt.forwardActuatorKinematics(100, 50, 10);
    // A = X + Y = 150, B = X - Y = 50, C = Z = 10
    EXPECT_NEAR(result[0], 150, 1e-9);
    EXPECT_NEAR(result[1], 50, 1e-9);
    EXPECT_NEAR(result[2], 10, 1e-9);
}

TEST_F(E4HybridKinematicsTest, HybridCoreXYInverse) {
    KinematicsTransform kt;
    kt.setKinematics(PrinterKinematics::HybridCoreXY);
    auto result = kt.inverseActuatorKinematics(150, 50, 10);
    // X = (A + B) / 2 = 100, Y = (A - B) / 2 = 50, Z = C = 10
    EXPECT_NEAR(result[0], 100, 1e-9);
    EXPECT_NEAR(result[1], 50, 1e-9);
    EXPECT_NEAR(result[2], 10, 1e-9);
}

TEST_F(E4HybridKinematicsTest, HybridCoreXYRoundTrip) {
    KinematicsTransform kt;
    kt.setKinematics(PrinterKinematics::HybridCoreXY);
    for (double x : {0.0, 50.0, -30.0, 100.0}) {
        for (double y : {0.0, 25.0, -15.0, 80.0}) {
            auto stepper = kt.forwardActuatorKinematics(x, y, 10);
            auto cart = kt.inverseActuatorKinematics(stepper[0], stepper[1], stepper[2]);
            EXPECT_NEAR(cart[0], x, 1e-9);
            EXPECT_NEAR(cart[1], y, 1e-9);
            EXPECT_NEAR(cart[2], 10, 1e-9);
        }
    }
}

TEST_F(E4HybridKinematicsTest, HybridCoreXZForward) {
    KinematicsTransform kt;
    kt.setKinematics(PrinterKinematics::HybridCoreXZ);
    auto result = kt.forwardActuatorKinematics(100, 50, 30);
    // A = X + Z = 130, B = X - Z = 70, C = Y = 50
    EXPECT_NEAR(result[0], 130, 1e-9);
    EXPECT_NEAR(result[1], 70, 1e-9);
    EXPECT_NEAR(result[2], 50, 1e-9);
}

TEST_F(E4HybridKinematicsTest, HybridCoreXZInverse) {
    KinematicsTransform kt;
    kt.setKinematics(PrinterKinematics::HybridCoreXZ);
    auto result = kt.inverseActuatorKinematics(130, 70, 50);
    // X = (A + B) / 2 = 100, Y = C = 50, Z = (A - B) / 2 = 30
    EXPECT_NEAR(result[0], 100, 1e-9);
    EXPECT_NEAR(result[1], 50, 1e-9);
    EXPECT_NEAR(result[2], 30, 1e-9);
}

TEST_F(E4HybridKinematicsTest, HybridCoreXZRoundTrip) {
    KinematicsTransform kt;
    kt.setKinematics(PrinterKinematics::HybridCoreXZ);
    for (double x : {0.0, 50.0, -30.0}) {
        for (double z : {0.0, 25.0, -15.0}) {
            auto stepper = kt.forwardActuatorKinematics(x, 50, z);
            auto cart = kt.inverseActuatorKinematics(stepper[0], stepper[1], stepper[2]);
            EXPECT_NEAR(cart[0], x, 1e-9);
            EXPECT_NEAR(cart[2], z, 1e-9);
        }
    }
}

// ============================================================================
// E4: Niche kinematics transform tests (RotaryDelta, Polar, Winch)
// ============================================================================

class E4NicheKinematicsTest : public ::testing::Test {};

TEST_F(E4NicheKinematicsTest, PolarForward) {
    KinematicsTransform kt;
    kt.setKinematics(PrinterKinematics::Polar);
    auto result = kt.forwardActuatorKinematics(100, 0, 10);
    // radius = 100, angle = 0, z = 10
    EXPECT_NEAR(result[0], 100, 1e-9);
    EXPECT_NEAR(result[1], 0, 1e-9);
    EXPECT_NEAR(result[2], 10, 1e-9);
}

TEST_F(E4NicheKinematicsTest, PolarForward45deg) {
    KinematicsTransform kt;
    kt.setKinematics(PrinterKinematics::Polar);
    auto result = kt.forwardActuatorKinematics(10, 10, 5);
    // radius = sqrt(200) ~ 14.14, angle = 45
    EXPECT_NEAR(result[0], std::sqrt(200.0), 1e-9);
    EXPECT_NEAR(result[1], 45.0, 1e-9);
    EXPECT_NEAR(result[2], 5, 1e-9);
}

TEST_F(E4NicheKinematicsTest, WinchForward) {
    KinematicsTransform kt;
    kt.setKinematics(PrinterKinematics::Winch);
    auto result = kt.forwardActuatorKinematics(0, 0, 0);
    // All cable lengths should be equal (distance from center to each anchor + height)
    // Anchor at (500, 0), height 300: length = sqrt(500^2 + 300^2) = sqrt(340000)
    double expectedLen = std::sqrt(500.0*500.0 + 300.0*300.0);
    EXPECT_NEAR(result[0], expectedLen, 1e-6);
    EXPECT_NEAR(result[1], expectedLen, 1e-6);
    EXPECT_NEAR(result[2], expectedLen, 1e-6);
}

TEST_F(E4NicheKinematicsTest, RotaryDeltaForwardAtCenter) {
    KinematicsTransform kt;
    kt.setKinematics(PrinterKinematics::RotaryDelta);
    RotaryDeltaPrinter rdp;
    RotaryDeltaGeometry geo;
    geo.upperArmLength = 170.0;
    geo.forearmLength = 320.0;
    geo.baseRadius = 90.0;
    geo.effectorRadius = 24.0;
    geo.baseHeight = 0.0;
    rdp.setGeometry(geo);
    kt.setRotaryDeltaPrinter(&rdp);
    auto result = kt.forwardActuatorKinematics(0, 0, -200);
    // At center, all arm angles should be equal
    EXPECT_NEAR(result[0], result[1], 1e-9);
    EXPECT_NEAR(result[1], result[2], 1e-9);
}
