/**
 * @file test_klipper_rotary_delta.cpp
 * @brief Tests for tether::kinematics::RotaryDeltaPrinter: round-trip accuracy,
 *        known-position verification, and KinematicsTransform integration.
 *
 * The [rotary_delta] config-parsing tests were dropped with the facade
 * (settings()-dump coverage); master config coverage lives in
 * test_klipper_master_kinematics.cpp.
 */

#include <gtest/gtest.h>
#include "tether/kinematics/RotaryDeltaPrinter.hpp"
#include "tether/klipper/motion/MotionTranslator.hpp"

#include <cmath>

namespace kinematics = tether::kinematics;
namespace kmotion = tether::klipper::motion;

class RotaryDeltaTest : public ::testing::Test {
protected:
    kinematics::RotaryDeltaPrinter printer;

    void SetUp() override {
        kinematics::RotaryDeltaGeometry geo;
        geo.upperArmLength = 170.0;
        geo.forearmLength = 320.0;
        geo.baseRadius = 90.0;
        geo.effectorRadius = 24.0;
        geo.baseHeight = 0.0;
        printer.setGeometry(geo);
    }
};

// At the center (0,0), all three arms should have the same angle.
TEST_F(RotaryDeltaTest, CenterPositionSymmetric) {
    auto angles = printer.forwardActuatorKinematics(0.0, 0.0, -200.0);
    // All three angles should be equal (symmetric position).
    EXPECT_NEAR(angles[0], angles[1], 1e-6);
    EXPECT_NEAR(angles[1], angles[2], 1e-6);
}

// Round-trip: cartesian -> angles -> cartesian should recover the original.
TEST_F(RotaryDeltaTest, RoundTripCenter) {
    double x = 0.0, y = 0.0, z = -200.0;
    auto angles = printer.forwardActuatorKinematics(x, y, z);
    auto recovered = printer.inverseActuatorKinematics(angles[0], angles[1], angles[2]);
    EXPECT_NEAR(recovered[0], x, 0.1);
    EXPECT_NEAR(recovered[1], y, 0.1);
    EXPECT_NEAR(recovered[2], z, 0.1);
}

TEST_F(RotaryDeltaTest, RoundTripOffset) {
    double x = 30.0, y = 20.0, z = -180.0;
    auto angles = printer.forwardActuatorKinematics(x, y, z);
    auto recovered = printer.inverseActuatorKinematics(angles[0], angles[1], angles[2]);
    EXPECT_NEAR(recovered[0], x, 0.5);
    EXPECT_NEAR(recovered[1], y, 0.5);
    EXPECT_NEAR(recovered[2], z, 0.5);
}

TEST_F(RotaryDeltaTest, RoundTripFarOffset) {
    double x = 50.0, y = -40.0, z = -150.0;
    auto angles = printer.forwardActuatorKinematics(x, y, z);
    auto recovered = printer.inverseActuatorKinematics(angles[0], angles[1], angles[2]);
    EXPECT_NEAR(recovered[0], x, 1.0);
    EXPECT_NEAR(recovered[1], y, 1.0);
    EXPECT_NEAR(recovered[2], z, 1.0);
}

// Different Z heights should produce different angles.
TEST_F(RotaryDeltaTest, DifferentZProducesDifferentAngles) {
    auto a1 = printer.forwardActuatorKinematics(0.0, 0.0, -100.0);
    auto a2 = printer.forwardActuatorKinematics(0.0, 0.0, -300.0);
    // Lower Z (more negative) should produce different angles than higher Z.
    EXPECT_NE(a1[0], a2[0]);
}

// MotionTranslator integration: RotaryDelta kinematics should use the printer.
TEST_F(RotaryDeltaTest, MotionTranslatorUsesRotaryDelta) {
    kmotion::KinematicsTransform kt;
    kt.setKinematics(kinematics::PrinterKinematics::RotaryDelta);
    kt.setRotaryDeltaPrinter(&printer);

    auto stepperPos = kt.forwardActuatorKinematics(10.0, 5.0, -200.0);
    auto recovered = kt.inverseActuatorKinematics(stepperPos[0], stepperPos[1], stepperPos[2]);

    EXPECT_NEAR(recovered[0], 10.0, 0.5);
    EXPECT_NEAR(recovered[1], 5.0, 0.5);
    EXPECT_NEAR(recovered[2], -200.0, 0.5);
}

// Endstop adjustment should shift the angles.
TEST_F(RotaryDeltaTest, EndstopAdjustmentShiftsAngles) {
    kinematics::RotaryDeltaEndstopAdjust adj;
    adj.adjA = 0.1; // ~5.7° offset on tower A
    printer.setEndstopAdjust(adj);

    auto angles = printer.forwardActuatorKinematics(0.0, 0.0, -200.0);
    // Tower A angle should differ from B and C by the adjustment.
    EXPECT_NEAR(angles[0] - angles[1], 0.1, 1e-6);
    EXPECT_NEAR(angles[0] - angles[2], 0.1, 1e-6);
}
