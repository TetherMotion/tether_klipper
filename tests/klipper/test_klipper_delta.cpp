/**
 * @file test_klipper_delta.cpp
 * @brief Tests for tether::kinematics::DeltaPrinter: geometry, endstop
 *        adjust, and forward/inverse kinematics round-trips.
 *        (Ported from test_klipper_missing_features.cpp during facade
 *        test triage; facade-bound sections were removed.)
 */

#include <gtest/gtest.h>

#include "tether/kinematics/DeltaPrinter.hpp"

#include <cmath>

using namespace tether::kinematics;

TEST(KlipperDelta, DefaultGeometry) {
    DeltaPrinter delta;
    auto geo = delta.geometry();
    EXPECT_NEAR(geo.armLength, 250.0, 0.1);
    EXPECT_NEAR(geo.deltaRadius, 125.0, 0.1);
}

TEST(KlipperDelta, SetGeometry) {
    DeltaPrinter delta;
    DeltaGeometry geo;
    geo.armLength = 300.0;
    geo.deltaRadius = 150.0;
    geo.towerAngleA = 1.0;
    geo.towerAngleB = -1.0;
    geo.towerAngleC = 0.5;
    delta.setGeometry(geo);
    EXPECT_NEAR(delta.geometry().armLength, 300.0, 0.1);
    EXPECT_NEAR(delta.geometry().deltaRadius, 150.0, 0.1);
    EXPECT_NEAR(delta.geometry().towerAngleA, 1.0, 0.01);
}

TEST(KlipperDelta, SetEndstopAdjust) {
    DeltaPrinter delta;
    DeltaEndstopAdjust adj;
    adj.adjX = 0.1;
    adj.adjY = -0.2;
    adj.adjZ = 0.3;
    delta.setEndstopAdjust(adj);
    EXPECT_NEAR(delta.endstopAdjust().adjX, 0.1, 0.001);
    EXPECT_NEAR(delta.endstopAdjust().adjY, -0.2, 0.001);
    EXPECT_NEAR(delta.endstopAdjust().adjZ, 0.3, 0.001);
}

TEST(KlipperDelta, CartesianToTowerAtCenter) {
    DeltaPrinter delta;
    // At center (0, 0, 0), all towers should be at sqrt(armLength^2 - deltaRadius^2)
    auto towers = delta.forwardActuatorKinematics(0, 0, 0);
    double expected = std::sqrt(250.0 * 250.0 - 125.0 * 125.0);
    EXPECT_NEAR(towers[0], expected, 0.1);
    EXPECT_NEAR(towers[1], expected, 0.1);
    EXPECT_NEAR(towers[2], expected, 0.1);
}

TEST(KlipperDelta, CartesianToTowerWithEndstopAdjust) {
    DeltaPrinter delta;
    DeltaEndstopAdjust adj;
    adj.adjX = 1.0;
    adj.adjY = 2.0;
    adj.adjZ = 3.0;
    delta.setEndstopAdjust(adj);
    auto towers = delta.forwardActuatorKinematics(0, 0, 0);
    double baseExpected = std::sqrt(250.0 * 250.0 - 125.0 * 125.0);
    EXPECT_NEAR(towers[0], baseExpected + 1.0, 0.1);
    EXPECT_NEAR(towers[1], baseExpected + 2.0, 0.1);
    EXPECT_NEAR(towers[2], baseExpected + 3.0, 0.1);
}

TEST(KlipperDelta, TowerToCartesianRoundTrip) {
    DeltaPrinter delta;
    // Forward: Cartesian -> Tower
    double x = 10.0, y = 5.0, z = 50.0;
    auto towers = delta.forwardActuatorKinematics(x, y, z);
    // Inverse: Tower -> Cartesian
    auto cartesian = delta.inverseActuatorKinematics(towers[0], towers[1], towers[2]);
    EXPECT_NEAR(cartesian[0], x, 0.5);
    EXPECT_NEAR(cartesian[1], y, 0.5);
    EXPECT_NEAR(cartesian[2], z, 0.5);
}

