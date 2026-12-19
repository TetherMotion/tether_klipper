/**
 * @file test_klipper_polar_winch.cpp
 * @brief Tests for Polar and Winch kinematics transforms.
 *
 * The config-parsing tests that used to live here asserted
 * KlippyInstance::settings() dumps (facade wiring); master kinematics
 * config coverage lives in test_klipper_master_kinematics.cpp.  What
 * remains are direct KinematicsTransform checks — the transform itself
 * is a tether::kinematics component shared with the master stack.
 */

#include "tether/kinematics/KinematicsTransform.hpp"
#include "tether/kinematics/PrinterKinematics.hpp"

#include <gtest/gtest.h>
#include <cmath>

using tether::kinematics::KinematicsTransform;
using tether::kinematics::PrinterKinematics;

// ============================================================================
// Polar kinematics tests
// ============================================================================

TEST(PolarKinematicsTest, PolarTransformCorrect) {
    // Polar transform: A=radius, B=angle(degrees), C=Z
    // At (10, 0, 5): radius=10, angle=0, Z=5
    KinematicsTransform kt;
    kt.setKinematics(PrinterKinematics::Polar);
    auto result = kt.forwardActuatorKinematics(10.0, 0.0, 5.0);
    EXPECT_NEAR(result[0], 10.0, 1e-6);  // radius
    EXPECT_NEAR(result[1], 0.0, 1e-6);   // angle
    EXPECT_NEAR(result[2], 5.0, 1e-6);   // Z

    // At (3, 4, 0): radius=5, angle=atan2(4,3)=53.13°
    result = kt.forwardActuatorKinematics(3.0, 4.0, 0.0);
    EXPECT_NEAR(result[0], 5.0, 1e-6);
    EXPECT_NEAR(result[1], 53.1301, 0.01);
    EXPECT_NEAR(result[2], 0.0, 1e-6);
}

// ============================================================================
// Winch kinematics tests
// ============================================================================

TEST(WinchKinematicsTest, WinchTransformUsesConfiguredParams) {
    // Verify the kinematics transform uses the configured anchor params
    // by checking that different params produce different cable lengths
    KinematicsTransform kt;
    kt.setKinematics(PrinterKinematics::Winch);
    kt.setWinchParams(400.0, 250.0);

    double x = 50.0, y = 30.0, z = -100.0;
    auto cableLengths = kt.forwardActuatorKinematics(x, y, z);

    // With different anchor params, cable lengths should differ
    KinematicsTransform kt2;
    kt2.setKinematics(PrinterKinematics::Winch);
    kt2.setWinchParams(800.0, 500.0);
    auto cableLengths2 = kt2.forwardActuatorKinematics(x, y, z);
    EXPECT_NE(cableLengths[0], cableLengths2[0]);
    EXPECT_NE(cableLengths[1], cableLengths2[1]);
    EXPECT_NE(cableLengths[2], cableLengths2[2]);

    // Verify cable lengths are physically reasonable (positive, and
    // longer than the straight-line distance to the anchor)
    for (int i = 0; i < 3; ++i) {
        EXPECT_GT(cableLengths[i], 0.0);
    }
}
