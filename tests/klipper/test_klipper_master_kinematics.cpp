// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_master_kinematics.cpp
 * @brief KLIPPY-060 — master kinematics parity: forward/inverse transforms,
 *        stepper sets, axis limits and homed-state tracking for every
 *        klippy/kinematics module (cartesian, corexy, corexz, hybrid
 *        corexy/corexz, generic_cartesian, none, delta, rotary_delta,
 *        deltesian, polar, winch).
 *
 * The tests drive the real master Kinematics objects built by ToolHead
 * over the loopback MCU fixture, so config parsing, rail construction and
 * itersolve wiring are exercised along with the transforms.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "master_mcu_fixture.hpp"

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Homing.hpp"
#include "tether/klipper/host/kinematics/IDEXModes.hpp"
#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/motion/Move.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;

namespace {

std::string toolheadSection(const std::string& kinematics)
{
    return "[mcu]\nserial = /tmp/klipper_homing_test\n\n"
           "[printer]\n"
           "kinematics = " + kinematics + "\n"
           "max_velocity = 200\n"
           "max_accel = 2000\n"
           "max_z_velocity = 50\n"
           "max_z_accel = 200\n";
}

/// One stepper section with explicit pins (the device dict enumerates
/// PC0-PC15 only) and a generous travel range.
std::string stepper(const std::string& name, int stepPin, int dirPin,
                    bool withEndstop = true, double posMax = 200.,
                    double endstop = 0.)
{
    std::string s = "[" + name + "]\n" +
                    "step_pin = mcu:PC" + std::to_string(stepPin) + "\n" +
                    "dir_pin = mcu:PC" + std::to_string(dirPin) + "\n" +
                    "rotation_distance = 40\n"
                    "microsteps = 16\n"
                    "full_steps_per_rotation = 200\n"
                    "position_min = 0\n"
                    "position_max = " + std::to_string(posMax) + "\n";
    if (withEndstop)
        s += "endstop_pin = mcu:PC" + std::to_string(stepPin + 8) + "\n" +
             "position_endstop = " + std::to_string(endstop) + "\n"
             "homing_positive_dir = false\n"
             "homing_speed = 100\n"
             "homing_retract_dist = 2\n";
    return s;
}

struct KinFixture {
    explicit KinFixture(const std::string& config) : f(config)
    {
        toolhead = f.makeToolHead({});
        kin = toolhead->getKinematics();
    }

    std::vector<double> calc(const StepperPositions& sp)
    {
        return kin->calcPosition(sp);
    }

    GcodeDispatch* gcode()
    {
        return dynamic_cast<GcodeDispatch*>(
            f.printer->lookupObject("gcode", nullptr).get());
    }

    PrinterHoming* homing()
    {
        return dynamic_cast<PrinterHoming*>(
            f.printer->lookupObject("homing", nullptr).get());
    }

    /// Run G28 (all axes) and wait for the homing task to finish.
    void homeAll()
    {
        f.printer->sendEvent("klippy:ready");
        f.pump(0.01);
        gcode()->processCommands({"G28"}, false);
        f.runUntil([&] {
            auto* ph = homing();
            return ph == nullptr || !ph->homingBusy();
        });
        f.pump(0.02);
    }

    std::string homedAxes()
    {
        StatusMap st = kin->getStatus(0.);
        const auto* s =
            std::get_if<std::string>(&st.items.at("homed_axes").data);
        return s ? *s : std::string("<missing>");
    }

    HomingFixture f;
    std::shared_ptr<ToolHead> toolhead;
    Kinematics* kin = nullptr;
};

// ---------------------------------------------------------------------------
// Cartesian
// ---------------------------------------------------------------------------

TEST(KinematicsMaster, CartesianForwardIsIdentity)
{
    KinFixture fx(toolheadSection("cartesian") +
                  stepper("stepper_x", 0, 1) + stepper("stepper_y", 2, 3) +
                  stepper("stepper_z", 4, 5));
    EXPECT_EQ(fx.kin->getSteppers().size(), 3u);

    const auto p = fx.calc(
        {{"stepper_x", 10.}, {"stepper_y", 20.}, {"stepper_z", 5.}});
    ASSERT_EQ(p.size(), 3u);
    EXPECT_DOUBLE_EQ(p[0], 10.);
    EXPECT_DOUBLE_EQ(p[1], 20.);
    EXPECT_DOUBLE_EQ(p[2], 5.);
}

TEST(KinematicsMaster, CartesianSetPositionTracksHomedAxes)
{
    KinFixture fx(toolheadSection("cartesian") +
                  stepper("stepper_x", 0, 1) + stepper("stepper_y", 2, 3) +
                  stepper("stepper_z", 4, 5));
    StatusMap st = fx.kin->getStatus(0.);
    ASSERT_TRUE(st.items.count("homed_axes"));
    EXPECT_EQ(std::get<std::string>(st.items.at("homed_axes").data), "");

    fx.kin->setPosition({10., 20., 5., 0.}, "xy");
    st = fx.kin->getStatus(0.);
    EXPECT_EQ(std::get<std::string>(st.items.at("homed_axes").data), "xy");

    fx.kin->clearHomingState("x");
    st = fx.kin->getStatus(0.);
    EXPECT_EQ(std::get<std::string>(st.items.at("homed_axes").data), "y");
}

// ---------------------------------------------------------------------------
// CoreXY / CoreXZ
// ---------------------------------------------------------------------------

TEST(KinematicsMaster, CoreXYForwardHalvesDiagonalCoordinates)
{
    KinFixture fx(toolheadSection("corexy") + stepper("stepper_x", 0, 1) +
                  stepper("stepper_y", 2, 3) + stepper("stepper_z", 4, 5));
    EXPECT_EQ(fx.kin->getSteppers().size(), 3u);

    // Upstream corexy: x = 0.5*(a+b), y = 0.5*(a-b).
    const auto p = fx.calc(
        {{"stepper_x", 30.}, {"stepper_y", -10.}, {"stepper_z", 5.}});
    ASSERT_EQ(p.size(), 3u);
    EXPECT_DOUBLE_EQ(p[0], 10.);
    EXPECT_DOUBLE_EQ(p[1], 20.);
    EXPECT_DOUBLE_EQ(p[2], 5.);
}

TEST(KinematicsMaster, CoreXYInverseMapsCartesianToDiagonals)
{
    KinFixture fx(toolheadSection("corexy") + stepper("stepper_x", 0, 1) +
                  stepper("stepper_y", 2, 3) + stepper("stepper_z", 4, 5));
    fx.kin->setPosition({10., 20., 5., 0.}, "xyz");
    // Upstream corexy set_position pushes the cartesian position into
    // both diagonal rails, so the commanded stepper positions become the
    // diagonals x+y and x-y.
    auto steppers = fx.kin->getSteppers();
    ASSERT_EQ(steppers.size(), 3u);

    EXPECT_NEAR(steppers[0]->getCommandedPosition(), 30., 1e-9);
    EXPECT_NEAR(steppers[1]->getCommandedPosition(), -10., 1e-9);
    EXPECT_NEAR(steppers[2]->getCommandedPosition(), 5., 1e-9);
    // ... and the forward transform recovers the cartesian position.
    StepperPositions sp;
    for (auto* st : steppers)
        sp[st->getName()] = st->getCommandedPosition();
    const auto p = fx.calc(sp);
    EXPECT_NEAR(p[0], 10., 1e-9);
    EXPECT_NEAR(p[1], 20., 1e-9);
    EXPECT_NEAR(p[2], 5., 1e-9);
}

TEST(KinematicsMaster, CoreXZForwardUsesXZDiagonals)
{
    KinFixture fx(toolheadSection("corexz") + stepper("stepper_x", 0, 1) +
                  stepper("stepper_y", 2, 3) + stepper("stepper_z", 4, 5));
    EXPECT_EQ(fx.kin->getSteppers().size(), 3u);

    // Upstream corexz: x = 0.5*(a+b), z = 0.5*(a-b), y = c.
    const auto p = fx.calc(
        {{"stepper_x", 30.}, {"stepper_y", 7.}, {"stepper_z", 10.}});
    ASSERT_EQ(p.size(), 3u);
    EXPECT_DOUBLE_EQ(p[0], 20.);
    EXPECT_DOUBLE_EQ(p[1], 7.);
    EXPECT_DOUBLE_EQ(p[2], 10.);
}

// ---------------------------------------------------------------------------
// Hybrid CoreXY / CoreXZ
// ---------------------------------------------------------------------------

TEST(KinematicsMaster, HybridCoreXYForwardUsesSeparateZ)
{
    // Upstream hybrid_corexy: rails are stepper_x (single, the corexy
    // diagonal motor) + stepper_y (multi, cartesian y) + stepper_z.
    KinFixture fx(toolheadSection("hybrid_corexy") +
                  stepper("stepper_x", 0, 1) + stepper("stepper_y", 2, 3) +
                  stepper("stepper_z", 4, 5));
    EXPECT_EQ(fx.kin->getSteppers().size(), 3u);

    // Upstream: [pos[0] + pos[1], pos[1], pos[2]].
    const auto p = fx.calc(
        {{"stepper_x", 10.}, {"stepper_y", 20.}, {"stepper_z", 5.}});
    ASSERT_EQ(p.size(), 3u);
    EXPECT_DOUBLE_EQ(p[0], 30.);
    EXPECT_DOUBLE_EQ(p[1], 20.);
    EXPECT_DOUBLE_EQ(p[2], 5.);
}

TEST(KinematicsMaster, HybridCoreXZForwardUsesSeparateY)
{
    KinFixture fx(toolheadSection("hybrid_corexz") +
                  stepper("stepper_x", 0, 1) + stepper("stepper_y", 2, 3) +
                  stepper("stepper_z", 4, 5));
    EXPECT_EQ(fx.kin->getSteppers().size(), 3u);

    // Upstream hybrid_corexz: [pos[0] + pos[2], pos[1], pos[2]].
    const auto p = fx.calc(
        {{"stepper_x", 10.}, {"stepper_y", 7.}, {"stepper_z", 20.}});
    ASSERT_EQ(p.size(), 3u);
    EXPECT_DOUBLE_EQ(p[0], 30.);
    EXPECT_DOUBLE_EQ(p[1], 7.);
    EXPECT_DOUBLE_EQ(p[2], 20.);
}

// ---------------------------------------------------------------------------
// None kinematics
// ---------------------------------------------------------------------------

TEST(KinematicsMaster, NoneHasNoSteppersAndZeroPosition)
{
    KinFixture fx(toolheadSection("none"));
    EXPECT_TRUE(fx.kin->getSteppers().empty());
    const auto p = fx.calc({});
    ASSERT_EQ(p.size(), 3u);
    EXPECT_DOUBLE_EQ(p[0], 0.);
    EXPECT_DOUBLE_EQ(p[1], 0.);
    EXPECT_DOUBLE_EQ(p[2], 0.);
}

// ---------------------------------------------------------------------------
// Generic cartesian
// ---------------------------------------------------------------------------

TEST(KinematicsMaster, GenericCartesianMapsConfiguredCarriages)
{
    // Upstream generic_cartesian: [carriage <name>] holds the axis choice
    // and the rail limits/endstop; [stepper <name>] holds the motor pins
    // plus a `carriages` expression referencing the carriage(s) it moves.
    auto carriage = [](char axis, int endstopPin) {
        return std::string("[carriage ") + axis + "]\n" +
               "axis = " + axis + "\n" +
               "endstop_pin = mcu:PC" + std::to_string(endstopPin) + "\n" +
               "position_endstop = 0\n"
               "position_min = 0\n"
               "position_max = 200\n"
               "homing_positive_dir = false\n"
               "homing_speed = 100\n";
    };
    auto motor = [](char axis, int stepPin) {
        return std::string("[stepper s") + axis + "]\n" +
               "carriages = " + axis + "\n" +
               "step_pin = mcu:PC" + std::to_string(stepPin) + "\n" +
               "dir_pin = mcu:PC" + std::to_string(stepPin + 1) + "\n" +
               "rotation_distance = 40\n"
               "microsteps = 16\n"
               "full_steps_per_rotation = 200\n";
    };
    std::string cfg = toolheadSection("generic_cartesian") +
                      carriage('x', 8) + carriage('y', 10) +
                      carriage('z', 12) + motor('x', 0) + motor('y', 2) +
                      motor('z', 4);

    KinFixture fx(cfg);
    EXPECT_EQ(fx.kin->getSteppers().size(), 3u);

    const auto p = fx.calc(
        {{"stepper sx", 10.}, {"stepper sy", 20.}, {"stepper sz", 5.}});
    ASSERT_EQ(p.size(), 3u);
    EXPECT_NEAR(p[0], 10., 1e-9);
    EXPECT_NEAR(p[1], 20., 1e-9);
    EXPECT_NEAR(p[2], 5., 1e-9);
}

// ---------------------------------------------------------------------------
// Delta
// ---------------------------------------------------------------------------

TEST(KinematicsMaster, DeltaForwardAtCenter)
{
    // Upstream delta: [stepper_a/b/c] towers, delta_radius + arm_length.
    auto tower = [](char t, int stepPin) {
        return std::string("[stepper_") + t + "]\n" +
               "step_pin = mcu:PC" + std::to_string(stepPin) + "\n" +
               "dir_pin = mcu:PC" + std::to_string(stepPin + 1) + "\n" +
               "rotation_distance = 40\n"
               "microsteps = 16\n"
               "full_steps_per_rotation = 200\n"
               "position_min = 0\n"
               "position_max = 400\n"
               "endstop_pin = mcu:PC" + std::to_string(stepPin + 8) + "\n"
               "position_endstop = 200\n"
               "arm_length = 300\n"
               "homing_speed = 50\n";
    };
    std::string cfg =
        "[mcu]\nserial = /tmp/klipper_homing_test\n\n"
        "[printer]\n"
        "kinematics = delta\n"
        "max_velocity = 200\n"
        "max_accel = 2000\n"
        "delta_radius = 100\n"
        // The delta retract after homing targets home_z - retract_dist;
        // the default minimum_z_position of 0 rejects it.
        "minimum_z_position = -20\n" +
        tower('a', 0) + tower('b', 2) + tower('c', 4);

    KinFixture fx(cfg);
    EXPECT_EQ(fx.kin->getSteppers().size(), 3u);

    // Equal tower heights put the effector on the Z axis at the center.
    const auto p = fx.calc(
        {{"stepper_a", 200.}, {"stepper_b", 200.}, {"stepper_c", 200.}});
    ASSERT_EQ(p.size(), 3u);
    EXPECT_NEAR(p[0], 0., 1e-6);
    EXPECT_NEAR(p[1], 0., 1e-6);
    const double arm2 = 300. * 300., r2 = 100. * 100.;
    EXPECT_NEAR(p[2], 200. - std::sqrt(arm2 - r2), 1e-6);
}

// ---------------------------------------------------------------------------
// Polar
// ---------------------------------------------------------------------------

TEST(KinematicsMaster, PolarForwardConvertsBedAngleAndArmRadius)
{
    auto sec = [](const char* name, int stepPin, bool withEndstop) {
        std::string s = std::string("[") + name + "]\n" +
                        "step_pin = mcu:PC" + std::to_string(stepPin) + "\n" +
                        "dir_pin = mcu:PC" + std::to_string(stepPin + 1) + "\n" +
                        "rotation_distance = 40\n"
                        "microsteps = 16\n"
                        "full_steps_per_rotation = 200\n"
                        "position_min = 0\n"
                        "position_max = 400\n";
        if (withEndstop)
            s += "endstop_pin = mcu:PC" +
                 std::to_string(stepPin + 8) + "\n" +
                 "position_endstop = 0\n"
                 "homing_speed = 50\n";
        return s;
    };
    std::string cfg =
        "[mcu]\nserial = /tmp/klipper_homing_test\n\n"
        "[printer]\n"
        "kinematics = polar\n"
        "max_velocity = 200\n"
        "max_accel = 2000\n" +
        sec("stepper_bed", 0, false) + "gear_ratio = 1:1\n" +
        sec("stepper_arm", 2, true) +
        sec("stepper_z", 4, true);

    KinFixture fx(cfg);
    EXPECT_EQ(fx.kin->getSteppers().size(), 3u);

    // Upstream polar: x = cos(bed) * arm, y = sin(bed) * arm, z = z.
    const double bed = M_PI / 3.; // 60 degrees
    const auto p = fx.calc({{"stepper_bed", bed},
                            {"stepper_arm", 20.},
                            {"stepper_z", 5.}});
    ASSERT_EQ(p.size(), 3u);
    EXPECT_NEAR(p[0], std::cos(bed) * 20., 1e-9);
    EXPECT_NEAR(p[1], std::sin(bed) * 20., 1e-9);
    EXPECT_NEAR(p[2], 5., 1e-9);
}

// ---------------------------------------------------------------------------
// Winch
// ---------------------------------------------------------------------------

TEST(KinematicsMaster, WinchForwardTrilateratesFromAnchorDistances)
{
    // Upstream winch: three (or more) steppers, each with anchor_xyz.
    auto winch = [](char t, int stepPin, const std::string& anchor) {
        return std::string("[stepper_") + t + "]\n" + anchor +
               "step_pin = mcu:PC" + std::to_string(stepPin) + "\n" +
               "dir_pin = mcu:PC" + std::to_string(stepPin + 1) + "\n" +
               "rotation_distance = 40\n"
               "microsteps = 16\n"
               "full_steps_per_rotation = 200\n"
               "position_min = 0\n"
               "position_max = 400\n"
               "endstop_pin = mcu:PC" + std::to_string(stepPin + 8) + "\n"
               "position_endstop = 0\n"
               "homing_speed = 50\n";
    };
    std::string cfg =
        "[mcu]\nserial = /tmp/klipper_homing_test\n\n"
        "[printer]\n"
        "kinematics = winch\n"
        "max_velocity = 200\n"
        "max_accel = 2000\n" +
        winch('a', 0, "anchor_x = 0\nanchor_y = 0\nanchor_z = 100\n") +
        winch('b', 2, "anchor_x = 100\nanchor_y = 0\nanchor_z = 100\n") +
        winch('c', 4, "anchor_x = 0\nanchor_y = 100\nanchor_z = 100\n");

    KinFixture fx(cfg);
    EXPECT_EQ(fx.kin->getSteppers().size(), 3u);

    // Anchor distances to (10, 20, 0) trilaterate back to the point.
    auto dist = [](double x, double y, double z, double ax, double ay,
                   double az) {
        return std::sqrt((x - ax) * (x - ax) + (y - ay) * (y - ay) +
                         (z - az) * (z - az));
    };
    const auto p = fx.calc({{"stepper_a", dist(10., 20., 0., 0., 0., 100.)},
                            {"stepper_b", dist(10., 20., 0., 100., 0., 100.)},
                            {"stepper_c", dist(10., 20., 0., 0., 100., 100.)}});
    ASSERT_EQ(p.size(), 3u);
    EXPECT_NEAR(p[0], 10., 1e-6);
    EXPECT_NEAR(p[1], 20., 1e-6);
    EXPECT_NEAR(p[2], 0., 1e-6);
}

// ---------------------------------------------------------------------------
// Rotary delta
// ---------------------------------------------------------------------------

TEST(KinematicsMaster, RotaryDeltaForwardAtCenterIsSymmetric)
{
    // Upstream rotary_delta: [stepper_a/b/c] in radians (gear_ratio, no
    // rotation_distance) + shoulder_radius/shoulder_height + arm lengths.
    auto tower = [](char t, int stepPin) {
        return std::string("[stepper_") + t + "]\n" +
               "step_pin = mcu:PC" + std::to_string(stepPin) + "\n" +
               "dir_pin = mcu:PC" + std::to_string(stepPin + 1) + "\n" +
               "gear_ratio = 1:1\n"
               "microsteps = 16\n"
               "full_steps_per_rotation = 200\n"
               "position_min = -10\n"
               "position_max = 10\n"
               "endstop_pin = mcu:PC" + std::to_string(stepPin + 8) + "\n"
               "position_endstop = 0\n"
               "upper_arm_length = 200\n"
               "lower_arm_length = 350\n"
               "homing_speed = 1\n";
    };
    std::string cfg =
        "[mcu]\nserial = /tmp/klipper_homing_test\n\n"
        "[printer]\n"
        "kinematics = rotary_delta\n"
        "max_velocity = 200\n"
        "max_accel = 2000\n"
        "shoulder_radius = 40\n"
        "shoulder_height = 200\n" +
        tower('a', 0) + tower('b', 2) + tower('c', 4);

    KinFixture fx(cfg);
    EXPECT_EQ(fx.kin->getSteppers().size(), 3u);

    // Equal tower angles put the effector on the Z axis.
    const auto p = fx.calc(
        {{"stepper_a", 0.}, {"stepper_b", 0.}, {"stepper_c", 0.}});
    ASSERT_EQ(p.size(), 3u);
    EXPECT_NEAR(p[0], 0., 1e-6);
    EXPECT_NEAR(p[1], 0., 1e-6);
    // At a zero tower angle the elbow sits at horizontal radius
    // (upper_arm + shoulder_radius) and height shoulder_height
    // (upstream RotaryDeltaCalibration.elbow_coord), so the effector on
    // the Z axis is one lower-arm length below it:
    // z = shoulder_height - sqrt(lower^2 - (upper + radius)^2).
    EXPECT_NEAR(p[2], 200. - std::sqrt(350. * 350. - 240. * 240.), 1e-3);
}

// ---------------------------------------------------------------------------
// Deltesian
// ---------------------------------------------------------------------------

TEST(KinematicsMaster, DeltesianForwardUsesPillarArms)
{
    auto pillar = [](const char* name, int stepPin) {
        return std::string("[") + name + "]\n" +
               "step_pin = mcu:PC" + std::to_string(stepPin) + "\n" +
               "dir_pin = mcu:PC" + std::to_string(stepPin + 1) + "\n" +
               "rotation_distance = 40\n"
               "microsteps = 16\n"
               "full_steps_per_rotation = 200\n"
               "position_min = 0\n"
               "position_max = 400\n"
               "endstop_pin = mcu:PC" + std::to_string(stepPin + 8) + "\n"
               "position_endstop = 200\n"
               "arm_x_length = 100\n"
               "arm_length = 200\n"
               "homing_speed = 50\n";
    };
    std::string cfg =
        "[mcu]\nserial = /tmp/klipper_homing_test\n\n"
        "[printer]\n"
        "kinematics = deltesian\n"
        "max_velocity = 200\n"
        "max_accel = 2000\n" +
        pillar("stepper_left", 0) + pillar("stepper_right", 2) +
        stepper("stepper_y", 4, 5);

    KinFixture fx(cfg);
    EXPECT_EQ(fx.kin->getSteppers().size(), 3u);

    // Symmetric pillars put X at 0; the carriage height comes from the
    // arm geometry: z = endstop - sqrt(arm^2 - arm_x^2).
    const auto p = fx.calc({{"stepper_left", 200.},
                            {"stepper_right", 200.},
                            {"stepper_y", 15.}});
    ASSERT_EQ(p.size(), 3u);
    EXPECT_NEAR(p[0], 0., 1e-6);
    EXPECT_NEAR(p[1], 15., 1e-9);
    EXPECT_NEAR(p[2], 200. - std::sqrt(200. * 200. - 100. * 100.), 1e-6);
}

// ---------------------------------------------------------------------------
// Limits
// ---------------------------------------------------------------------------

TEST(KinematicsMaster, CartesianCheckMoveEnforcesHomedAxesAndRange)
{
    KinFixture fx(toolheadSection("cartesian") +
                  stepper("stepper_x", 0, 1, true, 100.) +
                  stepper("stepper_y", 2, 3, true, 100.) +
                  stepper("stepper_z", 4, 5, true, 100.));

    motion::MoveContext ctx;
    ctx.maxVelocity = 200.;
    ctx.maxAccel = 2000.;
    ctx.junctionDeviation = 0.01;

    // Unhomed axis: upstream raises "Must home axis first".
    motion::Move unhomed(ctx, {0., 0., 0., 0.}, {10., 0., 0., 0.}, 50.);
    EXPECT_THROW(fx.kin->checkMove(unhomed), std::exception);

    fx.kin->setPosition({10., 10., 10., 0.}, "xyz");
    motion::Move ok(ctx, {10., 10., 10., 0.}, {50., 50., 50., 0.}, 50.);
    EXPECT_NO_THROW(fx.kin->checkMove(ok));

    // Beyond position_max (100): upstream "Move out of range".
    motion::Move tooFar(ctx, {50., 50., 50., 0.}, {150., 50., 50., 0.}, 50.);
    EXPECT_THROW(fx.kin->checkMove(tooFar), std::exception);
}

// ---------------------------------------------------------------------------
// Per-kinematics homing sequences
// ---------------------------------------------------------------------------

TEST(KinematicsMaster, DeltaHomeHomesAllTowersTogether)
{
    // Upstream delta home() homes every axis at once (set_axes({0,1,2}))
    // and forces a Z move so the effector is pushed against all towers.
    auto tower = [](char t, int stepPin) {
        return std::string("[stepper_") + t + "]\n" +
               "step_pin = mcu:PC" + std::to_string(stepPin) + "\n" +
               "dir_pin = mcu:PC" + std::to_string(stepPin + 1) + "\n" +
               "rotation_distance = 40\n"
               "microsteps = 16\n"
               "full_steps_per_rotation = 200\n"
               "position_min = 0\n"
               "position_max = 400\n"
               "endstop_pin = mcu:PC" + std::to_string(stepPin + 8) + "\n"
               "position_endstop = 380\n"
               "arm_length = 300\n"
               "homing_speed = 50\n"
               "homing_retract_dist = 5\n";
    };
    std::string cfg =
        "[mcu]\nserial = /tmp/klipper_homing_test\n\n"
        "[printer]\n"
        "kinematics = delta\n"
        "max_velocity = 200\n"
        "max_accel = 2000\n"
        "delta_radius = 100\n"
        // The delta retract after homing targets home_z - retract_dist;
        // the default minimum_z_position of 0 rejects it.
        "minimum_z_position = -20\n" +
        tower('a', 0) + tower('b', 2) + tower('c', 4);

    KinFixture fx(cfg);
    fx.f.emu_->defaultTriggerSteps = 800;
    fx.homeAll();

    EXPECT_EQ(fx.homedAxes(), "xyz");
    // All three towers report the same endstop position -> centered.
    const auto p = fx.toolhead->getPosition();
    ASSERT_GE(p.size(), 3u);
    EXPECT_NEAR(p[0], 0., 1e-6);
    EXPECT_NEAR(p[1], 0., 1e-6);
}

TEST(KinematicsMaster, WinchHomeSetsHomedPositionWithoutMoving)
{
    // Upstream winch home() is unimplemented: it marks all axes homed at
    // (0,0,0) via set_homed_position and performs no moves.
    auto winch = [](char t, int stepPin, const std::string& anchor) {
        return std::string("[stepper_") + t + "]\n" + anchor +
               "step_pin = mcu:PC" + std::to_string(stepPin) + "\n" +
               "dir_pin = mcu:PC" + std::to_string(stepPin + 1) + "\n" +
               "rotation_distance = 40\n"
               "microsteps = 16\n"
               "full_steps_per_rotation = 200\n"
               "position_min = 0\n"
               "position_max = 400\n"
               "endstop_pin = mcu:PC" + std::to_string(stepPin + 8) + "\n"
               "position_endstop = 0\n"
               "homing_speed = 50\n";
    };
    std::string cfg =
        "[mcu]\nserial = /tmp/klipper_homing_test\n\n"
        "[printer]\n"
        "kinematics = winch\n"
        "max_velocity = 200\n"
        "max_accel = 2000\n" +
        winch('a', 0, "anchor_x = 0\nanchor_y = 0\nanchor_z = 100\n") +
        winch('b', 2, "anchor_x = 100\nanchor_y = 0\nanchor_z = 100\n") +
        winch('c', 4, "anchor_x = 0\nanchor_y = 100\nanchor_z = 100\n");

    KinFixture fx(cfg);
    fx.homeAll();

    EXPECT_EQ(fx.homedAxes(), "xyz");
    const auto p = fx.toolhead->getPosition();
    ASSERT_GE(p.size(), 3u);
    EXPECT_NEAR(p[0], 0., 1e-9);
    EXPECT_NEAR(p[1], 0., 1e-9);
    EXPECT_NEAR(p[2], 0., 1e-9);
}

TEST(KinematicsMaster, PolarHomeHomesXyAndZTogether)
{
    // Upstream polar home() homes XY (bed+arm) as one unit and Z
    // separately, but reports all requested axes as homed.
    auto sec = [](const char* name, int stepPin, bool withEndstop,
                  double endstop) {
        std::string s = std::string("[") + name + "]\n" +
                        "step_pin = mcu:PC" + std::to_string(stepPin) + "\n" +
                        "dir_pin = mcu:PC" + std::to_string(stepPin + 1) + "\n" +
                        "rotation_distance = 40\n"
                        "microsteps = 16\n"
                        "full_steps_per_rotation = 200\n"
                        "position_min = 0\n"
                        "position_max = 400\n";
        if (withEndstop)
            s += "endstop_pin = mcu:PC" +
                 std::to_string(stepPin + 8) + "\n" +
                 "position_endstop = " + std::to_string(endstop) + "\n"
                 "homing_speed = 50\n"
                 "homing_retract_dist = 5\n";
        return s;
    };
    std::string cfg =
        "[mcu]\nserial = /tmp/klipper_homing_test\n\n"
        "[printer]\n"
        "kinematics = polar\n"
        "max_velocity = 200\n"
        "max_accel = 2000\n" +
        sec("stepper_bed", 0, false, 0.) + "gear_ratio = 1:1\n" +
        sec("stepper_arm", 2, true, 0.) + sec("stepper_z", 4, true, 0.);

    KinFixture fx(cfg);
    fx.f.emu_->defaultTriggerSteps = 800;
    fx.homeAll();

    EXPECT_EQ(fx.homedAxes(), "xyz");
}

// ---------------------------------------------------------------------------
// IDEX dual carriage
// ---------------------------------------------------------------------------

/// Cartesian + [dual_carriage] (upstream cartesian.py IDEX setup).
std::string idexConfig()
{
    std::string dc =
        "[dual_carriage]\n"
        "axis = x\n"
        "safe_distance = 5\n"
        "step_pin = mcu:PC6\n"
        "dir_pin = mcu:PC7\n"
        "rotation_distance = 40\n"
        "microsteps = 16\n"
        "full_steps_per_rotation = 200\n"
        "position_min = 0\n"
        "position_max = 200\n"
        "endstop_pin = mcu:PC9\n"
        "position_endstop = 0\n"
        "homing_speed = 100\n"
        "homing_retract_dist = 2\n";
    return toolheadSection("cartesian") + stepper("stepper_x", 0, 1) +
           stepper("stepper_y", 2, 3) + stepper("stepper_z", 4, 5) + dc;
}

TEST(KinematicsMaster, IdexDualCarriageRegistersExtraRailAndStatus)
{
    KinFixture fx(idexConfig());
    // x, y, z plus the dual carriage rail.
    EXPECT_EQ(fx.kin->getSteppers().size(), 4u);
    EXPECT_EQ(fx.kin->rails().size(), 4u);

    auto* dc = dynamic_cast<DualCarriages*>(
        fx.f.printer->lookupObject("dual_carriage", nullptr).get());
    ASSERT_NE(dc, nullptr);
    ASSERT_EQ(dc->getAxes().size(), 1u);
    EXPECT_EQ(dc->getAxes()[0], 0);

    // Upstream get_status: {"carriages": {rail_name: mode}} and the
    // carriage_<n> aliases only when there are two dual rails.
    StatusMap st = dc->getStatus(0.);
    ASSERT_TRUE(st.items.count("carriages"));
    const auto* carriages = std::get_if<std::unique_ptr<StatusMap>>(
        &st.items.at("carriages").data);
    ASSERT_NE(carriages, nullptr);
    ASSERT_EQ((*carriages)->items.size(), 2u);
    // The primary rail starts PRIMARY, the dual rail INACTIVE.
    EXPECT_EQ(std::get<std::string>(
                  (*carriages)->items.at("stepper_x").data),
              kDcPrimary);
    EXPECT_EQ(std::get<std::string>(
                  (*carriages)->items.at("dual_carriage").data),
              kDcInactive);
    // Upstream also exposes carriage_<n> aliases whenever there are two
    // dc rails (the primary wrapper plus the dual rail).
    ASSERT_TRUE(st.items.count("carriage_0"));
    EXPECT_EQ(std::get<std::string>(st.items.at("carriage_0").data),
              kDcPrimary);
    EXPECT_EQ(std::get<std::string>(st.items.at("carriage_1").data),
              kDcInactive);
}

TEST(KinematicsMaster, IdexSetDualCarriageSwitchesActiveCarriage)
{
    KinFixture fx(idexConfig());
    fx.f.printer->sendEvent("klippy:ready");
    fx.f.pump(0.01);
    auto* dc = dynamic_cast<DualCarriages*>(
        fx.f.printer->lookupObject("dual_carriage", nullptr).get());
    ASSERT_NE(dc, nullptr);
    auto* gcode = fx.gcode();
    ASSERT_NE(gcode, nullptr);

    auto modeOf = [dc](const char* rail) {
        StatusMap st = dc->getStatus(0.);
        const auto* carriages = std::get_if<std::unique_ptr<StatusMap>>(
            &st.items.at("carriages").data);
        return std::get<std::string>(carriages->get()->items.at(rail).data);
    };

    // Upstream SET_DUAL_CARRIAGE CARRIAGE=1: the dual rail becomes
    // PRIMARY and the primary rail goes INACTIVE.
    gcode->processCommands({"SET_DUAL_CARRIAGE CARRIAGE=1"}, false);
    EXPECT_EQ(modeOf("dual_carriage"), kDcPrimary);
    EXPECT_EQ(modeOf("stepper_x"), kDcInactive);

    // Switching back restores the primary rail as PRIMARY.
    gcode->processCommands({"SET_DUAL_CARRIAGE CARRIAGE=0"}, false);
    EXPECT_EQ(modeOf("stepper_x"), kDcPrimary);
    EXPECT_EQ(modeOf("dual_carriage"), kDcInactive);
}

TEST(KinematicsMaster, IdexCopyAndMirrorModesApplyTransform)
{
    KinFixture fx(idexConfig());
    fx.f.printer->sendEvent("klippy:ready");
    fx.f.pump(0.01);
    auto* dc = dynamic_cast<DualCarriages*>(
        fx.f.printer->lookupObject("dual_carriage", nullptr).get());
    ASSERT_NE(dc, nullptr);
    auto* gcode = fx.gcode();
    ASSERT_NE(gcode, nullptr);

    // COPY/MIRROR require the axis to be homed first (upstream check).
    fx.toolhead->setPosition({10., 0., 0., 0.}, "x");
    auto* rail0 = fx.kin->rails()[0];

    // COPY: the inactive carriage tracks the primary 1:1 (scale 1).
    gcode->processCommands(
        {"SET_DUAL_CARRIAGE CARRIAGE=1",
         "SET_DUAL_CARRIAGE CARRIAGE=0 MODE=COPY"}, false);
    {
        StatusMap st = dc->getStatus(0.);
        const auto* carriages = std::get_if<std::unique_ptr<StatusMap>>(
            &st.items.at("carriages").data);
        EXPECT_EQ(std::get<std::string>(
                      carriages->get()->items.at("stepper_x").data),
                  kDcCopy);
    }
    // Switching to carriage 1 reset the toolhead X to the dual rail's
    // position (0), so the primary carriage remembers offset 10 from its
    // inactivation; COPY keeps the carriage where it was.
    auto [scale, offset] = dc->getTransform(rail0);
    EXPECT_DOUBLE_EQ(scale, 1.);
    EXPECT_DOUBLE_EQ(offset, 10.);

    // MIRROR: the inactive carriage mirrors the primary (scale -1) with
    // an offset that reflects the current carriage position.
    gcode->processCommands(
        {"SET_DUAL_CARRIAGE CARRIAGE=0 MODE=MIRROR"}, false);
    {
        StatusMap st = dc->getStatus(0.);
        const auto* carriages = std::get_if<std::unique_ptr<StatusMap>>(
            &st.items.at("carriages").data);
        EXPECT_EQ(std::get<std::string>(
                      carriages->get()->items.at("stepper_x").data),
                  kDcMirror);
    }
    // Upstream activate(): offset = old_axis_position - pos * scale.
    // The carriage still sits at 10 while the toolhead X is 0, so the
    // mirror offset stays 10 and positions are reflected around X=5.
    auto [mscale, moffset] = dc->getTransform(rail0);
    EXPECT_DOUBLE_EQ(mscale, -1.);
    EXPECT_DOUBLE_EQ(moffset, 10.);
}

TEST(KinematicsMaster, IdexSaveAndRestoreCarriageState)
{
    KinFixture fx(idexConfig());
    fx.f.printer->sendEvent("klippy:ready");
    fx.f.pump(0.01);
    auto* dc = dynamic_cast<DualCarriages*>(
        fx.f.printer->lookupObject("dual_carriage", nullptr).get());
    ASSERT_NE(dc, nullptr);
    auto* gcode = fx.gcode();
    ASSERT_NE(gcode, nullptr);

    auto modeOf = [dc](const char* rail) {
        StatusMap st = dc->getStatus(0.);
        const auto* carriages = std::get_if<std::unique_ptr<StatusMap>>(
            &st.items.at("carriages").data);
        return std::get<std::string>(carriages->get()->items.at(rail).data);
    };

    gcode->processCommands(
        {"SET_DUAL_CARRIAGE CARRIAGE=1",
         "SAVE_DUAL_CARRIAGE_STATE NAME=dc_state"}, false);
    gcode->processCommands({"SET_DUAL_CARRIAGE CARRIAGE=0"}, false);
    EXPECT_EQ(modeOf("stepper_x"), kDcPrimary);

    // RESTORE returns the saved modes (dual rail PRIMARY, primary
    // INACTIVE).
    gcode->processCommands(
        {"RESTORE_DUAL_CARRIAGE_STATE NAME=dc_state"}, false);
    EXPECT_EQ(modeOf("dual_carriage"), kDcPrimary);
    EXPECT_EQ(modeOf("stepper_x"), kDcInactive);
}

} // namespace
