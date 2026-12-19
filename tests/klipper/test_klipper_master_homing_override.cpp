// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_master_homing_override.cpp
 * @brief KLIPPY-044 — homing_override E2E over the real-MCU loopback
 *        fixture: G28 wrapping, set_position_* forced homing state,
 *        template execution, axis filtering, and the in-script
 *        recursion guard.
 */

#include <gtest/gtest.h>

#include <string>

#include "master_mcu_fixture.hpp"

#include "tether/klipper/host/GcodeMacro.hpp"
#include "tether/klipper/host/HomingOverride.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;

namespace {

std::string overrideConfig(const std::string& extraSection)
{
    return std::string(
               "[mcu]\nserial = /tmp/klipper_homing_test\n\n"
               "[printer]\n"
               "kinematics = cartesian\n"
               "max_velocity = 200\n"
               "max_accel = 2000\n"
               "max_z_velocity = 50\n"
               "max_z_accel = 200\n") +
           stepperSection('x', 0) + stepperSection('y', 2) +
           stepperSection('z', 4) + extraSection;
}

struct OverrideFixture {
    explicit OverrideFixture(const std::string& section)
        : f(overrideConfig(section),
            [](ModuleRegistry& reg) {
                registerGcodeMacroModule(reg);
                registerHomingOverrideModule(reg);
            })
    {
        f.toolhead = f.makeToolHead({"homing_override"});
        f.printer->sendEvent("klippy:ready");
        f.pump(0.01);
    }

    void g28(const std::string& args = "")
    {
        auto* gcode = dynamic_cast<GcodeDispatch*>(
            f.printer->lookupObject("gcode", nullptr).get());
        ASSERT_NE(gcode, nullptr);
        gcode->processCommands({"G28" + args}, false);
    }

    /// Pump until homed_axes equals @p want (or give up).
    void waitHomed(const std::string& want)
    {
        f.runUntil([&]() {
            auto st = f.toolhead->getKinematics()->getStatus(0.);
            auto* s = std::get_if<std::string>(
                &st.items.at("homed_axes").data);
            return s && *s == want;
        });
        f.pump(0.1);
    }

    /// Pump until the toolhead position satisfies @p pred.
    template<typename Pred>
    void waitPosition(Pred pred)
    {
        f.runUntil([&]() { return pred(f.toolhead->getPosition()); });
        f.pump(0.05);
    }

    std::string homedAxes()
    {
        auto st = f.toolhead->getKinematics()->getStatus(0.);
        auto* s = std::get_if<std::string>(
            &st.items.at("homed_axes").data);
        return s ? *s : std::string();
    }

    HomingFixture f;
};

const char* kZOverride =
    "[homing_override]\n"
    "set_position_z = 10\n"
    "axes = Z\n"
    "gcode =\n"
    "    G1 Z20 F600\n";

} // namespace

TEST(HomingOverride, BareG28SetsPositionAndRunsTemplate)
{
    OverrideFixture fx(kZOverride);

    fx.g28();
    fx.waitHomed("z");
    // Template G1 Z20 moves asynchronously after the synchronous
    // set_position — wait for the position, not just homed state.
    fx.waitPosition([](const auto& p) { return p[2] > 19.9; });

    // Override path: z marked homed at set_position_z=10 (not the
    // endstop), x/y untouched; template G1 Z20 then moved to z=20.
    EXPECT_EQ(fx.homedAxes(), "z");
    const auto pos = fx.f.toolhead->getPosition();
    EXPECT_NEAR(pos[2], 20., 1e-6);
    EXPECT_NEAR(pos[0], 0., 1e-6);
    EXPECT_NEAR(pos[1], 0., 1e-6);
}

TEST(HomingOverride, ExplicitZAxisAlsoOverrides)
{
    OverrideFixture fx(kZOverride);

    fx.g28(" Z");
    fx.waitHomed("z");
    fx.waitPosition([](const auto& p) { return p[2] > 19.9; });
    EXPECT_EQ(fx.homedAxes(), "z");
    EXPECT_NEAR(fx.f.toolhead->getPosition()[2], 20., 1e-6);
}

TEST(HomingOverride, AxisOutsideOverrideHomesReally)
{
    OverrideFixture fx(kZOverride);

    fx.g28(" X");
    // X is not in axes=Z -> real homing; z stays unhomed.
    fx.waitHomed("x");
    EXPECT_EQ(fx.homedAxes(), "x");
    EXPECT_NEAR(fx.f.toolhead->getPosition()[0], 0., 1e-6);
}

TEST(HomingOverride, RecursiveG28InTemplateHomesReally)
{
    // Template that itself issues G28 Z: the in_script guard must
    // route it to the real homing command.
    OverrideFixture fx(
        "[homing_override]\n"
        "set_position_z = 10\n"
        "axes = Z\n"
        "gcode =\n"
        "    G28 Z\n");

    fx.g28();
    // set_position marks z homed immediately; the template's real
    // G28 Z then homes asynchronously — wait for the position to
    // reach the endstop (z≈0) rather than the homed flag.
    fx.waitPosition([](const auto& p) { return p[2] < 0.5; });
    EXPECT_EQ(fx.homedAxes(), "z");
    EXPECT_NEAR(fx.f.toolhead->getPosition()[2], 0., 1e-6);
}

TEST(HomingOverride, XYAxesOverrideTogether)
{
    OverrideFixture fx(
        "[homing_override]\n"
        "set_position_x = 5\n"
        "set_position_y = 7\n"
        "axes = XY\n"
        "gcode =\n"
        "    G1 X1 Y1 F600\n");

    fx.g28(" X Y");
    fx.waitHomed("xy");
    fx.waitPosition([](const auto& p) {
        return p[0] > 0.9 && p[1] > 0.9;
    });
    EXPECT_EQ(fx.homedAxes(), "xy");
    const auto pos = fx.f.toolhead->getPosition();
    // set_position x=5,y=7 then template moves to (1,1).
    EXPECT_NEAR(pos[0], 1., 1e-6);
    EXPECT_NEAR(pos[1], 1., 1e-6);
    EXPECT_NEAR(pos[2], 0., 1e-6);
}
