// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_master_safe_z.cpp
 * @brief KLIPPY-044 — safe_z_home E2E over the real-MCU loopback fixture:
 *        G28 wrapping, Z-hop before/after homing, safe XY positioning,
 *        and axis-selection gating.
 */

#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "master_mcu_fixture.hpp"

#include "tether/klipper/host/SafeZHome.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;

namespace {

std::string safeZConfig()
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
           stepperSection('z', 4) +
           "[safe_z_home]\n"
           "home_xy_position = 20, 30\n"
           "z_hop = 5\n"
           "z_hop_speed = 15\n"
           "speed = 50\n"
           "move_to_previous = False\n";
}

struct SafeZFixture {
    SafeZFixture()
        : f(safeZConfig(), [](ModuleRegistry& reg) {
              registerSafeZHomeModule(reg);
          })
    {
        f.toolhead = f.makeToolHead({"safe_z_home"});
    }

    void sendReady()
    {
        f.printer->sendEvent("klippy:ready");
        f.pump(0.01);
    }

    /// Run G28 and wait until @p wantAxes appears in homed_axes with
    /// no homing in flight, then settle.  safe_z_home's Z sequence is
    /// a detached task, so homingBusy alone has a gap between the XY
    /// and Z phases — homed_axes is the reliable completion signal.
    void runG28(const std::string& args, const std::string& wantAxes)
    {
        auto* gcode = dynamic_cast<GcodeDispatch*>(
            f.printer->lookupObject("gcode", nullptr).get());
        ASSERT_NE(gcode, nullptr);
        gcode->processCommands({"G28" + args}, false);
        f.runUntil([&]() {
            auto* ph = dynamic_cast<PrinterHoming*>(
                f.printer->lookupObject("homing", nullptr).get());
            const bool busy = ph && ph->homingBusy();
            return !busy && homedAxes() == wantAxes;
        });
        f.pump(0.1); // let the detached post-home moves finish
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

} // namespace

TEST(SafeZHoming, FullG28HomesZAtSafeXY)
{
    SafeZFixture fx;
    fx.sendReady();

    // Record toolhead position at each home_rails_begin; the Z rail
    // homes third (after X and Y) and must start at the safe XY
    // position lifted to z_hop.
    std::vector<tether::klipper::host::Coord> beginPos;
    fx.f.printer->registerEventHandler(
        "homing:home_rails_begin",
        [&](const EventArgs&) {
            beginPos.push_back(fx.f.toolhead->getPosition());
            return statusNull();
        });

    fx.runG28("", "xyz");

    EXPECT_EQ(fx.homedAxes(), "xyz");
    const tether::klipper::host::Coord pos = fx.f.toolhead->getPosition();
    // move_to_previous=False: XY stays at the safe homing position;
    // the post-Z-home hop lifts Z to z_hop=5.
    EXPECT_NEAR(pos[0], 20., 1e-6);
    EXPECT_NEAR(pos[1], 30., 1e-6);
    EXPECT_NEAR(pos[2], 5., 1e-6);

    // X, Y, Z each home once (3 rail events); the third begin is Z
    // and must already sit at the safe XY position.
    ASSERT_EQ(beginPos.size(), 3u);
    EXPECT_NEAR(beginPos[2][0], 20., 1e-6);
    EXPECT_NEAR(beginPos[2][1], 30., 1e-6);
    EXPECT_NEAR(beginPos[2][2], 5., 1e-6);
}

TEST(SafeZHoming, G28ZRequiresXYHomedFirst)
{
    SafeZFixture fx;
    fx.sendReady();

    std::string out;
    auto* gcode = dynamic_cast<GcodeDispatch*>(
        fx.f.printer->lookupObject("gcode", nullptr).get());
    ASSERT_NE(gcode, nullptr);
    gcode->registerOutputHandler(
        [&](const std::string& msg) { out += msg; });

    // Z-only G28 with nothing homed: runZHome rejects it.  The
    // command error propagates through dispatch like any other
    // command error (respondError emits "!!", then the batch rethrows
    // for needAck=false callers).
    EXPECT_THROW(gcode->processCommands({"G28 Z"}, false),
                 CommandError);
    EXPECT_NE(out.find("Must home X and Y axes first"),
              std::string::npos);
    EXPECT_EQ(fx.homedAxes(), "");

    // Home XY only (G28 X Y — no Z), then Z-only works.
    out.clear();
    fx.runG28(" X Y", "xy");
    EXPECT_EQ(fx.homedAxes(), "xy");
    EXPECT_NEAR(fx.f.toolhead->getPosition()[0], 0., 1e-6);
    EXPECT_NEAR(fx.f.toolhead->getPosition()[1], 0., 1e-6);

    fx.runG28(" Z", "xyz");
    EXPECT_EQ(fx.homedAxes(), "xyz");
    const tether::klipper::host::Coord pos = fx.f.toolhead->getPosition();
    EXPECT_NEAR(pos[0], 20., 1e-6);
    EXPECT_NEAR(pos[1], 30., 1e-6);
    EXPECT_NEAR(pos[2], 5., 1e-6);
}

TEST(SafeZHoming, G28XYOnlyDoesNotTouchZ)
{
    SafeZFixture fx;
    fx.sendReady();

    fx.runG28(" X Y", "xy");
    EXPECT_EQ(fx.homedAxes(), "xy");
    // Z was hopped to z_hop=5 before XY homing but never homed.
    EXPECT_NEAR(fx.f.toolhead->getPosition()[2], 5., 1e-6);
}

TEST(SafeZHoming, MoveToPreviousRestoresXY)
{
    // Same config but move_to_previous=True: after Z homes, XY returns
    // to where it was before the safe-position move.
    std::string cfg = safeZConfig();
    const auto mpos = cfg.find("move_to_previous = False");
    ASSERT_NE(mpos, std::string::npos);
    cfg.replace(mpos, std::string("move_to_previous = False").size(),
                "move_to_previous = True");

    HomingFixture f(cfg, [](ModuleRegistry& reg) {
        registerSafeZHomeModule(reg);
    });
    f.toolhead = f.makeToolHead({"safe_z_home"});
    f.printer->sendEvent("klippy:ready");
    f.pump(0.01);

    // Home XY, move to a non-safe position (homed state persists),
    // then G28 Z: no XY re-home, so prevpos is the moved-to position
    // and move_to_previous must restore it after the safe move.
    auto* gcode = dynamic_cast<GcodeDispatch*>(
        f.printer->lookupObject("gcode", nullptr).get());
    ASSERT_NE(gcode, nullptr);
    gcode->processCommands({"G28 X Y"}, false);
    f.runUntil([&]() {
        auto* ph = dynamic_cast<PrinterHoming*>(
            f.printer->lookupObject("homing", nullptr).get());
        const bool busy = ph && ph->homingBusy();
        auto st = f.toolhead->getKinematics()->getStatus(0.);
        auto* s = std::get_if<std::string>(
            &st.items.at("homed_axes").data);
        return !busy && s && *s == "xy";
    });
    f.pump(0.05);

    f.toolhead->manualMove({15., 25.}, 50.);
    const double prevX = f.toolhead->getPosition()[0];
    const double prevY = f.toolhead->getPosition()[1];
    EXPECT_NEAR(prevX, 15., 1e-6);
    EXPECT_NEAR(prevY, 25., 1e-6);

    gcode->processCommands({"G28 Z"}, false);
    f.runUntil([&]() {
        auto* ph = dynamic_cast<PrinterHoming*>(
            f.printer->lookupObject("homing", nullptr).get());
        const bool busy = ph && ph->homingBusy();
        auto st = f.toolhead->getKinematics()->getStatus(0.);
        auto* s = std::get_if<std::string>(
            &st.items.at("homed_axes").data);
        return !busy && s && *s == "xyz";
    });
    f.pump(0.1);

    const tether::klipper::host::Coord pos = f.toolhead->getPosition();
    EXPECT_NEAR(pos[0], prevX, 1e-6);
    EXPECT_NEAR(pos[1], prevY, 1e-6);
    EXPECT_NEAR(pos[2], 5., 1e-6);
}
