// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_master_probe.cpp
 * @brief KLIPPY-036/042 — [probe] E2E over the real-MCU loopback
 *        fixture: QUERY_PROBE pin polling, PROBE descend-until-trigger
 *        through trsync, multi-sample sessions, and the status surface
 *        consumed by bed_mesh / bed_tilt / z_tilt / quad_gantry_level.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "master_mcu_fixture.hpp"

#include "tether/klipper/host/GcodeMacro.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Probe.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;

namespace {

/// stepperSection('z', 4) variant whose position_min is below the
/// endstop so a probe descend has real travel.
std::string zProbeSection()
{
    std::string s = stepperSection('z', 4);
    const auto pos = s.find("position_min = 0");
    EXPECT_NE(pos, std::string::npos);
    s.replace(pos, std::string("position_min = 0").size(),
              "position_min = -20");
    return s;
}

std::string probeConfig(const std::string& probeExtra = "")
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
           zProbeSection() +
           "[probe]\n"
           "pin = mcu:PC15\n"
           "x_offset = 1.0\n"
           "y_offset = -1.0\n"
           "z_offset = 2.0\n"
           "speed = 50\n"
           "lift_speed = 50\n" +
           probeExtra;
}

struct ProbeFixture {
    explicit ProbeFixture(const std::string& probeExtra = "")
        : f(probeConfig(probeExtra),
            [](ModuleRegistry& reg) {
                registerProbeModule(reg);
                registerGcodeMacroModule(reg);
            })
    {
        f.toolhead = f.makeToolHead({"probe"});
        f.printer->sendEvent("klippy:ready");
        f.pump(0.01);
    }

    GcodeDispatch* gcode()
    {
        return dynamic_cast<GcodeDispatch*>(
            f.printer->lookupObject("gcode", nullptr).get());
    }

    void captureOutput()
    {
        gcode()->registerOutputHandler(
            [&](const std::string& msg) { output += msg; });
    }

    void send(const std::string& cmd)
    {
        gcode()->processCommands({cmd}, false);
    }

    /// Send a gcode command and pump until @p marker appears in the
    /// output or the budget is exhausted.
    void sendAndWait(const std::string& cmd,
                     const std::string& marker, int maxIter = 60000)
    {
        send(cmd);
        f.runUntil(
            [&]() { return output.find(marker) != std::string::npos; },
            maxIter);
    }

    /// G28 all axes from a standoff position, then settle.
    void homeAll()
    {
        f.toolhead->setPosition({30., 30., 30., 0.}, "xyz");
        send("G28");
        f.runUntil([&]() {
            auto* ph = dynamic_cast<PrinterHoming*>(
                f.printer->lookupObject("homing", nullptr).get());
            auto st = f.toolhead->getKinematics()->getStatus(0.);
            auto* homed = std::get_if<std::string>(
                &st.items.at("homed_axes").data);
            const bool busy = ph && ph->homingBusy();
            return !busy && homed && *homed == "xyz";
        });
        f.pump(0.05);
    }

    /// Extract the z= value from a "Result: at ..." probe response.
    static double resultZ(const std::string& out)
    {
        size_t zpos = out.find("z=");
        if (zpos == std::string::npos)
            return std::nan("");
        return std::stod(out.substr(zpos + 2));
    }

    std::string output;
    HomingFixture f;
};

} // namespace

// ---------------------------------------------------------------------------
// QUERY_PROBE — direct pin polling through the MCU endstop query path
// ---------------------------------------------------------------------------

TEST(ProbeE2E, QueryProbeReportsOpenBeforeTrigger)
{
    ProbeFixture fx;
    fx.captureOutput();
    fx.send("QUERY_PROBE");
    fx.f.runUntil([&]() {
        return fx.output.find("probe:") != std::string::npos;
    });
    EXPECT_NE(fx.output.find("probe: open"), std::string::npos)
        << "output was: " << fx.output;
}

TEST(ProbeE2E, QueryProbeReportsTriggeredAfterProbe)
{
    ProbeFixture fx;
    fx.captureOutput();
    fx.homeAll();
    fx.f.emu_->defaultTriggerSteps = 800; // ~10mm into the 20mm descend
    fx.sendAndWait("PROBE", "Result: at");
    ASSERT_NE(fx.output.find("Result: at"), std::string::npos)
        << "output was: " << fx.output;

    // The pin stays latched after the trigger until re-armed.
    fx.output.clear();
    fx.send("QUERY_PROBE");
    fx.f.runUntil([&]() {
        return fx.output.find("probe:") != std::string::npos;
    });
    EXPECT_NE(fx.output.find("probe: TRIGGERED"), std::string::npos)
        << "output was: " << fx.output;
}

// ---------------------------------------------------------------------------
// PROBE — descend-until-trigger through trsync + stepper_stop_on_trigger
// ---------------------------------------------------------------------------

TEST(ProbeE2E, ProbeDescendsAndReportsContactZ)
{
    ProbeFixture fx;
    fx.captureOutput();
    fx.homeAll();
    fx.f.emu_->defaultTriggerSteps = 800;
    fx.sendAndWait("PROBE", "Result: at");

    ASSERT_NE(fx.output.find("Result: at"), std::string::npos)
        << "output was: " << fx.output;

    // Descend from z=0 toward position_min=-20 at 80 steps/mm.
    // triggerSteps=800 requests a hit after 10mm of travel; MCU-side
    // scheduling overshoot lands the trigger somewhere in (-20, 0).
    // bedZ = testZ - z_offset(2.0).
    const double bedZ = ProbeFixture::resultZ(fx.output);
    EXPECT_FALSE(std::isnan(bedZ)) << "output was: " << fx.output;
    EXPECT_GT(bedZ, -22.0) << "output was: " << fx.output;
    EXPECT_LT(bedZ, -2.0) << "output was: " << fx.output;

    // bedZ is computed from the trigger position, while the toolhead
    // is left at the halt position — the two legitimately differ, so
    // only range-check both.
    const tether::klipper::host::Coord pos =
        fx.f.toolhead->getPosition();
    EXPECT_GT(pos[2], -20.);
    EXPECT_LT(pos[2], 0.);

    // probe status object records the last probe position.
    auto* probe = dynamic_cast<PrinterProbe*>(
        fx.f.printer->lookupObject("probe", nullptr).get());
    ASSERT_NE(probe, nullptr);
    const StatusMap st = probe->getStatus(0.);
    const StatusMap* lastPos = nullptr;
    auto it = st.items.find("last_probe_position");
    ASSERT_NE(it, st.items.end());
    const auto* lp =
        std::get_if<std::unique_ptr<StatusList>>(&it->second.data);
    ASSERT_NE(lp, nullptr);
    ASSERT_EQ((*lp)->items.size(), 3u);
    const auto* bx = std::get_if<double>(&(*lp)->items[0].data);
    const auto* by = std::get_if<double>(&(*lp)->items[1].data);
    const auto* bz = std::get_if<double>(&(*lp)->items[2].data);
    ASSERT_NE(bx, nullptr);
    ASSERT_NE(by, nullptr);
    ASSERT_NE(bz, nullptr);
    // bedX = testX + x_offset(1.0); probe ran at x=0 -> bedX=1.
    EXPECT_NEAR(*bx, 1.0, 1e-6);
    EXPECT_NEAR(*by, -1.0, 1e-6);
    EXPECT_NEAR(*bz, bedZ, 1e-6);
}

TEST(ProbeE2E, ProbeXYOffsetAppliesToReportedPosition)
{
    // Move to a non-zero XY before probing: bedX/bedY shift by the
    // configured x_offset/y_offset on top of the test position.
    ProbeFixture fx;
    fx.captureOutput();
    fx.homeAll();
    fx.f.emu_->defaultTriggerSteps = 800;
    fx.send("G1 X10 Y20 F6000");
    fx.f.runUntil([&]() {
        const tether::klipper::host::Coord pos =
            fx.f.toolhead->getPosition();
        return pos[0] > 9.9 && pos[1] > 19.9;
    });
    {
        const tether::klipper::host::Coord pos =
            fx.f.toolhead->getPosition();
        ASSERT_GT(pos[0], 9.9) << "output was: " << fx.output;
        ASSERT_GT(pos[1], 19.9) << "output was: " << fx.output;
    }
    // Let the G1 finish generating steps — the probe trigpos is
    // computed from stepper commanded positions, which lag the
    // kinematic target while the move is still in the queue.
    fx.f.pump(0.6);
    fx.output.clear();
    fx.sendAndWait("PROBE", "Result: at");
    ASSERT_NE(fx.output.find("Result: at"), std::string::npos)
        << "output was: " << fx.output;

    auto* probe = dynamic_cast<PrinterProbe*>(
        fx.f.printer->lookupObject("probe", nullptr).get());
    ASSERT_NE(probe, nullptr);
    const StatusMap st = probe->getStatus(0.);
    const auto* lp = std::get_if<std::unique_ptr<StatusList>>(
        &st.items.at("last_probe_position").data);
    ASSERT_NE(lp, nullptr);
    const auto* bx = std::get_if<double>(&(*lp)->items[0].data);
    const auto* by = std::get_if<double>(&(*lp)->items[1].data);
    ASSERT_NE(bx, nullptr);
    ASSERT_NE(by, nullptr);
    EXPECT_NEAR(*bx, 11.0, 0.05);  // 10 + x_offset(1.0)
    EXPECT_NEAR(*by, 19.0, 0.05);  // 20 + y_offset(-1.0)
}

TEST(ProbeE2E, MultiSampleProbeAveragesWithinTolerance)
{
    // SAMPLES=2 runs two descend/retract cycles inside one probe
    // session.  The emu's travel-count trigger fires ~800 steps into
    // each descend, so the two samples land at different heights —
    // a wide SAMPLES_TOLERANCE lets the averaging path complete.
    // (Per-sample "probe: at" lines prove both descends ran.)
    ProbeFixture fx;
    fx.captureOutput();
    fx.homeAll();
    fx.f.emu_->defaultTriggerSteps = 800;
    fx.sendAndWait(
        "PROBE SAMPLES=2 SAMPLE_RETRACT_DIST=12 "
        "SAMPLES_TOLERANCE=20",
        "Result: at");

    ASSERT_NE(fx.output.find("Result: at"), std::string::npos)
        << "output was: " << fx.output;
    EXPECT_EQ(fx.output.find("!!"), std::string::npos)
        << "output was: " << fx.output;
    // Both samples reported their own contact height.
    const size_t first = fx.output.find("probe: at");
    const size_t second = fx.output.find("probe: at", first + 1);
    EXPECT_NE(first, std::string::npos) << "output was: " << fx.output;
    EXPECT_NE(second, std::string::npos) << "output was: " << fx.output;
    // The reported z is the mean of the two samples.
    const double bedZ = ProbeFixture::resultZ(fx.output);
    EXPECT_FALSE(std::isnan(bedZ)) << "output was: " << fx.output;
    EXPECT_GT(bedZ, -22.0) << "output was: " << fx.output;
    EXPECT_LT(bedZ, 2.0) << "output was: " << fx.output;
}

TEST(ProbeE2E, ProbeSessionRejectsMoveDuringDeactivate)
{
    // activate/deactivate gcode that moves the toolhead is a command
    // error upstream ("Toolhead moved during probe ... script").
    ProbeFixture fx(
        "deactivate_gcode = G1 Z1\n");
    fx.captureOutput();
    fx.homeAll();
    fx.f.emu_->defaultTriggerSteps = 800;
    fx.send("PROBE");
    fx.f.runUntil([&]() {
        return fx.output.find("!!") != std::string::npos ||
               fx.output.find("Result: at") != std::string::npos;
    });
    // The probe itself succeeds; the post-probe raiseProbe deactivate
    // script runs AFTER the result is reported, so its error appears
    // as a follow-up "!!" line.
    fx.f.pump(0.5);
    EXPECT_NE(fx.output.find("Toolhead moved during probe"),
              std::string::npos)
        << "output was: " << fx.output;
}
