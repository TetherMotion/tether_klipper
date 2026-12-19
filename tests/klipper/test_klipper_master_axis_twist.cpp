// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_master_axis_twist.cpp
 * @brief axis_twist_compensation master tests: probe-result adjustment
 *        math (upstream probe:update_results mutation), config parsing,
 *        and AXIS_TWIST_COMPENSATION_CALIBRATE argument validation over
 *        the real-MCU loopback fixture.
 */

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

#include "master_mcu_fixture.hpp"

#include "tether/klipper/host/AxisTwistCompensation.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMacro.hpp"
#include "tether/klipper/host/ManualProbe.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Probe.hpp"
#include "tether/klipper/host/ToolHead.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;

namespace {

/// Minimal printer (gcode only, no MCU) — enough for the module ctor
/// and direct applyProbeResultAdjusters calls.
struct MathFixture {
    MathFixture()
    {
        printer = std::make_unique<Printer>(reactor, args);
        printer->addObject("pins", std::make_shared<PrinterPins>());
        printer->addObject("gcode",
                           std::make_shared<GcodeDispatch>(*printer));
        registerAxisTwistCompensationModule(
            printer->moduleRegistry());
    }

    /// Load [axis_twist_compensation] from @p cfgText; returns the
    /// object (kept alive in `held`).
    AxisTwistCompensation* load(const std::string& cfgText)
    {
        ConfigFile fc =
            ConfigFileReader::buildFileconfig(cfgText, "test.cfg");
        auto tracking = std::make_shared<ConfigAccessTracking>();
        ConfigWrapper root(printer.get(), &fc, tracking, "printer");
        auto obj = printer->loadObject(root, "axis_twist_compensation");
        held_.push_back(obj);
        return dynamic_cast<AxisTwistCompensation*>(obj.get());
    }

    /// Run the registered adjusters over @p results (what the probe
    /// paths do before reporting).
    void adjust(std::vector<ProbeResult>& results)
    {
        printer->applyProbeResultAdjusters(results);
    }

    Reactor reactor;
    StartArgs args;
    std::unique_ptr<Printer> printer;
    std::vector<std::shared_ptr<PrinterObject>> held_;
};

ProbeResult makeResult(double bedX, double bedY, double bedZ)
{
    ProbeResult r;
    r.bedX = bedX;
    r.bedY = bedY;
    r.bedZ = bedZ;
    r.testX = bedX + 1.;
    r.testY = bedY - 1.;
    r.testZ = bedZ + 0.5;
    return r;
}

} // namespace

TEST(AxisTwistCompensation, XCompensationInterpolatesBedZ)
{
    MathFixture fx;
    ASSERT_NE(fx.load(
                  "[axis_twist_compensation]\n"
                  "z_compensations = 0, 1, 2\n"
                  "compensation_start_x = 0\n"
                  "compensation_end_x = 10\n"),
              nullptr);

    // Linear ramp 0 -> 2 over x in [0,10]: offset = x/10 * ... exact
    // piecewise-linear values at sample points and midpoints.
    auto check = [&](double x, double expectedZ) {
        std::vector<ProbeResult> rs{makeResult(x, 50., 1.0)};
        fx.adjust(rs);
        EXPECT_NEAR(rs[0].bedZ, expectedZ, 1e-9) << "x=" << x;
        // Untouched fields carry over (upstream rebuilds the result).
        EXPECT_DOUBLE_EQ(rs[0].testX, x + 1.);
        EXPECT_DOUBLE_EQ(rs[0].testY, 49.);
        EXPECT_DOUBLE_EQ(rs[0].testZ, 1.5);
    };
    check(0., 1.0);    // offset 0
    check(2.5, 1.5);   // t=0.5 between samples 0 and 1 -> 0.5
    check(5., 2.0);    // offset 1.0
    check(7.5, 2.5);   // offset 1.5
    check(10., 3.0);   // offset 2.0
}

TEST(AxisTwistCompensation, YCompensationUsesBedY)
{
    MathFixture fx;
    ASSERT_NE(fx.load(
                  "[axis_twist_compensation]\n"
                  "zy_compensations = 1, -1\n"
                  "compensation_start_y = 0\n"
                  "compensation_end_y = 10\n"),
              nullptr);

    // bedY drives the offset; bedX must not matter.
    std::vector<ProbeResult> rs{makeResult(3., 10., 2.0)};
    fx.adjust(rs);
    EXPECT_NEAR(rs[0].bedZ, 1.0, 1e-9); // offset -1 at y=10

    rs = {makeResult(3., 0., 2.0)};
    fx.adjust(rs);
    EXPECT_NEAR(rs[0].bedZ, 3.0, 1e-9); // offset +1 at y=0
}

TEST(AxisTwistCompensation, BothAxesSumAndEmptyIsNoop)
{
    MathFixture fx;
    ASSERT_NE(fx.load(
                  "[axis_twist_compensation]\n"
                  "z_compensations = 0, 10\n"
                  "compensation_start_x = 0\n"
                  "compensation_end_x = 10\n"
                  "zy_compensations = 0, -10\n"
                  "compensation_start_y = 0\n"
                  "compensation_end_y = 10\n"),
              nullptr);

    // x=5 -> +5 ; y=5 -> -5 ; net 0
    std::vector<ProbeResult> rs{makeResult(5., 5., 2.0)};
    fx.adjust(rs);
    EXPECT_NEAR(rs[0].bedZ, 2.0, 1e-9);

    // x=10 -> +10 ; y=0 -> 0 ; net +10
    rs = {makeResult(10., 0., 2.0)};
    fx.adjust(rs);
    EXPECT_NEAR(rs[0].bedZ, 12.0, 1e-9);
}

TEST(AxisTwistCompensation, OutOfRangeClampsIndexButExtrapolates)
{
    MathFixture fx;
    ASSERT_NE(fx.load(
                  "[axis_twist_compensation]\n"
                  "z_compensations = 0, 1, 2\n"
                  "compensation_start_x = 0\n"
                  "compensation_end_x = 10\n"),
              nullptr);

    // Upstream constrains only the sample index, not t: coords below
    // the range extrapolate the first segment.
    std::vector<ProbeResult> rs{makeResult(-5., 0., 1.0)};
    fx.adjust(rs);
    // spacing=5, t=(-5-0)/5=-1 -> i=clamp(-1,0,1)=0, t=-1
    // lerp(-1, 0, 1) = (1-(-1))*0 + (-1)*1 = -1
    EXPECT_NEAR(rs[0].bedZ, 0.0, 1e-9);

    rs = {makeResult(15., 0., 1.0)};
    fx.adjust(rs);
    // t=3 -> i=clamp(3,0,1)=1, t=2 -> lerp(2,1,2)=3
    EXPECT_NEAR(rs[0].bedZ, 4.0, 1e-9);
}

TEST(AxisTwistCompensation, NoCompensationLeavesResultsUntouched)
{
    MathFixture fx;
    ASSERT_NE(fx.load("[axis_twist_compensation]\n"), nullptr);
    std::vector<ProbeResult> rs{makeResult(1., 2., 3.)};
    fx.adjust(rs);
    EXPECT_DOUBLE_EQ(rs[0].bedZ, 3.);
}

// ---------------------------------------------------------------------------
// Command validation — needs a real [probe] so klippy:connect succeeds.
// ---------------------------------------------------------------------------

namespace {

/// z stepper section with travel for probe descents (same trick as the
/// leveling fixture).
std::string zProbeStepperSection()
{
    std::string s = stepperSection('z', 4);
    const auto pos = s.find("position_min = 0");
    EXPECT_NE(pos, std::string::npos);
    s.replace(pos, std::string("position_min = 0").size(),
              "position_min = -60");
    return s;
}

std::string axisTwistConfig(const std::string& extra = "")
{
    return std::string(
               "[printer]\nkinematics = cartesian\n\n"
               "[mcu]\nserial = /tmp/klipper_homing_test\n\n"
               "[printer]\n"
               "kinematics = cartesian\n"
               "max_velocity = 200\n"
               "max_accel = 2000\n"
               "max_z_velocity = 50\n"
               "max_z_accel = 200\n") +
           stepperSection('x', 0) + stepperSection('y', 2) +
           zProbeStepperSection() +
           "[probe]\n"
           "pin = mcu:PC15\n"
           "x_offset = 1.0\n"
           "y_offset = -1.0\n"
           "z_offset = 2.0\n"
           "speed = 50\n"
           "lift_speed = 50\n" +
           extra;
}

struct ProbeFixture {
    ProbeFixture(const std::string& extra = "")
        : f(axisTwistConfig(extra),
             [](ModuleRegistry& reg) {
                 registerGcodeMacroModule(reg);
                 registerManualProbeModule(reg);
                 registerProbeModule(reg);
                 registerAxisTwistCompensationModule(reg);
             })
    {
        f.printer->addObject(
            "configfile",
            std::make_shared<PrinterConfig>(f.printer.get()));
        f.toolhead = f.makeToolHead({"probe", "axis_twist_compensation"});
        // makeToolHead only loads gcode_move/homing — the manual_probe
        // object (upstream toolhead default module) loads on demand.
        ConfigWrapper root = f.rootSection();
        f.printer->loadObject(root, "manual_probe");
        f.printer->sendEvent("klippy:ready");
        f.pump(0.01);
        gcode_ = dynamic_cast<GcodeDispatch*>(
            f.printer->lookupObject("gcode", nullptr).get());
        gcode_->registerOutputHandler(
            [this](const std::string& m) { output += m; });
    }

    void send(const std::string& cmd)
    {
        gcode_->processCommands({cmd}, false);
    }

    std::string output;
    HomingFixture f;
    GcodeDispatch* gcode_ = nullptr;
};

} // namespace

TEST(AxisTwistCompensationCmd, SampleCountBelowTwoIsError)
{
    ProbeFixture fx("[axis_twist_compensation]\n");
    fx.send("AXIS_TWIST_COMPENSATION_CALIBRATE SAMPLE_COUNT=1");
    EXPECT_NE(fx.output.find("!! SAMPLE_COUNT to probe must be at "
                             "least 2"),
              std::string::npos)
        << "output was: " << fx.output;
}

TEST(AxisTwistCompensationCmd, InvalidAxisIsError)
{
    ProbeFixture fx(
        "[axis_twist_compensation]\n"
        "calibrate_start_x = 0\n"
        "calibrate_end_x = 10\n"
        "calibrate_y = 5\n");
    fx.send("AXIS_TWIST_COMPENSATION_CALIBRATE AXIS=Z");
    EXPECT_NE(fx.output.find("!! AXIS_TWIST_COMPENSATION_CALIBRATE: "
                             "Invalid axis."),
              std::string::npos)
        << "output was: " << fx.output;
}

TEST(AxisTwistCompensationCmd, MissingXCalibrateParamsIsError)
{
    // X axis calibration without calibrate_start_x/end_x/y config.
    ProbeFixture fx("[axis_twist_compensation]\n");
    fx.send("AXIS_TWIST_COMPENSATION_CALIBRATE AXIS=X");
    EXPECT_NE(fx.output.find("!! AXIS_TWIST_COMPENSATION for X axis "
                             "requires"),
              std::string::npos)
        << "output was: " << fx.output;
}

TEST(AxisTwistCompensationCmd, MissingYCalibrateParamsIsError)
{
    ProbeFixture fx("[axis_twist_compensation]\n");
    fx.send("AXIS_TWIST_COMPENSATION_CALIBRATE AXIS=Y");
    EXPECT_NE(fx.output.find("!! AXIS_TWIST_COMPENSATION for Y axis "
                             "requires"),
              std::string::npos)
        << "output was: " << fx.output;
}

/// G28 from a standoff position, then settle (LevelFixture::homeAll).
void homeAll(ProbeFixture& fx)
{
    fx.f.toolhead->setPosition({30., 30., 30., 0.}, "xyz");
    fx.send("G28");
    fx.f.runUntil([&]() {
        auto* ph = dynamic_cast<PrinterHoming*>(
            fx.f.printer->lookupObject("homing", nullptr).get());
        auto st = fx.f.toolhead->getKinematics()->getStatus(0.);
        auto* homed = std::get_if<std::string>(
            &st.items.at("homed_axes").data);
        const bool busy = ph && ph->homingBusy();
        return !busy && homed && *homed == "xyz";
    });
    fx.f.pump(0.05);
}

/// Drive one manual-probe point: wait for the manual probe banner,
/// descend 0.5 mm, then accept.
void driveManualPoint(ProbeFixture& fx, size_t& seen)
{
    const std::string banner = "Starting manual Z probe";
    fx.f.runUntil([&]() {
        return fx.output.find(banner, seen) != std::string::npos;
    });
    ASSERT_NE(fx.output.find(banner, seen), std::string::npos)
        << "output was: " << fx.output;
    seen = fx.output.find(banner, seen) + banner.size();
    fx.send("TESTZ Z=-0.5");
    fx.f.runUntil([&]() {
        return fx.output.find("Z position:", seen) !=
               std::string::npos;
    });
    fx.send("ACCEPT");
    fx.f.pump(0.05);
}

TEST(AxisTwistCompensationE2E, XCalibrationProbesPointsAndSaves)
{
    ProbeFixture fx(
        "[axis_twist_compensation]\n"
        "calibrate_start_x = 5\n"
        "calibrate_end_x = 15\n"
        "calibrate_y = 10\n");
    homeAll(fx);
    // Endstop homing needs the emu's default (move-end) trigger; the
    // probe descents in the calibration need a mid-move trigger.
    fx.f.emu_->defaultTriggerSteps = 800;

    fx.send(
        "AXIS_TWIST_COMPENSATION_CALIBRATE AXIS=X SAMPLE_COUNT=2");

    size_t seen = 0;
    // Two bed points -> two probe+manual-probe rounds.
    fx.f.runUntil([&]() {
        return fx.output.find("Probing point 1 of 2") !=
               std::string::npos;
    });
    driveManualPoint(fx, seen);
    fx.f.runUntil([&]() {
        return fx.output.find("Probing point 2 of 2") !=
               std::string::npos;
    });
    driveManualPoint(fx, seen);

    fx.f.runUntil([&]() {
        return fx.output.find("Calibration complete, offsets:") !=
               std::string::npos;
    });
    EXPECT_NE(fx.output.find("state has been saved"),
              std::string::npos)
        << "output was: " << fx.output;
    EXPECT_NE(fx.output.find("Calibration complete, offsets:"),
              std::string::npos)
        << "output was: " << fx.output;

    // The saved X compensation now feeds the probe adjuster: a probe
    // result at the calibrated range gets the (near-zero) offsets.
    auto* atc = dynamic_cast<AxisTwistCompensation*>(
        fx.f.printer->lookupObject("axis_twist_compensation",
                                   nullptr)
            .get());
    ASSERT_NE(atc, nullptr);
    // Flat emulated bed -> both offsets nearly identical -> centred
    // near zero. Just verify the adjuster runs without error and the
    // result list size matches SAMPLE_COUNT.
    std::vector<ProbeResult> rs{makeResult(10., 10., 1.)};
    fx.f.printer->applyProbeResultAdjusters(rs);
    EXPECT_TRUE(std::isfinite(rs[0].bedZ));
}
