// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_master_delta_calibrate.cpp
 * @brief delta_calibrate master tests: measurements_to_distances and
 *        mathutil.coordinate_descent math, DELTA_ANALYZE argument
 *        validation, and a full DELTA_CALIBRATE manual-probe run on
 *        delta kinematics over the real-MCU loopback fixture.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "master_mcu_fixture.hpp"

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/DeltaCalibrate.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMacro.hpp"
#include "tether/klipper/host/ManualProbe.hpp"
#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/kinematics/DeltaKinematics.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;

namespace {

/// Minimal printer (gcode only, no MCU/toolhead) — enough for the
/// module ctor, DELTA_ANALYZE validation, and reactor-driven math.
struct MathFixture {
    MathFixture()
    {
        printer = std::make_unique<Printer>(reactor, args);
        printer->addObject("pins", std::make_shared<PrinterPins>());
        printer->addObject("gcode",
                           std::make_shared<GcodeDispatch>(*printer));
        registerDeltaCalibrateModule(printer->moduleRegistry());
        gcode = dynamic_cast<GcodeDispatch*>(
            printer->lookupObject("gcode", nullptr).get());
        // Ready without klippy:connect: commands become dispatchable
        // while kin_ stays null (handleConnect never runs).
        printer->sendEvent("klippy:ready");
    }

    /// Load [delta_calibrate] from @p cfgText; returns the object.
    PrinterDeltaCalibrate* load(const std::string& cfgText)
    {
        ConfigFile fc =
            ConfigFileReader::buildFileconfig(cfgText, "test.cfg");
        auto tracking = std::make_shared<ConfigAccessTracking>();
        ConfigWrapper root(printer.get(), &fc, tracking, "printer");
        auto obj = printer->loadObject(root, "delta_calibrate");
        held_.push_back(obj);
        return dynamic_cast<PrinterDeltaCalibrate*>(obj.get());
    }

    /// Pump the reactor in small steps until @p pred or the iteration
    /// budget is exhausted.
    template<typename Pred>
    bool pumpUntil(Pred&& pred, int maxIter = 200000)
    {
        for (int i = 0; i < maxIter; ++i) {
            if (pred())
                return true;
            reactor.pause(reactor.monotonic() + 0.001);
        }
        return pred();
    }

    Reactor reactor;
    StartArgs args;
    std::unique_ptr<Printer> printer;
    GcodeDispatch* gcode = nullptr;
    std::vector<std::shared_ptr<PrinterObject>> held_;
};

/// Plausible linear-delta calibration parameters (degrees for angles).
DeltaCalibration makeCalibration()
{
    return DeltaCalibration(100., {210., 330., 90.},
                            {300., 300., 300.},
                            {0., 0., 0.}, {40., 40., 40.});
}

std::map<std::string, std::vector<double>> measureParams()
{
    return {
        {"SCALE", {2.}},
        {"CENTER_DISTS", {10., 11., 12., 13., 14., 15.}},
        {"CENTER_PILLAR_WIDTHS", {1., 2., 3.}},
        {"OUTER_DISTS", {20., 21., 22., 23., 24., 25.}},
        {"OUTER_PILLAR_WIDTHS", {4., 5., 6., 7., 8., 9.}},
    };
}

// ---------------------------------------------------------------------------
// measurements_to_distances
// ---------------------------------------------------------------------------

TEST(DeltaCalibrateMath, MeasurementsToDistancesSubtractsPillarWidths)
{
    auto cal = makeCalibration();
    const auto out =
        detail::deltaMeasurementsToDistances(measureParams(), cal);

    // 6 center + 6 outer entries.
    ASSERT_EQ(out.size(), 12u);

    // Center pillar widths are reordered [0,2,1,0,2,1] -> {1,3,2,1,3,2};
    // center dist = CENTER_DISTS[i] - width.
    const double expectedCenter[6] = {10. - 1., 11. - 3., 12. - 2.,
                                      13. - 1., 14. - 3., 15. - 2.};
    for (int i = 0; i < 6; ++i)
        EXPECT_DOUBLE_EQ(std::get<0>(out[i]), expectedCenter[i])
            << "center entry " << i;

    // Outer dist = OUTER_DISTS[i] - OUTER_PILLAR_WIDTHS[i] (no reorder).
    for (int i = 0; i < 6; ++i)
        EXPECT_DOUBLE_EQ(std::get<0>(out[6 + i]),
                         20. + i - (4. + i))
            << "outer entry " << i;
}

TEST(DeltaCalibrateMath, MeasurementsToDistancesStablePositionsFinite)
{
    auto cal = makeCalibration();
    const auto out =
        detail::deltaMeasurementsToDistances(measureParams(), cal);
    ASSERT_EQ(out.size(), 12u);
    for (const auto& e : out) {
        for (const auto* sp : {&std::get<1>(e), &std::get<2>(e)}) {
            ASSERT_EQ(sp->size(), 3u);
            for (double v : *sp)
                EXPECT_TRUE(std::isfinite(v));
        }
    }
    // Center and outer stable positions must differ (different XY).
    EXPECT_NE(std::get<1>(out[0]), std::get<1>(out[6]));
    EXPECT_NE(std::get<2>(out[0]), std::get<2>(out[6]));
}

TEST(DeltaCalibrateMath, MeasurementsToDistancesScaleShiftsPositions)
{
    auto cal = makeCalibration();
    auto mp1 = measureParams();
    auto mp2 = measureParams();
    mp2["SCALE"] = {4.}; // double the calibration-object scale
    const auto a =
        detail::deltaMeasurementsToDistances(mp1, cal);
    const auto b =
        detail::deltaMeasurementsToDistances(mp2, cal);
    ASSERT_EQ(a.size(), b.size());
    // Distances are unaffected by SCALE; stable positions move outward.
    for (size_t i = 0; i < a.size(); ++i) {
        EXPECT_DOUBLE_EQ(std::get<0>(a[i]), std::get<0>(b[i]));
        EXPECT_NE(std::get<1>(a[i]), std::get<1>(b[i]))
            << "entry " << i;
    }
}

// ---------------------------------------------------------------------------
// mathutil.coordinate_descent
// ---------------------------------------------------------------------------

TEST(DeltaCalibrateMath, CoordinateDescentConvergesToMinimum)
{
    MathFixture fx;
    auto result = std::make_shared<std::map<std::string, double>>();
    auto finished = std::make_shared<bool>(false);
    // adjParams/errorFunc must outlive the descent's suspensions — the
    // callee takes them by const ref, so temporaries would dangle.
    const std::vector<std::string> adjParams{"a", "b"};
    const std::map<std::string, double> params{{"a", 0.}, {"b", 0.}};
    const std::function<double(const std::map<std::string, double>&)>
        errorFunc = [](const std::map<std::string, double>& p) {
        const double da = p.at("a") - 3.;
        const double db = p.at("b") + 2.;
        return da * da + db * db;
    };
    Task<void> runner = [&fx, &result, &finished, &adjParams, &params,
                         &errorFunc]() -> Task<void> {
        // GCC 13 ICEs when co_awaiting the Task prvalue directly; await a
        // named lvalue instead.
        auto descent = detail::deltaCoordinateDescent(
            fx.reactor, *fx.printer, fx.gcode, adjParams, params,
            errorFunc);
        *result = co_await descent;
        *finished = true;
        co_return;
    }();
    ASSERT_TRUE(fx.pumpUntil([&] { return *finished; }))
        << "coordinate descent did not finish";
    ASSERT_NE(result->count("a"), 0u);
    ASSERT_NE(result->count("b"), 0u);
    EXPECT_NEAR((*result)["a"], 3., 1e-3);
    EXPECT_NEAR((*result)["b"], -2., 1e-3);
}

TEST(DeltaCalibrateMath, CoordinateDescentFlatErrorStopsQuickly)
{
    MathFixture fx;
    auto result = std::make_shared<std::map<std::string, double>>();
    auto finished = std::make_shared<bool>(false);
    const std::vector<std::string> adjParams{"a"};
    const std::map<std::string, double> params{{"a", 1.5}};
    const std::function<double(const std::map<std::string, double>&)>
        errorFunc = [](const std::map<std::string, double>&) { return 1.; };
    Task<void> runner = [&fx, &result, &finished, &adjParams, &params,
                         &errorFunc]() -> Task<void> {
        auto descent = detail::deltaCoordinateDescent(
            fx.reactor, *fx.printer, fx.gcode, adjParams, params,
            errorFunc);
        *result = co_await descent;
        *finished = true;
        co_return;
    }();
    // Constant error -> every probe fails -> dp shrinks 0.9/round;
    // ~131 rounds to fall below the 1e-5 threshold.
    ASSERT_TRUE(fx.pumpUntil([&] { return *finished; }))
        << "coordinate descent did not finish";
    EXPECT_DOUBLE_EQ((*result)["a"], 1.5);
}

// ---------------------------------------------------------------------------
// DELTA_ANALYZE / DELTA_CALIBRATE command validation
// ---------------------------------------------------------------------------

TEST(DeltaCalibrateCmd, RadiusIsRequired)
{
    MathFixture fx;
    EXPECT_THROW(fx.load("[delta_calibrate]\n"), ConfigError);
}

TEST(DeltaCalibrateCmd, WrongParamCountIsError)
{
    MathFixture fx;
    ASSERT_NE(fx.load("[delta_calibrate]\nradius = 100\n"), nullptr);
    // needAck=false so CommandError propagates synchronously.
    EXPECT_THROW(fx.gcode->processCommands(
                     {"DELTA_ANALYZE CENTER_DISTS=1,2,3"}, false),
                 CommandError);
    EXPECT_THROW(fx.gcode->processCommands(
                     {"DELTA_ANALYZE CENTER_PILLAR_WIDTHS=1,2"}, false),
                 CommandError);
    EXPECT_THROW(fx.gcode->processCommands(
                     {"DELTA_ANALYZE OUTER_PILLAR_WIDTHS=1,2,3,4,5"},
                     false),
                 CommandError);
}

TEST(DeltaCalibrateCmd, UnparseableParamIsError)
{
    MathFixture fx;
    ASSERT_NE(fx.load("[delta_calibrate]\nradius = 100\n"), nullptr);
    EXPECT_THROW(fx.gcode->processCommands(
                     {"DELTA_ANALYZE SCALE=abc"}, false),
                 CommandError);
    EXPECT_THROW(fx.gcode->processCommands(
                     {"DELTA_ANALYZE CENTER_DISTS=1,x,3,4,5,6"}, false),
                 CommandError);
}

TEST(DeltaCalibrateCmd, UnknownCalibrateActionIsError)
{
    MathFixture fx;
    ASSERT_NE(fx.load("[delta_calibrate]\nradius = 100\n"), nullptr);
    EXPECT_THROW(fx.gcode->processCommands(
                     {"DELTA_ANALYZE CALIBRATE=bogus"}, false),
                 CommandError);
}

TEST(DeltaCalibrateCmd, ExtendedNeedsAllMeasurements)
{
    MathFixture fx;
    ASSERT_NE(fx.load("[delta_calibrate]\nradius = 100\n"), nullptr);
    // Only SCALE + CENTER_DISTS recorded -> fewer than 5 entries.
    fx.gcode->processCommands(
        {"DELTA_ANALYZE CENTER_DISTS=1,2,3,4,5,6"}, false);
    EXPECT_THROW(fx.gcode->processCommands(
                     {"DELTA_ANALYZE CALIBRATE=extended"}, false),
                 CommandError);
}

TEST(DeltaCalibrateCmd, ExtendedNeedsPriorProbeOrDistances)
{
    MathFixture fx;
    ASSERT_NE(fx.load("[delta_calibrate]\nradius = 100\n"), nullptr);
    // No measurements at all -> falls back to last_distances_ (empty),
    // then requires last_probe_positions.
    EXPECT_THROW(fx.gcode->processCommands(
                     {"DELTA_ANALYZE CALIBRATE=extended"}, false),
                 CommandError);
}

TEST(DeltaCalibrateCmd, ExtendedOnNonDeltaIsConfigError)
{
    MathFixture fx;
    ASSERT_NE(fx.load("[delta_calibrate]\nradius = 100\n"), nullptr);
    // Supply all five measurement groups so the kinematics dispatch is
    // reached; kin_ is null (no klippy:connect) -> non-delta error.
    EXPECT_THROW(fx.gcode->processCommands(
                     {"DELTA_ANALYZE CENTER_DISTS=1,2,3,4,5,6 "
                      "CENTER_PILLAR_WIDTHS=1,1,1 "
                      "OUTER_DISTS=2,2,2,2,2,2 "
                      "OUTER_PILLAR_WIDTHS=1,1,1,1,1,1 "
                      "SCALE=1 CALIBRATE=extended"},
                     false),
                 ConfigError);
}

TEST(DeltaCalibrateCmd, ManualHeightUnparseableIsError)
{
    MathFixture fx;
    ASSERT_NE(fx.load("[delta_calibrate]\nradius = 100\n"), nullptr);
    EXPECT_THROW(fx.gcode->processCommands(
                     {"DELTA_ANALYZE MANUAL_HEIGHT=abc"}, false),
                 CommandError);
}

TEST(DeltaCalibrateCmd, CommandsAreRegistered)
{
    MathFixture fx;
    ASSERT_NE(fx.load("[delta_calibrate]\nradius = 100\n"), nullptr);
    const auto& help = fx.gcode->getCommandHelp();
    EXPECT_NE(help.find("DELTA_CALIBRATE"), help.end());
    EXPECT_NE(help.find("DELTA_ANALYZE"), help.end());
}

// ---------------------------------------------------------------------------
// E2E: DELTA_CALIBRATE manual probe on delta kinematics
// ---------------------------------------------------------------------------

namespace {

std::string deltaTowerSection(char tower, int stepPin)
{
    return std::string("[stepper_") + tower + "]\n" +
           "step_pin = mcu:PC" + std::to_string(stepPin) + "\n" +
           "dir_pin = mcu:PC" + std::to_string(stepPin + 1) + "\n" +
           "rotation_distance = 40\n"
           "microsteps = 16\n"
           "full_steps_per_rotation = 200\n"
           "position_min = 0\n"
           "position_max = 400\n"
           "endstop_pin = mcu:PC" + std::to_string(stepPin + 8) + "\n"
           // Endstop near the bottom of tower travel -> effector
           // homes near the top (~z=97), leaving room to probe down.
           "position_endstop = 380\n"
           "arm_length = 300\n"
           "homing_speed = 50\n"
           "homing_retract_dist = 5\n";
}

std::string deltaConfig(const std::string& extra = "")
{
    return std::string(
               "[printer]\nkinematics = delta\n\n"
               "[mcu]\nserial = /tmp/klipper_homing_test\n\n"
               "[printer]\n"
               "kinematics = delta\n"
               "max_velocity = 200\n"
               "max_accel = 2000\n"
               "delta_radius = 100\n"
               // Probe ring reaches ~57 mm; the retract after homing
               // needs headroom below z=0.
               "minimum_z_position = -20\n") +
           deltaTowerSection('a', 0) + deltaTowerSection('b', 2) +
           deltaTowerSection('c', 4) +
           // radius=60 keeps the outer scatter point (~57 mm) well
           // inside the delta's reachable radius.
           "[delta_calibrate]\n"
           "radius = 60\n" +
           extra;
}

struct DeltaFixture {
    DeltaFixture(const std::string& extra = "")
        : f(deltaConfig(extra),
             [](ModuleRegistry& reg) {
                 registerGcodeMacroModule(reg);
                 registerManualProbeModule(reg);
                 registerDeltaCalibrateModule(reg);
             })
    {
        f.printer->addObject(
            "configfile",
            std::make_shared<PrinterConfig>(f.printer.get()));
        f.toolhead = f.makeToolHead({"delta_calibrate"});
        // makeToolHead only loads gcode_move/homing — manual_probe
        // (upstream toolhead default module) loads on demand.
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

    /// G28 then settle (KinematicsMaster delta homeAll — no pre-position
    /// for delta: cartesian setPosition can request unreachable tower
    /// coordinates).
    void homeAll()
    {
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

    /// Cartesian Z derived from commanded stepper positions — the same
    /// quantity ManualProbeHelper::getKinematicsPos reports and TESTZ
    /// bases its target on.  Moves are queued asynchronously, so this
    /// trails commandedPos_ until the step queue catches up.
    double kinZ()
    {
        auto* kin = f.toolhead->getKinematics();
        StepperPositions spos;
        for (MCUStepper* s : kin->getSteppers())
            spos[s->getName()] = s->getCommandedPosition();
        const auto pos = kin->calcPosition(spos);
        return pos.size() > 2 ? pos[2] : 0.;
    }

    /// Drive one manual-probe point: wait for the manual probe banner,
    /// wait for the queued descent to horizontal_move_z (5 mm) to
    /// actually execute, descend 0.5 mm, then accept.
    void driveManualPoint(size_t& seen)
    {
        const std::string banner = "Starting manual Z probe";
        f.runUntil([&]() {
            return output.find(banner, seen) != std::string::npos;
        });
        ASSERT_NE(output.find(banner, seen), std::string::npos)
            << "output was: " << output;
        seen = output.find(banner, seen) + banner.size();
        // The banner prints while the raise/moveNext moves are still
        // queued; TESTZ derives its target from stepper positions, so
        // it must wait for the descent to land near z=5.
        f.runUntil([&]() { return kinZ() < 5.5; });
        send("TESTZ Z=-0.5");
        f.runUntil([&]() {
            return output.find("Z position:", seen) !=
                   std::string::npos;
        });
        send("ACCEPT");
        f.pump(0.05);
    }

    std::string output;
    HomingFixture f;
    GcodeDispatch* gcode_ = nullptr;
};

} // namespace

TEST(DeltaCalibrateE2E, ManualProbeCalibratesAndSaves)
{
    DeltaFixture fx;
    fx.homeAll();
    // Endstop homing needs the emu's default (move-end) trigger.
    // Pre-position near probe height: ManualProbeHelper caches the
    // kinematics position (derived from generated stepper positions)
    // under the static commanded_pos on its first report, and TESTZ
    // bases its target on that cached value.  Starting the probe
    // sequence from z=380 would feed a stale z into the first TESTZ.
    fx.send("G1 Z5 F600");
    fx.f.runUntil([&]() { return fx.kinZ() < 5.5; });

    // The probe descents need a mid-move trigger (set only now so the
    // long G1 above doesn't trip the tower endstops).
    fx.f.emu_->defaultTriggerSteps = 800;

    fx.send("DELTA_CALIBRATE");

    // 7 default points (center + 6-point scatter ring).
    size_t seen = 0;
    for (int i = 0; i < 7; ++i)
        fx.driveManualPoint(seen);

    // calculate_params runs the coordinate descent asynchronously;
    // the SAVE_CONFIG notice marks completion.
    fx.f.runUntil([&]() {
        return fx.output.find(
                   "The SAVE_CONFIG command will update the printer "
                   "config file") != std::string::npos;
    });
    EXPECT_NE(fx.output.find("The SAVE_CONFIG command will update"),
              std::string::npos)
        << "output was: " << fx.output;

    // Autosave picked up the probe heights and manual/delta entries.
    auto* configfile = dynamic_cast<PrinterConfig*>(
        fx.f.printer->lookupObject("configfile", nullptr).get());
    ASSERT_NE(configfile, nullptr);
    const auto& pending = configfile->autosave().pendingItems();
    const auto it = pending.find("delta_calibrate");
    ASSERT_NE(it, pending.end());
    ASSERT_TRUE(it->second.has_value());
    const auto& items = it->second->items;
    // height0..height6 plus their _pos companions.
    for (int i = 0; i < 7; ++i) {
        EXPECT_NE(items.find("height" + std::to_string(i)),
                  items.end())
            << "missing height" << i;
        EXPECT_NE(items.find("height" + std::to_string(i) + "_pos"),
                  items.end())
            << "missing height" << i << "_pos";
    }
}

} // namespace
