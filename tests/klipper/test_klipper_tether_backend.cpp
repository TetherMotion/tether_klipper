// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_tether_backend.cpp
 * @brief Tests for the runtime-selectable motion executor: the
 *        [printer] motion_executor config key, the programmatic
 *        HostInstance/ToolHead override, and end-to-end step
 *        generation through the TetherKernel backend (MotionExecutor
 *        windows -> IStepSource -> itersolveGenStepsRange ->
 *        StepCompress -> queue_step).
 */

#include <gtest/gtest.h>

#include <array>
#include <cmath>

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/config/StandardCommands.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/BedMesh.hpp"
#include "tether/klipper/host/GcodeMove.hpp"
#include "tether/klipper/host/GcodeArcs.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/Extruder.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Heaters.hpp"
#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuClockSync.hpp"
#include "tether/klipper/host/MotionSupport.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/host/Webhooks.hpp"
#include "tether/klipper/motion/MotionQueuing.hpp"
#include "tether/klipper/motion/MotionTranslator.hpp"
#include "tether/klipper/motion/TetherMotionBackend.hpp"
#include "tether/klipper/transport/LoopbackTransport.hpp"
#include "tether/motion_planner/executor/MotionExecutor.hpp"
#include "tether/motion_planner/geometry/NurbsCurve.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;
using namespace tether::klipper::motion;

namespace {

constexpr double kFreq = 1.0e6;

/// Deterministic clock sync (print time == reactor monotonic offset).
class FakeSync : public McuClockSync {
public:
    explicit FakeSync(Reactor& reactor) : McuClockSync(reactor) {}

    double t0 = 0.;

    int64_t printTimeToClock(double printTime) const override
    {
        return static_cast<int64_t>(printTime * kFreq);
    }
    double clockToPrintTime(int64_t clock) const override
    {
        return static_cast<double>(clock) / kFreq;
    }
    int64_t getClock(double eventtime) const override
    {
        return static_cast<int64_t>((eventtime - t0) * kFreq);
    }
    double estimateClockSystime(int64_t reqclock) const override
    {
        return t0 + static_cast<double>(reqclock) / kFreq;
    }
    double estimatedPrintTime(double eventtime) const override
    {
        return eventtime - t0;
    }
    int64_t clock32ToClock64(uint32_t clock32) const override
    {
        return clock32;
    }
    std::pair<double, double> calibrateClock(double,
                                             double) override
    {
        return {0., kFreq};
    }
};

std::string stepperSection(char axis, int pinBase)
{
    return std::string("[stepper_") + axis + "]\n" +
           "step_pin = mcu:PC" + std::to_string(pinBase) + "\n" +
           "dir_pin = mcu:PC" + std::to_string(pinBase + 1) + "\n" +
           "rotation_distance = 40\n" +
           "microsteps = 16\n" +
           "full_steps_per_rotation = 200\n" +
           "endstop_pin = mcu:PC" + std::to_string(pinBase + 8) + "\n" +
           "position_min = 0\n" +
           "position_max = 200\n" +
           "position_endstop = 0\n" +
           "homing_positive_dir = false\n";
}

std::string cartesianConfig(const std::string& printerExtra = {})
{
    return std::string(
               "[mcu]\nserial = /tmp/klipper_tb_test\n\n"
               "[printer]\n"
               "kinematics = cartesian\n"
               "max_velocity = 100\n"
               "max_accel = 1000\n"
               "max_z_velocity = 10\n"
               "max_z_accel = 100\n") +
           printerExtra + stepperSection('x', 0) + stepperSection('y', 2) +
           stepperSection('z', 4);
}

struct TbFixture {
    explicit TbFixture(const std::string& config = cartesianConfig())
    {
        printer = std::make_unique<Printer>(reactor, args);
        printer->addObject("pins", std::make_shared<PrinterPins>());
        printer->addObject("gcode",
                           std::make_shared<GcodeDispatch>(*printer));
        addEarlyPrinterObjectsWebhooks(*printer);
        registerMotionSupportModules(printer->moduleRegistry());
        registerHeaterModules(printer->moduleRegistry());
        registerGcodeMoveModule(printer->moduleRegistry());
        registerGcodeArcsModule(printer->moduleRegistry());
        registerBedMeshModule(printer->moduleRegistry());

        fileconfig_ =
            ConfigFileReader::buildFileconfig(config, "test.cfg");
        tracking_ = std::make_shared<ConfigAccessTracking>();

        ConfigWrapper mcuCfg(printer.get(), &fileconfig_, tracking_,
                             "mcu");
        transport_ =
            std::make_shared<transport::LoopbackTransport>();
        sync_ = std::make_shared<FakeSync>(reactor);
        sync_->t0 = reactor.monotonic();
        mcu_ = std::make_shared<Mcu>(mcuCfg, sync_, transport_);
        printer->addObject("mcu", mcu_);
    }

    ConfigWrapper section(const std::string& name)
    {
        return ConfigWrapper(printer.get(), &fileconfig_, tracking_,
                             name);
    }

    std::shared_ptr<ToolHead> makeToolHead(
        std::optional<std::string> executorOverride = std::nullopt)
    {
        ConfigWrapper cfg = section("printer");
        auto th = std::make_shared<ToolHead>(cfg, executorOverride);
        printer->addObject("toolhead", th);
        return th;
    }

    void homeAllAxes(ToolHead& th)
    {
        th.setPosition({0., 0., 0., 0.}, "xyz");
    }

    /// Drive the reactor far enough for queued step generation.
    void pumpSteps()
    {
        reactor.pause(reactor.monotonic() + 1.0);
    }

    Reactor reactor;
    StartArgs args;
    std::unique_ptr<Printer> printer;
    ConfigFile fileconfig_;
    ConfigAccessTrackingPtr tracking_;
    std::shared_ptr<FakeSync> sync_;
    std::shared_ptr<Mcu> mcu_;
    std::shared_ptr<transport::LoopbackTransport> transport_;
};

/// Controllable temperature sensor for the extruder fixture.
class BackendFakeSensor : public TemperatureSensor {
public:
    void setupMinMax(double, double) override {}
    void setupCallback(
        std::function<void(double, double)> cb) override
    {
        callback_ = std::move(cb);
    }
    double getReportTimeDelta() const override { return 0.1; }
    std::pair<double, double> getTemp(double) override
    {
        return {temp_, 0.};
    }

    double temp_ = 0.;
    std::function<void(double, double)> callback_;
};

std::string paExtruderSection(const std::string& extra = {})
{
    return "[extruder]\n"
           "heater_pin = mcu:PC14\n"
           "sensor_type = test_sensor\n"
           "min_temp = 0\n"
           "max_temp = 300\n"
           "control = watermark\n"
           "min_extrude_temp = 0\n"
           "nozzle_diameter = 0.4\n"
           "filament_diameter = 1.75\n"
           "step_pin = mcu:PC15\n"
           "dir_pin = mcu:PC16\n"
           "rotation_distance = 1.538\n"
           "microsteps = 32\n"
           "full_steps_per_rotation = 200\n" +
           extra;
}

PrinterExtruder* addTestExtruder(TbFixture& f)
{
    ConfigWrapper rootCfg = f.section("printer");
    auto heatersObj = f.printer->loadObject(rootCfg, "heaters");
    auto heaters =
        std::dynamic_pointer_cast<PrinterHeaters>(heatersObj);
    if (!heaters)
        throw ConfigError("heaters object has unexpected type");
    heaters->addSensorFactory(
        "test_sensor",
        [](ConfigWrapper&) {
            return std::make_shared<BackendFakeSensor>();
        });
    addPrinterObjectsExtruder(rootCfg);
    auto obj = f.printer->lookupObject("extruder", nullptr);
    return dynamic_cast<PrinterExtruder*>(obj.get());
}

tether::klipper::motion::MotionQueuing* testMotionQueuing(TbFixture& f)
{
    auto obj = f.printer->lookupObject("motion_queuing", nullptr);
    return dynamic_cast<tether::klipper::motion::MotionQueuing*>(
        obj.get());
}

/// Minimal ExtraAxisHandler (mirrors the toolhead test's FakeExtraAxis).
class FakeExtraAxis : public ExtraAxisHandler {
public:
    explicit FakeExtraAxis(std::string name) : name_(std::move(name)) {}
    std::string getName() const override { return name_; }
    void processMove(double, motion::Move&, size_t) override {}
    void checkMove(motion::Move&, size_t) override {}
    double calcJunction(const motion::Move&, const motion::Move& mv,
                        size_t) const override
    {
        return mv.maxCruiseV2;
    }
    StatusValue getAxisStatus(double) override { return statusNull(); }
    std::string getAxisGcodeId() const override { return ""; }
    std::string name_;
};

double commandedPos(ToolHead& th, const char* stepperName)
{
    for (auto* s : th.getKinematics()->getSteppers())
        if (s->getName() == stepperName)
            return s->getCommandedPosition();
    return std::numeric_limits<double>::quiet_NaN();
}

} // namespace

// ---------------------------------------------------------------------------
// Backend selection
// ---------------------------------------------------------------------------

TEST(TetherBackend, ConfigKeySelectsTetherKernel)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n"));
    auto th = f.makeToolHead();
    f.homeAllAxes(*th);

    th->move({10., 0., 0., 0.}, 60.);
    th->flushStepGeneration();
    f.pumpSteps();

    EXPECT_NEAR(commandedPos(*th, "stepper_x"), 10., 1e-6);
    EXPECT_NEAR(commandedPos(*th, "stepper_y"), 0., 1e-6);
    EXPECT_GT(th->printTime(), 0.);
}

TEST(TetherBackend, ProgrammaticOverrideSelectsTetherKernel)
{
    // No config key — the ToolHead ctor override wins.
    TbFixture f;
    auto th = f.makeToolHead("tether");
    f.homeAllAxes(*th);

    th->move({0., 5., 0., 0.}, 60.);
    th->flushStepGeneration();
    f.pumpSteps();

    EXPECT_NEAR(commandedPos(*th, "stepper_y"), 5., 1e-6);
    EXPECT_NEAR(commandedPos(*th, "stepper_x"), 0., 1e-6);
}

TEST(TetherBackend, OverrideBeatsConfigKey)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n"));
    // Explicit "trapq" override wins over the config key.
    auto th = f.makeToolHead("trapq");
    f.homeAllAxes(*th);

    th->move({8., 0., 0., 0.}, 60.);
    th->flushStepGeneration();
    f.pumpSteps();

    EXPECT_NEAR(commandedPos(*th, "stepper_x"), 8., 1e-6);
}

TEST(TetherBackend, DefaultRemainsTrapQ)
{
    TbFixture f;
    auto th = f.makeToolHead();
    f.homeAllAxes(*th);

    th->move({6., 0., 0., 0.}, 60.);
    th->flushStepGeneration();
    f.pumpSteps();

    EXPECT_NEAR(commandedPos(*th, "stepper_x"), 6., 1e-6);
}

TEST(TetherBackend, InvalidExecutorNameRejected)
{
    TbFixture f(cartesianConfig("motion_executor = bogus\n"));
    EXPECT_THROW(f.makeToolHead(), ConfigError);
}

TEST(TetherBackend, UnknownOverrideRejected)
{
    TbFixture f;
    EXPECT_THROW(f.makeToolHead("warp9"), ConfigError);
}

// ---------------------------------------------------------------------------
// TetherKernel semantics
// ---------------------------------------------------------------------------

TEST(TetherBackend, DwellAdvancesPrintTime)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n"));
    auto th = f.makeToolHead();
    f.homeAllAxes(*th);

    const double before = th->printTime();
    th->dwell(0.5);
    EXPECT_NEAR(th->printTime(), before + 0.5, 1e-6);
}

TEST(TetherBackend, EMovesWithoutExtruderFail)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n"));
    auto th = f.makeToolHead();
    f.homeAllAxes(*th);

    EXPECT_THROW(th->move({0., 0., 0., 1.}, 10.), CommandError);
}

TEST(TetherBackend, NonExtruderExtraAxisRejected)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n"));
    auto th = f.makeToolHead();
    f.homeAllAxes(*th);

    FakeExtraAxis aux("aux");
    EXPECT_THROW(th->addExtraAxis(&aux, 0.), ConfigError);
}

TEST(TetherBackend, SetPositionRebasesWithoutMotion)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n"));
    auto th = f.makeToolHead();

    th->setPosition({20., 0., 0., 0.}, "x");
    EXPECT_DOUBLE_EQ(th->getPosition()[0], 20.);

    // A move from the rebased position generates correct steps.
    th->move({25., 0., 0., 0.}, 60.);
    th->flushStepGeneration();
    f.pumpSteps();
    EXPECT_NEAR(commandedPos(*th, "stepper_x"), 25., 1e-6);
}

TEST(TetherBackend, MultiMoveSequenceTracksPosition)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n"));
    auto th = f.makeToolHead();
    f.homeAllAxes(*th);

    th->move({10., 0., 0., 0.}, 60.);
    th->move({10., 10., 0., 0.}, 60.);
    th->move({20., 10., 5., 0.}, 60.);
    th->flushStepGeneration();
    ASSERT_NO_THROW(testMotionQueuing(f)->flushAllStepsSync());
    f.pumpSteps();

    EXPECT_NEAR(commandedPos(*th, "stepper_x"), 20., 1e-6);
    EXPECT_NEAR(commandedPos(*th, "stepper_y"), 10., 1e-6);
    EXPECT_NEAR(commandedPos(*th, "stepper_z"), 5., 1e-6);
}

TEST(TetherBackend, ConfigurableCornerModeChangesExactPathCornering)
{
    const auto runCornerSequence = [](const std::string& mode) {
        TbFixture f(cartesianConfig(
            "motion_executor = tether\n"
            "square_corner_velocity = 50\n"
            "path_corner_mode = " + mode + "\n"));
        auto th = f.makeToolHead();
        f.homeAllAxes(*th);

        // Prime normal scheduling, then queue both perpendicular legs in
        // one exact-path window so the corner contract — not a semantic
        // flush — determines the corner velocity.
        th->move({0.01, 0., 0., 0.}, 10.);
        th->flushStepGeneration();
        testMotionQueuing(f)->flushAllStepsSync();
        const double t0 = th->printTime();
        th->move({20., 0., 0., 0.}, 50.);
        th->move({20., 20., 0., 0.}, 50.);
        th->flushStepGeneration();
        return th->printTime() - t0;
    };

    const double exactStopDuration = runCornerSequence("exact_stop");
    const double junctionDuration =
        runCornerSequence("junction_deviation");

    // ExactStop must physically brake the 90° corner to zero vector
    // velocity. The Klipper compatibility heuristic may carry the
    // configured square-corner velocity through it and is therefore
    // measurably shorter (while still being an explicitly opt-in
    // approximation, not the CNC-safe default).
    EXPECT_GT(exactStopDuration, junctionDuration * 1.02)
        << "exact=" << exactStopDuration << " junction=" << junctionDuration;
}

TEST(TetherBackend, InvalidCornerModeRejected)
{
    TbFixture f(cartesianConfig(
        "motion_executor = tether\n"
        "path_corner_mode = definitely_not_a_mode\n"));
    EXPECT_THROW(f.makeToolHead(), ConfigError);
}

TEST(TetherBackend, ExtrusionDoesNotSlowSpatialFeedrate)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection("max_extrude_cross_section = 3\n"));
    auto th = f.makeToolHead();
    PrinterExtruder* ext = addTestExtruder(f);
    ASSERT_NE(ext, nullptr);
    f.homeAllAxes(*th);

    // Prime the normal queuing state so the two measured moves have the
    // same scheduling constant (if any), then compare two geometrically
    // identical 1 mm X moves: the second additionally extrudes 1 mm.
    th->move({0.01, 0., 0., 0.}, 10.);
    th->flushStepGeneration();
    testMotionQueuing(f)->flushAllStepsSync();

    const double t0 = th->printTime();
    th->move({1.01, 0., 0., 0.}, 1.);
    th->flushStepGeneration();
    testMotionQueuing(f)->flushAllStepsSync();
    const double plainDur = th->printTime() - t0;

    const double t1 = th->printTime();
    th->move({2.01, 0., 0., 1.}, 1.);
    th->flushStepGeneration();
    testMotionQueuing(f)->flushAllStepsSync();
    const double extrudingDur = th->printTime() - t1;

    // Klipper F is spatial XYZ surface feed; E is slaved to that motion.
    // Treating E as a fourth Euclidean feed dimension made this move
    // sqrt(2)x longer instead.
    EXPECT_NEAR(extrudingDur, plainDur, 0.04 * plainDur)
        << "plain=" << plainDur << " extruding=" << extrudingDur;
}

TEST(TetherBackend, DiagonalMoveUsesSpatialResultantAcceleration)
{
    const auto measure = [](const std::vector<double>& target) {
        std::string cfg = cartesianConfig("motion_executor = tether\n");
        const std::string needle = "max_accel = 1000\n";
        const auto pos = cfg.find(needle);
        EXPECT_NE(pos, std::string::npos);
        cfg.replace(pos, needle.size(), "max_accel = 10\n");
        const std::string zNeedle = "max_z_accel = 100\n";
        const auto zPos = cfg.find(zNeedle);
        EXPECT_NE(zPos, std::string::npos);
        cfg.replace(zPos, zNeedle.size(), "max_z_accel = 10\n");

        // Use an identical fresh scheduling state for both directions.
        // Reusing one toolhead conflates the move duration with the
        // NeedPrime re-anchor offset left by the preceding flush.
        TbFixture f(cfg);
        auto th = f.makeToolHead();
        f.homeAllAxes(*th);
        th->move({0.01, 0., 0., 0.}, 100.);
        th->flushStepGeneration();
        testMotionQueuing(f)->flushAllStepsSync();

        const double t0 = th->printTime();
        th->move(target, 100.);
        th->flushStepGeneration();
        testMotionQueuing(f)->flushAllStepsSync();
        return th->printTime() - t0;
    };

    // Two short rest-to-rest moves with the same 10 mm spatial length.
    // They are acceleration dominated, so treating max_accel as independent
    // per-axis authority would make the diagonal sqrt(2) times faster.
    const double xDuration = measure({10.01, 0., 0., 0.});
    const double invSqrt2 = 1. / std::sqrt(2.);
    const double diagonalDuration = measure(
        {0.01 + 10. * invSqrt2, 10. * invSqrt2, 0., 0.});

    EXPECT_NEAR(diagonalDuration, xDuration, 0.06 * xDuration)
        << "x=" << xDuration << " diagonal=" << diagonalDuration;
}

TEST(TetherBackend, ZAxisAccelerationLimitIsEnforcedByExecutor)
{
    std::string cfg = cartesianConfig("motion_executor = tether\n");
    const std::string needle = "max_z_accel = 100\n";
    const auto pos = cfg.find(needle);
    ASSERT_NE(pos, std::string::npos);
    cfg.replace(pos, needle.size(), "max_z_accel = 10\n");

    TbFixture f(cfg);
    auto th = f.makeToolHead();
    f.homeAllAxes(*th);

    th->move({0., 0., 0.01, 0.}, 10.);
    th->flushStepGeneration();
    testMotionQueuing(f)->flushAllStepsSync();

    const double t0 = th->printTime();
    th->move({0., 0., 5., 0.}, 10.);
    th->flushStepGeneration();
    testMotionQueuing(f)->flushAllStepsSync();
    const double dur = th->printTime() - t0;

    // A 5 mm Z move at 10 mm/s with 10 mm/s² acceleration is a triangular
    // profile of about 1.41 s. If Z incorrectly inherits max_accel=1000
    // the same move takes only about half a second.
    EXPECT_GT(dur, 1.15);
}

TEST(TetherBackend, JerkLimitWiresIntoExecutorLimits)
{
    TbFixture f(cartesianConfig("motion_executor = tether\nmax_jerk = 50\nmax_z_jerk = 25\n"));
    auto th = f.makeToolHead();
    auto* tb = dynamic_cast<motion::TetherMotionBackend*>(
        th->motionBackend());
    ASSERT_NE(tb, nullptr);
    const auto& lim = tb->baseLimits();
    EXPECT_TRUE(lim.axis.jerkLimitEnabled);
    EXPECT_TRUE(lim.path.jerkLimitEnabled);
    EXPECT_DOUBLE_EQ(lim.axis.maxJerk[0], 50.);
    EXPECT_DOUBLE_EQ(lim.axis.maxJerk[2], 25.);
    EXPECT_DOUBLE_EQ(lim.path.maxPathJerk, 50.);
}

TEST(TetherBackend, NoJerkLimitByDefault)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n"));
    auto th = f.makeToolHead();
    auto* tb = dynamic_cast<motion::TetherMotionBackend*>(
        th->motionBackend());
    ASSERT_NE(tb, nullptr);
    EXPECT_FALSE(tb->baseLimits().axis.jerkLimitEnabled);
    EXPECT_FALSE(tb->baseLimits().path.jerkLimitEnabled);
}

TEST(TetherBackend, SnapLimitWiresIntoExecutorLimits)
{
    TbFixture f(cartesianConfig("motion_executor = tether\nmax_jerk = 200\nmax_snap = 2000\n"));
    auto th = f.makeToolHead();
    auto* tb = dynamic_cast<motion::TetherMotionBackend*>(
        th->motionBackend());
    ASSERT_NE(tb, nullptr);
    EXPECT_TRUE(tb->baseLimits().axis.snapLimitEnabled);
    EXPECT_DOUBLE_EQ(tb->baseLimits().axis.maxSnap[0], 2000.);
    EXPECT_DOUBLE_EQ(tb->baseLimits().path.maxPathSnap, 2000.);
}

TEST(TetherBackend, MaxSnapRequiresMaxJerk)
{
    TbFixture f(cartesianConfig("max_snap = 500\n"));
    EXPECT_THROW(f.makeToolHead(), ConfigError);
}

TEST(TetherBackend, SnapLimitAcceptedWithJerk)
{
    TbFixture f(cartesianConfig("max_jerk = 200\nmax_snap = 2000\n"));
    EXPECT_NO_THROW(f.makeToolHead());
}

TEST(TetherBackend, JerkLimitedProfileRespectsAccelContinuity)
{
    using ::MotionPlanner::Vec;
    using tether::motion::executor::IPlanSink;
    using tether::motion::executor::MotionExecutor;

    struct CaptureSink final : IPlanSink<4, double> {
        std::vector<MotionPlanner::MotionPlan<4, double>> plans;
        void onPlan(MotionPlanner::MotionPlan<4, double> plan,
                    double) override
        {
            plans.push_back(std::move(plan));
        }
    };

    CaptureSink sink;
    MotionExecutor<4, double> executor(sink);
    auto lim = executor.limits();
    lim.axis.maxVelocity = {100., 100., 10., 100.};
    lim.axis.maxAcceleration = {1000., 1000., 100., 1000.};
    lim.axis.maxJerk = {50., 50., 50., 50.};
    lim.axis.jerkLimitEnabled = true;
    lim.path.maxPathJerk = 50.;
    lim.path.jerkLimitEnabled = true;
    lim.path.maxPathSnap = 1e15;
    executor.setKinematicLimits(lim);
    executor.setPosition({0., 0., 0., 0.});
    executor.move({10., 0., 0., 0.}, 6000.);
    executor.flush();
    ASSERT_EQ(sink.plans.size(), 1u);
    const auto& plan = sink.plans.front();
    const double dur = static_cast<double>(plan.totalDuration());
    ASSERT_GT(dur, 0.);
    // Acceleration must be continuous: sample the profile and verify the
    // finite-difference jerk never grossly exceeds the configured limit.
    double maxJerkObserved = 0.;
    double prevA = plan.evaluateAt(0.).pathAcceleration;
    const int steps = 2000;
    for (int i = 1; i <= steps; ++i) {
        const double t = dur * i / steps;
        const auto state = plan.evaluateAt(t);
        const double jerk =
            std::abs(state.pathAcceleration - prevA) / (dur / steps);
        maxJerkObserved = std::max(maxJerkObserved, jerk);
        prevA = state.pathAcceleration;
    }
    // Finite differences over-estimate true jerk near zero-crossings of
    // acceleration slope changes; allow generous tolerance but require
    // the same order of magnitude as the configured 50 mm/s^3.
    EXPECT_LT(maxJerkObserved, 200.);
}

TEST(TetherBackend, DeconvTapsNormalizeAndPreactuate)
{
    // Unit-level validation of the inverse-filter tap computation: a
    // first-order pressure impulse response (exponential decay, dt 1 ms,
    // time constant ~10 ms) must invert to a kernel whose weights sum
    // exactly to one — the conservation invariant — and which contains
    // positive-time (pre-actuation) taps, since causal inversion of a
    // low-pass response requires lookahead.
    motion::PressureAdvanceConfig pa;
    pa.enabled = true;
    pa.model = motion::ExtrusionCompensationModel::LTIDeconv;
    pa.deconvDt = 0.001;
    pa.deconvLambda = 1e-5;
    constexpr double r = 0.905;
    double v = 1., sum = 0.;
    std::vector<double> h;
    for (int i = 0; i < 60; ++i) {
        h.push_back(v);
        sum += v;
        v *= r;
    }
    for (double& c : h)
        c /= sum; // DC-gain 1 impulse response
    pa.deconvImpulseResponse = h;

    ASSERT_TRUE(motion::computeDeconvTaps(pa));
    ASSERT_FALSE(pa.deconvTaps.empty());
    double tapSum = 0., posTime = 0.;
    for (const auto& [a, t] : pa.deconvTaps) {
        tapSum += a;
        if (t > 0.)
            posTime += std::fabs(a);
    }
    EXPECT_NEAR(tapSum, 1., 1e-9);
    EXPECT_GT(posTime, 0.)
        << "inverse of a low-pass response must pre-actuate";
    // Tap times must be multiples of dt.
    for (const auto& [a, t] : pa.deconvTaps)
        EXPECT_NEAR(t / pa.deconvDt, std::round(t / pa.deconvDt), 1e-9);
}

TEST(TetherBackend, DeconvConfigValidation)
{
    // Missing impulse response / dt / degenerate response must fail
    // loudly when the extruder module loads; a valid section must
    // parse with the inverse-filter taps computed.
    const std::string base =
        cartesianConfig("motion_executor = tether\n");
    auto expectConfigError = [&](const std::string& extra) {
        TbFixture f(base + paExtruderSection(extra));
        f.makeToolHead();
        EXPECT_THROW(addTestExtruder(f), host::ConfigError);
    };
    expectConfigError("pressure_advance_model = lti_deconv\n"
                      "deconv_dt = 0.001\n");
    expectConfigError("pressure_advance_model = lti_deconv\n"
                      "deconv_impulse_response = 0.5,0.5\n");
    expectConfigError("pressure_advance_model = lti_deconv\n"
                      "deconv_dt = 0.001\n"
                      "deconv_impulse_response = 0.0,0.0\n");

    TbFixture ok(base + paExtruderSection(
                     "pressure_advance_model = lti_deconv\n"
                     "deconv_dt = 0.001\n"
                     "deconv_lambda = 1e-5\n"
                     "deconv_impulse_response = 0.3,0.25,0.2,0.15,0.1\n"));
    ok.makeToolHead();
    PrinterExtruder* ext = nullptr;
    EXPECT_NO_THROW(ext = addTestExtruder(ok));
    ASSERT_NE(ext, nullptr);
    ASSERT_NO_THROW(ext->extruderStepper()->handleConnect());
    const auto& pa = ext->extruderStepper()->pressureAdvanceConfig();
    EXPECT_EQ(pa.model, ExtrusionCompensationModel::LTIDeconv);
    EXPECT_FALSE(pa.deconvTaps.empty());
}

TEST(TetherBackend, DeconvConservesFilamentAndExtendsTail)
{
    // Integration through the real host config path: extrusion with
    // deconvolution active must conserve filament exactly at rest-to-
    // rest (weights sum to one) — within step quantization — and the
    // convolution must visibly extend generation past the raw window
    // end (the post-active tail), proving the kernel is applied during
    // generation rather than the path degenerating to nominal.
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection(
                    "pressure_advance_model = lti_deconv\n"
                    "deconv_dt = 0.001\n"
                    "deconv_lambda = 1e-5\n"
                    "deconv_impulse_response = "
                    "0.095,0.086,0.078,0.070,0.064,0.058,0.052,"
                    "0.047,0.043,0.039,0.035,0.032,0.029,0.026,"
                    "0.023,0.021,0.019,0.017,0.016,0.014,0.013,"
                    "0.012,0.010,0.009,0.009,0.008,0.007,0.006,"
                    "0.006,0.005\n"));
    auto th = f.makeToolHead();
    PrinterExtruder* ext = addTestExtruder(f);
    ASSERT_NE(ext, nullptr);
    auto* es = ext->extruderStepper();
    ASSERT_NE(es, nullptr);
    ASSERT_NE(es->stepper(), nullptr);
    ASSERT_NO_THROW(es->handleConnect());

    const auto& pa = es->pressureAdvanceConfig();
    ASSERT_EQ(pa.model, ExtrusionCompensationModel::LTIDeconv);
    ASSERT_FALSE(pa.deconvTaps.empty());

    f.homeAllAxes(*th);
    th->move({40., 0., 0., 5.}, 30.);
    const double tEnd = th->printTime();
    th->flushStepGeneration();
    testMotionQueuing(f)->flushAllStepsSync();
    f.pumpSteps();
    testMotionQueuing(f)->flushAllStepsSync();

    // Endpoint conservation: rotation_distance=1.538, 32 microsteps,
    // 200 full steps -> step quantum ~0.00024 mm.
    const double stepQuantum = 1.538 / (200. * 32.);
    const double ePos = es->stepper()->mcuToCommandedPosition(
        es->stepper()->getMcuPosition());
    EXPECT_NEAR(ePos, 5., stepQuantum * 1.5);

    // The kernel spans 30 ms of impulse response; the post-active tail
    // must extend generation beyond the nominal window end.
    const double lastMove =
        es->stepper()->getStepperKinematics()->lastMoveTime;
    EXPECT_GT(lastMove, tEnd + 0.005);
}

TEST(TetherBackend, InputShapingKeepsEndpointExact)
{
    // Symmetric two-pulse smoothing convolution: physically crude but
    // exercises the full trajectory-domain shaping path. Because the
    // weights sum to one and the machine settles at rest, the final
    // stepper position must be the exact target — any sign/weight error
    // in the convolution breaks endpoint exactness.
    TbFixture f(cartesianConfig("motion_executor = tether\n"));
    auto th = f.makeToolHead();
    auto* tb = dynamic_cast<motion::TetherMotionBackend*>(
        th->motionBackend());
    ASSERT_NE(tb, nullptr);
    const double a[2] = {0.5, 0.5};
    const double t[2] = {-0.010, 0.010};
    ASSERT_TRUE(tb->setInputShaperParams('x', 2, a, t));
    EXPECT_TRUE(tb->inputShapingActive());
    EXPECT_GT(tb->shaperPreActive(), 0.);
    EXPECT_GT(tb->shaperPostActive(), 0.);

    f.homeAllAxes(*th);
    th->move({0.01, 0., 0., 0.}, 6000.);
    th->flushStepGeneration();
    testMotionQueuing(f)->flushAllStepsSync();
    th->move({20.01, 5., 2., 0.}, 6000.);
    th->flushStepGeneration();
    testMotionQueuing(f)->flushAllStepsSync();
    // Drive the flush handler forward in wall time so the post-active
    // settling tail fully generates (same mechanism as PA tails).
    f.pumpSteps();
    testMotionQueuing(f)->flushAllStepsSync();

    // rotation_distance=40 with 200x16 microsteps quantizes positions to
    // multiples of 0.0125 mm; the continuous convolution endpoint is
    // exact, the physical stepper rests at the nearest quantized step.
    EXPECT_NEAR(commandedPos(*th, "stepper_x"), 20.01, 0.5 * 0.0125 + 1e-9);
    EXPECT_NEAR(commandedPos(*th, "stepper_y"), 5., 1e-6);
    EXPECT_NEAR(commandedPos(*th, "stepper_z"), 2., 1e-6);
}

TEST(TetherBackend, InputShapingChangesMidMotionPositions)
{
    // The convolution's post-active reach makes shaped motion settle
    // after the raw window end: lastMoveTime must extend beyond the
    // unshaped move end by roughly the post-active extent. Combined
    // with InputShapingKeepsEndpointExact (which fails on any weight
    // or sign error in the convolution) this pins both the existence
    // and the exactness of the shaped output.
    auto runMove = [](bool shaped) {
        TbFixture f(cartesianConfig("motion_executor = tether\n"));
        auto th = f.makeToolHead();
        auto* tb = dynamic_cast<motion::TetherMotionBackend*>(
            th->motionBackend());
        if (shaped) {
            const double a[2] = {0.5, 0.5};
            const double t[2] = {-0.030, 0.030};
            EXPECT_TRUE(tb->setInputShaperParams('x', 2, a, t));
        }
        f.homeAllAxes(*th);
        th->move({20.01, 0., 0., 0.}, 6000.);
        const double tEnd = th->printTime();
        th->flushStepGeneration();
        testMotionQueuing(f)->flushAllStepsSync();
        f.pumpSteps();
        testMotionQueuing(f)->flushAllStepsSync();
        MCUStepper* sx = nullptr;
        for (auto* st : th->getKinematics()->getSteppers())
            if (st->getName() == "stepper_x")
                sx = st;
        EXPECT_NE(sx, nullptr);
        return std::pair{tEnd, sx->getStepperKinematics()->lastMoveTime};
    };
    const auto [rawEnd, rawLastMove] = runMove(false);
    (void)rawEnd;
    const auto [shapedEnd, shapedLastMove] = runMove(true);
    (void)shapedEnd;

    // Generation coverage extends to the move end plus policy margins;
    // the shaped run must reach beyond the raw one by roughly the
    // post-active tail extent (~30 ms for the symmetric pulses) since
    // the convolution keeps motion alive past the raw end.
    EXPECT_GT(shapedLastMove - rawLastMove, 0.015);
    EXPECT_LT(shapedLastMove - rawLastMove, 0.060);
}

TEST(TetherBackend, InputShaperRejectsInvalidPulseData)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n"));
    auto th = f.makeToolHead();
    auto* tb = dynamic_cast<motion::TetherMotionBackend*>(
        th->motionBackend());
    ASSERT_NE(tb, nullptr);
    // Non-increasing pulse times are invalid upstream (init_shaper -1).
    const double a[2] = {0.5, 0.5};
    const double t[2] = {0.010, 0.010};
    EXPECT_FALSE(tb->setInputShaperParams('x', 2, a, t));
    EXPECT_FALSE(tb->inputShapingActive());
    // Axis letters outside x/y/z are rejected.
    const double a1[1] = {1.0};
    const double t1[1] = {0.0};
    EXPECT_FALSE(tb->setInputShaperParams('e', 1, a1, t1));
}

TEST(TetherBackend, InputShaperPulseExtentsMatchUpstreamShift)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n"));
    auto th = f.makeToolHead();
    auto* tb = dynamic_cast<motion::TetherMotionBackend*>(
        th->motionBackend());
    ASSERT_NE(tb, nullptr);
    // Asymmetric pulses: after reversal/centroid-shift the extents must
    // bracket zero — preActive and postActive both positive.
    const double a[2] = {0.75, 0.25};
    const double t[2] = {-0.020, 0.005};
    ASSERT_TRUE(tb->setInputShaperParams('y', 2, a, t));
    EXPECT_GT(tb->shaperPreActive(), 0.);
    EXPECT_GT(tb->shaperPostActive(), 0.);
    // Total span is preserved by the centroid shift: the outer pulse
    // times are 25 ms apart.
    EXPECT_NEAR(tb->shaperPreActive() + tb->shaperPostActive(), 0.025,
                1e-9);
}

TEST(TetherBackend, ExtrudingArcSynchronizesEWithCircularAngle)
{
    using ::MotionPlanner::ArcPlane;
    using ::MotionPlanner::MotionPlan;
    using ::MotionPlanner::Vec;
    using tether::motion::executor::IPlanSink;
    using tether::motion::executor::MotionExecutor;

    constexpr size_t kDim = motion::TetherMotionBackendAxes::kCeiling;
    struct CaptureSink final : IPlanSink<kDim, double> {
        std::vector<MotionPlan<kDim, double>> plans;
        void onPlan(MotionPlan<kDim, double> plan,
                    double /*startTimeSec*/) override
        {
            plans.push_back(std::move(plan));
        }
    };

    CaptureSink sink;
    MotionExecutor<kDim, double> executor(sink);
    const Vec<kDim, double> start{60., 30., 0., 0.};
    const Vec<kDim, double> end{0., 30., 1., 5.};
    const Vec<kDim, double> center{30., 30., 0., 0.};
    executor.setPosition(start);
    executor.moveArc(end, center, ArcPlane::XY, false, 1800.);
    executor.flush();
    ASSERT_EQ(sink.plans.size(), 1u);
    auto rawPlan = std::make_shared<MotionPlan<TetherMotionBackendAxes::kCeiling, double>>(
        std::move(sink.plans.front()));

    constexpr double pi = 3.14159265358979323846;
    TetherBackendMoveMeta meta;
    meta.isArc = true;
    meta.start = start;
    meta.end = end;
    meta.center = center;
    meta.axis1 = 0;
    meta.axis2 = 1;
    meta.radius = 30.;
    meta.startAngle = 0.;
    meta.sweep = pi;
    TetherBackendSyncedPlan synced(rawPlan, {meta});
    ASSERT_TRUE(synced.hasArcSync());

    // The uncorrected rational arc interpolates the E control ordinate
    // over control-point index, not angle. Keep this sentinel so the
    // regression cannot pass merely because the defect disappeared from
    // the input curve representation.
    double maxRawError = 0.;
    for (double fracT = 0.05; fracT < 1.; fracT += 0.05) {
        const double t = rawPlan->totalDuration() * fracT;
        const auto raw = rawPlan->positionAt(t);
        const double angle = std::atan2(raw[1] - 30., raw[0] - 30.);
        if (angle > 0.01 && angle < pi - 0.01)
            maxRawError = std::max(maxRawError,
                                   std::abs(raw[3] - 5. * angle / pi));
    }
    EXPECT_GT(maxRawError, 0.02);

    for (double fracT = 0.02; fracT < 1.; fracT += 0.02) {
        const double t = rawPlan->totalDuration() * fracT;
        const auto pos = synced.positionAt(t);
        const double angle = std::atan2(pos[1] - 30., pos[0] - 30.);
        if (angle < 0.01 || angle > pi - 0.01)
            continue;
        const double frac = angle / pi;
        EXPECT_NEAR(pos[3], 5. * frac, 1e-9)
            << "t=" << t << " x=" << pos[0] << " y=" << pos[1]
            << " angle=" << angle;
        EXPECT_NEAR(pos[2], frac, 1e-9)
            << "helical Z is not angle-linear at t=" << t;
    }
    EXPECT_NEAR(synced.positionAt(rawPlan->totalDuration())[3], 5., 1e-9);
    EXPECT_NEAR(synced.positionAt(rawPlan->totalDuration())[2], 1., 1e-9);
}

TEST(TetherBackend, ExactPathWindowKeepsOnePiecePerQueuedMove)
{
    using tether::motion::executor::IPlanSink;
    using tether::motion::executor::MotionExecutor;
    using ::MotionPlanner::ArcPlane;
    using ::MotionPlanner::MotionPlan;
    using ::MotionPlanner::Vec;

    struct CaptureSink final : IPlanSink<4, double> {
        std::vector<MotionPlan<4, double>> plans;
        void onPlan(MotionPlan<4, double> plan,
                    double /*startTimeSec*/) override
        {
            plans.push_back(std::move(plan));
        }
    };

    CaptureSink sink;
    MotionExecutor<4, double>::Config cfg;
    cfg.plan.blendTolerance = 0.;
    MotionExecutor<4, double> executor(sink, cfg);
    executor.move(Vec<4, double>{10., 0., 0., 0.}, 1800.);
    executor.moveArc(Vec<4, double>{10., 10., 0., 1.},
                     Vec<4, double>{10., 5., 0., 0.},
                     ArcPlane::XY, false, 1800.);
    executor.flush();
    ASSERT_EQ(sink.plans.size(), 1u);
    // TetherBackendSyncedPlan relies on this ExactPath invariant to map
    // move-local arc metadata onto path pieces.
    EXPECT_EQ(sink.plans.front().numSegments(), 2u);
}

TEST(TetherBackend, RollingLazyFlushKeepsTailPendingAndCallbacksAligned)
{
    TetherMotionBackend::Config cfg;
    cfg.bufferTimeHighSec = 2.9;
    cfg.blendTolerance = 0.;
    cfg.limits.axis = MotionPlanner::AxisLimits<TetherMotionBackendAxes::kCeiling>(300., 3000.);
    cfg.limits.path = MotionPlanner::PathLimits<double>{300., 3000.};
    TetherMotionBackend backend(cfg);
    backend.setPrintTimeAnchor(100.);

    std::vector<double> callbackTimes;
    backend.move({10., 0., 0., 0.}, 600.);
    backend.registerMoveCallback(
        [&](double printTime) { callbackTimes.push_back(printTime); });
    backend.move({20., 0., 0., 0.}, 600.);
    backend.registerMoveCallback(
        [&](double printTime) { callbackTimes.push_back(printTime); });
    EXPECT_EQ(backend.pendingWindows(), 0u);

    // The third 1-second move crosses the lazy buffered-time threshold.
    // Rolling lookahead emits only the safe prefix and retains the last
    // move as the uncommitted braking/replanning tail.
    backend.move({30., 0., 0., 0.}, 600.);
    backend.registerMoveCallback(
        [&](double printTime) { callbackTimes.push_back(printTime); });

    EXPECT_EQ(backend.pendingWindows(), 1u);
    EXPECT_FALSE(backend.drained());
    EXPECT_EQ(callbackTimes.size(), 2u);

    backend.flush();
    EXPECT_TRUE(backend.drained());
    ASSERT_EQ(callbackTimes.size(), 3u);
    EXPECT_LT(callbackTimes[0], callbackTimes[1]);
    EXPECT_LT(callbackTimes[1], callbackTimes[2]);
    EXPECT_NEAR(callbackTimes[2], backend.plannedPrintTime(), 1e-6);
}

TEST(TetherBackend, RollingBufferedTimeEstimateIncludesRetainedTail)
{
    TetherMotionBackend::Config cfg;
    cfg.bufferTimeHighSec = 2.9;
    cfg.blendTolerance = 0.;
    cfg.limits.axis = MotionPlanner::AxisLimits<TetherMotionBackendAxes::kCeiling>(300., 3000.);
    cfg.limits.path = MotionPlanner::PathLimits<double>{300., 3000.};
    TetherMotionBackend backend(cfg);
    backend.setPrintTimeAnchor(100.);

    // Three nominal 1 s moves emit a two-move rolling prefix and retain
    // one move as tail. That retained second of lookahead must remain in
    // the high-water estimate: two further nominal seconds must trigger
    // the next rolling emission without requiring a final flush.
    backend.move({10., 0., 0., 0.}, 600.);
    backend.move({20., 0., 0., 0.}, 600.);
    backend.move({30., 0., 0., 0.}, 600.);
    ASSERT_EQ(backend.pendingWindows(), 1u);
    ASSERT_FALSE(backend.drained());

    backend.move({40., 0., 0., 0.}, 600.);
    EXPECT_EQ(backend.pendingWindows(), 1u);
    backend.move({50., 0., 0., 0.}, 600.);
    EXPECT_EQ(backend.pendingWindows(), 2u);
    EXPECT_FALSE(backend.drained());
}

TEST(TetherBackend, WipePendingMotionDropsUngeneratedWindows)
{
    // Drip-move interrupt analogue: emitted plan windows whose steps
    // were never generated must be discardable without disturbing the
    // executor timeline (upstream wipe_trapq semantics).
    TetherMotionBackend backend;
    backend.setPrintTimeAnchor(100.);

    backend.move({10., 0., 0., 0.}, 3000.);
    backend.flush();
    ASSERT_GT(backend.pendingWindows(), 0u);

    const double pt = backend.plannedPrintTime();
    backend.wipePendingMotion();
    EXPECT_EQ(backend.pendingWindows(), 0u);
    // The wiped tail must not occupy the schedule: plannedPrintTime
    // rewinds to the first ungenerated window's start (= the move's
    // start on this timeline, anchored at 100).
    EXPECT_LT(backend.plannedPrintTime(), pt);
    EXPECT_NEAR(backend.plannedPrintTime(), 100., 1e-6);

    // The wipe also cancels moves that were still only buffered in the
    // rolling lookahead and had never become plan windows.
    backend.move({15., 0., 0., 0.}, 3000.);
    ASSERT_FALSE(backend.drained());
    backend.wipePendingMotion();
    EXPECT_TRUE(backend.drained());

    // Motion continues normally after a wipe (post-homing moves).
    backend.move({20., 0., 0., 0.}, 3000.);
    backend.flush();
    EXPECT_GT(backend.pendingWindows(), 0u);
}

TEST(TetherBackend, MoveCallbacksUsePieceEndTimesWithoutForcedFlush)
{
    TetherMotionBackend backend;
    backend.setPrintTimeAnchor(100.);

    std::vector<double> callbackTimes;
    backend.move({10., 0., 0., 0.}, 3000.);
    backend.registerMoveCallback(
        [&](double printTime) { callbackTimes.push_back(printTime); });
    backend.move({20., 0., 0., 0.}, 3000.);
    backend.registerMoveCallback(
        [&](double printTime) { callbackTimes.push_back(printTime); });

    // Unlike the previous flush-and-callback adaptation, registration is
    // only annotation of buffered motion. It must not emit a rest-to-rest
    // executor window by itself.
    EXPECT_EQ(backend.pendingWindows(), 0u);
    EXPECT_TRUE(callbackTimes.empty());

    backend.flush();
    ASSERT_EQ(callbackTimes.size(), 2u);
    EXPECT_GT(callbackTimes[0], 100.);
    EXPECT_LT(callbackTimes[0], callbackTimes[1]);
    EXPECT_NEAR(callbackTimes[1], backend.plannedPrintTime(), 1e-6);
}

// ---------------------------------------------------------------------------
// Cross-window pressure advance
// ---------------------------------------------------------------------------

TEST(TetherBackend, CrossWindowPressureAdvanceContinuousAndConservesFilament)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection());
    auto th = f.makeToolHead();
    PrinterExtruder* ext = addTestExtruder(f);
    ASSERT_NE(ext, nullptr);
    auto* es = ext->extruderStepper();
    ASSERT_NE(es, nullptr);
    ASSERT_NE(es->stepper(), nullptr);
    es->setPressureAdvance(0.08, 0.04);
    auto* mq = testMotionQueuing(f);
    ASSERT_NE(mq, nullptr);
    mq->stats(f.reactor.monotonic());
    f.homeAllAxes(*th);

    // Force separate executor windows: every XY move is longer than the
    // 1 s lazy-flush estimate. Windows 1+2 are adjacent extrusion
    // windows; window 3 is travel; window 4 extrudes again after that
    // gap; window 5 is an unqualified retraction.
    const double moveStart = th->getLastMoveTime();
    th->move({60., 0., 0., 3.}, 30.);
    const double boundary12 = th->printTime();
    th->move({60., 60., 0., 9.}, 30.);
    const double boundary23 = th->printTime();
    th->move({0., 60., 0., 9.}, 50.);
    const double boundary34 = th->printTime();
    th->move({0., 0., 0., 12.}, 30.);
    const double boundary45 = th->printTime();
    th->move({0., 0., 0., 11.}, 5.);
    ASSERT_GT(boundary12, moveStart + 1.5);

    th->flushStepGeneration();
    ASSERT_NO_THROW(mq->flushAllStepsSync());
    f.pumpSteps();

    const double stepDist = es->stepper()->getStepDist();
    EXPECT_FALSE(f.printer->isShutdown());
    EXPECT_NEAR(commandedPos(*th, "stepper_x"), 0., 1e-6);
    EXPECT_NEAR(commandedPos(*th, "stepper_y"), 0., 1e-6);
    EXPECT_NEAR(es->stepper()->getCommandedPosition(), 11.,
                0.75 * stepDist);

    // The symmetric convolution starts moving E before nominal extrusion
    // (upstream genStepsPreActive behaviour). The step history is
    // quantized, but any cross-window discontinuity larger than a few
    // step quanta — the original per-window convolution defect was
    // ~5.4 quanta — remains visible here.
    const double preActive = ext->findPastPosition(moveStart - 0.005);
    EXPECT_GT(preActive, 0.0002);

    const double eps = 25e-6;
    for (const double boundary :
         {boundary12, boundary23, boundary34, boundary45}) {
        const double before = ext->findPastPosition(boundary - eps);
        const double after = ext->findPastPosition(boundary + eps);
        EXPECT_LE(std::abs(after - before), 4. * stepDist)
            << "boundary=" << boundary << " before=" << before
            << " after=" << after << " stepDist=" << stepDist;
    }
}

#if TETHER_ENABLE_PRESSURE_ADVANCE
TEST(TetherBackend, CrossWlfPressureAdvanceContinuousAndConservesFilament)
{
    // The Cross-WLF LUT starts at 0.5 mm³/s. This integration sequence
    // deliberately operates around/below that end as well as in the
    // compensation clamp, so both the physical-origin continuation and
    // the exact clamped tail are exercised through the real host config
    // -> provider -> planner-law -> backend-step-generation path.
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection(
                    "pressure_advance_model = cross_wlf\n"
                    "pressure_advance_smooth_time = 0.08\n"
                    "cross_wlf_compressibility_over_area = 0.000002\n"
                    "pa_max_compensation = 0.08\n"));
    auto th = f.makeToolHead();
    PrinterExtruder* ext = addTestExtruder(f);
    ASSERT_NE(ext, nullptr);
    auto* es = ext->extruderStepper();
    ASSERT_NE(es, nullptr);
    ASSERT_NE(es->stepper(), nullptr);
    ASSERT_NO_THROW(es->handleConnect());
    auto* mq = testMotionQueuing(f);
    ASSERT_NE(mq, nullptr);
    mq->stats(f.reactor.monotonic());

    const auto& pa = es->pressureAdvanceConfig();
    ASSERT_EQ(pa.model, ExtrusionCompensationModel::CrossWlf);
    ASSERT_TRUE(pa.lut != nullptr);
    ASSERT_FALSE(pa.lut->empty());
    auto law = buildFeedforwardLaw(pa);
    ASSERT_NE(law, nullptr);
    EXPECT_DOUBLE_EQ(law->evaluate(0.).f0, 0.);
    EXPECT_GT(std::abs(law->evaluate(1e-3).f0), 0.);
    EXPECT_LT(std::abs(law->evaluate(1e-3).f0), 1e-3);
    EXPECT_NEAR(law->evaluate(100.).f0, pa.maxCompensation, 1e-12);
    // At an unclamped LUT flow knot the spline law must interpolate the
    // exact compressibility-scaled table pressure. This pins the
    // application-side law to the configured Cross-WLF rheology rather
    // than merely checking that some positive offset exists.
    const auto& flowAxis = pa.lut->flowAxis();
    ASSERT_GE(flowAxis.size(), 2u);
    const double filamentArea =
        M_PI * pa.filamentDiameterMm * pa.filamentDiameterMm / 4.;
    std::optional<std::pair<double, double>> unclampedProbe;
    for (const double q : flowAxis) {
        const double expected =
            pa.crossWlfCompressibilityOverArea *
            pa.lut->pressure(q, pa.meltTempC);
        if (expected > 0. && expected < 0.8 * pa.maxCompensation) {
            unclampedProbe = std::make_pair(q, expected);
            break;
        }
    }
    ASSERT_TRUE(unclampedProbe.has_value());
    EXPECT_NEAR(
        law->evaluate(unclampedProbe->first / filamentArea).f0,
        unclampedProbe->second, 1e-9);
    // The trapq copy of the extruder kinematics is linear-only; the
    // non-linear law must not be double-applied there.
    EXPECT_NEAR(mq->getKinFlushDelay(), 0.04, 1e-9);

    f.homeAllAxes(*th);

    // Force separate executor windows: 60 mm at 30 mm/s is a 2 s
    // nominal move, above the 1 s lazy-flush threshold. E velocity is
    // 3 mm/s (about 7.2 mm³/s), inside the nonlinear Cross-WLF
    // response and, with the coefficients above, in the compensation
    // clamp for much of the cruise region.
    const double moveStart = th->getLastMoveTime();
    th->move({60., 0., 0., 6.}, 30.);
    const double boundary12 = th->printTime();
    th->move({60., 60., 0., 12.}, 30.);
    const double boundary23 = th->printTime();
    th->move({0., 60., 0., 12.}, 30.);
    const double boundary34 = th->printTime();
    th->move({0., 0., 0., 18.}, 30.);
    const double boundary45 = th->printTime();
    th->move({0., 0., 0., 17.}, 30.);
    ASSERT_GT(boundary12, moveStart + 1.5);

    th->flushStepGeneration();
    ASSERT_NO_THROW(mq->flushAllStepsSync());
    f.pumpSteps();

    const double stepDist = es->stepper()->getStepDist();
    EXPECT_FALSE(f.printer->isShutdown());
    EXPECT_NEAR(commandedPos(*th, "stepper_x"), 0., 1e-6);
    EXPECT_NEAR(commandedPos(*th, "stepper_y"), 0., 1e-6);
    EXPECT_NEAR(es->stepper()->getCommandedPosition(), 17.,
                0.75 * stepDist);

    // Symmetric smoothing reaches ahead of nominal extrusion even for
    // the nonlinear law; because the law includes the physical origin,
    // that pre-active motion starts continuously from zero rather than
    // jumping to the first positive LUT knot's pressure.
    const double preActive = ext->findPastPosition(moveStart - 0.005);
    EXPECT_GT(preActive, 0.0002);

    const double eps = 25e-6;
    for (const double boundary :
         {boundary12, boundary23, boundary34, boundary45}) {
        const double before = ext->findPastPosition(boundary - eps);
        const double after = ext->findPastPosition(boundary + eps);
        EXPECT_LE(std::abs(after - before), 4. * stepDist)
            << "boundary=" << boundary << " before=" << before
            << " after=" << after << " stepDist=" << stepDist;
    }
}

TEST(TetherBackend, CrossWlfPlannerCouplingSlowsExtrusionMove)
{
    // Black-box planner-coupling check: the same geometric extrusion
    // move must become longer when the nonlinear law contributes its
    // physical E-axis demand. Merely observing pa=1 segments would not
    // prove that the Pareto planner consumes feedforwardLaws[3].
    const auto planFirstMove = [](const std::string& extruderExtra) {
        TbFixture f(cartesianConfig("motion_executor = tether\n") +
                    paExtruderSection(extruderExtra));
        auto th = f.makeToolHead();
        PrinterExtruder* ext = addTestExtruder(f);
        auto* es = ext->extruderStepper();
        es->handleConnect();
        f.homeAllAxes(*th);
        const double start = th->getLastMoveTime();
        th->move({60., 0., 0., 6.}, 30.);
        return th->printTime() - start;
    };

    const double inactive = planFirstMove(
        "pressure_advance_smooth_time = 0.08\n");
    const double coupled = planFirstMove(
        "pressure_advance_model = cross_wlf\n"
        "pressure_advance_smooth_time = 0.08\n"
        "cross_wlf_compressibility_over_area = 0.000002\n"
        "pa_max_compensation = 0.08\n");

    EXPECT_GT(coupled, inactive + 0.05)
        << "inactive=" << inactive << " coupled=" << coupled;
}

TEST(TetherBackend, CrossWlfRuntimeActivationFlushesOldEpoch)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection(
                    "pressure_advance_smooth_time = 0.08\n"
                    "cross_wlf_compressibility_over_area = 0.000002\n"
                    "pa_max_compensation = 0.08\n"));
    auto th = f.makeToolHead();
    PrinterExtruder* ext = addTestExtruder(f);
    ASSERT_NE(ext, nullptr);
    auto* es = ext->extruderStepper();
    ASSERT_NE(es, nullptr);
    auto* mq = testMotionQueuing(f);
    ASSERT_NE(mq, nullptr);
    mq->stats(f.reactor.monotonic());
    ASSERT_NO_THROW(es->handleConnect());
    f.homeAllAxes(*th);
    ASSERT_EQ(es->pressureAdvanceConfig().model,
              ExtrusionCompensationModel::Linear);
    ASSERT_NO_THROW(es->setPressureAdvance(0., 0.08));

    // Queue motion in the inactive linear epoch, then activate the
    // configured Cross-WLF rheology at runtime. The already-emitted
    // window belongs to the old immutable epoch and must be generated
    // to its nominal endpoint before the new law is used.
    th->move({60., 0., 0., 3.}, 300.);
    th->flushStepGeneration();
    PressureAdvanceConfig cross = es->pressureAdvanceConfig();
    cross.model = ExtrusionCompensationModel::CrossWlf;
    ASSERT_NO_THROW(es->setPressureAdvanceConfig(cross));
    ASSERT_NEAR(es->stepper()->getCommandedPosition(), 3.,
                0.75 * es->stepper()->getStepDist());

    th->move({60., 60., 0., 9.}, 300.);
    th->move({60., 60., 0., 8.5}, 30.);
    th->flushStepGeneration();
    ASSERT_NO_THROW(mq->flushAllStepsSync());
    f.pumpSteps();

    EXPECT_FALSE(f.printer->isShutdown());
    EXPECT_NEAR(commandedPos(*th, "stepper_x"), 60., 1e-6);
    EXPECT_NEAR(commandedPos(*th, "stepper_y"), 60., 1e-6);
    EXPECT_NEAR(es->stepper()->getCommandedPosition(), 8.5,
                0.75 * es->stepper()->getStepDist());
}

#endif

TEST(TetherBackend, PressureAdvanceSurvivesSetPositionAndLaterExtrusion)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection());
    auto th = f.makeToolHead();
    PrinterExtruder* ext = addTestExtruder(f);
    ASSERT_NE(ext, nullptr);
    auto* es = ext->extruderStepper();
    ASSERT_NE(es, nullptr);
    es->setPressureAdvance(0.06, 0.04);
    auto* mq = testMotionQueuing(f);
    ASSERT_NE(mq, nullptr);
    mq->stats(f.reactor.monotonic());
    f.homeAllAxes(*th);

    th->move({60., 0., 0., 3.}, 30.);
    th->move({60., 60., 0., 9.}, 30.);
    th->flushStepGeneration();
    ASSERT_NO_THROW(mq->flushAllStepsSync());
    f.pumpSteps();
    ASSERT_FALSE(f.printer->isShutdown());
    ASSERT_NEAR(es->stepper()->getCommandedPosition(), 9.,
                0.75 * es->stepper()->getStepDist());

    // toolhead.set_position rebases only XYZ. The backend drops the
    // already-generated window/profile state; subsequent extrusion must
    // restart cleanly instead of consulting stale pre-reset history.
    th->setPosition({0., 0., 0., 9.}, "xyz");
    th->move({30., 0., 0., 10.}, 30.);
    th->move({30., 30., 0., 12.}, 30.);
    th->move({30., 30., 0., 11.5}, 5.);
    th->flushStepGeneration();
    ASSERT_NO_THROW(mq->flushAllStepsSync());
    f.pumpSteps();

    EXPECT_FALSE(f.printer->isShutdown());
    EXPECT_NEAR(commandedPos(*th, "stepper_x"), 30., 1e-6);
    EXPECT_NEAR(commandedPos(*th, "stepper_y"), 30., 1e-6);
    EXPECT_NEAR(es->stepper()->getCommandedPosition(), 11.5,
                0.75 * es->stepper()->getStepDist());
}

TEST(TetherBackend, PressureAdvanceScanWindowIncludesDetachedTrapqStepSource)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection());
    auto th = f.makeToolHead();
    PrinterExtruder* ext = addTestExtruder(f);
    ASSERT_NE(ext, nullptr);
    auto* es = ext->extruderStepper();
    ASSERT_NE(es, nullptr);
    auto* mq = testMotionQueuing(f);
    ASSERT_NE(mq, nullptr);
    mq->stats(f.reactor.monotonic());

    es->setPressureAdvance(0.08, 0.10);
    ASSERT_NEAR(mq->getKinFlushDelay(), 0.05, 1e-9);
    es->stepper()->setTrapq(nullptr);
    mq->checkStepGenerationScanWindows();
    EXPECT_NEAR(mq->getKinFlushDelay(), 0.05, 1e-9);
}

TEST(TetherBackend, PressureAdvanceSmoothTimeChangeFlushesBeforeRetiming)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection());
    auto th = f.makeToolHead();
    PrinterExtruder* ext = addTestExtruder(f);
    ASSERT_NE(ext, nullptr);
    auto* es = ext->extruderStepper();
    ASSERT_NE(es, nullptr);
    auto* mq = testMotionQueuing(f);
    ASSERT_NE(mq, nullptr);
    mq->stats(f.reactor.monotonic());
    es->setPressureAdvance(0.08, 0.04);
    f.homeAllAxes(*th);

    th->move({60., 0., 0., 3.}, 30.);
    th->move({60., 60., 0., 9.}, 30.);
    th->flushStepGeneration();
    ASSERT_NO_THROW(es->setPressureAdvance(0.08, 0.10));
    EXPECT_NEAR(mq->getKinFlushDelay(), 0.05, 1e-9);
    ASSERT_NEAR(es->stepper()->getCommandedPosition(), 9.,
                0.75 * es->stepper()->getStepDist());

    th->move({0., 60., 0., 12.}, 30.);
    th->move({0., 60., 30., 11.5}, 5.);
    th->flushStepGeneration();
    ASSERT_NO_THROW(mq->flushAllStepsSync());
    f.pumpSteps();

    EXPECT_FALSE(f.printer->isShutdown());
    EXPECT_NEAR(es->stepper()->getCommandedPosition(), 11.5,
                0.75 * es->stepper()->getStepDist());
}

TEST(TetherBackend, PressureAdvanceActivationFlushesQueuedUnrepresentedMotion)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection());
    auto th = f.makeToolHead();
    PrinterExtruder* ext = addTestExtruder(f);
    ASSERT_NE(ext, nullptr);
    auto* es = ext->extruderStepper();
    ASSERT_NE(es, nullptr);
    auto* mq = testMotionQueuing(f);
    ASSERT_NE(mq, nullptr);
    mq->stats(f.reactor.monotonic());
    f.homeAllAxes(*th);
    ASSERT_NO_THROW(es->setPressureAdvance(0., 0.04));

    th->move({60., 0., 0., 3.}, 30.);
    th->flushStepGeneration();
    ASSERT_NO_THROW(es->setPressureAdvance(0.08, 0.04));
    ASSERT_NEAR(es->stepper()->getCommandedPosition(), 3.,
                0.75 * es->stepper()->getStepDist());

    th->move({60., 60., 0., 9.}, 30.);
    th->move({60., 60., 0., 8.5}, 5.);
    th->flushStepGeneration();
    ASSERT_NO_THROW(mq->flushAllStepsSync());
    f.pumpSteps();

    EXPECT_FALSE(f.printer->isShutdown());
    EXPECT_NEAR(commandedPos(*th, "stepper_x"), 60., 1e-6);
    EXPECT_NEAR(commandedPos(*th, "stepper_y"), 60., 1e-6);
    EXPECT_NEAR(es->stepper()->getCommandedPosition(), 8.5,
                0.75 * es->stepper()->getStepDist());
}

TEST(TetherBackend, PressureAdvanceCoefficientChangeFlushesBackendWindows)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection());
    auto th = f.makeToolHead();
    PrinterExtruder* ext = addTestExtruder(f);
    ASSERT_NE(ext, nullptr);
    auto* es = ext->extruderStepper();
    ASSERT_NE(es, nullptr);
    auto* mq = testMotionQueuing(f);
    ASSERT_NE(mq, nullptr);
    mq->stats(f.reactor.monotonic());
    f.homeAllAxes(*th);
    ASSERT_NO_THROW(es->setPressureAdvance(0.08, 0.04));

    th->move({60., 0., 0., 3.}, 30.);
    th->flushStepGeneration();
    ASSERT_NO_THROW(es->setPressureAdvance(0.12, 0.04));
    ASSERT_NEAR(es->stepper()->getCommandedPosition(), 3.,
                0.75 * es->stepper()->getStepDist());

    th->move({60., 60., 0., 6.}, 30.);
    th->move({60., 60., 0., 5.5}, 5.);
    th->flushStepGeneration();
    ASSERT_NO_THROW(mq->flushAllStepsSync());
    f.pumpSteps();

    EXPECT_FALSE(f.printer->isShutdown());
    EXPECT_NEAR(commandedPos(*th, "stepper_x"), 60., 1e-6);
    EXPECT_NEAR(commandedPos(*th, "stepper_y"), 60., 1e-6);
    EXPECT_NEAR(es->stepper()->getCommandedPosition(), 5.5,
                0.75 * es->stepper()->getStepDist());
}

TEST(TetherBackend, PressureAdvanceDeactivationFlushesAndExpiresProfile)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection());
    auto th = f.makeToolHead();
    PrinterExtruder* ext = addTestExtruder(f);
    ASSERT_NE(ext, nullptr);
    auto* es = ext->extruderStepper();
    ASSERT_NE(es, nullptr);
    auto* mq = testMotionQueuing(f);
    ASSERT_NE(mq, nullptr);
    mq->stats(f.reactor.monotonic());
    f.homeAllAxes(*th);
    ASSERT_NO_THROW(es->setPressureAdvance(0.08, 0.04));

    th->move({60., 0., 0., 3.}, 30.);
    th->flushStepGeneration();
    ASSERT_NO_THROW(es->setPressureAdvance(0., 0.04));
    ASSERT_NEAR(es->stepper()->getCommandedPosition(), 3.,
                0.75 * es->stepper()->getStepDist());
    auto* backend = dynamic_cast<TetherMotionBackend*>(
        th->motionBackend());
    ASSERT_NE(backend, nullptr);
    EXPECT_EQ(backend->pendingPaSegments(), 0u);

    th->move({60., 60., 0., 6.}, 30.);
    th->move({60., 60., 0., 5.5}, 5.);
    th->flushStepGeneration();
    ASSERT_NO_THROW(mq->flushAllStepsSync());
    f.pumpSteps();

    EXPECT_FALSE(f.printer->isShutdown());
    EXPECT_NEAR(commandedPos(*th, "stepper_x"), 60., 1e-6);
    EXPECT_NEAR(commandedPos(*th, "stepper_y"), 60., 1e-6);
    EXPECT_NEAR(es->stepper()->getCommandedPosition(), 5.5,
                0.75 * es->stepper()->getStepDist());
}

TEST(TetherBackend, PressureAdvanceWipeDropsPendingProfile)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection());
    auto th = f.makeToolHead();
    PrinterExtruder* ext = addTestExtruder(f);
    ASSERT_NE(ext, nullptr);
    auto* es = ext->extruderStepper();
    ASSERT_NE(es, nullptr);
    auto* mq = testMotionQueuing(f);
    ASSERT_NE(mq, nullptr);
    mq->stats(f.reactor.monotonic());
    es->setPressureAdvance(0.08, 0.04);
    f.homeAllAxes(*th);

    th->move({60., 0., 0., 3.}, 30.);
    th->move({60., 60., 0., 9.}, 30.);
    th->flushStepGeneration();

    auto* backend = dynamic_cast<TetherMotionBackend*>(
        th->motionBackend());
    ASSERT_NE(backend, nullptr);
    ASSERT_GT(backend->pendingWindows(), 0u);
    ASSERT_GT(backend->pendingPaSegments(), 0u);
    backend->wipePendingMotion();
    EXPECT_EQ(backend->pendingWindows(), 0u);
    EXPECT_EQ(backend->pendingPaSegments(), 0u);
}

TEST(TetherBackend, PressureAdvanceRestartAfterXyzWipeConservesFilament)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection());
    auto th = f.makeToolHead();
    PrinterExtruder* ext = addTestExtruder(f);
    ASSERT_NE(ext, nullptr);
    auto* es = ext->extruderStepper();
    ASSERT_NE(es, nullptr);
    auto* mq = testMotionQueuing(f);
    ASSERT_NE(mq, nullptr);
    mq->stats(f.reactor.monotonic());
    es->setPressureAdvance(0.08, 0.04);
    f.homeAllAxes(*th);

    th->move({60., 0., 0., 3.}, 30.);
    th->move({60., 60., 0., 9.}, 30.);
    th->flushStepGeneration();
    ASSERT_NO_THROW(mq->flushAllStepsSync());
    ASSERT_NEAR(es->stepper()->getCommandedPosition(), 9.,
                0.75 * es->stepper()->getStepDist());

    th->move({0., 60., 0., 9.}, 30.);
    th->flushStepGeneration();
    auto* backend = dynamic_cast<TetherMotionBackend*>(
        th->motionBackend());
    ASSERT_NE(backend, nullptr);
    ASSERT_GT(backend->pendingWindows(), 0u);
    backend->wipePendingMotion();

    th->setPosition({0., 0., 0., 9.}, "xyz");
    th->move({30., 0., 0., 12.}, 30.);
    th->move({30., 30., 0., 11.5}, 5.);
    th->flushStepGeneration();
    ASSERT_NO_THROW(mq->flushAllStepsSync());
    f.pumpSteps();

    EXPECT_FALSE(f.printer->isShutdown());
    EXPECT_NEAR(commandedPos(*th, "stepper_x"), 30., 1e-6);
    EXPECT_NEAR(commandedPos(*th, "stepper_y"), 30., 1e-6);
    EXPECT_NEAR(es->stepper()->getCommandedPosition(), 11.5,
                0.75 * es->stepper()->getStepDist());
}

// ---------------------------------------------------------------------------
// Exact transformed geometry (issue #75)
// ---------------------------------------------------------------------------

namespace {

std::string bedMeshSection(const std::string& extra = {})
{
    return "[bed_mesh]\n"
           "mesh_min = 0,0\n"
           "mesh_max = 10,10\n"
           "probe_count = 3,3\n"
           "mesh_pps = 0,0\n" +
           extra;
}

struct BedMeshGeometryFixture {
    explicit BedMeshGeometryFixture(const std::string& printerExtra =
                                        "motion_executor = tether\n",
                                    bool withExtruder = false,
                                    const std::string& bedMeshExtra = {})
        : f(cartesianConfig(printerExtra) + bedMeshSection(bedMeshExtra) +
            (withExtruder ? paExtruderSection() : std::string{}))
    {
        th = f.makeToolHead();
        if (withExtruder) {
            ext = addTestExtruder(f);
            if (ext && ext->extruderStepper())
                ext->extruderStepper()->handleConnect();
        }
        ConfigWrapper root = f.section("printer");
        auto gcmObj = f.printer->loadObject(root, "gcode_move");
        gcodeMove = dynamic_cast<GCodeMove*>(gcmObj.get());
        f.printer->loadObject(root, "gcode_arcs");
        auto obj = f.printer->loadObject(root, "bed_mesh");
        bedMesh = dynamic_cast<BedMesh*>(obj.get());
        if (!bedMesh)
            throw ConfigError("bed_mesh object has unexpected type");
        MeshParams params;
        params.minX = 0.;
        params.maxX = 10.;
        params.minY = 0.;
        params.maxY = 10.;
        params.xCount = 3;
        params.yCount = 3;
        params.meshXPPs = 0;
        params.meshYPPs = 0;
        params.algo = "direct";
        auto mesh = std::make_unique<ZMesh>(params, "default");
        mesh->buildMesh({{0., 0., 0.},
                         {0., 1., 0.},
                         {0., 0., 0.}});
        meshPtr = mesh.get();
        bedMesh->setMesh(std::move(mesh));
    }

    tether::motion::NurbsCurve nurbsCurve(
        const MotionNurbsCurveData& data) const
    {
        std::vector<tether::motion::RVec> cps;
        cps.reserve(data.controlPoints.size());
        for (const auto& cp : data.controlPoints)
            cps.push_back({cp[0], cp[1], cp[2], cp[3]});
        return tether::motion::NurbsCurve(
            std::move(cps), data.weights, data.knots,
            static_cast<int>(data.degree));
    }

    TbFixture f;
    std::shared_ptr<ToolHead> th;
    BedMesh* bedMesh = nullptr;
    GCodeMove* gcodeMove = nullptr;
    ZMesh* meshPtr = nullptr;
    PrinterExtruder* ext = nullptr;
};

} // namespace


TEST(TetherBackend, RuntimeExtruderSwitchIsolatesAndRebases)
{
    // Runtime extruder switching (upstream ACTIVATE_EXTRUDER parity):
    // two extruders with independent steppers. Switching routes the
    // logical E axis to the newly active stepper at a rest boundary;
    // the inactive stepper must not move while the other extrudes, and
    // switching back must continue the first extruder's filament
    // continuously from where it stopped.
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection() +
                "[extruder1]\n"
                "heater_pin = mcu:PC17\n"
                "sensor_type = test_sensor\n"
                "min_temp = 0\n"
                "max_temp = 300\n"
                "control = watermark\n"
                "min_extrude_temp = 0\n"
                "nozzle_diameter = 0.4\n"
                "filament_diameter = 1.75\n"
                "step_pin = mcu:PC18\n"
                "dir_pin = mcu:PC19\n"
                "rotation_distance = 1.538\n"
                "microsteps = 32\n"
                "full_steps_per_rotation = 200\n");
    auto th = f.makeToolHead();
    PrinterExtruder* ext0 = addTestExtruder(f);
    ASSERT_NE(ext0, nullptr);
    auto ext1Obj = f.printer->lookupObject("extruder1", nullptr);
    auto* ext1 = dynamic_cast<PrinterExtruder*>(ext1Obj.get());
    ASSERT_NE(ext1, nullptr);
    ASSERT_NE(ext0->extruderStepper(), nullptr);
    ASSERT_NE(ext1->extruderStepper(), nullptr);
    auto* stepper0 = ext0->extruderStepper()->stepper();
    auto* stepper1 = ext1->extruderStepper()->stepper();
    ASSERT_NE(stepper0, nullptr);
    ASSERT_NE(stepper1, nullptr);
    // G1/G92 come from the gcode_move object — without loading it the
    // dispatch swallows them as unknown commands.
    ConfigWrapper rootCfg = f.section("printer");
    f.printer->loadObject(rootCfg, "gcode_move");
    const double tol0 = 2. * stepper0->getStepDist();
    const double tol1 = 2. * stepper1->getStepDist();

    f.homeAllAxes(*th);
    auto* mq = testMotionQueuing(f);
    ASSERT_NE(mq, nullptr);
    mq->stats(f.reactor.monotonic());
    auto* dispatch = dynamic_cast<GcodeDispatch*>(
        f.printer->lookupObject("gcode", nullptr).get());
    ASSERT_NE(dispatch, nullptr);
    f.printer->sendEvent("klippy:ready");

    const auto settle = [&]() {
        th->flushStepGeneration();
        mq->flushAllStepsSync();
        f.pumpSteps();
    };

    // Extrude 5 mm on the first extruder.
    ASSERT_NO_THROW(dispatch->processCommands({"G1 E5 F300"}, false));
    settle();
    EXPECT_NEAR(stepper0->getCommandedPosition(), 5., tol0);
    EXPECT_NEAR(stepper1->getCommandedPosition(), 0., tol1);

    // Switch to extruder1 and extrude 3 mm: the first extruder must not
    // move at all, the second must produce exactly its own motion.
    ASSERT_NO_THROW(dispatch->processCommands(
        {"ACTIVATE_EXTRUDER EXTRUDER=extruder1"}, false));
    EXPECT_EQ(th->getExtruder(), ext1);
    ASSERT_NO_THROW(dispatch->processCommands({"G92 E0"}, false));
    ASSERT_NO_THROW(dispatch->processCommands({"G1 E3 F300"}, false));
    settle();
    EXPECT_NEAR(stepper0->getCommandedPosition(), 5., tol0)
        << "inactive extruder moved while extruder1 was active";
    EXPECT_NEAR(stepper1->getCommandedPosition(), 3., tol1);

    // Switch back: extruder0's filament continues from 5 mm — no jump,
    // no replay. A further 2 mm extrusion lands at 7 mm total.
    ASSERT_NO_THROW(dispatch->processCommands(
        {"ACTIVATE_EXTRUDER EXTRUDER=extruder"}, false));
    EXPECT_EQ(th->getExtruder(), ext0);
    ASSERT_NO_THROW(dispatch->processCommands({"G92 E0"}, false));
    ASSERT_NO_THROW(dispatch->processCommands({"G1 E2 F300"}, false));
    settle();
    EXPECT_NEAR(stepper0->getCommandedPosition(), 7., tol0)
        << "reactivated extruder did not continue from its own position";
    EXPECT_NEAR(stepper1->getCommandedPosition(), 3., tol1);
    EXPECT_FALSE(f.printer->isShutdown());
}

TEST(TetherBackend, ExtruderSwitchAppliesActiveExtruderPressureAdvance)
{
    // PA coupling must follow the ACTIVE extruder: extruder has no PA
    // configured, extruder1 carries pressure_advance. Cross-window PA
    // segments only appear when the coupled extruder's axis moves.
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection() +
                "[extruder1]\n"
                "heater_pin = mcu:PC17\n"
                "sensor_type = test_sensor\n"
                "min_temp = 0\n"
                "max_temp = 300\n"
                "control = watermark\n"
                "min_extrude_temp = 0\n"
                "nozzle_diameter = 0.4\n"
                "filament_diameter = 1.75\n"
                "step_pin = mcu:PC18\n"
                "dir_pin = mcu:PC19\n"
                "rotation_distance = 1.538\n"
                "microsteps = 32\n"
                "full_steps_per_rotation = 200\n"
                "pressure_advance = 0.05\n"
                "pressure_advance_smooth_time = 0.02\n");
    auto th = f.makeToolHead();
    PrinterExtruder* ext0 = addTestExtruder(f);
    ASSERT_NE(ext0, nullptr);
    auto* ext1 = dynamic_cast<PrinterExtruder*>(
        f.printer->lookupObject("extruder1", nullptr).get());
    ASSERT_NE(ext1, nullptr);
    ext0->extruderStepper()->handleConnect();
    ext1->extruderStepper()->handleConnect();
    auto* backend = dynamic_cast<motion::TetherMotionBackend*>(
        th->motionBackend());
    ASSERT_NE(backend, nullptr);
    ConfigWrapper rootCfg = f.section("printer");
    f.printer->loadObject(rootCfg, "gcode_move");

    f.homeAllAxes(*th);
    auto* mq = testMotionQueuing(f);
    ASSERT_NE(mq, nullptr);
    mq->stats(f.reactor.monotonic());
    auto* dispatch = dynamic_cast<GcodeDispatch*>(
        f.printer->lookupObject("gcode", nullptr).get());
    ASSERT_NE(dispatch, nullptr);
    f.printer->sendEvent("klippy:ready");

    const auto settle = [&]() {
        th->flushStepGeneration();
        mq->flushAllStepsSync();
        f.pumpSteps();
    };

    // PA segments are appended at window emission and expire as step
    // generation consumes them, so capture right after the planning
    // flush — before generation runs.
    const auto planMoveAndCountSegments = [&](const char* cmd) -> size_t {
        dispatch->processCommands({cmd}, false);
        th->flushStepGeneration();
        const size_t segs = backend->pendingPaSegments();
        mq->flushAllStepsSync();
        f.pumpSteps();
        return segs;
    };

    // Printing move with the PA-free extruder: no PA profile segments.
    EXPECT_EQ(planMoveAndCountSegments("G1 X10 E2 F600"), 0u);

    // Switch to the PA-carrying extruder: the same move shape now builds
    // the cross-window PA profile.
    ASSERT_NO_THROW(dispatch->processCommands(
        {"ACTIVATE_EXTRUDER EXTRUDER=extruder1"}, false));
    ASSERT_NO_THROW(dispatch->processCommands({"G92 E0"}, false));
EXPECT_GT(planMoveAndCountSegments("G1 X20 E2 F600"), 0u)
        << "PA coupling did not follow the activated extruder";

    // And back: coupling disengages with the PA-free extruder active.
    ASSERT_NO_THROW(dispatch->processCommands(
        {"ACTIVATE_EXTRUDER EXTRUDER=extruder"}, false));
    ASSERT_NO_THROW(dispatch->processCommands({"G92 E0"}, false));
    EXPECT_EQ(planMoveAndCountSegments("G1 X30 E2 F600"), 0u)
        << "PA coupling did not disengage after switching back";
    EXPECT_FALSE(f.printer->isShutdown());
}


// ---------------------------------------------------------------------------
// Synchronized multi-extrusion (#71)
// ---------------------------------------------------------------------------

namespace {

/// Build an [extruderN] config section with collision-free pin assignment.
std::string extruderNSection(int n, const std::string& extra = {})
{
    const int pinBase = 20 + n * 3;
    return std::format("[extruder{}]\n"
                       "heater_pin = mcu:PC{}\n"
                       "sensor_type = test_sensor\n"
                       "min_temp = 0\n"
                       "max_temp = 300\n"
                       "control = watermark\n"
                       "min_extrude_temp = 0\n"
                       "nozzle_diameter = 0.4\n"
                       "filament_diameter = 1.75\n"
                       "step_pin = mcu:PC{}\n"
                       "dir_pin = mcu:PC{}\n"
                       "rotation_distance = 1.538\n"
                       "microsteps = 32\n"
                       "full_steps_per_rotation = 200\n",
                       n, pinBase, pinBase + 1, pinBase + 2) +
           extra;
}

/// Multi-extruder fixture context: loads gcode_move, collects the
/// extruder objects and their steppers in slot order.
struct MultiExtruderCtx {
    std::vector<PrinterExtruder*> extruders;
    std::vector<host::MCUStepper*> steppers;
    GcodeDispatch* dispatch = nullptr;
    motion::MotionQueuing* mq = nullptr;
    motion::TetherMotionBackend* backend = nullptr;

    PrinterExtruder* ext(size_t i) const { return extruders.at(i); }
    host::MCUStepper* stepper(size_t i) const { return steppers.at(i); }
};

/// Set up a machine with 1 primary (from paExtruderSection, in config)
/// plus count-1 secondary extruders (extruder1..extruderN-1).
MultiExtruderCtx setupMultiExtruder(TbFixture& f, ToolHead& th, int count)
{
    MultiExtruderCtx ctx;
    PrinterExtruder* ext0 = addTestExtruder(f);
    EXPECT_NE(ext0, nullptr);
    ctx.extruders.push_back(ext0);
    for (int i = 1; i < count; ++i) {
        auto obj = f.printer->lookupObject(std::format("extruder{}", i),
                                           nullptr);
        auto* pe = dynamic_cast<PrinterExtruder*>(obj.get());
        EXPECT_NE(pe, nullptr) << "extruder" << i << " missing";
        ctx.extruders.push_back(pe);
    }
    for (auto* pe : ctx.extruders) {
        if (!pe)
            continue;
        EXPECT_NE(pe->extruderStepper(), nullptr);
        pe->extruderStepper()->handleConnect();
        ctx.steppers.push_back(pe->extruderStepper()->stepper());
        EXPECT_NE(ctx.steppers.back(), nullptr);
    }
    ConfigWrapper rootCfg = f.section("printer");
    f.printer->loadObject(rootCfg, "gcode_move");
    f.homeAllAxes(th);
    ctx.mq = testMotionQueuing(f);
    EXPECT_NE(ctx.mq, nullptr);
    ctx.mq->stats(f.reactor.monotonic());
    ctx.dispatch = dynamic_cast<GcodeDispatch*>(
        f.printer->lookupObject("gcode", nullptr).get());
    EXPECT_NE(ctx.dispatch, nullptr);
    ctx.backend = dynamic_cast<motion::TetherMotionBackend*>(
        th.motionBackend());
    EXPECT_NE(ctx.backend, nullptr);
    f.printer->sendEvent("klippy:ready");
    return ctx;
}

void settleMulti(TbFixture& f, ToolHead& th, MultiExtruderCtx& ctx)
{
    th.flushStepGeneration();
    ctx.mq->flushAllStepsSync();
    f.pumpSteps();
}

} // namespace

TEST(TetherBackend, SynchronizedExtrusionMovesBothExtrudersInLockstep)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection() + extruderNSection(1));
    auto th = f.makeToolHead();
    auto ctx = setupMultiExtruder(f, *th, 2);
    const double tol0 = 2. * ctx.stepper(0)->getStepDist();
    const double tol1 = 2. * ctx.stepper(1)->getStepDist();

    // Unmixed baseline: only the active extruder moves.
    ASSERT_NO_THROW(ctx.dispatch->processCommands({"M83"}, false));
    ASSERT_NO_THROW(ctx.dispatch->processCommands({"G1 E4 F300"}, false));
    settleMulti(f, *th, ctx);
    EXPECT_NEAR(ctx.stepper(0)->getCommandedPosition(), 4., tol0);
    EXPECT_NEAR(ctx.stepper(1)->getCommandedPosition(), 0., tol1);

    // Equal mix: both extruders advance the full commanded distance —
    // synchronized multi-extrusion (weights are multipliers).
    ASSERT_NO_THROW(ctx.dispatch->processCommands(
        {"SET_EXTRUDER_MIX WEIGHTS=1,1"}, false));
    ASSERT_NO_THROW(ctx.dispatch->processCommands({"G1 E4 F300"}, false));
    settleMulti(f, *th, ctx);
    EXPECT_NEAR(ctx.stepper(0)->getCommandedPosition(), 8., tol0)
        << "extruder0 did not receive its mixed share";
    EXPECT_NEAR(ctx.stepper(1)->getCommandedPosition(), 4., tol1)
        << "extruder1 did not extrude in lockstep";
    EXPECT_FALSE(f.printer->isShutdown());
}

TEST(TetherBackend, WeightedMixDistributesFilamentExactly)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection() + extruderNSection(1));
    auto th = f.makeToolHead();
    auto ctx = setupMultiExtruder(f, *th, 2);
    const double tol0 = 2. * ctx.stepper(0)->getStepDist();
    const double tol1 = 2. * ctx.stepper(1)->getStepDist();

    ASSERT_NO_THROW(ctx.dispatch->processCommands({"M83"}, false));
    ASSERT_NO_THROW(ctx.dispatch->processCommands(
        {"SET_EXTRUDER_MIX WEIGHTS=0.75,0.25"}, false));
    ASSERT_NO_THROW(ctx.dispatch->processCommands({"G1 E8 F300"}, false));
    settleMulti(f, *th, ctx);
    EXPECT_NEAR(ctx.stepper(0)->getCommandedPosition(), 6., tol0);
    EXPECT_NEAR(ctx.stepper(1)->getCommandedPosition(), 2., tol1);
    EXPECT_FALSE(f.printer->isShutdown());
}

TEST(TetherBackend, ThreeExtruderMixSynchronizesAllSlots)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection() + extruderNSection(1) +
                extruderNSection(2));
    auto th = f.makeToolHead();
    auto ctx = setupMultiExtruder(f, *th, 3);

    ASSERT_NO_THROW(ctx.dispatch->processCommands({"M83"}, false));
    ASSERT_NO_THROW(ctx.dispatch->processCommands(
        {"SET_EXTRUDER_MIX WEIGHTS=0.5,0.3,0.2"}, false));
    ASSERT_NO_THROW(ctx.dispatch->processCommands({"G1 E10 F300"}, false));
    settleMulti(f, *th, ctx);
    EXPECT_NEAR(ctx.stepper(0)->getCommandedPosition(), 5.,
                2. * ctx.stepper(0)->getStepDist());
    EXPECT_NEAR(ctx.stepper(1)->getCommandedPosition(), 3.,
                2. * ctx.stepper(1)->getStepDist());
    EXPECT_NEAR(ctx.stepper(2)->getCommandedPosition(), 2.,
                2. * ctx.stepper(2)->getStepDist());
    EXPECT_FALSE(f.printer->isShutdown());
}

TEST(TetherBackend, MixResetRestoresUpstreamBehavior)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection() + extruderNSection(1));
    auto th = f.makeToolHead();
    auto ctx = setupMultiExtruder(f, *th, 2);
    const double tol0 = 2. * ctx.stepper(0)->getStepDist();
    const double tol1 = 2. * ctx.stepper(1)->getStepDist();

    ASSERT_NO_THROW(ctx.dispatch->processCommands({"M83"}, false));
    ASSERT_NO_THROW(ctx.dispatch->processCommands(
        {"SET_EXTRUDER_MIX WEIGHTS=1,1"}, false));
    ASSERT_NO_THROW(ctx.dispatch->processCommands({"G1 E2 F300"}, false));
    settleMulti(f, *th, ctx);
    EXPECT_NEAR(ctx.stepper(1)->getCommandedPosition(), 2., tol1);

    // Reset: subsequent extrusion is active-only again.
    ASSERT_NO_THROW(ctx.dispatch->processCommands(
        {"SET_EXTRUDER_MIX"}, false));
    ASSERT_NO_THROW(ctx.dispatch->processCommands({"G1 E2 F300"}, false));
    settleMulti(f, *th, ctx);
    EXPECT_NEAR(ctx.stepper(0)->getCommandedPosition(), 4., tol0);
    EXPECT_NEAR(ctx.stepper(1)->getCommandedPosition(), 2., tol1)
        << "extruder1 moved after mix reset";
    EXPECT_FALSE(f.printer->isShutdown());
}

TEST(TetherBackend, MixedExtrusionDuringPrintMoveKeepsSpatialFeed)
{
    // Extrusion synchronized with XYZ motion: the spatial move time must
    // not stretch just because two extruders accompany it. Measure the
    // duration of the SAME 50 mm print move unmixed vs mixed. Fresh
    // fixtures per measurement: reusing one scheduling state conflates
    // the duration with the NeedPrime re-anchor offset (documented test
    // fixture trap).
    const auto measure = [](bool mixed) {
        TbFixture f(cartesianConfig("motion_executor = tether\n") +
                    paExtruderSection() + extruderNSection(1));
        auto th = f.makeToolHead();
        auto ctx = setupMultiExtruder(f, *th, 2);
        ctx.dispatch->processCommands({"M83"}, false);
        if (mixed)
            ctx.dispatch->processCommands(
                {"SET_EXTRUDER_MIX WEIGHTS=1,1"}, false);
        // Warm-up move clears the priming state so the measurement
        // isolates pure move duration.
        ctx.dispatch->processCommands({"G1 X1 F3000"}, false);
        th->flushStepGeneration();
        ctx.mq->flushAllStepsSync();
        f.pumpSteps();
        const double t0 = th->printTime();
        ctx.dispatch->processCommands({"G1 X51 E2 F3000"}, false);
        th->flushStepGeneration();
        const double dur = th->printTime() - t0;
        ctx.mq->flushAllStepsSync();
        f.pumpSteps();
        return dur;
    };
    const double unmixed = measure(false);
    const double mixed = measure(true);
    ASSERT_GT(unmixed, 0.);
    ASSERT_GT(mixed, 0.);
    EXPECT_NEAR(mixed, unmixed, unmixed * 0.05)
        << "synchronized extrusion slowed the spatial move";
}

TEST(TetherBackend, PerSlotPressureAdvanceAppliesToEachExtruder)
{
    // extruder0 PA-free, extruder1 carries PA. Mixed extrusion must
    // build a PA chain for extruder1's slot while extruder0's stays
    // empty — compensation is per-slot, not per-machine.
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection() +
                extruderNSection(1, "pressure_advance = 0.05\n"
                                    "pressure_advance_smooth_time = 0.02\n"));
    auto th = f.makeToolHead();
    auto ctx = setupMultiExtruder(f, *th, 2);

    ASSERT_NO_THROW(ctx.dispatch->processCommands({"M83"}, false));
    ASSERT_NO_THROW(ctx.dispatch->processCommands(
        {"SET_EXTRUDER_MIX WEIGHTS=0.5,0.5"}, false));
    ASSERT_NO_THROW(ctx.dispatch->processCommands({"G1 X20 E4 F600"}, false));
    th->flushStepGeneration();
    // At least one PA chain segment exists (extruder1's slot); the
    // PA-free extruder contributes none — total equals extruder1's.
    const size_t segs = ctx.backend->pendingPaSegments();
    ctx.mq->flushAllStepsSync();
    f.pumpSteps();
    EXPECT_GT(segs, 0u) << "mixed extrusion built no PA profile for the "
                           "PA-carrying extruder's slot";

    // Positions still land exactly per mix weights — PA offsets cancel
    // rest-to-rest.
    settleMulti(f, *th, ctx);
    EXPECT_NEAR(ctx.stepper(0)->getCommandedPosition(), 2.,
                4. * ctx.stepper(0)->getStepDist());
    EXPECT_NEAR(ctx.stepper(1)->getCommandedPosition(), 2.,
                4. * ctx.stepper(1)->getStepDist());
    EXPECT_FALSE(f.printer->isShutdown());
}

TEST(TetherBackend, MixIsIndependentOfExtruderActivation)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection() + extruderNSection(1));
    auto th = f.makeToolHead();
    auto ctx = setupMultiExtruder(f, *th, 2);
    const double tol0 = 2. * ctx.stepper(0)->getStepDist();
    const double tol1 = 2. * ctx.stepper(1)->getStepDist();

    ASSERT_NO_THROW(ctx.dispatch->processCommands({"M83"}, false));
    ASSERT_NO_THROW(ctx.dispatch->processCommands(
        {"SET_EXTRUDER_MIX WEIGHTS=1,1"}, false));
    // Switching the active extruder must not disturb the mix: slots are
    // independent, activation only retargets unmixed deposits.
    ASSERT_NO_THROW(ctx.dispatch->processCommands(
        {"ACTIVATE_EXTRUDER EXTRUDER=extruder1"}, false));
    ASSERT_NO_THROW(ctx.dispatch->processCommands({"G1 E4 F300"}, false));
    settleMulti(f, *th, ctx);
    EXPECT_NEAR(ctx.stepper(0)->getCommandedPosition(), 4., tol0);
    EXPECT_NEAR(ctx.stepper(1)->getCommandedPosition(), 4., tol1);
    EXPECT_FALSE(f.printer->isShutdown());
}

TEST(TetherBackend, SlotPositionsContinuousAcrossMixedAndSinglePhases)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection() + extruderNSection(1));
    auto th = f.makeToolHead();
    auto ctx = setupMultiExtruder(f, *th, 2);
    const double tol0 = 2. * ctx.stepper(0)->getStepDist();
    const double tol1 = 2. * ctx.stepper(1)->getStepDist();

    // Phase 1: single extrusion on extruder0.
    ASSERT_NO_THROW(ctx.dispatch->processCommands({"M83"}, false));
    ASSERT_NO_THROW(ctx.dispatch->processCommands({"G1 E5 F300"}, false));
    settleMulti(f, *th, ctx);
    // Phase 2: mixed.
    ASSERT_NO_THROW(ctx.dispatch->processCommands(
        {"SET_EXTRUDER_MIX WEIGHTS=1,1"}, false));
    ASSERT_NO_THROW(ctx.dispatch->processCommands({"G1 E2 F300"}, false));
    settleMulti(f, *th, ctx);
    // Phase 3: back to single (mix reset), then switch extruders.
    ASSERT_NO_THROW(ctx.dispatch->processCommands(
        {"SET_EXTRUDER_MIX"}, false));
    ASSERT_NO_THROW(ctx.dispatch->processCommands(
        {"ACTIVATE_EXTRUDER EXTRUDER=extruder1"}, false));
    ASSERT_NO_THROW(ctx.dispatch->processCommands({"G92 E0"}, false));
    ASSERT_NO_THROW(ctx.dispatch->processCommands({"G1 E1 F300"}, false));
    settleMulti(f, *th, ctx);

    // Totals are exact cumulative sums per slot — continuity proof.
    EXPECT_NEAR(ctx.stepper(0)->getCommandedPosition(), 7., tol0)
        << "extruder0 position not continuous across phases";
    EXPECT_NEAR(ctx.stepper(1)->getCommandedPosition(), 3., tol1)
        << "extruder1 position not continuous across phases";
    EXPECT_FALSE(f.printer->isShutdown());
}

TEST(TetherBackend, G92ResetsActiveExtruderSlotCoordinate)
{
    // Absolute extrusion (M82) with extruder1 active: G92 E0 must reset
    // the ACTIVE slot's user coordinate. If it incorrectly wrote slot
    // 3's base offset, the subsequent absolute E2 deposit would compute
    // its delta against the stale offset and RETRACT 3mm instead of
    // extruding 2mm.
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection() + extruderNSection(1));
    auto th = f.makeToolHead();
    auto ctx = setupMultiExtruder(f, *th, 2);
    const double tol1 = 2. * ctx.stepper(1)->getStepDist();

    ASSERT_NO_THROW(ctx.dispatch->processCommands({"M82"}, false));
    ASSERT_NO_THROW(ctx.dispatch->processCommands(
        {"ACTIVATE_EXTRUDER EXTRUDER=extruder1"}, false));
    ASSERT_NO_THROW(ctx.dispatch->processCommands({"G92 E0"}, false));
    ASSERT_NO_THROW(ctx.dispatch->processCommands({"G1 E5 F300"}, false));
    settleMulti(f, *th, ctx);
    ASSERT_NO_THROW(ctx.dispatch->processCommands({"G92 E0"}, false));
    ASSERT_NO_THROW(ctx.dispatch->processCommands({"G1 E2 F300"}, false));
    settleMulti(f, *th, ctx);
    EXPECT_NEAR(ctx.stepper(1)->getCommandedPosition(), 7., tol1)
        << "G92 E0 did not reset the active slot's user coordinate";
    EXPECT_FALSE(f.printer->isShutdown());
}

TEST(TetherBackend, PerExtruderVelocityLimitEnforcedDuringMixing)
{
    // extruder1 has a tight max_extrude_only_velocity. Mixed extrusion
    // must slow the extrusion phase below what the unlimited extruder
    // could do — per-slot limits are independent hardware constraints.
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection("max_extrude_only_velocity = 50\n"
                                  "max_extrude_only_accel = 500\n") +
                extruderNSection(1, "max_extrude_only_velocity = 5\n"
                                    "max_extrude_only_accel = 500\n"));
    auto th = f.makeToolHead();
    auto ctx = setupMultiExtruder(f, *th, 2);

    // Unmixed extrusion on the fast extruder.
    const auto measureMove = [&](const char* cmd) {
        const double t0 = th->printTime();
        ctx.dispatch->processCommands({cmd}, false);
        th->flushStepGeneration();
        const double dur = th->printTime() - t0;
        ctx.mq->flushAllStepsSync();
        f.pumpSteps();
        return dur;
    };
    ASSERT_NO_THROW(ctx.dispatch->processCommands({"M83"}, false));
    const double fastDur = measureMove("G1 E10 F3000");

    // Mixed: the slow extruder joins — duration must stretch.
    ASSERT_NO_THROW(ctx.dispatch->processCommands(
        {"SET_EXTRUDER_MIX WEIGHTS=1,1"}, false));
    const double mixedDur = measureMove("G1 E10 F3000");

    ASSERT_GT(fastDur, 0.);
    EXPECT_GT(mixedDur, fastDur * 1.5)
        << std::format("slow extruder's limit not enforced in mixing "
                       "(fast={:.3f}s mixed={:.3f}s)", fastDur, mixedDur);
    EXPECT_FALSE(f.printer->isShutdown());
}

TEST(TetherBackend, SixExtruderMixScalesWithinCeiling)
{
    // Arbitrary-count proof: six synchronized extruders (axis slots
    // 3..8 of the ceiling-12 executor) distribute exactly.
    std::string cfg = cartesianConfig("motion_executor = tether\n") +
                      paExtruderSection();
    for (int i = 1; i < 6; ++i)
        cfg += extruderNSection(i);
    TbFixture f(cfg);
    auto th = f.makeToolHead();
    auto ctx = setupMultiExtruder(f, *th, 6);

    ASSERT_NO_THROW(ctx.dispatch->processCommands({"M83"}, false));
    ASSERT_NO_THROW(ctx.dispatch->processCommands(
        {"SET_EXTRUDER_MIX WEIGHTS=1,1,1,1,1,1"}, false));
    ASSERT_NO_THROW(ctx.dispatch->processCommands({"G1 E3 F300"}, false));
    settleMulti(f, *th, ctx);
    for (int i = 0; i < 6; ++i) {
        EXPECT_NEAR(ctx.stepper(i)->getCommandedPosition(), 3.,
                    2. * ctx.stepper(i)->getStepDist())
            << "extruder" << i << " desynchronized";
    }
    EXPECT_FALSE(f.printer->isShutdown());
}

TEST(TetherBackend, MixedExtrudeOnlyMoveUsesSlowestExtruderTiming)
{
    // Extrude-only moves (no XYZ): upstream uses the extrusion distance
    // for timing. With mixed weights the largest per-slot distance
    // dominates — verify the move completes and positions are exact.
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection() + extruderNSection(1));
    auto th = f.makeToolHead();
    auto ctx = setupMultiExtruder(f, *th, 2);

    ASSERT_NO_THROW(ctx.dispatch->processCommands({"M83"}, false));
    ASSERT_NO_THROW(ctx.dispatch->processCommands(
        {"SET_EXTRUDER_MIX WEIGHTS=1,0.1"}, false));
    ASSERT_NO_THROW(ctx.dispatch->processCommands({"G1 E10 F600"}, false));
    settleMulti(f, *th, ctx);
    EXPECT_NEAR(ctx.stepper(0)->getCommandedPosition(), 10.,
                2. * ctx.stepper(0)->getStepDist());
    EXPECT_NEAR(ctx.stepper(1)->getCommandedPosition(), 1.,
                2. * ctx.stepper(1)->getStepDist());
    EXPECT_FALSE(f.printer->isShutdown());
}


TEST(TetherBackend, MixedExtrusionOnArcSynchronizesAllSlotsWithSweep)
{
    // Extruding arc with a 1:1 mix: every extruding slot must advance
    // proportionally to the circular sweep — the angle-sync correction
    // is ceiling-wide (#71). Verify exact cumulative positions after a
    // mixed arc, which would deviate if a slot followed the raw plan
    // interpolation instead of the arc angle.
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection() + extruderNSection(1));
    auto th = f.makeToolHead();
    auto ctx = setupMultiExtruder(f, *th, 2);
    ConfigWrapper rootCfg = f.section("printer");
    f.printer->loadObject(rootCfg, "gcode_arcs");
    const double tol0 = 2. * ctx.stepper(0)->getStepDist();
    const double tol1 = 2. * ctx.stepper(1)->getStepDist();

    // Large-radius arc: per-slot extrusion ratios stay within the
    // max_extrude_cross_section kinematic check.
    ctx.dispatch->processCommands({"M83"}, false);
    ctx.dispatch->processCommands({"G1 X10 Y10 F600"}, false);
    ctx.dispatch->processCommands(
        {"SET_EXTRUDER_MIX WEIGHTS=1,1"}, false);
    ctx.dispatch->processCommands(
        {"G3 X15 Y15 I0 J5 E1 F600"}, false);
    settleMulti(f, *th, ctx);
    EXPECT_NEAR(ctx.stepper(0)->getCommandedPosition(), 1., tol0)
        << "extruder0 not angle-synchronized on the arc";
    EXPECT_NEAR(ctx.stepper(1)->getCommandedPosition(), 1., tol1)
        << "extruder1 not angle-synchronized on the arc";
    EXPECT_FALSE(f.printer->isShutdown());
}

TEST(TetherBackend, MixedRetractionWithdrawsAllSlotsProportionally)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection() + extruderNSection(1));
    auto th = f.makeToolHead();
    auto ctx = setupMultiExtruder(f, *th, 2);
    const double tol0 = 2. * ctx.stepper(0)->getStepDist();
    const double tol1 = 2. * ctx.stepper(1)->getStepDist();

    ctx.dispatch->processCommands({"M83"}, false);
    ctx.dispatch->processCommands(
        {"SET_EXTRUDER_MIX WEIGHTS=1,0.5"}, false);
    // Forward then retract: slots move proportionally in both
    // directions, net positions reflect the difference exactly.
    ctx.dispatch->processCommands({"G1 E4 F300"}, false);
    ctx.dispatch->processCommands({"G1 E-1 F300"}, false);
    settleMulti(f, *th, ctx);
    EXPECT_NEAR(ctx.stepper(0)->getCommandedPosition(), 3., tol0);
    EXPECT_NEAR(ctx.stepper(1)->getCommandedPosition(), 1.5, tol1);
    EXPECT_FALSE(f.printer->isShutdown());
}

TEST(TetherBackend, MixWiderThanRegisteredExtrudersIgnoresTrailingSlots)
{
    // WEIGHTS entries beyond the machine's extruders are harmless: the
    // slots don't exist, so no motion deposits there (positions vector
    // is widened but the backend audits unbound-slot motion only when
    // positions actually change — zero-weight slots never do).
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection() + extruderNSection(1));
    auto th = f.makeToolHead();
    auto ctx = setupMultiExtruder(f, *th, 2);
    const double tol0 = 2. * ctx.stepper(0)->getStepDist();

    ctx.dispatch->processCommands({"M83"}, false);
    ctx.dispatch->processCommands(
        {"SET_EXTRUDER_MIX WEIGHTS=1,0,0,0"}, false);
    ctx.dispatch->processCommands({"G1 E3 F300"}, false);
    settleMulti(f, *th, ctx);
    EXPECT_NEAR(ctx.stepper(0)->getCommandedPosition(), 3., tol0);
    EXPECT_FALSE(f.printer->isShutdown());
}

TEST(TetherBackend, InvalidMixWeightsRejected)
{
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection() + extruderNSection(1));
    auto th = f.makeToolHead();
    auto ctx = setupMultiExtruder(f, *th, 2);

    EXPECT_THROW(ctx.dispatch->processCommands(
                     {"SET_EXTRUDER_MIX WEIGHTS=0,0"}, false),
                 CommandError);
    EXPECT_THROW(ctx.dispatch->processCommands(
                     {"SET_EXTRUDER_MIX WEIGHTS=abc"}, false),
                 CommandError);
    EXPECT_THROW(ctx.dispatch->processCommands(
                     {"SET_EXTRUDER_MIX WEIGHTS=1,-0.5"}, false),
                 CommandError);
    EXPECT_FALSE(f.printer->isShutdown());
}

TEST(TetherBackendTransformedGeometry, LineCompilesToExactPiecewiseQuadratic)
{
    BedMeshGeometryFixture fx;
    const host::Coord startPos{1., 1., 0.2, 0.};
    const host::Coord endPos{9., 9., 0.2, 1.};
    const auto compiled =
        fx.bedMesh->compileTransformedLine(startPos, endPos, 1.);
    ASSERT_TRUE(compiled.has_value());
    EXPECT_EQ(compiled->degree, 3u - 1u);
    EXPECT_DOUBLE_EQ(compiled->certifiedDeviationMm, 0.);

    // The diagonal crosses the X=5 and Y=5 grid lines simultaneously at
    // lambda=1/2, producing two exact quadratic Bézier spans.
    ASSERT_EQ(compiled->controlPoints.size(), 5u);
    ASSERT_EQ(compiled->knots.size(), 8u);
    EXPECT_DOUBLE_EQ(compiled->knots[0], 0.);
    EXPECT_DOUBLE_EQ(compiled->knots[2], 0.);
    EXPECT_DOUBLE_EQ(compiled->knots[3], 0.5);
    EXPECT_DOUBLE_EQ(compiled->knots[4], 0.5);
    EXPECT_DOUBLE_EQ(compiled->knots[5], 1.);
    EXPECT_DOUBLE_EQ(compiled->knots[7], 1.);

    auto curve = fx.nurbsCurve(*compiled);
    double maxErr = 0.;
    double maxEndpointLinearZDeviation = 0.;
    for (int i = 0; i <= 400; ++i) {
        const double u = static_cast<double>(i) / 400.;
        const double x = 1. + 8. * u;
        const double y = 1. + 8. * u;
        const double meshZ = fx.meshPtr->calcZ(x, y);
        const std::array<double, 4> exact{
            x, y, 0.2 + meshZ, u};
        const auto actual = curve.evaluate(u);
        for (size_t axis = 0; axis < 4; ++axis)
            maxErr = std::max(maxErr,
                              std::abs(actual[axis] - exact[axis]));
        const double endpointLinearZ = 0.2 +
            (1. - u) * fx.meshPtr->calcZ(1., 1.) +
            u * fx.meshPtr->calcZ(9., 9.);
        maxEndpointLinearZDeviation = std::max(
            maxEndpointLinearZDeviation,
            std::abs(exact[2] - endpointLinearZ));
    }
    EXPECT_LT(maxErr, 2e-11) << "maxErr=" << maxErr;
    EXPECT_GT(maxEndpointLinearZDeviation, 0.3)
        << "test mesh must distinguish exact quadratic modulation from a chord";

    const auto p0 = curve.evaluate(0.);
    const auto p1 = curve.evaluate(1.);
    EXPECT_NEAR(p0[2], 0.2 + fx.meshPtr->calcZ(1., 1.), 1e-12);
    EXPECT_NEAR(p1[2], 0.2 + fx.meshPtr->calcZ(9., 9.), 1e-12);
    EXPECT_NEAR(p1[3], 1., 1e-12);
}

TEST(TetherBackendTransformedGeometry, ArcIsAngleSynchronizedAndDeviationCertified)
{
    BedMeshGeometryFixture fx;
    const host::Coord startPos{10., 5., 0.2, 0.};
    const host::Coord endPos{5., 10., 0.2, 1.};
    const host::Coord centerPos{5., 5., 0., 0.};
    const auto compiled = fx.bedMesh->compileTransformedArc(
        startPos, endPos, centerPos, MotionArcPlane::XY, false, 1.);
    ASSERT_TRUE(compiled.has_value());
    EXPECT_EQ(compiled->degree, 3u);
    EXPECT_GT(compiled->certifiedDeviationMm, 0.);
    EXPECT_LE(compiled->certifiedDeviationMm, 1e-4);
    EXPECT_GT(compiled->controlPoints.size(), 4u)
        << "adaptive refinement must subdivide the seed circle spans";

    auto curve = fx.nurbsCurve(*compiled);
    constexpr double pi = 3.14159265358979323846;
    double maxRadiusErr = 0.;
    double maxZErr = 0.;
    double maxEErr = 0.;
    double maxXyErr = 0.;
    double maxVectorErr = 0.;
    for (int i = 0; i <= 1000; ++i) {
        const double u = static_cast<double>(i) / 1000.;
        const double theta = 0.5 * pi * u;
        const double x = 5. + 5. * std::cos(theta);
        const double y = 5. + 5. * std::sin(theta);
        const double exactZ = 0.2 + fx.meshPtr->calcZ(x, y);
        const auto actual = curve.evaluate(u);
        maxRadiusErr = std::max(
            maxRadiusErr,
            std::abs(std::hypot(actual[0] - 5., actual[1] - 5.) - 5.));
        maxXyErr = std::max(
            maxXyErr, std::hypot(actual[0] - x, actual[1] - y));
        maxZErr = std::max(maxZErr, std::abs(actual[2] - exactZ));
        maxEErr = std::max(maxEErr, std::abs(actual[3] - u));
        const double dx = actual[0] - x;
        const double dy = actual[1] - y;
        const double dz = actual[2] - exactZ;
        const double de = actual[3] - u;
        maxVectorErr = std::max(
            maxVectorErr,
            std::sqrt(dx * dx + dy * dy + dz * dz + de * de));
    }
    // 1e-3 mm is one micron; the configured certificate target is ten
    // times tighter. E is linear in normalized angle and is represented
    // exactly by cubic Hermite interpolation.
    EXPECT_LT(maxRadiusErr, 1e-4) << "maxRadiusErr=" << maxRadiusErr;
    EXPECT_LT(maxXyErr, 1e-4) << "maxXyErr=" << maxXyErr;
    EXPECT_LT(maxZErr, 1e-4) << "maxZErr=" << maxZErr;
    EXPECT_LT(maxEErr, 1e-10) << "maxEErr=" << maxEErr;
    EXPECT_LE(maxVectorErr,
              compiled->certifiedDeviationMm * 1.000001 + 1e-12)
        << "observed=" << maxVectorErr
        << " certified=" << compiled->certifiedDeviationMm;

    const auto p0 = curve.evaluate(0.);
    const auto p1 = curve.evaluate(1.);
    for (size_t axis = 0; axis < 4; ++axis) {
        EXPECT_NEAR(p0[axis], startPos[axis], 1e-11);
        EXPECT_NEAR(p1[axis], endPos[axis], 1e-11);
    }
}


TEST(TetherBackendTransformedGeometry,
     AdaptiveArcRefinementHonorsConfiguredTolerance)
{
    BedMeshGeometryFixture defaultFx;
    BedMeshGeometryFixture tightFx(
        "motion_executor = tether\n", false,
        "transformed_geometry_tolerance = 0.000001\n");
    const host::Coord startPos{10., 5., 0.2, 0.};
    const host::Coord endPos{5., 10., 0.2, 1.};
    const host::Coord centerPos{5., 5., 0., 0.};
    const auto defaultCurve = defaultFx.bedMesh->compileTransformedArc(
        startPos, endPos, centerPos, MotionArcPlane::XY, false, 1.);
    const auto tightCurve = tightFx.bedMesh->compileTransformedArc(
        startPos, endPos, centerPos, MotionArcPlane::XY, false, 1.);
    ASSERT_TRUE(defaultCurve.has_value());
    ASSERT_TRUE(tightCurve.has_value());
    EXPECT_LE(defaultCurve->certifiedDeviationMm, 1e-4)
        << "certified=" << defaultCurve->certifiedDeviationMm;
    EXPECT_LE(tightCurve->certifiedDeviationMm, 1e-6)
        << "certified=" << tightCurve->certifiedDeviationMm;
    EXPECT_GT(tightCurve->controlPoints.size(),
              defaultCurve->controlPoints.size())
        << "defaultCp=" << defaultCurve->controlPoints.size()
        << " tightCp=" << tightCurve->controlPoints.size()
        << " defaultCert=" << defaultCurve->certifiedDeviationMm
        << " tightCert=" << tightCurve->certifiedDeviationMm;
}

TEST(TetherBackendTransformedGeometry,
     ArcCompilerInsertsMeshCellDerivativeBreakpoints)
{
    BedMeshGeometryFixture fx;
    constexpr double pi = 3.14159265358979323846;
    constexpr double radius = 4.;
    constexpr double startAngle = -10. * pi / 180.;
    constexpr double endAngle = 100. * pi / 180.;
    const host::Coord startPos{
        5. + radius * std::cos(startAngle),
        5. + radius * std::sin(startAngle), 0.2, 0.};
    const host::Coord endPos{
        5. + radius * std::cos(endAngle),
        5. + radius * std::sin(endAngle), 0.2, 1.};
    const host::Coord centerPos{5., 5., 0., 0.};
    const auto compiled = fx.bedMesh->compileTransformedArc(
        startPos, endPos, centerPos, MotionArcPlane::XY, false, 1.);
    ASSERT_TRUE(compiled.has_value());
    EXPECT_LE(compiled->certifiedDeviationMm, 1e-4);

    // The CCW 110° arc crosses the interior Y=5 grid line at theta=0 and
    // the interior X=5 grid line at theta=90°. Those bilinear-cell
    // derivative discontinuities must be exact NURBS knots, not smoothed
    // adaptive-fit artifacts.
    const double yCrossSigma = 10. / 110.;
    const double xCrossSigma = 100. / 110.;
    const auto hasKnot = [&](double sigma) {
        return std::any_of(compiled->knots.begin(), compiled->knots.end(),
                           [&](double k) {
                               return std::abs(k - sigma) < 1e-9;
                           });
    };
    EXPECT_TRUE(hasKnot(yCrossSigma));
    EXPECT_TRUE(hasKnot(xCrossSigma));

    auto curve = fx.nurbsCurve(*compiled);
    double maxXyErr = 0.;
    double maxZErr = 0.;
    for (int i = 0; i <= 600; ++i) {
        const double u = static_cast<double>(i) / 600.;
        const double theta = startAngle +
            (endAngle - startAngle) * u;
        const double x = 5. + radius * std::cos(theta);
        const double y = 5. + radius * std::sin(theta);
        const auto actual = curve.evaluate(u);
        maxXyErr = std::max(maxXyErr,
                            std::hypot(actual[0] - x, actual[1] - y));
        maxZErr = std::max(
            maxZErr,
            std::abs(actual[2] - (0.2 + fx.meshPtr->calcZ(x, y))));
    }
    EXPECT_LT(maxXyErr, 1e-4) << "maxXyErr=" << maxXyErr;
    EXPECT_LT(maxZErr, 2e-4) << "maxZErr=" << maxZErr;
}

TEST(TetherBackendTransformedGeometry,
     ClockwiseArcUsesNegativeAngularSweep)
{
    BedMeshGeometryFixture fx;
    constexpr double pi = 3.14159265358979323846;
    constexpr double radius = 4.;
    const host::Coord startPos{9., 6., 0.2, 0.3};
    const host::Coord endPos{5., 2., 0.2, 0.3};
    const host::Coord centerPos{5., 6., 0., 0.};
    const auto compiled = fx.bedMesh->compileTransformedArc(
        startPos, endPos, centerPos, MotionArcPlane::XY, true, 1.);
    ASSERT_TRUE(compiled.has_value());

    auto curve = fx.nurbsCurve(*compiled);
    double maxXyErr = 0.;
    double maxEErr = 0.;
    for (int i = 0; i <= 400; ++i) {
        const double u = static_cast<double>(i) / 400.;
        const double theta = -0.5 * pi * u;
        const double x = 5. + radius * std::cos(theta);
        const double y = 6. + radius * std::sin(theta);
        const auto actual = curve.evaluate(u);
        maxXyErr = std::max(maxXyErr,
                            std::hypot(actual[0] - x, actual[1] - y));
        maxEErr = std::max(maxEErr, std::abs(actual[3] - 0.3));
    }
    EXPECT_LT(maxXyErr, 1e-4) << "maxXyErr=" << maxXyErr;
    EXPECT_LT(maxEErr, 1e-11) << "maxEErr=" << maxEErr;
}


TEST(TetherBackendTransformedGeometry,
     NativeNurbsTrajectoryStaysOnCertifiedGeometry)
{
    BedMeshGeometryFixture fx;
    const host::Coord startPos{10., 5., 0.2, 0.};
    const host::Coord endPos{5., 10., 0.2, 0.};
    const host::Coord centerPos{5., 5., 0., 0.};
    const auto compiled = fx.bedMesh->compileTransformedArc(
        startPos, endPos, centerPos, MotionArcPlane::XY, false, 1.);
    ASSERT_TRUE(compiled.has_value());

    TetherMotionBackend backend;
    backend.setPrintTimeAnchor(100.);
    backend.setPosition({startPos[0], startPos[1], startPos[2],
                         startPos[3]});
    backend.moveNurbs(*compiled, 600.);
    backend.flush();
    ASSERT_GT(backend.pendingWindows(), 0u);
    const double endPrintTime = backend.plannedPrintTime();
    ASSERT_GT(endPrintTime, 100.);

    double maxRadiusErr = 0.;
    double maxZErr = 0.;
    double maxEErr = 0.;
    for (int i = 0; i <= 300; ++i) {
        const double printTime =
            100. + (endPrintTime - 100.) * i / 300.;
        const auto pos = backend.rawPositionAtPrintTime(printTime);
        maxRadiusErr = std::max(
            maxRadiusErr,
            std::abs(std::hypot(pos[0] - 5., pos[1] - 5.) - 5.));
        maxZErr = std::max(
            maxZErr,
            std::abs(pos[2] -
                     (0.2 + fx.meshPtr->calcZ(pos[0], pos[1]))));
        maxEErr = std::max(maxEErr, std::abs(pos[3]));
    }
    EXPECT_LT(maxRadiusErr, 1e-4) << "maxRadiusErr=" << maxRadiusErr;
    EXPECT_LT(maxZErr, 1e-4) << "maxZErr=" << maxZErr;
    EXPECT_LT(maxEErr, 1e-10) << "maxEErr=" << maxEErr;
}

TEST(TetherBackendTransformedGeometry,
     FadeFactorScalesCompiledMeshOffset)
{
    BedMeshGeometryFixture fx;
    const host::Coord startPos{1., 1., 0.2, 0.};
    const host::Coord endPos{9., 9., 0.2, 0.5};
    const auto line = fx.bedMesh->compileTransformedLine(
        startPos, endPos, 0.5);
    ASSERT_TRUE(line.has_value());
    auto lineCurve = fx.nurbsCurve(*line);
    double maxLineZErr = 0.;
    for (int i = 0; i <= 200; ++i) {
        const double u = static_cast<double>(i) / 200.;
        const double x = 1. + 8. * u;
        const double y = 1. + 8. * u;
        const auto pos = lineCurve.evaluate(u);
        maxLineZErr = std::max(
            maxLineZErr,
            std::abs(pos[2] -
                     (0.2 + 0.5 * fx.meshPtr->calcZ(x, y))));
    }
    EXPECT_LT(maxLineZErr, 2e-11) << "maxLineZErr=" << maxLineZErr;

    const host::Coord arcStart{1., 1., 0.2, 0.};
    const host::Coord arcEnd{5., 5., 0.2, 0.5};
    const auto arc = fx.bedMesh->compileTransformedArc(
        arcStart, arcEnd, {1., 5., 0., 0.}, MotionArcPlane::XY, false,
        0.5);
    ASSERT_TRUE(arc.has_value());
    auto arcCurve = fx.nurbsCurve(*arc);
    constexpr double pi = 3.14159265358979323846;
    double maxArcZErr = 0.;
    for (int i = 0; i <= 200; ++i) {
        const double u = static_cast<double>(i) / 200.;
        const double theta = -0.5 * pi + 0.5 * pi * u;
        const double x = 1. + 4. * std::cos(theta);
        const double y = 5. + 4. * std::sin(theta);
        const auto pos = arcCurve.evaluate(u);
        maxArcZErr = std::max(
            maxArcZErr,
            std::abs(pos[2] -
                     (0.2 + 0.5 * fx.meshPtr->calcZ(x, y))));
    }
    EXPECT_LT(maxArcZErr, 1e-4) << "maxArcZErr=" << maxArcZErr;
}

TEST(TetherBackendTransformedGeometry,
     VaryingFadeFactorRejectsSingleNativeArc)
{
    BedMeshGeometryFixture fx(
        "motion_executor = tether\n", false,
        "fade_start = 1\nfade_end = 3\nfade_target = 0\n");
    const host::Coord startPos{10., 5., 1.5, 0.};
    const host::Coord endPos{5., 10., 1.5, 0.};

    // canMoveArc is a current-move query: the transformed start must be
    // continuous with the physical executor chain. At logical Z=1.5 the
    // fade factor is 0.75; the mesh correction is zero at the (10,5)
    // boundary point used here.
    fx.th->setPosition({10., 5., 1.5, 0.});
    EXPECT_TRUE(fx.bedMesh->canMoveArc(startPos, endPos,
                                       MotionArcPlane::XY));
    const host::Coord fadedEnd{5., 10., 2.5, 0.};
    EXPECT_FALSE(fx.bedMesh->canMoveArc(startPos, fadedEnd,
                                        MotionArcPlane::XY));
    EXPECT_FALSE(fx.bedMesh->canMoveArc(startPos, endPos,
                                        MotionArcPlane::XZ));
}

TEST(TetherBackendTransformedGeometry,
     FadeBoundaryDiscontinuityUsesCompatibilityFallback)
{
    // Upstream fade semantics can make the mesh correction discontinuous
    // when the target-Z fade factor changes at a move boundary. That jump
    // is not representable as one continuous native curve. The transform
    // must fall back to the upstream-compatible splitter instead of
    // throwing the executor's start-continuity error.
    BedMeshGeometryFixture fx(
        "motion_executor = tether\n", false,
        "fade_start = 1\nfade_end = 3\nfade_target = 0\n");
    fx.f.homeAllAxes(*fx.th);
    auto* mq = testMotionQueuing(fx.f);
    ASSERT_NE(mq, nullptr);
    mq->stats(fx.f.reactor.monotonic());

    fx.bedMesh->getPosition();
    ASSERT_NO_THROW(fx.bedMesh->move({1., 1., 1.5, 0.}, 60.));
    fx.th->flushStepGeneration();
    ASSERT_NO_THROW(mq->flushAllStepsSync());
    fx.f.pumpSteps();

    // At the endpoint the fade factor is 0.75 and the mesh correction at
    // (1,1) is 0.04 mm, so physical Z is 1.5 + 0.03.
    const double xyStep = 1. / 80.;
    EXPECT_NEAR(commandedPos(*fx.th, "stepper_x"), 1., 0.75 * xyStep);
    EXPECT_NEAR(commandedPos(*fx.th, "stepper_y"), 1., 0.75 * xyStep);
    EXPECT_NEAR(commandedPos(*fx.th, "stepper_z"), 1.53, 1.5 * xyStep);
    EXPECT_FALSE(fx.f.printer->isShutdown());
}

TEST(TetherBackendTransformedGeometry, DirectLineAndArcExecuteThroughNativeBackend)
{
    BedMeshGeometryFixture fx("motion_executor = tether\n", true);
    ASSERT_NE(fx.ext, nullptr);
    ASSERT_NE(fx.ext->extruderStepper(), nullptr);
    fx.f.homeAllAxes(*fx.th);
    auto* mq = testMotionQueuing(fx.f);
    ASSERT_NE(mq, nullptr);
    mq->stats(fx.f.reactor.monotonic());

    // Origin is on a zero mesh corner, so the first transformed line is
    // continuous with the untransformed homing position. The line carries
    // extrusion; the following quarter-circle arc carries more extrusion.
    fx.bedMesh->getPosition(); // synchronize the transform's logical state
    fx.bedMesh->move({1., 1., 0.2, 0.25}, 60.);
    fx.bedMesh->moveArc(
        {1., 1., 0.2, 0.25}, {1.5, 1.5, 0.2, 0.75},
        {1., 1.5, 0., 0.}, MotionArcPlane::XY, false, 60.);

    fx.th->flushStepGeneration();
    ASSERT_NO_THROW(mq->flushAllStepsSync());
    fx.f.pumpSteps();

    const double expectedZ =
        0.2 + fx.meshPtr->calcZ(1.5, 1.5);
    const double xyStep = 1. / 80.; // rotation 40mm, 16 microsteps, 200 full steps
    EXPECT_NEAR(commandedPos(*fx.th, "stepper_x"), 1.5, 0.75 * xyStep);
    EXPECT_NEAR(commandedPos(*fx.th, "stepper_y"), 1.5, 0.75 * xyStep);
    EXPECT_NEAR(commandedPos(*fx.th, "stepper_z"), expectedZ, 0.75 * xyStep);
    EXPECT_NEAR(fx.ext->extruderStepper()->stepper()->getCommandedPosition(),
                0.75, 0.75 * fx.ext->extruderStepper()->stepper()->getStepDist());
    EXPECT_FALSE(fx.f.printer->isShutdown());
}

TEST(TetherBackendTransformedGeometry,
     DirectLineAndArcWithoutExtrusionExecuteThroughNativeBackend)
{
    // Transform on × line/arc × extrusion off. E remains exactly constant,
    // so the native curve must be accepted even when no extruder object is
    // present in the printer config.
    BedMeshGeometryFixture fx("motion_executor = tether\n", false);
    fx.f.homeAllAxes(*fx.th);
    auto* mq = testMotionQueuing(fx.f);
    ASSERT_NE(mq, nullptr);
    mq->stats(fx.f.reactor.monotonic());

    fx.bedMesh->getPosition();
    fx.bedMesh->move({1., 1., 0.2, 0.}, 60.);
    fx.bedMesh->moveArc(
        {1., 1., 0.2, 0.}, {1.5, 1.5, 0.2, 0.},
        {1., 1.5, 0., 0.}, MotionArcPlane::XY, false, 60.);

    fx.th->flushStepGeneration();
    ASSERT_NO_THROW(mq->flushAllStepsSync());
    fx.f.pumpSteps();

    const double expectedZ = 0.2 + fx.meshPtr->calcZ(1.5, 1.5);
    const double xyStep = 1. / 80.;
    EXPECT_NEAR(commandedPos(*fx.th, "stepper_x"), 1.5, 0.75 * xyStep);
    EXPECT_NEAR(commandedPos(*fx.th, "stepper_y"), 1.5, 0.75 * xyStep);
    EXPECT_NEAR(commandedPos(*fx.th, "stepper_z"), expectedZ,
                0.75 * xyStep);
    EXPECT_FALSE(fx.f.printer->isShutdown());
}

TEST(TetherBackendTransformedGeometry,
     UntransformedLineAndArcWithExtrusionExecuteThroughNativeBackend)
{
    // Transform off × line/arc × extrusion on: the same backend execution
    // matrix leg without a move transform, using the native rational arc.
    TbFixture f(cartesianConfig("motion_executor = tether\n") +
                paExtruderSection());
    auto th = f.makeToolHead();
    PrinterExtruder* ext = addTestExtruder(f);
    ASSERT_NE(ext, nullptr);
    ASSERT_NE(ext->extruderStepper(), nullptr);
    ext->extruderStepper()->handleConnect();
    f.homeAllAxes(*th);
    auto* mq = testMotionQueuing(f);
    ASSERT_NE(mq, nullptr);
    mq->stats(f.reactor.monotonic());

    th->move({1., 1., 0.2, 0.25}, 60.);
    th->moveArc({1.5, 1.5, 0.2, 0.75}, {1., 1.5, 0., 0.},
                MotionArcPlane::XY, false, 60.);

    th->flushStepGeneration();
    ASSERT_NO_THROW(mq->flushAllStepsSync());
    f.pumpSteps();

    const double xyStep = 1. / 80.;
    EXPECT_NEAR(commandedPos(*th, "stepper_x"), 1.5, 0.75 * xyStep);
    EXPECT_NEAR(commandedPos(*th, "stepper_y"), 1.5, 0.75 * xyStep);
    EXPECT_NEAR(commandedPos(*th, "stepper_z"), 0.2, 0.75 * xyStep);
    EXPECT_NEAR(ext->extruderStepper()->stepper()->getCommandedPosition(),
                0.75,
                0.75 * ext->extruderStepper()->stepper()->getStepDist());
    EXPECT_FALSE(f.printer->isShutdown());
}

TEST(TetherBackendTransformedGeometry,
     UntransformedLineAndArcWithoutExtrusionExecuteThroughNativeBackend)
{
    // Transform off × line/arc × extrusion off.
    TbFixture f(cartesianConfig("motion_executor = tether\n"));
    auto th = f.makeToolHead();
    f.homeAllAxes(*th);
    auto* mq = testMotionQueuing(f);
    ASSERT_NE(mq, nullptr);
    mq->stats(f.reactor.monotonic());

    th->move({1., 1., 0.2, 0.}, 60.);
    th->moveArc({1.5, 1.5, 0.2, 0.}, {1., 1.5, 0., 0.},
                MotionArcPlane::XY, false, 60.);

    th->flushStepGeneration();
    ASSERT_NO_THROW(mq->flushAllStepsSync());
    f.pumpSteps();

    const double xyStep = 1. / 80.;
    EXPECT_NEAR(commandedPos(*th, "stepper_x"), 1.5, 0.75 * xyStep);
    EXPECT_NEAR(commandedPos(*th, "stepper_y"), 1.5, 0.75 * xyStep);
    EXPECT_NEAR(commandedPos(*th, "stepper_z"), 0.2, 0.75 * xyStep);
    EXPECT_FALSE(f.printer->isShutdown());
}

TEST(TetherBackendTransformedGeometry, GcodeArcUsesNativeTransformedPath)
{
    BedMeshGeometryFixture fx("motion_executor = tether\n", true);
    ASSERT_NE(fx.ext, nullptr);
    ASSERT_NE(fx.ext->extruderStepper(), nullptr);
    fx.f.homeAllAxes(*fx.th);
    auto* mq = testMotionQueuing(fx.f);
    ASSERT_NE(mq, nullptr);
    mq->stats(fx.f.reactor.monotonic());
    auto* dispatch = dynamic_cast<GcodeDispatch*>(
        fx.f.printer->lookupObject("gcode", nullptr).get());
    ASSERT_NE(dispatch, nullptr);
    fx.f.printer->sendEvent("klippy:ready");

    ASSERT_NO_THROW(dispatch->processCommands(
        {"G1 X1 Y1 Z0.2 E0.25 F600"}, false));
    ASSERT_TRUE(fx.gcodeMove->moveTransform() != nullptr);
    ASSERT_TRUE(fx.gcodeMove->moveTransform()->canMoveArc(
        fx.gcodeMove->lastPosition(), {1.5, 1.5, 0.2, 0.75},
        MotionArcPlane::XY));
    ASSERT_NO_THROW(dispatch->processCommands(
        {"G3 X1.5 Y1.5 I0 J0.5 E0.75 F600"}, false));

    fx.th->flushStepGeneration();
    ASSERT_NO_THROW(mq->flushAllStepsSync());
    fx.f.pumpSteps();

    const double expectedZ =
        0.2 + fx.meshPtr->calcZ(1.5, 1.5);
    const double xyStep = 1. / 80.;
    EXPECT_NEAR(commandedPos(*fx.th, "stepper_x"), 1.5, 0.75 * xyStep);
    EXPECT_NEAR(commandedPos(*fx.th, "stepper_y"), 1.5, 0.75 * xyStep);
    EXPECT_NEAR(commandedPos(*fx.th, "stepper_z"), expectedZ, 0.75 * xyStep);
    EXPECT_NEAR(fx.ext->extruderStepper()->stepper()->getCommandedPosition(),
                0.75, 0.75 * fx.ext->extruderStepper()->stepper()->getStepDist());
    EXPECT_FALSE(fx.f.printer->isShutdown());
}


namespace {

/// Probe result for the #76 mesh-crossing corner contract tests: planned
/// duration of a single compiled curve plus the minimum interior speed
/// (endpoints excluded — both modes are at rest there).
struct CornerContractProbe {
    double duration = 0.;
    double minInteriorSpeed = 0.;
};

/// Execute one compiled NURBS curve on a fresh direct backend and measure
/// the continuous planned speed profile. The toolhead print-time raster is
/// too coarse for differential timing; rawPositionAtPrintTime reproduces
/// the exact piecewise polynomial the stepper output is quantized from.
CornerContractProbe probeCornerContract(
    const motion::MotionNurbsCurveData& curve,
    const std::array<double, 4>& physicalStart,
    bool junctionMode)
{
    TetherMotionBackend backend;
    if (junctionMode)
        backend.setCornerVelocityConfig(
            MotionPlanner::CornerVelocityMode::JunctionDeviation,
            0.02, 0.);
    backend.setPrintTimeAnchor(100.);
    backend.setPosition({physicalStart[0], physicalStart[1],
                         physicalStart[2], physicalStart[3]});
    backend.moveNurbs(curve, 6000.);
    backend.flush();
    const double dur = backend.plannedPrintTime() - 100.;
    CornerContractProbe result;
    result.duration = dur;
    result.minInteriorSpeed = 1e9;
    const int n = 600;
    for (int i = 1; i < n - 2; ++i) {
        const double ta = 100. + dur * i / n;
        const double tn = 100. + dur * (i + 1) / n;
        if (ta - 100. < 0.05 || 100. + dur - tn < 0.05)
            continue;
        const auto xa = backend.rawPositionAtPrintTime(ta);
        const auto xb = backend.rawPositionAtPrintTime(tn);
        double d = 0.;
        for (int k = 0; k < 3; ++k)
            d += (xb[k] - xa[k]) * (xb[k] - xa[k]);
        result.minInteriorSpeed =
            std::min(result.minInteriorSpeed, std::sqrt(d) / (tn - ta));
    }
    return result;
}

BedMeshGeometryFixture* cornerContractMeshFixture(
    BedMeshGeometryFixture& fx, double bump, ZMesh*& meshRawOut)
{
    MeshParams params;
    params.minX = 0.;
    params.maxX = 10.;
    params.minY = 0.;
    params.maxY = 10.;
    params.xCount = 3;
    params.yCount = 3;
    params.meshXPPs = 0;
    params.meshYPPs = 0;
    params.algo = "direct";
    auto mesh = std::make_unique<ZMesh>(params, "default");
    mesh->buildMesh({{0., 0., 0.},
                     {0., bump, 0.},
                     {0., 0., 0.}});
    meshRawOut = mesh.get();
    fx.bedMesh->setMesh(std::move(mesh));
    return &fx;
}

} // namespace

TEST(TetherBackendTransformedGeometry, MeshCrossingCornerContractEndToEnd)
{
    // Issue #76 end-to-end for lines: the bilinear bed mesh is genuinely
    // tangent-discontinuous at cell boundaries, so exact transformed
    // geometry has hard corners there. A gentle 0.02 mm center bump makes
    // every interior grid-line crossing a real micro corner while keeping
    // z-axis limits irrelevant. exact_stop must brake those corners to
    // rest; junction_deviation (0.02 mm) passes the micro-corners at
    // essentially unrestricted speed. A flat mesh has no discontinuity at
    // all and must cost the same in both modes.
    BedMeshGeometryFixture fx;
    ZMesh* meshRaw = nullptr;

    const auto runLine = [&](double bump, bool junctionMode) {
        cornerContractMeshFixture(fx, bump, meshRaw);
        const host::Coord a{1., 1., 0.2, 0.};
        const host::Coord b{9., 8., 0.2, 0.};
        const auto compiled =
            fx.bedMesh->compileTransformedLine(a, b, 1.);
        EXPECT_TRUE(compiled.has_value());
        if (!compiled)
            return CornerContractProbe{};
        return probeCornerContract(
            *compiled,
            {a[0], a[1], a[2] + meshRaw->calcZ(a[0], a[1]), a[3]},
            junctionMode);
    };

    const CornerContractProbe exactBumpy = runLine(0.02, false);
    const CornerContractProbe junctionBumpy = runLine(0.02, true);
    const CornerContractProbe exactFlat = runLine(0.0, false);
    const CornerContractProbe junctionFlat = runLine(0.0, true);

    // Bumpy mesh: exact_stop brakes at the interior crossings (visible as
    // near-zero interior speed) and takes substantially longer.
    EXPECT_GT(exactBumpy.duration, junctionBumpy.duration * 1.1)
        << "exact=" << exactBumpy.duration
        << " junction=" << junctionBumpy.duration;
    // junction deviation brakes the corners to the formula-limited speed
    // but never stops: the interior minimum stays strictly positive while
    // exact_stop reaches rest. (Upstream Klipper semantics: at 0.02 mm
    // junction deviation these small-but-real slope breaks still limit
    // corner speed well below cruise — the contract difference is
    // stop-vs-pass, visible in both the speed floor and the duration.)
    EXPECT_LT(exactBumpy.minInteriorSpeed, 0.05)
        << "exact minInteriorSpeed=" << exactBumpy.minInteriorSpeed;
    EXPECT_GT(junctionBumpy.minInteriorSpeed, 0.1)
        << "junction minInteriorSpeed=" << junctionBumpy.minInteriorSpeed;
    EXPECT_GT(junctionBumpy.minInteriorSpeed,
              3. * exactBumpy.minInteriorSpeed)
        << "exact=" << exactBumpy.minInteriorSpeed
        << " junction=" << junctionBumpy.minInteriorSpeed;
    // Flat mesh: no corners exist, both modes must agree.
    EXPECT_NEAR(exactFlat.duration, junctionFlat.duration,
                0.02 * exactFlat.duration)
        << "exactFlat=" << exactFlat.duration
        << " junctionFlat=" << junctionFlat.duration;
    // The penalty is a mesh effect, not a mode effect: exact_stop on flat
    // mesh is fast.
    EXPECT_LT(exactFlat.duration, exactBumpy.duration)
        << "exactFlat=" << exactFlat.duration
        << " exactBumpy=" << exactBumpy.duration;
}

TEST(TetherBackendTransformedGeometry, MeshCrossingArcCornerContractEndToEnd)
{
    // Arc companion to MeshCrossingCornerContractEndToEnd. The semicircle
    // crosses the y=5 grid line twice and the x=5 grid line once; the
    // gentle bump makes every crossing a genuine micro hard corner
    // (compiled-curve knot inspection: sin half-angles 1.2e-3..2.8e-3).
    BedMeshGeometryFixture fx;
    ZMesh* meshRaw = nullptr;

    const auto runArc = [&](double bump, bool junctionMode) {
        cornerContractMeshFixture(fx, bump, meshRaw);
        const host::Coord a{1., 2.5, 0.2, 0.};
        const host::Coord b{9., 2.5, 0.2, 0.};
        const host::Coord center{5., 2.5, 0., 0.};
        const auto compiled = fx.bedMesh->compileTransformedArc(
            a, b, center, motion::MotionArcPlane::XY, true, 1.);
        EXPECT_TRUE(compiled.has_value());
        if (!compiled)
            return CornerContractProbe{};
        return probeCornerContract(
            *compiled,
            {a[0], a[1], a[2] + meshRaw->calcZ(a[0], a[1]), a[3]},
            junctionMode);
    };

    const CornerContractProbe exactBumpy = runArc(0.02, false);
    const CornerContractProbe junctionBumpy = runArc(0.02, true);
    const CornerContractProbe exactFlat = runArc(0.0, false);
    const CornerContractProbe junctionFlat = runArc(0.0, true);

    EXPECT_LT(exactBumpy.minInteriorSpeed, 0.05)
        << "exact minInteriorSpeed=" << exactBumpy.minInteriorSpeed;
    EXPECT_GT(exactBumpy.duration, junctionBumpy.duration * 1.1)
        << "exact=" << exactBumpy.duration
        << " junction=" << junctionBumpy.duration;
    // junction deviation brakes but never stops (see the line variant for
    // the upstream-semantics rationale).
    EXPECT_GT(junctionBumpy.minInteriorSpeed, 0.1)
        << "junction minInteriorSpeed=" << junctionBumpy.minInteriorSpeed;
    EXPECT_GT(junctionBumpy.minInteriorSpeed,
              3. * exactBumpy.minInteriorSpeed)
        << "exact=" << exactBumpy.minInteriorSpeed
        << " junction=" << junctionBumpy.minInteriorSpeed;
    EXPECT_NEAR(exactFlat.duration, junctionFlat.duration,
                0.02 * exactFlat.duration)
        << "exactFlat=" << exactFlat.duration
        << " junctionFlat=" << junctionFlat.duration;
}

TEST(TetherBackendTransformedGeometry, TrapqBackendKeepsCompatibilityFallback)
{
    // Without motion_executor=tether the transform must remain on the
    // upstream MoveSplitter compatibility path rather than failing.
    BedMeshGeometryFixture fx("", false);
    fx.f.homeAllAxes(*fx.th);
    fx.bedMesh->getPosition();
    ASSERT_NO_THROW(fx.bedMesh->move({1., 1., 0.2, 0.}, 60.));
    EXPECT_FALSE(fx.bedMesh->canMoveArc(
        {1., 1., 0.2, 0.}, {1.5, 1.5, 0.2, 0.},
        MotionArcPlane::XY));
}

