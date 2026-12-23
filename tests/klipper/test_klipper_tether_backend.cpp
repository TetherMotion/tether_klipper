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

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/config/StandardCommands.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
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
#include "tether/klipper/motion/TetherMotionBackend.hpp"
#include "tether/klipper/transport/LoopbackTransport.hpp"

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
    f.pumpSteps();

    EXPECT_NEAR(commandedPos(*th, "stepper_x"), 20., 1e-6);
    EXPECT_NEAR(commandedPos(*th, "stepper_y"), 10., 1e-6);
    EXPECT_NEAR(commandedPos(*th, "stepper_z"), 5., 1e-6);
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

    // Motion continues normally after a wipe (post-homing moves).
    backend.move({20., 0., 0., 0.}, 3000.);
    backend.flush();
    EXPECT_GT(backend.pendingWindows(), 0u);
}
