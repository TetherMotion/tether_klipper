// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_toolhead.cpp
 * @brief Tests for KLIPPY-032 — klippy/toolhead.py ToolHead core: the
 *        DummyExtruder extra axis, extra-axis management, pause/priming
 *        state machine, stats/check_busy, drip_move, and the
 *        ToolHeadCommandHelper G-code commands (G4/M400/
 *        SET_VELOCITY_LIMIT/M204).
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
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuClockSync.hpp"
#include "tether/klipper/host/MotionSupport.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/host/Webhooks.hpp"
#include "tether/klipper/motion/MotionQueuing.hpp"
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

std::string cartesianConfig()
{
    return std::string(
               "[mcu]\nserial = /tmp/klipper_th_test\n\n"
               "[printer]\n"
               "kinematics = cartesian\n"
               "max_velocity = 100\n"
               "max_accel = 1000\n"
               "max_z_velocity = 10\n"
               "max_z_accel = 100\n") +
           stepperSection('x', 0) + stepperSection('y', 2) +
           stepperSection('z', 4);
}

struct ThFixture {
    explicit ThFixture(const std::string& config = cartesianConfig())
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

    ConfigWrapper rootSection()
    {
        return ConfigWrapper(printer.get(), &fileconfig_, tracking_,
                             "printer");
    }

    ConfigWrapper section(const std::string& name)
    {
        return ConfigWrapper(printer.get(), &fileconfig_, tracking_,
                             name);
    }

    std::shared_ptr<ToolHead> makeToolHead()
    {
        ConfigWrapper cfg = section("printer");
        auto th = std::make_shared<ToolHead>(cfg);
        printer->addObject("toolhead", th);
        return th;
    }

    /// Home all axes through the public toolhead path.
    void homeAllAxes(ToolHead& th)
    {
        th.setPosition({0., 0., 0., 0.}, "xyz");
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

/// Minimal ExtraAxisHandler for set/add/remove tests.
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

StatusValue* statusField(StatusMap& st, const char* key)
{
    auto it = st.items.find(key);
    return it == st.items.end() ? nullptr : &it->second;
}

} // namespace

// ---------------------------------------------------------------------------
// DummyExtruder / extra axes
// ---------------------------------------------------------------------------

TEST(ToolHeadExtraAxes, DummyExtruderInstalledByDefault)
{
    ThFixture f;
    auto th = f.makeToolHead();

    ASSERT_EQ(th->extraAxes().size(), 1u);
    EXPECT_EQ(th->extraAxes()[0]->getName(), "");

    auto axes = th->getExtraAxes();
    ASSERT_EQ(axes.size(), 4u);
    EXPECT_EQ(axes[0], nullptr);
    EXPECT_EQ(axes[1], nullptr);
    EXPECT_EQ(axes[2], nullptr);
    EXPECT_EQ(axes[3], th->extraAxes()[0]);

    auto st = th->getStatus(f.reactor.monotonic());
    auto* extruder = statusField(st, "extruder");
    ASSERT_NE(extruder, nullptr);
    EXPECT_EQ(std::get<std::string>(extruder->data), "");
    auto* pos = statusField(st, "position");
    ASSERT_NE(pos, nullptr);
    const auto* posList =
        std::get_if<std::unique_ptr<StatusList>>(&pos->data);
    ASSERT_NE(posList, nullptr);
    EXPECT_EQ((*posList)->items.size(), 4u);
    auto* extraAxes = statusField(st, "extra_axes");
    ASSERT_NE(extraAxes, nullptr);
    const auto* extraMap =
        std::get_if<std::unique_ptr<StatusMap>>(&extraAxes->data);
    ASSERT_NE(extraMap, nullptr);
    EXPECT_TRUE((*extraMap)->items.empty());
}

TEST(ToolHeadExtraAxes, ExtrudeMoveWithoutExtruderFails)
{
    ThFixture f;
    auto th = f.makeToolHead();
    f.homeAllAxes(*th);

    // Pure E move -> DummyExtruder.check_move -> move_error.
    EXPECT_THROW(th->move({0., 0., 0., 1.}, 10.), CommandError);
}

TEST(ToolHeadExtraAxes, SetExtruderTracksNameAndPosition)
{
    ThFixture f;
    auto th = f.makeToolHead();
    f.homeAllAxes(*th);

    FakeExtraAxis fake("extruder");
    th->setExtruder(&fake, 42.5);
    EXPECT_EQ(th->getExtruder(), &fake);
    EXPECT_EQ(th->extraAxes()[0], &fake);
    EXPECT_DOUBLE_EQ(th->getPosition()[3], 42.5);

    auto st = th->getStatus(f.reactor.monotonic());
    auto* extruder = statusField(st, "extruder");
    ASSERT_NE(extruder, nullptr);
    EXPECT_EQ(std::get<std::string>(extruder->data), "extruder");
    auto* extraAxes = statusField(st, "extra_axes");
    ASSERT_NE(extraAxes, nullptr);
    const auto* extraMap =
        std::get_if<std::unique_ptr<StatusMap>>(&extraAxes->data);
    ASSERT_NE(extraMap, nullptr);
    EXPECT_EQ(std::get<int64_t>((*extraMap)->items.at("extruder").data),
              3);

    // E move now reaches the fake's check_move (no-op) and queues.
    EXPECT_NO_THROW(th->move({0., 0., 0., 43.5}, 10.));
}

TEST(ToolHeadExtraAxes, AddAndRemoveExtraAxis)
{
    ThFixture f;
    auto th = f.makeToolHead();
    f.homeAllAxes(*th);

    FakeExtraAxis aux("aux");
    th->addExtraAxis(&aux, 7.5);
    EXPECT_EQ(th->extraAxes().size(), 2u);
    EXPECT_EQ(th->getPosition().size(), 5u);
    EXPECT_DOUBLE_EQ(th->getPosition()[4], 7.5);
    auto axes = th->getExtraAxes();
    // [None, None, None] + extra_axes = 3 + (DummyExtruder + aux)
    EXPECT_EQ(axes.size(), 5u);
    EXPECT_EQ(axes[4], &aux);

    auto st = th->getStatus(f.reactor.monotonic());
    auto* extraAxes = statusField(st, "extra_axes");
    ASSERT_NE(extraAxes, nullptr);
    const auto* extraMap =
        std::get_if<std::unique_ptr<StatusMap>>(&extraAxes->data);
    ASSERT_NE(extraMap, nullptr);
    EXPECT_EQ(std::get<int64_t>((*extraMap)->items.at("aux").data), 4);

    th->removeExtraAxis(&aux);
    EXPECT_EQ(th->extraAxes().size(), 1u);
    EXPECT_EQ(th->getPosition().size(), 4u);

    // Removing an unknown axis is a no-op.
    EXPECT_NO_THROW(th->removeExtraAxis(&aux));
}

// ---------------------------------------------------------------------------
// Pause / priming state machine
// ---------------------------------------------------------------------------

TEST(ToolHeadPause, StartsInNeedPrimeState)
{
    ThFixture f;
    auto th = f.makeToolHead();
    EXPECT_EQ(th->specialQueuingState(), "NeedPrime");
    EXPECT_EQ(th->needCheckPause(), -1.);
}

TEST(ToolHeadPause, SmallMoveTransitionsThroughPriming)
{
    ThFixture f;
    auto th = f.makeToolHead();
    f.homeAllAxes(*th);

    // Small move stays in the lookahead queue; _check_pause moves the
    // state to "Priming" and arms the priming timer.
    th->move({1., 0., 0., 0.}, 50.);
    EXPECT_EQ(th->specialQueuingState(), "Priming");

    // Priming timer fires ~0.1s later: lookahead flushes into the
    // trapq and the state returns to "NeedPrime".
    f.reactor.pause(f.reactor.monotonic() + 0.2);
    EXPECT_EQ(th->specialQueuingState(), "NeedPrime");
    EXPECT_GT(th->printTime(), 0.);
}

TEST(ToolHeadPause, RunoutStallIsCountedOnNextMove)
{
    ThFixture f;
    auto th = f.makeToolHead();
    f.homeAllAxes(*th);

    // Prime + flush a small move (records check_stall_time on runout).
    th->move({1., 0., 0., 0.}, 50.);
    f.reactor.pause(f.reactor.monotonic() + 0.2);
    EXPECT_EQ(th->specialQueuingState(), "NeedPrime");
    EXPECT_EQ(th->printStall(), 0);

    // The next move finds est_print_time behind the recorded runout
    // print time -> input stall is counted.
    th->move({2., 0., 0., 0.}, 50.);
    EXPECT_EQ(th->printStall(), 1);
}

TEST(ToolHeadPause, DeepBufferPausesUntilQueueDrains)
{
    ThFixture f;
    auto th = f.makeToolHead();
    f.homeAllAxes(*th);

    // Two 1s moves overflow the lookahead buffer; the lazy flush emits
    // the first move, transitioning the queuing state to main ("") and
    // pushing print_time ~1.25s ahead of the MCU estimate.  _check_pause
    // then suspends until the estimate catches up within
    // BUFFER_TIME_HIGH.
    th->move({50., 0., 0., 0.}, 50.);
    th->move({100., 0., 0., 0.}, 50.);
    EXPECT_EQ(th->specialQueuingState(), "");
    EXPECT_TRUE(th->checkPauseActive());

    // Let reactor time advance well past the queued move duration.
    f.reactor.pause(f.reactor.monotonic() + 5.);
    EXPECT_FALSE(th->checkPauseActive());
    // The step-flush runout (or an explicit flush) returned the queuing
    // state to "NeedPrime".
    th->dwell(0.);
    EXPECT_EQ(th->specialQueuingState(), "NeedPrime");
}

// ---------------------------------------------------------------------------
// stats / check_busy
// ---------------------------------------------------------------------------

TEST(ToolHeadMisc, StatsAndCheckBusy)
{
    ThFixture f;
    auto th = f.makeToolHead();
    f.homeAllAxes(*th);

    const double now = f.reactor.monotonic();
    auto [active, msg] = th->stats(now);
    EXPECT_TRUE(active);
    EXPECT_NE(msg.find("print_time="), std::string::npos);
    EXPECT_NE(msg.find("buffer_time="), std::string::npos);
    EXPECT_NE(msg.find("print_stall="), std::string::npos);

    auto [pt, est, empty] = th->checkBusy(now);
    EXPECT_DOUBLE_EQ(pt, th->printTime());
    EXPECT_DOUBLE_EQ(est, f.sync_->estimatedPrintTime(now));
    EXPECT_TRUE(empty);
}

// ---------------------------------------------------------------------------
// drip_move
// ---------------------------------------------------------------------------

TEST(ToolHeadDrip, DripMoveQueuesTrapqAndCompletes)
{
    ThFixture f;
    auto th = f.makeToolHead();
    f.homeAllAxes(*th);

    DripCompletion completion(f.reactor);
    auto task = th->dripMove({10., 0., 30., 0.}, 20., completion);

    // The synchronous prefix ran; the task is suspended inside
    // motion_queuing.drip_update_time awaiting the completion signal.
    EXPECT_FALSE(task.done());
    EXPECT_DOUBLE_EQ(th->getPosition()[0], 10.);

    completion.complete();
    f.reactor.pause(f.reactor.monotonic() + 1.0);
    EXPECT_TRUE(task.done());
}

// ---------------------------------------------------------------------------
// ToolHeadCommandHelper G-code commands
// ---------------------------------------------------------------------------

TEST(ToolHeadCommands, SetVelocityLimitAndM204)
{
    ThFixture f;
    ConfigWrapper root = f.rootSection();
    addPrinterObjectsToolhead(root);
    auto th = std::dynamic_pointer_cast<ToolHead>(
        f.printer->lookupObject("toolhead", nullptr));
    ASSERT_NE(th, nullptr);
    f.homeAllAxes(*th);

    auto* gcode = dynamic_cast<GcodeDispatch*>(
        f.printer->lookupObject("gcode", nullptr).get());
    ASSERT_NE(gcode, nullptr);
    // ToolHeadCommandHelper commands dispatch only after klippy:ready
    // (upstream registers them without when_not_ready).
    f.printer->sendEvent("klippy:ready");

    gcode->processCommands({"SET_VELOCITY_LIMIT VELOCITY=50 ACCEL=500"},
                           false);
    auto [mv, ma] = th->getMaxVelocity();
    EXPECT_DOUBLE_EQ(mv, 50.);
    EXPECT_DOUBLE_EQ(ma, 500.);

    gcode->processCommands({"M204 S250"}, false);
    EXPECT_DOUBLE_EQ(std::get<1>(th->getMaxVelocity()), 250.);

    // M204 without S uses min(P, T).
    gcode->processCommands({"M204 P100 T50"}, false);
    EXPECT_DOUBLE_EQ(std::get<1>(th->getMaxVelocity()), 50.);

    // M204 with neither S nor both P/T responds with an error message
    // but does not throw.
    EXPECT_NO_THROW(gcode->processCommands({"M204 P100"}, false));
}

TEST(ToolHeadCommands, G4DwellAdvancesPrintTime)
{
    ThFixture f;
    ConfigWrapper root = f.rootSection();
    addPrinterObjectsToolhead(root);
    auto th = std::dynamic_pointer_cast<ToolHead>(
        f.printer->lookupObject("toolhead", nullptr));
    ASSERT_NE(th, nullptr);
    f.homeAllAxes(*th);

    const double before = th->printTime();
    auto* gcode = dynamic_cast<GcodeDispatch*>(
        f.printer->lookupObject("gcode", nullptr).get());
    ASSERT_NE(gcode, nullptr);
    f.printer->sendEvent("klippy:ready");
    gcode->processCommands({"G4 P100"}, false); // 100 ms -> 0.1 s
    EXPECT_GT(th->printTime(), before);
}

TEST(ToolHeadCommands, M400BlocksCommandStreamUntilMovesFinish)
{
    // Upstream cmd_M400 blocks the g-code thread inside wait_moves;
    // master registers M400 as an async command so the stream stalls
    // until the MCU move queue catches up with print_time.
    ThFixture f;
    ConfigWrapper root = f.rootSection();
    addPrinterObjectsToolhead(root);
    auto th = std::dynamic_pointer_cast<ToolHead>(
        f.printer->lookupObject("toolhead", nullptr));
    ASSERT_NE(th, nullptr);
    f.homeAllAxes(*th);
    f.printer->sendEvent("klippy:ready");
    auto* gcode = dynamic_cast<GcodeDispatch*>(
        f.printer->lookupObject("gcode", nullptr).get());
    ASSERT_NE(gcode, nullptr);
    std::string out;
    gcode->registerOutputHandler(
        [&](const std::string& msg) { out += msg; });

    // G4 advances print_time by 0.3s; the trailing ECHO must not run
    // (or ack) until the wait completes.
    auto done = gcode->processCommands(
        {"G4 P300", "M400", "ECHO after=m400"});
    EXPECT_FALSE(done.test());
    EXPECT_EQ(out.find("after=m400"), std::string::npos);

    f.reactor.pause(f.reactor.monotonic() + 1.0);
    EXPECT_TRUE(done.test());
    EXPECT_NE(out.find("after=m400"), std::string::npos);
}
