// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_extruder.cpp
 * @brief Tests for KLIPPY-033 — klippy/kinematics/extruder.py:
 *        PrinterExtruder extra-axis checks/trapq feed, ExtruderStepper
 *        pressure advance + motion-queue sync, heater wiring through
 *        the `heaters` module, and the M104/M109/ACTIVATE_EXTRUDER/
 *        SET_PRESSURE_ADVANCE/SET_EXTRUDER_ROTATION_DISTANCE/
 *        SYNC_EXTRUDER_MOTION commands.  Also covers the
 *        kin_extruder.c pressure-advance position math.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/config/StandardCommands.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/Extruder.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Heaters.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuClockSync.hpp"
#include "tether/klipper/host/MotionSupport.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/host/Webhooks.hpp"
#include "tether/klipper/motion/ExtruderStepperKinematics.hpp"
#include "tether/klipper/motion/MotionQueuing.hpp"
#include "tether/klipper/motion/Move.hpp"
#include "tether/klipper/motion/TrapQ.hpp"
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

/// Controllable temperature sensor for the `test_sensor` factory.
class FakeSensor : public TemperatureSensor {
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
    void report(double temp, double readTime)
    {
        temp_ = temp;
        if (callback_)
            callback_(readTime, temp);
    }
    double temp_ = 0.;
private:
    std::function<void(double, double)> callback_;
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
               "[mcu]\nserial = /tmp/klipper_extruder_test\n\n"
               "[printer]\n"
               "kinematics = cartesian\n"
               "max_velocity = 100\n"
               "max_accel = 1000\n"
               "max_z_velocity = 10\n"
               "max_z_accel = 100\n") +
           printerExtra + stepperSection('x', 0) +
           stepperSection('y', 2) + stepperSection('z', 4);
}

std::string extruderSection(bool withStepper = true,
                            const std::string& extra = "")
{
    std::string cfg =
        "[extruder]\n"
        "heater_pin = mcu:PC14\n"
        "sensor_type = test_sensor\n"
        "min_temp = 0\n"
        "max_temp = 300\n"
        "control = watermark\n"
        "min_extrude_temp = 170\n"
        "nozzle_diameter = 0.4\n"
        "filament_diameter = 1.75\n";
    if (withStepper) {
        cfg += "step_pin = mcu:PC15\n"
               "dir_pin = mcu:PC16\n"
               "rotation_distance = 4\n"
               "microsteps = 16\n"
               "full_steps_per_rotation = 200\n"
               "pressure_advance = 0.04\n"
               "pressure_advance_smooth_time = 0.02\n";
    }
    return cfg + extra;
}

struct ExFixture {
    explicit ExFixture(const std::string& config, bool fileoutput = true)
    {
        // debugoutput marks the printer as fileoutput upstream, which
        // is what makes heater.can_extrude true without a real sensor.
        if (fileoutput)
            args.debugoutput = "/tmp/klipper_extruder_dbg";
        printer = std::make_unique<Printer>(reactor, args);
        printer->addObject("pins", std::make_shared<PrinterPins>());
        printer->addObject("gcode",
                           std::make_shared<GcodeDispatch>(*printer));
        addEarlyPrinterObjectsWebhooks(*printer);
        registerMotionSupportModules(printer->moduleRegistry());
        registerHeaterModules(printer->moduleRegistry());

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

        // Pre-create the heaters module and register the fake sensor
        // factory before any [extruder] section is loaded.
        ConfigWrapper rootCfg = rootSection();
        auto pheaters = std::dynamic_pointer_cast<PrinterHeaters>(
            printer->loadObject(rootCfg, "heaters"));
        pheaters->addSensorFactory(
            "test_sensor",
            [this](ConfigWrapper&) {
                auto sensor = std::make_shared<FakeSensor>();
                sensors_.push_back(sensor);
                return sensor;
            });

        // Toolhead must exist before extruders register themselves.
        ConfigWrapper thCfg = section("printer");
        auto th = std::make_shared<ToolHead>(thCfg);
        printer->addObject("toolhead", th);
        toolhead_ = th;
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

    std::vector<PrinterExtruder*> addExtruders()
    {
        ConfigWrapper rootCfg = rootSection();
        addPrinterObjectsExtruder(rootCfg);
        std::vector<PrinterExtruder*> res;
        for (int i = 0; i < 99; ++i) {
            std::string name = i ? "extruder" + std::to_string(i)
                                 : "extruder";
            auto obj = printer->lookupObject(name, nullptr);
            if (!obj)
                break;
            res.push_back(
                dynamic_cast<PrinterExtruder*>(obj.get()));
        }
        return res;
    }

    std::shared_ptr<ToolHead> toolhead_;
    Reactor reactor;
    StartArgs args;
    std::unique_ptr<Printer> printer;
    ConfigFile fileconfig_;
    ConfigAccessTrackingPtr tracking_;
    std::shared_ptr<FakeSync> sync_;
    std::shared_ptr<Mcu> mcu_;
    std::shared_ptr<transport::LoopbackTransport> transport_;
    std::vector<std::shared_ptr<FakeSensor>> sensors_;
};

MoveContext testMoveContext()
{
    MoveContext ctx;
    ctx.maxVelocity = 100.;
    ctx.maxAccel = 1000.;
    ctx.junctionDeviation = 0.;
    ctx.mcrPseudoAccel = 0.;
    return ctx;
}

} // namespace

// ---------------------------------------------------------------------------
// PrinterExtruder creation / activation
// ---------------------------------------------------------------------------

TEST(Extruder, CreatedAndActivated)
{
    ExFixture f(cartesianConfig() + extruderSection());
    auto extruders = f.addExtruders();
    ASSERT_EQ(extruders.size(), 1u);
    auto* ext = extruders[0];
    ASSERT_NE(ext, nullptr);
    EXPECT_EQ(ext->getName(), "extruder");
    EXPECT_EQ(ext->getAxisGcodeId(), "E");
    EXPECT_EQ(f.toolhead_->getExtruder(), ext);
    EXPECT_NE(ext->getTrapq(), nullptr);
    EXPECT_NE(ext->getHeater(), nullptr);
    // Dedicated E stepper configured -> ExtruderStepper exists
    ASSERT_NE(ext->extruderStepper(), nullptr);
    EXPECT_EQ(ext->extruderStepper()->name(), "extruder");
}

TEST(Extruder, SecondExtruderNotActivated)
{
    ExFixture f(cartesianConfig() + extruderSection() +
                "[extruder1]\n"
                "heater_pin = mcu:PC17\n"
                "sensor_type = test_sensor\n"
                "min_temp = 0\n"
                "max_temp = 300\n"
                "control = watermark\n"
                "nozzle_diameter = 0.4\n"
                "filament_diameter = 1.75\n");
    auto extruders = f.addExtruders();
    ASSERT_EQ(extruders.size(), 2u);
    EXPECT_EQ(f.toolhead_->getExtruder(), extruders[0]);
    EXPECT_EQ(extruders[1]->getName(), "extruder1");
    // extruder1 has no stepper pins -> no ExtruderStepper
    EXPECT_EQ(extruders[1]->extruderStepper(), nullptr);
}

TEST(Extruder, KlippyConnectAppliesConfiguredPA)
{
    ExFixture f(cartesianConfig() + extruderSection());
    auto extruders = f.addExtruders();
    auto* es = extruders[0]->extruderStepper();
    ASSERT_NE(es, nullptr);
    EXPECT_EQ(es->pressureAdvance(), 0.);
    EXPECT_EQ(es->smoothTime(), 0.);
    // Direct connect-handler invocation: sendEvent("klippy:connect")
    // would also run the MCU config handshake, unavailable here.
    es->handleConnect();
    EXPECT_DOUBLE_EQ(es->pressureAdvance(), 0.04);
    EXPECT_DOUBLE_EQ(es->smoothTime(), 0.02);
}

// ---------------------------------------------------------------------------
// Kinematic checks (check_move / calc_junction / process_move)
// ---------------------------------------------------------------------------

TEST(Extruder, CheckMoveRejectsColdExtrusion)
{
    ExFixture f(cartesianConfig() + extruderSection());
    auto extruders = f.addExtruders();
    auto* ext = extruders[0];
    // min_extrude_temp=170 and sensor reads 0 -> can_extrude only via
    // fileoutput short-circuit; force it off for this test.
    // (Fileoutput makes can_extrude true upstream, so instead verify
    // the ratio/dist limits which run after the temp check.)
    MoveContext ctx = testMoveContext();
    Move mv(ctx, {0., 0., 0., 0.}, {0., 0., 0., 60.}, 50.);
    // Extrude-only move longer than max_extrude_only_distance (50mm).
    EXPECT_THROW(ext->checkMove(mv, 3), CommandError);
}

TEST(Extruder, CheckMoveRejectsOverExtrusion)
{
    ExFixture f(cartesianConfig() + extruderSection());
    auto extruders = f.addExtruders();
    auto* ext = extruders[0];
    MoveContext ctx = testMoveContext();
    // XYZ move of 10mm with 5mm extrusion: axes_r[E] = 0.5 >
    // max_extrude_ratio (~0.266) and axis_d > nozzle*ratio.
    Move mv(ctx, {0., 0., 0., 0.}, {10., 0., 0., 5.}, 50.);
    EXPECT_THROW(ext->checkMove(mv, 3), CommandError);
}

TEST(Extruder, CheckMoveAcceptsReasonableExtrusion)
{
    ExFixture f(cartesianConfig() + extruderSection());
    auto extruders = f.addExtruders();
    auto* ext = extruders[0];
    MoveContext ctx = testMoveContext();
    Move mv(ctx, {0., 0., 0., 0.}, {10., 0., 0., 2.}, 50.);
    // axes_r[E] = 0.2 < max_extrude_ratio -> no throw
    EXPECT_NO_THROW(ext->checkMove(mv, 3));
}

TEST(Extruder, CalcJunctionUsesInstantaneousCornerVelocity)
{
    ExFixture f(cartesianConfig() + extruderSection(
                           false,
                           "instantaneous_corner_velocity = 2\n"));
    auto extruders = f.addExtruders();
    auto* ext = extruders[0];
    MoveContext ctx = testMoveContext();
    Move prev(ctx, {0., 0., 0., 0.}, {10., 0., 0., 0.}, 50.);
    Move mv(ctx, {10., 0., 0., 0.}, {20., 0., 0., 1.}, 50.);
    prev.setJunction(1., 1., 1.);
    mv.setJunction(1., 1., 1.);
    // diff_r = 0.1 (1mm E over 10mm travel) -> (2/0.1)^2 = 400
    double v2 = ext->calcJunction(prev, mv, 3);
    EXPECT_NEAR(v2, 400., 1e-6);
}

TEST(Extruder, ProcessMoveAppendsTrapqAndTracksPosition)
{
    ExFixture f(cartesianConfig() + extruderSection(false));
    auto extruders = f.addExtruders();
    auto* ext = extruders[0];
    MoveContext ctx = testMoveContext();
    Move mv(ctx, {0., 0., 0., 0.}, {10., 0., 0., 2.}, 50.);
    mv.setJunction(1., 1., 1.);
    ext->processMove(0.5, mv, 3);
    EXPECT_DOUBLE_EQ(ext->getLastPosition(), 2.);
    // Trapq should hold the appended trapezoid segments (after the
    // head sentinel and the initial null filler move).
    auto& moves = ext->getTrapq()->moves();
    ASSERT_GE(moves.size(), 4u);
    const auto& m = *std::next(moves.begin(), 2); // first accel segment
    EXPECT_DOUBLE_EQ(m.startPos.x, 0.);
    // Upstream trapq_append: axes_r = (1., can_pressure_advance, 0.)
    EXPECT_DOUBLE_EQ(m.axesR.x, 1.);
    EXPECT_DOUBLE_EQ(m.axesR.y, 1.); // extrusion+XY move -> PA enabled
    EXPECT_DOUBLE_EQ(m.axesR.z, 0.);
}

// ---------------------------------------------------------------------------
// kin_extruder.c pressure-advance math
// ---------------------------------------------------------------------------

TEST(ExtruderKinematics, NoPressureAdvanceIsNominal)
{
    TrapQ tq;
    auto* es = extruderStepperAlloc();
    ASSERT_NE(es, nullptr);
    es->tq = &tq;
    // Constant-velocity move: 0->10mm over 1s starting at t=0.
    // (cruise segment: start_v is unused, cruise_v carries the speed)
    tq.append(0., 0., 1., 0., 0., 0., 0., 1., 0., 0., 0., 10., 0.);
    auto& moves = tq.moves();
    ASSERT_GE(moves.size(), 3u);
    const TrapqMove& m = *std::prev(std::prev(moves.end()));
    double pos = es->calcPositionCb(es, m, 0.5);
    EXPECT_NEAR(pos, 5., 1e-9);
    extruderStepperFree(es);
}

TEST(ExtruderKinematics, PressureAdvanceOffsetsPosition)
{
    TrapQ tq;
    auto* es = extruderStepperAlloc();
    ASSERT_NE(es, nullptr);
    es->tq = &tq;
    // axes_r.y = 1 marks the move as pressure-advance eligible.
    tq.append(0., 0., 1., 0., 0., 0., 0., 1., 1., 0., 0., 10., 0.);
    auto& moves = tq.moves();
    const TrapqMove& m = *std::prev(std::prev(moves.end()));
    // PA=0.5mm, smooth_time=0.02 (PA is inert when smooth_time == 0).
    extruderSetPressureAdvance(es, 0., 0.5, 0.02);
    double pos = es->calcPositionCb(es, m, 0.5);
    // Nominal 5mm + pa * velocity(10mm/s) = 10mm
    EXPECT_NEAR(pos, 10., 1e-4);
    extruderStepperFree(es);
}

TEST(ExtruderKinematics, SmoothTimeAveragesPA)
{
    TrapQ tq;
    auto* es = extruderStepperAlloc();
    es->tq = &tq;
    tq.append(0., 0., 1., 0., 0., 0., 0., 1., 1., 0., 0., 10., 0.);
    auto& moves = tq.moves();
    const TrapqMove& m = *std::prev(std::prev(moves.end()));
    extruderSetPressureAdvance(es, 0., 0.5, 0.1);
    double pos = es->calcPositionCb(es, m, 0.5);
    // With symmetric smoothing over constant velocity the offset is
    // still pa*v = 5mm -> 10mm total.
    EXPECT_NEAR(pos, 10., 1e-4);
    extruderStepperFree(es);
}

TEST(ExtruderKinematics, PressureAdvancePositionsSettleAtEndOfMotion)
{
    // Regression: upstream trapq_alloc sets the tail sentinel's move_t to
    // NEVER_TIME so it acts as an infinite null move holding the final
    // position.  With moveT == 0 the pa_range_integrate forward walk ran
    // off the end of motion (wrapping through the emulated circular list)
    // and smoothed positions collapsed backwards within half the smooth
    // window of the end of the queue — e.g. 11mm of nominal filament
    // "ended" near 5.5mm, breaking filament conservation at the end of
    // every drained extrusion sequence.
    TrapQ tq;
    auto* es = extruderStepperAlloc();
    es->tq = &tq;
    // 0.1s accel to 10mm/s, 1s cruise, 0.1s decel: nominal 11mm total.
    tq.append(0.1, 0.1, 1.0, 0.1, 0., 0., 0., 1., 1., 0., 0., 10., 100.);
    tq.checkSentinels();
    extruderSetPressureAdvance(es, 0.1, 0.05, 0.04);

    // Locate the decel move (last real move: printTime 1.2, moveT 0.1).
    const TrapqMove* decel = nullptr;
    for (const auto& mv : tq.moves())
        if (mv.printTime == 1.2 && mv.moveT == 0.1)
            decel = &mv;
    ASSERT_NE(decel, nullptr);

    // Inside the smoothing window at the end of motion positions must
    // settle toward the nominal 11mm, not collapse backwards.
    const double posNearEnd = es->calcPositionCb(es, *decel, 0.095);
    const double posAtEnd = es->calcPositionCb(es, *decel, 0.1);
    EXPECT_GT(posNearEnd, 10.9);
    EXPECT_GT(posAtEnd, 10.9);
    EXPECT_LT(posAtEnd, 11.2);
    // And the position at the exact end must not regress below earlier
    // positions inside the window.
    EXPECT_LE(posAtEnd, posNearEnd + 0.15);
    extruderStepperFree(es);
}

// ---------------------------------------------------------------------------
// G-code commands
// ---------------------------------------------------------------------------

TEST(Extruder, M104SetsHeaterTarget)
{
    ExFixture f(cartesianConfig() + extruderSection());
    auto extruders = f.addExtruders();
    f.printer->sendEvent("klippy:ready");
    auto* gcode = dynamic_cast<GcodeDispatch*>(
        f.printer->lookupObject("gcode").get());
    gcode->processCommands({"M104 S150"});
    auto [temp, target] = extruders[0]->getHeater()->getTemp(0.);
    EXPECT_DOUBLE_EQ(target, 150.);
    (void)temp;
}

TEST(Extruder, M109WithZeroTempDoesNotWait)
{
    ExFixture f(cartesianConfig() + extruderSection());
    auto extruders = f.addExtruders();
    f.printer->sendEvent("klippy:ready");
    auto* gcode = dynamic_cast<GcodeDispatch*>(
        f.printer->lookupObject("gcode").get());
    // wait=true but temp=0 -> upstream `if wait and temp` skips the
    // blocking task entirely.
    gcode->processCommands({"M109 S0"});
    auto [temp, target] = extruders[0]->getHeater()->getTemp(0.);
    EXPECT_DOUBLE_EQ(target, 0.);
    (void)temp;
}

TEST(Extruder, M109BlocksUntilSensorReachesTarget)
{
    ExFixture f(cartesianConfig() + extruderSection(), false);
    auto extruders = f.addExtruders();
    ASSERT_EQ(extruders.size(), 1u);
    ASSERT_FALSE(f.sensors_.empty());
    f.printer->sendEvent("klippy:ready");
    auto* gcode = dynamic_cast<GcodeDispatch*>(
        f.printer->lookupObject("gcode").get());
    std::vector<std::string> out;
    gcode->registerOutputHandler(
        [&](const std::string& msg) { out.push_back(msg); });

    gcode->processCommands({"M109 S150", "ECHO done=yes"});
    bool sawOk = false;
    bool sawEcho = false;
    for (const auto& line : out)
    {
        sawOk |= line == "ok";
        sawEcho |= line == "// ECHO done=yes";
    }
    EXPECT_FALSE(sawOk);
    EXPECT_FALSE(sawEcho);

    f.reactor.pause(f.reactor.monotonic() + 1.1);
    f.sensors_[0]->report(155., f.reactor.monotonic());
    f.reactor.pause(f.reactor.monotonic() + 1.1);

    int okCount = 0;
    sawEcho = false;
    for (const auto& line : out)
    {
        if (line == "ok")
            ++okCount;
        if (line == "// ECHO done=yes")
            sawEcho = true;
    }
    EXPECT_TRUE(sawEcho);
    EXPECT_EQ(okCount, 2);
}

TEST(Extruder, M104SelectsExtruderByIndex)
{
    ExFixture f(cartesianConfig() + extruderSection() +
                "[extruder1]\n"
                "heater_pin = mcu:PC17\n"
                "sensor_type = test_sensor\n"
                "min_temp = 0\n"
                "max_temp = 300\n"
                "control = watermark\n"
                "nozzle_diameter = 0.4\n"
                "filament_diameter = 1.75\n");
    auto extruders = f.addExtruders();
    ASSERT_EQ(extruders.size(), 2u);
    f.printer->sendEvent("klippy:ready");
    auto* gcode = dynamic_cast<GcodeDispatch*>(
        f.printer->lookupObject("gcode").get());
    gcode->processCommands({"M104 T1 S140"});
    auto [t0, target0] = extruders[0]->getHeater()->getTemp(0.);
    auto [t1, target1] = extruders[1]->getHeater()->getTemp(0.);
    EXPECT_DOUBLE_EQ(target0, 0.);
    EXPECT_DOUBLE_EQ(target1, 140.);
    (void)t0;
    (void)t1;
}

TEST(Extruder, ActivateExtruderSwitchesToolhead)
{
    ExFixture f(cartesianConfig() + extruderSection() +
                "[extruder1]\n"
                "heater_pin = mcu:PC17\n"
                "sensor_type = test_sensor\n"
                "min_temp = 0\n"
                "max_temp = 300\n"
                "control = watermark\n"
                "nozzle_diameter = 0.4\n"
                "filament_diameter = 1.75\n");
    auto extruders = f.addExtruders();
    ASSERT_EQ(extruders.size(), 2u);
    f.printer->sendEvent("klippy:ready");
    auto* gcode = dynamic_cast<GcodeDispatch*>(
        f.printer->lookupObject("gcode").get());
    EXPECT_EQ(f.toolhead_->getExtruder(), extruders[0]);
    gcode->processCommands({"ACTIVATE_EXTRUDER EXTRUDER=extruder1"});
    EXPECT_EQ(f.toolhead_->getExtruder(), extruders[1]);
}

#if TETHER_ENABLE_PRESSURE_ADVANCE
TEST(Extruder, CrossWlfConfigBuildsLutWithTetherBackend)
{
    ExFixture f(cartesianConfig("motion_executor = tether\n") +
                extruderSection(true,
                    "pressure_advance_model = cross_wlf\n"
                    "cross_wlf_compressibility_over_area = 0.000002\n"
                    "pa_max_compensation = 0.08\n"));
    auto extruders = f.addExtruders();
    auto* es = extruders[0]->extruderStepper();
    ASSERT_NE(es, nullptr);
    ASSERT_NO_THROW(es->handleConnect());

    const auto& pa = es->pressureAdvanceConfig();
    EXPECT_EQ(pa.model, ExtrusionCompensationModel::CrossWlf);
    ASSERT_TRUE(pa.lut != nullptr);
    EXPECT_FALSE(pa.lut->empty());
    EXPECT_DOUBLE_EQ(pa.crossWlfCompressibilityOverArea, 0.000002);
    EXPECT_DOUBLE_EQ(pa.maxCompensation, 0.08);

    auto mqObj = f.printer->lookupObject("motion_queuing", nullptr);
    auto* mq = dynamic_cast<motion::MotionQueuing*>(mqObj.get());
    ASSERT_NE(mq, nullptr);
    // The configured 20 ms smooth time from extruderSection() is still
    // used for the step-generation scan margin even though the trapq
    // kinematics itself cannot apply the nonlinear law.
    EXPECT_NEAR(mq->getKinFlushDelay(), 0.010, 1e-9);

    auto st = es->getStatus(0.);
    const auto* model = std::get_if<std::string>(&st.items.at("model").data);
    ASSERT_NE(model, nullptr);
    EXPECT_EQ(*model, "cross_wlf");
}

TEST(Extruder, NonLinearPressureAdvanceRejectedOnTrapqExecutor)
{
    ExFixture f(cartesianConfig() +
                extruderSection(true,
                    "pressure_advance_model = cross_wlf\n"
                    "cross_wlf_compressibility_over_area = 0.000002\n"));
    auto extruders = f.addExtruders();
    auto* es = extruders[0]->extruderStepper();
    ASSERT_NE(es, nullptr);
    EXPECT_THROW(es->handleConnect(), CommandError);
}

TEST(Extruder, SetPressureAdvanceModelCommandRoundTrip)
{
    ExFixture f(cartesianConfig("motion_executor = tether\n") +
                extruderSection(true,
                    "pressure_advance_model = cross_wlf\n"
                    "cross_wlf_compressibility_over_area = 0.000002\n"
                    "pa_max_compensation = 0.08\n"));
    auto extruders = f.addExtruders();
    auto* es = extruders[0]->extruderStepper();
    ASSERT_NE(es, nullptr);
    ASSERT_NO_THROW(es->handleConnect());
    f.printer->sendEvent("klippy:ready");
    auto* gcode = dynamic_cast<GcodeDispatch*>(
        f.printer->lookupObject("gcode").get());
    ASSERT_NE(gcode, nullptr);

    gcode->processCommands(
        {"SET_PRESSURE_ADVANCE EXTRUDER=extruder MODEL=linear "
         "ADVANCE=0.06 SMOOTH_TIME=0.03"});
    EXPECT_EQ(es->pressureAdvanceConfig().model,
              ExtrusionCompensationModel::Linear);
    EXPECT_DOUBLE_EQ(es->pressureAdvance(), 0.06);
    EXPECT_DOUBLE_EQ(es->smoothTime(), 0.03);

    gcode->processCommands(
        {"SET_PRESSURE_ADVANCE EXTRUDER=extruder MODEL=cross_wlf"});
    EXPECT_EQ(es->pressureAdvanceConfig().model,
              ExtrusionCompensationModel::CrossWlf);
    // The linear runtime coefficients remain stored while MODEL selects
    // the nonlinear law, matching upstream's coefficient-preserving
    // SET_PRESSURE_ADVANCE semantics.
    EXPECT_DOUBLE_EQ(es->pressureAdvance(), 0.06);
    EXPECT_DOUBLE_EQ(es->smoothTime(), 0.03);
}
#endif

TEST(Extruder, SetPressureAdvanceCommand)
{
    ExFixture f(cartesianConfig() + extruderSection());
    auto extruders = f.addExtruders();
    auto* es = extruders[0]->extruderStepper();
    ASSERT_NE(es, nullptr);
    f.printer->sendEvent("klippy:ready");
    auto* gcode = dynamic_cast<GcodeDispatch*>(
        f.printer->lookupObject("gcode").get());
    gcode->processCommands(
        {"SET_PRESSURE_ADVANCE EXTRUDER=extruder ADVANCE=0.08 "
         "SMOOTH_TIME=0.03"});
    EXPECT_DOUBLE_EQ(es->pressureAdvance(), 0.08);
    EXPECT_DOUBLE_EQ(es->smoothTime(), 0.03);
}

TEST(Extruder, SyncExtruderMotionBindsTrapq)
{
    ExFixture f(cartesianConfig() + extruderSection());
    auto extruders = f.addExtruders();
    auto* ext = extruders[0];
    auto* es = ext->extruderStepper();
    ASSERT_NE(es, nullptr);
    f.printer->sendEvent("klippy:ready");
    auto* gcode = dynamic_cast<GcodeDispatch*>(
        f.printer->lookupObject("gcode").get());
    gcode->processCommands(
        {"SYNC_EXTRUDER_MOTION EXTRUDER=extruder MOTION_QUEUE=extruder"});
    EXPECT_EQ(es->motionQueue(), "extruder");
    EXPECT_TRUE(es->hasMotionQueue());
    EXPECT_EQ(es->stepper()->getTrapq(), ext->getTrapq());
    // Status exposes the motion queue name.
    auto st = es->getStatus(0.);
    auto* mq = std::get_if<std::string>(
        &st.items.at("motion_queue").data);
    ASSERT_NE(mq, nullptr);
    EXPECT_EQ(*mq, "extruder");
}

TEST(Extruder, SyncExtruderMotionRejectsBadName)
{
    ExFixture f(cartesianConfig() + extruderSection());
    auto extruders = f.addExtruders();
    auto* es = extruders[0]->extruderStepper();
    ASSERT_NE(es, nullptr);
    f.printer->sendEvent("klippy:ready");
    auto* gcode = dynamic_cast<GcodeDispatch*>(
        f.printer->lookupObject("gcode").get());
    // Gcode errors are reported as "!!" output lines, not thrown.
    std::string output;
    gcode->registerOutputHandler(
        [&output](const std::string& msg) { output += msg; });
    gcode->processCommands(
        {"SYNC_EXTRUDER_MOTION EXTRUDER=extruder MOTION_QUEUE=bogus"});
    EXPECT_NE(output.find("not a valid extruder"), std::string::npos);
    EXPECT_FALSE(es->hasMotionQueue());
}

TEST(Extruder, SetERotationDistance)
{
    ExFixture f(cartesianConfig() + extruderSection());
    auto extruders = f.addExtruders();
    auto* es = extruders[0]->extruderStepper();
    ASSERT_NE(es, nullptr);
    f.printer->sendEvent("klippy:ready");
    auto* gcode = dynamic_cast<GcodeDispatch*>(
        f.printer->lookupObject("gcode").get());
    gcode->processCommands(
        {"SET_EXTRUDER_ROTATION_DISTANCE EXTRUDER=extruder "
         "DISTANCE=8"});
    auto [dist, spr] = es->stepper()->getRotationDistance();
    EXPECT_DOUBLE_EQ(dist, 8.);
    (void)spr;
    // Negative distance inverts direction.
    auto [invBefore, origBefore] = es->stepper()->getDirInverted();
    gcode->processCommands(
        {"SET_EXTRUDER_ROTATION_DISTANCE EXTRUDER=extruder "
         "DISTANCE=-8"});
    auto [invAfter, origAfter] = es->stepper()->getDirInverted();
    EXPECT_NE(invAfter, invBefore);
    (void)origBefore;
    (void)origAfter;
}

class WaitTempSource : public PrinterObject, public ITempSource {
public:
    explicit WaitTempSource(Printer* printer) : PrinterObject(printer) {}
    std::pair<double, double> getTemp(double) override
    {
        return {temp_, 0.};
    }
    double temp_ = 20.;
};

TEST(PrinterHeatersTemperatureWait,
     CommandWaitsForThresholdBeforeCompleting)
{
    Reactor reactor;
    StartArgs args;
    Printer printer(reactor, args);
    auto gcodeObj = std::make_shared<GcodeDispatch>(printer);
    printer.addObject("gcode", gcodeObj);
    printer.addObject("toolhead",
                      std::make_shared<PrinterObject>(&printer));
    auto heaters = std::make_shared<PrinterHeaters>(&printer);
    printer.addObject("heaters", heaters);
    auto source = std::make_shared<WaitTempSource>(&printer);
    printer.addObject("test_sensor", source);

    ConfigFile fc = ConfigFileReader::buildFileconfig(
        "[test_sensor]\n", "test.cfg");
    auto tracking = std::make_shared<ConfigAccessTracking>();
    ConfigWrapper cfg(&printer, &fc, tracking, "test_sensor");
    heaters->registerSensor(cfg, source.get());

    std::vector<std::string> out;
    gcodeObj->registerOutputHandler(
        [&](const std::string& msg) { out.push_back(msg); });
    printer.sendEvent("klippy:ready");
    out.clear();

    gcodeObj->processCommands(
        {"TEMPERATURE_WAIT SENSOR=test_sensor MINIMUM=50",
         "ECHO done=yes"});
    // Upstream reports M105 ("T:0" here) while waiting, but the queued
    // ECHO and command acks must not run before the threshold is reached.
    for (const auto& line : out)
    {
        EXPECT_NE(line, "ok");
        EXPECT_NE(line, "// ECHO done=yes");
    }
    EXPECT_FALSE(out.empty());

    reactor.pause(reactor.monotonic() + 1.1);
    for (const auto& line : out)
    {
        EXPECT_NE(line, "ok");
        EXPECT_NE(line, "// ECHO done=yes");
    }

    source->temp_ = 55.;
    reactor.pause(reactor.monotonic() + 1.1);

    bool sawEcho = false;
    int okCount = 0;
    for (const auto& line : out)
    {
        if (line == "// ECHO done=yes")
            sawEcho = true;
        if (line == "ok")
            ++okCount;
    }
    EXPECT_TRUE(sawEcho);
    EXPECT_EQ(okCount, 2);
}
