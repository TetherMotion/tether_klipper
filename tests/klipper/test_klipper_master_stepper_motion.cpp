// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_master_stepper_motion.cpp
 * @brief KLIPPY-048 — position-level tests for force_move /
 *        manual_stepper / stepper_enable / extruder_stepper against the
 *        master (native) objects.  Tether is position-primary: motion is
 *        expressed as trapq position/velocity moves and steps are only
 *        derived downstream (itersolve/stepcompress), so these tests
 *        assert trapq move contents (start_pos / axes_r / segment times)
 *        rather than step counts.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/config/KlipperConfig.hpp"
#include "tether/klipper/config/StandardCommands.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/ForceMove.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMove.hpp"
#include "tether/klipper/host/Homing.hpp"
#include "tether/klipper/host/ManualStepper.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuClockSync.hpp"
#include "tether/klipper/host/MotionReport.hpp"
#include "tether/klipper/host/MotionSupport.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/StepperEnable.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/host/Webhooks.hpp"
#include "tether/klipper/motion/MotionQueuing.hpp"
#include "tether/klipper/motion/Move.hpp"
#include "tether/klipper/motion/TrapQ.hpp"
#include "tether/klipper/transport/LoopbackTransport.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;
using namespace tether::klipper::motion;

namespace {

/// MCU clock frequency — must match the CLOCK_FREQ constant baked into
/// the fixture's MCU data dictionary (withStandardCommands 180 MHz) so
/// printTimeToClock and the stepcompress time base agree.
constexpr double kFreq = 180000000.0;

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
    // Frozen estimated print time (upstream fileoutput debug mode does
    // the same): keeps toolhead print_time at the deterministic
    // kBufferTimeStart baseline instead of tracking real elapsed time.
    double estimatedPrintTime(double /*eventtime*/) const override
    {
        return 0.;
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

std::string stepperSection(char axis, int pinBase,
                           const std::string& extra = "")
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
           "homing_positive_dir = false\n" + extra;
}

/// toolhead cartesian + force_move enabled + a manual stepper without
/// endstop (single-MCUStepper mode) and one with endstop (rail mode).
std::string baseConfig()
{
    return std::string(
               "[mcu]\nserial = /tmp/klipper_fm_test\n\n"
               "[printer]\n"
               "kinematics = cartesian\n"
               "max_velocity = 100\n"
               "max_accel = 1000\n"
               "max_z_velocity = 10\n"
               "max_z_accel = 100\n\n"
               "[force_move]\n"
               "enable_force_move = True\n\n"
               "[stepper_enable]\n") +
           stepperSection('x', 0, "enable_pin = mcu:PC20\n") +
           stepperSection('y', 2) + stepperSection('z', 4) +
           "[manual_stepper my_stepper]\n"
           "step_pin = mcu:PC30\n"
           "dir_pin = mcu:PC31\n"
           "rotation_distance = 40\n"
           "microsteps = 16\n"
           "full_steps_per_rotation = 200\n"
           "velocity = 10\n"
           "accel = 0\n"
           "position_min = -20\n"
           "position_max = 20\n\n"
           "[manual_stepper zstep]\n"
           "step_pin = mcu:PC32\n"
           "dir_pin = mcu:PC33\n"
           "rotation_distance = 40\n"
           "microsteps = 16\n"
           "full_steps_per_rotation = 200\n"
           "endstop_pin = mcu:PC34\n"
           "position_endstop = 10\n"
           "homing_positive_dir = true\n";
}

struct FmFixture {
    explicit FmFixture(const std::string& config)
    {
        args.debugoutput = "/tmp/klipper_fm_dbg";
        printer = std::make_unique<Printer>(reactor, args);
        printer->addObject("pins", std::make_shared<PrinterPins>());
        printer->addObject("gcode",
                           std::make_shared<GcodeDispatch>(*printer));
        addEarlyPrinterObjectsWebhooks(*printer);
        registerMotionSupportModules(printer->moduleRegistry());
        registerGcodeMoveModule(printer->moduleRegistry());
        registerHomingModule(printer->moduleRegistry());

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

        // Populate the MCU data dictionary directly (normally filled by
        // the mcu_identify handshake) so klippy:connect's get_config
        // state machine can encode its messages.  The unconnected
        // loopback transport drops the writes; response waiters simply
        // never complete, which is fine for these tests.
        config::KlipperConfig kcfg;
        config::withStandardCommands(kcfg, 180000000);
        kcfg.addResponse("shutdown static_string_id=%s clock=%u")
           .addResponse("is_shutdown static_string_id=%s clock=%u")
           .addResponse("starting");
        mcu_->serial().dict() = kcfg.build();

        ConfigWrapper thCfg = section("printer");
        auto th = std::make_shared<ToolHead>(thCfg);
        printer->addObject("toolhead", th);
        toolhead_ = th;

        // force_move / stepper_enable / motion_report are auto-created by
        // PrinterStepper registration during toolhead construction;
        // gcode_move is an upstream toolhead default module loaded
        // explicitly here, then the manual_stepper prefix objects.
        ConfigWrapper rootCfg = rootSection();
        if (printer->moduleRegistry().hasModule("gcode_move"))
            printer->loadObject(rootCfg, "gcode_move");
        for (const auto& s : fileconfig_.sections())
            if (s.rfind("manual_stepper ", 0) == 0)
                printer->loadObject(rootCfg, s);

        // klippy:connect's MCUConfigHelper._connect would call this
        // once get_config completes; the unconnected transport never
        // delivers responses, so wire the steppersync movequeue
        // directly (move slots + stepcompress clock calibration).
        // mcuFreq_ stays 0 without the serial-connect handshake, so
        // stats() then recalibrates each steppersync clock through
        // FakeSync::calibrateClock ({0, kFreq}) — the same path the
        // periodic klippy:stats event takes upstream.
        if (auto* mq = dynamic_cast<motion::MotionQueuing*>(
                printer->lookupObject("motion_queuing", nullptr).get())) {
            mq->setupMcuMovequeue(*mcu_, &mcu_->serial(), 32);
            mq->stats(reactor.monotonic());
        }

        auto* gcode = gcodeDispatch();
        gcode->registerOutputHandler(
            [this](const std::string& msg) { out.push_back(msg); });
        printer->sendEvent("klippy:ready");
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

    GcodeDispatch* gcodeDispatch()
    {
        return dynamic_cast<GcodeDispatch*>(
            printer->lookupObject("gcode").get());
    }

    ManualStepper* manualStepper(const std::string& objName)
    {
        return dynamic_cast<ManualStepper*>(
            printer->lookupObject(objName).get());
    }

    PrinterStepperEnable* stepperEnable()
    {
        return dynamic_cast<PrinterStepperEnable*>(
            printer->lookupObject("stepper_enable").get());
    }

    /// Real (non-sentinel, non-null-filler) trapq moves.
    static std::vector<const TrapqMove*> realMoves(const TrapQ& tq)
    {
        std::vector<const TrapqMove*> res;
        for (const auto& m : tq.moves())
            if (m.axesR.x != 0. || m.axesR.y != 0. || m.axesR.z != 0. ||
                m.startV != 0. || m.halfAccel != 0.)
                res.push_back(&m);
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
    std::vector<std::string> out;
};

MoveContext fmMoveContext()
{
    MoveContext ctx;
    ctx.maxVelocity = 100.;
    ctx.maxAccel = 1000.;
    ctx.junctionDeviation = 0.;
    ctx.mcrPseudoAccel = 0.;
    return ctx;
}

/// stepper_enable.get_status()['steppers'][name] -> bool.
bool stepperEnabled(PrinterStepperEnable& se, const char* name)
{
    StatusMap status = se.getStatus(0.);
    const auto& steppers =
        *std::get<std::unique_ptr<StatusMap>>(
            status.items.at("steppers").data);
    return std::get<bool>(steppers.items.at(name).data);
}

} // namespace

// ---------------------------------------------------------------------------
// manual_stepper — position-primary trapq motion
// ---------------------------------------------------------------------------

TEST(ManualStepperMotion, MoveAppendsPositionTrapq)
{
    FmFixture f(baseConfig());
    auto* ms = f.manualStepper("manual_stepper my_stepper");
    ASSERT_NE(ms, nullptr);

    // Toolhead print_time starts at the kBufferTimeStart baseline;
    // measure it so assertions are relative to the sync point.
    const double t0 = f.toolhead_->getLastMoveTime();

    // MOVE=10 SPEED=50 ACCEL=1000 -> calcMoveTime(10,50,1000):
    // accelT=0.05, cruiseT=0.15, cruiseV=50 (trapezoid fills 10mm).
    f.gcodeDispatch()->processCommands(
        {"MANUAL_STEPPER STEPPER=my_stepper MOVE=10 SPEED=50 ACCEL=1000"});

    EXPECT_DOUBLE_EQ(ms->commandedPos(), 10.);
    EXPECT_NEAR(ms->nextCmdTime(), t0 + 0.25, 1e-9);
    // SYNC=1 default -> toolhead clock advanced by the move duration.
    EXPECT_NEAR(f.toolhead_->getLastMoveTime(), t0 + 0.25, 1e-9);

    auto moves = FmFixture::realMoves(*ms->getTrapq());
    ASSERT_EQ(moves.size(), 3u);
    // accel segment: 0 -> 1.25mm over [t0, t0+0.05)
    EXPECT_NEAR(moves[0]->moveT, 0.05, 1e-9);
    EXPECT_NEAR(moves[0]->printTime, t0, 1e-9);
    EXPECT_DOUBLE_EQ(moves[0]->startV, 0.);
    EXPECT_NEAR(moves[0]->halfAccel, 500., 1e-9);
    EXPECT_DOUBLE_EQ(moves[0]->startPos.x, 0.);
    EXPECT_DOUBLE_EQ(moves[0]->axesR.x, 1.);
    EXPECT_NEAR(TrapQ::moveGetCoord(*moves[0], moves[0]->moveT).x, 1.25,
                1e-9);
    // cruise segment: 1.25 -> 8.75mm over [t0+0.05, t0+0.20)
    EXPECT_NEAR(moves[1]->moveT, 0.15, 1e-9);
    EXPECT_NEAR(moves[1]->printTime, t0 + 0.05, 1e-9);
    EXPECT_DOUBLE_EQ(moves[1]->startV, 50.);
    EXPECT_DOUBLE_EQ(moves[1]->halfAccel, 0.);
    EXPECT_NEAR(moves[1]->startPos.x, 1.25, 1e-9);
    EXPECT_NEAR(TrapQ::moveGetCoord(*moves[1], moves[1]->moveT).x, 8.75,
                1e-9);
    // decel segment: 8.75 -> 10mm over [t0+0.20, t0+0.25)
    EXPECT_NEAR(moves[2]->moveT, 0.05, 1e-9);
    EXPECT_NEAR(moves[2]->printTime, t0 + 0.20, 1e-9);
    EXPECT_DOUBLE_EQ(moves[2]->startV, 50.);
    EXPECT_NEAR(moves[2]->halfAccel, -500., 1e-9);
    EXPECT_NEAR(moves[2]->startPos.x, 8.75, 1e-9);
    EXPECT_NEAR(TrapQ::moveGetCoord(*moves[2], moves[2]->moveT).x, 10.,
                1e-9);
}

TEST(ManualStepperMotion, SecondMoveContinuesFromCommandedPos)
{
    FmFixture f(baseConfig());
    auto* ms = f.manualStepper("manual_stepper my_stepper");
    auto* gcode = f.gcodeDispatch();

    gcode->processCommands(
        {"MANUAL_STEPPER STEPPER=my_stepper MOVE=10 SPEED=50 ACCEL=1000"});
    // MOVE is absolute: -4 - 10 = -14mm at axis_r = -1.
    gcode->processCommands(
        {"MANUAL_STEPPER STEPPER=my_stepper MOVE=-4 SPEED=50 ACCEL=1000"});

    EXPECT_DOUBLE_EQ(ms->commandedPos(), -4.);
    auto moves = FmFixture::realMoves(*ms->getTrapq());
    ASSERT_EQ(moves.size(), 6u);
    // Second move's accel segment starts at the previous end position.
    EXPECT_NEAR(moves[3]->startPos.x, 10., 1e-9);
    EXPECT_DOUBLE_EQ(moves[3]->axesR.x, -1.);
    // Final position after the full trapezoid is -4.
    EXPECT_NEAR(
        TrapQ::moveGetCoord(*moves[5], moves[5]->moveT).x, -4., 1e-9);
}

TEST(ManualStepperMotion, SetPositionResetsCommandedPos)
{
    FmFixture f(baseConfig());
    auto* ms = f.manualStepper("manual_stepper my_stepper");
    auto* gcode = f.gcodeDispatch();

    gcode->processCommands({"MANUAL_STEPPER STEPPER=my_stepper "
                            "SET_POSITION=3"});
    EXPECT_DOUBLE_EQ(ms->commandedPos(), 3.);

    // accel=0 -> single cruise segment covering 3 -> 5 in 0.04s.
    gcode->processCommands(
        {"MANUAL_STEPPER STEPPER=my_stepper MOVE=5 SPEED=50"});
    auto moves = FmFixture::realMoves(*ms->getTrapq());
    ASSERT_EQ(moves.size(), 1u);
    EXPECT_NEAR(moves[0]->startPos.x, 3., 1e-9);
    EXPECT_DOUBLE_EQ(moves[0]->axesR.x, 1.);
    EXPECT_NEAR(moves[0]->moveT, 0.04, 1e-9);
    EXPECT_DOUBLE_EQ(moves[0]->startV, 50.);
    EXPECT_NEAR(TrapQ::moveGetCoord(*moves[0], moves[0]->moveT).x, 5.,
                1e-9);
}

TEST(ManualStepperMotion, CommandErrors)
{
    FmFixture f(baseConfig());
    auto* gcode = f.gcodeDispatch();
    f.out.clear();

    // needAck=false so command errors propagate synchronously like a
    // direct upstream cmd_* call (needAck=true only reports them).
    // MOVE beyond position_max=20.
    EXPECT_THROW(gcode->processCommands(
                     {"MANUAL_STEPPER STEPPER=my_stepper MOVE=25 "
                      "SPEED=50"},
                     false),
                 CommandError);
    EXPECT_TRUE(f.out.back().find("Move out of range") !=
                std::string::npos);
    f.out.clear();

    // SPEED must be above 0 (upstream get_float above=0. bound).
    EXPECT_THROW(gcode->processCommands(
                     {"MANUAL_STEPPER STEPPER=my_stepper MOVE=1 "
                      "SPEED=-1"},
                     false),
                 CommandError);
    EXPECT_TRUE(f.out.back().find("SPEED must be above 0.0") !=
                std::string::npos);
    f.out.clear();

    // Unknown STOP_ON_ENDSTOP request.
    EXPECT_THROW(gcode->processCommands(
                     {"MANUAL_STEPPER STEPPER=my_stepper "
                      "STOP_ON_ENDSTOP=bogus MOVE=1 SPEED=50"},
                     false),
                 CommandError);
    EXPECT_TRUE(f.out.back().find("Unknown STOP_ON_ENDSTOP request") !=
                std::string::npos);
    f.out.clear();

    // STOP_ON_ENDSTOP on the non-endstop manual stepper.
    EXPECT_THROW(gcode->processCommands(
                     {"MANUAL_STEPPER STEPPER=my_stepper "
                      "STOP_ON_ENDSTOP=home MOVE=1 SPEED=50"},
                     false),
                 CommandError);
    EXPECT_TRUE(f.out.back().find("No endstop for this manual stepper") !=
                std::string::npos);
}

TEST(ManualStepperMotion, GcodeAxisExtraAxis)
{
    FmFixture f(baseConfig());
    auto* ms = f.manualStepper("manual_stepper my_stepper");
    auto* gcode = f.gcodeDispatch();

    gcode->processCommands(
        {"MANUAL_STEPPER STEPPER=my_stepper GCODE_AXIS=U "
         "INSTANTANEOUS_CORNER_VELOCITY=2 LIMIT_VELOCITY=500 "
         "LIMIT_ACCEL=5000"});
    EXPECT_EQ(ms->getAxisGcodeId(), "U");

    // Direct extra-axis move processing: upstream process_move appends
    // a single-axis trapezoid whose x coordinate carries the extra
    // axis' own position.  Move positions are XYZ + extra axes, so a
    // single extra axis sits at index 3.
    MoveContext ctx = fmMoveContext();
    Move mv(ctx, {0., 0., 0., 5.}, {0., 0., 0., 11.}, 60.);
    // Consistent single cruise segment: 6mm at 60mm/s -> 0.1s.
    mv.accelT = 0.;
    mv.cruiseT = 0.1;
    mv.decelT = 0.;
    mv.startV = 0.;
    mv.cruiseV = 60.;
    mv.accel = 600.;
    ms->processMove(1.0, mv, 3);
    EXPECT_DOUBLE_EQ(ms->commandedPos(), 11.);

    auto moves = FmFixture::realMoves(*ms->getTrapq());
    ASSERT_EQ(moves.size(), 1u);
    const TrapqMove* last = moves.back();
    EXPECT_DOUBLE_EQ(last->startPos.x, 5.);
    EXPECT_DOUBLE_EQ(last->axesR.x, 1.);
    EXPECT_DOUBLE_EQ(last->axesR.y, 0.);
    EXPECT_DOUBLE_EQ(last->axesR.z, 0.);
    EXPECT_NEAR(last->moveT, 0.1, 1e-9);
    EXPECT_NEAR(TrapQ::moveGetCoord(*last, last->moveT).x, 11., 1e-9);

    // Out-of-range extra-axis move -> move_error (upstream check_move).
    Move bad(ctx, {0., 0., 0., 5.}, {0., 0., 0., 25.}, 60.);
    EXPECT_THROW(ms->checkMove(bad, 3), CommandError);

    // Unregister with an empty GCODE_AXIS value.
    gcode->processCommands({"MANUAL_STEPPER STEPPER=my_stepper GCODE_AXIS="});
    EXPECT_TRUE(ms->getAxisGcodeId().empty());
}

// ---------------------------------------------------------------------------
// force_move / stepper_enable
// ---------------------------------------------------------------------------

TEST(ForceMoveMotion, MoveEnablesStepperAndAdvancesClock)
{
    FmFixture f(baseConfig());
    auto* fm = dynamic_cast<ForceMove*>(
        f.printer->lookupObject("force_move").get());
    ASSERT_NE(fm, nullptr);
    MCUStepper* sx = fm->lookupStepper("stepper_x");
    ASSERT_NE(sx, nullptr);

    const double t0 = f.toolhead_->getLastMoveTime();
    f.gcodeDispatch()->processCommands(
        {"FORCE_MOVE STEPPER=stepper_x DISTANCE=10 VELOCITY=50 "
         "ACCEL=1000"});

    // calcMoveTime(10,50,1000) -> 0.05+0.15+0.05 = 0.25s dwell.
    // get_last_move_time additionally ratchets to
    // last_step_gen_time + kin_flush_delay (>= SDS_CHECK_TIME) after
    // step generation — upstream calc_step_gen_restart does the same,
    // so allow the small stepgen margin.
    EXPECT_NEAR(f.toolhead_->getLastMoveTime(), t0 + 0.25, 0.01);
    // Upstream _force_enable result is ignored for FORCE_MOVE: the
    // stepper stays enabled afterwards.
    auto* se = f.stepperEnable();
    ASSERT_NE(se, nullptr);
    EXPECT_TRUE(stepperEnabled(*se, "stepper_x"));

    // Position-primary check: FORCE_MOVE expresses DISTANCE=10 as a
    // cartesian-mm trapq move; steps are derived downstream by
    // itersolve.  stepper_x is 80 steps/mm (200 full steps * 16
    // microsteps / 40mm rotation_distance) -> 800 steps for 10mm.
    // The temp cartesian kinematics is detached after the move, so
    // verify via the MCU step history instead of commanded position.
    const int64_t pos =
        sx->getPastMcuPosition(f.toolhead_->getLastMoveTime() + 1.);
    EXPECT_NEAR(pos, 800, 2);
}

TEST(ForceMoveMotion, VelocityMustBePositive)
{
    FmFixture f(baseConfig());
    f.out.clear();
    EXPECT_THROW(f.gcodeDispatch()->processCommands(
                     {"FORCE_MOVE STEPPER=stepper_x DISTANCE=1 "
                      "VELOCITY=0"},
                     false),
                 CommandError);
    EXPECT_TRUE(f.out.back().find(
                    "VELOCITY must be above 0.0") != std::string::npos);
}

TEST(ForceMoveMotion, BuzzRestoresEnableState)
{
    FmFixture f(baseConfig());
    auto* se = f.stepperEnable();
    ASSERT_NE(se, nullptr);
    auto* gcode = f.gcodeDispatch();

    // Disable the stepper, then buzz: force_enable enables it for the
    // oscillation and _restore_enable disables it again afterwards.
    gcode->processCommands(
        {"SET_STEPPER_ENABLE STEPPER=stepper_x ENABLE=0"});
    const double t0 = f.toolhead_->getLastMoveTime();
    gcode->processCommands({"STEPPER_BUZZ STEPPER=stepper_x"});

    // 10 iterations of (1mm@4mm/s fwd + .050 dwell + 1mm@4mm/s back +
    // .450 dwell) = 10 * (0.25+0.05+0.25+0.45) = 10.0s of commanded
    // motion.  Each flush_all_steps advances last_step_gen_time and
    // get_last_move_time ratchets print_time to it + kin_flush_delay,
    // so the observed end time carries a small accumulated margin —
    // identical mechanics to upstream's _calc_print_time.
    EXPECT_NEAR(f.toolhead_->getLastMoveTime(), t0 + 10.0, 0.3);
    EXPECT_FALSE(stepperEnabled(*se, "stepper_x"));
}

TEST(ForceMoveMotion, SetKinematicPosition)
{
    FmFixture f(baseConfig());
    auto* gcode = f.gcodeDispatch();

    gcode->processCommands({"SET_KINEMATIC_POSITION X=10 Y=20 Z=30 "
                            "SET_HOMED=xyz"});
    const auto pos = f.toolhead_->getPosition();
    EXPECT_NEAR(pos[0], 10., 1e-9);
    EXPECT_NEAR(pos[1], 20., 1e-9);
    EXPECT_NEAR(pos[2], 30., 1e-9);
    auto kstatus = f.toolhead_->getKinematics()->getStatus(0.);
    EXPECT_EQ(std::get<std::string>(
                  kstatus.items.at("homed_axes").data),
              "xyz");

    // "CLEAR" is an alias for "CLEAR_HOMED".
    gcode->processCommands(
        {"SET_KINEMATIC_POSITION X=1 CLEAR=x"});
    kstatus = f.toolhead_->getKinematics()->getStatus(0.);
    EXPECT_EQ(std::get<std::string>(
                  kstatus.items.at("homed_axes").data),
              "yz");
}

TEST(StepperEnableMotion, EnableDisableAndM18)
{
    FmFixture f(baseConfig());
    auto* se = f.stepperEnable();
    ASSERT_NE(se, nullptr);
    auto* gcode = f.gcodeDispatch();

    gcode->processCommands(
        {"SET_STEPPER_ENABLE STEPPER=stepper_x ENABLE=0"});
    EXPECT_FALSE(stepperEnabled(*se, "stepper_x"));
    gcode->processCommands(
        {"SET_STEPPER_ENABLE STEPPER=stepper_x ENABLE=1"});
    EXPECT_TRUE(stepperEnabled(*se, "stepper_x"));

    // M18 turns off every motor (upstream motor_off).
    gcode->processCommands({"M18"});
    EXPECT_FALSE(stepperEnabled(*se, "stepper_x"));
    EXPECT_FALSE(stepperEnabled(*se, "stepper_y"));
    EXPECT_FALSE(stepperEnabled(*se, "stepper_z"));
}

TEST(StepperEnableMotion, UnknownStepperIsMuxError)
{
    FmFixture f(baseConfig());
    f.out.clear();
    // SET_STEPPER_ENABLE is a mux command: upstream cmd_mux (and
    // master's identical port) rejects values that were never
    // registered with a clean CommandError — the enable_lines
    // KeyError inside set_motors_enable is unreachable through this
    // command for unknown steppers.
    EXPECT_THROW(f.gcodeDispatch()->processCommands(
                     {"SET_STEPPER_ENABLE STEPPER=bogus ENABLE=1"},
                     false),
                 CommandError);
    EXPECT_TRUE(f.out.back().find("not valid for STEPPER") !=
                std::string::npos);
}

// ---------------------------------------------------------------------------
// motion_report — manual_stepper trapq registration (KLIPPY-048)
// ---------------------------------------------------------------------------

TEST(MotionReportManualStepper, RegistersManualStepperTrapqs)
{
    FmFixture f(baseConfig());
    auto* mr = dynamic_cast<PrinterMotionReport*>(
        f.printer->lookupObject("motion_report").get());
    ASSERT_NE(mr, nullptr);

    f.printer->sendEvent("klippy:connect");

    // Upstream registers a DumpTrapQ per manual_stepper object.
    EXPECT_TRUE(mr->dtrapqs().count("manual_stepper my_stepper") == 1);
    EXPECT_TRUE(mr->dtrapqs().count("manual_stepper zstep") == 1);
    EXPECT_EQ(mr->dtrapqs().at("manual_stepper my_stepper")->name(),
              "manual_stepper my_stepper");
}

// ---------------------------------------------------------------------------
// motion_report — bulk mux endpoints (KLIPPY-050)
// ---------------------------------------------------------------------------

namespace {

class FakeWebhookClient : public WebhookClient {
public:
    explicit FakeWebhookClient(uint64_t id) : uid_(id) {}
    uint64_t uid() const override { return uid_; }
    bool isClosed() const override { return closed_; }
    void send(const StatusMap& data) override
    {
        sent_.push_back(cloneStatusMap(data));
    }
    void setClientInfo(const StatusMap*) override {}

    uint64_t uid_;
    bool closed_ = false;
    std::vector<StatusMap> sent_;
};

const StatusMap* asStatusObject(const StatusValue& v)
{
    const auto* p = std::get_if<std::unique_ptr<StatusMap>>(&v.data);
    return p ? p->get() : nullptr;
}

const StatusList* asStatusArray(const StatusValue& v)
{
    const auto* p = std::get_if<std::unique_ptr<StatusList>>(&v.data);
    return p ? p->get() : nullptr;
}

std::string asStatusString(const StatusValue& v)
{
    const auto* s = std::get_if<std::string>(&v.data);
    return s ? *s : std::string();
}

StatusMap nameParams(const std::string& name)
{
    StatusMap params;
    params.items["name"] = statusString(name);
    return params;
}

/// Find the most recent client notification carrying a "params" object
/// (batch deliveries are raw {template..., params: msg} maps, not the
/// {"id","result"} response envelope).
const StatusMap* lastBatchParams(FakeWebhookClient& client)
{
    for (auto it = client.sent_.rbegin(); it != client.sent_.rend(); ++it) {
        auto pit = it->items.find("params");
        if (pit != it->items.end())
            return asStatusObject(pit->second);
    }
    return nullptr;
}

} // namespace

TEST(MotionReportBulk, MuxEndpointsRegistered)
{
    FmFixture f(baseConfig());
    auto* wh = dynamic_cast<Webhooks*>(
        f.printer->lookupObject("webhooks").get());
    ASSERT_NE(wh, nullptr);

    // dump_stepper endpoints are registered during stepper creation
    // (register_stepper), before klippy:connect.
    auto names = wh->endpointNames();
    EXPECT_NE(std::find(names.begin(), names.end(),
                        "motion_report/dump_stepper"),
              names.end());

    f.printer->sendEvent("klippy:connect");

    // dump_trapq endpoints appear at klippy:connect (toolhead +
    // manual steppers).
    names = wh->endpointNames();
    EXPECT_NE(std::find(names.begin(), names.end(),
                        "motion_report/dump_trapq"),
              names.end());
}

TEST(MotionReportBulk, StepperEndpointDeliversStepBatches)
{
    FmFixture f(baseConfig());
    f.printer->sendEvent("klippy:connect");
    auto* wh = dynamic_cast<Webhooks*>(
        f.printer->lookupObject("webhooks").get());
    ASSERT_NE(wh, nullptr);

    // Generate steps so the stepcompress history is non-empty.
    f.gcodeDispatch()->processCommands(
        {"FORCE_MOVE STEPPER=stepper_x DISTANCE=10 VELOCITY=50 "
         "ACCEL=1000"});

    auto client = std::make_shared<FakeWebhookClient>(1);
    auto resp = wh->handleRequest(
        client, "motion_report/dump_stepper", nameParams("stepper_x"),
        statusInt(1));
    ASSERT_TRUE(resp.has_value());
    const StatusMap* result = asStatusObject(resp->items.at("result"));
    ASSERT_NE(result, nullptr);
    // Upstream api_resp: {'header': ('interval', 'count', 'add')}.
    const StatusList* header =
        asStatusArray(result->items.at("header"));
    ASSERT_NE(header, nullptr);
    ASSERT_EQ(header->items.size(), 3u);
    EXPECT_EQ(asStatusString(header->items[0]), "interval");
    EXPECT_EQ(asStatusString(header->items[1]), "count");
    EXPECT_EQ(asStatusString(header->items[2]), "add");

    // Drive the 0.5s batch timer; the first batch drains the whole
    // step history accumulated since last_batch_clock=0.
    f.reactor.pause(f.reactor.monotonic() + 0.6);

    const StatusMap* params = lastBatchParams(*client);
    ASSERT_NE(params, nullptr) << "no batch notification delivered";
    // params is the batch msg itself: {data: [(interval,count,add)...],
    // first_clock, last_clock, start_position, step_distance, ...}
    const StatusList* rows = asStatusArray(params->items.at("data"));
    ASSERT_NE(rows, nullptr);
    EXPECT_GT(rows->items.size(), 0u);
    EXPECT_TRUE(params->items.count("first_clock"));
    EXPECT_TRUE(params->items.count("last_clock"));
    EXPECT_TRUE(params->items.count("start_position"));
    EXPECT_TRUE(params->items.count("step_distance"));
    // Upstream batch row: (interval, count, add) ints.
    const StatusList* row = asStatusArray(rows->items[0]);
    ASSERT_NE(row, nullptr);
    EXPECT_EQ(row->items.size(), 3u);
}

TEST(MotionReportBulk, TrapqEndpointDeliversBatches)
{
    FmFixture f(baseConfig());
    f.printer->sendEvent("klippy:connect");
    auto* wh = dynamic_cast<Webhooks*>(
        f.printer->lookupObject("webhooks").get());
    ASSERT_NE(wh, nullptr);

    // Queue a toolhead move so the trapq has extractable entries.
    // (FORCE_MOVE STEPPER= uses force_move's own trapq and wipes it,
    // so it never reaches the toolhead dump.)
    // Mark axes homed so toolhead moves are accepted.
    f.gcodeDispatch()->processCommands(
        {"SET_KINEMATIC_POSITION X=0 Y=0 Z=0 SET_HOMED=xyz"});
    auto* th = dynamic_cast<ToolHead*>(
        f.printer->lookupObject("toolhead").get());
    ASSERT_NE(th, nullptr);
    th->manualMove({10., std::nullopt, std::nullopt}, 50.);

    auto client = std::make_shared<FakeWebhookClient>(2);
    auto resp = wh->handleRequest(
        client, "motion_report/dump_trapq", nameParams("toolhead"),
        statusInt(2));
    ASSERT_TRUE(resp.has_value());
    const StatusMap* result = asStatusObject(resp->items.at("result"));
    ASSERT_NE(result, nullptr);
    const StatusList* header =
        asStatusArray(result->items.at("header"));
    ASSERT_NE(header, nullptr);
    ASSERT_EQ(header->items.size(), 6u);
    EXPECT_EQ(asStatusString(header->items[0]), "time");
    EXPECT_EQ(asStatusString(header->items[5]), "direction");

    f.reactor.pause(f.reactor.monotonic() + 0.6);

    const StatusMap* params = lastBatchParams(*client);
    ASSERT_NE(params, nullptr) << "no batch notification delivered";
    const StatusList* rows = asStatusArray(params->items.at("data"));
    ASSERT_NE(rows, nullptr);
    EXPECT_GT(rows->items.size(), 0u);
    // Upstream trapq row: (time, duration, start_velocity, accel,
    // start_position[3], direction[3]).
    const StatusList* row = asStatusArray(rows->items[0]);
    ASSERT_NE(row, nullptr);
    EXPECT_EQ(row->items.size(), 6u);
    const StatusList* sp = asStatusArray(row->items[4]);
    const StatusList* dr = asStatusArray(row->items[5]);
    ASSERT_NE(sp, nullptr);
    ASSERT_NE(dr, nullptr);
    EXPECT_EQ(sp->items.size(), 3u);
    EXPECT_EQ(dr->items.size(), 3u);
}

TEST(MotionReportBulk, UnknownMuxValueIsWebRequestError)
{
    FmFixture f(baseConfig());
    f.printer->sendEvent("klippy:connect");
    auto* wh = dynamic_cast<Webhooks*>(
        f.printer->lookupObject("webhooks").get());
    ASSERT_NE(wh, nullptr);

    auto client = std::make_shared<FakeWebhookClient>(3);
    auto resp = wh->handleRequest(
        client, "motion_report/dump_trapq", nameParams("bogus_trapq"),
        statusInt(3));
    ASSERT_TRUE(resp.has_value());
    ASSERT_TRUE(resp->items.count("error"));
    const StatusMap* err = asStatusObject(resp->items.at("error"));
    ASSERT_NE(err, nullptr);
    EXPECT_EQ(asStatusString(err->items.at("error")), "WebRequestError");
    EXPECT_NE(asStatusString(err->items.at("message")).find("bogus_trapq"),
              std::string::npos);
}
