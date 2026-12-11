// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_steppers_rails.cpp
 * @brief Tests for KLIPPY-031 — klippy/stepper.py rails (GenericPrinterRail,
 *        LookupRail/LookupMultiRail, PrinterStepper) and the cartesian/none
 *        kinematics ports, including the motion support modules they load
 *        (motion_queuing, stepper_enable, force_move, motion_report,
 *        query_endstops).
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
#include "tether/klipper/host/ForceMove.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/MotionReport.hpp"
#include "tether/klipper/host/MotionSupport.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuClockSync.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/PrinterStepper.hpp"
#include "tether/klipper/host/QueryEndstops.hpp"
#include "tether/klipper/host/Rail.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/StepperEnable.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/host/Webhooks.hpp"
#include "tether/klipper/motion/Move.hpp"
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

/// One [stepper_<axis>] section body.  Pins are unique per axis so
/// lookupPin's multi-use check does not fire.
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

/// Minimal cartesian printer config (unconnected MCU — config commands
/// are only queued for connect).
std::string cartesianConfig(const std::string& toolheadExtra = "")
{
    return std::string(
               "[mcu]\nserial = /tmp/klipper_kin_test\n\n"
               "[toolhead]\n"
               "kinematics = cartesian\n"
               "max_velocity = 100\n"
               "max_accel = 1000\n"
               "max_z_velocity = 10\n"
               "max_z_accel = 100\n") +
           toolheadExtra + "\n" + stepperSection('x', 0) +
           stepperSection('y', 2) + stepperSection('z', 4);
}

struct KinFixture {
    explicit KinFixture(const std::string& config)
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

    std::shared_ptr<ToolHead> makeToolHead()
    {
        ConfigWrapper cfg = section("toolhead");
        auto th = std::make_shared<ToolHead>(cfg);
        printer->addObject("toolhead", th);
        return th;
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

/// Fake upstream toolhead.HomingState — records home_rails calls.
struct FakeHomingState : HomingState {
    std::vector<int> axesToHome{0, 1, 2};
    struct Call {
        std::vector<GenericPrinterRail*> rails;
        std::vector<std::optional<double>> forcePos;
        std::vector<std::optional<double>> homePos;
    };
    std::vector<Call> calls;

    std::vector<int> getAxes() const override { return axesToHome; }
    Task<void> homeRails(std::vector<GenericPrinterRail*> rails,
                         const std::vector<std::optional<double>>& forcePos,
                         const std::vector<std::optional<double>>& homePos)
        override
    {
        calls.push_back({std::move(rails), forcePos, homePos});
        co_return;
    }
};

/// Build a minimal MoveContext for direct check_move tests.
MoveContext testMoveContext()
{
    MoveContext ctx;
    ctx.maxVelocity = 100.;
    ctx.maxAccel = 1000.;
    ctx.junctionDeviation = 0.;
    ctx.mcrPseudoAccel = 0.;
    return ctx;
}

/// XYZ(+1 extra) move from `from` to `to` at `speed`.
Move makeMove(const MoveContext& ctx, const std::vector<double>& from,
              const std::vector<double>& to, double speed = 50.)
{
    return Move(ctx, from, to, speed);
}

std::vector<double> pos4(double x, double y, double z, double e = 0.)
{
    return {x, y, z, e};
}

} // namespace

// ---------------------------------------------------------------------------
// Support modules load through the registry
// ---------------------------------------------------------------------------

TEST(StepperRailModules, SupportModulesRegisteredAndShared)
{
    KinFixture f(cartesianConfig());
    // Constructing one stepper pulls in all three registrars.
    ConfigWrapper sx = f.section("stepper_x");
    auto stepper = PrinterStepper(sx);

    EXPECT_NE(f.printer->lookupObject("motion_queuing", nullptr), nullptr);
    EXPECT_NE(f.printer->lookupObject("stepper_enable", nullptr), nullptr);
    EXPECT_NE(f.printer->lookupObject("force_move", nullptr), nullptr);
    EXPECT_NE(f.printer->lookupObject("motion_report", nullptr), nullptr);

    // stepper_enable tracks the stepper; force_move/motion_report know it.
    auto* se = dynamic_cast<PrinterStepperEnable*>(
        f.printer->lookupObject("stepper_enable", nullptr).get());
    ASSERT_NE(se, nullptr);
    EXPECT_NO_THROW(se->lookupEnable(stepper->getName()));

    auto* fm = dynamic_cast<ForceMove*>(
        f.printer->lookupObject("force_move", nullptr).get());
    ASSERT_NE(fm, nullptr);
    EXPECT_NO_THROW(fm->lookupStepper(stepper->getName()));
}

// ---------------------------------------------------------------------------
// MCUStepper position math
// ---------------------------------------------------------------------------

TEST(StepperPositionMath, StepDistanceAndRoundTrip)
{
    KinFixture f(cartesianConfig());
    ConfigWrapper sx = f.section("stepper_x");
    auto stepper = PrinterStepper(sx);

    // rotation_distance=40, steps_per_rotation=200*16*1=3200
    auto [rotDist, stepsPerRot] = stepper->getRotationDistance();
    EXPECT_DOUBLE_EQ(rotDist, 40.);
    EXPECT_DOUBLE_EQ(stepsPerRot, 3200.);
    EXPECT_DOUBLE_EQ(stepper->getStepDist(), 40. / 3200.);

    // mcu position <-> commanded position round trip (cmd on a step
    // boundary so the nearest-step rounding is exact).
    const double cmd = 12.35; // 988 * 0.0125
    const int64_t mcuPos = stepper->getMcuPosition(cmd);
    EXPECT_EQ(mcuPos, 988);
    EXPECT_NEAR(stepper->mcuToCommandedPosition(mcuPos), cmd, 1e-9);
}

TEST(StepperPositionMath, DirPinMustShareStepperMcu)
{
    KinFixture f(std::string(
        "[mcu]\nserial = /tmp/kin_test\n\n"
        "[stepper_x]\n"
        "step_pin = mcu:PC0\n"
        "dir_pin = bogus:PC1\n"
        "rotation_distance = 40\n"
        "microsteps = 16\n"
        "full_steps_per_rotation = 200\n"
        "endstop_pin = mcu:PC10\n"
        "position_min = 0\n"
        "position_max = 200\n"
        "position_endstop = 0\n"
        "homing_positive_dir = false\n"));
    ConfigWrapper sx = f.section("stepper_x");
    EXPECT_THROW(PrinterStepper(sx), PinError);
}

// ---------------------------------------------------------------------------
// Rail config validation (upstream config_error paths)
// ---------------------------------------------------------------------------

TEST(RailConfig, PositionEndstopOutsideRangeIsError)
{
    // position_endstop=250 is beyond position_max=200.
    std::string cfgText = std::string("[mcu]\nserial = /tmp/kin_test\n\n") +
                          stepperSection('x', 0);
    const auto pos = cfgText.find("position_endstop = 0");
    cfgText.replace(pos, 20, "position_endstop = 250");

    KinFixture f(cfgText);
    ConfigWrapper cfg = f.section("stepper_x");
    EXPECT_THROW(LookupRail(cfg), ConfigError);
}

TEST(RailConfig, HomingPositiveDirInferenceFailure)
{
    // Endstop in the middle half of the axis -> cannot infer direction.
    std::string cfgText = std::string("[mcu]\nserial = /tmp/kin_test\n\n") +
                          stepperSection('x', 0);
    const auto pos = cfgText.find("position_endstop = 0");
    cfgText.replace(pos, 20, "position_endstop = 100");
    const auto hpd = cfgText.find("homing_positive_dir = false");
    cfgText.erase(hpd, 27);

    KinFixture f(cfgText);
    ConfigWrapper cfg = f.section("stepper_x");
    EXPECT_THROW(LookupRail(cfg), ConfigError);
}

TEST(RailConfig, HomingPositiveDirContradictsEndstop)
{
    // positive_dir=true requires the endstop away from position_min.
    std::string cfgText = std::string("[mcu]\nserial = /tmp/kin_test\n\n") +
                          stepperSection('x', 0);
    const auto hpd = cfgText.find("homing_positive_dir = false");
    cfgText.replace(hpd, 27, "homing_positive_dir = true");

    KinFixture f(cfgText);
    ConfigWrapper cfg = f.section("stepper_x");
    EXPECT_THROW(LookupRail(cfg), ConfigError);
}

TEST(RailConfig, FullStepsPerRotationMustDivideByFour)
{
    std::string cfgText = std::string("[mcu]\nserial = /tmp/kin_test\n\n") +
                          stepperSection('x', 0);
    const auto pos =
        cfgText.find("full_steps_per_rotation = 200");
    cfgText.replace(pos, 29, "full_steps_per_rotation = 201");

    KinFixture f(cfgText);
    ConfigWrapper cfg = f.section("stepper_x");
    EXPECT_THROW(LookupRail(cfg), ConfigError);
}

TEST(RailConfig, MissingEndstopPinIsError)
{
    std::string cfgText = std::string("[mcu]\nserial = /tmp/kin_test\n\n") +
                          stepperSection('x', 0);
    const auto pos = cfgText.find("endstop_pin = mcu:PC8\n");
    cfgText.erase(pos, 21);

    KinFixture f(cfgText);
    ConfigWrapper cfg = f.section("stepper_x");
    EXPECT_THROW(LookupRail(cfg), ConfigError);
}

TEST(RailConfig, SharedEndstopRequiresSamePolarity)
{
    // Primary endstop mcu:PC10; second rail stepper overrides with
    // inverted pin -> upstream shared-endstop polarity error.
    std::string cfgText = std::string("[mcu]\nserial = /tmp/kin_test\n\n") +
                          stepperSection('x', 0) +
                          "[stepper_x1]\n"
                          "step_pin = mcu:PC20\n"
                          "dir_pin = mcu:PC21\n"
                          "rotation_distance = 40\n"
                          "microsteps = 16\n"
                          "full_steps_per_rotation = 200\n"
                          "endstop_pin = !mcu:PC8\n";
    KinFixture f(cfgText);
    ConfigWrapper cfg = f.section("stepper_x");
    EXPECT_THROW(LookupMultiRail(cfg), ConfigError);
}

TEST(RailConfig, MultiRailAccumulatesSteppers)
{
    std::string cfgText = std::string("[mcu]\nserial = /tmp/kin_test\n\n") +
                          stepperSection('x', 0) +
                          "[stepper_x1]\n"
                          "step_pin = mcu:PC20\n"
                          "dir_pin = mcu:PC21\n"
                          "rotation_distance = 40\n"
                          "microsteps = 16\n"
                          "full_steps_per_rotation = 200\n";
    KinFixture f(cfgText);
    ConfigWrapper cfg = f.section("stepper_x");
    auto rail = LookupMultiRail(cfg);
    EXPECT_EQ(rail->getSteppers().size(), 2u);
    EXPECT_EQ(rail->getEndstops().size(), 1u); // shared endstop
}

// ---------------------------------------------------------------------------
// Cartesian kinematics
// ---------------------------------------------------------------------------

TEST(CartesianKinematics, BuildsRailsAndSteppers)
{
    KinFixture f(cartesianConfig());
    auto th = f.makeToolHead();
    auto* kin = th->getKinematics();
    ASSERT_NE(kin, nullptr);
    EXPECT_EQ(kin->getSteppers().size(), 3u);
    EXPECT_EQ(kin->rails().size(), 3u);
    EXPECT_EQ(kin->rails()[0]->name(), "stepper_x");
    EXPECT_EQ(kin->rails()[1]->name(), "stepper_y");
    EXPECT_EQ(kin->rails()[2]->name(), "stepper_z");

    // Support modules saw the steppers.
    auto* mr = dynamic_cast<PrinterMotionReport*>(
        f.printer->lookupObject("motion_report", nullptr).get());
    ASSERT_NE(mr, nullptr);
    EXPECT_EQ(mr->steppers().size(), 3u);
}

TEST(CartesianKinematics, StartsUnhomedAndRejectsMoves)
{
    KinFixture f(cartesianConfig());
    auto th = f.makeToolHead();
    auto* kin = th->getKinematics();

    auto status = kin->getStatus(0.);
    auto* homed = std::get_if<std::string>(
        &status.items.at("homed_axes").data);
    ASSERT_NE(homed, nullptr);
    EXPECT_EQ(*homed, "");

    // Any kinematic move before homing -> "Must home axis first".
    MoveContext ctx = testMoveContext();
    Move mv = makeMove(ctx, pos4(0, 0, 0), pos4(10, 0, 0));
    EXPECT_THROW(kin->checkMove(mv), CommandError);
}

TEST(CartesianKinematics, SetPositionMarksAxesHomed)
{
    KinFixture f(cartesianConfig());
    auto th = f.makeToolHead();
    auto* kin = th->getKinematics();

    kin->setPosition({10., 20., 30., 0.}, "xyz");
    auto status = kin->getStatus(0.);
    auto* homed = std::get_if<std::string>(
        &status.items.at("homed_axes").data);
    ASSERT_NE(homed, nullptr);
    EXPECT_EQ(*homed, "xyz");

    // In-range move passes; out-of-range throws plain move error.
    MoveContext ctx = testMoveContext();
    Move ok = makeMove(ctx, pos4(10, 20, 30), pos4(50, 60, 30));
    EXPECT_NO_THROW(kin->checkMove(ok));

    Move bad = makeMove(ctx, pos4(10, 20, 30), pos4(250, 60, 30));
    EXPECT_THROW(kin->checkMove(bad), CommandError);
}

TEST(CartesianKinematics, ClearHomingStateResetsLimits)
{
    KinFixture f(cartesianConfig());
    auto th = f.makeToolHead();
    auto* kin = th->getKinematics();

    kin->setPosition({10., 20., 30., 0.}, "xyz");
    kin->clearHomingState("x");
    auto status = kin->getStatus(0.);
    auto* homed = std::get_if<std::string>(
        &status.items.at("homed_axes").data);
    ASSERT_NE(homed, nullptr);
    EXPECT_EQ(*homed, "yz");

    // X move rejected again (unhomed), Y move still allowed.
    MoveContext ctx = testMoveContext();
    Move badX = makeMove(ctx, pos4(10, 20, 30), pos4(50, 20, 30));
    EXPECT_THROW(kin->checkMove(badX), CommandError);
    Move okY = makeMove(ctx, pos4(10, 20, 30), pos4(10, 60, 30));
    EXPECT_NO_THROW(kin->checkMove(okY));
}

TEST(CartesianKinematics, ZMoveScalesVelocityByZRatio)
{
    KinFixture f(cartesianConfig());
    auto th = f.makeToolHead();
    auto* kin = th->getKinematics();
    kin->setPosition({10., 20., 30., 0.}, "xyz");

    // Pure Z move: z_ratio = move_d / |axes_d[2]| = 1 -> limits apply
    // directly (max_z_velocity=10, max_z_accel=100).  limit_speed
    // tightens max_cruise_v2 / accel / min_move_t.
    MoveContext ctx = testMoveContext();
    Move mv = makeMove(ctx, pos4(10, 20, 30), pos4(10, 20, 60), 100.);
    ASSERT_DOUBLE_EQ(mv.maxCruiseV2, 10000.); // 100 mm/s ^2
    kin->checkMove(mv);
    EXPECT_DOUBLE_EQ(mv.maxCruiseV2, 100.); // capped at max_z_velocity
    EXPECT_DOUBLE_EQ(mv.accel, 100.);       // capped at max_z_accel
}

TEST(CartesianKinematics, HomeComputesForcePositions)
{
    KinFixture f(cartesianConfig());
    auto th = f.makeToolHead();
    auto* kin = th->getKinematics();

    FakeHomingState hs;
    kin->home(hs);
    ASSERT_EQ(hs.calls.size(), 3u);

    // X rail: endstop=0, min=0, max=200, positive_dir=false ->
    // forcepos = endstop + 1.5*(max-endstop) = 300.
    EXPECT_EQ(hs.calls[0].rails.size(), 1u);
    EXPECT_EQ(hs.calls[0].rails[0]->name(), "stepper_x");
    ASSERT_TRUE(hs.calls[0].forcePos[0].has_value());
    EXPECT_DOUBLE_EQ(*hs.calls[0].forcePos[0], 300.);
    ASSERT_TRUE(hs.calls[0].homePos[0].has_value());
    EXPECT_DOUBLE_EQ(*hs.calls[0].homePos[0], 0.);

    // Each call homes exactly one axis index.
    for (size_t i = 0; i < 3; ++i) {
        const size_t axis = i;
        EXPECT_TRUE(hs.calls[i].homePos[axis].has_value());
        EXPECT_FALSE(hs.calls[i].homePos[(axis + 1) % 3].has_value());
    }
}

TEST(CartesianKinematics, CalcPositionUsesRailNames)
{
    KinFixture f(cartesianConfig());
    auto th = f.makeToolHead();
    auto* kin = th->getKinematics();

    StepperPositions sp;
    sp["stepper_x"] = 1.5;
    sp["stepper_y"] = 2.5;
    sp["stepper_z"] = 3.5;
    tether::klipper::host::Coord pos = kin->calcPosition(sp);
    ASSERT_EQ(pos.size(), 3u);
    EXPECT_DOUBLE_EQ(pos[0], 1.5);
    EXPECT_DOUBLE_EQ(pos[1], 2.5);
    EXPECT_DOUBLE_EQ(pos[2], 3.5);
}

TEST(CartesianKinematics, DualCarriageSectionIsConfigError)
{
    KinFixture f(cartesianConfig("[dual_carriage]\naxis = x\n"));
    ConfigWrapper cfg = f.section("toolhead");
    EXPECT_THROW(std::make_shared<ToolHead>(cfg), ConfigError);
}

// ---------------------------------------------------------------------------
// None kinematics
// ---------------------------------------------------------------------------

TEST(NoneKinematics, NoRailsAndPermissiveMoves)
{
    KinFixture f(std::string(
        "[mcu]\nserial = /tmp/klipper_kin_test\n\n"
        "[toolhead]\n"
        "kinematics = none\n"
        "max_velocity = 100\n"
        "max_accel = 1000\n"));
    auto th = f.makeToolHead();
    auto* kin = th->getKinematics();
    ASSERT_NE(kin, nullptr);
    EXPECT_TRUE(kin->getSteppers().empty());
    EXPECT_TRUE(kin->rails().empty());

    auto status = kin->getStatus(0.);
    auto* homed = std::get_if<std::string>(
        &status.items.at("homed_axes").data);
    ASSERT_NE(homed, nullptr);
    EXPECT_EQ(*homed, "");

    // check_move is a no-op even for huge moves.
    MoveContext ctx = testMoveContext();
    Move mv = makeMove(ctx, pos4(0, 0, 0), pos4(1e6, 1e6, 1e6));
    EXPECT_NO_THROW(kin->checkMove(mv));
}

// ---------------------------------------------------------------------------
// Unknown kinematics name
// ---------------------------------------------------------------------------

TEST(KinematicsRegistry, UnknownNameIsConfigError)
{
    KinFixture f(std::string(
        "[mcu]\nserial = /tmp/klipper_kin_test\n\n"
        "[toolhead]\n"
        "kinematics = bogus_kin\n"
        "max_velocity = 100\n"
        "max_accel = 1000\n"));
    ConfigWrapper cfg = f.section("toolhead");
    EXPECT_THROW(std::make_shared<ToolHead>(cfg), ConfigError);
}
