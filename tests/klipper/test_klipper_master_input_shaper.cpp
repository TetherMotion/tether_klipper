// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_master_input_shaper.cpp
 * @brief KLIPPY-049 — master [input_shaper] object: stepper-kinematics
 *        wrapping on klippy:connect, SET_INPUT_SHAPER report/update
 *        ordering, enable/disable, and error paths.  Verifies against
 *        upstream klippy/extras/input_shaper.py + kin_shaper.c.
 */

#include <gtest/gtest.h>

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
#include "tether/klipper/host/InputShaper.hpp"
#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuClockSync.hpp"
#include "tether/klipper/host/MotionSupport.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/StepperEnable.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/host/Webhooks.hpp"
#include "tether/klipper/motion/InputShaperKinematics.hpp"
#include "tether/klipper/motion/IterSolve.hpp"
#include "tether/klipper/motion/MotionQueuing.hpp"
#include "tether/klipper/transport/LoopbackTransport.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;
using namespace tether::klipper::motion;

namespace {

constexpr double kFreq = 180000000.0;

/// Deterministic clock sync (print time frozen at 0 — upstream
/// fileoutput debug-mode behavior).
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

/// Cartesian toolhead + force_move (stepper lookup) + input_shaper.
std::string baseConfig(const std::string& shaperSection)
{
    return std::string(
               "[mcu]\nserial = /tmp/klipper_is_test\n\n"
               "[printer]\n"
               "kinematics = cartesian\n"
               "max_velocity = 100\n"
               "max_accel = 1000\n"
               "max_z_velocity = 10\n"
               "max_z_accel = 100\n\n"
               "[force_move]\n"
               "enable_force_move = True\n\n"
               "[stepper_enable]\n") +
           stepperSection('x', 0) + stepperSection('y', 2) +
           stepperSection('z', 4) + shaperSection;
}

struct IsFixture {
    explicit IsFixture(const std::string& config)
    {
        args.debugoutput = "/tmp/klipper_is_dbg";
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

        ConfigWrapper rootCfg = rootSection();
        if (printer->moduleRegistry().hasModule("gcode_move"))
            printer->loadObject(rootCfg, "gcode_move");
        for (const auto& s : fileconfig_.sections()) {
            if (s == "input_shaper")
                printer->loadObject(rootCfg, s);
            else if (s.rfind("manual_stepper ", 0) == 0)
                printer->loadObject(rootCfg, s);
        }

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

    void connect()
    {
        printer->sendEvent("klippy:connect");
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

    InputShaper* inputShaper()
    {
        return dynamic_cast<InputShaper*>(
            printer->lookupObject("input_shaper").get());
    }

    std::vector<MCUStepper*> toolheadSteppers()
    {
        return toolhead_->getKinematics()->getSteppers();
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

TEST(InputShaperMaster, WrapsSteppersOnConnect)
{
    IsFixture f(baseConfig(
        "[input_shaper]\n"
        "shaper_type = mzv\n"
        "shaper_freq_x = 50\n"
        "shaper_freq_y = 50\n"
        "shaper_freq_z = 50\n"
        "damping_ratio_x = 0.1\n"
        "damping_ratio_y = 0.1\n"
        "damping_ratio_z = 0.1\n"));
    ASSERT_NE(f.inputShaper(), nullptr);

    // Snapshot the original kinematics before klippy:connect wraps them.
    std::vector<StepperKinematics*> orig;
    for (MCUStepper* s : f.toolheadSteppers())
        orig.push_back(s->getStepperKinematics());
    ASSERT_EQ(orig.size(), 3u);

    f.connect();

    int axisIdx = 0;
    for (MCUStepper* s : f.toolheadSteppers()) {
        StepperKinematics* sk = s->getStepperKinematics();
        ASSERT_NE(sk, orig[axisIdx]) << "stepper " << axisIdx
                                     << " kinematics not wrapped";
        auto* isk = static_cast<InputShaperKinematics*>(sk);
        EXPECT_EQ(isk->origSk, orig[axisIdx]);
        // mzv -> 3 pulses on the stepper's own axis only.
        EXPECT_EQ(isk->sp[axisIdx].numPulses, 3);
        for (int a = 0; a < 3; ++a)
            if (a != axisIdx)
                EXPECT_EQ(isk->sp[a].numPulses, 0);
        // note_generation_time -> nonzero scan window for shaped axis.
        EXPECT_GT(itersolveGetGenStepsPreActive(*sk), 0.);
        EXPECT_GT(itersolveGetGenStepsPostActive(*sk), 0.);
        ++axisIdx;
    }
}

TEST(InputShaperMaster, DisabledShaperLeavesKinematicsUnshaped)
{
    // No shaper_freq -> none shaper -> wrapped but zero pulses.
    IsFixture f(baseConfig("[input_shaper]\n"));
    ASSERT_NE(f.inputShaper(), nullptr);
    f.connect();
    for (MCUStepper* s : f.toolheadSteppers()) {
        StepperKinematics* sk = s->getStepperKinematics();
        auto* isk = static_cast<InputShaperKinematics*>(sk);
        EXPECT_EQ(isk->sp[0].numPulses + isk->sp[1].numPulses +
                      isk->sp[2].numPulses,
                  0);
        EXPECT_EQ(itersolveGetGenStepsPreActive(*sk), 0.);
        EXPECT_EQ(itersolveGetGenStepsPostActive(*sk), 0.);
    }
}

TEST(InputShaperMaster, ReportOrderMatchesUpstream)
{
    IsFixture f(baseConfig(
        "[input_shaper]\n"
        "shaper_type = mzv\n"
        "shaper_freq_x = 50\n"
        "shaper_freq_y = 50\n"
        "shaper_freq_z = 50\n"
        "damping_ratio_x = 0.1\n"
        "damping_ratio_y = 0.1\n"
        "damping_ratio_z = 0.1\n"));
    f.connect();
    f.out.clear();
    f.gcodeDispatch()->processCommands({"SET_INPUT_SHAPER"});
    ASSERT_FALSE(f.out.empty());
    std::string all;
    for (const auto& m : f.out)
        all += m + '\n';
    const std::string& line = all;
    // Upstream OrderedDict order: shaper_type, shaper_freq,
    // damping_ratio (NOT alphabetical StatusMap order).
    const size_t t = line.find("shaper_type_x:");
    const size_t fr = line.find("shaper_freq_x:");
    const size_t d = line.find("damping_ratio_x:");
    ASSERT_NE(t, std::string::npos);
    ASSERT_NE(fr, std::string::npos);
    ASSERT_NE(d, std::string::npos);
    EXPECT_LT(t, fr);
    EXPECT_LT(fr, d);
    EXPECT_NE(line.find("mzv"), std::string::npos);
    EXPECT_NE(line.find("50.000"), std::string::npos);
    EXPECT_NE(line.find("0.100000"), std::string::npos);
    // All three axes enabled -> x, y, z all reported.
    EXPECT_NE(line.find("shaper_type_y:"), std::string::npos);
    EXPECT_NE(line.find("shaper_type_z:"), std::string::npos);
}

TEST(InputShaperMaster, DisabledZAxisNotReported)
{
    // Only x/y configured -> z disabled -> upstream skips z in report.
    IsFixture f(baseConfig(
        "[input_shaper]\n"
        "shaper_type = mzv\n"
        "shaper_freq_x = 50\n"
        "shaper_freq_y = 50\n"
        "damping_ratio_x = 0.1\n"
        "damping_ratio_y = 0.1\n"));
    f.connect();
    f.out.clear();
    f.gcodeDispatch()->processCommands({"SET_INPUT_SHAPER"});
    ASSERT_FALSE(f.out.empty());
    std::string all;
    for (const auto& m : f.out)
        all += m + '\n';
    const std::string& line = all;
    EXPECT_NE(line.find("shaper_type_x:"), std::string::npos);
    EXPECT_NE(line.find("shaper_type_y:"), std::string::npos);
    EXPECT_EQ(line.find("shaper_type_z:"), std::string::npos);
}

TEST(InputShaperMaster, UpdateChangesShaperParams)
{
    IsFixture f(baseConfig(
        "[input_shaper]\n"
        "shaper_type = mzv\n"
        "shaper_freq_x = 50\n"
        "shaper_freq_y = 50\n"
        "shaper_freq_z = 50\n"
        "damping_ratio_x = 0.1\n"
        "damping_ratio_y = 0.1\n"
        "damping_ratio_z = 0.1\n"));
    f.connect();
    auto* is = f.inputShaper();
    ASSERT_NE(is, nullptr);
    MCUStepper* sx = f.toolheadSteppers().front();
    auto* isk =
        static_cast<InputShaperKinematics*>(sx->getStepperKinematics());
    ASSERT_EQ(isk->sp[0].numPulses, 3);
    const double tBefore = isk->sp[0].pulses[isk->sp[0].numPulses - 1].t;

    f.gcodeDispatch()->processCommands(
        {"SET_INPUT_SHAPER SHAPER_FREQ_X=40"});

    EXPECT_DOUBLE_EQ(is->getShapers()[0].params().shaperFreq(), 40.);
    // mzv pulse times scale ~1/freq: 50->40Hz stretches them 1.25x.
    EXPECT_NEAR(isk->sp[0].pulses[isk->sp[0].numPulses - 1].t,
                tBefore * 1.25, 1e-6);
    // y/z untouched by the X-scoped update.
    EXPECT_DOUBLE_EQ(is->getShapers()[1].params().shaperFreq(), 50.);
    EXPECT_DOUBLE_EQ(is->getShapers()[2].params().shaperFreq(), 50.);
}

TEST(InputShaperMaster, DisableEnableShaping)
{
    IsFixture f(baseConfig(
        "[input_shaper]\n"
        "shaper_type = mzv\n"
        "shaper_freq_x = 50\n"
        "shaper_freq_y = 50\n"
        "shaper_freq_z = 50\n"
        "damping_ratio_x = 0.1\n"
        "damping_ratio_y = 0.1\n"
        "damping_ratio_z = 0.1\n"));
    f.connect();
    auto* is = f.inputShaper();
    ASSERT_NE(is, nullptr);
    MCUStepper* sx = f.toolheadSteppers().front();
    auto* isk =
        static_cast<InputShaperKinematics*>(sx->getStepperKinematics());
    ASSERT_GT(isk->sp[0].numPulses, 0);
    ASSERT_GT(itersolveGetGenStepsPreActive(*sx->getStepperKinematics()),
              0.);

    is->disableShaping();
    EXPECT_EQ(isk->sp[0].numPulses, 0);
    EXPECT_EQ(itersolveGetGenStepsPreActive(*sx->getStepperKinematics()),
              0.);

    is->enableShaping();
    EXPECT_GT(isk->sp[0].numPulses, 0);
    EXPECT_GT(itersolveGetGenStepsPreActive(*sx->getStepperKinematics()),
              0.);
}

TEST(InputShaperMaster, CommandErrors)
{
    IsFixture f(baseConfig(
        "[input_shaper]\n"
        "shaper_type = mzv\n"
        "shaper_freq_x = 50\n"
        "shaper_freq_y = 50\n"
        "shaper_freq_z = 50\n"
        "damping_ratio_x = 0.1\n"
        "damping_ratio_y = 0.1\n"
        "damping_ratio_z = 0.1\n"));
    f.connect();
    auto* gcode = f.gcodeDispatch();

    // Unsupported shaper type -> gcmd.error.
    EXPECT_THROW(gcode->processCommands(
                     {"SET_INPUT_SHAPER SHAPER_TYPE_X=bogus"}, false),
                 CommandError);
    // shaper_freq minval=0.
    EXPECT_THROW(gcode->processCommands(
                     {"SET_INPUT_SHAPER SHAPER_FREQ_X=-5"}, false),
                 CommandError);
    // damping_ratio above shaper max (mzv max 0.99 is fine; use a
    // hypothetical over-max via named shaper is covered upstream —
    // instead verify the freq bound message path stays a CommandError).
    EXPECT_THROW(gcode->processCommands(
                     {"SET_INPUT_SHAPER SHAPER_TYPE_X=zv "
                      "DAMPING_RATIO_X=1.5"},
                     false),
                 CommandError);
}

TEST(InputShaperMaster, TetherExecutorAcceptsEnabledShaper)
{
    std::string cfg = baseConfig(
        "[input_shaper]\n"
        "shaper_type = mzv\n"
        "shaper_freq_x = 50\n"
        "shaper_freq_y = 50\n"
        "damping_ratio_x = 0.1\n"
        "damping_ratio_y = 0.1\n");
    const std::string needle = "kinematics = cartesian\n";
    const auto pos = cfg.find(needle);
    ASSERT_NE(pos, std::string::npos);
    cfg.insert(pos + needle.size(), "motion_executor = tether\n");

    IsFixture f(cfg);
    EXPECT_NO_THROW(f.connect());
}

TEST(InputShaperMaster, TetherExecutorAcceptsRuntimeShaperActivation)
{
    std::string cfg = baseConfig("[input_shaper]\n");
    const std::string needle = "kinematics = cartesian\n";
    const auto pos = cfg.find(needle);
    ASSERT_NE(pos, std::string::npos);
    cfg.insert(pos + needle.size(), "motion_executor = tether\n");

    IsFixture f(cfg);
    ASSERT_NO_THROW(f.connect());
    EXPECT_NO_THROW(f.gcodeDispatch()->processCommands(
        {"SET_INPUT_SHAPER SHAPER_FREQ_X=50"}, false));
}

TEST(InputShaperMaster, TetherExecutorDoesNotWrapSteppers)
{
    // The backend convolves the continuous trajectory itself; wrapping
    // the steppers in trapq-list convolution kinematics would shadow
    // the executor-native projection for no benefit.
    std::string cfg = baseConfig(
        "[input_shaper]\n"
        "shaper_type = mzv\n"
        "shaper_freq_x = 50\n"
        "shaper_freq_y = 50\n");
    const std::string needle = "kinematics = cartesian\n";
    const auto pos = cfg.find(needle);
    ASSERT_NE(pos, std::string::npos);
    cfg.insert(pos + needle.size(), "motion_executor = tether\n");

    IsFixture f(cfg);
    std::vector<StepperKinematics*> orig;
    for (MCUStepper* s : f.toolheadSteppers())
        orig.push_back(s->getStepperKinematics());
    ASSERT_EQ(orig.size(), 3u);

    ASSERT_NO_THROW(f.connect());

    int idx = 0;
    for (MCUStepper* s : f.toolheadSteppers()) {
        // Unchanged pointer: no InputShaperKinematics wrapper installed.
        EXPECT_EQ(s->getStepperKinematics(), orig[idx]);
        ++idx;
    }
}

} // namespace
