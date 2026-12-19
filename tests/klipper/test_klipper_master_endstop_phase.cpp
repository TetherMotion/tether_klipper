// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_master_endstop_phase.cpp
 * @brief KLIPPY-044 — endstop_phase E2E over the real-MCU loopback
 *        fixture: phase learning on first home, ENDSTOP_PHASE_CALIBRATE
 *        stats output, matching/mismatching trigger_phase configs, and
 *        the incorrect-phase homing failure path.
 */

#include <gtest/gtest.h>

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "master_mcu_fixture.hpp"

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/EndstopPhase.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/TmcComm.hpp"
#include "tether/klipper/host/TmcDriver.hpp"
#include "tether/klipper/host/TmcField.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;

namespace {

/// stepperSection variant with no retract: a single homing move whose
/// trigger position is deterministic when the emu fires the endstop
/// after a fixed step count (defaultTriggerSteps).
std::string stepperSectionNoRetract(char axis, int pinBase)
{
    std::string s = stepperSection(axis, pinBase);
    const auto pos = s.find("homing_retract_dist = 2");
    if (pos != std::string::npos)
        s.replace(pos, std::string("homing_retract_dist = 2").size(),
                  "homing_retract_dist = 0");
    return s;
}

std::string phaseConfig(const std::string& stepperXExtra = "")
{
    return std::string(
               "[mcu]\nserial = /tmp/klipper_homing_test\n\n"
               "[printer]\n"
               "kinematics = cartesian\n"
               "max_velocity = 200\n"
               "max_accel = 2000\n"
               "max_z_velocity = 50\n"
               "max_z_accel = 200\n") +
           stepperSectionNoRetract('x', 0) + stepperSection('y', 2) +
           stepperSection('z', 4) +
           "[endstop_phase]\n" +
           "[endstop_phase stepper_x]\n" + stepperXExtra;
}

struct PhaseFixture {
    explicit PhaseFixture(const std::string& stepperXExtra = "")
        : f(phaseConfig(stepperXExtra),
            [](ModuleRegistry& reg) {
                registerEndstopPhaseModule(reg);
            })
    {
        // ENDSTOP_PHASE_CALIBRATE writes through configfile.autosave.
        f.printer->addObject(
            "configfile",
            std::make_shared<PrinterConfig>(f.printer.get()));
        f.toolhead = f.makeToolHead(
            {"endstop_phase", "endstop_phase stepper_x"});
        // Fire the X endstop after a fixed number of steps so the
        // recorded trigger MCU position — and therefore the computed
        // phase — is identical across fixture instances.
        f.emu_->defaultTriggerSteps = 2000;
        f.printer->sendEvent("klippy:ready");
        f.pump(0.01);
    }

    void g28xRaw()
    {
        auto* gcode = dynamic_cast<GcodeDispatch*>(
            f.printer->lookupObject("gcode", nullptr).get());
        ASSERT_NE(gcode, nullptr);
        gcode->processCommands({"G28 X"}, false);
    }

    void g28x()
    {
        g28xRaw();
        f.runUntil([&]() {
            auto st = f.toolhead->getKinematics()->getStatus(0.);
            auto* s = std::get_if<std::string>(
                &st.items.at("homed_axes").data);
            auto* ph = dynamic_cast<PrinterHoming*>(
                f.printer->lookupObject("homing", nullptr).get());
            const bool busy = ph && ph->homingBusy();
            return !busy && s && s->find('x') != std::string::npos;
        });
        f.pump(0.05);
    }

    std::string output;
    void captureOutput()
    {
        auto* gcode = dynamic_cast<GcodeDispatch*>(
            f.printer->lookupObject("gcode", nullptr).get());
        ASSERT_NE(gcode, nullptr);
        gcode->registerOutputHandler(
            [&](const std::string& msg) { output += msg; });
    }

    /// last_home.stepper_x.phase from the EndstopPhases status object.
    int lastPhase()
    {
        auto* ep = dynamic_cast<EndstopPhases*>(
            f.printer->lookupObject("endstop_phase", nullptr).get());
        EXPECT_NE(ep, nullptr);
        if (!ep)
            return -1;
        StatusMap st = ep->getStatus(0.);
        const StatusMap* lastHome =
            asObject(st.items.at("last_home"));
        if (!lastHome)
            return -1;
        auto it = lastHome->items.find("stepper_x");
        if (it == lastHome->items.end())
            return -1;
        const StatusMap* entry = asObject(it->second);
        if (!entry)
            return -1;
        auto pit = entry->items.find("phase");
        if (pit == entry->items.end())
            return -1;
        const auto* iv = std::get_if<int64_t>(&pit->second.data);
        return iv ? static_cast<int>(*iv) : -1;
    }

    static const StatusMap* asObject(const StatusValue& v)
    {
        const auto* p =
            std::get_if<std::unique_ptr<StatusMap>>(&v.data);
        return p ? p->get() : nullptr;
    }

    HomingFixture f;
};

} // namespace

TEST(EndstopPhase, FirstHomeLearnsPhaseAndCalibrates)
{
    PhaseFixture fx;
    fx.captureOutput();

    fx.g28x();
    const int phase = fx.lastPhase();
    ASSERT_GE(phase, 0) << "no phase recorded for stepper_x";
    ASSERT_LT(phase, 64); // microsteps=16 -> phases = 16*4 = 64

    // ENDSTOP_PHASE_CALIBRATE STEPPER=stepper_x reports stats and
    // writes trigger_phase through configfile autosave.
    auto* gcode = dynamic_cast<GcodeDispatch*>(
        fx.f.printer->lookupObject("gcode", nullptr).get());
    ASSERT_NE(gcode, nullptr);
    gcode->processCommands({"ENDSTOP_PHASE_CALIBRATE STEPPER=stepper_x"},
                           false);
    fx.f.pump(0.05);

    const std::string expect =
        "stepper_x: trigger_phase=" + std::to_string(phase) + "/64";
    EXPECT_NE(fx.output.find(expect), std::string::npos)
        << "output was: " << fx.output;
    EXPECT_NE(fx.output.find("SAVE_CONFIG"), std::string::npos);
}

TEST(EndstopPhase, CalibrateWithoutStepperReportsStats)
{
    PhaseFixture fx;
    fx.captureOutput();

    // No homing yet -> no tracking data.
    auto* gcode = dynamic_cast<GcodeDispatch*>(
        fx.f.printer->lookupObject("gcode", nullptr).get());
    ASSERT_NE(gcode, nullptr);
    gcode->processCommands({"ENDSTOP_PHASE_CALIBRATE"}, false);
    fx.f.pump(0.05);
    EXPECT_NE(fx.output.find("No steppers found"), std::string::npos)
        << "output was: " << fx.output;

    // After homing, bare ENDSTOP_PHASE_CALIBRATE reports per-stepper
    // stats for primary steppers.
    fx.output.clear();
    fx.g28x();
    gcode->processCommands({"ENDSTOP_PHASE_CALIBRATE"}, false);
    fx.f.pump(0.05);
    EXPECT_NE(fx.output.find("trigger_phase="), std::string::npos)
        << "output was: " << fx.output;
}

TEST(EndstopPhase, RehomeWithinAccuracyAppliesCorrection)
{
    // No trigger_phase: the first home learns the phase; a second
    // home measures again and — because the emu trigger position
    // jitters by a few steps — applies a small phase correction
    // (delta * step_dist) instead of failing.
    PhaseFixture fx;
    fx.g28x();
    const int phase1 = fx.lastPhase();
    ASSERT_GE(phase1, 0);
    const double pos1 = fx.f.toolhead->getPosition()[0];

    fx.g28x();
    const int phase2 = fx.lastPhase();
    ASSERT_GE(phase2, 0);

    // Both homes succeeded; positions stay near the endstop.  The
    // second home's stepper adjustment is delta*step_dist where
    // |delta| <= endstop_phase_accuracy (=31 for microsteps=16), so
    // the shift is bounded by ~0.4mm.
    const double pos2 = fx.f.toolhead->getPosition()[0];
    EXPECT_NEAR(pos2, pos1, 0.4);
    EXPECT_NEAR(pos2, 0., 0.5);
}

TEST(EndstopPhase, TightAccuracyRejectsPhaseDrift)
{
    // endstop_accuracy=0.001mm -> accuracy=1 step: any measured phase
    // more than 1 step away from the learned one is a command error.
    // The emu trigger jitters by ~10 steps, so the re-home must fail.
    PhaseFixture fx("endstop_accuracy = 0.001\n");
    fx.captureOutput();
    fx.g28x(); // learns the phase (first home never errors)
    fx.output.clear();

    // Retry a few times: the drift is ~always >1 step, but guard
    // against a freak exact-match.  Failed homes never mark x homed,
    // so wait on the error output rather than homed_axes.
    for (int i = 0; i < 3 &&
                    fx.output.find("incorrect phase") ==
                        std::string::npos;
         ++i) {
        fx.g28xRaw();
        fx.f.runUntil([&]() {
            return fx.output.find("incorrect phase") !=
                   std::string::npos;
        }, 20000);
    }
    EXPECT_NE(fx.output.find("incorrect phase"), std::string::npos)
        << "output was: " << fx.output;
}

TEST(EndstopPhase, OppositeConfiguredPhaseFails)
{
    // Learn the phase cluster center, then configure the opposite
    // phase (delta~32) with tight accuracy — deterministic failure.
    int phase = -1;
    {
        PhaseFixture learn;
        learn.g28x();
        phase = learn.lastPhase();
        ASSERT_GE(phase, 0);
    }

    const int opposite = (phase + 32) % 64;
    PhaseFixture fx("trigger_phase = " + std::to_string(opposite) +
                        "/64\n"
                        "endstop_accuracy = 0.001\n");
    fx.captureOutput();
    fx.g28xRaw();
    fx.f.runUntil([&]() {
        return fx.output.find("incorrect phase") != std::string::npos;
    }, 20000);
    fx.f.pump(0.1);

    EXPECT_NE(fx.output.find("incorrect phase"), std::string::npos)
        << "output was: " << fx.output;
    // Homing aborted: x must not be marked homed.
    auto st = fx.f.toolhead->getKinematics()->getStatus(0.);
    auto* s = std::get_if<std::string>(
        &st.items.at("homed_axes").data);
    if (s)
        EXPECT_EQ(s->find('x'), std::string::npos);
}

// ---------------------------------------------------------------------------
// TMC phase-offset parity (upstream endstop_phase.py lookup_tmc /
// calc_phase).  A stats_only PhaseCalc has no configured phase count;
// upstream adopts the TMC driver's get_phase_offset()[1] and allocates
// history, and calc_phase queries get_phase_offset() live — an unknown
// MCU offset is a command error unless debugoutput is set.
// ---------------------------------------------------------------------------

namespace {

/// Minimal TmcDevice fake — mirrors FakeTmcDevice in
/// test_klipper_tmc_master.cpp (driver constructors only touch the
/// fields cache; register reads return 0).
class FakeTmcDevice : public TmcDevice {
public:
    explicit FakeTmcDevice(std::shared_ptr<TmcFieldHelper> fields)
        : fields_(std::move(fields))
    {
    }

    TmcFieldHelper& fields() override { return *fields_; }
    const std::map<std::string, uint32_t>& nameToReg() const override
    {
        return regs_;
    }
    const std::string& name() const override { return name_; }

    Task<TmcRegRaw> getRegisterRaw(std::string) override
    {
        TmcRegRaw raw;
        raw.data = 0;
        co_return raw;
    }
    Task<void> setRegister(std::string, uint32_t,
                           std::optional<double>) override
    {
        co_return;
    }
    std::optional<double> tmcFrequency() const override
    {
        return 12000000.;
    }
    Mcu* getMcu() override { return nullptr; }

private:
    std::shared_ptr<TmcFieldHelper> fields_;
    std::map<std::string, uint32_t> regs_ = {
        {"IHOLD_IRUN", 0x10}, {"GLOBALSCALER", 0x0B},
        {"CHOPCONF", 0x6C},   {"DRV_CONF", 0x0A},
        {"SGCSCONF", 0xC},    {"DRVCONF", 0xE},
    };
    std::string name_ = "stepper_x";
};

/// Field tables covering every register the driver constructors write
/// (mirrors fakeFields() in test_klipper_tmc_master.cpp; no DRV_STATUS so
/// TmcStallguardDump stays inactive).
TmcFieldHelper::AllFields epTmcFields()
{
    return {
        {"IHOLD_IRUN",
         {{"ihold", 0x1f}, {"irun", 0x1f << 8},
          {"iholddelay", 0x0f << 16}}},
        {"GLOBALSCALER", {{"globalscaler", 0xff}}},
        {"CHOPCONF",
         {{"vsense", 0x01 << 17}, {"mres", 0x0f << 24},
          {"intpol", 0x01 << 28}}},
        {"DRV_CONF", {{"current_range", 0x03}}},
        {"SGCSCONF", {{"cs", 0x1f}, {"sgt", 0x7f << 8}}},
        {"DRVCONF", {{"vsense", 0x01 << 6}, {"rdsel", 0x03 << 4}}},
    };
}

/// Printer with a [tmc2209 stepper_x] driver registered as
/// "tmc2209 stepper_x" over a fake device.  microsteps=16 -> mres=4 ->
/// (256 >> 4) * 4 = 64 driver phases.
struct TmcPhaseFixture {
    explicit TmcPhaseFixture(bool debugoutput = false)
    {
        if (debugoutput)
            args.debugoutput = std::string("/tmp/ep_phase_dbg");
        printer = std::make_unique<Printer>(reactor, args);
        fc = std::make_unique<ConfigFile>(
            ConfigFileReader::buildFileconfig(
                "[stepper_x]\nmicrosteps = 16\n\n"
                "[tmc2209 stepper_x]\nrun_current = 0.7\n",
                "test"));
        tracking = std::make_shared<ConfigAccessTracking>();
        cfg = std::make_unique<ConfigWrapper>(
            printer.get(), fc.get(), tracking, "tmc2209 stepper_x");
        fields = std::make_shared<TmcFieldHelper>(epTmcFields());
        device = std::make_shared<FakeTmcDevice>(fields);
        driver = std::make_shared<TmcDriver>(
            *cfg, fields, device,
            std::make_unique<Tmc2130CurrentHelper>(*cfg, *device, *fields),
            std::shared_ptr<TmcVirtualPinHelper>{},
            std::vector<std::string>{"DRV_STATUS"}, TmcReadTranslate{});
        printer->addObject("tmc2209 stepper_x", driver);
    }

    Reactor reactor;
    StartArgs args;
    std::unique_ptr<Printer> printer;
    std::unique_ptr<ConfigFile> fc;
    ConfigAccessTrackingPtr tracking;
    std::unique_ptr<ConfigWrapper> cfg;
    std::shared_ptr<TmcFieldHelper> fields;
    std::shared_ptr<FakeTmcDevice> device;
    std::shared_ptr<TmcDriver> driver;
};

} // namespace

TEST(EndstopPhase, StatsOnlyTrackerAdoptsTmcPhases)
{
    TmcPhaseFixture fx;
    PhaseCalc calc(fx.printer.get(), "stepper_x");
    EXPECT_FALSE(calc.phases_.has_value());
    EXPECT_FALSE(calc.tmcModule_);

    calc.lookupTmc();

    ASSERT_TRUE(calc.tmcModule_);
    ASSERT_TRUE(calc.phases_.has_value());
    // Upstream adopts get_phase_offset()[1] as the phase count.
    EXPECT_EQ(*calc.phases_, fx.driver->getPhaseOffset().second);
    EXPECT_EQ(*calc.phases_, 64);
    ASSERT_TRUE(calc.phaseHistory_.has_value());
    EXPECT_EQ(calc.phaseHistory_->size(),
              static_cast<size_t>(*calc.phases_));
}

TEST(EndstopPhase, ConfiguredPhasesNotOverriddenByTmc)
{
    TmcPhaseFixture fx;
    // A configured [endstop_phase stepper_x] always passes its phase
    // count; upstream does not overwrite it from the TMC driver.
    PhaseCalc calc(fx.printer.get(), "stepper_x", 32);
    calc.lookupTmc();
    ASSERT_TRUE(calc.tmcModule_);
    ASSERT_TRUE(calc.phases_.has_value());
    EXPECT_EQ(*calc.phases_, 32);
    ASSERT_TRUE(calc.phaseHistory_.has_value());
    EXPECT_EQ(calc.phaseHistory_->size(), 32u);
}

TEST(EndstopPhase, CalcPhaseUnknownMcuOffsetThrows)
{
    TmcPhaseFixture fx;
    PhaseCalc calc(fx.printer.get(), "stepper_x");
    calc.lookupTmc();
    ASSERT_TRUE(calc.tmcModule_);
    // mcu_phase_offset is only populated by the driver's phase sync;
    // without it (and without debugoutput) upstream raises
    // "Stepper <name> phase unknown".
    EXPECT_THROW(calc.calcPhase(nullptr, 100), CommandError);
}

TEST(EndstopPhase, CalcPhaseUnknownOffsetAllowedWithDebugoutput)
{
    TmcPhaseFixture fx(/*debugoutput=*/true);
    PhaseCalc calc(fx.printer.get(), "stepper_x");
    calc.lookupTmc();
    ASSERT_TRUE(calc.tmcModule_);
    // debugoutput set -> offset falls back to 0 (upstream behavior).
    EXPECT_EQ(calc.calcPhase(nullptr, 100), 100 % 64);
}
