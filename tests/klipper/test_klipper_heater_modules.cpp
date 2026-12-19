// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_heater_modules.cpp
 * @brief Tests for KLIPPY-040 heater-side modules over the real-MCU
 *        master fixture: heater_bed (M140/M190), heater_generic,
 *        verify_heater (HeaterCheck fault path), homing_heaters
 *        (target save/restore around homing moves), and
 *        pid_calibrate (ControlAutoTune peak recording + PID report).
 *
 *        Temperature sensors are test_sensor factories returning
 *        FakeSensor instances whose readings the test injects through
 *        the registered Heater callback — no thermal simulation.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "master_mcu_fixture.hpp"

#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/HeaterModules.hpp"
#include "tether/klipper/host/Heaters.hpp"
#include "tether/klipper/host/HomingMoveTarget.hpp"
#include "tether/klipper/host/McuEndstop.hpp"
#include "tether/klipper/host/MotionSupport.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;
using namespace tether::klipper::motion;

namespace {

/// Controllable temperature sensor: the test injects readings through
/// report(), which forwards to the callback Heater registered via
/// setupCallback (upstream sensor -> heater.temperature_callback).
class FakeSensor : public TemperatureSensor {
public:
    void setupMinMax(double, double) override {}
    void setupCallback(std::function<void(double, double)> cb) override
    {
        cb_ = std::move(cb);
    }
    double getReportTimeDelta() const override { return 0.1; }
    std::pair<double, double> getTemp(double) override
    {
        return {temp_, 0.};
    }
    void report(double readTime, double temp)
    {
        temp_ = temp;
        if (cb_)
            cb_(readTime, temp);
    }

    std::function<void(double, double)> cb_;
    double temp_ = 0.;
};

/// TriggerStepper stub for synthetic endstops (homing_heaters tests).
class FakeTriggerStepper : public TriggerStepper {
public:
    explicit FakeTriggerStepper(std::string name) : name_(std::move(name))
    {
    }
    Mcu* getMcu() const override { return nullptr; }
    int getOid() const override { return 0; }
    const std::string& getName() const override { return name_; }
    void noteHomingEnd() override {}

    std::string name_;
};

/// IEndstop stub returning a fixed stepper list.
class FakeEndstop : public IEndstop {
public:
    FakeEndstop(Reactor& reactor, std::vector<TriggerStepper*> steppers)
        : reactor_(reactor), steppers_(std::move(steppers))
    {
    }
    void addStepper(TriggerStepper*) override {}
    std::vector<TriggerStepper*> getSteppers() const override
    {
        return steppers_;
    }
    Completion<bool> homeStart(double, double, int, double,
                               bool) override
    {
        return Completion<bool>(reactor_, false);
    }
    Task<double> homeWait(double) override { co_return 0.; }
    Task<int> queryEndstop(double) override { co_return 0; }

    Reactor& reactor_;
    std::vector<TriggerStepper*> steppers_;
};

/// IHomingMoveTarget stub — HomingMove only needs getEndstops() for the
/// homing_heaters event path.
class FakeHomingTarget : public IHomingMoveTarget {
public:
    tether::klipper::host::Coord getPosition() const override { return {0., 0., 0., 0.}; }
    HomingKinematicsView getHomingKinematics() override { return {}; }
    double getLastMoveTime() override { return 0.; }
    void flushStepGeneration() override {}
    Task<void> flushStepGenerationTask() override { co_return; }
    void dwell(double) override {}
    Task<void> dripMove(const tether::klipper::host::Coord&, double,
                        tether::klipper::motion::DripCompletion&) override
    {
        co_return;
    }
    void setPosition(const tether::klipper::host::Coord&, const std::string&) override {}
};

/// Heater-module config appended to the cartesian base.  heater_bed
/// uses watermark control (predictable checkBusy); hotend uses pid so
/// pid_calibrate has a non-watermark heater to autotune as well.
std::string heaterConfig(const std::string& verifyOpts = "",
                         const std::string& homingOpts = "",
                         bool withHotend = true)
{
    std::string cfg =
        std::string(
            "\n[heater_bed]\n"
            "heater_pin = mcu:PB0\n"
            "sensor_type = test_sensor\n"
            "min_temp = 0\n"
            "max_temp = 300\n"
            "control = watermark\n"
            "\n[verify_heater heater_bed]\n") +
        verifyOpts + "\n[pid_calibrate]\n";
    if (withHotend) {
        cfg +=
            std::string(
                "\n[heater_generic hotend]\n"
                "heater_pin = mcu:PB1\n"
                "sensor_type = test_sensor\n"
                "gcode_id = T0\n"
                "min_temp = 0\n"
                "max_temp = 300\n"
                "control = watermark\n"
                "\n[verify_heater hotend]\n");
    }
    // [homing_heaters] is always emitted (empty = upstream defaults:
    // disable all heaters on every homing move); tests opt in to
    // loading it via extraSections.
    cfg += "\n[homing_heaters]\n" + homingOpts + "\n";
    return cfg;
}

/// Master heater fixture: HomingFixture (real MCU handshake) + heaters
/// module + test_sensor factory + heater sections.
struct HeaterFixture {
    explicit HeaterFixture(
        const std::string& cfg, bool debugoutput = false,
        std::initializer_list<const char*> extraSections = {})
    {
        StartArgs startArgs;
        if (debugoutput)
            startArgs.debugoutput = "/tmp/klipper_heater_dbg";
        auto modules = [](ModuleRegistry& reg) {
            registerHeaterModules(reg);
        };
        base_ = std::make_unique<HomingFixture>(
            cartesianConfig() + cfg, modules, startArgs);
        printer = base_->printer.get();
        reactor = &base_->reactor;
        gcode_ = dynamic_cast<GcodeDispatch*>(
            printer->lookupObject("gcode", nullptr).get());
        gcode_->registerOutputHandler(
            [this](const std::string& m) { out.push_back(m); });

        ConfigWrapper root0 = base_->rootSection();
        auto pheaters = std::dynamic_pointer_cast<PrinterHeaters>(
            printer->loadObject(root0, "heaters"));
        pheaters_ = pheaters.get();
        pheaters->addSensorFactory(
            "test_sensor",
            [this](ConfigWrapper& c) {
                auto s = std::make_shared<FakeSensor>();
                sensors_[c.getName()] = s;
                return s;
            });

        // Load heater sections in upstream config order.
        ConfigWrapper root = base_->rootSection();
        for (const char* name : {"heater_bed", "heater_generic hotend"})
            if (cfg.find("[" + std::string(name) + "]") !=
                std::string::npos)
                printer->loadObject(root, name);
        for (const char* name : extraSections)
            printer->loadObject(root, name);

        // Toolhead + homing objects, then the klippy:connect config
        // handshake (collects config_pwm etc. from the heaters).
        base_->makeToolHead();
        printer->sendEvent("klippy:ready");
        base_->pump(0.05);
    }

    void run(const std::string& line)
    {
        gcode_->processCommands({line});
    }

    /// Report a temperature on the sensor registered for @p section.
    void reportTemp(const std::string& section, double temp)
    {
        auto it = sensors_.find(section);
        ASSERT_NE(it, sensors_.end()) << "no sensor for " << section;
        // Read time in MCU print-time units so Heater's quell/stale
        // checks and pwm scheduling see consistent timestamps.
        const double pt =
            base_->mcu_->estimatedPrintTime(reactor->monotonic());
        it->second->report(pt + tempTimeOffset_, temp);
        tempTimeOffset_ += 0.5;
    }

    Heater* heater(const std::string& shortName)
    {
        return pheaters_->lookupHeater(shortName);
    }

    std::vector<std::string> out;
    std::map<std::string, std::shared_ptr<FakeSensor>> sensors_;
    double tempTimeOffset_ = 0.;
    std::unique_ptr<HomingFixture> base_;
    Printer* printer = nullptr;
    Reactor* reactor = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    PrinterHeaters* pheaters_ = nullptr;
};

} // namespace

// ---------------------------------------------------------------------------
// heater_bed / heater_generic
// ---------------------------------------------------------------------------

TEST(HeaterModules, HeaterBedM140SetsTarget) {
    HeaterFixture f(heaterConfig());
    f.run("M140 S55");
    auto [temp, target] = f.heater("heater_bed")->getTemp(0.);
    EXPECT_DOUBLE_EQ(target, 55.);
    // SET_HEATER_TEMPERATURE mux (registered by Heater ctor).
    f.run("SET_HEATER_TEMPERATURE HEATER=heater_bed TARGET=70");
    EXPECT_DOUBLE_EQ(f.heater("heater_bed")->getTemp(0.).second, 70.);
}

TEST(HeaterModules, HeaterGenericLoadsAndReportsStatus) {
    HeaterFixture f(heaterConfig());
    auto* h = f.heater("hotend");
    ASSERT_NE(h, nullptr);
    f.run("SET_HEATER_TEMPERATURE HEATER=hotend TARGET=200");
    EXPECT_DOUBLE_EQ(h->getTemp(0.).second, 200.);
    auto st = h->getStatus(0.);
    EXPECT_NE(st.items.find("temperature"), st.items.end());
    EXPECT_NE(st.items.find("target"), st.items.end());
}

TEST(HeaterModules, M105ReportsHeaterChannelsAfterReady) {
    HeaterFixture f(heaterConfig());
    f.reportTemp("heater_bed", 45.);
    f.reportTemp("heater_generic hotend", 210.);
    f.out.clear();
    f.run("M105");
    bool sawBed = false, sawHotend = false;
    for (const auto& l : f.out) {
        if (l.find("B:") != std::string::npos) sawBed = true;
        if (l.find("T0:") != std::string::npos) sawHotend = true;
    }
    EXPECT_TRUE(sawBed) << "M105 missing heater_bed channel";
    EXPECT_TRUE(sawHotend) << "M105 missing hotend channel";
}

TEST(HeaterModules, M190WaitsForTemperature) {
    HeaterFixture f(heaterConfig());
    auto done = f.gcode_->processCommands({"M190 S50"}, false);
    // Drive the bed sensor above target-2 (watermark max_delta).
    for (int i = 0; i < 8 && !done.test(); ++i) {
        f.base_->pump(0.05);
        f.reportTemp("heater_bed", 60.);
    }
    for (int i = 0; i < 400 && !done.test(); ++i)
        f.base_->pump(0.01);
    EXPECT_TRUE(done.test()) << "M190 did not complete";
}

// ---------------------------------------------------------------------------
// verify_heater
// ---------------------------------------------------------------------------

TEST(VerifyHeater, ShutsDownWhenHeaterStalls) {
    // Tiny error budget + 1s gain time: a heater that never warms must
    // trip HeaterCheck::heaterFault -> printer shutdown.
    HeaterFixture f(heaterConfig(
        "check_gain_time = 1\nmax_error = 5\nheating_gain = 2\n"
        "hysteresis = 0"));
    f.run("M140 S200");
    // Never report temperature — sensor stays at 0C.  HeaterFault logs
    // "Heater heater_bed not heating at expected rate" then invokes
    // shutdown; isShutdown() is the authoritative observable.
    f.base_->runUntil([&] { return f.printer->isShutdown(); }, 8000);
    EXPECT_TRUE(f.printer->isShutdown());
}

TEST(VerifyHeater, DisabledWhenDebugoutput) {
    HeaterFixture f(heaterConfig(
                        "check_gain_time = 1\nmax_error = 5\n"
                        "heating_gain = 2\nhysteresis = 0"),
                    /*debugoutput=*/true);
    f.run("M140 S200");
    for (int i = 0; i < 80; ++i)
        f.base_->pump(0.05);
    EXPECT_FALSE(f.printer->isShutdown());
}

// ---------------------------------------------------------------------------
// homing_heaters
// ---------------------------------------------------------------------------

TEST(HomingHeaters, DisablesAndRestoresHeaterTargets) {
    // Default config: all heaters disabled during any homing move.
    // withHotend=false keeps every heater name single-word — upstream
    // get_all_heaters returns full section names while lookup_heater
    // keys on the short name, so "heater_generic hotend" would fail
    // lookup_heater identically upstream (faithful quirk, not tested).
    HeaterFixture f(heaterConfig("", "", /*withHotend=*/false), false,
                    {"homing_heaters"});
    f.run("M140 S60");
    EXPECT_DOUBLE_EQ(f.heater("heater_bed")->getTemp(0.).second, 60.);

    // Begin: target saved and zeroed.
    {
        auto stepper = std::make_shared<FakeTriggerStepper>("stepper_x");
        FakeEndstop endstop(*f.reactor, {stepper.get()});
        FakeHomingTarget target;
        HomingMove move(*f.printer, {{&endstop, "endstop_test"}}, target);
        f.printer->setActiveHomingMove(&move);
        f.printer->sendEvent("homing:homing_move_begin");
        EXPECT_DOUBLE_EQ(f.heater("heater_bed")->getTemp(0.).second, 0.);
        f.printer->sendEvent("homing:homing_move_end");
        f.printer->setActiveHomingMove(nullptr);
    }
    EXPECT_DOUBLE_EQ(f.heater("heater_bed")->getTemp(0.).second, 60.);
}

TEST(HomingHeaters, SkipsMoveWhenNoFlakyStepper) {
    // steppers=stepper_y but the endstop binds stepper_x -> ineligible.
    HeaterFixture f(heaterConfig("", "steppers = stepper_y"), false,
                    {"homing_heaters"});
    f.run("M140 S60");
    {
        auto stepper = std::make_shared<FakeTriggerStepper>("stepper_x");
        FakeEndstop endstop(*f.reactor, {stepper.get()});
        FakeHomingTarget target;
        HomingMove move(*f.printer, {{&endstop, "endstop_test"}}, target);
        f.printer->setActiveHomingMove(&move);
        f.printer->sendEvent("homing:homing_move_begin");
        EXPECT_DOUBLE_EQ(f.heater("heater_bed")->getTemp(0.).second, 60.);
        f.printer->sendEvent("homing:homing_move_end");
        f.printer->setActiveHomingMove(nullptr);
    }
    EXPECT_DOUBLE_EQ(f.heater("heater_bed")->getTemp(0.).second, 60.);
}

TEST(HomingHeaters, UnknownHeaterFailsAtConnect) {
    // handleConnect validates heater names during klippy:connect —
    // which the fixture sends inside makeToolHead, so construction
    // itself must raise the upstream ConfigError.
    EXPECT_THROW(
        { HeaterFixture f(heaterConfig("", "heaters = bogus_heater"),
                          false, {"homing_heaters"}); },
        ConfigError);
}

// ---------------------------------------------------------------------------
// pid_calibrate
// ---------------------------------------------------------------------------

TEST(PidCalibrate, OscillatingSensorProducesPidReport) {
    HeaterFixture f(heaterConfig(
        "max_error = 1000000", "", /*withHotend=*/false));
    f.run("PID_CALIBRATE HEATER=heater_bed TARGET=200");
    // Drive 14 crossings of the 200C calibrate temp, alternating
    // below/above so ControlAutoTune records >=12 peaks and ends in
    // the cooling phase (checkBusy -> false).
    for (int i = 0; i < 14; ++i)
        f.reportTemp("heater_bed", (i % 2 == 0) ? 190. : 210.);
    // The calibrate task polls checkBusy once per second; pump enough
    // reactor time for it to observe completion and respond.
    f.base_->runUntil(
        [&] {
            for (const auto& l : f.out)
                if (l.find("PID parameters:") != std::string::npos)
                    return true;
            return false;
        },
        20000);
    bool sawPid = false;
    for (const auto& l : f.out)
        if (l.find("PID parameters: pid_Kp=") != std::string::npos)
            sawPid = true;
    EXPECT_TRUE(sawPid) << "PID_CALIBRATE did not report parameters";
    // Control restored: heater target no longer autotune-driven.
    EXPECT_FALSE(f.printer->isShutdown());
}

TEST(PidCalibrate, UnknownHeaterReportsError) {
    HeaterFixture f(heaterConfig("max_error = 1000000", "",
                                 /*withHotend=*/false));
    f.out.clear();
    f.run("PID_CALIBRATE HEATER=nosuch TARGET=200");
    bool sawErr = false;
    for (const auto& l : f.out)
        if (l.find("!!") != std::string::npos &&
            l.find("nosuch") != std::string::npos)
            sawErr = true;
    EXPECT_TRUE(sawErr) << "expected error for unknown heater";
}
