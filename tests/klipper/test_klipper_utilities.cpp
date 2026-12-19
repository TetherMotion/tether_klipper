/**
 * @file test_klipper_utilities.cpp
 * @brief Tests for master utility modules (KLIPPY-067):
 * save_variables, delayed_gcode, sdcard_loop, tuning_tower,
 * idle_timeout, garbage_collection.
 */

#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "tether/klipper/host/AioExecutor.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMacro.hpp"
#include "tether/klipper/host/GcodeMove.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuClockSync.hpp"
#include "tether/klipper/host/MotionSupport.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/PrintStats.hpp"
#include "tether/klipper/host/Statistics.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/host/Webhooks.hpp"
#include "tether/klipper/host/UtilityModules.hpp"
#include "tether/klipper/host/VirtualSdcard.hpp"
#include "tether/klipper/transport/LoopbackTransport.hpp"

#include "test_helpers.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;
using namespace tether::klipper::motion;

namespace {

/// Deterministic clock sync (print time == reactor monotonic offset).
class FakeSync : public McuClockSync {
public:
    explicit FakeSync(Reactor& reactor) : McuClockSync(reactor) {}

    double t0 = 0.;

    int64_t printTimeToClock(double printTime) const override
    {
        return static_cast<int64_t>(printTime * 1.0e6);
    }
    double clockToPrintTime(int64_t clock) const override
    {
        return static_cast<double>(clock) / 1.0e6;
    }
    int64_t getClock(double eventtime) const override
    {
        return static_cast<int64_t>((eventtime - t0) * 1.0e6);
    }
    double estimateClockSystime(int64_t reqclock) const override
    {
        return t0 + static_cast<double>(reqclock) / 1.0e6;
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
        return {0., 1.0e6};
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

/// Minimal cartesian printer config (unconnected MCU).
std::string utilityPrinterConfig(const std::string& extra = "")
{
    return std::string(
               "[mcu]\nserial = /tmp/klipper_util_test\n\n"
               "[printer]\n"
               "kinematics = cartesian\n"
               "max_velocity = 100\n"
               "max_accel = 1000\n"
               "max_z_velocity = 10\n"
               "max_z_accel = 100\n") +
           extra + "\n" + stepperSection('x', 0) + stepperSection('y', 2) +
           stepperSection('z', 4);
}

/// Light fixture: gcode + gcode_macro + aio_executor + utility modules.
/// No gcode_move/toolhead — safe to send klippy:ready.
struct LightFixture {
    LightFixture()
    {
        printer = std::make_unique<Printer>(reactor, args);
        printer->addObject("pins", std::make_shared<PrinterPins>());
        printer->addObject("gcode",
                           std::make_shared<GcodeDispatch>(*printer));
        addEarlyPrinterObjectsWebhooks(*printer);
        registerGcodeMacroModule(printer->moduleRegistry());
        registerAioExecutorModule(printer->moduleRegistry());
        registerUtilityModules(printer->moduleRegistry());
        gcode = dynamic_cast<GcodeDispatch*>(
            printer->lookupObject("gcode", nullptr).get());
        gcode->registerOutputHandler(
            [this](const std::string& m) { out.push_back(m); });
    }

    void ready() { printer->sendEvent("klippy:ready"); }

    std::shared_ptr<PrinterObject> loadSection(
        const std::string& cfgText, const std::string& section)
    {
        ConfigFile fc =
            ConfigFileReader::buildFileconfig(cfgText, "test");
        auto tracking = std::make_shared<ConfigAccessTracking>();
        ConfigWrapper root(printer.get(), &fc, tracking, "printer");
        return printer->loadObject(root, section);
    }

    std::vector<std::string> run(const std::string& cmdline)
    {
        out.clear();
        gcode->processCommands({cmdline});
        return out;
    }

    bool hasLine(const std::vector<std::string>& lines,
                 const std::string& prefix)
    {
        for (const auto& l : lines)
            if (l.rfind(prefix, 0) == 0)
                return true;
        return false;
    }

    /// Pump the reactor for a short real-time interval.
    void pump(double seconds)
    {
        const double deadline = reactor.monotonic() + seconds;
        while (reactor.monotonic() < deadline)
            reactor.pause(reactor.monotonic() + 0.02);
    }

    Reactor reactor;
    StartArgs args;
    std::unique_ptr<Printer> printer;
    GcodeDispatch* gcode = nullptr;
    std::vector<std::string> out;
};

/// Heavy fixture: adds a real cartesian ToolHead + gcode_move so
/// tuning_tower / idle_timeout / sdcard_loop behave end-to-end.
struct HeavyFixture : LightFixture {
    HeavyFixture()
    {
        registerMotionSupportModules(printer->moduleRegistry());
        registerGcodeMoveModule(printer->moduleRegistry());
        registerPrintStatsModule(printer->moduleRegistry());
        registerVirtualSdcardModule(printer->moduleRegistry());

        fileconfig_ = ConfigFileReader::buildFileconfig(
            utilityPrinterConfig(), "test.cfg");
        tracking_ = std::make_shared<ConfigAccessTracking>();

        ConfigWrapper mcuCfg(printer.get(), &fileconfig_, tracking_,
                             "mcu");
        transport_ =
            std::make_shared<transport::LoopbackTransport>();
        sync_ = std::make_shared<FakeSync>(reactor);
        sync_->t0 = reactor.monotonic();
        mcu_ = std::make_shared<Mcu>(mcuCfg, sync_, transport_);
        printer->addObject("mcu", mcu_);

        ConfigWrapper thCfg(printer.get(), &fileconfig_, tracking_,
                            "printer");
        toolhead_ = std::make_shared<ToolHead>(thCfg);
        printer->addObject("toolhead", toolhead_);

        // Mark XYZ homed so cartesian check_move accepts moves
        // (upstream requires homing before motion).
        toolhead_->setPosition(host::Coord{0., 0., 0., 0.}, "xyz");
    }

    ConfigWrapper section(const std::string& name)
    {
        return ConfigWrapper(printer.get(), &fileconfig_, tracking_,
                             name);
    }

    ConfigFile fileconfig_;
    ConfigAccessTrackingPtr tracking_;
    std::shared_ptr<FakeSync> sync_;
    std::shared_ptr<Mcu> mcu_;
    std::shared_ptr<transport::LoopbackTransport> transport_;
    std::shared_ptr<ToolHead> toolhead_;
};

StatusValue* statusField(StatusMap& st, const std::string& key)
{
    auto it = st.items.find(key);
    return it == st.items.end() ? nullptr : &it->second;
}

std::string statusStringOf(const StatusValue& v)
{
    const auto* s = std::get_if<std::string>(&v.data);
    return s ? *s : std::string();
}

/// Match an ECHO info line ("// ECHO ...") containing @p marker.
/// Error lines ("!! Malformed command ...") also embed the marker text,
/// so the "//" prefix is required.
bool hasEchoLine(const std::vector<std::string>& lines,
                 const std::string& marker)
{
    for (const auto& l : lines)
        if (l.rfind("//", 0) == 0 && l.find(marker) != std::string::npos)
            return true;
    return false;
}

double statusDoubleOf(const StatusValue& v)
{
    const auto* d = std::get_if<double>(&v.data);
    return d ? *d : 0.;
}

} // namespace

// ===========================================================================
// save_variables
// ===========================================================================

TEST(SaveVariables, SaveAndStatusRoundtrip) {
    test::TempFile vf("", "klipper_vars");
    LightFixture f;
    auto obj = f.loadSection(
        "[save_variables]\nfilename = " + vf.path() + "\n",
        "save_variables");
    ASSERT_NE(obj, nullptr);
    f.ready();

    auto lines = f.run("SAVE_VARIABLE VARIABLE=layer VALUE=3");
    EXPECT_FALSE(f.hasLine(lines, "!!"));

    // Status exposes the parsed literal.
    StatusMap st = obj->getStatus(0.0);
    auto* vars = statusField(st, "variables");
    ASSERT_NE(vars, nullptr);
    const auto* varsMap =
        std::get_if<std::unique_ptr<StatusMap>>(&vars->data);
    ASSERT_NE(varsMap, nullptr);
    auto vit = (*varsMap)->items.find("layer");
    ASSERT_NE(vit, (*varsMap)->items.end());
    EXPECT_EQ(std::get_if<int64_t>(&vit->second.data) != nullptr
                  ? std::get<int64_t>(vit->second.data)
                  : -1,
              3);

    // File was written in configparser [Variables] form.
    std::ifstream in(vf.path());
    std::string content((std::istreambuf_iterator<char>(in)),
                        std::istreambuf_iterator<char>());
    EXPECT_NE(content.find("[Variables]"), std::string::npos);
    EXPECT_NE(content.find("layer = 3"), std::string::npos);
}

TEST(SaveVariables, LoadsExistingFile) {
    test::TempFile vf("[Variables]\nfoo = 41\nbar = 'hi'\n",
                      "klipper_vars");
    LightFixture f;
    auto obj = f.loadSection(
        "[save_variables]\nfilename = " + vf.path() + "\n",
        "save_variables");
    ASSERT_NE(obj, nullptr);
    StatusMap st = obj->getStatus(0.0);
    auto* vars = statusField(st, "variables");
    ASSERT_NE(vars, nullptr);
    const auto* varsMap =
        std::get_if<std::unique_ptr<StatusMap>>(&vars->data);
    ASSERT_NE(varsMap, nullptr);
    EXPECT_TRUE((*varsMap)->items.count("foo"));
    EXPECT_TRUE((*varsMap)->items.count("bar"));
}

TEST(SaveVariables, PersistsAcrossReload) {
    test::TempFile vf("", "klipper_vars");
    {
        LightFixture f;
        auto obj = f.loadSection(
            "[save_variables]\nfilename = " + vf.path() + "\n",
            "save_variables");
        ASSERT_NE(obj, nullptr);
        f.ready();
        auto lines = f.run("SAVE_VARIABLE VARIABLE=count VALUE=[1,2]");
        EXPECT_FALSE(f.hasLine(lines, "!!"));
    }
    // A fresh printer loading the same file sees the variable.
    LightFixture f2;
    auto obj = f2.loadSection(
        "[save_variables]\nfilename = " + vf.path() + "\n",
        "save_variables");
    ASSERT_NE(obj, nullptr);
    StatusMap st = obj->getStatus(0.0);
    auto* vars = statusField(st, "variables");
    ASSERT_NE(vars, nullptr);
    const auto* varsMap =
        std::get_if<std::unique_ptr<StatusMap>>(&vars->data);
    ASSERT_NE(varsMap, nullptr);
    auto it = (*varsMap)->items.find("count");
    ASSERT_NE(it, (*varsMap)->items.end());
    const auto* list =
        std::get_if<std::unique_ptr<StatusList>>(&it->second.data);
    ASSERT_NE(list, nullptr);
    ASSERT_EQ((*list)->items.size(), 2u);
}

TEST(SaveVariables, UppercaseVariableRejected) {
    test::TempFile vf("", "klipper_vars");
    LightFixture f;
    f.loadSection("[save_variables]\nfilename = " + vf.path() + "\n",
                  "save_variables");
    f.ready();
    auto lines = f.run("SAVE_VARIABLE VARIABLE=Foo VALUE=1");
    EXPECT_TRUE(f.hasLine(lines, "!! VARIABLE must not contain upper case"));
}

TEST(SaveVariables, BadLiteralRejected) {
    test::TempFile vf("", "klipper_vars");
    LightFixture f;
    f.loadSection("[save_variables]\nfilename = " + vf.path() + "\n",
                  "save_variables");
    f.ready();
    auto lines = f.run("SAVE_VARIABLE VARIABLE=x VALUE=foo(");
    EXPECT_TRUE(f.hasLine(lines, "!! Unable to parse 'foo(' as a literal"));
}

TEST(SaveVariables, MissingFilenameIsConfigError) {
    LightFixture f;
    EXPECT_THROW(f.loadSection("[save_variables]\n", "save_variables"),
                 ConfigError);
}

TEST(SaveVariables, CorruptFileIsConfigError) {
    test::TempFile vf("this is not [ valid config\n= = =\n",
                      "klipper_vars");
    LightFixture f;
    EXPECT_THROW(f.loadSection(
                     "[save_variables]\nfilename = " + vf.path() + "\n",
                     "save_variables"),
                 ConfigError);
}

// ===========================================================================
// delayed_gcode
// ===========================================================================

TEST(DelayedGcode, TimerFiresTemplate) {
    LightFixture f;
    f.loadSection("[delayed_gcode dg0]\n"
                  "gcode = ECHO TAG=delayed-fired\n"
                  "initial_duration = 0.05\n",
                  "delayed_gcode dg0");
    f.ready();
    f.pump(0.3);
    // The one-shot timer ran the template once.
    EXPECT_TRUE(hasEchoLine(f.out, "delayed-fired"));
}

TEST(DelayedGcode, UpdateDurationReschedules) {
    LightFixture f;
    f.loadSection("[delayed_gcode dg1]\n"
                  "gcode = ECHO TAG=dg1-fired\n",
                  "delayed_gcode dg1");
    f.ready();
    // Arm a 50 ms timer via the mux command.
    auto lines = f.run("UPDATE_DELAYED_GCODE ID=dg1 DURATION=0.05");
    EXPECT_FALSE(f.hasLine(lines, "!!"));
    f.pump(0.4);
    EXPECT_TRUE(hasEchoLine(f.out, "dg1-fired"));
}

TEST(DelayedGcode, ZeroDurationDisarms) {
    LightFixture f;
    f.loadSection("[delayed_gcode dg2]\n"
                  "gcode = ECHO TAG=dg2-fired\n"
                  "initial_duration = 0.05\n",
                  "delayed_gcode dg2");
    f.ready();
    // Disarm before it fires.
    f.run("UPDATE_DELAYED_GCODE ID=dg2 DURATION=0");
    f.pump(0.3);
    EXPECT_FALSE(hasEchoLine(f.out, "dg2-fired"));
}

TEST(DelayedGcode, MissingGcodeIsConfigError) {
    LightFixture f;
    EXPECT_THROW(
        f.loadSection("[delayed_gcode dg3]\ninitial_duration = 1\n",
                      "delayed_gcode dg3"),
        ConfigError);
}

TEST(DelayedGcode, NegativeDurationIsConfigError) {
    LightFixture f;
    EXPECT_THROW(
        f.loadSection("[delayed_gcode dg4]\n"
                      "gcode = ECHO x\n"
                      "initial_duration = -1\n",
                      "delayed_gcode dg4"),
        ConfigError);
}

TEST(DelayedGcode, BareSectionHasNoFactory) {
    LightFixture f;
    // Upstream has only load_config_prefix: bare [delayed_gcode] fails.
    EXPECT_THROW(f.loadSection("[delayed_gcode]\ngcode = ECHO x\n",
                               "delayed_gcode"),
                 ConfigError);
}

// ===========================================================================
// tuning_tower
// ===========================================================================

TEST(TuningTower, CommandSurfaceAndIsActive) {
    HeavyFixture f;
    auto obj = f.loadSection("[tuning_tower]\n", "tuning_tower");
    ASSERT_NE(obj, nullptr);
    auto* tower = dynamic_cast<TuningTower*>(obj.get());
    ASSERT_NE(tower, nullptr);
    EXPECT_FALSE(tower->isActive());
    f.ready();

    auto lines = f.run(
        "TUNING_TOWER COMMAND=ECHO PARAMETER=VAL FACTOR=2 START=10");
    EXPECT_TRUE(f.hasLine(lines, "// Starting tuning test (start=10.000000"
                                 " factor=2.000000)"));
    EXPECT_TRUE(tower->isActive());

    // A new TUNING_TOWER ends the previous test and starts a new one.
    lines = f.run(
        "TUNING_TOWER COMMAND=ECHO PARAMETER=V2 FACTOR=1 START=0");
    EXPECT_TRUE(f.hasLine(lines, "// Ending tuning test mode"));
    EXPECT_TRUE(tower->isActive());
}

TEST(TuningTower, FactorAndStepConflict) {
    HeavyFixture f;
    f.loadSection("[tuning_tower]\n", "tuning_tower");
    f.ready();
    auto lines = f.run(
        "TUNING_TOWER COMMAND=ECHO PARAMETER=X FACTOR=1 "
        "STEP_DELTA=1 STEP_HEIGHT=1");
    EXPECT_TRUE(f.hasLine(
        lines, "!! Cannot specify both FACTOR and STEP_DELTA/STEP_HEIGHT"));
}

TEST(TuningTower, StepDeltaRequiresStepHeight) {
    HeavyFixture f;
    f.loadSection("[tuning_tower]\n", "tuning_tower");
    f.ready();
    auto lines =
        f.run("TUNING_TOWER COMMAND=ECHO PARAMETER=X STEP_DELTA=1");
    EXPECT_TRUE(f.hasLine(lines,
                          "!! Must specify both STEP_DELTA and STEP_HEIGHT"));
}

TEST(TuningTower, InjectsCommandOnExtrusionMove) {
    HeavyFixture f;
    auto obj = f.loadSection("[tuning_tower]\n", "tuning_tower");
    ASSERT_NE(obj, nullptr);
    auto* tower = dynamic_cast<TuningTower*>(obj.get());
    ASSERT_NE(tower, nullptr);
    f.ready();

    f.run("TUNING_TOWER COMMAND=ECHO PARAMETER=VAL FACTOR=2 START=10");
    // G1 Z1 E1: extrusion move at z=1 -> calcValue(1) = 12 -> ECHO.
    auto lines = f.run("G1 Z1 E1 F3000");
    EXPECT_TRUE(hasEchoLine(lines, "VAL=12"));
    EXPECT_TRUE(tower->isActive());
}

TEST(TuningTower, LowerZEndsTest) {
    HeavyFixture f;
    auto obj = f.loadSection("[tuning_tower]\n", "tuning_tower");
    ASSERT_NE(obj, nullptr);
    auto* tower = dynamic_cast<TuningTower*>(obj.get());
    ASSERT_NE(tower, nullptr);
    f.ready();

    f.run("TUNING_TOWER COMMAND=ECHO PARAMETER=VAL FACTOR=1 START=0");
    f.run("G1 Z5 E1 F3000");   // z=5, last_z=5
    // E must increase for the move to count as extrusion; z=2 <
    // 5 - CANCEL_Z_DELTA(2) -> end_test.
    f.run("G1 Z2 E2 F3000");
    EXPECT_FALSE(tower->isActive());
}

// ===========================================================================
// idle_timeout
// ===========================================================================

TEST(IdleTimeout, StatusAndSetCommand) {
    HeavyFixture f;
    auto obj = f.loadSection("[idle_timeout]\ntimeout = 60\n",
                             "idle_timeout");
    ASSERT_NE(obj, nullptr);
    f.ready();

    StatusMap st = obj->getStatus(0.0);
    EXPECT_EQ(statusStringOf(*statusField(st, "state")), "Idle");
    EXPECT_DOUBLE_EQ(statusDoubleOf(*statusField(st, "idle_timeout")),
                     60.0);

    auto lines = f.run("SET_IDLE_TIMEOUT TIMEOUT=5");
    EXPECT_TRUE(f.hasLine(lines,
                          "// idle_timeout: Timeout set to 5.00 s"));
    st = obj->getStatus(0.0);
    EXPECT_DOUBLE_EQ(statusDoubleOf(*statusField(st, "idle_timeout")),
                     5.0);
}

TEST(IdleTimeout, InvalidTimeoutConfig) {
    HeavyFixture f;
    EXPECT_THROW(
        f.loadSection("[idle_timeout]\ntimeout = 0\n", "idle_timeout"),
        ConfigError);
    EXPECT_THROW(
        f.loadSection("[idle_timeout]\ntimeout = -1\n", "idle_timeout"),
        ConfigError);
}

TEST(IdleTimeout, SetTimeoutValidation) {
    HeavyFixture f;
    f.loadSection("[idle_timeout]\n", "idle_timeout");
    f.ready();
    auto lines = f.run("SET_IDLE_TIMEOUT TIMEOUT=0");
    EXPECT_TRUE(f.hasLine(lines, "!!"));
}

TEST(IdleTimeout, ReadyPrintingIdleCycle) {
    HeavyFixture f;
    auto obj = f.loadSection("[idle_timeout]\ntimeout = 0.2\n",
                             "idle_timeout");
    ASSERT_NE(obj, nullptr);
    std::vector<std::string> events;
    f.printer->registerEventHandler(
        "idle_timeout:printing",
        [&events](const EventArgs&) -> StatusValue {
            events.push_back("printing");
            return statusNull();
        });
    f.printer->registerEventHandler(
        "idle_timeout:ready",
        [&events](const EventArgs&) -> StatusValue {
            events.push_back("ready");
            return statusNull();
        });
    f.printer->registerEventHandler(
        "idle_timeout:idle",
        [&events](const EventArgs&) -> StatusValue {
            events.push_back("idle");
            return statusNull();
        });
    f.ready();

    // Simulate toolhead sync_print_time (curtime, print_time,
    // est_print_time) -> Printing state.
    EventArgs syncArgs;
    syncArgs.push_back(statusDouble(f.reactor.monotonic()));
    syncArgs.push_back(statusDouble(0.));
    syncArgs.push_back(statusDouble(0.));
    f.printer->sendEvent("toolhead:sync_print_time", syncArgs);

    StatusMap st = obj->getStatus(0.0);
    EXPECT_EQ(statusStringOf(*statusField(st, "state")), "Printing");

    // Pump the reactor: sync timer (~0.5 s) -> Ready -> idle timeout
    // (0.2 s) -> idle gcode -> Idle.  The default idle gcode runs M84
    // (no heaters object -> TURN_OFF_HEATERS skipped by the template).
    f.pump(2.5);

    st = obj->getStatus(0.0);
    EXPECT_EQ(statusStringOf(*statusField(st, "state")), "Idle");
    bool sawPrinting = false, sawReady = false, sawIdle = false;
    for (const auto& e : events) {
        sawPrinting |= e == "printing";
        sawReady |= e == "ready";
        sawIdle |= e == "idle";
    }
    EXPECT_TRUE(sawPrinting);
    EXPECT_TRUE(sawReady);
    EXPECT_TRUE(sawIdle);
}

// ===========================================================================
// sdcard_loop
// ===========================================================================

TEST(SdcardLoop, CommandsRequireSdContext) {
    HeavyFixture f;
    f.loadSection("[virtual_sdcard]\npath = /tmp\n", "sdcard_loop");
    f.ready();
    auto begin = f.run("SDCARD_LOOP_BEGIN COUNT=2");
    EXPECT_TRUE(f.hasLine(begin, "!! Only permitted in SD file."));
    auto end = f.run("SDCARD_LOOP_END");
    EXPECT_TRUE(f.hasLine(end, "!! Only permitted in SD file."));
    // DESIST is permitted outside an SD file.
    auto desist = f.run("SDCARD_LOOP_DESIST");
    EXPECT_FALSE(f.hasLine(desist, "!!"));
}

TEST(SdcardLoop, MissingCountIsError) {
    HeavyFixture f;
    f.loadSection("[virtual_sdcard]\npath = /tmp\n", "sdcard_loop");
    f.ready();
    auto lines = f.run("SDCARD_LOOP_BEGIN");
    EXPECT_TRUE(f.hasLine(lines, "!!"));
}

TEST(SdcardLoop, LoopsFileSection) {
    test::TempDir sd(test::uniqueTempDir("klipper_sd"));
    const std::string gcodePath = sd.path() + "/loop.gcode";
    {
        std::ofstream f(gcodePath);
        f << "SDCARD_LOOP_BEGIN COUNT=2\n"
             "ECHO TAG=loop-body\n"
             "SDCARD_LOOP_END\n"
             "ECHO TAG=after-loop\n";
    }
    HeavyFixture f;
    f.loadSection("[virtual_sdcard]\npath = " + sd.path() + "\n",
                  "sdcard_loop");
    f.ready();
    f.run("SDCARD_PRINT_FILE FILENAME=loop.gcode");

    // Pump the reactor until the SD work handler finishes.
    const double deadline = f.reactor.monotonic() + 10.;
    size_t echoCount = 0;
    while (f.reactor.monotonic() < deadline) {
        f.pump(0.05);
        echoCount = 0;
        for (const auto& l : f.out)
            if (l.rfind("//", 0) == 0 &&
                l.find("loop-body") != std::string::npos)
                ++echoCount;
        if (echoCount >= 2 && hasEchoLine(f.out, "after-loop"))
            break;
    }
    // COUNT=2 -> body runs twice, then continues past the loop.
    bool sawAfter = hasEchoLine(f.out, "after-loop");
    if (echoCount < 2u || !sawAfter) {
        for (const auto& l : f.out)
            std::fprintf(stderr, "OUT| %s\n", l.c_str());
    }
    EXPECT_GE(echoCount, 2u);
    EXPECT_TRUE(sawAfter);
}

// ===========================================================================
// garbage_collection
// ===========================================================================

TEST(GarbageCollection, ObjectLoadsAndSurvivesReady) {
    LightFixture f;
    auto obj = f.loadSection("[garbage_collection]\n",
                             "garbage_collection");
    ASSERT_NE(obj, nullptr);
    f.ready();
    f.pump(0.05);
    // No commands/status upstream — the object simply exists.
    EXPECT_FALSE(obj->hasGetStatus());
}

// ===========================================================================
// statistics / system_stats (KLIPPY-067)
// ===========================================================================

namespace {

/// Minimal stats-capable object for aggregation tests.
class StubStatsObject : public PrinterObject {
public:
    explicit StubStatsObject(Printer* printer) : PrinterObject(printer) {}
    std::pair<bool, std::string> stats(double) override
    {
        return {true, "stubmarker=1"};
    }
};

} // namespace

TEST(Statistics, RegistersSystemStatsAndStatisticsObjects) {
    LightFixture f;
    f.printer->moduleRegistry(); // ensure registry exists
    registerStatisticsModule(f.printer->moduleRegistry());
    auto statsObj = f.loadSection("[statistics]\n", "statistics");
    ASSERT_NE(statsObj, nullptr);
    EXPECT_TRUE(f.printer->lookupObject("system_stats", nullptr) !=
                nullptr);
    EXPECT_TRUE(f.printer->lookupObject("statistics", nullptr) != nullptr);
}

TEST(SystemStatsObject, StatusAndStatsFields) {
    LightFixture f;
    registerStatisticsModule(f.printer->moduleRegistry());
    f.loadSection("[statistics]\n", "statistics");
    auto sysstats = f.printer->lookupObject("system_stats", nullptr);
    ASSERT_NE(sysstats, nullptr);
    auto st = sysstats->getStatus(0.);
    EXPECT_NE(statusField(st, "sysload"), nullptr);
    EXPECT_NE(statusField(st, "cputime"), nullptr);
    EXPECT_NE(statusField(st, "memavail"), nullptr);
    auto [available, msg] = sysstats->stats(0.);
    EXPECT_FALSE(available);
    EXPECT_NE(msg.find("sysload="), std::string::npos);
    EXPECT_NE(msg.find("cputime="), std::string::npos);
}

TEST(Statistics, AggregatesObjectStatsOnReady) {
    LightFixture f;
    registerStatisticsModule(f.printer->moduleRegistry());
    f.loadSection("[statistics]\n", "statistics");
    std::vector<std::string> logs;
    f.printer->setLogSink([&](const std::string& m) { logs.push_back(m); });
    f.printer->addObject("stub_stats",
                         std::make_shared<StubStatsObject>(f.printer.get()));
    f.ready();
    f.pump(1.4); // stats timer fires at 1 Hz
    bool sawStats = false;
    for (const auto& l : logs)
        if (l.find("Stats") != std::string::npos &&
            l.find("stubmarker=1") != std::string::npos)
            sawStats = true;
    EXPECT_TRUE(sawStats) << "stats aggregator did not emit object stats";
}
