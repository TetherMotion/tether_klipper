/**
 * @file test_klipper_master_filament.cpp
 * @brief Tests for the master filament sensor modules, the 'buttons'
 * substrate, and module registration (KLIPPY-064).
 */

#include <gtest/gtest.h>

#include "tether/klipper/host/AllModules.hpp"
#include "tether/klipper/host/Buttons.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/DisplayStatus.hpp"
#include "tether/klipper/host/FilamentSensors.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMacro.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/PauseResume.hpp"
#include "tether/klipper/host/Webhooks.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Reactor.hpp"

#include <memory>
#include <string>
#include <vector>

namespace tether::klipper::host {
namespace {

struct Fixture {
    Fixture()
        : args{}, printer(reactor, args)
    {
    }
    Reactor reactor;
    StartArgs args;
    Printer printer;
};

/// Advance the reactor's monotonic clock by dispatching real time.
void pump(Reactor& reactor, double seconds)
{
    reactor.pause(reactor.monotonic() + seconds);
}

// -- Module registration -------------------------------------------------------

TEST(KlipperFilamentModules, AllModulesRegistered)
{
    ModuleRegistry registry;
    registerAllKlipperModules(registry);
    for (const char* name :
         {"buttons", "filament_switch_sensor", "filament_motion_sensor",
          "tsl1401cl_filament_width_sensor",
          "hall_filament_width_sensor", "palette2"})
    {
        EXPECT_NE(registry.find(name), nullptr) << name;
    }
}

// -- RotaryEncoder state tables -------------------------------------------------

TEST(ButtonsRotaryEncoder, FullStepCwSequence)
{
    int cw = 0, ccw = 0;
    RotaryEncoder enc([&](double) { ++cw; }, [&](double) { ++ccw; },
                      /*halfStep=*/false);
    // 00 -> 01 -> 11 -> 10 -> 00 detent (upstream full-step table).
    for (int s : {1, 0, 2, 3})
        enc.encoderCallback(0., s);
    EXPECT_EQ(cw, 1);
    EXPECT_EQ(ccw, 0);
}

TEST(ButtonsRotaryEncoder, FullStepCcwSequence)
{
    int cw = 0, ccw = 0;
    RotaryEncoder enc([&](double) { ++cw; }, [&](double) { ++ccw; },
                      /*halfStep=*/false);
    for (int s : {2, 0, 1, 3})
        enc.encoderCallback(0., s);
    EXPECT_EQ(cw, 0);
    EXPECT_EQ(ccw, 1);
}

TEST(ButtonsRotaryEncoder, HalfStepCwSequence)
{
    int cw = 0, ccw = 0;
    RotaryEncoder enc([&](double) { ++cw; }, [&](double) { ++ccw; },
                      /*halfStep=*/true);
    // 00 -> 01 -> 00 emits CW at the 00 transition (half-step table).
    for (int s : {1, 0})
        enc.encoderCallback(0., s);
    EXPECT_EQ(cw, 1);
    EXPECT_EQ(ccw, 0);
}

TEST(ButtonsRotaryEncoder, HalfStepCcwSequence)
{
    int cw = 0, ccw = 0;
    RotaryEncoder enc([&](double) { ++cw; }, [&](double) { ++ccw; },
                      /*halfStep=*/true);
    for (int s : {2, 0})
        enc.encoderCallback(0., s);
    EXPECT_EQ(cw, 0);
    EXPECT_EQ(ccw, 1);
}

// -- DebounceButton ------------------------------------------------------------

TEST(ButtonsDebounce, TrailingEdgeDebounce)
{
    Fixture f;
    ConfigFile fc = ConfigFileReader::buildFileconfig(
        "[debounce t]\ndebounce_delay = 0.05\n", "t");
    auto tracking = std::make_shared<ConfigAccessTracking>();
    ConfigWrapper cfg(&f.printer, &fc, tracking, "debounce t");

    int calls = 0;
    int lastState = -1;
    DebounceButton db(cfg, [&](double, int state) {
        ++calls;
        lastState = state;
    });

    const double t0 = f.reactor.monotonic();
    db.buttonHandler(t0, 1);
    pump(f.reactor, 0.10);
    EXPECT_EQ(calls, 1);
    EXPECT_EQ(lastState, 1);

    // Same logical state again: no transition, no callback.
    db.buttonHandler(f.reactor.monotonic(), 1);
    pump(f.reactor, 0.10);
    EXPECT_EQ(calls, 1);

    // Opposite edge fires with the new state.
    db.buttonHandler(f.reactor.monotonic(), 0);
    pump(f.reactor, 0.10);
    EXPECT_EQ(calls, 2);
    EXPECT_EQ(lastState, 0);
}

// -- FilamentSwitchSensor end-to-end --------------------------------------------

/// Minimal 'buttons' stand-in: captures the debounce registration so the
/// test can inject button events without an MCU.
class FakeButtons : public Buttons {
public:
    explicit FakeButtons(Printer* p = nullptr) : Buttons(p) {}

    void registerDebounceButton(const std::string& /*pin*/,
                                ButtonCallback callback,
                                ConfigWrapper& /*config*/) override
    {
        debounceCb_ = std::move(callback);
    }
    void registerButtons(const std::vector<std::string>& /*pins*/,
                         ButtonCallback callback) override
    {
        buttonsCb_ = std::move(callback);
    }
    void registerButtonPush(const std::string& /*pin*/,
                            ButtonPushCallback callback) override
    {
        pushCb_ = std::move(callback);
    }
    void registerDebounceAdcButton(const std::string& /*pin*/,
                                   double, double, double,
                                   ButtonCallback callback,
                                   ConfigWrapper& /*config*/) override
    {
        adcDebounceCb_ = std::move(callback);
    }
    void registerAdcButton(const std::string& /*pin*/,
                           double, double, double,
                           ButtonCallback callback) override
    {
        adcCb_ = std::move(callback);
    }
    void registerAdcButtonPush(const std::string& /*pin*/,
                               double, double, double,
                               ButtonPushCallback callback) override
    {
        adcPushCb_ = std::move(callback);
    }
    void registerRotaryEncoder(
        const std::string&, const std::string&, RotaryStepCallback cw,
        RotaryStepCallback ccw, int) override
    {
        cwCb_ = std::move(cw);
        ccwCb_ = std::move(ccw);
    }

    ButtonCallback debounceCb_;
    ButtonCallback buttonsCb_;
    ButtonPushCallback pushCb_;
    ButtonCallback adcDebounceCb_;
    ButtonCallback adcCb_;
    ButtonPushCallback adcPushCb_;
    RotaryStepCallback cwCb_;
    RotaryStepCallback ccwCb_;
};

/// Stub 'idle_timeout' object: the runout path is gated on
/// idle_timeout.get_status()["state"] == "Printing" (upstream), so the
/// test supplies the state without a toolhead.
class FakeIdleTimeout : public PrinterObject {
public:
    explicit FakeIdleTimeout(Printer* p) : PrinterObject(p) {}
    StatusMap getStatus(double) override
    {
        StatusMap out;
        out.items["state"] = statusString(state_);
        return out;
    }
    std::string state_ = "Printing";
};

TEST(FilamentSwitchSensor, RunoutHelperInsertFlow)
{
    Fixture f;

    // 'gcode' object + gcode_macro + display_status (for M117).
    f.printer.addObject("gcode",
                        std::make_shared<GcodeDispatch>(f.printer));
    registerGcodeMacroModule(f.printer.moduleRegistry());
    registerDisplayStatusModule(f.printer.moduleRegistry());
    registerFilamentSensorModules(f.printer.moduleRegistry());

    auto fakeButtons = std::make_shared<FakeButtons>(&f.printer);
    f.printer.addObject("buttons", fakeButtons);

    ConfigFile fc = ConfigFileReader::buildFileconfig(
        "[display_status]\n"
        "[filament_switch_sensor FS]\n"
        "switch_pin = PA1\n"
        "pause_on_runout = False\n"
        "insert_gcode = M117 INSERT_OK\n"
        "event_delay = 0.05\n", "t");
    auto tracking = std::make_shared<ConfigAccessTracking>();
    ConfigWrapper root(&f.printer, &fc, tracking, "printer");

    // display_status must be loaded for the M117 command to exist.
    auto dsObj = f.printer.loadObject(root, "display_status");
    ASSERT_NE(dsObj, nullptr);

    auto obj = f.printer.loadObject(root, "filament_switch_sensor FS");
    ASSERT_NE(obj, nullptr);
    ASSERT_TRUE(static_cast<bool>(fakeButtons->debounceCb_));

    auto* sensor = dynamic_cast<FilamentSwitchSensor*>(obj.get());
    ASSERT_NE(sensor, nullptr);

    // klippy:ready arms the 2s initialization window (upstream _handle_ready).
    f.printer.sendEvent("klippy:ready");
    pump(f.reactor, 2.1);

    // Filament inserted (button state 1) while not printing -> insert gcode.
    fakeButtons->debounceCb_(f.reactor.monotonic(), 1);
    pump(f.reactor, 0.3);

    StatusMap st = sensor->getStatus(f.reactor.monotonic());
    ASSERT_TRUE(std::holds_alternative<bool>(
        st.items.at("filament_detected").data));
    EXPECT_TRUE(std::get<bool>(st.items.at("filament_detected").data));
    EXPECT_TRUE(std::get<bool>(st.items.at("enabled").data));

    // The insert template rendered + ran: M117 set the display message.
    StatusMap ds = dsObj->getStatus(f.reactor.monotonic());
    ASSERT_TRUE(std::holds_alternative<std::string>(
        ds.items.at("message").data));
    EXPECT_EQ(std::get<std::string>(ds.items.at("message").data),
              "INSERT_OK");

    // Mux commands: QUERY / SET_FILAMENT_SENSOR keyed by SENSOR=FS.
    auto* gcode = dynamic_cast<GcodeDispatch*>(
        f.printer.lookupObject("gcode", nullptr).get());
    ASSERT_NE(gcode, nullptr);
    std::vector<std::string> output;
    gcode->registerOutputHandler(
        [&output](const std::string& m) { output.push_back(m); });

    gcode->processCommands({"QUERY_FILAMENT_SENSOR SENSOR=FS"}, false);
    bool foundDetected = false;
    for (const auto& m : output)
        if (m.find("filament detected") != std::string::npos)
            foundDetected = true;
    EXPECT_TRUE(foundDetected);

    gcode->processCommands({"SET_FILAMENT_SENSOR SENSOR=FS ENABLE=0"},
                           false);
    st = sensor->getStatus(f.reactor.monotonic());
    EXPECT_FALSE(std::get<bool>(st.items.at("enabled").data));

    // Disabled sensor: edge transitions update filament_detected but
    // never fire runout/insert actions (upstream sensor_enabled check).
    output.clear();
    fakeButtons->debounceCb_(f.reactor.monotonic(), 0);
    pump(f.reactor, 0.2);
    st = sensor->getStatus(f.reactor.monotonic());
    EXPECT_FALSE(std::get<bool>(st.items.at("filament_detected").data));
    EXPECT_FALSE(std::get<bool>(st.items.at("enabled").data));
    // display message unchanged (no insert gcode re-run).
    ds = dsObj->getStatus(f.reactor.monotonic());
    EXPECT_EQ(std::get<std::string>(ds.items.at("message").data),
              "INSERT_OK");
}

/// Upstream FilamentSwitchSensor with pause_on_runout: a runout edge
/// while printing runs the pause g-code, and the sensor reports the
/// runout through its status dict.
TEST(FilamentSwitchSensor, RunoutRunsPauseGcodeWhenConfigured)
{
    Fixture f;
    f.printer.addObject("gcode",
                        std::make_shared<GcodeDispatch>(f.printer));
    addEarlyPrinterObjectsWebhooks(f.printer);
    registerGcodeMacroModule(f.printer.moduleRegistry());
    registerDisplayStatusModule(f.printer.moduleRegistry());
    registerFilamentSensorModules(f.printer.moduleRegistry());
    registerPauseResumeModule(f.printer.moduleRegistry());

    auto fakeButtons = std::make_shared<FakeButtons>(&f.printer);
    f.printer.addObject("buttons", fakeButtons);
    f.printer.addObject("idle_timeout",
                        std::make_shared<FakeIdleTimeout>(&f.printer));

    ConfigFile fc = ConfigFileReader::buildFileconfig(
        "[display_status]\n"
        "[pause_resume]\n"
        "[filament_switch_sensor FS]\n"
        "switch_pin = PA1\n"
        "pause_on_runout = True\n"
        "event_delay = 0.05\n", "t");
    auto tracking = std::make_shared<ConfigAccessTracking>();
    ConfigWrapper root(&f.printer, &fc, tracking, "printer");

    ASSERT_NE(f.printer.loadObject(root, "display_status"), nullptr);
    ASSERT_NE(f.printer.loadObject(root, "pause_resume"), nullptr);
    auto obj = f.printer.loadObject(root, "filament_switch_sensor FS");
    ASSERT_NE(obj, nullptr);
    auto* sensor = dynamic_cast<FilamentSwitchSensor*>(obj.get());
    ASSERT_NE(sensor, nullptr);
    auto* pauseResume = dynamic_cast<PauseResume*>(
        f.printer.lookupObject("pause_resume", nullptr).get());
    ASSERT_NE(pauseResume, nullptr);
    ASSERT_FALSE(pauseResume->isPaused());

    f.printer.sendEvent("klippy:ready");
    pump(f.reactor, 2.1);

    // Filament present, then a runout edge -> the pause script runs.
    fakeButtons->debounceCb_(f.reactor.monotonic(), 1);
    pump(f.reactor, 0.3);
    StatusMap st = sensor->getStatus(f.reactor.monotonic());
    EXPECT_TRUE(std::get<bool>(st.items.at("filament_detected").data));

    std::vector<std::string> out;
    dynamic_cast<GcodeDispatch*>(
        f.printer.lookupObject("gcode", nullptr).get())
        ->registerOutputHandler([&out](const std::string& m) { out.push_back(m); });
    fakeButtons->debounceCb_(f.reactor.monotonic(), 0);
    // The runout action spawns the pause script under the gcode mutex,
    // so give the reactor several turns to run it.
    for (int i = 0; i < 50 && !pauseResume->isPaused(); ++i)
        pump(f.reactor, 0.02);

    st = sensor->getStatus(f.reactor.monotonic());
    EXPECT_FALSE(std::get<bool>(st.items.at("filament_detected").data));
    std::string joined;
    for (const auto& m : out) joined += m + "|";
    EXPECT_TRUE(pauseResume->isPaused())
        << "pause_on_runout must run the PAUSE g-code; output=" << joined;
}

/// The runout/insert handlers are debounced by event_delay: an edge that
/// reverses before the delay elapses must not fire the action.
TEST(FilamentSwitchSensor, EdgeReversalWithinEventDelayDoesNotFire)
{
    Fixture f;
    f.printer.addObject("gcode",
                        std::make_shared<GcodeDispatch>(f.printer));
    registerGcodeMacroModule(f.printer.moduleRegistry());
    registerDisplayStatusModule(f.printer.moduleRegistry());
    registerFilamentSensorModules(f.printer.moduleRegistry());

    auto fakeButtons = std::make_shared<FakeButtons>(&f.printer);
    f.printer.addObject("buttons", fakeButtons);

    ConfigFile fc = ConfigFileReader::buildFileconfig(
        "[display_status]\n"
        "[filament_switch_sensor FS]\n"
        "switch_pin = PA1\n"
        "pause_on_runout = False\n"
        "insert_gcode = M117 INSERT_OK\n"
        "runout_gcode = M117 RUNOUT\n"
        "event_delay = 0.5\n", "t");
    auto tracking = std::make_shared<ConfigAccessTracking>();
    ConfigWrapper root(&f.printer, &fc, tracking, "printer");
    auto dsObj = f.printer.loadObject(root, "display_status");
    ASSERT_NE(dsObj, nullptr);
    auto obj = f.printer.loadObject(root, "filament_switch_sensor FS");
    ASSERT_NE(obj, nullptr);

    f.printer.sendEvent("klippy:ready");
    pump(f.reactor, 2.1);

    // Insert then immediately remove, both inside the 0.5s event delay.
    fakeButtons->debounceCb_(f.reactor.monotonic(), 1);
    pump(f.reactor, 0.1);
    fakeButtons->debounceCb_(f.reactor.monotonic(), 0);
    pump(f.reactor, 0.1);
    // The pending runout timer is re-armed by the new edge; wait it out.
    pump(f.reactor, 0.7);

    // Upstream RunoutHelper.note_filament_present: the first edge fires
    // immediately, later edges inside event_delay are dropped — so the
    // insert ran and the reversal produced no runout action.
    StatusMap ds = dsObj->getStatus(f.reactor.monotonic());
    ASSERT_TRUE(std::holds_alternative<std::string>(
        ds.items.at("message").data));
    EXPECT_EQ(std::get<std::string>(ds.items.at("message").data),
              "INSERT_OK");
    // The status still tracks the physical state (removed).
    auto* sensor = dynamic_cast<FilamentSwitchSensor*>(obj.get());
    ASSERT_NE(sensor, nullptr);
    StatusMap st = sensor->getStatus(f.reactor.monotonic());
    EXPECT_FALSE(std::get<bool>(st.items.at("filament_detected").data));
}

} // namespace
} // namespace tether::klipper::host
