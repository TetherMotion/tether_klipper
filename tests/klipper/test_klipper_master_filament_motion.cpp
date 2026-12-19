// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_master_filament_motion.cpp
 * @brief E2E test for filament_motion_sensor (encoder runout detection)
 *        over the real-MCU HomingFixture: encoder events re-arm the
 *        detection window at the current extruder position, and the
 *        periodic position check fires runout once extrusion exceeds
 *        detection_length without an encoder tick.
 */

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

#include "master_mcu_fixture.hpp"

#include "tether/klipper/host/Buttons.hpp"
#include "tether/klipper/host/DisplayStatus.hpp"
#include "tether/klipper/host/Extruder.hpp"
#include "tether/klipper/host/FilamentSensors.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMacro.hpp"
#include "tether/klipper/host/HeaterModules.hpp"
#include "tether/klipper/host/Heaters.hpp"
#include "tether/klipper/host/MotionSupport.hpp"
#include "tether/klipper/host/ToolHead.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;
using namespace tether::klipper::motion;

namespace {

/// Minimal buttons stand-in capturing registerButtons' callback —
/// filament_motion_sensor drives encoderEvent through it.
class FakeButtons : public Buttons {
public:
    explicit FakeButtons(Printer* p = nullptr) : Buttons(p) {}

    void registerButtons(const std::vector<std::string>&,
                         ButtonCallback callback) override
    {
        buttonsCb_ = std::move(callback);
    }
    void registerDebounceButton(const std::string&,
                                ButtonCallback callback,
                                ConfigWrapper&) override
    {
        debounceCb_ = std::move(callback);
    }
    void registerButtonPush(const std::string&,
                            ButtonPushCallback callback) override
    {
        pushCb_ = std::move(callback);
    }
    void registerDebounceAdcButton(const std::string&, double, double,
                                   double, ButtonCallback callback,
                                   ConfigWrapper&) override
    {
        adcDebounceCb_ = std::move(callback);
    }
    void registerAdcButton(const std::string&, double, double, double,
                           ButtonCallback callback) override
    {
        adcCb_ = std::move(callback);
    }
    void registerAdcButtonPush(const std::string&, double, double,
                               double, ButtonPushCallback callback)
        override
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

    ButtonCallback buttonsCb_;
    ButtonCallback debounceCb_;
    ButtonPushCallback pushCb_;
    ButtonCallback adcDebounceCb_;
    ButtonCallback adcCb_;
    ButtonPushCallback adcPushCb_;
    RotaryStepCallback cwCb_;
    RotaryStepCallback ccwCb_;
};

/// Stub idle_timeout with a settable state (upstream gates runout on
/// get_status()["state"] == "Printing").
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

/// test_sensor factory product: temperature is never reported, which is
/// fine — min_extrude_temp = 0 keeps canExtrude true.
class FakeSensor : public TemperatureSensor {
public:
    void setupMinMax(double, double) override {}
    void setupCallback(std::function<void(double, double)>) override {}
    double getReportTimeDelta() const override { return 0.1; }
    std::pair<double, double> getTemp(double) override { return {0., 0.}; }
};

std::string motionSensorConfig()
{
    return std::string(
               "\n[extruder]\n"
               "heater_pin = mcu:PB0\n"
               "sensor_type = test_sensor\n"
               "min_temp = 0\n"
               "max_temp = 300\n"
               "control = watermark\n"
               "min_extrude_temp = 0\n"
               "nozzle_diameter = 0.4\n"
               "filament_diameter = 1.75\n"
               "step_pin = mcu:PC13\n"
               "dir_pin = mcu:PC14\n"
               "rotation_distance = 4\n"
               "microsteps = 16\n"
               "full_steps_per_rotation = 200\n"
               "\n[display_status]\n"
               "\n[filament_motion_sensor ems]\n"
               "extruder = extruder\n"
               "switch_pin = PA1\n"
               "detection_length = 5\n"
               "insert_gcode = M117 INSERT\n"
               "runout_gcode = M117 RUNOUT\n"
               "event_delay = 0.05\n"
               // No pause_on_runout -> runout gcode runs without a PAUSE
               // prefix (upstream only prepends PAUSE when runout_pause).
               "pause_on_runout = False\n");
}

struct MotionFixture {
    MotionFixture()
    {
        auto modules = [](ModuleRegistry& reg) {
            registerHeaterModules(reg);
            registerGcodeMacroModule(reg);
            registerDisplayStatusModule(reg);
            registerFilamentSensorModules(reg);
        };
        base_ = std::make_unique<HomingFixture>(
            cartesianConfig() + motionSensorConfig(), modules);
        printer = base_->printer.get();
        gcode_ = dynamic_cast<GcodeDispatch*>(
            printer->lookupObject("gcode", nullptr).get());
        gcode_->registerOutputHandler(
            [this](const std::string& m) { out.push_back(m); });

        ConfigWrapper root0 = base_->rootSection();
        auto pheaters = std::dynamic_pointer_cast<PrinterHeaters>(
            printer->loadObject(root0, "heaters"));
        pheaters->addSensorFactory(
            "test_sensor",
            [](ConfigWrapper&) {
                return std::make_shared<FakeSensor>();
            });

        // Toolhead first (extruders need it), then the default modules
        // and [extruder] — all before the klippy:connect handshake.
        ConfigWrapper toolheadCfg = base_->section("printer");
        auto th = std::make_shared<ToolHead>(toolheadCfg);
        printer->addObject("toolhead", th);
        ConfigWrapper root = base_->rootSection();
        for (const char* name : {"gcode_move", "homing"})
            if (printer->moduleRegistry().hasModule(name))
                printer->loadObject(root, name);
        addPrinterObjectsExtruder(root);

        buttons_ = std::make_shared<FakeButtons>(printer);
        printer->addObject("buttons", buttons_);
        idle_ = std::make_shared<FakeIdleTimeout>(printer);
        printer->addObject("idle_timeout", idle_);
        printer->loadObject(root, "display_status");
        sensorObj_ = printer->loadObject(root, "filament_motion_sensor ems");
        sensor_ = dynamic_cast<FilamentMotionSensor*>(sensorObj_.get());

        base_->connectPrinter();
        printer->sendEvent("klippy:ready");
    }

    /// Pump until @p pred or give up; each step advances ~10ms.
    template<typename Pred>
    bool runUntil(Pred pred, int maxIter = 3000)
    {
        for (int i = 0; i < maxIter && !pred(); ++i)
            base_->pump(0.01);
        return pred();
    }

    std::unique_ptr<HomingFixture> base_;
    Printer* printer = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    std::shared_ptr<FakeButtons> buttons_;
    std::shared_ptr<FakeIdleTimeout> idle_;
    std::shared_ptr<PrinterObject> sensorObj_;
    FilamentMotionSensor* sensor_ = nullptr;
    std::vector<std::string> out;
};

StatusValue* field(StatusMap& st, const std::string& key)
{
    auto it = st.items.find(key);
    return it == st.items.end() ? nullptr : &it->second;
}

bool isTrue(const StatusValue& v)
{
    return std::holds_alternative<bool>(v.data) &&
           std::get<bool>(v.data);
}

std::string displayMessage(PrinterObject* ds)
{
    StatusMap st = ds->getStatus(0.);
    auto* v = field(st, "message");
    if (!v)
        return "";
    const auto* s = std::get_if<std::string>(&v->data);
    return s ? *s : "";
}

} // namespace

TEST(FilamentMotionSensor, EncoderRunoutAfterDetectionLength)
{
    MotionFixture f;
    ASSERT_NE(f.sensor_, nullptr);
    auto* ds = dynamic_cast<PrinterObject*>(
        f.printer->lookupObject("display_status", nullptr).get());
    ASSERT_NE(ds, nullptr);

    // Pass the 2s RunoutHelper init window, then start "printing".
    f.runUntil([&] { return true; }, 1);
    for (int i = 0; i < 230; ++i)
        f.base_->pump(0.01);
    f.printer->sendEvent("idle_timeout:printing");

    // Encoder tick: filament present, detection window re-armed at the
    // current (zero) extruder position + 5mm.
    f.buttons_->buttonsCb_(f.base_->reactor.monotonic(), 1);
    StatusMap st = f.sensor_->getStatus(f.base_->reactor.monotonic());
    EXPECT_TRUE(isTrue(*field(st, "filament_detected")));

    // Extrude 10mm (> detection_length 5) with no further encoder ticks.
    f.gcode_->processCommands({"G1 E10 F600"}, false);
    f.runUntil(
        [&] {
            st = f.sensor_->getStatus(f.base_->reactor.monotonic());
            return !isTrue(*field(st, "filament_detected"));
        },
        1500);
    st = f.sensor_->getStatus(f.base_->reactor.monotonic());
    EXPECT_FALSE(isTrue(*field(st, "filament_detected")))
        << "encoder sensor must report runout past detection_length";

    // The runout gcode template ran (M117 RUNOUT -> display message).
    EXPECT_TRUE(f.runUntil(
        [&] { return displayMessage(ds) == "RUNOUT"; }, 500));
}

TEST(FilamentMotionSensor, EncoderTickAndRetractionRecoverFromRunout)
{
    MotionFixture f;
    ASSERT_NE(f.sensor_, nullptr);

    for (int i = 0; i < 230; ++i)
        f.base_->pump(0.01);
    f.printer->sendEvent("idle_timeout:printing");
    f.buttons_->buttonsCb_(f.base_->reactor.monotonic(), 1);

    // Run out: extrude past detection_length.
    f.gcode_->processCommands({"G1 E10 F600"}, false);
    StatusMap st;
    ASSERT_TRUE(f.runUntil([&] {
        st = f.sensor_->getStatus(f.base_->reactor.monotonic());
        return !std::get<bool>(st.items.at("filament_detected").data);
    }, 1500));

    // Encoder tick re-arms the window at pos(10) + 5 = 15 and marks
    // filament present again (upstream ignores encoder direction/state).
    f.buttons_->buttonsCb_(f.base_->reactor.monotonic(), 1);
    st = f.sensor_->getStatus(f.base_->reactor.monotonic());
    EXPECT_TRUE(std::get<bool>(st.items.at("filament_detected").data));

    // Retract to E5: pos 5 < runout pos 15 -> still detected, and the
    // backward move must not itself trigger anything.
    f.gcode_->processCommands({"G1 E5 F600"}, false);
    for (int i = 0; i < 200; ++i)
        f.base_->pump(0.01);
    st = f.sensor_->getStatus(f.base_->reactor.monotonic());
    EXPECT_TRUE(std::get<bool>(st.items.at("filament_detected").data))
        << "retraction below the re-armed runout position must not "
           "report runout";
}

TEST(FilamentMotionSensor, EncoderTickResetsDetectionWindow)
{
    MotionFixture f;
    ASSERT_NE(f.sensor_, nullptr);

    for (int i = 0; i < 230; ++i)
        f.base_->pump(0.01);
    f.printer->sendEvent("idle_timeout:printing");
    f.buttons_->buttonsCb_(f.base_->reactor.monotonic(), 1);

    // Extrude ~3mm, encoder tick (re-arms at pos+5), then another ~3mm:
    // total 6mm > detection_length from start but only 3mm since the
    // last tick — no runout.
    f.gcode_->processCommands({"G1 E3 F600"}, false);
    f.runUntil([&] {
        // Wait until the move is fully queued/executed-ish; the encoder
        // re-arm uses the *executed* past position, so pump generously.
        return true;
    }, 1);
    for (int i = 0; i < 200; ++i)
        f.base_->pump(0.01);
    f.buttons_->buttonsCb_(f.base_->reactor.monotonic(), 1);
    f.gcode_->processCommands({"G1 E3 F600"}, false);
    for (int i = 0; i < 300; ++i)
        f.base_->pump(0.01);

    StatusMap st = f.sensor_->getStatus(f.base_->reactor.monotonic());
    EXPECT_TRUE(isTrue(*field(st, "filament_detected")))
        << "encoder ticks inside detection_length must prevent runout";
}
