// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_master_filament_width.cpp
 * @brief E2E tests for the filament width sensors
 *        (tsl1401cl_filament_width_sensor, hall_filament_width_sensor)
 *        over the real-MCU HomingFixture extruder stack. ADC pins are
 *        served by a fake IPinChip registered on the 'pins' object so
 *        samples can be injected directly.
 */

#include <gtest/gtest.h>

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "master_mcu_fixture.hpp"

#include "tether/klipper/host/DisplayStatus.hpp"
#include "tether/klipper/host/Extruder.hpp"
#include "tether/klipper/host/FilamentSensors.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMove.hpp"
#include "tether/klipper/host/GcodeMacro.hpp"
#include "tether/klipper/host/HeaterModules.hpp"
#include "tether/klipper/host/Heaters.hpp"
#include "tether/klipper/host/McuAdc.hpp"
#include "tether/klipper/host/MotionSupport.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/ToolHead.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;
using namespace tether::klipper::motion;

namespace {

/// Injectable ADC pin — records setup params and replays samples through
/// the registered callback.
class FakeAdcPin : public AdcPin {
public:
    explicit FakeAdcPin(Printer* p = nullptr) : AdcPin(p) {}
    void setupAdcSample(double, double, int, int, double, double,
                        int) override {}
    void setupAdcCallback(AdcSampleCallback cb) override
    {
        cb_ = std::move(cb);
    }
    const AdcSample& getLastValue() const override { return last_; }
    Mcu* getMcu() const override { return nullptr; }

    /// Deliver one normalized sample (0..1) like an analog_in_state reply.
    void inject(double value)
    {
        last_ = {0., value};
        if (cb_)
            cb_({last_});
    }

private:
    AdcSample last_{0., 0.};
    AdcSampleCallback cb_;
};

/// Fake MCU-side chip: every 'adc' pin lookup yields a FakeAdcPin keyed
/// by the raw pin name.
class FakeAdcChip : public IPinChip {
public:
    std::shared_ptr<PrinterObject> setupPin(
        const std::string& /*pinType*/, const PinParams& params) override
    {
        auto pin = std::make_shared<FakeAdcPin>();
        pins[params.pin] = pin;
        return pin;
    }
    std::map<std::string, std::shared_ptr<FakeAdcPin>> pins;
};

/// idle_timeout stand-in; RunoutHelper gates runout gcode on "Printing".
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

class FakeSensor : public TemperatureSensor {
public:
    void setupMinMax(double, double) override {}
    void setupCallback(std::function<void(double, double)>) override {}
    double getReportTimeDelta() const override { return 0.1; }
    std::pair<double, double> getTemp(double) override { return {0., 0.}; }
};

std::string extruderConfig()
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
               "\n[display_status]\n");
}

std::string tslConfig()
{
    return std::string(
               "\n[tsl1401cl_filament_width_sensor]\n"
               "pin = fakeadc:A0\n"
               "default_nominal_filament_diameter = 1.75\n"
               "max_difference = 0.2\n"
               "measurement_delay = 0.5\n");
}

std::string hallConfig()
{
    return std::string(
               "\n[hall_filament_width_sensor]\n"
               "adc1 = fakeadc:A0\n"
               "adc2 = fakeadc:A1\n"
               "default_nominal_filament_diameter = 1.75\n"
               "max_difference = 0.2\n"
               "measurement_delay = 0.5\n"
               "cal_dia1 = 1.5\n"
               "cal_dia2 = 2.0\n"
               "raw_dia1 = 9500\n"
               "raw_dia2 = 10500\n"
               "enable = True\n"
               "enable_flow_compensation = True\n"
               "pause_on_runout = False\n"
               "runout_gcode = M117 RUNOUT\n"
               "event_delay = 0.05\n");
}

/// Fixture: real-MCU extruder stack + one width-sensor section chosen by
/// the caller, plus a fake 'fakeadc' chip on the pins object.
/// @p kind selects which singleton sensor module to load ("tsl"/"hall").
struct WidthFixture {
    WidthFixture(const std::string& sensorConfig, const char* kind)
    {
        auto modules = [](ModuleRegistry& reg) {
            registerHeaterModules(reg);
            registerGcodeMacroModule(reg);
            registerDisplayStatusModule(reg);
            registerFilamentSensorModules(reg);
        };
        base_ = std::make_unique<HomingFixture>(
            cartesianConfig() + extruderConfig() + sensorConfig,
            modules);
        printer = base_->printer.get();
        gcode_ = dynamic_cast<GcodeDispatch*>(
            printer->lookupObject("gcode", nullptr).get());
        gcode_->registerOutputHandler(
            [this](const std::string& m) { out.push_back(m); });

        // Register the fake ADC chip before any sensor ctor resolves pins.
        auto pinsObj = printer->lookupObject("pins", nullptr);
        auto* pins = dynamic_cast<PrinterPins*>(pinsObj.get());
        if (!pins) {
            ADD_FAILURE() << "pins object missing";
            return;
        }
        adcChip_ = std::make_unique<FakeAdcChip>();
        pins->registerChip("fakeadc", adcChip_.get());

        ConfigWrapper root0 = base_->rootSection();
        auto pheaters = std::dynamic_pointer_cast<PrinterHeaters>(
            printer->loadObject(root0, "heaters"));
        pheaters->addSensorFactory(
            "test_sensor",
            [](ConfigWrapper&) {
                return std::make_shared<FakeSensor>();
            });

        ConfigWrapper toolheadCfg = base_->section("printer");
        auto th = std::make_shared<ToolHead>(toolheadCfg);
        printer->addObject("toolhead", th);
        ConfigWrapper root = base_->rootSection();
        for (const char* name : {"gcode_move", "homing"})
            if (printer->moduleRegistry().hasModule(name))
                printer->loadObject(root, name);
        addPrinterObjectsExtruder(root);

        idle_ = std::make_shared<FakeIdleTimeout>(printer);
        printer->addObject("idle_timeout", idle_);
        printer->loadObject(root, "display_status");

        // Load whichever width sensor section is present.
        if (std::string(kind) == "tsl")
            tslObj_ = printer->loadObject(
                root, "tsl1401cl_filament_width_sensor");
        else
            hallObj_ = printer->loadObject(
                root, "hall_filament_width_sensor");

        base_->connectPrinter();
        printer->sendEvent("klippy:ready");
    }

    template<typename Pred>
    bool runUntil(Pred pred, int maxIter = 3000)
    {
        for (int i = 0; i < maxIter && !pred(); ++i)
            base_->pump(0.01);
        return pred();
    }

    void extrude(double mm, double feed = 600.)
    {
        gcode_->processCommands(
            {"G1 E" + std::to_string(mm) + " F" + std::to_string(feed)},
            false);
    }

    /// Stream mm of extrusion as 5mm steps ~0.6s apart so the 1s sensor
    /// update ticks observe E position advancing gradually (a single big
    /// move jumps commandedPos_ to its end instantly — upstream-faithful,
    /// but it leaves the trailing array entry permanently pending).
    void extrudeSteps(int steps)
    {
        for (int i = 1; i <= steps; ++i) {
            gcode_->processCommands(
                {"G1 E" + std::to_string(i * 5) + " F600"}, false);
            base_->pump(0.6);
        }
    }

    double extrudeFactor() const
    {
        auto* gm = dynamic_cast<GCodeMove*>(
            printer->lookupObject("gcode_move", nullptr).get());
        if (!gm)
            return -1.;
        StatusMap st = gm->getStatus(base_->reactor.monotonic());
        auto it = st.items.find("extrude_factor");
        if (it == st.items.end())
            return -1.;
        return std::get<double>(it->second.data);
    }

    std::shared_ptr<FakeAdcPin> adc(const std::string& pin)
    {
        auto it = adcChip_->pins.find(pin);
        return it == adcChip_->pins.end() ? nullptr : it->second;
    }

    std::unique_ptr<HomingFixture> base_;
    Printer* printer = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    std::unique_ptr<FakeAdcChip> adcChip_;
    std::shared_ptr<FakeIdleTimeout> idle_;
    std::shared_ptr<PrinterObject> tslObj_, hallObj_;
    std::vector<std::string> out;
};

} // namespace

TEST(Tsl1401clWidthSensor, FlowCompensationFollowsAdcWidth)
{
    WidthFixture f(tslConfig(), "tsl");
    ASSERT_NE(f.tslObj_, nullptr);
    auto* sensor =
        dynamic_cast<Tsl1401clFilamentWidthSensor*>(f.tslObj_.get());
    ASSERT_NE(sensor, nullptr);

    // Wait past klippy:ready so the 1s update timer is armed, then feed
    // an ADC sample corresponding to 2.0mm filament (voltage = mm/5).
    for (int i = 0; i < 50; ++i)
        f.base_->pump(0.01);
    auto adc = f.adc("A0");
    ASSERT_NE(adc, nullptr);
    adc->inject(0.38); // -> lastReading_ = 1.9 mm (within max_difference)
    EXPECT_DOUBLE_EQ(sensor->lastFilamentWidthReading(), 1.9);

    // Stream 40mm as 5mm steps so the 1s update ticks see E advancing:
    // array entries (stamped epos+measurement_delay, spaced 10mm, one
    // pop per tick) drain and the sensor issues M221 S<percentage>.
    f.extrudeSteps(8);
    // nominal^2/width^2*100 = 1.75^2/1.9^2*100 = 84.83 -> 85 -> 0.85
    EXPECT_TRUE(f.runUntil([&] { return f.extrudeFactor() < 0.999; },
                           800));
    EXPECT_NEAR(f.extrudeFactor(), 0.85, 0.001);
}

TEST(Tsl1401clWidthSensor, MissingFilamentResetsExtrudeFactor)
{
    WidthFixture f(tslConfig(), "tsl");
    ASSERT_NE(f.tslObj_, nullptr);
    auto* sensor =
        dynamic_cast<Tsl1401clFilamentWidthSensor*>(f.tslObj_.get());
    ASSERT_NE(sensor, nullptr);
    for (int i = 0; i < 50; ++i)
        f.base_->pump(0.01);

    // First drive the factor away from 1.0 with a 1.9mm reading.
    auto adc = f.adc("A0");
    ASSERT_NE(adc, nullptr);
    adc->inject(0.38);
    f.extrudeSteps(8);
    EXPECT_TRUE(f.runUntil([&] { return f.extrudeFactor() < 0.999; },
                           800));
    ASSERT_NEAR(f.extrudeFactor(), 0.85, 0.001);

    // Filament gone (ADC ~0) -> every update tick issues M221 S100.
    adc->inject(0.0);
    EXPECT_TRUE(f.runUntil([&] {
        return std::abs(f.extrudeFactor() - 1.0) < 0.001;
    }, 800));
}

TEST(Tsl1401clWidthSensor, QueryAndToggleCommands)
{
    WidthFixture f(tslConfig(), "tsl");
    ASSERT_NE(f.tslObj_, nullptr);
    auto* sensor =
        dynamic_cast<Tsl1401clFilamentWidthSensor*>(f.tslObj_.get());
    ASSERT_NE(sensor, nullptr);
    for (int i = 0; i < 50; ++i)
        f.base_->pump(0.01);
    auto adc = f.adc("A0");
    adc->inject(0.35); // 1.75mm -> nominal -> M221 S100 territory

    f.gcode_->processCommands({"QUERY_FILAMENT_WIDTH"}, false);
    EXPECT_TRUE(f.runUntil(
        [&] {
            for (const auto& m : f.out)
                if (m.find("1.75") != std::string::npos)
                    return true;
            return false;
        },
        100));

    f.gcode_->processCommands({"DISABLE_FILAMENT_WIDTH_SENSOR"}, false);
    EXPECT_FALSE(sensor->isActive());
    f.gcode_->processCommands({"ENABLE_FILAMENT_WIDTH_SENSOR"}, false);
    EXPECT_TRUE(sensor->isActive());
}

TEST(HallWidthSensor, TwoPointCalibrationComputesDiameter)
{
    WidthFixture f(hallConfig(), "hall");
    ASSERT_NE(f.hallObj_, nullptr);
    auto* sensor =
        dynamic_cast<HallFilamentWidthSensor*>(f.hallObj_.get());
    ASSERT_NE(sensor, nullptr);
    for (int i = 0; i < 50; ++i)
        f.base_->pump(0.01);

    auto adc1 = f.adc("A0");
    auto adc2 = f.adc("A1");
    ASSERT_NE(adc1, nullptr);
    ASSERT_NE(adc2, nullptr);

    // r1+r2 = 10500 -> diameterNew = 2.0mm; repeated pairs converge
    // diameter_ -> 2.0 via the (5*d + new)/6 filter.
    for (int i = 0; i < 40; ++i) {
        adc1->inject(0.50); // 5000
        adc2->inject(0.55); // 5500
    }
    EXPECT_NEAR(sensor->diameter(), 2.0, 0.005);
}

TEST(HallWidthSensor, RunoutWhenDiameterOutOfRange)
{
    WidthFixture f(hallConfig(), "hall");
    ASSERT_NE(f.hallObj_, nullptr);
    auto* sensor =
        dynamic_cast<HallFilamentWidthSensor*>(f.hallObj_.get());
    ASSERT_NE(sensor, nullptr);

    // Past the 2s RunoutHelper init window while diameter is in range
    // (nominal 1.75 within [1.0, 1.2]) — wait, max_difference=0.2 makes
    // maxDiameter_=1.95 so 1.75 is in range -> detected.
    for (int i = 0; i < 230; ++i)
        f.base_->pump(0.01);
    StatusMap st = sensor->getStatus(f.base_->reactor.monotonic());
    EXPECT_TRUE(std::get<bool>(
        st.items.at("filament_detected").data));

    // Drive the calibrated diameter below min_diameter (1.0): raws
    // summing to 9000 -> dia = 0.5/1000*(9000-9500)+1.5 = 1.25... still
    // above 1.0; use sum=8000 -> 1.0 boundary; sum=7000 -> 0.75.
    auto adc1 = f.adc("A0");
    auto adc2 = f.adc("A1");
    for (int i = 0; i < 30; ++i) {
        adc1->inject(0.35); // 3500
        adc2->inject(0.35); // 3500 -> sum 7000 -> dia 0.75
    }
    // Timer ticks every 1s; the runout edge fires M117 RUNOUT through a
    // detached script task, which needs several more reactor cycles
    // (callback dispatch, gcode mutex, script commands) after the
    // detected flag flips — wait for the message itself.
    auto* ds = dynamic_cast<PrinterObject*>(
        f.printer->lookupObject("display_status", nullptr).get());
    ASSERT_NE(ds, nullptr);
    EXPECT_TRUE(f.runUntil([&] {
        st = sensor->getStatus(f.base_->reactor.monotonic());
        if (std::get<bool>(st.items.at("filament_detected").data))
            return false;
        StatusMap dst = ds->getStatus(0.);
        auto it = dst.items.find("message");
        if (it == dst.items.end())
            return false;
        const auto* m = std::get_if<std::string>(&it->second.data);
        return m && *m == "RUNOUT";
    }, 400));

    StatusMap dst = ds->getStatus(0.);
    auto it = dst.items.find("message");
    ASSERT_NE(it, dst.items.end());
    const auto* msg = std::get_if<std::string>(&it->second.data);
    ASSERT_NE(msg, nullptr);
    EXPECT_EQ(*msg, "RUNOUT");
}
