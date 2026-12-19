// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_master_z_thermal_adjust.cpp
 * @brief KLIPPY master — z_thermal_adjust parity: the gcode_move
 *        transform that offsets Z by -temp_coeff*(smoothed_temp -
 *        ref_temperature), the SET_Z_THERMAL_ADJUST command, sensor
 *        smoothing, and the homing reference capture, driven over the
 *        loopback MCU fixture so gcode_move/toolhead are real objects.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "master_mcu_fixture.hpp"

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/Extruder.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMove.hpp"
#include "tether/klipper/host/HeaterModules.hpp"
#include "tether/klipper/host/Heaters.hpp"
#include "tether/klipper/host/StatusTypes.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/host/ZThermalAdjust.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;

namespace {

/// Sensor whose temperature the test drives explicitly; captures the
/// callback z_thermal_adjust installs via setup_callback.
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

    /// Deliver one sensor reading (upstream temperature_callback args).
    void report(double readTime, double temp)
    {
        temp_ = temp;
        if (cb_)
            cb_(readTime, temp);
    }

    std::function<void(double, double)> cb_;
    double temp_ = 0.;
};

/// cartesianConfig() + extruder + [z_thermal_adjust].  @p ztaExtra is
/// appended inside the [z_thermal_adjust] section (it is the last
/// section in the file) so tests can override upstream defaults
/// (z_adjust_off_above / max_z_adjustment) without duplicating keys.
std::string ztaConfig(const std::string& ztaExtra = "")
{
    return cartesianConfig() +
           std::string(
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
               "\n[z_thermal_adjust]\n"
               "sensor_type = test_sensor\n"
               "min_temp = 0\n"
               "max_temp = 100\n"
               "temp_coeff = 0.005\n"
               "smooth_time = 2\n") +
           ztaExtra;
}

/// Full-MCU fixture: heaters + fake sensor factory, real toolhead /
/// gcode_move / homing / extruder, then [z_thermal_adjust] loaded
/// before klippy:connect so its transform registers.
struct Fixture {
    explicit Fixture(const std::string& ztaExtra = "")
        : f(ztaConfig(ztaExtra), [](ModuleRegistry& reg) {
              registerHeaterModules(reg);
              registerZThermalAdjustModule(reg);
          })
    {
        printer = f.printer.get();
        gcode_ = dynamic_cast<GcodeDispatch*>(
            printer->lookupObject("gcode", nullptr).get());
        gcode_->registerOutputHandler(
            [this](const std::string& m) { out.push_back(m); });

        ConfigWrapper root0 = f.rootSection();
        auto pheaters = std::dynamic_pointer_cast<PrinterHeaters>(
            printer->loadObject(root0, "heaters"));
        if (!pheaters)
            throw std::runtime_error("heaters object missing");
        pheaters->addSensorFactory(
            "test_sensor",
            [this](ConfigWrapper&) {
                sensor_ = std::make_shared<FakeSensor>();
                return sensor_;
            });

        // Same load order as the exclude_object MoveFixture.
        ConfigWrapper toolheadCfg = f.section("printer");
        toolhead_ = std::make_shared<ToolHead>(toolheadCfg);
        printer->addObject("toolhead", toolhead_);
        ConfigWrapper root = f.rootSection();
        for (const char* name : {"gcode_move", "homing"})
            if (printer->moduleRegistry().hasModule(name))
                printer->loadObject(root, name);
        addPrinterObjectsExtruder(root);
        auto obj = printer->loadObject(root, "z_thermal_adjust");
        zta_ = dynamic_cast<ZThermalAdjust*>(obj.get());
        ztaObj_ = obj;
        if (!zta_)
            throw std::runtime_error("z_thermal_adjust object missing");

        f.connectPrinter();
        printer->sendEvent("klippy:ready");
        f.pump(0.01);

        // Mark axes homed directly (same as the exclude_object tests) —
        // moves only need check_move to pass, not a real G28.
        toolhead_->setPosition({0., 0., 0., 0.}, "xyz");
    }

    void send(const std::string& cmd)
    {
        gcode_->processCommands({cmd}, false);
    }

    /// Physical (post-transform) toolhead position.
    std::vector<double> pos() const
    {
        const auto p = toolhead_->getPosition();
        return {p.begin(), p.end()};
    }

    std::string output() const
    {
        std::string s;
        for (const auto& m : out)
            s += m + "|";
        return s;
    }

    StatusMap status()
    {
        return zta_->getStatus(f.reactor.monotonic());
    }

    double statusNum(const char* key)
    {
        StatusMap st = status();
        const auto it = st.items.find(key);
        if (it == st.items.end())
            return -1e9;
        if (const auto* d = std::get_if<double>(&it->second.data))
            return *d;
        if (const auto* i = std::get_if<int64_t>(&it->second.data))
            return static_cast<double>(*i);
        return -1e9;
    }

    bool statusBool(const char* key)
    {
        StatusMap st = status();
        const auto it = st.items.find(key);
        if (it == st.items.end())
            return false;
        if (const auto* b = std::get_if<bool>(&it->second.data))
            return *b;
        return false;
    }

    /// Deliver a sensor reading at an explicit monotonic time.
    void sense(double time, double temp)
    {
        ASSERT_NE(sensor_, nullptr);
        sensor_->report(time, temp);
    }

    /// Fire homing:home_rails_end with the given homed axis indices —
    /// the args[0] status-array contract GCodeMove consumes.
    void homeAxes(std::initializer_list<int64_t> axes)
    {
        StatusList list;
        for (int64_t a : axes)
            list.items.push_back(statusInt(a));
        EventArgs args;
        args.push_back(statusArray(std::move(list)));
        args.push_back(statusNull());
        printer->sendEvent("homing:home_rails_end", args);
    }

    HomingFixture f;
    Printer* printer = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    std::shared_ptr<ToolHead> toolhead_;
    std::shared_ptr<PrinterObject> ztaObj_;
    ZThermalAdjust* zta_ = nullptr;
    std::shared_ptr<FakeSensor> sensor_;
    std::vector<std::string> out;
};

} // namespace

TEST(ZThermalAdjustMaster, StatusReportsDefaults)
{
    Fixture fx;
    ASSERT_NE(fx.zta_, nullptr);

    StatusMap st = fx.status();
    for (const char* key :
         {"temperature", "measured_min_temp", "measured_max_temp",
          "current_z_adjust", "z_adjust_ref_temperature", "enabled"})
        EXPECT_TRUE(st.items.count(key)) << "missing status key " << key;

    EXPECT_TRUE(fx.statusBool("enabled"));
    EXPECT_DOUBLE_EQ(fx.statusNum("temperature"), 0.);
    EXPECT_DOUBLE_EQ(fx.statusNum("current_z_adjust"), 0.);
    EXPECT_DOUBLE_EQ(fx.statusNum("z_adjust_ref_temperature"), 0.);
}

TEST(ZThermalAdjustMaster, SetCommandUpdatesParamsAndResponds)
{
    Fixture fx;
    fx.out.clear();

    fx.send("SET_Z_THERMAL_ADJUST TEMP_COEFF=0.01 REF_TEMP=25 ENABLE=0");

    const std::string output = fx.output();
    EXPECT_NE(output.find("temp_coeff: 0.010000"), std::string::npos)
        << "output was: " << output;
    EXPECT_NE(output.find("ref_temp: 25.00 degC (manual)"),
              std::string::npos)
        << "output was: " << output;
    EXPECT_NE(output.find("0 (disabled)"), std::string::npos)
        << "output was: " << output;

    EXPECT_FALSE(fx.statusBool("enabled"));
    EXPECT_DOUBLE_EQ(fx.statusNum("z_adjust_ref_temperature"), 25.);
}

TEST(ZThermalAdjustMaster, SetCommandBareReportsState)
{
    Fixture fx;
    fx.out.clear();
    fx.send("SET_Z_THERMAL_ADJUST");
    EXPECT_NE(fx.output().find("enable: 1 (enabled)"), std::string::npos)
        << "output was: " << fx.output();
}

TEST(ZThermalAdjustMaster, SetCommandValidatesParams)
{
    Fixture fx;
    EXPECT_THROW(fx.send("SET_Z_THERMAL_ADJUST ENABLE=2"), CommandError);
    EXPECT_THROW(fx.send("SET_Z_THERMAL_ADJUST TEMP_COEFF=5"),
                 CommandError);
    EXPECT_THROW(fx.send("SET_Z_THERMAL_ADJUST REF_TEMP=-300"),
                 CommandError);
}

TEST(ZThermalAdjustMaster, ZMoveAppliesTemperatureAdjustment)
{
    Fixture fx;
    fx.send("SET_Z_THERMAL_ADJUST REF_TEMP=20");
    // t=200 -> time_diff >> smooth_time so the reading fully adopts.
    fx.sense(200., 40.);
    EXPECT_DOUBLE_EQ(fx.statusNum("temperature"), 40.);

    // XY change forces calc_adjust: z = 10 + (-0.005 * 20) = 9.9.
    fx.send("G1 X1 Z10 F600");
    fx.f.pump(0.05);
    const auto p = fx.pos();
    ASSERT_GE(p.size(), 3u);
    EXPECT_NEAR(p[0], 1., 0.01);
    EXPECT_NEAR(p[2], 9.9, 0.005) << "physical Z must be adjusted";
    EXPECT_NEAR(fx.statusNum("current_z_adjust"), -0.1, 1e-9);
}

TEST(ZThermalAdjustMaster, ZOnlyAndExtrudeMovesReuseLastAdjustment)
{
    Fixture fx;
    fx.send("SET_Z_THERMAL_ADJUST REF_TEMP=20");
    fx.sense(200., 40.);

    // XY move establishes last_z_adjust_mm = -0.1.
    fx.send("G1 X1 Z10 F600");
    fx.f.pump(0.05);
    EXPECT_NEAR(fx.pos()[2], 9.9, 0.005);

    // Z-only move (XY unchanged): reuses last_z_adjust_mm.
    fx.send("G1 Z5 F600");
    fx.f.pump(0.05);
    EXPECT_NEAR(fx.pos()[2], 4.9, 0.005)
        << "Z-only move must reuse the last adjustment";

    // Extrude-only move: same XY -> last_z_adjust_mm again, E advances.
    fx.send("G1 E1 F600");
    fx.f.pump(0.05);
    const auto p = fx.pos();
    ASSERT_GE(p.size(), 4u);
    EXPECT_NEAR(p[2], 4.9, 0.005);
    EXPECT_NEAR(p[3], 1., 0.01);
}

TEST(ZThermalAdjustMaster, DisableKeepsLastAdjustment)
{
    Fixture fx;
    fx.send("SET_Z_THERMAL_ADJUST REF_TEMP=20");
    fx.sense(200., 40.);
    fx.send("G1 X1 Z10 F600");
    fx.f.pump(0.05);
    EXPECT_NEAR(fx.pos()[2], 9.9, 0.005);

    // ENABLE=0 freezes the current adjustment on subsequent moves
    // (upstream: disabled moves still apply last_z_adjust_mm).
    fx.send("SET_Z_THERMAL_ADJUST ENABLE=0");
    fx.send("G1 X2 Z8 F600");
    fx.f.pump(0.05);
    EXPECT_NEAR(fx.pos()[2], 7.9, 0.005);

    // Re-enable: calc_adjust resumes and re-applies the live value.
    fx.send("SET_Z_THERMAL_ADJUST ENABLE=1");
    fx.send("G1 X3 Z8 F600");
    fx.f.pump(0.05);
    EXPECT_NEAR(fx.pos()[2], 7.9, 0.005);
}

TEST(ZThermalAdjustMaster, MaxZAdjustmentClamps)
{
    // max_z_adjustment = 0.05 -> adjust -0.1 clamps to -0.05.
    Fixture fx("\nmax_z_adjustment = 0.05\n");
    fx.send("SET_Z_THERMAL_ADJUST REF_TEMP=20");
    fx.sense(200., 40.);

    fx.send("G1 X1 Z10 F600");
    fx.f.pump(0.05);
    EXPECT_NEAR(fx.pos()[2], 9.95, 0.005);
    EXPECT_NEAR(fx.statusNum("current_z_adjust"), -0.05, 1e-9);
}

TEST(ZThermalAdjustMaster, SmallDeltaBelowStepDistanceIgnored)
{
    Fixture fx;
    fx.send("SET_Z_THERMAL_ADJUST REF_TEMP=20");
    // delta_t = 1C -> adjust = -0.005mm < z_step_dist (0.0125mm).
    fx.sense(200., 21.);

    fx.send("G1 X1 Z10 F600");
    fx.f.pump(0.05);
    EXPECT_NEAR(fx.pos()[2], 10., 0.005)
        << "sub-step adjustments must be ignored";
    EXPECT_DOUBLE_EQ(fx.statusNum("current_z_adjust"), 0.);
}

TEST(ZThermalAdjustMaster, OffAboveZSkipsAdjustmentUpdate)
{
    // z_adjust_off_above = 5: pos[2] >= 5 skips the z_adjust_mm update
    // entirely (the stale value still applies, but it stays 0 here).
    Fixture fx("\nz_adjust_off_above = 5\n");
    fx.send("SET_Z_THERMAL_ADJUST REF_TEMP=20");
    fx.sense(200., 40.);

    // Above the cutoff: no update, z_adjust_mm stays 0 -> z exact.
    fx.send("G1 X1 Z10 F600");
    fx.f.pump(0.05);
    EXPECT_NEAR(fx.pos()[2], 10., 0.005);
    EXPECT_DOUBLE_EQ(fx.statusNum("current_z_adjust"), 0.);

    // Below the cutoff: update applies -> z = 3 - 0.1 = 2.9.
    fx.send("G1 X2 Z3 F600");
    fx.f.pump(0.05);
    EXPECT_NEAR(fx.pos()[2], 2.9, 0.005);
    EXPECT_NEAR(fx.statusNum("current_z_adjust"), -0.1, 1e-9);
}

TEST(ZThermalAdjustMaster, HomingEventCapturesReference)
{
    Fixture fx;
    fx.sense(200., 35.);
    EXPECT_DOUBLE_EQ(fx.statusNum("temperature"), 35.);

    // Z (axis 2) homing captures the smoothed temperature as reference.
    fx.homeAxes({0, 1, 2});
    EXPECT_DOUBLE_EQ(fx.statusNum("z_adjust_ref_temperature"), 35.);

    // A manual override is cleared by the next Z homing.
    fx.send("SET_Z_THERMAL_ADJUST REF_TEMP=10");
    EXPECT_DOUBLE_EQ(fx.statusNum("z_adjust_ref_temperature"), 10.);
    fx.homeAxes({2});
    EXPECT_DOUBLE_EQ(fx.statusNum("z_adjust_ref_temperature"), 35.);

    // Non-Z homing does not touch the reference.
    fx.send("SET_Z_THERMAL_ADJUST REF_TEMP=10");
    fx.homeAxes({0, 1});
    EXPECT_DOUBLE_EQ(fx.statusNum("z_adjust_ref_temperature"), 10.);
}

TEST(ZThermalAdjustMaster, TemperatureSmoothingFollowsSmoothTime)
{
    Fixture fx;
    // First reading fully adopts (time_diff >> smooth_time=2).
    fx.sense(200., 20.);
    EXPECT_DOUBLE_EQ(fx.statusNum("temperature"), 20.);

    // 0.5s later a jump to 40: adj_time = 0.5/2 = 0.25 ->
    // smoothed = 20 + 20*0.25 = 25.
    fx.sense(200.5, 40.);
    EXPECT_NEAR(fx.statusNum("temperature"), 25., 1e-9);

    // getTemp (ITempSource) reports the same smoothed value.
    const auto [temp, target] =
        fx.zta_->getTemp(fx.f.reactor.monotonic());
    EXPECT_DOUBLE_EQ(temp, 25.);
    EXPECT_DOUBLE_EQ(target, 0.);
}

TEST(ZThermalAdjustMaster, StatsReportsSmoothedTemp)
{
    Fixture fx;
    fx.sense(200., 42.5);
    const auto [busy, msg] = fx.zta_->stats(fx.f.reactor.monotonic());
    EXPECT_FALSE(busy);
    EXPECT_NE(msg.find("z_thermal_adjust: temp=42.5"), std::string::npos)
        << "stats was: " << msg;
}
