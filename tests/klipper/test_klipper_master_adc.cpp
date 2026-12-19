// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_master_adc.cpp
 * @brief E2E coverage for the [adc_temperature] -> MCUAdc path:
 *        config_analog_in/query_analog_in wire encoding (pin-name
 *        resolution, sample timing, min/max ADC derived from
 *        min_temp/max_temp, range_check_count) and analog_in_state
 *        decode into temperature + measured_min/max_temp status.
 */

#include <gtest/gtest.h>

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "master_mcu_fixture.hpp"

#include "tether/klipper/host/AdcSensorModules.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/HeaterModules.hpp"
#include "tether/klipper/host/Heaters.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/StatusTypes.hpp"
#include "tether/klipper/host/TemperatureModules.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;

namespace {

std::string adcConfig()
{
    return std::string(
        "[mcu]\n"
        "serial = /tmp/klipper_homing_test\n"
        "\n"
        "[adc_temperature]\n"
        "\n"
        "[query_adc]\n"
        "\n"
        "[error_mcu]\n"
        "\n"
        "[temperature_sensor adctest]\n"
        "sensor_type = AD595\n"
        "sensor_pin = mcu:PA0\n"
        "min_temp = 0\n"
        "max_temp = 300\n");
}

/// Captures the analog config/query commands the host emits during
/// klippy:connect and records the query oid for analog_in_state replies.
struct AdcWire {
    void attach(device::KlipperDevice& dev)
    {
        dev.onCommand(
            "config_analog_in oid=%c pin=%u",
            [this](const std::vector<protocol::ParamValue>& p) {
                if (p.size() >= 2) {
                    configOid_ = p[0].integer;
                    pin_ = static_cast<int>(p[1].integer);
                }
            });
        dev.onCommand(
            "query_analog_in oid=%c clock=%u sample_ticks=%u"
            " sample_count=%c rest_ticks=%u bytes_per_report=%c"
            " min_value=%hu max_value=%hu range_check_count=%c",
            [this](const std::vector<protocol::ParamValue>& p) {
                if (p.size() < 9)
                    return;
                queryOid_ = p[0].integer;
                clock_ = static_cast<uint32_t>(p[1].integer);
                sampleTicks_ = p[2].integer;
                sampleCount_ = p[3].integer;
                restTicks_ = p[4].integer;
                bytesPerReport_ = p[5].integer;
                minValue_ = p[6].integer;
                maxValue_ = p[7].integer;
                rangeCheckCount_ = p[8].integer;
            });
    }

    /// Emit one analog_in_state frame carrying a single LE-u16 sample.
    void report(device::KlipperDevice& dev, uint16_t raw,
                uint32_t nextClock = 0)
    {
        dev.sendResponse(
            "analog_in_state oid=%c next_clock=%u values=%*s",
            {intParam(queryOid_), intParam(nextClock),
             bytesParam(std::vector<uint8_t>{
                 static_cast<uint8_t>(raw & 0xff),
                 static_cast<uint8_t>(raw >> 8)})});
    }

    int configOid_ = -1;
    int queryOid_ = -1;
    int pin_ = -1;
    uint32_t clock_ = 0;
    int32_t sampleTicks_ = -1;
    int32_t sampleCount_ = -1;
    int32_t restTicks_ = -1;
    int32_t bytesPerReport_ = -1;
    int32_t minValue_ = -1;
    int32_t maxValue_ = -1;
    int32_t rangeCheckCount_ = -1;
};

struct AdcFixture {
    AdcFixture()
        : f(adcConfig(), [](ModuleRegistry& reg) {
              registerHeaterModules(reg);
              registerTemperatureModules(reg);
          })
    {
        wire.attach(*f.dev_);
        ConfigWrapper root = f.rootSection();
        // [adc_temperature] registers the AD595 factory; the
        // temperature_sensor section then resolves sensor_type.
        f.printer->loadObject(root, "adc_temperature");
        sensorObj_ = f.printer->loadObject(root,
                                           "temperature_sensor adctest");
        sensor_ = dynamic_cast<PrinterSensorGeneric*>(sensorObj_.get());
        if (!sensor_)
            ADD_FAILURE() << "temperature_sensor is not a "
                             "PrinterSensorGeneric";
        f.printer->setLogSink([this](const std::string& msg) {
            logs_.push_back(msg);
        });
        f.connectPrinter();
        f.printer->sendEvent("klippy:ready");
        if (f.printer->isShutdown()) {
            std::string dump;
            for (const auto& l : logs_)
                dump += "\n  " + l;
            ADD_FAILURE() << "printer shutdown during connect" << dump;
        }
    }

    std::vector<std::string> logs_;

    double statusField(const char* key) const
    {
        StatusMap st = sensor_->getStatus(f.reactor.monotonic());
        const auto it = st.items.find(key);
        if (it == st.items.end())
            return -999.;
        if (const auto* d = std::get_if<double>(&it->second.data))
            return *d;
        return -999.;
    }

    bool pumpUntil(std::function<bool()> pred, int iters = 20000)
    {
        return f.pumpUntil(pred, iters);
    }

    HomingFixture f;
    AdcWire wire;
    std::shared_ptr<PrinterObject> sensorObj_;
    PrinterSensorGeneric* sensor_ = nullptr;
};

/// Per-pin wire capture for adc_scaled: vref/vssa/consumer each get
/// their own config_analog_in + query_analog_in, keyed by pin number.
struct AdcScaledWire {
    void attach(device::KlipperDevice& dev)
    {
        dev.onCommand(
            "config_analog_in oid=%c pin=%u",
            [this](const std::vector<protocol::ParamValue>& p) {
                if (p.size() >= 2) {
                    const int pin = static_cast<int>(p[1].integer);
                    oidByPin_[pin] = p[0].integer;
                    ++configCount_;
                }
            });
        dev.onCommand(
            "query_analog_in oid=%c clock=%u sample_ticks=%u"
            " sample_count=%c rest_ticks=%u bytes_per_report=%c"
            " min_value=%hu max_value=%hu range_check_count=%c",
            [this](const std::vector<protocol::ParamValue>& p) {
                if (p.size() < 9)
                    return;
                const int oid = p[0].integer;
                Query q;
                q.sampleCount = p[3].integer;
                q.minValue = p[6].integer;
                q.maxValue = p[7].integer;
                q.rangeCheckCount = p[8].integer;
                queryByOid_[oid] = q;
                restTicks_ = p[4].integer; // rest_ticks, same for all
            });
    }

    void report(device::KlipperDevice& dev, int pin, uint16_t raw)
    {
        const auto it = oidByPin_.find(pin);
        ASSERT_NE(it, oidByPin_.end()) << "no config_analog_in for pin "
                                       << pin;
        // Firmware stamps each report with the clock of the NEXT
        // sample; calc_smooth needs a sane (increasing, positive)
        // readTime, so hand out monotonically increasing next_clock
        // values spaced by rest_ticks.
        const uint32_t nextClock =
            static_cast<uint32_t>(nextClock_);
        nextClock_ += restTicks_ > 0 ? restTicks_ : 54000000;
        dev.sendResponse(
            "analog_in_state oid=%c next_clock=%u values=%*s",
            {intParam(it->second), intParam(nextClock),
             bytesParam(std::vector<uint8_t>{
                 static_cast<uint8_t>(raw & 0xff),
                 static_cast<uint8_t>(raw >> 8)})});
    }

    struct Query {
        int32_t sampleCount = -1;
        int32_t minValue = -1;
        int32_t maxValue = -1;
        int32_t rangeCheckCount = -1;
    };

    int configCount_ = 0;
    int64_t restTicks_ = 54000000;
    int64_t nextClock_ = 2 * 54000000; // first readTime lands > 0
    std::map<int, int> oidByPin_;
    std::map<int, Query> queryByOid_;
};

std::string adcScaledConfig()
{
    return std::string(
        "[mcu]\n"
        "serial = /tmp/klipper_homing_test\n"
        "\n"
        "[adc_scaled scaled]\n"
        "vref_pin = mcu:PA1\n"
        "vssa_pin = mcu:PA2\n"
        "smooth_time = 0.01\n"
        "\n"
        "[adc_temperature]\n"
        "\n"
        "[query_adc]\n"
        "\n"
        "[error_mcu]\n"
        "\n"
        "[temperature_sensor adctest]\n"
        "sensor_type = AD595\n"
        "sensor_pin = scaled:PA0\n"
        "min_temp = 0\n"
        "max_temp = 300\n");
}

struct AdcScaledFixture {
    AdcScaledFixture()
        : f(adcScaledConfig(), [](ModuleRegistry& reg) {
              registerAdcSensorModules(reg);
              registerHeaterModules(reg);
              registerTemperatureModules(reg);
          })
    {
        wire.attach(*f.dev_);
        ConfigWrapper root = f.rootSection();
        f.printer->loadObject(root, "adc_scaled scaled");
        f.printer->loadObject(root, "adc_temperature");
        sensorObj_ =
            f.printer->loadObject(root, "temperature_sensor adctest");
        sensor_ = dynamic_cast<PrinterSensorGeneric*>(sensorObj_.get());
        if (!sensor_)
            ADD_FAILURE() << "temperature_sensor is not a "
                             "PrinterSensorGeneric";
        f.printer->setLogSink([this](const std::string& msg) {
            logs_.push_back(msg);
        });
        f.connectPrinter();
        f.printer->sendEvent("klippy:ready");
        if (f.printer->isShutdown()) {
            std::string dump;
            for (const auto& l : logs_)
                dump += "\n  " + l;
            ADD_FAILURE() << "printer shutdown during connect" << dump;
        }
    }

    double statusField(const char* key) const
    {
        StatusMap st = sensor_->getStatus(f.reactor.monotonic());
        const auto it = st.items.find(key);
        if (it == st.items.end())
            return -999.;
        if (const auto* d = std::get_if<double>(&it->second.data))
            return *d;
        return -999.;
    }

    std::vector<std::string> logs_;
    HomingFixture f;
    AdcScaledWire wire;
    std::shared_ptr<PrinterObject> sensorObj_;
    PrinterSensorGeneric* sensor_ = nullptr;
};

std::string adc1x1xConfig()
{
    return std::string(
        "[mcu]\n"
        "serial = /tmp/klipper_homing_test\n"
        "\n"
        "[ads1x1x myadc]\n"
        "chip = ADS1115\n"
        "adc_voltage = 4.096\n"
        "\n"
        "[adc_temperature]\n"
        "\n"
        "[query_adc]\n"
        "\n"
        "[error_mcu]\n"
        "\n"
        "[temperature_sensor adctest]\n"
        "sensor_type = AD595\n"
        "sensor_pin = myadc:AIN0\n"
        "min_temp = 0\n"
        "max_temp = 300\n");
}

struct Adc1x1xFixture {
    Adc1x1xFixture()
        : f(adc1x1xConfig(), [](ModuleRegistry& reg) {
              registerAdcSensorModules(reg);
              registerHeaterModules(reg);
              registerTemperatureModules(reg);
          })
    {
        i2c.attach(*f.dev_);
        ConfigWrapper root = f.rootSection();
        f.printer->loadObject(root, "ads1x1x myadc");
        f.printer->loadObject(root, "adc_temperature");
        sensorObj_ =
            f.printer->loadObject(root, "temperature_sensor adctest");
        sensor_ = dynamic_cast<PrinterSensorGeneric*>(sensorObj_.get());
        if (!sensor_)
            ADD_FAILURE() << "temperature_sensor is not a "
                             "PrinterSensorGeneric";
        f.printer->setLogSink([this](const std::string& msg) {
            logs_.push_back(msg);
        });
        // ADS1115 registers: 0x01 config (OS_SINGLE set -> conversion
        // ready), 0x00 conversion = 6650 -> targetValue 6650/32767
        // (pga/adc_voltage = 1) -> AD595 ~100 C.
        i2c.regs[0x01] = {0x80, 0x00};
        i2c.regs[0x00] = {0x19, 0xFA};
        f.connectPrinter();
        f.printer->sendEvent("klippy:ready");
        if (f.printer->isShutdown()) {
            std::string dump;
            for (const auto& l : logs_)
                dump += "\n  " + l;
            ADD_FAILURE() << "printer shutdown during connect" << dump;
        }
    }

    double statusField(const char* key) const
    {
        StatusMap st = sensor_->getStatus(f.reactor.monotonic());
        const auto it = st.items.find(key);
        if (it == st.items.end())
            return -999.;
        if (const auto* d = std::get_if<double>(&it->second.data))
            return *d;
        return -999.;
    }

    std::vector<std::string> logs_;
    HomingFixture f;
    FakeI2cDevice i2c;
    std::shared_ptr<PrinterObject> sensorObj_;
    PrinterSensorGeneric* sensor_ = nullptr;
};

} // namespace

TEST(AdcTemperature, QueryAnalogInWireEncoding)
{
    // min_temp=0 / max_temp=300 through the AD595 LinearVoltage
    // reverse-interpolate to adc 0.00054 / 0.6044; scaled by
    // sample_count*ADC_MAX = 8*4095 = 32760 -> min_value=17,
    // max_value=ceil(19800.06)=19801.
    AdcFixture fx;
    ASSERT_NE(fx.sensor_, nullptr);
    ASSERT_EQ(fx.wire.configOid_ >= 0, true);
    ASSERT_EQ(fx.wire.queryOid_ >= 0, true);
    EXPECT_EQ(fx.wire.pin_, 0); // PA0 resolves through the pin enum
    EXPECT_EQ(fx.wire.sampleCount_, 8);
    EXPECT_EQ(fx.wire.sampleTicks_, 180000);   // 0.001 s @ 180 MHz
    EXPECT_EQ(fx.wire.restTicks_, 54000000);   // 0.300 s @ 180 MHz
    EXPECT_EQ(fx.wire.bytesPerReport_, 2);     // batch_num=1 * u16
    EXPECT_EQ(fx.wire.minValue_, 17);
    EXPECT_EQ(fx.wire.maxValue_, 19801);
    EXPECT_EQ(fx.wire.rangeCheckCount_, 4);
}

TEST(AdcTemperature, AnalogInStateDecodesTemperature)
{
    AdcFixture fx;
    ASSERT_NE(fx.sensor_, nullptr);
    ASSERT_GE(fx.wire.queryOid_, 0);

    // raw=6650 -> adc=6650/32760=0.20299 -> AD595 temp ~99.996 C.
    fx.wire.report(*fx.f.dev_, 6650);
    ASSERT_TRUE(fx.pumpUntil([&] {
        return fx.statusField("temperature") > 90.;
    }));
    EXPECT_NEAR(fx.statusField("temperature"), 100.0, 0.02);
    EXPECT_NEAR(fx.statusField("measured_min_temp"), 100.0, 0.02);
    EXPECT_NEAR(fx.statusField("measured_max_temp"), 100.0, 0.02);
}

TEST(AdcTemperature, BatchedSamplesReportLatestAndMinMax)
{
    AdcFixture fx;
    ASSERT_NE(fx.sensor_, nullptr);
    ASSERT_GE(fx.wire.queryOid_, 0);

    // Two reports: ~100 C then ~250 C. measured_min/max must bracket.
    fx.wire.report(*fx.f.dev_, 6650);  // ~99.996 C
    ASSERT_TRUE(fx.pumpUntil([&] {
        return fx.statusField("temperature") > 90.;
    }));
    fx.wire.report(*fx.f.dev_, 8192);  // ~123.1 C
    ASSERT_TRUE(fx.pumpUntil([&] {
        return fx.statusField("temperature") > 110.;
    }));
    EXPECT_NEAR(fx.statusField("measured_min_temp"), 100.0, 0.02);
    EXPECT_NEAR(fx.statusField("measured_max_temp"), 123.1, 0.05);
}

TEST(AdcScaled, VrefVssaScaleConsumerSamples)
{
    // [adc_scaled scaled] wraps three MCU ADCs: vref=PA1, vssa=PA2,
    // and the temperature_sensor consumes scaled:PA0 -> inner MCUAdc
    // on PA0. Report vref=full-scale, vssa=0, consumer=half-scale:
    // scaled = (0.5 - 0) / (1.0 - 0) = 0.5 -> 2.5 V on the AD595 table
    // -> ~248.66 C.
    AdcScaledFixture fx;
    ASSERT_NE(fx.sensor_, nullptr);
    ASSERT_EQ(fx.wire.configCount_, 3);
    ASSERT_EQ(fx.wire.oidByPin_.count(0), 1u); // consumer PA0
    ASSERT_EQ(fx.wire.oidByPin_.count(1), 1u); // vref PA1
    ASSERT_EQ(fx.wire.oidByPin_.count(2), 1u); // vssa PA2

    // vref/vssa get default range (0..ADC_MAX*sample_count), no range
    // check; the consumer inherits the temperature_sensor's
    // min/max-derived bounds verbatim (upstream forwards them to the
    // inner mcu_adc unchanged).
    const auto& vq = fx.wire.queryByOid_.at(fx.wire.oidByPin_.at(1));
    EXPECT_EQ(vq.minValue, 0);
    EXPECT_EQ(vq.maxValue, 32760);
    EXPECT_EQ(vq.rangeCheckCount, 0);
    const auto& cq = fx.wire.queryByOid_.at(fx.wire.oidByPin_.at(0));
    EXPECT_EQ(cq.minValue, 17);
    EXPECT_EQ(cq.maxValue, 19801);
    EXPECT_EQ(cq.rangeCheckCount, 4);

    // Two rounds so calc_smooth converges regardless of the first
    // sample's timestamp (adjTime clamps to 1 once dt*smooth_rate > 1).
    for (int round = 0; round < 2; ++round) {
        fx.wire.report(*fx.f.dev_, 1, 32760); // vref -> adc 1.0
        fx.wire.report(*fx.f.dev_, 2, 0);     // vssa -> adc 0.0
        for (int i = 0; i < 500; ++i)
            fx.f.pump();
    }

    fx.wire.report(*fx.f.dev_, 0, 16380); // consumer raw adc 0.5
    ASSERT_TRUE(fx.f.pumpUntil([&] {
        return fx.statusField("temperature") > 200.;
    }, 20000));
    EXPECT_NEAR(fx.statusField("temperature"), 248.66, 0.5);
    EXPECT_NEAR(fx.statusField("measured_min_temp"), 248.66, 0.5);
    EXPECT_NEAR(fx.statusField("measured_max_temp"), 248.66, 0.5);
}

TEST(Adc1x1x, Ads1115SamplesTemperatureOverI2c)
{
    // [ads1x1x] is an I2C ADC pin chip: the sensor consumes
    // myadc:AIN0. Per sample the chip writes the config register
    // (single-shot, AIN0 mux, 4.096V PGA), polls config reg 0x01 for
    // OS_SINGLE, then reads the 16-bit conversion from reg 0x00.
    Adc1x1xFixture fx;
    ASSERT_NE(fx.sensor_, nullptr);

    ASSERT_TRUE(fx.f.pumpUntil([&] {
        return fx.statusField("temperature") > 90.;
    }));
    EXPECT_NEAR(fx.statusField("temperature"), 100.0, 0.1);

    // klippy:connect issues the general-call reset {0x06,0x00,0x00}
    // (queued pre-config and flushed once the bus is configured).
    bool sawReset = false;
    for (const auto& w : fx.i2c.writes)
        if (w == std::vector<uint8_t>{0x06, 0x00, 0x00})
            sawReset = true;
    EXPECT_TRUE(sawReset);

    // The config-register write carries pcfg = OS_SINGLE | AIN0 |
    // PGA 4.096V (0x0200) | MODE_SINGLE | comp fields | 8 SPS data
    // rate: 0x8000|0x4000|0x0200|0x0100|0x0003 = 0xC303.
    bool sawPcfg = false;
    for (const auto& w : fx.i2c.writes)
        if (w.size() == 3 && w[0] == 0x01 && w[1] == 0xC3 &&
            w[2] == 0x03)
            sawPcfg = true;
    EXPECT_TRUE(sawPcfg);
}
