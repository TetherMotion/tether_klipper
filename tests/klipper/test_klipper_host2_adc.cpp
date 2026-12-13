// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_host2_adc.cpp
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

#include "host2_mcu_fixture.hpp"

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

protocol::ParamValue bytesParam(const std::vector<uint8_t>& data)
{
    protocol::ParamValue p;
    p.bytes = data;
    p.isInteger = false;
    return p;
}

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
             bytesParam({static_cast<uint8_t>(raw & 0xff),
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
