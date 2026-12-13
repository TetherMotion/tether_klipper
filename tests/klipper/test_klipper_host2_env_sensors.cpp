// tests/klipper/test_klipper_host2_env_sensors.cpp
//
// Environmental/I2C sensor coverage over the loopback MCU fixture:
// the firmware-side i2c_transfer responder plays a register file so
// the real McuI2c -> i2c_response -> enum reverse-mapping -> sensor
// decode path is exercised end to end.
//
// This suite pins down a real upstream divergence fixed alongside it:
// upstream msgproto wraps enum-named response params in Enumeration
// and reverse-maps the wire integer to the key string; host2 used to
// deliver the raw integer, so i2c_bus_status could never equal
// "SUCCESS" and every legacy i2c_transfer reported a bus error.

#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "host2_mcu_fixture.hpp"

#include "tether/klipper/host/EnvSensorModules.hpp"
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

std::string sensorConfig(const std::string& extra = "")
{
    return std::string("[mcu]\nserial = /tmp/klipper_homing_test\n\n") +
           "[lm75]\n" + extra;
}

protocol::ParamValue bytesParam(const std::string& data)
{
    protocol::ParamValue p;
    p.bytes.assign(data.begin(), data.end());
    p.isInteger = false;
    return p;
}

/// Firmware-side I2C device: answers i2c_transfer from a small
/// register file keyed on the first write byte.  `status` selects the
/// i2c_bus_status enum wire value (0 = SUCCESS).
struct FakeI2cDevice {
    void attach(device::KlipperDevice& dev)
    {
        dev.onCommand(
            "i2c_transfer oid=%c write=%*s read_len=%u",
            [this, &dev](const std::vector<protocol::ParamValue>& p) {
                if (p.size() < 3)
                    return;
                const auto& w = p[1].bytes;
                const uint32_t readLen =
                    static_cast<uint32_t>(p[2].integer);
                writes.push_back(w);
                std::string resp;
                if (readLen > 0) {
                    auto it = regs.find(w.empty() ? 0 : w[0]);
                    if (it != regs.end())
                        resp.assign(it->second.begin(),
                                    it->second.end());
                    if (resp.size() < readLen)
                        resp.append(readLen - resp.size(), '\0');
                    resp.resize(readLen);
                }
                dev.sendResponse(
                    "i2c_response oid=%c i2c_bus_status=%c"
                    " response=%*s",
                    {p[0], intParam(status), bytesParam(resp)});
            });
    }

    std::map<uint8_t, std::vector<uint8_t>> regs;
    std::vector<std::vector<uint8_t>> writes;
    int32_t status = 0; // I2C_BUS_SUCCESS
};

struct SensorFixture {
    SensorFixture(const std::string& section,
                  const std::string& sectionCfg)
        : f(sensorConfig() + sectionCfg,
            [](ModuleRegistry& reg) {
                registerHeaterModules(reg);
                registerTemperatureModules(reg);
                registerEnvSensorModules(reg);
            })
    {
        i2c.attach(*f.dev_);
        ConfigWrapper root = f.rootSection();
        try {
            f.printer->loadObject(root, "heaters");
            f.printer->loadObject(root, "lm75");
            sensorObj_ = f.printer->loadObject(root, section);
        } catch (const std::exception& e) {
            ADD_FAILURE() << "object load failed: " << e.what();
            return;
        }
        sensor_ = dynamic_cast<PrinterSensorGeneric*>(sensorObj_.get());
        if (!sensor_)
            ADD_FAILURE() << "temperature_sensor is not a "
                             "PrinterSensorGeneric";
        f.connectPrinter();
    }

    bool pumpUntil(std::function<bool()> pred, int iters = 20000)
    {
        return f.pumpUntil(pred, iters);
    }

    double temperature() const
    {
        StatusMap st = sensor_->getStatus(f.reactor.monotonic());
        const auto it = st.items.find("temperature");
        if (it == st.items.end())
            return -999.;
        if (const auto* d = std::get_if<double>(&it->second.data))
            return *d;
        return -999.;
    }

    HomingFixture f;
    FakeI2cDevice i2c;
    std::shared_ptr<PrinterObject> sensorObj_;
    PrinterSensorGeneric* sensor_ = nullptr;
};

} // namespace

TEST(EnvSensorLm75, SamplesTemperatureOverI2cTransfer)
{
    // LM75 TEMP register 0x00: {integer, lsb<<7} -> degC at 0.5 resolution.
    // 0x19,0x80 -> 25 + 1*0.5 = 25.5 C.
    SensorFixture fx("temperature_sensor lm75test",
                     "[temperature_sensor lm75test]\n"
                     "sensor_type = LM75\nlm75_report_time = 0.5\n");
    ASSERT_NE(fx.sensor_, nullptr);
    fx.i2c.regs[0x07] = {0x00};       // PRODID (init probe)
    fx.i2c.regs[0x00] = {0x19, 0x80}; // TEMP -> 25.5 C

    // The init/sample coroutines run on klippy:connect + the report
    // timer; pump until a TEMP read has been issued and reported.
    ASSERT_TRUE(fx.pumpUntil([&] {
        for (const auto& w : fx.i2c.writes)
            if (w == std::vector<uint8_t>{0x00})
                return fx.temperature() > 20.;
        return false;
    }));

    // TEMP reads (register 0x00) went over the legacy i2c_transfer
    // path.  The best-effort PRODID probe in initSensor may or may not
    // appear depending on whether the async MCU config handshake has
    // finished i2c_set_bus when klippy:connect fires — upstream
    // swallows that error identically, so it is not asserted.
    bool sawTemp = false;
    for (const auto& w : fx.i2c.writes)
        if (w == std::vector<uint8_t>{0x00})
            sawTemp = true;
    EXPECT_TRUE(sawTemp) << "LM75 never read TEMP";
    EXPECT_NEAR(fx.temperature(), 25.5, 0.01);
}

TEST(EnvSensorLm75, BusErrorInvokesShutdown)
{
    // i2c_bus_status=NACK must surface as the upstream "NACK" string
    // (enum reverse-mapping) and trigger invoke_shutdown — the bug
    // this suite pins: raw ints never equalled "SUCCESS".
    SensorFixture fx("temperature_sensor lm75test",
                     "[temperature_sensor lm75test]\n"
                     "sensor_type = LM75\nlm75_report_time = 0.5\n");
    ASSERT_NE(fx.sensor_, nullptr);
    fx.i2c.status = 1; // I2C_BUS_NACK
    fx.i2c.regs[0x07] = {0x00};
    fx.i2c.regs[0x00] = {0x19, 0x80};

    ASSERT_TRUE(fx.pumpUntil([&] { return fx.f.printer->isShutdown(); }));
}
