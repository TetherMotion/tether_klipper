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
#include <deque>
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
                if (w.empty()) {
                    if (!emptyWriteQueue.empty()) {
                        const auto& q = emptyWriteQueue.front();
                        resp.assign(q.begin(), q.end());
                        emptyWriteQueue.pop_front();
                    } else {
                        resp.assign(emptyWriteResp.begin(),
                                    emptyWriteResp.end());
                    }
                } else {
                    auto qit = readQueues.find(w[0]);
                    if (qit != readQueues.end() && !qit->second.empty()) {
                        const auto& q = qit->second.front();
                        resp.assign(q.begin(), q.end());
                        qit->second.pop_front();
                    } else {
                        auto it = regs.find(w[0]);
                        if (it != regs.end())
                            resp.assign(it->second.begin(),
                                        it->second.end());
                    }
                }
                if (resp.size() < readLen)
                    resp.append(readLen - resp.size(), '\0');
                resp.resize(readLen);
                dev.sendResponse(
                    "i2c_response oid=%c i2c_bus_status=%c"
                    " response=%*s",
                    {p[0], intParam(status), bytesParam(resp)});
            });
    }

    std::map<uint8_t, std::vector<uint8_t>> regs;
    /// FIFO of responses per register for reads that must return
    /// different data on consecutive accesses (BMP180 reads temp then
    /// pressure from the same 0xF6 register).
    std::map<uint8_t, std::deque<std::vector<uint8_t>>> readQueues;
    /// Response for reads issued with an empty write field (AHT10).
    std::vector<uint8_t> emptyWriteResp;
    /// FIFO of responses for consecutive empty-write reads (HTU21D
    /// issues a temperature then a humidity read per sample).
    std::deque<std::vector<uint8_t>> emptyWriteQueue;
    std::vector<std::vector<uint8_t>> writes;
    int32_t status = 0; // I2C_BUS_SUCCESS
};

struct SensorFixture {
    /// @param moduleName singleton module to load ("lm75", "aht10", ...)
    /// @param sensorName full object name ("temperature_sensor x")
    /// @param sensorCfg the sensor's config section text
    /// @param envPrefix EnvSensorBase object prefix ("lm75", "aht10", ...)
    SensorFixture(const std::string& moduleName,
                  const std::string& sensorName,
                  const std::string& sensorCfg,
                  const std::string& envPrefix,
                  std::function<void(HomingFixture&, FakeI2cDevice&)>
                      preConnect = {})
        : f(std::string("[mcu]\nserial = /tmp/klipper_homing_test\n\n") +
                "[" + moduleName + "]\n" + sensorCfg,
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
            f.printer->loadObject(root, moduleName);
            sensorObj_ = f.printer->loadObject(root, sensorName);
        } catch (const std::exception& e) {
            ADD_FAILURE() << "object load failed: " << e.what();
            return;
        }
        sensor_ = dynamic_cast<PrinterSensorGeneric*>(sensorObj_.get());
        if (!sensor_)
            ADD_FAILURE() << "temperature_sensor is not a "
                             "PrinterSensorGeneric";
        // The EnvSensorBase registers "<prefix> <sensor>" carrying the
        // full status (humidity etc.); PrinterSensorGeneric only
        // exposes temperature.
        const auto sp = sensorName.rfind(' ');
        const std::string shortName =
            sp == std::string::npos ? sensorName : sensorName.substr(sp + 1);
        auto envObj = f.printer->lookupObject(
            envPrefix + " " + shortName, nullptr);
        envSensor_ = envObj.get();
        f.printer->setLogSink([this](const std::string& msg) {
            logs_.push_back(msg);
        });
        if (preConnect)
            preConnect(f, i2c);
        f.connectPrinter();
    }

    std::vector<std::string> logs_;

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

    double humidity() const
    {
        if (!envSensor_)
            return -999.;
        StatusMap st = envSensor_->getStatus(f.reactor.monotonic());
        const auto it = st.items.find("humidity");
        if (it == st.items.end())
            return -999.;
        if (const auto* d = std::get_if<double>(&it->second.data))
            return *d;
        if (const auto* i = std::get_if<int64_t>(&it->second.data))
            return static_cast<double>(*i);
        return -999.;
    }

    double pressure() const
    {
        if (!envSensor_)
            return -999.;
        StatusMap st = envSensor_->getStatus(f.reactor.monotonic());
        const auto it = st.items.find("pressure");
        if (it == st.items.end())
            return -999.;
        if (const auto* d = std::get_if<double>(&it->second.data))
            return *d;
        return -999.;
    }

    double gas() const
    {
        if (!envSensor_)
            return -999.;
        StatusMap st = envSensor_->getStatus(f.reactor.monotonic());
        const auto it = st.items.find("gas");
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
    PrinterObject* envSensor_ = nullptr;
};

} // namespace

TEST(EnvSensorLm75, SamplesTemperatureOverI2cTransfer)
{
    // LM75 TEMP register 0x00: {integer, lsb<<7} -> degC at 0.5 resolution.
    // 0x19,0x80 -> 25 + 1*0.5 = 25.5 C.
    SensorFixture fx("lm75", "temperature_sensor lm75test",
                     "[temperature_sensor lm75test]\n"
                     "sensor_type = LM75\nlm75_report_time = 0.5\n",
                     "lm75");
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
    SensorFixture fx("lm75", "temperature_sensor lm75test",
                     "[temperature_sensor lm75test]\n"
                     "sensor_type = LM75\nlm75_report_time = 0.5\n",
                     "lm75");
    ASSERT_NE(fx.sensor_, nullptr);
    fx.i2c.status = 1; // I2C_BUS_NACK
    fx.i2c.regs[0x07] = {0x00};
    fx.i2c.regs[0x00] = {0x19, 0x80};

    ASSERT_TRUE(fx.pumpUntil([&] { return fx.f.printer->isShutdown(); }));
}

TEST(EnvSensorLm75, OutsideMinMaxInvokesShutdown)
{
    // temperature_sensor min_temp/max_temp feed
    // EnvSensorBase::setupMinMax; sampleOnce shuts the printer down
    // when the decoded value leaves the range.
    SensorFixture fx("lm75", "temperature_sensor lm75test",
                     "[temperature_sensor lm75test]\n"
                     "sensor_type = LM75\nlm75_report_time = 0.5\n"
                     "min_temp = 10\nmax_temp = 40\n",
                     "lm75");
    ASSERT_NE(fx.sensor_, nullptr);
    fx.i2c.regs[0x07] = {0x00};
    fx.i2c.regs[0x00] = {0x32, 0x00}; // 50.0 C

    ASSERT_TRUE(fx.pumpUntil([&] { return fx.f.printer->isShutdown(); }));
    bool sawRangeMsg = false;
    for (const auto& l : fx.logs_)
        if (l.find("LM75 temperature 50.0 outside range") !=
            std::string::npos)
            sawRangeMsg = true;
    EXPECT_TRUE(sawRangeMsg) << "shutdown reason missing range message";
}

TEST(EnvSensorAht, Aht3xMeasuresTemperatureAndHumidity)
{
    // AHT3X: no init command (auto-calibration wait only), then each
    // measurement writes {0xAC,0x33,0x00} and reads 6 bytes with an
    // EMPTY write field.  Status byte bit7=busy, bit3=calibrated.
    // Payload {0x08,0x80,0x00,0x06,0x00,0x00} decodes to 25.0 C / 50%.
    SensorFixture fx("aht10", "temperature_sensor ahttest",
                     "[temperature_sensor ahttest]\n"
                     "sensor_type = AHT3X\naht10_report_time = 5\n",
                     "aht10");
    ASSERT_NE(fx.sensor_, nullptr);
    fx.i2c.emptyWriteResp = {0x08, 0x80, 0x00, 0x06, 0x00, 0x00};

    if (!fx.pumpUntil([&] {
            return fx.temperature() > 20. && fx.humidity() > 40.;
        })) {
        std::string dump;
        for (const auto& l : fx.logs_)
            dump += "\n  log: " + l;
        for (const auto& w : fx.i2c.writes) {
            dump += " [";
            for (uint8_t b : w) {
                char buf[8];
                std::snprintf(buf, sizeof(buf), "%02x ", b);
                dump += buf;
            }
            dump += "]";
        }
        ADD_FAILURE() << "AHT3X never reported;" << dump;
    }

    bool sawMeasure = false;
    for (const auto& w : fx.i2c.writes)
        if (w == std::vector<uint8_t>{0xAC, 0x33, 0x00})
            sawMeasure = true;
    EXPECT_TRUE(sawMeasure) << "AHT3X never issued measure command";
    EXPECT_NEAR(fx.temperature(), 25.0, 0.05);
    EXPECT_NEAR(fx.humidity(), 50.0, 0.6);
}

namespace {

/// SHT3X CRC-8 (poly 0x31, init 0xFF) over a 16-bit value — mirrors
/// Sht3xSensor::crc8.
uint8_t sht3xCrc8(uint16_t data)
{
    uint8_t crc = 0xFF;
    const uint8_t bytes[2] = {static_cast<uint8_t>(data >> 8),
                              static_cast<uint8_t>(data & 0xFF)};
    for (uint8_t byte : bytes) {
        crc ^= byte;
        for (int i = 0; i < 8; ++i)
            crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x31)
                               : static_cast<uint8_t>(crc << 1);
    }
    return crc & 0xFF;
}

} // namespace

TEST(EnvSensorSht3x, InitSequenceAndPeriodicFetchWithCrc)
{
    // SHT3X init: break {0x30,0x93}, soft reset {0x30,0xA2}, status
    // read {0xF3,0x2D}->3B, periodic mode {0x22,0x36}; each sample
    // fetches {0xE0,0x00}->6B with per-field CRC-8.
    SensorFixture fx("sht3x", "temperature_sensor shttest",
                     "[temperature_sensor shttest]\n"
                     "sensor_type = SHT3X\nsht3x_report_time = 1\n",
                     "sht3x");
    ASSERT_NE(fx.sensor_, nullptr);

    // Status read: 2 status bytes + CRC (value 0 -> valid).
    fx.i2c.regs[0xF3] = {0x00, 0x00, sht3xCrc8(0x0000)};
    // Fetch: temp 25 C -> rtemp = (25+45)/175*65535 = 26214 (0x6666),
    // humidity 50 % -> rhumid = 0x8000.
    const uint16_t rtemp = 26214, rhumid = 0x8000;
    fx.i2c.regs[0xE0] = {static_cast<uint8_t>(rtemp >> 8),
                         static_cast<uint8_t>(rtemp & 0xFF),
                         sht3xCrc8(rtemp),
                         static_cast<uint8_t>(rhumid >> 8),
                         static_cast<uint8_t>(rhumid & 0xFF),
                         sht3xCrc8(rhumid)};

    ASSERT_TRUE(fx.pumpUntil([&] { return fx.temperature() > 20.; }));

    auto sawWrite = [&](std::initializer_list<uint8_t> seq) {
        const std::vector<uint8_t> v(seq);
        for (const auto& w : fx.i2c.writes)
            if (w == v)
                return true;
        return false;
    };
    // Upstream ordering quirk (faithfully ported): writes issued by a
    // sensor's klippy:connect handler before MCU_i2c.build_config flips
    // _configured land in _to_write, but _handle_connect already ran —
    // the FIRST pre-config write (the break pulse {0x30,0x93}) is
    // silently dropped upstream as well.  Everything after the first
    // reactor sleep (which lets the config handshake finish) reaches
    // the bus.
    EXPECT_TRUE(sawWrite({0x30, 0xA2})) << "missing soft reset";
    EXPECT_TRUE(sawWrite({0xF3, 0x2D})) << "missing status read";
    EXPECT_TRUE(sawWrite({0x22, 0x36})) << "missing periodic-mode set";
    EXPECT_TRUE(sawWrite({0xE0, 0x00})) << "missing measurement fetch";
    EXPECT_NEAR(fx.temperature(), 25.0, 0.05);
    EXPECT_NEAR(fx.humidity(), 50.0, 0.2);
}

namespace {

/// HTU21D family CRC — mirrors htu21d::checkCrc8 (16-bit LFSR,
/// poly 0x13100, result >> 8).
uint32_t htu21dCrc8(uint32_t data)
{
    for (int bit = 0; bit < 16; ++bit) {
        if (data & 0x8000)
            data = (data << 1) ^ 0x13100;
        else
            data <<= 1;
    }
    return data >> 8;
}

} // namespace

TEST(EnvSensorHtu21d, SamplesTemperatureAndHumidityWithDeviceIdCheck)
{
    // HTU21D (no hold-master -> _NH commands): init does RESET (the
    // first pre-config write, dropped by the upstream _to_write race),
    // serial read {0xFC,0xC9}->3B device id, register read {0xE7}->1B,
    // then per sample: write {0xF3} + empty read 3B (temp), write
    // {0xF5} + empty read 3B (humidity), each with checkCrc8.
    SensorFixture fx("htu21d", "temperature_sensor htutest",
                     "[temperature_sensor htutest]\n"
                     "sensor_type = HTU21D\nhtu21d_report_time = 5\n",
                     "htu21d");
    ASSERT_NE(fx.sensor_, nullptr);

    // Serial bytes: device id 0x32 (HTU21D) + checkCrc8.
    fx.i2c.regs[0xFC] = {0x32, 0x00,
                         static_cast<uint8_t>(htu21dCrc8(0x3200))};
    // Register read: 0x00 -> resolution bits select TEMP12_HUM08.
    fx.i2c.regs[0xE7] = {0x00};

    // rtemp=0x6167 -> temp = 0.002681*24935-46.85 ~= 20.0 C.
    const uint16_t rtemp = 0x6167;
    // rhumid raw=0x72D4 -> ^0x02 -> 0x72D6=29366 -> hum ~= 50.0,
    // then HTU21D temp compensation (25-temp)*-0.15 ~= -0.75.
    const uint16_t rhumid = 0x72D4;
    const std::vector<uint8_t> tempResp = {
        static_cast<uint8_t>(rtemp >> 8),
        static_cast<uint8_t>(rtemp & 0xFF),
        static_cast<uint8_t>(htu21dCrc8(rtemp))};
    const std::vector<uint8_t> humidResp = {
        static_cast<uint8_t>(rhumid >> 8),
        static_cast<uint8_t>(rhumid & 0xFF),
        static_cast<uint8_t>(htu21dCrc8(rhumid))};
    for (int i = 0; i < 30; ++i) {
        fx.i2c.emptyWriteQueue.push_back(tempResp);
        fx.i2c.emptyWriteQueue.push_back(humidResp);
    }

    ASSERT_TRUE(fx.pumpUntil([&] { return fx.temperature() > 15.; }));

    auto sawWrite = [&](std::initializer_list<uint8_t> seq) {
        const std::vector<uint8_t> v(seq);
        for (const auto& w : fx.i2c.writes)
            if (w == v)
                return true;
        return false;
    };
    // RESET {0xFE} is the dropped first write (upstream _to_write
    // race) — everything after the 150 ms post-reset sleep lands.
    EXPECT_TRUE(sawWrite({0xE6})) << "missing resolution write";
    EXPECT_TRUE(sawWrite({0xF3})) << "missing temp measure command";
    EXPECT_TRUE(sawWrite({0xF5})) << "missing humid measure command";
    EXPECT_NEAR(fx.temperature(), 20.0, 0.05);
    // 50.0 raw minus ~0.75 temp compensation.
    EXPECT_NEAR(fx.humidity(), 49.25, 0.3);
}

TEST(EnvSensorDs18b20, ReportsTemperatureFromOneWireResult)
{
    // DS18B20 is not I2C: the host registers config_ds18b20 +
    // query_ds18b20 as config commands, then the firmware streams
    // ds18b20_result frames.  value is milli-degrees C.
    int32_t dsOid = -1;
    SensorFixture fx("ds18b20", "temperature_sensor ds18test",
                     "[temperature_sensor ds18test]\n"
                     "sensor_type = DS18B20\n"
                     "serial_no = 0123456789ABCDEF\n"
                     "sensor_mcu = mcu\n"
                     "ds18_report_time = 1\n",
                     "ds18b20",
                     [&dsOid](HomingFixture& f, FakeI2cDevice&) {
                         // Registered before connectPrinter so the
                         // config-time command is captured.
                         f.dev_->onCommand(
                             "config_ds18b20 oid=%c serial=%*s"
                             " max_error_count=%c",
                             [&dsOid](
                                 const std::vector<
                                     protocol::ParamValue>& p) {
                                 if (p.size() >= 3)
                                     dsOid = p[0].integer;
                             });
                     });
    ASSERT_NE(fx.sensor_, nullptr);
    ASSERT_GE(dsOid, 0) << "config_ds18b20 never reached the device";

    auto emit = [&](int32_t valueMilli, uint32_t fault) {
        fx.f.dev_->sendResponse(
            "ds18b20_result oid=%c next_clock=%u value=%i fault=%u",
            {intParam(dsOid), intParam(0), intParam(valueMilli),
             intParam(fault)});
    };
    emit(20000, 0); // 20.000 C

    ASSERT_TRUE(fx.pumpUntil([&] { return fx.temperature() > 15.; }));
    EXPECT_NEAR(fx.temperature(), 20.0, 0.01);
}

namespace {

/// BME280 register file for the E2E fixture.  Calibration values are
/// the common Bosch example set; the raw sample encodes ~25 C,
/// ~1013.26 hPa and ~50 % RH (verified against compensateTemp /
/// compensatePressureBme280 / compensateHumidityBme280).
struct Bme280Regs {
    static void install(FakeI2cDevice& i2c, uint8_t chipId)
    {
        i2c.regs[0xD0] = {chipId};  // CHIP_ID (BMP3 fallback: 0x00)
        i2c.regs[0xF3] = {0x00};    // STATUS: IM_UPDATE clear
        // CAL_1 0x88, 26 bytes: T1..P9 little-endian u16 + pad + H1.
        i2c.regs[0x88] = {
            0x70, 0x6B, 0x43, 0x67, 0x18, 0xFC, 0x7D, 0x8E,
            0x43, 0xD6, 0xD0, 0x0B, 0x27, 0x0B, 0x8C, 0x00,
            0xF9, 0xFF, 0x8C, 0x3C, 0xF8, 0xC6, 0x70, 0x17,
            0x00, 0x4B};
        // CAL_2 0xE1, 16 bytes: H2 s16, H3, H4/H5 12-bit, H6, pad.
        i2c.regs[0xE1] = {
            0x6B, 0x01, 0x00, 0x14, 0x98, 0xFF, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
        // PRESSURE_MSB 0xF7 block: press/temp 20-bit, hum 16-bit.
        // pressRaw=0x64630 tempRaw=0x7edc0 humRaw=0x7570.
        i2c.regs[0xF7] = {0x64, 0x63, 0x00, 0x7E, 0xDC,
                          0x00, 0x75, 0x70};
    }
};

} // namespace

TEST(EnvSensorBme280, SamplesTemperaturePressureHumidity)
{
    SensorFixture fx(
        "bme280", "temperature_sensor bmetest",
        "[temperature_sensor bmetest]\n"
        "sensor_type = BME280\n",
        "bme280",
        [](HomingFixture&, FakeI2cDevice& i2c) {
            // initSensor runs during klippy:connect: chip-id probe,
            // reset, STATUS poll, then CAL_1/CAL_2 reads.
            Bme280Regs::install(i2c, 0x60);
        });
    ASSERT_NE(fx.sensor_, nullptr);

    auto dumpLogs = [&] {
        for (const auto& l : fx.logs_)
            std::fprintf(stderr, "[log] %s\n", l.c_str());
        for (const auto& w : fx.i2c.writes) {
            std::fprintf(stderr, "[wr]");
            for (auto b : w)
                std::fprintf(stderr, " %02x", b);
            std::fprintf(stderr, "\n");
        }
    };
    if (!fx.pumpUntil([&] {
            for (const auto& w : fx.i2c.writes)
                if (w == std::vector<uint8_t>{0xF7})
                    return fx.temperature() > 20.;
            return false;
        })) {
        dumpLogs();
        FAIL() << "BME280 never produced a sample";
    }

    // Bosch polynomial compensation over the calibration above.
    EXPECT_NEAR(fx.temperature(), 25.0, 0.02);
    EXPECT_NEAR(fx.pressure(), 1013.24, 0.05);
    EXPECT_NEAR(fx.humidity(), 50.01, 0.05);

    // Init wrote RESET then CONFIG/CTRL_HUM/CTRL_MEAS (defaults
    // osTemp=osPres=osHum=2, iir=1 -> meas 0x4B).
    bool sawReset = false, sawCtrlMeas = false;
    for (const auto& w : fx.i2c.writes) {
        if (w == std::vector<uint8_t>{0xE0, 0xB6})
            sawReset = true;
        if (w == std::vector<uint8_t>{0xF4, 0x4B})
            sawCtrlMeas = true;
    }
    EXPECT_TRUE(sawReset) << "BME280 never wrote RESET";
    EXPECT_TRUE(sawCtrlMeas) << "BME280 never entered periodic mode";
}

TEST(EnvSensorBme280, Bmp280ChipSkipsHumidity)
{
    // Chip id 0x58 -> BMP280: same BME280 register map but only a
    // 6-byte PRESSURE_MSB read and no humidity in the status.
    SensorFixture fx(
        "bme280", "temperature_sensor bmptest",
        "[temperature_sensor bmptest]\n"
        "sensor_type = BME280\n",
        "bme280",
        [](HomingFixture&, FakeI2cDevice& i2c) {
            Bme280Regs::install(i2c, 0x58);
        });
    ASSERT_NE(fx.sensor_, nullptr);

    ASSERT_TRUE(fx.pumpUntil([&] {
        for (const auto& w : fx.i2c.writes)
            if (w == std::vector<uint8_t>{0xF7})
                return fx.temperature() > 20.;
        return false;
    }));

    EXPECT_NEAR(fx.temperature(), 25.0, 0.02);
    EXPECT_NEAR(fx.pressure(), 1013.24, 0.05);
    EXPECT_EQ(fx.humidity(), -999.) << "BMP280 must not report humidity";

    // BMP280 does not write CTRL_HUM.
    const std::vector<uint8_t> ctrlHum = {0xF2, 0x02};
    for (const auto& w : fx.i2c.writes)
        EXPECT_FALSE(w == ctrlHum) << "BMP280 wrote CTRL_HUM";
}

TEST(EnvSensorBme280, Bme680SamplesTemperaturePressureHumidityGas)
{
    // Chip id 0x61 -> BME680: BME280-style 8-byte data block but the
    // BME680 dig layout, forced-mode sampling gated on EAS_STATUS_0,
    // and a periodic gas-measurement pass (CTRL_GAS_1 run/idle,
    // GAS_R_MSB decode, RANGE_SWITCHING_ERROR read).
    SensorFixture fx(
        "bme280", "temperature_sensor bme680test",
        "[temperature_sensor bme680test]\n"
        // Upstream registers only the BME280 factory; the chip is
        // auto-detected from the id register.
        "sensor_type = BME280\n",
        "bme280",
        [](HomingFixture&, FakeI2cDevice& i2c) {
            i2c.regs[0xD0] = {0x61};  // CHIP_ID -> BME680
            i2c.regs[0xF3] = {0x00};  // STATUS (pre-switch BME280 map)
            // CAL_1 0x88 (26B) / CAL_2 0xE1 (16B): BME680 dig layout,
            // verified against readCalBme680 -> ~25 C / 1013 hPa / 50 %.
            i2c.regs[0x88] = {
                0x00, 0x00, 0x33, 0x67, 0xF6, 0x00, 0x6D, 0x8E,
                0x55, 0xD6, 0xC8, 0x00, 0x23, 0x0B, 0x8C, 0x00,
                0x05, 0xF9, 0x00, 0x00, 0xA8, 0xC6, 0x70, 0x17,
                0x7F, 0x00};
            i2c.regs[0xE1] = {
                0x16, 0xBB, 0x04, 0x00, 0x64, 0xF9, 0x00, 0x00,
                0x70, 0x6B, 0xE8, 0x03, 0x0A, 0x00, 0x00, 0x00};
            // EAS_STATUS_0: new data (bit7), no measurement in
            // progress (bit5 clear).
            i2c.regs[0x1D] = {0x80};
            // PRESSURE_MSB 8B: pressRaw=0x68183 tempRaw=0x7ed16
            // humRaw=0x8000 -> 25.0 C / 1013.0 hPa / 50.2 %.
            i2c.regs[0x1F] = {0x68, 0x18, 0x30, 0x7E, 0xD1, 0x60,
                              0x80, 0x00};
            // GAS_R_MSB: gasRaw=700, range=4, valid+heater-stable.
            i2c.regs[0x2A] = {0xAF, 0x34};
            // RES_HEAT_VAL (init heater-resistance read):
            // resHeatVal=10, resHeatRange=0.
            i2c.regs[0x00] = {0x0A, 0x00, 0x00};
            // RANGE_SWITCHING_ERROR.
            i2c.regs[0x04] = {0x00};
        });
    ASSERT_NE(fx.sensor_, nullptr);

    ASSERT_TRUE(fx.pumpUntil([&] {
        for (const auto& w : fx.i2c.writes)
            if (w == std::vector<uint8_t>{0x1F})
                return fx.temperature() > 20. && fx.gas() > 0.;
        return false;
    }));

    EXPECT_NEAR(fx.temperature(), 25.0, 0.02);
    EXPECT_NEAR(fx.pressure(), 1013.0, 0.05);
    EXPECT_NEAR(fx.humidity(), 50.2, 0.15);
    // compensateGas(700, range 4, swErr 0):
    // 1340*499500.4995/(700-512+1340) ~= 438043.6.
    EXPECT_NEAR(fx.gas(), 438043.6, 5.0);

    auto sawWrite = [&](std::initializer_list<uint8_t> seq) {
        const std::vector<uint8_t> v(seq);
        for (const auto& w : fx.i2c.writes)
            if (w == v)
                return true;
        return false;
    };
    // The gas-disable write is queued behind the sample coroutine;
    // pump until it reaches the wire.
    ASSERT_TRUE(fx.pumpUntil([&] { return sawWrite({0x71, 0x00}); }));
    EXPECT_TRUE(sawWrite({0x71, 0x10})) << "gas measurement never run";
    EXPECT_TRUE(sawWrite({0x74, 0x49})) << "forced-mode CTRL_MEAS missing";
}

TEST(EnvSensorBme280, Bmp180TwoPhaseTemperaturePressure)
{
    // Chip id 0x55 -> BMP180: MSB-first 11-word calibration at 0xAA,
    // then per sample a CTRL_MEAS temp conversion (0x2E) followed by
    // a pressure conversion (0x34 | osPres<<6) — both read back from
    // the same 0xF6 register, hence the response queue.
    SensorFixture fx(
        "bme280", "temperature_sensor bmp180test",
        "[temperature_sensor bmp180test]\n"
        "sensor_type = BME280\n",
        "bme280",
        [](HomingFixture&, FakeI2cDevice& i2c) {
            i2c.regs[0xD0] = {0x55};  // CHIP_ID -> BMP180
            // CAL_1 0xAA, 22 bytes MSB-first (AC1..MD).
            i2c.regs[0xAA] = {
                0x0D, 0x8E, 0xF8, 0x46, 0xC8, 0xC6, 0x9D, 0x0E,
                0x4A, 0x97, 0xA2, 0x1A, 0x14, 0x79, 0xD0, 0xF5,
                0xBD, 0x9B, 0x2D, 0xD3, 0x1F, 0x50};
            // 0xF6 alternates: temp UT=32095 (0x7D5F), then pressure
            // raw<<6 = 0xACB540 (decoded >>6 -> UP=176853).
            for (int i = 0; i < 20; ++i) {
                i2c.readQueues[0xF6].push_back({0x7D, 0x5F});
                i2c.readQueues[0xF6].push_back(
                    {0xAC, 0xB5, 0x40});
            }
        });
    ASSERT_NE(fx.sensor_, nullptr);

    ASSERT_TRUE(fx.pumpUntil([&] {
        for (const auto& w : fx.i2c.writes)
            if (w == std::vector<uint8_t>{0xF6})
                return fx.temperature() > 20.;
        return false;
    }));

    EXPECT_NEAR(fx.temperature(), 25.0, 0.02);
    EXPECT_NEAR(fx.pressure(), 1013.0, 0.1);
    EXPECT_EQ(fx.humidity(), -999.) << "BMP180 has no humidity";

    auto sawWrite = [&](std::initializer_list<uint8_t> seq) {
        const std::vector<uint8_t> v(seq);
        for (const auto& w : fx.i2c.writes)
            if (w == v)
                return true;
        return false;
    };
    EXPECT_TRUE(sawWrite({0xF4, 0x2E})) << "temp conversion never issued";
    EXPECT_TRUE(sawWrite({0xF4, 0xB4}))
        << "pressure conversion (osPres=2) never issued";
}

TEST(EnvSensorBme280, Bmp388StatusGatedSampling)
{
    // Chip id 0x50 via the BMP3 fallback (0x00 chip-id register):
    // BMP388 has its own register map (STATUS 0x03 gates temp/press
    // reads; PWR_CTRL/OSR/ORD/INT_CTRL init writes) and a 21-byte
    // calibration block at 0x31.
    SensorFixture fx(
        "bme280", "temperature_sensor bmp388test",
        "[temperature_sensor bmp388test]\n"
        "sensor_type = BME280\n",
        "bme280",
        [](HomingFixture&, FakeI2cDevice& i2c) {
            // 0xD0 unanswered -> readBmp3Id reads 0x00 -> 0x50.
            i2c.regs[0x00] = {0x50};
            i2c.regs[0xF3] = {0x00};  // STATUS (pre-switch BME280 map)
            // BMP388 STATUS 0x03: bit5 temp valid, bit4 press valid.
            i2c.regs[0x03] = {0x30};
            // CAL_1 0x31, 21 bytes -> ~25 C / 1013 hPa with the raw
            // values below (verified against readCalBmp388 +
            // sampleBmp388Temp/Press).
            i2c.regs[0x31] = {
                0x20, 0x4E, 0x25, 0x49, 0x00, 0xFF, 0x7F, 0xFF,
                0x7F, 0x00, 0x00, 0x1A, 0x06, 0x40, 0x00, 0x00,
                0x00, 0x00, 0x00, 0x00, 0x00};
            // TEMP_XLSB/LSB/MSB = 0x00,0x00,0x64 -> adcT=0x640000.
            i2c.regs[0x07] = {0x00};
            i2c.regs[0x08] = {0x00};
            i2c.regs[0x09] = {0x64};
            // PRESS_XLSB/LSB/MSB = 0xBE,0xAA,0x52 -> adcP=0x52AABE.
            i2c.regs[0x04] = {0xBE};
            i2c.regs[0x05] = {0xAA};
            i2c.regs[0x06] = {0x52};
        });
    ASSERT_NE(fx.sensor_, nullptr);

    ASSERT_TRUE(fx.pumpUntil([&] {
        for (const auto& w : fx.i2c.writes)
            if (w == std::vector<uint8_t>{0x09})
                return fx.temperature() > 20.;
        return false;
    }));

    EXPECT_NEAR(fx.temperature(), 25.0, 0.02);
    EXPECT_NEAR(fx.pressure(), 1013.0, 0.05);
    EXPECT_EQ(fx.humidity(), -999.) << "BMP388 has no humidity";

    auto sawWrite = [&](std::initializer_list<uint8_t> seq) {
        const std::vector<uint8_t> v(seq);
        for (const auto& w : fx.i2c.writes)
            if (w == v)
                return true;
        return false;
    };
    EXPECT_TRUE(sawWrite({0x1B, 0x33})) << "PWR_CTRL init write missing";
    EXPECT_TRUE(sawWrite({0x1D, 0x02})) << "ORD init write missing";
}

// ---------------------------------------------------------------------------
// SPI thermocouple/RTD sensors (spi_temperature.py) — not I2C: the MCU
// firmware owns the SPI bus and streams thermocouple_result frames,
// exactly like DS18B20's 1-wire path.
// ---------------------------------------------------------------------------

namespace {

struct SpiTempFixture {
    /// @param sensorType MAX31855/MAX31856/MAX31865/MAX6675
    /// @param preConnect runs before connectPrinter (capture oids)
    SpiTempFixture(const std::string& sensorType,
                   std::function<void(HomingFixture&, FakeI2cDevice&)>
                       preConnect = {})
        : f(std::string("[mcu]\nserial = /tmp/klipper_homing_test\n\n") +
                "[spi_temperature]\n"
                "[temperature_sensor tctest]\n"
                "sensor_type = " +
                sensorType +
                "\nsensor_pin = mcu:PC5\n",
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
            f.printer->loadObject(root, "spi_temperature");
            sensorObj_ = f.printer->loadObject(root, "temperature_sensor tctest");
        } catch (const std::exception& e) {
            ADD_FAILURE() << "object load failed: " << e.what();
            return;
        }
        sensor_ = dynamic_cast<PrinterSensorGeneric*>(sensorObj_.get());
        if (!sensor_)
            ADD_FAILURE() << "temperature_sensor is not a "
                             "PrinterSensorGeneric";
        f.printer->setLogSink([this](const std::string& msg) {
            logs_.push_back(msg);
        });
        if (preConnect)
            preConnect(f, i2c);
        f.connectPrinter();
    }

    void emitResult(int32_t oid, uint32_t value, uint32_t fault = 0)
    {
        f.dev_->sendResponse(
            "thermocouple_result oid=%c next_clock=%u value=%u fault=%c",
            {intParam(oid), intParam(0x40000000u), intParam(value),
             intParam(fault)});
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

    std::vector<std::string> logs_;
    HomingFixture f;
    FakeI2cDevice i2c;
    std::shared_ptr<PrinterObject> sensorObj_;
    PrinterSensorGeneric* sensor_ = nullptr;
};

} // namespace

TEST(SpiTempSensor, Max31855DecodesQuarterDegreeAdc)
{
    // MAX31855: temp = 0.25 * (value >> 18) with sign at bit 17.
    // 25 C -> adc field 100 -> value = 100 << 18.
    int32_t tcOid = -1;
    SpiTempFixture fx("MAX31855",
        [&tcOid](HomingFixture& f, FakeI2cDevice&) {
            f.dev_->onCommand(
                "config_thermocouple oid=%c spi_oid=%c"
                " thermocouple_type=%c",
                [&tcOid](const std::vector<protocol::ParamValue>& p) {
                    if (p.size() >= 3)
                        tcOid = p[0].integer;
                });
        });
    ASSERT_NE(fx.sensor_, nullptr);
    ASSERT_GE(tcOid, 0) << "config_thermocouple never reached the device";

    fx.emitResult(tcOid, 100u << 18);
    ASSERT_TRUE(fx.pumpUntil([&] { return fx.temperature() > 20.; }));
    EXPECT_NEAR(fx.temperature(), 25.0, 0.01);
}

TEST(SpiTempSensor, Max31856DecodesScaledAdc)
{
    // MAX31856: temp = 0.0078125 * (value >> 5), sign at bit 17.
    // 25 C -> adc field 3200 -> value = 3200 << 5.
    int32_t tcOid = -1;
    SpiTempFixture fx("MAX31856",
        [&tcOid](HomingFixture& f, FakeI2cDevice&) {
            f.dev_->onCommand(
                "config_thermocouple oid=%c spi_oid=%c"
                " thermocouple_type=%c",
                [&tcOid](const std::vector<protocol::ParamValue>& p) {
                    if (p.size() >= 3)
                        tcOid = p[0].integer;
                });
        });
    ASSERT_NE(fx.sensor_, nullptr);
    ASSERT_GE(tcOid, 0);

    fx.emitResult(tcOid, 3200u << 5);
    ASSERT_TRUE(fx.pumpUntil([&] { return fx.temperature() > 20.; }));
    EXPECT_NEAR(fx.temperature(), 25.0, 0.01);
}

TEST(SpiTempSensor, Max6675DecodesQuarterDegreeAdc)
{
    // MAX6675: same 0.25 C/bit scale as MAX31855 but >>3 and a
    // device-id/fault bit layout.  25 C -> value = 100 << 3.
    int32_t tcOid = -1;
    SpiTempFixture fx("MAX6675",
        [&tcOid](HomingFixture& f, FakeI2cDevice&) {
            f.dev_->onCommand(
                "config_thermocouple oid=%c spi_oid=%c"
                " thermocouple_type=%c",
                [&tcOid](const std::vector<protocol::ParamValue>& p) {
                    if (p.size() >= 3)
                        tcOid = p[0].integer;
                });
        });
    ASSERT_NE(fx.sensor_, nullptr);
    ASSERT_GE(tcOid, 0);

    fx.emitResult(tcOid, 100u << 3);
    ASSERT_TRUE(fx.pumpUntil([&] { return fx.temperature() > 20.; }));
    EXPECT_NEAR(fx.temperature(), 25.0, 0.01);
}

TEST(SpiTempSensor, Max31865DecodesRtdViaCallendarVanDusen)
{
    // MAX31865 RTD: value bit0 is the fault flag; adc = value >> 1
    // feeds Callendar-Van Dusen.  value 16724 -> ~24.99 C with the
    // default rtd_nominal_r=100 / rtd_reference_r=430.
    int32_t tcOid = -1;
    SpiTempFixture fx("MAX31865",
        [&tcOid](HomingFixture& f, FakeI2cDevice&) {
            f.dev_->onCommand(
                "config_thermocouple oid=%c spi_oid=%c"
                " thermocouple_type=%c",
                [&tcOid](const std::vector<protocol::ParamValue>& p) {
                    if (p.size() >= 3)
                        tcOid = p[0].integer;
                });
        });
    ASSERT_NE(fx.sensor_, nullptr);
    ASSERT_GE(tcOid, 0);

    fx.emitResult(tcOid, 16724u);
    ASSERT_TRUE(fx.pumpUntil([&] { return fx.temperature() > 20.; }));
    EXPECT_NEAR(fx.temperature(), 24.99, 0.05);
}

TEST(SpiTempSensor, FaultFrameInvokesChipFaultHandler)
{
    // fault != 0 routes to handleFault instead of calcTemp: MAX31855
    // bit0 is "Open Circuit" -> reportFault -> printer log warning.
    int32_t tcOid = -1;
    SpiTempFixture fx("MAX31855",
        [&tcOid](HomingFixture& f, FakeI2cDevice&) {
            f.dev_->onCommand(
                "config_thermocouple oid=%c spi_oid=%c"
                " thermocouple_type=%c",
                [&tcOid](const std::vector<protocol::ParamValue>& p) {
                    if (p.size() >= 3)
                        tcOid = p[0].integer;
                });
        });
    ASSERT_NE(fx.sensor_, nullptr);
    ASSERT_GE(tcOid, 0);

    fx.emitResult(tcOid, 0, 1);
    ASSERT_TRUE(fx.pumpUntil([&] {
        for (const auto& l : fx.logs_)
            if (l.find("Open Circuit") != std::string::npos)
                return true;
        return false;
    }));
    // No sample ever landed, so temperature stays at its initial 0.
    EXPECT_EQ(fx.temperature(), 0.)
        << "fault frames must not update temperature";
}
