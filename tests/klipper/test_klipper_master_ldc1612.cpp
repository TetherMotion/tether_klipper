// tests/klipper/test_klipper_master_ldc1612.cpp
//
// LDC1612 inductive distance sensor (klippy/extras/ldc1612.py,
// KLIPPY-065) over the loopback MCU fixture: the firmware side plays
// the I2C register file (FakeI2cDevice) and the sensor_bulk_data /
// sensor_bulk_status streaming protocol so the real
// McuI2c -> i2c_transfer -> FixedFreqReader -> Ldc1612::convertSamples
// path is exercised end to end.
//
// Ldc1612 has no load_config upstream — probe_eddy_current constructs
// it directly — so the test instantiates it on a bare config section.

#include <algorithm>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "master_mcu_fixture.hpp"

#include "tether/klipper/host/Ldc1612.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;

namespace {

/// Firmware-side LDC1612: answers the four MCU commands the host emits
/// (config_ldc1612[_with_intb], query_ldc1612, query_status_ldc1612)
/// and streams one sensor_bulk_data frame carrying 12 samples of
/// raw = 0x01000000 (freq mantissa 0x01000000 -> exactly 1.5 MHz at
/// the default 12 MHz / sensorDiv=2 conversion).
struct LdcEmu {
    explicit LdcEmu(device::KlipperDevice& dev)
    {
        dev.onCommand("config_ldc1612 oid=%c i2c_oid=%c",
                      [this](const std::vector<protocol::ParamValue>& p) {
                          if (p.size() >= 2) {
                              configSeen = true;
                              i2cOid = p[1].integer;
                          }
                      });
        dev.onCommand(
            "config_ldc1612_with_intb oid=%c i2c_oid=%c intb_pin=%c",
            [this](const std::vector<protocol::ParamValue>& p) {
                if (p.size() >= 3) {
                    withIntbSeen = true;
                    i2cOid = p[1].integer;
                    intbPin = p[2].integer;
                }
            });
        dev.onCommand("query_ldc1612 oid=%c rest_ticks=%u",
                      [this](const std::vector<protocol::ParamValue>& p) {
                          if (p.size() >= 2) {
                              querySeen = true;
                              restTicks = p[1].integer;
                          }
                      });
        dev.onCommand("query_status_ldc1612 oid=%c",
                      [this, &dev](
                          const std::vector<protocol::ParamValue>& p) {
                          if (p.empty())
                              return;
                          dev.sendResponse(
                              "sensor_bulk_status oid=%c clock=%u"
                              " query_ticks=%u next_sequence=%hu"
                              " buffered=%u possible_overflows=%hu",
                              {p[0],
                               intParam(static_cast<int32_t>(
                                   dev.clock().ticks32())),
                               intParam(10000),
                               intParam(sentFrames), intParam(0),
                               intParam(0)});
                          if (!dataSent) {
                              dataSent = true;
                              sentFrames = 1;
                              // 12 samples * 4 bytes = 48 <= 51.
                              std::string data;
                              for (int i = 0; i < 12; ++i)
                                  data.append("\x01\x00\x00\x00", 4);
                              dev.sendResponse(
                                  "sensor_bulk_data oid=%c"
                                  " sequence=%hu data=%*s",
                                  {p[0], intParam(0),
                                   bytesParam(data)});
                          }
                      });
    }

    bool configSeen = false;
    bool withIntbSeen = false;
    bool querySeen = false;
    bool dataSent = false;
    int64_t i2cOid = -1;
    int64_t intbPin = -1;
    int64_t restTicks = -1;
    int sentFrames = 0;
};

/// 3-byte {reg, hi, lo} register writes issued by startMeasurements.
std::vector<std::vector<uint8_t>> regWrites(const FakeI2cDevice& i2c)
{
    std::vector<std::vector<uint8_t>> out;
    for (const auto& w : i2c.writes)
        if (w.size() == 3)
            out.push_back(w);
    return out;
}

const StatusList* asList(const StatusValue& v)
{
    return std::get_if<std::unique_ptr<StatusList>>(&v.data)
               ? (*std::get_if<std::unique_ptr<StatusList>>(&v.data))
                     .get()
               : nullptr;
}

double asDouble(const StatusValue& v)
{
    if (const auto* d = std::get_if<double>(&v.data))
        return *d;
    if (const auto* i = std::get_if<int64_t>(&v.data))
        return static_cast<double>(*i);
    return -999.;
}

} // namespace

TEST(Ldc1612, ConfiguresRegistersAndStreamsSamples)
{
    HomingFixture f(
        std::string("[mcu]\nserial = /tmp/klipper_homing_test\n\n"
                    "[test_ldc]\n"),
        [](ModuleRegistry&) {});
    FakeI2cDevice i2c;
    i2c.attach(*f.dev_);
    i2c.regs[0x7e] = {0x54, 0x49}; // MANUFACTURERID -> 0x5449
    i2c.regs[0x7f] = {0x30, 0x55}; // DEVICEID       -> 0x3055
    LdcEmu emu(*f.dev_);

    ConfigWrapper cfg = f.section("test_ldc");
    auto sensor = std::make_unique<Ldc1612>(cfg);
    f.connectPrinter();

    // Config-time commands reached the device.  (query_ldc1612 is a
    // restart-only config command upstream; the measurement query is
    // sent by startMeasurements once a client subscribes.)
    ASSERT_TRUE(f.pumpUntil([&] { return emu.configSeen; }));
    EXPECT_EQ(emu.i2cOid, sensor->getI2c()->getOid());

    // Drive a client so BatchBulkHelper runs startMeasurements:
    // ID reads, the 8-register init sequence, then query_ldc1612.
    std::vector<StatusMap> batches;
    sensor->addClient([&](const StatusMap& msg) {
        batches.push_back(cloneStatusMap(msg));
        return true;
    });
    ASSERT_TRUE(f.pumpUntil([&] { return !batches.empty(); }));

    EXPECT_TRUE(emu.querySeen);
    // rest_ticks = secondsToClock(0.5 / 400 Hz) @ 180 MHz = 225000.
    EXPECT_EQ(emu.restTicks, 225000);

    // startMeasurements register writes, in upstream order.
    const auto writes = regWrites(i2c);
    const std::vector<std::vector<uint8_t>> expected = {
        {0x08, 0x07, 0x53}, // RCOUNT0    = 12000000/(16*400) = 1875
        {0x0c, 0x00, 0x00}, // OFFSET0    = 0
        {0x10, 0x0e, 0xa6}, // SETTLECOUNT0 = 3750
        {0x14, 0x20, 0x01}, // CLOCKDIVIDERS0 = (2<<12)|1
        {0x19, 0xf8, 0x01}, // ERRORCONFIG = (0x1f<<11)|1
        {0x1b, 0x02, 0x0d}, // MUXCONFIG  = 0x0208|0x05
        {0x1a, 0x16, 0x01}, // CONFIG     = 0x1601
        {0x1e, 0x78, 0x00}, // DRIVECURRENT0 = 15<<11
    };
    ASSERT_GE(writes.size(), expected.size());
    for (size_t i = 0; i < expected.size(); ++i)
        EXPECT_EQ(writes[i], expected[i]) << "write " << i;

    // The two ID probe reads went out as single-byte writes.
    EXPECT_TRUE(std::find(i2c.writes.begin(), i2c.writes.end(),
                          std::vector<uint8_t>{0x7e}) !=
                i2c.writes.end());
    EXPECT_TRUE(std::find(i2c.writes.begin(), i2c.writes.end(),
                          std::vector<uint8_t>{0x7f}) !=
                i2c.writes.end());

    // Decoded batch: 12 rows of [time, frequency, z=999.9].
    const StatusMap& msg = batches.back();
    EXPECT_EQ(asDouble(msg.items.at("errors")), 0.);
    const StatusList* rows = asList(msg.items.at("data"));
    ASSERT_NE(rows, nullptr);
    ASSERT_EQ(rows->items.size(), 12u);
    for (const auto& rowV : rows->items) {
        const StatusList* row = asList(rowV);
        ASSERT_NE(row, nullptr);
        ASSERT_EQ(row->items.size(), 3u);
        EXPECT_NEAR(asDouble(row->items[1]), 1500000.0, 1e-6);
        EXPECT_NEAR(asDouble(row->items[2]), 999.9, 1e-9);
    }
}

TEST(Ldc1612, IntbPinSelectsWithIntbConfig)
{
    HomingFixture f(
        std::string("[mcu]\nserial = /tmp/klipper_homing_test\n\n"
                    "[test_ldc]\n"
                    "intb_pin = mcu:PA7\n"),
        [](ModuleRegistry&) {});
    FakeI2cDevice i2c;
    i2c.attach(*f.dev_);
    LdcEmu emu(*f.dev_);

    ConfigWrapper cfg = f.section("test_ldc");
    auto sensor = std::make_unique<Ldc1612>(cfg);
    f.connectPrinter();

    ASSERT_TRUE(f.pumpUntil([&] { return emu.withIntbSeen; }));
    EXPECT_FALSE(emu.configSeen);
    // PA7 -> pin 7.
    EXPECT_EQ(emu.intbPin, 7);
    EXPECT_EQ(emu.i2cOid, sensor->getI2c()->getOid());
}
