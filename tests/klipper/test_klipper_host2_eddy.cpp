// tests/klipper/test_klipper_host2_eddy.cpp
//
// probe_eddy_current (klippy/extras/probe_eddy_current.py, KLIPPY-065)
// over the loopback MCU fixture: the firmware side plays the I2C
// register file (FakeI2cDevice) plus the sensor_bulk_*/trigger_analog
// wire protocol so the real PrinterEddyProbe -> Ldc1612 ->
// EddyTaSensor -> McuTriggerAnalog -> TaMcuSosFilter object graph is
// exercised end to end at config/bulk-data level.  Decoded batches are
// observed through the ldc1612/dump_ldc1612 webhooks mux endpoint with
// the EddyCalibration table applied (freq -> z interpolation).

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "host2_mcu_fixture.hpp"

#include "tether/klipper/host/AdvancedProbes.hpp"
#include "tether/klipper/host/Webhooks.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;

namespace {

class FakeWebhookClient : public WebhookClient {
public:
    explicit FakeWebhookClient(uint64_t id) : uid_(id) {}
    uint64_t uid() const override { return uid_; }
    bool isClosed() const override { return closed_; }
    void send(const StatusMap& data) override
    {
        sent_.push_back(cloneStatusMap(data));
    }
    void setClientInfo(const StatusMap*) override {}

    uint64_t uid_;
    bool closed_ = false;
    std::vector<StatusMap> sent_;
};

const StatusMap* asStatusObject(const StatusValue& v)
{
    const auto* p = std::get_if<std::unique_ptr<StatusMap>>(&v.data);
    return p ? p->get() : nullptr;
}

const StatusList* asStatusArray(const StatusValue& v)
{
    const auto* p = std::get_if<std::unique_ptr<StatusList>>(&v.data);
    return p ? p->get() : nullptr;
}

double asDouble(const StatusValue& v)
{
    if (const auto* d = std::get_if<double>(&v.data))
        return *d;
    if (const auto* i = std::get_if<int64_t>(&v.data))
        return static_cast<double>(*i);
    return -999.;
}

/// Most recent client notification carrying a "params" object
/// (batch deliveries are {template..., params: msg}).
const StatusMap* lastBatchParams(FakeWebhookClient& client)
{
    for (auto it = client.sent_.rbegin(); it != client.sent_.rend();
         ++it) {
        auto pit = it->items.find("params");
        if (pit != it->items.end())
            return asStatusObject(pit->second);
    }
    return nullptr;
}

/// Firmware-side eddy probe: answers the LDC1612 bulk protocol, the
/// trigger_analog/sos_filter config commands, and streams one
/// sensor_bulk_data frame of 12 samples at raw = 0x01000000
/// (mantissa -> exactly 1.5 MHz at the default clock/sensorDiv).
struct EddyEmu {
    explicit EddyEmu(device::KlipperDevice& dev)
    {
        dev.onCommand("config_ldc1612 oid=%c i2c_oid=%c",
                      [this](const std::vector<protocol::ParamValue>& p) {
                          if (p.size() >= 2) {
                              ldcConfigSeen = true;
                              i2cOid = p[1].integer;
                          }
                      });
        dev.onCommand(
            "config_ldc1612_with_intb oid=%c i2c_oid=%c intb_pin=%c",
            [this](const std::vector<protocol::ParamValue>& p) {
                if (p.size() >= 3) {
                    ldcConfigSeen = true;
                    withIntbSeen = true;
                    intbPin = p[2].integer;
                }
            });
        dev.onCommand(
            "ldc1612_attach_trigger_analog oid=%c trigger_analog_oid=%c",
            [this](const std::vector<protocol::ParamValue>& p) {
                if (p.size() >= 2) {
                    attachSeen = true;
                    ldcOid = p[0].integer;
                    trigAnalogOid = p[1].integer;
                }
            });
        dev.onCommand("config_trigger_analog oid=%c sos_filter_oid=%c",
                      [this](const std::vector<protocol::ParamValue>& p) {
                          if (p.size() >= 2) {
                              trigConfigSeen = true;
                              trigOid = p[0].integer;
                              sosOid = p[1].integer;
                          }
                      });
        dev.onCommand("config_sos_filter oid=%c max_sections=%c",
                      [this](const std::vector<protocol::ParamValue>& p) {
                          if (p.size() >= 2) {
                              sosConfigSeen = true;
                              sosMaxSections = p[1].integer;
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
                               intParam(10000), intParam(sentFrames),
                               intParam(0), intParam(0)});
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

    bool ldcConfigSeen = false;
    bool withIntbSeen = false;
    bool attachSeen = false;
    bool trigConfigSeen = false;
    bool sosConfigSeen = false;
    bool querySeen = false;
    bool dataSent = false;
    int64_t i2cOid = -1;
    int64_t intbPin = -1;
    int64_t ldcOid = -1;
    int64_t trigAnalogOid = -1;
    int64_t trigOid = -1;
    int64_t sosOid = -1;
    int64_t sosMaxSections = -1;
    int64_t restTicks = -1;
    int sentFrames = 0;
};

struct EddyFixture {
    explicit EddyFixture(
        const std::string& extra =
            "sensor_type = ldc1612\n"
            "descend_z = 0.5\n"
            // "zpos:freq" pairs -> calFreqs=[1e6,2e6],
            // calZpos=[0,2]; freq 1.5 MHz interpolates to z = 1.0.
            "calibrate = 0:1000000,2:2000000\n")
        : f(std::string("[mcu]\nserial = /tmp/klipper_homing_test\n\n"
                        "[probe_eddy_current eddy]\n") +
                extra,
            [](ModuleRegistry& reg) {
                registerAdvancedProbeModules(reg);
            })
    {
        i2c = std::make_unique<FakeI2cDevice>();
        i2c->attach(*f.dev_);
        i2c->regs[0x7e] = {0x54, 0x49}; // MANUFACTURERID -> 0x5449
        i2c->regs[0x7f] = {0x30, 0x55}; // DEVICEID       -> 0x3055
        emu = std::make_unique<EddyEmu>(*f.dev_);

        ConfigWrapper root = f.rootSection();
        probeObj = f.printer->loadObject(root, "probe_eddy_current eddy");
        f.connectPrinter();
    }

    /// Subscribe to the sensor's batch stream through the
    /// ldc1612/dump_ldc1612 webhooks mux endpoint.
    std::shared_ptr<FakeWebhookClient> attachDumpClient()
    {
        auto* wh = dynamic_cast<Webhooks*>(
            f.printer->lookupObject("webhooks").get());
        if (!wh)
            return nullptr;
        auto client = std::make_shared<FakeWebhookClient>(1);
        StatusMap params;
        params.items["sensor"] = statusString("eddy");
        auto resp = wh->handleRequest(client, "ldc1612/dump_ldc1612",
                                      std::move(params), statusInt(1));
        if (!resp)
            return nullptr;
        return client;
    }

    HomingFixture f;
    std::unique_ptr<FakeI2cDevice> i2c;
    std::unique_ptr<EddyEmu> emu;
    std::shared_ptr<PrinterObject> probeObj;
};

} // namespace

TEST(EddyProbe, ConfiguresSensorTriggerAnalogAndSosFilter)
{
    EddyFixture fx;
    ASSERT_NE(fx.probeObj, nullptr);

    // The whole object graph registered on the 'probe' object name.
    EXPECT_EQ(fx.f.printer->lookupObject("probe").get(),
              fx.probeObj.get());

    ASSERT_TRUE(fx.f.pumpUntil([&] { return fx.emu->ldcConfigSeen; }));
    ASSERT_TRUE(fx.f.pumpUntil([&] { return fx.emu->trigConfigSeen; }));
    ASSERT_TRUE(fx.f.pumpUntil([&] { return fx.emu->sosConfigSeen; }));
    ASSERT_TRUE(fx.f.pumpUntil([&] { return fx.emu->attachSeen; }));

    // Oids are allocated from 0; just require the commands carried
    // parseable oid params and the wiring is consistent.
    EXPECT_GE(fx.emu->i2cOid, 0);
    EXPECT_GE(fx.emu->ldcOid, 0);
    // trigger_analog wired to the sos filter oid; attach links the
    // sensor oid to the trigger_analog oid.
    EXPECT_GE(fx.emu->trigOid, 0);
    EXPECT_GE(fx.emu->sosOid, 0);
    EXPECT_NE(fx.emu->trigOid, fx.emu->sosOid);
    EXPECT_EQ(fx.emu->trigAnalogOid, fx.emu->trigOid);
    // EddyTap's butter(25 Hz, order 4) -> 2 SOS sections + 1 derivative.
    EXPECT_EQ(fx.emu->sosMaxSections, 3);
}

TEST(EddyProbe, StreamsCalibratedSamplesThroughDumpEndpoint)
{
    EddyFixture fx;
    ASSERT_NE(fx.probeObj, nullptr);
    auto client = fx.attachDumpClient();
    ASSERT_NE(client, nullptr);

    ASSERT_TRUE(fx.f.pumpUntil([&] {
        return lastBatchParams(*client) != nullptr;
    }));

    // Sensor started: query_ldc1612 went out once a client subscribed.
    ASSERT_TRUE(fx.f.pumpUntil([&] { return fx.emu->querySeen; }));
    // rest_ticks = secondsToClock(0.5 / 400 Hz) @ 180 MHz = 225000.
    EXPECT_EQ(fx.emu->restTicks, 225000);

    const StatusMap* params = lastBatchParams(*client);
    ASSERT_NE(params, nullptr);
    EXPECT_EQ(asDouble(params->items.at("errors")), 0.);
    const StatusList* rows = asStatusArray(params->items.at("data"));
    ASSERT_NE(rows, nullptr);
    ASSERT_EQ(rows->items.size(), 12u);
    for (const auto& rowV : rows->items) {
        const StatusList* row = asStatusArray(rowV);
        ASSERT_NE(row, nullptr);
        ASSERT_EQ(row->items.size(), 3u);
        // freqConv_ * 0x01000000 = 1.5 MHz; EddyCalibration maps
        // 1.5 MHz between calFreqs [1e6->z0, 2e6->z2] to z = 1.0 mm.
        EXPECT_NEAR(asDouble(row->items[1]), 1500000.0, 1e-3);
        EXPECT_NEAR(asDouble(row->items[2]), 1.0, 1e-6);
    }
}
