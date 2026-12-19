// tests/klipper/test_klipper_master_hx71x.cpp
//
// HX711/HX717 load-cell sensors (klippy/extras/hx71x.py) over the
// loopback MCU fixture: the firmware side answers config_hx71x /
// query_hx71x / query_hx71x_status and streams sensor_bulk_data frames
// of 4-byte little-endian int32 counts, exercising the real
// HX71xBase -> FixedFreqReader -> convertSamples path end to end.
// The MCU does the GPIO bit-bang; the host only sees the bulk wire
// protocol (same as LDC1612).  Samples are observed through the
// load_cell/dump_force webhooks mux endpoint.

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "master_mcu_fixture.hpp"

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

/// Firmware-side HX71x: captures the config/query commands and answers
/// query_hx71x_status with sensor_bulk_status, streaming one
/// sensor_bulk_data frame of 12 LE-int32 samples (0x00400000 counts =
/// 0.5 in the 2^23-scaled output) after the first status query.
struct HxEmu {
    explicit HxEmu(device::KlipperDevice& dev)
    {
        dev.onCommand(
            "config_hx71x oid=%c gain_channel=%c dout_pin=%u sclk_pin=%u",
            [this](const std::vector<protocol::ParamValue>& p) {
                if (p.size() >= 4) {
                    configSeen = true;
                    gainChannel = p[1].integer;
                    doutPin = p[2].integer;
                    sclkPin = p[3].integer;
                }
            });
        dev.onCommand("query_hx71x oid=%c rest_ticks=%u",
                      [this](const std::vector<protocol::ParamValue>& p) {
                          if (p.size() >= 2) {
                              querySeen = true;
                              restTicks = p[1].integer;
                          }
                      });
        dev.onCommand("query_hx71x_status oid=%c",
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
                              emitData(dev, p[0].integer);
                          }
                      });
    }

    /// One bulk frame: `samples` little-endian int32 values (default
    /// 12 x 0x00400000).
    static void emitData(device::KlipperDevice& dev, int64_t oid,
                         const std::vector<int32_t>& samples = {})
    {
        std::vector<int32_t> vals = samples;
        if (vals.empty())
            vals.assign(12, 0x00400000);
        std::string data;
        for (int32_t v : vals) {
            const auto* b = reinterpret_cast<const uint8_t*>(&v);
            data.append(reinterpret_cast<const char*>(b), 4);
        }
        dev.sendResponse("sensor_bulk_data oid=%c sequence=%hu"
                         " data=%*s",
                         {intParam(oid), intParam(0),
                          bytesParam(data)});
    }

    bool configSeen = false;
    bool querySeen = false;
    bool dataSent = false;
    int64_t gainChannel = -1;
    int64_t doutPin = -1;
    int64_t sclkPin = -1;
    int64_t restTicks = -1;
    int sentFrames = 0;
};

struct HxFixture {
    explicit HxFixture(const std::string& sensorCfg =
                           "sensor_type = hx711\n"
                           "dout_pin = mcu:PA1\n"
                           "sclk_pin = mcu:PA2\n")
        : f(std::string("[mcu]\nserial = /tmp/klipper_homing_test\n\n"
                        "[load_cell]\n") +
                sensorCfg,
            [](ModuleRegistry& reg) { registerLoadCellModules(reg); })
    {
        emu = std::make_unique<HxEmu>(*f.dev_);
        ConfigWrapper root = f.rootSection();
        f.printer->loadObject(root, "load_cell");
        f.connectPrinter();
        // Upstream registers the sensor client on klippy:ready.
        f.printer->sendEvent("klippy:ready");
    }

    /// Attach a webhooks client to the load_cell/dump_force endpoint.
    std::shared_ptr<FakeWebhookClient> attachDumpClient()
    {
        auto* wh = dynamic_cast<Webhooks*>(
            f.printer->lookupObject("webhooks").get());
        if (!wh)
            return nullptr;
        auto client = std::make_shared<FakeWebhookClient>(1);
        StatusMap params;
        params.items["load_cell"] = statusString("load_cell");
        auto resp = wh->handleRequest(client, "load_cell/dump_force",
                                      std::move(params), statusInt(1));
        if (!resp)
            return nullptr;
        return client;
    }

    HomingFixture f;
    std::unique_ptr<HxEmu> emu;
};

} // namespace

TEST(Hx71x, ConfiguresAndStreamsCounts)
{
    HxFixture fx;
    auto client = fx.attachDumpClient();
    ASSERT_NE(client, nullptr);

    // Pump until the first batch notification arrives.
    ASSERT_TRUE(fx.f.pumpUntil([&] {
        return lastBatchParams(*client) != nullptr;
    }));

    // config_hx71x: gain A-128 -> channel 1, PA1 -> 1, PA2 -> 2.
    ASSERT_TRUE(fx.f.pumpUntil([&] { return fx.emu->configSeen; }));
    EXPECT_EQ(fx.emu->gainChannel, 1);
    EXPECT_EQ(fx.emu->doutPin, 1);
    EXPECT_EQ(fx.emu->sclkPin, 2);

    // query_hx71x rest_ticks = secondsToClock(1/(10*80)) = 225000.
    EXPECT_TRUE(fx.emu->querySeen);
    EXPECT_EQ(fx.emu->restTicks, 225000);

    // Decoded dump_force rows: [time, grams, counts, tare_counts].
    // Uncalibrated: grams is null and tare_counts is 0.
    const StatusMap* params = lastBatchParams(*client);
    ASSERT_NE(params, nullptr);
    EXPECT_EQ(asDouble(params->items.at("errors")), 0.);
    const StatusList* rows = asStatusArray(params->items.at("data"));
    ASSERT_NE(rows, nullptr);
    ASSERT_EQ(rows->items.size(), 12u);
    for (const auto& rowV : rows->items) {
        const StatusList* row = asStatusArray(rowV);
        ASSERT_NE(row, nullptr);
        ASSERT_EQ(row->items.size(), 4u);
        EXPECT_FALSE(std::holds_alternative<int64_t>(row->items[1].data))
            << "uncalibrated grams must be null";
        EXPECT_EQ(asDouble(row->items[2]), 4194304.);
        EXPECT_EQ(asDouble(row->items[3]), 0.);
    }
}
