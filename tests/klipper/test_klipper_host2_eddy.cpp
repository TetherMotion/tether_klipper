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
        dev.onCommand("trigger_analog_set_raw_range oid=%c raw_min=%i"
                      " raw_max=%i",
                      [this](const std::vector<protocol::ParamValue>& p) {
                          if (p.size() >= 3) {
                              rawRangeSeen = true;
                              rawMin = p[1].integer;
                              rawMax = p[2].integer;
                          }
                      });
        dev.onCommand("trigger_analog_set_trigger oid=%c"
                      " trigger_analog_type=%c trigger_value=%i",
                      [this](const std::vector<protocol::ParamValue>& p) {
                          if (p.size() >= 3) {
                              triggerSeen = true;
                              trigType = p[1].integer;
                              trigValue = p[2].integer;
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
                          // Firmware pushes sensor_bulk_data frames
                          // asynchronously; the emu produces
                          // framesPerQuery frames per status poll so
                          // long probe gather windows stay covered.
                          for (int f = 0; f < framesPerQuery; ++f) {
                              if (maxFrames > 0 && dataSent >= maxFrames)
                                  break;
                              ++dataSent;
                              ++sentFrames;
                              // 12 samples * 4 bytes = 48 <= 51.
                              std::string data;
                              for (int i = 0; i < 12; ++i)
                                  data.append("\x01\x00\x00\x00", 4);
                              dev.sendResponse(
                                  "sensor_bulk_data oid=%c"
                                  " sequence=%hu data=%*s",
                                  {p[0], intParam(sentFrames - 1),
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
    bool rawRangeSeen = false;
    bool triggerSeen = false;
    int dataSent = 0;
    /// Frames emitted per query_status_ldc1612 poll.
    int framesPerQuery = 1;
    /// Cap on total frames (0 = unlimited); keeps the batch-stream
    /// tests deterministic.
    int maxFrames = 1;
    int64_t i2cOid = -1;
    int64_t intbPin = -1;
    int64_t ldcOid = -1;
    int64_t trigAnalogOid = -1;
    int64_t trigOid = -1;
    int64_t sosOid = -1;
    int64_t sosMaxSections = -1;
    int64_t restTicks = -1;
    int64_t rawMin = -1;
    int64_t rawMax = -1;
    int64_t trigType = -1;
    int64_t trigValue = -1;
    int sentFrames = 0;
};

struct EddyFixture {
    /// Bare config: [mcu] + [probe_eddy_current eddy] only; the probe
    /// object is loaded directly and klippy:connect runs immediately.
    explicit EddyFixture(
        const std::string& extra =
            "sensor_type = ldc1612\n"
            "descend_z = 0.5\n"
            // "zpos:freq" pairs -> calFreqs=[1e6,2e6],
            // calZpos=[0,2]; freq 1.5 MHz interpolates to z = 1.0.
            "calibrate = 0:1000000,2:2000000\n")
        : EddyFixture(std::string("[mcu]\nserial = /tmp/"
                                  "klipper_homing_test\n\n"
                                  "[probe_eddy_current eddy]\n") +
                          extra,
                      false)
    {
    }

    /// Full config (motion sections + probe section).  When
    /// @p viaToolhead is set the probe is loaded through
    /// makeToolHead's extra-objects path so toolhead/steppers exist
    /// before klippy:connect — required for probe sessions.
    EddyFixture(const std::string& fullConfig, bool viaToolhead)
        : f(fullConfig,
            [](ModuleRegistry& reg) {
                registerAdvancedProbeModules(reg);
            })
    {
        i2c = std::make_unique<FakeI2cDevice>();
        i2c->attach(*f.dev_);
        i2c->regs[0x7e] = {0x54, 0x49}; // MANUFACTURERID -> 0x5449
        i2c->regs[0x7f] = {0x30, 0x55}; // DEVICEID       -> 0x3055
        emu = std::make_unique<EddyEmu>(*f.dev_);

        if (viaToolhead) {
            f.toolhead =
                f.makeToolHead({"probe_eddy_current eddy"});
            // The fixture connects the MCU before config objects exist,
            // so klippy:mcu_identify was never emitted.  probe_eddy_current
            // binds its z steppers to the trigger_analog dispatch on that
            // event (upstream LookupZSteppers); without it the probe endstop
            // has no steppers and probingMove completes instantly.
            f.printer->sendEvent("klippy:mcu_identify");
            probeObj = f.printer->lookupObject("probe");
        }
        else {
            ConfigWrapper root = f.rootSection();
            probeObj = f.printer->loadObject(root,
                                             "probe_eddy_current eddy");
            f.connectPrinter();
        }
        // GcodeDispatch rejects commands until klippy:ready.
        f.printer->sendEvent("klippy:ready");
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

// ---------------------------------------------------------------------------
// PROBE — descend session through trigger_analog_home + trsync dispatch
// ---------------------------------------------------------------------------

TEST(EddyProbe, DescendProbeFiresTriggerAnalogAndReportsZ)
{
    // Full cartesian motion config; z gets position_min=-20 so the
    // descend toward zMinPosition_ has real travel (same trick as the
    // [probe] E2E).
    std::string zsec = stepperSection('z', 4);
    const auto pos = zsec.find("position_min = 0");
    ASSERT_NE(pos, std::string::npos);
    zsec.replace(pos, std::string("position_min = 0").size(),
                 "position_min = -20");
    const std::string cfg =
        std::string("[mcu]\nserial = /tmp/klipper_homing_test\n\n"
                    "[toolhead]\n"
                    "kinematics = cartesian\n"
                    "max_velocity = 200\n"
                    "max_accel = 2000\n"
                    "max_z_velocity = 50\n"
                    "max_z_accel = 200\n") +
        stepperSection('x', 0) + stepperSection('y', 2) + zsec +
        "[probe_eddy_current eddy]\n"
        "sensor_type = ldc1612\n"
        // Eddy current: freq rises as the target gets closer, so a
        // physical calibration table has zpos DESCENDING in freq
        // order — heightToFreq() bisects the reversed (ascending)
        // zpos vector, matching upstream probe_eddy_current.py.
        // heightToFreq(1.5) = 1.5 MHz -> raw 0x01000000; 3 points so
        // verifyCalibrated() passes.
        "descend_z = 1.5\n"
        "calibrate = 2:1000000,1:2000000,0:3000000\n"
        "speed = 50\n";
    EddyFixture fx(cfg, /*viaToolhead=*/true);
    ASSERT_NE(fx.probeObj, nullptr);

    auto* gcode = dynamic_cast<GcodeDispatch*>(
        fx.f.printer->lookupObject("gcode").get());
    ASSERT_NE(gcode, nullptr);
    std::string output;
    gcode->registerOutputHandler(
        [&](const std::string& msg) { output += msg; });

    // PROBE only requires Z homed (and only moves Z), so home just
    // that axis — fewer endstop emulations means less exposure to the
    // fixture's wall-clock-sensitive homing paths.
    fx.f.toolhead->setPosition({30., 30., 30., 0.}, "xyz");
    gcode->processCommands({"G28 Z"}, false);
    fx.f.runUntil([&]() {
        auto* ph = dynamic_cast<PrinterHoming*>(
            fx.f.printer->lookupObject("homing", nullptr).get());
        auto st = fx.f.toolhead->getKinematics()->getStatus(0.);
        auto* homed = std::get_if<std::string>(
            &st.items.at("homed_axes").data);
        const bool busy = ph && ph->homingBusy();
        return !busy && homed && homed->find('z') != std::string::npos;
    });
    fx.f.pump(0.05);
    ASSERT_EQ(output.find("!!"), std::string::npos)
        << "homing output was: " << output;
    output.clear();

    // Continuous bulk stream so the post-trigger gather window
    // ([lastTrigger+0.05, +0.15]) is covered.
    fx.emu->framesPerQuery = 4;
    fx.emu->maxFrames = 0;
    auto client = fx.attachDumpClient();
    ASSERT_NE(client, nullptr);
    // 80 steps/mm (stepperSection) -> 400 steps = 5 mm of descend.
    fx.f.emu_->defaultTriggerSteps = 400;

    std::string prlog;
    fx.f.printer->setLogSink([&](const std::string& m) {
        prlog += m;
        prlog += '\n';
    });
    gcode->processCommands({"PROBE"}, false);
    fx.f.runUntil(
        [&]() {
            return output.find("Result: at") != std::string::npos ||
                   output.find("!!") != std::string::npos;
        },
        120000);
    if (output.find("Result: at") == std::string::npos) {
        const StatusMap* params = lastBatchParams(*client);
        std::string dbg = "batches=" +
            std::to_string(client->sent_.size()) +
            " querySeen=" + std::to_string(fx.emu->querySeen ? 1 : 0) +
            " sentFrames=" + std::to_string(fx.emu->sentFrames) +
            " trigHomes=" +
            std::to_string(fx.f.emu_->trigAnalogHomes.size()) +
            " trsyncStarts=" +
            std::to_string(fx.f.emu_->trsyncStarts.size()) +
            " rawRange=" + std::to_string(fx.emu->rawRangeSeen ? 1 : 0) +
            " setTrig=" + std::to_string(fx.emu->triggerSeen ? 1 : 0) +
            " attach=" + std::to_string(fx.emu->attachSeen ? 1 : 0) +
            " trigCfg=" + std::to_string(fx.emu->trigConfigSeen ? 1 : 0) +
            "\nLOG:\n" + prlog + "\n";
        if (params) {
            const StatusList* rows =
                asStatusArray(params->items.at("data"));
            if (rows && !rows->items.empty()) {
                dbg += "first_t=" +
                    std::to_string(asDouble(
                        asStatusArray(rows->items.front())
                            ->items[0])) +
                    " last_t=" +
                    std::to_string(asDouble(
                        asStatusArray(rows->items.back())
                            ->items[0])) +
                    " nrows=" + std::to_string(rows->items.size());
            }
        }
        FAIL() << "output was: " << output << "\n" << dbg;
    }
    ASSERT_NE(output.find("Result: at"), std::string::npos)
        << "output was: " << output;
    EXPECT_EQ(output.find("!!"), std::string::npos)
        << "output was: " << output;

    // Probe-time trigger_analog configuration reached the device:
    // prepTriggerAnalog clears the SOS filter then sets raw range
    // [0, kMaxValidRawValue] and trigger 'gt' at the raw value for
    // heightToFreq(descend_z=1.5) = 1.5 MHz -> 0x01000000.
    ASSERT_TRUE(fx.f.pumpUntil([&] { return fx.emu->rawRangeSeen; }));
    ASSERT_TRUE(fx.f.pumpUntil([&] { return fx.emu->triggerSeen; }));
    EXPECT_EQ(fx.emu->rawMin, 0);
    EXPECT_EQ(fx.emu->rawMax, 0x03ffffff);
    EXPECT_EQ(fx.emu->trigType, 1); // 'gt' enum
    EXPECT_EQ(fx.emu->trigValue, 0x01000000);

    // The descend armed trigger_analog_home bound to a trsync, the
    // emu fired it mid-move, and clearHome disarmed afterwards.
    ASSERT_FALSE(fx.f.emu_->trigAnalogHomes.empty());
    EXPECT_GE(fx.f.emu_->trigAnalogHomes.size(), 2u);
    const auto& arm = fx.f.emu_->trigAnalogHomes.front();
    ASSERT_GE(arm.size(), 7u);
    // monitor_max (p[6]) nonzero on arm, zero on the clearHome frame.
    EXPECT_NE(arm[6].integer, 0);
    EXPECT_EQ(fx.f.emu_->trigAnalogHomes.back()[6].integer, 0);

    // Reported z = toolhead z at halt - sensorZ(0.5); just range-check
    // (the exact halt position depends on emu scheduling).
    const size_t zpos = output.find("z=");
    ASSERT_NE(zpos, std::string::npos) << "output was: " << output;
    const double z = std::stod(output.substr(zpos + 2));
    EXPECT_GT(z, -25.0) << "output was: " << output;
    EXPECT_LT(z, 5.0) << "output was: " << output;
}
