// SPDX-License-Identifier: Apache-2.0 OR MIT
// Hx71xLoadCell.cpp — host2 ports of klippy/extras/hx71x.py and
// klippy/extras/load_cell.py (KLIPPY-065, pinned Klipper commit
// ce7002bedf37e938bb483572949f3703ac6476cb).
//
// Deviations from upstream:
//   - ApiClientHelper's webhooks mux endpoints (load_cell/dump_force,
//     load_cell_probe/dump_taps) mirror upstream's add_mux_endpoint
//     registrations; the client_cbs add_client/send path is unchanged.
//   - LoadCellSampleCollector's reactor.pause() blocking loop is a
//     coroutine (reactorSleep) like the rest of host2.
//   - load_cell_probe.py is ported in this file as well (it needs the
//     anonymous-namespace LoadCell/collector/sensor factories):
//     TapAnalysis, ParamHelper, ContinuousTareFilter(Helper),
//     LoadCellProbeConfigHelper, LoadCellProbingMove, TappingMove,
//     LCBestFit, TapSession, LoadCellProbeCommands,
//     LoadCellParameterHelper, LoadCellPrinterProbe.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <format>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/AdcSensorModules.hpp"
#include "tether/klipper/host/AdvancedProbes.hpp"
#include "tether/klipper/host/CS1237Sensor.hpp"
#include "tether/klipper/host/BulkSensor.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Homing.hpp"
#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/StatusTypes.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/host/TriggerAnalog.hpp"
#include "tether/klipper/host/Webhooks.hpp"

namespace tether::klipper::host {
namespace {

// ---------------------------------------------------------------------------
// Local helpers
// ---------------------------------------------------------------------------

std::string lcLastWord(const std::string& s)
{
    const size_t sp = s.find_last_of(' ');
    return sp == std::string::npos ? s : s.substr(sp + 1);
}

std::vector<std::string> lcNameParts(const std::string& s)
{
    std::vector<std::string> out;
    size_t pos = 0;
    while (pos <= s.size()) {
        while (pos < s.size() && s[pos] == ' ')
            ++pos;
        const size_t sp = s.find(' ', pos);
        if (sp == std::string::npos) {
            if (pos < s.size())
                out.push_back(s.substr(pos));
            break;
        }
        out.push_back(s.substr(pos, sp - pos));
        pos = sp + 1;
    }
    return out;
}

double statusNum(const StatusValue& v)
{
    if (const auto* d = std::get_if<double>(&v.data))
        return *d;
    if (const auto* i = std::get_if<int64_t>(&v.data))
        return static_cast<double>(*i);
    return 0.;
}

int statusIntVal(const StatusValue& v)
{
    if (const auto* i = std::get_if<int64_t>(&v.data))
        return static_cast<int>(*i);
    if (const auto* d = std::get_if<double>(&v.data))
        return static_cast<int>(*d);
    return 0;
}

/// Extract a numeric row ([time, v1, v2, ...]) from a StatusValue array.
std::vector<double> statusRowNums(const StatusValue& row)
{
    std::vector<double> out;
    if (const auto* l = std::get_if<std::unique_ptr<StatusList>>(&row.data)) {
        out.reserve((*l)->items.size());
        for (const auto& item : (*l)->items)
            out.push_back(statusNum(item));
    }
    return out;
}

protocol::ParamValue lpi(int64_t v)
{
    protocol::ParamValue pv;
    pv.integer = static_cast<int32_t>(v);
    pv.isInteger = true;
    return pv;
}

/// upstream struct.unpack('<i').
std::vector<int64_t> unpackLeI32(const uint8_t* data)
{
    int32_t v;
    std::memcpy(&v, data, sizeof(v));
    return {static_cast<int64_t>(v)};
}

/// upstream round(x, n) approximation.
double lcPyRound(double v, int digits)
{
    const double scale = std::pow(10.0, digits);
    return std::round(v * scale) / scale;
}

/// Sink keeping fire-and-forget command Tasks alive until completion.
std::deque<Task<void>>& lcTaskSink()
{
    static std::deque<Task<void>> sink;
    return sink;
}

/// Schedule a coroutine command body with upstream-style error reporting.
void lcDispatch(GcodeDispatch& gcode, Printer& printer,
                const std::string& cmdName, Task<void> body)
{
    auto& sink = lcTaskSink();
    sink.push_back(
        advRunGuarded(std::move(body), printer, gcode, cmdName));
    while (!sink.empty() && sink.front().done())
        sink.pop_front();
}

// ---------------------------------------------------------------------------
// LoadCellSensorIface — the sensor duck type load_cell.py needs
// (IBulkAdcSensor + add_client + get_status).
// ---------------------------------------------------------------------------

class LoadCellSensorIface {
public:
    virtual ~LoadCellSensorIface() = default;
    virtual Mcu* getMcu() = 0;
    virtual void setupTriggerAnalog(int triggerAnalogOid) = 0;
    virtual double getSamplesPerSecond() = 0;
    virtual std::string lookupSensorError(int errorCode) = 0;
    virtual std::pair<int64_t, int64_t> getRange() const = 0;
    virtual void addClient(BatchBulkHelper::ClientCallback cb) = 0;
    virtual StatusMap getStatus(double eventtime) = 0;
};

/// Adapter for the ADS1220/ADS131M0X concrete sensor classes.
template<typename T>
class AdcSensorAdapter final : public LoadCellSensorIface {
public:
    explicit AdcSensorAdapter(std::shared_ptr<T> s) : s_(std::move(s)) {}
    Mcu* getMcu() override { return s_->getMcu(); }
    void setupTriggerAnalog(int oid) override {
        s_->setupTriggerAnalog(oid);
    }
    double getSamplesPerSecond() override {
        return s_->getSamplesPerSecond();
    }
    std::string lookupSensorError(int code) override {
        return s_->lookupSensorError(code);
    }
    std::pair<int64_t, int64_t> getRange() const override {
        return s_->getRange();
    }
    void addClient(BatchBulkHelper::ClientCallback cb) override {
        s_->addClient(std::move(cb));
    }
    StatusMap getStatus(double et) override { return s_->getStatus(et); }

private:
    std::shared_ptr<T> s_;
};

} // namespace

// ===========================================================================
// hx71x.py — HX71xBase / HX711 / HX717 / HX71X_SENSOR_TYPES
// ===========================================================================

namespace {

constexpr double kHxUpdateInterval = 0.10;
constexpr int64_t kHxSampleErrorDesync = std::numeric_limits<int32_t>::min();
constexpr int64_t kHxSampleErrorLongRead = 0x40000000;

class HX71xBase final : public LoadCellSensorIface {
public:
    HX71xBase(ConfigWrapper& config, std::string sensorType,
              const std::map<int64_t, int64_t>& sampleRateOptions,
              int64_t defaultSampleRate,
              const std::vector<std::pair<std::string, int64_t>>& gainOptions,
              const std::string& defaultGain);

    // -- LoadCellSensorIface ----------------------------------------------
    Mcu* getMcu() override { return mcu_; }
    void setupTriggerAnalog(int triggerAnalogOid) override;
    double getSamplesPerSecond() override { return sps_; }
    std::string lookupSensorError(int errorCode) override;
    std::pair<int64_t, int64_t> getRange() const override {
        return {-0x800000, 0x7FFFFF};
    }
    void addClient(BatchBulkHelper::ClientCallback cb) override {
        batchBulk_.addClient(std::move(cb));
    }
    StatusMap getStatus(double /*eventtime*/) override;

private:
    void buildConfig();
    Task<void> startMeasurements();
    Task<void> finishMeasurements();
    Task<StatusMap> processBatch(double eventtime);
    void convertSamples(std::vector<BulkSample>& samples, StatusList& out);

    Printer* printer_ = nullptr;
    std::string name_;
    std::string sensorType_;
    int lastErrorCount_ = 0;
    int consecutiveFails_ = 0;

    Mcu* mcu_ = nullptr;
    int oid_ = 0;
    std::string doutPin_;
    std::string sclkPin_;
    int64_t sps_ = 0;
    int64_t gainChannel_ = 0;

    std::unique_ptr<FixedFreqReader> ffreader_;
    BatchBulkHelper batchBulk_;
    std::optional<McuCommand> queryHx71xCmd_;
};

HX71xBase::HX71xBase(
    ConfigWrapper& config, std::string sensorType,
    const std::map<int64_t, int64_t>& sampleRateOptions,
    int64_t defaultSampleRate,
    const std::vector<std::pair<std::string, int64_t>>& gainOptions,
    const std::string& defaultGain)
    : printer_(config.getPrinter()), sensorType_(std::move(sensorType)),
      batchBulk_(*printer_,
                 [this](double et) { return processBatch(et); },
                 [this]() { return startMeasurements(); },
                 [this]() { return finishMeasurements(); },
                 kHxUpdateInterval)
{
    name_ = lcLastWord(config.getName());

    // dout_pin / sclk_pin must be on the same MCU.
    PrinterPins* ppins = advLookupPins(printer_);
    if (!ppins)
        throw ConfigError("pins object not available");
    const PinParams doutParams =
        ppins->lookupPin(config.get("dout_pin"));
    const PinParams sclkParams =
        ppins->lookupPin(config.get("sclk_pin"));
    auto* doutMcu = dynamic_cast<Mcu*>(doutParams.chip);
    auto* sclkMcu = dynamic_cast<Mcu*>(sclkParams.chip);
    if (!doutMcu || doutMcu != sclkMcu)
        throw ConfigError(name_ +
                          " config error: All pins must be connected to "
                          "the same MCU");
    mcu_ = doutMcu;
    oid_ = mcu_->createOid();
    doutPin_ = doutParams.pin;
    sclkPin_ = sclkParams.pin;

    // sample_rate choices — upstream getchoice parses int or string
    // keys and falls back to default_sample_rate when absent.
    {
        const std::optional<std::string> raw =
            config.getOr("sample_rate", std::nullopt);
        if (!raw.has_value()) {
            sps_ = defaultSampleRate;
        } else {
            std::optional<int64_t> parsed;
            try {
                parsed = std::stoll(*raw);
            } catch (...) {
            }
            bool found = false;
            if (parsed.has_value() &&
                sampleRateOptions.count(*parsed)) {
                sps_ = sampleRateOptions.at(*parsed);
                found = true;
            } else {
                for (const auto& [k, v] : sampleRateOptions) {
                    if (*raw == std::to_string(k)) {
                        sps_ = v;
                        found = true;
                        break;
                    }
                }
            }
            if (!found)
                throw ConfigError(
                    "Invalid value for 'sample_rate' option in section '" +
                    config.getName() + "'");
        }
    }

    // gain/channel choices (string keys); the default maps through the
    // option table like upstream getchoice(default=default_gain).
    {
        int64_t defaultGainValue = 0;
        for (const auto& [k, v] : gainOptions)
            if (k == defaultGain)
                defaultGainValue = v;
        auto g = config.getChoiceOr<std::string, int64_t>(
            "gain", gainOptions, std::nullopt);
        gainChannel_ = g.value_or(defaultGainValue);
    }

    // Clock tracking
    const double chipSmooth = sps_ * kHxUpdateInterval * 2.;
    ffreader_ = std::make_unique<FixedFreqReader>(
        *mcu_, chipSmooth, 4 /* "<i" */, unpackLeI32);

    mcu_->addConfigCmd(std::format(
        "config_hx71x oid={} gain_channel={} dout_pin={} sclk_pin={}",
        oid_, gainChannel_, doutPin_, sclkPin_));
    mcu_->addConfigCmd(std::format("query_hx71x oid={} rest_ticks=0",
                                   oid_),
                       false, true);
    mcu_->registerConfigCallback([this] { buildConfig(); });
}

void HX71xBase::setupTriggerAnalog(int triggerAnalogOid)
{
    mcu_->addConfigCmd(std::format(
        "hx71x_attach_trigger_analog oid={} trigger_analog_oid={}", oid_,
        triggerAnalogOid), true);
}

void HX71xBase::buildConfig()
{
    const uint32_t cmdQueue = mcu_->allocCommandQueue();
    queryHx71xCmd_ = mcu_->lookupCommand(
        "query_hx71x oid=%c rest_ticks=%u", cmdQueue);
    ffreader_->setupQueryCommand("query_hx71x_status oid=%c", oid_,
                                 cmdQueue);
}

StatusMap HX71xBase::getStatus(double /*eventtime*/)
{
    StatusMap res;
    res.items["errors"] = statusInt(lastErrorCount_);
    res.items["overflows"] = statusInt(ffreader_->getLastOverflows());
    res.items["sample_rate"] = statusInt(sps_);
    return res;
}

std::string HX71xBase::lookupSensorError(int errorCode)
{
    return std::format("Unknown hx71x error {}", errorCode);
}

void HX71xBase::convertSamples(std::vector<BulkSample>& samples,
                               StatusList& out)
{
    const double adcFactor = 1. / (1 << 23);
    size_t count = 0;
    for (const auto& s : samples) {
        const int64_t val = s.values.empty() ? 0 : s.values.front();
        if (val == kHxSampleErrorDesync || val == kHxSampleErrorLongRead) {
            ++lastErrorCount_;
            break; // additional errors are duplicates
        }
        StatusList entry;
        entry.items.push_back(statusDouble(lcPyRound(s.time, 6)));
        entry.items.push_back(statusInt(val));
        entry.items.push_back(statusDouble(lcPyRound(val * adcFactor, 9)));
        out.items.push_back(statusArray(std::move(entry)));
        ++count;
    }
    samples.resize(count);
}

Task<void> HX71xBase::startMeasurements()
{
    consecutiveFails_ = 0;
    lastErrorCount_ = 0;
    const int64_t restTicks =
        mcu_->secondsToClock(1. / (10. * sps_));
    if (queryHx71xCmd_)
        queryHx71xCmd_->send({lpi(oid_), lpi(restTicks)});
    if (printer_)
        printer_->log(std::format("{} starting '%s' measurements",
                                  sensorType_, name_));
    co_await ffreader_->noteStart();
    co_return;
}

Task<void> HX71xBase::finishMeasurements()
{
    if (printer_ && printer_->isShutdown())
        co_return;
    if (queryHx71xCmd_)
        queryHx71xCmd_->sendWaitAck({lpi(oid_), lpi(0)});
    ffreader_->noteEnd();
    if (printer_)
        printer_->log(std::format("{} finished '{}' measurements",
                                  sensorType_, name_));
    co_return;
}

Task<StatusMap> HX71xBase::processBatch(double eventtime)
{
    const int prevOverflows = ffreader_->getLastOverflows();
    const int prevErrorCount = lastErrorCount_;
    auto samples = co_await ffreader_->pullSamples();
    StatusList data;
    convertSamples(samples, data);
    const int overflows =
        ffreader_->getLastOverflows() - prevOverflows;
    const int errors = lastErrorCount_ - prevErrorCount;
    if (errors > 0) {
        if (printer_)
            printer_->log(std::format(
                "{}: Forced sensor restart due to error", name_));
        co_await finishMeasurements();
        co_await startMeasurements();
    } else if (overflows > 0) {
        ++consecutiveFails_;
        if (consecutiveFails_ > 4) {
            if (printer_)
                printer_->log(std::format(
                    "{}: Forced sensor restart due to overflows", name_));
            co_await finishMeasurements();
            co_await startMeasurements();
        }
    } else {
        consecutiveFails_ = 0;
    }
    StatusMap res;
    res.items["data"] = statusArray(std::move(data));
    res.items["errors"] = statusInt(lastErrorCount_);
    res.items["overflows"] = statusInt(ffreader_->getLastOverflows());
    (void)eventtime;
    co_return res;
}

} // namespace

namespace {

std::shared_ptr<LoadCellSensorIface> hx711Create(ConfigWrapper& config)
{
    // {80: 80, 10: 10}, default 80 ; {'A-128': 1, 'B-32': 2, 'A-64': 3}
    return std::shared_ptr<HX71xBase>(new HX71xBase(
        config, "hx711",
        std::map<int64_t, int64_t>{{80, 80}, {10, 10}}, 80,
        std::vector<std::pair<std::string, int64_t>>{
            {"A-128", 1}, {"B-32", 2}, {"A-64", 3}}, "A-128"));
}

std::shared_ptr<LoadCellSensorIface> hx717Create(ConfigWrapper& config)
{
    // {320: 320, 80: 80, 20: 20, 10: 10}, default 320
    // {'A-128': 1, 'B-64': 2, 'A-64': 3, 'B-8': 4}
    return std::shared_ptr<HX71xBase>(new HX71xBase(
        config, "hx717",
        std::map<int64_t, int64_t>{{320, 320}, {80, 80},
                                  {20, 20}, {10, 10}},
        320,
        std::vector<std::pair<std::string, int64_t>>{
            {"A-128", 1}, {"B-64", 2}, {"A-64", 3}, {"B-8", 4}}, "A-128"));
}

} // namespace

// ===========================================================================
// load_cell.py — LoadCellSampleCollector / LoadCellCommandHelper /
//                LoadCellGuidedCalibrationHelper / LoadCell
// ===========================================================================

namespace {

constexpr double kLcRetryDelay = 0.05; // 20Hz
constexpr double kLcMinCountsPerGram = 1.;

/// Upstream load_cell.ApiClientHelper: webhooks mux endpoint registration
/// plus the client callback fan-out.
class LcClientHelper {
public:
    explicit LcClientHelper(Printer& printer) : printer_(&printer) {}

    void addClient(BatchBulkHelper::ClientCallback cb)
    {
        clientCbs_.push_back(std::move(cb));
    }
    void send(const StatusMap& msg)
    {
        for (auto it = clientCbs_.begin(); it != clientCbs_.end();) {
            if ((*it)(msg))
                ++it;
            else
                it = clientCbs_.erase(it);
        }
    }
    /// Upstream add_mux_endpoint: register the endpoint and remember the
    /// header sent to each new client.
    void addMuxEndpoint(const std::string& path, const std::string& key,
                        const std::optional<std::string>& value,
                        StatusMap webhooksStartResp)
    {
        webhooksStartResp_ = std::move(webhooksStartResp);
        auto whObj = printer_->lookupObject("webhooks");
        auto* wh = dynamic_cast<Webhooks*>(whObj.get());
        if (!wh)
            throw ConfigError("webhooks object has unexpected type");
        wh->registerMuxEndpoint(path, key, value,
                                [this](WebRequest& req) {
                                    addWebhooksClient(req);
                                });
    }

private:
    /// Upstream _add_webhooks_client (BatchWebhooksClient).
    void addWebhooksClient(WebRequest& req)
    {
        auto client = req.client();
        static const StatusMap kEmptyTemplate;
        auto templ = std::make_shared<StatusMap>(
            cloneStatusMap(req.getDict("response_template", &kEmptyTemplate)));
        addClient([client, templ](const StatusMap& msg) {
            if (client->isClosed())
                return false;
            StatusMap tmp = cloneStatusMap(*templ);
            tmp.items["params"] = statusObject(cloneStatusMap(msg));
            client->send(tmp);
            return true;
        });
        req.send(statusObject(cloneStatusMap(webhooksStartResp_)));
    }

    Printer* printer_ = nullptr;
    StatusMap webhooksStartResp_;
    std::vector<BatchBulkHelper::ClientCallback> clientCbs_;
};

class LoadCell;

/// Defined below (needs the complete LoadCell type).
void registerLoadCellCommands(ConfigWrapper& config, LoadCell& lc);
/// Defined below.
void guidedCalibrationStart(Printer& printer, LoadCell& loadCell);

/// Upstream LoadCellSampleCollector.
class LoadCellSampleCollector {
public:
    struct Result {
        std::vector<std::vector<double>> samples;
        int errors = 0;
        int overflows = 0;
    };

    LoadCellSampleCollector(Printer& printer, LoadCell& loadCell);

    void startCollecting(std::optional<double> minTime = std::nullopt);
    Result stopCollecting();
    Task<Result> collectMin(int minCount = 1);
    Task<Result> collectUntil(double printTime);

private:
    bool onSamples(const StatusMap& msg);
    Result finishCollecting();
    Task<Result> collectUntilTimeout(double timeout);

    Printer* printer_ = nullptr;
    LoadCell* loadCell_ = nullptr;
    Mcu* mcu_ = nullptr;
    Reactor* reactor_ = nullptr;
    double minTime_ = 0.;
    double maxTime_ = std::numeric_limits<double>::infinity();
    int minCount_ = std::numeric_limits<int>::max();
    bool isStarted_ = false;
    std::vector<std::vector<double>> samples_;
    int errors_ = 0;
    int overflows_ = 0;
    int startErrors_ = 0;
    int startOverflows_ = 0;
};

/// Upstream LoadCell.
class LoadCell final : public PrinterObject {
public:
    LoadCell(ConfigWrapper& config,
             std::shared_ptr<LoadCellSensorIface> sensor);

    bool hasGetStatus() const override { return true; }

    // -- calibration state -------------------------------------------------
    bool isTared() const { return tareCounts_.has_value(); }
    bool isCalibrated() const {
        return countsPerGram_.has_value() &&
               referenceTareCounts_.has_value();
    }
    void tare(int64_t tareCounts);
    void setCalibration(double countsPerGram, int64_t tareCounts);

    // -- conversions --------------------------------------------------------
    std::optional<double> countsToGrams(int64_t sample) const;
    std::pair<int64_t, int64_t> saturationRange() const {
        return sensor_->getRange();
    }
    double countsToPercent(int64_t counts) const;
    /// Coroutine: upstream avg_counts (blocks via collector).
    Task<double> avgCounts(int numSamples = -1);

    // -- clients / status ---------------------------------------------------
    void addClient(BatchBulkHelper::ClientCallback cb) {
        clients_.addClient(std::move(cb));
    }
    LoadCellSampleCollector getCollector();
    StatusMap getStatus(double eventtime);

    // Accessors used by LoadCellProbe / guided calibration.
    LoadCellSensorIface* getSensor() const { return sensor_.get(); }
    std::shared_ptr<LoadCellSensorIface> sensorShared() const {
        return sensor_;
    }
    double getCountsPerGram() const {
        return countsPerGram_.value_or(0.);
    }
    int64_t getReferenceTareCounts() const {
        return referenceTareCounts_.value_or(0);
    }
    int64_t getTareCounts() const { return tareCounts_.value_or(0); }
    const std::string& configName() const { return configName_; }

private:
    void handleReady();
    void handleDoReady();
    bool sensorDataEvent(const StatusMap& msg);
    bool trackForce(const StatusMap& msg);
    StatusMap forceG() const;

    std::string configName_;
    std::string name_;
    std::shared_ptr<LoadCellSensorIface> sensor_;
    std::deque<double> forceBuffer_;
    std::optional<int64_t> referenceTareCounts_;
    std::optional<int64_t> tareCounts_;
    std::optional<double> countsPerGram_;
    double invert_ = 1.;
    int forceBufferMax_ = 0;
    LcClientHelper clients_;
};

// ---------------------------------------------------------------------------
// LoadCellSampleCollector implementation
// ---------------------------------------------------------------------------

LoadCellSampleCollector::LoadCellSampleCollector(Printer& printer,
                                                 LoadCell& loadCell)
    : printer_(&printer), loadCell_(&loadCell),
      mcu_(loadCell.getSensor()->getMcu()),
      reactor_(&printer.reactor())
{
}

void LoadCellSampleCollector::startCollecting(
    std::optional<double> minTime)
{
    if (isStarted_)
        return;
    if (minTime.has_value())
        minTime_ = *minTime;
    isStarted_ = true;
    const StatusMap st =
        loadCell_->getSensor()->getStatus(reactor_->monotonic());
    if (auto it = st.items.find("errors"); it != st.items.end())
        startErrors_ = statusIntVal(it->second);
    if (auto it = st.items.find("overflows"); it != st.items.end())
        startOverflows_ = statusIntVal(it->second);
    loadCell_->addClient([this](const StatusMap& msg) {
        return onSamples(msg);
    });
}

bool LoadCellSampleCollector::onSamples(const StatusMap& msg)
{
    if (!isStarted_)
        return false; // already stopped, ignore
    if (auto it = msg.items.find("errors"); it != msg.items.end())
        errors_ = statusIntVal(it->second);
    if (auto it = msg.items.find("overflows"); it != msg.items.end())
        overflows_ = statusIntVal(it->second);
    auto dit = msg.items.find("data");
    if (dit != msg.items.end()) {
        if (const auto* rows = std::get_if<std::unique_ptr<StatusList>>(&dit->second.data)) {
            for (const auto& rowV : (*rows)->items) {
                const auto row = statusRowNums(rowV);
                if (row.empty())
                    continue;
                const double t = row[0];
                if (minTime_ <= t && t <= maxTime_) {
                    std::vector<double> r;
                    for (double v : row)
                        r.push_back(v);
                    samples_.push_back(std::move(r));
                }
                if (t > maxTime_) {
                    isStarted_ = false;
                }
            }
        }
    }
    if (static_cast<int>(samples_.size()) >= minCount_)
        isStarted_ = false;
    return isStarted_;
}

LoadCellSampleCollector::Result LoadCellSampleCollector::finishCollecting()
{
    isStarted_ = false;
    minTime_ = 0.;
    maxTime_ = std::numeric_limits<double>::infinity();
    minCount_ = std::numeric_limits<int>::max();
    Result res;
    res.samples = std::move(samples_);
    samples_.clear();
    res.errors = std::max(0, errors_ - startErrors_);
    errors_ = 0;
    res.overflows = std::max(0, overflows_ - startOverflows_);
    overflows_ = 0;
    if (mcu_ && mcu_->isFileoutput())
        res.samples = {{0., 0., 0.}};
    return res;
}

Task<LoadCellSampleCollector::Result>
LoadCellSampleCollector::collectUntilTimeout(double timeout)
{
    startCollecting();
    while (isStarted_) {
        const double now = reactor_->monotonic();
        if (mcu_->estimatedPrintTime(now) > timeout) {
            Result res = finishCollecting();
            throw CommandError(std::format(
                "LoadCellSampleCollector timed out! Collected {} samples,"
                " Errors: {}, Overflows: {}",
                res.samples.size(), res.errors, res.overflows));
        }
        if (mcu_->isFileoutput())
            break;
        co_await reactorSleep(*reactor_, kLcRetryDelay);
    }
    co_return finishCollecting();
}

LoadCellSampleCollector::Result LoadCellSampleCollector::stopCollecting()
{
    return finishCollecting();
}

Task<LoadCellSampleCollector::Result>
LoadCellSampleCollector::collectMin(int minCount)
{
    minCount_ = minCount;
    if (static_cast<int>(samples_.size()) >= minCount)
        co_return finishCollecting();
    const double printTime =
        mcu_->estimatedPrintTime(reactor_->monotonic());
    const double startTime = std::max(printTime, minTime_);
    const double sps = loadCell_->getSensor()->getSamplesPerSecond();
    co_return co_await collectUntilTimeout(
        startTime + 1. + (minCount / sps));
}

Task<LoadCellSampleCollector::Result>
LoadCellSampleCollector::collectUntil(double printTime)
{
    maxTime_ = printTime;
    if (!samples_.empty() && samples_.back()[0] >= printTime)
        co_return finishCollecting();
    co_return co_await collectUntilTimeout(maxTime_ + 1.);
}

// ---------------------------------------------------------------------------
// LoadCell implementation
// ---------------------------------------------------------------------------

LoadCell::LoadCell(ConfigWrapper& config,
                   std::shared_ptr<LoadCellSensorIface> sensor)
    : PrinterObject(config.getPrinter()),
      configName_(config.getName()),
      name_(lcLastWord(config.getName())), sensor_(std::move(sensor)),
      clients_(*config.getPrinter())
{
    const int bufferSize = static_cast<int>(
        sensor_->getSamplesPerSecond() / 2);
    // deque maxlen emulation: push_front/pop when over capacity.
    forceBufferMax_ = std::max(0, bufferSize);

    referenceTareCounts_ =
        config.getIntOr("reference_tare_counts", std::nullopt);
    tareCounts_ = referenceTareCounts_;
    countsPerGram_ = config.getFloatOr(
        "counts_per_gram", std::nullopt, kLcMinCountsPerGram,
        std::nullopt, std::nullopt, std::nullopt);
    invert_ = config.getChoiceOr<std::string, double>(
                  "sensor_orientation",
                  {{"normal", 1.}, {"inverted", -1.}}, "normal")
                  .value_or(1.);

    registerLoadCellCommands(config, *this);
    // Upstream: self.clients.add_mux_endpoint("load_cell/dump_force",
    // "load_cell", self.name, header).
    StatusList header;
    header.items.push_back(statusString("time"));
    header.items.push_back(statusString("force (g)"));
    header.items.push_back(statusString("counts"));
    header.items.push_back(statusString("tare_counts"));
    StatusMap apiResp;
    apiResp.items["header"] = statusArray(std::move(header));
    clients_.addMuxEndpoint("load_cell/dump_force", "load_cell", name_,
                            std::move(apiResp));

    printer_->registerEventHandler("klippy:ready", [this](const EventArgs&) {
        handleReady();
        return statusNull();
    });
}

void LoadCell::handleReady()
{
    // Upstream registers a reactor callback for _handle_do_ready.
    printer_->reactor().registerCallback([this](double) {
        handleDoReady();
    });
}

void LoadCell::handleDoReady()
{
    sensor_->addClient([this](const StatusMap& msg) {
        return sensorDataEvent(msg);
    });
    addClient([this](const StatusMap& msg) { return trackForce(msg); });
    if (isCalibrated()) {
        EventArgs evArgs;
        evArgs.push_back(statusObject(StatusMap{}));
        printer_->sendEvent("load_cell:calibrate", evArgs);
    }
    if (isTared()) {
        EventArgs evArgs;
        evArgs.push_back(statusObject(StatusMap{}));
        printer_->sendEvent("load_cell:tare", evArgs);
    }
}

bool LoadCell::sensorDataEvent(const StatusMap& msg)
{
    auto dit = msg.items.find("data");
    if (dit == msg.items.end())
        return false;
    const auto* rowsU =
        std::get_if<std::unique_ptr<StatusList>>(&dit->second.data);
    const StatusList* rows = rowsU ? rowsU->get() : nullptr;
    if (!rows)
        return false;
    StatusList samples;
    for (const auto& rowV : rows->items) {
        const auto row = statusRowNums(rowV);
        if (row.size() < 2)
            continue;
        StatusList entry;
        entry.items.push_back(statusDouble(row[0]));
        const int64_t counts = static_cast<int64_t>(row[1]);
        if (auto grams = countsToGrams(counts))
            entry.items.push_back(statusDouble(*grams));
        else
            entry.items.push_back(statusNull());
        entry.items.push_back(statusInt(counts));
        entry.items.push_back(
            statusInt(tareCounts_.value_or(0)));
        samples.items.push_back(statusArray(std::move(entry)));
    }
    StatusMap out;
    out.items["data"] = statusArray(std::move(samples));
    if (auto it = msg.items.find("errors"); it != msg.items.end())
        out.items["errors"] = cloneStatusValue(it->second);
    if (auto it = msg.items.find("overflows"); it != msg.items.end())
        out.items["overflows"] = cloneStatusValue(it->second);
    clients_.send(out);
    return true;
}

void LoadCell::tare(int64_t tareCounts)
{
    tareCounts_ = static_cast<int64_t>(tareCounts);
    EventArgs evArgs;
    evArgs.push_back(statusObject(StatusMap{}));
    printer_->sendEvent("load_cell:tare", evArgs);
}

void LoadCell::setCalibration(double countsPerGram, int64_t tareCounts)
{
    if (std::abs(countsPerGram) < kLcMinCountsPerGram)
        throw CommandError("Invalid counts per gram value");
    countsPerGram_ = countsPerGram;
    referenceTareCounts_ = static_cast<int64_t>(tareCounts);
    tareCounts_ = referenceTareCounts_;
    if (auto config = printer_->configObject()) {
        config->set(configName_, "counts_per_gram",
                    std::format("{:.5f}", countsPerGram));
        config->set(configName_, "reference_tare_counts",
                    std::format("{}", referenceTareCounts_.value()));
    }
    EventArgs evArgs;
    evArgs.push_back(statusObject(StatusMap{}));
    printer_->sendEvent("load_cell:calibrate", evArgs);
}

std::optional<double> LoadCell::countsToGrams(int64_t sample) const
{
    if (!isCalibrated() || !isTared())
        return std::nullopt;
    const double sampleDelta =
        static_cast<double>(sample - tareCounts_.value());
    return invert_ * (sampleDelta / countsPerGram_.value());
}

double LoadCell::countsToPercent(int64_t counts) const
{
    const auto [rangeMin, rangeMax] = saturationRange();
    (void)rangeMin;
    return (static_cast<double>(counts) / static_cast<double>(rangeMax)) *
           100.;
}

Task<double> LoadCell::avgCounts(int numSamples)
{
    if (numSamples < 0)
        numSamples = static_cast<int>(
            sensor_->getSamplesPerSecond());
    auto collector = getCollector();
    auto result = co_await collector.collectMin(numSamples);
    if (result.errors || result.overflows)
        throw CommandError(std::format(
            "Sensor reported {} errors while sampling",
            result.errors + result.overflows));
    const auto [rangeMin, rangeMax] = saturationRange();
    double sum = 0.;
    size_t n = 0;
    for (const auto& row : result.samples) {
        // counts = column index 2 (upstream select_column(samples, 2)).
        const double counts = row.size() > 2 ? row[2] : 0.;
        if (counts >= static_cast<double>(rangeMax) ||
            counts <= static_cast<double>(rangeMin))
            throw CommandError("Some samples are saturated (+/-100%)");
        sum += counts;
        ++n;
    }
    co_return n ? sum / n : 0.;
}

bool LoadCell::trackForce(const StatusMap& msg)
{
    if (!(isCalibrated() && isTared()))
        return true;
    auto dit = msg.items.find("data");
    if (dit == msg.items.end())
        return true;
    if (const auto* rows = std::get_if<std::unique_ptr<StatusList>>(&dit->second.data)) {
        for (const auto& rowV : (*rows)->items) {
            const auto row = statusRowNums(rowV);
            // upstream appends sample[1] — the grams column.
            if (row.size() > 1)
                forceBuffer_.push_back(row[1]);
        }
        while (forceBufferMax_ > 0 &&
               static_cast<int>(forceBuffer_.size()) > forceBufferMax_)
            forceBuffer_.pop_front();
    }
    return true;
}

StatusMap LoadCell::forceG() const
{
    StatusMap out;
    if (isCalibrated() && isTared() && !forceBuffer_.empty()) {
        double sum = 0., mn = forceBuffer_.front(),
               mx = forceBuffer_.front();
        for (double v : forceBuffer_) {
            sum += v;
            mn = std::min(mn, v);
            mx = std::max(mx, v);
        }
        const double avg = sum / forceBuffer_.size();
        out.items["force_g"] = statusDouble(advPyRound(avg, 1));
        out.items["min_force_g"] = statusDouble(advPyRound(mn, 1));
        out.items["max_force_g"] = statusDouble(advPyRound(mx, 1));
    }
    return out;
}

LoadCellSampleCollector LoadCell::getCollector()
{
    return LoadCellSampleCollector(*printer_, *this);
}

StatusMap LoadCell::getStatus(double eventtime)
{
    StatusMap status = forceG();
    status.items["is_calibrated"] = statusBool(isCalibrated());
    status.items["counts_per_gram"] =
        countsPerGram_.has_value() ? statusDouble(*countsPerGram_)
                                   : statusNull();
    status.items["reference_tare_counts"] =
        referenceTareCounts_.has_value()
            ? statusInt(*referenceTareCounts_)
            : statusNull();
    status.items["tare_counts"] =
        tareCounts_.has_value() ? statusInt(*tareCounts_) : statusNull();
    StatusMap sensorStatus = sensor_->getStatus(eventtime);
    for (auto& [k, v] : sensorStatus.items)
        status.items[k] = std::move(v);
    return status;
}

// ---------------------------------------------------------------------------
// LoadCellCommandHelper (mux commands LOAD_CELL_*)
// ---------------------------------------------------------------------------

void registerLoadCellCommands(ConfigWrapper& config, LoadCell& lc);

class LoadCellCommandHelper {
public:
    LoadCellCommandHelper(ConfigWrapper& config, LoadCell& loadCell)
        : printer_(config.getPrinter()), loadCell_(&loadCell),
          name_(lcLastWord(config.getName()))
    {
        gcode_ = advLookupGcode(*printer_);
        if (!gcode_)
            throw ConfigError("gcode object not available");
        const auto parts = lcNameParts(config.getName());
        registerCommands(parts.size() > 1 ? name_
                                          : std::optional<std::string>());
        if (parts.size() == 1)
            registerCommands(std::nullopt);
    }

private:
    void registerCommands(const std::optional<std::string>& name);
    Task<void> cmdTare(std::shared_ptr<GcodeCommand> gcmd);
    Task<void> cmdCalibrate(std::shared_ptr<GcodeCommand> gcmd);
    Task<void> cmdRead(std::shared_ptr<GcodeCommand> gcmd);
    Task<void> cmdDiagnostic(std::shared_ptr<GcodeCommand> gcmd);

    Printer* printer_ = nullptr;
    LoadCell* loadCell_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    std::string name_;
};

void LoadCellCommandHelper::registerCommands(
    const std::optional<std::string>& name)
{
    auto sched = [this, name](const std::string& cmd,
                        Task<void> (LoadCellCommandHelper::*body)(
                            std::shared_ptr<GcodeCommand>),
                        const std::string& help) {
        gcode_->registerMuxCommand(
            cmd, "LOAD_CELL", name,
            [this, body](GcodeCommand& gcmd) {
                auto durable = advDurableGcmd(*gcode_, gcmd);
                lcDispatch(*gcode_, *printer_, gcmd.command(),
                           (this->*body)(durable));
            },
            help);
    };
    sched("LOAD_CELL_TARE", &LoadCellCommandHelper::cmdTare,
          "Set the Zero point of the load cell");
    sched("LOAD_CELL_CALIBRATE", &LoadCellCommandHelper::cmdCalibrate,
          "Start interactive calibration tool");
    sched("LOAD_CELL_READ", &LoadCellCommandHelper::cmdRead,
          "Take a reading from the load cell");
    sched("LOAD_CELL_DIAGNOSTIC", &LoadCellCommandHelper::cmdDiagnostic,
          "Check the health of the load cell");
}

Task<void> LoadCellCommandHelper::cmdTare(
    std::shared_ptr<GcodeCommand> gcmd)
{
    const double tareCounts =
        co_await loadCell_->avgCounts(-1);
    loadCell_->tare(static_cast<int64_t>(tareCounts));
    const double tarePercent =
        loadCell_->countsToPercent(static_cast<int64_t>(tareCounts));
    gcmd->responder()->respondInfo(std::format(
        "Load cell tare value: {:.2f}% ({})", tarePercent,
        static_cast<int64_t>(tareCounts)));
    co_return;
}

Task<void> LoadCellCommandHelper::cmdCalibrate(
    std::shared_ptr<GcodeCommand> /*gcmd*/)
{
    // LoadCellGuidedCalibrationHelper registers ABORT/ACCEPT/TARE/
    // CALIBRATE and prints the instructions.
    guidedCalibrationStart(*printer_, *loadCell_);
    co_return;
}

Task<void> LoadCellCommandHelper::cmdRead(
    std::shared_ptr<GcodeCommand> gcmd)
{
    const double counts = co_await loadCell_->avgCounts(-1);
    const double percent =
        loadCell_->countsToPercent(static_cast<int64_t>(counts));
    const auto grams = loadCell_->countsToGrams(
        static_cast<int64_t>(counts));
    auto* r = gcmd->responder();
    if (percent >= 100. || percent <= -100.)
        r->respondInfo(std::format("Err ({:.2f}%)", percent));
    if (!grams.has_value())
        r->respondInfo(std::format("---.-g ({:.2f}%)", percent));
    else
        r->respondInfo(
            std::format("{:.1f}g ({:.2f}%)", *grams, percent));
    co_return;
}

Task<void> LoadCellCommandHelper::cmdDiagnostic(
    std::shared_ptr<GcodeCommand> gcmd)
{
    auto* r = gcmd->responder();
    r->respondInfo("Collecting load cell data for 10 seconds...");
    auto collector = loadCell_->getCollector();
    collector.startCollecting();
    // Upstream reactor.pause(reactor.monotonic() + 10.) — coroutine.
    co_await reactorSleep(printer_->reactor(), 10.);
    auto result = collector.stopCollecting();
    if (result.errors || result.overflows)
        r->respondInfo(std::format(
            "Sensor reported errors: {} errors, {} overflows",
            result.errors, result.overflows));
    else
        r->respondInfo("Sensor reported no errors");
    if (result.samples.empty())
        throw CommandError("No samples returned from sensor!");
    // counts = column index 2
    std::vector<double> counts;
    for (const auto& row : result.samples)
        counts.push_back(row.size() > 2 ? row[2] : 0.);
    const auto [rangeMin, rangeMax] = loadCell_->saturationRange();
    int goodCount = 0, saturationCount = 0;
    for (double c : counts) {
        if (c >= static_cast<double>(rangeMax) ||
            c <= static_cast<double>(rangeMin))
            ++saturationCount;
        else
            ++goodCount;
    }
    r->respondInfo(std::format("Samples Collected: {}", counts.size()));
    if (counts.size() > 2) {
        const double sensorSps =
            loadCell_->getSensor()->getSamplesPerSecond();
        const double sps =
            static_cast<double>(counts.size()) /
            (result.samples.back()[0] - result.samples.front()[0]);
        r->respondInfo(std::format(
            "Measured samples per second: {:.1f}, configured: {:.1f}",
            sps, sensorSps));
    }
    {
        std::vector<double> uniq = counts;
        std::sort(uniq.begin(), uniq.end());
        uniq.erase(std::unique(uniq.begin(), uniq.end()), uniq.end());
        r->respondInfo(std::format(
            "Good samples: {}, Saturated samples: {}, Unique values: {}",
            goodCount, saturationCount, uniq.size()));
    }
    const double maxPct = loadCell_->countsToPercent(
        static_cast<int64_t>(*std::max_element(counts.begin(),
                                               counts.end())));
    const double minPct = loadCell_->countsToPercent(
        static_cast<int64_t>(*std::min_element(counts.begin(),
                                               counts.end())));
    r->respondInfo(std::format("Sample range: [{:.2f}% to {:.2f}%]",
                               minPct, maxPct));
    r->respondInfo(std::format(
        "Sample range / sensor capacity: {:.5f}%",
        (maxPct - minPct) / 2.));
    co_return;
}

// ---------------------------------------------------------------------------
// LoadCellGuidedCalibrationHelper
// ---------------------------------------------------------------------------

class LoadCellGuidedCalibrationHelper {
public:
    LoadCellGuidedCalibrationHelper(Printer& printer, LoadCell& loadCell)
        : printer_(&printer), loadCell_(&loadCell)
    {
        gcode_ = advLookupGcode(*printer_);
        if (!gcode_)
            throw ConfigError("gcode object not available");
        registerCommands();
        gcode_->respondInfo(
            "Starting load cell calibration. \n"
            "1.) Remove all load and run TARE. \n"
            "2.) Apply a known load, run CALIBRATE GRAMS=nnn. \n"
            "Complete calibration with the ACCEPT command.\n"
            "Use the ABORT command to quit.");
    }

private:
    void verifyNoActiveCalibration();
    void registerCommands();
    void finalize(bool saveResults);
    void cmdAbort(GcodeCommand& gcmd);
    void cmdAccept(GcodeCommand& gcmd);
    void cmdTare(GcodeCommand& gcmd);
    void cmdCalibrate(GcodeCommand& gcmd);
    double countsPerGram(double grams, double calCounts) const;
    double capacityKg(double cpg) const;

    Printer* printer_ = nullptr;
    LoadCell* loadCell_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    std::optional<int64_t> tareCounts_;
    std::optional<double> countsPerGram_;
    double tarePercent_ = 0.;
};

void LoadCellGuidedCalibrationHelper::verifyNoActiveCalibration()
{
    try
    {
        gcode_->registerCommand("TARE",
                                [](GcodeCommand&) {}, false,
                                std::nullopt);
    }
    catch (const ConfigError&)
    {
        throw CommandError(
            "Already Calibrating a Load Cell. Use ABORT to quit.");
    }
    // Upstream immediately unregisters the 'dummy' handler.
    gcode_->registerCommand("TARE", GcodeHandler{}, false,
                            std::nullopt);
}

void LoadCellGuidedCalibrationHelper::registerCommands()
{
    verifyNoActiveCalibration();
    gcode_->registerCommand(
        "ABORT", [this](GcodeCommand& g) { cmdAbort(g); }, false,
        "Abort load cell calibration tool");
    gcode_->registerCommand(
        "ACCEPT", [this](GcodeCommand& g) { cmdAccept(g); }, false,
        "Accept calibration results and apply to load cell");
    gcode_->registerCommand(
        "TARE", [this](GcodeCommand& g) { cmdTare(g); }, false,
        "Tare the load cell");
    gcode_->registerCommand(
        "CALIBRATE", [this](GcodeCommand& g) { cmdCalibrate(g); }, false,
        "Enter the load cell value in grams");
}

double LoadCellGuidedCalibrationHelper::countsPerGram(
    double grams, double calCounts) const
{
    return std::abs(static_cast<double>(tareCounts_.value() -
                                        static_cast<int64_t>(calCounts))) /
           grams;
}

double LoadCellGuidedCalibrationHelper::capacityKg(double cpg) const
{
    const auto [rangeMin, rangeMax] = loadCell_->saturationRange();
    (void)rangeMin;
    return static_cast<double>(
               static_cast<int64_t>(rangeMax -
                                    std::abs(static_cast<int64_t>(
                                        tareCounts_.value()))) /
               static_cast<int64_t>(cpg)) /
           1000.;
}

void LoadCellGuidedCalibrationHelper::finalize(bool saveResults)
{
    for (const char* name : {"ABORT", "ACCEPT", "TARE", "CALIBRATE"})
        gcode_->registerCommand(name, GcodeHandler{}, false,
                                std::nullopt);
    if (!saveResults) {
        gcode_->respondInfo("Load cell calibration aborted");
        return;
    }
    if (!countsPerGram_.has_value() || !tareCounts_.has_value()) {
        gcode_->respondInfo(
            "Calibration process is incomplete, aborting");
        return;
    }
    loadCell_->setCalibration(*countsPerGram_, *tareCounts_);
    gcode_->respondInfo(std::format(
        "Load cell calibration settings:\n\n"
        "counts_per_gram: {:.6f}\n"
        "reference_tare_counts: {}\n\n"
        "The SAVE_CONFIG command will update the printer config file"
        " with the above and restart the printer.",
        *countsPerGram_, *tareCounts_));
    loadCell_->tare(*tareCounts_);
}

void LoadCellGuidedCalibrationHelper::cmdAbort(GcodeCommand& /*gcmd*/)
{
    finalize(false);
}

void LoadCellGuidedCalibrationHelper::cmdAccept(GcodeCommand& /*gcmd*/)
{
    finalize(true);
}

void LoadCellGuidedCalibrationHelper::cmdTare(GcodeCommand& gcmd)
{
    // avg_counts is a coroutine upstream-blocking call; run it as a
    // guarded task that continues the calibration flow.
    auto self = std::shared_ptr<LoadCellGuidedCalibrationHelper>(
        this, [](LoadCellGuidedCalibrationHelper*) {});
    (void)self;
    // Simpler: schedule a task that performs avg then continues inline.
    auto durable = advDurableGcmd(*gcode_, gcmd);
    auto task = [this, durable]() -> Task<void> {
        const double counts = co_await loadCell_->avgCounts(-1);
        tareCounts_ = static_cast<int64_t>(counts);
        countsPerGram_.reset(); // require re-calibration on tare
        tarePercent_ =
            loadCell_->countsToPercent(*tareCounts_);
        durable->responder()->respondInfo(std::format(
            "Load cell tare value: {:.2f}% ({})", tarePercent_,
            *tareCounts_));
        if (tarePercent_ > 2.)
            durable->responder()->respondInfo(
                "WARNING: tare value is more than 2% away from 0!\n"
                "The load cell's range will be impacted.\n"
                "Check for external force on the load cell.");
        durable->responder()->respondInfo(
            "Now apply a known force to the load cell and enter "
            "the force value with:\n CALIBRATE GRAMS=nnn");
        co_return;
    }();
    lcDispatch(*gcode_, *printer_, "TARE", std::move(task));
}

void LoadCellGuidedCalibrationHelper::cmdCalibrate(GcodeCommand& gcmd)
{
    if (!tareCounts_.has_value()) {
        gcmd.responder()->respondInfo("You must use TARE first.");
        return;
    }
    const double grams =
        gcmd.getFloat("GRAMS", 0., 50., 25000.);
    // avg_counts coroutine — schedule continuation.
    auto durable = advDurableGcmd(*gcode_, gcmd);
    auto task = [this, durable, grams]() -> Task<void> {
        const double calCounts = co_await loadCell_->avgCounts(-1);
        const double calPercent = loadCell_->countsToPercent(
            static_cast<int64_t>(calCounts));
        const double cpg = countsPerGram(grams, calCounts);
        const double capKg = capacityKg(cpg);
        durable->responder()->respondInfo(std::format(
            "Calibration value: {:.2f}% ({}), Counts/gram: {:.5f}, "
            "Total capacity: +/- {:.2f}Kg",
            calPercent, static_cast<int64_t>(calCounts), cpg, capKg));
        const auto [rangeMin, rangeMax] = loadCell_->saturationRange();
        if (calCounts >= static_cast<double>(rangeMax) ||
            calCounts <= static_cast<double>(rangeMin))
            throw CommandError(
                "ERROR: Sensor is saturated with too much load!\n"
                "Use less force to calibrate the load cell.");
        if (calCounts == static_cast<double>(*tareCounts_))
            throw CommandError(
                "ERROR: Tare and Calibration readings are the same!\n"
                "Check wiring and validate sensor with READ_LOAD_CELL "
                "command.");
        if (std::abs(calPercent - tarePercent_) < 1.)
            throw CommandError(
                "ERROR: Tare and Calibration readings are less than 1% "
                "different!\n"
                "Use more force when calibrating or a higher sensor "
                "gain.");
        countsPerGram_ = cpg; // only set after all errors raised
        if (capKg < 1.)
            durable->responder()->respondInfo(
                "WARNING: Load cell capacity is less than 1kg!\n"
                "Check wiring and consider using a lower sensor gain.");
        if (capKg > 25.)
            durable->responder()->respondInfo(
                "WARNING: Load cell capacity is more than 25Kg!\n"
                "Check wiring and consider using a higher sensor gain.");
        durable->responder()->respondInfo(
            "Accept calibration with the ACCEPT command.");
        co_return;
    }();
    lcDispatch(*gcode_, *printer_, "CALIBRATE", std::move(task));
}

/// Upstream LoadCellGuidedCalibrationHelper(printer, load_cell) entry.
void guidedCalibrationStart(Printer& printer, LoadCell& loadCell)
{
    // The helper self-registers ABORT/ACCEPT/TARE/CALIBRATE; keep it
    // alive for the printer lifetime (commands hold lambdas capturing
    // `this`, so it must not be destroyed).
    auto* helper = new LoadCellGuidedCalibrationHelper(printer, loadCell);
    (void)helper;
}

void registerLoadCellCommands(ConfigWrapper& config, LoadCell& lc)
{
    // Upstream LoadCellCommandHelper(config, self) — the helper's gcode
    // lambdas capture `this`, so it must outlive the printer object.
    // Leak intentionally (printer-lifetime object, like the guided
    // calibration helper).
    new LoadCellCommandHelper(config, lc);
}

// ---------------------------------------------------------------------------
// LoadCell factory + module registration
// ---------------------------------------------------------------------------

namespace {

std::shared_ptr<LoadCellSensorIface> makeLoadCellSensor(
    ConfigWrapper& config)
{
    // sensor_type choices: hx71x + ads1220 + cs1237 + ads131m0x.
    const std::string raw = config.get("sensor_type");
    if (raw == "hx711")
        return hx711Create(config);
    if (raw == "hx717")
        return hx717Create(config);
    if (raw == "cs1237") {
        auto s = cs1237Create(config);
        return std::make_shared<AdcSensorAdapter<CS1237Sensor>>(s);
    }
    // ADS1220 / ADS131M0X variants — reuse the AdcSensorModules factories.
    if (raw == "ads1220") {
        auto s = ads1220Create(config);
        return std::make_shared<AdcSensorAdapter<ADS1220>>(s);
    }
    if (raw == "ads131m02" || raw == "ads131m04") {
        auto s = raw == "ads131m02" ? ads131m02Create(config)
                                    : ads131m04Create(config);
        return std::make_shared<AdcSensorAdapter<ADS131M0X>>(s);
    }
    throw ConfigError("Invalid value for 'sensor_type' option in section '" +
                      config.getName() + "'");
}

std::shared_ptr<PrinterObject> loadCellFactory(ConfigWrapper& config)
{
    return std::make_shared<LoadCell>(config, makeLoadCellSensor(config));
}

} // namespace

} // namespace  (closes the load_cell section anonymous namespace)

// ===========================================================================
// load_cell_probe.py — TapAnalysis / ParamHelper / ContinuousTareFilter /
//   ContinuousTareFilterHelper / check_sensor_errors / _lookup_z_pos /
//   LoadCellProbeConfigHelper / LoadCellProbingMove / TappingMove /
//   LCBestFit / TapSession / LoadCellProbeCommands / LoadCellParameterHelper
//   / LoadCellPrinterProbe
// ===========================================================================

namespace {

// MCU SOS filter scaled to "fractional grams" for consistent sensor
// precision (upstream FRAC_GRAMS_CONV).
constexpr double kLcFracGramsConv = 32768.0;
// Minimum ascent samples needed for piecewise least-squares fit.
constexpr int kLcFitMinPoints = 3;
// Time window for collecting ascent data in seconds.
constexpr double kLcAscentDataWindow = 0.3;

using LcMatrix = std::vector<std::vector<double>>;

// -- mathutil ports (local copies; same code as BedLeveling.cpp) ----------

LcMatrix lcMatTransp(const LcMatrix& a)
{
    if (a.empty())
        return {};
    const size_t cols = a[0].size();
    LcMatrix out(cols);
    for (size_t i = 0; i < cols; ++i)
        for (const auto& row : a)
            out[i].push_back(row[i]);
    return out;
}

std::optional<LcMatrix> lcMatMatMul(const LcMatrix& a, const LcMatrix& b)
{
    if (a.empty() || a[0].empty() || b.empty() || a[0].size() != b.size())
        return std::nullopt;
    const LcMatrix bt = lcMatTransp(b);
    LcMatrix out(a.size(), std::vector<double>(bt.size(), 0.));
    for (size_t i = 0; i < a.size(); ++i)
        for (size_t j = 0; j < bt.size(); ++j) {
            const size_t n = std::min(a[i].size(), bt[j].size());
            double s = 0.;
            for (size_t k = 0; k < n; ++k)
                s += a[i][k] * bt[j][k];
            out[i][j] = s;
        }
    return out;
}

/// Upstream mathutil.gaussian_solve (allow_underdetermined=false only —
/// LCBestFit never passes the flag).
std::optional<LcMatrix> lcGaussianSolve(LcMatrix m, LcMatrix res)
{
    const size_t rowsM = m.size();
    for (size_t ii = rowsM; ii-- > 0;) {
        const size_t i = ii;
        size_t piv = 0;
        double best = std::abs(m[0][i]);
        for (size_t k = 1; k <= i; ++k) {
            const double v = std::abs(m[k][i]);
            if (v > best) {
                best = v;
                piv = k;
            }
        }
        if (i != piv) {
            std::swap(m[i], m[piv]);
            std::swap(res[i], res[piv]);
        }
        const double diag = m[i][i];
        double recipr;
        if (std::abs(diag) < 1e-10)
            return std::nullopt;
        recipr = 1. / diag;
        std::vector<double> m_i(m[i].begin(), m[i].begin() + i);
        for (auto& v : m_i)
            v *= recipr;
        for (auto& v : res[i])
            v *= recipr;
        for (size_t j = 0; j < i; ++j) {
            const double c = m[j][i];
            for (size_t k = 0; k < i; ++k)
                m[j][k] -= c * m_i[k];
            m[j].resize(i);
            for (size_t k = 0; k < res[j].size(); ++k)
                res[j][k] -= c * res[i][k];
        }
        m[i] = std::move(m_i);
    }
    LcMatrix rest = lcMatTransp(res);
    if (rest.empty())
        return res;
    for (auto& restK : rest)
        for (size_t i = 1; i < rowsM; ++i) {
            double s = 0.;
            for (size_t k = 0; k < i; ++k)
                s += m[i][k] * restK[k];
            restK[i] -= s;
        }
    return lcMatTransp(rest);
}

// -- TapAnalysis ------------------------------------------------------------

/// Upstream TapAnalysis — samples are (time, counts, scaled) rows.
struct LcTapAnalysis {
    std::vector<double> time;
    std::vector<double> force;

    explicit LcTapAnalysis(
        const std::vector<std::vector<double>>& samples)
    {
        for (const auto& row : samples) {
            time.push_back(row.size() > 0 ? row[0] : 0.);
            force.push_back(row.size() > 1 ? row[1] : 0.);
        }
    }

    /// Upstream to_dict — StatusMap {time, force, is_valid}.
    StatusMap toDict() const
    {
        StatusList tl, fl;
        for (double t : time)
            tl.items.push_back(statusDouble(t));
        for (double f : force)
            fl.items.push_back(statusDouble(f));
        StatusMap out;
        out.items["time"] = statusArray(std::move(tl));
        out.items["force"] = statusArray(std::move(fl));
        out.items["is_valid"] = statusBool(true);
        return out;
    }
};

// -- ParamHelper ------------------------------------------------------------

/**
 * @brief Upstream ParamHelper — one typed config/gcode parameter with
 * constraints.  The config value is read once at construction (upstream
 * `self.value = self.get(config=config)`); getX() then reads the
 * per-command override when a gcmd carrying the parameter is given.
 */
class LcParamHelper {
public:
    enum class Kind { Int, Float, FloatList };

    /**
     * @param intDefault  default for Kind::Int (disengaged = None)
     * @param floatDefault default for Kind::Float (disengaged = None)
     * @param minval/maxval numeric bounds (stored as double; the int
     *        getters cast back — all int-param bounds in this module
     *        are integral, matching upstream)
     * @param above/below strict bounds (float params / float lists)
     * @param maxLen      float_list length cap
     */
    LcParamHelper(ConfigWrapper& config, std::string name, Kind kind,
                  std::optional<int64_t> intDefault,
                  std::optional<double> floatDefault,
                  std::optional<double> minval,
                  std::optional<double> maxval,
                  std::optional<double> above,
                  std::optional<double> below,
                  std::optional<size_t> maxLen)
        : configSection_(config.getName()), name_(std::move(name)),
          kind_(kind), minval_(minval), maxval_(maxval), above_(above),
          below_(below), maxLen_(maxLen)
    {
        switch (kind_) {
        case Kind::Int:
            iVal_ = config.getIntOr(name_, intDefault, toI(minval_),
                                    toI(maxval_));
            break;
        case Kind::Float:
            fVal_ = config.getFloatOr(name_, floatDefault, minval_,
                                      maxval_, above_, below_);
            break;
        case Kind::FloatList: {
            // Upstream default = self.value or [] — never None.
            lVal_ = config.getFloatListOr(name_, std::vector<double>{},
                                          ",", std::nullopt)
                        .value_or(std::vector<double>{});
            if (!lVal_.empty())
                validateFloatList(nullptr, lVal_, std::nullopt,
                                  std::nullopt);
            break;
        }
        }
    }

    /// Upstream get(gcmd) for int params (returns disengaged for None).
    std::optional<int64_t> getInt(
        const GcodeCommand* gcmd, std::optional<int64_t> minval = {},
        std::optional<int64_t> maxval = {}) const
    {
        if (!gcmd)
            return iVal_;
        const std::string upper = upperName();
        if (gcmd->params().find(upper) == nullptr)
            return iVal_;
        // `minval or self.minval` — Python truthiness (0 is falsy).
        const auto effMin = toI(pyOrD(toD(minval), minval_));
        const auto effMax = toI(pyOrD(toD(maxval), maxval_));
        return gcmd->getInt(upper, iVal_.value_or(0), effMin, effMax);
    }

    /// Upstream get(gcmd) for float params (disengaged for None).
    std::optional<double> getFloat(
        const GcodeCommand* gcmd, std::optional<double> minval = {},
        std::optional<double> maxval = {},
        std::optional<double> above = {},
        std::optional<double> below = {}) const
    {
        if (!gcmd)
            return fVal_;
        const std::string upper = upperName();
        if (gcmd->params().find(upper) == nullptr)
            return fVal_;
        return gcmd->getFloat(upper, fVal_.value_or(0.),
                              pyOrD(minval, minval_),
                              pyOrD(maxval, maxval_),
                              pyOrD(above, above_), pyOrD(below, below_));
    }

    /// Upstream get(gcmd, above=, below=) for float_list params.
    std::vector<double> getFloatList(
        const GcodeCommand* gcmd, std::optional<double> above = {},
        std::optional<double> below = {}) const
    {
        // `default = (self.value or [])` — lVal_ already models this.
        if (!gcmd)
            return lVal_;
        const std::string upper = upperName();
        if (gcmd->params().find(upper) == nullptr)
            return lVal_;
        const std::string value = gcmd->get(upper, "");
        if (value.find_first_not_of(" \t\r\n") == std::string::npos)
            return {};
        std::vector<double> out;
        size_t pos = 0;
        while (pos <= value.size()) {
            const size_t comma = value.find(',', pos);
            std::string part = value.substr(
                pos, comma == std::string::npos
                         ? std::string::npos
                         : comma - pos);
            const size_t b = part.find_first_not_of(" \t\r\n");
            const size_t e = part.find_last_not_of(" \t\r\n");
            part = (b == std::string::npos)
                       ? ""
                       : part.substr(b, e - b + 1);
            try {
                size_t used = 0;
                const double v = std::stod(part, &used);
                if (used != part.size())
                    throw std::invalid_argument("trailing");
                out.push_back(v);
            } catch (...) {
                throw CommandError(std::format(
                    "Error on '{}': unable to parse {}",
                    gcmd->commandLine(), value));
            }
            if (comma == std::string::npos)
                break;
            pos = comma + 1;
        }
        if (!out.empty())
            validateFloatList(gcmd, out, above, below);
        return out;
    }

private:
    std::string upperName() const
    {
        std::string u = name_;
        for (char& c : u)
            c = static_cast<char>(std::toupper(
                static_cast<unsigned char>(c)));
        return u;
    }

    static std::optional<double> pyOrD(std::optional<double> a,
                                       std::optional<double> b)
    {
        // `a or b`: a wins when engaged and non-zero (0.0 is falsy).
        if (a.has_value() && *a != 0.)
            return a;
        return b;
    }
    static std::optional<double> toD(std::optional<int64_t> v)
    {
        return v.has_value()
                   ? std::optional<double>(static_cast<double>(*v))
                   : std::nullopt;
    }
    static std::optional<int64_t> toI(std::optional<double> v)
    {
        // Bounds stored as double; int-param bounds are integral.
        return v.has_value()
                   ? std::optional<int64_t>(static_cast<int64_t>(*v))
                   : std::nullopt;
    }

    /// Upstream _validate_float.
    void validateFloat(const std::string& description,
                       std::function<void(const std::string&)> error,
                       double value, std::optional<double> above,
                       std::optional<double> below) const
    {
        const auto effAbove = pyOrD(above, above_);
        if (effAbove.has_value() && value <= *effAbove)
            error(std::format("{} must be above {}", description,
                              *effAbove));
        const auto effBelow = pyOrD(below, below_);
        if (effBelow.has_value() && value >= *effBelow)
            error(std::format("{} must be below {}", description,
                              *effBelow));
    }

    /// Upstream _validate_float_list.
    void validateFloatList(
        const GcodeCommand* gcmd, const std::vector<double>& values,
        std::optional<double> above, std::optional<double> below) const
    {
        std::string description;
        std::function<void(const std::string&)> error;
        if (gcmd) {
            description = std::format("Error on '{}': {}",
                                      gcmd->commandLine(), upperName());
            error = [](const std::string& m) {
                throw CommandError(m);
            };
        } else {
            description = std::format("Option '{}' in section '{}'",
                                      name_, configSection_);
            error = [](const std::string& m) {
                throw ConfigError(m);
            };
        }
        if (maxLen_.has_value() && values.size() > *maxLen_)
            error(std::format("{} has maximum length {}", description,
                              *maxLen_));
        for (double v : values)
            validateFloat(description, error, v, above, below);
    }

    std::string configSection_;
    std::string name_;
    Kind kind_;
    std::optional<int64_t> iVal_;
    std::optional<double> fVal_;
    std::vector<double> lVal_;
    std::optional<double> minval_;
    std::optional<double> maxval_;
    std::optional<double> above_;
    std::optional<double> below_;
    std::optional<size_t> maxLen_;
};

// -- ContinuousTareFilter / ContinuousTareFilterHelper ----------------------

/// Upstream ContinuousTareFilter — filter design parameters + __eq__.
struct LcContinuousTareFilter {
    double sps = 0.;
    std::optional<double> drift;
    std::optional<int64_t> driftDelay;
    std::optional<double> buzz;
    std::optional<int64_t> buzzDelay;
    std::vector<double> notches;
    double notchQuality = 0.;

    bool operator==(const LcContinuousTareFilter& o) const
    {
        return sps == o.sps && drift == o.drift &&
               driftDelay == o.driftDelay && buzz == o.buzz &&
               buzzDelay == o.buzzDelay && notches == o.notches &&
               notchQuality == o.notchQuality;
    }

    /// Upstream design_filter(error_func).
    TaDigitalFilter designFilter(
        const std::function<void(const std::string&)>& errorFunc) const
    {
        TaDigitalFilter df(sps, errorFunc);
        if (drift.has_value() && *drift != 0.)
            df.addHighpass(*drift, static_cast<int>(*driftDelay));
        if (buzz.has_value() && *buzz != 0.)
            df.addLowpass(*buzz, static_cast<int>(*buzzDelay));
        for (double notch : notches)
            df.addNotch(notch, notchQuality);
        return df;
    }
};

/// Upstream ContinuousTareFilterHelper.
class LcTareFilterHelper {
public:
    LcTareFilterHelper(ConfigWrapper& config,
                       LoadCellSensorIface& sensor,
                       TaMcuSosFilter& sosFilter)
        : printer_(config.getPrinter()), sosFilter_(&sosFilter),
          sps_(sensor.getSamplesPerSecond()),
          driftParam_(config, "drift_filter_cutoff_frequency",
                      LcParamHelper::Kind::Float, std::nullopt,
                      std::nullopt, 0.1, 20.0, std::nullopt,
                      std::nullopt, std::nullopt),
          driftDelayParam_(config, "drift_filter_delay",
                           LcParamHelper::Kind::Int, 2, std::nullopt,
                           1.0, 2.0, std::nullopt, std::nullopt,
                           std::nullopt),
          buzzParam_(config, "buzz_filter_cutoff_frequency",
                     LcParamHelper::Kind::Float, std::nullopt,
                     std::nullopt, std::nullopt, std::nullopt,
                     std::min(80.0, std::floor(sps_ / 2.) - 1.0),
                     std::floor(sps_ / 2.), std::nullopt),
          buzzDelayParam_(config, "buzz_filter_delay",
                          LcParamHelper::Kind::Int, 2, std::nullopt,
                          1.0, 2.0, std::nullopt, std::nullopt,
                          std::nullopt),
          notchesParam_(config, "notch_filter_frequencies",
                        LcParamHelper::Kind::FloatList, std::nullopt,
                        std::nullopt, std::nullopt, std::nullopt, 0.,
                        std::floor(sps_ / 2.), 2),
          notchQualityParam_(config, "notch_filter_quality",
                             LcParamHelper::Kind::Float, std::nullopt,
                             2.0, 0.5, 6.0, std::nullopt, std::nullopt,
                             std::nullopt)
    {
        configDesign_ = buildFilter(nullptr);
        activeDesign_ = configDesign_;
        auto design = activeDesign_.designFilter(
            [](const std::string& m) { throw ConfigError(m); });
        sosFilter_->setFilterDesign(design);
    }

    /// Upstream update_from_command.
    void updateFromCommand(GcodeCommand& gcmd)
    {
        const auto gcmdFilter = buildFilter(&gcmd);
        if (activeDesign_ == gcmdFilter)
            return;
        // Upstream quirk: designs from _active_design (not gcmd_filter)
        // and never updates _active_design — replicated verbatim.
        auto design = activeDesign_.designFilter(
            [](const std::string& m) { throw CommandError(m); });
        sosFilter_->setFilterDesign(design);
    }

private:
    LcContinuousTareFilter buildFilter(const GcodeCommand* gcmd)
    {
        LcContinuousTareFilter f;
        f.sps = sps_;
        f.drift = driftParam_.getFloat(gcmd);
        f.driftDelay = driftDelayParam_.getInt(gcmd);
        f.buzz = buzzParam_.getFloat(gcmd);
        f.buzzDelay = buzzDelayParam_.getInt(gcmd);
        // notches must be between drift and buzz:
        f.notches = notchesParam_.getFloatList(gcmd, f.drift, f.buzz);
        f.notchQuality = notchQualityParam_.getFloat(gcmd).value_or(0.);
        return f;
    }

    Printer* printer_ = nullptr;
    TaMcuSosFilter* sosFilter_ = nullptr;
    double sps_ = 0.;
    LcParamHelper driftParam_;
    LcParamHelper driftDelayParam_;
    LcParamHelper buzzParam_;
    LcParamHelper buzzDelayParam_;
    LcParamHelper notchesParam_;
    LcParamHelper notchQualityParam_;
    LcContinuousTareFilter configDesign_;
    LcContinuousTareFilter activeDesign_;
};

// -- Shared helpers ----------------------------------------------------------

/// Upstream check_sensor_errors — returns the samples, throws on errors.
std::vector<std::vector<double>> lcCheckSensorErrors(
    const LoadCellSampleCollector::Result& results)
{
    if (results.errors)
        throw CommandError(std::format(
            "Load cell sensor reported errors while probing: {} errors,"
            " {} overflows",
            results.errors, results.overflows));
    return results.samples;
}

/// Upstream _lookup_z_pos — Z position at a given print_time using
/// stepper history.
double lcLookupZPos(ToolHead& toolhead, double posTime)
{
    Kinematics* kin = toolhead.getKinematics();
    StepperPositions kinSpos;
    for (MCUStepper* s : kin->getSteppers()) {
        const int64_t mcuPos = s->getPastMcuPosition(posTime);
        kinSpos[s->getName()] = s->mcuToCommandedPosition(mcuPos);
    }
    const Coord pos = kin->calcPosition(kinSpos);
    return pos[2];
}

/// Collector handle — shared_ptr keeps the object identity stable (the
/// sensor client callback captures `this` at startCollecting time).
using LcCollectorPtr =
    std::shared_ptr<LoadCellSampleCollector>;

// -- LoadCellProbeConfigHelper ----------------------------------------------

/// Upstream LoadCellProbeConfigHelper.
class LcProbeConfigHelper {
public:
    LcProbeConfigHelper(ConfigWrapper& config, LoadCell& loadCell)
        : printer_(config.getPrinter()), loadCell_(&loadCell),
          sensor_(loadCell.getSensor()),
          // Collect 4 x 60hz power cycles of data to average across
          // power noise.
          tareTimeParam_(config, "tare_time", LcParamHelper::Kind::Float,
                         std::nullopt, 4. / 60., 0.01, 1.0,
                         std::nullopt, std::nullopt, std::nullopt),
          triggerForceParam_(config, "trigger_force",
                             LcParamHelper::Kind::Float, std::nullopt,
                             75., 10., 250., std::nullopt,
                             std::nullopt, std::nullopt),
          forceSafetyLimitParam_(config, "force_safety_limit",
                                 LcParamHelper::Kind::Float,
                                 std::nullopt, 2000., 100., 10000.,
                                 std::nullopt, std::nullopt,
                                 std::nullopt)
    {
    }

    int getTareSamples(const GcodeCommand* gcmd = nullptr) const
    {
        const double tareTime =
            tareTimeParam_.getFloat(gcmd).value_or(0.);
        const double sps = sensor_->getSamplesPerSecond();
        return std::max(2, static_cast<int>(std::ceil(tareTime * sps)));
    }

    double getTriggerForceGrams(const GcodeCommand* gcmd = nullptr) const
    {
        return triggerForceParam_.getFloat(gcmd).value_or(0.);
    }

    double getSafetyLimitGrams(const GcodeCommand* gcmd = nullptr) const
    {
        return forceSafetyLimitParam_.getFloat(gcmd).value_or(0.);
    }

    /// Upstream get_safety_range — (safety_min, safety_max) counts.
    std::pair<int64_t, int64_t> getSafetyRange(
        const GcodeCommand* gcmd = nullptr) const
    {
        const double countsPerGram = loadCell_->getCountsPerGram();
        const int64_t zero = loadCell_->getReferenceTareCounts();
        const int64_t safetyCounts = static_cast<int64_t>(
            countsPerGram * getSafetyLimitGrams(gcmd));
        const int64_t safetyMin = zero - safetyCounts;
        const int64_t safetyMax = zero + safetyCounts;
        const auto [sensorMin, sensorMax] = sensor_->getRange();
        if (safetyMin <= sensorMin || safetyMax >= sensorMax)
            throw CommandError(
                "Load cell force_safety_limit exceeds sensor range!");
        return {safetyMin, safetyMax};
    }

    /// Upstream get_grams_per_count — 1/counts_per_gram.
    double getGramsPerCount() const
    {
        const double countsPerGram = loadCell_->getCountsPerGram();
        // The counts_per_gram could be so large that it becomes 0.0 when
        // sent to the mcu. Treat this as an error (upstream OverflowError).
        if (countsPerGram >= (1 << 29))
            throw std::overflow_error(
                "counts_per_gram value is too large to filter");
        return 1. / countsPerGram;
    }

private:
    Printer* printer_ = nullptr;
    LoadCell* loadCell_ = nullptr;
    LoadCellSensorIface* sensor_ = nullptr;
    LcParamHelper tareTimeParam_;
    LcParamHelper triggerForceParam_;
    LcParamHelper forceSafetyLimitParam_;
};

// -- LoadCellParameterHelper -------------------------------------------------

/// Upstream LoadCellParameterHelper — wraps ProbeParameterHelper and
/// remaps sample_retract_dist -> load_cell_retract_dist (the tap move
/// performs its own lift, so the generic multi-sample retract is 0).
class LoadCellParameterHelper final : public ProbeParameterHelper {
public:
    /// Upstream get_probe_params dict result.
    struct Params {
        ProbeParams base;
        double loadCellRetractDist = 0.;
    };

    explicit LoadCellParameterHelper(ConfigWrapper& config)
        : ProbeParameterHelper(config)
    {
    }

    Params getLcProbeParams(const GcodeCommand* gcmd = nullptr) const
    {
        Params r;
        r.base = ProbeParameterHelper::getProbeParams(gcmd);
        // Disable lift in calling code as it is done within tap process.
        r.loadCellRetractDist = r.base.sampleRetractDist;
        r.base.sampleRetractDist = 0.;
        return r;
    }

    /// IProbeInterface / GenericSampleAveraging view (retract already 0).
    ProbeParams getProbeParams(const GcodeCommand* gcmd) const override
    {
        return getLcProbeParams(gcmd).base;
    }
};

// -- LCBestFit ----------------------------------------------------------------

/**
 * @brief Upstream LCBestFit — piecewise least-squares fit of the ascent
 * (grams, z) data.  Port of _calc_least_squares + find_best_fit using
 * the local mathutil helpers.
 */
class LCBestFit {
public:
    struct FitResult {
        double zContact = 0.;
        int nBelow = 0;
        int nAbove = 0;
        double depressSlope = 0.;
    };

    explicit LCBestFit(Printer& printer) : printer_(&printer) {}

    FitResult findBestFit(
        const std::vector<std::pair<double, double>>& data)
    {
        // Change base of grams/z measurements to improve numerical
        // stability.
        const double baseZ =
            .5 * (data.front().second + data.back().second);
        const double baseGrams =
            .5 * (data.front().first + data.back().first);
        std::vector<std::pair<double, double>> samples;
        samples.reserve(data.size());
        for (const auto& d : data)
            samples.emplace_back(d.second - baseZ, d.first - baseGrams);

        // _run_fit closure.
        double minZ = samples.front().first;
        double bestZ = minZ;
        double maxZ = samples.back().first;
        double bestErr = std::numeric_limits<double>::max();
        LcMatrix bestCoeffs = {{0.}, {0.}};
        while (maxZ - minZ > 0.000050) {
            const double midZ = (minZ + maxZ) * .5;
            const double guessZ =
                bestZ < midZ ? (bestZ + maxZ) * .5
                             : (minZ + bestZ) * .5;
            auto [guessErr, guessCoeffs] =
                calcLeastSquares(samples, guessZ);
            if (guessErr < bestErr) {
                if (guessZ > bestZ)
                    minZ = bestZ;
                else
                    maxZ = bestZ;
                bestZ = guessZ;
                bestErr = guessErr;
                bestCoeffs = std::move(guessCoeffs);
            } else {
                if (guessZ > bestZ)
                    maxZ = guessZ;
                else
                    minZ = guessZ;
            }
        }
        const double estZ = bestZ;

        // Count samples below the estimated z_contact.  (Upstream sorts
        // by |z - est_z| but only uses len() — replicated.)
        int nBelow = 0;
        for (const auto& s : samples)
            if (s.first <= estZ)
                ++nBelow;
        const double depressSlope =
            bestCoeffs.size() > 1 && !bestCoeffs[1].empty()
                ? bestCoeffs[1][0]
                : 0.;
        FitResult r;
        r.zContact = baseZ + estZ;
        r.nBelow = nBelow;
        r.nAbove = static_cast<int>(samples.size()) - nBelow;
        r.depressSlope = depressSlope;
        return r;
    }

private:
    /// Upstream _calc_least_squares — returns (rel_err, coeffs).
    std::pair<double, LcMatrix> calcLeastSquares(
        const std::vector<std::pair<double, double>>& samples,
        double estZContact)
    {
        const size_t lenSamples = samples.size();
        LcMatrix eqs(lenSamples, std::vector<double>(2, 0.));
        LcMatrix ans(lenSamples, std::vector<double>(1, 0.));
        for (size_t i = 0; i < lenSamples; ++i) {
            const double stepZ = samples[i].first;
            const double sensorGrams = samples[i].second;
            if (stepZ <= estZContact) {
                // 1*c0 + (z-ezc)*c1 = grams
                eqs[i][0] = 1.;
                eqs[i][1] = stepZ - estZContact;
            } else {
                // 1*c0 = grams
                eqs[i][0] = 1.;
                eqs[i][1] = 0.;
            }
            ans[i][0] = sensorGrams;
        }
        const LcMatrix eqst = lcMatTransp(eqs);
        auto eqstEqs = lcMatMatMul(eqst, eqs);
        auto eqstAns = lcMatMatMul(eqst, ans);
        if (!eqstEqs || !eqstAns)
            return {std::numeric_limits<double>::max(),
                    {{0.}, {0.}}};
        auto coeffs = lcGaussianSolve(*eqstEqs, *eqstAns);
        if (!coeffs)
            return {std::numeric_limits<double>::max(),
                    {{0.}, {0.}}};
        // rel_err = -sum(c[0]*a[0] for c, a in zip(coeffs, eqst_ans))
        double relErr = 0.;
        const size_t n = std::min(coeffs->size(), eqstAns->size());
        for (size_t i = 0; i < n; ++i) {
            const auto& c = (*coeffs)[i];
            const auto& a = (*eqstAns)[i];
            if (!c.empty() && !a.empty())
                relErr -= c[0] * a[0];
        }
        return {relErr, *coeffs};
    }

    Printer* printer_ = nullptr;
};

// -- LoadCellProbingMove ------------------------------------------------------

/// Result of probing_move — epos plus the still-collecting sample
/// collector (upstream returns the (epos, collector) tuple).
struct LcProbeMoveResult {
    Coord epos;
    LcCollectorPtr collector;
};

/// Upstream LoadCellProbingMove.
class LcProbingMove {
public:
    LcProbingMove(ConfigWrapper& config, LoadCell& loadCell,
                  McuTriggerAnalog& mcuTriggerAnalog,
                  LoadCellParameterHelper& paramHelper,
                  LcTareFilterHelper& tareFilterHelper,
                  LcProbeConfigHelper& configHelper)
        : printer_(config.getPrinter()), loadCell_(&loadCell),
          mcuTriggerAnalog_(&mcuTriggerAnalog),
          paramHelper_(&paramHelper), tareFilterHelper_(&tareFilterHelper),
          configHelper_(&configHelper),
          mcu_(mcuTriggerAnalog.getMcu()),
          zMinPosition_(advLookupMinimumZ(config)),
          zSteppers_(config,
                     [d = mcuTriggerAnalog.getDispatch()](
                         TriggerStepper* s) { d->addStepper(s); })
    {
    }

    /// Upstream _start_collector.
    LcCollectorPtr startCollector()
    {
        ToolHead* toolhead = advLookupToolHead(*printer_);
        // homing uses the toolhead last move time which gets special
        // handling to significantly buffer print_time if the move queue
        // has drained.
        const double printTime = toolhead->getLastMoveTime();
        auto collector = std::make_shared<LoadCellSampleCollector>(
            loadCell_->getCollector());
        collector->startCollecting(printTime);
        return collector;
    }

    /// Upstream _pause_and_tare.
    Task<void> pauseAndTare(GcodeCommand& gcmd)
    {
        auto collector = startCollector();
        const int numSamples =
            configHelper_->getTareSamples(&gcmd);
        auto result = co_await collector->collectMin(numSamples);
        const auto tareSamples =
            lcCheckSensorErrors(result);
        // np.average(samples[:, 2]) — column 2 is the scaled counts.
        double tareCounts = 0.;
        for (const auto& row : tareSamples)
            tareCounts += row.size() > 2 ? row[2] : 0.;
        tareCounts /= static_cast<double>(tareSamples.size());
        // update sos_filter with any gcode parameter changes
        tareFilterHelper_->updateFromCommand(gcmd);
        // update the load cell so it reflects the new tare value
        loadCell_->tare(static_cast<int64_t>(tareCounts));
        // update raw range
        const auto [safetyMin, safetyMax] =
            configHelper_->getSafetyRange(&gcmd);
        mcuTriggerAnalog_->setRawRange(
            static_cast<int32_t>(safetyMin),
            static_cast<int32_t>(safetyMax));
        // update internal tare value
        const double gpc = configHelper_->getGramsPerCount() *
                           kLcFracGramsConv;
        TaMcuSosFilter* sosFilter = mcuTriggerAnalog_->getSosFilter();
        sosFilter->setOffsetScale(static_cast<int>(-tareCounts), gpc);
        // update trigger
        const double triggerVal =
            configHelper_->getTriggerForceGrams(&gcmd);
        const int32_t triggerFracGrams = static_cast<int32_t>(
            triggerVal * kLcFracGramsConv);
        mcuTriggerAnalog_->setTrigger("abs_ge", triggerFracGrams);
        co_return;
    }

    /// Upstream probing_move — probe towards z_min until the
    /// trigger_analog on the MCU triggers.
    Task<LcProbeMoveResult> probingMove(GcodeCommand& gcmd)
    {
        // do not permit probing if the load cell is not calibrated
        if (!loadCell_->isCalibrated())
            throw CommandError("Load Cell not calibrated");
        // tare the sensor just before probing
        co_await pauseAndTare(gcmd);
        ToolHead* toolhead = advLookupToolHead(*printer_);
        Coord pos = toolhead->getPosition();
        if (pos.size() > 2)
            pos[2] = zMinPosition_;
        const auto params = paramHelper_->getLcProbeParams(&gcmd);
        const double speed = params.base.probeSpeed;
        PrinterHoming* phoming = advLookupHoming(*printer_);
        // start collector after tare samples are consumed
        auto collector = startCollector();
        // do homing move
        Coord epos = co_await phoming->probingMove(
            *mcuTriggerAnalog_, pos, speed);
        co_return LcProbeMoveResult{std::move(epos),
                                    std::move(collector)};
    }

    /// Upstream probing_test — wait for the MCU to trigger with no
    /// movement.
    Task<double> probingTest(GcodeCommand& gcmd, double timeout)
    {
        co_await pauseAndTare(gcmd);
        ToolHead* toolhead = advLookupToolHead(*printer_);
        const double printTime = toolhead->getLastMoveTime();
        auto triggerCompletion = mcuTriggerAnalog_->homeStart(
            printTime, 0., 0, 0.);
        const double result =
            co_await mcuTriggerAnalog_->homeWait(printTime + timeout);
        (void)triggerCompletion;
        co_return result;
    }

    /// Upstream get_status.
    StatusMap getStatus(double /*eventtime*/) const
    {
        StatusMap out;
        out.items["tare_counts"] = statusInt(tareCounts_);
        out.items["last_trigger_time"] = statusDouble(
            mcuTriggerAnalog_->getLastTriggerTime());
        return out;
    }

    // Accessors used by TappingMove (upstream reaches through
    // _load_cell_probing_move._param_helper / ._mcu).
    LoadCellParameterHelper& paramHelperForTap() const
    {
        return *paramHelper_;
    }
    Mcu& mcu() const { return *mcu_; }

private:
    Printer* printer_ = nullptr;
    LoadCell* loadCell_ = nullptr;
    McuTriggerAnalog* mcuTriggerAnalog_ = nullptr;
    LoadCellParameterHelper* paramHelper_ = nullptr;
    LcTareFilterHelper* tareFilterHelper_ = nullptr;
    LcProbeConfigHelper* configHelper_ = nullptr;
    Mcu* mcu_ = nullptr;
    double zMinPosition_ = 0.;
    int64_t tareCounts_ = 0; // upstream never updates this
    LookupZSteppers zSteppers_;
};

// -- TappingMove ----------------------------------------------------------------

/// Upstream TappingMove.
class LcTappingMove {
public:
    LcTappingMove(ConfigWrapper& config, LcProbingMove& probingMove,
                  LcProbeConfigHelper& configHelper)
        : printer_(config.getPrinter()), probingMove_(&probingMove),
          configHelper_(&configHelper), bestFit_(*config.getPrinter()),
          clients_(*printer_)
    {
        // Upstream: self._clients.add_mux_endpoint(
        //   "load_cell_probe/dump_taps", "load_cell_probe", name, header)
        // with name = config.get_name() and header {"probe_tap_event"}.
        StatusList header;
        header.items.push_back(statusString("probe_tap_event"));
        StatusMap apiResp;
        apiResp.items["header"] = statusArray(std::move(header));
        clients_.addMuxEndpoint("load_cell_probe/dump_taps",
                                "load_cell_probe", config.getName(),
                                std::move(apiResp));
    }

    /// Upstream run_tap.
    Task<Coord> runTap(GcodeCommand& gcmd)
    {
        // do the descending move
        auto moveResult = co_await probingMove_->probingMove(gcmd);
        Coord epos = std::move(moveResult.epos);
        auto collector = std::move(moveResult.collector);
        // collect samples from the tap
        ToolHead* toolhead = advLookupToolHead(*printer_);
        // Homing workaround
        PrinterHoming* phoming = advLookupHoming(*printer_);
        if (PrinterHoming::checkProbeFirstHome(gcmd)) {
            Coord curpos = toolhead->getPosition();
            if (curpos.size() > 2 && epos.size() > 2)
                curpos[2] -= epos[2];
            toolhead->setPosition(curpos);
        }

        // Lift the toolhead while collecting the samples we will use
        // for the fit. The ascent data shall cover both the contact
        // region (force still applied) and free-air region (no force =
        // tare).
        const double ascentStartTime = toolhead->getLastMoveTime();

        // load_cell_retract_dist is mapped to sample_retract_dist in
        // LoadCellParameterHelper
        const auto params =
            probingMove_->paramHelperForTap().getLcProbeParams(&gcmd);
        const double liftDist = params.loadCellRetractDist;
        Coord liftPos = toolhead->getPosition();
        if (liftPos.size() > 2)
            liftPos[2] += liftDist;
        toolhead->manualMove(advToMoveCoord(liftPos),
                             params.base.liftSpeed);

        // Collect samples until the end of the ascent
        const double moveEnd = toolhead->getLastMoveTime();
        auto result = co_await collector->collectUntil(moveEnd);
        const auto samples = lcCheckSensorErrors(result);

        // Perform fit on the ascent data
        const double correctedZ = analyzeAscent(
            gcmd, samples, ascentStartTime, *toolhead,
            epos.size() > 2 ? epos[2] : 0.);
        // Replace the probe result with the fitted Z position
        if (epos.size() > 2)
            epos[2] = correctedZ;

        // Analyze the tap data
        LcTapAnalysis ppa(samples);
        // broadcast tap event data to registered webhooks clients:
        StatusMap msg;
        msg.items["tap"] = statusObject(ppa.toDict());
        clients_.send(msg);

        isLastResultValid_ = true;
        lastResult_ = epos.size() > 2 ? epos[2] : 0.;
        co_return epos;
    }

    /// Upstream get_status.
    StatusMap getStatus(double /*eventtime*/) const
    {
        StatusMap out;
        out.items["last_z_result"] =
            isLastResultValid_
                ? statusDouble(lastResult_)
                : statusNull();
        out.items["is_last_tap_valid"] = statusBool(isLastResultValid_);
        return out;
    }

private:
    /// Upstream _analyze_ascent.
    double analyzeAscent(GcodeCommand& gcmd,
                         const std::vector<std::vector<double>>& allSamples,
                         double ascentStartTime, ToolHead& toolhead,
                         double rawZ)
    {
        // Collect samples actually belonging to the ascent. We use a
        // limited time window to minimise the influence of baseline
        // wandering.
        std::vector<std::pair<double, double>> data;
        for (const auto& s : allSamples) {
            if (s.size() > 1 && s[0] >= ascentStartTime &&
                s[0] <= ascentStartTime + kLcAscentDataWindow)
                data.emplace_back(s[1], lcLookupZPos(toolhead, s[0]));
        }

        if (probingMove_->mcu().isFileoutput()) {
            // In debugging mode: inject dummy data
            data = {{0.0, 0.0}, {10.0, 0.1}, {20.0, 0.2}, {25.0, 0.3},
                    {25.0, 0.4}, {25.0, 0.5}};
        }

        // Check that we have enough samples early to avoid exceptions
        if (data.size() < 2 * kLcFitMinPoints)
            throw CommandError(std::format(
                "Insufficient ascent samples ({} total, need >= {} "
                "each) for piecewise fit",
                data.size(), 2 * kLcFitMinPoints));

        // Perform the actual fit
        const auto fit = bestFit_.findBestFit(data);
        const double zContact = fit.zContact;
        const int belowCount = fit.nBelow;
        const int aboveCount = fit.nAbove;
        const double depressSlope = fit.depressSlope;

        // We require at least 3 samples on each side of the split point
        // to ensure a good fit and precise tare compensation.
        if (belowCount < kLcFitMinPoints ||
            aboveCount < kLcFitMinPoints)
            throw CommandError(std::format(
                "Insufficient ascent samples ({} below, {} above, need"
                " >= {} each) for piecewise fit",
                belowCount, aboveCount, kLcFitMinPoints));

        if (probingMove_->mcu().isFileoutput()) {
            // In debugging mode: check fit result
            if (std::abs(zContact - 0.25) > 0.01)
                throw CommandError(
                    "Load cell probe fit result incorrect");
        }
        (void)gcmd;
        (void)rawZ;
        return zContact;
    }

    Printer* printer_ = nullptr;
    LcProbingMove* probingMove_ = nullptr;
    LcProbeConfigHelper* configHelper_ = nullptr;
    double lastResult_ = 0.;
    bool isLastResultValid_ = false;
    LcClientHelper clients_;
    LCBestFit bestFit_;
};

// -- TapSession -----------------------------------------------------------------

/// Upstream TapSession — IProbeHwSession that implements Tap logic.
class LcTapSession final : public IProbeHwSession {
public:
    LcTapSession(ConfigWrapper& config, LcTappingMove& tappingMove,
                 ProbeOffsetsHelper& probeOffsets,
                 LoadCellParameterHelper& paramHelper)
        : printer_(config.getPrinter()), tappingMove_(&tappingMove),
          probeOffsets_(&probeOffsets), paramHelper_(&paramHelper)
    {
    }

    IProbeHwSession& startProbeSession(GcodeCommand&) override
    {
        return *this;
    }

    Task<void> runProbe(std::shared_ptr<GcodeCommand> gcmd) override
    {
        const Coord epos = co_await tappingMove_->runTap(*gcmd);
        const auto& offsets = probeOffsets_->getOffsets();
        results_.push_back(createProbeResult(epos, offsets));
        co_return;
    }

    std::vector<ProbeResult> pullProbedResults() override
    {
        auto res = std::move(results_);
        results_.clear();
        return res;
    }

    Task<void> endProbeSession() override
    {
        results_.clear();
        co_return;
    }

private:
    Printer* printer_ = nullptr;
    LcTappingMove* tappingMove_ = nullptr;
    ProbeOffsetsHelper* probeOffsets_ = nullptr;
    LoadCellParameterHelper* paramHelper_ = nullptr;
    std::vector<ProbeResult> results_;
};

// -- LoadCellProbeCommands -------------------------------------------------------

/// Upstream LoadCellProbeCommands.
class LcProbeCommands {
public:
    LcProbeCommands(ConfigWrapper& config, LcProbingMove& probingMove)
        : printer_(config.getPrinter()), probingMove_(&probingMove)
    {
        gcode_ = advLookupGcode(*printer_);
        if (!gcode_)
            throw ConfigError("gcode object not available");
        gcode_->registerCommand(
            "LOAD_CELL_TEST_TAP",
            [this](GcodeCommand& gcmd) {
                auto durable = advDurableGcmd(*gcode_, gcmd);
                lcDispatch(*gcode_, *printer_, gcmd.command(),
                           cmdLoadCellTestTap(durable));
            },
            "Tap the load cell probe to verify operation");
    }

private:
    Task<void> cmdLoadCellTestTap(std::shared_ptr<GcodeCommand> gcmd)
    {
        const int taps =
            static_cast<int>(gcmd->getInt("TAPS", 3, 1, 10));
        const double timeout =
            gcmd->getFloat("TIMEOUT", 30., 1., 120.);
        gcmd->responder()->respondInfo(std::format(
            "Tap the load cell {} times:", taps));
        for (int i = 0; i < taps; ++i) {
            const double result =
                co_await probingMove_->probingTest(*gcmd, timeout);
            if (result == 0.)
                // notify of error, likely due to timeout
                throw CommandError("Test timeout out");
            gcmd->responder()->respondInfo("Tap Detected!");
            // give the user some time for their finger to move away
            co_await reactorSleep(printer_->reactor(), 0.2);
        }
        gcmd->responder()->respondInfo(std::format(
            "Test complete, {} taps detected", taps));
        co_return;
    }

    Printer* printer_ = nullptr;
    LcProbingMove* probingMove_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
};

// -- ITaSensor adapter ---------------------------------------------------------

/// Adapts LoadCellSensorIface to the ITaSensor duck type
/// MCU_trigger_analog consumes.
class LcTaSensorAdapter final : public ITaSensor {
public:
    explicit LcTaSensorAdapter(LoadCellSensorIface& s) : s_(&s) {}
    Mcu* getMcu() override { return s_->getMcu(); }
    void setupTriggerAnalog(int oid) override {
        s_->setupTriggerAnalog(oid);
    }
    double getSamplesPerSecond() override {
        return s_->getSamplesPerSecond();
    }
    std::string lookupSensorError(int code) override {
        return s_->lookupSensorError(code);
    }

private:
    LoadCellSensorIface* s_;
};

} // namespace

// ---------------------------------------------------------------------------
// LoadCellPrinterProbe (upstream LoadCellPrinterProbe / load_config)
// ---------------------------------------------------------------------------

class LoadCellPrinterProbe final
    : public PrinterObject, public IProbeInterface,
      public std::enable_shared_from_this<LoadCellPrinterProbe> {
public:
    explicit LoadCellPrinterProbe(ConfigWrapper& config)
        : PrinterObject(config.getPrinter()), printer_(config.getPrinter())
    {
        // Sensor types supported by load_cell_probe: upstream merges
        // hx71x.HX71X_SENSOR_TYPES + ads1220.ADS1220_SENSOR_TYPE +
        // cs1237.CS1237_SENSOR_TYPE + ads131m0x.ADS131M0X_SENSOR_TYPES.
        // getChoice reproduces upstream getchoice validation/errors;
        // makeLoadCellSensor performs the actual construction.
        static const std::vector<std::pair<std::string, int>>
            kSensorKinds = {
                {"hx711", 0}, {"hx717", 1}, {"cs1237", 2},
                {"ads1220", 3}, {"ads131m02", 4}, {"ads131m04", 5}};
        (void)config.getChoice<std::string, int>("sensor_type",
                                                 kSensorKinds);
        sensor_ = makeLoadCellSensor(config);
        loadCell_ = std::make_shared<LoadCell>(config, sensor_);
        // Read all user configuration and build modules
        configHelper_ =
            std::make_unique<LcProbeConfigHelper>(config, *loadCell_);
        mcu_ = loadCell_->getSensor()->getMcu();
        taSensor_ = std::make_unique<LcTaSensorAdapter>(
            *loadCell_->getSensor());
        mcuTriggerAnalog_ = std::make_unique<McuTriggerAnalog>(*taSensor_);
        const uint32_t cmdQueue =
            mcuTriggerAnalog_->getDispatch()->getCommandQueue();
        auto sosFilter =
            std::make_unique<TaMcuSosFilter>(*mcu_, cmdQueue, 4);
        mcuTriggerAnalog_->setupSosFilter(std::move(sosFilter));
        tareFilterHelper_ = std::make_unique<LcTareFilterHelper>(
            config, *loadCell_->getSensor(),
            *mcuTriggerAnalog_->getSosFilter());
        // Probe Interface
        paramHelper_ = std::make_unique<LoadCellParameterHelper>(config);
        cmdHelper_ = std::make_unique<GenericProbeCommandHelper>(
            config, this, std::function<Task<int>(double)>{}, true);
        probeOffsets_ = std::make_unique<ProbeOffsetsHelper>(config);
        probingMove_ = std::make_unique<LcProbingMove>(
            config, *loadCell_, *mcuTriggerAnalog_, *paramHelper_,
            *tareFilterHelper_, *configHelper_);
        tappingMove_ = std::make_unique<LcTappingMove>(
            config, *probingMove_, *configHelper_);
        tapSession_ = std::make_unique<LcTapSession>(
            config, *tappingMove_, *probeOffsets_, *paramHelper_);
        probeSession_ = std::make_unique<GenericSampleAveraging>(
            *printer_, *paramHelper_,
            [this](GcodeCommand& gcmd) -> IProbeHwSession& {
                return tapSession_->startProbeSession(gcmd);
            });
        // printer integration
        probeCommands_ =
            std::make_unique<LcProbeCommands>(config, *probingMove_);
        virtualEndstop_ = advRegisterVirtualEndstop(
            config, probeOffsets_->getOffsets()[2],
            std::function<Task<int>(double)>{});
    }

    /// Upstream load_config's add_object('probe', self) — called by the
    /// module factory once the shared_ptr exists.
    void registerProbeAlias()
    {
        printer_->addObject("probe", shared_from_this());
    }

    bool hasGetStatus() const override { return true; }

    StatusMap getStatus(double eventtime) override
    {
        StatusMap status = cmdHelper_->getStatus(eventtime);
        mergeStatus(status, loadCell_->getStatus(eventtime));
        mergeStatus(status, tappingMove_->getStatus(eventtime));
        return status;
    }

    // -- IProbeInterface ---------------------------------------------------
    ProbeParams getProbeParams(const GcodeCommand* gcmd) const override
    {
        return paramHelper_->getProbeParams(gcmd);
    }
    std::array<double, 3> getOffsets(
        const GcodeCommand* gcmd) const override
    {
        (void)gcmd;
        return probeOffsets_->getOffsets();
    }
    IProbeHwSession& startProbeSession(GcodeCommand& gcmd) override
    {
        return probeSession_->startProbeSession(gcmd);
    }

private:
    static void mergeStatus(StatusMap& dst, StatusMap&& src)
    {
        for (auto& [k, v] : src.items)
            dst.items[k] = std::move(v);
    }

    Printer* printer_ = nullptr;
    std::shared_ptr<LoadCellSensorIface> sensor_;
    std::shared_ptr<LoadCell> loadCell_;
    std::unique_ptr<LcTaSensorAdapter> taSensor_;
    Mcu* mcu_ = nullptr;
    std::unique_ptr<McuTriggerAnalog> mcuTriggerAnalog_;
    std::unique_ptr<LcTareFilterHelper> tareFilterHelper_;
    std::unique_ptr<LoadCellParameterHelper> paramHelper_;
    std::unique_ptr<GenericProbeCommandHelper> cmdHelper_;
    std::unique_ptr<ProbeOffsetsHelper> probeOffsets_;
    std::unique_ptr<LcProbeConfigHelper> configHelper_;
    std::unique_ptr<LcProbingMove> probingMove_;
    std::unique_ptr<LcTappingMove> tappingMove_;
    std::unique_ptr<LcTapSession> tapSession_;
    std::unique_ptr<GenericSampleAveraging> probeSession_;
    std::unique_ptr<LcProbeCommands> probeCommands_;
    std::shared_ptr<ProbeVirtualEndstop> virtualEndstop_;
};

namespace {

std::shared_ptr<PrinterObject> loadCellProbeFactory(
    ConfigWrapper& config)
{
    auto probe = std::make_shared<LoadCellPrinterProbe>(config);
    // Upstream add_object('probe', self) inside __init__.
    probe->registerProbeAlias();
    return probe;
}

} // namespace

void registerLoadCellModules(ModuleRegistry& registry)
{
    // Upstream load_cell.py defines both load_config ('load_cell') and
    // load_config_prefix ('load_cell <name>').
    registry.registerModule("load_cell", ModuleKind::Support,
                            loadCellFactory, loadCellFactory);
    // Upstream load_cell_probe.py — load_config only.
    registry.registerModule(
        "load_cell_probe", ModuleKind::Singleton, loadCellProbeFactory);
}

} // namespace tether::klipper::host
