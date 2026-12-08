// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file CS1237Sensor.cpp
 * @brief KLIPPY-068 — host port of klippy/extras/cs1237.py
 *        (pinned Klipper commit ce7002bedf37e938bb483572949f3703ac6476cb).
 */

#include "tether/klipper/host/CS1237Sensor.hpp"

#include <cmath>
#include <cstring>
#include <format>
#include <set>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuSerial.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/protocol/DataDictionary.hpp"

namespace tether::klipper::host {

namespace {

/// config.get_name().split()[-1].
std::string lastWord(const std::string& section)
{
    const size_t pos = section.find_last_of(" \t");
    return pos == std::string::npos ? section
                                    : section.substr(pos + 1);
}

/// upstream struct.unpack('<i') — little-endian signed 32-bit.
std::vector<int64_t> unpackLeI32(const uint8_t* data)
{
    int32_t v;
    std::memcpy(&v, data, sizeof(v));
    return {static_cast<int64_t>(v)};
}

/// upstream round(x, n) — std::round (half away from zero).
double pyRound(double v, int digits)
{
    const double scale = std::pow(10.0, digits);
    return std::round(v * scale) / scale;
}

/// Upstream mcu.get_enumerations() — {enum_name: {key: value}} with
/// range-enum expansion (msgproto.fill_enumerations).
std::map<std::string, int64_t> mcuEnumerations(Mcu& mcu,
                                             const std::string& name)
{
    std::map<std::string, int64_t> out;
    for (const auto& e : mcu.serial().enumerations()) {
        if (e.name != name)
            continue;
        for (const auto& entry : e.entries) {
            if (entry.count <= 1) {
                out[entry.key] = static_cast<int64_t>(entry.start);
                continue;
            }
            // Range enum: strip trailing digits of key for the root.
            std::string key = entry.key;
            size_t rootLen = key.size();
            while (rootLen > 0 &&
                   std::isdigit(static_cast<unsigned char>(
                       key[rootLen - 1])))
                --rootLen;
            const std::string root = key.substr(0, rootLen);
            int64_t startEnum = 0;
            if (rootLen != key.size()) {
                auto it = out.find(root);
                if (it != out.end())
                    startEnum = it->second;
            }
            out[key] = startEnum + entry.start;
        }
    }
    return out;
}

/// getchoice over {string key -> int} with a string default.
int getStrChoice(ConfigWrapper& config, const std::string& option,
                 const std::vector<std::pair<std::string, int>>& choices,
                 const std::string& fallbackKey)
{
    auto v = config.getChoiceOr<std::string, int>(
        option, choices, std::optional<std::string>(fallbackKey));
    return v.value_or(choices.front().second);
}

/// upstream %d / %u format argument for command send().
protocol::ParamValue pi(int64_t v)
{
    protocol::ParamValue pv;
    pv.integer = static_cast<int32_t>(v);
    pv.isInteger = true;
    return pv;
}

} // namespace

// ---------------------------------------------------------------------------
// CS1237Sensor
// ---------------------------------------------------------------------------

CS1237Sensor::CS1237Sensor(ConfigWrapper& config)
    : printer_(config.getPrinter())
    , name_(lastWord(config.getName()))
    , batchBulk_(*printer_,
                 [this](double et) { return processBatch(et); },
                 [this] { return startMeasurements(); },
                 [this] { return finishMeasurements(); },
                 kCs1237UpdateInterval)
{
    // Upstream rate_options / gain_options.
    static const std::vector<std::pair<std::string, int>> kRateCodes = {
        {"10", 0}, {"40", 1}, {"640", 2}, {"1280", 3}};
    static const std::vector<std::pair<std::string, int>> kGainCodes = {
        {"1", 0}, {"2", 1}, {"64", 2}, {"128", 3}};

    // Upstream sps uses {key: int(key)} — the numeric sample rate.
    static const std::vector<std::pair<std::string, int>> kSpsValues = {
        {"10", 10}, {"40", 40}, {"640", 640}, {"1280", 1280}};
    sps_ = getStrChoice(config, "sample_rate", kSpsValues, "640");
    const int rate =
        getStrChoice(config, "sample_rate", kRateCodes, "640");
    const int gain = getStrChoice(config, "gain", kGainCodes, "128");
    referenceOutput_ =
        config.getBoolOr("reference_output", true).value_or(true);
    const int refOff = referenceOutput_ ? 0 : 1;
    chipConfig_ = (refOff << 6) | (rate << 4) | (gain << 2);

    // Pin resolution — dout/sclk must be on the same MCU.
    // Upstream printer.lookup_object('pins').
    PrinterPins* ppins = nullptr;
    if (printer_) {
        auto pobj = printer_->lookupObject("pins", nullptr);
        ppins = dynamic_cast<PrinterPins*>(pobj.get());
    }
    if (!ppins)
        throw ConfigError("pins object not available");

    const std::string doutPinName = config.get("dout_pin");
    const std::string sclkPinName = config.get("sclk_pin");
    PinParams doutParams = ppins->lookupPin(doutPinName);
    PinParams sclkParams = ppins->lookupPin(sclkPinName);
    mcu_ = dynamic_cast<Mcu*>(doutParams.chip);
    if (!mcu_)
        throw ConfigError(
            "CS1237 config error: dout_pin did not produce an mcu");
    if (dynamic_cast<Mcu*>(sclkParams.chip) != mcu_)
        throw ConfigError("CS1237 config error: All pins must be "
                          "connected to the same MCU");
    doutPin_ = doutParams.pin;
    sclkPin_ = sclkParams.pin;
    oid_ = mcu_->createOid();

    const double chipSmooth = sps_ * kCs1237UpdateInterval * 2.;
    ffreader_ = std::make_unique<FixedFreqReader>(
        *mcu_, chipSmooth, kCs1237BytesPerSample, unpackLeI32);

    mcu_->addConfigCmd(std::format(
        "config_cs1237 oid={} config={} dout_pin={} sclk_pin={}", oid_,
        chipConfig_, doutPin_, sclkPin_));
    mcu_->addConfigCmd(std::format("query_cs1237 oid={} rest_ticks=0",
                                   oid_),
                       false, true);
    mcu_->registerConfigCallback([this] { buildConfig(); });
}

void CS1237Sensor::setupTriggerAnalog(int triggerAnalogOid)
{
    mcu_->addConfigCmd(
        std::format("cs1237_attach_trigger_analog oid={} "
                    "trigger_analog_oid={}",
                    oid_, triggerAnalogOid),
        true);
}

void CS1237Sensor::buildConfig()
{
    const auto cmdQueue = mcu_->allocCommandQueue();
    queryCmd_ = mcu_->lookupCommand("query_cs1237 oid=%c rest_ticks=%u",
                                    cmdQueue);
    ffreader_->setupQueryCommand("query_cs1237_status oid=%c", oid_,
                                 cmdQueue);
    // Upstream: errors = get_enumerations().get("cs1237_error:", {})
    // then reversed {value: key}.
    sensorErrors_.clear();
    for (const auto& [key, value] : mcuEnumerations(*mcu_,
                                                   "cs1237_error:"))
        sensorErrors_[value] = key;
}

StatusMap CS1237Sensor::getStatus(double /*eventtime*/)
{
    StatusMap res;
    res.items["errors"] = statusInt(lastErrorCount_);
    res.items["overflows"] = statusInt(ffreader_->getLastOverflows());
    res.items["sample_rate"] = statusInt(sps_);
    return res;
}

std::string CS1237Sensor::lookupSensorError(int errorCode)
{
    auto it = sensorErrors_.find(errorCode);
    if (it == sensorErrors_.end())
        return "Unknown CS1237 error";
    return it->second;
}

Task<void> CS1237Sensor::startMeasurements()
{
    const int64_t restTicks = mcu_->secondsToClock(1. / (10. * sps_));
    if (queryCmd_)
        queryCmd_->send({pi(oid_), pi(restTicks)});
    if (printer_) {
        printer_->log(std::format(
            "CS1237 starting '%s' measurements at %d SPS", name_, sps_));
    }
    co_await ffreader_->noteStart();
    co_return;
}

Task<void> CS1237Sensor::finishMeasurements()
{
    if (printer_ && printer_->isShutdown())
        co_return;
    if (queryCmd_)
        queryCmd_->sendWaitAck({pi(oid_), pi(0)});
    ffreader_->noteEnd();
    if (printer_) {
        printer_->log(
            std::format("CS1237 finished '%s' measurements", name_));
    }
    co_return;
}

void CS1237Sensor::convertSamples(std::vector<BulkSample>& samples,
                                  StatusList& out)
{
    const double adcFactor = 1. / (1 << 23);
    size_t count = 0;
    for (auto& s : samples) {
        const int64_t value = s.values.empty() ? 0 : s.values.front();
        const int topByte = static_cast<int>((value >> 24) & 0xFF);
        if (topByte != 0x00 && topByte != 0xFF) {
            ++lastErrorCount_;
            continue;
        }
        StatusList entry;
        entry.items.push_back(statusDouble(pyRound(s.time, 6)));
        entry.items.push_back(statusInt(value));
        entry.items.push_back(statusDouble(pyRound(value * adcFactor, 9)));
        out.items.push_back(statusArray(std::move(entry)));
        ++count;
    }
    (void)count;
}

Task<StatusMap> CS1237Sensor::processBatch(double eventtime)
{
    auto samples = co_await ffreader_->pullSamples();
    StatusList data;
    convertSamples(samples, data);
    StatusMap res;
    res.items["data"] = statusArray(std::move(data));
    res.items["errors"] = statusInt(lastErrorCount_);
    res.items["overflows"] = statusInt(ffreader_->getLastOverflows());
    (void)eventtime;
    co_return res;
}

std::shared_ptr<CS1237Sensor> cs1237Create(ConfigWrapper& config)
{
    return std::make_shared<CS1237Sensor>(config);
}

} // namespace tether::klipper::host
