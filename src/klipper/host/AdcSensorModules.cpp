// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file AdcSensorModules.cpp
 * @brief KLIPPY-063 — host port of klippy/extras/{adc_scaled,ads1220,
 *        ads131m0x,ads1x1x}.py (pinned Klipper commit ce7002b).
 */

#include "tether/klipper/host/AdcSensorModules.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <format>
#include <map>
#include <set>
#include <sstream>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuSerial.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/TemperatureModules.hpp"

namespace tether::klipper::host {

namespace {

/// Coroutine sleep until an absolute reactor monotonic time
/// (same pattern as Heaters.cpp's file-local helper).
Task<void> sleepUntil(Reactor& reactor, double wakeTime)
{
    Completion<void> done(reactor);
    reactor.registerTimer(
        [done](double) -> double {
            done.complete();
            return Reactor::NEVER;
        },
        wakeTime);
    co_await done;
}

/// Upstream config.get_name().split()[1] (adc_scaled) — the second
/// whitespace-separated token only.
std::string secondWord(const std::string& section)
{
    std::istringstream iss(section);
    std::string word;
    iss >> word; // module name
    std::string second;
    iss >> second;
    return second;
}

/// Upstream config.get_name().split()[-1].
std::string lastWord(const std::string& section)
{
    std::istringstream iss(section);
    std::string word, last;
    while (iss >> word)
        last = word;
    return last;
}

PrinterPins* lookupPins(Printer* printer)
{
    if (!printer)
        return nullptr;
    auto obj = printer->lookupObject("pins", nullptr);
    return dynamic_cast<PrinterPins*>(obj.get());
}

/// Extract raw bytes from a %*s response field.
std::string paramBytes(const ResponseParams& params,
                       const std::string& name)
{
    auto it = params.items.find(name);
    if (it == params.items.end())
        return {};
    if (const auto* v = std::get_if<std::string>(&it->second.data))
        return *v;
    return {};
}

protocol::ParamValue pi(int64_t v)
{
    protocol::ParamValue pv;
    pv.integer = static_cast<int32_t>(v);
    pv.isInteger = true;
    return pv;
}

/// upstream struct.unpack('<i') — little-endian signed 32-bit.
std::vector<int64_t> unpackLeI32(const uint8_t* data)
{
    int32_t v;
    std::memcpy(&v, data, sizeof(v));
    return {static_cast<int64_t>(v)};
}

/// upstream round(x, n) — python banker's rounding is not replicated;
/// std::round (half away from zero) is used (deviation: sub-ulp only
/// for exact .5 cases).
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
            while (rootLen > 0 && std::isdigit(
                       static_cast<unsigned char>(key[rootLen - 1])))
                --rootLen;
            const std::string root = key.substr(0, rootLen);
            int64_t startEnum = 0;
            if (rootLen != key.size())
                startEnum = std::stoll(key.substr(rootLen));
            for (uint32_t i = 0; i < entry.count; ++i)
                out[root + std::to_string(startEnum + i)] =
                    static_cast<int64_t>(entry.start) + i;
        }
        break;
    }
    return out;
}

/// getchoice equivalent for int-keyed choice lists (upstream
/// `config.getchoice(opt, list(MAP.keys()), default)`): the returned
/// value is the selected key itself.
int getIntChoice(ConfigWrapper& config, const std::string& option,
                 const std::map<int, int>& choices, int fallback)
{
    const int64_t raw =
        config.getIntOr(option, fallback).value_or(fallback);
    if (!choices.count(static_cast<int>(raw)))
        throw ConfigError("Choice '" + std::to_string(raw) +
                          "' for option '" + option + "' in section '" +
                          config.getName() + "' is not a valid choice");
    return static_cast<int>(raw);
}

/// getchoice with string keys returning the mapped value.
template<typename V>
V getStrChoice(ConfigWrapper& config, const std::string& option,
               const std::map<std::string, V>& choices,
               const std::string& fallback)
{
    std::vector<std::pair<std::string, V>> vec(choices.begin(),
                                             choices.end());
    return *config.getChoiceOr<std::string, V>(option, vec, fallback);
}

} // namespace

// ---------------------------------------------------------------------------
// adc_scaled.py — McuScaledAdc / PrinterADCScaled
// ---------------------------------------------------------------------------

McuScaledAdc::McuScaledAdc(PrinterADCScaled& main, AdcPin& inner,
                           const std::shared_ptr<PrinterObject>& innerObj)
    : AdcPin(inner.getMcu() ? inner.getMcu()->printer() : nullptr)
    , main_(&main)
    , inner_(&inner)
    , innerObj_(innerObj)
{
}

void McuScaledAdc::setupAdcCallback(AdcSampleCallback cb)
{
    callback_ = std::move(cb);
    inner_->setupAdcCallback(
        [this](const std::vector<AdcSample>& samples) {
            handleCallback(samples);
        });
}

void McuScaledAdc::handleCallback(const std::vector<AdcSample>& samples)
{
    const double maxAdc = main_->lastVref_.second;
    const double minAdc = main_->lastVssa_.second;
    std::vector<AdcSample> adjSamples;
    adjSamples.reserve(samples.size());
    for (const auto& [t, v] : samples)
        adjSamples.emplace_back(t, (v - minAdc) / (maxAdc - minAdc));
    if (!adjSamples.empty())
        lastState_ = adjSamples.back();
    if (callback_)
        callback_(adjSamples);
}

PrinterADCScaled::PrinterADCScaled(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , printer_(config.getPrinter())
    , name_(secondWord(config.getName()))
{
    // vref/vssa pins (upstream _config_pin x2)
    auto vrefCb = [this](const std::vector<AdcSample>& s) { vrefCallback(s); };
    auto vssaCb = [this](const std::vector<AdcSample>& s) { vssaCallback(s); };
    AdcPin* vref = configPin(config, "vref", vrefCb);
    AdcPin* vssa = configPin(config, "vssa", vssaCb);
    const double smoothTime =
        config.getFloatOr("smooth_time", 2., std::nullopt, std::nullopt,
                          0., std::nullopt)
            .value_or(2.);
    invSmoothTime_ = 1. / smoothTime;
    mcu_ = vref->getMcu();
    if (mcu_ != vssa->getMcu())
        throw ConfigError("vref and vssa must be on same mcu");
    // Register as pin chip (upstream ppins.register_chip(name, self)).
    if (auto* ppins = lookupPins(printer_))
        ppins->registerChip(name_, this);
}

AdcPin* PrinterADCScaled::configPin(ConfigWrapper& config,
                                    const std::string& name,
                                    AdcSampleCallback cb)
{
    // pin_name = config.get(name + '_pin')  (required)
    const std::string pinName = config.get(name + "_pin");
    PrinterPins* ppins = lookupPins(printer_);
    if (!ppins)
        throw ConfigError("pins object not available");
    auto pinObj = ppins->setupPin("adc", pinName);
    AdcPin* mcuAdc = dynamic_cast<AdcPin*>(pinObj.get());
    if (!mcuAdc)
        throw ConfigError(name + "_pin did not produce an adc object");
    mcuAdc->setupAdcCallback(std::move(cb));
    mcuAdc->setupAdcSample(kAdcScaledReportTime, kAdcScaledSampleTime,
                           kAdcScaledSampleCount);
    // Keep the pin object alive — upstream the MCU owns it; here the
    // shared_ptr must be retained by this chip object.
    pinObjects_.push_back(pinObj);
    // Upstream: query_adc.register_adc(name + ":" + name, mcu_adc)
    // — the registered suffix is 'vref'/'vssa', not the pin name.
    auto queryAdcObj = printer_->loadObject(config, "query_adc");
    if (auto* q = dynamic_cast<QueryADC*>(queryAdcObj.get()))
        q->registerAdc(name_ + ":" + name, mcuAdc);
    return mcuAdc;
}

std::shared_ptr<PrinterObject> PrinterADCScaled::setupPin(
    const std::string& pinType, const PinParams& params)
{
    if (pinType != "adc")
        throw ConfigError("adc_scaled only supports adc pins");
    // Upstream: main.mcu.setup_pin('adc', pin_params)
    Mcu* mcu = mcu_;
    if (!mcu)
        throw ConfigError("adc_scaled mcu not initialized");
    auto innerObj = mcu->setupPin("adc", params);
    AdcPin* inner = dynamic_cast<AdcPin*>(innerObj.get());
    if (!inner)
        throw ConfigError("adc_scaled pin did not produce an adc object");
    // Upstream MCU_scaled_adc registers the *inner* mcu_adc with
    // query_adc under "<chip>:<raw pin name>".
    if (auto qobj = printer_->lookupObject("query_adc", nullptr)) {
        if (auto* q = dynamic_cast<QueryADC*>(qobj.get()))
            q->registerAdc(name_ + ":" + params.pin, inner);
    }
    auto scaled = std::make_shared<McuScaledAdc>(*this, *inner, innerObj);
    // Retain ownership: callers historically drop the returned pin
    // object, which would dangle the AdcPin* held by sensors.
    pinObjects_.push_back(scaled);
    return scaled;
}

AdcSample PrinterADCScaled::calcSmooth(double readTime, double readValue,
                                       const AdcSample& last) const
{
    const double lastTime = last.first;
    const double lastValue = last.second;
    const double timeDiff = readTime - lastTime;
    const double valueDiff = readValue - lastValue;
    const double adjTime = std::min(timeDiff * invSmoothTime_, 1.);
    return {readTime, lastValue + valueDiff * adjTime};
}

void PrinterADCScaled::vrefCallback(const std::vector<AdcSample>& samples)
{
    if (samples.empty())
        return;
    const auto& [t, v] = samples.back();
    lastVref_ = calcSmooth(t, v, lastVref_);
}

void PrinterADCScaled::vssaCallback(const std::vector<AdcSample>& samples)
{
    if (samples.empty())
        return;
    const auto& [t, v] = samples.back();
    lastVssa_ = calcSmooth(t, v, lastVssa_);
}

// ---------------------------------------------------------------------------
// ads1220.py — ADS1220
// ---------------------------------------------------------------------------

namespace {

/// Upstream ads1220 gain options ('1'..'128' -> PGA code).
const std::map<std::string, int>& ads1220GainOptions()
{
    static const std::map<std::string, int> opts = {
        {"1", 0}, {"2", 1}, {"4", 2}, {"8", 3}, {"16", 4},
        {"32", 5}, {"64", 6}, {"128", 7}};
    return opts;
}

/// Upstream ads1220 sps tables (name -> rate).
const std::map<std::string, int>& ads1220SpsNormal()
{
    static const std::map<std::string, int> m = {
        {"20", 20}, {"45", 45}, {"90", 90}, {"175", 175},
        {"330", 330}, {"600", 600}, {"1000", 1000}};
    return m;
}
const std::map<std::string, int>& ads1220SpsTurbo()
{
    static const std::map<std::string, int> m = {
        {"40", 40}, {"90", 90}, {"180", 180}, {"350", 350},
        {"660", 660}, {"1200", 1200}, {"2000", 2000}};
    return m;
}

const std::map<std::string, int>& ads1220MuxOptions()
{
    static const std::map<std::string, int> m = {
        {"AIN0_AIN1", 0b0000}, {"AIN0_AIN2", 0b0001}, {"AIN0_AIN3", 0b0010},
        {"AIN1_AIN2", 0b0011}, {"AIN1_AIN3", 0b0100}, {"AIN2_AIN3", 0b0101},
        {"AIN1_AIN0", 0b0110}, {"AIN3_AIN2", 0b0111}, {"AIN0_AVSS", 0b1000},
        {"AIN1_AVSS", 0b1001}, {"AIN2_AVSS", 0b1010}, {"AIN3_AVSS", 0b1011}};
    return m;
}

const std::map<std::string, int>& ads1220VrefOptions()
{
    static const std::map<std::string, int> m = {
        {"internal", 0b0}, {"REF0", 0b01}, {"REF1", 0b10},
        {"analog_supply", 0b11}};
    return m;
}

std::string hexify(const std::vector<uint8_t>& bytes)
{
    std::string out = "[";
    for (size_t i = 0; i < bytes.size(); ++i) {
        if (i)
            out += ", ";
        char buf[8];
        std::snprintf(buf, sizeof(buf), "0x%02x", bytes[i]);
        out += buf;
    }
    out += "]";
    return out;
}

} // namespace

ADS1220::ADS1220(ConfigWrapper& config)
    : printer_(config.getPrinter())
    , reactor_(printer_ ? &printer_->reactor() : nullptr)
    , name_(lastWord(config.getName()))
    , batchBulk_(*printer_,
                 [this](double et) { return processBatch(et); },
                 [this] { return startMeasurements(); },
                 [this] { return finishMeasurements(); },
                 kAds1220UpdateInterval)
{
    // Chip options
    gain_ = getStrChoice<int>(config, "gain", ads1220GainOptions(),
                              "128");
    // sample_rate: merged normal+turbo tables (turbo wins on dup keys,
    // matching upstream dict update order).
    std::map<std::string, int> spsOptions = ads1220SpsNormal();
    for (const auto& [k, v] : ads1220SpsTurbo())
        spsOptions[k] = v;
    sps_ = getStrChoice<int>(config, "sample_rate", spsOptions, "660");
    isTurbo_ = ads1220SpsTurbo().count(std::to_string(sps_)) > 0;
    mux_ = getStrChoice<int>(config, "input_mux", ads1220MuxOptions(),
                             "AIN0_AIN1");
    pgaBypass_ = config.getBoolOr("pga_bypass", false).value_or(false);
    if (mux_ >= 0b1000)
        pgaBypass_ = true; // bypass PGA when AVSS is the negative input
    vref_ = getStrChoice<int>(config, "vref", ads1220VrefOptions(),
                              "internal");
    static const std::set<int> muxConflict = {
        0b0000, 0b0001, 0b0010, 0b0100, 0b0101, 0b0110, 0b0111,
        0b1000, 0b1011};
    if (vref_ == 0b10 && muxConflict.count(mux_))
        throw ConfigError(
            "ADS1220 config error: AIN0/REFP1 and AIN3/REFN1 cant be used "
            "as a voltage reference and an input at the same time");
    // SPI setup
    const int spiSpeed = isTurbo_ ? 512000 : 256000;
    spi_ = mcuSpiFromConfig(config, 1, "cs_pin", spiSpeed);
    mcu_ = &spi_->getMcu();
    oid_ = mcu_->createOid();
    // Data Ready (DRDY) pin — must be on the same MCU.
    dataReadyPin_ = config.get("data_ready_pin");
    PrinterPins* ppins = lookupPins(printer_);
    if (!ppins)
        throw ConfigError("pins object not available");
    PinParams drdyParams = ppins->lookupPin(dataReadyPin_);
    dataReadyPin_ = drdyParams.pin;
    if (dynamic_cast<Mcu*>(drdyParams.chip) != mcu_)
        throw ConfigError("ADS1220 config error: SPI communication and "
                          "data_ready_pin must be on the same MCU");
    // Clock tracking + measurement conversion
    const double chipSmooth = sps_ * kAds1220UpdateInterval * 2.;
    ffreader_ = std::make_unique<FixedFreqReader>(
        *mcu_, chipSmooth, kAds1220BytesPerSample, unpackLeI32);
    // Command configuration
    mcu_->addConfigCmd(std::format(
        "config_ads1220 oid={} spi_oid={} data_ready_pin={}", oid_,
        spi_->getOid(), dataReadyPin_));
    mcu_->addConfigCmd(std::format("query_ads1220 oid={} rest_ticks=0",
                                   oid_),
                       false, true);
    mcu_->registerConfigCallback([this] { buildConfig(); });
}

void ADS1220::setupTriggerAnalog(int triggerAnalogOid)
{
    mcu_->addConfigCmd(std::format(
        "ads1220_attach_trigger_analog oid={} trigger_analog_oid={}", oid_,
        triggerAnalogOid), true);
}

void ADS1220::buildConfig()
{
    const uint32_t cmdqueue = spi_->getCommandQueue();
    queryAds1220Cmd_ = mcu_->lookupCommand(
        "query_ads1220 oid=%c rest_ticks=%u", cmdqueue);
    ffreader_->setupQueryCommand("query_ads1220_status oid=%c", oid_,
                                 cmdqueue);
}

StatusMap ADS1220::getStatus(double /*eventtime*/)
{
    StatusMap res;
    res.items["errors"] = statusInt(lastErrorCount_);
    res.items["overflows"] = statusInt(ffreader_->getLastOverflows());
    res.items["sample_rate"] = statusInt(sps_);
    return res;
}

std::string ADS1220::lookupSensorError(int /*errorCode*/)
{
    // Upstream: "Unknown ads1220 error" % (error_code,) — the % spec
    // has no placeholder so the code is never surfaced.
    return "Unknown ads1220 error";
}

Task<void> ADS1220::startMeasurements()
{
    lastErrorCount_ = 0;
    consecutiveFails_ = 0;
    co_await resetChip();
    co_await setupChip();
    const int64_t restTicks =
        mcu_->secondsToClock(1. / (10. * sps_));
    if (queryAds1220Cmd_)
        queryAds1220Cmd_->send({pi(oid_), pi(restTicks)});
    if (printer_)
        printer_->log(std::format("ADS1220 starting '%s' measurements",
                                  name_));
    co_await ffreader_->noteStart();
    co_return;
}

Task<void> ADS1220::finishMeasurements()
{
    if (printer_ && printer_->isShutdown())
        co_return;
    if (queryAds1220Cmd_)
        queryAds1220Cmd_->sendWaitAck({pi(oid_), pi(0)});
    ffreader_->noteEnd();
    if (printer_)
        printer_->log(std::format("ADS1220 finished '%s' measurements",
                                  name_));
    co_return;
}

void ADS1220::sendCommand(uint8_t cmd)
{
    spi_->spiSend({cmd});
}

Task<std::vector<uint8_t>> ADS1220::readRegAsync(int reg, int byteCount)
{
    // RREG: 0x20 | (reg<<2) | (count-1), then count NOOP bytes clocked.
    std::vector<uint8_t> cmd;
    cmd.push_back(static_cast<uint8_t>(0x20 | (reg << 2) |
                                       (byteCount - 1)));
    for (int i = 0; i < byteCount; ++i)
        cmd.push_back(0x00);
    auto params = co_await spi_->spiTransfer(cmd);
    std::string resp = paramBytes(params, "response");
    // response[1:] — first byte is the command echo/status.
    std::vector<uint8_t> out;
    if (resp.size() > 1)
        out.assign(resp.begin() + 1, resp.end());
    co_return out;
}

Task<void> ADS1220::writeRegAsync(int reg,
                                  std::vector<uint8_t> registerBytes)
{
    std::vector<uint8_t> cmd;
    cmd.push_back(static_cast<uint8_t>(0x40 | (reg << 2) |
                                       (registerBytes.size() - 1)));
    cmd.insert(cmd.end(), registerBytes.begin(), registerBytes.end());
    spi_->spiSend(cmd);
    auto stored = co_await readRegAsync(reg,
                                        static_cast<int>(registerBytes.size()));
    if (stored != registerBytes) {
        if (mcu_->isFileoutput())
            co_return;
        throw CommandError(std::format(
            "Failed to set ADS1220 register [0x{:x}] to {}: got {}. "
            "This may be a connection problem (e.g. faulty wiring)",
            reg, hexify(registerBytes), hexify(stored)));
    }
    co_return;
}

Task<void> ADS1220::resetChip()
{
    sendCommand(0x06); // RESET_CMD
    // read startup register state and validate (50us settle upstream;
    // the SPI round-trip provides it here).
    auto val = co_await readRegAsync(0x0, 4);
    static const std::vector<uint8_t> kResetState = {0, 0, 0, 0};
    if (val != kResetState) {
        if (mcu_->isFileoutput())
            co_return;
        throw CommandError(std::format(
            "Invalid ads1220 reset state (got {} vs {}).\n"
            "This is generally indicative of connection problems\n"
            "(e.g. faulty wiring) or a faulty ADS1220 chip.",
            hexify(val), hexify(kResetState)));
    }
    co_return;
}

Task<void> ADS1220::setupChip()
{
    const int continuous = 0x1;
    const int mode = isTurbo_ ? 0x2 : 0x0;
    // data_rate = index of str(sps) in the sps list keys.
    const auto& spsList = isTurbo_ ? ads1220SpsTurbo() : ads1220SpsNormal();
    int dataRate = 0;
    {
        int i = 0;
        bool found = false;
        for (const auto& [k, v] : spsList) {
            if (v == sps_) {
                dataRate = i;
                found = true;
                break;
            }
            ++i;
        }
        if (!found)
            throw CommandError("ADS1220 internal: sps not in table");
    }
    std::vector<uint8_t> regValues = {
        static_cast<uint8_t>((mux_ << 4) | (gain_ << 1) |
                             static_cast<int>(pgaBypass_)),
        static_cast<uint8_t>((dataRate << 5) | (mode << 3) |
                             (continuous << 2)),
        static_cast<uint8_t>(vref_ << 6),
        0x0};
    co_await writeRegAsync(0x0, regValues);
    sendCommand(0x08); // START_SYNC_CMD
    co_return;
}

void ADS1220::convertSamples(std::vector<BulkSample>& samples,
                             StatusList& out)
{
    const double adcFactor = 1. / (1 << 23);
    for (const auto& s : samples) {
        // Upstream unpacks (ptime, val) — single-value sensors only.
        const int64_t val = s.values.empty() ? 0 : s.values.front();
        StatusList entry;
        entry.items.push_back(statusDouble(pyRound(s.time, 6)));
        entry.items.push_back(statusInt(val));
        entry.items.push_back(statusDouble(pyRound(val * adcFactor, 9)));
        out.items.push_back(statusArray(std::move(entry)));
    }
}

Task<StatusMap> ADS1220::processBatch(double eventtime)
{
    auto samples = co_await ffreader_->pullSamples();
    StatusList data;
    convertSamples(samples, data);
    // {'data': [(t, raw, scaled)...], 'errors':..., 'overflows':...}
    StatusMap res;
    res.items["data"] = statusArray(std::move(data));
    res.items["errors"] = statusInt(lastErrorCount_);
    res.items["overflows"] = statusInt(ffreader_->getLastOverflows());
    (void)eventtime;
    co_return res;
}

// ---------------------------------------------------------------------------
// ads131m0x.py — ADS131M0X
// ---------------------------------------------------------------------------

namespace {

/// Upstream OSR_TO_REG (ordered ascending for best-match search).
const std::map<int, int>& ads131OsrToReg()
{
    static const std::map<int, int> m = {
        {64, 8}, {128, 0}, {256, 1}, {512, 2}, {1024, 3}, {2048, 4},
        {4096, 5}, {8192, 6}, {16384, 7}};
    return m;
}

/// Upstream GAIN_TO_REG.
const std::map<int, int>& ads131GainToReg()
{
    static const std::map<int, int> m = {
        {1, 0x00}, {2, 0x01}, {4, 0x02}, {8, 0x03}, {16, 0x04},
        {32, 0x05}, {64, 0x06}, {128, 0x07}};
    return m;
}

/// Upstream GC_DLY_TO_REG.
const std::map<int, int>& ads131GcDlyToReg()
{
    static const std::map<int, int> m = {
        {2, 0x00}, {4, 0x01}, {8, 0x02}, {16, 0x03}, {32, 0x04},
        {64, 0x05}, {128, 0x06}, {256, 0x07}, {512, 0x08},
        {1024, 0x09}, {2048, 0x0a}, {4096, 0x0b}, {8192, 0x0c},
        {16384, 0x0d}, {32768, 0x0e}, {65536, 0x0f}};
    return m;
}

constexpr uint16_t kAds131RegId = 0x00;
constexpr uint16_t kAds131RegStatus = 0x01;
constexpr uint16_t kAds131RegMode = 0x02;
constexpr uint16_t kAds131RegClock = 0x03;
constexpr uint16_t kAds131RegGain1 = 0x04;
constexpr uint16_t kAds131RegCfg = 0x06;
constexpr int kAds131Word24Mode = 0x100;
constexpr int kAds131PwrMode = 0x2;
constexpr int kAds131GcMode = 0x100;
constexpr int kAds131StatusRegMask = 0xBFFC;
constexpr uint16_t kAds131ResetCmd = 0x11;
constexpr uint16_t kAds131StandbyCmd = 0x22;
constexpr uint16_t kAds131WakeupCmd = 0x33;
constexpr uint16_t kAds131NullCmd = 0x00;
constexpr int kAds131ResetAck = 0xFF22;

} // namespace

ADS131M0X::ADS131M0X(ConfigWrapper& config,
                     const std::string& sensorType, int numChannels)
    : printer_(config.getPrinter())
    , reactor_(printer_ ? &printer_->reactor() : nullptr)
    , name_(lastWord(config.getName()))
    , sensorType_(sensorType)
    , sensorId_(0x20 | numChannels)
    , numChannels_(numChannels)
    , batchBulk_(*printer_,
                 [this](double et) { return processBatch(et); },
                 [this] { return startMeasurements(); },
                 [this] { return finishMeasurements(); },
                 kAds131m0xUpdateInterval)
{
    // Channel selection
    channel_ = static_cast<int>(
        config.getIntOr("adc_channel", 0, 0, numChannels_ - 1)
            .value_or(0));
    // Clock frequency: pwm_clock section or clock_freq
    if (auto pwmClock = config.getOr("pwm_clock", std::nullopt)) {
        // Upstream ' '.join(pwm_clock_name.split()) normalizes spaces.
        std::istringstream iss(*pwmClock);
        std::string w, joined;
        bool first = true;
        while (iss >> w) {
            if (!first)
                joined += ' ';
            joined += w;
            first = false;
        }
        ConfigWrapper pwmConfig = config.getSection(joined);
        clockFreq_ = pwmConfig
                         .getFloatOr("frequency", std::nullopt,
                                     kAds131m0xMinClockFreq,
                                     kAds131m0xMaxClockFreq,
                                     std::nullopt, std::nullopt, false)
                         .value_or(-1.);
        if (clockFreq_ < 0.)
            throw ConfigError(
                "pwm_clock '" + *pwmClock +
                "' must support and specify a 'frequency' parameter");
    } else {
        clockFreq_ = static_cast<double>(config.getInt(
            "clock_freq", static_cast<int64_t>(kAds131m0xMinClockFreq),
            static_cast<int64_t>(kAds131m0xMaxClockFreq)));
    }
    // Gain setting (upstream getchoice over GAIN_TO_REG keys -> the
    // gain value itself).
    gain_ = getIntChoice(config, "gain", ads131GainToReg(), 128);
    // Global-chop configuration
    enableGlobalChop_ =
        config.getBoolOr("enable_global_chop", false).value_or(false);
    if (enableGlobalChop_)
        gcDly_ = getIntChoice(config, "global_chop_delay",
                              ads131GcDlyToReg(), 16);
    // Sample rate: find OSR producing SPS closest to request.
    const double configSampleRate =
        config.getFloatOr("sample_rate", 500., std::nullopt, std::nullopt,
                          0., std::nullopt)
            .value_or(500.);
    int bestOsr = 0;
    double bestSps = -1.;
    bool firstOsr = true;
    for (const auto& [osr, reg] : ads131OsrToReg()) {
        const double sps = calcSampleRate(osr);
        if (firstOsr || std::abs(sps - configSampleRate) <
                           std::abs(bestSps - configSampleRate)) {
            bestOsr = osr;
            bestSps = sps;
            firstOsr = false;
        }
    }
    if (std::abs(bestSps - configSampleRate) >=
        kAds131m0xMaxSpsDeviation * configSampleRate)
        throw ConfigError(std::format(
            "Requested sample rate {:.1f} Hz is not available with the "
            "configured parameters",
            configSampleRate));
    if (printer_)
        printer_->log(std::format(
            "{} '{}' configured sample_rate = {:.1f} SPS", sensorType_,
            name_, bestSps));
    osr_ = bestOsr;
    sps_ = bestSps;
    // SPI setup
    spi_ = mcuSpiFromConfig(config, 1, "cs_pin", 4000000);
    mcu_ = &spi_->getMcu();
    oid_ = mcu_->createOid();
    // Data Ready (DRDY) pin — same MCU check.
    dataReadyPin_ = config.get("data_ready_pin");
    PrinterPins* ppins = lookupPins(printer_);
    if (!ppins)
        throw ConfigError("pins object not available");
    PinParams drdyParams = ppins->lookupPin(dataReadyPin_);
    dataReadyPin_ = drdyParams.pin;
    if (dynamic_cast<Mcu*>(drdyParams.chip) != mcu_)
        throw ConfigError(std::format(
            "{} config error: SPI communication and data_ready_pin must "
            "be on the same MCU",
            sensorType_));
    // Clock tracking
    const double chipSmooth = sps_ * kAds131m0xUpdateInterval * 2.;
    ffreader_ = std::make_unique<FixedFreqReader>(
        *mcu_, chipSmooth, kAds131m0xBytesPerSample, unpackLeI32);
    // Command configuration
    mcu_->addConfigCmd(std::format(
        "config_ads131m0x oid={} spi_oid={} channel={} num_channels={} "
        "data_ready_pin={}",
        oid_, spi_->getOid(), channel_, numChannels_, dataReadyPin_));
    mcu_->addConfigCmd(std::format("query_ads131m0x oid={} rest_ticks=0",
                                   oid_),
                       false, true);
    mcu_->registerConfigCallback([this] { buildConfig(); });
}

void ADS131M0X::setupTriggerAnalog(int triggerAnalogOid)
{
    mcu_->addConfigCmd(std::format(
        "ads131m0x_attach_trigger_analog oid={} trigger_analog_oid={}",
        oid_, triggerAnalogOid),
        true);
}

void ADS131M0X::buildConfig()
{
    const uint32_t cmdqueue = spi_->getCommandQueue();
    queryAds131m0xCmd_ = mcu_->lookupCommand(
        "query_ads131m0x oid=%c rest_ticks=%u", cmdqueue);
    ffreader_->setupQueryCommand("query_ads131m0x_status oid=%c", oid_,
                                 cmdqueue);
    const auto errors = mcuEnumerations(*mcu_, "ads131m0x_error:");
    // Upstream: {v: k for k, v in errors.items()} — value -> key.
    sensorErrors_.clear();
    for (const auto& [k, v] : errors)
        sensorErrors_[static_cast<int>(v)] = k;
}

StatusMap ADS131M0X::getStatus(double /*eventtime*/)
{
    StatusMap res;
    res.items["errors"] = statusInt(lastErrorCount_);
    res.items["overflows"] = statusInt(ffreader_->getLastOverflows());
    res.items["sample_rate"] = statusInt(static_cast<int64_t>(sps_));
    return res;
}

std::string ADS131M0X::lookupSensorError(int errorCode)
{
    auto it = sensorErrors_.find(errorCode);
    if (it != sensorErrors_.end())
        return it->second;
    return std::format("Unknown {} error", sensorType_);
}

double ADS131M0X::calcSampleRate(int osr) const
{
    if (enableGlobalChop_)
        return clockFreq_ / (2. * (gcDly_ + 3. * osr));
    return clockFreq_ / (2. * osr);
}

std::vector<uint8_t> ADS131M0X::convertToSpiFrame(
    const std::vector<uint16_t>& vals16)
{
    std::vector<uint16_t> vals = vals16;
    while (vals.size() < 4)
        vals.push_back(0x00);
    std::vector<uint8_t> result;
    result.reserve(vals.size() * 3);
    for (uint16_t val : vals) {
        result.push_back(static_cast<uint8_t>((val & 0xFF00) >> 8));
        result.push_back(static_cast<uint8_t>(val & 0xFF));
        result.push_back(0x00);
    }
    return result;
}

Task<std::optional<int>> ADS131M0X::sendCommand16Async(uint16_t cmd,
                                                    int64_t minClock)
{
    auto cmdBytes = convertToSpiFrame({cmd});
    auto response = co_await spi_->spiTransfer(cmdBytes, minClock, 0);
    std::string resp = paramBytes(response, "response");
    if (resp.empty())
        co_return std::nullopt;
    co_return (static_cast<int>(static_cast<uint8_t>(resp[0])) << 8) |
              static_cast<uint8_t>(resp[1]);
}

Task<std::optional<int>> ADS131M0X::readRegAsync(int reg)
{
    // RREG: 0xA000 | (reg << 7); then NULL_CMD reads the value.
    const uint16_t cmd = 0xA000 | (static_cast<uint16_t>(reg) << 7);
    auto cmdBytes = convertToSpiFrame({cmd});
    spi_->spiSend(cmdBytes);
    co_return co_await sendCommand16Async(kAds131NullCmd);
}

void ADS131M0X::writeReg(int reg, int value)
{
    const uint16_t cmd = 0x6000 | (static_cast<uint16_t>(reg) << 7);
    auto data = convertToSpiFrame({cmd, static_cast<uint16_t>(value)});
    spi_->spiSend(data);
}

Task<void> ADS131M0X::resetChip()
{
    const bool isBatchMode = mcu_->isFileoutput();
    // Read ID register to validate the sensor type (upper byte)
    auto idVal = co_await readRegAsync(kAds131RegId);
    // Upstream: (id_val >> 8) != sensor_id — an empty response (None)
    // also fails the comparison path via command_error below.
    if (!isBatchMode &&
        (!idVal.has_value() || (*idVal >> 8) != sensorId_))
        throw CommandError(std::format(
            "Invalid {} ID register (got 0x{:x} vs 0x{:x}).\n"
            "This is generally indicative of connection problems\n"
            "(e.g. faulty wiring) or a faulty chip.",
            sensorType_, idVal.value_or(-1), sensorId_));
    co_await sendCommand16Async(kAds131ResetCmd);
    // Wait for tREGACQ after RESET before reading acknowledgment
    const double curtime = reactor_->monotonic();
    const double printTime = mcu_->estimatedPrintTime(curtime);
    const int64_t minclock =
        mcu_->printTimeToClock(printTime + kAds131m0xTRegacq);
    auto ack = co_await sendCommand16Async(kAds131NullCmd, minclock);
    // Upstream `ack != RESET_ACK` is true for None as well.
    if (!isBatchMode && (!ack.has_value() || *ack != kAds131ResetAck))
        throw CommandError(std::format(
            "Failed to reset {} (got 0x{:x} vs 0x{:x}).\n"
            "This is generally indicative of connection problems\n"
            "(e.g. faulty wiring) or a faulty chip.",
            sensorType_, ack.value_or(-1), kAds131ResetAck));
    co_return;
}

Task<void> ADS131M0X::setupChip()
{
    const bool isBatchMode = mcu_->isFileoutput();
    const int modeVal = kAds131Word24Mode;
    writeReg(kAds131RegMode, modeVal);
    auto actualMode = co_await readRegAsync(kAds131RegMode);
    if (!isBatchMode && (!actualMode.has_value() ||
                         *actualMode != modeVal))
        throw CommandError(std::format(
            "Failed to set MODE register to {:x}, got {:x}", modeVal,
            actualMode.value_or(-1)));
    // CLOCK: bits 11-8 channel mask, bit 5 TBM, bits 4:2 OSR, bits 1:0 PWR
    const int osrCode = ads131OsrToReg().at(osr_);
    const int chEn = 1 << (channel_ + 8);
    const int clockVal = (osrCode << 2) | chEn | kAds131PwrMode;
    writeReg(kAds131RegClock, clockVal);
    auto actualClock = co_await readRegAsync(kAds131RegClock);
    if (!isBatchMode && (!actualClock.has_value() ||
                         *actualClock != clockVal))
        throw CommandError(std::format(
            "Failed to set CLOCK register to {:x}, got {:x}", clockVal,
            actualClock.value_or(-1)));
    // GAIN1: per-channel gain fields
    int gainVal = 0;
    const int gainCode = ads131GainToReg().at(gain_);
    for (int i = 0; i < numChannels_; ++i)
        gainVal |= gainCode << (i * 4);
    writeReg(kAds131RegGain1, gainVal);
    auto actualGain = co_await readRegAsync(kAds131RegGain1);
    if (!isBatchMode && (!actualGain.has_value() ||
                         *actualGain != gainVal))
        throw CommandError(std::format(
            "Failed to set GAIN1 register to {:x}, got {:x}", gainVal,
            actualGain.value_or(-1)));
    // CFG: global chop settings
    int cfgVal = 0;
    if (enableGlobalChop_)
        cfgVal = ads131GcDlyToReg().at(gcDly_) << 9 | kAds131GcMode;
    writeReg(kAds131RegCfg, cfgVal);
    auto actualCfg = co_await readRegAsync(kAds131RegCfg);
    if (!isBatchMode && (!actualCfg.has_value() || *actualCfg != cfgVal))
        throw CommandError(std::format(
            "Failed to set CFG register to {:x}, got {:x}", cfgVal,
            actualCfg.value_or(-1)));
    // Validate STATUS register
    auto actualStatus = co_await readRegAsync(kAds131RegStatus);
    if (!isBatchMode && actualStatus.has_value() &&
        (*actualStatus & kAds131StatusRegMask) != kAds131Word24Mode)
        throw CommandError(
            std::format("Invalid STATUS register value {:x}",
                        *actualStatus));
    co_return;
}

Task<void> ADS131M0X::startMeasurements()
{
    lastErrorCount_ = 0;
    consecutiveFails_ = 0;
    // Be sure to halt bulk reading before resetting
    if (queryAds131m0xCmd_)
        queryAds131m0xCmd_->sendWaitAck({pi(oid_), pi(0)});
    co_await resetChip();
    co_await setupChip();
    const int64_t restTicks =
        mcu_->secondsToClock(1. / (10. * sps_));
    if (queryAds131m0xCmd_)
        queryAds131m0xCmd_->send({pi(oid_), pi(restTicks)});
    if (printer_)
        printer_->log(std::format("{} starting '{}' measurements",
                                  sensorType_, name_));
    co_await ffreader_->noteStart();
    co_return;
}

Task<void> ADS131M0X::finishMeasurements()
{
    if (printer_ && printer_->isShutdown())
        co_return;
    if (queryAds131m0xCmd_)
        queryAds131m0xCmd_->sendWaitAck({pi(oid_), pi(0)});
    ffreader_->noteEnd();
    if (printer_)
        printer_->log(std::format("{} finished '{}' measurements",
                                  sensorType_, name_));
    co_return;
}

void ADS131M0X::convertSamples(std::vector<BulkSample>& samples,
                               StatusList& out)
{
    const double adcFactor = 1. / (1 << 23);
    for (const auto& s : samples) {
        const int64_t val = s.values.empty() ? 0 : s.values.front();
        const int topByte = (val >> 24) & 0xFF;
        if (topByte != 0x00 && topByte != 0xFF) {
            ++lastErrorCount_;
            if (printer_)
                printer_->log(std::format(
                    "'{}' sample error: {}", name_,
                    lookupSensorError(topByte)));
            continue;
        }
        StatusList entry;
        entry.items.push_back(statusDouble(pyRound(s.time, 6)));
        entry.items.push_back(statusInt(val));
        entry.items.push_back(statusDouble(pyRound(val * adcFactor, 9)));
        out.items.push_back(statusArray(std::move(entry)));
    }
}

Task<StatusMap> ADS131M0X::processBatch(double eventtime)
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

// ---------------------------------------------------------------------------
// Sensor-type factories (upstream ADS1220_SENSOR_TYPE /
// ADS131M0X_SENSOR_TYPES — consumed by load_cell.py, KLIPPY load-cell
// ticket).
// ---------------------------------------------------------------------------

std::shared_ptr<ADS1220> ads1220Create(ConfigWrapper& config)
{
    return std::make_shared<ADS1220>(config);
}

std::shared_ptr<ADS131M0X> ads131m02Create(ConfigWrapper& config)
{
    return std::make_shared<ADS131M0X>(config, "ADS131M02", 2);
}

std::shared_ptr<ADS131M0X> ads131m04Create(ConfigWrapper& config)
{
    return std::make_shared<ADS131M0X>(config, "ADS131M04", 4);
}

// ---------------------------------------------------------------------------
// ads1x1x.py — tables, ADS1X1XChip, ADS1X1XPin
// ---------------------------------------------------------------------------

namespace ads1x1x {

const std::map<std::string, uint16_t>& muxTable()
{
    static const std::map<std::string, uint16_t> m = {
        {"DIFF01", 0x0000}, {"DIFF03", 0x1000}, {"DIFF13", 0x2000},
        {"DIFF23", 0x3000}, {"AIN0", 0x4000}, {"AIN1", 0x5000},
        {"AIN2", 0x6000}, {"AIN3", 0x7000}};
    return m;
}

const std::map<std::string, uint16_t>& pgaTable()
{
    static const std::map<std::string, uint16_t> m = {
        {"6.144V", 0x0000}, {"4.096V", 0x0200}, {"2.048V", 0x0400},
        {"1.024V", 0x0600}, {"0.512V", 0x0800}, {"0.256V", 0x0A00}};
    return m;
}

const std::map<uint16_t, double>& pgaValueTable()
{
    static const std::map<uint16_t, double> m = {
        {0x0000, 6.144}, {0x0200, 4.096}, {0x0400, 2.048},
        {0x0600, 1.024}, {0x0800, 0.512}, {0x0A00, 0.256}};
    return m;
}

int chipTypeId(const std::string& name)
{
    static const std::map<std::string, int> m = {
        {"ADS1013", 3},  {"ADS1014", 4},   {"ADS1015", 5},
        {"ADS1113", 13}, {"ADS1114", 14},  {"ADS1115", 15}};
    auto it = m.find(name);
    if (it == m.end())
        throw ConfigError("Choice '" + name + "' for option 'chip' is "
                          "not a valid choice");
    return it->second;
}

int chipAddress(const std::string& name)
{
    static const std::map<std::string, int> m = {
        {"GND", 0x48}, {"VCC", 0x49}, {"SDA", 0x4a}, {"SCL", 0x4b}};
    auto it = m.find(name);
    if (it == m.end())
        throw ConfigError("Choice '" + name + "' for option "
                          "'address_pin' is not a valid choice");
    return it->second;
}

bool isAds101x(int chip)
{
    return chip == 3 || chip == 4 || chip == 5;
}
bool isAds111x(int chip)
{
    return chip == 13 || chip == 14 || chip == 15;
}

const std::vector<std::pair<int, uint16_t>>& sampleRates(bool is101x)
{
    // (samples_per_second, data_rate_bits) ascending by rate — upstream
    // sorts by int(rate).
    static const std::vector<std::pair<int, uint16_t>> r101 = {
        {128, 0x0000}, {250, 0x0020}, {490, 0x0040}, {920, 0x0060},
        {1600, 0x0080}, {2400, 0x00a0}, {3300, 0x00c0}};
    static const std::vector<std::pair<int, uint16_t>> r111 = {
        {8, 0x0000}, {16, 0x0020}, {32, 0x0040}, {64, 0x0060},
        {128, 0x0080}, {250, 0x00a0}, {475, 0x00c0}, {860, 0x00e0}};
    return is101x ? r101 : r111;
}

} // namespace ads1x1x

// Config-register constants (declared in the header's ads1x1x namespace).
using ads1x1x::kComparatorLatchingMask;
using ads1x1x::kComparatorModeMask;
using ads1x1x::kComparatorPolarityMask;
using ads1x1x::kComparatorQueueMask;
using ads1x1x::kDataRateMask;
using ads1x1x::kModeMask;
using ads1x1x::kModeSingle;
using ads1x1x::kMultiplexerMask;
using ads1x1x::kOsMask;
using ads1x1x::kOsSingle;
using ads1x1x::kPgaMask;

ADS1X1XChip::ADS1X1XChip(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , printer_(config.getPrinter())
    , reactor_(printer_ ? &printer_->reactor() : nullptr)
    , name_(lastWord(config.getName()))
    , objectName_("ads1x1x " + name_)
{
    // chip = config.getchoice('chip', ADS1X1X_CHIP_TYPE) — required.
    const std::string chipKey = config.get("chip");
    try {
        chip_ = ads1x1x::chipTypeId(chipKey);
    } catch (const ConfigError&) {
        throw ConfigError("Choice '" + chipKey + "' for option 'chip' in "
                          "section '" + config.getName() +
                          "' is not a valid choice");
    }
    // address_pin optional; default GND (upstream comment mentions
    // i2c_address but the code only reads address_pin).
    address_ = ads1x1x::chipAddress("GND");
    if (auto addrPin = config.getOr("address_pin", std::nullopt)) {
        try {
            address_ = ads1x1x::chipAddress(*addrPin);
        } catch (const ConfigError&) {
            throw ConfigError("Choice '" + *addrPin + "' for option "
                              "'address_pin' in section '" +
                              config.getName() +
                              "' is not a valid choice");
        }
    }
    // pga = config.getchoice('pga', ADS1X1X_PGA, '4.096V')
    pga_ = getStrChoice<uint16_t>(config, "pga", ads1x1x::pgaTable(),
                                  "4.096V");
    pgaVoltage_ = ads1x1x::pgaValueTable().at(pga_);
    // adc_voltage = config.getfloat('adc_voltage', above=0., default=3.3)
    adcVoltage_ =
        config.getFloatOr("adc_voltage", 3.3, std::nullopt, std::nullopt,
                          0., std::nullopt)
            .value_or(3.3);
    // Comparators are fixed upstream (not configurable):
    // TRADITIONAL / ACTIVE_LO / NON_LATCHING / QUEUE_NONE.
    compMode_ = 0x0000;
    compPolarity_ = 0x0000;
    compLatching_ = 0x0000;
    compQueue_ = 0x0003;
    i2c_ = mcuI2cFromConfig(config, address_);
    mcu_ = &i2c_->getMcu();
    // ReactorMutex must share the reactor's mutex state (upstream
    // self.reactor.mutex); a default-constructed one has no state.
    if (printer_)
        mutex_ = printer_->reactor().mutex();
    if (PrinterPins* ppins = lookupPins(printer_))
        ppins->registerChip(name_, this);
    if (printer_)
        printer_->registerEventHandler(
            "klippy:connect",
            [this](const EventArgs&) -> StatusValue {
                handleConnect();
                return statusNull();
            });
}

ADS1X1XChip::~ADS1X1XChip() = default;

void ADS1X1XChip::registerObject(
    const std::shared_ptr<PrinterObject>& self,
    const std::string& sectionName)
{
    // Upstream printer.add_object("ads1x1x " + name, self).  When the
    // section name already equals that alias (the common case) the
    // object is stored by load_object under the same key — skip to
    // avoid a duplicate registry entry.
    if (!printer_ || objectName_ == sectionName)
        return;
    if (!printer_->lookupObject(objectName_, nullptr))
        printer_->addObject(objectName_, self);
}

void ADS1X1XChip::handleConnect()
{
    // Upstream _handle_connect: general-call reset on the bus; errors
    // are logged (upstream logging.exception), not fatal.
    try {
        i2c_->i2cWrite({0x06, 0x00, 0x00});
    } catch (const std::exception& e) {
        if (printer_)
            printer_->log("ADS1X1X: error while resetting device: " +
                          std::string(e.what()));
    }
}

Task<bool> ADS1X1XChip::isReady()
{
    // (cfg & OS_MASK) == OS_IDLE; OS_IDLE == OS_SINGLE == 0x8000.
    auto cfg = co_await readRegister(0x01);
    co_return (cfg & kOsMask) == kOsSingle;
}

std::pair<int, uint16_t> ADS1X1XChip::calculateSampleRate()
{
    const int pinCount = static_cast<int>(pins_.size());
    double lowestReportTime = 1.;
    for (const auto& [k, pin] : pins_)
        lowestReportTime = std::min(lowestReportTime, pin->reportTime());
    const double sampleRate = 1. / lowestReportTime * pinCount;
    const auto& rates = ads1x1x::sampleRates(ads1x1x::isAds101x(chip_));
    int rateNumber = rates.back().first;
    uint16_t bits = rates.back().second;
    for (const auto& [rate, b] : rates) {
        rateNumber = rate;
        bits = b;
        if (sampleRate <= rate)
            break;
    }
    if (sampleRate > rateNumber && printer_)
        printer_->log(std::format(
            "ADS1X1X: requested sample rate {} is higher than supported "
            "by {}.",
            sampleRate, name_));
    return {rateNumber, bits};
}

void ADS1X1XChip::handleReportTimeUpdate()
{
    auto [sampleRate, bits] = calculateSampleRate();
    for (const auto& [k, pin] : pins_) {
        pin->setPcfg((pin->pcfg() & ~kDataRateMask) |
                     (bits & kDataRateMask));
    }
    delay_ = 1. / static_cast<double>(sampleRate);
}

Task<uint16_t> ADS1X1XChip::readRegister(int reg)
{
    auto params = co_await i2c_->i2cRead({static_cast<uint8_t>(reg)}, 2);
    std::string resp = paramBytes(params, "response");
    // Upstream buff[0]<<8 | buff[1] — IndexError on short reads, which
    // the caller's try/except turns into a sampling failure.
    if (resp.size() < 2)
        throw CommandError("ADS1X1X: short i2c read response");
    co_return (static_cast<uint16_t>(static_cast<uint8_t>(resp[0]))
               << 8) |
              static_cast<uint8_t>(resp[1]);
}

Task<void> ADS1X1XChip::writeRegister(int reg, uint16_t data)
{
    // Upstream _write_register — fire-and-forget i2c_write.
    i2c_->i2cWrite({static_cast<uint8_t>(reg & 0xFF),
                    static_cast<uint8_t>((data >> 8) & 0xFF),
                    static_cast<uint8_t>(data & 0xFF)});
    co_return;
}

Task<std::optional<int32_t>> ADS1X1XChip::sample(ADS1X1XPin& pin)
{
    auto guard = co_await mutex_.lock();
    try {
        co_await writeRegister(0x01, pin.pcfg());
        // Upstream reactor.pause(monotonic() + delay).
        co_await sleepUntil(*reactor_, reactor_->monotonic() + delay_);
        const double startTime = reactor_->monotonic();
        while (true) {
            if (co_await isReady())
                break;
            co_await sleepUntil(*reactor_, reactor_->monotonic() + 0.001);
            // if we waited twice the expected time, mark this an error
            if (startTime + delay_ < reactor_->monotonic()) {
                if (printer_)
                    printer_->log("ADS1X1X: timeout during sampling");
                co_return std::nullopt;
            }
        }
        auto conv = co_await readRegister(0x00);
        co_return static_cast<int32_t>(conv);
    } catch (const std::exception& e) {
        if (printer_)
            printer_->log(std::string("ADS1X1X: error while sampling: ") +
                          e.what());
        co_return std::nullopt;
    }
}

std::shared_ptr<PrinterObject> ADS1X1XChip::setupPin(
    const std::string& pinType, const PinParams& params)
{
    const std::string& pin = params.pin;
    if (pinType != "adc")
        throw PinError("Wrong pin or incompatible type: " + pin +
                       " with type " + pinType + "! ");
    if (!ads1x1x::muxTable().count(pin))
        throw PinError("ADS1x1x pin " + pin + " is not valid");
    uint32_t pcfg = 0;
    pcfg |= (kOsSingle & kOsMask);
    pcfg |= (ads1x1x::muxTable().at(pin) & kMultiplexerMask);
    pcfg |= (pga_ & kPgaMask);
    // Have to use single mode, because in continuous, it never reaches
    // idle state, which we use to determine if the sampling is done.
    pcfg |= (kModeSingle & kModeMask);
    // lowest sample rate per default, until report time has been set in
    // setup_adc_sample — DATA_RATE bits stay 0 here.
    pcfg |= (compMode_ & kComparatorModeMask);
    pcfg |= (compPolarity_ & kComparatorPolarityMask);
    pcfg |= (compLatching_ & kComparatorLatchingMask);
    pcfg |= (compQueue_ & kComparatorQueueMask);
    if (pins_.count(pin))
        throw PinError("pin " + pin + " for chip " + name_ +
                       " is used multiple times");
    auto pinObj = std::make_shared<ADS1X1XPin>(*this, pcfg);
    pins_[pin] = pinObj;
    return pinObj;
}

// ---------------------------------------------------------------------------
// ADS1X1XPin — upstream ADS1X1X_pin
// ---------------------------------------------------------------------------

ADS1X1XPin::ADS1X1XPin(ADS1X1XChip& chip, uint32_t pcfg)
    : AdcPin(chip.printer())
    , chip_(chip)
    , mcu_(chip.getMcu())
    , pcfg_(pcfg)
{
    // Upstream registers klippy:connect -> _handle_connect.
    if (Printer* printer = chip.printer()) {
        printer->registerEventHandler(
            "klippy:connect",
            [this](const EventArgs&) -> StatusValue {
                handleConnect();
                return statusNull();
            });
    }
}

void ADS1X1XPin::handleConnect()
{
    // Upstream _handle_connect arms a NOW timer for _process_sample.
    // The timer callback launches the sampling coroutine; the coroutine
    // re-arms the one-shot timer when done (upstream returns
    // eventtime + report_time from the callback).
    if (Reactor* r = chip_.reactor())
        sampleTimer_ = r->registerTimer(
            [this](double eventtime) -> double {
                return processSample(eventtime);
            },
            Reactor::NOW);
}

double ADS1X1XPin::processSample(double eventtime)
{
    // One-shot: the coroutine re-arms via updateTimer at completion.
    inFlight_ = sampleTask(eventtime);
    return Reactor::NEVER;
}

Task<void> ADS1X1XPin::sampleTask(double eventtime)
{
    // Upstream ADS1X1X_pin._process_sample.
    std::optional<int32_t> sample;
    try {
        sample = co_await chip_.sample(*this);
    } catch (const std::exception& e) {
        // Upstream would propagate to the reactor error handler; log
        // and treat as a failed sample instead.
        if (Printer* p = chip_.printer())
            p->log(std::string("ADS1X1X: error while sampling: ") +
                   e.what());
        sample = std::nullopt;
    }
    if (sample.has_value()) {
        int32_t raw = *sample;
        // The sample is encoded in the top 12 or full 16 bits; value's
        // meaning is defined by the PGA mask.  The read is treated as
        // unsigned upstream (no sign extension).
        double targetValue;
        if (ads1x1x::isAds101x(chip_.chipId())) {
            raw >>= 4;
            targetValue = raw / 2047.0;
        } else {
            targetValue = raw / 32767.0;
        }
        // Thermistors expect a value between 0 and 1.  If we use a PGA
        // with 4.096V but supply only 3.3V, the reference voltage for
        // the divider is 3.3V — remap the PGA range onto the ADC
        // supply range (upstream comment preserved).
        targetValue =
            targetValue * (chip_.pgaVoltage() / chip_.adcVoltage());
        if (targetValue > maxval_ || targetValue < minval_) {
            bumpInvalid();
            if (Printer* p = chip_.printer())
                p->log("ADS1X1X: temperature outside range");
            checkInvalid();
        } else {
            resetInvalid();
        }
        // Publish result
        const double systime = chip_.reactor()->monotonic();
        const double measuredTime = mcu_->estimatedPrintTime(systime);
        lastState_ = {measuredTime, targetValue};
        if (callback_)
            callback_({{measuredTime, targetValue}});
    } else {
        bumpInvalid();
        checkInvalid();
    }
    // Re-arm the one-shot timer (upstream returns eventtime+report_time).
    if (Reactor* r = chip_.reactor())
        r->updateTimer(sampleTimer_, eventtime + reportTime_);
    co_return;
}

void ADS1X1XPin::checkInvalid()
{
    if (invalidCount_ > rangeCheckCount_) {
        if (Printer* p = chip_.printer())
            p->invokeShutdown("ADS1X1X temperature check failed");
    }
}

void ADS1X1XPin::setupAdcSample(double reportTime, double /*sampleTime*/,
                                int /*sampleCount*/, int /*batchNum*/,
                                double minval, double maxval,
                                int rangeCheckCount)
{
    reportTime_ = reportTime;
    minval_ = minval;
    maxval_ = maxval;
    rangeCheckCount_ = rangeCheckCount;
    chip_.handleReportTimeUpdate();
}

// ---------------------------------------------------------------------------
// Module registration
// ---------------------------------------------------------------------------

void registerAdcSensorModules(ModuleRegistry& registry)
{
    // adc_scaled.load_config_prefix — [adc_scaled NAME] sections.
    registry.registerModule(
        "adc_scaled", ModuleKind::PrefixRequired,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterADCScaled>(config);
        });

    // ads1x1x.load_config_prefix — [ads1x1x NAME] sections.
    registry.registerModule(
        "ads1x1x", ModuleKind::PrefixRequired,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            auto obj = std::make_shared<ADS1X1XChip>(config);
            obj->registerObject(obj, config.getName());
            return obj;
        });

    // ads1220 / ads131m0x have no upstream load_config — they are
    // instantiated by load_cell.py via ADS1220_SENSOR_TYPE /
    // ADS131M0X_SENSOR_TYPES (ads1220Create / ads131m02Create /
    // ads131m04Create above).
}

} // namespace tether::klipper::host
