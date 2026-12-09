// SPDX-License-Identifier: Apache-2.0 OR MIT
// TriggerAnalog.cpp — KLIPPY-065 host2 port of
// klippy/extras/trigger_analog.py (pinned Klipper commit
// ce7002bedf37e938bb483572949f3703ac6476cb).
//
// Port notes:
//   - DigitalFilter ships upstream's GeneratedSOS table verbatim; other
//     (btype, sps/freq, order) combinations raise the upstream
//     "DigitalFilter require the SciPy module" config error (scipy is
//     not a Tether dependency).
//   - MCU_trigger_analog implements the host2 IEndstop surface
//     (homeStart/homeWait/queryEndstop) used by probing_move.
//   - home_wait / _clear_home are coroutines (upstream blocks on the
//     trsync dispatch and query commands).

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <format>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "tether/klipper/host/AdvancedProbes.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuCommands.hpp"
#include "tether/klipper/host/McuEndstop.hpp"
#include "tether/klipper/host/McuSerial.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/TriggerAnalog.hpp"
#include "tether/klipper/protocol/CommandTable.hpp"

namespace tether::klipper::host {
namespace {

protocol::ParamValue tpi(int64_t v)
{
    protocol::ParamValue pv;
    pv.integer = static_cast<int32_t>(v);
    pv.isInteger = true;
    return pv;
}

/// upstream GeneratedSOS — the single pre-generated entry.
/// key: (btype, sps/freq, order)
const std::map<std::tuple<std::string, double, int>,
               std::vector<std::array<double, 6>>>&
generatedSOS()
{
    static const std::map<std::tuple<std::string, double, int>,
                          std::vector<std::array<double, 6>>>
        table = {
            {{"lowpass", 400.0 / 25.0, 4},
             {{{0.0009334986129548442, 0.0018669972259096883,
                0.0009334986129548442, 1.0, -1.3651172372392975,
                0.4775922500725171},
               {1.0, 2.0, 1.0, 1.0, -1.6117270964574348,
                0.7445208382054344}}}},
        };
    return table;
}

/// upstream mcu.get_enumerations() helper (same copy as other modules).
std::map<std::string, int64_t> taEnumerations(Mcu& mcu,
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

} // namespace

// ---------------------------------------------------------------------------
// Fixed-point helpers
// ---------------------------------------------------------------------------

int32_t taToFixed32(double value, int fracBits)
{
    const int64_t fixedVal =
        static_cast<int64_t>(std::llround(value * std::ldexp(1.0, fracBits)));
    // int32 min is excluded as well: -1.0 * 2^31 must not silently become
    // INT32_MIN (asymmetric range would hide the overflow).
    if (fixedVal > std::numeric_limits<int32_t>::max() ||
        fixedVal <= std::numeric_limits<int32_t>::min())
        throw std::overflow_error(std::format(
            "Fixed point Q{}.{} overflow", 31 - fracBits, fracBits));
    return static_cast<int32_t>(fixedVal);
}

int taCalcFracBits(const std::vector<double>& values)
{
    bool allInt = true;
    for (double v : values)
        if (v != std::floor(v)) {
            allInt = false;
            break;
        }
    if (allInt)
        return 0;
    double mv = 0.;
    for (double v : values)
        mv = std::max(mv, std::abs(v));
    const int64_t iv = static_cast<int64_t>(mv); // python int(mv)
    int bitLen = 0;
    for (int64_t t = iv; t > 0; t >>= 1)
        ++bitLen;
    int fracBits = 31 - bitLen;
    if (fracBits <= 0)
        return 0;
    try {
        for (double v : values)
            taToFixed32(v, fracBits);
    } catch (const std::overflow_error&) {
        return fracBits - 1;
    }
    return fracBits;
}

// ---------------------------------------------------------------------------
// DigitalFilter
// ---------------------------------------------------------------------------

void TaDigitalFilter::addButter(double frequency, const std::string& btype,
                                int order)
{
    const auto key =
        std::make_tuple(btype, sps_ / frequency, order);
    auto it = generatedSOS().find(key);
    if (it != generatedSOS().end()) {
        for (const auto& row : it->second)
            sections_.push_back(row);
        return;
    }
    cfgError_("DigitalFilter require the SciPy module");
}

void TaDigitalFilter::addNotch(double /*notchFreq*/,
                               double /*notchQuality*/)
{
    // Upstream get_scipy_signal() raises cfg_error without scipy.
    cfgError_("DigitalFilter require the SciPy module");
}

// ---------------------------------------------------------------------------
// MCU_SosFilter
// ---------------------------------------------------------------------------

TaMcuSosFilter::TaMcuSosFilter(Mcu& mcu, uint32_t cmdQueue,
                               int maxSections)
    : mcu_(mcu), cmdQueue_(cmdQueue), maxSections_(maxSections),
      oid_(mcu.createOid()),
      lastSentCoeffs_(static_cast<size_t>(maxSections))
{
    mcu_.addConfigCmd(std::format(
        "config_sos_filter oid={} max_sections={}", oid_, maxSections_));
    mcu_.registerConfigCallback([this] { buildConfig(); });
}

void TaMcuSosFilter::buildConfig()
{
    setSectionCmd_ = mcu_.lookupCommand(
        "sos_filter_set_section oid=%c section_idx=%c"
        " sos0=%i sos1=%i sos2=%i sos3=%i sos4=%i",
        cmdQueue_);
    setStateCmd_ = mcu_.lookupCommand(
        "sos_filter_set_state oid=%c section_idx=%c state0=%i state1=%i",
        cmdQueue_);
    setOffsetScaleCmd_ = mcu_.lookupCommand(
        "sos_filter_set_offset_scale oid=%c offset=%i"
        " scale=%i scale_frac_bits=%c auto_offset=%c",
        cmdQueue_);
    setActiveCmd_ = mcu_.lookupCommand(
        "sos_filter_set_active oid=%c n_sections=%c coeff_frac_bits=%c",
        cmdQueue_);
}

void TaMcuSosFilter::calcCoeffFracBits()
{
    if (!design_.has_value())
        return;
    const auto& sections = design_->getFilterSections();
    std::vector<double> coeffs;
    coeffs.reserve(sections.size() * 6);
    for (const auto& s : sections)
        for (double c : s)
            coeffs.push_back(c);
    // upstream caches by list equality
    if (lastCalcFracBits_ == coeffs)
        return;
    coeffFracBits_ = taCalcFracBits(coeffs);
    lastCalcFracBits_ = std::move(coeffs);
}

std::vector<std::array<int32_t, 5>> TaMcuSosFilter::convertFilter()
{
    std::vector<std::array<int32_t, 5>> sosFixed;
    if (!design_.has_value())
        return sosFixed;
    const auto& sections = design_->getFilterSections();
    calcCoeffFracBits();
    for (const auto& section : sections) {
        if (section.size() != 6)
            throw std::runtime_error(std::format(
                "The number of filter coefficients is {}, must be 6",
                section.size()));
        std::array<int32_t, 5> fixed{};
        int outIdx = 0;
        for (int col = 0; col < 6; ++col) {
            if (col == 3) {
                if (section[col] != 1.0)
                    throw std::runtime_error(std::format(
                        "Coefficient 3 is expected to be 1.0 but was {}",
                        section[col]));
                continue;
            }
            fixed[outIdx++] = taToFixed32(section[col], coeffFracBits_);
        }
        sosFixed.push_back(fixed);
    }
    return sosFixed;
}

std::vector<std::array<int32_t, 2>> TaMcuSosFilter::convertState()
{
    std::vector<std::array<int32_t, 2>> sosState;
    if (!design_.has_value())
        return sosState;
    for (const auto& section : design_->getInitialState()) {
        if (section.size() != 2)
            throw std::runtime_error(std::format(
                "The number of state elements is {}, must be 2",
                section.size()));
        sosState.push_back(
            {taToFixed32(section[0] * startValue_),
             taToFixed32(section[1] * startValue_)});
    }
    return sosState;
}

void TaMcuSosFilter::resetFilter()
{
    const auto sosFixed = convertFilter();
    const auto sosState = convertState();
    const int numSections = static_cast<int>(sosFixed.size());
    if (numSections > maxSections_)
        throw std::runtime_error(std::format(
            "Too many filter sections: {}, The max is {}", numSections,
            maxSections_));
    if (static_cast<int>(sosState.size()) != numSections)
        throw std::runtime_error(std::format(
            "The number of filter sections ({}) and state sections ({}) "
            "must be equal",
            numSections, sosState.size()));

    // Send section coefficients (if they have changed).
    for (int i = 0; i < numSections; ++i) {
        const auto& section = sosFixed[i];
        std::array<int64_t, 7> args = {oid_,        i,
                                      section[0], section[1],
                                      section[2], section[3],
                                      section[4]};
        if (lastSentCoeffs_[i].has_value() &&
            *lastSentCoeffs_[i] == args)
            continue;
        setSectionCmd_->send({tpi(args[0]), tpi(args[1]), tpi(args[2]),
                              tpi(args[3]), tpi(args[4]), tpi(args[5]),
                              tpi(args[6])});
        lastSentCoeffs_[i] = args;
    }
    // Send section initial states.
    for (int i = 0; i < numSections; ++i) {
        setStateCmd_->send({tpi(oid_), tpi(i), tpi(sosState[i][0]),
                            tpi(sosState[i][1])});
    }
    // Send offset/scale (if they have changed).
    const int scaleFracBits = taCalcFracBits({scale_});
    const int32_t su = taToFixed32(scale_, scaleFracBits);
    std::array<int64_t, 5> args = {oid_, offset_, su,
                                   scaleFracBits, autoOffset_ ? 1 : 0};
    if (!lastSentOffsetScale_.has_value() ||
        *lastSentOffsetScale_ != args || autoOffset_) {
        setOffsetScaleCmd_->send({tpi(args[0]), tpi(args[1]),
                                  tpi(args[2]), tpi(args[3]),
                                  tpi(args[4])});
        lastSentOffsetScale_ = args;
    }
    // Activate filter.
    if (maxSections_)
        setActiveCmd_->send({tpi(oid_), tpi(numSections),
                             tpi(coeffFracBits_)});
}

// ---------------------------------------------------------------------------
// MCU_trigger_analog
// ---------------------------------------------------------------------------

McuTriggerAnalog::McuTriggerAnalog(ITaSensor& sensor)
    : printer_(sensor.getMcu()->printer()), sensor_(&sensor),
      mcu_(sensor.getMcu()), dispatch_(*mcu_), oid_(mcu_->createOid())
{
    mcu_->registerConfigCallback([this] { buildConfig(); });
}

void McuTriggerAnalog::buildConfig()
{
    sensor_->setupTriggerAnalog(oid_);
    const uint32_t cmdQueue = dispatch_.getCommandQueue();
    if (sosFilter_ == nullptr) {
        // Upstream auto-creates MCU_SosFilter(mcu, cq, 0).
        sosFilter_ = std::make_unique<TaMcuSosFilter>(*mcu_, cmdQueue, 0);
    }
    mcu_->addConfigCmd(std::format(
        "config_trigger_analog oid={} sos_filter_oid={}", oid_,
        sosFilter_->getOid()));

    queryStateCmd_ = mcu_->lookupQueryCommand(
        "trigger_analog_query_state oid=%c",
        "trigger_analog_state oid=%c homing=%c homing_clock=%u",
        static_cast<uint8_t>(oid_), cmdQueue);
    setRawRangeCmd_ = mcu_->lookupCommand(
        "trigger_analog_set_raw_range oid=%c raw_min=%i raw_max=%i",
        cmdQueue);
    setTriggerCmd_ = mcu_->lookupCommand(
        "trigger_analog_set_trigger oid=%c trigger_analog_type=%c"
        " trigger_value=%i",
        cmdQueue);
    homeCmd_ = mcu_->lookupCommand(
        "trigger_analog_home oid=%c trsync_oid=%c trigger_reason=%c"
        " error_reason=%c clock=%u monitor_ticks=%u monitor_max=%u",
        cmdQueue);

    // Load errors from mcu
    for (const auto& [key, value] :
         taEnumerations(*mcu_, "trigger_analog_error:"))
        errorMap_[static_cast<int>(value)] = key;
    const auto errs = taEnumerations(*mcu_, "trigger_analog_error:");
    auto sit = errs.find("SENSOR_SPECIFIC");
    sensorSpecificError_ =
        sit != errs.end() ? static_cast<int>(sit->second) : 0;
}

void McuTriggerAnalog::resetFilter()
{
    // Update raw range parameters in mcu (if they have changed).
    const std::array<int64_t, 3> rangeArgs = {oid_, rawMin_, rawMax_};
    if (!lastRangeArgs_.has_value() || *lastRangeArgs_ != rangeArgs) {
        setRawRangeCmd_->send({tpi(rangeArgs[0]), tpi(rangeArgs[1]),
                               tpi(rangeArgs[2])});
        lastRangeArgs_ = rangeArgs;
    }
    // Update trigger in mcu (if it has changed).  Upstream passes the
    // trigger_type string ('gt', 'abs_ge', 'diff_peak_gt', ...) for the
    // %c param; msgproto resolves it through the 'trigger_analog_type'
    // enumeration — resolve the same way here.
    int64_t typeVal = -1;
    for (const auto& [key, value] :
         taEnumerations(*mcu_, "trigger_analog_type")) {
        if (key == triggerType_) {
            typeVal = value;
            break;
        }
    }
    const std::array<int64_t, 3> trigKey = {oid_, typeVal,
                                            triggerValue_};
    if (!lastTriggerArgs_.has_value() || *lastTriggerArgs_ != trigKey) {
        setTriggerCmd_->send({tpi(trigKey[0]), tpi(trigKey[1]),
                              tpi(trigKey[2])});
        lastTriggerArgs_ = trigKey;
    }
    // Update sos filter in mcu.
    sosFilter_->resetFilter();
}

Completion<bool> McuTriggerAnalog::homeStart(double printTime,
                                             double /*sampleTime*/,
                                             int /*sampleCount*/,
                                             double /*restTime*/,
                                             bool /*triggered*/)
{
    lastTriggerTime_ = 0.;
    resetFilter();
    Completion<bool> triggerCompletion = dispatch_.start(printTime);
    const int64_t clock = mcu_->printTimeToClock(printTime);
    const double sensorUpdate = 1. / sensor_->getSamplesPerSecond();
    const int64_t smTicks = mcu_->secondsToClock(sensorUpdate);
    homeCmd_->send({tpi(oid_), tpi(dispatch_.getOid()),
                    tpi(kTrsyncEndstopHit), tpi(kReasonTriggerAnalog),
                    tpi(clock), tpi(smTicks), tpi(kMonitorMax)},
                   0, clock);
    return triggerCompletion;
}

Task<double> McuTriggerAnalog::clearHome()
{
    homeCmd_->send({tpi(oid_), tpi(0), tpi(0), tpi(0), tpi(0), tpi(0),
                    tpi(0), tpi(0)});
    // GCC 11 ICEs when an initializer_list of class-type elements is
    // materialized inside a co_await expression — hoist it out.
    const std::vector<protocol::ParamValue> args{tpi(oid_)};
    const ResponseParams params = co_await queryStateCmd_->send(args);
    // params['homing_clock'] is a uint32 clock value.
    int64_t homingClock = 0;
    auto it = params.items.find("homing_clock");
    if (it != params.items.end()) {
        if (const auto* iv = std::get_if<int64_t>(&it->second.data))
            homingClock = *iv;
    }
    const int64_t triggerTicks =
        mcu_->clock32ToClock64(homingClock);
    co_return mcu_->clockToPrintTime(triggerTicks);
}

Task<double> McuTriggerAnalog::homeWait(double homeEndTime)
{
    co_await dispatch_.waitEnd(homeEndTime);
    // trigger has happened, now to find out why...
    const int res = co_await dispatch_.stop();
    // clear the homing state so it stops processing samples
    double triggerTime = co_await clearHome();
    if (res >= kTrsyncCommsTimeout) {
        if (res == kTrsyncCommsTimeout)
            throw CommandError("Communication timeout during homing");
        const int errorCode = res - kReasonTriggerAnalog;
        std::string errorMsg;
        if (errorCode >= sensorSpecificError_) {
            const int sensorErr = errorCode - sensorSpecificError_;
            errorMsg = sensor_->lookupSensorError(sensorErr);
        } else {
            auto it = errorMap_.find(errorCode);
            errorMsg = it != errorMap_.end()
                           ? it->second
                           : std::format("Unknown code {}", errorCode);
        }
        throw CommandError(std::format("Trigger analog error: {}",
                                       errorMsg));
    }
    if (res != kTrsyncEndstopHit)
        co_return 0.;
    if (mcu_->isFileoutput())
        triggerTime = homeEndTime;
    lastTriggerTime_ = triggerTime;
    co_return triggerTime;
}

Task<int> McuTriggerAnalog::queryEndstop(double /*printTime*/)
{
    // Upstream MCU_trigger_analog has no query_endstop — mirror the
    // AttributeError semantics with a CommandError.
    throw CommandError(
        "trigger_analog does not support query_endstop");
    co_return 0;
}

} // namespace tether::klipper::host
