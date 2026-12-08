// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file Buttons.cpp
 * @brief 'buttons' printer object — port of klippy/extras/buttons.py
 * (pinned Klipper commit ce7002b). See Buttons.hpp for the class map.
 */

#include "tether/klipper/host/Buttons.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <tuple>

#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/TemperatureModules.hpp"
#include "tether/klipper/protocol/CommandTable.hpp"

namespace tether::klipper::host {

namespace {

/// Upstream QUERY_TIME / RETRANSMIT_COUNT (buttons.py).
constexpr double kQueryTime = 0.002;
constexpr int kRetransmitCount = 50;
/// Upstream ADC_REPORT_TIME / ADC_DEBOUNCE_TIME / ADC_SAMPLE_*.
constexpr double kAdcReportTime = 0.010;
constexpr double kAdcDebounceTime = 0.025;
constexpr double kAdcSampleTime = 0.001;
constexpr int kAdcSampleCount = 6;
constexpr int kAdcBatchCount = 5;

/// Extract an integer field from response params (0 when absent).
int64_t paramInt(const ResponseParams& p, const char* name)
{
    auto it = p.items.find(name);
    if (it == p.items.end())
        return 0;
    if (const auto* v = std::get_if<int64_t>(&it->second.data))
        return *v;
    if (const auto* v = std::get_if<double>(&it->second.data))
        return static_cast<int64_t>(*v);
    if (const auto* v = std::get_if<bool>(&it->second.data))
        return *v ? 1 : 0;
    return 0;
}

double paramDouble(const ResponseParams& p, const char* name)
{
    auto it = p.items.find(name);
    if (it == p.items.end())
        return 0.;
    if (const auto* v = std::get_if<double>(&it->second.data))
        return *v;
    if (const auto* v = std::get_if<int64_t>(&it->second.data))
        return static_cast<double>(*v);
    return 0.;
}

/// Extract raw bytes from a ResponseParams entry.
std::string paramBytes(const ResponseParams& params, const char* name)
{
    auto it = params.items.find(name);
    if (it == params.items.end())
        return {};
    if (const auto* v = std::get_if<std::string>(&it->second.data))
        return *v;
    return {};
}

/// Integer ParamValue for wire commands.
protocol::ParamValue pi(int64_t v)
{
    protocol::ParamValue pv;
    pv.integer = static_cast<int32_t>(v);
    pv.isInteger = true;
    return pv;
}

QueryADC* lookupQueryAdc(Printer& printer)
{
    auto obj = printer.lookupObject("query_adc", nullptr);
    return dynamic_cast<QueryADC*>(obj.get());
}

PrinterPins* lookupPins(Printer& printer)
{
    auto obj = printer.lookupObject("pins", nullptr);
    return dynamic_cast<PrinterPins*>(obj.get());
}

} // namespace

// ---------------------------------------------------------------------------
// DebounceButton
// ---------------------------------------------------------------------------

DebounceButton::DebounceButton(ConfigWrapper& config,
                               ButtonCallback buttonAction)
    : printer_(config.getPrinter())
    , reactor_(&printer_->reactor())
    , buttonAction_(std::move(buttonAction))
    , debounceDelay_(config.getFloatOr("debounce_delay", 0., 0, std::nullopt,
                                       std::nullopt, std::nullopt)
                         .value_or(0.))
{
    // Upstream: config.getfloat('debounce_delay', 0., minval=0.).
}

void DebounceButton::buttonHandler(double eventtime, int state)
{
    physicalState_ = state;
    latestEventtime_ = eventtime;
    // if there would be no state transition, ignore the event:
    if (logicalState_.has_value() && *logicalState_ == *physicalState_)
        return;
    const double triggerTime = eventtime + debounceDelay_;
    debounceTimer_ = reactor_->registerTimer(
        [this](double et) -> double {
            debounceEvent(et);
            return Reactor::NEVER;
        },
        triggerTime);
}

void DebounceButton::debounceEvent(double eventtime)
{
    debounceTimer_.reset();
    // if there would be no state transition, ignore the event:
    if (logicalState_.has_value() && *logicalState_ == *physicalState_)
        return;
    // if there were more recent events, they supersede this one:
    if (latestEventtime_.has_value() &&
        (eventtime - debounceDelay_) < *latestEventtime_)
        return;
    // enact state transition and trigger action
    logicalState_ = physicalState_;
    if (latestEventtime_.has_value() && buttonAction_)
        buttonAction_(*latestEventtime_, *logicalState_);
}

// ---------------------------------------------------------------------------
// McuButtons
// ---------------------------------------------------------------------------

McuButtons::McuButtons(Mcu& mcu) : PrinterObject(mcu.printer()), mcu_(mcu)
{
    mcu_.registerConfigCallback([this]() { buildConfig(); });
}

void McuButtons::setupButtons(const std::vector<PinParams>& pinParams,
                              ButtonCallback callback)
{
    const int shift = static_cast<int>(pinList_.size());
    uint32_t mask = 0;
    for (const auto& pp : pinParams) {
        if (pp.invert)
            invert_ |= 1u << static_cast<uint32_t>(pinList_.size());
        mask |= 1u << static_cast<uint32_t>(pinList_.size());
        pinList_.push_back({pp.pin, pp.pullup});
    }
    callbacks_.push_back({mask, shift, std::move(callback)});
}

void McuButtons::buildConfig()
{
    if (pinList_.empty())
        return;
    oid_ = mcu_.createOid();
    mcu_.addConfigCmd("config_buttons oid=" + std::to_string(oid_) +
                      " button_count=" + std::to_string(pinList_.size()));
    for (size_t i = 0; i < pinList_.size(); ++i) {
        char buf[128];
        std::snprintf(buf, sizeof(buf),
                      "buttons_add oid=%d pos=%d pin=%s pull_up=%d",
                      oid_, static_cast<int>(i), pinList_[i].pin.c_str(),
                      pinList_[i].pullup);
        mcu_.addConfigCmd(buf, true);
    }
    cmdQueue_ = mcu_.allocCommandQueue();
    ackCmd_ = mcu_.lookupCommand("buttons_ack oid=%c count=%c", cmdQueue_);
    const int64_t clock = mcu_.getQuerySlot(oid_);
    const int64_t restTicks = mcu_.secondsToClock(kQueryTime);
    char buf[192];
    std::snprintf(buf, sizeof(buf),
                  "buttons_query oid=%d clock=%lld rest_ticks=%lld"
                  " retransmit_count=%d invert=%u",
                  oid_, static_cast<long long>(clock),
                  static_cast<long long>(restTicks), kRetransmitCount,
                  invert_);
    mcu_.addConfigCmd(buf, true);
    responseHandle_ = mcu_.registerSerialResponse(
        [this](const ResponseParams& p) { handleButtonsState(p); },
        "buttons_state oid=%c ack_count=%c state=%*s",
        static_cast<uint8_t>(oid_));
}

void McuButtons::handleButtonsState(const ResponseParams& params)
{
    // Expand the message ack_count from 8-bit (upstream mcu.py logic).
    const int ackCount = ackCount_;
    int ackDiff =
        (static_cast<int>(paramInt(params, "ack_count")) - ackCount) & 0xff;
    ackDiff -= (ackDiff & 0x80) << 1;
    const int msgAckCount = ackCount + ackDiff;
    // Determine new buttons
    const std::string stateBytes = paramBytes(params, "state");
    const int newCount =
        msgAckCount + static_cast<int>(stateBytes.size()) - ackCount_;
    if (newCount <= 0)
        return;
    const size_t take =
        std::min<size_t>(stateBytes.size(), static_cast<size_t>(newCount));
    const size_t first = stateBytes.size() - take;
    // Send ack to MCU
    if (ackCmd_)
        ackCmd_->send(std::vector<protocol::ParamValue>{pi(oid_), pi(newCount)});
    ackCount_ += newCount;
    // Invoke callbacks with this event in main thread
    const double btime = paramDouble(params, "#receive_time");
    for (size_t i = first; i < stateBytes.size(); ++i) {
        const int raw = static_cast<uint8_t>(stateBytes[i]);
        const int button = raw ^ static_cast<int>(invert_);
        const int changed = button ^ lastButton_;
        lastButton_ = button;
        for (const auto& entry : callbacks_) {
            if (changed & static_cast<int>(entry.mask)) {
                const int state =
                    (button & static_cast<int>(entry.mask)) >> entry.shift;
                const ButtonCallback cb = entry.callback;
                mcu_.printer()->reactor().registerAsyncCallback(
                    [cb, btime, state](double) { cb(btime, state); });
            }
        }
    }
}

// ---------------------------------------------------------------------------
// McuAdcButtons
// ---------------------------------------------------------------------------

McuAdcButtons::McuAdcButtons(Printer& printer, const std::string& pin,
                             double pullup)
    : reactor_(&printer.reactor()), pullup_(pullup)
{
    auto ppinsObj = printer.lookupObject("pins", nullptr);
    auto* ppins = dynamic_cast<PrinterPins*>(ppinsObj.get());
    if (!ppins)
        throw ConfigError("buttons: 'pins' object not available");
    auto adcObj = ppins->setupPin("adc", pin);
    adcObj_ = adcObj;
    mcuAdc_ = dynamic_cast<AdcPin*>(adcObj.get());
    if (!mcuAdc_)
        throw ConfigError("buttons: adc pin '" + pin +
                          "' did not produce an adc pin object");
    mcuAdc_->setupAdcSample(kAdcReportTime, kAdcSampleTime, kAdcSampleCount,
                            kAdcBatchCount);
    mcuAdc_->setupAdcCallback(
        [this](const std::vector<AdcSample>& samples) {
            adcCallback(samples);
        });
    auto* q = lookupQueryAdc(printer);
    if (q) {
        // Upstream: 'adc_button:' + pin.strip()
        const auto b = pin.find_first_not_of(" \t\r\n");
        const auto e = pin.find_last_not_of(" \t\r\n");
        const std::string stripped =
            b == std::string::npos ? "" : pin.substr(b, e - b + 1);
        q->registerAdc("adc_button:" + stripped, mcuAdc_);
    }
}

void McuAdcButtons::setupButton(double minValue, double maxValue,
                                ButtonCallback callback)
{
    minValue_ = std::min(minValue_, minValue);
    maxValue_ = std::max(maxValue_, maxValue);
    buttons_.emplace_back(minValue, maxValue, std::move(callback));
}

void McuAdcButtons::adcCallback(const std::vector<AdcSample>& samples)
{
    for (const auto& [readTime, readValue] : samples) {
        const double adc = std::max(0.00001, std::min(0.99999, readValue));
        const double value = pullup_ * adc / (1.0 - adc);

        // Determine button pressed
        std::optional<int> btn;
        if (minValue_ <= value && value <= maxValue_) {
            for (size_t i = 0; i < buttons_.size(); ++i) {
                const auto& [mn, mx, cb] = buttons_[i];
                if (mn < value && value < mx) {
                    btn = static_cast<int>(i);
                    break;
                }
            }
        }

        // If the button changed, due to noise or pressing:
        if (btn != lastButton_) {
            // reset the debouncing timer
            lastDebounceTime_ = readTime;
        }

        // button debounce check & new button pressed
        if ((readTime - lastDebounceTime_) >= kAdcDebounceTime &&
            lastButton_ == btn && lastPressed_ != btn) {
            // release last_pressed
            if (lastPressed_.has_value()) {
                callButton(*lastPressed_, false);
                lastPressed_.reset();
            }
            if (btn.has_value()) {
                callButton(*btn, true);
                lastPressed_ = *btn;
            }
        }

        lastButton_ = btn;
    }
}

void McuAdcButtons::callButton(int button, bool state)
{
    const auto& [mn, mx, callback] = buttons_.at(static_cast<size_t>(button));
    (void)mn;
    (void)mx;
    reactor_->registerAsyncCallback(
        [callback, state](double et) { callback(et, state ? 1 : 0); });
}

// ---------------------------------------------------------------------------
// RotaryEncoder
// ---------------------------------------------------------------------------

namespace {

// Upstream FullStepRotaryEncoder.ENCODER_STATES (emits at 00 only).
constexpr int kFullEncoderStates[7][4] = {
    // R_START
    {0x0, 0x2, 0x4, 0x0},
    // R_CW_FINAL
    {0x3, 0x0, 0x1, 0x0 | 0x10},
    // R_CW_BEGIN
    {0x3, 0x2, 0x0, 0x0},
    // R_CW_NEXT
    {0x3, 0x2, 0x1, 0x0},
    // R_CCW_BEGIN
    {0x6, 0x0, 0x4, 0x0},
    // R_CCW_FINAL
    {0x6, 0x5, 0x0, 0x0 | 0x20},
    // R_CCW_NEXT
    {0x6, 0x5, 0x4, 0x0},
};

// Upstream HalfStepRotaryEncoder.ENCODER_STATES (emits at 00 and 11).
constexpr int kHalfEncoderStates[6][4] = {
    // R_START (00)
    {0x3, 0x2, 0x1, 0x0},
    // R_CCW_BEGIN
    {0x3 | 0x20, 0x0, 0x1, 0x0},
    // R_CW_BEGIN
    {0x3 | 0x10, 0x2, 0x0, 0x0},
    // R_START_M (11)
    {0x3, 0x5, 0x4, 0x0},
    // R_CW_BEGIN_M
    {0x3, 0x3, 0x4, 0x0 | 0x10},
    // R_CCW_BEGIN_M
    {0x3, 0x5, 0x3, 0x0 | 0x20},
};

} // namespace

RotaryEncoder::RotaryEncoder(RotaryStepCallback cwCallback,
                             RotaryStepCallback ccwCallback, bool halfStep)
    : cwCallback_(std::move(cwCallback))
    , ccwCallback_(std::move(ccwCallback))
    , halfStep_(halfStep)
{
}

void RotaryEncoder::encoderCallback(double eventtime, int state)
{
    const auto& table = halfStep_ ? kHalfEncoderStates : kFullEncoderStates;
    const int es = table[encoderState_ & 0xf][state & 0x3];
    encoderState_ = es;
    if ((es & kRDirMsk) == kRDirCw) {
        if (cwCallback_)
            cwCallback_(eventtime);
    } else if ((es & kRDirMsk) == kRDirCcw) {
        if (ccwCallback_)
            ccwCallback_(eventtime);
    }
}

// ---------------------------------------------------------------------------
// PrinterButtons
// ---------------------------------------------------------------------------

PrinterButtons::PrinterButtons(ConfigWrapper& config)
    : Buttons(config.getPrinter())
    , printer_(config.getPrinter())
{
    // Upstream: self.printer.load_object(config, 'query_adc') — required
    // for the ADC button paths.
    queryAdc_ = lookupQueryAdc(*printer_);
    if (!queryAdc_)
        throw ConfigError("buttons requires the 'query_adc' object");
}

void PrinterButtons::registerDebounceButton(const std::string& pin,
                                            ButtonCallback callback,
                                            ConfigWrapper& config)
{
    // Upstream: debounce = DebounceButton(config, callback) — the object
    // must outlive the registration, so it lives in debounceButtons_.
    auto debounce =
        std::make_unique<DebounceButton>(config, std::move(callback));
    DebounceButton* raw = debounce.get();
    debounceButtons_.push_back(std::move(debounce));
    registerButtons({pin},
                    [raw](double et, int state) {
                        raw->buttonHandler(et, state);
                    });
}

void PrinterButtons::registerButtons(const std::vector<std::string>& pins,
                                     ButtonCallback callback)
{
    // Parse pins
    if (!ppins_)
        ppins_ = lookupPins(*printer_);
    if (!ppins_)
        throw ConfigError("buttons requires the 'pins' object");
    Mcu* mcu = nullptr;
    std::string mcuName;
    std::vector<PinParams> pinParamsList;
    for (const auto& pin : pins) {
        PinParams pinParams = ppins_->lookupPin(pin, true, true);
        auto* chipMcu = dynamic_cast<Mcu*>(pinParams.chip);
        if (!chipMcu)
            throw PinError("button pins must be on an mcu");
        if (mcu != nullptr && chipMcu != mcu)
            throw PinError("button pins must be on same mcu");
        mcu = chipMcu;
        mcuName = pinParams.chipName;
        pinParamsList.push_back(pinParams);
    }
    // Register pins and callback with the appropriate MCU
    McuButtons* mcuButtons = nullptr;
    auto it = mcuButtons_.find(mcuName);
    if (it != mcuButtons_.end())
        mcuButtons = it->second;
    if (mcuButtons == nullptr ||
        mcuButtons->pinCount() +
                static_cast<int>(pinParamsList.size()) >
            8) {
        auto owned = std::make_unique<McuButtons>(*mcu);
        mcuButtons = owned.get();
        mcuButtonsStore_.push_back(std::move(owned));
        mcuButtons_[mcuName] = mcuButtons;
    }
    mcuButtons->setupButtons(pinParamsList, std::move(callback));
}

void PrinterButtons::registerButtonPush(const std::string& pin,
                                        ButtonPushCallback callback)
{
    registerButtons(
        {pin},
        [callback](double et, int state) {
            if (state)
                callback(et);
        });
}

void PrinterButtons::registerAdcButtonImpl(const std::string& pin,
                                           double minVal, double maxVal,
                                           double pullup,
                                           ButtonCallback callback)
{
    McuAdcButtons* adcButtons = nullptr;
    auto it = adcButtons_.find(pin);
    if (it != adcButtons_.end())
        adcButtons = it->second;
    if (adcButtons == nullptr) {
        auto owned = std::make_unique<McuAdcButtons>(*printer_, pin, pullup);
        adcButtons = owned.get();
        adcButtonsStore_.push_back(std::move(owned));
        adcButtons_[pin] = adcButtons;
    }
    adcButtons->setupButton(minVal, maxVal, std::move(callback));
}

void PrinterButtons::registerAdcButton(const std::string& pin, double minVal,
                                       double maxVal, double pullup,
                                       ButtonCallback callback)
{
    registerAdcButtonImpl(pin, minVal, maxVal, pullup, std::move(callback));
}

void PrinterButtons::registerDebounceAdcButton(const std::string& pin,
                                               double minVal, double maxVal,
                                               double pullup,
                                               ButtonCallback callback,
                                               ConfigWrapper& config)
{
    auto debounce =
        std::make_unique<DebounceButton>(config, std::move(callback));
    DebounceButton* raw = debounce.get();
    debounceButtons_.push_back(std::move(debounce));
    registerAdcButtonImpl(
        pin, minVal, maxVal, pullup,
        [raw](double et, int state) { raw->buttonHandler(et, state); });
}

void PrinterButtons::registerAdcButtonPush(const std::string& pin,
                                           double minVal, double maxVal,
                                           double pullup,
                                           ButtonPushCallback callback)
{
    registerAdcButtonImpl(
        pin, minVal, maxVal, pullup,
        [callback](double et, int state) {
            if (state)
                callback(et);
        });
}

void PrinterButtons::registerRotaryEncoder(const std::string& pin1,
                                           const std::string& pin2,
                                           RotaryStepCallback cwCallback,
                                           RotaryStepCallback ccwCallback,
                                           int stepsPerDetent)
{
    std::unique_ptr<RotaryEncoder> re;
    if (stepsPerDetent == 2) {
        re = std::make_unique<RotaryEncoder>(std::move(cwCallback),
                                             std::move(ccwCallback), true);
    } else if (stepsPerDetent == 4) {
        re = std::make_unique<RotaryEncoder>(std::move(cwCallback),
                                             std::move(ccwCallback), false);
    } else {
        throw ConfigError(
            std::to_string(stepsPerDetent) +
            " steps per detent not supported");
    }
    RotaryEncoder* raw = re.get();
    rotaryEncoders_.push_back(std::move(re));
    // Upstream: encoder_callback(eventtime, state) on both pins.
    ButtonCallback cb = [raw](double et, int state) {
        raw->encoderCallback(et, state);
    };
    registerButtons({pin1, pin2}, cb);
}

// ---------------------------------------------------------------------------
// Module registration
// ---------------------------------------------------------------------------

void registerButtonsModule(ModuleRegistry& registry)
{
    registry.registerModule(
        "buttons", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterButtons>(config);
        });
}

} // namespace tether::klipper::host

