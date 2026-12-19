// PulseCounter.cpp — master port of klippy/extras/pulse_counter.py
// (pinned Klipper commit ce7002b).

#include "tether/klipper/host/PulseCounter.hpp"

#include <cstdint>
#include <format>
#include <stdexcept>

#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {
namespace {

/// Read a uint32 response field (counter_state params arrive as ints).
uint32_t paramU32(const ResponseParams& params, const char* name)
{
    auto it = params.items.find(name);
    if (it == params.items.end())
        throw std::runtime_error(
            std::string("missing counter_state param '") + name + "'");
    const StatusValue& v = it->second;
    if (const auto* i = std::get_if<int64_t>(&v.data))
        return static_cast<uint32_t>(*i);
    if (const auto* d = std::get_if<double>(&v.data))
        return static_cast<uint32_t>(*d);
    throw std::runtime_error(
        std::string("bad counter_state param '") + name + "'");
}

} // namespace

// ---------------------------------------------------------------------------
// McuCounter (upstream MCU_counter)
// ---------------------------------------------------------------------------

McuCounter::McuCounter(Printer& printer, const std::string& pinDesc,
                       double sampleTime, double pollTime)
    : pollTime_(pollTime)
    , sampleTime_(sampleTime)
{
    auto pinsObj = printer.lookupObject("pins", nullptr);
    auto* ppins = dynamic_cast<PrinterPins*>(pinsObj.get());
    if (ppins == nullptr)
        throw ConfigError("pins object not available for pulse counter");
    // Upstream: ppins.lookup_pin(pin, can_pullup=True)
    PinParams pinParams = ppins->lookupPin(pinDesc, false, true);
    mcu_ = dynamic_cast<Mcu*>(pinParams.chip);
    if (mcu_ == nullptr)
        throw PinError("pulse counter pin is not on an MCU");
    oid_ = mcu_->createOid();
    pin_ = pinParams.pin;
    pullup_ = pinParams.pullup;
    mcu_->registerConfigCallback([this] { buildConfig(); });
}

void McuCounter::buildConfig()
{
    mcu_->addConfigCmd(std::format(
        "config_counter oid={} pin={} pull_up={}", oid_, pin_, pullup_));
    const int64_t clock = mcu_->getQuerySlot(oid_);
    pollTicks_ = mcu_->secondsToClock(pollTime_);
    const int64_t sampleTicks = mcu_->secondsToClock(sampleTime_);
    mcu_->addConfigCmd(
        std::format("query_counter oid={} clock={} poll_ticks={} "
                    "sample_ticks={}",
                    oid_, clock, pollTicks_, sampleTicks),
        true);
    responseHandle_ = mcu_->registerSerialResponse(
        [this](const ResponseParams& params) { handleCounterState(params); },
        "counter_state oid=%c next_clock=%u count=%u count_clock=%u",
        static_cast<uint8_t>(oid_));
}

void McuCounter::handleCounterState(const ResponseParams& params)
{
    const int64_t nextClock = mcu_->clock32ToClock64(
        paramU32(params, "next_clock"));
    const double time =
        mcu_->clockToPrintTime(nextClock - pollTicks_);

    const int64_t countClock = mcu_->clock32ToClock64(
        paramU32(params, "count_clock"));
    const double countTime = mcu_->clockToPrintTime(countClock);

    // Handle 32-bit counter overflow (upstream & 0xffffffff delta).
    const int64_t rawCount = paramU32(params, "count");
    const int64_t deltaCount =
        (rawCount - lastCount_) & 0xffffffffLL;
    const int64_t count = lastCount_ + deltaCount;
    lastCount_ = count;

    if (callback_)
        callback_(time, count, countTime);
}

// ---------------------------------------------------------------------------
// FrequencyCounter (upstream FrequencyCounter)
// ---------------------------------------------------------------------------

FrequencyCounter::FrequencyCounter(Printer& printer,
                                   const std::string& pinDesc,
                                   double sampleTime, double pollTime)
{
    counter_ = std::make_unique<McuCounter>(printer, pinDesc, sampleTime,
                                            pollTime);
    counter_->setupCallback(
        [this](double time, int64_t count, double countTime) {
            counterCallback(time, count, countTime);
        });
}

void FrequencyCounter::counterCallback(double time, int64_t count,
                                       double countTime)
{
    if (!hasLastTime_) {
        // First sample
        hasLastTime_ = true;
        lastTime_ = time;
    } else {
        const double deltaTime = countTime - lastTime_;
        if (deltaTime > 0) {
            lastTime_ = countTime;
            const int64_t deltaCount = count - lastCount_;
            freq_ = static_cast<double>(deltaCount) / deltaTime;
        } else {
            // No counts since last sample
            lastTime_ = time;
            freq_ = 0.;
        }
        if (callback_)
            callback_(time, freq_);
    }
    lastCount_ = count;
}

} // namespace tether::klipper::host
