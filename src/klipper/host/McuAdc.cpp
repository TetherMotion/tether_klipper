#include "tether/klipper/host/McuAdc.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <format>

#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/Mcu.hpp"

namespace tether::klipper::host {

namespace {

/// Extract an int64 from a ResponseParams entry (0 when absent/wrong).
int64_t paramInt(const ResponseParams& params, const char* name)
{
    auto it = params.items.find(name);
    if (it == params.items.end())
        return 0;
    if (const auto* v = std::get_if<int64_t>(&it->second.data))
        return *v;
    return 0;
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

} // namespace

MCUAdc::MCUAdc(Mcu& mcu, const PinParams& pinParams)
    : AdcPin(mcu.printer())
    , mcu_(mcu)
    , pin_(pinParams.pin)
{
    mcu_.registerConfigCallback([this] { buildConfig(); });
}

void MCUAdc::setupAdcSample(double reportTime, double sampleTime,
                            int sampleCount, int batchNum, double minval,
                            double maxval, int rangeCheckCount)
{
    reportTime_ = reportTime;
    sampleTime_ = sampleTime;
    sampleCount_ = sampleCount;
    batchNum_ = std::max(1, std::min(48 / 2, batchNum));
    minSample_ = minval;
    maxSample_ = maxval;
    rangeCheckCount_ = rangeCheckCount;
}

void MCUAdc::buildConfig()
{
    if (!sampleCount_)
        return;
    oid_ = mcu_.createOid();
    char buf[512];
    std::snprintf(buf, sizeof(buf), "config_analog_in oid=%d pin=%s",
                  *oid_, pin_.c_str());
    mcu_.addConfigCmd(buf);
    const int64_t clock = mcu_.getQuerySlot(*oid_);
    const int64_t sampleTicks = mcu_.secondsToClock(sampleTime_);
    const double mcuAdcMax = mcu_.serial().getConstantFloat("ADC_MAX");
    const double maxAdc = sampleCount_ * mcuAdcMax;
    if (maxAdc >= (1 << 16))
        throw ConfigError(std::format(
            "ADC sample_count={} too large for MCU", sampleCount_));
    invMaxAdc_ = 1.0 / maxAdc;
    reportClock_ = mcu_.secondsToClock(reportTime_);
    const int minSample =
        std::max(0, std::min(0xffff, static_cast<int>(minSample_ * maxAdc)));
    const int maxSample = std::max(
        0, std::min(0xffff,
                    static_cast<int>(std::ceil(maxSample_ * maxAdc))));
    // Setup periodic query and register response handler
    const std::string oldcmd =
        "query_analog_in oid=%c clock=%u sample_ticks=%u sample_count=%c"
        " rest_ticks=%u min_value=%hu max_value=%hu"
        " range_check_count=%c";
    if (batchNum_ == 1 &&
        mcu_.tryLookupCommand(oldcmd).has_value()) {
        std::snprintf(buf, sizeof(buf),
                      "query_analog_in oid=%d clock=%lld sample_ticks=%lld"
                      " sample_count=%d rest_ticks=%lld"
                      " min_value=%d max_value=%d range_check_count=%d",
                      *oid_, static_cast<long long>(clock),
                      static_cast<long long>(sampleTicks), sampleCount_,
                      static_cast<long long>(reportClock_), minSample,
                      maxSample, rangeCheckCount_);
        mcu_.addConfigCmd(buf, true);
        responseHandle_ = mcu_.registerSerialResponse(
            [this](const ResponseParams& p) { handleOldAnalogInState(p); },
            "analog_in_state oid=%c next_clock=%u value=%hu",
            static_cast<uint8_t>(*oid_));
        return;
    }
    constexpr int kBytesPerSample = 2;
    const int bytesPerReport = batchNum_ * kBytesPerSample;
    std::snprintf(buf, sizeof(buf),
                  "query_analog_in oid=%d clock=%lld sample_ticks=%lld"
                  " sample_count=%d rest_ticks=%lld bytes_per_report=%d"
                  " min_value=%d max_value=%d range_check_count=%d",
                  *oid_, static_cast<long long>(clock),
                  static_cast<long long>(sampleTicks), sampleCount_,
                  static_cast<long long>(reportClock_), bytesPerReport,
                  minSample, maxSample, rangeCheckCount_);
    mcu_.addConfigCmd(buf, true);
    responseHandle_ = mcu_.registerSerialResponse(
        [this](const ResponseParams& p) { handleAnalogInState(p); },
        "analog_in_state oid=%c next_clock=%u values=%*s",
        static_cast<uint8_t>(*oid_));
}

void MCUAdc::handleOldAnalogInState(const ResponseParams& params)
{
    const double lastValue =
        static_cast<double>(paramInt(params, "value")) * invMaxAdc_;
    const int64_t nextClock =
        mcu_.clock32ToClock64(
            static_cast<uint32_t>(paramInt(params, "next_clock")));
    const int64_t lastReadClock = nextClock - reportClock_;
    const double lastReadTime = mcu_.clockToPrintTime(lastReadClock);
    lastState_ = {lastReadTime, lastValue};
    if (callback_)
        callback_({{lastReadTime, lastValue}});
}

void MCUAdc::handleAnalogInState(const ResponseParams& params)
{
    const std::string raw = paramBytes(params, "values");
    const size_t num = raw.size() / 2;
    const int64_t nextClock =
        mcu_.clock32ToClock64(
            static_cast<uint32_t>(paramInt(params, "next_clock")));
    std::vector<AdcSample> samples;
    samples.reserve(num);
    for (size_t i = 0; i < num; ++i) {
        // Upstream struct.Struct('<H').unpack_from — explicit LE u16.
        const uint16_t v = static_cast<uint16_t>(
            static_cast<unsigned char>(raw[i * 2]) |
            (static_cast<uint16_t>(
                 static_cast<unsigned char>(raw[i * 2 + 1]))
             << 8));
        const int64_t lastReadClock =
            nextClock - static_cast<int64_t>(num - i) * reportClock_;
        const double readTime = mcu_.clockToPrintTime(lastReadClock);
        samples.emplace_back(readTime,
                             static_cast<double>(v) * invMaxAdc_);
    }
    if (!samples.empty())
        lastState_ = samples.back();
    if (callback_)
        callback_(samples);
}

} // namespace tether::klipper::host
