#include "tether/klipper/host/McuDigitalOut.hpp"

#include <cstdio>

#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/Errors.hpp"

namespace tether::klipper::host {

namespace {

/// Integer ParamValue for wire commands.
protocol::ParamValue pi(int64_t v)
{
    protocol::ParamValue pv;
    pv.integer = static_cast<int32_t>(v);
    pv.isInteger = true;
    return pv;
}

} // namespace

MCUDigitalOut::MCUDigitalOut(Mcu& mcu, const PinParams& pinParams)
    : mcu_(mcu)
    , pin_(pinParams.pin)
    , invert_(pinParams.invert)
{
    // Upstream: start_value = shutdown_value = invert.
    startValue_ = shutdownValue_ = invert_ != 0;
    mcu_.registerConfigCallback([this] { buildConfig(); });
}

void MCUDigitalOut::setupStartValue(bool startValue, bool shutdownValue)
{
    startValue_ = (startValue != 0) != (invert_ != 0);
    shutdownValue_ = (shutdownValue != 0) != (invert_ != 0);
}

void MCUDigitalOut::buildConfig()
{
    if (maxDuration_ != 0. && startValue_ != shutdownValue_)
        throw PinError("Pin with max duration must have start"
                       " value equal to shutdown value");
    const int64_t mdurTicks = mcu_.secondsToClock(maxDuration_);
    if (mdurTicks > Mcu::kMaxScheduleTicks)
        throw PinError("Digital pin max duration too large");
    mcu_.requestMoveQueueSlot();
    oid_ = mcu_.createOid();
    char buf[256];
    std::snprintf(buf, sizeof(buf),
                  "config_digital_out oid=%d pin=%s value=%d"
                  " default_value=%d max_duration=%d",
                  *oid_, pin_.c_str(), startValue_ ? 1 : 0,
                  shutdownValue_ ? 1 : 0,
                  static_cast<int>(mdurTicks));
    mcu_.addConfigCmd(buf);
    std::snprintf(buf, sizeof(buf), "update_digital_out oid=%d value=%d",
                  *oid_, startValue_ ? 1 : 0);
    mcu_.addConfigCmd(buf, false, true);
    const auto cmdQueue = mcu_.allocCommandQueue();
    setCmd_ = mcu_.lookupCommand(
        "queue_digital_out oid=%c clock=%u on_ticks=%u", cmdQueue);
}

void MCUDigitalOut::setDigital(double printTime, bool value)
{
    if (!setCmd_)
        return; // before config finalization — upstream _set_cmd is None
    const int64_t clock = mcu_.printTimeToClock(printTime);
    const int onTicks = (value != 0) != (invert_ != 0) ? 1 : 0;
    setCmd_->send({pi(*oid_), pi(clock), pi(onTicks)}, lastClock_, clock);
    lastClock_ = clock;
}

} // namespace tether::klipper::host
