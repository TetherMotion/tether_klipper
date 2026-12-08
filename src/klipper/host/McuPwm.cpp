#include "tether/klipper/host/McuPwm.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Reactor.hpp"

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

/// Upstream pins.error equivalent for pin setup failures.
[[noreturn]] void pinError(const std::string& msg)
{
    throw PinError(msg);
}

} // namespace

MCUPwm::MCUPwm(Mcu& mcu, const PinParams& pinParams)
    : PrinterObject(mcu.printer())
    , mcu_(mcu)
    , pin_(pinParams.pin)
    , invert_(pinParams.invert)
{
    // Upstream: self._start_value = self._shutdown_value = float(invert).
    startValue_ = shutdownValue_ = static_cast<double>(invert_ != 0 ? 1 : 0);
    mcu_.registerConfigCallback([this] { buildConfig(); });
}

void MCUPwm::setupCycleTime(double cycleTime, bool hardwarePwm)
{
    cycleTime_ = cycleTime;
    hardwarePwm_ = hardwarePwm;
}

void MCUPwm::setupStartValue(double startValue, double shutdownValue)
{
    if (invert_) {
        startValue = 1. - startValue;
        shutdownValue = 1. - shutdownValue;
    }
    startValue_ = std::max(0., std::min(1., startValue));
    shutdownValue_ = std::max(0., std::min(1., shutdownValue));
    lastValue_ = startValue_;
}

void MCUPwm::buildConfig()
{
    if (maxDuration_ != 0. && startValue_ != shutdownValue_)
        pinError("Pin with max duration must have start"
                 " value equal to shutdown value");
    const int64_t cycleTicks = mcu_.secondsToClock(cycleTime_);
    const int64_t mdurTicks = mcu_.secondsToClock(maxDuration_);
    // Upstream computes _last_clock from the printer reactor time mapped
    // through the MCU clock estimate.
    double curtime = 0.;
    if (Printer* printer = mcu_.printer())
        curtime = printer->reactor().monotonic();
    const double printtime = mcu_.estimatedPrintTime(curtime);
    lastClock_ = mcu_.printTimeToClock(printtime + 0.200);
    if (mdurTicks > Mcu::kMaxScheduleTicks)
        pinError("PWM pin max duration too large");
    if (hardwarePwm_) {
        pwmMax_ = mcu_.serial().getConstantFloat("PWM_MAX");
        mcu_.requestMoveQueueSlot();
        oid_ = mcu_.createOid();
        char buf[512];
        std::snprintf(buf, sizeof(buf),
                      "config_pwm_out oid=%d pin=%s cycle_ticks=%lld"
                      " value=%d default_value=%d max_duration=%lld",
                      *oid_, pin_.c_str(),
                      static_cast<long long>(cycleTicks),
                      static_cast<int>(startValue_ * pwmMax_),
                      static_cast<int>(shutdownValue_ * pwmMax_),
                      static_cast<long long>(mdurTicks));
        mcu_.addConfigCmd(buf);
        const int svalue =
            static_cast<int>(startValue_ * pwmMax_ + 0.5);
        std::snprintf(buf, sizeof(buf),
                      "queue_pwm_out oid=%d clock=%lld value=%d",
                      *oid_, static_cast<long long>(lastClock_), svalue);
        mcu_.addConfigCmd(buf, false, true);
        const auto cmdQueue = mcu_.allocCommandQueue();
        setCmd_ = mcu_.lookupCommand(
            "queue_pwm_out oid=%c clock=%u value=%hu", cmdQueue);
        return;
    }
    // Software PWM
    if (shutdownValue_ != 0. && shutdownValue_ != 1.)
        pinError("shutdown value must be 0.0 or 1.0 on soft pwm");
    if (cycleTicks > Mcu::kMaxScheduleTicks)
        pinError("PWM pin cycle time too large");
    mcu_.requestMoveQueueSlot();
    oid_ = mcu_.createOid();
    char buf[512];
    std::snprintf(buf, sizeof(buf),
                  "config_digital_out oid=%d pin=%s value=%d"
                  " default_value=%d max_duration=%lld",
                  *oid_, pin_.c_str(), startValue_ >= 1.0 ? 1 : 0,
                  shutdownValue_ >= 0.5 ? 1 : 0,
                  static_cast<long long>(mdurTicks));
    mcu_.addConfigCmd(buf);
    std::snprintf(buf, sizeof(buf),
                  "set_digital_out_pwm_cycle oid=%d cycle_ticks=%lld",
                  *oid_, static_cast<long long>(cycleTicks));
    mcu_.addConfigCmd(buf);
    pwmMax_ = static_cast<double>(cycleTicks);
    const int svalue =
        static_cast<int>(startValue_ * cycleTicks + 0.5);
    std::snprintf(buf, sizeof(buf),
                  "queue_digital_out oid=%d clock=%lld on_ticks=%d",
                  *oid_, static_cast<long long>(lastClock_), svalue);
    mcu_.addConfigCmd(buf, true);
    const auto cmdQueue = mcu_.allocCommandQueue();
    setCmd_ = mcu_.lookupCommand(
        "queue_digital_out oid=%c clock=%u on_ticks=%u", cmdQueue);
}

double MCUPwm::nextAlignedPrintTime(double printTime, double allowEarly)
{
    // Filter cases where there is no need to sync anything
    if (hardwarePwm_)
        return printTime;
    if (lastValue_ == 1. || lastValue_ == 0.)
        return printTime;
    // Simplify the calling and allow scheduling slightly earlier
    const double reqPtime =
        printTime - std::min(allowEarly, 0.5 * cycleTime_);
    const int64_t cycleTicks = mcu_.secondsToClock(cycleTime_);
    const int64_t reqClock = mcu_.printTimeToClock(reqPtime);
    const int64_t lastClock = lastClock_;
    const int64_t diff = reqClock - lastClock;
    // Python // floors; replicate with floor division.
    auto floorDiv = [](int64_t a, int64_t b) {
        int64_t q = a / b;
        if (a % b != 0 && ((a < 0) != (b < 0)))
            --q;
        return q;
    };
    const int64_t pulses =
        floorDiv(diff + cycleTicks - 1, cycleTicks);
    const int64_t nextClock = lastClock + pulses * cycleTicks;
    return mcu_.clockToPrintTime(nextClock);
}

void MCUPwm::setPwm(double printTime, double value)
{
    if (invert_)
        value = 1. - value;
    const int64_t v =
        static_cast<int64_t>(std::max(0., std::min(1., value)) * pwmMax_ +
                             0.5);
    const int64_t clock = mcu_.printTimeToClock(printTime);
    if (setCmd_)
        setCmd_->send({pi(*oid_), pi(clock), pi(v)}, lastClock_, clock);
    lastClock_ = clock;
    lastValue_ = value;
}

void MCUPwm::setDigital(double /*printTime*/, double /*value*/)
{
    // Upstream MCU_pwm has no set_digital method.
    throw PinError("pin does not support digital output");
}

} // namespace tether::klipper::host
