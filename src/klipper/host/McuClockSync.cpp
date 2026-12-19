/**
 * @file McuClockSync.cpp
 * @brief KLIPPY-021/022 — clocksync.py port.
 */

#include "tether/klipper/host/McuClockSync.hpp"
#include "tether/klipper/host/McuSerial.hpp"
#include "tether/klipper/host/Errors.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace tether::klipper::host {

namespace {

constexpr double kRttAge = 0.000010 / (60.0 * 60.0);
constexpr double kDecay = 1.0 / 30.0;
constexpr double kTransmitExtra = 0.001;
constexpr double kClockQueryInterval = 0.9839;

/// Read a numeric StatusValue as double (int or double leaf).
double asDouble(const StatusValue& v, double fallback = 0.0)
{
    if (const auto* d = std::get_if<double>(&v.data))
        return *d;
    if (const auto* i = std::get_if<int64_t>(&v.data))
        return static_cast<double>(*i);
    return fallback;
}

} // namespace

// ---------------------------------------------------------------------------
// ClockSync
// ---------------------------------------------------------------------------

McuClockSync::McuClockSync(Reactor& reactor) : reactor_(reactor) {}

void McuClockSync::connect(McuSerial& serial)
{
    serial_ = &serial;
    mcuFreq_ = serial.getConstantFloat("CLOCK_FREQ");
    connectSyncCount_ = 0;
    if (connectStepTimer_) {
        reactor_.unregisterTimer(connectStepTimer_);
        connectStepTimer_.reset();
    }
    connectStepUptime();
}

void McuClockSync::connectFile(McuSerial& serial, bool pace)
{
    serial_ = &serial;
    mcuFreq_ = serial.getConstantFloat("CLOCK_FREQ");
    estSampleTime_ = 0.;
    estClock_ = 0.;
    estFreq_ = pace ? mcuFreq_ : 1000000000000.;
    serial.setClockEst(estFreq_, reactor_.monotonic(), 0);
}

void McuClockSync::connectStepUptime()
{
    // Upstream: params = serial.send_with_response('get_uptime','uptime')
    serial_->sendWithResponseCb(
        "get_uptime", "uptime",
        [this](const ResponseParams& params) {
            if (params.items.empty())
                throw McuError("Unable to obtain 'uptime' response");
            // 'high'/'clock' are %u (uint32) params: mask to 32 bits so a
            // sign-extended decode of values >= 2^31 cannot poison
            // lastClock_ (same masking the get_clock path applies below).
            const uint64_t high = static_cast<uint64_t>(
                static_cast<uint32_t>(asDouble(params.items.at("high"))));
            const uint64_t low = static_cast<uint64_t>(
                static_cast<uint32_t>(asDouble(params.items.at("clock"))));
            lastClock_ = (high << 32) | low;
            clockAvg_ = static_cast<double>(lastClock_);
            timeAvg_ = asDouble(params.items.at("#sent_time"));
            estSampleTime_ = timeAvg_;
            estClock_ = clockAvg_;
            estFreq_ = mcuFreq_;
            predictionVariance_ = std::pow(0.001 * mcuFreq_, 2);
            connectStepClock();
        },
        {}, 5);
}

void McuClockSync::connectStepClock()
{
    if (connectSyncCount_ >= 8) {
        finishConnect();
        return;
    }
    // Upstream reactor.pause(+0.050) before each get_clock exchange so the
    // 8 regression seeds span ~400ms; firing them back-to-back would seed
    // time_variance on a ~0ms window and produce a noisy initial freq.
    connectStepTimer_ = reactor_.registerTimer(
        [this](double) {
            connectStepTimer_.reset();
            sendConnectGetClock();
            return Reactor::NEVER;
        },
        reactor_.monotonic() + 0.050);
}

void McuClockSync::sendConnectGetClock()
{
    ++connectSyncCount_;
    lastPredictionTime_ = -9999.;
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[clocksync] get_clock #%d send\n",
                     connectSyncCount_);
    serial_->sendWithResponseCb(
        "get_clock", "clock",
        [this](const ResponseParams& params) {
            if (getenv("HOMING_DEBUG"))
                std::fprintf(stderr,
                             "[clocksync] get_clock #%d resp items=%zu\n",
                             connectSyncCount_, params.items.size());
            if (params.items.empty())
                throw McuError("Unable to obtain 'clock' response");
            handleClock(params);
            connectStepClock();
        },
        {}, 5);
}

void McuClockSync::finishConnect()
{
    // Upstream: get_clock_cmd = create_command('get_clock');
    // cmd_queue = alloc_command_queue(); register_response(_handle_clock,
    // 'clock'); update_timer(NOW).
    clockCmdQueue_ = serial_->allocCommandQueue();
    serial_->registerResponse(
        [this](const ResponseParams& p) { handleClock(p); }, "clock");
    clockTimer_ = reactor_.registerTimer(
        [this](double t) {
            getClockEvent(t);
            return t + kClockQueryInterval;
        },
        reactor_.monotonic());
    onConnectFinished();
}

void McuClockSync::getClockEvent(double eventtime)
{
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[clocksync] getClockEvent t=%.3f\n",
                     eventtime);
    // Upstream raw_send(get_clock_cmd, 0, 0, cmd_queue) then
    // queries_pending += 1; tag the send so the matching 'clock'
    // response carries '#sent_time'.
    serial_->tagNextResponse("clock");
    serial_->send("get_clock", {}, 0, 0, clockCmdQueue_);
    ++queriesPending_;
    reactor_.updateTimer(clockTimer_, eventtime + kClockQueryInterval);
}

bool McuClockSync::updateRegression(double sentTime, int64_t clock)
{
    const double oldFreq = estFreq_;
    const double expClock =
        (sentTime - timeAvg_) * oldFreq + clockAvg_;
    const double clockDiff2 = std::pow(clock - expClock, 2);
    if (clockDiff2 > 25. * predictionVariance_ &&
        clockDiff2 > std::pow(0.000500 * mcuFreq_, 2)) {
        if (clock > expClock && sentTime < lastPredictionTime_ + 10.) {
            return false;
        }
        predictionVariance_ = std::pow(0.001 * mcuFreq_, 2);
    } else {
        lastPredictionTime_ = sentTime;
        predictionVariance_ = (1. - kDecay) *
            (predictionVariance_ + clockDiff2 * kDecay);
    }
    const double diffSent = sentTime - timeAvg_;
    timeAvg_ += kDecay * diffSent;
    timeVariance_ = (1. - kDecay) *
        (timeVariance_ + diffSent * diffSent * kDecay);
    const double diffClock = clock - clockAvg_;
    clockAvg_ += kDecay * diffClock;
    clockCovariance_ = (1. - kDecay) *
        (clockCovariance_ + diffSent * diffClock * kDecay);
    return true;
}

void McuClockSync::updateBestRtt(double sentTime, double receiveTime)
{
    const double halfRtt = 0.5 * (receiveTime - sentTime);
    const double agedRtt = (sentTime - minRttTime_) * kRttAge;
    if (halfRtt < minHalfRtt_ + agedRtt) {
        minHalfRtt_ = halfRtt;
        minRttTime_ = sentTime;
    }
}

void McuClockSync::handleClock(const StatusMap& params)
{
    queriesPending_ = 0;
    // Extend clock to 64bit.
    const uint32_t clock32 = static_cast<uint32_t>(
        asDouble(params.items.at("clock")));
    const uint32_t last32 = static_cast<uint32_t>(lastClock_);
    const uint32_t delta = clock32 - last32;
    lastClock_ = lastClock_ + delta;
    const int64_t clock = static_cast<int64_t>(lastClock_);

    const double sentTime =
        asDouble(params.items.at("#sent_time"), -1.0);
    const double receiveTime =
        asDouble(params.items.at("#receive_time"), 0.0);
    if (sentTime <= 0.)
        return; // unknown sent_time (retransmit) — upstream early-out

    // Upstream updates min_half_rtt for every valid sent_time sample
    // BEFORE the outlier filter — rejected samples still count.
    updateBestRtt(sentTime, receiveTime);

    if (!updateRegression(sentTime, clock))
        return; // outlier

    const double newFreq = clockCovariance_ / timeVariance_;
    const double predStddev = std::sqrt(predictionVariance_);
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr,
                     "[clocksync] handleClock clock=%lld sent=%.4f"
                     " recv=%.4f newFreq=%.1f estFreq=%.1f\n",
                     (long long)clock, sentTime, receiveTime, newFreq,
                     estFreq_);
    serial_->setClockEst(newFreq, timeAvg_ + kTransmitExtra,
                         static_cast<int64_t>(clockAvg_ - 3. * predStddev));
    estSampleTime_ = timeAvg_ + minHalfRtt_;
    estClock_ = clockAvg_;
    estFreq_ = newFreq;
}

// -- conversions ----------------------------------------------------------------

int64_t McuClockSync::printTimeToClock(double printTime) const
{
    return static_cast<int64_t>(printTime * mcuFreq_);
}

double McuClockSync::clockToPrintTime(int64_t clock) const
{
    return static_cast<double>(clock) / mcuFreq_;
}

int64_t McuClockSync::getClock(double eventtime) const
{
    return static_cast<int64_t>(
        estClock_ + (eventtime - estSampleTime_) * estFreq_);
}

double McuClockSync::estimateClockSystime(int64_t reqclock) const
{
    return (static_cast<double>(reqclock) - estClock_) / estFreq_ +
           estSampleTime_;
}

double McuClockSync::estimatedPrintTime(double eventtime) const
{
    return clockToPrintTime(getClock(eventtime));
}

int64_t McuClockSync::clock32ToClock64(uint32_t clock32) const
{
    // Upstream clocksync.py: 32-bit wraparound delta sign-extended from
    // bit 31 (diff -= (diff & 0x80000000) << 1).
    const uint32_t last32 = static_cast<uint32_t>(lastClock_);
    int64_t diff = static_cast<int64_t>(clock32 - last32);
    diff -= (diff & 0x80000000LL) << 1;
    return static_cast<int64_t>(lastClock_) + diff;
}

std::string McuClockSync::dumpDebug() const
{
    char buf[512];
    std::snprintf(buf, sizeof(buf),
                  "clocksync state: mcu_freq=%d last_clock=%llu"
                  " clock_est=(%.3f %d %.3f) min_half_rtt=%.6f"
                  " min_rtt_time=%.3f time_avg=%.3f(%.3f)"
                  " clock_avg=%.3f(%.3f) pred_variance=%.3f",
                  static_cast<int>(mcuFreq_),
                  static_cast<unsigned long long>(lastClock_),
                  estSampleTime_, static_cast<int>(estClock_), estFreq_,
                  minHalfRtt_, minRttTime_,
                  timeAvg_, timeVariance_, clockAvg_, clockCovariance_,
                  predictionVariance_);
    return buf;
}

std::string McuClockSync::stats() const
{
    char buf[64];
    std::snprintf(buf, sizeof(buf), "freq=%d", static_cast<int>(estFreq_));
    return buf;
}

std::pair<double, double> McuClockSync::calibrateClock(double,
                                                    double)
{
    return {0., mcuFreq_};
}

// ---------------------------------------------------------------------------
// SecondarySync
// ---------------------------------------------------------------------------

SecondaryMcuClockSync::SecondaryMcuClockSync(Reactor& reactor,
                                             McuClockSync& mainSync)
    : McuClockSync(reactor), mainSync_(mainSync) {}

void SecondaryMcuClockSync::connect(McuSerial& serial)
{
    McuClockSync::connect(serial);
    // Upstream sets clock_adj=(0, mcu_freq) here and computes the real
    // offset in calibrate_clock AFTER ClockSync.connect's synchronous
    // regression completes. master's connect is async, so the offset
    // computation is deferred to onConnectFinished().
    clockAdjOffset_ = 0.;
    clockAdjFreq_ = mcuFreq_;
}

void SecondaryMcuClockSync::onConnectFinished()
{
    const double curtime = reactor_.monotonic();
    const double mainPrintTime = mainSync_.estimatedPrintTime(curtime);
    const double localPrintTime = estimatedPrintTime(curtime);
    clockAdjOffset_ = mainPrintTime - localPrintTime;
    clockAdjFreq_ = mcuFreq_;
    calibrateClock(0., curtime);
}

void SecondaryMcuClockSync::connectFile(McuSerial& serial, bool pace)
{
    McuClockSync::connectFile(serial, pace);
    clockAdjOffset_ = 0.;
    clockAdjFreq_ = mcuFreq_;
}

int64_t SecondaryMcuClockSync::printTimeToClock(double printTime) const
{
    return static_cast<int64_t>(
        (printTime - clockAdjOffset_) * clockAdjFreq_);
}

double SecondaryMcuClockSync::clockToPrintTime(int64_t clock) const
{
    return static_cast<double>(clock) / clockAdjFreq_ + clockAdjOffset_;
}

std::string SecondaryMcuClockSync::dumpDebug() const
{
    char buf[640];
    std::snprintf(buf, sizeof(buf), "%s clock_adj=(%.3f %.3f)",
                  McuClockSync::dumpDebug().c_str(), clockAdjOffset_,
                  clockAdjFreq_);
    return buf;
}

std::string SecondaryMcuClockSync::stats() const
{
    char buf[96];
    std::snprintf(buf, sizeof(buf), "%s adj=%d",
                  McuClockSync::stats().c_str(),
                  static_cast<int>(clockAdjFreq_));
    return buf;
}

std::pair<double, double> SecondaryMcuClockSync::calibrateClock(
    double printTime, double eventtime)
{
    // Upstream math, verbatim.
    const double serTime = mainSync_.estSampleTime();
    const double serClock = mainSync_.estClock();
    const double serFreq = mainSync_.estFreq();
    const double mainMcuFreq = mainSync_.mcuFreq();
    const double estMainClock =
        (eventtime - serTime) * serFreq + serClock;
    const double estPrintTime = estMainClock / mainMcuFreq;

    const double sync1PrintTime =
        std::max(printTime, estPrintTime);
    const double sync2PrintTime = std::max(
        {sync1PrintTime + 4., lastSyncTime_,
         printTime + 2.5 * (printTime - estPrintTime)});

    const double sync2MainClock = sync2PrintTime * mainMcuFreq;
    const double sync2SysTime =
        serTime + (sync2MainClock - serClock) / serFreq;

    const int64_t sync1Clock = printTimeToClock(sync1PrintTime);
    const int64_t sync2Clock = getClock(sync2SysTime);
    const double adjustedFreq =
        (sync2Clock - sync1Clock) / (sync2PrintTime - sync1PrintTime);
    const double adjustedOffset =
        sync1PrintTime - sync1Clock / adjustedFreq;

    clockAdjOffset_ = adjustedOffset;
    clockAdjFreq_ = adjustedFreq;
    lastSyncTime_ = sync2PrintTime;
    return {clockAdjOffset_, clockAdjFreq_};
}

} // namespace tether::klipper::host
