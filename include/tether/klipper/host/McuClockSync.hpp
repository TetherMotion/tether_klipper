#pragma once

/**
 * @file McuClockSync.hpp
 * @brief MCU clock synchronisation (KLIPPY-021/022), porting
 * klippy/clocksync.py: host-mono <-> MCU clock regression, best-RTT
 * tracking, periodic get_clock queries, and SecondarySync multi-MCU
 * calibration.
 */

#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

#include <cstdint>
#include <memory>
#include <optional>
#include <string>

namespace tether::klipper::host {

class McuSerial;

/**
 * @brief Host-mono <-> MCU clock estimate (KLIPPY-022), porting
 * klippy/chelper/msgblock.{h,c} 'struct clock_estimate': a linear map
 * between reactor monotonic time and the MCU's 64-bit clock, fed by
 * clocksync samples via McuSerial::setClockEst. Used by the serial
 * queue for minclock/reqclock send scheduling and by trdispatch for
 * cross-MCU time comparisons.
 */
struct ClockEstimate {
    int64_t convClock = 0;   ///< MCU clock at convTime
    double convTime = 0.;    ///< host monotonic time at convClock
    double estFreq = 1.;     ///< MCU clock ticks per second
};

/// msgblock.c clock_to_time: host time at which the MCU clock reaches @p clock.
inline double clockToTime(const ClockEstimate& ce, int64_t clock)
{
    return ce.convTime + static_cast<double>(clock - ce.convClock) / ce.estFreq;
}

/// msgblock.c clock_from_time: MCU clock at host time @p time (rounded).
inline int64_t clockFromTime(const ClockEstimate& ce, double time)
{
    return static_cast<int64_t>(
               (time - ce.convTime) * ce.estFreq + 0.5) +
           ce.convClock;
}

/**
 * @brief msgblock.c clock_from_clock32: extend a 32-bit MCU clock to the
 * 64-bit domain by adding the signed wraparound delta from @p lastClock
 * (the most recent 64-bit estimate, typically clockFromTime(now)).
 */
inline int64_t clockFromClock32(int64_t lastClock, uint32_t clock32)
{
    return lastClock + static_cast<int32_t>(
                          static_cast<uint64_t>(clock32) -
                          static_cast<uint64_t>(lastClock));
}

class McuClockSync {
public:
    explicit McuClockSync(Reactor& reactor);
    virtual ~McuClockSync() = default;

    /**
     * @brief Upstream connect(): query get_uptime, run 8 get_clock
     * exchanges to seed the regression, register the 'clock' handler and
     * start the periodic .9839s get_clock timer. Fully asynchronous —
     * completion is observable via isActive()/stats().
     */
    virtual void connect(McuSerial& serial);
    /// Upstream connect_file (debug output mode).
    virtual void connectFile(McuSerial& serial, bool pace = false);

    // -- clock frequency conversions (print_time domain) --------------------
    virtual int64_t printTimeToClock(double printTime) const;
    virtual double clockToPrintTime(int64_t clock) const;

    // -- system time conversions ----------------------------------------------
    /// MCU clock ticks at @p eventtime (host monotonic seconds).
    virtual int64_t getClock(double eventtime) const;
    /// Host monotonic time at which the MCU clock reaches @p reqclock.
    virtual double estimateClockSystime(int64_t reqclock) const;
    virtual double estimatedPrintTime(double eventtime) const;

    // -- misc ------------------------------------------------------------------
    virtual int64_t clock32ToClock64(uint32_t clock32) const;
    virtual bool isActive() const { return queriesPending_ <= 4; }
    /// True once the connect sequence finished (upstream returns from
    /// ClockSync.connect): periodic get_clock timer registered.
    bool connectFinished() const { return static_cast<bool>(clockTimer_); }
    virtual std::string dumpDebug() const;
    virtual std::string stats() const;
    /// Upstream calibrate_clock(print_time, eventtime).
    virtual std::pair<double, double> calibrateClock(double printTime,
                                                     double eventtime);

    double mcuFreq() const { return mcuFreq_; }
    /// Upstream clock_est tuple accessors (sample_time, clock, freq).
    double estSampleTime() const { return estSampleTime_; }
    double estClock() const { return estClock_; }
    double estFreq() const { return estFreq_; }

protected:
    Reactor& reactor_;
    McuSerial* serial_ = nullptr;

    // Regression state (updated on reactor thread).
    double timeAvg_ = 0., timeVariance_ = 0.;
    double clockAvg_ = 0., clockCovariance_ = 0.;
    double predictionVariance_ = 0.;
    double lastPredictionTime_ = 0.;
    double minHalfRtt_ = 999999999.9;
    double minRttTime_ = 0.;
    // clock_est = (sample_time, clock, freq)
    double estSampleTime_ = 0., estClock_ = 0., estFreq_ = 0.;

    int queriesPending_ = 0;
    uint64_t lastClock_ = 0;   // 64-bit extended MCU clock
    double mcuFreq_ = 1.;

    TimerHandle clockTimer_;
    uint32_t clockCmdQueue_ = 0;

    virtual void getClockEvent(double eventtime);
    bool updateRegression(double sentTime, int64_t clock);
    void updateBestRtt(double sentTime, double receiveTime);
    /// Upstream _handle_clock — invoked for each 'clock' response.
    virtual void handleClock(const StatusMap& params);

    // Connect sequencing state.
    int connectSyncCount_ = 0;
    TimerHandle connectStepTimer_;
    void connectStepUptime();
    void connectStepClock();
    void sendConnectGetClock();
    void finishConnect();
    /// Hook run after the connect sequence completes (upstream SecondarySync
    /// computes clock_adj only after ClockSync.connect finishes).
    virtual void onConnectFinished() {}
};

/// Upstream SecondarySync: MCU whose clock is slaved to the primary MCU.
class SecondaryMcuClockSync : public McuClockSync {
public:
    SecondaryMcuClockSync(Reactor& reactor, McuClockSync& mainSync);

    void connect(McuSerial& serial) override;
    void connectFile(McuSerial& serial, bool pace = false) override;
    void onConnectFinished() override;

    int64_t printTimeToClock(double printTime) const override;
    double clockToPrintTime(int64_t clock) const override;
    std::string dumpDebug() const override;
    std::string stats() const override;
    std::pair<double, double> calibrateClock(double printTime,
                                             double eventtime) override;

private:
    McuClockSync& mainSync_;
    double clockAdjOffset_ = 0.;
    double clockAdjFreq_ = 1.;
    double lastSyncTime_ = 0.;
};

} // namespace tether::klipper::host
