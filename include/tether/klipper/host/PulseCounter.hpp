#pragma once

/**
 * @file PulseCounter.hpp
 * @brief Master port of upstream klippy/extras/pulse_counter.py (pinned
 *        Klipper commit ce7002b): MCU_counter (config_counter +
 *        query_counter MCU commands with counter_state serial responses)
 *        and FrequencyCounter (edge-rate derivation used by fan
 *        tachometers).
 */

#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include "tether/klipper/host/McuCommands.hpp"
#include "tether/klipper/host/PrinterObject.hpp"

namespace tether::klipper::host {

class Mcu;
class Printer;

/// Upstream pulse_counter.MCU_counter.
class McuCounter {
public:
    /**
     * @param printer Owning printer (provides 'pins' and the MCU).
     * @param pinDesc Raw pin description ('[^~] [!] [chip:]pin').
     * @param sampleTime Seconds between counter_state samples.
     * @param pollTime MCU-side poll interval in seconds.
     */
    McuCounter(Printer& printer, const std::string& pinDesc,
               double sampleTime, double pollTime);
    ~McuCounter() = default;

    McuCounter(const McuCounter&) = delete;
    McuCounter& operator=(const McuCounter&) = delete;

    /// Upstream setup_callback — cb(time, count, count_time) invoked on
    /// every counter_state response (period ~sample_time).
    void setupCallback(
        std::function<void(double, int64_t, double)> cb)
    {
        callback_ = std::move(cb);
    }

private:
    /// Upstream build_config (registered as MCU config callback).
    void buildConfig();
    /// Upstream _handle_counter_state.
    void handleCounterState(const ResponseParams& params);

    Mcu* mcu_ = nullptr;
    int oid_ = 0;
    std::string pin_;
    int pullup_ = 0;
    double pollTime_ = 0.;
    int64_t pollTicks_ = 0;
    double sampleTime_ = 0.;
    std::function<void(double, int64_t, double)> callback_;
    int64_t lastCount_ = 0;
    std::shared_ptr<AsyncResponseHandle> responseHandle_;
};

/// Upstream pulse_counter.FrequencyCounter.
class FrequencyCounter {
public:
    FrequencyCounter(Printer& printer, const std::string& pinDesc,
                     double sampleTime, double pollTime);

    /// Upstream get_frequency (edges/second; 0 until the first delta).
    double getFrequency() const { return freq_; }

    /// Upstream _callback hook: cb(time, frequency).
    void setupCallback(std::function<void(double, double)> cb)
    {
        callback_ = std::move(cb);
    }

private:
    /// Upstream _counter_callback.
    void counterCallback(double time, int64_t count, double countTime);

    std::unique_ptr<McuCounter> counter_;
    std::function<void(double, double)> callback_;
    bool hasLastTime_ = false;
    double lastTime_ = 0.;
    int64_t lastCount_ = 0;
    double freq_ = 0.;
};

} // namespace tether::klipper::host
