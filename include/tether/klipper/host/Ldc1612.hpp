#pragma once

/**
 * @file Ldc1612.hpp
 * @brief KLIPPY-065 — master port of klippy/extras/ldc1612.py
 *        (pinned Klipper commit ce7002bedf37e938bb483572949f3703ac6476cb).
 *
 * TI LDC1612 inductive-sensing ADC, used by probe_eddy_current.py for
 * eddy-current proximity probing.  Upstream has no load_config — the
 * object is constructed by the probe module with its own config section
 * and an optional calibration helper.
 *
 * Upstream's blocking i2c_read/i2c_write calls become coroutines
 * (Task<...>); _start_measurements / LDC_CALIBRATE_DRIVE_CURRENT bodies
 * are reactor Tasks dispatched through advRunGuarded.
 */

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/BulkSensor.hpp"
#include "tether/klipper/host/McuI2c.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class Mcu;
class Printer;

/// Upstream ldc1612 constants.
inline constexpr int kLdc1612Addr = 0x2a;
inline constexpr int kLdc1612DefaultFreq = 12000000;
inline constexpr double kLdc1612SettleTime = 0.005;
inline constexpr int kLdc1612DriveCur = 15;
inline constexpr int kLdc1612Deglitch = 0x05; // 10 Mhz
inline constexpr double kLdc1612BatchUpdates = 0.100;

inline constexpr int kLdc1612ManufId = 0x5449;
inline constexpr int kLdc1612DevId = 0x3055;

inline constexpr int kLdcRegRCount0 = 0x08;
inline constexpr int kLdcRegOffset0 = 0x0c;
inline constexpr int kLdcRegSettleCount0 = 0x10;
inline constexpr int kLdcRegClockDividers0 = 0x14;
inline constexpr int kLdcRegErrorConfig = 0x19;
inline constexpr int kLdcRegConfig = 0x1a;
inline constexpr int kLdcRegMuxConfig = 0x1b;
inline constexpr int kLdcRegDriveCurrent0 = 0x1e;
inline constexpr int kLdcRegManufacturerId = 0x7e;
inline constexpr int kLdcRegDeviceId = 0x7f;

///
/// Upstream `calibration` duck type passed to LDC1612 by
/// probe_eddy_current (EddyCurrentCalibration).  samples are BulkSample
/// rows whose values are {frequency, z} after _convert_samples.
///
class Ldc1612Calibration {
public:
    virtual ~Ldc1612Calibration() = default;
    /// Upstream get_calibration -> (cal_freqs, cal_zpos).
    virtual std::pair<std::vector<double>, std::vector<double>>
    getCalibration() const = 0;
    /// Upstream apply_calibration(samples).
    virtual void applyCalibration(std::vector<BulkSample>& samples) = 0;
};

///
/// Upstream ldc1612.LDC1612 — bulk-sampled LDC1612 frequency sensor.
/// Satisfies the load-cell-style sensor duck type (getMcu /
/// setupTriggerAnalog / getSamplesPerSecond / lookupSensorError /
/// addClient / getStatus) used by probe_eddy_current.
///
class Ldc1612 {
public:
    Ldc1612(ConfigWrapper& config, Ldc1612Calibration* calibration = nullptr);
    ~Ldc1612() = default;

    /// Upstream DriveCurrentCalibrate.cmd_LDC_CALIBRATE (coroutine).
    Task<void> cmdCalibrateDriveCurrent(
        std::shared_ptr<GcodeCommand> gcmd);

    Ldc1612(const Ldc1612&) = delete;
    Ldc1612& operator=(const Ldc1612&) = delete;

    // -- sensor duck type ---------------------------------------------------
    Mcu* getMcu() { return mcu_; }
    void setupTriggerAnalog(int triggerAnalogOid);
    double getSamplesPerSecond() const { return dataRate_; }
    std::string lookupSensorError(int errorCode);
    void addClient(BatchBulkHelper::ClientCallback cb) {
        batchBulk_.addClient(std::move(cb));
    }
    bool hasGetStatus() const { return true; }
    StatusMap getStatus(double eventtime);

    // -- register access (coroutine forms of upstream read_reg/set_reg) ---
    Task<int> readReg(int reg);
    Task<void> setReg(int reg, int val, int64_t minClock = 0);

    // -- conversions ---------------------------------------------------------
    double convertRawToFrequency(int64_t rawValue) const {
        return rawValue * freqConv_;
    }
    int64_t convertFrequencyToRaw(double freq) const {
        return static_cast<int64_t>(freq / freqConv_ + 0.5);
    }

    /// Upstream get_drive_current (via DriveCurrentCalibrate).
    int getDriveCurrent() const { return driveCur_; }

    const std::string& getName() const { return name_; }
    McuI2c* getI2c() const { return i2c_.get(); }

private:
    void buildConfig();
    Task<void> startMeasurements();
    Task<void> finishMeasurements();
    Task<StatusMap> processBatch(double eventtime);
    /// Upstream _convert_samples — mutates samples in place into
    /// (time, freq, z=999.9) rows, logging dedup'd range errors.
    void convertSamples(std::vector<BulkSample>& samples);

    Printer* printer_ = nullptr;
    std::string configName_;
    std::string name_;
    Ldc1612Calibration* calibration_ = nullptr;
    double dataRate_ = 400.;
    int lastErrorCount_ = 0;
    int clockFreq_ = kLdc1612DefaultFreq;
    int sensorDiv_ = 0;
    double freqConv_ = 0.;

    std::shared_ptr<McuI2c> i2c_;
    Mcu* mcu_ = nullptr;
    int oid_ = 0;
    std::map<int, std::string> sensorErrors_;

    std::unique_ptr<FixedFreqReader> ffreader_;
    BatchBulkHelper batchBulk_;
    std::optional<McuCommand> queryLdc1612Cmd_;

    int driveCur_ = kLdc1612DriveCur;

    /// Keeps the LDC_CALIBRATE_DRIVE_CURRENT coroutine alive.
    std::vector<Task<void>> pendingTasks_;
};

} // namespace tether::klipper::host
