#pragma once

/**
 * @file CS1237Sensor.hpp
 * @brief KLIPPY-068 — host port of klippy/extras/cs1237.py
 *        (pinned Klipper commit ce7002bedf37e938bb483572949f3703ac6476cb).
 *
 * Chipsea CS1237 24-bit load-cell ADC.  Upstream exposes
 * CS1237_SENSOR_TYPE = {'cs1237': CS1237} consumed by load_cell.py —
 * there is no load_config registration.  Construct via cs1237Create().
 */

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include "tether/klipper/host/AdcSensorModules.hpp"
#include "tether/klipper/host/BulkSensor.hpp"
#include "tether/klipper/host/McuCommands.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class Mcu;
class Printer;
class Reactor;

/// Upstream cs1237.UPDATE_INTERVAL.
inline constexpr double kCs1237UpdateInterval = 0.10;
inline constexpr int kCs1237BytesPerSample = 4;

///
/// Upstream cs1237.CS1237 — bulk-sampled load-cell sensor.
///
class CS1237Sensor : public IBulkAdcSensor {
public:
    explicit CS1237Sensor(ConfigWrapper& config);
    ~CS1237Sensor() override = default;

    CS1237Sensor(const CS1237Sensor&) = delete;
    CS1237Sensor& operator=(const CS1237Sensor&) = delete;

    // IBulkAdcSensor
    Mcu* getMcu() override { return mcu_; }
    void setupTriggerAnalog(int triggerAnalogOid) override;
    double getSamplesPerSecond() override { return sps_; }
    std::string lookupSensorError(int errorCode) override;

    /// Upstream get_range.
    std::pair<int64_t, int64_t> getRange() const override
    {
        return {-0x800000, 0x7FFFFF};
    }

    /// Upstream get_status(eventtime).
    bool hasGetStatus() const { return true; }
    StatusMap getStatus(double eventtime);

    /// Upstream add_client — pass-through to BatchBulkHelper.
    void addClient(BatchBulkHelper::ClientCallback cb)
    {
        batchBulk_.addClient(std::move(cb));
    }

private:
    void buildConfig();
    Task<void> startMeasurements();
    Task<void> finishMeasurements();
    Task<StatusMap> processBatch(double eventtime);
    /// Upstream _convert_samples — appends [time, raw, scaled] entries,
    /// skipping samples whose top byte is not 0x00/0xff.
    void convertSamples(std::vector<BulkSample>& samples, StatusList& out);

    Printer* printer_ = nullptr;
    std::string name_;
    int lastErrorCount_ = 0;
    int sps_ = 0;
    int chipConfig_ = 0;
    bool referenceOutput_ = true;
    std::string doutPin_, sclkPin_;

    Mcu* mcu_ = nullptr;
    int oid_ = 0;
    std::unique_ptr<FixedFreqReader> ffreader_;
    BatchBulkHelper batchBulk_;
    std::optional<McuCommand> queryCmd_;
    std::map<int64_t, std::string> sensorErrors_;
};

/// Upstream CS1237_SENSOR_TYPE['cs1237'] — used by load_cell.py
/// (load-cell ticket).
std::shared_ptr<CS1237Sensor> cs1237Create(ConfigWrapper& config);

} // namespace tether::klipper::host
