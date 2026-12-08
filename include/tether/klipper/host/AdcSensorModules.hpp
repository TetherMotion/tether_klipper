#pragma once

/**
 * @file AdcSensorModules.hpp
 * @brief KLIPPY-063 — host port of the ADC-front-end sensor modules:
 *        klippy/extras/{adc_scaled,ads1220,ads131m0x,ads1x1x}.py
 *        (pinned Klipper commit ce7002bedf37e938bb483572949f3703ac6476cb).
 *
 *  - adc_scaled.py  — [adc_scaled NAME] chip that rescales MCU ADC
 *                     readings by measured VREF/VSSA (PrinterADCScaled +
 *                     MCU_scaled_adc pin objects).
 *  - ads1220.py     — ADS1220 24-bit SPI ADC (bulk sensor; instantiated
 *                     by load_cell.py upstream — no module registration).
 *  - ads131m0x.py   — ADS131M02/M04 SPI ADCs (same; sensor-type
 *                     factories exposed for the load-cell ticket).
 *  - ads1x1x.py     — [ads1x1x NAME] I2C ADC pin chip (ADS1013/14/15,
 *                     ADS1113/14/15) usable as a thermistor ADC source.
 *
 * Bulk sampling uses the BulkSensor.hpp helpers (bulk_sensor.py port).
 */

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/BulkSensor.hpp"
#include "tether/klipper/host/Heaters.hpp"
#include "tether/klipper/host/McuAdc.hpp"
#include "tether/klipper/host/McuCommands.hpp"
#include "tether/klipper/host/McuI2c.hpp"
#include "tether/klipper/host/McuSpi.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class Mcu;
class McuI2c;
class McuSpi;
class ModuleRegistry;
class Printer;
class Reactor;

// ---------------------------------------------------------------------------
// adc_scaled.py — PrinterADCScaled + MCU_scaled_adc
// ---------------------------------------------------------------------------

/// Upstream adc_scaled constants.
inline constexpr double kAdcScaledSampleTime = 0.001;
inline constexpr int kAdcScaledSampleCount = 8;
inline constexpr double kAdcScaledReportTime = 0.300;

/**
 * @brief Upstream MCU_scaled_adc — wraps an MCU adc pin object and
 * rescales each sample batch by (vref - vssa).  Satisfies AdcPin.
 */
class McuScaledAdc : public AdcPin {
public:
    McuScaledAdc(class PrinterADCScaled& main,
                 AdcPin& inner,
                 const std::shared_ptr<PrinterObject>& innerObj);

    // AdcPin
    void setupAdcSample(double reportTime, double sampleTime = 0.,
                        int sampleCount = 1, int batchNum = 1,
                        double minval = 0., double maxval = 1.,
                        int rangeCheckCount = 0) override
    {
        inner_->setupAdcSample(reportTime, sampleTime, sampleCount,
                               batchNum, minval, maxval, rangeCheckCount);
    }
    void setupAdcCallback(AdcSampleCallback cb) override;
    const AdcSample& getLastValue() const override { return lastState_; }
    Mcu* getMcu() const override { return inner_->getMcu(); }

private:
    /// Upstream _handle_callback.
    void handleCallback(const std::vector<AdcSample>& samples);

    PrinterADCScaled* main_ = nullptr;
    AdcPin* inner_ = nullptr;
    /// Keeps the wrapped pin object alive (upstream holds a Python ref).
    std::shared_ptr<PrinterObject> innerObj_;
    AdcSample lastState_{0., 0.};
    AdcSampleCallback callback_;
};

/**
 * @brief Upstream adc_scaled.PrinterADCScaled — '[adc_scaled NAME]'
 * config section; registers itself as pin chip `NAME` and owns the
 * vref/vssa monitoring ADCs.
 */
class PrinterADCScaled : public PrinterObject, public IPinChip {
public:
    explicit PrinterADCScaled(ConfigWrapper& config);

    // IPinChip — upstream setup_pin(pin_type, pin_params).
    std::shared_ptr<PrinterObject> setupPin(
        const std::string& pinType, const PinParams& params) override;

    /// Upstream calc_smooth.
    AdcSample calcSmooth(double readTime, double readValue,
                         const AdcSample& last) const;
    /// Upstream vref_callback / vssa_callback (last sample only).
    void vrefCallback(const std::vector<AdcSample>& samples);
    void vssaCallback(const std::vector<AdcSample>& samples);

    /// Upstream _config_pin — raw 'adc' pin + callback + query_adc entry.
    AdcPin* configPin(ConfigWrapper& config, const std::string& name,
                      AdcSampleCallback cb);

    AdcSample lastVref_{0., 0.};
    AdcSample lastVssa_{0., 0.};
    double invSmoothTime_ = 0.;
    Mcu* mcu_ = nullptr;

private:
    Printer* printer_ = nullptr;
    Reactor* reactor_ = nullptr;
    std::string name_;
    /// Keeps vref/vssa pin objects and scaled pin objects alive
    /// (upstream holds Python references; callers may drop the
    /// shared_ptr returned by setupPin).
    std::vector<std::shared_ptr<PrinterObject>> pinObjects_;
};

// ---------------------------------------------------------------------------
// Shared bulk-sensor ADC interface (ads1220 / ads131m0x duck type)
// ---------------------------------------------------------------------------

/**
 * @brief The sensor-side surface MCU_trigger_analog needs
 * (upstream sensor_inst duck type: get_mcu, setup_trigger_analog,
 * get_samples_per_second, lookup_sensor_error).
 */
class IBulkAdcSensor {
public:
    virtual ~IBulkAdcSensor() = default;
    virtual Mcu* getMcu() = 0;
    /// Upstream sensor.setup_trigger_analog(trigger_analog_oid).
    virtual void setupTriggerAnalog(int triggerAnalogOid) = 0;
    /// Upstream sensor.get_samples_per_second().
    virtual double getSamplesPerSecond() = 0;
    /// Upstream sensor.lookup_sensor_error(error_code).
    virtual std::string lookupSensorError(int errorCode) = 0;
    /// Upstream sensor.get_range() — saturation bounds.
    virtual std::pair<int64_t, int64_t> getRange() const = 0;
};

// ---------------------------------------------------------------------------
// ads1220.py — ADS1220
// ---------------------------------------------------------------------------

/// Upstream ads1220 constants.
inline constexpr int kAds1220BytesPerSample = 4;
inline constexpr double kAds1220UpdateInterval = 0.10;

class ADS1220 : public IBulkAdcSensor {
public:
    explicit ADS1220(ConfigWrapper& config);
    ~ADS1220() override = default;

    // IBulkAdcSensor
    Mcu* getMcu() override { return mcu_; }
    void setupTriggerAnalog(int triggerAnalogOid) override;
    double getSamplesPerSecond() override { return sps_; }
    std::string lookupSensorError(int errorCode) override;

    /// Upstream get_status(eventtime).
    bool hasGetStatus() const { return true; }
    StatusMap getStatus(double eventtime);

    /// Upstream get_range (used by load_cell.py consumers).
    std::pair<int64_t, int64_t> getRange() const override
    {
        return {-0x800000, 0x7FFFFF};
    }

    /// Upstream add_client — pass-through to BatchBulkHelper.
    void addClient(BatchBulkHelper::ClientCallback cb)
    {
        batchBulk_.addClient(std::move(cb));
    }

private:
    // Upstream config/setup helpers (coroutine forms of the upstream
    // blocking spi_transfer calls).
    void buildConfig();
    Task<void> resetChip();
    Task<void> setupChip();
    /// Upstream read_reg — returns response[1:] (empty on fileoutput).
    Task<std::vector<uint8_t>> readRegAsync(int reg, int byteCount);
    void sendCommand(uint8_t cmd);
    /// Upstream write_reg — send + read-back verify.
    Task<void> writeRegAsync(int reg, const std::vector<uint8_t>& registerBytes);

    // Upstream batch lifecycle (_start/_finish/_process_batch).
    Task<void> startMeasurements();
    Task<void> finishMeasurements();
    Task<StatusMap> processBatch(double eventtime);
    /// Upstream _convert_samples — appends [time, raw, scaled] entries
    /// to `out` (upstream mutates the sample tuples in place; the
    /// scaled value is a float so it is emitted directly as status).
    void convertSamples(std::vector<BulkSample>& samples, StatusList& out);

    Printer* printer_ = nullptr;
    Reactor* reactor_ = nullptr;
    std::string name_;
    int lastErrorCount_ = 0;
    int consecutiveFails_ = 0;

    // Chip options (parsed in ctor).
    int gain_ = 0;
    int sps_ = 0;
    bool isTurbo_ = false;
    int mux_ = 0;
    bool pgaBypass_ = false;
    int vref_ = 0;

    std::shared_ptr<McuSpi> spi_;
    Mcu* mcu_ = nullptr;
    int oid_ = 0;
    std::string dataReadyPin_;

    std::unique_ptr<FixedFreqReader> ffreader_;
    BatchBulkHelper batchBulk_;
    std::optional<McuCommand> queryAds1220Cmd_;
};

// ---------------------------------------------------------------------------
// ads131m0x.py — ADS131M02 / ADS131M04
// ---------------------------------------------------------------------------

/// Upstream ads131m0x constants.
inline constexpr int kAds131m0xBytesPerSample = 4;
inline constexpr double kAds131m0xUpdateInterval = 0.100;
inline constexpr double kAds131m0xMinClockFreq = 300000.;
inline constexpr double kAds131m0xMaxClockFreq = 8400000.;
inline constexpr double kAds131m0xNominalClockFreq = 8192000.;
inline constexpr double kAds131m0xMaxSpsDeviation = 0.5;
inline constexpr double kAds131m0xTRegacq = 5e-6;

class ADS131M0X : public IBulkAdcSensor {
public:
    ADS131M0X(ConfigWrapper& config, const std::string& sensorType,
              int numChannels);
    ~ADS131M0X() override = default;

    ADS131M0X(const ADS131M0X&) = delete;
    ADS131M0X& operator=(const ADS131M0X&) = delete;

    // IBulkAdcSensor
    Mcu* getMcu() override { return mcu_; }
    void setupTriggerAnalog(int triggerAnalogOid) override;
    double getSamplesPerSecond() override { return sps_; }
    std::string lookupSensorError(int errorCode) override;

    bool hasGetStatus() const { return true; }
    StatusMap getStatus(double eventtime);

    /// Upstream get_range.
    std::pair<int64_t, int64_t> getRange() const override
    {
        return {-0x800000, 0x7FFFFF};
    }

    void addClient(BatchBulkHelper::ClientCallback cb)
    {
        batchBulk_.addClient(std::move(cb));
    }

private:
    void buildConfig();
    double calcSampleRate(int osr) const;
    Task<void> startMeasurements();
    Task<void> finishMeasurements();
    Task<StatusMap> processBatch(double eventtime);
    void convertSamples(std::vector<BulkSample>& samples, StatusList& out);

    Task<void> resetChip();
    Task<void> setupChip();
    /// Upstream read_reg — RREG frame then NULL_CMD read.
    Task<std::optional<int>> readRegAsync(int reg);
    /// Upstream write_reg — WREG frame (fire-and-forget).
    void writeReg(int reg, int value);
    /// Upstream send_command_16 — returns nullopt on empty response.
    Task<std::optional<int>> sendCommand16Async(uint16_t cmd,
                                              int64_t minClock = 0);
    std::vector<uint8_t> convertToSpiFrame(
        const std::vector<uint16_t>& vals16);

    Printer* printer_ = nullptr;
    Reactor* reactor_ = nullptr;
    std::string name_;
    std::string sensorType_;
    int sensorId_ = 0;
    int lastErrorCount_ = 0;
    int consecutiveFails_ = 0;
    std::map<int, std::string> sensorErrors_;

    int numChannels_ = 0;
    int channel_ = 0;
    double clockFreq_ = 0.;
    int gain_ = 0;
    bool enableGlobalChop_ = false;
    int gcDly_ = 0;
    int osr_ = 0;
    double sps_ = 0.;

    std::shared_ptr<McuSpi> spi_;
    Mcu* mcu_ = nullptr;
    int oid_ = 0;
    std::string dataReadyPin_;

    std::unique_ptr<FixedFreqReader> ffreader_;
    BatchBulkHelper batchBulk_;
    std::optional<McuCommand> queryAds131m0xCmd_;
};

/// Upstream ADS1220_SENSOR_TYPE / ADS131M0X_SENSOR_TYPES factories —
/// used by load_cell.py (load-cell ticket).  Construct via these.
std::shared_ptr<ADS1220> ads1220Create(ConfigWrapper& config);
std::shared_ptr<ADS131M0X> ads131m02Create(ConfigWrapper& config);
std::shared_ptr<ADS131M0X> ads131m04Create(ConfigWrapper& config);

// ---------------------------------------------------------------------------
// ads1x1x.py — ADS1X1X_chip + ADS1X1X_pin
// ---------------------------------------------------------------------------

/// Upstream ADS1X1X constants (register map / config masks).
namespace ads1x1x {
inline constexpr uint16_t kOsMask = 0x8000;
inline constexpr uint16_t kMultiplexerMask = 0x7000;
inline constexpr uint16_t kPgaMask = 0x0E00;
inline constexpr uint16_t kModeMask = 0x0100;
inline constexpr uint16_t kDataRateMask = 0x00E0;
inline constexpr uint16_t kComparatorModeMask = 0x0010;
inline constexpr uint16_t kComparatorPolarityMask = 0x0008;
inline constexpr uint16_t kComparatorLatchingMask = 0x0004;
inline constexpr uint16_t kComparatorQueueMask = 0x0003;

inline constexpr uint16_t kOsSingle = 0x8000;
inline constexpr uint16_t kModeSingle = 0x0100;
inline constexpr uint16_t kModeContinuous = 0x0000;

/// MUX select values keyed by pin name (AIN0..AIN3, DIFF01, ...).
const std::map<std::string, uint16_t>& muxTable();
/// PGA select values keyed by voltage string.
const std::map<std::string, uint16_t>& pgaTable();
/// PGA full-scale volts keyed by masked PGA bits.
const std::map<uint16_t, double>& pgaValueTable();
/// chip type name -> numeric chip id.
int chipTypeId(const std::string& name);
/// address_pin name -> 7-bit address.
int chipAddress(const std::string& name);
/// Whether chip id is an ADS101x (12-bit) vs ADS111x (16-bit).
bool isAds101x(int chip);
bool isAds111x(int chip);
/// Data-rate code -> (samples_per_second, bits) ordered ascending.
const std::vector<std::pair<int, uint16_t>>& sampleRates(bool is101x);
} // namespace ads1x1x

class ADS1X1XChip;

/**
 * @brief Upstream ADS1X1X_pin — per-channel 'adc' pin object produced by
 * ADS1X1XChip::setupPin.  Satisfies AdcPin; samples on a reactor timer
 * through the parent chip (upstream _process_sample).
 */
class ADS1X1XPin : public AdcPin {
public:
    ADS1X1XPin(ADS1X1XChip& chip, uint32_t pcfg);
    ~ADS1X1XPin() override = default;

    // AdcPin
    void setupAdcSample(double reportTime, double sampleTime = 0.,
                        int sampleCount = 1, int batchNum = 1,
                        double minval = 0., double maxval = 1.,
                        int rangeCheckCount = 0) override;
    void setupAdcCallback(AdcSampleCallback cb) override
    {
        callback_ = std::move(cb);
    }
    const AdcSample& getLastValue() const override { return lastState_; }
    Mcu* getMcu() const override { return mcu_; }

    /// Upstream _handle_connect — arm the sample timer.
    void handleConnect();
    /// Upstream _process_sample -> next waketime.
    double processSample(double eventtime);
    /// Upstream check_invalid.
    void checkInvalid();

    ADS1X1XChip* chip() const { return &chip_; }
    uint32_t pcfg() const { return pcfg_; }
    /// Upstream pin.pcfg mutation by handle_report_time_update.
    void setPcfg(uint32_t v) { pcfg_ = v; }
    double reportTime() const { return reportTime_; }
    double minval() const { return minval_; }
    double maxval() const { return maxval_; }
    int rangeCheckCount() const { return rangeCheckCount_; }
    int invalidCount() const { return invalidCount_; }
    void bumpInvalid() { ++invalidCount_; }
    void resetInvalid() { invalidCount_ = 0; }

private:
    /// The sample coroutine (upstream chip.sample + _process_sample).
    Task<void> sampleTask(double eventtime);

    ADS1X1XChip& chip_;
    Mcu* mcu_ = nullptr;
    uint32_t pcfg_ = 0;
    AdcSample lastState_{0., 0.};
    AdcSampleCallback callback_;
    int invalidCount_ = 0;
    double reportTime_ = 0.3;
    double minval_ = 0., maxval_ = 1.;
    int rangeCheckCount_ = 0;
    TimerHandle sampleTimer_;
    /// Keeps the in-flight sampling coroutine alive.
    Task<void> inFlight_;
};

/**
 * @brief Upstream ADS1X1X_chip — '[ads1x1x NAME]' I2C ADC; registers as
 * pin chip NAME and vends ADS1X1XPin objects for 'adc' pins.
 */
class ADS1X1XChip : public PrinterObject, public IPinChip {
public:
    explicit ADS1X1XChip(ConfigWrapper& config);
    ~ADS1X1XChip() override;

    // IPinChip — upstream setup_pin.
    std::shared_ptr<PrinterObject> setupPin(
        const std::string& pinType, const PinParams& params) override;

    /// Upstream _handle_connect — general-call bus reset.
    void handleConnect();
    /// Upstream is_ready.
    Task<bool> isReady();
    /// Upstream calculate_sample_rate.
    std::pair<int, uint16_t> calculateSampleRate();
    /// Upstream handle_report_time_update.
    void handleReportTimeUpdate();
    /// Upstream sample(pin) — coroutine (i2c + reactor.pause ->
    /// sleepUntil); returns nullopt on failure/timeout.
    Task<std::optional<int32_t>> sample(ADS1X1XPin& pin);
    /// Upstream _read_register / _write_register.
    Task<uint16_t> readRegister(int reg);
    Task<void> writeRegister(int reg, uint16_t data);

    /**
     * Upstream printer.add_object("ads1x1x " + name, self) — registers
     * the "ads1x1x <name>" alias unless it already equals the config
     * section name (the common case, where load_object stores it).
     */
    void registerObject(const std::shared_ptr<PrinterObject>& self,
                        const std::string& sectionName);

    Mcu* getMcu() const { return mcu_; }
    int chipId() const { return chip_; }
    double pgaVoltage() const { return pgaVoltage_; }
    double adcVoltage() const { return adcVoltage_; }
    double delay() const { return delay_; }
    ReactorMutex& mutex() { return mutex_; }
    Printer* printer() const { return printer_; }
    Reactor* reactor() const { return reactor_; }

private:
    Printer* printer_ = nullptr;
    Reactor* reactor_ = nullptr;
    std::string name_;
    std::string objectName_;
    int chip_ = 0;
    int address_ = 0;
    uint16_t pga_ = 0;
    double pgaVoltage_ = 0.;
    double adcVoltage_ = 3.3;
    uint16_t compMode_ = 0, compPolarity_ = 0, compLatching_ = 0,
            compQueue_ = 0;
    std::shared_ptr<McuI2c> i2c_;
    Mcu* mcu_ = nullptr;
    std::map<std::string, std::shared_ptr<ADS1X1XPin>> pins_;
    ReactorMutex mutex_;
    double delay_ = 0.;
};

// ---------------------------------------------------------------------------
// Module registration
// ---------------------------------------------------------------------------

/**
 * Registers: adc_scaled (prefix), ads1x1x (prefix), and the ADS1220 /
 * ADS131M0X sensor-type factories used by load_cell.py (exposed for the
 * load-cell ticket; upstream has no load_config for them).
 */
void registerAdcSensorModules(ModuleRegistry& registry);

} // namespace tether::klipper::host
