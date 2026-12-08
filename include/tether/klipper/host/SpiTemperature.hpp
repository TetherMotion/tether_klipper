#pragma once

/**
 * @file SpiTemperature.hpp
 * @brief KLIPPY-040 — host port of klippy/extras/spi_temperature.py
 *        (pinned Klipper commit ce7002b): SensorBase plus the
 *        MAX31856/MAX31855/MAX6675/MAX31865 sensor factories.
 */

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "tether/klipper/host/Heaters.hpp"
#include "tether/klipper/host/McuCommands.hpp"
#include "tether/klipper/host/McuSpi.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class McuSpi;

/// Upstream spi_temperature.SensorBase — SPI thermocouple/RTD sensor
/// bound to an MCU_SPI bus.  Also satisfies ITempSource (additive;
/// upstream has no get_temp — returns the last reported temperature).
class SpiSensorBase : public TemperatureSensor, public ITempSource {
public:
    /**
     * @param config Sensor config section (the heater's config upstream).
     * @param chipType MCU config_thermocouple chip type string.
     * @param configCmd Optional SPI init bytes sent via spi_send at
     *        construction (upstream config_cmd parameter; empty = none).
     * @param spiMode SPI mode (SensorBase default 1).
     */
    SpiSensorBase(ConfigWrapper& config, const char* chipType,
                  std::vector<uint8_t> configCmd = {}, int spiMode = 1);
    ~SpiSensorBase() override = default;

    // TemperatureSensor
    void setupMinMax(double minTemp, double maxTemp) override;
    void setupCallback(
        std::function<void(double, double)> cb) override
    {
        callback_ = std::move(cb);
    }
    double getReportTimeDelta() const override { return kReportTime; }
    std::pair<double, double> getTemp(double /*eventtime*/) override
    {
        return {lastTemp_, 0.};
    }

    static constexpr double kReportTime = 0.300;
    static constexpr int kMaxInvalidCount = 3;

protected:
    /// Upstream calc_temp(adc) / calc_adc(temp) — chip specific.
    virtual double calcTemp(uint32_t adc) = 0;
    virtual uint32_t calcAdc(double temp) = 0;
    /// Upstream handle_fault(adc, fault) — default logs only.
    virtual void handleFault(uint32_t adc, uint8_t fault);
    /// Upstream report_fault — logging.warning equivalent.
    void reportFault(const std::string& msg);

    /// Upstream _build_config (registered as MCU config callback).
    void buildConfig();
    /// Upstream _handle_spi_response.
    void handleSpiResponse(const ResponseParams& params);

    std::shared_ptr<McuSpi> spi_;
    Mcu* mcu_ = nullptr;
    int oid_ = 0;
    double minSampleValue_ = 0., maxSampleValue_ = 0.;
    int64_t reportClock_ = 0;
    double lastTemp_ = 0.;
    /// Keeps the serial response registration alive.
    std::shared_ptr<AsyncResponseHandle> responseHandle_;

private:
    std::string chipType_;
    std::function<void(double, double)> callback_;
};

// ---------------------------------------------------------------------------
// MAX31856 thermocouple
// ---------------------------------------------------------------------------

class MAX31856 : public SpiSensorBase {
public:
    explicit MAX31856(ConfigWrapper& config);

protected:
    double calcTemp(uint32_t adc) override;
    uint32_t calcAdc(double temp) override;
    void handleFault(uint32_t adc, uint8_t fault) override;

private:
    /// Upstream build_spi_init(config) — evaluated before the base ctor.
    static std::vector<uint8_t> buildSpiInit(ConfigWrapper& config);
};

// ---------------------------------------------------------------------------
// MAX31855 thermocouple
// ---------------------------------------------------------------------------

class MAX31855 : public SpiSensorBase {
public:
    explicit MAX31855(ConfigWrapper& config);

protected:
    double calcTemp(uint32_t adc) override;
    uint32_t calcAdc(double temp) override;
    void handleFault(uint32_t adc, uint8_t fault) override;
};

// ---------------------------------------------------------------------------
// MAX6675 thermocouple
// ---------------------------------------------------------------------------

class MAX6675 : public SpiSensorBase {
public:
    explicit MAX6675(ConfigWrapper& config);

protected:
    double calcTemp(uint32_t adc) override;
    uint32_t calcAdc(double temp) override;
    void handleFault(uint32_t adc, uint8_t fault) override;
};

// ---------------------------------------------------------------------------
// MAX31865 RTD
// ---------------------------------------------------------------------------

class MAX31865 : public SpiSensorBase {
public:
    explicit MAX31865(ConfigWrapper& config);

protected:
    double calcTemp(uint32_t adc) override;
    uint32_t calcAdc(double temp) override;
    void handleFault(uint32_t adc, uint8_t fault) override;

private:
    /// Upstream build_spi_init(config) — evaluated before the base ctor.
    static std::vector<uint8_t> buildSpiInit(ConfigWrapper& config);

    double adcToResistDivNominal_ = 0.;
    std::vector<uint8_t> configReg_;
};

// ---------------------------------------------------------------------------
// Module registration (upstream spi_temperature.load_config)
// ---------------------------------------------------------------------------

/// Registers the four sensor factories on the heaters module object.
void registerSpiTemperatureModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
