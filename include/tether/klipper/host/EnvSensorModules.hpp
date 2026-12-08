#pragma once

/**
 * @file EnvSensorModules.hpp
 * @brief KLIPPY-068 — host port of the I2C/1-wire environmental
 *        temperature sensor modules:
 *        klippy/extras/{aht10,bme280,htu21d,sht3x,lm75,ds18b20}.py
 *        (pinned Klipper commit ce7002bedf37e938bb483572949f3703ac6476cb).
 *
 * Upstream each file's load_config is a singleton ([bme280], [aht10],
 * [htu21d], [sht3x], [lm75], [ds18b20] sections in
 * temperature_sensors.cfg) that registers sensor_type factories on the
 * 'heaters' object.  The sensor objects themselves are built from the
 * *heater's* config section (sensor_type, i2c_*, report-time options)
 * and register "<module> <name>" printer objects.
 *
 * Sampling is coroutine-based: upstream reactor.pause() mid-read maps
 * to co_await sleepUntil (same pattern as AdcSensorModules.cpp); the
 * sample timer callback spawns a Task that re-arms the timer.
 */

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/host/Heaters.hpp"
#include "tether/klipper/host/McuCommands.hpp"
#include "tether/klipper/host/McuI2c.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/StatusTypes.hpp"
#include "tether/klipper/host/TemperatureModules.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class ModuleRegistry;
class Mcu;
class Printer;
class Reactor;

// ---------------------------------------------------------------------------
// Shared base — upstream sensor duck type used by heaters
// (setup_minmax/setup_callback/get_report_time_delta) + PrinterObject
// status surface ("<module> <name>" objects).
// ---------------------------------------------------------------------------

///
/// Common I2C environmental sensor base: owns the McuI2c bus, the
/// sample timer, min/max + callback state, and the klippy:connect init
/// path.  Subclasses implement initSensor() and sampleOnce().
///
class EnvSensorBase : public PrinterObject, public TemperatureSensor {
public:
    /**
     * @param connectOnStart false models upstream bme280's
     *        debugoutput early-return (no klippy:connect handler).
     */
    EnvSensorBase(ConfigWrapper& config, const std::string& objectPrefix,
                  bool connectOnStart = true);
    ~EnvSensorBase() override = default;

    // TemperatureSensor
    void setupMinMax(double minTemp, double maxTemp) override;
    void setupCallback(
        std::function<void(double, double)> cb) override
    {
        callback_ = std::move(cb);
    }
    double getReportTimeDelta() const override { return reportTime_; }
    std::pair<double, double> getTemp(double /*eventtime*/) override
    {
        return {temp_, 0.};
    }

    // PrinterObject — "<prefix> <name>" status object.
    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

    /// Upstream printer.add_object("<prefix> <name>", self) — invoked by
    /// the module factory with the shared_ptr it created.
    void registerObject(const std::shared_ptr<PrinterObject>& self);

protected:
    /// Upstream _init_* — runs once on klippy:connect (coroutine).
    virtual Task<void> initSensor() = 0;
    /// Upstream _sample_* — returns the next waketime (Reactor::NEVER on
    /// error, matching upstream `return self.reactor.NEVER`).
    virtual Task<double> sampleOnce() = 0;
    /// Extra status keys beyond 'temperature' (humidity/pressure/gas).
    virtual void fillExtraStatus(StatusMap& /*res*/) {}

    /// Upstream min/max violation -> printer.invoke_shutdown.
    void checkMinMax(const std::string& label);
    /// Upstream callback dispatch with estimated print time.
    void reportCallback(double measuredTime);

    Printer* printer_ = nullptr;
    Reactor* reactor_ = nullptr;
    std::string name_;
    std::string objectName_;
    std::shared_ptr<McuI2c> i2c_;
    Mcu* mcu_ = nullptr;
    double reportTime_ = 1.0;
    double temp_ = 0., minTemp_ = 0., maxTemp_ = 0.;
    double humidity_ = 0.;
    TimerHandle sampleTimer_;
    Task<void> initTask_;
    Task<void> sampleTask_;
    std::function<void(double, double)> callback_;

    /// Shared i2c helpers (upstream read_register/write_register shapes).
    Task<std::vector<uint8_t>> i2cReadBytes(
        const std::vector<uint8_t>& write, uint32_t readLen,
        bool retry = true);
    void i2cWriteBytes(const std::vector<uint8_t>& data);

private:
    /// Timer callback entry (returns NEVER; coroutine re-arms).
    double sampleEvent(double eventtime);
    /// klippy:connect coroutine: init then arm the sample timer.
    Task<void> initRoutine();
    /// Per-tick coroutine: sampleOnce then re-arm.
    Task<void> sampleRoutine();
};

// ---------------------------------------------------------------------------
// aht10.py — AHTBase / AHT1x / AHT2x / AHT3x
// ---------------------------------------------------------------------------

/// Upstream aht10 constants.
namespace aht10 {
inline constexpr int kI2cAddr = 0x38;
inline constexpr uint8_t kStatusBusy = 0x80;
inline constexpr uint8_t kStatusCalibrated = 0x08;
inline constexpr int kMaxBusyCycles = 5;
const std::vector<uint8_t>& cmdMeasure();
const std::vector<uint8_t>& cmdReset();
const std::vector<uint8_t>& cmdInitAht1x();
const std::vector<uint8_t>& cmdInitAht2x();
} // namespace aht10

///
/// Upstream aht10.AHTBase — AHT10/AHT20/AHT21/AHT30 family sensor.
/// model string distinguishes the init sequence (aht1x/aht2x/aht3x).
///
class AhtSensor : public EnvSensorBase {
public:
    AhtSensor(ConfigWrapper& config, const std::string& model);

protected:
    Task<void> initSensor() override;
    Task<double> sampleOnce() override;
    /// Upstream _send_init — model-specific init sequence (aht1x/aht2x/
    /// aht3x all share AhtSensor; model_ selects the command).
    Task<void> sendInit();
    void fillExtraStatus(StatusMap& res) override;
    /// Upstream _make_measurement — returns false on failure.
    Task<bool> makeMeasurement();
    /// Upstream _soft_reset.
    Task<void> softReset();

    std::string model_;
    bool isCalibrated_ = false;
    bool initSent_ = false;
};

/// Factory helpers (upstream AHT1x/AHT2x/AHT3x sensor classes).
std::shared_ptr<AhtSensor> aht1xCreate(ConfigWrapper& config);
std::shared_ptr<AhtSensor> aht2xCreate(ConfigWrapper& config);
std::shared_ptr<AhtSensor> aht3xCreate(ConfigWrapper& config);

// ---------------------------------------------------------------------------
// bme280.py — BME280 (BMP280/BME280/BME680/BMP180/BMP388 autodetect)
// ---------------------------------------------------------------------------

///
/// Upstream bme280.BME280 — BMxx80 family sensor with chip-ID autodetect
/// and per-chip compensation math.
///
class Bme280Sensor : public EnvSensorBase {
public:
    explicit Bme280Sensor(ConfigWrapper& config);

protected:
    Task<void> initSensor() override;
    Task<double> sampleOnce() override;
    void fillExtraStatus(StatusMap& res) override;

private:
    /// Upstream per-chip sample coroutines.
    Task<double> sampleBme280();
    Task<double> sampleBme680();
    Task<double> sampleBmp180();
    Task<double> sampleBmp388();

    // Register access (upstream read_register/write_register).
    Task<std::vector<uint8_t>> readRegister(const std::string& regName,
                                            int readLen);
    void writeRegister(const std::string& regName,
                       const std::vector<uint8_t>& data);
    void writeRegisterInt(const std::string& regName, int64_t value);
    Task<int> readId();
    Task<int> readBmp3Id();

    // Compensation (upstream _compensate_*).
    double compensateTemp(int64_t rawTemp);
    double compensatePressureBme280(int64_t rawPressure);
    double compensatePressureBme680(int64_t rawPressure);
    double compensateHumidityBme280(int64_t rawHumidity);
    double compensateHumidityBme680(int64_t rawHumidity);
    /// Upstream _compensate_gas — performs a synchronous
    /// RANGE_SWITCHING_ERROR read upstream; here it is a coroutine.
    Task<double> compensateGas(int64_t gasRaw, int gasRange);
    /// Upstream _calc_gas_heater_resistance — reads RES_HEAT_VAL
    /// (3 bytes) upstream; coroutine here.
    Task<int> calcGasHeaterResistance(int targetTemp);
    int calcGasHeaterDuration(int durationMs);
    double compensateTempBmp180(int64_t rawTemp);
    double compensatePressureBmp180(int64_t rawPressure);
    Task<double> sampleBmp388Temp();
    Task<double> sampleBmp388Press();

    // Trimming parameters (upstream self.dig).
    std::map<std::string, double> dig_;
    double tFine_ = 0.;
    double pressure_ = 0., humidity_ = 0., gas_ = 0.;
    double rangeSwitchingError_ = 0.;
    std::string chipType_ = "BMP280";
    std::map<std::string, int> chipRegisters_;
    double maxSampleTime_ = 0.;
    double lastGasTime_ = 0.;

    // Chip options (upstream config reads).
    int iirFilter_ = 1;
    int osTemp_ = 2, osHum_ = 2, osPres_ = 2;
    int gasHeatTemp_ = 320, gasHeatDuration_ = 150;
};

// ---------------------------------------------------------------------------
// htu21d.py — HTU21D
// ---------------------------------------------------------------------------

/// Upstream htu21d constants.
namespace htu21d {
inline constexpr int kI2cAddr = 0x40;
const std::map<std::string, int>& commands();
const std::map<std::string, int>& resolutions();
/// device key -> resolution -> {temp_time, humidity_time}.
const std::map<std::string,
               std::map<std::string, std::pair<double, double>>>&
    devices();
/// ID_MAP reversed lookup: chip id byte -> device name.
std::string deviceNameForId(int id);
uint32_t checkCrc8(uint32_t data);
} // namespace htu21d

///
/// Upstream htu21d.HTU21D — HTU21D/Si7013/Si7020/Si7021/SHT21 family.
/// deviceId comes from the heater section's sensor_type.
///
class Htu21dSensor : public EnvSensorBase {
public:
    explicit Htu21dSensor(ConfigWrapper& config);

protected:
    Task<void> initSensor() override;
    Task<double> sampleOnce() override;
    void fillExtraStatus(StatusMap& res) override;

private:
    bool holdMaster_ = false;
    std::string resolution_ = "TEMP12_HUM08";
    std::string deviceId_;
};

// ---------------------------------------------------------------------------
// sht3x.py — SHT3X
// ---------------------------------------------------------------------------

///
/// Upstream sht3x.SHT3X — SHT3x family sensor (periodic 2Hz high-repeat
/// mode, CRC8-checked reads).
///
class Sht3xSensor : public EnvSensorBase {
public:
    explicit Sht3xSensor(ConfigWrapper& config);

protected:
    Task<void> initSensor() override;
    Task<double> sampleOnce() override;
    void fillExtraStatus(StatusMap& res) override;

private:
    static uint8_t crc8(uint16_t data);
    std::string deviceId_;
};

// ---------------------------------------------------------------------------
// lm75.py — LM75
// ---------------------------------------------------------------------------

///
/// Upstream lm75.LM75 — LM75/LM75A I2C temperature sensor.
///
class Lm75Sensor : public EnvSensorBase {
public:
    explicit Lm75Sensor(ConfigWrapper& config);

protected:
    Task<void> initSensor() override;
    Task<double> sampleOnce() override;

private:
    Task<std::vector<uint8_t>> readRegister(const std::string& regName,
                                            int readLen);
    void writeRegister(const std::string& regName, int64_t data);
    static const std::map<std::string, int>& registers();
};

// ---------------------------------------------------------------------------
// ds18b20.py — DS18B20
// ---------------------------------------------------------------------------

/// Upstream ds18b20 constants.
namespace ds18b20 {
inline constexpr double kReportTime = 3.0;
inline constexpr double kMinReportTime = 1.0;
inline constexpr int kMaxConsecutiveErrors = 4;
} // namespace ds18b20

/**
 * @brief Upstream ds18b20.DS18B20 — 1-wire temperature sensor driven
 * entirely by MCU commands (config_ds18b20 / query_ds18b20 /
 * ds18b20_result).  NOTE: requires MCU firmware 1-wire support; the
 * host side is implemented faithfully regardless.
 */
class Ds18b20Sensor : public PrinterObject, public TemperatureSensor {
public:
    explicit Ds18b20Sensor(ConfigWrapper& config);

    // TemperatureSensor
    void setupMinMax(double minTemp, double maxTemp) override;
    void setupCallback(
        std::function<void(double, double)> cb) override
    {
        callback_ = std::move(cb);
    }
    double getReportTimeDelta() const override { return reportTime_; }
    std::pair<double, double> getTemp(double /*eventtime*/) override
    {
        return {temp_, 0.};
    }

    // PrinterObject
    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double /*eventtime*/) override;
    /// Upstream fault(msg) -> invoke_async_shutdown.
    void fault(const std::string& msg);
    /// Upstream printer.add_object — invoked by the module factory.
    void registerObject(const std::shared_ptr<PrinterObject>& self);

private:
    /// Upstream _build_config (MCU config callback).
    void buildConfig();
    /// Upstream _handle_ds18b20_response.
    void handleResponse(const ResponseParams& params);

    Printer* printer_ = nullptr;
    std::string name_;
    std::string objectName_;
    std::vector<uint8_t> sensorId_;
    double temp_ = 0., minTemp_ = 0., maxTemp_ = 0.;
    double reportTime_ = ds18b20::kReportTime;
    Mcu* mcu_ = nullptr;
    int oid_ = 0;
    int64_t reportClock_ = 0;
    std::shared_ptr<AsyncResponseHandle> responseHandle_;
    std::function<void(double, double)> callback_;
};

// ---------------------------------------------------------------------------
// Module registration
// ---------------------------------------------------------------------------

/**
 * Registers the upstream load_config singletons: bme280, ds18b20,
 * htu21d, sht3x, aht10, lm75.  Each registers sensor_type factories on
 * the 'heaters' object (and returns nullptr like upstream's non-None
 * but unregistered helper — upstream returns None for these? No:
 * upstream load_config returns None implicitly for the env modules;
 * factories return nullptr here matching adc_temperature).
 */
void registerEnvSensorModules(ModuleRegistry& registry);

} // namespace tether::klipper::host
