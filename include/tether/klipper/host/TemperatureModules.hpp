#pragma once

/**
 * @file TemperatureModules.hpp
 * @brief KLIPPY-040 — host port of the ADC/thermistor temperature sensor
 *        stack: klippy/extras/{thermistor,adc_temperature,
 *        temperature_sensor,temperature_mcu,temperature_host,
 *        temperature_combined,query_adc,error_mcu}.py.
 *
 * SPI thermocouples live in SpiTemperature.hpp; probe drift compensation
 * lives in TemperatureProbe.hpp; heater-side modules (heater_bed,
 * heater_generic, verify_heater, homing_heaters, pid_calibrate) live in
 * HeaterModules.hpp.
 */

#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/Heaters.hpp"
#include "tether/klipper/host/McuAdc.hpp"
#include "tether/klipper/host/McuCommands.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class AdcPin;
class MCUAdc;
class Mcu;

// ---------------------------------------------------------------------------
// adc_temperature.py — LinearInterpolate
// ---------------------------------------------------------------------------

/// Upstream adc_temperature.LinearInterpolate: piecewise-linear map with
/// a sentinel tail key.
class LinearInterpolate {
public:
    /// @p samples: (key, value) pairs; sorted internally.  Throws
    /// ConfigError on duplicate keys or fewer than two samples (upstream
    /// ValueError -> config.error at call sites).
    explicit LinearInterpolate(
        const std::vector<std::pair<double, double>>& samples);

    double interpolate(double key) const;
    double reverseInterpolate(double value) const;

private:
    struct Slope {
        double gain = 0., offset = 0.;
    };
    std::vector<double> keys_;
    std::vector<Slope> slopes_;
};

// ---------------------------------------------------------------------------
// ADC->temperature converter interface (upstream calc_temp/calc_adc duck
// type shared by Thermistor, LinearVoltage, LinearResistance and the
// temperature_mcu slope model).
// ---------------------------------------------------------------------------

class AdcConverter {
public:
    virtual ~AdcConverter() = default;
    virtual double calcTemp(double adc) = 0;
    virtual double calcAdc(double temp) = 0;
};

// ---------------------------------------------------------------------------
// thermistor.py — Thermistor (Steinhart-Hart / beta)
// ---------------------------------------------------------------------------

/// Upstream thermistor.Thermistor parameters parsed from a
/// [thermistor NAME] config section (CustomThermistor.params).
struct ThermistorParams {
    double t1 = 0., r1 = 0.;
    double t2 = 0., r2 = 0., t3 = 0., r3 = 0.;
    /// When useBeta is set, {t1, r1, beta} form (beta > 0).
    double beta = 0.;
    bool useBeta = false;
};

/// Upstream thermistor.Thermistor.
class Thermistor : public AdcConverter {
public:
    Thermistor(double pullup, double inlineResistor);

    void setupCoefficients(double t1, double r1, double t2, double r2,
                           double t3, double r3,
                           const std::string& name = "");
    void setupCoefficientsBeta(double t1, double r1, double beta);

    double calcTemp(double adc) override;
    double calcAdc(double temp) override;

private:
    double pullup_ = 0., inlineResistor_ = 0.;
    double c1_ = 0., c2_ = 0., c3_ = 0.;
};

/// Upstream thermistor.PrinterThermistor(config, params) ->
/// PrinterADCtoTemperature.
std::shared_ptr<TemperatureSensor> printerThermistor(
    ConfigWrapper& config, const ThermistorParams& params);

/// Upstream thermistor.CustomThermistor: parses a [thermistor NAME]
/// section into params; name() is the sensor-type suffix.
struct CustomThermistor {
    std::string name;
    ThermistorParams params;
};
/// Upstream CustomThermistor(config).  Throws ConfigError on bad values.
CustomThermistor customThermistor(ConfigWrapper& config);
/// Upstream CustomThermistor.create(config).
std::shared_ptr<TemperatureSensor> customThermistorCreate(
    ConfigWrapper& config, const ThermistorParams& params);

// ---------------------------------------------------------------------------
// adc_temperature.py — LinearVoltage / LinearResistance
// ---------------------------------------------------------------------------

/// Upstream adc_temperature.LinearVoltage.  @p samples are (temp, volt).
class LinearVoltage : public AdcConverter {
public:
    LinearVoltage(ConfigWrapper& config,
                  const std::vector<std::pair<double, double>>& samples);
    double calcTemp(double adc) override { return li_.interpolate(adc); }
    double calcAdc(double temp) override
    {
        return li_.reverseInterpolate(temp);
    }

private:
    LinearInterpolate li_;
};

/// Upstream adc_temperature.LinearResistance.  @p samples are (temp, r).
class LinearResistance : public AdcConverter {
public:
    LinearResistance(
        ConfigWrapper& config,
        const std::vector<std::pair<double, double>>& samples);
    double calcTemp(double adc) override;
    double calcAdc(double temp) override;

private:
    double pullup_ = 0.;
    LinearInterpolate li_;
};

/// Parsed [adc_temperature NAME] custom sensor (CustomLinearVoltage /
/// CustomLinearResistance).
struct CustomAdcSensor {
    std::string name;
    /// true -> voltage samples (temperatureN/voltageN); false ->
    /// resistance samples (temperatureN/resistanceN).
    bool isVoltage = true;
    std::vector<std::pair<double, double>> samples; // (temp, volt|r)
};
CustomAdcSensor customAdcSensor(ConfigWrapper& config);
std::shared_ptr<TemperatureSensor> customAdcSensorCreate(
    ConfigWrapper& config, const CustomAdcSensor& sensor);

// ---------------------------------------------------------------------------
// adc_temperature.py — PrinterADCtoTemperature + HelperTemperatureDiagnostics
// ---------------------------------------------------------------------------

/// Upstream adc_temperature.PrinterADCtoTemperature — MCU ADC pin +
/// callback into a heater/sensor.  Also satisfies ITempSource (upstream
/// has no get_temp; returns the last reported temperature).
class PrinterADCtoTemperature : public TemperatureSensor, public ITempSource {
public:
    PrinterADCtoTemperature(ConfigWrapper& config,
                            std::shared_ptr<AdcConverter> adcConvert);

    void setupCallback(
        std::function<void(double, double)> cb) override
    {
        temperatureCallback_ = std::move(cb);
    }
    double getReportTimeDelta() const override { return kReportTime; }
    void setupMinMax(double minTemp, double maxTemp) override;
    /// Upstream adc_callback(samples) — last sample only.
    void adcCallback(const std::vector<AdcSample>& samples);
    /// ITempSource surface (not present upstream; last temp, 0 target).
    std::pair<double, double> getTemp(double /*eventtime*/) override
    {
        return {lastTemp_, 0.};
    }

    static constexpr double kSampleTime = 0.001;
    static constexpr int kSampleCount = 8;
    static constexpr double kReportTime = 0.300;
    static constexpr int kRangeCheckCount = 4;

private:
    std::shared_ptr<AdcConverter> adcConvert_;
    AdcPin* mcuAdc_ = nullptr;
    /// Retains the pin object — upstream the MCU owns it; dropping the
    /// shared_ptr here would dangle mcuAdc_.
    std::shared_ptr<PrinterObject> adcPinObj_;
    std::function<void(double, double)> temperatureCallback_;
    /// Owns the diagnostics helper (upstream attribute).
    std::unique_ptr<class HelperTemperatureDiagnostics> diagHelper_;
    double lastTemp_ = 0.;
};

/// Upstream adc_temperature.HelperTemperatureDiagnostics — registers the
/// ADC with query_adc and an 'ADC out of range' clarify callback with
/// error_mcu.
class HelperTemperatureDiagnostics {
public:
    HelperTemperatureDiagnostics(
        ConfigWrapper& config, AdcPin* mcuAdc,
        std::function<double(double)> calcTempCb);
    void setupDiagMinmax(double minTemp, double maxTemp, double minAdc,
                         double maxAdc);

private:
    /// Upstream _clarify_adc_range(msg, details) -> optional<string>.
    std::optional<std::string> clarifyAdcRange(
        const std::string& msg, const StatusMap& details);

    Printer* printer_ = nullptr;
    std::string name_;
    AdcPin* mcuAdc_ = nullptr;
    std::function<double(double)> calcTempCb_;
    std::optional<double> minTemp_, maxTemp_, minAdc_, maxAdc_;
};

// ---------------------------------------------------------------------------
// query_adc.py — QueryADC
// ---------------------------------------------------------------------------

/// Upstream query_adc.QueryADC — QUERY_ADC gcode command.
class QueryADC : public PrinterObject {
public:
    explicit QueryADC(ConfigWrapper& config);
    /// Upstream register_adc(name, mcu_adc).
    void registerAdc(const std::string& name, AdcPin* mcuAdc);

private:
    void cmdQueryAdc(GcodeCommand& gcmd);

    Printer* printer_ = nullptr;
    std::map<std::string, AdcPin*> adc_;
};

// ---------------------------------------------------------------------------
// error_mcu.py — PrinterMCUError
// ---------------------------------------------------------------------------

/// Upstream error_mcu clarify callback: (msg, details) -> optional<string>.
using McuClarifyCallback =
    std::function<std::optional<std::string>(const std::string& msg,
                                             const StatusMap& details)>;

/// Upstream error_mcu.PrinterMCUError — richer shutdown diagnostics.
class PrinterMCUError : public PrinterObject {
public:
    explicit PrinterMCUError(ConfigWrapper& config);
    /// Upstream add_clarify(msg, callback).
    void addClarify(const std::string& msg, McuClarifyCallback cb);

private:
    void checkMcuShutdown(const std::string& msg, const EventArgs& args);
    void checkProtocolError(const std::string& msg, const EventArgs& args);
    void checkMcuConnectError(const std::string& msg, const EventArgs& args);

    Printer* printer_ = nullptr;
    std::map<std::string, std::vector<McuClarifyCallback>> clarifyCallbacks_;
};

// ---------------------------------------------------------------------------
// temperature_sensor.py — PrinterSensorGeneric
// ---------------------------------------------------------------------------

/// Upstream temperature_sensor.PrinterSensorGeneric — wraps any
/// TemperatureSensor as a standalone '[temperature_sensor NAME]' object.
class PrinterSensorGeneric : public PrinterObject, public ITempSource {
public:
    explicit PrinterSensorGeneric(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;
    std::pair<bool, std::string> stats(double eventtime) override;
    /// Upstream get_temp(eventtime) -> (last_temp, 0.).
    std::pair<double, double> getTemp(double /*eventtime*/) override
    {
        return {lastTemp_, 0.};
    }

private:
    void temperatureCallback(double readTime, double temp);

    Printer* printer_ = nullptr;
    std::string name_;
    std::shared_ptr<TemperatureSensor> sensor_;
    double lastTemp_ = 0.;
    double measuredMin_ = 99999999.;
    double measuredMax_ = 0.;
};

// ---------------------------------------------------------------------------
// temperature_mcu.py — PrinterTemperatureMCU
// ---------------------------------------------------------------------------

/// Upstream temperature_mcu.PrinterTemperatureMCU — MCU-internal temp
/// sensor (ADC_TEMPERATURE channel) with per-MCU slope/base calibration.
/// Not a PrinterObject upstream (only used as a sensor factory product).
class PrinterTemperatureMCU : public TemperatureSensor {
public:
    explicit PrinterTemperatureMCU(ConfigWrapper& config);

    void setupCallback(
        std::function<void(double, double)> cb) override
    {
        temperatureCallback_ = std::move(cb);
    }
    double getReportTimeDelta() const override { return kReportTime; }
    void setupMinMax(double minTemp, double maxTemp) override;
    /// ITempSource-like surface (upstream lacks get_temp; returns last).
    std::pair<double, double> getTemp(double /*eventtime*/)
    {
        return {lastTemp_, 0.};
    }

    static constexpr double kSampleTime = 0.001;
    static constexpr int kSampleCount = 8;
    static constexpr double kReportTime = 0.300;
    static constexpr int kRangeCheckCount = 4;

private:
    void adcCallback(const std::vector<AdcSample>& samples);
    double calcTemp(double adc);
    double calcAdc(double temp);
    double calcBase(double temp, double adc);
    /// Upstream klippy:mcu_identify handler — coroutine form (debug_read
    /// queries are awaited; spawned fire-and-forget into identifyTask_).
    Task<void> handleMcuIdentifyTask();
    Task<uint32_t> read16(uint32_t addr);
    Task<uint32_t> read32(uint32_t addr);
    void configUnknown();
    void configRp2040();
    void configSam3();
    void configSam4();
    void configSame70();
    Task<void> configSamd21(uint32_t addr = 0x00806030);
    void configStm32f1();
    void configStm32f2();
    Task<void> configStm32f4(uint32_t addr1 = 0x1FFF7A2C,
                             uint32_t addr2 = 0x1FFF7A2E);
    Task<void> configStm32f0x2();
    Task<void> configStm32f070();
    Task<void> configStm32g0();
    Task<void> configStm32h723();
    Task<void> configStm32h7();

    Printer* printer_ = nullptr;
    std::optional<double> baseTemperature_, slope_;
    std::optional<double> temp1_, adc1_, temp2_, adc2_;
    double minTemp_ = 0., maxTemp_ = 0.;
    std::string mcuName_;
    AdcPin* mcuAdc_ = nullptr;
    /// Retains the pin object — upstream the MCU owns it; dropping the
    /// shared_ptr here would dangle mcuAdc_.
    std::shared_ptr<PrinterObject> adcPinObj_;
    std::unique_ptr<HelperTemperatureDiagnostics> diagHelper_;
    std::function<void(double, double)> temperatureCallback_;
    std::string mcuType_;
    std::optional<McuQueryCommand> debugReadCmd_;
    double lastTemp_ = 0.;
    /// In-flight klippy:mcu_identify coroutine (keeps frame alive).
    Task<void> identifyTask_;
};

// ---------------------------------------------------------------------------
// temperature_host.py — TemperatureHost
// ---------------------------------------------------------------------------

/// Upstream temperature_host.TemperatureHost — reads the host SoC
/// thermal zone file on a reactor timer.  Also a PrinterObject (upstream
/// printer.add_object).  ITempSource surface returns the sampled temp.
class TemperatureHost : public PrinterObject, public TemperatureSensor,
                        public ITempSource {
public:
    explicit TemperatureHost(ConfigWrapper& config);
    /// Upstream printer.add_object("temperature_host "+name, self) —
    /// invoked by the module factory once shared ownership exists.
    void registerObject(const std::shared_ptr<PrinterObject>& self);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

    // TemperatureSensor
    void setupMinMax(double minTemp, double maxTemp) override;
    void setupCallback(
        std::function<void(double, double)> cb) override
    {
        callback_ = std::move(cb);
    }
    double getReportTimeDelta() const override { return kReportTime; }
    // ITempSource (upstream has no get_temp; additive convenience).
    std::pair<double, double> getTemp(double /*eventtime*/) override
    {
        return {temp_, 0.};
    }

    static constexpr double kReportTime = 1.0;
    static constexpr const char* kDefaultPath =
        "/sys/class/thermal/thermal_zone0/temp";

private:
    double samplePiTemperature(double eventtime);
    void handleConnect();
    void handleDisconnect();

    Printer* printer_ = nullptr;
    Reactor* reactor_ = nullptr;
    std::string name_;
    std::string objectName_;
    std::string path_;
    double temp_ = 0., minTemp_ = 0., maxTemp_ = 0.;
    TimerHandle sampleTimer_;
    std::function<void(double, double)> callback_;
    /// Synchronous file read (upstream uses aio_executor; the read is a
    /// few bytes — performed inline, deviation documented).
    bool fileOpen_ = false;
    std::ifstream fileStream_;
};

// ---------------------------------------------------------------------------
// temperature_combined.py — PrinterSensorCombined
// ---------------------------------------------------------------------------

/// Upstream temperature_combined.PrinterSensorCombined.
class PrinterSensorCombined : public PrinterObject, public TemperatureSensor,
                              public ITempSource {
public:
    /// Combination methods (upstream algos dict).
    enum class CombinationMethod { kMin, kMax, kMean };

    explicit PrinterSensorCombined(ConfigWrapper& config);
    /// Upstream printer.add_object — invoked by the module factory.
    void registerObject(const std::shared_ptr<PrinterObject>& self);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;
    std::pair<bool, std::string> stats(double eventtime) override;

    // TemperatureSensor
    void setupMinMax(double minTemp, double maxTemp) override;
    void setupCallback(
        std::function<void(double, double)> cb) override
    {
        temperatureCallback_ = std::move(cb);
    }
    double getReportTimeDelta() const override { return kReportTime; }
    // ITempSource (upstream get_temp).
    std::pair<double, double> getTemp(double /*eventtime*/) override
    {
        return {lastTemp_, 0.};
    }

    static constexpr double kReportTime = 0.300;

private:
    void handleConnect();
    void handleReady();
    void updateTemp(double eventtime);
    void updateAdditional(double eventtime);
    double temperatureUpdateEvent(double eventtime);
    static std::optional<double> applyMode(
        CombinationMethod mode, const std::vector<double>& values);

    Printer* printer_ = nullptr;
    Reactor* reactor_ = nullptr;
    std::string name_;
    std::string objectName_;
    std::vector<std::string> sensorNames_;
    double maxDeviation_ = 0.;
    CombinationMethod applyMode_ = CombinationMethod::kMean;
    std::vector<PrinterObject*> sensors_;
    double lastTemp_ = 0., minTemp_ = 0., maxTemp_ = 0.;
    std::optional<double> humidity_, pressure_, gas_;
    TimerHandle updateTimer_;
    std::function<void(double, double)> temperatureCallback_;
};

// ---------------------------------------------------------------------------
// temperature_sensors.cfg embedded default (upstream file, minus the
// i2c/environment modules that are KLIPPY-063 scope).
// ---------------------------------------------------------------------------

/// Upstream klippy/extras/temperature_sensors.cfg content restricted to
/// the KLIPPY-040 modules ([adc_temperature], [spi_temperature],
/// [temperature_host], [temperature_mcu], [temperature_combined] module
/// sections and the [thermistor ...] definitions).
const char* defaultTemperatureSensorsConfig();

// ---------------------------------------------------------------------------
// Module registration (upstream load_config functions)
// ---------------------------------------------------------------------------

/**
 * Registers: adc_temperature, thermistor (prefix), temperature_host,
 * temperature_mcu, temperature_combined, temperature_sensor (prefix),
 * query_adc, error_mcu, and spi_temperature (delegates to
 * registerSpiTemperatureModule declared in SpiTemperature.hpp).
 */
void registerTemperatureModules(ModuleRegistry& registry);

} // namespace tether::klipper::host
