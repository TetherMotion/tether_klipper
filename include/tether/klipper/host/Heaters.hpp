#pragma once

/**
 * @file Heaters.hpp
 * @brief KLIPPY-033 prerequisite — host port of the subset of
 *        klippy/extras/heaters.py needed by kinematics/extruder.py:
 *        the `heaters` module object (PrinterHeaters), Heater objects
 *        with bang-bang/PID control algos, sensor factory registry,
 *        and the M105/TURN_OFF_HEATERS/TEMPERATURE_WAIT plumbing.
 *
 * KLIPPY-040: MCU PWM pin creation, verify_heater/pid_calibrate module
 * loads, the temperature_sensors.cfg default sensor modules, and the
 * temperature sensor objects themselves are implemented.  Still
 * deferred: blocking temperature waits (Tether gcode handlers are
 * synchronous; waits run as detached reactor tasks) and MCU-side
 * diagnostics glue for query_adc/error_mcu beyond minimal ports.
 */

#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class Mcu;
class Printer;
class Reactor;
class TemperatureSensor;
class Heater;
class ToolHead;
class MCUPwm;

/// Objects exposing upstream `get_temp(eventtime) -> (temperature,
/// target)` (Heater, PrinterSensorGeneric, TemperatureHost,
/// TemperatureCombined, TemperatureProbe).  Used by TEMPERATURE_WAIT /
/// M105 resolution through printer.lookup_object.
class ITempSource {
public:
    virtual ~ITempSource() = default;
    virtual std::pair<double, double> getTemp(double eventtime) = 0;
};

/// Upstream sensor interface surface used by Heater
/// (setup_minmax / setup_callback / get_report_time_delta) plus the
/// get_temp(eventtime) -> (temperature, target) shape used by
/// TEMPERATURE_WAIT and M105 reporting.
class TemperatureSensor {
public:
    virtual ~TemperatureSensor() = default;
    /// Upstream setup_minmax.
    virtual void setupMinMax(double minTemp, double maxTemp) = 0;
    /// Upstream setup_callback — cb(read_time, temp).
    virtual void setupCallback(
        std::function<void(double, double)> cb) = 0;
    /// Upstream get_report_time_delta.
    virtual double getReportTimeDelta() const = 0;
    /// Upstream get_temp(eventtime) -> (temperature, target).
    virtual std::pair<double, double> getTemp(double eventtime) = 0;
};

/// Upstream ControlAlgo interface (temperature_update / check_busy).
class HeaterControl {
public:
    virtual ~HeaterControl() = default;
    virtual void temperatureUpdate(double readTime, double temp,
                                   double targetTemp) = 0;
    virtual bool checkBusy(double eventtime, double smoothedTemp,
                           double targetTemp) = 0;
};

/// Upstream heaters.ControlBangBang.
class ControlBangBang : public HeaterControl {
public:
    ControlBangBang(Heater& heater, double maxDelta);
    void temperatureUpdate(double readTime, double temp,
                           double targetTemp) override;
    bool checkBusy(double eventtime, double smoothedTemp,
                   double targetTemp) override;

private:
    Heater& heater_;
    double heaterMaxPower_;
    double maxDelta_;
    bool heating_ = false;
};

/// Upstream heaters.ControlPID.
class ControlPID : public HeaterControl {
public:
    ControlPID(Heater& heater, double kp, double ki, double kd,
               double minDerivTime, double heaterMaxPower);
    void temperatureUpdate(double readTime, double temp,
                           double targetTemp) override;
    bool checkBusy(double eventtime, double smoothedTemp,
                   double targetTemp) override;

private:
    Heater& heater_;
    double heaterMaxPower_;
    double kp_, ki_, kd_;
    double minDerivTime_;
    double tempIntegMax_ = 0.;
    double prevTemp_;
    double prevTempTime_ = 0.;
    double prevTempDeriv_ = 0.;
    double prevTempInteg_ = 0.;
};

/// Upstream heaters.Heater — PWM heater with temperature checks and a
/// control algorithm.  KLIPPY-040: derives from PrinterObject (upstream
/// Heater objects are registered via load_object and expose
/// get_status/stats), owns the MCU PWM pin object, and supports
/// pid_calibrate's set_control swap.
class Heater : public PrinterObject, public ITempSource {
public:
    /// Upstream k_heater constants.
    static constexpr double kKelvinToCelsius = -273.15;
    static constexpr double kMaxHeatTime = 3.0;
    static constexpr double kAmbientTemp = 25.;
    static constexpr double kPidParamBase = 255.;
    static constexpr double kMaxMainthreadTime = 5.0;
    static constexpr double kQuellStaleTime = 7.0;
    static constexpr double kMinPwmChangeRatio = 0.05;

    Heater(ConfigWrapper& config, TemperatureSensor& sensor);
    ~Heater() override = default;

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;
    std::pair<bool, std::string> stats(double eventtime) override;

    void setPwm(double readTime, double value);
    void temperatureCallback(double readTime, double temp);
    void handleShutdown();

    const std::string& getName() const { return name_; }
    const std::string& shortName() const { return shortName_; }
    double getPwmDelay() const { return pwmDelay_; }
    double getMaxPower() const { return maxPower_; }
    double getSmoothTime() const { return smoothTime_; }

    /// Upstream set_temp — throws CommandError when out of range.
    void setTemp(double degrees);
    /// Upstream get_temp(eventtime) -> (temperature, target).
    std::pair<double, double> getTemp(double eventtime) override;
    /// Upstream check_busy.
    bool checkBusy(double eventtime);
    /// Upstream alter_target.
    void alterTarget(double targetTemp);

    /// Upstream can_extrude attribute (public in upstream too).
    bool canExtrude() const { return canExtrude_; }

    /// Upstream set_control(control) — pid_calibrate swaps the control
    /// algorithm and restores the old one on exit.
    std::unique_ptr<HeaterControl> setControl(
        std::unique_ptr<HeaterControl> control);
    /// Upstream mcu_pwm pin accessor (pid_calibrate/verify_heater may
    /// reach through it; ownership stays with pwmObj_).
    MCUPwm* mcuPwm() const { return pwmObj_.get(); }
    /// Shared ownership of the pin object returned by pins.setup_pin.
    const std::shared_ptr<MCUPwm>& pwmObject() const { return pwmObj_; }

    // Test/inspection accessors.
    double smoothedTemp() const { return smoothedTemp_; }
    double targetTemp() const { return targetTemp_; }
    double lastPwmValue() const { return lastPwmValue_; }

private:
    std::string name_;
    std::string shortName_;
    TemperatureSensor* sensor_;
    double minTemp_ = 0., maxTemp_ = 0.;
    double minExtrudeTemp_ = 0.;
    bool canExtrude_ = false;
    double maxPower_ = 0.;
    double minPwmChange_ = 0.;
    double smoothTime_ = 0., invSmoothTime_ = 0.;
    double verifyMainthreadTime_ = -999.;
    double lastTemp_ = 0., smoothedTemp_ = 0., targetTemp_ = 0.;
    double lastTempTime_ = 0.;
    double nextPwmTime_ = 0.;
    double lastPwmValue_ = 0.;
    double pwmDelay_ = 0.;
    std::string heaterPin_;
    /// Upstream self.mcu_pwm — the 'pwm' pin object created by
    /// pins.setup_pin('pwm', heater_pin) (KLIPPY-040).
    std::shared_ptr<MCUPwm> pwmObj_;
    std::unique_ptr<HeaterControl> control_;
};

/// Upstream heaters.PrinterHeaters — the `heaters` module object.
class PrinterHeaters : public PrinterObject {
public:
    explicit PrinterHeaters(Printer* printer);
    ~PrinterHeaters() override = default;

    /// Upstream add_sensor_factory.
    void addSensorFactory(
        const std::string& sensorType,
        std::function<std::shared_ptr<TemperatureSensor>(ConfigWrapper&)>
            factory);

    /// Upstream setup_heater(config, gcode_id="") -> shared_ptr<Heater>
    /// (upstream returns the PrinterObject-registered heater).
    std::shared_ptr<Heater> setupHeater(ConfigWrapper& config,
                                        const std::string& gcodeId = "");
    /// Upstream lookup_heater(heater_name) — throws ConfigError.
    Heater* lookupHeater(const std::string& heaterName);

    /// Upstream set_temperature(heater, temp, wait).
    /// NOTE: upstream blocks via reactor.pause inside the gcode
    /// coroutine; Tether's synchronous handler spawns a reactor task
    /// instead (TODO KLIPPY-040 for true blocking semantics).
    void setTemperature(Heater* heater, double temp, bool wait = false);

    /// Upstream get_all_heaters.
    const std::vector<std::string>& getAllHeaters() const
    {
        return availableHeaters_;
    }
    /// Upstream get_status(eventtime).
    StatusMap getStatus(double eventtime) override;
    std::string name() const { return "heaters"; }

    /// Test/inspection.
    bool hasStarted() const { return hasStarted_; }

    /// Upstream register_monitor.
    void registerMonitor(ConfigWrapper& config);

    /// Upstream setup_sensor (public upstream — called by
    /// PrinterSensorGeneric and TemperatureProbe).
    std::shared_ptr<TemperatureSensor> setupSensor(ConfigWrapper& config);
    /// Upstream register_sensor(config, psensor, gcode_id=None).
    /// @p source supplies get_temp for M105/TEMPERATURE_WAIT; gcodeId
    /// empty falls back to the config 'gcode_id' option.
    void registerSensor(ConfigWrapper& config, ITempSource* source,
                        const std::string& gcodeId = "");
    /// Lazy-load klippy/extras/temperature_sensors.cfg sections
    /// (upstream Printer.load_config in setup_sensor).  Only the sensor
    /// modules ported by KLIPPY-040 are included; see
    /// defaultTemperatureSensorsConfig().
    void loadDefaultSensors();

private:
    /// Upstream turn_off_all_heaters.
    void turnOffAllHeaters(double printTime = 0.);
    /// Upstream _get_temp(eventtime).
    std::string getTempReport(double eventtime);
    /// Upstream _wait_for_temperature (as a detached task).
    Task<void> waitForTemperature(Heater* heater, GcodeCommand* gcmd);
    /// TEMPERATURE_WAIT blocking loop (as a task; reports deferred).
    Task<void> temperatureWaitTask(
        const std::string& sensorName, double minTemp, double maxTemp,
        std::function<std::pair<double, double>(double)> getTemp);
    /// Upstream cmd_TEMPERATURE_WAIT body (sync prefix; wait is a task).
    void cmdTemperatureWait(GcodeCommand& gcmd);
    void cmdM105(GcodeCommand& gcmd);

    Printer* printer_;
    Reactor& reactor_;
    std::map<std::string,
             std::function<std::shared_ptr<TemperatureSensor>(
                 ConfigWrapper&)>>
        sensorFactories_;
    /// short heater name -> heater (upstream self.heaters).
    std::map<std::string, std::shared_ptr<Heater>> heaters_;
    /// Keeps every created TemperatureSensor alive — Heater holds a raw
    /// pointer (upstream keeps the Python object referenced by Heater).
    std::vector<std::shared_ptr<TemperatureSensor>> sensors_;
    /// gcode_id -> temperature source (heater or named sensor object).
    struct TempSource {
        std::string name;
        std::function<std::pair<double, double>(double)> getTemp;
    };
    std::map<std::string, TempSource> gcodeIdToSensor_;
    std::vector<std::string> availableHeaters_;
    std::vector<std::string> availableSensors_;
    std::vector<std::string> availableMonitors_;
    bool hasStarted_ = false;
    bool haveLoadSensors_ = false;
    /// Last spawned temperature-wait task (upstream coroutines stack;
    /// a new wait replaces the slot — an in-flight wait is cancelled).
    Task<void> tempWaitTask_;
    /// Stable storage for lazily parsed temperature_sensors.cfg
    /// fileconfigs (loadDefaultSensors).
    std::deque<ConfigFile> defaultSensorConfigs_;
};

/// Register the `heaters` module (upstream heaters.load_config).
void registerHeaterModules(ModuleRegistry& registry);

} // namespace tether::klipper::host
