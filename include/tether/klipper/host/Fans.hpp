#pragma once

/**
 * @file Fans.hpp
 * @brief KLIPPY-041 — master ports of upstream klippy/extras fan modules
 *        (pinned Klipper commit ce7002b):
 *          fan.py            -> Fan / PrinterFan            ([fan])
 *          fan_generic.py    -> PrinterFanGeneric          ([fan_generic *])
 *          heater_fan.py     -> PrinterHeaterFan           ([heater_fan *])
 *          controller_fan.py -> ControllerFan              ([controller_fan *])
 *          temperature_fan.py-> TemperatureFan + algos     ([temperature_fan *])
 *
 * Supporting ports live in PulseCounter.hpp (tachometer) and
 * OutputPin.hpp/DisplayTemplates.hpp (GCodeRequestQueue + TEMPLATE
 * evaluation).
 */

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Heaters.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/McuPwm.hpp"
#include "tether/klipper/host/McuDigitalOut.hpp"
#include "tether/klipper/host/OutputPin.hpp"
#include "tether/klipper/host/PulseCounter.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/StepperEnable.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class ModuleRegistry;
class MCUDigitalOut;
class TemperatureFan;

// ---------------------------------------------------------------------------
// fan.py — Fan (core PWM fan object) + PrinterFan ([fan])
// ---------------------------------------------------------------------------

/// Upstream fan.FanTachometer — optional tachometer via pulse_counter.
class FanTachometer {
public:
    explicit FanTachometer(ConfigWrapper& config);

    /// Upstream get_status -> {'rpm': ...} (rpm null when no pin).
    StatusValue rpm() const;

private:
    std::unique_ptr<FrequencyCounter> freqCounter_;
    int ppr_ = 2;
};

/**
 * @brief Upstream fan.Fan — PWM fan with kick-start, off_below, enable
 *        pin, shutdown speed, and optional tachometer.
 */
class Fan {
public:
    Fan(ConfigWrapper& config, double defaultShutdownSpeed = 0.);

    Mcu* getMcu() const { return mcuFan_->getMcu(); }

    /// Upstream set_speed(value, print_time=None).
    void setSpeed(double value, std::optional<double> printTime =
                                       std::nullopt);
    /// Upstream set_speed_from_command.
    void setSpeedFromCommand(double value);
    /// Upstream _handle_request_restart.
    void handleRequestRestart(double printTime);

    /// Upstream get_status -> {'speed','rpm'}.
    StatusMap getStatus(double eventtime);

    // Test/inspection.
    double lastFanValue() const { return lastFanValue_; }
    double lastReqValue() const { return lastReqValue_; }
    MCUPwm* mcuPwm() const { return mcuFan_.get(); }

private:
    /// Upstream _apply_speed — GCodeRequestQueue callback.
    std::optional<std::pair<std::string, double>> applySpeed(
        double printTime, double value);

    Printer* printer_ = nullptr;
    std::shared_ptr<MCUPwm> mcuFan_;
    std::shared_ptr<MCUDigitalOut> enablePin_;
    std::unique_ptr<GCodeRequestQueue> gcrq_;
    FanTachometer tachometer_;
    double maxPower_ = 0.;
    double kickStartTime_ = 0.;
    double offBelow_ = 0.;
    double lastFanValue_ = 0.;
    double lastReqValue_ = 0.;
};

/// Upstream fan.PrinterFan — [fan] section; M106/M107 commands.
class PrinterFan : public PrinterObject {
public:
    explicit PrinterFan(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

private:
    void cmdM106(GcodeCommand& gcmd);
    void cmdM107(GcodeCommand& gcmd);

    Fan fan_;
};

// ---------------------------------------------------------------------------
// fan_generic.py — PrinterFanGeneric ([fan_generic <name>])
// ---------------------------------------------------------------------------

/// Upstream fan_generic.PrinterFanGeneric — SET_FAN_SPEED mux command
/// with SPEED or TEMPLATE parameter.
class PrinterFanGeneric : public PrinterObject {
public:
    explicit PrinterFanGeneric(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

private:
    void cmdSetFanSpeed(GcodeCommand& gcmd);
    /// Upstream _template_update.
    void templateUpdate(const std::string& text);

    Fan fan_;
    std::string fanName_;
    std::shared_ptr<PrinterTemplateEvaluator> templateEval_;
};

// ---------------------------------------------------------------------------
// heater_fan.py — PrinterHeaterFan ([heater_fan <name>])
// ---------------------------------------------------------------------------

/// Upstream heater_fan.PrinterHeaterFan — fan enabled while a heater is
/// active or above heater_temp.  No gcode commands upstream.
class PrinterHeaterFan : public PrinterObject {
public:
    explicit PrinterHeaterFan(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

private:
    void handleReady();
    /// Timer callback; returns next waketime (eventtime+1).
    double callback(double eventtime);

    PrinterHeaters* pheaters_ = nullptr;
    std::vector<std::string> heaterNames_;
    double heaterTemp_ = 0.;
    std::vector<Heater*> heaters_;
    Fan fan_;
    double fanSpeed_ = 0.;
    double lastSpeed_ = 0.;
    TimerHandle timer_;
};

// ---------------------------------------------------------------------------
// controller_fan.py — ControllerFan ([controller_fan <name>])
// ---------------------------------------------------------------------------

/// Upstream controller_fan.ControllerFan — MCU cooling fan active while
/// steppers are enabled or heaters have a target, with idle_speed tail.
class ControllerFan : public PrinterObject {
public:
    explicit ControllerFan(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

private:
    void handleConnect();
    void handleReady();
    double callback(double eventtime);

    PrinterStepperEnable* stepperEnable_ = nullptr;
    std::optional<std::vector<std::string>> stepperNames_;
    PrinterHeaters* pheaters_ = nullptr;
    std::vector<std::string> heaterNames_;
    std::vector<Heater*> heaters_;
    Fan fan_;
    double fanSpeed_ = 0.;
    double idleSpeed_ = 0.;
    int64_t idleTimeout_ = 0;
    double lastOn_ = 0.;
    double lastSpeed_ = 0.;
    TimerHandle timer_;
};

// ---------------------------------------------------------------------------
// temperature_fan.py — TemperatureFan ([temperature_fan <name>])
// ---------------------------------------------------------------------------

/// Upstream temperature_fan.ControlBangBang ('watermark' algo).
class TemperatureFanBangBang {
public:
    TemperatureFanBangBang(TemperatureFan& tf, ConfigWrapper& config);
    void temperatureCallback(double readTime, double temp);

private:
    TemperatureFan& tf_;
    double maxDelta_ = 0.;
    bool heating_ = false;
};

/// Upstream temperature_fan.ControlPID ('pid' algo).
class TemperatureFanPID {
public:
    TemperatureFanPID(TemperatureFan& tf, ConfigWrapper& config);
    void temperatureCallback(double readTime, double temp);

private:
    TemperatureFan& tf_;
    double kp_ = 0., ki_ = 0., kd_ = 0.;
    double minDerivTime_ = 0.;
    double tempIntegMax_ = 0.;
    double prevTemp_ = 0.;
    double prevTempTime_ = 0.;
    double prevTempDeriv_ = 0.;
    double prevTempInteg_ = 0.;
};

/// Upstream temperature_fan.TemperatureFan — sensor-driven fan with
/// watermark/PID control and SET_TEMPERATURE_FAN_TARGET command.
class TemperatureFan : public PrinterObject, public ITempSource {
public:
    /// Upstream constants.
    static constexpr double kKelvinToCelsius = -273.15;
    static constexpr double kMaxFanTime = 5.0;
    static constexpr double kAmbientTemp = 25.;
    static constexpr double kPidParamBase = 255.;

    explicit TemperatureFan(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

    // -- ITempSource (upstream get_temp) ---------------------------------
    std::pair<double, double> getTemp(double eventtime) override;

    // -- Control surface used by the algo classes ------------------------
    void setTfSpeed(double readTime, double value);
    double getMinSpeed() const { return minSpeed_; }
    double getMaxSpeed() const { return maxSpeed_; }

    void setTemp(double degrees);
    void setMinSpeed(double speed);
    void setMaxSpeed(double speed);

private:
    void temperatureCallback(double readTime, double temp);
    void cmdSetTemperatureFanTarget(GcodeCommand& gcmd);

    std::string name_;
    Fan fan_;
    double minTemp_ = 0., maxTemp_ = 0.;
    std::shared_ptr<TemperatureSensor> sensor_;
    double speedDelay_ = 0.;
    double maxSpeedConf_ = 0., maxSpeed_ = 0.;
    double minSpeedConf_ = 0., minSpeed_ = 0.;
    double lastTemp_ = 0.;
    double lastTempTime_ = 0.;
    double targetTempConf_ = 0., targetTemp_ = 0.;
    int algo_ = 0; // 0 = watermark (ControlBangBang), 1 = pid (ControlPID)
    std::unique_ptr<TemperatureFanBangBang> bangBang_;
    std::unique_ptr<TemperatureFanPID> pid_;
    double nextSpeedTime_ = 0.;
    double lastSpeedValue_ = 0.;
};

/// Register the KLIPPY-041 fan modules: fan, fan_generic,
/// heater_fan, controller_fan, temperature_fan.
void registerFanModules(ModuleRegistry& registry);

} // namespace tether::klipper::host
