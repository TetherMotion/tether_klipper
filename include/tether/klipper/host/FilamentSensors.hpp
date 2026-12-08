#pragma once

/**
 * @file FilamentSensors.hpp
 * @brief Host2 filament sensor modules (KLIPPY-064), porting
 * klippy/extras/filament_switch_sensor.py, filament_motion_sensor.py,
 * tsl1401cl_filament_width_sensor.py and hall_filament_width_sensor.py
 * (pinned Klipper commit ce7002b).
 *
 * The shared RunoutHelper owns pause/runout-gcode/insert-gcode behavior
 * and the QUERY_FILAMENT_SENSOR / SET_FILAMENT_SENSOR mux commands, exactly
 * like upstream.  Filament sensors do NOT emit bus events upstream at this
 * commit — runout handling calls pause_resume.send_pause_command()
 * directly and executes the configured gcode templates; there is no
 * 'filament_switch_sensor:filament_runout' event contract to match.
 */

#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/Buttons.hpp"
#include "tether/klipper/host/McuAdc.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class GcodeDispatch;
class ModuleRegistry;
class Mcu;
class PauseResume;
class PrinterGCodeMacro;
class Printer;
class ToolHead;

/**
 * @brief Upstream filament_switch_sensor.RunoutHelper — shared runout /
 * insert detection state machine.  Not itself a printer object; sensor
 * modules expose its get_status() as their own.
 */
class RunoutHelper {
public:
    explicit RunoutHelper(ConfigWrapper& config);

    /// Upstream note_filament_present(eventtime, is_filament_present).
    void noteFilamentPresent(double eventtime, bool isFilamentPresent);

    /// Upstream get_status(eventtime).
    StatusMap getStatus(double eventtime);

    /// Upstream runout_helper.sensor_enabled (public attribute upstream).
    bool sensorEnabled() const { return sensorEnabled_; }
    void setSensorEnabled(bool enabled) { sensorEnabled_ = enabled; }

private:
    /// Upstream _handle_ready (klippy:ready).
    void handleReady();
    /// Upstream _runout_event_handler.
    void runoutEventHandler(double eventtime);
    /// Upstream _insert_event_handler.
    void insertEventHandler(double eventtime);
    /// Upstream _exec_gcode(prefix, template): render + run_script + M400.
    Task<void> execGcode(const std::string& prefix,
                         const std::string& templateName);
    /// Coroutine form of _runout_event_handler (upstream reactor.pause
    /// delay before executing the script).
    Task<void> runoutEventTask(double eventtime);

    /// Whether idle_timeout currently reports "Printing" (upstream
    /// lookup_object("idle_timeout").get_status(now)["state"]).
    bool isPrinting() const;

    void cmdQueryFilamentSensor(GcodeCommand& gcmd);
    void cmdSetFilamentSensor(GcodeCommand& gcmd);

    Printer* printer_ = nullptr;
    Reactor* reactor_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    PauseResume* pauseResume_ = nullptr;
    PrinterGCodeMacro* gcodeMacro_ = nullptr;
    std::string name_;

    bool runoutPause_ = true;
    std::string runoutGcode_;   ///< template name (renderMacroTemplate)
    std::string insertGcode_;   ///< template name (renderMacroTemplate)
    bool hasRunoutGcode_ = false;  ///< upstream `runout_gcode is not None`
    bool hasInsertGcode_ = false;  ///< upstream `insert_gcode is not None`
    double pauseDelay_ = 0.5;
    double eventDelay_ = 3.;

    double minEventSystime_ = Reactor::NEVER;
    bool filamentPresent_ = false;
    bool sensorEnabled_ = true;
};

/**
 * @brief Upstream filament_switch_sensor.SwitchSensor — '[filament_
 * switch_sensor <name>]' debounced digital input + RunoutHelper.
 */
class FilamentSwitchSensor : public PrinterObject {
public:
    explicit FilamentSwitchSensor(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override
    {
        return runout_.getStatus(eventtime);
    }

private:
    RunoutHelper runout_;
};

/**
 * @brief Upstream filament_motion_sensor.EncoderSensor — encoder-based
 * runout detection driven by extruder position vs. detection_length.
 */
class FilamentMotionSensor : public PrinterObject {
public:
    explicit FilamentMotionSensor(ConfigWrapper& config);
    ~FilamentMotionSensor() override;

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override
    {
        return runout_.getStatus(eventtime);
    }

private:
    /// Upstream _handle_ready (klippy:ready).
    void handleReady();
    /// Upstream _handle_printing / _handle_not_printing.
    void handlePrinting();
    void handleNotPrinting();
    /// Upstream _update_filament_runout_pos.
    void updateFilamentRunoutPos(double eventtime);
    /// Upstream _get_extruder_pos.
    double getExtruderPos(double eventtime);
    /// Upstream _extruder_pos_update_event (reactor timer).
    double extruderPosUpdateEvent(double eventtime);
    /// Upstream encoder_event.
    void encoderEvent(double eventtime, int state);

    Printer* printer_ = nullptr;
    Reactor* reactor_ = nullptr;
    RunoutHelper runout_;
    std::string extruderName_;
    double detectionLength_ = 7.;
    double filamentRunoutPos_ = 0.;
    TimerHandle posUpdateTimer_;
    Mcu* mcu_ = nullptr;
    /// Resolved at klippy:ready; calls findPastPosition(printTime).
    std::function<double(double)> findPastPosition_;
    bool ready_ = false;
};

/**
 * @brief Upstream tsl1401cl_filament_width_sensor.FilamentWidthSensor —
 * '[tsl1401cl_filament_width_sensor]' single-ADC width sensor with M221
 * flow compensation.
 */
class Tsl1401clFilamentWidthSensor : public PrinterObject {
public:
    explicit Tsl1401clFilamentWidthSensor(ConfigWrapper& config);

    // -- Upstream ADC / timer callbacks ------------------------------------
    /// Upstream adc_callback(samples): keep last sample only.
    void adcCallback(const std::vector<AdcSample>& samples);
    /// Upstream handle_ready (klippy:ready).
    void handleReady();
    /// Upstream extrude_factor_update_event (1 s reactor timer).
    double extrudeFactorUpdateEvent(double eventtime);

    // -- Upstream g-code commands -------------------------------------------
    void cmdQueryFilamentWidth(GcodeCommand& gcmd);            // M407
    void cmdResetFilamentWidthSensor(GcodeCommand& gcmd);
    void cmdDisableFilamentWidthSensor(GcodeCommand& gcmd);    // M406
    void cmdEnableFilamentWidthSensor(GcodeCommand& gcmd);     // M405

    // -- Test/introspection hooks -------------------------------------------
    double lastFilamentWidthReading() const { return lastReading_; }
    bool isActive() const { return isActive_; }
    size_t filamentArraySize() const { return filamentArray_.size(); }

private:
    /// Upstream update_filament_array.
    void updateFilamentArray(double lastEpos);
    Printer* printer_ = nullptr;
    Reactor* reactor_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    ToolHead* toolhead_ = nullptr;
    AdcPin* adc_ = nullptr;
    std::shared_ptr<PrinterObject> adcObj_;
    TimerHandle updateTimer_;

    double nominalDia_ = 0.;
    double measurementDelay_ = 0.;
    double maxDiameter_ = 0.;
    double minDiameter_ = 0.;
    bool isActive_ = true;
    std::deque<std::pair<double, double>> filamentArray_;
    double lastReading_ = 0.;
};

/**
 * @brief Upstream hall_filament_width_sensor.HallFilamentWidthSensor —
 * '[hall_filament_width_sensor]' dual-ADC hall sensor with two-point
 * calibration, runout detection and optional flow compensation.
 */
class HallFilamentWidthSensor : public PrinterObject {
public:
    explicit HallFilamentWidthSensor(ConfigWrapper& config);

    // -- Upstream ADC / timer callbacks ------------------------------------
    /// Upstream adc_callback / adc2_callback.
    void adcCallback(const std::vector<AdcSample>& samples);
    void adc2Callback(const std::vector<AdcSample>& samples);
    void handleReady();
    /// Upstream extrude_factor_update_event (1 s reactor timer).
    double extrudeFactorUpdateEvent(double eventtime);

    // -- Upstream g-code commands -------------------------------------------
    void cmdQueryFilamentWidth(GcodeCommand& gcmd);            // M407
    void cmdResetFilamentWidthSensor(GcodeCommand& gcmd);
    void cmdEnableFilamentWidthSensor(GcodeCommand& gcmd);     // M405
    void cmdDisableFilamentWidthSensor(GcodeCommand& gcmd);    // M406
    void cmdQueryRawFilamentWidth(GcodeCommand& gcmd);
    void cmdEnableFilamentWidthLog(GcodeCommand& gcmd);
    void cmdDisableFilamentWidthLog(GcodeCommand& gcmd);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

    // -- Test/introspection hooks -------------------------------------------
    double diameter() const { return diameter_; }
    double filamentWidth() const { return filamentWidth_; }
    int64_t raw1() const
    {
        return static_cast<int64_t>(lastReading1_);
    }
    int64_t raw2() const
    {
        return static_cast<int64_t>(lastReading2_);
    }
    bool isActive() const { return isActive_; }
    bool flowCompensation() const { return flowCompensation_; }

private:
    /// Upstream update_filament_array.
    void updateFilamentArray(double lastEpos);

    Printer* printer_ = nullptr;
    Reactor* reactor_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    ToolHead* toolhead_ = nullptr;
    AdcPin* adc1_ = nullptr;
    AdcPin* adc2_ = nullptr;
    std::shared_ptr<PrinterObject> adcObj1_;
    std::shared_ptr<PrinterObject> adcObj2_;
    TimerHandle updateTimer_;
    RunoutHelper runout_;

    double dia1_ = 1.5, dia2_ = 2.0;
    int64_t rawDia1_ = 9500, rawDia2_ = 10500;
    int64_t measurementIntervalMm_ = 10;
    double nominalDia_ = 0.;
    double measurementDelay_ = 0.;
    double maxDiameter_ = 0., minDiameter_ = 0.;
    double runoutDiaMin_ = 1.0, runoutDiaMax_ = 0.;
    bool isLog_ = false;
    bool isActive_ = false;
    bool flowCompensation_ = true;
    bool useCurrentDiaWhileDelay_ = false;

    // Flags for deferred actions (upstream pending flags).
    bool sensorDisablePending_ = false;
    bool flowCompDisablePending_ = false;
    bool arrayClearPending_ = false;

    std::deque<std::pair<double, double>> filamentArray_;
    double lastReading1_ = 0.;
    double lastReading2_ = 0.;
    double firstExtruderUpdatePosition_ = 0.;
    double diameter_ = 0.;
    double filamentWidth_ = 0.;
};

/// Register the filament sensor modules (KLIPPY-064).
void registerFilamentSensorModules(ModuleRegistry& registry);

} // namespace tether::klipper::host
