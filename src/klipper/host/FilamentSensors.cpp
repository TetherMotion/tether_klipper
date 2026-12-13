// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file FilamentSensors.cpp
 * @brief Filament sensor modules — port of klippy/extras/
 * filament_switch_sensor.py, filament_motion_sensor.py,
 * tsl1401cl_filament_width_sensor.py and hall_filament_width_sensor.py
 * (pinned Klipper commit ce7002b). See FilamentSensors.hpp.
 */

#include "tether/klipper/host/FilamentSensors.hpp"

#include <charconv>
#include <cmath>
#include <cstdio>
#include <format>
#include <stdexcept>

#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/Extruder.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMacro.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/PauseResume.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/ToolHead.hpp"

namespace tether::klipper::host {

namespace {

/// Coroutine sleep until an absolute reactor monotonic time
/// (upstream reactor.pause(waketime) yield point; same pattern as
/// ToolHead/VirtualSdcard).
Task<void> sleepUntil(Reactor& reactor, double wakeTime)
{
    Completion<void> done(reactor);
    reactor.registerTimer(
        [done](double) -> double {
            done.complete();
            return Reactor::NEVER;
        },
        wakeTime);
    co_await done;
}

/// Fire-and-forget gcode.run_script that logs failures the way upstream's
/// reactor callback error path surfaces them.
Task<void> runScriptLogged(GcodeDispatch* gcode, Printer* printer,
                           std::string script)
{
    try
    {
        co_await gcode->runScript(script);
    }
    catch (const std::exception& e)
    {
        printer->log(std::string("Script running error: ") + e.what());
    }
    catch (...)
    {
        printer->log("Script running error");
    }
}

void spawnRunScript(GcodeDispatch* gcode, Printer* printer,
                    const std::string& script)
{
    auto task = runScriptLogged(gcode, printer, script);
    task.detach();
}

/// Upstream filament_motion_sensor.CHECK_RUNOUT_TIMEOUT.
constexpr double kCheckRunoutTimeout = 0.250;
/// Upstream ADC_* constants (both width sensor modules).
constexpr double kAdcReportTime = 0.500;
constexpr double kTslSampleTime = 0.001;
constexpr int kTslSampleCount = 8;
constexpr double kHallSampleTime = 0.030;
constexpr int kHallSampleCount = 15;
constexpr double kMeasurementIntervalMmTsl = 10.;

/// Last whitespace-separated word of a section name (upstream
/// config.get_name().split()[-1]).
std::string lastNameWord(const std::string& section)
{
    const size_t pos = section.find_last_of(" \t");
    return pos == std::string::npos ? section : section.substr(pos + 1);
}

/// Extract an ADC pin object via the 'pins' printer object
/// (upstream ppins.setup_pin('adc', pin)).
AdcPin* setupAdcPin(Printer& printer, const std::string& pinDesc,
                    std::shared_ptr<PrinterObject>& keepAlive)
{
    auto pinsObj = printer.lookupObject("pins", nullptr);
    auto* pins = dynamic_cast<PrinterPins*>(pinsObj.get());
    if (!pins)
        throw ConfigError("filament width sensor requires the 'pins' object");
    auto obj = pins->setupPin("adc", pinDesc);
    auto* adc = dynamic_cast<AdcPin*>(obj.get());
    if (!adc)
        throw ConfigError("filament width sensor pin '" + pinDesc +
                          "' did not produce an adc pin object");
    keepAlive = std::move(obj);
    return adc;
}

/// Upstream round(x, n) — Python uses round-half-even; nearbyint matches
/// under the default FE_TONEAREST rounding mode.
double pyRound(double v, int digits)
{
    const double scale = std::pow(10.0, digits);
    return std::nearbyint(v * scale) / scale;
}

int64_t pyRoundInt(double v)
{
    return static_cast<int64_t>(std::nearbyint(v));
}

} // namespace

// ---------------------------------------------------------------------------
// RunoutHelper (filament_switch_sensor.RunoutHelper)
// ---------------------------------------------------------------------------

RunoutHelper::RunoutHelper(ConfigWrapper& config)
    : printer_(config.getPrinter())
    , reactor_(&printer_->reactor())
    , name_(lastNameWord(config.getName()))
{
    auto gcodeObj = printer_->lookupObject("gcode", nullptr);
    gcode_ = dynamic_cast<GcodeDispatch*>(gcodeObj.get());
    if (!gcode_)
        throw ConfigError("filament sensor requires the 'gcode' object");

    // Upstream: self.gcode_macro = self.printer.load_object(config,
    // 'gcode_macro') — always required (used for runout/insert templates).
    auto gcmObj = printer_->loadObject(config, "gcode_macro");
    gcodeMacro_ = dynamic_cast<PrinterGCodeMacro*>(gcmObj.get());
    if (!gcodeMacro_)
        throw ConfigError(
            "filament sensor requires the 'gcode_macro' object");

    runoutPause_ = config.getBoolOr("pause_on_runout", true)
                       .value_or(true);
    if (runoutPause_) {
        auto prObj = printer_->loadObject(config, "pause_resume");
        pauseResume_ = dynamic_cast<PauseResume*>(prObj.get());
        if (!pauseResume_)
            throw ConfigError(
                "filament sensor pause_on_runout requires the "
                "'pause_resume' object");
    }

    // Upstream: runout_gcode loaded when pause is on OR the option exists.
    // loadTemplate always returns a template name (possibly rendering to
    // an empty script), so presence must be tracked separately — upstream
    // checks `is not None`.
    const bool hasRunoutGcode =
        config.getOr("runout_gcode", std::optional<std::string>{})
            .has_value();
    hasRunoutGcode_ = runoutPause_ || hasRunoutGcode;
    if (hasRunoutGcode_)
        runoutGcode_ =
            gcodeMacro_->loadTemplate(config, "runout_gcode", "");
    hasInsertGcode_ =
        config.getOr("insert_gcode", std::optional<std::string>{})
            .has_value();
    if (hasInsertGcode_)
        insertGcode_ = gcodeMacro_->loadTemplate(config, "insert_gcode");

    pauseDelay_ = config.getFloatOr("pause_delay", 0.5,
                                    std::nullopt, std::nullopt,
                                    0., std::nullopt)
                      .value_or(0.5);
    eventDelay_ = config.getFloatOr("event_delay", 3.,
                                    0., std::nullopt,
                                    std::nullopt, std::nullopt)
                      .value_or(3.);

    // Upstream registers 'klippy:ready' -> _handle_ready.
    printer_->registerEventHandler(
        "klippy:ready", [this](const EventArgs&) -> StatusValue {
            handleReady();
            return statusNull();
        });

    // Upstream register_mux_command for both commands, keyed by SENSOR.
    gcode_->registerMuxCommand(
        "QUERY_FILAMENT_SENSOR", "SENSOR", name_,
        [this](GcodeCommand& g) { cmdQueryFilamentSensor(g); },
        "Query the status of the Filament Sensor");
    gcode_->registerMuxCommand(
        "SET_FILAMENT_SENSOR", "SENSOR", name_,
        [this](GcodeCommand& g) { cmdSetFilamentSensor(g); },
        "Sets the filament sensor on/off");
}

void RunoutHelper::handleReady()
{
    minEventSystime_ = reactor_->monotonic() + 2.;
}

bool RunoutHelper::isPrinting() const
{
    // Upstream: idle_timeout.get_status(now)["state"] == "Printing".
    // The host2 tree has no idle_timeout module yet; a missing object
    // means "not printing" (documented deviation — upstream would raise).
    auto obj = printer_->lookupObject("idle_timeout", nullptr);
    if (!obj)
        return false;
    const StatusMap status = obj->getStatus(reactor_->monotonic());
    auto it = status.items.find("state");
    if (it == status.items.end())
        return false;
    if (const auto* s = std::get_if<std::string>(&it->second.data))
        return *s == "Printing";
    return false;
}

void RunoutHelper::noteFilamentPresent(double eventtime,
                                       bool isFilamentPresent)
{
    if (isFilamentPresent == filamentPresent_)
        return;
    filamentPresent_ = isFilamentPresent;

    if (eventtime < minEventSystime_ || !sensorEnabled_) {
        // do not process during the initialization time, duplicates,
        // during the event delay time, while an event is running, or
        // when the sensor is disabled
        return;
    }
    const bool printing = isPrinting();
    const double now = reactor_->monotonic();
    // Perform filament action associated with status change (if any)
    if (isFilamentPresent) {
        if (!printing && hasInsertGcode_) {
            // insert detected
            minEventSystime_ = Reactor::NEVER;
            printer_->log(std::format(
                "Filament Sensor {}: insert event detected, Time {:.2f}",
                name_, now));
            reactor_->registerCallback(
                [this](double et) { insertEventHandler(et); });
        }
    } else if (printing && hasRunoutGcode_) {
        // runout detected
        minEventSystime_ = Reactor::NEVER;
        printer_->log(std::format(
            "Filament Sensor {}: runout event detected, Time {:.2f}",
            name_, now));
        reactor_->registerCallback(
            [this](double et) { runoutEventHandler(et); });
    }
}

void RunoutHelper::runoutEventHandler(double eventtime)
{
    // Pausing from inside an event requires that the pause portion
    // of pause_resume execute immediately.
    if (runoutPause_ && pauseResume_)
        pauseResume_->sendPauseCommand();
    // Upstream reactor.pause(eventtime + pause_delay) then _exec_gcode;
    // the coroutine form yields the reactor for the same delay.
    auto task = runoutEventTask(eventtime);
    task.detach();
}

Task<void> RunoutHelper::runoutEventTask(double eventtime)
{
    if (runoutPause_)
        co_await sleepUntil(*reactor_, eventtime + pauseDelay_);
    // Upstream pause_prefix is "PAUSE\n" only when runout_pause ran the
    // pause_resume send_pause_command path.
    co_await execGcode(runoutPause_ ? "PAUSE\n" : "", runoutGcode_);
}

void RunoutHelper::insertEventHandler(double /*eventtime*/)
{
    auto task = execGcode("", insertGcode_);
    task.detach();
}

Task<void> RunoutHelper::execGcode(const std::string& prefix,
                                   const std::string& templateName)
{
    try
    {
        auto rendered =
            gcodeMacro_->renderMacroTemplate(templateName, {}, {}, "");
        if (!rendered)
            throw CommandError(rendered.error().message());
        co_await gcode_->runScript(prefix + *rendered + "\nM400");
    }
    catch (const std::exception& e)
    {
        // Upstream: logging.exception("Script running error")
        printer_->log(std::string("Script running error: ") + e.what());
    }
    catch (...)
    {
        printer_->log("Script running error");
    }
    minEventSystime_ = reactor_->monotonic() + eventDelay_;
}

StatusMap RunoutHelper::getStatus(double /*eventtime*/)
{
    StatusMap out;
    out.items["filament_detected"] = statusBool(filamentPresent_);
    out.items["enabled"] = statusBool(sensorEnabled_);
    return out;
}

void RunoutHelper::cmdQueryFilamentSensor(GcodeCommand& gcmd)
{
    gcmd.responder()->respondInfo(
        std::string("Filament Sensor ") + name_ +
        (filamentPresent_ ? ": filament detected"
                          : ": filament not detected"));
}

void RunoutHelper::cmdSetFilamentSensor(GcodeCommand& gcmd)
{
    sensorEnabled_ = gcmd.getInt("ENABLE", 1) != 0;
}

// ---------------------------------------------------------------------------
// filament_switch_sensor.SwitchSensor
// ---------------------------------------------------------------------------

FilamentSwitchSensor::FilamentSwitchSensor(ConfigWrapper& config)
    : PrinterObject(config.getPrinter()), runout_(config)
{
    auto* printer = config.getPrinter();
    auto buttonsObj = printer->loadObject(config, "buttons");
    auto* buttons = dynamic_cast<Buttons*>(buttonsObj.get());
    if (!buttons)
        throw ConfigError("filament_switch_sensor requires the 'buttons' "
                          "object");
    const std::string switchPin = config.get("switch_pin");
    buttons->registerDebounceButton(
        switchPin,
        [this](double eventtime, int state) {
            runout_.noteFilamentPresent(eventtime, state != 0);
        },
        config);
}

// ---------------------------------------------------------------------------
// filament_motion_sensor.EncoderSensor
// ---------------------------------------------------------------------------

FilamentMotionSensor::FilamentMotionSensor(ConfigWrapper& config)
    : PrinterObject(config.getPrinter()), runout_(config)
{
    printer_ = config.getPrinter();
    reactor_ = &printer_->reactor();
    extruderName_ = config.get("extruder");
    detectionLength_ = config.getFloatOr("detection_length", 7.,
                                         std::nullopt, std::nullopt,
                                         0., std::nullopt)
                           .value_or(7.);

    auto buttonsObj = printer_->loadObject(config, "buttons");
    auto* buttons = dynamic_cast<Buttons*>(buttonsObj.get());
    if (!buttons)
        throw ConfigError("filament_motion_sensor requires the 'buttons' "
                          "object");
    buttons->registerButtons(
        {config.get("switch_pin")},
        [this](double eventtime, int /*state*/) {
            encoderEvent(eventtime, 0);
        });

    // Upstream event handlers.
    printer_->registerEventHandler(
        "klippy:ready", [this](const EventArgs&) -> StatusValue {
            handleReady();
            return statusNull();
        });
    printer_->registerEventHandler(
        "idle_timeout:printing", [this](const EventArgs&) -> StatusValue {
            handlePrinting();
            return statusNull();
        });
    printer_->registerEventHandler(
        "idle_timeout:ready", [this](const EventArgs&) -> StatusValue {
            handleNotPrinting();
            return statusNull();
        });
    printer_->registerEventHandler(
        "idle_timeout:idle", [this](const EventArgs&) -> StatusValue {
            handleNotPrinting();
            return statusNull();
        });
}

FilamentMotionSensor::~FilamentMotionSensor() = default;

void FilamentMotionSensor::handleReady()
{
    auto extruderObj = printer_->lookupObject(extruderName_);
    // Upstream looks up an object exposing find_past_position; the host2
    // equivalent is PrinterExtruder / PrinterExtruderStepper.
    if (auto* pe = dynamic_cast<PrinterExtruder*>(extruderObj.get())) {
        findPastPosition_ = [pe](double pt) {
            return pe->findPastPosition(pt);
        };
    } else if (auto* pes =
                   dynamic_cast<PrinterExtruderStepper*>(extruderObj.get())) {
        findPastPosition_ = [pes](double pt) {
            return pes->findPastPosition(pt);
        };
    } else {
        throw ConfigError("filament_motion_sensor extruder '" +
                          extruderName_ +
                          "' has no find_past_position support");
    }
    auto mcuObj = printer_->lookupObject("mcu", nullptr);
    mcu_ = dynamic_cast<Mcu*>(mcuObj.get());
    if (!mcu_)
        throw ConfigError("filament_motion_sensor requires the 'mcu' object");
    updateFilamentRunoutPos(reactor_->monotonic());
    posUpdateTimer_ = reactor_->registerTimer(
        [this](double et) { return extruderPosUpdateEvent(et); });
    ready_ = true;
}

void FilamentMotionSensor::handlePrinting()
{
    if (posUpdateTimer_)
        reactor_->updateTimer(posUpdateTimer_, Reactor::NOW);
}

void FilamentMotionSensor::handleNotPrinting()
{
    if (posUpdateTimer_)
        reactor_->updateTimer(posUpdateTimer_, Reactor::NEVER);
}

void FilamentMotionSensor::updateFilamentRunoutPos(double eventtime)
{
    filamentRunoutPos_ = getExtruderPos(eventtime) + detectionLength_;
}

double FilamentMotionSensor::getExtruderPos(double eventtime)
{
    const double printTime = mcu_->estimatedPrintTime(eventtime);
    return findPastPosition_ ? findPastPosition_(printTime) : 0.;
}

double FilamentMotionSensor::extruderPosUpdateEvent(double eventtime)
{
    const double extruderPos = getExtruderPos(eventtime);
    // Check for filament runout
    runout_.noteFilamentPresent(eventtime,
                                extruderPos < filamentRunoutPos_);
    return eventtime + kCheckRunoutTimeout;
}

void FilamentMotionSensor::encoderEvent(double eventtime, int /*state*/)
{
    if (!ready_)
        return;
    updateFilamentRunoutPos(eventtime);
    // Check for filament insertion — filament is always assumed present
    // on an encoder event (upstream ignores the state value).
    runout_.noteFilamentPresent(eventtime, true);
}

// ---------------------------------------------------------------------------
// Shared ADC width-sensor plumbing
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// tsl1401cl_filament_width_sensor.FilamentWidthSensor
// ---------------------------------------------------------------------------

Tsl1401clFilamentWidthSensor::Tsl1401clFilamentWidthSensor(
    ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    printer_ = config.getPrinter();
    reactor_ = &printer_->reactor();

    const std::string pin = config.get("pin");
    nominalDia_ = config.getFloat("default_nominal_filament_diameter",
                                  std::nullopt, std::nullopt,
                                  1., std::nullopt, true);
    measurementDelay_ = config.getFloat("measurement_delay",
                                        std::nullopt, std::nullopt,
                                        0., std::nullopt, true);
    const double maxDiff = config.getFloat("max_difference",
                                           std::nullopt, std::nullopt,
                                           0., std::nullopt, true);
    maxDiameter_ = nominalDia_ + maxDiff;
    minDiameter_ = nominalDia_ - maxDiff;
    isActive_ = true;

    adc_ = setupAdcPin(*printer_, pin, adcObj_);
    adc_->setupAdcSample(kAdcReportTime, kTslSampleTime, kTslSampleCount);
    adc_->setupAdcCallback(
        [this](const std::vector<AdcSample>& samples) {
            adcCallback(samples);
        });

    gcode_ = dynamic_cast<GcodeDispatch*>(
        printer_->lookupObject("gcode", nullptr).get());
    if (!gcode_)
        throw ConfigError(
            "tsl1401cl_filament_width_sensor requires the 'gcode' object");

    updateTimer_ = reactor_->registerTimer(
        [this](double et) { return extrudeFactorUpdateEvent(et); });

    printer_->registerEventHandler(
        "klippy:ready", [this](const EventArgs&) -> StatusValue {
            handleReady();
            return statusNull();
        });

    gcode_->registerCommand(
        "QUERY_FILAMENT_WIDTH",
        [this](GcodeCommand& g) { cmdQueryFilamentWidth(g); }, false,
        "Query filament width");
    gcode_->registerCommand(
        "RESET_FILAMENT_WIDTH_SENSOR",
        [this](GcodeCommand& g) { cmdResetFilamentWidthSensor(g); }, false,
        "Reset filament width sensor");
    gcode_->registerCommand(
        "DISABLE_FILAMENT_WIDTH_SENSOR",
        [this](GcodeCommand& g) { cmdDisableFilamentWidthSensor(g); }, false,
        "Disable filament width sensor");
    gcode_->registerCommand(
        "ENABLE_FILAMENT_WIDTH_SENSOR",
        [this](GcodeCommand& g) { cmdEnableFilamentWidthSensor(g); }, false,
        "Enable filament width sensor");
}

void Tsl1401clFilamentWidthSensor::adcCallback(
    const std::vector<AdcSample>& samples)
{
    if (samples.empty())
        return;
    // read sensor value — upstream uses samples[-1]
    lastReading_ = pyRound(samples.back().second * 5., 2);
}

void Tsl1401clFilamentWidthSensor::handleReady()
{
    auto thObj = printer_->lookupObject("toolhead", nullptr);
    toolhead_ = dynamic_cast<ToolHead*>(thObj.get());
    if (!toolhead_)
        throw ConfigError(
            "tsl1401cl_filament_width_sensor requires the 'toolhead' object");
    reactor_->updateTimer(updateTimer_, Reactor::NOW);
}

void Tsl1401clFilamentWidthSensor::updateFilamentArray(double lastEpos)
{
    // Fill array (upstream update_filament_array).
    if (!filamentArray_.empty()) {
        const double nextReadingPosition =
            filamentArray_.back().first + kMeasurementIntervalMmTsl;
        if (nextReadingPosition <=
            (lastEpos + measurementDelay_)) {
            filamentArray_.emplace_back(lastEpos + measurementDelay_,
                                        lastReading_);
        }
    } else {
        filamentArray_.emplace_back(measurementDelay_ + lastEpos,
                                    lastReading_);
    }
}

double Tsl1401clFilamentWidthSensor::extrudeFactorUpdateEvent(
    double eventtime)
{
    if (!toolhead_)
        return eventtime + 1.;
    // Update extrude factor
    const Coord pos = toolhead_->getPosition();
    const double lastEpos = pos.size() > 3 ? pos[3] : 0.;
    updateFilamentArray(lastEpos);
    // Does filament exist
    if (lastReading_ > 0.5) {
        if (!filamentArray_.empty()) {
            const double pendingPosition = filamentArray_.front().first;
            if (pendingPosition <= lastEpos) {
                const auto item = filamentArray_.front();
                filamentArray_.pop_front();
                const double filamentWidth = item.second;
                if (filamentWidth <= maxDiameter_ &&
                    filamentWidth >= minDiameter_) {
                    const int64_t percentage = pyRoundInt(
                        nominalDia_ * nominalDia_ /
                        (filamentWidth * filamentWidth) * 100.);
                    spawnRunScript(gcode_, printer_,
                                   "M221 S" + std::to_string(percentage));
                } else {
                    spawnRunScript(gcode_, printer_, "M221 S100");
                }
            }
        }
    } else {
        spawnRunScript(gcode_, printer_, "M221 S100");
        filamentArray_.clear();
    }

    if (isActive_)
        return eventtime + 1.;
    return Reactor::NEVER;
}

void Tsl1401clFilamentWidthSensor::cmdQueryFilamentWidth(GcodeCommand& gcmd)
{
    if (lastReading_ > 0) {
        gcmd.responder()->respondInfo(
            std::format("Filament dia (measured mm): {}", lastReading_));
    } else {
        gcmd.responder()->respondInfo("Filament NOT present");
    }
}

void Tsl1401clFilamentWidthSensor::cmdResetFilamentWidthSensor(
    GcodeCommand& gcmd)
{
    filamentArray_.clear();
    gcmd.responder()->respondInfo("Filament width measurements cleared!");
    // Set extrude multiplier to 100%
    gcode_->runScriptFromCommand("M221 S100");
}

void Tsl1401clFilamentWidthSensor::cmdEnableFilamentWidthSensor(
    GcodeCommand& gcmd)
{
    std::string response = "Filament width sensor Turned On";
    if (isActive_) {
        response = "Filament width sensor is already On";
    } else {
        isActive_ = true;
        reactor_->updateTimer(updateTimer_, Reactor::NOW);
    }
    gcmd.responder()->respondInfo(response);
}

void Tsl1401clFilamentWidthSensor::cmdDisableFilamentWidthSensor(
    GcodeCommand& gcmd)
{
    std::string response = "Filament width sensor Turned Off";
    if (!isActive_) {
        response = "Filament width sensor is already Off";
    } else {
        isActive_ = false;
        reactor_->updateTimer(updateTimer_, Reactor::NEVER);
        filamentArray_.clear();
        gcode_->runScriptFromCommand("M221 S100");
    }
    gcmd.responder()->respondInfo(response);
}

// ---------------------------------------------------------------------------
// hall_filament_width_sensor.HallFilamentWidthSensor
// ---------------------------------------------------------------------------

HallFilamentWidthSensor::HallFilamentWidthSensor(ConfigWrapper& config)
    : PrinterObject(config.getPrinter()), runout_(config)
{
    printer_ = config.getPrinter();
    reactor_ = &printer_->reactor();

    dia1_ = config.getFloatOr("cal_dia1", 1.5).value_or(1.5);
    dia2_ = config.getFloatOr("cal_dia2", 2.0).value_or(2.0);
    rawDia1_ = config.getIntOr("raw_dia1", 9500).value_or(9500);
    rawDia2_ = config.getIntOr("raw_dia2", 10500).value_or(10500);
    measurementIntervalMm_ =
        config.getIntOr("measurement_interval", 10).value_or(10);
    nominalDia_ = config.getFloat("default_nominal_filament_diameter",
                                  std::nullopt, std::nullopt,
                                  1., std::nullopt, true);
    measurementDelay_ = config.getFloat("measurement_delay",
                                        std::nullopt, std::nullopt,
                                        0., std::nullopt, true);
    const double maxDiff = config.getFloatOr("max_difference", 0.2)
                               .value_or(0.2);
    maxDiameter_ = nominalDia_ + maxDiff;
    minDiameter_ = nominalDia_ - maxDiff;
    isActive_ = config.getBoolOr("enable", false).value_or(false);
    runoutDiaMin_ = config.getFloatOr("min_diameter", 1.0).value_or(1.0);
    runoutDiaMax_ = config.getFloatOr("max_diameter", maxDiameter_)
                        .value_or(maxDiameter_);
    isLog_ = config.getBoolOr("logging", false).value_or(false);
    flowCompensation_ =
        config.getBoolOr("enable_flow_compensation", true).value_or(true);
    useCurrentDiaWhileDelay_ =
        config.getBoolOr("use_current_dia_while_delay", false)
            .value_or(false);
    diameter_ = nominalDia_;
    filamentWidth_ = nominalDia_;

    if (rawDia1_ == rawDia2_) {
        throw ConfigError(
            "hall_filament_width_sensor: raw_dia1 and raw_dia2 must be"
            " different");
    }
    if (minDiameter_ <= 0) {
        throw ConfigError(
            "hall_filament_width_sensor: max_difference must be less than"
            " default_nominal_filament_diameter");
    }

    adc1_ = setupAdcPin(*printer_, config.get("adc1"), adcObj1_);
    adc1_->setupAdcSample(kAdcReportTime, kHallSampleTime,
                          kHallSampleCount);
    adc1_->setupAdcCallback(
        [this](const std::vector<AdcSample>& samples) {
            adcCallback(samples);
        });
    adc2_ = setupAdcPin(*printer_, config.get("adc2"), adcObj2_);
    adc2_->setupAdcSample(kAdcReportTime, kHallSampleTime,
                          kHallSampleCount);
    adc2_->setupAdcCallback(
        [this](const std::vector<AdcSample>& samples) {
            adc2Callback(samples);
        });

    updateTimer_ = reactor_->registerTimer(
        [this](double et) { return extrudeFactorUpdateEvent(et); });

    gcode_ = dynamic_cast<GcodeDispatch*>(
        printer_->lookupObject("gcode", nullptr).get());
    if (!gcode_)
        throw ConfigError(
            "hall_filament_width_sensor requires the 'gcode' object");

    printer_->registerEventHandler(
        "klippy:ready", [this](const EventArgs&) -> StatusValue {
            handleReady();
            return statusNull();
        });

    gcode_->registerCommand(
        "QUERY_FILAMENT_WIDTH",
        [this](GcodeCommand& g) { cmdQueryFilamentWidth(g); }, false,
        "Report the filament width in mm and show sensor status");
    gcode_->registerCommand(
        "RESET_FILAMENT_WIDTH_SENSOR",
        [this](GcodeCommand& g) { cmdResetFilamentWidthSensor(g); }, false,
        "Clear all filament width readings");
    gcode_->registerCommand(
        "DISABLE_FILAMENT_WIDTH_SENSOR",
        [this](GcodeCommand& g) { cmdDisableFilamentWidthSensor(g); }, false,
        "Disable the filament width sensor");
    gcode_->registerCommand(
        "ENABLE_FILAMENT_WIDTH_SENSOR",
        [this](GcodeCommand& g) { cmdEnableFilamentWidthSensor(g); }, false,
        "Enable the filament width sensor and enable or disable flow "
        "compensation");
    gcode_->registerCommand(
        "QUERY_RAW_FILAMENT_WIDTH",
        [this](GcodeCommand& g) { cmdQueryRawFilamentWidth(g); }, false,
        "Report the raw filament width sensor values");
    gcode_->registerCommand(
        "ENABLE_FILAMENT_WIDTH_LOG",
        [this](GcodeCommand& g) { cmdEnableFilamentWidthLog(g); }, false,
        "Enable filament width sensor logging");
    gcode_->registerCommand(
        "DISABLE_FILAMENT_WIDTH_LOG",
        [this](GcodeCommand& g) { cmdDisableFilamentWidthLog(g); }, false,
        "Disable filament width sensor logging");

    // Upstream: runout_helper created last; sensor_enabled follows 'enable'.
    runout_.setSensorEnabled(isActive_);
}

void HallFilamentWidthSensor::adcCallback(
    const std::vector<AdcSample>& samples)
{
    if (samples.empty())
        return;
    lastReading1_ = std::nearbyint(samples.back().second * 10000.);
}

void HallFilamentWidthSensor::adc2Callback(
    const std::vector<AdcSample>& samples)
{
    if (samples.empty())
        return;
    lastReading2_ = std::nearbyint(samples.back().second * 10000.);
    if (isActive_) {
        // calculate diameter (upstream two-point linear calibration)
        const double diameterNew = pyRound(
            (dia2_ - dia1_) / (static_cast<double>(rawDia2_ - rawDia1_)) *
                    ((lastReading1_ + lastReading2_) -
                     static_cast<double>(rawDia1_)) +
                dia1_,
            2);
        diameter_ = (5.0 * diameter_ + diameterNew) / 6.;
    } else {
        diameter_ = nominalDia_;
    }
}

void HallFilamentWidthSensor::handleReady()
{
    auto thObj = printer_->lookupObject("toolhead", nullptr);
    toolhead_ = dynamic_cast<ToolHead*>(thObj.get());
    if (!toolhead_)
        throw ConfigError(
            "hall_filament_width_sensor requires the 'toolhead' object");
    reactor_->updateTimer(updateTimer_, Reactor::NOW);
}

void HallFilamentWidthSensor::updateFilamentArray(double lastEpos)
{
    if (!filamentArray_.empty()) {
        const double nextReadingPosition =
            filamentArray_.back().first +
            static_cast<double>(measurementIntervalMm_);
        if (nextReadingPosition <= (lastEpos + measurementDelay_)) {
            filamentArray_.emplace_back(lastEpos + measurementDelay_,
                                        diameter_);
            if (isLog_) {
                gcode_->respondInfo(
                    std::format("Filament width:{:.3f}", diameter_));
            }
        }
    } else {
        filamentArray_.emplace_back(measurementDelay_ + lastEpos,
                                    diameter_);
        firstExtruderUpdatePosition_ = measurementDelay_ + lastEpos;
    }
}

double HallFilamentWidthSensor::extrudeFactorUpdateEvent(
    double eventtime)
{
    // Handle any pending disable/clear operations
    if (sensorDisablePending_ || flowCompDisablePending_ ||
        arrayClearPending_) {
        spawnRunScript(gcode_, printer_, "M221 S100");
    }
    if (arrayClearPending_) {
        arrayClearPending_ = false;
        filamentArray_.clear();
    }
    if (flowCompDisablePending_) {
        flowCompDisablePending_ = false;
    }
    if (sensorDisablePending_) {
        sensorDisablePending_ = false;
        filamentArray_.clear();
        isActive_ = false;
        runout_.setSensorEnabled(false);
        runout_.noteFilamentPresent(eventtime, true);
        return Reactor::NEVER;
    }
    if (!toolhead_)
        return eventtime + 1.;
    // Update extrude factor
    const Coord pos = toolhead_->getPosition();
    const double lastEpos = pos.size() > 3 ? pos[3] : 0.;
    updateFilamentArray(lastEpos);
    // Check runout
    runout_.noteFilamentPresent(
        eventtime, runoutDiaMin_ <= diameter_ && diameter_ <= runoutDiaMax_);
    // Does filament exist
    if (diameter_ > runoutDiaMin_) {
        if (!filamentArray_.empty()) {
            const double pendingPosition = filamentArray_.front().first;
            if (pendingPosition <= lastEpos) {
                const auto item = filamentArray_.front();
                filamentArray_.pop_front();
                filamentWidth_ = item.second;
            } else {
                if (useCurrentDiaWhileDelay_ &&
                    firstExtruderUpdatePosition_ == pendingPosition) {
                    filamentWidth_ = diameter_;
                } else if (firstExtruderUpdatePosition_ ==
                           pendingPosition) {
                    filamentWidth_ = nominalDia_;
                }
            }
            if (flowCompensation_) {
                if (filamentWidth_ <= maxDiameter_ &&
                    filamentWidth_ >= minDiameter_) {
                    const int64_t percentage = pyRoundInt(
                        nominalDia_ * nominalDia_ /
                        (filamentWidth_ * filamentWidth_) * 100.);
                    spawnRunScript(gcode_, printer_,
                                   "M221 S" + std::to_string(percentage));
                } else {
                    spawnRunScript(gcode_, printer_, "M221 S100");
                }
            }
        }
    } else {
        if (flowCompensation_)
            spawnRunScript(gcode_, printer_, "M221 S100");
        filamentArray_.clear();
    }

    if (isActive_)
        return eventtime + 1.;
    return Reactor::NEVER;
}

void HallFilamentWidthSensor::cmdQueryFilamentWidth(GcodeCommand& gcmd)
{
    std::string response = "Filament diameter: ";
    if (isActive_) {
        response += std::format("{:.3f} mm", diameter_);
    } else {
        response += "sensor disabled";
    }
    response += "\nFilament state:";
    if (isActive_) {
        // upstream reads runout_helper.filament_present directly
        const StatusMap rs = runout_.getStatus(0.);
        auto it = rs.items.find("filament_detected");
        const bool present =
            it != rs.items.end() &&
            std::holds_alternative<bool>(it->second.data) &&
            std::get<bool>(it->second.data);
        response += present ? " present" : " not present";
    } else {
        response += " sensor disabled";
    }
    response += "\nWidth sensor:";
    response += isActive_ ? " ON" : " OFF";
    response += "\nFlow compensation:";
    response += flowCompensation_ ? " ON" : " OFF";
    gcmd.responder()->respondInfo(response);
}

void HallFilamentWidthSensor::cmdResetFilamentWidthSensor(
    GcodeCommand& gcmd)
{
    filamentArray_.clear();
    if (isActive_) {
        arrayClearPending_ = true;
    } else {
        gcode_->runScriptFromCommand("M221 S100");
    }
    gcmd.responder()->respondInfo("Filament width measurements cleared!");
}

void HallFilamentWidthSensor::cmdEnableFilamentWidthSensor(
    GcodeCommand& gcmd)
{
    // Upstream: FLOW_COMPENSATION optional int param (0/1).
    if (gcmd.params().find("FLOW_COMPENSATION") != nullptr) {
        const int64_t flowComp =
            gcmd.getInt("FLOW_COMPENSATION", 0, 0, 1);
        if (flowCompensation_ && !flowComp) {
            flowCompDisablePending_ = true;
            flowCompensation_ = false;
        } else if (!flowCompensation_ && flowComp) {
            flowCompDisablePending_ = false;
            flowCompensation_ = true;
        }
    }

    const bool wasActive = isActive_;
    isActive_ = true;
    runout_.setSensorEnabled(true);
    std::string response =
        "Filament width sensor: ON\nFlow compensation: ";
    response += flowCompensation_ ? "ON" : "OFF";
    if (!wasActive) {
        sensorDisablePending_ = false;
        reactor_->updateTimer(updateTimer_, Reactor::NOW);
    }
    gcmd.responder()->respondInfo(response);
}

void HallFilamentWidthSensor::cmdDisableFilamentWidthSensor(
    GcodeCommand& gcmd)
{
    const std::string response = "Filament width sensor: OFF";
    if (isActive_) {
        sensorDisablePending_ = true;
    } else {
        filamentArray_.clear();
        runout_.setSensorEnabled(false);
        // Upstream passes self.reactor.NOW (0.0) as the eventtime here.
        runout_.noteFilamentPresent(Reactor::NOW, true);
        gcode_->runScriptFromCommand("M221 S100");
    }
    gcmd.responder()->respondInfo(response);
}

void HallFilamentWidthSensor::cmdQueryRawFilamentWidth(GcodeCommand& gcmd)
{
    gcmd.responder()->respondInfo(
        "ADC1=" + std::to_string(static_cast<int64_t>(lastReading1_)) +
        " ADC2=" + std::to_string(static_cast<int64_t>(lastReading2_)) +
        " RAW=" +
            std::to_string(static_cast<int64_t>(lastReading1_ +
                                                lastReading2_)));
}

void HallFilamentWidthSensor::cmdEnableFilamentWidthLog(GcodeCommand& gcmd)
{
    isLog_ = true;
    gcmd.responder()->respondInfo("Filament width logging: ON");
}

void HallFilamentWidthSensor::cmdDisableFilamentWidthLog(
    GcodeCommand& gcmd)
{
    isLog_ = false;
    gcmd.responder()->respondInfo("Filament width logging: OFF");
}

StatusMap HallFilamentWidthSensor::getStatus(double /*eventtime*/)
{
    StatusMap status = runout_.getStatus(0.);
    status.items["Diameter"] = statusDouble(diameter_);
    status.items["Raw"] = statusDouble(lastReading1_ + lastReading2_);
    status.items["is_active"] = statusBool(isActive_);
    status.items["flow_compensation_enabled"] =
        statusBool(flowCompensation_);
    return status;
}

// ---------------------------------------------------------------------------
// Module registration
// ---------------------------------------------------------------------------

void registerFilamentSensorModules(ModuleRegistry& registry)
{
    // buttons.py support object (needed by the switch/motion sensors).
    registerButtonsModule(registry);

    // filament_switch_sensor.load_config_prefix.
    registry.registerModule(
        "filament_switch_sensor", ModuleKind::PrefixRequired,
        {},
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<FilamentSwitchSensor>(config);
        });

    // filament_motion_sensor.load_config_prefix.
    registry.registerModule(
        "filament_motion_sensor", ModuleKind::PrefixRequired,
        {},
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<FilamentMotionSensor>(config);
        });

    // tsl1401cl_filament_width_sensor.load_config.
    registry.registerModule(
        "tsl1401cl_filament_width_sensor", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<Tsl1401clFilamentWidthSensor>(config);
        });

    // hall_filament_width_sensor.load_config.
    registry.registerModule(
        "hall_filament_width_sensor", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<HallFilamentWidthSensor>(config);
        });
}

} // namespace tether::klipper::host
