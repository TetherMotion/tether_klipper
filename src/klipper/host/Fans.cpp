// Fans.cpp — master ports of upstream klippy/extras fan modules
// (pinned Klipper commit ce7002b): fan.py, fan_generic.py,
// heater_fan.py, controller_fan.py, temperature_fan.py.

#include "tether/klipper/host/Fans.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <format>
#include <sstream>
#include <stdexcept>

#include "tether/klipper/host/DisplayTemplates.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"

namespace tether::klipper::host {
namespace {

/// Upstream heater_fan/controller_fan PIN_MIN_TIME.
constexpr double kPinMinTime = 0.100;

/// Upstream config.get_name().split()[-1] — last whitespace word.
std::string lastWord(const std::string& section)
{
    std::istringstream iss(section);
    std::string word, last;
    while (iss >> word)
        last = word;
    return last;
}

/// Upstream config.get_name().split()[1] — second whitespace word
/// (temperature_fan uses the fixed index, not the last word).
std::string secondWord(const std::string& section)
{
    std::istringstream iss(section);
    std::string word;
    if (!(iss >> word))
        throw ConfigError("section name '" + section + "' is not valid");
    if (!(iss >> word))
        throw ConfigError("section name '" + section + "' is not valid");
    return word;
}

/// Upstream float(text) for template output — full-string parse.
double parseTemplateFloat(const std::string& text)
{
    const char* begin = text.c_str();
    char* end = nullptr;
    errno = 0;
    const double v = std::strtod(begin, &end);
    if (end == begin || errno == ERANGE)
        throw std::invalid_argument("not a float");
    // Skip trailing whitespace (Python float() allows it).
    while (*end == ' ' || *end == '\t' || *end == '\n' || *end == '\r' ||
           *end == '\f' || *end == '\v')
        ++end;
    if (*end != '\0')
        throw std::invalid_argument("trailing characters");
    return v;
}

GcodeDispatch* lookupGcode(Printer* printer)
{
    auto obj = printer->lookupObject("gcode", nullptr);
    return obj ? dynamic_cast<GcodeDispatch*>(obj.get()) : nullptr;
}

} // namespace

// ---------------------------------------------------------------------------
// fan.py — FanTachometer / Fan / PrinterFan
// ---------------------------------------------------------------------------

FanTachometer::FanTachometer(ConfigWrapper& config)
{
    Printer* printer = config.getPrinter();
    auto pin = config.getOr("tachometer_pin", std::nullopt);
    if (!pin.has_value())
        return;
    ppr_ = config.getIntOr("tachometer_ppr", 2, 1).value_or(2);
    const double pollTime = config
        .getFloatOr("tachometer_poll_interval", 0.0015,
                    std::nullopt, std::nullopt, 0.0)
        .value_or(0.0015);
    constexpr double kSampleTime = 1.;
    freqCounter_ = std::make_unique<FrequencyCounter>(
        *printer, *pin, kSampleTime, pollTime);
}

StatusValue FanTachometer::rpm() const
{
    if (freqCounter_ == nullptr)
        return statusNull();
    return statusDouble(freqCounter_->getFrequency() * 30. / ppr_);
}

Fan::Fan(ConfigWrapper& config, double defaultShutdownSpeed)
    : printer_(config.getPrinter())
    , tachometer_(config)
{
    // Read config (upstream order)
    maxPower_ = config
        .getFloatOr("max_power", 1., std::nullopt, 1., 0.)
        .value_or(1.);
    kickStartTime_ =
        config.getFloatOr("kick_start_time", 0.1, 0.).value_or(0.1);
    // Upstream: getfloat('off_below', default=0., minval=0., maxval=1.)
    // — the default is 0, NOT default_shutdown_speed.
    offBelow_ = config
        .getFloatOr("off_below", 0., 0., 1.)
        .value_or(0.);
    const double cycleTime =
        config.getFloatOr("cycle_time", 0.010,
                          std::nullopt, std::nullopt, 0.)
            .value_or(0.010);
    const bool hardwarePwm =
        config.getBoolOr("hardware_pwm", false).value_or(false);
    const double shutdownSpeed = config
        .getFloatOr("shutdown_speed", defaultShutdownSpeed, 0., 1.)
        .value_or(defaultShutdownSpeed);

    // Setup pwm object: ppins.setup_pin('pwm', config.get('pin'))
    auto pinsObj = printer_->lookupObject("pins", nullptr);
    auto* ppins = dynamic_cast<PrinterPins*>(pinsObj.get());
    if (ppins == nullptr)
        throw ConfigError("pins object not available for fan");
    auto pwmObj = ppins->setupPin("pwm", config.get("pin"));
    mcuFan_ = std::dynamic_pointer_cast<MCUPwm>(pwmObj);
    if (!mcuFan_)
        throw ConfigError("fan pin is not a PWM pin");
    mcuFan_->setupMaxDuration(0.);
    mcuFan_->setupCycleTime(cycleTime, hardwarePwm);
    const double shutdownPower =
        std::max(0., std::min(maxPower_, shutdownSpeed));
    mcuFan_->setupStartValue(0., shutdownPower);

    // Optional enable pin
    auto enablePinDesc = config.getOr("enable_pin", std::nullopt);
    if (enablePinDesc.has_value()) {
        auto doutObj = ppins->setupPin("digital_out", *enablePinDesc);
        enablePin_ = std::dynamic_pointer_cast<MCUDigitalOut>(doutObj);
        if (!enablePin_)
            throw ConfigError("fan enable_pin is not a digital_out pin");
        enablePin_->setupMaxDuration(0.);
    }

    // Create gcode request queue
    gcrq_ = std::make_unique<GCodeRequestQueue>(
        config, *mcuFan_->getMcu(),
        [this](double printTime, double value) {
            return applySpeed(printTime, value);
        });

    // Register callbacks — upstream passes print_time as args[0].
    printer_->registerEventHandler(
        "gcode:request_restart",
        [this](const EventArgs& args) -> StatusValue {
            double printTime = 0.;
            if (!args.empty()) {
                if (const auto* d = std::get_if<double>(&args[0].data))
                    printTime = *d;
            }
            handleRequestRestart(printTime);
            return statusNull();
        });
}

std::optional<std::pair<std::string, double>> Fan::applySpeed(
    double printTime, double value)
{
    if (value < offBelow_)
        value = 0.;
    value = std::max(0., std::min(maxPower_, value * maxPower_));
    if (value == lastFanValue_)
        return std::make_pair("discard", 0.);
    if (enablePin_) {
        if (value > 0 && lastFanValue_ == 0)
            enablePin_->setDigital(printTime, true);
        else if (value == 0 && lastFanValue_ > 0)
            enablePin_->setDigital(printTime, false);
    }
    if (value && kickStartTime_ &&
        (!lastFanValue_ || value - lastFanValue_ > .5)) {
        // Run fan at full speed for specified kick_start_time
        lastReqValue_ = value;
        lastFanValue_ = maxPower_;
        mcuFan_->setPwm(printTime, maxPower_);
        return std::make_pair("repeat", printTime + kickStartTime_);
    }
    lastFanValue_ = lastReqValue_ = value;
    mcuFan_->setPwm(printTime, value);
    return std::nullopt;
}

void Fan::setSpeed(double value, std::optional<double> printTime)
{
    gcrq_->sendAsyncRequest(value, printTime);
}

void Fan::setSpeedFromCommand(double value)
{
    gcrq_->queueGcodeRequest(value);
}

void Fan::handleRequestRestart(double printTime)
{
    setSpeed(0., printTime);
}

StatusMap Fan::getStatus(double eventtime)
{
    (void)eventtime;
    StatusMap res;
    res.items["speed"] = statusDouble(lastReqValue_);
    res.items["rpm"] = tachometer_.rpm();
    return res;
}

PrinterFan::PrinterFan(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , fan_(config)
{
    auto* gcode = lookupGcode(config.getPrinter());
    if (gcode == nullptr)
        throw ConfigError("gcode object not available");
    gcode->registerCommand(
        "M106", [this](GcodeCommand& gcmd) { cmdM106(gcmd); });
    gcode->registerCommand(
        "M107", [this](GcodeCommand& gcmd) { cmdM107(gcmd); });
}

StatusMap PrinterFan::getStatus(double eventtime)
{
    return fan_.getStatus(eventtime);
}

void PrinterFan::cmdM106(GcodeCommand& gcmd)
{
    // Set fan speed: S/255
    const double value =
        gcmd.getFloat("S", 255., 0.) / 255.;
    fan_.setSpeedFromCommand(value);
}

void PrinterFan::cmdM107(GcodeCommand& /*gcmd*/)
{
    // Turn fan off
    fan_.setSpeedFromCommand(0.);
}

// ---------------------------------------------------------------------------
// fan_generic.py — PrinterFanGeneric ([fan_generic <name>])
// ---------------------------------------------------------------------------

PrinterFanGeneric::PrinterFanGeneric(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , fan_(config, 0.)
    , fanName_(lastWord(config.getName()))
{
    templateEval_ = lookupTemplateEvaluator(config);
    auto* gcode = lookupGcode(config.getPrinter());
    if (gcode == nullptr)
        throw ConfigError("gcode object not available");
    gcode->registerMuxCommand(
        "SET_FAN_SPEED", "FAN", fanName_,
        [this](GcodeCommand& gcmd) { cmdSetFanSpeed(gcmd); },
        "Sets the speed of a fan");
}

StatusMap PrinterFanGeneric::getStatus(double eventtime)
{
    return fan_.getStatus(eventtime);
}

void PrinterFanGeneric::templateUpdate(const std::string& text)
{
    double value = 0.;
    try {
        value = parseTemplateFloat(text);
    } catch (const std::exception&) {
        getPrinter()->log("fan_generic template render error");
        value = 0.;
    }
    fan_.setSpeed(value);
}

void PrinterFanGeneric::cmdSetFanSpeed(GcodeCommand& gcmd)
{
    const bool hasSpeed = gcmd.params().find("SPEED") != nullptr;
    const bool hasTemplate = gcmd.params().find("TEMPLATE") != nullptr;
    if (hasSpeed == hasTemplate)
        throw CommandError(
            "SET_FAN_SPEED must specify SPEED or TEMPLATE");
    if (hasTemplate) {
        // Upstream: self.template_eval.set_template(gcmd, cb) — keyed by
        // the bound callback; one active template per consumer.
        templateEval_->setTemplate(
            this, gcmd,
            [this](const std::string& text) { templateUpdate(text); });
        return;
    }
    // Upstream: gcmd.get_float('SPEED', None, 0.) — minval=0
    const double speed = gcmd.getFloat("SPEED", 0., 0.);
    fan_.setSpeedFromCommand(speed);
}

// ---------------------------------------------------------------------------
// heater_fan.py — PrinterHeaterFan ([heater_fan <name>])
// ---------------------------------------------------------------------------

PrinterHeaterFan::PrinterHeaterFan(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , fan_(config, 1.)
{
    printer_ = config.getPrinter();
    // Upstream: self.printer.load_object(config, 'heaters')
    printer_->loadObject(config, "heaters");
    printer_->registerEventHandler(
        "klippy:ready",
        [this](const EventArgs&) -> StatusValue {
            handleReady();
            return statusNull();
        });
    heaterNames_ =
        *config.getListOr("heater", std::vector<std::string>{"extruder"});
    heaterTemp_ = config.getFloatOr("heater_temp", 50.).value_or(50.);
    fanSpeed_ =
        config.getFloatOr("fan_speed", 1., 0., 1.).value_or(1.);
    lastSpeed_ = 0.;
}

StatusMap PrinterHeaterFan::getStatus(double eventtime)
{
    return fan_.getStatus(eventtime);
}

void PrinterHeaterFan::handleReady()
{
    auto heatersObj = printer_->lookupObject("heaters", nullptr);
    pheaters_ = dynamic_cast<PrinterHeaters*>(heatersObj.get());
    if (pheaters_ == nullptr)
        throw ConfigError("heaters object not available");
    heaters_.clear();
    for (const auto& name : heaterNames_)
        heaters_.push_back(pheaters_->lookupHeater(name));
    timer_ = printer_->reactor().registerTimer(
        [this](double eventtime) { return callback(eventtime); },
        printer_->reactor().monotonic() + kPinMinTime);
}

double PrinterHeaterFan::callback(double eventtime)
{
    double speed = 0.;
    for (Heater* heater : heaters_) {
        const auto [currentTemp, targetTemp] = heater->getTemp(eventtime);
        (void)currentTemp;
        if (targetTemp != 0. || currentTemp > heaterTemp_)
            speed = fanSpeed_;
    }
    if (speed != lastSpeed_) {
        lastSpeed_ = speed;
        fan_.setSpeed(speed);
    }
    return eventtime + 1.;
}

// ---------------------------------------------------------------------------
// controller_fan.py — ControllerFan ([controller_fan <name>])
// ---------------------------------------------------------------------------

ControllerFan::ControllerFan(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , fan_(config)
{
    printer_ = config.getPrinter();
    printer_->registerEventHandler(
        "klippy:ready",
        [this](const EventArgs&) -> StatusValue {
            handleReady();
            return statusNull();
        });
    printer_->registerEventHandler(
        "klippy:connect",
        [this](const EventArgs&) -> StatusValue {
            handleConnect();
            return statusNull();
        });
    stepperNames_ = config.getListOr("stepper", std::nullopt);
    // Upstream: self.stepper_enable = printer.load_object(config,
    //     'stepper_enable'); self.printer.load_object(config, 'heaters')
    auto seObj = printer_->loadObject(config, "stepper_enable");
    stepperEnable_ = dynamic_cast<PrinterStepperEnable*>(seObj.get());
    if (stepperEnable_ == nullptr)
        throw ConfigError("stepper_enable object has unexpected type");
    printer_->loadObject(config, "heaters");
    heaterNames_ =
        *config.getListOr("heater", std::vector<std::string>{"extruder"});
    fanSpeed_ =
        config.getFloatOr("fan_speed", 1., 0., 1.).value_or(1.);
    idleSpeed_ = config
        .getFloatOr("idle_speed", fanSpeed_, 0., 1.)
        .value_or(fanSpeed_);
    idleTimeout_ = config.getIntOr("idle_timeout", 30, 0).value_or(30);
    lastOn_ = static_cast<double>(idleTimeout_);
    lastSpeed_ = 0.;
}

StatusMap ControllerFan::getStatus(double eventtime)
{
    return fan_.getStatus(eventtime);
}

void ControllerFan::handleConnect()
{
    // Heater lookup
    auto heatersObj = printer_->lookupObject("heaters", nullptr);
    pheaters_ = dynamic_cast<PrinterHeaters*>(heatersObj.get());
    if (pheaters_ == nullptr)
        throw ConfigError("heaters object not available");
    heaters_.clear();
    for (const auto& name : heaterNames_)
        heaters_.push_back(pheaters_->lookupHeater(name));
    // Stepper lookup
    const auto allSteppers = stepperEnable_->getSteppers();
    if (!stepperNames_.has_value()) {
        stepperNames_ = allSteppers;
        return;
    }
    // Upstream validates the whole list up front; the error reports
    // the full requested list (self.stepper_names), not just the bad
    // entries.
    bool anyBad = false;
    for (const auto& name : *stepperNames_)
        if (std::find(allSteppers.begin(), allSteppers.end(), name) ==
            allSteppers.end()) {
            anyBad = true;
            break;
        }
    if (anyBad) {
        std::string requested, valid;
        for (const auto& s : *stepperNames_) {
            if (!requested.empty())
                requested += ", ";
            requested += s;
        }
        for (const auto& s : allSteppers) {
            if (!valid.empty())
                valid += ", ";
            valid += s;
        }
        throw ConfigError(
            "One or more of these steppers are unknown: " + requested +
            " (valid steppers are: " + valid + ")");
    }
}

void ControllerFan::handleReady()
{
    timer_ = printer_->reactor().registerTimer(
        [this](double eventtime) { return callback(eventtime); },
        printer_->reactor().monotonic() + kPinMinTime);
}

double ControllerFan::callback(double eventtime)
{
    double speed = 0.;
    bool active = false;
    if (stepperNames_.has_value()) {
        for (const auto& name : *stepperNames_) {
            if (stepperEnable_->lookupEnable(name).isMotorEnabled()) {
                active = true;
                break;
            }
        }
    }
    for (Heater* heater : heaters_) {
        const auto [currentTemp, targetTemp] = heater->getTemp(eventtime);
        (void)currentTemp;
        if (targetTemp != 0.) {
            active = true;
            break;
        }
    }
    if (active) {
        lastOn_ = 0.;
        speed = fanSpeed_;
    } else if (lastOn_ < static_cast<double>(idleTimeout_)) {
        speed = idleSpeed_;
        lastOn_ += 1.;
    }
    if (speed != lastSpeed_) {
        lastSpeed_ = speed;
        fan_.setSpeed(speed);
    }
    return eventtime + 1.;
}

// ---------------------------------------------------------------------------
// temperature_fan.py — TemperatureFanBangBang / TemperatureFanPID /
//                      TemperatureFan ([temperature_fan <name>])
// ---------------------------------------------------------------------------

TemperatureFanBangBang::TemperatureFanBangBang(TemperatureFan& tf,
                                             ConfigWrapper& config)
    : tf_(tf)
{
    maxDelta_ = config
        .getFloatOr("max_delta", 2.0,
                    std::nullopt, std::nullopt, 0.0)
        .value_or(2.0);
    heating_ = false;
}

void TemperatureFanBangBang::temperatureCallback(double readTime,
                                                 double temp)
{
    const auto [currentTemp, targetTemp] = tf_.getTemp(readTime);
    (void)currentTemp;
    if (heating_ && temp >= targetTemp + maxDelta_) {
        heating_ = false;
    } else if (!heating_ && temp <= targetTemp - maxDelta_) {
        heating_ = true;
    }
    if (heating_) {
        tf_.setTfSpeed(readTime, 0.);
    } else {
        tf_.setTfSpeed(readTime, tf_.getMaxSpeed());
    }
}

TemperatureFanPID::TemperatureFanPID(TemperatureFan& tf,
                                     ConfigWrapper& config)
    : tf_(tf)
{
    kp_ = config.getFloat("pid_Kp") / TemperatureFan::kPidParamBase;
    ki_ = config.getFloat("pid_Ki") / TemperatureFan::kPidParamBase;
    kd_ = config.getFloat("pid_Kd") / TemperatureFan::kPidParamBase;
    minDerivTime_ = config
        .getFloatOr("pid_deriv_time", 2.,
                    std::nullopt, std::nullopt, 0.)
        .value_or(2.);
    tempIntegMax_ = 0.;
    if (ki_ != 0.)
        tempIntegMax_ = tf_.getMaxSpeed() / ki_;
    prevTemp_ = TemperatureFan::kAmbientTemp;
    prevTempTime_ = 0.;
    prevTempDeriv_ = 0.;
    prevTempInteg_ = 0.;
}

void TemperatureFanPID::temperatureCallback(double readTime, double temp)
{
    const auto [currentTemp, targetTemp] = tf_.getTemp(readTime);
    (void)currentTemp;
    const double timeDiff = readTime - prevTempTime_;
    // Calculate change of temperature
    const double tempDiff = temp - prevTemp_;
    double tempDeriv;
    if (timeDiff >= minDerivTime_) {
        tempDeriv = tempDiff / timeDiff;
    } else {
        tempDeriv = (prevTempDeriv_ * (minDerivTime_ - timeDiff) +
                     tempDiff) /
                    minDerivTime_;
    }
    // Calculate accumulated temperature "error"
    const double tempErr = targetTemp - temp;
    double tempInteg = prevTempInteg_ + tempErr * timeDiff;
    tempInteg = std::max(0., std::min(tempIntegMax_, tempInteg));
    // Calculate output
    const double co =
        kp_ * tempErr + ki_ * tempInteg - kd_ * tempDeriv;
    const double boundedCo =
        std::max(0., std::min(tf_.getMaxSpeed(), co));
    tf_.setTfSpeed(
        readTime,
        std::max(tf_.getMinSpeed(), tf_.getMaxSpeed() - boundedCo));
    // Store state for next measurement
    prevTemp_ = temp;
    prevTempTime_ = readTime;
    prevTempDeriv_ = tempDeriv;
    if (co == boundedCo)
        prevTempInteg_ = tempInteg;
}

TemperatureFan::TemperatureFan(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , name_(secondWord(config.getName()))
    , fan_(config, 1.)
{
    printer_ = config.getPrinter();
    // Upstream order: min/max temp, heaters, sensor, speeds, target,
    // control algo, then the mux command.
    minTemp_ = config.getFloat("min_temp", kKelvinToCelsius);
    maxTemp_ = config.getFloat("max_temp", std::nullopt, std::nullopt,
                               minTemp_);
    auto pheatersObj = printer_->loadObject(config, "heaters");
    auto* pheaters = dynamic_cast<PrinterHeaters*>(pheatersObj.get());
    if (pheaters == nullptr)
        throw ConfigError("heaters object has unexpected type");
    sensor_ = pheaters->setupSensor(config);
    sensor_->setupMinMax(minTemp_, maxTemp_);
    sensor_->setupCallback(
        [this](double readTime, double temp) {
            temperatureCallback(readTime, temp);
        });
    pheaters->registerSensor(config, this);
    speedDelay_ = sensor_->getReportTimeDelta();
    maxSpeedConf_ = config
        .getFloatOr("max_speed", 1., std::nullopt, 1., 0.)
        .value_or(1.);
    maxSpeed_ = maxSpeedConf_;
    minSpeedConf_ =
        config.getFloatOr("min_speed", 0.3, 0., 1.).value_or(0.3);
    minSpeed_ = minSpeedConf_;
    lastTemp_ = 0.;
    lastTempTime_ = 0.;
    const double targetDefault =
        maxTemp_ > 40. ? 40. : maxTemp_;
    targetTempConf_ = config
        .getFloatOr("target_temp", targetDefault, minTemp_, maxTemp_)
        .value_or(targetDefault);
    targetTemp_ = targetTempConf_;
    // Upstream: algos = {'watermark': ControlBangBang,
    //                    'pid': ControlPID}; getchoice (required).
    algo_ = config.getChoice<std::string, int>(
        "control", {{"watermark", 0}, {"pid", 1}});
    if (algo_ == 0)
        bangBang_ =
            std::make_unique<TemperatureFanBangBang>(*this, config);
    else
        pid_ = std::make_unique<TemperatureFanPID>(*this, config);
    nextSpeedTime_ = 0.;
    lastSpeedValue_ = 0.;

    auto* gcode = lookupGcode(printer_);
    if (gcode == nullptr)
        throw ConfigError("gcode object not available");
    gcode->registerMuxCommand(
        "SET_TEMPERATURE_FAN_TARGET", "TEMPERATURE_FAN", name_,
        [this](GcodeCommand& gcmd) { cmdSetTemperatureFanTarget(gcmd); },
        "Sets a temperature fan target and fan speed limits");
}

StatusMap TemperatureFan::getStatus(double eventtime)
{
    StatusMap status = fan_.getStatus(eventtime);
    status.items["temperature"] =
        statusDouble(std::round(lastTemp_ * 100.) / 100.);
    status.items["target"] = statusDouble(targetTemp_);
    return status;
}

std::pair<double, double> TemperatureFan::getTemp(double /*eventtime*/)
{
    return {lastTemp_, targetTemp_};
}

void TemperatureFan::setTfSpeed(double readTime, double value)
{
    if (value <= 0.) {
        value = 0.;
    } else if (value < minSpeed_) {
        value = minSpeed_;
    }
    if (targetTemp_ <= 0.)
        value = 0.;
    if ((readTime < nextSpeedTime_ || lastSpeedValue_ == 0.) &&
        std::abs(value - lastSpeedValue_) < 0.05) {
        // No significant change in value - can suppress update
        return;
    }
    const double speedTime = readTime + speedDelay_;
    nextSpeedTime_ = speedTime + 0.75 * kMaxFanTime;
    lastSpeedValue_ = value;
    fan_.setSpeed(value, speedTime);
}

void TemperatureFan::temperatureCallback(double readTime, double temp)
{
    lastTemp_ = temp;
    if (bangBang_ != nullptr)
        bangBang_->temperatureCallback(readTime, temp);
    else if (pid_ != nullptr)
        pid_->temperatureCallback(readTime, temp);
}

void TemperatureFan::cmdSetTemperatureFanTarget(GcodeCommand& gcmd)
{
    const double temp = gcmd.getFloat("TARGET", targetTempConf_);
    setTemp(temp);
    const double minSpeed = gcmd.getFloat("MIN_SPEED", minSpeed_);
    const double maxSpeed = gcmd.getFloat("MAX_SPEED", maxSpeed_);
    if (minSpeed > maxSpeed)
        throw CommandError(std::format(
            "Requested min speed ({:.1f}) is greater than max speed ({:.1f})",
            minSpeed, maxSpeed));
    setMinSpeed(minSpeed);
    setMaxSpeed(maxSpeed);
}

void TemperatureFan::setTemp(double degrees)
{
    if (degrees != 0. &&
        (degrees < minTemp_ || degrees > maxTemp_)) {
        throw CommandError(std::format(
            "Requested temperature ({:.1f}) out of range ({:.1f}:{:.1f})",
            degrees, minTemp_, maxTemp_));
    }
    targetTemp_ = degrees;
}

void TemperatureFan::setMinSpeed(double speed)
{
    if (speed != 0. && (speed < 0. || speed > 1.)) {
        throw CommandError(std::format(
            "Requested min speed ({:.1f}) out of range (0.0 : 1.0)",
            speed));
    }
    minSpeed_ = speed;
}

void TemperatureFan::setMaxSpeed(double speed)
{
    if (speed != 0. && (speed < 0. || speed > 1.)) {
        throw CommandError(std::format(
            "Requested max speed ({:.1f}) out of range (0.0 : 1.0)",
            speed));
    }
    maxSpeed_ = speed;
}

// ---------------------------------------------------------------------------
// Module registration (upstream load_config / load_config_prefix)
// ---------------------------------------------------------------------------

void registerFanModules(ModuleRegistry& registry)
{
    registry.registerModule(
        "fan", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterFan>(config);
        });
    registry.registerModule(
        "fan_generic", ModuleKind::PrefixRequired,
        {},
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterFanGeneric>(config);
        });
    registry.registerModule(
        "heater_fan", ModuleKind::PrefixRequired,
        {},
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterHeaterFan>(config);
        });
    registry.registerModule(
        "controller_fan", ModuleKind::PrefixRequired,
        {},
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<ControllerFan>(config);
        });
    registry.registerModule(
        "temperature_fan", ModuleKind::PrefixRequired,
        {},
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<TemperatureFan>(config);
        });
}

} // namespace tether::klipper::host

