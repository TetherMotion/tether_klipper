// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file Heaters.cpp
 * @brief KLIPPY-033 — host port of the klippy/extras/heaters.py subset
 *        required by kinematics/extruder.py (see Heaters.hpp for the
 *        deferred KLIPPY-040/045 scope).
 */

#include "tether/klipper/host/HeaterModules.hpp"
#include "tether/klipper/host/Heaters.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <format>

#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuPwm.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/ToolHead.hpp"

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/Fans.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/TemperatureModules.hpp"

namespace tether::klipper::host {

namespace {

/// Last whitespace-separated token of @p name (upstream name.split()[-1]).
std::string shortNameOf(const std::string& name)
{
    const auto pos = name.find_last_of(" \t");
    return pos == std::string::npos ? name : name.substr(pos + 1);
}

/// Look up the primary `mcu` object (upstream self.mcu_pwm.get_mcu()).
Mcu* lookupMcu(Printer* printer)
{
    auto obj = printer->lookupObject("mcu");
    return dynamic_cast<Mcu*>(obj.get());
}

/// Look up the `toolhead` object (upstream printer.lookup_object).
ToolHead* lookupToolHeadObj(Printer* printer)
{
    auto obj = printer->lookupObject("toolhead");
    return dynamic_cast<ToolHead*>(obj.get());
}

/// Look up the `gcode` dispatcher.
GcodeDispatch* lookupGcode(Printer* printer)
{
    auto obj = printer->lookupObject("gcode");
    return dynamic_cast<GcodeDispatch*>(obj.get());
}

/// Optional float gcode parameter (present-check via params()).
std::optional<double> optFloat(GcodeCommand& gcmd, const char* name,
                               std::optional<double> minval,
                               std::optional<double> maxval,
                               std::optional<double> above,
                               std::optional<double> below)
{
    if (gcmd.params().find(name) == nullptr)
        return std::nullopt;
    return gcmd.getFloat(name, 0., minval, maxval, above, below);
}

constexpr double kInf = std::numeric_limits<double>::infinity();

/// Coroutine sleep until an absolute reactor monotonic time
/// (same pattern as MotionQueuing's internal helper).
Task<void> sleepUntil(Reactor& reactor, double wakeTime)
{
    Completion<void> done(reactor);
    // Capture done by value: the timer may fire after this coroutine's
    // frame (and its `done` local) is gone.
    reactor.registerTimer(
        [done](double) -> double {
            done.complete();
            return Reactor::NEVER;
        },
        wakeTime);
    co_await done;
}

} // namespace

// ---------------------------------------------------------------------------
// ControlBangBang (upstream heaters.ControlBangBang)
// ---------------------------------------------------------------------------

ControlBangBang::ControlBangBang(Heater& heater, double maxDelta)
    : heater_(heater)
    , heaterMaxPower_(heater.getMaxPower())
    , maxDelta_(maxDelta)
{
}

void ControlBangBang::temperatureUpdate(double readTime, double temp,
                                        double targetTemp)
{
    if (heating_ && temp >= targetTemp + maxDelta_)
        heating_ = false;
    else if (!heating_ && temp <= targetTemp - maxDelta_)
        heating_ = true;
    heater_.setPwm(readTime, heating_ ? heaterMaxPower_ : 0.);
}

bool ControlBangBang::checkBusy(double /*eventtime*/,
                                double smoothedTemp, double targetTemp)
{
    return smoothedTemp < targetTemp - maxDelta_;
}

// ---------------------------------------------------------------------------
// ControlPID (upstream heaters.ControlPID)
// ---------------------------------------------------------------------------

namespace {
constexpr double kPidSettleDelta = 1.;
constexpr double kPidSettleSlope = .1;
} // namespace

ControlPID::ControlPID(Heater& heater, double kp, double ki, double kd,
                       double minDerivTime, double heaterMaxPower)
    : heater_(heater)
    , heaterMaxPower_(heaterMaxPower)
    , kp_(kp)
    , ki_(ki)
    , kd_(kd)
    , minDerivTime_(minDerivTime)
    , prevTemp_(Heater::kAmbientTemp)
{
    if (ki_)
        tempIntegMax_ = heaterMaxPower_ / ki_;
}

void ControlPID::temperatureUpdate(double readTime, double temp,
                                   double targetTemp)
{
    const double timeDiff = readTime - prevTempTime_;
    // Calculate change of temperature
    const double tempDiff = temp - prevTemp_;
    double tempDeriv;
    if (timeDiff >= minDerivTime_)
        tempDeriv = tempDiff / timeDiff;
    else
        tempDeriv = (prevTempDeriv_ * (minDerivTime_ - timeDiff) +
                     tempDiff) /
                    minDerivTime_;
    // Calculate accumulated temperature "error"
    const double tempErr = targetTemp - temp;
    double tempInteg = prevTempInteg_ + tempErr * timeDiff;
    tempInteg = std::max(0., std::min(tempIntegMax_, tempInteg));
    // Calculate output
    const double co = kp_ * tempErr + ki_ * tempInteg - kd_ * tempDeriv;
    const double boundedCo =
        std::max(0., std::min(heaterMaxPower_, co));
    heater_.setPwm(readTime, boundedCo);
    // Store state for next measurement
    prevTemp_ = temp;
    prevTempTime_ = readTime;
    prevTempDeriv_ = tempDeriv;
    if (co == boundedCo)
        prevTempInteg_ = tempInteg;
}

bool ControlPID::checkBusy(double /*eventtime*/, double smoothedTemp,
                           double targetTemp)
{
    const double tempDiff = targetTemp - smoothedTemp;
    return (std::fabs(tempDiff) > kPidSettleDelta ||
            std::fabs(prevTempDeriv_) > kPidSettleSlope);
}

// ---------------------------------------------------------------------------
// Heater (upstream heaters.Heater)
// ---------------------------------------------------------------------------

Heater::Heater(ConfigWrapper& config, TemperatureSensor& sensor)
    : PrinterObject(config.getPrinter())
    , name_(config.getName())
    , shortName_(shortNameOf(config.getName()))
    , sensor_(&sensor)
{
    // Setup sensor
    minTemp_ = config.getFloat("min_temp", kKelvinToCelsius);
    maxTemp_ = config.getFloat("max_temp", std::nullopt, std::nullopt,
                               minTemp_);
    sensor_->setupMinMax(minTemp_, maxTemp_);
    sensor_->setupCallback(
        [this](double readTime, double temp) {
            temperatureCallback(readTime, temp);
        });
    pwmDelay_ = sensor_->getReportTimeDelta();
    // Setup temperature checks
    minExtrudeTemp_ =
        config.getFloatOr("min_extrude_temp", 170., minTemp_, maxTemp_)
            .value();
    const bool isFileoutput =
        printer_->startArgs().debugoutput.has_value();
    canExtrude_ = minExtrudeTemp_ <= 0. || isFileoutput;
    maxPower_ =
        config.getFloatOr("max_power", 1., std::nullopt, 1., 0.)
            .value();
    minPwmChange_ = maxPower_ * kMinPwmChangeRatio;
    smoothTime_ =
        config.getFloatOr("smooth_time", 1., std::nullopt, std::nullopt,
                          0.)
            .value();
    invSmoothTime_ = 1. / smoothTime_;
    // Setup control algorithm sub-class
    enum class ControlKind { kBangBang, kPid };
    const auto kind = config.getChoice<std::string, ControlKind>(
        "control",
        {{"watermark", ControlKind::kBangBang},
         {"pid", ControlKind::kPid}});
    if (kind == ControlKind::kBangBang) {
        const double maxDelta =
            config.getFloatOr("max_delta", 2.0, std::nullopt,
                              std::nullopt, 0.)
                .value();
        control_ = std::make_unique<ControlBangBang>(*this, maxDelta);
    } else {
        const double kp =
            config.getFloat("pid_Kp") / kPidParamBase;
        const double ki =
            config.getFloat("pid_Ki") / kPidParamBase;
        const double kd =
            config.getFloat("pid_Kd") / kPidParamBase;
        control_ = std::make_unique<ControlPID>(
            *this, kp, ki, kd, smoothTime_, maxPower_);
    }
    // Setup output heater pin (upstream ppins.setup_pin('pwm', ...)).
    heaterPin_ = config.get("heater_pin");
    auto* ppins = dynamic_cast<PrinterPins*>(
        printer_->lookupObject("pins").get());
    if (!ppins)
        throw ConfigError("heater '" + name_ +
                          "': 'pins' object not available");
    auto pinObj = ppins->setupPin("pwm", heaterPin_);
    pwmObj_ = std::dynamic_pointer_cast<MCUPwm>(pinObj);
    if (!pwmObj_)
        throw ConfigError("heater '" + name_ +
                          "': heater_pin did not produce a pwm object");
    const double pwmCycleTime =
        config.getFloatOr("pwm_cycle_time", 0.100, std::nullopt,
                          pwmDelay_, 0.)
            .value();
    pwmObj_->setupCycleTime(pwmCycleTime);
    pwmObj_->setupMaxDuration(kMaxHeatTime);
    // Upstream unconditionally load_object's these; the registry guard
    // mirrors upstream's default=None return for unregistered modules.
    if (printer_->moduleRegistry().find("verify_heater"))
        printer_->loadObject(config, "verify_heater " + shortName_);
    if (printer_->moduleRegistry().find("pid_calibrate"))
        printer_->loadObject(config, "pid_calibrate");
    // Register commands
    if (auto* gcode = lookupGcode(printer_)) {
        gcode->registerMuxCommand(
            "SET_HEATER_TEMPERATURE", "HEATER", shortName_,
            [this](GcodeCommand& gcmd) {
                const double temp = gcmd.getFloat("TARGET", 0.);
                auto* pheaters = dynamic_cast<PrinterHeaters*>(
                    printer_->lookupObject("heaters").get());
                if (pheaters)
                    pheaters->setTemperature(this, temp);
            },
            "Sets a heater temperature");
    }
    printer_->registerEventHandler(
        "klippy:shutdown",
        [this](const EventArgs&) -> StatusValue {
            handleShutdown();
            return statusNull();
        });
}

void Heater::setPwm(double readTime, double value)
{
    if (targetTemp_ <= 0. || readTime > verifyMainthreadTime_)
        value = 0.;
    if ((readTime < nextPwmTime_ || !lastPwmValue_) &&
        std::fabs(value - lastPwmValue_) < minPwmChange_)
        // No significant change in value - can suppress update
        return;
    const double pwmTime = readTime + pwmDelay_;
    nextPwmTime_ =
        pwmTime + kMaxHeatTime - (3. * pwmDelay_ + 0.001);
    lastPwmValue_ = value;
    pwmObj_->setPwm(pwmTime, value);
}

void Heater::temperatureCallback(double readTime, double temp)
{
    const double timeDiff = readTime - lastTempTime_;
    lastTemp_ = temp;
    lastTempTime_ = readTime;
    control_->temperatureUpdate(readTime, temp, targetTemp_);
    const double tempDiff = temp - smoothedTemp_;
    const double adjTime = std::min(timeDiff * invSmoothTime_, 1.);
    smoothedTemp_ += tempDiff * adjTime;
    canExtrude_ = smoothedTemp_ >= minExtrudeTemp_;
}

void Heater::handleShutdown()
{
    verifyMainthreadTime_ = -999.;
}

void Heater::setTemp(double degrees)
{
    if (degrees && (degrees < minTemp_ || degrees > maxTemp_))
        throw CommandError(
            std::format("Requested temperature ({:.1f}) out of range "
                        "({:.1f}:{:.1f})",
                        degrees, minTemp_, maxTemp_));
    targetTemp_ = degrees;
}

std::pair<double, double> Heater::getTemp(double eventtime)
{
    // Upstream: self.mcu_pwm.get_mcu().estimated_print_time(eventtime)
    Mcu* mcu = pwmObj_ ? pwmObj_->getMcu() : lookupMcu(printer_);
    const double estPrintTime = mcu->estimatedPrintTime(eventtime);
    const double quellTime = estPrintTime - kQuellStaleTime;
    if (lastTempTime_ < quellTime)
        return {0., targetTemp_};
    return {smoothedTemp_, targetTemp_};
}

bool Heater::checkBusy(double eventtime)
{
    return control_->checkBusy(eventtime, smoothedTemp_, targetTemp_);
}

void Heater::alterTarget(double targetTemp)
{
    if (targetTemp)
        targetTemp = std::max(minTemp_, std::min(maxTemp_, targetTemp));
    targetTemp_ = targetTemp;
}

std::unique_ptr<HeaterControl>
Heater::setControl(std::unique_ptr<HeaterControl> control)
{
    auto oldControl = std::move(control_);
    control_ = std::move(control);
    targetTemp_ = 0.;
    return oldControl;
}

std::pair<bool, std::string> Heater::stats(double eventtime)
{
    Mcu* mcu = pwmObj_ ? pwmObj_->getMcu() : lookupMcu(printer_);
    const double estPrintTime = mcu->estimatedPrintTime(eventtime);
    if (!printer_->isShutdown())
        verifyMainthreadTime_ = estPrintTime + kMaxMainthreadTime;
    const bool isActive = targetTemp_ != 0. || lastTemp_ > 50.;
    char buf[128];
    std::snprintf(buf, sizeof(buf), "%s: target=%.0f temp=%.1f pwm=%.3f",
                  shortName_.c_str(), targetTemp_, lastTemp_,
                  lastPwmValue_);
    return {isActive, buf};
}

StatusMap Heater::getStatus(double eventtime)
{
    (void)eventtime;
    StatusMap res;
    res.items["temperature"] = statusDouble(std::round(smoothedTemp_ * 100.) / 100.);
    res.items["target"] = statusDouble(targetTemp_);
    res.items["power"] = statusDouble(lastPwmValue_);
    return res;
}

// ---------------------------------------------------------------------------
// PrinterHeaters (upstream heaters.PrinterHeaters)
// ---------------------------------------------------------------------------

PrinterHeaters::PrinterHeaters(Printer* printer)
    : PrinterObject(printer)
    , printer_(printer)
    , reactor_(printer->reactor())
{
    printer_->registerEventHandler(
        "klippy:ready",
        [this](const EventArgs&) -> StatusValue {
            hasStarted_ = true;
            return statusNull();
        });
    printer_->registerEventHandler(
        "gcode:request_restart",
        [this](const EventArgs&) -> StatusValue {
            turnOffAllHeaters();
            return statusNull();
        });
    if (auto* gcode = lookupGcode(printer_)) {
        gcode->registerCommand(
            "TURN_OFF_HEATERS",
            [this](GcodeCommand& /*gcmd*/) { turnOffAllHeaters(); },
            false, "Turn off all heaters");
        gcode->registerCommand(
            "M105",
            [this](GcodeCommand& gcmd) { cmdM105(gcmd); },
            true);
    }
}

void PrinterHeaters::addSensorFactory(
    const std::string& sensorType,
    std::function<std::shared_ptr<TemperatureSensor>(ConfigWrapper&)>
        factory)
{
    sensorFactories_[sensorType] = std::move(factory);
}

std::shared_ptr<Heater> PrinterHeaters::setupHeater(
    ConfigWrapper& config, const std::string& gcodeId)
{
    const std::string heaterName = shortNameOf(config.getName());
    if (heaters_.count(heaterName))
        throw ConfigError("Heater " + heaterName + " already registered");
    // Setup sensor
    auto sensor = setupSensor(config);
    sensors_.push_back(sensor);
    // Create heater
    auto heater = std::make_shared<Heater>(config, *sensor);
    heaters_[heaterName] = heater;
    registerSensor(config, heater.get(), gcodeId);
    availableHeaters_.push_back(config.getName());
    return heater;
}

Heater* PrinterHeaters::lookupHeater(const std::string& heaterName)
{
    auto it = heaters_.find(heaterName);
    if (it == heaters_.end())
        throw ConfigError("Unknown heater '" + heaterName + "'");
    return it->second.get();
}

std::shared_ptr<TemperatureSensor>
PrinterHeaters::setupSensor(ConfigWrapper& config)
{
    if (!haveLoadSensors_)
        loadDefaultSensors();
    const std::string sensorType = config.get("sensor_type");
    auto it = sensorFactories_.find(sensorType);
    if (it == sensorFactories_.end())
        throw ConfigError("Unknown temperature sensor '" + sensorType +
                          "'");
    return it->second(config);
}

void PrinterHeaters::registerMonitor(ConfigWrapper& config)
{
    availableMonitors_.push_back(config.getName());
}

void PrinterHeaters::registerSensor(ConfigWrapper& config,
                                    ITempSource* source,
                                    const std::string& gcodeId)
{
    const std::string sensorName = config.getName();
    availableSensors_.push_back(sensorName);
    TempSource src;
    src.name = sensorName;
    src.getTemp = [source](double eventtime) {
        return source->getTemp(eventtime);
    };
    if (auto* gcode = lookupGcode(printer_)) {
        gcode->registerAsyncMuxCommand(
            "TEMPERATURE_WAIT", "SENSOR", sensorName,
            [this](GcodeCommand& gcmd) -> Task<void> {
                return cmdTemperatureWait(gcmd);
            },
            "Wait for a temperature on a sensor");
    }
    // Upstream: gcode_id defaults to config 'gcode_id' when not given.
    std::string id = gcodeId;
    if (id.empty()) {
        auto fallback = config.getOr("gcode_id", std::nullopt);
        if (!fallback)
            return;
        id = *fallback;
    }
    if (gcodeIdToSensor_.count(id))
        throw ConfigError("G-Code sensor id " + id +
                          " already registered");
    gcodeIdToSensor_[id] = std::move(src);
}

void PrinterHeaters::loadDefaultSensors()
{
    haveLoadSensors_ = true;
    // Upstream reads klippy/extras/temperature_sensors.cfg via
    // configfile.read_config and load_object's every section.  Tether
    // embeds the equivalent file verbatim (the environment-sensor
    // modules only register sensor factories; see the comment in
    // TemperatureModules.cpp).
    ConfigFile fc = ConfigFileReader::buildFileconfig(
        defaultTemperatureSensorsConfig(), "temperature_sensors.cfg");
    ConfigFile* stored_fc = &fc;
    // The ConfigFile must outlive the section wrappers used by
    // loadObject — keep it in a stable deque member.
    defaultSensorConfigs_.push_back(std::move(fc));
    stored_fc = &defaultSensorConfigs_.back();
    auto tracking =
        printer_->configObject()
            ? printer_->configObject()->accessTracking()
            : ConfigAccessTrackingPtr{};
    ConfigWrapper dconfig(printer_, stored_fc, tracking, "",
                          printer_->configObject().get());
    try {
        for (auto& c : dconfig.getPrefixSections("")) {
            // Mirror Printer::loadObjectImpl's module resolution: skip
            // sections whose module is not registered in this host
            // (upstream only reaches this point when the extras/*.py
            // file exists; unregistered here means not compiled in).
            const std::string sectionName = c.getName();
            const auto sp = sectionName.find(' ');
            const std::string moduleName =
                sp == std::string::npos
                    ? sectionName
                    : sectionName.substr(0, sp);
            const ModuleRegistry::Entry* mod =
                printer_->moduleRegistry().find(moduleName);
            if (!mod)
                continue;
            const auto& factory =
                sp != std::string::npos ? mod->loadConfigPrefix
                                        : mod->loadConfig;
            if (!factory)
                continue;
            printer_->loadObject(dconfig, sectionName);
        }
    } catch (const ConfigError&) {
        throw ConfigError("Cannot load config 'temperature_sensors.cfg'");
    }
}

void PrinterHeaters::turnOffAllHeaters(double /*printTime*/)
{
    for (auto& [name, heater] : heaters_)
        heater->setTemp(0.);
}

std::string PrinterHeaters::getTempReport(double eventtime)
{
    // Tn:XXX /YYY B:XXX /YYY
    std::vector<std::string> out;
    if (hasStarted_) {
        for (auto& [gcodeId, sensor] : gcodeIdToSensor_) {
            auto [cur, target] = sensor.getTemp(eventtime);
            char buf[64];
            std::snprintf(buf, sizeof(buf), "%s:%.1f /%.1f",
                          gcodeId.c_str(), cur, target);
            out.emplace_back(buf);
        }
    }
    if (out.empty())
        return "T:0";
    std::string res;
    for (size_t i = 0; i < out.size(); ++i) {
        if (i)
            res += ' ';
        res += out[i];
    }
    return res;
}

StatusMap PrinterHeaters::getStatus(double eventtime)
{
    (void)eventtime;
    StatusMap res;
    StatusList heaters, sensors, monitors;
    for (auto& n : availableHeaters_)
        heaters.items.push_back(statusString(n));
    for (auto& n : availableSensors_)
        sensors.items.push_back(statusString(n));
    for (auto& n : availableMonitors_)
        monitors.items.push_back(statusString(n));
    res.items["available_heaters"] = statusArray(std::move(heaters));
    res.items["available_sensors"] = statusArray(std::move(sensors));
    res.items["available_monitors"] = statusArray(std::move(monitors));
    return res;
}

void PrinterHeaters::setTemperature(Heater* heater, double temp)
{
    if (ToolHead* toolhead = lookupToolHeadObj(printer_))
        toolhead->registerLookaheadCallback([](double) {});
    heater->setTemp(temp);
}

Task<void> PrinterHeaters::setTemperatureAndWait(
    Heater* heater, double temp, GcodeCommand& gcmd)
{
    setTemperature(heater, temp);
    if (temp)
        co_await waitForTemperature(heater, gcmd);
    co_return;
}

Task<void> PrinterHeaters::waitForTemperature(Heater* heater,
                                              GcodeCommand& gcmd)
{
    if (printer_->startArgs().debugoutput.has_value())
        co_return;
    double eventtime = reactor_.monotonic();
    while (!printer_->isShutdown() && heater->checkBusy(eventtime)) {
        // Upstream: print_time = toolhead.get_last_move_time()
        // (kept for parity of side effects even though unused here).
        if (ToolHead* toolhead = lookupToolHeadObj(printer_))
            (void)toolhead->getLastMoveTime();
        if (gcmd.responder())
            gcmd.responder()->respondRaw(getTempReport(eventtime));
        co_await sleepUntil(reactor_, eventtime + 1.);
        eventtime = reactor_.monotonic();
    }
    co_return;
}

Task<void> PrinterHeaters::cmdTemperatureWait(GcodeCommand& gcmd)
{
    const std::string sensorName = gcmd.get("SENSOR");
    const double minTemp =
        optFloat(gcmd, "MINIMUM", std::nullopt, std::nullopt,
                 std::nullopt, std::nullopt)
            .value_or(-kInf);
    const double maxTemp =
        optFloat(gcmd, "MAXIMUM", minTemp, std::nullopt, std::nullopt,
                 std::nullopt)
            .value_or(kInf);
    if (minTemp == -kInf && maxTemp == kInf)
        throw CommandError(
            "Error on 'TEMPERATURE_WAIT': missing MINIMUM or MAXIMUM.");
    if (printer_->startArgs().debugoutput.has_value())
        co_return;
    std::function<std::pair<double, double>(double)> getTemp;
    if (auto it = heaters_.find(sensorName); it != heaters_.end()) {
        Heater* h = it->second.get();
        getTemp = [h](double t) { return h->getTemp(t); };
    } else {
        auto obj = printer_->lookupObject(sensorName, nullptr);
        auto* src = dynamic_cast<ITempSource*>(obj.get());
        if (!src)
            throw CommandError("TEMPERATURE_WAIT: unknown sensor '" +
                               sensorName + "'");
        getTemp = [src](double t) { return src->getTemp(t); };
    }

    double eventtime = reactor_.monotonic();
    while (!printer_->isShutdown()) {
        auto [temp, target] = getTemp(eventtime);
        (void)target;
        if (temp >= minTemp && temp <= maxTemp)
            co_return;
        if (ToolHead* toolhead = lookupToolHeadObj(printer_))
            (void)toolhead->getLastMoveTime();
        if (gcmd.responder())
            gcmd.responder()->respondRaw(getTempReport(eventtime));
        co_await sleepUntil(reactor_, eventtime + 1.);
        eventtime = reactor_.monotonic();
    }
    co_return;
}

void PrinterHeaters::cmdM105(GcodeCommand& gcmd)
{
    const std::string msg = getTempReport(reactor_.monotonic());
    const bool didAck = gcmd.ack(msg);
    if (!didAck)
        gcmd.responder()->respondRaw(msg);
}

// ---------------------------------------------------------------------------
// Module registration (upstream heaters.load_config)
// ---------------------------------------------------------------------------

void registerHeaterModules(ModuleRegistry& registry)
{
    registry.registerModule(
        "heaters", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterHeaters>(config.getPrinter());
        });
    // KLIPPY-040: the temperature sensor stack (thermistor,
    // adc_temperature, temperature_sensor/mcu/host/combined,
    // query_adc, error_mcu) loads alongside heaters — upstream these
    // are separate extras modules loaded via temperature_sensors.cfg
    // and explicit [query_adc]/[error_mcu] sections.
    registerTemperatureModules(registry);
    // KLIPPY-040: heater_bed / heater_generic / verify_heater /
    // homing_heaters / pid_calibrate module registrations.
    registerHeaterModuleExtras(registry);
    // KLIPPY-041: fan modules (fan, fan_generic, heater_fan,
    // controller_fan, temperature_fan).
    registerFanModules(registry);
}

} // namespace tether::klipper::host
