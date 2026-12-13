// Heater-side KLIPPY-040 modules: heater_bed.py, heater_generic.py,
// verify_heater.py, homing_heaters.py, pid_calibrate.py.

#include "tether/klipper/host/HeaterModules.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <format>
#include <sstream>

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Homing.hpp"
#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/McuEndstop.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/StatusTypes.hpp"
#include "tether/klipper/host/ToolHead.hpp"

namespace tether::klipper::host {

namespace {

/// Upstream verify_heater.HINT_THERMAL.
constexpr const char* kHintThermal = R"(
See the 'verify_heater' section in docs/Config_Reference.md
for the parameters that control this check.
)";

GcodeDispatch* lookupGcodeObj(Printer* printer)
{
    auto obj = printer->lookupObject("gcode", nullptr);
    return dynamic_cast<GcodeDispatch*>(obj.get());
}

ToolHead* lookupToolHeadObj(Printer* printer)
{
    auto obj = printer->lookupObject("toolhead", nullptr);
    return dynamic_cast<ToolHead*>(obj.get());
}

/// Upstream self.printer.lookup_object('heaters').
PrinterHeaters* loadHeaters(Printer* printer)
{
    auto obj = printer->lookupObject("heaters");
    auto* pheaters = dynamic_cast<PrinterHeaters*>(obj.get());
    if (pheaters == nullptr)
        throw ConfigError(" heaters module not loaded");
    return pheaters;
}

/// config.get_name().split()[1] — the second word of the section name
/// (upstream verify_heater uses index 1, not the last word).
std::string secondWord(const std::string& name)
{
    const auto first = name.find_first_not_of(" \t");
    if (first == std::string::npos)
        return "";
    const auto firstEnd = name.find_first_of(" \t", first);
    if (firstEnd == std::string::npos)
        return "";
    const auto second = name.find_first_not_of(" \t", firstEnd);
    if (second == std::string::npos)
        return "";
    const auto end = name.find_first_of(" \t", second);
    return name.substr(second, end == std::string::npos
                                    ? std::string::npos
                                    : end - second);
}

/// Python-list repr for config_error messages: "['a', 'b']".
std::string pyListRepr(const std::vector<std::string>& items)
{
    std::string out = "[";
    for (size_t i = 0; i < items.size(); ++i) {
        if (i)
            out += ", ";
        out += "'" + items[i] + "'";
    }
    out += "]";
    return out;
}

/// Coroutine sleep until an absolute reactor monotonic time
/// (same pattern as Heaters.cpp's internal helper).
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

/// HeaterControl wrapper holding a shared_ptr — lets Heater::setControl
/// take ownership of a ControlAutoTune that PIDCalibrate/the calibration
/// task must keep alive for calc_final_pid/write_file after the control
/// algorithm is restored (upstream keeps the Python object referenced).
class SharedControl : public HeaterControl {
public:
    explicit SharedControl(std::shared_ptr<HeaterControl> inner)
        : inner_(std::move(inner))
    {
    }
    void temperatureUpdate(double readTime, double temp,
                           double targetTemp) override
    {
        inner_->temperatureUpdate(readTime, temp, targetTemp);
    }
    bool checkBusy(double eventtime, double smoothedTemp,
                   double targetTemp) override
    {
        return inner_->checkBusy(eventtime, smoothedTemp, targetTemp);
    }

private:
    std::shared_ptr<HeaterControl> inner_;
};

} // namespace

// ---------------------------------------------------------------------------
// heater_bed.py — PrinterHeaterBed
// ---------------------------------------------------------------------------

PrinterHeaterBed::PrinterHeaterBed(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    Printer* printer = config.getPrinter();
    // Upstream: self.printer.load_object(config, 'heaters').
    auto heatersObj = printer->loadObject(config, "heaters");
    pheaters_ = dynamic_cast<PrinterHeaters*>(heatersObj.get());
    heater_ = pheaters_->setupHeater(config, "B");
    // Register commands
    if (auto* gcode = lookupGcodeObj(printer)) {
        gcode->registerCommand(
            "M140",
            [this](GcodeCommand& gcmd) { cmdM140(gcmd); });
        gcode->registerAsyncCommand(
            "M190",
            [this](GcodeCommand& gcmd) { return cmdM190(gcmd); });
    }
}

StatusMap PrinterHeaterBed::getStatus(double eventtime)
{
    return heater_->getStatus(eventtime);
}

std::pair<bool, std::string> PrinterHeaterBed::stats(double eventtime)
{
    return heater_->stats(eventtime);
}

void PrinterHeaterBed::cmdM140(GcodeCommand& gcmd)
{
    // Set Bed Temperature
    const double temp = gcmd.getFloat("S", 0.);
    pheaters_->setTemperature(heater_.get(), temp);
}

Task<void> PrinterHeaterBed::cmdM190(GcodeCommand& gcmd)
{
    // Set Bed Temperature and Wait
    const double temp = gcmd.getFloat("S", 0.);
    co_await pheaters_->setTemperatureAndWait(heater_.get(), temp, gcmd);
}

// ---------------------------------------------------------------------------
// verify_heater.py — HeaterCheck
// ---------------------------------------------------------------------------

HeaterCheck::HeaterCheck(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , heaterName_(secondWord(config.getName()))
{
    printer_->registerEventHandler(
        "klippy:connect", [this](const EventArgs&) -> StatusValue {
            handleConnect();
            return statusNull();
        });
    printer_->registerEventHandler(
        "klippy:shutdown", [this](const EventArgs&) -> StatusValue {
            handleShutdown();
            return statusNull();
        });
    // Upstream getfloat(name, default, minval/above=...) -> getFloatOr.
    hysteresis_ = config
                      .getFloatOr("hysteresis", 5., std::optional<double>(0.))
                      .value_or(5.);
    maxError_ = config
                    .getFloatOr("max_error", 120.,
                                std::optional<double>(0.))
                    .value_or(120.);
    heatingGain_ = config
                       .getFloatOr("heating_gain", 2., std::nullopt,
                                   std::nullopt, std::optional<double>(0.))
                       .value_or(2.);
    const double defaultGainTime =
        heaterName_ == "heater_bed" ? 60. : 20.;
    checkGainTime_ = config
                         .getFloatOr("check_gain_time", defaultGainTime,
                                     std::optional<double>(1.))
                         .value_or(defaultGainTime);
    goalSystime_ = Reactor::NEVER;
}

void HeaterCheck::handleConnect()
{
    // Disable verify_heater if outputting to a debug file
    if (printer_->startArgs().debugoutput.has_value())
        return;
    pheaters_ = loadHeaters(printer_);
    heater_ = pheaters_->lookupHeater(heaterName_);
    printer_->log(std::format("Starting heater checks for {}", heaterName_));
    reactor_ = &printer_->reactor();
    checkTimer_ = reactor_->registerTimer(
        [this](double eventtime) { return checkEvent(eventtime); },
        Reactor::NOW);
}

void HeaterCheck::handleShutdown()
{
    if (checkTimer_ && reactor_)
        reactor_->updateTimer(checkTimer_, Reactor::NEVER);
}

double HeaterCheck::checkEvent(double eventtime)
{
    auto [temp, target] = heater_->getTemp(eventtime);
    if (temp >= target - hysteresis_ || target <= 0.) {
        // Temperature near target - reset checks
        if (approachingTarget_ && target)
            printer_->log(std::format(
                "Heater {} within range of {:.3f}", heaterName_, target));
        approachingTarget_ = startingApproach_ = false;
        if (temp <= target + hysteresis_)
            error_ = 0.;
        lastTarget_ = target;
        return eventtime + 1.;
    }
    error_ += (target - hysteresis_) - temp;
    if (!approachingTarget_) {
        if (target != lastTarget_) {
            // Target changed - reset checks
            printer_->log(std::format(
                "Heater {} approaching new target of {:.3f}", heaterName_,
                target));
            approachingTarget_ = startingApproach_ = true;
            goalTemp_ = temp + heatingGain_;
            goalSystime_ = eventtime + checkGainTime_;
        } else if (error_ >= maxError_) {
            // Failure due to inability to maintain target temperature
            return heaterFault();
        }
    } else if (temp >= goalTemp_) {
        // Temperature approaching target - reset checks
        startingApproach_ = false;
        error_ = 0.;
        goalTemp_ = temp + heatingGain_;
        goalSystime_ = eventtime + checkGainTime_;
    } else if (eventtime >= goalSystime_) {
        // Temperature is no longer approaching target
        approachingTarget_ = false;
        printer_->log(std::format(
            "Heater {} no longer approaching target {:.3f}", heaterName_,
            target));
    } else if (startingApproach_) {
        goalTemp_ = std::min(goalTemp_, temp + heatingGain_);
    }
    lastTarget_ = target;
    return eventtime + 1.;
}

double HeaterCheck::heaterFault()
{
    const std::string msg =
        std::format("Heater {} not heating at expected rate", heaterName_);
    printer_->log(msg);
    printer_->invokeShutdown(msg + kHintThermal);
    return Reactor::NEVER;
}

// ---------------------------------------------------------------------------
// homing_heaters.py — HomingHeaters
// ---------------------------------------------------------------------------

HomingHeaters::HomingHeaters(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , disableHeaters_(config.getListOr("heaters", std::nullopt))
    , flakySteppers_(config.getListOr("steppers", std::nullopt))
{
    pheaters_ = loadHeaters(printer_);
    printer_->registerEventHandler(
        "klippy:connect", [this](const EventArgs&) -> StatusValue {
            handleConnect();
            return statusNull();
        });
    printer_->registerEventHandler(
        "homing:homing_move_begin", [this](const EventArgs&) -> StatusValue {
            handleHomingMoveBegin();
            return statusNull();
        });
    printer_->registerEventHandler(
        "homing:homing_move_end", [this](const EventArgs&) -> StatusValue {
            handleHomingMoveEnd();
            return statusNull();
        });
}

void HomingHeaters::handleConnect()
{
    // heaters to disable
    const auto& allHeaters = pheaters_->getAllHeaters();
    if (!disableHeaters_.has_value()) {
        disableHeaters_ = allHeaters;
    } else {
        for (const auto& h : *disableHeaters_) {
            if (std::find(allHeaters.begin(), allHeaters.end(), h) ==
                allHeaters.end())
                throw ConfigError(
                    "One or more of these heaters are unknown: " +
                    pyListRepr(*disableHeaters_));
        }
    }
    // steppers valid?
    if (flakySteppers_.has_value()) {
        ToolHead* toolhead = lookupToolHeadObj(printer_);
        std::vector<std::string> allSteppers;
        if (toolhead && toolhead->getKinematics()) {
            for (MCUStepper* s : toolhead->getKinematics()->getSteppers())
                allSteppers.push_back(s->getName());
        }
        for (const auto& s : *flakySteppers_) {
            if (std::find(allSteppers.begin(), allSteppers.end(), s) ==
                allSteppers.end())
                throw ConfigError(
                    "One or more of these steppers are unknown: " +
                    pyListRepr(*flakySteppers_));
        }
    }
}

bool HomingHeaters::checkEligible(
    const std::vector<IEndstop*>& endstops) const
{
    if (!flakySteppers_.has_value())
        return true;
    for (IEndstop* es : endstops) {
        for (TriggerStepper* s : es->getSteppers()) {
            if (std::find(flakySteppers_->begin(), flakySteppers_->end(),
                          s->getName()) != flakySteppers_->end())
                return true;
        }
    }
    return false;
}

void HomingHeaters::handleHomingMoveBegin()
{
    // Upstream receives the HomingMove as the event argument; here it is
    // published through Printer::activeHomingMove() (see header note).
    auto* hmove = static_cast<HomingMove*>(printer_->activeHomingMove());
    if (hmove == nullptr)
        return;
    const auto endstops = hmove->getEndstops();
    if (!checkEligible(endstops))
        return;
    for (const auto& heaterName : *disableHeaters_) {
        Heater* heater = pheaters_->lookupHeater(heaterName);
        targetSave_[heaterName] = heater->getTemp(0.).second;
        heater->setTemp(0.);
    }
}

void HomingHeaters::handleHomingMoveEnd()
{
    auto* hmove = static_cast<HomingMove*>(printer_->activeHomingMove());
    if (hmove == nullptr)
        return;
    const auto endstops = hmove->getEndstops();
    if (!checkEligible(endstops))
        return;
    for (const auto& heaterName : *disableHeaters_) {
        Heater* heater = pheaters_->lookupHeater(heaterName);
        auto it = targetSave_.find(heaterName);
        if (it != targetSave_.end())
            heater->setTemp(it->second);
    }
}

// ---------------------------------------------------------------------------
// pid_calibrate.py — ControlAutoTune + PIDCalibrate
// ---------------------------------------------------------------------------

/// Reactor task performing the blocking temperature wait and the final
/// PID computation (defined after PIDCalibrate::cmdPIDCalibrate).
Task<void> pidCalibrateTask(
    Printer* printer, Heater* heater,
    std::shared_ptr<ControlAutoTune> calibrate,
    std::unique_ptr<HeaterControl> oldControl, double target,
    bool writeFile, IGcodeResponder* responder);

ControlAutoTune::ControlAutoTune(Heater& heater, double target)
    : heater_(heater)
    , heaterMaxPower_(heater.getMaxPower())
    , calibrateTemp_(target)
{
}

void ControlAutoTune::setPwm(double readTime, double value)
{
    if (value != lastPwm_) {
        pwmSamples_.push_back(
            {readTime + heater_.getPwmDelay(), value});
        lastPwm_ = value;
    }
    heater_.setPwm(readTime, value);
}

void ControlAutoTune::temperatureUpdate(double readTime, double temp,
                                        double /*targetTemp*/)
{
    tempSamples_.push_back({readTime, temp});
    // Check if the temperature has crossed the target and
    // enable/disable the heater if so.
    if (heating_ && temp >= calibrateTemp_) {
        heating_ = false;
        checkPeaks();
        heater_.alterTarget(calibrateTemp_ - kTunePidDelta);
    } else if (!heating_ && temp <= calibrateTemp_) {
        heating_ = true;
        checkPeaks();
        heater_.alterTarget(calibrateTemp_);
    }
    // Check if this temperature is a peak and record it if so
    if (heating_) {
        setPwm(readTime, heaterMaxPower_);
        if (temp < peak_) {
            peak_ = temp;
            peakTime_ = readTime;
        }
    } else {
        setPwm(readTime, 0.);
        if (temp > peak_) {
            peak_ = temp;
            peakTime_ = readTime;
        }
    }
}

bool ControlAutoTune::checkBusy(double /*eventtime*/,
                                double /*smoothedTemp*/,
                                double /*targetTemp*/)
{
    // Upstream: `self.heating or len(self.peaks) < 12`.
    return heating_ || peaks_.size() < 12;
}

void ControlAutoTune::checkPeaks()
{
    peaks_.push_back({peak_, peakTime_});
    if (heating_)
        peak_ = 9999999.;
    else
        peak_ = -9999999.;
    if (peaks_.size() < 4)
        return;
    (void)calcPid(peaks_.size() - 1);
}

std::array<double, 3> ControlAutoTune::calcPid(size_t pos) const
{
    const double tempDiff = peaks_[pos].first - peaks_[pos - 1].first;
    const double timeDiff = peaks_[pos].second - peaks_[pos - 2].second;
    // Use Astrom-Hagglund method to estimate Ku and Tu
    const double amplitude = .5 * std::abs(tempDiff);
    const double ku =
        4. * heaterMaxPower_ / (M_PI * amplitude);
    const double tu = timeDiff;
    // Use Ziegler-Nichols method to generate PID parameters
    const double ti = 0.5 * tu;
    const double td = 0.125 * tu;
    const double kp = 0.6 * ku * Heater::kPidParamBase;
    const double ki = kp / ti;
    const double kd = kp * td;
    if (Printer* printer = heater_.getPrinter())
        printer->log(std::format(
            "Autotune: raw={:.6f}/{:.6f} Ku={:.6f} Tu={:.6f}  "
            "Kp={:.6f} Ki={:.6f} Kd={:.6f}",
            tempDiff, heaterMaxPower_, ku, tu, kp, ki, kd));
    return {kp, ki, kd};
}

std::array<double, 3> ControlAutoTune::calcFinalPid() const
{
    // cycle_times = [(peaks[pos][1] - peaks[pos-2][1], pos)
    //                for pos in range(4, len(peaks))]
    std::vector<std::pair<double, size_t>> cycleTimes;
    for (size_t pos = 4; pos < peaks_.size(); ++pos)
        cycleTimes.push_back({peaks_[pos].second - peaks_[pos - 2].second,
                              pos});
    std::sort(cycleTimes.begin(), cycleTimes.end());
    const size_t midpointPos = cycleTimes[cycleTimes.size() / 2].second;
    return calcPid(midpointPos);
}

void ControlAutoTune::writeFile(const std::string& filename) const
{
    std::ofstream f(filename);
    for (const auto& [time, value] : pwmSamples_)
        f << std::format("pwm: {:.3f} {:.3f}\n", time, value);
    for (const auto& [time, temp] : tempSamples_)
        f << std::format("{:.3f} {:.3f}\n", time, temp);
}

PIDCalibrate::PIDCalibrate(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    pheaters_ = loadHeaters(printer_);
    if (auto* gcode = lookupGcodeObj(printer_)) {
        gcode->registerCommand(
            "PID_CALIBRATE",
            [this](GcodeCommand& gcmd) { cmdPIDCalibrate(gcmd); },
            false, "Run PID calibration test");
    }
}

void PIDCalibrate::cmdPIDCalibrate(GcodeCommand& gcmd)
{
    const std::string heaterName = gcmd.get("HEATER");
    const double target = gcmd.getFloat("TARGET");
    const int64_t writeFile = gcmd.getInt("WRITE_FILE", 0);
    Heater* heater = nullptr;
    try {
        heater = pheaters_->lookupHeater(heaterName);
    } catch (const ConfigError& e) {
        throw CommandError(e.what());
    }
    // Upstream: toolhead.get_last_move_time() (flush/parity side effect).
    if (ToolHead* toolhead = lookupToolHeadObj(printer_))
        (void)toolhead->getLastMoveTime();
    // Upstream keeps the ControlAutoTune python object alive for
    // write_file/calc_final_pid after restoring the old control; the
    // SharedControl wrapper gives the heater ownership while the
    // shared_ptr keeps the calibrate alive past the restore.
    auto calibrate = std::make_shared<ControlAutoTune>(*heater, target);
    auto oldControl = heater->setControl(
        std::make_unique<SharedControl>(calibrate));
    // Upstream blocks inside set_temperature(wait=True); the synchronous
    // handler spawns the wait+analysis as a reactor task instead (see
    // header note).  The responder (the long-lived GcodeDispatch) is
    // safe to capture; the GcodeCommand itself is not.
    calibrateTask_ = pidCalibrateTask(
        printer_, heater, calibrate, std::move(oldControl), target,
        writeFile != 0, gcmd.responder());
}

Task<void> pidCalibrateTask(
    Printer* printer, Heater* heater,
    std::shared_ptr<ControlAutoTune> calibrate,
    std::unique_ptr<HeaterControl> oldControl, double target,
    bool writeFile, IGcodeResponder* responder)
{
    Reactor& reactor = printer->reactor();
    auto fail = [&](const std::string& msg) {
        responder->respondRaw("!! " + msg);
    };
    // pheaters.set_temperature(heater, target, wait=True)
    if (ToolHead* toolhead = lookupToolHeadObj(printer))
        toolhead->registerLookaheadCallback([](double) {});
    try {
        heater->setTemp(target);
    } catch (const CommandError& e) {
        // Upstream except command_error: restore control, re-raise.
        heater->setControl(std::move(oldControl));
        fail(e.what());
        co_return;
    }
    // _wait_for_temperature: poll heater.check_busy (which delegates to
    // the swapped-in ControlAutoTune) once per second.
    double eventtime = reactor.monotonic();
    while (!printer->isShutdown() && heater->checkBusy(eventtime)) {
        if (ToolHead* toolhead = lookupToolHeadObj(printer))
            (void)toolhead->getLastMoveTime();
        co_await sleepUntil(reactor, eventtime + 1.);
        eventtime = reactor.monotonic();
    }
    // Restore the previous control algorithm.
    heater->setControl(std::move(oldControl));
    if (writeFile)
        calibrate->writeFile("/tmp/heattest.txt");
    if (calibrate->checkBusy(0., 0., 0.)) {
        fail("pid_calibrate interrupted");
        co_return;
    }
    // Log and report results
    const auto [kp, ki, kd] = calibrate->calcFinalPid();
    printer->log(std::format("Autotune: final: Kp={} Ki={} Kd={}", kp, ki,
                             kd));
    responder->respondInfo(
        std::format(
            "PID parameters: pid_Kp={:.3f} pid_Ki={:.3f} pid_Kd={:.3f}\n"
            "The SAVE_CONFIG command will update the printer config file\n"
            "with these parameters and restart the printer.",
            kp, ki, kd));
    // Store results for SAVE_CONFIG (upstream configfile.set ->
    // autosave.set).
    const std::string cfgname = heater->getName();
    auto configObj = printer->lookupObject("configfile", nullptr);
    if (auto* configfile = dynamic_cast<PrinterConfig*>(configObj.get())) {
        configfile->autosave().set(cfgname, "control", "pid");
        configfile->autosave().set(cfgname, "pid_Kp",
                                   std::format("{:.3f}", kp));
        configfile->autosave().set(cfgname, "pid_Ki",
                                   std::format("{:.3f}", ki));
        configfile->autosave().set(cfgname, "pid_Kd",
                                   std::format("{:.3f}", kd));
    }
    co_return;
}

// ---------------------------------------------------------------------------
// Module registration
// ---------------------------------------------------------------------------

void registerHeaterModuleExtras(ModuleRegistry& registry)
{
    // heater_generic.py — load_config_prefix returns the Heater itself.
    registry.registerModule(
        "heater_generic", ModuleKind::PrefixRequired,
        nullptr,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            PrinterHeaters* pheaters = loadHeaters(config.getPrinter());
            return pheaters->setupHeater(config);
        });
    // verify_heater.py — load_config_prefix.
    registry.registerModule(
        "verify_heater", ModuleKind::PrefixRequired,
        nullptr,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<HeaterCheck>(config);
        });
    // heater_bed.py — load_config ([heater_bed] bare section).
    registry.registerModule(
        "heater_bed", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterHeaterBed>(config);
        });
    // homing_heaters.py — load_config.
    registry.registerModule(
        "homing_heaters", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<HomingHeaters>(config);
        });
    // pid_calibrate.py — load_config.
    registry.registerModule(
        "pid_calibrate", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PIDCalibrate>(config);
        });
}

} // namespace tether::klipper::host
