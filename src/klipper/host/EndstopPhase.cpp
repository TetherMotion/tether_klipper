/**
 * @file EndstopPhase.cpp
 * @brief KLIPPY-044 — host port of klippy/extras/endstop_phase.py.
 */

#include "tether/klipper/host/EndstopPhase.hpp"

#include <algorithm>
#include <cmath>
#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <format>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Homing.hpp"
#include "tether/klipper/host/McuEndstop.hpp"
#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/PrinterStepper.hpp"
#include "tether/klipper/host/Rail.hpp"
#include "tether/klipper/host/StatusTypes.hpp"
#include "tether/klipper/host/TmcDriver.hpp"

namespace tether::klipper::host {
namespace {

/// Upstream TRINAMIC_DRIVERS.
constexpr const char* kTrinamicDrivers[] = {
    "tmc2130", "tmc2208", "tmc2209", "tmc2240", "tmc2660", "tmc5160",
};

/// Upstream " ".join(config.get_name().split()[1:]) — the section name
/// minus its first whitespace-delimited word.
std::string moduleSuffix(const std::string& section)
{
    std::vector<std::string> words;
    size_t pos = 0;
    while (pos < section.size()) {
        while (pos < section.size() &&
               std::isspace(static_cast<unsigned char>(section[pos])))
            ++pos;
        const size_t start = pos;
        while (pos < section.size() &&
               !std::isspace(static_cast<unsigned char>(section[pos])))
            ++pos;
        if (pos > start)
            words.emplace_back(section.substr(start, pos - start));
    }
    std::string out;
    for (size_t i = 1; i < words.size(); ++i) {
        if (i > 1)
            out += ' ';
        out += words[i];
    }
    return out;
}

/// The (homing_state, rails) pair upstream passes to
/// homing:home_rails_end handlers, published through Printer slots for
/// the duration of the synchronous send_event dispatch.
Homing* activeHomingState(Printer& printer)
{
    return static_cast<Homing*>(printer.activeHomingState());
}

const std::vector<GenericPrinterRail*>* activeRails(Printer& printer)
{
    return static_cast<const std::vector<GenericPrinterRail*>*>(
        printer.activeHomingRails());
}

GcodeDispatch* lookupGcodeObj(Printer& printer)
{
    auto obj = printer.lookupObject("gcode", nullptr);
    return obj ? dynamic_cast<GcodeDispatch*>(obj.get()) : nullptr;
}

/// Python-style modulo (result has the sign of the divisor).
int64_t pyMod(int64_t a, int64_t b)
{
    const int64_t r = a % b;
    return (r != 0 && ((r < 0) != (b < 0))) ? r + b : r;
}

} // namespace

// ---------------------------------------------------------------------------
// PhaseCalc
// ---------------------------------------------------------------------------

PhaseCalc::PhaseCalc(Printer* printer, std::string name,
                     std::optional<int> phases)
    : printer_(printer), name_(std::move(name)), phases_(phases)
{
}

void PhaseCalc::lookupTmc()
{
    // Upstream iterates TRINAMIC_DRIVERS and uses the first matching
    // '<driver> <name>' object; when phases are not configured it
    // adopts the driver's phase count via get_phase_offset().
    for (const char* driver : kTrinamicDrivers) {
        const std::string driverName = std::string(driver) + " " + name_;
        auto module = printer_->lookupObject(driverName, nullptr);
        if (module) {
            tmcModule_ = module;
            if (!phases_) {
                if (const auto* tmc =
                        dynamic_cast<const TmcDriver*>(module.get()))
                    phases_ = tmc->getPhaseOffset().second;
            }
            break;
        }
    }
    if (phases_.has_value())
        phaseHistory_.emplace(*phases_, 0);
}

int PhaseCalc::convertPhase(int driverPhase, int driverPhases) const
{
    // Upstream: int(float(driver_phase) / driver_phases * phases + .5)
    //             % phases
    const int phases = *phases_;
    const int v = static_cast<int>(
        static_cast<double>(driverPhase) / driverPhases * phases + .5);
    return v % phases;
}

int PhaseCalc::calcPhase(TriggerStepper* /*stepper*/, int64_t trigMcuPos)
{
    int64_t mcuPhaseOffset = 0;
    if (tmcModule_) {
        // Upstream queries tmc_module.get_phase_offset() on every
        // calc_phase; the MCU phase offset is only known after the
        // driver's phase sync has run.  An unknown offset is a
        // command error unless debugoutput is set.
        const auto* tmc =
            dynamic_cast<const TmcDriver*>(tmcModule_.get());
        const std::optional<int64_t> off =
            tmc ? tmc->getPhaseOffset().first : std::nullopt;
        if (!off.has_value()) {
            if (!printer_->startArgs().debugoutput.has_value())
                throw CommandError("Stepper " + name_ + " phase unknown");
        } else {
            mcuPhaseOffset = *off;
        }
    }
    if (!phases_.has_value())
        throw CommandError("Stepper " + name_ + " phase count unknown");
    const int phases = *phases_;
    // Upstream allocates phase_history in lookup_tmc (klippy:connect);
    // allocate lazily here too so a homing before connect (or a missed
    // event in tests) cannot dereference a disengaged optional.
    if (!phaseHistory_.has_value())
        phaseHistory_.emplace(phases, 0);
    const int phase =
        static_cast<int>(pyMod(trigMcuPos + mcuPhaseOffset, phases));
    (*phaseHistory_)[phase] += 1;
    lastPhase_ = phase;
    lastMcuPosition_ = trigMcuPos;
    return phase;
}

// ---------------------------------------------------------------------------
// EndstopPhase ([endstop_phase <name>])
// ---------------------------------------------------------------------------

EndstopPhase::EndstopPhase(ConfigWrapper& config)
    : PrinterObject(config.getPrinter()), printer_(config.getPrinter())
{
    name_ = moduleSuffix(config.getName());
    // Obtain step_distance and microsteps from stepper config section.
    auto sconfig = config.getSection(name_);
    const auto [rotationDist, stepsPerRotation] =
        parseStepDistance(sconfig, std::nullopt, false);
    stepDist_ = rotationDist / stepsPerRotation;
    phases_ = static_cast<int>(
                  sconfig.getInt("microsteps", std::nullopt, std::nullopt,
                                 false)) *
              4;
    phaseCalc_ = std::make_unique<PhaseCalc>(printer_, name_, phases_);
    // Register event handlers.
    printer_->registerEventHandler(
        "klippy:connect",
        [this](const EventArgs&) {
            phaseCalc_->lookupTmc();
            return statusNull();
        });
    printer_->registerEventHandler(
        "homing:home_rails_end",
        [this](const EventArgs&) {
            handleHomeRailsEnd();
            return statusNull();
        });
    printer_->loadObject(config, "endstop_phase");

    // Read config.
    if (config.getOr("trigger_phase", std::nullopt, true).has_value()) {
        const auto pl = config.getIntList("trigger_phase", "/", 2, true);
        const int64_t p = pl[0], ps = pl[1];
        if (p >= ps)
            throw ConfigError("Invalid trigger_phase '" +
                              config.get("trigger_phase", true) + "'");
        endstopPhase_ = phaseCalc_->convertPhase(static_cast<int>(p),
                                                 static_cast<int>(ps));
    }
    endstopAlignZero_ =
        config.getBoolOr("endstop_align_zero", false, true).value();
    const auto endstopAccuracy = config.getFloatOr(
        "endstop_accuracy", std::nullopt, std::nullopt, std::nullopt, 0.,
        std::nullopt, true);
    // Determine endstop accuracy.
    if (!endstopAccuracy.has_value())
        endstopPhaseAccuracy_ = phases_ / 2 - 1;
    else if (endstopPhase_.has_value())
        endstopPhaseAccuracy_ =
            static_cast<int>(std::ceil(*endstopAccuracy * .5 / stepDist_));
    else
        endstopPhaseAccuracy_ =
            static_cast<int>(std::ceil(*endstopAccuracy / stepDist_));
    if (endstopPhaseAccuracy_ >= phases_ / 2)
        throw ConfigError(
            "Endstop for " + name_ +
            " is not accurate enough for stepper phase adjustment");
    if (printer_->startArgs().debugoutput.has_value())
        endstopPhaseAccuracy_ = phases_;
}

double EndstopPhase::alignEndstop(GenericPrinterRail& rail)
{
    if (!endstopAlignZero_ || !endstopPhase_.has_value())
        return 0.;
    // Adjust the endstop position so 0.0 is always at a full step.
    const int microsteps = phases_ / 4;
    const int halfMicrosteps = microsteps / 2;
    // Upstream % is Python-modulo; the dividend is non-negative here.
    const int phaseOffsetSteps =
        (((*endstopPhase_ + halfMicrosteps) % microsteps) - halfMicrosteps);
    const double phaseOffset = phaseOffsetSteps * stepDist_;
    const double fullStep = microsteps * stepDist_;
    const double pe = rail.getHomingInfo().positionEndstop;
    // int(pe / full_step + .5) — Python int() truncates toward zero.
    return std::trunc(pe / fullStep + .5) * fullStep - pe + phaseOffset;
}

double EndstopPhase::getHomedOffset(TriggerStepper* stepper,
                                    int64_t trigMcuPos)
{
    const int phase = phaseCalc_->calcPhase(stepper, trigMcuPos);
    if (!endstopPhase_.has_value()) {
        printer_->log(std::format("Setting {} endstop phase to {}", name_,
                                  phase));
        endstopPhase_ = phase;
        return 0.;
    }
    int delta = static_cast<int>(pyMod(phase - *endstopPhase_, phases_));
    if (delta >= phases_ - endstopPhaseAccuracy_)
        delta -= phases_;
    else if (delta > endstopPhaseAccuracy_)
        throw CommandError(std::format("Endstop {} incorrect phase (got {} "
                                       "vs {})",
                                       name_, phase, *endstopPhase_));
    return delta * stepDist_;
}

void EndstopPhase::handleHomeRailsEnd()
{
    const auto* rails = activeRails(*printer_);
    Homing* homing = activeHomingState(*printer_);
    if (!rails || !homing)
        return;
    for (auto* rail : *rails) {
        const auto& endstops = rail->getEndstops();
        if (endstops.empty())
            continue;
        const auto steppers = endstops.front().first->getSteppers();
        if (steppers.empty())
            continue;
        TriggerStepper* stepper = steppers.front();
        if (stepper->getName() == name_) {
            const int64_t trigMcuPos = homing->getTriggerPosition(name_);
            const double align = alignEndstop(*rail);
            const double offset = getHomedOffset(stepper, trigMcuPos);
            homing->setStepperAdjustment(name_, align + offset);
            return;
        }
    }
}

// ---------------------------------------------------------------------------
// EndstopPhases ([endstop_phase])
// ---------------------------------------------------------------------------

EndstopPhases::EndstopPhases(ConfigWrapper& config)
    : PrinterObject(config.getPrinter()), printer_(config.getPrinter())
{
    // Register handlers.
    printer_->registerEventHandler(
        "homing:home_rails_end",
        [this](const EventArgs&) {
            handleHomeRailsEnd();
            return statusNull();
        });
    gcode_ = lookupGcodeObj(*printer_);
    if (!gcode_)
        throw ConfigError("gcode object not available");
    gcode_->registerCommand("ENDSTOP_PHASE_CALIBRATE",
                            [this](GcodeCommand& gcmd) {
                                cmdCalibrate(gcmd);
                            },
                            false, "Calibrate stepper phase");
}

void EndstopPhases::updateStepper(MCUStepper* stepper, int64_t trigMcuPos,
                                  bool isPrimary)
{
    const std::string& stepperName = stepper->getName();
    PhaseCalc* phaseCalc = nullptr;
    auto it = tracking_.find(stepperName);
    if (it == tracking_.end()) {
        // Check if stepper has an endstop_phase config section defined.
        auto m = printer_->lookupObject("endstop_phase " + stepperName,
                                        nullptr);
        if (m) {
            if (auto* ep = dynamic_cast<EndstopPhase*>(m.get()))
                phaseCalc = &ep->phaseCalc();
        }
        if (!phaseCalc) {
            // Create new PhaseCalc tracker (upstream stats_only).
            auto owned =
                std::make_unique<PhaseCalc>(printer_, stepperName);
            owned->statsOnly_ = true;
            owned->lookupTmc();
            phaseCalc = owned.get();
            ownedCalcs_.push_back(std::move(owned));
        }
        tracking_[stepperName] = phaseCalc;
    }
    else {
        phaseCalc = it->second;
    }
    if (!phaseCalc->phaseHistory_.has_value())
        return;
    if (isPrimary)
        phaseCalc->isPrimary_ = true;
    if (phaseCalc->statsOnly_)
        phaseCalc->calcPhase(stepper, trigMcuPos);
}

void EndstopPhases::handleHomeRailsEnd()
{
    const auto* rails = activeRails(*printer_);
    Homing* homing = activeHomingState(*printer_);
    if (!rails || !homing)
        return;
    for (auto* rail : *rails) {
        bool isPrimary = true;
        for (auto* stepper : rail->getSteppers()) {
            const std::string& sname = stepper->getName();
            const int64_t trigMcuPos = homing->getTriggerPosition(sname);
            updateStepper(stepper, trigMcuPos, isPrimary);
            isPrimary = false;
        }
    }
}

void EndstopPhases::cmdCalibrate(GcodeCommand& gcmd)
{
    // Upstream gcmd.get('STEPPER', None) — presence in params.
    const std::string* stepperName = gcmd.params().find("STEPPER");
    if (!stepperName) {
        reportStats();
        return;
    }
    PhaseCalc* phaseCalc = nullptr;
    if (auto it = tracking_.find(*stepperName); it != tracking_.end())
        phaseCalc = it->second;
    if (!phaseCalc || !phaseCalc->phaseHistory_.has_value())
        throw CommandError("Stats not available for stepper " +
                           *stepperName);
    const auto [endstopPhase, phases] =
        generateStats(*stepperName, *phaseCalc);
    if (!phaseCalc->isPrimary_)
        return;
    auto cfgObj = printer_->lookupObject("configfile", nullptr);
    auto* configfile = dynamic_cast<PrinterConfig*>(cfgObj.get());
    if (!configfile)
        throw CommandError("configfile object not available");
    const std::string section = "endstop_phase " + *stepperName;
    configfile->autosave().removeSection(section);
    configfile->autosave().set(section, "trigger_phase",
                              std::format("{}/{}", endstopPhase, phases));
    gcode_->respondInfo(
        "The SAVE_CONFIG command will update the printer config\n"
        "file with these parameters and restart the printer.");
}

std::pair<int, int> EndstopPhases::generateStats(
    const std::string& stepperName, PhaseCalc& phaseCalc)
{
    const auto& phaseHistory = *phaseCalc.phaseHistory_;
    const int phases = static_cast<int>(phaseHistory.size());
    const int halfPhases = phases / 2;
    // wph = phase_history + phase_history (doubled circular history).
    std::vector<int64_t> wph(phaseHistory.begin(), phaseHistory.end());
    wph.insert(wph.end(), phaseHistory.begin(), phaseHistory.end());
    // res = sorted (cost, phase) pairs; upstream res.sort() orders by
    // cost then phase — std::pair sorts identically.
    std::vector<std::pair<int64_t, int>> res;
    res.reserve(phases);
    for (int i = 0; i < phases; ++i) {
        const int phase = i + halfPhases;
        int64_t cost = 0;
        for (int j = i; j < i + phases; ++j)
            cost += wph[j] * std::llabs(static_cast<int64_t>(j) - phase);
        res.emplace_back(cost, phase);
    }
    std::sort(res.begin(), res.end());
    const int best = res.front().second;
    std::vector<int> found;
    for (int j = best - halfPhases; j < best + halfPhases; ++j)
        if (wph[j])
            found.push_back(j);
    const int bestPhase = static_cast<int>(pyMod(best, phases));
    if (found.empty())
        throw CommandError("No phase statistics for stepper " + stepperName);
    const int lo = static_cast<int>(pyMod(found.front(), phases));
    const int hi = static_cast<int>(pyMod(found.back(), phases));
    gcode_->respondInfo(std::format("{}: trigger_phase={}/{} (range {} to {})",
                                    stepperName, bestPhase, phases, lo,
                                    hi));
    return {bestPhase, phases};
}

void EndstopPhases::reportStats()
{
    if (tracking_.empty()) {
        gcode_->respondInfo(
            "No steppers found. (Be sure to home at least once.)");
        return;
    }
    // Upstream iterates sorted(self.tracking.keys()) — std::map order.
    for (const auto& [stepperName, pc] : tracking_) {
        if (!pc || !pc->isPrimary_ || !pc->phaseHistory_.has_value())
            continue;
        generateStats(stepperName, *pc);
    }
}

StatusMap EndstopPhases::getStatus(double /*eventtime*/)
{
    StatusMap lastHome;
    for (const auto& [name, pc] : tracking_) {
        if (!pc || !pc->phaseHistory_.has_value())
            continue;
        StatusMap entry;
        entry.items["phase"] = pc->lastPhase_.has_value()
                                   ? statusInt(*pc->lastPhase_)
                                   : statusNull();
        entry.items["phases"] = pc->phases_.has_value()
                                    ? statusInt(*pc->phases_)
                                    : statusNull();
        entry.items["mcu_position"] =
            pc->lastMcuPosition_.has_value()
                ? statusInt(*pc->lastMcuPosition_)
                : statusNull();
        lastHome.items[name] = statusObject(std::move(entry));
    }
    StatusMap out;
    out.items["last_home"] = statusObject(std::move(lastHome));
    return out;
}

void registerEndstopPhaseModule(ModuleRegistry& registry)
{
    registry.registerModule(
        "endstop_phase", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<EndstopPhases>(config);
        },
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<EndstopPhase>(config);
        });
}

} // namespace tether::klipper::host
