#pragma once

/**
 * @file EndstopPhase.hpp
 * @brief Master port of klippy/extras/endstop_phase.py (KLIPPY-044).
 *
 * [endstop_phase <name>] — per-stepper-section phase tracking and
 * endstop position adjustment (upstream EndstopPhase / PhaseCalc).
 * [endstop_phase] — the EndstopPhases coordinator: homing stats
 * collection, ENDSTOP_PHASE_CALIBRATE command, last_home status.
 *
 * Event-object note: upstream homing:home_rails_end handlers receive
 * (homing_state, rails).  StatusValue cannot carry those objects, so
 * Homing publishes them through Printer::activeHomingState() /
 * Printer::activeHomingRails() for the duration of the synchronous
 * send_event dispatch; the handlers read them back from there.
 */

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class GcodeDispatch;
class GenericPrinterRail;
class MCUStepper;
class ModuleRegistry;
class PhaseCalc;
class Printer;
class TriggerStepper;

/// Upstream PhaseCalc — trigger-phase tracker for one stepper.
class PhaseCalc {
public:
    PhaseCalc(Printer* printer, std::string name,
              std::optional<int> phases = std::nullopt);

    /// Upstream lookup_tmc (klippy:connect handler).
    void lookupTmc();
    /// Upstream convert_phase(driver_phase, driver_phases).
    int convertPhase(int driverPhase, int driverPhases) const;
    /// Upstream calc_phase(stepper, trig_mcu_pos).
    int calcPhase(TriggerStepper* stepper, int64_t trigMcuPos);

    Printer* printer_ = nullptr;
    std::string name_;
    std::optional<int> phases_;
    std::shared_ptr<PrinterObject> tmcModule_;
    /// Upstream phase_history / last_phase / last_mcu_position —
    /// disengaged until phases are known (klippy:connect for configured
    /// steppers, or TMC lookup for stats_only trackers).
    std::optional<std::vector<int64_t>> phaseHistory_;
    std::optional<int> lastPhase_;
    std::optional<int64_t> lastMcuPosition_;
    bool isPrimary_ = false;
    bool statsOnly_ = false;
};

/// Upstream EndstopPhase — one [endstop_phase <name>] section.
class EndstopPhase : public PrinterObject {
public:
    explicit EndstopPhase(ConfigWrapper& config);

    /// Borrowed by EndstopPhases for stats tracking (upstream
    /// m.phase_calc).
    PhaseCalc& phaseCalc() { return *phaseCalc_; }

    /// Upstream handle_home_rails_end(homing_state, rails).
    void handleHomeRailsEnd();

private:
    /// Upstream align_endstop(rail).
    double alignEndstop(GenericPrinterRail& rail);
    /// Upstream get_homed_offset(stepper, trig_mcu_pos).
    double getHomedOffset(TriggerStepper* stepper, int64_t trigMcuPos);

    Printer* printer_ = nullptr;
    std::string name_;
    double stepDist_ = 0.;
    int phases_ = 0;
    std::unique_ptr<PhaseCalc> phaseCalc_;
    std::optional<int> endstopPhase_;
    bool endstopAlignZero_ = false;
    int endstopPhaseAccuracy_ = 0;
};

/// Upstream EndstopPhases — the bare [endstop_phase] object.
class EndstopPhases : public PrinterObject {
public:
    explicit EndstopPhases(ConfigWrapper& config);

    /// Upstream update_stepper(stepper, trig_mcu_pos, is_primary).
    void updateStepper(MCUStepper* stepper, int64_t trigMcuPos,
                       bool isPrimary);
    /// Upstream handle_home_rails_end(homing_state, rails).
    void handleHomeRailsEnd();
    /// Upstream cmd_ENDSTOP_PHASE_CALIBRATE.
    void cmdCalibrate(GcodeCommand& gcmd);
    /// Upstream report_stats.
    void reportStats();
    /// Upstream generate_stats -> (best_phase, phases).
    std::pair<int, int> generateStats(const std::string& stepperName,
                                      PhaseCalc& phaseCalc);

    bool hasGetStatus() const override { return true; }
    /// Upstream get_status -> {'last_home': {...}}.
    StatusMap getStatus(double eventtime) override;

private:
    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    /// stepper name -> PhaseCalc.  Values are either borrowed from
    /// EndstopPhase objects (which live in the printer object map for
    /// the process lifetime) or owned via ownedCalcs_.
    std::map<std::string, PhaseCalc*> tracking_;
    std::vector<std::unique_ptr<PhaseCalc>> ownedCalcs_;
};

/// Upstream endstop_phase.load_config + load_config_prefix.
void registerEndstopPhaseModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
