#pragma once

/**
 * @file PrintStats.hpp
 * @brief Master print_stats — port of klippy/extras/print_stats.py
 * (KLIPPY-037): virtual-SD print stat tracking, state machine, durations,
 * filament usage, and SET_PRINT_STATS_INFO.
 */

#include <cstdint>
#include <optional>
#include <string>

#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class GCodeMove;
class ModuleRegistry;
class Printer;

/// Upstream print_stats.PrintStats — registered as the 'print_stats'
/// printer object by the `print_stats` config module.
class PrintStats : public PrinterObject {
public:
    explicit PrintStats(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

    // -- Upstream API used by virtual_sdcard ---------------------------------
    /// Upstream set_current_file(filename).
    void setCurrentFile(const std::string& filename);
    /// Upstream reset().
    void reset();
    /// Upstream note_start().
    void noteStart();
    /// Upstream note_pause().
    void notePause();
    /// Upstream note_complete().
    void noteComplete();
    /// Upstream note_error(message).
    void noteError(const std::string& message);
    /// Upstream note_cancel().
    void noteCancel();

    /// Current state string (upstream get_status()['state']).
    const std::string& state() const { return state_; }

private:
    void handleActivateExtruder();
    void updateFilamentUsage(double eventtime);
    void noteFinish(const std::string& state,
                    const std::string& errorMessage = "");
    void cmdSetPrintStatsInfo(GcodeCommand& gcmd);

    /// Upstream _handle_activate_extruder: snapshot last e-position.
    void refreshLastEpos();

    GCodeMove* gcodeMove_ = nullptr;
    Printer* printer_ = nullptr;

    std::string filename_;
    std::string errorMessage_;
    std::string state_ = "standby";

    double prevPauseDuration_ = 0.;
    double lastEpos_ = 0.;
    double filamentUsed_ = 0.;
    double totalDuration_ = 0.;
    double initDuration_ = 0.;

    /// Upstream print_start_time / last_pause_time (monotonic seconds).
    std::optional<double> printStartTime_;
    std::optional<double> lastPauseTime_;

    std::optional<int64_t> infoTotalLayer_;
    std::optional<int64_t> infoCurrentLayer_;
};

/// Register the 'print_stats' module (load_config singleton).
void registerPrintStatsModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
