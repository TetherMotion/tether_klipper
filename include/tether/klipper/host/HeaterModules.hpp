#pragma once

/**
 * @file HeaterModules.hpp
 * @brief KLIPPY-040 — host2 ports of upstream klippy/extras
 *        heater_bed.py, heater_generic.py, verify_heater.py,
 *        homing_heaters.py, and pid_calibrate.py.
 *
 * Deviations from upstream (shared with the rest of the host2 port):
 *  - Gcode handlers are synchronous, so PID_CALIBRATE's blocking
 *    set_temperature(wait=True) + analysis runs as a detached reactor
 *    task; the "ok" ack and any M105-style reports precede the final
 *    respond_info (upstream blocks inside the command coroutine).
 *  - homing:homing_move_begin/end event args cannot carry the
 *    HomingMove object through StatusValue, so HomingHeaters reads the
 *    in-flight move via Printer::activeHomingMove() instead of the
 *    event argument.
 */

#include <array>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/Heaters.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/ReactorTask.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class HomingMove;
class IEndstop;
class IGcodeResponder;
class ModuleRegistry;
class Printer;
class Reactor;

// ---------------------------------------------------------------------------
// heater_bed.py — PrinterHeaterBed
// ---------------------------------------------------------------------------

/// Upstream heater_bed.PrinterHeaterBed: a [heater_bed] section wrapping
/// pheaters.setup_heater(config, 'B') plus the M140/M190 commands.
class PrinterHeaterBed : public PrinterObject {
public:
    explicit PrinterHeaterBed(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    /// Upstream self.get_status = self.heater.get_status.
    StatusMap getStatus(double eventtime) override;
    /// Upstream self.stats = self.heater.stats.
    std::pair<bool, std::string> stats(double eventtime) override;

private:
    void cmdM140(GcodeCommand& gcmd, bool wait);
    void cmdM190(GcodeCommand& gcmd);

    PrinterHeaters* pheaters_ = nullptr;
    std::shared_ptr<Heater> heater_;
};

// ---------------------------------------------------------------------------
// verify_heater.py — HeaterCheck
// ---------------------------------------------------------------------------

/// Upstream verify_heater.HeaterCheck: [verify_heater <heater_name>]
/// periodic check that the heater is gaining temperature as expected.
class HeaterCheck : public PrinterObject {
public:
    explicit HeaterCheck(ConfigWrapper& config);

private:
    void handleConnect();
    void handleShutdown();
    /// Timer callback; returns the next waketime (eventtime+1 or NEVER).
    double checkEvent(double eventtime);
    /// Returns Reactor::NEVER after invoking shutdown.
    double heaterFault();

    PrinterHeaters* pheaters_ = nullptr;
    Reactor* reactor_ = nullptr;
    std::string heaterName_;
    Heater* heater_ = nullptr;
    double hysteresis_ = 0.;
    double maxError_ = 0.;
    double heatingGain_ = 0.;
    double checkGainTime_ = 0.;
    bool approachingTarget_ = false;
    bool startingApproach_ = false;
    double lastTarget_ = 0., goalTemp_ = 0., error_ = 0.;
    double goalSystime_ = 0.;
    TimerHandle checkTimer_;
};

// ---------------------------------------------------------------------------
// homing_heaters.py — HomingHeaters
// ---------------------------------------------------------------------------

/// Upstream homing_heaters.HomingHeaters: disables configured heaters
/// while a homing move touches configured (flaky) endstops, restoring
/// their targets afterwards.
class HomingHeaters : public PrinterObject {
public:
    explicit HomingHeaters(ConfigWrapper& config);

private:
    void handleConnect();
    void handleHomingMoveBegin();
    void handleHomingMoveEnd();
    bool checkEligible(const std::vector<IEndstop*>& endstops) const;

    PrinterHeaters* pheaters_ = nullptr;
    std::optional<std::vector<std::string>> disableHeaters_;
    std::optional<std::vector<std::string>> flakySteppers_;
    /// heater name -> saved target (upstream self.target_save).
    std::map<std::string, double> targetSave_;
};

// ---------------------------------------------------------------------------
// pid_calibrate.py — PIDCalibrate + ControlAutoTune
// ---------------------------------------------------------------------------

/// Upstream pid_calibrate.ControlAutoTune: a HeaterControl that cycles
/// the heater above/below the target to measure Ku/Tu, then derives
/// PID parameters via Ziegler-Nichols.
class ControlAutoTune : public HeaterControl {
public:
    /// Upstream TUNE_PID_DELTA.
    static constexpr double kTunePidDelta = 5.0;

    ControlAutoTune(Heater& heater, double target);

    // HeaterControl interface.
    void temperatureUpdate(double readTime, double temp,
                           double targetTemp) override;
    bool checkBusy(double eventtime, double smoothedTemp,
                   double targetTemp) override;

    /// Upstream calc_pid(pos) -> (Kp, Ki, Kd).
    std::array<double, 3> calcPid(size_t pos) const;
    /// Upstream calc_final_pid.
    std::array<double, 3> calcFinalPid() const;
    /// Upstream write_file (offline analysis helper).
    void writeFile(const std::string& filename) const;

    /// Upstream self.peaks (read for tests/status).
    const std::vector<std::pair<double, double>>& peaks() const
    {
        return peaks_;
    }

private:
    /// Upstream set_pwm — records PWM transitions for write_file.
    void setPwm(double readTime, double value);
    /// Upstream check_peaks.
    void checkPeaks();

    Heater& heater_;
    double heaterMaxPower_;
    double calibrateTemp_;
    // Heating control
    bool heating_ = false;
    double peak_ = 0.;
    double peakTime_ = 0.;
    // Peak recording
    std::vector<std::pair<double, double>> peaks_;
    // Sample recording
    double lastPwm_ = 0.;
    std::vector<std::pair<double, double>> pwmSamples_;
    std::vector<std::pair<double, double>> tempSamples_;
};

/// Upstream pid_calibrate.PIDCalibrate: the PID_CALIBRATE command.
class PIDCalibrate : public PrinterObject {
public:
    explicit PIDCalibrate(ConfigWrapper& config);

private:
    void cmdPIDCalibrate(GcodeCommand& gcmd);

    PrinterHeaters* pheaters_ = nullptr;
    /// Keeps the in-flight calibration alive (upstream runs it inside
    /// the gcode coroutine; a new command replaces the slot).
    Task<void> calibrateTask_;
};

/// Register the KLIPPY-040 heater-side modules: heater_bed,
/// heater_generic (load_config_prefix), verify_heater
/// (load_config_prefix), homing_heaters, pid_calibrate.
void registerHeaterModuleExtras(ModuleRegistry& registry);

} // namespace tether::klipper::host
