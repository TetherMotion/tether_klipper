#pragma once

/**
 * @file AdvancedProbes.hpp
 * @brief KLIPPY-065 — master ports of the advanced probe modules
 *        (pinned Klipper commit ce7002bedf37e938bb483572949f3703ac6476cb):
 *
 *          klippy/extras/bltouch.py            -> PrinterBLTouch
 *          klippy/extras/smart_effector.py     -> PrinterSmartEffector
 *          klippy/extras/probe_eddy_current.py -> PrinterEddyProbe
 *          klippy/extras/load_cell.py          -> LoadCell
 *          klippy/extras/load_cell_probe.py    -> LoadCellPrinterProbe
 *          klippy/extras/ldc1612.py            -> LDC1612 (+DriveCurrentCalibrate)
 *          klippy/extras/hx71x.py              -> HX71xBase (+HX711/HX717)
 *          klippy/extras/angle.py              -> Angle
 *
 * Also contains the generic probe-session helpers these modules need.
 * probe.py's SampleAveragingHelper/ProbeCommandHelper in the existing
 * Probe.cpp are bound to ProbeEndstopWrapper/PrinterProbe; the upstream
 * classes are generic (they take the module's own hw-session/probe
 * objects), so this file ports the generic forms:
 *
 *   - IProbeHwSession: the hw session duck type (start_probe_session /
 *     run_probe / pull_probed_results / end_probe_session).
 *   - GenericSampleAveraging: upstream SampleAveragingHelper.
 *   - IProbeInterface: the 'probe' object duck type consumed by
 *     ProbeCommandHelper and ProbePointsHelper.
 *   - GenericProbeCommandHelper: upstream ProbeCommandHelper with the
 *     upstream query_endstop / can_set_z_offset parameters.
 *   - runSingleProbeGeneric: upstream run_single_probe.
 *   - lookupMinimumZ / LookupZSteppers / registerProbeVirtualEndstop:
 *     upstream probe.py helpers shared by all probe modules.
 *
 * Coroutine mapping matches Probe.cpp: command bodies that need to
 * co_await are launched as reactor Tasks on a durable GcodeCommand.
 */

#include <array>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/host/Kinematics.hpp" // Coord
#include "tether/klipper/host/ManualProbe.hpp" // ProbeResult
#include "tether/klipper/host/McuEndstop.hpp" // IEndstop, TriggerStepper
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/Probe.hpp" // ProbeParams, ProbeOffsetsHelper,
                                       // ProbeParameterHelper, ProbeVirtualEndstop
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class GcodeDispatch;
class Printer;
class PrinterHoming;
class PrinterPins;
class ToolHead;
class Mcu;

// ---------------------------------------------------------------------------
// Shared lookup/error helpers (file-local copies of the Probe.cpp helpers —
// they are anonymous-namespace there and cannot be reused).
// ---------------------------------------------------------------------------

ToolHead* advLookupToolHead(Printer& printer);
GcodeDispatch* advLookupGcode(Printer& printer);
PrinterHoming* advLookupHoming(Printer& printer);
PrinterPins* advLookupPins(Printer* printer);
PrinterConfig* advLookupConfigFile(Printer& printer);

/// Durable copy of a live gcode command for reactor Tasks.
std::shared_ptr<GcodeCommand> advDurableGcmd(GcodeDispatch& gcode,
                                             GcodeCommand& gcmd);

/// Report an async command failure like processCommands does for a
/// synchronous CommandError.
void advReportAsyncCommandError(Printer& printer, GcodeDispatch& gcode,
                                const std::string& cmdName,
                                const std::string& msg);
void advReportAsyncInternalError(Printer& printer, GcodeDispatch& gcode,
                                 const std::string& cmdName,
                                 const std::string& msg);

/// Await a Task inside a fire-and-forget reactor Task with upstream-style
/// error reporting.
Task<void> advRunGuarded(Task<void> task, Printer& printer,
                         GcodeDispatch& gcode, std::string cmdName);

/// config.get_name().split()[-1] / [1] helpers.
std::string advLastWord(const std::string& section);
std::string advSecondWord(const std::string& section);

/// Upstream round(x, n) approximation (std::round based).
double advPyRound(double v, int digits);

/// Convert a Coord/ProbeResult-like position to manual_move coords.
std::vector<std::optional<double>> advToMoveCoord(const Coord& pos);
bool advCoord3Equal(const Coord& a, const Coord& b);

// ---------------------------------------------------------------------------
// Probe session duck types
// ---------------------------------------------------------------------------

/**
 * @brief Upstream hw probe session interface: the object returned by a
 * module's start_probe_session on the hw side (BLTouchProbe,
 * SmartEffectorProbe, EddyDescend/EddyTap, TapSession, ...).  Matches the
 * subset of methods SampleAveragingHelper invokes.
 */
class IProbeHwSession {
public:
    virtual ~IProbeHwSession() = default;
    /// Upstream hw_probe_session.start_probe_session(gcmd) — upstream
    /// returns the session itself.
    virtual IProbeHwSession& startProbeSession(GcodeCommand& gcmd) = 0;
    /// Upstream hw_probe_session.run_probe(gcmd) — coroutine form.
    virtual Task<void> runProbe(std::shared_ptr<GcodeCommand> gcmd) = 0;
    /// Upstream hw_probe_session.pull_probed_results().
    virtual std::vector<ProbeResult> pullProbedResults() = 0;
    /// Upstream hw_probe_session.end_probe_session() — coroutine form
    /// (BLTouch stow/verify paths await home_wait).
    virtual Task<void> endProbeSession() = 0;
};

/**
 * @brief Upstream 'probe' object surface consumed by ProbeCommandHelper,
 * ProbePointsHelper and run_single_probe.
 */
class IProbeInterface {
public:
    virtual ~IProbeInterface() = default;
    /// Upstream probe.get_probe_params(gcmd) — gcmd may be nullptr.
    virtual ProbeParams getProbeParams(const GcodeCommand* gcmd) const = 0;
    /// Upstream probe.get_offsets(gcmd) — gcmd may be nullptr.
    virtual std::array<double, 3> getOffsets(
        const GcodeCommand* gcmd) const = 0;
    /// Upstream probe.start_probe_session(gcmd) -> session object.
    virtual IProbeHwSession& startProbeSession(GcodeCommand& gcmd) = 0;
};

/**
 * @brief Upstream SampleAveragingHelper — wraps an hw session with the
 * multi-sample tolerance loop.  `startSessionCb` is upstream
 * `start_session_cb` (e.g. mcu_probe.start_probe_session); it must return
 * the IProbeHwSession to drive.
 */
class GenericSampleAveraging : public IProbeHwSession {
public:
    GenericSampleAveraging(
        Printer& printer, ProbeParameterHelper& paramHelper,
        std::function<IProbeHwSession&(GcodeCommand&)> startSessionCb);

    /// Upstream start_probe_session — returns *this.
    GenericSampleAveraging& startProbeSession(GcodeCommand& gcmd);
    Task<void> runProbe(std::shared_ptr<GcodeCommand> gcmd) override;
    std::vector<ProbeResult> pullProbedResults() override;
    Task<void> endProbeSession() override;

    /// Upstream _probe — one tolerated sample.
    Task<ProbeResult> probe(std::shared_ptr<GcodeCommand> gcmd);

private:
    void handleCommandError();
    /// Guarded end_probe_session for the gcode:command_error handler
    /// (upstream try/except -> log "Multi-probe end").
    Task<void> endProbeSessionGuarded();
    [[noreturn]] void probeStateError();

    Printer* printer_ = nullptr;
    ProbeParameterHelper* paramHelper_ = nullptr;
    std::function<IProbeHwSession&(GcodeCommand&)> startSessionCb_;
    IProbeHwSession* hwSession_ = nullptr;
    bool hwSessionActive_ = false;
    std::vector<ProbeResult> results_;
    /// Keeps the command_error-driven end_probe_session task alive.
    Task<void> endSessionTask_;
};

/**
 * @brief Upstream ProbeCommandHelper — QUERY_PROBE / PROBE /
 * PROBE_CALIBRATE / PROBE_ACCURACY / Z_OFFSET_APPLY_PROBE.  Registers
 * PROBE_CALIBRATE and Z_OFFSET_APPLY_PROBE only when canSetZOffset
 * (upstream default true; probe_eddy_current passes false).
 */
class GenericProbeCommandHelper {
public:
    GenericProbeCommandHelper(ConfigWrapper& config, IProbeInterface* probe,
                              std::function<Task<int>(double)> queryEndstop,
                              bool canSetZOffset = true);

    StatusMap getStatus(double eventtime);

    // State surfaced through get_status (upstream attribute names).
    std::string name_;
    bool lastQuery_ = false;
    Coord lastProbePosition_ = Coord{0., 0., 0.};
    double lastZResult_ = 0.;

private:
    Task<void> cmdQueryProbe(std::shared_ptr<GcodeCommand> gcmd);
    Task<void> cmdProbe(std::shared_ptr<GcodeCommand> gcmd);
    Task<void> cmdProbeCalibrate(std::shared_ptr<GcodeCommand> gcmd);
    Task<void> cmdProbeAccuracy(std::shared_ptr<GcodeCommand> gcmd);
    Task<void> cmdZOffsetApplyProbe(std::shared_ptr<GcodeCommand> gcmd);
    void probeCalibrateFinalize(const std::optional<ProbeResult>& mpresult);
    void schedule(Task<void> task) { pendingTasks_.push_back(std::move(task)); }

    Printer* printer_ = nullptr;
    IProbeInterface* probe_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    std::function<Task<int>(double)> queryEndstop_;
    bool canSetZOffset_ = true;
    std::optional<std::pair<ProbeResult, std::array<double, 3>>>
        probeCalibrateInfo_;
    std::vector<Task<void>> pendingTasks_;
};

/// Upstream run_single_probe(probe, gcmd) — coroutine form.
Task<ProbeResult> advRunSingleProbe(IProbeInterface& probe,
                                    std::shared_ptr<GcodeCommand> gcmd);

// ---------------------------------------------------------------------------
// probe.py shared helpers
// ---------------------------------------------------------------------------

/// Upstream probe.lookup_minimum_z(config).
double advLookupMinimumZ(ConfigWrapper& config);

/**
 * @brief Upstream probe.LookupZSteppers — register all z-axis steppers on
 * the probe endstop's dispatch once the MCU identifies (idempotent).
 */
class LookupZSteppers {
public:
    LookupZSteppers(ConfigWrapper& config,
                    std::function<void(TriggerStepper*)> addStepperCb);

private:
    void handleMcuIdentify();
    Printer* printer_ = nullptr;
    std::function<void(TriggerStepper*)> addStepperCb_;
};

/**
 * @brief Upstream probe.HomingViaProbeHelper — registers the 'probe' pin
 * chip whose z_virtual_endstop setup_pin returns the virtual endstop.
 * Returns the shared endstop (kept alive by the chip registration —
 * callers should also hold it if they outlive the printer).
 */
std::shared_ptr<ProbeVirtualEndstop> advRegisterVirtualEndstop(
    ConfigWrapper& config, double positionEndstop,
    std::function<Task<int>(double)> queryEndstopCb = {});

// ---------------------------------------------------------------------------
// Module registration
// ---------------------------------------------------------------------------

/**
 * Registers: bltouch, smart_effector (probe section providers),
 * load_cell (prefix), load_cell_probe, probe_eddy_current (prefix),
 * angle (prefix), hx711/hx717 (sensor factories are internal — upstream
 * has no load_config for them; they are reached via load_cell's
 * sensor_type), ldc1612 (helper class only — upstream has no
 * load_config; instantiated by probe_eddy_current).
 */
void registerAdvancedProbeModules(ModuleRegistry& registry);

/**
 * Registers the load_cell module (hx71x.py + load_cell.py port lives in
 * Hx71xLoadCell.cpp).  Called by registerAdvancedProbeModules.
 */
void registerLoadCellModules(ModuleRegistry& registry);

/**
 * Registers the probe_eddy_current prefix module (probe_eddy_current.py
 * port lives in ProbeEddyCurrent.cpp).  Called by
 * registerAdvancedProbeModules.
 */
void registerEddyCurrentModules(ModuleRegistry& registry);

/**
 * Registers the angle prefix module (angle.py port lives in
 * ProbeAngle.cpp).  Called by registerAdvancedProbeModules.
 */
void registerAngleModules(ModuleRegistry& registry);

} // namespace tether::klipper::host
