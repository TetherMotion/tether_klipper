#pragma once

/**
 * @file ManualProbe.hpp
 * @brief KLIPPY-036 — host port of klippy/extras/manual_probe.py: the
 *        `manual_probe` default module (MANUAL_PROBE + Z endstop
 *        calibration commands), the interactive ManualProbeHelper
 *        (TESTZ/ACCEPT/ABORT/TESTZ state machine), AutoProbeHelper for
 *        MANUAL_METHOD != "manual", ProbeResult/create_probe_result,
 *        lookup_z_endstop_config and verify_no_manual_probe.
 *
 * Unlike probe.py there are no coroutines here: every manual-probe move
 * is a queued toolhead.manual_move and the interactive commands are
 * plain gcode handlers.  Helpers that must outlive the registering
 * gcode command are held by shared_ptr captured in the command lambdas
 * (released when finalize() unregisters them).
 */

#include <array>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/host/Kinematics.hpp" // Coord
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/ReactorTask.hpp" // Task
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class GcodeDispatch;
class Printer;
class ToolHead;

/**
 * @brief Upstream ProbeResult namedtuple: bed_x/bed_y/bed_z estimate the
 * toolhead position at which the nozzle contacts the bed; test_x/test_y/
 * test_z is where the probe test was performed.  All frame coords.
 */
struct ProbeResult {
    double bedX = 0., bedY = 0., bedZ = 0.;
    double testX = 0., testY = 0., testZ = 0.;
};

/// Upstream create_probe_result(test_pos, offsets=(0,0,0)).
ProbeResult createProbeResult(
    const Coord& testPos, const std::array<double, 3>& offsets = {0., 0., 0.});

/// Upstream lookup_z_endstop_config — the [stepper_z] or [carriage *]
/// section whose axis is 'z', if any.
std::optional<ConfigWrapper> lookupZEndstopConfig(ConfigWrapper& config);

/// Upstream verify_no_manual_probe: throws CommandError when a manual
/// probe session is already active (ACCEPT command registered).
void verifyNoManualProbe(Printer& printer);

/// Finalize callback shared by ManualProbeHelper consumers
/// (upstream finalize_callback(mpresult); mpresult may be None).
using ManualProbeFinalize =
    std::function<void(const std::optional<ProbeResult>& mpresult)>;

/// Upstream manual_probe.register_manual_method callback: invoked with
/// the original gcmd, returns the probe result (or disengaged for None).
using ManualProbeMethod =
    std::function<std::optional<ProbeResult>(GcodeCommand& gcmd)>;

/// Coroutine variant of ManualProbeMethod (upstream methods that yield —
/// e.g. probe_eddy_current's "tap" — are driven to completion before the
/// ACCEPT script runs, matching klippy's serialized command processing).
using ManualProbeMethodTask =
    std::function<Task<std::optional<ProbeResult>>(GcodeCommand& gcmd)>;

/**
 * @brief Upstream ManualProbe — the 'manual_probe' printer object
 * (always loaded as a default module by toolhead.add_printer_objects).
 */
class ManualProbe : public PrinterObject {
public:
    explicit ManualProbe(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

    /// Upstream register_manual_method / get_manual_method.
    void registerManualMethod(const std::string& key,
                              ManualProbeMethod callback);
    ManualProbeMethod getManualMethod(const std::string& key);
    /// Coroutine variant (see ManualProbeMethodTask).
    void registerManualMethodTask(const std::string& key,
                                  ManualProbeMethodTask callback);
    ManualProbeMethodTask getManualMethodTask(const std::string& key);
    /// Keep-alive storage for coroutine manual-method drivers and other
    /// fire-and-forget work spawned on this printer-lifetime object.
    void addPendingTask(Task<void> task) {
        pendingTasks_.push_back(std::move(task));
    }

    /// Upstream manual_probe_finalize.
    void manualProbeFinalize(const std::optional<ProbeResult>& mpresult);
    /// Upstream reset_status.
    void resetStatus();
    /// Upstream status dict mutation used by ManualProbeHelper
    /// (self.manual_probe.status = {...}).
    void setStatus(bool isActive, std::optional<double> zPosition,
                   std::optional<double> zLower,
                   std::optional<double> zUpper);

private:
    void cmdZOffsetApplyEndstop(GcodeCommand& gcmd);
    void cmdZOffsetApplyDeltaEndstops(GcodeCommand& gcmd);
    void zEndstopFinalize(const std::optional<ProbeResult>& mpresult);

    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    class GCodeMove* gcodeMove_ = nullptr;
    std::map<std::string, ManualProbeMethod> manualMethods_;
    std::map<std::string, ManualProbeMethodTask> manualMethodTasks_;
    /// Owns suspended coroutine work spawned by async manual methods.
    std::vector<Task<void>> pendingTasks_;
    std::optional<double> zPositionEndstop_;
    std::optional<std::string> zEndstopConfigName_;
    std::optional<double> aPositionEndstop_;
    std::optional<double> bPositionEndstop_;
    std::optional<double> cPositionEndstop_;
    bool statusActive_ = false;
    std::optional<double> statusZ_, statusZLower_, statusZUpper_;
};

/**
 * @brief Upstream AutoProbeHelper — NEXT/ACCEPT driven probe used when
 * MANUAL_METHOD selects a registered manual method.  The reactor
 * callback is one-shot (upstream reactor.register_callback).
 */
class AutoProbeHelper {
public:
    AutoProbeHelper(Printer& printer, ManualProbeMethod probeCallback,
                    std::shared_ptr<GcodeCommand> gcmd,
                    ManualProbeFinalize finalizeCallback,
                    ManualProbeMethodTask taskCallback = {});
    /// Registers NEXT/ACCEPT with lambdas capturing @p self so the
    /// helper outlives the one-shot reactor callback (upstream keeps it
    /// alive via bound methods in the command registry).
    void start(const std::shared_ptr<AutoProbeHelper>& self);

    /// Upstream callback(eventtime) — runs NEXT then ACCEPT scripts.
    void callback();

private:
    void cmdNext(GcodeCommand& gcmd);
    void cmdAccept(GcodeCommand& gcmd);
    /// Drives an async (ManualProbeMethodTask) probe to completion, then
    /// dispatches the ACCEPT script (upstream NEXT+ACCEPT ordering is
    /// preserved because klippy serializes coroutine commands).
    Task<void> driveProbe(std::shared_ptr<AutoProbeHelper> self);

    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    ManualProbeMethod probeCallback_;
    ManualProbeMethodTask taskCallback_;
    std::weak_ptr<AutoProbeHelper> selfWeak_;
    std::shared_ptr<GcodeCommand> gcmd_;
    std::optional<ProbeResult> pos_;
    ManualProbeFinalize finalizeCallback_;
    /// Set once cmdNext takes the async path; ACCEPT is deferred to
    /// driveProbe so it runs after the probe coroutine completes.
    bool asyncProbe_ = false;
    Task<std::optional<ProbeResult>> probeTask_;
};

/**
 * @brief Upstream ManualProbeHelper — interactive TESTZ probing
 * session.  Created via create() which returns a shared_ptr captured
 * by the registered command lambdas; the object is released when
 * finalize() unregisters ACCEPT/NEXT/ABORT/TESTZ (or when the
 * AutoProbeHelper path finishes).
 */
class ManualProbeHelper {
public:
    /**
     * Upstream ManualProbeHelper(printer, gcmd, finalize_callback).
     * @p gcmd must be a durable (heap/shared) command — its params are
     * read for SPEED/MANUAL_METHOD and (auto path) reused by
     * AutoProbeHelper.
     */
    static std::shared_ptr<ManualProbeHelper> create(
        Printer& printer, std::shared_ptr<GcodeCommand> gcmd,
        ManualProbeFinalize finalizeCallback);

private:
    ManualProbeHelper(Printer& printer,
                      std::shared_ptr<GcodeCommand> gcmd,
                      ManualProbeFinalize finalizeCallback);
    /// Upstream __init__ tail: method dispatch (manual vs auto).
    /// @p self is the owning shared_ptr used for command lambdas.
    void start(const std::shared_ptr<ManualProbeHelper>& self);
    void registerManualCommands(const std::shared_ptr<ManualProbeHelper>& self);

    /// Upstream get_kinematics_pos (cached on toolhead position).
    Coord getKinematicsPos();
    /// Upstream move_z.
    void moveZ(double zPos);
    /// Upstream report_z_status.
    void reportZStatus(bool warnNoChange = false,
                       std::optional<double> prevPos = std::nullopt);

    void cmdAccept(GcodeCommand& gcmd);
    void cmdAbort(GcodeCommand& gcmd);
    void cmdTestZ(GcodeCommand& gcmd);
    /// Upstream finalize(success).
    void finalize(bool success);

    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    ToolHead* toolhead_ = nullptr;
    ManualProbe* manualProbe_ = nullptr;
    ManualProbeFinalize finalizeCallback_;
    std::shared_ptr<GcodeCommand> gcmd_;
    double speed_ = 5.;
    std::string method_;
    std::vector<double> pastPositions_; // sorted (bisect)
    std::optional<Coord> lastToolheadPos_;
    std::optional<Coord> lastKinematicsPos_;
    Coord startPosition_;
};

/// Upstream manual_probe.load_config — registers the `manual_probe`
/// module (Singleton; loaded unconditionally by toolhead's default
/// module list).
void registerManualProbeModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
