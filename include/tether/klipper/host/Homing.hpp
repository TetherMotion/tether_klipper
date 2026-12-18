#pragma once

/**
 * @file Homing.hpp
 * @brief KLIPPY-035 — host port of klippy/extras/homing.py: the
 *        `homing` object (G28), the Homing state passed to
 *        Kinematics::home, HomingMove (endstop-sampled homing/probing
 *        moves over the trsync machinery), and the multi_complete
 *        trigger aggregation used by toolhead.drip_move.
 */

#include <atomic>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/HomingMoveTarget.hpp"
#include "tether/klipper/host/McuEndstop.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/Rail.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/StatusTypes.hpp"
#include "tether/klipper/motion/MotionQueuing.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class MCUStepper;
class Printer;
class SampleAveragingHelper;
class ToolHead;

/// Upstream ENDSTOP_SAMPLE_TIME / ENDSTOP_SAMPLE_COUNT /
/// HOMING_START_DELAY constants.
inline constexpr double kHomingStartDelay = 0.001;
inline constexpr double kEndstopSampleTime = 0.000015;
inline constexpr int kEndstopSampleCount = 4;

/// Upstream StepperPosition — per-stepper homing position tracking.
struct StepperPosition {
    MCUStepper* stepper = nullptr;
    std::string endstopName;
    std::string stepperName;
    int64_t startPos = 0;
    double startCmdPos = 0.;
    std::optional<int64_t> haltPos;
    std::optional<int64_t> trigPos;

    /// Upstream note_home_end(trigger_time).
    void noteHomeEnd(double triggerTime);
    /// Upstream verify_no_probe_skew (the haltpos arg is unused
    /// upstream; kept for parity).
    void verifyNoProbeSkew();
};

/**
 * @brief Upstream multi_complete + the ReactorCompletion surface
 * (test/wait) consumed by ToolHead::dripMove via DripCompletion.
 * Completes when every input completion resolves, or early when any
 * resolves with a truthy (failure) value — matching upstream.
 */
struct EndstopTriggerWait {
    explicit EndstopTriggerWait(Reactor& reactor)
        : drip(reactor), watchersDone(reactor)
    {
    }
    motion::DripCompletion drip;
    /// Signalled once every watcher task has run to completion; the
    /// owner co_awaits this before letting the struct die so no
    /// suspended coroutine outlives its Completion cells.
    Completion<void> watchersDone;
    std::vector<Task<void>> tasks;
    std::atomic<int> pending{0};
};

/// Upstream multi_complete(printer, completions).
std::unique_ptr<EndstopTriggerWait> multiComplete(
    Printer& printer, const std::vector<Completion<bool>>& completions);

/**
 * @brief Upstream HomingMove — one homing/probing move with endstop
 * sampling through McuEndstop::homeStart/homeWait and step generation
 * paced by toolhead.dripMove.
 */
class HomingMove {
public:
    /// @p endstops are (mcu_endstop, name) pairs; entries whose
    /// endstop has no steppers are dropped (upstream filter).
    /// @p toolhead nullptr -> lookup_object('toolhead').
    /// The @p target overload accepts any IHomingMoveTarget (upstream
    /// manual_home's `toolhead` parameter is duck-typed — manual_stepper
    /// passes itself).
    HomingMove(Printer& printer,
               std::vector<std::pair<IEndstop*, std::string>> endstops,
               ToolHead* toolhead = nullptr);
    HomingMove(Printer& printer,
               std::vector<std::pair<IEndstop*, std::string>> endstops,
               IHomingMoveTarget& target);

    /// Upstream get_mcu_endstops.
    std::vector<IEndstop*> getEndstops() const;

    /**
     * Upstream homing_move(movepos, speed, probe_pos, triggered,
     * check_triggered) -> trigpos.  Throws CommandError on failure.
     */
    Task<Coord> homingMove(const Coord& movepos, double speed,
                           bool probePos = false, bool triggered = true,
                           bool checkTriggered = true);

    /// Upstream check_no_movement -> endstop name or nullopt.
    std::optional<std::string> checkNoMovement() const;

    const std::vector<StepperPosition>& stepperPositions() const
    {
        return stepperPositions_;
    }

private:
    double calcEndstopRate(IEndstop* mcuEndstop, const Coord& movepos,
                           double speed) const;
    Coord calcToolheadPos(const StepperPositions& kinSpos,
                          const std::map<std::string, int64_t>& offsets)
        const;

    Printer* printer_;
    IHomingMoveTarget* target_ = nullptr;
    /// Adapter owning the ToolHead view when constructed with ToolHead*.
    std::unique_ptr<IHomingMoveTarget> ownedTarget_;
    std::vector<std::pair<IEndstop*, std::string>> endstops_;
    std::vector<StepperPosition> stepperPositions_;
};

/**
 * @brief Upstream Homing — the per-G28 homing state object handed to
 * Kinematics::home (implements HomingState).  Also exposes the
 * trigger-position/adjustment hooks used by endstop_phase and the
 * probe module.
 */
class Homing : public HomingState {
public:
    explicit Homing(Printer& printer);

    void setAxes(std::vector<int> axes) { changedAxes_ = std::move(axes); }
    std::vector<int> getAxes() const override { return changedAxes_; }

    /// Upstream get_trigger_position(stepper_name).
    int64_t getTriggerPosition(const std::string& stepperName) const;
    /// Upstream set_stepper_adjustment.
    void setStepperAdjustment(const std::string& stepperName,
                              double adjustment);
    /// Upstream set_homed_position(pos).
    void setHomedPosition(const std::vector<std::optional<double>>& pos);

    /// Upstream home_rails(rails, forcepos, movepos).
    Task<void> homeRails(
        std::vector<GenericPrinterRail*> rails,
        const std::vector<std::optional<double>>& forcePos,
        const std::vector<std::optional<double>>& homePos) override;

    // -- Test/inspection ---------------------------------------------------
    const std::map<std::string, int64_t>& triggerMcuPos() const
    {
        return triggerMcuPos_;
    }
    const std::map<std::string, double>& adjustPos() const
    {
        return adjustPos_;
    }

private:
    Coord fillCoord(const std::vector<std::optional<double>>& coord);
    void setStartPosition(
        const std::vector<std::optional<double>>& forcePos);
    Coord retractMove(const HomingInfo& homingInfo,
                      const std::vector<std::optional<double>>& forcePos,
                      const std::vector<std::optional<double>>& movepos);
    Task<void> doHomeRails(
        std::vector<GenericPrinterRail*> rails,
        const std::vector<std::optional<double>>& forcePos,
        const std::vector<std::optional<double>>& movepos);
    /// Upstream _do_home_z_via_probe (KLIPPY-036): G28 homing through a
    /// probe:z_virtual_endstop endstop.
    Task<void> doHomeZViaProbe(
        std::vector<GenericPrinterRail*> rails,
        const std::vector<std::optional<double>>& forcePos,
        const std::vector<std::optional<double>>& movepos);
    /// Upstream _create_probe_gcmd / _probing_home.
    std::shared_ptr<GcodeCommand> createProbeGcmd(int attemptNum,
                                                double probeSpeed);
    Task<void> probingHome(SampleAveragingHelper& probeSession,
                           int attemptNum, double probeSpeed);

    Printer* printer_;
    ToolHead* toolhead_ = nullptr;
    std::vector<int> changedAxes_;
    std::map<std::string, int64_t> triggerMcuPos_;
    std::map<std::string, double> adjustPos_;
};

/**
 * @brief Upstream PrinterHoming — registers G28 and provides
 * manual_home/probing_move for the probe module (KLIPPY-036).
 */
class PrinterHoming : public PrinterObject {
public:
    explicit PrinterHoming(Printer* printer);

    /// Upstream cmd_G28 — async so the gcode stream waits for homing
    /// to finish, matching upstream's blocking handler.
    Task<void> cmdG28(GcodeCommand& gcmd);

    /// Upstream manual_home — coroutine form.
    Task<Coord> manualHome(
        ToolHead& toolhead,
        std::vector<std::pair<IEndstop*, std::string>> endstops,
        const Coord& pos, double speed, bool probePos, bool triggered,
        bool checkTriggered);
    /// Upstream manual_home with a non-ToolHead driver (manual_stepper).
    Task<Coord> manualHome(
        IHomingMoveTarget& target,
        std::vector<std::pair<IEndstop*, std::string>> endstops,
        const Coord& pos, double speed, bool probePos, bool triggered,
        bool checkTriggered);

    /// Upstream probing_move — coroutine form.
    Task<Coord> probingMove(IEndstop& mcuProbe, const Coord& pos,
                            double speed, bool checkMovement = true);

    /// Upstream check_probe_first_home.
    static bool checkProbeFirstHome(GcodeCommand& gcmd);

    /// Whether a homing task is currently running (test hook).
    bool homingBusy() const { return !homeTask_.done(); }

    /**
     * Completion for the most recent G28 invocation, replaced on every
     * cmdG28.  The async G28 handler awaits it before returning;
     * modules chaining off G28 (safe_z_home) may also snapshot it to
     * sequence post-homing steps.
     */
    std::shared_ptr<Completion<void>> homeDone() const
    {
        return homeDone_;
    }

private:
    /// The async body of cmd_G28. Upstream cmd_G28 blocks the gcode
    /// coroutine until homing completes; the port registers G28 as an
    /// async command and awaits @p done here, giving the stream the
    /// same ordering (subsequent lines cannot interleave with the
    /// force-position homing moves).
    /// @p done is completed on every exit path (RAII inside).
    Task<void> runHome(std::vector<int> axes,
                       std::shared_ptr<Completion<void>> done);
    /// Shared body of both manualHome overloads.
    Task<Coord> manualHomeTarget(
        IHomingMoveTarget& target,
        std::vector<std::pair<IEndstop*, std::string>> endstops,
        const Coord& pos, double speed, bool probePos, bool triggered,
        bool checkTriggered);
    void reportCommandError(const std::string& msg);

    Printer* printer_;
    Task<void> homeTask_;
    std::shared_ptr<Completion<void>> homeDone_;
};

/// Upstream homing.load_config — registers the `homing` module.
void registerHomingModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
