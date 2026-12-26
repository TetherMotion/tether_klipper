#ifndef TETHER_KLIPPER_HOST_TOOLHEAD_HPP
#define TETHER_KLIPPER_HOST_TOOLHEAD_HPP

// ToolHead — port of upstream klippy/toolhead.py ToolHead (pinned Klipper
// commit).  Move lookahead, trapezoid queue feeding, print-time tracking,
// and kinematics binding.  KLIPPY-032 completes pause/priming/stall
// handling and the G-code command helper.

#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <vector>

#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/motion/LookAheadQueue.hpp"
#include "tether/klipper/motion/Move.hpp"
#include "tether/klipper/motion/TrapQ.hpp"
#include "tether/motion_planner/PathAdapter.hpp"

namespace tether::klipper::motion {
class MotionQueuing;
class DripCompletion;
class IMotionBackend;
enum class MotionArcPlane : int;
struct MotionNurbsCurveData;
}

namespace tether::klipper::host {

class ConfigWrapper;
class Mcu;

/// Extra-axis (extruder) move handler — upstream toolhead.extra_axes
/// entries (klippy/kinematics/extruder.py).  KLIPPY-033 implements.
class ExtraAxisHandler {
public:
    virtual ~ExtraAxisHandler() = default;
    /// Upstream get_name.
    virtual std::string getName() const = 0;
    /// Upstream process_move(print_time, move, axis).
    virtual void processMove(double printTime, motion::Move& move,
                             size_t axisIndex) = 0;
    /// Upstream check_move(move, axis).
    virtual void checkMove(motion::Move& move, size_t axisIndex) = 0;
    /// Upstream calc_junction(prev_move, move, axis) -> max v2.
    virtual double calcJunction(const motion::Move& prevMove,
                                const motion::Move& move,
                                size_t axisIndex) const = 0;
    /// Extra-axis status when the handler provides one (named
    /// getAxisStatus so it does not collide with PrinterObject::getStatus
    /// on objects like PrinterExtruder that implement both interfaces).
    virtual StatusValue getAxisStatus(double eventtime) = 0;
    /// Upstream get_axis_gcode_id — single uppercase letter used to map
    /// g-code axes onto extra-axis slots (KLIPPY-034 gcode_move).
    virtual std::string getAxisGcodeId() const = 0;
};

/// Upstream kinematics.extruder.DummyExtruder — placeholder extra axis
/// installed when the printer has no extruder.  Any extrusion attempt
/// fails via move_error, matching upstream.
class DummyExtruder final : public ExtraAxisHandler {
public:
    explicit DummyExtruder(Printer* printer) : printer_(printer) {}
    std::string getName() const override { return ""; }
    /// Unreachable: check_move rejects every extruding move first
    /// (upstream DummyExtruder has no process_move at all).
    void processMove(double, motion::Move&, size_t) override {}
    void checkMove(motion::Move& move, size_t) override
    {
        move.moveError("Extrude when no extruder present");
    }
    double calcJunction(const motion::Move&, const motion::Move& move,
                        size_t) const override
    {
        return move.maxCruiseV2;
    }
    StatusValue getAxisStatus(double) override { return statusNull(); }
    std::string getAxisGcodeId() const override { return "E"; }

private:
    Printer* printer_ = nullptr;
};

/// Upstream toolhead.py buffer-time constants.
inline constexpr double kBufferTimeHigh = 1.0;
inline constexpr double kBufferTimeStart = 0.250;
/// Upstream PRIMING_CMD_TIME.
inline constexpr double kPrimingCmdTime = 0.100;

class ToolHead : public PrinterObject, public MoveTransform {
public:
    /**
     * @param executorOverride  Programmatic motion-backend selection
     *        ("trapq" | "tether"); overrides the [printer]
     *        motion_executor config key. Empty = config/default.
     */
    explicit ToolHead(ConfigWrapper& config,
                      std::optional<std::string> executorOverride =
                          std::nullopt);
    ~ToolHead() override;

    // -- Identity / status ----------------------------------------------------
    const std::string& name() const { return name_; }
    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;
    /// Upstream stats(eventtime) — statistics-module callback.
    std::pair<bool, std::string> stats(double eventtime) override;

    // -- Limits -----------------------------------------------------------------
    /// Upstream get_max_velocity -> (max_velocity, max_accel).
    std::pair<double, double> getMaxVelocity() const
    {
        return {maxVelocity_, maxAccel_};
    }
    /// Upstream set_max_velocities.
    std::tuple<double, double, double, double> setMaxVelocities(
        std::optional<double> maxVelocity, std::optional<double> maxAccel,
        std::optional<double> squareCornerVelocity,
        std::optional<double> minCruiseRatio);
    double junctionDeviation() const { return junctionDeviation_; }
    double mcrPseudoAccel() const { return mcrPseudoAccel_; }
    double minCruiseRatio() const { return minCruiseRatio_; }
    double squareCornerVelocity() const { return squareCornerVelocity_; }

    // -- Kinematics / trapq -------------------------------------------------------
    Kinematics* getKinematics() const { return kin_.get(); }
    motion::TrapQ* getTrapq() const { return trapq_; }
    motion::MotionQueuing* motionQueuing() const { return motionQueuing_; }
    /// Active motion backend, or nullptr on the legacy TrapQ path.
    /// Exposed for backend-specific motion-queue integration and tests.
    motion::IMotionBackend* motionBackend() const { return backend_.get(); }
    Mcu* mcu() const { return mcu_; }

    // -- Position -----------------------------------------------------------------
    /// Upstream get_position.
    Coord getPosition() const { return commandedPos_; }
    /// Upstream set_position(newpos, homing_axes="").
    void setPosition(const Coord& newPos,
                     const std::string& homingAxes = "");
    /// Upstream limit_next_junction_speed.
    void limitNextJunctionSpeed(double speed);
    /// Upstream register_lookahead_callback.
    void registerLookaheadCallback(std::function<void(double)> callback);

    // -- Movement ------------------------------------------------------------------
    /// Upstream move(newpos, speed).
    void move(const Coord& newPos, double speed);
    /**
     * @brief Native circular/helical arc extension for backends with
     *        geometric arc support.
     *
     * Validation mirrors the upstream segmented G2/G3 path by checking
     * dense invisible chord proxies, but the queued backend primitive is
     * the continuous circular arc itself. @p center is absolute; only the
     * selected plane coordinates are geometrically relevant.
     */
    void moveArc(const Coord& newPos, const Coord& center,
                 motion::MotionArcPlane plane, bool clockwise,
                 double speed);
    /**
     * @brief Kernel-native transformed geometry extension.
     *
     * Validates dense motion proxies for kinematic/endstop/extrusion
     * constraints, then queues the full-dimensional curve itself in the
     * Tether executor. Unlike upstream move-transform rasterization, the
     * executor plans against the actual curved XYZE geometry.
     */
    void moveNurbs(const motion::MotionNurbsCurveData& curve,
                   double speed);
    /// Upstream manual_move(coord, speed) — null entries keep current pos.
    void manualMove(const std::vector<std::optional<double>>& coord,
                    double speed);
    /// Upstream dwell(delay).
    void dwell(double delay);
    /// Upstream flush_step_generation.
    void flushStepGeneration();
    /**
     * @brief Coroutine form of flush_step_generation: identical
     *        lookahead flush, but co_awaits motion_queuing.flush_all_steps
     *        so callers that must observe generated steps (e.g. force_move
     *        before wiping/restoring a stepper trapq) get upstream's
     *        blocking reactor.pause semantics instead of a deferred
     *        fire-and-forget flush.
     */
    Task<void> flushStepGenerationTask();
    /// Upstream wait_moves (coroutine form).
    Task<void> waitMovesTask();
    /// PrinterObject hook — fire-and-forget start of waitMovesTask
    /// (upstream callers co_await wait_moves; request_restart does not).
    void waitMoves() override { waitTask_ = waitMovesTask(); }
    /// Upstream get_last_move_time.
    double getLastMoveTime();
    /// Current print time (internal; tests).
    double printTime() const { return printTime_; }
    // -- Test/inspection accessors (upstream attribute names) ------------------
    /// "" (main) / "NeedPrime" / "Priming".
    const std::string& specialQueuingState() const
    {
        return specialQueuingState_;
    }
    double needCheckPause() const { return needCheckPause_; }
    int printStall() const { return printStall_; }
    /// True while the _check_pause coroutine is suspended waiting for
    /// the motion buffer to drain.
    bool checkPauseActive() const { return checkPauseActive_; }
    /// Upstream check_busy(eventtime) -> (print_time, est_print_time,
    /// lookahead_empty); consumed by idle_timeout.
    std::tuple<double, double, bool> checkBusy(double eventtime);
    /// Upstream _check_pause entry point — also invoked internally by
    /// move()/dwell().  Runs the priming-state check synchronously and
    /// spawns the pause-wait coroutine when the motion buffer is deep.
    void checkPause();

    // -- Extra axes (upstream set_extruder/add_extra_axis/...) -----------------
    /// Non-owning view of upstream toolhead.extra_axes (axis index = pos+3).
    const std::vector<ExtraAxisHandler*>& extraAxes() const
    {
        return extraAxes_;
    }
    /// Upstream set_extruder(extruder, extrude_pos).
    void setExtruder(ExtraAxisHandler* extruder, double extrudePos);
    /// Upstream get_extruder.
    ExtraAxisHandler* getExtruder() const
    {
        return activeExtruderIndex_ < extraAxes_.size()
                   ? extraAxes_[activeExtruderIndex_]
                   : nullptr;
    }
    /// Extra-axis index of the active extruder — the receiver of
    /// commanded E motion. Multi-extrusion (#71): extruders occupy
    /// stable registration-order slots; activation selects the deposit
    /// target without disturbing any slot's position.
    size_t activeExtruderIndex() const { return activeExtruderIndex_; }
    /// Position-vector axis index receiving E motion (3 + active index).
    size_t activeExtruderAxisIndex() const
    {
        return 3 + activeExtruderIndex_;
    }
    /// Upstream add_extra_axis(ea, axis_pos).
    void addExtraAxis(ExtraAxisHandler* ea, double axisPos);
    /// Upstream remove_extra_axis(ea).
    void removeExtraAxis(ExtraAxisHandler* ea);
    /// Upstream get_extra_axes -> [None,None,None] + extra_axes.
    std::vector<ExtraAxisHandler*> getExtraAxes() const;

    // -- Homing "drip move" handling --------------------------------------------
    /**
     * Upstream drip_move(newpos, speed, drip_completion): queue a move in
     * "drip" mode for homing/probing.  @p newPos uses only its first three
     * entries; extra axes keep their commanded positions.  The returned
     * task completes after motion_queuing.drip_update_time finishes (or
     * @p completion signals early).
     */
    Task<void> dripMove(const Coord& newPos, double speed,
                        motion::DripCompletion& completion);

private:
    /// Build the MoveContext snapshot for a Move.
    motion::MoveContext moveContext() const;
    void processLookahead(bool lazy = false);
    void flushLookahead(bool isRunout = false);
    void handleStepFlush(double flushTime, double stepGenTime);
    void calcPrintTime();
    void advanceMoveTime(double nextPrintTime)
    {
        printTime_ = std::max(printTime_, nextPrintTime);
    }
    void calcJunctionDeviation();

    /// Upstream _check_pause coroutine body (pause-wait loop).
    Task<void> checkPauseTask();
    /// Upstream _check_priming_state.
    void checkPrimingState(double eventtime);
    /// Upstream _priming_handler (reactor timer callback).
    double primingHandler(double eventtime);
    /// One reactor-cycle yield (upstream reactor.pause(reactor.NOW)).
    Task<void> yieldOnce();
    /// Upstream _build_extra_axes_status.
    void buildExtraAxesStatus();
    /// Upstream _drip_load_trapq -> (start_time, end_time).
    std::pair<double, double>
    dripLoadTrapq(std::unique_ptr<motion::Move> submitMove);

    /// Select + construct the motion backend (TrapQ default, or the
    /// Tether motion kernel when configured/requested).
    void initMotionBackend(ConfigWrapper& config,
                           const std::optional<std::string>&
                               executorOverride);
    /// Advance print_time / MCU-activity bookkeeping after backend
    /// motion was emitted (TetherKernel path).
    void syncBackendMotion();
    /// LookAheadQueue::isEmpty equivalent for the active backend.
    bool lookaheadEmpty() const;

    Printer* printer_ = nullptr;
    std::string name_ = "toolhead";
    Mcu* mcu_ = nullptr;
    motion::MotionQueuing* motionQueuing_ = nullptr;
    std::unique_ptr<Kinematics> kin_;
    std::unique_ptr<motion::LookAheadQueue> lookahead_;
    motion::TrapQ* trapq_ = nullptr;
    /// Active motion backend; nullptr = upstream TrapQ path.
    std::unique_ptr<motion::IMotionBackend> backend_;

    Coord commandedPos_ = Coord(4, 0.);
    double printTime_ = 0.;
    std::string specialQueuingState_ = "NeedPrime";
    double needCheckPause_ = -1.;
    bool canPause_ = true;

    double maxVelocity_ = 0., maxAccel_ = 0.;
    double maxZVelocity_ = 0., maxZAccel_ = 0.;
    double maxJerk_ = 0., maxZJerk_ = 0., maxSnap_ = 0.;
    MotionPlanner::CornerVelocityMode pathCornerMode_ =
        MotionPlanner::CornerVelocityMode::ExactStop;
    double pathBlendTolerance_ = 0.;
    bool pathBlendToleranceAuto_ = true;
    double minCruiseRatio_ = 0.5, squareCornerVelocity_ = 5.;
    double junctionDeviation_ = 0., mcrPseudoAccel_ = 0.;
    double checkStallTime_ = 0.;
    int printStall_ = 0;

    size_t flushCallbackId_ = 0;
    Task<void> pendingFlush_;
    Task<void> waitTask_;
    TimerHandle primingTimer_;
    Task<void> checkPauseTask_;
    bool checkPauseActive_ = false;
    /// Non-owning upstream extra_axes (index 0 is the extruder slot).
    std::vector<ExtraAxisHandler*> extraAxes_;
    /// Multi-extrusion (#71): index into extraAxes_ of the active
    /// extruder. Slot assignment is stable per registration — switching
    /// never reorders the vector, so every extruder's position slot is
    /// permanent.
    size_t activeExtruderIndex_ = 0;
    /// Owns the slot-0 DummyExtruder until set_extruder replaces it.
    std::unique_ptr<DummyExtruder> dummyExtruder_;
    /// Upstream extra_axes_status: extra-axis name -> commanded index.
    StatusMap extraAxesStatus_;
};

/**
 * @brief Upstream toolhead.add_printer_objects(config): phase-1 provider
 * that loads [printer] and registers the 'toolhead' object.
 * @param executorOverride  Programmatic motion-backend selection
 *        forwarded to the ToolHead ctor (HostInstance::Options).
 */
void addPrinterObjectsToolhead(
    ConfigWrapper& config,
    std::optional<std::string> executorOverride = std::nullopt);

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_TOOLHEAD_HPP
