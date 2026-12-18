#ifndef TETHER_KLIPPER_MOTION_MOTIONQUEUING_HPP
#define TETHER_KLIPPER_MOTION_MOTIONQUEUING_HPP

// Low-level motion queuing and flushing — port of upstream
// klippy/extras/motion_queuing.py (pinned Klipper commit).
//
// Owns the StepperSyncMgr, tracks trapqs/emitters, runs the background
// flush timer, and implements the homing/probing "drip" flush mode.

#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/motion/StepperSync.hpp"

namespace tether::klipper::host {
class Printer;
class Mcu;
class McuSerial;
} // namespace tether::klipper::host

namespace tether::klipper::motion {

class TrapQ;

/// Exact constants from upstream motion_queuing.py.
inline constexpr double kBgflushLowTime = 0.200;
inline constexpr double kBgflushHighTime = 0.400;
inline constexpr double kBgflushSgLowTime = 0.450;
inline constexpr double kBgflushSgHighTime = 0.700;
inline constexpr double kBgflushExtraTime = 0.250;
inline constexpr double kMoveHistoryExpire = 30.;
inline constexpr double kMinKinTime = 0.100;
inline constexpr double kStepcompressFlushTime = 0.050;
inline constexpr double kSdsCheckTime = 0.001;
inline constexpr double kDripSegmentTime = 0.050;
inline constexpr double kDripTime = 0.100;

/// Completion signal for drip_update_time (upstream threading.Event).
class DripCompletion {
public:
    explicit DripCompletion(host::Reactor& reactor) : reactor_(reactor) {}

    /// Signal completion (upstream Event.set). Thread-safe.
    void complete();
    /// Upstream Event.test — true once complete() has been called.
    bool test() const { return flag_.load(); }

    /**
     * Upstream Event.wait(timeout): resume when complete() is called or
     * the reactor monotonic clock reaches @p wakeTime, whichever first.
     * Returns true if completed, false on timeout.
     */
    host::Task<bool> wait(double wakeTime);

private:
    host::Reactor& reactor_;
    std::atomic<bool> flag_{false};
    std::mutex mutex_;
    std::shared_ptr<host::Completion<bool>> currentWaiter_;
};

class MotionQueuing : public host::PrinterObject {
public:
    /// Upstream load_config: binds to the printer's reactor, primary MCU,
    /// and klippy:shutdown event.
    explicit MotionQueuing(host::Printer& printer);
    ~MotionQueuing();
    MotionQueuing(const MotionQueuing&) = delete;
    MotionQueuing& operator=(const MotionQueuing&) = delete;

    // -- C trapq tracking ----------------------------------------------------
    TrapQ* allocateTrapq();
    void wipeTrapq(TrapQ* trapq);

    // -- C steppersync tracking ----------------------------------------------
    SyncEmitter* allocateSyncEmitter(host::Mcu& mcu,
                                     const std::string& name,
                                     bool allocStepcompress = true);
    /// @p serial may be nullptr to set up move-queue tracking without a
    /// batch sink (unit tests); production passes the MCU's McuSerial.
    void setupMcuMovequeue(host::Mcu& mcu, host::McuSerial* serial,
                           int moveCount);

    // -- MCU clock calibration (upstream stats) -------------------------------
    /// Calibrate all steppersync clocks and update history expiration.
    /// Upstream returns (False, "").
    std::pair<bool, std::string> stats(double eventtime);

    // -- Flush notification callbacks ----------------------------------------
    using FlushCallback = std::function<void(double flushTime,
                                              double stepGenTime)>;
    /// Returns a handle for unregisterFlushCallback (std::function has no
    /// portable equality, so registration is id-based).
    size_t registerFlushCallback(FlushCallback cb, bool canAddTrapq = false);
    void unregisterFlushCallback(size_t id);

    // -- Kinematic step generation scan window -------------------------------
    double getKinFlushDelay() const { return kinFlushDelay_; }
    void checkStepGenerationScanWindows();

    // -- Flush tracking --------------------------------------------------------
    /// Upstream flush_all_steps (coroutine: awaits flush catch-up first).
    host::Task<void> flushAllSteps();
    /**
     * Synchronously generate steps for everything up to
     * needStepGenTime_ — the body of upstream's synchronous
     * flush_all_steps, minus the estPrintTime catch-up wait (upstream
     * blocks in reactor.pause; the serial req_clock gate already
     * bounds how far ahead generated steps may transmit).  The
     * coroutine form suspends in awaitFlushTime, so callers that must
     * observe completed step generation before mutating the trapq
     * (ToolHead::setPosition -> trapq.set_position) use this:
     * upstream's ordering guarantee is that lookahead-flushed moves
     * are stepped while still in trapq.moves — moves dumped to
     * history early are invisible to itersolve_generate_steps and
     * silently lose their steps.
     */
    void flushAllStepsSync();
    /// Upstream calc_step_gen_restart.
    double calcStepGenRestart(double estPrintTime) const;

    /// Upstream note_mcu_movequeue_activity.
    void noteMcuMovequeueActivity(double mqTime, bool isStepGen = true);

    // -- "Drip" timing (homing/probing) ---------------------------------------
    /**
     * Upstream drip_update_time: flush move-queue segments in DRIP_TIME
     * slices until @p dripCompletion signals or @p endTime is reached.
     */
    host::Task<void> dripUpdateTime(double startTime, double endTime,
                                    DripCompletion& dripCompletion);
    /// Upstream check_drip_timing — earliest active drip start, if any.
    std::optional<double> checkDripTiming() const;

    // Test/inspection accessors.
    StepperSyncMgr& steppersyncmgr() { return mgr_; }
    const std::vector<TrapQ*>& trapqs() const { return trapqs_; }
    double lastFlushTime() const { return lastFlushTime_; }
    double lastStepGenTime() const { return lastStepGenTime_; }
    double needFlushTime() const { return needFlushTime_; }
    double needStepGenTime() const { return needStepGenTime_; }
    void setClearHistoryTime(double t) { clearHistoryTime_ = t; }
    double clearHistoryTime() const { return clearHistoryTime_; }
    bool canPause() const { return canPause_; }

private:
    host::Task<void> awaitFlushTime(double wantFlushTime);
    void advanceFlushTime(double wantFlushTime,
                          double wantStepGenTime = 0.);
    double flushHandler(double eventtime);
    double flushHandlerDebug(double eventtime);

    host::Reactor& reactor_;
    host::Printer& printer_;
    host::Mcu* primaryMcu_ = nullptr;
    bool canPause_ = true;

    StepperSyncMgr mgr_;
    std::vector<std::pair<host::Mcu*, StepperSync*>> steppersyncs_;
    std::vector<SyncEmitter*> syncemitters_;
    std::unordered_map<SyncEmitter*, std::string> syncemitterToName_;
    std::vector<TrapQ*> trapqs_;
    std::vector<std::unique_ptr<TrapQ>> ownedTrapqs_;

    double clearHistoryTime_ = 0.;
    std::vector<std::pair<size_t, FlushCallback>> flushCallbacks_;
    size_t nextFlushCallbackId_ = 1;
    double kinFlushDelay_ = kSdsCheckTime;

    host::TimerHandle flushTimer_;
    bool doKickFlushTimer_ = true;
    double lastFlushTime_ = 0., lastStepGenTime_ = 0.;
    double needFlushTime_ = 0., needStepGenTime_ = 0.;

    std::vector<double> dripStartTimes_;
};

} // namespace tether::klipper::motion

#endif // TETHER_KLIPPER_MOTION_MOTIONQUEUING_HPP
