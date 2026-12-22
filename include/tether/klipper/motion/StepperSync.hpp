#ifndef TETHER_KLIPPER_MOTION_STEPPERSYNC_HPP
#define TETHER_KLIPPER_MOTION_STEPPERSYNC_HPP

// Stepper step transmit synchronization — port of upstream
// klippy/chelper/steppersync.c (pinned Klipper commit).
//
// Each SyncEmitter generates steps on a background thread (itersolve +
// stepcompress) into its own message queue.  StepperSync merges the
// per-emitter queues ordered by req_clock, tracking mcu move-queue slot
// availability with a binary heap, and emits ordered batches through a
// sink (the serialqueue send_batch equivalent).

#include <cstdint>
#include <deque>
#include <functional>
#include <list>
#include <memory>
#include <string>
#include <vector>

#include "tether/klipper/host/McuClockSync.hpp"
#include "tether/klipper/motion/IterSolve.hpp"
#include "tether/klipper/motion/StepCompress.hpp"

namespace tether::klipper::motion {

class TrapQ;

/// Receives an ordered batch of MCU messages produced by
/// StepperSync::flush (upstream serialqueue_send_batch).
using StepBatchSink =
    std::function<void(std::deque<QueuedStepMessage>&&)>;

/// Alternative step-time source for SyncEmitter::generateSteps.
///
/// When installed via SyncEmitter::setStepSource, it replaces
/// itersolveGenerateSteps (the TrapQ path). Used by the Tether
/// motion-kernel backend, which feeds planned MotionPlan windows
/// through itersolveGenStepsRange instead of trapezoid moves.
class IStepSource {
public:
    virtual ~IStepSource() = default;

    /// Generate steps up to genStepsTime (absolute print time).
    /// Mirrors itersolveGenerateSteps semantics, including updating
    /// StepperKinematics::lastFlushTime/lastMoveTime/commandedPos.
    /// Returns 0 or kStepcompressErrorRet propagated from stepcompress.
    virtual int32_t generateSteps(StepperKinematics& sk,
                                  StepCompress& sc,
                                  double genStepsTime) = 0;

    /**
     * @brief Return the print-time of the next likely stepper activity
     * within the flush window, or 0 (upstream itersolve_check_active
     * semantics; drives stepper-enable callbacks).
     */
    virtual double checkActive(StepperKinematics& sk, double flushTime)
    {
        (void)sk;
        (void)flushTime;
        return 0.;
    }
};

/// Per-stepper message generator with a background thread
/// (upstream `struct syncemitter`).
class SyncEmitter {
public:
    SyncEmitter(std::string name, bool allocStepcompress);
    ~SyncEmitter();
    SyncEmitter(const SyncEmitter&) = delete;
    SyncEmitter& operator=(const SyncEmitter&) = delete;

    StepCompress* getStepcompress() { return sc_.get(); }
    void setStepperKinematics(StepperKinematics* sk) { sk_ = sk; }
    StepperKinematics* getStepperKinematics() { return sk_; }

    /// Install an alternative step source (nullptr restores the
    /// TrapQ/itersolve path). The source must outlive the emitter.
    void setStepSource(IStepSource* src) { stepSource_ = src; }
    IStepSource* stepSource() const { return stepSource_; }

    /// Queue an mcu command that will consume space in the mcu move
    /// queue (upstream syncemitter_queue_msg).
    void queueMsg(uint64_t reqClock, uint32_t msgid,
                  std::vector<int32_t> params);

    std::deque<QueuedStepMessage>& messageQueue() { return msgQueue_; }
    const std::string& name() const { return name_; }

private:
    friend class StepperSyncMgr;
    friend class StepperSync;

    int32_t generateSteps();
    void startGenSteps(double genStepsTime, uint64_t flushClock,
                       uint64_t clearHistoryClock);
    int32_t finalizeGenSteps();

    std::deque<QueuedStepMessage> msgQueue_;
    std::unique_ptr<StepCompress> sc_;
    StepperKinematics* sk_ = nullptr;
    IStepSource* stepSource_ = nullptr;
    std::string name_;
    // Step generation parameters staged by startGenSteps() and consumed
    // by generateSteps() inside finalizeGenSteps().  Generation runs
    // synchronously on the caller (reactor) thread — a background thread
    // here raced with main-thread StepCompress/StepperKinematics/TrapQ
    // and msgQueue_ accesses (unsynchronized heap corruption).
    double bgGenStepsTime_ = 0.;
    uint64_t bgFlushClock_ = 0, bgClearHistoryClock_ = 0;
    int32_t bgResult_ = 0;
};

/// Sorts and flushes the move queue for one micro-controller
/// (upstream `struct steppersync`).
class StepperSync {
public:
    StepperSync() = default;
    ~StepperSync();
    StepperSync(const StepperSync&) = delete;
    StepperSync& operator=(const StepperSync&) = delete;

    SyncEmitter* allocSyncEmitter(const std::string& name,
                                  bool allocStepcompress);

    /// Fill information on mcu move queue
    /// (upstream steppersync_setup_movequeue; `sq`/`cq` are opaque
    /// handles retained for the batch sink glue layer).
    void setupMoveQueue(void* sq, void* cq, int moveNum);

    /// Set the conversion rate of 'print_time' to mcu clock
    /// (upstream steppersync_set_time).
    void setTime(double timeOffset, double mcuFreq);

    /// Find and transmit scheduled steps prior to `moveClock`.
    /// Returns the ordered batch via the configured sink (or queues it
    /// internally if no sink is set).
    void flush(uint64_t moveClock);

    /// Attach a batch sink (upstream serialqueue_send_batch target).
    void setBatchSink(StepBatchSink sink) { batchSink_ = std::move(sink); }

    /// Drain messages batched without a sink.
    std::deque<QueuedStepMessage> takePendingBatch()
    {
        std::deque<QueuedStepMessage> out;
        out.swap(pendingBatch_);
        return out;
    }

    /// Accessors for tests / glue.
    host::ClockEstimate& clockEstimate() { return ce_; }
    const std::vector<std::unique_ptr<SyncEmitter>>& emitters() const
    {
        return seList_;
    }

private:
    void heapReplace(uint64_t reqClock);

    std::vector<std::unique_ptr<SyncEmitter>> seList_;
    host::ClockEstimate ce_{};
    std::vector<uint64_t> moveClocks_;
    void* sq_ = nullptr;
    void* cq_ = nullptr;
    StepBatchSink batchSink_;
    std::deque<QueuedStepMessage> pendingBatch_;
};

/// Manage a list of StepperSync objects
/// (upstream `struct steppersyncmgr`).
class StepperSyncMgr {
public:
    StepperSyncMgr() = default;
    ~StepperSyncMgr() = default;
    StepperSyncMgr(const StepperSyncMgr&) = delete;
    StepperSyncMgr& operator=(const StepperSyncMgr&) = delete;

    StepperSync* allocStepperSync()
    {
        syncs_.push_back(std::make_unique<StepperSync>());
        return syncs_.back().get();
    }

    /// Generate and flush steps.  Returns the failed emitter (or
    /// nullptr on success) — upstream returns `failed_se`.
    SyncEmitter* genSteps(double flushTime, double genStepsTime,
                          double clearHistoryTime);

    std::vector<std::unique_ptr<StepperSync>>& syncs() { return syncs_; }

private:
    std::vector<std::unique_ptr<StepperSync>> syncs_;
};

} // namespace tether::klipper::motion

#endif // TETHER_KLIPPER_MOTION_STEPPERSYNC_HPP
