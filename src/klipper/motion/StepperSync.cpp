#include "tether/klipper/motion/StepperSync.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "tether/klipper/motion/TrapQ.hpp"

namespace tether::klipper::motion {

namespace {

constexpr uint64_t kMaxClock = UINT64_MAX;

} // namespace

// ---------------------------------------------------------------------------
// SyncEmitter
// ---------------------------------------------------------------------------

SyncEmitter::SyncEmitter(std::string name, bool allocStepcompress)
    : name_(std::move(name))
{
    if (allocStepcompress)
        sc_ = std::make_unique<StepCompress>(&msgQueue_);
    // Step generation runs synchronously in finalizeGenSteps() on the
    // caller (reactor) thread.  A background thread here raced with
    // main-thread accesses to StepCompress state, StepperKinematics/
    // TrapQ and msgQueue_ (unsynchronized heap corruption — intermittent
    // SIGSEGV in unrelated code, e.g. during G28 tests).
}

SyncEmitter::~SyncEmitter() = default;

void SyncEmitter::queueMsg(uint64_t reqClock, uint32_t msgid,
                           std::vector<int32_t> params)
{
    QueuedStepMessage qm;
    qm.msgid = msgid;
    qm.params = std::move(params);
    qm.minClock = qm.reqClock = reqClock;
    msgQueue_.push_back(std::move(qm));
}

int32_t SyncEmitter::generateSteps()
{
    if (!sc_ || !sk_)
        return 0;
    // Parameters staged by startGenSteps() (single-threaded caller).
    const double genStepsTime = bgGenStepsTime_;
    const uint64_t flushClock = bgFlushClock_;
    const uint64_t clearHistoryClock = bgClearHistoryClock_;
    // Generate steps
    int32_t ret =
        stepSource_
            ? stepSource_->generateSteps(*sk_, *sc_, genStepsTime)
            : itersolveGenerateSteps(*sk_, *sc_, genStepsTime);
    if (ret)
        return ret;
    // Flush steps
    ret = sc_->flush(flushClock);
    if (ret)
        return ret;
    // Clear history
    sc_->historyExpire(clearHistoryClock);
    return 0;
}

void SyncEmitter::startGenSteps(double genStepsTime, uint64_t flushClock,
                                uint64_t clearHistoryClock)
{
    if (!sc_ || !sk_)
        return;
    bgGenStepsTime_ = genStepsTime;
    bgFlushClock_ = flushClock;
    bgClearHistoryClock_ = clearHistoryClock;
}

int32_t SyncEmitter::finalizeGenSteps()
{
    if (!sc_ || !sk_)
        return 0;
    if (std::getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[syncemit %s] genSteps begin\n",
                     name_.c_str());
    bgResult_ = generateSteps();
    if (std::getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[syncemit %s] genSteps end ret=%d\n",
                     name_.c_str(), (int)bgResult_);
    if (bgResult_)
        std::fprintf(stderr,
                     "Error in syncemitter '%s' step generation\n",
                     name_.c_str());
    return bgResult_;
}

// ---------------------------------------------------------------------------
// StepperSync
// ---------------------------------------------------------------------------

StepperSync::~StepperSync() = default;

SyncEmitter* StepperSync::allocSyncEmitter(const std::string& name,
                                           bool allocStepcompress)
{
    seList_.push_back(
        std::make_unique<SyncEmitter>(name, allocStepcompress));
    return seList_.back().get();
}

void StepperSync::setupMoveQueue(void* sq, void* cq, int moveNum)
{
    sq_ = sq;
    cq_ = cq;
    moveClocks_.assign(moveNum, 0);
}

void StepperSync::setTime(double timeOffset, double mcuFreq)
{
    // clock_fill(&ss->ce, mcu_freq, time_offset, 0)
    ce_.estFreq = mcuFreq;
    ce_.convTime = timeOffset;
    ce_.convClock = 0;
    for (auto& se : seList_) {
        if (se->getStepcompress())
            se->getStepcompress()->setTime(timeOffset, mcuFreq);
    }
}

// Implement a binary heap algorithm to track when the next available
// 'struct move' in the mcu will be available
void StepperSync::heapReplace(uint64_t reqClock)
{
    const int nmc = static_cast<int>(moveClocks_.size());
    int pos = 0;
    for (;;) {
        const int child1Pos = 2 * pos + 1, child2Pos = 2 * pos + 2;
        const uint64_t child2Clock =
            child2Pos < nmc ? moveClocks_[child2Pos] : kMaxClock;
        const uint64_t child1Clock =
            child1Pos < nmc ? moveClocks_[child1Pos] : kMaxClock;
        if (reqClock <= child1Clock && reqClock <= child2Clock) {
            moveClocks_[pos] = reqClock;
            break;
        }
        if (child1Clock < child2Clock) {
            moveClocks_[pos] = child1Clock;
            pos = child1Pos;
        } else {
            moveClocks_[pos] = child2Clock;
            pos = child2Pos;
        }
    }
}

// Find and transmit any scheduled steps prior to the given 'move_clock'
void StepperSync::flush(uint64_t moveClock)
{
    // Order commands by the reqclock of each pending command
    std::deque<QueuedStepMessage> msgs;
    for (;;) {
        // Find message with lowest reqclock
        uint64_t reqClock = kMaxClock;
        QueuedStepMessage* qm = nullptr;
        SyncEmitter* qmSe = nullptr;
        for (auto& se : seList_) {
            auto& q = se->messageQueue();
            if (!q.empty() && q.front().reqClock < reqClock) {
                qm = &q.front();
                qmSe = se.get();
                reqClock = qm->reqClock;
            }
        }
        if (!qm || (qm->minClock && reqClock > moveClock))
            break;

        const uint64_t nextAvail = moveClocks_.empty()
                                       ? 0
                                       : moveClocks_[0];
        if (qm->minClock && !moveClocks_.empty())
            // The qm->minClock field is overloaded to indicate that
            // the command uses the 'move queue' and to store the time
            // that move queue item becomes available.
            heapReplace(qm->minClock);
        // Reset the min_clock to its normal meaning (minimum transmit
        // time)
        qm->minClock = nextAvail;

        // Batch this command
        auto& q = qmSe->messageQueue();
        msgs.push_back(std::move(q.front()));
        q.pop_front();
    }

    // Transmit commands
    if (!msgs.empty()) {
        if (batchSink_)
            batchSink_(std::move(msgs));
        else
            pendingBatch_.insert(pendingBatch_.end(),
                                 std::make_move_iterator(msgs.begin()),
                                 std::make_move_iterator(msgs.end()));
    }
}

// ---------------------------------------------------------------------------
// StepperSyncMgr
// ---------------------------------------------------------------------------

SyncEmitter* StepperSyncMgr::genSteps(double flushTime,
                                      double genStepsTime,
                                      double clearHistoryTime)
{
    // Prepare trapqs for step generation
    for (auto& ss : syncs_) {
        for (auto& se : ss->emitters()) {
            if (!se->getStepcompress() || !se->getStepperKinematics())
                continue;
            TrapQ* tq = itersolveGetTrapq(*se->getStepperKinematics());
            if (tq)
                tq->checkSentinels();
        }
    }
    // Stage step generation parameters for each emitter
    for (auto& ss : syncs_) {
        const uint64_t flushClock = static_cast<uint64_t>(
            host::clockFromTime(ss->clockEstimate(), flushTime));
        const uint64_t clearClock = static_cast<uint64_t>(
            host::clockFromTime(ss->clockEstimate(), clearHistoryTime));
        for (auto& se : ss->emitters())
            se->startGenSteps(genStepsTime, flushClock, clearClock);
    }
    // Generate steps synchronously for each emitter, then flush each
    // steppersync whose emitters all succeeded.
    SyncEmitter* failedSe = nullptr;
    for (auto& ss : syncs_) {
        for (auto& se : ss->emitters()) {
            const int32_t ret = se->finalizeGenSteps();
            if (ret)
                failedSe = se.get();
        }
        if (failedSe)
            continue;
        const uint64_t flushClock = static_cast<uint64_t>(
            host::clockFromTime(ss->clockEstimate(), flushTime));
        ss->flush(flushClock);
    }
    return failedSe;
}

} // namespace tether::klipper::motion
