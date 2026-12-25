#include "tether/klipper/motion/StepCompress.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>

namespace tether::klipper::motion {

namespace {

constexpr uint32_t kClockDiffMax = 3u << 28;
constexpr size_t kQueueStartSize = 1024;
constexpr double kSdsFilterTime = 0.000750;
constexpr int32_t kQuadraticDev = 11;
constexpr int kCheckLines = 1;

inline int32_t idivUp(int32_t n, int32_t d)
{
    return n >= 0 ? (n + d - 1) / d : n / d;
}

inline int32_t idivDown(int32_t n, int32_t d)
{
    return n >= 0 ? n / d : (n - d + 1) / d;
}

} // namespace

StepCompress::StepCompress(std::deque<QueuedStepMessage>* msgQueue)
    : msgQueue_(msgQueue)
{
}

StepCompress::~StepCompress() = default;

void StepCompress::fill(uint32_t oid, uint32_t maxError,
                        uint32_t queueStepMsgid,
                        uint32_t setNextStepDirMsgid)
{
    oid_ = oid;
    maxError_ = maxError;
    queueStepMsgid_ = queueStepMsgid;
    setNextStepDirMsgid_ = setNextStepDirMsgid;
}

void StepCompress::setInvertSdir(bool invert)
{
    invert = invert != 0;
    if (invert != invertSdir_) {
        invertSdir_ = invert;
        if (sdir_ >= 0)
            sdir_ ^= 1;
    }
}

void StepCompress::calcLastStepPrintTime()
{
    const double lsc = static_cast<double>(lastStepClock_);
    lastStepPrintTime_ = mcuTimeOffset_ + (lsc - .5) / mcuFreq_;
}

void StepCompress::setTime(double timeOffset, double mcuFreq)
{
    mcuTimeOffset_ = timeOffset;
    mcuFreq_ = mcuFreq;
    calcLastStepPrintTime();
}

void StepCompress::historyExpire(uint64_t endClock)
{
    while (!history_.empty()) {
        auto it = std::prev(history_.end());
        if (it->lastClock > endClock)
            break;
        history_.erase(it);
    }
}

// Given a requested step time (queue index), return the minimum and
// maximum acceptable times.
StepCompress::Points StepCompress::minmaxPoint(size_t posIndex) const
{
    const uint32_t lsc = static_cast<uint32_t>(lastStepClock_);
    const uint32_t point = queue_[posIndex].clock32 - lsc;
    const uint32_t prevpoint =
        posIndex > queuePos_ ? queue_[posIndex - 1].clock32 - lsc : 0;
    uint32_t maxError = (point - prevpoint) / 2;
    if (maxError > maxError_)
        maxError = maxError_;
    return Points{static_cast<int32_t>(point - maxError),
                  static_cast<int32_t>(point)};
}

// The maximum add delta between two valid quadratic sequences of the
// form "add*count*(count-1)/2 + interval*count" is "(6 + 4*sqrt(2)) *
// maxerror / (count*count)".  The "6 + 4*sqrt(2)" is 11.65685, but
// using 11 works well in practice.
StepCompress::StepMove StepCompress::compressBisectAdd() const
{
    size_t qlast = queueNext_;
    if (qlast > queuePos_ + 65535)
        qlast = queuePos_ + 65535;
    const Points point = minmaxPoint(queuePos_);
    int32_t outerMinInterval = point.minp, outerMaxInterval = point.maxp;
    int32_t add = 0, minadd = -0x8000, maxadd = 0x7fff;
    int32_t bestInterval = 0, bestCount = 1, bestAdd = 1;
    int32_t bestReach = INT32_MIN;
    int32_t zeroInterval = 0, zeroCount = 0;

    for (;;) {
        // Find longest valid sequence with the given 'add'
        Points nextpoint{0, 0};
        int32_t nextMinInterval = outerMinInterval;
        int32_t nextMaxInterval = outerMaxInterval;
        int32_t interval = nextMaxInterval;
        int32_t nextCount = 1;
        for (;;) {
            nextCount++;
            if (queuePos_ + nextCount - 1 >= qlast) {
                const int32_t count = nextCount - 1;
                return StepMove{static_cast<uint32_t>(interval),
                                static_cast<uint16_t>(count),
                                static_cast<int16_t>(add)};
            }
            nextpoint = minmaxPoint(queuePos_ + nextCount - 1);
            const int32_t nextAddFactor = nextCount * (nextCount - 1) / 2;
            const int32_t c = add * nextAddFactor;
            if (static_cast<int64_t>(nextMinInterval) * nextCount <
                static_cast<int64_t>(nextpoint.minp) - c)
                nextMinInterval =
                    idivUp(nextpoint.minp - c, nextCount);
            if (static_cast<int64_t>(nextMaxInterval) * nextCount >
                static_cast<int64_t>(nextpoint.maxp) - c)
                nextMaxInterval =
                    idivDown(nextpoint.maxp - c, nextCount);
            if (nextMinInterval > nextMaxInterval)
                break;
            interval = nextMaxInterval;
        }

        // Check if this is the best sequence found so far
        const int32_t count = nextCount - 1;
        const int32_t addFactor = count * (count - 1) / 2;
        const int32_t reach = add * addFactor + interval * count;
        if (reach > bestReach
            || (reach == bestReach && interval > bestInterval)) {
            bestInterval = interval;
            bestCount = count;
            bestAdd = add;
            bestReach = reach;
            if (!add) {
                zeroInterval = interval;
                zeroCount = count;
            }
            if (count > 0x200)
                // No 'add' will improve sequence; avoid integer overflow
                break;
        }

        // Check if a greater or lesser add could extend the sequence
        const int32_t nextAddFactor = nextCount * (nextCount - 1) / 2;
        const int32_t nextReach = add * nextAddFactor + interval * nextCount;
        if (nextReach < nextpoint.minp) {
            minadd = add + 1;
            outerMaxInterval = nextMaxInterval;
        } else {
            maxadd = add - 1;
            outerMinInterval = nextMinInterval;
        }

        // The maximum valid deviation between two quadratic sequences
        // can be calculated and used to further limit the add range.
        if (count > 1) {
            const int32_t errdelta =
                static_cast<int32_t>(maxError_) * kQuadraticDev /
                (count * count);
            if (minadd < add - errdelta)
                minadd = add - errdelta;
            if (maxadd > add + errdelta)
                maxadd = add + errdelta;
        }

        // See if next point would further limit the add range
        int32_t c = outerMaxInterval * nextCount;
        if (static_cast<int64_t>(minadd) * nextAddFactor <
            static_cast<int64_t>(nextpoint.minp) - c)
            minadd = idivUp(nextpoint.minp - c, nextAddFactor);
        c = outerMinInterval * nextCount;
        if (static_cast<int64_t>(maxadd) * nextAddFactor >
            static_cast<int64_t>(nextpoint.maxp) - c)
            maxadd = idivDown(nextpoint.maxp - c, nextAddFactor);

        // Bisect valid add range and try again with new 'add'
        if (minadd > maxadd)
            break;
        add = maxadd - (maxadd - minadd) / 4;
    }
    if (zeroCount + zeroCount / 16 >= bestCount)
        // Prefer add=0 if it's similar to the best found sequence
        return StepMove{static_cast<uint32_t>(zeroInterval),
                        static_cast<uint16_t>(zeroCount), 0};
    return StepMove{static_cast<uint32_t>(bestInterval),
                    static_cast<uint16_t>(bestCount),
                    static_cast<int16_t>(bestAdd)};
}

// Verify that a given 'step_move' matches the actual step times
int StepCompress::checkLine(const StepMove& move) const
{
    if (!kCheckLines)
        return 0;
    if (!move.count || (!move.interval && !move.add && move.count > 1)
        || move.interval >= 0x80000000u) {
        if (std::getenv("HOMING_DEBUG"))
            std::fprintf(stderr,
                         "[stepcompress] invalid seq count=%u interval=%u add=%d qp=%zu qn=%zu lastClock=%llu\n",
                         move.count, move.interval, move.add, queuePos_,
                         queueNext_, (unsigned long long)lastStepClock_);
        throw std::runtime_error("stepcompress: invalid sequence");
    }
    uint32_t interval = move.interval;
    uint32_t p = 0;
    for (uint16_t i = 0; i < move.count; i++) {
        const Points point = minmaxPoint(queuePos_ + i);
        p += interval;
        if (p < static_cast<uint32_t>(point.minp) ||
            p > static_cast<uint32_t>(point.maxp)) {
            throw std::runtime_error("stepcompress: point out of range");
        }
        if (interval >= 0x80000000u) {
            throw std::runtime_error("stepcompress: interval overflow");
        }
        interval += move.add;
    }
    return 0;
}

void StepCompress::addMove(uint64_t firstClock, const StepMove& move)
{
    const int32_t addFactor = move.count * (move.count - 1) / 2;
    const uint32_t ticks =
        static_cast<uint32_t>(move.add) * addFactor +
        move.interval * (move.count - 1);
    const uint64_t lastClock = firstClock + ticks;

    // Create and queue a queue_step command
    QueuedStepMessage qm;
    qm.msgid = queueStepMsgid_;
    qm.params = {static_cast<int32_t>(oid_),
                 static_cast<int32_t>(move.interval), move.count,
                 move.add};
    qm.minClock = qm.reqClock = lastStepClock_;
    if (move.count == 1 &&
        firstClock >= lastStepClock_ + kClockDiffMax)
        qm.reqClock = firstClock;
    if (msgQueue_)
        msgQueue_->push_back(std::move(qm));
    lastStepClock_ = lastClock;

    // Create and store move in history tracking
    HistorySteps hs;
    hs.firstClock = firstClock;
    hs.lastClock = lastClock;
    hs.startPosition = lastPosition_;
    hs.interval = move.interval;
    hs.add = move.add;
    hs.stepCount = sdir_ ? move.count : -move.count;
    lastPosition_ += hs.stepCount;
    history_.push_front(hs);
}

int StepCompress::queueFlush(uint64_t moveClock)
{
    if (queuePos_ >= queueNext_)
        return 0;
    while (lastStepClock_ < moveClock) {
        const StepMove move = compressBisectAdd();
        checkLine(move);

        addMove(lastStepClock_ + move.interval, move);

        if (queuePos_ + move.count >= queueNext_) {
            queuePos_ = queueNext_ = 0;
            break;
        }
        queuePos_ += move.count;
    }
    calcLastStepPrintTime();
    return 0;
}

// Generate a queue_step for a step far in the future from the last step
int StepCompress::stepcompressFlushFar(uint64_t absStepClock)
{
    const StepMove move{static_cast<uint32_t>(
                            absStepClock - lastStepClock_),
                        1, 0};
    addMove(absStepClock, move);
    calcLastStepPrintTime();
    return 0;
}

// Send the set_next_step_dir command
int StepCompress::setNextStepDir(int sdir)
{
    if (sdir_ == sdir)
        return 0;
    const int ret = queueFlush(UINT64_MAX);
    if (ret)
        return ret;
    sdir_ = sdir;
    QueuedStepMessage qm;
    qm.msgid = setNextStepDirMsgid_;
    qm.params = {static_cast<int32_t>(oid_),
                 static_cast<int32_t>(sdir ^ (invertSdir_ ? 1 : 0))};
    qm.reqClock = lastStepClock_;
    if (msgQueue_)
        msgQueue_->push_back(std::move(qm));
    return 0;
}

// Slow path for queueAppend() - handle next step far in future
int StepCompress::queueAppendFar()
{
    const uint64_t stepClock = nextStepClock_;
    nextStepClock_ = 0;
    int ret = queueFlush(stepClock - kClockDiffMax + 1);
    if (ret)
        return ret;
    if (stepClock >= lastStepClock_ + kClockDiffMax)
        return stepcompressFlushFar(stepClock);
    if (queue_.empty())
        queue_.resize(kQueueStartSize);
    queue_[queueNext_].clock32 = static_cast<uint32_t>(stepClock);
    queueNext_++;
    return 0;
}

// Slow path for queueAppend() - expand the internal queue storage
int StepCompress::queueAppendExtend()
{
    if (queueNext_ - queuePos_ > 65535 + 2000) {
        // No point in keeping more than 64K steps in memory
        const uint32_t flush =
            queue_[queueNext_ - 65535].clock32 -
            static_cast<uint32_t>(lastStepClock_);
        const int ret = queueFlush(lastStepClock_ + flush);
        if (ret)
            return ret;
    }

    if (queueNext_ >= queue_.size()) {
        // Make room in the queue
        const size_t inUse = queueNext_ - queuePos_;
        if (queuePos_ > 0) {
            // Shuffle the internal queue to avoid having to allocate more
            std::move(queue_.begin() + queuePos_,
                      queue_.begin() + queueNext_, queue_.begin());
        } else {
            // Expand the internal queue of step times
            size_t alloc = queue_.size();
            if (!alloc)
                alloc = kQueueStartSize;
            while (inUse >= alloc)
                alloc *= 2;
            queue_.resize(alloc);
        }
        queuePos_ = 0;
        queueNext_ = inUse;
    }

    queue_[queueNext_].clock32 = static_cast<uint32_t>(nextStepClock_);
    queueNext_++;
    nextStepClock_ = 0;
    return 0;
}

// Add a step time to the queue (flushing the queue if needed)
int StepCompress::queueAppend()
{
    if (nextStepDir_ != sdir_) {
        const int ret = setNextStepDir(nextStepDir_);
        if (ret)
            return ret;
    }

    // Continuous trajectories can reverse exactly on a step boundary.
    // Integer-clock quantization then places the entry/exit steps on the
    // same MCU tick, which queue_step cannot encode (interval=0). Perturb
    // near-ties by one output clock; this is bounded adapter quantization,
    // not a trajectory change. Large backwards jumps remain errors.
    if (queueNext_ > queuePos_) {
        const uint32_t prev32 = queue_[queueNext_ - 1].clock32;
        const uint32_t cur32 = static_cast<uint32_t>(nextStepClock_);
        const int32_t delta = static_cast<int32_t>(cur32 - prev32);
        if (delta <= 0 && delta > -1024)
            nextStepClock_ += static_cast<uint64_t>(1 - delta);
    } else if (nextStepClock_ <= lastStepClock_ &&
               lastStepClock_ - nextStepClock_ < 1024) {
        nextStepClock_ = lastStepClock_ + 1;
    }

    if (nextStepClock_ >= lastStepClock_ + kClockDiffMax)
        return queueAppendFar();
    if (queueNext_ >= queue_.size())
        return queueAppendExtend();
    queue_[queueNext_].clock32 = static_cast<uint32_t>(nextStepClock_);
    queueNext_++;
    nextStepClock_ = 0;
    return 0;
}

// Add next step time
int StepCompress::append(int sdir, double printTime, double stepTime)
{
    // Calculate step clock
    const double offset = printTime - lastStepPrintTime_;
    const double relSc = (stepTime + offset) * mcuFreq_;
    const uint64_t stepClock =
        lastStepClock_ + static_cast<uint64_t>(relSc);
    // Flush previous pending step (if any)
    if (nextStepClock_) {
        if (sdir != nextStepDir_) {
            const double diff =
                static_cast<double>(
                    static_cast<int64_t>(stepClock - nextStepClock_));
            if (diff < kSdsFilterTime * mcuFreq_) {
                // Rollback last step to avoid rapid step+dir+step
                nextStepClock_ = 0;
                nextStepDir_ = sdir;
                return 0;
            }
        }
        const int ret = queueAppend();
        if (ret)
            return ret;
    }
    // Store this step as the next pending step
    nextStepClock_ = stepClock;
    nextStepDir_ = sdir;
    return 0;
}

// Commit next pending step (ie, do not allow a rollback)
int StepCompress::commit()
{
    if (nextStepClock_)
        return queueAppend();
    return 0;
}

// Flush pending steps
int StepCompress::flush(uint64_t moveClock)
{
    if (nextStepClock_ && moveClock >= nextStepClock_) {
        const int ret = queueAppend();
        if (ret)
            return ret;
    }
    return queueFlush(moveClock);
}

// Reset the internal state of the stepcompress object
int StepCompress::reset(uint64_t lastStepClock)
{
    const int ret = flush(UINT64_MAX);
    if (ret)
        return ret;
    lastStepClock_ = lastStepClock;
    sdir_ = -1;
    calcLastStepPrintTime();
    return 0;
}

// Set last_position in the stepcompress object
int StepCompress::setLastPosition(uint64_t clock, int64_t lastPosition)
{
    const int ret = flush(UINT64_MAX);
    if (ret)
        return ret;
    lastPosition_ = lastPosition;

    // Add a marker to the history list
    HistorySteps hs;
    hs.firstClock = hs.lastClock = clock;
    hs.startPosition = lastPosition;
    history_.push_front(hs);
    return 0;
}

// Search history of moves to find a past position at a given clock
int64_t StepCompress::findPastPosition(uint64_t clock) const
{
    int64_t lastPosition = lastPosition_;
    for (const HistorySteps& hs : history_) {
        if (clock < hs.firstClock) {
            lastPosition = hs.startPosition;
            continue;
        }
        if (clock >= hs.lastClock)
            return hs.startPosition + hs.stepCount;
        const int32_t interval = hs.interval, add = hs.add;
        const int32_t ticks =
            static_cast<int32_t>(clock - hs.firstClock) + interval;
        int32_t offset;
        if (!add) {
            offset = ticks / interval;
        } else {
            // Solve for "count" using quadratic formula
            const double a = .5 * add, b = interval - .5 * add,
                         c = -ticks;
            offset = static_cast<int32_t>(
                (std::sqrt(b * b - 4 * a * c) - b) / (2. * a));
        }
        if (hs.stepCount < 0)
            return hs.startPosition - offset;
        return hs.startPosition + offset;
    }
    return lastPosition;
}

// Return history of queue_step commands
int StepCompress::extractOld(PullHistorySteps* out, int max,
                             uint64_t startClock, uint64_t endClock) const
{
    int res = 0;
    for (const HistorySteps& hs : history_) {
        if (startClock >= hs.lastClock || res >= max)
            break;
        if (endClock <= hs.firstClock)
            continue;
        out[res].firstClock = hs.firstClock;
        out[res].lastClock = hs.lastClock;
        out[res].startPosition = hs.startPosition;
        out[res].stepCount = hs.stepCount;
        out[res].interval = hs.interval;
        out[res].add = hs.add;
        ++res;
    }
    return res;
}

} // namespace tether::klipper::motion
