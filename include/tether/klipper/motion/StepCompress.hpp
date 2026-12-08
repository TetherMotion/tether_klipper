#ifndef TETHER_KLIPPER_MOTION_STEPCOMPRESS_HPP
#define TETHER_KLIPPER_MOTION_STEPCOMPRESS_HPP

// Stepper pulse schedule compression — port of upstream
// klippy/chelper/stepcompress.c / stepcompress.h (pinned Klipper commit).
//
// Compresses a series of scheduled step times into queue_step /
// set_next_step_dir messages.  Emitted messages carry a msgid plus an
// integer parameter list and min/req clock gates; the motion queuing
// layer (KLIPPY-028) drains the queue onto the serial link.

#include <cstdint>
#include <deque>
#include <list>
#include <vector>

namespace tether::klipper::motion {

/// A fully encoded MCU message ready for the serial queue
/// (upstream `struct queue_message` produced by message_alloc_and_encode).
struct QueuedStepMessage {
    uint32_t msgid = 0;
    std::vector<int32_t> params;
    uint64_t minClock = 0;
    uint64_t reqClock = 0;
};

/// Public history record (upstream `struct pull_history_steps`).
struct PullHistorySteps {
    uint64_t firstClock = 0, lastClock = 0;
    int64_t startPosition = 0;
    int stepCount = 0, interval = 0, add = 0;
};

inline constexpr int32_t kStepcompressErrorRet = -989898989;

class StepCompress {
public:
    /// `msgQueue` receives emitted messages in order (may be nullptr to
    /// discard; upstream always has a serialqueue message list).
    explicit StepCompress(std::deque<QueuedStepMessage>* msgQueue);
    ~StepCompress();
    StepCompress(const StepCompress&) = delete;
    StepCompress& operator=(const StepCompress&) = delete;

    /// Fill message id / tuning info (upstream stepcompress_fill).
    void fill(uint32_t oid, uint32_t maxError, uint32_t queueStepMsgid,
              uint32_t setNextStepDirMsgid);

    void setInvertSdir(bool invert);
    void setTime(double timeOffset, double mcuFreq);

    /// Expire history entries ending at or before `endClock`.
    void historyExpire(uint64_t endClock);

    uint32_t getOid() const { return oid_; }
    int getStepDir() const { return nextStepDir_; }

    /// Add a step time.  `printTime`/`stepTime` are in the trapq print-time
    /// domain; `sdir` is the step direction (0/1).
    /// Returns 0 or kStepcompressErrorRet.
    int append(int sdir, double printTime, double stepTime);

    /// Commit the pending next step (no rollback allowed).
    int commit();

    /// Flush pending steps up to `moveClock` (MCU clock domain).
    int flush(uint64_t moveClock);

    /// Reset internal state to `lastStepClock`.
    int reset(uint64_t lastStepClock);

    /// Set the last commanded position at `clock` and mark history.
    int setLastPosition(uint64_t clock, int64_t lastPosition);

    /// Find the stepper position at `clock` from compressed history.
    int64_t findPastPosition(uint64_t clock) const;

    /// Copy up to `max` history records overlapping
    /// [startClock, endClock).  Returns count written.
    int extractOld(PullHistorySteps* out, int max, uint64_t startClock,
                   uint64_t endClock) const;

private:
    struct QStep {
        uint32_t clock32 = 0;
    };
    struct HistorySteps {
        uint64_t firstClock = 0, lastClock = 0;
        int64_t startPosition = 0;
        int stepCount = 0, interval = 0, add = 0;
    };
    struct StepMove {
        uint32_t interval = 0;
        uint16_t count = 0;
        int16_t add = 0;
    };
    struct Points {
        int32_t minp = 0, maxp = 0;
    };

    int queueAppend();
    int queueAppendFar();
    int queueAppendExtend();
    int setNextStepDir(int sdir);
    int queueFlush(uint64_t moveClock);
    int stepcompressFlushFar(uint64_t absStepClock);
    void addMove(uint64_t firstClock, const StepMove& move);
    void calcLastStepPrintTime();
    Points minmaxPoint(size_t posIndex) const;
    int checkLine(const StepMove& move) const;
    StepMove compressBisectAdd() const;

    std::deque<QueuedStepMessage>* msgQueue_;

    // Pending step times (low 32 bits of MCU clock).
    std::deque<QStep> queue_;
    size_t queuePos_ = 0, queueNext_ = 0;

    uint32_t maxError_ = 0;
    double mcuTimeOffset_ = 0., mcuFreq_ = 0.;
    double lastStepPrintTime_ = 0.;
    uint64_t lastStepClock_ = 0;
    uint32_t oid_ = 0;
    uint32_t queueStepMsgid_ = 0, setNextStepDirMsgid_ = 0;
    int sdir_ = -1;
    bool invertSdir_ = false;
    uint64_t nextStepClock_ = 0;
    int nextStepDir_ = 0;
    int64_t lastPosition_ = 0;
    std::list<HistorySteps> history_;
};

} // namespace tether::klipper::motion

#endif // TETHER_KLIPPER_MOTION_STEPCOMPRESS_HPP
