// Tests for the StepCompress port (upstream stepcompress.c).

#include <gtest/gtest.h>

#include <deque>

#include "tether/klipper/motion/StepCompress.hpp"

using namespace tether::klipper::motion;

namespace {

constexpr uint32_t kQueueStepMsgid = 100;
constexpr uint32_t kSetDirMsgid = 101;
constexpr double kFreq = 1.0e6; // 1 MHz -> 1 tick per microsecond

struct Fixture {
    std::deque<QueuedStepMessage> mq;
    StepCompress sc{&mq};

    Fixture() { sc.fill(7, 50, kQueueStepMsgid, kSetDirMsgid); }

    void setTime(double offset = 0.) { sc.setTime(offset, kFreq); }

    /// Append `count` steps at `intervalSec` spacing starting at `t0`,
    /// all in direction `sdir`.
    void steps(int sdir, double t0, double intervalSec, int count)
    {
        for (int i = 0; i < count; ++i)
            EXPECT_EQ(sc.append(sdir, 0., t0 + i * intervalSec), 0);
    }
};

TEST(StepCompressUnit, ConstantRateCompressesToSingleMove)
{
    Fixture f;
    f.setTime();
    // 10 steps 1ms apart -> step clocks ~1000 ticks apart.
    f.steps(0, 0.001, 0.001, 10);
    ASSERT_EQ(f.sc.flush(UINT64_MAX), 0);

    // Expect: set_next_step_dir + one queue_step.
    ASSERT_EQ(f.mq.size(), 2u);
    EXPECT_EQ(f.mq[0].msgid, kSetDirMsgid);
    EXPECT_EQ(f.mq[0].params, (std::vector<int32_t>{7, 0}));
    EXPECT_EQ(f.mq[0].reqClock, 0u);

    const QueuedStepMessage& qm = f.mq[1];
    EXPECT_EQ(qm.msgid, kQueueStepMsgid);
    ASSERT_EQ(qm.params.size(), 4u);
    EXPECT_EQ(qm.params[0], 7); // oid
    // interval ~1000 ticks, count 10, add 0 (constant rate).
    EXPECT_EQ(qm.params[2], 10);
    EXPECT_EQ(qm.params[3], 0);
    EXPECT_NEAR(qm.params[1], 1000, 50);
    EXPECT_EQ(qm.minClock, qm.reqClock);
}

TEST(StepCompressUnit, DirectionChangeEmitsSetDir)
{
    Fixture f;
    f.setTime();
    f.steps(0, 0.001, 0.001, 4);
    f.steps(1, 0.1, 0.001, 4);
    ASSERT_EQ(f.sc.flush(UINT64_MAX), 0);

    // dir msg (sdir=0), queue_step(s), dir msg (sdir=1), queue_step(s).
    ASSERT_GE(f.mq.size(), 4u);
    EXPECT_EQ(f.mq[0].msgid, kSetDirMsgid);
    EXPECT_EQ(f.mq[0].params[1], 0);
    // Find the second dir message.
    int dirMsgs = 0;
    for (const auto& m : f.mq)
        if (m.msgid == kSetDirMsgid) {
            ++dirMsgs;
            if (dirMsgs == 2)
                EXPECT_EQ(m.params[1], 1);
        }
    EXPECT_EQ(dirMsgs, 2);
}

TEST(StepCompressUnit, FindPastPositionRoundTrip)
{
    Fixture f;
    f.setTime();
    // 20 steps 1ms apart, direction 0 -> positions -1..-20.
    f.steps(0, 0.001, 0.001, 20);
    ASSERT_EQ(f.sc.flush(UINT64_MAX), 0);

    // Position before any step is 0; after all 20 steps is -20.
    PullHistorySteps hist[8];
    const int n = f.sc.extractOld(hist, 8, 0, UINT64_MAX);
    ASSERT_GE(n, 1);
    EXPECT_EQ(hist[0].stepCount, -20);

    // Query at the last step's clock -> position -20.
    const int64_t posEnd = f.sc.findPastPosition(hist[0].lastClock);
    EXPECT_EQ(posEnd, -20);
    // Query before first step -> 0 (or start_position of first entry).
    const int64_t posStart = f.sc.findPastPosition(hist[0].firstClock - 1);
    EXPECT_EQ(posStart, 0);
}

TEST(StepCompressUnit, HistoryExpire)
{
    Fixture f;
    f.setTime();
    // Two batches -> at least two history entries.
    f.steps(0, 0.001, 0.001, 5);
    ASSERT_EQ(f.sc.flush(UINT64_MAX), 0);
    f.steps(0, 0.1, 0.001, 5);
    ASSERT_EQ(f.sc.flush(UINT64_MAX), 0);

    PullHistorySteps hist[8];
    int n = f.sc.extractOld(hist, 8, 0, UINT64_MAX);
    ASSERT_GE(n, 2);
    // Batch 1 clocks are ~1k-5k ticks, batch 2 ~100k+. Expire everything
    // ending before batch 2 -> only batch-2 entries remain.
    f.sc.historyExpire(60000);
    n = f.sc.extractOld(hist, 8, 0, UINT64_MAX);
    ASSERT_GE(n, 1);
    for (int i = 0; i < n; ++i)
        EXPECT_GT(hist[i].firstClock, 60000u);
}

TEST(StepCompressUnit, SetLastPositionMarksHistory)
{
    Fixture f;
    f.setTime();
    ASSERT_EQ(f.sc.setLastPosition(5000, 42), 0);
    EXPECT_EQ(f.sc.findPastPosition(5000), 42);
    EXPECT_EQ(f.sc.findPastPosition(4999), 42);
}

TEST(StepCompressUnit, AcceleratingStepsUseNonzeroAdd)
{
    Fixture f;
    f.setTime();
    // Steps with decreasing interval (accelerating): spacing shrinks.
    double t = 0.001;
    for (int i = 0; i < 20; ++i) {
        ASSERT_EQ(f.sc.append(0, 0., t), 0);
        t += 0.001 * (1.0 - i * 0.03);
    }
    ASSERT_EQ(f.sc.flush(UINT64_MAX), 0);

    // At least one queue_step with nonzero 'add' is expected for a
    // smoothly accelerating train (or several small moves).
    bool sawAdd = false;
    for (const auto& m : f.mq)
        if (m.msgid == kQueueStepMsgid && m.params[3] != 0)
            sawAdd = true;
    EXPECT_TRUE(sawAdd);
}

TEST(StepCompressUnit, QuantizedDuplicateStepClocksAreStrictlyOrdered)
{
    Fixture f;
    f.setTime();
    // A continuous turning point exactly on a step boundary can quantize
    // the entry/exit steps onto the same MCU tick. The output adapter
    // perturbs that tie by one tick rather than emitting an unencodable
    // zero queue_step interval.
    ASSERT_EQ(f.sc.append(0, 0., 0.001), 0);
    ASSERT_EQ(f.sc.append(0, 0., 0.001), 0);
    ASSERT_EQ(f.sc.append(0, 0., 0.002), 0);
    ASSERT_NO_THROW(f.sc.flush(UINT64_MAX));

    bool sawQueueStep = false;
    for (const auto& m : f.mq) {
        if (m.msgid != kQueueStepMsgid)
            continue;
        sawQueueStep = true;
        ASSERT_GE(m.params.size(), 4u);
        if (m.params[2] > 1)
            EXPECT_NE(m.params[1], 0);
    }
    EXPECT_TRUE(sawQueueStep);
}

TEST(StepCompressUnit, ResetFlushesPendingSteps)
{
    Fixture f;
    f.setTime();
    f.steps(0, 0.001, 0.001, 3);
    // Upstream stepcompress_reset flushes pending steps first.
    ASSERT_EQ(f.sc.reset(0), 0);
    bool sawQueueStep = false;
    for (const auto& m : f.mq)
        if (m.msgid == kQueueStepMsgid)
            sawQueueStep = true;
    EXPECT_TRUE(sawQueueStep);
}

} // namespace
