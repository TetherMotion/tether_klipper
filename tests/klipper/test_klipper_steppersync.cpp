// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_steppersync.cpp
 * @brief Tests for KLIPPY-028 — steppersync.c port (SyncEmitter background
 *        step generation, StepperSync req_clock-ordered flush with the
 *        move-queue slot heap) and the motion_queuing.py port
 *        (MotionQueuing flush policy, drip mode, flush callbacks).
 */

#include <gtest/gtest.h>

#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/config/StandardCommands.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuClockSync.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/motion/IterSolve.hpp"
#include "tether/klipper/motion/MotionQueuing.hpp"
#include "tether/klipper/motion/StepperSync.hpp"
#include "tether/klipper/motion/TrapQ.hpp"
#include "tether/klipper/transport/LoopbackTransport.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;
using namespace tether::klipper::motion;

namespace {

constexpr uint32_t kQueueStepMsgid = 100;
constexpr uint32_t kSetDirMsgid = 101;
constexpr double kFreq = 1.0e6;

// ===========================================================================
// StepperSync unit tests (no printer/mcu required)
// ===========================================================================

TEST(StepperSyncUnit, QueueMsgSetsMinAndReqClock)
{
    StepperSyncMgr mgr;
    auto* ss = mgr.allocStepperSync();
    auto* se = ss->allocSyncEmitter("stepper_x", false);

    se->queueMsg(12345, 7, {1, 2, 3});
    const auto& q = se->messageQueue();
    ASSERT_EQ(q.size(), 1u);
    EXPECT_EQ(q.front().reqClock, 12345u);
    EXPECT_EQ(q.front().minClock, 12345u);
    EXPECT_EQ(q.front().msgid, 7u);
    EXPECT_EQ(q.front().params, (std::vector<int32_t>{1, 2, 3}));
}

TEST(StepperSyncUnit, FlushOrdersByHeadReqClockAcrossEmitters)
{
    StepperSyncMgr mgr;
    auto* ss = mgr.allocStepperSync();
    ss->setupMoveQueue(nullptr, nullptr, 4);
    ss->setTime(0., kFreq);
    auto* seA = ss->allocSyncEmitter("aaa", false);
    auto* seB = ss->allocSyncEmitter("bbb", false);

    // Within an emitter messages flush FIFO (only the head is considered);
    // across emitters the lowest head req_clock wins.
    seA->queueMsg(300, 1, {});
    seA->queueMsg(100, 1, {});
    seB->queueMsg(200, 1, {});

    std::vector<uint64_t> order;
    ss->setBatchSink([&](std::deque<QueuedStepMessage>&& msgs) {
        for (auto& m : msgs)
            order.push_back(m.reqClock);
    });
    ss->flush(UINT64_MAX);

    // B's 200 first, then A's head 300, then A's 100.
    EXPECT_EQ(order, (std::vector<uint64_t>{200, 300, 100}));
    EXPECT_TRUE(seA->messageQueue().empty());
    EXPECT_TRUE(seB->messageQueue().empty());
}

TEST(StepperSyncUnit, FlushBlocksMoveQueueMsgsBeyondMoveClock)
{
    StepperSyncMgr mgr;
    auto* ss = mgr.allocStepperSync();
    ss->setupMoveQueue(nullptr, nullptr, 2);
    ss->setTime(0., kFreq);
    auto* se = ss->allocSyncEmitter("s", false);

    // min_clock != 0 marks a move-queue message: it may only transmit
    // once req_clock <= move_clock (upstream steppersync_flush gate).
    se->queueMsg(1000, 1, {});
    ss->flush(500);
    EXPECT_EQ(se->messageQueue().size(), 1u);
    ss->flush(999);
    EXPECT_EQ(se->messageQueue().size(), 1u);
    ss->flush(1000);
    EXPECT_TRUE(se->messageQueue().empty());
}

TEST(StepperSyncUnit, FlushAlwaysAllowsNonMoveQueueMsgs)
{
    StepperSyncMgr mgr;
    auto* ss = mgr.allocStepperSync();
    ss->setupMoveQueue(nullptr, nullptr, 2);
    ss->setTime(0., kFreq);
    auto* se = ss->allocSyncEmitter("s", false);

    // req_clock == 0 -> min_clock == 0 -> not a move-queue message.
    se->queueMsg(0, 1, {});
    se->queueMsg(500, 1, {});

    std::vector<uint64_t> order;
    ss->setBatchSink([&](std::deque<QueuedStepMessage>&& msgs) {
        for (auto& m : msgs)
            order.push_back(m.reqClock);
    });
    ss->flush(100);
    EXPECT_EQ(order, (std::vector<uint64_t>{0}));
    EXPECT_EQ(se->messageQueue().size(), 1u);
}

TEST(StepperSyncUnit, MoveQueueSlotAvailabilityHeap)
{
    StepperSyncMgr mgr;
    auto* ss = mgr.allocStepperSync();
    // Single move-queue slot.
    ss->setupMoveQueue(nullptr, nullptr, 1);
    ss->setTime(0., kFreq);
    auto* se = ss->allocSyncEmitter("s", false);

    se->queueMsg(100, 1, {});
    se->queueMsg(200, 1, {});
    se->queueMsg(150, 1, {});

    std::vector<QueuedStepMessage> out;
    ss->setBatchSink([&](std::deque<QueuedStepMessage>&& msgs) {
        for (auto& m : msgs)
            out.push_back(std::move(m));
    });
    ss->flush(1000);

    ASSERT_EQ(out.size(), 3u);
    // min_clock is rewritten to the move-queue slot's availability time
    // (heap root *before* this message's slot is consumed):
    // slot free@0 -> msg1 min=0 (slot busy till 100)
    // -> msg2 min=100 (busy till 200) -> msg3 min=200.
    EXPECT_EQ(out[0].minClock, 0u);
    EXPECT_EQ(out[1].minClock, 100u);
    EXPECT_EQ(out[2].minClock, 200u);
}

TEST(StepperSyncUnit, GenStepsWithoutKinematicsIsNoop)
{
    StepperSyncMgr mgr;
    auto* ss = mgr.allocStepperSync();
    ss->setupMoveQueue(nullptr, nullptr, 4);
    ss->setTime(0., kFreq);
    // Emitter with stepcompress but no stepper_kinematics: start/finalize
    // are no-ops (upstream `if (!se->sc || !se->sk) return`).
    auto* se = ss->allocSyncEmitter("s", true);
    se->getStepcompress()->fill(7, 50, kQueueStepMsgid, kSetDirMsgid);
    EXPECT_EQ(mgr.genSteps(1.0, 1.0, 0.), nullptr);
    // Emitter without stepcompress at all.
    auto* se2 = ss->allocSyncEmitter("t", false);
    EXPECT_EQ(mgr.genSteps(1.0, 1.0, 0.), nullptr);
    (void)se2;
}

TEST(StepperSyncUnit, GenStepsEndToEndCartesian)
{
    StepperSyncMgr mgr;
    auto* ss = mgr.allocStepperSync();
    ss->setupMoveQueue(nullptr, nullptr, 8);
    auto* se = ss->allocSyncEmitter("stepper_x", true);
    se->getStepcompress()->fill(7, 50, kQueueStepMsgid, kSetDirMsgid);
    // steppersync_set_time propagates to each emitter's stepcompress —
    // call after the emitter exists (upstream re-syncs via stats()).
    ss->setTime(0., kFreq);

    StepperKinematics* sk = cartesianStepperAlloc('x');
    TrapQ tq;
    itersolveSetTrapq(*sk, &tq, 0.05);
    itersolveSetPosition(*sk, 0., 0., 0.);
    se->setStepperKinematics(sk);

    // Constant-velocity X move (same shape as the itersolve tests).
    tq.append(0., 0., 1.0, 0.,
              0., 0., 0., 1., 0., 0.,
              10., 10., 0.);
    tq.checkSentinels();

    std::vector<QueuedStepMessage> out;
    ss->setBatchSink([&](std::deque<QueuedStepMessage>&& msgs) {
        for (auto& m : msgs)
            out.push_back(std::move(m));
    });

    EXPECT_EQ(mgr.genSteps(1.0, 1.0, 0.), nullptr);
    cartesianStepperFree(sk);

    ASSERT_FALSE(out.empty());
    for (const auto& m : out) {
        EXPECT_TRUE(m.msgid == kQueueStepMsgid ||
                    m.msgid == kSetDirMsgid)
            << "unexpected msgid " << m.msgid;
    }
    // At least one compressed queue_step run must have been emitted.
    bool sawQueueStep = false;
    for (const auto& m : out)
        sawQueueStep |= (m.msgid == kQueueStepMsgid);
    EXPECT_TRUE(sawQueueStep);
}

// ===========================================================================
// MotionQueuing tests — need a Printer with a registered 'mcu' object
// ===========================================================================

/// Clock sync with deterministic print-time == reactor monotonic time.
class FakeSync : public McuClockSync {
public:
    explicit FakeSync(Reactor& reactor) : McuClockSync(reactor) {}

    double t0 = 0.;

    int64_t printTimeToClock(double printTime) const override
    {
        return static_cast<int64_t>(printTime * kFreq);
    }
    double clockToPrintTime(int64_t clock) const override
    {
        return static_cast<double>(clock) / kFreq;
    }
    int64_t getClock(double eventtime) const override
    {
        return static_cast<int64_t>((eventtime - t0) * kFreq);
    }
    double estimateClockSystime(int64_t reqclock) const override
    {
        return t0 + static_cast<double>(reqclock) / kFreq;
    }
    double estimatedPrintTime(double eventtime) const override
    {
        return eventtime - t0;
    }
    int64_t clock32ToClock64(uint32_t clock32) const override
    {
        return clock32;
    }
    std::pair<double, double> calibrateClock(double,
                                             double) override
    {
        return {0., kFreq};
    }
};

struct MqFixture {
    explicit MqFixture(bool fileoutput = false)
    {
        if (fileoutput)
            args.debugoutput = std::string("/tmp/mq_debug_out");
        printer = std::make_unique<Printer>(reactor, args);
        printer->addObject("pins", std::make_shared<PrinterPins>());

        fileconfig_ = ConfigFileReader::buildFileconfig(
            "[mcu]\nserial = /tmp/klipper_host_test\n", "test.cfg");
        tracking_ = std::make_shared<ConfigAccessTracking>();
        mcuConfig_ = std::make_unique<ConfigWrapper>(
            printer.get(), &fileconfig_, tracking_, "mcu");

        auto t = std::make_shared<transport::LoopbackTransport>();
        sync_ = std::make_shared<FakeSync>(reactor);
        sync_->t0 = reactor.monotonic();
        mcu_ = std::make_shared<Mcu>(*mcuConfig_, sync_, t);
        printer->addObject("mcu", mcu_);

        mq_ = std::make_unique<MotionQueuing>(*printer);
    }
    ~MqFixture()
    {
        mq_.reset();
        mcu_.reset();
        printer.reset();
    }

    void pump(double seconds)
    {
        const double end = reactor.monotonic() + seconds;
        while (reactor.monotonic() < end)
            reactor.pause(std::min(end, reactor.monotonic() + 0.005));
    }

    Reactor reactor;
    StartArgs args;
    std::unique_ptr<Printer> printer;
    ConfigFile fileconfig_;
    ConfigAccessTrackingPtr tracking_;
    std::unique_ptr<ConfigWrapper> mcuConfig_;
    std::shared_ptr<FakeSync> sync_;
    std::shared_ptr<Mcu> mcu_;
    std::unique_ptr<MotionQueuing> mq_;
};

TEST(MotionQueuingUnit, CtorSelectsPrimaryMcuAndPauseMode)
{
    MqFixture normal;
    EXPECT_TRUE(normal.mq_->canPause());
    EXPECT_EQ(normal.mq_->lastFlushTime(), 0.);

    MqFixture fileout(true);
    EXPECT_FALSE(fileout.mq_->canPause());
}

TEST(MotionQueuingUnit, AllocateTrapqTracksAndWipes)
{
    MqFixture f;
    TrapQ* tq = f.mq_->allocateTrapq();
    ASSERT_EQ(f.mq_->trapqs().size(), 1u);
    EXPECT_EQ(f.mq_->trapqs()[0], tq);

    // Queue a move, then wipe: all moves expire into history. moves()
    // retains the head/tail sentinels, so only the sentinels remain.
    tq->append(0., 0., 1.0, 0.,
               0., 0., 0., 1., 0., 0.,
               10., 10., 0.);
    f.mq_->wipeTrapq(tq);
    EXPECT_EQ(tq->moves().size(), 2u);
    EXPECT_FALSE(tq->history().empty());
}

TEST(MotionQueuingUnit, SyncEmitterAllocationSharesStepperSync)
{
    MqFixture f;
    auto* se1 = f.mq_->allocateSyncEmitter(*f.mcu_, "stepper extruder", true);
    auto* se2 = f.mq_->allocateSyncEmitter(*f.mcu_, "stepper x", true);
    auto* se3 = f.mq_->allocateSyncEmitter(*f.mcu_, "manual stepper", false);

    EXPECT_NE(se1->getStepcompress(), nullptr);
    EXPECT_NE(se2->getStepcompress(), nullptr);
    EXPECT_EQ(se3->getStepcompress(), nullptr);
    // Both emitters share the single per-mcu steppersync.
    EXPECT_EQ(f.mq_->steppersyncmgr().syncs().size(), 1u);
    EXPECT_EQ(f.mq_->steppersyncmgr().syncs()[0]->emitters().size(), 3u);
}

TEST(MotionQueuingUnit, NoteMovequeueActivityUpdatesNeedTimes)
{
    MqFixture f;
    f.mq_->noteMcuMovequeueActivity(5.0);
    // Upstream adds kin_flush_delay to mq_time before updating BOTH need
    // times, so the flush time carries the delay too.
    EXPECT_DOUBLE_EQ(f.mq_->needFlushTime(),
                     5.0 + f.mq_->getKinFlushDelay());
    EXPECT_DOUBLE_EQ(f.mq_->needStepGenTime(),
                     5.0 + f.mq_->getKinFlushDelay());

    // Non-stepgen activity only updates the flush time.
    f.mq_->noteMcuMovequeueActivity(9.0, false);
    EXPECT_DOUBLE_EQ(f.mq_->needFlushTime(), 9.0);
    EXPECT_DOUBLE_EQ(f.mq_->needStepGenTime(),
                     5.0 + f.mq_->getKinFlushDelay());

    // Earlier timestamps never decrease the need times.
    f.mq_->noteMcuMovequeueActivity(1.0);
    EXPECT_DOUBLE_EQ(f.mq_->needFlushTime(), 9.0);
}

TEST(MotionQueuingUnit, FlushCallbackOrderAndAdvance)
{
    MqFixture f;
    std::vector<std::string> calls;
    // canAddTrapq callbacks run first (upstream prepends them).
    f.mq_->registerFlushCallback(
        [&](double ft, double sgt) {
            calls.push_back("trapq");
        },
        true);
    const size_t normalId = f.mq_->registerFlushCallback(
        [&](double ft, double sgt) { calls.push_back("normal"); });

    f.mq_->noteMcuMovequeueActivity(1.0);
    auto task = f.mq_->flushAllSteps();
    // awaitFlushTime sleeps until est_print_time >= want - 0.4; the fake
    // sync maps print time == monotonic - t0, so ~0.7s of pumping suffices.
    for (int i = 0; i < 400 && !task.done(); ++i)
        f.pump(0.01);
    ASSERT_TRUE(task.done());
    // The background flush timer also fires during pumping, so callbacks
    // repeat — what matters is the per-flush order: trapq (prepended)
    // always runs before normal.
    ASSERT_GE(calls.size(), 2u);
    EXPECT_EQ(calls[0], "trapq");
    EXPECT_EQ(calls[1], "normal");
    for (size_t i = 2; i + 1 < calls.size(); i += 2) {
        EXPECT_EQ(calls[i], "trapq");
        EXPECT_EQ(calls[i + 1], "normal");
    }
    EXPECT_GT(f.mq_->lastFlushTime(), 0.9);
    EXPECT_GT(f.mq_->lastStepGenTime(), 0.9);

    // Unregister removes only the targeted callback.
    calls.clear();
    f.mq_->unregisterFlushCallback(normalId);
    f.mq_->noteMcuMovequeueActivity(3.0);
    auto task2 = f.mq_->flushAllSteps();
    for (int i = 0; i < 600 && !task2.done(); ++i)
        f.pump(0.01);
    ASSERT_TRUE(task2.done());
    // normalId was unregistered: only trapq callbacks remain.
    ASSERT_FALSE(calls.empty());
    for (const auto& c : calls)
        EXPECT_EQ(c, "trapq");
}

TEST(MotionQueuingUnit, StatsCalibratesAndExpiresHistory)
{
    MqFixture f;
    f.mq_->setupMcuMovequeue(*f.mcu_, nullptr, 4);
    const double t0 = f.sync_->t0;

    auto [ok1, msg1] = f.mq_->stats(t0 + 10.);
    EXPECT_FALSE(ok1);
    EXPECT_TRUE(msg1.empty());
    EXPECT_DOUBLE_EQ(f.mq_->clearHistoryTime(), 0.);

    auto [ok2, msg2] = f.mq_->stats(t0 + 40.);
    EXPECT_FALSE(ok2);
    // est_print_time (40) - MOVE_HISTORY_EXPIRE (30) = 10
    EXPECT_DOUBLE_EQ(f.mq_->clearHistoryTime(), 10.);
}

TEST(MotionQueuingUnit, CheckStepGenerationScanWindows)
{
    MqFixture f;
    // No emitters with kinematics: delay stays at SDS_CHECK_TIME.
    f.mq_->allocateSyncEmitter(*f.mcu_, "stepper x", true);
    f.mq_->checkStepGenerationScanWindows();
    EXPECT_DOUBLE_EQ(f.mq_->getKinFlushDelay(), kSdsCheckTime);
}

TEST(MotionQueuingUnit, CalcStepGenRestart)
{
    MqFixture f;
    // kin_time = max(est + MIN_KIN_TIME, last_step_gen) + kin_flush_delay
    EXPECT_DOUBLE_EQ(f.mq_->calcStepGenRestart(2.0),
                     2.0 + kMinKinTime + kSdsCheckTime);
}

TEST(MotionQueuingUnit, DripUpdateTimeFlushesAndSignals)
{
    MqFixture f;
    DripCompletion dc(f.reactor);
    EXPECT_FALSE(dc.test());
    EXPECT_EQ(f.mq_->checkDripTiming(), std::nullopt);

    auto task = f.mq_->dripUpdateTime(2.0, 2.2, dc);

    // awaitFlushTime must first catch up to start_time - 0.4 print time.
    // Pump ~1.8s of reactor time, then signal completion.
    for (int i = 0; i < 400 && f.sync_->t0 + 1.8 > f.reactor.monotonic();
         ++i)
        f.pump(0.01);
    // The drip should now be inside its segment loop.
    EXPECT_EQ(f.mq_->checkDripTiming(), std::optional<double>(2.0));

    dc.complete();
    EXPECT_TRUE(dc.test());
    for (int i = 0; i < 200 && !task.done(); ++i)
        f.pump(0.01);
    ASSERT_TRUE(task.done());
    EXPECT_EQ(f.mq_->checkDripTiming(), std::nullopt);
    EXPECT_GE(f.mq_->lastStepGenTime(), 2.0);
}

TEST(MotionQueuingUnit, DripCompletionWaitTimeout)
{
    MqFixture f;
    DripCompletion dc(f.reactor);
    auto task = dc.wait(f.reactor.monotonic() + 0.05);
    // Never completed: the wait must time out and return false.
    f.pump(0.2);
    ASSERT_TRUE(task.done());
    EXPECT_FALSE(task.await_resume());
    EXPECT_FALSE(dc.test());
}

TEST(MotionQueuingUnit, DebugFlushHandlerBatchMode)
{
    // fileoutput -> can_pause false -> _flush_handler_debug path.
    MqFixture f(true);
    ASSERT_FALSE(f.mq_->canPause());

    f.mq_->noteMcuMovequeueActivity(3.0);
    // Kick the flush timer and let the debug handler run its batches.
    for (int i = 0; i < 20; ++i)
        f.pump(0.01);

    // faux_time = need_flush - 1.5 = 1.5; batches of 0.25 step-gen time,
    // then a final flush to need_flush + BGFLUSH_EXTRA_TIME = 3.25.
    EXPECT_GE(f.mq_->lastStepGenTime(), 3.25);
    EXPECT_GE(f.mq_->lastFlushTime(), 3.25);
}

} // namespace
