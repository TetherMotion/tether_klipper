// Tests for the IterSolve port (upstream itersolve.c + kin_cartesian.c).

#include <gtest/gtest.h>

#include <deque>

#include "tether/klipper/motion/IterSolve.hpp"
#include "tether/klipper/motion/StepCompress.hpp"
#include "tether/klipper/motion/TrapQ.hpp"

using namespace tether::klipper::motion;

namespace {

constexpr uint32_t kQueueStepMsgid = 100;
constexpr uint32_t kSetDirMsgid = 101;
constexpr double kFreq = 1.0e6;

struct Fixture {
    std::deque<QueuedStepMessage> mq;
    StepCompress sc{&mq};
    TrapQ tq;
    StepperKinematics* skX = nullptr;
    StepperKinematics* skY = nullptr;

    Fixture()
    {
        sc.fill(7, 50, kQueueStepMsgid, kSetDirMsgid);
        sc.setTime(0., kFreq);
        skX = cartesianStepperAlloc('x');
        skY = cartesianStepperAlloc('y');
        itersolveSetTrapq(*skX, &tq, 0.05);
        itersolveSetTrapq(*skY, &tq, 0.05);
        itersolveSetPosition(*skX, 0., 0., 0.);
        itersolveSetPosition(*skY, 0., 0., 0.);
    }
    ~Fixture()
    {
        cartesianStepperFree(skX);
        cartesianStepperFree(skY);
    }

    /// Append a constant-velocity X move of `distMm` over `durSec`.
    void xMove(double t0, double durSec, double distMm)
    {
        const double v = distMm / durSec;
        tq.append(t0, 0., durSec, 0.,
                  0., 0., 0., 1., 0., 0.,
                  v, v, 0.);
        tq.checkSentinels();
    }
};

TEST(IterSolveUnit, CartesianAllocAndAxisFlags)
{
    Fixture f;
    EXPECT_EQ(f.skX->activeFlags, kAfX);
    EXPECT_EQ(f.skY->activeFlags, kAfY);
    EXPECT_TRUE(itersolveIsActiveAxis(*f.skX, 'x'));
    EXPECT_FALSE(itersolveIsActiveAxis(*f.skX, 'y'));
    EXPECT_FALSE(itersolveIsActiveAxis(*f.skX, 'w'));
    EXPECT_DOUBLE_EQ(itersolveGetCommandedPos(*f.skX), 0.);
}

TEST(IterSolveUnit, CheckActiveFindsMoveStart)
{
    Fixture f;
    f.xMove(0.25, 1.0, 10.);
    // X move is active for skX but not skY (axes_r.y == 0).
    EXPECT_DOUBLE_EQ(itersolveCheckActive(*f.skX, 2.0), 0.25);
    EXPECT_DOUBLE_EQ(itersolveCheckActive(*f.skY, 2.0), 0.);
}

TEST(IterSolveUnit, ConstantVelocityGeneratesExpectedSteps)
{
    Fixture f;
    // 10mm at 10mm/s over 1s, step_dist 0.05 -> ~200 steps.
    f.xMove(0., 1.0, 10.);

    ASSERT_EQ(itersolveGenerateSteps(*f.skX, f.sc, 1.0), 0);
    ASSERT_EQ(f.sc.flush(UINT64_MAX), 0);

    // Count total steps from compressed history.
    PullHistorySteps hist[16];
    const int n = f.sc.extractOld(hist, 16, 0, UINT64_MAX);
    ASSERT_GE(n, 1);
    int total = 0;
    for (int i = 0; i < n; ++i)
        total += std::abs(hist[i].stepCount);
    EXPECT_NEAR(total, 200, 3);

    // commanded_pos advanced by ~10mm worth of half-steps.
    EXPECT_NEAR(itersolveGetCommandedPos(*f.skX), 10.0, 0.1);
}

TEST(IterSolveUnit, YMoveDoesNotStepX)
{
    Fixture f;
    // Move along Y only: axes_r=(0,1,0).
    const double v = 10.0;
    f.tq.append(0., 0., 1.0, 0., 0., 0., 0., 0., 1., 0., v, v, 0.);
    f.tq.checkSentinels();

    ASSERT_EQ(itersolveGenerateSteps(*f.skX, f.sc, 1.0), 0);
    ASSERT_EQ(f.sc.flush(UINT64_MAX), 0);

    PullHistorySteps hist[16];
    const int n = f.sc.extractOld(hist, 16, 0, UINT64_MAX);
    int total = 0;
    for (int i = 0; i < n; ++i)
        total += std::abs(hist[i].stepCount);
    EXPECT_EQ(total, 0);
}

TEST(IterSolveUnit, StepTimesAreMonotonic)
{
    Fixture f;
    f.xMove(0., 1.0, 10.);
    ASSERT_EQ(itersolveGenerateSteps(*f.skX, f.sc, 1.0), 0);
    ASSERT_EQ(f.sc.flush(UINT64_MAX), 0);

    // history entries are newest-first; check clocks increase forward
    // in time by scanning firstClock ordering of queue_step messages.
    uint64_t prev = 0;
    bool first = true;
    for (const auto& m : f.mq) {
        if (m.msgid != kQueueStepMsgid)
            continue;
        // minClock/reqClock gate to last_step_clock before the move.
        if (!first)
            EXPECT_GE(m.reqClock, prev);
        prev = m.reqClock;
        first = false;
    }
}

TEST(IterSolveUnit, CalcPositionFromCoordCartesian)
{
    Fixture f;
    EXPECT_DOUBLE_EQ(itersolveCalcPositionFromCoord(*f.skX, 3.5, 9., 1.),
                     3.5);
    EXPECT_DOUBLE_EQ(itersolveCalcPositionFromCoord(*f.skY, 3.5, 9., 1.),
                     9.);
    auto* skZ = cartesianStepperAlloc('z');
    EXPECT_DOUBLE_EQ(itersolveCalcPositionFromCoord(*skZ, 3.5, 9., 1.), 1.);
    cartesianStepperFree(skZ);
}

TEST(IterSolveUnit, SetPositionUpdatesCommanded)
{
    Fixture f;
    itersolveSetPosition(*f.skX, 4., 0., 0.);
    EXPECT_DOUBLE_EQ(itersolveGetCommandedPos(*f.skX), 4.);
}

TEST(IterSolveUnit, FlushWindowPartial)
{
    Fixture f;
    f.xMove(0., 1.0, 10.);
    // Flush only the first half of the move.
    ASSERT_EQ(itersolveGenerateSteps(*f.skX, f.sc, 0.5), 0);
    ASSERT_EQ(f.sc.flush(UINT64_MAX), 0);

    PullHistorySteps hist[16];
    const int n = f.sc.extractOld(hist, 16, 0, UINT64_MAX);
    ASSERT_GE(n, 1);
    int total = 0;
    for (int i = 0; i < n; ++i)
        total += std::abs(hist[i].stepCount);
    EXPECT_NEAR(total, 100, 5);

    // Second flush covers the rest.
    ASSERT_EQ(itersolveGenerateSteps(*f.skX, f.sc, 1.0), 0);
    ASSERT_EQ(f.sc.flush(UINT64_MAX), 0);
    const int n2 = f.sc.extractOld(hist, 16, 0, UINT64_MAX);
    int total2 = 0;
    for (int i = 0; i < n2; ++i)
        total2 += std::abs(hist[i].stepCount);
    EXPECT_NEAR(total2, 200, 5);
}

} // namespace
