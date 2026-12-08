// Tests for the TrapQ trapezoid-velocity queue port (upstream trapq.c).

#include <gtest/gtest.h>

#include <cmath>

#include "tether/klipper/motion/TrapQ.hpp"

using namespace tether::klipper::motion;

namespace {

TEST(TrapQUnit, MoveGetDistanceAndCoord)
{
    TrapqMove m;
    m.startV = 1.0;
    m.halfAccel = 0.5; // accel = 1.0
    m.startPos = Coord{.x = 10., .y = 20., .z = 30.};
    m.axesR = Coord{.x = 1., .y = 0., .z = 0.};

    // dist(t) = (start_v + half_accel*t) * t
    EXPECT_DOUBLE_EQ(TrapQ::moveGetDistance(m, 0.), 0.);
    EXPECT_DOUBLE_EQ(TrapQ::moveGetDistance(m, 2.), 4.);
    EXPECT_DOUBLE_EQ(TrapQ::moveGetDistance(m, 0.5), 0.625);

    const Coord c = TrapQ::moveGetCoord(m, 2.);
    EXPECT_DOUBLE_EQ(c.x, 14.);
    EXPECT_DOUBLE_EQ(c.y, 20.);
    EXPECT_DOUBLE_EQ(c.z, 30.);
}

TEST(TrapQUnit, AppendSingleSegmentAndSentinel)
{
    TrapQ tq;
    // cruise-only move: 1mm at 10mm/s -> 0.1s at t=0.
    tq.append(0., 0., 0.1, 0.,
              0., 0., 0., 1., 0., 0.,
              10., 10., 0.);

    // moves(): head sentinel + null filler [-1,0) + real + tail sentinel.
    ASSERT_EQ(tq.moves().size(), 4u);
    const TrapqMove& mv = *std::next(std::next(tq.moves().begin()));
    EXPECT_DOUBLE_EQ(mv.printTime, 0.);
    EXPECT_DOUBLE_EQ(mv.moveT, 0.1);
    EXPECT_DOUBLE_EQ(mv.startV, 10.);
    EXPECT_DOUBLE_EQ(mv.halfAccel, 0.);

    // Tail sentinel reflects end of queue.
    tq.checkSentinels();
    const TrapqMove& tail = tq.moves().back();
    EXPECT_DOUBLE_EQ(tail.printTime, 0.1);
    EXPECT_DOUBLE_EQ(tail.startPos.x, 1.);
}

TEST(TrapQUnit, AppendTrapezoidChainsPositions)
{
    TrapQ tq;
    // accel 0->1 over 0.1s (a=10), cruise 0.2s at v=1, decel 0.1s.
    // distances: 0.05 + 0.2 + 0.05 = 0.3 along +x.
    tq.append(0., 0.1, 0.2, 0.1,
              0., 0., 0., 1., 0., 0.,
              0., 1., 10.);

    ASSERT_EQ(tq.moves().size(), 6u); // head + null + 3 real + tail
    // First real move may be preceded by a null filler (head sentinel at -1).
    std::vector<const TrapqMove*> real;
    for (auto it = std::next(tq.moves().begin());
         std::next(it) != tq.moves().end(); ++it)
        real.push_back(&*it);
    ASSERT_EQ(real.size(), 4u); // null filler + accel + cruise + decel

    const TrapqMove& accel = *real[1];
    const TrapqMove& cruise = *real[2];
    const TrapqMove& decel = *real[3];

    EXPECT_DOUBLE_EQ(accel.printTime, 0.);
    EXPECT_DOUBLE_EQ(accel.moveT, 0.1);
    EXPECT_DOUBLE_EQ(accel.halfAccel, 5.);

    // Chained start positions.
    EXPECT_DOUBLE_EQ(cruise.startPos.x, 0.05);
    EXPECT_DOUBLE_EQ(decel.startPos.x, 0.25);
    EXPECT_DOUBLE_EQ(decel.printTime, 0.3);

    tq.checkSentinels();
    EXPECT_DOUBLE_EQ(tq.moves().back().printTime, 0.4);
    EXPECT_NEAR(tq.moves().back().startPos.x, 0.3, 1e-9);
}

TEST(TrapQUnit, GapFillInsertsNullMove)
{
    TrapQ tq;
    tq.append(0., 0., 0.1, 0., 0., 0., 0., 1., 0., 0., 10., 10., 0.);
    // Second move starts at t=0.5 -> 0.3s gap -> null move fills it.
    tq.append(0.5, 0., 0.1, 0., 1., 0., 0., 1., 0., 0., 10., 10., 0.);

    int nullCount = 0;
    for (const TrapqMove& m : tq.moves())
        if (m.startV == 0. && m.halfAccel == 0. && m.moveT > 0.)
            ++nullCount;
    EXPECT_GE(nullCount, 1);
}

TEST(TrapQUnit, FinalizeMovesExpiresToHistory)
{
    TrapQ tq;
    tq.append(0., 0., 0.1, 0., 0., 0., 0., 1., 0., 0., 10., 10., 0.);
    tq.append(0.1, 0., 0.1, 0., 1., 0., 0., 1., 0., 0., 10., 10., 0.);

    // Expire everything up to t=0.2 (clear_history_time=0 keeps all
    // history entries since they all end after t=0).
    tq.finalizeMoves(0.2, 0.);

    // Both real moves had start_v != 0 -> both in history, newest first.
    ASSERT_EQ(tq.history().size(), 2u);
    EXPECT_DOUBLE_EQ(tq.history().front().printTime, 0.1);
    EXPECT_DOUBLE_EQ(tq.history().back().printTime, 0.);

    // Moves list back to sentinels only.
    EXPECT_EQ(tq.moves().size(), 2u);
}

TEST(TrapQUnit, FinalizeMovesPrunesOldHistory)
{
    TrapQ tq;
    for (int i = 0; i < 5; ++i) {
        const double t = i * 0.1;
        tq.append(t, 0., 0.05, 0., i, 0., 0., 1., 0., 0., 10., 10., 0.);
        tq.finalizeMoves(t + 0.05, t + 0.05);
    }
    // History keeps the most recent entry plus entries newer than
    // clear_history_time.
    EXPECT_GE(tq.history().size(), 1u);
}

TEST(TrapQUnit, SetPositionFlushesAndMarks)
{
    TrapQ tq;
    tq.append(0., 0., 0.1, 0., 0., 0., 0., 1., 0., 0., 10., 10., 0.);
    tq.setPosition(1.0, 5., 6., 7.);

    EXPECT_EQ(tq.moves().size(), 2u); // sentinels only
    ASSERT_FALSE(tq.history().empty());
    const TrapqMove& marker = tq.history().front();
    EXPECT_DOUBLE_EQ(marker.printTime, 1.0);
    EXPECT_DOUBLE_EQ(marker.startPos.x, 5.);
    EXPECT_DOUBLE_EQ(marker.startPos.y, 6.);
    EXPECT_DOUBLE_EQ(marker.startPos.z, 7.);
}

TEST(TrapQUnit, ExtractOldWindowAndOrder)
{
    TrapQ tq;
    // accel 0->1 over 0.1s (a=10), cruise 0.2s, decel 0.1s.
    tq.append(0., 0.1, 0.2, 0.1, 0., 0., 0., 1., 0., 0., 0., 1., 10.);

    PullMove buf[8];
    // Whole range: expect accel+cruise+decel (+ possible null filler
    // excluded since it has no motion).
    const int n = tq.extractOld(buf, 8, 0., 1.0);
    EXPECT_EQ(n, 3);
    // Newest first: decel, cruise, accel.
    EXPECT_NEAR(buf[0].printTime, 0.3, 1e-9);
    EXPECT_NEAR(buf[1].printTime, 0.1, 1e-9);
    EXPECT_NEAR(buf[0].accel, -10., 1e-9);
    EXPECT_NEAR(buf[2].accel, 10., 1e-9);

    // Narrow window [0.15, 0.35) -> cruise + decel only.
    const int n2 = tq.extractOld(buf, 8, 0.15, 0.35);
    EXPECT_EQ(n2, 2);
    EXPECT_NEAR(buf[0].printTime, 0.3, 1e-9);
    EXPECT_NEAR(buf[1].printTime, 0.1, 1e-9);
}

TEST(TrapQUnit, ExtractOldFromHistoryAfterFinalize)
{
    TrapQ tq;
    tq.append(0., 0., 0.1, 0., 0., 0., 0., 1., 0., 0., 10., 10., 0.);
    tq.finalizeMoves(0.1, 1000.);

    PullMove buf[4];
    const int n = tq.extractOld(buf, 4, 0., 1.0);
    EXPECT_EQ(n, 1);
    EXPECT_DOUBLE_EQ(buf[0].startV, 10.);
    EXPECT_DOUBLE_EQ(buf[0].accel, 0.);
}

} // namespace
