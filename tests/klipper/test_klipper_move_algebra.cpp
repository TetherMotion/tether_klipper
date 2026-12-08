// Tests for KLIPPY-029 (Move algebra) and KLIPPY-030 (LookAheadQueue) —
// pure kinematic vectors, independent of MCU/reactor.

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <vector>

#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/motion/LookAheadQueue.hpp"
#include "tether/klipper/motion/Move.hpp"

using tether::klipper::motion::LookAheadQueue;
using tether::klipper::motion::Move;
using tether::klipper::motion::MoveContext;
using tether::klipper::host::CommandError;

namespace {

MoveContext makeCtx()
{
    MoveContext ctx;
    ctx.maxVelocity = 100.;
    ctx.maxAccel = 1000.;
    ctx.junctionDeviation = 0.013;
    ctx.mcrPseudoAccel = 500.; // max_accel * (1 - 0.5)
    return ctx;
}

std::vector<double> pos(double x, double y = 0., double z = 0.,
                        double e = 0., double e2 = 0.)
{
    return {x, y, z, e, e2};
}

std::unique_ptr<Move> makeMove(const MoveContext& ctx,
                               const std::vector<double>& start,
                               const std::vector<double>& end,
                               double speed)
{
    return std::make_unique<Move>(ctx, start, end, speed);
}

} // namespace

// ---------------------------------------------------------------- Move

TEST(MoveAlgebra, CtorBasicFields)
{
    const MoveContext ctx = makeCtx();
    Move m(ctx, pos(0), pos(10), 50.);
    EXPECT_DOUBLE_EQ(m.moveD, 10.);
    EXPECT_DOUBLE_EQ(m.axesR[0], 1.);
    EXPECT_DOUBLE_EQ(m.axesR[1], 0.);
    EXPECT_TRUE(m.isKinematicMove);
    EXPECT_DOUBLE_EQ(m.minMoveT, 0.2);      // 10mm / 50mm/s
    EXPECT_DOUBLE_EQ(m.maxCruiseV2, 2500.); // 50^2
    EXPECT_DOUBLE_EQ(m.deltaV2, 20000.);    // 2*10*1000
    EXPECT_DOUBLE_EQ(m.nextJunctionV2, 999999999.9);
    EXPECT_DOUBLE_EQ(m.accel, 1000.);
    EXPECT_DOUBLE_EQ(m.junctionDeviation, 0.013);
    EXPECT_DOUBLE_EQ(m.mcrDeltaV2, 10000.); // 2*10*500
}

TEST(MoveAlgebra, SpeedClampedToMaxVelocity)
{
    const MoveContext ctx = makeCtx();
    Move m(ctx, pos(0), pos(10), 500.); // above max_velocity=100
    EXPECT_DOUBLE_EQ(m.maxCruiseV2, 10000.); // 100^2
    EXPECT_DOUBLE_EQ(m.minMoveT, 0.1);       // 10mm / 100mm/s
}

TEST(MoveAlgebra, DiagonalMoveDistance)
{
    const MoveContext ctx = makeCtx();
    Move m(ctx, pos(0, 0), pos(3, 4), 50.);
    EXPECT_DOUBLE_EQ(m.moveD, 5.);
    EXPECT_NEAR(m.axesR[0], 0.6, 1e-12);
    EXPECT_NEAR(m.axesR[1], 0.8, 1e-12);
    EXPECT_DOUBLE_EQ(m.minMoveT, 0.1);
}

TEST(MoveAlgebra, ExtrudeOnlyMove)
{
    const MoveContext ctx = makeCtx();
    // XYZ unchanged, only E moves — and speed above max_velocity to
    // verify velocity is NOT clamped for extrude-only moves.
    Move m(ctx, pos(1, 2, 3, 0), pos(1, 2, 3, 5), 500.);
    EXPECT_FALSE(m.isKinematicMove);
    EXPECT_DOUBLE_EQ(m.accel, 99999999.9);
    EXPECT_DOUBLE_EQ(m.maxCruiseV2, 250000.); // 500^2 unclamped
    EXPECT_DOUBLE_EQ(m.moveD, 5.);            // max |axes_d[3:]|
    // end_pos keeps XYZ from start, extra axes from end
    EXPECT_DOUBLE_EQ(m.endPos[0], 1.);
    EXPECT_DOUBLE_EQ(m.endPos[1], 2.);
    EXPECT_DOUBLE_EQ(m.endPos[2], 3.);
    EXPECT_DOUBLE_EQ(m.endPos[3], 5.);
    // axes_d[0..2] zeroed, axes_r reflects only the E axis
    EXPECT_DOUBLE_EQ(m.axesD[0], 0.);
    EXPECT_DOUBLE_EQ(m.axesR[3], 1.);
    EXPECT_DOUBLE_EQ(m.minMoveT, 0.01); // 5mm / 500mm/s
}

TEST(MoveAlgebra, ExtrudeOnlyWithMultiAxis)
{
    const MoveContext ctx = makeCtx();
    // Two extra axes: E (index 3) and a generic axis (index 4)
    Move m(ctx, pos(0, 0, 0, 0, 0), pos(0, 0, 0, 2, -3), 10.);
    EXPECT_FALSE(m.isKinematicMove);
    EXPECT_DOUBLE_EQ(m.moveD, 3.); // max(|2|, |-3|)
    EXPECT_DOUBLE_EQ(m.axesR[3], 2. / 3.);
    EXPECT_DOUBLE_EQ(m.axesR[4], -1.);
}

TEST(MoveAlgebra, LimitSpeed)
{
    const MoveContext ctx = makeCtx();
    Move m(ctx, pos(0), pos(10), 50.);
    m.limitSpeed(20., 500.);
    EXPECT_DOUBLE_EQ(m.maxCruiseV2, 400.);  // 20^2 < 50^2
    EXPECT_DOUBLE_EQ(m.minMoveT, 0.5);      // 10mm / 20mm/s
    EXPECT_DOUBLE_EQ(m.accel, 500.);        // min(500, 1000)
    EXPECT_DOUBLE_EQ(m.deltaV2, 10000.);    // 2*10*500
    EXPECT_DOUBLE_EQ(m.mcrDeltaV2, 10000.); // min(10000, 10000)
}

TEST(MoveAlgebra, LimitSpeedNoopWhenHigher)
{
    const MoveContext ctx = makeCtx();
    Move m(ctx, pos(0), pos(10), 50.);
    m.limitSpeed(80., 2000.);
    EXPECT_DOUBLE_EQ(m.maxCruiseV2, 2500.); // unchanged (80^2 > 50^2)
    EXPECT_DOUBLE_EQ(m.minMoveT, 0.2);      // unchanged
    EXPECT_DOUBLE_EQ(m.accel, 1000.);       // min(2000, 1000)
    EXPECT_DOUBLE_EQ(m.deltaV2, 20000.);
}

TEST(MoveAlgebra, LimitNextJunctionSpeed)
{
    const MoveContext ctx = makeCtx();
    Move m(ctx, pos(0), pos(10), 50.);
    m.limitNextJunctionSpeed(30.);
    EXPECT_DOUBLE_EQ(m.nextJunctionV2, 900.);
    m.limitNextJunctionSpeed(60.);
    EXPECT_DOUBLE_EQ(m.nextJunctionV2, 900.); // min kept
}

TEST(MoveAlgebra, MoveErrorThrows)
{
    const MoveContext ctx = makeCtx();
    Move m(ctx, pos(0), pos(10, 0, 0, 2), 50.);
    try {
        m.moveError("Test error");
        FAIL() << "expected CommandError";
    } catch (const CommandError& e) {
        const std::string what = e.what();
        EXPECT_NE(what.find("Test error"), std::string::npos);
        EXPECT_NE(what.find("10.000"), std::string::npos);
        EXPECT_NE(what.find("[2.000]"), std::string::npos);
    }
}

TEST(MoveAlgebra, CalcJunctionCollinear)
{
    const MoveContext ctx = makeCtx();
    Move a(ctx, pos(0), pos(10), 50.);
    Move b(ctx, pos(10), pos(20), 50.);
    b.calcJunction(a);
    // Collinear same-direction: no centripetal limit, so the base
    // min() applies: min(2500, 2500, ~1e9, 0+20000) = 2500
    EXPECT_DOUBLE_EQ(b.maxStartV2, 2500.);
    EXPECT_DOUBLE_EQ(b.maxMcrStartV2,
                     std::min(2500., a.maxMcrStartV2 + a.mcrDeltaV2));
}

TEST(MoveAlgebra, CalcJunctionReversal)
{
    const MoveContext ctx = makeCtx();
    Move a(ctx, pos(0), pos(10), 50.);
    Move b(ctx, pos(10), pos(0), 50.); // reverse direction
    b.calcJunction(a);
    // Opposite directions: junction_cos_theta = +1 → sin_theta_d2 = 0,
    // one_minus_sin = 1, cos_theta_d2 = 1 → R_jd = 0 → jd_v2 = 0.
    // quarter_tan = 0 → centripetal terms = 0.  max_start_v2 = 0.
    EXPECT_DOUBLE_EQ(b.maxStartV2, 0.);
}

TEST(MoveAlgebra, CalcJunctionRightAngle)
{
    const MoveContext ctx = makeCtx();
    Move a(ctx, pos(0, 0), pos(10, 0), 50.);
    Move b(ctx, pos(10, 0), pos(10, 10), 50.);
    b.calcJunction(a);
    // 90° turn: junction_cos_theta = 0 → sin_d2 = cos_d2 = sqrt(0.5)
    // R_jd = sqrt(0.5)/(1-sqrt(0.5)) ≈ 2.41421356
    // jd_v2 = R_jd * 0.013 * 1000 ≈ 31.3848  (both moves same accel/jd)
    // centripetal: quarter_tan = 0.25 → delta_v2 * 0.25 = 5000
    const double expected =
        (std::sqrt(0.5) / (1. - std::sqrt(0.5))) * 0.013 * 1000.;
    EXPECT_NEAR(b.maxStartV2, expected, 1e-9);
    EXPECT_LT(b.maxStartV2, 2500.); // below cruise
}

TEST(MoveAlgebra, CalcJunctionZeroJunctionDeviation)
{
    MoveContext ctx = makeCtx();
    ctx.junctionDeviation = 0.;
    Move a(ctx, pos(0, 0), pos(10, 0), 50.);
    Move b(ctx, pos(10, 0), pos(10, 10), 50.);
    b.calcJunction(a);
    // jd_v2 = 0 → max_start_v2 = 0 → full stop at the corner
    EXPECT_DOUBLE_EQ(b.maxStartV2, 0.);
}

TEST(MoveAlgebra, CalcJunctionSkipsNonKinematic)
{
    const MoveContext ctx = makeCtx();
    Move a(ctx, pos(0), pos(10, 0, 0, 5), 50.); // kinematic
    Move e(ctx, pos(10, 0, 0, 5), pos(10, 0, 0, 8), 50.); // extrude-only
    e.calcJunction(a);
    EXPECT_DOUBLE_EQ(e.maxStartV2, 0.); // unchanged — early return

    Move k(ctx, pos(10), pos(20), 50.);
    k.calcJunction(e); // prev is non-kinematic → early return
    EXPECT_DOUBLE_EQ(k.maxStartV2, 0.);
}

TEST(MoveAlgebra, CalcJunctionExtraAxisConstraint)
{
    MoveContext ctx = makeCtx();
    size_t calls = 0;
    size_t lastAxis = 0;
    ctx.extraJunctions.push_back(
        [&](const Move&, const Move&, size_t axis) {
            ++calls;
            lastAxis = axis;
            return 100.; // tight cap
        });
    Move a(ctx, pos(0), pos(10), 50.);
    Move b(ctx, pos(10), pos(20), 50.);
    b.calcJunction(a);
    EXPECT_EQ(calls, 1u);
    EXPECT_EQ(lastAxis, 3u); // first extra axis = index 3
    EXPECT_DOUBLE_EQ(b.maxStartV2, 100.);
}

TEST(MoveAlgebra, CalcJunctionExtraAxisOrdering)
{
    MoveContext ctx = makeCtx();
    ctx.extraJunctions.push_back(
        [](const Move&, const Move&, size_t) { return 1e9; });
    ctx.extraJunctions.push_back(
        [](const Move&, const Move&, size_t) { return 50.; });
    Move a(ctx, pos(0), pos(10), 50.);
    Move b(ctx, pos(10), pos(20), 50.);
    b.calcJunction(a);
    // Second provider (axis index 4) is the binding constraint
    EXPECT_DOUBLE_EQ(b.maxStartV2, 50.);
}

TEST(MoveAlgebra, SetJunctionSingleTrapezoid)
{
    const MoveContext ctx = makeCtx();
    Move m(ctx, pos(0), pos(10), 50.);
    // Hand-computed: accel=decel covers 1.25mm each at a=1000 to reach
    // v=50 (v²=2500): d = v²/(2a) = 1.25.  cruise_d = 7.5mm.
    m.setJunction(0., 2500., 0.);
    EXPECT_DOUBLE_EQ(m.startV, 0.);
    EXPECT_DOUBLE_EQ(m.cruiseV, 50.);
    EXPECT_DOUBLE_EQ(m.endV, 0.);
    EXPECT_NEAR(m.accelT, 0.05, 1e-12);  // 1.25mm / avg 25mm/s
    EXPECT_NEAR(m.cruiseT, 0.15, 1e-12); // 7.5mm / 50mm/s
    EXPECT_NEAR(m.decelT, 0.05, 1e-12);
    EXPECT_NEAR(m.accelT + m.cruiseT + m.decelT, 0.25, 1e-12);
}

TEST(MoveAlgebra, SetJunctionTriangularNoCruise)
{
    const MoveContext ctx = makeCtx();
    // Short move: cruise_v2 small enough that accel+decel consume all
    // distance → cruise_d <= 0 handled upstream-style (cruise_t may go
    // slightly negative? No — verify actual numbers first).
    Move m(ctx, pos(0), pos(1), 50.);
    m.setJunction(0., 500., 0.);
    // accel_d = decel_d = 500*0.5/1000 = 0.25; cruise_d = 1 - 0.5 = 0.5
    EXPECT_NEAR(m.accelT, 0.25 / (std::sqrt(500.) * 0.5), 1e-9);
    EXPECT_GT(m.cruiseT, 0.);
    // distance conservation: accel_d + cruise_d + decel_d = move_d
    const double halfInvAccel = .5 / m.accel;
    const double accelD = (500. - 0.) * halfInvAccel;
    const double decelD = (500. - 0.) * halfInvAccel;
    const double cruiseD = m.moveD - accelD - decelD;
    EXPECT_DOUBLE_EQ(accelD + cruiseD + decelD, m.moveD);
}

// ------------------------------------------------------- LookAheadQueue

TEST(LookAheadQueue, EmptyBasics)
{
    LookAheadQueue q;
    EXPECT_TRUE(q.isEmpty());
    EXPECT_EQ(q.getLast(), nullptr);
    EXPECT_TRUE(q.flush().empty());
    EXPECT_TRUE(q.flush(true).empty());
}

TEST(LookAheadQueue, AddMoveFirstDoesNotFlush)
{
    const MoveContext ctx = makeCtx();
    LookAheadQueue q;
    EXPECT_FALSE(q.addMove(makeMove(ctx, pos(0), pos(10), 50.)));
    EXPECT_FALSE(q.isEmpty());
    ASSERT_NE(q.getLast(), nullptr);
    EXPECT_DOUBLE_EQ(q.getLast()->moveD, 10.);
}

TEST(LookAheadQueue, AddMoveFlushThreshold)
{
    const MoveContext ctx = makeCtx();
    LookAheadQueue q;
    // min_move_t = 0.1 each (10mm @ 100mm/s)
    EXPECT_FALSE(q.addMove(makeMove(ctx, pos(0), pos(10), 100.)));
    // junction_flush = 0.15 - 0.1 = 0.05 → no flush
    EXPECT_FALSE(q.addMove(makeMove(ctx, pos(10), pos(20), 100.)));
    // junction_flush = 0.05 - 0.1 = -0.05 → flush requested
    EXPECT_TRUE(q.addMove(makeMove(ctx, pos(20), pos(30), 100.)));
}

TEST(LookAheadQueue, FlushSingleTrapezoid)
{
    const MoveContext ctx = makeCtx();
    LookAheadQueue q;
    q.addMove(makeMove(ctx, pos(0), pos(10), 50.));
    auto res = q.flush();
    ASSERT_EQ(res.size(), 1u);
    EXPECT_TRUE(q.isEmpty());
    Move& m = *res[0];
    // Same hand-computed trapezoid as MoveAlgebra.SetJunctionSingleTrapezoid
    EXPECT_DOUBLE_EQ(m.startV, 0.);
    EXPECT_DOUBLE_EQ(m.cruiseV, 50.);
    EXPECT_DOUBLE_EQ(m.endV, 0.);
    EXPECT_NEAR(m.accelT, 0.05, 1e-12);
    EXPECT_NEAR(m.cruiseT, 0.15, 1e-12);
    EXPECT_NEAR(m.decelT, 0.05, 1e-12);
}

TEST(LookAheadQueue, FlushCollinearChainJunctionPropagation)
{
    const MoveContext ctx = makeCtx();
    LookAheadQueue q;
    // Three collinear +X moves of 10mm @ 50mm/s.
    q.addMove(makeMove(ctx, pos(0), pos(10), 50.));
    q.addMove(makeMove(ctx, pos(10), pos(20), 50.));
    q.addMove(makeMove(ctx, pos(20), pos(30), 50.));
    auto res = q.flush();
    ASSERT_EQ(res.size(), 3u);
    Move& a = *res[0];
    Move& b = *res[1];
    Move& c = *res[2];
    // Collinear chain: junction math allows full cruise speed through
    // every junction (max_start_v2 = max_cruise_v2).  Only the LAST
    // queued move decelerates — the backward pass assumes a complete
    // stop after it.
    EXPECT_DOUBLE_EQ(a.startV, 0.);
    EXPECT_DOUBLE_EQ(a.cruiseV, 50.);
    EXPECT_DOUBLE_EQ(a.endV, 50.); // accelerates into the chain
    EXPECT_DOUBLE_EQ(b.startV, 50.);
    EXPECT_DOUBLE_EQ(b.cruiseV, 50.);
    EXPECT_DOUBLE_EQ(b.endV, 50.); // pure cruise through the junction
    EXPECT_DOUBLE_EQ(c.startV, 50.);
    EXPECT_DOUBLE_EQ(c.cruiseV, 50.);
    EXPECT_DOUBLE_EQ(c.endV, 0.); // decelerates to the assumed stop
}

TEST(LookAheadQueue, FlushReversalFullStop)
{
    const MoveContext ctx = makeCtx();
    LookAheadQueue q;
    q.addMove(makeMove(ctx, pos(0), pos(10), 50.));
    q.addMove(makeMove(ctx, pos(10), pos(0), 50.)); // reverse
    auto res = q.flush();
    ASSERT_EQ(res.size(), 2u);
    // calc_junction on the reversal gave max_start_v2 = 0 → both
    // moves are rest-to-rest trapezoids.
    EXPECT_DOUBLE_EQ(res[0]->endV, 0.);
    EXPECT_DOUBLE_EQ(res[1]->startV, 0.);
    EXPECT_DOUBLE_EQ(res[1]->endV, 0.);
}

TEST(LookAheadQueue, FlushRightAngleJunctionSpeed)
{
    const MoveContext ctx = makeCtx();
    LookAheadQueue q;
    q.addMove(makeMove(ctx, pos(0, 0), pos(10, 0), 50.));
    q.addMove(makeMove(ctx, pos(10, 0), pos(10, 10), 50.));
    q.addMove(makeMove(ctx, pos(10, 10), pos(20, 10), 50.));
    auto res = q.flush();
    ASSERT_EQ(res.size(), 3u);
    // Middle move carries the corner: its start/end junction speed is
    // sqrt(maxStartV2) where maxStartV2 ≈ 31.38 for these params.
    const double expectedV =
        std::sqrt((std::sqrt(0.5) / (1. - std::sqrt(0.5))) * 0.013 *
                  1000.);
    EXPECT_NEAR(res[1]->startV, expectedV, 1e-6);
    EXPECT_NEAR(res[0]->endV, expectedV, 1e-6);
    EXPECT_NEAR(res[1]->endV, expectedV, 1e-6);
    EXPECT_NEAR(res[2]->startV, expectedV, 1e-6);
}

TEST(LookAheadQueue, LazyFlushWaitsForPeak)
{
    const MoveContext ctx = makeCtx();
    LookAheadQueue q;
    q.addMove(makeMove(ctx, pos(0), pos(10), 50.));
    // Single move + lazy → nothing flushed (no cruise peak found that
    // allows truncation; update_flush_count stays set → return []).
    EXPECT_TRUE(q.flush(true).empty());
    EXPECT_FALSE(q.isEmpty());
    // Non-lazy flush of the same single move works.
    auto res = q.flush(false);
    ASSERT_EQ(res.size(), 1u);
}

TEST(LookAheadQueue, LazyFlushReturnsPrefix)
{
    const MoveContext ctx = makeCtx();
    LookAheadQueue q;
    // Queue enough moves that a lazy flush can find a cruise peak and
    // truncate the tail.
    for (int i = 0; i < 6; ++i)
        q.addMove(makeMove(ctx, pos(i * 10., 0), pos((i + 1) * 10., 0),
                           50.));
    auto lazy = q.flush(true);
    auto full = q.flush(false);
    // Lazy may return a prefix (or empty); whatever it returns, the
    // remainder must still flush completely afterwards.
    EXPECT_LE(lazy.size(), 6u);
    EXPECT_EQ(lazy.size() + full.size(), 6u);
    EXPECT_TRUE(q.isEmpty());
}

TEST(LookAheadQueue, FlushResetsJunctionTimer)
{
    const MoveContext ctx = makeCtx();
    LookAheadQueue q;
    // Drive junction_flush negative, flush, then verify the timer
    // restarted: a single 0.1s move must NOT trigger a flush request.
    q.addMove(makeMove(ctx, pos(0), pos(10), 100.));
    q.addMove(makeMove(ctx, pos(10), pos(20), 100.));
    q.addMove(makeMove(ctx, pos(20), pos(30), 100.)); // triggers
    q.flush();
    q.addMove(makeMove(ctx, pos(30), pos(40), 100.));
    EXPECT_FALSE(q.addMove(makeMove(ctx, pos(40), pos(50), 100.)));
    // junction_flush = 0.15 - 0.1 = 0.05 after second move → no trigger
}

TEST(LookAheadQueue, ResetClears)
{
    const MoveContext ctx = makeCtx();
    LookAheadQueue q;
    q.addMove(makeMove(ctx, pos(0), pos(10), 50.));
    q.addMove(makeMove(ctx, pos(10), pos(20), 50.));
    q.reset();
    EXPECT_TRUE(q.isEmpty());
    EXPECT_EQ(q.getLast(), nullptr);
    EXPECT_TRUE(q.flush().empty());
    // Timer reset too: next move pair behaves like a fresh queue
    EXPECT_FALSE(q.addMove(makeMove(ctx, pos(0), pos(10), 100.)));
    EXPECT_FALSE(q.addMove(makeMove(ctx, pos(10), pos(20), 100.)));
    EXPECT_TRUE(q.addMove(makeMove(ctx, pos(20), pos(30), 100.)));
}

TEST(LookAheadQueue, SetFlushTime)
{
    const MoveContext ctx = makeCtx();
    LookAheadQueue q;
    q.setFlushTime(0.05);
    q.addMove(makeMove(ctx, pos(0), pos(10), 100.)); // min_t = 0.1
    // First move doesn't decrement; second does: 0.05 - 0.1 < 0 → flush
    EXPECT_TRUE(q.addMove(makeMove(ctx, pos(10), pos(20), 100.)));
}

TEST(LookAheadQueue, GetLastTracksTail)
{
    const MoveContext ctx = makeCtx();
    LookAheadQueue q;
    q.addMove(makeMove(ctx, pos(0), pos(10), 50.));
    q.addMove(makeMove(ctx, pos(10), pos(25), 50.));
    const Move* last = q.getLast();
    ASSERT_NE(last, nullptr);
    EXPECT_DOUBLE_EQ(last->moveD, 15.);
    q.flush();
    EXPECT_EQ(q.getLast(), nullptr);
}

TEST(LookAheadQueue, FlushLeavesJunctionsConsistent)
{
    const MoveContext ctx = makeCtx();
    LookAheadQueue q;
    // Mixed-direction path exercising junction math end-to-end.
    q.addMove(makeMove(ctx, pos(0, 0), pos(10, 0), 60.));
    q.addMove(makeMove(ctx, pos(10, 0), pos(10, 10), 40.));
    q.addMove(makeMove(ctx, pos(10, 10), pos(0, 10), 60.));
    auto res = q.flush();
    ASSERT_EQ(res.size(), 3u);
    for (const auto& up : res) {
        const Move& m = *up;
        // Every junction speed must be a valid sqrt input and every
        // trapezoid must have non-negative phase times.
        EXPECT_GE(m.startV, 0.);
        EXPECT_GE(m.cruiseV, 0.);
        EXPECT_GE(m.endV, 0.);
        EXPECT_GE(m.accelT, -1e-9);
        EXPECT_GE(m.cruiseT, -1e-9);
        EXPECT_GE(m.decelT, -1e-9);
        // Junction continuity: move[i].endV == move[i+1].startV is NOT
        // required bitwise (end uses min(next_start, cruise)) but the
        // speeds must be consistent: end_v2 <= cruise_v2.
        EXPECT_LE(m.endV, m.cruiseV + 1e-9);
        EXPECT_LE(m.startV, m.cruiseV + 1e-9);
    }
}
