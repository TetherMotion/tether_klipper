// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_oracle_planner.cpp
 * @brief Unit tests for the deterministic Klipper planner oracle
 *        (issue #64). Hand-computed behavioral expectations; the
 *        black-box numeric validation against upstream klippy lives in
 *        the differential harness (issue #66).
 */

#include <gtest/gtest.h>

#include <cmath>

#include "tether/klipper/oracle/PlannerOracle.hpp"

using tether::klipper::oracle::OracleConfig;
using tether::klipper::oracle::PlannerOracle;

namespace {

OracleConfig baseConfig()
{
    OracleConfig cfg;
    cfg.maxVelocity = 500.0;
    cfg.maxAccel = 3000.0;
    cfg.squareCornerVelocity = 5.0;
    cfg.minCruiseRatio = 0.5;
    cfg.maxExtrudeOnlyVelocity = 25.0;
    cfg.maxExtrudeOnlyAccel = 500.0;
    return cfg;
}

constexpr std::array<double, 4> operator+(
    const std::array<double, 4>& a, const std::array<double, 4>& b)
{
    return {a[0] + b[0], a[1] + b[1], a[2] + b[2], a[3] + b[3]};
}

} // namespace

// Zero-length moves are dropped entirely (upstream toolhead.move).
TEST(OraclePlanner, ZeroLengthMovesDropped)
{
    PlannerOracle o(baseConfig());
    o.addMove({10, 0, 0, 0}, 100.);
    o.addMove({10, 0, 0, 0}, 100.); // zero length — dropped
    o.flush();
    ASSERT_EQ(o.moves().size(), 1u);
}

// Collinear same-direction segmentation preserves full speed: no
// junction penalty when the direction does not change.
TEST(OraclePlanner, CollinearSegmentsNoSlowdown)
{
    PlannerOracle o(baseConfig());
    o.addMove({10, 0, 0, 0.4}, 150.);
    o.addMove({20, 0, 0, 0.8}, 150.);
    o.flush();
    ASSERT_EQ(o.moves().size(), 2u);
    const auto& m0 = o.moves()[0];
    const auto& m1 = o.moves()[1];
    // Both moves reach full cruise speed; the junction passes it through.
    EXPECT_NEAR(m0.cruiseV, 150., 1e-9);
    EXPECT_NEAR(m0.endV, 150., 1e-9);
    EXPECT_NEAR(m1.startV, 150., 1e-9);
}

// A 90-degree junction at default scv/accel yields exactly the square
// corner velocity when the centripetal terms don't bind: at theta=90°
// the junction-deviation term evaluates to scv^2.
TEST(OraclePlanner, NinetyDegreeJunctionIsScv)
{
    PlannerOracle o(baseConfig());
    o.addMove({20, 0, 0, 0}, 150.);
    o.addMove({20, 20, 0, 0}, 150.);
    o.flush();
    ASSERT_EQ(o.moves().size(), 2u);
    EXPECT_NEAR(o.moves()[0].endV, 5.0, 1e-6);
    EXPECT_NEAR(o.moves()[1].startV, 5.0, 1e-6);
}

// Junction-deviation invariance: halving accel doubles jd, so the
// jd*accel cornering term is unchanged — cornering speed stays at scv.
// This is what makes M204-based accel modulation cheap for corners.
TEST(OraclePlanner, CorneringSpeedInvariantUnderAccelChange)
{
    for (double accel : {3000., 1500., 750.}) {
        OracleConfig cfg = baseConfig();
        cfg.maxAccel = accel;
        PlannerOracle o(cfg);
        o.addMove({20, 0, 0, 0}, 150.);
        o.addMove({20, 20, 0, 0}, 150.);
        o.flush();
        ASSERT_EQ(o.moves().size(), 2u);
        EXPECT_NEAR(o.moves()[0].endV, 5.0, 1e-6)
            << "accel=" << accel;
    }
}

// Accel is captured per move at construction time: a runtime limit
// change affects only subsequently queued moves.
TEST(OraclePlanner, AccelCapturedPerMove)
{
    PlannerOracle o(baseConfig());
    o.addMove({10, 0, 0, 0}, 100.);
    o.setVelocityLimits(std::nullopt, 500., std::nullopt, std::nullopt);
    o.addMove({20, 0, 0, 0}, 100.);
    o.flush();
    ASSERT_EQ(o.moves().size(), 2u);
    EXPECT_DOUBLE_EQ(o.moves()[0].accel, 3000.);
    EXPECT_DOUBLE_EQ(o.moves()[1].accel, 500.);
}

// Pure retraction (E-only) is extrude-only: limited by
// max_extrude_only_velocity/accel, not the toolhead limits.
TEST(OraclePlanner, PureRetractionExtrudeOnlyLimited)
{
    PlannerOracle o(baseConfig());
    // Prime some positive E first so positions stay sane.
    o.addMove({10, 0, 0, 2.0}, 100.);
    std::array<double, 4> pos = {10, 0, 0, -3.0}; // retract 5mm at 50mm/s
    o.addMove(pos, 50.);
    o.flush();
    ASSERT_EQ(o.moves().size(), 2u);
    const auto& ret = o.moves()[1];
    EXPECT_FALSE(ret.isKinematicMove);
    EXPECT_TRUE(ret.extrudeLimited);
    // Velocity limited to 25mm/s despite 50 requested.
    EXPECT_NEAR(ret.eCruiseV, -25., 1e-9);
    // Accel limited to max_extrude_only_accel.
    EXPECT_NEAR(std::abs(ret.eAccel), 500., 1e-9);
}

// Wipe-retraction (negative ratio with XY motion) is also limited via
// limit_speed scaled by 1/|r_e| — upstream applies max_extrude_only_*
// to all negative-ratio moves.
TEST(OraclePlanner, WipeRetractionLimited)
{
    OracleConfig cfg = baseConfig();
    cfg.maxExtrudeOnlyAccel = 100.0; // binds below machine accel here
    PlannerOracle o(cfg);
    o.addMove({10, 0, 0, 0.4}, 100.);
    // 10mm X with -0.8mm E => |r_e| = 0.08, inv = 12.5
    // accel cap = 100 * 12.5 = 1250 < 3000 machine accel.
    o.addMove({20, 0, 0, -0.4}, 100.);
    o.flush();
    ASSERT_EQ(o.moves().size(), 2u);
    const auto& wipe = o.moves()[1];
    EXPECT_TRUE(wipe.extrudeLimited);
    EXPECT_NEAR(wipe.accel, 1250., 1e-6);
}

// Positive-ratio print moves get NO extruder limiting on stock
// Klipper — the gap the certified export closes.
TEST(OraclePlanner, PrintMovesNotExtruderLimited)
{
    PlannerOracle o(baseConfig());
    o.addMove({10, 0, 0, 0.4}, 100.);
    o.flush();
    ASSERT_EQ(o.moves().size(), 1u);
    const auto& m = o.moves()[0];
    EXPECT_FALSE(m.extrudeLimited);
    EXPECT_DOUBLE_EQ(m.accel, 3000.);
}

// instantaneous_corner_velocity limits junctions where the extrusion
// ratio changes: v_max = icv/|diff_r|.
TEST(OraclePlanner, InstantCornerVelocityLimitsRatioChange)
{
    PlannerOracle o(baseConfig());
    // Collinear moves (no geometric junction penalty); ratios 0.04→0.08.
    o.addMove({10, 0, 0, 0.4}, 100.);
    o.addMove({20, 0, 0, 1.2}, 100.);
    o.flush();
    ASSERT_EQ(o.moves().size(), 2u);
    // diff_r = 0.04 => limit = 1/0.04 = 25 mm/s.
    EXPECT_NEAR(o.moves()[0].endV, 25., 1e-6);
    EXPECT_NEAR(o.moves()[1].startV, 25., 1e-6);
}

// Dwell flushes the queue and inserts a motionless time gap; positions
// hold constant across it.
TEST(OraclePlanner, DwellInsertsTimeGap)
{
    PlannerOracle o(baseConfig());
    o.addMove({10, 0, 0, 0}, 100.);
    o.flush();
    const double tAfterFirst = o.totalTime();
    o.dwell(0.5);
    o.addMove({20, 0, 0, 0}, 100.);
    o.flush();
    ASSERT_EQ(o.moves().size(), 2u);
    EXPECT_NEAR(o.moves()[1].printTime, tAfterFirst + 0.5, 1e-9);
    // Position in the middle of the gap is the first move's end.
    EXPECT_NEAR(o.axisPosition(0, tAfterFirst + 0.25), 10., 1e-9);
}

// Moves are contiguous in time: each move starts when the previous ends.
TEST(OraclePlanner, MovesContiguousInTime)
{
    PlannerOracle o(baseConfig());
    o.addMove({10, 0, 0, 0.2}, 100.);
    o.addMove({20, 0, 0, 0.4}, 100.);
    o.addMove({30, 0, 0, 0.6}, 100.);
    o.flush();
    ASSERT_EQ(o.moves().size(), 3u);
    for (size_t i = 1; i < 3; ++i) {
        const auto& prev = o.moves()[i - 1];
        EXPECT_NEAR(o.moves()[i].printTime,
                    prev.printTime + prev.totalT(), 1e-9);
    }
    const auto& last = o.moves().back();
    EXPECT_NEAR(o.totalTime(), last.printTime + last.totalT(), 1e-9);
}

// With PA disabled the physical extruder position equals the nominal.
TEST(OraclePlanner, PhysicalEqualsNominalWithoutPa)
{
    PlannerOracle o(baseConfig());
    o.addMove({10, 0, 0, 0.4}, 100.);
    o.addMove({20, 0, 0, 0.8}, 100.);
    o.flush();
    const double total = o.totalTime();
    for (double t = 0.001; t < total; t += total / 23.) {
        EXPECT_NEAR(o.extruderPhysicalPosition(t), o.axisPosition(3, t),
                    1e-9)
            << "t=" << t;
    }
}

// With PA enabled the physical position deviates during acceleration
// but converges to the same total filament at rest (conservation).
TEST(OraclePlanner, PressureAdvanceDeviatesButConserves)
{
    OracleConfig cfg = baseConfig();
    cfg.pressureAdvance = 0.05;
    cfg.pressureAdvanceSmoothTime = 0.040;
    PlannerOracle o(cfg);
    o.addMove({20, 0, 0, 0.8}, 150.);
    o.flush();
    const double total = o.totalTime();
    // Mid-accel the physical position leads the nominal (PA pushes
    // extra filament early).
    bool sawLead = false;
    for (double t = 0.001; t < total * 0.9; t += 0.001) {
        if (o.extruderPhysicalPosition(t) > o.axisPosition(3, t) + 1e-4) {
            sawLead = true;
            break;
        }
    }
    EXPECT_TRUE(sawLead);
    // At rest after the move, positions coincide (filament conserved).
    const double endPhys = o.extruderPhysicalPosition(total + 0.5);
    EXPECT_NEAR(endPhys, 0.8, 1e-6);
}

// Timeline sampling: mid-move positions match the trapezoid geometry.
TEST(OraclePlanner, SamplingMatchesTrapezoids)
{
    PlannerOracle o(baseConfig());
    o.addMove({40, 0, 0, 0}, 100.);
    o.flush();
    ASSERT_EQ(o.moves().size(), 1u);
    // Sample X position/velocity consistency: integrate velocity
    // numerically and compare final position.
    const double total = o.totalTime();
    double x = 0.;
    constexpr double dt = 1e-4;
    for (double t = 0.; t < total; t += dt)
        x += o.axisVelocity(0, t) * dt;
    EXPECT_NEAR(x, 40., 1e-2);
    // At cruise the velocity hits the feedrate for this long move.
    EXPECT_NEAR(o.axisVelocity(0, total / 2.), 100., 1e-6);
}

// max_extrude_cross_section violations are rejected.
TEST(OraclePlanner, ExcessiveExtrusionRatioRejected)
{
    PlannerOracle o(baseConfig());
    // 1mm XY with 5mm E — absurd ratio, way beyond max_extrude_ratio.
    EXPECT_THROW(o.addMove({1, 0, 0, 5.0}, 10.), std::runtime_error);
}

// setVelocityLimits recomputes junction deviation: cornering speed
// unchanged (documented invariance), but accel phases elongate.
TEST(OraclePlanner, AccelModulationElongatesPhasesNotCorners)
{
    auto runWith = [](double accel) {
        OracleConfig cfg = baseConfig();
        cfg.maxAccel = accel;
        PlannerOracle o(cfg);
        o.addMove({40, 0, 0, 0}, 150.);
        o.flush();
        return o.totalTime();
    };
    const double t3000 = runWith(3000.);
    const double t500 = runWith(500.);
    EXPECT_GT(t500, t3000 * 1.3); // substantial slowdown from accel cap
}

// Lookahead windowing: a long chain of short moves processes
// incrementally but remains contiguous and complete.
TEST(OraclePlanner, LongChainProcessesCompletely)
{
    PlannerOracle o(baseConfig());
    double x = 0.;
    for (int i = 0; i < 200; ++i) {
        x += 0.5;
        o.addMove({x, 0, 0, x * 0.04}, 150.);
    }
    o.flush();
    EXPECT_EQ(o.moves().size(), 200u);
    for (size_t i = 1; i < o.moves().size(); ++i) {
        const auto& prev = o.moves()[i - 1];
        EXPECT_NEAR(o.moves()[i].printTime,
                    prev.printTime + prev.totalT(), 1e-9);
    }
}
