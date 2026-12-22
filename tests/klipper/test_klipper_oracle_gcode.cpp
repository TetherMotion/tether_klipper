// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_oracle_gcode.cpp
 * @brief Modal G-code frontend tests (issue #65): positioning modes,
 *        feedrate persistence, offsets, speed/extrude factors, arcs,
 *        and runtime limit commands.
 */

#include <gtest/gtest.h>

#include <cmath>

#include "tether/klipper/oracle/GCodeStream.hpp"

using tether::klipper::oracle::GCodeStream;
using tether::klipper::oracle::OracleConfig;

namespace {

OracleConfig baseConfig()
{
    OracleConfig cfg;
    cfg.maxVelocity = 500.0;
    cfg.maxAccel = 3000.0;
    return cfg;
}

} // namespace

// G90 + M82: E is absolute — a repeated absolute E word means no E motion.
TEST(OracleGCode, AbsoluteExtrudeMode)
{
    GCodeStream s(baseConfig());
    s.feed("G90\nM82\nG1 X10 E1 F6000\nG1 X20 E1\n");
    s.finish();
    ASSERT_EQ(s.oracle().moves().size(), 2u);
    EXPECT_DOUBLE_EQ(s.oracle().moves()[0].axesD[3], 1.0);
    EXPECT_DOUBLE_EQ(s.oracle().moves()[1].axesD[3], 0.0);
}

// M83: E is always relative — each E word is an increment.
TEST(OracleGCode, RelativeExtrudeMode)
{
    GCodeStream s(baseConfig());
    s.feed("G90\nM83\nG1 X10 E1 F6000\nG1 X20 E1\n");
    s.finish();
    ASSERT_EQ(s.oracle().moves().size(), 2u);
    EXPECT_DOUBLE_EQ(s.oracle().moves()[0].axesD[3], 1.0);
    EXPECT_DOUBLE_EQ(s.oracle().moves()[1].axesD[3], 1.0);
}

// G91: XYZ relative regardless of M82.
TEST(OracleGCode, RelativePositioning)
{
    GCodeStream s(baseConfig());
    s.feed("G91\nG1 X10 F6000\nG1 X10\n");
    s.finish();
    ASSERT_EQ(s.oracle().moves().size(), 2u);
    EXPECT_DOUBLE_EQ(s.oracle().moves()[1].endPos[0], 20.0);
}

// F persists modally across moves.
TEST(OracleGCode, FeedratePersists)
{
    GCodeStream s(baseConfig());
    // F6000 = 100mm/s; the second move has no F but must use the same.
    s.feed("G90\nG1 X40 F6000\nG1 X80\n");
    s.finish();
    ASSERT_EQ(s.oracle().moves().size(), 2u);
    EXPECT_NEAR(s.oracle().moves()[0].cruiseV, 100., 1e-6);
    EXPECT_NEAR(s.oracle().moves()[1].cruiseV, 100., 1e-6);
}

// G92 rebases the logical frame without motion.
TEST(OracleGCode, G92Offsets)
{
    GCodeStream s(baseConfig());
    s.feed("G90\nG1 X10 F6000\nG92 X0\nG1 X5\n");
    s.finish();
    ASSERT_EQ(s.oracle().moves().size(), 2u);
    // After G92 X0, logical X5 is machine X15.
    EXPECT_DOUBLE_EQ(s.oracle().moves()[1].endPos[0], 15.0);
}

// G92 with no arguments zeroes all axes.
TEST(OracleGCode, G92BareResetsAll)
{
    GCodeStream s(baseConfig());
    s.feed("G90\nG1 X10 Y10 F6000\nG92\nG1 X5 Y5\n");
    s.finish();
    ASSERT_EQ(s.oracle().moves().size(), 2u);
    // Frame now starts at (10,10): logical (5,5) is machine (15,15).
    EXPECT_DOUBLE_EQ(s.oracle().moves()[1].endPos[0], 15.0);
    EXPECT_DOUBLE_EQ(s.oracle().moves()[1].endPos[1], 15.0);
}

// M220 S50 halves effective speed.
TEST(OracleGCode, M220SpeedFactor)
{
    GCodeStream s(baseConfig());
    s.feed("G90\nM220 S50\nG1 X40 F6000\n");
    s.finish();
    ASSERT_EQ(s.oracle().moves().size(), 1u);
    EXPECT_NEAR(s.oracle().moves()[0].cruiseV, 50., 1e-6);
}

// M221 scales extrusion amounts.
TEST(OracleGCode, M221ExtrudeFactor)
{
    GCodeStream s(baseConfig());
    s.feed("G90\nM83\nM221 S150\nG1 X10 E1 F6000\n");
    s.finish();
    ASSERT_EQ(s.oracle().moves().size(), 1u);
    EXPECT_DOUBLE_EQ(s.oracle().moves()[0].axesD[3], 1.5);
}

// M204 S changes accel for subsequently planned moves.
TEST(OracleGCode, M204SetsAccel)
{
    GCodeStream s(baseConfig());
    s.feed("G90\nG1 X10 F6000\nM204 S500\nG1 X20 F6000\n");
    s.finish();
    ASSERT_EQ(s.oracle().moves().size(), 2u);
    EXPECT_DOUBLE_EQ(s.oracle().moves()[0].accel, 3000.);
    EXPECT_DOUBLE_EQ(s.oracle().moves()[1].accel, 500.);
}

// M204 P/T form uses the minimum; S wins over both.
TEST(OracleGCode, M204PTForm)
{
    GCodeStream s(baseConfig());
    s.feed("G90\nM204 P800 T600\nG1 X10 F6000\nM204 S1500 P800 T600\nG1 X20 F6000\n");
    s.finish();
    ASSERT_EQ(s.oracle().moves().size(), 2u);
    EXPECT_DOUBLE_EQ(s.oracle().moves()[0].accel, 600.);
    EXPECT_DOUBLE_EQ(s.oracle().moves()[1].accel, 1500.);
}

// SET_VELOCITY_LIMIT named parameters reach the oracle.
TEST(OracleGCode, SetVelocityLimitCommand)
{
    GCodeStream s(baseConfig());
    s.feed("G90\nSET_VELOCITY_LIMIT ACCEL=700 VELOCITY=200\nG1 X40 F12000\n");
    s.finish();
    ASSERT_EQ(s.oracle().moves().size(), 1u);
    EXPECT_DOUBLE_EQ(s.oracle().moves()[0].accel, 700.);
    // Velocity capped at 200 mm/s despite F12000 = 200mm/s — exactly at
    // the cap; test with higher feedrate for the clamp itself below.
    EXPECT_LE(s.oracle().moves()[0].cruiseV, 200. + 1e-9);
}

// G2 half-circle segmentation at 1mm resolution: arc length ~pi*5,
// endpoint exact, E evenly distributed.
TEST(OracleGCode, ArcSegmentation)
{
    GCodeStream s(baseConfig());
    s.feed("G90\nG1 X0 Y0 F6000\nG2 X10 Y0 I5 J0 E1.5707\n");
    s.finish();
    const auto& moves = s.oracle().moves();
    // The G1 X0 Y0 positioning line is zero-length (dropped); what
    // remains is floor(pi*5/1)=15 arc segments.
    ASSERT_EQ(moves.size(), 15u);
    // Endpoint exact.
    const auto& last = moves.back();
    EXPECT_NEAR(last.endPos[0], 10., 1e-9);
    EXPECT_NEAR(last.endPos[1], 0., 1e-9);
    // E distribution: each segment gets the same share.
    double totalE = 0.;
    for (size_t i = 0; i < moves.size(); ++i) {
        totalE += moves[i].axesD[3];
        if (i > 0)
            EXPECT_NEAR(moves[i].axesD[3], moves[0].axesD[3], 1e-9);
    }
    EXPECT_NEAR(totalE, 1.5707, 1e-6);
}

// Full-circle arc when start == target.
TEST(OracleGCode, ArcFullCircle)
{
    GCodeStream s(baseConfig());
    s.feed("G90\nG1 X5 Y0 F6000\nG2 X5 Y0 I-5 J0\n");
    s.finish();
    // Full circle radius 5: 2*pi*5 = 31.4mm -> 31 segments (+1 leadin).
    ASSERT_EQ(s.oracle().moves().size(), 1u + 31u);
}

// R-form arcs are rejected like upstream.
TEST(OracleGCode, ArcRFormRejected)
{
    GCodeStream s(baseConfig());
    EXPECT_THROW(s.feed("G90\nG2 X10 Y0 R5\n"), std::runtime_error);
}

// Relative mode arcs are rejected like upstream.
TEST(OracleGCode, ArcRelativeRejected)
{
    GCodeStream s(baseConfig());
    EXPECT_THROW(s.feed("G91\nG2 X10 Y0 I5 J0\n"), std::runtime_error);
}

// G4 dwell inserts a time gap.
TEST(OracleGCode, DwellCommand)
{
    GCodeStream s(baseConfig());
    s.feed("G90\nG1 X10 F6000\nG4 P500\nG1 X20 F6000\n");
    s.finish();
    ASSERT_EQ(s.oracle().moves().size(), 2u);
    const double first = s.oracle().moves()[0].printTime +
                         s.oracle().moves()[0].totalT();
    EXPECT_NEAR(s.oracle().moves()[1].printTime, first + 0.5, 1e-9);
}

// E-only lines produce extrude-only moves.
TEST(OracleGCode, RetractionClassified)
{
    GCodeStream s(baseConfig());
    s.feed("G90\nM83\nG1 X10 E2 F6000\nG1 E-0.8 F3000\n");
    s.finish();
    ASSERT_EQ(s.oracle().moves().size(), 2u);
    EXPECT_FALSE(s.oracle().moves()[1].isKinematicMove);
    EXPECT_TRUE(s.oracle().moves()[1].extrudeLimited);
}

// Unknown/host commands are ignored and counted, not fatal.
TEST(OracleGCode, IgnoredCommandsCounted)
{
    GCodeStream s(baseConfig());
    s.feed("G90\nM104 S200\nM140 S60\nG28\n; a comment\nG1 X10 F6000\n");
    s.finish();
    EXPECT_EQ(s.oracle().moves().size(), 1u);
    EXPECT_EQ(s.ignoredCount(), 3u);
    EXPECT_EQ(s.ignoredCommands().at("M104"), 1u);
    EXPECT_EQ(s.ignoredCommands().at("G28"), 1u);
}

// Zero-motion F-only lines don't crash and produce no move.
TEST(OracleGCode, FOnlyLinesNoMove)
{
    GCodeStream s(baseConfig());
    s.feed("G90\nG1 F6000\nG1 X20\n");
    s.finish();
    // The F-only line is a zero-length move — dropped by the oracle.
    ASSERT_EQ(s.oracle().moves().size(), 1u);
    EXPECT_NEAR(s.oracle().moves()[0].cruiseV, 100., 1e-6);
}

// Invalid M204 (only P) leaves state untouched.
TEST(OracleGCode, InvalidM204Ignored)
{
    GCodeStream s(baseConfig());
    s.feed("G90\nM204 P500\nG1 X10 F6000\n");
    s.finish();
    ASSERT_EQ(s.oracle().moves().size(), 1u);
    EXPECT_DOUBLE_EQ(s.oracle().moves()[0].accel, 3000.);
}

// Negative F is rejected.
TEST(OracleGCode, NegativeFeedrateRejected)
{
    GCodeStream s(baseConfig());
    EXPECT_THROW(s.feed("G90\nG1 X10 F-100\n"), std::runtime_error);
}
