/// @file test_gcode_export_move_parity.cpp
/// @brief Parity between the export execution model and Klipper's
///        `Move::calcJunction` (the authoritative square-corner algebra).
///
/// This is an additional integration test; the export-core tests use
/// independently computed analytical fixture values and do not depend on
/// `tether_klipper`.

#include <gtest/gtest.h>

#include "export/GCodeExecutionModel.hpp"
#include "export/GCodePrimitive.hpp"

#include "tether/klipper/motion/Move.hpp"

#include <cmath>
#include <numbers>
#include <vector>

namespace {

using GCodeExport::ExportedPrimitive;
using GCodeExport::KlipperScvConfig;
using GCodeExport::PrimitiveKind;
using GCodeExport::MotionRole;
using tether::klipper::motion::Move;
using tether::klipper::motion::MoveContext;

ExportedPrimitive exportLine(const tether::motion::RVec& a,
                             const tether::motion::RVec& b,
                             double feedMmPerMin) {
    ExportedPrimitive p;
    p.kind = PrimitiveKind::Line;
    p.role = MotionRole::Feed;
    p.begin = a;
    p.end = b;
    p.feedMmPerMin = feedMmPerMin;
    p.sourceS0 = 0.0;
    p.sourceS1 = p.lengthMm();
    return p;
}

std::vector<double> pos(double x, double y, double z) { return {x, y, z, 0.0}; }

KlipperScvConfig makeConfig(double scv, double accel, double maxVel) {
    KlipperScvConfig cfg;
    cfg.squareCornerVelocityMmPerSec = scv;
    cfg.maxAccelMmPerSec2 = accel;
    cfg.maxVelocityMmPerSec = maxVel;
    cfg.arcResolutionMm = 1.0;
    return cfg;
}

/**
 * Compare the export tie-break helper with `Move::calcJunction` for a pair of
 * straight moves. The Klipper toolhead's junction_deviation is derived from
 * SCV exactly as the export model does.
 */
double klipperMoveJunctionV2(const std::vector<double>& prevStart,
                             const std::vector<double>& prevEnd,
                             const std::vector<double>& nextEnd,
                             double speedMmPerSec, const KlipperScvConfig& cfg) {
    MoveContext ctx;
    ctx.maxVelocity = cfg.maxVelocityMmPerSec;
    ctx.maxAccel = cfg.maxAccelMmPerSec2;
    ctx.junctionDeviation =
        cfg.squareCornerVelocityMmPerSec * cfg.squareCornerVelocityMmPerSec *
        (std::numbers::sqrt2 - 1.0) / cfg.maxAccelMmPerSec2;
    ctx.mcrPseudoAccel = 0.0;

    Move prev(ctx, prevStart, prevEnd, speedMmPerSec);
    Move next(ctx, prevEnd, nextEnd, speedMmPerSec);
    next.calcJunction(prev);
    return next.maxStartV2;
}

double exportJunctionV2(const ExportedPrimitive& prev,
                        const ExportedPrimitive& next, double speed,
                        const KlipperScvConfig& cfg) {
    return GCodeExport::klipperJunctionVelocitySquaredAtCruise(prev, next,
                                                               speed, cfg);
}

} // namespace

TEST(GcodeExportMoveParityTest, NinetyDegreeCornerMatchesCalcJunction) {
    const auto cfg = makeConfig(5.0, 3000.0, 200.0);
    const double speed = 100.0;

    const auto prev = exportLine(tether::motion::RVec{0.0, 0.0, 0.0},
                                 tether::motion::RVec{10.0, 0.0, 0.0}, 6000.0);
    const auto next = exportLine(tether::motion::RVec{10.0, 0.0, 0.0},
                                 tether::motion::RVec{10.0, 10.0, 0.0}, 6000.0);

    const double exportV2 = exportJunctionV2(prev, next, speed, cfg);
    const double klipperV2 =
        klipperMoveJunctionV2(pos(0, 0, 0), pos(10, 0, 0), pos(10, 10, 0),
                              speed, cfg);
    EXPECT_NEAR(exportV2, klipperV2, 1e-9);
    EXPECT_NEAR(exportV2, 25.0, 1e-9);
}

TEST(GcodeExportMoveParityTest, CollinearJunctionMatchesCalcJunction) {
    const auto cfg = makeConfig(5.0, 3000.0, 200.0);
    const double speed = 100.0;

    const auto prev = exportLine(tether::motion::RVec{0.0, 0.0, 0.0},
                                 tether::motion::RVec{10.0, 0.0, 0.0}, 6000.0);
    const auto next = exportLine(tether::motion::RVec{10.0, 0.0, 0.0},
                                 tether::motion::RVec{20.0, 0.0, 0.0}, 6000.0);

    const double exportV2 = exportJunctionV2(prev, next, speed, cfg);
    const double klipperV2 =
        klipperMoveJunctionV2(pos(0, 0, 0), pos(10, 0, 0), pos(20, 0, 0),
                              speed, cfg);
    EXPECT_NEAR(exportV2, klipperV2, 1e-9);
    EXPECT_NEAR(exportV2, speed * speed, 1e-9);
}

TEST(GcodeExportMoveParityTest, ReversalMatchesCalcJunction) {
    const auto cfg = makeConfig(5.0, 3000.0, 200.0);
    const double speed = 100.0;

    const auto prev = exportLine(tether::motion::RVec{0.0, 0.0, 0.0},
                                 tether::motion::RVec{10.0, 0.0, 0.0}, 6000.0);
    const auto next = exportLine(tether::motion::RVec{10.0, 0.0, 0.0},
                                 tether::motion::RVec{0.0, 0.0, 0.0}, 6000.0);

    const double exportV2 = exportJunctionV2(prev, next, speed, cfg);
    const double klipperV2 =
        klipperMoveJunctionV2(pos(0, 0, 0), pos(10, 0, 0), pos(0, 0, 0),
                              speed, cfg);
    EXPECT_NEAR(exportV2, klipperV2, 1e-9);
    EXPECT_DOUBLE_EQ(exportV2, 0.0);
}

TEST(GcodeExportMoveParityTest, ShortNextMoveMatchesCalcJunction) {
    const auto cfg = makeConfig(1000.0, 3000.0, 200.0);
    const double speed = 100.0;

    const auto prev = exportLine(tether::motion::RVec{0.0, 0.0, 0.0},
                                 tether::motion::RVec{10.0, 0.0, 0.0}, 6000.0);
    const auto next = exportLine(tether::motion::RVec{10.0, 0.0, 0.0},
                                 tether::motion::RVec{10.0, 0.01, 0.0}, 6000.0);

    const double exportV2 = exportJunctionV2(prev, next, speed, cfg);
    const double klipperV2 =
        klipperMoveJunctionV2(pos(0, 0, 0), pos(10, 0, 0), pos(10, 0.01, 0),
                              speed, cfg);
    EXPECT_NEAR(exportV2, klipperV2, 1e-9);
    EXPECT_NEAR(exportV2, 15.0, 1e-9);
}
