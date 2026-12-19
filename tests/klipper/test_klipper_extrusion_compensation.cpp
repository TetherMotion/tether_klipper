/**
 * @file test_klipper_extrusion_compensation.cpp
 * @brief Klipper-level tests for the non-Newtonian extrusion compensation.
 *
 * Verifies:
 *  - MotionTranslator: power-law model changes E step positions vs linear PA.
 *  - MotionTranslator: default Linear model reproduces classic PA exactly.
 *  - Cross-WLF rheology model LUT paths.
 *  - MotionDispatcher: planner-side feedforward coupling sync.
 *  - ExtrusionFlowTracker records and smooths the per-move flow.
 *
 * (Facade-bound sections — PressureAdvanceObject, heater hook, KlippyInstance
 * config/instance tests — were removed during facade test triage.)
 */

#include <gtest/gtest.h>

#include "tether/klipper/motion/MotionTranslator.hpp"
#include "tether/klipper/motion/MotionDispatcher.hpp"
#include "tether/klipper/motion/ExtrusionFlowTracker.hpp"
#include "tether/motion_planner/MotionPlan.hpp"
#include "tether/control/extrusion/ExtrusionPressureModels.hpp"
#include "tether/control/extrusion/PressureFlowLut.hpp"
#include "tether/control/extrusion/CrossWlfRheology.hpp"

#include <filesystem>
#include <fstream>
#include <memory>
#include <algorithm>

using namespace tether::klipper;

#if TETHER_ENABLE_PRESSURE_ADVANCE

namespace {

/// @brief Build a simple linear extrusion move (X + E move together so the
/// planner generates a real path with E-axis velocity). All 4 axes are given
/// a small motion to work around a motion-planner issue where non-consecutive
/// active axes (e.g., only 0 and 3) get mis-indexed in the NURBS embedding.
MotionPlanner::MotionPlan<4, double> buildExtrusionPlan(
    double eStart, double eEnd, double feedMmMin,
    const MotionPlanner::KinematicLimits<4, double>& limits) {
    MotionPlanner::MotionSegmentList segments;
    MotionPlanner::Vec<4> start{0, 0, 0, eStart};
    // Tiny Y/Z motion (0.001 mm) keeps all axes active without materially
    // changing the E-axis step count.
    MotionPlanner::Vec<4> end{100, 0.001, 0.001, eEnd};
    segments.append(MotionPlanner::MotionSegment::linear(start, end, feedMmMin));
    MotionPlanner::MotionPlanBuilder<4, double> builder(limits);
    return builder.build(segments, feedMmMin);
}

MotionPlanner::KinematicLimits<4, double> defaultLimits() {
    MotionPlanner::KinematicLimits<4, double> lim;
    for (auto& v : lim.axis.maxVelocity) v = 200.0;
    for (auto& a : lim.axis.maxAcceleration) a = 2000.0;
    for (auto& j : lim.axis.maxJerk) j = 20000.0;
    lim.path.maxPathVelocity = 200.0;
    lim.path.maxPathAcceleration = 2000.0;
    return lim;
}

/// @brief Sum the absolute E-axis step count from a translation result.
int64_t totalEAbsSteps(const std::vector<motion::AxisStepSequence>& seqs,
                       uint8_t eOid = 3) {
    int64_t total = 0;
    for (const auto& seq : seqs) {
        if (seq.oid != eOid) continue;
        for (const auto& step : seq.steps) {
            total += static_cast<int64_t>(step.count);
        }
    }
    return total;
}

} // namespace

// ============================================================================
// MotionTranslator: power-law vs linear PA
// ============================================================================

TEST(KlipperExtrusionCompensation, PowerLawChangesEStepsVsLinear) {
    std::array<motion::AxisConfig, 4> configs = {{
        {80.0, false}, {80.0, false}, {80.0, false}, {500.0, false}
    }};
    std::array<uint8_t, 4> oids = {0, 1, 2, 3};
    motion::MotionTranslator<4, double> translator(configs, oids);

    auto plan = buildExtrusionPlan(0.0, 10.0, 300.0, defaultLimits());
    ASSERT_GT(plan.totalDuration(), 0.0) << "Plan has zero duration";

    // Debug: check without PA first.
    motion::PressureAdvanceConfig noCfg;
    noCfg.enabled = false;
    translator.setPressureAdvanceConfig(noCfg);
    auto seqsNone = translator.translate(plan, 180000000, 0.0001, 0);
    int64_t stepsNone = totalEAbsSteps(seqsNone);
    ASSERT_GT(stepsNone, 0) << "No E steps generated even without PA; "
                            << "seqs=" << seqsNone.size();

    // Linear PA baseline.
    motion::PressureAdvanceConfig linCfg;
    linCfg.enabled = true;
    linCfg.model = motion::ExtrusionCompensationModel::Linear;
    linCfg.pressureAdvance = 0.045;
    linCfg.smoothTime = 0.0;
    linCfg.extruderAxis = 3;
    translator.setPressureAdvanceConfig(linCfg);
    auto seqsLin = translator.translate(plan, 180000000, 0.0001, 0);
    const int64_t stepsLin = totalEAbsSteps(seqsLin);

    // Power-law model (n=0.5, K_base chosen to be non-trivial).
    motion::PressureAdvanceConfig plCfg;
    plCfg.enabled = true;
    plCfg.model = motion::ExtrusionCompensationModel::PowerLaw;
    plCfg.powerLawBaseGain = 0.01;
    plCfg.flowIndex = 0.5;
    plCfg.smoothTime = 0.0;
    plCfg.extruderAxis = 3;
    plCfg.maxCompensation = 10.0;
    translator.setPressureAdvanceConfig(plCfg);
    auto seqsPl = translator.translate(plan, 180000000, 0.0001, 0);
    const int64_t stepsPl = totalEAbsSteps(seqsPl);

    // Both should produce steps (the move extrudes 10 mm of filament).
    EXPECT_GT(stepsLin, 0);
    EXPECT_GT(stepsPl, 0);

    // The power-law offset shifts E positions non-linearly during the move,
    // so the step pattern (intervals/counts) should differ from the linear
    // case. With the analytical PA, the total step count may be the same
    // (both models have offset=0 at the start and end where v=0), but the
    // intermediate step distribution differs.
    //
    // Compare the E-axis step sequences: if they are identical, the PA
    // models are not being applied differently.
    // Use findAxisByOid() for safe lookup — translate() skips axes with no
    // steps, so the vector index does not correspond to the axis number.
    const auto* linSeq = motion::findAxisByOid(seqsLin, 3);
    const auto* plSeq = motion::findAxisByOid(seqsPl, 3);
    ASSERT_NE(linSeq, nullptr) << "E-axis not found in linear PA result";
    ASSERT_NE(plSeq, nullptr) << "E-axis not found in power-law PA result";
    // std::ranges::equal handles size mismatch and element comparison
    // without raw indexing — inherently bounds-safe.
    const bool sequencesDiffer = !std::ranges::equal(
        linSeq->steps, plSeq->steps,
        [](const objects::StepCommand& a, const objects::StepCommand& b) {
            return a.interval == b.interval &&
                   a.count == b.count &&
                   a.add == b.add;
        });
    EXPECT_TRUE(sequencesDiffer)
        << "Linear and PowerLaw PA produced identical E-axis step sequences";
}

TEST(KlipperExtrusionCompensation, LinearModelReproducesClassicPA) {
    std::array<motion::AxisConfig, 4> configs = {{
        {80.0, false}, {80.0, false}, {80.0, false}, {500.0, false}
    }};
    std::array<uint8_t, 4> oids = {0, 1, 2, 3};
    motion::MotionTranslator<4, double> translator(configs, oids);
    auto plan = buildExtrusionPlan(0.0, 10.0, 300.0, defaultLimits());
    ASSERT_GT(plan.totalDuration(), 0.0);

    // "Classic" config: model field left at default (Linear), PA=0.045.
    motion::PressureAdvanceConfig classic;
    classic.enabled = true;
    classic.pressureAdvance = 0.045;
    classic.smoothTime = 0.0;
    classic.extruderAxis = 3;
    translator.setPressureAdvanceConfig(classic);
    auto seqsClassic = translator.translate(plan, 180000000, 0.0001, 0);

    // Explicit Linear model.
    motion::PressureAdvanceConfig explicitLin = classic;
    explicitLin.model = motion::ExtrusionCompensationModel::Linear;
    translator.setPressureAdvanceConfig(explicitLin);
    auto seqsExplicit = translator.translate(plan, 180000000, 0.0001, 0);

    EXPECT_EQ(totalEAbsSteps(seqsClassic), totalEAbsSteps(seqsExplicit));
}

TEST(KlipperExtrusionCompensation, CrossWlfModelUsesLut) {
    std::array<motion::AxisConfig, 4> configs = {{
        {80.0, false}, {80.0, false}, {80.0, false}, {500.0, false}
    }};
    std::array<uint8_t, 4> oids = {0, 1, 2, 3};
    motion::MotionTranslator<4, double> translator(configs, oids);

    // Build a small LUT.
    tether::control::extrusion::CrossWlfParams rp;
    tether::control::extrusion::NozzleGeometry g{0.2, 10.0};
    auto lut = std::make_shared<tether::control::extrusion::PressureFlowLut>();
    lut->build(rp, g, {1.0, 2.0, 4.0, 8.0}, {200.0, 220.0, 240.0});

    auto plan = buildExtrusionPlan(0.0, 10.0, 300.0, defaultLimits());
    ASSERT_GT(plan.totalDuration(), 0.0);

    motion::PressureAdvanceConfig cfg;
    cfg.enabled = true;
    cfg.model = motion::ExtrusionCompensationModel::CrossWlf;
    cfg.crossWlfCompressibilityOverArea = 1e-5;
    cfg.meltTempC = 220.0;
    cfg.smoothTime = 0.0;
    cfg.extruderAxis = 3;
    cfg.maxCompensation = 100.0;
    cfg.lut = lut;
    translator.setPressureAdvanceConfig(cfg);
    auto seqs = translator.translate(plan, 180000000, 0.0001, 0);
    EXPECT_GT(totalEAbsSteps(seqs), 0);
}

TEST(KlipperExtrusionCompensation, CrossWlfLazyLutBuild) {
    std::array<motion::AxisConfig, 4> configs = {{
        {80.0, false}, {80.0, false}, {80.0, false}, {500.0, false}
    }};
    std::array<uint8_t, 4> oids = {0, 1, 2, 3};
    motion::MotionTranslator<4, double> translator(configs, oids);

    // No LUT supplied — the translator must build one from the rheology
    // parameters, and both the application side and the planner-side
    // law factory must work off it.
    motion::PressureAdvanceConfig cfg;
    cfg.enabled = true;
    cfg.model = motion::ExtrusionCompensationModel::CrossWlf;
    cfg.crossWlfCompressibilityOverArea = 1e-5;
    cfg.meltTempC = 220.0;
    cfg.smoothTime = 0.0;
    cfg.extruderAxis = 3;
    cfg.maxCompensation = 100.0;
    ASSERT_FALSE(cfg.lut);
    translator.setPressureAdvanceConfig(cfg);

    const auto& eff = translator.pressureAdvanceConfig();
    ASSERT_TRUE(eff.lut);
    ASSERT_FALSE(eff.lut->empty());
    // Grid coverage: the flow axis must extend beyond realistic hotend
    // flow rates so out-of-range clamping is consistent.
    EXPECT_GE(eff.lut->flowAxis().back(), 50.0);
    // Pressure response is monotone in flow and positive.
    EXPECT_GT(eff.lut->pressure(10.0, 220.0), 0.0);
    EXPECT_GT(eff.lut->pressure(20.0, 220.0),
              eff.lut->pressure(10.0, 220.0));

    // Planner-side law factory succeeds on the completed config.
    auto law = motion::buildFeedforwardLaw(eff);
    ASSERT_TRUE(law);
    const auto jet = law->evaluate(5.0);
    EXPECT_TRUE(std::isfinite(jet.f1));
    EXPECT_TRUE(std::isfinite(jet.f2));

    // Application side produces compensation steps with the built LUT.
    auto plan = buildExtrusionPlan(0.0, 10.0, 300.0, defaultLimits());
    ASSERT_GT(plan.totalDuration(), 0.0);
    auto seqs = translator.translate(plan, 180000000, 0.0001, 0);
    EXPECT_GT(totalEAbsSteps(seqs), 0);
}

TEST(KlipperExtrusionCompensation, DisabledModelProducesNoOffset) {
    std::array<motion::AxisConfig, 4> configs = {{
        {80.0, false}, {80.0, false}, {80.0, false}, {500.0, false}
    }};
    std::array<uint8_t, 4> oids = {0, 1, 2, 3};
    motion::MotionTranslator<4, double> translator(configs, oids);
    auto plan = buildExtrusionPlan(0.0, 10.0, 300.0, defaultLimits());
    ASSERT_GT(plan.totalDuration(), 0.0);

    // PowerLaw model with zero gain → no compensation.
    motion::PressureAdvanceConfig cfg;
    cfg.enabled = true;
    cfg.model = motion::ExtrusionCompensationModel::PowerLaw;
    cfg.powerLawBaseGain = 0.0;
    cfg.extruderAxis = 3;
    translator.setPressureAdvanceConfig(cfg);
    auto seqsOff = translator.translate(plan, 180000000, 0.0001, 0);

    // No PA at all.
    motion::PressureAdvanceConfig none;
    none.enabled = false;
    translator.setPressureAdvanceConfig(none);
    auto seqsNone = translator.translate(plan, 180000000, 0.0001, 0);

    EXPECT_EQ(totalEAbsSteps(seqsOff), totalEAbsSteps(seqsNone));
}

// ============================================================================
// ExtrusionFlowTracker
// ============================================================================

TEST(ExtrusionFlowTracker, RecordsAndSmoothsFlow) {
    auto tracker = std::make_shared<motion::ExtrusionFlowTracker>();
    tracker->setFilamentDiameterMm(1.75);
    const double Af = tracker->filamentAreaMm2();
    // v_e = 10 mm/s → Q = 10 * Af
    tracker->setExtruderVelocityMmPerS(10.0, 0.1);
    EXPECT_NEAR(tracker->instantaneousFlowMm3PerS(), 10.0 * Af, 1e-6);
    // Smoothed starts at 0 and moves toward instantaneous.
    EXPECT_GT(tracker->smoothedFlowMm3PerS(), 0.0);
    EXPECT_LT(tracker->smoothedFlowMm3PerS(), tracker->instantaneousFlowMm3PerS());
    // After many updates the smoothed converges to instantaneous.
    for (int i = 0; i < 200; ++i)
        tracker->setExtruderVelocityMmPerS(10.0, 0.1);
    EXPECT_NEAR(tracker->smoothedFlowMm3PerS(), 10.0 * Af, 1e-3);
}

TEST(ExtrusionFlowTracker, ResetZeroesFlow) {
    auto tracker = std::make_shared<motion::ExtrusionFlowTracker>();
    tracker->setExtruderVelocityMmPerS(20.0, 0.1);
    tracker->reset();
    EXPECT_EQ(tracker->instantaneousFlowMm3PerS(), 0.0);
    EXPECT_EQ(tracker->smoothedFlowMm3PerS(), 0.0);
}

// ============================================================================
// MotionDispatcher: planner-side feedforward coupling sync
// ============================================================================

TEST(KlipperDispatcherCoupling, RuntimeEnableSyncsCouplingAndProfiler) {
    motion::MotionDispatcher::Config dcfg;
    dcfg.profilerType = MotionPlanner::ProfilerType::SCurve;
    dcfg.pressureAdvance.enabled = false;
    motion::MotionDispatcher disp(dcfg);

    // Initially: no coupling, caller-configured profiler.
    EXPECT_EQ(disp.activeProfilerType(), MotionPlanner::ProfilerType::SCurve);
    EXPECT_DOUBLE_EQ(disp.activeLimits().axis.velocityFeedforward[3], 0.0);

    // Runtime enable (the SET_PRESSURE_ADVANCE path): coupling engages and
    // the profiler switches to the coupling-aware Pareto planner.
    motion::PressureAdvanceConfig pa;
    pa.enabled = true;
    pa.pressureAdvance = 0.08;
    pa.smoothTime = 0.04;
    disp.setPressureAdvanceConfig(pa);
    EXPECT_EQ(disp.activeProfilerType(),
              MotionPlanner::ProfilerType::ParetoTimeEnergy);
    EXPECT_DOUBLE_EQ(disp.activeLimits().axis.velocityFeedforward[3], 0.08);
    EXPECT_TRUE(disp.activeLimits().axis.feedforwardRequiresOtherAxes[3]);

    // Coefficient updates follow runtime re-tuning.
    pa.pressureAdvance = 0.05;
    disp.setPressureAdvanceConfig(pa);
    EXPECT_DOUBLE_EQ(disp.activeLimits().axis.velocityFeedforward[3], 0.05);

    // Disabling restores the caller-configured profiler and clears coupling.
    pa.enabled = false;
    disp.setPressureAdvanceConfig(pa);
    EXPECT_EQ(disp.activeProfilerType(), MotionPlanner::ProfilerType::SCurve);
    EXPECT_DOUBLE_EQ(disp.activeLimits().axis.velocityFeedforward[3], 0.0);
    EXPECT_FALSE(disp.activeLimits().axis.feedforwardRequiresOtherAxes[3]);

    // Zero coefficient with the enable flag still set does not couple.
    pa.enabled = true;
    pa.pressureAdvance = 0.0;
    disp.setPressureAdvanceConfig(pa);
    EXPECT_EQ(disp.activeProfilerType(), MotionPlanner::ProfilerType::SCurve);
    EXPECT_DOUBLE_EQ(disp.activeLimits().axis.velocityFeedforward[3], 0.0);
}

TEST(KlipperDispatcherCoupling, ConstructionTimeEnableSyncsImmediately) {
    motion::MotionDispatcher::Config dcfg;
    dcfg.profilerType = MotionPlanner::ProfilerType::SCurve;
    dcfg.pressureAdvance.enabled = true;
    dcfg.pressureAdvance.pressureAdvance = 0.06;
    dcfg.pressureAdvance.smoothTime = 0.04;
    motion::MotionDispatcher disp(dcfg);
    EXPECT_EQ(disp.activeProfilerType(),
              MotionPlanner::ProfilerType::ParetoTimeEnergy);
    EXPECT_DOUBLE_EQ(disp.activeLimits().axis.velocityFeedforward[3], 0.06);
}

TEST(KlipperDispatcherCoupling, CoupledMovesStillDispatch) {
    motion::MotionDispatcher::Config dcfg;
    dcfg.profilerType = MotionPlanner::ProfilerType::SCurve;
    for (int i = 0; i < 4; ++i) {
        dcfg.limits.axis.maxVelocity[i] = 200.0;
        dcfg.limits.axis.maxAcceleration[i] = 3000.0;
        dcfg.limits.axis.maxJerk[i] = 15000.0;
    }
    // Real extruder hardware limits (tight enough for coupling to bind).
    dcfg.limits.axis.maxVelocity[3] = 24.0;
    dcfg.limits.axis.maxAcceleration[3] = 120.0;
    dcfg.limits.axis.maxJerk[3] = 500.0;
    dcfg.limits.path.maxPathVelocity = 200.0;
    dcfg.limits.path.maxPathAcceleration = 3000.0;
    dcfg.limits.path.maxPathJerk = 15000.0;
    dcfg.pressureAdvance.enabled = true;
    dcfg.pressureAdvance.pressureAdvance = 0.08;
    dcfg.pressureAdvance.smoothTime = 0.04;

    motion::MotionDispatcher disp(dcfg);
    size_t sequences = 0;
    disp.setSendCallback(
        [&](const std::vector<motion::AxisStepSequence>& seqs) {
            sequences += seqs.size();
            return seqs.size();
        });
    disp.setClockProvider([]() { return 0u; });

    // Print move (X+E): gate open, coupling enforced — must still plan.
    EXPECT_GT(disp.move(50, 0, 0, 5, 100), 0u);
    const size_t afterPrint = sequences;
    EXPECT_GT(afterPrint, 0u);
    // Retraction (E only): gate closed, real per-axis E limits bind.
    EXPECT_GT(disp.move(50, 0, 0, 2, 100), 0u);
    // Travel move (X only): no extrusion at all.
    EXPECT_GT(disp.move(80, 0, 0, 2, 100), 0u);
    EXPECT_GT(sequences, afterPrint);
}

#endif // TETHER_ENABLE_PRESSURE_ADVANCE
