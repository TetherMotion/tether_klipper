/**
 * @file MotionIRExport.hpp
 * @brief Bridge from Tether motion plans to TMIR compiler inputs.
 *
 * @details
 * Header-only adapter (same pattern as `MotionPlanGCodeExport.hpp`): it
 * is instantiated only in downstream targets linking both
 * `tether_export` and the planner, keeping the compiled libraries
 * dependency-clean.
 *
 * The adapter produces exact `IrChannelSource` functors for:
 *
 * - **Cartesian channels** — per-axis position/velocity sampled from a
 *   `MotionPlan` (`evaluateAt`), i.e. the finished, constraint-resolved
 *   trajectory including the coupled slowdown that extruder-acceleration
 *   limits imposed on the path.
 *
 * - **Extruder channels** — filament position/velocity sampled from an
 *   `ExtrusionTrajectory`, either raw volumetric or with linear pressure
 *   advance baked in. The compensated forms are analytically exact:
 *
 *       E(t) = e_raw(t) + PA·v_e(t)     position
 *       V(t) = v_e(t)   + PA·a_e(t)     velocity
 *
 *   Smoothed / non-linear compensation models (power-law, Cross-WLF)
 *   have mathematically well-defined derivative chains but are not yet
 *   wired here — export those as raw extrusion or extend this adapter.
 *
 * ## Multi-extruder model
 *
 * The channel table is static per document: XYZ plus one channel per
 * configured extruder (E0, E1, ...), matching Klipper's `[extruder]`
 * sections. Each print move involves exactly one active extruder; the
 * caller includes only that extruder's channel in the block input.
 * Tool changes are non-motion commands in the annotated G-code stream
 * and never appear inside blocks, so per-block single-extruder coverage
 * is exact. Filament positions of different extruders are independent
 * cumulative axes — precisely Klipper's own model, where each extruder
 * stepper tracks its own position.
 *
 * ## Usage
 *
 * ```cpp
 * IrExtrusionEvaluator<3> eval(traj);          // fast, prefix-summed
 * IrBlockInput in;
 * in.id = blockId;
 * in.duration = plan.totalDuration();
 * in.channels.resize(4);
 * in.channels[0] = irCartesianChannelSource(plan, 0);   // X
 * in.channels[1] = irCartesianChannelSource(plan, 1);   // Y
 * in.channels[2] = irCartesianChannelSource(plan, 2);   // Z
 * in.channels[3] = irLinearCompensatedExtruderSource(eval, pa);
 * ```
 */
#pragma once

#include "tether/export/MotionIR.hpp"
#include "tether/export/MotionIRCompiler.hpp"

#include "tether/motion_planner/MotionPlan.hpp"
#include "tether/motion_planner/analytical/extrusion/AnalyticalExtrusionTypes.hpp"

#include <algorithm>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace tether::klipper::motion {

// ============================================================================
// Fast extrusion evaluator (prefix-summed, O(log n) per query)
// ============================================================================

/**
 * @brief Exact evaluator over an `ExtrusionTrajectory` with precomputed
 * cumulative filament offsets.
 *
 * `ExtrusionTrajectory::extruderPositionAtTime` re-accumulates all
 * preceding arcs per query — O(n) per call and therefore quadratic over
 * a compilation pass. This evaluator precomputes the cumulative sum
 * once and answers position/velocity/acceleration queries by binary
 * search in O(log n). It borrows the trajectory; the trajectory (and
 * its WSS) must outlive the evaluator.
 */
template <std::size_t Dim, typename T = double>
class IrExtrusionEvaluator {
public:
    using Traj = MotionPlanner::analytical::extrusion::ExtrusionTrajectory<Dim, T>;

    explicit IrExtrusionEvaluator(const Traj& traj) : traj_(&traj) {
        const auto& arcs = traj_->arcs();
        prefixE_.reserve(arcs.size() + 1);
        prefixE_.push_back(0.0);
        for (const auto& a : arcs)
            prefixE_.push_back(prefixE_.back()
                               + a.extrusionRatio * a.arc.length());
    }

    /** @brief Total filament consumed over the trajectory [mm]. */
    double totalExtruded() const { return prefixE_.back(); }

    /** @brief Cumulative raw filament position at time t [mm]. */
    double position(double t) const {
        const auto& arcs = traj_->arcs();
        if (arcs.empty()) return 0.0;
        const std::size_t idx = traj_->findArc(t);
        const auto& a = arcs[idx];
        const double tau = std::clamp(t - a.t0, 0.0, a.duration);
        return prefixE_[idx] + a.extruderVelocityIntegral(tau);
    }

    /** @brief Raw extruder velocity at time t [mm/s]. */
    double velocity(double t) const {
        return traj_->extruderVelocityAtTime(t);
    }

    /** @brief Raw extruder acceleration at time t [mm/s²]. */
    double acceleration(double t) const {
        const auto& arcs = traj_->arcs();
        if (arcs.empty()) return 0.0;
        const std::size_t idx = traj_->findArc(t);
        const auto& a = arcs[idx];
        const double tau = std::clamp(t - a.t0, 0.0, a.duration);
        return a.extrusionRatio * a.pathAcceleration(tau);
    }

private:
    const Traj* traj_;
    std::vector<double> prefixE_;
};

// ============================================================================
// Channel table construction
// ============================================================================

/**
 * @brief Build the standard TMIR channel table: X/Y/Z plus E0..E(n-1).
 * @param extruderCount Number of extruder channels (≥ 1 recommended;
 *        0 yields a travel-only machine table).
 * @param cartesianCount Number of cartesian axes (typically 3).
 * @return Channel table for `irCompileDocument`.
 */
inline std::vector<GCodeExport::IrChannelInfo> irStandardChannelTable(
    std::size_t cartesianCount = 3, std::size_t extruderCount = 1) {
    static const char* xyz[] = {"X", "Y", "Z"};
    std::vector<GCodeExport::IrChannelInfo> channels;
    for (std::size_t i = 0; i < cartesianCount; ++i) {
        GCodeExport::IrChannelInfo info;
        info.name = i < 3 ? xyz[i] : ("C" + std::to_string(i));
        info.kind = GCodeExport::IrChannelKind::Cartesian;
        channels.push_back(info);
    }
    for (std::size_t e = 0; e < extruderCount; ++e) {
        GCodeExport::IrChannelInfo info;
        info.name = "E" + std::to_string(e);
        info.kind = GCodeExport::IrChannelKind::Extruder;
        channels.push_back(info);
    }
    return channels;
}

// ============================================================================
// Cartesian channel sources
// ============================================================================

/**
 * @brief Exact per-axis source over a motion plan.
 *
 * Position and velocity are components of the plan's evaluated state —
 * the constraint-resolved trajectory exactly as planned, including any
 * coupled slowdown imposed by extruder or per-axis limits.
 *
 * The plan must outlive the returned functors.
 *
 * @param plan     Motion plan (time-domain evaluation).
 * @param axis     Cartesian axis index (< Dim).
 * @return Source functors of plan-local time.
 */
template <std::size_t Dim, typename T = double>
GCodeExport::IrChannelSource irCartesianChannelSource(
    const MotionPlanner::MotionPlan<Dim, T>& plan, std::size_t axis) {
    GCodeExport::IrChannelSource source;
    source.position = [&plan, axis](double t) {
        return static_cast<double>(plan.evaluateAt(static_cast<T>(t)).position[axis]);
    };
    source.velocity = [&plan, axis](double t) {
        return static_cast<double>(plan.evaluateAt(static_cast<T>(t)).velocity[axis]);
    };
    return source;
}

// ============================================================================
// Extruder channel sources
// ============================================================================

/**
 * @brief Raw volumetric extrusion source (no pressure advance).
 *
 * Filament position is the pure kinematic extrusion — what the G-code
 * E axis literally commands. Use for travel-only accuracy checks, for
 * machines applying compensation downstream, or as the baseline
 * reference. The document must then be exported with
 * `compensatedExtrusion = false`.
 *
 * The evaluator must outlive the returned functors.
 */
template <std::size_t Dim, typename T = double>
GCodeExport::IrChannelSource irRawExtruderSource(
    const IrExtrusionEvaluator<Dim, T>& eval) {
    GCodeExport::IrChannelSource source;
    source.position = [&eval](double t) { return eval.position(t); };
    source.velocity = [&eval](double t) { return eval.velocity(t); };
    return source;
}

/**
 * @brief Linear-pressure-advance compensated extrusion source.
 *
 * Exact analytic composition:
 *
 *   position(t) = e_raw(t) + PA · v_e(t)
 *   velocity(t) = v_e(t)   + PA · a_e(t)
 *
 * This is the classic Klipper pressure-advance law resolved into the
 * filament motion itself — an executor consuming this channel must run
 * with its own pressure advance disabled. Export with
 * `compensatedExtrusion = true`.
 *
 * Note the position offset does not vanish at rest-to-rest boundaries
 * in general: PA·v_e is zero exactly at rest, so block chaining at rest
 * is consistent — but mid-motion chain points must come from the same
 * compensated stream on both sides.
 *
 * The evaluator must outlive the returned functors.
 */
template <std::size_t Dim, typename T = double>
GCodeExport::IrChannelSource irLinearCompensatedExtruderSource(
    const IrExtrusionEvaluator<Dim, T>& eval, double pressureAdvance) {
    GCodeExport::IrChannelSource source;
    source.position = [&eval, pressureAdvance](double t) {
        return eval.position(t) + pressureAdvance * eval.velocity(t);
    };
    source.velocity = [&eval, pressureAdvance](double t) {
        return eval.velocity(t) + pressureAdvance * eval.acceleration(t);
    };
    return source;
}

} // namespace tether::klipper::motion
