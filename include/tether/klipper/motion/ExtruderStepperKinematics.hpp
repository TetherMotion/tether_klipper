#pragma once

/**
 * @file ExtruderStepperKinematics.hpp
 * @brief Port of klippy/chelper/kin_extruder.c — the E-axis stepper
 *        kinematics with pressure-advance (PA) support.
 *
 * Without pressure advance the extruder stepper position is
 *     extruder_position(t) = nominal_position(t)
 * With PA enabled, additional filament is pushed during acceleration
 * (and retracted during deceleration):
 *     pa_position(t) = nominal_position(t)
 *                     + pressure_advance * nominal_velocity(t)
 * which is then "smoothed" with a triangular weighted average over
 * smooth_time (see upstream kin_extruder.c for the math).
 */

#include <list>

#include "tether/klipper/motion/IterSolve.hpp"
#include "tether/klipper/motion/TrapQ.hpp"

namespace tether::klipper::motion {

/// One pressure-advance parameter change (upstream `struct pa_params`).
struct PaParams {
    double pressureAdvance = 0.;
    double activePrintTime = 0.;
};

/// Upstream `struct extruder_stepper` — extends stepper_kinematics with
/// the PA parameter history and smoothing state.
struct ExtruderStepperKinematics : StepperKinematics {
    /// PA parameter history; front() is the permanent anchor entry
    /// (pressure_advance = 0, active_print_time = 0) installed by
    /// extruderStepperAlloc, matching upstream list_init + first entry.
    std::list<PaParams> paList;
    double halfSmoothTime = 0.;
    double invHalfSmoothTime2 = 0.;
};

/// Upstream extruder_stepper_alloc: allocate an E-axis kinematics
/// (active_flags = AF_X — the E "axis" is trapq x).
ExtruderStepperKinematics* extruderStepperAlloc();
/// Upstream extruder_stepper_free.
void extruderStepperFree(StepperKinematics* sk);

/// Upstream extruder_set_pressure_advance.
void extruderSetPressureAdvance(StepperKinematics* sk, double printTime,
                                double pressureAdvance,
                                double smoothTime);

} // namespace tether::klipper::motion
