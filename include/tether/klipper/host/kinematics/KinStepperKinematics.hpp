#ifndef TETHER_KLIPPER_HOST_KINEMATICS_KIN_STEPPER_HPP
#define TETHER_KLIPPER_HOST_KINEMATICS_KIN_STEPPER_HPP

// Per-stepper kinematics allocators for the parallel-delta / polar /
// winch / idex kinematics family — port of upstream
// klippy/chelper/kin_{delta,deltesian,rotary_delta,polar,winch,idex}.c
// (pinned Klipper commit).  Each returns a motion::StepperKinematics
// whose calc_position_cb projects a cartesian move coordinate onto the
// stepper's actuator coordinate; the concrete parameter block embeds
// StepperKinematics as its first member (upstream container_of).
//
// Also hosts the mathutil.trilateration port shared by delta, rotary
// delta, and winch forward kinematics.

#include <array>

#include "tether/klipper/motion/IterSolve.hpp"

namespace tether::klipper::host::kinematics {

/// Upstream mathutil.trilateration(sphere_coords, radius2): sphere
/// centers are (x, y, z) triples, radius2 the squared radii.  Returns
/// the XYZ point (upstream returns the lower-z solution).
std::array<double, 3> trilateration(
    const std::array<std::array<double, 3>, 3>& sphereCoords,
    const std::array<double, 3>& radius2);

// -- kin_delta.c -------------------------------------------------------------
motion::StepperKinematics* deltaStepperAlloc(double arm2, double towerX,
                                             double towerY);
void deltaStepperFree(motion::StepperKinematics* sk);

// -- kin_deltesian.c ---------------------------------------------------------
motion::StepperKinematics* deltesianStepperAlloc(double arm2, double armX);
void deltesianStepperFree(motion::StepperKinematics* sk);

// -- kin_rotary_delta.c ------------------------------------------------------
motion::StepperKinematics* rotaryDeltaStepperAlloc(
    double shoulderRadius, double shoulderHeight, double angle,
    double upperArm, double lowerArm);
void rotaryDeltaStepperFree(motion::StepperKinematics* sk);

// -- kin_polar.c -------------------------------------------------------------
/// type 'r' -> radial (arm) stepper, 'a' -> angular (bed) stepper.
motion::StepperKinematics* polarStepperAlloc(char type);
void polarStepperFree(motion::StepperKinematics* sk);

// -- kin_winch.c -------------------------------------------------------------
motion::StepperKinematics* winchStepperAlloc(double anchorX, double anchorY,
                                             double anchorZ);
void winchStepperFree(motion::StepperKinematics* sk);

// -- kin_idex.c --------------------------------------------------------------
motion::StepperKinematics* dualCarriageAlloc();
void dualCarriageFree(motion::StepperKinematics* sk);
/// Wrap @p origSk (must outlive the dual-carriage wrapper).
void dualCarriageSetSk(motion::StepperKinematics* sk,
                       motion::StepperKinematics* origSk);
/// Returns 0 on success, -1 for an invalid axis (upstream parity).
int dualCarriageSetTransform(motion::StepperKinematics* sk, char axis,
                             double scale, double offs);

} // namespace tether::klipper::host::kinematics

#endif // TETHER_KLIPPER_HOST_KINEMATICS_KIN_STEPPER_HPP
