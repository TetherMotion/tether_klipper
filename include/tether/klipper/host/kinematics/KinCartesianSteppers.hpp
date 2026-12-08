#ifndef TETHER_KLIPPER_HOST_KINEMATICS_KIN_CARTESIAN_STEPPERS_HPP
#define TETHER_KLIPPER_HOST_KINEMATICS_KIN_CARTESIAN_STEPPERS_HPP

// Per-stepper kinematics allocators for the cartesian-family kinematics —
// port of upstream klippy/chelper/kin_corexy.c, kin_corexz.c, and
// kin_generic.c (pinned Klipper commit).  Each returns a
// motion::StepperKinematics whose calc_position_cb projects a cartesian
// move coordinate onto the stepper's actuator coordinate; the generic
// cartesian parameter block embeds StepperKinematics as its first member
// (upstream container_of).

#include "tether/klipper/motion/IterSolve.hpp"

namespace tether::klipper::host::kinematics {

// -- kin_corexy.c ------------------------------------------------------------
/// type '+' -> x + y, '-' -> x - y (upstream corexy_stepper_alloc).
motion::StepperKinematics* corexyStepperAlloc(char type);
void corexyStepperFree(motion::StepperKinematics* sk);

// -- kin_corexz.c ------------------------------------------------------------
/// type '+' -> x + z, '-' -> x - z (upstream corexz_stepper_alloc).
motion::StepperKinematics* corexzStepperAlloc(char type);
void corexzStepperFree(motion::StepperKinematics* sk);

// -- kin_generic.c -----------------------------------------------------------
/// Upstream generic_cartesian_stepper_alloc(a_x, a_y, a_z).
motion::StepperKinematics* genericCartesianStepperAlloc(double aX,
                                                        double aY,
                                                        double aZ);
void genericCartesianStepperFree(motion::StepperKinematics* sk);
/// Upstream generic_cartesian_stepper_set_coeffs (also recomputes
/// active_flags).
void genericCartesianStepperSetCoeffs(motion::StepperKinematics* sk,
                                      double aX, double aY, double aZ);

} // namespace tether::klipper::host::kinematics

#endif // TETHER_KLIPPER_HOST_KINEMATICS_KIN_CARTESIAN_STEPPERS_HPP
