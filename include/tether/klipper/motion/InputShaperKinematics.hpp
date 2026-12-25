#pragma once

/**
 * @file InputShaperKinematics.hpp
 * @brief Port of klippy/chelper/kin_shaper.c (pinned Klipper commit
 *        ce7002bedf37e938bb483572949f3703ac6476cb) — kinematic input
 *        shaper stepper-kinematics wrapper.
 *
 * Each toolhead stepper's StepperKinematics is replaced by an
 * InputShaperKinematics that convolves the requested XYZ position with
 * per-axis shaper pulses before delegating to the original kinematics.
 * Upstream embeds `struct stepper_kinematics sk` as the first member;
 * here StepperKinematics is the (single, non-virtual) base class so the
 * StepperKinematics* seen by itersolve IS the wrapper.
 */

#include "tether/klipper/motion/IterSolve.hpp"
#include "tether/klipper/motion/TrapQ.hpp"

namespace tether::klipper::motion {

/// Upstream `struct shaper_pulses` (max 10 pulses).
struct ShaperPulses {
    static constexpr int kMaxPulses = 10;
    int numPulses = 0;
    int pInd = 0;
    struct Pulse {
        double t = 0., a = 0.;
    };
    Pulse pulses[kMaxPulses];
};

/// Upstream `struct input_shaper`.
struct InputShaperKinematics : StepperKinematics {
    /// Wrapped (original) kinematics; nullptr until inputShaperSetSk
    /// succeeds (and after a failed setSk).
    StepperKinematics* origSk = nullptr;
    /// Deleter matching the free fn the stepper had before wrapping;
    /// invoked by inputShaperFree (nullptr for borrowed kinematics).
    void (*origFreeFn)(StepperKinematics*) = nullptr;
    /// Upstream is->m — dummy move carrying the shaped start position.
    TrapqMove dummyMove;
    /// Per-axis (x, y, z) shaper pulses.
    ShaperPulses sp[3];
};

/// Upstream input_shaper_alloc.
InputShaperKinematics* inputShaperAlloc();
/// Upstream input_shaper_free (also frees origSk via origFreeFn).
void inputShaperFree(StepperKinematics* sk);

/**
 * @brief Upstream input_shaper_set_sk.  On success returns 0 and the
 *        wrapper owns @p origSk (freed by inputShaperFree via
 *        @p origFreeFn).  On failure (orig kinematics has no X/Y/Z
 *        activity) returns -1 and the wrapper does NOT take ownership.
 */
int inputShaperSetSk(StepperKinematics* sk, StepperKinematics* origSk,
                     void (*origFreeFn)(StepperKinematics*));

/// Upstream input_shaper_update_sk (recomputes callback + active times).
void inputShaperUpdateSk(StepperKinematics* sk);

/// Upstream input_shaper_set_shaper_params.  Returns 0 on success,
/// -1 on invalid pulse data.
int inputShaperSetShaperParams(StepperKinematics* sk, char axis, int n,
                               const double* a, const double* t);

/**
 * @brief Pulse normalization/reversal/shift shared with stepper wrapping.
 * Converts upstream raw (n, a, t) pulse parameters — unreversed, in
 * increasing time order — into the internal convolution form. Returns 0
 * on success, -1 on invalid pulse data. The Tether executor backend uses
 * this to run the identical convolution in the trajectory domain.
 */
int inputShaperInitPulses(int n, const double* a, const double* t,
                          ShaperPulses& sp);

} // namespace tether::klipper::motion
