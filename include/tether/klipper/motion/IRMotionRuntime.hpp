#ifndef TETHER_KLIPPER_MOTION_IR_MOTION_RUNTIME_HPP
#define TETHER_KLIPPER_MOTION_IR_MOTION_RUNTIME_HPP

// IR motion runtime: executes timed-motion IR (TMIR) blocks through the
// stock itersolve/stepcompress pipeline.
//
// Design (see the TEXEC architecture discussion):
// - Each IR block is scheduled as one *carrier* trapq move covering
//   [scheduleTime, scheduleTime + block.duration]. The trapezoid fields
//   are inert — position comes solely from the calc_position callback.
// - Per stepper axis, an IRStepperKinematics evaluates the block's
//   Hermite knot stream at absolute time (move.printTime + moveTime)
//   and returns the kinematic coordinate. For Cartesian machines the
//   kinematic coordinate of axis x/y/z IS the channel position; other
//   kinematics apply their usual mixing downstream of this value.
// - Extruder channels (filament position, pressure advance baked in)
//   use the same mechanism with activeFlags = kAfX and the E distance
//   carried in the trapq move's X fields, mirroring upstream's
//   extruder stepper.
//
// Known limitations (v1):
// - Carrier moves carry dummy axesR/startPos magnitudes, so trapq
//   history / motion reconstruction / SET_POSITION report approximate
//   values for IR windows. itersolve itself only needs checkActive.
// - commandedPos must be initialised with irStepperInitPosition at the
//   block start; itersolveSetPosition is trapezoid-based and must not
//   be used on IR steppers.

#include "tether/export/MotionIR.hpp"
#include "tether/klipper/motion/IterSolve.hpp"

namespace tether::klipper::motion {

class TrapQ;

/** @brief Per-stepper IR context (owned by the StepperKinematics via
 *  userData; freed by irStepperFree). */
struct IRStepperContext {
    const GCodeExport::IrChannelStream* stream = nullptr;
    double blockStartTime = 0.;  /**< print_time at block start [s] */
};

/**
 * @brief Allocate a stepper kinematics evaluating an IR channel stream.
 *
 * @param stream           Knot stream of the channel for this block.
 * @param blockStartTime   Absolute print_time at which the block starts.
 * @param axis             'x'/'y'/'z' for Cartesian axes (activeFlags
 *                         accordingly) or 'e' for an extruder channel
 *                         (activeFlags kAfX, E distance in X fields).
 * @return New StepperKinematics with IR calc callback; caller owns it.
 */
StepperKinematics* irStepperAlloc(
    const GCodeExport::IrChannelStream& stream, double blockStartTime,
    char axis);

/** @brief Free an IR stepper kinematics (also frees its context). */
void irStepperFree(StepperKinematics* sk);

/**
 * @brief Initialise commandedPos for an IR stepper at block start:
 * commandedPos = channel position at block-local time 0.
 */
void irStepperInitPosition(StepperKinematics& sk);

/**
 * @brief Append the carrier trapq move for one IR block.
 *
 * Toolhead trapq: pass the block's initial XYZ as startPos and
 * (1,1,1) as axesR so every XYZ stepper is active. Extruder trapq:
 * pass (e0, 0, 0) startPos and (1,0,0) axesR — E distance lives in the
 * X fields, mirroring upstream's extruder moves.
 *
 * @param tq         Target trapq.
 * @param scheduleTime Absolute print_time at which the block starts.
 * @param block      IR block (duration is used; id for diagnostics).
 */
void irAppendCarrier(TrapQ& tq, double scheduleTime,
                     const GCodeExport::IrBlock& block,
                     double startPosX, double startPosY, double startPosZ,
                     double axesRX, double axesRY, double axesRZ);

} // namespace tether::klipper::motion

#endif // TETHER_KLIPPER_MOTION_IR_MOTION_RUNTIME_HPP
