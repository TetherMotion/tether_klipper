#pragma once

/**
 * @file HomingMoveTarget.hpp
 * @brief Driver interface consumed by HomingMove — upstream homing.py
 *        accepts either the toolhead or a kinematics-like object (e.g.
 *        manual_stepper.ManualStepper, which implements the same
 *        flush_step_generation/get_kinematics/get_last_move_time/dwell/
 *        drip_move/set_position surface).
 */

#include <functional>
#include <string>
#include <vector>

#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/ReactorTask.hpp"

namespace tether::klipper::motion {
class DripCompletion;
}

namespace tether::klipper::host {

class MCUStepper;

/**
 * @brief Narrow kinematics view used by HomingMove (upstream
 *        `toolhead.get_kinematics()` then `.get_steppers()` /
 *        `.calc_position(stepper_positions)`).  ToolHead fills it from
 *        its Kinematics; ManualStepper fills it from its rail steppers.
 */
struct HomingKinematicsView {
    std::vector<MCUStepper*> steppers;
    std::function<Coord(const StepperPositions&)> calcPosition;
};

/// Upstream "toolhead-like" object driving a HomingMove.
class IHomingMoveTarget {
public:
    virtual ~IHomingMoveTarget() = default;

    /// Upstream toolhead.get_position().
    virtual Coord getPosition() const = 0;
    /// Upstream toolhead.get_kinematics() narrowed to what HomingMove
    /// needs (get_steppers + calc_position).
    virtual HomingKinematicsView getHomingKinematics() = 0;
    /// Upstream toolhead.get_last_move_time.
    virtual double getLastMoveTime() = 0;
    /// Upstream toolhead.flush_step_generation.
    virtual void flushStepGeneration() = 0;
    /**
     * @brief Coroutine form: upstream flush_step_generation blocks via
     *        reactor.pause inside motion_queuing.flush_all_steps, so
     *        callers that immediately read stepper commanded/MCU
     *        positions must observe completed step generation.
     */
    virtual Task<void> flushStepGenerationTask() = 0;
    /// Upstream toolhead.dwell(delay).
    virtual void dwell(double delay) = 0;
    /// Upstream toolhead.drip_move(newpos, speed, drip_completion).
    virtual Task<void> dripMove(
        const Coord& newPos, double speed,
        motion::DripCompletion& completion) = 0;
    /// Upstream toolhead.set_position(newpos, homing_axes="").
    virtual void setPosition(const Coord& newPos,
                             const std::string& homingAxes = "") = 0;
};

} // namespace tether::klipper::host
