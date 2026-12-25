#ifndef TETHER_KLIPPER_HOST_KINEMATICS_HPP
#define TETHER_KLIPPER_HOST_KINEMATICS_HPP

// Kinematics interface — port of upstream klippy/kinematics/*.py
// (pinned Klipper commit).  Toolhead owns one Kinematics instance chosen
// by the `kinematics` option of the [printer] section; factories are
// registered in KinematicsRegistry (upstream importlib kinematics.<name>).

#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::motion {
class Move;
enum class MotionArcPlane : int;
}

namespace tether::klipper::host {

class ConfigWrapper;
class GenericPrinterRail;
class MCUStepper;
class ToolHead;

/// XYZ+extra coordinate (upstream gcode.Coord).
using Coord = std::vector<double>;

/// Upstream stepper_positions mapping for calc_position.
using StepperPositions = std::map<std::string, double>;

/**
 * Minimal homing-state interface used by kinematics home() (upstream
 * toolhead.HomingState).  KLIPPY-032 provides the concrete implementation.
 */
class HomingState {
public:
    virtual ~HomingState() = default;
    /// Upstream get_axes: indices (0=x,1=y,2=z) of axes still needing
    /// homing.
    virtual std::vector<int> getAxes() const = 0;
    /**
     * Upstream home_rails(rails, forcepos, homepos): queue the homing
     * moves for the given rails.  Disengaged entries model upstream
     * None ("don't care" for that axis).  Async because the homing
     * move waits on endstop trigger completions (KLIPPY-035).
     */
    virtual Task<void> homeRails(
        std::vector<GenericPrinterRail*> rails,
        const std::vector<std::optional<double>>& forcePos,
        const std::vector<std::optional<double>>& homePos) = 0;
    /**
     * Upstream set_axes(axes): replace the pending homing axis set.
     * Parallel-delta/deltesian/polar kinematics call this from home()
     * (e.g. delta homes all axes simultaneously).  The default throws —
     * kinematics that never call it are unaffected.  Homing overrides
     * this implicitly (same signature).
     */
    virtual void setAxes(std::vector<int> axes)
    {
        (void)axes;
        throw std::runtime_error(
            "homing state does not support set_axes");
    }
    /**
     * Upstream set_homed_position(pos): mark the printer as homed at the
     * given position without a move (winch kinematics).  Default throws;
     * Homing overrides implicitly.
     */
    virtual void setHomedPosition(
        const std::vector<std::optional<double>>& pos)
    {
        (void)pos;
        throw std::runtime_error(
            "homing state does not support set_homed_position");
    }
};

/// Upstream kinematics module interface (cartesian/none/... common core).
class Kinematics {
public:
    virtual ~Kinematics() = default;

    /// Upstream get_steppers.
    virtual std::vector<MCUStepper*> getSteppers() const = 0;
    /// Upstream rails (cartesian exposes its rail objects).
    virtual std::vector<GenericPrinterRail*> rails() { return {}; }

    /// Upstream calc_position(stepper_positions).
    virtual Coord calcPosition(const StepperPositions& stepperPositions) = 0;
    /// Upstream set_position(newpos, homing_axes).
    virtual void setPosition(const Coord& newPos,
                             const std::string& homingAxes) = 0;
    /// Upstream clear_homing_state(clear_axes).
    virtual void clearHomingState(const std::string& clearAxes) = 0;
    /// Upstream home(homing_state) — async (KLIPPY-035).
    virtual Task<void> home(HomingState& homingState) = 0;
    /// Upstream check_move(move).
    virtual void checkMove(motion::Move& move) = 0;
    /// Upstream get_status(eventtime).
    virtual StatusMap getStatus(double eventtime) = 0;

    /**
     * Upstream update_limits(i, range) — cartesian-family helper used by
     * idex_modes DualCarriages when switching carriage modes.  Kinematics
     * without per-axis limit tracking ignore it (default no-op).
     */
    virtual void updateLimits(int /*axis*/,
                              std::pair<double, double> /*range*/)
    {
    }
    /**
     * Upstream home_axis(homing_state, axis, rail) — cartesian-family
     * helper used by idex_modes DualCarriages::home to home each
     * carriage's rail.  Default throws; kinematics supporting dual
     * carriages override it.
     */
    virtual Task<void> homeAxis(HomingState& homingState, int axis,
                                GenericPrinterRail* rail)
    {
        (void)homingState;
        (void)axis;
        (void)rail;
        throw std::runtime_error(
            "kinematics does not support home_axis");
        co_return;
    }
};

/// Upstream transform object accepted by gcode_move.set_move_transform —
/// anything quacking like toolhead.move/get_position (toolhead itself,
/// bed mesh, etc.).  KLIPPY-034/042.
class MoveTransform {
public:
    virtual ~MoveTransform() = default;
    /// Upstream transform.move(newpos, speed).
    virtual void move(const Coord& newPos, double speed) = 0;
    /// Upstream transform.get_position().
    virtual Coord getPosition() const = 0;

    /**
     * @brief Native-arc capability for transform-aware CNC geometry.
     *
     * Klipper's transform contract only knows linear moves. Tether extends
     * it optionally so a transform can compile circular interpolation into
     * backend-native transformed geometry. The default is false, which
     * preserves the upstream chord-rasterization fallback.
     */
    virtual bool canMoveArc(const Coord& startPos, const Coord& endPos,
                            motion::MotionArcPlane plane) const
    {
        (void)startPos;
        (void)endPos;
        (void)plane;
        return false;
    }

    /// Queue a native transformed arc. Only called when canMoveArc()
    /// accepted the same logical endpoints/plane.
    virtual void moveArc(const Coord& startPos, const Coord& endPos,
                         const Coord& center, motion::MotionArcPlane plane,
                         bool clockwise, double speed)
    {
        (void)startPos;
        (void)endPos;
        (void)center;
        (void)plane;
        (void)clockwise;
        (void)speed;
        throw std::runtime_error(
            "move transform does not support native transformed arcs");
    }
};

/// Upstream load_kinematics(toolhead, config) factory signature.
using KinematicsFactory =
    std::function<std::unique_ptr<Kinematics>(ToolHead& toolhead,
                                              ConfigWrapper& config)>;

/**
 * Registry mapping the `kinematics` config string to a factory —
 * replaces upstream `importlib.import_module('kinematics.' + name)`.
 * Unknown names produce a config error at lookup time (no fallback).
 */
class KinematicsRegistry {
public:
    static KinematicsRegistry& instance();

    void registerKinematics(const std::string& name,
                            KinematicsFactory factory);
    /// Throws ConfigError for unknown kinematics (upstream-style error).
    std::unique_ptr<Kinematics> load(const std::string& name,
                                     ToolHead& toolhead,
                                     ConfigWrapper& config) const;
    bool has(const std::string& name) const;

    friend void registerBuiltinKinematics();

private:
    /// Lazily registers the built-in kinematics (cartesian, none).
    void ensureBuiltins() const;

    mutable bool builtinsLoaded_ = false;
    std::map<std::string, KinematicsFactory> factories_;
};

/// Register the built-in kinematics (cartesian, none).  Called by
/// registerMotionSupportModules and available for tests.
void registerBuiltinKinematics();

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_KINEMATICS_HPP
