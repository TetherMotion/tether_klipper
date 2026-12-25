#ifndef TETHER_KLIPPER_MOTION_MOTIONBACKEND_HPP
#define TETHER_KLIPPER_MOTION_MOTIONBACKEND_HPP

// Motion-execution backend selection for ToolHead.
//
// Two backends implement the same "validated move in -> steps out"
// contract:
//
//   TrapQ         — upstream klippy path: LookAheadQueue (junction
//                   deviation) -> per-axis TrapQ trapezoids ->
//                   itersolveGenerateSteps -> StepCompress -> queue_step.
//   TetherKernel  — Tether motion kernel: MotionExecutor buffers moves,
//                   plans windowed MotionPlans (Pareto/SCurve profiler),
//                   and feeds sampled per-stepper position functions
//                   through itersolveGenStepsRange into the same
//                   StepCompress -> queue_step pipeline.
//
// The selection is made once at initialization, either programmatically
// (HostInstance::Options::motionExecutor) or via the [printer]
// "motion_executor" config key.

#include <array>
#include <cstddef>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace tether::klipper::motion {

/// Available motion-execution backends.
enum class MotionBackendKind {
    /// Upstream klippy trapezoid path (default).
    TrapQ,
    /// Tether motion kernel (MotionExecutor + MotionPlan windows).
    TetherKernel,
};

/// Parse a backend name ("trapq", "tether", "tether_kernel").
/// Returns std::nullopt on unknown values.
std::optional<MotionBackendKind> motionBackendKindFromString(
    const std::string& name);

/// Canonical config/option name for a backend kind.
const char* motionBackendKindName(MotionBackendKind kind);

/// Circular-interpolation plane for native backend arc moves.
enum class MotionArcPlane : int {
    XY = 0,
    XZ = 1,
    YZ = 2,
};

/**
 * @brief One application-compiled NURBS curve in executor XYZE space.
 *
 * This is the transform-aware geometry contract consumed by the Tether
 * motion kernel. Control points are absolute positions in the full
 * four-dimensional X/Y/Z/E coordinate space. The curve may contain
 * multiple spans through its knot vector; endpoint knots are expected to
 * be clamped. `certifiedDeviationMm` is evidence metadata from the
 * compiler that produced the curve (zero for analytically exact curves).
 */
struct MotionNurbsCurveData {
    std::vector<std::array<double, 4>> controlPoints;
    std::vector<double> weights;
    std::vector<double> knots;
    size_t degree = 0;
    double certifiedDeviationMm = 0.;
};

/**
 * @brief ToolHead-facing motion-execution backend interface.
 *
 * Contract mirrors the upstream toolhead responsibilities that the
 * TrapQ path performs via LookAheadQueue + TrapQ + processMove:
 * buffering, planning, dwell gaps, position rebasing (homing/G92),
 * and reporting the print-time through the end of all queued motion.
 */
class IMotionBackend {
public:
    virtual ~IMotionBackend() = default;

    /// Which backend this is.
    virtual MotionBackendKind kind() const = 0;

    /**
     * @brief Queue a validated move.
     * @param endPos       Absolute target position; indices 0..2 = XYZ mm,
     *                     index 3 = primary extruder E (mm). Extra axes
     *                     beyond index 3 are not representable — the
     *                     TetherKernel backend rejects them at
     *                     configuration time.
     * @param feedMmPerMin Path feed rate in mm/min (speed override and
     *                     kinematics-imposed clamps already applied).
     */
    virtual void move(const std::vector<double>& endPos,
                      double feedMmPerMin) = 0;

    /// True when the backend can consume circular interpolation as a
    /// native geometric primitive instead of host-generated chords.
    virtual bool supportsNativeArcs() const { return false; }

    /**
     * @brief Queue a validated native circular/helical arc.
     *
     * Only called when supportsNativeArcs() is true. @p center uses the
     * same absolute coordinate frame as @p endPos; only the two plane
     * coordinates are geometrically relevant. Non-plane axes interpolate
     * linearly with arc travel.
     */
    virtual void moveArc(const std::vector<double>& endPos,
                         const std::vector<double>& center,
                         MotionArcPlane plane, bool clockwise,
                         double feedMmPerMin) = 0;

    /// True when the backend can consume application-compiled NURBS
    /// geometry directly in the motion kernel.
    virtual bool supportsNativeNurbs() const { return false; }

    /**
     * @brief Queue a validated application-compiled NURBS curve.
     *
     * Only called when supportsNativeNurbs() is true. The first and last
     * control points are the absolute start/end positions. This entry
     * point is intentionally not a Klipper compatibility feature: it lets
     * move transforms compile nonlinear transformed geometry into the
     * kernel's native curve representation instead of rasterizing it into
     * upstream compatibility chords.
     */
    virtual void moveNurbs(const MotionNurbsCurveData& curve,
                           double feedMmPerMin)
    {
        (void)curve;
        (void)feedMmPerMin;
        throw std::runtime_error(
            "active motion backend does not support native NURBS geometry");
    }

    /// Plan and emit all buffered (not yet planned) motion.
    virtual void flush() = 0;

    /// Schedule a dwell gap on the motion timeline (flushes pending
    /// motion first, matching upstream toolhead.dwell).
    virtual void dwell(double seconds) = 0;

    /**
     * @brief Rebase the logical position after homing/G92.
     * XYZ axes take newPos[0..2]; extra (E) axes keep their current
     * executor position — upstream toolhead.set_position only rebases
     * XYZ.
     */
    virtual void setPosition(const std::vector<double>& newPos) = 0;

    /// True when no moves are buffered awaiting planning (analogous to
    /// LookAheadQueue::isEmpty — emitted-but-unstepped windows do not
    /// count, matching upstream where trapq content is invisible).
    virtual bool drained() const = 0;

    /// Print time through the end of all planned/emitted motion.
    virtual double plannedPrintTime() const = 0;

    /**
     * @brief Re-anchor the executor timeline so that
     * plannedPrintTime() == printTime. Called whenever ToolHead
     * resyncs print_time (idle catch-up, post-homing).
     */
    virtual void setPrintTimeAnchor(double printTime) = 0;

    /**
     * @brief Discard emitted motion whose steps were never generated.
     * Called after a drip (homing/probing) move — the upstream
     * wipe_trapq analogue. Per-stepper step state (commandedPos,
     * lastFlushTime) intentionally persists: only not-yet-generated
     * plan content is dropped so position accounting reflects what
     * was actually streamed to the MCU.
     */
    virtual void wipePendingMotion() = 0;

    /// Drop buffered (not yet planned) moves — klippy:shutdown.
    virtual void reset() = 0;
};

} // namespace tether::klipper::motion

#endif // TETHER_KLIPPER_MOTION_MOTIONBACKEND_HPP
