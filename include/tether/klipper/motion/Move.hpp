#ifndef TETHER_KLIPPER_MOTION_MOVE_HPP
#define TETHER_KLIPPER_MOTION_MOVE_HPP

// Move algebra — port of the Move class in upstream klippy/toolhead.py
// (pinned Klipper commit).  Pure kinematic bookkeeping: distance/velocity
// bookkeeping in squared-velocity units, junction speed calculation, and
// trapezoid segment timing.  No MCU or reactor interaction.

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace tether::klipper::host {
class CommandError;
}

namespace tether::klipper::motion {

class Move;

/**
 * Limits and per-extra-axis junction providers a Move needs from its
 * owning toolhead (upstream reads toolhead.max_velocity/max_accel/
 * junction_deviation/mcr_pseudo_accel and toolhead.extra_axes).
 */
struct MoveContext {
    double maxVelocity = 0.;
    double maxAccel = 0.;
    double junctionDeviation = 0.;
    double mcrPseudoAccel = 0.;
    /**
     * One entry per extra axis (upstream toolhead.extra_axes).  Each
     * callable maps (prev_move, move, axis_index) to a maximum squared
     * junction velocity for that axis — upstream ea.calc_junction.  An
     * empty vector means XYZ-only (no extra-axis constraint).
     */
    std::vector<std::function<double(const Move&, const Move&, size_t)>>
        extraJunctions;
};

/// Upstream `class Move` — one queued move request.
class Move {
public:
    /**
     * @param ctx        toolhead limits/junction providers
     * @param startPos   commanded position before the move (>= 4 entries:
     *                   XYZ + at least one extra axis, matching upstream
     *                   end_pos[3] usage)
     * @param endPos     commanded position after the move
     * @param speed      requested speed (mm/s); clamped to maxVelocity for
     *                   kinematic moves, used raw for extrude-only moves
     */
    Move(const MoveContext& ctx, const std::vector<double>& startPos,
         const std::vector<double>& endPos, double speed);

    /// Upstream limit_speed: cap cruise velocity and tighten accel.
    void limitSpeed(double speed, double accel);
    /// Upstream limit_next_junction_speed.
    void limitNextJunctionSpeed(double speed);
    /// Upstream move_error: throw CommandError formatted like upstream.
    [[noreturn]] void moveError(const std::string& msg =
                                "Move out of range") const;
    /// Upstream calc_junction: compute max_start_v2 against @p prevMove.
    void calcJunction(const Move& prevMove);
    /// Upstream set_junction: resolve accel/cruise/decel times.
    void setJunction(double startV2, double cruiseV2, double endV2);

    // -- Upstream Move attributes -------------------------------------------
    std::vector<double> startPos, endPos;
    std::vector<double> axesD;   ///< per-axis distance (end - start)
    std::vector<double> axesR;   ///< per-axis unit direction * distance
    double moveD = 0.;           ///< XYZ move distance (or max extra-axis
                                 ///<  distance for extrude-only moves)
    double minMoveT = 0.;
    bool isKinematicMove = true;
    double accel = 0.;
    double junctionDeviation = 0.;

    double maxStartV2 = 0.;
    double maxCruiseV2 = 0.;
    double deltaV2 = 0.;
    double nextJunctionV2 = 0.;

    double maxMcrStartV2 = 0.;
    double mcrDeltaV2 = 0.;

    // Filled by set_junction.
    double startV = 0., cruiseV = 0., endV = 0.;
    double accelT = 0., cruiseT = 0., decelT = 0.;

    /// Upstream timing_callbacks — invoked with the move's end print time
    /// once the move is flushed into the trapq.
    std::vector<std::function<void(double)>> timingCallbacks;

private:
    MoveContext ctx_;
};

} // namespace tether::klipper::motion

#endif // TETHER_KLIPPER_MOTION_MOVE_HPP
