#ifndef TETHER_KLIPPER_MOTION_TRAPQ_HPP
#define TETHER_KLIPPER_MOTION_TRAPQ_HPP

// Trapezoidal velocity movement queue — port of upstream
// klippy/chelper/trapq.c / trapq.h (pinned Klipper commit).
//
// The queue stores pre-decomposed trapezoid segments (accel/cruise/decel
// durations computed by the kinematics/toolhead layer) plus a history of
// expired moves used for past-position queries and input shaping.

#include <cstdint>
#include <list>
#include <memory>

namespace tether::klipper::motion {

/// XYZ coordinate (upstream `struct coord`).
struct Coord {
    double x = 0., y = 0., z = 0.;
};

/// A single trapezoid segment (upstream `struct move`).
///
/// Position along the move direction at move_time t is
///   dist(t) = (start_v + half_accel * t) * t
/// and the XYZ coordinate is start_pos + axes_r * dist(t).
struct TrapqMove {
    double printTime = 0.;
    double moveT = 0.;
    double startV = 0.;
    double halfAccel = 0.;
    Coord startPos;
    Coord axesR;
    /// Optional dispatch tag: when non-null, the owning kinematics'
    /// calc_position_cb interprets it (IRMotionRouter stores the
    /// IrBlock* here). Travels with the move into trapq history.
    const void* irBlock = nullptr;
};

/// Flattened move record for history extraction (upstream `struct pull_move`).
struct PullMove {
    double printTime = 0.;
    double moveT = 0.;
    double startV = 0.;
    double accel = 0.;
    double startX = 0., startY = 0., startZ = 0.;
    double xR = 0., yR = 0., zR = 0.;
};

inline constexpr double kNeverTime = 9999999999999999.9;
inline constexpr double kMaxNullMove = 1.0;

class TrapQ {
public:
    TrapQ();
    ~TrapQ();
    TrapQ(const TrapQ&) = delete;
    TrapQ& operator=(const TrapQ&) = delete;

    /// Distance travelled `moveTime` seconds into the move.
    static double moveGetDistance(const TrapqMove& m, double moveTime);

    /// XYZ coordinate `moveTime` seconds into the move.
    static Coord moveGetCoord(const TrapqMove& m, double moveTime);

    /// Append a (possibly empty) trapezoid starting at printTime.
    /// accelT/cruiseT/decelT are segment durations (0 skips the segment);
    /// axesR is the unit direction * total move distance.
    void append(double printTime, double accelT, double cruiseT,
                double decelT, double startPosX, double startPosY,
                double startPosZ, double axesRX, double axesRY,
                double axesRZ, double startV, double cruiseV,
                double accel);

    /// Move expired moves to history and prune old history entries.
    /// Moves ending at or before `printTime` are expired; history entries
    /// ending at or before `clearHistoryTime` are dropped (the most recent
    /// history entry is always kept).
    void finalizeMoves(double printTime, double clearHistoryTime);

    /// Flush the queue and record an absolute position marker in history.
    void setPosition(double printTime, double posX, double posY, double posZ);

    /// Extract up to `max` move records overlapping [startTime, endTime),
    /// newest queue moves first, then history. Returns the count written.
    int extractOld(PullMove* out, int max, double startTime,
                   double endTime) const;

    /// Recompute the tail sentinel's print_time/start_pos if stale.
    void checkSentinels();

    // Test/inspection accessors (upstream exposes the lists directly).
    const std::list<TrapqMove>& moves() const { return moves_; }
    const std::list<TrapqMove>& history() const { return history_; }
    std::list<TrapqMove>& moves() { return moves_; }
    std::list<TrapqMove>& history() { return history_; }

private:
    void addMove(TrapqMove&& m);

    // `moves_` always has a head sentinel (printTime = -1) and a tail
    // sentinel (printTime = kNeverTime or 0 when stale) as first/last.
    std::list<TrapqMove> moves_;
    std::list<TrapqMove> history_;
};

} // namespace tether::klipper::motion

#endif // TETHER_KLIPPER_MOTION_TRAPQ_HPP
