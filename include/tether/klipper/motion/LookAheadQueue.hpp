#ifndef TETHER_KLIPPER_MOTION_LOOKAHEADQUEUE_HPP
#define TETHER_KLIPPER_MOTION_LOOKAHEADQUEUE_HPP

// LookAheadQueue — port of upstream klippy/toolhead.py LookAheadQueue
// (pinned Klipper commit).  Queues Move objects, computes per-move
// junction velocities with a backward+forward pass, and returns the
// moves ready for trapq_append.

#include <cstddef>
#include <deque>
#include <memory>
#include <optional>
#include <vector>

#include "tether/klipper/motion/Move.hpp"

namespace tether::klipper::motion {

/// Upstream LOOKAHEAD_FLUSH_TIME.
inline constexpr double kLookaheadFlushTime = 0.150;

/// Upstream BUFFER_TIME_HIGH — the lookahead accumulator is (re)armed to
/// this value at toolhead construction and after every full lookahead
/// drain (upstream _flush_lookahead); incremental lazy flushes rearm to
/// kLookaheadFlushTime inside flush() itself.
inline constexpr double kBufferTimeHigh = 1.0;

class LookAheadQueue {
public:
    LookAheadQueue();

    void reset();
    void setFlushTime(double flushTime);
    bool isEmpty() const;
    /// Upstream get_last — nullptr when empty.
    const Move* getLast() const;
    /// Mutable form (upstream returns the live move object).
    Move* getLast();

    /**
     * Upstream add_move: append @p move (computing its junction against
     * the previous move) and report whether enough queued move time has
     * accumulated to trigger a flush.  Returns false for the first move
     * (upstream returns None).
     */
    bool addMove(std::unique_ptr<Move> move);

    /**
     * Upstream flush(lazy): resolve junction velocities for up to
     * flush_count moves and return the processed moves in order.
     * With lazy=true, trailing moves that cannot reach a cruise peak
     * are left queued.  The moves are removed from the queue.
     */
    std::vector<std::unique_ptr<Move>> flush(bool lazy = false);

private:
    std::deque<std::unique_ptr<Move>> queue_;
    double junctionFlush_ = kLookaheadFlushTime;
};

} // namespace tether::klipper::motion

#endif // TETHER_KLIPPER_MOTION_LOOKAHEADQUEUE_HPP
