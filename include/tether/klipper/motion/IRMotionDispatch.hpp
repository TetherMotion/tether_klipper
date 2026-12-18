#ifndef TETHER_KLIPPER_MOTION_IR_MOTION_DISPATCH_HPP
#define TETHER_KLIPPER_MOTION_IR_MOTION_DISPATCH_HPP

// IR motion dispatch: routes trapq moves between stock trapezoid
// kinematics and TMIR (timed-motion IR) block evaluation.
//
// Design
// ------
// Stock kinematics evaluate every trapq move through moveGetCoord —
// a trapezoid that cannot represent an IR block's arbitrary Hermite
// trajectory. Swapping StepperKinematics per block is racy (itersolve
// runs ahead of print_time), so instead each participating stepper
// keeps its stock StepperKinematics and only its calc_position_cb is
// replaced by a dispatch callback:
//
//   - Moves tagged as IR carriers (TrapqMove::irBlock, set at schedule
//     time — the tag travels with the move into trapq history) evaluate
//     the block's knot streams at block-local time (= move-local time,
//     since the carrier starts exactly at the block start).
//   - Every other move (native G-code moves queued between TEXEC
//     blocks, homing/probing moves, the synthetic move used by
//     itersolveSetPosition) delegates to the saved original callback.
//
// Cartesian steppers evaluate pos = cartProj · (p_xyz(t) + offset),
// where cartProj is the stepper's linear cartesian projection
// (StepperKinematics::cartProj — filled by the cartesian-family
// allocators; {0,0,0} marks unsupported forward-kinematics machines
// like delta/polar, which attachStepper refuses).
//
// The persistent `offset` absorbs frame differences between the IR
// document's coordinate frame and the live toolhead position (e.g.
// post-homing offsets the G-code parser cannot know). The TEXEC command
// handler refreshes it per block; it is constant within a block.
//
// Extruder steppers evaluate pos = commandedPos + (p_E(t) − p_E(0)):
// the IR E channel acts as a *relative* displacement field. This makes
// native retracts between blocks harmless — they only shift the base
// position, exactly like ordinary E deltas — solving the E-frame desync
// without any executor-side resync. Step timing is unaffected (the
// displacement trajectory is identical; only the half-step phase
// shifts by < one step).
//
// Carrier trapezoid fields are filled so moveGetCoord approximates the
// block endpoints (straight-line chord): trapq sentinels, position
// reporting and the next move's gap logic keep working. Step
// generation itself never uses them — the dispatch cb overrides.

#include <cstdint>
#include <memory>
#include <unordered_map>
#include <vector>

#include "tether/export/MotionIR.hpp"
#include "tether/klipper/motion/IterSolve.hpp"
#include "tether/klipper/motion/TrapQ.hpp"

namespace tether::klipper::motion {

class IRMotionRouter {
public:
    IRMotionRouter() = default;
    ~IRMotionRouter();
    IRMotionRouter(const IRMotionRouter&) = delete;
    IRMotionRouter& operator=(const IRMotionRouter&) = delete;

    /** @brief Take ownership of the TMIR document to execute. */
    void setDocument(GCodeExport::IrDocument doc);
    const GCodeExport::IrDocument* document() const { return doc_ ? &*doc_ : nullptr; }

    /** @brief Find a block by id (nullptr when absent). */
    const GCodeExport::IrBlock* findBlock(std::uint32_t id) const;

    /**
     * @brief Install the dispatch callback on a stepper.
     *
     * @param sk         Stock stepper kinematics (kept; only its
     *                   calcPositionCb is replaced).
     * @param isExtruder true for the E-axis stepper (uses the document's
     *                   extruder channel in relative mode); false for
     *                   cartesian-projection steppers.
     * @return false when the kinematics is unsupported (non-cartesian
     *         projection for XYZ, or already attached).
     */
    bool attachStepper(StepperKinematics& sk, bool isExtruder);
    /** @brief Restore the original callback (no-op when not attached). */
    void detachStepper(StepperKinematics& sk);
    void detachAll();

    /** @brief Cartesian frame offset added to IR positions [mm]. */
    void setCartesianOffset(double x, double y, double z);
    void cartesianOffset(double& x, double& y, double& z) const;

    /**
     * @brief Schedule one IR block: appends a carrier move to the
     *        toolhead trapq at @p scheduleTime (absolute print_time)
     *        and — when @p extruderTq is non-null and the document has
     *        an extruder channel — a second carrier to the extruder
     *        trapq.
     *
     * The carrier's trapezoid fields approximate the block's cartesian
     * endpoint chord so trapq sentinels/reports stay consistent; step
     * generation uses the IR streams via the dispatch callbacks.
     *
     * @return false on unknown block id, non-positive duration, or a
     *         missing required channel.
     */
    bool scheduleBlock(std::uint32_t blockId, double scheduleTime,
                       TrapQ& toolheadTq, TrapQ* extruderTq);

    /// Number of attached steppers (test/diagnostic).
    std::size_t attachedStepperCount() const { return bindings_.size(); }

private:
    static double dispatchCalcPosition(StepperKinematics* sk,
                                       const TrapqMove& m,
                                       double moveTime);

    const GCodeExport::IrChannelStream* findStream(
        const GCodeExport::IrBlock& block, const char* channelName) const;
    /// Channel index of the preferred extruder stream (E0_pa, else
    /// E0_raw, else first Extruder-kind channel); kNoChannel when
    /// the document has none.
    std::uint32_t extruderChannelIndex() const;

    std::unique_ptr<GCodeExport::IrDocument> doc_;
    std::unordered_map<std::uint32_t, const GCodeExport::IrBlock*> byId_;
    std::vector<StepperKinematics*> bindings_;
    double offset_[3] = {0., 0., 0.};
    mutable std::uint32_t eChannel_ = 0;
    mutable bool eChannelResolved_ = false;
};

} // namespace tether::klipper::motion

#endif // TETHER_KLIPPER_MOTION_IR_MOTION_DISPATCH_HPP
