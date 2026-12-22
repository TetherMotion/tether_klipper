#ifndef TETHER_KLIPPER_ORACLE_PLANNERORACLE_HPP
#define TETHER_KLIPPER_ORACLE_PLANNERORACLE_HPP

// PlannerOracle — headless, deterministic emulation of stock Klipper's
// toolhead motion planning, implemented as original C++ from observed
// behavior (project policy: upstream Klipper is GPL; no upstream source
// text is copied or translated here — see AGENTS.md). Behavioral
// correctness is established by the differential validation harness
// (tests/klipper/oracle) which executes upstream klippy in batch mode
// as a black box and compares numerically.
//
// The oracle answers the question the certified G-code export pipeline
// needs answered: given a stream of linear moves (plus runtime limit
// changes, dwells, pressure-advance settings), what exactly will stock
// Klipper do? Per-move trapezoid timing, junction velocities, extrude-
// only reclassification, lookahead propagation, and per-axis position/
// velocity timelines — including the physical extruder position after
// Klipper's pressure-advance smoothing.
//
// The implementation wires the existing behavioral ports
// (motion/Move, motion/LookAheadQueue, motion/TrapQ,
// motion/ExtruderStepperKinematics) into a standalone driver with no
// reactor, MCU, or klippy object model interaction.

#include <array>
#include <cstddef>
#include <memory>
#include <optional>
#include <vector>

#include "tether/klipper/motion/ExtruderStepperKinematics.hpp"
#include "tether/klipper/motion/LookAheadQueue.hpp"
#include "tether/klipper/motion/Move.hpp"
#include "tether/klipper/motion/TrapQ.hpp"

namespace tether::klipper::oracle {

/// Static machine/limit configuration for the oracle. These are the
/// values a stock printer.cfg would provide; runtime-modifiable limits
/// (max velocity/accel/scv/mcr) start at these values and can be
/// changed via setVelocityLimits().
struct OracleConfig {
    double maxVelocity = 500.0;          ///< mm/s
    double maxAccel = 3000.0;            ///< mm/s^2
    double squareCornerVelocity = 5.0;   ///< mm/s
    double minCruiseRatio = 0.5;         ///< upstream default 0.5

    // -- extruder axis -------------------------------------------------
    double nozzleDiameter = 0.4;         ///< mm
    double filamentDiameter = 1.75;      ///< mm
    /// max_extrude_cross_section; 0 selects the upstream default
    /// 4*nozzle_diameter^2.
    double maxExtrudeCrossSection = 0.0;
    /// max_extrude_only_velocity/accel; 0 selects the upstream default
    /// derivation (toolhead limit * 4*nozzle^2/filament_area). The
    /// derivation uses the configured toolhead limits once at
    /// construction — it does not track later runtime changes.
    double maxExtrudeOnlyVelocity = 0.0; ///< mm/s filament
    double maxExtrudeOnlyAccel = 0.0;    ///< mm/s^2 filament
    double maxExtrudeOnlyDistance = 50.0;///< mm filament
    double instantCornerVelocity = 1.0;  ///< mm/s filament

    // -- cartesian z-axis limits -----------------------------------------
    /// Cartesian kinematics limit any move with Z displacement by
    /// max_z_velocity/accel scaled with z_ratio = move_d/|dZ|. The
    /// defaults are high enough to be inert on typical XY-heavy input;
    /// set realistic values (25/100) to model stock cartesian configs.
    double maxZVelocity = 1e9;           ///< mm/s
    double maxZAccel = 1e9;              ///< mm/s^2

    // -- pressure advance ----------------------------------------------
    double pressureAdvance = 0.0;
    double pressureAdvanceSmoothTime = 0.040;
};

/**
 * @brief Deterministic emulation of stock Klipper's planner for one
 *        toolhead with a single extruder axis.
 *
 * Usage: construct with the machine config, then feed moves in stream
 * order via addMove() (positions absolute in machine space, axis layout
 * [X,Y,Z,E]), interspersed with setVelocityLimits()/setPressureAdvance()/
 * dwell()/setPosition() as the input dictates. flush() at stream end.
 * Then inspect moves() or sample the axis timelines.
 *
 * All positions/lengths in mm, times in seconds, velocities mm/s.
 * The oracle's time base starts at 0; moves are contiguous in time
 * except across dwell()s.
 */
class PlannerOracle {
public:
    /// One fully resolved move after lookahead processing — the exact
    /// trapezoid stock Klipper would execute.
    struct ResolvedMove {
        double printTime = 0.;   ///< oracle time at move start
        double accelT = 0., cruiseT = 0., decelT = 0.;
        double startV = 0., cruiseV = 0., endV = 0.;
        double accel = 0.;       ///< captured move accel magnitude
        bool isKinematicMove = true;
        std::vector<double> startPos;  ///< 4-axis position at move start
        std::vector<double> endPos;
        std::vector<double> axesD;
        std::vector<double> axesR;
        double moveD = 0.;
        // -- extruder channel -----------------------------------------
        bool hasEMotion = false;       ///< axesD[3] != 0
        bool canPressureAdvance = false;
        bool extrudeLimited = false;   ///< max_extrude_only applied
        double eAxisR = 0.;            ///< axesR[3]
        double eStartV = 0., eCruiseV = 0., eAccel = 0.;
        double totalT() const { return accelT + cruiseT + decelT; }
    };

    explicit PlannerOracle(const OracleConfig& cfg);
    ~PlannerOracle();

    // -- input stream ---------------------------------------------------

    /**
     * Queue one linear move to @p endPos (4-axis absolute machine
     * position) at @p speedMmPerS. Zero-length moves are dropped like
     * upstream. Throws std::runtime_error on input upstream would
     * reject (max_extrude_cross_section violation, extrude-only
     * distance violation).
     */
    void addMove(const std::array<double, 4>& endPos, double speedMmPerS);

    /// Dwell: flushes the lookahead queue and advances time by
    /// @p seconds without motion (mirrors upstream dwell()).
    void dwell(double seconds);

    /// Non-lazy flush of everything still queued (stream end).
    void flush();

    /**
     * Runtime limit change (M204/SET_VELOCITY_LIMIT semantics): affects
     * moves constructed afterwards only — no queue flush. Changing
     * accel recomputes junction deviation and the mcr pseudo-accel
     * exactly like upstream.
     */
    void setVelocityLimits(std::optional<double> velocity,
                           std::optional<double> accel,
                           std::optional<double> squareCornerVelocity,
                           std::optional<double> minCruiseRatio);

    /// Runtime pressure-advance change (SET_PRESSURE_ADVANCE semantics).
    void setPressureAdvance(double advance, double smoothTime);

    /**
     * Reposition the logical commanded position without motion
     * (G92/set_position semantics): flushes the queue first, like
     * upstream. Note: absolute timeline sampling across a reposition
     * mixes coordinate frames (inherent — upstream behaves the same).
     */
    void setPosition(const std::array<double, 4>& pos);

    // -- resolved output ------------------------------------------------

    /// All resolved moves in execution order (after flush()).
    const std::vector<ResolvedMove>& moves() const { return resolved_; }

    /// Oracle time of the end of the last resolved move (or dwell).
    double totalTime() const { return printTime_; }

    // -- timeline sampling ----------------------------------------------

    /**
     * Commanded position of axis @p axis (0=X, 1=Y, 2=Z, 3=E nominal —
     * without pressure advance) at oracle time @p t. Outside motion
     * (before the first move, in gaps, after the end) the position is
     * held constant.
     */
    double axisPosition(int axis, double t) const;
    /// Commanded axis velocity; 0 outside motion.
    double axisVelocity(int axis, double t) const;
    /// Commanded axis acceleration (signed along the axis); 0 in
    /// cruise phases and outside motion.
    double axisAccel(int axis, double t) const;

    /**
     * Physical extruder position at time @p t after Klipper's pressure
     * advance + triangular smoothing. With PA disabled this equals the
     * nominal E position.
     */
    double extruderPhysicalPosition(double t) const;
    /// Physical extruder velocity (numerical, central difference).
    double extruderPhysicalVelocity(double t) const;
    /// Physical extruder acceleration (numerical, second difference).
    double extruderPhysicalAccel(double t) const;

    /// Resolved limits — exposed for test/debugging inspection.
    double currentMaxAccel() const { return ctx_.maxAccel; }
    double currentMaxVelocity() const { return ctx_.maxVelocity; }
    double filamentArea() const;
    double maxExtrudeRatio() const { return maxExtrudeRatio_; }
    double maxEVelocity() const { return maxEVelocity_; }
    double maxEAccel() const { return maxEAccel_; }

private:
    void processLookahead(bool lazy);
    void applyExtruderCheck(motion::Move& move);

    OracleConfig cfg_;
    motion::MoveContext ctx_;
    motion::LookAheadQueue lookahead_;

    // Pressure-advance runtime state and deferred application. Mirrors
    // upstream: smooth-time changes force a full kinematic flush, while
    // pure value changes are deferred to the end of the last currently
    // queued move (lookahead timing callback).
    double paValue_ = 0.;
    double paSmoothTime_ = 0.;
    size_t movesConstructed_ = 0;
    size_t movesResolved_ = 0;
    struct PendingPaChange {
        size_t atMoveSeq;
        double advance;
        double smoothTime;
    };
    std::vector<PendingPaChange> pendingPa_;

    std::array<double, 4> commandedPos_{{0., 0., 0., 0.}};
    double printTime_ = 0.;
    double instantCornerVelocity_ = 1.0;
    double maxExtrudeRatio_ = 0.;
    double maxEVelocity_ = 0., maxEAccel_ = 0.;

    std::vector<ResolvedMove> resolved_;

    // Extruder trapq + kinematics for the physical (post-PA) position.
    // Appended per resolved E-moving move exactly the way upstream's
    // extruder process_move appends; the trapq itself fills time gaps
    // with stationary null moves.
    motion::TrapQ eTrapq_;
    std::unique_ptr<motion::ExtruderStepperKinematics,
                    void (*)(motion::StepperKinematics*)>
        eKin_;

    // Cartesian trapq mirroring the upstream toolhead append — the XYZ
    // timeline source.
    motion::TrapQ xyzTrapq_;
};

} // namespace tether::klipper::oracle

#endif // TETHER_KLIPPER_ORACLE_PLANNERORACLE_HPP
