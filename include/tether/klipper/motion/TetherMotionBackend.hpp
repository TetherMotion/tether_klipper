#ifndef TETHER_KLIPPER_MOTION_TETHERMOTIONBACKEND_HPP
#define TETHER_KLIPPER_MOTION_TETHERMOTIONBACKEND_HPP

// TetherKernel motion backend for ToolHead.
//
// Moves arrive as validated (endPos, feed) pairs from ToolHead::move.
// They are buffered in a ceiling-instantiated tether::motion::executor::MotionExecutor
// (windowed MotionPlanBuilder + VelocityProfiler). Each finished
// MotionPlan window is kept in compact form and positions are evaluated
// lazily through itersolveGenStepsRange — the same secant/bisection step
// solver the TrapQ path uses — through per-stepper IStepSource objects
// installed on the steppers' SyncEmitters. StepCompress, StepperSync
// ordering, MCU clock sync, and queue_step wire encoding are unchanged.
//
// Kinematics: each bound stepper samples the plan's Cartesian position
// through either its linear cartProj (cartesian-family fast path) or
// itersolveCalcPositionFromCoord (delta/idex/forward-kinematics
// fallback — the same projection set_position uses).
//
// Pressure advance: evaluated against a backend-wide print-time
// velocity history rather than isolated per-window tables. The triangular
// smoothing kernel therefore reads across window boundaries (the upstream
// contiguous-trapq analogue), positive extrusion without X/Y motion does
// not contribute, and the extruder source generates continuously through
// gaps/tails instead of restarting correction state at every window.
// Planner-side feedforward coupling mirrors
// MotionDispatcher::setPressureAdvanceConfig.
//
// Limitations (V1):
//  - Windows are velocity breaks: the executor plans each window
//    rest-to-rest, so motion pauses briefly at window boundaries
//    (cadence ~ lookahead buffer time).
//  - Only the primary extruder axis (index 3) is representable;
//    additional extra axes are rejected at configuration time.
//  - Non-linear pressure-advance models use the planner law as their
//    continuous application-side offset model.

#include <array>
#include <cstddef>
#include <deque>
#include <functional>
#include <memory>
#include <vector>

#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/motion/InputShaperKinematics.hpp"
#include "tether/klipper/motion/MotionBackend.hpp"
#include "tether/klipper/motion/MotionTranslator.hpp"
#include "tether/klipper/motion/StepperSync.hpp"
#include "tether/motion_planner/executor/MotionExecutor.hpp"

namespace tether::klipper::motion {

/// Axis-space constants for the tether executor backend. The executor is
/// instantiated at a fixed capacity ceiling; the machine's runtime axis
/// count (machineDim) compresses geometry embedding and constraint
/// evaluation so standard machines pay nothing for the headroom (#71).
/// Phase C1: the machine dimension is still the fixed XYZE space — extra
/// axis slots are wired in later phases.
namespace TetherMotionBackendAxes {
inline constexpr std::size_t kCeiling = 12;
inline constexpr std::size_t kMachineDimXYZE = 4;
} // namespace TetherMotionBackendAxes

/// Move-local arc synchronization metadata. The generic NURBS backend
/// geometry cannot represent a true circular helix (or angle-linear E
/// extrusion) as a finite rational curve. The executor therefore plans
/// the rational approximation but annotates each native arc with its
/// exact center/sweep so the application-side position function can
/// evaluate out-of-plane coordinates linearly in the actual circular
/// angle. In ExactPath executor windows piece index == input move index.
struct TetherBackendMoveMeta {
    bool isArc = false;
    MotionPlanner::Vec<TetherMotionBackendAxes::kCeiling, double> start{};
    MotionPlanner::Vec<TetherMotionBackendAxes::kCeiling, double> end{};
    MotionPlanner::Vec<TetherMotionBackendAxes::kCeiling, double> center{};
    size_t axis1 = 0;
    size_t axis2 = 1;
    double radius = 0.;
    double startAngle = 0.;
    double sweep = 0.;
};

/// Exact application-side evaluation facade for one MotionPlan window.
/// Positions and velocities match the raw plan except inside annotated
/// arcs, where out-of-plane coordinates are resynchronized exactly to
/// circular angle (and derivatives thereof for velocity).
class TetherBackendSyncedPlan {
public:
    using Plan = MotionPlanner::MotionPlan<TetherMotionBackendAxes::kCeiling, double>;
    using Vec4 = MotionPlanner::Vec<TetherMotionBackendAxes::kCeiling, double>;

    TetherBackendSyncedPlan(std::shared_ptr<Plan> plan,
                            std::vector<TetherBackendMoveMeta> moves);

    Vec4 positionAt(double t) const;
    Vec4 velocityAt(double t) const;
    const Plan& rawPlan() const { return *plan_; }
    const std::shared_ptr<Plan>& planPtr() const { return plan_; }
    bool hasArcSync() const { return hasArcSync_; }

private:
    const TetherBackendMoveMeta* arcAt(size_t piece) const;

    std::shared_ptr<Plan> plan_;
    std::vector<TetherBackendMoveMeta> moves_;
    bool valid_ = false;
    bool hasArcSync_ = false;
};

class TetherMotionBackend final : public IMotionBackend {
public:
    using Plan = MotionPlanner::MotionPlan<TetherMotionBackendAxes::kCeiling, double>;
    using Vec4 = MotionPlanner::Vec<TetherMotionBackendAxes::kCeiling, double>;
    using Limits = MotionPlanner::KinematicLimits<TetherMotionBackendAxes::kCeiling, double>;

#if TETHER_ENABLE_PRESSURE_ADVANCE
    /// Live pressure-advance/extrusion-compensation snapshot.
    using PaParams = PressureAdvanceConfig;
#else
    /// Live pressure-advance snapshot (linear model).
    struct PaParams {
        double advance = 0.;    ///< mm per (mm/s), 0 = disabled
        double smoothTime = 0.; ///< s smoothing window, 0 = raw
        bool active() const { return advance > 0. && smoothTime > 0.; }
    };
#endif

    /// Provider polled at window-plan time (live M900/config values).
    /// Multi-extrusion (#71): returns one config per registered extruder
    /// slot, indexed by extruder index; shorter vectors leave trailing
    /// extruders pressure-advance-inactive. The single-extruder host
    /// adapts by wrapping its one active config in a vector.
    using PaProvider = std::function<std::vector<PaParams>()>;

    struct Config {
        /// Base kinematic limits (XYZ from toolhead config, E from
        /// extruder limits). PA feedforward coupling is applied on top.
        Limits limits{};
        /// Velocity profiler (ParetoTimeEnergy default; coupling-aware).
        MotionPlanner::ProfilerType profiler =
            MotionPlanner::ProfilerType::ParetoTimeEnergy;
        /// Buffered-motion estimate that triggers a lazy window flush
        /// (upstream lookahead kBufferTimeHigh = 1.0s).
        double bufferTimeHighSec = 1.0;
        /// Modal feed before any explicit feed (mm/min).
        double defaultFeedMmPerMin = 3000.;
        /// Corner contract for unblended exact-path junctions. The
        /// CNC-correct default is ExactStop; JunctionDeviation is retained
        /// only as an explicit Klipper compatibility mode.
        MotionPlanner::CornerVelocityMode cornerVelocityMode =
            MotionPlanner::CornerVelocityMode::ExactStop;
        /// Deviation used by the optional JunctionDeviation compatibility
        /// corner-speed heuristic (mm).
        double junctionDeviation = 0.;
        /// Certified geometric corner-blend tolerance (mm). Positive values
        /// realize cornering as actual tangent-continuous geometry instead
        /// of Klipper's unrounded velocity heuristic. Windows containing
        /// native arcs temporarily use ExactPath because move-local arc
        /// synchronization requires the one-piece-per-move invariant.
        double blendTolerance = 0.;
    };

    /// One extrusion-active window's contribution to the backend-wide
    /// pressure-advance velocity profile. Times are absolute print-time
    /// seconds (not executor time) so re-anchored idle gaps are real gaps
    /// in the convolution. qE is the PA-qualified velocity contribution:
    /// positive E velocity while X/Y motion is present, zero otherwise.
    /// Missing ranges implicitly have zero velocity and constant E.
    struct PaSegment {
        double startPrintTime = 0.; ///< absolute window start (s)
        double endPrintTime = 0.;   ///< absolute window end (s)
        double duration = 0.;       ///< window duration (s)
        double dt = 0.;        ///< uniform velocity sample spacing
#if TETHER_ENABLE_PRESSURE_ADVANCE
        PressureAdvanceConfig pa; ///< immutable compensation config
        MotionPlanner::FeedforwardLawPtr law; ///< continuous nonlinear offset law
#else
        double advance = 0.;   ///< PA coefficient active for this window
#endif
        double eStart = 0.;    ///< exact nominal E at startPrintTime
        double eEnd = 0.;      ///< exact nominal E at endPrintTime
        /// Extruder axis slot this segment tracks (3 + extruder index).
        /// Multi-extrusion (#71): every extruder slot owns an
        /// independent PA chain; positions/velocities are read from the
        /// segment's own axis, never a shared E slot.
        size_t axisIndex = 3;
        std::vector<float> qE; ///< qualified E velocity samples (mm/s)
        std::shared_ptr<Plan> plan; ///< exact raw in-window plan
        std::shared_ptr<TetherBackendSyncedPlan> positions; ///< arc-synced nominal positions
    };

    TetherMotionBackend();
    explicit TetherMotionBackend(Config cfg);
    ~TetherMotionBackend() override;

    TetherMotionBackend(const TetherMotionBackend&) = delete;
    TetherMotionBackend& operator=(const TetherMotionBackend&) = delete;

    // -- Binding ------------------------------------------------------

    /// Bind all kinematics steppers (XYZ family) as plan-driven axes.
    /// Call once after kinematics load, before any move.
    void bindKinematicSteppers(const std::vector<host::MCUStepper*>& steppers);

    /**
     * @brief Bind the primary extruder's stepper as the E axis.
     * Pass nullptr to leave E unbound (DummyExtruder / no [extruder]).
     * May only be called while no motion is buffered.
     */
    /**
     * @brief Activate an extruder stepper for subsequent E motion.
     *
     * Upstream toolhead.set_extruder semantics: the logical E coordinate
     * adopts the newly active extruder's own filament position
     * (extrudePos, in continuous machine coordinates). First activation
     * binds the stepper; later activations switch E-axis routing at the
     * current rest state. Inactive extruder steppers keep consuming the
     * window timeline without emitting steps, so reactivation never
     * replays history.
     *
     * This is a rest-state operation: buffered lookahead is finalized
     * transparently, and activation throws ConfigError unless step
     * generation has completed (upstream ACTIVATE_EXTRUDER flushes step
     * generation first — toolchanges only ever happen while idle).
     */
    void activateExtruderStepper(host::MCUStepper* stepper,
                                 double extrudePos);

    /**
     * @brief Bind an extruder stepper to its permanent axis slot.
     *
     * Multi-extrusion (#71): extruder @p extruderIndex owns axis slot
     * 3+extruderIndex for the machine's lifetime. Positions are
     * continuous machine coordinates per slot — independent across
     * extruders — so binding never rebases anything and requires no
     * drained state: slots that did not exist in earlier windows read
     * as constant there and emit no steps. The axis space widens
     * transparently for subsequently planned windows.
     *
     * @param extrudePos  the extruder's current filament position in
     *                    machine coordinates — the slot's initial value.
     */
    void bindExtruderStepper(host::MCUStepper* stepper,
                             size_t extruderIndex, double extrudePos);

    /**@return Runtime axis-space dimension (4 + extra extruder slots). */
    size_t machineDim() const { return machineDim_; }

    /**@return Number of registered extruder slots. */
    size_t numExtruderSlots() const { return extruderSlots_.size(); }

    /// Install the live PA provider (called by ToolHead).
    void setPaProvider(PaProvider provider) { paProvider_ = std::move(provider); }

    /// Replace base kinematic limits (M204 / SET_VELOCITY_LIMIT).
    /// PA coupling is re-applied on top.
    void setBaseLimits(const Limits& limits);

    /// Caller-supplied base limits before PA coupling — test/diagnostic
    /// visibility into the executor configuration.
    const Limits& baseLimits() const { return baseLimits_; }

    // -- IMotionBackend -----------------------------------------------
    MotionBackendKind kind() const override { return MotionBackendKind::TetherKernel; }
    void move(const std::vector<double>& endPos,
              double feedMmPerMin) override;
    bool supportsNativeArcs() const override { return true; }
    void moveArc(const std::vector<double>& endPos,
                 const std::vector<double>& center,
                 MotionArcPlane plane, bool clockwise,
                 double feedMmPerMin) override;
    bool supportsNativeNurbs() const override { return true; }
    void moveNurbs(const MotionNurbsCurveData& curve,
                   double feedMmPerMin) override;
    void flush() override;
    void dwell(double seconds) override;
    void setPosition(const std::vector<double>& newPos) override;
    bool drained() const override;
    double plannedPrintTime() const override;
    void setPrintTimeAnchor(double printTime) override;
    void wipePendingMotion() override;
    void reset() override;

    /**
     * @brief Register a callback for the end of the newest buffered move.
     *
     * This is the backend analogue of upstream Move::timing_callbacks.
     * If no move is buffered the callback is invoked immediately with the
     * end print time of already emitted motion. Otherwise it is invoked
     * when the containing window is planned, with the exact print time at
     * that move's path-piece boundary. In particular, registering an
     * output-pin event does not force a rest-to-rest window flush.
     */
    void registerMoveCallback(std::function<void(double)> callback);

    /// Update the corner contract for subsequently planned windows.
    void setCornerVelocityConfig(
        MotionPlanner::CornerVelocityMode mode, double junctionDeviation,
        double blendTolerance);

    /**
     * @brief Install input-shaper convolution pulses for a Cartesian axis.
     *
     * Trajectory-domain equivalent of upstream input_shaper_set_shaper_params:
     * the backend convolves the continuous Cartesian position function
     * shaped(t) = sum_i a_i * raw(t + t_i) before kinematic projection,
     * instead of wrapping stepper kinematics with a trapq-list convolution
     * the executor cannot populate. Parameters are the upstream raw
     * (unreversed, time-increasing) arrays; invalid data returns false.
     *
     * Like upstream, callers must flush step generation before retiming:
     * already-compressed steps keep the previous convolution.
     */
    bool setInputShaperParams(char axis, int n, const double* a,
                              const double* t);

    /// True when any Cartesian axis has enabled shaper pulses.
    bool inputShapingActive() const;

    /// Positive-time pulse extent — how far the convolution reads into
    /// the future of the raw trajectory.
    double shaperPreActive() const { return shaperPreActive_; }
    /// Negative-time pulse extent — how far the convolution reads into
    /// the past (settling tail length after motion end).
    double shaperPostActive() const { return shaperPostActive_; }

    // -- Inspection ----------------------------------------------------

    /// Raw (unshaped) Cartesian+extruder position over absolute print
    /// time, evaluated across the committed window queue. Positions
    /// outside the committed range clamp to the nearest boundary, which
    /// is exact whenever the machine is at rest there. This is a
    /// diagnostic/introspection view of the nominal continuous trajectory;
    /// MCU step quantization is intentionally downstream of it.
    MotionPlanner::Vec<TetherMotionBackendAxes::kCeiling, double> rawPositionAtPrintTime(double t) const;

    /// Number of plan windows currently queued for step generation.
    size_t pendingWindows() const;
    /// Number of retained cross-window PA profile segments.
    size_t pendingPaSegments() const;

private:
    // Forward decls
    class WindowQueue;
    class AxisStepSource;
    struct AxisBinding;
    class PlanSink;

    friend class PlanSink;

    PaProvider paProvider_;
    Config cfg_;
    Limits limits_{};          ///< limits_ = base + PA coupling (live)
    Limits baseLimits_{};      ///< caller-supplied (pre-coupling)
    std::unique_ptr<WindowQueue> windows_;
    std::unique_ptr<PlanSink> sink_;
    std::unique_ptr<
        tether::motion::executor::MotionExecutor<TetherMotionBackendAxes::kCeiling, double>>
        executor_;

    std::vector<std::unique_ptr<AxisBinding>> bindings_;
    size_t extruderBinding_ = SIZE_MAX; ///< bindings_ index of the active
                                        ///< extruder (PA coupling target)
    /// Multi-extrusion (#71): extruder index -> bindings_ index. Each
    /// extruder owns axis slot 3+index permanently; positions are
    /// independent continuous machine coordinates per slot, so no
    /// rebase ever happens on extruder switches. The vector is indexed
    /// by registration order and entries are SIZE_MAX until bound.
    std::vector<size_t> extruderSlots_;
    /// Runtime axis-space dimension: 4 (XYZE) plus any extruder slots
    /// beyond the first. Grows monotonically as extruders bind.
    size_t machineDim_ = TetherMotionBackendAxes::kMachineDimXYZE;

    double timeOffset_ = 0.;   ///< plannedPrintTime = timeOffset_ + executor_.timeSec()
    double pendingEstSec_ = 0.;///< buffered-motion estimate for lazy flush

    /// Multi-extrusion (#71): independent cross-window PA chain per
    /// extruder slot, indexed by extruder index (axis slot - 3). Each
    /// chain only grows on windows where its extruder axis is active.
    std::vector<std::deque<PaSegment>> paChains_;
    /// Per-extruder PA configuration snapshot (indexed by extruder
    /// index), refreshed from the provider. Extruders without PA carry
    /// an inactive default config.
    std::vector<PaParams> paConfigs_;
#if TETHER_ENABLE_PRESSURE_ADVANCE
    /// Per-extruder nonlinear feedforward law snapshots, parallel to
    /// paConfigs_.
    std::vector<MotionPlanner::FeedforwardLawPtr> paLaws_;
#endif

    /// Cartesian input-shaper pulses in internal convolution form
    /// (reversed, normalized, centroid-shifted — same transformation as
    /// upstream init_shaper). numPulses == 0 disables the axis.
    ShaperPulses shaperPulses_[3];
    double shaperPreActive_ = 0.;  ///< max positive pulse time over axes
    double shaperPostActive_ = 0.;///< max negative pulse extent over axes

    /// Metadata parallel to the executor's pending-move list. Moves are
    /// transferred to planningMoveMeta_ only for the synchronous duration
    /// of executor_->flush(), allowing PlanSink to attach them to the
    /// emitted window without changing the generic executor interface.
    std::vector<TetherBackendMoveMeta> pendingMoveMeta_;
    std::vector<TetherBackendMoveMeta> planningMoveMeta_;
    /// Move-end callbacks parallel to the metadata vectors (outer index
    /// is input move/path piece; inner vector preserves registration order).
    std::vector<std::vector<std::function<void(double)>>> pendingMoveCallbacks_;
    std::vector<std::vector<std::function<void(double)>>> planningMoveCallbacks_;
    /// Crude queued-motion time estimate parallel to pendingMoveMeta_.
    /// Rolling flushes consume only their emitted prefix; retaining the
    /// unemitted tail's estimate keeps the lazy high-water mark honest.
    std::vector<double> pendingMoveEstSec_;

    void refreshPaCoupling(bool force = false);
    /// Ingest a host absolute-position vector into the executor's
    /// ceiling-wide position representation. Copies slots the host
    /// knows about and verifies no motion hides in slots the backend
    /// has no bound extruder for — silent coordinate loss would be
    /// motion corruption, so that case throws.
    Vec4 ingestTargetPosition(const std::vector<double>& endPos);
    void flushRolling();
    void addBinding(host::MCUStepper* stepper, bool isExtruder,
                    size_t axisIndex = 3);
};

} // namespace tether::klipper::motion

#endif // TETHER_KLIPPER_MOTION_TETHERMOTIONBACKEND_HPP
