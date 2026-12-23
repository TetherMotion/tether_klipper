#ifndef TETHER_KLIPPER_MOTION_TETHERMOTIONBACKEND_HPP
#define TETHER_KLIPPER_MOTION_TETHERMOTIONBACKEND_HPP

// TetherKernel motion backend for ToolHead.
//
// Moves arrive as validated (endPos, feed) pairs from ToolHead::move.
// They are buffered in a tether::motion::executor::MotionExecutor<4>
// (windowed MotionPlanBuilder + VelocityProfiler), and each finished
// MotionPlan window is realized by sampling per-stepper position
// functions into lookup tables. The tables feed
// itersolveGenStepsRange — the same secant/bisection step solver the
// TrapQ path uses — through per-stepper IStepSource objects installed
// on the steppers' SyncEmitters. StepCompress, StepperSync ordering,
// MCU clock sync, and queue_step wire encoding are unchanged.
//
// Kinematics: each bound stepper samples the plan's Cartesian position
// through either its linear cartProj (cartesian-family fast path) or
// itersolveCalcPositionFromCoord (delta/idex/forward-kinematics
// fallback — the same projection set_position uses).
//
// Pressure advance: applied analytically when building the E-axis
// position table (triangular-kernel smoothed E velocity, gated to
// segments with X/Y motion and positive flow — matching upstream's
// per-move PA flag). Planner-side feedforward coupling mirrors
// MotionDispatcher::setPressureAdvanceConfig.
//
// Limitations (V1):
//  - Windows are velocity breaks: the executor plans each window
//    rest-to-rest, so motion pauses briefly at window boundaries
//    (cadence ~ lookahead buffer time).
//  - Only the primary extruder axis (index 3) is representable;
//    additional extra axes are rejected at configuration time.
//  - Linear pressure advance only for the application side.

#include <array>
#include <cstddef>
#include <deque>
#include <functional>
#include <memory>
#include <vector>

#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/motion/MotionBackend.hpp"
#include "tether/klipper/motion/MotionTranslator.hpp"
#include "tether/klipper/motion/StepperSync.hpp"
#include "tether/motion_planner/executor/MotionExecutor.hpp"

namespace tether::klipper::motion {

class TetherMotionBackend final : public IMotionBackend {
public:
    using Plan = MotionPlanner::MotionPlan<4, double>;
    using Vec4 = MotionPlanner::Vec<4, double>;
    using Limits = MotionPlanner::KinematicLimits<4, double>;

    /// Live pressure-advance snapshot (linear model).
    struct PaParams {
        double advance = 0.;    ///< mm per (mm/s), 0 = disabled
        double smoothTime = 0.; ///< s smoothing window, 0 = raw
        bool active() const { return advance > 0. && smoothTime > 0.; }
    };

    /// Provider polled at window-plan time (live M900/config values).
    using PaProvider = std::function<PaParams()>;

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
        /// Plan-window sampling: target samples per window for the
        /// per-stepper position tables.
        size_t windowTableSamples = 20000;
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
    void bindExtruderStepper(host::MCUStepper* stepper);

    /// Install the live PA provider (called by ToolHead).
    void setPaProvider(PaProvider provider) { paProvider_ = std::move(provider); }

    /// Replace base kinematic limits (M204 / SET_VELOCITY_LIMIT).
    /// PA coupling is re-applied on top.
    void setBaseLimits(const Limits& limits);

    // -- IMotionBackend -----------------------------------------------
    MotionBackendKind kind() const override { return MotionBackendKind::TetherKernel; }
    void move(const std::vector<double>& endPos,
              double feedMmPerMin) override;
    void flush() override;
    void dwell(double seconds) override;
    void setPosition(const std::vector<double>& newPos) override;
    bool drained() const override;
    double plannedPrintTime() const override;
    void setPrintTimeAnchor(double printTime) override;
    void wipePendingMotion() override;
    void reset() override;

    // -- Inspection ----------------------------------------------------

    /// Number of plan windows currently queued for step generation.
    size_t pendingWindows() const;

private:
    // Forward decls
    class WindowQueue;
    class AxisStepSource;
    struct AxisBinding;
    class PlanSink;

    friend class PlanSink;

    struct PaParams lastPa_{};
    PaProvider paProvider_;
    Config cfg_;
    Limits limits_{};          ///< limits_ = base + PA coupling (live)
    Limits baseLimits_{};      ///< caller-supplied (pre-coupling)
    bool paCoupled_ = false;

    std::unique_ptr<WindowQueue> windows_;
    std::unique_ptr<PlanSink> sink_;
    std::unique_ptr<
        tether::motion::executor::MotionExecutor<4, double>>
        executor_;

    std::vector<std::unique_ptr<AxisBinding>> bindings_;
    size_t extruderBinding_ = SIZE_MAX; ///< bindings_ index of E axis

    double timeOffset_ = 0.;   ///< plannedPrintTime = timeOffset_ + executor_.timeSec()
    double pendingEstSec_ = 0.;///< buffered-motion estimate for lazy flush

    void refreshPaCoupling(bool force = false);
    void addBinding(host::MCUStepper* stepper, bool isExtruder);
};

} // namespace tether::klipper::motion

#endif // TETHER_KLIPPER_MOTION_TETHERMOTIONBACKEND_HPP
