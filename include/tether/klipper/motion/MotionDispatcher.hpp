/**
 * @file MotionDispatcher.hpp
 * @brief Bridge G-code move callbacks to the Klipper protocol motion path.
 *
 * @details
 * MotionDispatcher connects the host-emulator's G-code `move` callback to the
 * real Klipper wire protocol:
 *
 *   move(x, y, z, e, speed_mm_s)
 *     -> MotionSegment (linear, from current to target position)
 *     -> MotionPlanBuilder -> MotionPlan<4>
 *     -> MotionTranslator<4> -> std::vector<AxisStepSequence>
 *     -> sendCallback (typically KlippyHost::sendStepSequences)
 *
 * This is the missing link between KlippyInstance (the host emulator / object
 * model) and KlippyHost + KlipperDevice (the protocol + motion execution).
 *
 * Usage:
 * @code
 *   MotionDispatcher::Config dcfg{
 *       .axisConfigs = {{{80,0},{80,0},{400,0},{500,0}}},
 *       .axisOids    = {0, 1, 2, 3},
 *       .clockFreqHz = 180000000,
 *       .sampleIntervalSec = 0.0001,
 *   };
 *   MotionDispatcher disp(dcfg);
 *   disp.setSendCallback([&](const auto& seqs){ return host.sendStepSequences(seqs); });
 *   disp.setClockProvider([&](){ return host.clockSync().mcuClockNow(); });
 *   disp.setKinematicsTransform(kt);
 *   // Wire into KlippyInstance:
 *   cb.move = [&](double x,double y,double z,double e,double s){ disp.move(x,y,z,e,s); };
 * @endcode
 */

#pragma once

// Generated feature flags (TETHER_ENABLE_*). Including it here keeps
// feature-gated declarations identical between the library and consumers.
#if __has_include("tether/TetherConfig.hpp")
#include "tether/TetherConfig.hpp"
#endif

#include "tether/klipper/motion/MotionTranslator.hpp"
#include "tether/klipper/motion/ExtrusionFlowTracker.hpp"
#include "tether/motion_planner/MotionPlan.hpp"
#include "tether/motion_planner/MotionSegment.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

namespace tether::klipper::motion {

/**@brief Configuration for the MotionDispatcher. */
struct MotionDispatcherConfig {
    std::array<AxisConfig, 4> axisConfigs = {{
        {80.0, false}, {80.0, false}, {400.0, false}, {500.0, false}
    }};
    std::array<uint8_t, 4> axisOids = {0, 1, 2, 3};
    uint32_t clockFreqHz = 180000000;
    /**Sample interval for MotionTranslator discretization (seconds). */
    double sampleIntervalSec = 0.0001;
    /**Kinematic limits for the MotionPlanBuilder. */
    MotionPlanner::KinematicLimits<4, double> limits{};
    /**Velocity profiler type (default: ParetoTimeEnergy). */
    MotionPlanner::ProfilerType profilerType =
        MotionPlanner::ProfilerType::ParetoTimeEnergy;
#if TETHER_ENABLE_PRESSURE_ADVANCE
    /**Pressure advance configuration for the extruder axis. */
    PressureAdvanceConfig pressureAdvance{};
#endif
};

/**@brief Bridges G-code move callbacks to the Klipper queue_step protocol path. */
class MotionDispatcher {
public:
    using Config = MotionDispatcherConfig;

    /**
     * @brief Callback that ships translated step sequences to the device.
     * @return Number of queue_step commands actually enqueued.
     */
    using SendCallback = std::function<size_t(const std::vector<AxisStepSequence>&)>;

    /**@brief Returns the current MCU clock (ticks) used as the startClock. */
    using ClockProvider = std::function<uint32_t()>;

    explicit MotionDispatcher(Config config = Config{})
        : config_(std::move(config))
        , translator_(config_.axisConfigs, config_.axisOids) {
        // Reasonable default limits if caller left them zeroed.
        std::ranges::replace_if(config_.limits.axis.maxVelocity,    [](auto v) { return v <= 0; }, 200.0);
        std::ranges::replace_if(config_.limits.axis.maxAcceleration, [](auto v) { return v <= 0; }, 2000.0);
        std::ranges::replace_if(config_.limits.axis.maxJerk,         [](auto v) { return v <= 0; }, 20000.0);
        if (config_.limits.path.maxPathVelocity <= 0)      config_.limits.path.maxPathVelocity = 200.0;
        if (config_.limits.path.maxPathAcceleration <= 0)  config_.limits.path.maxPathAcceleration = 2000.0;
        configuredProfilerType_ = config_.profilerType;
#if TETHER_ENABLE_PRESSURE_ADVANCE
        setPressureAdvanceConfig(config_.pressureAdvance);
#endif
    }

    /**
     * @brief Set the callback that sends step sequences to the device.
     * @param cb  Invoked once per translated move with the encoded
     *            queue_step commands; called from move()'s context.
     */
    void setSendCallback(SendCallback cb) { send_ = std::move(cb); }

    /**
     * @brief Set the clock provider (returns current MCU clock in ticks).
     * @param cp  Callable producing the device's MCU clock ticks; used to
     *            schedule the first step time of each sequence.
     */
    void setClockProvider(ClockProvider cp) { clock_ = std::move(cp); }

    /**
     * @brief Set the kinematics transform (Cartesian/CoreXY/Delta/...).
     * @param kt  Copied transform applied before motion segmentation.
     */
    void setKinematicsTransform(const KinematicsTransform& kt) {
        translator_.setKinematicsTransform(kt);
    }

#if TETHER_ENABLE_PRESSURE_ADVANCE
    /**
     * @brief Update pressure advance config at runtime.
     * Allows G-code (M900 / SET_PRESSURE_ADVANCE) to enable/disable
     * and tune PA without recreating the dispatcher.
     *
     * Beyond the application-side offset (translator), this synchronizes
     * the planner-side feedforward coupling: while linear PA is active,
     * the extruder axis carries the PA coefficient as a velocity-
     * feedforward coupling and moves are planned with the coupling-aware
     * Pareto analytical planner, so the *physical* extruder demand —
     * nominal kinematics amplified by the PA derivative chain — is what
     * the per-axis limits constrain. The caller-configured profiler is
     * restored when PA is disabled or zeroed. The classic PA gate
     * applies (`feedforwardRequiresOtherAxes`): no coupling on
     * extrusion-only motion, matching the application side which never
     * offsets retractions. Non-linear compensation models couple through
     * their exact law objects — power-law algebraically, Cross-WLF via
     * a spline of the exact pressure inversion (documented in
     * docs/extrusion/PressureAdvance.md).
     *
     * Since every move builds its MotionPlanBuilder from the live
     * config_, the sync takes effect on the next move — no dispatcher
     * recreation needed.
     *
     * @param pa  New config (enable flag, coefficient, smoothing).
     */
    void setPressureAdvanceConfig(const PressureAdvanceConfig& pa) {
        translator_.setPressureAdvanceConfig(pa);
        // The translator's copy is the effective configuration: for the
        // CrossWlf model it lazily builds the {Q,T}→P LUT from the
        // rheology parameters when the caller supplied none, and both
        // sides must share that one instance.
        const PressureAdvanceConfig& effPa = translator_.pressureAdvanceConfig();
        auto& ff = config_.limits.axis.velocityFeedforward;
        auto& gate = config_.limits.axis.feedforwardRequiresOtherAxes;
        auto& laws = config_.limits.axis.feedforwardLaws;
        const size_t eAxis = effPa.extruderAxis;

        // Build the planner-side coupling: scalar coefficient for the
        // linear model, exact nonlinear law object for power-law and
        // Cross-WLF (see buildFeedforwardLaw). The mathematical form
        // the planner constrains is the same demand chain the
        // translator applies when generating steps.
        MotionPlanner::FeedforwardLawPtr law = buildFeedforwardLaw(effPa);
        double linearCoeff = 0.0;
        bool couple = false;
        if (effPa.enabled &&
            effPa.model == ExtrusionCompensationModel::Linear &&
            effPa.pressureAdvance > 0.0) {
            linearCoeff = effPa.pressureAdvance;
            couple = true;
        } else if (law) {
            couple = true;
        }

        if (couple && eAxis < ff.size()) {
            ff[eAxis] = linearCoeff;
            gate[eAxis] = true;
            laws[eAxis] = law;
            // Only the Pareto analytical planner evaluates per-axis and
            // feedforward-coupled constraints; path-level profilers
            // (SCurve) would silently ignore the coupling. Limit
            // correctness takes precedence over step-generation latency.
            config_.profilerType =
                MotionPlanner::ProfilerType::ParetoTimeEnergy;
        } else {
            if (eAxis < ff.size()) {
                ff[eAxis] = 0.0;
                gate[eAxis] = false;
                laws[eAxis].reset();
            }
            config_.profilerType = configuredProfilerType_;
        }
    }

    /**
     * @brief Get the current pressure advance config.
     * @return reference to the translator's live config; remains valid
     *         until the translator is destroyed or reconfigured.
     */
    const PressureAdvanceConfig& pressureAdvanceConfig() const {
        return translator_.pressureAdvanceConfig();
    }
#endif

    /**@return The profiler type moves are currently planned with.
     * May differ from the caller-configured type while PA coupling is
     * active (see setPressureAdvanceConfig). */
    MotionPlanner::ProfilerType activeProfilerType() const {
        return config_.profilerType;
    }

    /**@return The kinematic limits moves are currently planned with,
     * including any active feedforward-coupling coefficients. */
    const MotionPlanner::KinematicLimits<4, double>& activeLimits() const {
        return config_.limits;
    }

    /**
     * @brief Set/override the current position (mm). Used after homing/G92.
     * @param pos  Logical (x, y, z, e) position in mm.
     */
    void setPosition(std::array<double, 4> pos) { current_ = pos; }

    /**
     * @brief Set the shared extrusion-flow tracker. When set, each move
     * updates the tracker with the per-move E-axis velocity so the
     * flow-adaptive heater compensation can react to flow changes.
     * @param tracker  Shared tracker; nullptr detaches it.
     */
    void setFlowTracker(std::shared_ptr<ExtrusionFlowTracker> tracker) {
        flowTracker_ = std::move(tracker);
    }

    /**
     * @brief Get the flow tracker (may be null).
     * @return the installed tracker, or nullptr when none is set.
     */
    std::shared_ptr<ExtrusionFlowTracker> flowTracker() const {
        return flowTracker_;
    }

    /**@return The current logical position (mm). */
    std::array<double, 4> position() const { return current_; }

    /**
     * @brief Execute a linear move to (x, y, z, e) at speed_mm_s (mm/s).
     * @param x           Target X position in mm.
     * @param y           Target Y position in mm.
     * @param z           Target Z position in mm.
     * @param e           Target extruder position in mm.
     * @param speed_mm_s  Move speed in mm/s.
     * @return Number of queue_step commands dispatched, or 0 if no send
     *         callback is set / no motion is needed.
     */
    size_t move(double x, double y, double z, double e, double speed_mm_s) {
        if (!send_) return 0;

        std::array<double, 4> target{x, y, z, e};
        bool anyMove = false;
        for (size_t i = 0; i < 4; ++i) {
            if (std::abs(target[i] - current_[i]) > 1e-9) { anyMove = true; break; }
        }
        if (!anyMove) return 0;

        // MotionSegment expects feedrate in mm/min; speed_mm_s is mm/s.
        double feedMmMin = std::max(speed_mm_s * 60.0, 1.0);

        MotionPlanner::MotionSegmentList segments;
        MotionPlanner::Vec<4> startVec{current_[0], current_[1], current_[2], current_[3]};
        MotionPlanner::Vec<4> endVec{target[0], target[1], target[2], target[3]};
        segments.append(MotionPlanner::MotionSegment::linear(startVec, endVec, feedMmMin));

        MotionPlanner::MotionPlanBuilder<4, double> builder(
            config_.limits, {}, config_.profilerType);
        auto plan = builder.build(segments, feedMmMin);
        if (plan.totalDuration() <= 0.0) {
            current_ = target;
            return 0;
        }

        uint32_t startClock = clock_ ? clock_() : 0;
        auto seqs = translator_.translate(plan, config_.clockFreqHz,
                                          config_.sampleIntervalSec, startClock);
        size_t dispatched = send_(seqs);

        // Feed the shared flow tracker with the per-move E-axis velocity
        // (mm/s) so the flow-adaptive heater compensation can react.
        if (flowTracker_) {
            const double dE = target[3] - current_[3];
            const double dt = plan.totalDuration();
            const double vE = (dt > 0.0) ? dE / dt : 0.0;
            flowTracker_->setExtruderVelocityMmPerS(vE, dt);
        }

        current_ = target;
        return dispatched;
    }

private:
    Config config_;
    MotionTranslator<4, double> translator_;
    SendCallback send_;
    ClockProvider clock_;
    std::array<double, 4> current_{0, 0, 0, 0};
    std::shared_ptr<ExtrusionFlowTracker> flowTracker_;
    /**< Caller-configured profiler, restored when PA coupling disengages. */
    MotionPlanner::ProfilerType configuredProfilerType_ =
        MotionPlanner::ProfilerType::ParetoTimeEnergy;
};

} // namespace tether::klipper::motion
