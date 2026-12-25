/**
 * @file MotionTranslator.hpp
 * @brief Translate a Tether MotionPlan into Klipper queue_step sequences.
 *
 * @details
 * The MotionTranslator samples a Tether MotionPlan at regular intervals and
 * converts the per-axis position into step counts for each stepper. For each
 * axis, it computes the step interval, count, and add (acceleration delta)
 * that best reproduce the planned motion.
 *
 * The translation process:
 *   1. Sample the MotionPlan at the planner's sample interval.
 *   2. For each axis, compute the cumulative step count (position * stepsPerMm).
 *   3. Group consecutive steps into queue_step commands with constant or
 *      linearly-changing interval (acceleration via `add`).
 *   4. Emit StepCommand sequences per axis, tagged with the starting MCU clock.
 *
 * This replaces Klipper's motion kernel entirely: Tether's MotionPlanner does
 * all the trajectory generation; the translator just discretizes it into the
 * Klipper wire format.
 */

#pragma once

// Generated feature flags (TETHER_ENABLE_*). Including it here keeps
// feature-gated declarations identical between the library and consumers.
#if __has_include("tether/TetherConfig.hpp")
#include "tether/TetherConfig.hpp"
#endif

#include "tether/klipper/objects/Stepper.hpp"
#include "tether/kinematics/KinematicsTransform.hpp"
#include "tether/motion_planner/MotionPlan.hpp"
#include "tether/motion_planner/FeedforwardLaw.hpp"

#if TETHER_ENABLE_PRESSURE_ADVANCE
#include "tether/control/extrusion/ExtrusionPressureModels.hpp"
#include "tether/control/extrusion/LTIFrequencyDomainDeconvolver.hpp"
#include "tether/control/extrusion/PressureFlowLut.hpp"
#include "tether/motion_planner/analytical/extrusion/AnalyticalExtrusionTypes.hpp"
#include "tether/motion_planner/analytical/extrusion/AnalyticalLinearPressureAdvance.hpp"
#include "tether/motion_planner/analytical/extrusion/AnalyticalPowerLawPressureAdvance.hpp"
#include "tether/motion_planner/analytical/extrusion/AnalyticalCrossWLFPressureAdvance.hpp"
#include "tether/motion_planner/analytical/ParetoTimeEnergyOptimalVelocityPlanner.hpp"
#endif

#include <cstdint>
#include <vector>
#include <array>
#include <span>
#include <functional>
#include <cmath>
#include <algorithm>
#include <memory>

namespace tether::klipper::motion {

/**@brief Per-axis translation config. */
struct AxisConfig {
    /**Steps per millimeter for this axis. */
    double stepsPerMm = 80.0;
    /**Direction invert (true = reverse direction). */
    bool invertDirection = false;
};

#if TETHER_ENABLE_PRESSURE_ADVANCE
/**@brief Compensation model selector. `Linear` reproduces classic Klipper PA. */
enum class ExtrusionCompensationModel {
    Linear, /**< Classic Newtonian PA: δe = PA · v_e (default) */
    PowerLaw, /**< Power-law: δe = K_base · (v_e·A_f)^n */
    CrossWlf, /**< Cross-WLF LUT: δe = (βV_m/A_f) · P_LUT(Q, T) */
    LTIDeconv /**< LTI inverse-filter deconvolution: E_cmd is the
                   continuous convolution of the nominal extrusion
                   position with the regularized inverse of the measured
                   nozzle-pressure impulse response. Mutually exclusive
                   with the PA models by construction of this selector. */
};

/**
 * @brief Pressure advance / extrusion-compensation configuration.
 *
 * This extends the classic Klipper PA with non-Newtonian models. The default
 * model is `Linear` with `pressureAdvance = 0`, which reproduces the existing
 * behavior exactly (zero compensation). PA is applied only when `enabled`
 * is true AND the model's effective gain is non-zero.
 *
 * For `PowerLaw`:
 *   - `powerLawBaseGain` = K_base = βV_m·C_n/A_f [filament-mm / (mm³/s)^n]
 *   - `flowIndex` = n (1 = Newtonian limit → equivalent to Linear)
 * For `CrossWlf`:
 *   - `crossWlfCompressibilityOverArea` = βV_m/A_f [mm/Pa]
 *   - `lut` must be set to a built {Q,T}→P table
 *   - `meltTempC` is the melt-temperature estimate used for the LUT lookup
 *     (typically fed from a MeltZoneThermalObserver at runtime).
 */
struct PressureAdvanceConfig {
    bool enabled = false; /**< Runtime enable/disable (default: off) */
    double pressureAdvance = 0.0; /**< Linear PA amount in seconds */
    double smoothTime = 0.0; /**< Smoothing window in seconds (0 = no smoothing) */
    size_t extruderAxis = 3; /**< Axis index of the extruder (typically 3 = E) */

    /**@brief Compensation model (default Linear = classic PA). */
    ExtrusionCompensationModel model = ExtrusionCompensationModel::Linear;

    /**@brief Filament diameter [mm] (used for PowerLaw/CrossWlf flow). */
    double filamentDiameterMm = 1.75;

    // --- PowerLaw model parameters ---
    /**@brief K_base for the power-law model [filament-mm / (mm³/s)^n]. */
    double powerLawBaseGain = 0.0;
    /**@brief Flow index n (1 = Newtonian limit). */
    double flowIndex = 1.0;
    /**@brief Maximum absolute compensation [mm] (safety clamp). */
    double maxCompensation = 0.5;

    // --- CrossWlf model parameters ---
    /**@brief βV_m/A_f for the Cross-WLF model [mm/Pa]. */
    double crossWlfCompressibilityOverArea = 0.0;
    /**@brief Melt-temperature estimate [°C] for the LUT lookup. */
    double meltTempC = 210.0;
    /**@brief Shared {Q,T}→P lookup table. When null at
     * setPressureAdvanceConfig time and the CrossWlf model is active,
     * a table is built from the rheology parameters below — see
     * setPressureAdvanceConfig. */
    std::shared_ptr<tether::control::extrusion::PressureFlowLut> lut;

    // --- CrossWlf rheology (used for the lazy LUT build) ---
    /**@brief Cross-WLF rheology parameters (η_ref, τ*, n, C1, C2, T_ref). */
    tether::control::extrusion::CrossWlfParams crossWlfRheology;
    /**@brief Nozzle bore diameter [mm] for the LUT build. */
    double nozzleDiameterMm = 0.4;
    /**@brief Nozzle/melt-zone length [mm] for the LUT build. */
    double nozzleLengthMm = 10.0;
    // --- LTIDeconv model parameters ---
    /**@brief Sample period of the impulse-response coefficients [s]. */
    double deconvDt = 0.0;
    /**@brief Measured nozzle-pressure impulse response h[n], DC-gain 1. */
    std::vector<double> deconvImpulseResponse;
    /**@brief Tikhonov regularization λ for the inverse filter. */
    double deconvLambda = 1e-6;
    /**
     * @brief Regularized inverse-filter taps in convolution form:
     *        (weight, time-offset) pairs relative to the evaluation
     *        instant, normalized to sum to one so rest-to-rest extrusion
     *        volume is conserved exactly. Computed once from the impulse
     *        response by computeDeconvTaps(); empty when the model is not
     *        LTIDeconv.
     */
    std::vector<std::pair<double, double>> deconvTaps;

};

/**
 * @brief Build the normalized inverse-filter convolution taps for the
 *        LTIDeconv compensation model.
 *
 * Uses the Tikhonov/Wiener-regularized spectral inverse of the measured
 * impulse response (Tether LTIFrequencyDomainDeconvolver), causally
 * aligned by the group delay, then normalizes the tap weights to sum to
 * one. The normalization enforces exact filament conservation at rest-
 * to-rest boundaries; for a DC-gain-1 impulse response the correction
 * is small. Returns false when the impulse response is empty or
 * degenerate (all-zero), or dt is non-positive.
 */
bool computeDeconvTaps(PressureAdvanceConfig& pa);

/**
 * @brief Build the planner-side feedforward law for a PA configuration.
 *
 * Converts the application-side compensation model into the exact
 * mathematical object the velocity planner's coupled-constraint
 * algebra consumes (see `MotionPlanner::FeedforwardLaw`):
 *
 * - `Linear` → no law object; the caller uses the scalar
 *   `velocityFeedforward` coefficient directly (the degenerate linear
 *   law — the classical algebra applies bit-exactly).
 * - `PowerLaw` → `PowerLawFeedforward` with the application's exact
 *   offset law δe = K_base·(v_e·A_f)ⁿ, one-sided (zero for reverse
 *   flow) and clamped at `maxCompensation`, with the low-end
 *   linearization that caps the divergent shear-thinning gain.
 * - `CrossWlf` → `SplineFeedforwardLaw` sampling the LUT's pressure
 *   response at the LUT's own flow knots (plus interval midpoints and
 *   the physical origin (0,0)), evaluated at the configured melt
 *   temperature, scaled by βV_m/A_f and clamped exactly as the
 *   application does. The spline is continuously differentiable — the
 *   planner-side model of the same physical curve the application
 *   samples bilinearly (the bilinear LUT's derivative jumps are
 *   discretization artifacts, not physics; see
 *   docs/extrusion/PressureAdvance.md).
 *
 * @param pa Pressure-advance configuration.
 * @return Law object, or nullptr when the configuration yields no
 *         coupling (disabled, zero gain, missing LUT).
 */
inline MotionPlanner::FeedforwardLawPtr buildFeedforwardLaw(
    const PressureAdvanceConfig& pa) {
    if (!pa.enabled) return nullptr;
    const double filamentArea =
        M_PI * pa.filamentDiameterMm * pa.filamentDiameterMm / 4.0;
    switch (pa.model) {
    case ExtrusionCompensationModel::Linear:
        // Scalar coefficient path — no law object.
        return nullptr;
    case ExtrusionCompensationModel::PowerLaw: {
        // maxCompensation <= 0 clamps every offset to zero application-
        // side — compensation disabled, hence no law and no coupling
        // (the law class itself treats a zero clamp as "unclamped",
        // so it must never be constructed for that configuration).
        if (pa.powerLawBaseGain <= 0.0 || pa.flowIndex <= 0.0 ||
            pa.maxCompensation <= 0.0) {
            return nullptr;
        }
        return std::make_shared<MotionPlanner::PowerLawFeedforward>(
            pa.powerLawBaseGain, pa.flowIndex, filamentArea,
            pa.maxCompensation);
    }
    case ExtrusionCompensationModel::CrossWlf: {
        if (pa.crossWlfCompressibilityOverArea <= 0.0 ||
            pa.maxCompensation <= 0.0 ||
            !pa.lut || pa.lut->empty() ||
            pa.lut->flowAxis().size() < 2 || filamentArea <= 0.0) {
            return nullptr;
        }
        // Velocity grid: physical origin plus the LUT's flow knots
        // converted to filament velocity, with one midpoint per
        // interval for spline fidelity. Offsets replicate the
        // application exactly: βV_m/A_f · P_LUT(Q, T_melt), clamped.
        std::vector<double> qs;
        const auto& fa = pa.lut->flowAxis();
        qs.reserve(fa.size() * 2);
        for (const double q : fa) {
            if (q > 0.0) qs.push_back(q);
        }
        if (qs.size() < 2) return nullptr;
        std::vector<double> gridQ;
        gridQ.push_back(0.0);
        for (size_t i = 0; i < qs.size(); ++i) {
            gridQ.push_back(qs[i]);
            if (i + 1 < qs.size()) {
                gridQ.push_back(0.5 * (qs[i] + qs[i + 1]));
            }
        }
        std::sort(gridQ.begin(), gridQ.end());
        gridQ.erase(std::unique(gridQ.begin(), gridQ.end(),
                                [](double a, double b) {
                                    return b - a < 1e-12;
                                }),
                    gridQ.end());
        std::vector<double> velocities, offsets;
        velocities.reserve(gridQ.size());
        offsets.reserve(gridQ.size());
        for (const double q : gridQ) {
            const double v = q / filamentArea;
            double off = 0.0;
            if (q > 0.0) {
                const double P = pa.lut->pressure(q, pa.meltTempC);
                off = pa.crossWlfCompressibilityOverArea * P;
                off = std::clamp(off, -pa.maxCompensation,
                                 pa.maxCompensation);
            }
            velocities.push_back(v);
            offsets.push_back(off);
        }
        // Clamp-region truncation: the application's offset is exactly
        // constant beyond the compensation clamp, so the law's
        // derivatives vanish there. Fitting the spline through the flat
        // clamped knots would ring at the knee — a phantom curvature
        // that neither the application nor the physics has, and which
        // the quadratic demand term h·a² would amplify into spurious
        // constraint tightening (or, sign-dependent, masking). Truncate
        // the grid at the exact clamp-entry velocity instead: the
        // spline interpolates only the smooth unclamped response and
        // the law's constant extrapolation reproduces the clamp exactly.
        if (pa.maxCompensation > 0.0) {
            for (size_t i = 1; i < offsets.size(); ++i) {
                if (std::abs(offsets[i]) >= pa.maxCompensation - 1e-15) {
                    // Exact clamp entry by linear interpolation of the
                    // offset curve between the last unclamped knot and
                    // the first clamped one.
                    const double o0 = std::abs(offsets[i - 1]);
                    const double o1 = std::abs(offsets[i]);
                    double vEntry = velocities[i];
                    if (o1 > o0) {
                        const double w =
                            (pa.maxCompensation - o0) / (o1 - o0);
                        vEntry = velocities[i - 1] +
                                 w * (velocities[i] - velocities[i - 1]);
                    }
                    velocities.resize(i);
                    offsets.resize(i);
                    if (vEntry > velocities.back() + 1e-12) {
                        velocities.push_back(vEntry);
                        offsets.push_back(std::copysign(
                            pa.maxCompensation, offsets.back()));
                    }
                    break;
                }
            }
        }
        // Grid must be strictly increasing in v for the spline.
        for (size_t i = 1; i < velocities.size(); ++i) {
            if (!(velocities[i] > velocities[i - 1])) return nullptr;
        }
        return std::make_shared<MotionPlanner::SplineFeedforwardLaw>(
            std::move(velocities), std::move(offsets));
    }
    }
    return nullptr;
}

/**
 * @brief True when the configuration produces any coupling at all —
 * linear coefficient or nonlinear law — for planning purposes.
 */
inline bool feedforwardCouplingActive(const PressureAdvanceConfig& pa) {
    if (!pa.enabled) return false;
    if (pa.model == ExtrusionCompensationModel::Linear) {
        return pa.pressureAdvance > 0.0;
    }
    return buildFeedforwardLaw(pa) != nullptr;
}

/**
 * @brief Ensure that a Cross-WLF configuration owns a pressure/flow LUT.
 *
 * When a Cross-WLF configuration is active but carries no LUT, build one
 * from its rheology parameters in-place. Both the application-side offset
 * and the planner-side feedforward law then share the same immutable table.
 * The flow axis spans 0–60 mm³/s with geometric growth for low-flow
 * resolution where the shear-thinning response is steepest; the temperature
 * axis covers the normal hotend operating range. No-op for other models,
 * inactive configurations, or configurations that already carry a table.
 *
 * @param pa Configuration to complete in-place.
 */
inline bool computeDeconvTaps(PressureAdvanceConfig& pa)
{
    pa.deconvTaps.clear();
    if (pa.model != ExtrusionCompensationModel::LTIDeconv)
        return true;
    if (pa.deconvDt <= 0. || pa.deconvImpulseResponse.empty())
        return false;
    double hSum = 0., hPeak = 0.;
    for (const double v : pa.deconvImpulseResponse) {
        hSum += v;
        hPeak = std::max(hPeak, std::fabs(v));
    }
    if (hSum <= 0. || hPeak <= 0.)
        return false;

    control::extrusion::LTIDeconvolutionParams params;
    params.lambda = pa.deconvLambda;
    control::extrusion::LTIFrequencyDomainDeconvolver deconv(params);
    deconv.setImpulseResponse(pa.deconvImpulseResponse);
    deconv.precomputeInverseFilter();
    const std::vector<double>& hInv = deconv.inverseFilter();
    if (hInv.empty())
        return false;
    const int gd = deconv.groupDelay();

    // The inverse filter is the length-N FFT output; its meaningful
    // support is the decaying kernel around index 0 (circularly). Drop
    // taps below a relative threshold — they are regularization noise —
    // then unfold the circular layout: indices past N/2 are negative
    // time offsets wrapped around the FFT ring.
    double invPeak = 0.;
    for (const double v : hInv)
        invPeak = std::max(invPeak, std::fabs(v));
    if (invPeak <= 0.)
        return false;
    const double thresh = invPeak * 1e-4;
    const int n = static_cast<int>(hInv.size());
    std::vector<std::pair<double, double>> taps;
    for (int i = 0; i < n; ++i) {
        if (std::fabs(hInv[i]) < thresh)
            continue;
        // x_req[n] = sum_i hInv[i] * y[n + gd - i]; continuous time
        // offset of tap i is therefore (gd - i) * dt, with indices past
        // N/2 interpreted as negative-index (wrapped) kernel entries.
        int idx = i;
        if (idx > n / 2)
            idx -= n;
        const double tOff = static_cast<double>(gd - idx) * pa.deconvDt;
        taps.emplace_back(hInv[i], tOff);
    }
    if (taps.empty())
        return false;

    // Normalize to unit DC gain: rest-to-rest extrusion volume is then
    // conserved exactly, and constant-velocity regions map to the
    // nominally correct rate up to the regularization error.
    double tapSum = 0.;
    for (const auto& [a, t] : taps)
        tapSum += a;
    if (std::fabs(tapSum) < 1e-12)
        return false;
    for (auto& [a, t] : taps)
        a /= tapSum;
    pa.deconvTaps = std::move(taps);
    return true;
}

inline void ensurePressureAdvanceLut(PressureAdvanceConfig& pa) {
    if (pa.enabled &&
        pa.model == ExtrusionCompensationModel::CrossWlf &&
        pa.crossWlfCompressibilityOverArea > 0.0 &&
        (!pa.lut || pa.lut->empty()) &&
        pa.nozzleDiameterMm > 0.0) {
        auto built = std::make_shared<
            tether::control::extrusion::PressureFlowLut>();
        tether::control::extrusion::NozzleGeometry geom;
        geom.radiusMm = pa.nozzleDiameterMm / 2.0;
        geom.lengthMm = pa.nozzleLengthMm;
        std::vector<double> flowAxis;
        flowAxis.push_back(0.5);
        for (int i = 0; i < 39; ++i) {
            flowAxis.push_back(
                0.5 * std::pow(60.0 / 0.5, (i + 1) / 39.0));
        }
        std::vector<double> tempAxis;
        for (int i = 0; i <= 9; ++i) {
            tempAxis.push_back(170.0 + i * 10.0);
        }
        built->build(pa.crossWlfRheology, geom,
                     std::move(flowAxis), std::move(tempAxis));
        pa.lut = std::move(built);
    }
}

/**
 * @brief Compare all application-affecting fields of two PA configurations.
 *
 * LUT identity is deliberate: runtime model epochs are immutable, and a
 * different table object is conservatively treated as a configuration
 * change even when its contents happen to compare equal.
 *
 * @param a First configuration.
 * @param b Second configuration.
 * @return true when both snapshots are application-equivalent.
 */
inline bool samePressureAdvanceConfig(const PressureAdvanceConfig& a,
                                      const PressureAdvanceConfig& b) {
    const auto& ar = a.crossWlfRheology;
    const auto& br = b.crossWlfRheology;
    return a.enabled == b.enabled &&
           a.pressureAdvance == b.pressureAdvance &&
           a.smoothTime == b.smoothTime &&
           a.extruderAxis == b.extruderAxis && a.model == b.model &&
           a.filamentDiameterMm == b.filamentDiameterMm &&
           a.powerLawBaseGain == b.powerLawBaseGain &&
           a.flowIndex == b.flowIndex &&
           a.maxCompensation == b.maxCompensation &&
           a.crossWlfCompressibilityOverArea ==
               b.crossWlfCompressibilityOverArea &&
           a.meltTempC == b.meltTempC && a.lut == b.lut &&
           ar.zeroShearViscosityRef == br.zeroShearViscosityRef &&
           ar.tauStar == br.tauStar && ar.flowIndex == br.flowIndex &&
           ar.wlfC1 == br.wlfC1 && ar.wlfC2 == br.wlfC2 &&
           ar.refTempC == br.refTempC &&
           a.nozzleDiameterMm == b.nozzleDiameterMm &&
           a.nozzleLengthMm == b.nozzleLengthMm &&
           a.deconvDt == b.deconvDt &&
           a.deconvLambda == b.deconvLambda &&
           a.deconvImpulseResponse == b.deconvImpulseResponse;
}
#endif

/**@brief A translated step sequence for one axis. */
struct AxisStepSequence {
    uint8_t oid = 0;
    uint32_t startClock = 0;
    std::vector<objects::StepCommand> steps;
};

/**
 * @brief Safely look up an axis step sequence by OID in a translation result.
 *
 * `MotionTranslator::translate()` skips axes that produce no steps, so the
 * returned vector's indices do NOT correspond to axis numbers.  Direct
 * indexing (e.g. `seqs[3]`) is an unchecked out-of-bounds hazard and has
 * caused ASAN heap-use-after-free failures.  Use this helper instead — it
 * performs an OID-based lookup and returns nullptr when the axis is absent,
 * forcing the caller to handle the not-found case explicitly.
 *
 * @param seqs The translation result (from `MotionTranslator::translate()`).
 * @param oid  The axis OID to find.
 * @return Pointer to the matching sequence, or nullptr if not found.
 */
inline const AxisStepSequence* findAxisByOid(
    std::span<const AxisStepSequence> seqs, uint8_t oid) noexcept {
    for (const auto& seq : seqs) {
        if (seq.oid == oid) return &seq;
    }
    return nullptr;
}

// KinematicsTransform has been extracted to
// tether/kinematics/KinematicsTransform.hpp (in the tether_kinematics module).
// It is included above. A using-alias keeps existing code that referenced
// `tether::klipper::motion::KinematicsTransform` compiling without changes.
using KinematicsTransform = ::tether::kinematics::KinematicsTransform;

/**
 * @brief Translate a Tether MotionPlan into Klipper queue_step sequences.
 *
 * @tparam Dim Dimensionality of the MotionPlan.
 * @tparam T   Numeric type (usually double).
 */
template<size_t Dim, typename T = double>
class MotionTranslator {
public:
    /**
     * @brief Construct with per-axis configs and OIDs.
     * @param axisConfigs  Per-axis stepper configuration (steps/mm, etc.).
     * @param axisOids     MCU object IDs for each axis.
     */
    MotionTranslator(std::array<AxisConfig, Dim> axisConfigs,
                      std::array<uint8_t, Dim> axisOids)
        : axisConfigs_(std::move(axisConfigs)), axisOids_(std::move(axisOids)) {}

    /**
     * @brief Translate a MotionPlan into per-axis step sequences.
     *
     * @param plan The Tether MotionPlan to translate.
     * @param clockFreqHz MCU clock frequency (for converting seconds to ticks).
     * @param sampleIntervalSec Sample interval for discretization (seconds).
     * @param startClock The MCU clock at which the motion should begin.
     * @return Per-axis step sequences.
     */
    std::vector<AxisStepSequence> translate(
        const MotionPlanner::MotionPlan<Dim, T>& plan,
        uint32_t clockFreqHz,
        double sampleIntervalSec,
        uint32_t startClock) const;

    /**
     * @brief Set the source label for emitted blocks (traceability).
     * @param label  Label attached to emitted step sequences.
     */
    void setSourceLabel(std::string label) { sourceLabel_ = std::move(label); }

    /**
     * @brief Get the source label.
     * @return label set by setSourceLabel() (empty default).
     */
    const std::string& sourceLabel() const { return sourceLabel_; }

    /**
     * @brief Set the kinematics transform.
     * @param kt  Copied transform applied before step generation.
     */
    void setKinematicsTransform(const KinematicsTransform& kt) { kinematics_ = kt; }

    /**
     * @brief Get the kinematics transform.
     * @return reference to the installed transform.
     */
    const KinematicsTransform& kinematicsTransform() const { return kinematics_; }

#if TETHER_ENABLE_PRESSURE_ADVANCE
    /**
     * @brief Set pressure advance configuration for extruder step generation.
     * @param pa  PA config (coefficient, smoothing) copied in.
     */
    void setPressureAdvanceConfig(const PressureAdvanceConfig& pa) {
        paConfig_ = pa;
        // Keep application and planner-side law on one shared table;
        // the helper is a no-op for non-Cross-WLF configurations.
        ensurePressureAdvanceLut(paConfig_);
    }

    /**
     * @brief Get the current pressure advance configuration.
     * @return reference to the installed config.
     */
    const PressureAdvanceConfig& pressureAdvanceConfig() const { return paConfig_; }
#endif

private:
    std::array<AxisConfig, Dim> axisConfigs_;
    std::array<uint8_t, Dim> axisOids_;
    std::string sourceLabel_;
    KinematicsTransform kinematics_;
#if TETHER_ENABLE_PRESSURE_ADVANCE
    PressureAdvanceConfig paConfig_{};
#endif
};

// ---------------------------------------------------------------------------
// Implementation (template, header-only)
// ---------------------------------------------------------------------------

template<size_t Dim, typename T>
std::vector<AxisStepSequence> MotionTranslator<Dim, T>::translate(
    const MotionPlanner::MotionPlan<Dim, T>& plan,
    uint32_t clockFreqHz,
    double sampleIntervalSec,
    uint32_t startClock) const {

    std::vector<AxisStepSequence> result;
    if (plan.totalDuration() <= T(0)) return result;

    // Sample the plan and compute cumulative steps per axis.
    // We sample at regular intervals and compute the step count for each
    // sample. Then we group consecutive steps into queue_step commands.
    // For acceleration/deceleration, we compute the per-step interval
    // change and encode it as the `add` parameter.

    double totalSec = static_cast<double>(plan.totalDuration());
    int numSamples = std::max(1, static_cast<int>(totalSec / sampleIntervalSec));
    uint32_t intervalTicks = static_cast<uint32_t>(sampleIntervalSec * clockFreqHz);

    // Per-axis cumulative step positions and velocities at each sample.
    std::array<std::vector<int64_t>, Dim> axisSteps;
    std::array<std::vector<double>, Dim> axisVel;
    for (auto& v : axisSteps) v.resize(numSamples + 1, 0);
    for (auto& v : axisVel) v.resize(numSamples + 1, 0.0);

    for (int i = 0; i <= numSamples; ++i) {
        double t = std::min(static_cast<double>(i) * sampleIntervalSec, totalSec);
        auto state = plan.evaluateAt(static_cast<T>(t));
        // Extract Cartesian position (first 3 axes: X, Y, Z)
        double cartX = (Dim > 0) ? static_cast<double>(state.position[0]) : 0.0;
        double cartY = (Dim > 1) ? static_cast<double>(state.position[1]) : 0.0;
        double cartZ = (Dim > 2) ? static_cast<double>(state.position[2]) : 0.0;
        // Apply kinematics transform to get stepper-space positions
        auto stepperPos = kinematics_.forwardActuatorKinematics(cartX, cartY, cartZ);
        // Extract velocities for kinematics transform (approximate)
        double velX = (Dim > 0) ? static_cast<double>(state.velocity[0]) : 0.0;
        double velY = (Dim > 1) ? static_cast<double>(state.velocity[1]) : 0.0;
        double velZ = (Dim > 2) ? static_cast<double>(state.velocity[2]) : 0.0;
        // For velocity, use the Jacobian approximation:
        // For CoreXY: dA/dt = dX/dt + dY/dt, dB/dt = dX/dt - dY/dt
        // For Cartesian: identity
        std::array<double, 3> stepperVel;
        switch (kinematics_.kinematics()) {
            case ::tether::kinematics::PrinterKinematics::CoreXY:
                stepperVel = {velX + velY, velX - velY, velZ};
                break;
            case ::tether::kinematics::PrinterKinematics::CoreXZ:
                stepperVel = {velX + velZ, velX - velZ, velY};
                break;
            case ::tether::kinematics::PrinterKinematics::CoreYZ:
                stepperVel = {velY + velZ, velY - velZ, velX};
                break;
            default:
                // For Cartesian, Delta, and others: approximate with Cartesian velocity
                stepperVel = {velX, velY, velZ};
                break;
        }
        for (size_t axis = 0; axis < Dim; ++axis) {
            double pos, vel;
            if (axis < 3) {
                pos = stepperPos[axis];
                vel = stepperVel[axis];
            } else {
                // Extra axes (e.g., extruder) use Cartesian directly
                pos = static_cast<double>(state.position[axis]);
                vel = static_cast<double>(state.velocity[axis]);
            }
            double steps = pos * axisConfigs_[axis].stepsPerMm;
            if (axisConfigs_[axis].invertDirection) {
                steps = -steps;
                vel = -vel;
            }
            axisSteps[axis][i] = static_cast<int64_t>(std::round(steps));
            axisVel[axis][i] = vel * axisConfigs_[axis].stepsPerMm; // steps/sec
        }
    }

#if TETHER_ENABLE_PRESSURE_ADVANCE
    // Apply extrusion compensation (pressure advance) to the extruder axis.
    //
    // Two computation paths are supported:
    //
    // 1. **Analytical PA** (preferred): When the MotionPlan carries a WSS
    //    (Weighted Switching Structure) as its analytical source, closed-form
    //    PA computation is used via the AnalyticalLinearPressureAdvance,
    //    AnalyticalPowerLawPressureAdvance, and AnalyticalCrossWLFPressureAdvance
    //    classes. These operate directly on the polynomial velocity arcs,
    //    avoiding numerical sampling errors.
    //
    // 2. **Control-level PA** (fallback): When no WSS is available, the
    //    classic sampled-space approach is used with inline formulas.
    //
    // Three models are supported, selected by paConfig_.model:
    //   Linear   — classic Klipper PA: adjusted_e = e + PA * smoothed_velocity
    //   PowerLaw — position-offset: adjusted_e = e + K_base * (v_e*A_f)^n
    //   CrossWlf — position-offset: adjusted_e = e + (βV_m/A_f) * P_LUT(Q, T)
    if (paConfig_.enabled && paConfig_.extruderAxis < Dim) {
        const size_t eAxis = paConfig_.extruderAxis;
        const double spm = axisConfigs_[eAxis].stepsPerMm;
        const bool linearActive = paConfig_.model == ExtrusionCompensationModel::Linear
                                  && paConfig_.pressureAdvance > 0.0;
        const bool powerLawActive = paConfig_.model == ExtrusionCompensationModel::PowerLaw
                                    && paConfig_.powerLawBaseGain > 0.0;
        const bool crossWlfActive = paConfig_.model == ExtrusionCompensationModel::CrossWlf
                                    && paConfig_.crossWlfCompressibilityOverArea > 0.0
                                    && paConfig_.lut && !paConfig_.lut->empty();
        if (linearActive || powerLawActive || crossWlfActive) {
            // Try analytical PA path first (requires WSS from the plan)
            bool analyticalApplied = false;
            const auto& analyticalSource = plan.analyticalSource();
            if (analyticalSource) {
                // Cast to WeightedSwitchingStructure for ExtrusionTrajectory
                auto wss = std::dynamic_pointer_cast<
                    MotionPlanner::analytical::WeightedSwitchingStructure<Dim, T>>(
                    analyticalSource);
                if (wss) {
                    // Compute extrusion ratio for this move from E-axis travel
                    // and path length.
                    double dE = std::abs(
                        static_cast<double>(axisSteps[eAxis][numSamples] -
                        axisSteps[eAxis][0]) / spm);
                    double pathLen = plan.totalLength();
                    double extRatio = (pathLen > 1e-12) ? dE / pathLen : 0.0;

                    try {
                        using ExtrusionTrajectory =
                            MotionPlanner::analytical::extrusion::ExtrusionTrajectory<Dim, T>;
                        ExtrusionTrajectory traj(*wss, extRatio);

                        // Sample times matching the step generation grid
                        std::vector<double> times(numSamples + 1);
                        for (int i = 0; i <= numSamples; ++i)
                            times[i] = static_cast<double>(i) * sampleIntervalSec;

                        std::vector<double> offsets(numSamples + 1, 0.0);
                        if (linearActive) {
                            MotionPlanner::analytical::extrusion::
                                AnalyticalLinearPressureAdvanceParams params;
                            params.pressureAdvance = paConfig_.pressureAdvance;
                            params.smoothTime = paConfig_.smoothTime;
                            params.maxCompensation = paConfig_.maxCompensation;
                            MotionPlanner::analytical::extrusion::
                                AnalyticalLinearPressureAdvance<Dim, T> pa(traj, params);
                            offsets = pa.offsetSeries(times);
                            analyticalApplied = true;
                        } else if (powerLawActive) {
                            MotionPlanner::analytical::extrusion::
                                AnalyticalPowerLawPressureAdvanceParams params;
                            params.baseGain = paConfig_.powerLawBaseGain;
                            params.flowIndex = paConfig_.flowIndex;
                            params.filamentDiameterMm = paConfig_.filamentDiameterMm;
                            params.smoothTime = paConfig_.smoothTime;
                            params.maxCompensation = paConfig_.maxCompensation;
                            MotionPlanner::analytical::extrusion::
                                AnalyticalPowerLawPressureAdvance<Dim, T> pa(traj, params);
                            offsets = pa.offsetSeries(times);
                            analyticalApplied = true;
                        } else if (crossWlfActive) {
                            MotionPlanner::analytical::extrusion::
                                AnalyticalCrossWLFPressureAdvanceParams params;
                            params.compressibilityOverArea =
                                paConfig_.crossWlfCompressibilityOverArea;
                            params.filamentDiameterMm = paConfig_.filamentDiameterMm;
                            params.smoothTime = paConfig_.smoothTime;
                            params.maxCompensation = paConfig_.maxCompensation;
                            params.defaultTempC = paConfig_.meltTempC;
                            MotionPlanner::analytical::extrusion::
                                AnalyticalCrossWLFPressureAdvance<Dim, T> pa(
                                    traj, paConfig_.lut, params);
                            offsets = pa.offsetSeries(times);
                            analyticalApplied = true;
                        }

                        if (analyticalApplied) {
                            // Recover raw E positions in mm and apply offsets
                            for (int i = 0; i <= numSamples; ++i) {
                                double rawPosMm = static_cast<double>(
                                    axisSteps[eAxis][i]) / spm;
                                double adjustedPos = rawPosMm + offsets[i];
                                axisSteps[eAxis][i] = static_cast<int64_t>(
                                    std::round(adjustedPos * spm));
                            }
                        }
                    } catch (const std::exception&) {
                        analyticalApplied = false;
                    }
                }
            }

            // Fallback: control-level sampled-space PA
            if (!analyticalApplied) {
                // Recover raw E positions in mm (axisSteps already has
                // invertDirection applied, so the offset is computed in the
                // same frame).
                std::vector<double> rawPosMm(numSamples + 1);
                for (int i = 0; i <= numSamples; ++i)
                    rawPosMm[i] = static_cast<double>(axisSteps[eAxis][i]) / spm;

                // Smooth velocity (mm/s) with the upstream Klipper
                // triangular kernel:
                //   v_smooth(t) = ∫ v(x)·(hst − |t−x|) dx / hst²,
                //   hst = smoothTime/2
                // evaluated as a Riemann sum over the step-generation
                // samples.  Samples outside the loaded trajectory
                // contribute zero velocity with no renormalization,
                // matching upstream's null-move boundary semantics.
                std::vector<double> smoothedVelMm(numSamples + 1, 0.0);
                if (paConfig_.smoothTime > 0.0) {
                    const double hst = 0.5 * paConfig_.smoothTime;
                    const double dt = sampleIntervalSec;
                    const int halfWindow = std::max(1,
                        static_cast<int>(std::ceil(hst / dt)));
                    const double invHst2 = 1.0 / (hst * hst);
                    for (int i = 0; i <= numSamples; ++i) {
                        double acc = 0.0;
                        for (int k = -halfWindow; k <= halfWindow; ++k) {
                            const double w = hst - std::abs(k) * dt;
                            if (w <= 0.0) continue;
                            const int j = i + k;
                            if (j < 0 || j > numSamples) continue; // v=0 outside
                            acc += (axisVel[eAxis][j] / spm) * w; // steps/sec → mm/s
                        }
                        smoothedVelMm[i] = acc * dt * invHst2;
                    }
                } else {
                    for (int i = 0; i <= numSamples; ++i)
                        smoothedVelMm[i] = axisVel[eAxis][i] / spm;
                }

                // Recompute E-axis step positions with the model's offset.
                const double Af = M_PI * paConfig_.filamentDiameterMm *
                                  paConfig_.filamentDiameterMm / 4.0;
                for (int i = 0; i <= numSamples; ++i) {
                    double offset = 0.0;
                    if (linearActive) {
                        offset = paConfig_.pressureAdvance * smoothedVelMm[i];
                    } else if (powerLawActive) {
                        const double Q = smoothedVelMm[i] * Af;
                        if (Q > 0.0) {
                            offset = paConfig_.powerLawBaseGain *
                                     std::pow(Q, paConfig_.flowIndex);
                            if (offset > paConfig_.maxCompensation)
                                offset = paConfig_.maxCompensation;
                            if (offset < -paConfig_.maxCompensation)
                                offset = -paConfig_.maxCompensation;
                        }
                    } else if (crossWlfActive) {
                        const double Q = smoothedVelMm[i] * Af;
                        if (Q > 0.0) {
                            const double P = paConfig_.lut->pressure(
                                Q, paConfig_.meltTempC);
                            offset = paConfig_.crossWlfCompressibilityOverArea * P;
                            if (offset > paConfig_.maxCompensation)
                                offset = paConfig_.maxCompensation;
                            if (offset < -paConfig_.maxCompensation)
                                offset = -paConfig_.maxCompensation;
                        }
                    }
                    double adjustedPos = rawPosMm[i] + offset;
                    axisSteps[eAxis][i] = static_cast<int64_t>(
                        std::round(adjustedPos * spm));
                }
            }
        }
    }
#endif

    // Build step sequences per axis with acceleration grouping.
    // For each axis, we compute per-step intervals from the velocity
    // and group them into queue_step commands. When the velocity is
    // changing linearly (acceleration), we encode the interval change
    // as the `add` parameter.
    //
    // Edge cases handled:
    //   - Zero velocity: falls back to sample interval
    //   - Direction reversal: splits group at reversal boundary
    //   - Overflow protection: clamps interval and add to valid ranges
    //   - Very high acceleration: limits group size to keep add in range
    //   - Minimum interval: clamped to 1 tick

    // Klipper wire format limits:
    //   interval: uint32_t (but practically limited by clock freq)
    //   count: uint16_t (max 65535)
    //   add: int32_t (but Klipper uses int16_t in practice)
    constexpr int32_t ADD_MAX = 32767;
    constexpr int32_t ADD_MIN = -32768;
    constexpr uint32_t INTERVAL_MAX = 0x7FFFFFFF; // Avoid uint32 overflow in add computation

    for (size_t axis = 0; axis < Dim; ++axis) {
        AxisStepSequence seq;
        seq.oid = axisOids_[axis];
        seq.startClock = startClock;

        // Build raw per-sample step deltas and per-step intervals.
        struct RawStep {
            int64_t delta;
            uint32_t interval;  // ticks per step in this sample
        };
        std::vector<RawStep> rawSteps;
        int64_t prevSteps = axisSteps[axis][0]; // start from initial position
        for (int i = 0; i < numSamples; ++i) {
            int64_t curSteps = axisSteps[axis][i + 1];
            int64_t delta = curSteps - prevSteps;
            if (delta != 0) {
                // Compute per-step interval from velocity
                // velocity in steps/sec -> interval = clockFreq / velocity
                double avgVel = (axisVel[axis][i] + axisVel[axis][i + 1]) / 2.0;
                uint32_t stepInterval;
                if (std::abs(avgVel) > 1e-9) {
                    double ticks = static_cast<double>(clockFreqHz) / std::abs(avgVel);
                    // Clamp to prevent overflow
                    if (ticks > static_cast<double>(INTERVAL_MAX))
                        stepInterval = INTERVAL_MAX;
                    else if (ticks < 1.0)
                        stepInterval = 1;
                    else
                        stepInterval = static_cast<uint32_t>(ticks);
                } else {
                    stepInterval = intervalTicks;
                }
                // Ensure minimum interval of 1 tick
                if (stepInterval == 0) stepInterval = 1;
                rawSteps.push_back({delta, stepInterval});
            }
            prevSteps = curSteps;
        }

        // Group consecutive steps with the same delta sign and linearly
        // changing interval into a single StepCommand with `add`.
        // Split groups at direction reversals or when add would overflow.
        //
        // Each raw step carries `delta` (signed step count for one sample
        // interval) and `interval` (per-step ticks within that sample). When
        // merging samples, the queue_step `count` is the TOTAL number of
        // steps (sum of |delta|), not the number of merged samples.
        size_t idx = 0;
        while (idx < rawSteps.size()) {
            int64_t delta = rawSteps[idx].delta;
            int64_t deltaSign = (delta > 0) ? 1 : -1;
            uint32_t baseInterval = rawSteps[idx].interval;
            // mergedSamples: how many raw samples are in this group (for add math)
            // totalSteps: sum of |delta| across merged samples (the queue_step count)
            size_t mergedSamples = 1;
            uint32_t totalSteps = static_cast<uint32_t>(std::abs(delta));

            // Merge consecutive steps with the same delta sign.
            // Also split when the interval change would cause add to overflow,
            // or when totalSteps would overflow uint16_t.
            while (idx + mergedSamples < rawSteps.size() &&
                   (rawSteps[idx + mergedSamples].delta > 0 ? 1 : -1) == deltaSign) {
                uint32_t nextAbs = static_cast<uint32_t>(
                    std::abs(rawSteps[idx + mergedSamples].delta));
                if (static_cast<uint64_t>(totalSteps) + static_cast<uint64_t>(nextAbs) > 65535) break;

                // Check if adding this sample would cause add to overflow.
                if (mergedSamples > 1) {
                    uint32_t nextInterval = rawSteps[idx + mergedSamples].interval;
                    int64_t projectedChange = static_cast<int64_t>(nextInterval) -
                                              static_cast<int64_t>(baseInterval);
                    int64_t projectedAdd = projectedChange /
                                            static_cast<int64_t>(mergedSamples);
                    if (projectedAdd > ADD_MAX || projectedAdd < ADD_MIN) {
                        break; // Split here to avoid overflow
                    }
                }
                totalSteps += nextAbs;
                ++mergedSamples;
            }
            if (totalSteps == 0) { idx += mergedSamples; continue; }
            if (totalSteps > 65535) totalSteps = 65535;

            // Compute `add` from the interval change across the group.
            // Klipper applies `add` to the interval EVERY STEP, so the per-step
            // delta is (lastInterval - firstInterval) / (totalSteps - 1).
            // (Dividing by mergedSamples-1 would be per-sample, far too large
            // when a single sample covers many steps.)
            int32_t add = 0;
            if (totalSteps > 1) {
                uint32_t lastInterval = rawSteps[idx + mergedSamples - 1].interval;
                if (lastInterval != baseInterval) {
                    int64_t totalChange = static_cast<int64_t>(lastInterval) -
                                          static_cast<int64_t>(baseInterval);
                    int64_t computedAdd = totalChange /
                                          static_cast<int64_t>(totalSteps - 1);
                    // Clamp to valid range
                    if (computedAdd > ADD_MAX) add = ADD_MAX;
                    else if (computedAdd < ADD_MIN) add = ADD_MIN;
                    else add = static_cast<int32_t>(computedAdd);
                }
            }

            objects::StepCommand cmd;
            cmd.interval = baseInterval;
            cmd.count = static_cast<uint16_t>(totalSteps);
            cmd.add = add;
            cmd.dir = static_cast<int8_t>(deltaSign);

            seq.steps.push_back(cmd);
            idx += mergedSamples;
        }

        if (!seq.steps.empty()) result.push_back(std::move(seq));
    }
    return result;
}

} // namespace tether::klipper::motion
