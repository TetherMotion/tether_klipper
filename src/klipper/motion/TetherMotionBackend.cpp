#include "tether/klipper/motion/TetherMotionBackend.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iterator>
#include <limits>
#include <memory>

#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/motion/IterSolve.hpp"
#include "tether/klipper/motion/MotionBackend.hpp"

namespace tether::klipper::motion {

namespace {

/// One emitted MotionPlan window. Positions are evaluated lazily from
/// the stored plan inside the step solver; building dense per-stepper
/// tables here costs O(samples x evaluateAt) synchronously on the
/// reactor thread — seconds for long windows, which starves trsync
/// expire extensions (the MCU-side comms timeout is only ~0.25 s).
struct PlanWindow {
    double startPrintTime = 0.;
    double duration = 0.;
    double endPrintTime = 0.;
    std::vector<uint8_t> axisActive;
    std::shared_ptr<MotionPlanner::MotionPlan<TetherMotionBackendAxes::kCeiling, double>> plan;
    std::shared_ptr<TetherBackendSyncedPlan> positions;
    bool paMode = false; ///< contributes to the cross-window PA profile
};

/// Per-stepper projection state shared by the lazy plan evaluator and
/// the control-hull axis-activity scan.
struct StepGeom {
    StepperKinematics* sk = nullptr;
    double cartProj[3] = {0., 0., 0.};
    bool useProj = false;
    bool isExtruder = false;
    /// Extruder axis slot in the plan position vector (3 + extruder
    /// index). Meaningless for kinematic bindings.
    size_t axisIndex = 3;
};

/// Map a plan/control-point position to this stepper's coordinate
/// (mm). Extruders read their own axis slot (3 + extruder index, #71
/// multi-extrusion), cartProj bindings take the linear XYZ projection,
/// everything else defers to the stepper kinematics callback.
double projectStepperPos(const StepGeom& g, double x, double y, double z,
                         double e)
{
    if (g.isExtruder)
        return e;
    if (g.useProj)
        return g.cartProj[0] * x + g.cartProj[1] * y +
               g.cartProj[2] * z;
    return itersolveCalcPositionFromCoord(*g.sk, x, y, z);
}

/// Extruder position projection: the binding's own axis slot. Callers
/// pass the ceiling-wide position vector; slots beyond a window's
/// compressed curve dimension read as zero, which is correct — such
/// windows predate the slot and carry no motion for it.
double extruderSlotPos(const StepGeom& g,
                       const TetherMotionBackend::Vec4& pos)
{
    return pos[g.axisIndex];
}

/// Context for planPosFn.
struct PlanPosCtx {
    const TetherBackendSyncedPlan* positions;
    const StepGeom* geom;
};

/// Lazy position lookup: evaluate the stored MotionPlan on demand,
/// including exact angle synchronization for annotated helical/extruding
/// arcs.
double planPosFn(const void* ctx, double t)
{
    const auto* c = static_cast<const PlanPosCtx*>(ctx);
    const auto pos = c->positions->positionAt(t);
    if (c->geom->isExtruder)
        return extruderSlotPos(*c->geom, pos);
    return projectStepperPos(*c->geom, pos[0], pos[1], pos[2], pos[3]);
}

// ---------------------------------------------------------------------------
// Cross-window pressure advance
//
// The backend keeps a sparse print-time profile of PA-qualified extrusion
// velocity. Sparse gaps are exact zeros: travel and dwell intervals have
// no E velocity. The extruder position is then the exact nominal plan
// position plus advance * triangular-smoothed qualified velocity. Because
// both pieces are functions of absolute print time, adjacent windows use
// one canonical value at their shared boundary; nothing is recomputed or
// patched retroactively. As in upstream, a window emitted before the
// generation frontier reaches the previous trailing edge participates in
// that edge's convolution.
// ---------------------------------------------------------------------------

using PaSegments = std::deque<TetherMotionBackend::PaSegment>;

#if TETHER_ENABLE_PRESSURE_ADVANCE
/// True when a compensation configuration produces an application-side
/// offset in this backend. As in the host trapq path, zero smoothing
/// disables pressure advance here; the backend's convolution machinery is
/// defined around the smoothing half-window.
bool backendPaActive(const PressureAdvanceConfig& pa,
                     const MotionPlanner::FeedforwardLawPtr& law)
{
    if (!pa.enabled)
        return false;
    switch (pa.model) {
    case ExtrusionCompensationModel::Linear:
        return pa.smoothTime > 0. && pa.pressureAdvance > 0.;
    case ExtrusionCompensationModel::PowerLaw:
        return pa.smoothTime > 0. && pa.powerLawBaseGain > 0. &&
               pa.flowIndex > 0. && pa.maxCompensation > 0.;
    case ExtrusionCompensationModel::CrossWlf:
        return pa.smoothTime > 0. &&
               pa.crossWlfCompressibilityOverArea > 0. &&
               pa.maxCompensation > 0. && pa.lut && !pa.lut->empty() &&
               law != nullptr;
    case ExtrusionCompensationModel::LTIDeconv:
        // The inverse-filter kernel carries its own time support;
        // smoothTime is a PA-kernel concept and does not apply.
        return !pa.deconvTaps.empty();
    }
    return false;
}

/// Convolution reach of the active compensation model: the smoothing
/// half-window for the PA kernels, the maximum absolute tap time for
/// LTI deconvolution. Used symmetrically for scan margins and tail
/// extension; conservative but exact for correctness.
double backendPaReach(const PressureAdvanceConfig& pa)
{
    if (pa.model == ExtrusionCompensationModel::LTIDeconv) {
        double reach = 0.;
        for (const auto& [a, t] : pa.deconvTaps)
            reach = std::max(reach, std::fabs(t));
        return reach;
    }
    return pa.smoothTime * 0.5;
}

/// Continuous pressure lookup used when no spline law is available. LUT
/// grids commonly start at a small positive flow and clamp lookups below
/// it; pressure physically vanishes at zero flow, so interpolate through
/// the origin instead of introducing an offset step at the first knot.
double paContinuousLutPressure(
    const tether::control::extrusion::PressureFlowLut& lut, double q,
    double tempC)
{
    if (q <= 0. || lut.empty())
        return 0.;
    const auto& axis = lut.flowAxis();
    if (!axis.empty() && axis.front() > 0. && q < axis.front()) {
        const double p0 = lut.pressure(axis.front(), tempC);
        return p0 * q / axis.front();
    }
    return lut.pressure(q, tempC);
}

/// Evaluate the immutable application-side compensation offset f(vE)
/// for one profile segment. Linear and power-law use their exact
/// application formulas; Cross-WLF uses the same continuously
/// differentiable spline law the planner constrains, avoiding both LUT
/// derivative jumps and the first-grid-knot pressure discontinuity.
double paSegmentOffset(const TetherMotionBackend::PaSegment& seg,
                       double vE)
{
    if (vE <= 0.)
        return 0.;
    const auto& pa = seg.pa;
    switch (pa.model) {
    case ExtrusionCompensationModel::Linear:
        return pa.pressureAdvance * vE;
    case ExtrusionCompensationModel::PowerLaw: {
        const double af = M_PI * pa.filamentDiameterMm *
                          pa.filamentDiameterMm / 4.;
        const double q = vE * af;
        double off = pa.powerLawBaseGain *
                     std::pow(q, pa.flowIndex);
        if (pa.maxCompensation > 0.)
            off = std::clamp(off, -pa.maxCompensation,
                             pa.maxCompensation);
        return off;
    }
    case ExtrusionCompensationModel::CrossWlf:
        if (seg.law)
            return seg.law->evaluate(vE).f0;
        if (pa.lut && !pa.lut->empty()) {
            const double af = M_PI * pa.filamentDiameterMm *
                              pa.filamentDiameterMm / 4.;
            const double p = paContinuousLutPressure(
                *pa.lut, vE * af, pa.meltTempC);
            double off = pa.crossWlfCompressibilityOverArea * p;
            if (pa.maxCompensation > 0.)
                off = std::clamp(off, -pa.maxCompensation,
                                 pa.maxCompensation);
            return off;
        }
        return 0.;
    }
    return 0.;
}

/// Segment whose immutable compensation law owns the correction at time
/// t. Pre-active tails use the upcoming segment, post-active tails the
/// preceding one. Runtime model changes are fully flushed before new
/// windows are emitted, so overlapping convolution epochs share one law.
const TetherMotionBackend::PaSegment* paLawSegmentAt(
    const PaSegments& segs, double t)
{
    const TetherMotionBackend::PaSegment* prev = nullptr;
    for (const auto& seg : segs) {
        if (t < seg.startPrintTime)
            return &seg;
        if (t <= seg.endPrintTime)
            return &seg;
        prev = &seg;
    }
    return prev;
}
#endif

/// Interpolated qualified E velocity within one segment. Endpoint values
/// clamp at the exact edges; times outside all segments are zero.
double paVelInSegment(const TetherMotionBackend::PaSegment& seg, double t)
{
    const double x = (t - seg.startPrintTime) / seg.dt;
    if (x <= 0.)
        return seg.qE.front();
    const size_t i = static_cast<size_t>(x);
    if (i + 1 >= seg.qE.size())
        return seg.qE.back();
    const double f = x - static_cast<double>(i);
    return seg.qE[i] + (seg.qE[i + 1] - seg.qE[i]) * f;
}

/// Advance-weighted PA velocity contribution at absolute print time t.
double paVelocityAt(const PaSegments& segs, double t)
{
    for (const auto& seg : segs) {
        if (t < seg.startPrintTime)
            break; // print-time ordered
        if (t <= seg.endPrintTime)
#if TETHER_ENABLE_PRESSURE_ADVANCE
            return paVelInSegment(seg, t);
#else
            return seg.advance * paVelInSegment(seg, t);
#endif
    }
    return 0.;
}

/// Triangular-kernel convolution of the advance-weighted velocity:
///   corr(t) = ∫ pa·qE(x)·(hst - |t-x|) dx / hst²
/// over [t-hst, t+hst]. Midpoint integration on a dense kernel grid; the
/// input itself is linearly interpolated between velocity samples.
double paSmoothedCorrection(const PaSegments& segs, double t, double hst,
                            double dtK)
{
#if TETHER_ENABLE_PRESSURE_ADVANCE
    double acc = 0.;
    if (hst > 0.) {
        const double x1 = t + hst;
        for (double x = t - hst + dtK * 0.5; x < x1; x += dtK) {
            const double w = hst - std::abs(t - x);
            if (w > 0.)
                acc += paVelocityAt(segs, x) * w;
        }
    }
    const double vSmooth = hst > 0.
                               ? acc * dtK / (hst * hst)
                               : paVelocityAt(segs, t);
    const auto* lawSeg = paLawSegmentAt(segs, t);
    return lawSeg ? paSegmentOffset(*lawSeg, vSmooth) : 0.;
#else
    if (hst <= 0.)
        return paVelocityAt(segs, t);
    double acc = 0.;
    const double x1 = t + hst;
    for (double x = t - hst + dtK * 0.5; x < x1; x += dtK) {
        const double w = hst - std::abs(t - x);
        if (w > 0.)
            acc += paVelocityAt(segs, x) * w;
    }
    return acc * dtK / (hst * hst);
#endif
}

/// Exact nominal extruder position on the global print-time profile.
/// Extrusion-inactive intervals are constant-E gaps; since every E-active
/// window is represented, the position before/between/after segments is
/// the neighboring endpoint position.
double paNominalEAt(const PaSegments& segs, double t)
{
    if (segs.empty())
        return 0.;
    const TetherMotionBackend::PaSegment* prev = nullptr;
    for (const auto& seg : segs) {
        if (t < seg.startPrintTime)
            return prev ? prev->eEnd : seg.eStart;
        if (t <= seg.endPrintTime) {
            const double local =
                std::clamp(t - seg.startPrintTime, 0., seg.duration);
            return seg.positions->positionAt(local)[seg.axisIndex];
        }
        prev = &seg;
    }
    return segs.back().eEnd;
}

struct PaGlobalPosCtx {
    const PaSegments* segs;
    double hst;
    double dtK;
    const std::vector<std::pair<double, double>>* deconvTaps = nullptr;
};

/// Absolute-print-time extruder position under pressure advance.
double paGlobalPosFn(const void* ctx, double t)
{
    const auto* c = static_cast<const PaGlobalPosCtx*>(ctx);
    if (c->deconvTaps) {
        // LTI deconvolution (ticket #74): the commanded position is the
        // continuous convolution of the nominal position with the
        // normalized inverse-filter kernel. Tap weights sum to one, so
        // constant-position regions evaluate exactly and rest-to-rest
        // extrusion volume is conserved; out-of-range reads clamp to
        // boundary positions, which is exact wherever the machine rests
        // — the generation frontier discipline below guarantees every
        // read satisfies that.
        double acc = 0.;
        for (const auto& [a, tOff] : *c->deconvTaps)
            acc += a * paNominalEAt(*c->segs, t + tOff);
        return acc;
    }
    return paNominalEAt(*c->segs, t) +
           paSmoothedCorrection(*c->segs, t, c->hst, c->dtK);
}



MotionPlanner::ArcPlane toPlannerPlane(MotionArcPlane plane)
{
    switch (plane) {
    case MotionArcPlane::XY: return MotionPlanner::ArcPlane::XY;
    case MotionArcPlane::XZ: return MotionPlanner::ArcPlane::XZ;
    case MotionArcPlane::YZ: return MotionPlanner::ArcPlane::YZ;
    }
    return MotionPlanner::ArcPlane::XY;
}

std::pair<size_t, size_t> plannerPlaneAxes(MotionArcPlane plane)
{
    switch (plane) {
    case MotionArcPlane::XY: return {0, 1};
    case MotionArcPlane::XZ: return {0, 2};
    case MotionArcPlane::YZ: return {1, 2};
    }
    return {0, 1};
}

struct ArcTravelMm {
    double spatial = 0.; ///< XYZ circular/helical travel
    double full = 0.;    ///< executor-curve travel including the E coordinate
};

/// Conservative arc-travel estimate for the backend's lazy flush
/// heuristic. Exact timing is produced by the finished MotionPlan.
ArcTravelMm estimateArcTravelMm(
    const TetherMotionBackend::Vec4& start,
    const TetherMotionBackend::Vec4& end,
    const TetherMotionBackend::Vec4& center, MotionArcPlane plane,
    bool clockwise)
{
    const auto pp = toPlannerPlane(plane);
    auto seg = clockwise
        ? MotionPlanner::MotionSegment::arcCW(start, end, center, 1., pp)
        : MotionPlanner::MotionSegment::arcCCW(start, end, center, 1., pp);
    const auto [i1, i2] = plannerPlaneAxes(plane);
    double spatialExtraSq = 0.;
    for (size_t i = 0; i < 3; ++i) {
        if (i == i1 || i == i2)
            continue;
        const double d = end[i] - start[i];
        spatialExtraSq += d * d;
    }
    ArcTravelMm out;
    out.spatial = std::hypot(std::abs(seg.segmentLength),
                             std::sqrt(spatialExtraSq));
    double extraSq = 0.;
    for (size_t a = 3; a < end.size(); ++a) {
        const double d = end[a] - start[a];
        extraSq += d * d;
    }
    out.full = std::hypot(out.spatial, std::sqrt(extraSq));
    return out;
}

/// Klipper F semantics are spatial (XYZ) surface speed with E slaved to
/// the XYZ travel ratio. The generic executor geometry treats E as a
/// fourth Euclidean coordinate, so the same numeric feed would otherwise
/// slow the spatial projection by spatial/full. Scale the planner feed
/// back out; the per-axis E constraints still enforce the resulting flow.
double plannerFeedForSpatialSemantics(double feedMmPerMin,
                                      double spatialMm, double fullMm)
{
    if (feedMmPerMin <= 0. || spatialMm <= 1e-12 ||
        fullMm <= spatialMm * (1. + 1e-12))
        return feedMmPerMin;
    return feedMmPerMin * fullMm / spatialMm;
}

/// Measure an XYZ or XYZE transform-compiled NURBS curve. The full length
/// includes E because the executor geometry is four-dimensional; the
/// spatial length is used only to restore Klipper's spatial feed
/// semantics before queueing the curve.
double transformedNurbsLength(
    const MotionNurbsCurveData& curve, size_t dim)
{
    std::vector<tether::motion::RVec> cps;
    cps.reserve(curve.controlPoints.size());
    for (const auto& cp4 : curve.controlPoints) {
        tether::motion::RVec cp = tether::motion::RVec::zero(dim);
        for (size_t i = 0; i < dim; ++i)
            cp[i] = cp4[i];
        cps.push_back(cp);
    }
    std::vector<double> weights = curve.weights;
    if (weights.empty())
        weights.assign(curve.controlPoints.size(), 1.);
    tether::motion::NurbsCurve measure(
        std::move(cps), weights, curve.knots,
        static_cast<int>(curve.degree));
    return measure.length();
}

/// Build exact angular synchronization metadata for one queued native arc.
TetherBackendMoveMeta makeArcMoveMeta(
    const TetherMotionBackend::Vec4& start,
    const TetherMotionBackend::Vec4& end,
    const TetherMotionBackend::Vec4& center,
    MotionArcPlane plane, bool clockwise)
{
    constexpr double kTwoPi = 2.0 * 3.14159265358979323846;
    const auto [axis1, axis2] = plannerPlaneAxes(plane);
    TetherBackendMoveMeta meta;
    meta.isArc = true;
    meta.start = start;
    meta.end = end;
    meta.center = center;
    meta.axis1 = axis1;
    meta.axis2 = axis2;

    const double sa = start[axis1] - center[axis1];
    const double sb = start[axis2] - center[axis2];
    const double ea = end[axis1] - center[axis1];
    const double eb = end[axis2] - center[axis2];
    meta.radius = std::hypot(sa, sb);
    meta.startAngle = std::atan2(sb, sa);
    double sweep = std::atan2(sa * eb - sb * ea,
                              sa * ea + sb * eb);
    if (sweep < 0.)
        sweep += kTwoPi;
    if (clockwise)
        sweep -= kTwoPi;
    if (sweep == 0. && !clockwise &&
        start[axis1] == end[axis1] && start[axis2] == end[axis2])
        sweep = kTwoPi;
    meta.sweep = sweep;
    return meta;
}

} // namespace

// ---------------------------------------------------------------------------
// TetherBackendSyncedPlan
// ---------------------------------------------------------------------------

TetherBackendSyncedPlan::TetherBackendSyncedPlan(
    std::shared_ptr<Plan> plan, std::vector<TetherBackendMoveMeta> moves)
    : plan_(std::move(plan)), moves_(std::move(moves))
{
    valid_ = plan_ && moves_.size() == plan_->numSegments();
    for (const auto& m : moves_)
        hasArcSync_ = hasArcSync_ || m.isArc;
}

const TetherBackendMoveMeta* TetherBackendSyncedPlan::arcAt(
    size_t piece) const
{
    if (!valid_ || piece >= moves_.size() || !moves_[piece].isArc)
        return nullptr;
    return &moves_[piece];
}

TetherBackendSyncedPlan::Vec4 TetherBackendSyncedPlan::positionAt(
    double t) const
{
    const auto eval = plan_->positionAndSegmentAt(t);
    Vec4 pos = eval.position;
    const auto* arc = arcAt(eval.segmentIndex);
    if (!arc)
        return pos;

    constexpr double kTwoPi = 2.0 * 3.14159265358979323846;
    const double x = pos[arc->axis1] - arc->center[arc->axis1];
    const double y = pos[arc->axis2] - arc->center[arc->axis2];
    const double angle = std::atan2(y, x);
    double delta = std::remainder(angle - arc->startAngle, kTwoPi);
    if (arc->sweep >= 0.) {
        if (delta < 0.)
            delta += kTwoPi;
        // A closed arc has coincident start/end planar coordinates.
        // Piece-local arc-length progress disambiguates the final
        // endpoint from the initial one; angle alone cannot.
        if (eval.segmentProgress > 0.5 && delta < 1e-8 &&
            std::abs(arc->sweep - kTwoPi) < 1e-7)
            delta += kTwoPi;
    } else {
        if (delta > 0.)
            delta -= kTwoPi;
        if (eval.segmentProgress > 0.5 && delta > -1e-8 &&
            std::abs(arc->sweep + kTwoPi) < 1e-7)
            delta -= kTwoPi;
    }
    const double frac =
        std::clamp(delta / arc->sweep, 0., 1.);
    // Ceiling-wide correction (#71): extruder slots beyond index 3
    // participate in angle synchronization exactly like the primary —
    // synchronized multi-extrusion on arcs stays proportional to the
    // circular sweep for every extruding slot. Never-moving slots have
    // start == end and interpolate to themselves.
    for (size_t k = 0; k < pos.size(); ++k) {
        if (k == arc->axis1 || k == arc->axis2)
            continue;
        pos[k] = arc->start[k] +
                 frac * (arc->end[k] - arc->start[k]);
    }
    return pos;
}

TetherBackendSyncedPlan::Vec4 TetherBackendSyncedPlan::velocityAt(
    double t) const
{
    // Fast path: no arc correction anywhere in this window, so the raw
    // analytical velocity evaluation is exact and inexpensive.
    if (!hasArcSync_) {
        if (const auto analytical = plan_->analyticalSource())
            return analytical->velocity(t);
        return plan_->evaluateAt(t).velocity;
    }

    const auto state = plan_->evaluateAt(t);
    Vec4 velocity = state.velocity;
    const auto* arc = arcAt(state.segmentIndex);
    if (!arc)
        return velocity;

    const double x = state.position[arc->axis1] - arc->center[arc->axis1];
    const double y = state.position[arc->axis2] - arc->center[arc->axis2];
    const double r2 = x * x + y * y;
    if (!(r2 > 1e-24))
        return velocity;
    // θdot = (x·y' − y·x') / r². Out-of-plane axes are exact linear
    // functions of θ, so their velocities are Δaxis/sweep · θdot.
    const double thetaDot =
        (x * velocity[arc->axis2] - y * velocity[arc->axis1]) / r2;
    for (size_t k = 0; k < velocity.size(); ++k) {
        if (k == arc->axis1 || k == arc->axis2)
            continue;
        velocity[k] =
            (arc->end[k] - arc->start[k]) / arc->sweep * thetaDot;
    }
    return velocity;
}

// ---------------------------------------------------------------------------
// WindowQueue — plan windows + per-source consumption cursors
// ---------------------------------------------------------------------------

class TetherMotionBackend::WindowQueue {
public:
    void push(PlanWindow&& w) { windows_.push_back(std::move(w)); }

    const PlanWindow* at(size_t i) const
    {
        return i < windows_.size() ? &windows_[i] : nullptr;
    }
    PlanWindow* at(size_t i)
    {
        return i < windows_.size() ? &windows_[i] : nullptr;
    }
    size_t size() const { return windows_.size(); }

    size_t registerSource()
    {
        cursors_.push_back(0);
        return cursors_.size() - 1;
    }
    size_t cursor(size_t s) const { return cursors_[s]; }
    void setCursor(size_t s, size_t c) { cursors_[s] = c; }

    /// Drop windows every source has fully consumed.
    void expire()
    {
        if (cursors_.empty() || windows_.empty())
            return;
        size_t minCur = *std::min_element(cursors_.begin(), cursors_.end());
        while (minCur-- > 0 && !windows_.empty()) {
            windows_.pop_front();
            for (auto& c : cursors_)
                --c;
        }
    }

    void clear()
    {
        windows_.clear();
        std::fill(cursors_.begin(), cursors_.end(), size_t{0});
    }

private:
    std::deque<PlanWindow> windows_;
    std::vector<size_t> cursors_; ///< next-unprocessed window per source
};

// ---------------------------------------------------------------------------
// AxisStepSource — per-stepper IStepSource over the window queue
// ---------------------------------------------------------------------------

class TetherMotionBackend::AxisStepSource : public IStepSource {
public:
    AxisStepSource(TetherMotionBackend* owner, WindowQueue* queue,
                   size_t srcId, StepGeom geom)
        : owner_(owner), queue_(queue), srcId_(srcId),
          geom_(std::move(geom))
    {
    }

    int32_t generateSteps(StepperKinematics& sk, StepCompress& sc,
                          double genStepsTime) override
    {
        // Multi-extrusion slot model (#71): inactive extruders need no
        // special casing — their axis slots hold constant positions in
        // every window, so the normal generation path emits zero steps
        // for them while advancing the window cursor exactly like any
        // other inactive axis (e.g. a stationary Z).
        if (useGlobalPa())
            return generatePaSteps(sk, sc, genStepsTime);
        if (useShaping())
            return generateShapedSteps(sk, sc, genStepsTime);

        const double lastFlushTime = sk.lastFlushTime;
        sk.lastFlushTime = genStepsTime;
        if (!queue_)
            return 0;
        size_t idx = queue_->cursor(srcId_);
        for (;;) {
            const PlanWindow* w = queue_->at(idx);
            if (!w)
                break;
            const double wEnd = w->endPrintTime;
            if (lastFlushTime >= wEnd) {
                ++idx; // fully expired for this source
                continue;
            }
            if (w->startPrintTime >= genStepsTime)
                break; // future window
            const double aS =
                std::max(lastFlushTime, w->startPrintTime);
            const double aE = std::min(genStepsTime, wEnd);
            if (aE > aS && w->plan) {
                PlanPosCtx pctx{w->positions.get(), &geom_};
                if (std::getenv("HOMING_DEBUG")) {
                    const double p0 = planPosFn(
                        &pctx, std::max(0., aS - w->startPrintTime));
                    const double p1 = planPosFn(
                        &pctx,
                        std::min(w->duration, aE - w->startPrintTime));
                    std::fprintf(stderr,
                                 "[tether] genSteps src=%zu w=[%.3f..%.3f]"
                                 " aS=%.3f aE=%.3f p(aS)=%.4f p(aE)=%.4f"
                                 " cmdPos=%.4f\n",
                                 srcId_, w->startPrintTime, wEnd,
                                 aS, aE, p0, p1, sk.commandedPos);
                }
                const int32_t ret = itersolveGenStepsRange(
                    sk, sc, w->startPrintTime, w->duration, aS, aE,
                    planPosFn, &pctx);
                if (ret) {
                    queue_->setCursor(srcId_, idx);
                    return ret;
                }
            }
            if (wEnd <= genStepsTime) {
                sk.lastMoveTime = wEnd;
                ++idx;
            } else {
                sk.lastMoveTime = genStepsTime;
                break;
            }
        }
        queue_->setCursor(srcId_, idx);
        queue_->expire();
        return 0;
    }

    double checkActive(StepperKinematics& sk, double flushTime) override
    {
        if (!queue_)
            return 0.;
        for (size_t idx = queue_->cursor(srcId_); idx < queue_->size();
             ++idx) {
            const PlanWindow* w = queue_->at(idx);
            if (!w)
                break;
            if (w->endPrintTime <= sk.lastFlushTime)
                continue;
            if (w->startPrintTime >= flushTime)
                return 0.;
            if (srcId_ < w->axisActive.size() && w->axisActive[srcId_])
                return w->startPrintTime;
        }
        return 0.;
    }

private:
    /// This binding's extruder index within the slot table (axis slot
    /// - 3). Only meaningful for extruder bindings.
    size_t extruderIndex() const { return geom_.axisIndex - 3; }

    /// This binding's cross-window PA chain, or nullptr when the slot
    /// never carried PA-active motion.
    const std::deque<TetherMotionBackend::PaSegment>* paChain() const
    {
        const size_t e = extruderIndex();
        if (e >= owner_->paChains_.size() || owner_->paChains_[e].empty())
            return nullptr;
        return &owner_->paChains_[e];
    }

    /// This binding's live PA configuration snapshot.
    TetherMotionBackend::PaParams paConfig() const
    {
        const size_t e = extruderIndex();
        return e < owner_->paConfigs_.size() ? owner_->paConfigs_[e]
                                             : TetherMotionBackend::PaParams{};
    }

    bool useGlobalPa() const
    {
        if (!geom_.isExtruder || !owner_)
            return false;
#if TETHER_ENABLE_PRESSURE_ADVANCE
        const size_t e = extruderIndex();
        const auto law = e < owner_->paLaws_.size() ? owner_->paLaws_[e]
                                                    : nullptr;
        return backendPaActive(paConfig(), law) && paChain() != nullptr;
#else
        return paConfig().active() && paChain() != nullptr;
#endif
    }

    // ------------------------------------------------------------------
    // Trajectory-domain input shaping
    //
    // shaped_cart(axis, t) = sum_i a_i * raw_cart(axis, t + t_i) over the
    // continuous committed position function — the exact analogue of
    // upstream's trapq-list convolution. Positions outside the committed
    // range clamp to the boundary, which is exact at rest; the generation
    // frontier discipline below ensures the clamped region is never read
    // while motion could still continue there.
    // ------------------------------------------------------------------

    bool useShaping() const
    {
        return !geom_.isExtruder && owner_ &&
               owner_->inputShapingActive();
    }

    /// Convolution-shaped absolute-print-time stepper position.
    /// Cartesian axes are convolved independently before projection —
    /// matching upstream's pre-kinematics Cartesian convolution.
    double evalShapedPosition(double t) const
    {
        MotionPlanner::Vec<TetherMotionBackendAxes::kCeiling, double> shaped{};
        for (int axis = 0; axis < 3; ++axis) {
            const ShaperPulses& sp = owner_->shaperPulses_[axis];
            if (!sp.numPulses) {
                shaped[axis] = owner_->rawPositionAtPrintTime(t)[axis];
                continue;
            }
            double sum = 0.;
            for (int i = 0; i < sp.numPulses; ++i)
                sum += sp.pulses[i].a *
                       owner_->rawPositionAtPrintTime(t + sp.pulses[i].t)
                           [axis];
            shaped[axis] = sum;
        }
        shaped[3] = owner_->rawPositionAtPrintTime(t)[3];
        return projectStepperPos(geom_, shaped[0], shaped[1], shaped[2],
                                 shaped[3]);
    }

    static double shapedPosFn(const void* ctx, double t)
    {
        return static_cast<const AxisStepSource*>(ctx)
            ->evalShapedPosition(t);
    }

    /// Cursor advancement with the shaping retention margin: a window is
    /// fully consumed for a shaped source only when generation has passed
    /// its end plus the convolution's backward reach. This keeps raw
    /// positions evaluable for the settling tail and — because expiry is
    /// the minimum over all source cursors — retains windows for every
    /// other shaped axis as well.
    void advanceShapedCursor(double flushTime)
    {
        if (!queue_)
            return;
        const double postActive = owner_->shaperPostActive_;
        size_t idx = queue_->cursor(srcId_);
        while (idx < queue_->size()) {
            const PlanWindow* w = queue_->at(idx);
            if (!w || w->endPrintTime + postActive > flushTime)
                break;
            ++idx;
        }
        queue_->setCursor(srcId_, idx);
        queue_->expire();
    }

    /// Generate shaped steps continuously over absolute print time.
    /// The generation frontier never enters the region where the
    /// convolution would have to read uncommitted motion: while the
    /// executor holds unflushed input, generation stays shaperPreActive
    /// behind the committed window end; once fully drained, positions
    /// beyond the end are exactly rest and the settling tail generates
    /// completely.
    int32_t generateShapedSteps(StepperKinematics& sk, StepCompress& sc,
                                double genStepsTime)
    {
        const double lastFlushTime = sk.lastFlushTime;
        if (!queue_ || queue_->size() == 0) {
            sk.lastFlushTime = genStepsTime;
            return 0;
        }

        double coverEnd = 0.;
        for (size_t i = 0; i < queue_->size(); ++i) {
            const PlanWindow* w = queue_->at(i);
            if (w)
                coverEnd = std::max(coverEnd, w->endPrintTime);
        }
        const bool drained = owner_->executor_->drained();
        const double limit =
            drained ? coverEnd + owner_->shaperPostActive_
                    : coverEnd - owner_->shaperPreActive_;
        const double end = std::min(genStepsTime, limit);
        // Unlike the other generation paths the not-drained limit is
        // temporary starvation, not consumed output: lastFlushTime must
        // only advance when generation actually ran, or the starved
        // region would be skipped permanently once more input commits.
        if (end <= lastFlushTime)
            return 0;
        // Advance only over what generation actually covered: in the
        // starved case end < genStepsTime and the region in between is
        // not yet safe to convolve-read but WILL contain committed
        // motion once more input flushes — jumping lastFlushTime past
        // it would skip those steps permanently.
        sk.lastFlushTime = end;
        int32_t ret = 0;
        {
            if (std::getenv("HOMING_DEBUG"))
                std::fprintf(stderr,
                             "[tether] genSteps shaped aS=%.3f aE=%.3f"
                             " p(aS)=%.5f p(aE)=%.5f cmdPos=%.5f\n",
                             lastFlushTime, end,
                             evalShapedPosition(lastFlushTime),
                             evalShapedPosition(end), sk.commandedPos);
            // movePrintTime=0 makes the solver's move-local time equal
            // absolute print time; the position function is global.
            ret = itersolveGenStepsRange(sk, sc, 0., end, lastFlushTime,
                                         end, shapedPosFn, this);
            if (ret) {
                advanceShapedCursor(end);
                return ret;
            }
            sk.lastMoveTime = std::max(sk.lastMoveTime, end);
        }
        advanceShapedCursor(end);
        return 0;
    }

    /// Advance this source's window cursor after continuous PA
    /// generation. PlanWindow expiry is independent of paSegments_ —
    /// the latter owns shared plans for as long as the convolution can
    /// still reach them.
    void advancePaCursor(double flushTime)
    {
        if (!queue_)
            return;
        size_t idx = queue_->cursor(srcId_);
        while (idx < queue_->size()) {
            const PlanWindow* w = queue_->at(idx);
            if (!w || w->endPrintTime > flushTime)
                break;
            ++idx;
        }
        queue_->setCursor(srcId_, idx);
        queue_->expire();
    }

    /// Generate the extruder as one continuous absolute-print-time
    /// position function. Unlike the per-window XYZ path this covers
    /// pre-active and post-active smoothing tails and never re-reads a
    /// mutable correction table at a window boundary.
    int32_t generatePaSteps(StepperKinematics& sk, StepCompress& sc,
                            double genStepsTime)
    {
        const double lastFlushTime = sk.lastFlushTime;
        const auto pa = paConfig();
        const auto* chain = paChain();
        const bool deconv =
            pa.model ==
                ExtrusionCompensationModel::LTIDeconv &&
            !pa.deconvTaps.empty();

        const double hst = pa.smoothTime * 0.5;
        const double reach = backendPaReach(pa);
        const double dtK =
            std::clamp(hst / 32., 5e-5, 1e-3);
        const double coverEnd =
            chain->back().endPrintTime;
        const double activeEnd = coverEnd + reach;
        double end = std::min(genStepsTime, activeEnd);
        if (deconv && !owner_->executor_->drained())
            // The inverse-filter kernel reads nominal positions up to
            // `reach` into the future. While the executor still holds
            // unflushed input those positions are uncommitted — clamping
            // them would bake a wrong correction into already-emitted
            // steps. Hold the frontier behind the committed end; the
            // starved region is generated once more input commits.
            end = std::min(end, coverEnd - reach);
        int32_t ret = 0;
        if (end > lastFlushTime) {
            // Advance only over what generation actually covers: in
            // the deconv starvation case end < genStepsTime and the
            // region in between will contain committed motion later —
            // jumping past it would skip those steps permanently. For
            // the PA kernels end == genStepsTime whenever motion is
            // active, so both cases reduce to the same assignment.
            sk.lastFlushTime = end;
            PaGlobalPosCtx ctx{chain, hst, dtK,
                               deconv ? &pa.deconvTaps
                                      : nullptr};
            if (std::getenv("HOMING_DEBUG")) {
                std::fprintf(stderr,
                             "[tether] genSteps PA aS=%.3f aE=%.3f"
                             " p(aS)=%.5f p(aE)=%.5f cmdPos=%.5f\n",
                             lastFlushTime, end,
                             paGlobalPosFn(&ctx, lastFlushTime),
                             paGlobalPosFn(&ctx, end),
                             sk.commandedPos);
            }
            // movePrintTime=0 makes the solver's move-local time equal
            // absolute print time; the position function is global.
            ret = itersolveGenStepsRange(sk, sc, 0., end,
                                         lastFlushTime, end,
                                         paGlobalPosFn, &ctx);
            if (ret) {
                advancePaCursor(genStepsTime);
                return ret;
            }
            sk.lastMoveTime = std::max(sk.lastMoveTime, end);
        }

        advancePaCursor(genStepsTime);
        // Once the generation frontier is beyond a segment's smoothing
        // tail, neither future convolution nor nominal-position lookups
        // can reach that segment again.
        auto& mutableChain = owner_->paChains_[extruderIndex()];
        while (!mutableChain.empty()) {
            const auto& front = mutableChain.front();
            if (front.endPrintTime + reach > sk.lastFlushTime)
                break;
            mutableChain.pop_front();
        }
        return 0;
    }

    TetherMotionBackend* owner_;
    WindowQueue* queue_;
    size_t srcId_;
    StepGeom geom_;
};

// ---------------------------------------------------------------------------
// AxisBinding — one bound stepper
// ---------------------------------------------------------------------------

struct TetherMotionBackend::AxisBinding {
    host::MCUStepper* stepper = nullptr;
    SyncEmitter* se = nullptr;
    StepperKinematics* sk = nullptr;
    std::unique_ptr<AxisStepSource> source;
    bool isExtruder = false;
    /// Extruder axis slot (3 + extruder index); unused for kinematic
    /// bindings.
    size_t axisIndex = 3;
    double cartProj[3] = {0., 0., 0.};
};

// ---------------------------------------------------------------------------
// PlanSink — IPlanSink retaining emitted windows for lazy evaluation
// ---------------------------------------------------------------------------

class TetherMotionBackend::PlanSink final
    : public tether::motion::executor::IPlanSink<TetherMotionBackendAxes::kCeiling, double> {
public:
    explicit PlanSink(TetherMotionBackend& owner) : owner_(owner) {}

    void onPlan(MotionPlanner::MotionPlan<TetherMotionBackendAxes::kCeiling, double> plan,
                double startTimeSec) override
    {
        const bool dbg = std::getenv("HOMING_DEBUG") != nullptr;
        const double t0 =
            dbg ? std::chrono::steady_clock::now().time_since_epoch()
                    .count() / 1e9
                : 0.;
        PlanWindow w;
        w.duration = plan.totalDuration();
        w.startPrintTime = owner_.timeOffset_ + startTimeSec;
        w.endPrintTime = w.startPrintTime + w.duration;
        // The plan is always kept: positions are evaluated lazily in
        // the step solver. Shared ownership lets the PA profile retain
        // exact nominal positions after the FIFO window itself expires.
        w.plan = std::make_shared<MotionPlanner::MotionPlan<TetherMotionBackendAxes::kCeiling, double>>(
            std::move(plan));

        // Attach exactly the input moves represented by this emitted
        // window. flushRolling() deliberately transfers *all* pending
        // metadata into planningMoveMeta_ because the executor cannot
        // know its final rolling cut before profiling; consuming the
        // leading numSegments() entries here makes the actual emitted
        // window authoritative and leaves tail metadata unemitted for the
        // next rolling reoptimization.
        const size_t moveCount = std::min<size_t>(
            w.plan->numSegments(), owner_.planningMoveMeta_.size());
        std::vector<TetherBackendMoveMeta> windowMeta;
        windowMeta.reserve(moveCount);
        std::move(owner_.planningMoveMeta_.begin(),
                  owner_.planningMoveMeta_.begin() + moveCount,
                  std::back_inserter(windowMeta));
        owner_.planningMoveMeta_.erase(
            owner_.planningMoveMeta_.begin(),
            owner_.planningMoveMeta_.begin() + moveCount);
        w.positions = std::make_shared<TetherBackendSyncedPlan>(
            w.plan, std::move(windowMeta));
        computeAxisActiveHull(w);
        w.paMode = appendPaSegments(w);
        const bool paMode = w.paMode;
        const double dur = w.duration;
        fireMoveCallbacks(w, moveCount);
        owner_.windows_->push(std::move(w));
        if (dbg) {
            const double t1 =
                std::chrono::steady_clock::now().time_since_epoch()
                    .count() / 1e9;
            std::fprintf(stderr,
                         "[tether] onPlan dur=%.3f pa=%d ms=%.1f "
                         "execT=%.3f off=%.3f\n",
                         dur, (int)paMode,
                         (t1 - t0) * 1e3, startTimeSec,
                         owner_.timeOffset_);
        }
    }

private:
    /// Invoke move-end timing callbacks with their exact print-time
    /// boundaries. Executor windows in callback-bearing flushes are kept
    /// ExactPath, so piece index is the input-move index. If that
    /// invariant is ever broken, degrade conservatively to the window end
    /// rather than firing an output event early.
    void fireMoveCallbacks(const PlanWindow& w, size_t moveCount)
    {
        auto& allCallbacks = owner_.planningMoveCallbacks_;
        moveCount = std::min(moveCount, allCallbacks.size());
        if (moveCount == 0)
            return;

        std::vector<std::vector<std::function<void(double)>>> fire;
        fire.reserve(moveCount);
        std::move(allCallbacks.begin(), allCallbacks.begin() + moveCount,
                  std::back_inserter(fire));
        allCallbacks.erase(allCallbacks.begin(),
                           allCallbacks.begin() + moveCount);

        const size_t pieces = w.plan->numSegments();
        const auto& pathPieces = w.plan->path().inner().pieces();
        const bool exactMapping =
            pieces == moveCount && pieces == pathPieces.size();
        double cumulativeLength = 0.;
        for (size_t i = 0; i < moveCount; ++i) {
            if (exactMapping)
                cumulativeLength += pathPieces[i].length();
            if (fire[i].empty())
                continue;
            double printTime = w.endPrintTime;
            if (exactMapping) {
                if (const auto rel =
                        w.plan->timeAtArcLength(cumulativeLength))
                    printTime = w.startPrintTime + static_cast<double>(*rel);
            }
            for (auto& callback : fire[i])
                callback(printTime);
        }
    }

    /// axisActive for lazy windows: per-binding excursion bounds from
    /// the NURBS control-point hulls. A curve lies inside the convex
    /// hull of its control points, so the projected-position range over
    /// all control points bounds the true range — linear projections
    /// (cartProj) preserve that containment exactly. For nonlinear
    /// stepper kinematics (!useProj) the hull does not bound the
    /// projection, so those bindings are marked active conservatively
    /// (false positives only cost an early stepper enable).
    void computeAxisActiveHull(PlanWindow& w)
    {
        w.axisActive.assign(owner_.bindings_.size(), 0);
        if (w.plan->numSegments() == 0)
            return;
        const auto& path = w.plan->path().inner();
        const bool anyPieces = !path.pieces().empty();
        for (size_t b = 0; b < owner_.bindings_.size(); ++b) {
            auto& binding = *owner_.bindings_[b];
            // Slot model (#71): no active/inactive distinction at this
            // layer — every extruder's hull reflects its own slot's
            // geometry, so synchronized multi-extrusion lights up all
            // extruding slots and genuinely stationary ones stay dark.
            StepGeom g;
            g.sk = binding.sk;
            std::memcpy(g.cartProj, binding.cartProj,
                        sizeof(g.cartProj));
            g.useProj = g.cartProj[0] != 0. || g.cartProj[1] != 0. ||
                        g.cartProj[2] != 0.;
            g.isExtruder = binding.isExtruder;
            g.axisIndex = binding.axisIndex;
            if (!g.isExtruder && !g.useProj) {
                w.axisActive[b] = anyPieces ? 1 : 0;
                continue;
            }
            double lo = std::numeric_limits<double>::infinity();
            double hi = -lo;
            for (const auto& piece : path.pieces()) {
                for (const auto& cp : piece.controlPoints()) {
                    // Extruders read their own axis slot (#71): a slot
                    // absent from the curve (narrower compressed
                    // dimension) means no motion for this extruder.
                    const double e =
                        cp.dim() > g.axisIndex ? cp[g.axisIndex] : 0.;
                    const double p = projectStepperPos(
                        g, cp[0], cp[1], cp[2], e);
                    lo = std::min(lo, p);
                    hi = std::max(hi, p);
                }
            }
            w.axisActive[b] =
                std::isfinite(lo) && (hi - lo) > 1e-5 ? 1 : 0;
        }
    }

    // -- Cross-window pressure advance --------------------------------
    //
    // Sample every E-active window into the backend-wide print-time
    // profile. The nominal position must be present even when the move
    // itself is not PA-qualified (retraction or extrude-only), because
    // later gaps resume from its endpoint. The convolution input qE is
    // zero for those non-qualified intervals.

    /// Append the window to every active extruder's cross-window PA
    /// chain. Multi-extrusion (#71): each extruder slot owns an
    /// independent chain keyed by its own axis velocity, so synchronized
    /// extrusion applies correct per-extruder compensation. Returns true
    /// when any chain grew (positive-duration representation).
    bool appendPaSegments(PlanWindow& w)
    {
        bool any = false;
        for (size_t e = 0; e < owner_.extruderSlots_.size(); ++e) {
            const size_t b = owner_.extruderSlots_[e];
            if (b == SIZE_MAX || b >= w.axisActive.size() ||
                !w.axisActive[b])
                continue;
            if (appendPaSegment(w, e))
                any = true;
        }
        return any;
    }

    /// Append the window to extruder @p extruderIndex's PA chain.
    bool appendPaSegment(PlanWindow& w, size_t extruderIndex)
    {
        const size_t axis = 3 + extruderIndex;
        const PaParams pa =
            extruderIndex < owner_.paConfigs_.size()
                ? owner_.paConfigs_[extruderIndex]
                : PaParams{};
#if TETHER_ENABLE_PRESSURE_ADVANCE
        const auto law = extruderIndex < owner_.paLaws_.size()
                             ? owner_.paLaws_[extruderIndex]
                             : nullptr;
        if (!backendPaActive(pa, law) || w.duration <= 0. || !w.plan)
            return false;
#else
        if (!pa.active() || w.duration <= 0. || !w.plan)
            return false;
#endif
        const double dur = w.duration;
        const double hst = pa.smoothTime * 0.5;
        // Velocity sampling only discretizes the small PA correction;
        // nominal positions remain exact through the shared plan. About
        // a dozen samples per half-kernel keep interpolation error far
        // below extruder step resolution without reintroducing the eager
        // dense-table reactor stall.
        const double dtV = std::clamp(hst / 12., 2.5e-4, 1.5e-3);
        size_t nV = static_cast<size_t>(std::ceil(dur / dtV)) + 1;
        if (nV < 2)
            nV = 2;
        const double dtSeg = dur / static_cast<double>(nV - 1);

        if (owner_.paChains_.size() <= extruderIndex)
            owner_.paChains_.resize(extruderIndex + 1);

        TetherMotionBackend::PaSegment seg;
        seg.startPrintTime = w.startPrintTime;
        seg.endPrintTime = w.endPrintTime;
        seg.duration = dur;
        seg.dt = dtSeg;
#if TETHER_ENABLE_PRESSURE_ADVANCE
        seg.pa = pa;
        seg.law = law;
#else
        seg.advance = pa.advance;
#endif
        seg.axisIndex = axis;
        seg.plan = w.plan;
        seg.positions = w.positions;
        seg.eStart = w.positions->positionAt(0.)[axis];
        seg.eEnd = w.positions->positionAt(dur)[axis];
        seg.qE.resize(nV);
        for (size_t i = 0; i < nV; ++i) {
            const double t = std::min(i * dtSeg, dur);
            const Vec4 velocity = w.positions->velocityAt(t);
            const double vE = velocity[axis];
            const double xyMoving =
                std::max(std::abs(velocity[0]), std::abs(velocity[1]));
            // Upstream qualifies whole extrusion moves by positive E and
            // X/Y displacement. The plan does not retain per-move flags,
            // so qualification is instantaneous here; crucially it is
            // applied before convolution, making the correction continuous
            // even at rest-to-rest window boundaries. Per extruder: the
            // slot's own velocity qualifies its chain (#71).
            seg.qE[i] = static_cast<float>(
                vE > 0. && xyMoving > 1e-9 ? vE : 0.);
        }
        owner_.paChains_[extruderIndex].push_back(std::move(seg));
        return true;
    }

    TetherMotionBackend& owner_;
};

// ---------------------------------------------------------------------------
// TetherMotionBackend
// ---------------------------------------------------------------------------

TetherMotionBackend::TetherMotionBackend()
    : TetherMotionBackend(Config{})
{
}

TetherMotionBackend::TetherMotionBackend(Config cfg)
    : cfg_(std::move(cfg))
{
    baseLimits_ = cfg_.limits;
    limits_ = baseLimits_;
    windows_ = std::make_unique<WindowQueue>();
    sink_ = std::make_unique<PlanSink>(*this);

    // PA coupling needs the Pareto analytical planner (path-level
    // profilers ignore per-axis feedforward constraints).
    tether::motion::executor::MotionExecutorConfig<TetherMotionBackendAxes::kCeiling, double> ecfg;
    // Phase C1: machine dimension stays the fixed XYZE space; ceiling
    // capacity compresses away at runtime (#71).
    ecfg.machineDim = TetherMotionBackendAxes::kMachineDimXYZE;
    // Ceiling-instantiation guard: axis slots at or above machineDim never
    // carry motion, but compile-time-wide algebra in the planner can still
    // read their limits. Zero there is a poison pill — constraint division
    // clamps the whole plan to a crawl (measured: 10 mm moves regressed to
    // 0.775 mm generated per pump window). Fill any zeroed phantom slot
    // with the first axis's value so it is inert even if touched.
    ecfg.limits = limits_;
    for (size_t a = ecfg.machineDim; a < TetherMotionBackendAxes::kCeiling; ++a) {
        if (ecfg.limits.axis.maxVelocity[a] <= 0.)
            ecfg.limits.axis.maxVelocity[a] = ecfg.limits.axis.maxVelocity[0];
        if (ecfg.limits.axis.maxAcceleration[a] <= 0.)
            ecfg.limits.axis.maxAcceleration[a] = ecfg.limits.axis.maxAcceleration[0];
        if (ecfg.limits.axis.maxJerk[a] <= 0.)
            ecfg.limits.axis.maxJerk[a] = ecfg.limits.axis.maxJerk[0];
        if (ecfg.limits.axis.maxSnap[a] <= 0.)
            ecfg.limits.axis.maxSnap[a] = ecfg.limits.axis.maxSnap[0];
    }
    ecfg.profiler = MotionPlanner::ProfilerType::ParetoTimeEnergy;
    ecfg.maxMovesPerWindow = 0; // flush-driven windows only
    ecfg.maxWindowPathLengthMm = 0.;
    ecfg.defaultFeedMmPerMin = cfg_.defaultFeedMmPerMin;
    // Klipper does not geometrically round motion junctions: its cornering
    // is purely velocity planning. ExactPath is therefore the correct
    // backend semantic. It is also essential for native arcs — a blended
    // line/arc junction trims the rational arc into a generic NURBS,
    // which measured ~40x slower to plan and ~250x slower to evaluate in
    // this Debug build while deviating up to the blend tolerance.
    // Do not let the generic executor auto-emit windows from inside
    // move(): the backend must own every flush so move-local arc metadata
    // can be transferred atomically with the pending move list. Buffered-
    // print-time flushing in ToolHead still bounds lookahead latency, and
    // avoiding incidental count-triggered windows also removes needless
    // rest-to-rest velocity breaks.
    ecfg.maxMovesPerWindow = 0;
    ecfg.plan.blendTolerance = cfg_.blendTolerance;
    ecfg.plan.cornerVelocityMode = cfg_.cornerVelocityMode;
    ecfg.plan.junctionDeviation = cfg_.junctionDeviation;
    executor_ = std::make_unique<
        tether::motion::executor::MotionExecutor<TetherMotionBackendAxes::kCeiling, double>>(*sink_,
                                                             ecfg);

    refreshPaCoupling(true);
}

TetherMotionBackend::~TetherMotionBackend()
{
    for (auto& b : bindings_)
        if (b->se)
            b->se->setStepSource(nullptr);
}

void TetherMotionBackend::bindKinematicSteppers(
    const std::vector<host::MCUStepper*>& steppers)
{
    if (std::getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[tether] bindKinematicSteppers n=%zu\n",
                     steppers.size());
    for (auto* s : steppers)
        addBinding(s, false);
}

void TetherMotionBackend::activateExtruderStepper(
    host::MCUStepper* stepper, double extrudePos)
{
    if (!stepper)
        return; // no extruder stepper — E moves will be rejected

    // Slot model (#71): activation is host-level routing of E-motion
    // deposits. The backend only ensures the stepper is bound to its
    // permanent slot — positions are independent continuous machine
    // coordinates per slot, so nothing rebases, no rest-state contract
    // applies, and switching is safe at any time. Already-bound steppers
    // reactivate for free: their slot never stopped tracking position.
    size_t idx = SIZE_MAX;
    for (size_t b = 0; b < bindings_.size(); ++b)
        if (bindings_[b]->isExtruder && bindings_[b]->stepper == stepper) {
            idx = b;
            break;
        }
    if (idx == SIZE_MAX) {
        // New extruder: assign the first free slot index. In the
        // transitional host the primary extruder activates first and
        // takes index 0 (axis 3), exactly the historical layout.
        size_t e = 0;
        while (e < extruderSlots_.size() &&
               extruderSlots_[e] != SIZE_MAX)
            ++e;
        bindExtruderStepper(stepper, e, extrudePos);
        idx = extruderSlots_[e];
    } else {
        // Existing binding: refresh coupling below; the slot position
        // is already correct (independent machine coordinates).
        // extrudePos is intentionally unused — upstream's rebase does
        // not exist in the slot model.
        (void)extrudePos;
    }

    extruderBinding_ = idx;

    // Coupling follows the active extruder's configuration — the PA
    // provider reads getExtruder() dynamically. Force a refresh: an
    // unchanged snapshot must not leave the planner coupled to the
    // previous extruder's model merely because the values coincide.
    refreshPaCoupling(true);
}

void TetherMotionBackend::bindExtruderStepper(
    host::MCUStepper* stepper, size_t extruderIndex, double extrudePos)
{
    if (!stepper)
        throw host::ConfigError(
            "motion_executor=tether: cannot bind a null extruder stepper");

    // Rebinding an already-bound stepper is a no-op: slots are
    // permanent and positions never rebase.
    for (size_t b = 0; b < bindings_.size(); ++b) {
        if (bindings_[b]->isExtruder && bindings_[b]->stepper == stepper) {
            if (extruderIndex >= extruderSlots_.size())
                extruderSlots_.resize(extruderIndex + 1, SIZE_MAX);
            extruderSlots_[extruderIndex] = b;
            return;
        }
    }

    const size_t axis = 3 + extruderIndex;
    if (axis >= TetherMotionBackendAxes::kCeiling)
        throw host::ConfigError(std::format(
            "motion_executor=tether: extruder slot {} exceeds the axis "
            "ceiling ({})", extruderIndex,
            TetherMotionBackendAxes::kCeiling - 3));

    addBinding(stepper, true, axis);
    const size_t idx = bindings_.size() - 1;
    if (extruderSlots_.size() <= extruderIndex)
        extruderSlots_.resize(extruderIndex + 1, SIZE_MAX);
    extruderSlots_[extruderIndex] = idx;

    // Late bindings must not replay history: their cursor starts past
    // every window committed so far and their clock starts at the
    // current print time.
    const size_t srcId = idx; // binding order == source order
    windows_->setCursor(srcId, windows_->size());
    const double now = plannedPrintTime();
    auto& binding = *bindings_[idx];
    binding.sk->lastFlushTime = now;
    binding.sk->lastMoveTime = now;

    // Widen the axis space for subsequently planned windows. Positions
    // are ceiling-wide internally, so nothing disturbs in-flight plans;
    // the new slot simply did not exist in earlier windows.
    if (axis + 1 > machineDim_) {
        machineDim_ = axis + 1;
        executor_->setMachineDim(machineDim_);
    }

    // Initialize the slot's machine coordinate. The slot never existed
    // before, so setting its position cannot invalidate any committed
    // motion — this is not a rebase of shared coordinates.
    auto pos = executor_->position();
    pos[axis] = extrudePos;
    executor_->setPosition(pos);

    refreshPaCoupling(true);
}

void TetherMotionBackend::setBaseLimits(const Limits& limits)
{
    baseLimits_ = limits;
    limits_ = baseLimits_;
    refreshPaCoupling(true);
    executor_->setKinematicLimits(limits_);
}

void TetherMotionBackend::addBinding(host::MCUStepper* stepper, bool isExtruder,
                                     size_t axisIndex)
{
    if (!stepper || !stepper->syncemitter() ||
        !stepper->getStepperKinematics())
        throw host::ConfigError(
            "motion_executor=tether: stepper lacks kinematics/emitter");
    auto binding = std::make_unique<AxisBinding>();
    binding->stepper = stepper;
    binding->se = stepper->syncemitter();
    binding->sk = stepper->getStepperKinematics();
    binding->isExtruder = isExtruder;
    binding->axisIndex = axisIndex;
    // Carry the shaper generation margins onto late-bound steppers —
    // config-time shaping usually precedes MCU-connect binding.
    if (!isExtruder && inputShapingActive()) {
        binding->sk->genStepsPreActive =
            std::max(binding->sk->genStepsPreActive, shaperPreActive_);
        binding->sk->genStepsPostActive =
            std::max(binding->sk->genStepsPostActive, shaperPostActive_);
    }
    std::memcpy(binding->cartProj, binding->sk->cartProj,
                sizeof(binding->cartProj));
    const size_t srcId = windows_->registerSource();
    StepGeom geom;
    geom.sk = binding->sk;
    std::memcpy(geom.cartProj, binding->cartProj,
                sizeof(geom.cartProj));
    geom.useProj = geom.cartProj[0] != 0. || geom.cartProj[1] != 0. ||
                   geom.cartProj[2] != 0.;
    geom.isExtruder = isExtruder;
    geom.axisIndex = axisIndex;
    binding->source = std::make_unique<AxisStepSource>(
        this, windows_.get(), srcId, geom);
    binding->se->setStepSource(binding->source.get());
    if (isExtruder && extruderBinding_ == SIZE_MAX)
        extruderBinding_ = bindings_.size();
    bindings_.push_back(std::move(binding));
    if (std::getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[tether] addBinding extr=%d total=%zu\n",
                     (int)isExtruder, bindings_.size());
}

void TetherMotionBackend::refreshPaCoupling(bool force)
{
#if TETHER_ENABLE_PRESSURE_ADVANCE
    const std::vector<PaParams> configs =
        paProvider_ ? paProvider_() : std::vector<PaParams>{};
    bool changed = force || configs.size() != paConfigs_.size();
    if (!changed)
        for (size_t i = 0; i < configs.size(); ++i)
            if (!samePressureAdvanceConfig(configs[i], paConfigs_[i])) {
                changed = true;
                break;
            }
    if (!changed)
        return;

    paConfigs_ = configs;
    paLaws_.assign(configs.size(), nullptr);
    auto& ff = limits_.axis.velocityFeedforward;
    auto& gate = limits_.axis.feedforwardRequiresOtherAxes;
    auto& laws = limits_.axis.feedforwardLaws;
    for (size_t a = 3; a < ff.size(); ++a) {
        ff[a] = 0.;
        gate[a] = false;
        laws[a].reset();
    }
    // Per-extruder coupling: each extruder slot carries its own
    // feedforward coefficient/law, so synchronized multi-extrusion
    // constrains every extruder's physical demand independently (#71).
    // Mirror MotionDispatcher::setPressureAdvanceConfig: the linear
    // model uses the scalar coefficient path, while nonlinear models
    // couple through their exact immutable law objects. Cross-WLF also
    // reuses that law application-side: it is the continuous physical
    // pressure curve through (0,0), unlike a raw positive-flow LUT whose
    // low-end clamping would introduce a position jump at flow onset.
    for (size_t e = 0; e < configs.size(); ++e) {
        const PaParams& pa = configs[e];
        ensurePressureAdvanceLut(const_cast<PaParams&>(pa));
        MotionPlanner::FeedforwardLawPtr nonlinearLaw;
        if (pa.model != ExtrusionCompensationModel::Linear &&
            pa.model != ExtrusionCompensationModel::LTIDeconv)
            nonlinearLaw = buildFeedforwardLaw(pa);
        paLaws_[e] = nonlinearLaw;

        // LTI deconvolution is deliberately not planner-coupled: its
        // demand amplification is a time-domain pre-actuation, not a
        // velocity-dependent position offset, so neither the scalar
        // coefficient nor the feedforward-law algebra models it.
        if (pa.model == ExtrusionCompensationModel::LTIDeconv)
            continue;
        if (!backendPaActive(pa, nonlinearLaw))
            continue;
        if (e >= extruderSlots_.size() || extruderSlots_[e] == SIZE_MAX)
            continue;
        const size_t axis = 3 + e;
        if (axis >= ff.size())
            break;
        gate[axis] = true;
        if (pa.model == ExtrusionCompensationModel::Linear)
            ff[axis] = pa.pressureAdvance;
        else
            laws[axis] = nonlinearLaw;
    }
    executor_->setKinematicLimits(limits_);

    // Surface the convolution reach on every extruder's scan-window
    // margins with its own kernel's reach. The PA kernels carry theirs
    // through the trapq smooth time even with a zero coefficient, but
    // deconvolution has no smooth time — without this the generation
    // machinery would not wake early enough for the kernel's pre-active
    // reach.
    for (size_t e = 0; e < extruderSlots_.size(); ++e) {
        if (extruderSlots_[e] == SIZE_MAX)
            continue;
        const PaParams pa = e < paConfigs_.size() ? paConfigs_[e]
                                                  : PaParams{};
        const auto law = e < paLaws_.size() ? paLaws_[e] : nullptr;
        const double reach =
            backendPaActive(pa, law) ? backendPaReach(pa) : 0.;
        auto* sk = bindings_[extruderSlots_[e]]->sk;
        if (sk && reach > 0.) {
            sk->genStepsPreActive =
                std::max(sk->genStepsPreActive, reach);
            sk->genStepsPostActive =
                std::max(sk->genStepsPostActive, reach);
        }
    }
#else
    (void)force;
#endif
}

TetherMotionBackend::Vec4 TetherMotionBackend::ingestTargetPosition(
    const std::vector<double>& endPos)
{
    Vec4 target = executor_->position();
    const Vec4 cur = executor_->position();
    const size_t n = std::min(endPos.size(), machineDim_);
    for (size_t i = 0; i < n; ++i)
        target[i] = endPos[i];
    // Loud-failure audit: motion in a slot the backend has no bound
    // extruder for can never produce steps. Dropping it silently would
    // corrupt the print, so reject instead (#71 multi-extrusion).
    for (size_t i = n; i < endPos.size(); ++i) {
        if (std::abs(endPos[i] - cur[i]) > 1e-9)
            throw host::CommandError(std::format(
                "motion_executor=tether: move targets axis slot {} "
                "beyond the bound axis space ({}) — extruder not "
                "registered?", i, machineDim_));
    }
    for (size_t e = 0; e < extruderSlots_.size(); ++e) {
        if (extruderSlots_[e] == SIZE_MAX &&
            std::abs(target[3 + e] - cur[3 + e]) > 1e-9)
            throw host::CommandError(std::format(
                "motion_executor=tether: extrusion move on unbound "
                "extruder slot {}", e));
    }
    return target;
}

void TetherMotionBackend::move(const std::vector<double>& endPos,
                               double feedMmPerMin)
{
    refreshPaCoupling();
    const Vec4 cur = executor_->position();
    const Vec4 target = ingestTargetPosition(endPos);
    if (extruderSlots_.empty() &&
        std::abs(target[3] - cur[3]) > 1e-9)
        throw host::CommandError(
            "motion_executor=tether: E-axis move without a bound "
            "extruder stepper");
    // Buffered-motion estimate for the lazy window flush (upstream
    // lookahead addMove -> processLookahead(lazy) analogue).
    double spatialLenSq = 0.;
    double fullLenSq = 0.;
    for (size_t i = 0; i < machineDim_; ++i) {
        const double d = target[i] - cur[i];
        fullLenSq += d * d;
        if (i < 3)
            spatialLenSq += d * d;
    }
    const double spatialMm = std::sqrt(spatialLenSq);
    const double fullMm = std::sqrt(fullLenSq);
    const double plannerFeedMmPerMin = plannerFeedForSpatialSemantics(
        feedMmPerMin, spatialMm, fullMm);
    const double feedMmS =
        (plannerFeedMmPerMin > 0. ? plannerFeedMmPerMin
                                  : cfg_.defaultFeedMmPerMin) /
        60.;
    pendingEstSec_ += fullMm / std::max(feedMmS, 1e-6);
    double maxDelta = 0.;
    for (size_t i = 0; i < machineDim_; ++i)
        maxDelta = std::max(maxDelta,
                            std::abs(target[i] - executor_->position()[i]));
    const bool queuesMove = maxDelta > 1e-12;
    const double moveEstSec = fullMm / std::max(feedMmS, 1e-6);
    executor_->move(target, plannerFeedMmPerMin, true);
    if (queuesMove) {
        pendingMoveMeta_.push_back({}); // linear move: no angular resync
        pendingMoveCallbacks_.emplace_back();
        pendingMoveEstSec_.push_back(moveEstSec);
    }
    if (pendingEstSec_ > cfg_.bufferTimeHighSec) {
        flushRolling();
    }
}

void TetherMotionBackend::moveArc(const std::vector<double>& endPos,
                                  const std::vector<double>& centerPos,
                                  MotionArcPlane plane, bool clockwise,
                                  double feedMmPerMin)
{
    refreshPaCoupling();
    Vec4 target = ingestTargetPosition(endPos);
    Vec4 center = executor_->position();
    for (size_t i = 0; i < machineDim_; ++i) {
        if (i < centerPos.size())
            center[i] = centerPos[i];
    }
    if (extruderSlots_.empty() &&
        std::abs(target[3] - executor_->position()[3]) > 1e-9)
        throw host::CommandError(
            "motion_executor=tether: E-axis move without a bound "
            "extruder stepper");

    const Vec4 start = executor_->position();
    const ArcTravelMm travel =
        estimateArcTravelMm(start, target, center, plane, clockwise);
    const double plannerFeedMmPerMin = plannerFeedForSpatialSemantics(
        feedMmPerMin, travel.spatial, travel.full);
    const double feedMmS =
        (plannerFeedMmPerMin > 0. ? plannerFeedMmPerMin
                                  : cfg_.defaultFeedMmPerMin) /
        60.;
    pendingEstSec_ += travel.full / std::max(feedMmS, 1e-6);
    const double moveEstSec = travel.full / std::max(feedMmS, 1e-6);
    executor_->moveArc(target, center, toPlannerPlane(plane), clockwise,
                       plannerFeedMmPerMin, true);
    pendingMoveMeta_.push_back(
        makeArcMoveMeta(start, target, center, plane, clockwise));
    pendingMoveCallbacks_.emplace_back();
    pendingMoveEstSec_.push_back(moveEstSec);
    if (pendingEstSec_ > cfg_.bufferTimeHighSec) {
        flushRolling();
    }
}

void TetherMotionBackend::moveNurbs(
    const MotionNurbsCurveData& curve, double feedMmPerMin)
{
    refreshPaCoupling();
    if (curve.controlPoints.size() < 2)
        throw host::CommandError(
            "motion_executor=tether: NURBS move needs at least two control points");
    if (curve.degree == 0)
        throw host::CommandError(
            "motion_executor=tether: NURBS move degree must be positive");

    std::vector<Vec4> poles;
    poles.reserve(curve.controlPoints.size());
    for (const auto& cp : curve.controlPoints) {
        Vec4 v;
        for (size_t i = 0; i < cp.size() && i < machineDim_; ++i)
            v[i] = cp[i];
        poles.push_back(v);
    }
    const Vec4 target = poles.back();
    if (extruderSlots_.empty() &&
        std::abs(target[3] - executor_->position()[3]) > 1e-9)
        throw host::CommandError(
            "motion_executor=tether: E-axis move without a bound "
            "extruder stepper");

    const double spatialMm = transformedNurbsLength(curve, 3);
    const double fullMm =
        transformedNurbsLength(curve, machineDim_);
    const double plannerFeedMmPerMin = plannerFeedForSpatialSemantics(
        feedMmPerMin, spatialMm, fullMm);
    const double feedMmS =
        (plannerFeedMmPerMin > 0. ? plannerFeedMmPerMin
                                  : cfg_.defaultFeedMmPerMin) /
        60.;
    pendingEstSec_ += fullMm / std::max(feedMmS, 1e-6);
    const double moveEstSec = fullMm / std::max(feedMmS, 1e-6);
    executor_->moveNurbs(poles, curve.weights, curve.knots, curve.degree,
                         plannerFeedMmPerMin, true);
    pendingMoveMeta_.push_back({}); // kernel-native curve: exact geometry
    pendingMoveCallbacks_.emplace_back();
    pendingMoveEstSec_.push_back(moveEstSec);
    if (pendingEstSec_ > cfg_.bufferTimeHighSec)
        flushRolling();
}

void TetherMotionBackend::flushRolling()
{
    refreshPaCoupling();
    if (executor_->drained())
        return;

    // Transfer the complete pending metadata list, not a predicted rolling
    // prefix. The executor's final cut is known only after it profiles the
    // lookahead batch; PlanSink consumes exactly the pieces in the window
    // actually emitted, and the remaining suffix is moved back below for
    // reoptimization. Moving (rather than copying) also preserves move-only
    // callable state captured by output-pin timing callbacks.
    planningMoveMeta_ = std::move(pendingMoveMeta_);
    planningMoveCallbacks_ = std::move(pendingMoveCallbacks_);
    pendingMoveMeta_.clear();
    pendingMoveCallbacks_.clear();

    const auto anyArc = std::any_of(
        planningMoveMeta_.begin(), planningMoveMeta_.end(),
        [](const TetherBackendMoveMeta& meta) { return meta.isArc; });
    const auto anyCallbacks = std::any_of(
        planningMoveCallbacks_.begin(), planningMoveCallbacks_.end(),
        [](const auto& callbacks) { return !callbacks.empty(); });
    // Conservatively keep the whole batch ExactPath if any move in it
    // requires piece/move-index synchronization. The rolling cut is not
    // knowable before profiling, and ExactPath is the correct fallback.
    executor_->planConfig().blendTolerance =
        (anyArc || anyCallbacks) ? 0. : cfg_.blendTolerance;

    const size_t emitted = executor_->flushRolling();

    // Whatever PlanSink did not consume belongs to the retained tail.
    pendingMoveMeta_ = std::move(planningMoveMeta_);
    pendingMoveCallbacks_ = std::move(planningMoveCallbacks_);
    planningMoveMeta_.clear();
    planningMoveCallbacks_.clear();

    // Keep the retained tail in the lazy buffered-time estimate. Resetting
    // the estimate to zero after every rolling emission would let the
    // uncommitted lookahead grow past bufferTimeHigh whenever input arrives
    // in small chunks.
    const size_t consumed = std::min(emitted, pendingMoveEstSec_.size());
    pendingMoveEstSec_.erase(pendingMoveEstSec_.begin(),
                             pendingMoveEstSec_.begin() + consumed);
    pendingEstSec_ = 0.;
    for (const double est : pendingMoveEstSec_)
        pendingEstSec_ += est;
    if (consumed < emitted) // defensive: metadata must stay piece-aligned
        pendingEstSec_ = 0.;
}

void TetherMotionBackend::flush()
{
    refreshPaCoupling();
    pendingEstSec_ = 0.;
    const bool dbg = std::getenv("HOMING_DEBUG") != nullptr;
    const double t0 =
        dbg ? std::chrono::steady_clock::now().time_since_epoch()
                .count() / 1e9
            : 0.;
    const bool hasArcMove = std::any_of(
        pendingMoveMeta_.begin(), pendingMoveMeta_.end(),
        [](const TetherBackendMoveMeta& meta) { return meta.isArc; });
    const bool hasMoveCallbacks = std::any_of(
        pendingMoveCallbacks_.begin(), pendingMoveCallbacks_.end(),
        [](const auto& callbacks) { return !callbacks.empty(); });
    // Geometric blending can trim pieces and insert blend pieces, which
    // intentionally breaks the ExactPath one-piece-per-input-move mapping
    // used by exact angular arc synchronization and move-end timing
    // callbacks. Keep those windows exact; ordinary line-only windows may
    // use certified tolerance blending.
    executor_->planConfig().blendTolerance =
        (hasArcMove || hasMoveCallbacks) ? 0. : cfg_.blendTolerance;
    planningMoveMeta_ = std::move(pendingMoveMeta_);
    planningMoveCallbacks_ = std::move(pendingMoveCallbacks_);
    pendingMoveMeta_.clear();
    pendingMoveCallbacks_.clear();
    pendingMoveEstSec_.clear();
    executor_->flush();
    // A final flush consumes every pending move, so normally nothing is
    // left. Restore defensively if a zero-duration plan consumed no input.
    pendingMoveMeta_ = std::move(planningMoveMeta_);
    pendingMoveCallbacks_ = std::move(planningMoveCallbacks_);
    planningMoveMeta_.clear();
    planningMoveCallbacks_.clear();
    if (dbg) {
        const double t1 =
            std::chrono::steady_clock::now().time_since_epoch()
                .count() / 1e9;
        std::fprintf(stderr, "[tether] flush ms=%.1f\n",
                     (t1 - t0) * 1e3);
    }
}

void TetherMotionBackend::dwell(double seconds)
{
    refreshPaCoupling();
    // executor_->dwell() flushes internally; route that flush through the
    // backend wrapper first so move-local synchronization metadata is
    // attached to any emitted window.
    flush();
    executor_->dwell(std::max(0., seconds));
}

void TetherMotionBackend::setPosition(const std::vector<double>& newPos)
{
    Vec4 pos = executor_->position();
    for (size_t i = 0; i < 3 && i < newPos.size(); ++i)
        pos[i] = newPos[i];
    // Index 3 (E) intentionally keeps the executor position — upstream
    // toolhead.set_position only rebases XYZ.
    // As with dwell, executor_->setPosition() flushes internally. Use the
    // backend flush first so metadata is attached consistently.
    flush();
    executor_->setPosition(pos);
    pendingMoveMeta_.clear();
    pendingMoveCallbacks_.clear();
    pendingMoveEstSec_.clear();
    planningMoveMeta_.clear();
    planningMoveCallbacks_.clear();
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[tether] setPos execT=%.3f win=%zu\n",
                     executor_->timeSec(), windows_->size());
    windows_->clear();
    paChains_.clear();
    pendingEstSec_ = 0.;
}

bool TetherMotionBackend::drained() const
{
    return executor_->drained();
}

double TetherMotionBackend::plannedPrintTime() const
{
    return timeOffset_ + executor_->timeSec();
}

void TetherMotionBackend::setPrintTimeAnchor(double printTime)
{
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr,
                     "[tether] anchor pt=%.3f execT=%.3f win=%zu\n",
                     printTime, executor_->timeSec(), windows_->size());
    timeOffset_ = printTime - executor_->timeSec();
}

void TetherMotionBackend::wipePendingMotion()
{
    // Drop unemitted rolling lookahead as well as already emitted but
    // ungenerated windows. Homing/probing drip moves normally flush before
    // their interruptible phase, but rolling buffering makes the general
    // case possible; leaving executor moves alive here would detach them
    // from their metadata and resurrect aborted motion later.
    executor_->cancel();
    pendingMoveMeta_.clear();
    pendingMoveCallbacks_.clear();
    pendingMoveEstSec_.clear();
    planningMoveMeta_.clear();
    planningMoveCallbacks_.clear();
    // Upstream wipe_trapq analogue: drop plan windows whose steps
    // were never generated. StepperKinematics state (commandedPos,
    // lastFlushTime/lastMoveTime) persists so position accounting
    // reflects only what was actually streamed.
    if (windows_->size() != 0) {
        // Rewind the plan timeline to the start of the first
        // ungenerated window: upstream wiped trapq moves never
        // advanced toolhead.print_time, so the aborted tail must not
        // occupy the schedule either — otherwise every interrupted
        // homing/probing move leaves print_time permanently ahead of
        // the MCU and subsequent moves are scheduled seconds into the
        // future (trsync timeouts).
        const double rewindTo = windows_->at(0)->startPrintTime;
        timeOffset_ = rewindTo - executor_->timeSec();
        if (getenv("HOMING_DEBUG"))
            std::fprintf(stderr,
                         "[tether] wipe rewindTo=%.3f execT=%.3f nwin=%zu\n",
                         rewindTo, executor_->timeSec(), windows_->size());
    }
    windows_->clear();
    paChains_.clear();
    pendingEstSec_ = 0.;
}

void TetherMotionBackend::registerMoveCallback(
    std::function<void(double)> callback)
{
    if (!callback)
        return;
    if (pendingMoveCallbacks_.empty()) {
        // Upstream fires immediately with the end print-time of queued
        // motion when the lookahead queue is empty. plannedPrintTime()
        // is exactly the end of all already emitted executor windows.
        callback(plannedPrintTime());
        return;
    }
    pendingMoveCallbacks_.back().push_back(std::move(callback));
}

void TetherMotionBackend::setCornerVelocityConfig(
    MotionPlanner::CornerVelocityMode mode, double junctionDeviation,
    double blendTolerance)
{
    cfg_.cornerVelocityMode = mode;
    cfg_.junctionDeviation = junctionDeviation;
    cfg_.blendTolerance = blendTolerance;
    if (executor_) {
        executor_->planConfig().cornerVelocityMode = mode;
        executor_->planConfig().junctionDeviation = junctionDeviation;
        executor_->planConfig().blendTolerance = blendTolerance;
    }
}

bool TetherMotionBackend::setInputShaperParams(char axis, int n,
                                               const double* a,
                                               const double* t)
{
    const int axisInd = axis - 'x';
    if (axisInd < 0 || axisInd >= 3)
        return false;
    ShaperPulses sp;
    if (inputShaperInitPulses(n, a, t, sp) != 0)
        return false;
    shaperPulses_[axisInd] = sp;

    // Recompute the convolution time extents over enabled axes, matching
    // upstream noteGenerationTime()'s preActive/postActive derivation:
    // pulses are centroid-shifted, so the positive tail is the last
    // pulse's time and the negative reach is the first pulse's negation.
    shaperPreActive_ = 0.;
    shaperPostActive_ = 0.;
    for (const auto& pulses : shaperPulses_) {
        if (!pulses.numPulses)
            continue;
        const double pre = pulses.pulses[pulses.numPulses - 1].t;
        const double post = -pulses.pulses[0].t;
        shaperPreActive_ = std::max(shaperPreActive_, pre);
        shaperPostActive_ = std::max(shaperPostActive_, post);
    }

    // Surface the generation margins on the bound steppers' kinematics
    // so scan-window bookkeeping accounts for the convolution reach
    // (the wrappers upstream would carry these never exist on this path).
    for (auto& binding : bindings_) {
        if (binding->isExtruder || !binding->sk)
            continue;
        binding->sk->genStepsPreActive =
            std::max(binding->sk->genStepsPreActive, shaperPreActive_);
        binding->sk->genStepsPostActive =
            std::max(binding->sk->genStepsPostActive, shaperPostActive_);
    }
    return true;
}

bool TetherMotionBackend::inputShapingActive() const
{
    for (const auto& pulses : shaperPulses_)
        if (pulses.numPulses)
            return true;
    return false;
}

TetherMotionBackend::Vec4
TetherMotionBackend::rawPositionAtPrintTime(double t) const
{
    // Positions are continuous across committed windows, so times in
    // gaps or outside the committed range clamp to the nearest boundary
    // — exact whenever the machine is at rest there, which the shaped
    // generation frontier guarantees for every read.
    const size_t n = windows_->size();
    if (n == 0)
        return executor_->position();
    for (size_t i = 0; i < n; ++i) {
        const PlanWindow* w = windows_->at(i);
        if (!w || !w->positions)
            continue;
        if (t <= w->startPrintTime)
            return w->positions->positionAt(0.);
        if (t < w->endPrintTime)
            return w->positions->positionAt(t - w->startPrintTime);
    }
    for (size_t i = n; i-- > 0;) {
        const PlanWindow* w = windows_->at(i);
        if (!w || !w->positions)
            continue;
        return w->positions->positionAt(w->duration);
    }
    return executor_->position();
}

void TetherMotionBackend::reset()
{
    executor_->cancel();
    windows_->clear();
    paChains_.clear();
    pendingMoveMeta_.clear();
    pendingMoveCallbacks_.clear();
    pendingMoveEstSec_.clear();
    planningMoveMeta_.clear();
    planningMoveCallbacks_.clear();
    pendingEstSec_ = 0.;
}

size_t TetherMotionBackend::pendingWindows() const
{
    return windows_->size();
}

size_t TetherMotionBackend::pendingPaSegments() const
{
    size_t total = 0;
    for (const auto& chain : paChains_)
        total += chain.size();
    return total;
}

} // namespace tether::klipper::motion
