#include "tether/klipper/motion/TetherMotionBackend.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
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
    std::shared_ptr<MotionPlanner::MotionPlan<4, double>> plan;
    bool paMode = false; ///< contributes to the cross-window PA profile
};

/// Per-stepper projection state shared by the lazy plan evaluator and
/// the control-hull axis-activity scan.
struct StepGeom {
    StepperKinematics* sk = nullptr;
    double cartProj[3] = {0., 0., 0.};
    bool useProj = false;
    bool isExtruder = false;
};

/// Map a 4-D plan/control-point position to this stepper's coordinate
/// (mm). E reads axis 3 directly, cartProj bindings take the linear
/// projection, everything else defers to the stepper kinematics callback.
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

/// Context for planPosFn.
struct PlanPosCtx {
    const MotionPlanner::MotionPlan<4, double>* plan;
    const StepGeom* geom;
};

/// Lazy position lookup: evaluate the stored MotionPlan on demand.
double planPosFn(const void* ctx, double t)
{
    const auto* c = static_cast<const PlanPosCtx*>(ctx);
    const auto pos = c->plan->positionAt(t);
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
    if (!pa.enabled || pa.smoothTime <= 0.)
        return false;
    switch (pa.model) {
    case ExtrusionCompensationModel::Linear:
        return pa.pressureAdvance > 0.;
    case ExtrusionCompensationModel::PowerLaw:
        return pa.powerLawBaseGain > 0. && pa.flowIndex > 0. &&
               pa.maxCompensation > 0.;
    case ExtrusionCompensationModel::CrossWlf:
        return pa.crossWlfCompressibilityOverArea > 0. &&
               pa.maxCompensation > 0. && pa.lut && !pa.lut->empty() &&
               law != nullptr;
    }
    return false;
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
            return seg.plan->positionAt(local)[3];
        }
        prev = &seg;
    }
    return segs.back().eEnd;
}

struct PaGlobalPosCtx {
    const PaSegments* segs;
    double hst;
    double dtK;
};

/// Absolute-print-time extruder position under pressure advance.
double paGlobalPosFn(const void* ctx, double t)
{
    const auto* c = static_cast<const PaGlobalPosCtx*>(ctx);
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

/// Conservative arc-travel estimate for the backend's lazy flush
/// heuristic. Exact timing is produced by the finished MotionPlan.
double estimateArcTravelMm(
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
    double extraSq = 0.;
    for (size_t i = 0; i < 4; ++i) {
        if (i == i1 || i == i2)
            continue;
        const double d = end[i] - start[i];
        extraSq += d * d;
    }
    return std::hypot(seg.segmentLength, std::sqrt(extraSq));
}

} // namespace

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
        if (useGlobalPa())
            return generatePaSteps(sk, sc, genStepsTime);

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
                PlanPosCtx pctx{w->plan.get(), &geom_};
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
    bool useGlobalPa() const
    {
#if TETHER_ENABLE_PRESSURE_ADVANCE
        return geom_.isExtruder && owner_ &&
               backendPaActive(owner_->lastPa_, owner_->lastPaLaw_) &&
               !owner_->paSegments_.empty();
#else
        return geom_.isExtruder && owner_ &&
               owner_->lastPa_.active() &&
               !owner_->paSegments_.empty();
#endif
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
        sk.lastFlushTime = genStepsTime;

        const double hst = owner_->lastPa_.smoothTime * 0.5;
        const double dtK =
            std::clamp(hst / 32., 5e-5, 1e-3);
        const double coverEnd =
            owner_->paSegments_.back().endPrintTime;
        const double activeEnd = coverEnd + hst;
        const double end = std::min(genStepsTime, activeEnd);
        int32_t ret = 0;
        if (end > lastFlushTime) {
            PaGlobalPosCtx ctx{&owner_->paSegments_, hst, dtK};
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
        while (!owner_->paSegments_.empty()) {
            const auto& front = owner_->paSegments_.front();
            if (front.endPrintTime + hst > sk.lastFlushTime)
                break;
            owner_->paSegments_.pop_front();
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
    double cartProj[3] = {0., 0., 0.};
};

// ---------------------------------------------------------------------------
// PlanSink — IPlanSink retaining emitted windows for lazy evaluation
// ---------------------------------------------------------------------------

class TetherMotionBackend::PlanSink final
    : public tether::motion::executor::IPlanSink<4, double> {
public:
    explicit PlanSink(TetherMotionBackend& owner) : owner_(owner) {}

    void onPlan(MotionPlanner::MotionPlan<4, double> plan,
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
        w.plan = std::make_shared<MotionPlanner::MotionPlan<4, double>>(
            std::move(plan));
        computeAxisActiveHull(w);
        const bool extrActive =
            owner_.extruderBinding_ != SIZE_MAX &&
            owner_.extruderBinding_ < w.axisActive.size() &&
            w.axisActive[owner_.extruderBinding_];
        if (paCouples() && extrActive)
            w.paMode = appendPaSegment(w);
        const bool paMode = w.paMode;
        const double dur = w.duration;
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
    /// True when pressure advance is active and an extruder is bound.
    bool paCouples() const
    {
#if TETHER_ENABLE_PRESSURE_ADVANCE
        return backendPaActive(owner_.lastPa_, owner_.lastPaLaw_) &&
               owner_.extruderBinding_ != SIZE_MAX;
#else
        return false;
#endif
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
            StepGeom g;
            g.sk = binding.sk;
            std::memcpy(g.cartProj, binding.cartProj,
                        sizeof(g.cartProj));
            g.useProj = g.cartProj[0] != 0. || g.cartProj[1] != 0. ||
                        g.cartProj[2] != 0.;
            g.isExtruder = binding.isExtruder;
            if (!g.isExtruder && !g.useProj) {
                w.axisActive[b] = anyPieces ? 1 : 0;
                continue;
            }
            double lo = std::numeric_limits<double>::infinity();
            double hi = -lo;
            for (const auto& piece : path.pieces()) {
                for (const auto& cp : piece.controlPoints()) {
                    const double e =
                        cp.dim() > 3 ? cp[3] : 0.;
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

    /// Append the window to the cross-window PA profile. Returns true
    /// when the window is represented (positive duration).
    bool appendPaSegment(PlanWindow& w)
    {
        const auto pa = owner_.lastPa_;
        const double dur = w.duration;
#if TETHER_ENABLE_PRESSURE_ADVANCE
        if (!backendPaActive(pa, owner_.lastPaLaw_) || dur <= 0. || !w.plan)
            return false;
#else
        if (!pa.active() || dur <= 0. || !w.plan)
            return false;
#endif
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

        TetherMotionBackend::PaSegment seg;
        seg.startPrintTime = w.startPrintTime;
        seg.endPrintTime = w.endPrintTime;
        seg.duration = dur;
        seg.dt = dtSeg;
#if TETHER_ENABLE_PRESSURE_ADVANCE
        seg.pa = pa;
        seg.law = owner_.lastPaLaw_;
#else
        seg.advance = pa.advance;
#endif
        seg.plan = w.plan;
        seg.eStart = w.plan->positionAt(0.)[3];
        seg.eEnd = w.plan->positionAt(dur)[3];
        seg.qE.resize(nV);
        const auto analytical = w.plan->analyticalSource();
        for (size_t i = 0; i < nV; ++i) {
            const double t = std::min(i * dtSeg, dur);
            Vec4 velocity{};
            if (analytical) {
                // The Pareto planner's analytical source evaluates the
                // velocity vector directly (with a sequential cursor in
                // the sampler facade). Full evaluateAt() would pay for
                // tangent/curvature/source-reference evaluation at every
                // sample — tens of milliseconds per window on the reactor.
                velocity = analytical->velocity(t);
            } else {
                velocity = w.plan->evaluateAt(t).velocity;
            }
            const double vE = velocity[3];
            const double xyMoving =
                std::max(std::abs(velocity[0]), std::abs(velocity[1]));
            // Upstream qualifies whole extrusion moves by positive E and
            // X/Y displacement. The plan does not retain per-move flags,
            // so qualification is instantaneous here; crucially it is
            // applied before convolution, making the correction continuous
            // even at rest-to-rest window boundaries.
            seg.qE[i] = static_cast<float>(
                vE > 0. && xyMoving > 1e-9 ? vE : 0.);
        }
        owner_.paSegments_.push_back(std::move(seg));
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
    tether::motion::executor::MotionExecutorConfig<4, double> ecfg;
    ecfg.limits = limits_;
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
    ecfg.plan.blendTolerance = 0.;
    executor_ = std::make_unique<
        tether::motion::executor::MotionExecutor<4, double>>(*sink_,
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

void TetherMotionBackend::bindExtruderStepper(host::MCUStepper* stepper)
{
    if (extruderBinding_ != SIZE_MAX) {
        if (bindings_[extruderBinding_]->stepper == stepper)
            return; // already bound
        throw host::ConfigError(
            "motion_executor=tether: runtime extruder switch is not "
            "supported");
    }
    if (!stepper)
        return; // no extruder stepper — E moves will be rejected
    if (windows_->size() != 0 || !executor_->drained())
        throw host::ConfigError(
            "motion_executor=tether: extruder must be bound before "
            "motion starts");
    addBinding(stepper, true);
    // Coupling is suppressed until the extruder binding exists. Force a
    // refresh here: an unchanged PA snapshot must not leave the planner
    // uncoupled merely because the last refresh predated the binding.
    refreshPaCoupling(true);
}

void TetherMotionBackend::setBaseLimits(const Limits& limits)
{
    baseLimits_ = limits;
    limits_ = baseLimits_;
    refreshPaCoupling(true);
    executor_->setKinematicLimits(limits_);
}

void TetherMotionBackend::addBinding(host::MCUStepper* stepper, bool isExtruder)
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
    binding->source = std::make_unique<AxisStepSource>(
        this, windows_.get(), srcId, geom);
    binding->se->setStepSource(binding->source.get());
    if (isExtruder)
        extruderBinding_ = bindings_.size();
    bindings_.push_back(std::move(binding));
    if (std::getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[tether] addBinding extr=%d total=%zu\n",
                     (int)isExtruder, bindings_.size());
}

void TetherMotionBackend::refreshPaCoupling(bool force)
{
#if TETHER_ENABLE_PRESSURE_ADVANCE
    PaParams pa = paProvider_ ? paProvider_() : PaParams{};
    ensurePressureAdvanceLut(pa);
    if (!force && samePressureAdvanceConfig(pa, lastPa_))
        return;
    lastPa_ = pa;

    auto& ff = limits_.axis.velocityFeedforward;
    auto& gate = limits_.axis.feedforwardRequiresOtherAxes;
    auto& laws = limits_.axis.feedforwardLaws;
    ff[3] = 0.;
    gate[3] = false;
    laws[3].reset();
    lastPaLaw_.reset();

    // Mirror MotionDispatcher::setPressureAdvanceConfig: the linear
    // model uses the scalar coefficient path, while nonlinear models
    // couple through their exact immutable law objects. Cross-WLF also
    // reuses that law application-side: it is the continuous physical
    // pressure curve through (0,0), unlike a raw positive-flow LUT whose
    // low-end clamping would introduce a position jump at flow onset.
    MotionPlanner::FeedforwardLawPtr nonlinearLaw;
    if (pa.model != ExtrusionCompensationModel::Linear)
        nonlinearLaw = buildFeedforwardLaw(pa);
    lastPaLaw_ = nonlinearLaw;

    if (backendPaActive(pa, nonlinearLaw) &&
        extruderBinding_ != SIZE_MAX) {
        gate[3] = true;
        if (pa.model == ExtrusionCompensationModel::Linear) {
            ff[3] = pa.pressureAdvance;
        } else {
            laws[3] = nonlinearLaw;
        }
    }
    executor_->setKinematicLimits(limits_);
#else
    (void)force;
#endif
}

void TetherMotionBackend::move(const std::vector<double>& endPos,
                               double feedMmPerMin)
{
    refreshPaCoupling();
    Vec4 target = executor_->position();
    for (size_t i = 0; i < 4; ++i)
        if (i < endPos.size())
            target[i] = endPos[i];
    if (extruderBinding_ == SIZE_MAX &&
        std::abs(target[3] - executor_->position()[3]) > 1e-9)
        throw host::CommandError(
            "motion_executor=tether: E-axis move without a bound "
            "extruder stepper");
    // Buffered-motion estimate for the lazy window flush (upstream
    // lookahead addMove -> processLookahead(lazy) analogue).
    double pathLenSq = 0.;
    for (size_t i = 0; i < 4; ++i) {
        const double d = target[i] - executor_->position()[i];
        pathLenSq += d * d;
    }
    const double feedMmS =
        (feedMmPerMin > 0. ? feedMmPerMin : cfg_.defaultFeedMmPerMin) /
        60.;
    pendingEstSec_ += std::sqrt(pathLenSq) / std::max(feedMmS, 1e-6);
    executor_->move(target, feedMmPerMin, true);
    if (pendingEstSec_ > cfg_.bufferTimeHighSec) {
        pendingEstSec_ = 0.;
        flush();
    }
}

void TetherMotionBackend::moveArc(const std::vector<double>& endPos,
                                  const std::vector<double>& centerPos,
                                  MotionArcPlane plane, bool clockwise,
                                  double feedMmPerMin)
{
    refreshPaCoupling();
    Vec4 target = executor_->position();
    Vec4 center = executor_->position();
    for (size_t i = 0; i < 4; ++i) {
        if (i < endPos.size())
            target[i] = endPos[i];
        if (i < centerPos.size())
            center[i] = centerPos[i];
    }
    if (extruderBinding_ == SIZE_MAX &&
        std::abs(target[3] - executor_->position()[3]) > 1e-9)
        throw host::CommandError(
            "motion_executor=tether: E-axis move without a bound "
            "extruder stepper");

    const Vec4 start = executor_->position();
    const double travelMm =
        estimateArcTravelMm(start, target, center, plane, clockwise);
    const double feedMmS =
        (feedMmPerMin > 0. ? feedMmPerMin : cfg_.defaultFeedMmPerMin) /
        60.;
    pendingEstSec_ += travelMm / std::max(feedMmS, 1e-6);
    executor_->moveArc(target, center, toPlannerPlane(plane), clockwise,
                       feedMmPerMin, true);
    if (pendingEstSec_ > cfg_.bufferTimeHighSec) {
        pendingEstSec_ = 0.;
        flush();
    }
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
    executor_->flush();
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
    executor_->dwell(std::max(0., seconds));
}

void TetherMotionBackend::setPosition(const std::vector<double>& newPos)
{
    Vec4 pos = executor_->position();
    for (size_t i = 0; i < 3 && i < newPos.size(); ++i)
        pos[i] = newPos[i];
    // Index 3 (E) intentionally keeps the executor position — upstream
    // toolhead.set_position only rebases XYZ.
    executor_->setPosition(pos);
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[tether] setPos execT=%.3f win=%zu\n",
                     executor_->timeSec(), windows_->size());
    windows_->clear();
    paSegments_.clear();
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
    paSegments_.clear();
    pendingEstSec_ = 0.;
}

void TetherMotionBackend::reset()
{
    executor_->cancel();
    windows_->clear();
    paSegments_.clear();
    pendingEstSec_ = 0.;
}

size_t TetherMotionBackend::pendingWindows() const
{
    return windows_->size();
}

size_t TetherMotionBackend::pendingPaSegments() const
{
    return paSegments_.size();
}

} // namespace tether::klipper::motion
