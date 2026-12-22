#include "tether/klipper/motion/TetherMotionBackend.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/motion/IterSolve.hpp"
#include "tether/klipper/motion/MotionBackend.hpp"

namespace tether::klipper::motion {

namespace {

/// One emitted MotionPlan window with per-stepper sampled position
/// tables. Tables are indexed by binding slot (== AxisStepSource
/// source id); each entry is the stepper-coordinate position (mm)
/// sampled at uniform dt over [0, duration].
struct PlanWindow {
    double startPrintTime = 0.;
    double duration = 0.;
    double endPrintTime = 0.;
    double dt = 0.;
    std::vector<std::vector<float>> tables;
    std::vector<uint8_t> axisActive;
};

/// Context for tablePosFn — shared between definition and call site.
struct TableLookupCtx {
    const float* tab;
    double dt;
    size_t n;
};

/// Position lookup over a sampled table (linear interpolation).
double tablePosFn(const void* ctx, double t)
{
    const auto* c = static_cast<const TableLookupCtx*>(ctx);
    const double x = t / c->dt;
    if (x <= 0.)
        return c->tab[0];
    const size_t i = static_cast<size_t>(x);
    if (i + 1 >= c->n)
        return c->tab[c->n - 1];
    const double f = x - static_cast<double>(i);
    return c->tab[i] + (c->tab[i + 1] - c->tab[i]) * f;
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
    AxisStepSource(WindowQueue* queue, size_t srcId)
        : queue_(queue), srcId_(srcId)
    {
    }

    int32_t generateSteps(StepperKinematics& sk, StepCompress& sc,
                          double genStepsTime) override
    {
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
            if (srcId_ < w->tables.size() && !w->tables[srcId_].empty()) {
                const double aS =
                    std::max(lastFlushTime, w->startPrintTime);
                const double aE = std::min(genStepsTime, wEnd);
                if (aE > aS) {
                    const TableLookupCtx ctx{
                        w->tables[srcId_].data(), w->dt,
                        w->tables[srcId_].size()};
                    const int32_t ret = itersolveGenStepsRange(
                        sk, sc, w->startPrintTime, w->duration, aS, aE,
                        &tablePosFn, &ctx);
                    if (ret) {
                        queue_->setCursor(srcId_, idx);
                        return ret;
                    }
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
    WindowQueue* queue_;
    size_t srcId_;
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
// PlanSink — IPlanSink realizing windows into sampled tables
// ---------------------------------------------------------------------------

class TetherMotionBackend::PlanSink final
    : public tether::motion::executor::IPlanSink<4, double> {
public:
    explicit PlanSink(TetherMotionBackend& owner) : owner_(owner) {}

    void onPlan(MotionPlanner::MotionPlan<4, double> plan,
                double startTimeSec) override
    {
        PlanWindow w;
        w.duration = plan.totalDuration();
        w.startPrintTime = owner_.timeOffset_ + startTimeSec;
        w.endPrintTime = w.startPrintTime + w.duration;
        buildTables(w, plan);
        owner_.windows_->push(std::move(w));
    }

private:
    void buildTables(PlanWindow& w,
                     const MotionPlanner::MotionPlan<4, double>& plan)
    {
        const double dur = w.duration;
        w.tables.assign(owner_.bindings_.size(), {});
        w.axisActive.assign(owner_.bindings_.size(), 0);
        if (dur <= 0.) {
            w.dt = 1e-3;
            return;
        }
        const double dt = std::clamp(
            dur / static_cast<double>(owner_.cfg_.windowTableSamples),
            2e-4, 1e-3);
        const size_t n = static_cast<size_t>(std::ceil(dur / dt)) + 1;
        w.dt = dt;

#if TETHER_ENABLE_PRESSURE_ADVANCE
        const auto pa = owner_.paProvider_ ? owner_.paProvider_()
                                           : TetherMotionBackend::PaParams{};
        const bool doPa =
            pa.active() && owner_.extruderBinding_ != SIZE_MAX;
        const double hst = pa.smoothTime * 0.5;
        std::vector<double> ev, vv, xv, yv;
        if (doPa) {
            ev.assign(n, 0.);
            vv.assign(n, 0.);
            xv.assign(n, 0.);
            yv.assign(n, 0.);
        }
#else
        const bool doPa = false;
#endif

        for (size_t b = 0; b < owner_.bindings_.size(); ++b) {
            auto& binding = *owner_.bindings_[b];
            auto& tab = w.tables[b];
            tab.resize(n);
            const bool isE = (b == owner_.extruderBinding_);

#if TETHER_ENABLE_PRESSURE_ADVANCE
            if (isE && doPa) {
                // Single evaluateAt pass: E position, E velocity, and
                // X/Y velocity (PA gate proxy — upstream gates PA on
                // moves with X or Y displacement).
                for (size_t i = 0; i < n; ++i) {
                    const auto st =
                        plan.evaluateAt(std::min(i * dt, dur));
                    ev[i] = st.position[3];
                    vv[i] = st.velocity[3];
                    xv[i] = st.velocity[0];
                    yv[i] = st.velocity[1];
                }
                // Triangular-kernel smoothed E velocity -> PA offset.
                // vsmooth(t) = sum_j v[j] * max(0, 1-|t-tj|/hst)/hst * dt
                const size_t W =
                    static_cast<size_t>(std::ceil(hst / dt)) + 1;
                for (size_t i = 0; i < n; ++i) {
                    const double ti = i * dt;
                    const size_t j0 = i > W ? i - W : 0;
                    const size_t j1 = std::min(n - 1, i + W);
                    double acc = 0.;
                    for (size_t j = j0; j <= j1; ++j) {
                        const double d = std::abs(ti - j * dt);
                        if (d < hst)
                            acc += vv[j] * (1. - d / hst);
                    }
                    const double vs = acc / hst * dt;
                    const bool xyMoving =
                        std::max(std::abs(xv[i]), std::abs(yv[i])) >
                        1e-9;
                    tab[i] = static_cast<float>(
                        ev[i] +
                        (xyMoving ? pa.advance * std::max(vs, 0.) : 0.));
                }
            } else
#endif
            if (isE) {
                for (size_t i = 0; i < n; ++i)
                    tab[i] = static_cast<float>(
                        plan.evaluateAt(std::min(i * dt, dur))
                            .position[3]);
            } else {
                const bool useProj =
                    binding.cartProj[0] != 0. ||
                    binding.cartProj[1] != 0. ||
                    binding.cartProj[2] != 0.;
                for (size_t i = 0; i < n; ++i) {
                    const auto st =
                        plan.evaluateAt(std::min(i * dt, dur));
                    double p;
                    if (useProj) {
                        p = binding.cartProj[0] * st.position[0] +
                            binding.cartProj[1] * st.position[1] +
                            binding.cartProj[2] * st.position[2];
                    } else {
                        p = itersolveCalcPositionFromCoord(
                            *binding.sk, st.position[0],
                            st.position[1], st.position[2]);
                    }
                    tab[i] = static_cast<float>(p);
                }
            }
            // Axis-active flag: any excursion worth stepping (drives
            // stepper-enable callbacks; false positives are harmless).
            float lo = tab[0], hi = tab[0];
            for (float v : tab) {
                lo = std::min(lo, v);
                hi = std::max(hi, v);
            }
            w.axisActive[b] = (hi - lo) > 1e-5f;
        }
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
    binding->source =
        std::make_unique<AxisStepSource>(windows_.get(), srcId);
    binding->se->setStepSource(binding->source.get());
    if (isExtruder)
        extruderBinding_ = bindings_.size();
    bindings_.push_back(std::move(binding));
}

void TetherMotionBackend::refreshPaCoupling(bool force)
{
#if TETHER_ENABLE_PRESSURE_ADVANCE
    const PaParams pa = paProvider_ ? paProvider_() : PaParams{};
    if (!force && pa.advance == lastPa_.advance &&
        pa.smoothTime == lastPa_.smoothTime)
        return;
    lastPa_ = pa;
    auto& ff = limits_.axis.velocityFeedforward;
    auto& gate = limits_.axis.feedforwardRequiresOtherAxes;
    auto& laws = limits_.axis.feedforwardLaws;
    ff[3] = 0.;
    gate[3] = false;
    laws[3].reset();
    if (pa.active() && extruderBinding_ != SIZE_MAX) {
        // Mirror MotionDispatcher::setPressureAdvanceConfig: scalar
        // coefficient + other-axes gate for the linear model.
        ff[3] = pa.advance;
        gate[3] = true;
        PressureAdvanceConfig pc;
        pc.enabled = true;
        pc.pressureAdvance = pa.advance;
        pc.smoothTime = pa.smoothTime;
        pc.extruderAxis = 3;
        pc.model = ExtrusionCompensationModel::Linear;
        laws[3] = buildFeedforwardLaw(pc); // nullptr for Linear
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

void TetherMotionBackend::flush()
{
    refreshPaCoupling();
    pendingEstSec_ = 0.;
    executor_->flush();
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
    windows_->clear();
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
    timeOffset_ = printTime - executor_->timeSec();
}

void TetherMotionBackend::reset()
{
    executor_->cancel();
    windows_->clear();
    pendingEstSec_ = 0.;
}

size_t TetherMotionBackend::pendingWindows() const
{
    return windows_->size();
}

} // namespace tether::klipper::motion
