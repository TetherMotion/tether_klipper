/**
 * @file ToolHead.cpp
 * @brief KLIPPY-031/032 — klippy/toolhead.py ToolHead core port.
 */

#include "tether/klipper/host/ToolHead.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/Extruder.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/motion/MotionBackend.hpp"
#include "tether/klipper/motion/MotionQueuing.hpp"
#include "tether/klipper/motion/TetherMotionBackend.hpp"
#include "tether/motion_planner/geometry/NurbsCurve.hpp"

namespace tether::klipper::host {

namespace {

/// Coroutine sleep until an absolute reactor monotonic time
/// (upstream reactor.pause(waketime) yield point).
host::Task<void> sleepUntil(host::Reactor& reactor, double wakeTime)
{
    host::Completion<void> done(reactor);
    // Capture done by value: the timer may fire after this coroutine's
    // frame (and its `done` local) is gone.
    reactor.registerTimer(
        [done](double) -> double {
            done.complete();
            return host::Reactor::NEVER;
        },
        wakeTime);
    co_await done;
}

/// Build the TetherKernel backend's kinematic limits from toolhead
/// velocity/accel limits plus the primary extruder's E-axis limits.
/// Path limits are set generously — the per-axis constraints do the
/// real work (upstream has no path-level limit; the kernel defaults
/// would throttle diagonal motion).
motion::TetherMotionBackend::Limits makeExecutorLimits(
    double maxVel, double maxAccel, double maxZVel, double maxZAccel,
    const std::vector<std::pair<double, double>>& eLimits,
    double maxJerk = 0.,
    double maxZJerk = 0., double maxSnap = 0.)
{
    using Limits = motion::TetherMotionBackend::Limits;
    Limits lim;
    const double eVel0 = eLimits.empty() ? maxVel * 2. : eLimits[0].first;
    const double eAccel0 =
        eLimits.empty() ? maxAccel * 2. : eLimits[0].second;
    lim.axis.maxVelocity = {maxVel, maxVel, maxZVel, eVel0};
    lim.axis.maxAcceleration = {maxAccel, maxAccel, maxZAccel, eAccel0};
    // Multi-extrusion (#71): every extruder slot carries its own
    // extruder's max_extrude_only limits — they are hardware limits of
    // that extruder's melt zone, not a property of logical E.
    for (std::size_t e = 1; e < eLimits.size(); ++e) {
        const std::size_t a = 3 + e;
        if (a >= lim.axis.maxVelocity.size())
            break;
        lim.axis.maxVelocity[a] = eLimits[e].first;
        lim.axis.maxAcceleration[a] = eLimits[e].second;
    }
    // Ceiling-instantiated executor (#71): axis slots beyond the machine's
    // XYZE space never carry motion, but compile-time-wide machinery can
    // still read their limits. Zero limits there are a poison pill
    // (divisions clamp to nothing); fill them with the spatial values so
    // they are inert even if touched. Runtime-compressed constraint
    // evaluation never iterates them either way.
    for (std::size_t a = 4; a < lim.axis.maxVelocity.size(); ++a) {
        if (lim.axis.maxVelocity[a] == 0.)
            lim.axis.maxVelocity[a] = maxVel;
        if (lim.axis.maxAcceleration[a] == 0.)
            lim.axis.maxAcceleration[a] = maxAccel;
    }
    const double pathScale = 4.;
    lim.path.maxPathVelocity =
        pathScale * std::max({maxVel, eVel0, 1.});
    lim.path.maxPathAcceleration =
        pathScale * std::max({maxAccel, eAccel0, 1.});
    if (maxJerk > 0.) {
        // max_jerk is a spatial resultant limit, exactly like
        // max_accel. For straight moves the path-tangential jerk IS the
        // spatial resultant jerk, so the path-level cap enforces the
        // spatial semantics exactly; per-axis caps additionally bound
        // each actuator's torque-ramp demand. E is physically a motor
        // axis and couples into the spatial motion through pressure
        // advance, so it shares the machine jerk limit. Disabled by
        // default: upstream trapezoids have no jerk limit, and enabling
        // changes accel continuity (an intentional deviation).
        lim.axis.maxJerk = {maxJerk, maxJerk,
                            maxZJerk > 0. ? maxZJerk : maxJerk, maxJerk};
        lim.axis.jerkLimitEnabled = true;
        lim.path.maxPathJerk = maxJerk;
        lim.path.jerkLimitEnabled = true;
    } else {
        lim.path.maxPathJerk = 1e12;
    }
    if (maxSnap > 0. && maxJerk > 0.) {
        lim.axis.maxSnap = {maxSnap, maxSnap, maxSnap, maxSnap};
        lim.axis.snapLimitEnabled = true;
        lim.path.maxPathSnap = maxSnap;
        lim.path.snapLimitEnabled = true;
    } else {
        lim.path.maxPathSnap = 1e15;
    }
    // Centripetal acceleration is a real Cartesian acceleration demand
    // on exact arcs/corners, not a Klipper trapezoid artifact. Use the
    // machine acceleration limit so native circular geometry does not
    // acquire an unbounded radial acceleration merely because it is no
    // longer chord-rasterized.
    lim.path.maxCentripetalAcceleration = maxAccel;
    // Klipper's max_velocity/max_accel are spatial XYZ toolhead limits,
    // not limits in the executor's X/Y/Z/E Euclidean coordinate norm.
    // The subspace constraint scales the scalar-path cap by the spatial
    // tangent fraction, so extrusion can be synchronized without either
    // slowing spatial motion or permitting sqrt(2)-times diagonal
    // acceleration.
    lim.subspaceAxisMask = 0x7;
    lim.maxSubspaceVelocity = maxVel;
    lim.maxSubspaceAcceleration = maxAccel;
    return lim;
}

/// E-axis limits for the backend: upstream applies
/// max_extrude_only_* only to extrusion-only moves; the kernel treats
/// them as the hardware E limits they physically are (same convention
/// as MotionDispatcher).
std::pair<double, double> extruderLimits(ExtraAxisHandler* ea,
                                         double maxVel, double maxAccel)
{
    auto* pe = dynamic_cast<PrinterExtruder*>(ea);
    if (pe)
        return {pe->maxExtrudeOnlyVelocity(), pe->maxExtrudeOnlyAccel()};
    return {maxVel * 2., maxAccel * 2.};
}

/// Per-extruder-slot E limits indexed by extra-axis index (#71).
std::vector<std::pair<double, double>> allExtruderLimits(
    const std::vector<ExtraAxisHandler*>& extraAxes,
    double maxVel, double maxAccel)
{
    std::vector<std::pair<double, double>> out;
    out.reserve(extraAxes.size());
    for (auto* ea : extraAxes)
        out.push_back(extruderLimits(ea, maxVel, maxAccel));
    return out;
}

} // namespace

ToolHead::ToolHead(ConfigWrapper& config,
                   std::optional<std::string> executorOverride)
    : PrinterObject(config.getPrinter())
    , printer_(config.getPrinter())
{
    mcu_ = dynamic_cast<Mcu*>(
        printer_->lookupObject("mcu", nullptr).get());
    if (!mcu_)
        throw ConfigError("toolhead requires an 'mcu' object");

    // Velocity and acceleration control
    maxVelocity_ = config.getFloat("max_velocity",
                                   std::nullopt, std::nullopt,
                                   0., std::nullopt, true);
    maxAccel_ = config.getFloat("max_accel", std::nullopt, std::nullopt,
                                0., std::nullopt, true);
    // Mirror the kinematics modules' max_z_* parsing. The executor has
    // genuine per-axis acceleration constraints, so Z must be limited
    // directly instead of relying on upstream's scalar Move::limitSpeed
    // acceleration reduction (which the native backend cannot represent
    // as a per-move scalar trapezoid adjustment).
    maxZVelocity_ = config.getFloatOr(
                        "max_z_velocity", maxVelocity_, std::nullopt,
                        maxVelocity_, 0., std::nullopt, true)
                        .value();
    maxZAccel_ = config.getFloatOr("max_z_accel", maxAccel_, std::nullopt,
                                   maxAccel_, 0., std::nullopt, true)
                     .value();
    // Smooth-dynamics extension keys (no upstream equivalent — upstream
    // trapezoids have no jerk concept). Zero/unset keeps legacy
    // piecewise-constant-acceleration behavior bit-exactly.
    maxJerk_ = config.getFloatOr("max_jerk", 0., 0., std::nullopt,
                                 std::nullopt, std::nullopt, true)
                   .value();
    maxZJerk_ = config.getFloatOr("max_z_jerk", maxJerk_, 0., std::nullopt,
                                  std::nullopt, std::nullopt, true)
                    .value();
    maxSnap_ = config.getFloatOr("max_snap", 0., 0., std::nullopt,
                                 std::nullopt, std::nullopt, true)
                   .value();
    if (maxSnap_ > 0. && maxJerk_ <= 0.)
        throw ConfigError("max_snap requires max_jerk");
    minCruiseRatio_ = config.getFloatOr(
                          "minimum_cruise_ratio", 0.5, std::nullopt,
                          1., 0., std::nullopt, true)
                          .value();
    squareCornerVelocity_ = config.getFloatOr(
                                "square_corner_velocity", 5., 0.,
                                std::nullopt, std::nullopt, std::nullopt,
                                true)
                                .value();
    calcJunctionDeviation();

    // Print time tracking
    printTime_ = 0.;
    specialQueuingState_ = "NeedPrime";
    canPause_ = !mcu_->isFileoutput();

    // Setup for generating moves
    auto mq = printer_->loadObject(config, "motion_queuing");
    motionQueuing_ =
        dynamic_cast<motion::MotionQueuing*>(mq.get());
    if (!motionQueuing_)
        throw ConfigError("motion_queuing object has unexpected type");
    flushCallbackId_ = motionQueuing_->registerFlushCallback(
        [this](double flushTime, double stepGenTime) {
            handleStepFlush(flushTime, stepGenTime);
        },
        true);
    lookahead_ = std::make_unique<motion::LookAheadQueue>();
    lookahead_->setFlushTime(kBufferTimeHigh);
    trapq_ = motionQueuing_->allocateTrapq();

    // Upstream installs a DummyExtruder as extra_axes[0] until a real
    // extruder object calls set_extruder (KLIPPY-033).
    dummyExtruder_ = std::make_unique<DummyExtruder>(printer_);
    extraAxes_.push_back(dummyExtruder_.get());
    buildExtraAxesStatus();

    // Kinematics class (upstream importlib kinematics.<name>)
    const std::string kinName = config.get("kinematics");
    try {
        kin_ = KinematicsRegistry::instance().load(kinName, *this, config);
    } catch (const ConfigError&) {
        // Covers PinError too (PinError derives from ConfigError);
        // upstream rethrows config.error and pins.error unchanged.
        throw;
    } catch (...) {
        throw ConfigError("Error loading kinematics '" + kinName + "'");
    }
    initMotionBackend(config, executorOverride);
    // Upstream registers klippy:shutdown -> _handle_shutdown.
    printer_->registerEventHandler("klippy:shutdown",
                                   [this](const EventArgs&) {
                                       canPause_ = false;
                                       lookahead_->reset();
                                       if (backend_)
                                           backend_->reset();
                                       return StatusValue{};
                                   });
}

void ToolHead::initMotionBackend(
    ConfigWrapper& config, const std::optional<std::string>& executorOverride)
{
    std::string sel;
    if (executorOverride && !executorOverride->empty())
        sel = *executorOverride;
    else if (auto cfgVal = config.getOr("motion_executor", std::string{}))
        sel = *cfgVal;
    if (sel.empty())
        sel = "trapq";
    const auto kind = motion::motionBackendKindFromString(sel);
    if (!kind)
        throw ConfigError("Invalid motion_executor '" + sel +
                          "' (expected trapq|tether)");
    if (*kind == motion::MotionBackendKind::TrapQ)
        return;

    // TetherKernel: E limits are provisional until setExtruder binds the
    // real PrinterExtruder (limits are refreshed there).
    motion::TetherMotionBackend::Config bcfg;
    bcfg.limits =
        makeExecutorLimits(maxVelocity_, maxAccel_, maxZVelocity_,
                           maxZAccel_,
                           allExtruderLimits(extraAxes_, maxVelocity_,
                                             maxAccel_),
                           maxJerk_,
                           maxZJerk_, maxSnap_);
    bcfg.bufferTimeHighSec = kBufferTimeHigh;
    if (auto modeVal =
            config.getOr("path_corner_mode", std::string{});
        modeVal && !modeVal->empty()) {
        const std::string& mode = *modeVal;
        if (mode == "exact_stop") {
            pathCornerMode_ = MotionPlanner::CornerVelocityMode::ExactStop;
        } else if (mode == "junction_deviation") {
            pathCornerMode_ =
                MotionPlanner::CornerVelocityMode::JunctionDeviation;
        } else if (mode == "legacy_unconstrained") {
            pathCornerMode_ =
                MotionPlanner::CornerVelocityMode::LegacyUnconstrained;
        } else {
            throw ConfigError(
                "Invalid path_corner_mode '" + mode +
                "' (expected exact_stop|junction_deviation|"
                "legacy_unconstrained)");
        }
    }
    if (const auto blendTol = config.getFloatOr(
            "path_blend_tolerance", std::nullopt, 0.)) {
        pathBlendTolerance_ = *blendTol;
        pathBlendToleranceAuto_ = false;
    } else {
        // Exact geometry is the default. Certified continuous contouring
        // is opt-in through path_blend_tolerance because it intentionally
        // deviates from the programmed sharp corner; Klipper's
        // junction_deviation compatibility heuristic never implies such a
        // geometric path deviation.
        pathBlendToleranceAuto_ = true;
        pathBlendTolerance_ = 0.;
    }
    bcfg.cornerVelocityMode = pathCornerMode_;
    bcfg.junctionDeviation = junctionDeviation_;
    bcfg.blendTolerance = pathBlendTolerance_;
    auto backend =
        std::make_unique<motion::TetherMotionBackend>(bcfg);
    backend->bindKinematicSteppers(kin_->getSteppers());
    backend->setPaProvider([this]() {
        // Per-extruder configs indexed by extra-axis slot (#71
        // multi-extrusion): each extruder's compensation couples to its
        // own axis independently, so synchronized extrusion constrains
        // and compensates every extruder by its own live configuration.
        std::vector<motion::TetherMotionBackend::PaParams> out;
        out.reserve(extraAxes_.size());
        for (auto* ea : extraAxes_) {
            motion::TetherMotionBackend::PaParams pa;
            auto* pe = dynamic_cast<PrinterExtruder*>(ea);
            if (pe && pe->extruderStepper()) {
#if TETHER_ENABLE_PRESSURE_ADVANCE
                pa = pe->extruderStepper()->pressureAdvanceConfig();
#else
                pa.advance = pe->extruderStepper()->pressureAdvance();
                pa.smoothTime = pe->extruderStepper()->smoothTime();
#endif
            }
            out.push_back(pa);
        }
        return out;
    });
    backend->setPrintTimeAnchor(printTime_);
    backend_ = std::move(backend);
}

void ToolHead::syncBackendMotion()
{
    const double pt = backend_->plannedPrintTime();
    advanceMoveTime(pt);
    motionQueuing_->noteMcuMovequeueActivity(pt);
}

bool ToolHead::lookaheadEmpty() const
{
    return backend_ ? backend_->drained() : lookahead_->isEmpty();
}

ToolHead::~ToolHead() = default;

void ToolHead::calcJunctionDeviation()
{
    const double scv2 = squareCornerVelocity_ * squareCornerVelocity_;
    junctionDeviation_ =
        scv2 * (std::sqrt(2.) - 1.) / maxAccel_;
    mcrPseudoAccel_ = maxAccel_ * (1. - minCruiseRatio_);
}

std::tuple<double, double, double, double> ToolHead::setMaxVelocities(
    std::optional<double> maxVelocity, std::optional<double> maxAccel,
    std::optional<double> squareCornerVelocity,
    std::optional<double> minCruiseRatio)
{
    if (maxVelocity)
        maxVelocity_ = *maxVelocity;
    if (maxAccel)
        maxAccel_ = *maxAccel;
    if (squareCornerVelocity)
        squareCornerVelocity_ = *squareCornerVelocity;
    if (minCruiseRatio)
        minCruiseRatio_ = *minCruiseRatio;
    calcJunctionDeviation();
    if (pathBlendToleranceAuto_)
        pathBlendTolerance_ = 0.;
    if (backend_) {
        auto* tb = dynamic_cast<motion::TetherMotionBackend*>(
            backend_.get());
        if (tb) {
            tb->setBaseLimits(
                makeExecutorLimits(maxVelocity_, maxAccel_,
                                   maxZVelocity_, maxZAccel_,
                                   allExtruderLimits(extraAxes_,
                                                     maxVelocity_,
                                                     maxAccel_),
                                   maxJerk_, maxZJerk_,
                                   maxSnap_));
            tb->setCornerVelocityConfig(pathCornerMode_,
                                        junctionDeviation_,
                                        pathBlendTolerance_);
        }
    }
    return {maxVelocity_, maxAccel_, squareCornerVelocity_,
            minCruiseRatio_};
}

motion::MoveContext ToolHead::moveContext() const
{
    motion::MoveContext ctx;
    ctx.maxVelocity = maxVelocity_;
    ctx.maxAccel = maxAccel_;
    ctx.junctionDeviation = junctionDeviation_;
    ctx.mcrPseudoAccel = mcrPseudoAccel_;
    ctx.extraJunctions.reserve(extraAxes_.size());
    for (size_t i = 0; i < extraAxes_.size(); ++i) {
        auto* ea = extraAxes_[i];
        ctx.extraJunctions.push_back(
            [ea](const motion::Move& prev, const motion::Move& mv,
                 size_t axis) { return ea->calcJunction(prev, mv, axis); });
    }
    return ctx;
}

void ToolHead::processLookahead(bool lazy)
{
    auto moves = lookahead_->flush(lazy);
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[th] processLookahead lazy=%d moves=%zu\n",
                     lazy ? 1 : 0, moves.size());
    if (moves.empty())
        return;
    // Resync print_time if necessary
    if (!specialQueuingState_.empty()) {
        // Transition from "NeedPrime"/"Priming" state to main state
        specialQueuingState_.clear();
        needCheckPause_ = -1.;
        calcPrintTime();
    }
    // Queue moves into trapezoid motion queue (trapq)
    double nextMoveTime = printTime_;
    {
        // Upstream wraps this section in reactor.assert_no_pause().
        auto noPause = printer_->reactor().assertNoPause();
        for (auto& move : moves) {
        if (move->isKinematicMove) {
            trapq_->append(nextMoveTime, move->accelT, move->cruiseT,
                           move->decelT, move->startPos[0],
                           move->startPos[1], move->startPos[2],
                           move->axesR[0], move->axesR[1],
                           move->axesR[2], move->startV, move->cruiseV,
                           move->accel);
        }
        for (size_t e = 0; e < extraAxes_.size(); ++e) {
            if (e + 3 < move->axesD.size() && move->axesD[e + 3] != 0.)
                extraAxes_[e]->processMove(nextMoveTime, *move, e + 3);
        }
        nextMoveTime = nextMoveTime + move->accelT + move->cruiseT +
                       move->decelT;
        for (auto& cb : move->timingCallbacks)
            cb(nextMoveTime);
        }
    }
    // Generate steps for moves
    advanceMoveTime(nextMoveTime);
    motionQueuing_->noteMcuMovequeueActivity(nextMoveTime);
}

void ToolHead::flushLookahead(bool isRunout)
{
    // Transit from "NeedPrime"/"Priming"/main state to "NeedPrime"
    const double prevPrintTime = printTime_;
    if (backend_) {
        // Mirror processLookahead's special-state transition: resync
        // print_time, re-anchor the executor timeline, then emit all
        // buffered windows.
        if (!specialQueuingState_.empty() && !backend_->drained()) {
            specialQueuingState_.clear();
            needCheckPause_ = -1.;
            calcPrintTime();
            backend_->setPrintTimeAnchor(printTime_);
        }
        backend_->flush();
        syncBackendMotion();
    } else {
        processLookahead();
    }
    specialQueuingState_ = "NeedPrime";
    needCheckPause_ = -1.;
    lookahead_->setFlushTime(kBufferTimeHigh);
    checkStallTime_ = 0.;
    if (isRunout && prevPrintTime != printTime_)
        checkStallTime_ = printTime_;
}

void ToolHead::handleStepFlush(double /*flushTime*/,
                               double stepGenTime)
{
    if (!specialQueuingState_.empty())
        return;
    // In "main" state - flush lookahead if buffer runs low
    const double kinFlushDelay = motionQueuing_->getKinFlushDelay();
    if (stepGenTime >= printTime_ - kinFlushDelay - 0.001)
        flushLookahead(true);
}

void ToolHead::flushStepGeneration()
{
    flushLookahead();
    pendingFlush_ = motionQueuing_->flushAllSteps();
}

Task<void> ToolHead::flushStepGenerationTask()
{
    flushLookahead();
    co_await motionQueuing_->flushAllSteps();
}

void ToolHead::calcPrintTime()
{
    const double curtime = printer_->reactor().monotonic();
    const double estPrintTime = mcu_->estimatedPrintTime(curtime);
    const double kinTime =
        motionQueuing_->calcStepGenRestart(estPrintTime);
    const double minPrintTime =
        std::max(estPrintTime + kBufferTimeStart, kinTime);
    if (minPrintTime > printTime_) {
        printTime_ = minPrintTime;
        EventArgs evargs;
        evargs.push_back(statusDouble(curtime));
        evargs.push_back(statusDouble(estPrintTime));
        evargs.push_back(statusDouble(printTime_));
        printer_->sendEvent("toolhead:sync_print_time", evargs);
    }
}

double ToolHead::getLastMoveTime()
{
    if (!specialQueuingState_.empty()) {
        flushLookahead();
        calcPrintTime();
        if (backend_)
            backend_->setPrintTimeAnchor(printTime_);
    } else if (backend_) {
        backend_->flush();
        syncBackendMotion();
    } else {
        processLookahead();
    }
    return printTime_;
}

void ToolHead::move(const Coord& newPos, double speed)
{
    auto move = std::make_unique<motion::Move>(moveContext(), commandedPos_,
                                               newPos, speed);
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[th] move d=%.3f to=[%.2f %.2f %.2f]"
                     " speed=%.1f\n", move->moveD, newPos[0], newPos[1],
                     newPos[2], speed);
    if (move->moveD == 0.)
        return;
    if (move->isKinematicMove)
        kin_->checkMove(*move);
    for (size_t e = 0; e < extraAxes_.size(); ++e) {
        if (e + 3 < move->axesD.size() && move->axesD[e + 3] != 0.)
            extraAxes_[e]->checkMove(*move, e + 3);
    }
    commandedPos_ = move->endPos;
    if (backend_) {
        // Mirror processLookahead's special-state transition BEFORE the
        // executor may emit a window (move() flushes eagerly once the
        // buffered estimate exceeds bufferTimeHigh). calcPrintTime
        // resyncs print_time ahead of the step-generation frontier
        // (calcStepGenRestart), so windows scheduled after idle / a
        // homing wipe start at-or-ahead of sk.lastFlushTime — otherwise
        // the step sources resume mid-window, skip the window head and
        // hit a position discontinuity (stepcompress invalid sequence).
        if (!specialQueuingState_.empty()) {
            specialQueuingState_.clear();
            needCheckPause_ = -1.;
            calcPrintTime();
            backend_->setPrintTimeAnchor(printTime_);
        }
        // Path feed = post-checkMove effective speed (kinematics and
        // extruder clamps already folded into maxCruiseV2).
        const double feedMmPerMin =
            60. * std::sqrt(std::max(0., move->maxCruiseV2));
        backend_->move(move->endPos, feedMmPerMin);
        // processMove (which maintains lastPosition_ upstream) is
        // bypassed on this path — keep the extruder's E tracking live.
        if (auto* pe = dynamic_cast<PrinterExtruder*>(getExtruder()))
            pe->setLastPosition(
                move->endPos.size() > 3 ? move->endPos[3]
                                       : commandedPos_[3]);
        syncBackendMotion();
    } else if (lookahead_->addMove(std::move(move))) {
        processLookahead(true);
    }
    if (printTime_ > needCheckPause_)
        checkPause();
}

void ToolHead::moveArc(const Coord& newPos, const Coord& center,
                       motion::MotionArcPlane plane, bool clockwise,
                       double speed)
{
    if (!backend_ || !backend_->supportsNativeArcs())
        throw CommandError("Active motion backend does not support native arcs");

    int alphaAxis = 0, betaAxis = 1, helicalAxis = 2;
    switch (plane) {
    case motion::MotionArcPlane::XY:
        alphaAxis = 0; betaAxis = 1; helicalAxis = 2; break;
    case motion::MotionArcPlane::XZ:
        alphaAxis = 0; betaAxis = 2; helicalAxis = 1; break;
    case motion::MotionArcPlane::YZ:
        alphaAxis = 1; betaAxis = 2; helicalAxis = 0; break;
    }

    const Coord startPos = commandedPos_;
    const double sa = startPos.at(alphaAxis) - center.at(alphaAxis);
    const double sb = startPos.at(betaAxis) - center.at(betaAxis);
    const double ea = newPos.at(alphaAxis) - center.at(alphaAxis);
    const double eb = newPos.at(betaAxis) - center.at(betaAxis);
    const double radius = std::hypot(sa, sb);
    if (radius <= 1e-12)
        throw CommandError("G2/G3 arc has zero radius");
    const double endRadius = std::hypot(ea, eb);
    if (std::abs(endRadius - radius) > 1e-6)
        throw CommandError("G2/G3 arc endpoint is inconsistent with IJ center");

    constexpr double kTwoPi = 2. * 3.14159265358979323846;
    double sweep = std::atan2(sa * eb - sb * ea,
                              sa * ea + sb * eb);
    if (sweep < 0.)
        sweep += kTwoPi;
    if (clockwise)
        sweep -= kTwoPi;
    if (sweep == 0. && !clockwise &&
        startPos[alphaAxis] == newPos[alphaAxis] &&
        startPos[betaAxis] == newPos[betaAxis])
        sweep = kTwoPi;
    if (std::abs(sweep) <= 1e-12)
        throw CommandError("G2/G3 arc has zero angular travel");

    const double linearTravel =
        newPos.at(helicalAxis) - startPos.at(helicalAxis);
    const double flatMm = radius * sweep;
    const double mmOfTravel = linearTravel != 0.
        ? std::hypot(flatMm, linearTravel) : std::fabs(flatMm);

    // Validate dense invisible chord proxies. This preserves the upstream
    // segmented command's endstop/kinematics/extrusion checks without
    // exposing those chords to the motion backend. The geometric motion
    // itself remains the continuous circular arc.
    const int validationSegments = static_cast<int>(std::clamp(
        std::ceil(mmOfTravel / 0.5), 8., 128.));
    Coord prev = startPos;
    double maxCruiseV2 = std::numeric_limits<double>::infinity();
    for (int i = 1; i <= validationSegments; ++i) {
        const double frac = static_cast<double>(i) / validationSegments;
        const double theta = frac * sweep;
        const double ca = sa * std::cos(theta) - sb * std::sin(theta);
        const double cb = sa * std::sin(theta) + sb * std::cos(theta);
        Coord cur = startPos;
        cur[alphaAxis] = center[alphaAxis] + ca;
        cur[betaAxis] = center[betaAxis] + cb;
        cur[helicalAxis] = startPos[helicalAxis] + frac * linearTravel;
        // Distribute extrusion across the chord segments for EVERY
        // occupied extra slot, not just axis 3 — synchronized
        // multi-extrusion (#71) deposits into slots 4+, and leaving
        // them at startPos would dump their entire extrusion onto the
        // final segment's tiny chord, falsely tripping the
        // max_extrude_cross_section check.
        const size_t extraCount =
            std::min(cur.size(), newPos.size());
        for (size_t ax = 3; ax < extraCount; ++ax)
            cur[ax] = startPos[ax] + frac * (newPos[ax] - startPos[ax]);
        if (i == validationSegments)
            cur = newPos;

        motion::Move proxy(moveContext(), prev, cur, speed);
        if (proxy.moveD != 0.) {
            if (proxy.isKinematicMove)
                kin_->checkMove(proxy);
            for (size_t e = 0; e < extraAxes_.size(); ++e) {
                if (e + 3 < proxy.axesD.size() && proxy.axesD[e + 3] != 0.)
                    extraAxes_[e]->checkMove(proxy, e + 3);
            }
            maxCruiseV2 = std::min(maxCruiseV2, proxy.maxCruiseV2);
        }
        prev = cur;
    }
    if (!std::isfinite(maxCruiseV2))
        maxCruiseV2 = speed * speed;

    commandedPos_ = newPos;
    if (!specialQueuingState_.empty()) {
        // Same NeedPrime transition as move(): re-anchor before the
        // backend may emit a window from inside moveArc().
        specialQueuingState_.clear();
        needCheckPause_ = -1.;
        calcPrintTime();
        backend_->setPrintTimeAnchor(printTime_);
    }
    const double feedMmPerMin =
        60. * std::sqrt(std::max(0., maxCruiseV2));
    backend_->moveArc(newPos, center, plane, clockwise, feedMmPerMin);
    if (auto* pe = dynamic_cast<PrinterExtruder*>(getExtruder()))
        pe->setLastPosition(newPos.size() > 3 ? newPos[3]
                                              : commandedPos_[3]);
    syncBackendMotion();
    if (printTime_ > needCheckPause_)
        checkPause();
}

void ToolHead::moveNurbs(const motion::MotionNurbsCurveData& curve,
                         double speed)
{
    if (!backend_ || !backend_->supportsNativeNurbs())
        throw CommandError(
            "Active motion backend does not support native NURBS geometry");
    if (curve.controlPoints.size() < 2 || curve.degree == 0)
        throw CommandError("Invalid native NURBS move geometry");

    std::vector<tether::motion::RVec> cps;
    cps.reserve(curve.controlPoints.size());
    for (const auto& cp4 : curve.controlPoints) {
        tether::motion::RVec cp = tether::motion::RVec::zero(4);
        for (size_t i = 0; i < 4; ++i)
            cp[i] = cp4[i];
        cps.push_back(cp);
    }
    std::vector<double> weights = curve.weights;
    if (weights.empty())
        weights.assign(curve.controlPoints.size(), 1.);
    tether::motion::NurbsCurve measure(
        cps, weights, curve.knots, static_cast<int>(curve.degree));

    Coord endPos(commandedPos_.size(), 0.);
    if (endPos.size() < 4)
        endPos.resize(4, 0.);
    for (size_t i = 0; i < 4; ++i)
        endPos[i] = curve.controlPoints.back()[i];

    // Validate dense invisible proxies, mirroring moveArc(). The queued
    // geometry remains the continuous NURBS curve itself; the proxies only
    // preserve the upstream checkMove contract along nonlinear transformed
    // paths whose excursions need not lie on the endpoint chord.
    const double lengthMm = measure.length();
    const int validationSegments = static_cast<int>(std::clamp(
        std::ceil(lengthMm / 0.5), 8., 256.));
    Coord prev = commandedPos_;
    double maxCruiseV2 = std::numeric_limits<double>::infinity();
    for (int i = 1; i <= validationSegments; ++i) {
        const double frac = static_cast<double>(i) / validationSegments;
        // Sample uniformly in distance rather than NURBS parameter. The
        // transformed-arc parameter is angular progress, whose spatial
        // speed is intentionally nonuniform under mesh modulation.
        const auto pos = measure.evaluate(
            measure.invertLength(frac * lengthMm));
        Coord cur = commandedPos_;
        if (cur.size() < 4)
            cur.resize(4, 0.);
        for (size_t axis = 0; axis < 4; ++axis)
            cur[axis] = pos[axis];
        if (i == validationSegments)
            cur = endPos;

        motion::Move proxy(moveContext(), prev, cur, speed);
        if (proxy.moveD != 0.) {
            if (proxy.isKinematicMove)
                kin_->checkMove(proxy);
            for (size_t e = 0; e < extraAxes_.size(); ++e) {
                if (e + 3 < proxy.axesD.size() && proxy.axesD[e + 3] != 0.)
                    extraAxes_[e]->checkMove(proxy, e + 3);
            }
            maxCruiseV2 = std::min(maxCruiseV2, proxy.maxCruiseV2);
        }
        prev = cur;
    }
    if (!std::isfinite(maxCruiseV2))
        maxCruiseV2 = speed * speed;

    commandedPos_ = endPos;
    if (!specialQueuingState_.empty()) {
        specialQueuingState_.clear();
        needCheckPause_ = -1.;
        calcPrintTime();
        backend_->setPrintTimeAnchor(printTime_);
    }
    const double feedMmPerMin =
        60. * std::sqrt(std::max(0., maxCruiseV2));
    backend_->moveNurbs(curve, feedMmPerMin);
    if (auto* pe = dynamic_cast<PrinterExtruder*>(getExtruder()))
        pe->setLastPosition(endPos.size() > 3 ? endPos[3]
                                              : commandedPos_[3]);
    syncBackendMotion();
    if (printTime_ > needCheckPause_)
        checkPause();
}

void ToolHead::manualMove(
    const std::vector<std::optional<double>>& coord, double speed)
{
    Coord curpos = commandedPos_;
    for (size_t i = 0; i < coord.size() && i < curpos.size(); ++i)
        if (coord[i])
            curpos[i] = *coord[i];
    move(curpos, speed);
    printer_->sendEvent("toolhead:manual_move");
}

void ToolHead::dwell(double delay)
{
    if (backend_) {
        // flushLookahead emits pending windows (and handles the
        // NeedPrime transition); dwell then advances the executor
        // timeline by the gap — same net effect as the trapq path.
        flushLookahead();
        backend_->dwell(std::max(0., delay));
        syncBackendMotion();
        checkPause();
        return;
    }
    flushLookahead();
    const double nextPrintTime =
        getLastMoveTime() + std::max(0., delay);
    advanceMoveTime(nextPrintTime);
    checkPause();
}

host::Task<void> ToolHead::waitMovesTask()
{
    flushLookahead();
    double eventtime = printer_->reactor().monotonic();
    // Upstream: while (not special_queuing_state
    //            or print_time >= estimated_print_time(eventtime)).
    // _flush_lookahead() above always leaves special_queuing_state
    // truthy ("NeedPrime"), so the loop reduces to waiting for the MCU
    // move queue to catch up with print_time.
    while (specialQueuingState_.empty() ||
           printTime_ >= mcu_->estimatedPrintTime(eventtime)) {
        if (!canPause_)
            break;
        co_await sleepUntil(printer_->reactor(), eventtime + 0.100);
        eventtime = printer_->reactor().monotonic();
    }
    co_return;
}

void ToolHead::setPosition(const Coord& newPos,
                           const std::string& homingAxes)
{
    flushStepGeneration();
    // Upstream flush_all_steps is synchronous: moves flushed by
    // _flush_lookahead are stepped before trapq.set_position moves
    // them to history.  flushStepGeneration's coroutine suspends in
    // awaitFlushTime, so generate steps now — otherwise the just-
    // flushed moves (e.g. the G28 retract) land in trapq history
    // unstepped and itersolve_generate_steps never sees them again.
    motionQueuing_->flushAllStepsSync();
    if (backend_) {
        backend_->setPosition(newPos);
        backend_->setPrintTimeAnchor(printTime_);
    } else if (newPos.size() >= 3) {
        trapq_->setPosition(printTime_, newPos[0], newPos[1], newPos[2]);
    }
    if (commandedPos_.size() >= 3 && newPos.size() >= 3)
        for (int i = 0; i < 3; ++i)
            commandedPos_[i] = newPos[i];
    kin_->setPosition(newPos, homingAxes);
    printer_->sendEvent("toolhead:set_position");
}

void ToolHead::limitNextJunctionSpeed(double speed)
{
    auto* lastMove = lookahead_->getLast();
    if (lastMove)
        lastMove->limitNextJunctionSpeed(speed);
}

void ToolHead::registerLookaheadCallback(
    std::function<void(double)> callback)
{
    if (backend_) {
        if (auto* tetherBackend =
                dynamic_cast<motion::TetherMotionBackend*>(backend_.get())) {
            tetherBackend->registerMoveCallback(std::move(callback));
            return;
        }
        backend_->flush();
        syncBackendMotion();
        callback(printTime_);
        return;
    }
    auto* lastMove = lookahead_->getLast();
    if (!lastMove) {
        callback(getLastMoveTime());
        return;
    }
    lastMove->timingCallbacks.push_back(std::move(callback));
}

// -- Pause / priming (upstream _check_pause family) -----------------------------

void ToolHead::checkPause()
{
    Reactor& reactor = printer_->reactor();
    if (!specialQueuingState_.empty())
        checkPrimingState(reactor.monotonic());
    if (checkPauseActive_)
        return;
    checkPauseActive_ = true;
    checkPauseTask_ = checkPauseTask();
}

host::Task<void> ToolHead::checkPauseTask()
{
    // Clears checkPauseActive_ on every exit path, including exceptions.
    struct ActiveGuard {
        ToolHead* th;
        ~ActiveGuard() { th->checkPauseActive_ = false; }
    } guard{this};

    Reactor& reactor = printer_->reactor();
    double eventtime = reactor.monotonic();
    bool didPause = false;
    while (true) {
        const double estPrintTime = mcu_->estimatedPrintTime(eventtime);
        double pauseTime =
            printTime_ - estPrintTime - kBufferTimeHigh;
        if (pauseTime <= 0.)
            break;
        if (!canPause_) {
            needCheckPause_ = Reactor::NEVER;
            co_return;
        }
        pauseTime = std::max(0.005, std::min(1., pauseTime));
        co_await sleepUntil(reactor, eventtime + pauseTime);
        eventtime = reactor.monotonic();
        didPause = true;
    }
    if (specialQueuingState_.empty()) {
        // In main state - defer pause checking
        needCheckPause_ = printTime_;
        if (!didPause) {
            // May be falling behind - yield to avoid starving other tasks
            co_await yieldOnce();
        }
    }
    co_return;
}

host::Task<void> ToolHead::yieldOnce()
{
    Completion<void> done(printer_->reactor());
    // Capture done by value: the callback may fire after this
    // coroutine's frame (and its `done` local) is gone.
    printer_->reactor().registerCallback(
        [done](double) { done.complete(); });
    co_await done;
}

void ToolHead::checkPrimingState(double eventtime)
{
    if (lookaheadEmpty()) {
        // In "NeedPrime" state and can remain there
        return;
    }
    const double estPrintTime = mcu_->estimatedPrintTime(eventtime);
    if (checkStallTime_ != 0.) {
        // Was in "NeedPrime" state and got there from idle input
        if (estPrintTime < checkStallTime_)
            ++printStall_;
        checkStallTime_ = 0.;
    }
    // Transition from "NeedPrime"/"Priming" state to "Priming" state
    specialQueuingState_ = "Priming";
    needCheckPause_ = -1.;
    if (!primingTimer_) {
        primingTimer_ = printer_->reactor().registerTimer(
            [this](double t) { return primingHandler(t); });
    }
    const double willPauseTime =
        printTime_ - estPrintTime - kBufferTimeHigh;
    const double wtime =
        eventtime + std::max(0., willPauseTime) + kPrimingCmdTime;
    printer_->reactor().updateTimer(primingTimer_, wtime);
}

double ToolHead::primingHandler(double /*eventtime*/)
{
    // Upstream unregisters the timer and clears priming_timer.
    if (primingTimer_) {
        auto handle = primingTimer_;
        printer_->reactor().unregisterTimer(handle);
        primingTimer_.reset();
    }
    if (specialQueuingState_ == "Priming") {
        try {
            flushLookahead(true);
        } catch (...) {
            printer_->log("Exception in priming_handler");
            printer_->invokeShutdown("Exception in priming_handler");
        }
    }
    return Reactor::NEVER;
}

// -- Extra axes -------------------------------------------------------------------

void ToolHead::buildExtraAxesStatus()
{
    extraAxesStatus_ = StatusMap{};
    for (size_t i = 0; i < extraAxes_.size(); ++i) {
        const std::string ename = extraAxes_[i]->getName();
        if (!ename.empty())
            extraAxesStatus_.items[ename] = statusInt(i + 3);
    }
}

void ToolHead::setExtruder(ExtraAxisHandler* extruder, double extrudePos)
{
    // Multi-extrusion stable-slot model (#71): extruders occupy
    // permanent registration-order slots; activation merely selects
    // which slot receives commanded E motion. No position rebasing
    // anywhere — each slot tracks its extruder's filament position
    // continuously and independently.
    // Slot assignment is by DECLARED extruder number, never by
    // registration order (#71): extruder <n> owns extra-axis index <n>
    // regardless of construction sequence, so fixtures and configs
    // converge on the same layout.
    size_t index = SIZE_MAX;
    for (size_t i = 0; i < extraAxes_.size(); ++i)
        if (extraAxes_[i] == extruder) {
            index = i;
            break;
        }
    if (index == SIZE_MAX) {
        auto* peReg = dynamic_cast<PrinterExtruder*>(extruder);
        const size_t declared =
            peReg ? static_cast<size_t>(std::max(0, peReg->extruderIndex()))
                  : 0;
        while (extraAxes_.size() <= declared)
            extraAxes_.push_back(dummyExtruder_.get());
        // The upstream DummyExtruder placeholder at index 0 is simply
        // overwritten by the first real extruder.
        extraAxes_[declared] = extruder;
        index = declared;
        commandedPos_.resize(3 + extraAxes_.size(), 0.);
        // First registration initializes the slot's machine coordinate
        // to the extruder's current filament position — upstream's
        // extrude_pos meaning. Continuous slot tracking is authoritative
        // thereafter, so activation never writes this again.
        commandedPos_[3 + index] = extrudePos;
    }
    activeExtruderIndex_ = index;

    if (backend_) {
        auto* pe = dynamic_cast<PrinterExtruder*>(extruder);
        if (!pe || !pe->extruderStepper() || !pe->extruderStepper()->stepper())
            throw ConfigError(
                "motion_executor=tether requires an [extruder] with a "
                "stepper");
        auto* tb = dynamic_cast<motion::TetherMotionBackend*>(
            backend_.get());
        if (tb) {
            tb->bindExtruderStepper(pe->extruderStepper()->stepper(),
                                    index, extrudePos);
            tb->activateExtruderStepper(pe->extruderStepper()->stepper(),
                                        extrudePos);
            tb->setBaseLimits(
                makeExecutorLimits(maxVelocity_, maxAccel_,
                                   maxZVelocity_, maxZAccel_,
                                   allExtruderLimits(extraAxes_,
                                                     maxVelocity_,
                                                     maxAccel_),
                                   maxJerk_, maxZJerk_,
                                   maxSnap_));
        }
    }
    buildExtraAxesStatus();
}

void ToolHead::addExtraAxis(ExtraAxisHandler* ea, double axisPos)
{
    // Multi-extrusion (#71): the tether backend supports arbitrary
    // extruder extra axes — each owns a permanent axis slot. Only
    // genuinely unknown non-extruder axes remain unsupported.
    const bool isExtruder = dynamic_cast<PrinterExtruder*>(ea) != nullptr;
    if (backend_ && !isExtruder)
        throw ConfigError(
            "motion_executor=tether supports only extruder extra axes");
    flushLookahead();
    // Declared-number slot assignment (#71), identical to setExtruder.
    size_t index = SIZE_MAX;
    for (size_t i = 0; i < extraAxes_.size(); ++i)
        if (extraAxes_[i] == ea) {
            index = i;
            break;
        }
    if (index == SIZE_MAX) {
        auto* peReg = dynamic_cast<PrinterExtruder*>(ea);
        const size_t declared =
            peReg ? static_cast<size_t>(std::max(0, peReg->extruderIndex()))
                  : extraAxes_.size();
        while (extraAxes_.size() <= declared)
            extraAxes_.push_back(dummyExtruder_.get());
        extraAxes_[declared] = ea;
        index = declared;
        while (commandedPos_.size() < 3 + extraAxes_.size())
            commandedPos_.push_back(0.);
        if (3 + index < commandedPos_.size())
            commandedPos_[3 + index] = axisPos;
    }
    if (backend_ && isExtruder) {
        auto* pe = static_cast<PrinterExtruder*>(ea);
        auto* tb = dynamic_cast<motion::TetherMotionBackend*>(
            backend_.get());
        if (tb && pe->extruderStepper() && pe->extruderStepper()->stepper()) {
            tb->bindExtruderStepper(pe->extruderStepper()->stepper(),
                                    index, axisPos);
            tb->setBaseLimits(
                makeExecutorLimits(maxVelocity_, maxAccel_,
                                   maxZVelocity_, maxZAccel_,
                                   allExtruderLimits(extraAxes_,
                                                     maxVelocity_,
                                                     maxAccel_),
                                   maxJerk_, maxZJerk_,
                                   maxSnap_));
        }
    }
    buildExtraAxesStatus();
    EventArgs evargs;
    printer_->sendEvent("toolhead:update_extra_axes", evargs);
}

void ToolHead::removeExtraAxis(ExtraAxisHandler* ea)
{
    flushLookahead();
    auto it = std::find(extraAxes_.begin(), extraAxes_.end(), ea);
    if (it == extraAxes_.end())
        return;
    const size_t eaIndex =
        static_cast<size_t>(std::distance(extraAxes_.begin(), it)) + 3;
    commandedPos_.erase(commandedPos_.begin() + eaIndex);
    extraAxes_.erase(it);
    buildExtraAxesStatus();
    EventArgs evargs;
    printer_->sendEvent("toolhead:update_extra_axes", evargs);
}

std::vector<ExtraAxisHandler*> ToolHead::getExtraAxes() const
{
    std::vector<ExtraAxisHandler*> res = {nullptr, nullptr, nullptr};
    res.insert(res.end(), extraAxes_.begin(), extraAxes_.end());
    return res;
}

// -- Misc -------------------------------------------------------------------------

std::pair<bool, std::string> ToolHead::stats(double eventtime)
{
    const double estPrintTime = mcu_->estimatedPrintTime(eventtime);
    const double bufferTime = printTime_ - estPrintTime;
    const bool isActive =
        bufferTime > -60. || specialQueuingState_.empty();
    return {isActive,
            std::format("print_time={:.3f} buffer_time={:.3f} "
                        "print_stall={}",
                        printTime_, std::max(bufferTime, 0.),
                        printStall_)};
}

std::tuple<double, double, bool> ToolHead::checkBusy(double eventtime)
{
    const double estPrintTime = mcu_->estimatedPrintTime(eventtime);
    return {printTime_, estPrintTime, lookaheadEmpty()};
}

// -- Homing "drip move" handling ----------------------------------------------------

std::pair<double, double> ToolHead::dripLoadTrapq(
    std::unique_ptr<motion::Move> submitMove)
{
    // Queue move into trapezoid motion queue (trapq)
    if (submitMove->moveD) {
        commandedPos_ = submitMove->endPos;
        lookahead_->addMove(std::move(submitMove));
    }
    auto moves = lookahead_->flush();
    calcPrintTime();
    double startTime = printTime_, endTime = printTime_;
    for (auto& move : moves) {
        trapq_->append(endTime, move->accelT, move->cruiseT,
                       move->decelT, move->startPos[0], move->startPos[1],
                       move->startPos[2], move->axesR[0], move->axesR[1],
                       move->axesR[2], move->startV, move->cruiseV,
                       move->accel);
        endTime = endTime + move->accelT + move->cruiseT + move->decelT;
    }
    lookahead_->reset();
    return {startTime, endTime};
}

host::Task<void> ToolHead::dripMove(
    const Coord& newPos, double speed, motion::DripCompletion& completion)
{
    // Create and verify move is valid (upstream newpos[:3] +
    // commanded_pos[3:])
    Coord fullPos = newPos;
    if (fullPos.size() > 3)
        fullPos.resize(3);
    while (fullPos.size() < 3)
        fullPos.push_back(0.);
    for (size_t i = 3; i < commandedPos_.size(); ++i)
        fullPos.push_back(commandedPos_[i]);
    auto move = std::make_unique<motion::Move>(moveContext(),
                                               commandedPos_, fullPos,
                                               speed);
    if (move->moveD)
        kin_->checkMove(*move);
    // Make sure stepper movement doesn't start before nominal start time
    const double kinFlushDelay = motionQueuing_->getKinFlushDelay();
    dwell(kinFlushDelay);
    if (backend_) {
        // Drip path: queue into the executor, emit the window, and let
        // drip_update_time step through [start, end].  Unlike upstream
        // the window lives on the shared executor timeline — it is
        // re-anchored away by setPosition after homing completes.
        // Same NeedPrime transition as move(): upstream dripMove runs
        // processLookahead first, which resyncs print_time ahead of the
        // step-gen frontier — without it the homing window can anchor
        // behind the step generation horizon after a prior wipe.
        if (!specialQueuingState_.empty()) {
            specialQueuingState_.clear();
            needCheckPause_ = -1.;
            calcPrintTime();
            backend_->setPrintTimeAnchor(printTime_);
        }
        const double startTime = backend_->plannedPrintTime();
        if (move->moveD) {
            commandedPos_ = move->endPos;
            const double feedMmPerMin =
                60. * std::sqrt(std::max(0., move->maxCruiseV2));
            backend_->move(move->endPos, feedMmPerMin);
            backend_->flush();
        }
        const double endTime = backend_->plannedPrintTime();
        co_await motionQueuing_->dripUpdateTime(startTime, endTime,
                                                completion);
        // Upstream wipes trapq remnants after a drip move; drop plan
        // windows whose steps were never generated so the following
        // flush_step_generation cannot resurrect the aborted tail.
        backend_->wipePendingMotion();
        co_return;
    }
    // Transmit move in "drip" mode
    processLookahead();
    auto [startTime, endTime] = dripLoadTrapq(std::move(move));
    co_await motionQueuing_->dripUpdateTime(startTime, endTime, completion);
    // Move finished; cleanup any remnants on trapq
    motionQueuing_->wipeTrapq(trapq_);
    co_return;
}

StatusMap ToolHead::getStatus(double eventtime)
{
    StatusMap res;
    if (kin_)
        for (auto& [k, v] : kin_->getStatus(eventtime).items)
            res.items[k] = std::move(v);
    // Upstream updates the kinematics status with the toolhead keys.
    res.items["print_time"] = statusDouble(printTime_);
    res.items["stalls"] = statusInt(printStall_);
    res.items["estimated_print_time"] =
        statusDouble(mcu_->estimatedPrintTime(eventtime));
    res.items["extruder"] =
        statusString(extraAxes_.empty() ? "" : extraAxes_[0]->getName());
    StatusList position;
    for (double v : commandedPos_)
        position.items.push_back(statusDouble(v));
    res.items["position"] = statusArray(std::move(position));
    res.items["max_velocity"] = statusDouble(maxVelocity_);
    res.items["max_accel"] = statusDouble(maxAccel_);
    res.items["minimum_cruise_ratio"] = statusDouble(minCruiseRatio_);
    res.items["square_corner_velocity"] =
        statusDouble(squareCornerVelocity_);
    res.items["extra_axes"] =
        statusObject(cloneStatusMap(extraAxesStatus_));
    return res;
}

namespace {

/// Look up the 'toolhead' object as a ToolHead (upstream helper's
/// self.toolhead, resolved lazily so handler lifetime is safe).
ToolHead* lookupToolHead(Printer* printer)
{
    auto obj = printer->lookupObject("toolhead");
    return dynamic_cast<ToolHead*>(obj.get());
}

/// Upstream ToolHeadCommandHelper.cmd_G4 — dwell.
void cmdG4(Printer* printer, GcodeCommand& gcmd)
{
    ToolHead* th = lookupToolHead(printer);
    if (!th)
        return;
    const double delay =
        gcmd.getFloat("P", 0., 0., std::nullopt, std::nullopt,
                      std::nullopt) /
        1000.;
    th->dwell(delay);
}

/// Upstream ToolHeadCommandHelper.cmd_M400 — wait for moves to finish.
/// Upstream blocks the gcode thread inside wait_moves (reactor.pause
/// loop); master registers M400 as an async command so processCommands
/// co_awaits the same wait, stalling the command stream identically.
Task<void> cmdM400Task(Printer* printer, GcodeCommand& gcmd)
{
    (void)gcmd;
    ToolHead* th = lookupToolHead(printer);
    if (th)
        co_await th->waitMovesTask();
    co_return;
}

/// Fetch an optional float gcode parameter (present-check via params()).
std::optional<double> optFloat(GcodeCommand& gcmd, const char* name,
                               std::optional<double> minval,
                               std::optional<double> maxval,
                               std::optional<double> above,
                               std::optional<double> below)
{
    if (gcmd.params().find(name) == nullptr)
        return std::nullopt;
    return gcmd.getFloat(name, 0., minval, maxval, above, below);
}

/// Upstream ToolHeadCommandHelper.cmd_SET_VELOCITY_LIMIT.
void cmdSetVelocityLimit(Printer* printer, GcodeCommand& gcmd)
{
    const auto maxVelocity =
        optFloat(gcmd, "VELOCITY", std::nullopt, std::nullopt, 0.,
                 std::nullopt);
    const auto maxAccel =
        optFloat(gcmd, "ACCEL", std::nullopt, std::nullopt, 0.,
                 std::nullopt);
    const auto squareCornerVelocity =
        optFloat(gcmd, "SQUARE_CORNER_VELOCITY", 0., std::nullopt,
                 std::nullopt, std::nullopt);
    const auto minCruiseRatio =
        optFloat(gcmd, "MINIMUM_CRUISE_RATIO", 0., std::nullopt,
                 std::nullopt, 1.);
    ToolHead* th = lookupToolHead(printer);
    if (!th)
        return;
    auto [mv, ma, scv, mcr] = th->setMaxVelocities(
        maxVelocity, maxAccel, squareCornerVelocity, minCruiseRatio);
    const std::string msg =
        std::format("max_velocity: {:.6f}\n"
                    "max_accel: {:.6f}\n"
                    "minimum_cruise_ratio: {:.6f}\n"
                    "square_corner_velocity: {:.6f}",
                    mv, ma, mcr, scv);
    printer->setRolloverInfo("toolhead", "toolhead: " + msg);
    if (!maxVelocity && !maxAccel && !squareCornerVelocity &&
        !minCruiseRatio)
        gcmd.responder()->respondInfo(msg, false);
}

/// Upstream ToolHeadCommandHelper.cmd_M204.
void cmdM204(Printer* printer, GcodeCommand& gcmd)
{
    ToolHead* th = lookupToolHead(printer);
    if (!th)
        return;
    std::optional<double> accel =
        optFloat(gcmd, "S", std::nullopt, std::nullopt, 0., std::nullopt);
    if (!accel) {
        // Use minimum of P and T for accel
        const auto p = optFloat(gcmd, "P", std::nullopt, std::nullopt,
                                0., std::nullopt);
        const auto t = optFloat(gcmd, "T", std::nullopt, std::nullopt,
                                0., std::nullopt);
        if (!p || !t) {
            gcmd.responder()->respondInfo("Invalid M204 command \"" +
                                              gcmd.commandLine() + "\"");
            return;
        }
        accel = std::min(*p, *t);
    }
    th->setMaxVelocities(std::nullopt, accel, std::nullopt, std::nullopt);
}

/// Upstream ToolHeadCommandHelper — registers the toolhead G-code
/// commands.  Lambdas capture the Printer (which owns the toolhead and
/// the gcode dispatcher), so no separate helper object is needed.
void registerToolHeadCommands(Printer* printer)
{
    auto gcode = dynamic_cast<GcodeDispatch*>(
        printer->lookupObject("gcode").get());
    if (!gcode)
        return;
    gcode->registerCommand(
        "G4", [printer](GcodeCommand& gcmd) { cmdG4(printer, gcmd); });
    gcode->registerAsyncCommand(
        "M400",
        [printer](GcodeCommand& gcmd) { return cmdM400Task(printer, gcmd); },
        false, std::nullopt);
    gcode->registerCommand(
        "SET_VELOCITY_LIMIT",
        [printer](GcodeCommand& gcmd) {
            cmdSetVelocityLimit(printer, gcmd);
        },
        false, "Set printer velocity limits");
    gcode->registerCommand(
        "M204", [printer](GcodeCommand& gcmd) { cmdM204(printer, gcmd); });
}

} // namespace

// -- Phase-1 printer object provider (upstream toolhead.add_printer_objects)
void addPrinterObjectsToolhead(
    ConfigWrapper& config, std::optional<std::string> executorOverride)
{
    Printer* printer = config.getPrinter();
    if (!printer)
        return;
    // Upstream toolhead.add_printer_objects: the root wrapper is bound
    // to the [printer] section, so ToolHead reads kinematics, velocity
    // limits, and related motion settings directly from it.
    printer->addObject("toolhead",
                       std::make_shared<ToolHead>(config,
                                                  executorOverride));
    registerToolHeadCommands(printer);
    // Upstream toolhead.add_printer_objects: kinematics.extruder
    // loads [extruder]/[extruderN] sections before the default modules.
    addPrinterObjectsExtruder(config);
    // Upstream default modules (toolhead.add_printer_objects). Modules
    // whose tickets have not landed yet are skipped via hasModule.
    // aio_executor, print_stats, pause_resume, display_status, and
    // exclude_object are NOT unconditional upstream: they are created by
    // explicit config sections or lazily by their consumers
    // (virtual_sdcard, filament sensors, display, [exclude_object]).
    static const char* kDefaultModules[] = {
        "gcode_move", "homing", "idle_timeout", "statistics",
        "manual_probe", "tuning_tower", "garbage_collection"};
    for (const char* name : kDefaultModules) {
        if (printer->moduleRegistry().hasModule(name))
            printer->loadObject(config, name);
    }
}

} // namespace tether::klipper::host
