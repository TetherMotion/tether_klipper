// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file PlannerOracle.cpp
 * @brief Headless deterministic emulation of stock Klipper's toolhead
 *        planning — original C++ implemented from observed behavior
 *        (see header and AGENTS.md for the licensing policy).
 */

#include "tether/klipper/oracle/PlannerOracle.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace tether::klipper::oracle {

namespace {

constexpr double kPi = 3.14159265358979323846;

/// Distance travelled @p t seconds into one trapezoid segment.
inline double segDist(const motion::TrapqMove& m, double t)
{
    return (m.startV + m.halfAccel * t) * t;
}

/// Iterate the real (non-sentinel) segments of a trapq. The first and
/// last list entries are always the head/tail sentinels by
/// construction, independent of their print_time bookkeeping.
template <typename F>
void forEachSegment(const motion::TrapQ& tq, F&& fn)
{
    const auto& moves = tq.moves();
    if (moves.size() < 3)
        return;
    auto it = std::next(moves.begin());
    const auto end = std::prev(moves.end());
    for (; it != end; ++it)
        fn(*it);
}

/// Find the real trapq segment covering oracle time @p t (null moves
/// filling time gaps are ordinary entries and match naturally).
/// Returns nullptr when no segment covers t.
const motion::TrapqMove* findCovering(const motion::TrapQ& tq, double t)
{
    const motion::TrapqMove* found = nullptr;
    forEachSegment(tq, [&](const motion::TrapqMove& m) {
        if (!found && t >= m.printTime && t < m.printTime + m.moveT)
            found = &m;
    });
    return found;
}

/// Evaluate an axis coordinate at time @p t over a trapq timeline.
/// @p coord extracts the axis component of a segment start position,
/// @p ratio the axis component of its direction. Outside all motion
/// the position clamps to the nearest endpoint (positions are
/// continuous, so this is the constant stationary position). With no
/// segments at all, returns @p fallback.
double evalTimeline(const motion::TrapQ& tq, double t, double fallback,
                    double (*coord)(const motion::TrapqMove&),
                    double (*ratio)(const motion::TrapqMove&))
{
    const motion::TrapqMove* first = nullptr;
    const motion::TrapqMove* last = nullptr;
    const motion::TrapqMove* covering = nullptr;
    forEachSegment(tq, [&](const motion::TrapqMove& m) {
        if (!first)
            first = &m;
        last = &m;
        if (!covering && t >= m.printTime && t < m.printTime + m.moveT)
            covering = &m;
    });
    if (!first)
        return fallback;
    const motion::TrapqMove* m = covering;
    double mt = 0.;
    if (m) {
        mt = t - m->printTime;
    } else if (t < first->printTime) {
        m = first;
        mt = 0.;
    } else {
        m = last;
        mt = m->moveT;
    }
    return coord(*m) + ratio(*m) * segDist(*m, mt);
}

double coordX(const motion::TrapqMove& m) { return m.startPos.x; }
double coordY(const motion::TrapqMove& m) { return m.startPos.y; }
double coordZ(const motion::TrapqMove& m) { return m.startPos.z; }
double ratioX(const motion::TrapqMove& m) { return m.axesR.x; }
double ratioY(const motion::TrapqMove& m) { return m.axesR.y; }
double ratioZ(const motion::TrapqMove& m) { return m.axesR.z; }

} // namespace

PlannerOracle::PlannerOracle(const OracleConfig& cfg)
    : cfg_(cfg)
    , eKin_(motion::extruderStepperAlloc(), motion::extruderStepperFree)
{
    ctx_.maxVelocity = cfg.maxVelocity;
    ctx_.maxAccel = cfg.maxAccel;
    setVelocityLimits(std::nullopt, std::nullopt, std::nullopt,
                      std::nullopt);

    // One extra axis (the extruder) with the instantaneous-corner-
    // velocity junction rule: ratio changes are junction-limited to
    // (icv/|diff_r|)^2; identical ratios impose no constraint (the
    // rule then answers with the move's own max cruise velocity —
    // upstream's "no opinion" value).
    // Upstream arms the lookahead accumulator to BUFFER_TIME_HIGH at
    // toolhead construction (and after every full drain) — batch
    // composition depends on it.
    lookahead_.setFlushTime(motion::kBufferTimeHigh);
    instantCornerVelocity_ = cfg.instantCornerVelocity;
    ctx_.extraJunctions.push_back(
        [this](const motion::Move& prev, const motion::Move& move,
               size_t axis) -> double {
            (void)prev;
            const double diffR = move.axesR[axis] - prev.axesR[axis];
            if (diffR != 0.) {
                const double v = instantCornerVelocity_ / std::abs(diffR);
                return v * v;
            }
            return move.maxCruiseV2;
        });

    // Extruder limit derivation: defaults scale with the *configured*
    // toolhead limits, fixed once at construction.
    const double filArea = filamentArea();
    const double defCross = 4. * cfg.nozzleDiameter * cfg.nozzleDiameter;
    const double defRatio = defCross / filArea;
    const double cross = cfg.maxExtrudeCrossSection > 0.
                             ? cfg.maxExtrudeCrossSection
                             : defCross;
    maxExtrudeRatio_ = cross / filArea;
    maxEVelocity_ = cfg.maxExtrudeOnlyVelocity > 0.
                        ? cfg.maxExtrudeOnlyVelocity
                        : cfg.maxVelocity * defRatio;
    maxEAccel_ = cfg.maxExtrudeOnlyAccel > 0.
                     ? cfg.maxExtrudeOnlyAccel
                     : cfg.maxAccel * defRatio;

    eKin_->tq = &eTrapq_;
    setPressureAdvance(cfg.pressureAdvance, cfg.pressureAdvanceSmoothTime);
}

PlannerOracle::~PlannerOracle() = default;

double PlannerOracle::filamentArea() const
{
    const double r = cfg_.filamentDiameter * .5;
    return kPi * r * r;
}

void PlannerOracle::setVelocityLimits(std::optional<double> velocity,
                                      std::optional<double> accel,
                                      std::optional<double> scv,
                                      std::optional<double> mcr)
{
    if (velocity)
        ctx_.maxVelocity = *velocity;
    if (accel)
        ctx_.maxAccel = *accel;
    if (scv)
        cfg_.squareCornerVelocity = *scv;
    if (mcr)
        cfg_.minCruiseRatio = *mcr;
    // Recomputed on any such change; affects subsequently constructed
    // moves only (already-queued moves keep their captured values).
    const double scv2 = cfg_.squareCornerVelocity * cfg_.squareCornerVelocity;
    ctx_.junctionDeviation = scv2 * (std::sqrt(2.) - 1.) / ctx_.maxAccel;
    ctx_.mcrPseudoAccel = ctx_.maxAccel * (1. - cfg_.minCruiseRatio);
}

void PlannerOracle::setPressureAdvance(double advance, double smoothTime)
{
    // Upstream treats the smoothing time as zero whenever PA is
    // disabled, for both the old and the new state.
    const double oldSt = paValue_ != 0. ? paSmoothTime_ : 0.;
    const double newSt = advance != 0. ? smoothTime : 0.;
    if (newSt != oldSt) {
        // Smooth-time change: full kinematic flush (junction separation
        // — the following move starts from zero velocity).
        flush();
        motion::extruderSetPressureAdvance(eKin_.get(), printTime_,
                                           advance, newSt);
    } else if (movesConstructed_ > movesResolved_) {
        // Pure value change with queued moves: deferred application at
        // the end print_time of the last currently queued move.
        pendingPa_.push_back({movesConstructed_, advance, newSt});
    } else {
        motion::extruderSetPressureAdvance(eKin_.get(), printTime_,
                                           advance, newSt);
    }
    paValue_ = advance;
    paSmoothTime_ = smoothTime;
}

void PlannerOracle::applyExtruderCheck(motion::Move& move)
{
    // Extrude-only moves (no X and no Y displacement — including
    // Z-only+E moves) and retraction moves (negative extrusion ratio)
    // are velocity/accel limited; excessive positive extrusion ratios
    // are rejected.
    const double axisR = move.axesR[3];
    const double axisD = move.axesD[3];
    const bool noXY = (move.axesD[0] == 0. && move.axesD[1] == 0.);
    if (noXY || axisR < 0.) {
        if (std::abs(axisD) > cfg_.maxExtrudeOnlyDistance) {
            throw std::runtime_error(
                "Extrude only move too long (" + std::to_string(axisD) +
                "mm vs " + std::to_string(cfg_.maxExtrudeOnlyDistance) +
                "mm)");
        }
        const double invR = 1. / std::abs(axisR);
        move.limitSpeed(maxEVelocity_ * invR, maxEAccel_ * invR);
    } else if (axisR > maxExtrudeRatio_) {
        if (axisD <= cfg_.nozzleDiameter * maxExtrudeRatio_)
            return; // tiny extrusion amounts are permitted
        throw std::runtime_error(
            "Move exceeds maximum extrusion cross section (ratio " +
            std::to_string(axisR) + " vs " +
            std::to_string(maxExtrudeRatio_) + ")");
    }
}

void PlannerOracle::addMove(const std::array<double, 4>& endPos,
                            double speedMmPerS)
{
    const std::vector<double> startV(commandedPos_.begin(),
                                     commandedPos_.end());
    const std::vector<double> endV(endPos.begin(), endPos.end());
    auto move = std::make_unique<motion::Move>(ctx_, startV, endV,
                                               speedMmPerS);
    if (!move->moveD)
        return; // zero-length moves are dropped upstream
    // Cartesian kinematics: moves with Z displacement are limited by
    // the z axis limits scaled with the z ratio (upstream check_move).
    if (move->axesD.size() > 2 && move->axesD[2] != 0.) {
        const double zRatio = move->moveD / std::abs(move->axesD[2]);
        move->limitSpeed(cfg_.maxZVelocity * zRatio,
                         cfg_.maxZAccel * zRatio);
    }
    if (move->axesD.size() > 3 && move->axesD[3] != 0.)
        applyExtruderCheck(*move);
    // endPos may have been snapped for extrude-only moves (XYZ pinned
    // to the start position) — mirror that in the logical position.
    for (size_t i = 0; i < 4 && i < move->endPos.size(); ++i)
        commandedPos_[i] = move->endPos[i];
    const bool wantFlush = lookahead_.addMove(std::move(move));
    ++movesConstructed_;
    if (wantFlush)
        processLookahead(true);
}

void PlannerOracle::processLookahead(bool lazy)
{
    auto moves = lookahead_.flush(lazy);
    if (!lazy)
        lookahead_.setFlushTime(motion::kBufferTimeHigh);
    for (auto& mv : moves) {
        ResolvedMove rm;
        rm.printTime = printTime_;
        rm.accelT = mv->accelT;
        rm.cruiseT = mv->cruiseT;
        rm.decelT = mv->decelT;
        rm.startV = mv->startV;
        rm.cruiseV = mv->cruiseV;
        rm.endV = mv->endV;
        rm.accel = mv->accel;
        rm.isKinematicMove = mv->isKinematicMove;
        rm.startPos = mv->startPos;
        rm.endPos = mv->endPos;
        rm.axesD = mv->axesD;
        rm.axesR = mv->axesR;
        rm.moveD = mv->moveD;

        // Cartesian trapq — kinematic moves only.
        if (mv->isKinematicMove) {
            xyzTrapq_.append(printTime_, mv->accelT, mv->cruiseT,
                             mv->decelT, mv->startPos[0], mv->startPos[1],
                             mv->startPos[2], mv->axesR[0], mv->axesR[1],
                             mv->axesR[2], mv->startV, mv->cruiseV,
                             mv->accel);
        }

        // Extruder channel — only when E actually moves.
        if (mv->axesD.size() > 3 && mv->axesD[3] != 0.) {
            const double axisR = mv->axesR[3];
            rm.hasEMotion = true;
            rm.eAxisR = axisR;
            rm.eAccel = mv->accel * axisR;
            rm.eStartV = mv->startV * axisR;
            rm.eCruiseV = mv->cruiseV * axisR;
            rm.canPressureAdvance =
                axisR > 0. && (mv->axesD[0] != 0. || mv->axesD[1] != 0.);
            rm.extrudeLimited =
                (mv->axesD[0] == 0. && mv->axesD[1] == 0.) || axisR < 0.;
            eTrapq_.append(printTime_, mv->accelT, mv->cruiseT,
                           mv->decelT, mv->startPos[3], 0., 0., 1.,
                           rm.canPressureAdvance ? 1. : 0., 0.,
                           rm.eStartV, rm.eCruiseV, rm.eAccel);
        }

        printTime_ += rm.accelT + rm.cruiseT + rm.decelT;
        ++movesResolved_;
        // Deferred pressure-advance changes fire at the end time of
        // the move they were attached to (upstream timing callbacks).
        for (const auto& p : pendingPa_) {
            if (p.atMoveSeq == movesResolved_)
                motion::extruderSetPressureAdvance(eKin_.get(),
                                                   printTime_, p.advance,
                                                   p.smoothTime);
        }
        pendingPa_.erase(
            std::remove_if(pendingPa_.begin(), pendingPa_.end(),
                           [&](const PendingPaChange& p) {
                               return p.atMoveSeq <= movesResolved_;
                           }),
            pendingPa_.end());
        resolved_.push_back(std::move(rm));
    }
}

void PlannerOracle::dwell(double seconds)
{
    processLookahead(false);
    printTime_ += std::max(0., seconds);
}

void PlannerOracle::flush()
{
    processLookahead(false);
}

void PlannerOracle::setPosition(const std::array<double, 4>& pos)
{
    processLookahead(false);
    commandedPos_ = pos;
}

// -- timeline sampling ---------------------------------------------------

double PlannerOracle::axisPosition(int axis, double t) const
{
    if (axis == 3) {
        // Nominal extruder position: raw E-trapq x coordinate (the
        // trapq x axes ratio is always 1.0 — positions are filament).
        return evalTimeline(eTrapq_, t, commandedPos_[3], coordX,
                            ratioX);
    }
    double (*coord)(const motion::TrapqMove&) = coordX;
    double (*ratio)(const motion::TrapqMove&) = ratioX;
    if (axis == 1) {
        coord = coordY;
        ratio = ratioY;
    } else if (axis == 2) {
        coord = coordZ;
        ratio = ratioZ;
    }
    return evalTimeline(xyzTrapq_, t, commandedPos_[axis], coord, ratio);
}

double PlannerOracle::axisVelocity(int axis, double t) const
{
    const motion::TrapqMove* m =
        axis == 3 ? findCovering(eTrapq_, t) : findCovering(xyzTrapq_, t);
    if (!m)
        return 0.;
    const double v = m->startV + 2. * m->halfAccel * (t - m->printTime);
    const double c = axis == 3 ? 1.
                     : axis == 0 ? m->axesR.x
                     : axis == 1 ? m->axesR.y
                                 : m->axesR.z;
    return c * v;
}

double PlannerOracle::axisAccel(int axis, double t) const
{
    const motion::TrapqMove* m =
        axis == 3 ? findCovering(eTrapq_, t) : findCovering(xyzTrapq_, t);
    if (!m)
        return 0.;
    const double a = 2. * m->halfAccel;
    const double c = axis == 3 ? 1.
                     : axis == 0 ? m->axesR.x
                     : axis == 1 ? m->axesR.y
                                 : m->axesR.z;
    return c * a;
}

double PlannerOracle::extruderPhysicalPosition(double t) const
{
    const motion::TrapqMove* m = findCovering(eTrapq_, t);
    if (!m) {
        // Outside motion the physical position equals the nominal
        // constant position — smoothing only acts during motion.
        return axisPosition(3, t);
    }
    return eKin_->calcPositionCb(
        const_cast<motion::ExtruderStepperKinematics*>(eKin_.get()), *m,
        t - m->printTime);
}

double PlannerOracle::extruderPhysicalVelocity(double t) const
{
    constexpr double dt = 1e-4;
    return (extruderPhysicalPosition(t + dt) -
            extruderPhysicalPosition(t - dt)) /
           (2. * dt);
}

double PlannerOracle::extruderPhysicalAccel(double t) const
{
    constexpr double dt = 1e-4;
    return (extruderPhysicalPosition(t + dt) -
            2. * extruderPhysicalPosition(t) +
            extruderPhysicalPosition(t - dt)) /
           (dt * dt);
}

} // namespace tether::klipper::oracle
