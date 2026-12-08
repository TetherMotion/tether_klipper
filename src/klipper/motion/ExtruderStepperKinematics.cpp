// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file ExtruderStepperKinematics.cpp
 * @brief Port of klippy/chelper/kin_extruder.c (pinned upstream
 *        ce7002bedf37e938bb483572949f3703ac6476cb).
 */

#include "tether/klipper/motion/ExtruderStepperKinematics.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

namespace tether::klipper::motion {

namespace {

/// Definitive integral of
///   position(t) = base + t * (start_v + t * half_accel)
/// (upstream extruder_integrate).
double extruderIntegrate(double base, double startV, double halfAccel,
                         double start, double end)
{
    const double halfV = .5 * startV, sixthA = (1. / 3.) * halfAccel;
    const double si = start * (base + start * (halfV + start * sixthA));
    const double ei = end * (base + end * (halfV + end * sixthA));
    return ei - si;
}

/// Definitive integral of time weighted position:
///   weighted_position(t) = t * (base + t * (start_v + t * half_accel))
/// (upstream extruder_integrate_time).
double extruderIntegrateTime(double base, double startV, double halfAccel,
                             double start, double end)
{
    const double halfB = .5 * base, thirdV = (1. / 3.) * startV;
    const double eighthA = .25 * halfAccel;
    const double si =
        start * start * (halfB + start * (thirdV + start * eighthA));
    const double ei =
        end * end * (halfB + end * (thirdV + end * eighthA));
    return ei - si;
}

/// Locate @p m inside @p sk's trapq move list (upstream receives an
/// intrusive list node pointer; Tether's TrapqMove has no back-pointer,
/// so the callback finds its position by address).  Returns
/// moves().end() for moves not present in the list (e.g. the synthetic
/// move built by itersolveCalcPositionFromCoord).
std::optional<std::list<TrapqMove>::iterator> findMoveIt(
    TrapQ* tq, const TrapqMove& m)
{
    if (!tq)
        return std::nullopt;
    auto& moves = tq->moves();
    for (auto it = moves.begin(); it != moves.end(); ++it)
        if (&*it == &m)
            return it;
    return std::nullopt;
}

/// Step one position toward the head of the (circular upstream) move
/// list: begin() sentinel wraps to the tail sentinel, matching
/// list_prev_entry on upstream's circular list.
std::list<TrapqMove>::iterator prevMoveIt(
    std::list<TrapqMove>& moves, std::list<TrapqMove>::iterator it)
{
    if (it == moves.begin())
        return std::prev(moves.end());
    return std::prev(it);
}

/// Step one position toward the tail of the move list: the tail
/// sentinel wraps to the head sentinel (upstream list_next_entry).
std::list<TrapqMove>::iterator nextMoveIt(
    std::list<TrapqMove>& moves, std::list<TrapqMove>::iterator it)
{
    auto tail = std::prev(moves.end());
    if (it == tail)
        return moves.begin();
    return std::next(it);
}

/// Definitive integral of extruder for a given move
/// (upstream pa_move_integrate).
double paMoveIntegrate(const TrapqMove& m,
                       const std::list<PaParams>& paList, double base,
                       double start, double end, double timeOffset)
{
    if (start < 0.)
        start = 0.;
    if (end > m.moveT)
        end = m.moveT;
    // Determine pressure_advance value
    // Upstream checks m->axes_r.y (the pressure-advance flag slot).
    const bool canPressureAdvance = m.axesR.y != 0.;
    double pressureAdvance = 0.;
    if (canPressureAdvance) {
        auto pa = std::prev(paList.end());
        while (pa->activePrintTime > m.printTime && pa != paList.begin())
            --pa;
        pressureAdvance = pa->pressureAdvance;
    }
    // Calculate base position and velocity with pressure advance
    base += pressureAdvance * m.startV;
    const double startV = m.startV + pressureAdvance * 2. * m.halfAccel;
    // Calculate definitive integral
    const double iext =
        extruderIntegrate(base, startV, m.halfAccel, start, end);
    const double wgtExt =
        extruderIntegrateTime(base, startV, m.halfAccel, start, end);
    return wgtExt - timeOffset * iext;
}

/// Calculate the definitive integral of the extruder over a range of
/// moves (upstream pa_range_integrate).  @p mIt locates @p m in the
/// trapq move list; when invalid (synthetic moves), only the single-move
/// window is integrated — the upstream neighbor walks cannot trigger
/// for the 1000s synthetic move anyway.
double paRangeIntegrate(ExtruderStepperKinematics& es,
                        const std::optional<std::list<TrapqMove>::iterator>&
                            mItOpt,
                        const TrapqMove& m, double moveTime)
{
    const double hst = es.halfSmoothTime;
    // Calculate integral for the current move
    double res = 0.;
    double start = moveTime - hst, end = moveTime + hst;
    const double startBase = m.startPos.x;
    res += paMoveIntegrate(m, es.paList, 0., start, moveTime, start);
    res -= paMoveIntegrate(m, es.paList, 0., moveTime, end, end);
    if (!mItOpt || !es.tq)
        return res;
    const auto mIt = *mItOpt;
    auto& moves = es.tq->moves();
    // Integrate over previous moves
    auto prev = mIt;
    while (start < 0.) {
        prev = prevMoveIt(moves, prev);
        start += prev->moveT;
        const double base = prev->startPos.x - startBase;
        res += paMoveIntegrate(*prev, es.paList, base, start, prev->moveT,
                               start);
    }
    // Integrate over future moves
    auto next = mIt;
    while (end > next->moveT) {
        end -= next->moveT;
        next = nextMoveIt(moves, next);
        const double base = next->startPos.x - startBase;
        res -= paMoveIntegrate(*next, es.paList, base, 0., end, end);
    }
    return res;
}

/// Upstream extruder_calc_position.
double extruderCalcPosition(StepperKinematics* sk, const TrapqMove& m,
                            double moveTime)
{
    auto* es = static_cast<ExtruderStepperKinematics*>(sk);
    const double hst = es->halfSmoothTime;
    if (!hst) {
        // Pressure advance not enabled
        return m.startPos.x + TrapQ::moveGetDistance(m, moveTime);
    }
    // Apply pressure advance and average over smooth_time
    const auto mIt = findMoveIt(es->tq, m);
    const double area = paRangeIntegrate(*es, mIt, m, moveTime);
    return m.startPos.x + area * es->invHalfSmoothTime2;
}

} // namespace

ExtruderStepperKinematics* extruderStepperAlloc()
{
    auto* es = new ExtruderStepperKinematics();
    es->calcPositionCb = extruderCalcPosition;
    es->activeFlags = kAfX;
    // Permanent anchor entry (upstream list_init + first pa_params).
    es->paList.push_back(PaParams{});
    return es;
}

void extruderStepperFree(StepperKinematics* sk)
{
    delete static_cast<ExtruderStepperKinematics*>(sk);
}

void extruderSetPressureAdvance(StepperKinematics* sk, double printTime,
                                double pressureAdvance, double smoothTime)
{
    auto* es = static_cast<ExtruderStepperKinematics*>(sk);
    const double hst = smoothTime * .5, oldHst = es->halfSmoothTime;
    es->halfSmoothTime = hst;
    es->genStepsPreActive = es->genStepsPostActive = hst;

    // Cleanup old pressure advance parameters
    const double cleanupTime =
        es->lastFlushTime - (oldHst > hst ? oldHst : hst);
    auto firstPa = es->paList.begin();
    while (std::next(firstPa) != es->paList.end()) {
        auto nextPa = std::next(firstPa);
        if (nextPa->activePrintTime >= cleanupTime)
            break;
        firstPa = es->paList.erase(firstPa);
        firstPa = nextPa;
    }

    if (!hst)
        return;
    es->invHalfSmoothTime2 = 1. / (hst * hst);

    if (es->paList.back().pressureAdvance == pressureAdvance) {
        // Retain old pa_params
        return;
    }
    // Add new pressure advance parameters
    es->paList.push_back(
        PaParams{pressureAdvance, printTime});
}

} // namespace tether::klipper::motion
