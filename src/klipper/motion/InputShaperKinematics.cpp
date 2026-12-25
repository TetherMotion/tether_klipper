// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file InputShaperKinematics.cpp
 * @brief Port of klippy/chelper/kin_shaper.c (pinned Klipper commit
 *        ce7002bedf37e938bb483572949f3703ac6476cb).
 *
 * Deviation: upstream walks the intrusive `struct move` list node
 * directly.  Tether's TrapqMove has no back-pointer, so the move's
 * position in the trapq move list is located by address (same approach
 * as ExtruderStepperKinematics.cpp); moves not present in the list
 * (the synthetic move built by itersolveCalcPositionFromCoord) are
 * evaluated against a single-element list — upstream never walks
 * neighbors for those because move_time stays inside [0, move_t].
 */

#include "tether/klipper/motion/InputShaperKinematics.hpp"

#include <list>

namespace tether::klipper::motion {
namespace {

constexpr double kDummyT = 500.0;
constexpr int kKinFlags[3] = {kAfX, kAfY, kAfZ};

using MoveList = std::list<TrapqMove>;
using MoveIt = MoveList::iterator;

/// Step one position toward the head of the (circular upstream) move
/// list: begin() sentinel wraps to the tail sentinel.
MoveIt prevMoveIt(MoveList& moves, MoveIt it)
{
    if (it == moves.begin())
        return std::prev(moves.end());
    return std::prev(it);
}

/// Step one position toward the tail: the tail sentinel wraps to the
/// head sentinel (upstream list_next_entry on the circular list).
MoveIt nextMoveIt(MoveList& moves, MoveIt it)
{
    const auto tail = std::prev(moves.end());
    if (it == tail)
        return moves.begin();
    return std::next(it);
}

// -- Shaper initialization (upstream init_shaper / shift_pulses) -----------

void shiftPulses(ShaperPulses& sp)
{
    double ts = 0.;
    for (int i = 0; i < sp.numPulses; ++i)
        ts += sp.pulses[i].a * sp.pulses[i].t;
    for (int i = 0; i < sp.numPulses; ++i)
        sp.pulses[i].t -= ts;
    // Find the first pulse with positive time
    int i = 0;
    for (; i < sp.numPulses; ++i)
        if (sp.pulses[i].t > 0)
            break;
    sp.pInd = i;
}

int initShaper(int n, const double* a, const double* t, ShaperPulses& sp)
{
    if (n < 0 || n > ShaperPulses::kMaxPulses) {
        sp.numPulses = 0;
        return -1;
    }
    // Check that pulses go in pulse time increasing order
    for (int i = 1; i < n; ++i)
        if (t[i - 1] >= t[i])
            return -1;
    double sumA = 0.;
    for (int i = 0; i < n; ++i)
        sumA += a[i];
    const double invA = 1. / sumA;
    // Reverse pulses vs their traditional definition
    for (int i = 0; i < n; ++i) {
        sp.pulses[n - i - 1].a = a[i] * invA;
        sp.pulses[n - i - 1].t = -t[i];
    }
    sp.numPulses = n;
    shiftPulses(sp);
    return 0;
}

// -- Generic position calculation via shaper convolution --------------------

/// get_axis_position
inline double getAxisPosition(const TrapqMove& m, int axis, double moveTime)
{
    const double axisR =
        axis == 0 ? m.axesR.x : (axis == 1 ? m.axesR.y : m.axesR.z);
    const double startPos =
        axis == 0 ? m.startPos.x : (axis == 1 ? m.startPos.y : m.startPos.z);
    const double moveDist = TrapQ::moveGetDistance(m, moveTime);
    return startPos + axisR * moveDist;
}

/// calc_position — convolution of the shaper with the input signal,
/// walking the trapq move list like upstream's intrusive node pointers.
double calcPosition(MoveList& moves, MoveIt mIt, const TrapqMove& m,
                    int axis, double moveTime, const ShaperPulses& sp)
{
    (void)m;
    double res = 0.;
    const int numPulses = sp.numPulses;
    auto prev = mIt;
    double t = moveTime;
    for (int i = sp.pInd - 1; i >= 0; --i) {
        t += sp.pulses[i].t;
        while (t < 0.) {
            prev = prevMoveIt(moves, prev);
            t += prev->moveT;
        }
        res += sp.pulses[i].a * getAxisPosition(*prev, axis, t);
        t -= sp.pulses[i].t;
    }
    auto cur = mIt;
    t = moveTime;
    for (int i = sp.pInd; i < numPulses; ++i) {
        t += sp.pulses[i].t;
        while (t > cur->moveT) {
            t -= cur->moveT;
            cur = nextMoveIt(moves, cur);
        }
        res += sp.pulses[i].a * getAxisPosition(*cur, axis, t);
        t -= sp.pulses[i].t;
    }
    return res;
}

/// Resolved position of @p m within its trapq move list (or a
/// single-element fallback list for synthetic moves).
struct MoveRef {
    MoveList* moves = nullptr;
    MoveIt it;
};

/// Resolve @p m to an iterator in @p isk's trapq move list; when absent
/// (synthetic move built by itersolveCalcPositionFromCoord), evaluate
/// against a single-element local list — upstream's time bounds never
/// trigger neighbor access for those moves.
MoveRef resolveMoveIt(InputShaperKinematics& isk, const TrapqMove& m,
                      MoveList& fallback)
{
    if (isk.tq) {
        for (auto it = isk.tq->moves().begin(); it != isk.tq->moves().end();
             ++it)
            if (&*it == &m)
                return {&isk.tq->moves(), it};
    }
    fallback.clear();
    fallback.push_back(m);
    return {&fallback, fallback.begin()};
}

// -- Kinematics-related shaper code -----------------------------------------

InputShaperKinematics& asShaper(StepperKinematics* sk)
{
    return *static_cast<InputShaperKinematics*>(sk);
}

/// Optimized calc_position when only x axis is needed
double shaperXCalcPosition(StepperKinematics* sk, const TrapqMove& m,
                           double moveTime)
{
    auto& is = asShaper(sk);
    const ShaperPulses& sx = is.sp[0];
    if (!sx.numPulses)
        return is.origSk->calcPositionCb(is.origSk, m, moveTime);
    MoveList fallback;
    const MoveRef ref = resolveMoveIt(is, m, fallback);
    is.dummyMove.startPos.x =
        calcPosition(*ref.moves, ref.it, m, 0, moveTime, sx);
    return is.origSk->calcPositionCb(is.origSk, is.dummyMove, kDummyT);
}

/// Optimized calc_position when only y axis is needed
double shaperYCalcPosition(StepperKinematics* sk, const TrapqMove& m,
                           double moveTime)
{
    auto& is = asShaper(sk);
    const ShaperPulses& sy = is.sp[1];
    if (!sy.numPulses)
        return is.origSk->calcPositionCb(is.origSk, m, moveTime);
    MoveList fallback;
    const MoveRef ref = resolveMoveIt(is, m, fallback);
    is.dummyMove.startPos.y =
        calcPosition(*ref.moves, ref.it, m, 1, moveTime, sy);
    return is.origSk->calcPositionCb(is.origSk, is.dummyMove, kDummyT);
}

/// Optimized calc_position when only z axis is needed
double shaperZCalcPosition(StepperKinematics* sk, const TrapqMove& m,
                           double moveTime)
{
    auto& is = asShaper(sk);
    const ShaperPulses& sz = is.sp[2];
    if (!sz.numPulses)
        return is.origSk->calcPositionCb(is.origSk, m, moveTime);
    MoveList fallback;
    const MoveRef ref = resolveMoveIt(is, m, fallback);
    is.dummyMove.startPos.z =
        calcPosition(*ref.moves, ref.it, m, 2, moveTime, sz);
    return is.origSk->calcPositionCb(is.origSk, is.dummyMove, kDummyT);
}

/// General calc_position for all x, y, and z axes
double shaperXYZCalcPosition(StepperKinematics* sk, const TrapqMove& m,
                             double moveTime)
{
    auto& is = asShaper(sk);
    if (!is.sp[0].numPulses && !is.sp[1].numPulses && !is.sp[2].numPulses)
        return is.origSk->calcPositionCb(is.origSk, m, moveTime);
    MoveList fallback;
    const MoveRef ref = resolveMoveIt(is, m, fallback);
    MoveList& moves = *ref.moves;
    const MoveIt mIt = ref.it;
    is.dummyMove.startPos = TrapQ::moveGetCoord(m, moveTime);
    if (is.sp[0].numPulses)
        is.dummyMove.startPos.x =
            calcPosition(moves, mIt, m, 0, moveTime, is.sp[0]);
    if (is.sp[1].numPulses)
        is.dummyMove.startPos.y =
            calcPosition(moves, mIt, m, 1, moveTime, is.sp[1]);
    if (is.sp[2].numPulses)
        is.dummyMove.startPos.z =
            calcPosition(moves, mIt, m, 2, moveTime, is.sp[2]);
    return is.origSk->calcPositionCb(is.origSk, is.dummyMove, kDummyT);
}

/// A callback that forwards post_cb call to the original kinematics
void shaperCommandedPosPostFixup(StepperKinematics* sk)
{
    auto& is = asShaper(sk);
    is.origSk->commandedPos = sk->commandedPos;
    if (is.origSk->postCb)
        is.origSk->postCb(is.origSk);
    sk->commandedPos = is.origSk->commandedPos;
}

void noteGenerationTime(InputShaperKinematics& is)
{
    double preActive = 0., postActive = 0.;
    const ShaperPulses* sp[3] = {&is.sp[0], &is.sp[1], &is.sp[2]};
    for (int axis = 0; axis < 3; ++axis) {
        if (!(is.activeFlags & kKinFlags[axis]) || !sp[axis]->numPulses)
            continue;
        const double pre = sp[axis]->pulses[sp[axis]->numPulses - 1].t;
        const double post = -sp[axis]->pulses[0].t;
        if (pre > preActive)
            preActive = pre;
        if (post > postActive)
            postActive = post;
    }
    is.genStepsPreActive = preActive;
    is.genStepsPostActive = postActive;
}

} // namespace

InputShaperKinematics* inputShaperAlloc()
{
    auto* is = new InputShaperKinematics();
    is->dummyMove.moveT = 2. * kDummyT;
    return is;
}

void inputShaperFree(StepperKinematics* sk)
{
    auto* is = static_cast<InputShaperKinematics*>(sk);
    if (is->origSk && is->origFreeFn)
        is->origFreeFn(is->origSk);
    delete is;
}

int inputShaperSetSk(StepperKinematics* sk, StepperKinematics* origSk,
                     void (*origFreeFn)(StepperKinematics*))
{
    auto& is = asShaper(sk);
    const int origFlags = origSk->activeFlags;
    if (origFlags == kAfX)
        is.calcPositionCb = shaperXCalcPosition;
    else if (origFlags == kAfY)
        is.calcPositionCb = shaperYCalcPosition;
    else if (origFlags == kAfZ)
        is.calcPositionCb = shaperZCalcPosition;
    else if (origFlags & (kAfX | kAfY | kAfZ))
        is.calcPositionCb = shaperXYZCalcPosition;
    else
        return -1;
    is.activeFlags = origSk->activeFlags;
    is.origSk = origSk;
    is.origFreeFn = origFreeFn;
    is.commandedPos = origSk->commandedPos;
    is.lastFlushTime = origSk->lastFlushTime;
    is.lastMoveTime = origSk->lastMoveTime;
    if (origSk->postCb)
        is.postCb = shaperCommandedPosPostFixup;
    return 0;
}

void inputShaperUpdateSk(StepperKinematics* sk)
{
    auto& is = asShaper(sk);
    const int kinFlags = is.origSk->activeFlags & (kAfX | kAfY | kAfZ);
    if (kinFlags == kAfX)
        is.calcPositionCb = shaperXCalcPosition;
    else if (kinFlags == kAfY)
        is.calcPositionCb = shaperYCalcPosition;
    else if (kinFlags == kAfZ)
        is.calcPositionCb = shaperZCalcPosition;
    else
        is.calcPositionCb = shaperXYZCalcPosition;
    is.activeFlags = is.origSk->activeFlags;
    noteGenerationTime(is);
}

int inputShaperSetShaperParams(StepperKinematics* sk, char axis, int n,
                               const double* a, const double* t)
{
    const int axisInd = axis - 'x';
    if (axisInd < 0 || axisInd >= 3)
        return -1;
    auto& is = asShaper(sk);
    ShaperPulses& sp = is.sp[axisInd];
    int status = 0;
    // Ignore input shaper update if the axis is not active
    if (is.origSk->activeFlags & kKinFlags[axisInd]) {
        status = initShaper(n, a, t, sp);
        noteGenerationTime(is);
    }
    return status;
}

int inputShaperInitPulses(int n, const double* a, const double* t,
                          ShaperPulses& sp)
{
    return initShaper(n, a, t, sp);
}

} // namespace tether::klipper::motion
