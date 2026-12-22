#include "tether/klipper/motion/IterSolve.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "tether/klipper/motion/StepCompress.hpp"
#include "tether/klipper/motion/TrapQ.hpp"

namespace tether::klipper::motion {

namespace {

constexpr double kSeekTimeReset = 0.000100;

struct TimePos {
    double time = 0., position = 0.;
};

// Check if a move is likely to cause movement on a stepper
inline bool checkActive(const StepperKinematics& sk, const TrapqMove& m)
{
    const int af = sk.activeFlags;
    return ((af & kAfX && m.axesR.x != 0.)
            || (af & kAfY && m.axesR.y != 0.)
            || (af & kAfZ && m.axesR.z != 0.));
}

// Generate step times for a portion of a move
int32_t genStepsRangePos(StepperKinematics& sk, StepCompress& sc,
                         double movePrintTime, double moveDuration,
                         double absStart, double absEnd,
                         MovePosFn posFn, const void* posCtx)
{
    const double halfStep = .5 * sk.stepDist;
    double start = absStart - movePrintTime, end = absEnd - movePrintTime;
    if (start < 0.)
        start = 0.;
    if (end > moveDuration)
        end = moveDuration;
    TimePos oldGuess{start, sk.commandedPos};
    TimePos guess = oldGuess;
    int sdir = sc.getStepDir();
    int isDirChange = 0, haveBracket = 0, checkOscillate = 0;
    double target = sk.commandedPos + (sdir ? halfStep : -halfStep);
    double lastTime = start, lowTime = start;
    double highTime = start + kSeekTimeReset;
    if (highTime > end)
        highTime = end;
    for (;;) {
        // Use the "secant method" to guess a new time from previous guesses
        const double guessDist = guess.position - target;
        const double ogDist = oldGuess.position - target;
        double nextTime =
            ((oldGuess.time * guessDist - guess.time * ogDist)
             / (guessDist - ogDist));
        if (!(nextTime > lowTime && nextTime < highTime)) { // or NaN
            // Next guess is outside bounds checks - validate it
            if (haveBracket) {
                // A poor guess - fall back to bisection
                nextTime = (lowTime + highTime) * .5;
                checkOscillate = 0;
            } else if (guess.time >= end) {
                // No more steps present in requested time range
                break;
            } else {
                // Might be a poor guess - limit to exponential search
                nextTime = highTime;
                highTime = 2. * highTime - lastTime;
                if (highTime > end)
                    highTime = end;
            }
        }
        // Calculate position at next_time guess
        oldGuess = guess;
        guess.time = nextTime;
        guess.position = posFn(posCtx, nextTime);
        const double newGuessDist = guess.position - target;
        if (std::fabs(newGuessDist) > .000000001) {
            // Guess does not look close enough - update bounds
            const double relDist = sdir ? newGuessDist : -newGuessDist;
            if (relDist > 0.) {
                // Found position past target, so step is definitely present
                if (haveBracket && oldGuess.time <= lowTime) {
                    if (checkOscillate)
                        // Force bisect next to avoid persistent oscillations
                        oldGuess = guess;
                    checkOscillate = 1;
                }
                highTime = guess.time;
                haveBracket = 1;
            } else if (relDist < -(halfStep + halfStep + .000000010)) {
                // Found direction change
                sdir = !sdir;
                target = (sdir ? target + halfStep + halfStep
                               : target - halfStep - halfStep);
                lowTime = lastTime;
                highTime = guess.time;
                isDirChange = haveBracket = 1;
                checkOscillate = 0;
            } else {
                lowTime = guess.time;
            }
            if (!haveBracket || highTime - lowTime > .000000001) {
                if (!isDirChange && relDist >= -halfStep)
                    // Avoid rollback if stepper fully reaches step position
                    sc.commit();
                // Guess is not close enough - guess again with new time
                continue;
            }
        }
        // Found next step - submit it
        const int32_t ret =
            sc.append(sdir, movePrintTime, guess.time);
        if (ret)
            return ret;
        target = sdir ? target + halfStep + halfStep
                      : target - halfStep - halfStep;
        // Reset bounds checking
        double seekTimeDelta = 1.5 * (guess.time - lastTime);
        if (seekTimeDelta < .000000001)
            seekTimeDelta = .000000001;
        if (isDirChange && seekTimeDelta > kSeekTimeReset)
            seekTimeDelta = kSeekTimeReset;
        lastTime = lowTime = guess.time;
        highTime = guess.time + seekTimeDelta;
        if (highTime > end)
            highTime = end;
        isDirChange = haveBracket = checkOscillate = 0;
    }
    sk.commandedPos = target - (sdir ? halfStep : -halfStep);
    if (sk.postCb)
        sk.postCb(&sk);
    return 0;
}

// Cartesian kinematics position callbacks (kin_cartesian.c)
double cartXPos(StepperKinematics*, const TrapqMove& m, double moveTime)
{
    return TrapQ::moveGetCoord(m, moveTime).x;
}
double cartYPos(StepperKinematics*, const TrapqMove& m, double moveTime)
{
    return TrapQ::moveGetCoord(m, moveTime).y;
}
double cartZPos(StepperKinematics*, const TrapqMove& m, double moveTime)
{
    return TrapQ::moveGetCoord(m, moveTime).z;
}

struct TrapqMovePosCtx {
    StepperKinematics* sk;
    const TrapqMove* m;
};

double trapqMovePos(const void* ctx, double moveTime)
{
    const auto* c = static_cast<const TrapqMovePosCtx*>(ctx);
    return c->sk->calcPositionCb(c->sk, *c->m, moveTime);
}

// Generate step times for a portion of a trapq move
int32_t genStepsRange(StepperKinematics& sk, StepCompress& sc,
                      const TrapqMove& m, double absStart, double absEnd)
{
    const TrapqMovePosCtx ctx{&sk, &m};
    return genStepsRangePos(sk, sc, m.printTime, m.moveT, absStart,
                            absEnd, trapqMovePos, &ctx);
}

} // namespace

int32_t itersolveGenStepsRange(StepperKinematics& sk, StepCompress& sc,
                               double movePrintTime, double moveDuration,
                               double absStart, double absEnd,
                               MovePosFn posFn, const void* posCtx)
{
    return genStepsRangePos(sk, sc, movePrintTime, moveDuration,
                            absStart, absEnd, posFn, posCtx);
}

// Generate step times for a range of moves on the trapq
int32_t itersolveGenerateSteps(StepperKinematics& sk, StepCompress& sc,
                               double flushTime)
{
    const double lastFlushTime = sk.lastFlushTime;
    sk.lastFlushTime = flushTime;
    if (!sk.tq)
        return 0;
    const bool dbg = std::getenv("HOMING_DEBUG") != nullptr;
    auto mIt = sk.tq->moves().begin();
    // Skip head sentinel and fully-expired moves.
    while (lastFlushTime >= mIt->printTime + mIt->moveT) {
        if (dbg && mIt->moveT > 0.)
            std::fprintf(stderr,
                         "[itersolve] SKIPEXPIRED pt=%.4f t=%.4f"
                         " lastFlush=%.4f flush=%.4f\n",
                         mIt->printTime, mIt->moveT, lastFlushTime,
                         flushTime);
        ++mIt;
        if (mIt == sk.tq->moves().end())
            return 0;
    }
    if (dbg) {
        for (auto it = mIt; it != sk.tq->moves().end() &&
             it->printTime < flushTime + 0.5; ++it)
            if (it->moveT > 0.)
                std::fprintf(stderr,
                             "[itersolve] move pt=%.4f t=%.4f"
                             " lastFlush=%.4f flush=%.4f\n",
                             it->printTime, it->moveT, lastFlushTime,
                             flushTime);
    }
    double forceStepsTime = sk.lastMoveTime + sk.genStepsPostActive;
    int skipCount = 0;
    const auto tailIt = std::prev(sk.tq->moves().end());
    for (;;) {
        const TrapqMove& m = *mIt;
        const double moveStart = m.printTime;
        const double moveEnd = moveStart + m.moveT;
        if (checkActive(sk, m)) {
            if (skipCount && sk.genStepsPreActive) {
                // Must generate steps leading up to stepper activity
                double absStart = moveStart - sk.genStepsPreActive;
                if (absStart < lastFlushTime)
                    absStart = lastFlushTime;
                if (absStart < forceStepsTime)
                    absStart = forceStepsTime;
                auto pmIt = std::prev(mIt);
                int sc2 = skipCount;
                const auto firstIt = sk.tq->moves().begin();
                while (--sc2 && pmIt != firstIt &&
                       pmIt->printTime > absStart)
                    pmIt = std::prev(pmIt);
                do {
                    const int32_t ret = genStepsRange(
                        sk, sc, *pmIt, absStart, flushTime);
                    if (ret)
                        return ret;
                    ++pmIt;
                } while (pmIt != mIt);
            }
            // Generate steps for this move
            int32_t ret = genStepsRange(sk, sc, m, lastFlushTime,
                                        flushTime);
            if (ret)
                return ret;
            if (moveEnd >= flushTime) {
                sk.lastMoveTime = flushTime;
                return 0;
            }
            skipCount = 0;
            sk.lastMoveTime = moveEnd;
            forceStepsTime =
                sk.lastMoveTime + sk.genStepsPostActive;
        } else {
            if (moveStart < forceStepsTime) {
                // Must generate steps just past stepper activity
                double absEnd = forceStepsTime;
                if (absEnd > flushTime)
                    absEnd = flushTime;
                const int32_t ret = genStepsRange(
                    sk, sc, m, lastFlushTime, absEnd);
                if (ret)
                    return ret;
                skipCount = 1;
            } else {
                // This move doesn't impact this stepper - skip it
                skipCount++;
            }
            if (flushTime + sk.genStepsPreActive <= moveEnd)
                return 0;
        }
        ++mIt;
        if (mIt == tailIt || mIt == sk.tq->moves().end())
            return 0;
    }
}

// Check if the given stepper is likely to be active in the given time range
double itersolveCheckActive(StepperKinematics& sk, double flushTime)
{
    if (!sk.tq)
        return 0.;
    sk.tq->checkSentinels();
    auto mIt = sk.tq->moves().begin();
    while (sk.lastFlushTime >= mIt->printTime + mIt->moveT) {
        ++mIt;
        if (mIt == sk.tq->moves().end())
            return 0.;
    }
    for (;;) {
        const TrapqMove& m = *mIt;
        if (checkActive(sk, m))
            return m.printTime;
        if (flushTime <= m.printTime + m.moveT)
            return 0.;
        ++mIt;
        if (mIt == sk.tq->moves().end())
            return 0.;
    }
}

int32_t itersolveIsActiveAxis(const StepperKinematics& sk, char axis)
{
    if (axis < 'x' || axis > 'z')
        return 0;
    return (sk.activeFlags & (kAfX << (axis - 'x'))) != 0;
}

void itersolveSetTrapq(StepperKinematics& sk, TrapQ* tq,
                       double stepDist)
{
    sk.tq = tq;
    sk.stepDist = stepDist;
}

TrapQ* itersolveGetTrapq(const StepperKinematics& sk)
{
    return sk.tq;
}

double itersolveCalcPositionFromCoord(StepperKinematics& sk, double x,
                                      double y, double z)
{
    TrapqMove m;
    m.moveT = 1000.;
    m.startPos = Coord{.x = x, .y = y, .z = z};
    return sk.calcPositionCb(&sk, m, 500.);
}

void itersolveSetPosition(StepperKinematics& sk, double x, double y,
                          double z)
{
    sk.commandedPos =
        itersolveCalcPositionFromCoord(sk, x, y, z);
}

double itersolveGetCommandedPos(const StepperKinematics& sk)
{
    return sk.commandedPos;
}

double itersolveGetGenStepsPreActive(const StepperKinematics& sk)
{
    return sk.genStepsPreActive;
}

double itersolveGetGenStepsPostActive(const StepperKinematics& sk)
{
    return sk.genStepsPostActive;
}

StepperKinematics* cartesianStepperAlloc(char axis)
{
    auto* sk = new StepperKinematics();
    if (axis == 'x') {
        sk->calcPositionCb = cartXPos;
        sk->activeFlags = kAfX;
        sk->cartProj[0] = 1.;
    } else if (axis == 'y') {
        sk->calcPositionCb = cartYPos;
        sk->activeFlags = kAfY;
        sk->cartProj[1] = 1.;
    } else if (axis == 'z') {
        sk->calcPositionCb = cartZPos;
        sk->activeFlags = kAfZ;
        sk->cartProj[2] = 1.;
    }
    return sk;
}

void cartesianStepperFree(StepperKinematics* sk)
{
    delete sk;
}

} // namespace tether::klipper::motion
