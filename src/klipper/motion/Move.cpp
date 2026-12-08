#include "tether/klipper/motion/Move.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>

#include "tether/klipper/host/Errors.hpp"

namespace tether::klipper::motion {

namespace {

constexpr double kExtrudeOnlyMoveD = 1e-9;
constexpr double kExtrudeOnlyAccel = 99999999.9;
constexpr double kMaxJunctionV2 = 999999999.9;

std::string fmt3(double v)
{
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.3f", v);
    return buf;
}

} // namespace

Move::Move(const MoveContext& ctx, const std::vector<double>& startPos,
           const std::vector<double>& endPos, double speed)
    : startPos(startPos)
    , ctx_(ctx)
{
    this->endPos = endPos;
    accel = ctx.maxAccel;
    junctionDeviation = ctx.junctionDeviation;

    double velocity = std::min(speed, ctx.maxVelocity);
    isKinematicMove = true;
    // Upstream zip(start_pos, end_pos) truncates to the shorter input.
    const size_t n = std::min(startPos.size(), endPos.size());
    axesD.resize(n);
    for (size_t i = 0; i < n; ++i)
        axesD[i] = endPos[i] - startPos[i];

    // Upstream: move_d = sqrt(sum(axes_d[:3]**2)) — XYZ only.
    const size_t xyzCount = std::min<size_t>(axesD.size(), 3);
    double d2 = 0.;
    for (size_t i = 0; i < xyzCount; ++i)
        d2 += axesD[i] * axesD[i];
    moveD = std::sqrt(d2);

    double invMoveD;
    if (moveD < kExtrudeOnlyMoveD) {
        // Extrude only move: XYZ stays at start, extra axes come from end.
        this->endPos.clear();
        this->endPos.insert(this->endPos.end(),
                            startPos.begin(),
                            startPos.begin() +
                                std::min<size_t>(startPos.size(), 3));
        this->endPos.insert(this->endPos.end(),
                            endPos.begin() +
                                std::min<size_t>(endPos.size(), 3),
                            endPos.end());
        for (size_t i = 0; i < xyzCount; ++i)
            axesD[i] = 0.;
        moveD = 0.;
        for (size_t i = 3; i < axesD.size(); ++i)
            moveD = std::max(moveD, std::abs(axesD[i]));
        invMoveD = moveD ? 1. / moveD : 0.;
        accel = kExtrudeOnlyAccel;
        velocity = speed; // unclamped, like upstream
        isKinematicMove = false;
    } else {
        invMoveD = 1. / moveD;
    }

    axesR.resize(axesD.size());
    for (size_t i = 0; i < axesD.size(); ++i)
        axesR[i] = axesD[i] * invMoveD;

    minMoveT = moveD / velocity;

    maxStartV2 = 0.;
    maxCruiseV2 = velocity * velocity;
    deltaV2 = 2.0 * moveD * accel;
    nextJunctionV2 = kMaxJunctionV2;

    maxMcrStartV2 = 0.;
    mcrDeltaV2 = 2.0 * moveD * ctx.mcrPseudoAccel;
}

void Move::limitSpeed(double speed, double accel_)
{
    const double speed2 = speed * speed;
    if (speed2 < maxCruiseV2) {
        maxCruiseV2 = speed2;
        minMoveT = moveD / speed;
    }
    accel = std::min(accel_, accel);
    deltaV2 = 2.0 * moveD * accel;
    mcrDeltaV2 = std::min(mcrDeltaV2, deltaV2);
}

void Move::limitNextJunctionSpeed(double speed)
{
    nextJunctionV2 = std::min(nextJunctionV2, speed * speed);
}

void Move::moveError(const std::string& msg) const
{
    const auto& ep = endPos;
    const double e3 = ep.size() > 3 ? ep[3] : 0.;
    const std::string m = msg + ": " + fmt3(ep[0]) + " " + fmt3(ep[1]) +
                          " " + fmt3(ep[2]) + " [" + fmt3(e3) + "]";
    throw host::CommandError(m);
}

void Move::calcJunction(const Move& prevMove)
{
    if (!isKinematicMove || !prevMove.isKinematicMove)
        return;
    const MoveContext& ctx = ctx_;

    // Allow extra axes to calculate maximum junction
    double maxStartV2 = std::min(
        {maxCruiseV2, prevMove.maxCruiseV2, prevMove.nextJunctionV2,
         prevMove.maxStartV2 + prevMove.deltaV2});
    for (size_t i = 0; i < ctx.extraJunctions.size(); ++i)
        maxStartV2 =
            std::min(maxStartV2,
                     ctx.extraJunctions[i](prevMove, *this, i + 3));

    // Find max velocity using "approximated centripetal velocity"
    const auto& axesR = this->axesR;
    const auto& prevAxesR = prevMove.axesR;
    double dot = 0.;
    const size_t n = std::min({axesR.size(), prevAxesR.size(),
                               static_cast<size_t>(3)});
    for (size_t i = 0; i < n; ++i)
        dot += axesR[i] * prevAxesR[i];
    const double junctionCosTheta = -dot;
    const double sinThetaD2 =
        std::sqrt(std::max(0.5 * (1.0 - junctionCosTheta), 0.));
    const double cosThetaD2 =
        std::sqrt(std::max(0.5 * (1.0 + junctionCosTheta), 0.));
    const double oneMinusSinThetaD2 = 1. - sinThetaD2;
    if (oneMinusSinThetaD2 > 0. && cosThetaD2 > 0.) {
        const double rJd = sinThetaD2 / oneMinusSinThetaD2;
        const double moveJdV2 =
            rJd * junctionDeviation * accel;
        const double pmoveJdV2 =
            rJd * prevMove.junctionDeviation * prevMove.accel;
        // Approximated circle must contact moves no further than mid-move
        const double quarterTanThetaD2 =
            .25 * sinThetaD2 / cosThetaD2;
        const double moveCentripetalV2 = deltaV2 * quarterTanThetaD2;
        const double pmoveCentripetalV2 =
            prevMove.deltaV2 * quarterTanThetaD2;
        maxStartV2 = std::min(
            {maxStartV2, moveJdV2, pmoveJdV2, moveCentripetalV2,
             pmoveCentripetalV2});
    }
    // Apply limits
    this->maxStartV2 = maxStartV2;
    maxMcrStartV2 = std::min(
        maxStartV2, prevMove.maxMcrStartV2 + prevMove.mcrDeltaV2);
}

void Move::setJunction(double startV2, double cruiseV2, double endV2)
{
    // Determine accel, cruise, and decel portions of the move distance
    const double halfInvAccel = .5 / accel;
    const double accelD = (cruiseV2 - startV2) * halfInvAccel;
    const double decelD = (cruiseV2 - endV2) * halfInvAccel;
    const double cruiseD = moveD - accelD - decelD;
    // Determine move velocities
    startV = std::sqrt(startV2);
    cruiseV = std::sqrt(cruiseV2);
    endV = std::sqrt(endV2);
    // Determine time spent in each portion of move (time is the
    // distance divided by average velocity)
    accelT = accelD / ((startV + cruiseV) * 0.5);
    cruiseT = cruiseD / cruiseV;
    decelT = decelD / ((endV + cruiseV) * 0.5);
}

} // namespace tether::klipper::motion
