/**
 * @file PolarKinematics.cpp
 * @brief KLIPPY-060 — klippy/kinematics/polar.py port.
 */

#include "tether/klipper/host/kinematics/PolarKinematics.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/kinematics/KinStepperKinematics.hpp"
#include "tether/klipper/host/PrinterStepper.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/motion/IterSolve.hpp"
#include "tether/klipper/motion/Move.hpp"

namespace tether::klipper::host {
namespace {

/// Upstream distance_to_center(p1, p2) — distance from origin to the
/// bounded segment p1->p2 in the XY plane.
double distanceToCenter(double p1x, double p1y, double p2x, double p2y)
{
    const double abX = p2x - p1x;
    const double abY = p2y - p1y;
    const double apX = -p1x;
    const double apY = -p1y;

    const double abApDot = abX * apX + abY * apY;
    const double abLength = std::sqrt(abX * abX + abY * abY);

    // Check if the projected point lies on the bounded line segment
    if (abApDot <= 0.)
        return std::sqrt(apX * apX + apY * apY);
    if (abApDot >= abLength * abLength)
        return std::sqrt(p2x * p2x + p2y * p2y);
    return std::abs(abX * apY - abY * apX) / abLength;
}

void setupStepperSk(MCUStepper* stepper,
                    motion::StepperKinematics* sk,
                    MCUStepper::SkFreeFn freeFn)
{
    auto old = stepper->setStepperKinematics(sk, freeFn);
    if (old.sk && old.freeFn)
        old.freeFn(old.sk);
}

StatusList coordToStatusList(const Coord& c)
{
    StatusList out;
    for (double v : c)
        out.items.push_back(statusDouble(v));
    return out;
}

} // namespace

PolarKinematics::PolarKinematics(ToolHead& toolhead,
                                 ConfigWrapper& config)
    : toolhead_(&toolhead)
{
    // Setup axis steppers
    auto cfgBed = config.getSection("stepper_bed");
    auto cfgArm = config.getSection("stepper_arm");
    auto cfgZ = config.getSection("stepper_z");
    stepperBed_ = PrinterStepper(cfgBed, true /* unitsInRadians */);
    auto railArm = LookupRail(cfgArm);
    auto railZ = LookupMultiRail(cfgZ);
    setupStepperSk(stepperBed_.get(),
                   kinematics::polarStepperAlloc('a'),
                   kinematics::polarStepperFree);
    for (auto* s : railArm->getSteppers()) {
        setupStepperSk(s, kinematics::polarStepperAlloc('r'),
                       kinematics::polarStepperFree);
    }
    for (auto* s : railZ->getSteppers()) {
        auto old = s->setStepperKinematics(
            motion::cartesianStepperAlloc('z'),
            motion::cartesianStepperFree);
        if (old.sk && old.freeFn)
            old.freeFn(old.sk);
    }
    ownedRails_ = {railArm, railZ};
    for (auto& r : ownedRails_)
        rails_.push_back(r.get());
    steppers_.push_back(stepperBed_.get());
    for (auto* rail : rails_)
        for (auto* s : rail->getSteppers())
            steppers_.push_back(s);
    for (auto* s : steppers_)
        s->setTrapq(toolhead_->getTrapq());

    // Setup boundary checks
    const auto [maxVelocity, maxAccel] = toolhead_->getMaxVelocity();
    maxVelocity_ = maxVelocity;
    maxAccel_ = maxAccel;
    maxZVelocity_ =
        config.getFloatOr("max_z_velocity", maxVelocity, std::nullopt,
                          maxVelocity, 0., std::nullopt, true)
            .value();
    maxZAccel_ =
        config.getFloatOr("max_z_accel", maxAccel, std::nullopt, maxAccel,
                          0., std::nullopt, true)
            .value();
    vRadMax_ = config.getFloatOr("max_angular_velocity", 0., std::nullopt,
                                 std::nullopt, 0.)
                   .value();
    limitZ_ = {1.0, -1.0};
    limitXY2_ = -1.;
    const double maxXY = rails_[0]->getRange().second;
    const auto [minZ, maxZ] = rails_[1]->getRange();
    axesMin_ = Coord{-maxXY, -maxXY, minZ};
    axesMax_ = Coord{maxXY, maxXY, maxZ};
}

std::vector<MCUStepper*> PolarKinematics::getSteppers() const
{
    return steppers_;
}

Coord PolarKinematics::calcPosition(
    const StepperPositions& stepperPositions)
{
    const double bedAngle =
        stepperPositions.at(stepperBed_->getName());
    const double armPos =
        stepperPositions.at(rails_[0]->name());
    const double zPos = stepperPositions.at(rails_[1]->name());
    return Coord{std::cos(bedAngle) * armPos,
                 std::sin(bedAngle) * armPos, zPos};
}

void PolarKinematics::setPosition(const Coord& newPos,
                                  const std::string& homingAxes)
{
    for (auto* s : steppers_)
        s->setPosition(newPos[0], newPos[1], newPos[2]);
    if (homingAxes.find('z') != std::string::npos)
        limitZ_ = rails_[1]->getRange();
    if (homingAxes.find('x') != std::string::npos &&
        homingAxes.find('y') != std::string::npos) {
        const double r = rails_[0]->getRange().second;
        limitXY2_ = r * r;
    }
}

void PolarKinematics::clearHomingState(const std::string& clearAxes)
{
    if (clearAxes.find('x') != std::string::npos ||
        clearAxes.find('y') != std::string::npos) {
        // X and Y cannot be cleared separately
        limitXY2_ = -1.;
    }
    if (clearAxes.find('z') != std::string::npos)
        limitZ_ = {1.0, -1.0};
}

Task<void> PolarKinematics::homeAxis(HomingState& homingState, int axis,
                                     GenericPrinterRail* rail)
{
    // Determine movement
    const auto [positionMin, positionMax] = rail->getRange();
    const HomingInfo hi = rail->getHomingInfo();
    std::vector<std::optional<double>> homePos(4), forcePos(4);
    homePos[axis] = hi.positionEndstop;
    if (axis == 0)
        homePos[1] = 0.;
    forcePos = homePos;
    if (hi.positiveDir)
        forcePos[axis] =
            *forcePos[axis] - (hi.positionEndstop - positionMin);
    else
        forcePos[axis] =
            *forcePos[axis] + (positionMax - hi.positionEndstop);
    // Perform homing
    co_await homingState.homeRails({rail}, forcePos, homePos);
    co_return;
}

Task<void> PolarKinematics::home(HomingState& homingState)
{
    // Always home XY together
    const auto homingAxes = homingState.getAxes();
    const bool homeXY =
        std::find(homingAxes.begin(), homingAxes.end(), 0) !=
            homingAxes.end() ||
        std::find(homingAxes.begin(), homingAxes.end(), 1) !=
            homingAxes.end();
    const bool homeZ =
        std::find(homingAxes.begin(), homingAxes.end(), 2) !=
        homingAxes.end();
    std::vector<int> updatedAxes;
    if (homeXY) {
        updatedAxes = {0, 1};
    }
    if (homeZ)
        updatedAxes.push_back(2);
    homingState.setAxes(updatedAxes);
    // Do actual homing
    if (homeXY)
        co_await homeAxis(homingState, 0, rails_[0]);
    if (homeZ)
        co_await homeAxis(homingState, 2, rails_[1]);
    co_return;
}

void PolarKinematics::checkMove(motion::Move& move)
{
    const double xy2 =
        move.endPos[0] * move.endPos[0] +
        move.endPos[1] * move.endPos[1];
    if (xy2 > limitXY2_) {
        if (limitXY2_ < 0.)
            move.moveError("Must home axis first");
        move.moveError();
    }
    if (move.axesD[2] != 0.) {
        if (move.endPos[2] < limitZ_.first ||
            move.endPos[2] > limitZ_.second) {
            if (limitZ_.first > limitZ_.second)
                move.moveError("Must home axis first");
            move.moveError();
        }
        // Move with Z - update velocity and accel for slower Z axis
        const double zRatio = move.moveD / std::abs(move.axesD[2]);
        move.limitSpeed(maxZVelocity_ * zRatio,
                        maxZAccel_ * zRatio);
    }
    // Slow down near center
    if ((move.axesD[0] != 0. || move.axesD[1] != 0.) &&
        vRadMax_ != 0.) {
        const double minDist = distanceToCenter(
            move.startPos[0], move.startPos[1], move.endPos[0],
            move.endPos[1]);
        if (minDist == 0.)
            return;
        const double vAngular =
            std::sqrt(move.maxCruiseV2) / minDist;
        if (vRadMax_ < vAngular) {
            const double scaleRadius = vRadMax_ / vAngular;
            move.limitSpeed(maxVelocity_ * scaleRadius,
                            maxAccel_ * scaleRadius);
        }
    }
}

StatusMap PolarKinematics::getStatus(double /*eventtime*/)
{
    StatusMap res;
    const std::string xyHome = limitXY2_ >= 0. ? "xy" : "";
    const std::string zHome =
        limitZ_.first <= limitZ_.second ? "z" : "";
    res.items["homed_axes"] = statusString(xyHome + zHome);
    res.items["axis_minimum"] = statusArray(coordToStatusList(axesMin_));
    res.items["axis_maximum"] = statusArray(coordToStatusList(axesMax_));
    return res;
}

std::unique_ptr<Kinematics> loadPolarKinematics(ToolHead& toolhead,
                                                ConfigWrapper& config)
{
    return std::make_unique<PolarKinematics>(toolhead, config);
}

} // namespace tether::klipper::host
