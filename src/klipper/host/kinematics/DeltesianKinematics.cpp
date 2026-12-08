/**
 * @file DeltesianKinematics.cpp
 * @brief KLIPPY-060 — klippy/kinematics/deltesian.py port.
 */

#include "tether/klipper/host/kinematics/DeltesianKinematics.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/kinematics/KinStepperKinematics.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/motion/IterSolve.hpp"
#include "tether/klipper/motion/Move.hpp"

namespace tether::klipper::host {
namespace {

/// Slow moves once the ratio of tower to XY movement exceeds this
/// (upstream SLOW_RATIO).
constexpr double kSlowRatio = 3.;
/// Minimum angle with the horizontal for the arm (upstream MIN_ANGLE).
constexpr double kMinAngle = 5.;

/// Upstream rail.setup_itersolve: allocate one kinematics object per
/// stepper on the rail, replacing (and freeing) the previous one.
template<typename AllocFn, typename FreeFn>
void setupRailSk(GenericPrinterRail* rail, AllocFn alloc, FreeFn freeFn)
{
    for (auto* s : rail->getSteppers()) {
        auto old = s->setStepperKinematics(alloc(), freeFn);
        if (old.sk && old.freeFn)
            old.freeFn(old.sk);
    }
}

StatusList coordToStatusList(const Coord& c)
{
    StatusList out;
    for (double v : c)
        out.items.push_back(statusDouble(v));
    return out;
}

} // namespace

DeltesianKinematics::DeltesianKinematics(ToolHead& toolhead,
                                         ConfigWrapper& config)
    : toolhead_(&toolhead)
{
    // Setup rails: stepper_left, stepper_right (single), stepper_y (multi)
    auto cfgLeft = config.getSection("stepper_left");
    auto cfgRight = config.getSection("stepper_right");
    auto cfgY = config.getSection("stepper_y");
    auto railLeft = LookupRail(cfgLeft, false);
    const double defPosEs = railLeft->getHomingInfo().positionEndstop;
    auto railRight = LookupRail(cfgRight, false, defPosEs);
    auto railY = LookupMultiRail(cfgY);
    ownedRails_ = {railLeft, railRight, railY};
    for (auto& r : ownedRails_)
        rails_.push_back(r.get());

    armX_[0] = cfgLeft.getFloat("arm_x_length", std::nullopt,
                                std::nullopt, 0. /* above */);
    armX_[1] = cfgRight.getFloatOr("arm_x_length", armX_[0], std::nullopt,
                                   std::nullopt, 0.).value();
    armLengths_[0] = cfgLeft.getFloat("arm_length", std::nullopt,
                                      std::nullopt, armX_[0] /* above */);
    armLengths_[1] = cfgRight.getFloatOr(
                         "arm_length", armLengths_[0], std::nullopt,
                         std::nullopt, armX_[1])
                         .value();
    for (int i = 0; i < 2; ++i)
        arm2_[i] = armLengths_[i] * armLengths_[i];
    // Pillar steppers use deltesian kinematics; the Y rail stays a
    // cartesian 'y' stepper.
    setupRailSk(rails_[0],
                [&] {
                    return kinematics::deltesianStepperAlloc(
                        arm2_[0], -armX_[0]);
                },
                kinematics::deltesianStepperFree);
    setupRailSk(rails_[1],
                [&] {
                    return kinematics::deltesianStepperAlloc(
                        arm2_[1], armX_[1]);
                },
                kinematics::deltesianStepperFree);
    setupRailSk(rails_[2],
                [] { return motion::cartesianStepperAlloc('y'); },
                motion::cartesianStepperFree);
    for (auto* rail : rails_)
        rail->setTrapq(toolhead_->getTrapq());

    // X axis limits
    const double minAngle = config.getFloatOr(
        "min_angle", kMinAngle, 0., 90.).value();
    const double cosAngle = std::cos(minAngle * M_PI / 180.);
    const double xKinMin = std::ceil(
        -std::min(armX_[0], cosAngle * armLengths_[1] - armX_[1]));
    const double xKinMax = std::floor(
        std::min(armX_[1], cosAngle * armLengths_[0] - armX_[0]));
    const double xKinRange = std::min(
        {xKinMax - xKinMin, xKinMax * 2., -xKinMin * 2.});
    const auto printWidth = config.getFloatOr(
        "print_width", std::nullopt, 0., xKinRange);
    if (printWidth.has_value())
        limits_[0] = {-*printWidth * 0.5, *printWidth * 0.5};
    else
        limits_[0] = {xKinMin, xKinMax};
    // Y axis limits
    limits_[1] = rails_[2]->getRange();
    // Z axis limits
    for (int i = 0; i < 2; ++i)
        absEndstop_[i] =
            rails_[i]->getHomingInfo().positionEndstop +
            std::sqrt(arm2_[i] - armX_[i] * armX_[i]);
    {
        std::array<double, 2> sp{absEndstop_[0], absEndstop_[1]};
        homeZ_ = actuatorToCartesian(sp)[1];
    }
    double zMax = std::numeric_limits<double>::max();
    for (double x : {limits_[0].first, limits_[0].second})
        zMax = std::min(zMax, pillarsZMax(x));
    const double zMin = config.getFloatOr("minimum_z_position", 0.,
                                          std::nullopt, zMax)
                            .value();
    limits_[2] = {zMin, zMax};

    // Limit the speed/accel if is is at the extreme values of the x axis
    const double slowRatio =
        config.getFloatOr("slow_ratio", kSlowRatio, 0.).value();
    if (slowRatio > 0.) {
        const double sr2 = slowRatio * slowRatio;
        double sMin = std::numeric_limits<double>::max();
        double vsMin = std::numeric_limits<double>::max();
        for (int i = 0; i < 2; ++i) {
            sMin = std::min(
                sMin, std::sqrt((sr2 * arm2_[i]) / (sr2 + 1.)) - armX_[i]);
            vsMin = std::min(
                vsMin,
                std::sqrt((2. * sr2 * arm2_[i]) / (2. * sr2 + 1.)) -
                    armX_[i]);
        }
        slowX2_ = sMin * sMin;
        verySlowX2_ = vsMin * vsMin;
    }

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
    axesMin_ = Coord(3);
    axesMax_ = Coord(3);
    for (int i = 0; i < 3; ++i) {
        axesMin_[i] = limits_[i].first;
        axesMax_[i] = limits_[i].second;
    }
    // Upstream set_position([0., 0., 0.], "")
    for (auto* rail : rails_)
        rail->setPosition(0., 0., 0.);
}

std::vector<MCUStepper*> DeltesianKinematics::getSteppers() const
{
    std::vector<MCUStepper*> out;
    for (auto* rail : rails_)
        for (auto* s : rail->getSteppers())
            out.push_back(s);
    return out;
}

std::array<double, 2> DeltesianKinematics::actuatorToCartesian(
    const std::array<double, 2>& sp) const
{
    const double dx = armX_[0] + armX_[1];
    const double dz = sp[1] - sp[0];
    const double pivots = std::sqrt(dx * dx + dz * dz);
    // Trilateration w/ reference frame along left to right pivots
    const double xt =
        (pivots * pivots + arm2_[0] - arm2_[1]) / (2. * pivots);
    const double zt = std::sqrt(arm2_[0] - xt * xt);
    // Rotation and translation of the reference frame
    const double x =
        xt * dx / pivots + zt * dz / pivots - armX_[0];
    const double z = xt * dz / pivots - zt * dx / pivots + sp[0];
    return {x, z};
}

double DeltesianKinematics::pillarsZMax(double x) const
{
    const double dz0 =
        std::sqrt(arm2_[0] - (armX_[0] + x) * (armX_[0] + x));
    const double dz1 =
        std::sqrt(arm2_[1] - (armX_[1] - x) * (armX_[1] - x));
    return std::min(absEndstop_[0] - dz0, absEndstop_[1] - dz1);
}

Coord DeltesianKinematics::calcPosition(
    const StepperPositions& stepperPositions)
{
    std::array<double, 3> sp;
    for (int i = 0; i < 3; ++i)
        sp[i] = stepperPositions.at(rails_[i]->name());
    const auto xz = actuatorToCartesian({sp[0], sp[1]});
    return Coord{xz[0], sp[2], xz[1]};
}

void DeltesianKinematics::setPosition(const Coord& newPos,
                                      const std::string& homingAxes)
{
    for (auto* rail : rails_)
        rail->setPosition(newPos[0], newPos[1], newPos[2]);
    for (char axisName : homingAxes) {
        const auto idx = std::string("xyz").find(axisName);
        if (idx != std::string::npos && idx < 3)
            homedAxis_[idx] = true;
    }
}

void DeltesianKinematics::clearHomingState(const std::string& clearAxes)
{
    for (int axis = 0; axis < 3; ++axis) {
        const char axisName = static_cast<char>('x' + axis);
        if (clearAxes.find(axisName) != std::string::npos)
            homedAxis_[axis] = false;
    }
}

Task<void> DeltesianKinematics::home(HomingState& homingState)
{
    const auto homingAxes = homingState.getAxes();
    const bool homeXZ =
        std::find(homingAxes.begin(), homingAxes.end(), 0) !=
            homingAxes.end() ||
        std::find(homingAxes.begin(), homingAxes.end(), 2) !=
            homingAxes.end();
    const bool homeY =
        std::find(homingAxes.begin(), homingAxes.end(), 1) !=
        homingAxes.end();
    std::vector<int> forceAxes;
    if (homeXZ && homeY)
        forceAxes = {0, 1, 2};
    else if (homeXZ)
        forceAxes = {0, 2};
    else if (homeY)
        forceAxes = {1};
    homingState.setAxes(forceAxes);

    std::vector<std::optional<double>> homePos(4);
    if (homeXZ) {
        homingState.setAxes(homeY ? std::vector<int>{0, 1, 2}
                                 : std::vector<int>{0, 2});
        homePos[0] = 0.;
        homePos[2] = homeZ_;
        auto forcePos = homePos;
        double maxDz2 = 0.;
        for (int i = 0; i < 2; ++i)
            maxDz2 = std::max(maxDz2, arm2_[i] - armX_[i] * armX_[i]);
        forcePos[2] = -1.5 * std::sqrt(maxDz2);
        co_await homingState.homeRails(
            {rails_[0], rails_[1]}, forcePos, homePos);
    }
    if (homeY) {
        const auto [positionMin, positionMax] = rails_[2]->getRange();
        const HomingInfo hi = rails_[2]->getHomingInfo();
        homePos[1] = hi.positionEndstop;
        auto forcePos = homePos;
        if (hi.positiveDir)
            forcePos[1] =
                *forcePos[1] - 1.5 * (hi.positionEndstop - positionMin);
        else
            forcePos[1] =
                *forcePos[1] + 1.5 * (positionMax - hi.positionEndstop);
        co_await homingState.homeRails({rails_[2]}, forcePos, homePos);
    }
    co_return;
}

void DeltesianKinematics::checkMove(motion::Move& move)
{
    // Upstream works on a mutable copy of the limits (the top-Z pillar
    // limit adapts per-move).
    auto limits = limits_;
    const bool homingMove =
        move.endPos[0] == 0. && move.endPos[2] == homeZ_ &&
        move.axesD[1] == 0.;
    if (!homingMove && move.endPos[2] > limits[2].second)
        // Moves at the very top - adapt limits depending on the X position
        limits[2].second = pillarsZMax(move.endPos[0]);
    for (int i = 0; i < 3; ++i) {
        if (move.axesD[i] == 0.)
            continue;
        if (!homedAxis_[i])
            move.moveError("Must home axis first");
        // Move out of range - verify not a homing move
        if (move.endPos[i] < limits[i].first ||
            move.endPos[i] > limits[i].second) {
            if (!homingMove)
                move.moveError();
        }
    }
    if (move.axesD[2] != 0.) {
        const double zRatio = move.moveD / std::abs(move.axesD[2]);
        move.limitSpeed(maxZVelocity_ * zRatio, maxZAccel_ * zRatio);
    }
    // Limit the speed/accel if is is at the extreme values of the x axis
    if (move.axesD[0] != 0. && slowX2_ && verySlowX2_) {
        const double moveX2 =
            std::max(move.startPos[0] * move.startPos[0],
                     move.endPos[0] * move.endPos[0]);
        if (moveX2 > *verySlowX2_)
            move.limitSpeed(maxVelocity_ * 0.25, maxAccel_ * 0.25);
        else if (moveX2 > *slowX2_)
            move.limitSpeed(maxVelocity_ * 0.50, maxAccel_ * 0.50);
    }
}

StatusMap DeltesianKinematics::getStatus(double /*eventtime*/)
{
    StatusMap res;
    std::string axes;
    for (int i = 0; i < 3; ++i)
        if (homedAxis_[i])
            axes += static_cast<char>('x' + i);
    res.items["homed_axes"] = statusString(axes);
    res.items["axis_minimum"] =
        statusArray(coordToStatusList(axesMin_));
    res.items["axis_maximum"] =
        statusArray(coordToStatusList(axesMax_));
    return res;
}

std::unique_ptr<Kinematics> loadDeltesianKinematics(
    ToolHead& toolhead, ConfigWrapper& config)
{
    return std::make_unique<DeltesianKinematics>(toolhead, config);
}

} // namespace tether::klipper::host
