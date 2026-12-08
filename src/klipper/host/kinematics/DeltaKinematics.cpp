/**
 * @file DeltaKinematics.cpp
 * @brief KLIPPY-060 — klippy/kinematics/delta.py port.
 */

#include "tether/klipper/host/kinematics/DeltaKinematics.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
#include <optional>

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/kinematics/KinStepperKinematics.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/motion/Move.hpp"

namespace tether::klipper::host {
namespace {

/// Slow moves once the ratio of tower to XY movement exceeds this
/// (upstream SLOW_RATIO).
constexpr double kSlowRatio = 3.;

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

// ---------------------------------------------------------------------------
// DeltaCalibration (upstream kinematics.delta.DeltaCalibration)
// ---------------------------------------------------------------------------

DeltaCalibration::DeltaCalibration(
    double radius, const std::array<double, 3>& angles,
    const std::array<double, 3>& arms,
    const std::array<double, 3>& endstops,
    const std::array<double, 3>& stepdists)
    : radius_(radius)
    , angles_(angles)
    , arms_(arms)
    , endstops_(endstops)
    , stepdists_(stepdists)
{
    // Calculate the XY cartesian coordinates of the delta towers
    const double radius2 = radius_ * radius_;
    for (int i = 0; i < 3; ++i) {
        const double rad = angles_[i] * M_PI / 180.;
        towers_[i] = {std::cos(rad) * radius_, std::sin(rad) * radius_};
        // Absolute Z height of each tower endstop
        absEndstops_[i] =
            endstops_[i] +
            std::sqrt(arms_[i] * arms_[i] - radius2);
    }
}

std::pair<std::vector<std::string>, std::map<std::string, double>>
DeltaCalibration::coordinateDescentParams(bool isExtended) const
{
    std::vector<std::string> adjParams = {
        "radius", "angle_a", "angle_b", "endstop_a", "endstop_b",
        "endstop_c"};
    if (isExtended) {
        adjParams.push_back("arm_a");
        adjParams.push_back("arm_b");
        adjParams.push_back("arm_c");
    }
    std::map<std::string, double> params;
    params["radius"] = radius_;
    for (int i = 0; i < 3; ++i) {
        const std::string axis(1, static_cast<char>('a' + i));
        params["angle_" + axis] = angles_[i];
        params["arm_" + axis] = arms_[i];
        params["endstop_" + axis] = endstops_[i];
        params["stepdist_" + axis] = stepdists_[i];
    }
    return {adjParams, params};
}

DeltaCalibration DeltaCalibration::newCalibration(
    const std::map<std::string, double>& params) const
{
    const double radius = params.at("radius");
    std::array<double, 3> angles, arms, endstops, stepdists;
    for (int i = 0; i < 3; ++i) {
        const std::string axis(1, static_cast<char>('a' + i));
        angles[i] = params.at("angle_" + axis);
        arms[i] = params.at("arm_" + axis);
        endstops[i] = params.at("endstop_" + axis);
        stepdists[i] = params.at("stepdist_" + axis);
    }
    return DeltaCalibration(radius, angles, arms, endstops, stepdists);
}

Coord DeltaCalibration::getPositionFromStable(
    const std::array<double, 3>& stablePos) const
{
    std::array<std::array<double, 3>, 3> sphereCoords;
    std::array<double, 3> arm2;
    for (int i = 0; i < 3; ++i) {
        sphereCoords[i] = {towers_[i][0], towers_[i][1],
                           absEndstops_[i] - stablePos[i] * stepdists_[i]};
        arm2[i] = arms_[i] * arms_[i];
    }
    const auto p = kinematics::trilateration(sphereCoords, arm2);
    return Coord{p[0], p[1], p[2]};
}

std::array<double, 3> DeltaCalibration::calcStablePosition(
    const Coord& coord) const
{
    std::array<double, 3> steppos;
    for (int i = 0; i < 3; ++i) {
        const double dx = towers_[i][0] - coord[0];
        const double dy = towers_[i][1] - coord[1];
        steppos[i] = std::sqrt(arms_[i] * arms_[i] - dx * dx - dy * dy) +
                     coord[2];
    }
    std::array<double, 3> out;
    for (int i = 0; i < 3; ++i)
        out[i] = (absEndstops_[i] - steppos[i]) / stepdists_[i];
    return out;
}

void DeltaCalibration::saveState(Printer& printer) const
{
    auto* configfile = printer.configObject().get();
    if (!configfile)
        throw ConfigError("configfile object not available");
    auto& autosave = configfile->autosave();
    autosave.set("printer", "delta_radius",
                 std::format("{:.6f}", radius_));
    for (int i = 0; i < 3; ++i) {
        const std::string section =
            std::string("stepper_") + static_cast<char>('a' + i);
        autosave.set(section, "angle", std::format("{:.6f}", angles_[i]));
        autosave.set(section, "arm_length",
                     std::format("{:.6f}", arms_[i]));
        autosave.set(section, "position_endstop",
                     std::format("{:.6f}", endstops_[i]));
    }
    auto gcode = dynamic_cast<GcodeDispatch*>(
        printer.lookupObject("gcode", nullptr).get());
    if (gcode) {
        gcode->respondInfo(
            std::format(
                "stepper_a: position_endstop: {:.6f} angle: {:.6f}"
                " arm_length: {:.6f}\n"
                "stepper_b: position_endstop: {:.6f} angle: {:.6f}"
                " arm_length: {:.6f}\n"
                "stepper_c: position_endstop: {:.6f} angle: {:.6f}"
                " arm_length: {:.6f}\n"
                "delta_radius: {:.6f}",
                endstops_[0], angles_[0], arms_[0], endstops_[1],
                angles_[1], arms_[1], endstops_[2], angles_[2],
                arms_[2], radius_));
    }
}

// ---------------------------------------------------------------------------
// DeltaKinematics (upstream kinematics.delta.DeltaKinematics)
// ---------------------------------------------------------------------------

DeltaKinematics::DeltaKinematics(ToolHead& toolhead,
                                 ConfigWrapper& config)
    : toolhead_(&toolhead)
{
    // Setup tower rails
    std::vector<ConfigWrapper> stepperConfigs;
    stepperConfigs.reserve(3);
    for (int i = 0; i < 3; ++i)
        stepperConfigs.emplace_back(
            config.getSection(std::string("stepper_") +
                              static_cast<char>('a' + i)));
    auto railA = LookupMultiRail(stepperConfigs[0], false);
    const double aEndstop = railA->getHomingInfo().positionEndstop;
    auto railB = LookupMultiRail(
        stepperConfigs[1], false, aEndstop);
    auto railC = LookupMultiRail(
        stepperConfigs[2], false, aEndstop);
    ownedRails_ = {railA, railB, railC};
    for (auto& r : ownedRails_)
        rails_.push_back(r.get());

    // Setup max velocity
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

    // Read radius and arm lengths
    radius_ = config.getFloat("delta_radius", std::nullopt, std::nullopt,
                              0. /* above */);
    const double printRadius = config.getFloatOr(
        "print_radius", radius_, std::nullopt, std::nullopt, 0.).value();
    const double armLengthA = stepperConfigs[0].getFloat(
        "arm_length", std::nullopt, std::nullopt, radius_ /* above */);
    for (int i = 0; i < 3; ++i)
        armLengths_[i] = stepperConfigs[i].getFloatOr(
            "arm_length", armLengthA, std::nullopt, std::nullopt, radius_)
                             .value();
    for (int i = 0; i < 3; ++i)
        arm2_[i] = armLengths_[i] * armLengths_[i];
    for (int i = 0; i < 3; ++i)
        absEndstops_[i] =
            rails_[i]->getHomingInfo().positionEndstop +
            std::sqrt(arm2_[i] - radius_ * radius_);

    // Determine tower locations in cartesian space
    const std::array<double, 3> defaultAngles = {210., 330., 90.};
    for (int i = 0; i < 3; ++i) {
        angles_[i] = stepperConfigs[i]
                         .getFloatOr("angle", defaultAngles[i])
                         .value_or(defaultAngles[i]);
        const double rad = angles_[i] * M_PI / 180.;
        towers_[i] = {std::cos(rad) * radius_,
                      std::sin(rad) * radius_};
    }
    for (int i = 0; i < 3; ++i) {
        for (auto* s : rails_[i]->getSteppers()) {
            setupStepperSk(s,
                           kinematics::deltaStepperAlloc(
                               arm2_[i], towers_[i][0], towers_[i][1]),
                           kinematics::deltaStepperFree);
        }
    }
    for (auto* rail : rails_)
        rail->setTrapq(toolhead_->getTrapq());

    // Setup boundary checks
    needHome_ = true;
    limitXY2_ = -1.;
    {
        std::array<double, 3> spos;
        for (int i = 0; i < 3; ++i)
            spos[i] = absEndstops_[i];
        homePosition_ = actuatorToCartesian(spos);
    }
    maxZ_ = std::numeric_limits<double>::max();
    for (auto* rail : rails_)
        maxZ_ = std::min(maxZ_, rail->getHomingInfo().positionEndstop);
    minZ_ = config.getFloatOr("minimum_z_position", 0., std::nullopt,
                              maxZ_)
                .value();
    limitZ_ = std::numeric_limits<double>::max();
    for (int i = 0; i < 3; ++i)
        limitZ_ = std::min(limitZ_, absEndstops_[i] - armLengths_[i]);
    minArmLength_ = *std::min_element(armLengths_.begin(),
                                      armLengths_.end());
    minArm2_ = minArmLength_ * minArmLength_;

    // Find the point where an XY move could result in excessive
    // tower movement
    double halfMinStepDist = std::numeric_limits<double>::max();
    for (auto* rail : rails_)
        if (!rail->getSteppers().empty())
            halfMinStepDist =
                std::min(halfMinStepDist,
                         rail->getSteppers()[0]->getStepDist());
    halfMinStepDist *= .5;
    auto ratioToXY = [&](double ratio) {
        return (ratio *
                    std::sqrt(minArmLength_ * minArmLength_ /
                                  (ratio * ratio + 1.) -
                              halfMinStepDist * halfMinStepDist) +
                halfMinStepDist - radius_);
    };
    const double slowR = ratioToXY(kSlowRatio);
    const double verySlowR = ratioToXY(2. * kSlowRatio);
    slowXY2_ = slowR * slowR;
    verySlowXY2_ = verySlowR * verySlowR;
    const double maxXYr =
        std::min({printRadius, minArmLength_ - radius_,
                  ratioToXY(4. * kSlowRatio)});
    maxXY2_ = maxXYr * maxXYr;
    const double maxXY = std::sqrt(maxXY2_);
    axesMin_ = Coord{-maxXY, -maxXY, minZ_};
    axesMax_ = Coord{maxXY, maxXY, maxZ_};
    // Upstream set_position([0., 0., 0.], "")
    for (auto* rail : rails_)
        rail->setPosition(0., 0., 0.);
}

std::vector<MCUStepper*> DeltaKinematics::getSteppers() const
{
    std::vector<MCUStepper*> out;
    for (auto* rail : rails_)
        for (auto* s : rail->getSteppers())
            out.push_back(s);
    return out;
}

Coord DeltaKinematics::actuatorToCartesian(
    const std::array<double, 3>& spos) const
{
    std::array<std::array<double, 3>, 3> sphereCoords;
    for (int i = 0; i < 3; ++i)
        sphereCoords[i] = {towers_[i][0], towers_[i][1], spos[i]};
    const auto p = kinematics::trilateration(sphereCoords, arm2_);
    return Coord{p[0], p[1], p[2]};
}

Coord DeltaKinematics::calcPosition(
    const StepperPositions& stepperPositions)
{
    std::array<double, 3> spos;
    for (int i = 0; i < 3; ++i)
        spos[i] = stepperPositions.at(rails_[i]->name());
    return actuatorToCartesian(spos);
}

void DeltaKinematics::setPosition(const Coord& newPos,
                                  const std::string& homingAxes)
{
    for (auto* rail : rails_)
        rail->setPosition(newPos[0], newPos[1], newPos[2]);
    limitXY2_ = -1.;
    if (homingAxes == "xyz")
        needHome_ = false;
}

void DeltaKinematics::clearHomingState(const std::string& clearAxes)
{
    // Clearing homing state for each axis individually is not implemented
    if (!clearAxes.empty()) {
        limitXY2_ = -1.;
        needHome_ = true;
    }
}

Task<void> DeltaKinematics::home(HomingState& homingState)
{
    // All axes are homed simultaneously
    homingState.setAxes({0, 1, 2});
    std::vector<std::optional<double>> homePos(4), forcePos(4);
    for (int i = 0; i < 3; ++i)
        homePos[i] = homePosition_[i];
    forcePos = homePos;
    double maxArm2 = 0.;
    for (double a2 : arm2_)
        maxArm2 = std::max(maxArm2, a2);
    forcePos[2] = -1.5 * std::sqrt(maxArm2 - maxXY2_);
    co_await homingState.homeRails(rails_, forcePos, homePos);
    co_return;
}

void DeltaKinematics::checkMove(motion::Move& move)
{
    const double endXY2 =
        move.endPos[0] * move.endPos[0] + move.endPos[1] * move.endPos[1];
    if (endXY2 <= limitXY2_ && move.axesD[2] == 0.) {
        // Normal XY move
        return;
    }
    if (needHome_)
        move.moveError("Must home first");
    const double endZ = move.endPos[2];
    double limitXY2 = maxXY2_;
    if (endZ > limitZ_) {
        const double aboveZLimit = endZ - limitZ_;
        const double allowedRadius =
            radius_ -
            std::sqrt(minArm2_ -
                      (minArmLength_ - aboveZLimit) *
                          (minArmLength_ - aboveZLimit));
        limitXY2 = std::min(limitXY2, allowedRadius * allowedRadius);
    }
    if (endXY2 > limitXY2 || endZ > maxZ_ || endZ < minZ_) {
        // Move out of range - verify not a homing move
        const bool isHomeXY =
            move.endPos[0] == homePosition_[0] &&
            move.endPos[1] == homePosition_[1];
        if (!isHomeXY || endZ < minZ_ || endZ > homePosition_[2])
            move.moveError();
        limitXY2 = -1.;
    }
    if (move.axesD[2] != 0.) {
        const double zRatio = move.moveD / std::abs(move.axesD[2]);
        move.limitSpeed(maxZVelocity_ * zRatio, maxZAccel_ * zRatio);
        limitXY2 = -1.;
    }
    // Limit the speed/accel of this move if is is at the extreme
    // end of the build envelope
    const double startXY2 =
        move.startPos[0] * move.startPos[0] +
        move.startPos[1] * move.startPos[1];
    const double extremeXY2 = std::max(endXY2, startXY2);
    if (extremeXY2 > slowXY2_) {
        double r = 0.5;
        if (extremeXY2 > verySlowXY2_)
            r = 0.25;
        move.limitSpeed(maxVelocity_ * r, maxAccel_ * r);
        limitXY2 = -1.;
    }
    limitXY2_ = std::min(limitXY2, slowXY2_);
}

StatusMap DeltaKinematics::getStatus(double /*eventtime*/)
{
    StatusMap res;
    res.items["homed_axes"] =
        statusString(needHome_ ? "" : "xyz");
    res.items["axis_minimum"] = statusArray(coordToStatusList(axesMin_));
    res.items["axis_maximum"] = statusArray(coordToStatusList(axesMax_));
    res.items["cone_start_z"] = statusDouble(limitZ_);
    return res;
}

DeltaCalibration DeltaKinematics::getCalibration() const
{
    std::array<double, 3> endstops, stepdists;
    for (int i = 0; i < 3; ++i) {
        endstops[i] = rails_[i]->getHomingInfo().positionEndstop;
        stepdists[i] = rails_[i]->getSteppers()[0]->getStepDist();
    }
    return DeltaCalibration(radius_, angles_, armLengths_, endstops,
                            stepdists);
}

std::unique_ptr<Kinematics> loadDeltaKinematics(ToolHead& toolhead,
                                                ConfigWrapper& config)
{
    return std::make_unique<DeltaKinematics>(toolhead, config);
}

} // namespace tether::klipper::host
