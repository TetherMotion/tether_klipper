/**
 * @file RotaryDeltaKinematics.cpp
 * @brief KLIPPY-060 — klippy/kinematics/rotary_delta.py port.
 */

#include "tether/klipper/host/kinematics/RotaryDeltaKinematics.hpp"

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
#include "tether/klipper/motion/IterSolve.hpp"
#include "tether/klipper/motion/Move.hpp"

namespace tether::klipper::host {
namespace {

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
// RotaryDeltaCalibration (upstream kinematics.rotary_delta.RotaryDeltaCalibration)
// ---------------------------------------------------------------------------

RotaryDeltaCalibration::RotaryDeltaCalibration(
    double shoulderRadius, double shoulderHeight,
    const std::array<double, 3>& angles,
    const std::array<double, 3>& upperArms,
    const std::array<double, 3>& lowerArms,
    const std::array<double, 3>& endstops,
    const std::array<double, 3>& stepdists)
    : shoulderRadius_(shoulderRadius)
    , shoulderHeight_(shoulderHeight)
    , angles_(angles)
    , upperArms_(upperArms)
    , lowerArms_(lowerArms)
    , endstops_(endstops)
    , stepdists_(stepdists)
{
    // Calculate the absolute angle of each endstop
    for (int i = 0; i < 3; ++i) {
        sks_[i] = kinematics::rotaryDeltaStepperAlloc(
            shoulderRadius_, shoulderHeight_, angles_[i] * M_PI / 180.,
            upperArms_[i], lowerArms_[i]);
        absEndstops_[i] = motion::itersolveCalcPositionFromCoord(
            *sks_[i], 0., 0., endstops_[i]);
    }
}

RotaryDeltaCalibration::~RotaryDeltaCalibration()
{
    for (auto* sk : sks_)
        if (sk)
            kinematics::rotaryDeltaStepperFree(sk);
}

RotaryDeltaCalibration::RotaryDeltaCalibration(
    RotaryDeltaCalibration&& other) noexcept
    : shoulderRadius_(other.shoulderRadius_)
    , shoulderHeight_(other.shoulderHeight_)
    , angles_(other.angles_)
    , upperArms_(other.upperArms_)
    , lowerArms_(other.lowerArms_)
    , endstops_(other.endstops_)
    , stepdists_(other.stepdists_)
    , sks_(other.sks_)
    , absEndstops_(other.absEndstops_)
{
    other.sks_ = {};
}

std::array<double, 3> RotaryDeltaCalibration::elbowCoord(
    int elbowId, double spos) const
{
    // Calculate elbow position in coordinate system at shoulder joint
    const double sjElbowX = upperArms_[elbowId] * std::cos(spos);
    const double sjElbowY = upperArms_[elbowId] * std::sin(spos);
    // Shift and rotate to main cartesian coordinate system
    const double angle = angles_[elbowId] * M_PI / 180.;
    const double x =
        (sjElbowX + shoulderRadius_) * std::cos(angle);
    const double y =
        (sjElbowX + shoulderRadius_) * std::sin(angle);
    const double z = sjElbowY + shoulderHeight_;
    return {x, y, z};
}

Coord RotaryDeltaCalibration::actuatorToCartesian(
    const std::array<double, 3>& spos) const
{
    std::array<std::array<double, 3>, 3> sphereCoords;
    std::array<double, 3> lowerArm2;
    for (int i = 0; i < 3; ++i) {
        sphereCoords[i] = elbowCoord(i, spos[i]);
        lowerArm2[i] = lowerArms_[i] * lowerArms_[i];
    }
    const auto p = kinematics::trilateration(sphereCoords, lowerArm2);
    return Coord{p[0], p[1], p[2]};
}

std::pair<std::vector<std::string>, std::map<std::string, double>>
RotaryDeltaCalibration::coordinateDescentParams(bool isExtended) const
{
    // Determine adjustment parameters (for use with coordinate_descent)
    std::vector<std::string> adjParams = {
        "shoulder_height", "endstop_a", "endstop_b", "endstop_c"};
    if (isExtended) {
        adjParams.push_back("shoulder_radius");
        adjParams.push_back("angle_a");
        adjParams.push_back("angle_b");
    }
    std::map<std::string, double> params;
    params["shoulder_radius"] = shoulderRadius_;
    params["shoulder_height"] = shoulderHeight_;
    for (int i = 0; i < 3; ++i) {
        const std::string axis(1, static_cast<char>('a' + i));
        params["angle_" + axis] = angles_[i];
        params["upper_arm_" + axis] = upperArms_[i];
        params["lower_arm_" + axis] = lowerArms_[i];
        params["endstop_" + axis] = endstops_[i];
        params["stepdist_" + axis] = stepdists_[i];
    }
    return {adjParams, params};
}

RotaryDeltaCalibration RotaryDeltaCalibration::newCalibration(
    const std::map<std::string, double>& params) const
{
    const double shoulderRadius = params.at("shoulder_radius");
    const double shoulderHeight = params.at("shoulder_height");
    std::array<double, 3> angles, upperArms, lowerArms, endstops,
        stepdists;
    for (int i = 0; i < 3; ++i) {
        const std::string axis(1, static_cast<char>('a' + i));
        angles[i] = params.at("angle_" + axis);
        upperArms[i] = params.at("upper_arm_" + axis);
        lowerArms[i] = params.at("lower_arm_" + axis);
        endstops[i] = params.at("endstop_" + axis);
        stepdists[i] = params.at("stepdist_" + axis);
    }
    return RotaryDeltaCalibration(
        shoulderRadius, shoulderHeight, angles, upperArms, lowerArms,
        endstops, stepdists);
}

Coord RotaryDeltaCalibration::getPositionFromStable(
    const std::array<double, 3>& stablePos) const
{
    std::array<double, 3> spos;
    for (int i = 0; i < 3; ++i)
        spos[i] = absEndstops_[i] - stablePos[i] * stepdists_[i];
    return actuatorToCartesian(spos);
}

std::array<double, 3> RotaryDeltaCalibration::calcStablePosition(
    const Coord& coord) const
{
    std::array<double, 3> pos;
    for (int i = 0; i < 3; ++i)
        pos[i] = motion::itersolveCalcPositionFromCoord(
            *sks_[i], coord[0], coord[1], coord[2]);
    std::array<double, 3> out;
    for (int i = 0; i < 3; ++i)
        out[i] = (absEndstops_[i] - pos[i]) / stepdists_[i];
    return out;
}

void RotaryDeltaCalibration::saveState(Printer& printer) const
{
    auto* configfile = printer.configObject().get();
    if (!configfile)
        throw ConfigError("configfile object not available");
    auto& autosave = configfile->autosave();
    autosave.set("printer", "shoulder_radius",
                 std::format("{:.6f}", shoulderRadius_));
    autosave.set("printer", "shoulder_height",
                 std::format("{:.6f}", shoulderHeight_));
    for (int i = 0; i < 3; ++i) {
        const std::string section =
            std::string("stepper_") + static_cast<char>('a' + i);
        autosave.set(section, "angle",
                     std::format("{:.6f}", angles_[i]));
        autosave.set(section, "position_endstop",
                     std::format("{:.6f}", endstops_[i]));
    }
    auto gcode = dynamic_cast<GcodeDispatch*>(
        printer.lookupObject("gcode", nullptr).get());
    if (gcode) {
        gcode->respondInfo(
            std::format(
                "stepper_a: position_endstop: {:.6f} angle: {:.6f}\n"
                "stepper_b: position_endstop: {:.6f} angle: {:.6f}\n"
                "stepper_c: position_endstop: {:.6f} angle: {:.6f}\n"
                "shoulder_radius: {:.6f} shoulder_height: {:.6f}",
                endstops_[0], angles_[0], endstops_[1], angles_[1],
                endstops_[2], angles_[2], shoulderRadius_,
                shoulderHeight_));
    }
}

// ---------------------------------------------------------------------------
// RotaryDeltaKinematics (upstream kinematics.rotary_delta.RotaryDeltaKinematics)
// ---------------------------------------------------------------------------

RotaryDeltaKinematics::RotaryDeltaKinematics(ToolHead& toolhead,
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
    auto railA = LookupRail(stepperConfigs[0], false,
                            std::nullopt, true /* unitsInRadians */);
    const double aEndstop = railA->getHomingInfo().positionEndstop;
    auto railB = LookupRail(stepperConfigs[1], false, aEndstop,
                            true /* unitsInRadians */);
    auto railC = LookupRail(stepperConfigs[2], false, aEndstop,
                            true /* unitsInRadians */);
    ownedRails_ = {railA, railB, railC};
    for (auto& r : ownedRails_)
        rails_.push_back(r.get());

    // Read config
    const auto [maxVelocity, maxAccel] = toolhead_->getMaxVelocity();
    maxVelocity_ = maxVelocity;
    maxAccel_ = maxAccel;
    maxZVelocity_ =
        config.getFloatOr("max_z_velocity", maxVelocity, std::nullopt,
                          maxVelocity, 0., std::nullopt, true)
            .value();
    const double shoulderRadius =
        config.getFloat("shoulder_radius", std::nullopt, std::nullopt,
                        0. /* above */);
    const double shoulderHeight =
        config.getFloat("shoulder_height", std::nullopt, std::nullopt,
                        0. /* above */);
    const double aUpperArm = stepperConfigs[0].getFloat(
        "upper_arm_length", std::nullopt, std::nullopt, 0.);
    const double aLowerArm = stepperConfigs[0].getFloat(
        "lower_arm_length", std::nullopt, std::nullopt, 0.);
    std::array<double, 3> angles, upperArms, lowerArms;
    const std::array<double, 3> defaultAngles = {30., 150., 270.};
    for (int i = 0; i < 3; ++i) {
        angles[i] = stepperConfigs[i]
                        .getFloatOr("angle", defaultAngles[i])
                        .value_or(defaultAngles[i]);
        upperArms[i] = stepperConfigs[i].getFloatOr(
            "upper_arm_length", aUpperArm, std::nullopt, std::nullopt, 0.)
                              .value();
        lowerArms[i] = stepperConfigs[i].getFloatOr(
            "lower_arm_length", aLowerArm, std::nullopt, std::nullopt, 0.)
                               .value();
    }

    // Setup rotary delta calibration helper
    std::array<double, 3> endstops, stepdists;
    for (int i = 0; i < 3; ++i) {
        endstops[i] = rails_[i]->getHomingInfo().positionEndstop;
        stepdists[i] = rails_[i]->getSteppers()[0]->getStepDist();
    }
    calibration_ = std::make_unique<RotaryDeltaCalibration>(
        shoulderRadius, shoulderHeight, angles, upperArms, lowerArms,
        endstops, stepdists);

    // Setup iterative solver
    for (int i = 0; i < 3; ++i) {
        const double angleRad = angles[i] * M_PI / 180.;
        for (auto* s : rails_[i]->getSteppers()) {
            setupStepperSk(
                s,
                kinematics::rotaryDeltaStepperAlloc(
                    shoulderRadius, shoulderHeight, angleRad,
                    upperArms[i], lowerArms[i]),
                kinematics::rotaryDeltaStepperFree);
        }
    }
    for (auto* rail : rails_)
        rail->setTrapq(toolhead_->getTrapq());

    // Setup boundary checks
    needHome_ = true;
    limitXY2_ = -1.;
    std::array<double, 3> eangles;
    for (int i = 0; i < 3; ++i)
        eangles[i] = rails_[i]->calcPositionFromCoord(0., 0., endstops[i]);
    homePosition_ = calibration_->actuatorToCartesian(eangles);
    maxZ_ = *std::min_element(endstops.begin(), endstops.end());
    minZ_ = config.getFloatOr("minimum_z_position", 0., std::nullopt,
                              maxZ_)
                .value();
    double minUa = std::numeric_limits<double>::max();
    double minLa = std::numeric_limits<double>::max();
    for (int i = 0; i < 3; ++i) {
        minUa = std::min(minUa, shoulderRadius + upperArms[i]);
        minLa = std::min(minLa, lowerArms[i] - shoulderRadius);
    }
    maxXY2_ = std::min(minUa, minLa) * std::min(minUa, minLa);
    limitZ_ = std::numeric_limits<double>::max();
    for (int i = 0; i < 3; ++i) {
        const double armZ =
            calibration_->elbowCoord(i, eangles[i])[2];
        limitZ_ = std::min(limitZ_, armZ - lowerArms[i]);
    }
    const double maxXY = std::sqrt(maxXY2_);
    axesMin_ = Coord{-maxXY, -maxXY, minZ_};
    axesMax_ = Coord{maxXY, maxXY, maxZ_};
    // Upstream set_position([0., 0., 0.], "")
    for (auto* rail : rails_)
        rail->setPosition(0., 0., 0.);
}

std::vector<MCUStepper*> RotaryDeltaKinematics::getSteppers() const
{
    std::vector<MCUStepper*> out;
    for (auto* rail : rails_)
        for (auto* s : rail->getSteppers())
            out.push_back(s);
    return out;
}

Coord RotaryDeltaKinematics::calcPosition(
    const StepperPositions& stepperPositions)
{
    std::array<double, 3> spos;
    for (int i = 0; i < 3; ++i)
        spos[i] = stepperPositions.at(rails_[i]->name());
    return calibration_->actuatorToCartesian(spos);
}

void RotaryDeltaKinematics::setPosition(const Coord& newPos,
                                        const std::string& homingAxes)
{
    for (auto* rail : rails_)
        rail->setPosition(newPos[0], newPos[1], newPos[2]);
    limitXY2_ = -1.;
    if (homingAxes == "xyz")
        needHome_ = false;
}

void RotaryDeltaKinematics::clearHomingState(const std::string& clearAxes)
{
    // Clearing homing state for each axis individually is not implemented
    if (!clearAxes.empty()) {
        limitXY2_ = -1.;
        needHome_ = true;
    }
}

Task<void> RotaryDeltaKinematics::home(HomingState& homingState)
{
    // All axes are homed simultaneously
    homingState.setAxes({0, 1, 2});
    std::vector<std::optional<double>> homePos(4), forcePos(4);
    for (int i = 0; i < 3; ++i)
        homePos[i] = homePosition_[i];
    forcePos = homePos;
    forcePos[2] = -1.;
    co_await homingState.homeRails(rails_, forcePos, homePos);
    co_return;
}

void RotaryDeltaKinematics::checkMove(motion::Move& move)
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
    if (endZ > limitZ_)
        limitXY2 = std::min(limitXY2, (maxZ_ - endZ) * (maxZ_ - endZ));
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
        move.limitSpeed(maxZVelocity_, move.accel);
        limitXY2 = -1.;
    }
    limitXY2_ = limitXY2;
}

StatusMap RotaryDeltaKinematics::getStatus(double /*eventtime*/)
{
    StatusMap res;
    res.items["homed_axes"] =
        statusString(needHome_ ? "" : "xyz");
    res.items["axis_minimum"] = statusArray(coordToStatusList(axesMin_));
    res.items["axis_maximum"] = statusArray(coordToStatusList(axesMax_));
    return res;
}

std::unique_ptr<Kinematics> loadRotaryDeltaKinematics(
    ToolHead& toolhead, ConfigWrapper& config)
{
    return std::make_unique<RotaryDeltaKinematics>(toolhead, config);
}

} // namespace tether::klipper::host
