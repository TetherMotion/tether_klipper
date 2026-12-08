/**
 * @file CartesianKinematics.cpp
 * @brief KLIPPY-031 — klippy/kinematics/cartesian.py port.
 */

#include "tether/klipper/host/kinematics/CartesianKinematics.hpp"

#include <optional>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/kinematics/IDEXModes.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/motion/Move.hpp"

namespace tether::klipper::host {

CartKinematics::CartKinematics(ToolHead& toolhead,
                               ConfigWrapper& config)
    : toolhead_(&toolhead)
{
    // Setup axis rails
    for (char axis : {'x', 'y', 'z'}) {
        ConfigWrapper railConfig =
            config.getSection(std::string("stepper_") + axis);
        auto rail = LookupMultiRail(railConfig);
        rail->setupItersolveCartesian(axis);
        ownedRails_.push_back(rail);
        rails_.push_back(rail.get());
    }
    Coord mins(3), maxs(3);
    for (size_t i = 0; i < 3; ++i) {
        auto [lo, hi] = rails_[i]->getRange();
        mins[i] = lo;
        maxs[i] = hi;
    }
    axesMin_ = mins;
    axesMax_ = maxs;
    // [dual_carriage] -> idex_modes.DualCarriages (upstream cartesian.py)
    if (config.hasSection("dual_carriage")) {
        ConfigWrapper dcConfig = config.getSection("dual_carriage");
        dualCarriageAxis_ = dcConfig.getChoice<std::string, int>(
            "axis", {{"x", 0}, {"y", 1}});
        // Setup second dual carriage rail
        auto dcRail = LookupMultiRail(dcConfig);
        dcRail->setupItersolveCartesian(
            dualCarriageAxis_ == 0 ? 'x' : 'y');
        ownedRails_.push_back(dcRail);
        rails_.push_back(dcRail.get());
        dcModule_ = DualCarriages::create(
            *config.getPrinter(), {rails_[dualCarriageAxis_]},
            {dcRail.get()}, {dualCarriageAxis_},
            {dcConfig.getFloatOr("safe_distance", std::nullopt, 0.)});
    }
    for (auto* rail : rails_)
        for (auto* s : rail->getSteppers())
            s->setTrapq(toolhead_->getTrapq());
    // Setup boundary checks
    const auto [maxVelocity, maxAccel] = toolhead_->getMaxVelocity();
    maxZVelocity_ = config.getFloatOr(
                        "max_z_velocity", maxVelocity, std::nullopt,
                        maxVelocity, 0., std::nullopt, true)
                        .value();
    maxZAccel_ = config.getFloatOr("max_z_accel", maxAccel, std::nullopt,
                                   maxAccel, 0., std::nullopt, true)
                     .value();
}

std::vector<MCUStepper*> CartKinematics::getSteppers() const
{
    std::vector<MCUStepper*> out;
    for (auto* rail : rails_)
        for (auto* s : rail->getSteppers())
            out.push_back(s);
    return out;
}

Coord CartKinematics::calcPosition(
    const StepperPositions& stepperPositions)
{
    std::vector<GenericPrinterRail*> calcRails = rails_;
    if (dcModule_) {
        GenericPrinterRail* dcRail =
            dcModule_->getPrimaryRail(dualCarriageAxis_);
        if (dcRail == nullptr)
            dcRail = rails_[dualCarriageAxis_];
        calcRails = std::vector<GenericPrinterRail*>(
            rails_.begin(),
            rails_.begin() + dualCarriageAxis_);
        calcRails.push_back(dcRail);
        for (size_t i = dualCarriageAxis_ + 1; i < rails_.size(); ++i)
            calcRails.push_back(rails_[i]);
    }
    Coord out(calcRails.size());
    for (size_t i = 0; i < calcRails.size(); ++i)
        out[i] = stepperPositions.at(calcRails[i]->name());
    return out;
}

void CartKinematics::updateLimits(
    int i, std::pair<double, double> range)
{
    auto& [l, h] = limits_[i];
    // Only update limits if this axis was already homed,
    // otherwise leave in un-homed state.
    if (l <= h)
        limits_[i] = range;
}

void CartKinematics::setPosition(const Coord& newPos,
                                 const std::string& homingAxes)
{
    for (auto* rail : rails_)
        rail->setPosition(newPos[0], newPos[1], newPos[2]);
    for (char axisName : homingAxes) {
        if (axisName < 'x' || axisName > 'z')
            continue;
        const int axis = axisName - 'x';
        GenericPrinterRail* rail = nullptr;
        if (dcModule_ && axis == dualCarriageAxis_)
            rail = dcModule_->getPrimaryRail(dualCarriageAxis_);
        if (rail == nullptr)
            rail = rails_[axis];
        // Upstream assigns limits directly here (unlike update_limits).
        limits_[axis] = rail->getRange();
    }
}

void CartKinematics::clearHomingState(const std::string& clearAxes)
{
    for (int axis = 0; axis < 3; ++axis) {
        const char axisName = static_cast<char>('x' + axis);
        if (clearAxes.find(axisName) != std::string::npos)
            limits_[axis] = {1.0, -1.0};
    }
}

Task<void> CartKinematics::homeAxis(HomingState& homingState, int axis,
                                    GenericPrinterRail* rail)
{
    // Determine movement
    const auto [positionMin, positionMax] = rail->getRange();
    const HomingInfo hi = rail->getHomingInfo();
    std::vector<std::optional<double>> homePos(4), forcePos(4);
    homePos[axis] = hi.positionEndstop;
    forcePos = homePos;
    if (hi.positiveDir)
        forcePos[axis] =
            hi.positionEndstop - 1.5 * (hi.positionEndstop - positionMin);
    else
        forcePos[axis] =
            hi.positionEndstop + 1.5 * (positionMax - hi.positionEndstop);
    // Perform homing
    co_await homingState.homeRails({rail}, forcePos, homePos);
    co_return;
}

Task<void> CartKinematics::home(HomingState& homingState)
{
    // Each axis is homed independently and in order
    for (int axis : homingState.getAxes()) {
        if (axis < 0 || axis > 2)
            continue;
        if (dcModule_ && axis == dualCarriageAxis_) {
            co_await dcModule_->home(homingState, axis);
        } else {
            co_await homeAxis(homingState, axis, rails_[axis]);
        }
    }
    co_return;
}

void CartKinematics::checkEndstops(const motion::Move& move)
{
    for (int i = 0; i < 3; ++i) {
        if (move.axesD[i] != 0. &&
            (move.endPos[i] < limits_[i].first ||
             move.endPos[i] > limits_[i].second)) {
            if (limits_[i].first > limits_[i].second)
                move.moveError("Must home axis first");
            move.moveError();
        }
    }
}

void CartKinematics::checkMove(motion::Move& move)
{
    const auto& [l0, h0] = limits_[0];
    const auto& [l1, h1] = limits_[1];
    if (move.endPos[0] < l0 || move.endPos[0] > h0 ||
        move.endPos[1] < l1 || move.endPos[1] > h1) {
        checkEndstops(move);
    }
    if (move.axesD[2] == 0.) {
        // Normal XY move - use defaults
        return;
    }
    // Move with Z - update velocity and accel for slower Z axis
    checkEndstops(move);
    const double zRatio = move.moveD / std::abs(move.axesD[2]);
    move.limitSpeed(maxZVelocity_ * zRatio, maxZAccel_ * zRatio);
}

StatusMap CartKinematics::getStatus(double /*eventtime*/)
{
    StatusMap res;
    std::string homedAxes;
    for (int i = 0; i < 3; ++i)
        if (limits_[i].first <= limits_[i].second)
            homedAxes += static_cast<char>('x' + i);
    res.items["homed_axes"] = statusString(homedAxes);
    StatusList mins, maxs;
    for (double v : axesMin_)
        mins.items.push_back(statusDouble(v));
    for (double v : axesMax_)
        maxs.items.push_back(statusDouble(v));
    res.items["axis_minimum"] = statusArray(std::move(mins));
    res.items["axis_maximum"] = statusArray(std::move(maxs));
    return res;
}

std::unique_ptr<Kinematics> loadCartesianKinematics(ToolHead& toolhead,
                                                    ConfigWrapper& config)
{
    return std::make_unique<CartKinematics>(toolhead, config);
}

} // namespace tether::klipper::host
