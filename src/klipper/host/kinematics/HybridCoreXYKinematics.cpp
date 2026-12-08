/**
 * @file HybridCoreXYKinematics.cpp
 * @brief KLIPPY-060 — klippy/kinematics/hybrid_corexy.py port.
 */

#include "tether/klipper/host/kinematics/HybridCoreXYKinematics.hpp"

#include <cmath>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/kinematics/IDEXModes.hpp"
#include "tether/klipper/host/kinematics/KinCartesianSteppers.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/motion/Move.hpp"

namespace tether::klipper::host {
namespace {

/// Upstream rail.setup_itersolve(alloc_func, type) for all steppers.
void setupRailItersolve(
    GenericPrinterRail* rail, char type,
    motion::StepperKinematics* (*alloc)(char),
    void (*freeFn)(motion::StepperKinematics*))
{
    for (auto* s : rail->getSteppers())
        s->setStepperKinematics(alloc(type), freeFn);
}

/// Upstream dc_module.get_status()['carriage_1'] == 'PRIMARY' — the
/// dual carriage rail is active as PRIMARY.
bool dualCarriageActive(const DualCarriages& dcModule,
                        GenericPrinterRail* dualRail)
{
    auto* wrapper = dcModule.getDcRailWrapper(dualRail);
    return wrapper != nullptr && wrapper->mode() == kDcPrimary;
}

} // namespace

HybridCoreXYKinematics::HybridCoreXYKinematics(
    ToolHead& toolhead, ConfigWrapper& config)
    : toolhead_(&toolhead)
    , printer_(config.getPrinter())
{
    // itersolve parameters (upstream LookupRail / LookupMultiRail mix)
    auto addRail = [&](ConfigWrapper& railConfig,
                       bool multi) {
        auto rail = multi ? LookupMultiRail(railConfig)
                          : LookupRail(railConfig);
        ownedRails_.push_back(rail);
        rails_.push_back(rail.get());
    };
    ConfigWrapper xConfig = config.getSection("stepper_x");
    ConfigWrapper yConfig = config.getSection("stepper_y");
    ConfigWrapper zConfig = config.getSection("stepper_z");
    addRail(xConfig, false);
    addRail(yConfig, true);
    addRail(zConfig, true);
    // The Y rail's endstop also triggers on the X rail's stepper
    if (rails_[1]->getEndstops().empty() ||
        rails_[0]->getSteppers().empty())
        throw ConfigError(
            "hybrid kinematics requires an endstop on the multi rail "
            "and a stepper on the X rail");
    rails_[1]->getEndstops().front().first->addStepper(
        rails_[0]->getSteppers().front());
    // Setup stepper kinematics
    setupRailItersolve(rails_[0], '-', kinematics::corexyStepperAlloc,
                       kinematics::corexyStepperFree);
    rails_[1]->setupItersolveCartesian('y');
    rails_[2]->setupItersolveCartesian('z');
    Coord mins(3), maxs(3);
    for (size_t i = 0; i < 3; ++i) {
        auto [lo, hi] = rails_[i]->getRange();
        mins[i] = lo;
        maxs[i] = hi;
    }
    axesMin_ = mins;
    axesMax_ = maxs;
    // [dual_carriage] — second X carriage (Markforged/IDEX-style)
    if (config.hasSection("dual_carriage")) {
        ConfigWrapper dcConfig = config.getSection("dual_carriage");
        // dummy for cartesian config users
        (void)dcConfig.getChoiceOr(
            "axis", std::vector<std::pair<std::string, std::string>>{
                        {"x", "x"}},
            std::optional<std::string>("x"));
        auto dcRail = LookupRail(dcConfig);
        ownedRails_.push_back(dcRail);
        rails_.push_back(dcRail.get());
        if (rails_[1]->getEndstops().empty() ||
            rails_[3]->getSteppers().empty())
            throw ConfigError(
                "hybrid dual_carriage requires an endstop on the multi "
                "rail and a stepper on the dual rail");
        rails_[1]->getEndstops().front().first->addStepper(
            rails_[3]->getSteppers().front());
        setupRailItersolve(rails_[3], '+', kinematics::corexyStepperAlloc,
                           kinematics::corexyStepperFree);
        const auto safeDist = dcConfig.getFloatOr(
            "safe_distance", std::nullopt, 0.);
        dcModule_ = DualCarriages::create(
            *printer_, {rails_[0]}, {rails_[3]}, {0}, {safeDist});
    }
    for (auto* s : getSteppers())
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

std::vector<MCUStepper*> HybridCoreXYKinematics::getSteppers() const
{
    std::vector<MCUStepper*> out;
    for (auto* rail : rails_)
        for (auto* s : rail->getSteppers())
            out.push_back(s);
    return out;
}

Coord HybridCoreXYKinematics::calcPosition(
    const StepperPositions& stepperPositions)
{
    std::vector<double> pos(rails_.size());
    for (size_t i = 0; i < rails_.size(); ++i)
        pos[i] = stepperPositions.at(rails_[i]->name());
    if (dcModule_ != nullptr &&
        dualCarriageActive(*dcModule_, rails_[3]))
        // Upstream: [pos[3] - pos[1], pos[1], pos[2]]
        return Coord{pos[3] - pos[1], pos[1], pos[2]};
    // Upstream: [pos[0] + pos[1], pos[1], pos[2]]
    return Coord{pos[0] + pos[1], pos[1], pos[2]};
}

void HybridCoreXYKinematics::updateLimits(
    int axis, std::pair<double, double> range)
{
    if (axis < 0 || axis > 2)
        return;
    auto& [l, h] = limits_[axis];
    // Only update limits if this axis was already homed,
    // otherwise leave in un-homed state.
    if (l <= h)
        limits_[axis] = range;
}

void HybridCoreXYKinematics::setPosition(const Coord& newPos,
                                         const std::string& homingAxes)
{
    for (auto* rail : rails_)
        rail->setPosition(newPos[0], newPos[1], newPos[2]);
    for (char axisName : homingAxes) {
        const auto axisIt = std::string("xyz").find(axisName);
        if (axisIt == std::string::npos)
            continue;
        const int axis = static_cast<int>(axisIt);
        GenericPrinterRail* rail = nullptr;
        if (dcModule_ && axis == 0)
            rail = dcModule_->getPrimaryRail(axis);
        if (rail == nullptr)
            rail = rails_[axis];
        // Upstream assigns limits directly here (unlike update_limits).
        limits_[axis] = rail->getRange();
    }
}

void HybridCoreXYKinematics::clearHomingState(const std::string& clearAxes)
{
    for (int axis = 0; axis < 3; ++axis) {
        if (clearAxes.find("xyz"[axis]) != std::string::npos)
            limits_[axis] = {1.0, -1.0};
    }
}

Task<void> HybridCoreXYKinematics::homeAxis(HomingState& homingState,
                                            int axis,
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

Task<void> HybridCoreXYKinematics::home(HomingState& homingState)
{
    for (int axis : homingState.getAxes()) {
        if (axis < 0 || axis > 2)
            continue;
        if (dcModule_ != nullptr && axis == 0) {
            co_await dcModule_->home(homingState, axis);
        } else {
            co_await homeAxis(homingState, axis, rails_[axis]);
        }
    }
    co_return;
}

void HybridCoreXYKinematics::checkEndstops(const motion::Move& move)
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

void HybridCoreXYKinematics::checkMove(motion::Move& move)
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

StatusMap HybridCoreXYKinematics::getStatus(double /*eventtime*/)
{
    StatusMap res;
    std::string homedAxes;
    for (int i = 0; i < 3; ++i)
        if (limits_[i].first <= limits_[i].second)
            homedAxes += "xyz"[i];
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

std::unique_ptr<Kinematics> loadHybridCoreXYKinematics(
    ToolHead& toolhead, ConfigWrapper& config)
{
    return std::make_unique<HybridCoreXYKinematics>(toolhead, config);
}

} // namespace tether::klipper::host
