/**
 * @file WinchKinematics.cpp
 * @brief KLIPPY-060 — klippy/kinematics/winch.py port.
 */

#include "tether/klipper/host/kinematics/WinchKinematics.hpp"

#include <algorithm>
#include <limits>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/kinematics/KinStepperKinematics.hpp"
#include "tether/klipper/host/PrinterStepper.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/motion/Move.hpp"

namespace tether::klipper::host {
namespace {

StatusList coordToStatusList(const Coord& c)
{
    StatusList out;
    for (double v : c)
        out.items.push_back(statusDouble(v));
    return out;
}

} // namespace

WinchKinematics::WinchKinematics(ToolHead& toolhead,
                                 ConfigWrapper& config)
    : toolhead_(&toolhead)
{
    // Setup steppers at each anchor
    for (int i = 0; i < 26; ++i) {
        const std::string name =
            std::string("stepper_") + static_cast<char>('a' + i);
        if (i >= 3 && !config.hasSection(name))
            break;
        ConfigWrapper stepperConfig = config.getSection(name);
        auto s = PrinterStepper(stepperConfig);
        steppers_.push_back(s.get());
        ownedSteppers_.push_back(s);
        std::array<double, 3> anchor;
        for (int j = 0; j < 3; ++j)
            anchor[j] = stepperConfig.getFloat(
                std::string("anchor_") + "xyz"[j]);
        anchors_.push_back(anchor);
        auto old = s->setStepperKinematics(
            kinematics::winchStepperAlloc(anchor[0], anchor[1],
                                          anchor[2]),
            kinematics::winchStepperFree);
        if (old.sk && old.freeFn)
            old.freeFn(old.sk);
        s->setTrapq(toolhead_->getTrapq());
    }
    // Setup boundary checks
    axesMin_ = Coord(3, std::numeric_limits<double>::max());
    axesMax_ = Coord(3, -std::numeric_limits<double>::max());
    for (const auto& a : anchors_)
        for (int j = 0; j < 3; ++j) {
            axesMin_[j] = std::min(axesMin_[j], a[j]);
            axesMax_[j] = std::max(axesMax_[j], a[j]);
        }
    // Upstream set_position([0., 0., 0.], "")
    for (auto* s : steppers_)
        s->setPosition(0., 0., 0.);
}

std::vector<MCUStepper*> WinchKinematics::getSteppers() const
{
    return steppers_;
}

Coord WinchKinematics::calcPosition(
    const StepperPositions& stepperPositions)
{
    // Use only first three steppers to calculate cartesian position
    std::array<std::array<double, 3>, 3> sphereCoords;
    std::array<double, 3> radius2;
    for (int i = 0; i < 3; ++i) {
        const double sp = stepperPositions.at(steppers_[i]->getName());
        sphereCoords[i] = anchors_[i];
        radius2[i] = sp * sp;
    }
    const auto p = kinematics::trilateration(sphereCoords, radius2);
    return Coord{p[0], p[1], p[2]};
}

void WinchKinematics::setPosition(const Coord& newPos,
                                  const std::string& /*homingAxes*/)
{
    for (auto* s : steppers_)
        s->setPosition(newPos[0], newPos[1], newPos[2]);
}

void WinchKinematics::clearHomingState(const std::string& /*clearAxes*/)
{
    // XXX - homing not implemented
}

Task<void> WinchKinematics::home(HomingState& homingState)
{
    // XXX - homing not implemented
    homingState.setAxes({0, 1, 2});
    homingState.setHomedPosition({0., 0., 0.});
    co_return;
}

void WinchKinematics::checkMove(motion::Move& /*move*/)
{
    // XXX - boundary checks and speed limits not implemented
}

StatusMap WinchKinematics::getStatus(double /*eventtime*/)
{
    // XXX - homed_checks and rail limits not implemented
    StatusMap res;
    res.items["homed_axes"] = statusString("xyz");
    res.items["axis_minimum"] = statusArray(coordToStatusList(axesMin_));
    res.items["axis_maximum"] = statusArray(coordToStatusList(axesMax_));
    return res;
}

std::unique_ptr<Kinematics> loadWinchKinematics(ToolHead& toolhead,
                                                ConfigWrapper& config)
{
    return std::make_unique<WinchKinematics>(toolhead, config);
}

} // namespace tether::klipper::host
