#ifndef TETHER_KLIPPER_HOST_KINEMATICS_WINCH_HPP
#define TETHER_KLIPPER_HOST_KINEMATICS_WINCH_HPP

// Cable winch kinematics — port of upstream klippy/kinematics/winch.py
// (pinned Klipper commit).  Upstream homing/boundary checks are
// unimplemented stubs and are ported as such.

#include <array>
#include <memory>
#include <string>
#include <vector>

#include "tether/klipper/host/Kinematics.hpp"

namespace tether::klipper::host {

class ConfigWrapper;

class WinchKinematics : public Kinematics {
public:
    WinchKinematics(ToolHead& toolhead, ConfigWrapper& config);

    std::vector<MCUStepper*> getSteppers() const override;

    Coord calcPosition(const StepperPositions& stepperPositions) override;
    void setPosition(const Coord& newPos,
                     const std::string& homingAxes) override;
    void clearHomingState(const std::string& clearAxes) override;
    Task<void> home(HomingState& homingState) override;
    void checkMove(motion::Move& move) override;
    StatusMap getStatus(double eventtime) override;

private:
    ToolHead* toolhead_ = nullptr;
    std::vector<std::shared_ptr<MCUStepper>> ownedSteppers_;
    std::vector<MCUStepper*> steppers_;
    std::vector<std::array<double, 3>> anchors_;
    Coord axesMin_, axesMax_;
};

/// Upstream load_kinematics(toolhead, config).
std::unique_ptr<Kinematics> loadWinchKinematics(ToolHead& toolhead,
                                                ConfigWrapper& config);

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_KINEMATICS_WINCH_HPP
