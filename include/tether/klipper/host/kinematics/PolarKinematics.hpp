#ifndef TETHER_KLIPPER_HOST_KINEMATICS_POLAR_HPP
#define TETHER_KLIPPER_HOST_KINEMATICS_POLAR_HPP

// Polar (rotary bed + radial arm) kinematics — port of upstream
// klippy/kinematics/polar.py (pinned Klipper commit).

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/Rail.hpp"

namespace tether::klipper::host {

class ConfigWrapper;

class PolarKinematics : public Kinematics {
public:
    PolarKinematics(ToolHead& toolhead, ConfigWrapper& config);

    std::vector<MCUStepper*> getSteppers() const override;

    Coord calcPosition(const StepperPositions& stepperPositions) override;
    void setPosition(const Coord& newPos,
                     const std::string& homingAxes) override;
    void clearHomingState(const std::string& clearAxes) override;
    Task<void> home(HomingState& homingState) override;
    void checkMove(motion::Move& move) override;
    StatusMap getStatus(double eventtime) override;

private:
    /// Upstream _home_axis(homing_state, axis, rail).
    Task<void> homeAxis(HomingState& homingState, int axis,
                        GenericPrinterRail* rail);

    ToolHead* toolhead_ = nullptr;
    std::shared_ptr<MCUStepper> stepperBed_;
    std::vector<std::shared_ptr<GenericPrinterRail>> ownedRails_;
    std::vector<GenericPrinterRail*> rails_; // [arm, z]
    /// Upstream self.steppers = [stepper_bed] + rail steppers.
    std::vector<MCUStepper*> steppers_;

    double maxVelocity_ = 0., maxAccel_ = 0.;
    double maxZVelocity_ = 0., maxZAccel_ = 0.;
    double vRadMax_ = 0.;
    std::pair<double, double> limitZ_{1.0, -1.0};
    double limitXY2_ = -1.;
    Coord axesMin_, axesMax_;
};

/// Upstream load_kinematics(toolhead, config).
std::unique_ptr<Kinematics> loadPolarKinematics(ToolHead& toolhead,
                                                ConfigWrapper& config);

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_KINEMATICS_POLAR_HPP
