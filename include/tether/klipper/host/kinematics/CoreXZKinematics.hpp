#ifndef TETHER_KLIPPER_HOST_KINEMATICS_COREXZ_HPP
#define TETHER_KLIPPER_HOST_KINEMATICS_COREXZ_HPP

// CoreXZ kinematics — port of upstream klippy/kinematics/corexz.py
// (pinned Klipper commit).

#include <array>
#include <memory>
#include <utility>
#include <vector>

#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/Rail.hpp"

namespace tether::klipper::host {

class CoreXZKinematics : public Kinematics {
public:
    CoreXZKinematics(ToolHead& toolhead, ConfigWrapper& config);

    std::vector<MCUStepper*> getSteppers() const override;
    std::vector<GenericPrinterRail*> rails() override { return rails_; }

    Coord calcPosition(const StepperPositions& stepperPositions) override;
    void setPosition(const Coord& newPos,
                     const std::string& homingAxes) override;
    void clearHomingState(const std::string& clearAxes) override;
    Task<void> home(HomingState& homingState) override;
    Task<void> homeAxis(HomingState& homingState, int axis,
                        GenericPrinterRail* rail) override;
    void updateLimits(int axis,
                      std::pair<double, double> range) override;
    void checkMove(motion::Move& move) override;
    StatusMap getStatus(double eventtime) override;

private:
    void checkEndstops(const motion::Move& move);

    ToolHead* toolhead_ = nullptr;
    std::vector<std::shared_ptr<GenericPrinterRail>> ownedRails_;
    std::vector<GenericPrinterRail*> rails_;

    // limits[i] = (low, high); unhomed axes are (1.0, -1.0).
    std::array<std::pair<double, double>, 3> limits_{{
        {1.0, -1.0}, {1.0, -1.0}, {1.0, -1.0}}};
    Coord axesMin_, axesMax_;
    double maxZVelocity_ = 0., maxZAccel_ = 0.;
};

/// Upstream load_kinematics(toolhead, config).
std::unique_ptr<Kinematics> loadCoreXZKinematics(ToolHead& toolhead,
                                                 ConfigWrapper& config);

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_KINEMATICS_COREXZ_HPP
