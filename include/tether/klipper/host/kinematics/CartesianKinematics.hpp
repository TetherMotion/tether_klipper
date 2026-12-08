#ifndef TETHER_KLIPPER_HOST_KINEMATICS_CARTESIAN_HPP
#define TETHER_KLIPPER_HOST_KINEMATICS_CARTESIAN_HPP

// Cartesian kinematics — port of upstream klippy/kinematics/cartesian.py
// (pinned Klipper commit).  [dual_carriage] support (idex_modes) is a
// later ticket; configs requesting it get a config error.

#include <array>
#include <memory>
#include <utility>
#include <vector>

#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/Rail.hpp"

namespace tether::klipper::host {

class DualCarriages;

class CartKinematics : public Kinematics {
public:
    CartKinematics(ToolHead& toolhead, ConfigWrapper& config);

    std::vector<MCUStepper*> getSteppers() const override;
    std::vector<GenericPrinterRail*> rails() override { return rails_; }

    Coord calcPosition(const StepperPositions& stepperPositions) override;
    void setPosition(const Coord& newPos,
                     const std::string& homingAxes) override;
    void clearHomingState(const std::string& clearAxes) override;
    Task<void> home(HomingState& homingState) override;
    void checkMove(motion::Move& move) override;
    StatusMap getStatus(double eventtime) override;

    /// Upstream update_limits (idex_modes dual carriage support).
    void updateLimits(int i, std::pair<double, double> range) override;
    /// Upstream home_axis — also used by idex_modes DualCarriages::home.
    Task<void> homeAxis(HomingState& homingState, int axis,
                        GenericPrinterRail* rail) override;

private:
    void checkEndstops(const motion::Move& move);

    ToolHead* toolhead_ = nullptr;
    std::vector<std::shared_ptr<GenericPrinterRail>> ownedRails_;
    std::vector<GenericPrinterRail*> rails_;
    /// Upstream dual_carriage_axis (-1 when no [dual_carriage]).
    int dualCarriageAxis_ = -1;
    /// Upstream dc_module (idex_modes.DualCarriages).
    std::shared_ptr<DualCarriages> dcModule_;

    // limits[i] = (low, high); unhomed axes are (1.0, -1.0).
    std::array<std::pair<double, double>, 3> limits_{{
        {1.0, -1.0}, {1.0, -1.0}, {1.0, -1.0}}};
    Coord axesMin_, axesMax_;
    double maxZVelocity_ = 0., maxZAccel_ = 0.;
};

/// Upstream load_kinematics(toolhead, config).
std::unique_ptr<Kinematics> loadCartesianKinematics(ToolHead& toolhead,
                                                    ConfigWrapper& config);

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_KINEMATICS_CARTESIAN_HPP
