#ifndef TETHER_KLIPPER_HOST_KINEMATICS_HYBRID_COREXY_HPP
#define TETHER_KLIPPER_HOST_KINEMATICS_HYBRID_COREXY_HPP

// Hybrid-CoreXY (Markforged) kinematics — port of upstream
// klippy/kinematics/hybrid_corexy.py (pinned Klipper commit), including
// [dual_carriage] support via idex_modes.DualCarriages.

#include <array>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/Rail.hpp"

namespace tether::klipper::host {

class DualCarriages;

class HybridCoreXYKinematics : public Kinematics {
public:
    HybridCoreXYKinematics(ToolHead& toolhead, ConfigWrapper& config);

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
    Printer* printer_ = nullptr;
    std::vector<std::shared_ptr<GenericPrinterRail>> ownedRails_;
    std::vector<GenericPrinterRail*> rails_;
    std::shared_ptr<DualCarriages> dcModule_;

    // limits[i] = (low, high); unhomed axes are (1.0, -1.0).
    std::array<std::pair<double, double>, 3> limits_{{
        {1.0, -1.0}, {1.0, -1.0}, {1.0, -1.0}}};
    Coord axesMin_, axesMax_;
    double maxZVelocity_ = 0., maxZAccel_ = 0.;
};

/// Upstream load_kinematics(toolhead, config).
std::unique_ptr<Kinematics> loadHybridCoreXYKinematics(
    ToolHead& toolhead, ConfigWrapper& config);

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_KINEMATICS_HYBRID_COREXY_HPP
