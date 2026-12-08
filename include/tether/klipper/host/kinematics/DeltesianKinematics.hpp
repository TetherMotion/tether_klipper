#ifndef TETHER_KLIPPER_HOST_KINEMATICS_DELTESIAN_HPP
#define TETHER_KLIPPER_HOST_KINEMATICS_DELTESIAN_HPP

// Deltesian (CoreXY-with-Z-pillar) kinematics — port of upstream
// klippy/kinematics/deltesian.py (pinned Klipper commit).

#include <array>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/Rail.hpp"

namespace tether::klipper::host {

class ConfigWrapper;

class DeltesianKinematics : public Kinematics {
public:
    DeltesianKinematics(ToolHead& toolhead, ConfigWrapper& config);

    std::vector<MCUStepper*> getSteppers() const override;

    Coord calcPosition(const StepperPositions& stepperPositions) override;
    void setPosition(const Coord& newPos,
                     const std::string& homingAxes) override;
    void clearHomingState(const std::string& clearAxes) override;
    Task<void> home(HomingState& homingState) override;
    void checkMove(motion::Move& move) override;
    StatusMap getStatus(double eventtime) override;

private:
    /// Upstream _actuator_to_cartesian(sp) — sp = {left, right} tower
    /// positions; returns {x, z}.
    std::array<double, 2> actuatorToCartesian(
        const std::array<double, 2>& sp) const;
    /// Upstream _pillars_z_max(x).
    double pillarsZMax(double x) const;

    ToolHead* toolhead_ = nullptr;
    std::vector<std::shared_ptr<GenericPrinterRail>> ownedRails_;
    std::vector<GenericPrinterRail*> rails_; // [left, right, y]

    std::array<double, 2> armX_{};
    std::array<double, 2> armLengths_{};
    std::array<double, 2> arm2_{};
    std::array<double, 2> absEndstop_{};
    double homeZ_ = 0.;

    // limits[i] = (low, high) for axes x, y, z.
    std::array<std::pair<double, double>, 3> limits_{{
        {1.0, -1.0}, {1.0, -1.0}, {1.0, -1.0}}};
    double maxZVelocity_ = 0., maxZAccel_ = 0.;
    double maxVelocity_ = 0., maxAccel_ = 0.;
    // upstream None when slow_ratio <= 0.
    std::optional<double> slowX2_, verySlowX2_;
    bool homedAxis_[3] = {false, false, false};
    Coord axesMin_, axesMax_;
};

/// Upstream load_kinematics(toolhead, config).
std::unique_ptr<Kinematics> loadDeltesianKinematics(ToolHead& toolhead,
                                                     ConfigWrapper& config);

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_KINEMATICS_DELTESIAN_HPP
