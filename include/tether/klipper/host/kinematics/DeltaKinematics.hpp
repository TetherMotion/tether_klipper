#ifndef TETHER_KLIPPER_HOST_KINEMATICS_DELTA_HPP
#define TETHER_KLIPPER_HOST_KINEMATICS_DELTA_HPP

// Linear delta kinematics — port of upstream klippy/kinematics/delta.py
// (pinned Klipper commit), including the DeltaCalibration helper used
// by the DELTA_CALIBRATE tool.

#include <array>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/Rail.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class Printer;

class DeltaCalibration {
public:
    DeltaCalibration(double radius, const std::array<double, 3>& angles,
                     const std::array<double, 3>& arms,
                     const std::array<double, 3>& endstops,
                     const std::array<double, 3>& stepdists);

    /// Upstream coordinate_descent_params(is_extended).
    std::pair<std::vector<std::string>, std::map<std::string, double>>
    coordinateDescentParams(bool isExtended) const;
    /// Upstream new_calibration(params).
    DeltaCalibration newCalibration(
        const std::map<std::string, double>& params) const;
    /// Upstream get_position_from_stable(stable_position).
    Coord getPositionFromStable(const std::array<double, 3>& stablePos)
        const;
    /// Upstream calc_stable_position(coord).
    std::array<double, 3> calcStablePosition(const Coord& coord) const;
    /// Upstream save_state(configfile) — writes the autosave config and
    /// reports the parameters (used by DELTA_CALIBRATE / SAVE_CONFIG).
    void saveState(Printer& printer) const;

    double radius() const { return radius_; }
    const std::array<double, 3>& angles() const { return angles_; }
    const std::array<double, 3>& arms() const { return arms_; }
    const std::array<double, 3>& endstops() const { return endstops_; }
    const std::array<double, 3>& stepdists() const { return stepdists_; }

private:
    double radius_ = 0.;
    std::array<double, 3> angles_{};
    std::array<double, 3> arms_{};
    std::array<double, 3> endstops_{};
    std::array<double, 3> stepdists_{};
    std::array<std::array<double, 2>, 3> towers_{};
    std::array<double, 3> absEndstops_{};
};

class DeltaKinematics : public Kinematics {
public:
    DeltaKinematics(ToolHead& toolhead, ConfigWrapper& config);

    std::vector<MCUStepper*> getSteppers() const override;

    Coord calcPosition(const StepperPositions& stepperPositions) override;
    void setPosition(const Coord& newPos,
                     const std::string& homingAxes) override;
    void clearHomingState(const std::string& clearAxes) override;
    Task<void> home(HomingState& homingState) override;
    void checkMove(motion::Move& move) override;
    StatusMap getStatus(double eventtime) override;

    /// Upstream get_calibration.
    DeltaCalibration getCalibration() const;

private:
    Coord actuatorToCartesian(const std::array<double, 3>& spos) const;

    ToolHead* toolhead_ = nullptr;
    std::vector<std::shared_ptr<GenericPrinterRail>> ownedRails_;
    std::vector<GenericPrinterRail*> rails_;

    double radius_ = 0.;
    std::array<double, 3> angles_{};
    std::array<double, 3> armLengths_{};
    std::array<double, 3> arm2_{};
    std::array<std::array<double, 2>, 3> towers_{};
    std::array<double, 3> absEndstops_{};

    double maxVelocity_ = 0., maxAccel_ = 0.;
    double maxZVelocity_ = 0., maxZAccel_ = 0.;
    bool needHome_ = true;
    double limitXY2_ = -1.;
    Coord homePosition_ = Coord(3, 0.);
    double maxZ_ = 0., minZ_ = 0., limitZ_ = 0.;
    double minArmLength_ = 0., minArm2_ = 0.;
    double slowXY2_ = 0., verySlowXY2_ = 0., maxXY2_ = 0.;
    Coord axesMin_, axesMax_;
};

/// Upstream load_kinematics(toolhead, config).
std::unique_ptr<Kinematics> loadDeltaKinematics(ToolHead& toolhead,
                                                ConfigWrapper& config);

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_KINEMATICS_DELTA_HPP
