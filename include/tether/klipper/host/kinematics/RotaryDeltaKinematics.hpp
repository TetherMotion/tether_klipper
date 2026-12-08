#ifndef TETHER_KLIPPER_HOST_KINEMATICS_ROTARY_DELTA_HPP
#define TETHER_KLIPPER_HOST_KINEMATICS_ROTARY_DELTA_HPP

// Rotary delta kinematics — port of upstream
// klippy/kinematics/rotary_delta.py (pinned Klipper commit), including
// the RotaryDeltaCalibration helper used by DELTA_CALIBRATE.

#include <array>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/Rail.hpp"

namespace tether::klipper::motion {
struct StepperKinematics;
}

namespace tether::klipper::host {

class ConfigWrapper;
class Printer;

class RotaryDeltaCalibration {
public:
    RotaryDeltaCalibration(double shoulderRadius, double shoulderHeight,
                           const std::array<double, 3>& angles,
                           const std::array<double, 3>& upperArms,
                           const std::array<double, 3>& lowerArms,
                           const std::array<double, 3>& endstops,
                           const std::array<double, 3>& stepdists);
    ~RotaryDeltaCalibration();
    RotaryDeltaCalibration(const RotaryDeltaCalibration&) = delete;
    RotaryDeltaCalibration& operator=(const RotaryDeltaCalibration&) =
        delete;
    RotaryDeltaCalibration(RotaryDeltaCalibration&& other) noexcept;
    RotaryDeltaCalibration& operator=(RotaryDeltaCalibration&& other) =
        delete;

    /// Upstream elbow_coord(elbow_id, spos).
    std::array<double, 3> elbowCoord(int elbowId, double spos) const;
    /// Upstream actuator_to_cartesian(spos).
    Coord actuatorToCartesian(const std::array<double, 3>& spos) const;
    /// Upstream coordinate_descent_params(is_extended).
    std::pair<std::vector<std::string>, std::map<std::string, double>>
    coordinateDescentParams(bool isExtended) const;
    /// Upstream new_calibration(params).
    RotaryDeltaCalibration newCalibration(
        const std::map<std::string, double>& params) const;
    /// Upstream get_position_from_stable(stable_position).
    Coord getPositionFromStable(const std::array<double, 3>& stablePos)
        const;
    /// Upstream calc_stable_position(coord).
    std::array<double, 3> calcStablePosition(const Coord& coord) const;
    /// Upstream save_state(configfile).
    void saveState(Printer& printer) const;

    double shoulderRadius() const { return shoulderRadius_; }
    double shoulderHeight() const { return shoulderHeight_; }
    const std::array<double, 3>& angles() const { return angles_; }
    const std::array<double, 3>& upperArms() const { return upperArms_; }
    const std::array<double, 3>& lowerArms() const { return lowerArms_; }
    const std::array<double, 3>& endstops() const { return endstops_; }
    const std::array<double, 3>& stepdists() const { return stepdists_; }

private:
    double shoulderRadius_ = 0., shoulderHeight_ = 0.;
    std::array<double, 3> angles_{};
    std::array<double, 3> upperArms_{};
    std::array<double, 3> lowerArms_{};
    std::array<double, 3> endstops_{};
    std::array<double, 3> stepdists_{};
    std::array<motion::StepperKinematics*, 3> sks_{};
    std::array<double, 3> absEndstops_{};
};

class RotaryDeltaKinematics : public Kinematics {
public:
    RotaryDeltaKinematics(ToolHead& toolhead, ConfigWrapper& config);

    std::vector<MCUStepper*> getSteppers() const override;

    Coord calcPosition(const StepperPositions& stepperPositions) override;
    void setPosition(const Coord& newPos,
                     const std::string& homingAxes) override;
    void clearHomingState(const std::string& clearAxes) override;
    Task<void> home(HomingState& homingState) override;
    void checkMove(motion::Move& move) override;
    StatusMap getStatus(double eventtime) override;

    /// Upstream get_calibration.
    const RotaryDeltaCalibration& getCalibration() const
    {
        return *calibration_;
    }

private:
    ToolHead* toolhead_ = nullptr;
    std::vector<std::shared_ptr<GenericPrinterRail>> ownedRails_;
    std::vector<GenericPrinterRail*> rails_;
    std::unique_ptr<RotaryDeltaCalibration> calibration_;

    double maxVelocity_ = 0., maxAccel_ = 0.;
    double maxZVelocity_ = 0.;
    bool needHome_ = true;
    double limitXY2_ = -1.;
    Coord homePosition_ = Coord(3, 0.);
    double maxZ_ = 0., minZ_ = 0., limitZ_ = 0., maxXY2_ = 0.;
    Coord axesMin_, axesMax_;
};

/// Upstream load_kinematics(toolhead, config).
std::unique_ptr<Kinematics> loadRotaryDeltaKinematics(
    ToolHead& toolhead, ConfigWrapper& config);

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_KINEMATICS_ROTARY_DELTA_HPP
