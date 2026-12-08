#ifndef TETHER_KLIPPER_HOST_KINEMATICS_KINEMATIC_STEPPER_HPP
#define TETHER_KLIPPER_HOST_KINEMATICS_KINEMATIC_STEPPER_HPP

// Kinematic stepper + carriage model for generic_cartesian kinematics —
// port of upstream klippy/kinematics/kinematic_stepper.py (pinned Klipper
// commit) plus the carriage interface the generic_cartesian carriage
// classes implement.

#include <array>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/PrinterStepper.hpp"
#include "tether/klipper/motion/IterSolve.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class GenericPrinterRail;
class KinematicStepper;

/// Error reporter matching upstream `config.error` / `gcmd.error`
/// callables — implementations throw ConfigError/CommandError.
using KinReportError = std::function<void(const std::string& msg)>;

/**
 * Carriage interface shared by the generic_cartesian carriage classes
 * (upstream generic_cartesian.{MainCarriage,ExtraCarriage,DualCarriage}
 * common surface used by KinematicStepper and the kinematics math).
 */
class GenericCarriage {
public:
    virtual ~GenericCarriage() = default;
    /// Upstream get_name().
    virtual std::string getName() const = 0;
    /// Upstream get_axis() -> 0=x, 1=y, 2=z.
    virtual int getAxis() const = 0;
    /// Upstream get_rail().
    virtual GenericPrinterRail* getRail() const = 0;
    /// Upstream add_stepper(kin_stepper).
    virtual void addStepper(KinematicStepper& kinStepper) = 0;
    /// Upstream is_active (carriages without dual-carriage logic are
    /// always active).
    virtual bool isActive() { return true; }
    /// Upstream get_dual_carriage (nullptr = none).
    virtual GenericCarriage* getDualCarriage() { return nullptr; }
    /// Upstream get_primary_carriage (nullptr = none/not applicable).
    virtual GenericCarriage* getPrimaryCarriage() { return nullptr; }
    /// Upstream get_safe_dist.
    virtual std::optional<double> getSafeDist() const
    {
        return std::nullopt;
    }
};

/// Upstream kinematics.kinematic_stepper.parse_carriages_string.
/// Returns (kin_coeffs[3], referenced carriages).  Throws via
/// @p reportError on parse failures.
std::pair<std::array<double, 3>, std::vector<GenericCarriage*>>
parseCarriagesString(const std::string& carriagesStr,
                     const std::map<std::string, GenericCarriage*>&
                         printerCarriages,
                     const KinReportError& reportError);

/**
 * Upstream kinematics.kinematic_stepper.KinematicStepper — wraps a
 * PrinterStepper (MCUStepper) with a generic-cartesian kinematics
 * transform and its set of referenced carriages.
 */
class KinematicStepper {
public:
    KinematicStepper(ConfigWrapper& config,
                     const std::map<std::string, GenericCarriage*>&
                         printerCarriages);

    /// Upstream get_name(short).
    std::string getName(bool shortName = false) const;
    /// Upstream get_stepper.
    MCUStepper* getStepper() const { return stepper_.get(); }
    /// Shared ownership for GenericPrinterRail::addStepper.
    const std::shared_ptr<MCUStepper>& stepperPtr() const
    {
        return stepper_;
    }
    /// Upstream get_kin_coeffs.
    const std::array<double, 3>& getKinCoeffs() const
    {
        return kinCoeffs_;
    }
    /// Upstream get_active_axes.
    std::vector<int> getActiveAxes() const;
    /// Upstream get_carriages.
    const std::vector<GenericCarriage*>& getCarriages() const
    {
        return carriages_;
    }
    /// Upstream update_kin_coeffs.
    void updateKinCoeffs(const std::array<double, 3>& kinCoeffs);
    /**
     * Upstream update_carriages(carriages_str, printer_carriages,
     * report_error).  @p reportError must be engaged (upstream callers
     * always pass an error callable here).
     */
    void updateCarriages(
        const std::string& carriagesStr,
        const std::map<std::string, GenericCarriage*>& printerCarriages,
        const KinReportError& reportError);
    /// Upstream set_position(coord).
    void setPosition(const Coord& coord);

    /// Upstream self.stepper_sk — the itersolve kinematics object.
    motion::StepperKinematics* stepperKinematics() const
    {
        return stepperSk_;
    }

private:
    std::shared_ptr<MCUStepper> stepper_;
    motion::StepperKinematics* stepperSk_ = nullptr;
    std::array<double, 3> kinCoeffs_ = {0., 0., 0.};
    std::vector<GenericCarriage*> carriages_;
};

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_KINEMATICS_KINEMATIC_STEPPER_HPP
