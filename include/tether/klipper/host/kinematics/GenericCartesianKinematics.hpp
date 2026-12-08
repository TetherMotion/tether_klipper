#ifndef TETHER_KLIPPER_HOST_KINEMATICS_GENERIC_CARTESIAN_HPP
#define TETHER_KLIPPER_HOST_KINEMATICS_GENERIC_CARTESIAN_HPP

// Generic cartesian kinematics — port of upstream
// klippy/kinematics/generic_cartesian.py (pinned Klipper commit):
// [carriage ...] / [dual_carriage ...] / [extra_carriage ...] /
// [stepper ...] sections, the SET_STEPPER_CARRIAGES g-code command, and
// pseudo-inverse forward kinematics.  Dual-carriage mode switching uses
// idex_modes.DualCarriages.

#include <array>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/Rail.hpp"
#include "tether/klipper/host/kinematics/KinematicStepper.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class DualCarriages;
class GcodeCommand;
class Printer;

/// Upstream generic_cartesian.VALID_AXES.
inline constexpr const char* kGcValidAxes[] = {"x", "y", "z"};

/// Upstream generic_cartesian.MainCarriage — a [carriage ...] section
/// owning a GenericPrinterRail and an optional paired dual carriage.
class GenericMainCarriage : public GenericCarriage {
public:
    explicit GenericMainCarriage(ConfigWrapper& config);

    std::string getName() const override;
    int getAxis() const override { return axis_; }
    GenericPrinterRail* getRail() const override { return rail_.get(); }
    void addStepper(KinematicStepper& kinStepper) override;
    bool isActive() override;
    GenericCarriage* getDualCarriage() override { return dualCarriage_; }
    void setDualCarriage(GenericCarriage* carriage)
    {
        dualCarriage_ = carriage;
    }

private:
    std::shared_ptr<GenericPrinterRail> rail_;
    std::string axisName_;
    int axis_ = 0;
    GenericCarriage* dualCarriage_ = nullptr;
    Printer* printer_ = nullptr;
};

/// Upstream generic_cartesian.ExtraCarriage — shares its primary
/// carriage's rail but registers its own endstop pin/name.
class GenericExtraCarriage : public GenericCarriage {
public:
    GenericExtraCarriage(
        ConfigWrapper& config,
        const std::map<std::string, GenericCarriage*>& carriages);

    std::string getName() const override { return name_; }
    int getAxis() const override
    {
        return primaryCarriage_->getAxis();
    }
    GenericPrinterRail* getRail() const override
    {
        return primaryCarriage_->getRail();
    }
    void addStepper(KinematicStepper& kinStepper) override;

private:
    std::string name_;
    GenericCarriage* primaryCarriage_ = nullptr;
    std::string endstopPin_;
};

/**
 * Upstream generic_cartesian.DualCarriage — a [dual_carriage ...]
 * section; either paired with a primary carriage (IDEX-style second
 * head) or standalone (its own axis).
 */
class GenericDualCarriage : public GenericCarriage {
public:
    explicit GenericDualCarriage(ConfigWrapper& config);

    std::string getName() const override;
    int getAxis() const override { return axis_; }
    GenericPrinterRail* getRail() const override { return rail_.get(); }
    void addStepper(KinematicStepper& kinStepper) override;
    bool isActive() override;
    GenericCarriage* getDualCarriage() override
    {
        return dualCarriage_ ? dualCarriage_
                             : static_cast<GenericCarriage*>(
                                   primaryCarriage_);
    }
    GenericCarriage* getPrimaryCarriage() override
    {
        return primaryCarriage_;
    }
    std::optional<double> getSafeDist() const override
    {
        return safeDist_;
    }
    void setDualCarriage(GenericCarriage* carriage)
    {
        dualCarriage_ = carriage;
    }
    /// Upstream resolve_primary_carriage(carriages).
    void resolvePrimaryCarriage(
        const std::map<std::string, GenericCarriage*>& carriages);
    const std::optional<std::string>& primaryCarriageName() const
    {
        return primaryCarriageName_;
    }

private:
    std::shared_ptr<GenericPrinterRail> rail_;
    Printer* printer_ = nullptr;
    std::optional<std::string> primaryCarriageName_;
    std::optional<std::string> axisName_;
    std::optional<double> safeDist_;
    int axis_ = 0;
    GenericCarriage* primaryCarriage_ = nullptr;
    GenericCarriage* dualCarriage_ = nullptr;
};

/// Upstream generic_cartesian.GenericCartesianKinematics.
class GenericCartesianKinematics : public Kinematics {
public:
    GenericCartesianKinematics(ToolHead& toolhead, ConfigWrapper& config);

    std::vector<MCUStepper*> getSteppers() const override;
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

    /// Upstream cmd_SET_STEPPER_CARRIAGES.
    void cmdSetStepperCarriages(GcodeCommand& gcmd);

private:
    /// Upstream _load_kinematics.
    void loadKinematics(ConfigWrapper& config);
    /// Upstream _check_carriages_references.
    void checkCarriagesReferences();
    /// Upstream _check_multi_mcu_homing.
    void checkMultiMcuHoming();
    /// Upstream _load_steppers.
    void loadSteppers(ConfigWrapper& config);
    /// Upstream _get_kinematics_coeffs -> (matr, offs).
    std::pair<std::vector<std::array<double, 3>>,
              std::vector<double>>
    getKinematicsCoeffs() const;
    /// Upstream _check_kinematics — throws via the caller's error
    /// channel (config.error at load, gcmd.error in the g-code command).
    void checkKinematics(const KinReportError& reportError) const;
    void checkEndstops(const motion::Move& move);

    ToolHead* toolhead_ = nullptr;
    Printer* printer_ = nullptr;
    std::shared_ptr<DualCarriages> dcModule_;

    std::vector<std::unique_ptr<KinematicStepper>> kinSteppers_;
    /// Upstream self.carriages — primary + dual carriages (no extras),
    /// insertion ordered.
    std::vector<GenericCarriage*> carriages_;
    std::vector<GenericMainCarriage*> primaryCarriages_;
    std::vector<GenericDualCarriage*> dcCarriages_;
    /// Upstream self.all_carriages — every carriage incl. extras.
    std::map<std::string, GenericCarriage*> allCarriages_;
    /// Insertion-ordered view of allCarriages_ (upstream dict order).
    std::vector<GenericCarriage*> allCarriagesOrdered_;
    /// Owning storage, insertion ordered (primary, dual, extra).
    std::vector<std::unique_ptr<GenericCarriage>> carriageStorage_;

    // limits[i] = (low, high); unhomed axes are (1.0, -1.0).
    std::array<std::pair<double, double>, 3> limits_{{
        {1.0, -1.0}, {1.0, -1.0}, {1.0, -1.0}}};
    double maxZVelocity_ = 0., maxZAccel_ = 0.;
};

/// Upstream load_kinematics(toolhead, config).
std::unique_ptr<Kinematics> loadGenericCartesianKinematics(
    ToolHead& toolhead, ConfigWrapper& config);

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_KINEMATICS_GENERIC_CARTESIAN_HPP
