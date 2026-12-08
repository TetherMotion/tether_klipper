#ifndef TETHER_KLIPPER_HOST_RAIL_HPP
#define TETHER_KLIPPER_HOST_RAIL_HPP

// Printer rails — port of upstream klippy/stepper.py GenericPrinterRail,
// LookupRail, and LookupMultiRail (pinned Klipper commit).

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/McuEndstop.hpp"
#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/PrinterObject.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class PrinterPins;
class QueryEndstops;

/// Interface for modules that accept endstop registrations
/// (upstream query_endstops.register_endstop).
class EndstopRegistrar {
public:
    virtual ~EndstopRegistrar() = default;
    virtual void registerEndstop(IEndstop* endstop,
                                 const std::string& name) = 0;
};

/// Upstream homing_info namedtuple.
struct HomingInfo {
    double speed = 0.;
    double positionEndstop = 0.;
    double retractSpeed = 0.;
    double retractDist = 0.;
    bool positiveDir = false;
    double secondHomingSpeed = 0.;
};

class GenericPrinterRail : public PrinterObject {
public:
    GenericPrinterRail(ConfigWrapper& config,
                       bool needPositionMinmax = true,
                       std::optional<double> defaultPositionEndstop =
                           std::nullopt,
                       bool unitsInRadians = false);

    /// Upstream get_name(short).
    std::string getName(bool shortName = false) const;
    const std::string& name() const { return name_; }

    /// Upstream get_range -> (position_min, position_max).
    std::pair<double, double> getRange() const
    {
        return {positionMin_, positionMax_};
    }
    double positionMin() const { return positionMin_; }
    double positionMax() const { return positionMax_; }
    double positionEndstop() const { return positionEndstop_; }

    /// Upstream get_homing_info.
    HomingInfo getHomingInfo() const { return homingInfo_; }

    /// Upstream get_steppers / get_endstops.
    std::vector<MCUStepper*> getSteppers() const { return steppers_; }
    const std::vector<std::pair<IEndstop*, std::string>>& getEndstops()
        const
    {
        return endstops_;
    }

    /**
     * Upstream add_stepper(stepper, endstop_pin, endstop_name).
     * @p stepper shared_ptr is retained for the rail's lifetime.
     */
    void addStepper(std::shared_ptr<MCUStepper> stepper,
                    std::optional<std::string> endstopPin = std::nullopt,
                    std::optional<std::string> endstopName = std::nullopt);
    /// Upstream add_stepper_from_config.
    void addStepperFromConfig(ConfigWrapper& config);

    /// Upstream setup_itersolve for all steppers (Cartesian axis letter).
    void setupItersolveCartesian(char axis);
    /// Upstream set_trapq / set_position for all steppers.
    void setTrapq(motion::TrapQ* trapq);
    void setPosition(double x, double y, double z);

    // -- First-stepper delegation (upstream instance attribute aliasing) ------
    double getCommandedPosition() const;
    double calcPositionFromCoord(double x, double y, double z) const;
    bool unitsInRadians() const { return stepperUnitsInRadians_; }

private:
    /// Upstream lookup_endstop.
    IEndstop* lookupEndstop(const std::string& endstopPin,
                              const std::string& name);

    Printer* printer_ = nullptr;
    std::string name_;
    bool stepperUnitsInRadians_ = false;
    std::string endstopPin_;
    EndstopRegistrar* queryEndstops_ = nullptr;

    std::vector<std::shared_ptr<MCUStepper>> ownedSteppers_;
    std::vector<MCUStepper*> steppers_;
    std::vector<std::pair<IEndstop*, std::string>> endstops_;

    struct EndstopEntry {
        std::shared_ptr<PrinterObject> owner;
        IEndstop* endstop = nullptr;
        int invert = 0;
        int pullup = 0;
    };
    std::map<std::string, EndstopEntry> endstopMap_;

    double positionEndstop_ = 0., positionMin_ = 0., positionMax_ = 0.;
    HomingInfo homingInfo_;
};

/// Upstream LookupRail.
std::shared_ptr<GenericPrinterRail> LookupRail(
    ConfigWrapper& config, bool needPositionMinmax = true,
    std::optional<double> defaultPositionEndstop = std::nullopt,
    bool unitsInRadians = false);

/// Upstream LookupMultiRail: primary section plus [name1], [name2], ...
/// while such sections exist.
std::shared_ptr<GenericPrinterRail> LookupMultiRail(
    ConfigWrapper& config, bool needPositionMinmax = true,
    std::optional<double> defaultPositionEndstop = std::nullopt,
    bool unitsInRadians = false);

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_RAIL_HPP
