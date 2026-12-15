/**
 * @file Rail.cpp
 * @brief KLIPPY-031 — klippy/stepper.py rail helpers port.
 */

#include "tether/klipper/host/Rail.hpp"

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/PrinterStepper.hpp"

namespace tether::klipper::host {

namespace {

/// Shared tail of upstream get_name(short) for rails and steppers.
std::string shortName(const std::string& name)
{
    if (name.rfind("stepper", 0) == 0)
        return name.size() > 8 ? name.substr(8) : "";
    const auto pos = name.find_last_of(' ');
    return pos == std::string::npos ? name : name.substr(pos + 1);
}

double getFloatOrValue(ConfigWrapper& config, const char* option,
                       double fallback)
{
    return config.getFloatOr(option, fallback).value_or(fallback);
}

} // namespace

// ---------------------------------------------------------------------------
// GenericPrinterRail
// ---------------------------------------------------------------------------

GenericPrinterRail::GenericPrinterRail(
    ConfigWrapper& config, bool needPositionMinmax,
    std::optional<double> defaultPositionEndstop, bool unitsInRadians)
    : PrinterObject(config.getPrinter())
    , printer_(config.getPrinter())
    , name_(config.getName())
    , stepperUnitsInRadians_(unitsInRadians)
    , endstopPin_(config.get("endstop_pin"))
{
    // Primary endstop position (upstream hasattr check: MCU_endstop has
    // no get_position_endstop, so the config value is always used).
    // Upstream resolves the endstop before reading position_endstop.
    auto qe = printer_->loadObject(config, "query_endstops");
    queryEndstops_ = dynamic_cast<EndstopRegistrar*>(qe.get());
    if (!queryEndstops_)
        throw ConfigError("query_endstops object has unexpected type");
    (void)lookupEndstop(endstopPin_, name_);

    if (defaultPositionEndstop)
        positionEndstop_ = config.getFloatOr("position_endstop",
                                             *defaultPositionEndstop)
                               .value();
    else
        positionEndstop_ = config.getFloat("position_endstop");

    // Axis range
    if (needPositionMinmax) {
        positionMin_ = getFloatOrValue(config, "position_min", 0.);
        positionMax_ = config.getFloat(
            "position_max", std::nullopt, std::nullopt, positionMin_,
            std::nullopt, true);
    } else {
        positionMin_ = 0.;
        positionMax_ = positionEndstop_;
    }
    if (positionEndstop_ < positionMin_ ||
        positionEndstop_ > positionMax_)
        throw ConfigError(
            "position_endstop in section '" + name_ +
            "' must be between position_min and position_max");

    // Homing mechanics
    homingInfo_.speed = config.getFloatOr(
                            "homing_speed", 5.0, std::nullopt, std::nullopt,
                            0., std::nullopt, true)
                            .value();
    // Upstream get_homing_info() reports position_endstop; kinematics
    // (delta abs_endstops/max_z, cartesian homePos) depend on it.
    homingInfo_.positionEndstop = positionEndstop_;
    homingInfo_.secondHomingSpeed = config.getFloatOr(
                                        "second_homing_speed",
                                        homingInfo_.speed / 2.,
                                        std::nullopt, std::nullopt, 0.,
                                        std::nullopt, true)
                                        .value();
    homingInfo_.retractSpeed = config.getFloatOr(
                                   "homing_retract_speed",
                                   homingInfo_.speed, std::nullopt,
                                   std::nullopt, 0., std::nullopt, true)
                                   .value();
    homingInfo_.retractDist = config.getFloatOr(
                                  "homing_retract_dist", 5., 0.,
                                  std::nullopt, std::nullopt, std::nullopt,
                                  true)
                                  .value();
    auto positiveDir =
        config.getBoolOr("homing_positive_dir", std::nullopt, true);
    if (!positiveDir) {
        const double axisLen = positionMax_ - positionMin_;
        if (positionEndstop_ <= positionMin_ + axisLen / 4.)
            positiveDir = false;
        else if (positionEndstop_ >= positionMax_ - axisLen / 4.)
            positiveDir = true;
        else
            throw ConfigError(
                "Unable to infer homing_positive_dir in section '" + name_ +
                "'");
        // Upstream re-reads with the inferred default (records access).
        (void)config.getBoolOr("homing_positive_dir", *positiveDir, true);
    } else if ((*positiveDir && positionEndstop_ == positionMin_) ||
               (!*positiveDir && positionEndstop_ == positionMax_)) {
        throw ConfigError("Invalid homing_positive_dir / "
                          "position_endstop in '" +
                          name_ + "'");
    }
    homingInfo_.positiveDir = *positiveDir;
}

std::string GenericPrinterRail::getName(bool shortName) const
{
    return shortName ? tether::klipper::host::shortName(name_) : name_;
}

IEndstop* GenericPrinterRail::lookupEndstop(const std::string& endstopPin,
                                              const std::string& name)
{
    auto ppins = std::dynamic_pointer_cast<PrinterPins>(
        printer_->lookupObject("pins"));
    if (!ppins)
        throw ConfigError("pins object not available");
    const PinParams pinParams =
        ppins->parsePin(endstopPin, true, true);
    // Normalize pin name
    const std::string pinName =
        pinParams.chipName + ":" + pinParams.pin;
    auto it = endstopMap_.find(pinName);
    if (it == endstopMap_.end()) {
        // New endstop, register it
        auto obj = ppins->setupPin("endstop", endstopPin);
        auto* iendstop = dynamic_cast<IEndstop*>(obj.get());
        if (!iendstop)
            throw ConfigError("setup_pin('endstop') returned unexpected "
                              "object type");
        endstopMap_[pinName] = EndstopEntry{obj, iendstop,
                                            pinParams.invert,
                                            pinParams.pullup};
        endstops_.push_back({iendstop, name});
        queryEndstops_->registerEndstop(iendstop, name);
        return iendstop;
    }
    const EndstopEntry& entry = it->second;
    if (pinParams.invert != entry.invert ||
        pinParams.pullup != entry.pullup)
        throw ConfigError("Printer rail " + getName() +
                          " shared endstop pin " + pinName +
                          " must specify the same pullup/invert settings");
    return entry.endstop;
}

void GenericPrinterRail::addStepper(
    std::shared_ptr<MCUStepper> stepper,
    std::optional<std::string> endstopPin,
    std::optional<std::string> endstopName)
{
    ownedSteppers_.push_back(stepper);
    steppers_.push_back(stepper.get());
    IEndstop* mcuEndstop;
    if (endstopPin)
        mcuEndstop = lookupEndstop(*endstopPin,
                                   endstopName.value_or(
                                       stepper->getNameShort()));
    else
        mcuEndstop = lookupEndstop(endstopPin_, name_);
    mcuEndstop->addStepper(stepper.get());
}

void GenericPrinterRail::addStepperFromConfig(ConfigWrapper& config)
{
    auto stepper = PrinterStepper(config, stepperUnitsInRadians_);
    addStepper(stepper, config.getOr("endstop_pin", std::nullopt, true));
}

void GenericPrinterRail::setupItersolveCartesian(char axis)
{
    for (auto* s : steppers_)
        s->setupItersolveCartesian(axis);
}

void GenericPrinterRail::setTrapq(motion::TrapQ* trapq)
{
    for (auto* s : steppers_)
        s->setTrapq(trapq);
}

void GenericPrinterRail::setPosition(double x, double y, double z)
{
    for (auto* s : steppers_)
        s->setPosition(x, y, z);
}

double GenericPrinterRail::getCommandedPosition() const
{
    if (steppers_.empty())
        throw ConfigError("rail '" + name_ + "' has no steppers");
    return steppers_.front()->getCommandedPosition();
}

double GenericPrinterRail::calcPositionFromCoord(double x, double y,
                                               double z) const
{
    if (steppers_.empty())
        throw ConfigError("rail '" + name_ + "' has no steppers");
    return steppers_.front()->calcPositionFromCoord(x, y, z);
}

// ---------------------------------------------------------------------------
// LookupRail / LookupMultiRail
// ---------------------------------------------------------------------------

std::shared_ptr<GenericPrinterRail> LookupRail(
    ConfigWrapper& config, bool needPositionMinmax,
    std::optional<double> defaultPositionEndstop, bool unitsInRadians)
{
    auto rail = std::make_shared<GenericPrinterRail>(
        config, needPositionMinmax, defaultPositionEndstop,
        unitsInRadians);
    rail->addStepperFromConfig(config);
    return rail;
}

std::shared_ptr<GenericPrinterRail> LookupMultiRail(
    ConfigWrapper& config, bool needPositionMinmax,
    std::optional<double> defaultPositionEndstop, bool unitsInRadians)
{
    auto rail = LookupRail(config, needPositionMinmax,
                           defaultPositionEndstop, unitsInRadians);
    for (int i = 1; i < 99; ++i) {
        const std::string suffixed = rail->name() + std::to_string(i);
        if (!config.hasSection(suffixed))
            break;
        ConfigWrapper sub = config.getSection(suffixed);
        rail->addStepperFromConfig(sub);
    }
    return rail;
}

} // namespace tether::klipper::host
