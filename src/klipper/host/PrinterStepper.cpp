/**
 * @file PrinterStepper.cpp
 * @brief KLIPPY-031 — klippy/stepper.py config helpers port.
 */

#include "tether/klipper/host/PrinterStepper.hpp"

#include <cmath>
#include <stdexcept>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"

namespace tether::klipper::host {

double parseGearRatio(ConfigWrapper& config, bool noteValid)
{
    // Upstream getlists('gear_ratio', (), seps=(':', ','), count=2,
    //                   parser=float): missing option -> empty list.
    if (!config.getOr("gear_ratio", std::nullopt, noteValid))
        return 1.;
    auto lists = config.getLists("gear_ratio", {":", ","}, 2, noteValid);
    double result = 1.;
    for (const auto& pair : lists) {
        try {
            result *= std::stod(pair.at(0)) / std::stod(pair.at(1));
        } catch (const std::exception&) {
            throw ConfigError("Unable to parse gear_ratio in section '" +
                              config.getName() + "'");
        }
    }
    return result;
}

std::pair<double, double> parseStepDistance(
    ConfigWrapper& config, std::optional<bool> unitsInRadians,
    bool noteValid)
{
    bool rad;
    if (!unitsInRadians) {
        // Caller doesn't know if units are in radians — infer it.
        auto rd = config.getOr("rotation_distance", std::nullopt, false);
        auto gr = config.getOr("gear_ratio", std::nullopt, false);
        rad = !rd.has_value() && gr.has_value();
    } else {
        rad = *unitsInRadians;
    }
    double rotationDist;
    if (rad) {
        rotationDist = 2. * M_PI;
        // Upstream config.get('gear_ratio') — required in radian mode.
        (void)config.get("gear_ratio", noteValid);
    } else {
        rotationDist = config.getFloat("rotation_distance",
                                       std::nullopt, std::nullopt, 0.,
                                       std::nullopt, noteValid);
    }
    const int64_t microsteps =
        config.getInt("microsteps", 1, std::nullopt, noteValid);
    const int64_t fullSteps =
        config.getIntOr("full_steps_per_rotation", 200, 1, std::nullopt,
                        noteValid)
            .value();
    if (fullSteps % 4)
        throw ConfigError("full_steps_per_rotation invalid in section '" +
                          config.getName() + "'");
    const double gearing = parseGearRatio(config, noteValid);
    return {rotationDist,
            static_cast<double>(fullSteps) * microsteps * gearing};
}

std::shared_ptr<MCUStepper> PrinterStepper(ConfigWrapper& config,
                                           bool unitsInRadians)
{
    Printer* printer = config.getPrinter();
    auto ppins = std::dynamic_pointer_cast<PrinterPins>(
        printer->lookupObject("pins"));
    if (!ppins)
        throw ConfigError("pins object not available");
    const std::string stepPin = config.get("step_pin");
    const PinParams stepParams =
        ppins->lookupPin(stepPin, true, false, std::nullopt);
    const std::string dirPin = config.get("dir_pin");
    const PinParams dirParams =
        ppins->lookupPin(dirPin, true, false, std::nullopt);
    auto [rotationDist, stepsPerRotation] =
        parseStepDistance(config, unitsInRadians, true);
    const auto stepPulseDuration = config.getFloatOr(
        "step_pulse_duration", std::nullopt, 0., 0.001, std::nullopt,
        std::nullopt, true);
    auto stepper = std::make_shared<MCUStepper>(
        config, stepParams, dirParams, rotationDist, stepsPerRotation,
        stepPulseDuration, unitsInRadians);
    // Register with helper modules
    for (const char* mname :
         {"stepper_enable", "force_move", "motion_report"}) {
        auto mod = printer->loadObject(config, mname);
        auto* reg = dynamic_cast<StepperRegistrar*>(mod.get());
        if (!reg)
            throw ConfigError("Module '" + std::string(mname) +
                              "' does not support register_stepper");
        reg->registerStepper(config, stepper.get());
    }
    return stepper;
}

} // namespace tether::klipper::host
