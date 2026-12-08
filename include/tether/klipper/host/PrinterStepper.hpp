#ifndef TETHER_KLIPPER_HOST_PRINTER_STEPPER_HPP
#define TETHER_KLIPPER_HOST_PRINTER_STEPPER_HPP

// Config-level stepper construction — port of upstream klippy/stepper.py
// PrinterStepper / parse_step_distance / parse_gear_ratio helpers.

#include <memory>
#include <optional>
#include <string>
#include <utility>

#include "tether/klipper/host/ConfigWrapper.hpp"

namespace tether::klipper::host {

class MCUStepper;
class ConfigWrapper;

/// Interface implemented by helper modules that consume steppers
/// (upstream m.register_stepper(config, mcu_stepper)).
class StepperRegistrar {
public:
    virtual ~StepperRegistrar() = default;
    virtual void registerStepper(ConfigWrapper& config,
                                 MCUStepper* stepper) = 0;
};

/// Upstream parse_gear_ratio.
double parseGearRatio(ConfigWrapper& config, bool noteValid);

/**
 * Upstream parse_step_distance. `unitsInRadians` disengaged models
 * upstream None (infer from rotation_distance/gear_ratio presence).
 * Returns (rotation_distance, steps_per_rotation).
 */
std::pair<double, double> parseStepDistance(
    ConfigWrapper& config, std::optional<bool> unitsInRadians,
    bool noteValid);

/**
 * Upstream PrinterStepper(config, units_in_radians): build an MCUStepper
 * from a config section and register it with the stepper_enable /
 * force_move / motion_report support modules. The returned shared_ptr
 * must be kept alive by the caller (rails hold it).
 */
std::shared_ptr<MCUStepper> PrinterStepper(ConfigWrapper& config,
                                           bool unitsInRadians = false);

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_PRINTER_STEPPER_HPP
