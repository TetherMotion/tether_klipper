#pragma once

/**
 * @file HomingOverride.hpp
 * @brief Master port of klippy/extras/homing_override.py (KLIPPY-044).
 *
 * [homing_override] replaces G28 with a user gcode_macro template,
 * optionally forcing the toolhead position first (set_position_x/y/z).
 * G28 commands naming only non-override axes pass through to the real
 * homing handler; G28 calls made from inside the override script also
 * pass through (in_script recursion guard).
 */

#include <memory>
#include <optional>
#include <string>

#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/PrinterObject.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class GcodeDispatch;
class ModuleRegistry;
class PrinterGCodeMacro;

class HomingOverride : public PrinterObject {
public:
    explicit HomingOverride(ConfigWrapper& config);

    /// Upstream cmd_G28 — async so the gcode stream waits for the
    /// override script (and any nested real G28) to finish.
    Task<void> cmdG28(GcodeCommand& gcmd);

private:
    Printer* printer_ = nullptr;
    std::optional<double> startPos_[3];
    std::string axes_;  ///< uppercase, e.g. "XYZ"
    PrinterGCodeMacro* gcodeMacro_ = nullptr;
    std::string templateName_;
    bool inScript_ = false;
    GcodeDispatch* gcode_ = nullptr;
    CommandRegistration prevG28_;
};

/// Upstream homing_override.load_config.
void registerHomingOverrideModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
