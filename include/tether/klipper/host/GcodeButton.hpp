#pragma once

/**
 * @file GcodeButton.hpp
 * @brief Master 'gcode_button' module — port of klippy/extras/gcode_button.py:
 * [gcode_button <name>] objects that run press_gcode / release_gcode
 * templates on debounced (or ADC) button edges and answer QUERY_BUTTON.
 */

#include <memory>
#include <string>

#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class Buttons;
class ConfigWrapper;
class GcodeCommand;
class GcodeDispatch;
class ModuleRegistry;
class Printer;
class PrinterGCodeMacro;

/**
 * @brief Upstream GCodeButton — one named button bound to gcode scripts.
 * Registered via load_config_prefix for '[gcode_button <name>]'.
 */
class GCodeButton : public PrinterObject {
public:
    explicit GCodeButton(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    /// Upstream get_status: {'state': "PRESSED"|"RELEASED"}.
    StatusMap getStatus(double eventtime) override;

private:
    /// Upstream button_callback(eventtime, state).
    void buttonCallback(double eventtime, int state);

    std::string name_;
    int lastState_ = 0;
    std::string pressTemplate_;
    std::string releaseTemplate_;
    PrinterGCodeMacro* gcodeMacro_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
};

/// Register the 'gcode_button' module (upstream load_config_prefix).
void registerGcodeButtonModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
