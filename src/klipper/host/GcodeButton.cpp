// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file GcodeButton.cpp
 * @brief 'gcode_button' module — port of klippy/extras/gcode_button.py
 * (pinned Klipper commit ce7002b): [gcode_button <name>] runs
 * press_gcode/release_gcode templates on button edges.
 */

#include "tether/klipper/host/GcodeButton.hpp"

#include <cctype>
#include <memory>
#include <string>
#include <utility>

#include "tether/klipper/host/Buttons.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMacro.hpp"
#include "tether/klipper/host/Printer.hpp"

namespace tether::klipper::host {

namespace {

/// Upstream config.get_name().split(' ')[-1].
std::string lastNameWord(const std::string& section)
{
    const size_t pos = section.find_last_of(" \t");
    return pos == std::string::npos ? section : section.substr(pos + 1);
}

GcodeDispatch* lookupGcode(Printer& printer)
{
    auto obj = printer.lookupObject("gcode", nullptr);
    return obj ? dynamic_cast<GcodeDispatch*>(obj.get()) : nullptr;
}

bool isBlank(const std::string& s)
{
    for (char c : s) {
        if (!std::isspace(static_cast<unsigned char>(c)))
            return false;
    }
    return true;
}

/// Fire-and-forget gcode.run_script that logs failures the way
/// upstream's button_callback except-branch surfaces them
/// (logging.exception("Script running error")).
Task<void> runScriptLogged(GcodeDispatch* gcode, Printer* printer,
                           std::string script)
{
    try
    {
        co_await gcode->runScript(std::move(script));
    }
    catch (const std::exception& e)
    {
        printer->log(std::string("Script running error: ") + e.what());
    }
    catch (...)
    {
        printer->log("Script running error");
    }
}

} // namespace

GCodeButton::GCodeButton(ConfigWrapper& config)
    : PrinterObject(config.getPrinter()), name_(lastNameWord(config.getName()))
{
    Printer* printer = config.getPrinter();
    const std::string pin = config.get("pin");

    auto buttonsObj = printer->loadObject(config, "buttons");
    auto* buttons = dynamic_cast<Buttons*>(buttonsObj.get());
    if (!buttons)
        throw ConfigError("gcode_button requires the 'buttons' object");

    auto analogRange = config.getFloatListOr("analog_range", std::nullopt,
                                             ",", 2);
    if (!analogRange.has_value()) {
        buttons->registerDebounceButton(
            pin, [this](double eventtime, int state) {
                buttonCallback(eventtime, state);
            },
            config);
    }
    else {
        const double pullup =
            config.getFloatOr("analog_pullup_resistor", 4700.,
                              std::nullopt, std::nullopt, 0.,
                              std::nullopt)
                .value_or(4700.);
        buttons->registerDebounceAdcButton(
            pin, (*analogRange)[0], (*analogRange)[1], pullup,
            [this](double eventtime, int state) {
                buttonCallback(eventtime, state);
            },
            config);
    }

    // Upstream: gcode_macro = printer.load_object(config, 'gcode_macro').
    auto gcmObj = printer->loadObject(config, "gcode_macro");
    gcodeMacro_ = dynamic_cast<PrinterGCodeMacro*>(gcmObj.get());
    if (!gcodeMacro_)
        throw ConfigError("gcode_button requires the 'gcode_macro' object");
    pressTemplate_ = gcodeMacro_->loadTemplate(config, "press_gcode");
    releaseTemplate_ =
        gcodeMacro_->loadTemplate(config, "release_gcode", "");

    gcode_ = lookupGcode(*printer);
    if (!gcode_)
        throw ConfigError("gcode_button requires the 'gcode' object");
    gcode_->registerMuxCommand(
        "QUERY_BUTTON", "BUTTON", name_,
        [this](GcodeCommand& gcmd) {
            gcmd.responder()->respondInfo(
                name_ + ": " +
                (lastState_ ? "PRESSED" : "RELEASED"));
        },
        "Report on the state of a button");
}

void GCodeButton::buttonCallback(double /*eventtime*/, int state)
{
    lastState_ = state;
    const std::string& templateName =
        state ? pressTemplate_ : releaseTemplate_;
    try
    {
        auto rendered =
            gcodeMacro_->renderMacroTemplate(templateName, {}, {}, "");
        if (!rendered)
            throw CommandError(rendered.error().message());
        if (isBlank(*rendered))
            return;
        auto task = runScriptLogged(gcode_, printer_, *rendered);
        task.detach();
    }
    catch (const std::exception& e)
    {
        printer_->log(std::string("Script running error: ") + e.what());
    }
    catch (...)
    {
        printer_->log("Script running error");
    }
}

StatusMap GCodeButton::getStatus(double /*eventtime*/)
{
    StatusMap out;
    out.items["state"] =
        statusString(lastState_ ? "PRESSED" : "RELEASED");
    return out;
}

void registerGcodeButtonModule(ModuleRegistry& registry)
{
    registry.registerModule(
        "gcode_button", ModuleKind::PrefixRequired,
        [](ConfigWrapper& config) {
            return std::make_shared<GCodeButton>(config);
        });
}

} // namespace tether::klipper::host
