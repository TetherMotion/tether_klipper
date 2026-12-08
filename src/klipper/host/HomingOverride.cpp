/**
 * @file HomingOverride.cpp
 * @brief KLIPPY-044 — host port of klippy/extras/homing_override.py.
 */

#include "tether/klipper/host/HomingOverride.hpp"

#include <cctype>
#include <memory>
#include <stdexcept>
#include <string>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMacro.hpp"
#include "tether/klipper/host/Homing.hpp"
#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/ToolHead.hpp"

namespace tether::klipper::host {
namespace {

ToolHead* lookupToolHeadObj(Printer& printer)
{
    auto obj = printer.lookupObject("toolhead", nullptr);
    return obj ? dynamic_cast<ToolHead*>(obj.get()) : nullptr;
}

GcodeDispatch* lookupGcodeObj(Printer& printer)
{
    auto obj = printer.lookupObject("gcode", nullptr);
    return obj ? dynamic_cast<GcodeDispatch*>(obj.get()) : nullptr;
}

std::string toUpper(std::string s)
{
    for (char& c : s)
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return s;
}

} // namespace

HomingOverride::HomingOverride(ConfigWrapper& config)
    : PrinterObject(config.getPrinter()), printer_(config.getPrinter())
{
    // Upstream: [config.getfloat('set_position_' + a, None) for a in 'xyz']
    for (int i = 0; i < 3; ++i)
        startPos_[i] = config.getFloatOr(
            "set_position_" + std::string(1, "xyz"[i]), std::nullopt,
            std::nullopt, std::nullopt, std::nullopt, std::nullopt, true);
    axes_ = toUpper(config.getOr("axes", "XYZ", true).value());

    // Upstream printer.load_object(config, 'gcode_macro').
    auto gcodeMacroObj = printer_->loadObject(config, "gcode_macro");
    gcodeMacro_ = dynamic_cast<PrinterGCodeMacro*>(gcodeMacroObj.get());
    if (!gcodeMacro_)
        throw ConfigError("gcode_macro object not available");
    templateName_ = gcodeMacro_->loadTemplate(config, "gcode");

    // Upstream printer.load_object(config, 'homing').
    printer_->loadObject(config, "homing");

    gcode_ = lookupGcodeObj(*printer_);
    if (!gcode_)
        throw ConfigError("gcode object not available");
    prevG28_ = gcode_->registerCommand("G28", GcodeHandler{});
    if (!prevG28_)
        throw ConfigError("G28 command not registered");
    gcode_->registerCommand(
        "G28", [this](GcodeCommand& gcmd) { cmdG28(gcmd); },
        false, std::nullopt);
}

void HomingOverride::cmdG28(GcodeCommand& gcmd)
{
    if (inScript_) {
        // Was called recursively - invoke the real G28 command.
        prevG28_(gcmd);
        return;
    }

    // If no axis is given as parameter we assume the override.
    bool noAxis = true;
    for (char axis : {'X', 'Y', 'Z'}) {
        if (gcmd.params().find(std::string(1, axis)) != nullptr) {
            noAxis = false;
            break;
        }
    }

    bool override = noAxis;
    if (!override) {
        // Check if we home an axis which needs the override.
        for (char axis : axes_) {
            if (gcmd.params().find(std::string(1, axis)) != nullptr) {
                override = true;
                break;
            }
        }
    }

    if (!override) {
        prevG28_(gcmd);
        return;
    }

    // Calculate forced position (if configured).
    ToolHead* toolhead = lookupToolHeadObj(*printer_);
    if (!toolhead)
        throw CommandError("toolhead object not available");
    Coord pos = toolhead->getPosition();
    std::string homingAxes;
    for (int axis = 0; axis < 3; ++axis) {
        if (startPos_[axis].has_value()) {
            pos[axis] = *startPos_[axis];
            homingAxes += static_cast<char>('x' + axis);
        }
    }
    toolhead->setPosition(pos, homingAxes);

    // Perform homing: run the template with the command's params.
    auto rendered = gcodeMacro_->renderMacroTemplate(
        templateName_, {}, gcmd.params(), gcmd.rawParams());
    if (!rendered)
        throw CommandError(rendered.error().message());
    inScript_ = true;
    try {
        gcode_->runScriptFromCommand(*rendered);
    }
    catch (...) {
        inScript_ = false;
        throw;
    }
    inScript_ = false;
}

void registerHomingOverrideModule(ModuleRegistry& registry)
{
    registry.registerModule(
        "homing_override", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<HomingOverride>(config);
        });
}

} // namespace tether::klipper::host
