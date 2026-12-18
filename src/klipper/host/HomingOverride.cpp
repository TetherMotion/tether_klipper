/**
 * @file HomingOverride.cpp
 * @brief KLIPPY-044 — host port of klippy/extras/homing_override.py.
 */

#include "tether/klipper/host/HomingOverride.hpp"

#include <cctype>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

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

std::vector<std::string> splitLines(const std::string& s)
{
    std::vector<std::string> out;
    size_t pos = 0;
    while (pos <= s.size()) {
        const size_t nl = s.find('\n', pos);
        if (nl == std::string::npos) {
            out.push_back(s.substr(pos));
            break;
        }
        out.push_back(s.substr(pos, nl - pos));
        pos = nl + 1;
    }
    return out;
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
    // Upstream: prev_G28 = gcode.register_command("G28", None) then
    // register_command("G28", self.cmd_G28).  takeCommand returns the
    // previous handler of either kind; the wrapper is async so the
    // gcode stream waits for the override script to finish.
    auto prev = gcode_->takeCommand("G28");
    if (!prev)
        throw ConfigError("G28 command not registered");
    prevG28_ = std::move(*prev);
    gcode_->registerAsyncCommand(
        "G28", [this](GcodeCommand& gcmd) -> Task<void> {
            return cmdG28(gcmd);
        },
        false, std::nullopt);
}

Task<void> HomingOverride::cmdG28(GcodeCommand& gcmd)
{
    if (inScript_) {
        // Was called recursively - invoke the real G28 command.
        co_await invokeCommandHandler(prevG28_, gcmd);
        co_return;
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
        co_await invokeCommandHandler(prevG28_, gcmd);
        co_return;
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
    // Upstream run_script_from_command blocks until the script's
    // commands finish; processCommands returns the batch completion
    // which we await (no gcode mutex — the override may itself run
    // inside a script that already holds it).
    auto rendered = gcodeMacro_->renderMacroTemplate(
        templateName_, {}, gcmd.params(), gcmd.rawParams());
    if (!rendered)
        throw CommandError(rendered.error().message());
    inScript_ = true;
    try {
        Completion<void> done =
            gcode_->processCommands(splitLines(*rendered), false);
        co_await done;
    }
    catch (...) {
        inScript_ = false;
        throw;
    }
    inScript_ = false;
    co_return;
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
