// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file Respond.cpp
 * @brief 'respond' module — port of klippy/extras/respond.py (pinned
 * Klipper commit ce7002b): M118 and RESPOND gcode commands.
 */

#include "tether/klipper/host/Respond.hpp"

#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Printer.hpp"

namespace tether::klipper::host {

namespace {

GcodeDispatch* lookupGcode(Printer& printer)
{
    auto obj = printer.lookupObject("gcode", nullptr);
    return obj ? dynamic_cast<GcodeDispatch*>(obj.get()) : nullptr;
}

/// Upstream respond_types: TYPE name -> prefix.
const std::vector<std::pair<std::string, std::string>> kRespondTypes = {
    {"echo", "echo:"}, {"command", "//"}, {"error", "!!"}};

/// Upstream respond_types_no_space.
const std::vector<std::pair<std::string, std::string>> kRespondTypesNoSpace = {
    {"echo_no_space", "echo:"}};

std::string lowerAscii(std::string s)
{
    for (char& c : s) {
        if (c >= 'A' && c <= 'Z')
            c = static_cast<char>(c - 'A' + 'a');
    }
    return s;
}

} // namespace

PrinterRespond::PrinterRespond(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    // Upstream: getchoice('default_type', respond_types, 'echo') then
    // get('default_prefix', <that prefix>).
    auto defType = config.getChoiceOr<std::string, std::string>(
        "default_type", kRespondTypes, "echo");
    std::string prefix = defType.value_or("echo:");
    defaultPrefix_ =
        config.getOr("default_prefix", prefix).value_or(prefix);

    auto* gcode = lookupGcode(*config.getPrinter());
    if (!gcode)
        throw ConfigError("gcode object not available");
    // Upstream register_command(..., when_not_ready=True).
    gcode->registerCommand(
        "M118", [this](GcodeCommand& g) { cmdM118(g); },
        true, "Echo the raw command parameters");
    gcode->registerCommand(
        "RESPOND", [this](GcodeCommand& g) { cmdRespond(g); },
        true, "Echo the message prepended with a prefix");
}

void PrinterRespond::cmdM118(GcodeCommand& gcmd)
{
    gcmd.responder()->respondRaw(defaultPrefix_ + " " +
                                 gcmd.rawParams());
}

void PrinterRespond::cmdRespond(GcodeCommand& gcmd)
{
    bool noSpace = false;
    std::string prefix = defaultPrefix_;
    if (const std::string* respondType = gcmd.params().find("TYPE")) {
        std::string type = lowerAscii(*respondType);
        bool matched = false;
        for (const auto& [name, pfx] : kRespondTypes) {
            if (type == name) {
                prefix = pfx;
                matched = true;
                break;
            }
        }
        if (!matched) {
            for (const auto& [name, pfx] : kRespondTypesNoSpace) {
                if (type == name) {
                    prefix = pfx;
                    noSpace = true;
                    matched = true;
                    break;
                }
            }
        }
        if (!matched)
            throw CommandError(
                "RESPOND TYPE '" + type + "' is invalid. Must be one"
                " of 'echo', 'command', or 'error'");
    }
    prefix = gcmd.get("PREFIX", prefix);
    const std::string msg = gcmd.get("MSG", "");
    if (noSpace)
        gcmd.responder()->respondRaw(prefix + msg);
    else
        gcmd.responder()->respondRaw(prefix + " " + msg);
}

void registerRespondModule(ModuleRegistry& registry)
{
    registry.registerModule(
        "respond", ModuleKind::Singleton,
        [](ConfigWrapper& config) {
            return std::make_shared<PrinterRespond>(config);
        });
}

} // namespace tether::klipper::host
