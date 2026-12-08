/**
 * @file SafeZHome.cpp
 * @brief KLIPPY-044 — host port of klippy/extras/safe_z_home.py.
 */

#include "tether/klipper/host/SafeZHome.hpp"

#include <format>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Homing.hpp"
#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/ManualProbe.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/StatusTypes.hpp"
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

ToolHead* requireToolHead(Printer& printer)
{
    ToolHead* th = lookupToolHeadObj(printer);
    if (!th)
        throw CommandError("toolhead object not available");
    return th;
}

/// Extract the 'homed_axes' string from a kinematics get_status() map
/// (upstream kin_status['homed_axes']).
std::string homedAxesString(Kinematics& kin, double eventtime)
{
    StatusMap st = kin.getStatus(eventtime);
    auto it = st.items.find("homed_axes");
    if (it == st.items.end())
        return {};
    if (const auto* s = std::get_if<std::string>(&it->second.data))
        return *s;
    return {};
}

std::string trimCopy(const std::string& s)
{
    const size_t b = s.find_first_not_of(" \t\n\r\f\v");
    if (b == std::string::npos)
        return {};
    const size_t e = s.find_last_not_of(" \t\n\r\f\v");
    return s.substr(b, e - b + 1);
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

/// Report an async command failure the way GcodeDispatch does for a
/// synchronous CommandError (same mapping as BedLeveling.cpp).
void reportAsyncCommandError(Printer& printer, GcodeDispatch& gcode,
                             const std::string& msg)
{
    printer.log(msg);
    const std::string stripped = trimCopy(msg);
    const auto lines = splitLines(stripped);
    if (lines.size() > 1) {
        std::string joined;
        for (size_t i = 0; i < lines.size(); ++i) {
            if (i)
                joined += '\n';
            joined += lines[i];
        }
        gcode.respondInfo(joined, false);
    }
    gcode.respondRaw("!! " + (lines.empty() ? std::string() : lines.front()));
    printer.sendEvent("gcode:command_error");
}

void reportAsyncInternalError(Printer& printer, GcodeDispatch& gcode,
                              const std::string& cmdName,
                              const std::string& msg)
{
    const std::string full =
        "Internal error on command:\"" + cmdName + "\"";
    printer.log(full);
    printer.invokeShutdown(full);
    printer.log(msg);
    reportAsyncCommandError(printer, gcode, msg);
}

/// Await @p task inside a fire-and-forget reactor Task, mapping
/// exceptions onto the synchronous-dispatcher error paths.
Task<void> runGuarded(Task<void> task, Printer& printer,
                      GcodeDispatch& gcode, std::string cmdName)
{
    try
    {
        co_await task;
        co_return;
    }
    catch (const CommandError& e)
    {
        reportAsyncCommandError(printer, gcode, e.what());
        co_return;
    }
    catch (const std::exception& e)
    {
        reportAsyncInternalError(printer, gcode, cmdName, e.what());
        co_return;
    }
}

} // namespace

SafeZHoming::SafeZHoming(ConfigWrapper& config)
    : PrinterObject(config.getPrinter()), printer_(config.getPrinter())
{
    const auto homePos =
        config.getFloatList("home_xy_position", ",", 2, true);
    homeX_ = homePos[0];
    homeY_ = homePos[1];
    zHop_ = config.getFloatOr("z_hop", 0.0, std::nullopt, std::nullopt,
                              std::nullopt, std::nullopt, true).value();
    zHopSpeed_ = config.getFloatOr("z_hop_speed", 15.0, std::nullopt,
                                   std::nullopt, 0., std::nullopt,
                                   true).value();
    auto zconfig = lookupZEndstopConfig(config);
    if (!zconfig)
        throw ConfigError("Missing Z endstop config for safe_z_homing");
    // Upstream reads position_max (note_valid=False) — validates the
    // option exists/parses; the value itself is unused upstream too.
    (void)zconfig->getFloat("position_max", std::nullopt, std::nullopt,
                            std::nullopt, std::nullopt, false);
    speed_ = config.getFloatOr("speed", 50.0, std::nullopt, std::nullopt,
                               0., std::nullopt, true).value();
    moveToPrevious_ = config.getBoolOr("move_to_previous", false,
                                       true).value();

    // Upstream printer.load_object(config, 'homing') then wraps G28.
    auto homingObj = printer_->loadObject(config, "homing");
    homing_ = dynamic_cast<PrinterHoming*>(homingObj.get());
    if (!homing_)
        throw ConfigError("homing object not available");
    gcode_ = lookupGcodeObj(*printer_);
    if (!gcode_)
        throw ConfigError("gcode object not available");

    // Upstream: prev_G28 = gcode.register_command("G28", None) then
    // register_command("G28", self.cmd_G28).  An empty handler
    // unregisters and returns the previous handler.
    prevG28_ = gcode_->registerCommand("G28", GcodeHandler{});
    if (!prevG28_)
        throw ConfigError("G28 command not registered");
    gcode_->registerCommand(
        "G28", [this](GcodeCommand& gcmd) { cmdG28(gcmd); },
        false, std::nullopt);

    if (config.hasSection("homing_override"))
        throw ConfigError("homing_override and safe_z_homing cannot"
                          " be used simultaneously");
}

void SafeZHoming::cmdG28(GcodeCommand& gcmd)
{
    ToolHead* toolhead = requireToolHead(*printer_);
    const double curtime = printer_->reactor().monotonic();

    // -- Perform Z Hop if necessary (upstream lines 33-50) ---------------
    if (zHop_ != 0.0) {
        const std::string homed =
            homedAxesString(*toolhead->getKinematics(), curtime);
        Coord pos = toolhead->getPosition();
        if (homed.find('z') == std::string::npos) {
            // Z not homed: mark it homed at z=0, lift to z_hop, then
            // clear the homing state again (upstream order).
            pos[2] = 0.;
            toolhead->setPosition(pos, "z");
            toolhead->manualMove({std::nullopt, std::nullopt, zHop_},
                                 zHopSpeed_);
            toolhead->getKinematics()->clearHomingState("z");
        }
        else if (pos[2] < zHop_) {
            // Z homed but below z_hop: lift to z_hop.
            toolhead->manualMove({std::nullopt, std::nullopt, zHop_},
                                 zHopSpeed_);
        }
    }

    // -- Determine which axes we need to home ------------------------------
    const bool needX = gcmd.params().find("X") != nullptr;
    const bool needY = gcmd.params().find("Y") != nullptr;
    const bool needZ = gcmd.params().find("Z") != nullptr;
    const bool anyAxis = needX || needY || needZ;
    const bool nx = anyAxis ? needX : true;
    const bool ny = anyAxis ? needY : true;
    const bool nz = anyAxis ? needZ : true;

    // -- Home XY axes if necessary ----------------------------------------
    std::shared_ptr<Completion<void>> xyDone;
    if (nx || ny) {
        ParamMap newParams;
        if (nx)
            newParams.set("X", "0");
        if (ny)
            newParams.set("Y", "0");
        auto g28 = gcode_->createGcodeCommand("G28", "G28", newParams);
        prevG28_(*g28);
        xyDone = homing_->homeDone();
    }

    if (!nz)
        return;

    // The Z sequence must run after the (detached) XY homing finishes —
    // upstream prev_G28 blocked inside this handler.
    pendingTasks_.push_back(runGuarded(
        runZHome(std::move(xyDone)), *printer_, *gcode_, "G28"));
}

Task<void> SafeZHoming::runZHome(
    std::shared_ptr<Completion<void>> xyDone)
{
    // Wait for the XY homing kicked off in cmdG28 (null when the
    // command named only Z — X/Y must already be homed).
    if (xyDone)
        co_await *xyDone;

    ToolHead* toolhead = requireToolHead(*printer_);

    // -- Home Z axis if necessary -----------------------------------------
    // Throw an error if X or Y are not homed (upstream gcmd.error).
    const std::string homed = homedAxesString(
        *toolhead->getKinematics(), printer_->reactor().monotonic());
    if (homed.find('x') == std::string::npos ||
        homed.find('y') == std::string::npos)
        throw CommandError("Must home X and Y axes first");

    // Move to safe XY homing position (upstream 2-element coord list
    // sets X and Y only).
    const Coord prevpos = toolhead->getPosition();
    toolhead->manualMove({homeX_, homeY_}, speed_);

    // Home Z via the wrapped (real) G28 handler.
    ParamMap zParams;
    zParams.set("Z", "0");
    auto g28 = gcode_->createGcodeCommand("G28", "G28", zParams);
    prevG28_(*g28);
    if (auto zDone = homing_->homeDone())
        co_await *zDone;

    // Perform Z Hop again for pressure-based probes.
    if (zHop_ != 0.0) {
        const Coord pos = toolhead->getPosition();
        if (pos[2] < zHop_)
            toolhead->manualMove({std::nullopt, std::nullopt, zHop_},
                                 zHopSpeed_);
    }

    // Move XY back to previous positions.
    if (moveToPrevious_)
        toolhead->manualMove({prevpos[0], prevpos[1]}, speed_);

    co_return;
}

void registerSafeZHomeModule(ModuleRegistry& registry)
{
    registry.registerModule(
        "safe_z_home", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<SafeZHoming>(config);
        });
}

} // namespace tether::klipper::host
