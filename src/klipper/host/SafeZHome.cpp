/**
 * @file SafeZHome.cpp
 * @brief KLIPPY-044 — host port of klippy/extras/safe_z_home.py.
 */

#include "tether/klipper/host/SafeZHome.hpp"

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
    // register_command("G28", self.cmd_G28).  takeCommand removes and
    // returns the previous handler of either kind; the wrapper is an
    // async command so the gcode stream waits for the full sequence.
    auto prev = gcode_->takeCommand("G28");
    if (!prev)
        throw ConfigError("G28 command not registered");
    prevG28_ = std::move(*prev);
    gcode_->registerAsyncCommand(
        "G28", [this](GcodeCommand& gcmd) -> Task<void> {
            return cmdG28(gcmd);
        },
        false, std::nullopt);

    if (config.hasSection("homing_override"))
        throw ConfigError("homing_override and safe_z_homing cannot"
                          " be used simultaneously");
}

Task<void> SafeZHoming::cmdG28(GcodeCommand& gcmd)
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
    if (nx || ny) {
        ParamMap newParams;
        if (nx)
            newParams.set("X", "0");
        if (ny)
            newParams.set("Y", "0");
        auto g28 = gcode_->createGcodeCommand("G28", "G28", newParams);
        co_await invokeCommandHandler(prevG28_, *g28);
    }

    if (!nz)
        co_return;

    // The Z sequence runs after the XY homing has fully completed —
    // upstream prev_G28 blocked inside this handler.
    co_await runZHome();
    co_return;
}

Task<void> SafeZHoming::runZHome()
{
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
    co_await invokeCommandHandler(prevG28_, *g28);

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
