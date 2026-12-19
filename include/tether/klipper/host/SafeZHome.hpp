#pragma once

/**
 * @file SafeZHome.hpp
 * @brief Master port of klippy/extras/safe_z_home.py (KLIPPY-044).
 *
 * [safe_z_home] performs Z homing at fixed XY coordinates and provides
 * an optional z_hop lift.  It wraps the G28 handler: XY axes home
 * normally, then the toolhead moves to home_xy_position before Z homes.
 *
 * Async note: upstream prev_G28 and the whole cmd_G28 sequence block
 * inside the gcode handler.  The port registers G28 as an async
 * command and awaits the previous (real) handler plus each
 * continuation, so the gcode stream waits for the full safe-Z-home
 * sequence exactly as upstream does.
 */

#include <memory>
#include <string>
#include <vector>

#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/ReactorTask.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class ModuleRegistry;
class PrinterHoming;
class ToolHead;

class SafeZHoming : public PrinterObject {
public:
    explicit SafeZHoming(ConfigWrapper& config);

    /// Upstream cmd_G28 (registered as the async G28 handler).
    Task<void> cmdG28(GcodeCommand& gcmd);

    // -- Test/inspection accessors (upstream attribute names) --------------
    double homeX() const { return homeX_; }
    double homeY() const { return homeY_; }
    double zHop() const { return zHop_; }
    double zHopSpeed() const { return zHopSpeed_; }
    double speed() const { return speed_; }
    bool moveToPrevious() const { return moveToPrevious_; }

private:
    /**
     * Post-XY-homing continuation (upstream lines 69-90): verifies
     * X/Y are homed, moves to the safe XY position, homes Z, re-hops,
     * and optionally restores the previous XY position.  Runs inside
     * cmdG28's coroutine after the XY axes have finished homing.
     */
    Task<void> runZHome();

    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    PrinterHoming* homing_ = nullptr;
    CommandRegistration prevG28_;

    double homeX_ = 0., homeY_ = 0.;
    double zHop_ = 0., zHopSpeed_ = 15., speed_ = 50.;
    bool moveToPrevious_ = false;
};

/// Upstream safe_z_home.load_config.
void registerSafeZHomeModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
