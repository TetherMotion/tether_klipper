#pragma once

/**
 * @file SafeZHome.hpp
 * @brief Host2 port of klippy/extras/safe_z_home.py (KLIPPY-044).
 *
 * [safe_z_home] performs Z homing at fixed XY coordinates and provides
 * an optional z_hop lift.  It wraps the G28 handler: XY axes home
 * normally, then the toolhead moves to home_xy_position before Z homes.
 *
 * Async note: upstream prev_G28 blocks inside the gcode handler; the
 * port's PrinterHoming::cmdG28 runs homing as a detached reactor task,
 * so the post-homing sequence (safe-XY move, Z home, re-hop,
 * move_to_previous) runs in a reactor Task awaiting the per-G28
 * Completion exposed by PrinterHoming::homeDone().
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

    /// Upstream cmd_G28 (registered as the G28 handler).
    void cmdG28(GcodeCommand& gcmd);

    // -- Test/inspection accessors (upstream attribute names) --------------
    double homeX() const { return homeX_; }
    double homeY() const { return homeY_; }
    double zHop() const { return zHop_; }
    double zHopSpeed() const { return zHopSpeed_; }
    double speed() const { return speed_; }
    bool moveToPrevious() const { return moveToPrevious_; }

private:
    /**
     * Post-XY-homing continuation (upstream lines 69-90): awaits the
     * detached homing task started for the XY axes, verifies X/Y are
     * homed, moves to the safe XY position, homes Z, re-hops, and
     * optionally restores the previous XY position.
     */
    Task<void> runZHome(std::shared_ptr<Completion<void>> xyDone);

    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    PrinterHoming* homing_ = nullptr;
    GcodeHandler prevG28_;

    double homeX_ = 0., homeY_ = 0.;
    double zHop_ = 0., zHopSpeed_ = 15., speed_ = 50.;
    bool moveToPrevious_ = false;

    /// Detached post-homing continuations (fire-and-forget, like
    /// ProbeCommandHelper::pendingTasks_).
    std::vector<Task<void>> pendingTasks_;
};

/// Upstream safe_z_home.load_config.
void registerSafeZHomeModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
