#pragma once

/**
 * @file GcodeArcs.hpp
 * @brief Master gcode_arcs — port of klippy/extras/gcode_arcs.py
 * (KLIPPY-047): G2/G3 arc moves segmented into G1 commands, G17/G18/G19
 * plane selection, and the [gcode_arcs] `resolution` config option.
 */

#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

#include <array>

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class GCodeMove;
class GcodeDispatch;
class ModuleRegistry;
class Printer;

/// Upstream gcode_arcs.ArcSupport — 'gcode_arcs' config object.
class GCodeArcs : public PrinterObject {
public:
    explicit GCodeArcs(ConfigWrapper& config);

private:
    /// Upstream ARC_PLANE_*.
    enum class ArcPlane : int {
        X_Y = 0,
        X_Z = 1,
        Y_Z = 2,
    };

    void cmdG2(GcodeCommand& gcmd);
    void cmdG3(GcodeCommand& gcmd);
    void cmdG17(GcodeCommand& gcmd);
    void cmdG18(GcodeCommand& gcmd);
    void cmdG19(GcodeCommand& gcmd);
    void cmdInner(GcodeCommand& gcmd, bool clockwise);

    /// Upstream planArc — approximates the arc with G1 segments issued
    /// directly through gcode_move.cmd_G1.
    void planArc(const std::array<double, 4>& currentPos,
                 const std::array<double, 3>& targetPos,
                 const std::array<double, 2>& offset, bool clockwise,
                 GcodeCommand& gcmd, bool absoluteExtrude,
                 int alphaAxis, int betaAxis, int helicalAxis);

    Printer* printer_ = nullptr;
    double mmPerArcSegment_ = 1.;
    GCodeMove* gcodeMove_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    /// Upstream self.plane — module-local plane state (default XY).
    ArcPlane plane_ = ArcPlane::X_Y;
};

/// Register the 'gcode_arcs' module (upstream load_config).
void registerGcodeArcsModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
