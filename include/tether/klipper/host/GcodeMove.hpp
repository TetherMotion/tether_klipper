#pragma once

/**
 * @file GcodeMove.hpp
 * @brief KLIPPY-034 — host port of klippy/extras/gcode_move.py: the
 *        `gcode_move` object owning g-code coordinate state
 *        (G0/G1/G20/G21/G90/G91/G92/M82/M83/M104-adjacent M220/M221,
 *        SET_GCODE_OFFSET, SAVE/RESTORE_GCODE_STATE, M114,
 *        GET_POSITION) and the move-transform hook used by bed mesh
 *        and friends.
 */

#include <array>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::motion {
enum class MotionArcPlane : int;
}

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class Printer;
class ToolHead;

/// Upstream gcode_move.GCodeMove — registered as the 'gcode_move'
/// printer object by the `gcode_move` config module.
class GCodeMove : public PrinterObject {
public:
    explicit GCodeMove(Printer* printer,
                       ConfigWrapper* config = nullptr);
    ~GCodeMove() override = default;

    /// Upstream get_status(eventtime).
    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

    /// Upstream set_move_transform(transform, force=False) — returns
    /// the previous transform (the toolhead when none was installed,
    /// matching upstream's lookup_object('toolhead') fallback).
    MoveTransform* setMoveTransform(MoveTransform* transform,
                                    bool force = false);
    MoveTransform* moveTransform() const { return moveTransform_; }

    /// Upstream reset_last_position — public upstream (exclude_object
    /// calls it when restoring the move transform).
    void resetLastPosition();

    /// Upstream cmd_G1 — public upstream; gcode_arcs.planArc invokes it
    /// directly for each arc segment when using upstream-compatible
    /// chord rasterization.
    void cmdG1(GcodeCommand& gcmd);

    /**
     * @brief CNC rapid-motion extension (ticket #72).
     *
     * With `[gcode_move] g0_rapid: true`, G0 ignores the modal feedrate
     * and the F word entirely and traverses at the configured rapid rate
     * (`rapid_velocity`, mm/s — default: machine maximum, since the
     * planner caps at the axis/velocity limits anyway). Extrusion is
     * meaningless during a rapid; following CNC convention an E word on
     * a rapid line is rejected. M220 feedrate override does not scale
     * rapids — rapid override is a separate machine control.
     *
     * With `g0_rapid` unset/false (default) G0 remains an exact alias
     * for G1, byte-compatible with upstream Klipper.
     */
    void cmdG0(GcodeCommand& gcmd);

    /**
     * @brief Native-arc extension used by gcode_arcs on backends with
     *        geometric arc support.
     *
     * Applies the same coordinate-system, extrusion-factor, modal-feed,
     * and speed-override state updates as cmd_G1, then queues one
     * continuous arc through the toolhead instead of synthetic chords.
     * @p offset is the arc-center offset (I/J, I/K, or J/K pair) in the
     * selected plane.
     */
    void cmdArc(GcodeCommand& gcmd, const std::array<double, 2>& offset,
                motion::MotionArcPlane plane, bool clockwise);

    // -- Test/inspection ---------------------------------------------------
    bool isPrinterReady() const { return isPrinterReady_; }
    bool absoluteCoord() const { return absoluteCoord_; }
    bool allowAbsoluteExtrude() const { return allowAbsoluteExtrude_; }
    double speed() const { return speed_; }
    double speedFactor() const { return speedFactor_; }
    double extrudeFactor() const { return extrudeFactor_; }
    const Coord& lastPosition() const { return lastPosition_; }
    const Coord& basePosition() const { return basePosition_; }
    const Coord& homingPosition() const { return homingPosition_; }
    const std::vector<std::pair<char, int>>& axisMap() const
    {
        return axisMap_;
    }

private:
    /// Saved g-code state (upstream saved_states entry).
    struct GcodeState {
        bool absoluteCoord = true;
        bool allowAbsoluteExtrude = true;
        Coord basePosition, lastPosition, homingPosition;
        double speed = 25., speedFactor = 1. / 60., extrudeFactor = 1.;
        /// Extruder mix weights (#71) — empty means upstream active-only.
        std::vector<double> mixWeights;
    };

    void handleReady();
    void handleShutdown();
    void handleAnalyzeShutdown(const EventArgs& args);
    void updateExtraAxes();
    void handleActivateExtruder();
    void handleHomeRailsEnd(const EventArgs& args);

    /// Shared cmd_G1 coordinate/feed state update (upstream parsing
    /// semantics, including the exact error text on malformed values).
    void consumeMoveParams(GcodeCommand& gcmd);

    void cmdG20(GcodeCommand& gcmd);
    void cmdG21(GcodeCommand& gcmd);
    void cmdM82(GcodeCommand& gcmd);
    void cmdM83(GcodeCommand& gcmd);
    void cmdG90(GcodeCommand& gcmd);
    void cmdG91(GcodeCommand& gcmd);
    void cmdG92(GcodeCommand& gcmd);
    void cmdM114(GcodeCommand& gcmd);
    void cmdM220(GcodeCommand& gcmd);
    void cmdM221(GcodeCommand& gcmd);
    void cmdSetExtruderMix(GcodeCommand& gcmd);
    void cmdSetGcodeOffset(GcodeCommand& gcmd);
    void cmdSaveGcodeState(GcodeCommand& gcmd);
    void cmdRestoreGcodeState(GcodeCommand& gcmd);
    void cmdGetPosition(GcodeCommand& gcmd);

    Coord getGcodePosition() const;
    double getGcodeSpeed() const { return speed_ / speedFactor_; }
    double getGcodeSpeedOverride() const { return speedFactor_ * 60.; }

    Printer* printer_;
    bool isPrinterReady_ = false;
    bool absoluteCoord_ = true;
    bool allowAbsoluteExtrude_ = true;
    Coord basePosition_ = Coord(4, 0.);
    Coord lastPosition_ = Coord(4, 0.);
    Coord homingPosition_ = Coord(4, 0.);
    /// Upstream axis_map — insertion-ordered X,Y,Z,E then extra axes.
    std::vector<std::pair<char, int>> axisMap_ = {
        {'X', 0}, {'Y', 1}, {'Z', 2}, {'E', 3}};
    double speed_ = 25.;
    double speedFactor_ = 1. / 60.;
    double extrudeFactor_ = 1.;
    /// Synchronized multi-extrusion (#71): per-extruder mix weights
    /// indexed by extruder number. Empty = upstream-exact default (all
    /// E motion to the active extruder). Non-empty: commanded E deltas
    /// distribute across slots scaled by weight — total extrusion is
    /// E x sum(weights); weights are multipliers, not normalized
    /// fractions (Marlin M163 semantics).
    std::vector<double> mixWeights_;
    /// CNC rapid-motion configuration (ticket #72); both default off.
    bool g0Rapid_ = false;
    double rapidVelocity_ = 1e9;  // mm/s; sentinel large = machine max
    std::map<std::string, GcodeState> savedStates_;
    MoveTransform* moveTransform_ = nullptr;
    std::function<void(const Coord&, double)> moveWithTransform_;
    std::function<Coord()> positionWithTransform_;
};

/// Upstream gcode_move.load_config — registers the `gcode_move`
/// module (always a singleton object, no config options upstream).
void registerGcodeMoveModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
