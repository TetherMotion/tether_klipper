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

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class Printer;
class ToolHead;

/// Upstream gcode_move.GCodeMove — registered as the 'gcode_move'
/// printer object by the `gcode_move` config module.
class GCodeMove : public PrinterObject {
public:
    explicit GCodeMove(Printer* printer);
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
    /// directly for each arc segment.
    void cmdG1(GcodeCommand& gcmd);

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
    };

    void handleReady();
    void handleShutdown();
    void handleAnalyzeShutdown(const EventArgs& args);
    void updateExtraAxes();
    void handleActivateExtruder();
    void handleHomeRailsEnd(const EventArgs& args);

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
    std::map<std::string, GcodeState> savedStates_;
    MoveTransform* moveTransform_ = nullptr;
    std::function<void(const Coord&, double)> moveWithTransform_;
    std::function<Coord()> positionWithTransform_;
};

/// Upstream gcode_move.load_config — registers the `gcode_move`
/// module (always a singleton object, no config options upstream).
void registerGcodeMoveModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
