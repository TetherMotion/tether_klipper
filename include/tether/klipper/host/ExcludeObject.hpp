#pragma once

/**
 * @file ExcludeObject.hpp
 * @brief Master exclude_object — port of klippy/extras/exclude_object.py
 * (KLIPPY-037): cancel moves toward/inside named objects via a
 * gcode_move transform.
 *
 * The object installs itself as the gcode_move move transform when the
 * first object is excluded and restores the previous transform when the
 * last exclusion is removed or the SD file resets.
 */

#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class GcodeDispatch;
class GCodeMove;
class ModuleRegistry;
class Printer;
class ToolHead;

/// One EXCLUDE_OBJECT_DEFINE entry.  `fields` mirrors the upstream dict
/// ("name" plus arbitrary string params plus parsed center/polygon).
struct ExcludeObjectDef {
    std::string name;
    StatusMap fields;
};

/// Upstream exclude_object.ExcludeObject — 'exclude_object' printer
/// object and gcode_move MoveTransform.
class ExcludeObject : public PrinterObject, public MoveTransform {
public:
    explicit ExcludeObject(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

    // -- MoveTransform ---------------------------------------------------------
    /// Upstream transform.move(newpos, speed).
    void move(const Coord& newPos, double speed) override;
    /// Upstream transform.get_position().
    Coord getPosition() const override;

private:
    void handleConnect();
    void handleResetFile();
    void registerTransform();
    void unregisterTransform();
    void resetState();
    void resetFile();

    /// Upstream _get_extrusion_offsets(num_coord).
    std::vector<double>& extrusionOffsets(size_t numCoord);

    // -- MoveTransform helpers (upstream _normal_move etc.) --------------------
    void normalMove(std::vector<double> newpos, double speed);
    void ignoreMove(std::vector<double> newpos, double speed);
    void moveIntoExcludedRegion(std::vector<double> newpos, double speed);
    void moveFromExcludedRegion(std::vector<double> newpos, double speed);
    bool testInExcludedRegion() const;

    void addObjectDefinition(ExcludeObjectDef def);
    void excludeObject(const std::string& name);
    void unexcludeObject(const std::string& name);
    void listObjects(GcodeCommand& gcmd);
    void listExcludedObjects(GcodeCommand& gcmd);

    void cmdExcludeObjectStart(GcodeCommand& gcmd);
    void cmdExcludeObjectEnd(GcodeCommand& gcmd);
    void cmdExcludeObject(GcodeCommand& gcmd);
    void cmdExcludeObjectDefine(GcodeCommand& gcmd);

    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    GCodeMove* gcodeMove_ = nullptr;
    ToolHead* toolhead_ = nullptr;

    /// Upstream next_transform — the transform this object forwards to
    /// (toolhead or a previously installed transform).
    MoveTransform* nextTransform_ = nullptr;

    // -- Object state -----------------------------------------------------------
    std::vector<ExcludeObjectDef> objects_; // sorted by name
    std::set<std::string> excludedObjects_; // sorted
    std::optional<std::string> currentObject_;
    bool inExcludedRegion_ = false;
    bool wasExcludedAtStart_ = false;

    // -- Transform tracking state ------------------------------------------------
    std::map<std::string, std::vector<double>> extrusionOffsets_;
    double maxPositionExtruded_ = 0.;
    double maxPositionExcluded_ = 0.;
    double extruderAdj_ = 0.;
    int initialExtrusionMoves_ = 5;
    /// Upstream self.last_position — refreshed by get_position() as well
    /// as the move handlers (mutable: MoveTransform::getPosition is const).
    mutable std::vector<double> lastPosition_ = {0., 0., 0., 0.};
    std::vector<double> lastPositionExtruded_ = {0., 0., 0., 0.};
    std::vector<double> lastPositionExcluded_ = {0., 0., 0., 0.};
};

/// Register the 'exclude_object' module (load_config singleton).
void registerExcludeObjectModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
