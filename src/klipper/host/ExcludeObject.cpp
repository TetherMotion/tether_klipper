#include "tether/klipper/host/ExcludeObject.hpp"

#include <algorithm>
#include <cctype>
#include <format>
#include <optional>
#include <utility>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMove.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/host/UtilityModules.hpp"
#include "tether/klipper/klippy/JsonValue.hpp"

namespace tether::klipper::host {

namespace {

std::string upperAscii(std::string s)
{
    for (char& c : s)
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return s;
}

/// Upstream gcmd.get('NAME').upper() helpers: params store uppercase
/// keys already; values keep their case.
std::optional<std::string> optParam(GcodeCommand& gcmd,
                                    const std::string& name)
{
    if (const std::string* v = gcmd.params().find(name))
        return *v;
    return std::nullopt;
}

/// Upstream printer.lookup_object('tuning_tower'): nullptr when the
/// module isn't loaded.  Upstream guarantees the object via toolhead's
/// default module list, so absence means it cannot be active.
TuningTower* lookupTuningTower(Printer* printer)
{
    auto obj = printer->lookupObject("tuning_tower", nullptr);
    return dynamic_cast<TuningTower*>(obj.get());
}

/// json.loads -> StatusValue (for CENTER / POLYGON params).
StatusValue jsonToStatus(const klippy::JsonValue& v)
{
    if (v.isNull())
        return statusNull();
    if (auto b = v.tryBool())
        return statusBool(*b);
    if (auto i = v.tryInt())
        return statusInt(*i);
    if (auto d = v.tryDouble())
        return statusDouble(*d);
    if (const auto* s = v.tryString())
        return statusString(*s);
    if (const auto* arr = v.tryArray()) {
        StatusList l;
        for (const auto& item : *arr)
            l.items.push_back(jsonToStatus(item));
        return statusArray(std::move(l));
    }
    if (const auto* obj = v.tryObject()) {
        StatusMap m;
        for (const auto& [k, item] : *obj)
            m.items[k] = jsonToStatus(item);
        return statusObject(std::move(m));
    }
    return statusNull();
}

/// StatusValue -> klippy::JsonValue (for EXCLUDE_OBJECT_DEFINE JSON=1).
klippy::JsonValue statusToJson(const StatusValue& v)
{
    return std::visit(
        [](const auto& x) -> klippy::JsonValue {
            using T = std::decay_t<decltype(x)>;
            if constexpr (std::is_same_v<T, std::monostate>)
                return klippy::JsonValue();
            else if constexpr (std::is_same_v<T, bool>)
                return klippy::JsonValue(x);
            else if constexpr (std::is_same_v<T, int64_t>)
                return klippy::JsonValue(x);
            else if constexpr (std::is_same_v<T, double>)
                return klippy::JsonValue(x);
            else if constexpr (std::is_same_v<T, std::string>)
                return klippy::JsonValue(x);
            else if constexpr (std::is_same_v<T,
                                              std::unique_ptr<StatusList>>) {
                std::vector<klippy::JsonValue> arr;
                for (const auto& item : x->items)
                    arr.push_back(statusToJson(item));
                return klippy::JsonValue(std::move(arr));
            } else {
                std::map<std::string, klippy::JsonValue> obj;
                for (const auto& [k, item] : x->items)
                    obj[k] = statusToJson(item);
                return klippy::JsonValue(std::move(obj));
            }
        },
        v.data);
}

/// Upstream toolhead.get_extruder().get_name() ("" when absent).
std::string extruderName(ToolHead* toolhead)
{
    if (!toolhead)
        return "";
    auto* extruder = toolhead->getExtruder();
    return extruder ? extruder->getName() : "";
}

} // namespace

// ---------------------------------------------------------------------------
// ExcludeObject
// ---------------------------------------------------------------------------

ExcludeObject::ExcludeObject(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    printer_ = config.getPrinter();

    // Upstream: self.gcode_move = printer.load_object(config, 'gcode_move')
    auto gcmObj = printer_->loadObject(config, "gcode_move");
    gcodeMove_ = dynamic_cast<GCodeMove*>(gcmObj.get());
    if (!gcodeMove_)
        throw ConfigError("exclude_object requires a 'gcode_move' object");

    auto gcodeObj = printer_->lookupObject("gcode", nullptr);
    gcode_ = dynamic_cast<GcodeDispatch*>(gcodeObj.get());
    if (!gcode_)
        throw ConfigError("exclude_object requires the 'gcode' object");

    resetState();

    printer_->registerEventHandler(
        "klippy:connect",
        [this](const EventArgs&) -> StatusValue {
            handleConnect();
            return statusNull();
        });
    printer_->registerEventHandler(
        "virtual_sdcard:reset_file",
        [this](const EventArgs&) -> StatusValue {
            handleResetFile();
            return statusNull();
        });

    gcode_->registerCommand(
        "EXCLUDE_OBJECT_START",
        [this](GcodeCommand& g) { cmdExcludeObjectStart(g); }, false,
        "Marks the beginning the current object as labeled");
    gcode_->registerCommand(
        "EXCLUDE_OBJECT_END",
        [this](GcodeCommand& g) { cmdExcludeObjectEnd(g); }, false,
        "Marks the end the current object");
    gcode_->registerCommand(
        "EXCLUDE_OBJECT", [this](GcodeCommand& g) { cmdExcludeObject(g); },
        false, "Cancel moves inside a specified objects");
    gcode_->registerCommand(
        "EXCLUDE_OBJECT_DEFINE",
        [this](GcodeCommand& g) { cmdExcludeObjectDefine(g); }, false,
        "Provides a summary of an object");
}

void ExcludeObject::handleConnect()
{
    auto obj = printer_->lookupObject("toolhead", nullptr);
    toolhead_ = dynamic_cast<ToolHead*>(obj.get());
}

void ExcludeObject::handleResetFile()
{
    resetFile();
}

void ExcludeObject::resetState()
{
    objects_.clear();
    excludedObjects_.clear();
    currentObject_.reset();
    inExcludedRegion_ = false;
}

void ExcludeObject::resetFile()
{
    resetState();
    unregisterTransform();
}

// -- Transform registration ----------------------------------------------------

void ExcludeObject::registerTransform()
{
    if (nextTransform_ != nullptr)
        return;

    // Upstream checks tuning_tower.is_active() and skips the transform
    // while a tuning tower is running.
    if (TuningTower* tt = lookupTuningTower(printer_)) {
        if (tt->isActive()) {
            printer_->log("The ExcludeObject move transform is not being "
                          "loaded due to Tuning tower being Active");
            return;
        }
    }

    nextTransform_ = gcodeMove_->setMoveTransform(this, /*force=*/true);
    extrusionOffsets_.clear();
    maxPositionExtruded_ = 0.;
    maxPositionExcluded_ = 0.;
    extruderAdj_ = 0.;
    initialExtrusionMoves_ = 5;

    // Upstream self.get_position() refreshes last_position from the
    // previous transform (offsets are empty -> raw position).
    if (nextTransform_) {
        const Coord pos = nextTransform_->getPosition();
        lastPosition_.assign(pos.begin(), pos.end());
    } else {
        lastPosition_ = {0., 0., 0., 0.};
    }
    lastPositionExtruded_ = lastPosition_;
    lastPositionExcluded_ = lastPosition_;
}

void ExcludeObject::unregisterTransform()
{
    if (nextTransform_ == nullptr)
        return;
    // Upstream: with a tuning tower active the exclude_object transform
    // is not at the head of the chain — keep next_transform_ and report.
    if (TuningTower* tt = lookupTuningTower(printer_)) {
        if (tt->isActive()) {
            printer_->log("The Exclude Object move transform was not "
                          "unregistered because it is not at the head of "
                          "the transform chain.");
            return;
        }
    }
    // Restore the previous transform (upstream passes next_transform
    // back through set_move_transform).
    gcodeMove_->setMoveTransform(nextTransform_, /*force=*/true);
    nextTransform_ = nullptr;
    gcodeMove_->resetLastPosition();
}

// -- Position / offsets ----------------------------------------------------------

std::vector<double>& ExcludeObject::extrusionOffsets(size_t numCoord)
{
    const std::string ename = extruderName(toolhead_);
    auto& offset = extrusionOffsets_[ename];
    if (offset.size() < numCoord)
        offset.resize(numCoord, 0.);
    return offset;
}

Coord ExcludeObject::getPosition() const
{
    // Upstream: pos = next_transform.get_position();
    //          last_position[i] = pos[i] + offset[i]; return last_position
    if (nextTransform_ == nullptr)
        return {};
    const Coord pos = nextTransform_->getPosition();
    lastPosition_.assign(pos.begin(), pos.end());
    const std::string ename = extruderName(toolhead_);
    auto it = extrusionOffsets_.find(ename);
    for (size_t i = 0; i < lastPosition_.size(); ++i) {
        double off = 0.;
        if (it != extrusionOffsets_.end() && i < it->second.size())
            off = it->second[i];
        lastPosition_[i] = pos[i] + off;
    }
    return Coord(lastPosition_.begin(), lastPosition_.end());
}

void ExcludeObject::normalMove(std::vector<double> newpos, double speed)
{
    auto& offset = extrusionOffsets(newpos.size());

    if (initialExtrusionMoves_ > 0 && newpos.size() > 3 &&
        lastPosition_.size() > 3 && lastPosition_[3] != newpos[3]) {
        // Since the transform is not loaded until there is a request to
        // exclude an object, the transform needs to track a few extrusions
        // to get the state of the extruder
        --initialExtrusionMoves_;
    }

    lastPosition_ = newpos;
    lastPositionExtruded_ = lastPosition_;
    if (newpos.size() > 3)
        maxPositionExtruded_ =
            std::max(maxPositionExtruded_, newpos[3]);

    // These next few conditionals handle the moves immediately after
    // leaving an excluded object (upstream comments preserved).
    if (offset.size() >= 2 && (offset[0] != 0. || offset[1] != 0.) &&
        newpos.size() >= 2 && lastPositionExcluded_.size() >= 2 &&
        (newpos[0] != lastPositionExcluded_[0] ||
         newpos[1] != lastPositionExcluded_[1])) {
        for (size_t i = 0; i < newpos.size(); ++i) {
            if (i != 3 && i < offset.size())
                offset[i] = 0.;
        }
        if (offset.size() > 3)
            offset[3] += extruderAdj_;
        extruderAdj_ = 0.;
    }

    if (offset.size() > 2 && offset[2] != 0. && newpos.size() > 2 &&
        newpos[2] != lastPositionExcluded_[2]) {
        offset[2] = 0.;
    }

    if (extruderAdj_ != 0. && newpos.size() > 3 &&
        newpos[3] != lastPositionExcluded_[3]) {
        if (offset.size() > 3)
            offset[3] += extruderAdj_;
        extruderAdj_ = 0.;
    }

    std::vector<double> txPos = newpos;
    for (size_t i = 0; i < newpos.size() && i < offset.size(); ++i)
        txPos[i] = newpos[i] - offset[i];
    nextTransform_->move(txPos, speed);
}

void ExcludeObject::ignoreMove(std::vector<double> newpos, double speed)
{
    auto& offset = extrusionOffsets(newpos.size());
    for (size_t i = 0; i < newpos.size(); ++i) {
        if (i != 3 && i < lastPositionExtruded_.size())
            offset[i] = newpos[i] - lastPositionExtruded_[i];
    }
    if (newpos.size() > 3) {
        const double prevE = lastPosition_.size() > 3 ? lastPosition_[3] : 0.;
        if (offset.size() > 3)
            offset[3] = offset[3] + newpos[3] - prevE;
    }
    lastPosition_ = newpos;
    lastPositionExcluded_ = lastPosition_;
    if (newpos.size() > 3)
        maxPositionExcluded_ =
            std::max(maxPositionExcluded_, newpos[3]);
    (void)speed;
    // Upstream _ignore_move does NOT forward the move.
}

void ExcludeObject::moveIntoExcludedRegion(std::vector<double> newpos,
                                           double speed)
{
    inExcludedRegion_ = true;
    ignoreMove(std::move(newpos), speed);
}

void ExcludeObject::moveFromExcludedRegion(std::vector<double> newpos,
                                           double speed)
{
    inExcludedRegion_ = false;

    // This adjustment value is used to compensate for any retraction
    // differences between the last object printed and excluded one.
    const double lastExtrudedE =
        lastPositionExtruded_.size() > 3 ? lastPositionExtruded_[3] : 0.;
    const double lastExcludedE =
        lastPositionExcluded_.size() > 3 ? lastPositionExcluded_[3] : 0.;
    extruderAdj_ =
        maxPositionExcluded_ - lastExcludedE -
        (maxPositionExtruded_ - lastExtrudedE);
    normalMove(std::move(newpos), speed);
}

bool ExcludeObject::testInExcludedRegion() const
{
    // Inside cancelled object
    return currentObject_.has_value() &&
           excludedObjects_.count(*currentObject_) != 0 &&
           initialExtrusionMoves_ == 0;
}

// -- MoveTransform::move ---------------------------------------------------------

void ExcludeObject::move(const Coord& newPos, double speed)
{
    // Upstream operates on 4-element [x,y,z,e] lists; our Coord may carry
    // additional axes — they pass through the transform untouched.
    std::vector<double> pos(newPos.begin(), newPos.end());
    const bool inRegion = testInExcludedRegion();

    if (inRegion) {
        if (inExcludedRegion_) {
            ignoreMove(std::move(pos), speed);
        } else {
            moveIntoExcludedRegion(std::move(pos), speed);
        }
    } else {
        if (inExcludedRegion_) {
            moveFromExcludedRegion(std::move(pos), speed);
        } else {
            normalMove(std::move(pos), speed);
        }
    }
}

// -- Status ----------------------------------------------------------------------

StatusMap ExcludeObject::getStatus(double /*eventtime*/)
{
    StatusMap out;
    {
        StatusList objs;
        for (const auto& def : objects_)
            objs.items.push_back(statusObject(cloneStatusMap(def.fields)));
        out.items["objects"] = statusArray(std::move(objs));
    }
    {
        StatusList excl;
        for (const auto& name : excludedObjects_)
            excl.items.push_back(statusString(name));
        out.items["excluded_objects"] = statusArray(std::move(excl));
    }
    out.items["current_object"] =
        currentObject_.has_value() ? statusString(*currentObject_)
                                   : statusNull();
    return out;
}

// -- Object definitions ------------------------------------------------------------

void ExcludeObject::addObjectDefinition(ExcludeObjectDef def)
{
    // Upstream: sorted(objects + [definition], key=name) — stable, so a
    // duplicate name sorts after existing entries.
    auto it = std::find_if(objects_.begin(), objects_.end(),
                           [&def](const ExcludeObjectDef& d) {
                               return d.name > def.name;
                           });
    objects_.insert(it, std::move(def));
}

void ExcludeObject::excludeObject(const std::string& name)
{
    registerTransform();
    gcode_->respondInfo(std::format("Excluding object {}", name));
    excludedObjects_.insert(name);
}

void ExcludeObject::unexcludeObject(const std::string& name)
{
    gcode_->respondInfo(std::format("Unexcluding object {}", name));
    excludedObjects_.erase(name);
}

void ExcludeObject::listObjects(GcodeCommand& gcmd)
{
    if (optParam(gcmd, "JSON").has_value()) {
        // Upstream json.dumps(self.objects)
        std::vector<klippy::JsonValue> arr;
        for (const auto& def : objects_)
            arr.push_back(statusToJson(statusObject(cloneStatusMap(def.fields))));
        gcmd.responder()->respondInfo(
            std::format("Known objects: {}",
                        klippy::JsonValue(std::move(arr)).dump()));
    } else {
        std::string names;
        for (size_t i = 0; i < objects_.size(); ++i) {
            if (i)
                names += ' ';
            names += objects_[i].name;
        }
        gcmd.responder()->respondInfo(
            std::format("Known objects: {}", names));
    }
}

void ExcludeObject::listExcludedObjects(GcodeCommand& gcmd)
{
    std::string names;
    bool first = true;
    for (const auto& name : excludedObjects_) {
        if (!first)
            names += ' ';
        names += name;
        first = false;
    }
    gcmd.responder()->respondInfo(
        std::format("Excluded objects: {}", names));
}

// -- Commands ---------------------------------------------------------------------

void ExcludeObject::cmdExcludeObjectStart(GcodeCommand& gcmd)
{
    const std::string name = upperAscii(gcmd.get("NAME"));
    bool known = false;
    for (const auto& obj : objects_)
        if (obj.name == name) {
            known = true;
            break;
        }
    if (!known) {
        ExcludeObjectDef def;
        def.name = name;
        def.fields.items["name"] = statusString(name);
        addObjectDefinition(std::move(def));
    }
    currentObject_ = name;
    wasExcludedAtStart_ = testInExcludedRegion();
}

void ExcludeObject::cmdExcludeObjectEnd(GcodeCommand& gcmd)
{
    if (!currentObject_.has_value() && nextTransform_ != nullptr) {
        gcmd.responder()->respondInfo(
            "EXCLUDE_OBJECT_END called, but no object is currently active");
        return;
    }
    auto nameParam = optParam(gcmd, "NAME");
    if (nameParam.has_value()) {
        const std::string upper = upperAscii(*nameParam);
        const std::string cur =
            currentObject_.has_value() ? *currentObject_ : "None";
        if (upper != cur) {
            gcmd.responder()->respondInfo(std::format(
                "EXCLUDE_OBJECT_END NAME={} does not match the current "
                "object NAME={}",
                upper, cur));
        }
    }
    currentObject_.reset();
}

void ExcludeObject::cmdExcludeObject(GcodeCommand& gcmd)
{
    const bool reset = optParam(gcmd, "RESET").has_value();
    const bool current = optParam(gcmd, "CURRENT").has_value();
    const std::string name = upperAscii(gcmd.get("NAME", ""));

    if (reset) {
        if (!name.empty()) {
            unexcludeObject(name);
        } else {
            excludedObjects_.clear();
        }
    } else if (!name.empty()) {
        if (excludedObjects_.count(name) == 0)
            excludeObject(name);
    } else if (current) {
        if (!currentObject_.has_value())
            throw CommandError(
                "There is no current object to cancel");
        excludeObject(*currentObject_);
    } else {
        listExcludedObjects(gcmd);
    }
}

void ExcludeObject::cmdExcludeObjectDefine(GcodeCommand& gcmd)
{
    const bool reset = optParam(gcmd, "RESET").has_value();
    const std::string name = upperAscii(gcmd.get("NAME", ""));

    if (reset) {
        resetFile();
    } else if (!name.empty()) {
        // Upstream: parameters = get_command_parameters().copy();
        //          pop NAME/CENTER/POLYGON; obj.update(parameters)
        ExcludeObjectDef def;
        def.name = name;
        for (const auto& [key, value] : gcmd.params().entries()) {
            if (key == "NAME" || key == "CENTER" || key == "POLYGON")
                continue;
            def.fields.items[key] = statusString(value);
        }
        def.fields.items["name"] = statusString(name);

        if (const std::string* center = gcmd.params().find("CENTER")) {
            // Upstream: json.loads('[%s]' % center)
            auto parsed = klippy::JsonValue::parse("[" + *center + "]");
            if (parsed)
                def.fields.items["center"] = jsonToStatus(*parsed);
        }
        if (const std::string* polygon = gcmd.params().find("POLYGON")) {
            auto parsed = klippy::JsonValue::parse(*polygon);
            if (parsed)
                def.fields.items["polygon"] = jsonToStatus(*parsed);
        }
        addObjectDefinition(std::move(def));
    } else {
        listObjects(gcmd);
    }
}

void registerExcludeObjectModule(ModuleRegistry& registry)
{
    registry.registerModule(
        "exclude_object", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<ExcludeObject>(config);
        });
}

} // namespace tether::klipper::host
