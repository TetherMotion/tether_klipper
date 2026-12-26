#include "tether/klipper/host/GcodeMove.hpp"

#include <algorithm>
#include <charconv>
#include <cctype>
#include <cmath>
#include <format>
#include <stdexcept>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/motion/MotionBackend.hpp"

namespace tether::klipper::host {

namespace {

/// Upstream lookup_object('toolhead') — throws like upstream when absent.
ToolHead& lookupToolHead(Printer& printer)
{
    auto obj = printer.lookupObject("toolhead");
    if (!obj)
        throw ConfigError("gcode_move requires a 'toolhead' object");
    return *std::dynamic_pointer_cast<ToolHead>(obj);
}

/// Parse a float parameter, or nullopt when absent (upstream
/// gcmd.get_float(name, None)).  Throws CommandError on bad syntax —
/// upstream lets the ValueError propagate the same way.
std::optional<double> optFloat(GcodeCommand& gcmd, const std::string& name)
{
    const std::string* raw = gcmd.params().find(name);
    if (!raw)
        return std::nullopt;
    double v = 0.;
    const char* first = raw->data();
    const char* last = first + raw->size();
    auto [ptr, ec] = std::from_chars(first, last, v);
    if (ec != std::errc() || ptr != last)
        throw CommandError("Unable to parse parameter '" + name + "'");
    return v;
}

/// Upstream "%.3f"/"%.6f" formatting helpers.
std::string fmtFixed(double v, int prec)
{
    return std::format("{:.{}f}", v, prec);
}

} // namespace

GCodeMove::GCodeMove(Printer* printer, ConfigWrapper* config)
    : printer_(printer)
{
    if (config) {
        g0Rapid_ = config->getBoolOr("g0_rapid", false).value_or(false);
        // rapid_velocity is a mm/s rate like max_velocity; unset means
        // machine-maximum (the planner caps at the machine limits).
        rapidVelocity_ =
            config->getFloatOr("rapid_velocity", std::nullopt, 0.,
                               std::nullopt)
                .value_or(1e9);
    }

    auto& gcode = dynamic_cast<GcodeDispatch&>(
        *printer_->lookupObject("gcode"));

    // Upstream handlers list — all gated on printer readiness except
    // M114 and GET_POSITION (when_not_ready=True).
    struct Cmd {
        const char* name;
        void (GCodeMove::*fn)(GcodeCommand&);
    };
    static const Cmd cmds[] = {
        {"G1", &GCodeMove::cmdG1},
        {"G20", &GCodeMove::cmdG20},
        {"G21", &GCodeMove::cmdG21},
        {"M82", &GCodeMove::cmdM82},
        {"M83", &GCodeMove::cmdM83},
        {"G90", &GCodeMove::cmdG90},
        {"G91", &GCodeMove::cmdG91},
        {"G92", &GCodeMove::cmdG92},
        {"M220", &GCodeMove::cmdM220},
        {"M221", &GCodeMove::cmdM221},
        {"SET_GCODE_OFFSET", &GCodeMove::cmdSetGcodeOffset},
        {"SAVE_GCODE_STATE", &GCodeMove::cmdSaveGcodeState},
        {"RESTORE_GCODE_STATE", &GCodeMove::cmdRestoreGcodeState},
        {"SET_EXTRUDER_MIX", &GCodeMove::cmdSetExtruderMix},
    };
    for (const auto& c : cmds)
        gcode.registerCommand(c.name,
                              [this, fn = c.fn](GcodeCommand& gcmd) {
                                  (this->*fn)(gcmd);
                              },
                              false, std::nullopt);
    gcode.registerCommand("G0",
                          [this](GcodeCommand& gcmd) { cmdG0(gcmd); },
                          false, std::nullopt);
    gcode.registerCommand("M114",
                          [this](GcodeCommand& gcmd) { cmdM114(gcmd); },
                          true, std::nullopt);
    gcode.registerCommand("GET_POSITION",
                          [this](GcodeCommand& gcmd) {
                              cmdGetPosition(gcmd);
                          },
                          true, std::nullopt);

    printer_->registerEventHandler(
        "klippy:ready",
        [this](const EventArgs&) {
            handleReady();
            return statusNull();
        });
    printer_->registerEventHandler(
        "klippy:shutdown",
        [this](const EventArgs&) {
            handleShutdown();
            return statusNull();
        });
    printer_->registerEventHandler(
        "klippy:analyze_shutdown",
        [this](const EventArgs& args) {
            handleAnalyzeShutdown(args);
            return statusNull();
        });
    printer_->registerEventHandler(
        "toolhead:set_position",
        [this](const EventArgs&) {
            resetLastPosition();
            return statusNull();
        });
    printer_->registerEventHandler(
        "toolhead:manual_move",
        [this](const EventArgs&) {
            resetLastPosition();
            return statusNull();
        });
    printer_->registerEventHandler(
        "toolhead:update_extra_axes",
        [this](const EventArgs&) {
            updateExtraAxes();
            return statusNull();
        });
    printer_->registerEventHandler(
        "gcode:command_error",
        [this](const EventArgs&) {
            resetLastPosition();
            return statusNull();
        });
    printer_->registerEventHandler(
        "extruder:activate_extruder",
        [this](const EventArgs&) {
            handleActivateExtruder();
            return statusNull();
        });
    printer_->registerEventHandler(
        "homing:home_rails_end",
        [this](const EventArgs& args) {
            handleHomeRailsEnd(args);
            return statusNull();
        });
}

void GCodeMove::handleReady()
{
    isPrinterReady_ = true;
    if (moveTransform_ == nullptr) {
        ToolHead& toolhead = lookupToolHead(*printer_);
        moveWithTransform_ = [&toolhead](const Coord& pos, double speed) {
            toolhead.move(pos, speed);
        };
        positionWithTransform_ = [&toolhead]() {
            return toolhead.getPosition();
        };
    }
    resetLastPosition();
}

void GCodeMove::handleShutdown() { isPrinterReady_ = false; }

void GCodeMove::handleAnalyzeShutdown(const EventArgs& /*args*/)
{
    printer_->log(std::format(
        "gcode state: absolute_coord={} absolute_extrude={} "
        "base_position={} last_position={} homing_position={} "
        "speed_factor={} extrude_factor={} speed={}",
        absoluteCoord_, allowAbsoluteExtrude_,
        basePosition_.size(), lastPosition_.size(),
        homingPosition_.size(), speedFactor_, extrudeFactor_, speed_));
}

void GCodeMove::resetLastPosition()
{
    if (isPrinterReady_ && positionWithTransform_)
        lastPosition_ = positionWithTransform_();
}

void GCodeMove::updateExtraAxes()
{
    ToolHead& toolhead = lookupToolHead(*printer_);
    axisMap_.clear();
    axisMap_.push_back({'X', 0});
    axisMap_.push_back({'Y', 1});
    axisMap_.push_back({'Z', 2});
    // Multi-extrusion (#71): E deposits into the ACTIVE extruder's
    // slot (3 + active index). Slots are permanent per extruder, so
    // switching only retargets the letter — no position state moves.
    axisMap_.push_back(
        {'E', static_cast<int>(toolhead.activeExtruderAxisIndex())});
    const auto extraAxes = toolhead.getExtraAxes();
    for (size_t index = 0; index < extraAxes.size(); ++index) {
        ExtraAxisHandler* ea = extraAxes[index];
        if (ea == nullptr)
            continue;
        const std::string gcodeId = ea->getAxisGcodeId();
        const char c = gcodeId.empty() ? '\0' : gcodeId[0];
        const bool valid = gcodeId.size() == 1 && std::isupper(c)
            && std::find_if(axisMap_.begin(), axisMap_.end(),
                            [c](const auto& p) { return p.first == c; })
                   == axisMap_.end()
            && c != 'F' && c != 'N';
        if (valid)
            axisMap_.push_back({c, static_cast<int>(index)});
    }
    // Upstream base_position[4:] = [0.] * (len(extra_axes) - 4):
    // the first four entries are never touched, so the vector keeps at
    // least four elements even with fewer than four extra axes.
    basePosition_.resize(std::max<size_t>(4, extraAxes.size()), 0.);
    for (size_t i = 4; i < basePosition_.size(); ++i)
        basePosition_[i] = 0.;
    resetLastPosition();
}

void GCodeMove::handleActivateExtruder()
{
    resetLastPosition();
    extrudeFactor_ = 1.;
    // Upstream adopt-position semantics in the slot model (#71): the
    // user-space E coordinate of the newly active extruder starts at
    // that extruder's own continuous filament position — i.e. the G92
    // offset layer for its slot is zeroed. Other slots' offsets are
    // untouched: positions never migrate between slots.
    ToolHead& toolhead = lookupToolHead(*printer_);
    const size_t axis = toolhead.activeExtruderAxisIndex();
    if (lastPosition_.size() > axis) {
        if (basePosition_.size() <= axis)
            basePosition_.resize(axis + 1, 0.);
        basePosition_[axis] = lastPosition_[axis];
    }
    updateExtraAxes();
}

void GCodeMove::handleHomeRailsEnd(const EventArgs& args)
{
    resetLastPosition();
    // Event contract (KLIPPY-035 homing): args[0] carries the homed
    // axis indices as a status array — upstream passes the Homing
    // object whose get_axes() returns changed_axes.
    if (args.empty())
        return;
    const auto* list =
        std::get_if<std::unique_ptr<StatusList>>(&args[0].data);
    if (!list || !*list)
        return;
    for (const auto& item : (*list)->items) {
        const auto* axis = std::get_if<int64_t>(&item.data);
        if (axis == nullptr)
            continue;
        const int a = static_cast<int>(*axis);
        if (a >= 0 && a < static_cast<int>(homingPosition_.size())
            && a < static_cast<int>(basePosition_.size()))
            basePosition_[a] = homingPosition_[a];
    }
}

// -- Commands ---------------------------------------------------------------

void GCodeMove::consumeMoveParams(GcodeCommand& gcmd)
{
    // Upstream wraps all parsing in try/except ValueError →
    // "Unable to parse move '<line>'".
    try {
        for (const auto& [axis, pos] : axisMap_) {
            const std::string* raw = gcmd.params().find(
                std::string(1, axis));
            if (!raw)
                continue;
            double v = 0.;
            const char* first = raw->data();
            const char* last = first + raw->size();
            auto [ptr, ec] = std::from_chars(first, last, v);
            if (ec != std::errc() || ptr != last)
                throw std::invalid_argument("parse");
            bool absoluteCoord = absoluteCoord_;
            if (axis == 'E') {
                v *= extrudeFactor_;
                if (!allowAbsoluteExtrude_)
                    absoluteCoord = false;
            }
            if (axis == 'E' && !mixWeights_.empty()) {
                // Synchronized multi-extrusion (#71): the commanded E
                // motion is a filament DELTA distributed across extruder
                // slots by mix weight. Compute the delta the active
                // slot would have taken unmixed, then scale per weight —
                // absolute and relative modes coincide in delta space.
                double delta;
                if (!absoluteCoord) {
                    delta = v;
                } else {
                    if (pos >= static_cast<int>(basePosition_.size()))
                        basePosition_.resize(pos + 1, 0.);
                    const double cur =
                        pos < static_cast<int>(lastPosition_.size())
                            ? lastPosition_[pos]
                            : 0.;
                    delta = v + basePosition_[pos] - cur;
                }
                for (size_t ei = 0; ei < mixWeights_.size(); ++ei) {
                    if (mixWeights_[ei] == 0.)
                        continue;
                    const size_t slot = 3 + ei;
                    if (slot >= lastPosition_.size())
                        lastPosition_.resize(slot + 1, 0.);
                    lastPosition_[slot] += delta * mixWeights_[ei];
                }
                continue;
            }
            if (!absoluteCoord) {
                // value relative to position of last move
                if (pos >= static_cast<int>(lastPosition_.size()))
                    lastPosition_.resize(pos + 1, 0.);
                lastPosition_[pos] += v;
            } else {
                // value relative to base coordinate position
                if (pos >= static_cast<int>(basePosition_.size()))
                    basePosition_.resize(pos + 1, 0.);
                lastPosition_[pos] = v + basePosition_[pos];
            }
        }
        if (const std::string* raw = gcmd.params().find("F")) {
            double gcodeSpeed = 0.;
            const char* first = raw->data();
            const char* last = first + raw->size();
            auto [ptr, ec] = std::from_chars(first, last, gcodeSpeed);
            if (ec != std::errc() || ptr != last)
                throw std::invalid_argument("parse");
            if (gcodeSpeed <= 0.)
                throw CommandError(std::format(
                    "Invalid speed in '{}'", gcmd.commandLine()));
            speed_ = gcodeSpeed * speedFactor_;
        }
    } catch (const std::invalid_argument&) {
        throw CommandError(std::format("Unable to parse move '{}'",
                                       gcmd.commandLine()));
    }
}

void GCodeMove::cmdG1(GcodeCommand& gcmd)
{
    consumeMoveParams(gcmd);
    moveWithTransform_(lastPosition_, speed_);
}

void GCodeMove::cmdG0(GcodeCommand& gcmd)
{
    if (!g0Rapid_) {
        cmdG1(gcmd);
        return;
    }
    // CNC rapid traverse: ignore the modal feedrate entirely, run at
    // the configured rapid rate. An E word on a rapid line is a
    // programming error in every CNC dialect — reject it loudly (and
    // before mutating any state) instead of silently extruding during
    // a traversal.
    if (gcmd.params().find("E"))
        throw CommandError(
            "Extrusion during G0 rapid move is not supported");
    consumeMoveParams(gcmd);
    moveWithTransform_(lastPosition_, rapidVelocity_);
}

void GCodeMove::cmdArc(GcodeCommand& gcmd,
                       const std::array<double, 2>& offset,
                       motion::MotionArcPlane plane, bool clockwise)
{
    const Coord startPos = lastPosition_;
    consumeMoveParams(gcmd);
    const Coord targetPos = lastPosition_;
    const bool transformArc = moveTransform_ != nullptr;

    int alphaAxis = 0, betaAxis = 1;
    switch (plane) {
    case motion::MotionArcPlane::XY:
        alphaAxis = 0; betaAxis = 1; break;
    case motion::MotionArcPlane::XZ:
        alphaAxis = 0; betaAxis = 2; break;
    case motion::MotionArcPlane::YZ:
        alphaAxis = 1; betaAxis = 2; break;
    }

    Coord center = startPos;
    if (center.size() < 4)
        center.resize(4, 0.);
    center[alphaAxis] = startPos.at(alphaAxis) + offset[0];
    center[betaAxis] = startPos.at(betaAxis) + offset[1];

    if (transformArc) {
        if (!moveTransform_->canMoveArc(startPos, targetPos, plane))
            throw CommandError(
                "Native G2/G3 arcs are unavailable for this move transform");
        moveTransform_->moveArc(startPos, targetPos, center, plane,
                                clockwise, speed_);
        return;
    }

    ToolHead& toolhead = lookupToolHead(*printer_);
    toolhead.moveArc(targetPos, center, plane, clockwise, speed_);
}

void GCodeMove::cmdG20(GcodeCommand& /*gcmd*/)
{
    throw CommandError("Machine does not support G20 (inches) command");
}

void GCodeMove::cmdG21(GcodeCommand& /*gcmd*/) {}

void GCodeMove::cmdSetExtruderMix(GcodeCommand& gcmd)
{
    // SET_EXTRUDER_MIX WEIGHTS=w0,w1,... — synchronized multi-extrusion
    // (#71). No WEIGHTS argument resets to the upstream-exact default:
    // all E motion to the active extruder.
    const std::string* raw = gcmd.params().find("WEIGHTS");
    if (!raw || raw->empty()) {
        mixWeights_.clear();
        gcmd.responder()->respondInfo("Extruder mix reset to active-only");
        return;
    }
    std::vector<double> weights;
    size_t pos = 0;
    while (pos <= raw->size()) {
        const size_t comma = raw->find(',', pos);
        const std::string tok = raw->substr(
            pos, comma == std::string::npos ? comma : comma - pos);
        if (tok.empty())
            throw CommandError(std::format(
                "Empty weight in SET_EXTRUDER_MIX WEIGHTS='{}'", *raw));
        double w = 0.;
        const char* first = tok.data();
        const char* last = first + tok.size();
        auto [ptr, ec] = std::from_chars(first, last, w);
        if (ec != std::errc() || ptr != last)
            throw CommandError(std::format(
                "Invalid weight '{}' in SET_EXTRUDER_MIX", tok));
        if (w < 0.)
            throw CommandError("Negative extruder mix weights are not "
                               "meaningful — use retraction in the move");
        weights.push_back(w);
        if (comma == std::string::npos)
            break;
        pos = comma + 1;
    }
    bool anyNonzero = false;
    for (double w : weights)
        anyNonzero = anyNonzero || w != 0.;
    if (!anyNonzero)
        throw CommandError("Extruder mix with all-zero weights would "
                           "swallow all extrusion");
    mixWeights_ = std::move(weights);
    gcmd.responder()->respondInfo(std::format(
        "Extruder mix set across {} slot(s)", mixWeights_.size()));
}

void GCodeMove::cmdM82(GcodeCommand& /*gcmd*/)
{
    allowAbsoluteExtrude_ = true;
}

void GCodeMove::cmdM83(GcodeCommand& /*gcmd*/)
{
    allowAbsoluteExtrude_ = false;
}

void GCodeMove::cmdG90(GcodeCommand& /*gcmd*/) { absoluteCoord_ = true; }
void GCodeMove::cmdG91(GcodeCommand& /*gcmd*/) { absoluteCoord_ = false; }

void GCodeMove::cmdG92(GcodeCommand& gcmd)
{
    const char axes[] = {'X', 'Y', 'Z', 'E'};
    std::optional<double> offsets[4];
    bool any = false;
    for (int i = 0; i < 4; ++i)
        offsets[i] = optFloat(gcmd, std::string(1, axes[i]));
    for (int i = 0; i < 4; ++i) {
        if (!offsets[i])
            continue;
        any = true;
        double offset = *offsets[i];
        size_t target = static_cast<size_t>(i);
        if (i == 3) {
            offset *= extrudeFactor_;
            // Multi-extrusion (#71): the user-space E coordinate belongs
            // to the ACTIVE extruder's slot, not statically slot 3.
            target = lookupToolHead(*printer_).activeExtruderAxisIndex();
        }
        if (basePosition_.size() <= target)
            basePosition_.resize(target + 1, 0.);
        if (lastPosition_.size() <= target)
            resetLastPosition();
        basePosition_[target] = lastPosition_[target] - offset;
    }
    if (!any) {
        // base_position[:4] = last_position[:4]
        for (int i = 0; i < 4; ++i)
            basePosition_[i] = lastPosition_[i];
    }
}

void GCodeMove::cmdM114(GcodeCommand& gcmd)
{
    Coord p = getGcodePosition();
    // E reports the ACTIVE extruder slot's user coordinate (#71).
    const size_t eAxis =
        lookupToolHead(*printer_).activeExtruderAxisIndex();
    const double ePos = p.size() > eAxis ? p[eAxis] : 0.;
    gcmd.responder()->respondRaw(std::format(
        "X:{} Y:{} Z:{} E:{}", fmtFixed(p[0], 3), fmtFixed(p[1], 3),
        fmtFixed(p[2], 3), fmtFixed(ePos, 3)));
}

void GCodeMove::cmdM220(GcodeCommand& gcmd)
{
    const double value =
        gcmd.getFloat("S", 100., std::nullopt, std::nullopt, 0.)
        / (60. * 100.);
    speed_ = getGcodeSpeed() * value;
    speedFactor_ = value;
}

void GCodeMove::cmdM221(GcodeCommand& gcmd)
{
    const double newExtrudeFactor =
        gcmd.getFloat("S", 100., std::nullopt, std::nullopt, 0.) / 100.;
    const double lastEPos = lastPosition_[3];
    const double eValue =
        (lastEPos - basePosition_[3]) / extrudeFactor_;
    basePosition_[3] = lastEPos - eValue * newExtrudeFactor;
    extrudeFactor_ = newExtrudeFactor;
}

void GCodeMove::cmdSetGcodeOffset(GcodeCommand& gcmd)
{
    double moveDelta[4] = {0., 0., 0., 0.};
    const char axes[] = {'X', 'Y', 'Z', 'E'};
    for (int pos = 0; pos < 4; ++pos) {
        const std::string axis(1, axes[pos]);
        std::optional<double> offset = optFloat(gcmd, axis);
        if (!offset) {
            offset = optFloat(gcmd, axis + "_ADJUST");
            if (!offset)
                continue;
            *offset += homingPosition_[pos];
        }
        const double delta = *offset - homingPosition_[pos];
        moveDelta[pos] = delta;
        basePosition_[pos] += delta;
        homingPosition_[pos] = *offset;
    }
    // Move the toolhead the given offset if requested
    if (gcmd.getInt("MOVE", 0)) {
        const double speed =
            gcmd.getFloat("MOVE_SPEED", speed_, std::nullopt, std::nullopt,
                          0.);
        for (int pos = 0; pos < 4; ++pos)
            lastPosition_[pos] += moveDelta[pos];
        moveWithTransform_(lastPosition_, speed);
    }
}

void GCodeMove::cmdSaveGcodeState(GcodeCommand& gcmd)
{
    const std::string stateName = gcmd.get("NAME", "default");
    GcodeState& state = savedStates_[stateName];
    state.absoluteCoord = absoluteCoord_;
    state.allowAbsoluteExtrude = allowAbsoluteExtrude_;
    state.basePosition = basePosition_;
    state.lastPosition = lastPosition_;
    state.homingPosition = homingPosition_;
    state.speed = speed_;
    state.speedFactor = speedFactor_;
    state.extrudeFactor = extrudeFactor_;
    state.mixWeights = mixWeights_;
}

void GCodeMove::cmdRestoreGcodeState(GcodeCommand& gcmd)
{
    const std::string stateName = gcmd.get("NAME", "default");
    auto it = savedStates_.find(stateName);
    if (it == savedStates_.end())
        throw CommandError(
            "Unknown g-code state: " + stateName);
    const GcodeState& state = it->second;
    // Restore state
    absoluteCoord_ = state.absoluteCoord;
    allowAbsoluteExtrude_ = state.allowAbsoluteExtrude;
    mixWeights_ = state.mixWeights;
    for (int i = 0; i < 4 && i < static_cast<int>(state.basePosition.size());
         ++i)
        basePosition_[i] = state.basePosition[i];
    homingPosition_ = state.homingPosition;
    speed_ = state.speed;
    speedFactor_ = state.speedFactor;
    extrudeFactor_ = state.extrudeFactor;
    // Restore the relative E position
    const double eDiff = lastPosition_[3] - state.lastPosition[3];
    basePosition_[3] += eDiff;
    // Move the toolhead back if requested
    if (gcmd.getInt("MOVE", 0)) {
        const double speed =
            gcmd.getFloat("MOVE_SPEED", speed_, std::nullopt, std::nullopt,
                          0.);
        for (int i = 0; i < 3 && i < static_cast<int>(state.lastPosition.size());
             ++i)
            lastPosition_[i] = state.lastPosition[i];
        moveWithTransform_(lastPosition_, speed);
    }
}

void GCodeMove::cmdGetPosition(GcodeCommand& gcmd)
{
    ToolHead* toolhead = nullptr;
    if (auto obj = printer_->lookupObject("toolhead", nullptr))
        toolhead = dynamic_cast<ToolHead*>(obj.get());
    if (toolhead == nullptr)
        throw CommandError("Printer not ready");
    Kinematics* kin = toolhead->getKinematics();
    if (kin == nullptr)
        throw CommandError("Printer not ready");
    const auto steppers = kin->getSteppers();

    std::string mcuPos, stepperPos, kinPos;
    StepperPositions cinfo;
    for (MCUStepper* s : steppers) {
        if (!mcuPos.empty()) {
            mcuPos += ' ';
            stepperPos += ' ';
        }
        mcuPos += std::format("{}:{}", s->getName(),
                              s->getMcuPosition());
        const double cmdPos = s->getCommandedPosition();
        cinfo[s->getName()] = cmdPos;
        stepperPos += std::format("{}:{}", s->getName(),
                                  fmtFixed(cmdPos, 6));
    }
    const Coord kinCoord = kin->calcPosition(cinfo);
    const char* kinAxes = "XYZ";
    for (size_t i = 0; i < kinCoord.size() && i < 3; ++i) {
        if (i)
            kinPos += ' ';
        kinPos += std::format("{}:{}", kinAxes[i],
                              fmtFixed(kinCoord[i], 6));
    }

    const Coord thPos = toolhead->getPosition();
    const char* xyze = "XYZE";
    std::string thStr, gcStr, baseStr;
    for (int i = 0; i < 4; ++i) {
        const double tv = i < static_cast<int>(thPos.size()) ? thPos[i] : 0.;
        const double gv = i < static_cast<int>(lastPosition_.size())
            ? lastPosition_[i] : 0.;
        const double bv = i < static_cast<int>(basePosition_.size())
            ? basePosition_[i] : 0.;
        if (i) {
            thStr += ' ';
            gcStr += ' ';
            baseStr += ' ';
        }
        thStr += std::format("{}:{}", xyze[i], fmtFixed(tv, 6));
        gcStr += std::format("{}:{}", xyze[i], fmtFixed(gv, 6));
        baseStr += std::format("{}:{}", xyze[i], fmtFixed(bv, 6));
    }
    // homing_pos zips "XYZ" (first three only)
    std::string homingStr;
    for (int i = 0; i < 3; ++i) {
        if (i)
            homingStr += ' ';
        const double hv = i < static_cast<int>(homingPosition_.size())
            ? homingPosition_[i] : 0.;
        homingStr += std::format("{}:{}", xyze[i], fmtFixed(hv, 6));
    }
    gcmd.responder()->respondInfo(std::format(
        "mcu: {}\nstepper: {}\nkinematic: {}\ntoolhead: {}\n"
        "gcode: {}\ngcode base: {}\ngcode homing: {}",
        mcuPos, stepperPos, kinPos, thStr, gcStr, baseStr, homingStr));
}

Coord GCodeMove::getGcodePosition() const
{
    // p = last_position - base_position elementwise (zip truncation)
    const size_t n = std::min(lastPosition_.size(), basePosition_.size());
    Coord p(n, 0.);
    for (size_t i = 0; i < n; ++i)
        p[i] = lastPosition_[i] - basePosition_[i];
    // Multi-extrusion (#71): the E user coordinate lives in the ACTIVE
    // extruder's slot — undo the extrude factor there, not statically
    // at index 3.
    const size_t eAxis =
        lookupToolHead(*printer_).activeExtruderAxisIndex();
    if (p.size() > eAxis)
        p[eAxis] /= extrudeFactor_;
    // Pad to at least XYZE like upstream's fixed four-element lists
    // (upstream would IndexError below four entries; pad defensively
    // instead). Never truncate — slots 4+ carry the other extruders'
    // user coordinates.
    if (p.size() < 4)
        p.resize(4, 0.);
    return p;
}

StatusMap GCodeMove::getStatus(double /*eventtime*/)
{
    StatusMap out;
    out.items["speed_factor"] = statusDouble(getGcodeSpeedOverride());
    out.items["speed"] = statusDouble(getGcodeSpeed());
    out.items["extrude_factor"] = statusDouble(extrudeFactor_);
    out.items["absolute_coordinates"] = statusBool(absoluteCoord_);
    out.items["absolute_extrude"] = statusBool(allowAbsoluteExtrude_);
    {
        StatusList l;
        for (double v : homingPosition_)
            l.items.push_back(statusDouble(v));
        out.items["homing_origin"] = statusArray(std::move(l));
    }
    {
        StatusList l;
        for (double v : lastPosition_)
            l.items.push_back(statusDouble(v));
        out.items["position"] = statusArray(std::move(l));
    }
    {
        const Coord gp = getGcodePosition();
        StatusList l;
        for (double v : gp)
            l.items.push_back(statusDouble(v));
        out.items["gcode_position"] = statusArray(std::move(l));
    }
    {
        StatusMap m;
        for (const auto& [axis, idx] : axisMap_)
            m.items[std::string(1, axis)] = statusInt(idx);
        out.items["axis_map"] = statusObject(std::move(m));
    }
    return out;
}

MoveTransform* GCodeMove::setMoveTransform(MoveTransform* transform,
                                           bool force)
{
    if (moveTransform_ != nullptr && !force)
        throw ConfigError(
            "G-Code move transform already specified");
    MoveTransform* oldTransform = moveTransform_;
    if (oldTransform == nullptr) {
        // Upstream lookup_object('toolhead', None)
        if (auto obj = printer_->lookupObject("toolhead", nullptr))
            oldTransform = dynamic_cast<MoveTransform*>(obj.get());
    }
    moveTransform_ = transform;
    if (transform != nullptr) {
        moveWithTransform_ = [transform](const Coord& pos, double speed) {
            transform->move(pos, speed);
        };
        positionWithTransform_ = [transform]() {
            return transform->getPosition();
        };
    }
    return oldTransform;
}

void registerGcodeMoveModule(ModuleRegistry& registry)
{
    registry.registerModule(
        "gcode_move", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            // Upstream load_config(config) → GCodeMove(config); the
            // config wrapper carries the printer via getPrinter().
            return std::make_shared<GCodeMove>(config.getPrinter(),
                                               &config);
        });
}

} // namespace tether::klipper::host
