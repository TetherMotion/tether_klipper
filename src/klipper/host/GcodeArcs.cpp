// SPDX-License-Identifier: Apache-2.0 OR MIT
// GcodeArcs.cpp — host port of klippy/extras/gcode_arcs.py (KLIPPY-047)

#include "tether/klipper/host/GcodeArcs.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <memory>
#include <numbers>
#include <optional>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMove.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/motion/MotionBackend.hpp"

namespace tether::klipper::host {

namespace {

/// Extract a bool field from a StatusMap.
bool statusBoolField(const StatusMap& status, const std::string& key)
{
    auto it = status.items.find(key);
    if (it == status.items.end())
        return false;
    if (const auto* b = std::get_if<bool>(&it->second.data))
        return *b;
    return false;
}

/// Extract a StatusList of doubles (gcode_position) from a StatusMap.
std::array<double, 4> statusPosition(const StatusMap& status,
                                     const std::string& key)
{
    std::array<double, 4> pos = {0., 0., 0., 0.};
    auto it = status.items.find(key);
    if (it == status.items.end())
        return pos;
    const StatusList* list = nullptr;
    if (const auto* lp =
            std::get_if<std::unique_ptr<StatusList>>(&it->second.data))
        list = lp->get();
    if (!list)
        return pos;
    for (size_t i = 0; i < pos.size() && i < list->items.size(); ++i) {
        if (const auto* d = std::get_if<double>(&list->items[i].data))
            pos[i] = *d;
    }
    return pos;
}

} // namespace

GCodeArcs::GCodeArcs(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    printer_ = config.getPrinter();
    // Upstream: config.getfloat('resolution', 1., above=0.0)
    mmPerArcSegment_ = config
                           .getFloatOr("resolution", 1., std::nullopt,
                                       std::nullopt, 0.)
                           .value_or(1.);

    // Upstream: self.gcode_move = self.printer.load_object(config, 'gcode_move')
    auto gcmObj = printer_->loadObject(config, "gcode_move");
    gcodeMove_ = dynamic_cast<GCodeMove*>(gcmObj.get());
    if (!gcodeMove_)
        throw ConfigError("gcode_arcs requires a 'gcode_move' object");

    // Upstream: self.gcode = self.printer.lookup_object('gcode')
    auto gcodeObj = printer_->lookupObject("gcode");
    gcode_ = dynamic_cast<GcodeDispatch*>(gcodeObj.get());
    if (!gcode_)
        throw ConfigError("gcode_arcs requires the 'gcode' object");

    // Upstream register_command calls (ready-gated like G1/G20).
    gcode_->registerCommand(
        "G2", [this](GcodeCommand& gcmd) { cmdG2(gcmd); });
    gcode_->registerCommand(
        "G3", [this](GcodeCommand& gcmd) { cmdG3(gcmd); });
    gcode_->registerCommand(
        "G17", [this](GcodeCommand& /*gcmd*/) { plane_ = ArcPlane::X_Y; });
    gcode_->registerCommand(
        "G18", [this](GcodeCommand& /*gcmd*/) { plane_ = ArcPlane::X_Z; });
    gcode_->registerCommand(
        "G19", [this](GcodeCommand& /*gcmd*/) { plane_ = ArcPlane::Y_Z; });
}

void GCodeArcs::cmdG2(GcodeCommand& gcmd) { cmdInner(gcmd, true); }

void GCodeArcs::cmdG3(GcodeCommand& gcmd) { cmdInner(gcmd, false); }

void GCodeArcs::cmdInner(GcodeCommand& gcmd, bool clockwise)
{
    // Upstream: gcodestatus = self.gcode_move.get_status()
    const StatusMap gcodestatus =
        gcodeMove_->getStatus(printer_->reactor().monotonic());
    if (!statusBoolField(gcodestatus, "absolute_coordinates"))
        throw CommandError("G2/G3 does not support relative move mode");
    const auto currentPos =
        statusPosition(gcodestatus, "gcode_position");
    const bool absoluteExtrude =
        statusBoolField(gcodestatus, "absolute_extrude");

    // Parse parameters
    const std::array<double, 3> asTarget = {
        gcmd.getFloat("X", currentPos[0]),
        gcmd.getFloat("Y", currentPos[1]),
        gcmd.getFloat("Z", currentPos[2]),
    };

    // Upstream: if gcmd.get_float("R", None) is not None: raise
    if (gcmd.params().find("R")) {
        // Parses (and errors on garbage) like upstream get_float before
        // the dedicated R-move rejection.
        (void)gcmd.getFloat("R");
        throw CommandError("G2/G3 does not support R moves");
    }

    // Determine the plane coordinates and the helical axis
    const double I = gcmd.getFloat("I", 0.);
    const double J = gcmd.getFloat("J", 0.);
    std::array<double, 2> asPlanar = {I, J};
    int alphaAxis = 0, betaAxis = 1, helicalAxis = 2;
    if (plane_ == ArcPlane::X_Z) {
        const double K = gcmd.getFloat("K", 0.);
        asPlanar = {I, K};
        alphaAxis = 0;
        betaAxis = 2;
        helicalAxis = 1;
    } else if (plane_ == ArcPlane::Y_Z) {
        const double K = gcmd.getFloat("K", 0.);
        asPlanar = {J, K};
        alphaAxis = 1;
        betaAxis = 2;
        helicalAxis = 0;
    }

    if (!(asPlanar[0] != 0. || asPlanar[1] != 0.))
        throw CommandError("G2/G3 requires IJ, IK or JK parameters");

    // Build linear coordinates to move
    planArc(currentPos, asTarget, asPlanar, clockwise, gcmd,
            absoluteExtrude, alphaAxis, betaAxis, helicalAxis);
}

// function planArc() originates from marlin plan_arc()
// https://github.com/MarlinFirmware/Marlin
//
// The arc is approximated by generating many small linear segments.
// The length of each segment is configured in MM_PER_ARC_SEGMENT
// Arcs smaller then this value, will be a Line only
//
// alpha and beta axes are the current plane, helical axis is linear travel
void GCodeArcs::planArc(const std::array<double, 4>& currentPos,
                        const std::array<double, 3>& targetPos,
                        const std::array<double, 2>& offset,
                        bool clockwise, GcodeCommand& gcmd,
                        bool absoluteExtrude, int alphaAxis, int betaAxis,
                        int helicalAxis)
{
    constexpr double kTwoPi = 2. * std::numbers::pi;

    // Radius vector from center to current location
    double r_P = -offset[0];
    double r_Q = -offset[1];

    // Determine angular travel
    const double center_P = currentPos[alphaAxis] - r_P;
    const double center_Q = currentPos[betaAxis] - r_Q;
    const double rt_Alpha = targetPos[alphaAxis] - center_P;
    const double rt_Beta = targetPos[betaAxis] - center_Q;
    double angular_travel = std::atan2(
        r_P * rt_Beta - r_Q * rt_Alpha,
        r_P * rt_Alpha + r_Q * rt_Beta);
    if (angular_travel < 0.)
        angular_travel += kTwoPi;
    if (clockwise)
        angular_travel -= kTwoPi;

    if (angular_travel == 0.
        && currentPos[alphaAxis] == targetPos[alphaAxis]
        && currentPos[betaAxis] == targetPos[betaAxis]) {
        // Make a circle if the angular rotation is 0 and the
        // target is current position
        angular_travel = kTwoPi;
    }

    // Native continuous arcs: the Tether motion backend consumes circular
    // interpolation geometrically instead of upstream-compatible chord
    // rasterization. Fall back to the exact upstream path when no native
    // backend is active, the installed move transform cannot compile the
    // arc natively, or the endpoint is not radially consistent with the requested
    // center (upstream tolerates that by forcing the final chord point).
    const double radius = std::hypot(r_P, r_Q);
    const double end_radius = std::hypot(rt_Alpha, rt_Beta);
    bool nativePlanesKnown = true;
    motion::MotionArcPlane nativePlane = motion::MotionArcPlane::XY;
    if (alphaAxis == 0 && betaAxis == 1)
        nativePlane = motion::MotionArcPlane::XY;
    else if (alphaAxis == 0 && betaAxis == 2)
        nativePlane = motion::MotionArcPlane::XZ;
    else if (alphaAxis == 1 && betaAxis == 2)
        nativePlane = motion::MotionArcPlane::YZ;
    else
        nativePlanesKnown = false;

    const std::optional<double> asE =
        gcmd.params().find("E") ? std::optional<double>(gcmd.getFloat("E"))
                                : std::nullopt;

    bool transformCanUseNative = gcodeMove_->moveTransform() == nullptr;
    if (!transformCanUseNative) {
        Coord logicalStart(currentPos.begin(), currentPos.end());
        Coord logicalEnd(4, 0.);
        for (size_t i = 0; i < 3; ++i)
            logicalEnd[i] = targetPos[i];
        logicalEnd[3] = currentPos[3];
        if (asE) {
            logicalEnd[3] = absoluteExtrude
                ? *asE
                : currentPos[3] + *asE;
        }
        transformCanUseNative =
            gcodeMove_->moveTransform()->canMoveArc(
                logicalStart, logicalEnd, nativePlane);
    }

    if (nativePlanesKnown && std::abs(end_radius - radius) <= 1e-6 &&
        transformCanUseNative) {
        if (auto thObj = printer_->lookupObject("toolhead", nullptr)) {
            if (auto th = std::dynamic_pointer_cast<ToolHead>(thObj)) {
                if (auto* backend = th->motionBackend();
                    backend != nullptr && backend->supportsNativeArcs()) {
                    gcodeMove_->cmdArc(gcmd, offset, nativePlane,
                                       clockwise);
                    return;
                }
            }
        }
    }

    // Determine number of segments
    const double linear_travel =
        targetPos[helicalAxis] - currentPos[helicalAxis];
    const double flat_mm = radius * angular_travel;
    const double mm_of_travel =
        linear_travel != 0. ? std::hypot(flat_mm, linear_travel)
                            : std::fabs(flat_mm);
    const double segments =
        std::max(1., std::floor(mm_of_travel / mmPerArcSegment_));

    // Generate coordinates
    const double theta_per_segment = angular_travel / segments;
    const double linear_per_segment = linear_travel / segments;

    const std::optional<double> asF =
        gcmd.params().find("F") ? std::optional<double>(gcmd.getFloat("F"))
                                : std::nullopt;

    double e_per_move = 0., e_base = 0.;
    if (asE.has_value()) {
        if (absoluteExtrude)
            e_base = currentPos[3];
        e_per_move = (*asE - e_base) / segments;
    }

    for (int i = 1; i <= static_cast<int>(segments); ++i) {
        const double dist_Helical = i * linear_per_segment;
        const double c_theta = i * theta_per_segment;
        const double cos_Ti = std::cos(c_theta);
        const double sin_Ti = std::sin(c_theta);
        r_P = -offset[0] * cos_Ti + offset[1] * sin_Ti;
        r_Q = -offset[0] * sin_Ti - offset[1] * cos_Ti;

        std::array<double, 3> c = {0., 0., 0.};
        c[alphaAxis] = center_P + r_P;
        c[betaAxis] = center_Q + r_Q;
        c[helicalAxis] = currentPos[helicalAxis] + dist_Helical;

        if (i == static_cast<int>(segments))
            c = targetPos;

        // Convert coords into G1 commands.  Upstream passes float
        // params; host params are strings, so format shortest-round-trip.
        ParamMap g1_params;
        g1_params.set("X", std::format("{}", c[0]));
        g1_params.set("Y", std::format("{}", c[1]));
        g1_params.set("Z", std::format("{}", c[2]));
        if (e_per_move != 0.) {
            g1_params.set("E",
                          std::format("{}", e_base + e_per_move));
            if (absoluteExtrude)
                e_base += e_per_move;
        }
        if (asF.has_value())
            g1_params.set("F", std::format("{}", *asF));
        auto g1_gcmd = gcode_->createGcodeCommand("G1", "G1", g1_params);
        gcodeMove_->cmdG1(*g1_gcmd);
    }
}

void registerGcodeArcsModule(ModuleRegistry& registry)
{
    registry.registerModule(
        "gcode_arcs", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<GCodeArcs>(config);
        });
}

} // namespace tether::klipper::host
