// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file DeltaCalibrate.cpp
 * @brief 'delta_calibrate' module — port of
 * klippy/extras/delta_calibrate.py (pinned Klipper commit ce7002b):
 * DELTA_CALIBRATE / DELTA_ANALYZE and the mathutil coordinate-descent
 * solver (run as a reactor Task instead of a subprocess).
 */

#include "tether/klipper/host/DeltaCalibrate.hpp"

#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/host/kinematics/DeltaKinematics.hpp"
#include "tether/klipper/host/kinematics/RotaryDeltaKinematics.hpp"

namespace tether::klipper::host {

namespace {

/// Coroutine sleep until an absolute reactor monotonic time (same
/// pattern as AdcSensorModules.cpp's file-local helper).
Task<void> sleepUntil(Reactor& reactor, double wakeTime)
{
    Completion<void> done(reactor);
    reactor.registerTimer(
        [done](double) -> double {
            done.complete();
            return Reactor::NEVER;
        },
        wakeTime);
    co_await done;
}

GcodeDispatch* lookupGcode(Printer& printer)
{
    auto obj = printer.lookupObject("gcode", nullptr);
    return obj ? dynamic_cast<GcodeDispatch*>(obj.get()) : nullptr;
}

ToolHead* lookupToolHead(Printer& printer)
{
    auto obj = printer.lookupObject("toolhead", nullptr);
    return obj ? dynamic_cast<ToolHead*>(obj.get()) : nullptr;
}

/// Durable copy of a live gcode command for use inside reactor Tasks.
std::shared_ptr<GcodeCommand> durableGcmd(GcodeDispatch& gcode,
                                          GcodeCommand& gcmd)
{
    return gcode.createGcodeCommand(gcmd.command(), gcmd.commandLine(),
                                    gcmd.params());
}

std::string trimCopy(const std::string& s)
{
    const size_t b = s.find_first_not_of(" \t\n\r\f\v");
    if (b == std::string::npos)
        return {};
    const size_t e = s.find_last_not_of(" \t\n\r\f\v");
    return s.substr(b, e - b + 1);
}

std::vector<std::string> splitLines(const std::string& s)
{
    std::vector<std::string> out;
    size_t pos = 0;
    while (pos <= s.size()) {
        const size_t nl = s.find('\n', pos);
        if (nl == std::string::npos) {
            out.push_back(s.substr(pos));
            break;
        }
        out.push_back(s.substr(pos, nl - pos));
        pos = nl + 1;
    }
    return out;
}

/// Report an async command failure the way GcodeDispatch does for a
/// synchronous CommandError (same mapping as Probe.cpp's runGuarded).
void reportAsyncCommandError(Printer& printer, GcodeDispatch& gcode,
                             const std::string& msg)
{
    printer.log(msg);
    const std::string stripped = trimCopy(msg);
    const auto lines = splitLines(stripped);
    if (lines.size() > 1) {
        std::string joined;
        for (size_t i = 0; i < lines.size(); ++i) {
            if (i)
                joined += '\n';
            joined += lines[i];
        }
        gcode.respondInfo(joined, false);
    }
    gcode.respondRaw("!! " + (lines.empty() ? std::string() : lines.front()));
    printer.sendEvent("gcode:command_error");
}

void reportAsyncInternalError(Printer& printer, GcodeDispatch& gcode,
                              const std::string& cmdName,
                              const std::string& msg)
{
    const std::string full =
        "Internal error on command:\"" + cmdName + "\"";
    printer.log(full);
    printer.invokeShutdown(full);
    printer.log(msg);
    reportAsyncCommandError(printer, gcode, msg);
}

/// Await @p task inside a fire-and-forget reactor Task, mapping
/// exceptions onto the synchronous-dispatcher error paths.
Task<void> runGuarded(Task<void> task, Printer& printer,
                      GcodeDispatch& gcode, std::string cmdName)
{
    try
    {
        co_await task;
        co_return;
    }
    catch (const CommandError& e)
    {
        reportAsyncCommandError(printer, gcode, e.what());
        co_return;
    }
    catch (const std::exception& e)
    {
        reportAsyncInternalError(printer, gcode, cmdName, e.what());
        co_return;
    }
}

/// Python str(float) for autosave values: integral doubles keep ".0".
std::string pyFloatStr(double v)
{
    std::string s = std::format("{}", v);
    if (s.find_first_of(".eEnN") == std::string::npos)
        s += ".0";
    return s;
}

std::string formatStablePos(const std::array<double, 3>& spos)
{
    return std::format("{:.3f},{:.3f},{:.3f}", spos[0], spos[1], spos[2]);
}

/// Split a DELTA_ANALYZE comma parameter into floats (upstream
/// data.split(',') + float()).
std::vector<double> parseMeasureParam(const std::string& data,
                                      const std::string& name)
{
    std::vector<double> out;
    size_t pos = 0;
    while (pos <= data.size()) {
        const size_t comma = data.find(',', pos);
        const std::string part =
            data.substr(pos, comma == std::string::npos
                                   ? std::string::npos
                                   : comma - pos);
        try
        {
            // std::stod tolerates surrounding whitespace like float().
            out.push_back(std::stod(part));
        }
        catch (const std::exception&)
        {
            throw CommandError("Unable to parse parameter '" + name + "'");
        }
        if (comma == std::string::npos)
            break;
        pos = comma + 1;
    }
    return out;
}

} // namespace

// ---------------------------------------------------------------------------
// PrinterDeltaCalibrate
// ---------------------------------------------------------------------------

PrinterDeltaCalibrate::PrinterDeltaCalibrate(ConfigWrapper& config)
    : PrinterObject(config.getPrinter()), printer_(config.getPrinter())
{
    gcode_ = lookupGcode(*printer_);
    if (!gcode_)
        throw ConfigError("gcode object not available");
    printer_->registerEventHandler(
        "klippy:connect", [this](const EventArgs&) -> StatusValue {
            handleConnect();
            return statusNull();
        });

    // Calculate default probing points (upstream radius + scatter).
    const double radius = config.getFloat("radius", std::nullopt,
                                          std::nullopt, 0., std::nullopt);
    std::vector<std::array<double, 2>> points = {{0., 0.}};
    const std::vector<double> scatter = {.95, .90, .85,
                                         .70, .75, .80};
    for (int i = 0; i < 6; ++i) {
        const double r = (90. + 60. * i) * M_PI / 180.;
        const double dist = radius * scatter[i];
        points.push_back({std::cos(r) * dist, std::sin(r) * dist});
    }
    probeHelper_ = std::make_unique<ProbePointsHelper>(
        config,
        [this](const std::vector<ProbeResult>& positions) {
            return probeFinalize(positions);
        },
        points);
    probeHelper_->minimumPoints(3);

    // Restore probe stable positions.
    for (int i = 0; i < 999; ++i) {
        const auto height = config.getFloatOr(
            "height" + std::to_string(i), std::nullopt);
        if (!height.has_value())
            break;
        // heightN_pos lives in the same section as heightN.
        auto posOpt = config.getFloatListOr(
            "height" + std::to_string(i) + "_pos", std::nullopt, ",", 3);
        if (!posOpt.has_value() || posOpt->size() != 3)
            throw ConfigError("Unable to parse option 'height" +
                              std::to_string(i) + "_pos' in section '" +
                              config.getName() + "'");
        lastProbePositions_.emplace_back(
            *height, std::array<double, 3>{(*posOpt)[0], (*posOpt)[1],
                                           (*posOpt)[2]});
    }
    // Restore manually entered heights.
    for (int i = 0; i < 999; ++i) {
        const auto height = config.getFloatOr(
            "manual_height" + std::to_string(i), std::nullopt);
        if (!height.has_value())
            break;
        auto posOpt = config.getFloatListOr(
            "manual_height" + std::to_string(i) + "_pos", std::nullopt,
            ",", 3);
        if (!posOpt.has_value() || posOpt->size() != 3)
            throw ConfigError("Unable to parse option 'manual_height" +
                              std::to_string(i) + "_pos' in section '" +
                              config.getName() + "'");
        manualHeights_.emplace_back(
            *height, std::array<double, 3>{(*posOpt)[0], (*posOpt)[1],
                                           (*posOpt)[2]});
    }
    // Restore distance measurements.
    for (int i = 0; i < 999; ++i) {
        const auto dist = config.getFloatOr(
            "distance" + std::to_string(i), std::nullopt);
        if (!dist.has_value())
            break;
        auto p1 = config.getFloatList(
            "distance" + std::to_string(i) + "_pos1", ",", 3);
        auto p2 = config.getFloatList(
            "distance" + std::to_string(i) + "_pos2", ",", 3);
        lastDistances_.emplace_back(
            *dist, std::array<double, 3>{p1[0], p1[1], p1[2]},
            std::array<double, 3>{p2[0], p2[1], p2[2]});
    }

    gcode_->registerCommand(
        "DELTA_CALIBRATE",
        [this](GcodeCommand& gcmd) { cmdDeltaCalibrate(gcmd); }, false,
        "Delta calibration script");
    gcode_->registerCommand(
        "DELTA_ANALYZE",
        [this](GcodeCommand& gcmd) { cmdDeltaAnalyze(gcmd); }, false,
        "Extended delta calibration tool");
}

void PrinterDeltaCalibrate::handleConnect()
{
    ToolHead* toolhead = lookupToolHead(*printer_);
    if (!toolhead)
        throw ConfigError("toolhead object not available");
    Kinematics* kin = toolhead->getKinematics();
    kin_ = kin;
    if (!dynamic_cast<DeltaKinematics*>(kin) &&
        !dynamic_cast<RotaryDeltaKinematics*>(kin))
        throw ConfigError("Delta calibrate is only for delta printers");
}

std::string PrinterDeltaCalibrate::probeFinalize(
    const std::vector<ProbeResult>& positions)
{
    // Convert positions into (z_offset, stable_position) pairs.
    std::vector<DeltaHeightEntry> probePositions;
    probePositions.reserve(positions.size());
    for (const auto& p : positions) {
        const Coord testPos{p.testX, p.testY, p.testZ};
        probePositions.emplace_back(p.testZ - p.bedZ,
                                    calcStablePosition(testPos));
    }
    schedule(calculateParams(probePositions, lastDistances_));
    return "";
}

// -- mathutil.coordinate_descent (coroutine: yields + progress reports) ----

Task<std::map<std::string, double>> detail::deltaCoordinateDescent(
    Reactor& reactor, Printer& printer, GcodeDispatch* gcode,
    const std::vector<std::string>& adjParams,
    std::map<std::string, double> params,
    const std::function<double(const std::map<std::string, double>&)>&
        errorFunc)
{
    // Define potential changes.
    std::map<std::string, double> dp;
    for (const auto& name : adjParams)
        dp[name] = 1.;
    double bestErr = errorFunc(params);
    printer.log("Coordinate descent initial error: " +
                std::to_string(bestErr));

    const double threshold = 0.00001;
    int rounds = 0;
    double dpSum = 0.;
    for (const auto& [n, v] : dp)
        dpSum += v;
    double lastReport = reactor.monotonic();

    while (dpSum > threshold && rounds < 10000) {
        ++rounds;
        for (const auto& paramName : adjParams) {
            const double orig = params[paramName];
            params[paramName] = orig + dp[paramName];
            double err = errorFunc(params);
            if (err < bestErr) {
                bestErr = err;
                dp[paramName] *= 1.1;
                continue;
            }
            params[paramName] = orig - dp[paramName];
            err = errorFunc(params);
            if (err < bestErr) {
                bestErr = err;
                dp[paramName] *= 1.1;
                continue;
            }
            params[paramName] = orig;
            dp[paramName] *= 0.9;
        }
        // Yield periodically so the reactor (and gcode) stays live —
        // upstream ran the descent in a subprocess.
        if ((rounds & 0x3F) == 0) {
            const double now = reactor.monotonic();
            if (now > lastReport + 5.) {
                lastReport = now;
                if (gcode)
                    gcode->respondInfo("Working on calibration...",
                                       false);
            }
            co_await sleepUntil(reactor, now);
        }
        dpSum = 0.;
        for (const auto& [n, v] : dp)
            dpSum += v;
    }
    printer.log("Coordinate descent best_err: " +
                std::to_string(bestErr) + "  rounds: " +
                std::to_string(rounds));
    co_return params;
}

// -- calculate_params ---------------------------------------------------------

template<typename CalibT>
Task<void> PrinterDeltaCalibrate::calculateParamsImpl(
    const CalibT* odp,
    const std::vector<DeltaHeightEntry>& probePositions,
    const std::vector<DeltaDistanceEntry>& distances)
{
    std::vector<DeltaHeightEntry> heightPositions = manualHeights_;
    heightPositions.insert(heightPositions.end(),
                           probePositions.begin(),
                           probePositions.end());

    const auto [adjParams, params] =
        odp->coordinateDescentParams(!distances.empty());
    printer_->log("Calculating delta_calibrate with:\n" +
                  std::to_string(heightPositions.size()) +
                  " height positions, " + std::to_string(distances.size()) +
                  " distances");

    double zWeight = 1.;
    if (!distances.empty())
        zWeight = static_cast<double>(distances.size()) /
                  (detail::kDeltaMeasureWeight *
                   static_cast<double>(probePositions.size()));

    auto errorFunc =
        [&](const std::map<std::string, double>& p) -> double {
        try
        {
            const auto newdp = odp->newCalibration(p);
            double totalError = 0.;
            for (const auto& [zOffset, stablePos] : heightPositions) {
                const Coord pos =
                    newdp.getPositionFromStable(stablePos);
                const double dz = pos[2] - zOffset;
                totalError += dz * dz;
            }
            totalError *= zWeight;
            for (const auto& [dist, spos1, spos2] : distances) {
                const Coord p1 = newdp.getPositionFromStable(spos1);
                const Coord p2 = newdp.getPositionFromStable(spos2);
                const double dx = p1[0] - p2[0];
                const double dy = p1[1] - p2[1];
                const double dz = p1[2] - p2[2];
                const double d = std::sqrt(dx * dx + dy * dy + dz * dz);
                const double dd = d - dist;
                totalError += dd * dd;
            }
            return totalError;
        }
        catch (...)
        {
            return 9999999999999.9;
        }
    };

    auto newParams = co_await detail::deltaCoordinateDescent(
        printer_->reactor(), *printer_, gcode_, adjParams, params,
        errorFunc);
    printer_->log("Calculated delta_calibrate parameters");

    const auto newdp = odp->newCalibration(newParams);
    for (const auto& [zOffset, spos] : heightPositions) {
        const double origZ =
            odp->getPositionFromStable(spos)[2];
        const double newZ =
            newdp.getPositionFromStable(spos)[2];
        printer_->log(std::format(
            "height orig: {:.6f} new: {:.6f} goal: {:.6f}", origZ,
            newZ, zOffset));
    }
    for (const auto& [dist, spos1, spos2] : distances) {
        const Coord o1 = odp->getPositionFromStable(spos1);
        const Coord o2 = odp->getPositionFromStable(spos2);
        const double origDist = std::sqrt(
            (o1[0] - o2[0]) * (o1[0] - o2[0]) +
            (o1[1] - o2[1]) * (o1[1] - o2[1]) +
            (o1[2] - o2[2]) * (o1[2] - o2[2]));
        const Coord n1 = newdp.getPositionFromStable(spos1);
        const Coord n2 = newdp.getPositionFromStable(spos2);
        const double newDist = std::sqrt(
            (n1[0] - n2[0]) * (n1[0] - n2[0]) +
            (n1[1] - n2[1]) * (n1[1] - n2[1]) +
            (n1[2] - n2[2]) * (n1[2] - n2[2]));
        printer_->log(std::format(
            "distance orig: {:.6f} new: {:.6f} goal: {:.6f}",
            origDist, newDist, dist));
    }

    // Store results for SAVE_CONFIG.
    auto* configfile = dynamic_cast<PrinterConfig*>(
        printer_->lookupObject("configfile", nullptr).get());
    if (!configfile)
        throw ConfigError("configfile object not available");
    newdp.saveState(*printer_);
    configfile->autosave().removeSection("delta_calibrate");
    for (size_t i = 0; i < probePositions.size(); ++i) {
        const auto& [z, spos] = probePositions[i];
        configfile->set("delta_calibrate", "height" + std::to_string(i),
                        pyFloatStr(z));
        configfile->set("delta_calibrate",
                        "height" + std::to_string(i) + "_pos",
                        formatStablePos(spos));
    }
    for (size_t i = 0; i < manualHeights_.size(); ++i) {
        const auto& [z, spos] = manualHeights_[i];
        configfile->set("delta_calibrate",
                        "manual_height" + std::to_string(i),
                        pyFloatStr(z));
        configfile->set("delta_calibrate",
                        "manual_height" + std::to_string(i) + "_pos",
                        formatStablePos(spos));
    }
    for (size_t i = 0; i < distances.size(); ++i) {
        const auto& [dist, spos1, spos2] = distances[i];
        configfile->set("delta_calibrate", "distance" + std::to_string(i),
                        pyFloatStr(dist));
        configfile->set("delta_calibrate",
                        "distance" + std::to_string(i) + "_pos1",
                        formatStablePos(spos1));
        configfile->set("delta_calibrate",
                        "distance" + std::to_string(i) + "_pos2",
                        formatStablePos(spos2));
    }

    gcode_->respondInfo(
        "The SAVE_CONFIG command will update the printer config file\n"
        "with these parameters and restart the printer.");
    co_return;
}

Task<void> PrinterDeltaCalibrate::calculateParams(
    std::vector<DeltaHeightEntry> probePositions,
    std::vector<DeltaDistanceEntry> distances)
{
    if (auto* dk = dynamic_cast<DeltaKinematics*>(kin_)) {
        // getCalibration() returns by value — keep the copy alive in
        // this coroutine frame across the descent.
        DeltaCalibration odp = dk->getCalibration();
        co_await calculateParamsImpl(&odp, probePositions, distances);
    }
    else if (auto* rk = dynamic_cast<RotaryDeltaKinematics*>(kin_)) {
        // getCalibration() returns a const ref owned by the
        // kinematics object (printer lifetime).
        co_await calculateParamsImpl(&rk->getCalibration(),
                                     probePositions, distances);
    }
    else
    {
        throw CommandError("Delta calibrate is only for delta printers");
    }
    co_return;
}

// -- Commands -----------------------------------------------------------------

void PrinterDeltaCalibrate::cmdDeltaCalibrate(GcodeCommand& gcmd)
{
    auto durable = durableGcmd(*gcode_, gcmd);
    auto task = runGuarded(
        [this, durable]() -> Task<void> {
            co_await probeHelper_->startProbe(durable);
            co_return;
        }(),
        *printer_, *gcode_, gcmd.command());
    schedule(std::move(task));
}

void PrinterDeltaCalibrate::cmdDeltaAnalyze(GcodeCommand& gcmd)
{
    // Check for manual height entry.
    if (const std::string* mh = gcmd.params().find("MANUAL_HEIGHT")) {
        double height;
        try
        {
            height = std::stod(*mh);
        }
        catch (const std::exception&)
        {
            throw CommandError("Unable to parse MANUAL_HEIGHT");
        }
        addManualHeight(height);
        return;
    }
    // Parse distance measurements.
    struct MeasureSpec {
        const char* name;
        size_t count;
    };
    static const MeasureSpec kSpecs[] = {
        {"CENTER_DISTS", 6},
        {"CENTER_PILLAR_WIDTHS", 3},
        {"OUTER_DISTS", 6},
        {"OUTER_PILLAR_WIDTHS", 6},
        {"SCALE", 1},
    };
    for (const auto& spec : kSpecs) {
        const std::string* data = gcmd.params().find(spec.name);
        if (!data)
            continue;
        auto parts = parseMeasureParam(*data, spec.name);
        if (parts.size() != spec.count)
            throw CommandError(
                std::string("Parameter '") + spec.name + "' must have " +
                std::to_string(spec.count) + " values");
        deltaAnalyzeEntry_[spec.name] = std::move(parts);
        printer_->log(std::string("DELTA_ANALYZE ") + spec.name + " = " +
                      *data);
    }
    // Perform analysis if requested.
    const std::string* action = gcmd.params().find("CALIBRATE");
    if (action) {
        if (*action != "extended")
            throw CommandError("Unknown calibrate action");
        doExtendedCalibration();
    }
}

void PrinterDeltaCalibrate::addManualHeight(double height)
{
    ToolHead* toolhead = lookupToolHead(*printer_);
    if (!toolhead)
        throw ConfigError("toolhead object not available");
    toolhead->flushStepGeneration();
    Kinematics* kin = toolhead->getKinematics();
    StepperPositions kinSpos;
    for (MCUStepper* s : kin->getSteppers())
        kinSpos[s->getName()] = s->getCommandedPosition();
    const Coord kinPos = kin->calcPosition(kinSpos);
    const auto stablePos = calcStablePosition(kinPos);
    manualHeights_.emplace_back(height, stablePos);
    gcode_->respondInfo(std::format(
        "Adding manual height: {:.3f},{:.3f},{:.3f} is actually z={:.3f}",
        kinPos[0], kinPos[1], kinPos[2], height));
}

// -- measurements_to_distances (upstream module-level helper) -----------------

void PrinterDeltaCalibrate::doExtendedCalibration()
{
    std::vector<DeltaDistanceEntry> distances;
    if (deltaAnalyzeEntry_.size() <= 1) {
        distances = lastDistances_;
    }
    else if (deltaAnalyzeEntry_.size() < 5)
    {
        throw CommandError("Not all measurements provided");
    }
    else
    {
        // Upstream kin.get_calibration() duck-typed dispatch.
        if (auto* dk = dynamic_cast<const DeltaKinematics*>(kin_)) {
            // Copy so the temporary lives for the duration of the call.
            DeltaCalibration calib = dk->getCalibration();
            distances = detail::deltaMeasurementsToDistances(
                deltaAnalyzeEntry_, calib);
        }
        else if (auto* rk =
                 dynamic_cast<const RotaryDeltaKinematics*>(kin_))
            distances = detail::deltaMeasurementsToDistances(
                deltaAnalyzeEntry_, rk->getCalibration());
        else
            throw ConfigError(
                "Delta calibrate is only for delta printers");
    }
    if (lastProbePositions_.empty())
        throw CommandError(
            "Must run basic calibration with DELTA_CALIBRATE first");
    auto task = runGuarded(
        calculateParams(lastProbePositions_, distances), *printer_,
        *gcode_, "DELTA_ANALYZE");
    schedule(std::move(task));
}

std::array<double, 3> PrinterDeltaCalibrate::calcStablePosition(
    const Coord& coord) const
{
    // Upstream kin.get_calibration().calc_stable_position(coord) —
    // duck-typed dispatch on the connected delta kinematics.
    if (auto* dk = dynamic_cast<const DeltaKinematics*>(kin_)) {
        DeltaCalibration calib = dk->getCalibration();
        return calib.calcStablePosition(coord);
    }
    if (auto* rk = dynamic_cast<const RotaryDeltaKinematics*>(kin_))
        return rk->getCalibration().calcStablePosition(coord);
    throw ConfigError("Delta calibrate is only for delta printers");
}

void registerDeltaCalibrateModule(ModuleRegistry& registry)
{
    registry.registerModule(
        "delta_calibrate", ModuleKind::Singleton,
        [](ConfigWrapper& config) {
            return std::make_shared<PrinterDeltaCalibrate>(config);
        });
}

} // namespace tether::klipper::host
