// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file AxisTwistCompensation.cpp
 * @brief KLIPPY host port of klippy/extras/axis_twist_compensation.py.
 */

#include "tether/klipper/host/AxisTwistCompensation.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <format>
#include <numeric>

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/ManualProbe.hpp"
#include "tether/klipper/host/Probe.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/StatusTypes.hpp"
#include "tether/klipper/host/ToolHead.hpp"

namespace tether::klipper::host {

namespace {

constexpr double kDefaultHorizontalMoveZ = 5.;
constexpr double kDefaultSpeed = 50.;
constexpr int kDefaultSampleCount = 3;

GcodeDispatch* lookupGcode(Printer* printer)
{
    auto obj = printer->lookupObject("gcode", nullptr);
    auto* gcode = dynamic_cast<GcodeDispatch*>(obj.get());
    if (!gcode)
        throw ConfigError("axis_twist_compensation requires the 'gcode' "
                          "object");
    return gcode;
}

ToolHead* lookupToolHeadObj(Printer* printer)
{
    auto obj = printer->lookupObject("toolhead", nullptr);
    return dynamic_cast<ToolHead*>(obj.get());
}

/// Durable copy of a live gcode command for use inside reactor Tasks
/// (the stack GcodeCommand dies when the handler returns).
std::shared_ptr<GcodeCommand> durableGcmd(GcodeDispatch& gcode,
                                          GcodeCommand& gcmd)
{
    return gcode.createGcodeCommand(gcmd.command(), gcmd.commandLine(),
                                    gcmd.params());
}

/// Python str(float) for autosave values: integral doubles keep ".0".
std::string pyFloatStr(double v)
{
    std::string s = std::format("{}", v);
    if (s.find_first_of(".eEnN") == std::string::npos)
        s += ".0";
    return s;
}

/// Extract a string from a StatusValue ("" when not a string).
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

/// Report an async command failure the way GcodeDispatch::processCommands
/// does for a synchronous CommandError (respond_error + command_error
/// event).  Same helper shape as Probe.cpp/BedMesh.cpp.
void reportAsyncCommandError(Printer& printer, GcodeDispatch& gcode,
                             const std::string& /*cmdName*/,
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
    reportAsyncCommandError(printer, gcode, cmdName, msg);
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
        reportAsyncCommandError(printer, gcode, cmdName, e.what());
        co_return;
    }
    catch (const std::exception& e)
    {
        reportAsyncInternalError(printer, gcode, cmdName, e.what());
        co_return;
    }
}

} // namespace

// ===========================================================================
// AxisTwistCompensation
// ===========================================================================

AxisTwistCompensation::AxisTwistCompensation(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    printer_ = config.getPrinter();
    gcode_ = lookupGcode(printer_);

    horizontalMoveZ_ = config.getFloatOr("horizontal_move_z",
                                         kDefaultHorizontalMoveZ)
                           .value_or(kDefaultHorizontalMoveZ);
    speed_ = config.getFloatOr("speed", kDefaultSpeed)
                 .value_or(kDefaultSpeed);
    calibrateStartX_ = config.getFloatOr("calibrate_start_x", std::nullopt);
    calibrateEndX_ = config.getFloatOr("calibrate_end_x", std::nullopt);
    calibrateY_ = config.getFloatOr("calibrate_y", std::nullopt);
    zCompensations_ =
        config.getFloatListOr("z_compensations", std::vector<double>{})
            .value_or(std::vector<double>{});
    compensationStartX_ =
        config.getFloatOr("compensation_start_x", std::nullopt);
    compensationEndX_ =
        config.getFloatOr("compensation_end_x", std::nullopt);
    calibrateStartY_ = config.getFloatOr("calibrate_start_y", std::nullopt);
    calibrateEndY_ = config.getFloatOr("calibrate_end_y", std::nullopt);
    calibrateX_ = config.getFloatOr("calibrate_x", std::nullopt);
    zyCompensations_ =
        config.getFloatListOr("zy_compensations", std::vector<double>{})
            .value_or(std::vector<double>{});
    compensationStartY_ =
        config.getFloatOr("compensation_start_y", std::nullopt);
    compensationEndY_ =
        config.getFloatOr("compensation_end_y", std::nullopt);

    // Upstream: self.calibrater = Calibrater(self, config) then
    // register_event_handler("probe:update_results", ...).  The mutable
    // results list maps onto Printer::addProbeResultAdjuster.
    calibrater_ = std::make_unique<Calibrater>(*this, config);
    printer_->addProbeResultAdjuster(
        [this](std::vector<ProbeResult>& poslist) {
            updateZCompensationValue(poslist);
        });
}

void AxisTwistCompensation::clearCompensations(
    const std::optional<char>& axis)
{
    if (!axis.has_value()) {
        zCompensations_.clear();
        zyCompensations_.clear();
    } else if (*axis == 'X') {
        zCompensations_.clear();
    } else if (*axis == 'Y') {
        zyCompensations_.clear();
    }
}

double AxisTwistCompensation::getInterpolatedZCompensation(
    double coord, const std::vector<double>& zCompensations,
    double compStart, double compEnd) const
{
    const size_t sampleCount = zCompensations.size();
    if (sampleCount < 2)
        throw CommandError(
            "axis_twist_compensation requires at least 2 "
            "compensation samples");
    const double spacing = (compEnd - compStart) / (sampleCount - 1);
    double interpolateT = (coord - compStart) / spacing;
    int interpolateI = static_cast<int>(std::floor(interpolateT));
    interpolateI = std::clamp(interpolateI, 0,
                             static_cast<int>(sampleCount) - 2);
    interpolateT -= interpolateI;
    // bed_mesh.lerp(t, v0, v1) = (1 - t) * v0 + t * v1
    return (1. - interpolateT) * zCompensations[interpolateI] +
           interpolateT * zCompensations[interpolateI + 1];
}

void AxisTwistCompensation::updateZCompensationValue(
    std::vector<ProbeResult>& poslist)
{
    for (auto& pos : poslist) {
        double zo = 0.;
        if (!zCompensations_.empty() && compensationStartX_ &&
            compensationEndX_) {
            zo += getInterpolatedZCompensation(
                pos.bedX, zCompensations_, *compensationStartX_,
                *compensationEndX_);
        }
        if (!zyCompensations_.empty() && compensationStartY_ &&
            compensationEndY_) {
            zo += getInterpolatedZCompensation(
                pos.bedY, zyCompensations_, *compensationStartY_,
                *compensationEndY_);
        }
        // Upstream rebuilds the ProbeResult with bed_z + zo; every other
        // field is carried over unchanged.
        pos.bedZ += zo;
    }
}

// ===========================================================================
// Calibrater (upstream axis_twist_compensation.Calibrater)
// ===========================================================================

class AxisTwistCompensation::Calibrater {
public:
    Calibrater(AxisTwistCompensation& compensation, ConfigWrapper& config)
        : compensation_(&compensation)
    {
        printer_ = compensation.printer_;
        gcode_ = lookupGcode(printer_);
        // probe settings are set to none, until they are available
        liftSpeed_ = 0.;
        speed_ = compensation.speed_;
        horizontalMoveZ_ = compensation.horizontalMoveZ_;
        // Upstream point tuples (may contain None entries).
        xStartPoint_ = {compensation.calibrateStartX_,
                        compensation.calibrateY_};
        xEndPoint_ = {compensation.calibrateEndX_,
                      compensation.calibrateY_};
        yStartPoint_ = {compensation.calibrateX_,
                        compensation.calibrateStartY_};
        yEndPoint_ = {compensation.calibrateX_,
                      compensation.calibrateEndY_};
        configname_ = config.getName();

        // register events / gcode handlers (upstream _handle_connect +
        // _register_gcode_handlers)
        printer_->registerEventHandler(
            "klippy:connect",
            [this](const EventArgs&) -> StatusValue {
                handleConnect();
                return statusNull();
            });
        gcode_->registerCommand(
            "AXIS_TWIST_COMPENSATION_CALIBRATE",
            [this](GcodeCommand& gcmd) {
                auto durable = durableGcmd(*gcode_, gcmd);
                schedule(runGuarded(
                    cmdCalibrate(durable), *printer_, *gcode_,
                    "AXIS_TWIST_COMPENSATION_CALIBRATE"));
            },
            false,
            "Performs the x twist calibration wizard\n"
            "Measure z probe offset at n points along the x axis,\n"
            "and calculate x twist compensation");
    }

private:
    void schedule(Task<void> task)
    {
        pendingTasks_.push_back(std::move(task));
    }

    /// Upstream _handle_connect.
    void handleConnect()
    {
        auto obj = printer_->lookupObject("probe", nullptr);
        probe_ = dynamic_cast<PrinterProbe*>(obj.get());
        if (!probe_)
            throw ConfigError(
                "AXIS_TWIST_COMPENSATION requires [probe] to be defined");
        liftSpeed_ = probe_->getProbeParams(nullptr).liftSpeed;
    }

    /// Upstream _move_helper: 2-coord targets pad z=None; z moves run at
    /// lift_speed, XY moves at speed.
    void moveHelper(
        const std::vector<std::optional<double>>& coord,
        std::optional<double> overrideSpeed = std::nullopt)
    {
        ToolHead* toolhead = lookupToolHeadObj(printer_);
        if (!toolhead)
            throw ConfigError("toolhead object not available");
        std::vector<std::optional<double>> target = coord;
        while (target.size() < 3)
            target.push_back(std::nullopt);
        double speed = target[2].has_value() ? liftSpeed_ : speed_;
        if (overrideSpeed.has_value())
            speed = *overrideSpeed;
        toolhead->manualMove(target, speed);
    }

    /// Upstream cmd_AXIS_TWIST_COMPENSATION_CALIBRATE.
    Task<void> cmdCalibrate(std::shared_ptr<GcodeCommand> gcmd)
    {
        gcmd_ = gcmd;
        const auto offsets = probe_->getOffsets();
        const double probeXOffset = offsets[0];
        const double probeYOffset = offsets[1];
        const int sampleCount = static_cast<int>(
            gcmd->getInt("SAMPLE_COUNT", kDefaultSampleCount));
        const std::string axis = gcmd->get("AXIS", "X");

        // check for valid sample_count
        if (sampleCount < 2)
            throw CommandError("SAMPLE_COUNT to probe must be at least 2");

        // calculate the points we want to measure, returned as a list of
        // tuples (bed coordinates)
        std::vector<std::pair<double, double>> bedPoints;

        if (axis == "X") {
            compensation_->clearCompensations('X');
            if (!xStartPoint_[0] || !xEndPoint_[0] || !xStartPoint_[1])
                throw CommandError(
                    "AXIS_TWIST_COMPENSATION for X axis requires\n"
                    "calibrate_start_x, calibrate_end_x and calibrate_y\n"
                    "to be defined");
            const double startX = *xStartPoint_[0];
            const double endX = *xEndPoint_[0];
            const double y = *xStartPoint_[1];
            const double xAxisRange = endX - startX;
            const double intervalDist = xAxisRange / (sampleCount - 1);
            for (int i = 0; i < sampleCount; ++i) {
                const double x = startX + i * intervalDist;
                bedPoints.emplace_back(x, y);
            }
        } else if (axis == "Y") {
            compensation_->clearCompensations('Y');
            if (!yStartPoint_[0] || !yEndPoint_[1] || !yStartPoint_[1])
                throw CommandError(
                    "AXIS_TWIST_COMPENSATION for Y axis requires\n"
                    "calibrate_start_y, calibrate_end_y and calibrate_x\n"
                    "to be defined");
            const double x = *yStartPoint_[0];
            const double startY = *yStartPoint_[1];
            const double endY = *yEndPoint_[1];
            const double yAxisRange = endY - startY;
            const double intervalDist = yAxisRange / (sampleCount - 1);
            for (int i = 0; i < sampleCount; ++i) {
                const double y = startY + i * intervalDist;
                bedPoints.emplace_back(x, y);
            }
        } else {
            throw CommandError(
                "AXIS_TWIST_COMPENSATION_CALIBRATE: Invalid axis.");
        }

        currentAxis_ = axis;
        testPoints_ = bedPoints;
        for (auto& p : testPoints_) {
            p.first -= probeXOffset;
            p.second -= probeYOffset;
        }
        bedPoints_ = bedPoints;

        // verify no other manual probe is in progress
        verifyNoManualProbe(*printer_);

        // begin calibration
        currentPointIndex_ = 0;
        results_.clear();
        co_await calibration();
        co_return;
    }

    /// Upstream _calibration: probe one point, lift, move nozzle over the
    /// bed point, then start the interactive manual probe.
    Task<void> calibration()
    {
        gcmd_->responder()->respondInfo(std::format(
            "AXIS_TWIST_COMPENSATION_CALIBRATE: Probing point {} of {}",
            currentPointIndex_ + 1, testPoints_.size()));

        // horizontal_move_z (to prevent probe trigger or hitting bed)
        moveHelper({std::nullopt, std::nullopt, horizontalMoveZ_});

        // move to point to probe
        moveHelper({testPoints_[currentPointIndex_].first,
                    testPoints_[currentPointIndex_].second,
                    std::nullopt});

        // probe the point
        const ProbeResult pos = co_await runSingleProbe(*probe_, gcmd_);
        currentMeasuredZ_ = pos.bedZ;

        // horizontal_move_z (to prevent probe trigger or hitting bed)
        moveHelper({std::nullopt, std::nullopt, horizontalMoveZ_});

        // move the nozzle over the position that was just probed
        moveHelper({bedPoints_[currentPointIndex_].first,
                    bedPoints_[currentPointIndex_].second});

        // start the manual (nozzle) probe; the finalize callback either
        // aborts, finishes, or schedules the next point's calibration.
        ManualProbeHelper::create(
            *printer_, gcmd_,
            [this](const std::optional<ProbeResult>& mpresult) {
                manualProbeCallback(mpresult);
            });
        co_return;
    }

    /// Upstream _manual_probe_callback_factory's callback.
    void manualProbeCallback(const std::optional<ProbeResult>& mpresult)
    {
        if (!mpresult.has_value()) {
            // probe was cancelled
            gcode_->respondInfo(
                "AXIS_TWIST_COMPENSATION_CALIBRATE: Probe cancelled, "
                "calibration aborted");
            return;
        }
        const double zOffset = currentMeasuredZ_ - mpresult->bedZ;
        results_.push_back(zOffset);
        const bool isEnd =
            currentPointIndex_ == testPoints_.size() - 1;
        if (isEnd) {
            finalizeCalibration();
        } else {
            // move to next point
            ++currentPointIndex_;
            schedule(calibration());
        }
    }

    /// Upstream _finalize_calibration.
    void finalizeCalibration()
    {
        // calculate average of results
        const double avg =
            std::accumulate(results_.begin(), results_.end(), 0.) /
            static_cast<double>(results_.size());
        // subtract average from each result so that they are independent
        // of z_offset
        for (auto& r : results_)
            r = avg - r;

        // save the config
        if (auto* configfile = dynamic_cast<PrinterConfig*>(
                printer_->lookupObject("configfile", nullptr).get())) {
            std::string valuesAsStr;
            for (size_t i = 0; i < results_.size(); ++i) {
                if (i)
                    valuesAsStr += ", ";
                valuesAsStr += std::format("{:.6f}", results_[i]);
            }
            if (currentAxis_ == "X") {
                configfile->set(configname_, "z_compensations",
                                valuesAsStr);
                configfile->set(
                    configname_, "compensation_start_x",
                    pyFloatStr(*xStartPoint_[0]));
                configfile->set(configname_, "compensation_end_x",
                                pyFloatStr(*xEndPoint_[0]));
            } else {
                configfile->set(configname_, "zy_compensations",
                                valuesAsStr);
                configfile->set(
                    configname_, "compensation_start_y",
                    pyFloatStr(*yStartPoint_[1]));
                configfile->set(configname_, "compensation_end_y",
                                pyFloatStr(*yEndPoint_[1]));
            }
        }
        if (currentAxis_ == "X") {
            compensation_->zCompensations_ = results_;
            compensation_->compensationStartX_ = xStartPoint_[0];
            compensation_->compensationEndX_ = xEndPoint_[0];
        } else {
            compensation_->zyCompensations_ = results_;
            compensation_->compensationStartY_ = yStartPoint_[1];
            compensation_->compensationEndY_ = yEndPoint_[1];
        }

        gcode_->respondInfo(
            "AXIS_TWIST_COMPENSATION state has been saved "
            "for the current session.  The SAVE_CONFIG command will "
            "update the printer config file and restart the printer.");
        // output result — upstream "%s" list repr + "%f" mean
        std::string listRepr = "[";
        for (size_t i = 0; i < results_.size(); ++i) {
            if (i)
                listRepr += ", ";
            listRepr += pyFloatStr(results_[i]);
        }
        listRepr += "]";
        gcmd_->responder()->respondInfo(std::format(
            "AXIS_TWIST_COMPENSATION_CALIBRATE: Calibration complete, "
            "offsets: {}, mean z_offset: {:.6f}",
            listRepr, avg));
    }

    AxisTwistCompensation* compensation_ = nullptr;
    Printer* printer_ = nullptr;
    PrinterProbe* probe_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;

    double liftSpeed_ = 0.;
    double speed_ = 0.;
    double horizontalMoveZ_ = 0.;

    /// Upstream start/end point tuples (optional entries = None).
    std::array<std::optional<double>, 2> xStartPoint_, xEndPoint_;
    std::array<std::optional<double>, 2> yStartPoint_, yEndPoint_;

    std::vector<double> results_;
    size_t currentPointIndex_ = 0;
    std::shared_ptr<GcodeCommand> gcmd_;
    std::string configname_;
    std::string currentAxis_;
    double currentMeasuredZ_ = 0.;

    /// Per-calibration point lists (upstream closure-captured args).
    std::vector<std::pair<double, double>> testPoints_, bedPoints_;
    std::vector<Task<void>> pendingTasks_;
};

// ===========================================================================
// Module registration
// ===========================================================================

void registerAxisTwistCompensationModule(ModuleRegistry& registry)
{
    registry.registerModule(
        "axis_twist_compensation", ModuleKind::Singleton,
        [](ConfigWrapper& config) {
            return std::make_shared<AxisTwistCompensation>(config);
        });
}

} // namespace tether::klipper::host
