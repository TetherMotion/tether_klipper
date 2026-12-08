#include "tether/klipper/host/PrintStats.hpp"

#include <cmath>
#include <format>
#include <utility>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMove.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/Reactor.hpp"

namespace tether::klipper::host {

namespace {

/// Upstream gc_status['position'].e — element 3 of the 'position' array.
double statusEPosition(const StatusMap& status)
{
    auto it = status.items.find("position");
    if (it == status.items.end())
        return 0.;
    const StatusValue* pos = &it->second;
    // position is statusArray -> StatusList
    const StatusList* list = nullptr;
    if (const auto* lp = std::get_if<std::unique_ptr<StatusList>>(
            &pos->data))
        list = lp->get();
    if (!list || list->items.size() < 4)
        return 0.;
    const StatusValue& e = list->items[3];
    if (const auto* d = std::get_if<double>(&e.data))
        return *d;
    if (const auto* i = std::get_if<int64_t>(&e.data))
        return static_cast<double>(*i);
    return 0.;
}

double statusExtrudeFactor(const StatusMap& status)
{
    auto it = status.items.find("extrude_factor");
    if (it == status.items.end())
        return 1.;
    const StatusValue& v = it->second;
    if (const auto* d = std::get_if<double>(&v.data))
        return *d;
    if (const auto* i = std::get_if<int64_t>(&v.data))
        return static_cast<double>(*i);
    return 1.;
}

} // namespace

PrintStats::PrintStats(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    printer_ = config.getPrinter();

    // Upstream: self.gcode_move = printer.load_object(config, 'gcode_move')
    auto gcmObj = printer_->loadObject(config, "gcode_move");
    gcodeMove_ = dynamic_cast<GCodeMove*>(gcmObj.get());
    if (!gcodeMove_)
        throw ConfigError("print_stats requires a 'gcode_move' object");

    reset();

    auto gcodeObj = printer_->lookupObject("gcode", nullptr);
    auto* gcode = dynamic_cast<GcodeDispatch*>(gcodeObj.get());
    if (!gcode)
        throw ConfigError("print_stats requires the 'gcode' object");
    gcode->registerCommand(
        "SET_PRINT_STATS_INFO", [this](GcodeCommand& gcmd) {
            cmdSetPrintStatsInfo(gcmd);
        },
        false, "Pass slicer info like layer act and total to klipper");

    // Upstream printer.register_event_handler("extruder:activate_extruder", ...)
    printer_->registerEventHandler(
        "extruder:activate_extruder",
        [this](const EventArgs&) -> StatusValue {
            handleActivateExtruder();
            return statusNull();
        });
}

void PrintStats::refreshLastEpos()
{
    // Upstream: gc_status = self.gcode_move.get_status()
    //           self.last_epos = gc_status['position'].e
    lastEpos_ = statusEPosition(gcodeMove_->getStatus(
        printer_->reactor().monotonic()));
}

void PrintStats::handleActivateExtruder()
{
    refreshLastEpos();
}

void PrintStats::updateFilamentUsage(double eventtime)
{
    // Upstream _update_filament_usage(eventtime)
    StatusMap gcStatus = gcodeMove_->getStatus(eventtime);
    const double curEpos = statusEPosition(gcStatus);
    const double extrudeFactor = statusExtrudeFactor(gcStatus);
    if (extrudeFactor != 0.)
        filamentUsed_ += (curEpos - lastEpos_) / extrudeFactor;
    lastEpos_ = curEpos;
}

void PrintStats::setCurrentFile(const std::string& filename)
{
    reset();
    filename_ = filename;
}

void PrintStats::noteStart()
{
    const double curtime = printer_->reactor().monotonic();
    if (!printStartTime_.has_value())
        printStartTime_ = curtime;
    else if (lastPauseTime_.has_value())
    {
        // Update pause time duration
        prevPauseDuration_ += curtime - *lastPauseTime_;
        lastPauseTime_.reset();
    }
    // Reset last e-position
    refreshLastEpos();
    state_ = "printing";
    errorMessage_.clear();
}

void PrintStats::notePause()
{
    if (!lastPauseTime_.has_value())
    {
        const double curtime = printer_->reactor().monotonic();
        lastPauseTime_ = curtime;
        // update filament usage
        updateFilamentUsage(curtime);
    }
    if (state_ != "error")
        state_ = "paused";
}

void PrintStats::noteComplete() { noteFinish("complete"); }

void PrintStats::noteError(const std::string& message)
{
    noteFinish("error", message);
}

void PrintStats::noteCancel() { noteFinish("cancelled"); }

void PrintStats::noteFinish(const std::string& state,
                            const std::string& errorMessage)
{
    if (!printStartTime_.has_value())
        return;
    state_ = state;
    errorMessage_ = errorMessage;
    const double eventtime = printer_->reactor().monotonic();
    totalDuration_ = eventtime - *printStartTime_;
    if (filamentUsed_ < 0.0000001)
    {
        // No positive extrusion detected during print
        initDuration_ = totalDuration_ - prevPauseDuration_;
    }
    printStartTime_.reset();
}

void PrintStats::cmdSetPrintStatsInfo(GcodeCommand& gcmd)
{
    // Upstream cmd_SET_PRINT_STATS_INFO: get_int with the current info
    // value as default and minval=0; absent params keep prior state.
    const bool hasTotal = gcmd.params().find("TOTAL_LAYER") != nullptr;
    const bool hasCurrent = gcmd.params().find("CURRENT_LAYER") != nullptr;

    std::optional<int64_t> totalLayer =
        hasTotal ? std::optional<int64_t>(
                       gcmd.getInt("TOTAL_LAYER", 0, 0, std::nullopt))
                 : infoTotalLayer_;
    std::optional<int64_t> currentLayer =
        hasCurrent ? std::optional<int64_t>(
                         gcmd.getInt("CURRENT_LAYER", 0, 0, std::nullopt))
                   : infoCurrentLayer_;

    if (totalLayer.has_value() && *totalLayer == 0)
    {
        infoTotalLayer_.reset();
        infoCurrentLayer_.reset();
    }
    else if (totalLayer.has_value() && totalLayer != infoTotalLayer_)
    {
        infoTotalLayer_ = totalLayer;
        infoCurrentLayer_ = 0;
    }

    if (infoTotalLayer_.has_value() && currentLayer.has_value() &&
        currentLayer != infoCurrentLayer_)
    {
        infoCurrentLayer_ = std::min(*currentLayer, *infoTotalLayer_);
    }
}

void PrintStats::reset()
{
    filename_.clear();
    errorMessage_.clear();
    state_ = "standby";
    prevPauseDuration_ = 0.;
    lastEpos_ = 0.;
    filamentUsed_ = 0.;
    totalDuration_ = 0.;
    printStartTime_.reset();
    lastPauseTime_.reset();
    initDuration_ = 0.;
    infoTotalLayer_.reset();
    infoCurrentLayer_.reset();
}

StatusMap PrintStats::getStatus(double eventtime)
{
    double timePaused = prevPauseDuration_;
    if (printStartTime_.has_value())
    {
        if (lastPauseTime_.has_value())
        {
            // Calculate the total time spent paused during the print
            timePaused += eventtime - *lastPauseTime_;
        }
        else
        {
            // Accumulate filament if not paused
            updateFilamentUsage(eventtime);
        }
        totalDuration_ = eventtime - *printStartTime_;
        if (filamentUsed_ < 0.0000001)
        {
            // Track duration prior to extrusion
            initDuration_ = totalDuration_ - timePaused;
        }
    }
    const double printDuration =
        totalDuration_ - initDuration_ - timePaused;

    StatusMap out;
    out.items["filename"] = statusString(filename_);
    out.items["total_duration"] = statusDouble(totalDuration_);
    out.items["print_duration"] = statusDouble(printDuration);
    out.items["filament_used"] = statusDouble(filamentUsed_);
    out.items["state"] = statusString(state_);
    out.items["message"] = statusString(errorMessage_);
    {
        StatusMap info;
        info.items["total_layer"] =
            infoTotalLayer_.has_value()
                ? statusInt(*infoTotalLayer_)
                : statusNull();
        info.items["current_layer"] =
            infoCurrentLayer_.has_value()
                ? statusInt(*infoCurrentLayer_)
                : statusNull();
        out.items["info"] = statusObject(std::move(info));
    }
    return out;
}

void registerPrintStatsModule(ModuleRegistry& registry)
{
    registry.registerModule(
        "print_stats", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrintStats>(config);
        });
}

} // namespace tether::klipper::host
