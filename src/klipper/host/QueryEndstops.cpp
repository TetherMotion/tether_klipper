/**
 * @file QueryEndstops.cpp
 * @brief KLIPPY-031 — klippy/extras/query_endstops.py port.
 */

#include "tether/klipper/host/QueryEndstops.hpp"

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/ToolHead.hpp"

namespace tether::klipper::host {

QueryEndstops::QueryEndstops(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , printer_(config.getPrinter())
{
    // Register webhook if server is available (upstream webhooks module
    // may not exist in this build).
    auto gcode = std::dynamic_pointer_cast<GcodeDispatch>(
        printer_->lookupObject("gcode", nullptr));
    if (!gcode)
        throw ConfigError("gcode object not available");
    gcode->registerCommand("QUERY_ENDSTOPS",
                           [this](GcodeCommand& g) { cmdQueryEndstops(g); },
                           false, "Report on the status of each endstop");
    gcode->registerCommand("M119",
                           [this](GcodeCommand& g) { cmdQueryEndstops(g); });
}

void QueryEndstops::registerEndstop(IEndstop* endstop,
                                    const std::string& name)
{
    endstops_.push_back({endstop, name});
}

StatusMap QueryEndstops::getStatus(double /*eventtime*/)
{
    StatusMap queries;
    for (const auto& [name, value] : lastState_)
        queries.items[name] = statusInt(value);
    StatusMap res;
    res.items["last_query"] = statusObject(std::move(queries));
    return res;
}

void QueryEndstops::cmdQueryEndstops(GcodeCommand& gcmd)
{
    auto th = dynamic_cast<ToolHead*>(
        printer_->lookupObject("toolhead", nullptr).get());
    if (!th)
        throw CommandError("toolhead not available");
    const double printTime = th->getLastMoveTime();
    IGcodeResponder* responder = gcmd.responder();
    pendingQueries_.push_back(queryAll(printTime, responder));
}

host::Task<void> QueryEndstops::queryAll(double printTime,
                                         IGcodeResponder* responder)
{
    lastState_.clear();
    for (auto& [endstop, name] : endstops_) {
        const int value = co_await endstop->queryEndstop(printTime);
        lastState_.push_back({name, value});
    }
    std::string msg;
    for (size_t i = 0; i < lastState_.size(); ++i) {
        if (i)
            msg += ' ';
        msg += lastState_[i].first;
        msg += ':';
        msg += lastState_[i].second ? "TRIGGERED" : "open";
    }
    if (responder)
        responder->respondRaw(msg);
    co_return;
}

} // namespace tether::klipper::host
