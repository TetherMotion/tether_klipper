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
#include "tether/klipper/host/Webhooks.hpp"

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
    // Upstream registers the "query_endstops/status" webhooks endpoint
    // unconditionally (it would fail at load without the webhooks object).
    auto whObj = printer_->lookupObject("webhooks", nullptr);
    auto* wh = dynamic_cast<Webhooks*>(whObj.get());
    if (!wh)
        throw ConfigError(
            "query_endstops requires a 'webhooks' printer object");
    wh->registerEndpoint("query_endstops/status",
                         [this, wh](WebRequest& req) {
                             handleWebRequest(*wh, req);
                         });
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

void QueryEndstops::handleWebRequest(Webhooks& webhooks, WebRequest& req)
{
    // Upstream _handle_web_request runs the MCU queries synchronously
    // (query_cmd.send blocks the reactor).  master queries are
    // coroutines, so the request is deferred and completed when the
    // query task finishes.
    auto client = req.client();
    // StatusValue is move-only; the WebRequest dies when handleRequest
    // returns, so the id is deep-copied into the deferred task.
    std::optional<StatusValue> id;
    if (req.id().has_value())
        id = cloneStatusValue(*req.id());
    req.defer();
    auto th = dynamic_cast<ToolHead*>(
        printer_->lookupObject("toolhead", nullptr).get());
    if (!th) {
        webhooks.sendDeferredError(client, id, "toolhead not available");
        return;
    }
    pendingQueries_.push_back(queryAllWeb(
        th->getLastMoveTime(), webhooks, std::move(client),
        std::move(id)));
}

Task<void> QueryEndstops::collectState(double printTime)
{
    lastState_.clear();
    for (auto& [endstop, name] : endstops_) {
        const int value = co_await endstop->queryEndstop(printTime);
        lastState_.push_back({name, value});
    }
    co_return;
}

std::string QueryEndstops::stateMessage() const
{
    std::string msg;
    for (size_t i = 0; i < lastState_.size(); ++i) {
        if (i)
            msg += ' ';
        msg += lastState_[i].first;
        msg += ':';
        msg += lastState_[i].second ? "TRIGGERED" : "open";
    }
    return msg;
}

host::Task<void> QueryEndstops::queryAll(double printTime,
                                         IGcodeResponder* responder)
{
    co_await collectState(printTime);
    if (responder)
        responder->respondRaw(stateMessage());
    co_return;
}

Task<void> QueryEndstops::queryAllWeb(double printTime,
                                      Webhooks& webhooks,
                                      std::shared_ptr<WebhookClient> client,
                                      std::optional<StatusValue> id)
{
    try {
        co_await collectState(printTime);
    } catch (const std::exception& e) {
        webhooks.sendDeferredError(client, id, e.what());
        co_return;
    }
    // Upstream: {name: ["open", "TRIGGERED"][not not t] for ...}
    StatusMap result;
    for (const auto& [name, value] : lastState_)
        result.items[name] =
            statusString(value ? "TRIGGERED" : "open");
    webhooks.sendDeferredResponse(client, id,
                                  statusObject(std::move(result)));
    co_return;
}

} // namespace tether::klipper::host
