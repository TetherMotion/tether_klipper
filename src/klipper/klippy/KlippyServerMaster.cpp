/**
 * @file KlippyServerMaster.cpp
 * @brief See KlippyServerMaster.hpp — master Printer -> KlippyServer bridge.
 */

#include "tether/klipper/klippy/KlippyServerMaster.hpp"

#include "tether/klipper/StatusJson.hpp"
#include "tether/klipper/host/BedMesh.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

#include <algorithm>
#include <map>
#include <memory>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace tether::klipper::klippy {

namespace {

/// Escape a filename for embedding in a double-quoted shlex token
/// (SDCARD_PRINT_FILE FILENAME="..." goes through getExtendedParams).
std::string escapeShlex(const std::string& s)
{
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
        if (c == '"' || c == '\\')
            out += '\\';
        out += c;
    }
    return out;
}

JsonValue okResult()
{
    std::map<std::string, JsonValue> result;
    result["result"] = JsonValue("ok");
    return JsonValue(result);
}

JsonValue moduleNotLoaded(const char* module)
{
    std::map<std::string, JsonValue> err;
    err["error"] = JsonValue(std::string(module) + " module is not loaded");
    return JsonValue(err);
}

} // namespace

// ============================================================================
// MasterStatusObject — facade PrinterObject over a master status object
// ============================================================================

class KlippyServerMaster::MasterStatusObject : public PrinterObject {
public:
    MasterStatusObject(std::string name,
                      std::shared_ptr<host::PrinterObject> obj,
                      host::Printer& printer)
        : name_(std::move(name)), obj_(std::move(obj)), printer_(printer)
    {
    }

    std::string name() const override { return name_; }

    std::map<std::string, JsonValue> status(
        const std::vector<std::string>& fields) const override
    {
        const StatusMap sm =
            obj_->getStatus(printer_.reactor().monotonic());
        std::map<std::string, JsonValue> out;
        for (const auto& [k, v] : sm.items) {
            if (!fields.empty() &&
                std::find(fields.begin(), fields.end(), k) == fields.end())
                continue;
            out[k] = statusValueToJson(v);
        }
        return out;
    }

    /// The facade interface requires it; KlippyServer never calls it
    /// (queryObjectsRequest re-derives missing fields as null itself).
    std::vector<std::string> availableFields() const override { return {}; }

private:
    std::string name_;
    std::shared_ptr<host::PrinterObject> obj_;
    host::Printer& printer_;
};

// ============================================================================

KlippyServerMaster::KlippyServerMaster(KlippyServer& server,
                                     host::Printer& printer)
    : server_(server), printer_(printer)
{
    auto gobj = printer_.lookupObject("gcode", nullptr);
    gcode_ = dynamic_cast<host::GcodeDispatch*>(gobj.get());
    wireGcodeOutput();

    // KlippyServer-owned callbacks: guarded so calls landing after
    // ~KlippyServerMaster degrade to no-ops (server may outlive bridge).
    auto st = state_;
    server_.setGcodeScriptHandler(
        [this, st](const std::string& script) {
            if (st->alive)
                dispatchScript(script);
        });
    server_.setRestartHandler([this, st] {
        if (st->alive)
            dispatchScript("restart");
    });
    server_.setFirmwareRestartHandler([this, st] {
        if (st->alive)
            dispatchScript("firmware_restart");
    });
    server_.setEmergencyStopHandler([this, st] {
        if (st->alive)
            printer_.invokeAsyncShutdown("Shutdown via emergency stop");
    });

    syncObjects();

    // Self-terminating state timer: after ~KlippyServerMaster the next
    // fire returns NEVER instead of touching the dead bridge, so the
    // dtor never has to reach into the reactor (which may already be
    // gone depending on member destruction order).
    stateTimer_ = printer_.reactor().registerTimer(
        [this, st = state_](double eventtime) {
            if (!st->alive)
                return host::Reactor::NEVER;
            syncState();
            return eventtime + 0.25;
        },
        printer_.reactor().monotonic());
}

KlippyServerMaster::~KlippyServerMaster()
{
    state_->alive = false;
}

void KlippyServerMaster::wireGcodeOutput()
{
    if (!gcode_)
        return;
    auto st = state_;
    gcode_->registerOutputHandler(
        [this, st](const std::string& msg) {
            if (st->alive)
                server_.emitGcodeResponse(msg);
        });
}

// ============================================================================
// Object registry mirror
// ============================================================================

void KlippyServerMaster::syncObjects()
{
    // 'gcode' is an early printer object; for manually assembled
    // printers it may only exist after the caller finishes wiring, so
    // retry the lookup on every sync.  The output handler is registered
    // once (registerOutputHandler appends).
    if (!gcode_) {
        auto gobj = printer_.lookupObject("gcode", nullptr);
        gcode_ = dynamic_cast<host::GcodeDispatch*>(gobj.get());
        wireGcodeOutput();
    }

    const auto src = printer_.lookupObjects();
    std::unordered_set<std::string> hostNames;
    for (const auto& [name, obj] : src)
        // Upstream hasattr(o, 'get_status') is False for the None
        // entries side-effect-only modules leave in objects.
        if (obj && obj->hasGetStatus())
            hostNames.insert(name);

    // Mirror semantics: objects_ ends up exactly the master get_status
    // set — facade built-ins for unloaded modules disappear, matching
    // upstream objects/list (hasattr(o, 'get_status') filter).
    for (const auto& name : server_.listObjects())
        if (!hostNames.count(name))
            server_.unregisterObject(name);

    for (const auto& [name, obj] : src) {
        if (!obj || !obj->hasGetStatus())
            continue;
        // Unregister-then-register moves a same-named facade built-in
        // to the master registration-order slot.
        server_.unregisterObject(name);
        server_.registerObject(std::make_shared<MasterStatusObject>(
            name, obj, printer_));
    }
    syncEndpoints();
}

void KlippyServerMaster::syncEndpoints()
{
    // Moonraker print-control endpoints: route through the real klippy
    // commands so print_stats/virtual_sdcard/pause_resume state machines
    // drive the result (upstream-faithful end state).  All handlers go
    // through guarded() so calls landing after ~KlippyServerMaster get
    // an error instead of a dangling `this`.
    server_.registerEndpoint(
        "printer/start",
        guarded([this](const JsonValue& p) { return handlePrintStart(p); }));
    server_.registerEndpoint(
        "printer/print/start",
        guarded([this](const JsonValue& p) { return handlePrintStart(p); }));
    server_.registerEndpoint(
        "printer/cancel",
        guarded([this](const JsonValue&) {
            return handlePrintControl("CANCEL_PRINT");
        }));
    server_.registerEndpoint(
        "printer/print/cancel",
        guarded([this](const JsonValue&) {
            return handlePrintControl("CANCEL_PRINT");
        }));
    server_.registerEndpoint(
        "printer/pause",
        guarded([this](const JsonValue&) {
            return handlePrintControl("PAUSE");
        }));
    server_.registerEndpoint(
        "printer/print/pause",
        guarded([this](const JsonValue&) {
            return handlePrintControl("PAUSE");
        }));
    server_.registerEndpoint(
        "printer/resume",
        guarded([this](const JsonValue&) {
            return handlePrintControl("RESUME");
        }));
    server_.registerEndpoint(
        "printer/print/resume",
        guarded([this](const JsonValue&) {
            return handlePrintControl("RESUME");
        }));

    // Module endpoints exist only while the module is loaded (upstream
    // registers them from the module constructor; syncModuleEndpoints
    // mirrors that off objects_ membership).  Override the built-in
    // handlers only when present so master state is served.
    const auto names = server_.listEndpoints();
    const auto has = [&names](const char* m) {
        return std::find(names.begin(), names.end(), m) != names.end();
    };
    if (has("bed_mesh/dump_mesh"))
        server_.registerEndpoint(
            "bed_mesh/dump_mesh",
            guarded([this](const JsonValue& p) {
                return handleBedMeshDumpMesh(p);
            }));
    if (has("query_endstops/status")) {
        server_.registerEndpoint(
            "query_endstops/status",
            guarded([this](const JsonValue& p) {
                return handleQueryEndstopsStatus(p);
            }));
        // The always-registered printer/-prefixed spelling wraps the
        // same payload in a result envelope.
        server_.registerEndpoint(
            "printer/query_endstops/status",
            guarded([this](const JsonValue& p) {
                JsonValue inner = handleQueryEndstopsStatus(p);
                if (inner.isObject() && inner.find("error") != nullptr)
                    return inner;
                std::map<std::string, JsonValue> result;
                result["result"] = std::move(inner);
                return JsonValue(result);
            }));
    }
}

// ============================================================================
// Print control / module endpoints
// ============================================================================

void KlippyServerMaster::dispatchScript(const std::string& script)
{
    if (!gcode_ || !state_->alive)
        return;
    // Coroutine dispatch must run on the reactor thread; KlippyServer
    // endpoints arrive on UDS/HTTP threads.  The posted lambda captures
    // no `this` — only the GcodeDispatch pointer (owned by the printer,
    // which outlives in-flight reactor work) and the shared alive-flag.
    auto gcode = gcode_;
    auto st = state_;
    printer_.reactor().post([gcode, script, st]() mutable {
        if (!st->alive || !gcode)
            return;
        auto& tasks = st->scriptTasks;
        tasks.erase(
            std::remove_if(tasks.begin(), tasks.end(),
                           [](host::Task<void>& t) { return t.done(); }),
            tasks.end());
        tasks.push_back(gcode->runScript(script));
    });
}

JsonValue KlippyServerMaster::handlePrintStart(const JsonValue& params)
{
    std::string filename;
    if (params.isObject()) {
        if (const auto* fn = params.find("filename");
            fn && fn->isString())
            filename = fn->asString();
    }
    if (filename.empty()) {
        // No selection: print the currently loaded file (upstream M24).
        dispatchScript("M24");
    } else {
        dispatchScript("SDCARD_PRINT_FILE FILENAME=\"" +
                       escapeShlex(filename) + "\"");
    }
    return okResult();
}

JsonValue KlippyServerMaster::handlePrintControl(const char* script)
{
    dispatchScript(script);
    return okResult();
}

JsonValue KlippyServerMaster::handleBedMeshDumpMesh(const JsonValue& params)
{
    auto obj = printer_.lookupObject("bed_mesh", nullptr);
    auto* bm = dynamic_cast<host::BedMesh*>(obj.get());
    if (!bm)
        return moduleNotLoaded("bed_mesh");

    StatusMap meshArgs;
    if (params.isObject()) {
        if (const auto* ma = params.find("mesh_args");
            ma && ma->isObject()) {
            for (const auto& [k, v] : ma->asObject())
                meshArgs.items[k] = jsonToStatusValue(v);
        }
    }
    return statusMapToJson(bm->dumpMeshResponse(meshArgs));
}

JsonValue KlippyServerMaster::handleQueryEndstopsStatus(const JsonValue&)
{
    auto obj = printer_.lookupObject("query_endstops", nullptr);
    if (!obj || !obj->hasGetStatus())
        return moduleNotLoaded("query_endstops");

    // Deviation: upstream runs a live MCU query per request; the
    // synchronous KlippyServer endpoint cannot await the master
    // coroutine, so this reports the last completed query state
    // (refreshed by M119 / the master webhooks endpoint).
    const StatusMap st =
        obj->getStatus(printer_.reactor().monotonic());
    std::map<std::string, JsonValue> out;
    auto it = st.items.find("last_query");
    if (it != st.items.end()) {
        if (const auto* qm =
                std::get_if<std::unique_ptr<StatusMap>>(&it->second.data)) {
            for (const auto& [name, v] : (*qm)->items) {
                if (const auto* i = std::get_if<int64_t>(&v.data))
                    out[name] = JsonValue(*i ? "TRIGGERED" : "open");
            }
        }
    }
    return JsonValue(out);
}

// ============================================================================
// Printer state sync
// ============================================================================

void KlippyServerMaster::syncState()
{
    const auto [msg, category] = printer_.stateMessage();
    PrinterState target = PrinterState::Ready;
    std::string tmsg = msg;
    if (category == "shutdown") {
        target = PrinterState::Shutdown;
    } else if (category == "error") {
        target = PrinterState::Error;
    } else if (category == "startup") {
        target = PrinterState::Startup;
    } else {
        // klippy ready: print_stats drives printing/paused/error.
        if (auto ps = printer_.lookupObject("print_stats", nullptr)) {
            if (ps->hasGetStatus()) {
                const StatusMap st =
                    ps->getStatus(printer_.reactor().monotonic());
                auto it = st.items.find("state");
                if (it != st.items.end()) {
                    if (const auto* s =
                            std::get_if<std::string>(&it->second.data)) {
                        if (*s == "printing") {
                            target = PrinterState::Printing;
                            tmsg = "Printing";
                        } else if (*s == "paused") {
                            target = PrinterState::Paused;
                            tmsg = "Print paused";
                        } else if (*s == "error") {
                            target = PrinterState::Error;
                            auto mit = st.items.find("message");
                            if (mit != st.items.end()) {
                                if (const auto* m = std::get_if<std::string>(
                                        &mit->second.data);
                                    m && !m->empty())
                                    tmsg = *m;
                            }
                        } else if (*s == "complete") {
                            tmsg = "Print complete";
                        } else if (*s == "cancelled") {
                            tmsg = "Print cancelled";
                        }
                    }
                }
            }
        }
    }
    server_.setState(target, tmsg);
}

} // namespace tether::klipper::klippy
