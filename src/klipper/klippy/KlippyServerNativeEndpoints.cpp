/**
 * @file KlippyServerNativeEndpoints.cpp
 * @brief Native klippy UDS module endpoints (KLIPPY-069).
 *
 * Implements the upstream klippy/webhooks.py module endpoints that are
 * registered by printer modules rather than by the webhooks core:
 *
 *   - pause_resume/pause|resume|cancel   (klippy/extras/pause_resume.py)
 *   - bed_mesh/dump_mesh                 (klippy/extras/bed_mesh.py)
 *   - query_endstops/status              (klippy/extras/query_endstops.py)
 *
 * Upstream registers each endpoint from the module's constructor, so the
 * endpoint exists only while the module (printer object) is loaded.
 * KlippyServer::syncModuleEndpoints() mirrors that by keying endpoint
 * registration off objects_ membership.
 */

#include "tether/klipper/klippy/KlippyServer.hpp"
#include "tether/klipper/klippy/JsonValue.hpp"
#include "tether/klipper/klippy/BedMeshPrinterObject.hpp"

#include <algorithm>
#include <map>
#include <string>
#include <vector>

namespace tether::klipper::klippy {

// ============================================================================
// Module endpoint sync (call with mutex_ held)
// ============================================================================

void KlippyServer::syncModuleEndpoints() {
    // Install or remove a module endpoint so that endpoints_ always mirrors
    // the set of loaded module objects.  Existing handlers are left in
    // place (they re-check object presence defensively).
    auto sync = [this](const char* method, bool present,
                       EndpointHandler handler) {
        if (present) {
            if (endpoints_.find(method) == endpoints_.end()) {
                endpoints_[method] = std::move(handler);
                endpointOrder_.push_back(method);
            }
        } else {
            endpoints_.erase(method);
            endpointOrder_.erase(
                std::remove(endpointOrder_.begin(), endpointOrder_.end(),
                            method),
                endpointOrder_.end());
        }
    };

    const bool hasPauseResume = objects_.count("pause_resume") != 0;
    const bool hasBedMesh = objects_.count("bed_mesh") != 0;
    const bool hasQueryEndstops = objects_.count("query_endstops") != 0;

    sync("pause_resume/pause", hasPauseResume,
         [this](const JsonValue& p) {
             return handlePauseResumeEndpoint("PAUSE", p);
         });
    sync("pause_resume/resume", hasPauseResume,
         [this](const JsonValue& p) {
             return handlePauseResumeEndpoint("RESUME", p);
         });
    sync("pause_resume/cancel", hasPauseResume,
         [this](const JsonValue& p) {
             return handlePauseResumeEndpoint("CANCEL_PRINT", p);
         });
    sync("bed_mesh/dump_mesh", hasBedMesh,
         [this](const JsonValue& p) { return handleBedMeshDumpMesh(p); });
    sync("query_endstops/status", hasQueryEndstops,
         [this](const JsonValue& p) {
             return handleNativeQueryEndstopsStatus(p);
         });
}

// ============================================================================
// pause_resume/{pause,resume,cancel}
// ============================================================================

JsonValue KlippyServer::handlePauseResumeEndpoint(
    const std::string& script, const JsonValue& /*params*/) {
    std::function<void(const std::string&)> handler;
    {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        if (objects_.count("pause_resume") == 0) {
            std::map<std::string, JsonValue> err;
            err["error"] = JsonValue("pause_resume module is not loaded");
            return JsonValue(err);
        }
        handler = gcodeScriptHandler_;
    }
    // Upstream: self.gcode.run_script("PAUSE" | "RESUME" | "CANCEL_PRINT")
    if (handler) handler(script);
    return JsonValue(std::map<std::string, JsonValue>{});
}

// ============================================================================
// bed_mesh/dump_mesh
// ============================================================================

JsonValue KlippyServer::handleBedMeshDumpMesh(const JsonValue& /*params*/) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    auto it = objects_.find("bed_mesh");
    if (it == objects_.end()) {
        std::map<std::string, JsonValue> err;
        err["error"] = JsonValue("bed_mesh module is not loaded");
        return JsonValue(err);
    }
    if (auto* bm = dynamic_cast<BedMeshObject*>(it->second.get())) {
        return bm->dumpMesh();
    }
    // A non-BedMeshObject registered under "bed_mesh": still answer with the
    // upstream envelope so clients get a well-formed (empty) dump.
    std::map<std::string, JsonValue> out;
    out["current_mesh"] = JsonValue(std::map<std::string, JsonValue>{});
    out["profiles"] = JsonValue(std::map<std::string, JsonValue>{});
    std::map<std::string, JsonValue> calib;
    calib["points"] = JsonValue(std::vector<JsonValue>{});
    calib["config"] = JsonValue(std::map<std::string, JsonValue>{});
    calib["probe_path"] = JsonValue(std::vector<JsonValue>{});
    calib["rapid_path"] = JsonValue(std::vector<JsonValue>{});
    out["calibration"] = JsonValue(std::move(calib));
    out["probe_offsets"] = JsonValue(std::vector<JsonValue>{
        JsonValue(0.0), JsonValue(0.0), JsonValue(0.0)});
    out["axis_minimum"] = JsonValue(std::vector<JsonValue>{});
    out["axis_maximum"] = JsonValue(std::vector<JsonValue>{});
    return JsonValue(std::move(out));
}

// ============================================================================
// query_endstops/status
// ============================================================================

JsonValue KlippyServer::handleNativeQueryEndstopsStatus(
    const JsonValue& /*params*/) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    auto it = objects_.find("query_endstops");
    if (it == objects_.end()) {
        std::map<std::string, JsonValue> err;
        err["error"] = JsonValue("query_endstops module is not loaded");
        return JsonValue(err);
    }
    // Upstream _handle_web_request actively queries the MCU endstops under
    // the gcode mutex and replies {name: "open"|"TRIGGERED"}.  The facade's
    // QueryEndstopsObject wraps a live-state callback and already produces
    // that flat string map from status({}).
    return JsonValue(it->second->status({}));
}

// ============================================================================
// Upstream-shaped objects/query
// ============================================================================

std::map<std::string, std::map<std::string, JsonValue>>
KlippyServer::queryObjectsRequest(
    const std::map<std::string,
                   std::optional<std::vector<std::string>>>& objects) const {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    std::map<std::string, std::map<std::string, JsonValue>> result;
    for (const auto& [objName, fieldsOpt] : objects) {
        std::map<std::string, JsonValue> res;
        auto it = objects_.find(objName);
        if (it != objects_.end()) {
            // status({}) reports every field (empty = all convention).
            res = it->second->status(
                fieldsOpt.value_or(std::vector<std::string>{}));
        }
        std::map<std::string, JsonValue> cres;
        if (!fieldsOpt.has_value()) {
            // Upstream objects value null: the full status map.
            cres = std::move(res);
        } else {
            // Upstream {ri: res.get(ri, None) for ri in req_items} —
            // an engaged empty list yields {} for this object.
            for (const auto& f : *fieldsOpt) {
                auto fit = res.find(f);
                cres[f] = (fit != res.end()) ? fit->second : JsonValue();
            }
        }
        result[objName] = std::move(cres);
    }
    return result;
}

} // namespace tether::klipper::klippy
