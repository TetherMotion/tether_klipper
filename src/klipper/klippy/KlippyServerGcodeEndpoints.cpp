/**
 * @file KlippyServerGcodeEndpoints.cpp
 * @brief G-code, query, and print control endpoint handlers
 */

#include "tether/klipper/klippy/KlippyServer.hpp"
#include "tether/klipper/klippy/AdvancedObjects.hpp"
#include "tether/klipper/klippy/KlippyUdsHelpText.hpp"

#include <algorithm>
#include <chrono>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <set>
#include <sstream>
#include <sys/stat.h>
#include <unistd.h>

namespace tether::klipper::klippy {

// ============================================================================
// Core endpoint handlers
// ============================================================================

JsonValue KlippyServer::handleInfo(const JsonValue& params) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    std::map<std::string, JsonValue> result;
    result["state"] = JsonValue(stateToString(state_));
    result["state_message"] = JsonValue(stateMessage_);
    // Upstream reports socket.gethostname(); use the real host name.
    {
        char hn[256];
        if (::gethostname(hn, sizeof(hn)) == 0) {
            result["hostname"] = JsonValue(std::string(hn));
        } else {
            result["hostname"] = JsonValue("localhost");
        }
    }
    result["klipper_path"] = JsonValue(config_.klipperPath);
    result["python_path"] = JsonValue(config_.pythonPath);
    result["process_id"] = JsonValue(static_cast<int64_t>(getpid()));
    result["user_id"] = JsonValue(static_cast<int64_t>(getuid()));
    result["group_id"] = JsonValue(static_cast<int64_t>(getgid()));
    result["log_file"] = JsonValue(config_.logFile);
    result["config_file"] = JsonValue(config_.configFile);
    result["software_version"] = JsonValue(config_.softwareVersion);
    result["cpu_info"] = JsonValue("tether-klippy");

    // Upstream get_dict('client_info', None): present-but-not-a-dict
    // raises "Invalid Argument Type [client_info]".
    if (params.has("client_info") && !params.find("client_info")->isObject()) {
        std::map<std::string, JsonValue> err;
        err["error"] = JsonValue("Invalid Argument Type [client_info]");
        return JsonValue(err);
    }
    return JsonValue(result);
}

JsonValue KlippyServer::handleEmergencyStop(const JsonValue& params) {
    {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        if (emergencyStopHandler_) emergencyStopHandler_();
    }
    setState(PrinterState::Shutdown, "Shutdown due to webhooks request");
    return JsonValue(std::map<std::string, JsonValue>{});
}

JsonValue KlippyServer::handleRegisterRemoteMethod(const JsonValue& params) {
    // Remote method registration is handled specially in processConnections()
    // where the connection context is available. This handler is a no-op
    // fallback — the actual registration logic is in the frame processing path.
    return JsonValue(std::map<std::string, JsonValue>{});
}

JsonValue KlippyServer::handleListEndpoints(const JsonValue& params) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    std::map<std::string, JsonValue> result;
    std::vector<JsonValue> endpoints;
    // Upstream list_endpoints returns _endpoints.keys() — insertion
    // order, tracked in endpointOrder_.
    for (const auto& k : endpointOrder_) {
        endpoints.emplace_back(k);
    }
    result["endpoints"] = JsonValue(endpoints);
    return JsonValue(result);
}

// ============================================================================
// G-code endpoint handlers
// ============================================================================

JsonValue KlippyServer::handleGcodeHelp(const JsonValue& params) {
    return getGcodeHelpJson();
}

JsonValue KlippyServer::handleGcodeScript(const JsonValue& params) {
    std::string script;
    const auto* scriptVal = params.find("script");
    if (scriptVal && scriptVal->isString()) {
        script = scriptVal->asString();
    }
    {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        // Record the command in the gcode store
        gcodeStore_.push_back({script, std::chrono::steady_clock::now(), "command"});
        if (gcodeStore_.size() > kMaxGcodeStoreEntries) {
            gcodeStore_.erase(gcodeStore_.begin());
        }
        if (gcodeScriptHandler_) gcodeScriptHandler_(script);
    }
    return JsonValue(std::map<std::string, JsonValue>{});
}

JsonValue KlippyServer::handleGcodeRestart(const JsonValue& params) {
    {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        if (restartHandler_) restartHandler_();
    }
    return JsonValue(std::map<std::string, JsonValue>{});
}

JsonValue KlippyServer::handleGcodeFirmwareRestart(const JsonValue& params) {
    {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        if (firmwareRestartHandler_) firmwareRestartHandler_();
    }
    return JsonValue(std::map<std::string, JsonValue>{});
}

JsonValue KlippyServer::handleGcodeSubscribeOutput(const JsonValue& params) {
    // The connection that sends this becomes a G-code output subscriber.
    // We need the connection context - handled specially in handleRequest.
    // Return empty result.
    return JsonValue(std::map<std::string, JsonValue>{});
}

// ============================================================================
// Query endpoint handlers
// ============================================================================

JsonValue KlippyServer::handleObjectsList(const JsonValue& params) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    std::map<std::string, JsonValue> result;
    std::vector<JsonValue> objList;
    // Upstream objects/list: printer.lookup_objects() registration
    // order, filtered to objects exposing get_status.  Every facade
    // PrinterObject is status-capable, so objectOrder_ suffices.
    for (const auto& k : objectOrder_) {
        objList.emplace_back(k);
    }
    result["objects"] = JsonValue(objList);
    return JsonValue(result);
}

JsonValue KlippyServer::handleObjectsQuery(const JsonValue& params) {
    // Upstream QueryStatusHelper._handle_query calls
    // web_request.get_dict('objects'): missing → "Missing Argument
    // [objects]", present-but-not-a-dict → "Invalid Argument Type
    // [objects]".  Values must be null or a list of strings.
    const auto* objectsVal = params.find("objects");
    if (!objectsVal) {
        std::map<std::string, JsonValue> err;
        err["error"] = JsonValue("Missing Argument [objects]");
        return JsonValue(err);
    }
    if (!objectsVal->isObject()) {
        std::map<std::string, JsonValue> err;
        err["error"] = JsonValue("Invalid Argument Type [objects]");
        return JsonValue(err);
    }
    std::map<std::string, std::optional<std::vector<std::string>>> queryObjs;
    for (const auto& [objName, fieldsVal] : objectsVal->asObject()) {
        if (fieldsVal.isNull()) {
            // null means all fields (upstream objects value None).
            queryObjs[objName] = std::nullopt;
            continue;
        }
        if (!fieldsVal.isArray()) {
            std::map<std::string, JsonValue> err;
            err["error"] = JsonValue("Invalid argument");
            return JsonValue(err);
        }
        std::vector<std::string> fields;
        for (const auto& f : fieldsVal.asArray()) {
            if (!f.isString()) {
                std::map<std::string, JsonValue> err;
                err["error"] = JsonValue("Invalid argument");
                return JsonValue(err);
            }
            fields.push_back(f.asString());
        }
        queryObjs[objName] = std::move(fields);
    }

    // queryObjectsRequest applies upstream semantics: unknown objects
    // appear as {} and missing fields come back as JSON null.
    auto status = queryObjectsRequest(queryObjs);
    std::map<std::string, JsonValue> result;
    std::map<std::string, JsonValue> statusJson;
    for (const auto& [objName, fields] : status) {
        std::map<std::string, JsonValue> fieldMap;
        for (const auto& [f, v] : fields) {
            fieldMap[f] = v;
        }
        statusJson[objName] = JsonValue(fieldMap);
    }
    result["status"] = JsonValue(statusJson);
    result["eventtime"] = JsonValue(
        std::chrono::duration<double>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
    return JsonValue(result);
}

JsonValue KlippyServer::handleObjectsSubscribe(const JsonValue& params) {
    // Parse requested objects (same validation as objects/query)
    const auto* objectsVal = params.find("objects");
    if (!objectsVal) {
        std::map<std::string, JsonValue> err;
        err["error"] = JsonValue("Missing Argument [objects]");
        return JsonValue(err);
    }
    if (!objectsVal->isObject()) {
        std::map<std::string, JsonValue> err;
        err["error"] = JsonValue("Invalid Argument Type [objects]");
        return JsonValue(err);
    }
    std::map<std::string, std::optional<std::vector<std::string>>> queryObjs;
    for (const auto& [objName, fieldsVal] : objectsVal->asObject()) {
        if (fieldsVal.isNull()) {
            // null means all fields (upstream objects value None).
            queryObjs[objName] = std::nullopt;
            continue;
        }
        if (!fieldsVal.isArray()) {
            std::map<std::string, JsonValue> err;
            err["error"] = JsonValue("Invalid argument");
            return JsonValue(err);
        }
        std::vector<std::string> fields;
        for (const auto& f : fieldsVal.asArray()) {
            if (!f.isString()) {
                std::map<std::string, JsonValue> err;
                err["error"] = JsonValue("Invalid argument");
                return JsonValue(err);
            }
            fields.push_back(f.asString());
        }
        queryObjs[objName] = std::move(fields);
    }

    // Get response template
    JsonValue template_ = params.has("response_template")
        ? *params.find("response_template")
        : JsonValue(std::map<std::string, JsonValue>{});

    // Return initial snapshot (upstream-shaped: unknown objects -> {},
    // missing fields -> null)
    auto status = queryObjectsRequest(queryObjs);
    std::map<std::string, JsonValue> result;
    std::map<std::string, JsonValue> statusJson;
    for (const auto& [objName, fields] : status) {
        std::map<std::string, JsonValue> fieldMap;
        for (const auto& [f, v] : fields) {
            fieldMap[f] = v;
        }
        statusJson[objName] = JsonValue(fieldMap);
    }
    result["status"] = JsonValue(statusJson);
    result["eventtime"] = JsonValue(
        std::chrono::duration<double>(
            std::chrono::steady_clock::now().time_since_epoch()).count());

    // Note: actual subscription registration happens in handleRequest
    // where we have access to the connection. For now, return the snapshot.
    return JsonValue(result);
}

// ============================================================================
// Print control endpoint handlers
// ============================================================================

JsonValue KlippyServer::handlePrintStart(const JsonValue& params) {
    std::string filename;
    if (params.isObject()) {
        auto* fn = params.find("filename");
        if (fn && fn->isString()) filename = fn->asString();
    }
    if (printStartHandler_) {
        printStartHandler_();
    }
    setState(PrinterState::Printing, filename.empty() ? "Print started" : "Printing: " + filename);
    std::map<std::string, JsonValue> result;
    result["result"] = JsonValue("ok");
    return JsonValue(result);
}

JsonValue KlippyServer::handlePrintCancel(const JsonValue& params) {
    if (printCancelHandler_) {
        printCancelHandler_();
    }
    setState(PrinterState::Ready, "Print cancelled");
    std::map<std::string, JsonValue> result;
    result["result"] = JsonValue("ok");
    return JsonValue(result);
}

JsonValue KlippyServer::handlePrintPause(const JsonValue& params) {
    if (printPauseHandler_) {
        printPauseHandler_();
    }
    setState(PrinterState::Paused, "Print paused");
    std::map<std::string, JsonValue> result;
    result["result"] = JsonValue("ok");
    return JsonValue(result);
}

JsonValue KlippyServer::handlePrintResume(const JsonValue& params) {
    if (printResumeHandler_) {
        printResumeHandler_();
    }
    setState(PrinterState::Printing, "Print resumed");
    std::map<std::string, JsonValue> result;
    result["result"] = JsonValue("ok");
    return JsonValue(result);
}

} // namespace tether::klipper::klippy
