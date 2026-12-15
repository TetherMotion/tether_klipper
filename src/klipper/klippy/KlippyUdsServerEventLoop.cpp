/**
 * @file KlippyUdsServerEventLoop.cpp
 * @brief Event loop, connection processing, and subscription refresh
 */

#include "tether/klipper/klippy/KlippyUdsServer.hpp"
#include "UdsConnection_internal.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <set>
#include <fcntl.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace tether::klipper::klippy {

// ============================================================================
// Event loop
// ============================================================================

void KlippyUdsServer::eventLoop() {
    while (running_.load()) {
        acceptConnection();
        processConnections();
        cleanupConnections();

        // Subscription refresh
        auto now = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - lastRefresh_);
        if (elapsed.count() >= transportConfig_.refreshIntervalMs) {
            subscriptionRefreshTick();
            lastRefresh_ = now;
        }

        // Small sleep to avoid busy-looping
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

void KlippyUdsServer::acceptConnection() {
    if (listenFd_ < 0) return;
    int fd = ::accept(listenFd_, nullptr, nullptr);
    if (fd < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) return;
        return;
    }

    std::lock_guard<std::recursive_mutex> lock(transportMutex_);
    auto conn = std::make_unique<UdsConnection>(fd, nextConnId_++);
    conn->setNonBlocking();
    connections_.push_back(std::move(conn));
}

void KlippyUdsServer::processConnections() {
    // Read frames from each connection without holding the lock
    struct ConnFrames {
        UdsConnection* conn;
        std::vector<std::string> frames;
    };
    std::vector<ConnFrames> allFrames;

    {
        std::lock_guard<std::recursive_mutex> lock(transportMutex_);
        for (auto& conn : connections_) {
            if (conn->closed()) continue;
            auto frames = conn->readFrames();
            if (!frames.empty()) {
                allFrames.push_back({conn.get(), std::move(frames)});
            }
        }
    }

    // Process frames (handlers will lock as needed)
    for (auto& cf : allFrames) {
        for (const auto& frameStr : cf.frames) {
            auto parsed = JsonValue::parse(frameStr);
            if (!parsed) continue;

            // Handle special endpoints that need connection context
            if (parsed->has("method")) {
                std::string method = parsed->find("method")->asString();
                // Upstream: a request with "id" absent or null is still
                // executed but produces no response.
                const JsonValue* idPtr = parsed->find("id");
                const bool respond = idPtr && !idPtr->isNull();
                if (method == "register_remote_method") {
                    const JsonValue& params = parsed->has("params")
                        ? *parsed->find("params")
                        : JsonValue(std::map<std::string, JsonValue>{});
                    // Upstream requires both args as proper types; a
                    // malformed registration raises WebRequestError.
                    // Upstream _handle_rpc_registration calls
                    // get_dict('response_template') then
                    // get_str('remote_method') — each raises
                    // "Missing Argument [x]" / "Invalid Argument Type [x]".
                    const auto* tmplVal = params.find("response_template");
                    if (!tmplVal) {
                        if (respond) {
                            sendError(*cf.conn, *idPtr,
                                      "Missing Argument [response_template]");
                        }
                        continue;
                    }
                    if (!tmplVal->isObject()) {
                        if (respond) {
                            sendError(*cf.conn, *idPtr,
                                      "Invalid Argument Type [response_template]");
                        }
                        continue;
                    }
                    const auto* methVal = params.find("remote_method");
                    if (!methVal) {
                        if (respond) {
                            sendError(*cf.conn, *idPtr,
                                      "Missing Argument [remote_method]");
                        }
                        continue;
                    }
                    if (!methVal->isString()) {
                        if (respond) {
                            sendError(*cf.conn, *idPtr,
                                      "Invalid Argument Type [remote_method]");
                        }
                        continue;
                    }
                    {
                        std::lock_guard<std::recursive_mutex> lock(transportMutex_);
                        // Upstream stores {conn: template} per method —
                        // re-registering on the same connection replaces.
                        auto& regs = remoteMethods_[methVal->asString()];
                        regs.erase(std::remove_if(regs.begin(), regs.end(),
                            [&](const RemoteMethod& r) {
                                return r.conn == cf.conn;
                            }),
                            regs.end());
                        regs.push_back(RemoteMethod{methVal->asString(),
                                                     *tmplVal, cf.conn});
                    }
                    if (respond) {
                        sendResponse(*cf.conn, *idPtr,
                            JsonValue(std::map<std::string, JsonValue>{}));
                    }
                    continue;
                }
                if (method == "gcode/subscribe_output") {
                    const JsonValue& params = parsed->has("params")
                        ? *parsed->find("params")
                        : JsonValue(std::map<std::string, JsonValue>{});
                    // Upstream stores the client's response_template
                    // (default {}) and wraps every gcode response line.
                    JsonValue tmpl = params.has("response_template")
                        ? *params.find("response_template")
                        : JsonValue(std::map<std::string, JsonValue>{});
                    if (!tmpl.isObject()) tmpl = JsonValue(std::map<std::string, JsonValue>{});
                    {
                        std::lock_guard<std::recursive_mutex> lock(transportMutex_);
                        gcodeSubscribers_[cf.conn] = tmpl;
                    }
                    if (respond) {
                        sendResponse(*cf.conn, *idPtr,
                            JsonValue(std::map<std::string, JsonValue>{}));
                    }
                    continue;
                }
                if (method == "objects/subscribe") {
                    const JsonValue& params = parsed->has("params")
                        ? *parsed->find("params")
                        : JsonValue(std::map<std::string, JsonValue>{});
                    // Upstream: objects is a required dict; values are
                    // null (all fields) or a list of field-name strings.
                    const auto* objectsVal = params.find("objects");
                    if (!objectsVal) {
                        if (respond) {
                            sendError(*cf.conn, *idPtr,
                                      "Missing Argument [objects]");
                        }
                        continue;
                    }
                    if (!objectsVal->isObject()) {
                        // Upstream get_dict('objects') type check.
                        if (respond) {
                            sendError(*cf.conn, *idPtr,
                                      "Invalid Argument Type [objects]");
                        }
                        continue;
                    }
                    bool valid = true;
                    for (const auto& [objName, fieldsVal] : objectsVal->asObject()) {
                        if (fieldsVal.isNull()) continue;
                        if (!fieldsVal.isArray()) { valid = false; break; }
                        for (const auto& f : fieldsVal.asArray()) {
                            if (!f.isString()) { valid = false; break; }
                        }
                        if (!valid) break;
                    }
                    if (!valid) {
                        if (respond) {
                            sendError(*cf.conn, *idPtr, "Invalid argument");
                        }
                        continue;
                    }
                    Subscription sub;
                    sub.conn = cf.conn;
                    sub.responseTemplate = params.has("response_template")
                        ? *params.find("response_template")
                        : JsonValue(std::map<std::string, JsonValue>{});
                    for (const auto& [objName, fieldsVal] : objectsVal->asObject()) {
                        if (fieldsVal.isNull()) {
                            // Upstream keeps None: every current field is
                            // diffed each tick, including fields added to
                            // the object's status after subscribing.
                            sub.objects[objName] = std::nullopt;
                            continue;
                        }
                        std::vector<std::string> fields;
                        for (const auto& f : fieldsVal.asArray()) {
                            fields.push_back(f.asString());
                        }
                        // An engaged empty list subscribes the object but
                        // never produces field updates (upstream
                        // `if not req_items: continue`).
                        sub.objects[objName] = std::move(fields);
                    }
                    // Upstream-shaped snapshot: unknown objects -> {},
                    // missing fields -> null.
                    auto status = server().queryObjectsRequest(sub.objects);
                    std::map<std::string, JsonValue> statusJson;
                    for (const auto& [objName, fields] : status) {
                        std::map<std::string, JsonValue> fieldMap;
                        for (const auto& [f, v] : fields) {
                            fieldMap[f] = v;
                            sub.baseline[objName][f] = v;
                        }
                        statusJson[objName] = JsonValue(fieldMap);
                    }
                    std::map<std::string, JsonValue> result;
                    result["status"] = JsonValue(statusJson);
                    result["eventtime"] = JsonValue(
                        std::chrono::duration<double>(
                            std::chrono::steady_clock::now().time_since_epoch()).count());
                    if (respond) {
                        sendResponse(*cf.conn, *idPtr, JsonValue(result));
                    }
                    {
                        std::lock_guard<std::recursive_mutex> lock(transportMutex_);
                        // Upstream replaces any existing subscription from
                        // the same connection.
                        subscriptions_.erase(
                            std::remove_if(subscriptions_.begin(),
                                           subscriptions_.end(),
                                [&](const Subscription& s) {
                                    return s.conn == cf.conn;
                                }),
                            subscriptions_.end());
                        subscriptions_.push_back(std::move(sub));
                    }
                    continue;
                }
            }
            processFrame(*cf.conn, *parsed);
        }
    }
}

void KlippyUdsServer::cleanupConnections() {
    std::lock_guard<std::recursive_mutex> lock(transportMutex_);
    // Remove closed connections
    connections_.erase(
        std::remove_if(connections_.begin(), connections_.end(),
            [](const std::unique_ptr<UdsConnection>& c) { return c->closed(); }),
        connections_.end());
    // Clean up subscriptions for closed connections
    subscriptions_.erase(
        std::remove_if(subscriptions_.begin(), subscriptions_.end(),
            [](const Subscription& s) { return !s.conn || s.conn->closed(); }),
        subscriptions_.end());
    // Clean up gcode subscribers
    for (auto it = gcodeSubscribers_.begin(); it != gcodeSubscribers_.end();) {
        if (!it->first || it->first->closed()) it = gcodeSubscribers_.erase(it);
        else ++it;
    }
    // Clean up remote methods
    for (auto it = remoteMethods_.begin(); it != remoteMethods_.end();) {
        auto& regs = it->second;
        regs.erase(std::remove_if(regs.begin(), regs.end(),
            [](const RemoteMethod& r) { return !r.conn || r.conn->closed(); }),
            regs.end());
        if (regs.empty()) it = remoteMethods_.erase(it);
        else ++it;
    }
}

void KlippyUdsServer::subscriptionRefreshTick() {
    // refreshSubscriptions() may be invoked off the event-loop thread;
    // serialize ticks so subscription baselines are not mutated
    // concurrently.
    std::lock_guard<std::mutex> tickLock(subscriptionTickMutex_);

    // Copy subscription list under lock
    std::vector<Subscription*> activeSubs;
    {
        std::lock_guard<std::recursive_mutex> lock(transportMutex_);
        for (auto& sub : subscriptions_) {
            if (sub.conn && !sub.conn->closed()) {
                activeSubs.push_back(&sub);
            }
        }
    }

    double eventtime = std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();

    for (auto* subPtr : activeSubs) {
        auto& sub = *subPtr;

        // Query current status with upstream objects/query semantics:
        // every subscribed object is present and missing fields read as
        // null, so field removal is detected as a change to null.
        auto status = server().queryObjectsRequest(sub.objects);

        // Compute diff against baseline.
        // Upstream diffs the FULL status map against last_query, then
        // filters per subscription: a null (all-fields) subscription
        // reports every changed field — including fields added to or
        // removed from the object's status — while an explicit field
        // list reports only those fields, and an empty list reports
        // nothing (`if not req_items: continue`).
        std::map<std::string, JsonValue> diff;
        for (const auto& [objName, fieldsOpt] : sub.objects) {
            if (fieldsOpt.has_value() && fieldsOpt->empty()) continue;
            auto sit = status.find(objName);
            std::map<std::string, JsonValue> objDiff;
            if (!fieldsOpt.has_value()) {
                // All-fields: union of current and baseline keys so a
                // removed field diffs to null and a new field diffs in.
                std::set<std::string> keys;
                if (sit != status.end()) {
                    for (const auto& [f, _] : sit->second) keys.insert(f);
                }
                for (const auto& [f, _] : sub.baseline[objName]) {
                    keys.insert(f);
                }
                for (const auto& f : keys) {
                    JsonValue v; // default = null (absent reads as null)
                    if (sit != status.end()) {
                        auto fit = sit->second.find(f);
                        if (fit != sit->second.end()) v = fit->second;
                    }
                    auto bit = sub.baseline[objName].find(f);
                    JsonValue prev;
                    if (bit != sub.baseline[objName].end()) {
                        prev = bit->second;
                    }
                    if (!(prev.dump() == v.dump())) {
                        objDiff[f] = v;
                    }
                }
                // Baseline becomes the full current status (upstream
                // last_query[obj] = res).
                if (sit != status.end()) {
                    sub.baseline[objName] = sit->second;
                } else {
                    sub.baseline[objName].clear();
                }
            } else {
                for (const auto& f : *fieldsOpt) {
                    JsonValue v; // default = null
                    if (sit != status.end()) {
                        auto fit = sit->second.find(f);
                        if (fit != sit->second.end()) v = fit->second;
                    }
                    auto& base = sub.baseline[objName];
                    auto bit = base.find(f);
                    JsonValue prev;
                    if (bit != base.end()) prev = bit->second;
                    if (!(prev.dump() == v.dump())) {
                        objDiff[f] = v;
                    }
                    base[f] = v;
                }
            }
            if (!objDiff.empty()) {
                diff[objName] = JsonValue(objDiff);
            }
        }

        if (diff.empty()) continue;

        // Build push message from template (upstream: dict(template) with
        // params={'eventtime','status'}).
        JsonValue msg = sub.responseTemplate;
        if (!msg.isObject()) msg = JsonValue(std::map<std::string, JsonValue>{});
        msg.asObject()["params"] = JsonValue(std::map<std::string, JsonValue>{
            {"status", JsonValue(diff)},
            {"eventtime", JsonValue(eventtime)}
        });

        {
            std::lock_guard<std::recursive_mutex> lock(transportMutex_);
            if (sub.conn && !sub.conn->closed()) {
                sub.conn->sendFrame(msg.dump());
            }
        }
    }
}

} // namespace tether::klipper::klippy
