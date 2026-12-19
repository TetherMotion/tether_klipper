// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file Webhooks.cpp
 * @brief Master port of klippy/webhooks.py (see Webhooks.hpp).
 */

#include "tether/klipper/host/Webhooks.hpp"

#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Util.hpp"
#include "tether/klipper/host/WebhookServerSocket.hpp"

#include <unistd.h>

#ifndef TETHER_KLIPPER_SOURCE_DIR
#define TETHER_KLIPPER_SOURCE_DIR ""
#endif

#include <algorithm>
#include <cstring>
#include <map>
#include <set>

namespace tether::klipper::host {
namespace {

constexpr double kSubscriptionRefreshTime = 0.25;

// -- StatusValue helpers ----------------------------------------------------

bool statusValueEqual(const StatusValue& a, const StatusValue& b)
{
    const auto& av = a.data;
    const auto& bv = b.data;
    if (av.index() != bv.index())
        return false;
    if (const auto* ai = std::get_if<int64_t>(&av))
        return *ai == *std::get_if<int64_t>(&bv);
    if (const auto* ad = std::get_if<double>(&av))
        return *ad == *std::get_if<double>(&bv);
    if (const auto* ab = std::get_if<bool>(&av))
        return *ab == *std::get_if<bool>(&bv);
    if (const auto* as = std::get_if<std::string>(&av))
        return *as == *std::get_if<std::string>(&bv);
    if (const auto* al = std::get_if<std::unique_ptr<StatusList>>(&av))
    {
        const auto* bl = std::get_if<std::unique_ptr<StatusList>>(&bv);
        if (!bl || (*al)->items.size() != (*bl)->items.size())
            return false;
        for (size_t i = 0; i < (*al)->items.size(); ++i)
            if (!statusValueEqual((*al)->items[i], (*bl)->items[i]))
                return false;
        return true;
    }
    const auto* am = std::get_if<std::unique_ptr<StatusMap>>(&av);
    const auto* bm = std::get_if<std::unique_ptr<StatusMap>>(&bv);
    if (!am || !bm || (*am)->items.size() != (*bm)->items.size())
        return false;
    for (const auto& [k, v] : (*am)->items)
    {
        auto it = (*bm)->items.find(k);
        if (it == (*bm)->items.end() || !statusValueEqual(v, it->second))
            return false;
    }
    return true;
}

std::string statusKeyString(const StatusValue& v)
{
    if (const auto* s = std::get_if<std::string>(&v.data))
        return *s;
    if (const auto* i = std::get_if<int64_t>(&v.data))
        return std::to_string(*i);
    if (const auto* d = std::get_if<double>(&v.data))
        return std::to_string(*d);
    return {};
}

const StatusValue* findParam(const StatusMap& params,
                             const std::string& item)
{
    auto it = params.items.find(item);
    return it == params.items.end() ? nullptr : &it->second;
}

StatusValue cloneOr(const StatusValue* v, const StatusValue& fallback)
{
    return v ? cloneStatusValue(*v) : cloneStatusValue(fallback);
}

bool isStringList(const StatusValue& v)
{
    const auto* l = std::get_if<std::unique_ptr<StatusList>>(&v.data);
    if (!l)
        return false;
    for (const auto& item : (*l)->items)
        if (!std::holds_alternative<std::string>(item.data))
            return false;
    return true;
}

} // namespace

// ---------------------------------------------------------------------------
// WebRequest
// ---------------------------------------------------------------------------

WebRequest::WebRequest(std::shared_ptr<WebhookClient> client,
                       std::string method, StatusMap params,
                       std::optional<StatusValue> id)
    : client_(std::move(client)),
      method_(std::move(method)),
      params_(std::move(params)),
      id_(std::move(id))
{
}

const StatusValue* WebRequest::findParam(const std::string& item) const
{
    return ::tether::klipper::host::findParam(params_, item);
}

void WebRequest::missingArg(const std::string& item) const
{
    throw WebRequestError("Missing Argument [" + item + "]");
}

void WebRequest::badType(const std::string& item) const
{
    throw WebRequestError("Invalid Argument Type [" + item + "]");
}

const StatusValue& WebRequest::get(const std::string& item) const
{
    const StatusValue* v = findParam(item);
    if (!v)
        missingArg(item);
    return *v;
}

const StatusValue& WebRequest::getOr(const std::string& item,
                                     const StatusValue& fallback) const
{
    const StatusValue* v = findParam(item);
    return v ? *v : fallback;
}

std::string WebRequest::getStr(
    const std::string& item, const std::optional<std::string>& fallback) const
{
    const StatusValue* v = findParam(item);
    if (!v)
    {
        if (fallback.has_value())
            return *fallback;
        missingArg(item);
    }
    const auto* s = std::get_if<std::string>(&v->data);
    if (!s)
        badType(item);
    return *s;
}

int64_t WebRequest::getInt(
    const std::string& item, const std::optional<int64_t>& fallback) const
{
    const StatusValue* v = findParam(item);
    if (!v)
    {
        if (fallback.has_value())
            return *fallback;
        missingArg(item);
    }
    if (const auto* i = std::get_if<int64_t>(&v->data))
        return *i;
    badType(item);
}

double WebRequest::getFloat(
    const std::string& item, const std::optional<double>& fallback) const
{
    const StatusValue* v = findParam(item);
    if (!v)
    {
        if (fallback.has_value())
            return *fallback;
        missingArg(item);
    }
    if (const auto* i = std::get_if<int64_t>(&v->data))
        return static_cast<double>(*i);
    if (const auto* d = std::get_if<double>(&v->data))
        return *d;
    badType(item);
}

const StatusMap& WebRequest::getDict(const std::string& item,
                                     const StatusMap* fallback) const
{
    const StatusValue* v = findParam(item);
    if (!v)
    {
        if (fallback)
            return *fallback;
        missingArg(item);
    }
    const auto* m = std::get_if<std::unique_ptr<StatusMap>>(&v->data);
    if (!m)
        badType(item);
    return **m;
}

const StatusList& WebRequest::getList(const std::string& item) const
{
    const StatusValue* v = findParam(item);
    if (!v)
        missingArg(item);
    const auto* l = std::get_if<std::unique_ptr<StatusList>>(&v->data);
    if (!l)
        badType(item);
    return **l;
}

void WebRequest::send(StatusValue data)
{
    if (response_.has_value())
        throw WebRequestError("Multiple calls to send not allowed");
    response_ = std::move(data);
}

void WebRequest::setError(const std::string& message)
{
    isError_ = true;
    errorMessage_ = message;
}

std::optional<StatusMap> WebRequest::finish() const
{
    if (!id_.has_value())
        return std::nullopt;
    StatusMap out;
    out.items["id"] = cloneStatusValue(*id_);
    if (isError_)
    {
        StatusMap err;
        err.items["error"] = statusString("WebRequestError");
        err.items["message"] = statusString(errorMessage_);
        out.items["error"] = statusObject(std::move(err));
    }
    else if (response_.has_value())
    {
        out.items["result"] = cloneStatusValue(*response_);
    }
    else
    {
        out.items["result"] = statusObject(StatusMap{});
    }
    return out;
}

// ---------------------------------------------------------------------------
// Webhooks
// ---------------------------------------------------------------------------

Webhooks::Webhooks(Printer& printer) : printer_(printer)
{
    registerEndpoint("list_endpoints",
                     [this](WebRequest& req) { handleListEndpoints(req); });
    registerEndpoint("info", [this](WebRequest& req) { handleInfo(req); });
    registerEndpoint("emergency_stop",
                     [this](WebRequest& req) { handleEmergencyStop(req); });
    registerEndpoint("register_remote_method",
                     [this](WebRequest& req) {
                         handleRegisterRemoteMethod(req);
                     });

    // Upstream add_early_printer_objects creates GCodeHelper and
    // QueryStatusHelper alongside the WebHooks object.
    helpers_.push_back(std::make_shared<GCodeHelper>(printer_, *this));
    helpers_.push_back(std::make_shared<QueryStatusHelper>(printer_, *this));

    // Upstream WebHooks.__init__ ends with self.sconn = ServerSocket(...).
    // The socket self-disables without apiserver/debuginput.
    serverSocket_ =
        std::make_unique<WebhookServerSocket>(*this, printer_);
}

Webhooks::~Webhooks() = default;

std::pair<bool, std::string> Webhooks::stats(double eventtime)
{
    // Upstream: return self.sconn.stats(eventtime) -> (False, "").
    if (serverSocket_)
        serverSocket_->stats(eventtime);
    return {false, ""};
}

StatusMap Webhooks::getStatus(double eventtime)
{
    (void)eventtime;
    auto [msg, state] = printer_.stateMessage();
    StatusMap out;
    out.items["state"] = statusString(state);
    out.items["state_message"] = statusString(msg);
    return out;
}

void Webhooks::registerEndpoint(const std::string& path,
                                EndpointCallback cb)
{
    if (endpoints_.count(path) || muxEndpoints_.count(path))
        throw WebRequestError("Path already registered to an endpoint");
    endpoints_[path] = std::move(cb);
    endpointOrder_.push_back(path);
}

void Webhooks::registerMuxEndpoint(const std::string& path,
                                   const std::string& key,
                                   std::optional<std::string> value,
                                   EndpointCallback cb)
{
    auto it = muxEndpoints_.find(path);
    if (it == muxEndpoints_.end())
    {
        if (endpoints_.count(path))
            throw WebRequestError("Path already registered to an endpoint");
        // Upstream registers a single dispatch endpoint per mux path.
        endpoints_[path] = [this, path](WebRequest& req) {
            handleMux(req, path);
        };
        endpointOrder_.push_back(path);
        it = muxEndpoints_.emplace(path, MuxEndpoint{key, {}}).first;
    }
    MuxEndpoint& mux = it->second;
    if (mux.key != key)
        throw ConfigError("mux endpoint " + path + " " + key + " " +
                          (value ? *value : std::string("None")) +
                          " may have only one key (" + mux.key + ")");
    if (mux.values.count(value))
        throw ConfigError("mux endpoint " + path + " " + key + " " +
                          (value ? *value : std::string("None")) +
                          " already registered");
    mux.values[value] = std::move(cb);
}

void Webhooks::handleMux(WebRequest& req, const std::string& path)
{
    auto it = muxEndpoints_.find(path);
    if (it == muxEndpoints_.end())
        throw WebRequestError("webhooks: No registered callback for path '" +
                              path + "'");
    MuxEndpoint& mux = it->second;
    const bool hasNone = mux.values.count(std::nullopt) != 0;
    std::optional<std::string> keyParam;
    if (hasNone)
    {
        const StatusValue* v = findParam(req.params(), mux.key);
        // Upstream params.get(key, None): an explicit JSON null is the
        // None mux value, same as an absent key.
        if (v && !std::holds_alternative<std::monostate>(v->data))
            keyParam = statusKeyString(*v);
    }
    else
    {
        // Required key: missing -> Missing Argument, wrong type handled
        // by treating non-scalar as an invalid value below.
        const StatusValue& v = req.get(mux.key);
        keyParam = statusKeyString(v);
        if (keyParam->empty() &&
            !std::holds_alternative<std::string>(v.data) &&
            !std::holds_alternative<int64_t>(v.data) &&
            !std::holds_alternative<double>(v.data))
            throw WebRequestError("The value is not valid for " + mux.key);
    }
    auto vit = mux.values.find(keyParam);
    if (vit == mux.values.end())
        throw WebRequestError("The value '" +
                              (keyParam ? *keyParam : std::string("None")) +
                              "' is not valid for " + mux.key);
    vit->second(req);
}

Webhooks::EndpointCallback Webhooks::getCallback(
    const std::string& path) const
{
    auto it = endpoints_.find(path);
    if (it == endpoints_.end())
        throw WebRequestError("webhooks: No registered callback for path '" +
                              path + "'");
    return it->second;
}

std::vector<std::string> Webhooks::endpointNames() const
{
    // Upstream list(self._endpoints.keys()) — insertion order.
    return endpointOrder_;
}

std::optional<StatusMap> Webhooks::handleRequest(
    std::shared_ptr<WebhookClient> client, const std::string& method,
    StatusMap params, std::optional<StatusValue> id)
{
    WebRequest req(std::move(client), method, std::move(params), std::move(id));
    try
    {
        auto cb = getCallback(method);
        cb(req);
    }
    catch (const CommandError& e)
    {
        req.setError(e.what());
    }
    catch (const std::exception& e)
    {
        const std::string msg = "Internal Error on WebRequest: " + method;
        printer_.log(msg);
        req.setError(e.what());
        printer_.invokeShutdown(msg);
    }
    catch (...)
    {
        const std::string msg = "Internal Error on WebRequest: " + method;
        printer_.log(msg);
        req.setError("unknown internal error");
        printer_.invokeShutdown(msg);
    }
    // Deferred endpoint: it owns the response and completes it later via
    // sendDeferredResponse/sendDeferredError.  A deferred request that
    // also errored still finishes here so the client gets the error.
    if (req.isDeferred() && !req.isError())
        return std::nullopt;
    auto result = req.finish();
    if (result && req.client() && !req.client()->isClosed())
        req.client()->send(*result);
    return result;
}

void Webhooks::sendDeferredResponse(
    std::shared_ptr<WebhookClient> client,
    const std::optional<StatusValue>& id, StatusValue result)
{
    if (!id.has_value() || !client || client->isClosed())
        return;
    StatusMap out;
    out.items["id"] = cloneStatusValue(*id);
    out.items["result"] = cloneStatusValue(result);
    client->send(out);
}

void Webhooks::sendDeferredError(
    std::shared_ptr<WebhookClient> client,
    const std::optional<StatusValue>& id, const std::string& message)
{
    if (!id.has_value() || !client || client->isClosed())
        return;
    StatusMap err;
    err.items["error"] = statusString("WebRequestError");
    err.items["message"] = statusString(message);
    StatusMap out;
    out.items["id"] = cloneStatusValue(*id);
    out.items["error"] = statusObject(std::move(err));
    client->send(out);
}

void Webhooks::callRemoteMethod(const std::string& method, StatusMap kwargs)
{
    auto it = remoteMethods_.find(method);
    if (it == remoteMethods_.end())
        throw CommandError("Remote method '" + method + "' not registered");
    std::vector<RemoteMethodReg> valid;
    for (auto& reg : it->second)
    {
        auto client = reg.client.lock();
        if (!client || client->isClosed())
            continue;
        StatusMap out;
        out.items["params"] = statusObject(cloneStatusMap(kwargs));
        for (const auto& [k, v] : reg.templ.items)
            out.items[k] = cloneStatusValue(v);
        client->send(out);
        valid.push_back(std::move(reg));
    }
    if (valid.empty())
    {
        remoteMethods_.erase(it);
        throw CommandError("No active connections for method '" + method +
                           "'");
    }
    it->second = std::move(valid);
}

size_t Webhooks::remoteMethodCount(const std::string& method) const
{
    auto it = remoteMethods_.find(method);
    if (it == remoteMethods_.end())
        return 0;
    size_t n = 0;
    for (const auto& reg : it->second)
        if (auto c = reg.client.lock(); c && !c->isClosed())
            ++n;
    return n;
}

void Webhooks::handleListEndpoints(WebRequest& req)
{
    StatusList list;
    for (const auto& name : endpointNames())
        list.items.push_back(statusString(name));
    StatusMap out;
    out.items["endpoints"] = statusArray(std::move(list));
    req.send(statusObject(std::move(out)));
}

void Webhooks::handleInfo(WebRequest& req)
{
    // client_info is optional; when present it must be a dict.
    if (const StatusValue* ci = findParam(req.params(), "client_info"))
    {
        const auto* m = std::get_if<std::unique_ptr<StatusMap>>(&ci->data);
        if (!m)
            throw WebRequestError("Invalid Argument Type [client_info]");
        if (req.client())
            req.client()->setClientInfo(m->get());
    }
    auto [msg, state] = printer_.stateMessage();
    StatusMap out;
    out.items["state"] = statusString(state);
    out.items["state_message"] = statusString(msg);
    char host[256] = {};
    ::gethostname(host, sizeof(host) - 1);
    out.items["hostname"] = statusString(host);
    // Upstream: klipper_path = klipper repo root, python_path =
    // sys.executable. master equivalents: the tether_klipper source/install
    // root (compile-time) and the running host binary.
    out.items["klipper_path"] =
        statusString(TETHER_KLIPPER_SOURCE_DIR);
    out.items["python_path"] =
        statusString(executablePath());
    out.items["process_id"] = statusInt(static_cast<int64_t>(::getpid()));
    out.items["user_id"] = statusInt(static_cast<int64_t>(::getuid()));
    out.items["group_id"] = statusInt(static_cast<int64_t>(::getgid()));
    const StartArgs& args = printer_.startArgs();
    // Upstream response[sa] = start_args.get(sa) — the keys are always
    // present, JSON null when the arg is unset.
    auto put = [&](const char* key, const std::string& v) {
        out.items[key] =
            v.empty() ? StatusValue{} : statusString(v);
    };
    put("log_file", args.logFile.value_or(""));
    put("config_file", args.configFile);
    put("software_version", args.softwareVersion);
    put("cpu_info", args.cpuInfo);
    req.send(statusObject(std::move(out)));
}

void Webhooks::handleEmergencyStop(WebRequest& req)
{
    printer_.invokeShutdown("Shutdown due to webhooks request");
    req.send(statusObject(StatusMap{}));
}

void Webhooks::handleRegisterRemoteMethod(WebRequest& req)
{
    const StatusMap& templ = req.getDict("response_template");
    std::string method = req.getStr("remote_method");
    auto client = req.client();
    if (!client)
        throw WebRequestError("register_remote_method requires a client");
    // Upstream _remote_methods[method][conn] = template — one template
    // per connection; re-registering replaces it.
    auto& regs = remoteMethods_[method];
    regs.erase(std::remove_if(regs.begin(), regs.end(),
                              [&](const RemoteMethodReg& r) {
                                  auto c = r.client.lock();
                                  return c.get() == client.get();
                              }),
               regs.end());
    RemoteMethodReg reg;
    reg.client = client;
    reg.templ = cloneStatusMap(templ);
    regs.push_back(std::move(reg));
    req.send(statusObject(StatusMap{}));
}

// ---------------------------------------------------------------------------
// GCodeHelper
// ---------------------------------------------------------------------------

GCodeHelper::GCodeHelper(Printer& printer, Webhooks& webhooks)
    : printer_(printer), webhooks_(webhooks)
{
    auto gobj = printer_.lookupObject("gcode", nullptr);
    gcode_ = dynamic_cast<GcodeDispatch*>(gobj.get());

    webhooks_.registerEndpoint(
        "gcode/help",
        [this](WebRequest& req) { handleHelp(req); });
    webhooks_.registerEndpoint(
        "gcode/script", [this](WebRequest& req) { handleScript(req); });
    webhooks_.registerEndpoint(
        "gcode/restart", [this](WebRequest& req) { handleRestart(req); });
    webhooks_.registerEndpoint(
        "gcode/firmware_restart",
        [this](WebRequest& req) { handleFirmwareRestart(req); });
    webhooks_.registerEndpoint(
        "gcode/subscribe_output",
        [this](WebRequest& req) { handleSubscribeOutput(req); });
}

void GCodeHelper::handleHelp(WebRequest& req)
{
    if (!gcode_)
        throw CommandError("Unable to find printer object 'gcode'");
    StatusMap out;
    for (const auto& [cmd, desc] : gcode_->getCommandHelp())
        out.items[cmd] = statusString(desc);
    req.send(statusObject(std::move(out)));
}

void GCodeHelper::runScript(const std::string& script)
{
    if (!gcode_)
        throw CommandError("Unable to find printer object 'gcode'");
    scriptTasks_.push_back(gcode_->runScript(script));
    // Reap finished tasks; suspended ones stay alive until they complete.
    scriptTasks_.erase(
        std::remove_if(scriptTasks_.begin(), scriptTasks_.end(),
                       [](Task<void>& t) { return t.done(); }),
        scriptTasks_.end());
}

void GCodeHelper::handleScript(WebRequest& req)
{
    runScript(req.getStr("script"));
    req.send(statusObject(StatusMap{}));
}

void GCodeHelper::handleRestart(WebRequest& req)
{
    runScript("restart");
    req.send(statusObject(StatusMap{}));
}

void GCodeHelper::handleFirmwareRestart(WebRequest& req)
{
    runScript("firmware_restart");
    req.send(statusObject(StatusMap{}));
}

void GCodeHelper::outputCallback(const std::string& msg)
{
    clients_.erase(
        std::remove_if(clients_.begin(), clients_.end(),
                       [](const OutputSub& s) {
                           auto c = s.client.lock();
                           return !c || c->isClosed();
                       }),
        clients_.end());
    for (auto& sub : clients_)
    {
        auto client = sub.client.lock();
        if (!client || client->isClosed())
            continue;
        StatusMap out = cloneStatusMap(sub.templ);
        StatusMap params;
        params.items["response"] = statusString(msg);
        out.items["params"] = statusObject(std::move(params));
        client->send(out);
    }
}

void GCodeHelper::handleSubscribeOutput(WebRequest& req)
{
    auto client = req.client();
    if (!client)
        throw WebRequestError("gcode/subscribe_output requires a client");
    StatusMap templ;
    if (const StatusValue* tv = findParam(req.params(), "response_template"))
    {
        const auto* m = std::get_if<std::unique_ptr<StatusMap>>(&tv->data);
        if (!m)
            throw WebRequestError("Invalid Argument Type [response_template]");
        templ = cloneStatusMap(**m);
    }
    // Replace any existing subscription for this client.
    clients_.erase(std::remove_if(
                       clients_.begin(), clients_.end(),
                       [&](const OutputSub& s) {
                           auto c = s.client.lock();
                           return c.get() == client.get();
                       }),
                   clients_.end());
    clients_.push_back(OutputSub{client, std::move(templ)});
    if (!isOutputRegistered_ && gcode_)
    {
        gcode_->registerOutputHandler(
            [this](const std::string& m) { outputCallback(m); });
        isOutputRegistered_ = true;
    }
    req.send(statusObject(StatusMap{}));
}

// ---------------------------------------------------------------------------
// QueryStatusHelper
// ---------------------------------------------------------------------------

QueryStatusHelper::QueryStatusHelper(Printer& printer, Webhooks& webhooks)
    : printer_(printer), webhooks_(webhooks)
{
    webhooks_.registerEndpoint(
        "objects/list", [this](WebRequest& req) { handleList(req); });
    webhooks_.registerEndpoint(
        "objects/query",
        [this](WebRequest& req) { handleQuery(req, false); });
    webhooks_.registerEndpoint(
        "objects/subscribe",
        [this](WebRequest& req) { handleSubscribe(req); });
}

QueryStatusHelper::~QueryStatusHelper()
{
    if (queryTimer_)
        printer_.reactor().unregisterTimer(queryTimer_);
}

std::map<std::string, std::optional<std::vector<std::string>>>
QueryStatusHelper::parseObjectsParam(const StatusMap& objects)
{
    std::map<std::string, std::optional<std::vector<std::string>>> out;
    for (const auto& [name, v] : objects.items)
    {
        if (std::holds_alternative<std::monostate>(v.data))
        {
            out[name] = std::nullopt;
            continue;
        }
        const auto* l = std::get_if<std::unique_ptr<StatusList>>(&v.data);
        if (!l || !isStringList(v))
            throw WebRequestError("Invalid argument");
        std::vector<std::string> fields;
        for (const auto& item : (*l)->items)
            fields.push_back(std::get<std::string>(item.data));
        out[name] = std::move(fields);
    }
    return out;
}

StatusValue QueryStatusHelper::statusParams(double eventtime, StatusMap status)
{
    StatusMap params;
    params.items["eventtime"] = statusDouble(eventtime);
    params.items["status"] = statusObject(std::move(status));
    return statusObject(std::move(params));
}

StatusMap QueryStatusHelper::collectStatus(
    const std::map<std::string,
                   std::optional<std::vector<std::string>>>& objects,
    double eventtime)
{
    StatusMap cquery;
    // One no-pause guard for the whole collection (upstream
    // assert_no_pause around the subscriber loop).
    auto guard = printer_.reactor().assertNoPause();
    for (const auto& [objName, reqItems] : objects)
    {
        auto po = printer_.lookupObject(objName, nullptr);
        StatusMap res;
        if (po && po->hasGetStatus())
            res = po->getStatus(eventtime);
        std::vector<std::string> fields;
        if (reqItems.has_value())
        {
            fields = *reqItems;
        }
        else
        {
            for (const auto& [k, v] : res.items)
                fields.push_back(k);
        }
        StatusMap cres;
        for (const auto& field : fields)
        {
            auto it = res.items.find(field);
            if (it != res.items.end())
                cres.items[field] = cloneStatusValue(it->second);
            else
                cres.items[field] = statusNull();
        }
        // Upstream _do_query always treats request queries as is_query
        // (full snapshot), so every requested object is included even
        // when its filtered result is empty.
        cquery.items[objName] = statusObject(std::move(cres));
    }
    return cquery;
}

void QueryStatusHelper::handleList(WebRequest& req)
{
    StatusList list;
    for (const auto& [name, obj] : printer_.lookupObjects(""))
        // Upstream hasattr(o, 'get_status') is False for the None
        // entries side-effect-only modules leave in objects.
        if (obj && obj->hasGetStatus())
            list.items.push_back(statusString(name));
    StatusMap out;
    out.items["objects"] = statusArray(std::move(list));
    req.send(statusObject(std::move(out)));
}

void QueryStatusHelper::handleQuery(WebRequest& req, bool isSubscribe)
{
    const StatusMap& objectsParam = req.getDict("objects");
    auto objects = parseObjectsParam(objectsParam);

    // Upstream fetches response_template for both paths but only uses
    // it for subscription push notifications — the query/subscribe
    // response itself is always {'eventtime','status'} (the pending-
    // query completion payload), never template-merged.
    StatusMap templ;
    if (const StatusValue* tv = findParam(req.params(), "response_template"))
    {
        const auto* m = std::get_if<std::unique_ptr<StatusMap>>(&tv->data);
        if (!m)
            throw WebRequestError("Invalid Argument Type [response_template]");
        templ = cloneStatusMap(**m);
    }
    const double eventtime = printer_.reactor().monotonic();
    auto client = req.client();

    if (isSubscribe)
    {
        if (!client)
            throw WebRequestError("objects/subscribe requires a client");
        // Immediate snapshot: upstream sends the full current status.
        StatusMap snapshot = collectStatus(objects, eventtime);
        Subscription sub;
        sub.templ = std::move(templ);
        // Keep the requested field spec verbatim: a disengaged optional
        // stays "all fields" so fields added to an object's status after
        // subscribing are picked up by the diff timer (upstream keeps
        // the None entry in the subscription dict).
        sub.objects = objects;
        // Seed last_status with the full current status of every
        // subscribed object so the first diff tick only reports changes.
        for (const auto& [objName, reqItems] : sub.objects)
        {
            (void)reqItems;
            auto po = printer_.lookupObject(objName, nullptr);
            if (po && po->hasGetStatus())
                sub.lastStatus[objName] = po->getStatus(eventtime);
        }
        // Upstream response is the pending-query completion payload:
        // {'eventtime','status'} — no response_template merge.
        req.send(statusParams(eventtime, std::move(snapshot)));

        clients_[client] = std::move(sub);

        if (!queryTimer_)
            queryTimer_ = printer_.reactor().registerTimer(
                [this](double et) { return doQuery(et); },
                printer_.reactor().monotonic());
        return;
    }

    // One-shot query: same payload shape as the subscription snapshot.
    StatusMap cquery = collectStatus(objects, eventtime);
    req.send(statusParams(eventtime, std::move(cquery)));
}

void QueryStatusHelper::handleSubscribe(WebRequest& req)
{
    handleQuery(req, true);
}

double QueryStatusHelper::doQuery(double eventtime)
{
    if (clients_.empty())
    {
        queryTimer_.reset();
        return Reactor::NEVER;
    }

    // Per-eventtime object status cache shared across clients.
    std::map<std::string, StatusMap> statusCache;
    auto getStatus = [&](const std::string& objName) -> StatusMap& {
        auto it = statusCache.find(objName);
        if (it == statusCache.end())
        {
            StatusMap res;
            auto po = printer_.lookupObject(objName, nullptr);
            if (po && po->hasGetStatus())
                res = po->getStatus(eventtime);
            it = statusCache.emplace(objName, std::move(res)).first;
        }
        return it->second;
    };

    for (auto it = clients_.begin(); it != clients_.end();)
    {
        auto client = it->first;
        if (client->isClosed())
        {
            it = clients_.erase(it);
            continue;
        }
        Subscription& sub = it->second;
        StatusMap cquery;
        for (const auto& [objName, reqItemsOpt] : sub.objects)
        {
            StatusMap& res = getStatus(objName);
            StatusMap& last = sub.lastStatus[objName];
            std::vector<std::string> fields;
            if (reqItemsOpt.has_value())
            {
                fields = *reqItemsOpt;
                // Upstream `if not req_items: continue` — an explicit
                // empty field list never produces updates.
                if (fields.empty())
                    continue;
            }
            else
            {
                // All-fields subscription: upstream diffs the full
                // status map, so the field set is the union of current
                // and previous keys — a removed field diffs to null and
                // a newly added field diffs in.
                std::set<std::string> keySet;
                for (const auto& [k, v] : res.items)
                    keySet.insert(k);
                for (const auto& [k, v] : last.items)
                    keySet.insert(k);
                fields.assign(keySet.begin(), keySet.end());
            }
            StatusMap cres;
            for (const auto& field : fields)
            {
                auto fit = res.items.find(field);
                const StatusValue* cur =
                    fit == res.items.end() ? nullptr : &fit->second;
                auto lit = last.items.find(field);
                const StatusValue* prev =
                    lit == last.items.end() ? nullptr : &lit->second;
                bool changed = (cur == nullptr) != (prev == nullptr);
                if (!changed && cur && prev &&
                    !statusValueEqual(*cur, *prev))
                    changed = true;
                if (changed)
                    cres.items[field] =
                        cur ? cloneStatusValue(*cur) : statusNull();
                // Update last status for this field.
                if (cur)
                    last.items[field] = cloneStatusValue(*cur);
                else
                    last.items.erase(field);
            }
            if (!cres.items.empty())
                cquery.items[objName] = statusObject(std::move(cres));
        }
        if (!cquery.items.empty())
        {
            StatusMap out = cloneStatusMap(sub.templ);
            out.items["params"] = statusParams(eventtime, std::move(cquery));
            client->send(out);
        }
        ++it;
    }

    if (clients_.empty())
    {
        queryTimer_.reset();
        return Reactor::NEVER;
    }
    return eventtime + kSubscriptionRefreshTime;
}

// ---------------------------------------------------------------------------
// Registration
// ---------------------------------------------------------------------------

void addEarlyPrinterObjectsWebhooks(Printer& printer)
{
    auto wh = std::make_shared<Webhooks>(printer);
    printer.addObject("webhooks", wh);
}

} // namespace tether::klipper::host
