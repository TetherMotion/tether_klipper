#pragma once

/**
 * @file Webhooks.hpp
 * @brief Master port of klippy/webhooks.py: the 'webhooks' printer object,
 * endpoint + mux-endpoint registry, remote-method calls, and the G-code /
 * object-query helpers (GCodeHelper / QueryStatusHelper).
 *
 * The socket server (ServerSocket/ClientConnection) is intentionally not
 * part of this object; a transport (UDS server, tests) supplies
 * WebhookClient instances and drives Webhooks::handleRequest().
 */

#include "Printer.hpp"
#include "PrinterObject.hpp"
#include "StatusTypes.hpp"

#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace tether::klipper::host {

class Webhooks;
class WebhookServerSocket;
class GcodeDispatch;
template<typename T>
struct Task;
template<>
struct Task<void>;

/// Upstream webhooks.WebRequestError (a gcode.CommandError).
class WebRequestError : public CommandError {
public:
    using CommandError::CommandError;
};

/// Upstream webhooks.Sentinel — marks an omitted `get()` default.
struct WebhookSentinel {};
inline constexpr WebhookSentinel kWebhookSentinel{};

/// Transport-side client connection (upstream ClientConnection). The UDS
/// server implementation serializes StatusMap payloads to JSON + 0x03;
/// tests may use an in-memory fake.
class WebhookClient {
public:
    virtual ~WebhookClient() = default;
    /// Upstream client uid (used for rollover info keys).
    virtual uint64_t uid() const = 0;
    virtual bool isClosed() const = 0;
    /// Deliver one response/notification object (already framed upstream).
    virtual void send(const StatusMap& data) = 0;
    /// Upstream set_client_info rollover hook (may be a no-op).
    virtual void setClientInfo(const StatusMap* info) = 0;
};

///
/// Upstream webhooks.WebRequest: one decoded JSON-RPC-style request.
/// `params` uses the StatusValue JSON-like vocabulary.
///
class WebRequest {
public:
    WebRequest(std::shared_ptr<WebhookClient> client,
               std::string method, StatusMap params,
               std::optional<StatusValue> id);

    std::shared_ptr<WebhookClient> client() const { return client_; }
    const std::string& method() const { return method_; }
    const StatusMap& params() const { return params_; }
    const std::optional<StatusValue>& id() const { return id_; }

    /// Upstream get(item, default, types): missing -> WebRequestError
    /// "Missing Argument [item]"; present-but-wrong-type ->
    /// "Invalid Argument Type [item]".
    const StatusValue& get(const std::string& item) const;
    const StatusValue& getOr(
        const std::string& item, const StatusValue& fallback) const;
    std::string getStr(const std::string& item,
                       const std::optional<std::string>& fallback =
                           std::nullopt) const;
    int64_t getInt(const std::string& item,
                   const std::optional<int64_t>& fallback =
                       std::nullopt) const;
    double getFloat(const std::string& item,
                    const std::optional<double>& fallback =
                        std::nullopt) const;
    const StatusMap& getDict(
        const std::string& item,
        const StatusMap* fallback = nullptr) const;
    const StatusList& getList(const std::string& item) const;

    /// Upstream send(data): exactly one response payload.
    void send(StatusValue data);
    /// Upstream set_error(error).
    void setError(const std::string& message);
    bool isError() const { return isError_; }
    const std::optional<StatusValue>& response() const { return response_; }

    /**
     * Mark this request as answered asynchronously (master extension —
     * upstream endpoints are always synchronous because MCU queries
     * block the reactor).  Webhooks::handleRequest() then skips
     * finish()/send; the endpoint completes the request later through
     * Webhooks::sendDeferredResponse / sendDeferredError using the
     * client()/id() captured before this WebRequest is destroyed.
     */
    void defer() { deferred_ = true; }
    bool isDeferred() const { return deferred_; }

    /**
     * Upstream finish(): nullptr when the request had no id; otherwise the
     * {"id":..,"result":..} / {"id":..,"error":{..}} envelope.
     */
    std::optional<StatusMap> finish() const;

private:
    [[noreturn]] void missingArg(const std::string& item) const;
    [[noreturn]] void badType(const std::string& item) const;
    const StatusValue* findParam(const std::string& item) const;

    std::shared_ptr<WebhookClient> client_;
    std::string method_;
    StatusMap params_;
    std::optional<StatusValue> id_;
    std::optional<StatusValue> response_;
    bool isError_ = false;
    bool deferred_ = false;
    std::string errorMessage_;
};

/// Upstream webhooks.WebHooks — the 'webhooks' printer object.
class Webhooks : public PrinterObject {
public:
    using EndpointCallback = std::function<void(WebRequest&)>;

    explicit Webhooks(Printer& printer);
    ~Webhooks() override;

    // -- PrinterObject ------------------------------------------------------
    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;
    /**
     * Upstream WebHooks.stats -> ServerSocket.stats: the once-per-second
     * unresponsive-client check. Returns {false, ""} like upstream.
     */
    std::pair<bool, std::string> stats(double eventtime) override;

    /// The AF_UNIX apiserver transport (upstream self.sconn); nullptr
    /// only if construction was skipped — upstream always creates it and
    /// lets ServerSocket self-disable, so this is never null in practice.
    WebhookServerSocket* serverSocket() const { return serverSocket_.get(); }

    // -- Endpoint registry -----------------------------------------------------
    /// Upstream register_endpoint: duplicate path -> WebRequestError.
    void registerEndpoint(const std::string& path, EndpointCallback cb);
    /**
     * Upstream register_mux_endpoint. `value` disengaged models the
     * Python-None mux value (optional-key endpoints).
     */
    void registerMuxEndpoint(
        const std::string& path, const std::string& key,
        std::optional<std::string> value, EndpointCallback cb);
    /// Upstream get_callback: throws WebRequestError for unknown paths.
    EndpointCallback getCallback(const std::string& path) const;
    /// Registered endpoint names (for list_endpoints / tests).
    std::vector<std::string> endpointNames() const;

    // -- Request dispatch -------------------------------------------------------
    /**
     * Upstream ClientConnection._process_request + finish + send: decode is
     * the caller's job; this validates nothing about JSON. Returns the
     * finished envelope (also delivered via client->send when non-null).
     */
    std::optional<StatusMap> handleRequest(
        std::shared_ptr<WebhookClient> client, const std::string& method,
        StatusMap params, std::optional<StatusValue> id);

    /**
     * Complete a request whose endpoint called WebRequest::defer():
     * delivers the {"id","result"} envelope over `client`.  No-op when
     * `id` is disengaged (JSON-RPC notification) or the client is gone —
     * matching WebRequest::finish()/handleRequest semantics.
     */
    void sendDeferredResponse(std::shared_ptr<WebhookClient> client,
                              const std::optional<StatusValue>& id,
                              StatusValue result);
    /// Same, for the {"id","error":{WebRequestError,message}} envelope.
    void sendDeferredError(std::shared_ptr<WebhookClient> client,
                           const std::optional<StatusValue>& id,
                           const std::string& message);

    // -- Remote methods ---------------------------------------------------------
    /// Upstream call_remote_method(method, **kwargs).
    void callRemoteMethod(const std::string& method, StatusMap kwargs) override;

    /// Test/inspection hook: number of live remote-method registrations.
    size_t remoteMethodCount(const std::string& method) const;

private:
    struct RemoteMethodReg {
        std::weak_ptr<WebhookClient> client;
        StatusMap templ;
    };
    struct MuxEndpoint {
        std::string key;
        /// optional<string> key: disengaged = upstream None value.
        std::map<std::optional<std::string>, EndpointCallback> values;
    };

    void handleMux(WebRequest& req, const std::string& path);
    void handleListEndpoints(WebRequest& req);
    void handleInfo(WebRequest& req);
    void handleEmergencyStop(WebRequest& req);
    void handleRegisterRemoteMethod(WebRequest& req);
    void registerMuxEndpointLocked(const std::string& path,
                                   const std::string& key,
                                   std::optional<std::string> value,
                                   EndpointCallback cb);

    Printer& printer_;
    // Owned helper objects whose endpoint callbacks capture `this`.
    // Declared first so it is destroyed last: endpoint callbacks stored in
    // the maps below must not outlive the helpers they reference.
    std::vector<std::shared_ptr<void>> helpers_;
    std::map<std::string, EndpointCallback> endpoints_;
    /// Insertion order of endpoints_ keys — upstream _endpoints is a
    /// dict, so list_endpoints reports registration order.
    std::vector<std::string> endpointOrder_;
    std::map<std::string, MuxEndpoint> muxEndpoints_;
    std::map<std::string, std::vector<RemoteMethodReg>> remoteMethods_;
    /// Upstream self.sconn = ServerSocket(self, printer) — created last in
    /// __init__, destroyed first (declared last) so client teardown never
    /// references dead endpoint state.
    std::unique_ptr<WebhookServerSocket> serverSocket_;
};

///
/// Upstream webhooks.GCodeHelper — gcode/{help,script,restart,
/// firmware_restart,subscribe_output} endpoints.
///
class GCodeHelper {
public:
    GCodeHelper(Printer& printer, Webhooks& webhooks);

private:
    void handleHelp(WebRequest& req);
    void handleScript(WebRequest& req);
    void handleRestart(WebRequest& req);
    void handleFirmwareRestart(WebRequest& req);
    void handleSubscribeOutput(WebRequest& req);
    void outputCallback(const std::string& msg);
    void runScript(const std::string& script);

    Printer& printer_;
    Webhooks& webhooks_;
    GcodeDispatch* gcode_ = nullptr;
    bool isOutputRegistered_ = false;
    struct OutputSub {
        std::weak_ptr<WebhookClient> client;
        StatusMap templ;
    };
    std::vector<OutputSub> clients_;
    /// Keeps spawned runScript() coroutines alive until they finish.
    std::vector<Task<void>> scriptTasks_;
};

///
/// Upstream webhooks.QueryStatusHelper — objects/{list,query,subscribe}.
/// The upstream blocking `complete.wait()` is mapped to synchronous
/// status collection at the current reactor time (same eventtime for all
/// objects in one request), with the 0.25s diff timer for subscriptions.
///
class QueryStatusHelper {
public:
    static constexpr double kSubscriptionRefreshTime = 0.25;

    QueryStatusHelper(Printer& printer, Webhooks& webhooks);
    ~QueryStatusHelper();

private:
    struct Subscription {
        /// object name -> requested fields (nullopt entry = all fields,
        /// kept live like upstream's None — fields added to or removed
        /// from the object's status are diffed every tick).
        std::map<std::string, std::optional<std::vector<std::string>>> objects;
        StatusMap templ;
        /// object name -> last observed full status, used as the diff
        /// baseline for this subscription (upstream diffs against a
        /// shared last_query; per-subscription baselines are equivalent
        /// because every subscribed object is queried every tick).
        std::map<std::string, StatusMap> lastStatus;
    };

    void handleList(WebRequest& req);
    void handleQuery(WebRequest& req, bool isSubscribe);
    void handleSubscribe(WebRequest& req);
    double doQuery(double eventtime);

    /// Validate the `objects` param; returns name -> requested fields.
    static std::map<std::string, std::optional<std::vector<std::string>>>
    parseObjectsParam(const StatusMap& objects);
    /// Collect {obj: {field: value}} for one client at one eventtime.
    StatusMap collectStatus(
        const std::map<std::string,
                       std::optional<std::vector<std::string>>>& objects,
        double eventtime);
    /// Build the {'eventtime','status'} result payload (upstream
    /// completion.complete({'eventtime','status'})).
    static StatusValue statusParams(double eventtime, StatusMap status);

    Printer& printer_;
    Webhooks& webhooks_;
    std::map<std::shared_ptr<WebhookClient>, Subscription> clients_;
    TimerHandle queryTimer_;
};

/// Upstream webhooks.add_early_printer_objects.
void addEarlyPrinterObjectsWebhooks(Printer& printer);

} // namespace tether::klipper::host
