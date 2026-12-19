// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_master_webhooks.cpp
 * @brief Tests for the master 'webhooks' printer object (KLIPPER-PLAN R0/R11):
 * endpoint + mux registry, request dispatch/finish envelopes, remote
 * methods, and the gcode/objects helper endpoints.
 */

#include <gtest/gtest.h>

#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/Webhooks.hpp"

#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

using namespace tether::klipper::host;

namespace {

class FakeClient : public WebhookClient {
public:
    explicit FakeClient(uint64_t id) : uid_(id) {}
    uint64_t uid() const override { return uid_; }
    bool isClosed() const override { return closed_; }
    void send(const StatusMap& data) override
    {
        sent_.push_back(cloneStatusMap(data));
    }
    void setClientInfo(const StatusMap* info) override
    {
        hasInfo_ = info != nullptr;
        if (info)
            info_ = cloneStatusMap(*info);
    }

    uint64_t uid_;
    bool closed_ = false;
    bool hasInfo_ = false;
    StatusMap info_;
    std::vector<StatusMap> sent_;
};

/// Mutable status object for objects/query + subscribe tests.
class FakeStatusObject : public PrinterObject {
public:
    FakeStatusObject(Printer* p, std::string tag) : PrinterObject(p), tag_(std::move(tag)) {}
    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double) override
    {
        StatusMap m;
        m.items["tag"] = statusString(tag_);
        m.items["count"] = statusInt(42);
        for (const auto& [k, v] : extra_.items)
            m.items[k] = cloneStatusValue(v);
        return m;
    }
    std::string tag_;
    /// Extra fields merged into getStatus — models status keys that
    /// appear/disappear after subscription (upstream diffs the full
    /// map, so all-fields subscribers see both directions).
    StatusMap extra_;
};

const StatusMap* asObject(const StatusValue& v)
{
    const auto* p = std::get_if<std::unique_ptr<StatusMap>>(&v.data);
    return p ? p->get() : nullptr;
}

const StatusList* asArray(const StatusValue& v)
{
    const auto* p = std::get_if<std::unique_ptr<StatusList>>(&v.data);
    return p ? p->get() : nullptr;
}

std::string asString(const StatusValue& v)
{
    const auto* s = std::get_if<std::string>(&v.data);
    return s ? *s : std::string();
}

int64_t asInt(const StatusValue& v)
{
    const auto* i = std::get_if<int64_t>(&v.data);
    return i ? *i : -1;
}

struct Fixture {
    Fixture()
    {
        args.configFile = "/tmp/tether_webhooks_test.cfg";
        printer = std::make_unique<Printer>(reactor, args);
        addEarlyPrinterObjects(*printer);
        addEarlyPrinterObjectsWebhooks(*printer);
        wh = std::static_pointer_cast<Webhooks>(
            printer->lookupObject("webhooks", nullptr));
        if (wh == nullptr)
            throw std::runtime_error("webhooks printer object missing");
        client = std::make_shared<FakeClient>(7);
    }

    /// objects/{query,subscribe} `objects` param helper.
    static StatusMap objectsParam(
        std::initializer_list<std::pair<const char*, StatusValue>> entries)
    {
        StatusMap objects;
        for (const auto& [name, v] : entries)
            objects.items[name] = cloneStatusValue(v);
        StatusMap params;
        params.items["objects"] = statusObject(std::move(objects));
        return params;
    }

    Reactor reactor;
    StartArgs args;
    std::unique_ptr<Printer> printer;
    std::shared_ptr<Webhooks> wh;
    std::shared_ptr<FakeClient> client;
    std::shared_ptr<FakeStatusObject> fake;
};

std::optional<StatusValue> makeId(int64_t v)
{
    return statusInt(v);
}

// -- Endpoint registry ---------------------------------------------------------

TEST(WebhooksRegistry, UnknownPathReturnsErrorEnvelope) {
    Fixture f;
    auto resp = f.wh->handleRequest(f.client, "no/such/path", {}, makeId(1));
    ASSERT_TRUE(resp.has_value());
    ASSERT_TRUE(resp->items.count("id"));
    ASSERT_TRUE(resp->items.count("error"));
    const StatusMap* err = asObject(resp->items.at("error"));
    ASSERT_NE(err, nullptr);
    EXPECT_EQ(asString(err->items.at("error")), "WebRequestError");
    EXPECT_NE(asString(err->items.at("message")).find("No registered callback"),
              std::string::npos);
    // The same envelope was delivered to the client.
    ASSERT_EQ(f.client->sent_.size(), 1u);
    EXPECT_TRUE(f.client->sent_[0].items.count("error"));
}

TEST(WebhooksRegistry, NotificationWithoutIdSendsNothing) {
    Fixture f;
    auto resp = f.wh->handleRequest(f.client, "no/such/path", {}, std::nullopt);
    EXPECT_FALSE(resp.has_value());
    EXPECT_TRUE(f.client->sent_.empty());
}

TEST(WebhooksRegistry, ListEndpointsIncludesHelperEndpoints) {
    Fixture f;
    auto resp = f.wh->handleRequest(f.client, "list_endpoints", {}, makeId(2));
    ASSERT_TRUE(resp.has_value());
    const StatusMap* result = asObject(resp->items.at("result"));
    ASSERT_NE(result, nullptr);
    const StatusList* endpoints = asArray(result->items.at("endpoints"));
    ASSERT_NE(endpoints, nullptr);
    std::vector<std::string> names;
    for (const auto& item : endpoints->items)
        names.push_back(asString(item));
    for (const char* expected :
         {"list_endpoints", "info", "emergency_stop",
          "register_remote_method", "gcode/help", "gcode/script",
          "gcode/restart", "gcode/firmware_restart",
          "gcode/subscribe_output", "objects/list", "objects/query",
          "objects/subscribe"})
        EXPECT_NE(std::find(names.begin(), names.end(), expected),
                  names.end())
            << expected;
}

TEST(WebhooksRegistry, DuplicateEndpointRegistrationThrows) {
    Fixture f;
    EXPECT_THROW(f.wh->registerEndpoint(
                     "list_endpoints", [](WebRequest&) {}),
                 WebRequestError);
}

// -- Mux endpoints ---------------------------------------------------------------

TEST(WebhooksMux, DispatchesByKeyValue) {
    Fixture f;
    int which = -1;
    f.wh->registerMuxEndpoint(
        "mux/test", "which", "a",
        [&](WebRequest& req) {
            which = 1;
            req.send(statusString("A"));
        });
    f.wh->registerMuxEndpoint(
        "mux/test", "which", "b",
        [&](WebRequest& req) {
            which = 2;
            req.send(statusString("B"));
        });

    StatusMap p1;
    p1.items["which"] = statusString("a");
    auto r1 = f.wh->handleRequest(f.client, "mux/test", std::move(p1),
                                  makeId(10));
    ASSERT_TRUE(r1.has_value());
    EXPECT_EQ(which, 1);
    // The callback sent a bare string -> result is that string.
    EXPECT_EQ(asString(r1->items.at("result")), "A");

    StatusMap p2;
    p2.items["which"] = statusString("b");
    auto r2 = f.wh->handleRequest(f.client, "mux/test", std::move(p2),
                                  makeId(11));
    ASSERT_TRUE(r2.has_value());
    EXPECT_EQ(which, 2);
    EXPECT_EQ(asString(r2->items.at("result")), "B");
}

TEST(WebhooksMux, InvalidAndMissingKeyProduceErrors) {
    Fixture f;
    f.wh->registerMuxEndpoint(
        "mux/req", "which", "a",
        [](WebRequest& req) { req.send(statusString("A")); });

    // Missing required key -> Missing Argument error.
    auto rMissing = f.wh->handleRequest(f.client, "mux/req", {}, makeId(1));
    ASSERT_TRUE(rMissing->items.count("error"));

    // Unregistered value -> "not valid" error.
    StatusMap p;
    p.items["which"] = statusString("zzz");
    auto rBad = f.wh->handleRequest(f.client, "mux/req", std::move(p),
                                    makeId(2));
    ASSERT_TRUE(rBad->items.count("error"));
    const StatusMap* err = asObject(rBad->items.at("error"));
    EXPECT_NE(asString(err->items.at("message")).find("not valid"),
              std::string::npos);
}

TEST(WebhooksMux, NoneValueEndpointAcceptsMissingAndNullKey) {
    Fixture f;
    int which = -1;
    f.wh->registerMuxEndpoint(
        "mux/opt", "key", std::nullopt,
        [&](WebRequest& req) {
            which = 3;
            req.send(statusString("DEFAULT"));
        });

    // Missing key -> None endpoint.
    auto r1 = f.wh->handleRequest(f.client, "mux/opt", {}, makeId(1));
    ASSERT_TRUE(r1.has_value());
    EXPECT_EQ(which, 3);

    // Explicit JSON null -> same None endpoint (upstream params.get(key, None)).
    StatusMap p;
    p.items["key"] = statusNull();
    auto r2 = f.wh->handleRequest(f.client, "mux/opt", std::move(p),
                                  makeId(2));
    ASSERT_TRUE(r2.has_value());
    EXPECT_EQ(which, 3);

    // A non-None registered value alongside: string key still dispatches.
    f.wh->registerMuxEndpoint(
        "mux/opt", "key", "special",
        [&](WebRequest& req) {
            which = 4;
            req.send(statusString("SPECIAL"));
        });
    StatusMap p2;
    p2.items["key"] = statusString("special");
    auto r3 = f.wh->handleRequest(f.client, "mux/opt", std::move(p2),
                                  makeId(3));
    ASSERT_TRUE(r3.has_value());
    EXPECT_EQ(which, 4);
}

TEST(WebhooksMux, ConflictingKeyOrDuplicateValueRejected) {
    Fixture f;
    f.wh->registerMuxEndpoint(
        "mux/c", "k1", "a", [](WebRequest&) {});
    EXPECT_THROW(f.wh->registerMuxEndpoint(
                     "mux/c", "k2", "b", [](WebRequest&) {}),
                 ConfigError);
    EXPECT_THROW(f.wh->registerMuxEndpoint(
                     "mux/c", "k1", "a", [](WebRequest&) {}),
                 ConfigError);
}

// -- info / emergency_stop ---------------------------------------------------------

TEST(WebhooksInfo, ReturnsStateAndStartArgs) {
    Fixture f;
    auto resp = f.wh->handleRequest(f.client, "info", {}, makeId(5));
    ASSERT_TRUE(resp.has_value());
    const StatusMap* result = asObject(resp->items.at("result"));
    ASSERT_NE(result, nullptr);
    EXPECT_EQ(asString(result->items.at("state")), "startup");
    EXPECT_FALSE(asString(result->items.at("state_message")).empty());
    EXPECT_TRUE(result->items.count("hostname"));
    EXPECT_TRUE(result->items.count("process_id"));
    EXPECT_EQ(asString(result->items.at("config_file")),
              "/tmp/tether_webhooks_test.cfg");
}

TEST(WebhooksInfo, ClientInfoUpdatesConnection) {
    Fixture f;
    StatusMap params;
    StatusMap ci;
    ci.items["client"] = statusString("moonraker");
    params.items["client_info"] = statusObject(std::move(ci));
    auto resp = f.wh->handleRequest(f.client, "info", std::move(params),
                                    makeId(6));
    ASSERT_TRUE(resp.has_value());
    EXPECT_TRUE(f.client->hasInfo_);
    EXPECT_EQ(asString(f.client->info_.items.at("client")), "moonraker");
}

TEST(WebhooksEmergencyStop, ShutsDownPrinter) {
    Fixture f;
    int shutdownCalls = 0;
    f.printer->registerEventHandler(
        "klippy:shutdown",
        [&](const EventArgs&) {
            ++shutdownCalls;
            return statusNull();
        });
    auto resp = f.wh->handleRequest(f.client, "emergency_stop", {},
                                    makeId(7));
    ASSERT_TRUE(resp.has_value());
    EXPECT_TRUE(f.printer->isShutdown());
    EXPECT_EQ(shutdownCalls, 1);
    EXPECT_EQ(f.printer->stateMessage().second, "shutdown");
}

// -- Remote methods -----------------------------------------------------------------

TEST(WebhooksRemoteMethod, RegistrationAndDispatch) {
    Fixture f;
    StatusMap params;
    params.items["remote_method"] = statusString("printer.foo");
    StatusMap templ;
    templ.items["tag"] = statusString("tpl");
    templ.items["seq"] = statusInt(9);
    params.items["response_template"] = statusObject(std::move(templ));
    auto reg = f.wh->handleRequest(f.client, "register_remote_method",
                                   std::move(params), makeId(20));
    ASSERT_TRUE(reg.has_value());
    EXPECT_EQ(f.wh->remoteMethodCount("printer.foo"), 1u);

    StatusMap kwargs;
    kwargs.items["x"] = statusInt(3);
    EXPECT_NO_THROW(f.wh->callRemoteMethod("printer.foo", std::move(kwargs)));

    ASSERT_EQ(f.client->sent_.size(), 2u);
    const StatusMap& out = f.client->sent_[1];
    EXPECT_EQ(asString(out.items.at("tag")), "tpl");
    EXPECT_EQ(asInt(out.items.at("seq")), 9);
    const StatusMap* p = asObject(out.items.at("params"));
    ASSERT_NE(p, nullptr);
    EXPECT_EQ(asInt(p->items.at("x")), 3);
}

TEST(WebhooksRemoteMethod, UnknownAndClosedClientsError) {
    Fixture f;
    StatusMap kwargs;
    kwargs.items["x"] = statusInt(1);
    EXPECT_THROW(f.wh->callRemoteMethod("no.such", std::move(kwargs)),
                 CommandError);

    StatusMap params;
    params.items["remote_method"] = statusString("m.test");
    params.items["response_template"] = statusObject(StatusMap{});
    f.wh->handleRequest(f.client, "register_remote_method",
                        std::move(params), makeId(1));

    f.client->closed_ = true;
    StatusMap kwargs2;
    kwargs2.items["y"] = statusInt(2);
    EXPECT_THROW(f.wh->callRemoteMethod("m.test", std::move(kwargs2)),
                 CommandError);
    EXPECT_EQ(f.wh->remoteMethodCount("m.test"), 0u);
}

// -- objects/* helpers ---------------------------------------------------------------

TEST(WebhooksObjects, ListReturnsStatusCapableObjects) {
    Fixture f;
    f.fake = std::make_shared<FakeStatusObject>(f.printer.get(), "v1");
    f.printer->addObject("fake_status", f.fake);

    auto resp = f.wh->handleRequest(f.client, "objects/list", {},
                                    makeId(30));
    ASSERT_TRUE(resp.has_value());
    const StatusMap* result = asObject(resp->items.at("result"));
    const StatusList* objects =
        asArray(result->items.at("objects"));
    ASSERT_NE(objects, nullptr);
    bool foundFake = false, foundWebhooks = false;
    for (const auto& item : objects->items)
    {
        const std::string n = asString(item);
        foundFake |= n == "fake_status";
        foundWebhooks |= n == "webhooks";
    }
    EXPECT_TRUE(foundFake);
    EXPECT_TRUE(foundWebhooks);
}

TEST(WebhooksObjects, QueryReturnsRequestedFields) {
    Fixture f;
    f.fake = std::make_shared<FakeStatusObject>(f.printer.get(), "v1");
    f.printer->addObject("fake_status", f.fake);

    // Field-subset query.
    StatusMap objects;
    StatusList fields;
    fields.items.push_back(statusString("tag"));
    objects.items["fake_status"] = statusArray(std::move(fields));
    StatusMap params;
    params.items["objects"] = statusObject(std::move(objects));
    auto resp = f.wh->handleRequest(f.client, "objects/query",
                                    std::move(params), makeId(31));
    ASSERT_TRUE(resp.has_value());
    // Upstream result is the pending-query payload {'eventtime','status'}
    // — response_template is not merged into query responses.
    const StatusMap* result = asObject(resp->items.at("result"));
    ASSERT_NE(result, nullptr);
    EXPECT_TRUE(result->items.count("eventtime"));
    const StatusMap* status = asObject(result->items.at("status"));
    ASSERT_NE(status, nullptr);
    const StatusMap* fakeStatus = asObject(status->items.at("fake_status"));
    ASSERT_NE(fakeStatus, nullptr);
    EXPECT_EQ(asString(fakeStatus->items.at("tag")), "v1");
    // 'count' was not requested -> absent from the filtered result.
    EXPECT_EQ(fakeStatus->items.count("count"), 0u);

    // Null value -> all fields.
    auto resp2 = f.wh->handleRequest(
        f.client, "objects/query",
        Fixture::objectsParam({{"fake_status", statusNull()}}), makeId(32));
    ASSERT_TRUE(resp2.has_value());
    const StatusMap* r2 = asObject(resp2->items.at("result"));
    const StatusMap* s2 = asObject(r2->items.at("status"));
    const StatusMap* fs2 = asObject(s2->items.at("fake_status"));
    ASSERT_NE(fs2, nullptr);
    EXPECT_EQ(asString(fs2->items.at("tag")), "v1");
    EXPECT_EQ(asInt(fs2->items.at("count")), 42);
}

TEST(WebhooksObjects, QueryEmptyFieldListReturnsEmptyObject) {
    Fixture f;
    f.fake = std::make_shared<FakeStatusObject>(f.printer.get(), "v1");
    f.printer->addObject("fake_status", f.fake);

    // Upstream {ri: res.get(ri, None) for ri in []} -> {} — an engaged
    // empty list is NOT "all fields" (that is what null means).
    StatusMap objects;
    objects.items["fake_status"] = statusArray(StatusList{});
    StatusMap params;
    params.items["objects"] = statusObject(std::move(objects));
    auto resp = f.wh->handleRequest(f.client, "objects/query",
                                    std::move(params), makeId(33));
    ASSERT_TRUE(resp.has_value());
    const StatusMap* result = asObject(resp->items.at("result"));
    ASSERT_NE(result, nullptr);
    const StatusMap* status = asObject(result->items.at("status"));
    ASSERT_NE(status, nullptr);
    const StatusMap* fs = asObject(status->items.at("fake_status"));
    ASSERT_NE(fs, nullptr);
    EXPECT_TRUE(fs->items.empty());
}

TEST(WebhooksObjects, SubscribeSendsSnapshotThenDiffs) {
    Fixture f;
    f.fake = std::make_shared<FakeStatusObject>(f.printer.get(), "v1");
    f.printer->addObject("fake_status", f.fake);

    StatusMap templ;
    templ.items["myid"] = statusInt(1234);
    auto params = Fixture::objectsParam({{"fake_status", statusNull()}});
    params.items["response_template"] = statusObject(std::move(templ));
    auto resp = f.wh->handleRequest(f.client, "objects/subscribe",
                                    std::move(params), makeId(40));
    ASSERT_TRUE(resp.has_value());
    // Immediate snapshot delivered through the normal finish() path.
    // Upstream sends the pending-query payload {'eventtime','status'} —
    // response_template applies only to later push notifications.
    ASSERT_EQ(f.client->sent_.size(), 1u);
    const StatusMap* result = asObject(f.client->sent_[0].items.at("result"));
    ASSERT_NE(result, nullptr);
    EXPECT_TRUE(result->items.count("eventtime"));
    EXPECT_EQ(result->items.count("myid"), 0u);
    const StatusMap* status =
        asObject(result->items.at("status"));
    ASSERT_NE(status, nullptr);
    const StatusMap* fs = asObject(status->items.at("fake_status"));
    ASSERT_NE(fs, nullptr);
    EXPECT_EQ(asString(fs->items.at("tag")), "v1");

    // No change -> no further traffic.
    f.reactor.pause(f.reactor.monotonic() + 0.30);
    EXPECT_EQ(f.client->sent_.size(), 1u);

    // Change the status -> diff notification on the next refresh tick.
    f.fake->tag_ = "v2";
    f.reactor.pause(f.reactor.monotonic() + 0.30);
    ASSERT_EQ(f.client->sent_.size(), 2u);
    // Subscription updates are sent unwrapped: response_template fields
    // plus "params" at top level (no id/result envelope, upstream parity).
    const StatusMap& diff = f.client->sent_[1];
    EXPECT_EQ(asInt(diff.items.at("myid")), 1234);
    const StatusMap* dparams = asObject(diff.items.at("params"));
    ASSERT_NE(dparams, nullptr);
    const StatusMap* dstatus = asObject(dparams->items.at("status"));
    ASSERT_NE(dstatus, nullptr);
    const StatusMap* dfs = asObject(dstatus->items.at("fake_status"));
    ASSERT_NE(dfs, nullptr);
    EXPECT_EQ(asString(dfs->items.at("tag")), "v2");
    // Unchanged fields are not resent.
    EXPECT_EQ(dfs->items.count("count"), 0u);
}

TEST(WebhooksObjects, SubscribeAllFieldsSeesAddedAndRemovedFields) {
    Fixture f;
    f.fake = std::make_shared<FakeStatusObject>(f.printer.get(), "v1");
    f.printer->addObject("fake_status", f.fake);

    // null subscription = all fields, kept live (upstream keeps the
    // None entry — it is NOT frozen to the subscribe-time key set).
    auto params = Fixture::objectsParam({{"fake_status", statusNull()}});
    auto resp = f.wh->handleRequest(f.client, "objects/subscribe",
                                    std::move(params), makeId(41));
    ASSERT_TRUE(resp.has_value());
    ASSERT_EQ(f.client->sent_.size(), 1u);

    // A status field appearing after subscribe must be reported.
    f.fake->extra_.items["extra"] = statusInt(7);
    f.reactor.pause(f.reactor.monotonic() + 0.30);
    ASSERT_EQ(f.client->sent_.size(), 2u);
    const StatusMap* p1 = asObject(
        f.client->sent_[1].items.at("params"));
    ASSERT_NE(p1, nullptr);
    const StatusMap* s1 = asObject(p1->items.at("status"));
    ASSERT_NE(s1, nullptr);
    const StatusMap* o1 = asObject(s1->items.at("fake_status"));
    ASSERT_NE(o1, nullptr);
    EXPECT_EQ(asInt(o1->items.at("extra")), 7);
    // Only the new field diffs — tag/count unchanged.
    EXPECT_EQ(o1->items.count("tag"), 0u);
    EXPECT_EQ(o1->items.count("count"), 0u);

    // Removing the field reports it as null (upstream changes[old]=None).
    f.fake->extra_.items.clear();
    f.reactor.pause(f.reactor.monotonic() + 0.30);
    ASSERT_EQ(f.client->sent_.size(), 3u);
    const StatusMap* p2 = asObject(
        f.client->sent_[2].items.at("params"));
    ASSERT_NE(p2, nullptr);
    const StatusMap* s2 = asObject(p2->items.at("status"));
    ASSERT_NE(s2, nullptr);
    const StatusMap* o2 = asObject(s2->items.at("fake_status"));
    ASSERT_NE(o2, nullptr);
    ASSERT_EQ(o2->items.count("extra"), 1u);
    EXPECT_TRUE(std::holds_alternative<std::monostate>(
        o2->items.at("extra").data));
}

TEST(WebhooksObjects, SubscribeEmptyFieldListNeverUpdates) {
    Fixture f;
    f.fake = std::make_shared<FakeStatusObject>(f.printer.get(), "v1");
    f.printer->addObject("fake_status", f.fake);

    // Upstream `if not req_items: continue` — an explicit [] subscribes
    // the object but produces no field updates ever.
    StatusMap objects;
    objects.items["fake_status"] = statusArray(StatusList{});
    StatusMap params;
    params.items["objects"] = statusObject(std::move(objects));
    auto resp = f.wh->handleRequest(f.client, "objects/subscribe",
                                    std::move(params), makeId(42));
    ASSERT_TRUE(resp.has_value());
    ASSERT_EQ(f.client->sent_.size(), 1u);

    f.fake->tag_ = "v2";
    f.reactor.pause(f.reactor.monotonic() + 0.30);
    EXPECT_EQ(f.client->sent_.size(), 1u);
}

// -- gcode/* helpers -----------------------------------------------------------------

TEST(WebhooksGcode, HelpListsRegisteredCommands) {
    Fixture f;
    auto resp = f.wh->handleRequest(f.client, "gcode/help", {}, makeId(50));
    ASSERT_TRUE(resp.has_value());
    const StatusMap* result = asObject(resp->items.at("result"));
    ASSERT_NE(result, nullptr);
    // Upstream gcode_help only contains commands registered with a
    // cmd_<NAME>_help attribute: RESTART, FIRMWARE_RESTART, STATUS, HELP.
    for (const char* cmd : {"RESTART", "FIRMWARE_RESTART", "STATUS",
                            "HELP"})
        EXPECT_TRUE(result->items.count(cmd)) << cmd;
    // M110/M112/M115/ECHO have no upstream help text -> absent.
    EXPECT_EQ(result->items.count("M110"), 0u);
}

TEST(WebhooksGcode, ScriptEndpointRunsGcode) {
    Fixture f;
    StatusMap params;
    params.items["script"] = statusString("ECHO webhook-test");
    auto resp = f.wh->handleRequest(f.client, "gcode/script",
                                    std::move(params), makeId(51));
    ASSERT_TRUE(resp.has_value());
    // Response is an empty object result.
    const StatusMap* result = asObject(resp->items.at("result"));
    ASSERT_NE(result, nullptr);
    EXPECT_TRUE(result->items.empty());
    // Drive the reactor so the spawned script coroutine can finish.
    f.reactor.pause(f.reactor.monotonic() + 0.05);
}

} // namespace
