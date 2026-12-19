// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_master_server.cpp
 * @brief KlippyServerMaster bridge tests (W2 step 1): a master Printer's
 * status objects are mirrored into klippy::KlippyServer so the
 * Moonraker/UDS surface (objects/*, printer/*, module endpoints,
 * g-code dispatch + response forwarding, print_stats-driven state)
 * serves master state.
 */

#include <gtest/gtest.h>

#include "tether/klipper/host/HostInstance.hpp"
#include "tether/klipper/klippy/KlippyServer.hpp"
#include "tether/klipper/klippy/KlippyServerMaster.hpp"

#include "tether/klipper/config/KlipperConfig.hpp"
#include "tether/klipper/config/StandardCommands.hpp"
#include "tether/klipper/device/KlipperDevice.hpp"
#include "tether/klipper/transport/LoopbackTransport.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <string>
#include <vector>

using namespace tether::klipper;
using namespace tether::klipper::host;
using namespace tether::klipper::klippy;

namespace {

// -- Config plumbing (mirrors test_klipper_master_instance.cpp) --------------------

std::string stepperSection(char axis, int pinBase)
{
    return std::string("[stepper_") + axis + "]\n" +
           "step_pin = mcu:PC" + std::to_string(pinBase) + "\n" +
           "dir_pin = mcu:PC" + std::to_string(pinBase + 1) + "\n" +
           "rotation_distance = 40\n" +
           "microsteps = 16\n" +
           "full_steps_per_rotation = 200\n" +
           "endstop_pin = mcu:PC" + std::to_string(pinBase + 8) + "\n" +
           "position_min = 0\n" +
           "position_max = 200\n" +
           "position_endstop = 0\n" +
           "homing_positive_dir = false\n";
}

/// Cartesian kinematics + the light modules the bridge tests exercise:
/// print_stats (state sync), pause_resume (print-control + module
/// endpoints), respond (g-code/script output), bed_mesh (dump_mesh
/// endpoint override).
std::string bridgeConfigText()
{
    const std::string toolheadParams =
        "kinematics = cartesian\n"
        "max_velocity = 100\n"
        "max_accel = 1000\n"
        "max_z_velocity = 10\n"
        "max_z_accel = 100\n"
        "square_corner_velocity = 5\n";
    return std::string("[printer]\nkinematics = cartesian\n\n[mcu]\n") +
           "serial = /tmp/klipper_host_server_test\n\n[printer]\n" +
           toolheadParams + "\n" +
           stepperSection('x', 0) + stepperSection('y', 2) +
           stepperSection('z', 4) +
           "\n[print_stats]\n\n[pause_resume]\n\n[display_status]\n\n"
           "[respond]\n\n"
           "[bed_mesh]\n"
           "mesh_min = 10,10\n"
           "mesh_max = 190,190\n"
           "probe_count = 3,3\n";
}

class TempConfigFile {
public:
    explicit TempConfigFile(const std::string& text)
    {
        dir_ = std::filesystem::temp_directory_path() /
               ("tether_hostserver_" + std::to_string(::getpid()) + "_" +
                std::to_string(nextId_++));
        std::filesystem::create_directories(dir_);
        path_ = dir_ / "printer.cfg";
        std::ofstream out(path_);
        out << text;
    }
    ~TempConfigFile() { std::filesystem::remove_all(dir_); }
    std::string path() const { return path_.string(); }

private:
    static int nextId_;
    std::filesystem::path dir_;
    std::filesystem::path path_;
};
int TempConfigFile::nextId_ = 0;

// -- HostInstance + loopback device plumbing --------------------------------------

struct BridgeEnv {
    std::shared_ptr<transport::LoopbackTransport> hostT;
    std::shared_ptr<transport::LoopbackTransport> devT;
    std::unique_ptr<device::KlipperDevice> dev;
    std::unique_ptr<HostInstance> inst;
    std::string runResult;
};

/**
 * Connect a HostInstance to klippy:ready over a loopback transport,
 * invoke onReady() inside the ready event (reactor thread), then run
 * until exit.  onReady may schedule reactor work before requesting
 * exit; a 20 s watchdog guarantees termination.
 */
BridgeEnv runToReady(const std::string& configText,
                     const std::function<void(HostInstance&)>& onReady)
{
    TempConfigFile cfg(configText);

    auto h2d = std::make_shared<transport::LoopbackTransport::SharedBuffer>();
    auto d2h = std::make_shared<transport::LoopbackTransport::SharedBuffer>();
    BridgeEnv env;
    env.hostT = std::make_shared<transport::LoopbackTransport>();
    env.devT = std::make_shared<transport::LoopbackTransport>();
    env.hostT->wire(h2d, d2h);
    env.devT->wire(d2h, h2d);

    config::KlipperConfig kcfg;
    config::withStandardCommands(kcfg, 180000000);
    kcfg.addResponse("shutdown static_string_id=%s clock=%u")
        .addResponse("is_shutdown static_string_id=%s clock=%u")
        .addResponse("starting");
    auto dict = kcfg.build();
    device::KlipperDeviceConfig dcfg;
    dcfg.clockFreqHz = 180000000;
    env.dev = std::make_unique<device::KlipperDevice>(env.devT, dict, dcfg);
    env.dev->start();

    HostInstance::Options opts;
    opts.startArgs.configFile = cfg.path();
    auto hostT = env.hostT;
    opts.mcuTransportFactory =
        [hostT](const std::string&, const std::string&)
        -> std::shared_ptr<transport::IByteStreamTransport> {
        return hostT;
    };
    env.inst = std::make_unique<HostInstance>(std::move(opts));

    env.inst->printer().registerEventHandler(
        "klippy:ready",
        [&](const EventArgs&) {
            onReady(*env.inst);
            return statusNull();
        });
    auto* dev = env.dev.get();
    auto* inst = env.inst.get();
    inst->reactor().registerTimer(
        [dev](double et) {
            dev->pump();
            return et + 0.001;
        },
        inst->reactor().monotonic());
    inst->reactor().registerTimer(
        [inst](double) {
            inst->printer().requestExit(exit_reason::kErrorExit);
            return Reactor::NEVER;
        },
        inst->reactor().monotonic() + 20.0);

    env.runResult = env.inst->run();
    return env;
}

// -- JsonValue param helpers --------------------------------------------------------

JsonValue jparams(std::map<std::string, JsonValue> m)
{
    return JsonValue(std::move(m));
}

const JsonValue* findPath(const JsonValue& v, std::string_view key)
{
    return v.isObject() ? v.find(key) : nullptr;
}

bool listContains(const JsonValue& arr, const std::string& s)
{
    if (!arr.isArray())
        return false;
    for (const auto& item : arr.asArray())
        if (item.isString() && item.asString() == s)
            return true;
    return false;
}

// ============================================================================
// Object mirroring + query surface (synchronous, post-run)
// ============================================================================

TEST(KlippyServerMasterBridge, ObjectsMirroredAndQueryable) {
    BridgeEnv env = runToReady(bridgeConfigText(),
        [](HostInstance& inst) {
            inst.printer().requestExit(exit_reason::kExit);
        });
    ASSERT_EQ(env.runResult, exit_reason::kExit);
    ASSERT_TRUE(env.inst != nullptr);

    KlippyServer server;
    KlippyServerMaster bridge(server, env.inst->printer());

    // objects/list mirrors the master get_status set in registration
    // order.  display_status is section-driven upstream; the config
    // above carries an explicit [display_status] section.
    // virtual_sdcard stays section-driven.
    const auto objs = server.listObjects();
    for (const char* expected :
         {"toolhead", "gcode_move", "webhooks", "print_stats",
          "pause_resume", "bed_mesh", "configfile", "mcu",
          "display_status"})
        EXPECT_NE(std::find(objs.begin(), objs.end(), expected), objs.end())
            << expected;
    EXPECT_EQ(std::find(objs.begin(), objs.end(), "virtual_sdcard"),
              objs.end());

    // printer/objects/list endpoint serves the same set.
    JsonValue listResp =
        server.callEndpoint("printer/objects/list", JsonValue());
    const JsonValue* objArr = findPath(listResp, "objects");
    ASSERT_NE(objArr, nullptr);
    EXPECT_TRUE(listContains(*objArr, "toolhead"));
    EXPECT_TRUE(listContains(*objArr, "print_stats"));

    // objects/query returns live master status fields.
    std::map<std::string, JsonValue> qobjs;
    qobjs["toolhead"] = JsonValue();
    qobjs["gcode_move"] = JsonValue();
    qobjs["nonexistent_obj"] = JsonValue();
    JsonValue queryResp = server.callEndpoint(
        "printer/objects/query",
        jparams({{"objects", JsonValue(std::move(qobjs))}}));
    const JsonValue* status = findPath(queryResp, "status");
    ASSERT_NE(status, nullptr);
    const auto& statusObj = status->asObject();

    const JsonValue* toolhead = statusObj.count("toolhead")
        ? &statusObj.at("toolhead") : nullptr;
    ASSERT_NE(toolhead, nullptr);
    const JsonValue* pos = findPath(*toolhead, "position");
    ASSERT_NE(pos, nullptr);
    EXPECT_TRUE(pos->isArray());
    EXPECT_EQ(pos->asArray().size(), 4u);
    EXPECT_NE(findPath(*toolhead, "max_velocity"), nullptr);
    EXPECT_NE(findPath(*toolhead, "estimated_print_time"), nullptr);

    EXPECT_NE(statusObj.count("gcode_move"), 0u);
    // Upstream objects/query: unknown object -> {} entry.
    EXPECT_TRUE(statusObj.count("nonexistent_obj") != 0u);
    EXPECT_TRUE(statusObj.at("nonexistent_obj").asObject().empty());

    // Field subset selection.
    std::map<std::string, JsonValue> fobjs;
    fobjs["toolhead"] = JsonValue(std::vector<JsonValue>{
        JsonValue("max_velocity")});
    JsonValue subResp = server.callEndpoint(
        "printer/objects/query",
        jparams({{"objects", JsonValue(std::move(fobjs))}}));
    const JsonValue* subStatus = findPath(subResp, "status");
    ASSERT_NE(subStatus, nullptr);
    const JsonValue* th = findPath(subStatus->asObject().at("toolhead"),
                                   "max_velocity");
    // findPath expects object; toolhead entry is an object map.
    ASSERT_NE(th, nullptr);
    EXPECT_DOUBLE_EQ(th->asDouble(), 100.0);
}

TEST(KlippyServerMasterBridge, ModuleEndpointsTrackObjectPresence) {
    BridgeEnv env = runToReady(bridgeConfigText(),
        [](HostInstance& inst) {
            inst.printer().requestExit(exit_reason::kExit);
        });
    ASSERT_EQ(env.runResult, exit_reason::kExit);

    KlippyServer server;
    KlippyServerMaster bridge(server, env.inst->printer());

    const auto endpoints = server.listEndpoints();
    // bed_mesh loaded -> dump_mesh endpoint present and overridden to
    // serve master state.
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(),
                        "bed_mesh/dump_mesh"),
              endpoints.end());
    // pause_resume loaded -> native endpoints present (their handlers
    // route through the bridge's gcode dispatch).
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(),
                        "pause_resume/pause"),
              endpoints.end());
    // query_endstops is a master support module auto-loaded by every
    // rail with an endstop -> both endpoint spellings present, and the
    // printer/-prefixed one is the bridge's result-wrapped override.
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(),
                        "query_endstops/status"),
              endpoints.end());
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(),
                        "printer/query_endstops/status"),
              endpoints.end());
    JsonValue qeResp = server.callEndpoint(
        "printer/query_endstops/status",
        JsonValue(std::map<std::string, JsonValue>{}));
    const JsonValue* qeResult = findPath(qeResp, "result");
    ASSERT_NE(qeResult, nullptr);
    // Steppers have endstop_pin -> last_query may be empty until an
    // M119 runs, but the payload must be the flat {name: state} map.
    for (const auto& [k, v] : qeResult->asObject()) {
        EXPECT_TRUE(v.isString()) << k;
        EXPECT_TRUE(v.asString() == "open" ||
                    v.asString() == "TRIGGERED") << k;
    }
}

TEST(KlippyServerMasterBridge, PrinterStateSyncsFromPrintStats) {
    BridgeEnv env = runToReady(bridgeConfigText(),
        [](HostInstance& inst) {
            inst.printer().requestExit(exit_reason::kExit);
        });
    ASSERT_EQ(env.runResult, exit_reason::kExit);

    KlippyServer server;
    // Before bridging the server sits at Startup.
    EXPECT_EQ(server.state(), PrinterState::Startup);
    {
        KlippyServerMaster bridge(server, env.inst->printer());
        bridge.syncState();
    }
    // print_stats state "standby" + printer ready -> Ready.
    EXPECT_EQ(server.state(), PrinterState::Ready);
    EXPECT_EQ(server.stateMessage(), "Printer is ready");
}

// ============================================================================
// In-run async behavior: g-code dispatch, print control, module endpoints
// ============================================================================

TEST(KlippyServerMasterBridge, GcodeScriptAndPrintControlDispatch) {
    std::vector<std::string> responses;
    JsonValue dumpResp;
    bool dumpCaptured = false;
    std::string pauseState;

    BridgeEnv env = runToReady(bridgeConfigText(),
        [&](HostInstance& inst) {
            // Heap-allocated so the check timer (0.5 s later, still
            // inside run()) keeps them alive.
            auto srv = std::make_shared<KlippyServer>();
            auto brg = std::make_shared<KlippyServerMaster>(
                *srv, inst.printer());
            srv->addGcodeResponseCallback(
                [&responses](const std::string& msg) {
                    responses.push_back(msg);
                });

            // gcode/script -> RESPOND through master GcodeDispatch.
            srv->callEndpoint(
                "printer/gcode/script",
                jparams({{"script",
                          JsonValue("RESPOND MSG=bridge-ok")}}));
            // printer/print/pause -> PAUSE through pause_resume.
            srv->callEndpoint("printer/print/pause",
                              JsonValue(std::map<std::string, JsonValue>{}));
            // bed_mesh/dump_mesh -> master BedMesh dump payload (sync).
            dumpResp = srv->callEndpoint(
                "bed_mesh/dump_mesh",
                JsonValue(std::map<std::string, JsonValue>{}));
            dumpCaptured = true;
            // Keep srv/brg alive until the check timer runs.
            inst.printer().reactor().registerTimer(
                [&inst, srv, brg, &responses,
                 &pauseState](double) {
                    // pause_resume is_paused through objects/query.
                    std::map<std::string, JsonValue> qobjs;
                    qobjs["pause_resume"] = JsonValue();
                    JsonValue qr = srv->callEndpoint(
                        "printer/objects/query",
                        jparams({{"objects",
                                  JsonValue(std::move(qobjs))}}));
                    const JsonValue* st = findPath(qr, "status");
                    if (st) {
                        const auto& stObj = st->asObject();
                        auto prIt = stObj.find("pause_resume");
                        if (prIt != stObj.end()) {
                            const JsonValue* ip =
                                findPath(prIt->second, "is_paused");
                            if (ip && ip->isBool())
                                pauseState = ip->asBool()
                                                 ? "paused"
                                                 : "not-paused";
                        }
                    }
                    // Bridge state timer (0.25 s) has fired: server
                    // state mirrors master.
                    EXPECT_EQ(srv->state(), PrinterState::Ready);
                    inst.printer().requestExit(exit_reason::kExit);
                    return Reactor::NEVER;
                },
                inst.printer().reactor().monotonic() + 0.5);
        });

    ASSERT_EQ(env.runResult, exit_reason::kExit);

    // RESPOND output forwarded through emitGcodeResponse.
    bool sawRespond = false;
    bool sawPaused = false;
    for (const auto& r : responses) {
        if (r.find("bridge-ok") != std::string::npos)
            sawRespond = true;
        if (r.find("action:paused") != std::string::npos)
            sawPaused = true;
    }
    EXPECT_TRUE(sawRespond);
    if (!sawRespond) {
        for (const auto& r : responses)
            ADD_FAILURE() << "  gcode response: " << r;
    }
    EXPECT_TRUE(sawPaused);

    // PAUSE ran the real pause_resume state machine.
    EXPECT_EQ(pauseState, "paused");

    // bed_mesh/dump_mesh returned the master dump payload synchronously.
    ASSERT_TRUE(dumpCaptured);
    const JsonValue* result = findPath(dumpResp, "result");
    // dumpMeshResponse returns the raw payload (no result wrapper on
    // the native endpoint — matching upstream webhooks reply shape).
    const JsonValue* payload = result ? result : &dumpResp;
    EXPECT_TRUE(findPath(*payload, "current_mesh") != nullptr ||
                findPath(*payload, "calibration") != nullptr)
        << "dump_resp keys missing";
}

} // namespace
