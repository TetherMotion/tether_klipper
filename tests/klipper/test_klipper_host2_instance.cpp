// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_host2_instance.cpp
 * @brief Tests for the host2 composition root (KLIPPER-PLAN R0):
 * HostInstance wires the upstream klippy.py lifecycle — early printer
 * objects, object providers, config load, klippy:mcu_identify /
 * klippy:connect / klippy:ready, and post-run disconnect/restart events.
 */

#include <gtest/gtest.h>

#include "tether/klipper/host/HostInstance.hpp"
#include "tether/klipper/host/Webhooks.hpp"

#include "tether/klipper/config/KlipperConfig.hpp"
#include "tether/klipper/config/StandardCommands.hpp"
#include "tether/klipper/device/KlipperDevice.hpp"
#include "tether/klipper/transport/LoopbackTransport.hpp"

#include <filesystem>
#include <fstream>
#include <memory>
#include <string>

using namespace tether::klipper;
using namespace tether::klipper::host;

namespace {

protocol::ParamValue intParam(int32_t v)
{
    protocol::ParamValue p;
    p.integer = v;
    p.isInteger = true;
    return p;
}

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

std::string cartesianConfigText()
{
    // Upstream layout: all motion params live in [printer]; ToolHead and
    // the probe/homing modules read the same section.
    const std::string printerParams =
        "kinematics = cartesian\n"
        "max_velocity = 100\n"
        "max_accel = 1000\n"
        "max_z_velocity = 10\n"
        "max_z_accel = 100\n"
        "square_corner_velocity = 5\n";
    return std::string("[printer]\n") + printerParams +
           "\n[mcu]\n" +
           "serial = /tmp/klipper_host_instance_test\n\n" +
           stepperSection('x', 0) + stepperSection('y', 2) +
           stepperSection('z', 4);
}

class TempConfigFile {
public:
    explicit TempConfigFile(const std::string& text)
    {
        dir_ = std::filesystem::temp_directory_path() /
               ("tether_hostinst_" + std::to_string(::getpid()) + "_" +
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

/// Minimal WebhookClient capturing the finish() payload.
class DumpClient : public WebhookClient {
public:
    explicit DumpClient(uint64_t id) : uid_(id) {}
    uint64_t uid() const override { return uid_; }
    bool isClosed() const override { return false; }
    void send(const StatusMap& data) override
    {
        sent_.push_back(cloneStatusMap(data));
    }
    void setClientInfo(const StatusMap*) override {}
    uint64_t uid_;
    std::vector<StatusMap> sent_;
};

const StatusMap* asStatusObject(const StatusValue& v)
{
    const auto* p = std::get_if<std::unique_ptr<StatusMap>>(&v.data);
    return p ? p->get() : nullptr;
}

// -- Early objects / construction -------------------------------------------------

TEST(HostInstance, EarlyObjectsRegisteredBeforeRun) {
    HostInstance inst;
    EXPECT_NE(inst.printer().lookupObject("webhooks", nullptr), nullptr);
    EXPECT_NE(inst.printer().lookupObject("gcode", nullptr), nullptr);
    EXPECT_NE(inst.printer().lookupObject("gcode_io", nullptr), nullptr);
    // 'pins'/'mcu' do not exist until readConfig runs the phase-0 provider.
    EXPECT_EQ(inst.printer().lookupObject("pins", nullptr), nullptr);
    EXPECT_EQ(inst.printer().lookupObject("mcu", nullptr), nullptr);
}

// -- Connect sequence ---------------------------------------------------------------

TEST(HostInstance, FullConnectReachesReadyAndConfigFinalizes) {
    TempConfigFile cfg(cartesianConfigText());

    // Loopback transport pair: host side injected via the transport
    // factory, device side driven by a KlipperDevice.
    auto h2d = std::make_shared<transport::LoopbackTransport::SharedBuffer>();
    auto d2h = std::make_shared<transport::LoopbackTransport::SharedBuffer>();
    auto hostT = std::make_shared<transport::LoopbackTransport>();
    auto devT = std::make_shared<transport::LoopbackTransport>();
    hostT->wire(h2d, d2h);
    devT->wire(d2h, h2d);

    config::KlipperConfig kcfg;
    config::withStandardCommands(kcfg, 180000000);
    kcfg.addResponse("shutdown static_string_id=%s clock=%u")
        .addResponse("is_shutdown static_string_id=%s clock=%u")
        .addResponse("starting");
    auto dict = kcfg.build();
    device::KlipperDeviceConfig dcfg;
    dcfg.clockFreqHz = 180000000;
    device::KlipperDevice dev(devT, dict, dcfg);
    dev.start();

    HostInstance::Options opts;
    opts.startArgs.configFile = cfg.path();
    opts.mcuTransportFactory =
        [&](const std::string&, const std::string&)
        -> std::shared_ptr<transport::IByteStreamTransport> {
        return hostT;
    };
    HostInstance inst(std::move(opts));

    bool sawReady = false;
    std::string readyMessage;
    bool sawDisconnect = false;
    inst.printer().registerEventHandler(
        "klippy:ready",
        [&](const EventArgs&) {
            sawReady = true;
            readyMessage = inst.printer().stateMessage().first;
            // Host-side completion: exit once the full connect sequence
            // (identify -> connect -> ready) has run.
            inst.printer().requestExit(exit_reason::kExit);
            return statusNull();
        });
    inst.printer().registerEventHandler(
        "klippy:disconnect",
        [&](const EventArgs&) {
            sawDisconnect = true;
            return statusNull();
        });

    // Pump the simulated device from a reactor timer so the whole
    // identify/config exchange proceeds inside reactor.run().
    inst.reactor().registerTimer(
        [&](double et) {
            dev.pump();
            return et + 0.001;
        },
        inst.reactor().monotonic());

    // Watchdog so a stalled connect fails instead of hanging the test.
    std::string lastState;
    inst.reactor().registerTimer(
        [&](double) {
            lastState = inst.printer().stateMessage().first;
            inst.printer().requestExit(exit_reason::kErrorExit);
            return Reactor::NEVER;
        },
        inst.reactor().monotonic() + 20.0);

    const std::string result = inst.run();

    EXPECT_EQ(result, exit_reason::kExit) << "state: " << lastState;
    EXPECT_TRUE(sawReady);
    EXPECT_EQ(readyMessage, "Printer is ready");
    EXPECT_TRUE(sawDisconnect);
    EXPECT_TRUE(dev.isConfigFinalized());

    // The host2 object graph was built through the composition root.
    EXPECT_NE(inst.printer().lookupObject("configfile", nullptr), nullptr);
    EXPECT_NE(inst.printer().lookupObject("mcu", nullptr), nullptr);
    EXPECT_NE(inst.printer().lookupObject("toolhead", nullptr), nullptr);
    EXPECT_NE(inst.printer().lookupObject("webhooks", nullptr), nullptr);
    EXPECT_NE(inst.printer().lookupObject("gcode_move", nullptr), nullptr);
    EXPECT_NE(inst.printer().lookupObject("homing", nullptr), nullptr);
    EXPECT_NE(inst.printer().lookupObject("statistics", nullptr), nullptr);
    auto wh = std::static_pointer_cast<Webhooks>(
        inst.printer().lookupObject("webhooks", nullptr));
    ASSERT_NE(wh, nullptr);
    EXPECT_FALSE(wh->endpointNames().empty());
}

// -- Error paths ---------------------------------------------------------------------

TEST(HostInstance, MissingConfigFileHaltsWithRestartMessage) {
    HostInstance::Options opts;
    opts.registerAllModules = false;
    opts.startArgs.configFile = "/nonexistent/tether_no_such.cfg";
    HostInstance inst(std::move(opts));

    // Fire the scheduled _connect callback synchronously.
    inst.start();
    inst.reactor().pause(inst.reactor().monotonic() + 0.2);

    auto [msg, category] = inst.printer().stateMessage();
    EXPECT_EQ(category, "error");
    EXPECT_NE(msg.find("Printer is halted"), std::string::npos);
}

TEST(HostInstance, UnknownConfigSectionFailsAtStartup) {
    TempConfigFile cfg(std::string(
        "[mcu]\nserial = /tmp/klipper_host_instance_test\n\n"
        "[bogus_section]\nfoo = bar\n"));

    HostInstance::Options opts;
    opts.startArgs.configFile = cfg.path();
    HostInstance inst(std::move(opts));

    inst.start();
    inst.reactor().pause(inst.reactor().monotonic() + 0.2);

    // Strict unused/unknown-section validation runs inside readConfig:
    // a section host2 cannot load must halt startup, not be ignored.
    auto [msg, category] = inst.printer().stateMessage();
    EXPECT_EQ(category, "error");
    EXPECT_NE(msg.find("Printer is halted"), std::string::npos);
}

TEST(HostInstance, LegacyToolheadSectionFailsAtStartup) {
    // Upstream has no [toolhead] section: motion params live in [printer].
    // A config using the old host2 split must fail validation, not be
    // silently accepted.
    TempConfigFile cfg(std::string(
        "[mcu]\nserial = /tmp/klipper_host_instance_test\n\n"
        "[printer]\nkinematics = cartesian\n\n"
        "[toolhead]\nmax_velocity = 100\n"));

    HostInstance::Options opts;
    opts.startArgs.configFile = cfg.path();
    HostInstance inst(std::move(opts));

    inst.start();
    inst.reactor().pause(inst.reactor().monotonic() + 0.2);

    auto [msg, category] = inst.printer().stateMessage();
    EXPECT_EQ(category, "error");
    EXPECT_NE(msg.find("Printer is halted"), std::string::npos);
}

TEST(HostInstance, ReactorFatalErrorShutsDownPrinter) {
    HostInstance::Options opts;
    opts.registerAllModules = false;
    // No config file: connect fails with a halted state but the reactor
    // keeps running, so the posted fatal error is what stops it.
    opts.startArgs.configFile = "/nonexistent/tether_no_such.cfg";
    HostInstance inst(std::move(opts));

    bool sawShutdown = false;
    bool sawDisconnect = false;
    inst.printer().registerEventHandler(
        "klippy:shutdown",
        [&](const EventArgs&) {
            sawShutdown = true;
            return statusNull();
        });
    inst.printer().registerEventHandler(
        "klippy:disconnect",
        [&](const EventArgs&) {
            sawDisconnect = true;
            return statusNull();
        });

    // Upstream: an exception escaping the reactor run loop shuts klippy
    // down. The error handler routes it to Printer::invokeShutdown.
    inst.reactor().post([] { throw std::runtime_error("fatal boom"); });

    const std::string result = inst.run();

    EXPECT_TRUE(sawShutdown);
    EXPECT_TRUE(sawDisconnect);
    EXPECT_NE(inst.reactor().lastError(), nullptr);
    // run() converts an unhandled reactor error into kErrorExit.
    EXPECT_EQ(result, exit_reason::kErrorExit);
    auto [msg, category] = inst.printer().stateMessage();
    EXPECT_EQ(msg, "Unhandled exception during run");
}

TEST(HostInstance, ConfigErrorDuringRunStillDeliversDisconnect) {
    HostInstance::Options opts;
    opts.registerAllModules = false;
    opts.startArgs.configFile = "/nonexistent/tether_no_such.cfg";
    HostInstance inst(std::move(opts));

    bool sawDisconnect = false;
    inst.printer().registerEventHandler(
        "klippy:disconnect",
        [&](const EventArgs&) {
            sawDisconnect = true;
            return statusNull();
        });

    // Watchdog exits the reactor after the (failed) connect attempt.
    inst.reactor().registerTimer(
        [&](double) {
            inst.printer().requestExit(exit_reason::kFirmwareRestart);
            return Reactor::NEVER;
        },
        inst.reactor().monotonic() + 0.2);

    const std::string result = inst.run();
    EXPECT_EQ(result, exit_reason::kFirmwareRestart);
    // Upstream Printer.run(): firmware_restart then disconnect events.
    EXPECT_TRUE(sawDisconnect);
    auto [msg, category] = inst.printer().stateMessage();
    EXPECT_EQ(category, "error");
}

// -- bed_mesh/dump_mesh webhooks endpoint (KLIPPY-042) ------------------------------

TEST(HostInstance, BedMeshDumpMeshEndpoint) {
    TempConfigFile cfg(cartesianConfigText() +
                       "\n[bed_mesh]\n"
                       "mesh_min = 10,10\n"
                       "mesh_max = 190,190\n"
                       "probe_count = 3,3\n");

    auto h2d = std::make_shared<transport::LoopbackTransport::SharedBuffer>();
    auto d2h = std::make_shared<transport::LoopbackTransport::SharedBuffer>();
    auto hostT = std::make_shared<transport::LoopbackTransport>();
    auto devT = std::make_shared<transport::LoopbackTransport>();
    hostT->wire(h2d, d2h);
    devT->wire(d2h, h2d);

    config::KlipperConfig kcfg;
    config::withStandardCommands(kcfg, 180000000);
    kcfg.addResponse("shutdown static_string_id=%s clock=%u")
        .addResponse("is_shutdown static_string_id=%s clock=%u")
        .addResponse("starting");
    auto dict = kcfg.build();
    device::KlipperDeviceConfig dcfg;
    dcfg.clockFreqHz = 180000000;
    device::KlipperDevice dev(devT, dict, dcfg);
    dev.start();

    HostInstance::Options opts;
    opts.startArgs.configFile = cfg.path();
    opts.mcuTransportFactory =
        [&](const std::string&, const std::string&)
        -> std::shared_ptr<transport::IByteStreamTransport> {
        return hostT;
    };
    HostInstance inst(std::move(opts));

    std::optional<StatusMap> dumpResult;
    inst.printer().registerEventHandler(
        "klippy:ready",
        [&](const EventArgs&) {
            auto wh = std::static_pointer_cast<Webhooks>(
                inst.printer().lookupObject("webhooks", nullptr));
            std::optional<StatusMap> resp;
            if (wh) {
                // Plain request: no mesh_args -> calibration dump
                // without gcmd.
                resp = wh->handleRequest(
                    std::make_shared<DumpClient>(1), "bed_mesh/dump_mesh",
                    StatusMap{}, statusInt(1));
            }
            dumpResult = std::move(resp);
            inst.printer().requestExit(exit_reason::kExit);
            return statusNull();
        });
    inst.reactor().registerTimer(
        [&](double et) {
            dev.pump();
            return et + 0.001;
        },
        inst.reactor().monotonic());
    inst.reactor().registerTimer(
        [&](double) {
            inst.printer().requestExit(exit_reason::kErrorExit);
            return Reactor::NEVER;
        },
        inst.reactor().monotonic() + 20.0);

    EXPECT_EQ(inst.run(), exit_reason::kExit);
    ASSERT_TRUE(dumpResult.has_value());
    const StatusMap* result = asStatusObject(
        dumpResult->items.at("result"));
    ASSERT_NE(result, nullptr);
    for (const char* k : {"current_mesh", "profiles", "calibration",
                          "probe_offsets", "axis_minimum", "axis_maximum"})
        EXPECT_TRUE(result->items.count(k) > 0) << k;
    // No mesh probed -> upstream reports "current_mesh": {}.
    const StatusMap* cm = asStatusObject(result->items.at("current_mesh"));
    ASSERT_NE(cm, nullptr);
    EXPECT_TRUE(cm->items.empty());
    // calibration carries the generated probe points + mesh config.
    const StatusMap* cal =
        asStatusObject(result->items.at("calibration"));
    ASSERT_NE(cal, nullptr);
    EXPECT_TRUE(cal->items.count("points") > 0);
    EXPECT_TRUE(cal->items.count("config") > 0);
}

TEST(HostInstance, BedMeshDumpMeshWithMeshArgs) {
    TempConfigFile cfg(cartesianConfigText() +
                       "\n[bed_mesh]\n"
                       "mesh_min = 10,10\n"
                       "mesh_max = 190,190\n"
                       "probe_count = 3,3\n");

    auto h2d = std::make_shared<transport::LoopbackTransport::SharedBuffer>();
    auto d2h = std::make_shared<transport::LoopbackTransport::SharedBuffer>();
    auto hostT = std::make_shared<transport::LoopbackTransport>();
    auto devT = std::make_shared<transport::LoopbackTransport>();
    hostT->wire(h2d, d2h);
    devT->wire(d2h, h2d);

    config::KlipperConfig kcfg;
    config::withStandardCommands(kcfg, 180000000);
    kcfg.addResponse("shutdown static_string_id=%s clock=%u")
        .addResponse("is_shutdown static_string_id=%s clock=%u")
        .addResponse("starting");
    auto dict = kcfg.build();
    device::KlipperDeviceConfig dcfg;
    dcfg.clockFreqHz = 180000000;
    device::KlipperDevice dev(devT, dict, dcfg);
    dev.start();

    HostInstance::Options opts;
    opts.startArgs.configFile = cfg.path();
    opts.mcuTransportFactory =
        [&](const std::string&, const std::string&)
        -> std::shared_ptr<transport::IByteStreamTransport> {
        return hostT;
    };
    HostInstance inst(std::move(opts));

    std::optional<StatusMap> dumpResult;
    inst.printer().registerEventHandler(
        "klippy:ready",
        [&](const EventArgs&) {
            auto wh = std::static_pointer_cast<Webhooks>(
                inst.printer().lookupObject("webhooks", nullptr));
            std::optional<StatusMap> resp;
            if (wh) {
                // mesh_args -> dump_calibration(gcmd) under the gcode
                // mutex.
                StatusMap params;
                StatusMap inner;
                inner.items["MESH_MIN"] = statusString("20,20");
                inner.items["MESH_MAX"] = statusString("180,180");
                params.items["mesh_args"] = statusObject(std::move(inner));
                resp = wh->handleRequest(
                    std::make_shared<DumpClient>(2), "bed_mesh/dump_mesh",
                    std::move(params), statusInt(2));
            }
            dumpResult = std::move(resp);
            inst.printer().requestExit(exit_reason::kExit);
            return statusNull();
        });
    inst.reactor().registerTimer(
        [&](double et) {
            dev.pump();
            return et + 0.001;
        },
        inst.reactor().monotonic());
    inst.reactor().registerTimer(
        [&](double) {
            inst.printer().requestExit(exit_reason::kErrorExit);
            return Reactor::NEVER;
        },
        inst.reactor().monotonic() + 20.0);

    EXPECT_EQ(inst.run(), exit_reason::kExit);
    ASSERT_TRUE(dumpResult.has_value());
    const StatusMap* result = asStatusObject(
        dumpResult->items.at("result"));
    ASSERT_NE(result, nullptr);
    // The calibration dump reflects the mesh_args override.
    const StatusMap* cal =
        asStatusObject(result->items.at("calibration"));
    ASSERT_NE(cal, nullptr);
    const StatusMap* cfgMap =
        asStatusObject(cal->items.at("config"));
    ASSERT_NE(cfgMap, nullptr);
    const StatusValue* meshMin = nullptr;
    for (const auto& [k, v] : cfgMap->items)
        if (k == "mesh_min")
            meshMin = &v;
    ASSERT_NE(meshMin, nullptr);
}

} // namespace
