/**
 * @file test_klipper_host2_hardware_configs.cpp
 * @brief Loads the hardware-campaign configs through the host2 stack.
 *
 * @details
 * tests/klipper/hardware/configs/*.cfg are the P7 rigs (issue #6/#38):
 * they must be valid upstream printer.cfg files AND loadable by host2.
 * Each config is driven through HostInstance against a loopback
 * KlipperDevice pair (the same pattern as test_klipper_host2_instance)
 * and must reach klippy:ready.  The RP2040 config needs gpioN pin names
 * in the MCU dictionary — added test-locally since a real RP2040
 * firmware dictionary would advertise them.
 */

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "tether/klipper/config/StandardCommands.hpp"
#include "tether/klipper/device/KlipperDevice.hpp"
#include "tether/klipper/host/HostInstance.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/transport/LoopbackTransport.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;

namespace {

namespace device = tether::klipper::device;
namespace transport = tether::klipper::transport;
namespace config = tether::klipper::config;
namespace fs = std::filesystem;

/// One simulated MCU: loopback pair + KlipperDevice serving dict.
struct McpuRig {
    std::shared_ptr<transport::LoopbackTransport::SharedBuffer> h2d =
        std::make_shared<transport::LoopbackTransport::SharedBuffer>();
    std::shared_ptr<transport::LoopbackTransport::SharedBuffer> d2h =
        std::make_shared<transport::LoopbackTransport::SharedBuffer>();
    std::shared_ptr<transport::LoopbackTransport> hostT =
        std::make_shared<transport::LoopbackTransport>();
    std::shared_ptr<transport::LoopbackTransport> devT =
        std::make_shared<transport::LoopbackTransport>();
    std::unique_ptr<device::KlipperDevice> dev;

    explicit McpuRig(const protocol::DataDictionary& dict) {
        hostT->wire(h2d, d2h);
        devT->wire(d2h, h2d);
        device::KlipperDeviceConfig dcfg;
        dcfg.clockFreqHz = 180000000;
        dev = std::make_unique<device::KlipperDevice>(devT, dict, dcfg);
        dev->start();
    }
};

protocol::DataDictionary makeDict(bool withGpioPins) {
    config::KlipperConfig kcfg;
    config::withStandardCommands(kcfg, 180000000);
    kcfg.addResponse("shutdown static_string_id=%s clock=%u")
        .addResponse("is_shutdown static_string_id=%s clock=%u")
        .addResponse("starting");
    if (withGpioPins) {
        // RP2040 firmware dictionaries advertise gpio0..gpio29; the
        // standard STM32 pin enum (PA0..PG15) does not cover them.
        kcfg.addEnumRange("pin", "gpio0", 128, 30);
    }
    return kcfg.build();
}

fs::path configsDir() {
    // tests/klipper/test_klipper_host2_hardware_configs.cpp ->
    // tests/klipper/hardware/configs
    return fs::path(__FILE__).parent_path() / "hardware" / "configs";
}

struct RunResult {
    bool reachedReady = false;
    std::string result;
    std::string state;
};

/// Drive a config through HostInstance to klippy:ready (or watchdog).
/// @p withGpioPins extends the MCU dictionary with gpio0..gpio29 (the
/// RP2040 rig); harmless for STM32 pin names.
RunResult runConfig(const fs::path& cfgPath, bool withGpioPins) {
    RunResult out;
    // One dictionary serves every MCU in the config — the gpio pin
    // range is a superset and does not collide with PA0..PG15.
    auto dict = makeDict(withGpioPins);

    std::vector<std::unique_ptr<McpuRig>> rigs;
    std::map<std::string, std::shared_ptr<transport::IByteStreamTransport>>
        transports;
    // Lazily create a rig per MCU name requested by the transport
    // factory (section -> mcu name mapping is handled by the factory
    // args below).
    auto factory = [&](const std::string& section,
                       const std::string& mcuName)
        -> std::shared_ptr<transport::IByteStreamTransport> {
        auto it = transports.find(mcuName);
        if (it != transports.end()) return it->second;
        rigs.push_back(std::make_unique<McpuRig>(dict));
        auto hostT = rigs.back()->hostT;
        transports[mcuName] = hostT;
        return hostT;
    };

    HostInstance::Options opts;
    opts.startArgs.configFile = cfgPath.string();
    opts.mcuTransportFactory = factory;
    HostInstance inst(std::move(opts));

    inst.printer().registerEventHandler(
        "klippy:ready",
        [&](const EventArgs&) {
            out.reachedReady = true;
            out.state = inst.printer().stateMessage().first;
            inst.printer().requestExit(exit_reason::kExit);
            return statusNull();
        });

    // Pump every created device once per reactor tick.
    inst.reactor().registerTimer(
        [&](double et) {
            for (auto& rig : rigs) rig->dev->pump();
            return et + 0.001;
        },
        inst.reactor().monotonic());

    std::string lastState;
    inst.reactor().registerTimer(
        [&](double) {
            lastState = inst.printer().stateMessage().first;
            inst.printer().requestExit(exit_reason::kErrorExit);
            return Reactor::NEVER;
        },
        inst.reactor().monotonic() + 30.0);

    out.result = inst.run();
    if (!out.reachedReady) out.state = lastState;
    return out;
}

TEST(HardwareConfigs, AllFiveReachKlippyReady) {
    struct Case {
        const char* file;
        bool gpioPins;
    };
    const Case cases[] = {
        {"printer_single_mcu_stm32.cfg", false},
        {"printer_single_mcu_rp2040.cfg", true},
        {"printer_dual_mcu.cfg", false},
        {"printer_motion_only.cfg", false},
        {"printer_tmc2209.cfg", false},
    };
    for (const auto& c : cases) {
        fs::path p = configsDir() / c.file;
        ASSERT_TRUE(fs::exists(p)) << p;
        RunResult r = runConfig(p, c.gpioPins);
        EXPECT_TRUE(r.reachedReady)
            << c.file << " state: " << r.state << " result: " << r.result;
    }
}

} // namespace
