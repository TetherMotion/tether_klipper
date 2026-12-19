// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file master_mcu_fixture.hpp
 * @brief Shared master MCU fixture: firmware-side trsync/endstop/stepper
 *        emulation (TrsyncEmu) over a real KlipperDevice loopback pair,
 *        plus the HomingFixture harness (printer + MCU + pump loop).
 *
 *        Extracted from test_klipper_homing.cpp (KLIPPY-035) so probe-move
 *        and state-transition tests for the leveling/homing modules
 *        (KLIPPY-042/043/044) can drive real MCU step traffic.
 */

#pragma once

#include <gtest/gtest.h>

#include <cstdio>
#include <deque>
#include <functional>
#include <initializer_list>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/config/KlipperConfig.hpp"
#include "tether/klipper/config/StandardCommands.hpp"
#include "tether/klipper/device/KlipperDevice.hpp"
#include "tether/klipper/device/TrsyncEmu.hpp"
#include "tether/klipper/protocol/CommandTable.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMove.hpp"
#include "tether/klipper/host/Homing.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuClockSync.hpp"
#include "tether/klipper/host/MotionSupport.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/Rail.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/host/Webhooks.hpp"
#include "tether/klipper/motion/MotionQueuing.hpp"
#include "tether/klipper/transport/LoopbackTransport.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;
using namespace tether::klipper::motion;
using tether::klipper::device::TrsyncEmu;

namespace {

protocol::ParamValue intParam(int32_t v)
{
    protocol::ParamValue p;
    p.integer = v;
    p.isInteger = true;
    return p;
}

protocol::ParamValue bytesParam(const std::string& data)
{
    protocol::ParamValue p;
    p.bytes.assign(data.begin(), data.end());
    p.isInteger = false;
    return p;
}

protocol::ParamValue bytesParam(const std::vector<uint8_t>& data)
{
    protocol::ParamValue p;
    p.bytes = data;
    p.isInteger = false;
    return p;
}


/// Fast-homing cartesian config: small travel, high homing speeds so
/// the E2E homing sequence completes in well under a second of pump
/// time per move.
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
           "position_max = 40\n" +
           "position_endstop = 0\n" +
           "homing_positive_dir = false\n" +
           "homing_speed = 200\n" +
           "second_homing_speed = 100\n" +
           "homing_retract_dist = 2\n" +
           "homing_retract_speed = 100\n";
}

std::string cartesianConfig()
{
    return std::string(
               "[mcu]\nserial = /tmp/klipper_homing_test\n\n"
               "[printer]\n"
               "kinematics = cartesian\n"
               "max_velocity = 200\n"
               "max_accel = 2000\n"
               "max_z_velocity = 50\n"
               "max_z_accel = 200\n") +
           stepperSection('x', 0) + stepperSection('y', 2) +
           stepperSection('z', 4);
}

struct HomingFixture {
    explicit HomingFixture(
        const std::string& config = cartesianConfig(),
        std::function<void(ModuleRegistry&)> extraModules = {},
        StartArgs startArgs = {})
    {
        args = startArgs;
        printer = std::make_unique<Printer>(reactor, args);
        printer->addObject("pins", std::make_shared<PrinterPins>());
        printer->addObject("gcode",
                           std::make_shared<GcodeDispatch>(*printer));
        addEarlyPrinterObjectsWebhooks(*printer);
        registerMotionSupportModules(printer->moduleRegistry());
        registerGcodeMoveModule(printer->moduleRegistry());
        registerHomingModule(printer->moduleRegistry());
        if (extraModules)
            extraModules(printer->moduleRegistry());

        // Firmware peer: KlipperDevice over a loopback pair so the
        // host MCU runs the real connect/config/trsync protocol.
        config::KlipperConfig cfg;
        config::withStandardCommands(cfg, 180000000);
        cfg.addResponse("shutdown static_string_id=%s clock=%u")
           .addResponse("is_shutdown static_string_id=%s clock=%u")
           .addResponse("starting");
        dict_ = cfg.build();

        fileconfig_ =
            ConfigFileReader::buildFileconfig(config, "test.cfg");
        tracking_ = std::make_shared<ConfigAccessTracking>();

        hostToDev_ =
            std::make_shared<transport::LoopbackTransport::SharedBuffer>();
        devToHost_ =
            std::make_shared<transport::LoopbackTransport::SharedBuffer>();
        hostT_ = std::make_shared<transport::LoopbackTransport>();
        devT_ = std::make_shared<transport::LoopbackTransport>();
        hostT_->wire(hostToDev_, devToHost_);
        devT_->wire(devToHost_, hostToDev_);

        device::KlipperDeviceConfig dcfg;
        dcfg.clockFreqHz = 180000000;
        dev_ = std::make_unique<device::KlipperDevice>(devT_, dict_,
                                                     dcfg);
        dev_->start();
        emu_ = std::make_unique<TrsyncEmu>(*dev_);

        ConfigWrapper mcuCfg(printer.get(), &fileconfig_, tracking_,
                             "mcu");
        sync_ = std::make_shared<McuClockSync>(reactor);
        mcu_ = std::make_shared<Mcu>(mcuCfg, sync_, hostT_);
        printer->addObject("mcu", mcu_);
        connectMcu();
    }

    /// Advance the device clock by the real elapsed reactor time.
    void syncDeviceClock(double dt)
    {
        dev_->advanceClock(static_cast<uint32_t>(
            dt * static_cast<double>(dev_->clock().frequency())));
    }

    /// One pump iteration: device, serial, reactor tick, device clock.
    /// The device clock tracks real elapsed time across the WHOLE
    /// iteration (a real MCU clock does not pause while the host does
    /// serial work), so monotonic and device clock stay 1:1 and the
    /// clocksync regression converges to CLOCK_FREQ.
    void pump(double dt = 0.001)
    {
        const double t0 = reactor.monotonic();
        // Pin the serial clock estimate to the exact device-clock /
        // monotonic mapping.  The fixture owns both clocks, so this is
        // the ground truth a converged clocksync would produce; the
        // trsync expire-extension chain only has ~25ms of scheduling
        // slack and cannot tolerate the residual estFreq error of the
        // noisy loopback regression.
        mcu_->serial().setClockEst(
            static_cast<double>(dev_->clock().frequency()),
            reactor.monotonic(),
            static_cast<int64_t>(dev_->clock().ticks64()));
        dev_->pump();
        emu_->tick(*dev_);
        mcu_->serial().pump();
        reactor.pause(reactor.monotonic() + dt);
        syncDeviceClock(reactor.monotonic() - t0);
    }

    template<typename Pred>
    bool pumpUntil(Pred pred, int maxIter = 20000)
    {
        for (int i = 0; i < maxIter; ++i) {
            pump();
            if (pred())
                return true;
        }
        return pred();
    }

    /// mcu_identify + clocksync connect chain.
    void connectMcu()
    {
        const double mt0 = reactor.monotonic();
        const uint64_t ck0 = dev_->clock().ticks64();
        mcu_->connectMcu();
        // pump() ends with reactor.pause(dt) which dispatches the
        // reactor-timer-paced clocksync connect chain (upstream
        // reactor.pause(+0.050) x8); wait for it to finish, then settle.
        pumpUntil([this] {
            return mcu_->serial().isConnected() &&
                   sync_->connectFinished();
        });
        // Settle: let periodic get_clock samples refine estFreq.
        for (int i = 0; i < 2500; ++i)
            pump();
        if (getenv("HOMING_DEBUG")) {
            const double dmt = reactor.monotonic() - mt0;
            const double dck =
                static_cast<double>(dev_->clock().ticks64() - ck0);
            std::fprintf(stderr,
                         "[fixture] connectMcu: dmt=%.3f dck=%.0f"
                         " ratio=%.1f estFreq=%.1f\n",
                         dmt, dck, dck / dmt, sync_->estFreq());
        }
    }

    /// klippy:connect config handshake — must run after printer
    /// objects (toolhead/steppers/endstops) are constructed so their
    /// config callbacks are registered.
    void connectPrinter()
    {
        printer->sendEvent("klippy:connect");
        pumpUntil([this] { return dev_->isConfigFinalized(); });
    }

    ConfigWrapper rootSection()
    {
        return ConfigWrapper(printer.get(), &fileconfig_, tracking_,
                             "printer");
    }

    ConfigWrapper section(const std::string& name)
    {
        return ConfigWrapper(printer.get(), &fileconfig_, tracking_,
                             name);
    }

    std::shared_ptr<ToolHead> makeToolHead(
        std::initializer_list<const char*> extraObjects = {})
    {
        ConfigWrapper cfg = section("printer");
        auto th = std::make_shared<ToolHead>(cfg);
        printer->addObject("toolhead", th);
        // Upstream toolhead.add_printer_objects loads the default
        // modules (gcode_move, homing, ...) before klippy:connect.
        ConfigWrapper root = rootSection();
        for (const char* name : {"gcode_move", "homing"}) {
            if (printer->moduleRegistry().hasModule(name))
                printer->loadObject(root, name);
        }
        // Extra objects (probe, bed_mesh, leveling modules, ...) load
        // in caller order — matching upstream config-section order —
        // still before klippy:connect finalizes MCU config.  Suffixed
        // sections ("endstop_phase stepper_x") resolve through the
        // base module name's loadConfigPrefix factory.
        for (const char* name : extraObjects) {
            const std::string sname(name);
            const auto sp = sname.find(' ');
            const std::string base =
                sp == std::string::npos ? sname : sname.substr(0, sp);
            if (printer->moduleRegistry().hasModule(base))
                printer->loadObject(root, name);
        }
        connectPrinter();
        return th;
    }

    /// Pump the reactor until @p task completes (or give up).
    template<typename T>
    void runTask(Task<T>& task, int maxIterations = 60000)
    {
        for (int i = 0; i < maxIterations && !task.done(); ++i)
            pump();
    }

    template<typename F>
    void runUntil(F&& done, int maxIterations = 60000)
    {
        for (int i = 0; i < maxIterations && !done(); ++i)
            pump();
    }

    /// Endstops of the X rail as (IEndstop*, name) pairs.
    std::vector<std::pair<IEndstop*, std::string>> xEndstops()
    {
        auto* kin = toolhead->getKinematics();
        auto* rail = kin->rails()[0];
        return rail->getEndstops();
    }

    protocol::DataDictionary dict_;
    std::shared_ptr<ToolHead> toolhead;
    Reactor reactor;
    StartArgs args;
    std::unique_ptr<Printer> printer;
    ConfigFile fileconfig_;
    ConfigAccessTrackingPtr tracking_;
    std::shared_ptr<transport::LoopbackTransport::SharedBuffer>
        hostToDev_, devToHost_;
    std::shared_ptr<transport::LoopbackTransport> hostT_, devT_;
    std::unique_ptr<device::KlipperDevice> dev_;
    std::unique_ptr<TrsyncEmu> emu_;
    std::shared_ptr<McuClockSync> sync_;
    std::shared_ptr<Mcu> mcu_;
};

/// Firmware-side I2C device: answers i2c_transfer from a small
/// register file keyed on the first write byte.  `status` selects the
/// i2c_bus_status enum wire value (0 = SUCCESS).
struct FakeI2cDevice {
    void attach(device::KlipperDevice& dev)
    {
        dev.onCommand(
            "i2c_transfer oid=%c write=%*s read_len=%u",
            [this, &dev](const std::vector<protocol::ParamValue>& p) {
                if (p.size() < 3)
                    return;
                const auto& w = p[1].bytes;
                const uint32_t readLen =
                    static_cast<uint32_t>(p[2].integer);
                writes.push_back(w);
                std::string resp;
                if (w.empty()) {
                    if (!emptyWriteQueue.empty()) {
                        const auto& q = emptyWriteQueue.front();
                        resp.assign(q.begin(), q.end());
                        emptyWriteQueue.pop_front();
                    } else {
                        resp.assign(emptyWriteResp.begin(),
                                    emptyWriteResp.end());
                    }
                } else {
                    auto qit = readQueues.find(w[0]);
                    if (qit != readQueues.end() && !qit->second.empty()) {
                        const auto& q = qit->second.front();
                        resp.assign(q.begin(), q.end());
                        qit->second.pop_front();
                    } else {
                        auto it = regs.find(w[0]);
                        if (it != regs.end())
                            resp.assign(it->second.begin(),
                                        it->second.end());
                    }
                }
                if (resp.size() < readLen)
                    resp.append(readLen - resp.size(), '\0');
                resp.resize(readLen);
                dev.sendResponse(
                    "i2c_response oid=%c i2c_bus_status=%c"
                    " response=%*s",
                    {p[0], intParam(status), bytesParam(resp)});
            });
    }

    std::map<uint8_t, std::vector<uint8_t>> regs;
    /// FIFO of responses per register for reads that must return
    /// different data on consecutive accesses (BMP180 reads temp then
    /// pressure from the same 0xF6 register).
    std::map<uint8_t, std::deque<std::vector<uint8_t>>> readQueues;
    /// Response for reads issued with an empty write field (AHT10).
    std::vector<uint8_t> emptyWriteResp;
    /// FIFO of responses for consecutive empty-write reads (HTU21D
    /// issues a temperature then a humidity read per sample).
    std::deque<std::vector<uint8_t>> emptyWriteQueue;
    std::vector<std::vector<uint8_t>> writes;
    int32_t status = 0; // I2C_BUS_SUCCESS
};

} // namespace
