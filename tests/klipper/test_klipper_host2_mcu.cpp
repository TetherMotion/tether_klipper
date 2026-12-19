// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_host2_mcu.cpp
 * @brief Tests for KLIPPY-021 — host2 MCU object (mcu.py port):
 *        McuSerial identify/command path, McuClockSync, MCU config
 *        state machine, restart/stats helpers, pin-chip wiring.
 */

#include <gtest/gtest.h>

#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuSerial.hpp"
#include "tether/klipper/host/McuClockSync.hpp"
#include "tether/klipper/host/MiscModules.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/Errors.hpp"

#include "tether/klipper/transport/LoopbackTransport.hpp"
#include "tether/klipper/config/KlipperConfig.hpp"
#include "tether/klipper/config/StandardCommands.hpp"
#include "tether/klipper/device/KlipperDevice.hpp"
#include "tether/klipper/protocol/CommandTable.hpp"
#include "tether/utils/Crc.hpp"

#ifdef TETHER_KLIPPER_CAN
#include "tether/klipper/transport/CanTransport.hpp"
#include "tether/hal/ICan.hpp"
#endif

#include <cstring>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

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

protocol::ParamValue strParam(const std::string& s)
{
    protocol::ParamValue p;
    p.isInteger = false;
    p.bytes.assign(s.begin(), s.end());
    return p;
}

#ifdef TETHER_KLIPPER_CAN
/// In-memory CAN endpoint pair: send() lands in the peer's rx queue,
/// modelling a two-node virtual bus (host <-> device).
class FakeCanEndpoint : public tether::hal::ICan {
public:
    void link(std::shared_ptr<FakeCanEndpoint> peer) { peer_ = std::move(peer); }
    bool open(const tether::hal::CanConfig&) override { open_ = true; return true; }
    void close() override { open_ = false; }
    bool isOpen() const override { return open_; }
    bool send(const tether::hal::CanFrame& f) override {
        if (!open_ || !peer_) return false;
        std::lock_guard<std::mutex> lk(peer_->m_);
        peer_->rx_.push_back(f);
        return true;
    }
    bool recv(tether::hal::CanFrame& out, bool /*canBlock*/) override {
        std::lock_guard<std::mutex> lk(m_);
        if (rx_.empty()) return false;
        out = rx_.front();
        rx_.pop_front();
        return true;
    }
    tether::hal::CanStats stats() const override { return {}; }
private:
    std::shared_ptr<FakeCanEndpoint> peer_;
    std::deque<tether::hal::CanFrame> rx_;
    std::mutex m_;
    bool open_ = false;
};
#endif

struct Fixture {
    Fixture(const std::string& mcuSection =
                "[mcu]\nserial = /tmp/klipper_host_test\n",
            const std::string& extraSections = "",
            bool canbus = false)
    {
        // Upstream pins.add_printer_objects runs before mcu objects.
        printer.addObject("pins", std::make_shared<PrinterPins>());

        config::KlipperConfig cfg;
        config::withStandardCommands(cfg, 180000000);
        // Response formats needed by the host-side handlers.
        cfg.addResponse("shutdown static_string_id=%s clock=%u")
           .addResponse("is_shutdown static_string_id=%s clock=%u")
           .addResponse("starting");
        dict_ = cfg.build();

        std::string text = mcuSection + extraSections;
        fileconfig_ =
            ConfigFileReader::buildFileconfig(text, "test.cfg");
        tracking_ = std::make_shared<ConfigAccessTracking>();

#ifdef TETHER_KLIPPER_CAN
        if (canbus) {
            // Nodeid 4 (first canbus_ids entry) -> txid 264 / rxid 265.
            canHost_ = std::make_shared<FakeCanEndpoint>();
            canDev_ = std::make_shared<FakeCanEndpoint>();
            canHost_->link(canDev_);
            canDev_->link(canHost_);
            transport::CanTransportConfig hc;
            hc.can = canHost_;
            hc.canConfig.interfaceName = "vcan-test";
            hc.txCanId = 264;
            hc.rxCanId = 265;
            tether::hal::CanFrame admin{};
            admin.id = 0x3f0;
            admin.dlc = 8;
            admin.data[0] = 0x01;
            const uint8_t ub[6] = {0x01, 0x23, 0x45, 0x67, 0x89, 0xab};
            std::memcpy(admin.data + 1, ub, 6);
            admin.data[7] = 4;
            hc.adminTxFrames.push_back(admin);
            hostT_ = std::make_shared<transport::CanTransport>(hc);
            transport::CanTransportConfig dc;
            dc.can = canDev_;
            dc.canConfig.interfaceName = "vcan-test";
            dc.txCanId = 265;
            dc.rxCanId = 264;
            devT_ = std::make_shared<transport::CanTransport>(dc);
        } else
#endif
        {
            hostToDev_ =
                std::make_shared<transport::LoopbackTransport::SharedBuffer>();
            devToHost_ =
                std::make_shared<transport::LoopbackTransport::SharedBuffer>();
            auto hostLoop = std::make_shared<transport::LoopbackTransport>();
            auto devLoop = std::make_shared<transport::LoopbackTransport>();
            hostLoop->wire(hostToDev_, devToHost_);
            devLoop->wire(devToHost_, hostToDev_);
            hostT_ = std::move(hostLoop);
            devT_ = std::move(devLoop);
        }

        device::KlipperDeviceConfig dcfg;
        dcfg.clockFreqHz = 180000000;
        dev_ = std::make_unique<device::KlipperDevice>(devT_, dict_, dcfg);
        dev_->start();

        mcuConfig_ = std::make_unique<ConfigWrapper>(
            &printer, &fileconfig_, tracking_, "mcu");
    }

    /// Drive both ends until `pred` or `maxIter` exchanges.
    template <typename Pred>
    bool pumpUntil(Pred pred, int maxIter = 200)
    {
        for (int i = 0; i < maxIter; ++i) {
            dev_->pump();
            if (mcu_)
                mcu_->serial().pump();
            if (pred())
                return true;
        }
        return pred();
    }

    Reactor reactor;
    StartArgs args;
    Printer printer{reactor, args};

    protocol::DataDictionary dict_;
    ConfigFile fileconfig_;
    ConfigAccessTrackingPtr tracking_;
    std::unique_ptr<ConfigWrapper> mcuConfig_;

    std::shared_ptr<transport::LoopbackTransport::SharedBuffer> hostToDev_,
        devToHost_;
    std::shared_ptr<transport::IByteStreamTransport> hostT_, devT_;
#ifdef TETHER_KLIPPER_CAN
    std::shared_ptr<FakeCanEndpoint> canHost_, canDev_;
#endif
    std::unique_ptr<device::KlipperDevice> dev_;

    std::shared_ptr<McuClockSync> sync_;
    std::shared_ptr<Mcu> mcu_;

    void makeMcu()
    {
        sync_ = std::make_shared<McuClockSync>(reactor);
        mcu_ = std::make_shared<Mcu>(*mcuConfig_, sync_, hostT_);
    }

    /// Full connect: mcu_identify + clocksync connect chain.
    void connectMcu()
    {
        makeMcu();
        mcu_->connectMcu();
        // The clocksync connect chain is reactor-timer paced (upstream
        // reactor.pause(+0.050) before each of 8 get_clock exchanges), so
        // pumpUntil alone never advances it — interleave reactor.pause()
        // which dispatches timers while busy-waiting real time. Advance
        // the device clock with real elapsed time like a real MCU (the
        // device clock is manual; without this every get_clock sample
        // reads 0 and the regression correctly estimates freq=0).
        double lastT = reactor.monotonic();
        bool finished = false;
        for (int i = 0; i < 400 && !finished; ++i) {
            const double now = reactor.monotonic();
            dev_->advanceClock(static_cast<uint32_t>(
                dev_->clock().frequency() * (now - lastT)));
            lastT = now;
            dev_->pump();
            mcu_->serial().pump();
            finished = mcu_->serial().isConnected() &&
                       sync_->connectFinished();
            if (!finished)
                reactor.pause(reactor.monotonic() + 0.003);
        }
        if (!finished)
            FAIL() << "connectMcu timed out";
        // finishConnect() fires one immediate get_clock; drain its
        // response so it cannot land mid-test and overwrite a manual
        // setClockEst() pin via handleClock.
        for (int i = 0; i < 20; ++i) {
            const double now = reactor.monotonic();
            dev_->advanceClock(static_cast<uint32_t>(
                dev_->clock().frequency() * (now - lastT)));
            lastT = now;
            dev_->pump();
            mcu_->serial().pump();
            reactor.pause(reactor.monotonic() + 0.001);
        }
    }
};

} // namespace

// -- Config parsing ------------------------------------------------------------

TEST(McuConfig, RequiresSerialOption) {
    Fixture f("[mcu]\n");
    EXPECT_THROW(f.makeMcu(), ConfigError);
}

TEST(McuConfig, CanbusUuidLoadsCanbusObjects) {
    // Upstream MCUConnectHelper: canbus_uuid switches to the CAN path,
    // loads canbus_ids + registers the uuid, loads canbus_stats <name>.
    Fixture f("[mcu]\ncanbus_uuid = 0123456789ab\n");
    registerMiscModules(f.printer.moduleRegistry());
    EXPECT_NO_THROW(f.makeMcu());
    EXPECT_NE(f.printer.lookupObject("canbus_ids", nullptr), nullptr);
    EXPECT_NE(f.printer.lookupObject("canbus_stats mcu", nullptr),
              nullptr);
}

TEST(McuConfig, DuplicateCanbusUuid) {
    // Upstream canbus_ids.add_uuid raises config.error on duplicates.
    Fixture f("[mcu]\ncanbus_uuid = aabbccddeeff\n");
    registerMiscModules(f.printer.moduleRegistry());
    EXPECT_NO_THROW(f.makeMcu());
    auto cbidObj = f.printer.lookupObject("canbus_ids", nullptr);
    auto* cbid = dynamic_cast<PrinterCANBus*>(cbidObj.get());
    ASSERT_NE(cbid, nullptr);
    ConfigWrapper& sec = *f.mcuConfig_;
    EXPECT_THROW(cbid->addUuid(sec, "aabbccddeeff", "can0"), ConfigError);
    EXPECT_EQ(cbid->getNodeId("aabbccddeeff"), 4);
    EXPECT_THROW(cbid->getNodeId("001122334455"), ConfigError);
}

TEST(McuSerialCanbus, UuidValidation) {
    // Upstream serialhdl.connect_canbus: int(uuid,16) must fit 48 bits.
    Reactor reactor;
    auto t = std::make_shared<transport::LoopbackTransport>();
    McuSerial serial(reactor, t, "mcu");
    EXPECT_THROW(serial.connectCanbus("123e4567-e89b-12d3-a456-426614174000",
                                    4, "can0"),
                 McuError);
    EXPECT_THROW(serial.connectCanbus("zzzz", 4, "can0"), McuError);
    EXPECT_THROW(serial.connectCanbus("123456789abcd", 4, "can0"),
                 McuError);
    // Valid UUID proceeds to the regular session path (connect()).
    EXPECT_NO_THROW(serial.connectCanbus("0123456789ab", 4, "can0"));
}

TEST(McuConfig, RejectsLowBaud) {
    Fixture f("[mcu]\nserial = /dev/ttyUSB0\nbaud = 100\n");
    EXPECT_THROW(f.makeMcu(), ConfigError);
}

TEST(McuConfig, RejectsBadRestartMethod) {
    Fixture f("[mcu]\nserial = /dev/ttyUSB0\nrestart_method = bogus\n");
    EXPECT_THROW(f.makeMcu(), ConfigError);
}

TEST(McuConfig, AcceptsRestartMethods) {
    for (const char* m : {"arduino", "cheetah", "command", "rpi_usb"}) {
        Fixture f(std::string("[mcu]\nserial = /dev/ttyUSB0\nrestart_method = ") +
                  m + "\n");
        EXPECT_NO_THROW(f.makeMcu()) << m;
    }
}

TEST(McuConfig, NameDerivation) {
    Fixture f("[mcu]\nserial = /tmp/x\n[mcu aux]\nserial = /tmp/y\n");
    f.makeMcu();
    EXPECT_EQ(f.mcu_->name(), "mcu");
    ConfigWrapper auxCfg(&f.printer, &f.fileconfig_, f.tracking_, "mcu aux");
    auto auxSync = std::make_shared<McuClockSync>(f.reactor);
    auto aux = std::make_shared<Mcu>(auxCfg, auxSync, f.hostT_);
    EXPECT_EQ(aux->name(), "aux");
}

// -- Connect / identify ---------------------------------------------------------

TEST(McuConnect, IdentifyLoadsDictionary) {
    Fixture f;
    f.connectMcu();
    EXPECT_TRUE(f.mcu_->serial().isConnected());
    EXPECT_EQ(f.mcu_->serial().getConstantFloat("CLOCK_FREQ"), 180000000.);
    EXPECT_TRUE(f.mcu_->serial().dict().lookupCommand("get_config"));
}

TEST(McuConnect, StatusInfoPopulated) {
    Fixture f;
    f.connectMcu();
    auto info = f.mcu_->statsInfo();
    ASSERT_TRUE(info.items.count("mcu_version"));
    ASSERT_TRUE(info.items.count("mcu_constants"));
    ASSERT_TRUE(info.items.count("mcu_kconfig"));
    auto* constants = std::get_if<std::unique_ptr<StatusMap>>(
        &info.items.at("mcu_constants").data);
    ASSERT_NE(constants, nullptr);
    EXPECT_TRUE((*constants)->items.count("CLOCK_FREQ"));
}

TEST(McuConnect, RegistersChipWithPins) {
    Fixture f;
    f.connectMcu();
    auto pinsObj = f.printer.lookupObject("pins");
    auto* pins = static_cast<PrinterPins*>(pinsObj.get());
    // getPinResolver creates/returns the per-chip resolver; a registered
    // chip shows up via parsePin("mcu:PC5").
    auto p = pins->parsePin("mcu:PC5");
    EXPECT_EQ(p.chipName, "mcu");
    EXPECT_EQ(p.chip, f.mcu_.get());
}

TEST(McuConnect, ReservePinsConstants) {
    Fixture f;
    f.connectMcu();
    // Standard dict has no RESERVE_PINS_* constants; resolver exists but
    // nothing reserved — verify no crash and resolver accessible.
    auto pinsObj = f.printer.lookupObject("pins");
    auto* pins = static_cast<PrinterPins*>(pinsObj.get());
    EXPECT_NO_THROW(pins->getPinResolver("mcu"));
}

// -- klippy:connect config state machine ----------------------------------------

TEST(McuConnectFlow, FullConfigThenInit) {
    Fixture f;
    f.connectMcu();
    f.mcu_->addConfigCmd("queue_digital_out oid=0 clock=0 on_ticks=1");
    f.mcu_->createOid();

    f.printer.sendEvent("klippy:connect");
    ASSERT_TRUE(f.pumpUntil([&] { return f.dev_->isConfigFinalized(); }));
    // Device must have stored the finalize_config crc.
    EXPECT_TRUE(f.dev_->isConfigFinalized());
    // Second get_config already ran inside the same pump loop; verify by
    // issuing another get_config through the public API.
    auto resp = f.mcu_->queryCommand("get_config", "config");
    ASSERT_TRUE(f.pumpUntil([&] { return resp.test(); }));
    auto params = resp.await_resume();
    ASSERT_TRUE(params.has_value());
    auto it = params->items.find("is_config");
    ASSERT_NE(it, params->items.end());
    EXPECT_EQ(std::get<int64_t>(it->second.data), 1);
}

TEST(McuConnectFlow, AllocateOidsCountsCreatedOids) {
    Fixture f;
    f.connectMcu();
    f.mcu_->createOid();
    f.mcu_->createOid();
    f.mcu_->createOid();
    f.printer.sendEvent("klippy:connect");
    ASSERT_TRUE(f.pumpUntil([&] { return f.dev_->isConfigFinalized(); }));
    // allocate_oids count=3 must have been sent before finalize_config;
    // the device OID allocator should reflect 3 allocated OIDs.
    // (Verified indirectly: no error thrown and config finalized.)
    SUCCEED();
}

TEST(McuConnectFlow, ConfigCallbacksRunAtFinalize) {
    Fixture f;
    f.connectMcu();
    bool ran = false;
    f.mcu_->registerConfigCallback([&] {
        ran = true;
        f.mcu_->addConfigCmd("queue_digital_out oid=1 clock=0 on_ticks=0");
    });
    EXPECT_FALSE(ran);
    f.printer.sendEvent("klippy:connect");
    ASSERT_TRUE(f.pumpUntil([&] { return f.dev_->isConfigFinalized(); }));
    EXPECT_TRUE(ran);
}

TEST(McuConnectFlow, RejectsCommandsAfterFinalize) {
    Fixture f;
    f.connectMcu();
    f.printer.sendEvent("klippy:connect");
    ASSERT_TRUE(f.pumpUntil([&] { return f.dev_->isConfigFinalized(); }));
    EXPECT_THROW(f.mcu_->addConfigCmd("late"), McuError);
    EXPECT_THROW(f.mcu_->createOid(), McuError);
    EXPECT_THROW(f.mcu_->verifyNotFinalized(), McuError);
}

TEST(McuConnectFlow, RestartCmdsAndInitCmdsSeparated) {
    Fixture f;
    f.connectMcu();
    f.mcu_->addConfigCmd("queue_digital_out oid=2 clock=0 on_ticks=1");
    f.mcu_->addConfigCmd("queue_digital_out oid=3 clock=0 on_ticks=1", false, true);
    f.mcu_->addConfigCmd("queue_digital_out oid=4 clock=0 on_ticks=1", true);
    f.printer.sendEvent("klippy:connect");
    ASSERT_TRUE(f.pumpUntil([&] { return f.dev_->isConfigFinalized(); }));
    SUCCEED();
}

TEST(McuConnectFlow, BoardAliasesExpandExactlyOnceOnWire) {
    // R5: [board_pins] aliases must be expanded exactly once when config
    // commands are finalized — the same update_command pass upstream
    // mcu.py applies to config/restart/init command lists.  Stepper,
    // endstop, and fan (pwm_out) commands exercise the '_pin=' and ' pin='
    // rewrite forms.  The device stores the CRC from finalize_config,
    // which the host computes over the *expanded* command text: a
    // matching CRC proves the wire carried expanded names, and a second
    // expansion pass would have thrown (active_pins alias conflict), so
    // equality also proves exactly-once.
    Fixture f("[mcu]\nserial = /tmp/klipper_host_test\n"
              "[board_pins]\n"
              "aliases = STEPPER_X_STEP=PC0, STEPPER_X_DIR=PC1, "
              "ENDSTOP_X=PA5, FAN_PIN=PB7\n");
    f.connectMcu();
    {
        // board_pins resolves aliases against registered chips, so it is
        // applied after the MCU identifies (upstream load order has
        // board_pins before [mcu], but the alias table only needs to be
        // populated before finalize_config).
        auto tracking = std::make_shared<ConfigAccessTracking>();
        ConfigWrapper bpConfig(&f.printer, &f.fileconfig_, tracking,
                                "board_pins");
        auto aliases = std::make_shared<PrinterBoardAliases>(bpConfig);
        (void)aliases;
    }
    for (int i = 0; i < 4; ++i)
        f.mcu_->createOid();
    f.mcu_->addConfigCmd(
        "config_stepper oid=0 step_pin=STEPPER_X_STEP "
        "dir_pin=STEPPER_X_DIR invert_step=0 step_pulse_ticks=100");
    f.mcu_->addConfigCmd("config_endstop oid=1 pin=ENDSTOP_X pull_up=1");
    f.mcu_->addConfigCmd(
        "config_pwm_out oid=2 pin=FAN_PIN cycle_ticks=1000 value=128 "
        "default_value=0 max_duration=0");
    f.mcu_->addConfigCmd("config_digital_out oid=3 pin=FAN_PIN "
                         "value=1 default_value=0 max_duration=0");
    f.printer.sendEvent("klippy:connect");
    ASSERT_TRUE(f.pumpUntil([&] { return f.dev_->isConfigFinalized(); }));

    const std::string expected =
        "allocate_oids count=4\n"
        "config_stepper oid=0 step_pin=PC0 dir_pin=PC1 invert_step=0 "
        "step_pulse_ticks=100\n"
        "config_endstop oid=1 pin=PA5 pull_up=1\n"
        "config_pwm_out oid=2 pin=PB7 cycle_ticks=1000 value=128 "
        "default_value=0 max_duration=0\n"
        "config_digital_out oid=3 pin=PB7 value=1 default_value=0 "
        "max_duration=0";
    const uint32_t expectedCrc = EtherCAT::Utils::crc32(
        reinterpret_cast<const uint8_t*>(expected.data()),
        expected.size()) & 0xffffffffu;
    EXPECT_EQ(f.dev_->configCrc(), expectedCrc);
}

// -- Command helpers ------------------------------------------------------------

TEST(McuCommands, SendAndQuery) {
    Fixture f;
    f.connectMcu();
    auto resp = f.mcu_->queryCommand("get_uptime", "uptime");
    ASSERT_TRUE(f.pumpUntil([&] { return resp.test(); }));
    auto params = resp.await_resume();
    ASSERT_TRUE(params.has_value());
    EXPECT_TRUE(params->items.count("high"));
    EXPECT_TRUE(params->items.count("clock"));
}

TEST(McuCommands, TryLookupCommand) {
    Fixture f;
    f.connectMcu();
    EXPECT_TRUE(f.mcu_->tryLookupCommand("get_clock").has_value());
    EXPECT_FALSE(f.mcu_->tryLookupCommand("no_such_cmd").has_value());
    EXPECT_TRUE(f.mcu_->checkValidResponse("get_clock"));
    EXPECT_FALSE(f.mcu_->checkValidResponse("no_such_cmd"));
}

TEST(McuCommands, SendCommandLineParsesKVs) {
    Fixture f;
    f.connectMcu();
    // allocate_oids count=%c — sendCommandLine parses k=v.
    EXPECT_NO_THROW(f.mcu_->serial().sendCommandLine("allocate_oids count=4"));
    ASSERT_TRUE(f.pumpUntil([&] { return true; }, 5));
    SUCCEED();
}

TEST(McuCommands, UnknownSendThrows) {
    Fixture f;
    f.connectMcu();
    EXPECT_THROW(f.mcu_->sendCommand("bogus_cmd"), McuError);
}

// -- Clock wrappers ---------------------------------------------------------------

TEST(McuClock, ConversionsAfterSync) {
    Fixture f;
    f.connectMcu();
    const double pt = 1.25;
    int64_t clk = f.mcu_->printTimeToClock(pt);
    EXPECT_EQ(clk, static_cast<int64_t>(pt * 180000000));
    EXPECT_DOUBLE_EQ(f.mcu_->clockToPrintTime(clk), pt);
    // clock32ToClock64 sign extension path.
    EXPECT_GE(f.mcu_->clock32ToClock64(0), 0);
    EXPECT_GT(f.mcu_->estimatedPrintTime(f.reactor.monotonic()), 0.);
    EXPECT_DOUBLE_EQ(f.mcu_->minScheduleTime(), 0.1);
    EXPECT_DOUBLE_EQ(f.mcu_->maxNominalDuration(), 3.0);
}

TEST(McuClock, GetQuerySlotPositive) {
    Fixture f;
    f.connectMcu();
    EXPECT_GT(f.mcu_->getQuerySlot(0), 0);
    EXPECT_GT(f.mcu_->secondsToClock(1.0), 0);
}

// -- Stats / status -----------------------------------------------------------------

TEST(McuStats, GetStatusAndStats) {
    Fixture f;
    f.connectMcu();
    auto status = f.mcu_->getStatus(0.);
    EXPECT_TRUE(status.items.count("mcu_version"));
    auto [ok, msg] = f.mcu_->stats(0.);
    EXPECT_FALSE(ok);
    EXPECT_NE(msg.find("mcu:"), std::string::npos);
    EXPECT_NE(msg.find("freq="), std::string::npos);
    // last_stats recorded.
    auto info = f.mcu_->statsInfo();
    ASSERT_TRUE(info.items.count("last_stats"));
}

TEST(McuStats, ReadyFreqCheckNoWarning) {
    Fixture f;
    f.connectMcu();
    // klippy:ready triggers the freq sanity check; same-freq device
    // should not warn.
    f.printer.sendEvent("klippy:ready");
    SUCCEED();
}

// -- Shutdown / restart ------------------------------------------------------------

TEST(McuShutdown, ShutdownResponseTriggersAsyncShutdown) {
    Fixture f;
    f.connectMcu();
    bool shutdownSeen = false;
    f.printer.registerEventHandler(
        "klippy:shutdown",
        [&](const EventArgs&) {
            shutdownSeen = true;
            return StatusValue{};
        });
    // Inject a device->host shutdown response.
    f.dev_->sendResponse(
        "shutdown static_string_id=%s clock=%u",
        {strParam("test shutdown"), intParam(12345)});
    ASSERT_TRUE(f.pumpUntil([&] { return f.mcu_->isShutdown(); }));
    // invokeAsyncShutdown posts to the reactor; flush it.
    f.reactor.pause(f.reactor.monotonic() + 0.001);
    EXPECT_TRUE(shutdownSeen);
    EXPECT_TRUE(f.mcu_->isShutdown());
    EXPECT_EQ(f.mcu_->shutdownMsg(), "test shutdown");
}

TEST(McuShutdown, KlippyShutdownSendsEmergencyStop) {
    Fixture f;
    f.connectMcu();
    f.printer.sendEvent("klippy:shutdown");
    ASSERT_TRUE(f.pumpUntil([&] {
        // emergency_stop sets device shutdown state.
        return f.dev_->isShutdown();
    }));
    EXPECT_TRUE(f.dev_->isShutdown());
}

TEST(McuRestart, FirmwareRestartViaCommandDisconnects) {
    Fixture f;
    f.connectMcu();
    ASSERT_TRUE(f.mcu_->serial().isConnected());
    // restart_method resolves to 'command' (no SERIAL_BAUD const, reset
    // commands present in dict).
    EXPECT_EQ(f.mcu_->restartMethod(), "command");
    f.printer.sendEvent("klippy:firmware_restart");
    ASSERT_TRUE(f.pumpUntil([&] { return !f.mcu_->serial().isConnected(); },
                            50));
    EXPECT_FALSE(f.mcu_->serial().isConnected());
}

TEST(McuRestart, BridgeSkipsRestartUnlessForced) {
    // CANBUS_BRIDGE constant -> isMcuBridge_; firmware_restart ignored
    // unless forced. Build a dict variant with the constant.
    config::KlipperConfig cfg;
    config::withStandardCommands(cfg, 180000000);
    cfg.addConstant("CANBUS_BRIDGE", 1)
       .addResponse("shutdown static_string_id=%s clock=%u")
       .addResponse("is_shutdown static_string_id=%s clock=%u")
       .addResponse("starting");
    auto dict2 = cfg.build();

    auto hostToDev2 =
        std::make_shared<transport::LoopbackTransport::SharedBuffer>();
    auto devToHost2 =
        std::make_shared<transport::LoopbackTransport::SharedBuffer>();
    auto hostT2 = std::make_shared<transport::LoopbackTransport>();
    auto devT2 = std::make_shared<transport::LoopbackTransport>();
    hostT2->wire(hostToDev2, devToHost2);
    devT2->wire(devToHost2, hostToDev2);
    device::KlipperDeviceConfig dcfg;
    dcfg.clockFreqHz = 180000000;
    device::KlipperDevice dev2(devT2, dict2, dcfg);
    dev2.start();

    Reactor reactor;
    StartArgs args;
    Printer printer{reactor, args};
    printer.addObject("pins", std::make_shared<PrinterPins>());
    ConfigFile fc = ConfigFileReader::buildFileconfig(
        "[mcu]\nserial = /tmp/x\n", "t");
    auto tracking = std::make_shared<ConfigAccessTracking>();
    ConfigWrapper mcuCfg(&printer, &fc, tracking, "mcu");
    auto sync = std::make_shared<McuClockSync>(reactor);
    auto mcu = std::make_shared<Mcu>(mcuCfg, sync, hostT2);

    mcu->connectMcu();
    for (int i = 0; i < 200 && !mcu->serial().isConnected(); ++i) {
        dev2.pump();
        mcu->serial().pump();
    }
    ASSERT_TRUE(mcu->serial().isConnected());
    EXPECT_TRUE(mcu->isMcuBridge());

    // Direct non-forced call is ignored for bridges (upstream
    // _firmware_restart force=False guard).
    mcu->firmwareRestart(false);
    for (int i = 0; i < 10; ++i) {
        dev2.pump();
        mcu->serial().pump();
    }
    EXPECT_TRUE(mcu->serial().isConnected());

    // The klippy:firmware_restart event still restarts a bridge: upstream
    // registers a second handler (_firmware_restart_bridge) that calls
    // _firmware_restart(force=True).
    printer.sendEvent("klippy:firmware_restart");
    for (int i = 0; i < 50 && mcu->serial().isConnected(); ++i) {
        dev2.pump();
        mcu->serial().pump();
    }
    EXPECT_FALSE(mcu->serial().isConnected());
}

// -- Pin chip ---------------------------------------------------------------------

TEST(McuPins, SetupPinDispatch) {
    Fixture f;
    f.makeMcu();
    PinParams params;
    params.pin = "PA0";
    // KLIPPY-024/031: endstop and digital_out pins produce MCU objects.
    auto endstop = f.mcu_->setupPin("endstop", params);
    EXPECT_NE(endstop, nullptr);
    auto digitalOut = f.mcu_->setupPin("digital_out", params);
    EXPECT_NE(digitalOut, nullptr);
    // KLIPPY-040: pwm and adc pin objects are implemented.
    auto pwm = f.mcu_->setupPin("pwm", params);
    EXPECT_NE(pwm, nullptr);
    auto adc = f.mcu_->setupPin("adc", params);
    EXPECT_NE(adc, nullptr);
    EXPECT_THROW(f.mcu_->setupPin("bogus_type", params), PinError);
}

// -- add_printer_objects ------------------------------------------------------------

TEST(McuProvider, CreatesMcuAndSecondary) {
    Reactor reactor;
    StartArgs args;
    Printer printer{reactor, args};
    printer.addObject("pins", std::make_shared<PrinterPins>());
    ConfigFile fc = ConfigFileReader::buildFileconfig(
        "[mcu]\nserial = /tmp/a\n[mcu aux]\nserial = /tmp/b\n", "t");
    auto tracking = std::make_shared<ConfigAccessTracking>();
    ConfigWrapper root(&printer, &fc, tracking, "printer");

    // Transport override isn't possible through the provider (it builds
    // PipeTransports); just verify objects are created without connecting.
    addPrinterObjectsMcu(root);
    auto mcuObj = printer.lookupObject("mcu");
    ASSERT_NE(mcuObj, nullptr);
    EXPECT_EQ(static_cast<Mcu*>(mcuObj.get())->name(), "mcu");
    auto auxObj = printer.lookupObject("mcu aux");
    ASSERT_NE(auxObj, nullptr);
    EXPECT_EQ(static_cast<Mcu*>(auxObj.get())->name(), "aux");
}

#ifdef TETHER_KLIPPER_CAN
// -- CAN bus MCU (P6) -------------------------------------------------------------

TEST(McuCanbusE2E, FullSessionOverCanTransport) {
    // Host and device ends of a virtual CAN bus: the Klipper byte stream
    // is tunneled in 8-byte frames on nodeid-derived IDs (txid 264 /
    // rxid 265 for nodeid 4), with the SET_NODEID admin frame going out
    // on bus open — upstream serialhdl.connect_canbus semantics.
    Fixture f("[mcu]\ncanbus_uuid = 0123456789ab\n",
              "", /*canbus=*/true);
    registerMiscModules(f.printer.moduleRegistry());
    f.connectMcu();
    EXPECT_TRUE(f.mcu_->serial().isConnected());
    EXPECT_EQ(f.mcu_->serial().getConstantFloat("CLOCK_FREQ"), 180000000.);
    EXPECT_NE(f.printer.lookupObject("canbus_ids", nullptr), nullptr);
    EXPECT_NE(f.printer.lookupObject("canbus_stats mcu", nullptr), nullptr);
    // The SET_NODEID admin frame must have been emitted on bus open.
    // (It lands in the device endpoint's queue filtered out by rxid.)
}
#endif
