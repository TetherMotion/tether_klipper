// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_led.cpp
 * @brief Tests for KLIPPY-066 — master ports of the upstream LED modules
 *        (led.py LEDHelper/PrinterPWMLED, neopixel.py, dotstar.py,
 *        pca9533.py, pca9632.py @ ce7002b).
 */

#include <gtest/gtest.h>

#include "tether/klipper/host/LedModules.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMacro.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuClockSync.hpp"
#include "tether/klipper/host/McuSerial.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/Errors.hpp"

#include "tether/klipper/transport/LoopbackTransport.hpp"
#include "tether/klipper/config/KlipperConfig.hpp"
#include "tether/klipper/config/StandardCommands.hpp"
#include "tether/klipper/device/KlipperDevice.hpp"
#include "tether/klipper/protocol/CommandTable.hpp"

#include <memory>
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

/// Decode a %*s wire param to bytes.
std::vector<uint8_t> paramBytes(const protocol::ParamValue& p)
{
    return p.bytes;
}

struct Fixture {
    Fixture(const std::string& extraSections = "",
            const StartArgs& startArgs = {})
        : args(startArgs)
    {
        printer.addObject("pins", std::make_shared<PrinterPins>());
        printer.addObject("gcode",
                          std::make_shared<GcodeDispatch>(printer));
        registerGcodeMacroModule(printer.moduleRegistry());
        registerLedModules(printer.moduleRegistry());

        config::KlipperConfig cfg;
        // LED module wire formats — registered before
        // withStandardCommands so sendCommandLine's first-name-match
        // resolves the upstream formats.  (StandardCommands'
        // "config_neopixel oid=%c pin=%u chain_count=%hu" predates the
        // upstream data_size/bit_max_ticks/reset_min_ticks format.)
        cfg.addCommand(
                "config_neopixel oid=%c pin=%u data_size=%hu"
                " bit_max_ticks=%u reset_min_ticks=%u")
           .addCommand("neopixel_update oid=%c pos=%hu data=%*s")
           .addCommand("neopixel_send oid=%c")
           .addResponse("neopixel_result oid=%c success=%c")
           // Tether's McuPwm emits the upstream klippy printf-style
           // config string with the pin NAME (%s), not the firmware
           // DECL %u form — register it before withStandardCommands so
           // first-name-match resolves it.
           .addCommand("config_pwm_out oid=%c pin=%s cycle_ticks=%u"
                       " value=%u default_value=%u max_duration=%u")
           // New-style split I2C commands (not in ce7002b firmware;
           // exercises the fire-and-forget i2c_write path and avoids
           // the unrelated legacy i2c_transfer response decode).
           .addCommand("i2c_write oid=%c data=%*s")
           .addCommand("i2c_read oid=%c reg=%*s read_len=%u")
           .addResponse("i2c_read_response oid=%c response=%*s");
        config::withStandardCommands(cfg, 180000000);
        cfg.addResponse("shutdown static_string_id=%s clock=%u")
           .addResponse("is_shutdown static_string_id=%s clock=%u")
           .addResponse("starting");
        dict_ = cfg.build();

        std::string text =
            "[mcu]\nserial = /tmp/klipper_led_test\n" + extraSections;
        fileconfig_ =
            ConfigFileReader::buildFileconfig(text, "test.cfg");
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
        dev_ = std::make_unique<device::KlipperDevice>(devT_, dict_, dcfg);
        dev_->start();

        mcuConfig_ = std::make_unique<ConfigWrapper>(
            &printer, &fileconfig_, tracking_, "mcu");

        // Firmware-side LED traffic capture + default responders.
        dev_->onCommand("neopixel_send oid=%c",
                        [this](const std::vector<protocol::ParamValue>& p) {
                            neopixelSends.push_back(p);
                            dev_->sendResponse(
                                "neopixel_result oid=%c success=%c",
                                {p[0], intParam(1)});
                        });
        dev_->onCommand("neopixel_update oid=%c pos=%hu data=%*s",
                        [this](const std::vector<protocol::ParamValue>&
                                  p) {
                            neopixelUpdates.push_back(p);
                        });
        dev_->onCommand("i2c_write oid=%c data=%*s",
                        [this](const std::vector<protocol::ParamValue>&
                                  p) {
                            i2cWrites.push_back(p);
                        });
        dev_->onCommand("spi_send oid=%c data=%*s",
                        [this](const std::vector<protocol::ParamValue>&
                                  p) {
                            spiSends.push_back(p);
                        });
        dev_->onCommand("queue_pwm_out oid=%c clock=%u value=%hu",
                        [this](const std::vector<protocol::ParamValue>&
                                  p) {
                            pwmOuts.push_back(p);
                        });
        // Tether's McuPwm emits the upstream klippy printf-style config
        // string with the pin NAME (%s), not the firmware DECL %u form.
        dev_->onCommand(
            "config_pwm_out oid=%c pin=%s cycle_ticks=%u value=%u"
            " default_value=%u max_duration=%u",
            [this](const std::vector<protocol::ParamValue>& p) {
                pwmConfigs.push_back(p);
            });
        dev_->onCommand(
            "config_neopixel oid=%c pin=%u data_size=%hu"
            " bit_max_ticks=%u reset_min_ticks=%u",
            [this](const std::vector<protocol::ParamValue>& p) {
                neopixelConfigs.push_back(p);
            });
    }

    void syncDeviceClock(double dt)
    {
        dev_->advanceClock(static_cast<uint32_t>(
            dt * static_cast<double>(dev_->clock().frequency())));
    }

    template <typename Pred>
    bool pumpUntil(Pred pred, int maxIter = 600)
    {
        for (int i = 0; i < maxIter; ++i) {
            dev_->pump();
            if (mcu_)
                mcu_->serial().pump();
            const double t0 = reactor.monotonic();
            reactor.pause(reactor.monotonic() + 0.001);
            syncDeviceClock(reactor.monotonic() - t0);
            if (pred())
                return true;
        }
        return pred();
    }

    void advance(double seconds)
    {
        const double end = reactor.monotonic() + seconds;
        while (reactor.monotonic() < end) {
            dev_->pump();
            if (mcu_)
                mcu_->serial().pump();
            const double t0 = reactor.monotonic();
            reactor.pause(std::min(end, reactor.monotonic() + 0.001));
            syncDeviceClock(reactor.monotonic() - t0);
        }
    }

    /// Identify + clocksync the MCU (upstream connectMcu equivalent).
    void connectMcu()
    {
        sync_ = std::make_shared<McuClockSync>(reactor);
        mcu_ = std::make_shared<Mcu>(*mcuConfig_, sync_, hostT_);
        printer.addObject("mcu", mcu_);
        mcu_->connectMcu();
        ASSERT_TRUE(pumpUntil([this] {
            return mcu_->serial().isConnected() &&
                   sync_->estFreq() != 0.;
        }));
    }

    /// Load a module section through the module registry.
    std::shared_ptr<PrinterObject> load(const std::string& section)
    {
        ConfigWrapper root(&printer, &fileconfig_, tracking_, "printer");
        return printer.loadObject(root, section);
    }

    /// Drive klippy:connect so the MCU config exchange runs, then let
    /// post-init connect traffic (initial LED frames) flush.
    void connectPrinter()
    {
        printer.sendEvent("klippy:connect");
        ASSERT_TRUE(pumpUntil(
            [this] { return dev_->isConfigFinalized(); }));
        advance(0.4);
        printer.sendEvent("klippy:ready");
        advance(0.1);
    }

    GcodeDispatch* gcode()
    {
        return dynamic_cast<GcodeDispatch*>(
            printer.lookupObject("gcode", nullptr).get());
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
    std::shared_ptr<transport::LoopbackTransport> hostT_, devT_;
    std::unique_ptr<device::KlipperDevice> dev_;

    std::shared_ptr<McuClockSync> sync_;
    std::shared_ptr<Mcu> mcu_;

    // Firmware-side captures.
    std::vector<std::vector<protocol::ParamValue>> neopixelUpdates,
        neopixelSends, neopixelConfigs, i2cWrites, spiSends, pwmOuts,
        pwmConfigs;
};

// Extract the StatusMap 'color_data' list for assertions.
const StatusList* colorData(const StatusMap& st)
{
    auto it = st.items.find("color_data");
    if (it == st.items.end())
        return nullptr;
    const auto* lst =
        std::get_if<std::unique_ptr<StatusList>>(&it->second.data);
    return lst ? lst->get() : nullptr;
}

} // namespace

// ===========================================================================
// Module registration
// ===========================================================================

TEST(KlipperLedModules, AllModulesRegistered)
{
    ModuleRegistry registry;
    registerLedModules(registry);
    for (const char* name :
         {"led", "neopixel", "dotstar", "pca9533", "pca9632"})
    {
        const auto* e = registry.find(name);
        ASSERT_NE(e, nullptr) << name;
        EXPECT_EQ(e->kind, ModuleKind::PrefixRequired) << name;
        EXPECT_NE(e->loadConfigPrefix, nullptr) << name;
    }
}

// ===========================================================================
// led.py — PrinterPWMLED ([led <name>])
// ===========================================================================

TEST(KlipperLedPwm, RequiresAtLeastOnePin)
{
    Fixture f("[led lamp1]\n");
    f.connectMcu();
    EXPECT_THROW(f.load("led lamp1"), ConfigError);
}

TEST(KlipperLedPwm, SetLedUpdatesPwmPins)
{
    // hardware_pwm=True selects the MCU_pwm hardware path
    // (config_pwm_out/queue_pwm_out); the default False is upstream's
    // software-PWM path (config_digital_out/set_digital_out_pwm_cycle).
    Fixture f("[led lamp1]\n"
              "red_pin = PA1\n"
              "green_pin = PA2\n"
              "blue_pin = PA3\n"
              "hardware_pwm = True\n"
              "initial_RED = 0.5\n");
    f.connectMcu();
    auto obj = f.load("led lamp1");
    ASSERT_NE(obj, nullptr);
    auto* led = dynamic_cast<PrinterPwmLed*>(obj.get());
    ASSERT_NE(led, nullptr);
    f.connectPrinter();

    // initial_RED=0.5 -> config_pwm_out start values were queued and
    // the initial transmit ran (need_transmit starts false, so no
    // runtime pwm update is expected until SET_LED).
    EXPECT_FALSE(f.pwmConfigs.empty());

    auto* gc = f.gcode();
    ASSERT_NE(gc, nullptr);
    const size_t before = f.pwmOuts.size();
    gc->processCommands({"SET_LED LED=lamp1 RED=1 GREEN=0.25 SYNC=0"},
                        false);
    // check_transmit posts a reactor callback.
    f.advance(0.3);

    // red + green changed -> two queue_pwm_out updates.
    ASSERT_EQ(f.pwmOuts.size(), before + 2);

    StatusMap st = led->getStatus(f.reactor.monotonic());
    const StatusList* cd = colorData(st);
    ASSERT_NE(cd, nullptr);
    ASSERT_EQ(cd->items.size(), 1u);
    const auto& color =
        std::get<std::unique_ptr<StatusList>>(cd->items[0].data);
    ASSERT_EQ(color->items.size(), 4u);
    EXPECT_DOUBLE_EQ(std::get<double>(color->items[0].data), 1.0);
    EXPECT_DOUBLE_EQ(std::get<double>(color->items[1].data), 0.25);
}

TEST(KlipperLedPwm, SetLedIndexAndTransmit)
{
    // Two LEDs share the helper? No — [led] is always 1 LED; INDEX is
    // only meaningful for chain_count>1 modules.  Here INDEX=2 must be
    // rejected (maxval=led_count=1): upstream gcmd.get_int raises a
    // command error, _process_commands emits '!!' and rethrows when
    // need_ack=False.
    Fixture f("[led lamp1]\nred_pin = PA1\n");
    f.connectMcu();
    f.load("led lamp1");
    f.connectPrinter();

    std::vector<std::string> output;
    f.gcode()->registerOutputHandler(
        [&output](const std::string& m) { output.push_back(m); });
    try {
        f.gcode()->processCommands(
            {"SET_LED LED=lamp1 INDEX=2 RED=1 SYNC=0"}, false);
        FAIL() << "expected CommandError";
    } catch (const CommandError&) {
    }
    bool sawError = false;
    for (const auto& m : output)
        if (m.find("Error") != std::string::npos)
            sawError = true;
    EXPECT_TRUE(sawError);
}

TEST(KlipperLedPwmSync, SyncWithoutToolheadReportsError)
{
    Fixture f("[led lamp1]\nred_pin = PA1\n");
    f.connectMcu();
    f.load("led lamp1");
    f.connectPrinter();

    std::vector<std::string> output;
    f.gcode()->registerOutputHandler(
        [&output](const std::string& m) { output.push_back(m); });
    // SYNC=1 requires a toolhead object (none loaded here).  Upstream
    // _process_commands rethrows command errors when need_ack=False.
    try {
        f.gcode()->processCommands({"SET_LED LED=lamp1 RED=1 SYNC=1"},
                                   false);
        FAIL() << "expected CommandError";
    } catch (const CommandError& e) {
        EXPECT_NE(std::string(e.what()).find("toolhead"), std::string::npos);
    }
    bool sawError = false;
    for (const auto& m : output)
        if (m.find("toolhead") != std::string::npos)
            sawError = true;
    EXPECT_TRUE(sawError);
}

// ===========================================================================
// neopixel.py — PrinterNeoPixel ([neopixel <name>])
// ===========================================================================

TEST(KlipperNeopixel, ConfigAndInitialTransmit)
{
    Fixture f("[neopixel strip1]\n"
              "pin = PA2\n"
              "chain_count = 2\n"
              "color_order = GRB,GRBW\n"
              "initial_RED = 1.\n");
    f.connectMcu();
    auto obj = f.load("neopixel strip1");
    ASSERT_NE(obj, nullptr);
    f.connectPrinter();

    // config_neopixel: oid=?, pin=PA2->2, data_size=7 (3+4), ticks.
    ASSERT_EQ(f.neopixelConfigs.size(), 1u);
    EXPECT_EQ(f.neopixelConfigs[0][1].integer, 2); // pin PA2
    EXPECT_EQ(f.neopixelConfigs[0][2].integer, 7); // data_size

    // Initial send_data: old = new^1 -> all bytes differ -> updates +
    // send query with success=1.
    EXPECT_FALSE(f.neopixelUpdates.empty());
    EXPECT_FALSE(f.neopixelSends.empty());
}

TEST(KlipperNeopixel, SetLedDiffTransmit)
{
    Fixture f("[neopixel strip1]\n"
              "pin = PA2\n"
              "chain_count = 1\n"
              "initial_RED = 0.\n");
    f.connectMcu();
    auto obj = f.load("neopixel strip1");
    ASSERT_NE(obj, nullptr);
    f.connectPrinter();

    const size_t updatesBefore = f.neopixelUpdates.size();
    const size_t sendsBefore = f.neopixelSends.size();

    f.gcode()->processCommands(
        {"SET_LED LED=strip1 RED=1 GREEN=0.5 SYNC=0"}, false);
    // BG-priority traffic releases after ~0.1s; allow margin.
    ASSERT_TRUE(f.pumpUntil(
        [&] {
            return f.neopixelUpdates.size() > updatesBefore &&
                   f.neopixelSends.size() > sendsBefore;
        },
        2000));

    // Upstream send_data only transmits CHANGED framebuffer bytes:
    // blue stays 0 (unchanged from the all-zero initial frame), so the
    // GRB diff batches positions 0..1 into a single 2-byte update.
    // GRB order: byte0=green(0.5->128), byte1=red(1->255).
    ASSERT_FALSE(f.neopixelUpdates.empty());
    const auto& last = f.neopixelUpdates.back();
    ASSERT_EQ(last.size(), 3u);
    const auto bytes = paramBytes(last[2]);
    ASSERT_EQ(bytes.size(), 2u);
    EXPECT_EQ(bytes[0], 128); // green
    EXPECT_EQ(bytes[1], 255); // red
}

TEST(KlipperNeopixel, ColorOrderValidation)
{
    // Mismatched chain_count (2 entries for chain_count=3).
    {
        Fixture f("[neopixel bad1]\npin = PA2\nchain_count = 3\n"
                  "color_order = GRB,RGB\n");
        f.connectMcu();
        EXPECT_THROW(f.load("neopixel bad1"), ConfigError);
    }
    // Invalid color order.
    {
        Fixture f("[neopixel bad2]\npin = PA2\n"
                  "color_order = RGG\n");
        f.connectMcu();
        EXPECT_THROW(f.load("neopixel bad2"), ConfigError);
    }
}

// ===========================================================================
// dotstar.py — PrinterDotstar ([dotstar <name>])
// ===========================================================================

TEST(KlipperDotstar, ConnectAndSetLed)
{
    Fixture f("[dotstar strip1]\n"
              "data_pin = PA3\n"
              "clock_pin = PA4\n"
              "chain_count = 1\n"
              "initial_RED = 1.\n");
    f.connectMcu();
    auto obj = f.load("dotstar strip1");
    ASSERT_NE(obj, nullptr);
    f.connectPrinter();

    // handle_connect -> update_leds sends (1+2)*4=12 bytes -> one
    // spi_send chunk (< 20 bytes).
    ASSERT_EQ(f.spiSends.size(), 1u);
    const auto bytes = paramBytes(f.spiSends[0][1]);
    ASSERT_EQ(bytes.size(), 12u);
    // Frame: 4 leading zero bytes, then [0xff, B, G, R] per pixel
    // starting at index (i+1)*4, then 4x 0xff tail.  red=1 -> R byte
    // (index 7) = 255, tail all 0xff.
    EXPECT_EQ(bytes[0], 0);
    EXPECT_EQ(bytes[4], 255);  // pixel marker 0xff
    EXPECT_EQ(bytes[7], 255);  // red
    EXPECT_EQ(bytes[8], 255);  // tail marker start
    EXPECT_EQ(bytes[11], 255);

    const size_t before = f.spiSends.size();
    f.gcode()->processCommands(
        {"SET_LED LED=strip1 RED=0 GREEN=1 SYNC=0"}, false);
    f.advance(0.3);
    EXPECT_GT(f.spiSends.size(), before);
}

TEST(KlipperDotstar, PinsMustShareMcu)
{
    // Only one mcu exists; use the same pin for both — valid.  A
    // config-level mismatch can't be expressed with one MCU, so test
    // the happy path implicitly above; here verify missing pin errors.
    Fixture f("[dotstar bad1]\ndata_pin = PA3\n");
    f.connectMcu();
    EXPECT_THROW(f.load("dotstar bad1"), ConfigError);
}

// ===========================================================================
// pca9533.py — PCA9533 ([pca9533 <name>])
// ===========================================================================

TEST(KlipperPca9533, ConnectWritesRegisters)
{
    Fixture f("[pca9533 led1]\n"
              "i2c_address = 98\n"
              "initial_RED = 1.\n");
    f.connectMcu();
    auto obj = f.load("pca9533 led1");
    ASSERT_NE(obj, nullptr);
    f.connectPrinter();

    // handle_connect: PWM0=0b010/85, PWM1=0b100/170, then PLS0 color.
    ASSERT_GE(f.i2cWrites.size(), 3u);
    EXPECT_EQ(f.i2cWrites[0][1].bytes[0], 0b010);
    EXPECT_EQ(f.i2cWrites[0][1].bytes[1], 85);
    EXPECT_EQ(f.i2cWrites[1][1].bytes[0], 0b100);
    EXPECT_EQ(f.i2cWrites[1][1].bytes[1], 170);
    EXPECT_EQ(f.i2cWrites[2][1].bytes[0], 0b101);
    // red=1 -> int(1*4)=4 -> rmap[4]=1 -> ls0 bit0..1 = 1.
    EXPECT_EQ(f.i2cWrites[2][1].bytes[1], 1);
}

TEST(KlipperPca9533, SetLedUpdatesPls0)
{
    Fixture f("[pca9533 led1]\ninitial_RED = 0.\n");
    f.connectMcu();
    f.load("pca9533 led1");
    f.connectPrinter();

    const size_t before = f.i2cWrites.size();
    f.gcode()->processCommands(
        {"SET_LED LED=led1 RED=1 GREEN=1 SYNC=0"}, false);
    f.advance(0.3);
    ASSERT_GT(f.i2cWrites.size(), before);
    const auto& last = f.i2cWrites.back();
    ASSERT_EQ(last[1].bytes.size(), 2u);
    EXPECT_EQ(last[1].bytes[0], 0b101);
    // red=1->rmap 1, green=1->rmap 1 -> (1<<2)|1 = 5.
    EXPECT_EQ(last[1].bytes[1], 5);
}

// ===========================================================================
// pca9632.py — PCA9632 ([pca9632 <name>])
// ===========================================================================

TEST(KlipperPca9632, ConnectWritesModeAndColor)
{
    Fixture f("[pca9632 led1]\n"
              "color_order = RGBW\n"
              "initial_RED = 1.\n");
    f.connectMcu();
    auto obj = f.load("pca9632 led1");
    ASSERT_NE(obj, nullptr);
    f.connectPrinter();

    // handle_connect: MODE1=0x00, MODE2=0x15, PWM0-3, LEDOUT.
    ASSERT_GE(f.i2cWrites.size(), 6u);
    EXPECT_EQ(f.i2cWrites[0][1].bytes[0], 0x00);
    EXPECT_EQ(f.i2cWrites[0][1].bytes[1], 0x00);
    EXPECT_EQ(f.i2cWrites[1][1].bytes[0], 0x01);
    EXPECT_EQ(f.i2cWrites[1][1].bytes[1], 0x15);
    // PWM0 (reg 0x02) = red = 255.
    EXPECT_EQ(f.i2cWrites[2][1].bytes[0], 0x02);
    EXPECT_EQ(f.i2cWrites[2][1].bytes[1], 255);
    // LEDOUT (reg 0x08): only LED0 lit -> 0x02 << 0 = 0x02.
    const auto& last = f.i2cWrites.back();
    EXPECT_EQ(last[1].bytes[0], 0x08);
    EXPECT_EQ(last[1].bytes[1], 0x02);
}

TEST(KlipperPca9632, ColorOrderMapping)
{
    // color_order=WRGB maps PWM0<-W? No: color_map[i] = "RGBW".index
    // of color_order[i]; PWMk gets color[color_map[k]].
    // WRGB -> color_map = [3,0,1,2]: PWM0<-white,PWM1<-red,PWM2<-green,
    // PWM3<-blue.
    Fixture f("[pca9632 led1]\n"
              "color_order = WRGB\n"
              "initial_RED = 1.\n");
    f.connectMcu();
    f.load("pca9632 led1");
    f.connectPrinter();

    // Find the PWM1 write (reg 0x03) — should carry red=255.
    bool found = false;
    for (const auto& w : f.i2cWrites) {
        if (w[1].bytes.size() == 2 && w[1].bytes[0] == 0x03 &&
            w[1].bytes[1] == 255)
            found = true;
    }
    EXPECT_TRUE(found);
}

TEST(KlipperPca9632Validation, InvalidColorOrder)
{
    Fixture f("[pca9632 bad1]\ncolor_order = RGB\n");
    f.connectMcu();
    EXPECT_THROW(f.load("pca9632 bad1"), ConfigError);
}

// ===========================================================================
// led.py — LEDHelper shared behavior (via [neopixel] single LED)
// ===========================================================================

TEST(KlipperLedHelper, SetLedTemplateRenders)
{
    Fixture f("[display_template solid_red]\n"
              "text: 1,0,0,1\n"
              "[neopixel strip1]\n"
              "pin = PA2\n"
              "chain_count = 1\n");
    f.connectMcu();
    auto obj = f.load("neopixel strip1");
    ASSERT_NE(obj, nullptr);
    f.connectPrinter();

    const size_t before = f.neopixelUpdates.size();
    f.gcode()->processCommands(
        {"SET_LED_TEMPLATE LED=strip1 TEMPLATE=solid_red SYNC=0"}, false);
    // Template evaluator renders every 0.5s; pump past one period plus
    // the BG-priority release delay.
    ASSERT_TRUE(f.pumpUntil(
        [&] { return f.neopixelUpdates.size() > before; }, 4000));

    const auto& last = f.neopixelUpdates.back();
    // Upstream send_data transmits only changed framebuffer bytes.  After
    // the initial all-black frame, GRB red is framebuffer byte 1, so the
    // update is a one-byte diff at pos=1.
    EXPECT_EQ(last[1].integer, 1);
    const auto bytes = paramBytes(last[2]);
    ASSERT_EQ(bytes.size(), 1u);
    EXPECT_EQ(bytes[0], 255);
}

TEST(KlipperLedHelper, SetLedMuxUnknownNameReportsError)
{
    Fixture f("[neopixel strip1]\n"
              "pin = PA2\n"
              "chain_count = 1\n");
    f.connectMcu();
    f.load("neopixel strip1");
    f.connectPrinter();

    std::vector<std::string> output;
    f.gcode()->registerOutputHandler(
        [&output](const std::string& m) { output.push_back(m); });
    // Upstream _process_commands rethrows command errors when
    // need_ack=False after emitting the !! response.
    try {
        f.gcode()->processCommands({"SET_LED LED=nosuch RED=1 SYNC=0"},
                                   false);
        FAIL() << "expected CommandError";
    } catch (const CommandError& e) {
        EXPECT_NE(std::string(e.what()).find("not valid for LED"),
                  std::string::npos);
    }
    bool sawError = false;
    for (const auto& m : output)
        if (m.find("not valid for LED") != std::string::npos)
            sawError = true;
    EXPECT_TRUE(sawError);
}
