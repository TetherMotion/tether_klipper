// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_master_respond.cpp
 * @brief Tests for the master 'respond' module (M118/RESPOND) and
 * 'gcode_button' module (press/release templates + QUERY_BUTTON),
 * ports of klippy/extras/respond.py and gcode_button.py.
 */

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

#include "tether/klipper/host/Buttons.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/GcodeButton.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMacro.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Respond.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;

namespace {

/// Minimal 'buttons' stand-in (same shape as the filament tests'):
/// captures the debounce registration so tests can inject edges.
class FakeButtons : public Buttons {
public:
    explicit FakeButtons(Printer* p = nullptr) : Buttons(p) {}

    void registerDebounceButton(const std::string& /*pin*/,
                                ButtonCallback callback,
                                ConfigWrapper& /*config*/) override
    {
        debounceCb_ = std::move(callback);
    }
    void registerButtons(const std::vector<std::string>& /*pins*/,
                         ButtonCallback callback) override
    {
        buttonsCb_ = std::move(callback);
    }
    void registerButtonPush(const std::string& /*pin*/,
                            ButtonPushCallback callback) override
    {
        pushCb_ = std::move(callback);
    }
    void registerDebounceAdcButton(const std::string& /*pin*/,
                                   double, double, double,
                                   ButtonCallback callback,
                                   ConfigWrapper& /*config*/) override
    {
        adcDebounceCb_ = std::move(callback);
    }
    void registerAdcButton(const std::string& /*pin*/,
                           double, double, double,
                           ButtonCallback callback) override
    {
        adcCb_ = std::move(callback);
    }
    void registerAdcButtonPush(const std::string& /*pin*/,
                               double, double, double,
                               ButtonPushCallback callback) override
    {
        adcPushCb_ = std::move(callback);
    }
    void registerRotaryEncoder(
        const std::string&, const std::string&, RotaryStepCallback cw,
        RotaryStepCallback ccw, int) override
    {
        cwCb_ = std::move(cw);
        ccwCb_ = std::move(ccw);
    }

    ButtonCallback debounceCb_;
    ButtonCallback buttonsCb_;
    ButtonPushCallback pushCb_;
    ButtonCallback adcDebounceCb_;
    ButtonCallback adcCb_;
    ButtonPushCallback adcPushCb_;
    RotaryStepCallback cwCb_;
    RotaryStepCallback ccwCb_;
};

/// Minimal printer: gcode dispatch + optional buttons object; modules
/// registered per-test. No MCU — these modules are pure host-side.
struct Fixture {
    Fixture()
    {
        printer = std::make_unique<Printer>(reactor, args);
        printer->addObject("pins", std::make_shared<PrinterPins>());
        printer->addObject("gcode",
                           std::make_shared<GcodeDispatch>(*printer));
        gcode = dynamic_cast<GcodeDispatch*>(
            printer->lookupObject("gcode", nullptr).get());
        gcode->registerOutputHandler(
            [this](const std::string& m) { output += m; });
    }

    void pump(double seconds = 0.05)
    {
        const double deadline = reactor.monotonic() + seconds;
        while (reactor.monotonic() < deadline)
            reactor.pause(reactor.monotonic() + 0.02);
    }

    std::shared_ptr<PrinterObject> loadSection(
        const std::string& cfgText, const std::string& section)
    {
        ConfigFile fc =
            ConfigFileReader::buildFileconfig(cfgText, "test.cfg");
        auto tracking = std::make_shared<ConfigAccessTracking>();
        ConfigWrapper root(printer.get(), &fc, tracking, "printer");
        return printer->loadObject(root, section);
    }

    void send(const std::string& cmd)
    {
        gcode->processCommands({cmd}, false);
        pump();
    }

    std::string output;
    Reactor reactor;
    StartArgs args;
    std::unique_ptr<Printer> printer;
    GcodeDispatch* gcode = nullptr;
};

} // namespace

// ---------------------------------------------------------------------------
// respond — M118 / RESPOND
// ---------------------------------------------------------------------------

TEST(Respond, M118EchoesRawParams)
{
    Fixture f;
    registerRespondModule(f.printer->moduleRegistry());
    ASSERT_NE(f.loadSection("[respond]\n", "respond"), nullptr);

    f.send("M118 hello world");
    EXPECT_NE(f.output.find("echo: hello world"), std::string::npos)
        << "output was: " << f.output;
}

TEST(Respond, RespondTypesAndPrefix)
{
    Fixture f;
    registerRespondModule(f.printer->moduleRegistry());
    ASSERT_NE(f.loadSection("[respond]\n", "respond"), nullptr);

    f.send("RESPOND MSG=hi");
    EXPECT_NE(f.output.find("echo: hi"), std::string::npos)
        << "output was: " << f.output;

    f.send("RESPOND TYPE=command MSG=hi");
    EXPECT_NE(f.output.find("// hi"), std::string::npos)
        << "output was: " << f.output;

    f.send("RESPOND TYPE=error MSG=hi");
    EXPECT_NE(f.output.find("!! hi"), std::string::npos)
        << "output was: " << f.output;

    // echo_no_space concatenates prefix and message.
    f.send("RESPOND TYPE=echo_no_space MSG=hi");
    EXPECT_NE(f.output.find("echo:hi"), std::string::npos)
        << "output was: " << f.output;

    // PREFIX overrides the type-derived prefix.
    f.send("RESPOND TYPE=command PREFIX=>> MSG=hi");
    EXPECT_NE(f.output.find(">> hi"), std::string::npos)
        << "output was: " << f.output;
}

TEST(Respond, InvalidTypeIsCommandError)
{
    Fixture f;
    registerRespondModule(f.printer->moduleRegistry());
    ASSERT_NE(f.loadSection("[respond]\n", "respond"), nullptr);

    // need_ack=True keeps the command error on the respond channel
    // instead of rethrowing through processCommands.
    f.gcode->processCommands({"RESPOND TYPE=bogus MSG=hi"}, true);
    f.pump();
    EXPECT_NE(f.output.find("!! RESPOND TYPE 'bogus' is invalid"),
              std::string::npos)
        << "output was: " << f.output;
}

TEST(Respond, ConfiguredDefaultsApply)
{
    Fixture f;
    registerRespondModule(f.printer->moduleRegistry());
    ASSERT_NE(f.loadSection(
                  "[respond]\n"
                  "default_type = command\n"
                  "default_prefix = >>\n",
                  "respond"),
              nullptr);

    f.send("RESPOND MSG=hi");
    EXPECT_NE(f.output.find(">> hi"), std::string::npos)
        << "output was: " << f.output;
    f.send("M118 raw text");
    EXPECT_NE(f.output.find(">> raw text"), std::string::npos)
        << "output was: " << f.output;
}

// ---------------------------------------------------------------------------
// gcode_button
// ---------------------------------------------------------------------------

TEST(GcodeButton, PressAndReleaseRunTemplates)
{
    Fixture f;
    registerGcodeMacroModule(f.printer->moduleRegistry());
    registerRespondModule(f.printer->moduleRegistry());
    registerGcodeButtonModule(f.printer->moduleRegistry());

    auto fakeButtons = std::make_shared<FakeButtons>(f.printer.get());
    f.printer->addObject("buttons", fakeButtons);

    // [respond] must be loaded for RESPOND to exist inside templates.
    ASSERT_NE(f.loadSection("[respond]\n", "respond"), nullptr);
    ASSERT_NE(f.loadSection(
                  "[gcode_button testbtn]\n"
                  "pin = PA1\n"
                  "press_gcode = RESPOND MSG=PRESSED\n"
                  "release_gcode = RESPOND MSG=RELEASED\n",
                  "gcode_button testbtn"),
              nullptr);
    ASSERT_TRUE(static_cast<bool>(fakeButtons->debounceCb_));

    // QUERY_BUTTON is a ready-only command.
    f.printer->sendEvent("klippy:ready");
    f.pump(0.01);

    // QUERY_BUTTON reports RELEASED initially.
    f.send("QUERY_BUTTON BUTTON=testbtn");
    EXPECT_NE(f.output.find("testbtn: RELEASED"), std::string::npos)
        << "output was: " << f.output;

    // Press edge -> press_gcode template.
    f.output.clear();
    fakeButtons->debounceCb_(f.reactor.monotonic(), 1);
    f.pump(0.2);
    EXPECT_NE(f.output.find("echo: PRESSED"), std::string::npos)
        << "output was: " << f.output;

    // QUERY_BUTTON now reports PRESSED.
    f.output.clear();
    f.send("QUERY_BUTTON BUTTON=testbtn");
    EXPECT_NE(f.output.find("testbtn: PRESSED"), std::string::npos)
        << "output was: " << f.output;

    // Release edge -> release_gcode template.
    f.output.clear();
    fakeButtons->debounceCb_(f.reactor.monotonic(), 0);
    f.pump(0.2);
    EXPECT_NE(f.output.find("echo: RELEASED"), std::string::npos)
        << "output was: " << f.output;
}

TEST(GcodeButton, MissingPressGcodeIsConfigError)
{
    Fixture f;
    registerGcodeMacroModule(f.printer->moduleRegistry());
    registerGcodeButtonModule(f.printer->moduleRegistry());
    f.printer->addObject("buttons",
                         std::make_shared<FakeButtons>(f.printer.get()));

    EXPECT_THROW(
        f.loadSection("[gcode_button testbtn]\npin = PA1\n",
                      "gcode_button testbtn"),
        std::exception);
}
