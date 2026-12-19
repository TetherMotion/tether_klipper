/**
 * @file test_klipper_display.cpp
 * @brief Tests for the master display stack ported from upstream
 * display.py / LCD_chips.py / menu.py / menu_keys.py (KLIPPY-066):
 * LcdChip interface, PrinterLCD data-group rendering, SET_DISPLAY_GROUP
 * mux command, MenuManager/menu.cfg loading, and MenuKeys wiring
 * through the 'buttons' object.
 */

#include <gtest/gtest.h>

#include "tether/klipper/host/AllModules.hpp"
#include "tether/klipper/host/Buttons.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/DisplayModules.hpp"
#include "tether/klipper/host/DisplayStatus.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMacro.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/Reactor.hpp"

#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace tether::klipper::host {
namespace {

/// Advance the reactor's monotonic clock by dispatching real time.
void pump(Reactor& reactor, double seconds)
{
    reactor.pause(reactor.monotonic() + seconds);
}

// -- FakeLcdChip ---------------------------------------------------------------

/// Records every draw call so tests can verify screen updates reach the
/// chip without any hardware.
class FakeLcdChip : public LcdChip {
public:
    void init() override { ++initCount; }
    void flush() override { ++flushCount; }
    void clear() override { ++clearCount; }

    void writeText(int x, int y, const std::string& data) override
    {
        texts.emplace_back(x, y, data);
        ++drawCalls;
    }

    int writeGlyph(int x, int y,
                   const std::string& glyphName) override
    {
        glyphs.emplace_back(x, y, glyphName);
        ++drawCalls;
        // Unknown glyphs consume zero cells; everything else is 1 cell.
        return glyphWidths.count(glyphName) ? glyphWidths.at(glyphName) : 0;
    }

    void writeGraphics(int x, int y,
                       const std::vector<uint8_t>& data) override
    {
        graphics.emplace_back(x, y, data);
        ++drawCalls;
    }

    std::pair<int, int> getDimensions() const override { return dims; }

    void setGlyphs(
        const std::map<std::string, StatusMap>& g) override
    {
        // StatusValue is move-only — StatusMap cannot be copied, so
        // record only the extracted widths.
        glyphCount = g.size();
        for (const auto& [name, props] : g) {
            auto it = props.items.find("width");
            if (it != props.items.end() &&
                std::holds_alternative<int64_t>(it->second.data))
                glyphWidths[name] =
                    static_cast<int>(std::get<int64_t>(it->second.data));
        }
    }

    std::pair<int, int> dims{20, 4};
    int initCount = 0;
    int flushCount = 0;
    int clearCount = 0;
    int drawCalls = 0;
    std::vector<std::tuple<int, int, std::string>> texts;
    std::vector<std::tuple<int, int, std::string>> glyphs;
    std::vector<std::tuple<int, int, std::vector<uint8_t>>> graphics;
    size_t glyphCount = 0;
    std::map<std::string, int> glyphWidths;
};

// -- FakeButtons ---------------------------------------------------------------

/// Minimal 'buttons' stand-in: captures the registrations MenuKeys makes
/// so the test can inject encoder/button events without an MCU.
class FakeButtons : public Buttons {
public:
    explicit FakeButtons(Printer* p = nullptr) : Buttons(p) {}

    void registerDebounceButton(const std::string& /*pin*/,
                                ButtonCallback callback,
                                ConfigWrapper& /*config*/) override
    {
        debounceCb_ = std::move(callback);
    }
    void registerButtons(const std::vector<std::string>& pins,
                         ButtonCallback callback) override
    {
        for (const auto& p : pins)
            buttonsCbs_[p] = callback;
    }
    void registerButtonPush(const std::string& pin,
                            ButtonPushCallback callback) override
    {
        pushCbs_[pin] = std::move(callback);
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
        const std::string& pin1, const std::string& pin2,
        RotaryStepCallback cw, RotaryStepCallback ccw, int steps) override
    {
        encoderPins_ = {pin1, pin2};
        encoderSteps_ = steps;
        cwCb_ = std::move(cw);
        ccwCb_ = std::move(ccw);
    }

    ButtonCallback debounceCb_;
    ButtonCallback adcDebounceCb_;
    ButtonCallback adcCb_;
    ButtonPushCallback adcPushCb_;
    ButtonCallback buttonsCb_;
    std::map<std::string, ButtonCallback> buttonsCbs_;
    std::map<std::string, ButtonPushCallback> pushCbs_;
    RotaryStepCallback cwCb_;
    RotaryStepCallback ccwCb_;
    std::pair<std::string, std::string> encoderPins_;
    int encoderSteps_ = 0;
};

/// Minimal stand-in for upstream's always-loaded idle_timeout default
/// module (toolhead.add_printer_objects loads it unconditionally).
/// menu.cfg enable templates do unguarded `printer.idle_timeout.state`
/// access, which raises UndefinedError upstream when the object is
/// missing — exactly what the real jinja2cpp port does.
class StubIdleTimeout : public PrinterObject {
public:
    explicit StubIdleTimeout(Printer* p) : PrinterObject(p) {}
    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double /*eventtime*/) override
    {
        StatusMap st;
        st.items["state"] = statusString("Ready");
        return st;
    }
};

// -- Fixture -------------------------------------------------------------------

struct Fixture {
    Reactor reactor;
    StartArgs args;
    Printer printer;
    std::deque<ConfigFile> configs;
    std::vector<std::string> output;
    FakeButtons* buttons = nullptr;

    Fixture()
        : printer(reactor, args)
    {
        printer.addObject("gcode",
                          std::make_shared<GcodeDispatch>(printer));
        auto& reg = printer.moduleRegistry();
        registerGcodeMacroModule(reg);
        registerDisplayStatusModule(reg);
        registerDisplayModules(reg);
        auto fake = std::make_shared<FakeButtons>(&printer);
        buttons = fake.get();
        printer.addObject("buttons", std::move(fake));
        auto* gcode = dynamic_cast<GcodeDispatch*>(
            printer.lookupObject("gcode", nullptr).get());
        gcode->registerOutputHandler(
            [this](const std::string& m) { output.push_back(m); });
    }

    /// Parse cfgText into a stable ConfigFile and return a root wrapper.
    /// The file is kept alive in `configs`.
    std::pair<ConfigFile*, std::shared_ptr<ConfigAccessTracking>>
    makeConfig(const std::string& cfgText)
    {
        configs.push_back(
            ConfigFileReader::buildFileconfig(cfgText, "test.cfg"));
        ConfigFile* fc = &configs.back();
        return {fc, std::make_shared<ConfigAccessTracking>()};
    }

    /// Build a PrinterLCD on the '[display]' section with a fake chip.
    /// Returns the LCD; `chip` receives the fake instance.
    std::shared_ptr<PrinterLCD> makeLcd(const std::string& cfgText,
                                        FakeLcdChip** chipOut)
    {
        auto [fc, tracking] = makeConfig(cfgText);
        ConfigWrapper root(&printer, fc, tracking, "printer");
        ConfigWrapper section = root.getSection("display");
        auto chip = std::make_unique<FakeLcdChip>();
        *chipOut = chip.get();
        return std::make_shared<PrinterLCD>(section, std::move(chip));
    }
};

MenuManager* menuOf(Printer& printer)
{
    auto obj = printer.lookupObject("menu", nullptr);
    return dynamic_cast<MenuManager*>(obj.get());
}

// -- Tests ---------------------------------------------------------------------

TEST(KlipperDisplayModules, DisplayModuleRegistered)
{
    ModuleRegistry registry;
    registerAllKlipperModules(registry);
    EXPECT_NE(registry.find("display"), nullptr);
}

TEST(KlipperDisplay, PrinterLCDConstructsWithMenu)
{
    Fixture f;
    FakeLcdChip* chip = nullptr;
    auto lcd = f.makeLcd("[display]\n[display_status]\n", &chip);
    ASSERT_NE(lcd, nullptr);
    EXPECT_EQ(lcd->chipDimensions(), (std::pair<int, int>{20, 4}));
    // Bare '[display]' gets the upstream menu manager + 'menu' object.
    EXPECT_NE(lcd->menu(), nullptr);
    EXPECT_EQ(menuOf(f.printer), lcd->menu());
    EXPECT_FALSE(lcd->menu()->isRunning());
}

TEST(KlipperDisplay, KlippyReadyInitializesChipAndDraws)
{
    Fixture f;
    int menuInitEvents = 0;
    f.printer.registerEventHandler(
        "menu:init",
        [&](const EventArgs&) {
            ++menuInitEvents;
            return statusNull();
        });

    FakeLcdChip* chip = nullptr;
    auto lcd = f.makeLcd("[display]\n[display_status]\n", &chip);
    // MenuManager::setup sends the upstream 'menu:init' event.
    EXPECT_EQ(menuInitEvents, 1);

    f.printer.sendEvent("klippy:ready");
    pump(f.reactor, 0.8);

    EXPECT_EQ(chip->initCount, 1);
    EXPECT_GE(chip->flushCount, 1);
    // The default _default_20x4 display_data group rendered templates.
    EXPECT_GE(chip->drawCalls, 1);
    EXPECT_FALSE(chip->texts.empty());
}

TEST(KlipperDisplay, SetDisplayGroupMuxCommand)
{
    Fixture f;
    FakeLcdChip* chip = nullptr;
    auto lcd = f.makeLcd("[display]\n[display_status]\n", &chip);
    auto* gcode = dynamic_cast<GcodeDispatch*>(
        f.printer.lookupObject("gcode", nullptr).get());
    ASSERT_NE(gcode, nullptr);

    f.printer.sendEvent("klippy:ready");
    pump(f.reactor, 0.8);

    f.output.clear();
    gcode->processCommands(
        {"SET_DISPLAY_GROUP DISPLAY=display GROUP=_default_16x4"}, false);
    EXPECT_TRUE(f.output.empty()) << f.output.front();

    const int drawsBefore = chip->drawCalls;

    // Switch back via the generic (nullopt) mux entry.
    f.output.clear();
    gcode->processCommands({"SET_DISPLAY_GROUP GROUP=_default_20x4"},
                           false);
    EXPECT_TRUE(f.output.empty()) << f.output.front();
    pump(f.reactor, 0.8);
    EXPECT_GT(chip->drawCalls, drawsBefore - 1);

    // Unknown group -> upstream-style command error.  Upstream
    // _process_commands rethrows command errors when need_ack=False
    // after emitting the '!!' response (same as gcode.py).
    f.output.clear();
    try {
        gcode->processCommands({"SET_DISPLAY_GROUP GROUP=bogus_group"},
                               false);
        FAIL() << "expected CommandError";
    } catch (const CommandError&) {
    }
    ASSERT_FALSE(f.output.empty());
    EXPECT_NE(f.output.front().find("!!"), std::string::npos);
    EXPECT_NE(f.output.front().find("Unknown display_data group"),
              std::string::npos);
}

TEST(KlipperDisplay, MenuKeysDriveMenuNavigation)
{
    Fixture f;
    // menu.cfg __main enable templates access printer.idle_timeout
    // unguarded; upstream guarantees the object via toolhead's default
    // module list, so the fixture provides the equivalent stub.
    f.printer.addObject(
        "idle_timeout", std::make_shared<StubIdleTimeout>(&f.printer));
    FakeLcdChip* chip = nullptr;
    auto lcd = f.makeLcd(
        "[display]\n"
        "encoder_pins = PA1,PA2\n"
        "encoder_steps_per_detent = 4\n"
        "up_pin = PA3\n"
        "down_pin = PA4\n"
        "back_pin = PA5\n"
        "click_pin = PA6\n"
        "[display_status]\n",
        &chip);
    ASSERT_NE(lcd, nullptr);

    // MenuKeys registered encoder + button callbacks on 'buttons'.
    ASSERT_TRUE(static_cast<bool>(f.buttons->cwCb_));
    ASSERT_TRUE(static_cast<bool>(f.buttons->ccwCb_));
    ASSERT_EQ(f.buttons->encoderPins_,
              (std::pair<std::string, std::string>{"PA1", "PA2"}));
    EXPECT_EQ(f.buttons->encoderSteps_, 4);
    EXPECT_TRUE(static_cast<bool>(f.buttons->pushCbs_.count("PA3")));
    EXPECT_TRUE(static_cast<bool>(f.buttons->pushCbs_.count("PA4")));
    EXPECT_TRUE(static_cast<bool>(f.buttons->pushCbs_.count("PA5")));
    EXPECT_TRUE(static_cast<bool>(f.buttons->buttonsCbs_.count("PA6")));

    f.printer.sendEvent("klippy:ready");
    pump(f.reactor, 0.2);

    MenuManager* menu = menuOf(f.printer);
    ASSERT_NE(menu, nullptr);
    EXPECT_FALSE(menu->isRunning());

    // Upstream key_event: only click/long_click start the menu
    // (_click_callback -> begin).  Encoder keys are gated on
    // self.running, so a click must come first.
    auto clickIt = f.buttons->buttonsCbs_.find("PA6");
    ASSERT_NE(clickIt, f.buttons->buttonsCbs_.end());
    const double et = f.reactor.monotonic();
    clickIt->second(et, 1);        // press
    clickIt->second(et + 0.01, 0); // release -> 'click' key
    EXPECT_TRUE(menu->isRunning());

    // Encoder CW -> 'up' key -> navigates within the running menu.
    f.buttons->cwCb_(f.reactor.monotonic());
    EXPECT_TRUE(menu->isRunning());

    f.output.clear();
    pump(f.reactor, 1.5);
    EXPECT_GE(chip->drawCalls, 1);

    // Encoder CCW -> 'down' key (navigation within the menu).
    f.buttons->ccwCb_(f.reactor.monotonic());
    pump(f.reactor, 0.5);

    // Back button -> exits the menu back to the data group.
    auto backIt = f.buttons->pushCbs_.find("PA5");
    ASSERT_NE(backIt, f.buttons->pushCbs_.end());
    backIt->second(f.reactor.monotonic());
    pump(f.reactor, 0.5);
}

TEST(KlipperDisplay, MenuStatusReportsRunningState)
{
    Fixture f;
    FakeLcdChip* chip = nullptr;
    auto lcd = f.makeLcd("[display]\n[display_status]\n", &chip);
    MenuManager* menu = menuOf(f.printer);
    ASSERT_NE(menu, nullptr);

    StatusMap st = menu->getStatus(f.reactor.monotonic());
    // Upstream menu get_status: timeout/running/rows/cols.
    ASSERT_TRUE(st.items.count("running"));
    ASSERT_TRUE(st.items.count("rows"));
    ASSERT_TRUE(st.items.count("cols"));
    EXPECT_FALSE(std::get<bool>(st.items.at("running").data));
    EXPECT_EQ(std::get<int64_t>(st.items.at("rows").data), 4);
    EXPECT_EQ(std::get<int64_t>(st.items.at("cols").data), 20);
}

} // namespace
} // namespace tether::klipper::host
