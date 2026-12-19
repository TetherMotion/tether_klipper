// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_master_pins.cpp
 * @brief Tests for KLIPPY-020 — pins.py / board_pins.py port.
 */

#include <gtest/gtest.h>

#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Reactor.hpp"

using namespace tether::klipper::host;

namespace {

class DummyPinObject : public PrinterObject {
public:
    explicit DummyPinObject(std::string name = {}) : name_(std::move(name)) {}
private:
    std::string name_;
};

class FakeChip : public IPinChip {
public:
    std::shared_ptr<PrinterObject> setupPin(
        const std::string& pinType, const PinParams& params) override
    {
        lastType = pinType;
        lastParams = params;
        return std::make_shared<DummyPinObject>(pinType);
    }
    std::string lastType;
    PinParams lastParams;
};

struct Fixture {
    Fixture() : printer(reactor, args)
    {
        printer.addObject("pins", std::make_shared<PrinterPins>());
        pinsObj = printer.lookupObject("pins");
        pins = static_cast<PrinterPins*>(pinsObj.get());
    }
    Reactor reactor;
    StartArgs args;
    Printer printer;
    FakeChip chip;
    std::shared_ptr<PrinterObject> pinsObj;
    PrinterPins* pins;
};

} // namespace

// -- parse_pin -----------------------------------------------------------------

TEST(PinsParse, DefaultsToMcuChip) {
    Fixture f;
    f.pins->registerChip("mcu", &f.chip);
    auto p = f.pins->parsePin("PC5");
    EXPECT_EQ(p.chipName, "mcu");
    EXPECT_EQ(p.pin, "PC5");
    EXPECT_EQ(p.invert, 0);
    EXPECT_EQ(p.pullup, 0);
    EXPECT_EQ(p.chip, &f.chip);
}

TEST(PinsParse, NamedChipAndWhitespace) {
    Fixture f;
    f.pins->registerChip("mcu", &f.chip);
    f.pins->registerChip("mcu2", &f.chip);
    auto p = f.pins->parsePin("  mcu2 : PB1  ");
    EXPECT_EQ(p.chipName, "mcu2");
    EXPECT_EQ(p.pin, "PB1");
}

TEST(PinsParse, PullupAndInvertRequireFlags) {
    Fixture f;
    f.pins->registerChip("mcu", &f.chip);
    // Without flags the prefix chars end up in the pin name -> invalid.
    EXPECT_THROW(f.pins->parsePin("^PC5"), PinError);
    EXPECT_THROW(f.pins->parsePin("!PC5"), PinError);

    auto p = f.pins->parsePin("^!PC5", true, true);
    EXPECT_EQ(p.pullup, 1);
    EXPECT_EQ(p.invert, 1);
    EXPECT_EQ(p.pin, "PC5");

    auto p2 = f.pins->parsePin("~PC5", false, true);
    EXPECT_EQ(p2.pullup, -1);
}

TEST(PinsParse, UnknownChipAndBadPin) {
    Fixture f;
    f.pins->registerChip("mcu", &f.chip);
    EXPECT_THROW(f.pins->parsePin("bogus:PC5"), PinError);
    EXPECT_THROW(f.pins->parsePin("PC:5"), PinError);   // ':' inside pin
    EXPECT_THROW(f.pins->parsePin("PC 5"), PinError);   // whitespace
    EXPECT_THROW(f.pins->parsePin("P^C5", false, true), PinError);
}

TEST(PinsParse, RegisterChipDuplicateAndStrip) {
    Fixture f;
    f.pins->registerChip("  mcu  ", &f.chip);
    EXPECT_THROW(f.pins->registerChip("mcu", &f.chip), PinError);
    // Stripped name is the registered name.
    EXPECT_EQ(f.pins->parsePin("mcu:PA0").chipName, "mcu");
}

// -- lookup_pin sharing ---------------------------------------------------------

TEST(PinsLookup, UnsharedSecondUseFails) {
    Fixture f;
    f.pins->registerChip("mcu", &f.chip);
    f.pins->lookupPin("PA0");
    EXPECT_THROW(f.pins->lookupPin("PA0"), PinError);
}

TEST(PinsLookup, SameShareTypeSharesParams) {
    Fixture f;
    f.pins->registerChip("mcu", &f.chip);
    auto a = f.pins->lookupPin("^PA0", false, true, "endstop");
    auto b = f.pins->lookupPin("^PA0", false, true, "endstop");
    // Second lookup returns the FIRST user's params.
    EXPECT_EQ(b.pullup, a.pullup);
    EXPECT_EQ(b.pullup, 1);
    EXPECT_EQ(b.shareType, "endstop");
}

TEST(PinsLookup, DifferentShareTypeFails) {
    Fixture f;
    f.pins->registerChip("mcu", &f.chip);
    f.pins->lookupPin("PA0", false, true, "endstop");
    EXPECT_THROW(f.pins->lookupPin("PA0", false, true, "pwm"), PinError);
}

TEST(PinsLookup, PolarityMismatchFails) {
    Fixture f;
    f.pins->registerChip("mcu", &f.chip);
    f.pins->lookupPin("^PA0", false, true, "endstop");
    EXPECT_THROW(f.pins->lookupPin("PA0", false, true, "endstop"), PinError);
}

TEST(PinsLookup, MultiUseExempt) {
    Fixture f;
    f.pins->registerChip("mcu", &f.chip);
    f.pins->lookupPin("PA0");
    f.pins->allowMultiUsePin("PA0");
    EXPECT_NO_THROW(f.pins->lookupPin("PA0"));
}

TEST(PinsLookup, ResetPinSharing) {
    Fixture f;
    f.pins->registerChip("mcu", &f.chip);
    auto p = f.pins->lookupPin("PA0");
    f.pins->resetPinSharing(p);
    EXPECT_NO_THROW(f.pins->lookupPin("PA0"));
}

// -- setup_pin ------------------------------------------------------------------

TEST(PinsSetup, PinTypeCapabilityFlags) {
    Fixture f;
    f.pins->registerChip("mcu", &f.chip);
    // endstop: invert+pullup allowed
    f.pins->setupPin("endstop", "^!PA0");
    EXPECT_EQ(f.chip.lastType, "endstop");
    EXPECT_EQ(f.chip.lastParams.pullup, 1);
    EXPECT_EQ(f.chip.lastParams.invert, 1);

    Fixture g;
    g.pins->registerChip("mcu", &g.chip);
    // digital_out: invert yes, pullup no
    g.pins->setupPin("digital_out", "!PA1");
    EXPECT_EQ(g.chip.lastParams.invert, 1);
    EXPECT_THROW(g.pins->setupPin("digital_out", "^PA1"), PinError);

    Fixture h;
    h.pins->registerChip("mcu", &h.chip);
    // pwm: invert yes, pullup no
    h.pins->setupPin("pwm", "!PA2");
    EXPECT_EQ(h.chip.lastParams.invert, 1);
    EXPECT_THROW(h.pins->setupPin("pwm", "^PA2"), PinError);

    Fixture i;
    i.pins->registerChip("mcu", &i.chip);
    // adc: neither allowed
    EXPECT_THROW(i.pins->setupPin("adc", "!PA3"), PinError);
    EXPECT_THROW(i.pins->setupPin("adc", "^PA3"), PinError);
}

// -- PinResolver -----------------------------------------------------------------

TEST(PinResolver, AliasAndUpdateCommand) {
    PinResolver r;
    r.aliasPin("PA0_alias", "PA0");
    EXPECT_EQ(r.updateCommand("endstop_pin pin=PA0_alias"),
              "endstop_pin pin=PA0");
    // '_pin=' prefix variant
    EXPECT_EQ(r.updateCommand("mcu endstop_pin=PA0_alias x=1"),
              "mcu endstop_pin=PA0 x=1");
}

TEST(PinResolver, ReserveBlocksCommandUse) {
    PinResolver r;
    r.reservePin("PA0", "endstop");
    EXPECT_THROW(r.updateCommand("x pin=PA0"), PinError);
    // reserve_pin does not block aliasing the name itself.
    EXPECT_NO_THROW(r.aliasPin("foo", "PA1"));
}

TEST(PinResolver, AliasChainRepoint) {
    PinResolver r;
    r.aliasPin("a", "PA0");
    r.aliasPin("b", "a");       // b resolves through a -> PA0
    r.aliasPin("c", "b");
    EXPECT_EQ(r.updateCommand("x pin=c"), "x pin=PA0");
}

TEST(PinResolver, ConflictingAliasFails) {
    PinResolver r;
    r.aliasPin("a", "PA0");
    EXPECT_THROW(r.aliasPin("a", "PA1"), PinError);
    // Bad chars are checked on the alias TARGET (pin), not the alias name.
    EXPECT_THROW(r.aliasPin("ok_alias", "P^0"), PinError);
    EXPECT_THROW(r.aliasPin("ok2", "P:0"), PinError);
}

TEST(PinResolver, AliasForDifferentNameFails) {
    PinResolver r;
    r.aliasPin("a", "PA0");
    // 'pin=a' resolves to PA0; 'pin=PA0' is a different name -> error
    // (upstream active_pins tracks first-seen alias name per pin_id).
    r.updateCommand("x pin=a");
    EXPECT_THROW(r.updateCommand("x pin=PA0"), PinError);
}

TEST(PinResolver, NoValidateSkipsAliasCheck) {
    PinResolver r(false);
    r.aliasPin("a", "PA0");
    r.updateCommand("x pin=a");
    EXPECT_NO_THROW(r.updateCommand("x pin=PA0"));
}

// -- board_pins ------------------------------------------------------------------

TEST(BoardPins, AliasesApplyToResolvers) {
    Fixture f;
    f.pins->registerChip("mcu", &f.chip);
    f.pins->registerChip("mcu2", &f.chip);

    ConfigFile fc = ConfigFileReader::buildFileconfig(
        "[board_pins]\n"
        "mcu = mcu, mcu2\n"
        "aliases = EN_PIN=PA0, DIAG=PC1\n"
        "aliases_mcu2 = EXTRA=PB2\n",
        "t");
    auto tracking = std::make_shared<ConfigAccessTracking>();
    ConfigWrapper bound(&f.printer, &fc, tracking, "board_pins");
    PrinterBoardAliases aliases(bound);

    // Both resolvers got all aliases.
    EXPECT_EQ(f.pins->getPinResolver("mcu").updateCommand("x pin=EN_PIN"),
              "x pin=PA0");
    EXPECT_EQ(f.pins->getPinResolver("mcu2").updateCommand("x pin=EXTRA"),
              "x pin=PB2");
}

TEST(BoardPins, ReservedPinRejected) {
    Fixture f;
    f.pins->registerChip("mcu", &f.chip);
    ConfigFile fc = ConfigFileReader::buildFileconfig(
        "[board_pins]\n"
        "aliases = ENDSTOP1=<PA0>\n",
        "t");
    auto tracking = std::make_shared<ConfigAccessTracking>();
    ConfigWrapper bound(&f.printer, &fc, tracking, "board_pins");
    PrinterBoardAliases aliases(bound);
    (void)aliases;

    // Upstream reserve_pin(name='ENDSTOP1', reserve_name='<PA0>'): the
    // '<...>' value marks `name` as reserved, so commands referencing
    // pin=ENDSTOP1 are rejected.
    EXPECT_THROW(f.pins->getPinResolver("mcu").updateCommand(
                     "x pin=ENDSTOP1"),
                 PinError);
}

TEST(BoardPins, McuOptionSelectsResolvers) {
    Fixture f;
    f.pins->registerChip("mcu", &f.chip);
    f.pins->registerChip("mcu_bbt", &f.chip);
    ConfigFile fc = ConfigFileReader::buildFileconfig(
        "[board_pins]\n"
        "mcu = mcu_bbt\n"
        "aliases = X=PA9\n",
        "t");
    auto tracking = std::make_shared<ConfigAccessTracking>();
    ConfigWrapper bound(&f.printer, &fc, tracking, "board_pins");
    PrinterBoardAliases aliases(bound);
    (void)aliases;

    // Only mcu_bbt's resolver got the alias; 'mcu' resolver is untouched.
    EXPECT_EQ(f.pins->getPinResolver("mcu_bbt").updateCommand("x pin=X"),
              "x pin=PA9");
    EXPECT_EQ(f.pins->getPinResolver("mcu").updateCommand("x pin=X"),
              "x pin=X");
}
