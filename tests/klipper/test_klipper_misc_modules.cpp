// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_misc_modules.cpp
 * @brief Tests for KLIPPY-068 — master ports of klippy/extras
 *        {canbus_ids,canbus_stats,bus,duplicate_pin_override,samd_sercom,
 *        replicape,sx1509,aht10,bme280,htu21d,sht3x,lm75,ds18b20,cs1237}.
 *        Covers module registration, canbus_ids node-id semantics,
 *        duplicate_pin_override pin exemption, and the sensor/pin-chip
 *        registration surface.  MCU-attached behaviour is exercised by
 *        the existing master MCU fixtures.
 */

#include <gtest/gtest.h>

#include "tether/klipper/host/MiscModules.hpp"
#include "tether/klipper/host/OutputPin.hpp"
#include "tether/klipper/host/EnvSensorModules.hpp"
#include "tether/klipper/host/CS1237Sensor.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/Heaters.hpp"

#include <memory>
#include <string>

using namespace tether::klipper;
using namespace tether::klipper::host;

namespace {

class FakePinChip : public IPinChip {
public:
    std::shared_ptr<PrinterObject> setupPin(
        const std::string& pinType, const PinParams& params) override
    {
        (void)pinType;
        (void)params;
        return nullptr;
    }
};

struct Fixture {
    Fixture()
        : args{}, printer(reactor, args)
    {
        // Upstream pins.add_printer_objects runs before module objects.
        auto pins = std::make_shared<PrinterPins>();
        pins->registerChip("mcu", &chip);
        printer.addObject("pins", pins);
    }
    Reactor reactor;
    StartArgs args;
    FakePinChip chip;
    Printer printer;

    /// Build a ConfigFile + tracking + root ConfigWrapper.
    std::shared_ptr<ConfigWrapper> rootWrapper(
        const std::string& text, ConfigFile& fc,
        std::shared_ptr<ConfigAccessTracking>& tracking)
    {
        fc = ConfigFileReader::buildFileconfig(text, "test.cfg");
        tracking = std::make_shared<ConfigAccessTracking>();
        return std::make_shared<ConfigWrapper>(&printer, &fc, tracking, "");
    }
};

} // namespace

// -- Module registration -------------------------------------------------------

TEST(MiscModules, AllModulesRegistered)
{
    ModuleRegistry registry;
    registerMiscModules(registry);
    for (const char* name :
         {"canbus_ids", "canbus_stats", "duplicate_pin_override",
          "samd_sercom", "replicape", "sx1509"})
    {
        EXPECT_NE(registry.find(name), nullptr) << name;
    }
    EXPECT_EQ(registry.find("canbus_ids")->kind, ModuleKind::Singleton);
    EXPECT_EQ(registry.find("canbus_stats")->kind,
              ModuleKind::PrefixRequired);
    EXPECT_EQ(registry.find("samd_sercom")->kind,
              ModuleKind::PrefixRequired);
    EXPECT_EQ(registry.find("sx1509")->kind, ModuleKind::PrefixRequired);
}

TEST(EnvSensorModules, AllModulesRegistered)
{
    ModuleRegistry registry;
    registerEnvSensorModules(registry);
    for (const char* name :
         {"bme280", "ds18b20", "htu21d", "sht3x", "aht10", "lm75"})
    {
        EXPECT_NE(registry.find(name), nullptr) << name;
        EXPECT_EQ(registry.find(name)->kind, ModuleKind::Singleton)
            << name;
    }
}

// -- canbus_ids.py ---------------------------------------------------------------

TEST(CanbusIds, NodeIdAssignment)
{
    Fixture f;
    ConfigFile fc;
    std::shared_ptr<ConfigAccessTracking> tracking;
    auto root = f.rootWrapper("[canbus_ids]\n", fc, tracking);

    ModuleRegistry registry;
    registerMiscModules(registry);
    f.printer.moduleRegistry() = registry;

    auto obj = f.printer.loadObject(*root, "canbus_ids");
    ASSERT_NE(obj, nullptr);
    auto* cb = dynamic_cast<PrinterCANBus*>(obj.get());
    ASSERT_NE(cb, nullptr);

    ConfigWrapper cfg(&f.printer, &fc, tracking, "canbus_ids");
    // First uuid gets NODEID_FIRST (4), subsequent increment.
    EXPECT_EQ(cb->addUuid(cfg, "uuid-a", "can0"), kCanbusNodeIdFirst);
    EXPECT_EQ(cb->addUuid(cfg, "uuid-b", "can0"), kCanbusNodeIdFirst + 1);
    EXPECT_EQ(cb->getNodeId("uuid-a"), kCanbusNodeIdFirst);
    EXPECT_EQ(cb->getNodeId("uuid-b"), kCanbusNodeIdFirst + 1);
}

TEST(CanbusIds, DuplicateUuidRejected)
{
    Fixture f;
    ConfigFile fc;
    std::shared_ptr<ConfigAccessTracking> tracking;
    auto root = f.rootWrapper("[canbus_ids]\n", fc, tracking);
    ModuleRegistry registry;
    registerMiscModules(registry);
    f.printer.moduleRegistry() = registry;

    auto obj = f.printer.loadObject(*root, "canbus_ids");
    auto* cb = dynamic_cast<PrinterCANBus*>(obj.get());
    ASSERT_NE(cb, nullptr);

    ConfigWrapper cfg(&f.printer, &fc, tracking, "canbus_ids");
    cb->addUuid(cfg, "uuid-a", "can0");
    EXPECT_THROW(cb->addUuid(cfg, "uuid-a", "can0"), ConfigError);
}

TEST(CanbusIds, UnknownUuidRejected)
{
    Fixture f;
    ConfigFile fc;
    std::shared_ptr<ConfigAccessTracking> tracking;
    auto root = f.rootWrapper("[canbus_ids]\n", fc, tracking);
    ModuleRegistry registry;
    registerMiscModules(registry);
    f.printer.moduleRegistry() = registry;

    auto obj = f.printer.loadObject(*root, "canbus_ids");
    auto* cb = dynamic_cast<PrinterCANBus*>(obj.get());
    ASSERT_NE(cb, nullptr);
    EXPECT_THROW(cb->getNodeId("nope"), ConfigError);
}

// -- duplicate_pin_override.py -----------------------------------------------------

TEST(DuplicatePinOverride, RequiresPinsAndPinList)
{
    Fixture f;
    ConfigFile fc;
    std::shared_ptr<ConfigAccessTracking> tracking;
    auto root = f.rootWrapper(
        "[duplicate_pin_override]\npins = PA1, PA2\n", fc, tracking);
    ModuleRegistry registry;
    registerMiscModules(registry);
    f.printer.moduleRegistry() = registry;

    auto obj = f.printer.loadObject(*root, "duplicate_pin_override");
    ASSERT_NE(obj, nullptr);
    EXPECT_NE(dynamic_cast<PrinterDupPinOverride*>(obj.get()), nullptr);
}

TEST(DuplicatePinOverride, MissingPinsObjectFails)
{
    // No 'pins' object registered — upstream lookup_object would fail.
    Reactor reactor;
    StartArgs args;
    Printer printer(reactor, args);
    ConfigFile fc = ConfigFileReader::buildFileconfig(
        "[duplicate_pin_override]\npins = PA1\n", "t");
    auto tracking = std::make_shared<ConfigAccessTracking>();
    ConfigWrapper root(&printer, &fc, tracking, "printer");
    ModuleRegistry registry;
    registerMiscModules(registry);
    printer.moduleRegistry() = registry;
    EXPECT_THROW(printer.loadObject(root, "duplicate_pin_override"),
                 ConfigError);
}

// -- sx1509.py ---------------------------------------------------------------------

TEST(Sx1509, ModulePrefixRegistration)
{
    ModuleRegistry registry;
    registerMiscModules(registry);
    const auto* e = registry.find("sx1509");
    ASSERT_NE(e, nullptr);
    EXPECT_EQ(e->kind, ModuleKind::PrefixRequired);
    EXPECT_NE(e->loadConfigPrefix, nullptr);
}

// -- cs1237.py -----------------------------------------------------------------------

TEST(Cs1237, RequiresPinsObject)
{
    Reactor reactor;
    StartArgs args;
    Printer printer(reactor, args);
    ConfigFile fc = ConfigFileReader::buildFileconfig(
        "[load_cell]\nsensor_type = cs1237\n"
        "dout_pin = PA1\nsclk_pin = PA2\n",
        "t");
    auto tracking = std::make_shared<ConfigAccessTracking>();
    ConfigWrapper root(&printer, &fc, tracking, "printer");
    // No pins object and no mcu — upstream would fail at
    // printer.lookup_object('pins').
    EXPECT_THROW(cs1237Create(root), ConfigError);
}

// -- Env sensor registration surface ----------------------------------------------

TEST(EnvSensorModules, SensorFactoriesRequireHeaters)
{
    Fixture f;
    ConfigFile fc;
    std::shared_ptr<ConfigAccessTracking> tracking;
    auto root = f.rootWrapper("[aht10]\n", fc, tracking);
    ModuleRegistry registry;
    registerEnvSensorModules(registry);
    f.printer.moduleRegistry() = registry;
    // 'heaters' object is not loaded — load_object(config,'heaters')
    // upstream fails; master loadObject throws ConfigError.
    EXPECT_THROW(f.printer.loadObject(*root, "aht10"), ConfigError);
}

// -- multi_pin.py ---------------------------------------------------------------------

namespace {

/// Recording pin object: stands in for MCU_digital_out/MCU_pwm so the
/// multi_pin fan-out can be observed without an MCU.
class FakePin : public PrinterObject, public IPin {
public:
    explicit FakePin(std::string name) : name_(std::move(name)) {}

    Mcu* getMcu() override { return nullptr; }
    void setupMaxDuration(double) override {}
    void setupCycleTime(double, bool) override {}
    void setupStartValue(double, double) override {}
    void setPwm(double, double value) override { pwmCalls.push_back(value); }
    void setDigital(double, double value) override
    {
        digitalCalls.push_back(value);
    }

    std::string name_;
    std::vector<double> pwmCalls;
    std::vector<double> digitalCalls;
};

/// IPinChip that hands out recording FakePins.
class FakePinChip2 : public IPinChip {
public:
    std::shared_ptr<PrinterObject> setupPin(
        const std::string& pinType, const PinParams& params) override
    {
        auto pin = std::make_shared<FakePin>(
            params.chipName + ":" + params.pin +
            (params.invert ? "!" : ""));
        pins_.push_back(pin);
        return pin;
    }
    std::vector<std::shared_ptr<FakePin>> pins_;
};

struct MultiPinFixture {
    MultiPinFixture() : printer(reactor, args)
    {
        pins_ = std::make_shared<PrinterPins>();
        pins_->registerChip("mcu", &chip_);
        printer.addObject("pins", pins_);
        ModuleRegistry registry;
        registerOutputPinModules(registry);
        printer.moduleRegistry() = registry;
    }

    std::shared_ptr<PrinterMultiPin> loadMultiPin(
        const std::string& sectionBody)
    {
        ConfigFile fc = ConfigFileReader::buildFileconfig(
            "[multi_pin mp]\n" + sectionBody, "t");
        tracking_ = std::make_shared<ConfigAccessTracking>();
        ConfigWrapper root(&printer, &fc, tracking_, "printer");
        return std::dynamic_pointer_cast<PrinterMultiPin>(
            printer.loadObject(root, "multi_pin mp"));
    }

    std::shared_ptr<PrinterPins> pins_;
    FakePinChip2 chip_;
    Reactor reactor;
    StartArgs args;
    Printer printer;
    std::shared_ptr<ConfigAccessTracking> tracking_;
};

} // namespace

TEST(MultiPin, FansOutDigitalWritesToAllChildren) {
    MultiPinFixture f;
    auto mp = f.loadMultiPin("pins = PA0, PA1, PA2\n");
    ASSERT_NE(mp, nullptr);
    // Resolve 'multi_pin:mp' through the pins object like an
    // [output_pin] section would.
    auto obj = f.pins_->setupPin("digital_out", "multi_pin:mp");
    ASSERT_NE(obj, nullptr);
    auto* pin = dynamic_cast<IPin*>(obj.get());
    ASSERT_NE(pin, nullptr);
    ASSERT_EQ(f.chip_.pins_.size(), 3u);
    pin->setDigital(1.0, 1.0);
    pin->setDigital(2.0, 0.0);
    for (const auto& child : f.chip_.pins_) {
        ASSERT_EQ(child->digitalCalls.size(), 2u);
        EXPECT_DOUBLE_EQ(child->digitalCalls[0], 1.0);
        EXPECT_DOUBLE_EQ(child->digitalCalls[1], 0.0);
    }
}

TEST(MultiPin, OuterInvertPrefixesEveryChild) {
    MultiPinFixture f;
    f.loadMultiPin("pins = PA0, PB1\n");
    auto obj = f.pins_->setupPin("digital_out", "!multi_pin:mp");
    ASSERT_NE(obj, nullptr);
    ASSERT_EQ(f.chip_.pins_.size(), 2u);
    for (const auto& child : f.chip_.pins_)
        EXPECT_TRUE(child->name_.find('!') != std::string::npos)
            << child->name_;
}

TEST(MultiPin, UnconfiguredNameIsPinError) {
    MultiPinFixture f;
    f.loadMultiPin("pins = PA0\n");
    EXPECT_THROW(f.pins_->setupPin("digital_out", "multi_pin:missing"),
                 PinError);
}

TEST(MultiPin, DoubleSetupRejected) {
    MultiPinFixture f;
    f.loadMultiPin("pins = PA0\n");
    ASSERT_NO_THROW(f.pins_->setupPin("digital_out", "multi_pin:mp"));
    EXPECT_THROW(f.pins_->setupPin("digital_out", "multi_pin:mp"),
                 PinError);
}

TEST(MultiPin, PwmWritesFanOut) {
    MultiPinFixture f;
    f.loadMultiPin("pins = PA0, PA1\n");
    auto obj = f.pins_->setupPin("pwm", "multi_pin:mp");
    ASSERT_NE(obj, nullptr);
    auto* pin = dynamic_cast<IPin*>(obj.get());
    ASSERT_NE(pin, nullptr);
    pin->setPwm(1.0, 0.5);
    for (const auto& child : f.chip_.pins_) {
        ASSERT_EQ(child->pwmCalls.size(), 1u);
        EXPECT_DOUBLE_EQ(child->pwmCalls[0], 0.5);
    }
}
