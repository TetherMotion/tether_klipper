/**
 * @file test_klipper_master_printer.cpp
 * @brief Tests for the master Printer object registry, module loading,
 * events, and lifecycle (KLIPPY-005).
 */

#include <gtest/gtest.h>

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/Reactor.hpp"

#include <filesystem>
#include <fstream>
#include <memory>
#include <string>

namespace tether::klipper::host {
namespace {

using tether::klipper::host::ConfigError;

class DummyObject : public PrinterObject {
public:
    explicit DummyObject(Printer* p = nullptr) : PrinterObject(p) {}
};

class StatusObject : public PrinterObject {
public:
    StatusObject(Printer* p, const std::string& tag) : PrinterObject(p), tag_(tag) {}
    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double) override
    {
        StatusMap m;
        m.items["tag"] = statusString(tag_);
        return m;
    }
private:
    std::string tag_;
};

struct Fixture {
    explicit Fixture(std::string configFile = "")
        : args{.configFile = std::move(configFile)}, printer(reactor, args)
    {
    }
    Reactor reactor;
    StartArgs args;
    Printer printer;
};

// -- Object registry ---------------------------------------------------------------

TEST(PrinterObjects, AddAndLookup) {
    Fixture f;
    auto obj = std::make_shared<DummyObject>(&f.printer);
    f.printer.addObject("toolhead", obj);
    EXPECT_EQ(f.printer.lookupObject("toolhead"), obj);
    EXPECT_EQ(f.printer.lookupObject("missing", nullptr), nullptr);
    EXPECT_THROW(f.printer.lookupObject("missing"), ConfigError);
}

TEST(PrinterObjects, DuplicateNameIsConfigError) {
    Fixture f;
    f.printer.addObject("a", std::make_shared<DummyObject>());
    EXPECT_THROW(f.printer.addObject("a", std::make_shared<DummyObject>()),
                 ConfigError);
}

TEST(PrinterObjects, LookupObjectsPrefixAndOrder) {
    Fixture f;
    f.printer.addObject("mcu", std::make_shared<DummyObject>());
    f.printer.addObject("mcu tmc", std::make_shared<DummyObject>());
    f.printer.addObject("mcu spi", std::make_shared<DummyObject>());
    f.printer.addObject("other", std::make_shared<DummyObject>());

    auto all = f.printer.lookupObjects("");
    ASSERT_EQ(all.size(), 4u);
    EXPECT_EQ(all[0].first, "mcu");

    auto mcu = f.printer.lookupObjects("mcu");
    ASSERT_EQ(mcu.size(), 3u);
    // Bare 'mcu' comes first, then 'mcu *' in registration order.
    EXPECT_EQ(mcu[0].first, "mcu");
    EXPECT_EQ(mcu[1].first, "mcu tmc");
    EXPECT_EQ(mcu[2].first, "mcu spi");

    auto other = f.printer.lookupObjects("other");
    ASSERT_EQ(other.size(), 1u);
    EXPECT_EQ(other[0].first, "other");
}

// -- Module loading --------------------------------------------------------------------

TEST(PrinterModules, SingletonModuleLoad) {
    Fixture f;
    ConfigFile fc = ConfigFileReader::buildFileconfig("[bed_mesh]\nx=1\n", "t");
    auto tracking = std::make_shared<ConfigAccessTracking>();
    ConfigWrapper config(nullptr, &fc, tracking, "printer");

    f.printer.moduleRegistry().registerModule(
        "bed_mesh", ModuleKind::Singleton,
        [](ConfigWrapper& sec) {
            return std::make_shared<DummyObject>(sec.getPrinter());
        });

    auto obj = f.printer.loadObject(config, "bed_mesh");
    ASSERT_NE(obj, nullptr);
    // Second load returns the same object.
    EXPECT_EQ(f.printer.loadObject(config, "bed_mesh"), obj);
}

TEST(PrinterModules, PrefixModuleLoad) {
    Fixture f;
    ConfigFile fc = ConfigFileReader::buildFileconfig(
        "[output_pin fan]\npin = PA1\n", "t");
    auto tracking = std::make_shared<ConfigAccessTracking>();
    ConfigWrapper config(nullptr, &fc, tracking, "printer");

    // Register both factories; prefix used for suffixed section.
    f.printer.moduleRegistry().registerModule(
        "output_pin", ModuleKind::PrefixRequired,
        ModuleRegistry::Factory{},
        [](ConfigWrapper& sec) {
            EXPECT_EQ(sec.getName(), "output_pin fan");
            return std::make_shared<DummyObject>();
        });

    auto obj = f.printer.loadObject(config, "output_pin fan");
    ASSERT_NE(obj, nullptr);
    // Bare 'output_pin' has no load_config -> error (no fallback).
    EXPECT_THROW(f.printer.loadObject(config, "output_pin"), ConfigError);
}

TEST(PrinterModules, MissingModuleDefaultAndError) {
    Fixture f;
    ConfigFile fc = ConfigFileReader::buildFileconfig("[nosuch x]\n", "t");
    auto tracking = std::make_shared<ConfigAccessTracking>();
    ConfigWrapper config(nullptr, &fc, tracking, "printer");

    EXPECT_THROW(f.printer.loadObject(config, "nosuch x"), ConfigError);
    // default=None -> nullptr, no throw.
    EXPECT_EQ(f.printer.loadObject(config, "nosuch x", nullptr), nullptr);
    auto sentinel = std::make_shared<DummyObject>();
    EXPECT_EQ(f.printer.loadObject(config, "nosuch x", sentinel), sentinel);
}

TEST(PrinterModules, RecursiveLoadIsControlledError) {
    Fixture f;
    ConfigFile fc = ConfigFileReader::buildFileconfig("[loop a]\n", "t");
    auto tracking = std::make_shared<ConfigAccessTracking>();
    ConfigWrapper config(nullptr, &fc, tracking, "printer");

    f.printer.moduleRegistry().registerModule(
        "loop", ModuleKind::PrefixRequired, ModuleRegistry::Factory{},
        [&](ConfigWrapper& sec) {
            // Factory recursively loads the same section.
            return f.printer.loadObject(config, "loop a");
        });
    EXPECT_THROW(f.printer.loadObject(config, "loop a"), ConfigError);
}

// -- Events ------------------------------------------------------------------------------

TEST(PrinterEvents, RegisterAndSend) {
    Fixture f;
    int calls = 0;
    std::string seen;
    f.printer.registerEventHandler(
        "test:event",
        [&](const EventArgs& args) -> StatusValue {
            ++calls;
            if (!args.empty() &&
                std::holds_alternative<std::string>(args[0].data))
                seen = std::get<std::string>(args[0].data);
            return statusNull();
        });
    EventArgs hello;
    hello.push_back(statusString("hello"));
    f.printer.sendEvent("test:event", hello);
    EXPECT_EQ(calls, 1);
    EXPECT_EQ(seen, "hello");
    f.printer.sendEvent("no:such:event");
    EXPECT_EQ(calls, 1);
}

// -- Lifecycle ------------------------------------------------------------------------------

TEST(PrinterLifecycle, InitialStateIsStartup) {
    Fixture f;
    auto [msg, cat] = f.printer.stateMessage();
    EXPECT_EQ(cat, "startup");
    EXPECT_FALSE(f.printer.isShutdown());
}

TEST(PrinterLifecycle, ShutdownSetsStateAndFiresEvents) {
    Fixture f;
    int shutdownCalls = 0, analyzeCalls = 0;
    std::string analyzeMsg;
    f.printer.registerEventHandler(
        "klippy:shutdown",
        [&](const EventArgs&) -> StatusValue {
            ++shutdownCalls;
            return statusNull();
        });
    f.printer.registerEventHandler(
        "klippy:analyze_shutdown",
        [&](const EventArgs& args) -> StatusValue {
            ++analyzeCalls;
            if (!args.empty() &&
                std::holds_alternative<std::string>(args[0].data))
                analyzeMsg = std::get<std::string>(args[0].data);
            return statusNull();
        });
    f.printer.invokeShutdown("test shutdown");
    EXPECT_TRUE(f.printer.isShutdown());
    EXPECT_EQ(shutdownCalls, 1);
    EXPECT_EQ(analyzeCalls, 1);
    EXPECT_EQ(analyzeMsg, "test shutdown");
    auto [msg, cat] = f.printer.stateMessage();
    EXPECT_EQ(cat, "shutdown");
    // Second invoke is a no-op.
    f.printer.invokeShutdown("again");
    EXPECT_EQ(shutdownCalls, 1);
}

TEST(PrinterLifecycle, RequestExitRecordsResultAndStops) {
    Fixture f;
    f.printer.requestExit(exit_reason::kExit);
    ASSERT_TRUE(f.printer.runResult().has_value());
    EXPECT_EQ(*f.printer.runResult(), "exit");
    // First result wins.
    f.printer.requestExit(exit_reason::kErrorExit);
    EXPECT_EQ(*f.printer.runResult(), "exit");
}

TEST(PrinterLifecycle, RolloverInfo) {
    Fixture f;
    std::vector<std::string> logs;
    f.printer.setLogSink([&](const std::string& m) { logs.push_back(m); });
    f.printer.setRolloverInfo("versions", "info-text", true);
    EXPECT_EQ(logs.size(), 1u);
    f.printer.setRolloverInfo("versions", std::nullopt, false);
    EXPECT_EQ(logs.size(), 1u);
}

// -- readConfig integration ---------------------------------------------------------------

TEST(PrinterReadConfig, LoadsSectionsThroughRegistry) {
    // Write a config file.
    auto dir = std::filesystem::temp_directory_path() /
               ("tether_printer_test_" + std::to_string(::getpid()));
    std::filesystem::create_directories(dir);
    auto cfg = dir / "printer.cfg";
    {
        std::ofstream out(cfg);
        out << "[mcu]\nserial = /tmp/tty\n\n"
               "[bed_mesh]\nresolution = 5\n";
    }

    Fixture f(cfg.string());
    int bedMeshLoads = 0;
    f.printer.moduleRegistry().registerModule(
        "bed_mesh", ModuleKind::Singleton,
        [&](ConfigWrapper& sec) {
            ++bedMeshLoads;
            EXPECT_EQ(sec.getName(), "bed_mesh");
            // Access the option so check_unused passes (upstream behavior).
            sec.getInt("resolution");
            return std::make_shared<DummyObject>(&f.printer);
        });
    f.printer.moduleRegistry().registerModule(
        "mcu", ModuleKind::Singleton,
        [](ConfigWrapper& sec) {
            sec.get("serial");
            return std::make_shared<DummyObject>();
        });

    f.printer.readConfig();

    EXPECT_EQ(bedMeshLoads, 1);
    // 'configfile' object exists.
    EXPECT_NE(f.printer.lookupObject("configfile", nullptr), nullptr);
    EXPECT_NE(f.printer.lookupObject("bed_mesh", nullptr), nullptr);
    EXPECT_NE(f.printer.lookupObject("mcu", nullptr), nullptr);

    std::filesystem::remove_all(dir);
}

TEST(PrinterReadConfig, UnknownModuleSectionFailsValidation) {
    // Upstream: load_object(..., None) skips unknown modules, but
    // check_unused_options then rejects the orphaned section.
    auto dir = std::filesystem::temp_directory_path() /
               ("tether_printer_test2_" + std::to_string(::getpid()));
    std::filesystem::create_directories(dir);
    auto cfg = dir / "printer.cfg";
    {
        std::ofstream out(cfg);
        out << "[mcu]\nserial = x\n[unknown_mod foo]\na=1\n";
    }
    Fixture f(cfg.string());
    f.printer.moduleRegistry().registerModule(
        "mcu", ModuleKind::Singleton,
        [](ConfigWrapper& sec) {
            sec.get("serial");
            return std::make_shared<DummyObject>();
        });
    EXPECT_THROW(f.printer.readConfig(), ConfigError);
    EXPECT_EQ(f.printer.lookupObject("unknown_mod foo", nullptr), nullptr);
    std::filesystem::remove_all(dir);
}

} // namespace
} // namespace tether::klipper::host
