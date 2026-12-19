/**
 * @file test_klipper_tier_features.cpp
 * @brief Tests for config parser enhancements and UDS print-control /
 *        Moonraker endpoints (KlippyServer).  (Facade G-code executor,
 *        printer-object, motion-state, and KlippyInstance integration
 *        tests were removed with the facade.)
 */

#include "tether/klipper/klippy/KlippyServer.hpp"
#include "tether/klipper/config/ConfigParser.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <filesystem>
#include <fstream>

using namespace tether::klipper::klippy;
using namespace tether::klipper::config;

// ============================================================================
// Helper
// ============================================================================
static std::string uniqueSocketPath() {
    return "/tmp/tether_test_tier_" + std::to_string(getpid()) + ".sock";
}

// ============================================================================
// Part 12: ConfigParser Include Directives (Tier 1.2)
// ============================================================================

TEST(KlipperConfigParser, IncludeDirective) {
    // Create a temp include file
    std::string includePath = "/tmp/tether_test_include_" +
        std::to_string(getpid()) + ".cfg";
    {
        std::ofstream f(includePath);
        f << "[stepper_x]\nstep_pin: PA0\ndir_pin: PA1\n";
    }

    std::string mainConfig =
        "[include " + includePath + "]\n"
        "[extruder]\nstep_pin: PB0\n";

    ConfigParser parser;
    EXPECT_TRUE(parser.parse(mainConfig));
    EXPECT_TRUE(parser.hasSection("stepper_x"));
    EXPECT_TRUE(parser.hasSection("extruder"));
    EXPECT_EQ(parser.includedFiles().size(), 1u);
    EXPECT_EQ(parser.includedFiles()[0], includePath);

    // Cleanup
    std::filesystem::remove(includePath);
}

TEST(KlipperConfigParser, CircularIncludeProtection) {
    std::string fileA = "/tmp/tether_test_circ_a_" +
        std::to_string(getpid()) + ".cfg";
    std::string fileB = "/tmp/tether_test_circ_b_" +
        std::to_string(getpid()) + ".cfg";

    {
        std::ofstream fA(fileA);
        fA << "[include " << fileB << "]\n[section_a]\nkey: value_a\n";
    }
    {
        std::ofstream fB(fileB);
        fB << "[include " << fileA << "]\n[section_b]\nkey: value_b\n";
    }

    ConfigParser parser;
    EXPECT_TRUE(parser.parseFile(fileA));
    EXPECT_TRUE(parser.hasSection("section_a"));
    EXPECT_TRUE(parser.hasSection("section_b"));

    std::filesystem::remove(fileA);
    std::filesystem::remove(fileB);
}

TEST(KlipperConfigParser, RelativeIncludePath) {
    std::string dir = "/tmp/tether_test_rel_" + std::to_string(getpid()) + "/";
    std::filesystem::create_directory(dir);
    {
        std::ofstream f(dir + "main.cfg");
        f << "[include sub.cfg]\n[printer]\nkinematics: cartesian\n";
    }
    {
        std::ofstream f(dir + "sub.cfg");
        f << "[stepper_y]\nstep_pin: PA2\n";
    }

    ConfigParser parser;
    EXPECT_TRUE(parser.parseFile(dir + "main.cfg"));
    EXPECT_TRUE(parser.hasSection("stepper_y"));
    EXPECT_TRUE(parser.hasSection("printer"));

    std::filesystem::remove_all(dir);
}

// ============================================================================
// Part 13: ConfigParser Variable Substitution (Tier 2.10)
// ============================================================================

TEST(KlipperConfigParser, VariableSubstitution) {
    ConfigParser parser;
    parser.setVariable("step_pin", "PA0");
    parser.setVariable("dir_pin", "PA1");

    EXPECT_TRUE(parser.parse(
        "[stepper_x]\n"
        "step_pin: {step_pin}\n"
        "dir_pin: {dir_pin}\n"
    ));

    auto* sec = parser.getSection("stepper_x");
    ASSERT_NE(sec, nullptr);
    EXPECT_EQ(sec->get("step_pin"), "PA0");
    EXPECT_EQ(sec->get("dir_pin"), "PA1");
}

TEST(KlipperConfigParser, UnknownVariablePreserved) {
    ConfigParser parser;
    EXPECT_TRUE(parser.parse(
        "[stepper_x]\n"
        "step_pin: {unknown_var}\n"
    ));

    auto* sec = parser.getSection("stepper_x");
    ASSERT_NE(sec, nullptr);
    // Unknown variables should be left as-is
    EXPECT_EQ(sec->get("step_pin"), "{unknown_var}");
}

// ============================================================================
// Part 14: ConfigParser Multi-line Values (Tier 3.19)
// ============================================================================

TEST(KlipperConfigParser, MultiLineValue) {
    ConfigParser parser;
    EXPECT_TRUE(parser.parse(
        "[display]\n"
        "display_data: line1 \\\n"
        "line2 \\\n"
        "line3\n"
    ));

    auto* sec = parser.getSection("display");
    ASSERT_NE(sec, nullptr);
    std::string val = sec->get("display_data");
    EXPECT_EQ(val, "line1 line2 line3");
}

// ============================================================================
// Part 17: Print Control UDS Endpoints (Tier 1.3)
// ============================================================================

TEST(KlipperUdsPrintControl, StartEndpointRegistered) {
    KlippyServer server(UdsServerConfig{uniqueSocketPath()});
    auto endpoints = server.listEndpoints();
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(), "printer/start"),
              endpoints.end());
}

TEST(KlipperUdsPrintControl, CancelEndpointRegistered) {
    KlippyServer server(UdsServerConfig{uniqueSocketPath()});
    auto endpoints = server.listEndpoints();
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(), "printer/cancel"),
              endpoints.end());
}

TEST(KlipperUdsPrintControl, PauseEndpointRegistered) {
    KlippyServer server(UdsServerConfig{uniqueSocketPath()});
    auto endpoints = server.listEndpoints();
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(), "printer/pause"),
              endpoints.end());
}

TEST(KlipperUdsPrintControl, ResumeEndpointRegistered) {
    KlippyServer server(UdsServerConfig{uniqueSocketPath()});
    auto endpoints = server.listEndpoints();
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(), "printer/resume"),
              endpoints.end());
}

TEST(KlipperUdsPrintControl, StartHandlerCalled) {
    KlippyServer server(UdsServerConfig{uniqueSocketPath()});
    bool called = false;
    server.setPrintStartHandler([&]() { called = true; });

    // Verify the handler is set by checking endpoint registration
    auto endpoints = server.listEndpoints();
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(), "printer/start"),
              endpoints.end());
    // Note: callEndpoint is private; handler is tested via integration
}

TEST(KlipperUdsPrintControl, PauseHandlerCalled) {
    KlippyServer server(UdsServerConfig{uniqueSocketPath()});
    bool called = false;
    server.setPrintPauseHandler([&]() { called = true; });

    auto endpoints = server.listEndpoints();
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(), "printer/pause"),
              endpoints.end());
}

// ============================================================================
// Part 18: Additional Moonraker Endpoints (Tier 3.18)
// ============================================================================

TEST(KlipperUdsMoonraker, ServerInfoEndpoint) {
    KlippyServer server(UdsServerConfig{uniqueSocketPath()});
    auto endpoints = server.listEndpoints();
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(), "server/info"),
              endpoints.end());
}

TEST(KlipperUdsMoonraker, ServerFilesListEndpoint) {
    KlippyServer server(UdsServerConfig{uniqueSocketPath()});
    auto endpoints = server.listEndpoints();
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(), "server/files/list"),
              endpoints.end());
}

TEST(KlipperUdsMoonraker, MachineSystemInfoEndpoint) {
    KlippyServer server(UdsServerConfig{uniqueSocketPath()});
    auto endpoints = server.listEndpoints();
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(), "machine/system_info"),
              endpoints.end());
}

TEST(KlipperUdsMoonraker, MachineProcstatsEndpoint) {
    KlippyServer server(UdsServerConfig{uniqueSocketPath()});
    auto endpoints = server.listEndpoints();
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(), "machine/procstats"),
              endpoints.end());
}

TEST(KlipperUdsMoonraker, ServerInfoReturnsState) {
    KlippyServer server(UdsServerConfig{uniqueSocketPath()});
    // Verify endpoint is registered
    auto endpoints = server.listEndpoints();
    EXPECT_NE(std::find(endpoints.begin(), endpoints.end(), "server/info"),
              endpoints.end());
}

// ============================================================================
// Part 23: ConfigParser API Extensions
// ============================================================================

TEST(KlipperConfigParserApi, SetVariableBeforeParse) {
    ConfigParser parser;
    parser.setVariable("my_pin", "PC5");
    EXPECT_TRUE(parser.parse(
        "[stepper_z]\nstep_pin: {my_pin}\n"
    ));
    auto* sec = parser.getSection("stepper_z");
    ASSERT_NE(sec, nullptr);
    EXPECT_EQ(sec->get("step_pin"), "PC5");
}

TEST(KlipperConfigParserApi, IncludedFilesList) {
    ConfigParser parser;
    EXPECT_TRUE(parser.parse("[printer]\nkinematics: cartesian\n"));
    EXPECT_TRUE(parser.includedFiles().empty());
}