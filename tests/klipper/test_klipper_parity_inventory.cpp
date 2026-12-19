/**
 * @file test_klipper_parity_inventory.cpp
 * @brief Regression tests for the KLIPPY-001 parity inventory scanner.
 *
 * @details
 * tools/klipper_parity/generate_inventory.cpp once only recognised '=' as
 * the key/value separator and reported zero options for the parity
 * fixtures, which use upstream 'key: value' syntax. These tests pin the
 * upstream configparser grammar the scanner must accept so the tool
 * cannot silently rot (P5.2 / issue #26).
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <string>

#include "../../../tools/klipper_parity/inventory_scan.hpp"

namespace fs = std::filesystem;
using tether::klipper::parity::FixtureInfo;
using tether::klipper::parity::scanFixture;

namespace {

fs::path fixturesDir() {
    // tests/klipper/test_klipper_parity_inventory.cpp ->
    // tests/klipper/parity/fixtures
    fs::path here = __FILE__;
    return here.parent_path() / "parity" / "fixtures";
}

fs::path writeFixture(const std::string& name, const std::string& contents) {
    fs::path dir = fs::temp_directory_path() / "klipper_parity_inventory_test";
    fs::create_directories(dir);
    fs::path file = dir / name;
    std::ofstream out(file);
    out << contents;
    return file;
}

size_t optionCount(const FixtureInfo& info) {
    size_t n = 0;
    for (const auto& [sec, keys] : info.options) n += keys.size();
    return n;
}

} // namespace

// ---------------------------------------------------------------------------
// Syntax coverage
// ---------------------------------------------------------------------------

TEST(ParityInventoryScan, ColonAndEqualsSeparators) {
    auto file = writeFixture("separators.cfg", R"cfg(
[printer]
kinematics: cartesian
max_velocity = 300
mixed: key = has = equals
)cfg");
    FixtureInfo info = scanFixture(file);
    ASSERT_EQ(info.sections.size(), 1u);
    ASSERT_EQ(info.options["printer"].size(), 3u);
    EXPECT_EQ(info.options["printer"][0], "kinematics");
    EXPECT_EQ(info.options["printer"][1], "max_velocity");
    // Earliest separator wins: 'mixed' is the key, not 'mixed: key'.
    EXPECT_EQ(info.options["printer"][2], "mixed");
}

TEST(ParityInventoryScan, IndentedLinesAreContinuations) {
    auto file = writeFixture("continuation.cfg", R"cfg(
[gcode_macro M]
gcode:
    M117 hello
    {% if true %}
      G1 X1 = not an option
    {% endif %}
other_key: value
)cfg");
    FixtureInfo info = scanFixture(file);
    ASSERT_EQ(info.sections.size(), 1u);
    // Only 'gcode' and 'other_key' are options; the indented gcode body
    // lines (including the '=' inside them) must not be counted.
    EXPECT_EQ(info.options["gcode_macro M"],
              (std::vector<std::string>{"gcode", "other_key"}));
    EXPECT_EQ(info.macroNames.size(), 1u);
}

TEST(ParityInventoryScan, CommentsAndEmptyValueKeys) {
    auto file = writeFixture("comments.cfg", R"cfg(
# leading comment
[extruder]
; semicolon comment
nozzle_diameter: 0.4
gcode:

[stepper_x]
rotation_distance: 40
)cfg");
    FixtureInfo info = scanFixture(file);
    EXPECT_EQ(info.options["extruder"],
              (std::vector<std::string>{"nozzle_diameter", "gcode"}));
    EXPECT_EQ(info.options["stepper_x"],
              (std::vector<std::string>{"rotation_distance"}));
}

TEST(ParityInventoryScan, MacroVariablesDetected) {
    auto file = writeFixture("vars.cfg", R"cfg(
[gcode_macro T]
gcode: T{ macro|lower }
variable_msg: "ok"
variable_count: 3
)cfg");
    FixtureInfo info = scanFixture(file);
    EXPECT_EQ(info.macroNames.size(), 1u);
    EXPECT_EQ(info.variableOptions,
              (std::set<std::string>{"variable_msg", "variable_count"}));
}

// ---------------------------------------------------------------------------
// Real fixture corpus — the actual regression (zero options before the fix)
// ---------------------------------------------------------------------------

TEST(ParityInventoryScan, AllParityFixturesProduceInventory) {
    fs::path dir = fixturesDir();
    ASSERT_TRUE(fs::is_directory(dir)) << dir;
    size_t files = 0;
    size_t totalOptions = 0;
    size_t totalSections = 0;
    for (const auto& entry : fs::directory_iterator(dir)) {
        if (!entry.is_regular_file() || entry.path().extension() != ".cfg")
            continue;
        ++files;
        FixtureInfo info = scanFixture(entry.path());
        EXPECT_FALSE(info.sections.empty()) << entry.path();
        EXPECT_GT(optionCount(info), 0u) << entry.path();
        totalOptions += optionCount(info);
        totalSections += info.sections.size();
    }
    EXPECT_GE(files, 8u);
    EXPECT_GT(totalSections, 50u);
    EXPECT_GT(totalOptions, 200u);
}

TEST(ParityInventoryScan, MinimalCartesianHasExpectedShape) {
    FixtureInfo info = scanFixture(fixturesDir() / "minimal_cartesian.cfg");
    EXPECT_NE(std::find(info.sections.begin(), info.sections.end(),
                        "stepper_x"),
              info.sections.end());
    // [stepper_x] has 12 options in the fixture.
    EXPECT_EQ(info.options["stepper_x"].size(), 12u);
    EXPECT_EQ(info.options["stepper_x"][0], "step_pin");
}

TEST(ParityInventoryScan, MacrosFixtureDetectsMacrosAndVariables) {
    FixtureInfo info = scanFixture(fixturesDir() / "macros.cfg");
    EXPECT_GE(info.macroNames.size(), 2u);
    EXPECT_FALSE(info.variableOptions.empty());
}
