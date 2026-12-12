/**
 * @file test_klipper_export_command_parser.cpp
 * @brief Tests for the klippy→export-pipeline command metadata bridge
 * (GCodeExportBridge.hpp): passthrough command lines are parsed by the
 * klippy G-code parser and carried as GCode::ParsedCommandLine objects.
 */

#include "tether/klipper/klippy/GCodeExportBridge.hpp"

#include "tether/export/GCodePrimitive.hpp"
#include "tether/gcode/PlanningSegmentBuilder.hpp"
#include "tether/motion_planner/geometry/PlanningSegmentConverter.hpp"

#include <gtest/gtest.h>

#include <string>
#include <vector>

using namespace tether::klipper::klippy;

TEST(ExportCommandParser, ExtendedCommandParsesNamedParams) {
    auto parsed = parseExportCommandLine(
        "SET_PRESSURE_ADVANCE ADVANCE=0.04 SMOOTH_TIME=0.04");
    ASSERT_TRUE(parsed.has_value());
    EXPECT_EQ(parsed->code, "SET_PRESSURE_ADVANCE");
    EXPECT_TRUE(parsed->isExtendedCommand());
    EXPECT_NEAR(parsed->getNamedDouble("ADVANCE"), 0.04, 1e-12);
    EXPECT_NEAR(parsed->getNamedDouble("SMOOTH_TIME"), 0.04, 1e-12);
}

TEST(ExportCommandParser, TraditionalCommandParsesLetterParams) {
    auto parsed = parseExportCommandLine("M106 S255");
    ASSERT_TRUE(parsed.has_value());
    EXPECT_EQ(parsed->code, "M106");
    EXPECT_FALSE(parsed->isExtendedCommand());
    EXPECT_TRUE(parsed->has('S'));
    EXPECT_NEAR(parsed->get('S'), 255.0, 1e-12);
}

TEST(ExportCommandParser, BareWordParamsGetZeroValue) {
    // Klipper accepts `G28 X Y` (home only X and Y); the klippy parser
    // records the bare axis letters with value 0.
    auto parsed = parseExportCommandLine("G28 X Y");
    ASSERT_TRUE(parsed.has_value());
    EXPECT_EQ(parsed->code, "G28");
    EXPECT_TRUE(parsed->has('X'));
    EXPECT_TRUE(parsed->has('Y'));
    EXPECT_NEAR(parsed->get('X'), 0.0, 1e-12);
    EXPECT_NEAR(parsed->get('Y'), 0.0, 1e-12);
}

TEST(ExportCommandParser, CommentOnlyLineYieldsNullopt) {
    EXPECT_FALSE(parseExportCommandLine(";LAYER_CHANGE").has_value());
    EXPECT_FALSE(parseExportCommandLine("   ").has_value());
}

TEST(ExportCommandParser, MessageCommandKeepsTrailingText) {
    auto parsed = parseExportCommandLine("M117 heating up");
    ASSERT_TRUE(parsed.has_value());
    EXPECT_EQ(parsed->code, "M117");
    EXPECT_NE(parsed->text.find("heating"), std::string::npos);
}

TEST(ExportCommandParser, CommandNameAndKeysUppercasedValueCaseKept) {
    auto parsed = parseExportCommandLine("set_foo FILE=MyFile.gcode");
    ASSERT_TRUE(parsed.has_value());
    EXPECT_EQ(parsed->code, "SET_FOO");
    EXPECT_TRUE(parsed->hasNamed("file")); // case-insensitive lookup
    EXPECT_EQ(parsed->getNamed("FILE"), "MyFile.gcode"); // value case kept
}

TEST(ExportCommandParser, AttachFillsPlanningCommands) {
    std::vector<GCode::PlanningCommand> cmds;
    {
        GCode::PlanningCommand c;
        c.lineNumber = 3;
        c.text = "M106 S200";
        cmds.push_back(c);
    }
    {
        GCode::PlanningCommand c;
        c.lineNumber = 4;
        c.text = ";LAYER_CHANGE";
        cmds.push_back(c);
    }
    {
        GCode::PlanningCommand c;
        c.lineNumber = 5;
        c.text = "SET_PRESSURE_ADVANCE ADVANCE=0.04";
        cmds.push_back(c);
    }

    attachParsedCommands(cmds);

    ASSERT_TRUE(cmds[0].parsed.has_value());
    EXPECT_EQ(cmds[0].parsed->code, "M106");
    EXPECT_NEAR(cmds[0].parsed->get('S'), 200.0, 1e-12);

    // Comment-only lines carry no command — parsed stays empty.
    EXPECT_FALSE(cmds[1].parsed.has_value());

    ASSERT_TRUE(cmds[2].parsed.has_value());
    EXPECT_EQ(cmds[2].parsed->code, "SET_PRESSURE_ADVANCE");
    EXPECT_TRUE(cmds[2].parsed->isExtendedCommand());
    EXPECT_NEAR(cmds[2].parsed->getNamedDouble("ADVANCE"), 0.04, 1e-12);
}

TEST(ExportCommandParser, AttachRespectsPreexistingParse) {
    std::vector<GCode::PlanningCommand> cmds;
    GCode::PlanningCommand c;
    c.lineNumber = 1;
    c.text = "M106 S200";
    GCode::ParsedCommandLine preexisting;
    preexisting.code = "CUSTOM";
    c.parsed = preexisting;
    cmds.push_back(c);

    attachParsedCommands(cmds);
    ASSERT_TRUE(cmds[0].parsed.has_value());
    EXPECT_EQ(cmds[0].parsed->code, "CUSTOM"); // not overwritten
}

TEST(ExportCommandParser, AttachWorksOnAllPipelineContainers) {
    const char* line = "SET_PRESSURE_ADVANCE ADVANCE=0.04";

    std::vector<tether::motion::PassthroughCommand> passthrough(1);
    passthrough[0].text = line;
    attachParsedCommands(passthrough);
    ASSERT_TRUE(passthrough[0].parsed.has_value());
    EXPECT_EQ(passthrough[0].parsed->code, "SET_PRESSURE_ADVANCE");

    std::vector<GCodeExport::ExportedCommand> exported(1);
    exported[0].text = line;
    attachParsedCommands(exported);
    ASSERT_TRUE(exported[0].parsed.has_value());
    EXPECT_EQ(exported[0].parsed->code, "SET_PRESSURE_ADVANCE");
}
