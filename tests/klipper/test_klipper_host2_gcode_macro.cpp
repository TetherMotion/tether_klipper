/**
 * @file test_klipper_host2_gcode_macro.cpp
 * @brief Tests for host2 gcode_macro: PrinterGCodeMacro support object,
 * Jinja macro rendering, variables, SET_GCODE_VARIABLE, rename_existing,
 * actions, and recursion protection (KLIPPY-012).
 */

#include <gtest/gtest.h>

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMacro.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/Reactor.hpp"

#include <memory>
#include <string>
#include <vector>

namespace tether::klipper::host {
namespace {

class StatusObject : public PrinterObject {
public:
    explicit StatusObject(Printer* p) : PrinterObject(p) {}
    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double) override
    {
        StatusMap m;
        m.items["tag"] = statusString("objtag");
        StatusList nums;
        nums.items.push_back(statusInt(1));
        nums.items.push_back(statusInt(2));
        nums.items.push_back(statusInt(3));
        m.items["nums"] = statusArray(std::move(nums));
        return m;
    }
};

struct Fixture {
    Fixture()
        : args{}, printer(reactor, args)
    {
        addEarlyPrinterObjects(printer);
        registerGcodeMacroModule(printer.moduleRegistry());
        gcode = dynamic_cast<GcodeDispatch*>(
            printer.lookupObject("gcode", nullptr).get());
        gcode->registerOutputHandler(
            [this](const std::string& m) { out.push_back(m); });
    }

    Reactor reactor;
    StartArgs args;
    Printer printer;
    GcodeDispatch* gcode = nullptr;
    std::vector<std::string> out;

    void ready() { printer.sendEvent("klippy:ready"); }

    /// Load a `[gcode_macro ...]` section through the real loadObject path.
    std::shared_ptr<PrinterObject> loadSection(
        const std::string& cfgText, const std::string& section)
    {
        ConfigFile fc = ConfigFileReader::buildFileconfig(cfgText, "test");
        auto tracking = std::make_shared<ConfigAccessTracking>();
        ConfigWrapper root(&printer, &fc, tracking, "printer");
        return printer.loadObject(root, section);
    }

    std::vector<std::string> run(const std::string& cmdline)
    {
        out.clear();
        gcode->processCommands({cmdline});
        return out;
    }

    bool hasInfo(const std::vector<std::string>& lines,
                 const std::string& prefix)
    {
        for (const auto& l : lines)
            if (l.rfind(prefix, 0) == 0)
                return true;
        return false;
    }
};

// -- Loading / validation ---------------------------------------------------------

TEST(GcodeMacro, LoadsAndRegistersCommand) {
    Fixture f;
    auto obj = f.loadSection("[gcode_macro TESTMACRO]\ngcode = ECHO a=b\n",
                             "gcode_macro TESTMACRO");
    ASSERT_NE(obj, nullptr);
    EXPECT_TRUE(obj->hasGetStatus());
    f.ready();
    auto lines = f.run("TESTMACRO");
    EXPECT_TRUE(f.hasInfo(lines, "// ECHO a=b"));
}

TEST(GcodeMacro, IllegalWhitespaceInSectionName) {
    Fixture f;
    EXPECT_THROW(f.loadSection("[gcode_macro A B C]\ngcode = ECHO a=b\n",
                               "gcode_macro A B C"),
                 ConfigError);
}

TEST(GcodeMacro, TemplateSyntaxErrorIsConfigError) {
    Fixture f;
    EXPECT_THROW(f.loadSection("[gcode_macro BAD]\ngcode = {% if %}\n",
                               "gcode_macro BAD"),
                 ConfigError);
}

TEST(GcodeMacro, MissingGcodeOptionIsConfigError) {
    Fixture f;
    EXPECT_THROW(f.loadSection("[gcode_macro NOGC]\n", "gcode_macro NOGC"),
                 ConfigError);
}

// -- Rendering ---------------------------------------------------------------------

TEST(GcodeMacro, JinjaExpressionsAndParams) {
    Fixture f;
    f.loadSection(
        "[gcode_macro CALC]\n"
        "gcode = ECHO sum={{ 1 + 2 }} x={{ params.A }} y={{ params.B }}\n",
        "gcode_macro CALC");
    f.ready();
    auto lines = f.run("CALC A=10 B=twenty");
    EXPECT_TRUE(f.hasInfo(lines, "// ECHO sum=3 x=10 y=twenty"));
}

TEST(GcodeMacro, TraditionalStyleParams) {
    Fixture f;
    // A macro named 'M900' is traditional; params are letter params.
    f.loadSection(
        "[gcode_macro M900]\n"
        "gcode = ECHO s={{ params.S }} p={{ params.P }}\n",
        "gcode_macro M900");
    f.ready();
    auto lines = f.run("M900 S100 P2");
    EXPECT_TRUE(f.hasInfo(lines, "// ECHO s=100 p=2"));
}

TEST(GcodeMacro, RawparamsPreserved) {
    Fixture f;
    f.loadSection(
        "[gcode_macro RAW]\n"
        "gcode = ECHO r={{ rawparams }}\n",
        "gcode_macro RAW");
    f.ready();
    auto lines = f.run("RAW A=1  B=2");
    // rawparams is the raw suffix after the command token.
    EXPECT_TRUE(f.hasInfo(lines, "// ECHO r=A=1  B=2"));
}

TEST(GcodeMacro, MultilineOutputOrdering) {
    Fixture f;
    // Config continuation lines produce real newlines in the template.
    f.loadSection(
        "[gcode_macro MULTI]\n"
        "gcode =\n"
        "    ECHO first=1\n"
        "    ECHO second=2\n"
        "    ECHO third=3\n",
        "gcode_macro MULTI");
    f.ready();
    auto lines = f.run("MULTI");
    std::vector<std::string> expected{"// ECHO first=1", "// ECHO second=2",
                                      "// ECHO third=3"};
    size_t pos = 0;
    for (const auto& e : expected)
    {
        bool found = false;
        for (size_t i = pos; i < lines.size(); ++i)
            if (lines[i] == e)
            {
                found = true;
                pos = i + 1;
                break;
            }
        EXPECT_TRUE(found) << "missing ordered line: " << e;
    }
}

TEST(GcodeMacro, ForLoopAndFilters) {
    Fixture f;
    f.loadSection(
        "[gcode_macro LOOP]\n"
        "gcode =\n"
        "    {% for i in items %}\n"
        "    ECHO n={{ i }}\n"
        "    {% endfor %}\n"
        "variable_items = [3, 1, 2]\n",
        "gcode_macro LOOP");
    f.ready();
    auto lines = f.run("LOOP");
    EXPECT_TRUE(f.hasInfo(lines, "// ECHO n=3"));
    EXPECT_TRUE(f.hasInfo(lines, "// ECHO n=1"));
    EXPECT_TRUE(f.hasInfo(lines, "// ECHO n=2"));
}

// -- printer object access ------------------------------------------------------------

TEST(GcodeMacro, PrinterObjectLookup) {
    Fixture f;
    f.printer.addObject("testobj", std::make_shared<StatusObject>(&f.printer));
    f.loadSection(
        "[gcode_macro LOOKUP]\n"
        "gcode = ECHO tag={{ printer.testobj.tag }}\n",
        "gcode_macro LOOKUP");
    f.ready();
    auto lines = f.run("LOOKUP");
    EXPECT_TRUE(f.hasInfo(lines, "// ECHO tag=objtag"));
}

TEST(GcodeMacro, PrinterBracketLookupAndIteration) {
    Fixture f;
    f.printer.addObject("testobj", std::make_shared<StatusObject>(&f.printer));
    f.loadSection(
        "[gcode_macro BRACKET]\n"
        "gcode = ECHO t={{ printer[\"testobj\"].tag }} has={{ \"testobj\" in printer }}\n",
        "gcode_macro BRACKET");
    f.ready();
    auto lines = f.run("BRACKET");
    EXPECT_TRUE(f.hasInfo(lines, "// ECHO t=objtag has=True"));
}

TEST(GcodeMacro, MissingPrinterObjectIsCommandError) {
    Fixture f;
    f.loadSection(
        "[gcode_macro MISSING]\n"
        "gcode = ECHO x={{ printer.no_such_obj.tag }}\n",
        "gcode_macro MISSING");
    f.ready();
    auto lines = f.run("MISSING");
    bool sawBang = false;
    for (const auto& l : lines)
        if (l.rfind("!!", 0) == 0)
            sawBang = true;
    EXPECT_TRUE(sawBang);
}

// -- variables / SET_GCODE_VARIABLE ------------------------------------------------------

TEST(GcodeMacro, VariablesAndStatus) {
    Fixture f;
    auto obj = f.loadSection(
        "[gcode_macro VARS]\n"
        "gcode = ECHO v={{ myvar }} n={{ count + 1 }}\n"
        "variable_myvar = \"hi\"\n"
        "variable_count = 41\n",
        "gcode_macro VARS");
    ASSERT_NE(obj, nullptr);
    f.ready();
    auto lines = f.run("VARS");
    EXPECT_TRUE(f.hasInfo(lines, "// ECHO v=hi n=42"));

    StatusMap st = obj->getStatus(0.0);
    EXPECT_TRUE(st.items.count("myvar"));
    EXPECT_TRUE(st.items.count("count"));
    EXPECT_FALSE(st.items.count("variable_myvar"));
}

TEST(GcodeMacro, SetGcodeVariableMux) {
    Fixture f;
    f.loadSection(
        "[gcode_macro setter]\n"
        "gcode = ECHO val={{ mode }}\n"
        "variable_mode = \"off\"\n",
        "gcode_macro setter");
    f.ready();
    // Mux key preserves the config spelling 'setter' (lowercase).
    // VALUE must be a Python literal; '"on"' survives shlex via outer
    // single quotes.
    f.gcode->processCommands(
        {"SET_GCODE_VARIABLE MACRO=setter VARIABLE=mode VALUE='\"on\"'"});
    auto lines = f.run("SETTER");
    EXPECT_TRUE(f.hasInfo(lines, "// ECHO val=on"));
}

TEST(GcodeMacro, SetGcodeVariableUnknownAndBadLiteral) {
    Fixture f;
    f.loadSection(
        "[gcode_macro svar]\n"
        "gcode = ECHO v={{ mode }}\n"
        "variable_mode = 1\n",
        "gcode_macro svar");
    f.ready();
    auto bad1 = f.run("SET_GCODE_VARIABLE MACRO=svar VARIABLE=nope VALUE=1");
    EXPECT_TRUE(f.hasInfo(bad1, "!! Unknown gcode_macro variable 'nope'"));
    auto bad2 = f.run("SET_GCODE_VARIABLE MACRO=svar VARIABLE=mode VALUE=foo(");
    bool sawBang = false;
    for (const auto& l : bad2)
        if (l.rfind("!!", 0) == 0)
            sawBang = true;
    EXPECT_TRUE(sawBang);
}

TEST(GcodeMacro, InvalidVariableLiteralIsConfigError) {
    Fixture f;
    EXPECT_THROW(f.loadSection(
                     "[gcode_macro badvar]\n"
                     "gcode = ECHO x\n"
                     "variable_bad = foo(\n",
                     "gcode_macro badvar"),
                 ConfigError);
}

// -- rename_existing ---------------------------------------------------------------------

TEST(GcodeMacro, RenameExistingAtConnect) {
    Fixture f;
    // Upstream semantics: the macro's alias names the EXISTING command it
    // replaces; rename_existing is the NEW name the builtin is moved to.
    // 'STATUS' (extended builtin) -> renamed to 'MYSTATUS'; macro takes
    // 'STATUS'.
    f.loadSection(
        "[gcode_macro STATUS]\n"
        "gcode = ECHO renamed={{ params.X }}\n"
        "rename_existing = MYSTATUS\n",
        "gcode_macro STATUS");
    f.ready();
    // Before connect: STATUS is still the builtin; MYSTATUS unknown.
    auto before = f.run("STATUS");
    EXPECT_TRUE(f.hasInfo(before, "// Klipper state:"));

    f.printer.sendEvent("klippy:connect");
    // After connect: STATUS runs the macro, MYSTATUS runs the old builtin.
    auto st = f.run("STATUS X=1");
    EXPECT_TRUE(f.hasInfo(st, "// ECHO renamed=1"));
    auto renamed = f.run("MYSTATUS");
    EXPECT_TRUE(f.hasInfo(renamed, "// Klipper state:"));
}

TEST(GcodeMacro, RenameMissingCommandFailsAtConnect) {
    Fixture f;
    f.loadSection(
        "[gcode_macro M999]\n"
        "gcode = ECHO x\n"
        "rename_existing = M998\n",
        "gcode_macro M999");
    f.ready();
    EXPECT_THROW(f.printer.sendEvent("klippy:connect"), ConfigError);
}

TEST(GcodeMacro, RenameTypeMismatchIsConfigError) {
    Fixture f;
    // M900 alias is traditional, STATUS is extended -> mismatch.
    EXPECT_THROW(f.loadSection(
                     "[gcode_macro M900]\n"
                     "gcode = ECHO x\n"
                     "rename_existing = STATUS\n",
                     "gcode_macro M900"),
                 ConfigError);
}

// -- recursion / actions ---------------------------------------------------------------------

TEST(GcodeMacro, RecursionIsCommandError) {
    Fixture f;
    f.loadSection(
        "[gcode_macro RECUR]\n"
        "gcode = RECUR\n",
        "gcode_macro RECUR");
    f.ready();
    auto lines = f.run("RECUR");
    EXPECT_TRUE(f.hasInfo(lines, "!! Macro RECUR called recursively"));
}

TEST(GcodeMacro, ActionRespondInfo) {
    Fixture f;
    f.loadSection(
        "[gcode_macro AINFO]\n"
        "gcode = {{ action_respond_info(\"hello from macro\") }}\n",
        "gcode_macro AINFO");
    f.ready();
    auto lines = f.run("AINFO");
    EXPECT_TRUE(f.hasInfo(lines, "// hello from macro"));
}

TEST(GcodeMacro, ActionRaiseError) {
    Fixture f;
    f.loadSection(
        "[gcode_macro AERR]\n"
        "gcode = {{ action_raise_error(\"custom failure\") }}\n",
        "gcode_macro AERR");
    f.ready();
    auto lines = f.run("AERR");
    EXPECT_TRUE(f.hasInfo(lines, "!! custom failure"));
}

TEST(GcodeMacro, ActionEmergencyStop) {
    Fixture f;
    f.loadSection(
        "[gcode_macro ASTOP]\n"
        "gcode = {{ action_emergency_stop(\"macro stop\") }}\n",
        "gcode_macro ASTOP");
    f.ready();
    f.run("ASTOP");
    EXPECT_TRUE(f.printer.isShutdown());
}

TEST(GcodeMacro, RenderErrorIsCommandError) {
    Fixture f;
    // Undefined variable in strict-ish context -> jinja renders empty for
    // undefined by default; force an error via bad filter instead.
    f.loadSection(
        "[gcode_macro RERR]\n"
        "gcode = {{ 1 | badfilter }}\n",
        "gcode_macro RERR");
    f.ready();
    auto lines = f.run("RERR");
    bool sawBang = false;
    for (const auto& l : lines)
        if (l.rfind("!!", 0) == 0)
            sawBang = true;
    EXPECT_TRUE(sawBang);
}

// -- help / status -------------------------------------------------------------------------

TEST(GcodeMacro, DescriptionAppearsInHelp) {
    Fixture f;
    f.loadSection(
        "[gcode_macro HELPED]\n"
        "gcode = ECHO a=b\n"
        "description = Does helpful things\n",
        "gcode_macro HELPED");
    f.ready();
    // Upstream HELP takes no arguments; it lists all commands + descs.
    auto lines = f.run("HELP");
    std::string all;
    for (const auto& l : lines)
        all += l + "\n";
    EXPECT_NE(all.find("HELPED"), std::string::npos);
    EXPECT_NE(all.find("Does helpful things"), std::string::npos);
}

} // namespace
} // namespace tether::klipper::host
