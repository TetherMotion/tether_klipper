/**
 * @file test_klipper_host2_gcode.cpp
 * @brief Tests for host2 G-code lexical parsing, GcodeCommand, shlex,
 * GcodeDispatch and GCodeIO (KLIPPY-009/010).
 */

#include <gtest/gtest.h>

#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/PythonLiteral.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/Shlex.hpp"

#include <string>
#include <vector>

namespace tether::klipper::host {
namespace {

// -- Lexical golden tests -------------------------------------------------------

TEST(GcodeLex, SplitPartsGolden) {
    // Verified against upstream args_r = re.compile('([A-Z_]+|[A-Z*])').
    EXPECT_EQ(splitCommandParts("G1 X1 Y2"),
              (std::vector<std::string>{"", "G", "1 ", "X", "1 ", "Y", "2"}));
    EXPECT_EQ(splitCommandParts("M117 HELLO WORLD"),
              (std::vector<std::string>{"", "M", "117 ", "HELLO", " ",
                                        "WORLD", ""}));
    EXPECT_EQ(splitCommandParts("N123 G1 X1*45"),
              (std::vector<std::string>{"", "N", "123 ", "G", "1 ", "X",
                                        "1", "*", "45"}));
    EXPECT_EQ(splitCommandParts("M104 S200"),
              (std::vector<std::string>{"", "M", "104 ", "S", "200"}));
    EXPECT_EQ(splitCommandParts("G28"),
              (std::vector<std::string>{"", "G", "28"}));
    EXPECT_EQ(splitCommandParts("M117 123"),
              (std::vector<std::string>{"", "M", "117 123"}));
    // '=' is not a token char; 'M'/'1' split normally.
    EXPECT_EQ(splitCommandParts("SET_GCODE_VARIABLE MACRO=M1 VALUE=1"),
              (std::vector<std::string>{"", "SET_GCODE_VARIABLE", " ",
                                        "MACRO", "=", "M", "1 ", "VALUE",
                                        "=1"}));
}

TEST(GcodeLex, ParseCommandAndParams) {
    auto p = parseGcodeLine("G1 X1 Y2");
    EXPECT_EQ(p.command, "G1");
    EXPECT_EQ(p.commandLine, "G1 X1 Y2");
    ASSERT_NE(p.params.find("X"), nullptr);
    EXPECT_EQ(*p.params.find("X"), "1");
    EXPECT_EQ(*p.params.find("Y"), "2");
    // Params are uppercased (split runs on line.upper()).
    // 'xAbC' uppercases to the single token 'XABC' (empty param value).
    auto p2 = parseGcodeLine("g1 xAbC");
    EXPECT_EQ(p2.command, "G1");
    EXPECT_EQ(*p2.params.find("XABC"), "");
    EXPECT_EQ(p2.commandLine, "g1 xAbC"); // case preserved in commandline
}

TEST(GcodeLex, LineNumberAndChecksum) {
    auto p = parseGcodeLine("N123 G1 X1*45");
    EXPECT_EQ(p.command, "G1");
    // Upstream params include N and * entries.
    EXPECT_EQ(*p.params.find("N"), "123");
    EXPECT_EQ(*p.params.find("*"), "45");
    EXPECT_EQ(*p.params.find("X"), "1");
}

TEST(GcodeLex, CommentsAndSpaces) {
    auto p = parseGcodeLine("  G28 ; home all  ");
    EXPECT_EQ(p.command, "G28");
    EXPECT_EQ(p.commandLine, "G28 ; home all"); // comment kept in commandline
}

TEST(GcodeLex, SpaceInsideCommand) {
    // 'M117 123' -> command contains a space (no letter token after digits).
    auto p = parseGcodeLine("M117 123");
    EXPECT_EQ(p.command, "M117 123");
    // 'M117 hello' -> clean 'M117' command.
    auto p2 = parseGcodeLine("M117 hello world");
    EXPECT_EQ(p2.command, "M117");
}

TEST(GcodeLex, EmptyAndGarbage) {
    EXPECT_EQ(parseGcodeLine("").command, "");
    EXPECT_EQ(parseGcodeLine("   ").command, "");
    EXPECT_EQ(parseGcodeLine(";").command, "");
    auto p = parseGcodeLine("!!!");
    EXPECT_EQ(p.command, "!!!");
    EXPECT_TRUE(p.params.empty());
}

// -- GcodeCommand ----------------------------------------------------------------

struct Sink : IGcodeResponder {
    std::vector<std::string> raw;
    std::vector<std::string> info;
    void respondRaw(const std::string& m) override { raw.push_back(m); }
    void respondInfo(const std::string& m, bool) override { info.push_back(m); }
};

TEST(GcodeCommand, TypedGetters) {
    Sink sink;
    auto parsed = parseGcodeLine("G1 X10 Y-2.5 E1000");
    GcodeCommand cmd(parsed.command, parsed.commandLine,
                     std::move(parsed.params), true, &sink);
    EXPECT_EQ(cmd.get("X"), "10");
    EXPECT_EQ(cmd.get("X", "def"), "10");
    EXPECT_EQ(cmd.get("MISSING", "def"), "def");
    EXPECT_EQ(cmd.getInt("X"), 10);
    EXPECT_EQ(cmd.getInt("MISSING", 7), 7);
    EXPECT_DOUBLE_EQ(cmd.getFloat("Y"), -2.5);
    EXPECT_EQ(cmd.getInt("E"), 1000);
    EXPECT_THROW(cmd.get("NOPE"), CommandError);
    EXPECT_THROW(cmd.getInt("Y"), CommandError); // float string not int
}

TEST(GcodeCommand, RangeChecks) {
    Sink sink;
    auto parsed = parseGcodeLine("M104 S250");
    GcodeCommand cmd(parsed.command, parsed.commandLine,
                     std::move(parsed.params), true, &sink);
    EXPECT_DOUBLE_EQ(cmd.getFloat("S", 0.0, 0.0, 300.0), 250.0);
    EXPECT_THROW(cmd.getFloat("S", 0.0, 0.0, 200.0), CommandError);
    EXPECT_THROW(cmd.getFloat("S", 0.0, std::nullopt, std::nullopt,
                              std::nullopt, std::optional<double>(0.0)),
                 CommandError); // below=0 -> 250 >= 0 fails
}

TEST(GcodeCommand, AckOnce) {
    Sink sink;
    GcodeCommand cmd("M115", "M115", ParamMap{}, true, &sink);
    EXPECT_TRUE(cmd.ack("hello"));
    EXPECT_EQ(sink.raw, (std::vector<std::string>{"ok hello"}));
    EXPECT_FALSE(cmd.ack());
    EXPECT_EQ(sink.raw.size(), 1u);
    // need_ack=false -> never acks.
    GcodeCommand cmd2("X", "X", ParamMap{}, false, &sink);
    EXPECT_FALSE(cmd2.ack());
}

TEST(GcodeCommand, RawParams) {
    Sink sink;
    {
        auto p = parseGcodeLine("G1 X1 Y2");
        GcodeCommand c(p.command, p.commandLine, std::move(p.params),
                       false, &sink);
        EXPECT_EQ(c.rawParams(), "X1 Y2");
    }
    {
        // Line number skipped; '*45' checksum ignored (digits after *).
        auto p = parseGcodeLine("N123 G1 X1*45");
        GcodeCommand c(p.command, p.commandLine, std::move(p.params),
                       false, &sink);
        EXPECT_EQ(c.rawParams(), "X1");
    }
    {
        // Case and spacing preserved; only ONE leading space is skipped
        // (upstream increments param_start by exactly 1).
        auto p = parseGcodeLine("g1  xAbC  y2");
        GcodeCommand c(p.command, p.commandLine, std::move(p.params),
                       false, &sink);
        EXPECT_EQ(c.rawParams(), " xAbC  y2");
    }
    {
        // 'M117 hello world': rawparams is the preserved suffix.
        auto p = parseGcodeLine("M117 hello world");
        GcodeCommand c(p.command, p.commandLine, std::move(p.params),
                       false, &sink);
        EXPECT_EQ(c.rawParams(), "hello world");
    }
    {
        // 'M117 123': the command itself contains the whole line.
        auto p = parseGcodeLine("M117 123");
        GcodeCommand c(p.command, p.commandLine, std::move(p.params),
                       false, &sink);
        EXPECT_EQ(c.rawParams(), "");
    }
}

// -- Shlex ------------------------------------------------------------------------

TEST(Shlex, BasicSplitting) {
    EXPECT_EQ(shlexTokenize("a b  c"),
              (std::vector<std::string>{"a", "b", "c"}));
    EXPECT_EQ(shlexTokenize("x=\"a b\" y=2"),
              (std::vector<std::string>{"x=a b", "y=2"}));
    EXPECT_EQ(shlexTokenize("q='it'"),
              (std::vector<std::string>{"q=it"}));
    EXPECT_EQ(shlexTokenize("a\\ b"),
              (std::vector<std::string>{"a b"}));
    EXPECT_EQ(shlexTokenize("x=a\\$b"),
              (std::vector<std::string>{"x=a$b"}));
}

TEST(Shlex, CommentsAndQuotes) {
    EXPECT_EQ(shlexTokenize("a#b c"), (std::vector<std::string>{"a"}));
    EXPECT_EQ(shlexTokenize("a;b"), (std::vector<std::string>{"a"}));
    EXPECT_EQ(shlexTokenize("x=\"a;b\" y=1"),
              (std::vector<std::string>{"x=a;b", "y=1"}));
    EXPECT_EQ(shlexTokenize("a''b"), (std::vector<std::string>{"ab"}));
    EXPECT_EQ(shlexTokenize("x=\"\" y=1"),
              (std::vector<std::string>{"x=", "y=1"}));
    // Double-quote escapes: \" and \\ work, \n stays literal.
    EXPECT_EQ(shlexTokenize("x=\"a\\\"b\""),
              (std::vector<std::string>{"x=a\"b"}));
    EXPECT_EQ(shlexTokenize("x=\"a\\nb\""),
              (std::vector<std::string>{"x=a\\nb"}));
    // Single quotes: no escapes at all.
    EXPECT_EQ(shlexTokenize("x='a\\nb'"),
              (std::vector<std::string>{"x=a\\nb"}));
}

TEST(Shlex, Malformed) {
    EXPECT_THROW(shlexTokenize("unclosed \"quote"), ShlexError);
    EXPECT_THROW(shlexTokenize("q='it\\'s'"), ShlexError);
}

// -- Dispatch fixture ------------------------------------------------------------

struct Fixture {
    Fixture() : printer(reactor, StartArgs{})
    {
        addEarlyPrinterObjects(printer);
        auto obj = printer.lookupObject("gcode", nullptr);
        gcode = dynamic_cast<GcodeDispatch*>(obj.get());
        EXPECT_NE(gcode, nullptr);
        if (!gcode)
            return;
        gcode->registerOutputHandler(
            [this](const std::string& m) { out.push_back(m); });
    }
    Reactor reactor;
    Printer printer;
    GcodeDispatch* gcode = nullptr;
    std::vector<std::string> out;

    void ready() { printer.sendEvent("klippy:ready"); }
    void shutdown() { printer.invokeShutdown("test"); }
};

TEST(GcodeDispatch, PreReadyCommands) {
    Fixture f;
    // Before ready: M110/M115/ECHO etc are in base handlers.
    f.gcode->processCommands({"M110"});
    EXPECT_EQ(f.out.back(), "ok");
    f.gcode->processCommands({"M115"});
    EXPECT_EQ(f.out.back(), "ok FIRMWARE_NAME:Klipper FIRMWARE_VERSION:");
    // ECHO is an extended command: bare 'ECHO' works, 'ECHO hello' is a
    // malformed extended command upstream (token without '=').
}

TEST(GcodeDispatch, UnknownCommandReady) {
    Fixture f;
    f.ready();
    f.out.clear();
    f.gcode->processCommands({"DOES_NOT_EXIST"});
    // Unknown command -> info line + ok.
    ASSERT_GE(f.out.size(), 2u);
    EXPECT_EQ(f.out[0], "// Unknown command:\"DOES_NOT_EXIST\"");
    EXPECT_EQ(f.out[1], "ok");
}

TEST(GcodeDispatch, UnknownCommandNotReady) {
    Fixture f;
    f.out.clear();
    f.gcode->processCommands({"DOES_NOT_EXIST"});
    // Not ready -> command error "!!" + ok (need_ack).
    ASSERT_FALSE(f.out.empty());
    EXPECT_TRUE(f.out.back() == "ok" || f.out.back().rfind("!!", 0) == 0);
    bool sawBang = false;
    for (const auto& l : f.out)
        if (l.rfind("!!", 0) == 0)
            sawBang = true;
    EXPECT_TRUE(sawBang);
}

TEST(GcodeDispatch, StatusAndHelp) {
    Fixture f;
    f.ready();
    f.out.clear();
    f.gcode->processCommands({"STATUS"});
    EXPECT_EQ(f.out[0], "// Klipper state: Ready");
    f.out.clear();
    f.gcode->processCommands({"HELP"});
    std::string all;
    for (const auto& l : f.out)
        all += l + "\n";
    EXPECT_NE(all.find("RESTART"), std::string::npos);
    EXPECT_NE(all.find("Reload config file"), std::string::npos);
}

TEST(GcodeDispatch, StatusNotReadyIsError) {
    Fixture f;
    f.out.clear();
    f.gcode->processCommands({"STATUS"});
    bool sawBang = false;
    for (const auto& l : f.out)
        if (l.rfind("!!", 0) == 0)
            sawBang = true;
    EXPECT_TRUE(sawBang);
}

TEST(GcodeDispatch, M112Shutdown) {
    Fixture f;
    f.gcode->processCommands({"M112"});
    EXPECT_TRUE(f.printer.isShutdown());
}

TEST(GcodeDispatch, ExtendedCommandAndParams) {
    Fixture f;
    bool called = false;
    std::string gotMacro, gotValue;
    f.gcode->registerCommand(
        "SET_GCODE_VARIABLE",
        [&](GcodeCommand& g) {
            called = true;
            gotMacro = g.get("MACRO");
            gotValue = g.get("VALUE");
        });
    f.ready();
    f.gcode->processCommands(
        {"SET_GCODE_VARIABLE MACRO=MyMacro VALUE=\"[1, 2]\""});
    EXPECT_TRUE(called);
    EXPECT_EQ(gotMacro, "MyMacro");
    // shlex preserves case in values; quotes keep spaces in one token.
    EXPECT_EQ(gotValue, "[1, 2]");
}

TEST(GcodeDispatch, ExtendedMalformedParams) {
    Fixture f;
    f.gcode->registerCommand("TEST_EXT", [](GcodeCommand&) {});
    f.ready();
    f.out.clear();
    f.gcode->processCommands({"TEST_EXT badtoken"});
    bool sawBang = false;
    for (const auto& l : f.out)
        if (l.rfind("!!", 0) == 0 &&
            l.find("Malformed command") != std::string::npos)
            sawBang = true;
    EXPECT_TRUE(sawBang);
}

Task<void> waitForGate(Completion<void>& gate, bool& done)
{
    co_await gate;
    done = true;
    co_return;
}

TEST(GcodeDispatch, AsyncCommandSuspendsRemainderOfBatch) {
    Fixture f;
    Completion<void> gate(f.reactor);
    bool asyncDone = false;
    f.gcode->registerAsyncCommand(
        "ASYNC_WAIT",
        [&](GcodeCommand&) -> Task<void> {
            return waitForGate(gate, asyncDone);
        });
    f.ready();
    f.out.clear();

    f.gcode->processCommands({"ASYNC_WAIT", "ECHO done=yes"});
    EXPECT_FALSE(asyncDone);
    EXPECT_TRUE(f.out.empty());

    gate.complete();
    f.reactor.pause(f.reactor.monotonic() + 0.03);

    EXPECT_TRUE(asyncDone);
    ASSERT_EQ(f.out.size(), 3u);
    EXPECT_EQ(f.out[0], "ok");
    EXPECT_EQ(f.out[1], "// ECHO done=yes");
    EXPECT_EQ(f.out[2], "ok");
}

TEST(GcodeDispatch, MuxCommand) {
    Fixture f;
    std::string hit;
    f.gcode->registerMuxCommand(
        "SET_GCODE_VARIABLE", "MACRO", "m1",
        [&](GcodeCommand&) { hit = "m1"; });
    f.gcode->registerMuxCommand(
        "SET_GCODE_VARIABLE", "MACRO", "m2",
        [&](GcodeCommand&) { hit = "m2"; });
    f.ready();
    f.gcode->processCommands({"SET_GCODE_VARIABLE MACRO=m2 VALUE=x"});
    EXPECT_EQ(hit, "m2");
    // Invalid value -> upstream-style error.
    f.out.clear();
    f.gcode->processCommands({"SET_GCODE_VARIABLE MACRO=zz VALUE=x"});
    bool sawBang = false;
    for (const auto& l : f.out)
        if (l.rfind("!!", 0) == 0)
            sawBang = true;
    EXPECT_TRUE(sawBang);
}

TEST(GcodeDispatch, RegisterValidation) {
    Fixture f;
    // Duplicate registration.
    EXPECT_THROW(f.gcode->registerCommand(
                     "M110", [](GcodeCommand&) {}),
                 ConfigError);
    // Invalid extended name (lowercase).
    EXPECT_THROW(f.gcode->registerCommand(
                     "lowercase_cmd", [](GcodeCommand&) {}),
                 ConfigError);
    // Invalid: starts with digit.
    EXPECT_THROW(f.gcode->registerCommand(
                     "1BAD", [](GcodeCommand&) {}),
                 ConfigError);
    // Unregister returns previous handler.
    auto old = f.gcode->registerCommand("M110", GcodeHandler{});
    EXPECT_TRUE(static_cast<bool>(old));
}

TEST(GcodeDispatch, RunScriptFromCommandNoAck) {
    Fixture f;
    f.ready();
    f.out.clear();
    f.gcode->runScriptFromCommand("ECHO a=b\nECHO c=d");
    // need_ack=false -> no "ok" lines.
    for (const auto& l : f.out)
        EXPECT_NE(l, "ok");
    EXPECT_EQ(f.out[0], "// ECHO a=b");
    EXPECT_EQ(f.out[1], "// ECHO c=d");
}

TEST(GcodeDispatch, CommandErrorEmitsBangAndEvent) {
    Fixture f;
    int errEvents = 0;
    f.printer.registerEventHandler(
        "gcode:command_error",
        [&](const EventArgs&) -> StatusValue {
            ++errEvents;
            return statusNull();
        });
    f.gcode->registerCommand(
        "FAIL_CMD", [](GcodeCommand&) {
            throw CommandError("boom error");
        });
    f.ready();
    f.out.clear();
    f.gcode->processCommands({"FAIL_CMD"});
    EXPECT_EQ(errEvents, 1);
    bool sawBang = false;
    for (const auto& l : f.out)
        if (l == "!! boom error")
            sawBang = true;
    EXPECT_TRUE(sawBang);
}

TEST(GcodeDispatch, ShutdownRevertsToBaseHandlers) {
    Fixture f;
    bool extCalled = false;
    f.gcode->registerCommand(
        "EXT_ONLY", [&](GcodeCommand&) { extCalled = true; });
    f.ready();
    f.printer.sendEvent("klippy:shutdown");
    f.out.clear();
    f.gcode->processCommands({"EXT_ONLY"});
    EXPECT_FALSE(extCalled); // not in base handlers after shutdown
    // Pre-ready commands still work.
    f.gcode->processCommands({"M110"});
    EXPECT_EQ(f.out.back(), "ok");
}

TEST(GcodeDispatch, StatusCommandsShape) {
    Fixture f;
    f.gcode->registerCommand(
        "MY_CMD", [](GcodeCommand&) {}, false, "does a thing");
    f.ready();
    StatusMap st = f.gcode->getStatus(0.0);
    auto it = st.items.find("commands");
    ASSERT_NE(it, st.items.end());
    const auto* cmds =
        std::get_if<std::unique_ptr<StatusMap>>(&it->second.data);
    ASSERT_TRUE(cmds != nullptr);
    auto cit = cmds->get()->items.find("MY_CMD");
    ASSERT_NE(cit, cmds->get()->items.end());
    const auto* sub =
        std::get_if<std::unique_ptr<StatusMap>>(&cit->second.data);
    ASSERT_TRUE(sub != nullptr);
    EXPECT_TRUE(sub->get()->items.count("help"));
}

} // namespace
} // namespace tether::klipper::host
