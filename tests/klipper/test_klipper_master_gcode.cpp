/**
 * @file test_klipper_master_gcode.cpp
 * @brief Tests for master G-code lexical parsing, GcodeCommand, shlex,
 * GcodeDispatch and GCodeIO (KLIPPY-009/010).
 */

#include <gtest/gtest.h>

#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/PythonLiteral.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/Shlex.hpp"

#include <string>
#include <unistd.h>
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

TEST(GcodeDispatch, RestartCommandNotReadySkipsRestartEvent) {
    // Upstream gcode.py GCodeDispatch.request_restart: the
    // gcode:request_restart event + toolhead dwell/wait_moves only run
    // when is_printer_ready; request_exit is unconditional.
    Fixture f;
    int restartEvents = 0;
    f.printer.registerEventHandler(
        "gcode:request_restart",
        [&](const EventArgs&) {
            ++restartEvents;
            return StatusValue{};
        });
    f.gcode->processCommands({"RESTART"});
    ASSERT_TRUE(f.printer.runResult().has_value());
    EXPECT_EQ(*f.printer.runResult(), exit_reason::kRestart);
    EXPECT_EQ(restartEvents, 0);
}

TEST(GcodeDispatch, RestartCommandReadyEmitsRequestRestart) {
    // Ready path: upstream sends gcode:request_restart with the toolhead
    // last_move_time, dwells 0.5s and waits for moves before exiting.
    Fixture f;
    // A bare PrinterObject stands in for 'toolhead' (the motion hooks
    // default to no-ops); lookup_object('toolhead') must resolve.
    f.printer.addObject("toolhead", std::make_shared<PrinterObject>());
    int restartEvents = 0;
    double lastPrintTime = -1.;
    f.printer.registerEventHandler(
        "gcode:request_restart",
        [&](const EventArgs& args) {
            ++restartEvents;
            EXPECT_FALSE(args.empty());
            if (!args.empty()) {
                if (const auto* d = std::get_if<double>(&args[0].data))
                    lastPrintTime = *d;
            }
            return StatusValue{};
        });
    f.ready();
    f.gcode->processCommands({"RESTART"});
    ASSERT_TRUE(f.printer.runResult().has_value());
    EXPECT_EQ(*f.printer.runResult(), exit_reason::kRestart);
    EXPECT_EQ(restartEvents, 1);
    EXPECT_DOUBLE_EQ(lastPrintTime, 0.0);
}

TEST(GcodeDispatch, FirmwareRestartCommandRequestsFirmwareRestart) {
    // Upstream cmd_FIRMWARE_RESTART -> request_restart('firmware_restart').
    Fixture f;
    f.printer.addObject("toolhead", std::make_shared<PrinterObject>());
    int restartEvents = 0;
    f.printer.registerEventHandler(
        "gcode:request_restart",
        [&](const EventArgs&) {
            ++restartEvents;
            return StatusValue{};
        });
    f.ready();
    f.gcode->processCommands({"FIRMWARE_RESTART"});
    ASSERT_TRUE(f.printer.runResult().has_value());
    EXPECT_EQ(*f.printer.runResult(), exit_reason::kFirmwareRestart);
    EXPECT_EQ(restartEvents, 1);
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

TEST(GcodeCommand, RawParamsUpstreamEdges) {
    // Expected values verified against upstream get_raw_command_parameters
    // at pinned ce7002bed (Python ground truth).
    Sink sink;
    auto raw = [&](const std::string& line) {
        auto p = parseGcodeLine(line);
        GcodeCommand c(p.command, p.commandLine, std::move(p.params),
                       false, &sink);
        return c.rawParams();
    };
    // '*abc' is not a checksum (non-digit suffix) -> kept verbatim, and '*'
    // itself becomes a param token upstream.
    EXPECT_EQ(raw("G1 X1*abc"), "X1*abc");
    // ' * 42' is not a checksum either (' 42' is not all digits).
    EXPECT_EQ(raw("G1 X1 * 42"), "X1 * 42");
    // Tab is whitespace for the single-space skip.
    EXPECT_EQ(raw("M104\tS200"), "S200");
    // Line number + checksum: params start after 'M104', '*33' stripped.
    EXPECT_EQ(raw("N7 M104 S200*33"), "S200");
    // Trailing tab is stripped from the command line already.
    EXPECT_EQ(raw("G28\t"), "");
    // Comment-only line: command is empty but commandline keeps ';...'.
    EXPECT_EQ(raw(";only comment"), ";only comment");
}

TEST(Shlex, PythonPosixDifferential) {
    // All expectations verified against python3 shlex.shlex(posix=True)
    // with whitespace_split=True, commenters='#;'.
    EXPECT_EQ(shlexTokenize("MACRO A=\"x y\" B=plain"),
              (std::vector<std::string>{"MACRO", "A=x y", "B=plain"}));
    EXPECT_EQ(shlexTokenize("X=\"\""),
              (std::vector<std::string>{"X="}));
    EXPECT_EQ(shlexTokenize("X='single'"),
              (std::vector<std::string>{"X=single"}));
    // '#' mid-token truncates like Python commenters.
    EXPECT_EQ(shlexTokenize("X=a#b"), (std::vector<std::string>{"X=a"}));
    EXPECT_EQ(shlexTokenize("X=\"a#b\""),
              (std::vector<std::string>{"X=a#b"}));
    EXPECT_EQ(shlexTokenize("X==double"),
              (std::vector<std::string>{"X==double"}));
    // Incomplete quote -> ShlexError -> upstream "Malformed command".
    EXPECT_THROW(shlexTokenize("X=unclosed\"quote"), ShlexError);
}

TEST(GcodeDispatch, CmdDefaultSpecialCases) {
    Fixture f;
    // M105 acks "T:0" even before ready (upstream cmd_default order).
    f.out.clear();
    f.gcode->processCommands({"M105"});
    EXPECT_EQ(f.out.back(), "ok T:0");
    // M21 is silently accepted.
    f.out.clear();
    f.gcode->processCommands({"M21"});
    EXPECT_EQ(f.out, (std::vector<std::string>{"ok"}));

    f.ready();
    f.out.clear();
    // Heater-off and fan-off requests are silently accepted.
    f.gcode->processCommands({"M140", "M104 S0", "M107", "M106 S0"});
    for (const auto& l : f.out)
        EXPECT_EQ(l, "ok");
    EXPECT_EQ(f.out.size(), 4u);
    // M106 with default S=1.0 is NOT an off request -> Unknown.
    f.out.clear();
    f.gcode->processCommands({"M106"});
    EXPECT_EQ(f.out[0], "// Unknown command:\"M106\"");
    // 'FOO BAR' parses to command 'FOO' upstream (letter tokens split);
    // a spaced command reaching cmd_default needs digit-glued text.
    f.out.clear();
    f.gcode->processCommands({"FOO BAR"});
    EXPECT_EQ(f.out[0], "// Unknown command:\"FOO\"");
    // 'G1 2 3' keeps its spaces in the command -> Unknown verbatim.
    f.out.clear();
    f.gcode->processCommands({"G1 2 3"});
    EXPECT_EQ(f.out[0], "// Unknown command:\"G1 2 3\"");
}

TEST(GcodeDispatch, CmdDefaultM117Redispatch) {
    Fixture f;
    std::string seenCmd;
    f.gcode->registerCommand(
        "M117", [&](GcodeCommand& g) { seenCmd = g.command(); });
    f.ready();
    // 'M117 123' parses as a single spaced command; cmd_default must
    // re-dispatch on the first word like upstream.
    f.gcode->processCommands({"M117 123"});
    EXPECT_EQ(seenCmd, "M117");
    EXPECT_EQ(f.out.back(), "ok");
}

TEST(GcodeDispatch, CmdDefaultNotReadyError) {
    Fixture f;
    f.out.clear();
    // Not ready: unknown traditional command raises the printer state
    // message as a command error.
    f.gcode->processCommands({"G28"});
    bool sawBang = false;
    for (const auto& l : f.out)
        if (l.rfind("!!", 0) == 0)
            sawBang = true;
    EXPECT_TRUE(sawBang);
}

TEST(GcodeDispatch, HelpOutputGloballySorted) {
    Fixture f;
    f.gcode->registerCommand("ZZZ_SYNC", [](GcodeCommand&) {}, false,
                             "z desc");
    f.gcode->registerAsyncCommand(
        "AAA_ASYNC",
        [](GcodeCommand&) -> Task<void> { co_return; },
        false, "a desc");
    f.gcode->registerCommand("MMM_SYNC", [](GcodeCommand&) {}, false,
                             "m desc");
    f.ready();
    f.out.clear();
    f.gcode->processCommands({"HELP"});
    std::string all;
    for (const auto& l : f.out)
        all += l + "\n";
    // Upstream iterates sorted(gcode_handlers); sync and async maps must
    // interleave correctly, not sync-block-then-async-block.
    const size_t a = all.find("AAA_ASYNC");
    const size_t m = all.find("MMM_SYNC");
    const size_t z = all.find("ZZZ_SYNC");
    ASSERT_NE(a, std::string::npos);
    ASSERT_NE(m, std::string::npos);
    ASSERT_NE(z, std::string::npos);
    EXPECT_LT(a, m);
    EXPECT_LT(m, z);
}

TEST(GcodeDispatch, MuxRegistrationErrors) {
    Fixture f;
    f.gcode->registerMuxCommand("MX_CMD", "KEY", "v1",
                                [](GcodeCommand&) {});
    // Different key for the same mux command -> upstream message order
    // is (cmd, key, value, prev_key).
    try
    {
        f.gcode->registerMuxCommand("MX_CMD", "OTHER_KEY", "v2",
                                    [](GcodeCommand&) {});
        FAIL() << "expected ConfigError";
    }
    catch (const ConfigError& e)
    {
        EXPECT_EQ(std::string(e.what()),
                  "mux command MX_CMD OTHER_KEY v2 may have only one "
                  "key (KEY)");
    }
    // Duplicate value -> ConfigError.
    EXPECT_THROW(f.gcode->registerMuxCommand(
                     "MX_CMD", "KEY", "v1", [](GcodeCommand&) {}),
                 ConfigError);
    // Duplicate None endpoint -> ConfigError.
    f.gcode->registerMuxCommand("MX_NULL", "KEY", std::nullopt,
                                [](GcodeCommand&) {});
    EXPECT_THROW(f.gcode->registerMuxCommand(
                     "MX_NULL", "KEY", std::nullopt,
                     [](GcodeCommand&) {}),
                 ConfigError);
}

TEST(GcodeDispatch, UnregisterSemantics) {
    Fixture f;
    // Unregistering a never-registered command returns empty, no throw.
    auto none = f.gcode->registerCommand("NO_SUCH_CMD", GcodeHandler{});
    EXPECT_FALSE(static_cast<bool>(none));
    // Unregister returns the previous handler; the name can re-register.
    f.gcode->registerCommand("TMP_UNREG", [](GcodeCommand&) {});
    auto old = f.gcode->registerCommand("TMP_UNREG", GcodeHandler{});
    EXPECT_TRUE(static_cast<bool>(old));
    EXPECT_NO_THROW(f.gcode->registerCommand("TMP_UNREG",
                                             [](GcodeCommand&) {}));
    // Unregistering a builtin returns its handler (upstream old_cmd).
    auto builtin = f.gcode->registerCommand("M110", GcodeHandler{});
    EXPECT_TRUE(static_cast<bool>(builtin));
}

TEST(GcodeIO, DebuginputEofRequestsExit) {
    int fds[2];
    ASSERT_EQ(::pipe(fds), 0);
    Reactor reactor;
    StartArgs args;
    args.debuginput = "test.gcode";
    args.gcodeFd = fds[0];
    Printer printer(reactor, args);
    addEarlyPrinterObjects(printer);

    // Feed one command then EOF (debuginput is file-like input).
    ASSERT_EQ(::write(fds[1], "M110\n", 5), 5);
    ::close(fds[1]);

    printer.sendEvent("klippy:ready");
    // Pump the reactor: the fd callback drains the line, then EOF drives
    // doDebuginputExit -> 'gcode:debuginput_exit' (no handlers -> all
    // truthy) -> request_restart('exit'), the tested equivalent of
    // upstream's blocking reactor.pause loop.
    reactor.pause(reactor.monotonic() + 0.2);

    ASSERT_TRUE(printer.runResult().has_value());
    EXPECT_EQ(*printer.runResult(), exit_reason::kExit);
    ::close(fds[0]);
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
