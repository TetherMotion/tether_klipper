#include "tether/klipper/host/GcodeDispatch.hpp"

#include <algorithm>
#include <cerrno>
#include <charconv>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <set>
#include <unistd.h>

#include "tether/klipper/host/Shlex.hpp"

namespace tether::klipper::host {
namespace {

bool isSpace(char c)
{
    return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\f' ||
           c == '\v';
}

std::string trimAscii(std::string_view s)
{
    size_t b = 0, e = s.size();
    while (b < e && isSpace(s[b]))
        ++b;
    while (e > b && isSpace(s[e - 1]))
        --e;
    return std::string(s.substr(b, e - b));
}

std::string upperAscii(std::string_view s)
{
    std::string out(s);
    for (char& c : out)
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return out;
}

std::vector<std::string> splitLines(const std::string& s)
{
    std::vector<std::string> out;
    size_t start = 0;
    while (true)
    {
        size_t nl = s.find('\n', start);
        if (nl == std::string::npos)
        {
            out.push_back(s.substr(start));
            break;
        }
        out.push_back(s.substr(start, nl - start));
        start = nl + 1;
    }
    return out;
}

/// Upstream StatusValue truthiness (Python bool()).
bool statusTruthy(const StatusValue& v)
{
    return std::visit(
        [](const auto& x) {
            using T = std::decay_t<decltype(x)>;
            if constexpr (std::is_same_v<T, std::monostate>)
                return false;
            else if constexpr (std::is_same_v<T, bool>)
                return x;
            else if constexpr (std::is_same_v<T, int64_t>)
                return x != 0;
            else if constexpr (std::is_same_v<T, double>)
                return x != 0.0;
            else if constexpr (std::is_same_v<T, std::string>)
                return !x.empty();
            else if constexpr (std::is_same_v<T, std::unique_ptr<StatusList>>)
                return !x->items.empty();
            else
                return !x->items.empty();
        },
        v.data);
}

/// Python %-10s style left-justify.
std::string pad10(const std::string& s)
{
    if (s.size() >= 10)
        return s;
    return s + std::string(10 - s.size(), ' ');
}

AsyncGcodeHandler wrapSyncHandler(GcodeHandler handler)
{
    return [handler = std::move(handler)](GcodeCommand& gcmd) mutable -> Task<void> {
        handler(gcmd);
        co_return;
    };
}

/// Upstream m112_r regex: ^(?:[nN][0-9]+)?\s*[mM]112(?:\s|$)
bool isM112Line(const std::string& line)
{
    size_t i = 0;
    // Optional N-prefix: [nN][0-9]+
    if (i < line.size() && (line[i] == 'n' || line[i] == 'N'))
    {
        size_t j = i + 1;
        if (j < line.size() && std::isdigit(static_cast<unsigned char>(line[j])))
        {
            while (j < line.size() &&
                   std::isdigit(static_cast<unsigned char>(line[j])))
                ++j;
            i = j;
        }
        // If 'N' not followed by digits it is literal text -> no match path.
        else
            return false;
    }
    while (i < line.size() && isSpace(line[i]))
        ++i;
    if (i + 3 > line.size())
        return false;
    if ((line[i] != 'm' && line[i] != 'M') ||
        line[i + 1] != '1' || line[i + 2] != '1' || line[i + 3] != '2')
        return false;
    i += 4;
    return i == line.size() || isSpace(line[i]);
}

} // namespace

// -- GcodeDispatch -----------------------------------------------------------------

GcodeDispatch::GcodeDispatch(Printer& printer)
    : PrinterObject(&printer),
      printer_(printer),
      mutex_(printer.reactor().mutex()),
      activeHandlers_(&baseHandlers_),
      activeAsyncHandlers_(&baseAsyncHandlers_)
{
    printer_.registerEventHandler(
        "klippy:ready",
        [this](const EventArgs&) -> StatusValue {
            handleReady();
            return statusNull();
        });
    printer_.registerEventHandler(
        "klippy:shutdown",
        [this](const EventArgs&) -> StatusValue {
            handleShutdown();
            return statusNull();
        });
    printer_.registerEventHandler(
        "klippy:disconnect",
        [this](const EventArgs&) -> StatusValue {
            handleDisconnect();
            return statusNull();
        });

    isFileInput_ = printer_.startArgs().debuginput.has_value() &&
                   !printer_.startArgs().debuginput->empty();

    // Pre-ready commands (upstream registers these with when_not_ready).
    registerCommand("M110",
                    [this](GcodeCommand& g) { cmdM110(g); }, true);
    registerCommand("M112",
                    [this](GcodeCommand& g) { cmdM112(g); }, true);
    registerCommand("M115",
                    [this](GcodeCommand& g) { cmdM115(g); }, true);
    registerCommand(
        "RESTART", [this](GcodeCommand& g) { cmdRestart(g); }, true,
        "Reload config file and restart host software");
    registerCommand(
        "FIRMWARE_RESTART", [this](GcodeCommand& g) { cmdFirmwareRestart(g); },
        true, "Restart firmware, host, and reload config");
    registerCommand("ECHO", [this](GcodeCommand& g) { cmdEcho(g); }, true);
    registerCommand("STATUS", [this](GcodeCommand& g) { cmdStatus(g); }, true,
                    "Report the printer status");
    registerCommand("HELP", [this](GcodeCommand& g) { cmdHelp(g); }, true,
                    "Report the list of available extended G-Code commands");
}

StatusMap GcodeDispatch::getStatus(double eventtime)
{
    (void)eventtime;
    StatusMap out;
    out.items["commands"] = statusObject(cloneStatusMap(statusCommands_));
    return out;
}

void GcodeDispatch::respondRaw(const std::string& msg)
{
    for (auto& cb : outputCallbacks_)
        cb(msg);
}

void GcodeDispatch::respondInfo(const std::string& msg, bool log)
{
    if (log)
        printer_.log(msg);
    std::string stripped = trimAscii(msg);
    std::string joined;
    bool first = true;
    for (const auto& rawLine : splitLines(stripped))
    {
        if (!first)
            joined += '\n';
        first = false;
        joined += "// " + trimAscii(rawLine);
    }
    respondRaw(joined);
}

bool GcodeDispatch::isTraditionalGcode(const std::string& cmd)
{
    // Upstream: cmd.upper().split()[0]; float(cmd[1:]); cmd[0].isupper()
    // and cmd[1].isdigit().
    std::string c = upperAscii(cmd);
    size_t sp = c.find_first_of(" \t\n\r\f\v");
    if (sp != std::string::npos)
        c.resize(sp);
    if (c.empty())
        return false;
    // float(cmd[1:]) must parse — approximate with strtod full-match.
    if (c.size() < 2)
        return false;
    std::string tail = c.substr(1);
    char* end = nullptr;
    std::strtod(tail.c_str(), &end);
    if (end == tail.c_str() || *end != '\0')
        return false;
    return std::isupper(static_cast<unsigned char>(c[0])) &&
           std::isdigit(static_cast<unsigned char>(c[1]));
}

GcodeHandler GcodeDispatch::registerCommand(
    const std::string& cmd, GcodeHandler func, bool whenNotReady,
    std::optional<std::string> desc)
{
    if (!func)
    {
        // Unregister (upstream func=None).
        GcodeHandler old;
        auto it = readyHandlers_.find(cmd);
        if (it != readyHandlers_.end())
        {
            old = std::move(it->second);
            readyHandlers_.erase(it);
        }
        baseHandlers_.erase(cmd);
        readyAsyncHandlers_.erase(cmd);
        baseAsyncHandlers_.erase(cmd);
        buildStatusCommands();
        return old;
    }
    if (readyHandlers_.count(cmd) || readyAsyncHandlers_.count(cmd))
        throw ConfigError("gcode command " + cmd + " already registered");
    if (!isTraditionalGcode(cmd))
    {
        // Extended command name validation (upstream):
        // cmd.upper()==cmd, all chars alnum-or-'_', first char not digit,
        // second char not digit.
        bool valid = !cmd.empty() && cmd == upperAscii(cmd);
        for (char ch : cmd)
            if (!(std::isalnum(static_cast<unsigned char>(ch)) || ch == '_'))
                valid = false;
        if (!cmd.empty() && std::isdigit(static_cast<unsigned char>(cmd[0])))
            valid = false;
        if (cmd.size() > 1 &&
            std::isdigit(static_cast<unsigned char>(cmd[1])))
            valid = false;
        if (!valid)
            throw ConfigError("Can't register '" + cmd +
                              "' as it is an invalid name");
        GcodeHandler orig = std::move(func);
        func = [this, orig](GcodeCommand& g) {
            getExtendedParams(g);
            orig(g);
        };
    }
    readyHandlers_[cmd] = func;
    if (whenNotReady)
        baseHandlers_[cmd] = func;
    if (desc)
        gcodeHelp_[cmd] = *desc;
    buildStatusCommands();
    return {};
}

void GcodeDispatch::registerAsyncCommand(
    const std::string& cmd, AsyncGcodeHandler func, bool whenNotReady,
    std::optional<std::string> desc)
{
    if (!func)
    {
        readyAsyncHandlers_.erase(cmd);
        baseAsyncHandlers_.erase(cmd);
        readyHandlers_.erase(cmd);
        baseHandlers_.erase(cmd);
        buildStatusCommands();
        return;
    }
    if (readyHandlers_.count(cmd) || readyAsyncHandlers_.count(cmd))
        throw ConfigError("gcode command " + cmd + " already registered");
    if (!isTraditionalGcode(cmd))
    {
        bool valid = !cmd.empty() && cmd == upperAscii(cmd);
        for (char ch : cmd)
            if (!(std::isalnum(static_cast<unsigned char>(ch)) || ch == '_'))
                valid = false;
        if (!cmd.empty() && std::isdigit(static_cast<unsigned char>(cmd[0])))
            valid = false;
        if (cmd.size() > 1 &&
            std::isdigit(static_cast<unsigned char>(cmd[1])))
            valid = false;
        if (!valid)
            throw ConfigError("Can't register '" + cmd +
                              "' as it is an invalid name");
        AsyncGcodeHandler orig = std::move(func);
        func = [this, orig](GcodeCommand& g) -> Task<void> {
            getExtendedParams(g);
            co_await orig(g);
        };
    }
    readyAsyncHandlers_[cmd] = func;
    if (whenNotReady)
        baseAsyncHandlers_[cmd] = func;
    if (desc)
        gcodeHelp_[cmd] = *desc;
    buildStatusCommands();
}

void GcodeDispatch::registerMuxCommand(
    const std::string& cmd, const std::string& key,
    std::optional<std::string> value, GcodeHandler func,
    std::optional<std::string> desc)
{
    registerAsyncMuxCommand(cmd, key, std::move(value),
                            wrapSyncHandler(std::move(func)), std::move(desc));
}

bool GcodeDispatch::moveCommand(const std::string& from,
                                const std::string& to)
{
    if (from == to)
        return false;
    if (readyHandlers_.count(to) || readyAsyncHandlers_.count(to) ||
        baseHandlers_.count(to) || baseAsyncHandlers_.count(to))
        throw ConfigError("gcode command " + to + " already registered");
    bool moved = false;
    auto moveEntries = [&](auto& readyMap, auto& baseMap) {
        for (auto* map : {&readyMap, &baseMap}) {
            auto it = map->find(from);
            if (it != map->end()) {
                (*map)[to] = std::move(it->second);
                map->erase(it);
                moved = true;
            }
        }
    };
    moveEntries(readyHandlers_, baseHandlers_);
    moveEntries(readyAsyncHandlers_, baseAsyncHandlers_);
    if (!moved)
        return false;
    buildStatusCommands();
    return true;
}

std::optional<CommandRegistration> GcodeDispatch::takeCommand(
    const std::string& cmd)
{
    CommandRegistration out;
    bool found = false;
    // when_not_ready registrations live in BOTH the ready and base
    // maps; take from whichever holds the handler and clear the twin.
    auto takeFrom = [&](auto& ready, auto& base, auto& dst) {
        auto it = ready.find(cmd);
        if (it == ready.end())
            return;
        dst = std::move(it->second);
        ready.erase(it);
        if (base.erase(cmd) != 0)
            out.whenNotReady = true;
        found = true;
    };
    takeFrom(readyHandlers_, baseHandlers_, out.sync);
    takeFrom(readyAsyncHandlers_, baseAsyncHandlers_, out.async);
    if (!found)
        return std::nullopt;
    buildStatusCommands();
    return out;
}

Task<void> invokeCommandHandler(const CommandRegistration& h,
                                GcodeCommand& gcmd)
{
    // Dispatch precedence: async handlers win over sync (see
    // processCommandsAsync).
    if (h.async) {
        co_await h.async(gcmd);
        co_return;
    }
    if (h.sync)
        h.sync(gcmd);
    co_return;
}

void GcodeDispatch::registerAsyncMuxCommand(
    const std::string& cmd, const std::string& key,
    std::optional<std::string> value, AsyncGcodeHandler func,
    std::optional<std::string> desc)
{
    auto it = muxCommands_.find(cmd);
    if (it == muxCommands_.end())
    {
        AsyncGcodeHandler handler =
            [this, cmd](GcodeCommand& g) -> Task<void> {
                co_await cmdMux(cmd, g);
            };
        registerAsyncCommand(cmd, std::move(handler), false, desc);
        MuxEntry entry;
        entry.key = key;
        it = muxCommands_.emplace(cmd, std::move(entry)).first;
    }
    MuxEntry& entry = it->second;
    if (entry.key != key)
        throw ConfigError("mux command " + cmd + " " + key + " " +
                          (value ? *value : std::string("None")) +
                          " may have only one key (" + entry.key + ")");
    for (const auto& [v, f] : entry.values)
        if (v == value)
            throw ConfigError("mux command " + cmd + " " + key + " " +
                              (value ? *value : std::string("None")) +
                              " already registered (" +
                              (v ? *v : std::string("None")) + ")");
    entry.values.emplace_back(std::move(value), std::move(func));
}

void GcodeDispatch::registerOutputHandler(GcodeOutputCallback cb)
{
    outputCallbacks_.push_back(std::move(cb));
}

void GcodeDispatch::buildStatusCommands()
{
    StatusMap commands;
    for (const auto& [cmd, handler] : *activeHandlers_)
    {
        (void)handler;
        StatusMap sub;
        auto hit = gcodeHelp_.find(cmd);
        if (hit != gcodeHelp_.end())
            sub.items["help"] = statusString(hit->second);
        commands.items[cmd] = statusObject(std::move(sub));
    }
    for (const auto& [cmd, handler] : *activeAsyncHandlers_)
    {
        (void)handler;
        StatusMap sub;
        auto hit = gcodeHelp_.find(cmd);
        if (hit != gcodeHelp_.end())
            sub.items["help"] = statusString(hit->second);
        commands.items[cmd] = statusObject(std::move(sub));
    }
    statusCommands_ = std::move(commands);
}

std::vector<std::string> GcodeDispatch::registeredCommands() const
{
    std::set<std::string> names;
    for (const auto& [cmd, _] : baseHandlers_)
        names.insert(cmd);
    for (const auto& [cmd, _] : readyHandlers_)
        names.insert(cmd);
    for (const auto& [cmd, _] : baseAsyncHandlers_)
        names.insert(cmd);
    for (const auto& [cmd, _] : readyAsyncHandlers_)
        names.insert(cmd);
    for (const auto& [cmd, _] : muxCommands_)
        names.insert(cmd);
    return {names.begin(), names.end()};
}

void GcodeDispatch::handleReady()
{
    isPrinterReady_ = true;
    activeHandlers_ = &readyHandlers_;
    activeAsyncHandlers_ = &readyAsyncHandlers_;
    buildStatusCommands();
    respondState("Ready");
}

void GcodeDispatch::handleShutdown()
{
    if (!isPrinterReady_)
        return;
    isPrinterReady_ = false;
    activeHandlers_ = &baseHandlers_;
    activeAsyncHandlers_ = &baseAsyncHandlers_;
    buildStatusCommands();
    respondState("Shutdown");
}

void GcodeDispatch::handleDisconnect()
{
    respondState("Disconnect");
}

void GcodeDispatch::respondState(const std::string& state)
{
    respondInfo("Klipper state: " + state, false);
}

void GcodeDispatch::respondError(const std::string& msg)
{
    printer_.log(msg);
    std::string stripped = trimAscii(msg);
    auto lines = splitLines(stripped);
    if (lines.size() > 1)
    {
        std::string joined;
        for (size_t i = 0; i < lines.size(); ++i)
        {
            if (i)
                joined += '\n';
            joined += lines[i];
        }
        respondInfo(joined, false);
    }
    respondRaw("!! " + trimAscii(lines.empty() ? "" : lines.front()));
    if (isFileInput_)
        printer_.requestExit(exit_reason::kErrorExit);
}

void GcodeDispatch::getExtendedParams(GcodeCommand& gcmd)
{
    std::string rawparams = gcmd.rawParams();
    std::vector<std::string> tokens;
    try
    {
        tokens = shlexTokenize(rawparams);
    }
    catch (const ShlexError&)
    {
        throw CommandError("Malformed command '" + gcmd.commandLine() + "'");
    }
    ParamMap eparams;
    for (const auto& token : tokens)
    {
        size_t eq = token.find('=');
        if (eq == std::string::npos)
            throw CommandError("Malformed command '" + gcmd.commandLine() +
                               "'");
        eparams.set(upperAscii(token.substr(0, eq)),
                    token.substr(eq + 1));
    }
    gcmd.params().clear();
    gcmd.params().merge(eparams);
}

Completion<void> GcodeDispatch::processCommands(
    const std::vector<std::string>& commands, bool needAck)
{
    Completion<void> done(printer_.reactor());
    auto task = runCommandBatch(commands, needAck, done);
    if (task.done())
    {
        // Preserve synchronous error propagation for fire-and-forget callers.
        task.await_resume();
        return done;
    }
    activeCommandTasks_.erase(
        std::remove_if(activeCommandTasks_.begin(),
                       activeCommandTasks_.end(),
                       [](const Task<void>& t) { return t.done(); }),
        activeCommandTasks_.end());
    activeCommandTasks_.push_back(std::move(task));
    return done;
}

Task<void> GcodeDispatch::runCommandBatch(std::vector<std::string> commands,
                                          bool needAck,
                                          Completion<void> done)
{
    try
    {
        co_await processCommandsAsync(std::move(commands), needAck);
    }
    catch (...)
    {
        done.complete();
        throw;
    }
    done.complete();
    co_return;
}

Task<void> GcodeDispatch::processCommandsAsync(
    std::vector<std::string> commands, bool needAck)
{
    for (const auto& input : commands)
    {
        ParsedGcodeLine parsed = parseGcodeLine(input);
        const std::string& cmd = parsed.command;
        GcodeCommand gcmd(cmd, parsed.commandLine, std::move(parsed.params),
                          needAck, this);

        GcodeHandler handler;
        auto hit = activeHandlers_->find(cmd);
        if (hit != activeHandlers_->end())
            handler = hit->second;
        AsyncGcodeHandler asyncHandler;
        auto ahit = activeAsyncHandlers_->find(cmd);
        if (ahit != activeAsyncHandlers_->end())
            asyncHandler = ahit->second;

        try
        {
            if (asyncHandler)
                co_await asyncHandler(gcmd);
            else if (handler)
                handler(gcmd);
            else
                co_await cmdDefault(gcmd);
        }
        catch (const CommandError& e)
        {
            respondError(e.what());
            printer_.sendEvent("gcode:command_error");
            if (!needAck)
                throw;
        }
        catch (...)
        {
            std::string msg =
                "Internal error on command:\"" + cmd + "\"";
            printer_.log(msg);
            printer_.invokeShutdown(msg);
            respondError(msg);
            if (!needAck)
                throw;
        }
        gcmd.ack();
    }
    co_return;
}

void GcodeDispatch::runScriptFromCommand(const std::string& script)
{
    processCommands(splitLines(script), false);
}

Task<void> GcodeDispatch::runScript(std::string script)
{
    auto guard = co_await mutex_.lock();
    co_await processCommandsAsync(splitLines(script), false);
}

std::shared_ptr<GcodeCommand> GcodeDispatch::createGcodeCommand(
    const std::string& command, const std::string& commandLine,
    const ParamMap& params)
{
    return std::make_shared<GcodeCommand>(command, commandLine, params,
                                          false, this);
}

// -- cmd_default -----------------------------------------------------------------

Task<void> GcodeDispatch::cmdDefault(GcodeCommand& gcmd)
{
    std::string cmd = gcmd.command();
    if (cmd == "M105")
    {
        // Don't warn about temperature requests when not ready.
        gcmd.ack("T:0");
        co_return;
    }
    if (cmd == "M21")
    {
        // Don't warn about sd card init when not ready.
        co_return;
    }
    if (!isPrinterReady_)
        throw CommandError(printer_.stateMessage().first);
    if (cmd.empty())
    {
        if (!gcmd.commandLine().empty())
            printer_.log(gcmd.commandLine());
        co_return;
    }
    if (cmd.find(' ') != std::string::npos)
    {
        // Handle M117/M118/M23 gcode with numeric and special characters.
        // upstream: cmd.split()[0] — first whitespace-delimited word.
        size_t ws = cmd.find_first_of(" \t\n\r\f\v");
        std::string realcmd = cmd.substr(0, ws);
        if (realcmd == "M117" || realcmd == "M118" || realcmd == "M23")
        {
            auto ahit = activeAsyncHandlers_->find(realcmd);
            if (ahit != activeAsyncHandlers_->end())
            {
                gcmd.setCommand(realcmd);
                co_await ahit->second(gcmd);
                co_return;
            }
            auto hit = activeHandlers_->find(realcmd);
            if (hit != activeHandlers_->end())
            {
                gcmd.setCommand(realcmd);
                hit->second(gcmd);
                co_return;
            }
        }
    }
    else if ((cmd == "M140" || cmd == "M104") &&
             gcmd.getFloat("S", 0.0) == 0.0)
    {
        // Don't warn about requests to turn off heaters when not present.
        co_return;
    }
    else if (cmd == "M107" ||
             (cmd == "M106" &&
              (gcmd.getFloat("S", 1.0) == 0.0 || isFileInput_)))
    {
        // Don't warn about requests to turn off fan when fan not present.
        co_return;
    }
    // Upstream respond_info default log=True file-logs the message.
    respondInfo("Unknown command:\"" + cmd + "\"");
    co_return;
}

// -- mux -------------------------------------------------------------------------

Task<void> GcodeDispatch::cmdMux(std::string command,
                                 GcodeCommand& gcmd)
{
    auto it = muxCommands_.find(command);
    if (it == muxCommands_.end())
        co_return;
    const MuxEntry& entry = it->second;
    bool hasNull = false;
    for (const auto& [v, f] : entry.values)
        if (!v)
            hasNull = true;
    std::optional<std::string> keyParam;
    if (hasNull)
    {
        const std::string* raw = gcmd.params().find(entry.key);
        if (raw)
            keyParam = *raw;
    }
    else
    {
        keyParam = gcmd.get(entry.key);
    }

    for (const auto& [v, f] : entry.values)
    {
        if (v == keyParam || (!v && !keyParam))
        {
            co_await f(gcmd);
            co_return;
        }
    }

    // Build upstream-style error with suggestions.
    std::vector<std::string> keys;
    std::string guess;
    for (const auto& [v, f] : entry.values)
    {
        if (!v)
            continue;
        keys.push_back("'" + *v + "'");
        if (keyParam && !keyParam->empty() &&
            v->find(*keyParam) != std::string::npos)
            guess = ". Did you mean '" + *v + "'?";
    }
    if (guess.empty())
    {
        std::string joined;
        for (size_t i = 0; i < keys.size(); ++i)
        {
            if (i)
                joined += ", ";
            joined += keys[i];
        }
        guess = ". Options: " + joined;
    }
    throw CommandError("The value '" + (keyParam ? *keyParam : std::string("None")) +
                       "' is not valid for " + entry.key + guess);
}

// -- Builtin commands ---------------------------------------------------------------

void GcodeDispatch::cmdM110(GcodeCommand& gcmd) { (void)gcmd; }

void GcodeDispatch::cmdM112(GcodeCommand& gcmd)
{
    (void)gcmd;
    printer_.invokeShutdown("Shutdown due to M112 command");
}

void GcodeDispatch::cmdM115(GcodeCommand& gcmd)
{
    std::string ver = printer_.startArgs()["software_version"];
    std::string msg = "FIRMWARE_NAME:Klipper FIRMWARE_VERSION:" + ver;
    bool didAck = gcmd.ack(msg);
    if (!didAck)
        respondInfo(msg);
}

void GcodeDispatch::requestRestart(const std::string& result)
{
    if (isPrinterReady_)
    {
        auto th = printer_.lookupObject("toolhead", nullptr);
        if (th)
        {
            double printTime = th->getLastMoveTime();
            EventArgs args;
            args.push_back(statusDouble(printTime));
            printer_.sendEvent("gcode:request_restart", args);
            th->dwell(0.500);
            th->waitMoves();
        }
    }
    printer_.requestExit(result);
}

void GcodeDispatch::cmdRestart(GcodeCommand& gcmd)
{
    (void)gcmd;
    requestRestart(exit_reason::kRestart);
}

void GcodeDispatch::cmdFirmwareRestart(GcodeCommand& gcmd)
{
    (void)gcmd;
    requestRestart(exit_reason::kFirmwareRestart);
}

void GcodeDispatch::cmdEcho(GcodeCommand& gcmd)
{
    respondInfo(gcmd.commandLine(), false);
}

void GcodeDispatch::cmdStatus(GcodeCommand& gcmd)
{
    if (isPrinterReady_)
    {
        respondState("Ready");
        return;
    }
    std::string msg = printer_.stateMessage().first;
    // rstrip + "\nKlipper state: Not ready"
    while (!msg.empty() && isSpace(msg.back()))
        msg.pop_back();
    msg += "\nKlipper state: Not ready";
    throw CommandError(msg);
}

void GcodeDispatch::cmdHelp(GcodeCommand& gcmd)
{
    (void)gcmd;
    std::vector<std::string> lines;
    if (!isPrinterReady_)
        lines.push_back("Printer is not ready - not all commands available.");
    lines.push_back("Available extended commands:");
    // Upstream iterates sorted(self.gcode_handlers); master keeps sync and
    // async handler maps separate, so merge them into one sorted pass.
    std::set<std::string> cmds;
    for (const auto& [cmd, handler] : *activeHandlers_)
    {
        (void)handler;
        cmds.insert(cmd);
    }
    for (const auto& [cmd, handler] : *activeAsyncHandlers_)
    {
        (void)handler;
        cmds.insert(cmd);
    }
    for (const auto& cmd : cmds)
    {
        auto hit = gcodeHelp_.find(cmd);
        if (hit != gcodeHelp_.end())
            lines.push_back(pad10(cmd) + ": " + hit->second);
    }
    std::string joined;
    for (size_t i = 0; i < lines.size(); ++i)
    {
        if (i)
            joined += '\n';
        joined += lines[i];
    }
    respondInfo(joined, false);
}

// -- GCodeIO -------------------------------------------------------------------------

namespace {
constexpr size_t kGcodeReadSize = 4096;
}

GcodeIO::GcodeIO(Printer& printer)
    : PrinterObject(&printer), printer_(printer)
{
    auto gobj = printer_.lookupObject("gcode", nullptr);
    gcode_ = dynamic_cast<GcodeDispatch*>(gobj.get());
    if (gcode_)
        gcodeMutex_ = &gcode_->getMutex();
    fd_ = printer_.startArgs().gcodeFd.value_or(-1);
    isFileInput_ = printer_.startArgs().debuginput.has_value() &&
                   !printer_.startArgs().debuginput->empty();

    printer_.registerEventHandler(
        "klippy:ready",
        [this](const EventArgs&) -> StatusValue {
            handleReady();
            return statusNull();
        });
    printer_.registerEventHandler(
        "klippy:shutdown",
        [this](const EventArgs&) -> StatusValue {
            handleShutdown();
            return statusNull();
        });
    printer_.registerEventHandler(
        "klippy:analyze_shutdown",
        [this](const EventArgs& args) -> StatusValue {
            handleAnalyzeShutdown(args);
            return statusNull();
        });

    if (!isFileInput_)
    {
        if (gcode_)
            gcode_->registerOutputHandler(
                [this](const std::string& m) { respondRaw(m); });
        if (fd_ >= 0)
            fdHandle_ = printer_.reactor().registerFd(
                fd_, [this](double et) { processData(et); });
    }
}

GcodeIO::~GcodeIO()
{
    if (fdHandle_)
        printer_.reactor().unregisterFd(fdHandle_);
}

StatusMap GcodeIO::getStatus(double eventtime)
{
    (void)eventtime;
    return {};
}

std::pair<bool, std::string> GcodeIO::stats(double eventtime)
{
    (void)eventtime;
    // Upstream returns (False, "gcodein=%d").
    return {false, "gcodein=" + std::to_string(bytesRead_)};
}

void GcodeIO::handleReady()
{
    isPrinterReady_ = true;
    if (isFileInput_ && !fdHandle_ && fd_ >= 0)
        fdHandle_ = printer_.reactor().registerFd(
            fd_, [this](double et) { processData(et); });
}

void GcodeIO::handleShutdown()
{
    if (!isPrinterReady_)
        return;
    isPrinterReady_ = false;
    if (isFileInput_)
        printer_.requestExit(exit_reason::kErrorExit);
}

void GcodeIO::handleAnalyzeShutdown(const EventArgs& args)
{
    // Upstream logs "Dumping gcode input N blocks" + per-block repr.
    std::string out = "Dumping gcode input " +
                      std::to_string(inputLog_.size()) + " blocks";
    for (const auto& [et, data] : inputLog_)
    {
        char buf[64];
        std::snprintf(buf, sizeof(buf), "%f", et);
        out += "\nRead " + std::string(buf) + ": " + data;
    }
    printer_.log(out);
}

void GcodeIO::processData(double eventtime)
{
    // Read input, separate by newline, and add to pending_commands.
    char buf[kGcodeReadSize];
    ssize_t n = ::read(fd_, buf, sizeof(buf));
    if (n < 0)
    {
        printer_.log("Read g-code");
        return;
    }
    std::string bytes(buf, static_cast<size_t>(n));
    // UTF-8 decode (strict, like upstream .decode()).
    std::string data;
    {
        // Minimal strict UTF-8 validation + decode.
        size_t i = 0;
        bool ok = true;
        while (i < bytes.size() && ok)
        {
            unsigned char c = bytes[i];
            if (c < 0x80)
            {
                data += static_cast<char>(c);
                ++i;
                continue;
            }
            int need = 0;
            uint32_t cp = 0;
            if ((c & 0xE0) == 0xC0) { need = 1; cp = c & 0x1F; }
            else if ((c & 0xF0) == 0xE0) { need = 2; cp = c & 0x0F; }
            else if ((c & 0xF8) == 0xF0) { need = 3; cp = c & 0x07; }
            else { ok = false; break; }
            if (i + need >= bytes.size()) { ok = false; break; }
            for (int k = 1; k <= need; ++k)
            {
                unsigned char cc = bytes[i + k];
                if ((cc & 0xC0) != 0x80) { ok = false; break; }
                cp = (cp << 6) | (cc & 0x3F);
            }
            if (!ok)
                break;
            // Re-encode as UTF-8 (canonical) — append original bytes span.
            data.append(bytes, i, need + 1);
            i += need + 1;
        }
        if (!ok || i != bytes.size())
        {
            printer_.log("Read g-code");
            return;
        }
    }
    inputLog_.push_back({eventtime, data});
    if (inputLog_.size() > 50)
        inputLog_.pop_front();
    bytesRead_ += static_cast<uint64_t>(data.size());

    auto lines = splitLines(data);
    lines[0] = partialInput_ + lines[0];
    partialInput_ = lines.back();
    lines.pop_back();
    for (auto& l : lines)
        pendingCommands_.push_back(std::move(l));
    pipeIsActive_ = true;

    // Special handling for debug file input EOF.
    if (data.empty() && isFileInput_)
    {
        if (fdHandle_)
        {
            printer_.reactor().unregisterFd(fdHandle_);
            fdHandle_.reset();
        }
        if (!isProcessingData_)
            doDebuginputExit();
        return;
    }

    // Handle case where multiple commands pending: check for M112
    // out-of-order (upstream scans the newly read lines).
    if (pendingCommands_.size() < 20)
        for (const auto& line : lines)
            if (isM112Line(line) && gcode_)
            {
                GcodeCommand m112("M112", "M112", ParamMap{}, false,
                                  nullptr);
                gcode_->cmdM112(m112);
            }

    if (isProcessingData_)
    {
        if (pendingCommands_.size() >= 20 && fdHandle_)
        {
            // Stop reading input until the backlog drains.
            printer_.reactor().unregisterFd(fdHandle_);
            fdHandle_.reset();
        }
        return;
    }

    // Process commands. Like upstream, the gcode mutex is held while the
    // pending-command drain is active (including across async waits).
    isProcessingData_ = true;
    processPendingTask_ = processPendingCommands();
}

Task<void> GcodeIO::processPendingCommands()
{
    ReactorMutex::Guard guard;
    if (gcodeMutex_)
        guard = co_await gcodeMutex_->lock();
    try
    {
        while (!pendingCommands_.empty())
        {
            std::vector<std::string> batch;
            batch.swap(pendingCommands_);
            if (gcode_)
                co_await gcode_->processCommands(batch, true);
        }
    }
    catch (...)
    {
        printer_.log("Internal error processing g-code input");
    }
    isProcessingData_ = false;
    if (!fdHandle_ && fd_ >= 0)
        fdHandle_ = printer_.reactor().registerFd(
            fd_, [this](double et) { processData(et); });
    co_return;
}

void GcodeIO::respondRaw(const std::string& msg)
{
    if (!pipeIsActive_ || fd_ < 0)
        return;
    std::string out = msg + "\n";
    ssize_t n = ::write(fd_, out.data(), out.size());
    if (n < 0)
    {
        printer_.log("Write g-code response");
        pipeIsActive_ = false;
    }
}

void GcodeIO::doDebuginputExit()
{
    // Upstream blocks in a pause() loop until every
    // 'gcode:debuginput_exit' handler returns truthy. A synchronous pause is
    // not legal inside reactor dispatch, so we re-check on a self-
    // rescheduling 10ms timer instead — same retry semantics, but the
    // reactor stays live (handlers may complete via other callbacks).
    printer_.reactor().registerTimer(
        [this](double et) -> double {
            auto results = printer_.sendEvent("gcode:debuginput_exit");
            bool all = true;
            for (const auto& r : results)
                if (!statusTruthy(r))
                    all = false;
            if (all)
            {
                if (gcode_)
                    gcode_->requestRestart(exit_reason::kExit);
                return Reactor::NEVER;
            }
            return et + 0.010;
        },
        printer_.reactor().monotonic());
}

// -- Registration ----------------------------------------------------------------------------

void addEarlyPrinterObjects(Printer& printer)
{
    printer.addObject("gcode",
                      std::make_shared<GcodeDispatch>(printer));
    printer.addObject("gcode_io", std::make_shared<GcodeIO>(printer));
}

} // namespace tether::klipper::host
