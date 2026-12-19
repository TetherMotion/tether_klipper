// SPDX-License-Identifier: Apache-2.0 OR MIT
// UtilityModules.cpp — master ports of klippy/extras utility modules
// (KLIPPY-067): save_variables, delayed_gcode, sdcard_loop, tuning_tower,
// idle_timeout, garbage_collection.
//
// Upstream sources (pinned Klipper commit ce7002bedf37e938bb483572949f3703ac6476cb):
//   klippy/extras/save_variables.py
//   klippy/extras/delayed_gcode.py
//   klippy/extras/sdcard_loop.py
//   klippy/extras/tuning_tower.py
//   klippy/extras/idle_timeout.py
//   klippy/extras/garbage_collection.py

#include "tether/klipper/host/UtilityModules.hpp"

#include <charconv>
#include <cmath>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <expected>
#include <filesystem>
#include <format>
#include <fstream>
#include <sstream>

#include "tether/klipper/KlipperError.hpp"
#include "tether/klipper/host/AioExecutor.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMacro.hpp"
#include "tether/klipper/host/GcodeMove.hpp"
#include "tether/klipper/host/PythonLiteral.hpp"
#include "tether/klipper/host/TemplateEngine.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/host/VirtualSdcard.hpp"

namespace tether::klipper::host {
namespace {

std::vector<std::string> splitWords(const std::string& s)
{
    std::vector<std::string> out;
    size_t i = 0;
    while (i < s.size())
    {
        while (i < s.size() &&
               std::isspace(static_cast<unsigned char>(s[i])))
            ++i;
        size_t j = i;
        while (j < s.size() &&
               !std::isspace(static_cast<unsigned char>(s[j])))
            ++j;
        if (j > i)
            out.emplace_back(s.substr(i, j - i));
        i = j;
    }
    return out;
}

std::string lowerAscii(std::string s)
{
    for (char& c : s)
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

/// os.path.expanduser subset (~ and ~/ only), matching VirtualSdcard.cpp.
std::string expandUser(const std::string& path)
{
    if (path.size() > 1 && path[0] == '~' && path[1] == '/') {
        const char* home = std::getenv("HOME");
        if (home && *home)
            return std::string(home) + path.substr(1);
    }
    return path;
}

GcodeDispatch* lookupGcode(Printer* printer)
{
    auto obj = printer->lookupObject("gcode", nullptr);
    auto* gcode = dynamic_cast<GcodeDispatch*>(obj.get());
    if (!gcode)
        throw ConfigError("utility module requires the 'gcode' object");
    return gcode;
}

PrinterGCodeMacro* loadGcodeMacro(Printer* printer, ConfigWrapper& config)
{
    // Upstream: printer.load_object(config, 'gcode_macro') — succeeds even
    // without a [gcode_macro] section (the support object reads no
    // options), matching upstream config.getsection semantics.
    auto obj = printer->loadObject(config, "gcode_macro");
    auto* gcm = dynamic_cast<PrinterGCodeMacro*>(obj.get());
    if (!gcm)
        throw ConfigError("'gcode_macro' object has wrong type");
    return gcm;
}

/**
 * @brief Render a template with the upstream TemplateWrapper.render()
 * context (printer status wrapper + action_* only — no params/rawparams/
 * variables), matching gcode_macro.load_template().render().
 */
std::expected<std::string, KlipperError>
renderTemplateContext(PrinterGCodeMacro* gcm, const std::string& name)
{
    TemplateRenderInput input;
    input.printerStatus = gcm->statusSource();
    input.actions = gcm->templateActions();
    input.includeMacroParams = false;
    return gcm->engine().render(name, input);
}

/// Upstream gcode.run_script(script): dispatch under the gcode mutex.
/// Fire-and-forget on the reactor thread (command errors are reported
/// per-line by the dispatcher and never propagate, matching upstream).
void spawnRunScript(GcodeDispatch* gcode, const std::string& script)
{
    auto task = gcode->runScript(script);
    task.detach();
}

/// Upstream gcmd.get_float(name, minval=...) with NO default: required
/// parameter, range-checked.
double requiredFloat(GcodeCommand& gcmd, const std::string& name,
                     std::optional<double> minval = std::nullopt,
                     std::optional<double> maxval = std::nullopt,
                     std::optional<double> above = std::nullopt,
                     std::optional<double> below = std::nullopt)
{
    if (gcmd.params().find(name) == nullptr)
        return gcmd.getFloat(name); // throws the missing-parameter error
    return gcmd.getFloat(name, 0.0, minval, maxval, above, below);
}

/// Upstream gcmd.get_int(name, minval=...) with NO default.
int64_t requiredInt(GcodeCommand& gcmd, const std::string& name,
                    std::optional<int64_t> minval = std::nullopt,
                    std::optional<int64_t> maxval = std::nullopt)
{
    if (gcmd.params().find(name) == nullptr)
        return gcmd.getInt(name); // throws the missing-parameter error
    return gcmd.getInt(name, 0, minval, maxval);
}

// -- Python literal repr (save_variables file format) -------------------------

/// repr() of a Python string: prefer single quotes, switch to double
/// quotes when the value contains ' but not ".
std::string pythonStrRepr(const std::string& s)
{
    const bool hasSingle = s.find('\'') != std::string::npos;
    const bool hasDouble = s.find('"') != std::string::npos;
    const char quote = (hasSingle && !hasDouble) ? '"' : '\'';
    std::string out;
    out.push_back(quote);
    char buf[8];
    for (unsigned char c : s)
    {
        switch (c)
        {
        case '\\': out += "\\\\"; break;
        case '\n': out += "\\n"; break;
        case '\t': out += "\\t"; break;
        case '\r': out += "\\r"; break;
        default:
            if (c == static_cast<unsigned char>(quote)) {
                out.push_back('\\');
                out.push_back(static_cast<char>(c));
            } else if (c < 0x20 || c == 0x7f) {
                std::snprintf(buf, sizeof(buf), "\\x%02x", c);
                out += buf;
            } else {
                out.push_back(static_cast<char>(c));
            }
        }
    }
    out.push_back(quote);
    return out;
}

/// repr() of a StatusValue as a Python literal (inverse of
/// parsePythonLiteral).  Tuples were normalized to lists at parse time,
/// matching the JSON status vocabulary.
std::string pythonRepr(const StatusValue& v)
{
    return std::visit(
        [](const auto& x) -> std::string {
            using T = std::decay_t<decltype(x)>;
            if constexpr (std::is_same_v<T, std::monostate>) {
                return "None";
            } else if constexpr (std::is_same_v<T, bool>) {
                return x ? "True" : "False";
            } else if constexpr (std::is_same_v<T, int64_t>) {
                return std::to_string(x);
            } else if constexpr (std::is_same_v<T, double>) {
                char buf[64];
                auto res = std::to_chars(buf, buf + sizeof(buf), x,
                                          std::chars_format::general);
                std::string s(buf, res.ptr);
                // Python repr of integral floats keeps a decimal point
                // ('1.0', not '1') so literal_eval yields a float.
                if (s.find_first_of(".eEnN") == std::string::npos)
                    s += ".0";
                return s;
            } else if constexpr (std::is_same_v<T, std::string>) {
                return pythonStrRepr(x);
            } else if constexpr (std::is_same_v<
                                     T, std::unique_ptr<StatusList>>) {
                std::string out = "[";
                bool first = true;
                for (const auto& item : x->items) {
                    if (!first)
                        out += ", ";
                    first = false;
                    out += pythonRepr(item);
                }
                out += "]";
                return out;
            } else { // unique_ptr<StatusMap>
                std::string out = "{";
                bool first = true;
                for (const auto& [k, item] : x->items) {
                    if (!first)
                        out += ", ";
                    first = false;
                    out += pythonStrRepr(k);
                    out += ": ";
                    out += pythonRepr(item);
                }
                out += "}";
                return out;
            }
        },
        v.data);
}

} // namespace

// ===========================================================================
// save_variables.py
// ===========================================================================

SaveVariables::SaveVariables(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    printer_ = config.getPrinter();
    filename_ = expandUser(config.get("filename"));

    // Upstream: aio = printer.load_object(config, 'aio_executor');
    //           executor = aio.allocate_executor("save_variables")
    auto aioObj = printer_->loadObject(config, "aio_executor");
    auto* aio = dynamic_cast<AioExecutorDispatcher*>(aioObj.get());
    if (!aio)
        throw ConfigError(
            "save_variables requires an 'aio_executor' object");
    executor_ = aio->allocateExecutor("save_variables");

    // Upstream: create the file if missing, then loadVariables() with
    // command_error -> config.error mapping.
    try {
        if (!std::filesystem::exists(filename_)) {
            std::ofstream touch(filename_, std::ios::binary);
            if (!touch)
                throw std::runtime_error("cannot create file");
        }
        loadVariables();
    } catch (const CommandError& e) {
        throw ConfigError(e.what());
    } catch (const std::exception& e) {
        throw ConfigError(e.what());
    }

    lookupGcode(printer_)->registerCommand(
        "SAVE_VARIABLE",
        [this](GcodeCommand& gcmd) { cmdSaveVariable(gcmd); },
        false, "Save arbitrary variables to disk");
}

StatusMap SaveVariables::getStatus(double /*eventtime*/)
{
    StatusMap vars;
    for (const auto& [k, v] : allVariables_)
        vars.items[k] = cloneStatusValue(v);
    StatusMap out;
    out.items["variables"] = statusObject(std::move(vars));
    return out;
}

void SaveVariables::loadVariables()
{
    // Upstream wraps the whole parse in a bare except -> command_error.
    try {
        std::ifstream in(filename_, std::ios::binary);
        std::ostringstream ss;
        ss << in.rdbuf();
        ConfigFile fc =
            ConfigFileReader::buildFileconfig(ss.str(), filename_);
        std::map<std::string, StatusValue> allvars;
        if (fc.hasSection("Variables")) {
            for (const auto& name : fc.options("Variables")) {
                allvars.emplace(name,
                                parsePythonLiteral(fc.get("Variables",
                                                          name)));
            }
        }
        allVariables_ = std::move(allvars);
    } catch (...) {
        throw CommandError("Unable to parse existing variable file");
    }
}

void SaveVariables::writeVariablesFile(
    const std::map<std::string, StatusValue>& vars)
{
    // Upstream: configparser with a single [Variables] section, options
    // sorted by name, values repr()'d.
    ConfigFile fc;
    fc.addSection("Variables");
    for (const auto& [name, val] : vars)
        fc.set("Variables", name, pythonRepr(val));
    const std::string data = fc.writeToString();
    executor_->submit([this, data]() {
        std::ofstream out(filename_, std::ios::binary | std::ios::trunc);
        out << data;
        if (!out)
            throw std::runtime_error("write failed");
    });
}

void SaveVariables::cmdSaveVariable(GcodeCommand& gcmd)
{
    const std::string varname = gcmd.get("VARIABLE");
    if (varname != lowerAscii(varname))
        throw CommandError("VARIABLE must not contain upper case");
    const std::string value = gcmd.get("VALUE");
    StatusValue literal;
    try {
        literal = parsePythonLiteral(value);
    } catch (const LiteralError&) {
        throw CommandError("Unable to parse '" + value +
                           "' as a literal");
    }
    // Upstream: newvars = dict(self.allVariables) — deep copy.
    std::map<std::string, StatusValue> newvars;
    for (const auto& [k, v] : allVariables_)
        newvars.emplace(k, cloneStatusValue(v));
    newvars[varname] = std::move(literal);
    try {
        writeVariablesFile(newvars);
    } catch (...) {
        throw CommandError("Unable to save variable");
    }
    // Upstream reloads from disk so allVariables reflects the file.
    loadVariables();
}

// ===========================================================================
// delayed_gcode.py
// ===========================================================================

DelayedGcode::DelayedGcode(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    printer_ = config.getPrinter();
    const auto words = splitWords(config.getName());
    if (words.size() < 2)
        throw ConfigError("delayed_gcode section requires a name suffix");
    name_ = words[1];
    gcode_ = lookupGcode(printer_);
    gcodeMacro_ = loadGcodeMacro(printer_, config);
    templateName_ = gcodeMacro_->loadTemplate(config, "gcode");
    // Upstream: config.getfloat('initial_duration', 0., minval=0.)
    duration_ = config.getFloatOr("initial_duration", 0.0, 0.0)
                    .value_or(0.0);

    printer_->registerEventHandler(
        "klippy:ready",
        [this](const EventArgs&) -> StatusValue {
            handleReady();
            return statusNull();
        });

    gcode_->registerMuxCommand(
        "UPDATE_DELAYED_GCODE", "ID", name_,
        [this](GcodeCommand& gcmd) { cmdUpdateDelayedGcode(gcmd); },
        "Update the duration of a delayed_gcode");
}

void DelayedGcode::handleReady()
{
    // Upstream _handle_ready: register the timer at
    // monotonic()+duration (or NEVER when duration is 0).
    const double waketime =
        duration_ ? printer_->reactor().monotonic() + duration_
                  : Reactor::NEVER;
    timerHandler_ = printer_->reactor().registerTimer(
        [this](double eventtime) { return timerEvent(eventtime); },
        waketime);
}

double DelayedGcode::timerEvent(double eventtime)
{
    insideTimer_ = true;
    try {
        auto rendered = renderTemplateContext(gcodeMacro_, templateName_);
        if (!rendered)
            throw CommandError(rendered.error().message());
        spawnRunScript(gcode_, *rendered);
    } catch (const std::exception& e) {
        // Upstream: logging.exception("Script running error")
        printer_->log(std::string("Script running error: ") + e.what());
    }
    double nextwake = Reactor::NEVER;
    if (repeat_)
        nextwake = eventtime + duration_;
    insideTimer_ = false;
    repeat_ = false;
    return nextwake;
}

void DelayedGcode::cmdUpdateDelayedGcode(GcodeCommand& gcmd)
{
    // Upstream: gcmd.get_float('DURATION', minval=0.) — required.
    duration_ = requiredFloat(gcmd, "DURATION", 0.0);
    if (insideTimer_) {
        repeat_ = (duration_ != 0.);
        return;
    }
    const double waketime =
        duration_ ? printer_->reactor().monotonic() + duration_
                  : Reactor::NEVER;
    if (!timerHandler_)
        throw CommandError(
            "UPDATE_DELAYED_GCODE before klippy:ready");
    printer_->reactor().updateTimer(timerHandler_, waketime);
}

// ===========================================================================
// sdcard_loop.py
// ===========================================================================

SDCardLoop::SDCardLoop(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    printer_ = config.getPrinter();
    // Upstream: printer.load_object(config, "virtual_sdcard")
    auto sdObj = printer_->loadObject(config, "virtual_sdcard");
    sdcard_ = dynamic_cast<VirtualSdcard*>(sdObj.get());
    if (!sdcard_)
        throw ConfigError("sdcard_loop requires a 'virtual_sdcard' object");
    gcode_ = lookupGcode(printer_);

    gcode_->registerCommand(
        "SDCARD_LOOP_BEGIN",
        [this](GcodeCommand& gcmd) { cmdBegin(gcmd); },
        false, "Begins a looped section in the SD file.");
    gcode_->registerCommand(
        "SDCARD_LOOP_END",
        [this](GcodeCommand& gcmd) { cmdEnd(gcmd); },
        false, "Ends a looped section in the SD file.");
    gcode_->registerCommand(
        "SDCARD_LOOP_DESIST",
        [this](GcodeCommand& gcmd) { cmdDesist(gcmd); },
        false, "Stops iterating the current loop stack.");
}

void SDCardLoop::cmdBegin(GcodeCommand& gcmd)
{
    // Upstream: gcmd.get_int("COUNT", minval=0) — required.
    const int64_t count = requiredInt(gcmd, "COUNT", 0);
    if (!loopBegin(count))
        throw CommandError("Only permitted in SD file.");
}

void SDCardLoop::cmdEnd(GcodeCommand& gcmd)
{
    (void)gcmd;
    if (!loopEnd())
        throw CommandError("Only permitted in SD file.");
}

void SDCardLoop::cmdDesist(GcodeCommand& gcmd)
{
    (void)gcmd;
    if (!loopDesist())
        throw CommandError("Only permitted outside of a SD file.");
}

bool SDCardLoop::loopBegin(int64_t count)
{
    if (!sdcard_->isCmdFromSd())
        return false; // Can only run inside of an SD file
    loopStack_.emplace_back(count, sdcard_->getFilePosition());
    return true;
}

bool SDCardLoop::loopEnd()
{
    if (!sdcard_->isCmdFromSd())
        return false; // Can only run inside of an SD file
    if (loopStack_.empty())
        return true; // Nothing to skip back to
    auto [count, position] = loopStack_.back();
    loopStack_.pop_back();
    if (count == 0) {
        // Infinite loop: seek back and keep the entry.
        sdcard_->setFilePosition(position);
        loopStack_.emplace_back(0, position);
    } else if (count == 1) {
        // Last repeat: nothing to do.
    } else {
        // Seek back now; decrement count for the next opportunity.
        sdcard_->setFilePosition(position);
        loopStack_.emplace_back(count - 1, position);
    }
    return true;
}

bool SDCardLoop::loopDesist()
{
    if (sdcard_->isCmdFromSd())
        return false; // Can only run outside of an SD file
    printer_->log("Desisting existing SD loops");
    loopStack_.clear();
    return true;
}

// ===========================================================================
// tuning_tower.py
// ===========================================================================

TuningTower::TuningTower(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    printer_ = config.getPrinter();
    // Upstream: self.gcode_move = printer.load_object(config, "gcode_move")
    auto gmObj = printer_->loadObject(config, "gcode_move");
    gcodeMove_ = dynamic_cast<GCodeMove*>(gmObj.get());
    if (!gcodeMove_)
        throw ConfigError("tuning_tower requires a 'gcode_move' object");
    gcode_ = lookupGcode(printer_);

    gcode_->registerCommand(
        "TUNING_TOWER",
        [this](GcodeCommand& gcmd) { cmdTuningTower(gcmd); },
        false, "Tool to adjust a parameter at each Z height");
}

void TuningTower::cmdTuningTower(GcodeCommand& gcmd)
{
    if (normalTransform_ != nullptr)
        endTest();

    const std::string command = gcmd.get("COMMAND");
    const std::string parameter = gcmd.get("PARAMETER");
    start_ = gcmd.getFloat("START", 0.0);
    factor_ = gcmd.getFloat("FACTOR", 0.0);
    band_ = gcmd.getFloat("BAND", 0.0, 0.0);
    stepDelta_ = gcmd.getFloat("STEP_DELTA", 0.0);
    stepHeight_ = gcmd.getFloat("STEP_HEIGHT", 0.0, 0.0);
    skip_ = gcmd.getFloat("SKIP", 0.0, 0.0);

    if (factor_ != 0. && (stepHeight_ != 0. || stepDelta_ != 0.))
        throw CommandError(
            "Cannot specify both FACTOR and STEP_DELTA/STEP_HEIGHT");
    if ((stepDelta_ != 0.) != (stepHeight_ != 0.))
        throw CommandError("Must specify both STEP_DELTA and STEP_HEIGHT");

    // Upstream: traditional -> "%s %s%%.9f", extended -> "%s %s=%%.9f"
    commandTraditional_ = GcodeDispatch::isTraditionalGcode(command);
    commandPrefix_ = command + " " + parameter +
                     (commandTraditional_ ? "" : "=");

    normalTransform_ = gcodeMove_->setMoveTransform(this, true);
    lastZ_ = -99999999.9;
    lastCommandValue_.reset();
    lastPosition_ = getPosition();

    std::vector<std::string> parts;
    parts.push_back(std::format("start={:.6f}", start_));
    if (factor_ != 0.) {
        parts.push_back(std::format("factor={:.6f}", factor_));
        if (band_ != 0.)
            parts.push_back(std::format("band={:.6f}", band_));
    } else {
        parts.push_back(std::format("step_delta={:.6f}", stepDelta_));
        parts.push_back(std::format("step_height={:.6f}", stepHeight_));
    }
    if (skip_ != 0.)
        parts.push_back(std::format("skip={:.6f}", skip_));
    std::string msg = "Starting tuning test (";
    for (size_t i = 0; i < parts.size(); ++i) {
        if (i)
            msg += " ";
        msg += parts[i];
    }
    msg += ")";
    gcmd.responder()->respondInfo(msg);
}

Coord TuningTower::getPosition() const
{
    if (normalTransform_ == nullptr)
        return lastPosition_;
    return normalTransform_->getPosition();
}

double TuningTower::calcValue(double z) const
{
    if (skip_ != 0.)
        z = std::max(0., z - skip_);
    if (stepHeight_ != 0.)
        return start_ + stepDelta_ * std::floor(z / stepHeight_);
    if (band_ != 0.)
        z = (std::floor(z / band_) + .5) * band_;
    return start_ + z * factor_;
}

std::string TuningTower::formatCommand(double value) const
{
    // Upstream "% .9f" formatting of the computed value appended to
    // command_fmt.
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.9f", value);
    return commandPrefix_ + buf;
}

void TuningTower::move(const Coord& newPos, double speed)
{
    // Upstream captures the current transform before any end_test().
    MoveTransform* transform = normalTransform_;
    auto at = [&newPos](size_t i) -> double {
        return i < newPos.size() ? newPos[i] : 0.;
    };
    auto atLast = [this](size_t i) -> double {
        return i < lastPosition_.size() ? lastPosition_[i] : 0.;
    };
    const bool xyzChanged =
        !(at(0) == atLast(0) && at(1) == atLast(1) && at(2) == atLast(2));
    if (at(3) > atLast(3) && at(2) != lastZ_ && xyzChanged) {
        // Extrusion move at new z height
        const double z = at(2);
        if (z < lastZ_ - kCancelZDelta) {
            // Extrude at a lower z height - probably start of new print
            endTest();
        } else {
            // Process update
            const double gcodeZ = [] (GCodeMove* gm, Printer* p) {
                StatusMap st =
                    gm->getStatus(p->reactor().monotonic());
                auto it = st.items.find("gcode_position");
                if (it == st.items.end())
                    return 0.;
                const auto* list =
                    std::get_if<std::unique_ptr<StatusList>>(
                        &it->second.data);
                if (!list || !*list || (*list)->items.size() <= 2)
                    return 0.;
                const auto* d = std::get_if<double>(
                    &(*list)->items[2].data);
                return d ? *d : 0.;
            }(gcodeMove_, printer_);
            const double newval = calcValue(gcodeZ);
            lastZ_ = z;
            if (!lastCommandValue_.has_value() ||
                newval != *lastCommandValue_) {
                lastCommandValue_ = newval;
                gcode_->runScriptFromCommand(formatCommand(newval));
            }
        }
    }
    // Forward move to actual handler
    lastPosition_ = newPos;
    if (transform != nullptr)
        transform->move(newPos, speed);
}

void TuningTower::endTest()
{
    gcode_->respondInfo("Ending tuning test mode");
    if (normalTransform_ != nullptr && gcodeMove_ != nullptr)
        gcodeMove_->setMoveTransform(normalTransform_, true);
    normalTransform_ = nullptr;
}

// ===========================================================================
// idle_timeout.py
// ===========================================================================

namespace {
/// Upstream DEFAULT_IDLE_GCODE template text.
constexpr const char* kDefaultIdleGcode = R"jinja(
{% if 'heaters' in printer %}
   TURN_OFF_HEATERS
{% endif %}
M84
)jinja";
} // namespace

IdleTimeout::IdleTimeout(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    printer_ = config.getPrinter();
    reactor_ = &printer_->reactor();
    gcode_ = lookupGcode(printer_);

    // Upstream: config.getfloat('timeout', 600., above=0.)
    idleTimeout_ = config.getFloatOr("timeout", 600.0, std::nullopt,
                                     std::nullopt, 0.0)
                       .value_or(600.0);
    gcodeMacro_ = loadGcodeMacro(printer_, config);
    idleGcodeTemplate_ = gcodeMacro_->loadTemplate(
        config, "gcode", kDefaultIdleGcode);

    printer_->registerEventHandler(
        "klippy:ready",
        [this](const EventArgs&) -> StatusValue {
            handleReady();
            return statusNull();
        });

    gcode_->registerCommand(
        "SET_IDLE_TIMEOUT",
        [this](GcodeCommand& gcmd) { cmdSetIdleTimeout(gcmd); },
        false, "Set the idle timeout in seconds");
}

StatusMap IdleTimeout::getStatus(double eventtime)
{
    double printingTime = 0.;
    if (state_ == "Printing")
        printingTime = eventtime - lastPrintStartSystime_;
    StatusMap out;
    out.items["state"] = statusString(state_);
    out.items["printing_time"] = statusDouble(printingTime);
    out.items["idle_timeout"] = statusDouble(idleTimeout_);
    return out;
}

void IdleTimeout::handleReady()
{
    // Upstream: lookup_object('toolhead') (raises when missing).
    auto thObj = printer_->lookupObject("toolhead");
    toolhead_ = dynamic_cast<ToolHead*>(thObj.get());
    if (!toolhead_)
        throw ConfigError("idle_timeout requires a 'toolhead' object");
    timeoutTimer_ = reactor_->registerTimer(
        [this](double eventtime) { return timeoutHandler(eventtime); });
    printer_->registerEventHandler(
        "toolhead:sync_print_time",
        [this](const EventArgs& args) -> StatusValue {
            handleSyncPrintTime(args);
            return statusNull();
        });
}

double IdleTimeout::transitionIdleState(double eventtime)
{
    state_ = "Printing";
    try {
        auto rendered =
            renderTemplateContext(gcodeMacro_, idleGcodeTemplate_);
        if (!rendered)
            throw CommandError(rendered.error().message());
        spawnRunScript(gcode_, *rendered);
    } catch (const std::exception& e) {
        // Upstream: logging.exception("idle timeout gcode execution")
        printer_->log(std::string("idle timeout gcode execution: ") +
                      e.what());
        state_ = "Ready";
        return eventtime + 1.;
    }
    const double printTime = toolhead_->getLastMoveTime();
    state_ = "Idle";
    EventArgs args;
    args.push_back(statusDouble(printTime));
    printer_->sendEvent("idle_timeout:idle", args);
    return Reactor::NEVER;
}

double IdleTimeout::checkIdleTimeout(double eventtime)
{
    const auto [printTime, estPrintTime, lookaheadEmpty] =
        toolhead_->checkBusy(eventtime);
    const double idleTime = estPrintTime - printTime;
    if (!lookaheadEmpty || idleTime < 1.) {
        // Toolhead is busy
        return eventtime + idleTimeout_;
    }
    if (idleTime < idleTimeout_) {
        // Wait for idle timeout
        return eventtime + idleTimeout_ - idleTime;
    }
    if (gcode_->getMutex().test()) {
        // Gcode class busy
        return eventtime + 1.;
    }
    // Idle timeout has elapsed
    return transitionIdleState(eventtime);
}

double IdleTimeout::timeoutHandler(double eventtime)
{
    if (printer_->isShutdown())
        return Reactor::NEVER;
    if (state_ == "Ready")
        return checkIdleTimeout(eventtime);
    // Check if need to transition to "ready" state
    const auto [printTime, estPrintTime, lookaheadEmpty] =
        toolhead_->checkBusy(eventtime);
    const double bufferTime = std::min(2., printTime - estPrintTime);
    if (!lookaheadEmpty) {
        // Toolhead is busy
        return eventtime + kReadyTimeout + std::max(0., bufferTime);
    }
    if (bufferTime > -kReadyTimeout) {
        // Wait for ready timeout
        return eventtime + kReadyTimeout + bufferTime;
    }
    if (gcode_->getMutex().test()) {
        // Gcode class busy
        return eventtime + kReadyTimeout;
    }
    // Transition to "ready" state
    state_ = "Ready";
    EventArgs args;
    args.push_back(statusDouble(estPrintTime + kPinMinTime));
    printer_->sendEvent("idle_timeout:ready", args);
    return eventtime + idleTimeout_;
}

void IdleTimeout::handleSyncPrintTime(const EventArgs& args)
{
    if (args.size() < 3)
        return;
    const auto num = [](const StatusValue& v) -> double {
        const auto* d = std::get_if<double>(&v.data);
        return d ? *d : 0.;
    };
    const double curtime = num(args[0]);
    const double printTime = num(args[1]);
    const double estPrintTime = num(args[2]);
    if (state_ == "Printing")
        return;
    // Transition to "printing" state
    state_ = "Printing";
    lastPrintStartSystime_ = curtime;
    const double checkTime = kReadyTimeout + printTime - estPrintTime;
    reactor_->updateTimer(timeoutTimer_, curtime + checkTime);
    EventArgs evargs;
    evargs.push_back(statusDouble(estPrintTime + kPinMinTime));
    printer_->sendEvent("idle_timeout:printing", evargs);
}

void IdleTimeout::cmdSetIdleTimeout(GcodeCommand& gcmd)
{
    // Upstream: gcmd.get_float('TIMEOUT', self.idle_timeout, above=0.)
    const double timeout = gcmd.getFloat(
        "TIMEOUT", idleTimeout_, std::nullopt, std::nullopt, 0.0);
    idleTimeout_ = timeout;
    gcmd.responder()->respondInfo(
        std::format("idle_timeout: Timeout set to {:.2f} s", timeout));
    if (state_ == "Ready") {
        const double checktime = reactor_->monotonic() + timeout;
        reactor_->updateTimer(timeoutTimer_, checktime);
    }
}

// ===========================================================================
// garbage_collection.py
// ===========================================================================

GarbageCollection::GarbageCollection(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    // Port note: upstream disables CPython's cyclic GC, collects on
    // reactor idle via gc.get_count(), freezes the generation-2 heap at
    // klippy:ready, and installs a reactor latency notifier.  None of
    // those mechanisms exist in the C++ master layer (no interpreter
    // heap, no reactor idle/latency notifiers), so the module reduces
    // to the printer object itself — matching upstream, which registers
    // no commands and exposes no get_status.  The '[garbage_collection]'
    // section (a klippy default module) therefore has no options to
    // consume; config validation treats the empty section as valid via
    // the object name itself.
    (void)config;
}

// ===========================================================================
// Module registration
// ===========================================================================

void registerUtilityModules(ModuleRegistry& registry)
{
    registry.registerModule(
        "save_variables", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<SaveVariables>(config);
        });
    registry.registerModule(
        "delayed_gcode", ModuleKind::PrefixRequired,
        ModuleRegistry::Factory{},
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<DelayedGcode>(config);
        });
    registry.registerModule(
        "sdcard_loop", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<SDCardLoop>(config);
        });
    registry.registerModule(
        "tuning_tower", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<TuningTower>(config);
        });
    registry.registerModule(
        "idle_timeout", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<IdleTimeout>(config);
        });
    registry.registerModule(
        "garbage_collection", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<GarbageCollection>(config);
        });
}

} // namespace tether::klipper::host
