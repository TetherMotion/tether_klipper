// SPDX-License-Identifier: Apache-2.0 OR MIT
// GcodeMacro.cpp — master gcode_macro module (klippy/extras/gcode_macro.py)

#include "tether/klipper/host/GcodeMacro.hpp"

#include <algorithm>
#include <cctype>

#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/PythonLiteral.hpp"
#include "tether/klipper/host/Reactor.hpp"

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

std::string upperAscii(std::string_view s)
{
    std::string out(s);
    for (char& c : out)
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return out;
}

/// RAII reset for GCodeMacro::in_script (upstream try/finally).
struct InScriptGuard {
    bool& flag;
    explicit InScriptGuard(bool& f) : flag(f) { flag = true; }
    ~InScriptGuard() { flag = false; }
};

/// IStatusPauseGuard adapter over ReactorPreventPause.
class PauseGuard final : public IStatusPauseGuard {
public:
    explicit PauseGuard(ReactorPreventPause g) : guard_(std::move(g)) {}
private:
    ReactorPreventPause guard_;
};

} // namespace

// -- detail::PrinterStatusSource -------------------------------------------------

std::vector<std::string> detail::PrinterStatusSource::statusObjectNames() const
{
    std::vector<std::string> names;
    for (const auto& [name, obj] : printer_.lookupObjects(""))
        names.push_back(name);
    return names;
}

IStatusObject* detail::PrinterStatusSource::findStatusObject(
    std::string_view name)
{
    auto obj = printer_.lookupObject(std::string(name), nullptr);
    return obj.get();
}

double detail::PrinterStatusSource::monotonicTime()
{
    return printer_.reactor().monotonic();
}

std::unique_ptr<IStatusPauseGuard> detail::PrinterStatusSource::assertNoPause()
{
    return std::make_unique<PauseGuard>(printer_.reactor().assertNoPause());
}

// -- PrinterGCodeMacro ------------------------------------------------------------

PrinterGCodeMacro::PrinterGCodeMacro(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    printer_ = config.getPrinter();
    statusSource_ =
        std::make_unique<detail::PrinterStatusSource>(*printer_);

    auto gcodeObj = printer_->lookupObject("gcode", nullptr);
    gcode_ = dynamic_cast<GcodeDispatch*>(gcodeObj.get());

    TemplateActions actions;
    actions.emergencyStop = [this](const std::string& msg) {
        // Upstream: invoke_shutdown("Shutdown due to %s" % msg)
        printer_->invokeShutdown("Shutdown due to " + msg);
    };
    actions.respondInfo = [this](const std::string& msg) {
        if (gcode_)
            gcode_->respondInfo(msg);
    };
    actions.raiseError = [this](const std::string& msg) {
        // Jinja2Cpp converts thrown std::exceptions into a generic render
        // error; record the message so renderMacroTemplate can surface the
        // upstream-style command error verbatim.
        raiseErrorMsg_ = msg;
        throw CommandError(msg);
    };
    actions.callRemoteMethod = [this](const std::string& method,
                                      StatusMap kwargs) {
        // Upstream: webhooks.call_remote_method(method, **kwargs), with
        // printer.command_error logged and consumed.
        auto webhooks = printer_->lookupObject("webhooks", nullptr);
        try
        {
            if (!webhooks)
                throw CommandError(
                    "Unable to find printer object 'webhooks'");
            webhooks->callRemoteMethod(method, std::move(kwargs));
        }
        catch (const CommandError&)
        {
            printer_->log("Remote Call Error");
        }
    };

    // Stash the actions inside the engine by wrapping render: actions are
    // per-render inputs, so keep them on the support object and merge in
    // renderMacroTemplate().
    actions_ = std::move(actions);
}

std::string PrinterGCodeMacro::loadTemplate(
    ConfigWrapper& config, const std::string& option,
    std::optional<std::string> fallback)
{
    // Upstream: name = "%s:%s" % (config.get_name(), option)
    const std::string name = config.getName() + ":" + option;
    std::string script;
    if (fallback.has_value())
        script = config.getOr(option, fallback).value_or(*fallback);
    else
        script = config.get(option);

    auto loaded = engine_.load(name, script);
    if (!loaded)
        throw ConfigError(loaded.error().message());
    return name;
}

std::expected<std::string, KlipperError> PrinterGCodeMacro::renderMacroTemplate(
    const std::string& name, std::map<std::string, StatusValue> variables,
    const ParamMap& params, const std::string& rawparams)
{
    TemplateRenderInput input;
    input.printerStatus = statusSource_.get();
    input.variables = std::move(variables);

    // params: upstream gcmd.get_command_parameters() — string dict.
    for (const auto& [k, v] : params.entries())
        input.params[k] = statusString(v);
    input.rawparams = rawparams;
    input.actions = actions_;

    raiseErrorMsg_.reset();
    auto rendered = engine_.render(name, input);
    if (!rendered && raiseErrorMsg_.has_value())
        return std::unexpected(KlipperError::gcode(*raiseErrorMsg_));
    return rendered;
}

// -- GCodeMacro ------------------------------------------------------------------

GCodeMacro::GCodeMacro(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    const std::string& sectionName = config.getName();
    auto words = splitWords(sectionName);
    if (words.size() > 2)
        throw ConfigError("Name of section '" + sectionName +
                          "' contains illegal whitespace");
    configName_ = words.size() > 1 ? words[1] : "";
    alias_ = upperAscii(configName_);

    printer_ = config.getPrinter();

    auto gcmObj = printer_->loadObject(config, "gcode_macro");
    gcodeMacro_ = dynamic_cast<PrinterGCodeMacro*>(gcmObj.get());
    if (!gcodeMacro_)
        throw ConfigError("gcode_macro support object has wrong type");

    templateName_ = gcodeMacro_->loadTemplate(config, "gcode");

    auto gcodeObj = printer_->lookupObject("gcode", nullptr);
    gcode_ = dynamic_cast<GcodeDispatch*>(gcodeObj.get());
    if (!gcode_)
        throw ConfigError("gcode object unavailable for gcode_macro");

    renameExisting_ = config.getOr("rename_existing", std::nullopt);
    description_ = config.getOr("description", std::string("G-Code macro"))
                       .value_or("G-Code macro");

    if (renameExisting_.has_value())
    {
        if (GcodeDispatch::isTraditionalGcode(alias_) !=
            GcodeDispatch::isTraditionalGcode(*renameExisting_))
            throw ConfigError(
                "G-Code macro rename of different types ('" + alias_ +
                "' vs '" + *renameExisting_ + "')");
        // Upstream registers a klippy:connect handler that performs the
        // delayed rename. Capture `this` — the object lives as long as
        // the printer.
        printer_->registerEventHandler(
            "klippy:connect",
            [this](const EventArgs&) -> StatusValue {
                handleConnect();
                return statusNull();
            });
    }
    else
    {
        gcode_->registerAsyncCommand(
            alias_,
            [this](GcodeCommand& gcmd) -> Task<void> {
                return cmd(gcmd);
            },
            false, description_);
    }

    gcode_->registerMuxCommand(
        "SET_GCODE_VARIABLE", "MACRO", configName_,
        [this](GcodeCommand& gcmd) { cmdSetGcodeVariable(gcmd); },
        "Set the value of a G-Code macro variable");

    // variable_* options -> Python literals (upstream ast.literal_eval +
    // json.dumps serializability check, which parsePythonLiteral enforces).
    for (const auto& option : config.getPrefixOptions("variable_"))
    {
        const std::string suffix = option.substr(9); // len("variable_")
        StatusValue literal;
        try
        {
            literal = parsePythonLiteral(config.get(option));
        }
        catch (const LiteralError& e)
        {
            throw ConfigError("Option '" + option + "' in section '" +
                              sectionName +
                              "' is not a valid literal: " + e.what());
        }
        variables_.emplace(suffix, std::move(literal));
    }
}

StatusMap GCodeMacro::getStatus(double eventtime)
{
    (void)eventtime;
    StatusMap out;
    for (const auto& [k, v] : variables_)
        out.items[k] = cloneStatusValue(v);
    return out;
}

std::map<std::string, StatusValue> GCodeMacro::cloneVariables() const
{
    std::map<std::string, StatusValue> out;
    for (const auto& [k, v] : variables_)
        out.emplace(k, cloneStatusValue(v));
    return out;
}

void GCodeMacro::handleConnect()
{
    // Upstream: prev_cmd = gcode.register_command(alias, None)
    //           gcode.register_command(rename_existing, prev_cmd)
    // moveCommand preserves the handler's sync/async kind — PAUSE and
    // CANCEL_PRINT are async commands, which the sync-only
    // registerCommand lookup cannot return.
    if (!gcode_->moveCommand(alias_, *renameExisting_))
        throw ConfigError("Existing command '" + alias_ +
                          "' not found in gcode_macro rename");
    gcode_->registerAsyncCommand(
        alias_,
        [this](GcodeCommand& gcmd) -> Task<void> {
            return cmd(gcmd);
        },
        false, description_);
}

Task<void> GCodeMacro::cmd(GcodeCommand& gcmd)
{
    if (inScript_)
        throw CommandError("Macro " + alias_ + " called recursively");

    InScriptGuard guard(inScript_);

    auto rendered = gcodeMacro_->renderMacroTemplate(
        templateName_, cloneVariables(), gcmd.params(), gcmd.rawParams());
    if (!rendered)
        throw CommandError(rendered.error().message());
    // Upstream run_script_from_command executes the template lines
    // inline in the calling gcode context: _process_commands blocks the
    // current greenlet until every line (incl. async homing waits) is
    // done. The port must NOT use the fire-and-forget
    // processCommands() batching here — the outer command stream would
    // continue immediately and concurrent macro expansions interleave
    // (e.g. a second G28 reassigning PrinterHoming::homeTask_ destroys
    // the in-flight homing coroutine chain mid-drip). Awaiting
    // processCommandsAsync inline preserves the upstream ordering:
    // the outer batch suspension resumes only once the whole template
    // has been processed.
    std::vector<std::string> lines;
    size_t start = 0;
    while (true) {
        const size_t nl = rendered->find('\n', start);
        if (nl == std::string::npos) {
            lines.push_back(rendered->substr(start));
            break;
        }
        lines.push_back(rendered->substr(start, nl - start));
        start = nl + 1;
    }
    co_await gcode_->processCommandsAsync(std::move(lines), false);
}

void GCodeMacro::cmdSetGcodeVariable(GcodeCommand& gcmd)
{
    const std::string variable = gcmd.get("VARIABLE");
    const std::string value = gcmd.get("VALUE");
    if (variables_.find(variable) == variables_.end())
        throw CommandError("Unknown gcode_macro variable '" + variable +
                           "'");

    StatusValue literal;
    try
    {
        literal = parsePythonLiteral(value);
    }
    catch (const LiteralError& e)
    {
        throw CommandError("Unable to parse '" + value +
                           "' as a literal: " + e.what() + " in '" +
                           gcmd.commandLine() + "'");
    }

    // Upstream copies the dict then reassigns (atomic variable swap).
    auto updated = cloneVariables();
    updated[variable] = std::move(literal);
    variables_ = std::move(updated);
}

void registerGcodeMacroModule(ModuleRegistry& registry)
{
    registry.registerModule(
        "gcode_macro", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterGCodeMacro>(config);
        },
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<GCodeMacro>(config);
        });
}

} // namespace tether::klipper::host
