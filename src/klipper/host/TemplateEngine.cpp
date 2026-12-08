#include "tether/klipper/host/TemplateEngine.hpp"

#include <jinja2cpp/error_info.h>
#include <jinja2cpp/template.h>
#include <jinja2cpp/value.h>

#include <algorithm>
#include <cctype>
#include <exception>
#include <optional>
#include <stdexcept>
#include <unordered_map>
#include <utility>

namespace tether::klipper::host {
namespace {

class UnknownPrinterObject : public std::exception {
public:
    explicit UnknownPrinterObject(std::string name)
        : message_("Unknown printer object '" + std::move(name) + "'") {}
    const char* what() const noexcept override { return message_.c_str(); }
private:
    std::string message_;
};

std::string trim(std::string_view value) {
    size_t first = 0;
    while (first < value.size() && std::isspace(static_cast<unsigned char>(value[first]))) ++first;
    size_t last = value.size();
    while (last > first && std::isspace(static_cast<unsigned char>(value[last - 1]))) --last;
    return std::string(value.substr(first, last - first));
}

jinja2::Value statusToJinja(const StatusValue& value) {
    using Storage = StatusValue::Storage;

    if (const auto* v = std::get_if<bool>(&value.data)) {
        return jinja2::Value(*v);
    }
    if (const auto* v = std::get_if<int64_t>(&value.data)) {
        return jinja2::Value(*v);
    }
    if (const auto* v = std::get_if<double>(&value.data)) {
        return jinja2::Value(*v);
    }
    if (const auto* v = std::get_if<std::string>(&value.data)) {
        return jinja2::Value(*v);
    }
    if (const auto* v = std::get_if<std::unique_ptr<StatusList>>(&value.data)) {
        jinja2::ValuesList out;
        out.reserve((*v)->items.size());
        for (const auto& item : (*v)->items) {
            out.push_back(statusToJinja(item));
        }
        return jinja2::Value(std::move(out));
    }
    if (const auto* v = std::get_if<std::unique_ptr<StatusMap>>(&value.data)) {
        jinja2::ValuesMap out;
        out.reserve((*v)->items.size());
        for (const auto& [key, item] : (*v)->items) {
            out[key] = statusToJinja(item);
        }
        return jinja2::Value(std::move(out));
    }
    return jinja2::Value();
}

jinja2::ValuesMap statusFieldsToJinja(const std::map<std::string, StatusValue>& fields) {
    jinja2::ValuesMap out;
    out.reserve(fields.size());
    for (const auto& [key, value] : fields) {
        out[key] = statusToJinja(value);
    }
    return out;
}

StatusValue jinjaToStatus(const jinja2::Value& value);

StatusMap jinjaMapToStatus(const jinja2::ValuesMap& map) {
    StatusMap out;
    for (const auto& [key, item] : map) {
        out.items[key] = jinjaToStatus(item);
    }
    return out;
}

StatusValue jinjaToStatus(const jinja2::Value& value) {
    const auto& data = value.data();

    if (nonstd::get_if<jinja2::EmptyValue>(&data) != nullptr) {
        return statusNull();
    }
    if (const auto* v = nonstd::get_if<bool>(&data)) {
        return statusBool(*v);
    }
    if (const auto* v = nonstd::get_if<std::string>(&data)) {
        return statusString(*v);
    }
    if (const auto* v = nonstd::get_if<int64_t>(&data)) {
        return statusInt(*v);
    }
    if (const auto* v = nonstd::get_if<double>(&data)) {
        return statusDouble(*v);
    }
    if (const auto* v = value.getPtr<jinja2::RecWrapper<jinja2::ValuesList>>()) {
        StatusList out;
        out.items.reserve((*v)->size());
        for (const auto& item : **v) {
            out.items.push_back(jinjaToStatus(item));
        }
        return statusArray(std::move(out));
    }
    if (const auto* v = value.getPtr<jinja2::RecWrapper<jinja2::ValuesMap>>()) {
        return statusObject(jinjaMapToStatus(**v));
    }
    if (const auto* v = value.getPtr<jinja2::GenericMap>()) {
        StatusMap out;
        for (const auto& key : v->GetKeys()) {
            out.items[key] = jinjaToStatus(v->GetValueByName(key));
        }
        return statusObject(std::move(out));
    }
    return statusNull();
}

std::string jinjaToString(const jinja2::Value& value) {
    if (value.isString()) {
        return value.asString();
    }
    const auto& data = value.data();
    if (const auto* v = nonstd::get_if<bool>(&data)) {
        return *v ? "true" : "false";
    }
    if (const auto* v = nonstd::get_if<int64_t>(&data)) {
        return std::to_string(*v);
    }
    if (const auto* v = nonstd::get_if<double>(&data)) {
        return std::to_string(*v);
    }
    return {};
}

struct PrinterLookupState {
    IPrinterStatusSource* source;
    std::optional<double> eventtime;
    std::map<std::string, jinja2::Value> cache;
};

class PrinterStatusAccessor : public jinja2::IMapItemAccessor {
public:
    explicit PrinterStatusAccessor(std::shared_ptr<PrinterLookupState> state)
        : state_(std::move(state)) {}

    size_t GetSize() const override {
        return GetKeys().size();
    }

    bool HasValue(const std::string& name) const override {
        // Upstream GetStatusWrapper.__contains__ performs the full
        // __getitem__ (status query + cache) and catches only KeyError.
        // A missing object maps to KeyError -> non-membership (which the
        // subscript path turns into Undefined); other exceptions, e.g. a
        // failing get_status, propagate.
        try {
            (void)GetValueByName(name);
            return true;
        } catch (const UnknownPrinterObject&) {
            return false;
        }
    }

    jinja2::Value GetValueByName(const std::string& rawName) const override {
        const std::string name = trim(rawName);
        if (name.empty()) {
            throw UnknownPrinterObject(name);
        }

        if (auto it = state_->cache.find(name); it != state_->cache.end()) {
            return it->second;
        }

        IStatusObject* object = state_->source->findStatusObject(name);
        if (object == nullptr || !object->hasGetStatus()) {
            throw UnknownPrinterObject(name);
        }

        if (!state_->eventtime.has_value()) {
            state_->eventtime = state_->source->monotonicTime();
        }

        StatusMap status;
        {
            auto guard = state_->source->assertNoPause();
            status = object->getStatus(*state_->eventtime);
        }

        jinja2::ValuesMap fields;
        fields.reserve(status.items.size());
        for (auto& [key, value] : status.items) {
            fields[key] = statusToJinja(value);
        }

        jinja2::Value result(jinja2::ValuesMap(std::move(fields)));
        state_->cache.emplace(name, result);
        return result;
    }

    std::vector<std::string> GetKeys() const override {
        std::vector<std::string> keys;
        for (const auto& name : state_->source->statusObjectNames()) {
            if (IStatusObject* object = state_->source->findStatusObject(name);
                object != nullptr && object->hasGetStatus()) {
                keys.push_back(name);
            }
        }
        return keys;
    }

    bool IsEqual(const jinja2::IComparable& other) const override {
        const auto* rhs = dynamic_cast<const PrinterStatusAccessor*>(&other);
        return rhs != nullptr && state_.get() == rhs->state_.get();
    }

private:
    std::shared_ptr<PrinterLookupState> state_;
};

jinja2::Value contextEntryToJinja(const TemplateContextEntry& entry) {
    if (entry.callable.has_value()) {
        const TemplateCallable& spec = *entry.callable;
        jinja2::UserCallable callable;
        for (const auto& argName : spec.argNames)
            callable.argsInfo.push_back(jinja2::ArgInfo{argName, false});
        std::vector<std::string> argNames = spec.argNames;
        auto invoke = spec.invoke;
        callable.callable =
            [argNames, invoke](const jinja2::UserCallableParams& callParams)
            -> jinja2::Value {
            std::vector<StatusValue> args;
            args.reserve(argNames.size());
            for (const auto& name : argNames) {
                auto it = callParams.args.find(name);
                if (it != callParams.args.end())
                    args.push_back(jinjaToStatus(it->second));
                else
                    args.push_back(statusNull());
            }
            StatusMap kwargs;
            if (const auto* kw =
                    callParams.extraKwArgs.getPtr<
                        jinja2::RecWrapper<jinja2::ValuesMap>>()) {
                kwargs = jinjaMapToStatus(**kw);
            }
            return statusToJinja(invoke(args, kwargs));
        };
        return jinja2::Value(std::move(callable));
    }
    if (!entry.children.empty()) {
        jinja2::ValuesMap map;
        map.reserve(entry.children.size());
        for (const auto& child : entry.children)
            map[child.name] = contextEntryToJinja(child);
        return jinja2::Value(std::move(map));
    }
    return statusToJinja(entry.value);
}

jinja2::UserCallable makeAction(const TemplateActions& actions,
                                const char* name,
                                std::vector<jinja2::ArgInfo> args,
                                std::function<jinja2::Value(const jinja2::UserCallableParams&)> fn) {
    (void)name;
    jinja2::UserCallable callable;
    callable.callable = std::move(fn);
    callable.argsInfo = std::move(args);
    return callable;
}

jinja2::Value emptyStringValue() {
    return jinja2::Value(std::string());
}

// -- Upstream jinja delimiter normalization -----------------------------------
//
// Upstream Klipper (gcode_macro.py) builds its jinja2.Environment with
// block delimiters '{%'/'%}', comment delimiters '{#'/ '#}', and
// *expression* delimiters '{'/'}' (single braces).  jinja2cpp only
// supports '{{ '/'}}' expressions, and its regex-based rough tokenizer
// also mistakes delimiter pairs inside string literals (e.g. the '%}'
// in "{:>4.0%}") for block ends.  Normalize the source before loading:
//
//   * '{ expr }'                -> '{{ expr }}'
//   * '{% ... %}'/'{# ... #}'/'{{ ... }}' blocks pass through with only
//     their string literals sanitized ('{'/'}' inside them is jinja
//     syntax such as dict literals and must not be rewritten)
//   * inside jinja string literals, adjacent delimiter pairs are split
//     into parenthesized ' ~ ' concatenations, preserving the rendered
//     value while keeping the tokenizer happy
//   * '{% raw %} ... {% endraw %}' interiors are copied verbatim
//
// '{{ ... }}' remains accepted as a Tether extension (upstream would
// reject it); all upstream display.cfg/menu.cfg templates use '{ ... }'.

bool isDelimiterPairAt(std::string_view s, size_t pos)
{
    static constexpr std::string_view kPairs[] = {
        "{{", "}}", "{%", "%}", "{#", "#}"};
    if (pos + 1 >= s.size())
        return false;
    for (const auto pair : kPairs)
        if (s[pos] == pair[0] && s[pos + 1] == pair[1])
            return true;
    return false;
}

/// Find the position of `close` (2 chars) scanning from `pos`, skipping
/// over '...' and "..." string literals (backslash escapes honored).
/// Returns std::string::npos when not found.
size_t findJinjaBlockEnd(const std::string& s, size_t pos,
                         std::string_view close)
{
    char quote = 0;
    bool escaped = false;
    for (size_t i = pos; i + close.size() <= s.size(); ++i)
    {
        const char c = s[i];
        if (quote != 0)
        {
            if (escaped)
                escaped = false;
            else if (c == '\\')
                escaped = true;
            else if (c == quote)
                quote = 0;
            continue;
        }
        if (c == '\'' || c == '"')
        {
            quote = c;
            continue;
        }
        if (s.compare(i, close.size(), close) == 0)
            return i;
    }
    return std::string::npos;
}

/// Sanitize jinja block *contents* (the text between delimiters):
/// string literals containing adjacent delimiter pairs are rewritten
/// as parenthesized ' ~ ' concatenations so jinja2cpp's tokenizer does
/// not see the pairs.  Rendered values are unchanged.
std::string sanitizeJinjaStrings(std::string_view text)
{
    std::string out;
    out.reserve(text.size() + 8);
    for (size_t i = 0; i < text.size();)
    {
        const char c = text[i];
        if (c != '\'' && c != '"')
        {
            out += c;
            ++i;
            continue;
        }
        // String literal: find its extent, then check the content for
        // delimiter pairs.
        size_t end = std::string::npos;
        {
            bool escaped = false;
            for (size_t j = i + 1; j < text.size(); ++j)
            {
                const char d = text[j];
                if (escaped)
                    escaped = false;
                else if (d == '\\')
                    escaped = true;
                else if (d == c)
                {
                    end = j;
                    break;
                }
            }
        }
        if (end == std::string::npos)
        {
            // Unterminated — copy the rest verbatim.
            out.append(text.substr(i));
            break;
        }
        const std::string_view content = text.substr(i + 1, end - i - 1);
        bool needsSplit = false;
        for (size_t j = 0; j + 1 < content.size(); ++j)
            if (isDelimiterPairAt(content, j))
            {
                needsSplit = true;
                break;
            }
        if (!needsSplit)
        {
            out.append(text.substr(i, end - i + 1));
            i = end + 1;
            continue;
        }
        // Split the content between each delimiter pair's two chars and
        // re-emit as ("frag" ~ "frag" ~ ...) using the same quote char.
        // Overlapping pairs (e.g. "%}}") are split at every boundary so
        // no adjacent delimiter pair survives inside a fragment.
        out += '(';
        out += c;
        size_t fragStart = 0;
        for (size_t j = 0; j < content.size(); ++j)
        {
            if (j + 1 < content.size() && isDelimiterPairAt(content, j))
            {
                // Fragment covers content[fragStart .. j] inclusive of
                // the pair's first char; next fragment starts at j+1.
                out.append(content.substr(fragStart, j + 1 - fragStart));
                out += c;
                out += " ~ ";
                out += c;
                fragStart = j + 1;
            }
        }
        out.append(content.substr(fragStart));
        out += c;
        out += ')';
        i = end + 1;
    }
    return out;
}

/// Emit a jinja block `open + sanitized(inner) + close`.  jinja2cpp
/// ignores a '%}'/'}}'/'#}' end delimiter when the preceding character
/// is a single quote (a heuristic for quotes inside strings), so pad a
/// space when the inner text ends with '\'' to keep the block closed.
void appendJinjaBlock(std::string& out, std::string_view open,
                      std::string_view inner, std::string_view close)
{
    const std::string sanitized = sanitizeJinjaStrings(inner);
    out += open;
    out += sanitized;
    if (!sanitized.empty() && sanitized.back() == '\'')
        out += ' ';
    out += close;
}

/// Normalize upstream single-brace jinja expressions for jinja2cpp.
/// See the comment block above for the rules.
std::string normalizeKlipperJinja(const std::string& source)
{
    std::string out;
    out.reserve(source.size() + 32);
    const size_t n = source.size();
    size_t i = 0;
    bool inRaw = false;
    while (i < n)
    {
        if (source[i] != '{' || i + 1 >= n)
        {
            out += source[i++];
            continue;
        }
        const char c2 = source[i + 1];
        if (inRaw)
        {
            // Inside {% raw %}: only '{% endraw %}' ends the block.
            if (c2 != '%')
            {
                out += source[i++];
                continue;
            }
            const size_t end = findJinjaBlockEnd(source, i + 2, "%}");
            if (end == std::string::npos)
            {
                out.append(source, i, n - i);
                break;
            }
            const std::string blk =
                source.substr(i, end + 2 - i);
            const std::string inner = blk.substr(2, blk.size() - 4);
            if (trim(inner) == "endraw")
            {
                out += blk;
                inRaw = false;
            }
            else
            {
                out += blk;
            }
            i = end + 2;
            continue;
        }
        if (c2 == '%')
        {
            const size_t end = findJinjaBlockEnd(source, i + 2, "%}");
            if (end == std::string::npos)
            {
                out.append(source, i, n - i);
                break;
            }
            const std::string blk = source.substr(i, end + 2 - i);
            const std::string inner = blk.substr(2, blk.size() - 4);
            if (trim(inner) == "raw")
            {
                out += blk;
                inRaw = true;
            }
            else
            {
                appendJinjaBlock(out, "{%", inner, "%}");
            }
            i = end + 2;
            continue;
        }
        if (c2 == '#')
        {
            const size_t end = findJinjaBlockEnd(source, i + 2, "#}");
            if (end == std::string::npos)
            {
                out.append(source, i, n - i);
                break;
            }
            const std::string blk = source.substr(i, end + 2 - i);
            const std::string inner = blk.substr(2, blk.size() - 4);
            appendJinjaBlock(out, "{#", inner, "#}");
            i = end + 2;
            continue;
        }
        if (c2 == '{')
        {
            const size_t end = findJinjaBlockEnd(source, i + 2, "}}");
            if (end == std::string::npos)
            {
                out.append(source, i, n - i);
                break;
            }
            const std::string blk = source.substr(i, end + 2 - i);
            const std::string inner = blk.substr(2, blk.size() - 4);
            appendJinjaBlock(out, "{{", inner, "}}");
            i = end + 2;
            continue;
        }
        // Single-brace expression: '{ expr }' -> '{{ expr }}'.
        const size_t end = findJinjaBlockEnd(source, i + 1, "}");
        if (end == std::string::npos)
        {
            out.append(source, i, n - i);
            break;
        }
        const std::string inner = source.substr(i + 1, end - i - 1);
        appendJinjaBlock(out, "{{", inner, "}}");
        i = end + 1;
    }
    return out;
}

void addAction(jinja2::ValuesMap& params,
               const char* name,
               jinja2::UserCallable callable) {
    params[name] = jinja2::Value(std::move(callable));
}

} // namespace

struct TemplateEngine::Impl {
    std::unordered_map<std::string, jinja2::Template> templates;
};

TemplateEngine::TemplateEngine()
    : impl_(std::make_unique<Impl>()) {}

TemplateEngine::~TemplateEngine() = default;

TemplateEngine::TemplateEngine(TemplateEngine&&) noexcept = default;
TemplateEngine& TemplateEngine::operator=(TemplateEngine&&) noexcept = default;

std::expected<void, KlipperError> TemplateEngine::load(const std::string& name,
                                                       const std::string& source) {
    jinja2::Template tpl;
    const std::string normalized = normalizeKlipperJinja(source);
    auto result = tpl.Load(normalized, name);
    if (!result) {
        // Upstream TemplateSyntaxError format:
        //   "Error loading template 'name'\nline N: <source line> # <msg>"
        const auto& err = result.error();
        const auto loc = err.GetErrorLocation();
        if (loc.line > 0)
        {
            std::string srcline;
            size_t pos = 0;
            for (unsigned ln = 1; ln <= loc.line; ++ln)
            {
                size_t nl = source.find('\n', pos);
                std::string_view row = nl == std::string::npos
                    ? std::string_view(source).substr(pos)
                    : std::string_view(source).substr(pos, nl - pos);
                if (ln == loc.line)
                    srcline = std::string(row);
                if (nl == std::string::npos)
                    break;
                pos = nl + 1;
            }
            return std::unexpected(KlipperError::config(
                "Error loading template '" + name + "'\nline " +
                std::to_string(loc.line) + ": " + srcline + " # " +
                err.ToString()));
        }
        return std::unexpected(KlipperError::config(
            "Error loading template '" + name + "': " + err.ToString()));
    }
    impl_->templates.insert_or_assign(name, std::move(tpl));
    return {};
}

std::expected<std::string, KlipperError> TemplateEngine::render(
    const std::string& name,
    const TemplateRenderInput& input) {

    auto it = impl_->templates.find(name);
    if (it == impl_->templates.end()) {
        return std::unexpected(KlipperError::gcode("Template '" + name + "' is not loaded"));
    }

    jinja2::ValuesMap params;
    params.reserve(16);

    // Macro variables first; printer/actions/params/rawparams override them,
    // matching upstream create_template_context() ordering.
    for (const auto& [key, value] : input.variables) {
        params[key] = statusToJinja(value);
    }

    if (input.printerStatus != nullptr) {
        auto state = std::make_shared<PrinterLookupState>(PrinterLookupState{
            .source = input.printerStatus,
            .eventtime = input.eventTime,
            .cache = {},
        });
        auto accessor = std::make_shared<PrinterStatusAccessor>(state);
        jinja2::GenericMap printerMap([accessor]() -> const jinja2::IMapItemAccessor* {
            return accessor.get();
        });
        params["printer"] = jinja2::Value(std::move(printerMap));
    }

    TemplateActions actions = input.actions;

    addAction(params, "action_emergency_stop",
        makeAction(actions, "action_emergency_stop",
            {jinja2::ArgInfo{"msg", false, jinja2::Value(std::string("action_emergency_stop"))}},
            [actions](const jinja2::UserCallableParams& callParams) -> jinja2::Value {
                if (actions.emergencyStop) {
                    actions.emergencyStop(jinjaToString(callParams["msg"]));
                }
                return emptyStringValue();
            }));

    addAction(params, "action_respond_info",
        makeAction(actions, "action_respond_info",
            {jinja2::ArgInfo{"msg", true}},
            [actions](const jinja2::UserCallableParams& callParams) -> jinja2::Value {
                if (actions.respondInfo) {
                    actions.respondInfo(jinjaToString(callParams["msg"]));
                }
                return emptyStringValue();
            }));

    addAction(params, "action_raise_error",
        makeAction(actions, "action_raise_error",
            {jinja2::ArgInfo{"msg", true}},
            [actions](const jinja2::UserCallableParams& callParams) -> jinja2::Value {
                const std::string msg = jinjaToString(callParams["msg"]);
                if (actions.raiseError) {
                    actions.raiseError(msg);
                }
                throw std::runtime_error(msg);
            }));

    addAction(params, "action_call_remote_method",
        makeAction(actions, "action_call_remote_method",
            {jinja2::ArgInfo{"method", true}},
            [actions](const jinja2::UserCallableParams& callParams) -> jinja2::Value {
                if (!actions.callRemoteMethod) {
                    throw std::runtime_error("action_call_remote_method is unavailable");
                }
                const std::string method = jinjaToString(callParams["method"]);
                StatusValue kwargsValue = jinjaToStatus(callParams.extraKwArgs);
                StatusMap kwargs;
                if (const auto* object = std::get_if<std::unique_ptr<StatusMap>>(&kwargsValue.data)) {
                    kwargs = std::move(**object);
                }
                actions.callRemoteMethod(method, std::move(kwargs));
                return emptyStringValue();
            }));

    if (input.includeMacroParams) {
        params["params"] = jinja2::Value(statusFieldsToJinja(input.params));
        params["rawparams"] = jinja2::Value(input.rawparams);
    }

    // Extra context entries (display/menu callables and nested dicts).
    // Merged before exposeRenderCallable so the `render` sub-context
    // (which copies `params`) also sees them, matching upstream where
    // draw_progress_bar/render live in the shared display context.
    for (const auto& entry : input.extraContext)
        params[entry.name] = contextEntryToJinja(entry);

    if (input.exposeRenderCallable) {
        // Upstream output_pin.PrinterTemplateEvaluator: the `render`
        // callable closes over the *shared* template context (printer +
        // action_* + render itself), NOT over the caller template's
        // variables/params.  Build that base context by copying the
        // assembled params and removing the per-render variable keys
        // (context keys like printer/action_*/params/rawparams are never
        // variable-supplied upstream and are kept).
        auto baseCtx = std::make_shared<jinja2::ValuesMap>(params);
        static const char* const kContextKeys[] = {
            "printer", "params", "rawparams",
            "action_emergency_stop", "action_respond_info",
            "action_raise_error", "action_call_remote_method",
        };
        for (const auto& [key, value] : input.variables) {
            (void)value;
            bool isContextKey = false;
            for (const char* ck : kContextKeys)
                if (key == ck) { isContextKey = true; break; }
            if (!isContextKey)
                baseCtx->erase(key);
        }

        TemplateEngine* engine = this;
        auto resolve = input.resolveDisplayTemplate;
        jinja2::UserCallable renderCallable;
        renderCallable.argsInfo = {jinja2::ArgInfo{"name", true}};
        renderCallable.callable =
            [engine, baseCtx, resolve](
                const jinja2::UserCallableParams& callParams)
            -> jinja2::Value {
            const std::string name = jinjaToString(callParams["name"]);
            std::optional<std::pair<std::string,
                                    std::map<std::string, StatusValue>>>
                resolved;
            if (resolve)
                resolved = resolve(name);
            if (!resolved)
                throw std::runtime_error(
                    "Unknown display_template '" + name + "'");
            const auto& [tplName, defaults] = *resolved;

            jinja2::ValuesMap sub = *baseCtx;
            // DisplayTemplate.render: param_* defaults first, then the
            // caller's **kwargs override them (upstream context.update).
            for (const auto& [k, v] : defaults)
                sub[k] = statusToJinja(v);
            if (const auto* kw =
                    callParams.extraKwArgs.getPtr<
                        jinja2::RecWrapper<jinja2::ValuesMap>>()) {
                for (const auto& [k, v] : **kw)
                    sub[k] = v;
            }
            auto tplIt = engine->impl_->templates.find(tplName);
            if (tplIt == engine->impl_->templates.end())
                throw std::runtime_error(
                    "Template '" + tplName + "' is not loaded");
            auto rendered = tplIt->second.RenderAsString(sub);
            if (!rendered)
                throw std::runtime_error(
                    "Error evaluating '" + name + "': " +
                    rendered.error().ToString());
            return jinja2::Value(rendered.value());
        };
        jinja2::Value renderValue(std::move(renderCallable));
        (*baseCtx)["render"] = renderValue;
        params["render"] = renderValue;
    }

    auto result = it->second.RenderAsString(params);
    if (!result) {
        return std::unexpected(KlipperError::gcode(
            "Error evaluating '" + name + "': " + result.error().ToString()));
    }
    return result.value();
}

} // namespace tether::klipper::host
