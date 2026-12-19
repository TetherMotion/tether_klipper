#include "tether/klipper/host/TemplateEngine.hpp"

#include <jinja2cpp/error_info.h>
#include <jinja2cpp/template.h>
#include <jinja2cpp/value.h>

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <exception>
#include <optional>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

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
    // StatusValue's monostate is Klipper's null -> Jinja2 'none'
    // (defined, falsy), distinct from jinja2cpp's EmptyValue (Undefined).
    return jinja2::Value(jinja2::NoneValue{});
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

    if (nonstd::get_if<jinja2::EmptyValue>(&data) != nullptr ||
        nonstd::get_if<jinja2::NoneValue>(&data) != nullptr) {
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

// -- Python-idiom rewriting ----------------------------------------------------
//
// Upstream Klipper templates are evaluated by real Jinja2, so they use
// Python expression semantics that jinja2cpp lacks:
//   * 'fmt' % (args)      -> _klipper_pymod('fmt', args)
//   * 'fmt'.format(args)  -> _klipper_pyformat('fmt', args)
//   * expr.strip()        -> _klipper_pystrip(expr)
// The callables are injected into every render context (see render()).
// Rewriting happens on the *text* of each jinja block's contents; the
// receiver/argument sub-expressions are rewritten recursively.

bool isJinjaSpace(char c)
{
    return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\f' ||
           c == '\v';
}

bool isIdentStart(char c)
{
    return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_';
}

bool isIdentChar(char c)
{
    return isIdentStart(c) || (c >= '0' && c <= '9');
}

/// Expression keywords that terminate a postfix chain (ternary/logical).
bool isExprKeyword(std::string_view word)
{
    return word == "if" || word == "else" || word == "and" || word == "or" ||
           word == "not" || word == "in" || word == "is";
}

/// Find the matching close for the opener at s[open] ('(', '[', '{'),
/// skipping string literals. Returns npos when unbalanced.
size_t findMatchingDelimiter(const std::string& s, size_t open)
{
    const char openCh = s[open];
    char closeCh = openCh == '(' ? ')' : openCh == '[' ? ']' : '}';
    int depth = 0;
    char quote = 0;
    bool escaped = false;
    for (size_t i = open; i < s.size(); ++i)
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
        if (c == openCh)
            ++depth;
        else if (c == closeCh && --depth == 0)
            return i;
    }
    return std::string::npos;
}

/// End (exclusive) of a string literal starting at s[start].
size_t stringLiteralEnd(const std::string& s, size_t start)
{
    const char quote = s[start];
    bool escaped = false;
    for (size_t i = start + 1; i < s.size(); ++i)
    {
        const char c = s[i];
        if (escaped)
            escaped = false;
        else if (c == '\\')
            escaped = true;
        else if (c == quote)
            return i + 1;
    }
    return s.size();
}

/// Rewrite jinja block *contents* (text between delimiters):
///  - string literals containing adjacent delimiter pairs are split
///    into parenthesized ' ~ ' concatenations (jinja2cpp's regex
///    tokenizer would otherwise see fake block ends; rendered value is
///    unchanged)
///  - Python 'fmt' % args / 'fmt'.format(args) / expr.strip() idioms are
///    rewritten to the injected _klipper_py* callables
std::string rewriteJinjaExpr(std::string_view text);

/// State for rewriteJinjaExprImpl.
struct PyRewrite {
    std::string_view text;
    std::string out;
    /// Postfix-chain tracking, one entry per bracket nesting level.
    struct Level {
        size_t inStart = std::string::npos; // input pos of chain start
        size_t outStart = 0;                // out pos before chain start
        bool active = false;
    };
    std::vector<Level> levels{Level{}};
    /// Most recent string literal (candidate '%' format string).
    bool litValid = false;
    size_t litInEnd = 0;   // input pos just past closing quote
    size_t litOutStart = 0;
    size_t litOutEnd = 0;

    Level& level() { return levels.back(); }

    void deactivate()
    {
        level().active = false;
        level().inStart = std::string::npos;
        litValid = false;
    }

    bool onlySpacesSince(size_t pos, size_t end) const
    {
        for (size_t j = pos; j < end; ++j)
            if (!isJinjaSpace(text[j]))
                return false;
        return true;
    }
};

/// Emit a string literal starting at text[i] (a quote char).  The
/// literal's *content* is checked for adjacent delimiter pairs; when
/// found it is re-emitted as a parenthesized ' ~ ' concatenation of
/// fragments (identical rendered value, but invisible to jinja2cpp's
/// regex tokenizer).  Returns input pos just past the closing quote.
size_t emitStringLiteral(PyRewrite& rw, size_t i)
{
    const char quote = rw.text[i];
    std::string_view sv = rw.text;
    // Find the closing quote (escape-aware) — sv is a view, scan it.
    size_t end = sv.size();
    {
        bool escaped = false;
        for (size_t j = i + 1; j < sv.size(); ++j)
        {
            const char d = sv[j];
            if (escaped)
                escaped = false;
            else if (d == '\\')
                escaped = true;
            else if (d == quote)
            {
                end = j;
                break;
            }
        }
    }
    const size_t litEnd = end == sv.size() ? sv.size() : end + 1;
    const std::string_view content = sv.substr(i + 1, end - i - 1);
    bool needsSplit = false;
    for (size_t j = 0; j + 1 < content.size(); ++j)
        if (isDelimiterPairAt(content, j))
        {
            needsSplit = true;
            break;
        }
    rw.litOutStart = rw.out.size();
    if (!needsSplit)
    {
        rw.out.append(sv.substr(i, litEnd - i));
    }
    else
    {
        // Split between each pair's two chars: ("f1" ~ "f2" ~ ...).
        rw.out += '(';
        rw.out += quote;
        size_t fragStart = 0;
        for (size_t j = 0; j < content.size(); ++j)
        {
            if (j + 1 < content.size() && isDelimiterPairAt(content, j))
            {
                rw.out.append(content.substr(fragStart, j + 1 - fragStart));
                rw.out += quote;
                rw.out += " ~ ";
                rw.out += quote;
                fragStart = j + 1;
            }
        }
        rw.out.append(content.substr(fragStart));
        rw.out += quote;
        rw.out += ')';
    }
    rw.litOutEnd = rw.out.size();
    rw.litInEnd = litEnd;
    rw.litValid = true;
    return litEnd;
}

/// Check for '.format(' / '.strip(' at text[pos] (the '.').  On match
/// returns the method name and sets openParen/closeParen.
bool matchJinjaMethod(const std::string_view& text, size_t pos,
                      std::string& method, size_t& openParen,
                      size_t& closeParen)
{
    static const char* const kMethods[] = {"format", "strip"};
    for (const char* m : kMethods)
    {
        const size_t mlen = std::char_traits<char>::length(m);
        if (pos + 1 + mlen > text.size() ||
            text.compare(pos + 1, mlen, m) != 0)
            continue;
        size_t j = pos + 1 + mlen;
        while (j < text.size() && isJinjaSpace(text[j]))
            ++j;
        if (j >= text.size() || text[j] != '(')
            continue;
        // '(' must be the call's open paren — the method name must be a
        // whole identifier (next char after name is '(' or space).
        const std::string whole = std::string(text);
        const size_t close = findMatchingDelimiter(whole, j);
        if (close == std::string::npos)
            continue;
        method = m;
        openParen = j;
        closeParen = close;
        return true;
    }
    return false;
}

/// Consume a "postfix primary" expression starting near pos (skipping
/// leading spaces): literal/call/subscript/identifier/number plus any
/// '.ident', '[...]', '(...)' suffixes.  Returns the end position.
size_t consumePostfixPrimary(const std::string_view& text, size_t pos)
{
    const std::string whole(text);
    size_t i = pos;
    while (i < text.size() && isJinjaSpace(text[i]))
        ++i;
    if (i >= text.size())
        return i;
    const char c = text[i];
    if (c == '\'' || c == '"')
    {
        i = stringLiteralEnd(whole, i);
    }
    else if (c == '(' || c == '[' || c == '{')
    {
        const size_t close = findMatchingDelimiter(whole, i);
        i = close == std::string::npos ? text.size() : close + 1;
    }
    else if (isIdentStart(c) || (c >= '0' && c <= '9') || c == '-' ||
             c == '+')
    {
        // identifier / number / signed number
        ++i;
        while (i < text.size() &&
               (isIdentChar(text[i]) || text[i] == '.'))
            ++i;
    }
    else
    {
        return i;
    }
    // Postfix suffixes: .ident, [...] , (...)  (no whitespace skipping —
    // upstream templates never put spaces inside postfix chains).
    for (;;)
    {
        if (i < text.size() && text[i] == '.')
        {
            size_t j = i + 1;
            if (j < text.size() && isIdentStart(text[j]))
            {
                j += 1;
                while (j < text.size() && isIdentChar(text[j]))
                    ++j;
                i = j;
                continue;
            }
            break;
        }
        if (i < text.size() &&
            (text[i] == '[' || text[i] == '(' || text[i] == '{'))
        {
            const size_t close = findMatchingDelimiter(whole, i);
            if (close == std::string::npos)
                return text.size();
            i = close + 1;
            continue;
        }
        break;
    }
    return i;
}

/// Strip a single trailing comma (and surrounding spaces) from a
/// parenthesized argument list's interior, e.g. "a, b," -> "a, b".
std::string stripTrailingComma(std::string_view inner)
{
    std::string s(inner);
    size_t e = s.find_last_not_of(" \t\r\n");
    if (e != std::string::npos && s[e] == ',')
    {
        s.erase(e);
        size_t b = s.find_last_not_of(" \t\r\n");
        s.erase(b == std::string::npos ? 0 : b + 1);
    }
    return s;
}

std::string rewriteJinjaExprImpl(std::string_view text)
{
    PyRewrite rw;
    rw.text = text;
    rw.out.reserve(text.size() + 32);
    const size_t n = text.size();
    size_t i = 0;
    while (i < n)
    {
        const char c = text[i];

        // -- string literal -------------------------------------------------
        if (c == '\'' || c == '"')
        {
            if (!rw.level().active)
            {
                rw.level().active = true;
                rw.level().inStart = i;
                rw.level().outStart = rw.out.size();
            }
            i = emitStringLiteral(rw, i);
            continue;
        }

        // -- Python 'fmt' % args -------------------------------------------
        if (c == '%' && rw.litValid && rw.onlySpacesSince(rw.litInEnd, i))
        {
            // Guard: '%' immediately before '}' can't be a format op.
            size_t j = i + 1;
            while (j < n && isJinjaSpace(text[j]))
                ++j;
            if (j < n && text[j] != '}')
            {
                const std::string whole(text);
                std::string rhs;
                size_t rhsEnd = j;
                if (j < n && text[j] == '(')
                {
                    const size_t close =
                        findMatchingDelimiter(whole, j);
                    if (close != std::string::npos)
                    {
                        rhs = stripTrailingComma(
                            text.substr(j + 1, close - j - 1));
                        rhsEnd = close + 1;
                    }
                }
                if (rhs.empty() && rhsEnd == j)
                {
                    rhsEnd = consumePostfixPrimary(text, j);
                    rhs = std::string(
                        text.substr(j, rhsEnd - j));
                }
                const std::string litExpr = rw.out.substr(
                    rw.litOutStart, rw.litOutEnd - rw.litOutStart);
                rw.out.resize(rw.litOutStart);
                rw.out += "_klipper_pymod(";
                rw.out += litExpr;
                if (!rhs.empty())
                {
                    rw.out += ", ";
                    rw.out += rewriteJinjaExpr(rhs);
                }
                rw.out += ")";
                rw.deactivate();
                i = rhsEnd;
                continue;
            }
        }

        // -- Python expr.method(args) --------------------------------------
        if (c == '.' && rw.level().active)
        {
            std::string method;
            size_t openP = 0, closeP = 0;
            if (matchJinjaMethod(text, i, method, openP, closeP))
            {
                const std::string recvExpr =
                    rw.out.substr(rw.level().outStart);
                rw.out.resize(rw.level().outStart);
                const std::string argsInner = rewriteJinjaExpr(
                    text.substr(openP + 1, closeP - openP - 1));
                if (method == "format")
                {
                    rw.out += "_klipper_pyformat((";
                    rw.out += recvExpr;
                    rw.out += ")";
                    if (!argsInner.empty())
                    {
                        rw.out += ", ";
                        rw.out += argsInner;
                    }
                    rw.out += ")";
                }
                else // strip
                {
                    rw.out += "_klipper_pystrip((";
                    rw.out += recvExpr;
                    rw.out += ")";
                    if (!argsInner.empty())
                    {
                        rw.out += ", ";
                        rw.out += argsInner;
                    }
                    rw.out += ")";
                }
                rw.deactivate();
                i = closeP + 1;
                continue;
            }
        }

        // -- generic emission ----------------------------------------------
        if (isJinjaSpace(c))
        {
            rw.out += c;
            ++i;
            continue;
        }

        rw.litValid = false;

        if (c == '(' || c == '[' || c == '{')
        {
            if (!rw.level().active)
            {
                rw.level().active = true;
                rw.level().inStart = i;
                rw.level().outStart = rw.out.size();
            }
            rw.out += c;
            rw.levels.push_back(PyRewrite::Level{});
            ++i;
            continue;
        }
        if (c == ')' || c == ']' || c == '}')
        {
            rw.out += c;
            if (rw.levels.size() > 1)
                rw.levels.pop_back();
            ++i;
            continue;
        }
        if (c == '.' )
        {
            // Part of a postfix chain only when a chain is active.
            rw.out += c;
            ++i;
            continue;
        }
        if (isIdentStart(c) || (c >= '0' && c <= '9') || c == '-' ||
            c == '+')
        {
            if (!rw.level().active)
            {
                rw.level().active = true;
                rw.level().inStart = i;
                rw.level().outStart = rw.out.size();
            }
            else
            {
                // Check whether this ident-run is an expression keyword
                // (if/else/and/or/not/in/is) that ends the chain.
                size_t j = i;
                while (j < n && isIdentChar(text[j]))
                    ++j;
                if (isExprKeyword(text.substr(i, j - i)))
                    rw.deactivate();
            }
            rw.out += c;
            ++i;
            continue;
        }
        // Operators and everything else end the postfix chain.
        rw.deactivate();
        rw.out += c;
        ++i;
    }
    return rw.out;
}

std::string rewriteJinjaExpr(std::string_view text)
{
    return rewriteJinjaExprImpl(text);
}

/// Emit a jinja block `open + sanitized(inner) + close`.  jinja2cpp
/// ignores a '%}'/'}}'/'#}' end delimiter when the preceding character
/// is a single quote (a heuristic for quotes inside strings), so pad a
/// space when the inner text ends with '\'' to keep the block closed.
void appendJinjaBlock(std::string& out, std::string_view open,
                      std::string_view inner, std::string_view close)
{
    const std::string sanitized = rewriteJinjaExpr(inner);
    out += open;
    out += sanitized;
    if (!sanitized.empty() && sanitized.back() == '\'')
        out += ' ';
    out += close;
}

/// First tag word of a '{% ... %}' block body (leading whitespace and
/// '-'/'+' whitespace-control markers stripped), lowercased.
/// "" for empty bodies.
std::string jinjaBlockTag(const std::string& inner)
{
    const size_t p = inner.find_first_not_of(" \t\r\n-+");
    if (p == std::string::npos)
        return {};
    const size_t e = inner.find_first_of(" \t\r\n", p);
    std::string tag = inner.substr(
        p, e == std::string::npos ? std::string::npos : e - p);
    for (char& c : tag)
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return tag;
}

/// True when a '{% set %}' block is the self-contained assignment form
/// ('{% set x = expr %}'); the filter/block form
/// ('{% set x | filter %} ... {% endset %}') has no top-level '='.
bool jinjaSetIsAssignment(const std::string& inner)
{
    size_t i = inner.find_first_not_of(" \t\r\n-+");
    if (i == std::string::npos || inner.compare(i, 3, "set") != 0)
        return false;
    i += 3;
    char quote = 0;
    bool escaped = false;
    for (; i < inner.size(); ++i)
    {
        const char c = inner[i];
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
        if (c == '=')
            return true;
    }
    return false;
}

/// Block tags that require a matching '{% end<tag> %}' (jinja2 set).
/// 'raw' is tracked separately via inRaw; 'set' is conditional on the
/// assignment-vs-block form.
bool jinjaBlockNeedsEnd(const std::string& tag)
{
    static constexpr const char* kTags[] = {
        "if",   "for",   "macro", "call",  "filter", "with",
        "block", "trans", "autoescape"};
    for (const char* t : kTags)
        if (tag == t)
            return true;
    return false;
}

/// Normalize upstream single-brace jinja expressions for jinja2cpp.
/// See the comment block above for the rules.
///
/// Upstream jinja2 raises TemplateSyntaxError on any unterminated
/// delimiter ('{%', '{#', '{{', or a lone '{' expression) and on EOF
/// inside an open block ('{% if %}' without '{% endif %}'); jinja2cpp
/// silently auto-closes both, so the normalizer reports them as errors
/// to preserve upstream behavior.
std::expected<std::string, std::string>
normalizeKlipperJinja(const std::string& source)
{
    std::string out;
    out.reserve(source.size() + 32);
    const size_t n = source.size();
    size_t i = 0;
    bool inRaw = false;
    // Open '{% block %}'-style tags awaiting their '{% end<tag> %}';
    // jinja2cpp auto-closes them at EOF where upstream jinja2 raises
    // TemplateSyntaxError, so balance is enforced here.
    std::vector<std::string> blockStack;
    while (i < n)
    {
        if (source[i] != '{')
        {
            out += source[i++];
            continue;
        }
        if (i + 1 >= n)
            return std::unexpected("unterminated '{' expression");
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
                return std::unexpected(
                    "unterminated '{%' block inside raw section");
            const std::string blk =
                source.substr(i, end + 2 - i);
            const std::string inner = blk.substr(2, blk.size() - 4);
            if (trim(inner) == "endraw")
                inRaw = false;
            out += blk;
            i = end + 2;
            continue;
        }
        if (c2 == '%')
        {
            const size_t end = findJinjaBlockEnd(source, i + 2, "%}");
            if (end == std::string::npos)
                return std::unexpected("unterminated '{%' block");
            const std::string blk = source.substr(i, end + 2 - i);
            const std::string inner = blk.substr(2, blk.size() - 4);
            const std::string tag = jinjaBlockTag(inner);
            if (tag == "raw")
            {
                out += blk;
                inRaw = true;
            }
            else
            {
                if (!tag.empty() && tag.rfind("end", 0) == 0)
                {
                    const std::string open = tag.substr(3);
                    if (jinjaBlockNeedsEnd(open) || open == "set")
                    {
                        if (blockStack.empty() ||
                            blockStack.back() != open)
                            return std::unexpected(
                                "unexpected '" + tag + "' block tag");
                        blockStack.pop_back();
                    }
                }
                else if (jinjaBlockNeedsEnd(tag) ||
                         (tag == "set" && !jinjaSetIsAssignment(inner)))
                {
                    blockStack.push_back(tag);
                }
                appendJinjaBlock(out, "{%", inner, "%}");
            }
            i = end + 2;
            continue;
        }
        if (c2 == '#')
        {
            const size_t end = findJinjaBlockEnd(source, i + 2, "#}");
            if (end == std::string::npos)
                return std::unexpected("unterminated '{#' comment");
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
                return std::unexpected(
                    "unterminated '{{' expression (Tether extension)");
            const std::string blk = source.substr(i, end + 2 - i);
            const std::string inner = blk.substr(2, blk.size() - 4);
            appendJinjaBlock(out, "{{", inner, "}}");
            i = end + 2;
            continue;
        }
        // Single-brace expression: '{ expr }' -> '{{ expr }}'.
        const size_t end = findJinjaBlockEnd(source, i + 1, "}");
        if (end == std::string::npos)
            return std::unexpected("unterminated '{' expression");
        const std::string inner = source.substr(i + 1, end - i - 1);
        appendJinjaBlock(out, "{{", inner, "}}");
        i = end + 1;
    }
    if (inRaw)
        return std::unexpected("unterminated '{% raw %}' block");
    if (!blockStack.empty())
        return std::unexpected(
            std::string("unexpected end of template, expected 'end") +
            blockStack.back() + "'");
    return out;
}

// -- Python %-format / str.format / str.strip shims ---------------------------
//
// Upstream templates are evaluated by real Jinja2 (Python semantics).
// jinja2cpp has no '%' operator, no str.format(), and no str.strip(), so
// rewriteJinjaExpr() maps those idioms onto three callables registered
// in every render context: _klipper_pymod, _klipper_pyformat,
// _klipper_pystrip.

/// extraPosArgs is always a jinja list Value (possibly empty); convert
/// to a vector of StatusValue.
std::vector<StatusValue> posArgsToStatus(const jinja2::Value& value)
{
    StatusValue sv = jinjaToStatus(value);
    std::vector<StatusValue> out;
    if (const auto* list =
            std::get_if<std::unique_ptr<StatusList>>(&sv.data))
    {
        out.reserve((*list)->items.size());
        for (const auto& item : (*list)->items)
            out.push_back(cloneStatusValue(item));
        return out;
    }
    if (!std::holds_alternative<std::monostate>(sv.data))
        out.push_back(std::move(sv));
    return out;
}

/// Python repr()-style float formatting (shortest round-trip, always
/// containing '.' or 'e' so integral floats print like "1.0").
std::string pyFloatStr(double v)
{
    if (std::isnan(v))
        return "nan";
    if (std::isinf(v))
        return v < 0 ? "-inf" : "inf";
    char buf[64];
    const auto res = std::to_chars(buf, buf + sizeof(buf), v);
    std::string s(buf, res.ptr);
    if (s.find_first_of(".eEnN") == std::string::npos)
        s += ".0";
    return s;
}

/// Python str() for the StatusValue subset templates use.
std::string pyStr(const StatusValue& v)
{
    return std::visit(
        [](const auto& x) -> std::string {
            using T = std::decay_t<decltype(x)>;
            if constexpr (std::is_same_v<T, std::monostate>)
                return "None";
            else if constexpr (std::is_same_v<T, bool>)
                return x ? "True" : "False";
            else if constexpr (std::is_same_v<T, int64_t>)
                return std::to_string(x);
            else if constexpr (std::is_same_v<T, double>)
                return pyFloatStr(x);
            else if constexpr (std::is_same_v<T, std::string>)
                return x;
            else if constexpr (std::is_same_v<T,
                                               std::unique_ptr<StatusList>>)
            {
                std::string out = "[";
                bool first = true;
                for (const auto& item : x->items)
                {
                    if (!first)
                        out += ", ";
                    first = false;
                    out += pyStr(item);
                }
                out += "]";
                return out;
            }
            else
            {
                std::string out = "{";
                bool first = true;
                for (const auto& [k, item] : x->items)
                {
                    if (!first)
                        out += ", ";
                    first = false;
                    out += "'" + k + "': " + pyStr(item);
                }
                out += "}";
                return out;
            }
        },
        v.data);
}

/// Numeric view of a StatusValue for %/format conversions.
struct PyNum {
    bool isDouble = false;
    int64_t i = 0;
    double d = 0.0;
};

PyNum pyNum(const StatusValue& v)
{
    if (const auto* b = std::get_if<bool>(&v.data))
        return {.isDouble = false, .i = *b ? 1 : 0, .d = *b ? 1.0 : 0.0};
    if (const auto* i = std::get_if<int64_t>(&v.data))
        return {.isDouble = false, .i = *i, .d = static_cast<double>(*i)};
    if (const auto* d = std::get_if<double>(&v.data))
        return {.isDouble = true,
                .i = static_cast<int64_t>(*d),
                .d = *d};
    if (const auto* s = std::get_if<std::string>(&v.data))
    {
        // Python '%d' % '12' fails, but tolerate numeric strings.
        char* end = nullptr;
        const long long iv = std::strtoll(s->c_str(), &end, 10);
        if (end != s->c_str() && *end == '\0')
            return {.isDouble = false, .i = iv, .d = static_cast<double>(iv)};
    }
    throw std::runtime_error("format requires a number");
}

/// snprintf into a std::string.
template <typename... Args>
std::string fmt1(const std::string& spec, Args... args)
{
    const int n = std::snprintf(nullptr, 0, spec.c_str(), args...);
    if (n < 0)
        throw std::runtime_error("format error");
    std::string buf(static_cast<size_t>(n), '\0');
    std::snprintf(buf.data(), buf.size() + 1, spec.c_str(), args...);
    return buf;
}

/// Python printf-style '%'-formatting ('%3.0f' % x, '%02d:%02d' % (...)).
std::string pythonPercentFormat(const std::string& fmt,
                                const std::vector<StatusValue>& args)
{
    std::string out;
    out.reserve(fmt.size() + 32);
    size_t argi = 0;
    auto nextArg = [&]() -> const StatusValue& {
        if (argi >= args.size())
            throw std::runtime_error(
                "not enough arguments for format string");
        return args[argi++];
    };
    for (size_t i = 0; i < fmt.size(); ++i)
    {
        if (fmt[i] != '%')
        {
            out += fmt[i];
            continue;
        }
        if (i + 1 < fmt.size() && fmt[i + 1] == '%')
        {
            out += '%';
            ++i;
            continue;
        }
        ++i;
        std::string flags;
        while (i < fmt.size() &&
               std::strchr("-+ #0", fmt[i]) != nullptr)
            flags += fmt[i++];
        std::string width;
        while (i < fmt.size() && std::isdigit(static_cast<unsigned char>(fmt[i])))
            width += fmt[i++];
        std::string prec;
        if (i < fmt.size() && fmt[i] == '.')
        {
            prec += fmt[i++];
            while (i < fmt.size() &&
                   std::isdigit(static_cast<unsigned char>(fmt[i])))
                prec += fmt[i++];
        }
        if (i >= fmt.size())
            throw std::runtime_error("incomplete format specifier");
        const char conv = fmt[i];
        // Python flags are a subset of printf flags — pass through.
        const std::string specBody = "%" + flags + width + prec;
        const StatusValue& v = nextArg();
        switch (conv)
        {
        case 'd':
        case 'i':
            out += fmt1(specBody + "lld",
                        static_cast<long long>(pyNum(v).i));
            break;
        case 'u':
            out += fmt1(specBody + "llu",
                        static_cast<unsigned long long>(pyNum(v).i));
            break;
        case 'x':
            out += fmt1(specBody + "llx",
                        static_cast<unsigned long long>(pyNum(v).i));
            break;
        case 'X':
            out += fmt1(specBody + "llX",
                        static_cast<unsigned long long>(pyNum(v).i));
            break;
        case 'o':
            out += fmt1(specBody + "llo",
                        static_cast<unsigned long long>(pyNum(v).i));
            break;
        case 'e':
        case 'E':
        case 'f':
        case 'F':
        case 'g':
        case 'G':
            out += fmt1(specBody + conv, pyNum(v).d);
            break;
        case 'c':
        {
            // Python '%c' accepts an int or a single-char string.
            if (const auto* s = std::get_if<std::string>(&v.data);
                s != nullptr && !s->empty())
                out += fmt1(specBody + "c",
                            static_cast<unsigned char>((*s)[0]));
            else
                out += fmt1(specBody + "c", static_cast<int>(pyNum(v).i));
            break;
        }
        case 's':
        case 'r':
            out += fmt1(specBody + "s", pyStr(v).c_str());
            break;
        case 'a':
        case 'A':
            // Python ascii()/repr() — approximate with str().
            out += fmt1(specBody + "s", pyStr(v).c_str());
            break;
        default:
            throw std::runtime_error(std::string(
                "unsupported format character '") + conv + "'");
        }
    }
    if (argi < args.size())
        throw std::runtime_error(
            "not all arguments converted during string formatting");
    return out;
}

// -- Python str.format() mini-language --------------------------------------

/// Apply width/alignment/fill to an already-formatted core string.
/// align: '<' left, '>' right (default), '^' center, '=' after sign.
std::string applyFormatPadding(std::string core, size_t width, char align,
                               char fill, bool numeric)
{
    if (core.size() >= width)
        return core;
    const size_t pad = width - core.size();
    if (align == '<')
        return core + std::string(pad, fill);
    if (align == '^')
    {
        const size_t left = pad / 2;
        return std::string(left, fill) + core +
               std::string(pad - left, fill);
    }
    if (align == '=' && numeric && !core.empty() &&
        (core[0] == '+' || core[0] == '-' || core[0] == ' '))
        return std::string(1, core[0]) + std::string(pad, fill) +
               core.substr(1);
    return std::string(pad, fill) + core;
}

/// Insert ',' thousands separators into the integer part of a numeric
/// string core (sign/0x-prefix aware).
std::string addThousandsSep(std::string core)
{
    size_t start = 0;
    if (!core.empty() && (core[0] == '+' || core[0] == '-' || core[0] == ' '))
        start = 1;
    if (core.size() > start + 2 && core[start] == '0' &&
        (core[start + 1] == 'x' || core[start + 1] == 'X'))
        start += 2;
    // Find the end of the integer part (before '.', 'e', '%', inf/nan).
    size_t intEnd = start;
    while (intEnd < core.size() &&
           (std::isdigit(static_cast<unsigned char>(core[intEnd])) ||
            core[intEnd] == '_'))
        ++intEnd;
    if (intEnd - start < 4)
        return core;
    std::string digits = core.substr(start, intEnd - start);
    std::string grouped;
    int count = 0;
    for (auto it = digits.rbegin(); it != digits.rend(); ++it)
    {
        if (count == 3)
        {
            grouped += ',';
            count = 0;
        }
        grouped += *it;
        ++count;
    }
    std::reverse(grouped.begin(), grouped.end());
    return core.substr(0, start) + grouped + core.substr(intEnd);
}

/// Look up a format field name: "" / digits -> positional args,
/// identifier -> kwargs (with optional .attr / [idx] walking).
StatusValue resolveFieldArg(const std::string& name,
                            const std::vector<StatusValue>& args,
                            const StatusMap& kwargs,
                            size_t& autoIndex)
{
    if (name.empty())
    {
        if (autoIndex >= args.size())
            throw std::runtime_error("replacement index out of range");
        return cloneStatusValue(args[autoIndex++]);
    }
    // Digits-only -> positional.
    bool digits = !name.empty() &&
                  std::all_of(name.begin(), name.end(), [](char c) {
                      return std::isdigit(static_cast<unsigned char>(c));
                  });
    if (digits)
    {
        const size_t idx = static_cast<size_t>(std::stoull(name));
        if (idx >= args.size())
            throw std::runtime_error("replacement index out of range");
        return cloneStatusValue(args[idx]);
    }
    // Root identifier, then optional .attr / [idx] walking.
    size_t pos = 0;
    while (pos < name.size() && isIdentChar(name[pos]))
        ++pos;
    const std::string root = name.substr(0, pos);
    auto kit = kwargs.items.find(root);
    if (kit == kwargs.items.end())
        throw std::runtime_error("unknown keyword argument '" + root + "'");
    StatusValue cur = cloneStatusValue(kit->second);
    while (pos < name.size())
    {
        if (name[pos] == '.')
        {
            ++pos;
            size_t e = pos;
            while (e < name.size() && isIdentChar(name[e]))
                ++e;
            const std::string attr = name.substr(pos, e - pos);
            const auto* m =
                std::get_if<std::unique_ptr<StatusMap>>(&cur.data);
            if (m == nullptr)
                throw std::runtime_error("attribute access on non-object");
            auto ait = (*m)->items.find(attr);
            if (ait == (*m)->items.end())
                throw std::runtime_error("unknown attribute '" + attr + "'");
            cur = cloneStatusValue(ait->second);
            pos = e;
        }
        else if (name[pos] == '[')
        {
            ++pos;
            size_t e = name.find(']', pos);
            if (e == std::string::npos)
                throw std::runtime_error("bad subscript in format field");
            const std::string idxStr = name.substr(pos, e - pos);
            const auto* l =
                std::get_if<std::unique_ptr<StatusList>>(&cur.data);
            if (l != nullptr)
            {
                const long idx = std::strtol(idxStr.c_str(), nullptr, 10);
                if (idx < 0 || static_cast<size_t>(idx) >=
                                  (*l)->items.size())
                    throw std::runtime_error("index out of range");
                cur = cloneStatusValue((*l)->items[static_cast<size_t>(idx)]);
            }
            else
            {
                const auto* m =
                    std::get_if<std::unique_ptr<StatusMap>>(&cur.data);
                if (m == nullptr)
                    throw std::runtime_error(
                        "subscript on non-subscriptable");
                auto iit = (*m)->items.find(idxStr);
                if (iit == (*m)->items.end())
                    throw std::runtime_error("unknown key '" + idxStr + "'");
                cur = cloneStatusValue(iit->second);
            }
            pos = e + 1;
        }
        else
        {
            throw std::runtime_error("bad format field name");
        }
    }
    return cur;
}

/// Format one replacement field's value per a parsed format_spec.
std::string formatFieldValue(const StatusValue& v,
                             const std::string& spec)
{
    // spec: [[fill]align][sign][#][0][width][,][.precision][type]
    size_t p = 0;
    char fill = ' ';
    char align = '>';
    bool alignSet = false;
    if (spec.size() >= 2 &&
        std::strchr("<>=^", spec[1]) != nullptr)
    {
        fill = spec[0];
        align = spec[1];
        alignSet = true;
        p = 2;
    }
    else if (p < spec.size() && std::strchr("<>=^", spec[p]) != nullptr)
    {
        align = spec[p++];
        alignSet = true;
    }
    (void)alignSet;
    std::string sign;
    if (p < spec.size() &&
        (spec[p] == '+' || spec[p] == '-' || spec[p] == ' '))
        sign += spec[p++];
    bool alt = false;
    if (p < spec.size() && spec[p] == '#')
    {
        alt = true;
        ++p;
    }
    bool zeroPad = false;
    if (p < spec.size() && spec[p] == '0')
    {
        zeroPad = true;
        ++p;
    }
    std::string widthStr;
    while (p < spec.size() &&
           std::isdigit(static_cast<unsigned char>(spec[p])))
        widthStr += spec[p++];
    const size_t width = widthStr.empty() ? 0 : std::stoull(widthStr);
    bool comma = false;
    if (p < spec.size() && spec[p] == ',')
    {
        comma = true;
        ++p;
    }
    std::string precStr;
    if (p < spec.size() && spec[p] == '.')
    {
        precStr += spec[p++];
        while (p < spec.size() &&
               std::isdigit(static_cast<unsigned char>(spec[p])))
            precStr += spec[p++];
    }
    const std::string type = spec.substr(p);
    const char t = type.empty() ? '\0' : type[0];

    // snprintf flags from sign/#; width applied manually so '='/center
    // alignment works for numerics too.
    std::string cflags;
    if (!sign.empty() && sign[0] != '-')
        cflags += sign[0];
    if (alt)
        cflags += '#';

    std::string core;
    bool numeric = false;
    const bool isPercent = (t == '%');
    const bool isFloat = t == 'f' || t == 'F' || t == 'e' || t == 'E' ||
                         t == 'g' || t == 'G' || isPercent;
    const bool isInt = t == 'd' || t == 'x' || t == 'X' || t == 'o' ||
                       t == 'b' || t == 'c';
    const bool isStr = t == 's' || t == '\0' || t == 'r';

    if (isPercent || isFloat)
    {
        const PyNum num = pyNum(v);
        double val = num.d * (isPercent ? 100.0 : 1.0);
        // Python default precision for float types is 6; for '%' too.
        const std::string prec =
            precStr.empty() ? ".6" : precStr;
        char convC = t == '%' ? 'f' : (t == 'F' ? 'f' : t);
        if (t == 'F')
            convC = 'f';
        core = fmt1("%" + cflags + prec + std::string(1, convC), val);
        if (isPercent)
            core += '%';
        numeric = true;
    }
    else if (t == 'd' || t == 'x' || t == 'X' || t == 'o')
    {
        const PyNum num = pyNum(v);
        char convC = t == 'd' ? 'l' : t;
        std::string spec2 = "%" + cflags;
        if (!precStr.empty())
            spec2 += precStr;
        switch (t)
        {
        case 'd':
            spec2 += "lld";
            core = fmt1(spec2,
                        static_cast<long long>(num.i));
            break;
        case 'x':
            spec2 += "llx";
            core = fmt1(spec2,
                        static_cast<unsigned long long>(num.i));
            break;
        case 'X':
            spec2 += "llX";
            core = fmt1(spec2,
                        static_cast<unsigned long long>(num.i));
            break;
        default: // 'o'
            spec2 += "llo";
            core = fmt1(spec2,
                        static_cast<unsigned long long>(num.i));
            break;
        }
        (void)convC;
        numeric = true;
        if (comma)
            core = addThousandsSep(core);
    }
    else if (t == 'b')
    {
        // Python '{:b}' binary — snprintf has no %b.
        unsigned long long val =
            static_cast<unsigned long long>(pyNum(v).i);
        if (val == 0)
            core = "0";
        else
        {
            while (val != 0)
            {
                core.insert(core.begin(),
                            static_cast<char>('0' + (val & 1)));
                val >>= 1;
            }
        }
        if (!precStr.empty())
        {
            const size_t prec = std::stoull(precStr.substr(1));
            if (core.size() < prec)
                core = std::string(prec - core.size(), '0') + core;
        }
        numeric = true;
    }
    else if (t == 'c')
    {
        if (const auto* s = std::get_if<std::string>(&v.data);
            s != nullptr && !s->empty())
            core.assign(1, (*s)[0]);
        else
            core.assign(1, static_cast<char>(pyNum(v).i));
    }
    else if (isStr)
    {
        core = pyStr(v);
        // Python precision on strings truncates.
        if (!precStr.empty())
        {
            const size_t prec = std::stoull(precStr.substr(1));
            if (core.size() > prec)
                core.resize(prec);
        }
    }
    else
    {
        // Unknown type — Python raises; approximate with str().
        core = pyStr(v);
    }

    // Python '0' flag implies '=' alignment for numerics when no
    // explicit align was given.
    char effAlign = align;
    char effFill = fill;
    if (zeroPad && !alignSet && numeric)
    {
        effAlign = '=';
        effFill = '0';
    }
    return applyFormatPadding(core, width, effAlign, effFill, numeric);
}

/// Python str.format(): 'fmt {0} {name:.1f} {x:%}'.format(...).
std::string pythonStrFormat(const std::string& fmt,
                            const std::vector<StatusValue>& args,
                            const StatusMap& kwargs)
{
    std::string out;
    out.reserve(fmt.size() + 32);
    size_t autoIndex = 0;
    for (size_t i = 0; i < fmt.size();)
    {
        if (fmt[i] == '{')
        {
            if (i + 1 < fmt.size() && fmt[i + 1] == '{')
            {
                out += '{';
                i += 2;
                continue;
            }
            const size_t close = fmt.find('}', i + 1);
            if (close == std::string::npos)
                throw std::runtime_error("single '{' encountered in format");
            std::string field = fmt.substr(i + 1, close - i - 1);
            // Split field_name and :format_spec at the first ':' or '!'.
            size_t split = field.find_first_of(":!");
            std::string name = split == std::string::npos
                                   ? field
                                   : field.substr(0, split);
            std::string spec;
            if (split != std::string::npos && field[split] == ':')
            {
                spec = field.substr(split + 1);
                // Nested replacement fields inside spec are unsupported;
                // keep them literal-ish by leaving as-is.
            }
            else if (split != std::string::npos)
            {
                // '!r'/'!s' conversion — take the spec after it if any.
                size_t colon = field.find(':', split);
                if (colon != std::string::npos)
                    spec = field.substr(colon + 1);
            }
            const StatusValue arg =
                resolveFieldArg(name, args, kwargs, autoIndex);
            out += formatFieldValue(arg, spec);
            i = close + 1;
        }
        else if (fmt[i] == '}')
        {
            if (i + 1 < fmt.size() && fmt[i + 1] == '}')
            {
                out += '}';
                i += 2;
                continue;
            }
            throw std::runtime_error("single '}' encountered in format");
        }
        else
        {
            out += fmt[i++];
        }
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
    auto normalized = normalizeKlipperJinja(source);
    if (!normalized.has_value())
        return std::unexpected(KlipperError::config(
            "Error loading template '" + name + "'\n" +
            normalized.error()));
    auto result = tpl.Load(*normalized, name);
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

    // Python-idiom shims used by rewriteJinjaExpr (see above).  Each
    // takes the format string / receiver as its single declared arg;
    // everything after it lands in extraPosArgs.
    {
        jinja2::UserCallable callable;
        callable.argsInfo = {jinja2::ArgInfo{"fmt", true}};
        callable.callable =
            [](const jinja2::UserCallableParams& callParams)
            -> jinja2::Value {
            const StatusValue fmt = jinjaToStatus(callParams["fmt"]);
            std::string f = pyStr(fmt);
            auto args = posArgsToStatus(callParams.extraPosArgs);
            return jinja2::Value(pythonPercentFormat(f, args));
        };
        params["_klipper_pymod"] = jinja2::Value(std::move(callable));
    }
    {
        jinja2::UserCallable callable;
        callable.argsInfo = {jinja2::ArgInfo{"fmt", true}};
        callable.callable =
            [](const jinja2::UserCallableParams& callParams)
            -> jinja2::Value {
            const StatusValue fmt = jinjaToStatus(callParams["fmt"]);
            std::string f = pyStr(fmt);
            auto args = posArgsToStatus(callParams.extraPosArgs);
            StatusMap kwargs;
            if (const auto* kw =
                    callParams.extraKwArgs.getPtr<
                        jinja2::RecWrapper<jinja2::ValuesMap>>()) {
                kwargs = jinjaMapToStatus(**kw);
            }
            return jinja2::Value(pythonStrFormat(f, args, kwargs));
        };
        params["_klipper_pyformat"] = jinja2::Value(std::move(callable));
    }
    {
        jinja2::UserCallable callable;
        callable.argsInfo = {jinja2::ArgInfo{"s", true}};
        callable.callable =
            [](const jinja2::UserCallableParams& callParams)
            -> jinja2::Value {
            const StatusValue s = jinjaToStatus(callParams["s"]);
            std::string str = pyStr(s);
            auto args = posArgsToStatus(callParams.extraPosArgs);
            if (!args.empty())
            {
                // Python strip(chars): strip any of the given chars.
                const std::string chars = pyStr(args.front());
                auto isWs = [](char c) {
                    return c == ' ' || c == '\t' || c == '\n' ||
                           c == '\r' || c == '\f' || c == '\v';
                };
                size_t b = 0, e = str.size();
                while (b < e &&
                       (chars.find(str[b]) != std::string::npos ||
                        (chars.empty() && isWs(str[b]))))
                    ++b;
                while (e > b &&
                       (chars.find(str[e - 1]) != std::string::npos ||
                        (chars.empty() && isWs(str[e - 1]))))
                    --e;
                return jinja2::Value(str.substr(b, e - b));
            }
            // Default: strip whitespace.
            size_t b = str.find_first_not_of(" \t\n\r\f\v");
            if (b == std::string::npos)
                return jinja2::Value(std::string());
            size_t e = str.find_last_not_of(" \t\n\r\f\v");
            return jinja2::Value(str.substr(b, e - b + 1));
        };
        params["_klipper_pystrip"] = jinja2::Value(std::move(callable));
    }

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

    // The `render` callable below stores itself inside baseCtx, so it
    // must only weakly reference it — a strong capture would create a
    // ValuesMap -> callable -> ValuesMap reference cycle that leaks.
    // baseCtx is kept alive here until RenderAsString completes.
    std::shared_ptr<jinja2::ValuesMap> baseCtx;
    if (input.exposeRenderCallable) {
        // Upstream output_pin.PrinterTemplateEvaluator: the `render`
        // callable closes over the *shared* template context (printer +
        // action_* + render itself), NOT over the caller template's
        // variables/params.  Build that base context by copying the
        // assembled params and removing the per-render variable keys
        // (context keys like printer/action_*/params/rawparams are never
        // variable-supplied upstream and are kept).
        baseCtx = std::make_shared<jinja2::ValuesMap>(params);
        const std::weak_ptr<jinja2::ValuesMap> baseCtxWeak = baseCtx;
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
            [engine, baseCtxWeak, resolve](
                const jinja2::UserCallableParams& callParams)
            -> jinja2::Value {
            auto baseCtx = baseCtxWeak.lock();
            if (!baseCtx)
                throw std::runtime_error(
                    "template render context is no longer available");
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
