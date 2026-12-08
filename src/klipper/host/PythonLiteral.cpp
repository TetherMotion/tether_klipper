#include "tether/klipper/host/PythonLiteral.hpp"

#include <charconv>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace tether::klipper::host {
namespace {

class Parser {
public:
    explicit Parser(std::string_view text) : s_(text) {}

    StatusValue parse()
    {
        skipWs();
        StatusValue v = parseExpr();
        skipWs();
        if (pos_ != s_.size())
            fail("malformed node");
        return v;
    }

private:
    std::string_view s_;
    size_t pos_ = 0;

    [[noreturn]] void fail(const std::string& msg) const
    {
        throw LiteralError("malformed node or string: " + msg);
    }

    char peek(size_t off = 0) const
    {
        return pos_ + off < s_.size() ? s_[pos_ + off] : '\0';
    }

    void skipWs()
    {
        while (pos_ < s_.size() &&
               (s_[pos_] == ' ' || s_[pos_] == '\t' || s_[pos_] == '\n' ||
                s_[pos_] == '\r' || s_[pos_] == '\f' || s_[pos_] == '\v'))
            ++pos_;
    }

    bool consume(char c)
    {
        if (peek() == c)
        {
            ++pos_;
            return true;
        }
        return false;
    }

    void expect(char c)
    {
        if (!consume(c))
            fail(std::string("expected '") + c + "'");
    }

    // -- atoms -------------------------------------------------------------

    StatusValue parseExpr()
    {
        // literal_eval permits +/- between numeric constants (complex
        // construction). Parse a signed atom, then fold +/- chains.
        StatusValue left = parseSignedAtom();
        while (true)
        {
            skipWs();
            char op = peek();
            if (op != '+' && op != '-')
                return left;
            // Only fold when both sides are numeric — otherwise this is a
            // non-literal expression.
            size_t save = pos_;
            ++pos_;
            skipWs();
            StatusValue right;
            try
            {
                right = parseSignedAtom();
            }
            catch (...)
            {
                pos_ = save;
                return left; // leave '+'/'-' for caller -> trailing junk error
            }
            if (!isNumeric(left) || !isNumeric(right))
            {
                pos_ = save;
                return left;
            }
            if (op == '+')
                left = addNumeric(left, right);
            else
                left = subNumeric(left, right);
        }
    }

    static bool isNumeric(const StatusValue& v)
    {
        return std::holds_alternative<int64_t>(v.data) ||
               std::holds_alternative<double>(v.data);
    }

    static double toDouble(const StatusValue& v)
    {
        if (const auto* i = std::get_if<int64_t>(&v.data))
            return static_cast<double>(*i);
        return std::get<double>(v.data);
    }

    static StatusValue addNumeric(const StatusValue& a, const StatusValue& b)
    {
        if (std::holds_alternative<int64_t>(a.data) &&
            std::holds_alternative<int64_t>(b.data))
        {
            // Python ints are unbounded; saturate to double on overflow.
            __int128 r = static_cast<__int128>(std::get<int64_t>(a.data)) +
                         static_cast<__int128>(std::get<int64_t>(b.data));
            if (r >= INT64_MIN && r <= INT64_MAX)
                return StatusValue(static_cast<int64_t>(r));
            return StatusValue(static_cast<double>(r));
        }
        return StatusValue(toDouble(a) + toDouble(b));
    }

    static StatusValue subNumeric(const StatusValue& a, const StatusValue& b)
    {
        if (std::holds_alternative<int64_t>(a.data) &&
            std::holds_alternative<int64_t>(b.data))
        {
            __int128 r = static_cast<__int128>(std::get<int64_t>(a.data)) -
                         static_cast<__int128>(std::get<int64_t>(b.data));
            if (r >= INT64_MIN && r <= INT64_MAX)
                return StatusValue(static_cast<int64_t>(r));
            return StatusValue(static_cast<double>(r));
        }
        return StatusValue(toDouble(a) - toDouble(b));
    }

    StatusValue parseSignedAtom()
    {
        skipWs();
        if (consume('-'))
        {
            StatusValue v = parseSignedAtom();
            return negate(v);
        }
        if (consume('+'))
            return parseSignedAtom();
        return parseAtom();
    }

    static StatusValue negate(const StatusValue& v)
    {
        if (const auto* i = std::get_if<int64_t>(&v.data))
        {
            if (*i == INT64_MIN)
                return StatusValue(-static_cast<double>(*i));
            return StatusValue(-*i);
        }
        if (const auto* d = std::get_if<double>(&v.data))
            return StatusValue(-*d);
        failStatic("unary '-' on non-numeric literal");
    }

    [[noreturn]] static void failStatic(const std::string& msg)
    {
        throw LiteralError("malformed node or string: " + msg);
    }

    StatusValue parseAtom()
    {
        skipWs();
        char c = peek();
        if (c == '\0')
            fail("unexpected end of input");
        if (c == '\'' || c == '"')
            return parseString();
        if (c == '[')
            return parseList(false);
        if (c == '(')
            return parseList(true);
        if (c == '{')
            return parseDictOrSet();
        if (c == 'r' || c == 'R' || c == 'b' || c == 'B' || c == 'u' ||
            c == 'U' || c == 'f' || c == 'F')
        {
            // Possible string prefix (r/b/u/f, optionally two letters).
            // Python allows no whitespace between prefix and quote.
            size_t save = pos_;
            std::string prefix(1, static_cast<char>(std::tolower(c)));
            ++pos_;
            if (pos_ < s_.size() &&
                (s_[pos_] == 'r' || s_[pos_] == 'R' || s_[pos_] == 'b' ||
                 s_[pos_] == 'B' || s_[pos_] == 'u' || s_[pos_] == 'U' ||
                 s_[pos_] == 'f' || s_[pos_] == 'F'))
            {
                prefix += static_cast<char>(std::tolower(s_[pos_]));
                ++pos_;
            }
            if (peek() == '\'' || peek() == '"')
                return parsePrefixedString(prefix);
            pos_ = save;
        }
        if (c == 'T' && s_.substr(pos_, 4) == "True")
        {
            pos_ += 4;
            return StatusValue(true);
        }
        if (c == 'F' && s_.substr(pos_, 5) == "False")
        {
            pos_ += 5;
            return StatusValue(false);
        }
        if (c == 'N' && s_.substr(pos_, 4) == "None")
        {
            pos_ += 4;
            return StatusValue{};
        }
        if (c == '.' && peek(1) == '.')
            fail("Ellipsis is not JSON serializable");
        if (std::isdigit(static_cast<unsigned char>(c)) || c == '.')
            return parseNumber();
        fail("unexpected character");
    }

    // -- strings -------------------------------------------------------------

    StatusValue parsePrefixedString(const std::string& prefix)
    {
        bool raw = prefix.find('r') != std::string::npos;
        bool bytes = prefix.find('b') != std::string::npos;
        bool fstr = prefix.find('f') != std::string::npos;
        if (fstr)
            fail("f-strings are not literals");
        if (bytes)
            throw LiteralError("bytes literal is not JSON serializable");
        // 'u' prefix is a no-op (py3 str).
        return StatusValue(parseStringBody(raw));
    }

    StatusValue parseString()
    {
        return StatusValue(parseStringBody(false));
    }

    std::string parseStringBody(bool raw)
    {
        char quote = peek();
        bool triple = peek(1) == quote && peek(2) == quote;
        pos_ += triple ? 3 : 1;
        std::string out;
        while (pos_ < s_.size())
        {
            char c = s_[pos_];
            if (triple)
            {
                if (c == quote && peek(1) == quote && peek(2) == quote)
                {
                    pos_ += 3;
                    return out;
                }
            }
            else if (c == quote)
            {
                ++pos_;
                return out;
            }
            if (c == '\\')
            {
                ++pos_;
                if (pos_ >= s_.size())
                    fail("unterminated string escape");
                char e = s_[pos_];
                if (raw)
                {
                    // Raw: backslash is literal, but \<quote> keeps both
                    // chars and does not terminate.
                    out += '\\';
                    out += e;
                    ++pos_;
                    continue;
                }
                ++pos_;
                switch (e)
                {
                case 'n': out += '\n'; break;
                case 't': out += '\t'; break;
                case 'r': out += '\r'; break;
                case 'a': out += '\a'; break;
                case 'b': out += '\b'; break;
                case 'f': out += '\f'; break;
                case 'v': out += '\v'; break;
                case '\\': out += '\\'; break;
                case '\'': out += '\''; break;
                case '"': out += '"'; break;
                case '\n': break; // line continuation
                case 'x':
                {
                    int v = parseHex(2);
                    out += static_cast<char>(v);
                    break;
                }
                case 'u':
                {
                    int v = parseHex(4);
                    appendUtf8(out, v);
                    break;
                }
                case 'U':
                {
                    int v = parseHex(8);
                    appendUtf8(out, v);
                    break;
                }
                default:
                    if (e >= '0' && e <= '7')
                    {
                        // Up to 3 octal digits total (first already read).
                        int v = e - '0';
                        int digits = 1;
                        while (digits < 3 && pos_ < s_.size() &&
                               s_[pos_] >= '0' && s_[pos_] <= '7')
                        {
                            v = v * 8 + (s_[pos_] - '0');
                            ++pos_;
                            ++digits;
                        }
                        out += static_cast<char>(v & 0xff);
                    }
                    else
                    {
                        // Unknown escape: Python keeps backslash + char.
                        out += '\\';
                        out += e;
                    }
                    break;
                }
                continue;
            }
            out += c;
            ++pos_;
        }
        fail("unterminated string literal");
    }

    int parseHex(int digits)
    {
        int v = 0;
        for (int i = 0; i < digits; ++i)
        {
            if (pos_ >= s_.size() ||
                !std::isxdigit(static_cast<unsigned char>(s_[pos_])))
                fail("invalid hex escape");
            char c = s_[pos_++];
            int d = c <= '9' ? c - '0'
                             : (c <= 'F' ? c - 'A' + 10 : c - 'a' + 10);
            v = v * 16 + d;
        }
        return v;
    }

    static void appendUtf8(std::string& out, int cp)
    {
        // Reject surrogates/out-of-range like Python's decoder would for
        // \u escapes in str literals (lone surrogates are actually allowed
        // in Python str but not JSON-serializable cleanly — keep them as
        // WTF-8-ish bytes is wrong; encode replacement is also wrong.
        // Python keeps the surrogate code point; UTF-8 can't encode it.
        // We emit the UTF-8 encoding of the code point when valid,
        // otherwise U+FFFD).
        if (cp < 0 || cp > 0x10FFFF || (cp >= 0xD800 && cp <= 0xDFFF))
            cp = 0xFFFD;
        if (cp < 0x80)
            out += static_cast<char>(cp);
        else if (cp < 0x800)
        {
            out += static_cast<char>(0xC0 | (cp >> 6));
            out += static_cast<char>(0x80 | (cp & 0x3F));
        }
        else if (cp < 0x10000)
        {
            out += static_cast<char>(0xE0 | (cp >> 12));
            out += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
            out += static_cast<char>(0x80 | (cp & 0x3F));
        }
        else
        {
            out += static_cast<char>(0xF0 | (cp >> 18));
            out += static_cast<char>(0x80 | ((cp >> 12) & 0x3F));
            out += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
            out += static_cast<char>(0x80 | (cp & 0x3F));
        }
    }

    // -- numbers -------------------------------------------------------------

    StatusValue parseNumber()
    {
        size_t start = pos_;
        // Integer part / leading dot.
        if (peek() == '0' && (peek(1) == 'x' || peek(1) == 'X' ||
                              peek(1) == 'o' || peek(1) == 'O' ||
                              peek(1) == 'b' || peek(1) == 'B'))
        {
            char kind = static_cast<char>(std::tolower(peek(1)));
            pos_ += 2;
            size_t ds = pos_;
            // Collect digits/underscores; validate below.
            std::string digs;
            while (pos_ < s_.size() &&
                   (std::isalnum(static_cast<unsigned char>(s_[pos_])) ||
                    s_[pos_] == '_'))
            {
                digs += s_[pos_];
                ++pos_;
            }
            // Strip trailing chars that aren't part of the literal? Python
            // tokenizes greedily — '0x1g' is invalid token -> error anyway.
            if (digs.empty())
                fail("invalid numeric literal");
            std::string clean = removeUnderscores(digs);
            if (clean.empty())
                fail("invalid underscore placement");
            try
            {
                unsigned long long v = 0;
                int base = kind == 'x' ? 16 : kind == 'o' ? 8 : 2;
                for (char d : clean)
                {
                    int digit;
                    if (d >= '0' && d <= '9')
                        digit = d - '0';
                    else if (d >= 'a' && d <= 'f')
                        digit = d - 'a' + 10;
                    else if (d >= 'A' && d <= 'F')
                        digit = d - 'A' + 10;
                    else
                        fail("invalid digit in base literal");
                    if (digit >= base)
                        fail("invalid digit in base literal");
                    __int128 nv = static_cast<__int128>(v) * base + digit;
                    if (nv > UINT64_MAX)
                        fail("integer literal too large"); // -> double? see below
                    v = static_cast<unsigned long long>(nv);
                }
                if (v > static_cast<unsigned long long>(INT64_MAX))
                    return StatusValue(static_cast<double>(v));
                return StatusValue(static_cast<int64_t>(v));
            }
            catch (const LiteralError&)
            {
                throw;
            }
            (void)start;
        }

        // Decimal: digits with optional '.', exponent, or leading '.'.
        bool isFloat = false;
        size_t intStart = pos_;
        while (pos_ < s_.size() &&
               (std::isdigit(static_cast<unsigned char>(s_[pos_])) ||
                s_[pos_] == '_'))
            ++pos_;
        std::string_view intRaw = s_.substr(intStart, pos_ - intStart);
        std::string intPart =
            intRaw.empty() ? std::string() : removeUnderscores(intRaw);

        std::string fracPart;
        if (consume('.'))
        {
            isFloat = true;
            size_t fs = pos_;
            while (pos_ < s_.size() &&
                   (std::isdigit(static_cast<unsigned char>(s_[pos_])) ||
                    s_[pos_] == '_'))
                ++pos_;
            std::string_view fracRaw = s_.substr(fs, pos_ - fs);
            fracPart =
                fracRaw.empty() ? std::string() : removeUnderscores(fracRaw);
        }

        if (pos_ < s_.size() && (s_[pos_] == 'e' || s_[pos_] == 'E'))
        {
            size_t save = pos_;
            ++pos_;
            if (pos_ < s_.size() && (s_[pos_] == '+' || s_[pos_] == '-'))
                ++pos_;
            size_t es = pos_;
            while (pos_ < s_.size() &&
                   (std::isdigit(static_cast<unsigned char>(s_[pos_])) ||
                    s_[pos_] == '_'))
                ++pos_;
            if (pos_ == es)
            {
                pos_ = save; // 'e' not followed by digits -> identifier char
            }
            else
            {
                isFloat = true;
                std::string_view expRaw = s_.substr(es, pos_ - es);
                (void)removeUnderscores(expRaw); // validates placement
            }
        }

        // Imaginary suffix -> complex -> not JSON serializable.
        if (pos_ < s_.size() && (s_[pos_] == 'j' || s_[pos_] == 'J'))
        {
            ++pos_;
            throw LiteralError(
                "complex literal is not JSON serializable");
        }

        if (intPart.empty() && fracPart.empty() && !isFloat)
            fail("invalid numeric literal");
        if (intPart.empty() && fracPart.empty())
        {
            // input was just '.' or similar
            if (!isFloat)
                fail("invalid numeric literal");
        }

        std::string text(s_.substr(start, pos_ - start));
        // Rebuild canonical text without underscores for strtod.
        std::string clean;
        clean.reserve(text.size());
        for (char ch : text)
            if (ch != '_')
                clean += ch;

        if (!isFloat)
        {
            // Pure integer (possibly huge) — parse with overflow -> double.
            try
            {
                size_t idx = 0;
                long long v = std::stoll(clean, &idx, 10);
                if (idx != clean.size())
                    fail("invalid integer literal");
                return StatusValue(static_cast<int64_t>(v));
            }
            catch (const std::out_of_range&)
            {
                // Python bigint — approximate as double (still JSON-valid).
                return StatusValue(std::strtod(clean.c_str(), nullptr));
            }
            catch (const std::invalid_argument&)
            {
                fail("invalid integer literal");
            }
        }

        char* end = nullptr;
        double d = std::strtod(clean.c_str(), &end);
        if (end == clean.c_str() || *end != '\0')
            fail("invalid float literal");
        return StatusValue(d);
    }

    static bool underscoreOk(std::string_view raw)
    {
        // Single underscores between digits only.
        if (raw.empty() || raw.front() == '_' || raw.back() == '_')
            return false;
        for (size_t i = 0; i < raw.size(); ++i)
            if (raw[i] == '_' &&
                (!std::isdigit(static_cast<unsigned char>(raw[i - 1])) ||
                 (i + 1 < raw.size() &&
                  !std::isdigit(static_cast<unsigned char>(raw[i + 1])))))
                return false;
        return true;
    }

    static std::string removeUnderscores(std::string_view raw)
    {
        if (!underscoreOk(raw))
            failStatic("invalid underscore placement in numeric literal");
        std::string out;
        out.reserve(raw.size());
        for (char c : raw)
            if (c != '_')
                out += c;
        return out;
    }

    // -- containers ------------------------------------------------------------

    StatusValue parseList(bool isParen)
    {
        char close = isParen ? ')' : ']';
        expect(isParen ? '(' : '[');
        skipWs();
        if (consume(close))
        {
            StatusList empty;
            return StatusValue(std::move(empty));
        }
        StatusValue first = parseExpr();
        if (isParen)
        {
            // '(x)' is parenthesized x, NOT a 1-tuple; '(x,...)' is a tuple.
            skipWs();
            if (consume(')'))
                return first;
            expect(',');
            StatusList list;
            list.items.push_back(std::move(first));
            while (true)
            {
                skipWs();
                if (consume(')'))
                    break;
                list.items.push_back(parseExpr());
                skipWs();
                if (consume(')'))
                    break;
                expect(',');
                skipWs();
                if (consume(')'))
                    break; // trailing comma
            }
            return StatusValue(std::move(list));
        }
        StatusList list;
        list.items.push_back(std::move(first));
        while (true)
        {
            skipWs();
            if (consume(close))
                break;
            expect(',');
            skipWs();
            if (consume(close))
                break; // trailing comma
            list.items.push_back(parseExpr());
        }
        return StatusValue(std::move(list));
    }

    StatusValue parseDictOrSet()
    {
        expect('{');
        skipWs();
        if (consume('}'))
        {
            // {} is an empty dict.
            return StatusValue(StatusMap{});
        }
        // Parse first element to decide dict vs set.
        StatusValue firstKey = parseExpr();
        skipWs();
        if (consume(':'))
        {
            StatusMap map;
            StatusValue firstVal = parseExpr();
            insertDictEntry(map, std::move(firstKey), std::move(firstVal));
            while (true)
            {
                skipWs();
                if (consume('}'))
                    break;
                expect(',');
                skipWs();
                if (consume('}'))
                    break;
                StatusValue k = parseExpr();
                skipWs();
                expect(':');
                StatusValue v = parseExpr();
                insertDictEntry(map, std::move(k), std::move(v));
            }
            return StatusValue(std::move(map));
        }
        // Set literal — parse remaining elements then reject.
        while (true)
        {
            skipWs();
            if (consume('}'))
                break;
            expect(',');
            skipWs();
            if (consume('}'))
                break;
            (void)parseExpr();
        }
        throw LiteralError("set literal is not JSON serializable");
    }

    static void insertDictEntry(StatusMap& map, StatusValue key,
                                StatusValue val)
    {
        map.items[jsonKey(key)] = std::move(val);
    }

    static std::string jsonKey(const StatusValue& key)
    {
        // json.dumps key coercion: str/int/float/bool/None allowed.
        if (const auto* s = std::get_if<std::string>(&key.data))
            return *s;
        if (const auto* b = std::get_if<bool>(&key.data))
            return *b ? "true" : "false";
        if (const auto* i = std::get_if<int64_t>(&key.data))
            return std::to_string(*i);
        if (const auto* d = std::get_if<double>(&key.data))
            return pyFloatStr(*d);
        if (std::holds_alternative<std::monostate>(key.data))
            return "null";
        throw LiteralError(
            "dict key type is not JSON serializable");
    }

    static std::string pyFloatStr(double d)
    {
        // Python repr(float): shortest round-trip, 'e' exponent with sign,
        // '.0' suffix for integral floats.
        if (std::isinf(d))
            return d > 0 ? "inf" : "-inf";
        if (std::isnan(d))
            return "nan";
        char buf[64];
        auto r = std::to_chars(buf, buf + sizeof(buf), d,
                               std::chars_format::general);
        std::string s(buf, r.ptr);
        // Python uses 'e+16' style and always shows '.0' for integral.
        // Normalize exponent: to_chars gives 'e+16' already; ensure a
        // decimal point exists for integral values.
        if (s.find_first_of(".eE") == std::string::npos)
            s += ".0";
        return s;
    }
};

void jsonEscapeInto(std::string& out, const std::string& s)
{
    static const char* hex = "0123456789abcdef";
    for (unsigned char c : s)
    {
        switch (c)
        {
        case '"': out += "\\\""; break;
        case '\\': out += "\\\\"; break;
        case '\b': out += "\\b"; break;
        case '\f': out += "\\f"; break;
        case '\n': out += "\\n"; break;
        case '\r': out += "\\r"; break;
        case '\t': out += "\\t"; break;
        default:
            if (c < 0x20)
            {
                out += "\\u00";
                out += hex[c >> 4];
                out += hex[c & 0xf];
            }
            else
                out += static_cast<char>(c);
        }
    }
}

} // namespace

StatusValue parsePythonLiteral(std::string_view text)
{
    Parser p(text);
    return p.parse();
}

std::string statusValueToJson(const StatusValue& value)
{
    std::string out;
    std::visit(
        [&](const auto& v) {
            using T = std::decay_t<decltype(v)>;
            if constexpr (std::is_same_v<T, std::monostate>)
                out = "null";
            else if constexpr (std::is_same_v<T, bool>)
                out = v ? "true" : "false";
            else if constexpr (std::is_same_v<T, int64_t>)
                out = std::to_string(v);
            else if constexpr (std::is_same_v<T, double>)
            {
                if (std::isinf(v))
                    out = v > 0 ? "Infinity" : "-Infinity";
                else if (std::isnan(v))
                    out = "NaN";
                else
                {
                    char buf[64];
                    auto r = std::to_chars(buf, buf + sizeof(buf), v,
                                           std::chars_format::general);
                    out.assign(buf, r.ptr);
                    if (out.find_first_of(".eE") == std::string::npos)
                        out += ".0";
                }
            }
            else if constexpr (std::is_same_v<T, std::string>)
            {
                out += '"';
                jsonEscapeInto(out, v);
                out += '"';
            }
            else if constexpr (std::is_same_v<T, std::unique_ptr<StatusList>>)
            {
                out += '[';
                bool first = true;
                for (const auto& item : v->items)
                {
                    if (!first)
                        out += ',';
                    first = false;
                    out += statusValueToJson(item);
                }
                out += ']';
            }
            else // unique_ptr<StatusMap>
            {
                out += '{';
                bool first = true;
                for (const auto& [k, item] : v->items)
                {
                    if (!first)
                        out += ',';
                    first = false;
                    out += '"';
                    jsonEscapeInto(out, k);
                    out += "\":";
                    out += statusValueToJson(item);
                }
                out += '}';
            }
        },
        value.data);
    return out;
}

} // namespace tether::klipper::host
