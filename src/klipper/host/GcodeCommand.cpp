#include "tether/klipper/host/GcodeCommand.hpp"

#include <cctype>
#include <charconv>
#include <cmath>

#include "tether/klipper/host/ConfigFile.hpp" // ConfigFile::parseInt/parseFloat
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

/// Python str(float/int) rendering for error messages.
std::string pyNumStr(double v)
{
    if (std::isinf(v))
        return v > 0 ? "inf" : "-inf";
    if (std::isnan(v))
        return "nan";
    if (v == std::floor(v) && std::fabs(v) < 1e16)
    {
        // Integral float: Python prints '5.0'.
        char buf[64];
        std::snprintf(buf, sizeof(buf), "%.1f", v);
        return buf;
    }
    char buf[64];
    auto r = std::to_chars(buf, buf + sizeof(buf), v,
                           std::chars_format::general);
    return std::string(buf, r.ptr);
}

} // namespace

// -- ParamMap -----------------------------------------------------------------

void ParamMap::set(std::string key, std::string value)
{
    for (auto& [k, v] : entries_)
    {
        if (k == key)
        {
            v = std::move(value);
            return;
        }
    }
    entries_.emplace_back(std::move(key), std::move(value));
}

void ParamMap::clear() { entries_.clear(); }

const std::string* ParamMap::find(const std::string& key) const
{
    for (const auto& [k, v] : entries_)
        if (k == key)
            return &v;
    return nullptr;
}

void ParamMap::merge(const ParamMap& other)
{
    for (const auto& [k, v] : other.entries_)
        set(k, v);
}

// -- Lexical parsing ------------------------------------------------------------

std::vector<std::string> splitCommandParts(std::string_view upperLine)
{
    // Equivalent of re.split('([A-Z_]+|[A-Z*])', upperLine): the regex
    // matches runs of [A-Z_] greedily, or a single [A-Z*] char ('*' only
    // via the second alternative). Result alternates text/token fragments.
    std::vector<std::string> parts;
    size_t last = 0;
    size_t i = 0;
    auto isTokenChar = [](char c) {
        return (c >= 'A' && c <= 'Z') || c == '_';
    };
    while (i < upperLine.size())
    {
        size_t mlen = 0;
        if (isTokenChar(upperLine[i]))
        {
            size_t j = i;
            while (j < upperLine.size() && isTokenChar(upperLine[j]))
                ++j;
            mlen = j - i;
        }
        else if (upperLine[i] == '*')
        {
            mlen = 1;
        }
        if (mlen == 0)
        {
            ++i;
            continue;
        }
        parts.emplace_back(upperLine.substr(last, i - last));
        parts.emplace_back(upperLine.substr(i, mlen));
        i += mlen;
        last = i;
    }
    parts.emplace_back(upperLine.substr(last));
    return parts;
}

ParsedGcodeLine parseGcodeLine(std::string_view input)
{
    ParsedGcodeLine out;
    // origline = line.strip() — BEFORE ';' truncation, preserving case and
    // comments (upstream keeps the comment in commandline).
    out.commandLine = trimAscii(input);

    std::string line = out.commandLine;
    size_t cpos = line.find(';');
    if (cpos != std::string::npos)
        line.resize(cpos);

    auto parts = splitCommandParts(upperAscii(line));
    auto at = [&](size_t i) -> const std::string& {
        static const std::string empty;
        return i < parts.size() ? parts[i] : empty;
    };

    if (parts.size() >= 2 && parts[0] + parts[1] == "N")
    {
        // Skip line number: cmd = join(parts[3:5]).strip()
        out.command = trimAscii(at(3) + at(4));
    }
    else
    {
        out.command = trimAscii(at(0) + at(1) + at(2));
    }

    // params = {parts[i]: parts[i+1].strip() for i in 1,3,5,...}
    // parts always has odd length (text/token alternation), so i+1 exists.
    for (size_t i = 1; i + 1 < parts.size(); i += 2)
        out.params.set(parts[i], trimAscii(parts[i + 1]));
    return out;
}

// -- GcodeCommand ---------------------------------------------------------------

GcodeCommand::GcodeCommand(std::string command, std::string commandLine,
                           ParamMap params, bool needAck,
                           IGcodeResponder* responder)
    : command_(std::move(command)),
      commandLine_(std::move(commandLine)),
      params_(std::move(params)),
      needAck_(needAck),
      responder_(responder)
{
}

std::string GcodeCommand::rawParams() const
{
    // Port of upstream get_raw_command_parameters(). Python uses signed
    // indices; find() can return -1 (added to param_start).
    const std::string& command = command_;
    const std::string& origline = commandLine_;
    ptrdiff_t paramStart = static_cast<ptrdiff_t>(command.size());
    ptrdiff_t paramEnd = static_cast<ptrdiff_t>(origline.size());

    auto upperOf = [](std::string_view s) {
        std::string out(s);
        for (char& c : out)
            c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
        return out;
    };

    std::string prefix = upperOf(std::string_view(origline).substr(
        0, std::min<size_t>(paramStart, origline.size())));
    if (prefix != command)
    {
        // Skip any gcode line-number and ignore any trailing checksum.
        std::string up = upperOf(origline);
        auto pos = up.find(command);
        paramStart += pos == std::string::npos
                          ? -1
                          : static_cast<ptrdiff_t>(pos);
        size_t star = origline.rfind('*');
        if (star != std::string::npos)
        {
            // origline[star+1:].isdigit() — false for empty suffix.
            bool digits = star + 1 < origline.size();
            for (size_t i = star + 1; digits && i < origline.size(); ++i)
                digits = std::isdigit(static_cast<unsigned char>(origline[i])) != 0;
            if (digits)
                paramEnd = static_cast<ptrdiff_t>(star);
        }
    }
    if (paramStart < 0)
        paramStart = 0;
    if (paramStart < paramEnd &&
        paramStart < static_cast<ptrdiff_t>(origline.size()) &&
        isSpace(origline[static_cast<size_t>(paramStart)]))
        ++paramStart;
    if (paramStart >= paramEnd)
        return "";
    return origline.substr(static_cast<size_t>(paramStart),
                           static_cast<size_t>(paramEnd - paramStart));
}

bool GcodeCommand::ack(std::optional<std::string> msg)
{
    if (!needAck_)
        return false;
    std::string okMsg = "ok";
    if (msg && !msg->empty())
        okMsg = "ok " + *msg;
    if (responder_)
        responder_->respondRaw(okMsg);
    needAck_ = false;
    return true;
}

namespace {

/// Shared upstream get(): fetch raw -> parse -> range-check.
template <typename T>
T getParsedImpl(const GcodeCommand& self, const std::string& name,
                bool hasDefault, const T& def,
                std::optional<double> minval, std::optional<double> maxval,
                std::optional<double> above, std::optional<double> below,
                T (*parser)(const std::string&))
{
    const std::string* raw = self.params().find(name);
    if (!raw)
    {
        if (!hasDefault)
            throw CommandError("Error on '" + self.commandLine() +
                               "': missing " + name);
        return def;
    }
    T value;
    try
    {
        value = parser(*raw);
    }
    catch (...)
    {
        throw CommandError("Error on '" + self.commandLine() +
                           "': unable to parse " + *raw);
    }
    double dv = static_cast<double>(value);
    if (minval && dv < *minval)
        throw CommandError("Error on '" + self.commandLine() + "': " + name +
                           " must have minimum of " + pyNumStr(*minval));
    if (maxval && dv > *maxval)
        throw CommandError("Error on '" + self.commandLine() + "': " + name +
                           " must have maximum of " + pyNumStr(*maxval));
    if (above && dv <= *above)
        throw CommandError("Error on '" + self.commandLine() + "': " + name +
                           " must be above " + pyNumStr(*above));
    if (below && dv >= *below)
        throw CommandError("Error on '" + self.commandLine() + "': " + name +
                           " must be below " + pyNumStr(*below));
    return value;
}

int64_t parseIntParam(const std::string& s)
{
    return ConfigFile::parseInt(s);
}
double parseFloatParam(const std::string& s)
{
    return ConfigFile::parseFloat(s);
}

} // namespace

std::string GcodeCommand::get(const std::string& name) const
{
    const std::string* raw = params_.find(name);
    if (!raw)
        throw CommandError("Error on '" + commandLine_ + "': missing " + name);
    return *raw;
}

std::string GcodeCommand::get(const std::string& name,
                              const std::string& def) const
{
    const std::string* raw = params_.find(name);
    return raw ? *raw : def;
}

int64_t GcodeCommand::getInt(const std::string& name) const
{
    return getParsedImpl<int64_t>(*this, name, false, 0, std::nullopt,
                                  std::nullopt, std::nullopt, std::nullopt,
                                  parseIntParam);
}

int64_t GcodeCommand::getInt(const std::string& name, int64_t def,
                             std::optional<int64_t> minval,
                             std::optional<int64_t> maxval) const
{
    return getParsedImpl<int64_t>(
        *this, name, true, def,
        minval ? std::optional<double>(static_cast<double>(*minval))
               : std::nullopt,
        maxval ? std::optional<double>(static_cast<double>(*maxval))
               : std::nullopt,
        std::nullopt, std::nullopt, parseIntParam);
}

double GcodeCommand::getFloat(const std::string& name) const
{
    return getParsedImpl<double>(*this, name, false, 0.0, std::nullopt,
                                 std::nullopt, std::nullopt, std::nullopt,
                                 parseFloatParam);
}

double GcodeCommand::getFloat(const std::string& name, double def,
                              std::optional<double> minval,
                              std::optional<double> maxval,
                              std::optional<double> above,
                              std::optional<double> below) const
{
    return getParsedImpl<double>(*this, name, true, def, minval, maxval,
                                 above, below, parseFloatParam);
}

} // namespace tether::klipper::host
