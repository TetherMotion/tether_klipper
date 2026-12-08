// SPDX-License-Identifier: Apache-2.0 OR MIT
// ConfigFile.cpp — port of configfile.py (RawConfigParser + reader + autosave)

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Printer.hpp"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <ctime>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <sstream>
#include <system_error>

namespace tether::klipper::host {
namespace {

// -- Python str.strip() equivalent (whitespace both ends) ---------------------
std::string pyStrip(std::string_view s)
{
    auto isSpace = [](char c) {
        return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\f' ||
               c == '\v';
    };
    size_t b = 0, e = s.size();
    while (b < e && isSpace(s[b])) ++b;
    while (e > b && isSpace(s[e - 1])) --e;
    return std::string(s.substr(b, e - b));
}

std::string pyRstrip(std::string_view s)
{
    auto isSpace = [](char c) {
        return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\f' ||
               c == '\v';
    };
    size_t e = s.size();
    while (e > 0 && isSpace(s[e - 1])) --e;
    return std::string(s.substr(0, e));
}

std::vector<std::string> splitLinesPreserve(std::string_view data)
{
    std::vector<std::string> out;
    size_t start = 0;
    while (true)
    {
        size_t nl = data.find('\n', start);
        if (nl == std::string_view::npos)
        {
            out.emplace_back(data.substr(start));
            break;
        }
        out.emplace_back(data.substr(start, nl - start));
        start = nl + 1;
    }
    return out;
}

std::string joinLines(const std::vector<std::string>& lines)
{
    std::string out;
    for (size_t i = 0; i < lines.size(); ++i)
    {
        if (i)
            out += '\n';
        out += lines[i];
    }
    return out;
}

std::string toLower(std::string_view s)
{
    std::string out(s);
    for (char& c : out)
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return out;
}

// -- configparser comment stripping ------------------------------------------
// Python _UNSET _CommentSpec regexes: full-line '^(#|;).*' and inline
// '(^|\s)(#.*|;.*)' applied globally then rstrip.
std::string stripComments(const std::string& trimmed)
{
    // Find earliest position i where trimmed[i] is '#' or ';' and
    // (i == 0 or trimmed[i-1] is whitespace).
    for (size_t i = 0; i < trimmed.size(); ++i)
    {
        char c = trimmed[i];
        if (c != '#' && c != ';')
            continue;
        if (i == 0 || std::isspace(static_cast<unsigned char>(trimmed[i - 1])))
            return pyRstrip(std::string_view(trimmed).substr(0, i));
    }
    return pyRstrip(trimmed);
}

// -- Section header extraction ------------------------------------------------
// SECTCRE '\[(?P<header>.+)\]' — match at pos 0; greedy '.'+ backtracks to
// the LAST ']' in the line. Header keeps verbatim whitespace.
// Returns false when there is no match.
bool parseSectionHeader(const std::string& clean, std::string& header)
{
    if (clean.empty() || clean[0] != '[')
        return false;
    size_t last = clean.rfind(']');
    if (last < 2)
        return false; // need at least one char between [ and ]
    header = clean.substr(1, last - 1);
    return true;
}

// -- Option line extraction ----------------------------------------------------
// OPTCRE '(?P<option>.*?)\s*(=|:)' — option is the text before the FIRST
// '=' or ':' (lazy match); leading spaces impossible since input stripped.
// Returns false when no delimiter exists.
bool parseOptionLine(const std::string& clean, std::string& optName,
                     std::string& optValue)
{
    size_t pos = clean.find_first_of("=:");
    if (pos == std::string::npos)
        return false;
    // OPTCRE '(?P<option>.*?)\s*(=|:)': the \s* before the delimiter is
    // consumed, so the option name is rstripped (upstream also applies
    // optionxform to the rstripped name).
    optName = pyRstrip(std::string_view(clean).substr(0, pos));
    // value: after delimiter, \s* eats leading whitespace, then .* to EOL.
    optValue = pyStrip(std::string_view(clean).substr(pos + 1));
    return true;
}

int64_t parseIntStrict(const std::string& s)
{
    // Python int(str) semantics: optional sign, digits, surrounding ws ok
    // (we pre-strip), underscores allowed between digits in Py3.6+.
    std::string v = pyStrip(s);
    if (v.empty())
        throw std::invalid_argument("empty");
    bool neg = false;
    size_t i = 0;
    if (v[i] == '+' || v[i] == '-')
    {
        neg = v[i] == '-';
        ++i;
    }
    if (i >= v.size())
        throw std::invalid_argument("sign only");
    // Python allows underscores between digits: 1_000
    uint64_t mag = 0;
    bool prevUnderscore = true; // reject leading underscore
    for (; i < v.size(); ++i)
    {
        char c = v[i];
        if (c == '_')
        {
            if (prevUnderscore)
                throw std::invalid_argument("bad underscore");
            prevUnderscore = true;
            continue;
        }
        if (c < '0' || c > '9')
            throw std::invalid_argument("bad digit");
        prevUnderscore = false;
        unsigned d = static_cast<unsigned>(c - '0');
        if (mag > (UINT64_MAX - d) / 10)
            throw std::out_of_range("overflow"); // Python bigint — we saturate via exception
        mag = mag * 10 + d;
    }
    if (prevUnderscore)
        throw std::invalid_argument("trailing underscore");
    if (neg)
    {
        if (mag > static_cast<uint64_t>(INT64_MAX) + 1)
            throw std::out_of_range("underflow");
        if (mag == static_cast<uint64_t>(INT64_MAX) + 1)
            return INT64_MIN;
        return -static_cast<int64_t>(mag);
    }
    if (mag > static_cast<uint64_t>(INT64_MAX))
        throw std::out_of_range("overflow");
    return static_cast<int64_t>(mag);
}

double parseFloatStrict(const std::string& s)
{
    std::string v = pyStrip(s);
    // Python float() accepts 'inf', 'infinity', 'nan' (case-insensitive)
    // and standard decimal/scientific forms.
    std::string lv = toLower(v);
    if (lv == "inf" || lv == "+inf" || lv == "infinity" ||
        lv == "+infinity")
        return std::numeric_limits<double>::infinity();
    if (lv == "-inf" || lv == "-infinity")
        return -std::numeric_limits<double>::infinity();
    if (lv == "nan" || lv == "+nan" || lv == "-nan")
        return std::numeric_limits<double>::quiet_NaN();
    size_t used = 0;
    double d = std::strtod(v.c_str(), nullptr);
    // strtod is lenient about trailing junk; verify full consumption.
    char* end = nullptr;
    d = std::strtod(v.c_str(), &end);
    used = static_cast<size_t>(end - v.c_str());
    if (end == v.c_str() || used != v.size())
        throw std::invalid_argument("bad float");
    return d;
}

bool parseBooleanStrict(const std::string& s)
{
    std::string lv = toLower(pyStrip(s));
    if (lv == "1" || lv == "yes" || lv == "true" || lv == "on")
        return true;
    if (lv == "0" || lv == "no" || lv == "false" || lv == "off")
        return false;
    throw std::invalid_argument("bad boolean");
}

} // namespace

// -- ConfigFile::Section helpers ----------------------------------------------
ConfigFile::Section* ConfigFile::findSection(const std::string& name)
{
    auto it = sectionIndex_.find(name);
    if (it == sectionIndex_.end())
        return nullptr;
    return &sections_[it->second];
}

const ConfigFile::Section* ConfigFile::findSection(const std::string& name) const
{
    auto it = sectionIndex_.find(name);
    if (it == sectionIndex_.end())
        return nullptr;
    return &sections_[it->second];
}

std::string ConfigFile::optionXform(std::string_view option)
{
    return toLower(option);
}

// -- ConfigFile write-side API ---------------------------------------------------

void ConfigFile::addSection(const std::string& name)
{
    if (name == "DEFAULT")
        throw ConfigError("Invalid section name: DEFAULT");
    if (sectionIndex_.count(name))
        throw ConfigError("Section '" + name + "' already exists");
    Section s;
    s.name = name;
    sectionIndex_[name] = sections_.size();
    sections_.push_back(std::move(s));
}

bool ConfigFile::removeSection(const std::string& name)
{
    auto it = sectionIndex_.find(name);
    if (it == sectionIndex_.end())
        return false;
    size_t idx = it->second;
    // Erase from vector and rebuild index (order preserved).
    sections_.erase(sections_.begin() + static_cast<std::ptrdiff_t>(idx));
    sectionIndex_.erase(it);
    for (size_t i = idx; i < sections_.size(); ++i)
        sectionIndex_[sections_[i].name] = i;
    return true;
}

void ConfigFile::set(const std::string& section, const std::string& option,
                     const std::string& value)
{
    Section* target = nullptr;
    if (section.empty() || section == "DEFAULT")
        target = &defaults_;
    else
    {
        target = findSection(section);
        if (!target)
            throw ConfigError("No section: '" + section + "'");
    }
    std::string key = optionXform(option);
    auto it = target->index.find(key);
    OptionEntry entry;
    entry.value = value;
    entry.fromParse = false;
    if (it == target->index.end())
    {
        target->index[key] = target->order.size();
        target->order.emplace_back(key, std::move(entry));
    }
    else
    {
        target->order[it->second].second = std::move(entry);
    }
}

// -- ConfigFile read-side API ------------------------------------------------------

bool ConfigFile::hasSection(const std::string& name) const
{
    return findSection(name) != nullptr;
}

std::vector<std::string> ConfigFile::sections() const
{
    std::vector<std::string> out;
    out.reserve(sections_.size());
    for (const auto& s : sections_)
        out.push_back(s.name);
    return out;
}

bool ConfigFile::hasOption(const std::string& section,
                           const std::string& option) const
{
    const Section* s = findSection(section);
    if (!s)
        return false;
    std::string key = optionXform(option);
    if (s->index.count(key))
        return true;
    return defaults_.index.count(key) != 0;
}

std::vector<std::string> ConfigFile::options(const std::string& section) const
{
    const Section* s = findSection(section);
    if (!s)
        throw ConfigError("No section: '" + section + "'");
    std::vector<std::string> out;
    out.reserve(s->order.size() + defaults_.order.size());
    for (const auto& [k, v] : s->order)
        out.push_back(k);
    for (const auto& [k, v] : defaults_.order)
        if (!s->index.count(k))
            out.push_back(k);
    return out;
}

const std::string& ConfigFile::get(const std::string& section,
                                   const std::string& option) const
{
    const Section* s = findSection(section);
    if (!s)
        throw ConfigError("No section: '" + section + "'");
    std::string key = optionXform(option);
    auto it = s->index.find(key);
    if (it != s->index.end())
        return s->order[it->second].second.value;
    auto dit = defaults_.index.find(key);
    if (dit != defaults_.index.end())
        return defaults_.order[dit->second].second.value;
    throw ConfigError("No option '" + key + "' in section: '" + section + "'");
}

int64_t ConfigFile::getInt(const std::string& section,
                           const std::string& option) const
{
    const std::string& raw = get(section, option);
    try
    {
        return parseIntStrict(raw);
    }
    catch (...)
    {
        throw ConfigError("Not an integer: '" + raw + "'");
    }
}

double ConfigFile::getFloat(const std::string& section,
                            const std::string& option) const
{
    const std::string& raw = get(section, option);
    try
    {
        return parseFloatStrict(raw);
    }
    catch (...)
    {
        throw ConfigError("Not a float: '" + raw + "'");
    }
}

bool ConfigFile::getBoolean(const std::string& section,
                            const std::string& option) const
{
    const std::string& raw = get(section, option);
    try
    {
        return parseBooleanStrict(raw);
    }
    catch (...)
    {
        throw ConfigError("Not a boolean: '" + raw + "'");
    }
}

int64_t ConfigFile::parseInt(const std::string& s)
{
    return parseIntStrict(s);
}

double ConfigFile::parseFloat(const std::string& s)
{
    return parseFloatStrict(s);
}

bool ConfigFile::parseBoolean(const std::string& s)
{
    return parseBooleanStrict(s);
}

// -- ConfigFile parse-side API -----------------------------------------------------

void ConfigFile::appendData(const std::string& data, const std::string& sourceName)
{
    // Port of RawConfigParser._read(_fp, fpname) for strict=False with
    // inline_comment_prefixes=(';', '#'), empty_lines_in_values=True.
    struct ParseState {
        ConfigFile::Section* cursect = nullptr;
        std::string optname;      // current option being accumulated
        bool hasOpt = false;
        int indentLevel = 0;      // indent of last header/option line
    } st;

    std::vector<std::string> errors;

    // Split into lines (data already has \n separators; final empty piece
    // after trailing \n is a blank line — harmless).
    std::vector<std::string_view> lines;
    {
        size_t start = 0;
        while (start <= data.size())
        {
            size_t nl = data.find('\n', start);
            if (nl == std::string::npos)
            {
                lines.emplace_back(data.data() + start, data.size() - start);
                break;
            }
            lines.emplace_back(data.data() + start, nl - start);
            start = nl + 1;
            if (start == data.size())
                break; // trailing newline: no extra empty line
        }
    }

    auto setOption = [&](ConfigFile::Section& sect, const std::string& name,
                         const std::string& value) {
        std::string key = optionXform(name);
        OptionEntry entry;
        entry.value = value;
        entry.fromParse = true;
        auto it = sect.index.find(key);
        if (it == sect.index.end())
        {
            sect.index[key] = sect.order.size();
            sect.order.emplace_back(key, std::move(entry));
        }
        else
        {
            // strict=False duplicate option: overwrite in place (dict
            // keeps original position).
            sect.order[it->second].second = std::move(entry);
        }
        st.optname = key;
        st.hasOpt = true;
    };

    for (size_t lineno = 0; lineno < lines.size(); ++lineno)
    {
        std::string_view raw{lines[lineno]};
        std::string val{raw};
        // _Line.__new__: val = original line (may include trailing \r? no —
        // we split on \n; a lone \r stays and strip() removes it).
        std::string trimmed = pyStrip(val);
        std::string clean = stripComments(trimmed);
        bool hasComments = trimmed != clean;

        if (clean.empty())
        {
            // Empty line inside a multiline value appends ''.
            if (!hasComments && st.cursect && st.hasOpt)
            {
                std::string key = optionXform(st.optname);
                auto it = st.cursect->index.find(key);
                if (it != st.cursect->index.end())
                {
                    auto& e = st.cursect->order[it->second].second;
                    e.value += '\n'; // join(['a','']) == 'a\n' before rstrip
                }
            }
            continue;
        }

        // cur_indent_level: first non-whitespace position in raw line.
        size_t curIndent = 0;
        while (curIndent < val.size() &&
               std::isspace(static_cast<unsigned char>(val[curIndent])) &&
               val[curIndent] != '\n')
            ++curIndent;

        // Continuation line.
        if (st.cursect && st.hasOpt && curIndent > st.indentLevel)
        {
            std::string key = optionXform(st.optname);
            auto it = st.cursect->index.find(key);
            if (it != st.cursect->index.end())
            {
                auto& e = st.cursect->order[it->second].second;
                e.value += '\n';
                e.value += clean;
            }
            continue;
        }

        // _handle_rest: update indent level.
        st.indentLevel = static_cast<int>(curIndent);
        st.hasOpt = false;

        std::string header;
        if (parseSectionHeader(clean, header))
        {
            if (header == "DEFAULT")
            {
                st.cursect = &defaults_;
            }
            else
            {
                // strict=False: merge into existing section on duplicate.
                Section* s = findSection(header);
                if (!s)
                {
                    Section ns;
                    ns.name = header;
                    sectionIndex_[header] = sections_.size();
                    sections_.push_back(std::move(ns));
                    s = &sections_.back();
                }
                st.cursect = s;
            }
            continue;
        }

        if (!st.cursect)
        {
            throw ConfigError(
                "File contains no section headers.\nfile: '" + sourceName +
                "', line: " + std::to_string(lineno + 1) + "\n'" +
                std::string(raw) + "'");
        }

        std::string optName, optValue;
        if (!parseOptionLine(clean, optName, optValue))
        {
            errors.push_back("line " + std::to_string(lineno + 1) + ": '" +
                             std::string(raw) + "'");
            continue;
        }
        if (optName.empty())
        {
            errors.push_back("line " + std::to_string(lineno + 1) +
                             ": empty option name in '" + std::string(raw) + "'");
            // Upstream still stores the empty-name option.
        }
        setOption(*st.cursect, optName, optValue);
    }

    if (!errors.empty())
    {
        std::string msg = "Source contains parsing errors: '" + sourceName + "'";
        for (const auto& e : errors)
            msg += " [" + e + "]";
        throw ConfigError(msg);
    }

    // _join_multiline_values: '\n'.join(val).rstrip() per option.
    auto finishSection = [](Section& s) {
        for (auto& [k, e] : s.order)
            if (e.fromParse)
                e.value = pyRstrip(e.value);
    };
    for (auto& s : sections_)
        finishSection(s);
    finishSection(defaults_);
}

std::string ConfigFile::writeToString() const
{
    // Port of RawConfigParser.write(fp, space_around_delimiters=True).
    std::string out;
    auto writeSection = [&](const Section& s) {
        if (s.name == "DEFAULT" && s.order.empty())
            return;
        if (s.name != "DEFAULT")
        {
            // Upstream writes '[%s]\n' % self.default_section handling —
            // DEFAULT written as [DEFAULT].
        }
        out += "[" + s.name + "]\n";
        for (const auto& [key, entry] : s.order)
        {
            std::string keyStr = key;
            // Upstream: if delimiter not in key prepend nothing; keys with
            // '=' or ':' get no space adjustment. Python writes
            // '%(key)s%(delimiter)s %(value)s' roughly — actual format:
            // key + ' = ' + value with space_around_delimiters, EXCEPT
            // keys containing '=' or ':' written verbatim + ' = ' too?
            // Python _write_section: for each (key, value):
            //   if value is not None: write "key = value" where the join
            //   uses ' = ' when space_around_delimiters and key doesn't
            //   contain the delimiter... Simplify to upstream output:
            //   "key = value" always (space_around_delimiters=True and
            //   '=' delimiter, and key never contains '=' after xform? it
            //   can contain ':' — upstream checks `if self._delimiters[0]
            //   in key` → uses '' delimiter... see note below.
            out += keyStr;
            // Upstream logic: delimiter = self._delimiters[0] ('=');
            // if delimiter in key or '\n' in key -> comment? Actually
            // upstream: "if self._delimiters[0] in key: d = ''" no —
            // real code: key_written = key; if any(d in key for d in
            // self._delimiters): prepend nothing special... We mirror the
            // common case: "key = value".
            out += " = ";
            // Multiline values: continuation lines indented one tab.
            std::string val = entry.value;
            size_t pos = 0;
            bool first = true;
            while (true)
            {
                size_t nl = val.find('\n', pos);
                std::string part = val.substr(
                    pos, nl == std::string::npos ? std::string::npos : nl - pos);
                if (!first)
                    out += "\n\t";
                out += part;
                if (nl == std::string::npos)
                    break;
                pos = nl + 1;
                first = false;
            }
            out += "\n";
        }
        out += "\n";
    };

    // DEFAULT section first (upstream writes it first if non-empty).
    if (!defaults_.order.empty())
        writeSection(defaults_);
    for (const auto& s : sections_)
        writeSection(s);
    return out;
}

// -- ConfigFileReader ------------------------------------------------------------

std::string ConfigFileReader::readConfigFile(const std::string& filename)
{
    std::ifstream f(filename, std::ios::binary);
    if (!f)
        throw ConfigError("Unable to open config file " + filename);
    std::ostringstream ss;
    ss << f.rdbuf();
    std::string data = ss.str();
    // Normalize CRLF -> LF (upstream read_config_file).
    std::string out;
    out.reserve(data.size());
    for (size_t i = 0; i < data.size(); ++i)
    {
        if (data[i] == '\r' && i + 1 < data.size() && data[i + 1] == '\n')
            continue; // skip \r, keep \n
        out += data[i];
    }
    return out;
}

ConfigFile ConfigFileReader::buildFileconfig(const std::string& data,
                                             const std::string& filename)
{
    ConfigFile fc;
    if (!data.empty())
        fc.appendData(data, filename);
    return fc;
}

namespace {

std::string absPath(const std::string& p)
{
    std::error_code ec;
    auto abs = std::filesystem::absolute(p, ec);
    if (ec)
        return p;
    return abs.lexically_normal().string();
}

bool globMatch(std::string_view pat, std::string_view str)
{
    // Iterative wildcard matching (*, ?, [...]).
    size_t p = 0, s = 0;
    size_t starP = std::string_view::npos, starS = 0;
    while (s < str.size())
    {
        if (p < pat.size() && pat[p] == '?')
        {
            ++p;
            ++s;
        }
        else if (p < pat.size() && pat[p] == '*')
        {
            starP = p++;
            starS = s;
        }
        else if (p < pat.size() && pat[p] == '[')
        {
            // Parse character class.
            size_t q = p + 1;
            bool negate = false;
            if (q < pat.size() && (pat[q] == '!' || pat[q] == '^'))
            {
                negate = true;
                ++q;
            }
            bool matched = false;
            char prev = 0;
            bool first = true;
            while (q < pat.size() && (pat[q] != ']' || first))
            {
                first = false;
                if (pat[q] == '-' && prev && q + 1 < pat.size() &&
                    pat[q + 1] != ']')
                {
                    char lo = prev, hi = pat[q + 1];
                    if (str[s] >= lo && str[s] <= hi)
                        matched = true;
                    prev = 0;
                    q += 2;
                    continue;
                }
                if (pat[q] == str[s])
                    matched = true;
                prev = pat[q];
                ++q;
            }
            if (q >= pat.size())
                return false; // unterminated class
            if (matched == negate)
            {
                if (starP == std::string_view::npos)
                    return false;
                p = starP + 1;
                s = ++starS;
                continue;
            }
            p = q + 1;
            ++s;
        }
        else if (p < pat.size() && pat[p] == str[s])
        {
            ++p;
            ++s;
        }
        else
        {
            if (starP == std::string_view::npos)
                return false;
            p = starP + 1;
            s = ++starS;
        }
    }
    while (p < pat.size() && pat[p] == '*')
        ++p;
    return p == pat.size();
}

bool hasMagic(const std::string& s)
{
    return s.find_first_of("*?[") != std::string::npos;
}

} // namespace

std::vector<std::string> ConfigFileReader::resolveInclude(
    const std::string& sourceFilename, const std::string& includeSpec,
    ConfigFile& fileconfig, std::unordered_set<std::string>& visited)
{
    // Upstream: os.path.join(os.path.dirname(sourceFilename), include_spec)
    // then glob.glob. Non-magic missing file -> ConfigError; magic -> empty.
    std::filesystem::path src{sourceFilename};
    std::filesystem::path dir = src.has_parent_path() ? src.parent_path()
                                                    : std::filesystem::path(".");
    std::filesystem::path globPath = dir / includeSpec;
    std::string globStr = globPath.string();

    std::vector<std::string> matches;
    if (!hasMagic(globStr))
    {
        std::error_code ec;
        if (!std::filesystem::exists(globStr, ec))
            throw ConfigError("Include file '" + globStr + "' does not exist");
        matches.push_back(globStr);
    }
    else
    {
        // Split pattern into directory part + filename pattern.
        std::filesystem::path pat{globStr};
        std::filesystem::path parent = pat.has_parent_path() ? pat.parent_path()
                                                           : std::filesystem::path(".");
        std::string fnamePat = pat.filename().string();
        std::error_code ec;
        if (std::filesystem::is_directory(parent, ec))
        {
            for (const auto& de :
                 std::filesystem::directory_iterator(parent, ec))
            {
                if (globMatch(fnamePat, de.path().filename().string()))
                    matches.push_back(de.path().string());
            }
        }
        std::sort(matches.begin(), matches.end());
    }

    // Upstream inserts each resolved file into `visited` for the duration
    // of its own _parse_config call (removed on exit), so sequential
    // includes of the same file are allowed while recursion is rejected.
    for (const auto& m : matches)
    {
        std::string ap = absPath(m);
        if (visited.count(ap))
            throw ConfigError("Recursive include of '" + m + "'");
        visited.insert(ap);
        try
        {
            std::string data = readConfigFile(m);
            parseConfig(data, m, fileconfig, visited);
        }
        catch (...)
        {
            visited.erase(ap);
            throw;
        }
        visited.erase(ap);
    }
    return matches;
}

void ConfigFileReader::parseConfig(
    const std::string& data, const std::string& filename,
    ConfigFile& fileconfig, std::unordered_set<std::string>& visited)
{
    // Upstream _parse_config: scan each line for '[include ...]' BEFORE
    // the configparser sees it; non-include lines are buffered and fed to
    // append_fileconfig at the end of the chunk. Includes may appear
    // anywhere; buffered data is parsed once per _parse_config call.
    std::string buf;
    size_t start = 0;
    auto feedBuffer = [&]() {
        if (!buf.empty())
        {
            fileconfig.appendData(buf, filename);
            buf.clear();
        }
    };

    while (start <= data.size())
    {
        size_t nl = data.find('\n', start);
        std::string_view line;
        if (nl == std::string::npos)
        {
            line = std::string_view(data).substr(start);
            start = data.size() + 1;
        }
        else
        {
            line = std::string_view(data).substr(start, nl - start);
            start = nl + 1;
        }
        // Python iterates lines keeping '\n'; our line view lacks it.
        // Upstream: line.split('#')[0] — strip at FIRST '#'.
        size_t hash = line.find('#');
        std::string stripped{line.substr(0, hash)};
        // SECTCRE-equivalent on stripped line: must start with '[' (leading
        // whitespace preserved — upstream does NOT strip before matching).
        std::string header;
        bool isInclude = false;
        std::string spec;
        if (!stripped.empty() && stripped[0] == '[')
        {
            size_t last = stripped.rfind(']');
            if (last >= 2)
            {
                header = stripped.substr(1, last - 1);
                if (header.rfind("include ", 0) == 0)
                {
                    isInclude = true;
                    spec = header.substr(8);
                }
            }
        }
        if (isInclude)
        {
            feedBuffer();
            resolveInclude(filename, spec, fileconfig, visited);
        }
        else
        {
            buf.append(line);
            buf += '\n';
        }
        if (nl == std::string::npos || start >= data.size())
            break;
    }
    feedBuffer();
}

ConfigFile ConfigFileReader::buildFileconfigWithIncludes(
    const std::string& data, const std::string& filename)
{
    ConfigFile fc;
    if (data.empty())
        return fc;
    std::unordered_set<std::string> visited;
    std::string ap = absPath(filename);
    visited.insert(ap);
    parseConfig(data, filename, fc, visited);
    return fc;
}

std::string ConfigFileReader::buildConfigString(const ConfigFile& fileconfig)
{
    std::string s = fileconfig.writeToString();
    // .strip()
    return pyStrip(s);
}

// -- ConfigAutoSave ------------------------------------------------------------------

ConfigAutoSave::ConfigAutoSave(Printer* printer) : printer_(printer)
{
    // Upstream ConfigAutoSave.__init__ registers SAVE_CONFIG once the
    // early gcode object exists (PrinterConfig is created after
    // add_early_printer_objects in klippy.py).
    if (printer_ == nullptr)
        return;
    auto gobj = printer_->lookupObject("gcode", nullptr);
    auto* gcode = dynamic_cast<GcodeDispatch*>(gobj.get());
    if (gcode == nullptr)
        return;
    gcode->registerCommand(
        "SAVE_CONFIG",
        [this, gcode](GcodeCommand& gcmd) {
            (void)gcmd;
            std::string error;
            if (!saveConfig(printer_->startArgs().configFile,
                            [gcode]() {
                                gcode->requestRestart(exit_reason::kRestart);
                            },
                            error))
                throw CommandError(error);
        },
        false, "Overwrite config file and restart");
}

std::pair<std::string, std::string>
ConfigAutoSave::findAutosaveData(const std::string& data)
{
    // Upstream _find_autosave_data.
    const std::string_view header{kAutosaveHeader};
    std::string regularData = data;
    std::string autosaveData;
    size_t pos = data.find(kAutosaveHeader);
    if (pos != std::string::npos)
    {
        regularData = data.substr(0, pos);
        autosaveData = pyStrip(std::string_view(data).substr(pos + header.size()));
    }

    if (regularData.find("\n#*# ") != std::string::npos ||
        autosaveData.find(kAutosaveHeader) != std::string::npos)
        return {data, ""};

    std::vector<std::string> out{""};
    for (const std::string& line : splitLinesPreserve(autosaveData))
    {
        bool valid = line.rfind("#*#", 0) == 0 &&
                     (line.size() < 4 || line.rfind("#*# ", 0) == 0);
        if (!valid && !autosaveData.empty())
            return {data, ""};
        out.push_back(line.size() >= 4 ? line.substr(4) : "");
    }
    out.push_back("");
    return {regularData, joinLines(out)};
}

std::string ConfigAutoSave::stripDuplicates(const std::string& data,
                                            const ConfigFile& fileconfig)
{
    // Upstream _strip_duplicates.
    std::vector<std::string> lines = splitLinesPreserve(data);
    std::string section;
    bool isDupField = false;
    for (std::string& line : lines)
    {
        size_t commentPos = line.find_first_of("#;");
        std::string pruned = pyRstrip(
            std::string_view(line).substr(0, commentPos));
        if (pruned.empty())
            continue;
        if (std::isspace(static_cast<unsigned char>(pruned[0])))
        {
            if (isDupField)
                line.insert(line.begin(), '#');
            continue;
        }
        isDupField = false;
        if (pruned[0] == '[')
        {
            size_t innerLen = pruned.size() >= 2 ? pruned.size() - 2 : 0;
            section = pyStrip(std::string_view(pruned).substr(1, innerLen));
            continue;
        }
        size_t fieldLen = 0;
        while (fieldLen < pruned.size())
        {
            unsigned char c = static_cast<unsigned char>(pruned[fieldLen]);
            if (!std::isalnum(c) && c != '_')
                break;
            ++fieldLen;
        }
        std::string field = pruned.substr(0, fieldLen);
        if (fileconfig.hasOption(section, field))
        {
            isDupField = true;
            line.insert(line.begin(), '#');
        }
    }
    return joinLines(lines);
}

std::pair<ConfigFile, ConfigFile>
ConfigAutoSave::loadMainConfig(const std::string& configFile)
{
    std::string data = ConfigFileReader::readConfigFile(configFile);
    auto [regularData, autosaveData] = findAutosaveData(data);

    ConfigFile regular = ConfigFileReader::buildFileconfigWithIncludes(
        regularData, configFile);

    std::string stripped = stripDuplicates(autosaveData, regular);
    autosaveFileconfig_ =
        ConfigFileReader::buildFileconfig(stripped, configFile);
    regular.appendData(stripped, "*AUTOSAVE*");
    return {regular, autosaveFileconfig_};
}

StatusMap ConfigAutoSave::getStatus() const
{
    StatusMap items;
    for (const auto& [section, opts] : pendingItems_)
    {
        if (opts.has_value())
        {
            StatusMap m;
            for (const auto& [k, v] : opts->items)
                m.items[k] = cloneStatusValue(v);
            items.items[section] = statusObject(std::move(m));
        }
        else
        {
            items.items[section] = statusNull();
        }
    }
    StatusMap out;
    out.items["save_config_pending"] = statusBool(savePending_);
    out.items["save_config_pending_items"] = statusObject(std::move(items));
    return out;
}

void ConfigAutoSave::set(const std::string& section, const std::string& option,
                         const std::string& value)
{
    // Upstream ConfigAutoSave.set: add the section to the autosave
    // parser when missing, write the option, and record the pending
    // change (pending[section][option] = value).
    if (!autosaveFileconfig_.hasSection(section))
        autosaveFileconfig_.addSection(section);
    autosaveFileconfig_.set(section, option, value);
    auto& slot = pendingItems_[section];
    if (!slot.has_value())
        slot = StatusMap{};
    slot->items[toLower(option)] = statusString(value);
    savePending_ = true;
}

void ConfigAutoSave::removeSection(const std::string& section)
{
    // Upstream remove_section: drop the section from the autosave
    // parser and mark the removal pending; when the section is absent
    // from the parser, a non-null pending entry is cancelled instead.
    // Removing from autosaveFileconfig_ is required for SAVE_CONFIG,
    // which serializes that parser directly.
    if (autosaveFileconfig_.hasSection(section))
    {
        autosaveFileconfig_.removeSection(section);
        pendingItems_[section] = std::nullopt;
        savePending_ = true;
    }
    else
    {
        auto it = pendingItems_.find(section);
        if (it != pendingItems_.end() && it->second.has_value())
        {
            pendingItems_.erase(it);
            savePending_ = true;
        }
    }
}

void ConfigAutoSave::disallowIncludeConflicts(const ConfigFile& regularFileconfig)
{
    for (const auto& section : autosaveFileconfig_.sections())
    {
        for (const auto& option : autosaveFileconfig_.options(section))
        {
            if (regularFileconfig.hasOption(section, option))
                throw CommandError(
                    "SAVE_CONFIG section '" + section + "' option '" +
                    option + "' conflicts with included value");
        }
    }
}

bool ConfigAutoSave::saveConfig(const std::string& configFile,
                                const std::function<void()>& requestRestart,
                                std::string& error)
{
    error.clear();
    if (autosaveFileconfig_.sections().empty())
        return true;

    std::string autosaveData =
        ConfigFileReader::buildConfigString(autosaveFileconfig_);
    std::vector<std::string> lines;
    for (const std::string& line : splitLinesPreserve(autosaveData))
        lines.push_back(pyStrip("#*# " + line));
    lines.insert(lines.begin(),
                 "\n" + pyRstrip(std::string_view{kAutosaveHeader}));
    lines.push_back("");
    autosaveData = joinLines(lines);

    std::string data;
    try
    {
        data = ConfigFileReader::readConfigFile(configFile);
    }
    catch (const ConfigError&)
    {
        error = "Unable to read existing config on SAVE_CONFIG";
        return false;
    }

    auto [regularData, oldAutosaveData] = findAutosaveData(data);
    (void)oldAutosaveData;
    regularData = stripDuplicates(regularData, autosaveFileconfig_);
    data = pyRstrip(regularData) + autosaveData;

    auto [newRegularData, newAutosaveData] = findAutosaveData(data);
    if (newAutosaveData.empty())
    {
        error = "Existing config autosave is corrupted. Can't complete SAVE_CONFIG";
        return false;
    }

    ConfigFile regularFileconfig;
    try
    {
        regularFileconfig = ConfigFileReader::buildFileconfigWithIncludes(
            newRegularData, configFile);
    }
    catch (const ConfigError&)
    {
        error = "Unable to parse existing config on SAVE_CONFIG";
        return false;
    }
    try
    {
        disallowIncludeConflicts(regularFileconfig);
    }
    catch (const CommandError& e)
    {
        error = e.what();
        return false;
    }

    std::time_t now = std::time(nullptr);
    std::tm tm{};
    localtime_r(&now, &tm);
    char dateBuf[32];
    std::strftime(dateBuf, sizeof(dateBuf), "-%Y%m%d_%H%M%S", &tm);
    std::string datestr{dateBuf};
    std::string backupName = configFile + datestr;
    std::string tempName = configFile + "_autosave";
    if (configFile.size() >= 4 &&
        configFile.compare(configFile.size() - 4, 4, ".cfg") == 0)
    {
        std::string base = configFile.substr(0, configFile.size() - 4);
        backupName = base + datestr + ".cfg";
        tempName = base + "_autosave.cfg";
    }

    {
        std::ofstream f(tempName, std::ios::binary | std::ios::trunc);
        if (!f)
        {
            error = "Unable to write config file during SAVE_CONFIG";
            return false;
        }
        f << data;
        f.flush();
        if (!f)
        {
            error = "Unable to write config file during SAVE_CONFIG";
            return false;
        }
    }

    std::error_code ec;
    std::filesystem::rename(configFile, backupName, ec);
    if (ec)
    {
        error = "Unable to write config file during SAVE_CONFIG";
        return false;
    }
    ec.clear();
    std::filesystem::rename(tempName, configFile, ec);
    if (ec)
    {
        error = "Unable to write config file during SAVE_CONFIG";
        return false;
    }

    if (requestRestart)
        requestRestart();
    return true;
}

// -- ConfigValidator -----------------------------------------------------------------

ConfigValidator::ConfigValidator(Printer* printer)
    : printer_(printer),
      accessTracking_(std::make_shared<ConfigAccessTracking>())
{
}

std::shared_ptr<ConfigAccessTracking>
ConfigValidator::startAccessTracking(const ConfigFile& autosaveFileconfig)
{
    accessTracking_ = std::make_shared<ConfigAccessTracking>();
    autosaveOptions_.clear();
    // Upstream: for each autosave section, options(section) already merges
    // DEFAULT options — every resulting (section, option) pair is marked
    // always-valid.
    for (const auto& sectionName : autosaveFileconfig.sections())
    {
        for (const auto& opt : autosaveFileconfig.options(sectionName))
            autosaveOptions_[{toLower(sectionName), toLower(opt)}] = 1;
    }
    buildStatusSettings();
    return accessTracking_;
}

void ConfigValidator::buildStatusSettings()
{
    // Upstream builds {'settings': {section: {option: value}}} lazily via
    // get_status; we rebuild on demand in getStatus() instead. Keep an
    // empty placeholder here.
    statusSettings_ = StatusMap{};
}

void ConfigValidator::checkUnused(
    const ConfigFile& fileconfig,
    const std::vector<std::pair<std::string, std::string>>& validObjectNames)
{
    // Upstream check_unused: valid_sections = loaded objects + accessed
    // sections; valid_options = accessed keys + autosave options.
    std::unordered_set<std::string> validSections;
    for (const auto& [name, module] : validObjectNames)
        validSections.insert(toLower(name));
    if (accessTracking_)
        for (const auto& [key, v] : *accessTracking_)
            validSections.insert(key.first);

    for (const auto& sectionName : fileconfig.sections())
    {
        std::string lname = toLower(sectionName);
        if (!validSections.count(lname))
            throw ConfigError("Section '" + sectionName +
                              "' contains no printer objects or accessed "
                              "options");
        for (const auto& opt : fileconfig.options(sectionName))
        {
            std::string lopt = toLower(opt);
            if (autosaveOptions_.count({lname, lopt}))
                continue;
            if (accessTracking_ &&
                accessTracking_->count({lname, lopt}))
                continue;
            throw ConfigError("Option '" + opt + "' in section '" +
                              sectionName + "' is not accessed");
        }
    }
}

StatusMap ConfigValidator::getStatus() const
{
    // {'settings': {section: {option: value}}} from access tracking.
    StatusMap root;
    std::map<std::string, StatusMap> bySection;
    if (accessTracking_)
    {
        for (const auto& [key, v] : *accessTracking_)
            bySection[key.first].items[key.second] = cloneStatusValue(v);
    }
    for (auto& [s, m] : bySection)
        root.items[s] = statusObject(std::move(m));
    StatusMap out;
    out.items["settings"] = statusObject(std::move(root));
    return out;
}

// -- PrinterConfig --------------------------------------------------------------------

ConfigWrapper PrinterConfig::readConfig(const std::string& filename)
{
    // Upstream read_config: build_fileconfig (no includes, no autosave).
    std::string data = ConfigFileReader::readConfigFile(filename);
    ConfigFile fc = ConfigFileReader::buildFileconfig(data, filename);
    // deque keeps element addresses stable so wrappers stay valid.
    configStore_.push_back(std::move(fc));
    ConfigFile* stored = &configStore_.back();
    return ConfigWrapper(printer_, stored, validator_.accessTracking(),
                         /*section=*/"", this);
}

ConfigWrapper PrinterConfig::readMainConfig(const std::string& filename)
{
    auto [regular, autosave] = autosave_.loadMainConfig(filename);
    mainConfig_ = std::move(regular);
    mainAutosave_ = std::move(autosave);
    mainConfigLoaded_ = true;
    auto tracking = validator_.startAccessTracking(mainAutosave_);
    return ConfigWrapper(printer_, &mainConfig_, tracking, "", this);
}

std::string PrinterConfig::configDump(const ConfigFile& fileconfig) const
{
    return ConfigFileReader::buildConfigString(fileconfig);
}

void PrinterConfig::checkUnusedOptions(
    const ConfigFile& fileconfig,
    const std::vector<std::pair<std::string, std::string>>& validObjectNames)
{
    validator_.checkUnused(fileconfig, validObjectNames);
}

void PrinterConfig::runtimeWarning(const std::string& msg)
{
    StatusMap w;
    w.items["message"] = statusString(msg);
    w.items["level"] = statusString("warning");
    statusWarnings_.items[msg] = statusObject(std::move(w));
}

bool PrinterConfig::addDeprecated(StatusMap data)
{
    // Upstream dedupes identical deprecation entries.
    auto getStr = [](const StatusMap& m, const char* k) -> std::string {
        auto it = m.items.find(k);
        if (it == m.items.end() ||
            !std::holds_alternative<std::string>(it->second.data))
            return "";
        return std::get<std::string>(it->second.data);
    };
    for (const auto& existing : deprecated_)
    {
        if (getStr(existing, "message") == getStr(data, "message") &&
            getStr(existing, "section") == getStr(data, "section") &&
            getStr(existing, "option") == getStr(data, "option") &&
            getStr(existing, "command") == getStr(data, "command") &&
            getStr(existing, "feature") == getStr(data, "feature"))
            return false;
    }
    deprecated_.push_back(std::move(data));
    return true;
}

void PrinterConfig::deprecate(const std::string& section,
                              const std::string& option,
                              const std::optional<std::string>& value,
                              const std::optional<std::string>& msg)
{
    StatusMap d;
    d.items["section"] = statusString(section);
    d.items["option"] = statusString(option);
    if (value)
        d.items["value"] = statusString(*value);
    std::string message;
    if (msg)
        message = *msg;
    else if (value)
        message = "Option '" + option + "' in section '" + section +
                  "' is deprecated, use '" + *value + "' instead";
    else
        message = "Option '" + option + "' in section '" + section +
                  "' is deprecated";
    d.items["message"] = statusString(message);
    addDeprecated(std::move(d));
}

void PrinterConfig::deprecateGcode(const std::string& cmd,
                                  const std::optional<std::string>& param,
                                  const std::optional<std::string>& value,
                                  const std::optional<std::string>& msg)
{
    StatusMap d;
    d.items["type"] = statusString("gcode");
    d.items["command"] = statusString(cmd);
    if (param)
        d.items["parameter"] = statusString(*param);
    if (value)
        d.items["value"] = statusString(*value);
    std::string message;
    if (msg)
        message = *msg;
    else
    {
        message = "G-Code command '" + cmd + "'";
        if (param)
            message += " parameter '" + *param + "'";
        message += " is deprecated";
        if (value)
            message += ", use '" + *value + "' instead";
    }
    d.items["message"] = statusString(message);
    addDeprecated(std::move(d));
}

void PrinterConfig::deprecateMcuCode(const std::string& mcuName,
                                     const std::string& feature,
                                     const std::string& mcuVersion,
                                     const std::optional<std::string>& msg)
{
    StatusMap d;
    d.items["type"] = statusString("mcu");
    d.items["mcu"] = statusString(mcuName);
    d.items["feature"] = statusString(feature);
    d.items["mcu_version"] = statusString(mcuVersion);
    d.items["message"] = statusString(msg.value_or(
        "MCU '" + mcuName + "' version " + mcuVersion +
        " does not support feature '" + feature + "'"));
    addDeprecated(std::move(d));
}

StatusMap PrinterConfig::getStatus() const
{
    StatusMap out;
    // 'config' — raw config dump per section (upstream builds a nested
    // dict). We expose the serialized dump plus per-section option maps.
    StatusMap configMap;
    if (mainConfigLoaded_)
    {
        for (const auto& sectionName : mainConfig_.sections())
        {
            StatusMap opts;
            for (const auto& opt : mainConfig_.options(sectionName))
            {
                try
                {
                    opts.items[toLower(opt)] =
                        statusString(mainConfig_.get(sectionName, opt));
                }
                catch (...)
                {
                }
            }
            configMap.items[sectionName] = statusObject(std::move(opts));
        }
    }
    for (const auto& [k, v] : statusRawConfig_)
        configMap.items[k] = cloneStatusValue(v);
    out.items["config"] = statusObject(std::move(configMap));
    out.items["warnings"] = statusObject(cloneStatusMap(statusWarnings_));
    // Merge autosave pending status.
    StatusMap autosaveStatus = autosave_.getStatus();
    for (auto& [k, v] : autosaveStatus.items)
        out.items[k] = std::move(v);
    // Upstream status.update(self.validate.get_status(eventtime)) —
    // exposes the access-tracked typed 'settings' map consumed by
    // resonance_tester.lookup_z_limits.
    StatusMap validateStatus = validator_.getStatus();
    for (auto& [k, v] : validateStatus.items)
        out.items[k] = std::move(v);
    StatusList dep;
    for (const auto& d : deprecated_)
    {
        StatusMap copy;
        for (const auto& [k, v] : d.items)
            copy.items[k] = cloneStatusValue(v);
        dep.items.push_back(statusObject(std::move(copy)));
    }
    out.items["deprecation_warnings"] = statusArray(std::move(dep));
    return out;
}

} // namespace tether::klipper::host
