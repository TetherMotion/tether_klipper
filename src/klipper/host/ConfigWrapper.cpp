// SPDX-License-Identifier: Apache-2.0 OR MIT
// ConfigWrapper.cpp — port of configfile.py ConfigWrapper

#include "tether/klipper/host/ConfigWrapper.hpp"

#include "tether/klipper/host/ConfigFile.hpp"

#include <cctype>
#include <functional>

namespace tether::klipper::host {

ConfigWrapper::ConfigWrapper(Printer* printer, ConfigFile* fileconfig,
                             ConfigAccessTrackingPtr tracking,
                             std::string section, PrinterConfig* printerConfig)
    : printer_(printer),
      fileconfig_(fileconfig),
      tracking_(std::move(tracking)),
      printerConfig_(printerConfig),
      section_(std::move(section))
{
}

ConfigWrapper ConfigWrapper::getSection(const std::string& section) const
{
    return ConfigWrapper(printer_, fileconfig_, tracking_, section,
                         printerConfig_);
}

bool ConfigWrapper::hasSection(const std::string& section) const
{
    return fileconfig_->hasSection(section);
}

std::vector<ConfigWrapper> ConfigWrapper::getPrefixSections(
    const std::string& prefix) const
{
    // Upstream: [self.getsection(s) for s in fileconfig.sections()
    //          if s.startswith(prefix)]
    std::vector<ConfigWrapper> out;
    for (const auto& s : fileconfig_->sections())
        if (s.rfind(prefix, 0) == 0)
            out.push_back(getSection(s));
    return out;
}

std::vector<std::string> ConfigWrapper::getPrefixOptions(
    const std::string& prefix) const
{
    std::vector<std::string> out;
    for (const auto& o : fileconfig_->options(section_))
        if (o.rfind(prefix, 0) == 0)
            out.push_back(o);
    return out;
}

namespace {

std::string toLowerLocal(std::string_view s)
{
    std::string out(s);
    for (char& c : out)
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return out;
}

std::string trimCopy(const std::string& s)
{
    size_t b = 0, e = s.size();
    auto isSp = [](char c) {
        return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\f' ||
               c == '\v';
    };
    while (b < e && isSp(s[b])) ++b;
    while (e > b && isSp(s[e - 1])) --e;
    return s.substr(b, e - b);
}

bool allWhitespace(const std::string& s)
{
    for (char c : s)
        if (c != ' ' && c != '\t' && c != '\n' && c != '\r' && c != '\f' &&
            c != '\v')
            return false;
    return true;
}

} // namespace

void ConfigWrapper::record(const std::string& option, StatusValue&& value) const
{
    if (!tracking_)
        return;
    // Upstream: access_tracking[(section.lower(), option.lower())] = v
    (*tracking_)[{toLowerLocal(section_), toLowerLocal(option)}] =
        std::move(value);
}

[[noreturn]] void ConfigWrapper::throwMissing(const std::string& option) const
{
    throw ConfigError("Option '" + option + "' in section '" + section_ +
                      "' must be specified");
}

[[noreturn]] void ConfigWrapper::throwParse(const std::string& option) const
{
    throw ConfigError("Unable to parse option '" + option + "' in section '" +
                      section_ + "'");
}

std::string ConfigWrapper::rawGet(const std::string& option) const
{
    try
    {
        return fileconfig_->get(section_, option);
    }
    catch (const ConfigError&)
    {
        throwParse(option);
    }
}

void ConfigWrapper::checkIntRange(const std::string& option, int64_t v,
                                  std::optional<int64_t> minval,
                                  std::optional<int64_t> maxval) const
{
    auto bound = [&](const char* what, int64_t b) {
        throw ConfigError("Option '" + option + "' in section '" + section_ +
                          "' must " + what + " " + std::to_string(b));
    };
    if (minval && v < *minval)
        bound("have minimum of", *minval);
    if (maxval && v > *maxval)
        bound("have maximum of", *maxval);
}

void ConfigWrapper::checkFloatRange(const std::string& option, double v,
                                    std::optional<double> minval,
                                    std::optional<double> maxval,
                                    std::optional<double> above,
                                    std::optional<double> below) const
{
    auto bound = [&](const char* what, double b) {
        throw ConfigError("Option '" + option + "' in section '" + section_ +
                          "' must " + what + " " + std::to_string(b));
    };
    if (minval && v < *minval)
        bound("have minimum of", *minval);
    if (maxval && v > *maxval)
        bound("have maximum of", *maxval);
    if (above && v <= *above)
        bound("be above", *above);
    if (below && v >= *below)
        bound("be below", *below);
}

// -- String -----------------------------------------------------------------

std::string ConfigWrapper::get(std::string_view option, bool noteValid) const
{
    const std::string optName{option};
    if (!fileconfig_->hasOption(section_, optName))
        throwMissing(optName);
    std::string v;
    try
    {
        v = fileconfig_->get(section_, optName);
    }
    catch (...)
    {
        throwParse(optName);
    }
    if (noteValid)
        record(optName, statusString(v));
    return v;
}

std::optional<std::string> ConfigWrapper::getOr(
    std::string_view option, std::optional<std::string> fallback,
    bool noteValid) const
{
    const std::string optName{option};
    if (!fileconfig_->hasOption(section_, optName))
    {
        // Upstream records the default only when it is not None.
        if (noteValid && fallback.has_value())
            record(optName, statusString(*fallback));
        return fallback;
    }
    return get(optName, noteValid);
}

// -- Integer ------------------------------------------------------------------

int64_t ConfigWrapper::getInt(std::string_view option,
                              std::optional<int64_t> minval,
                              std::optional<int64_t> maxval,
                              bool noteValid) const
{
    const std::string optName{option};
    if (!fileconfig_->hasOption(section_, optName))
        throwMissing(optName);
    int64_t v;
    try
    {
        v = fileconfig_->getInt(section_, optName);
    }
    catch (...)
    {
        throwParse(optName);
    }
    // Upstream records BEFORE range validation.
    if (noteValid)
        record(optName, statusInt(v));
    checkIntRange(optName, v, minval, maxval);
    return v;
}

std::optional<int64_t> ConfigWrapper::getIntOr(
    std::string_view option, std::optional<int64_t> fallback,
    std::optional<int64_t> minval, std::optional<int64_t> maxval,
    bool noteValid) const
{
    const std::string optName{option};
    if (!fileconfig_->hasOption(section_, optName))
    {
        if (noteValid && fallback.has_value())
            record(optName, statusInt(*fallback));
        return fallback;
    }
    return getInt(optName, minval, maxval, noteValid);
}

// -- Float ----------------------------------------------------------------------

double ConfigWrapper::getFloat(std::string_view option,
                               std::optional<double> minval,
                               std::optional<double> maxval,
                               std::optional<double> above,
                               std::optional<double> below,
                               bool noteValid) const
{
    const std::string optName{option};
    if (!fileconfig_->hasOption(section_, optName))
        throwMissing(optName);
    double v;
    try
    {
        v = fileconfig_->getFloat(section_, optName);
    }
    catch (...)
    {
        throwParse(optName);
    }
    if (noteValid)
        record(optName, statusDouble(v));
    checkFloatRange(optName, v, minval, maxval, above, below);
    return v;
}

std::optional<double> ConfigWrapper::getFloatOr(
    std::string_view option, std::optional<double> fallback,
    std::optional<double> minval, std::optional<double> maxval,
    std::optional<double> above, std::optional<double> below,
    bool noteValid) const
{
    const std::string optName{option};
    if (!fileconfig_->hasOption(section_, optName))
    {
        if (noteValid && fallback.has_value())
            record(optName, statusDouble(*fallback));
        return fallback;
    }
    return getFloat(optName, minval, maxval, above, below, noteValid);
}

// -- Boolean -----------------------------------------------------------------------

bool ConfigWrapper::getBool(std::string_view option, bool noteValid) const
{
    const std::string optName{option};
    if (!fileconfig_->hasOption(section_, optName))
        throwMissing(optName);
    bool v;
    try
    {
        v = fileconfig_->getBoolean(section_, optName);
    }
    catch (...)
    {
        throwParse(optName);
    }
    if (noteValid)
        record(optName, statusBool(v));
    return v;
}

std::optional<bool> ConfigWrapper::getBoolOr(
    std::string_view option, std::optional<bool> fallback, bool noteValid) const
{
    const std::string optName{option};
    if (!fileconfig_->hasOption(section_, optName))
    {
        if (noteValid && fallback.has_value())
            record(optName, statusBool(*fallback));
        return fallback;
    }
    return getBool(optName, noteValid);
}

// -- Lists ---------------------------------------------------------------------------

std::vector<std::string> ConfigWrapper::getList(
    std::string_view option, std::string_view sep,
    std::optional<size_t> count, bool noteValid) const
{
    const std::string optName{option};
    if (!fileconfig_->hasOption(section_, optName))
        throwMissing(optName);
    std::string raw;
    try
    {
        raw = fileconfig_->get(section_, optName);
    }
    catch (...)
    {
        throwParse(optName);
    }
    std::vector<std::string> out;
    if (!allWhitespace(raw))
    {
        size_t start = 0;
        while (true)
        {
            size_t pos = raw.find(sep, start);
            std::string part = raw.substr(
                start, pos == std::string::npos ? std::string::npos
                                                : pos - start);
            out.push_back(trimCopy(part));
            if (pos == std::string::npos)
                break;
            start = pos + sep.size();
        }
    }
    if (count && out.size() != *count)
        throw ConfigError("Option '" + optName + "' in section '" + section_ +
                          "' must have " + std::to_string(*count) +
                          " elements");
    if (noteValid)
    {
        StatusList items;
        for (const auto& s : out)
            items.items.push_back(statusString(s));
        record(optName, statusArray(std::move(items)));
    }
    return out;
}

std::vector<std::vector<std::string>> ConfigWrapper::getLists(
    std::string_view option, const std::vector<std::string>& seps,
    std::optional<size_t> count, bool noteValid) const
{
    const std::string optName{option};
    if (seps.empty())
        throw ConfigError("getlists requires at least one separator");
    if (!fileconfig_->hasOption(section_, optName))
        throwMissing(optName);
    std::string raw;
    try
    {
        raw = fileconfig_->get(section_, optName);
    }
    catch (...)
    {
        throwParse(optName);
    }

    // Upstream lparser: recursive split; seps[pos] splits at each level,
    // pos runs len(seps)-1 .. 0. Empty pieces dropped only above innermost.
    std::function<std::vector<std::vector<std::string>>(const std::string&,
                                                      int)>
        lparser = [&](const std::string& value, int pos)
        -> std::vector<std::vector<std::string>> {
        if (allWhitespace(value))
            return {};
        const std::string& sep = seps[static_cast<size_t>(pos)];
        std::vector<std::string> parts;
        size_t start = 0;
        while (true)
        {
            size_t p = value.find(sep, start);
            std::string piece = value.substr(
                start, p == std::string::npos ? std::string::npos
                                              : p - start);
            parts.push_back(trimCopy(piece));
            if (p == std::string::npos)
                break;
            start = p + sep.size();
        }
        if (pos > 0)
        {
            std::vector<std::vector<std::string>> out;
            for (const auto& piece : parts)
            {
                if (piece.empty())
                    continue;
                auto sub = lparser(piece, pos - 1);
                out.insert(out.end(), sub.begin(), sub.end());
            }
            return out;
        }
        if (count && parts.size() != *count)
            throw ConfigError("Option '" + optName + "' in section '" +
                              section_ + "' must have " +
                              std::to_string(*count) + " elements");
        return {parts};
    };

    auto result = lparser(raw, static_cast<int>(seps.size()) - 1);
    if (noteValid)
    {
        StatusList outer;
        for (const auto& inner : result)
        {
            StatusList items;
            for (const auto& s : inner)
                items.items.push_back(statusString(s));
            outer.items.push_back(statusArray(std::move(items)));
        }
        record(optName, statusArray(std::move(outer)));
    }
    return result;
}

std::optional<std::vector<std::string>> ConfigWrapper::getListOr(
    std::string_view option, std::optional<std::vector<std::string>> fallback,
    std::string_view sep, std::optional<size_t> count, bool noteValid) const
{
    const std::string optName{option};
    if (!fileconfig_->hasOption(section_, optName))
    {
        if (noteValid && fallback.has_value())
        {
            StatusList items;
            for (const auto& s : *fallback)
                items.items.push_back(statusString(s));
            record(optName, statusArray(std::move(items)));
        }
        return fallback;
    }
    return getList(optName, sep, count, noteValid);
}

std::vector<int64_t> ConfigWrapper::getIntList(
    std::string_view option, std::string_view sep,
    std::optional<size_t> count, bool noteValid) const
{
    const std::string optName{option};
    if (!fileconfig_->hasOption(section_, optName))
        throwMissing(optName);
    std::string raw;
    try
    {
        raw = fileconfig_->get(section_, optName);
    }
    catch (...)
    {
        throwParse(optName);
    }
    std::vector<int64_t> out;
    if (!allWhitespace(raw))
    {
        size_t start = 0;
        while (true)
        {
            size_t pos = raw.find(sep, start);
            std::string part = raw.substr(
                start, pos == std::string::npos ? std::string::npos
                                                : pos - start);
            part = trimCopy(part);
            int64_t v;
            try
            {
                v = ConfigFile::parseInt(part);
            }
            catch (...)
            {
                throwParse(optName);
            }
            out.push_back(v);
            if (pos == std::string::npos)
                break;
            start = pos + sep.size();
        }
    }
    if (count && out.size() != *count)
        throw ConfigError("Option '" + optName + "' in section '" + section_ +
                          "' must have " + std::to_string(*count) +
                          " elements");
    if (noteValid)
    {
        StatusList items;
        for (int64_t v : out)
            items.items.push_back(statusInt(v));
        record(optName, statusArray(std::move(items)));
    }
    return out;
}

std::optional<std::vector<int64_t>> ConfigWrapper::getIntListOr(
    std::string_view option, std::optional<std::vector<int64_t>> fallback,
    std::string_view sep, std::optional<size_t> count, bool noteValid) const
{
    const std::string optName{option};
    if (!fileconfig_->hasOption(section_, optName))
    {
        if (noteValid && fallback.has_value())
        {
            StatusList items;
            for (int64_t v : *fallback)
                items.items.push_back(statusInt(v));
            record(optName, statusArray(std::move(items)));
        }
        return fallback;
    }
    return getIntList(optName, sep, count, noteValid);
}

std::vector<double> ConfigWrapper::getFloatList(
    std::string_view option, std::string_view sep,
    std::optional<size_t> count, bool noteValid) const
{
    const std::string optName{option};
    if (!fileconfig_->hasOption(section_, optName))
        throwMissing(optName);
    std::string raw;
    try
    {
        raw = fileconfig_->get(section_, optName);
    }
    catch (...)
    {
        throwParse(optName);
    }
    std::vector<double> out;
    if (!allWhitespace(raw))
    {
        size_t start = 0;
        while (true)
        {
            size_t pos = raw.find(sep, start);
            std::string part = raw.substr(
                start, pos == std::string::npos ? std::string::npos
                                                : pos - start);
            part = trimCopy(part);
            double v;
            try
            {
                v = ConfigFile::parseFloat(part);
            }
            catch (...)
            {
                throwParse(optName);
            }
            out.push_back(v);
            if (pos == std::string::npos)
                break;
            start = pos + sep.size();
        }
    }
    if (count && out.size() != *count)
        throw ConfigError("Option '" + optName + "' in section '" + section_ +
                          "' must have " + std::to_string(*count) +
                          " elements");
    if (noteValid)
    {
        StatusList items;
        for (double v : out)
            items.items.push_back(statusDouble(v));
        record(optName, statusArray(std::move(items)));
    }
    return out;
}

std::optional<std::vector<double>> ConfigWrapper::getFloatListOr(
    std::string_view option, std::optional<std::vector<double>> fallback,
    std::string_view sep, std::optional<size_t> count, bool noteValid) const
{
    const std::string optName{option};
    if (!fileconfig_->hasOption(section_, optName))
    {
        if (noteValid && fallback.has_value())
        {
            StatusList items;
            for (double v : *fallback)
                items.items.push_back(statusDouble(v));
            record(optName, statusArray(std::move(items)));
        }
        return fallback;
    }
    return getFloatList(optName, sep, count, noteValid);
}

// -- Deprecation ------------------------------------------------------------------------

void ConfigWrapper::deprecate(
    std::string_view option,
    const std::optional<std::string>& value) const
{
    const std::string optName{option};
    if (fileconfig_->hasOption(section_, optName))
    {
        if (!printerConfig_)
            throw ConfigError("No configfile object available for deprecate()");
        printerConfig_->deprecate(section_, optName, value, std::nullopt);
    }
}

} // namespace tether::klipper::host
