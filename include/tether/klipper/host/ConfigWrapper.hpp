#pragma once

/**
 * @file ConfigWrapper.hpp
 * @brief ConfigWrapper port (configfile.py): typed config access with
 * upstream-compatible use tracking, defaults, range checks, and choices.
 *
 * Every successful access records (lowercase_section, lowercase_option) ->
 * typed StatusValue in the shared access-tracking map unless noteValid is
 * false.  A used default is recorded only when it is not None, matching
 * upstream _get_wrapper.
 */

#include "ConfigFile.hpp"
#include "StatusTypes.hpp"

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

namespace tether::klipper::host {

class Printer;
class PrinterConfig;

// ConfigAccessTracking / ConfigAccessTrackingPtr are defined in
// ConfigFile.hpp (included above).

class ConfigWrapper {
public:
    /**
     * @param printer Owning printer (may be nullptr in unit tests).
     * @param fileconfig Parsed config store (non-owning).
     * @param tracking Shared access-tracking map.
     * @param section Section name this wrapper is bound to.
     * @param printerConfig The "configfile" printer object used by
     *        deprecate(); may be nullptr (deprecate then throws).
     */
    ConfigWrapper(Printer* printer, ConfigFile* fileconfig,
                  ConfigAccessTrackingPtr tracking, std::string section,
                  PrinterConfig* printerConfig = nullptr);

    const std::string& getName() const { return section_; }
    Printer* getPrinter() const { return printer_; }
    ConfigFile* fileconfig() const { return fileconfig_; }

    ConfigWrapper getSection(const std::string& section) const;
    bool hasSection(const std::string& section) const;
    std::vector<ConfigWrapper> getPrefixSections(const std::string& prefix) const;
    std::vector<std::string> getPrefixOptions(const std::string& prefix) const;

    // -- String access -------------------------------------------------------
    /// Required: throws ConfigError when the option is absent.
    std::string get(std::string_view option, bool noteValid = true) const;
    /**
     * Defaulted: `fallback` disengaged models upstream default=None
     * (returns nullopt, not recorded); engaged returns the fallback
     * (recorded, since it is not None).
     */
    std::optional<std::string> getOr(std::string_view option,
                                     std::optional<std::string> fallback,
                                     bool noteValid = true) const;

    // -- Integer access --------------------------------------------------------
    int64_t getInt(std::string_view option,
                   std::optional<int64_t> minval = std::nullopt,
                   std::optional<int64_t> maxval = std::nullopt,
                   bool noteValid = true) const;
    std::optional<int64_t> getIntOr(
        std::string_view option, std::optional<int64_t> fallback,
        std::optional<int64_t> minval = std::nullopt,
        std::optional<int64_t> maxval = std::nullopt,
        bool noteValid = true) const;

    // -- Float access ----------------------------------------------------------
    double getFloat(std::string_view option,
                    std::optional<double> minval = std::nullopt,
                    std::optional<double> maxval = std::nullopt,
                    std::optional<double> above = std::nullopt,
                    std::optional<double> below = std::nullopt,
                    bool noteValid = true) const;
    std::optional<double> getFloatOr(
        std::string_view option, std::optional<double> fallback,
        std::optional<double> minval = std::nullopt,
        std::optional<double> maxval = std::nullopt,
        std::optional<double> above = std::nullopt,
        std::optional<double> below = std::nullopt,
        bool noteValid = true) const;

    // -- Boolean access ----------------------------------------------------------
    bool getBool(std::string_view option, bool noteValid = true) const;
    std::optional<bool> getBoolOr(std::string_view option,
                                  std::optional<bool> fallback,
                                  bool noteValid = true) const;

    // -- Choice access -------------------------------------------------------------
    /**
     * Upstream getchoice with string/integral keys. `choices` maps the
     * parsed key to the returned value. The parsed key (not the mapped
     * value) is what gets recorded in access tracking.
     */
    template<typename K, typename V>
    V getChoice(std::string_view option,
                const std::vector<std::pair<K, V>>& choices,
                bool noteValid = true) const
    {
        return choiceLookup<K, V>(option, choices, std::nullopt, noteValid,
                                  true);
    }
    template<typename K, typename V>
    std::optional<V> getChoiceOr(
        std::string_view option, const std::vector<std::pair<K, V>>& choices,
        std::optional<K> fallbackKey, bool noteValid = true) const
    {
        return choiceLookup<K, V>(option, choices, fallbackKey, noteValid,
                                  false);
    }

    // -- List access -----------------------------------------------------------------
    std::vector<std::string> getList(
        std::string_view option, std::string_view sep = ",",
        std::optional<size_t> count = std::nullopt,
        bool noteValid = true) const;
    std::optional<std::vector<std::string>> getListOr(
        std::string_view option,
        std::optional<std::vector<std::string>> fallback,
        std::string_view sep = ",", std::optional<size_t> count = std::nullopt,
        bool noteValid = true) const;

    /**
     * Upstream getlists with nested separators: seps[0] is the outermost
     * (last-applied) split, seps.back() splits first. Returns a list of
     * lists; `count` constrains each innermost list's element count.
     * Empty list elements are dropped at non-innermost levels; an empty
     * option value yields an empty outer list.
     */
    std::vector<std::vector<std::string>> getLists(
        std::string_view option, const std::vector<std::string>& seps,
        std::optional<size_t> count = std::nullopt,
        bool noteValid = true) const;

    std::vector<int64_t> getIntList(
        std::string_view option, std::string_view sep = ",",
        std::optional<size_t> count = std::nullopt,
        bool noteValid = true) const;
    std::optional<std::vector<int64_t>> getIntListOr(
        std::string_view option,
        std::optional<std::vector<int64_t>> fallback,
        std::string_view sep = ",", std::optional<size_t> count = std::nullopt,
        bool noteValid = true) const;

    std::vector<double> getFloatList(
        std::string_view option, std::string_view sep = ",",
        std::optional<size_t> count = std::nullopt,
        bool noteValid = true) const;
    std::optional<std::vector<double>> getFloatListOr(
        std::string_view option,
        std::optional<std::vector<double>> fallback,
        std::string_view sep = ",", std::optional<size_t> count = std::nullopt,
        bool noteValid = true) const;

    /**
     * Upstream deprecate(): when the option exists, forward to the
     * configfile object's deprecate().
     */
    void deprecate(std::string_view option,
                   const std::optional<std::string>& value = std::nullopt) const;

private:
    void record(const std::string& option, StatusValue&& value) const;
    [[noreturn]] void throwMissing(const std::string& option) const;
    [[noreturn]] void throwParse(const std::string& option) const;
    void checkIntRange(const std::string& option, int64_t v,
                       std::optional<int64_t> minval,
                       std::optional<int64_t> maxval) const;
    void checkFloatRange(const std::string& option, double v,
                         std::optional<double> minval,
                         std::optional<double> maxval,
                         std::optional<double> above,
                         std::optional<double> below) const;

    // Raw string fetch with upstream error mapping (missing -> missing
    // error, unreadable -> parse error). Caller handles presence checks.
    std::string rawGet(const std::string& option) const;

    template<typename K, typename V>
    V choiceLookup(std::string_view option,
                   const std::vector<std::pair<K, V>>& choices,
                   std::optional<K> fallbackKey, bool noteValid,
                   bool required) const
    {
        const std::string optName{option};
        K key{};
        if (!fileconfig_->hasOption(section_, optName))
        {
            if (required)
                throwMissing(optName);
            if (!fallbackKey.has_value())
            {
                // Upstream: default=None -> c=None -> invalid choice error.
                throw ConfigError("Choice 'None' for option '" + optName +
                                  "' in section '" + section_ +
                                  "' is not a valid choice");
            }
            key = *fallbackKey;
            if (noteValid)
                record(optName, choiceKeyStatus(key));
        }
        else
        {
            key = parseChoiceKey<K>(optName);
            if (noteValid)
                record(optName, choiceKeyStatus(key));
        }
        for (const auto& [k, v] : choices)
            if (k == key)
                return v;
        throw ConfigError("Choice '" + choiceKeyString(key) + "' for option '" +
                          optName + "' in section '" + section_ +
                          "' is not a valid choice");
    }

    template<typename K>
    K parseChoiceKey(const std::string& optName) const
    {
        try
        {
            if constexpr (std::is_same_v<K, std::string>)
                return fileconfig_->get(section_, optName);
            else
                return static_cast<K>(fileconfig_->getInt(section_, optName));
        }
        catch (const ConfigError& e)
        {
            // Distinguish missing section/option (shouldn't happen after
            // hasOption) from unparsable values.
            throw ConfigError(std::string("Unable to parse option '") + optName +
                              "' in section '" + section_ + "'");
        }
    }

    template<typename K>
    StatusValue choiceKeyStatus(const K& key) const
    {
        if constexpr (std::is_same_v<K, std::string>)
            return statusString(key);
        else
            return statusInt(static_cast<int64_t>(key));
    }

    template<typename K>
    static std::string choiceKeyString(const K& key)
    {
        if constexpr (std::is_same_v<K, std::string>)
            return key;
        else
            return std::to_string(key);
    }

    Printer* printer_ = nullptr;
    ConfigFile* fileconfig_ = nullptr;
    ConfigAccessTrackingPtr tracking_;
    PrinterConfig* printerConfig_ = nullptr;
    std::string section_;
};

} // namespace tether::klipper::host
