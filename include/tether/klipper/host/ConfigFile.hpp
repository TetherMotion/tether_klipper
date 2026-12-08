#pragma once

/**
 * @file ConfigFile.hpp
 * @brief Klipper host2 configuration file parsing (port of configfile.py).
 *
 * ConfigFile is a faithful port of Python's
 * `RawConfigParser(strict=False, inline_comment_prefixes=(';', '#'))`
 * including continuation lines, inline comments, DEFAULT sections,
 * duplicate-section merge / duplicate-option last-wins semantics, and the
 * exact `write()` output format used for autosave round-trips.
 *
 * ConfigFileReader implements `[include ...]` handling, ConfigAutoSave
 * implements the SAVE_CONFIG block, ConfigValidator implements the
 * unused-option check, and PrinterConfig ties them together the way
 * upstream `PrinterConfig` does.
 */

#include "Errors.hpp"
#include "PrinterObject.hpp"
#include "StatusTypes.hpp"

#include <cstdint>
#include <deque>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace tether::klipper::host {

class ConfigWrapper;
class Printer;

/// Shared access-tracking map: (lowercase section, lowercase option) ->
/// typed value. Defined here so ConfigValidator can use it without pulling
/// in ConfigWrapper.hpp.
using ConfigAccessTracking =
    std::map<std::pair<std::string, std::string>, StatusValue>;
using ConfigAccessTrackingPtr = std::shared_ptr<ConfigAccessTracking>;

/**
 * @brief Ordered, case-preserving section/option store with Python
 * configparser read/write semantics.
 *
 * Section names are case-sensitive and stored verbatim (including any
 * whitespace inside the brackets, matching upstream).  Option names are
 * lowercased via optionxform().  The DEFAULT section supplies fallback
 * options for every section, exactly like configparser.
 */
class ConfigFile {
public:
    ConfigFile() = default;

    // -- Write-side API (configparser.set/add_section/remove_section) -----

    /// Create a section; throws ConfigError on duplicate or DEFAULT name.
    void addSection(const std::string& name);
    /// Remove a section; returns false when absent. DEFAULT is untouched.
    bool removeSection(const std::string& name);
    /**
     * Set an option (name lowercased). Section "" or "DEFAULT" writes to
     * the defaults store. Throws ConfigError when the section is missing.
     */
    void set(const std::string& section, const std::string& option,
             const std::string& value);

    // -- Read-side API ------------------------------------------------------

    /// True when the named section exists (DEFAULT is not acknowledged).
    bool hasSection(const std::string& name) const;
    /// Section names in insertion order, excluding DEFAULT.
    std::vector<std::string> sections() const;
    /**
     * True when the option exists in the section or in DEFAULT.
     * Missing section -> false (matches configparser.has_option).
     */
    bool hasOption(const std::string& section, const std::string& option) const;
    /// Option names for a section (insertion order) plus DEFAULT-only
    /// options appended, matching configparser.options(). Throws
    /// ConfigError when the section does not exist.
    std::vector<std::string> options(const std::string& section) const;
    /// Raw string value; throws ConfigError on missing section/option.
    const std::string& get(const std::string& section,
                           const std::string& option) const;
    int64_t getInt(const std::string& section, const std::string& option) const;
    double getFloat(const std::string& section, const std::string& option) const;
    bool getBoolean(const std::string& section, const std::string& option) const;

    /// Strict Python-style scalar parsing (throws std::invalid_argument /
    /// std::out_of_range). Shared by typed getters and ConfigWrapper lists.
    static int64_t parseInt(const std::string& s);
    static double parseFloat(const std::string& s);
    static bool parseBoolean(const std::string& s);

    // -- Parse-side API -----------------------------------------------------

    /**
     * Parse one chunk of config text (one upstream read_file call).
     * Each call has independent continuation/section state, matching
     * upstream append_fileconfig(). Throws ConfigError on missing section
     * headers or collected option-line parse errors.
     */
    void appendData(const std::string& data, const std::string& sourceName);

    /// configparser.write() output ("key = value", tab-joined multiline,
    /// blank line after each section, DEFAULT first).
    std::string writeToString() const;

private:
    struct OptionEntry {
        std::string value;
        bool fromParse = false;
    };
    struct Section {
        std::string name;
        std::vector<std::pair<std::string, OptionEntry>> order;
        std::unordered_map<std::string, size_t> index;
    };

    Section* findSection(const std::string& name);
    const Section* findSection(const std::string& name) const;
    Section& defaults() { return defaults_; }
    const Section& defaults() const { return defaults_; }
    static std::string optionXform(std::string_view option);
    static std::string stripCommentPrefixes(const std::string& line);

    std::vector<Section> sections_;
    std::unordered_map<std::string, size_t> sectionIndex_;
    Section defaults_{"DEFAULT", {}, {}};
};

/**
 * @brief ConfigFileReader port: file loading, `[include ...]` resolution,
 * and buffered linear parsing.
 */
class ConfigFileReader {
public:
    /** Read a config file, normalize CRLF->LF. Throws ConfigError. */
    static std::string readConfigFile(const std::string& filename);

    /// Parse data with NO include processing (upstream build_fileconfig).
    static ConfigFile buildFileconfig(const std::string& data,
                                      const std::string& filename);

    /// Parse data with recursive `[include ...]` handling.
    static ConfigFile buildFileconfigWithIncludes(const std::string& data,
                                                  const std::string& filename);

    /// configparser.write().strip() equivalent.
    static std::string buildConfigString(const ConfigFile& fileconfig);

private:
    static std::vector<std::string> resolveInclude(
        const std::string& sourceFilename, const std::string& includeSpec,
        ConfigFile& fileconfig, std::unordered_set<std::string>& visited);
    static void parseConfig(const std::string& data, const std::string& filename,
                            ConfigFile& fileconfig,
                            std::unordered_set<std::string>& visited);
};

/** Exact upstream AUTOSAVE_HEADER block marker. */
inline constexpr const char* kAutosaveHeader =
    "\n#*# <---------------------- SAVE_CONFIG ---------------------->\n"
    "#*# DO NOT EDIT THIS BLOCK OR BELOW. The contents are auto-generated.\n"
    "#*#\n";

/**
 * @brief ConfigAutoSave port: SAVE_CONFIG block extraction, duplicate
 * stripping, pending-change tracking, and the atomic save rewrite.
 */
class ConfigAutoSave {
public:
    explicit ConfigAutoSave(Printer* printer = nullptr);

    /**
     * Upstream load_main_config: read file, split autosave block, build
     * regular config (with includes), strip autosave duplicates against it,
     * build autosave config (no includes), append autosave text into the
     * regular parser, return {regular, autosave}.
     */
    std::pair<ConfigFile, ConfigFile>
    loadMainConfig(const std::string& configFile);

    /// Autosave pending status for get_status() reporting.
    StatusMap getStatus() const;

    /// The autosave-side parser (read-only access for validation).
    const ConfigFile& autosaveFileconfig() const { return autosaveFileconfig_; }
    ConfigFile& autosaveFileconfig() { return autosaveFileconfig_; }

    void set(const std::string& section, const std::string& option,
             const std::string& value);
    void removeSection(const std::string& section);

    /** Pending per-section option map; nullopt entry = section removal. */
    const std::map<std::string, std::optional<StatusMap>>& pendingItems() const {
        return pendingItems_;
    }
    bool savePending() const { return savePending_; }

    /**
     * Upstream cmd_SAVE_CONFIG file manipulation: validate the existing
     * file, strip duplicates, write temp, rename backup, rename into place.
     * `requestRestart` is invoked after a successful swap (upstream calls
     * gcode.request_restart). Returns true on success; on failure returns
     * false and fills `error`.
     */
    bool saveConfig(const std::string& configFile,
                    const std::function<void()>& requestRestart,
                    std::string& error);

    /// Upstream _disallow_include_conflicts check.
    void disallowIncludeConflicts(const ConfigFile& regularFileconfig);

private:
    /// Returns {regularData, autosaveData}; both "" autosave = none/corrupt.
    static std::pair<std::string, std::string>
    findAutosaveData(const std::string& data);
    /// Comment out autosave lines duplicating options in `fileconfig`.
    static std::string stripDuplicates(const std::string& data,
                                       const ConfigFile& fileconfig);

    Printer* printer_ = nullptr;
    ConfigFile autosaveFileconfig_;
    bool autosaveLoaded_ = false;
    std::map<std::string, std::optional<StatusMap>> pendingItems_;
    bool savePending_ = false;
};

/**
 * @brief ConfigValidate port: access tracking and unused-option checking.
 */
class ConfigValidator {
public:
    explicit ConfigValidator(Printer* printer = nullptr);

    /**
     * Record autosave options as always-valid and reset tracking.
     * Returns the shared access-tracking map (upstream returns the dict
     * that ConfigWrapper writes into).
     */
    std::shared_ptr<std::map<std::pair<std::string, std::string>, StatusValue>>
    startAccessTracking(const ConfigFile& autosaveFileconfig);

    /** The live tracking map (valid after startAccessTracking). */
    std::shared_ptr<std::map<std::pair<std::string, std::string>, StatusValue>>
    accessTracking() const { return accessTracking_; }

    /**
     * Upstream check_unused: every section must be a loaded printer object
     * or an accessed section; every option must be tracked or autosave.
     * Throws ConfigError on the first violation (upstream raises on first).
     */
    void checkUnused(const ConfigFile& fileconfig,
                     const std::vector<std::pair<std::string, std::string>>&
                         validObjectNames);

    /// Build {'settings': {...}} status from tracked accesses.
    StatusMap getStatus() const;

    /// Access tracking for configfile.settings (section->option->value).
    const StatusMap& statusSettings() const { return statusSettings_; }

private:
    void buildStatusSettings();

    Printer* printer_ = nullptr;
    std::shared_ptr<std::map<std::pair<std::string, std::string>, StatusValue>>
        accessTracking_;
    std::map<std::pair<std::string, std::string>, char> autosaveOptions_;
    StatusMap statusSettings_;
};

/**
 * @brief PrinterConfig port: owns autosave + validation + deprecation
 * warnings, and builds the raw-config status view.
 */
class PrinterConfig : public PrinterObject {
public:
    explicit PrinterConfig(Printer* printer = nullptr)
        : PrinterObject(printer), autosave_(printer), validator_(printer)
    {
    }

    /// The 'configfile' printer object provides get_status().
    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override
    {
        (void)eventtime;
        return getStatus();
    }

    /// Upstream read_config(): parse a file WITHOUT autosave/includes.
    ConfigWrapper readConfig(const std::string& filename);

    /// Upstream read_main_config(): full autosave+include load.
    ConfigWrapper readMainConfig(const std::string& filename);

    /// Dump the parsed config for rollover logging (upstream log_config).
    std::string configDump(const ConfigFile& fileconfig) const;

    void checkUnusedOptions(const ConfigFile& fileconfig,
                            const std::vector<std::pair<std::string, std::string>>&
                                validObjectNames);

    // -- Deprecation warnings ----------------------------------------------
    void runtimeWarning(const std::string& msg);
    void deprecate(const std::string& section, const std::string& option,
                   const std::optional<std::string>& value = std::nullopt,
                   const std::optional<std::string>& msg = std::nullopt);
    void deprecateGcode(const std::string& cmd,
                        const std::optional<std::string>& param = std::nullopt,
                        const std::optional<std::string>& value = std::nullopt,
                        const std::optional<std::string>& msg = std::nullopt);
    void deprecateMcuCode(const std::string& mcuName, const std::string& feature,
                          const std::string& mcuVersion,
                          const std::optional<std::string>& msg = std::nullopt);

    /// configfile get_status(): config/warnings/save_config_pending/
    /// save_config_pending_items/settings.
    StatusMap getStatus() const;

    /// The access-tracking map shared with ConfigWrappers.
    std::shared_ptr<std::map<std::pair<std::string, std::string>, StatusValue>>
    accessTracking() const { return validator_.accessTracking(); }

    ConfigAutoSave& autosave() { return autosave_; }
    ConfigValidator& validator() { return validator_; }

    /// Upstream configfile.set() — writes through to the autosave pending
    /// items (consumed by SAVE_CONFIG).
    void set(const std::string& section, const std::string& option,
             const std::string& value)
    {
        autosave_.set(section, option, value);
    }

private:
    bool addDeprecated(StatusMap data);

    ConfigAutoSave autosave_;
    ConfigValidator validator_;
    // Owning storage for ConfigFiles referenced by live ConfigWrappers.
    // deque keeps element addresses stable across push_back.
    std::deque<ConfigFile> configStore_;
    ConfigFile mainConfig_;
    ConfigFile mainAutosave_;
    bool mainConfigLoaded_ = false;
    std::vector<StatusMap> deprecated_;
    std::map<std::string, StatusValue> statusRawConfig_;
    StatusMap statusWarnings_;
};

} // namespace tether::klipper::host
