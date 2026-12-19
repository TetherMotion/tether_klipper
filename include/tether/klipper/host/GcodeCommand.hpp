#pragma once

/**
 * @file GcodeCommand.hpp
 * @brief Master G-code command representation and upstream lexical parsing
 * (KLIPPY-009), mirroring klippy/gcode.py GCodeCommand + _process_commands.
 */

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "tether/klipper/host/Errors.hpp"

namespace tether::klipper::host {

/// Output sink bound into every GcodeCommand (upstream gcode.respond_*).
class IGcodeResponder {
public:
    virtual ~IGcodeResponder() = default;
    /// Upstream respond_raw: raw line without trailing newline.
    virtual void respondRaw(const std::string& msg) = 0;
    /// Upstream respond_info: "// "-prefixed, multi-line aware.
    virtual void respondInfo(const std::string& msg, bool log = true) = 0;
};

/**
 * @brief Ordered parameter map. Upstream params is a dict built from
 * alternating split fragments; duplicate keys keep first position with the
 * last value (dict-comprehension semantics).
 */
class ParamMap {
public:
    void set(std::string key, std::string value);
    void clear();
    const std::string* find(const std::string& key) const;
    bool empty() const { return entries_.empty(); }
    const std::vector<std::pair<std::string, std::string>>& entries() const
    {
        return entries_;
    }
    void merge(const ParamMap& other);

private:
    std::vector<std::pair<std::string, std::string>> entries_;
};

/**
 * @brief One parsed input line (upstream _process_commands loop body).
 */
struct ParsedGcodeLine {
    std::string command;    ///< Uppercase command (may contain spaces).
    ParamMap params;        ///< Traditional params, keys/values uppercased.
    std::string commandLine;///< origline: trimmed input incl. comments/case.
};

/**
 * @brief Split an UPPERCASED line with the upstream args_r regex
 * '([A-Z_]+|[A-Z*])' — returns the same alternating
 * [text, token, text, token, ...] vector Python re.split produces.
 */
std::vector<std::string> splitCommandParts(std::string_view upperLine);

/**
 * @brief Full upstream lexical parse of one input line.
 * `input` is the raw line (may contain lowercase, comments, whitespace).
 */
ParsedGcodeLine parseGcodeLine(std::string_view input);

/// Upstream GCodeCommand: command string + parameters + ack handling.
class GcodeCommand {
public:
    GcodeCommand(std::string command, std::string commandLine,
                 ParamMap params, bool needAck, IGcodeResponder* responder);

    const std::string& command() const { return command_; }
    void setCommand(std::string cmd) { command_ = std::move(cmd); }
    const std::string& commandLine() const { return commandLine_; }
    const ParamMap& params() const { return params_; }
    /// Mutable params — used by extended-param extraction.
    ParamMap& params() { return params_; }

    /**
     * @brief Upstream get_raw_command_parameters: preserves original case
     * and spacing; skips a leading line number and ignores a trailing
     * '*digits' checksum suffix (not validated).
     */
    std::string rawParams() const;

    /// Upstream ack: emits exactly one "ok[ msg]" while need_ack is set.
    bool ack(std::optional<std::string> msg = std::nullopt);

    // -- Typed parameter getters (upstream gcmd.get/get_int/get_float) ----

    /// Required string parameter; throws CommandError when missing.
    std::string get(const std::string& name) const;
    /// Optional string parameter with default.
    std::string get(const std::string& name, const std::string& def) const;

    int64_t getInt(const std::string& name) const;
    int64_t getInt(const std::string& name, int64_t def,
                   std::optional<int64_t> minval = std::nullopt,
                   std::optional<int64_t> maxval = std::nullopt) const;

    double getFloat(const std::string& name) const;
    double getFloat(const std::string& name, double def,
                    std::optional<double> minval = std::nullopt,
                    std::optional<double> maxval = std::nullopt,
                    std::optional<double> above = std::nullopt,
                    std::optional<double> below = std::nullopt) const;

    IGcodeResponder* responder() const { return responder_; }

private:
    std::string command_;
    std::string commandLine_;
    ParamMap params_;
    bool needAck_ = false;
    IGcodeResponder* responder_ = nullptr;
};

} // namespace tether::klipper::host
