/**
 * @file DataDictionary.hpp
 * @brief Klipper data dictionary: command/response/enum/constant registry.
 *
 * @details
 * The data dictionary maps human-readable command and response format strings
 * to integer message IDs (msgids), and holds enumerations (pin/spi_bus/etc.)
 * and constants (CLOCK_FREQ, SERIAL_BAUD, etc.). Both ends of a connection
 * must agree on the dictionary; the host downloads it from the device via the
 * `identify` handshake, while the device builds it from code-as-config
 * declarations (see config/KlipperConfig.hpp).
 *
 * Message IDs are only unique per direction: real firmware dictionaries may
 * assign the same numeric msgid to a command (host->MCU) and a response
 * (MCU->host), since direction disambiguates them on the wire. The message
 * table is therefore keyed by (direction, msgid); lookups must specify the
 * direction. Locally built dictionaries still assign globally unique ids via
 * nextMsgid_.
 *
 *
 * The dictionary can be serialised to/from JSON (the on-wire format is a
 * zlib-compressed JSON string served in chunks by the `identify` command). For
 * tether_klipper the JSON is produced from code-as-config; compression is
 * optional and minimal so no external zlib dependency is required for the
 * common in-process/loopback case. A real-zlib codec is provided when
 * TETHER_KLIPPER_HAS_ZLIB is defined (enabled for interop with real Klipper
 * hosts).
 */

#pragma once

#include "tether/klipper/protocol/Constants.hpp"
#include "tether/klipper/protocol/ParameterFormat.hpp"

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>
#include <unordered_map>
#include <map>
#include <optional>
#include <variant>

namespace tether::klipper::protocol {

/**
 * @brief An enumeration entry: either a simple value or a range [start, count].
 */
struct EnumEntry {
    std::string key;
    /**For a simple enum: just `start`. For a range enum: [start, count]. */
    uint32_t start = 0;
    uint32_t count = 1; /**< 1 = simple enum, >1 = range enum */
};

/**
 * @brief A named enumeration (e.g. "pin", "spi_bus").
 */
struct Enumeration {
    std::string name;
    std::vector<EnumEntry> entries;
};

/**
 * @brief A constant value (integer or string).
 */
using ConstantValue = std::variant<int64_t, std::string>;

/**
 * @brief Direction of a message in the dictionary.
 */
enum class MessageDirection : uint8_t {
    Command, /**< host -> MCU */
    Response, /**< MCU -> host */
    Output, /**< free-form debug (MCU -> host) */
};

/**
 * @brief Message-table key: msgids are unique per direction only.
 */
struct MessageKey {
    MessageDirection direction = MessageDirection::Command;
    uint16_t msgid = 0;
    bool operator<(const MessageKey& o) const
    {
        return direction < o.direction ||
               (direction == o.direction && msgid < o.msgid);
    }
};

/**
 * @brief A registered message (command/response/output).
 */
struct MessageEntry {
    uint16_t msgid = 0; /**< Wire msgid */
    MessageDirection direction;
    FormatSpec format; /**< Parsed format string */
};

/**
 * @brief The data dictionary: maps format strings to msgids and holds
 *        enumerations and constants.
 *
 * Built on the device side from code-as-config declarations; downloaded and
 * parsed on the host side from the JSON served by the `identify` handshake.
 */
class DataDictionary {
public:
    /**@return The dictionary version string (e.g. "tether_klipper-1.0.0"). */
    const std::string& version() const { return version_; }
    void setVersion(std::string v) { version_ = std::move(v); }

    /**@return The application name ("tether_klipper"). */
    const std::string& app() const { return app_; }
    void setApp(std::string a) { app_ = std::move(a); }

    /**@return Build/toolchain version string. */
    const std::string& buildVersions() const { return buildVersions_; }
    void setBuildVersions(std::string v) { buildVersions_ = std::move(v); }

    /**
     * @brief Minimal build configuration reported by the device.
     *
     * Upstream msgproto stores the identify JSON "kconfig" value verbatim
     * (a defconfig string on real firmware; absent -> std::nullopt).
     */
    const std::optional<std::string>& kconfig() const { return kconfig_; }
    void setKconfig(std::optional<std::string> k) { kconfig_ = std::move(k); }

    // --- Message registration (device side, code-as-config) ----------------

    /**
     * @brief Register a command format string and assign it the next msgid.
     * @param formatStr  Klipper command format (e.g. "queue_step ...").
     * @return The assigned msgid, or 0 if the format is invalid / already present.
     */
    uint16_t addCommand(std::string_view formatStr);

    /**
     * @brief Register a response format string and assign it the next msgid.
     * @param formatStr Klipper response format
     * @return Assigned msgid, or 0 if invalid/already present
     */
    uint16_t addResponse(std::string_view formatStr);

    /**
     * @brief Register an output format string and assign it the next msgid.
     * @param formatStr Klipper output format
     * @return Assigned msgid, or 0 if invalid/already present
     */
    uint16_t addOutput(std::string_view formatStr);

    // --- Lookups ------------------------------------------------------------

    /**
     * @param msgid     Wire msgid.
     * @param direction Direction namespace the msgid belongs to (msgids are
     *                  only unique per direction).
     * @return The message entry for a (direction, msgid) pair, or nullptr.
     */
    const MessageEntry* lookupMsgid(uint16_t msgid,
                                    MessageDirection direction) const;

    /**
     * @param formatStr Command format string
     * @return The msgid for a command format string, or std::nullopt.
     */
    std::optional<uint16_t> lookupCommand(std::string_view formatStr) const;

    /**
     * @param formatStr Response format string
     * @return The msgid for a response format string, or std::nullopt.
     */
    std::optional<uint16_t> lookupResponse(std::string_view formatStr) const;

    /**
     * @param formatStr Output format string
     * @return The msgid for an output format string, or std::nullopt.
     */
    std::optional<uint16_t> lookupOutput(std::string_view formatStr) const;

    /**@return All registered messages (ordered by direction, then msgid). */
    const std::map<MessageKey, MessageEntry>& messages() const
    {
        return messages_;
    }

    // --- Enumerations -------------------------------------------------------

    /**
     * @brief Add a simple enumeration entry (key -> value).
     * @param enumName Enumeration the value belongs to
     * @param key Enumeration key name
     * @param value Integer value for `key`
     */
    void addEnumValue(std::string_view enumName, std::string_view key, uint32_t value);

    /**
     * @brief Add a range enumeration entry (key -> [start, start+count-1]).
     * @param enumName Enumeration the range belongs to
     * @param key Base key name for the range
     * @param start First value of the range
     * @param count Number of values in the range
     */
    void addEnumRange(std::string_view enumName, std::string_view key,
                      uint32_t start, uint32_t count);

    /**
     * @param enumName Enumeration name to look up
     * @return The enumeration named @p enumName, or nullptr.
     */
    const Enumeration* lookupEnum(std::string_view enumName) const;

    /**
     * @brief Resolve a string value to its integer for an enumeration.
     *        Matches by exact key or by range expansion (e.g. "PA3" -> 3).
     * @param enumName Enumeration to resolve in
     * @param key Key string (exact or expanded)
     * @return Integer value, or std::nullopt when unresolvable
     */
    std::optional<uint32_t> resolveEnum(std::string_view enumName, std::string_view key) const;

    /**
     * @brief Reverse of resolveEnum: map an integer wire value back to
     *        its enumeration key (upstream msgproto Enumeration.parse).
     *        Range entries expand the trailing digits of the key.
     * @param enumName Enumeration to search
     * @param value Integer wire value
     * @return Key string, or std::nullopt when unresolvable
     */
    std::optional<std::string> reverseEnum(std::string_view enumName,
                                           uint32_t value) const;

    /**@return All enumerations. */
    const std::vector<Enumeration>& enumerations() const { return enumerations_; }

    // --- Constants ----------------------------------------------------------

    /**
     * @brief Add an integer constant.
     * @param name Constant name
     * @param value Constant value
     */
    void addConstant(std::string_view name, int64_t value);

    /**
     * @brief Add a string constant.
     * @param name Constant name
     * @param value Constant string value
     */
    void addConstantString(std::string_view name, std::string_view value);

    /**
     * @param name  Constant name.
     * @return The constant value, or std::nullopt.
     */
    std::optional<ConstantValue> lookupConstant(std::string_view name) const;

    /**@return All constants. */
    const std::map<std::string, ConstantValue>& constants() const { return constants_; }

    // --- Serialisation ------------------------------------------------------

    /**
     * @brief Serialise the dictionary to a JSON string (uncompressed).
     * @return JSON text.
 *
     * The format matches the protocol's data-dictionary JSON schema:
     *   { "app", "version", "build_versions", "license",
     *     "commands": {fmt -> msgid}, "responses": {fmt -> msgid},
     *     "output": {fmt -> msgid}, "config": {name -> value},
     *     "enumerations": {name -> {key -> value | [start,count]}} }
     */
    std::string toJson() const;

    /**
     * @brief Parse a JSON dictionary string into this object (replacing
     *        current contents).
     * @param json  Serialised dictionary.
     * @return true on success.
     */
    bool fromJson(std::string_view json);

    /**
     * @brief Compress the JSON to the wire format (zlib deflate when
     *        TETHER_KLIPPER_HAS_ZLIB is defined; otherwise stores the raw
     *        JSON bytes prefixed with a 1-byte marker).
     * @return Compressed bytes.
     */
    std::vector<uint8_t> toWire() const;

    /**
     * @brief Decompress the wire-format bytes back to JSON.
     * @param wire  Bytes produced by toWire().
     * @return JSON string, or empty on error.
     */
    static std::string fromWire(std::span<const uint8_t> wire);

    /**@return The next msgid that would be assigned (for testing/inspection). */
    uint16_t nextMsgid() const { return nextMsgid_; }

private:
    uint16_t addMessage(std::string_view formatStr, MessageDirection dir);

    std::string app_{"tether_klipper"};
    std::string version_{"1.0.0"};
    std::string buildVersions_{"tether_klipper"};
    std::string license_{"MIT"};
    std::optional<std::string> kconfig_;

    uint16_t nextMsgid_ = kFirstDynamicMsgId;
    std::map<MessageKey, MessageEntry> messages_;              // (dir,msgid) -> entry
    std::unordered_map<std::string, uint16_t> commandIndex_;   // fmt -> msgid
    std::unordered_map<std::string, uint16_t> responseIndex_;  // fmt -> msgid
    std::unordered_map<std::string, uint16_t> outputIndex_;    // fmt -> msgid

    std::vector<Enumeration> enumerations_;
    std::unordered_map<std::string, size_t> enumIndex_;         // name -> index

    std::map<std::string, ConstantValue> constants_;
};

} // namespace tether::klipper::protocol
