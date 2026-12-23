/**
 * @file CommandTable.hpp
 * @brief Dispatch table mapping msgids to typed command/response handlers.
 *
 * @details
 * The CommandTable binds a DataDictionary to runtime handlers. On the device
 * side, each command msgid is associated with a handler callable that receives
 * the decoded parameter values. On the host side, each response msgid is
 * associated with a handler that receives decoded response values.
 *
 * Encoding/decoding of message content (msgid + parameters) to/from a content
 * byte buffer is also provided here, using the DataDictionary's format specs
 * and the VLQ/ParameterFormat primitives.
 */

#pragma once

#include "tether/klipper/protocol/DataDictionary.hpp"
#include "tether/klipper/protocol/Vlq.hpp"
#include "tether/klipper/protocol/ParameterFormat.hpp"

#include <cstdint>
#include <functional>
#include <vector>
#include <string>
#include <unordered_map>
#include <span>
#include <optional>
#include <initializer_list>
#include <algorithm>
#include <limits>

namespace tether::klipper::protocol {

/**
 * @brief Clamp an integer to the target type's range before casting.
 * @details Prevents silent truncation when narrowing int32_t to smaller
 *          types (uint8_t, int16_t, uint16_t, etc.). Out-of-range values
 *          are clamped to the nearest representable value.
 *
 * @param value  Source value.
 * @return `value` clamped to Target's range.
 */
template <typename Target, typename Source>
constexpr Target clampCast(Source value) noexcept {
    if constexpr (std::numeric_limits<Target>::is_signed) {
        return static_cast<Target>(std::clamp<Source>(
            value,
            static_cast<Source>(std::numeric_limits<Target>::min()),
            static_cast<Source>(std::numeric_limits<Target>::max())));
    } else {
        if (value < static_cast<Source>(0)) return static_cast<Target>(0);
        return static_cast<Target>(std::clamp<Source>(
            value,
            static_cast<Source>(0),
            static_cast<Source>(std::numeric_limits<Target>::max())));
    }
}

/**@brief A decoded parameter value (integer or string/buffer bytes). */
struct ParamValue {
    int32_t integer = 0; /**< Valid for integer types */
    std::vector<uint8_t> bytes; /**< Valid for string/buffer types */
    bool isInteger = true;
};

/**@brief A decoded message: msgid + ordered parameter values. */
struct DecodedMessage {
    uint16_t msgid = 0;
    std::vector<ParamValue> params;
};

/**@brief Command handler signature (device side). Receives decoded params. */
using CommandHandler = std::function<void(const std::vector<ParamValue>&)>;

/**@brief Response handler signature (host side). Receives decoded params. */
using ResponseHandler = std::function<void(const std::vector<ParamValue>&)>;

/**
 * @brief Encode a message (msgid + parameters) into a content byte buffer.
 *
 * @param dict      Data dictionary (for parameter types).
 * @param msgid     Message id (in the `direction` namespace).
 * @param params    Parameter values (must match the format spec arity).
 * @param out       Output content buffer (appended to).
 * @param direction Direction namespace of the msgid (default Command).
 * @return true on success.
 */
bool encodeMessage(const DataDictionary& dict, uint16_t msgid,
                   std::span<const ParamValue> params, std::vector<uint8_t>& out,
                   MessageDirection direction = MessageDirection::Command);

/**
 * @brief Decode a content buffer into one or more messages.
 *
 * Reads msgid + parameters repeatedly until the content is exhausted.
 * Msgids are only unique per direction, so `directions` selects which
 * dictionary namespaces to search (first match wins, in the given order).
 * An empty list searches Command, Response, then Output.
 *
 * @param dict       Data dictionary.
 * @param content    Content bytes.
 * @param directions Direction namespaces to accept (empty = all).
 * @return Decoded messages (may be more than one for host->MCU blocks).
 */
std::vector<DecodedMessage> decodeMessages(
    const DataDictionary& dict, std::span<const uint8_t> content,
    std::initializer_list<MessageDirection> directions = {});

/**
 * @brief Dispatch table binding msgids to handlers.
 *
 * The device side registers CommandHandlers; the host side registers
 * ResponseHandlers. Dispatch is keyed by msgid.
 */
class CommandTable {
public:
    explicit CommandTable(const DataDictionary& dict) : dict_(dict) {}

    /**
     * @brief Register a command handler (device side).
     * @param msgid    Message id from the data dictionary.
     * @param handler  Invoked on dispatchCommand().
     */
    void registerCommand(uint16_t msgid, CommandHandler handler);

    /**
     * @brief Register a response handler (host side).
     * @param msgid    Message id from the data dictionary.
     * @param handler  Invoked on dispatchResponse().
     */
    void registerResponse(uint16_t msgid, ResponseHandler handler);

    /**
     * @brief Dispatch a decoded command (device side). No-op if unregistered.
     * @param msg  Decoded incoming command.
     */
    void dispatchCommand(const DecodedMessage& msg) const;

    /**
     * @brief Dispatch a decoded response (host side). No-op if unregistered.
     * @param msg  Decoded incoming response.
     */
    void dispatchResponse(const DecodedMessage& msg) const;

    /**@return The bound data dictionary. */
    const DataDictionary& dictionary() const { return dict_; }

    /**@brief Clear all handlers. */
    void clear() { commandHandlers_.clear(); responseHandlers_.clear(); }

private:
    const DataDictionary& dict_;
    std::unordered_map<uint16_t, CommandHandler> commandHandlers_;
    std::unordered_map<uint16_t, ResponseHandler> responseHandlers_;
};

} // namespace tether::klipper::protocol
