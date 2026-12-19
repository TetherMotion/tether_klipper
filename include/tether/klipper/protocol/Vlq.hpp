/**
 * @file Vlq.hpp
 * @brief Variable-length integer encoding for the Klipper protocol.
 *
 * @details
 * Two distinct VLQ encodings are used:
 *
 * 1. **Msgid encoding** — the same VLQ as integer parameters (upstream
 *    `PT_int32` in klippy/msgproto.py, applied to the msgid before the
 *    parameter list). Values < 96 fit in one byte; 96..12287 take two;
 *    larger values take three or more. This MUST match the firmware's
 *    msgid parser — a simplified unsigned VLQ diverges for msgids >= 96.
 *
 * 2. **Parameter encoding** — a *signed* VLQ, 1–5 bytes, with sign extension.
 *    Small integers near zero use fewer bytes; positive integers generally
 *    encode more compactly than negative ones.
 *
 *    First byte layout:
 *      bit 7: continuation (1 = more bytes follow)
 *      bits 6,5: sign extension bits
 *      bits 4..0: payload (low 5 bits of first chunk)
 *    Subsequent bytes:
 *      bit 7: continuation
 *      bits 6..0: payload (7 bits)
 *
 *    If both sign bits are set (byte & 0x60 == 0x60) the value is negative and
 *    the upper bits are filled with 1s (OR with -0x20 / 0xFFFFFFE0).
 *
 * String/buffer parameters are NOT VLQ integers; they use a length-prefixed
 * encoding (VLQ length followed by raw bytes) — see ParameterFormat.hpp.
 */

#pragma once

#include <cstdint>
#include <cstddef>
#include <span>
#include <vector>
#include <optional>

namespace tether::klipper::protocol {

// ============================================================================
// Parameter VLQ (signed, 1–5 bytes, sign-extended)
// ============================================================================

/**
 * @brief Encode a signed 32-bit integer as a parameter VLQ.
 * @param value Value to encode (interpreted as int32_t; unsigned values up to
 *              4294967295 are supported via the 5-byte form).
 * @param out   Output buffer (at least 5 bytes).
 * @return Number of bytes written (1..5).
 */
inline size_t encodeParam(int32_t value, uint8_t* out) {
    uint32_t v = static_cast<uint32_t>(value);
    size_t n = 0;
    // Determine the minimum number of bytes from the documented ranges.
    // Boundaries (as signed comparisons on the original value):
    //   1 byte: -32 .. 95
    //   2 bytes: -4096 .. 12287
    //   3 bytes: -524288 .. 1572863
    //   4 bytes: -67108864 .. 201326591
    //   5 bytes: everything else (full int32 range)
    if (value < -32) {
        if (value < -4096) {
            if (value < -524288) {
                if (value < -67108864) n = 5; else n = 4;
            } else n = 3;
        } else n = 2;
    } else if (value > 95) {
        if (value > 12287) {
            if (value > 1572863) {
                if (value > 201326591) n = 5; else n = 4;
            } else n = 3;
        } else n = 2;
    } else {
        n = 1;
    }

    // Emit n-1 continuation bytes (each contributing 7 bits, MSB first),
    // then the final byte with the low 7 bits.
    for (size_t i = n - 1; i > 0; --i) {
        out[n - 1 - i] = static_cast<uint8_t>(((v >> (7 * i)) & 0x7F) | 0x80);
    }
    out[n - 1] = static_cast<uint8_t>(v & 0x7F);
    return n;
}

/**
 * @brief Decode a signed parameter VLQ.
 * @param p   Pointer to bytes (advanced past the decoded value).
 * @param end End of buffer.
 * @return Decoded int32_t, or std::nullopt on truncation.
 *
 * The decoded value is sign-extended to 32 bits. Callers that need an
 * unsigned interpretation should mask the result with 0xFFFFFFFF.
 */
inline std::optional<int32_t> decodeParam(const uint8_t*& p, const uint8_t* end) {
    if (p >= end) return std::nullopt;
    uint8_t b0 = *p++;
    uint32_t v = b0 & 0x7F;
    // Sign extension: if both bits 5 and 6 are set, fill upper bits with 1s.
    if ((b0 & 0x60) == 0x60) {
        v |= 0xFFFFFFE0; // -0x20
    }
    uint8_t b = b0;
    while (b & 0x80) {
        if (p >= end) return std::nullopt;
        b = *p++;
        v = (v << 7) | static_cast<uint32_t>(b & 0x7F);
    }
    return static_cast<int32_t>(v);
}

/**
 * @brief Decode a parameter and return it as an unsigned 32-bit value
 *        (masking to 32 bits, for %u/%hu/%c types).
 * @param p    Byte cursor (advanced past the param).
 * @param end  End of the input buffer.
 * @return decoded value, or std::nullopt on truncation.
 */
inline std::optional<uint32_t> decodeParamUnsigned(const uint8_t*& p, const uint8_t* end) {
    auto r = decodeParam(p, end);
    if (!r) return std::nullopt;
    return static_cast<uint32_t>(*r);
}

// ============================================================================
// Msgid VLQ (PT_int32 — identical byte format to the parameter VLQ)
// ============================================================================

/**
 * @brief Encode a msgid using the PT_int32 VLQ (upstream msgproto.py).
 *
 * Upstream encodes the msgid with the same PT_int32 encoder used for
 * integer parameters, so for non-negative msgids the bytes are identical
 * to encodeParam(). Values < 96 take 1 byte, 96..12287 take 2, etc.
 *
 * @param msgid Value to encode.
 * @param out   Output buffer (at least 5 bytes).
 * @return Number of bytes written (1..5).
 */
inline size_t encodeMsgId(uint16_t msgid, uint8_t* out) {
    // Firmware dictionaries assign negative msgids to asynchronous
    // messages (uptime=-2, clock=-1, shutdown=-4, stats=-3,
    // is_shutdown=-5, starting=-6, plus a block of negative command ids
    // such as config_reset=-12). DataDictionary stores them wrapped into
    // uint16_t (two's complement); values with the top bit set are the
    // wrapped negatives and must be emitted as their signed value so the
    // wire bytes match upstream PT_int32 encoding.
    const int32_t v = (msgid & 0x8000)
                          ? static_cast<int32_t>(static_cast<int16_t>(msgid))
                          : static_cast<int32_t>(msgid);
    return encodeParam(v, out);
}

/**
 * @brief Decode a msgid encoded as PT_int32 VLQ.
 * @param p   Pointer to bytes (advanced past the decoded msgid).
 * @param end End of buffer.
 * @return Decoded msgid, or std::nullopt on truncation/invalid value.
 */
inline std::optional<uint16_t> decodeMsgId(const uint8_t*& p, const uint8_t* end) {
    auto v = decodeParam(p, end);
    if (!v) return std::nullopt;
    // Upstream msgids are PT_int32; negative ids (async messages such as
    // uptime=-2 / clock=-1) arrive sign-extended. The dictionary keys them
    // by their two's-complement uint16_t wrap, so decode the same way.
    // Values outside the int16 range cannot be dictionary entries.
    if (*v < -32768 || *v > 32767) return std::nullopt;
    return static_cast<uint16_t>(static_cast<uint32_t>(*v) & 0xFFFFu);
}

} // namespace tether::klipper::protocol
