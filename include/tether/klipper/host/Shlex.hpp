#pragma once

/**
 * @file Shlex.hpp
 * @brief POSIX shlex subset used for extended G-code parameters
 * (KLIPPY-009), matching Python `shlex.shlex(posix=True)` with
 * `whitespace_split=True` and `commenters='#;'`.
 */

#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace tether::klipper::host {

/// Error thrown for malformed quoting (upstream ValueError -> CommandError).
struct ShlexError : public std::runtime_error {
    using std::runtime_error::runtime_error;
};

/**
 * @brief Tokenize `input` with POSIX shlex semantics:
 *  - whitespace splitting;
 *  - single quotes: fully literal, no escapes;
 *  - double quotes: backslash escapes only " \\ $ ` and newline;
 *  - unquoted backslash escapes the next character;
 *  - '#' and ';' start a comment anywhere outside quotes;
 *  - adjacent quoted/unquoted fragments concatenate into one token;
 *  - unterminated quote -> ShlexError.
 */
std::vector<std::string> shlexTokenize(std::string_view input);

} // namespace tether::klipper::host
