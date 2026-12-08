#pragma once

/**
 * @file PythonLiteral.hpp
 * @brief Python `ast.literal_eval` subset parser for Klipper macro
 * `variable_*` options and `SET_GCODE_VARIABLE` values (KLIPPY-011).
 *
 * Produces StatusValue trees (the JSON/status vocabulary) and enforces the
 * same acceptance set as upstream:
 *  - literals: strings (with Python quoting/escapes, raw strings), ints,
 *    floats, True/False/None, lists, tuples, dicts, nested combinations;
 *  - unary +/- on numeric constants and numeric BinOp Add/Sub (the complex-
 *    number construction form `1+2j` parses but is rejected as
 *    non-JSON-serializable, matching upstream json.dumps failure);
 *  - dict keys are converted to JSON object keys the way json.dumps does
 *    (str stays, bool -> "true"/"false", None -> "null", int -> decimal,
 *    float -> repr); tuple/list keys are rejected as non-serializable;
 *  - sets, bytes, complex numbers, f-strings, names other than
 *    True/False/None, and all non-literal syntax are rejected.
 */

#include <stdexcept>
#include <string>
#include <string_view>

#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

/// Error thrown by parsePythonLiteral / statusValueToJson.
struct LiteralError : public std::runtime_error {
    using std::runtime_error::runtime_error;
};

/**
 * @brief Parse a Python literal expression (ast.literal_eval subset).
 * @param text Source text; surrounding ASCII whitespace is ignored.
 * @return Deep StatusValue tree (tuples become lists, matching JSON).
 * @throws LiteralError on malformed syntax or non-JSON-serializable values.
 */
StatusValue parsePythonLiteral(std::string_view text);

/**
 * @brief Serialize a StatusValue to compact JSON
 * (json.dumps separators=(',', ':') shape).
 * @throws LiteralError on values JSON cannot represent.
 */
std::string statusValueToJson(const StatusValue& value);

} // namespace tether::klipper::host
