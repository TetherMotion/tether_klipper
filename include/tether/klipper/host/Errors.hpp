#pragma once

/**
 * @file Errors.hpp
 * @brief Exception types for the Klipper master compatibility layer.
 *
 * Mirrors the distinct error classes used by upstream klippy: command
 * errors (gcode.CommandError), config errors (configfile.error),
 * pin errors, MCU errors, and the shutdown request signal.  Module code
 * throws these rather than using std::expected across boundaries.
 */

#include <stdexcept>
#include <string>
#include <utility>

namespace tether::klipper::host {

/// gcode.CommandError — invalid command usage / command-time failures.
class CommandError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

/// configfile.error — configuration parsing/validation failures.
class ConfigError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

/// pins.error — pin resolution/registration failures (a ConfigError upstream).
class PinError : public ConfigError {
public:
    using ConfigError::ConfigError;
};

/// mcu.error — MCU protocol/communication failures.
class McuError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

/// msgproto.enumeration_error — unknown value for a named enumeration
/// (e.g. a pin name not present in the MCU's 'pin' enumeration).
class EnumerationError : public std::runtime_error {
public:
    EnumerationError(std::string enumName, std::string value)
        : std::runtime_error("Unknown value '" + value +
                             "' in enumeration '" + enumName + "'"),
          enumName_(std::move(enumName)),
          value_(std::move(value))
    {
    }
    const std::string& enumName() const { return enumName_; }
    const std::string& value() const { return value_; }

private:
    std::string enumName_;
    std::string value_;
};

/// Internal control-flow signal requesting orderly printer shutdown.
class ShutdownRequested : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

} // namespace tether::klipper::host
