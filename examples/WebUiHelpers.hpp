/**
 * @file WebUiHelpers.hpp
 * @brief Shared helpers for examples that serve Mainsail/Fluidd.
 *
 * Provides the web-UI bootstrap used by klipper_http.cpp and
 * matrix_teststand_host.cpp: locating writable data/config directories,
 * generating a sample G-code file, and cloning/building a Mainsail or
 * Fluidd checkout into a servable dist/ directory.
 */
#pragma once

#include <cstdint>
#include <filesystem>
#include <string>

namespace tether::klipper::examples {

/// @brief Generate a sample G-code file that prints a small calibration square.
/// @param path Full path to the output file.
/// @param layers Number of print layers to generate.
void generateSampleGcode(const std::string& path, int layers);

/// @brief Resolve a writable default data directory.
/// Uses $XDG_DATA_HOME/tether, $HOME/.local/share/tether, or /tmp/tether
/// (in that order) so the example never tries to write to /etc or /var.
std::string defaultDataDir(const std::string& subdir);

/// @brief Resolve a writable default config directory.
std::string defaultConfigDir();

/// @brief Ensure a web UI (Mainsail or Fluidd) is built and return the dist path.
///
/// @param uiDir     Directory passed via --mainsail or --fluidd.
/// @param repoUrl   Git URL to clone from if the directory doesn't exist.
/// @param uiName    Human-readable name ("Mainsail" or "Fluidd").
/// @param subdirName  Name for the subdirectory if uiDir already exists
///                    (e.g. "mainsail" or "fluidd").
/// @param port      Port for the config.json.
/// @return Path to the dist/ directory containing index.html, or empty on failure.
std::string ensureWebUi(const std::string& uiDir,
                        const std::string& repoUrl,
                        const std::string& uiName,
                        const std::string& subdirName,
                        uint16_t port);

} // namespace tether::klipper::examples
