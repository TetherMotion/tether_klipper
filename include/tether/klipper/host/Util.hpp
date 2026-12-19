#pragma once

/**
 * @file Util.hpp
 * @brief Host-side utility helpers ported from upstream klippy/util.py.
 */

#include <string>

namespace tether::klipper::host {

/**
 * @brief Upstream util.create_pty: create a PTY pair and expose the slave
 *        side at @p ptyname via a symlink (what klippy clients open).
 *
 * The returned master fd is non-blocking with echo disabled, matching
 * upstream `set_nonblock(mfd)` + termios ECHO clear. The slave fd is
 * intentionally left open for the process lifetime — closing it makes
 * reads on the master return EIO once the input buffer drains.
 *
 * @throws std::runtime_error on openpty/ttyname/chmod/symlink failure.
 */
int createPty(const std::string& ptyname);

/// Upstream util.get_cpu_info ("N core <model name>").
std::string getCpuInfo();

/// Upstream util.get_device_info (/proc/device-tree/model, DMI fallback).
std::string getDeviceInfo();

/// Upstream util.get_linux_version (/proc/version).
std::string getLinuxVersion();

/**
 * @brief Resolved path of the running executable (/proc/self/exe).
 *        Used for the webhooks `info` python_path field — upstream sends
 *        sys.executable; master's meaningful equivalent is the host binary.
 */
std::string executablePath();

} // namespace tether::klipper::host
