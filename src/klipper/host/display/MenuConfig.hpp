#pragma once

/**
 * @file MenuConfig.hpp
 * @brief Embedded upstream menu.cfg (Klipper commit ce7002b) used as the
 * default menu layout, overridable by [menu ...] sections in printer.cfg.
 */

namespace tether::klipper::host {

/// Raw contents of upstream klippy/extras/display/menu.cfg.
const char* defaultMenuConfig();

} // namespace tether::klipper::host
