#pragma once

/**
 * @file DisplayInternal.hpp
 * @brief Internal glue shared by the display module translation units
 * (LcdChips.cpp / Menu.cpp / DisplayLcd.cpp). Not part of the public
 * master API.
 */

#include <memory>
#include <string>

#include "tether/klipper/host/DisplayModules.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"

namespace tether::klipper::host::display {

///
/// Upstream LCD_chips factory: construct the chip named by the
/// 'lcd_type' config option. Throws ConfigError on unknown types.
///
std::unique_ptr<LcdChip> createLcdChip(ConfigWrapper& config);

} // namespace tether::klipper::host::display
