// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file AllModules.hpp
 * @brief Registers every klipper host module family into a ModuleRegistry.
 *
 * Upstream klippy imports all extras modules unconditionally, so every
 * config-section module is always loadable.  Tether registers module
 * factories per family; tests wire the subsets they need explicitly,
 * while a full-parity printer (or a fixture that wants upstream
 * semantics) calls registerAllKlipperModules() once.
 */

#pragma once

namespace tether::klipper::host {

class ModuleRegistry;

/// Register every host module family (motion support, gcode move,
/// homing, heaters/temperature/fans, probe/manual probe, bed mesh and
/// leveling, safe_z_home/homing_override/endstop_phase, output pins,
/// gcode arcs, print lifecycle modules, virtual sdcard, statistics,
/// board pins, macro, input shaper).
void registerAllKlipperModules(ModuleRegistry& registry);

} // namespace tether::klipper::host
