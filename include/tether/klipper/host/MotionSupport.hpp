#pragma once

/**
 * @file MotionSupport.hpp
 * @brief Module-registry entries for the KLIPPY-031 motion support
 * objects (motion_queuing, stepper_enable, force_move, motion_report,
 * query_endstops) — the modules upstream stepper.py load_objects.
 */

#include "tether/klipper/host/ModuleRegistry.hpp"

namespace tether::klipper::host {

/// Register all KLIPPY-031 motion support modules as Singletons.
void registerMotionSupportModules(ModuleRegistry& registry);

} // namespace tether::klipper::host
