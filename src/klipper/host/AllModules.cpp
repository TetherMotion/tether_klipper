// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file AllModules.cpp
 * @brief See AllModules.hpp — single-call registration of every host
 * module family.  Nested register*Module calls (e.g. registerHeaterModules
 * pulling in temperature/fan modules) are safe: ModuleRegistry::registerModule
 * simply overwrites the factory for a name.
 */

#include "tether/klipper/host/AllModules.hpp"

#include "tether/klipper/host/AdcSensorModules.hpp"
#include "tether/klipper/host/AioExecutor.hpp"
#include "tether/klipper/host/BedLeveling.hpp"
#include "tether/klipper/host/BedMesh.hpp"
#include "tether/klipper/host/Buttons.hpp"
#include "tether/klipper/host/DisplayModules.hpp"
#include "tether/klipper/host/DisplayStatus.hpp"
#include "tether/klipper/host/EndstopPhase.hpp"
#include "tether/klipper/host/ExcludeObject.hpp"
#include "tether/klipper/host/Fans.hpp"
#include "tether/klipper/host/FilamentSensors.hpp"
#include "tether/klipper/host/GcodeArcs.hpp"
#include "tether/klipper/host/GcodeMacro.hpp"
#include "tether/klipper/host/GcodeMove.hpp"
#include "tether/klipper/host/HeaterModules.hpp"
#include "tether/klipper/host/Heaters.hpp"
#include "tether/klipper/host/Homing.hpp"
#include "tether/klipper/host/HomingOverride.hpp"
#include "tether/klipper/host/ManualProbe.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/MotionSupport.hpp"
#include "tether/klipper/host/OutputPin.hpp"
#include "tether/klipper/host/Palette2.hpp"
#include "tether/klipper/host/PauseResume.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/PrintStats.hpp"
#include "tether/klipper/host/Probe.hpp"
#include "tether/klipper/host/SafeZHome.hpp"
#include "tether/klipper/host/TmcDriver.hpp"
#include "tether/klipper/host/VirtualSdcard.hpp"

namespace tether::klipper::host {

void registerAllKlipperModules(ModuleRegistry& registry)
{
    // Core motion + support (pulls input_shaper + statistics).
    registerMotionSupportModules(registry);
    registerGcodeMoveModule(registry);
    registerHomingModule(registry);

    // Temperature / heaters / fans (pulls temperature modules, heater
    // extras, and fan modules).
    registerHeaterModules(registry);

    // ADC-based sensors (adc_scaled, ads1x1x) — KLIPPY-063.
    registerAdcSensorModules(registry);

    // Probing.
    registerProbeModule(registry);
    registerManualProbeModule(registry);
    registerBedMeshModule(registry);
    registerBedLevelingModules(registry);
    registerSafeZHomeModule(registry);
    registerHomingOverrideModule(registry);
    registerEndstopPhaseModule(registry);

    // Pins.
    registerBoardPinsModule(registry);
    registerOutputPinModules(registry);

    // G-code extensions.
    registerGcodeArcsModule(registry);
    registerGcodeMacroModule(registry);

    // Print lifecycle.
    registerAioExecutorModule(registry);
    registerPrintStatsModule(registry);
    registerPauseResumeModule(registry);
    registerDisplayStatusModule(registry);
    // LCD displays + menu (KLIPPY-066): '[display]' PrinterLCD, LCD chip
    // drivers, MenuManager/menu items/MenuKeys.
    registerDisplayModules(registry);
    registerExcludeObjectModule(registry);
    registerVirtualSdcardModule(registry);

    // Filament sensors + buttons substrate + Palette 2 (KLIPPY-064).
    // registerFilamentSensorModules pulls in 'buttons' itself.
    registerFilamentSensorModules(registry);
    registerPalette2Module(registry);

    // TMC stepper drivers + current-control DACs (KLIPPY-062).
    registerTmc2130Module(registry);
    registerTmc2208Module(registry);
    registerTmc2209Module(registry);
    registerTmc2240Module(registry);
    registerTmc2660Module(registry);
    registerTmc5160Module(registry);
    registerTmcCurrentDacModules(registry);
}

} // namespace tether::klipper::host
