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
#include "tether/klipper/host/AdvancedProbes.hpp"
#include "tether/klipper/host/AioExecutor.hpp"
#include "tether/klipper/host/AxisTwistCompensation.hpp"
#include "tether/klipper/host/BedLeveling.hpp"
#include "tether/klipper/host/BedMesh.hpp"
#include "tether/klipper/host/Buttons.hpp"
#include "tether/klipper/host/DeltaCalibrate.hpp"
#include "tether/klipper/host/DisplayModules.hpp"
#include "tether/klipper/host/DisplayStatus.hpp"
#include "tether/klipper/host/EndstopPhase.hpp"
#include "tether/klipper/host/EnvSensorModules.hpp"
#include "tether/klipper/host/ExcludeObject.hpp"
#include "tether/klipper/host/Fans.hpp"
#include "tether/klipper/host/FilamentSensors.hpp"
#include "tether/klipper/host/FirmwareRetraction.hpp"
#include "tether/klipper/host/GcodeArcs.hpp"
#include "tether/klipper/host/GcodeButton.hpp"
#include "tether/klipper/host/GcodeMacro.hpp"
#include "tether/klipper/host/GcodeMove.hpp"
#include "tether/klipper/host/HeaterModules.hpp"
#include "tether/klipper/host/Heaters.hpp"
#include "tether/klipper/host/Homing.hpp"
#include "tether/klipper/host/HomingOverride.hpp"
#include "tether/klipper/host/IrTexec.hpp"
#include "tether/klipper/host/LedModules.hpp"
#include "tether/klipper/host/ManualProbe.hpp"
#include "tether/klipper/host/MiscModules.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/MotionSupport.hpp"
#include "tether/klipper/host/OutputPin.hpp"
#include "tether/klipper/host/Palette2.hpp"
#include "tether/klipper/host/PauseResume.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/PrintStats.hpp"
#include "tether/klipper/host/Probe.hpp"
#include "tether/klipper/host/Respond.hpp"
#include "tether/klipper/host/SafeZHome.hpp"
#include "tether/klipper/host/TmcDriver.hpp"
#include "tether/klipper/host/UtilityModules.hpp"
#include "tether/klipper/host/VirtualSdcard.hpp"
#include "tether/klipper/host/ZThermalAdjust.hpp"

namespace tether::klipper::host {

void registerAllKlipperModules(ModuleRegistry& registry)
{
    // Core motion + support (pulls input_shaper + statistics).
    registerMotionSupportModules(registry);
    registerGcodeMoveModule(registry);
    registerHomingModule(registry);
    registerIrTexecModule(registry);

    // Temperature / heaters / fans (pulls temperature modules, heater
    // extras, and fan modules).
    registerHeaterModules(registry);

    // ADC-based sensors (adc_scaled, ads1x1x) — KLIPPY-063.
    registerAdcSensorModules(registry);

    // Probing.
    registerProbeModule(registry);
    registerManualProbeModule(registry);
    // KLIPPY-065 advanced probes: bltouch, smart_effector, load_cell,
    // load_cell_probe, probe_eddy_current, angle.
    registerAdvancedProbeModules(registry);
    registerAxisTwistCompensationModule(registry);
    registerDeltaCalibrateModule(registry);
    // [z_thermal_adjust] — frame thermal expansion compensation via a
    // gcode_move transform fed by a temperature sensor.
    registerZThermalAdjustModule(registry);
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
    registerFirmwareRetractionModule(registry);
    // M118/RESPOND host-output commands (when_not_ready upstream).
    registerRespondModule(registry);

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

    // LED output modules (KLIPPY-066): [led], [neopixel], [dotstar],
    // [pca9533], [pca9632].
    registerLedModules(registry);

    // Utility modules (KLIPPY-067): save_variables, delayed_gcode,
    // sdcard_loop, tuning_tower, idle_timeout, garbage_collection.
    registerUtilityModules(registry);

    // CAN/bus/misc support + environment sensors (KLIPPY-068):
    // canbus_ids, canbus_stats, duplicate_pin_override, samd_sercom,
    // replicape, sx1509, aht10/bme280/htu21d/sht3x/lm75/ds18b20.
    registerMiscModules(registry);
    registerEnvSensorModules(registry);

    // Filament sensors + buttons substrate + Palette 2 (KLIPPY-064).
    // registerFilamentSensorModules pulls in 'buttons' itself.
    registerFilamentSensorModules(registry);
    registerPalette2Module(registry);
    // [gcode_button NAME] — needs 'buttons' + 'gcode_macro' at load time.
    registerGcodeButtonModule(registry);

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
