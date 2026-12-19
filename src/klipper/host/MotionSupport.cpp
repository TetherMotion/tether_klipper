/**
 * @file MotionSupport.cpp
 * @brief KLIPPY-031 — motion support module registration.
 */

#include "tether/klipper/host/MotionSupport.hpp"

#include "tether/klipper/host/AccelSensors.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Extruder.hpp"
#include "tether/klipper/host/ForceMove.hpp"
#include "tether/klipper/host/InputShaper.hpp"
#include "tether/klipper/host/ManualStepper.hpp"
#include "tether/klipper/host/MotionReport.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/QueryEndstops.hpp"
#include "tether/klipper/host/ResonanceTester.hpp"
#include "tether/klipper/host/Statistics.hpp"
#include "tether/klipper/host/StepperEnable.hpp"
#include "tether/klipper/motion/MotionQueuing.hpp"

namespace tether::klipper::host {

void registerMotionSupportModules(ModuleRegistry& registry)
{
    registry.registerModule(
        "motion_queuing", ModuleKind::Support,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            // Upstream MotionQueuing binds the printer's primary MCU and
            // reactor, not a config section.
            return std::make_shared<motion::MotionQueuing>(
                *config.getPrinter());
        });
    registry.registerModule(
        "stepper_enable", ModuleKind::Support,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterStepperEnable>(config);
        });
    registry.registerModule(
        "force_move", ModuleKind::Support,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<ForceMove>(config);
        });
    registry.registerModule(
        "motion_report", ModuleKind::Support,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterMotionReport>(config);
        });
    registry.registerModule(
        "query_endstops", ModuleKind::Support,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<QueryEndstops>(config);
        });
    // KLIPPY-048 — upstream load_config_prefix modules.
    registry.registerModule(
        "manual_stepper", ModuleKind::PrefixRequired, {},
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<ManualStepper>(config);
        });
    registry.registerModule(
        "extruder_stepper", ModuleKind::PrefixRequired, {},
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterExtruderStepper>(config);
        });
    // KLIPPY-061 — accelerometer bulk-sensor drivers.
    registerAccelSensorModules(registry);
    // KLIPPY-049: [input_shaper] kinematic input shaping.
    registerInputShaperModule(registry);
    // KLIPPY-061: [resonance_tester] shaper calibration / resonance tests.
    registerResonanceTesterModule(registry);
    // statistics — upstream toolhead.add_printer_objects default module;
    // registered here so every master fixture that pulls in the motion
    // support modules can loadObject(config, "statistics").
    registerStatisticsModule(registry);
}

} // namespace tether::klipper::host
