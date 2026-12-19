/**
 * @file klipper_printer_objects.cpp
 * @brief Example: printer object model and status queries (master).
 *
 * @details
 * This example demonstrates the printer object model exposed by
 * Tether's Klipper layer. A SimPrinter (master HostInstance +
 * device::SimulatedMcu) loads a printer.cfg covering most module
 * families; a klippy::KlippyServer + KlippyServerMaster bridge then
 * serves the Moonraker objects/* surface, and the example queries it
 * the same way Moonraker does:
 *
 *   1. Core objects (toolhead, gcode_move, print_stats, virtual_sdcard)
 *   2. Heater objects (extruder, heater_bed, heaters)
 *   3. Fan objects (fan, controller_fan, heater_fan, temperature_fan)
 *   4. Motion objects (motion_report, idle_timeout, stepper_enable)
 *   5. Probe and bed leveling objects (probe, bed_mesh, z_tilt,
 *      quad_gantry_level)
 *   6. Sensor objects (temperature_sensor, temperature_fan sensor)
 *   7. LED objects (led, neopixel, dotstar)
 *   8. Advanced objects (input_shaper, skew_correction,
 *      pressure_advance inside extruder status)
 *   9. Misc objects (exclude_object, firmware_retraction, force_move,
 *      safe_z_home, manual_probe)
 *  10. Load-cell / pwm-cycle objects
 *
 * Objects that need hardware the simulated MCU cannot provide are
 * omitted: TMC drivers (tmcuart framing), angle/resonance_tester
 * (encoder/accelerometer SPI), canbus_stats, palette2 (serial),
 * bed_tilt (needs an accelerometer or second probe), menu, gcode.
 */

#include "common/SimPrinter.hpp"

#include "tether/klipper/klippy/KlippyServer.hpp"
#include "tether/klipper/klippy/KlippyServerMaster.hpp"

#include <cstdio>
#include <map>
#include <string>
#include <vector>

using namespace Tether::Examples;
using namespace tether::klipper::klippy;

static void printSection(const char* title) {
    std::printf("\n--- %s ---\n\n", title);
}

static void printStatus(const std::string& objName,
                        const std::map<std::string, JsonValue>& status) {
    if (status.empty()) {
        std::printf("  %s: (not present)\n", objName.c_str());
        return;
    }
    std::printf("  %s:\n", objName.c_str());
    for (const auto& [key, val] : status) {
        std::printf("    %s = ", key.c_str());
        if (val.isDouble()) {
            std::printf("%.4f\n", val.asDouble());
        } else if (val.isInt()) {
            std::printf("%ld\n", (long)val.asInt());
        } else if (val.isBool()) {
            std::printf("%s\n", val.asBool() ? "true" : "false");
        } else if (val.isString()) {
            std::printf("\"%s\"\n", val.asString().c_str());
        } else if (val.isArray()) {
            std::printf("[array with %zu elements]\n", val.asArray().size());
        } else if (val.isObject()) {
            std::printf("{object with %zu keys}\n", val.asObject().size());
        } else {
            std::printf("(unknown type)\n");
        }
    }
}

/// Query a group of objects and print their status maps.
static void queryAndPrint(KlippyServer& server,
                          std::initializer_list<const char*> names) {
    std::map<std::string, std::vector<std::string>> req;
    for (const char* n : names)
        req[n] = {};
    const auto status = server.queryObjects(req);
    for (const char* n : names) {
        auto it = status.find(n);
        if (it != status.end())
            printStatus(n, it->second);
    }
}

int main() {
    // printer.cfg: cartesian base + 4 Z steppers (z_tilt/QGL) + probe +
    // extruder (with pressure_advance) + bed + the fan/sensor/LED/misc
    // sections that produce status objects.
    const std::string config =
        simConfigHeader() +
        simStepperSection('x', 0) +
        simStepperSection('y', 2) +
        simStepperSection('z', 4, "-60") +
        simZSlaveSection("stepper_z1", "PA11", "PA12") +
        simZSlaveSection("stepper_z2", "PA13", "PA14") +
        simZSlaveSection("stepper_z3", "PA15", "PC7") +
        "\n[extruder]\n"
        "heater_pin = mcu:PB0\n"
        "sensor_type = temperature_host\n"
        "sensor_path = @SIM_TEMP@/extruder\n"
        "min_temp = 0\n"
        "max_temp = 300\n"
        "control = pid\n"
        "pid_Kp = 26.0\n"
        "pid_Ki = 1.8\n"
        "pid_Kd = 90.0\n"
        "min_extrude_temp = 0\n"
        "nozzle_diameter = 0.4\n"
        "filament_diameter = 1.75\n"
        "step_pin = mcu:PA0\n"
        "dir_pin = mcu:PA1\n"
        "rotation_distance = 33.5\n"
        "microsteps = 16\n"
        "full_steps_per_rotation = 200\n"
        "pressure_advance = 0.05\n"
        "pressure_advance_smooth_time = 0.040\n"
        "\n[heater_bed]\n"
        "heater_pin = mcu:PB1\n"
        "sensor_type = temperature_host\n"
        "sensor_path = @SIM_TEMP@/bed\n"
        "min_temp = 0\n"
        "max_temp = 120\n"
        "control = pid\n"
        "pid_Kp = 58.0\n"
        "pid_Ki = 2.0\n"
        "pid_Kd = 600.0\n"
        "\n[fan]\n"
        "pin = mcu:PC6\n"
        "\n[controller_fan cfan]\n"
        "pin = mcu:PA2\n"
        "\n[heater_fan hfan]\n"
        "pin = mcu:PA3\n"
        "heater_temp = 50\n"
        "\n[temperature_fan tfan]\n"
        "pin = mcu:PA10\n"
        "control = watermark\n"
        "sensor_type = temperature_host\n"
        "sensor_path = @SIM_TEMP@/tfan_sensor\n"
        "min_temp = 0\n"
        "max_temp = 100\n"
        "target_temp = 50\n"
        "max_speed = 1.0\n"
        "\n[probe]\n"
        "pin = mcu:PC15\n"
        "x_offset = 1.0\n"
        "y_offset = -1.0\n"
        "z_offset = 2.0\n"
        "speed = 50\n"
        "lift_speed = 50\n"
        "\n[bed_mesh]\n"
        "probe_count = 3,3\n"
        "mesh_min = 20,20\n"
        "mesh_max = 180,180\n"
        "\n[z_tilt]\n"
        "z_positions =\n"
        "\t0,0\n"
        "\t200,0\n"
        "\t200,200\n"
        "\t0,200\n"
        "points =\n"
        "\t40,40\n"
        "\t160,40\n"
        "\t160,160\n"
        "\t40,160\n"
        "\n[quad_gantry_level]\n"
        "gantry_corners =\n"
        "\t0,0\n"
        "\t200,0\n"
        "points =\n"
        "\t40,40\n"
        "\t160,40\n"
        "\t160,160\n"
        "\t40,160\n"
        "\n[virtual_sdcard]\n"
        "path = @SIM_TEMP@/sdcard\n"
        "\n[idle_timeout]\n"
        "timeout = 600\n"
        "gcode = M84\n"
        "\n[input_shaper]\n"
        "shaper_type_x = zv\n"
        "shaper_freq_x = 40\n"
        "shaper_type_y = ei\n"
        "shaper_freq_y = 45\n"
        "\n[skew_correction]\n"
        "\n[safe_z_home]\n"
        "home_xy_position = 100,100\n"
        "z_hop = 10\n"
        "z_hop_speed = 20\n"
        "\n[exclude_object]\n"
        "\n[firmware_retraction]\n"
        "retract_length = 3.0\n"
        "retract_speed = 35.0\n"
        "unretract_speed = 20.0\n"
        "\n[force_move]\n"
        "enable_force_move = true\n"
        "\n[manual_probe]\n"
        "\n[temperature_sensor panel_temp]\n"
        "sensor_type = temperature_host\n"
        "sensor_path = @SIM_TEMP@/panel\n"
        "\n[led my_led]\n"
        "red_pin = mcu:PA4\n"
        "\n[neopixel status_led]\n"
        "pin = mcu:PA5\n"
        "chain_count = 4\n"
        "color_order = GRB\n"
        "initial_RED = 0.0\n"
        "initial_GREEN = 0.0\n"
        "initial_BLUE = 1.0\n"
        "\n[dotstar my_dotstar]\n"
        "data_pin = mcu:PA6\n"
        "clock_pin = mcu:PB2\n"
        "chain_count = 4\n"
        "\n[pwm_cycle_time my_pwm]\n"
        "pin = mcu:PA9\n"
        "scale = 255\n"
        "value = 128\n"
        "\n[load_cell my_load_cell]\n"
        "sensor_type = hx711\n"
        "dout_pin = mcu:PA7\n"
        "sclk_pin = mcu:PA8\n";

    SimPrinter::Options opts;
    opts.heaterTauSeconds = 3.0;
    SimPrinter printer(config, opts);
    printer.bindHeater("extruder", "extruder");
    printer.bindHeater("heater_bed", "bed");
    // Deep probe descends: same trigger-step budget the master tests use.
    printer.sim().emu().defaultTriggerSteps = 800;

    std::printf("Tether Klipper Printer Object Model (master)\n");
    std::printf("=============================================\n");
    std::printf("Config file: %s\n", printer.configPath().c_str());

    printSection("1. Connect");
    printer.start();
    std::printf("Printer is ready\n");

    // Bridge the master object registry into a Moonraker-facing
    // KlippyServer — the same path the UDS/HTTP layers use.
    KlippyServer server;
    KlippyServerMaster bridge(server, printer.printer());

    const auto allObjects = server.listObjects();
    std::printf("Registered printer objects: %zu\n", allObjects.size());

    // ── 1. Core Objects ────────────────────────────────────────────────
    printSection("1. Core Objects");
    queryAndPrint(server, {"toolhead", "gcode_move", "print_stats",
                           "virtual_sdcard", "display_status", "webhooks"});

    // ── 2. Heater Objects ──────────────────────────────────────────────
    printSection("2. Heater Objects");
    queryAndPrint(server, {"extruder", "heater_bed", "heaters"});

    // ── 3. Fan Objects ─────────────────────────────────────────────────
    printSection("3. Fan Objects");
    queryAndPrint(server, {"fan", "controller_fan", "heater_fan",
                           "temperature_fan"});

    // ── 4. Motion Objects ──────────────────────────────────────────────
    printSection("4. Motion Objects");
    queryAndPrint(server, {"motion_report", "idle_timeout",
                           "stepper_enable", "mcu"});

    // ── 5. Probe & Bed Leveling ────────────────────────────────────────
    printSection("5. Probe & Bed Leveling");
    queryAndPrint(server, {"probe", "bed_mesh", "z_tilt",
                           "quad_gantry_level"});

    // ── 6. Sensor Objects ──────────────────────────────────────────────
    printSection("6. Sensor Objects");
    queryAndPrint(server, {"temperature_sensor panel_temp",
                           "temperature_sensor tfan"});

    // ── 7. LED Objects ─────────────────────────────────────────────────
    printSection("7. LED Objects");
    queryAndPrint(server, {"led my_led", "neopixel status_led",
                           "dotstar my_dotstar"});

    // ── 8. Advanced Objects ────────────────────────────────────────────
    printSection("8. Advanced Objects");
    queryAndPrint(server, {"input_shaper", "skew_correction"});
    std::printf("  (pressure_advance fields live inside 'extruder'"
                " status — see section 2)\n");

    // ── 9. Misc Objects ────────────────────────────────────────────────
    printSection("9. Misc Objects");
    queryAndPrint(server, {"exclude_object", "firmware_retraction",
                           "force_move", "safe_z_home", "manual_probe"});

    // ── 10. Load Cell & PWM Cycle ──────────────────────────────────────
    printSection("10. Load Cell & PWM Cycle");
    queryAndPrint(server, {"load_cell my_load_cell",
                           "pwm_cycle_time my_pwm"});

    // ── Summary ────────────────────────────────────────────────────────
    printSection("Summary");
    std::printf("Total registered printer objects: %zu\n",
                allObjects.size());
    std::printf("\nObject categories (master modules):\n");
    std::printf("  Core:        toolhead, gcode_move, print_stats,\n"
                "               virtual_sdcard, display_status, webhooks\n");
    std::printf("  Heaters:     extruder, heater_bed, heaters,\n"
                "               temperature_fan\n");
    std::printf("  Fans:        fan, controller_fan, heater_fan\n");
    std::printf("  Motion:      motion_report, idle_timeout,\n"
                "               stepper_enable, mcu\n");
    std::printf("  Probing:     probe, bed_mesh, z_tilt,\n"
                "               quad_gantry_level\n");
    std::printf("  Sensors:     temperature_sensor,\n"
                "               load_cell\n");
    std::printf("  LEDs:        led, neopixel, dotstar\n");
    std::printf("  Advanced:    input_shaper, skew_correction,\n"
                "               pressure_advance (in extruder status)\n");
    std::printf("  Misc:        exclude_object, firmware_retraction,\n"
                "               force_move, safe_z_home, manual_probe,\n"
                "               pwm_cycle_time\n");
    std::printf("  Omitted:     TMC drivers, angle, resonance_tester,\n"
                "               canbus_stats, palette2, bed_tilt, menu\n"
                "               (need hardware the simulated MCU lacks)\n");

    std::printf("\nDone\n");
    return 0;
}
