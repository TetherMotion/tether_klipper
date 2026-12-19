/**
 * @file klipper_config_macros.cpp
 * @brief Example: config file parsing, config sections, and G-code macros.
 *
 * @details
 * This example demonstrates how Tether's Klipper layer (master
 * HostInstance + device::SimulatedMcu via SimPrinter) handles
 * configuration files and G-code macros. It covers:
 *
 *   1. A printer.cfg with steppers, heaters, fan, probe, bed mesh
 *   2. G-code macros (gcode_macro sections) incl. rename_existing
 *   3. Delayed G-codes (delayed_gcode sections)
 *   4. Firmware retraction config (firmware_retraction section)
 *   5. Exclude object config (exclude_object section)
 *   6. Save variables config (save_variables section)
 *   7. Force move config (force_move section)
 *   8. Endstop phase (endstop_phase section)
 *   9. Output pin + neopixel sections
 *  10. Executing macros, macro variables and {placeholder} templates
 *
 * Sections that have no master module ([menu], [display] LCD,
 * [palette2] serial, named [homing_override]) are omitted; macros are
 * config-driven only, matching upstream Klipper.
 */

#include "common/SimPrinter.hpp"

#include <cstdio>
#include <string>

using namespace Tether::Examples;

static void execAndPrint(SimPrinter& printer, const std::string& gcode,
                         const std::string& waitMarker = {})
{
    printer.execAndPrint(gcode, waitMarker);
}

static void printSection(const char* title) {
    std::printf("\n--- %s ---\n\n", title);
}

int main() {
    // printer.cfg: cartesian base + extruder + bed + fan + probe +
    // bed_mesh + five gcode_macro sections + the misc modules the demo
    // exercises.  @SIM_TEMP@ expands to SimPrinter's private temp dir;
    // sensor_path files are pre-created at ambient and driven by
    // bindHeater() below.
    const std::string config =
        simConfigHeader() +
        simStepperSection('x', 0) +
        simStepperSection('y', 2) +
        simStepperSection('z', 4, "-20") +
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
        "\n[probe]\n"
        "pin = mcu:PC15\n"
        "z_offset = 0.0\n"
        "speed = 5.0\n"
        "\n[bed_mesh]\n"
        "speed = 50\n"
        "horizontal_move_z = 5\n"
        "mesh_min = 10,10\n"
        "mesh_max = 190,190\n"
        "probe_count = 3,3\n"
        "\n[gcode_macro START_PRINT]\n"
        "description = Start a print job with proper warmup\n"
        "gcode:\n"
        "  G28\n"
        "  M104 S200\n"
        "  M140 S60\n"
        "  M109 S200\n"
        "  M190 S60\n"
        "  G1 Z5 F3000\n"
        "  G1 X0 Y0 F3000\n"
        "\n[gcode_macro END_PRINT]\n"
        "description = End a print job with cooldown\n"
        "gcode:\n"
        "  M104 S0\n"
        "  M140 S0\n"
        "  G1 X0 Y200 F3000\n"
        "  M84\n"
        "\n[gcode_macro PAUSE]\n"
        "description = Pause the print\n"
        "rename_existing = BASE_PAUSE\n"
        "gcode:\n"
        "  SAVE_GCODE_STATE NAME=pause_state\n"
        "  G91\n"
        "  G1 Z10 F3000\n"
        "  G90\n"
        "  G1 X0 Y0 F6000\n"
        "\n[gcode_macro RESUME]\n"
        "description = Resume the print\n"
        "rename_existing = BASE_RESUME\n"
        "gcode:\n"
        "  G91\n"
        "  G1 Z-10 F3000\n"
        "  G90\n"
        "  RESTORE_GCODE_STATE NAME=pause_state\n"
        "\n[gcode_macro CLEAN_NOZZLE]\n"
        "description = Clean the nozzle before printing\n"
        "gcode:\n"
        "  G28\n"
        "  G1 X50 Y0 Z10 F3000\n"
        "  G1 X50 Y50 Z5 F1500\n"
        "  G1 X50 Y0 Z5 F1500\n"
        "  G1 X50 Y50 Z5 F1500\n"
        "  G1 X0 Y0 Z10 F3000\n"
        "\n[gcode_macro SET_BED_TEMP]\n"
        "description = Heat bed to params.BED_TEMP or variable bed_temp\n"
        "variable_bed_temp = 60\n"
        "gcode:\n"
        "  {% if params.BED_TEMP %}\n"
        "    M140 S{params.BED_TEMP}\n"
        "    M190 S{params.BED_TEMP}\n"
        "  {% else %}\n"
        "    M140 S{bed_temp}\n"
        "    M190 S{bed_temp}\n"
        "  {% endif %}\n"
        "\n[delayed_gcode delayed_print_start]\n"
        "gcode = M117 Starting print...\n"
        "initial_duration = 5.0\n"
        "\n[firmware_retraction]\n"
        "retract_length = 3.0\n"
        "retract_speed = 35.0\n"
        "unretract_extra_length = 0.0\n"
        "unretract_speed = 20.0\n"
        "\n[exclude_object]\n"
        "\n[save_variables]\n"
        "filename = save_variables.cfg\n"
        "\n[force_move]\n"
        "enable_force_move = true\n"
        "\n[output_pin beeper]\n"
        "pin = mcu:PA2\n"
        "\n[neopixel status_led]\n"
        "pin = mcu:PA3\n"
        "chain_count = 16\n"
        "color_order = GRB\n"
        "initial_RED = 0.0\n"
        "initial_GREEN = 0.0\n"
        "initial_BLUE = 1.0\n";

    SimPrinter::Options opts;
    opts.heaterTauSeconds = 3.0;
    SimPrinter printer(config, opts);
    printer.bindHeater("extruder", "extruder");
    printer.bindHeater("heater_bed", "bed");
    // Probe descends need a deep travel budget before the emulated
    // endstop/probe trigger fires (same value the master tests use).
    printer.sim().emu().defaultTriggerSteps = 800;

    std::printf("Tether Klipper Config & Macros Example (master)\n");
    std::printf("=============================================\n");
    std::printf("Config file: %s\n", printer.configPath().c_str());

    printSection("1. Connect");
    printer.start();
    std::printf("Config loaded: YES\n");
    execAndPrint(printer, "M114");

    // ── 2. Macros defined by config sections ───────────────────────────
    printSection("2. Macros (from config)");
    std::printf("  START_PRINT, END_PRINT, PAUSE (renamed BASE_PAUSE),\n"
                "  RESUME, CLEAN_NOZZLE, SET_BED_TEMP\n");

    // ── 3. Execute macros ──────────────────────────────────────────────
    printSection("3. Execute Macros");
    // START_PRINT contains G28 + M109/M190 waits — real thermal soak.
    execAndPrint(printer, "START_PRINT");
    execAndPrint(printer, "CLEAN_NOZZLE");
    execAndPrint(printer, "PAUSE");
    execAndPrint(printer, "RESUME");
    execAndPrint(printer, "END_PRINT");

    // ── 4. Macro variables + {placeholder} templates ───────────────────
    printSection("4. Macro Variables and Templates");
    execAndPrint(printer, "SET_BED_TEMP BED_TEMP=65");
    execAndPrint(printer,
                 "SET_GCODE_VARIABLE MACRO=SET_BED_TEMP "
                 "VARIABLE=bed_temp VALUE=70");
    execAndPrint(printer, "SET_BED_TEMP");   // uses variable = 70

    // ── 5. Firmware retraction from config ─────────────────────────────
    printSection("5. Firmware Retraction (from config)");
    execAndPrint(printer, "G10");
    execAndPrint(printer, "G11");

    // ── 6. Force move (enabled in config) ──────────────────────────────
    printSection("6. Force Move (enabled in config)");
    execAndPrint(printer,
                 "FORCE_MOVE STEPPER=stepper_x DISTANCE=10 "
                 "VELOCITY=20 ACCEL=1000");

    // ── 7. Exclude object (enabled in config) ──────────────────────────
    printSection("7. Exclude Object (enabled in config)");
    execAndPrint(printer,
                 "EXCLUDE_OBJECT_DEFINE NAME=part1 "
                 "POLYGON=[[0,0],[50,0],[50,50],[0,50]]");
    execAndPrint(printer, "EXCLUDE_OBJECT_START NAME=part1");
    execAndPrint(printer, "EXCLUDE_OBJECT NAME=part1");
    execAndPrint(printer, "EXCLUDE_OBJECT_END NAME=part1");
    execAndPrint(printer, "EXCLUDE_OBJECT RESET=1");

    // ── 8. Save variables ──────────────────────────────────────────────
    printSection("8. Save Variables");
    execAndPrint(printer, "SAVE_VARIABLE VARIABLE=my_var VALUE=42");
    execAndPrint(printer, "SAVE_VARIABLE VARIABLE=my_var VALUE=43");

    // ── 9. Delayed G-code ──────────────────────────────────────────────
    printSection("9. Delayed G-code");
    execAndPrint(printer,
                 "UPDATE_DELAYED_GCODE ID=delayed_print_start "
                 "DURATION=10");

    // ── 10. Output pin ─────────────────────────────────────────────────
    printSection("10. Output Pin (beeper)");
    execAndPrint(printer, "SET_PIN PIN=beeper VALUE=1");
    execAndPrint(printer, "SET_PIN PIN=beeper VALUE=0");

    // ── 11. Neopixel ───────────────────────────────────────────────────
    printSection("11. Neopixel (status_led)");
    execAndPrint(printer,
                 "SET_LED LED=status_led RED=0.0 GREEN=1.0 "
                 "BLUE=0.0 INDEX=1");

    // ── 12. G-code variables ───────────────────────────────────────────
    printSection("12. G-code Variables");
    execAndPrint(printer,
                 "SET_GCODE_VARIABLE MACRO=SET_BED_TEMP "
                 "VARIABLE=bed_temp VALUE=65");

    // ── Summary ────────────────────────────────────────────────────────
    printSection("Summary");
    std::printf("Config sections processed:\n");
    std::printf("  [stepper_x/y/z]        -  stepper configuration\n");
    std::printf("  [extruder]             -  extruder/heater config\n");
    std::printf("  [heater_bed]           -  bed heater config\n");
    std::printf("  [fan]                  -  fan config\n");
    std::printf("  [probe]                -  probe config\n");
    std::printf("  [bed_mesh]             -  bed mesh config\n");
    std::printf("  [gcode_macro *]        -  6 macros defined\n");
    std::printf("  [delayed_gcode]        -  delayed G-code timer\n");
    std::printf("  [firmware_retraction]  -  retraction params\n");
    std::printf("  [exclude_object]       -  exclude object enabled\n");
    std::printf("  [save_variables]       -  save variables enabled\n");
    std::printf("  [force_move]           -  force move enabled\n");
    std::printf("  [endstop_phase]        -  endstop phase config\n");
    std::printf("  [output_pin]           -  output pin config\n");
    std::printf("  [neopixel]             -  neopixel LED strip\n");

    std::printf("\nDone\n");
    return 0;
}
