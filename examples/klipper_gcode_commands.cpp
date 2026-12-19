/**
 * @file klipper_gcode_commands.cpp
 * @brief Example: supported G-code commands in Tether's Klipper layer (master).
 *
 * @details
 * This example demonstrates the G-code command surface of Tether's
 * Klipper compatibility layer, running on master (HostInstance +
 * device::SimulatedMcu via SimPrinter). It is organized into sections:
 *
 *   1. Basic Motion (G0/G1, G28 homing, G90/G91 abs/rel)
 *   2. Temperature Control (M104/M109/M140/M190)
 *   3. Fan Control (M106/M107, SET_FAN_SPEED)
 *   4. Position Query (M114, M119, QUERY_ENDSTOPS)
 *   5. Firmware Retraction (G10/G11, SET_RETRACTION, GET_RETRACTION)
 *   6. Bed Leveling (BED_MESH_CALIBRATE, BED_MESH_PROFILE, BED_MESH_OFFSET)
 *   7. G-code State (SAVE_GCODE_STATE, RESTORE_GCODE_STATE,
 *      SET_KINEMATIC_POSITION, SET_GCODE_OFFSET)
 *   8. Exclude Object (EXCLUDE_OBJECT_DEFINE, EXCLUDE_OBJECT, ...)
 *   9. Pin Control (SET_PIN, SET_SERVO)
 *  10. LED Control (SET_LED — covers led/neopixel/dotstar objects)
 *  11. Probe & Calibration (PROBE, PROBE_ACCURACY, PROBE_CALIBRATE,
 *      Z_OFFSET_APPLY_*, QUERY_PROBE)
 *  12. Input Shaper (SET_INPUT_SHAPER; TEST_RESONANCES/SHAPER_CALIBRATE
 *      need an SPI accelerometer — dropped, see header note)
 *  13. Force Move (FORCE_MOVE, STEPPER_BUZZ, MANUAL_STEPPER)
 *  14. Filament Sensor (QUERY_FILAMENT_SENSOR, SET_FILAMENT_SENSOR)
 *  15. Communication (RESPOND, ECHO, M117, M118)
 *  16. System (SAVE_CONFIG, STATUS)
 *  17. Macros (gcode_macro + SET_GCODE_VARIABLE)
 *  18. Display (SET_DISPLAY_TEXT, M73 progress)
 *  19. Advanced (SET_PRESSURE_ADVANCE, SET_VELOCITY_LIMIT,
 *      SET_IDLE_TIMEOUT, SET_EXTRUDER_ROTATION_DISTANCE,
 *      ACTIVATE_EXTRUDER, SET_SKEW, SET_STEPPER_ENABLE,
 *      SYNC_EXTRUDER_MOTION, SET_PRINT_STATS_INFO,
 *      SET_TEMPERATURE_FAN_TARGET, UPDATE_DELAYED_GCODE)
 *
 * Commands dropped vs the legacy facade example (no master equivalent or
 * requiring hardware the simulated MCU lacks): TMC driver commands
 * (tmcuart framing), SET_NEOPIXEL/SET_DOTSTAR (folded into SET_LED),
 * FILAMENT_LOAD/UNLOAD/PURGE, SET_GCODE_POSITION (SET_KINEMATIC_POSITION),
 * SET_DISPLAY_GROUP (SET_DISPLAY_TEXT), ENDSTOP_HOME/ENDSTOP_PHASE/
 * SET_HOME_POSITION/SET_DUAL_CARRIAGE (calibration helpers),
 * SET_EXTRUDER_STEP_DISTANCE, ACCELEROMETER_* (SPI), SET_SMART_EFFECTOR,
 * TEST_RESONANCES/SHAPER_CALIBRATE ([resonance_tester] requires an
 * SPI accelerometer),
 * SET_DELAYED_GCODE (UPDATE_DELAYED_GCODE), SET_CURRENT (SET_TMC_CURRENT),
 * SYNC_EXTRUDER_STEPPER (SYNC_EXTRUDER_MOTION), SET_KINEMATICS,
 * SET_TEMPERATURE_FAN (SET_TEMPERATURE_FAN_TARGET), QUERY_ADC,
 * LIMIT_VELOCITY/LIMIT_ACCEL/INSTANTANEOUS_CORNER_VELOCITY (removed
 * upstream; survive only as MANUAL_STEPPER parameters).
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
    std::printf("\n=== %s ===\n\n", title);
}

int main() {
    // printer.cfg: cartesian base + extruder + heaters + fan + probe +
    // the module sections backing the commands below.
    const std::string config =
        simConfigHeader() +
        simStepperSection('x', 0) +
        simStepperSection('y', 2) +
        simStepperSection('z', 4, "-60") +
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
        "pressure_advance = 0.04\n"
        "pressure_advance_smooth_time = 0.040\n"
        "\n[extruder1]\n"
        "heater_pin = mcu:PB2\n"
        "sensor_type = temperature_host\n"
        "sensor_path = @SIM_TEMP@/extruder1\n"
        "min_temp = 0\n"
        "max_temp = 300\n"
        "control = pid\n"
        "pid_Kp = 26.0\n"
        "pid_Ki = 1.8\n"
        "pid_Kd = 90.0\n"
        "min_extrude_temp = 0\n"
        "nozzle_diameter = 0.4\n"
        "filament_diameter = 1.75\n"
        "step_pin = mcu:PA14\n"
        "dir_pin = mcu:PA15\n"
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
        "\n[fan_generic my_fan]\n"
        "pin = mcu:PA8\n"
        "\n[temperature_fan my_temp_fan]\n"
        "pin = mcu:PA11\n"
        "control = watermark\n"
        "sensor_type = temperature_host\n"
        "sensor_path = @SIM_TEMP@/temp_fan_sensor\n"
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
        "\n[input_shaper]\n"
        "shaper_type_x = zv\n"
        "shaper_freq_x = 40\n"
        "\n[skew_correction]\n"
        "\n[safe_z_home]\n"
        "home_xy_position = 100,100\n"
        "z_hop = 10\n"
        "\n[firmware_retraction]\n"
        "retract_length = 3.0\n"
        "retract_speed = 35.0\n"
        "unretract_speed = 20.0\n"
        "\n[exclude_object]\n"
        "\n[force_move]\n"
        "enable_force_move = true\n"
        "\n[save_variables]\n"
        "filename = save_variables.cfg\n"
        "\n[output_pin my_pin]\n"
        "pin = mcu:PA2\n"
        "\n[pwm_cycle_time my_pwm]\n"
        "pin = mcu:PA9\n"
        "scale = 255\n"
        "value = 0\n"
        "\n[servo my_servo]\n"
        "pin = mcu:PA3\n"
        "\n[led my_led]\n"
        "red_pin = mcu:PA4\n"
        "\n[neopixel status_led]\n"
        "pin = mcu:PA5\n"
        "chain_count = 4\n"
        "\n[dotstar my_dotstar]\n"
        "data_pin = mcu:PA6\n"
        "clock_pin = mcu:PA7\n"
        "chain_count = 4\n"
        "\n[query_adc]\n"
        "\n[filament_switch_sensor fs1]\n"
        "switch_pin = mcu:PA10\n"
        "\n[manual_stepper manual_stepper]\n"
        "step_pin = mcu:PA12\n"
        "dir_pin = mcu:PA13\n"
        "rotation_distance = 40\n"
        "microsteps = 16\n"
        "full_steps_per_rotation = 200\n"
        "velocity = 10\n"
        "accel = 500\n"
        "\n[delayed_gcode dg0]\n"
        "gcode = M117 delayed hello\n"
        "initial_duration = 30\n"
        "\n[gcode_macro TEST_MACRO]\n"
        "description = Demo macro with a variable\n"
        "variable_msg = \"unset\"\n"
        "gcode:\n"
        "  M117 macro says {params.msg} / {msg}\n"
        "\n[respond]\n";

    SimPrinter::Options opts;
    opts.heaterTauSeconds = 3.0;
    SimPrinter printer(config, opts);
    printer.bindHeater("extruder", "extruder");
    printer.bindHeater("heater_bed", "bed");
    // Deep probe descends need the same trigger budget master tests use.
    printer.sim().emu().defaultTriggerSteps = 800;

    std::printf("Tether Klipper G-code Command Reference (master)\n");
    std::printf("==============================================\n");
    std::printf("Config file: %s\n", printer.configPath().c_str());

    printSection("1. Connect");
    printer.start();
    std::printf("Printer is ready\n");

    // ── 1. Basic Motion ────────────────────────────────────────────────
    printSection("1. Basic Motion");
    execAndPrint(printer, "G28");                    // Home all axes
    execAndPrint(printer, "G1 X10 Y20 Z5 F1500");   // Linear move
    execAndPrint(printer, "G0 X0 Y0 Z10");           // Rapid move
    execAndPrint(printer, "G90");                    // Absolute coordinates
    execAndPrint(printer, "G91");                    // Relative coordinates
    execAndPrint(printer, "G90");                    // Back to absolute
    execAndPrint(printer, "G92 X0 Y0 Z0 E0");       // Set position
    execAndPrint(printer, "M114");                   // Get current position
    execAndPrint(printer, "M119");                   // Query endstops
    execAndPrint(printer, "GET_POSITION");           // toolhead position

    // ── 2. Temperature Control ─────────────────────────────────────────
    printSection("2. Temperature Control");
    execAndPrint(printer, "M104 S200");              // Set extruder temp
    execAndPrint(printer, "M109 S200");              // Set + wait (soak)
    execAndPrint(printer, "M140 S60");               // Set bed temp
    execAndPrint(printer, "M190 S60");               // Set bed + wait
    execAndPrint(printer, "M104 S0");                // Turn off extruder
    execAndPrint(printer, "M140 S0");                // Turn off bed

    // ── 3. Fan Control ─────────────────────────────────────────────────
    printSection("3. Fan Control");
    execAndPrint(printer, "M106 S128");              // Fan at 50%
    execAndPrint(printer, "M106 S255");              // Fan at 100%
    execAndPrint(printer, "M107");                   // Fan off
    execAndPrint(printer, "SET_FAN_SPEED FAN=my_fan SPEED=0.75");

    // ── 4. Position Query ──────────────────────────────────────────────
    printSection("4. Position Query");
    execAndPrint(printer, "M114");                   // Current position
    execAndPrint(printer, "M119");                   // Endstop states
    execAndPrint(printer, "QUERY_ENDSTOPS");         // Extended query

    // ── 5. Firmware Retraction ─────────────────────────────────────────
    printSection("5. Firmware Retraction");
    execAndPrint(printer,
                 "SET_RETRACTION RETRACT_LENGTH=3.0 RETRACT_SPEED=35.0 "
                 "UNRETRACT_SPEED=20.0");
    execAndPrint(printer, "GET_RETRACTION");
    execAndPrint(printer, "G10");                    // Retract
    execAndPrint(printer, "G11");                    // Unretract

    // ── 6. Bed Leveling ────────────────────────────────────────────────
    printSection("6. Bed Leveling");
    // BED_MESH_CALIBRATE schedules its probe pass as a detached task;
    // wait for the completion line.
    execAndPrint(printer, "BED_MESH_CALIBRATE",
                 "Mesh Bed Leveling Complete");
    execAndPrint(printer, "BED_MESH_PROFILE SAVE=my_mesh");
    execAndPrint(printer, "BED_MESH_PROFILE LOAD=my_mesh");
    execAndPrint(printer, "BED_MESH_OFFSET X=2.0 Y=3.0");
    execAndPrint(printer, "BED_MESH_OUTPUT");
    execAndPrint(printer, "BED_MESH_MAP");
    execAndPrint(printer, "BED_MESH_CLEAR");

    // ── 7. G-code State ────────────────────────────────────────────────
    printSection("7. G-code State");
    execAndPrint(printer, "SET_KINEMATIC_POSITION X=10 Y=20 Z=5 "
                          "SET_HOMED=xyz");
    execAndPrint(printer, "SAVE_GCODE_STATE NAME=before_pause");
    execAndPrint(printer, "G1 X50 Y50 Z10 F3000");
    execAndPrint(printer, "RESTORE_GCODE_STATE NAME=before_pause");
    execAndPrint(printer, "SET_GCODE_OFFSET X=1.0 Y=1.0 Z=0.5 ADJUST=1");
    execAndPrint(printer, "SET_GCODE_OFFSET Z=-0.5");

    // ── 8. Exclude Object ──────────────────────────────────────────────
    printSection("8. Exclude Object");
    execAndPrint(printer,
                 "EXCLUDE_OBJECT_DEFINE NAME=part1 "
                 "POLYGON=[[0,0],[50,0],[50,50],[0,50]]");
    execAndPrint(printer,
                 "EXCLUDE_OBJECT_DEFINE NAME=part2 "
                 "POLYGON=[[60,0],[100,0],[100,50],[60,50]]");
    execAndPrint(printer, "EXCLUDE_OBJECT_START NAME=part1");
    execAndPrint(printer, "EXCLUDE_OBJECT NAME=part1");
    execAndPrint(printer, "EXCLUDE_OBJECT_END NAME=part1");
    execAndPrint(printer, "EXCLUDE_OBJECT RESET=1");

    // ── 9. Pin Control ─────────────────────────────────────────────────
    printSection("9. Pin Control");
    execAndPrint(printer, "SET_PIN PIN=my_pin VALUE=1");   // Digital high
    execAndPrint(printer, "SET_PIN PIN=my_pin VALUE=0");   // Digital low
    execAndPrint(printer, "SET_PIN PIN=my_pwm VALUE=192"); // PWM ~75%
    execAndPrint(printer, "SET_PIN PIN=my_pwm VALUE=0");
    execAndPrint(printer, "SET_SERVO SERVO=my_servo ANGLE=90");

    // ── 10. LED Control (SET_LED mux covers all LED objects) ───────────
    printSection("10. LED Control");
    execAndPrint(printer,
                 "SET_LED LED=my_led RED=1.0 GREEN=0.0 BLUE=0.0");
    execAndPrint(printer,
                 "SET_LED LED=status_led RED=0.0 GREEN=1.0 BLUE=0.0 "
                 "INDEX=1");
    execAndPrint(printer,
                 "SET_LED LED=my_dotstar RED=0.0 GREEN=0.0 BLUE=1.0 "
                 "INDEX=1");

    // ── 11. Probe & Calibration ────────────────────────────────────────
    printSection("11. Probe & Calibration");
    execAndPrint(printer, "PROBE");
    execAndPrint(printer,
                 "PROBE_ACCURACY SAMPLES=5 PROBE_SPEED=5.0");
    execAndPrint(printer, "PROBE_CALIBRATE");
    execAndPrint(printer, "Z_OFFSET_APPLY_PROBE");
    execAndPrint(printer, "Z_OFFSET_APPLY_ENDSTOP");
    execAndPrint(printer, "QUERY_PROBE");

    // ── 12. Input Shaper ───────────────────────────────────────────────
    printSection("12. Input Shaper");
    execAndPrint(printer,
                 "SET_INPUT_SHAPER SHAPER_TYPE_X=ei SHAPER_FREQ_X=45.0");
    // TEST_RESONANCES / SHAPER_CALIBRATE need an SPI accelerometer
    // ([resonance_tester] accel_chip=...) — not available on the
    // simulated MCU; covered by tests/klipper shaper tests instead.

    // ── 13. Force Move ─────────────────────────────────────────────────
    printSection("13. Force Move");
    execAndPrint(printer,
                 "FORCE_MOVE STEPPER=stepper_x DISTANCE=10 "
                 "VELOCITY=20 ACCEL=1000");
    execAndPrint(printer, "STEPPER_BUZZ STEPPER=stepper_x");
    execAndPrint(printer,
                 "MANUAL_STEPPER STEPPER=manual_stepper SPEED=10 "
                 "DISTANCE=5");

    // ── 14. Filament Sensor ────────────────────────────────────────────
    printSection("14. Filament Sensor");
    execAndPrint(printer, "QUERY_FILAMENT_SENSOR SENSOR=fs1");
    execAndPrint(printer, "SET_FILAMENT_SENSOR SENSOR=fs1 ENABLE=1");

    // ── 15. Communication ──────────────────────────────────────────────
    printSection("15. Communication");
    execAndPrint(printer, "RESPOND TYPE=echo MSG=Hello_from_Tether");
    execAndPrint(printer, "ECHO MSG=This_is_a_test");
    execAndPrint(printer, "M117 Printing...");       // Set LCD message
    execAndPrint(printer, "M118 Action:pause");      // Send to host

    // ── 16. System ─────────────────────────────────────────────────────
    printSection("16. System");
    execAndPrint(printer, "SAVE_CONFIG");            // Save configuration
    execAndPrint(printer, "STATUS");                 // Report status

    // ── 17. Macros ─────────────────────────────────────────────────────
    printSection("17. Macros");
    execAndPrint(printer, "TEST_MACRO MSG=hello");
    execAndPrint(printer,
                 "SET_GCODE_VARIABLE MACRO=TEST_MACRO VARIABLE=msg "
                 "VALUE=\\\"persisted\\\"");
    execAndPrint(printer, "TEST_MACRO");             // uses variable

    // ── 18. Display ────────────────────────────────────────────────────
    printSection("18. Display");
    execAndPrint(printer, "SET_DISPLAY_TEXT MSG=Preparing...");
    execAndPrint(printer, "M73 P50");                // Set progress 50%

    // ── 19. Advanced ───────────────────────────────────────────────────
    printSection("19. Advanced");
    execAndPrint(printer,
                 "SET_PRESSURE_ADVANCE ADVANCE=0.05 SMOOTH_TIME=0.040");
    execAndPrint(printer,
                 "SET_VELOCITY_LIMIT ACCEL=3000 VELOCITY=200 "
                 "SQUARE_CORNER_VELOCITY=5.0");
    execAndPrint(printer, "SET_IDLE_TIMEOUT TIMEOUT=600");
    execAndPrint(printer,
                 "SET_EXTRUDER_ROTATION_DISTANCE EXTRUDER=extruder "
                 "DISTANCE=22.0");
    execAndPrint(printer, "ACTIVATE_EXTRUDER EXTRUDER=extruder");
    execAndPrint(printer, "SET_SKEW XY=0.123,0.234,0.345");
    execAndPrint(printer,
                 "SET_STEPPER_ENABLE STEPPER=stepper_x ENABLE=1");
    execAndPrint(printer, "SET_STEPPER_ENABLE STEPPER=stepper_x ENABLE=0");
    execAndPrint(printer,
                 "SYNC_EXTRUDER_MOTION EXTRUDER=extruder1 "
                 "MOTION_QUEUE=extruder");
    execAndPrint(printer, "SET_PRINT_STATS_INFO TOTAL_LAYER=100");
    execAndPrint(printer,
                 "SET_TEMPERATURE_FAN_TARGET "
                 "TEMPERATURE_FAN=my_temp_fan TARGET=40");
    execAndPrint(printer,
                 "UPDATE_DELAYED_GCODE ID=dg0 DURATION=60");

    // ── Summary ────────────────────────────────────────────────────────
    printSection("Summary");
    std::printf("All supported G-code command categories executed.\n");
    std::printf("See the file header for commands dropped vs the legacy\n");
    std::printf("facade example (TMC drivers, filament load/unload,\n");
    std::printf("neopixel/dotstar SET_* aliases, calibration helpers).\n");

    std::printf("\nDone\n");
    return 0;
}
