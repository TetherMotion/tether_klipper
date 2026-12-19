/**
 * @file klipper_bed_leveling.cpp
 * @brief Example: bed leveling workflows (bed mesh, screws tilt, Z tilt, QGL).
 *
 * @details
 * This example demonstrates the complete bed leveling workflow using
 * Tether's Klipper compatibility layer (master HostInstance +
 * device::SimulatedMcu via SimPrinter):
 *
 *   1. Set up a printer with probe and heaters
 *   2. BED_MESH_CALIBRATE  -  probe the bed and build a mesh
 *   3. BED_MESH_PROFILE  -  save and load mesh profiles
 *   4. BED_MESH_OFFSET  -  apply XY offsets to the mesh
 *   5. BED_MESH_MAP  -  output the mesh as a map
 *   6. BED_MESH_CLEAR  -  clear the mesh
 *   7. SCREWS_TILT_CALCULATE  -  calculate bed screw turns
 *   8. Z_TILT_ADJUST  -  adjust Z tilt on multi-Z-axis printers
 *   9. QUAD_GANTRY_LEVEL  -  level a gantry at 4 points
 *  10. BED_SCREWS_ADJUST  -  manually adjust bed screws
 *  11. PROBE_ACCURACY  -  test probe repeatability
 *  12. PROBE_CALIBRATE  -  calibrate the probe Z offset
 *  13. SET_GCODE_OFFSET  -  apply a temporary Z offset
 *  14. Save and restore state for pause/resume
 *
 * The config runs four Z steppers (stepper_z + z1/z2/z3 slaves) so both
 * z_tilt and quad_gantry_level have the multi-Z geometry they require.
 * DELTA_CALIBRATE is not shown: it requires delta kinematics.
 *
 * This example is particularly useful for understanding how the bed
 * leveling commands interact and how to build a complete leveling workflow.
 */

#include "common/SimPrinter.hpp"

#include <cstdio>
#include <string>

using namespace Tether::Examples;

static void printSection(const char* title) {
    std::printf("\n--- %s ---\n\n", title);
}

int main() {
    // printer.cfg: cartesian base + probe + bed heater + four Z
    // steppers (z_tilt needs z_positions per stepper, quad_gantry_level
    // needs exactly four).  Probe points stay inside the 200 mm bed.
    const std::string config =
        simConfigHeader() +
        simStepperSection('x', 0) +
        simStepperSection('y', 2) +
        // Deep position_min so the ~30 probe descends never run dry.
        simStepperSection('z', 4, "-60") +
        simZSlaveSection("stepper_z1", "PA0", "PA1") +
        simZSlaveSection("stepper_z2", "PA2", "PA3") +
        simZSlaveSection("stepper_z3", "PA4", "PA5") +
        "\n[probe]\n"
        "pin = mcu:PC15\n"
        "x_offset = 1.0\n"
        "y_offset = -1.0\n"
        "z_offset = 2.0\n"
        "speed = 50\n"
        "lift_speed = 50\n"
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
        "\n[bed_mesh]\n"
        "probe_count = 3,3\n"
        "mesh_min = 20,20\n"
        "mesh_max = 180,180\n"
        "\n[bed_screws]\n"
        "screw1 = 40,40\n"
        "screw2 = 160,40\n"
        "screw3 = 40,160\n"
        "probe_height = 1\n"
        "horizontal_move_z = 5\n"
        "\n[screws_tilt_adjust]\n"
        "screw1 = 60,60\n"
        "screw2 = 140,60\n"
        "screw3 = 60,140\n"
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
        "\t40,160\n";

    SimPrinter::Options opts;
    opts.heaterTauSeconds = 3.0;
    SimPrinter printer(config, opts);
    printer.bindHeater("heater_bed", "bed");
    // The emulated endstop/probe trigger fires after a fixed step count
    // of travel (same value the master leveling tests use).
    printer.sim().emu().defaultTriggerSteps = 800;

    std::printf("Tether Klipper Bed Leveling Workflow\n");
    std::printf("======================================\n");

    // ── 1. Connect + home ──────────────────────────────────────────────
    printSection("1. Connect and Homing");
    printer.start();
    std::printf("Printer is ready (config: %s)\n",
                printer.configPath().c_str());
    printer.execAndPrint("G28");                    // Home all axes
    printer.execAndPrint("M114");                   // Check position

    // ── 2. Heat the bed for accurate probing ───────────────────────────
    printSection("2. Heat Bed");
    printer.execAndPrint("M140 S60");               // Set bed to 60C
    printer.execAndPrint("M190 S60");               // Wait for bed temp

    // ── 3. Probe accuracy test ─────────────────────────────────────────
    printSection("3. Probe Accuracy Test");
    printer.execAndPrint("PROBE_ACCURACY SAMPLES=10 PROBE_SPEED=5.0");
    printer.execAndPrint("QUERY_PROBE");            // Check probe state

    // ── 4. Bed mesh calibration ────────────────────────────────────────
    printSection("4. Bed Mesh Calibration");
    // BED_MESH_CALIBRATE schedules its probe pass as a detached task;
    // wait for the completion line.
    printer.execAndPrint("BED_MESH_CALIBRATE",
                         "Mesh Bed Leveling Complete");
    printer.execAndPrint("BED_MESH_OUTPUT");        // Print mesh data
    printer.execAndPrint("BED_MESH_MAP");           // Output mesh map

    // ── 5. Save and load mesh profiles ─────────────────────────────────
    printSection("5. Mesh Profile Management");
    printer.execAndPrint("BED_MESH_PROFILE SAVE=pla_60c");   // Save profile
    printer.execAndPrint("BED_MESH_CLEAR");                  // Clear mesh
    printer.execAndPrint("BED_MESH_PROFILE LOAD=pla_60c");   // Load profile

    // ── 6. Apply mesh offset ───────────────────────────────────────────
    printSection("6. Mesh Offset");
    printer.execAndPrint("BED_MESH_OFFSET X=2.5 Y=3.0");    // Apply offset
    printer.execAndPrint("BED_MESH_OFFSET X=-1.0 Y=0.0");   // Adjust offset

    // ── 7. Screws tilt calculate ───────────────────────────────────────
    printSection("7. Screws Tilt Calculate");
    printer.execAndPrint("SCREWS_TILT_CALCULATE",
                         "(base)");

    // ── 8. Z tilt adjust (four Z steppers) ─────────────────────────────
    printSection("8. Z Tilt Adjust");
    printer.execAndPrint("Z_TILT_ADJUST", "Z adjustments");

    // ── 9. Quad gantry level ───────────────────────────────────────────
    printSection("9. Quad Gantry Level");
    printer.execAndPrint("QUAD_GANTRY_LEVEL", "Z adjustments");

    // ── 10. Bed screws manual adjust ───────────────────────────────────
    printSection("10. Bed Screws Adjust");
    printer.execAndPrint("BED_SCREWS_ADJUST");      // Interactive tool
    for (int i = 0; i < 3; ++i)
        printer.execAndPrint("ACCEPT");             // Accept each screw

    // ── 11. Probe calibration ──────────────────────────────────────────
    printSection("11. Probe Calibration");
    printer.execAndPrint("PROBE_CALIBRATE");        // Calibrate probe Z
    printer.execAndPrint("Z_OFFSET_APPLY_PROBE");   // Apply the offset
    printer.execAndPrint("Z_OFFSET_APPLY_ENDSTOP"); // Apply to endstop

    // ── 12. G-code offset for first layer ──────────────────────────────
    printSection("12. G-code Offset (First Layer Adjustment)");
    printer.execAndPrint("SET_GCODE_OFFSET Z=0.05 ADJUST=1");  // +0.05mm
    printer.execAndPrint("SET_GCODE_OFFSET Z=-0.02 ADJUST=1"); // Adjust down

    // ── 13. Save state for pause/resume ────────────────────────────────
    printSection("13. State Save/Restore for Pause/Resume");
    printer.execAndPrint("SAVE_GCODE_STATE NAME=printing_state");
    printer.execAndPrint("SET_GCODE_OFFSET Z=0.1 ADJUST=1");  // Z hop
    printer.execAndPrint("G1 Z10 F3000");                     // Lift Z
    printer.execAndPrint("G1 X0 Y0 F6000");                   // Park head
    // ... pause activity would happen here ...
    printer.execAndPrint("RESTORE_GCODE_STATE NAME=printing_state");

    // ── 14. Save config ────────────────────────────────────────────────
    printSection("14. Save Configuration");
    printer.execAndPrint("SAVE_CONFIG");            // Save calibration

    // ── Summary ────────────────────────────────────────────────────────
    printSection("Summary");
    std::printf("Bed leveling workflow completed.\n");
    std::printf("Commands demonstrated:\n");
    std::printf("  - BED_MESH_CALIBRATE/OUTPUT/MAP/CLEAR/PROFILE/OFFSET\n");
    std::printf("  - SCREWS_TILT_CALCULATE, Z_TILT_ADJUST,"
                " QUAD_GANTRY_LEVEL\n");
    std::printf("  - BED_SCREWS_ADJUST, PROBE_ACCURACY, PROBE_CALIBRATE\n");
    std::printf("  - Z_OFFSET_APPLY_PROBE/ENDSTOP\n");
    std::printf("  - SET_GCODE_OFFSET, SAVE/RESTORE_GCODE_STATE\n");
    std::printf("  - SAVE_CONFIG\n");

    std::printf("\nDone\n");
    return 0;
}
