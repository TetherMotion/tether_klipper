/**
 * @file klipper_klippy_instance.cpp
 * @brief Example: full host2 printer integration demo.
 *
 * @details
 * Demonstrates a complete host2 printer running against the simulated
 * MCU (device::SimulatedMcu + host::HostInstance via SimPrinter):
 *   1. A printer.cfg with heaters (extruder + bed), a fan, and a probe.
 *   2. Host2 loads the config and brings the printer to klippy:ready.
 *   3. G-code execution: G28 home, G1 move, M104/M140 set temps,
 *      M106 fan, M109 wait-for-temp.
 *   4. Printer object status queries (the same objects Moonraker sees).
 *
 * Heater sensors are [temperature_host] devices reading files under the
 * SimPrinter temp dir; SimPrinter::bindHeater drives a first-order
 * thermal model so M109/M190 complete in real time.
 */

#include "common/SimPrinter.hpp"

#include <cstdio>

using namespace Tether::Examples;

int main() {
    // 1. printer.cfg: cartesian base + heaters + fan + probe.  Heater
    // sensors are host-side temperature_host files; @SIM_TEMP@ expands
    // to SimPrinter's private temp dir.
    const std::string config = simBaseConfig() +
        "\n[extruder]\n"
        "heater_pin = mcu:PB0\n"
        "sensor_type = temperature_host\n"
        "sensor_path = @SIM_TEMP@/extruder\n"
        "nozzle_diameter = 0.4\n"
        "filament_diameter = 1.75\n"
        "min_temp = 0\n"
        "max_temp = 250\n"
        "control = pid\n"
        "pid_Kp = 26.0\n"
        "pid_Ki = 1.8\n"
        "pid_Kd = 90.0\n"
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
        "x_offset = 0\n"
        "y_offset = 0\n"
        "z_offset = 2.0\n"
        "speed = 50\n"
        "lift_speed = 50\n";

    SimPrinter::Options opts;
    opts.heaterTauSeconds = 3.0;  // brisk simulated heaters
    SimPrinter printer(config, opts);
    printer.bindHeater("extruder", "extruder");
    printer.bindHeater("heater_bed", "bed");

    // 2. Connect: config load, MCU identify/config, klippy:ready.
    std::printf("Starting simulated printer...\n");
    printer.start();
    std::printf("Printer is ready (config: %s)\n\n",
                printer.configPath().c_str());

    // 3. Execute G-code commands.
    std::printf("Executing G-code commands...\n");
    printer.execAndPrint("G28");                    // Home all axes
    printer.execAndPrint("G1 X50 Y50 F3000");       // Move to (50,50)
    printer.execAndPrint("M104 S200");              // Set extruder target
    printer.execAndPrint("M140 S60");               // Set bed target
    printer.execAndPrint("M106 S128");              // Fan at ~50%
    printer.execAndPrint("M109 S200");              // Wait for extruder temp

    // 4. Query printer state via the host2 object model.
    std::printf("\nPrinter object status:\n");
    for (const char* name :
         {"toolhead", "extruder", "heater_bed", "fan", "probe",
          "gcode_move", "print_stats"}) {
        if (auto obj = printer.printer().lookupObject(name, nullptr))
            printStatusObject(name, *obj,
                              printer.instance().reactor().monotonic());
    }

    std::printf("\nDone\n");
    return 0;
}
