# TetherKlipper examples — ported from Tether/examples (klipper_* targets).
# tether_klipper PUBLIC-links all core Tether components, so examples only
# need the klipper lib plus extras they use directly (kinematics,
# simulation, EtherCAT stack).

# examples/common/ — SimPrinter.hpp (klippy HostInstance + SimulatedMcu
# rig), ParseArgs.hpp, ExampleHelpers.* (argparse/EtherCAT CLI helpers,
# ported from Tether/examples/common).
include_directories(${CMAKE_CURRENT_SOURCE_DIR})

foreach(exe IN ITEMS
        klipper_loopback_demo
        klipper_motion_blocks
        klipper_posdrive_sim
        klipper_clock_sync
        klipper_gpio_pwm
        klipper_master_demo
        klipper_thermal_control
        klipper_multi_mcu
        klipper_gcode_commands
        klipper_bed_leveling
        klipper_moonraker_api
        klipper_printer_objects
        klipper_config_macros
        klipper_parity_runner)
    add_executable(${exe} ${exe}.cpp)
    target_link_libraries(${exe} PRIVATE tether_klipper)
endforeach()

# gcode_motion_export exercises the klippy G-code parser bridge
# (attachParsedCommands) plus the Klipper SCV execution model — it lives
# here because the bridge is part of tether_klipper.
add_executable(gcode_motion_export gcode_motion_export.cpp)
target_link_libraries(gcode_motion_export PRIVATE tether_klipper)

add_executable(klipper_delta_kinematics klipper_delta_kinematics.cpp)
target_link_libraries(klipper_delta_kinematics PRIVATE
    ${TETHER_KLIPPER_KINEMATICS} tether_klipper)

# posdrive bridge needs the EtherCAT stack + AS715N drives.
if(TETHER_KLIPPER_EC_DEPS)
    add_executable(klipper_posdrive_bridge klipper_posdrive_bridge.cpp common/ExampleHelpers.cpp)
    target_link_libraries(klipper_posdrive_bridge PRIVATE
        tether_klipper ${TETHER_KLIPPER_EC_DEPS})
endif()

# HTTP examples need the optional HTTP component.
if(TARGET tether_klipper_http_shared OR TARGET tether_klipper_http_static)
    add_executable(klipper_http klipper_http.cpp)
    target_link_libraries(klipper_http PRIVATE
        tether_klipper_http tether_klipper ${TETHER_KLIPPER_SIMULATION})

    add_executable(matrix_teststand_host matrix_teststand_host.cpp WebUiHelpers.cpp)
    target_link_libraries(matrix_teststand_host PRIVATE
        tether_klipper_http tether_klipper)
endif()
