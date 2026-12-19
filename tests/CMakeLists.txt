cmake_minimum_required(VERSION 3.24)

# GoogleTest (same pin as Tether's suite)
include(FetchContent)
FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG v1.14.0
)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

# Test binaries land in <build>/bin/tests (tether_module_setup convention).
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin/tests)

function(add_klipper_test name)
    cmake_parse_arguments(ARG "" "TIMEOUT" "SOURCES;LIBRARIES;DEFINITIONS" ${ARGN})
    add_executable(${name} ${ARG_SOURCES})
    target_link_libraries(${name} PRIVATE
        ${ARG_LIBRARIES}
        GTest::gtest GTest::gtest_main GTest::gmock GTest::gmock_main)
    if(ARG_DEFINITIONS)
        target_compile_definitions(${name} PRIVATE ${ARG_DEFINITIONS})
    endif()
    target_include_directories(${name} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/klipper
        ${CMAKE_CURRENT_SOURCE_DIR}/modbus
        ${CMAKE_CURRENT_SOURCE_DIR}/../examples/common)
    include(GoogleTest)
    gtest_discover_tests(${name} PROPERTIES TIMEOUT ${ARG_TIMEOUT})
endfunction()

set(KLIPPER_TEST_LIBS
    tether_klipper ${TETHER_KLIPPER_CORE_DEPS} ${TETHER_KLIPPER_SIMULATION}
    Threads::Threads)

if(TETHER_KLIPPER_BUILD_TESTS)
    file(GLOB KLIPPER_TEST_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/klipper/*.cpp")
    if(NOT TETHER_KLIPPER_JSON)
        list(FILTER KLIPPER_TEST_SOURCES EXCLUDE REGEX
            "test_klipper_(dict|config_ext|error_paths)\\.cpp$")
    endif()
    set(_klipper_test_defs "TETHER_ENABLE_KLIPPER=1")
    if(TETHER_ENABLE_PRESSURE_ADVANCE)
        list(APPEND _klipper_test_defs "TETHER_ENABLE_PRESSURE_ADVANCE=1")
    endif()

    # Same per-domain split as the Tether monorepo suite: an edit rebuilds
    # only the affected quarter. Unmatched sources fall through to "core".
    set(_klipper_test_groups
        "host2:.*/test_klipper_host2_.*\\.cpp$"
        "motion:.*/test_klipper_(stepcompress|steppersync|itersolve|ir_motion|trapq|move_algebra|step_scheduler|steppers_rails|motion_dispatcher|motion_e2e|motion_ext|motion_translator|toolhead|extruder|gcode_move|gcode_executor|cnc_gcodes|homing|thermal|thermal_integration|heater_modules|temperature_probe|shaper_calibrate|tmc_advanced|tmc_host2|calibration|autotuning_bridge|posdrive|rotary_delta|polar_winch)\\.cpp$"
        "features:.*/test_klipper_(e1_endpoints|e2_features|e3_features|e4_wiring|e2e|e2e_ext|tier_b|tier_cd|tier_features|advanced|advanced_probes|audit_fixes|reliability|reliability_ext|led|display|tsl1401cl|can_hal|service_backend|uds|peripherals|filesystem|klippy_host|instance_motion|megaplan|extrusion_compensation|export_command_parser|test_gcode_export_move_parity|multi_mcu_sync|fake_helpers|test_helpers)\\.cpp$"
    )
    set(_klipper_remaining ${KLIPPER_TEST_SOURCES})
    set(_klipper_test_targets "")
    foreach(_group IN LISTS _klipper_test_groups)
        string(REGEX REPLACE ":.*$" "" _group_name "${_group}")
        string(REGEX REPLACE "^[^:]*:" "" _group_regex "${_group}")
        set(_group_sources ${_klipper_remaining})
        list(FILTER _group_sources INCLUDE REGEX "${_group_regex}")
        if(_group_sources)
            list(REMOVE_ITEM _klipper_remaining ${_group_sources})
            add_klipper_test(tether_klipper_${_group_name}_tests
                SOURCES ${_group_sources}
                LIBRARIES ${KLIPPER_TEST_LIBS}
                DEFINITIONS ${_klipper_test_defs}
                TIMEOUT 120)
            list(APPEND _klipper_test_targets tether_klipper_${_group_name}_tests)
        endif()
    endforeach()
    if(_klipper_remaining)
        add_klipper_test(tether_klipper_core_tests
            SOURCES ${_klipper_remaining}
            LIBRARIES ${KLIPPER_TEST_LIBS}
            DEFINITIONS ${_klipper_test_defs}
            TIMEOUT 120)
        list(APPEND _klipper_test_targets tether_klipper_core_tests)
    endif()
    add_custom_target(tether_klipper_tests DEPENDS ${_klipper_test_targets})
endif()

# HTTP component tests.
if(TETHER_KLIPPER_HTTP)
    file(GLOB KLIPPER_HTTP_TEST_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/klipper/http/*.cpp")
    add_klipper_test(tether_klipper_http_tests
        SOURCES ${KLIPPER_HTTP_TEST_SOURCES}
        LIBRARIES tether_klipper_http tether_klipper ${TETHER_KLIPPER_CORE_DEPS}
            ${TETHER_KLIPPER_SIMULATION} Threads::Threads
        DEFINITIONS "TETHER_ENABLE_KLIPPER=1;TETHER_ENABLE_KLIPPER_HTTP=1"
        TIMEOUT 120)
endif()

# Klipper↔Modbus bridge test — needs tether_modbus exported by Tether.
if(TARGET Tether::tether_modbus_shared OR TARGET Tether::tether_modbus_static)
    tether_pick_variant(tether_modbus TETHER_KLIPPER_MODBUS)
    add_klipper_test(tether_klipper_modbus_tests
        SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/modbus/test_klp.cpp
        LIBRARIES tether_klipper ${TETHER_KLIPPER_MODBUS} ${TETHER_KLIPPER_CORE_DEPS}
            Threads::Threads
        DEFINITIONS "TETHER_ENABLE_KLIPPER=1;TETHER_MODBUS_KLIPPER=1"
        TIMEOUT 120)
endif()
