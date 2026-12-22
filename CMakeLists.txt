# TetherKlipper — Klipper protocol implementation for the Tether motion
# kernel, extracted from the Tether monorepo.
#
# Two roles:
#   - klippy (host): connects to a device, downloads the data dictionary,
#     syncs the clock, dispatches commands; translates Tether MotionPlans
#     into queue_step sequences. Includes the master klippy-in-C++ module
#     set (HostInstance, Reactor, Printer, kinematics, module drivers).
#   - device: serves the data dictionary, processes commands, executes
#     motion via Tether's motion subsystem.
#
# Consumes Tether via find_package(Tether) — see the bootstrap below and
# cmake/TetherModule.cmake in the Tether repo for the helper contract.

cmake_minimum_required(VERSION 3.24)
project(tether_klipper VERSION 0.1.0 LANGUAGES CXX)

# --- Tether dependency (REQUIRED — this module cannot build without it) --------
# Resolution order: -DTether_DIR / CMake cache > $TETHER_DIR env >
# ../Tether/build (sibling build tree) > installed package via
# CMAKE_PREFIX_PATH / default prefixes.
if(NOT Tether_DIR)
    foreach(_d IN ITEMS "$ENV{TETHER_DIR}"
                         "${CMAKE_CURRENT_SOURCE_DIR}/../Tether/build")
        if(EXISTS "${_d}/TetherConfig.cmake")
            set(Tether_DIR "${_d}")
        endif()
    endforeach()
endif()
find_package(Tether REQUIRED)
find_package(Threads REQUIRED)

# TetherModule.cmake helpers — prefer the sibling Tether *source* copy
# (works even before Tether is configured); fall back to the package copy
# (${Tether_DIR}/TetherModule.cmake exists in both build-tree and install
# layouts).
set(_tether_module_cmake "${CMAKE_CURRENT_SOURCE_DIR}/../Tether/cmake/TetherModule.cmake")
if(NOT EXISTS "${_tether_module_cmake}")
    set(_tether_module_cmake "${Tether_DIR}/TetherModule.cmake")
endif()
include("${_tether_module_cmake}")
tether_module_setup()

include(GNUInstallDirs)

# --- Options ------------------------------------------------------------------
option(TETHER_KLIPPER_BUILD_SHARED "Build tether_klipper shared library" ON)
option(TETHER_KLIPPER_BUILD_STATIC "Build tether_klipper static library" OFF)
option(TETHER_KLIPPER_CAN      "Enable Klipper CAN transport (SocketCAN)" OFF)
option(TETHER_KLIPPER_JSON     "Enable Glaze-based JSON I/O" ON)
option(TETHER_KLIPPER_HTTP     "Build native HTTP/WebSocket server (Mainsail/Fluidd, requires Drogon)" ON)
option(TETHER_ENABLE_PRESSURE_ADVANCE
    "Enable pressure advance for extruders (compile-time; runtime opt-in)" ON)
option(TETHER_KLIPPER_BUILD_TESTS    "Build the klipper test suite" ON)
option(TETHER_KLIPPER_BUILD_EXAMPLES "Build the klipper examples" ON)
option(TETHER_KLIPPER_PYTHON         "Build the _klipper Python bindings" OFF)

# --- Tether components ---------------------------------------------------------
# Components linked PUBLIC by tether_klipper (shared preferred, static
# fallback — same convention as Tether's own aliases).
tether_pick_variants(TETHER_KLIPPER_CORE_DEPS
    tether_common tether_motion_planner tether_io_protocol
    tether_autotuning tether_controls tether_gcode
    tether_identification tether_export)

# kinematics is a header-only INTERFACE library (no _shared/_static pair).
set(TETHER_KLIPPER_KINEMATICS "")
if(TARGET Tether::tether_kinematics)
    set(TETHER_KLIPPER_KINEMATICS Tether::tether_kinematics)
endif()

# hal is needed by the CAN transport only.
if(TETHER_KLIPPER_CAN)
    tether_pick_variant(tether_hal TETHER_KLIPPER_HAL)
endif()

# simulation is used by tests/examples only.
set(TETHER_KLIPPER_SIMULATION "")
if(TARGET Tether::tether_simulation_shared OR TARGET Tether::tether_simulation_static)
    tether_pick_variant(tether_simulation TETHER_KLIPPER_SIMULATION)
endif()

# EtherCAT stack for the posdrive bridge example.
set(TETHER_KLIPPER_EC_DEPS "")
foreach(_b IN ITEMS tether_ethercat_master tether_cia_profiles
                  tether_device_drivers tether_ethercat_common)
    if(TARGET Tether::${_b}_shared OR TARGET Tether::${_b}_static)
        tether_pick_variant(${_b} _one)
        list(APPEND TETHER_KLIPPER_EC_DEPS ${_one})
    endif()
endforeach()
set(TETHER_KLIPPER_HAL_FOR_EX "")
if(TARGET Tether::tether_hal_shared OR TARGET Tether::tether_hal_static)
    tether_pick_variant(tether_hal TETHER_KLIPPER_HAL_FOR_EX)
    list(APPEND TETHER_KLIPPER_EC_DEPS ${TETHER_KLIPPER_HAL_FOR_EX})
endif()

# --- Jinja2Cpp (private dependency of the master template layer) ---------------
# Compiled from the pinned submodule instead of add_subdirectory(): upstream's
# dependency modes either FetchContent all of Boost or rely on Boost package
# targets absent from Debian/Ubuntu packaging. Uses system Boost/RapidJSON.
set(JINJA2CPP_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/dependencies/jinja2cpp"
    CACHE PATH "Jinja2Cpp source tree")
foreach(_f IN ITEMS
        "${JINJA2CPP_ROOT}/include/jinja2cpp/template.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/dependencies/expected-lite/include/nonstd/expected.hpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/dependencies/variant-lite/include/nonstd/variant.hpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/dependencies/optional-lite/include/nonstd/optional.hpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/dependencies/string-view-lite/include/nonstd/string_view.hpp")
    if(NOT EXISTS "${_f}")
        message(FATAL_ERROR
            "Missing ${_f} — run: git submodule update --init --recursive")
    endif()
endforeach()

file(GLOB_RECURSE JINJA2CPP_SOURCES CONFIGURE_DEPENDS
    "${JINJA2CPP_ROOT}/src/*.cpp")
# The Boost.JSON binding is unused (RapidJSON binding) and would require
# Boost.JSON linkage.
list(FILTER JINJA2CPP_SOURCES EXCLUDE REGEX "binding/boost_json_serializer\\.cpp$")

find_package(Boost 1.70 CONFIG REQUIRED COMPONENTS filesystem)
# RapidJSON is header-only — prefer the pinned submodule, fall back to a
# system/cached install.
set(RAPIDJSON_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/dependencies/rapidjson"
    CACHE PATH "RapidJSON source tree")
if(EXISTS "${RAPIDJSON_ROOT}/include/rapidjson/document.h")
    set(RAPIDJSON_INCLUDE_DIR "${RAPIDJSON_ROOT}/include")
else()
    find_path(RAPIDJSON_INCLUDE_DIR NAMES rapidjson/document.h REQUIRED)
endif()

# jinja2cpp was written against fmt 10.x; <fmt/*> headers are needed
# regardless (it includes them directly). When native <format>/<print>
# are missing we use the pinned fmt submodule header-only plus the same
# std-shim mechanism Tether uses (cmake/shim/, copied from
# Tether/include/tether/fmt_shim). On fully-native toolchains a system
# fmt package is used instead.
include(CheckCXXSourceCompiles)
set(_kcxx23 "-std=c++23")
set(CMAKE_REQUIRED_FLAGS "${_kcxx23}")
check_cxx_source_compiles("#include <format>
int main() { auto s = std::format(\"{}\", 42); return (int)s.size(); }"
    TETHER_KLIPPER_NATIVE_STD_FORMAT)
check_cxx_source_compiles("#include <print>
int main() { std::print(\"{}\", 42); }
" TETHER_KLIPPER_NATIVE_STD_PRINT)
set(CMAKE_REQUIRED_FLAGS "")

if(NOT TETHER_KLIPPER_NATIVE_STD_FORMAT OR NOT TETHER_KLIPPER_NATIVE_STD_PRINT)
    set(FMT_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/dependencies/fmt"
        CACHE PATH "fmt source tree")
    if(NOT EXISTS "${FMT_ROOT}/include/fmt/format.h")
        message(FATAL_ERROR
            "dependencies/fmt submodule missing — "
            "run: git submodule update --init dependencies/fmt")
    endif()
    add_compile_definitions(FMT_HEADER_ONLY)
    include_directories("${FMT_ROOT}/include")
    if(NOT TETHER_KLIPPER_NATIVE_STD_FORMAT)
        include_directories(BEFORE "${CMAKE_CURRENT_SOURCE_DIR}/cmake/shim/format_shim")
    endif()
    if(NOT TETHER_KLIPPER_NATIVE_STD_PRINT)
        include_directories(BEFORE "${CMAKE_CURRENT_SOURCE_DIR}/cmake/shim/print_shim")
    endif()
    set(JINJA2CPP_FMT_LIB "")
else()
    find_package(fmt 8 CONFIG REQUIRED)
    set(JINJA2CPP_FMT_LIB fmt::fmt)
endif()

# Vendored header-only deps that Tether's public headers (and klipper
# sources/examples) include directly. Tether exposes these via
# directory-scoped include_directories, which does not propagate through
# the installed package — mirror the same pins here.
set(EIGEN_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/dependencies/eigen")
if(EXISTS "${EIGEN_ROOT}/Eigen/Dense")
    include_directories("${EIGEN_ROOT}")
else()
    find_path(EIGEN3_INCLUDE_DIR NAMES Eigen/Dense REQUIRED)
    include_directories("${EIGEN3_INCLUDE_DIR}")
endif()
set(MAGIC_ENUM_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/dependencies/magic_enum")
if(EXISTS "${MAGIC_ENUM_ROOT}/include/magic_enum/magic_enum.hpp")
    include_directories("${MAGIC_ENUM_ROOT}/include")
else()
    find_path(MAGIC_ENUM_INCLUDE_DIR NAMES magic_enum/magic_enum.hpp REQUIRED)
    include_directories("${MAGIC_ENUM_INCLUDE_DIR}")
endif()
set(ARGPARSE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/dependencies/argparse")
if(EXISTS "${ARGPARSE_ROOT}/include/argparse/argparse.hpp")
    include_directories("${ARGPARSE_ROOT}/include")
endif()
set(ATOMIC_QUEUE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/dependencies/atomic_queue")
if(EXISTS "${ATOMIC_QUEUE_ROOT}/include/atomic_queue/atomic_queue.h")
    include_directories("${ATOMIC_QUEUE_ROOT}/include")
endif()
if(TETHER_KLIPPER_JSON AND EXISTS "${GLAZE_ROOT}/include/glaze/glaze.hpp")
    # Tether io headers may pull glaze under TETHER_IO_HAS_GLAZE; keep the
    # include path global so transitive includes resolve.
    include_directories("${GLAZE_ROOT}/include")
endif()

add_library(tether_jinja2cpp STATIC ${JINJA2CPP_SOURCES})
target_include_directories(tether_jinja2cpp
    PUBLIC
        "$<BUILD_INTERFACE:${JINJA2CPP_ROOT}/include>"
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/dependencies/expected-lite/include>"
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/dependencies/variant-lite/include>"
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/dependencies/optional-lite/include>"
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/dependencies/string-view-lite/include>"
    PRIVATE
        "${JINJA2CPP_ROOT}/src"
        "${RAPIDJSON_INCLUDE_DIR}")
target_compile_definitions(tether_jinja2cpp
    PUBLIC
        nsel_CONFIG_SELECT_EXPECTED=nsel_EXPECTED_NONSTD
        variant_CONFIG_SELECT_VARIANT=variant_VARIANT_NONSTD
        optional_CONFIG_SELECT_OPTIONAL=optional_OPTIONAL_NONSTD
        nssv_CONFIG_SELECT_STRING_VIEW=nssv_STRING_VIEW_STD)
target_compile_features(tether_jinja2cpp PRIVATE cxx_std_17)
target_link_libraries(tether_jinja2cpp PUBLIC Boost::filesystem Boost::headers
    PRIVATE ${JINJA2CPP_FMT_LIB})
set_target_properties(tether_jinja2cpp PROPERTIES
    CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON
    CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN ON
    POSITION_INDEPENDENT_CODE ON)

# --- Glaze (JSON I/O, shared with the HTTP component) -------------------------
set(GLAZE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/dependencies/glaze"
    CACHE PATH "Glaze source tree")
if(TETHER_KLIPPER_JSON)
    if(NOT EXISTS "${GLAZE_ROOT}/include/glaze/glaze.hpp")
        message(FATAL_ERROR
            "dependencies/glaze submodule missing — "
            "run: git submodule update --init dependencies/glaze")
    endif()
endif()

# --- Drogon (HTTP component) ---------------------------------------------------
set(TETHER_KLIPPER_DROGON "")
if(TETHER_KLIPPER_HTTP)
    # Debian's Drogon package hard-requires find modules for optional deps
    # (SQLite3, MySQL, …) that aren't installed — same stubs Tether ships.
    list(PREPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake/drogon_compat")
    find_package(Drogon QUIET)
    if(Drogon_FOUND)
        set(TETHER_KLIPPER_DROGON Drogon::Drogon)
    else()
        message(STATUS "Drogon not found; disabling tether_klipper_http "
                       "(install libdrogon-dev or -DTETHER_KLIPPER_HTTP=OFF)")
        set(TETHER_KLIPPER_HTTP OFF)
    endif()
endif()

# --- tether_klipper ------------------------------------------------------------
file(GLOB_RECURSE KLIPPER_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/src/klipper/protocol/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/klipper/transport/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/klipper/reliability/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/klipper/objects/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/klipper/motion/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/klipper/oracle/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/klipper/klippy/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/klipper/device/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/klipper/host/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/klipper/host/*/*.cpp"
)

if(TETHER_KLIPPER_CAN)
    # SocketCAN HAL (LinuxCan.cpp) lives next to the CAN transport; the
    # pair is gated together. LinuxCan.cpp needs linux/can.h — drop it
    # on non-Linux hosts.
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        # already covered by the transport/*.cpp glob
    else()
        list(FILTER KLIPPER_SOURCES EXCLUDE REGEX "LinuxCan\\.cpp$")
    endif()
else()
    list(FILTER KLIPPER_SOURCES EXCLUDE REGEX "CanTransport\\.cpp$")
    list(FILTER KLIPPER_SOURCES EXCLUDE REGEX "LinuxCan\\.cpp$")
endif()

# JSON serialisation source is optional (glaze).
list(FILTER KLIPPER_SOURCES EXCLUDE REGEX "DataDictionaryJson\\.cpp$")
if(TETHER_KLIPPER_JSON)
    list(APPEND KLIPPER_SOURCES
        "${CMAKE_CURRENT_SOURCE_DIR}/src/klipper/protocol/DataDictionaryJson.cpp")
endif()

set(KLIPPER_SOURCES_FILTERED "")
foreach(_src IN LISTS KLIPPER_SOURCES)
    if(EXISTS "${_src}")
        list(APPEND KLIPPER_SOURCES_FILTERED "${_src}")
    endif()
endforeach()

set(_klipper_variants "")
if(TETHER_KLIPPER_BUILD_SHARED)
    add_library(tether_klipper_shared SHARED ${KLIPPER_SOURCES_FILTERED})
    list(APPEND _klipper_variants tether_klipper_shared)
endif()
if(TETHER_KLIPPER_BUILD_STATIC)
    add_library(tether_klipper_static STATIC ${KLIPPER_SOURCES_FILTERED})
    list(APPEND _klipper_variants tether_klipper_static)
endif()

foreach(_tgt IN LISTS _klipper_variants)
    target_include_directories(${_tgt}
        PUBLIC
            $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
            $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/tether>
        PRIVATE
            $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/tether/klipper>)

    target_compile_features(${_tgt} PRIVATE cxx_std_23)
    target_compile_definitions(${_tgt} PUBLIC TETHER_ENABLE_KLIPPER=1)

    if(TETHER_ENABLE_PRESSURE_ADVANCE)
        target_compile_definitions(${_tgt} PUBLIC TETHER_ENABLE_PRESSURE_ADVANCE=1)
    endif()

    # zlib: real klippy requires zlib-compressed identify data.
    find_package(ZLIB)
    if(ZLIB_FOUND)
        target_link_libraries(${_tgt} PRIVATE ZLIB::ZLIB)
        target_compile_definitions(${_tgt} PRIVATE TETHER_KLIPPER_HAS_ZLIB=1)
    else()
        message(WARNING "zlib not found: dictionary will not be compatible "
                        "with real klippy hosts")
    endif()

    # libusb-1.0 for the rpi_usb MCU restart method (optional).
    find_package(PkgConfig QUIET)
    if(PkgConfig_FOUND)
        pkg_check_modules(LIBUSB1 QUIET libusb-1.0)
    endif()
    if(LIBUSB1_FOUND)
        target_include_directories(${_tgt} PRIVATE ${LIBUSB1_INCLUDE_DIRS})
        target_link_libraries(${_tgt} PRIVATE ${LIBUSB1_LIBRARIES})
        target_compile_definitions(${_tgt} PRIVATE TETHER_HAVE_LIBUSB=1)
    endif()

    if(TETHER_KLIPPER_JSON)
        target_include_directories(${_tgt} PRIVATE "${GLAZE_ROOT}/include")
        target_compile_definitions(${_tgt} PRIVATE TETHER_ENABLE_KLIPPER_JSON=1)
    endif()

    target_link_libraries(${_tgt} PUBLIC
        ${TETHER_KLIPPER_CORE_DEPS} ${TETHER_KLIPPER_KINEMATICS})
    if(TETHER_KLIPPER_CAN)
        if(TETHER_KLIPPER_HAL)
            target_link_libraries(${_tgt} PUBLIC ${TETHER_KLIPPER_HAL})
        endif()
        target_compile_definitions(${_tgt} PUBLIC TETHER_KLIPPER_CAN=1)
        find_package(Threads REQUIRED)
        target_link_libraries(${_tgt} PRIVATE Threads::Threads)
    endif()
    target_link_libraries(${_tgt} PRIVATE tether_jinja2cpp Threads::Threads)
    target_compile_definitions(${_tgt} PRIVATE
        TETHER_KLIPPER_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")

    set_target_properties(${_tgt} PROPERTIES POSITION_INDEPENDENT_CODE ON)
endforeach()

# Aliases (shared preferred, matches Tether convention).
if(TARGET tether_klipper_shared)
    add_library(tether_klipper ALIAS tether_klipper_shared)
    add_library(tether::klipper ALIAS tether_klipper_shared)
    add_library(Tether::Klipper ALIAS tether_klipper_shared)
elseif(TARGET tether_klipper_static)
    add_library(tether_klipper ALIAS tether_klipper_static)
    add_library(tether::klipper ALIAS tether_klipper_static)
    add_library(Tether::Klipper ALIAS tether_klipper_static)
endif()

# Production klippy host executable (upstream klippy/klippy.py main()).
add_executable(tether_klippy tools/tether_klippy.cpp)
target_link_libraries(tether_klippy PRIVATE tether_klipper Threads::Threads)
target_compile_definitions(tether_klippy PRIVATE
    TETHER_KLIPPER_VERSION="${PROJECT_VERSION}")
set_target_properties(tether_klippy PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")

# Execution oracle CLI (differential validation harness, #66).
add_executable(oracle_exec tools/oracle_exec.cpp)
target_link_libraries(oracle_exec PRIVATE tether_klipper Threads::Threads)
set_target_properties(oracle_exec PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")

# Certified-export integration driver (#67).
add_executable(certified_export tools/certified_export.cpp)
target_link_libraries(certified_export PRIVATE tether_klipper Threads::Threads)
set_target_properties(certified_export PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")

# Differential validation harness vs upstream klippy batch mode (#66).
# Opt-in: point KLIPPY_UPSTREAM_DIR at an upstream checkout with a
# built firmware dictionary (cp test/configs/linuxprocess.config
# .config && make olddefconfig && make). KLIPPY_PYTHON must be an
# interpreter with jinja2/greenlet/pyserial.
set(KLIPPY_UPSTREAM_DIR "" CACHE PATH
    "Upstream Klipper checkout for oracle differential validation")
set(KLIPPY_PYTHON "" CACHE FILEPATH
    "Python interpreter for upstream klippy (needs jinja2/greenlet/pyserial)")
if(KLIPPY_UPSTREAM_DIR AND KLIPPY_PYTHON
   AND EXISTS "${KLIPPY_UPSTREAM_DIR}/out/klipper.dict"
   AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/CMakeLists.txt")
    add_test(NAME oracle_differential
        COMMAND ${CMAKE_COMMAND} -E env python3
            ${CMAKE_CURRENT_SOURCE_DIR}/tools/oracle_diff/run_differential.py
            --upstream ${KLIPPER_UPSTREAM_DIR}
            --oracle-exec $<TARGET_FILE:oracle_exec>
            --python ${KLIPPY_PYTHON})

    # Certified-export end-to-end validation suite (#67): compliance,
    # compensation fidelity, cost regression pins, upstream differential
    # of the artifacts, negative tests.
    add_test(NAME certified_export_validation
        COMMAND ${CMAKE_COMMAND} -E env python3
            ${CMAKE_CURRENT_SOURCE_DIR}/tools/certified_export_validate.py
            --certified-export $<TARGET_FILE:certified_export>
            --oracle-exec $<TARGET_FILE:oracle_exec>
            --upstream ${KLIPPY_UPSTREAM_DIR}
            --python ${KLIPPY_PYTHON})
endif()

if(NOT (KLIPPY_UPSTREAM_DIR AND KLIPPY_PYTHON))
    # Cheap always-on smoke coverage of the certified-export driver when
    # the upstream checkout is not configured: artifacts must certify
    # COMPLIANCE: PASS with embedded certificates (no upstream
    # differential, no negative-B).
    add_test(NAME certified_export_smoke
        COMMAND ${CMAKE_COMMAND} -E env python3
            ${CMAKE_CURRENT_SOURCE_DIR}/tools/certified_export_validate.py
            --certified-export $<TARGET_FILE:certified_export>
            --oracle-exec $<TARGET_FILE:oracle_exec>
            --upstream /
            --skip-differential)
endif()

# Parity inventory dev helper (KLIPPY-001) — dependency-free scanner for
# tests/klipper/parity/fixtures/*.cfg; regression-tested by
# test_klipper_parity_inventory.cpp.
add_executable(klipper_parity_inventory
    tools/klipper_parity/generate_inventory.cpp)
set_target_properties(klipper_parity_inventory PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")

# --- tether_klipper_http -------------------------------------------------------
if(TETHER_KLIPPER_HTTP)
    file(GLOB_RECURSE KLIPPER_HTTP_SOURCES CONFIGURE_DEPENDS
        "${CMAKE_CURRENT_SOURCE_DIR}/src/klipper/http/*.cpp")
    set(_http_variants "")
    if(TETHER_KLIPPER_BUILD_SHARED)
        add_library(tether_klipper_http_shared SHARED ${KLIPPER_HTTP_SOURCES})
        list(APPEND _http_variants tether_klipper_http_shared)
    endif()
    if(TETHER_KLIPPER_BUILD_STATIC)
        add_library(tether_klipper_http_static STATIC ${KLIPPER_HTTP_SOURCES})
        list(APPEND _http_variants tether_klipper_http_static)
    endif()
    foreach(_tgt IN LISTS _http_variants)
        target_include_directories(${_tgt}
            PUBLIC
                $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
                $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/tether>
                $<BUILD_INTERFACE:${GLAZE_ROOT}/include>
            PRIVATE
                $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/tether/klipper>)
        target_compile_features(${_tgt} PRIVATE cxx_std_23)
        if(TARGET tether_klipper_shared)
            target_link_libraries(${_tgt} PUBLIC tether_klipper_shared)
        elseif(TARGET tether_klipper_static)
            target_link_libraries(${_tgt} PUBLIC tether_klipper_static)
        endif()
        target_link_libraries(${_tgt} PUBLIC ${TETHER_KLIPPER_DROGON})
        find_package(Threads REQUIRED)
        target_link_libraries(${_tgt} PRIVATE Threads::Threads)
        set_target_properties(${_tgt} PROPERTIES POSITION_INDEPENDENT_CODE ON)
    endforeach()
    if(TARGET tether_klipper_http_shared)
        add_library(tether_klipper_http ALIAS tether_klipper_http_shared)
        add_library(tether::klipper_http ALIAS tether_klipper_http_shared)
        add_library(Tether::KlipperHttp ALIAS tether_klipper_http_shared)
    elseif(TARGET tether_klipper_http_static)
        add_library(tether_klipper_http ALIAS tether_klipper_http_static)
        add_library(tether::klipper_http ALIAS tether_klipper_http_static)
        add_library(Tether::KlipperHttp ALIAS tether_klipper_http_static)
    endif()
endif()

# --- Subdirectories -------------------------------------------------------------
if(TETHER_KLIPPER_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()
if(TETHER_KLIPPER_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
if(TETHER_KLIPPER_PYTHON)
    add_subdirectory(python_bindings)
endif()

# --- Install ---------------------------------------------------------------------
install(TARGETS ${_klipper_variants}
    EXPORT TetherKlipperTargets
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(DIRECTORY include/tether
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT TetherKlipperTargets
    FILE TetherKlipperTargets.cmake
    NAMESPACE TetherKlipper::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/TetherKlipper)

# --- Summary ---------------------------------------------------------------------
message(STATUS "")
message(STATUS "tether_klipper configuration:")
message(STATUS "  shared/static libs:   ${TETHER_KLIPPER_BUILD_SHARED}/${TETHER_KLIPPER_BUILD_STATIC}")
message(STATUS "  CAN transport:        ${TETHER_KLIPPER_CAN}")
message(STATUS "  JSON (glaze):         ${TETHER_KLIPPER_JSON}")
message(STATUS "  HTTP (drogon):        ${TETHER_KLIPPER_HTTP}")
message(STATUS "  pressure advance:     ${TETHER_ENABLE_PRESSURE_ADVANCE}")
message(STATUS "  Tether package:       ${Tether_DIR}")
