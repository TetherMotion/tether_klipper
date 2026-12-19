# Component: tether_klipper
# Klipper protocol implementation for Tether motion kernel.
#
# Provides a clean-slate Klipper protocol implementation with two roles:
#   - klippy (host): connects to a device, downloads the data dictionary,
#     syncs the clock, and dispatches commands. Translates Tether MotionPlans
#     into queue_step sequences.
#   - device: serves the data dictionary, processes commands, and executes
#     motion via Tether's motion subsystem (passthrough or reconstruct+replan).
#
# Subcomponents:
#   - protocol: Crc16, Vlq, MessageBlock, Constants, ParameterFormat,
#     DataDictionary, IdentifyProtocol, CommandTable
#   - transport: IByteStreamTransport, Loopback, Pipe, TCP, CAN
#   - reliability: SequenceCounter, RtoEstimator, SerialQueue, AckMessage
#   - clock: McuClock, ClockSync
#   - objects: OidAllocator, Stepper, DigitalOut, PWMOut, AnalogIn, Endstop,
#     Trsync, Spi, I2c
#   - motion: MotionBlock, MotionTranslator, MotionReconstructor, MotionBlockSink
#   - klippy: KlippyHost
#   - device: KlipperDevice
#   - config: KlipperConfig, StandardCommands
#
# Dependencies: common, hal (for CAN transport), motion_planner (for MotionTranslator)
# Optional: TETHER_ENABLE_KLIPPER_CAN enables the CAN transport + LinuxCan HAL.

file(GLOB_RECURSE TETHER_KLIPPER_SOURCES CONFIGURE_DEPENDS
    "${TETHER_ROOT}/src/klipper/protocol/*.cpp"
    "${TETHER_ROOT}/src/klipper/transport/*.cpp"
    "${TETHER_ROOT}/src/klipper/reliability/*.cpp"
    "${TETHER_ROOT}/src/klipper/objects/*.cpp"
    "${TETHER_ROOT}/src/klipper/motion/*.cpp"
    "${TETHER_ROOT}/src/klipper/klippy/*.cpp"
    "${TETHER_ROOT}/src/klipper/device/*.cpp"
    "${TETHER_ROOT}/src/klipper/host/*.cpp"
    "${TETHER_ROOT}/src/klipper/host/*/*.cpp"
)

# Jinja2Cpp is a private implementation dependency of tether_klipper only.
# It is used by the master macro/template layer and must not leak into other
# Tether components or public headers.
#
# We compile the pinned Jinja2Cpp sources directly instead of using its
# add_subdirectory() integration: upstream's dependency modes either FetchContent
# all of Boost from source or rely on Boost package targets that are not present
# in Debian/Ubuntu's Boost 1.90 packaging.  This keeps the dependency private,
# header-light, and pinned while still using system Boost/RapidJSON.
set(TETHER_JINJA2CPP_ROOT "${TETHER_ROOT}/dependencies/jinja2cpp" CACHE PATH
    "Jinja2Cpp source tree (must match the TetherMotion fork revision pinned by the parent repo)")
if(NOT EXISTS "${TETHER_JINJA2CPP_ROOT}/include/jinja2cpp/template.h")
    message(FATAL_ERROR
        "dependencies/jinja2cpp submodule is missing or incomplete. "
        "Run: git submodule update --init --recursive")
endif()
if(NOT EXISTS "${TETHER_ROOT}/dependencies/expected-lite/include/nonstd/expected.hpp"
   OR NOT EXISTS "${TETHER_ROOT}/dependencies/variant-lite/include/nonstd/variant.hpp"
   OR NOT EXISTS "${TETHER_ROOT}/dependencies/optional-lite/include/nonstd/optional.hpp"
   OR NOT EXISTS "${TETHER_ROOT}/dependencies/string-view-lite/include/nonstd/string_view.hpp")
    message(FATAL_ERROR
        "Jinja2Cpp requires the pinned nonstd/*-lite submodules under dependencies/. "
        "Run: git submodule update --init --recursive")
endif()

file(GLOB_RECURSE TETHER_JINJA2CPP_SOURCES CONFIGURE_DEPENDS
    "${TETHER_JINJA2CPP_ROOT}/src/*.cpp"
)
# The Boost.JSON binding is unused (we use the RapidJSON binding) and would
# otherwise require Boost.JSON linkage.
list(FILTER TETHER_JINJA2CPP_SOURCES EXCLUDE REGEX "binding/boost_json_serializer\\.cpp$")

find_package(Boost 1.70 CONFIG REQUIRED COMPONENTS filesystem)
find_path(TETHER_RAPIDJSON_INCLUDE_DIR NAMES rapidjson/document.h REQUIRED)
# Jinja2Cpp 1.3.2 was written against fmt 10.x (conanfile pins fmt/10.1.1).
# Tether's bundled fmt is 11.x, whose formatter API changed enough to break
# Jinja2Cpp's error-rendering code paths, so use the system fmt 10 package
# privately for tether_jinja2cpp only.
# jinja2cpp (TetherMotion fork) is verified against fmt 8.1.1 and fmt 11.x
# alike.  On platforms where Tether's <format>/<print> shim is active (any
# native header missing), the vendored fmt 11 headers and FMT_HEADER_ONLY
# are already on the global include path — jinja2cpp compiles against them
# and needs neither a system fmt package nor a link step.  Mixing in the
# system fmt there would compile fmt-11 headers but link libfmt.so.8 — an
# ODR violation.  Only fully-native platforms use the system fmt.
if(TETHER_HAVE_NATIVE_STD_FORMAT AND TETHER_HAVE_NATIVE_STD_PRINT)
    find_package(fmt 8 CONFIG REQUIRED)
    set(TETHER_JINJA2CPP_FMT_LIB fmt::fmt)
else()
    set(TETHER_JINJA2CPP_FMT_LIB "")
endif()

add_library(tether_jinja2cpp STATIC ${TETHER_JINJA2CPP_SOURCES})
# Build-interface-only include paths: the jinja2cpp headers are bundled with
# the source tree and not installed, so the export interface must not
# reference them (consumers of the static archive only need the linker
# artifacts, klipper's public API does not expose jinja2 types).
target_include_directories(tether_jinja2cpp
    PUBLIC
        "$<BUILD_INTERFACE:${TETHER_JINJA2CPP_ROOT}/include>"
        "$<BUILD_INTERFACE:${TETHER_ROOT}/dependencies/expected-lite/include>"
        "$<BUILD_INTERFACE:${TETHER_ROOT}/dependencies/variant-lite/include>"
        "$<BUILD_INTERFACE:${TETHER_ROOT}/dependencies/optional-lite/include>"
        "$<BUILD_INTERFACE:${TETHER_ROOT}/dependencies/string-view-lite/include>"
    PRIVATE
        "${TETHER_JINJA2CPP_ROOT}/src"
        "${TETHER_RAPIDJSON_INCLUDE_DIR}"
)
# Jinja2Cpp 1.3.2 was written against the nonstd/*-lite implementations for
# expected/variant/optional.  On C++23 those headers would otherwise alias to
# std::expected/std::variant/std::optional, which have a different API/ABI
# (no get_unexpected/make_unexpected).  string_view can safely use the std
# implementation because fmt has a formatter for std::basic_string_view.
target_compile_definitions(tether_jinja2cpp
    PUBLIC
        nsel_CONFIG_SELECT_EXPECTED=nsel_EXPECTED_NONSTD
        variant_CONFIG_SELECT_VARIANT=variant_VARIANT_NONSTD
        optional_CONFIG_SELECT_OPTIONAL=optional_OPTIONAL_NONSTD
        nssv_CONFIG_SELECT_STRING_VIEW=nssv_STRING_VIEW_STD
)
target_compile_features(tether_jinja2cpp PRIVATE cxx_std_17)
target_link_libraries(tether_jinja2cpp PUBLIC Boost::filesystem Boost::headers PRIVATE ${TETHER_JINJA2CPP_FMT_LIB})
set_target_properties(tether_jinja2cpp PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON
    POSITION_INDEPENDENT_CODE ON
)

# CAN transport is gated behind TETHER_ENABLE_KLIPPER_CAN.
# When enabled, the Linux SocketCAN HAL implementation is also compiled.
if(NOT TETHER_ENABLE_KLIPPER_CAN)
    list(FILTER TETHER_KLIPPER_SOURCES EXCLUDE REGEX "CanTransport\\.cpp$")
    list(FILTER TETHER_KLIPPER_SOURCES EXCLUDE REGEX "LinuxCan\\.cpp")
endif()

# The JSON serialisation source is built as an optional object library below.
list(FILTER TETHER_KLIPPER_SOURCES EXCLUDE REGEX "DataDictionaryJson\\.cpp$")

# Filter to only existing files
set(TETHER_KLIPPER_SOURCES_FILTERED "")
foreach(src ${TETHER_KLIPPER_SOURCES})
    if(EXISTS ${src})
        list(APPEND TETHER_KLIPPER_SOURCES_FILTERED ${src})
    endif()
endforeach()

if(TETHER_ENABLE_KLIPPER_JSON)
    list(APPEND TETHER_KLIPPER_SOURCES_FILTERED
        "${TETHER_ROOT}/src/klipper/protocol/DataDictionaryJson.cpp"
    )
endif()

# Create variant targets
set(_variants "")
if(TETHER_BUILD_SHARED_LIBS)
    add_library(tether_klipper_shared SHARED ${TETHER_KLIPPER_SOURCES_FILTERED})
    list(APPEND _variants tether_klipper_shared)
endif()
if(TETHER_BUILD_STATIC_LIBS)
    add_library(tether_klipper_static STATIC ${TETHER_KLIPPER_SOURCES_FILTERED})
    list(APPEND _variants tether_klipper_static)
endif()

foreach(_tgt IN LISTS _variants)
    target_include_directories(${_tgt}
        PUBLIC
            $<BUILD_INTERFACE:${TETHER_ROOT}/include>
            $<BUILD_INTERFACE:${TETHER_ROOT}/include/tether>
        PRIVATE
            $<BUILD_INTERFACE:${TETHER_ROOT}/include/tether/klipper>
    )

    target_compile_features(${_tgt} PRIVATE cxx_std_23)

    # zlib for the data dictionary wire format: real klippy requires the
    # identify data to be zlib compressed (klippy msgproto does an
    # unconditional zlib.decompress).  Without this define the dictionary
    # is served in a tether-internal stored format that real klippy cannot
    # parse, so zlib is effectively mandatory for host interoperability.
    find_package(ZLIB)
    if(ZLIB_FOUND)
        target_link_libraries(${_tgt} PRIVATE ZLIB::ZLIB)
        target_compile_definitions(${_tgt} PRIVATE TETHER_KLIPPER_HAS_ZLIB=1)
    else()
        message(WARNING "zlib not found: tether_klipper dictionary will not"
                " be compatible with real klippy hosts")
    endif()

    # libusb-1.0 for the rpi_usb MCU restart method (upstream hub-ctrl).
    # Optional: without it setUsbHubPortPower() is a stub returning false.
    find_package(PkgConfig QUIET)
    if(PkgConfig_FOUND)
        pkg_check_modules(LIBUSB1 QUIET libusb-1.0)
    endif()
    if(LIBUSB1_FOUND)
        target_include_directories(${_tgt} PRIVATE ${LIBUSB1_INCLUDE_DIRS})
        target_link_libraries(${_tgt} PRIVATE ${LIBUSB1_LIBRARIES})
        target_compile_definitions(${_tgt} PRIVATE TETHER_HAVE_LIBUSB=1)
    endif()

    if(TETHER_ENABLE_KLIPPER_JSON)
        target_include_directories(${_tgt} PRIVATE ${GLAZE_PATH}/include)
        target_compile_definitions(${_tgt} PRIVATE TETHER_ENABLE_KLIPPER_JSON=1)
    endif()

    # Link against dependencies
    if(TARGET tether_common_static)
        target_link_libraries(${_tgt} PUBLIC tether_common_static)
    elseif(TARGET tether_common_shared)
        target_link_libraries(${_tgt} PUBLIC tether_common_shared)
    endif()
    # Kinematics (header-only INTERFACE library)
    if(TARGET tether_kinematics)
        target_link_libraries(${_tgt} PUBLIC tether_kinematics)
    endif()
    if(TARGET tether_motion_planner_static)
        target_link_libraries(${_tgt} PUBLIC tether_motion_planner_static)
    elseif(TARGET tether_motion_planner_shared)
        target_link_libraries(${_tgt} PUBLIC tether_motion_planner_shared)
    endif()

    # SPI driver (PosixSpiDriver) for ADXL345 auto-wiring
    if(TARGET tether_io_protocol_static)
        target_link_libraries(${_tgt} PUBLIC tether_io_protocol_static)
    elseif(TARGET tether_io_protocol_shared)
        target_link_libraries(${_tgt} PUBLIC tether_io_protocol_shared)
    endif()

    # Autotuning framework (for PID_CALIBRATE / M303 / SHAPER_CALIBRATE)
    # The klipper bridge delegates all autotuning to the Tether framework.
    if(TARGET tether_autotuning_static)
        target_link_libraries(${_tgt} PUBLIC tether_autotuning_static)
    elseif(TARGET tether_autotuning_shared)
        target_link_libraries(${_tgt} PUBLIC tether_autotuning_shared)
    endif()

    # Control algorithms (PIDController used by Heater::control())
    if(TARGET tether_controls_static)
        target_link_libraries(${_tgt} PUBLIC tether_controls_static)
    elseif(TARGET tether_controls_shared)
        target_link_libraries(${_tgt} PUBLIC tether_controls_shared)
    endif()

    # G-code shared types (Units, DistanceMode, Plane enums used by
    # PrinterMotionState for modal state tracking)
    if(TARGET tether_gcode_static)
        target_link_libraries(${_tgt} PUBLIC tether_gcode_static)
    elseif(TARGET tether_gcode_shared)
        target_link_libraries(${_tgt} PUBLIC tether_gcode_shared)
    endif()

    # Identification framework (for resonance testing / frequency analysis)
    if(TARGET tether_identification_static)
        target_link_libraries(${_tgt} PUBLIC tether_identification_static)
    elseif(TARGET tether_identification_shared)
        target_link_libraries(${_tgt} PUBLIC tether_identification_shared)
    endif()

    # Motion IR codec (IrTexec decodes TMIR blocks via
    # GCodeExport::irDecodeBinary); optional component.
    if(TARGET tether_export_static)
        target_link_libraries(${_tgt} PUBLIC tether_export_static)
    elseif(TARGET tether_export_shared)
        target_link_libraries(${_tgt} PUBLIC tether_export_shared)
    endif()

    # CAN transport requires HAL and SocketCAN libs
    if(TETHER_ENABLE_KLIPPER_CAN)
        if(TARGET tether_hal_static)
            target_link_libraries(${_tgt} PUBLIC tether_hal_static)
        elseif(TARGET tether_hal_shared)
            target_link_libraries(${_tgt} PUBLIC tether_hal_shared)
        endif()
        target_link_libraries(${_tgt} PRIVATE pthread)
    endif()

    # TCP transport requires pthreads (for non-blocking connect)
    target_link_libraries(${_tgt} PRIVATE pthread)

    # master macro/template engine (private to tether_klipper)
    if(TARGET tether_jinja2cpp)
        target_link_libraries(${_tgt} PRIVATE tether_jinja2cpp)
    endif()

    set_target_properties(${_tgt} PROPERTIES
        POSITION_INDEPENDENT_CODE ON
    )
endforeach()

# Export for install/collection (matches other components).  The jinja2cpp
# static archive must be exported alongside: static-library consumers link
# it transitively even though it is a PRIVATE dependency (CMake records it
# as $<LINK_ONLY:...> in the export interface).
set(TETHER_KLIPPER_TARGETS ${_variants})
if(TARGET tether_jinja2cpp)
    list(APPEND TETHER_KLIPPER_TARGETS tether_jinja2cpp)
endif()

# Alias targets for convenience (shared preferred, matches other components)
if(TARGET tether_klipper_shared)
    add_library(tether_klipper ALIAS tether_klipper_shared)
    add_library(tether::klipper ALIAS tether_klipper_shared)
    add_library(Tether::Klipper ALIAS tether_klipper_shared)
elseif(TARGET tether_klipper_static)
    add_library(tether_klipper ALIAS tether_klipper_static)
    add_library(tether::klipper ALIAS tether_klipper_static)
    add_library(Tether::Klipper ALIAS tether_klipper_static)
endif()
