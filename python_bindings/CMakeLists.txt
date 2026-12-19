# _klipper Python bindings — extracted from Tether/python_bindings.
# Requires the shared variant of tether_klipper.

cmake_minimum_required(VERSION 3.24)

if(NOT TARGET tether_klipper_shared)
    message(STATUS "_klipper bindings require the shared library "
                   "(-DTETHER_KLIPPER_BUILD_SHARED=ON); skipping")
    return()
endif()

find_package(Python3 COMPONENTS Interpreter Development REQUIRED)
find_package(pybind11 QUIET)
if(NOT pybind11_FOUND)
    include(FetchContent)
    FetchContent_Declare(
        pybind11
        GIT_REPOSITORY https://github.com/pybind/pybind11.git
        GIT_TAG v2.13.6)
    FetchContent_MakeAvailable(pybind11)
endif()

pybind11_add_module(_klipper MODULE bindings/klipper_bindings.cpp)
target_include_directories(_klipper PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../include
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether)
target_link_libraries(_klipper PRIVATE tether_klipper_shared)
target_compile_definitions(_klipper PRIVATE VERSION_INFO="${PROJECT_VERSION}")

# RPATH so the module finds tether_klipper_shared at runtime.
if(UNIX AND NOT APPLE)
    set_target_properties(_klipper PROPERTIES BUILD_RPATH "$ORIGIN/../lib")
endif()

install(TARGETS _klipper LIBRARY DESTINATION python)
install(FILES src/tether/klipper.py DESTINATION python/tether OPTIONAL)
