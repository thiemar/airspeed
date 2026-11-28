cmake_minimum_required(VERSION 3.22)
project(airspeed VERSION 1.0.0 LANGUAGES C CXX ASM)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(AIRSPEED_BOARD host CACHE STRING "Target board: host, or a directory under boards/")
set(AIRSPEED_BOOTLOADER mubl CACHE STRING "Bootloader layout: mubl (default) or none (flash at 0x08000000 over SWD)")
set_property(CACHE AIRSPEED_BOOTLOADER PROPERTY STRINGS mubl none)
set(AIRSPEED_ROOT "${CMAKE_CURRENT_SOURCE_DIR}")
set(AIRSPEED_THIRD_PARTY "${CMAKE_CURRENT_SOURCE_DIR}/third_party")

if(NOT AIRSPEED_BOOTLOADER STREQUAL "mubl" AND NOT AIRSPEED_BOOTLOADER STREQUAL "none")
    message(FATAL_ERROR "AIRSPEED_BOOTLOADER must be mubl or none (got '${AIRSPEED_BOOTLOADER}')")
endif()

set(AIRSPEED_BOARD_DIR "${AIRSPEED_ROOT}/boards/${AIRSPEED_BOARD}")
if(NOT EXISTS "${AIRSPEED_BOARD_DIR}/board.cmake")
    message(FATAL_ERROR "Unknown AIRSPEED_BOARD '${AIRSPEED_BOARD}': no ${AIRSPEED_BOARD_DIR}/board.cmake")
endif()
include("${AIRSPEED_BOARD_DIR}/board.cmake")

set(AIRSPEED_WARNINGS -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wno-sign-conversion -Wdouble-promotion)
set(AIRSPEED_HOST_SANITIZERS -fsanitize=address,undefined -fno-omit-frame-pointer)

# Short git hash stamped into the µBL application descriptor and GetNodeInfo.
execute_process(COMMAND git rev-parse --short=8 HEAD
                WORKING_DIRECTORY "${AIRSPEED_ROOT}"
                OUTPUT_VARIABLE AIRSPEED_GIT_SHORT
                OUTPUT_STRIP_TRAILING_WHITESPACE
                ERROR_QUIET)
if(NOT AIRSPEED_GIT_SHORT MATCHES "^[0-9a-fA-F]+$")
    set(AIRSPEED_GIT_SHORT 00000000)
endif()

# Generated sfwa/dronecan C library (types, transport, node services).
add_library(airspeed_dronecan STATIC src/dronecan/dronecan.c)
target_include_directories(airspeed_dronecan SYSTEM PUBLIC src/dronecan)

# Portable core and MS4525DO driver: built identically for host tests and every MCU target.
add_library(airspeed_core STATIC
    src/core/airspeed_math.cpp
    src/core/config.cpp
    src/core/crc.cpp
    src/core/node.cpp
    src/core/scheduler.cpp
    src/drivers/ms4525do.cpp
)
target_include_directories(airspeed_core PUBLIC src)
target_link_libraries(airspeed_core PUBLIC airspeed_dronecan)
target_compile_options(airspeed_core PRIVATE ${AIRSPEED_WARNINGS})

if(AIRSPEED_CHIP STREQUAL "host")
    enable_testing()
    add_subdirectory(tests)
else()
    include("${AIRSPEED_ROOT}/cmake/firmware.cmake")
endif()
