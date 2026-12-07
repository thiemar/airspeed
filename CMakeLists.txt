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

if(NOT AIRSPEED_BOOTLOADER STREQUAL "mubl" AND NOT AIRSPEED_BOOTLOADER STREQUAL "none")
    message(FATAL_ERROR "AIRSPEED_BOOTLOADER must be mubl or none (got '${AIRSPEED_BOOTLOADER}')")
endif()

set(AIRSPEED_BOARD_DIR "${AIRSPEED_ROOT}/boards/${AIRSPEED_BOARD}")
if(NOT EXISTS "${AIRSPEED_BOARD_DIR}/board.cmake")
    message(FATAL_ERROR "Unknown AIRSPEED_BOARD '${AIRSPEED_BOARD}': no ${AIRSPEED_BOARD_DIR}/board.cmake")
endif()
include("${AIRSPEED_BOARD_DIR}/board.cmake")

add_subdirectory(third_party/mucore)

set(MCU_GEO_NO_LIBM ON CACHE BOOL "Build mcu-geo without libm" FORCE)
set(MCU_GEO_BUILD_TESTS OFF CACHE BOOL "Build mcu-geo unit tests" FORCE)
add_subdirectory(third_party/mcu-geo EXCLUDE_FROM_ALL)
get_target_property(_mcu_geo_inc mcu_geo_isa INTERFACE_INCLUDE_DIRECTORIES)
if(_mcu_geo_inc)
    set_target_properties(mcu_geo_isa PROPERTIES
        INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${_mcu_geo_inc}")
endif()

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
    src/core/node.cpp
    src/drivers/ms4525do.cpp
)
target_include_directories(airspeed_core PUBLIC src)
target_link_libraries(airspeed_core PUBLIC mucore::core airspeed_dronecan)
target_link_libraries(airspeed_core PRIVATE mcu_geo::isa)
target_compile_options(airspeed_core PRIVATE ${MUCORE_WARNINGS}
                       $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions>)

if(AIRSPEED_CHIP STREQUAL "host")
    enable_testing()
    add_subdirectory(tests)
else()
    mucore_add_firmware(
        TARGET airspeed
        BOARD "${AIRSPEED_BOARD}"
        BOARD_DIR "${AIRSPEED_BOARD_DIR}"
        BOOTLOADER "${AIRSPEED_BOOTLOADER}"
        CHIP "${AIRSPEED_CHIP}"
        DEVICE "${AIRSPEED_DEVICE}"
        VERSION_MAJOR ${PROJECT_VERSION_MAJOR}
        VERSION_MINOR ${PROJECT_VERSION_MINOR}
        GIT_SHORT "${AIRSPEED_GIT_SHORT}"
        BOOTLOADER_MAX_SIZE "${AIRSPEED_BOOTLOADER_MAX_SIZE}"
        FLASH_SIZE_NO_BL "${AIRSPEED_FLASH_SIZE_NO_BL}"
        CONFIG_ORIGIN "${AIRSPEED_CONFIG_ORIGIN}"
        CONFIG_SIZE "${AIRSPEED_CONFIG_SIZE}"
        RAM_SIZE "${AIRSPEED_RAM_SIZE}"
        COMBINED_IMAGE
        SOURCES
            "${AIRSPEED_BOARD_DIR}/board.cpp"
            src/app/can_task.cpp
            src/app/main.cpp
            src/app/sensor_task.cpp
            src/app/status_task.cpp
        LIBRARIES airspeed_core airspeed_dronecan mcu_geo_isa
        INCLUDE_DIRS "${AIRSPEED_ROOT}/src"
    )
endif()
