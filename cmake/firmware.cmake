# Firmware image for a board: µBL bootloader (when AIRSPEED_BOOTLOADER=mubl), application,
# linker memory map shared with µBL, float-only & fault-vector verification, descriptor stamping,
# APJ packaging, and combined factory image.

find_package(Python3 COMPONENTS Interpreter REQUIRED)

set(MUBL_ROOT "${AIRSPEED_THIRD_PARTY}/mubl")
set(MUBL_BOARD_DIR "${AIRSPEED_BOARD_DIR}/mubl")

# Memory map: derived from boards/<board>/mubl/board.h for mubl builds, or direct at 0x08000000 for SWD.
if(AIRSPEED_BOOTLOADER STREQUAL "mubl")
    set(AIRSPEED_MEMORY_LD "${CMAKE_BINARY_DIR}/memory.ld")
    add_custom_command(
        OUTPUT "${AIRSPEED_MEMORY_LD}"
        COMMAND ${CMAKE_C_COMPILER} -E -P -x c
                -I "${MUBL_BOARD_DIR}"
                -I "${MUBL_ROOT}/src"
                "${AIRSPEED_ROOT}/cmake/memory.ld.S"
                -o "${AIRSPEED_MEMORY_LD}"
        DEPENDS "${AIRSPEED_ROOT}/cmake/memory.ld.S"
                "${MUBL_BOARD_DIR}/board.h"
                "${MUBL_ROOT}/src/mubl_config.h"
                "${MUBL_ROOT}/src/mubl_defs.h"
        COMMENT "Generating memory.ld from ${AIRSPEED_BOARD}/mubl/board.h"
        VERBATIM
    )
    add_custom_target(airspeed_memory_ld DEPENDS "${AIRSPEED_MEMORY_LD}")
    set(AIRSPEED_MEMORY_INCLUDE "INCLUDE \"${AIRSPEED_MEMORY_LD}\"")
else()
    set(AIRSPEED_MEMORY_INCLUDE
"MEMORY {\n    FLASH        (rx) : ORIGIN = 0x08000000, LENGTH = ${AIRSPEED_FLASH_SIZE_NO_BL}\n    CONFIG_FLASH (r)  : ORIGIN = ${AIRSPEED_CONFIG_ORIGIN}, LENGTH = ${AIRSPEED_CONFIG_SIZE}\n    RAM          (rw) : ORIGIN = 0x20000000, LENGTH = ${AIRSPEED_RAM_SIZE}\n}")
endif()

include("${AIRSPEED_ROOT}/src/chip/${AIRSPEED_CHIP}/chip.cmake")

target_compile_options(airspeed_dronecan PRIVATE ${AIRSPEED_CPU_FLAGS} -ffunction-sections -fdata-sections)
target_compile_options(airspeed_core PRIVATE ${AIRSPEED_CPU_FLAGS} -fno-math-errno -ffunction-sections -fdata-sections
                       $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions -fno-rtti -fno-threadsafe-statics>)

add_executable(airspeed
    ${AIRSPEED_CHIP_SOURCES}
    "${AIRSPEED_BOARD_DIR}/board.cpp"
    src/app/can_task.cpp
    src/app/main.cpp
    src/app/sensor_task.cpp
    src/app/status_task.cpp
    src/mubl/${AIRSPEED_BOOTLOADER}.cpp
)
set_target_properties(airspeed PROPERTIES SUFFIX .elf)
target_include_directories(airspeed PRIVATE
    src
    "${AIRSPEED_BOARD_DIR}"
    ${AIRSPEED_CHIP_INCLUDES}
)
if(AIRSPEED_BOOTLOADER STREQUAL "mubl")
    add_dependencies(airspeed airspeed_memory_ld)
    target_include_directories(airspeed PRIVATE
        "${MUBL_ROOT}/app"
        "${MUBL_ROOT}/src"
    )
endif()

math(EXPR AIRSPEED_GIT_HASH_VALUE "0x${AIRSPEED_GIT_SHORT}" OUTPUT_FORMAT HEXADECIMAL)
target_compile_definitions(airspeed PRIVATE
    ${AIRSPEED_CHIP_DEFINES}
    AIRSPEED_VERSION_MAJOR=${PROJECT_VERSION_MAJOR}
    AIRSPEED_VERSION_MINOR=${PROJECT_VERSION_MINOR}
    AIRSPEED_GIT_HASH=${AIRSPEED_GIT_HASH_VALUE}U
)
target_compile_options(airspeed PRIVATE ${AIRSPEED_CPU_FLAGS} ${AIRSPEED_WARNINGS} -fno-math-errno
                       -ffunction-sections -fdata-sections
                       $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit>)
target_link_options(airspeed PRIVATE ${AIRSPEED_CPU_FLAGS} -T${AIRSPEED_LINKER_SCRIPT} -nostartfiles --specs=nano.specs
                    --specs=nosys.specs -Wl,--gc-sections -Wl,--no-warn-rwx-segments
                    -Wl,-Map=${CMAKE_BINARY_DIR}/airspeed.map -Wl,--print-memory-usage)
target_link_libraries(airspeed PRIVATE airspeed_core m)
set_target_properties(airspeed PROPERTIES LINK_DEPENDS "${AIRSPEED_LINKER_SCRIPT}")
if(AIRSPEED_BOOTLOADER STREQUAL "mubl")
    set_property(TARGET airspeed APPEND PROPERTY LINK_DEPENDS "${AIRSPEED_MEMORY_LD}")
endif()

# Verify single-precision float only and fault-handler integrity on every build.
add_custom_command(TARGET airspeed POST_BUILD
    COMMAND ${Python3_EXECUTABLE} "${AIRSPEED_ROOT}/tools/check_float_only.py"
            --objdump "${CMAKE_OBJDUMP}" $<TARGET_FILE:airspeed>
    COMMAND ${Python3_EXECUTABLE} "${AIRSPEED_ROOT}/tools/check_fault_vectors.py"
            --objdump "${CMAKE_OBJDUMP}" --nm "${CMAKE_NM}" $<TARGET_FILE:airspeed>
    COMMENT "Checking airspeed.elf for double precision and fault vectors"
    VERBATIM
)

if(AIRSPEED_BOOTLOADER STREQUAL "none")
    add_custom_command(TARGET airspeed POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:airspeed> "${CMAKE_BINARY_DIR}/airspeed.bin"
        COMMAND ${Python3_EXECUTABLE} "${AIRSPEED_ROOT}/tools/check_firmware.py"
                --nm "${CMAKE_NM}" --elf $<TARGET_FILE:airspeed>
                --flash-origin 0x08000000 --flash-size 61440
                --ram-origin 0x20000000 --ram-size 16384 --min-stack 2048
        COMMAND ${CMAKE_SIZE} $<TARGET_FILE:airspeed>
        BYPRODUCTS "${CMAKE_BINARY_DIR}/airspeed.bin"
        COMMENT "airspeed.bin for 0x08000000 (no bootloader)"
    )
    return()
endif()

# Extract MUBL_BOARD_ID from boards/<board>/mubl/board.h for APJ packaging.
file(READ "${MUBL_BOARD_DIR}/board.h" _mubl_board_h)
string(REGEX MATCH "#define[ \t]+MUBL_BOARD_ID[ \t]+([0-9]+)" _match "${_mubl_board_h}")
if(NOT CMAKE_MATCH_1)
    message(FATAL_ERROR "MUBL_BOARD_ID not found in ${MUBL_BOARD_DIR}/board.h")
endif()
set(AIRSPEED_BOARD_ID "${CMAKE_MATCH_1}")

# Build µBL bootloader directly from third_party/mubl using boards/<board>/mubl/board.h.
set(MUBL_LD "${CMAKE_BINARY_DIR}/mubl.ld")
add_custom_command(
    OUTPUT "${MUBL_LD}"
    COMMAND ${CMAKE_C_COMPILER} -E -P -x c
            -I "${MUBL_BOARD_DIR}"
            -I "${MUBL_ROOT}/src"
            "${MUBL_ROOT}/ld/mubl.ld.S"
            -o "${MUBL_LD}"
    DEPENDS "${MUBL_ROOT}/ld/mubl.ld.S"
            "${MUBL_BOARD_DIR}/board.h"
            "${MUBL_ROOT}/src/mubl_config.h"
            "${MUBL_ROOT}/src/mubl_defs.h"
    COMMENT "Generating µBL linker script"
    VERBATIM
)
add_custom_target(mubl_ld_target DEPENDS "${MUBL_LD}")

set(MUBL_SOURCES
    "${MUBL_ROOT}/src/main.c"
    "${MUBL_ROOT}/src/update.c"
    "${MUBL_ROOT}/src/image.c"
    "${MUBL_ROOT}/src/handoff.c"
    "${MUBL_ROOT}/src/crc.c"
    "${MUBL_ROOT}/src/util.c"
    "${MUBL_ROOT}/src/uart_mux.c"
    "${MUBL_ROOT}/src/proto_dronecan.c"
    "${MUBL_ROOT}/src/proto_serial.c"
    "${MUBL_ROOT}/src/proto_srxl2.c"
    "${MUBL_ROOT}/src/hal/stm32/system.c"
    "${MUBL_ROOT}/src/hal/stm32/clock.c"
    "${MUBL_ROOT}/src/hal/stm32/gpio.c"
    "${MUBL_ROOT}/src/hal/stm32/flash.c"
    "${MUBL_ROOT}/src/hal/stm32/bxcan.c"
    "${MUBL_ROOT}/src/hal/stm32/fdcan.c"
    "${MUBL_ROOT}/src/hal/stm32/uart.c"
    "${MUBL_ROOT}/src/hal/stm32/divide.c"
    "${MUBL_ROOT}/src/hal/stm32/crc_hw.c"
    "${MUBL_ROOT}/src/hal/usb/usb_cdc.c"
    "${MUBL_ROOT}/src/hal/usb/usb_fs.c"
    "${MUBL_ROOT}/src/hal/usb/usb_otg.c"
    "${MUBL_ROOT}/src/dronecan/classic/dronecan.c"
)

add_executable(mubl ${MUBL_SOURCES})
add_dependencies(mubl mubl_ld_target)
set_target_properties(mubl PROPERTIES SUFFIX .elf LINK_DEPENDS "${MUBL_LD}")
target_include_directories(mubl PRIVATE
    "${MUBL_BOARD_DIR}"
    "${MUBL_ROOT}/src"
    "${MUBL_ROOT}/src/hal/stm32"
    "${MUBL_ROOT}/src/dronecan/classic"
)
target_compile_options(mubl PRIVATE
    -mcpu=cortex-m4 -mthumb -mfloat-abi=soft -Os -g -flto
    -ffreestanding -fno-common -ffunction-sections -fdata-sections
    -fno-tree-loop-distribute-patterns
    -Wall -Wextra -Wshadow -Wundef -Werror
)
target_link_options(mubl PRIVATE
    -mcpu=cortex-m4 -mthumb -mfloat-abi=soft -Os -flto
    -nostdlib -nostartfiles -Wl,--gc-sections -Wl,--no-warn-rwx-segments
    -Wl,-Map=${CMAKE_BINARY_DIR}/mubl.map -T "${MUBL_LD}"
)
target_link_libraries(mubl PRIVATE gcc)

add_custom_command(TARGET mubl POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:mubl> "${CMAKE_BINARY_DIR}/mubl.bin"
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:mubl> "${CMAKE_BINARY_DIR}/mubl.hex"
    COMMAND ${CMAKE_COMMAND} -DFILE=${CMAKE_BINARY_DIR}/mubl.bin
            -DMAX_SIZE=${AIRSPEED_BOOTLOADER_MAX_SIZE}
            -P "${AIRSPEED_ROOT}/cmake/check_size.cmake"
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:mubl>
    BYPRODUCTS "${CMAKE_BINARY_DIR}/mubl.bin" "${CMAKE_BINARY_DIR}/mubl.hex"
    COMMENT "Checking µBL size (<= ${AIRSPEED_BOOTLOADER_MAX_SIZE} B) and generating mubl.bin/hex"
)

# Stamp airspeed.bin for µBL, build airspeed.apj, and produce combined SWD factory image.
set(MUBL_IMAGE "${MUBL_ROOT}/tools/mubl_image.py")
add_custom_command(TARGET airspeed POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:airspeed> "${CMAKE_BINARY_DIR}/airspeed.bin"
    COMMAND ${Python3_EXECUTABLE} "${MUBL_IMAGE}" stamp "${CMAKE_BINARY_DIR}/airspeed.bin"
    COMMAND ${Python3_EXECUTABLE} "${AIRSPEED_ROOT}/tools/check_firmware.py"
            --nm "${CMAKE_NM}" --elf $<TARGET_FILE:airspeed>
            --bin "${CMAKE_BINARY_DIR}/airspeed.bin"
            --flash-origin 0x08002800 --flash-size 51200
            --ram-origin 0x20000100 --ram-size 16128 --min-stack 2048
            --board-id ${AIRSPEED_BOARD_ID}
    COMMAND ${Python3_EXECUTABLE} "${MUBL_IMAGE}" apj "${CMAKE_BINARY_DIR}/airspeed.bin"
            --board-id ${AIRSPEED_BOARD_ID} -o "${CMAKE_BINARY_DIR}/airspeed.apj"
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:airspeed>
    BYPRODUCTS "${CMAKE_BINARY_DIR}/airspeed.bin" "${CMAKE_BINARY_DIR}/airspeed.apj"
    COMMENT "Stamping airspeed.bin for µBL and packaging airspeed.apj"
)

add_custom_target(airspeed_combined ALL
    COMMAND ${Python3_EXECUTABLE} "${AIRSPEED_ROOT}/tools/combine_images.py"
            --bootloader "${CMAKE_BINARY_DIR}/mubl.bin"
            --app "${CMAKE_BINARY_DIR}/airspeed.bin"
            --app-offset ${AIRSPEED_BOOTLOADER_MAX_SIZE}
            --output "${CMAKE_BINARY_DIR}/airspeed-combined.bin"
    DEPENDS mubl airspeed
    BYPRODUCTS "${CMAKE_BINARY_DIR}/airspeed-combined.bin"
    COMMENT "Building airspeed-combined.bin (mubl + stamped airspeed app)"
)
