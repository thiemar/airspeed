# STM32F302 (Cortex-M4F with FPv4-SP): compiler flags, CMSIS headers, chip drivers, linker script.
set(AIRSPEED_CPU_FLAGS -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard)

if(NOT DEFINED AIRSPEED_MIN_STACK)
    set(AIRSPEED_MIN_STACK 2K)
endif()

set(AIRSPEED_CHIP_INCLUDES
    "${AIRSPEED_THIRD_PARTY}/CMSIS_6/CMSIS/Core/Include"
    "${AIRSPEED_THIRD_PARTY}/cmsis-device-f3/Include"
    "${AIRSPEED_ROOT}/src/chip/stm32f3"
)
set(AIRSPEED_CHIP_DEFINES ${AIRSPEED_DEVICE})

set(AIRSPEED_CHIP_SOURCES
    src/arch/cortex_m/fault.cpp
    src/arch/cortex_m/irq.cpp
    src/arch/cortex_m/sched_backend.cpp
    src/arch/cortex_m/startup.cpp
    src/chip/stm32f3/can.cpp
    src/chip/stm32f3/clock.cpp
    src/chip/stm32f3/flash.cpp
    src/chip/stm32f3/gpio.cpp
    src/chip/stm32f3/spi.cpp
    src/chip/stm32f3/timebase.cpp
)

configure_file("${AIRSPEED_ROOT}/src/chip/stm32f3/stm32f3.ld.in" "${CMAKE_BINARY_DIR}/airspeed.ld" @ONLY)
set(AIRSPEED_LINKER_SCRIPT "${CMAKE_BINARY_DIR}/airspeed.ld")
