# Cross-compilation toolchain for bare-metal ARM Cortex-M targets.
# Finds the Arm GNU Toolchain in ../toolchains or ../.toolchains if present, else on PATH.
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(_prefix arm-none-eabi-)
if(NOT DEFINED AIRSPEED_TOOLCHAIN_DIR)
    file(GLOB _candidates "${CMAKE_CURRENT_LIST_DIR}/../../toolchains/arm-gnu-toolchain-*-arm-none-eabi/bin")
    list(SORT _candidates ORDER DESCENDING)
    if(_candidates)
        list(GET _candidates 0 AIRSPEED_TOOLCHAIN_DIR)
    elseif(EXISTS "${CMAKE_CURRENT_LIST_DIR}/../../.toolchains/arm-none-eabi/bin/${_prefix}gcc")
        set(AIRSPEED_TOOLCHAIN_DIR "${CMAKE_CURRENT_LIST_DIR}/../../.toolchains/arm-none-eabi/bin")
    endif()
endif()

if(AIRSPEED_TOOLCHAIN_DIR)
    set(_bin "${AIRSPEED_TOOLCHAIN_DIR}/${_prefix}")
else()
    set(_bin "${_prefix}")
endif()

set(CMAKE_C_COMPILER "${_bin}gcc")
set(CMAKE_CXX_COMPILER "${_bin}g++")
set(CMAKE_ASM_COMPILER "${_bin}gcc")
set(CMAKE_OBJCOPY "${_bin}objcopy" CACHE FILEPATH "")
set(CMAKE_OBJDUMP "${_bin}objdump" CACHE FILEPATH "")
set(CMAKE_NM "${_bin}nm" CACHE FILEPATH "")
set(CMAKE_SIZE "${_bin}size" CACHE FILEPATH "")

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
