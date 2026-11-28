# Thiemar SPD001 rev 2 (com.thiemar.p7000d-v1: STM32F302K8U6, 64 KiB flash, 16 KiB SRAM,
# 8 MHz active XO oscillator, MS4525DO SPI pressure sensor, TPS22945 load switch, TJA1051T/3 CAN).
#
# Flash layout (32 x 2 KiB pages = 64 KiB):
#   0x08000000 - 0x080027FF (10 KiB): µBL bootloader (when AIRSPEED_BOOTLOADER=mubl)
#   0x08002800 - 0x0800EFFF (50 KiB): airspeed application image
#   0x0800F000 - 0x0800FFFF ( 4 KiB): persistent runtime config (2 x 2 KiB ping-pong pages)
#
# DroneCAN name, board ID, hardware version, and memory map are defined once in mubl/board.h.
set(AIRSPEED_CHIP stm32f3)
set(AIRSPEED_DEVICE STM32F302x8)
set(AIRSPEED_CONFIG_ORIGIN 0x0800F000)
set(AIRSPEED_CONFIG_SIZE 4K)
set(AIRSPEED_FLASH_SIZE_NO_BL 60K)
set(AIRSPEED_RAM_SIZE 16K)
set(AIRSPEED_BOOTLOADER_MAX_SIZE 10240)
