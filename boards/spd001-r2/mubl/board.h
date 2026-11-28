/*
 * µBL bootloader board file for the Thiemar Airspeed Sensor Board SPD001 rev 2
 * (DroneCAN product name "com.thiemar.p7000d-v1").
 *
 * Hardware (UAV Schematics/airspeed, Airspeed.pdf / MCU.SchDoc / CAN.SchDoc / airspeed.csv):
 *   MCU:    STM32F302K8U6 (UFQFPN32, 64 KiB flash in 2 KiB pages, 16 KiB SRAM, no CCM)
 *   CLK:    Y1 8 MHz 3.3V active XO oscillator (CS325, 535-9558-1-ND) on PF0/OSC_IN -> HSE bypass
 *   CAN:    U2 NXP TJA1051T/3 on PA11 (CAN_RX, AF9) / PA12 (CAN_TX, AF9),
 *           PB6 = CAN_SILENT (U2 pin 8 S, active-high silent mode; drive low for normal operation).
 *           Note: PA8/TIM1_CH1 is tied to CAN_RX on the PCB and must remain a floating input.
 *   Sensor: U4 MS4525DO on SPI3 (PB3 SCK AF6, PB4 MISO AF6, PA15 NSS/CS),
 *           powered from 3V3 via U3 TPS22945DCKR load switch (PB7 SENS_ON, active-high).
 *   Debug:  P1 10-pin Cortex SWD header (PA13 SWDIO, PA14 SWCLK, NRST).
 *
 * Flash layout (32 x 2 KiB pages = 64 KiB):
 *   0x08000000 - 0x080027FF (10 KiB): µBL bootloader
 *   0x08002800 - 0x0800EFFF (50 KiB): airspeed application image
 *   0x0800F000 - 0x0800FFFF ( 4 KiB): persistent parameter pages (untouched by updates)
 */
#define MUBL_FAMILY MUBL_FAMILY_F3
#define MUBL_BOARD_NAME "com.thiemar.p7000d-v1"
#define MUBL_BOARD_ID 3025
#define MUBL_HW_VERSION_MAJOR 1
#define MUBL_HW_VERSION_MINOR 0

#define MUBL_BL_SIZE (10 * 1024)
#define MUBL_APP_SIZE (64 * 1024 - MUBL_BL_SIZE - 4 * 1024)
#define MUBL_RAM_BASE 0x20000000
#define MUBL_RAM_SIZE (16 * 1024)
#define MUBL_HSE_HZ 8000000
#define MUBL_HSE_BYPASS 1

#define MUBL_DRONECAN 1
#define MUBL_LINK_PRIORITY MUBL_LINK_DRONECAN
/* Dynamic node ID allocation runs solely in µBL: hold boot until a node ID is allocated. */
#define MUBL_DC_WAIT_ALLOC 1
/* Stay in the bootloader after three boots the application did not confirm (crash loops). */
#define MUBL_MAX_BOOT_ATTEMPTS 3

#define MUBL_CAN_RX_PIN MUBL_PIN('A', 11, 9)
#define MUBL_CAN_TX_PIN MUBL_PIN('A', 12, 9)
/* TJA1051T/3 pin 8 (S) is active-high silent mode; µBL drives PB6 low while CAN is active. */
#define MUBL_CAN_STANDBY_PIN MUBL_PIN('B', 6, 0)
#define MUBL_CAN_STANDBY_LEVEL 1

/* Keep pressure sensor rail off (PB7 SENS_ON low) and CS low (PA15) to prevent back-powering U4. */
#define MUBL_OUTPUT_PINS {MUBL_PIN('B', 7, 0), 0}, {MUBL_PIN('A', 15, 0), 0}
