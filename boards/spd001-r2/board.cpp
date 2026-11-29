// Thiemar SPD001 rev 2 (com.thiemar.p7000d-v1) board support.
//
// Schematic pin map (UAV Schematics/airspeed/Airspeed.pdf & MCU.SchDoc):
//   Clock:   PF0/OSC_IN <- Y1 8 MHz 3.3V XO oscillator (535-9558-1-ND); PF1 NC
//   -> HSE bypass bxCAN:   PA11 CAN_RX (AF9) <- U2-4 TJA1051T/3 RXD (also wired
//   to PA8/TIM1_CH1: leave PA8 input!)
//            PA12 CAN_TX (AF9) -> U2-1 TJA1051T/3 TXD
//            PB6  CAN_SILENT   -> U2-8 TJA1051T/3 S (active-high silent mode;
//            low = normal)
//   Sensor:  PB7  SENS_ON      -> U3-4 TPS22945DCKR ON (active-high 3.3V load
//   switch to U4)
//            PB3  SPI3_SCK  (AF6) -> U4-4 MS4525DO SCLK
//            PB4  SPI3_MISO (AF6) <- U4-3 MS4525DO MISO
//            PA15 SPI3_NSS  (GPIO) -> U4-5 MS4525DO SS (active-low chip select)
//   SWD:     PA13 SWDIO, PA14 SWCLK, NRST (P1 10-pin Cortex debug header)
#include "board/board.hpp"

#include "app/app.hpp"
#include "mucore/chip/stm32f3/peripherals.hpp"

namespace airspeed::board {

namespace {

using namespace mucore::stm32f3;

// 8 MHz active XO oscillator (HSE bypass) / 1 * 9 = 72 MHz SYSCLK, 36 MHz
// PCLK1, 72 MHz PCLK2.
constexpr ClockConfig clock_cfg = {
    8000000U,  // hse_hz
    true,      // hse_bypass (Y1 active CMOS oscillator on PF0; PF1 unconnected)
    1,         // prediv
    9,         // pll_mul
};

constexpr Pin pin_can_rx_tap = {
    GPIOA, 8, 0};  // Wired to CAN_RX on PCB: keep floating input!
constexpr Pin pin_can_rx = {GPIOA, 11, 9};  // CAN_RX (AF9)
constexpr Pin pin_can_tx = {GPIOA, 12, 9};  // CAN_TX (AF9)
constexpr Pin pin_can_silent = {GPIOB, 6,
                                0};  // TJA1051T/3 S (active-high silent)

constexpr Pin pin_sens_on = {GPIOB, 7, 0};    // TPS22945DCKR ON (active-high)
constexpr Pin pin_spi3_sck = {GPIOB, 3, 6};   // SPI3_SCK (AF6)
constexpr Pin pin_spi3_miso = {GPIOB, 4, 6};  // SPI3_MISO (AF6)
constexpr Pin pin_spi3_nss = {GPIOA, 15, 0};  // Software CS (active-low)

// MS4525DO / Honeywell HSC SPI spec: 50-800 kHz, >= 2.5 us CS setup, >= 2 us CS
// high gap. 36 MHz PCLK1 / 64 = 562.5 kHz (or 32 MHz / 64 = 500 kHz on HSI
// fallback).
SpiMaster sensor_spi(SPI3, pin_spi3_sck, pin_spi3_miso, pin_spi3_nss, 600000U,
                     3U, 3U);
GpioOutput sensor_power(pin_sens_on, false, false, gpio::Pull::none,
                        gpio::Speed::low);
BxCan can_bus(pin_can_rx, pin_can_tx, pin_can_silent, true, app::prio_can_isr);
// Top 2 x 2 KiB flash pages (pages 30 & 31 of 64 KiB STM32F302K8,
// 0x0800F000..0x0800FFFF).
InternalFlash config_flash(0x0800F000U, 2);

const Description board_desc = {
    "spd001-r2", &sensor_spi, &sensor_power, &can_bus, &config_flash,
};

}  // namespace

void init() {
  clock::init(clock_cfg);
  timebase::init(app::prio_timebase);

  // Ensure PA8 (wired to CAN_RX on the PCB) stays floating input so it never
  // fights U2 RXD.
  gpio::input(pin_can_rx_tap, gpio::Pull::none);

  // Keep U4 unpowered and SPI3 pins parked low until the sensor driver starts
  // power-on.
  sensor_power.init();
  sensor_spi.init();
}

void start_tick() { timebase::start_tick(app::prio_tick); }

const Description& describe() { return board_desc; }

void set_can_rx_wakeup(void (*fn)()) { can_bus.set_rx_wakeup(fn); }

bool hse_active() { return clock::hse_active(); }

}  // namespace airspeed::board
