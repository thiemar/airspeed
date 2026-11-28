// STM32F302 chip definitions: clock configuration, GPIO descriptor, and spare NVIC lines
// for the rate-group scheduler.
#pragma once

#include <cstdint>

#include "cmsis_device.h"
#include "core/scheduler.hpp"

// STM32F302x8 highest IRQ number is FPU_IRQn (81) -> 82 external IRQs.
#define AIRSPEED_IRQ_COUNT 82

namespace airspeed::chip {

// Spare NVIC lines on STM32F302K8 (no I2C peripherals wired on SPD001_r2) used by the
// scheduler for rate groups 1..3.
inline constexpr int sched_irqs[sched::max_groups - 1] = {
    I2C1_EV_IRQn,
    I2C1_ER_IRQn,
    I2C2_EV_IRQn,
};

}  // namespace airspeed::chip

namespace airspeed::stm32f3 {

struct ClockConfig {
    uint32_t hse_hz = 8000000U;
    bool hse_bypass = true;     // true for active 8 MHz XO oscillator Y1 driving PF0/OSC_IN
    uint8_t prediv = 1;         // 1..16
    uint8_t pll_mul = 9;        // 2..16 (8 MHz / 1 * 9 = 72 MHz)
};

struct Pin {
    GPIO_TypeDef* port;
    uint8_t num;                // 0..15
    uint8_t af;                 // 0..15 alternate function
};

namespace clock {
void init(const ClockConfig& cfg);
uint32_t sysclk_hz();
uint32_t hclk_hz();
uint32_t pclk1_hz();
uint32_t pclk2_hz();
uint32_t tim_apb1_hz();
uint32_t tim_apb2_hz();
bool hse_active();
}  // namespace clock

namespace gpio {
enum class Pull : uint8_t { none = 0, up = 1, down = 2 };
enum class Speed : uint8_t { low = 0, medium = 1, high = 3 };

void enable_port(GPIO_TypeDef* port);
void output(Pin p, bool initial_high, bool open_drain = false,
            Pull pull = Pull::none, Speed speed = Speed::low);
void input(Pin p, Pull pull = Pull::none);
void alternate(Pin p, Pull pull = Pull::none, Speed speed = Speed::high, bool open_drain = false);
void write(Pin p, bool high);
bool read(Pin p);
}  // namespace gpio

namespace timebase {
void init();
void start_tick();
}  // namespace timebase

}  // namespace airspeed::stm32f3
