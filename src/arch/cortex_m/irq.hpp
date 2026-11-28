// RAM vector table and NVIC priority assignments (4-bit priority on STM32F3: 0 highest .. 15 lowest).
#pragma once

#include <cstdint>

namespace airspeed::irq {

using Handler = void (*)();

// Priority ladder (lower numeric value = higher urgency):
//   1: 1 MHz monotonic timer wrap (TIM2)
//   2: bxCAN RX/TX ISRs
//   3: 1 kHz scheduler tick (TIM6)
//   4: Sensor acquisition rate group (500 Hz MS4525DO SPI3 + filter)
//   6: DroneCAN node task (200 Hz + woken immediately on CAN RX)
//   8: Housekeeping / watchdog / µBL confirmation (10 Hz)
inline constexpr uint8_t prio_timebase = 1;
inline constexpr uint8_t prio_can_isr  = 2;
inline constexpr uint8_t prio_tick     = 3;
inline constexpr uint8_t prio_sensor   = 4;
inline constexpr uint8_t prio_can_task = 6;
inline constexpr uint8_t prio_status   = 8;

void init();
void set_handler(int irqn, Handler handler);
void enable(int irqn, uint8_t priority);
void attach(int irqn, Handler handler, uint8_t priority);
void disable(int irqn);
uint32_t unexpected_count();

}  // namespace airspeed::irq
