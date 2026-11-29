// Application rate groups and lock-free state handoff between tasks.
#pragma once

#include <cstdint>

#include "core/airspeed_math.hpp"
#include "core/config.hpp"
#include "core/node.hpp"
#include "mucore/mubl/mubl.hpp"

namespace airspeed::app {

// NVIC priority ladder (lower numeric value = higher urgency):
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

// Scheduler group indices (Group 0 runs inside the 1 kHz tick ISR).
inline constexpr unsigned group_tick   = 0;
inline constexpr unsigned group_sensor = 1;  // 500 Hz MS4525DO polling + LPF
inline constexpr unsigned group_can    = 2;  // 200 Hz + RX-woken DroneCAN node
inline constexpr unsigned group_status = 3;  //  10 Hz watchdog + µBL boot confirmation

struct SensorStateSnapshot {
    AirDataSnapshot air{};
    bool healthy = false;
    bool zero_cal_done = false;
    math::ZeroCalState zero_cal_state = math::ZeroCalState::collecting;
    uint8_t recovery_count = 0;
};

void sensor_init(const Config& cfg, bool abnormal_reset, uint64_t now_us);
void sensor_apply_config(const Config& cfg);
void sensor_task();
SensorStateSnapshot sensor_snapshot();

void can_init(Config& cfg, const mucore::mubl::HandoffInfo& handoff, uint64_t now_us);
void can_task();
void can_rx_wakeup();

void status_init(uint64_t now_us);
void status_task();

}  // namespace airspeed::app
