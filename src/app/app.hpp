// Application rate groups and lock-free state handoff between tasks.
#pragma once

#include <cstdint>

#include "core/airspeed_math.hpp"
#include "core/config.hpp"
#include "core/node.hpp"
#include "mubl/mubl.hpp"

namespace airspeed::app {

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

void can_init(Config& cfg, const mubl::HandoffInfo& handoff, uint64_t now_us);
void can_task();
void can_rx_wakeup();

void status_init(uint64_t now_us);
void status_task();

}  // namespace airspeed::app
