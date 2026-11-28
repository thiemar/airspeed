// Platform primitives implemented by the chip layer (and a host stand-in for unit tests).
#pragma once

#include <cstddef>
#include <cstdint>

namespace airspeed::platform {

uint64_t time_us();
void delay_us(uint32_t us);
inline void delay_ms(uint32_t ms)
{
    while (ms-- > 0) delay_us(1000);
}

// Writes up to max bytes of the MCU's unique identifier; returns bytes written.
size_t unique_id(uint8_t* out, size_t max);
void watchdog_start(uint32_t timeout_ms);
void watchdog_kick();
[[noreturn]] void reset();
const char* reset_cause();
// True if the last reset was watchdog, software, low-power, or fault (i.e. possible in-flight reboot).
bool reset_was_abnormal();

}  // namespace airspeed::platform
