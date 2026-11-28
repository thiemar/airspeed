// Deterministic simulated clock and scheduler backend for host unit tests.
#include <cstdlib>
#include <cstring>

#include "core/scheduler.hpp"
#include "hal/platform.hpp"

namespace airspeed::host {

namespace {

uint64_t g_time_us = 0;
bool g_busy[sched::max_groups]{};
bool g_pending[sched::max_groups]{};
uint8_t g_prio[sched::max_groups]{};
bool g_auto_run = true;
bool g_abnormal_reset = false;

}  // namespace

void set_time_us(uint64_t t) { g_time_us = t; }
void advance_us(uint64_t dt) { g_time_us += dt; }
void set_abnormal_reset(bool abnormal) { g_abnormal_reset = abnormal; }
void set_group_busy(unsigned g, bool b)
{
    if (g < sched::max_groups) g_busy[g] = b;
}
void set_auto_run_groups(bool enable) { g_auto_run = enable; }
void drain_pending_groups()
{
    for (;;) {
        unsigned best = sched::max_groups;
        for (unsigned g = 1; g < sched::max_groups; g++) {
            if (g_pending[g] && (best == sched::max_groups || g_prio[g] < g_prio[best])) best = g;
        }
        if (best == sched::max_groups) break;
        g_pending[best] = false;
        sched::scheduler().run_group(best);
    }
}

}  // namespace airspeed::host

namespace airspeed::platform {

uint64_t time_us() { return host::g_time_us; }
void delay_us(uint32_t us) { host::g_time_us += us; }

size_t unique_id(uint8_t* out, size_t max)
{
    static constexpr uint8_t uid[12] = {
        0x50, 0x37, 0x30, 0x30, 0x30, 0x44, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06
    };
    const size_t n = max < sizeof(uid) ? max : sizeof(uid);
    std::memcpy(out, uid, n);
    return n;
}

void watchdog_start(uint32_t) {}
void watchdog_kick() {}
[[noreturn]] void reset() { std::abort(); }
const char* reset_cause() { return host::g_abnormal_reset ? "watchdog" : "power-on"; }
bool reset_was_abnormal() { return host::g_abnormal_reset; }

}  // namespace airspeed::platform

namespace airspeed::sched::backend {

void attach(unsigned g, uint8_t priority)
{
    if (g < max_groups) {
        host::g_prio[g] = priority;
        host::g_busy[g] = false;
        host::g_pending[g] = false;
    }
}

void pend(unsigned g)
{
    if (g >= max_groups) return;
    if (host::g_auto_run) {
        scheduler().run_group(g);
    } else {
        host::g_pending[g] = true;
    }
}

bool busy(unsigned g) { return g < max_groups && (host::g_busy[g] || host::g_pending[g]); }
uint32_t cycles() { return static_cast<uint32_t>(host::g_time_us); }
uint32_t cycles_per_us() { return 1U; }

}  // namespace airspeed::sched::backend
