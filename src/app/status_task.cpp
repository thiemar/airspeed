// 10 Hz housekeeping rate group (Group 3, prio 8):
// Refreshes the hardware IWDG and confirms the boot to µBL after running stably for 3 seconds.
#include "app/app.hpp"

#include "core/scheduler.hpp"
#include "hal/platform.hpp"
#include "mubl/mubl.hpp"

namespace airspeed::app {

namespace {

constexpr uint64_t boot_confirm_delay_us = 3000000ULL;  // 3 s stable run before confirming boot

uint64_t g_start_us = 0;
bool g_confirmed = false;

}  // namespace

void status_init(uint64_t now_us)
{
    g_start_us = now_us;
    g_confirmed = false;
}

void status_task()
{
    platform::watchdog_kick();

    if (!g_confirmed && (platform::time_us() - g_start_us) >= boot_confirm_delay_us) {
        if (!sched::scheduler().hard_overrun()) {
            mubl::confirm();
            g_confirmed = true;
        }
    }
}

}  // namespace airspeed::app
