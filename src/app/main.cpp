// Firmware entry point: bring up board, read µBL handoff, load flash config, start watchdog
// and NVIC rate-group scheduler, then sleep in WFI.
#include "app/app.hpp"
#include "board/board.hpp"
#include "core/config.hpp"
#include "mucore/core/scheduler.hpp"
#include "mucore/hal/platform.hpp"
#include "mucore/mubl/mubl.hpp"

namespace {

airspeed::Config g_config;

void tick_task() {}

}  // namespace

int main()
{
    using namespace airspeed;

    board::init();
    const uint64_t boot_us = mucore::platform::time_us();

    // Read µBL retained-RAM handoff early (node ID, CAN bitrate, unconfirmed boot count).
    const mucore::mubl::HandoffInfo handoff = mucore::mubl::read_handoff();

    // Load persistent runtime parameters from ping-pong flash pages.
    const auto& desc = board::describe();
    (void)config_load(*desc.config_flash, g_config);

    // Node ID allocation happens exclusively in µBL (MUBL_DC_WAIT_ALLOC=1). On µBL builds,
    // if no valid node ID was handed off (and no static override is configured), reset
    // immediately back into µBL so the application never runs unallocated.
    const int32_t cfg_id = g_config.get_int(ParamId::can_node_id);
    const uint8_t node_id = (cfg_id >= 1 && cfg_id <= 127)
                                ? static_cast<uint8_t>(cfg_id)
                                : (handoff.valid ? handoff.can_node_id : 0U);
    if (mucore::mubl::available() && (node_id == 0U || node_id > 127U)) {
        mucore::platform::reset();
    }

    // Treat watchdog/software/fault resets or repeated unconfirmed boots as potentially in-flight
    // so safe cold-boot auto-zero will not zero out cruise dynamic pressure.
    const bool abnormal_reset = mucore::platform::reset_was_abnormal() ||
                                (handoff.valid && handoff.boot_attempts > 1U);

    app::sensor_init(g_config, abnormal_reset, boot_us);
    app::can_init(g_config, handoff, boot_us);
    app::status_init(boot_us);

    // 4 s hardware watchdog refreshed at 10 Hz by Group 3 (status_task).
    mucore::platform::watchdog_start(4000U);

    auto& s = mucore::sched::scheduler();
    s.reset();
    s.add({"tick",   1,   app::prio_tick,     mucore::sched::Deadline::hard, tick_task});
    s.add({"sensor", 2,   app::prio_sensor,   mucore::sched::Deadline::hard, app::sensor_task});
    s.add({"can",    5,   app::prio_can_task, mucore::sched::Deadline::hard, app::can_task});
    s.add({"status", 100, app::prio_status,   mucore::sched::Deadline::soft, app::status_task});
    s.start();

    board::start_tick();

    for (;;) {
        __asm volatile("wfi");
    }
}
