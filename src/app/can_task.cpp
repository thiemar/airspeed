// 200 Hz (+ RX-woken) DroneCAN rate group (Group 2, prio 6):
// Handles standalone CAN autobaud if booted without µBL handoff, drains bxCAN RX frames
// into AirspeedNode, ticks DroneCAN services/publishers, drains TX mailboxes, and executes
// clean RestartNode / BeginFirmwareUpdate µBL handoffs.
#include "app/app.hpp"

#include <cstring>

#include "board/board.hpp"
#include "core/node.hpp"
#include "mucore/arch/cortex_m/fault.hpp"
#include "mucore/core/scheduler.hpp"
#include "mucore/hal/platform.hpp"

namespace airspeed::app {

namespace {

constexpr uint32_t autobaud_rates[] = {1000000U, 500000U, 250000U, 125000U};
constexpr uint64_t autobaud_dwell_us = 1100000ULL;
constexpr uint64_t restart_flush_timeout_us = 250000ULL;

AirspeedNode g_node;
mucore::hal::CanBus* g_can = nullptr;
mucore::hal::CanErrorTracker g_can_errors;
bool g_node_ready = false;
bool g_autobaud = false;
uint8_t g_rate_idx = 0;
uint64_t g_rate_switch_us = 0;
uint64_t g_restart_since_us = 0;
uint8_t g_filter_id = 0;

void on_config_changed(const Config& cfg, void*)
{
    sensor_apply_config(cfg);
}

void install_can_filters(uint8_t node_id)
{
    if (g_can == nullptr) return;
    const mucore::hal::CanFilter filters[] = {
        mucore::hal::CanFilter::dronecan_service_request(node_id, 1U),
        mucore::hal::CanFilter::dronecan_message(UAVCAN_EQUIPMENT_AIR_DATA_STATICPRESSURE_ID, 0U),
        mucore::hal::CanFilter::dronecan_message(UAVCAN_EQUIPMENT_AIR_DATA_STATICTEMPERATURE_ID, 0U),
    };
    (void)g_can->set_filters(filters, sizeof(filters) / sizeof(filters[0]));
}

void start_listen_rate(uint8_t idx, uint64_t now_us)
{
    g_rate_idx = idx;
    g_rate_switch_us = now_us + autobaud_dwell_us;
    if (g_can != nullptr) {
        (void)g_can->init(autobaud_rates[idx], true);
    }
}

void finish_autobaud(uint32_t bitrate)
{
    g_autobaud = false;
    if (g_can != nullptr) {
        (void)g_can->init(bitrate, false);
        install_can_filters(g_filter_id);
        g_can_errors.reset(g_can->rx_dropped());
    }
}

}  // namespace

void can_rx_wakeup()
{
    mucore::sched::scheduler().wake(group_can);
}

void can_init(Config& cfg, const mucore::mubl::HandoffInfo& handoff, uint64_t now_us)
{
    const auto& desc = board::describe();
    g_can = desc.can_bus;

    NodeIdentity id{};
    id.name = mucore::mubl::board_name();
    id.hw_version_major = mucore::mubl::hw_version_major();
    id.hw_version_minor = mucore::mubl::hw_version_minor();
    id.sw_version_major = mucore::mubl::sw_version_major();
    id.sw_version_minor = mucore::mubl::sw_version_minor();
    id.vcs_commit = mucore::mubl::git_hash();
    id.image_crc = mucore::mubl::image_crc();
    std::memset(id.unique_id, 0, sizeof(id.unique_id));
    (void)mucore::platform::unique_id(id.unique_id, sizeof(id.unique_id));

    // Node ID precedence: persistent static param -> µBL bootloader-allocated handoff.
    // The application never performs dynamic node ID allocation.
    uint8_t initial_id = 0;
    const int32_t cfg_id = cfg.get_int(ParamId::can_node_id);
    if (cfg_id > 0 && cfg_id <= 127) {
        initial_id = static_cast<uint8_t>(cfg_id);
    } else if (handoff.valid && handoff.can_node_id > 0 && handoff.can_node_id <= 127) {
        initial_id = handoff.can_node_id;
    }
    g_filter_id = initial_id;

    g_node_ready = g_node.init(cfg, desc.config_flash, id, initial_id, now_us);
    if (!g_node_ready) {
        return;
    }
    g_node.set_config_callback(on_config_changed, nullptr);

    // Bitrate precedence: persistent static param -> µBL handoff -> silent autobaud.
    uint32_t bitrate = 0;
    const int32_t cfg_bitrate = cfg.get_int(ParamId::can_bitrate);
    if (cfg_bitrate > 0) {
        bitrate = static_cast<uint32_t>(cfg_bitrate);
    } else if (handoff.valid && handoff.can_bitrate != 0U) {
        bitrate = handoff.can_bitrate;
    }

    board::set_can_rx_wakeup(can_rx_wakeup);

    if (bitrate != 0U) {
        g_autobaud = false;
        (void)g_can->init(bitrate, false);
        install_can_filters(initial_id);
        g_can_errors.reset(g_can->rx_dropped());
    } else {
        g_autobaud = true;
        start_listen_rate(0U, now_us);
    }

    g_restart_since_us = 0;
}

void can_task()
{
    if (g_can == nullptr || !g_node_ready) return;
    const uint64_t now_us = mucore::platform::time_us();

    // Listen-only autobaud when booted without a known bitrate (e.g. direct SWD flash).
    if (g_autobaud) {
        mucore::hal::CanFrame frame{};
        if (g_can->receive(frame)) {
            finish_autobaud(autobaud_rates[g_rate_idx]);
            g_node.receive(frame.id, frame.data, frame.len, frame.ts_us);
        } else if (g_can->take_bus_error() || now_us >= g_rate_switch_us) {
            const uint8_t next = static_cast<uint8_t>((g_rate_idx + 1U) %
                                                      (sizeof(autobaud_rates) / sizeof(autobaud_rates[0])));
            start_listen_rate(next, now_us);
            return;
        } else {
            return;
        }
    }

    // Drain all received frames into the DroneCAN transport.
    mucore::hal::CanFrame frame{};
    while (g_can->receive(frame)) {
        g_node.receive(frame.id, frame.data, frame.len, frame.ts_us);
    }

    const SensorStateSnapshot snap = sensor_snapshot();
    NodeStatusInput st{};
    st.sensor_healthy = snap.healthy;
    st.zero_cal_done = snap.zero_cal_done;
    st.zero_cal_state = snap.zero_cal_state;
    st.can_errors = g_can_errors.poll(*g_can, now_us);
    st.hse_fallback = !board::hse_active();
    st.prev_fault = (mucore::fault::last() != nullptr);
    st.recovery_count = snap.recovery_count;

    g_node.tick(st, snap.air, now_us);

    // Drain queued DroneCAN frames into the 3 bxCAN TX mailboxes.
    while (const dc_frame_t* tx = g_node.peek_tx(now_us)) {
        if (!g_can->transmit(tx->id, tx->data, tx->len)) {
            break;
        }
        g_node.pop_tx();
    }

    // Execute Reboot / BeginFirmwareUpdate once the acknowledgement transfer finishes transmitting.
    const RestartAction action = g_node.pending_restart();
    if (action != RestartAction::none) {
        if (g_restart_since_us == 0U) {
            g_restart_since_us = now_us;
        }
        const bool flushed = g_node.tx_empty() && g_can->tx_idle();
        const bool timed_out = (now_us - g_restart_since_us) >= restart_flush_timeout_us;
        if (flushed || timed_out) {
            if (action == RestartAction::firmware_update) {
                const auto& req = g_node.update_request();
                mucore::mubl::request_firmware_update(g_node.node_id(), g_can->bitrate(),
                                                      req.server_node_id, req.path);
            }
            mucore::platform::reset();
        }
    }
}

}  // namespace airspeed::app
