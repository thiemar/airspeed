// 500 Hz sensor acquisition rate group (Group 1, prio 4):
// Polls U4 (MS4525DO over SPI3), manages TPS22945 power-cycle recovery, runs startup
// zero-offset calibration, filters differential pressure linearly with a 2nd-order
// Butterworth LPF, and publishes a lock-free snapshot to the CAN task.
#include "app/app.hpp"

#include <atomic>
#include <cmath>

#include "board/board.hpp"
#include "drivers/ms4525do.hpp"
#include "mucore/hal/platform.hpp"

namespace airspeed::app {

namespace {

constexpr float sample_rate_hz = 500.0f;
constexpr float min_pressure_var_pa2 = 1.0f;       // MS4525DO quantization/noise floor
constexpr float var_ewma_alpha = 0.02f;            // ~100 ms variance smoothing at 500 Hz
constexpr float temp_ewma_alpha = 0.01f;           // ~200 ms temperature smoothing at 500 Hz

struct RuntimeParams {
    float lpf_cutoff_hz = 10.0f;
    float press_range_pa = 6894.757f;
    float press_offset_pa = 0.0f;
    float press_scale = 1.0f;
    uint8_t sensor_type = 0;
};

// Seqlock-protected config transfer from can_task (prio 6) -> sensor_task (prio 4).
std::atomic<uint32_t> g_param_seq{0};
RuntimeParams g_shared_params{};
uint32_t g_applied_param_seq = 0;

// Seqlock-protected sensor snapshot from sensor_task (prio 4) -> can_task (prio 6).
std::atomic<uint32_t> g_snap_seq{0};
SensorStateSnapshot g_snap{};

drivers::Ms4525do* g_sensor = nullptr;
alignas(drivers::Ms4525do) uint8_t g_sensor_storage[sizeof(drivers::Ms4525do)];

math::BiquadLpf g_dp_lpf;
math::ZeroCalibrator g_zero_cal;

RuntimeParams g_active_params{};
float g_active_offset_pa = 0.0f;
float g_dp_var_pa2 = min_pressure_var_pa2;
float g_temp_k = math::isa_temp_k;
bool g_temp_init = false;
bool g_have_sample = false;

RuntimeParams extract_params(const Config& cfg)
{
    RuntimeParams p{};
    p.lpf_cutoff_hz = cfg.get_real(ParamId::lpf_cutoff_hz);
    p.press_range_pa = cfg.get_real(ParamId::press_range_pa);
    p.press_offset_pa = cfg.get_real(ParamId::press_offset_pa);
    p.press_scale = cfg.get_real(ParamId::press_scale);
    p.sensor_type = static_cast<uint8_t>(cfg.get_int(ParamId::sensor_type));
    return p;
}

void apply_runtime_params(const RuntimeParams& p, bool offset_changed)
{
    g_active_params = p;
    if (offset_changed) {
        g_active_offset_pa = p.press_offset_pa;
    }

    drivers::Ms4525Config scfg{};
    scfg.range_pa = p.press_range_pa;
    scfg.transfer_type = (p.sensor_type == 1U) ? drivers::Ms4525TransferType::type_b
                                               : drivers::Ms4525TransferType::type_a;
    if (g_sensor != nullptr) {
        g_sensor->configure(scfg);
    }
    g_dp_lpf.configure(sample_rate_hz, p.lpf_cutoff_hz);
}

void publish_snapshot(const SensorStateSnapshot& s)
{
    const uint32_t seq = g_snap_seq.load(std::memory_order_relaxed);
    g_snap_seq.store(seq + 1U, std::memory_order_release);
    g_snap = s;
    g_snap_seq.store(seq + 2U, std::memory_order_release);
}

}  // namespace

void sensor_init(const Config& cfg, bool abnormal_reset, uint64_t now_us)
{
    const auto& desc = board::describe();
    g_sensor = new (g_sensor_storage) drivers::Ms4525do(*desc.sensor_spi, desc.sensor_power);

    const RuntimeParams p = extract_params(cfg);
    g_shared_params = p;
    g_param_seq.store(2U, std::memory_order_release);
    g_applied_param_seq = 2U;

    g_dp_lpf.reset();
    g_dp_var_pa2 = min_pressure_var_pa2;
    g_temp_k = math::isa_temp_k;
    g_temp_init = false;
    g_have_sample = false;

    apply_runtime_params(p, true);

    const auto mode = static_cast<math::AutoZeroMode>(cfg.get_int(ParamId::auto_zero));
    g_zero_cal.start(mode, abnormal_reset, p.press_offset_pa);
    g_active_offset_pa = g_zero_cal.offset_pa();

    g_sensor->start(now_us);

    SensorStateSnapshot init_snap{};
    init_snap.healthy = false;
    init_snap.zero_cal_done = g_zero_cal.done();
    init_snap.zero_cal_state = g_zero_cal.state();
    publish_snapshot(init_snap);
}

void sensor_apply_config(const Config& cfg)
{
    const RuntimeParams p = extract_params(cfg);
    const uint32_t seq = g_param_seq.load(std::memory_order_relaxed);
    g_param_seq.store(seq + 1U, std::memory_order_release);
    g_shared_params = p;
    g_param_seq.store(seq + 2U, std::memory_order_release);
}

void sensor_task()
{
    if (g_sensor == nullptr) return;
    const uint64_t now_us = mucore::platform::time_us();

    // Pick up any parameter updates written by can_task without blocking.
    const uint32_t s1 = g_param_seq.load(std::memory_order_acquire);
    if ((s1 & 1U) == 0U && s1 != g_applied_param_seq) {
        const RuntimeParams p = g_shared_params;
        std::atomic_thread_fence(std::memory_order_acquire);
        if (g_param_seq.load(std::memory_order_relaxed) == s1) {
            const bool offset_changed = (p.press_offset_pa != g_active_params.press_offset_pa);
            apply_runtime_params(p, offset_changed);
            g_applied_param_seq = s1;
        }
    }

    drivers::Ms4525Sample sample{};
    if (g_sensor->poll(now_us, sample)) {
        if (!g_temp_init) {
            g_temp_k = sample.temperature_k;
            g_temp_init = true;
        } else {
            g_temp_k += (sample.temperature_k - g_temp_k) * temp_ewma_alpha;
        }

        if (!g_zero_cal.done()) {
            if (g_zero_cal.update(sample.diff_pressure_pa)) {
                g_active_offset_pa = g_zero_cal.offset_pa();
                g_dp_lpf.reset();
            }
        }

        if (g_zero_cal.done()) {
            const float dp_cal = g_active_params.press_scale *
                                 (sample.diff_pressure_pa - g_active_offset_pa);
            const float dp_filt = g_dp_lpf.update(dp_cal);
            const float resid = dp_cal - dp_filt;
            g_dp_var_pa2 += (resid * resid - g_dp_var_pa2) * var_ewma_alpha;
            if (!std::isfinite(g_dp_var_pa2) || g_dp_var_pa2 < min_pressure_var_pa2) {
                g_dp_var_pa2 = min_pressure_var_pa2;
            }
            g_have_sample = true;
        }
    }

    SensorStateSnapshot out{};
    out.healthy = g_sensor->healthy();
    out.zero_cal_done = g_zero_cal.done();
    out.zero_cal_state = g_zero_cal.state();
    const uint32_t cycles = g_sensor->stats().power_cycles;
    out.recovery_count = static_cast<uint8_t>(cycles > 255U ? 255U : cycles);
    out.air.valid = g_have_sample && out.healthy && out.zero_cal_done;
    out.air.diff_pressure_pa = g_dp_lpf.value();
    out.air.diff_pressure_var_pa2 = g_dp_var_pa2;
    out.air.sensor_temp_k = g_temp_k;
    out.air.timestamp_us = now_us;
    publish_snapshot(out);
}

SensorStateSnapshot sensor_snapshot()
{
    for (;;) {
        const uint32_t s1 = g_snap_seq.load(std::memory_order_acquire);
        if ((s1 & 1U) != 0U) continue;
        const SensorStateSnapshot copy = g_snap;
        std::atomic_thread_fence(std::memory_order_acquire);
        if (g_snap_seq.load(std::memory_order_relaxed) == s1) {
            return copy;
        }
    }
}

}  // namespace airspeed::app
