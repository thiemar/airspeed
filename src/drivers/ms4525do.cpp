#include "drivers/ms4525do.hpp"

#include <cmath>

namespace airspeed::drivers {

namespace {

constexpr float count_full_scale = 16383.0f;  // 2^14 - 1
constexpr float temp_full_scale = 2047.0f;    // 2^11 - 1
constexpr float kelvin_offset = 273.15f;

}  // namespace

Ms4525do::Ms4525do(mucore::hal::SpiDevice& spi, mucore::hal::GpioOut* power_en)
    : spi_(spi), power_en_(power_en)
{}

void Ms4525do::configure(const Ms4525Config& cfg)
{
    cfg_ = cfg;
    if (!std::isfinite(cfg_.range_pa) || cfg_.range_pa <= 0.0f) {
        cfg_.range_pa = 6894.757f;
    }
    if (cfg_.fault_limit == 0U) cfg_.fault_limit = 1U;
}

void Ms4525do::start(uint64_t now_us)
{
    consecutive_errors_ = 0;
    healthy_ = false;
    last_valid_us_ = now_us;
    power_on(now_us);
}

void Ms4525do::power_on(uint64_t now_us)
{
    if (power_en_ != nullptr) {
        power_en_->write(true);
    }
    spi_.set_bus_powered(true);
    state_ = Ms4525State::settling;
    state_entered_us_ = now_us;
    last_valid_us_ = now_us;
}

void Ms4525do::begin_power_cycle(uint64_t now_us)
{
    healthy_ = false;
    consecutive_errors_ = 0;
    stats_.power_cycles++;
    spi_.set_bus_powered(false);
    if (power_en_ != nullptr) {
        power_en_->write(false);
        state_ = Ms4525State::power_off;
        state_entered_us_ = now_us;
    } else {
        // Without a load switch, just wait out a settling interval.
        spi_.set_bus_powered(true);
        state_ = Ms4525State::settling;
        state_entered_us_ = now_us;
        last_valid_us_ = now_us;
    }
}

bool Ms4525do::decode_frame(const uint8_t raw[4], const Ms4525Config& cfg, Ms4525Sample& out)
{
    // All-0x00 or all-0xFF across all 32 bits indicates an unpowered, disconnected, or shorted bus.
    const bool all_zero = (raw[0] == 0x00U && raw[1] == 0x00U && raw[2] == 0x00U && raw[3] == 0x00U);
    const bool all_ones = (raw[0] == 0xFFU && raw[1] == 0xFFU && raw[2] == 0xFFU && raw[3] == 0xFFU);
    if (all_zero || all_ones) {
        out.status = Ms4525Status::fault;
        return false;
    }

    const uint8_t status_bits = static_cast<uint8_t>((raw[0] >> 6) & 0x03U);
    out.status = static_cast<Ms4525Status>(status_bits);

    const uint16_t p_raw = static_cast<uint16_t>((static_cast<uint16_t>(raw[0] & 0x3FU) << 8) | raw[1]);
    const uint16_t t_raw = static_cast<uint16_t>((static_cast<uint16_t>(raw[2]) << 3) | (raw[3] >> 5));
    out.raw_pressure = p_raw;
    out.raw_temperature = t_raw;

    const float frac_min = (cfg.transfer_type == Ms4525TransferType::type_b) ? 0.05f : 0.10f;
    const float frac_span = (cfg.transfer_type == Ms4525TransferType::type_b) ? 0.90f : 0.80f;

    const float norm = (static_cast<float>(p_raw) / count_full_scale - frac_min) / frac_span;
    // Symmetric differential range [-range_pa, +range_pa]:
    // P = norm * (Pmax - Pmin) + Pmin = (2 * norm - 1) * range_pa
    out.diff_pressure_pa = (2.0f * norm - 1.0f) * cfg.range_pa;

    // 11-bit temperature transfer function: T(C) = (t_raw / 2047) * 200 - 50.
    const float temp_c = (static_cast<float>(t_raw) / temp_full_scale) * 200.0f - 50.0f;
    out.temperature_k = temp_c + kelvin_offset;

    return out.status == Ms4525Status::normal &&
           std::isfinite(out.diff_pressure_pa) &&
           std::isfinite(out.temperature_k);
}

bool Ms4525do::poll(uint64_t now_us, Ms4525Sample& out)
{
    if (state_ == Ms4525State::power_off) {
        if (now_us - state_entered_us_ >= cfg_.power_off_us) {
            power_on(now_us);
        }
        return false;
    }

    if (state_ == Ms4525State::settling) {
        if (now_us - state_entered_us_ < cfg_.settle_us) {
            return false;
        }
        state_ = Ms4525State::running;
        last_valid_us_ = now_us;
        // Discard the first read after power-on so any stale power-up latch is flushed.
        uint8_t dummy[4]{};
        (void)spi_.transfer(nullptr, dummy, sizeof(dummy));
        return false;
    }

    uint8_t raw[4]{};
    if (!spi_.transfer(nullptr, raw, sizeof(raw))) {
        stats_.spi_errors++;
        if (++consecutive_errors_ >= cfg_.fault_limit) {
            begin_power_cycle(now_us);
        }
        return false;
    }

    const bool all_zero = (raw[0] == 0x00U && raw[1] == 0x00U && raw[2] == 0x00U && raw[3] == 0x00U);
    const bool all_ones = (raw[0] == 0xFFU && raw[1] == 0xFFU && raw[2] == 0xFFU && raw[3] == 0xFFU);
    if (all_zero || all_ones) {
        stats_.bus_stuck_reads++;
        if (++consecutive_errors_ >= cfg_.fault_limit) {
            begin_power_cycle(now_us);
        }
        return false;
    }

    Ms4525Sample sample{};
    const bool valid = decode_frame(raw, cfg_, sample);
    sample.timestamp_us = now_us;

    if (valid) {
        consecutive_errors_ = 0;
        last_valid_us_ = now_us;
        healthy_ = true;
        stats_.valid_samples++;
        out = sample;
        return true;
    }

    if (sample.status == Ms4525Status::stale) {
        stats_.stale_reads++;
        if (now_us - last_valid_us_ >= cfg_.stale_timeout_us) {
            begin_power_cycle(now_us);
        }
        return false;
    }

    // Status == fault (0b11) or command_mode (0b01).
    stats_.fault_reads++;
    if (++consecutive_errors_ >= cfg_.fault_limit) {
        begin_power_cycle(now_us);
    }
    return false;
}

}  // namespace airspeed::drivers
