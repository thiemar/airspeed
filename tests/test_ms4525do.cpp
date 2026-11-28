#include "check.hpp"

#include <cmath>
#include <cstring>

#include "drivers/ms4525do.hpp"

namespace {

using namespace airspeed::drivers;

void encode_ms4525(uint8_t status, uint16_t p_counts, uint16_t t_counts, uint8_t out[4])
{
    out[0] = static_cast<uint8_t>(((status & 0x03U) << 6) | ((p_counts >> 8) & 0x3FU));
    out[1] = static_cast<uint8_t>(p_counts & 0xFFU);
    out[2] = static_cast<uint8_t>((t_counts >> 3) & 0xFFU);
    out[3] = static_cast<uint8_t>((t_counts & 0x07U) << 5);
}

class FakePowerPin : public airspeed::hal::GpioOut {
public:
    void write(bool high) override
    {
        if (high != state_) transitions_++;
        state_ = high;
    }
    bool is_on() const { return state_; }
    int transitions() const { return transitions_; }

private:
    bool state_ = false;
    int transitions_ = 0;
};

class FakeSpi : public airspeed::hal::SpiDevice {
public:
    explicit FakeSpi(const FakePowerPin& pwr) : pwr_(pwr) {}

    bool transfer(const uint8_t*, uint8_t* rx, size_t n) override
    {
        if (!bus_powered_ || !pwr_.is_on() || fail_spi_) return false;
        if (rx != nullptr && n >= 4U) {
            std::memcpy(rx, next_frame_, 4U);
        }
        transfers_++;
        return true;
    }

    void set_bus_powered(bool powered) override
    {
        // Safety invariant: bus must be unpowered BEFORE power pin drops (no back-powering U4).
        if (!powered && !pwr_.is_on()) {
            backpower_violation_ = true;
        }
        bus_powered_ = powered;
    }

    void set_frame(const uint8_t f[4]) { std::memcpy(next_frame_, f, 4U); }
    void set_fail(bool f) { fail_spi_ = f; }
    bool backpower_violation() const { return backpower_violation_; }
    bool bus_powered() const { return bus_powered_; }
    int transfers() const { return transfers_; }

private:
    const FakePowerPin& pwr_;
    uint8_t next_frame_[4]{};
    bool bus_powered_ = false;
    bool fail_spi_ = false;
    bool backpower_violation_ = false;
    int transfers_ = 0;
};

void test_frame_decoding()
{
    Ms4525Config cfg{};
    cfg.range_pa = 6894.757f;  // 1 PSI MS4525DO
    cfg.transfer_type = Ms4525TransferType::type_a;

    uint8_t raw[4]{};
    Ms4525Sample s{};

    // Mid-scale (50% = 8191.5 -> 8192): ~0 Pa, temperature 25 C -> counts = (75/200)*2047 = 768.
    encode_ms4525(0, 8192, 768, raw);
    CHECK(Ms4525do::decode_frame(raw, cfg, s));
    CHECK(s.status == Ms4525Status::normal);
    CHECK_NEAR(s.diff_pressure_pa, 0.0, 1.0);
    CHECK_NEAR(s.temperature_k, 273.15 + 25.0, 0.15);

    // 90% count (14745): +1 PSI (+6894.757 Pa), max temp (+150 C = 2047).
    encode_ms4525(0, 14745, 2047, raw);
    CHECK(Ms4525do::decode_frame(raw, cfg, s));
    CHECK_NEAR(s.diff_pressure_pa, 6894.757, 1.0);
    CHECK_NEAR(s.temperature_k, 273.15 + 150.0, 0.05);

    // 10% count (1638): -1 PSI (-6894.757 Pa), min temp (-50 C = 0).
    encode_ms4525(0, 1638, 0, raw);
    CHECK(Ms4525do::decode_frame(raw, cfg, s));
    CHECK_NEAR(s.diff_pressure_pa, -6894.757, 1.0);
    CHECK_NEAR(s.temperature_k, 273.15 - 50.0, 0.05);

    // Type B (5%..95%) with +/-100 mbar (10000 Pa) Honeywell HSC scale.
    Ms4525Config cfg_b = cfg;
    cfg_b.range_pa = 10000.0f;
    cfg_b.transfer_type = Ms4525TransferType::type_b;
    encode_ms4525(0, 15564, 768, raw);  // 95% of 16383
    CHECK(Ms4525do::decode_frame(raw, cfg_b, s));
    CHECK_NEAR(s.diff_pressure_pa, 10000.0, 2.0);

    // Stale (10), command mode (01), fault (11) all return false.
    encode_ms4525(2, 8192, 768, raw);
    CHECK(!Ms4525do::decode_frame(raw, cfg, s));
    CHECK(s.status == Ms4525Status::stale);

    encode_ms4525(1, 8192, 768, raw);
    CHECK(!Ms4525do::decode_frame(raw, cfg, s));
    CHECK(s.status == Ms4525Status::command_mode);

    encode_ms4525(3, 8192, 768, raw);
    CHECK(!Ms4525do::decode_frame(raw, cfg, s));
    CHECK(s.status == Ms4525Status::fault);

    // All-0x00 and all-0xFF bus-stuck frames rejected even though status bits of 0x00 are 00.
    const uint8_t zeros[4] = {0, 0, 0, 0};
    const uint8_t ones[4] = {0xFF, 0xFF, 0xFF, 0xFF};
    CHECK(!Ms4525do::decode_frame(zeros, cfg, s));
    CHECK(!Ms4525do::decode_frame(ones, cfg, s));
}

void test_power_cycle_recovery()
{
    FakePowerPin pwr;
    FakeSpi spi(pwr);
    Ms4525do dev(spi, &pwr);

    Ms4525Config cfg{};
    cfg.power_off_us = 50000;
    cfg.settle_us = 30000;
    cfg.stale_timeout_us = 100000;
    cfg.fault_limit = 3;
    dev.configure(cfg);

    uint8_t good_frame[4]{};
    encode_ms4525(0, 9000, 768, good_frame);
    spi.set_frame(good_frame);

    uint64_t t = 0;
    dev.start(t);
    CHECK(pwr.is_on());
    CHECK(spi.bus_powered());
    CHECK(dev.state() == Ms4525State::settling);

    Ms4525Sample s{};
    // During settling (< 30 ms), no samples emitted.
    t += 15000;
    CHECK(!dev.poll(t, s));
    CHECK(dev.state() == Ms4525State::settling);

    // At 30 ms: flush dummy read transitions to running.
    t += 15000;
    CHECK(!dev.poll(t, s));
    CHECK(dev.state() == Ms4525State::running);

    // Next poll succeeds and marks sensor healthy.
    t += 2000;
    CHECK(dev.poll(t, s));
    CHECK(dev.healthy());
    CHECK(dev.stats().valid_samples == 1U);

    // Inject 3 consecutive diagnostic faults -> triggers TPS22945 power cycle.
    uint8_t fault_frame[4]{};
    encode_ms4525(3, 0, 0, fault_frame);
    spi.set_frame(fault_frame);
    for (int i = 0; i < 3; i++) {
        t += 2000;
        CHECK(!dev.poll(t, s));
    }
    CHECK(dev.state() == Ms4525State::power_off);
    CHECK(!pwr.is_on());
    CHECK(!spi.bus_powered());
    CHECK(!spi.backpower_violation());
    CHECK(!dev.healthy());
    CHECK(dev.stats().power_cycles == 1U);

    // After power_off_us (50 ms), sensor powers back on and settles.
    spi.set_frame(good_frame);
    t += 50000;
    CHECK(!dev.poll(t, s));
    CHECK(dev.state() == Ms4525State::settling);
    CHECK(pwr.is_on());

    t += 30000;
    CHECK(!dev.poll(t, s));  // flush read
    t += 2000;
    CHECK(dev.poll(t, s));
    CHECK(dev.healthy());

    // Inject persistent stale readings beyond stale_timeout_us (100 ms) -> triggers recovery.
    uint8_t stale_frame[4]{};
    encode_ms4525(2, 9000, 768, stale_frame);
    spi.set_frame(stale_frame);
    t += 100000;
    CHECK(!dev.poll(t, s));
    CHECK(dev.state() == Ms4525State::power_off);
    CHECK(dev.stats().power_cycles == 2U);
    CHECK(!spi.backpower_violation());
}

}  // namespace

TEST_MAIN({
    test_frame_decoding();
    test_power_cycle_recovery();
})
