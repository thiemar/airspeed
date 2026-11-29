// Portable driver for TE Connectivity MS4525DO (and compatible Honeywell TruStability HSC)
// 14-bit differential pressure + 11-bit temperature SPI transducers.
//
// Wire frame (4 bytes, SPI Mode 0, 50-800 kHz, MSB first):
//   byte 0: [status(1:0) | bridge_data(13:8)]
//   byte 1: [bridge_data(7:0)]
//   byte 2: [temp(10:3)]
//   byte 3: [temp(2:0) | unused(4:0)]
#pragma once

#include <cstdint>

#include "mucore/hal/interfaces.hpp"

namespace airspeed::drivers {

enum class Ms4525TransferType : uint8_t {
    type_a = 0,  // 10% to 90% of 2^14 - 1 (standard MS4525DO 'A' & Honeywell HSC 'A')
    type_b = 1,  //  5% to 95% of 2^14 - 1 (MS4525DO 'B')
};

enum class Ms4525Status : uint8_t {
    normal = 0,        // 00: fresh valid data
    command_mode = 1,  // 01: device in command mode / reserved
    stale = 2,         // 10: data already fetched since last conversion
    fault = 3,         // 11: diagnostic fault (EEPROM / bridge error)
};

enum class Ms4525State : uint8_t {
    power_off = 0,
    settling = 1,
    running = 2,
};

struct Ms4525Config {
    // Symmetric differential full-scale range +/-range_pa (Pa).
    // 4525DO-DS3AS001DP (+/-1 PSI): 6894.757 Pa.
    // Honeywell HSCMRRN100MDSA3 (+/-100 mbar): 10000.0 Pa.
    float range_pa = 6894.757f;
    Ms4525TransferType transfer_type = Ms4525TransferType::type_a;
    uint32_t power_off_us = 50000U;      // 50 ms load-switch discharge during recovery
    uint32_t settle_us = 30000U;         // 30 ms post-power-on settling (datasheet max 8.4 ms)
    uint32_t stale_timeout_us = 250000U; // 250 ms without a fresh reading triggers recovery
    uint8_t fault_limit = 5U;            // consecutive faults/SPI errors before power-cycle
};

struct Ms4525Sample {
    float diff_pressure_pa = 0.0f;
    float temperature_k = 288.15f;
    uint16_t raw_pressure = 0;
    uint16_t raw_temperature = 0;
    Ms4525Status status = Ms4525Status::normal;
    uint64_t timestamp_us = 0;
};

struct Ms4525Stats {
    uint32_t valid_samples = 0;
    uint32_t stale_reads = 0;
    uint32_t fault_reads = 0;
    uint32_t spi_errors = 0;
    uint32_t bus_stuck_reads = 0;
    uint32_t power_cycles = 0;
};

class Ms4525do {
public:
    Ms4525do(mucore::hal::SpiDevice& spi, mucore::hal::GpioOut* power_en = nullptr);

    void configure(const Ms4525Config& cfg);
    // Start (or restart) the sensor power-on sequence.
    void start(uint64_t now_us);
    // Poll once (call from the 500 Hz sensor task).
    // Returns true and writes *out when a fresh, valid reading was obtained.
    bool poll(uint64_t now_us, Ms4525Sample& out);

    // Pure frame parser exposed for direct unit testing.
    static bool decode_frame(const uint8_t raw[4], const Ms4525Config& cfg, Ms4525Sample& out);

    Ms4525State state() const { return state_; }
    bool healthy() const { return healthy_; }
    const Ms4525Stats& stats() const { return stats_; }

private:
    void begin_power_cycle(uint64_t now_us);
    void power_on(uint64_t now_us);

    mucore::hal::SpiDevice& spi_;
    mucore::hal::GpioOut* power_en_;
    Ms4525Config cfg_{};
    Ms4525State state_ = Ms4525State::power_off;
    uint64_t state_entered_us_ = 0;
    uint64_t last_valid_us_ = 0;
    uint8_t consecutive_errors_ = 0;
    bool healthy_ = false;
    Ms4525Stats stats_{};
};

}  // namespace airspeed::drivers
