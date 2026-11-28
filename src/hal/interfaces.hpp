// Hardware abstraction interfaces. Everything in src/core/ and src/drivers/ depends only on
// these types, never on a specific MCU or board layout.
#pragma once

#include <cstddef>
#include <cstdint>

namespace airspeed::hal {

class SpiDevice {
public:
    virtual ~SpiDevice() = default;
    // Perform a full-duplex transfer of n bytes with CS asserted around the frame.
    // Either tx or rx may be nullptr (sends 0x00 if tx == nullptr).
    virtual bool transfer(const uint8_t* tx, uint8_t* rx, size_t n) = 0;
    // Place SPI bus pins into a safe low-power / non-back-powering state when the slave is off,
    // or re-enable them once the slave is powered.
    virtual void set_bus_powered(bool powered) { (void)powered; }
};

struct CanFrame {
    uint32_t id = 0;       // 29-bit extended CAN ID
    uint8_t data[8]{};
    uint8_t len = 0;
    uint64_t ts_us = 0;    // monotonic reception timestamp (us)
};

class CanBus {
public:
    virtual ~CanBus() = default;
    virtual bool init(uint32_t bitrate, bool listen_only = false) = 0;
    // Configure hardware acceptance filters for our current node ID (0 = accept allocation traffic;
    // 1..127 = accept service requests addressed to node_id + subscribed air-data broadcasts).
    virtual void set_node_filter(uint8_t node_id) { (void)node_id; }
    virtual bool receive(CanFrame& out) = 0;
    virtual bool transmit(uint32_t id, const uint8_t* data, uint8_t len) = 0;
    virtual bool tx_idle() const = 0;
    virtual bool take_bus_error() { return false; }
    virtual uint32_t rx_dropped() const = 0;
    virtual bool error_warning() const = 0;
    virtual uint32_t bitrate() const = 0;
};

class GpioOut {
public:
    virtual ~GpioOut() = default;
    virtual void write(bool high) = 0;
};

// Page-oriented non-volatile storage for persistent runtime configuration.
class FlashStorage {
public:
    virtual ~FlashStorage() = default;
    virtual size_t page_size() const = 0;
    virtual size_t page_count() const = 0;
    virtual bool read(size_t page, size_t offset, uint8_t* out, size_t n) const = 0;
    virtual bool erase_page(size_t page) = 0;
    virtual bool program(size_t page, size_t offset, const uint8_t* data, size_t n) = 0;
};

}  // namespace airspeed::hal
