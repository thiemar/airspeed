// Concrete STM32F302 peripheral implementations behind src/hal/interfaces.hpp.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "chip/stm32f3/chip.hpp"
#include "core/spsc_ring.hpp"
#include "hal/interfaces.hpp"

namespace airspeed::stm32f3 {

class GpioOutput : public hal::GpioOut {
public:
    GpioOutput(Pin pin, bool initial_high, bool open_drain = false,
               gpio::Pull pull = gpio::Pull::none, gpio::Speed speed = gpio::Speed::low);
    void init();
    void write(bool high) override;

private:
    Pin pin_;
    bool initial_;
    bool open_drain_;
    gpio::Pull pull_;
    gpio::Speed speed_;
};

// STM32F3 SPI master for read-only/simplex or full-duplex sensors with software CS and
// explicit setup / inter-transfer timing guards (MS4525DO: >= 2.5 us CS setup, >= 2 us gap).
class SpiMaster : public hal::SpiDevice {
public:
    SpiMaster(SPI_TypeDef* reg, Pin sck, Pin miso, Pin cs, uint32_t max_hz,
              uint32_t cs_setup_us = 3U, uint32_t min_gap_us = 3U);

    void init();
    bool transfer(const uint8_t* tx, uint8_t* rx, size_t n) override;
    void set_bus_powered(bool powered) override;

private:
    void configure_peripheral();

    SPI_TypeDef* reg_;
    Pin sck_;
    Pin miso_;
    Pin cs_;
    uint32_t max_hz_;
    uint32_t cs_setup_us_;
    uint32_t min_gap_us_;
    uint32_t last_done_cycles_ = 0;
    bool powered_ = false;
};

// STM32F302 bxCAN interrupt-driven driver with optional TJA1051T/3 silent-mode pin control.
class BxCan : public hal::CanBus {
public:
    BxCan(Pin rx, Pin tx, Pin silent_pin, bool silent_active_high = true);

    bool init(uint32_t bitrate, bool listen_only = false) override;
    void set_node_filter(uint8_t node_id) override;
    bool receive(hal::CanFrame& out) override;
    bool transmit(uint32_t id, const uint8_t* data, uint8_t len) override;
    bool tx_idle() const override;
    bool take_bus_error() override;
    uint32_t rx_dropped() const override { return rx_dropped_.load(std::memory_order_relaxed); }
    bool error_warning() const override;
    uint32_t bitrate() const override { return bitrate_; }

    void set_rx_wakeup(void (*fn)()) { rx_wakeup_ = fn; }

    void on_rx_irq(uint8_t fifo);
    void on_tx_irq();

private:
    void set_filter_bank(uint8_t bank, uint8_t fifo, uint32_t id, uint32_t mask);

    Pin rx_pin_;
    Pin tx_pin_;
    Pin silent_pin_;
    bool silent_active_high_;
    bool listen_only_ = false;
    uint32_t bitrate_ = 1000000U;
    SpscRing<hal::CanFrame, 16> rx_ring_;
    std::atomic<uint32_t> rx_dropped_{0};
    void (*rx_wakeup_)() = nullptr;
};

class InternalFlash : public hal::FlashStorage {
public:
    InternalFlash(uint32_t base_addr, size_t page_count);
    size_t page_size() const override { return 2048U; }
    size_t page_count() const override { return pages_; }
    bool read(size_t page, size_t offset, uint8_t* out, size_t n) const override;
    bool erase_page(size_t page) override;
    bool program(size_t page, size_t offset, const uint8_t* data, size_t n) override;

private:
    uint32_t base_addr_;
    size_t pages_;
};

}  // namespace airspeed::stm32f3
