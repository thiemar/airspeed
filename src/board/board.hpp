// Board interface implemented by boards/<board>/board.cpp.
#pragma once

#include <cstdint>

#include "mucore/hal/interfaces.hpp"

namespace airspeed::board {

struct Description {
    const char* name;
    mucore::hal::SpiDevice* sensor_spi;
    mucore::hal::GpioOut* sensor_power;
    mucore::hal::CanBus* can_bus;
    mucore::hal::FlashStorage* config_flash;
};

void init();
void start_tick();
const Description& describe();
void set_can_rx_wakeup(void (*fn)());
bool hse_active();

}  // namespace airspeed::board
