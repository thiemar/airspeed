#pragma once

#include <cstddef>
#include <cstdint>

namespace airspeed {

// Standard IEEE 802.3 / zlib CRC-32.
uint32_t crc32(const uint8_t* data, size_t len);

}  // namespace airspeed
