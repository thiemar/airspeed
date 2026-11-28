// Application side of the µBL bootloader interface (descriptor + RAM handoff).
#pragma once

#include <cstdint>

namespace airspeed::mubl {

struct HandoffInfo {
    bool valid = false;
    uint8_t can_node_id = 0;
    uint32_t can_bitrate = 0;    // 0 if not provided by bootloader
    uint8_t boot_attempts = 0;
};

bool available();
HandoffInfo read_handoff();
// Called once after the firmware has run stably to clear the unconfirmed-boot counter.
void confirm();
// Request µBL to stay in DroneCAN mode and fetch an image from server_node_id:path on next reset.
void request_firmware_update(uint8_t own_node_id, uint32_t can_bitrate,
                             uint8_t server_node_id, const char* path);

const char* board_name();
uint16_t board_id();
uint8_t hw_version_major();
uint8_t hw_version_minor();
uint8_t sw_version_major();
uint8_t sw_version_minor();
uint32_t git_hash();
uint64_t image_crc();

}  // namespace airspeed::mubl
