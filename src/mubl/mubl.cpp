#include "mubl/mubl.hpp"

#include "mubl/board.h"
#include "mubl_config.h"
#include "mubl_app.h"

namespace airspeed::mubl {

namespace {

// ArduPilot/µBL unsigned application descriptor stamped post-build by third_party/mubl/tools/mubl_image.py.
// Read through volatile so the compiler does not fold pre-stamp zeros into constants.
struct AppDescriptor {
    uint8_t magic[8];
    uint32_t image_crc1;
    uint32_t image_crc2;
    uint32_t image_size;
    uint32_t git_hash;
    uint8_t version_major;
    uint8_t version_minor;
    uint16_t board_id;
    uint8_t reserved[8];
};
static_assert(sizeof(AppDescriptor) == 36, "µBL AppDescriptor must be 36 bytes");

__attribute__((section(".app_descriptor"), used)) const volatile AppDescriptor descriptor = {
    {0x40, 0xA2, 0xE4, 0xF1, 0x64, 0x68, 0x91, 0x06},
    0,
    0,
    0,
    AIRSPEED_GIT_HASH,
    AIRSPEED_VERSION_MAJOR,
    AIRSPEED_VERSION_MINOR,
    MUBL_BOARD_ID,
    {},
};

}  // namespace

bool available() { return true; }

HandoffInfo read_handoff()
{
    HandoffInfo out{};
    mubl_info_t info{};
    out.valid = mubl_app_info(&info);
    if (out.valid) {
        if (info.can_bitrate == 1000000U || info.can_bitrate == 500000U ||
            info.can_bitrate == 250000U || info.can_bitrate == 125000U) {
            out.can_bitrate = info.can_bitrate;
        }
        if (info.can_node_id <= 127U) {
            out.can_node_id = info.can_node_id;
        }
        out.boot_attempts = info.boot_attempts;
    }
    return out;
}

void confirm() { mubl_app_confirm(); }

void request_firmware_update(uint8_t own_node_id, uint32_t can_bitrate,
                             uint8_t server_node_id, const char* path)
{
    mubl_app_request(MUBL_LINK_DRONECAN, own_node_id, can_bitrate, server_node_id, path, 0, 0);
}

const char* board_name() { return MUBL_BOARD_NAME; }
uint16_t board_id() { return MUBL_BOARD_ID; }
uint8_t hw_version_major() { return MUBL_HW_VERSION_MAJOR; }
uint8_t hw_version_minor() { return MUBL_HW_VERSION_MINOR; }
uint8_t sw_version_major() { return AIRSPEED_VERSION_MAJOR; }
uint8_t sw_version_minor() { return AIRSPEED_VERSION_MINOR; }
uint32_t git_hash() { return AIRSPEED_GIT_HASH; }

uint64_t image_crc()
{
    const uint64_t lo = descriptor.image_crc1;
    const uint64_t hi = descriptor.image_crc2;
    return lo | (hi << 32);
}

}  // namespace airspeed::mubl
