// Persistent DroneCAN runtime configuration with CRC-32 ping-pong flash
// storage.
#pragma once

#include <cstddef>
#include <cstdint>

#include "mucore/hal/interfaces.hpp"

namespace airspeed {

enum class ParamType : uint8_t {
  integer = 0,
  real = 1,
};

enum class ParamId : uint8_t {
  can_node_id = 0,  // 0 = use µBL bootloader-allocated node ID, 1..127 = static
                    // node ID override
  can_bitrate,      // 0 = use µBL handoff bitrate (or autobaud on SWD); else
                    // 125k..1M
  pubp_raw,  // RawAirData publish period in us (0 = disabled, default 50000 =
             // 20 Hz)
  pubp_tas,  // TrueAirspeed publish period in us (0 = disabled, default 50000 =
             // 20 Hz)
  pubp_ias,  // IndicatedAirspeed publish period in us (0 = disabled, default
             // 50000 = 20 Hz)
  lpf_cutoff_hz,    // Differential pressure 2nd-order Butterworth LPF cutoff in
                    // Hz (0 = bypass)
  press_range_pa,   // Symmetric differential full-scale range +/-Pa (6894.757 =
                    // MS4525DO 1 PSI)
  press_offset_pa,  // Persistent zero-pressure offset subtracted from raw dP
                    // (Pa)
  press_scale,      // Pitot installation calibration scale factor applied to dP
  sensor_type,      // 0 = Type A (10-90%), 1 = Type B (5-95%)
  auto_zero,        // 0 = off, 1 = safe cold-boot auto-zero, 2 = unconditional
                    // startup auto-zero
  use_sens_temp,    // 0 = ISA fallback for TAS, 1 = use sensor temperature when
                    // CAN temp absent
  count
};

inline constexpr size_t param_count = static_cast<size_t>(ParamId::count);

struct ParamDesc {
  ParamId id;
  ParamType type;
  const char* name;
  int32_t def_int;
  int32_t min_int;
  int32_t max_int;
  float def_real;
  float min_real;
  float max_real;
};

struct ParamSlot {
  int32_t i = 0;
  float f = 0.0f;
};

struct Config {
  uint32_t magic = 0x41535044U;  // "ASPD"
  uint16_t version = 1;
  uint16_t reserved = 0;
  uint32_t seq = 0;  // monotonically incremented on each flash save
  ParamSlot slots[param_count]{};
  uint32_t crc32_val = 0;

  static Config defaults();
  void clamp();
  bool valid() const;
  void update_crc();

  int32_t get_int(ParamId id) const { return slots[static_cast<size_t>(id)].i; }
  float get_real(ParamId id) const { return slots[static_cast<size_t>(id)].f; }
  bool set_int(ParamId id, int64_t value);
  bool set_real(ParamId id, float value);

  static const ParamDesc* describe(size_t index);
  static const ParamDesc* find_by_name(const char* name, size_t len);
  static bool valid_can_bitrate(int64_t bitrate);
};

// Load newest valid config from ping-pong flash pages; returns false and leaves
// out=defaults if blank.
bool config_load(const mucore::hal::FlashStorage& flash, Config& out);
// Atomically save config to the alternate flash page with incremented sequence
// number.
bool config_save(mucore::hal::FlashStorage& flash, Config& cfg);
// Erase all config flash pages and reset cfg to factory defaults.
bool config_erase(mucore::hal::FlashStorage& flash, Config& cfg);

}  // namespace airspeed
