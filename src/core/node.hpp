// Portable DroneCAN airspeed sensor node built on sfwa/dronecan.
// Owns transport state, NodeStatus, GetNodeInfo, param.GetSet /
// param.ExecuteOpcode, RestartNode, file.BeginFirmwareUpdate, StaticPressure /
// StaticTemperature reception, and RawAirData / IAS / TAS publishing. Dynamic
// node ID allocation is performed exclusively by µBL prior to booting the app.
#pragma once

#include <cstddef>
#include <cstdint>

#include "core/airspeed_math.hpp"
#include "core/config.hpp"
#include "dronecan.h"
#include "mucore/hal/interfaces.hpp"

namespace airspeed {

struct NodeIdentity {
  const char* name = "com.thiemar.p7000d-v1";
  uint8_t hw_version_major = 1;
  uint8_t hw_version_minor = 0;
  uint8_t sw_version_major = 1;
  uint8_t sw_version_minor = 0;
  uint32_t vcs_commit = 0;
  uint64_t image_crc = 0;
  uint8_t unique_id[16]{};
};

struct AirDataSnapshot {
  bool valid = false;
  float diff_pressure_pa = 0.0f;  // filtered, offset-corrected, scaled dP (Pa)
  float diff_pressure_var_pa2 = 1.0f;      // estimated variance (Pa^2)
  float sensor_temp_k = math::isa_temp_k;  // MS4525DO 11-bit temperature (K)
  uint64_t timestamp_us = 0;
};

struct NodeStatusInput {
  bool sensor_healthy = false;
  bool zero_cal_done = false;
  math::ZeroCalState zero_cal_state = math::ZeroCalState::collecting;
  bool can_errors = false;
  bool hse_fallback = false;
  bool prev_fault = false;
  uint8_t recovery_count = 0;
};

struct ExternalAtmosphere {
  float static_pressure_pa = math::isa_pressure_pa;
  float static_pressure_var_pa2 = 2500.0f;  // 50 Pa std-dev fallback
  float static_temp_k = math::isa_temp_k;
  float static_temp_var_k2 = 100.0f;  // 10 K std-dev fallback
  bool pressure_fresh = false;
  bool temp_fresh = false;
};

enum class RestartAction : uint8_t {
  none = 0,
  reboot = 1,
  firmware_update = 2,
};

struct FirmwareUpdateRequest {
  uint8_t server_node_id = 0;
  char path[201]{};
};

class AirspeedNode {
 public:
  static constexpr uint16_t tx_capacity = 32;
  static constexpr size_t arena_bytes = 3840;
  static constexpr uint64_t ext_airdata_timeout_us =
      5000000ULL;  // 5 s freshness window

  using ConfigChangedCallback = void (*)(const Config&, void* user);

  // Requires a valid allocated node_id in [1, 127]; returns false otherwise.
  bool init(Config& config, mucore::hal::FlashStorage* flash,
            const NodeIdentity& identity, uint8_t node_id, uint64_t now_us);

  void set_config_callback(ConfigChangedCallback cb, void* user) {
    cfg_cb_ = cb;
    cfg_user_ = user;
  }

  // Feed a received 29-bit CAN frame into the DroneCAN transport.
  void receive(uint32_t can_id, const uint8_t* data, size_t len,
               uint64_t rx_mono_us);

  // Periodic tick (call at >= 100 Hz): updates NodeStatus, transport timers,
  // and schedules RawAirData / IndicatedAirspeed / TrueAirspeed publications.
  void tick(const NodeStatusInput& status, const AirDataSnapshot& air,
            uint64_t now_us);

  const dc_frame_t* peek_tx(uint64_t now_us);
  void pop_tx();
  bool tx_empty();

  uint8_t node_id() const { return node_.node_id; }
  ExternalAtmosphere external_atmosphere(uint64_t now_us) const;
  RestartAction pending_restart() const { return restart_; }
  const FirmwareUpdateRequest& update_request() const { return update_req_; }
  const dc_node_stats_t& transport_stats() const { return node_.stats; }

 private:
  static void on_static_pressure_(dc_node_t* node, const dc_transfer_t* t,
                                  void* user);
  static void on_static_temp_(dc_node_t* node, const dc_transfer_t* t,
                              void* user);
  static void on_param_getset_(dc_node_t* node, const dc_transfer_t* t,
                               void* user);
  static void on_param_opcode_(dc_node_t* node, const dc_transfer_t* t,
                               void* user);
  static void on_restart_(dc_node_t* node, const dc_transfer_t* t, void* user);
  static void on_begin_update_(dc_node_t* node, const dc_transfer_t* t,
                               void* user);

  void publish_raw_air_data_(const AirDataSnapshot& air, uint64_t now_us);
  void publish_ias_(const AirDataSnapshot& air, uint64_t now_us);
  void publish_tas_(const AirDataSnapshot& air, const ExternalAtmosphere& atm,
                    uint64_t now_us);

  // Zero-initialized members so static AirspeedNode instances live in .bss
  // rather than .data; init() populates all non-zero defaults explicitly.
  Config* config_ = nullptr;
  mucore::hal::FlashStorage* flash_ = nullptr;
  dc_node_t node_{};
  dc_services_t services_{};
  dc_subscription_t subs_[7]{};
  alignas(8) uint8_t arena_[arena_bytes]{};

  uint64_t now_us_ = 0;

  // External static pressure / temperature subscribed from CAN for TAS.
  float ext_pressure_pa_ = 0.0f;
  float ext_pressure_var_pa2_ = 0.0f;
  uint64_t ext_pressure_ts_us_ = 0;
  bool ext_pressure_seen_ = false;

  float ext_temp_k_ = 0.0f;
  float ext_temp_var_k2_ = 0.0f;
  uint64_t ext_temp_ts_us_ = 0;
  bool ext_temp_seen_ = false;

  // Publication schedule timestamps.
  uint64_t next_raw_us_ = 0;
  uint64_t next_ias_us_ = 0;
  uint64_t next_tas_us_ = 0;

  RestartAction restart_ = RestartAction::none;
  FirmwareUpdateRequest update_req_{};

  ConfigChangedCallback cfg_cb_ = nullptr;
  void* cfg_user_ = nullptr;
};

}  // namespace airspeed
