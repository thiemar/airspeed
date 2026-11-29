#include "core/node.hpp"

#include <cmath>
#include <cstring>

namespace airspeed {

namespace {

constexpr bool classic_tao = true;

// DroneCAN transfer priorities (0 = highest, 31 = lowest).
constexpr uint8_t prio_airdata =
    16;  // medium priority (matches DroneCAN spec for air data)

float clamp_f16(float v) {
  if (!std::isfinite(v) || v > 65504.0f || v < -65504.0f) {
    return std::nanf("");
  }
  return v;
}

void copy_bytes(uint8_t* dst, uint8_t& out_len, size_t max_len,
                const char* src) {
  size_t n = std::strlen(src);
  if (n > max_len) n = max_len;
  for (size_t i = 0; i < n; i++) {
    dst[i] = static_cast<uint8_t>(src[i]);
  }
  out_len = static_cast<uint8_t>(n);
}

// Vendor-specific 16-bit status bitmap in NodeStatus:
//   bits  0..3: sensor power-cycle recovery count (saturated at 15)
//   bits  4..5: zero-calibration state (0=collecting, 1=accepted, 2=rejected,
//   3=skipped) bit      6: sensor healthy bit      7: external StaticPressure
//   active bit      8: external StaticTemperature active bit      9: CAN error
//   warning / bus-off bit     10: HSE clock fallback (running on HSI 64 MHz)
//   bit     11: previous fault record captured in .noinit
uint16_t encode_vendor_status(const NodeStatusInput& s,
                              const ExternalAtmosphere& atm) {
  uint16_t code =
      static_cast<uint16_t>(s.recovery_count > 15U ? 15U : s.recovery_count);
  code |= static_cast<uint16_t>((static_cast<uint8_t>(s.zero_cal_state) & 0x03U)
                                << 4);
  if (s.sensor_healthy) code |= static_cast<uint16_t>(1U << 6);
  if (atm.pressure_fresh) code |= static_cast<uint16_t>(1U << 7);
  if (atm.temp_fresh) code |= static_cast<uint16_t>(1U << 8);
  if (s.can_errors) code |= static_cast<uint16_t>(1U << 9);
  if (s.hse_fallback) code |= static_cast<uint16_t>(1U << 10);
  if (s.prev_fault) code |= static_cast<uint16_t>(1U << 11);
  return code;
}

}  // namespace

bool AirspeedNode::init(Config& config, mucore::hal::FlashStorage* flash,
                        const NodeIdentity& identity, uint8_t node_id,
                        uint64_t now_us) {
  if (node_id == 0U || node_id > 127U) {
    return false;
  }

  config_ = &config;
  flash_ = flash;
  now_us_ = now_us;
  restart_ = RestartAction::none;
  update_req_ = FirmwareUpdateRequest{};

  ext_pressure_seen_ = false;
  ext_temp_seen_ = false;
  ext_pressure_pa_ = math::isa_pressure_pa;
  ext_pressure_var_pa2_ = 2500.0f;
  ext_temp_k_ = math::isa_temp_k;
  ext_temp_var_k2_ = 100.0f;

  next_raw_us_ = now_us;
  next_ias_us_ = now_us;
  next_tas_us_ = now_us;

  std::memset(&services_, 0, sizeof(services_));
  services_.info.status.health = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_WARNING;
  services_.info.status.mode = UAVCAN_PROTOCOL_NODESTATUS_MODE_INITIALIZATION;
  services_.info.software_version.major = identity.sw_version_major;
  services_.info.software_version.minor = identity.sw_version_minor;
  services_.info.software_version.optional_field_flags =
      UAVCAN_PROTOCOL_SOFTWAREVERSION_OPTIONAL_FIELD_FLAG_VCS_COMMIT |
      UAVCAN_PROTOCOL_SOFTWAREVERSION_OPTIONAL_FIELD_FLAG_IMAGE_CRC;
  services_.info.software_version.vcs_commit = identity.vcs_commit;
  services_.info.software_version.image_crc = identity.image_crc;
  services_.info.hardware_version.major = identity.hw_version_major;
  services_.info.hardware_version.minor = identity.hw_version_minor;
  std::memcpy(services_.info.hardware_version.unique_id, identity.unique_id,
              sizeof(services_.info.hardware_version.unique_id));
  copy_bytes(services_.info.name.data, services_.info.name.len,
             sizeof(services_.info.name.data), identity.name);

  services_.status_period_ms = 1000;

  const dc_subscription_t sub_list[7] = {
      DC_SERVICES_SUBSCRIPTIONS(&services_),
      {DC_TRANSFER_MESSAGE, UAVCAN_EQUIPMENT_AIR_DATA_STATICPRESSURE_ID,
       UAVCAN_EQUIPMENT_AIR_DATA_STATICPRESSURE_CRC_SEED,
       UAVCAN_EQUIPMENT_AIR_DATA_STATICPRESSURE_MAX_SIZE, 2,
       on_static_pressure_, this},
      {DC_TRANSFER_MESSAGE, UAVCAN_EQUIPMENT_AIR_DATA_STATICTEMPERATURE_ID,
       UAVCAN_EQUIPMENT_AIR_DATA_STATICTEMPERATURE_CRC_SEED,
       UAVCAN_EQUIPMENT_AIR_DATA_STATICTEMPERATURE_MAX_SIZE, 2, on_static_temp_,
       this},
      {DC_TRANSFER_REQUEST, UAVCAN_PROTOCOL_PARAM_GETSET_REQUEST_ID,
       UAVCAN_PROTOCOL_PARAM_GETSET_REQUEST_CRC_SEED,
       UAVCAN_PROTOCOL_PARAM_GETSET_REQUEST_MAX_SIZE, 2, on_param_getset_,
       this},
      {DC_TRANSFER_REQUEST, UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_ID,
       UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_CRC_SEED,
       UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_MAX_SIZE, 2,
       on_param_opcode_, this},
      {DC_TRANSFER_REQUEST, UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_ID,
       UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_CRC_SEED,
       UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_MAX_SIZE, 2, on_restart_, this},
      {DC_TRANSFER_REQUEST, UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_ID,
       UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_CRC_SEED,
       UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_MAX_SIZE, 1,
       on_begin_update_, this},
  };
  std::memcpy(subs_, sub_list, sizeof(subs_));

  dc_node_config_t cfg{};
  cfg.node_id = node_id;
  cfg.interfaces = 1;
  cfg.tx_capacity = tx_capacity;
  cfg.tid_slots = 12;
  cfg.subscriptions = subs_;
  cfg.subscription_count = sizeof(subs_) / sizeof(subs_[0]);

  if (dc_node_arena_size(&cfg) > sizeof(arena_)) {
    return false;
  }
  if (dc_node_init(&node_, &cfg, arena_, sizeof(arena_)) != DC_OK) {
    return false;
  }
  dc_services_init(&services_, &node_, now_us);
  return true;
}

void AirspeedNode::receive(uint32_t can_id, const uint8_t* data, size_t len,
                           uint64_t rx_mono_us) {
  now_us_ = rx_mono_us;
  dc_frame_t frame{};
  frame.id = can_id & 0x1FFFFFFFU;
  frame.len = static_cast<uint8_t>(len > 8U ? 8U : len);
  frame.iface = 0;
  frame.flags = 0;
  if (frame.len > 0U && data != nullptr) {
    std::memcpy(frame.data, data, frame.len);
  }
  (void)dc_rx_frame(&node_, &frame, rx_mono_us);
}

ExternalAtmosphere AirspeedNode::external_atmosphere(uint64_t now_us) const {
  ExternalAtmosphere atm{};
  if (ext_pressure_seen_ &&
      (now_us - ext_pressure_ts_us_) <= ext_airdata_timeout_us) {
    atm.static_pressure_pa = ext_pressure_pa_;
    atm.static_pressure_var_pa2 = ext_pressure_var_pa2_;
    atm.pressure_fresh = true;
  }
  if (ext_temp_seen_ && (now_us - ext_temp_ts_us_) <= ext_airdata_timeout_us) {
    atm.static_temp_k = ext_temp_k_;
    atm.static_temp_var_k2 = ext_temp_var_k2_;
    atm.temp_fresh = true;
  }
  return atm;
}

void AirspeedNode::tick(const NodeStatusInput& status,
                        const AirDataSnapshot& air, uint64_t now_us) {
  now_us_ = now_us;
  const ExternalAtmosphere atm = external_atmosphere(now_us);

  if (restart_ != RestartAction::none) {
    services_.info.status.mode = UAVCAN_PROTOCOL_NODESTATUS_MODE_OFFLINE;
  } else if (!status.zero_cal_done) {
    services_.info.status.mode = UAVCAN_PROTOCOL_NODESTATUS_MODE_INITIALIZATION;
  } else {
    services_.info.status.mode = UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL;
  }

  if (!status.sensor_healthy) {
    services_.info.status.health =
        status.zero_cal_done ? UAVCAN_PROTOCOL_NODESTATUS_HEALTH_ERROR
                             : UAVCAN_PROTOCOL_NODESTATUS_HEALTH_WARNING;
  } else if (status.can_errors || status.hse_fallback || status.prev_fault) {
    services_.info.status.health = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_WARNING;
  } else {
    services_.info.status.health = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK;
  }

  services_.info.status.vendor_specific_status_code =
      encode_vendor_status(status, atm);

  dc_node_tick(&node_, now_us);
  dc_services_tick(&services_, now_us);

  if (node_.node_id == 0U || config_ == nullptr || !air.valid ||
      !status.sensor_healthy || !status.zero_cal_done ||
      restart_ != RestartAction::none) {
    return;
  }

  const int32_t raw_us = config_->get_int(ParamId::pubp_raw);
  if (raw_us > 0 && now_us >= next_raw_us_) {
    publish_raw_air_data_(air, now_us);
    const uint64_t period = static_cast<uint64_t>(raw_us);
    next_raw_us_ = (now_us - next_raw_us_ > period) ? (now_us + period)
                                                    : (next_raw_us_ + period);
  }

  const int32_t ias_us = config_->get_int(ParamId::pubp_ias);
  if (ias_us > 0 && now_us >= next_ias_us_) {
    publish_ias_(air, now_us);
    const uint64_t period = static_cast<uint64_t>(ias_us);
    next_ias_us_ = (now_us - next_ias_us_ > period) ? (now_us + period)
                                                    : (next_ias_us_ + period);
  }

  const int32_t tas_us = config_->get_int(ParamId::pubp_tas);
  if (tas_us > 0 && now_us >= next_tas_us_) {
    publish_tas_(air, atm, now_us);
    const uint64_t period = static_cast<uint64_t>(tas_us);
    next_tas_us_ = (now_us - next_tas_us_ > period) ? (now_us + period)
                                                    : (next_tas_us_ + period);
  }
}

void AirspeedNode::publish_raw_air_data_(const AirDataSnapshot& air,
                                         uint64_t now_us) {
  struct uavcan_equipment_air_data_RawAirData msg{};
  msg.flags = 0U;  // SPD001_r2 has no pitot heater
  msg.static_pressure = std::nanf("");
  msg.differential_pressure = air.diff_pressure_pa;
  msg.static_pressure_sensor_temperature = std::nanf("");
  const float sens_t = clamp_f16(air.sensor_temp_k);
  msg.differential_pressure_sensor_temperature = sens_t;
  // Per RawAirData DSDL and ArduPilot AP_Airspeed_DroneCAN: populate
  // static_air_temperature with the pressure sensor's temperature in the
  // absence of an external OAT sensor.
  msg.static_air_temperature = sens_t;
  msg.pitot_temperature = std::nanf("");

  // Diagonal covariance [static_p, diff_p, static_temp, pitot_temp]:
  // MS4525DO temperature accuracy is ~1.5 K (variance ~2.25 K^2).
  msg.covariance.len = 4;
  msg.covariance.data[0] = std::nanf("");
  msg.covariance.data[1] = clamp_f16(air.diff_pressure_var_pa2);
  msg.covariance.data[2] = 2.25f;
  msg.covariance.data[3] = std::nanf("");

  uint8_t buf[UAVCAN_EQUIPMENT_AIR_DATA_RAWAIRDATA_MAX_SIZE];
  const int32_t n =
      dc_encode_uavcan_equipment_air_data_RawAirData(&msg, buf, classic_tao);
  if (n >= 0) {
    (void)dc_publish(&node_, UAVCAN_EQUIPMENT_AIR_DATA_RAWAIRDATA_ID,
                     UAVCAN_EQUIPMENT_AIR_DATA_RAWAIRDATA_CRC_SEED,
                     prio_airdata, buf, static_cast<uint16_t>(n), now_us);
  }
}

void AirspeedNode::publish_ias_(const AirDataSnapshot& air, uint64_t now_us) {
  const float ias = math::indicated_airspeed(air.diff_pressure_pa);
  const float var = math::airspeed_variance(ias, air.diff_pressure_var_pa2,
                                            math::isa_pressure_pa, 0.0f,
                                            math::isa_temp_k, 0.0f);

  struct uavcan_equipment_air_data_IndicatedAirspeed msg{};
  msg.indicated_airspeed = clamp_f16(ias);
  msg.indicated_airspeed_variance = clamp_f16(var);

  uint8_t buf[UAVCAN_EQUIPMENT_AIR_DATA_INDICATEDAIRSPEED_MAX_SIZE];
  const int32_t n = dc_encode_uavcan_equipment_air_data_IndicatedAirspeed(
      &msg, buf, classic_tao);
  if (n >= 0) {
    (void)dc_publish(&node_, UAVCAN_EQUIPMENT_AIR_DATA_INDICATEDAIRSPEED_ID,
                     UAVCAN_EQUIPMENT_AIR_DATA_INDICATEDAIRSPEED_CRC_SEED,
                     prio_airdata, buf, static_cast<uint16_t>(n), now_us);
  }
}

void AirspeedNode::publish_tas_(const AirDataSnapshot& air,
                                const ExternalAtmosphere& atm,
                                uint64_t now_us) {
  float temp_k = atm.static_temp_k;
  float temp_var = atm.static_temp_var_k2;
  if (!atm.temp_fresh && config_ != nullptr &&
      config_->get_int(ParamId::use_sens_temp) != 0 &&
      std::isfinite(air.sensor_temp_k) &&
      air.sensor_temp_k >= math::min_static_temp_k &&
      air.sensor_temp_k <= math::max_static_temp_k) {
    temp_k = air.sensor_temp_k;
    temp_var =
        9.0f;  // ~3 K uncertainty when using on-board transducer temperature
  }

  const float tas = math::airspeed_from_pressure_temp(
      air.diff_pressure_pa, atm.static_pressure_pa, temp_k);
  const float var = math::airspeed_variance(
      tas, air.diff_pressure_var_pa2, atm.static_pressure_pa,
      atm.static_pressure_var_pa2, temp_k, temp_var);

  struct uavcan_equipment_air_data_TrueAirspeed msg{};
  msg.true_airspeed = clamp_f16(tas);
  msg.true_airspeed_variance = clamp_f16(var);

  uint8_t buf[UAVCAN_EQUIPMENT_AIR_DATA_TRUEAIRSPEED_MAX_SIZE];
  const int32_t n =
      dc_encode_uavcan_equipment_air_data_TrueAirspeed(&msg, buf, classic_tao);
  if (n >= 0) {
    (void)dc_publish(&node_, UAVCAN_EQUIPMENT_AIR_DATA_TRUEAIRSPEED_ID,
                     UAVCAN_EQUIPMENT_AIR_DATA_TRUEAIRSPEED_CRC_SEED,
                     prio_airdata, buf, static_cast<uint16_t>(n), now_us);
  }
}

const dc_frame_t* AirspeedNode::peek_tx(uint64_t now_us) {
  return dc_tx_peek(&node_, 0, now_us);
}

void AirspeedNode::pop_tx() { dc_tx_pop(&node_, 0); }

bool AirspeedNode::tx_empty() { return dc_tx_peek(&node_, 0, 0) == nullptr; }

void AirspeedNode::on_static_pressure_(dc_node_t*, const dc_transfer_t* t,
                                       void* user) {
  auto* self = static_cast<AirspeedNode*>(user);
  struct uavcan_equipment_air_data_StaticPressure msg{};
  if (dc_decode_uavcan_equipment_air_data_StaticPressure(
          t->payload, t->length, &msg, classic_tao) < 0) {
    return;
  }
  if (!std::isfinite(msg.static_pressure) ||
      msg.static_pressure < math::min_static_pressure_pa ||
      msg.static_pressure > math::max_static_pressure_pa) {
    return;
  }
  self->ext_pressure_pa_ = msg.static_pressure;
  self->ext_pressure_var_pa2_ = (std::isfinite(msg.static_pressure_variance) &&
                                 msg.static_pressure_variance >= 0.0f)
                                    ? msg.static_pressure_variance
                                    : 2500.0f;
  self->ext_pressure_ts_us_ = t->timestamp_us;
  self->ext_pressure_seen_ = true;
}

void AirspeedNode::on_static_temp_(dc_node_t*, const dc_transfer_t* t,
                                   void* user) {
  auto* self = static_cast<AirspeedNode*>(user);
  struct uavcan_equipment_air_data_StaticTemperature msg{};
  if (dc_decode_uavcan_equipment_air_data_StaticTemperature(
          t->payload, t->length, &msg, classic_tao) < 0) {
    return;
  }
  if (!std::isfinite(msg.static_temperature) ||
      msg.static_temperature < math::min_static_temp_k ||
      msg.static_temperature > math::max_static_temp_k) {
    return;
  }
  self->ext_temp_k_ = msg.static_temperature;
  self->ext_temp_var_k2_ = (std::isfinite(msg.static_temperature_variance) &&
                            msg.static_temperature_variance >= 0.0f)
                               ? msg.static_temperature_variance
                               : 4.0f;
  self->ext_temp_ts_us_ = t->timestamp_us;
  self->ext_temp_seen_ = true;
}

void AirspeedNode::on_param_getset_(dc_node_t* node, const dc_transfer_t* t,
                                    void* user) {
  auto* self = static_cast<AirspeedNode*>(user);
  struct uavcan_protocol_param_GetSetRequest req{};
  if (dc_decode_uavcan_protocol_param_GetSetRequest(t->payload, t->length, &req,
                                                    classic_tao) < 0) {
    return;
  }

  struct uavcan_protocol_param_GetSetResponse resp{};
  resp.value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_EMPTY;
  resp.default_value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_EMPTY;
  resp.min_value.union_tag = UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_EMPTY;
  resp.max_value.union_tag = UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_EMPTY;

  const ParamDesc* desc = nullptr;
  if (req.name.len > 0U) {
    desc = Config::find_by_name(reinterpret_cast<const char*>(req.name.data),
                                req.name.len);
  } else {
    desc = Config::describe(req.index);
  }

  if (desc != nullptr && self->config_ != nullptr) {
    bool changed = false;
    // Per DroneCAN param.GetSet: only modify when request carries a non-empty
    // value.
    if (desc->type == ParamType::integer) {
      if (req.value.union_tag == UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE) {
        changed = self->config_->set_int(desc->id, req.value.integer_value);
      } else if (req.value.union_tag ==
                 UAVCAN_PROTOCOL_PARAM_VALUE_BOOLEAN_VALUE) {
        changed =
            self->config_->set_int(desc->id, req.value.boolean_value ? 1 : 0);
      } else if (req.value.union_tag ==
                     UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE &&
                 std::isfinite(req.value.real_value) &&
                 req.value.real_value >= -2147483520.0f &&
                 req.value.real_value <= 2147483520.0f) {
        const float r = req.value.real_value;
        const int32_t rounded =
            static_cast<int32_t>(r >= 0.0f ? (r + 0.5f) : (r - 0.5f));
        changed = self->config_->set_int(desc->id, rounded);
      }
    } else {
      if (req.value.union_tag == UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE) {
        changed = self->config_->set_real(desc->id, req.value.real_value);
      } else if (req.value.union_tag ==
                 UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE) {
        changed = self->config_->set_real(
            desc->id, static_cast<float>(req.value.integer_value));
      }
    }

    if (changed && self->cfg_cb_ != nullptr) {
      self->cfg_cb_(*self->config_, self->cfg_user_);
    }

    if (desc->type == ParamType::integer) {
      resp.value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE;
      resp.value.integer_value = self->config_->get_int(desc->id);
      resp.default_value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE;
      resp.default_value.integer_value = desc->def_int;
      resp.min_value.union_tag =
          UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_INTEGER_VALUE;
      resp.min_value.integer_value = desc->min_int;
      resp.max_value.union_tag =
          UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_INTEGER_VALUE;
      resp.max_value.integer_value = desc->max_int;
    } else {
      resp.value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE;
      resp.value.real_value = self->config_->get_real(desc->id);
      resp.default_value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE;
      resp.default_value.real_value = desc->def_real;
      resp.min_value.union_tag = UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_REAL_VALUE;
      resp.min_value.real_value = desc->min_real;
      resp.max_value.union_tag = UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_REAL_VALUE;
      resp.max_value.real_value = desc->max_real;
    }
    copy_bytes(resp.name.data, resp.name.len, sizeof(resp.name.data),
               desc->name);
  }

  uint8_t buf[UAVCAN_PROTOCOL_PARAM_GETSET_RESPONSE_MAX_SIZE];
  const int32_t n =
      dc_encode_uavcan_protocol_param_GetSetResponse(&resp, buf, classic_tao);
  if (n >= 0) {
    (void)dc_respond(node, t, UAVCAN_PROTOCOL_PARAM_GETSET_RESPONSE_CRC_SEED,
                     buf, static_cast<uint16_t>(n), self->now_us_);
  }
}

void AirspeedNode::on_param_opcode_(dc_node_t* node, const dc_transfer_t* t,
                                    void* user) {
  auto* self = static_cast<AirspeedNode*>(user);
  struct uavcan_protocol_param_ExecuteOpcodeRequest req{};
  if (dc_decode_uavcan_protocol_param_ExecuteOpcodeRequest(
          t->payload, t->length, &req, classic_tao) < 0) {
    return;
  }

  struct uavcan_protocol_param_ExecuteOpcodeResponse resp{};
  resp.ok = false;

  if (self->config_ != nullptr && self->flash_ != nullptr) {
    if (req.opcode == UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_SAVE) {
      resp.ok = config_save(*self->flash_, *self->config_);
    } else if (req.opcode ==
               UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_ERASE) {
      resp.ok = config_erase(*self->flash_, *self->config_);
      if (resp.ok && self->cfg_cb_ != nullptr) {
        self->cfg_cb_(*self->config_, self->cfg_user_);
      }
    }
  }

  uint8_t buf[UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_RESPONSE_MAX_SIZE];
  const int32_t n = dc_encode_uavcan_protocol_param_ExecuteOpcodeResponse(
      &resp, buf, classic_tao);
  if (n >= 0) {
    (void)dc_respond(node, t,
                     UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_RESPONSE_CRC_SEED, buf,
                     static_cast<uint16_t>(n), self->now_us_);
  }
}

void AirspeedNode::on_restart_(dc_node_t* node, const dc_transfer_t* t,
                               void* user) {
  auto* self = static_cast<AirspeedNode*>(user);
  struct uavcan_protocol_RestartNodeRequest req{};
  if (dc_decode_uavcan_protocol_RestartNodeRequest(t->payload, t->length, &req,
                                                   classic_tao) < 0) {
    return;
  }

  struct uavcan_protocol_RestartNodeResponse resp{};
  resp.ok =
      (req.magic_number == UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_MAGIC_NUMBER);
  if (resp.ok && self->restart_ == RestartAction::none) {
    self->restart_ = RestartAction::reboot;
  }

  uint8_t buf[UAVCAN_PROTOCOL_RESTARTNODE_RESPONSE_MAX_SIZE];
  const int32_t n =
      dc_encode_uavcan_protocol_RestartNodeResponse(&resp, buf, classic_tao);
  if (n >= 0) {
    (void)dc_respond(node, t, UAVCAN_PROTOCOL_RESTARTNODE_RESPONSE_CRC_SEED,
                     buf, static_cast<uint16_t>(n), self->now_us_);
  }
}

void AirspeedNode::on_begin_update_(dc_node_t* node, const dc_transfer_t* t,
                                    void* user) {
  auto* self = static_cast<AirspeedNode*>(user);
  struct uavcan_protocol_file_BeginFirmwareUpdateRequest req{};
  if (dc_decode_uavcan_protocol_file_BeginFirmwareUpdateRequest(
          t->payload, t->length, &req, classic_tao) < 0) {
    return;
  }

  struct uavcan_protocol_file_BeginFirmwareUpdateResponse resp{};
  if (self->restart_ == RestartAction::firmware_update) {
    resp.error =
        UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_IN_PROGRESS;
  } else if (req.image_file_remote_path.path.len == 0U) {
    resp.error =
        UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_INVALID_MODE;
  } else {
    resp.error = UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_OK;
    self->update_req_.server_node_id =
        (req.source_node_id != 0U) ? req.source_node_id : t->source;
    size_t len = req.image_file_remote_path.path.len;
    if (len >= sizeof(self->update_req_.path))
      len = sizeof(self->update_req_.path) - 1U;
    std::memcpy(self->update_req_.path, req.image_file_remote_path.path.data,
                len);
    self->update_req_.path[len] = '\0';
    self->restart_ = RestartAction::firmware_update;
  }

  uint8_t buf[UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_MAX_SIZE];
  const int32_t n = dc_encode_uavcan_protocol_file_BeginFirmwareUpdateResponse(
      &resp, buf, classic_tao);
  if (n >= 0) {
    (void)dc_respond(node, t,
                     UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_CRC_SEED,
                     buf, static_cast<uint16_t>(n), self->now_us_);
  }
}

}  // namespace airspeed
