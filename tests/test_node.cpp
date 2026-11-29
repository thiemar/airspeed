#include "check.hpp"

#include <cmath>
#include <cstring>
#include <vector>

#include "core/node.hpp"

namespace {

using namespace airspeed;

class FakeFlash : public mucore::hal::FlashStorage {
public:
    FakeFlash() { std::memset(mem_, 0xFF, sizeof(mem_)); }
    size_t page_size() const override { return 2048U; }
    size_t page_count() const override { return 2U; }
    bool read(size_t page, size_t offset, uint8_t* out, size_t n) const override
    {
        if (page >= 2U || offset + n > 2048U) return false;
        std::memcpy(out, &mem_[page][offset], n);
        return true;
    }
    bool erase_page(size_t page) override
    {
        if (page >= 2U) return false;
        std::memset(mem_[page], 0xFF, 2048U);
        return true;
    }
    bool program(size_t page, size_t offset, const uint8_t* data, size_t n) override
    {
        if (page >= 2U || (offset & 1U) != 0U || offset + n > 2048U) return false;
        for (size_t i = 0; i < n; i++) mem_[page][offset + i] &= data[i];
        return true;
    }

private:
    uint8_t mem_[2][2048]{};
};

// Peer DroneCAN node on the simulated bus to decode DUT traffic and send requests/broadcasts.
struct Captured {
    uint8_t transfer = 0;
    uint16_t dtid = 0;
    uint8_t source = 0;
    uint8_t tid = 0;
    std::vector<uint8_t> payload;
};

struct PeerBus {
    dc_node_t peer{};
    dc_subscription_t subs[9]{};
    alignas(8) uint8_t arena[8192]{};
    std::vector<Captured> rx;
    bool saw_anonymous_tx = false;

    static void on_any(dc_node_t*, const dc_transfer_t* t, void* user)
    {
        auto* self = static_cast<PeerBus*>(user);
        Captured c{};
        c.transfer = t->transfer;
        c.dtid = t->data_type_id;
        c.source = t->source;
        c.tid = t->transfer_id;
        if (t->payload != nullptr && t->length > 0U) {
            c.payload.assign(t->payload, t->payload + t->length);
        }
        self->rx.push_back(c);
    }

    bool init(uint8_t peer_id)
    {
        const dc_subscription_t list[9] = {
            {DC_TRANSFER_MESSAGE, UAVCAN_PROTOCOL_NODESTATUS_ID, UAVCAN_PROTOCOL_NODESTATUS_CRC_SEED,
             UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE, 2, on_any, this},
            {DC_TRANSFER_MESSAGE, UAVCAN_EQUIPMENT_AIR_DATA_RAWAIRDATA_ID,
             UAVCAN_EQUIPMENT_AIR_DATA_RAWAIRDATA_CRC_SEED,
             UAVCAN_EQUIPMENT_AIR_DATA_RAWAIRDATA_MAX_SIZE, 2, on_any, this},
            {DC_TRANSFER_MESSAGE, UAVCAN_EQUIPMENT_AIR_DATA_INDICATEDAIRSPEED_ID,
             UAVCAN_EQUIPMENT_AIR_DATA_INDICATEDAIRSPEED_CRC_SEED,
             UAVCAN_EQUIPMENT_AIR_DATA_INDICATEDAIRSPEED_MAX_SIZE, 2, on_any, this},
            {DC_TRANSFER_MESSAGE, UAVCAN_EQUIPMENT_AIR_DATA_TRUEAIRSPEED_ID,
             UAVCAN_EQUIPMENT_AIR_DATA_TRUEAIRSPEED_CRC_SEED,
             UAVCAN_EQUIPMENT_AIR_DATA_TRUEAIRSPEED_MAX_SIZE, 2, on_any, this},
            {DC_TRANSFER_RESPONSE, UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_ID,
             UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_CRC_SEED,
             UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_MAX_SIZE, 2, on_any, this},
            {DC_TRANSFER_RESPONSE, UAVCAN_PROTOCOL_PARAM_GETSET_RESPONSE_ID,
             UAVCAN_PROTOCOL_PARAM_GETSET_RESPONSE_CRC_SEED,
             UAVCAN_PROTOCOL_PARAM_GETSET_RESPONSE_MAX_SIZE, 2, on_any, this},
            {DC_TRANSFER_RESPONSE, UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_RESPONSE_ID,
             UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_RESPONSE_CRC_SEED,
             UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_RESPONSE_MAX_SIZE, 2, on_any, this},
            {DC_TRANSFER_RESPONSE, UAVCAN_PROTOCOL_RESTARTNODE_RESPONSE_ID,
             UAVCAN_PROTOCOL_RESTARTNODE_RESPONSE_CRC_SEED,
             UAVCAN_PROTOCOL_RESTARTNODE_RESPONSE_MAX_SIZE, 2, on_any, this},
            {DC_TRANSFER_RESPONSE, UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ID,
             UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_CRC_SEED,
             UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_MAX_SIZE, 2, on_any, this},
        };
        std::memcpy(subs, list, sizeof(subs));
        dc_node_config_t cfg{};
        cfg.node_id = peer_id;
        cfg.interfaces = 1;
        cfg.tx_capacity = 32;
        cfg.tid_slots = 16;
        cfg.pending_requests = 8;
        cfg.subscriptions = subs;
        cfg.subscription_count = sizeof(subs) / sizeof(subs[0]);
        return dc_node_init(&peer, &cfg, arena, sizeof(arena)) == DC_OK;
    }

    void pump(AirspeedNode& dut, uint64_t now_us)
    {
        for (int iter = 0; iter < 64; iter++) {
            bool moved = false;
            while (const dc_frame_t* f = dut.peek_tx(now_us)) {
                if ((f->id & 0x7FU) == 0U) saw_anonymous_tx = true;
                dc_frame_t copy = *f;
                copy.iface = 0;
                (void)dc_rx_frame(&peer, &copy, now_us);
                dut.pop_tx();
                moved = true;
            }
            while (const dc_frame_t* f = dc_tx_peek(&peer, 0, now_us)) {
                dut.receive(f->id, f->data, f->len, now_us);
                dc_tx_pop(&peer, 0);
                moved = true;
            }
            if (!moved) break;
        }
        dc_node_tick(&peer, now_us);
    }
};

NodeIdentity make_identity()
{
    NodeIdentity id{};
    id.name = "com.thiemar.p7000d-v1";
    id.hw_version_major = 1;
    id.hw_version_minor = 0;
    id.sw_version_major = 1;
    id.sw_version_minor = 0;
    id.vcs_commit = 0x1234ABCDU;
    id.image_crc = 0x1122334455667788ULL;
    for (uint8_t i = 0; i < 12; i++) id.unique_id[i] = static_cast<uint8_t>(0xA0U + i);
    return id;
}

void test_node_id_and_node_info()
{
    FakeFlash flash;
    Config cfg = Config::defaults();
    AirspeedNode dut;
    PeerBus bus;
    CHECK(bus.init(1));

    const NodeIdentity id = make_identity();
    // Application does not perform dynamic node ID allocation: anonymous (0) and >127 are rejected.
    CHECK(!dut.init(cfg, &flash, id, 0, 0));
    CHECK(!dut.init(cfg, &flash, id, 128, 0));

    CHECK(dut.init(cfg, &flash, id, 42, 0));
    CHECK(dut.node_id() == 42U);

    NodeStatusInput st{};
    AirDataSnapshot air{};
    uint64_t t = 0;

    // Tick and confirm no anonymous allocation frames are ever transmitted.
    for (int step = 0; step < 50; step++) {
        t += 50000;
        dut.tick(st, air, t);
        bus.pump(dut, t);
    }
    CHECK(!bus.saw_anonymous_tx);
    bus.rx.clear();

    // Send GetNodeInfo request from peer 1 -> DUT 42.
    uint8_t empty_req[1]{};
    CHECK(dc_request(&bus.peer, 42, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID,
                     UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_CRC_SEED, 16,
                     empty_req, 0, t, PeerBus::on_any, &bus) >= 0);
    bus.pump(dut, t);
    dut.tick(st, air, t);
    bus.pump(dut, t);

    bool got_info = false;
    for (const auto& c : bus.rx) {
        if (c.transfer == DC_TRANSFER_RESPONSE && c.dtid == UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_ID) {
            struct uavcan_protocol_GetNodeInfoResponse resp{};
            CHECK(dc_decode_uavcan_protocol_GetNodeInfoResponse(c.payload.data(), c.payload.size(), &resp, true) >= 0);
            CHECK(resp.name.len == std::strlen("com.thiemar.p7000d-v1"));
            CHECK(std::memcmp(resp.name.data, "com.thiemar.p7000d-v1", resp.name.len) == 0);
            CHECK(resp.software_version.major == 1 && resp.software_version.minor == 0);
            CHECK(resp.software_version.vcs_commit == 0x1234ABCDU);
            CHECK(resp.software_version.image_crc == 0x1122334455667788ULL);
            CHECK(resp.hardware_version.major == 1 && resp.hardware_version.minor == 0);
            CHECK(std::memcmp(resp.hardware_version.unique_id, id.unique_id, 16) == 0);
            got_info = true;
        }
    }
    CHECK(got_info);
}

void test_air_data_publishing_and_external_atm()
{
    FakeFlash flash;
    Config cfg = Config::defaults();
    AirspeedNode dut;
    PeerBus bus;
    CHECK(bus.init(1));
    CHECK(dut.init(cfg, &flash, make_identity(), 42, 0));

    NodeStatusInput st{};
    st.sensor_healthy = true;
    st.zero_cal_done = true;
    st.zero_cal_state = math::ZeroCalState::accepted;

    AirDataSnapshot air{};
    air.valid = true;
    air.diff_pressure_pa = 600.0f;         // ~31.3 m/s IAS
    air.diff_pressure_var_pa2 = 2.0f;
    air.sensor_temp_k = 298.15f;           // +25 C
    air.timestamp_us = 100000;

    // Publish high-altitude StaticPressure (54048 Pa ~ 5 km) and StaticTemperature (255.65 K).
    struct uavcan_equipment_air_data_StaticPressure sp{};
    sp.static_pressure = 54048.0f;
    sp.static_pressure_variance = 100.0f;
    uint8_t sp_buf[UAVCAN_EQUIPMENT_AIR_DATA_STATICPRESSURE_MAX_SIZE];
    int32_t sp_n = dc_encode_uavcan_equipment_air_data_StaticPressure(&sp, sp_buf, true);
    CHECK(dc_publish(&bus.peer, UAVCAN_EQUIPMENT_AIR_DATA_STATICPRESSURE_ID,
                     UAVCAN_EQUIPMENT_AIR_DATA_STATICPRESSURE_CRC_SEED, 16,
                     sp_buf, static_cast<uint16_t>(sp_n), 100000) >= 0);

    struct uavcan_equipment_air_data_StaticTemperature st_msg{};
    st_msg.static_temperature = 255.65f;
    st_msg.static_temperature_variance = 1.0f;
    uint8_t st_buf[UAVCAN_EQUIPMENT_AIR_DATA_STATICTEMPERATURE_MAX_SIZE];
    int32_t st_n = dc_encode_uavcan_equipment_air_data_StaticTemperature(&st_msg, st_buf, true);
    CHECK(dc_publish(&bus.peer, UAVCAN_EQUIPMENT_AIR_DATA_STATICTEMPERATURE_ID,
                     UAVCAN_EQUIPMENT_AIR_DATA_STATICTEMPERATURE_CRC_SEED, 16,
                     st_buf, static_cast<uint16_t>(st_n), 100000) >= 0);

    bus.pump(dut, 100000);
    dut.tick(st, air, 100000);
    bus.pump(dut, 100000);

    bool got_raw = false, got_ias = false, got_tas = false, got_status = false;
    float ias_val = 0.0f, tas_val = 0.0f;
    for (const auto& c : bus.rx) {
        if (c.transfer != DC_TRANSFER_MESSAGE) continue;
        if (c.dtid == UAVCAN_EQUIPMENT_AIR_DATA_RAWAIRDATA_ID) {
            struct uavcan_equipment_air_data_RawAirData m{};
            CHECK(dc_decode_uavcan_equipment_air_data_RawAirData(c.payload.data(), c.payload.size(), &m, true) >= 0);
            CHECK(m.flags == 0);
            CHECK(std::isnan(m.static_pressure));
            CHECK_NEAR(m.differential_pressure, 600.0, 0.01);
            CHECK(std::isnan(m.static_pressure_sensor_temperature));
            CHECK_NEAR(m.differential_pressure_sensor_temperature, 298.15, 0.5);
            CHECK_NEAR(m.static_air_temperature, 298.15, 0.5);
            CHECK(std::isnan(m.pitot_temperature));
            CHECK(m.covariance.len == 4);
            CHECK_NEAR(m.covariance.data[1], 2.0, 0.05);
            got_raw = true;
        } else if (c.dtid == UAVCAN_EQUIPMENT_AIR_DATA_INDICATEDAIRSPEED_ID) {
            struct uavcan_equipment_air_data_IndicatedAirspeed m{};
            CHECK(dc_decode_uavcan_equipment_air_data_IndicatedAirspeed(c.payload.data(), c.payload.size(), &m, true) >= 0);
            ias_val = m.indicated_airspeed;
            CHECK_NEAR(ias_val, math::indicated_airspeed(600.0f), 0.1);
            CHECK(std::isfinite(m.indicated_airspeed_variance) && m.indicated_airspeed_variance > 0.0f);
            got_ias = true;
        } else if (c.dtid == UAVCAN_EQUIPMENT_AIR_DATA_TRUEAIRSPEED_ID) {
            struct uavcan_equipment_air_data_TrueAirspeed m{};
            CHECK(dc_decode_uavcan_equipment_air_data_TrueAirspeed(c.payload.data(), c.payload.size(), &m, true) >= 0);
            tas_val = m.true_airspeed;
            CHECK_NEAR(tas_val, math::airspeed_from_pressure_temp(600.0f, 54048.0f, 255.65f), 0.15);
            CHECK(std::isfinite(m.true_airspeed_variance) && m.true_airspeed_variance > 0.0f);
            got_tas = true;
        } else if (c.dtid == UAVCAN_PROTOCOL_NODESTATUS_ID) {
            struct uavcan_protocol_NodeStatus m{};
            CHECK(dc_decode_uavcan_protocol_NodeStatus(c.payload.data(), c.payload.size(), &m, true) >= 0);
            CHECK(m.health == UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK);
            CHECK(m.mode == UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL);
            // Bits 6 (healthy), 7 (ext pressure), 8 (ext temp) set; zero-cal state = 1 (accepted).
            CHECK((m.vendor_specific_status_code & (1U << 6)) != 0U);
            CHECK((m.vendor_specific_status_code & (1U << 7)) != 0U);
            CHECK((m.vendor_specific_status_code & (1U << 8)) != 0U);
            got_status = true;
        }
    }
    CHECK(got_raw && got_ias && got_tas && got_status);
    CHECK(tas_val > ias_val * 1.25f);

    // Reject corrupt zero / NaN external StaticPressure; verify staleness timeout after 5 s.
    sp.static_pressure = 0.0f;
    sp_n = dc_encode_uavcan_equipment_air_data_StaticPressure(&sp, sp_buf, true);
    CHECK(dc_publish(&bus.peer, UAVCAN_EQUIPMENT_AIR_DATA_STATICPRESSURE_ID,
                     UAVCAN_EQUIPMENT_AIR_DATA_STATICPRESSURE_CRC_SEED, 16,
                     sp_buf, static_cast<uint16_t>(sp_n), 200000) >= 0);
    bus.pump(dut, 200000);
    CHECK_NEAR(dut.external_atmosphere(200000).static_pressure_pa, 54048.0, 1.0);
    CHECK(!dut.external_atmosphere(6000000).pressure_fresh);
    CHECK_NEAR(dut.external_atmosphere(6000000).static_pressure_pa, math::isa_pressure_pa, 1.0);
}

void test_params_restart_and_firmware_update()
{
    FakeFlash flash;
    Config cfg = Config::defaults();
    AirspeedNode dut;
    PeerBus bus;
    CHECK(bus.init(1));
    CHECK(dut.init(cfg, &flash, make_identity(), 42, 0));

    int cfg_cb_count = 0;
    dut.set_config_callback([](const Config&, void* u) { (*static_cast<int*>(u))++; }, &cfg_cb_count);

    NodeStatusInput st{};
    AirDataSnapshot air{};
    uint64_t t = 10000;

    // 1. Set real parameter press_range_pa = 10000.0 (Honeywell HSC 100 mbar) by name.
    {
        struct uavcan_protocol_param_GetSetRequest req{};
        const char* name = "press_range_pa";
        req.name.len = static_cast<uint8_t>(std::strlen(name));
        std::memcpy(req.name.data, name, req.name.len);
        req.value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE;
        req.value.real_value = 10000.0f;
        uint8_t buf[UAVCAN_PROTOCOL_PARAM_GETSET_REQUEST_MAX_SIZE];
        int32_t n = dc_encode_uavcan_protocol_param_GetSetRequest(&req, buf, true);
        CHECK(dc_request(&bus.peer, 42, UAVCAN_PROTOCOL_PARAM_GETSET_REQUEST_ID,
                         UAVCAN_PROTOCOL_PARAM_GETSET_REQUEST_CRC_SEED, 16,
                         buf, static_cast<uint16_t>(n), t, PeerBus::on_any, &bus) >= 0);
        bus.pump(dut, t);
        CHECK(cfg_cb_count == 1);
        CHECK_NEAR(cfg.get_real(ParamId::press_range_pa), 10000.0, 1e-3);
        bus.rx.clear();
    }

    // 2. ExecuteOpcode SAVE persists to flash.
    {
        t += 10000;
        struct uavcan_protocol_param_ExecuteOpcodeRequest req{};
        req.opcode = UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_SAVE;
        uint8_t buf[UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_MAX_SIZE];
        int32_t n = dc_encode_uavcan_protocol_param_ExecuteOpcodeRequest(&req, buf, true);
        CHECK(dc_request(&bus.peer, 42, UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_ID,
                         UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_CRC_SEED, 16,
                         buf, static_cast<uint16_t>(n), t, PeerBus::on_any, &bus) >= 0);
        bus.pump(dut, t);
        CHECK(bus.rx.size() == 1U);
        struct uavcan_protocol_param_ExecuteOpcodeResponse resp{};
        CHECK(dc_decode_uavcan_protocol_param_ExecuteOpcodeResponse(
                  bus.rx[0].payload.data(), bus.rx[0].payload.size(), &resp, true) >= 0);
        CHECK(resp.ok);

        Config reloaded{};
        CHECK(config_load(flash, reloaded));
        CHECK_NEAR(reloaded.get_real(ParamId::press_range_pa), 10000.0, 1e-3);
        bus.rx.clear();
    }

    // 3. RestartNode with wrong magic -> ok=false, no restart.
    {
        t += 10000;
        struct uavcan_protocol_RestartNodeRequest req{};
        req.magic_number = 0xDEADBEEFULL;
        uint8_t buf[UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_MAX_SIZE];
        int32_t n = dc_encode_uavcan_protocol_RestartNodeRequest(&req, buf, true);
        CHECK(dc_request(&bus.peer, 42, UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_ID,
                         UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_CRC_SEED, 16,
                         buf, static_cast<uint16_t>(n), t, PeerBus::on_any, &bus) >= 0);
        bus.pump(dut, t);
        CHECK(dut.pending_restart() == RestartAction::none);
        bus.rx.clear();
    }

    // 4. BeginFirmwareUpdate with source_node_id == 0 defaults to requester (1) and captures path.
    {
        t += 10000;
        struct uavcan_protocol_file_BeginFirmwareUpdateRequest req{};
        req.source_node_id = 0;  // should default to t->source (1)
        const char* path = "airspeed-v2.bin";
        req.image_file_remote_path.path.len = static_cast<uint8_t>(std::strlen(path));
        std::memcpy(req.image_file_remote_path.path.data, path, req.image_file_remote_path.path.len);
        uint8_t buf[UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_MAX_SIZE];
        int32_t n = dc_encode_uavcan_protocol_file_BeginFirmwareUpdateRequest(&req, buf, true);
        CHECK(dc_request(&bus.peer, 42, UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_ID,
                         UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_CRC_SEED, 16,
                         buf, static_cast<uint16_t>(n), t, PeerBus::on_any, &bus) >= 0);
        bus.pump(dut, t);
        CHECK(bus.rx.size() == 1U);
        struct uavcan_protocol_file_BeginFirmwareUpdateResponse resp{};
        CHECK(dc_decode_uavcan_protocol_file_BeginFirmwareUpdateResponse(
                  bus.rx[0].payload.data(), bus.rx[0].payload.size(), &resp, true) >= 0);
        CHECK(resp.error == UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_OK);
        CHECK(dut.pending_restart() == RestartAction::firmware_update);
        CHECK(dut.update_request().server_node_id == 1U);
        CHECK(std::strcmp(dut.update_request().path, "airspeed-v2.bin") == 0);
    }
    (void)st;
    (void)air;
}

}  // namespace

TEST_MAIN({
    test_node_id_and_node_info();
    test_air_data_publishing_and_external_atm();
    test_params_restart_and_firmware_update();
})
