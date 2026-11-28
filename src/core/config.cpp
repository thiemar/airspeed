#include "core/config.hpp"

#include <cmath>
#include <cstddef>
#include <cstring>

#include "core/crc.hpp"

namespace airspeed {

namespace {

constexpr uint32_t config_magic = 0x41535044U;  // "ASPD"
constexpr uint16_t config_version = 1;

constexpr ParamDesc int_param(ParamId id, const char* name, int32_t def, int32_t lo, int32_t hi)
{
    return ParamDesc{id, ParamType::integer, name, def, lo, hi, 0.0f, 0.0f, 0.0f};
}

constexpr ParamDesc real_param(ParamId id, const char* name, float def, float lo, float hi)
{
    return ParamDesc{id, ParamType::real, name, 0, 0, 0, def, lo, hi};
}

constexpr ParamDesc param_table[param_count] = {
    int_param (ParamId::can_node_id,     "can_node_id",           0,        0,      127),
    int_param (ParamId::can_bitrate,     "can_bitrate",           0,        0,  1000000),
    int_param (ParamId::pubp_raw,        "pubp_raw",          50000,        0,  1000000),
    int_param (ParamId::pubp_tas,        "pubp_tas",          50000,        0,  1000000),
    int_param (ParamId::pubp_ias,        "pubp_ias",          50000,        0,  1000000),
    real_param(ParamId::lpf_cutoff_hz,   "lpf_cutoff_hz",     10.0f,     0.0f,   200.0f),
    real_param(ParamId::press_range_pa,  "press_range_pa", 6894.757f,  100.0f, 100000.0f),
    real_param(ParamId::press_offset_pa, "press_offset_pa",    0.0f, -1000.0f,  1000.0f),
    real_param(ParamId::press_scale,     "press_scale",        1.0f,     0.5f,     2.0f),
    int_param (ParamId::sensor_type,     "sensor_type",           0,        0,        1),
    int_param (ParamId::auto_zero,       "auto_zero",             1,        0,        2),
    int_param (ParamId::use_sens_temp,   "use_sens_temp",         1,        0,        1),
};

}  // namespace

const ParamDesc* Config::describe(size_t index)
{
    if (index >= param_count) return nullptr;
    return &param_table[index];
}

const ParamDesc* Config::find_by_name(const char* name, size_t len)
{
    if (name == nullptr || len == 0) return nullptr;
    for (const auto& d : param_table) {
        const size_t n = std::strlen(d.name);
        if (n == len && std::memcmp(d.name, name, len) == 0) {
            return &d;
        }
    }
    return nullptr;
}

bool Config::valid_can_bitrate(int64_t bitrate)
{
    return bitrate == 0 || bitrate == 125000 || bitrate == 250000 ||
           bitrate == 500000 || bitrate == 1000000;
}

Config Config::defaults()
{
    Config c{};
    c.magic = config_magic;
    c.version = config_version;
    c.reserved = 0;
    c.seq = 0;
    for (size_t i = 0; i < param_count; i++) {
        c.slots[i].i = param_table[i].def_int;
        c.slots[i].f = param_table[i].def_real;
    }
    c.update_crc();
    return c;
}

void Config::clamp()
{
    for (size_t i = 0; i < param_count; i++) {
        const auto& d = param_table[i];
        if (d.type == ParamType::integer) {
            int64_t v = slots[i].i;
            if (v < d.min_int) v = d.min_int;
            if (v > d.max_int) v = d.max_int;
            if (d.id == ParamId::can_bitrate && !valid_can_bitrate(v)) v = d.def_int;
            slots[i].i = static_cast<int32_t>(v);
            slots[i].f = 0.0f;
        } else {
            float v = slots[i].f;
            if (!std::isfinite(v)) v = d.def_real;
            if (v < d.min_real) v = d.min_real;
            if (v > d.max_real) v = d.max_real;
            slots[i].i = 0;
            slots[i].f = v;
        }
    }
}

bool Config::set_int(ParamId id, int64_t value)
{
    const auto idx = static_cast<size_t>(id);
    if (idx >= param_count) return false;
    const auto& d = param_table[idx];
    if (d.type != ParamType::integer) return false;
    if (value < d.min_int || value > d.max_int) return false;
    if (id == ParamId::can_bitrate && !valid_can_bitrate(value)) return false;
    slots[idx].i = static_cast<int32_t>(value);
    slots[idx].f = 0.0f;
    update_crc();
    return true;
}

bool Config::set_real(ParamId id, float value)
{
    const auto idx = static_cast<size_t>(id);
    if (idx >= param_count) return false;
    const auto& d = param_table[idx];
    if (d.type != ParamType::real) return false;
    if (!std::isfinite(value) || value < d.min_real || value > d.max_real) return false;
    slots[idx].i = 0;
    slots[idx].f = value;
    update_crc();
    return true;
}

void Config::update_crc()
{
    magic = config_magic;
    version = config_version;
    reserved = 0;
    crc32_val = crc32(reinterpret_cast<const uint8_t*>(this), offsetof(Config, crc32_val));
}

bool Config::valid() const
{
    if (magic != config_magic || version != config_version) return false;
    const uint32_t expected = crc32(reinterpret_cast<const uint8_t*>(this), offsetof(Config, crc32_val));
    return crc32_val == expected;
}

bool config_load(const hal::FlashStorage& flash, Config& out)
{
    Config best{};
    bool found = false;
    const size_t pages = flash.page_count();
    for (size_t p = 0; p < pages; p++) {
        Config candidate{};
        if (!flash.read(p, 0, reinterpret_cast<uint8_t*>(&candidate), sizeof(candidate))) continue;
        if (!candidate.valid()) continue;
        if (!found || static_cast<int32_t>(candidate.seq - best.seq) > 0) {
            best = candidate;
            found = true;
        }
    }
    if (!found) {
        out = Config::defaults();
        return false;
    }
    best.clamp();
    best.update_crc();
    out = best;
    return true;
}

bool config_save(hal::FlashStorage& flash, Config& cfg)
{
    const size_t pages = flash.page_count();
    if (pages == 0 || flash.page_size() < sizeof(Config)) return false;

    size_t target_page = 0;
    uint32_t best_seq = 0;
    bool found = false;
    for (size_t p = 0; p < pages; p++) {
        Config candidate{};
        if (!flash.read(p, 0, reinterpret_cast<uint8_t*>(&candidate), sizeof(candidate))) continue;
        if (!candidate.valid()) continue;
        if (!found || static_cast<int32_t>(candidate.seq - best_seq) > 0) {
            best_seq = candidate.seq;
            target_page = (p + 1U) % pages;
            found = true;
        }
    }

    cfg.clamp();
    cfg.seq = found ? (best_seq + 1U) : 1U;
    cfg.update_crc();

    if (!flash.erase_page(target_page)) return false;
    if (!flash.program(target_page, 0, reinterpret_cast<const uint8_t*>(&cfg), sizeof(cfg))) {
        return false;
    }

    Config verify{};
    if (!flash.read(target_page, 0, reinterpret_cast<uint8_t*>(&verify), sizeof(verify))) return false;
    return std::memcmp(&verify, &cfg, sizeof(cfg)) == 0;
}

bool config_erase(hal::FlashStorage& flash, Config& cfg)
{
    const size_t pages = flash.page_count();
    bool ok = true;
    for (size_t p = 0; p < pages; p++) {
        if (!flash.erase_page(p)) ok = false;
    }
    cfg = Config::defaults();
    return ok;
}

}  // namespace airspeed
