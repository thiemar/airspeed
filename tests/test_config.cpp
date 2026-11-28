#include "check.hpp"

#include <cmath>
#include <cstring>

#include "core/config.hpp"

namespace {

// Simulated 2 x 2 KiB NOR flash (erased = 0xFF, programming can only clear bits 1->0).
class FakeFlash : public airspeed::hal::FlashStorage {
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
        erases_[page]++;
        return true;
    }

    bool program(size_t page, size_t offset, const uint8_t* data, size_t n) override
    {
        if (page >= 2U || (offset & 1U) != 0U || offset + n > 2048U) return false;
        for (size_t i = 0; i < n; i++) {
            mem_[page][offset + i] &= data[i];
        }
        return true;
    }

    void corrupt_byte(size_t page, size_t offset) { mem_[page][offset] ^= 0x5AU; }
    int erases(size_t page) const { return erases_[page]; }

private:
    uint8_t mem_[2][2048]{};
    int erases_[2]{};
};

void test_defaults_and_validation()
{
    using namespace airspeed;

    Config cfg = Config::defaults();
    CHECK(cfg.valid());
    CHECK(cfg.get_int(ParamId::can_node_id) == 0);
    CHECK(cfg.get_int(ParamId::can_bitrate) == 0);
    CHECK(cfg.get_int(ParamId::pubp_raw) == 50000);
    CHECK(cfg.get_int(ParamId::pubp_tas) == 50000);
    CHECK(cfg.get_int(ParamId::pubp_ias) == 50000);
    CHECK_NEAR(cfg.get_real(ParamId::press_range_pa), 6894.757, 1e-3);
    CHECK_NEAR(cfg.get_real(ParamId::lpf_cutoff_hz), 10.0, 1e-6);

    // Reject invalid bitrate and out-of-range values.
    CHECK(!cfg.set_int(ParamId::can_bitrate, 333333));
    CHECK(cfg.set_int(ParamId::can_bitrate, 500000));
    CHECK(!cfg.set_int(ParamId::can_node_id, 128));
    CHECK(cfg.set_int(ParamId::can_node_id, 42));
    CHECK(!cfg.set_real(ParamId::press_scale, std::nanf("")));
    CHECK(!cfg.set_real(ParamId::press_scale, 3.0f));
    CHECK(cfg.set_real(ParamId::press_scale, 1.05f));
    // Type mismatch rejected.
    CHECK(!cfg.set_real(ParamId::can_node_id, 10.0f));
    CHECK(!cfg.set_int(ParamId::press_scale, 1));

    // Name lookup.
    const ParamDesc* d = Config::find_by_name("pubp_tas", 8);
    CHECK(d != nullptr && d->id == ParamId::pubp_tas);
    CHECK(Config::find_by_name("nonexistent", 11) == nullptr);
}

void test_ping_pong_and_power_loss()
{
    using namespace airspeed;

    FakeFlash flash;
    Config loaded{};

    // Blank flash -> returns false and defaults.
    CHECK(!config_load(flash, loaded));
    CHECK(loaded.get_int(ParamId::pubp_raw) == 50000);

    // Save #1 -> page 0, seq 1.
    Config cfg = Config::defaults();
    CHECK(cfg.set_int(ParamId::can_node_id, 55));
    CHECK(cfg.set_real(ParamId::press_offset_pa, -14.25f));
    CHECK(config_save(flash, cfg));
    CHECK(cfg.seq == 1U);
    CHECK(flash.erases(0) == 1 && flash.erases(1) == 0);

    // Save #2 -> page 1, seq 2 (page 0 still holds seq 1).
    CHECK(cfg.set_int(ParamId::can_node_id, 66));
    CHECK(cfg.set_real(ParamId::press_offset_pa, 22.5f));
    CHECK(config_save(flash, cfg));
    CHECK(cfg.seq == 2U);
    CHECK(flash.erases(0) == 1 && flash.erases(1) == 1);

    CHECK(config_load(flash, loaded));
    CHECK(loaded.seq == 2U);
    CHECK(loaded.get_int(ParamId::can_node_id) == 66);
    CHECK_NEAR(loaded.get_real(ParamId::press_offset_pa), 22.5, 1e-5);

    // Simulate power loss corrupting page 1 -> seamlessly falls back to intact page 0 (seq 1)!
    flash.corrupt_byte(1, 16);
    CHECK(config_load(flash, loaded));
    CHECK(loaded.seq == 1U);
    CHECK(loaded.get_int(ParamId::can_node_id) == 55);
    CHECK_NEAR(loaded.get_real(ParamId::press_offset_pa), -14.25, 1e-5);

    // Erase clears both pages and resets to defaults.
    CHECK(config_erase(flash, cfg));
    CHECK(cfg.get_int(ParamId::can_node_id) == 0);
    CHECK(!config_load(flash, loaded));
}

}  // namespace

TEST_MAIN({
    test_defaults_and_validation();
    test_ping_pong_and_power_loss();
})
