// Single-precision compressible airspeed math, variance propagation, 2nd-order Butterworth
// pressure filter, and safe startup zero-offset calibrator.
#pragma once

#include <cstdint>

namespace airspeed::math {

inline constexpr float isa_pressure_pa = 101325.0f;
inline constexpr float isa_temp_k = 288.15f;            // 15.0 C
inline constexpr float gas_constant_air = 287.05287f;   // J / (kg * K), dry air
inline constexpr float gamma_air = 1.4f;
inline constexpr float isa_density_kg_m3 = isa_pressure_pa / (gas_constant_air * isa_temp_k);
inline constexpr float min_static_pressure_pa = 10000.0f;   // ~16 km altitude
inline constexpr float max_static_pressure_pa = 120000.0f;  // below sea level
inline constexpr float min_static_temp_k = 180.0f;          // -93 C
inline constexpr float max_static_temp_k = 350.0f;          // +77 C

// Exact single-precision (1 + u)^(2/7) - 1 for u >= 0 without powf/logf or double precision.
float pow_two_sevenths_m1(float u);

// Dry air density (kg/m^3) from static pressure (Pa) and static temperature (K).
float air_density(float static_pressure_pa, float static_temp_k);

// Compressible subsonic Saint-Venant airspeed (m/s) from impact pressure qc >= 0 (Pa),
// static pressure Ps (Pa), and static temperature Ts (K). Returns 0 for qc <= 0 or invalid inputs.
float airspeed_from_pressure_temp(float diff_pressure_pa,
                                  float static_pressure_pa,
                                  float static_temp_k);

// Calibrated / indicated airspeed (m/s) using ISA sea-level reference conditions.
float indicated_airspeed(float diff_pressure_pa);

// Propagated airspeed variance ((m/s)^2) from differential pressure variance (Pa^2) and
// optional static pressure (Pa^2) / static temperature (K^2) variances.
float airspeed_variance(float airspeed_m_s,
                        float diff_pressure_var_pa2,
                        float static_pressure_pa,
                        float static_pressure_var_pa2,
                        float static_temp_k,
                        float static_temp_var_k2);

// 2nd-order Butterworth IIR low-pass filter (Direct Form II Transposed) with bumpless init.
class BiquadLpf {
public:
    void configure(float sample_hz, float cutoff_hz);
    void reset();
    float update(float x);

    float value() const { return y_; }
    bool initialized() const { return init_; }
    bool bypassed() const { return bypass_; }

private:
    float b0_ = 1.0f;
    float b1_ = 0.0f;
    float b2_ = 0.0f;
    float a1_ = 0.0f;
    float a2_ = 0.0f;
    float z1_ = 0.0f;
    float z2_ = 0.0f;
    float y_ = 0.0f;
    float sample_hz_ = 0.0f;
    float cutoff_hz_ = 0.0f;
    bool bypass_ = true;
    bool init_ = false;
};

// Startup zero-pressure offset calibrator with sanity/steadiness gating so an in-flight
// reboot or strong wind gust cannot corrupt the differential pressure zero reference.
enum class AutoZeroMode : uint8_t {
    disabled = 0,
    safe_cold_boot = 1,
    unconditional = 2,
};

enum class ZeroCalState : uint8_t {
    collecting = 0,
    accepted = 1,
    rejected = 2,
    skipped = 3,
};

class ZeroCalibrator {
public:
    static constexpr uint32_t target_samples = 500U;      // 1.0 s at 500 Hz
    static constexpr float safe_max_delta_pa = 150.0f;    // ~15.6 m/s equivalent
    static constexpr float safe_max_stddev_pa = 15.0f;
    static constexpr float forced_max_abs_pa = 500.0f;
    static constexpr float forced_max_stddev_pa = 25.0f;

    void start(AutoZeroMode mode, bool abnormal_reset, float stored_offset_pa);
    // Feed a raw (uncorrected) differential pressure sample in Pa.
    // Returns true once calibration finishes (or is immediately done).
    bool update(float raw_dp_pa);

    ZeroCalState state() const { return state_; }
    bool done() const { return state_ != ZeroCalState::collecting; }
    float offset_pa() const { return active_offset_pa_; }
    uint32_t sample_count() const { return count_; }

private:
    AutoZeroMode mode_ = AutoZeroMode::safe_cold_boot;
    ZeroCalState state_ = ZeroCalState::skipped;
    float stored_offset_pa_ = 0.0f;
    float active_offset_pa_ = 0.0f;
    uint32_t count_ = 0;
    float mean_ = 0.0f;
    float m2_ = 0.0f;
};

}  // namespace airspeed::math
