#include "core/airspeed_math.hpp"

#include <cmath>

namespace airspeed::math {

namespace {

constexpr float pi_f = 3.14159265f;
constexpr float half_pi_f = 1.57079633f;
constexpr float quarter_pi_f = 0.78539816f;
constexpr float sqrt2_f = 1.41421356f;
// 2 * gamma / (gamma - 1) * R = 7 * 287.05287 = 2009.3701 m^2 / (s^2 * K)
constexpr float saint_venant_k = (2.0f * gamma_air / (gamma_air - 1.0f)) * gas_constant_air;

// [5/4] Pade approximant of tan(x) for x in (0, 0.45*pi); max relative error 1.35e-8.
// Avoids linking ~3.5 KiB of libm trigonometric range-reduction tables.
float tan_quadrant(float x)
{
    const bool invert = x > quarter_pi_f;
    const float t = invert ? (half_pi_f - x) : x;
    const float t2 = t * t;
    const float val = (t * (945.0f - t2 * (105.0f - t2))) / (945.0f - t2 * (420.0f - 15.0f * t2));
    return invert ? (1.0f / val) : val;
}

float clamp_variance(float v)
{
    if (!std::isfinite(v) || v < 1e-4f) return 1e-4f;
    if (v > 1000.0f) return 1000.0f;
    return v;
}

}  // namespace

float pow_two_sevenths_m1(float u)
{
    if (!std::isfinite(u) || u <= 0.0f) return 0.0f;

    // Range-reduce via 1 + u = (1 + v)^2 => v = u / (sqrt(1 + u) + 1) until v <= 0.25.
    // Each halving squares (1 + y), so y_parent = y * (2 + y) with zero cancellation.
    uint32_t doublings = 0;
    while (u > 0.25f && doublings < 8U) {
        u = u / (std::sqrt(1.0f + u) + 1.0f);
        doublings++;
    }

    // Binomial series for ((1 + u)^(2/7) - 1) / ((2/7) * u), exact to float32 precision on [0, 0.25]:
    // c_k = prod_{j=1..k} (2/7 - j) / (j + 1)
    constexpr float alpha = 2.0f / 7.0f;
    constexpr float c1 = -5.0f / 14.0f;
    constexpr float c2 = 20.0f / 98.0f;
    constexpr float c3 = -190.0f / 1372.0f;
    constexpr float c4 = 988.0f / 9604.0f;
    constexpr float c5 = -5434.0f / 67228.0f;
    constexpr float c6 = 54340.0f / 823543.0f;
    constexpr float c7 = -638495.0f / 11529602.0f;

    float poly = c7;
    poly = poly * u + c6;
    poly = poly * u + c5;
    poly = poly * u + c4;
    poly = poly * u + c3;
    poly = poly * u + c2;
    poly = poly * u + c1;
    poly = poly * u + 1.0f;

    float y = (alpha * u) * poly;
    while (doublings-- > 0U) {
        y = y * (2.0f + y);
    }
    return y;
}

float air_density(float static_pressure_pa, float static_temp_k)
{
    if (!std::isfinite(static_pressure_pa) || !std::isfinite(static_temp_k) ||
        static_pressure_pa <= 0.0f || static_temp_k <= 0.0f) {
        return isa_density_kg_m3;
    }
    return static_pressure_pa / (gas_constant_air * static_temp_k);
}

float airspeed_from_pressure_temp(float diff_pressure_pa,
                                  float static_pressure_pa,
                                  float static_temp_k)
{
    if (!std::isfinite(diff_pressure_pa) || diff_pressure_pa <= 0.0f) {
        return 0.0f;
    }
    if (!std::isfinite(static_pressure_pa) || static_pressure_pa < min_static_pressure_pa ||
        static_pressure_pa > max_static_pressure_pa) {
        static_pressure_pa = isa_pressure_pa;
    }
    if (!std::isfinite(static_temp_k) || static_temp_k < min_static_temp_k ||
        static_temp_k > max_static_temp_k) {
        static_temp_k = isa_temp_k;
    }

    const float u = diff_pressure_pa / static_pressure_pa;
    const float term = saint_venant_k * static_temp_k * pow_two_sevenths_m1(u);
    return term > 0.0f ? std::sqrt(term) : 0.0f;
}

float indicated_airspeed(float diff_pressure_pa)
{
    return airspeed_from_pressure_temp(diff_pressure_pa, isa_pressure_pa, isa_temp_k);
}

float airspeed_variance(float airspeed_m_s,
                        float diff_pressure_var_pa2,
                        float static_pressure_pa,
                        float static_pressure_var_pa2,
                        float static_temp_k,
                        float static_temp_var_k2)
{
    if (!std::isfinite(airspeed_m_s) || airspeed_m_s < 0.0f) airspeed_m_s = 0.0f;
    if (!std::isfinite(diff_pressure_var_pa2) || diff_pressure_var_pa2 < 0.25f) {
        diff_pressure_var_pa2 = 0.25f;
    }
    if (!std::isfinite(static_pressure_pa) || static_pressure_pa < min_static_pressure_pa) {
        static_pressure_pa = isa_pressure_pa;
    }
    if (!std::isfinite(static_temp_k) || static_temp_k < min_static_temp_k) {
        static_temp_k = isa_temp_k;
    }

    const float rho = air_density(static_pressure_pa, static_temp_k);
    const float sigma_q = std::sqrt(diff_pressure_var_pa2);
    // Smoothly transitions between high-speed Jacobian (sigma_q / (rho * V))^2
    // and zero-speed square-root uncertainty 2 * sigma_q / rho.
    const float denom = (rho * airspeed_m_s) * (rho * airspeed_m_s) + 0.5f * rho * sigma_q;
    float var = diff_pressure_var_pa2 / denom;

    if (std::isfinite(static_pressure_var_pa2) && static_pressure_var_pa2 > 0.0f) {
        const float dv_dp = airspeed_m_s / (2.0f * static_pressure_pa);
        var += (dv_dp * dv_dp) * static_pressure_var_pa2;
    }
    if (std::isfinite(static_temp_var_k2) && static_temp_var_k2 > 0.0f) {
        const float dv_dt = airspeed_m_s / (2.0f * static_temp_k);
        var += (dv_dt * dv_dt) * static_temp_var_k2;
    }
    return clamp_variance(var);
}

void BiquadLpf::configure(float sample_hz, float cutoff_hz)
{
    if (sample_hz == sample_hz_ && cutoff_hz == cutoff_hz_) return;
    sample_hz_ = sample_hz;
    cutoff_hz_ = cutoff_hz;

    if (!std::isfinite(sample_hz) || sample_hz <= 0.0f ||
        !std::isfinite(cutoff_hz) || cutoff_hz <= 0.0f ||
        cutoff_hz >= 0.45f * sample_hz) {
        bypass_ = true;
        b0_ = 1.0f;
        b1_ = b2_ = a1_ = a2_ = 0.0f;
        z1_ = z2_ = 0.0f;
        return;
    }

    bypass_ = false;
    const float k = tan_quadrant(pi_f * cutoff_hz / sample_hz);
    const float k2 = k * k;
    const float norm = 1.0f / (1.0f + sqrt2_f * k + k2);
    b0_ = k2 * norm;
    b1_ = 2.0f * b0_;
    b2_ = b0_;
    a1_ = 2.0f * (k2 - 1.0f) * norm;
    a2_ = (1.0f - sqrt2_f * k + k2) * norm;

    // Re-seed filter state bumplessly at current output if already running.
    if (init_) {
        z2_ = (b2_ - a2_) * y_;
        z1_ = (b1_ - a1_) * y_ + z2_;
    }
}

void BiquadLpf::reset()
{
    z1_ = 0.0f;
    z2_ = 0.0f;
    y_ = 0.0f;
    init_ = false;
}

float BiquadLpf::update(float x)
{
    if (!std::isfinite(x)) return y_;
    if (bypass_) {
        y_ = x;
        init_ = true;
        return y_;
    }
    if (!init_) {
        y_ = x;
        z2_ = (b2_ - a2_) * x;
        z1_ = (b1_ - a1_) * x + z2_;
        init_ = true;
        return y_;
    }
    const float y = b0_ * x + z1_;
    z1_ = b1_ * x - a1_ * y + z2_;
    z2_ = b2_ * x - a2_ * y;
    y_ = y;
    return y_;
}

void ZeroCalibrator::start(AutoZeroMode mode, bool abnormal_reset, float stored_offset_pa)
{
    mode_ = mode;
    stored_offset_pa_ = std::isfinite(stored_offset_pa) ? stored_offset_pa : 0.0f;
    active_offset_pa_ = stored_offset_pa_;
    count_ = 0;
    mean_ = 0.0f;
    m2_ = 0.0f;

    if (mode == AutoZeroMode::disabled ||
        (mode == AutoZeroMode::safe_cold_boot && abnormal_reset)) {
        state_ = ZeroCalState::skipped;
    } else {
        state_ = ZeroCalState::collecting;
    }
}

bool ZeroCalibrator::update(float raw_dp_pa)
{
    if (state_ != ZeroCalState::collecting) return true;
    if (!std::isfinite(raw_dp_pa)) return false;

    count_++;
    const float delta = raw_dp_pa - mean_;
    mean_ += delta / static_cast<float>(count_);
    const float delta2 = raw_dp_pa - mean_;
    m2_ += delta * delta2;

    if (count_ < target_samples) return false;

    const float variance = (count_ > 1U) ? (m2_ / static_cast<float>(count_ - 1U)) : 0.0f;
    const float stddev = variance > 0.0f ? std::sqrt(variance) : 0.0f;

    bool ok = false;
    if (mode_ == AutoZeroMode::safe_cold_boot) {
        ok = (std::fabs(mean_ - stored_offset_pa_) <= safe_max_delta_pa) &&
             (stddev <= safe_max_stddev_pa);
    } else if (mode_ == AutoZeroMode::unconditional) {
        ok = (std::fabs(mean_) <= forced_max_abs_pa) &&
             (stddev <= forced_max_stddev_pa);
    }

    if (ok) {
        active_offset_pa_ = mean_;
        state_ = ZeroCalState::accepted;
    } else {
        active_offset_pa_ = stored_offset_pa_;
        state_ = ZeroCalState::rejected;
    }
    return true;
}

}  // namespace airspeed::math
