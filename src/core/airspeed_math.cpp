#include "core/airspeed_math.hpp"

#include <cmath>

#include "mcu_geo.h"

namespace airspeed::math {

namespace {

constexpr float pi_f = 3.14159265f;
constexpr float half_pi_f = 1.57079633f;
constexpr float quarter_pi_f = 0.78539816f;
constexpr float sqrt2_f = 1.41421356f;

// [5/4] Pade approximant of tan(x) for x in (0, 0.45*pi); max relative
// error 1.35e-8. Avoids linking ~3.5 KiB of libm trigonometric range-reduction
// tables.
float tan_quadrant(float x) {
  const bool invert = x > quarter_pi_f;
  const float t = invert ? (half_pi_f - x) : x;
  const float t2 = t * t;
  const float val = (t * (945.0f - t2 * (105.0f - t2))) /
                    (945.0f - t2 * (420.0f - 15.0f * t2));
  return invert ? (1.0f / val) : val;
}

}  // namespace

float pow_two_sevenths_m1(float u) { return mcu_geo_pow_two_sevenths_m1(u); }

float air_density(float static_pressure_pa, float static_temp_k) {
  return mcu_geo_air_density_kg_m3(static_pressure_pa, static_temp_k);
}

float airspeed_from_pressure_temp(float diff_pressure_pa,
                                  float static_pressure_pa,
                                  float static_temp_k) {
  return mcu_geo_airspeed_tas_mps(diff_pressure_pa, static_pressure_pa,
                                  static_temp_k);
}

float indicated_airspeed(float diff_pressure_pa) {
  return mcu_geo_airspeed_ias_mps(diff_pressure_pa);
}

float airspeed_variance(float airspeed_m_s, float diff_pressure_var_pa2,
                        float static_pressure_pa, float static_pressure_var_pa2,
                        float static_temp_k, float static_temp_var_k2) {
  return mcu_geo_airspeed_variance_mps2(
      airspeed_m_s, diff_pressure_var_pa2, static_pressure_pa,
      static_pressure_var_pa2, static_temp_k, static_temp_var_k2);
}

void BiquadLpf::configure(float sample_hz, float cutoff_hz) {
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

void BiquadLpf::reset() {
  z1_ = 0.0f;
  z2_ = 0.0f;
  y_ = 0.0f;
  init_ = false;
}

float BiquadLpf::update(float x) {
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

void ZeroCalibrator::start(AutoZeroMode mode, bool abnormal_reset,
                           float stored_offset_pa) {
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

bool ZeroCalibrator::update(float raw_dp_pa) {
  if (state_ != ZeroCalState::collecting) return true;
  if (!std::isfinite(raw_dp_pa)) return false;

  count_++;
  const float delta = raw_dp_pa - mean_;
  mean_ += delta / static_cast<float>(count_);
  const float delta2 = raw_dp_pa - mean_;
  m2_ += delta * delta2;

  if (count_ < target_samples) return false;

  const float variance =
      (count_ > 1U) ? (m2_ / static_cast<float>(count_ - 1U)) : 0.0f;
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
