#include "check.hpp"

#include <cmath>
#include <limits>

#include "core/airspeed_math.hpp"

namespace {

double ref_saint_venant(double qc, double ps, double ts)
{
    if (qc <= 0.0) return 0.0;
    const double r = 287.05287;
    const double gamma = 1.4;
    const double a = std::sqrt(gamma * r * ts);
    return a * std::sqrt(5.0 * std::expm1((2.0 / 7.0) * std::log1p(qc / ps)));
}

void test_pow_series_accuracy()
{
    using namespace airspeed::math;

    CHECK(pow_two_sevenths_m1(0.0f) == 0.0f);
    CHECK(pow_two_sevenths_m1(-0.1f) == 0.0f);
    CHECK(pow_two_sevenths_m1(std::numeric_limits<float>::quiet_NaN()) == 0.0f);

    // Check across very small u (low airspeed, where fast_powf suffered cancellation)
    // through u = 2.0 (well past range-reduction threshold u > 0.25).
    const double us[] = {1e-6, 1e-5, 1e-4, 1e-3, 1.36e-3, 1e-2, 0.068, 0.249, 0.251, 0.305, 0.6, 1.5, 2.0};
    for (double u : us) {
        const double ref = std::expm1((2.0 / 7.0) * std::log1p(u));
        const float got = pow_two_sevenths_m1(static_cast<float>(u));
        const double rel_err = std::fabs(static_cast<double>(got) - ref) / ref;
        CHECK(rel_err < 2e-6);
    }
}

void test_ias_tas_accuracy()
{
    using namespace airspeed::math;

    CHECK(indicated_airspeed(0.0f) == 0.0f);
    CHECK(indicated_airspeed(-50.0f) == 0.0f);
    CHECK(indicated_airspeed(std::numeric_limits<float>::quiet_NaN()) == 0.0f);

    // Sea-level ISA across 1 Pa .. 6894 Pa (~1.3 m/s .. ~105 m/s).
    const double qcs[] = {1.0, 5.0, 25.0, 138.0, 500.0, 1500.0, 3500.0, 6894.757};
    for (double qc : qcs) {
        const double ref = ref_saint_venant(qc, 101325.0, 288.15);
        const float ias = indicated_airspeed(static_cast<float>(qc));
        CHECK_NEAR(ias, ref, 1e-4 * ref + 1e-5);
    }

    // High-altitude TAS (11 km ISA: Ps = 22632 Pa, Ts = 216.65 K).
    for (double qc : qcs) {
        const double ref = ref_saint_venant(qc, 22632.0, 216.65);
        const float tas = airspeed_from_pressure_temp(static_cast<float>(qc), 22632.0f, 216.65f);
        CHECK_NEAR(tas, ref, 1e-4 * ref + 1e-5);
        // At 11 km altitude, TAS must be substantially higher than IAS.
        CHECK(tas > indicated_airspeed(static_cast<float>(qc)) * 1.5f);
    }

    // Invalid static pressure / temperature must fall back to ISA instead of NaN / div-by-zero.
    const float ias_200 = indicated_airspeed(200.0f);
    CHECK_NEAR(airspeed_from_pressure_temp(200.0f, 0.0f, 288.15f), ias_200, 1e-4);
    CHECK_NEAR(airspeed_from_pressure_temp(200.0f, std::nanf(""), 288.15f), ias_200, 1e-4);
    CHECK_NEAR(airspeed_from_pressure_temp(200.0f, 101325.0f, -10.0f), ias_200, 1e-4);
}

void test_variance_propagation()
{
    using namespace airspeed::math;

    // Zero speed: smooth finite variance ~ 2 * sigma_q / rho (for var_q=4 -> sigma_q=2 -> ~3.26).
    const float v0 = airspeed_variance(0.0f, 4.0f, isa_pressure_pa, 0.0f, isa_temp_k, 0.0f);
    CHECK(std::isfinite(v0));
    CHECK_NEAR(v0, 2.0 * 2.0 / static_cast<double>(isa_density_kg_m3), 0.05);

    // Cruise speed (30 m/s): Jacobian (sigma_q / (rho * V))^2 + static terms.
    const float v30_ideal = airspeed_variance(30.0f, 4.0f, isa_pressure_pa, 0.0f, isa_temp_k, 0.0f);
    const double expected_ideal = 4.0 / std::pow(static_cast<double>(isa_density_kg_m3) * 30.0, 2.0);
    CHECK_NEAR(v30_ideal, expected_ideal, 0.001);

    // Adding static pressure / temperature uncertainty increases TAS variance monotonically.
    const float v30_unc = airspeed_variance(30.0f, 4.0f, isa_pressure_pa, 1e6f, isa_temp_k, 25.0f);
    CHECK(v30_unc > v30_ideal);
}

void test_biquad_lpf()
{
    using namespace airspeed::math;

    BiquadLpf lpf;
    lpf.configure(500.0f, 10.0f);
    CHECK(!lpf.bypassed());

    // Bumpless init: constant DC input stays exact from sample 0.
    for (int i = 0; i < 100; i++) {
        CHECK_NEAR(lpf.update(123.4f), 123.4f, 1e-3);
    }

    // Frequency response at cutoff f_c = 10 Hz should be -3.01 dB (amplitude ~ 0.7071).
    lpf.reset();
    lpf.update(0.0f);
    float peak_fc = 0.0f;
    for (int i = 0; i < 2500; i++) {
        const float x = std::sin(2.0f * 3.14159265f * 10.0f * static_cast<float>(i) / 500.0f);
        const float y = lpf.update(x);
        if (i >= 1500 && std::fabs(y) > peak_fc) peak_fc = std::fabs(y);
    }
    CHECK_NEAR(peak_fc, 0.7071, 0.015);

    // Stopband at 100 Hz (decade above cutoff) should attenuate ~ -40 dB (< 0.015).
    lpf.reset();
    lpf.update(0.0f);
    float peak_stop = 0.0f;
    for (int i = 0; i < 1500; i++) {
        const float x = std::sin(2.0f * 3.14159265f * 100.0f * static_cast<float>(i) / 500.0f);
        const float y = lpf.update(x);
        if (i >= 800 && std::fabs(y) > peak_stop) peak_stop = std::fabs(y);
    }
    CHECK(peak_stop < 0.015f);

    // Bypass mode when cutoff == 0.
    lpf.configure(500.0f, 0.0f);
    CHECK(lpf.bypassed());
    CHECK_NEAR(lpf.update(42.5f), 42.5f, 1e-6);
}

void test_zero_calibrator()
{
    using namespace airspeed::math;

    ZeroCalibrator cal;

    // 1. Safe cold-boot accepts small steady offset.
    cal.start(AutoZeroMode::safe_cold_boot, false, 0.0f);
    CHECK(!cal.done());
    for (uint32_t i = 0; i < ZeroCalibrator::target_samples; i++) {
        const float noise = (i & 1U) ? 1.0f : -1.0f;
        cal.update(12.5f + noise);
    }
    CHECK(cal.done());
    CHECK(cal.state() == ZeroCalState::accepted);
    CHECK_NEAR(cal.offset_pa(), 12.5f, 0.05);

    // 2. Safe cold-boot rejects large dynamic pressure (e.g. powered on in flight).
    cal.start(AutoZeroMode::safe_cold_boot, false, 5.0f);
    for (uint32_t i = 0; i < ZeroCalibrator::target_samples; i++) {
        cal.update(300.0f);
    }
    CHECK(cal.state() == ZeroCalState::rejected);
    CHECK_NEAR(cal.offset_pa(), 5.0f, 1e-5);

    // 3. Safe cold-boot rejects gusty / high-variance samples.
    cal.start(AutoZeroMode::safe_cold_boot, false, 5.0f);
    for (uint32_t i = 0; i < ZeroCalibrator::target_samples; i++) {
        cal.update((i & 1U) ? 40.0f : -40.0f);
    }
    CHECK(cal.state() == ZeroCalState::rejected);
    CHECK_NEAR(cal.offset_pa(), 5.0f, 1e-5);

    // 4. Safe cold-boot skips immediately after an abnormal reset (watchdog/fault).
    cal.start(AutoZeroMode::safe_cold_boot, true, 7.25f);
    CHECK(cal.done());
    CHECK(cal.state() == ZeroCalState::skipped);
    CHECK_NEAR(cal.offset_pa(), 7.25f, 1e-5);

    // 5. Disabled mode skips immediately.
    cal.start(AutoZeroMode::disabled, false, -3.5f);
    CHECK(cal.done());
    CHECK(cal.state() == ZeroCalState::skipped);
    CHECK_NEAR(cal.offset_pa(), -3.5f, 1e-5);

    // 6. Unconditional mode calibrates even after abnormal reset.
    cal.start(AutoZeroMode::unconditional, true, 0.0f);
    CHECK(!cal.done());
    for (uint32_t i = 0; i < ZeroCalibrator::target_samples; i++) {
        cal.update(-220.0f);
    }
    CHECK(cal.state() == ZeroCalState::accepted);
    CHECK_NEAR(cal.offset_pa(), -220.0f, 0.05);
}

}  // namespace

TEST_MAIN({
    test_pow_series_accuracy();
    test_ias_tas_accuracy();
    test_variance_propagation();
    test_biquad_lpf();
    test_zero_calibrator();
})
