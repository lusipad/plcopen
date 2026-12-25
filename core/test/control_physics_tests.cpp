// Math-Max Step 4 (T6 + T11, KB-108) unit, physics-oracle, rejection-matrix,
// Codex adversarial-regression, and bounded fuzz verification for:
//   4A: exec::MasterTrackingFilter (core/exec/master_filter.h)
//   4B: stream::InputShaper1D      (core/stream/input_shaper.h)
//   4C: exec::PitchErrorTable & exec::BacklashCompensator1D
//       (core/exec/mechanical_compensation.h)
//
// All tests are isolated, deterministic, memory-only, and resource-bounded.

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>

#include "exec/master_filter.h"
#include "exec/mechanical_compensation.h"
#include "exec/sync.h"
#include "otg/time_optimal.h"
#include "stream/input_shaper.h"

namespace
{

using namespace plcopen::core;

constexpr double Pi = 3.14159265358979323846;

int fail(const char *message)
{
    std::printf("FAIL control_physics: %s\n", message);
    return 1;
}

bool near(double a, double b, double tol)
{
    return std::isfinite(a) && std::isfinite(b) && std::fabs(a - b) <= tol;
}

// Deterministic xorshift64* PRNG for repeatable noise/fuzz testing.
class DetRng
{
public:
    explicit DetRng(std::uint64_t seed) : state_(seed) {}

    std::uint64_t next_u64()
    {
        std::uint64_t x = state_;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        state_ = x;
        return x * 2685821657736338717ULL;
    }

    // Uniform in [0, 1).
    double uniform01()
    {
        return static_cast<double>(next_u64() >> 11) * (1.0 / 9007199254740992.0);
    }

    // Uniform in [-1, 1].
    double uniform_sym()
    {
        return 2.0 * uniform01() - 1.0;
    }

private:
    std::uint64_t state_;
};

// Exact ZOH discrete transition of a continuous 2nd-order damped oscillator:
//   y'' + 2*zeta*wn*y' + wn^2 * y = wn^2 * u(t)
// sampled at 1 cycle per tick (wn = 2*pi*freq_cycles).
struct DampedPlant2nd
{
    double p00 = 1.0;
    double p01 = 0.0;
    double p10 = 0.0;
    double p11 = 1.0;
    double g0 = 0.0;
    double g1 = 0.0;
    double y = 0.0;
    double dy = 0.0;

    void init(double freq_cycles, double zeta, double y0 = 0.0)
    {
        const double wn = 2.0 * Pi * freq_cycles;
        const double sigma = zeta * wn;
        const double wd = wn * std::sqrt(1.0 - zeta * zeta);
        const double e = std::exp(-sigma);
        const double c = std::cos(wd);
        const double s = std::sin(wd);
        p00 = e * (c + (sigma / wd) * s);
        p01 = e * (s / wd);
        p10 = -e * ((wn * wn) / wd) * s;
        p11 = e * (c - (sigma / wd) * s);
        g0 = 1.0 - p00;
        g1 = -p10;
        y = y0;
        dy = 0.0;
    }

    double step(double u)
    {
        const double ny = p00 * y + p01 * dy + g0 * u;
        const double ndy = p10 * y + p11 * dy + g1 * u;
        y = ny;
        dy = ndy;
        return y;
    }
};

// =========================================================================
// 4A (T6): MasterTrackingFilter tests
// =========================================================================
int check_4a_master_filter_tracking_and_lead()
{
    // 1. Zero steady-state lag on constant-velocity ramp (alpha_beta & alpha_beta_gamma)
    //    and constant-acceleration parabola (alpha_beta_gamma).
    {
        exec::MasterFilterConfig cfg{};
        cfg.mode = exec::MasterFilterMode::alpha_beta;
        cfg.pole_radius = 0.72;
        cfg.lead_cycles = 0.0;
        exec::MasterTrackingFilter ab;
        if(ab.configure(cfg) != rt::ErrorCode::ok) {
            return fail("4A alpha_beta configure");
        }
        const double p0 = 12.5;
        const double v0 = 0.37;
        exec::MasterFilterState st{};
        for(int k = 0; k < 400; ++k) {
            const double z = p0 + v0 * static_cast<double>(k);
            if(ab.update(z, st) != rt::ErrorCode::ok) {
                return fail("4A alpha_beta ramp update");
            }
        }
        const double expected_p = p0 + v0 * 399.0;
        if(!near(st.position, expected_p, 1e-11) ||
           !near(st.velocity, v0, 1e-11) ||
           st.acceleration != 0.0) {
            return fail("4A alpha_beta zero steady-state ramp lag");
        }
    }

    {
        exec::MasterFilterConfig cfg{};
        cfg.mode = exec::MasterFilterMode::alpha_beta_gamma;
        cfg.pole_radius = 0.7;
        cfg.extrapolation_order = exec::ExtrapolationOrder::quadratic;
        cfg.lead_cycles = 0.0;
        exec::MasterTrackingFilter abg;
        if(abg.configure(cfg) != rt::ErrorCode::ok) {
            return fail("4A abg configure");
        }
        const double p0 = -5.0;
        const double v0 = 0.25;
        const double a0 = 0.004;
        exec::MasterFilterState st{};
        for(int k = 0; k < 500; ++k) {
            const double kd = static_cast<double>(k);
            const double z = p0 + v0 * kd + 0.5 * a0 * kd * kd;
            if(abg.update(z, st) != rt::ErrorCode::ok) {
                return fail("4A abg parabola update");
            }
        }
        const double kd = 499.0;
        const double exp_p = p0 + v0 * kd + 0.5 * a0 * kd * kd;
        const double exp_v = v0 + a0 * kd;
        if(!near(st.position, exp_p, 1e-11) ||
           !near(st.velocity, exp_v, 1e-11) ||
           !near(st.acceleration, a0, 1e-11)) {
            return fail("4A abg zero steady-state parabola lag");
        }
    }

    // 2. Deterministic phase-lead extrapolation (lead_cycles = 2.0) compensates
    //    a 2-cycle delayed parabola with <= 1e-11 steady-state error.
    {
        exec::MasterFilterConfig cfg{};
        cfg.mode = exec::MasterFilterMode::alpha_beta_gamma;
        cfg.pole_radius = 0.65;
        cfg.extrapolation_order = exec::ExtrapolationOrder::quadratic;
        cfg.lead_cycles = 2.0;
        exec::MasterTrackingFilter abg;
        if(abg.configure(cfg) != rt::ErrorCode::ok) {
            return fail("4A lead configure");
        }
        const double v0 = 0.4;
        const double a0 = 0.002;
        exec::MasterFilterState st{};
        for(int k = 0; k < 500; ++k) {
            const double kd = static_cast<double>(k - 2);
            const double z = v0 * kd + 0.5 * a0 * kd * kd;
            if(abg.update(z, st) != rt::ErrorCode::ok) {
                return fail("4A lead update");
            }
        }
        const double k_now = 499.0;
        const double p_true = v0 * k_now + 0.5 * a0 * k_now * k_now;
        const double v_true = v0 + a0 * k_now;
        if(!near(st.position, p_true, 1e-11) ||
           !near(st.velocity, v_true, 1e-11) ||
           !near(st.acceleration, a0, 1e-11)) {
            return fail("4A lead=2.0 exact quadratic phase-lead compensation");
        }

        cfg.extrapolation_order = exec::ExtrapolationOrder::linear;
        if(abg.configure(cfg) != rt::ErrorCode::ok ||
           abg.prime(10.0, 2.0, 0.5) != rt::ErrorCode::ok) {
            return fail("4A linear lead prime");
        }
        if(!near(abg.state().position, 10.0 + 2.0 * 2.0, 1e-12) ||
           !near(abg.state().velocity, 2.0, 1e-12) ||
           !near(abg.state().acceleration, 0.5, 1e-12)) {
            return fail("4A linear extrapolation formula");
        }
        cfg.extrapolation_order = exec::ExtrapolationOrder::none;
        if(abg.configure(cfg) != rt::ErrorCode::ok ||
           abg.prime(10.0, 2.0, 0.5) != rt::ErrorCode::ok ||
           !near(abg.state().position, 10.0, 1e-12)) {
            return fail("4A none extrapolation formula");
        }
    }

    // 3. Raw mode pass-through + finite differences + modulo unwrapping
    //    AND Codex #8 regression: non-modulo raw passes through exact measured_position
    //    after prime(1e16) -> update(1.0).
    {
        exec::MasterFilterConfig cfg{};
        cfg.mode = exec::MasterFilterMode::raw;
        cfg.modulo_period = 360.0;
        exec::MasterTrackingFilter raw;
        if(raw.configure(cfg) != rt::ErrorCode::ok) {
            return fail("4A raw configure");
        }
        exec::MasterFilterState s{};
        if(raw.update(358.0, s) != rt::ErrorCode::ok || !near(s.position, 358.0, 1e-12) ||
           s.velocity != 0.0 || s.acceleration != 0.0) {
            return fail("4A raw sample 0");
        }
        if(raw.update(1.0, s) != rt::ErrorCode::ok || !near(s.position, 361.0, 1e-12) ||
           !near(s.velocity, 3.0, 1e-12) || s.acceleration != 0.0) {
            return fail("4A raw sample 1 wrap");
        }
        if(raw.update(5.0, s) != rt::ErrorCode::ok || !near(s.position, 365.0, 1e-12) ||
           !near(s.velocity, 4.0, 1e-12) || !near(s.acceleration, 1.0, 1e-12)) {
            return fail("4A raw sample 2 accel");
        }

        // Codex #8 regression: non-modulo raw mode must return exact z = 1.0 after prime(1e16).
        cfg.modulo_period = 0.0;
        if(raw.configure(cfg) != rt::ErrorCode::ok ||
           raw.prime(1.0e16, 0.0, 0.0) != rt::ErrorCode::ok ||
           raw.update(1.0, s) != rt::ErrorCode::ok ||
           s.position != 1.0) {
            return fail("4A Codex #8 non-modulo raw exact passthrough after 1e16");
        }

        // Codex #9 regression: subnormal / < 2*DBL_MIN modulo_period rejected;
        // minimum normal 2*DBL_MIN stays drift-free at stationary 0.0.
        cfg.modulo_period = std::numeric_limits<double>::denorm_min();
        if(raw.configure(cfg) != rt::ErrorCode::invalid_argument) {
            return fail("4A Codex #9 reject denorm_min modulo_period");
        }
        cfg.modulo_period = std::numeric_limits<double>::min();
        if(raw.configure(cfg) != rt::ErrorCode::invalid_argument) {
            return fail("4A Codex #9 reject DBL_MIN modulo_period (< 2*DBL_MIN)");
        }
        cfg.modulo_period = exec::MasterTrackingFilter::MinModuloPeriod;
        if(raw.configure(cfg) != rt::ErrorCode::ok) {
            return fail("4A MinModuloPeriod valid configure");
        }
        for(int k = 0; k < 20; ++k) {
            if(raw.update(0.0, s) != rt::ErrorCode::ok || s.position != 0.0 || s.velocity != 0.0) {
                return fail("4A MinModuloPeriod stationary zero drift-free");
            }
        }
        // Codex Round-2 A regression: large turn count (P = 2^39, M = 1) where
        // P + 2^-15 rounds back to P in binary64 must STILL retain exact raw phase
        // 2^-15 so z2 = 0.5 + 2^-16 does not slip a full turn to P - 0.5!
        {
            exec::MasterFilterConfig m1{};
            m1.mode = exec::MasterFilterMode::raw;
            m1.lead_cycles = 0.0;
            m1.modulo_period = 1.0;
            exec::MasterTrackingFilter f_big;
            const double big_p = std::ldexp(1.0, 39); // 2^39 < 1e12
            const double z1 = std::ldexp(1.0, -15);
            const double z2 = 0.5 + std::ldexp(1.0, -16);
            exec::MasterFilterState s1{}, s2{};
            if(f_big.configure(m1) != rt::ErrorCode::ok ||
               f_big.prime(big_p, 0.0, 0.0) != rt::ErrorCode::ok ||
               f_big.update(z1, s1) != rt::ErrorCode::ok ||
               f_big.update(z2, s2) != rt::ErrorCode::ok ||
               !near(s1.velocity, z1, 1e-15) ||
               !near(s2.velocity, z2 - z1, 1e-15) ||
               s2.position != (big_p + 0.5)) {
                return fail("4A Codex R2-A exact turn/phase unwrap at P=2^39 (no full-turn slip)");
            }
            // Non-power-of-two period M = 0.3 across exact multiples (e.g. 29 * 0.3)
            // must split to exact integer turn count (no std::trunc off-by-one).
            m1.modulo_period = 0.3;
            exec::MasterTrackingFilter f_03;
            const double p_29 = 29.0 * 0.3;
            if(f_03.configure(m1) != rt::ErrorCode::ok ||
               f_03.prime(p_29, 0.0, 0.0) != rt::ErrorCode::ok ||
               f_03.update(0.05, s1) != rt::ErrorCode::ok ||
               !near(s1.position, p_29 + 0.05, 1e-12) ||
               !near(s1.velocity, 0.05, 1e-12)) {
                return fail("4A non-binary period M=0.3 exact turn split");
            }
            // Codex R3-#1 regression: Sterbenz-exact half-turn test when z_mod - cur_phase
            // rounds to 0.5 even though true displacement 0.5 - 2^-56 < M/2!
            m1.modulo_period = 1.0;
            exec::MasterTrackingFilter f_half;
            const double tiny_p = std::ldexp(1.0, -56);
            if(f_half.configure(m1) != rt::ErrorCode::ok ||
               f_half.prime(tiny_p, 0.0, 0.0) != rt::ErrorCode::ok ||
               f_half.update(0.5, s1) != rt::ErrorCode::ok ||
               s1.position != 0.5) {
                return fail("4A Codex R3-#1 Sterbenz exact half-turn test (no -0.5 wrap)");
            }
            // Exact std::remainder negative-near-zero regressions:
            //   prime(0.5) -> update(-2^-56): true delta = +(0.5 - 2^-56) < 0.5 => +1.0 (NOT 0.0)
            //   prime(0.5 - 2^-53) -> update(-5*2^-55): true delta = +(0.5 - 2^-55) < 0.5 => 1 - 2^-53
            if(f_half.prime(0.5, 0.0, 0.0) != rt::ErrorCode::ok ||
               f_half.update(-tiny_p, s1) != rt::ErrorCode::ok ||
               s1.position != 1.0) {
                return fail("4A exact remainder prime(0.5)->update(-2^-56) no full-turn slip");
            }
            const double half_minus_eps = 0.5 - std::ldexp(1.0, -53);
            const double neg_5_m55 = -5.0 * std::ldexp(1.0, -55);
            if(f_half.prime(half_minus_eps, 0.0, 0.0) != rt::ErrorCode::ok ||
               f_half.update(neg_5_m55, s1) != rt::ErrorCode::ok ||
               s1.position != (1.0 - std::ldexp(1.0, -53))) {
                return fail("4A exact remainder prime(0.5-2^-53)->update(-5*2^-55) no full-turn slip");
            }
        }
    }

    // 4. Codex #1 regression: cold-start ABG (lam=0.7, M=1, lead=0) with 0.49*M/cycle
    //    (strictly < M/2 per cycle) must never pick the wrong turn!
    {
        exec::MasterFilterConfig cfg{};
        cfg.mode = exec::MasterFilterMode::alpha_beta_gamma;
        cfg.pole_radius = 0.7;
        cfg.lead_cycles = 0.0;
        cfg.modulo_period = 1.0;
        exec::MasterTrackingFilter f;
        if(f.configure(cfg) != rt::ErrorCode::ok) {
            return fail("4A Codex #1 cold-start modulo configure");
        }
        exec::MasterFilterState st{};
        for(int k = 0; k < 300; ++k) {
            const double true_p = 0.49 * static_cast<double>(k);
            const double z = std::fmod(true_p, 1.0);
            if(f.update(z, st) != rt::ErrorCode::ok) {
                return fail("4A Codex #1 cold-start modulo update");
            }
            if(k == 2) {
                // Old coupled unwrapper mis-wrapped residual +0.539 -> -0.461 and output ~0.1381.
                // Exact unwrapped residual is +0.539, so p_2 = 0.441 + 0.657 * 0.539 = 0.795123.
                if(!near(st.position, 0.795123, 1e-6)) {
                    return fail("4A Codex #1 frame 2 exact unwrapped position (no cycle slip)");
                }
            }
        }
        const double final_true = 0.49 * 299.0;
        if(!near(st.position, final_true, 1e-11) || !near(st.velocity, 0.49, 1e-11)) {
            return fail("4A Codex #1 cold-start 0.49*M/cycle zero-slip convergence");
        }
    }

    // 5. Modulo encoder unwrapping across 10,000+ forward & reverse turns.
    {
        exec::MasterFilterConfig cfg{};
        cfg.mode = exec::MasterFilterMode::alpha_beta_gamma;
        cfg.pole_radius = 0.6;
        cfg.modulo_period = 360.0;
        exec::MasterTrackingFilter modf;
        if(modf.configure(cfg) != rt::ErrorCode::ok) {
            return fail("4A modulo configure");
        }
        const double step = 37.5; // < 180 deg/cycle
        const int total_ticks = 100000; // > 10,416 full revolutions
        exec::MasterFilterState st{};
        for(int k = 0; k < total_ticks; ++k) {
            const double true_p = step * static_cast<double>(k);
            double wrapped = std::fmod(true_p, 360.0);
            if(wrapped < 0.0) wrapped += 360.0;
            if(modf.update(wrapped, st) != rt::ErrorCode::ok) {
                return fail("4A modulo 10k turns update");
            }
        }
        const double final_true = step * static_cast<double>(total_ticks - 1);
        if(!near(st.position, final_true, 1e-9) || !near(st.velocity, step, 1e-9)) {
            return fail("4A modulo 10k turns residual <= 1e-9");
        }
        if(modf.prime(final_true, -41.25, 0.0) != rt::ErrorCode::ok) {
            return fail("4A modulo reverse prime");
        }
        for(int k = 1; k <= 20000; ++k) {
            const double true_p = final_true - 41.25 * static_cast<double>(k);
            double wrapped = std::fmod(true_p, 360.0);
            if(wrapped < 0.0) wrapped += 360.0;
            if(modf.update(wrapped, st) != rt::ErrorCode::ok) {
                return fail("4A modulo reverse update");
            }
        }
        const double rev_true = final_true - 41.25 * 20000.0;
        if(!near(st.position, rev_true, 1e-9) || !near(st.velocity, -41.25, 1e-9)) {
            return fail("4A modulo reverse residual <= 1e-9");
        }
    }

    // 6. Encoder quantization + jitter noise driving exec::CamSpline:
    //    verify >= 50% RMS noise attenuation AND cam phase error < 1 cycle.
    {
        exec::CamPoint pts[33]{};
        for(std::size_t i = 0; i < 33; ++i) {
            const double m = 100.0 * (static_cast<double>(i) / 32.0);
            const double s = (i == 0 || i == 32)
                                 ? 0.0
                                 : (25.0 * (1.0 - std::cos(2.0 * Pi * m / 100.0)));
            pts[i] = {m, s};
        }
        exec::CamSpline cam;
        if(cam.build(exec::CamTableView{pts, 33, true}) != rt::ErrorCode::ok) {
            return fail("4A cam build");
        }
        exec::MasterFilterConfig cfg{};
        cfg.mode = exec::MasterFilterMode::alpha_beta_gamma;
        cfg.pole_radius = 0.88;
        cfg.lead_cycles = 0.0;
        exec::MasterTrackingFilter filt;
        if(filt.configure(cfg) != rt::ErrorCode::ok) {
            return fail("4A cam filter configure");
        }

        const double v_master = 0.5;
        DetRng rng(0x51A7E2026ULL);
        double raw_err_sq = 0.0;
        double filt_err_sq = 0.0;
        double max_cam_phase_equiv = 0.0;
        int measured_n = 0;

        for(int k = 0; k < 2000; ++k) {
            const double true_m = v_master * static_cast<double>(k);
            const double noise = 0.04 * rng.uniform_sym();
            const double raw_m = std::round((true_m + noise) * 100.0) * 0.01;
            exec::MasterFilterState st{};
            if(filt.update(raw_m, st) != rt::ErrorCode::ok) {
                return fail("4A cam filter update");
            }
            if(k >= 400) {
                const double e_raw = raw_m - true_m;
                const double e_filt = st.position - true_m;
                raw_err_sq += e_raw * e_raw;
                filt_err_sq += e_filt * e_filt;
                const double slave_true = cam.sample(true_m).value();
                const double slave_filt = cam.sample(st.position).value();
                const double slope_ref = std::fabs(cam.sample_derivative(true_m, 1).value());
                const double master_disp_err = std::fabs(st.position - true_m);
                if(master_disp_err > max_cam_phase_equiv) {
                    max_cam_phase_equiv = master_disp_err;
                }
                if(slope_ref > 0.2) {
                    const double slave_equiv_master = std::fabs(slave_filt - slave_true) / slope_ref;
                    if(slave_equiv_master > max_cam_phase_equiv) {
                        max_cam_phase_equiv = slave_equiv_master;
                    }
                }
                ++measured_n;
            }
        }
        const double rms_raw = std::sqrt(raw_err_sq / static_cast<double>(measured_n));
        const double rms_filt = std::sqrt(filt_err_sq / static_cast<double>(measured_n));
        if(rms_filt > 0.5 * rms_raw) {
            return fail("4A encoder noise RMS attenuation >= 50%");
        }
        if(max_cam_phase_equiv >= v_master) {
            return fail("4A cam steady-state phase error < 1 cycle master displacement");
        }
    }

    return 0;
}

int check_4a_master_filter_jury_and_atomicity()
{
    exec::MasterTrackingFilter f;
    exec::MasterFilterState sentinel{7.0, 8.0, 9.0, 1.0, true};

    if(f.update(1.0, sentinel) != rt::ErrorCode::precondition_failed ||
       f.prime(1.0) != rt::ErrorCode::precondition_failed ||
       f.reanchor(1.0) != rt::ErrorCode::precondition_failed ||
       sentinel.position != 7.0 || sentinel.acceleration != 9.0) {
        return fail("4A unconfigured precondition_failed + out untouched");
    }

    exec::MasterFilterConfig good{};
    good.mode = exec::MasterFilterMode::alpha_beta_gamma;
    good.pole_radius = 0.75;
    if(f.configure(good) != rt::ErrorCode::ok || f.prime(5.0, 1.0, 0.1) != rt::ErrorCode::ok) {
        return fail("4A baseline setup");
    }

    const double nan_v = std::numeric_limits<double>::quiet_NaN();
    const double inf_v = std::numeric_limits<double>::infinity();
    auto check_bad_cfg = [&](const exec::MasterFilterConfig &bad, const char *label) -> bool {
        if(f.configure(bad) != rt::ErrorCode::invalid_argument) {
            fail(label);
            return false;
        }
        if(!f.configured() || !near(f.config().pole_radius, 0.75, 0.0) ||
           !near(f.filtered_state().position, 5.0, 0.0)) {
            fail("4A bad configure corrupted prior state");
            return false;
        }
        return true;
    };
    {
        auto b = good;
        b.mode = static_cast<exec::MasterFilterMode>(99); // NOLINT(clang-analyzer-optin.core.EnumCastOutOfRange)
        if(!check_bad_cfg(b, "4A bad mode enum")) return 1;
    }
    {
        auto b = good;
        b.extrapolation_order = static_cast<exec::ExtrapolationOrder>(99); // NOLINT(clang-analyzer-optin.core.EnumCastOutOfRange)
        if(!check_bad_cfg(b, "4A bad extrap enum")) return 1;
    }
    {
        auto b = good; b.pole_radius = 0.0;
        if(!check_bad_cfg(b, "4A pole_radius == 0")) return 1;
    }
    {
        auto b = good; b.pole_radius = 1.0;
        if(!check_bad_cfg(b, "4A pole_radius == 1")) return 1;
    }
    {
        auto b = good; b.pole_radius = nan_v;
        if(!check_bad_cfg(b, "4A pole_radius NaN")) return 1;
    }
    {
        auto b = good; b.lead_cycles = -0.1;
        if(!check_bad_cfg(b, "4A lead_cycles < 0")) return 1;
    }
    {
        auto b = good; b.lead_cycles = 16.5;
        if(!check_bad_cfg(b, "4A lead_cycles > 16")) return 1;
    }
    {
        auto b = good; b.modulo_period = -1.0;
        if(!check_bad_cfg(b, "4A modulo_period < 0")) return 1;
    }

    // 2D Jury grid sweep for alpha_beta (valid interior + invalid exterior).
    for(int ia = -1; ia <= 21; ++ia) {
        const double a = 0.1 * static_cast<double>(ia);
        for(int ib = -1; ib <= 41; ib += 2) {
            const double b = 0.1 * static_cast<double>(ib);
            exec::MasterFilterConfig c{};
            c.mode = exec::MasterFilterMode::alpha_beta;
            c.use_explicit_gains = true;
            c.alpha = a;
            c.beta = b;
            c.gamma = 0.0;
            const bool inside = (a > 1e-6 && a < 2.0 - 1e-6 && b > 1e-6 && 4.0 - 2.0 * a - b > 1e-6);
            const bool outside = (a <= 0.0 || a >= 2.0 || b <= 0.0 || 2.0 * a + b >= 4.0);
            exec::MasterTrackingFilter probe;
            const rt::ErrorCode rc = probe.configure(c);
            if(inside && rc != rt::ErrorCode::ok) {
                return fail("4A 2D Jury grid valid interior rejected");
            }
            if(outside && rc != rt::ErrorCode::invalid_argument) {
                return fail("4A 2D Jury grid invalid exterior accepted");
            }
        }
    }

    // 3D Jury grid sweep for alpha_beta_gamma across valid interior & boundary/exterior.
    const double a_grid[6] = {0.15, 0.5, 0.9, 1.3, 1.7, 1.9};
    const double b_grid[5] = {0.05, 0.25, 0.6, 1.2, 2.5};
    for(double a : a_grid) {
        for(double b : b_grid) {
            if(2.0 * a + b >= 4.0 - 1e-6) {
                exec::MasterFilterConfig bad{};
                bad.mode = exec::MasterFilterMode::alpha_beta_gamma;
                bad.use_explicit_gains = true;
                bad.alpha = a; bad.beta = b; bad.gamma = 0.01;
                if(!check_bad_cfg(bad, "4A 3D Jury grid 2a+b>=4 rejected")) return 1;
                continue;
            }
            const double g_lim = (2.0 * a * b) / (2.0 - a);
            for(double frac : {0.1, 0.5, 0.9}) {
                exec::MasterFilterConfig okc{};
                okc.mode = exec::MasterFilterMode::alpha_beta_gamma;
                okc.use_explicit_gains = true;
                okc.alpha = a; okc.beta = b; okc.gamma = frac * g_lim;
                exec::MasterTrackingFilter probe;
                if(probe.configure(okc) != rt::ErrorCode::ok) {
                    return fail("4A 3D Jury grid valid interior rejected");
                }
            }
            for(double frac : {0.0, 1.0 - 1e-10, 1.0, 1.05}) {
                exec::MasterFilterConfig bad{};
                bad.mode = exec::MasterFilterMode::alpha_beta_gamma;
                bad.use_explicit_gains = true;
                bad.alpha = a; bad.beta = b; bad.gamma = frac * g_lim;
                if(!check_bad_cfg(bad, "4A 3D Jury grid boundary/exterior rejected")) return 1;
            }
        }
    }
    {
        exec::MasterFilterConfig b{};
        b.mode = exec::MasterFilterMode::alpha_beta;
        b.use_explicit_gains = true;
        b.alpha = 0.5; b.beta = 0.2; b.gamma = 0.01;
        if(!check_bad_cfg(b, "4A alpha_beta nonzero gamma")) return 1;
    }

    // Impulse decay verification:
    //   - Moderate stable explicit gains decay to <= 1e-12 within 5,000 cycles.
    //   - Extreme high-pole lam = 0.9999 asymptotically decays as O(k^2 * 0.9999^k)
    //     toward 0 (reaches < 2e-4 at 5,000 cycles and < 1e-7 at 200,000 cycles).
    {
        exec::MasterFilterConfig st_cfg{};
        st_cfg.mode = exec::MasterFilterMode::alpha_beta_gamma;
        st_cfg.use_explicit_gains = true;
        st_cfg.alpha = 0.6;
        st_cfg.beta = 0.25;
        st_cfg.gamma = 0.05;
        exec::MasterTrackingFilter imp;
        if(imp.configure(st_cfg) != rt::ErrorCode::ok ||
           imp.prime(0.0, 0.0, 0.0) != rt::ErrorCode::ok) {
            return fail("4A impulse explicit setup");
        }
        exec::MasterFilterState s{};
        if(imp.update(1.0, s) != rt::ErrorCode::ok) return fail("4A impulse tick 0");
        for(int k = 1; k < 5000; ++k) {
            if(imp.update(0.0, s) != rt::ErrorCode::ok) return fail("4A impulse tick");
        }
        if(!near(s.position, 0.0, 1e-12) || !near(s.velocity, 0.0, 1e-12) ||
           !near(s.acceleration, 0.0, 1e-12)) {
            return fail("4A 5000-cycle moderate-pole impulse decays to <= 1e-12");
        }

        const double lam = 0.9999;
        const double om = 1.0 - lam;
        exec::MasterFilterConfig hi{};
        hi.mode = exec::MasterFilterMode::alpha_beta_gamma;
        hi.use_explicit_gains = true;
        hi.alpha = 1.0 - lam * lam * lam;
        hi.beta = 1.5 * om * om * (1.0 + lam);
        hi.gamma = om * om * om;
        exec::MasterTrackingFilter f_hi;
        if(f_hi.configure(hi) != rt::ErrorCode::ok ||
           f_hi.prime(0.0, 0.0, 0.0) != rt::ErrorCode::ok) {
            return fail("4A explicit gains matching lam=0.9999 accepted");
        }
        if(f_hi.update(1.0, s) != rt::ErrorCode::ok) return fail("4A hi-pole tick 0");
        const double p_after_1 = std::fabs(s.position);
        for(int k = 1; k < 5000; ++k) {
            if(f_hi.update(0.0, s) != rt::ErrorCode::ok) return fail("4A hi-pole tick");
        }
        const double p_after_5k = std::fabs(s.position);
        for(int k = 5000; k < 200000; ++k) {
            if(f_hi.update(0.0, s) != rt::ErrorCode::ok) return fail("4A hi-pole long tick");
        }
        if(!std::isfinite(s.position) || !(p_after_5k < p_after_1) ||
           p_after_5k > 2.0e-4 || std::fabs(s.position) > 1.0e-7) {
            return fail("4A lam=0.9999 impulse asymptotically decays toward 0");
        }
    }

    // Toxic NaN/Inf rejection atomicity (twin comparison) + reanchor without velocity spike.
    {
        exec::MasterTrackingFilter clean, dirty;
        if(clean.configure(good) != rt::ErrorCode::ok ||
           dirty.configure(good) != rt::ErrorCode::ok) {
            return fail("4A twin setup");
        }
        exec::MasterFilterState sc{}, sd{};
        for(int k = 0; k < 50; ++k) {
            const double z = 0.3 * static_cast<double>(k);
            clean.update(z, sc);
            dirty.update(z, sd);
            if(k == 20) {
                exec::MasterFilterState guard_out = sd;
                if(dirty.update(nan_v, guard_out) != rt::ErrorCode::invalid_argument ||
                   dirty.update(inf_v, guard_out) != rt::ErrorCode::invalid_argument ||
                   dirty.update(-inf_v, guard_out) != rt::ErrorCode::invalid_argument ||
                   guard_out.position != sd.position ||
                   guard_out.velocity != sd.velocity) {
                    return fail("4A toxic input rejected atomically");
                }
            }
            if(sc.position != sd.position || sc.velocity != sd.velocity ||
               sc.acceleration != sd.acceleration) {
                return fail("4A dirty twin bit-identical to clean twin");
            }
        }
        const double v_before = clean.filtered_state().velocity;
        const double a_before = clean.filtered_state().acceleration;
        if(clean.reanchor(1000.0) != rt::ErrorCode::ok ||
           !near(clean.filtered_state().position, 1000.0, 1e-12) ||
           !near(clean.filtered_state().velocity, v_before, 1e-12) ||
           !near(clean.filtered_state().acceleration, a_before, 1e-12)) {
            return fail("4A reanchor preserves velocity and acceleration");
        }
        if(clean.reanchor(nan_v) != rt::ErrorCode::invalid_argument ||
           !near(clean.filtered_state().position, 1000.0, 1e-12)) {
            return fail("4A reanchor NaN rejected atomically");
        }
        exec::MasterFilterConfig mcfg = good;
        mcfg.modulo_period = 1.0;
        exec::MasterTrackingFilter mlim;
        if(mlim.configure(mcfg) != rt::ErrorCode::ok ||
           mlim.prime(2.0e12, 0.0, 0.0) != rt::ErrorCode::ok) {
            return fail("4A modulo range setup");
        }
        exec::MasterFilterState mout = mlim.state();
        if(mlim.update(0.1, mout) != rt::ErrorCode::out_of_range ||
           mout.position != 2.0e12) {
            return fail("4A modulo > 1e12 turns returns out_of_range");
        }
    }

    return 0;
}

// =========================================================================
// 4B (T11a): InputShaper1D tests
// =========================================================================
int check_4b_input_shaper_vibration_and_envelope()
{
    // Helper: verify positive weights summing to 1 and direct time-domain
    // ZOH damped-plant residual vibration after shaped unit step.
    auto check_shaper_plant = [](const stream::InputShaper1D &shaper,
                                 double freq_cycles,
                                 double zeta,
                                 double max_analytic,
                                 double max_time_domain,
                                 const char *label) -> bool {
        double w_sum = 0.0;
        for(std::size_t i = 0; i < shaper.tap_count(); ++i) {
            const stream::ShaperTap t = shaper.tap(i);
            if(!(t.weight > 0.0)) {
                fail("4B non-positive tap weight");
                return false;
            }
            w_sum += t.weight;
        }
        if(!near(w_sum, 1.0, 1e-14)) {
            fail("4B tap weights sum != 1");
            return false;
        }
        const auto v_analytic = shaper.evaluate_residual_vibration(freq_cycles, zeta);
        if(!v_analytic || v_analytic.value() > max_analytic) {
            fail(label);
            return false;
        }
        stream::InputShaper1D sim_shaper = shaper;
        if(sim_shaper.prime(0.0) != rt::ErrorCode::ok) {
            fail("4B sim prime");
            return false;
        }
        DampedPlant2nd plant{};
        plant.init(freq_cycles, zeta, 0.0);
        const std::size_t settle_n = sim_shaper.settling_cycles();
        const std::size_t total = settle_n + 250;
        double peak_osc = 0.0;
        for(std::size_t k = 0; k < total; ++k) {
            otg::State1D out{};
            if(sim_shaper.step(otg::State1D{1.0, 0.0, 0.0}, out) != rt::ErrorCode::ok) {
                fail("4B sim step");
                return false;
            }
            const double y = plant.step(out.position);
            if(k >= settle_n + 1) {
                const double err = std::fabs(y - 1.0);
                if(err > peak_osc) peak_osc = err;
            }
        }
        // Strict direct time-domain residual threshold (no hidden slack factor).
        if(peak_osc > max_time_domain) {
            fail(label);
            return false;
        }
        return true;
    };

    // 1. ZV, ZVD, ZVDD across non-integer half-periods and multiple damping ratios.
    const double freqs[3] = {0.0173, 0.0437, 0.113};
    const double zetas[4] = {0.0, 0.05, 0.15, 0.25};
    const stream::InputShaperType exact_types[3] = {
        stream::InputShaperType::zv,
        stream::InputShaperType::zvd,
        stream::InputShaperType::zvdd,
    };
    for(double fn : freqs) {
        for(double z : zetas) {
            for(stream::InputShaperType tp : exact_types) {
                stream::InputShaperConfig cfg{};
                cfg.mode_count = 1;
                cfg.mode[0] = {tp, fn, z, 0.05};
                stream::InputShaper1D shaper;
                if(shaper.configure(cfg) != rt::ErrorCode::ok) {
                    return fail("4B ZV/ZVD/ZVDD configure");
                }
                if(!check_shaper_plant(shaper, fn, z, 1e-12, 1e-12,
                                       "4B ZV/ZVD/ZVDD analytic & ZOH residual <= 1e-12")) {
                    return 1;
                }
                if(tp == stream::InputShaperType::zvd) {
                    for(double mult : {0.90, 0.95, 1.05, 1.10}) {
                        const auto v_off = shaper.evaluate_residual_vibration(fn * mult, z);
                        if(!v_off || v_off.value() >= 0.05) {
                            return fail("4B ZVD +/-10% robustness < 5%");
                        }
                    }
                }
            }
        }
    }

    // 2. Two-mode cascade simultaneously cancels two distinct non-integer modes.
    {
        stream::InputShaperConfig cfg{};
        cfg.mode_count = 2;
        cfg.mode[0] = {stream::InputShaperType::zvd, 0.0231, 0.06, 0.05};
        cfg.mode[1] = {stream::InputShaperType::zv, 0.0713, 0.12, 0.05};
        stream::InputShaper1D shaper;
        if(shaper.configure(cfg) != rt::ErrorCode::ok) {
            return fail("4B 2-mode cascade configure");
        }
        if(!check_shaper_plant(shaper, 0.0231, 0.06, 1e-12, 1e-12, "4B 2-mode cancels mode 1") ||
           !check_shaper_plant(shaper, 0.0713, 0.12, 1e-12, 1e-12, "4B 2-mode cancels mode 2")) {
            return 1;
        }
        stream::InputShaperConfig cfg_dd{};
        cfg_dd.mode_count = 2;
        cfg_dd.mode[0] = {stream::InputShaperType::zvdd, 0.0317, 0.05, 0.05};
        cfg_dd.mode[1] = {stream::InputShaperType::zvdd, 0.0791, 0.10, 0.05};
        stream::InputShaper1D shaper_dd;
        if(shaper_dd.configure(cfg_dd) != rt::ErrorCode::ok ||
           !check_shaper_plant(shaper_dd, 0.0317, 0.05, 1e-12, 1e-12, "4B ZVDD*ZVDD mode 1") ||
           !check_shaper_plant(shaper_dd, 0.0791, 0.10, 1e-12, 1e-12, "4B ZVDD*ZVDD mode 2")) {
            return 1;
        }
    }

    // 3. Codex #4 regression + 30-case multi-frequency/damping EI shaper grid (discrete two-zero cascade):
    //    Includes BOTH Codex counterexamples:
    //      (a) high-freq undamped fn = 1/3, z = 0 (old 3-impulse had V(0.81*fn) = 13.15%),
    //      (b) exact integer half-period damped z = 0.25, T_{d/2} = 20 (old had V(0.99*fn) = 5.031%).
    //    Verify strictly V(f, z) <= 0.05 across a dense 201-point sweep over [-20%, +20%]!
    {
        const double ei_freqs[6] = {
            0.0173,
            1.0 / (40.0 * std::sqrt(1.0 - 0.25 * 0.25)), // Codex #4 damped integer half-period
            0.0437,
            0.113,
            0.25,
            1.0 / 3.0, // Codex #4 high-frequency undamped
        };
        const double ei_zetas[5] = {0.0, 0.05, 0.15, 0.25, 0.45};
        for(double fn : ei_freqs) {
            for(double z : ei_zetas) {
                stream::InputShaperConfig cfg{};
                cfg.mode_count = 1;
                cfg.mode[0] = {stream::InputShaperType::ei, fn, z, 0.05};
                stream::InputShaper1D ei;
                if(ei.configure(cfg) != rt::ErrorCode::ok) {
                    return fail("4B EI multi-freq/damping grid configure");
                }
                for(int s = -100; s <= 100; ++s) {
                    const double mult = 1.0 + 0.002 * static_cast<double>(s); // [-20%, +20%]
                    const auto vr = ei.evaluate_residual_vibration(fn * mult, z);
                    if(!vr || vr.value() > 0.05) {
                        return fail("4B EI strict <= 5% across full +/-20% band");
                    }
                }
            }
        }
        // Near-Nyquist EI (fn = 0.43, z = 0): upper zero clamped below Nyquist 0.5,
        // still strictly <= 0.05 across [0.80*fn, 0.499].
        {
            stream::InputShaperConfig cfg{};
            cfg.mode_count = 1;
            cfg.mode[0] = {stream::InputShaperType::ei, 0.43, 0.0, 0.05};
            stream::InputShaper1D ei_hi;
            if(ei_hi.configure(cfg) != rt::ErrorCode::ok) {
                return fail("4B near-Nyquist EI configure");
            }
            for(int i = 0; i <= 100; ++i) {
                const double f = 0.43 * 0.80 + (0.499 - 0.43 * 0.80) * (static_cast<double>(i) / 100.0);
                const auto vr = ei_hi.evaluate_residual_vibration(f, 0.0);
                if(!vr || vr.value() > 0.05) {
                    return fail("4B near-Nyquist EI <= 5% below Nyquist");
                }
            }
        }
    }

    // 4. Codex #14 regression: settling_cycles() vs mean_delay_cycles() distinction.
    //    For undamped ZV at fn = 0.05 (0.5*delta[0] + 0.5*delta[10]):
    //      settling_cycles() == 10 (terminal drain length)
    //      mean_delay_cycles() == 5.0 (exact steady-state constant-velocity ramp lag!)
    {
        stream::InputShaperConfig cfg{};
        cfg.mode_count = 1;
        cfg.mode[0] = {stream::InputShaperType::zv, 0.05, 0.0, 0.05};
        stream::InputShaper1D zv;
        if(zv.configure(cfg) != rt::ErrorCode::ok ||
           zv.settling_cycles() != 10 ||
           !near(zv.mean_delay_cycles(), 5.0, 1e-14)) {
            return fail("4B Codex #14 ZV settling_cycles=10 vs mean_delay_cycles=5.0");
        }
        if(zv.prime(0.0) != rt::ErrorCode::ok) return fail("4B ramp lag prime");
        otg::State1D y{};
        for(int k = 1; k <= 50; ++k) {
            const double u_pos = 2.0 * static_cast<double>(k); // velocity = 2.0/cycle
            if(zv.step({u_pos, 2.0, 0.0}, y) != rt::ErrorCode::ok) return fail("4B ramp step");
            if(k >= 20) {
                const double lag_cycles = (u_pos - y.position) / 2.0;
                if(!near(lag_cycles, zv.mean_delay_cycles(), 1e-12)) {
                    return fail("4B Codex #14 steady-state ramp lag equals mean_delay_cycles()");
                }
            }
        }
        // Two-mode cascade additivity of mean_delay_cycles().
        stream::InputShaperConfig c1{}, c2{}, c12{};
        c1.mode_count = 1; c1.mode[0] = {stream::InputShaperType::zv, 0.037, 0.08, 0.05};
        c2.mode_count = 1; c2.mode[0] = {stream::InputShaperType::ei, 0.089, 0.05, 0.05};
        c12.mode_count = 2; c12.mode[0] = c1.mode[0]; c12.mode[1] = c2.mode[0];
        stream::InputShaper1D s1, s2, s12;
        if(s1.configure(c1) != rt::ErrorCode::ok ||
           s2.configure(c2) != rt::ErrorCode::ok ||
           s12.configure(c12) != rt::ErrorCode::ok ||
           !near(s12.mean_delay_cycles(), s1.mean_delay_cycles() + s2.mean_delay_cycles(), 1e-12)) {
            return fail("4B mean_delay_cycles cascade additivity");
        }
    }

    // 5. Convex kinematic envelope theorem on extreme OTG S-curve + 1e10 offset 0-ULP DC.
    {
        const double p_start = 1.0e10;
        const double p_end = 1.0e10 + 12.0;
        const otg::Limits1D lim{0.15, 0.02, 0.02, 0.004};
        const auto prof = otg::plan_time_optimal(
            {p_start, 0.0, 0.0}, {p_end, 0.0, 0.0}, lim);
        if(!prof) return fail("4B OTG profile plan");

        stream::InputShaperConfig cfg{};
        cfg.mode_count = 2;
        cfg.mode[0] = {stream::InputShaperType::zvd, 0.037, 0.08, 0.05};
        cfg.mode[1] = {stream::InputShaperType::ei, 0.089, 0.05, 0.05};
        stream::InputShaper1D shaper;
        if(shaper.configure(cfg) != rt::ErrorCode::ok ||
           shaper.prime(p_start) != rt::ErrorCode::ok) {
            return fail("4B envelope shaper setup");
        }

        const std::int64_t dur = prof.value().duration_cycles();
        const std::int64_t settle = static_cast<std::int64_t>(shaper.settling_cycles());
        double prev_a = 0.0;
        otg::State1D last_out{};
        for(std::int64_t t = 0; t <= dur + settle + 5; ++t) {
            const otg::State1D u =
                t <= dur ? otg::sample(prof.value(), rt::CycleTick::from_cycles(t))
                         : otg::State1D{p_end, 0.0, 0.0};
            otg::State1D y{};
            if(shaper.step(u, y) != rt::ErrorCode::ok) {
                return fail("4B envelope step");
            }
            if(y.position < p_start - 1e-9 || y.position > p_end + 1e-9) {
                return fail("4B convex zero position overshoot");
            }
            if(std::fabs(y.velocity) > lim.max_velocity + 1e-12 ||
               std::fabs(y.acceleration) > lim.max_acceleration + 1e-12) {
                return fail("4B convex velocity/acceleration envelope");
            }
            if(t > 0 && std::fabs(y.acceleration - prev_a) > lim.max_jerk + 1e-9) {
                return fail("4B convex jerk envelope");
            }
            prev_a = y.acceleration;
            last_out = y;
        }
        if(last_out.position != p_end || !near(last_out.velocity, 0.0, 1e-14) ||
           !near(last_out.acceleration, 0.0, 1e-14)) {
            return fail("4B 1e10 offset exact steady-state terminal convergence");
        }
    }

    // 6. Bypass mode, freq_cycles_from_hz helper, rejection matrix, and toxic atomicity.
    {
        const auto fc = stream::freq_cycles_from_hz(25.0, 1000.0);
        if(!fc || !near(fc.value(), 0.025, 1e-15)) {
            return fail("4B freq_cycles_from_hz valid");
        }
        if(stream::freq_cycles_from_hz(0.0, 1000.0) ||
           stream::freq_cycles_from_hz(25.0, -1000.0)) {
            return fail("4B freq_cycles_from_hz rejects non-positive");
        }

        stream::InputShaper1D shaper;
        stream::InputShaperConfig good{};
        good.mode_count = 1;
        good.mode[0] = {stream::InputShaperType::zv, 0.05, 0.1, 0.05};
        if(shaper.configure(good) != rt::ErrorCode::ok ||
           shaper.prime(1.0) != rt::ErrorCode::ok) {
            return fail("4B reject baseline setup");
        }
        const std::size_t good_taps = shaper.tap_count();
        const std::size_t good_settle = shaper.settling_cycles();

        auto check_bad = [&](const stream::InputShaperConfig &c, rt::ErrorCode expect,
                             const char *msg) -> bool {
            if(shaper.configure(c) != expect ||
               shaper.tap_count() != good_taps ||
               shaper.settling_cycles() != good_settle) {
                fail(msg);
                return false;
            }
            return true;
        };
        {
            stream::InputShaperConfig b = good; b.mode_count = 3;
            if(!check_bad(b, rt::ErrorCode::invalid_argument, "4B mode_count > 2")) return 1;
        }
        {
            stream::InputShaperConfig b = good;
            b.mode[0].type = static_cast<stream::InputShaperType>(99); // NOLINT(clang-analyzer-optin.core.EnumCastOutOfRange)
            if(!check_bad(b, rt::ErrorCode::invalid_argument, "4B invalid type enum")) return 1;
        }
        {
            stream::InputShaperConfig b = good; b.mode[0].natural_freq_cycles = 0.5;
            b.mode[0].damping_ratio = 0.0;
            if(!check_bad(b, rt::ErrorCode::invalid_argument, "4B Nyquist omega_d >= pi")) return 1;
        }
        {
            stream::InputShaperConfig b = good; b.mode[0].damping_ratio = 0.5;
            if(!check_bad(b, rt::ErrorCode::invalid_argument, "4B damping > 0.45")) return 1;
        }
        {
            stream::InputShaperConfig b = good;
            b.mode[0] = {stream::InputShaperType::ei, 0.05, 0.0, 0.30};
            if(!check_bad(b, rt::ErrorCode::invalid_argument, "4B EI V_tol > 0.25")) return 1;
        }
        {
            stream::InputShaperConfig b = good;
            b.mode[0] = {stream::InputShaperType::ei, 0.05, 0.0, 0.0};
            if(!check_bad(b, rt::ErrorCode::invalid_argument, "4B EI V_tol <= 0")) return 1;
        }
        {
            // Codex R2-E: sub-floor V_tol < MinEiTolerance (1e-3) rejected cleanly;
            // minimum supported V_tol = 1e-3 passes continuum certification!
            stream::InputShaperConfig b = good;
            b.mode[0] = {stream::InputShaperType::ei, 0.05, 0.0, 1.0e-9};
            if(!check_bad(b, rt::ErrorCode::invalid_argument, "4B Codex R2-E EI V_tol < MinEiTolerance")) return 1;

            stream::InputShaperConfig c_min{};
            c_min.mode_count = 1;
            const double min_freqs[3] = {0.0437, 0.05, 1.0 / 3.0};
            for(double mf : min_freqs) {
                c_min.mode[0] = {stream::InputShaperType::ei, mf, 0.0, stream::InputShaper1D::MinEiTolerance};
                stream::InputShaper1D ei_min;
                if(ei_min.configure(c_min) != rt::ErrorCode::ok ||
                   !ei_min.evaluate_residual_vibration(mf, 0.0) ||
                   ei_min.evaluate_residual_vibration(mf, 0.0).value() >
                       stream::InputShaper1D::MinEiTolerance) {
                    return fail("4B Codex R2-E EI at MinEiTolerance=1e-3 continuum-certified");
                }
            }
            // 2-mode EI * EI cascade passes final published-tap continuum certification!
            stream::InputShaperConfig c_eiei{};
            c_eiei.mode_count = 2;
            c_eiei.mode[0] = {stream::InputShaperType::ei, 0.031, 0.05, 0.05};
            c_eiei.mode[1] = {stream::InputShaperType::ei, 0.087, 0.12, 0.05};
            stream::InputShaper1D ei2;
            if(ei2.configure(c_eiei) != rt::ErrorCode::ok ||
               ei2.evaluate_residual_vibration(0.031, 0.05).value() > 0.05 ||
               ei2.evaluate_residual_vibration(0.087, 0.12).value() > 0.05) {
                return fail("4B EI * EI 2-mode cascade continuum-certified");
            }
        }
        {
            // EI delay-wall truncation: ZVD fits (508 <= 512), but full 5% EI needs ~519 > 512!
            stream::InputShaperConfig b = good;
            b.mode[0] = {stream::InputShaperType::ei, 0.00197, 0.0, 0.05};
            if(!check_bad(b, rt::ErrorCode::out_of_range, "4B EI delay-wall out_of_range")) return 1;
        }
        {
            stream::InputShaperConfig b = good;
            b.mode[0] = {stream::InputShaperType::zvdd, 0.002, 0.0, 0.05};
            if(!check_bad(b, rt::ErrorCode::out_of_range, "4B delay > MaxDelayCycles")) return 1;
        }

        // Non-finite step preserves ring buffer bit-identically.
        stream::InputShaper1D twin = shaper;
        otg::State1D y1{}, y2{};
        shaper.step({2.0, 0.1, 0.01}, y1);
        twin.step({2.0, 0.1, 0.01}, y2);
        otg::State1D guard_y = y2;
        if(twin.step({std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}, guard_y) !=
               rt::ErrorCode::invalid_argument ||
           guard_y.position != y2.position) {
            return fail("4B non-finite step rejected atomically");
        }
        shaper.step({3.0, 0.1, 0.01}, y1);
        twin.step({3.0, 0.1, 0.01}, y2);
        if(y1.position != y2.position || y1.velocity != y2.velocity ||
           y1.acceleration != y2.acceleration) {
            return fail("4B toxic step left ring buffer bit-identical");
        }
    }

    return 0;
}

// =========================================================================
// 4C (T11b): PitchErrorTable & BacklashCompensator1D tests
// =========================================================================
int check_4c_pitch_error_table()
{
    exec::PitchErrorPoint pts[64]{};
    double x = 0.0;
    for(std::size_t i = 0; i < 64; ++i) {
        if(i > 0) {
            x += (i % 3 == 0) ? 1.5 : ((i % 2 == 0) ? 0.75 : 1.0);
        }
        const double bump = 0.08 * std::exp(-0.5 * (x - 28.0) * (x - 28.0) / 4.0);
        const double periodic = 0.015 * std::sin(0.25 * x);
        pts[i] = {x, bump + periodic};
    }

    // 1. PCHIP: shape-preserving zero interval overshoot + exact one-sided knot C1
    //    continuity (<= 1e-12) + central finite-difference oracle.
    {
        exec::PitchErrorTable pchip;
        if(pchip.build(pts, 64, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::ok) {
            return fail("4C PCHIP build");
        }
        for(std::size_t i = 0; i + 1 < 64; ++i) {
            const double lo_y = pts[i].error < pts[i + 1].error ? pts[i].error : pts[i + 1].error;
            const double hi_y = pts[i].error > pts[i + 1].error ? pts[i].error : pts[i + 1].error;
            for(int k = 1; k < 16; ++k) {
                const double xm = pts[i].nominal +
                                  (pts[i + 1].nominal - pts[i].nominal) * (static_cast<double>(k) / 16.0);
                const auto s = pchip.evaluate(xm);
                if(!s || s.value().error < lo_y - 1e-13 || s.value().error > hi_y + 1e-13) {
                    return fail("4C PCHIP shape-preserving zero overshoot");
                }
            }
            // Exact knot one-sided C1 limit: e'(x_k^-) == evaluate(x_k).first_derivative;
            // e'(x_k^+) recovered identically from 3 interior samples of the quadratic e'(x)
            // on the right interval (3*s1 - 3*s2 + s3 == e'(x_k^+) algebraically!).
            if(i > 0) {
                const double xk = pts[i].nominal;
                const double step = 0.05 * (pts[i + 1].nominal - xk);
                const auto sl = pchip.evaluate(xk);
                const auto r1 = pchip.evaluate(xk + step);
                const auto r2 = pchip.evaluate(xk + 2.0 * step);
                const auto r3 = pchip.evaluate(xk + 3.0 * step);
                const double d1_right =
                    3.0 * r1.value().first_derivative - 3.0 * r2.value().first_derivative +
                    r3.value().first_derivative;
                if(!sl || !r1 || !r2 || !r3 ||
                   sl.value().error != pts[i].error ||
                   !near(sl.value().first_derivative, d1_right, 1e-12)) {
                    return fail("4C PCHIP exact one-sided C1 knot continuity <= 1e-12");
                }
            }
        }
        const double x_probe = 0.5 * (pts[20].nominal + pts[21].nominal);
        const double h = 1e-6;
        const auto s0 = pchip.evaluate(x_probe);
        const auto sp = pchip.evaluate(x_probe + h);
        const auto sm = pchip.evaluate(x_probe - h);
        const double num_d1 = (sp.value().error - sm.value().error) / (2.0 * h);
        const double num_d2 = (sp.value().first_derivative - sm.value().first_derivative) / (2.0 * h);
        if(!near(s0.value().first_derivative, num_d1, 1e-8) ||
           !near(s0.value().second_derivative, num_d2, 1e-7)) {
            return fail("4C PCHIP analytic derivatives match finite differences");
        }
    }

    // 2. Natural cubic spline: exact one-sided knot C1 & C2 continuity (<= 1e-12)
    //    + full-order round-trip + KB-095 boundaries + 1e6 offset.
    {
        exec::PitchErrorTable spl;
        if(spl.build(pts, 64, exec::PitchInterpolationMode::cubic_spline) != rt::ErrorCode::ok) {
            return fail("4C cubic_spline build");
        }
        for(std::size_t i = 1; i + 1 < 64; ++i) {
            const double xk = pts[i].nominal;
            const double step = 0.05 * (pts[i + 1].nominal - xk);
            const auto sl = spl.evaluate(xk);
            const auto r1 = spl.evaluate(xk + step);
            const auto r2 = spl.evaluate(xk + 2.0 * step);
            const auto r3 = spl.evaluate(xk + 3.0 * step);
            const double d1_right =
                3.0 * r1.value().first_derivative - 3.0 * r2.value().first_derivative +
                r3.value().first_derivative;
            // e''(x) is linear on [x_k, x_{k+1}], so 2*e''(xk+h) - e''(xk+2h) == e''(xk^+) exactly.
            const double d2_right =
                2.0 * r1.value().second_derivative - r2.value().second_derivative;
            if(!sl || !r1 || !r2 || !r3 ||
               !near(sl.value().first_derivative, d1_right, 1e-12) ||
               !near(sl.value().second_derivative, d2_right, 1e-12)) {
                return fail("4C cubic_spline exact one-sided C2 knot continuity <= 1e-12");
            }
        }
        const double probes[6] = {
            pts[0].nominal - 5.0,
            pts[0].nominal,
            0.3 * pts[15].nominal + 0.7 * pts[16].nominal,
            pts[28].nominal,
            pts[63].nominal,
            pts[63].nominal + 10.0,
        };
        for(double xp : probes) {
            const otg::State1D nom{xp, 0.42, -0.09};
            const auto mot = spl.compensate_state(nom);
            if(!mot) return fail("4C compensate_state");
            const auto back = spl.invert_state(mot.value());
            if(!back ||
               !near(back.value().position, nom.position, 1e-12) ||
               !near(back.value().velocity, nom.velocity, 1e-11) ||
               !near(back.value().acceleration, nom.acceleration, 1e-10)) {
                return fail("4C compensate_state <-> invert_state full-order round-trip");
            }
        }
        // KB-095 boundary contract.
        const auto below = spl.evaluate(pts[0].nominal - 1e-6);
        const auto at_lo = spl.evaluate(pts[0].nominal);
        const auto in_lo = spl.evaluate(pts[0].nominal + 1e-9);
        const auto above = spl.evaluate(pts[63].nominal + 1e-6);
        const auto at_hi = spl.evaluate(pts[63].nominal);
        const auto in_hi = spl.evaluate(pts[63].nominal - 1e-9);
        if(!below || below.value().error != pts[0].error ||
           below.value().first_derivative != 0.0 || below.value().second_derivative != 0.0 ||
           !above || above.value().error != pts[63].error ||
           above.value().first_derivative != 0.0 || above.value().second_derivative != 0.0 ||
           !at_lo || !in_lo || !near(at_lo.value().first_derivative, in_lo.value().first_derivative, 1e-7) ||
           !at_hi || !in_hi || !near(at_hi.value().first_derivative, in_hi.value().first_derivative, 1e-7)) {
            return fail("4C KB-095 boundary derivative contract");
        }

        // Large 1e6 coordinate offset round-trip precision.
        exec::PitchErrorPoint off_pts[16]{};
        for(std::size_t i = 0; i < 16; ++i) {
            const double xi = 1.0e6 + static_cast<double>(i) * 0.5;
            off_pts[i] = {xi, 0.02 * std::sin(static_cast<double>(i) * 0.4)};
        }
        exec::PitchErrorTable off_tbl;
        if(off_tbl.build(off_pts, 16, exec::PitchInterpolationMode::cubic_spline) != rt::ErrorCode::ok) {
            return fail("4C 1e6 offset build");
        }
        const otg::State1D nom_big{1.0e6 + 3.27, 0.3, 0.05};
        const auto mot_big = off_tbl.compensate_state(nom_big);
        const auto back_big = off_tbl.invert_state(mot_big.value());
        if(!back_big || !near(back_big.value().position, nom_big.position, 1e-9) ||
           !near(back_big.value().velocity, nom_big.velocity, 1e-10)) {
            return fail("4C 1e6 offset round-trip");
        }
    }

    // 3. Codex adversarial numerical regressions (#2, #3, #5, #6, #7, #10).
    {
        // Codex #2: exact PCHIP interior knot (and left neighbor) keeps identical e'' branch!
        const exec::PitchErrorPoint k_pts[3] = {{-1.0, 0.10}, {0.0, -0.03}, {1.0, -0.10}};
        exec::PitchErrorTable k_tbl;
        if(k_tbl.build(k_pts, 3, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::ok) {
            return fail("4C Codex #2 build");
        }
        const otg::State1D nom0{0.0, 1.0, 0.0};
        const auto mot0 = k_tbl.compensate_state(nom0);
        const auto inv0 = k_tbl.invert_state(mot0.value());
        if(!mot0 || !inv0 ||
           !near(inv0.value().position, 0.0, 1e-15) ||
           !near(inv0.value().velocity, 1.0, 1e-14) ||
           !near(inv0.value().acceleration, 0.0, 1e-14)) {
            return fail("4C Codex #2 PCHIP exact knot round-trip acceleration");
        }
        // Strictly left of knot 0 stays on left interval.
        const otg::State1D nom_l{-1.0e-15, 1.0, 0.0};
        const auto mot_l = k_tbl.compensate_state(nom_l);
        const auto inv_l = k_tbl.invert_state(mot_l.value());
        if(!mot_l || !inv_l || !near(inv_l.value().acceleration, 0.0, 1e-12)) {
            return fail("4C Codex #2 PCHIP left-neighbor keeps left e'' branch");
        }
        // Codex R2-B: sub-ULP right neighbor x = 2^-60 quantizes to exact m_1 = -0.03.
        //   - C2 cubic_spline has continuous e'' across knot 0 -> acceleration error <= 1e-12!
        //   - C1 PCHIP deterministically maps m_1 to knot 0 (left e'' branch), as documented.
        {
            const double tiny_right = std::ldexp(1.0, -60);
            exec::PitchErrorTable k_spl;
            if(k_spl.build(k_pts, 3, exec::PitchInterpolationMode::cubic_spline) != rt::ErrorCode::ok) {
                return fail("4C Codex R2-B cubic_spline build");
            }
            const auto ms = k_spl.compensate_state({tiny_right, 1.0, 0.0});
            const auto is = k_spl.invert_state(ms.value());
            if(!ms || !is || !near(is.value().position, 0.0, 1e-15) ||
               !near(is.value().velocity, 1.0, 1e-14) ||
               !near(is.value().acceleration, 0.0, 1e-12)) {
                return fail("4C Codex R2-B cubic_spline zero accel ambiguity at 2^-60 right of knot");
            }
            const auto mp = k_tbl.compensate_state({tiny_right, 1.0, 0.0});
            const auto ip = k_tbl.invert_state(mp.value());
            if(!mp || !ip || !near(ip.value().position, 0.0, 1e-15) ||
               !near(ip.value().velocity, 1.0, 1e-14)) {
                return fail("4C Codex R2-B PCHIP quantized knot deterministic position/velocity");
            }
        }

        // Codex R2-C: huge span H = 2^54 with small nominal p = 1 (motor = 11/8 exact)
        // must iterate Newton to full relative accuracy (exact p = 1.0, NOT ~1.1!).
        // Also test mirror right-end case (-H, -H/4), (0, 0) at p = -1.
        {
            const double H = std::ldexp(1.0, 54);
            const exec::PitchErrorPoint h_pts[3] = {{0.0, 0.0}, {H, 0.25 * H}, {2.0 * H, 0.25 * H}};
            exec::PitchErrorTable h_tbl;
            if(h_tbl.build(h_pts, 3, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::ok) {
                return fail("4C Codex R2-C huge-span build");
            }
            const auto mot_1 = h_tbl.compensate_state({1.0, 0.0, 0.0});
            const auto inv_1 = h_tbl.invert_position(mot_1.value().position);
            if(!mot_1 || !inv_1 || !near(mot_1.value().position, 1.375, 1e-15) ||
               !near(inv_1.value(), 1.0, 1e-14)) {
                return fail("4C Codex R2-C huge span H=2^54 exact inverse at p=1");
            }
            const exec::PitchErrorPoint hm_pts[3] = {{-2.0 * H, -0.25 * H}, {-H, -0.25 * H}, {0.0, 0.0}};
            exec::PitchErrorTable hm_tbl;
            if(hm_tbl.build(hm_pts, 3, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::ok) {
                return fail("4C Codex R2-C mirror huge-span build");
            }
            const auto mot_m1 = hm_tbl.compensate_state({-1.0, 0.0, 0.0});
            const auto inv_m1 = hm_tbl.invert_position(mot_m1.value().position);
            if(!mot_m1 || !inv_m1 || !near(inv_m1.value(), -1.0, 1e-14)) {
                return fail("4C Codex R2-C mirror huge span H=2^54 exact inverse at p=-1");
            }
        }

        // Codex R2-D: extreme span ratio s = 2^-51 vs H = 2^1023 (ratio 2^1074!).
        // Both PCHIP (exact linear slope 1/4, midpoint 4s/32) and natural cubic spline
        // (exact e''(s) = 3/8) must remain completely immune to subnormal underflow!
        {
            const double s = std::ldexp(1.0, -51);
            const double H = std::ldexp(1.0, 1023);
            const exec::PitchErrorPoint dp_pts[4] = {
                {0.0, 0.0}, {s, 0.25 * s}, {2.0 * s, 0.5 * s}, {H, 0.5 * s}};
            exec::PitchErrorTable dp_tbl;
            if(dp_tbl.build(dp_pts, 4, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::ok) {
                return fail("4C Codex R2-D extreme-ratio PCHIP build");
            }
            const auto dp_mid = dp_tbl.evaluate(0.5 * s);
            if(!dp_mid || !near(dp_mid.value().error, 0.125 * s, 1e-14 * s) ||
               !near(dp_mid.value().first_derivative, 0.25, 1e-14) ||
               !near(dp_mid.value().second_derivative, 0.0, 1e-12)) {
                return fail("4C Codex R2-D extreme-ratio PCHIP exact slope 1/4 and zero curvature");
            }

            const double e2 = std::ldexp(1.0, -104);
            const exec::PitchErrorPoint ds_pts[4] = {
                {0.0, 0.0}, {s, 0.0}, {2.0 * s, e2}, {H, e2}};
            exec::PitchErrorTable ds_tbl;
            if(ds_tbl.build(ds_pts, 4, exec::PitchInterpolationMode::cubic_spline) != rt::ErrorCode::ok) {
                return fail("4C Codex R2-D extreme-ratio natural spline build");
            }
            const auto ds_at_s = ds_tbl.evaluate(s);
            const auto ds_at_mid = ds_tbl.evaluate(0.5 * H);
            // Codex R3-#3: exact value on large interval x = H/2 is 15 * 2^964 (NOT 12 * 2^964!).
            const double exp_mid_val = 15.0 * std::ldexp(1.0, 964);
            if(!ds_at_s || !near(ds_at_s.value().second_derivative, 0.375, 1e-12) ||
               !ds_at_mid || !near(ds_at_mid.value().error, exp_mid_val, 1e-12 * exp_mid_val)) {
                return fail("4C Codex R2-D / R3-#3 extreme-ratio natural spline exact e''(s)=3/8 and e(H/2)=15*2^964");
            }
            // Mirror extreme-ratio spline [-H, 0, s, 2s]: exact back-substitution check.
            const exec::PitchErrorPoint dsm_pts[4] = {
                {-H, e2}, {0.0, e2}, {s, 0.0}, {2.0 * s, 0.0}};
            exec::PitchErrorTable dsm_tbl;
            if(dsm_tbl.build(dsm_pts, 4, exec::PitchInterpolationMode::cubic_spline) != rt::ErrorCode::ok) {
                return fail("4C mirror extreme-ratio natural spline build");
            }
            const auto dsm_mid = dsm_tbl.evaluate(-0.5 * H);
            if(!dsm_mid || !near(dsm_mid.value().error, exp_mid_val, 1e-12 * exp_mid_val)) {
                return fail("4C mirror extreme-ratio natural spline exact e(-H/2)=15*2^964");
            }
            // Local dimensionless nodal-curvature spline check: tiny secant (1e-180)
            // coupled to huge span (1e300) would underflow global h_scale RHS to 0,
            // returning 1e-180 instead of exact 2.34375e+119!
            const exec::PitchErrorPoint huge_tiny_pts[4] = {
                {0.0, 0.0}, {1.0, 0.0}, {2.0, 1.0e-180}, {2.0 + 1.0e300, 1.0e-180}};
            exec::PitchErrorTable ht_tbl;
            if(ht_tbl.build(huge_tiny_pts, 4, exec::PitchInterpolationMode::cubic_spline) != rt::ErrorCode::ok) {
                return fail("4C local-curvature extreme tiny-secant huge-span build");
            }
            const auto ht_mid = ht_tbl.evaluate(0.5 * (2.0 + 1.0e300));
            const double ht_exp = 2.34375e119;
            if(!ht_mid || !near(ht_mid.value().error, ht_exp, 1e-12 * ht_exp)) {
                return fail("4C local-curvature exact e(H/2)=2.34375e119 (no global h_scale underflow)");
            }
            // Unrepresentable cross-span curvature underflow must reject honestly
            // rather than silently zeroing downstream intervals.
            const exec::PitchErrorPoint underflow_pts[4] = {
                {-1.0e300, -0.25e300}, {0.0, 0.0}, {1.0e-300, 0.0}, {2.0e-300, 0.0}};
            exec::PitchErrorTable uf_tbl;
            if(uf_tbl.build(underflow_pts, 4, exec::PitchInterpolationMode::cubic_spline) !=
               rt::ErrorCode::invalid_argument) {
                return fail("4C unrepresentable 1e-600 curvature propagation must reject");
            }
            // Zero-slope endpoint Taylor accuracy: e(x) = 0.75*x^2 - 0.5*x^3 on [0, 1]
            // (symmetric PCHIP with flat endpoints) at x = 1e-21 => e(x) = 7.5e-43.
            const exec::PitchErrorPoint flat_pts[4] = {
                {-1.0, 0.0}, {0.0, 0.0}, {1.0, 0.25}, {2.0, 0.25}};
            exec::PitchErrorTable flat_tbl;
            if(flat_tbl.build(flat_pts, 4, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::ok) {
                return fail("4C zero-slope Taylor build");
            }
            const auto flat_eval = flat_tbl.evaluate(1.0e-21);
            if(!flat_eval || !near(flat_eval.value().error, 7.5e-43, 1e-12 * 7.5e-43) ||
               !near(flat_eval.value().first_derivative, 1.5e-21, 1e-12 * 1.5e-21)) {
                return fail("4C zero-slope endpoint exact Taylor evaluation at u=1e-21");
            }

            // Codex R4-#1 regression: stored nodal d2_0_s/d2_1_s preserves exact 0-ULP C2
            // continuity at interior knot 2s when t_right is dominated in sc0/sc1:
            //   s = 2^-1023, q = 2^-1074, nominal=[0,s,2s,1], error=[0,s/4,s/2+q,1/8]
            //   Verify bitwise == (0 ULP) between e''(2s) on interval 1 and
            //   e''(nextafter(2s, 1.0)) on interval 2, both matching -3/8 - 15*2^-53!
            {
                const double sr = std::ldexp(1.0, -1023);
                const double qr = std::ldexp(1.0, -1074);
                const exec::PitchErrorPoint r4_c2_pts[4] = {
                    {0.0, 0.0}, {sr, 0.25 * sr}, {2.0 * sr, 0.5 * sr + qr}, {1.0, 0.125}};
                exec::PitchErrorTable r4_c2;
                if(r4_c2.build(r4_c2_pts, 4, exec::PitchInterpolationMode::cubic_spline) != rt::ErrorCode::ok) {
                    return fail("4C Codex R4-#1 build");
                }
                const auto left_lim = r4_c2.evaluate(2.0 * sr);
                const auto right_lim = r4_c2.evaluate(std::nextafter(2.0 * sr, 1.0));
                const double exp_d2 = -0.375 - 15.0 * std::ldexp(1.0, -53);
                if(!left_lim || !right_lim ||
                   left_lim.value().second_derivative != right_lim.value().second_derivative ||
                   !near(left_lim.value().second_derivative, exp_d2, 1e-14)) {
                    return fail("4C Codex R4-#1 interior knot 0-ULP C2 continuity e''(2s-)==e''(2s+)");
                }
            }

            // Codex R4-#2a regression: subnormal-secant table [(0,0), (2^1023, 2^-52)]
            // (delta = 2^-1075 -> 0 in double) must linearly interpolate exact 2^-53 at H/2
            // and 3*2^-54 at 0.75*H for both PCHIP and cubic_spline (no step function!),
            // plus 3-knot subnormal-secant natural spline exactness.
            {
                const double H1023 = std::ldexp(1.0, 1023);
                const double y_top = std::ldexp(1.0, -52);
                const exec::PitchErrorPoint lin_tiny[2] = {{0.0, 0.0}, {H1023, y_top}};
                for(exec::PitchInterpolationMode m :
                    {exec::PitchInterpolationMode::pchip, exec::PitchInterpolationMode::cubic_spline}) {
                    exec::PitchErrorTable lt;
                    if(lt.build(lin_tiny, 2, m) != rt::ErrorCode::ok) {
                        return fail("4C Codex R4-#2a 2-knot build");
                    }
                    const auto mid = lt.evaluate(0.5 * H1023);
                    const auto qtr3 = lt.evaluate(0.75 * H1023);
                    if(!mid || !qtr3 ||
                       mid.value().error != std::ldexp(1.0, -53) ||
                       qtr3.value().error != 3.0 * std::ldexp(1.0, -54)) {
                        return fail("4C Codex R4-#2a exact linear interpolation on delta=2^-1075");
                    }
                }
                const double H1022 = std::ldexp(1.0, 1022);
                const exec::PitchErrorPoint sp3_tiny[3] = {
                    {0.0, 0.0}, {H1022, std::ldexp(1.0, -53)}, {2.0 * H1022, std::ldexp(1.0, -51)}};
                exec::PitchErrorTable sp3;
                if(sp3.build(sp3_tiny, 3, exec::PitchInterpolationMode::cubic_spline) != rt::ErrorCode::ok) {
                    return fail("4C Codex R4-#2a 3-knot shifted spline build");
                }
                const auto sp3_mid = sp3.evaluate(0.5 * H1022);
                const double sp3_exp = 5.0 * std::ldexp(1.0, -57);
                if(!sp3_mid || !near(sp3_mid.value().error, sp3_exp, 1e-14 * sp3_exp)) {
                    return fail("4C Codex R4-#2a 3-knot shifted cubic_spline exact e(H/2)=5*2^-57");
                }
            }

            // Codex R4-#2b regression: nested u*(...) underflow on huge span H=2^1000
            // on BOTH left branch (query=+2^600 => +3*2^-800 within 1e-14 rel) and
            // right-symmetric branch (shifted knots [(-2H,-1), (-H,-1), (0,0), (H,0)],
            // query=-2^600 => -3*2^-800 within 1e-14 rel).
            {
                const double H1000 = std::ldexp(1.0, 1000);
                const exec::PitchErrorPoint huge_pchip[4] = {
                    {-H1000, 0.0}, {0.0, 0.0}, {H1000, 1.0}, {2.0 * H1000, 1.0}};
                exec::PitchErrorTable hp;
                if(hp.build(huge_pchip, 4, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::ok) {
                    return fail("4C Codex R4-#2b left build");
                }
                const auto ev_600 = hp.evaluate(std::ldexp(1.0, 600));
                const double exp_600 = 3.0 * std::ldexp(1.0, -800);
                if(!ev_600 || !near(ev_600.value().error, exp_600, 1e-14 * exp_600)) {
                    return fail("4C Codex R4-#2b left e(2^600) within 1e-14 rel of 3*2^-800");
                }
                const exec::PitchErrorPoint huge_pchip_r[4] = {
                    {-2.0 * H1000, -1.0}, {-H1000, -1.0}, {0.0, 0.0}, {H1000, 0.0}};
                exec::PitchErrorTable hpr;
                if(hpr.build(huge_pchip_r, 4, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::ok) {
                    return fail("4C Codex R4-#2b right build");
                }
                const auto ev_r600 = hpr.evaluate(-std::ldexp(1.0, 600));
                if(!ev_r600 || !near(ev_r600.value().error, -exp_600, 1e-14 * exp_600)) {
                    return fail("4C Codex R4-#2b right e(-2^600) within 1e-14 rel of -3*2^-800");
                }
            }

            // Codex R5 P2-1 regression: unmaterialized ScaledTerm slope evaluation preserves
            // representable subnormal first derivative e' = q = 2^-1074 on BOTH left and right
            // branches even when delta = Y/H = q/2 underflows double:
            //   H=2^1022, Y=2^-53, points=[(-H,0),(0,0),(H,Y),(2H,Y)], mode=pchip
            //   e'(H/2) = 3q/4 -> q; e'(0.25*H) = e'(0.75*H) = 9q/16 -> q!
            // Plus dual tiny-span PCHIP (h=2^-1000, dy=q => delta=2^-74, e'(h/2)=1.5*2^-74)
            // and Codex R6 documented 53-bit double-rounding boundary at half-subnormal tie
            // Y = 0x1.5555555555556p-54 (true e'(H/2) = q/2 + 2^-54*q; 53-bit RN of 3*delta
            // rounds to q, so output is within <= 1*DBL_TRUE_MIN, i.e., 0.0 or q).
            {
                const double q = std::ldexp(1.0, -1074);
                const double H1022 = std::ldexp(1.0, 1022);
                const double Y = std::ldexp(1.0, -53);
                const exec::PitchErrorPoint p21_pts[4] = {
                    {-H1022, 0.0}, {0.0, 0.0}, {H1022, Y}, {2.0 * H1022, Y}};
                exec::PitchErrorTable p21;
                if(p21.build(p21_pts, 4, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::ok) {
                    return fail("4C Codex R5 P2-1 build");
                }
                const auto s_mid = p21.evaluate(0.5 * H1022);
                const auto s_q1 = p21.evaluate(0.25 * H1022);
                const auto s_q3 = p21.evaluate(0.75 * H1022);
                if(!s_mid || !s_q1 || !s_q3 ||
                   s_mid.value().first_derivative != q ||
                   s_q1.value().first_derivative != q ||
                   s_q3.value().first_derivative != q) {
                    return fail("4C Codex R5 P2-1 exact subnormal e'=q on left and right branches");
                }
                // Codex R6 documented 53-bit double-rounding tie boundary (<= 1 subnormal ULP).
                const double Y_tie = 0x1.5555555555556p-54;
                const exec::PitchErrorPoint r6_tie_pts[4] = {
                    {-H1022, 0.0}, {0.0, 0.0}, {H1022, Y_tie}, {2.0 * H1022, Y_tie}};
                exec::PitchErrorTable r6_tie;
                if(r6_tie.build(r6_tie_pts, 4, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::ok) {
                    return fail("4C Codex R6 tie-boundary build");
                }
                const auto s_tie = r6_tie.evaluate(0.5 * H1022);
                if(!s_tie || !std::isfinite(s_tie.value().first_derivative) ||
                   s_tie.value().first_derivative < 0.0 ||
                   s_tie.value().first_derivative > q) {
                    return fail("4C Codex R6 documented 53-bit half-subnormal double-rounding bound <= 1*q");
                }
                const double h_tiny = std::ldexp(1.0, -1000);
                const exec::PitchErrorPoint dual_pts[4] = {
                    {-h_tiny, 0.0}, {0.0, 0.0}, {h_tiny, q}, {2.0 * h_tiny, q}};
                exec::PitchErrorTable dual_tbl;
                if(dual_tbl.build(dual_pts, 4, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::ok) {
                    return fail("4C dual tiny-span PCHIP build");
                }
                const auto s_dual = dual_tbl.evaluate(0.5 * h_tiny);
                const double exp_dual_d1 = 1.5 * std::ldexp(1.0, -74);
                if(!s_dual || !near(s_dual.value().first_derivative, exp_dual_d1, 1e-14 * exp_dual_d1)) {
                    return fail("4C dual tiny-span PCHIP exact e'(h/2)=1.5*2^-74");
                }
            }

            // Codex R5 P2-2 regression: ScaledTerm curvature convex combination preserves
            // subnormal e'' = q = 2^-1074 at interior points (no 0.5*q + 0.5*q -> 0 underflow)
            // and yields exact physical acceleration q * (2^537)^2 == 1.0 in compensate_state!
            {
                const double q = std::ldexp(1.0, -1074);
                const double H500 = 3.0 * std::ldexp(1.0, 500);
                const double A = 15.0 * std::ldexp(1.0, -75);
                const exec::PitchErrorPoint p22_pts[4] = {
                    {0.0, A}, {H500, 0.0}, {2.0 * H500, 0.0}, {3.0 * H500, A}};
                exec::PitchErrorTable p22;
                if(p22.build(p22_pts, 4, exec::PitchInterpolationMode::cubic_spline) != rt::ErrorCode::ok) {
                    return fail("4C Codex R5 P2-2 build");
                }
                const auto e_mid = p22.evaluate(1.5 * H500);
                const auto e_r75 = p22.evaluate(1.75 * H500);
                const auto comp = p22.compensate_state({1.5 * H500, std::ldexp(1.0, 537), 0.0});
                if(!e_mid || !e_r75 || !comp ||
                   e_mid.value().second_derivative != q ||
                   e_r75.value().second_derivative != q ||
                   comp.value().acceleration != 1.0) {
                    return fail("4C Codex R5 P2-2 exact subnormal e''=q and compensate_state acc==1.0");
                }
            }
        }

        // Codex R3-#2: underflow-free inversion on huge span H = 2^1023 at tiny motor = 2^-53
        // (both zero-slope identity and non-zero slope 0.25!).
        {
            const double H = std::ldexp(1.0, 1023);
            const double tiny_m = std::ldexp(1.0, -53);
            const exec::PitchErrorPoint id_pts[2] = {{0.0, 0.0}, {H, 0.0}};
            exec::PitchErrorTable id_tbl;
            if(id_tbl.build(id_pts, 2, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::ok) {
                return fail("4C Codex R3-#2 identity build");
            }
            const auto inv_id = id_tbl.invert_position(tiny_m);
            if(!inv_id || inv_id.value() != tiny_m) {
                return fail("4C Codex R3-#2 huge span H=2^1023 exact inverse at 2^-53 (no 0 underflow)");
            }
            const exec::PitchErrorPoint sl_pts[2] = {{0.0, 0.0}, {H, 0.25 * H}};
            exec::PitchErrorTable sl_tbl;
            if(sl_tbl.build(sl_pts, 2, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::ok) {
                return fail("4C Codex R3-#2 sloped build");
            }
            const auto fw_sl = sl_tbl.compensate_state({tiny_m, 0.0, 0.0});
            const auto inv_sl = sl_tbl.invert_position(fw_sl.value().position);
            if(!fw_sl || !inv_sl || !near(fw_sl.value().position, 1.25 * tiny_m, 1e-15 * tiny_m) ||
               !near(inv_sl.value(), tiny_m, 1e-14 * tiny_m)) {
                return fail("4C Codex R3-#2 huge span H=2^1023 sloped exact round-trip at 2^-53");
            }
        }

        // Codex R3-#4: outer clamping boundary sub-ULP quantization (-2^-60 outside (0,0.25),(1,0.5))
        // deterministically maps quantized m_0 = 0.25 to knot 0 with interior one-sided e'(0+) = 0.25.
        {
            const exec::PitchErrorPoint ob_pts[2] = {{0.0, 0.25}, {1.0, 0.5}};
            exec::PitchErrorTable ob_tbl;
            if(ob_tbl.build(ob_pts, 2, exec::PitchInterpolationMode::cubic_spline) != rt::ErrorCode::ok) {
                return fail("4C Codex R3-#4 outer boundary build");
            }
            const auto mf = ob_tbl.compensate_state({-std::ldexp(1.0, -60), 1.0, 1.0});
            const auto ib = ob_tbl.invert_state(mf.value());
            if(!mf || !ib || mf.value().position != 0.25 ||
               ib.value().position != 0.0 ||
               !near(ib.value().velocity, 0.8, 1e-14) ||
               !near(ib.value().acceleration, 0.8, 1e-14)) {
                return fail("4C Codex R3-#4 documented outer clamping boundary deterministic contract");
            }
        }

        // Codex #3: 1e12 offset PCHIP table local inversion accuracy (within <= 2 ULP of 1e12,
        // NOT the old 0.0417 uniterated error!).
        const exec::PitchErrorPoint big_pts[3] = {
            {1.0e12, 0.0}, {1.0e12 + 1.0, 0.2}, {1.0e12 + 2.0, 0.0}};
        exec::PitchErrorTable big_tbl;
        if(big_tbl.build(big_pts, 3, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::ok) {
            return fail("4C Codex #3 build");
        }
        const double p_ref = 1.0e12 + 0.5;
        const auto mot_b = big_tbl.compensate_state({p_ref, 0.0, 0.0});
        const auto inv_b = big_tbl.invert_position(mot_b.value().position);
        const double ulp_1e12 = std::nextafter(p_ref, p_ref + 1.0) - p_ref; // ~1.22e-4
        if(!mot_b || !inv_b || std::fabs(inv_b.value() - p_ref) > 2.0 * ulp_1e12) {
            return fail("4C Codex #3 1e12 offset local Newton accuracy <= 2 ULP");
        }

        // Codex #5: (-1e308, 1e308), (0, 1e308) at motor = 9e307 -> exact -1e307.
        const exec::PitchErrorPoint ext_pts[2] = {{-1.0e308, 1.0e308}, {0.0, 1.0e308}};
        exec::PitchErrorTable ext_tbl;
        if(ext_tbl.build(ext_pts, 2, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::ok) {
            return fail("4C Codex #5 build");
        }
        const auto inv_ext = ext_tbl.invert_position(9.0e307);
        if(!inv_ext || !near(inv_ext.value(), -1.0e307, 1.0e295)) {
            return fail("4C Codex #5 extreme-scale inversion exact -1e307");
        }

        // Codex #6: (-1e308, 0), (0, 1e307), (1e308, 0) natural cubic spline must NOT
        // silently collapse to a C0 polyline with +/-0.1 slopes; must have e'(0) == 0!
        const exec::PitchErrorPoint spl_ext[3] = {
            {-1.0e308, 0.0}, {0.0, 1.0e307}, {1.0e308, 0.0}};
        exec::PitchErrorTable spl_ext_tbl;
        if(spl_ext_tbl.build(spl_ext, 3, exec::PitchInterpolationMode::cubic_spline) != rt::ErrorCode::ok) {
            return fail("4C Codex #6 scaled Thomas natural spline build");
        }
        const auto s_zero = spl_ext_tbl.evaluate(0.0);
        const auto s_pos = spl_ext_tbl.evaluate(1.0e306);
        const auto s_neg = spl_ext_tbl.evaluate(-1.0e306);
        if(!s_zero || !s_pos || !s_neg ||
           !near(s_zero.value().first_derivative, 0.0, 1e-12) ||
           !near(s_pos.value().first_derivative, -s_neg.value().first_derivative, 1e-12)) {
            return fail("4C Codex #6 extreme-scale natural spline C2 continuity");
        }

        // Codex #7: h = 8e-309 causing infinite second derivative rejected at build()!
        const double tiny_h = 8.0e-309;
        const exec::PitchErrorPoint tiny_pts[4] = {
            {0.0, 0.0}, {tiny_h, 0.0}, {2.0 * tiny_h, 0.3 * tiny_h}, {3.0 * tiny_h, 0.3 * tiny_h}};
        exec::PitchErrorTable tiny_tbl;
        if(tiny_tbl.build(tiny_pts, 4, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::invalid_argument) {
            return fail("4C Codex #7 tiny-h infinite d2 rejected at build()");
        }

        // Codex #10: (0,0), (1e200,1), (2e200,2) tiny secants 1e-200 must preserve linear reproduction!
        const exec::PitchErrorPoint lin_pts[3] = {{0.0, 0.0}, {1.0e200, 1.0}, {2.0e200, 2.0}};
        exec::PitchErrorTable lin_tbl;
        if(lin_tbl.build(lin_pts, 3, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::ok) {
            return fail("4C Codex #10 tiny-secant PCHIP build");
        }
        const auto lin_mid = lin_tbl.evaluate(0.5e200);
        if(!lin_mid || !near(lin_mid.value().error, 0.5, 1e-14)) {
            return fail("4C Codex #10 tiny-secant PCHIP exact linear reproduction");
        }
    }

    // 4. Rejections: |e'(x)| > 0.5 (including interior cubic peak), unsorted, etc.
    {
        exec::PitchErrorTable empty;
        if(empty.evaluate(0.0).error() != rt::ErrorCode::precondition_failed ||
           empty.compensate_state({0, 0, 0}).error() != rt::ErrorCode::precondition_failed ||
           empty.invert_position(0.0).error() != rt::ErrorCode::precondition_failed ||
           empty.invert_state({0, 0, 0}).error() != rt::ErrorCode::precondition_failed) {
            return fail("4C unbuilt precondition_failed");
        }

        exec::PitchErrorTable tbl;
        if(tbl.build(pts, 64, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::ok) {
            return fail("4C atomicity valid build");
        }
        const exec::PitchErrorPoint steep[2] = {{0.0, 0.0}, {1.0, -0.6}};
        if(tbl.build(steep, 2, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::invalid_argument ||
           !tbl.valid() || tbl.size() != 64) {
            return fail("4C steep secant rejected atomically");
        }
        const exec::PitchErrorPoint sneaky[4] = {
            {0.0, 0.0}, {1.0, 0.0}, {2.0, 0.44}, {3.0, 0.44}};
        if(tbl.build(sneaky, 4, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::invalid_argument ||
           tbl.build(sneaky, 4, exec::PitchInterpolationMode::cubic_spline) != rt::ErrorCode::invalid_argument ||
           tbl.size() != 64) {
            return fail("4C interior cubic peak |e'|>0.5 rejected atomically");
        }
        const exec::PitchErrorPoint dup[2] = {{1.0, 0.0}, {1.0, 0.0}};
        if(tbl.build(nullptr, 2) != rt::ErrorCode::invalid_argument ||
           tbl.build(pts, 1) != rt::ErrorCode::invalid_argument ||
           tbl.build(pts, 129) != rt::ErrorCode::invalid_argument ||
           tbl.build(dup, 2) != rt::ErrorCode::invalid_argument ||
           tbl.build(pts, 4, static_cast<exec::PitchInterpolationMode>(9)) != rt::ErrorCode::invalid_argument || // NOLINT(clang-analyzer-optin.core.EnumCastOutOfRange)
           tbl.size() != 64) {
            return fail("4C malformed table rejections preserve old table");
        }
        if(tbl.evaluate(std::numeric_limits<double>::quiet_NaN()).error() !=
               rt::ErrorCode::invalid_argument ||
           tbl.invert_position(std::numeric_limits<double>::infinity()).error() !=
               rt::ErrorCode::invalid_argument) {
            return fail("4C non-finite query rejected");
        }
    }

    return 0;
}

int check_4c_backlash_compensator()
{
    // 1. Extremum-travel hysteresis deadband (Codex #13):
    //    (a) Reverse cumulative travel from active extremum <= 0.9*deadband -> 0 reversals.
    //    (b) Symmetric +/-0.9 oscillation with deadband=1.0 (peak-to-peak 1.8 > 1.0) -> triggers reversals!
    {
        exec::BacklashConfig cfg{};
        cfg.backlash_amount = 0.02;
        cfg.reversal_deadband = 0.005;
        cfg.ramp_cycles = 20;
        cfg.bias = exec::BacklashBias::symmetric;
        exec::BacklashCompensator1D bl;
        if(bl.configure(cfg) != rt::ErrorCode::ok || bl.prime(1.0, 1) != rt::ErrorCode::ok) {
            return fail("4C backlash dither setup");
        }
        for(int k = 0; k < 500; ++k) {
            const double dither = -0.00225 * (1.0 - std::cos(0.37 * static_cast<double>(k)));
            otg::State1D out{};
            if(bl.step({1.0 + dither, 0.0, 0.0}, out) != rt::ErrorCode::ok) {
                return fail("4C backlash dither step");
            }
            if(bl.reversal_count() != 0 || bl.engaged_direction() != 1 ||
               !near(bl.offset_state().position, 0.01, 1e-14)) {
                return fail("4C backlash zero chatter while reverse travel <= deadband");
            }
        }

        // Codex #13 positive reversal test: deadband = 1.0, +0.9 -> -0.9 -> +0.9 (travel 1.8 > 1.0).
        exec::BacklashCompensator1D bl2;
        if(bl2.configure({0.02, 1.0, 5, exec::BacklashBias::symmetric}) != rt::ErrorCode::ok ||
           bl2.prime(0.0, 1) != rt::ErrorCode::ok) {
            return fail("4C Codex #13 setup");
        }
        otg::State1D out{};
        if(bl2.step({0.9, 0.0, 0.0}, out) != rt::ErrorCode::ok || bl2.reversal_count() != 0) {
            return fail("4C Codex #13 forward move updates anchor without reversal");
        }
        if(bl2.step({-0.9, 0.0, 0.0}, out) != rt::ErrorCode::ok ||
           bl2.reversal_count() != 1 || bl2.engaged_direction() != -1) {
            return fail("4C Codex #13 1.8 > 1.0 reverse travel triggers reversal");
        }
        if(bl2.step({0.9, 0.0, 0.0}, out) != rt::ErrorCode::ok ||
           bl2.reversal_count() != 2 || bl2.engaged_direction() != 1) {
            return fail("4C Codex #13 return 1.8 > 1.0 triggers second reversal");
        }
    }

    // 2. Rest-to-rest reversal across all 3 bias modes: monotonicity, exact discrete
    //    sample peaks to <= 1e-12, continuous envelope bounds, and finite-difference consistency.
    const exec::BacklashBias biases[3] = {
        exec::BacklashBias::symmetric,
        exec::BacklashBias::positive_side,
        exec::BacklashBias::negative_side,
    };
    for(exec::BacklashBias bias : biases) {
        const double b = 0.04;
        const std::int64_t tr = 40;
        exec::BacklashConfig cfg{b, 0.002, tr, bias};
        exec::BacklashCompensator1D bl;
        if(bl.configure(cfg) != rt::ErrorCode::ok || bl.prime(0.0, 1) != rt::ErrorCode::ok) {
            return fail("4C backlash rest-to-rest setup");
        }
        const double start_off = bl.offset_state().position;
        const double exp_target = bias == exec::BacklashBias::symmetric ? (-0.5 * b)
                                : (bias == exec::BacklashBias::positive_side ? 0.0 : (-b));
        const double exp_max_v = (15.0 / 8.0) * (b / static_cast<double>(tr));
        const double exp_cont_max_a = (10.0 * std::sqrt(3.0) / 3.0) * (b / static_cast<double>(tr * tr));
        // Exact analytical sample peak at k = 8 (tau = 8/40 = 0.2): 60*tau*(1-tau)*(1-2*tau)*b/T^2.
        const double tau_a = 8.0 / static_cast<double>(tr);
        const double exp_disc_max_a =
            60.0 * tau_a * (1.0 - tau_a) * (1.0 - 2.0 * tau_a) * (b / static_cast<double>(tr * tr));
        // Exact first-tick acceleration change at k = 1 (tau = 1/T): 60*(1/T)*(1-1/T)*(1-2/T)*b/T^2.
        const double tau1 = 1.0 / static_cast<double>(tr);
        const double exp_disc_max_j =
            60.0 * tau1 * (1.0 - tau1) * (1.0 - 2.0 * tau1) * (b / static_cast<double>(tr * tr));
        const double exp_cont_max_j = 60.0 * (b / static_cast<double>(tr * tr * tr));

        std::array<otg::State1D, 46> hist{};
        hist[0] = bl.offset_state();
        double max_v = 0.0;
        double max_a = 0.0;
        double max_j = 0.0;
        double prev_off = start_off;
        double prev_a = 0.0;
        for(std::int64_t k = 1; k <= tr + 5; ++k) {
            const double nom_p = -0.01 - 0.001 * static_cast<double>(k);
            otg::State1D out{};
            if(bl.step({nom_p, -0.001, 0.0}, out) != rt::ErrorCode::ok) {
                return fail("4C backlash reversal step");
            }
            const otg::State1D off = bl.offset_state();
            hist[static_cast<std::size_t>(k)] = off;
            if(off.position > prev_off + 1e-14 || off.position < exp_target - 1e-14) {
                return fail("4C backlash rest-to-rest strictly monotonic zero overshoot");
            }
            if(std::fabs(off.velocity) > max_v) max_v = std::fabs(off.velocity);
            if(std::fabs(off.acceleration) > max_a) max_a = std::fabs(off.acceleration);
            const double dj = std::fabs(off.acceleration - prev_a);
            if(dj > max_j) max_j = dj;
            prev_off = off.position;
            prev_a = off.acceleration;
            if(!near(out.position, nom_p + off.position, 1e-14)) {
                return fail("4C backlash output additive composition");
            }
        }
        if(bl.in_transition() || !near(bl.offset_state().position, exp_target, 1e-14) ||
           bl.offset_state().velocity != 0.0 || bl.offset_state().acceleration != 0.0) {
            return fail("4C backlash exact terminal state");
        }
        if(!near(max_v, exp_max_v, 1e-12) ||
           !near(max_a, exp_disc_max_a, 1e-12) ||
           max_a > exp_cont_max_a + 1e-12 ||
           !near(max_j, exp_disc_max_j, 1e-12) ||
           max_j > exp_cont_max_j + 1e-12) {
            return fail("4C backlash exact discrete & continuous quintic v/a/j peaks");
        }
        // Independent finite-difference derivative consistency across interior ticks.
        for(std::size_t k = 2; k + 2 <= static_cast<std::size_t>(tr); ++k) {
            const double fd_v = 0.5 * (hist[k + 1].position - hist[k - 1].position);
            const double fd_a = 0.5 * (hist[k + 1].velocity - hist[k - 1].velocity);
            if(!near(fd_v, hist[k].velocity, 1e-5) || !near(fd_a, hist[k].acceleration, 1e-6)) {
                return fail("4C backlash finite-difference derivative consistency");
            }
        }
    }

    // 3. Mid-ramp re-entrant reversal with INDEPENDENT black-box polynomial
    //    extrapolation back to tau = 0+ (zero production formula duplication!).
    {
        const double b = 0.05;
        const std::int64_t tr = 50;
        exec::BacklashConfig cfg{b, 0.001, tr, exec::BacklashBias::symmetric};
        exec::BacklashCompensator1D bl;
        if(bl.configure(cfg) != rt::ErrorCode::ok || bl.prime(0.0, -1) != rt::ErrorCode::ok) {
            return fail("4C mid-ramp setup");
        }
        double x = 0.0;
        otg::State1D out{};
        for(int k = 1; k <= 18; ++k) {
            x += 0.005;
            if(bl.step({x, 0.005, 0.0}, out) != rt::ErrorCode::ok) {
                return fail("4C mid-ramp leg1");
            }
        }
        const otg::State1D pre = bl.offset_state();
        if(!bl.in_transition() || std::fabs(pre.velocity) < 1e-4 || std::fabs(pre.acceleration) < 1e-6) {
            return fail("4C mid-ramp precondition nonzero v and a");
        }
        // Trigger re-reversal (+1 -> -1) and capture 6 consecutive post-switch states.
        std::array<otg::State1D, 6> post{};
        for(std::size_t k = 0; k < 6; ++k) {
            x -= 0.005;
            if(bl.step({x, -0.005, 0.0}, out) != rt::ErrorCode::ok) {
                return fail("4C mid-ramp re-reversal sample");
            }
            post[k] = bl.offset_state();
        }
        // Black-box finite-difference backward extrapolation to tau = 0+:
        //   degree-5 position:  p(0+) = 6p1 - 15p2 + 20p3 - 15p4 + 6p5 - p6
        //   degree-4 velocity:  v(0+) = 5v1 - 10v2 + 10v3 - 5v4 + v5
        //   degree-3 accel:     a(0+) = 4a1 - 6a2 + 4a3 - a4
        const double p0_plus =
            6.0 * post[0].position - 15.0 * post[1].position + 20.0 * post[2].position -
            15.0 * post[3].position + 6.0 * post[4].position - post[5].position;
        const double v0_plus =
            5.0 * post[0].velocity - 10.0 * post[1].velocity + 10.0 * post[2].velocity -
            5.0 * post[3].velocity + post[4].velocity;
        const double a0_plus =
            4.0 * post[0].acceleration - 6.0 * post[1].acceleration +
            4.0 * post[2].acceleration - post[3].acceleration;
        if(bl.reversal_count() != 2 || bl.engaged_direction() != -1 ||
           !near(p0_plus, pre.position, 1e-12) ||
           !near(v0_plus, pre.velocity, 1e-12) ||
           !near(a0_plus, pre.acceleration, 1e-12)) {
            return fail("4C mid-ramp re-reversal black-box C2 continuity <= 1e-12");
        }
        for(int k = 7; k <= tr + 2; ++k) {
            x -= 0.001;
            if(bl.step({x, -0.001, 0.0}, out) != rt::ErrorCode::ok) {
                return fail("4C mid-ramp settle");
            }
        }
        if(bl.in_transition() || !near(bl.offset_state().position, -0.5 * b, 1e-14) ||
           bl.offset_state().velocity != 0.0 || bl.offset_state().acceleration != 0.0) {
            return fail("4C mid-ramp final convergence");
        }
    }

    // 4. Rejections, atomicity, and Codex #15 regression (ramp_cycles=1 at b=1e308).
    {
        exec::BacklashCompensator1D bl;
        exec::BacklashConfig good{0.01, 0.001, 10, exec::BacklashBias::symmetric};
        if(bl.configure(good) != rt::ErrorCode::ok || bl.prime(2.0, 1) != rt::ErrorCode::ok) {
            return fail("4C backlash reject baseline");
        }
        const double nan_v = std::numeric_limits<double>::quiet_NaN();
        if(bl.configure({-0.01, 0.0, 10, exec::BacklashBias::symmetric}) != rt::ErrorCode::invalid_argument ||
           bl.configure({0.01, -0.001, 10, exec::BacklashBias::symmetric}) != rt::ErrorCode::invalid_argument ||
           bl.configure({0.01, 0.0, 0, exec::BacklashBias::symmetric}) != rt::ErrorCode::invalid_argument ||
           bl.configure({0.01, 0.0, 100001, exec::BacklashBias::symmetric}) != rt::ErrorCode::invalid_argument ||
           bl.configure({0.01, 0.0, 10, static_cast<exec::BacklashBias>(9)}) != rt::ErrorCode::invalid_argument || // NOLINT(clang-analyzer-optin.core.EnumCastOutOfRange)
           bl.prime(nan_v, 1) != rt::ErrorCode::invalid_argument ||
           bl.prime(2.0, 2) != rt::ErrorCode::invalid_argument ||
           !near(bl.offset_state().position, 0.005, 1e-14)) {
            return fail("4C backlash invalid config/prime rejected atomically");
        }
        otg::State1D guard{99.0, 88.0, 77.0};
        if(bl.step({nan_v, 0.0, 0.0}, guard) != rt::ErrorCode::invalid_argument ||
           guard.position != 99.0 || !near(bl.offset_state().position, 0.005, 1e-14)) {
            return fail("4C backlash non-finite step rejected atomically");
        }

        // Codex #15: ramp_cycles == 1 at b = 1e308 settles directly with zero overflow;
        // ramp_cycles == 10 at b = 1e308 detects Hermite coefficient overflow atomically.
        exec::BacklashCompensator1D bl_huge1;
        if(bl_huge1.configure({1.0e308, 0.0, 1, exec::BacklashBias::symmetric}) != rt::ErrorCode::ok ||
           bl_huge1.prime(0.0, 1) != rt::ErrorCode::ok) {
            return fail("4C Codex #15 huge1 setup");
        }
        otg::State1D out{};
        if(bl_huge1.step({-1.0, 0.0, 0.0}, out) != rt::ErrorCode::ok ||
           bl_huge1.offset_state().position != -0.5e308 ||
           bl_huge1.in_transition()) {
            return fail("4C Codex #15 ramp_cycles=1 b=1e308 direct transition");
        }
        exec::BacklashCompensator1D bl_huge10;
        if(bl_huge10.configure({1.0e308, 0.0, 10, exec::BacklashBias::symmetric}) != rt::ErrorCode::ok ||
           bl_huge10.prime(0.0, 1) != rt::ErrorCode::ok) {
            return fail("4C Codex #15 huge10 setup");
        }
        if(bl_huge10.step({-1.0, 0.0, 0.0}, out) != rt::ErrorCode::invalid_argument ||
           bl_huge10.reversal_count() != 0 ||
           bl_huge10.offset_state().position != 0.5e308) {
            return fail("4C Codex #15 ramp_cycles=10 b=1e308 overflow atomically rejected");
        }

        // Codex R2-F: prime(1e308, +1) -> step(-1e308) with b=0, deadband=0 triggers
        // cleanly via overflow-free deadband comparison without internal Inf arithmetic.
        exec::BacklashCompensator1D bl_ext;
        if(bl_ext.configure({0.0, 0.0, 2, exec::BacklashBias::symmetric}) != rt::ErrorCode::ok ||
           bl_ext.prime(1.0e308, 1) != rt::ErrorCode::ok ||
           bl_ext.step({-1.0e308, 0.0, 0.0}, out) != rt::ErrorCode::ok ||
           bl_ext.engaged_direction() != -1 || bl_ext.reversal_count() != 1 ||
           out.position != -1.0e308) {
            return fail("4C Codex R2-F overflow-free deadband comparison across +/-1e308");
        }
    }

    return 0;
}

int check_4a_master_filter_branch_edges()
{
    const double nan_v = std::numeric_limits<double>::quiet_NaN();
    const double inf_v = std::numeric_limits<double>::infinity();

    // 1. Config validation edges: non-finite modulo_period, non-finite explicit gains,
    //    and Jury kGammaFloor absolute margin boundary.
    {
        exec::MasterTrackingFilter f;
        exec::MasterFilterConfig cfg{};
        cfg.mode = exec::MasterFilterMode::alpha_beta_gamma;
        cfg.pole_radius = 0.7;

        cfg.lead_cycles = nan_v;
        if(f.configure(cfg) != rt::ErrorCode::invalid_argument) return fail("4A edge lead NaN");
        cfg.lead_cycles = 0.0;

        cfg.modulo_period = nan_v;
        if(f.configure(cfg) != rt::ErrorCode::invalid_argument) return fail("4A edge modulo NaN");
        cfg.modulo_period = inf_v;
        if(f.configure(cfg) != rt::ErrorCode::invalid_argument) return fail("4A edge modulo Inf");
        cfg.modulo_period = 0.0;

        cfg.use_explicit_gains = true;
        cfg.alpha = nan_v; cfg.beta = 0.2; cfg.gamma = 0.05;
        if(f.configure(cfg) != rt::ErrorCode::invalid_argument) return fail("4A edge alpha NaN");
        cfg.alpha = 0.5; cfg.beta = nan_v; cfg.gamma = 0.05;
        if(f.configure(cfg) != rt::ErrorCode::invalid_argument) return fail("4A edge beta NaN");
        cfg.alpha = 0.5; cfg.beta = 0.2; cfg.gamma = nan_v;
        if(f.configure(cfg) != rt::ErrorCode::invalid_argument) return fail("4A edge gamma NaN");

        // lhs = 2.5e-15 > rhs*(1+1e-9) (~2.0e-15), but lhs - rhs = 0.5e-15 <= kGammaFloor (1e-15).
        cfg.alpha = 5.0e-8;
        cfg.beta = 5.0e-8;
        cfg.gamma = 2.0e-15;
        if(f.configure(cfg) != rt::ErrorCode::invalid_argument) {
            return fail("4A edge Jury kGammaFloor margin rejection");
        }
    }

    // 2. prime() edges: non-finite args, alpha_beta acceleration clamp, extrapolation overflow.
    {
        exec::MasterTrackingFilter f;
        exec::MasterFilterConfig cfg{};
        cfg.mode = exec::MasterFilterMode::alpha_beta;
        cfg.pole_radius = 0.7;
        cfg.lead_cycles = 0.0;
        if(f.configure(cfg) != rt::ErrorCode::ok) return fail("4A edge prime setup");
        if(f.prime(nan_v, 0.0, 0.0) != rt::ErrorCode::invalid_argument ||
           f.prime(0.0, nan_v, 0.0) != rt::ErrorCode::invalid_argument ||
           f.prime(0.0, 0.0, nan_v) != rt::ErrorCode::invalid_argument) {
            return fail("4A edge prime non-finite rejection");
        }
        if(f.prime(3.0, 1.5, 9.0) != rt::ErrorCode::ok ||
           f.filtered_state().acceleration != 0.0 ||
           f.state().acceleration != 0.0) {
            return fail("4A edge alpha_beta prime clamps acceleration to 0");
        }

        // Linear extrapolation position overflow in prime() and reanchor().
        cfg.mode = exec::MasterFilterMode::alpha_beta_gamma;
        cfg.extrapolation_order = exec::ExtrapolationOrder::linear;
        cfg.lead_cycles = 16.0;
        if(f.configure(cfg) != rt::ErrorCode::ok) return fail("4A edge linear lead setup");
        if(f.prime(1.0e308, 1.0e308, 0.0) != rt::ErrorCode::invalid_argument) {
            return fail("4A edge prime linear extrapolation overflow");
        }
        // Unprimed reanchor delegates to prime().
        if(f.reanchor(42.0) != rt::ErrorCode::ok || !near(f.filtered_state().position, 42.0, 1e-12)) {
            return fail("4A edge unprimed reanchor");
        }
        if(f.prime(0.0, 1.0e307, 0.0) != rt::ErrorCode::ok ||
           f.reanchor(1.0e308) != rt::ErrorCode::invalid_argument ||
           f.filtered_state().position != 0.0) {
            return fail("4A edge reanchor extrapolation overflow atomic");
        }

        // Quadratic extrapolation velocity overflow with finite position.
        cfg.extrapolation_order = exec::ExtrapolationOrder::quadratic;
        cfg.lead_cycles = 1.0;
        if(f.configure(cfg) != rt::ErrorCode::ok ||
           f.prime(-1.0e308, 1.0e308, 1.0e308) != rt::ErrorCode::invalid_argument) {
            return fail("4A edge prime quadratic velocity overflow");
        }
    }

    // 3. update() overflow paths across raw, alpha_beta, alpha_beta_gamma, and extrapolation.
    {
        exec::MasterFilterState out{};

        // Non-modulo raw acceleration overflow and extrapolation overflow.
        exec::MasterTrackingFilter raw;
        exec::MasterFilterConfig rcfg{};
        rcfg.mode = exec::MasterFilterMode::raw;
        rcfg.lead_cycles = 0.0;
        if(raw.configure(rcfg) != rt::ErrorCode::ok ||
           raw.prime(0.0, -1.0e308, 0.0) != rt::ErrorCode::ok ||
           raw.update(1.0e308, out) != rt::ErrorCode::invalid_argument) {
            return fail("4A edge raw a_new overflow");
        }
        rcfg.extrapolation_order = exec::ExtrapolationOrder::linear;
        rcfg.lead_cycles = 16.0;
        if(raw.configure(rcfg) != rt::ErrorCode::ok ||
           raw.prime(0.0, 0.0, 0.0) != rt::ErrorCode::ok ||
           raw.update(2.0e307, out) != rt::ErrorCode::invalid_argument) {
            return fail("4A edge raw update extrapolation overflow");
        }

        // Non-modulo ABG: diff overflow, p_pred overflow, v_pred overflow, residual overflow.
        exec::MasterTrackingFilter abg;
        exec::MasterFilterConfig cfg{};
        cfg.mode = exec::MasterFilterMode::alpha_beta_gamma;
        cfg.pole_radius = 0.7;
        cfg.lead_cycles = 0.0;
        if(abg.configure(cfg) != rt::ErrorCode::ok) return fail("4A edge abg setup");
        if(abg.prime(-1.0e308, 0.0, 0.0) != rt::ErrorCode::ok ||
           abg.update(1.0e308, out) != rt::ErrorCode::invalid_argument) {
            return fail("4A edge non-modulo diff overflow");
        }
        if(abg.prime(1.0e308, 1.0e308, 0.0) != rt::ErrorCode::ok ||
           abg.update(1.0e308, out) != rt::ErrorCode::invalid_argument) {
            return fail("4A edge p_pred overflow");
        }
        if(abg.prime(-1.0e308, 1.0e308, 1.0e308) != rt::ErrorCode::ok ||
           abg.update(0.0, out) != rt::ErrorCode::invalid_argument) {
            return fail("4A edge v_pred overflow");
        }
        if(abg.prime(0.0, -1.0e308, 0.0) != rt::ErrorCode::ok ||
           abg.update(1.0e308, out) != rt::ErrorCode::invalid_argument) {
            return fail("4A edge residual overflow");
        }

        // p_new overflow (alpha > 1).
        exec::MasterFilterConfig p_ov{};
        p_ov.mode = exec::MasterFilterMode::alpha_beta_gamma;
        p_ov.use_explicit_gains = true;
        p_ov.alpha = 1.5; p_ov.beta = 0.9; p_ov.gamma = 0.5;
        if(abg.configure(p_ov) != rt::ErrorCode::ok ||
           abg.prime(0.5e308, 0.0, 0.0) != rt::ErrorCode::ok ||
           abg.update(1.7e308, out) != rt::ErrorCode::invalid_argument) {
            return fail("4A edge p_new overflow");
        }
        // v_new overflow with finite p_new.
        exec::MasterFilterConfig v_ov{};
        v_ov.mode = exec::MasterFilterMode::alpha_beta;
        v_ov.use_explicit_gains = true;
        v_ov.alpha = 0.5; v_ov.beta = 2.5; v_ov.gamma = 0.0;
        if(abg.configure(v_ov) != rt::ErrorCode::ok ||
           abg.prime(0.0, 0.0, 0.0) != rt::ErrorCode::ok ||
           abg.update(1.0e308, out) != rt::ErrorCode::invalid_argument) {
            return fail("4A edge v_new overflow");
        }
        // a_new overflow with finite p_new and v_new.
        exec::MasterFilterConfig a_ov{};
        a_ov.mode = exec::MasterFilterMode::alpha_beta_gamma;
        a_ov.use_explicit_gains = true;
        a_ov.alpha = 0.5; a_ov.beta = 0.5; a_ov.gamma = 0.2;
        if(abg.configure(a_ov) != rt::ErrorCode::ok ||
           abg.prime(0.0, -1.6e308, 1.6e308) != rt::ErrorCode::ok ||
           abg.update(0.8e308, out) != rt::ErrorCode::invalid_argument) {
            return fail("4A edge a_new overflow");
        }
    }

    // 4. Modulo unwrapping edge cases: unprimed split out_of_range, turns_mag Inf,
    //    exact sum_gt_half boundary, +/-MaxModuloTurnsInt wrap overflow,
    //    mag_turns > MaxModuloTurns, and cand_pos overflow.
    {
        exec::MasterFilterState out{};
        exec::MasterFilterConfig mcfg{};
        mcfg.mode = exec::MasterFilterMode::raw;
        mcfg.lead_cycles = 0.0;
        mcfg.modulo_period = 1.0;

        exec::MasterTrackingFilter f;
        if(f.configure(mcfg) != rt::ErrorCode::ok ||
           f.update(2.0e12, out) != rt::ErrorCode::out_of_range) {
            return fail("4A edge unprimed modulo out_of_range");
        }

        // turns_mag == +Inf in split_to_turns_phase.
        exec::MasterFilterConfig tiny_m = mcfg;
        tiny_m.modulo_period = exec::MasterTrackingFilter::MinModuloPeriod;
        if(f.configure(tiny_m) != rt::ErrorCode::ok ||
           f.update(1.0e100, out) != rt::ErrorCode::out_of_range) {
            return fail("4A edge turns_mag Inf out_of_range");
        }

        // Exact half-turn boundary for sum_gt_half (cur_phase=0.3 > 0, z_rem=-0.2 < 0 -> sum == 0.5).
        if(f.configure(mcfg) != rt::ErrorCode::ok ||
           f.prime(0.3, 0.0, 0.0) != rt::ErrorCode::ok ||
           f.update(-0.2, out) != rt::ErrorCode::ok ||
           !near(out.position, -0.2, 1e-15)) {
            return fail("4A edge sum_gt_half exact half boundary no wrap");
        }

        // mag_turns > MaxModuloTurns (cand_turns == 1e12, z_rem == 0.3).
        if(f.prime(1.0e12, 0.0, 0.0) != rt::ErrorCode::ok ||
           f.update(0.3, out) != rt::ErrorCode::out_of_range) {
            return fail("4A edge mag_turns > MaxModuloTurns");
        }

        // Positive cand_turns > MaxModuloTurnsInt (1e12 + 1e-5 rounds to 1e12 in double).
        if(f.prime(1.0e12, 0.0, 0.0) != rt::ErrorCode::ok ||
           f.update(1.0e-5, out) != rt::ErrorCode::ok ||
           f.update(-0.5, out) != rt::ErrorCode::out_of_range) {
            return fail("4A edge cand_turns > +MaxModuloTurnsInt");
        }

        // Negative cand_turns < -MaxModuloTurnsInt.
        if(f.prime(-1.0e12, 0.0, 0.0) != rt::ErrorCode::ok ||
           f.update(-1.0e-5, out) != rt::ErrorCode::ok ||
           f.update(0.499995, out) != rt::ErrorCode::out_of_range) {
            return fail("4A edge cand_turns < -MaxModuloTurnsInt");
        }

        // cand_pos overflow at period = 1e308 across 2 forward wraps.
        exec::MasterFilterConfig big_m = mcfg;
        big_m.modulo_period = 1.0e308;
        if(f.configure(big_m) != rt::ErrorCode::ok ||
           f.prime(0.0, 0.0, 0.0) != rt::ErrorCode::ok ||
           f.update(0.3e308, out) != rt::ErrorCode::ok ||
           f.update(-0.3e308, out) != rt::ErrorCode::ok ||
           f.update(0.2e308, out) != rt::ErrorCode::ok ||
           f.update(-0.4e308, out) != rt::ErrorCode::invalid_argument) {
            return fail("4A edge cand_pos overflow");
        }
    }

    return 0;
}

int check_4b_input_shaper_branch_edges()
{
    const double nan_v = std::numeric_limits<double>::quiet_NaN();
    const double inf_v = std::numeric_limits<double>::infinity();

    // 1. freq_cycles_from_hz validation & overflow/underflow edges.
    if(stream::freq_cycles_from_hz(nan_v, 1000.0) ||
       stream::freq_cycles_from_hz(25.0, nan_v) ||
       stream::freq_cycles_from_hz(-1.0, 1000.0) ||
       stream::freq_cycles_from_hz(1.0e308, 1.0e-308) ||
       stream::freq_cycles_from_hz(1.0e-308, 1.0e308)) {
        return fail("4B edge freq_cycles_from_hz rejection");
    }

    // 2. configure() rejection edges across ZV, ZVD, EI, and 2-mode cascade.
    stream::InputShaper1D shaper;
    {
        // Combined 2-mode delay > MaxDelayCycles where each mode fits individually.
        stream::InputShaperConfig c{};
        c.mode_count = 2;
        c.mode[0] = {stream::InputShaperType::zv, 0.00167, 0.0, 0.05};
        c.mode[1] = {stream::InputShaperType::zv, 0.00167, 0.0, 0.05};
        if(shaper.configure(c) != rt::ErrorCode::out_of_range) {
            return fail("4B edge 2-mode combined delay out_of_range");
        }
    }
    {
        // Non-finite / non-positive freq and non-finite / negative damping.
        stream::InputShaperConfig c{};
        c.mode_count = 1;
        c.mode[0] = {stream::InputShaperType::zv, nan_v, 0.0, 0.05};
        if(shaper.configure(c) != rt::ErrorCode::invalid_argument) return fail("4B edge freq NaN");
        c.mode[0] = {stream::InputShaperType::zv, 0.0, 0.0, 0.05};
        if(shaper.configure(c) != rt::ErrorCode::invalid_argument) return fail("4B edge freq 0");
        c.mode[0] = {stream::InputShaperType::zv, 0.05, nan_v, 0.05};
        if(shaper.configure(c) != rt::ErrorCode::invalid_argument) return fail("4B edge damp NaN");
        c.mode[0] = {stream::InputShaperType::zv, 0.05, -0.01, 0.05};
        if(shaper.configure(c) != rt::ErrorCode::invalid_argument) return fail("4B edge damp < 0");
    }
    {
        // build_zv_kernel edges: omega_n overflow, omega_d <= 1e-9, half_period > 513,
        // and half_period = 512.5 triggering add_split_impulse delay_cycles > MaxDelayCycles.
        stream::InputShaperConfig c{};
        c.mode_count = 1;
        c.mode[0] = {stream::InputShaperType::zv, 1.0e308, 0.0, 0.05};
        if(shaper.configure(c) != rt::ErrorCode::invalid_argument) return fail("4B edge omega_n Inf");
        c.mode[0] = {stream::InputShaperType::zv, 1.0e-12, 0.0, 0.05};
        if(shaper.configure(c) != rt::ErrorCode::invalid_argument) return fail("4B edge omega_d <= 1e-9");
        c.mode[0] = {stream::InputShaperType::zv, 0.0005, 0.0, 0.05};
        if(shaper.configure(c) != rt::ErrorCode::out_of_range) return fail("4B edge half_period > 513");
        c.mode[0] = {stream::InputShaperType::zv, 1.0 / 1025.0, 0.0, 0.05};
        if(shaper.configure(c) != rt::ErrorCode::out_of_range) {
            return fail("4B edge add_split_impulse delay > MaxDelayCycles");
        }
        // ZVD convolve_self out_of_range (ZV fits at 334, ZVD needs 668 > 512).
        c.mode[0] = {stream::InputShaperType::zvd, 0.0015, 0.0, 0.05};
        if(shaper.configure(c) != rt::ErrorCode::out_of_range) {
            return fail("4B edge ZVD convolve_self out_of_range");
        }
    }
    {
        // EI edges: v_tol NaN, freq >= f_nyq, nyq_delta <= 1e-6, baseline ZVD out_of_range.
        stream::InputShaperConfig c{};
        c.mode_count = 1;
        c.mode[0] = {stream::InputShaperType::ei, 0.05, 0.0, nan_v};
        if(shaper.configure(c) != rt::ErrorCode::invalid_argument) return fail("4B edge EI v_tol NaN");
        c.mode[0] = {stream::InputShaperType::ei, 0.5, 0.0, 0.05};
        if(shaper.configure(c) != rt::ErrorCode::invalid_argument) return fail("4B edge EI freq >= f_nyq");
        c.mode[0] = {stream::InputShaperType::ei, 0.5 - 3.0e-7, 0.0, 0.05};
        if(shaper.configure(c) != rt::ErrorCode::invalid_argument) return fail("4B edge EI nyq_delta <= 1e-6");
        c.mode[0] = {stream::InputShaperType::ei, 0.0005, 0.0, 0.05};
        if(shaper.configure(c) != rt::ErrorCode::out_of_range) return fail("4B edge EI f_lo ZV out_of_range");
        c.mode[0] = {stream::InputShaperType::ei, 0.001, 0.0, 0.05};
        if(shaper.configure(c) != rt::ErrorCode::out_of_range) return fail("4B edge EI ZVD convolve out_of_range");
    }
    {
        // 2-mode cascade with long low-frequency ZV + wide high-frequency EI exercises
        // v_ub > w_ub clamping inside certify_continuum_bound().
        stream::InputShaperConfig c{};
        c.mode_count = 2;
        c.mode[0] = {stream::InputShaperType::zv, 0.002, 0.0, 0.05};
        c.mode[1] = {stream::InputShaperType::ei, 0.30, 0.0, 0.25};
        if(shaper.configure(c) != rt::ErrorCode::ok) {
            return fail("4B edge long-ZV + wide-EI cascade configure");
        }
        const auto vr = shaper.evaluate_residual_vibration(0.30, 0.0);
        if(!vr || vr.value() > 0.25) {
            return fail("4B edge long-ZV + wide-EI residual bound");
        }

        // Long ZV (delay ~455) + tight high-frequency EI (v_tol = 1e-3): combined
        // L2 curvature bound exhausts certify_continuum_bound() kMaxSplits cleanly.
        stream::InputShaperConfig c_split{};
        c_split.mode_count = 2;
        c_split.mode[0] = {stream::InputShaperType::zv, 0.0011, 0.0, 0.05};
        c_split.mode[1] = {stream::InputShaperType::ei, 0.30, 0.0, stream::InputShaper1D::MinEiTolerance};
        if(shaper.configure(c_split) != rt::ErrorCode::invalid_argument) {
            return fail("4B edge certify_continuum_bound split-budget rejection");
        }
    }

    // 3. tap() OOB, prime() non-finite, step() candidate overflow, and
    //    evaluate_residual_vibration() invalid/overflow/underflow edges.
    {
        stream::InputShaperConfig c{};
        c.mode_count = 1;
        c.mode[0] = {stream::InputShaperType::zv, 0.05, 0.0, 0.05};
        if(shaper.configure(c) != rt::ErrorCode::ok) return fail("4B edge runtime setup");
        const stream::ShaperTap oob = shaper.tap(shaper.tap_count());
        if(oob.delay_cycles != 0 || oob.weight != 0.0) {
            return fail("4B edge tap OOB returns zero tap");
        }
        if(shaper.prime(nan_v) != rt::ErrorCode::invalid_argument ||
           shaper.prime(otg::State1D{0.0, inf_v, 0.0}) != rt::ErrorCode::invalid_argument) {
            return fail("4B edge prime non-finite rejection");
        }
        if(shaper.prime(-1.0e308) != rt::ErrorCode::ok) return fail("4B edge prime -1e308");
        otg::State1D out{123.0, 0.0, 0.0};
        if(shaper.step(otg::State1D{1.0e308, 0.0, 0.0}, out) != rt::ErrorCode::invalid_argument ||
           out.position != 123.0) {
            return fail("4B edge step candidate overflow rejected atomically");
        }
        if(shaper.evaluate_residual_vibration(nan_v, 0.0) ||
           shaper.evaluate_residual_vibration(0.0, 0.0) ||
           shaper.evaluate_residual_vibration(-0.1, 0.0) ||
           shaper.evaluate_residual_vibration(0.05, nan_v) ||
           shaper.evaluate_residual_vibration(0.05, -0.1) ||
           shaper.evaluate_residual_vibration(0.05, 1.0) ||
           shaper.evaluate_residual_vibration(1.0e308, 0.0) ||
           shaper.evaluate_residual_vibration(std::numeric_limits<double>::denorm_min(),
                                              std::nextafter(1.0, 0.0))) {
            return fail("4B edge evaluate_residual_vibration rejects invalid/overflow/underflow");
        }
    }

    return 0;
}

int check_4c_mech_comp_branch_edges()
{
    const double nan_v = std::numeric_limits<double>::quiet_NaN();

    // 1. PitchErrorTable::build() validation & extreme-scale edges.
    {
        exec::PitchErrorTable tbl;
        const exec::PitchErrorPoint bad_nom[2] = {{nan_v, 0.0}, {1.0, 0.0}};
        const exec::PitchErrorPoint bad_err[2] = {{0.0, nan_v}, {1.0, 0.0}};
        const exec::PitchErrorPoint m_ov[2] = {{1.0e308, 1.0e308}, {1.5e308, 0.0}};
        const exec::PitchErrorPoint span_ov[2] = {{-1.0e308, 0.0}, {1.0e308, 0.0}};
        const exec::PitchErrorPoint diffy_ov[2] = {{0.0, -1.0e308}, {1.0, 1.0e308}};
        const exec::PitchErrorPoint mspan_ov[2] = {{-0.8e308, -0.4e308}, {0.8e308, 0.4e308}};
        const double x53 = std::ldexp(1.0, 53);
        const exec::PitchErrorPoint mspan_zero[2] = {{x53, 0.0}, {x53 + 2.0, -1.0}};
        const exec::PitchErrorPoint slope_half[2] = {{0.0, 0.0}, {1.0, 0.5}};
        const exec::PitchErrorPoint slope_3q[2] = {{0.0, 0.0}, {1.0, 0.75}};
        const exec::PitchErrorPoint slope_2[2] = {{0.0, 0.0}, {1.0, 2.0}};

        if(tbl.build(bad_nom, 2) != rt::ErrorCode::invalid_argument ||
           tbl.build(bad_err, 2) != rt::ErrorCode::invalid_argument ||
           tbl.build(m_ov, 2) != rt::ErrorCode::invalid_argument ||
           tbl.build(span_ov, 2) != rt::ErrorCode::invalid_argument ||
           tbl.build(diffy_ov, 2) != rt::ErrorCode::invalid_argument ||
           tbl.build(mspan_ov, 2) != rt::ErrorCode::invalid_argument ||
           tbl.build(mspan_zero, 2) != rt::ErrorCode::invalid_argument ||
           tbl.build(slope_3q, 2) != rt::ErrorCode::invalid_argument ||
           tbl.build(slope_2, 2) != rt::ErrorCode::invalid_argument ||
           tbl.build(slope_half, 2) != rt::ErrorCode::ok) {
            return fail("4C edge pitch build validation matrix");
        }
    }

    // 2. PCHIP interior diff > 60 (both sides), d2_1 overflow with finite d2_0,
    //    endpoint zero/sign-flip, c2_s == 0, and knot slope |d1_0| > 0.5 / |d1_1| > 0.5.
    {
        exec::PitchErrorTable tbl;
        const exec::PitchErrorPoint diff_l[3] = {
            {0.0, 0.0}, {1.0, std::ldexp(1.0, -70)}, {2.0, 0.25}};
        const exec::PitchErrorPoint diff_r[3] = {
            {0.0, 0.0}, {1.0, 0.25}, {1.0 + std::ldexp(1.0, 70), 0.5}};
        if(tbl.build(diff_l, 3, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::ok ||
           tbl.build(diff_r, 3, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::ok) {
            return fail("4C edge PCHIP diff > 60");
        }

        // d2_0 == 0 (finite), d2_1 == -Inf.
        const double h_tiny = 4.0e-309;
        const exec::PitchErrorPoint d21_ov[3] = {
            {0.0, 0.0}, {h_tiny, 0.25 * h_tiny}, {2.0 * h_tiny, 0.25 * h_tiny}};
        if(tbl.build(d21_ov, 3, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::invalid_argument) {
            return fail("4C edge PCHIP d2_1 overflow");
        }

        // Exact zero endpoint slope (w0*d0 - w1*d1 == 0) and sign-flipped endpoint slope.
        const exec::PitchErrorPoint ep_zero[3] = {{0.0, 0.0}, {1.0, 0.05}, {2.0, 0.20}};
        const exec::PitchErrorPoint ep_flip[3] = {{0.0, 0.0}, {1.0, 0.05}, {2.0, 0.25}};
        const exec::PitchErrorPoint c2_zero[3] = {{0.0, 0.0}, {1.0, 0.25}, {2.0, 0.25}};
        if(tbl.build(ep_zero, 3, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::ok ||
           tbl.build(ep_flip, 3, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::ok ||
           tbl.build(c2_zero, 3, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::ok) {
            return fail("4C edge PCHIP endpoint slope and c2_s==0");
        }

        // Knot slope |d1_0| > 0.5 and |d1_1| > 0.5 with all secants <= 0.5.
        const exec::PitchErrorPoint d10_gt[3] = {{0.0, 0.0}, {1.0, 0.45}, {2.0, 0.0}};
        const exec::PitchErrorPoint d11_gt[3] = {{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.45}};
        if(tbl.build(d10_gt, 3, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::invalid_argument ||
           tbl.build(d11_gt, 3, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::invalid_argument) {
            return fail("4C edge knot slope > 0.5 rejected");
        }
    }

    // 3. Cubic spline edges: all-zero table, shifted_exp < -1021, back-sub underflow,
    //    materialize_against eb - term.exp <= 60, and m2_s overflow.
    {
        exec::PitchErrorTable tbl;
        const exec::PitchErrorPoint all_zero[4] = {{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}, {3.0, 0.0}};
        if(tbl.build(all_zero, 4, exec::PitchInterpolationMode::cubic_spline) != rt::ErrorCode::ok ||
           !near(tbl.evaluate(1.5).value().error, 0.0, 0.0)) {
            return fail("4C edge cubic_spline all-zero");
        }

        const exec::PitchErrorPoint tiny_diff[4] = {
            {0.0, 0.0},
            {1.0, 0.25},
            {2.0, 0.25},
            {2.0 + std::ldexp(1.0, 1022), 0.25 + std::ldexp(1.0, -50)},
        };
        if(tbl.build(tiny_diff, 4, exec::PitchInterpolationMode::cubic_spline) != rt::ErrorCode::invalid_argument) {
            return fail("4C edge cubic_spline shifted_exp < -1021");
        }

        const exec::PitchErrorPoint back_uf[4] = {
            {-2.0e-300, 0.0}, {-1.0e-300, 0.0}, {0.0, 0.0}, {1.0e300, 0.25e300}};
        if(tbl.build(back_uf, 4, exec::PitchInterpolationMode::cubic_spline) != rt::ErrorCode::invalid_argument) {
            return fail("4C edge cubic_spline back-sub materialize_against");
        }

        const exec::PitchErrorPoint close_eb[4] = {
            {-std::ldexp(1.0, 540), -std::ldexp(1.0, 50)},
            {0.0, 0.0},
            {1.0, 0.0},
            {2.0, std::ldexp(1.0, -1018)},
        };
        if(tbl.build(close_eb, 4, exec::PitchInterpolationMode::cubic_spline) != rt::ErrorCode::invalid_argument) {
            return fail("4C edge cubic_spline materialize_against eb - exp <= 60");
        }

        const double h_tiny = 1.0e-309;
        const exec::PitchErrorPoint m2_ov[4] = {
            {0.0, 0.0}, {h_tiny, 0.0}, {2.0 * h_tiny, 0.3 * h_tiny}, {3.0 * h_tiny, 0.3 * h_tiny}};
        if(tbl.build(m2_ov, 4, exec::PitchInterpolationMode::cubic_spline) != rt::ErrorCode::invalid_argument) {
            return fail("4C edge cubic_spline m2_s overflow");
        }
    }

    // 4. evaluate / compensate_state / invert_position / invert_state edge paths.
    {
        // Cubic arch error overflow at midpoint while knots/slopes/curvatures are finite.
        exec::PitchErrorTable arch;
        const exec::PitchErrorPoint arch_pts[4] = {
            {-1.7e308, 1.74e308},
            {-1.6e308, 1.78e308},
            {-1.0e308, 1.78e308},
            {-0.9e308, 1.74e308},
        };
        if(arch.build(arch_pts, 4, exec::PitchInterpolationMode::cubic_spline) != rt::ErrorCode::ok) {
            return fail("4C edge arch build");
        }
        if(arch.evaluate(-1.3e308).error() != rt::ErrorCode::invalid_argument ||
           arch.compensate_state({-1.3e308, 0.0, 0.0}).error() != rt::ErrorCode::invalid_argument ||
           arch.invert_position(0.48e308).error() != rt::ErrorCode::invalid_argument) {
            return fail("4C edge arch midpoint error overflow");
        }

        // compensate_state & invert_state velocity^2 acceleration overflow.
        exec::PitchErrorTable curved;
        const exec::PitchErrorPoint cpts[3] = {{0.0, 0.0}, {1.0, 0.1}, {2.0, 0.0}};
        if(curved.build(cpts, 3, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::ok ||
           curved.compensate_state({0.5, 1.0e200, 0.0}).error() != rt::ErrorCode::invalid_argument ||
           curved.invert_state({0.5, 1.0e200, 0.0}).error() != rt::ErrorCode::invalid_argument) {
            return fail("4C edge state v^2 acceleration overflow");
        }

        // invert_position outside-left / outside-right overflow + invert_state propagation.
        exec::PitchErrorTable pos_err, neg_err;
        const exec::PitchErrorPoint pe[2] = {{-0.5e308, 1.0e308}, {0.0, 1.0e308}};
        const exec::PitchErrorPoint ne[2] = {{0.0, -1.0e308}, {0.5e308, -1.0e308}};
        if(pos_err.build(pe, 2) != rt::ErrorCode::ok ||
           neg_err.build(ne, 2) != rt::ErrorCode::ok ||
           pos_err.invert_position(-1.0e308).error() != rt::ErrorCode::invalid_argument ||
           pos_err.invert_state({-1.0e308, 0.0, 0.0}).error() != rt::ErrorCode::invalid_argument ||
           neg_err.invert_position(1.0e308).error() != rt::ErrorCode::invalid_argument) {
            return fail("4C edge invert outside-clamp overflow");
        }

        // Right-side asymptotic regime (from_left == false, target_scaled < 1e-20).
        const double H = std::ldexp(1.0, 1023);
        const double tiny_m = std::ldexp(1.0, -53);
        const exec::PitchErrorPoint right_asym[2] = {{-H, -0.25 * H}, {0.0, 0.0}};
        exec::PitchErrorTable ra_tbl;
        if(ra_tbl.build(right_asym, 2, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::ok) {
            return fail("4C edge right asymptotic build");
        }
        const auto fw_ra = ra_tbl.compensate_state({-tiny_m, 0.0, 0.0});
        const auto inv_ra = ra_tbl.invert_position(fw_ra.value().position);
        if(!fw_ra || !inv_ra || !near(inv_ra.value(), -tiny_m, 1e-14 * tiny_m)) {
            return fail("4C edge right asymptotic exact round-trip");
        }

        // Steeply curved spline inversion sweep to exercise safeguarded Newton + bisection.
        const exec::PitchErrorPoint steep_sp[5] = {
            {-2.0, 0.0}, {-1.0, 0.0}, {0.0, 0.30}, {1.0, 0.30}, {2.0, 0.0}};
        exec::PitchErrorTable sp_tbl;
        if(sp_tbl.build(steep_sp, 5, exec::PitchInterpolationMode::cubic_spline) != rt::ErrorCode::ok) {
            return fail("4C edge steep spline build");
        }
        for(int k = 1; k < 200; ++k) {
            const double x = -1.0 + 2.0 * (static_cast<double>(k) / 200.0);
            const auto fw = sp_tbl.compensate_state({x, 0.0, 0.0});
            const auto iv = sp_tbl.invert_position(fw.value().position);
            if(!fw || !iv || !near(iv.value(), x, 1e-12)) {
                return fail("4C edge steep spline invert sweep");
            }
        }

        // Near-extremal-slope PCHIP intervals (delta = +/-0.4999) where initial Newton step
        // exceeds the slope-derived [lo, hi] bracket and exercises bisection safeguard.
        const exec::PitchErrorPoint bisect_neg[4] = {
            {-1.0, 0.496}, {0.0, 0.0}, {1.0, -0.495}, {2.0, -0.991}};
        const exec::PitchErrorPoint bisect_pos[4] = {
            {-1.0, -0.496}, {0.0, 0.0}, {1.0, 0.495}, {2.0, 0.991}};
        exec::PitchErrorTable bn_tbl, bp_tbl;
        if(bn_tbl.build(bisect_neg, 4, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::ok ||
           bp_tbl.build(bisect_pos, 4, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::ok) {
            return fail("4C edge bisect safeguard build");
        }
        const double probes[5] = {1.0e-4, 1.0e-3, 1.0e-2, 0.05, 0.2};
        for(double xp : probes) {
            const auto fn = bn_tbl.compensate_state({xp, 0.0, 0.0});
            const auto in = bn_tbl.invert_position(fn.value().position);
            const auto fp = bp_tbl.compensate_state({xp, 0.0, 0.0});
            const auto ip = bp_tbl.invert_position(fp.value().position);
            if(!fn || !in || !near(in.value(), xp, 1e-12) ||
               !fp || !ip || !near(ip.value(), xp, 1e-12)) {
                return fail("4C edge bisect safeguard round-trip");
            }
        }
    }

    // 5. BacklashCompensator1D edges: NaN config, neutral prime(0), deadband==0,
    //    negative engagement from neutral, already-at-target multi-cycle settle,
    //    and candidate / next_offset overflow.
    {
        exec::BacklashCompensator1D bl;
        if(bl.configure({nan_v, 0.0, 1, exec::BacklashBias::symmetric}) != rt::ErrorCode::invalid_argument ||
           bl.configure({0.01, nan_v, 1, exec::BacklashBias::symmetric}) != rt::ErrorCode::invalid_argument) {
            return fail("4C edge backlash NaN config");
        }

        if(bl.configure({0.02, 0.01, 10, exec::BacklashBias::positive_side}) != rt::ErrorCode::ok ||
           bl.prime(0.0, 0) != rt::ErrorCode::ok) {
            return fail("4C edge backlash neutral prime");
        }
        otg::State1D out{};
        // Zero move from neutral: hits exceeds_deadband !(high > low) and both neutral branches false.
        if(bl.step({0.0, 0.0, 0.0}, out) != rt::ErrorCode::ok ||
           bl.engaged_direction() != 0 || bl.reversal_count() != 0) {
            return fail("4C edge backlash neutral zero move");
        }
        // Negative move > deadband from neutral: engages -1 with positive_side target == 0.0 == offset_.position.
        if(bl.step({-0.05, 0.0, 0.0}, out) != rt::ErrorCode::ok ||
           bl.engaged_direction() != -1 || bl.reversal_count() != 1 || bl.in_transition()) {
            return fail("4C edge backlash neutral negative immediate settle");
        }

        // candidate overflow (finite offset + huge nominal).
        if(bl.configure({1.0e308, 0.0, 1, exec::BacklashBias::symmetric}) != rt::ErrorCode::ok ||
           bl.prime(0.0, 1) != rt::ErrorCode::ok ||
           bl.step({1.5e308, 0.0, 0.0}, out) != rt::ErrorCode::invalid_argument) {
            return fail("4C edge backlash candidate overflow");
        }

        // next_offset acceleration overflow (finite next_c[], 20*next_c[5] overflows).
        if(bl.configure({1.0e307, 0.0, 2, exec::BacklashBias::symmetric}) != rt::ErrorCode::ok ||
           bl.prime(0.0, 1) != rt::ErrorCode::ok ||
           bl.step({-1.0, 0.0, 0.0}, out) != rt::ErrorCode::invalid_argument ||
           bl.reversal_count() != 0) {
            return fail("4C edge backlash next_offset overflow atomic");
        }
    }

    return 0;
}

// =========================================================================
// Multi-operator randomized-config + full-chain 10,000-frame toxic fuzz
// =========================================================================
int check_composed_pipeline_and_fuzz()
{
    DetRng rng(0xC0FFEE4B108ULL);
    const double nan_v = std::numeric_limits<double>::quiet_NaN();
    const double inf_v = std::numeric_limits<double>::infinity();

    // Part A: Randomized valid/invalid configuration fuzz across ALL 4 operators.
    {
        exec::MasterTrackingFilter mf;
        stream::InputShaper1D shaper;
        exec::PitchErrorTable pitch;
        exec::BacklashCompensator1D backlash;

        for(int trial = 0; trial < 120; ++trial) {
            // 1. MasterTrackingFilter random valid/invalid config.
            exec::MasterFilterConfig mc{};
            mc.mode = static_cast<exec::MasterFilterMode>(trial % 3);
            mc.extrapolation_order = static_cast<exec::ExtrapolationOrder>((trial / 3) % 3);
            mc.pole_radius = (trial % 5 == 0) ? (1.0 + rng.uniform01()) : (0.1 + 0.85 * rng.uniform01());
            mc.lead_cycles = (trial % 7 == 0) ? -1.0 : (16.0 * rng.uniform01());
            mc.modulo_period = (trial % 4 == 0) ? (10.0 + 350.0 * rng.uniform01()) : 0.0;
            const rt::ErrorCode rc_m = mf.configure(mc);
            const bool expect_m_ok =
                mc.lead_cycles >= 0.0 && mc.lead_cycles <= 16.0 &&
                (mc.mode == exec::MasterFilterMode::raw ||
                 (mc.pole_radius > 0.0 && mc.pole_radius <= exec::MasterTrackingFilter::MaxPoleRadius));
            if((rc_m == rt::ErrorCode::ok) != expect_m_ok) {
                return fail("fuzz random MasterTrackingFilter config classification");
            }

            // 2. InputShaper1D random valid/invalid config (all 5 types).
            stream::InputShaperConfig sc{};
            sc.mode_count = 1 + (static_cast<std::size_t>(trial) % 2);
            for(std::size_t m = 0; m < sc.mode_count; ++m) {
                const int t_idx = (trial + static_cast<int>(m)) % 5;
                sc.mode[m].type = static_cast<stream::InputShaperType>(t_idx);
                sc.mode[m].natural_freq_cycles = 0.03 + 0.25 * rng.uniform01();
                sc.mode[m].damping_ratio = (trial % 11 == 0) ? 0.6 : (0.4 * rng.uniform01());
                sc.mode[m].residual_tolerance = 0.02 + 0.15 * rng.uniform01();
            }
            const rt::ErrorCode rc_s = shaper.configure(sc);
            if(rc_s == rt::ErrorCode::ok) {
                double wsum = 0.0;
                for(std::size_t j = 0; j < shaper.tap_count(); ++j) {
                    if(!(shaper.tap(j).weight > 0.0)) return fail("fuzz shaper positive weight");
                    wsum += shaper.tap(j).weight;
                }
                if(!near(wsum, 1.0, 1e-13)) return fail("fuzz shaper unit sum");
            }

            // 3. PitchErrorTable random smooth/steep table.
            exec::PitchErrorPoint rpts[12]{};
            double rx = -20.0;
            const double amp = (trial % 6 == 0) ? 0.8 : 0.05;
            for(std::size_t i = 0; i < 12; ++i) {
                if(i > 0) rx += 1.0 + rng.uniform01();
                rpts[i] = {rx, amp * std::sin(0.7 * rx)};
            }
            const auto pmode = (trial & 1) ? exec::PitchInterpolationMode::cubic_spline
                                           : exec::PitchInterpolationMode::pchip;
            if(pitch.build(rpts, 12, pmode) == rt::ErrorCode::ok) {
                const double qx = 0.5 * (rpts[4].nominal + rpts[5].nominal);
                const auto ev = pitch.evaluate(qx);
                if(!ev || std::fabs(ev.value().first_derivative) > 0.5 + 1e-12) {
                    return fail("fuzz pitch slope guard invariant");
                }
            }

            // 4. BacklashCompensator1D random config.
            exec::BacklashConfig bc{};
            bc.backlash_amount = (trial % 9 == 0) ? -0.01 : (0.1 * rng.uniform01());
            bc.reversal_deadband = 0.02 * rng.uniform01();
            bc.ramp_cycles = 1 + (trial % 40);
            bc.bias = static_cast<exec::BacklashBias>(trial % 3);
            const rt::ErrorCode rc_b = backlash.configure(bc);
            if((rc_b == rt::ErrorCode::ok) != (bc.backlash_amount >= 0.0)) {
                return fail("fuzz backlash config classification");
            }
        }
    }

    // Part B: 10,000-frame composed pipeline with INDEPENDENT toxic NaN/+Inf/-Inf
    // injection into EVERY single operator (never short-circuiting downstream!).
    exec::MasterTrackingFilter mf;
    exec::MasterFilterConfig mf_cfg{};
    mf_cfg.mode = exec::MasterFilterMode::alpha_beta_gamma;
    mf_cfg.pole_radius = 0.8;
    mf_cfg.lead_cycles = 1.0;
    if(mf.configure(mf_cfg) != rt::ErrorCode::ok) return fail("fuzz mf setup");

    stream::InputShaper1D shaper;
    stream::InputShaperConfig sh_cfg{};
    sh_cfg.mode_count = 1;
    sh_cfg.mode[0] = {stream::InputShaperType::ei, 0.05, 0.08, 0.05};
    if(shaper.configure(sh_cfg) != rt::ErrorCode::ok) return fail("fuzz shaper setup");

    exec::PitchErrorPoint pts[16]{};
    for(std::size_t i = 0; i < 16; ++i) {
        pts[i] = {static_cast<double>(i) * 5.0 - 25.0, 0.02 * std::sin(static_cast<double>(i) * 0.5)};
    }
    exec::PitchErrorTable pitch;
    if(pitch.build(pts, 16, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::ok) {
        return fail("fuzz pitch setup");
    }

    exec::BacklashCompensator1D backlash;
    if(backlash.configure({0.01, 0.002, 15, exec::BacklashBias::symmetric}) != rt::ErrorCode::ok) {
        return fail("fuzz backlash setup");
    }

    for(int k = 0; k < 10000; ++k) {
        const double toxic = (k % 3 == 0) ? nan_v : ((k % 3 == 1) ? inf_v : -inf_v);
        const double true_x = 15.0 * std::sin(0.01 * static_cast<double>(k));
        const double clean_z = true_x + 0.002 * rng.uniform_sym();

        // Independently probe toxic rejection on each operator every ~83 frames
        // without skipping the downstream operators.
        if((k % 83) == 0) {
            exec::MasterFilterState mf_guard = mf.state();
            if(mf.update(toxic, mf_guard) != rt::ErrorCode::invalid_argument) {
                return fail("fuzz independent toxic mf");
            }
            otg::State1D sh_guard{1.0, 2.0, 3.0};
            if(shaper.step({toxic, 0.0, 0.0}, sh_guard) != rt::ErrorCode::invalid_argument ||
               shaper.step({0.0, toxic, 0.0}, sh_guard) != rt::ErrorCode::invalid_argument ||
               shaper.step({0.0, 0.0, toxic}, sh_guard) != rt::ErrorCode::invalid_argument ||
               sh_guard.position != 1.0) {
                return fail("fuzz independent toxic shaper");
            }
            if(pitch.evaluate(toxic).error() != rt::ErrorCode::invalid_argument ||
               pitch.compensate_state({toxic, 0.0, 0.0}).error() != rt::ErrorCode::invalid_argument ||
               pitch.invert_position(toxic).error() != rt::ErrorCode::invalid_argument ||
               pitch.invert_state({0.0, toxic, 0.0}).error() != rt::ErrorCode::invalid_argument) {
                return fail("fuzz independent toxic pitch");
            }
            otg::State1D bl_guard{4.0, 5.0, 6.0};
            if(backlash.step({toxic, 0.0, 0.0}, bl_guard) != rt::ErrorCode::invalid_argument ||
               backlash.step({0.0, toxic, 0.0}, bl_guard) != rt::ErrorCode::invalid_argument ||
               backlash.step({0.0, 0.0, toxic}, bl_guard) != rt::ErrorCode::invalid_argument ||
               bl_guard.position != 4.0) {
                return fail("fuzz independent toxic backlash");
            }
        }

        exec::MasterFilterState ms{};
        if(mf.update(clean_z, ms) != rt::ErrorCode::ok || !std::isfinite(ms.position) ||
           !std::isfinite(ms.velocity) || !std::isfinite(ms.acceleration)) {
            return fail("fuzz mf clean frame failed");
        }
        otg::State1D shaped{};
        if(shaper.step({ms.position, ms.velocity, ms.acceleration}, shaped) != rt::ErrorCode::ok ||
           !otg::is_finite(shaped)) {
            return fail("fuzz shaper clean frame failed");
        }
        const auto pitched = pitch.compensate_state(shaped);
        if(!pitched || !otg::is_finite(pitched.value())) {
            return fail("fuzz pitch clean frame failed");
        }
        const auto inv_back = pitch.invert_state(pitched.value());
        if(!inv_back || !near(inv_back.value().position, shaped.position, 1e-11)) {
            return fail("fuzz pitch round-trip");
        }
        otg::State1D final_cmd{};
        if(backlash.step(pitched.value(), final_cmd) != rt::ErrorCode::ok ||
           !otg::is_finite(final_cmd)) {
            return fail("fuzz backlash clean frame failed");
        }
    }
    return 0;
}

} // namespace

int main()
{
    if(check_4a_master_filter_tracking_and_lead() != 0) return 1;
    if(check_4a_master_filter_jury_and_atomicity() != 0) return 1;
    if(check_4a_master_filter_branch_edges() != 0) return 1;
    if(check_4b_input_shaper_vibration_and_envelope() != 0) return 1;
    if(check_4b_input_shaper_branch_edges() != 0) return 1;
    if(check_4c_pitch_error_table() != 0) return 1;
    if(check_4c_backlash_compensator() != 0) return 1;
    if(check_4c_mech_comp_branch_edges() != 0) return 1;
    if(check_composed_pipeline_and_fuzz() != 0) return 1;
    std::printf("PASS control_physics (Step 4 T6 + T11) tests\n");
    return 0;
}
