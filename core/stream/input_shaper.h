#pragma once

// Math-Max Step 4B (T11a, KB-108): deterministic, allocation-free discrete-time
// positive-weight input shaper (ZV / ZVD / ZVDD / EI, 1- or 2-mode cascade)
// using exact two-tap phasor impulse splitting and branch-and-bound verified
// discrete two-zero EI cascade.
// Normative spec: doc/compliance/control-physics-operators-semantics.md (D06-D09).
//
// RT-SAFE: fixed-capacity sparse impulse taps and ring buffer, zero heap
// allocation, no locks, no exceptions, no OS calls, no floating-point time
// accumulation. All frequencies are normalized to cycles^-1 (freq_hz / rate_hz).

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

#include "otg/profile1d.h"
#include "rt/error.h"

namespace plcopen::core::stream
{

enum class InputShaperType
{
    bypass = 0,
    zv = 1,
    zvd = 2,
    zvdd = 3,
    ei = 4,
};

struct ShaperModeConfig
{
    InputShaperType type = InputShaperType::bypass;
    // Normalized natural frequency f_n = freq_hz / sample_rate_hz (cycles^-1).
    double natural_freq_cycles = 0.0;
    // Viscous damping ratio zeta in [0.0, 0.45].
    double damping_ratio = 0.0;
    // Residual vibration tolerance V_tol in [0.001, 0.25] (used only by EI).
    double residual_tolerance = 0.05;
};

struct InputShaperConfig
{
    static constexpr std::size_t MaxModes = 2;

    std::size_t mode_count = 0;
    ShaperModeConfig mode[MaxModes]{};
};

struct ShaperTap
{
    std::uint16_t delay_cycles = 0;
    double weight = 0.0;
};

// Helper for converting Hz + loop rate (Hz) into normalized cycles^-1.
inline rt::Result<double> freq_cycles_from_hz(double freq_hz, double sample_rate_hz)
{
    if(!std::isfinite(freq_hz) || !std::isfinite(sample_rate_hz) ||
       freq_hz <= 0.0 || sample_rate_hz <= 0.0) {
        return rt::Result<double>::failure(rt::ErrorCode::invalid_argument);
    }
    const double normalized = freq_hz / sample_rate_hz;
    if(!std::isfinite(normalized) || normalized <= 0.0) {
        return rt::Result<double>::failure(rt::ErrorCode::invalid_argument);
    }
    return rt::Result<double>::success(normalized);
}

class InputShaper1D
{
public:
    static constexpr std::size_t MaxDelayCycles = 512;
    static constexpr std::size_t MaxHistory = MaxDelayCycles + 1;
    static constexpr std::size_t MaxTaps = 128;
    static constexpr double MaxDampingRatio = 0.45;
    static constexpr double MinEiTolerance = 1.0e-3;
    static constexpr double MaxEiTolerance = 0.25;

    InputShaper1D()
    {
        taps_[0] = ShaperTap{0, 1.0};
        tap_count_ = 1;
        settling_cycles_ = 0;
        mean_delay_cycles_ = 0.0;
    }

    rt::ErrorCode configure(const InputShaperConfig &config)
    {
        if(config.mode_count > InputShaperConfig::MaxModes) {
            return rt::ErrorCode::invalid_argument;
        }

        double combined[MaxHistory] = {};
        combined[0] = 1.0;
        std::size_t combined_max_delay = 0;

        bool has_ei_band[InputShaperConfig::MaxModes] = {};
        double ei_band_lo[InputShaperConfig::MaxModes] = {};
        double ei_band_hi[InputShaperConfig::MaxModes] = {};

        for(std::size_t m = 0; m < config.mode_count; ++m) {
            const ShaperModeConfig &mc = config.mode[m];
            switch(mc.type) {
            case InputShaperType::bypass:
                continue;
            case InputShaperType::zv:
            case InputShaperType::zvd:
            case InputShaperType::zvdd:
            case InputShaperType::ei:
                break;
            default:
                return rt::ErrorCode::invalid_argument;
            }

            double mode_kernel[MaxHistory] = {};
            std::size_t mode_max_delay = 0;
            double cert_lo = 0.0;
            double cert_hi = 0.0;
            const rt::ErrorCode built =
                build_mode_kernel(mc, mode_kernel, mode_max_delay, cert_lo, cert_hi);
            if(built != rt::ErrorCode::ok) {
                return built;
            }
            if(mc.type == InputShaperType::ei) {
                has_ei_band[m] = true;
                ei_band_lo[m] = cert_lo;
                ei_band_hi[m] = cert_hi;
            }
            if(combined_max_delay + mode_max_delay > MaxDelayCycles) {
                return rt::ErrorCode::out_of_range;
            }

            double next_combined[MaxHistory] = {};
            const std::size_t next_max = combined_max_delay + mode_max_delay;
            for(std::size_t i = 0; i <= combined_max_delay; ++i) {
                if(combined[i] == 0.0) {
                    continue;
                }
                for(std::size_t j = 0; j <= mode_max_delay; ++j) {
                    if(mode_kernel[j] == 0.0) {
                        continue;
                    }
                    next_combined[i + j] += combined[i] * mode_kernel[j];
                }
            }
            for(std::size_t k = 0; k <= next_max; ++k) {
                combined[k] = next_combined[k];
            }
            for(std::size_t k = next_max + 1; k < MaxHistory; ++k) {
                combined[k] = 0.0;
            }
            combined_max_delay = next_max;
        }

        // Normalize and pack sparse non-zero positive taps.
        double weight_sum = 0.0;
        for(std::size_t k = 0; k <= combined_max_delay; ++k) {
            if(!std::isfinite(combined[k]) || combined[k] < -1.0e-15) {
                return rt::ErrorCode::invalid_argument;
            }
            if(combined[k] > 1.0e-15) {
                weight_sum += combined[k];
            }
        }
        if(!std::isfinite(weight_sum) || !(weight_sum > 0.0)) {
            return rt::ErrorCode::invalid_argument;
        }

        ShaperTap staged_taps[MaxTaps]{};
        std::size_t staged_count = 0;
        std::size_t staged_settling = 0;
        double staged_mean_delay = 0.0;
        for(std::size_t k = 0; k <= combined_max_delay; ++k) {
            if(combined[k] <= 1.0e-15) {
                continue;
            }
            if(staged_count >= MaxTaps) {
                return rt::ErrorCode::out_of_range;
            }
            const double normalized_w = combined[k] / weight_sum;
            if(!std::isfinite(normalized_w) || !(normalized_w > 0.0)) {
                return rt::ErrorCode::invalid_argument;
            }
            staged_taps[staged_count] = ShaperTap{static_cast<std::uint16_t>(k), normalized_w};
            ++staged_count;
            staged_settling = k;
            staged_mean_delay += static_cast<double>(k) * normalized_w;
        }
        if(staged_count == 0 || !std::isfinite(staged_mean_delay)) {
            return rt::ErrorCode::invalid_argument;
        }

        // Certify the ACTUAL final published taps (post pruning & re-normalization)
        // on the continuous two-zero interval [ei_band_lo, ei_band_hi] of every
        // active EI mode via exact second-order C^inf branch-and-bound on |H(z)|^2.
        for(std::size_t m = 0; m < config.mode_count; ++m) {
            if(!has_ei_band[m]) {
                continue;
            }
            const ShaperModeConfig &mc = config.mode[m];
            if(!certify_continuum_bound(staged_taps, staged_count, staged_settling,
                                        ei_band_lo[m], ei_band_hi[m],
                                        mc.damping_ratio, mc.residual_tolerance)) {
                return rt::ErrorCode::invalid_argument;
            }
        }

        // Atomic commit.
        config_ = config;
        for(std::size_t i = 0; i < staged_count; ++i) {
            taps_[i] = staged_taps[i];
        }
        tap_count_ = staged_count;
        settling_cycles_ = staged_settling;
        mean_delay_cycles_ = staged_mean_delay;
        reset();
        return rt::ErrorCode::ok;
    }

    const InputShaperConfig &config() const { return config_; }
    std::size_t tap_count() const { return tap_count_; }
    ShaperTap tap(std::size_t index) const
    {
        return index < tap_count_ ? taps_[index] : ShaperTap{};
    }
    // Finite-support kernel length / terminal drain duration: once the input
    // reaches rest at the target, feed `settling_cycles()` rest cycles to
    // converge fully to the target. This is NOT a uniform phase delay.
    std::size_t settling_cycles() const { return settling_cycles_; }
    // Impulse centroid sum_j (delay_j * weight_j): exact steady-state lag for
    // a constant-velocity ramp (e.g. 5.0 cycles for undamped ZV with D = 10).
    double mean_delay_cycles() const { return mean_delay_cycles_; }
    bool primed() const { return primed_; }

    void reset()
    {
        for(std::size_t i = 0; i < MaxHistory; ++i) {
            history_[i] = otg::State1D{};
        }
        write_index_ = 0;
        primed_ = false;
    }

    // Fills the entire delay ring with `state` so the first shaped output
    // starts smoothly from `state` with zero startup step.
    rt::ErrorCode prime(otg::State1D state)
    {
        if(!otg::is_finite(state)) {
            return rt::ErrorCode::invalid_argument;
        }
        for(std::size_t i = 0; i < MaxHistory; ++i) {
            history_[i] = state;
        }
        write_index_ = 0;
        primed_ = true;
        return rt::ErrorCode::ok;
    }

    rt::ErrorCode prime(double position)
    {
        return prime(otg::State1D{position, 0.0, 0.0});
    }

    // Applies the convex positive-weight FIR convolution to a full-order state.
    // Preserves position/velocity/acceleration/jerk envelopes identically and
    // rejects non-finite inputs atomically without advancing the ring buffer.
    rt::ErrorCode step(otg::State1D input, otg::State1D &output)
    {
        if(!otg::is_finite(input)) {
            return rt::ErrorCode::invalid_argument;
        }
        if(!primed_) {
            const rt::ErrorCode pr = prime(input);
            if(pr != rt::ErrorCode::ok) {
                return pr;
            }
            output = input;
            return rt::ErrorCode::ok;
        }

        const otg::State1D saved_slot = history_[write_index_];
        history_[write_index_] = input;

        // Center position accumulation around `input.position` so constant-position
        // steady state preserves exact 0-ULP DC precision even at huge offsets.
        double pos_delta = 0.0;
        double vel_sum = 0.0;
        double acc_sum = 0.0;
        for(std::size_t j = 0; j < tap_count_; ++j) {
            const std::size_t delay = static_cast<std::size_t>(taps_[j].delay_cycles);
            const std::size_t idx = (write_index_ + MaxHistory - delay) % MaxHistory;
            const double w = taps_[j].weight;
            const otg::State1D &h = history_[idx];
            pos_delta += w * (h.position - input.position);
            vel_sum += w * h.velocity;
            acc_sum += w * h.acceleration;
        }

        const otg::State1D candidate{input.position + pos_delta, vel_sum, acc_sum};
        if(!otg::is_finite(candidate)) {
            history_[write_index_] = saved_slot;
            return rt::ErrorCode::invalid_argument;
        }

        write_index_ = (write_index_ + 1) % MaxHistory;
        output = candidate;
        return rt::ErrorCode::ok;
    }

    // Evaluates exact discrete-time residual vibration amplitude V(f, zeta) at
    // tick D = settling_cycles_ for a test damped oscillator (f in cycles^-1).
    rt::Result<double> evaluate_residual_vibration(double freq_cycles,
                                                   double damping_ratio) const
    {
        if(!std::isfinite(freq_cycles) || freq_cycles <= 0.0 ||
           !std::isfinite(damping_ratio) || damping_ratio < 0.0 ||
           damping_ratio >= 1.0) {
            return rt::Result<double>::failure(rt::ErrorCode::invalid_argument);
        }
        const double v = eval_taps_residual(
            taps_, tap_count_, settling_cycles_, freq_cycles, damping_ratio);
        if(!std::isfinite(v)) {
            return rt::Result<double>::failure(rt::ErrorCode::invalid_argument);
        }
        return rt::Result<double>::success(v);
    }

private:
    static constexpr double Pi = 3.14159265358979323846;

    static double eval_taps_residual(const ShaperTap *taps,
                                     std::size_t tap_count,
                                     std::size_t settling_cycles,
                                     double freq_cycles,
                                     double damping_ratio)
    {
        const double omega_n = 2.0 * Pi * freq_cycles;
        const double sigma = damping_ratio * omega_n;
        const double omega_d = omega_n * std::sqrt(1.0 - damping_ratio * damping_ratio);
        if(!std::isfinite(omega_n) || !std::isfinite(omega_d) || !(omega_d > 0.0)) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        const double d_max = static_cast<double>(settling_cycles);
        double sum_c = 0.0;
        double sum_s = 0.0;
        for(std::size_t j = 0; j < tap_count; ++j) {
            const double d_j = static_cast<double>(taps[j].delay_cycles);
            // Fold exp(-sigma * D) inside as exp(-sigma * (D - d_j)) in (0, 1]
            // to prevent exponential overflow at large settling_cycles.
            const double scale = taps[j].weight * std::exp(-sigma * (d_max - d_j));
            const double phase = omega_d * d_j;
            sum_c += scale * std::cos(phase);
            sum_s += scale * std::sin(phase);
        }
        return std::hypot(sum_c, sum_s);
    }

    // Bounded numerical branch-and-bound verification of
    // sup_{f in [f_lo, f_hi]} V(f, z) <= v_tol with an explicit floating-point
    // evaluation enclosure margin, using the second-derivative bound on
    // P(f) = V(f, z)^2 = |Z(f)|^2:
    //   |Z'(f)|  <= L1 = 2*pi * sum_j w_j * r_j
    //   |Z''(f)| <= L2 = (2*pi)^2 * sum_j w_j * r_j^2
    //   |P''(f)| <= M2 = 2 * (L2 * V_ub + L1^2),  V_ub = min(w_ub, max(V_a, V_b) + eps_eval + 0.5*L1*h)
    //   sup_{[a,b]} P(f) <= max(P_ub(a), P_ub(b)) + (1/8) * M2 * (b - a)^2.
    // Makes ZERO unimodality assumption and verifies the exact published taps.
    static bool certify_continuum_bound(const ShaperTap *taps,
                                        std::size_t tap_count,
                                        std::size_t settling_cycles,
                                        double f_lo,
                                        double f_hi,
                                        double damping_ratio,
                                        double v_tol)
    {
        if(!std::isfinite(f_lo) || !std::isfinite(f_hi) || !(f_lo > 0.0) ||
           f_hi < f_lo || !std::isfinite(v_tol) || !(v_tol > 0.0)) {
            return false;
        }
        const double d_max = static_cast<double>(settling_cycles);
        const double z2 = damping_ratio * damping_ratio;
        const double one_m_z2 = 1.0 - z2;
        double w_sum = 0.0;
        double sum_r1 = 0.0;
        double sum_r2 = 0.0;
        for(std::size_t j = 0; j < tap_count; ++j) {
            const double dj = static_cast<double>(taps[j].delay_cycles);
            const double rem = d_max - dj;
            const double r2 = z2 * rem * rem + one_m_z2 * dj * dj;
            w_sum += taps[j].weight;
            sum_r1 += taps[j].weight * std::sqrt(r2);
            sum_r2 += taps[j].weight * r2;
        }
        constexpr double kEps = std::numeric_limits<double>::epsilon();
        const double w_ub = w_sum * (1.0 + 16.0 * static_cast<double>(tap_count + 1) * kEps);
        // Conservative per-evaluation floating-point enclosure margin covering
        // omega_n/sigma/omega_d phase and decay amplification up to d_max,
        // libm trig/exp, weighted summation, and hypot rounding.
        const double two_pi = 2.0 * Pi;
        const double eps_eval =
            (32.0 * static_cast<double>(tap_count + 1) + 64.0 * two_pi * d_max) * kEps * w_ub;
        const double l1 = two_pi * sum_r1 * 1.001;
        const double l2 = two_pi * two_pi * sum_r2 * 1.001;
        const double p_tol_lo = (v_tol * v_tol) * (1.0 - 16.0 * kEps);
        if(!std::isfinite(w_ub) || !std::isfinite(eps_eval) ||
           !std::isfinite(l1) || !std::isfinite(l2) ||
           !std::isfinite(p_tol_lo) || !(p_tol_lo > 0.0)) {
            return false;
        }

        auto interval_certified = [&](double a, double b, double va, double vb) -> bool {
            const double vmax_ub = (va > vb ? va : vb) + eps_eval;
            if(!std::isfinite(vmax_ub) || vmax_ub > v_tol) {
                return false;
            }
            const double span = b - a;
            double v_ub = vmax_ub + 0.5 * l1 * span;
            if(v_ub > w_ub) v_ub = w_ub;
            const double m2 = 2.0 * (l2 * v_ub + l1 * l1) * 1.001;
            const double p_ub = (vmax_ub * vmax_ub + 0.125 * m2 * span * span) * (1.0 + 16.0 * kEps);
            return std::isfinite(p_ub) && p_ub <= p_tol_lo;
        };

        const double va0 = eval_taps_residual(taps, tap_count, settling_cycles, f_lo, damping_ratio);
        const double vb0 = eval_taps_residual(taps, tap_count, settling_cycles, f_hi, damping_ratio);
        if(!std::isfinite(va0) || !std::isfinite(vb0) ||
           (va0 + eps_eval) > v_tol || (vb0 + eps_eval) > v_tol) {
            return false;
        }
        if(f_hi == f_lo) {
            return true;
        }

        struct Span
        {
            double a;
            double b;
            double va;
            double vb;
        };
        constexpr std::size_t kInitBins = 32;
        constexpr std::size_t kStackCap = 128;
        Span stack[kStackCap]{};
        std::size_t sp = 0;

        double prev_f = f_lo;
        double prev_v = va0;
        for(std::size_t i = 1; i <= kInitBins; ++i) {
            const double cur_f =
                (i == kInitBins)
                    ? f_hi
                    : (f_lo + (f_hi - f_lo) * (static_cast<double>(i) / static_cast<double>(kInitBins)));
            const double cur_v =
                (i == kInitBins)
                    ? vb0
                    : eval_taps_residual(taps, tap_count, settling_cycles, cur_f, damping_ratio);
            if(!std::isfinite(cur_v) || (cur_v + eps_eval) > v_tol) {
                return false;
            }
            if(!interval_certified(prev_f, cur_f, prev_v, cur_v)) {
                if(sp >= kStackCap) return false;
                stack[sp++] = Span{prev_f, cur_f, prev_v, cur_v};
            }
            prev_f = cur_f;
            prev_v = cur_v;
        }

        int splits = 0;
        constexpr int kMaxSplits = 2048;
        while(sp > 0) {
            if(splits >= kMaxSplits) {
                return false;
            }
            const Span cur = stack[--sp];
            const double mid = 0.5 * (cur.a + cur.b);
            if(!(mid > cur.a && mid < cur.b)) {
                return false;
            }
            const double vm = eval_taps_residual(taps, tap_count, settling_cycles, mid, damping_ratio);
            if(!std::isfinite(vm) || (vm + eps_eval) > v_tol) {
                return false;
            }
            ++splits;
            if(!interval_certified(cur.a, mid, cur.va, vm)) {
                if(sp >= kStackCap) return false;
                stack[sp++] = Span{cur.a, mid, cur.va, vm};
            }
            if(!interval_certified(mid, cur.b, vm, cur.vb)) {
                if(sp >= kStackCap) return false;
                stack[sp++] = Span{mid, cur.b, vm, cur.vb};
            }
        }
        return true;
    }

    static rt::ErrorCode add_split_impulse(double *dense,
                                           std::size_t &max_idx,
                                           double amplitude,
                                           double delay_cycles,
                                           double sigma,
                                           double omega_d)
    {
        if(!std::isfinite(amplitude) || amplitude < 0.0 ||
           !std::isfinite(delay_cycles) || delay_cycles < 0.0) {
            return rt::ErrorCode::invalid_argument;
        }
        if(delay_cycles > static_cast<double>(MaxDelayCycles) + 1.0e-14) {
            return rt::ErrorCode::out_of_range;
        }
        const double floor_d = std::floor(delay_cycles);
        const std::size_t m = static_cast<std::size_t>(floor_d);
        const double delta = delay_cycles - floor_d;

        if(delta <= 1.0e-14) {
            if(m > MaxDelayCycles) {
                return rt::ErrorCode::out_of_range;
            }
            dense[m] += amplitude;
            if(m > max_idx) max_idx = m;
            return rt::ErrorCode::ok;
        }
        if(1.0 - delta <= 1.0e-14) {
            if(m + 1 > MaxDelayCycles) {
                return rt::ErrorCode::out_of_range;
            }
            dense[m + 1] += amplitude;
            if(m + 1 > max_idx) max_idx = m + 1;
            return rt::ErrorCode::ok;
        }
        if(m + 1 > MaxDelayCycles) {
            return rt::ErrorCode::out_of_range;
        }
        const double sin_wd = std::sin(omega_d);
        if(!std::isfinite(sin_wd) || !(sin_wd > 0.0)) {
            return rt::ErrorCode::invalid_argument;
        }
        const double w_m =
            amplitude * std::exp(sigma * delta) * (std::sin(omega_d * (1.0 - delta)) / sin_wd);
        const double w_m1 =
            amplitude * std::exp(-sigma * (1.0 - delta)) * (std::sin(omega_d * delta) / sin_wd);
        if(!std::isfinite(w_m) || !std::isfinite(w_m1) || w_m < 0.0 || w_m1 < 0.0) {
            return rt::ErrorCode::invalid_argument;
        }
        dense[m] += w_m;
        dense[m + 1] += w_m1;
        if(m + 1 > max_idx) max_idx = m + 1;
        return rt::ErrorCode::ok;
    }

    static rt::ErrorCode convolve_self(const double *a, std::size_t max_a,
                                       const double *b, std::size_t max_b,
                                       double *out, std::size_t &max_out)
    {
        if(max_a + max_b > MaxDelayCycles) {
            return rt::ErrorCode::out_of_range;
        }
        max_out = max_a + max_b;
        for(std::size_t k = 0; k <= max_out; ++k) {
            out[k] = 0.0;
        }
        for(std::size_t i = 0; i <= max_a; ++i) {
            if(a[i] == 0.0) continue;
            for(std::size_t j = 0; j <= max_b; ++j) {
                if(b[j] == 0.0) continue;
                out[i + j] += a[i] * b[j];
            }
        }
        return rt::ErrorCode::ok;
    }

    static rt::ErrorCode normalize_kernel(double *dense, std::size_t max_idx)
    {
        double sum = 0.0;
        for(std::size_t k = 0; k <= max_idx; ++k) {
            if(!std::isfinite(dense[k]) || dense[k] < -1.0e-15) {
                return rt::ErrorCode::invalid_argument;
            }
            if(dense[k] < 0.0) dense[k] = 0.0;
            sum += dense[k];
        }
        if(!std::isfinite(sum) || !(sum > 0.0)) {
            return rt::ErrorCode::invalid_argument;
        }
        for(std::size_t k = 0; k <= max_idx; ++k) {
            dense[k] /= sum;
        }
        return rt::ErrorCode::ok;
    }

    static rt::ErrorCode build_zv_kernel(double freq_cycles,
                                         double damping_ratio,
                                         double *zv,
                                         std::size_t &zv_max)
    {
        const double omega_n = 2.0 * Pi * freq_cycles;
        const double sigma = damping_ratio * omega_n;
        const double omega_d = omega_n * std::sqrt(1.0 - damping_ratio * damping_ratio);
        if(!std::isfinite(omega_n) || !std::isfinite(omega_d) ||
           omega_d <= 1.0e-9 || omega_d >= Pi - 1.0e-6) {
            return rt::ErrorCode::invalid_argument;
        }
        const double half_period = Pi / omega_d;
        if(!std::isfinite(half_period) ||
           half_period > static_cast<double>(MaxDelayCycles) + 1.0) {
            return rt::ErrorCode::out_of_range;
        }
        const double k_decay = std::exp(-sigma * half_period);
        if(!std::isfinite(k_decay) || !(k_decay > 0.0)) {
            return rt::ErrorCode::invalid_argument;
        }
        for(std::size_t k = 0; k < MaxHistory; ++k) {
            zv[k] = 0.0;
        }
        zv_max = 0;
        const double inv_sum = 1.0 / (1.0 + k_decay);
        rt::ErrorCode rc = add_split_impulse(zv, zv_max, inv_sum, 0.0, sigma, omega_d);
        if(rc != rt::ErrorCode::ok) return rc;
        rc = add_split_impulse(zv, zv_max, k_decay * inv_sum, half_period, sigma, omega_d);
        if(rc != rt::ErrorCode::ok) return rc;
        return normalize_kernel(zv, zv_max);
    }

    // Builds exact discrete two-zero cascade ZV(f_n*(1-delta), z) * ZV(f_n*(1+delta), z),
    // packs its exact pruned/normalized taps, and evaluates both its peak estimate and
    // whether the continuum on [f_n*(1-delta), f_n*(1+delta)] is certified <= v_cert.
    static rt::ErrorCode eval_ei_candidate(double freq_cycles,
                                           double damping_ratio,
                                           double delta,
                                           double v_cert,
                                           double *ker,
                                           std::size_t &max_d,
                                           double &peak_v,
                                           bool &certified)
    {
        certified = false;
        double z_lo[MaxHistory] = {};
        double z_hi[MaxHistory] = {};
        std::size_t max_lo = 0;
        std::size_t max_hi = 0;
        const double f_lo = freq_cycles * (1.0 - delta);
        const double f_hi = freq_cycles * (1.0 + delta);
        rt::ErrorCode rc = build_zv_kernel(f_lo, damping_ratio, z_lo, max_lo);
        if(rc != rt::ErrorCode::ok) return rc;
        rc = build_zv_kernel(f_hi, damping_ratio, z_hi, max_hi);
        if(rc != rt::ErrorCode::ok) return rc;
        rc = convolve_self(z_lo, max_lo, z_hi, max_hi, ker, max_d);
        if(rc != rt::ErrorCode::ok) return rc;
        rc = normalize_kernel(ker, max_d);
        if(rc != rt::ErrorCode::ok) return rc;

        // Pack pruned/re-normalized sparse taps matching configure()'s exact tap rule.
        double w_sum = 0.0;
        for(std::size_t k = 0; k <= max_d; ++k) {
            if(ker[k] > 1.0e-15) {
                w_sum += ker[k];
            }
        }
        if(!std::isfinite(w_sum) || !(w_sum > 0.0)) {
            return rt::ErrorCode::invalid_argument;
        }
        ShaperTap sparse[16]{};
        std::size_t sparse_n = 0;
        std::size_t actual_max = 0;
        for(std::size_t k = 0; k <= max_d; ++k) {
            if(ker[k] > 1.0e-15) {
                if(sparse_n >= 16) {
                    return rt::ErrorCode::invalid_argument;
                }
                sparse[sparse_n] = ShaperTap{static_cast<std::uint16_t>(k), ker[k] / w_sum};
                ++sparse_n;
                actual_max = k;
            }
        }
        max_d = actual_max;
        if(delta <= 0.0) {
            peak_v = eval_taps_residual(sparse, sparse_n, actual_max, freq_cycles, damping_ratio);
            if(!std::isfinite(peak_v)) return rt::ErrorCode::invalid_argument;
            certified = peak_v <= v_cert;
            return rt::ErrorCode::ok;
        }

        constexpr int kGrid = 64;
        double best_v = -1.0;
        for(int i = 0; i <= kGrid; ++i) {
            const double f = f_lo + (f_hi - f_lo) * (static_cast<double>(i) / static_cast<double>(kGrid));
            const double v = eval_taps_residual(sparse, sparse_n, actual_max, f, damping_ratio);
            if(!std::isfinite(v)) return rt::ErrorCode::invalid_argument;
            if(v > best_v) {
                best_v = v;
            }
        }
        peak_v = best_v;
        if(best_v > v_cert) {
            certified = false;
            return rt::ErrorCode::ok;
        }
        certified = certify_continuum_bound(
            sparse, sparse_n, actual_max, f_lo, f_hi, damping_ratio, v_cert);
        return rt::ErrorCode::ok;
    }

    static rt::ErrorCode build_ei_kernel(double freq_cycles,
                                         double damping_ratio,
                                         double v_tol,
                                         double *kernel,
                                         std::size_t &max_delay,
                                         double &cert_lo,
                                         double &cert_hi)
    {
        if(!std::isfinite(v_tol) || v_tol < MinEiTolerance || v_tol > MaxEiTolerance) {
            return rt::ErrorCode::invalid_argument;
        }
        const double wd_scale = 2.0 * Pi * std::sqrt(1.0 - damping_ratio * damping_ratio);
        const double f_nyq = (Pi - 1.0e-6) / wd_scale;
        if(!std::isfinite(f_nyq) || !(freq_cycles < f_nyq)) {
            return rt::ErrorCode::invalid_argument;
        }
        const double nyq_delta = (f_nyq / freq_cycles) - 1.0 - 1.0e-6;
        if(!std::isfinite(nyq_delta) || !(nyq_delta > 1.0e-6)) {
            return rt::ErrorCode::invalid_argument;
        }
        const double hi_cap = nyq_delta < 0.75 ? nyq_delta : 0.75;

        // Solve against a tiny 0.1% backoff (0.999 * v_tol) so final published
        // taps pass continuum certification against v_tol cleanly with bounded splits.
        const double v_target = v_tol * (1.0 - 1.0e-3);

        // Baseline delta == 0 (ZVD) must fit within MaxDelayCycles AND satisfy v_target.
        double best_pk = 0.0;
        bool best_cert = false;
        rt::ErrorCode rc0 = eval_ei_candidate(
            freq_cycles, damping_ratio, 0.0, v_target, kernel, max_delay, best_pk, best_cert);
        if(rc0 != rt::ErrorCode::ok) {
            return rc0;
        }
        if(!best_cert || !(best_pk <= v_target)) {
            return rt::ErrorCode::invalid_argument;
        }

        double lo = 0.0;
        double hi = hi_cap;
        double trial[MaxHistory] = {};
        for(int it = 0; it < 44; ++it) {
            const double mid = 0.5 * (lo + hi);
            std::size_t trial_max = 0;
            double trial_pk = 0.0;
            bool trial_cert = false;
            const rt::ErrorCode rc = eval_ei_candidate(
                freq_cycles, damping_ratio, mid, v_target, trial, trial_max, trial_pk, trial_cert);
            if(rc == rt::ErrorCode::ok && trial_cert) {
                lo = mid;
                best_pk = trial_pk;
                max_delay = trial_max;
                for(std::size_t k = 0; k <= trial_max; ++k) {
                    kernel[k] = trial[k];
                }
                for(std::size_t k = trial_max + 1; k < MaxHistory; ++k) {
                    kernel[k] = 0.0;
                }
            } else {
                hi = mid;
            }
        }

        // If convergence stopped strictly below v_target and strictly below the
        // Nyquist cap because increasing delta hits MaxDelayCycles, report
        // out_of_range rather than silently returning a delay-truncated EI.
        if(lo + 1.0e-4 < hi_cap && best_pk < 0.99 * v_target) {
            std::size_t probe_max = 0;
            double probe_pk = 0.0;
            bool probe_cert = false;
            const rt::ErrorCode probe_rc = eval_ei_candidate(
                freq_cycles, damping_ratio, lo + 1.0e-4, v_target,
                trial, probe_max, probe_pk, probe_cert);
            if(probe_rc == rt::ErrorCode::out_of_range) {
                return rt::ErrorCode::out_of_range;
            }
        }
        cert_lo = freq_cycles * (1.0 - lo);
        cert_hi = freq_cycles * (1.0 + lo);
        return rt::ErrorCode::ok;
    }

    static rt::ErrorCode build_mode_kernel(const ShaperModeConfig &mc,
                                           double *kernel,
                                           std::size_t &max_delay,
                                           double &cert_lo,
                                           double &cert_hi)
    {
        cert_lo = 0.0;
        cert_hi = 0.0;
        if(!std::isfinite(mc.natural_freq_cycles) || mc.natural_freq_cycles <= 0.0 ||
           !std::isfinite(mc.damping_ratio) || mc.damping_ratio < 0.0 ||
           mc.damping_ratio > MaxDampingRatio) {
            return rt::ErrorCode::invalid_argument;
        }
        if(mc.type == InputShaperType::ei) {
            return build_ei_kernel(
                mc.natural_freq_cycles, mc.damping_ratio, mc.residual_tolerance,
                kernel, max_delay, cert_lo, cert_hi);
        }

        // Build exact discrete ZV kernel first: H_ZV(z0) = 0 to machine precision.
        double zv[MaxHistory] = {};
        std::size_t zv_max = 0;
        rt::ErrorCode rc = build_zv_kernel(mc.natural_freq_cycles, mc.damping_ratio, zv, zv_max);
        if(rc != rt::ErrorCode::ok) return rc;

        if(mc.type == InputShaperType::zv) {
            for(std::size_t k = 0; k <= zv_max; ++k) kernel[k] = zv[k];
            max_delay = zv_max;
            return rt::ErrorCode::ok;
        }

        // Discrete ZVD = ZV * ZV (exact double root at discrete mode pole z0).
        double zvd[MaxHistory] = {};
        std::size_t zvd_max = 0;
        rc = convolve_self(zv, zv_max, zv, zv_max, zvd, zvd_max);
        if(rc != rt::ErrorCode::ok) return rc;
        rc = normalize_kernel(zvd, zvd_max);
        if(rc != rt::ErrorCode::ok) return rc;

        if(mc.type == InputShaperType::zvd) {
            for(std::size_t k = 0; k <= zvd_max; ++k) kernel[k] = zvd[k];
            max_delay = zvd_max;
            return rt::ErrorCode::ok;
        }

        // Discrete ZVDD = ZVD * ZV (exact triple root at discrete mode pole z0).
        rc = convolve_self(zvd, zvd_max, zv, zv_max, kernel, max_delay);
        if(rc != rt::ErrorCode::ok) return rc;
        return normalize_kernel(kernel, max_delay);
    }

    InputShaperConfig config_{};
    ShaperTap taps_[MaxTaps]{};
    std::size_t tap_count_ = 1;
    std::size_t settling_cycles_ = 0;
    double mean_delay_cycles_ = 0.0;
    otg::State1D history_[MaxHistory]{};
    std::size_t write_index_ = 0;
    bool primed_ = false;
};

} // namespace plcopen::core::stream
