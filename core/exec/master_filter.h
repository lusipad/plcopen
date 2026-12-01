#pragma once

// Math-Max Step 4A (T6, KB-108): deterministic, allocation-free discrete-time
// alpha-beta-gamma steady-state PLL master tracking filter with decoupled
// exact-turn/phase modulo encoder unwrapping and phase-lead extrapolation.
// Normative spec: doc/compliance/control-physics-operators-semantics.md (D01-D05).
//
// RT-SAFE: no heap allocation, no locks, no exceptions, no OS calls, no
// wall-clock access, no floating-point time accumulation. All rates are in the
// normalized cycle domain (1 tick = 1 cycle).

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>

#include "rt/error.h"

namespace plcopen::core::exec
{

enum class MasterFilterMode
{
    raw = 0,
    alpha_beta = 1,
    alpha_beta_gamma = 2,
};

enum class ExtrapolationOrder
{
    none = 0,
    linear = 1,
    quadratic = 2,
};

struct MasterFilterConfig
{
    MasterFilterMode mode = MasterFilterMode::alpha_beta_gamma;
    ExtrapolationOrder extrapolation_order = ExtrapolationOrder::quadratic;

    // Critically-damped pole radius lambda in (0, 0.9999] when
    // use_explicit_gains == false. Larger lambda gives stronger noise
    // attenuation; smaller lambda gives faster transient tracking.
    double pole_radius = 0.7;

    // Optional explicit (alpha, beta, gamma) gains validated against a strict
    // interior subset of the exact discrete Jury stability domain.
    bool use_explicit_gains = false;
    double alpha = 0.0;
    double beta = 0.0;
    double gamma = 0.0;

    // Deterministic phase-lead extrapolation horizon in cycles: [0.0, 16.0].
    double lead_cycles = 0.0;

    // Optional modulo period M >= 2*DBL_MIN for rotary/multi-turn encoder
    // unwrapping (0.0 disables wrapping). Unwrapping tracks exact integer turns
    // and exact IEEE-754 signed remainder phase in [-M/2, +M/2) independently
    // of accumulated floating-point position rounding, using Sterbenz-exact
    // half-turn comparisons so consecutive raw displacements with |dz| < M/2
    // never slip a turn across the entire allowed turn range.
    double modulo_period = 0.0;
};

struct MasterFilterState
{
    double position = 0.0;
    double velocity = 0.0;
    double acceleration = 0.0;
    double innovation = 0.0;
    bool primed = false;
};

class MasterTrackingFilter
{
public:
    static constexpr double MaxPoleRadius = 0.9999;
    static constexpr double MaxLeadCycles = 16.0;
    static constexpr double MaxModuloTurns = 1.0e12;
    static constexpr std::int64_t MaxModuloTurnsInt = 1000000000000LL;
    static constexpr double MinModuloPeriod = 2.0 * std::numeric_limits<double>::min();

    rt::ErrorCode configure(const MasterFilterConfig &config)
    {
        switch(config.mode) {
        case MasterFilterMode::raw:
        case MasterFilterMode::alpha_beta:
        case MasterFilterMode::alpha_beta_gamma:
            break;
        default:
            return rt::ErrorCode::invalid_argument;
        }
        switch(config.extrapolation_order) {
        case ExtrapolationOrder::none:
        case ExtrapolationOrder::linear:
        case ExtrapolationOrder::quadratic:
            break;
        default:
            return rt::ErrorCode::invalid_argument;
        }
        if(!std::isfinite(config.lead_cycles) || config.lead_cycles < 0.0 ||
           config.lead_cycles > MaxLeadCycles ||
           !std::isfinite(config.modulo_period) || config.modulo_period < 0.0 ||
           (config.modulo_period > 0.0 && config.modulo_period < MinModuloPeriod)) {
            return rt::ErrorCode::invalid_argument;
        }

        double a = 0.0;
        double b = 0.0;
        double g = 0.0;

        if(config.mode != MasterFilterMode::raw) {
            if(!config.use_explicit_gains) {
                if(!std::isfinite(config.pole_radius) ||
                   config.pole_radius <= 0.0 ||
                   config.pole_radius > MaxPoleRadius) {
                    return rt::ErrorCode::invalid_argument;
                }
                const double lam = config.pole_radius;
                const double om = 1.0 - lam;
                if(config.mode == MasterFilterMode::alpha_beta) {
                    a = 1.0 - lam * lam;
                    b = om * om;
                    g = 0.0;
                } else {
                    a = 1.0 - lam * lam * lam;
                    b = 1.5 * om * om * (1.0 + lam);
                    g = om * om * om;
                }
            } else {
                if(!std::isfinite(config.alpha) || !std::isfinite(config.beta) ||
                   !std::isfinite(config.gamma)) {
                    return rt::ErrorCode::invalid_argument;
                }
                a = config.alpha;
                b = config.beta;
                g = config.gamma;
                // Strict interior subset of the exact discrete Jury stability
                // conditions with explicit numerical safety margins:
                // 2nd-order (gamma == 0): 0 < a < 2, b > 0, 2a + b < 4.
                // 3rd-order (gamma > 0):  0 < a < 2, b > 0, g > 0, 2a + b < 4,
                //                         and a * b > 0.5 * (2 - a) * g.
                constexpr double kGainMargin = 1.0e-12;
                constexpr double kGammaFloor = 1.0e-15;
                constexpr double kRelMargin = 1.0e-9;
                if(!(a > kGainMargin && a < 2.0 - kGainMargin) ||
                   !(b > kGainMargin) ||
                   !(4.0 - 2.0 * a - b > kGainMargin)) {
                    return rt::ErrorCode::invalid_argument;
                }
                if(config.mode == MasterFilterMode::alpha_beta) {
                    if(g != 0.0) {
                        return rt::ErrorCode::invalid_argument;
                    }
                } else {
                    if(!(g > kGammaFloor)) {
                        return rt::ErrorCode::invalid_argument;
                    }
                    const double lhs = a * b;
                    const double rhs = 0.5 * (2.0 - a) * g;
                    if(!std::isfinite(lhs) || !std::isfinite(rhs) ||
                       !(lhs > rhs * (1.0 + kRelMargin)) ||
                       !(lhs - rhs > kGammaFloor)) {
                        return rt::ErrorCode::invalid_argument;
                    }
                }
            }
        }

        // Atomic commit after all validation succeeds.
        config_ = config;
        alpha_ = a;
        beta_ = b;
        gamma_ = g;
        configured_ = true;
        reset();
        return rt::ErrorCode::ok;
    }

    bool configured() const { return configured_; }
    const MasterFilterConfig &config() const { return config_; }
    double alpha() const { return alpha_; }
    double beta() const { return beta_; }
    double gamma() const { return gamma_; }
    const MasterFilterState &state() const { return output_; }
    const MasterFilterState &filtered_state() const { return internal_; }

    void reset()
    {
        internal_ = MasterFilterState{};
        output_ = MasterFilterState{};
        unwrapped_raw_ = 0.0;
        modulo_turns_ = 0;
        modulo_phase_ = 0.0;
        modulo_anchored_ = false;
        sample_count_ = 0;
    }

    rt::ErrorCode prime(double position, double velocity = 0.0, double acceleration = 0.0)
    {
        if(!configured_) {
            return rt::ErrorCode::precondition_failed;
        }
        if(!std::isfinite(position) || !std::isfinite(velocity) ||
           !std::isfinite(acceleration)) {
            return rt::ErrorCode::invalid_argument;
        }
        const double acc_clamped =
            config_.mode == MasterFilterMode::alpha_beta ? 0.0 : acceleration;
        MasterFilterState next_internal{};
        next_internal.position = position;
        next_internal.velocity = velocity;
        next_internal.acceleration = acc_clamped;
        next_internal.innovation = 0.0;
        next_internal.primed = true;

        MasterFilterState next_output{};
        const rt::ErrorCode ext = compute_extrapolated(next_internal, next_output);
        if(ext != rt::ErrorCode::ok) {
            return ext;
        }
        internal_ = next_internal;
        output_ = next_output;
        unwrapped_raw_ = position;
        modulo_turns_ = 0;
        modulo_phase_ = 0.0;
        modulo_anchored_ = false;
        sample_count_ = 2;
        return rt::ErrorCode::ok;
    }

    // Re-anchors the position origin (e.g. after homing or MC_SetPosition)
    // while preserving velocity and acceleration without introducing a spike.
    rt::ErrorCode reanchor(double new_position)
    {
        if(!configured_) {
            return rt::ErrorCode::precondition_failed;
        }
        if(!std::isfinite(new_position)) {
            return rt::ErrorCode::invalid_argument;
        }
        if(!internal_.primed) {
            return prime(new_position, 0.0, 0.0);
        }
        MasterFilterState next_internal = internal_;
        next_internal.position = new_position;
        next_internal.innovation = 0.0;
        MasterFilterState next_output{};
        const rt::ErrorCode ext = compute_extrapolated(next_internal, next_output);
        if(ext != rt::ErrorCode::ok) {
            return ext;
        }
        internal_ = next_internal;
        output_ = next_output;
        unwrapped_raw_ = new_position;
        modulo_turns_ = 0;
        modulo_phase_ = 0.0;
        modulo_anchored_ = false;
        return rt::ErrorCode::ok;
    }

    // Advances the filter by one cycle with raw master measurement `measured_position`.
    // Rejects non-finite inputs or numeric overflows atomically without
    // mutating internal state or `out`.
    rt::ErrorCode update(double measured_position, MasterFilterState &out)
    {
        if(!configured_) {
            return rt::ErrorCode::precondition_failed;
        }
        if(!std::isfinite(measured_position)) {
            return rt::ErrorCode::invalid_argument;
        }

        if(!internal_.primed) {
            std::int64_t init_turns = 0;
            double init_phase = 0.0;
            bool init_anchored = false;
            if(config_.modulo_period > 0.0) {
                const rt::ErrorCode split_rc = split_to_turns_phase(
                    measured_position, config_.modulo_period, init_turns, init_phase);
                if(split_rc != rt::ErrorCode::ok) {
                    return split_rc;
                }
                init_anchored = true;
            }
            MasterFilterState first_internal{};
            first_internal.position = measured_position;
            first_internal.velocity = 0.0;
            first_internal.acceleration = 0.0;
            first_internal.innovation = 0.0;
            first_internal.primed = true;
            MasterFilterState first_output{};
            const rt::ErrorCode ext = compute_extrapolated(first_internal, first_output);
            if(ext != rt::ErrorCode::ok) {
                return ext;
            }
            internal_ = first_internal;
            output_ = first_output;
            unwrapped_raw_ = measured_position;
            modulo_turns_ = init_turns;
            modulo_phase_ = init_phase;
            modulo_anchored_ = init_anchored;
            sample_count_ = 1;
            out = output_;
            return rt::ErrorCode::ok;
        }

        double next_unwrapped = measured_position;
        double raw_step = 0.0;
        std::int64_t next_turns = modulo_turns_;
        double next_phase = modulo_phase_;
        bool next_anchored = modulo_anchored_;
        const rt::ErrorCode unwrap_rc = unwrap_measurement(
            measured_position, next_unwrapped, raw_step, next_turns, next_phase, next_anchored);
        if(unwrap_rc != rt::ErrorCode::ok) {
            return unwrap_rc;
        }

        MasterFilterState next_internal{};
        next_internal.primed = true;

        if(config_.mode == MasterFilterMode::raw) {
            // Non-modulo raw mode passes measured_position through directly
            // without accumulating (p_prev + (z - p_prev)) cancellation error.
            const double p_new =
                config_.modulo_period > 0.0 ? next_unwrapped : measured_position;
            const double v_new = raw_step;
            const double a_new = sample_count_ >= 2 ? (v_new - internal_.velocity) : 0.0;
            if(!std::isfinite(p_new) || !std::isfinite(v_new) || !std::isfinite(a_new)) {
                return rt::ErrorCode::invalid_argument;
            }
            next_internal.position = p_new;
            next_internal.velocity = v_new;
            next_internal.acceleration = a_new;
            next_internal.innovation = 0.0;
        } else {
            const double p_pred = internal_.position + internal_.velocity +
                                  0.5 * internal_.acceleration;
            const double v_pred = internal_.velocity + internal_.acceleration;
            const double a_pred = internal_.acceleration;
            if(!std::isfinite(p_pred) || !std::isfinite(v_pred) || !std::isfinite(a_pred)) {
                return rt::ErrorCode::invalid_argument;
            }
            const double residual = next_unwrapped - p_pred;
            if(!std::isfinite(residual)) {
                return rt::ErrorCode::invalid_argument;
            }
            const double p_new = p_pred + alpha_ * residual;
            const double v_new = v_pred + beta_ * residual;
            const double a_new =
                config_.mode == MasterFilterMode::alpha_beta ? 0.0 : (a_pred + gamma_ * residual);
            if(!std::isfinite(p_new) || !std::isfinite(v_new) || !std::isfinite(a_new)) {
                return rt::ErrorCode::invalid_argument;
            }
            next_internal.position = p_new;
            next_internal.velocity = v_new;
            next_internal.acceleration = a_new;
            next_internal.innovation = residual;
        }

        MasterFilterState next_output{};
        const rt::ErrorCode ext = compute_extrapolated(next_internal, next_output);
        if(ext != rt::ErrorCode::ok) {
            return ext;
        }

        internal_ = next_internal;
        output_ = next_output;
        unwrapped_raw_ = next_unwrapped;
        modulo_turns_ = next_turns;
        modulo_phase_ = next_phase;
        modulo_anchored_ = next_anchored;
        if(sample_count_ < 2) {
            ++sample_count_;
        }
        out = output_;
        return rt::ErrorCode::ok;
    }

private:
    // Exact binary64 tests for u + v >= half and u + v > half when
    // 0 <= u, v <= half and period >= 2*DBL_MIN (so half = 0.5*period is exact):
    // either max(u,v) < 0.5*half (forcing u + v < half strictly), or
    // max(u,v) >= 0.5*half in which case (half - max(u,v)) is exact with zero
    // rounding error (by Sterbenz's lemma for normal half >= 2*DBL_MIN and by
    // exact integer multiples of DBL_TRUE_MIN for DBL_MIN <= half < 2*DBL_MIN).
    static bool sum_ge_half(double u, double v, double half)
    {
        const double hi = u >= v ? u : v;
        const double lo = u >= v ? v : u;
        return hi >= 0.5 * half && lo >= (half - hi);
    }

    static bool sum_gt_half(double u, double v, double half)
    {
        const double hi = u >= v ? u : v;
        const double lo = u >= v ? v : u;
        return hi >= 0.5 * half && lo > (half - hi);
    }

    static rt::ErrorCode split_to_turns_phase(double value,
                                              double period,
                                              std::int64_t &turns_out,
                                              double &phase_out)
    {
        const double turns_mag = std::fabs(value) / period;
        if(!std::isfinite(turns_mag) || turns_mag > MaxModuloTurns) {
            return rt::ErrorCode::out_of_range;
        }
        const double half = 0.5 * period;
        double rem = std::remainder(value, period);
        if(!std::isfinite(rem)) {
            return rt::ErrorCode::invalid_argument;
        }
        // Compute integer turn count without forming value - rem (which could
        // overflow near DBL_MAX when rem < 0). Since |value|/period <= 1e12,
        // value/period - rem/period is within 1e-3 of the exact integer turn.
        double q = std::round((value / period) - (rem / period));
        if(!std::isfinite(q)) {
            return rt::ErrorCode::out_of_range;
        }
        if(rem >= half) {
            rem = -half;
            q += 1.0;
        }
        if(rem == 0.0) {
            rem = 0.0;
        }
        if(std::fabs(q) > MaxModuloTurns) {
            return rt::ErrorCode::out_of_range;
        }
        turns_out = static_cast<std::int64_t>(q);
        phase_out = rem;
        return rt::ErrorCode::ok;
    }

    rt::ErrorCode unwrap_measurement(double measured,
                                     double &unwrapped_next,
                                     double &raw_step,
                                     std::int64_t &next_turns,
                                     double &next_phase,
                                     bool &next_anchored) const
    {
        if(config_.modulo_period > 0.0) {
            const double period = config_.modulo_period;
            std::int64_t cur_turns = modulo_turns_;
            double cur_phase = modulo_phase_;
            if(!modulo_anchored_) {
                const rt::ErrorCode split_rc =
                    split_to_turns_phase(unwrapped_raw_, period, cur_turns, cur_phase);
                if(split_rc != rt::ErrorCode::ok) {
                    return split_rc;
                }
            }
            if(cur_turns > MaxModuloTurnsInt || cur_turns < -MaxModuloTurnsInt) {
                return rt::ErrorCode::out_of_range;
            }
            const double half = 0.5 * period;
            // IEEE-754 std::remainder is mathematically exact (zero rounding)
            // for every finite measured and period > 0, preserving tiny
            // negative remainders near 0 without period-addition rounding.
            double z_rem = std::remainder(measured, period);
            if(!std::isfinite(z_rem)) {
                return rt::ErrorCode::invalid_argument;
            }
            if(z_rem >= half) {
                z_rem = -half;
            }
            if(z_rem == 0.0) {
                z_rem = 0.0;
            }
            // Exact half-turn wrap test in real arithmetic over [-half, +half):
            //   z_rem - cur_phase >= +half  <=>  z_rem >= 0 && cur_phase < 0 && z_rem + (-cur_phase) >= half
            //   z_rem - cur_phase <  -half  <=>  cur_phase > 0 && z_rem < 0 && cur_phase + (-z_rem) > half
            double diff = 0.0;
            std::int64_t cand_turns = cur_turns;
            if(z_rem >= 0.0 && cur_phase < 0.0 && sum_ge_half(z_rem, -cur_phase, half)) {
                diff = -((half - z_rem) + (half + cur_phase));
                --cand_turns;
            } else if(cur_phase > 0.0 && z_rem < 0.0 && sum_gt_half(cur_phase, -z_rem, half)) {
                diff = (half - cur_phase) + (half + z_rem);
                ++cand_turns;
            } else {
                diff = z_rem - cur_phase;
            }
            if(cand_turns > MaxModuloTurnsInt || cand_turns < -MaxModuloTurnsInt) {
                return rt::ErrorCode::out_of_range;
            }
            const double cand_pos = static_cast<double>(cand_turns) * period + z_rem;
            if(!std::isfinite(diff) || !std::isfinite(cand_pos)) {
                return rt::ErrorCode::invalid_argument;
            }
            const double mag_turns = std::fabs(cand_pos) / period;
            if(!std::isfinite(mag_turns) || mag_turns > MaxModuloTurns) {
                return rt::ErrorCode::out_of_range;
            }
            unwrapped_next = cand_pos;
            raw_step = diff;
            next_turns = cand_turns;
            next_phase = z_rem;
            next_anchored = true;
            return rt::ErrorCode::ok;
        }

        const double diff = measured - unwrapped_raw_;
        if(!std::isfinite(diff)) {
            return rt::ErrorCode::invalid_argument;
        }
        unwrapped_next = measured;
        raw_step = diff;
        next_turns = 0;
        next_phase = 0.0;
        next_anchored = false;
        return rt::ErrorCode::ok;
    }

    rt::ErrorCode compute_extrapolated(const MasterFilterState &src,
                                       MasterFilterState &dst) const
    {
        dst = src;
        const double lead = config_.lead_cycles;
        if(lead == 0.0 || config_.extrapolation_order == ExtrapolationOrder::none) {
            return rt::ErrorCode::ok;
        }
        if(config_.extrapolation_order == ExtrapolationOrder::linear) {
            dst.position = src.position + src.velocity * lead;
        } else {
            dst.position = src.position + src.velocity * lead +
                           0.5 * src.acceleration * lead * lead;
            dst.velocity = src.velocity + src.acceleration * lead;
        }
        if(!std::isfinite(dst.position) || !std::isfinite(dst.velocity) ||
           !std::isfinite(dst.acceleration)) {
            return rt::ErrorCode::invalid_argument;
        }
        return rt::ErrorCode::ok;
    }

    MasterFilterConfig config_{};
    double alpha_ = 0.0;
    double beta_ = 0.0;
    double gamma_ = 0.0;
    double unwrapped_raw_ = 0.0;
    std::int64_t modulo_turns_ = 0;
    double modulo_phase_ = 0.0;
    bool modulo_anchored_ = false;
    MasterFilterState internal_{};
    MasterFilterState output_{};
    std::uint8_t sample_count_ = 0;
    bool configured_ = false;
};

} // namespace plcopen::core::exec
