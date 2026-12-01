#pragma once

// Math-Max Step 4C (T11b, KB-108): deterministic, allocation-free smooth
// mechanical nonlinearity compensation operators:
//   1. PitchErrorTable: C1 shape-preserving PCHIP (locally pair-normalized)
//      or C2 natural cubic spline (geometric-mean scaled row-normalized Thomas)
//      screw-pitch error compensation with strict invertibility guard
//      (|e'(x)| <= 0.5), full-order chain-rule feedforward, and bidirectional
//      relative-precision safeguarded Newton inverse mapping.
//   2. BacklashCompensator1D: overflow-free position-extremum hysteresis
//      deadband + closed-form C2 quintic Hermite reversal smoothing (including
//      re-entrant mid-ramp reversals).
// Normative spec: doc/compliance/control-physics-operators-semantics.md (D10-D14).
//
// RT-SAFE: fixed storage, zero heap allocation, no locks, no exceptions, no OS
// calls, no floating-point time accumulation.

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

#include "otg/profile1d.h"
#include "rt/error.h"

namespace plcopen::core::exec
{

struct PitchErrorPoint
{
    double nominal = 0.0;
    double error = 0.0;
};

enum class PitchInterpolationMode
{
    pchip = 0,
    cubic_spline = 1,
};

struct PitchErrorSample
{
    double error = 0.0;
    double first_derivative = 0.0;
    double second_derivative = 0.0;
};

class PitchErrorTable
{
public:
    static constexpr std::size_t MaxPoints = 128;
    static constexpr double MaxSlopeAbs = 0.5;

    rt::ErrorCode build(const PitchErrorPoint *points,
                        std::size_t count,
                        PitchInterpolationMode mode = PitchInterpolationMode::pchip)
    {
        if(points == nullptr || count < 2 || count > MaxPoints) {
            return rt::ErrorCode::invalid_argument;
        }
        switch(mode) {
        case PitchInterpolationMode::pchip:
        case PitchInterpolationMode::cubic_spline:
            break;
        default:
            return rt::ErrorCode::invalid_argument;
        }

        double h[MaxPoints] = {};
        double motor_knots[MaxPoints] = {};
        ScaledTerm delta_s[MaxPoints] = {};
        int max_delta_exp = -1000000;
        bool has_nonzero_delta = false;
        for(std::size_t i = 0; i < count; ++i) {
            if(!std::isfinite(points[i].nominal) || !std::isfinite(points[i].error)) {
                return rt::ErrorCode::invalid_argument;
            }
            motor_knots[i] = points[i].nominal + points[i].error;
            if(!std::isfinite(motor_knots[i])) {
                return rt::ErrorCode::invalid_argument;
            }
            if(i > 0) {
                const double span = points[i].nominal - points[i - 1].nominal;
                if(!std::isfinite(span) || !(span > 0.0)) {
                    return rt::ErrorCode::invalid_argument;
                }
                const double diff_y = points[i].error - points[i - 1].error;
                if(!std::isfinite(diff_y)) {
                    return rt::ErrorCode::invalid_argument;
                }
                const ScaledTerm secant = exact_div_scaled(diff_y, span);
                if(!abs_le_half(secant)) {
                    return rt::ErrorCode::invalid_argument;
                }
                const double m_span = motor_knots[i] - motor_knots[i - 1];
                if(!std::isfinite(m_span) || !(m_span > 0.0)) {
                    return rt::ErrorCode::invalid_argument;
                }
                h[i - 1] = span;
                delta_s[i - 1] = secant;
                if(secant.nonzero) {
                    if(!has_nonzero_delta || secant.exp > max_delta_exp) {
                        max_delta_exp = secant.exp;
                    }
                    has_nonzero_delta = true;
                }
            }
        }

        // Exponent-separated 53-bit Hermite representation on interval i:
        //   slope units: d1_0_s = d_i, d1_1_s = d_{i+1},
        //                sc0_s = d_i - delta_i, sc1_s = d_{i+1} - delta_i
        //   curvature:   d2_0_s = e''(x_i+), d2_1_s = e''(x_{i+1}-)
        // Storing all three orders as ScaledTerm (53-bit binary64 mantissa +
        // 32-bit exponent) avoids premature intermediate exponent underflow /
        // overflow and sc0/sc1 curvature cancellation, deferring double
        // materialization to output. Intermediate arithmetic remains standard
        // 53-bit mantissa floating-point (not arbitrary-precision correctly-
        // rounded arithmetic), so outputs retain O(eps) intermediate rounding
        // (up to 1 subnormal ULP at exact half-DBL_TRUE_MIN tie boundaries).
        ScaledTerm sc0_s[MaxPoints] = {};
        ScaledTerm sc1_s[MaxPoints] = {};
        ScaledTerm d1_0_s[MaxPoints] = {};
        ScaledTerm d1_1_s[MaxPoints] = {};
        ScaledTerm d2_0_s[MaxPoints] = {};
        ScaledTerm d2_1_s[MaxPoints] = {};

        if(mode == PitchInterpolationMode::pchip) {
            ScaledTerm d_s[MaxPoints] = {};
            if(count == 2) {
                d_s[0] = delta_s[0];
                d_s[1] = delta_s[0];
            } else {
                for(std::size_t i = 1; i + 1 < count; ++i) {
                    const bool same_sign =
                        delta_s[i - 1].nonzero && delta_s[i].nonzero &&
                        ((delta_s[i - 1].mant > 0.0 && delta_s[i].mant > 0.0) ||
                         (delta_s[i - 1].mant < 0.0 && delta_s[i].mant < 0.0));
                    if(!same_sign) {
                        d_s[i] = ScaledTerm{0.0, 0, false};
                    } else {
                        const double h_pair = h[i - 1] > h[i] ? h[i - 1] : h[i];
                        const double hl = h[i - 1] / h_pair;
                        const double hr = h[i] / h_pair;
                        const double w1 = 2.0 * hr + hl;
                        const double w2 = hr + 2.0 * hl;
                        const double w_sum = w1 + w2;
                        const double aw = w1 / w_sum;
                        const double bw = w2 / w_sum;
                        if(!abs_gt_scaled(delta_s[i - 1], delta_s[i])) {
                            const int diff = delta_s[i].exp - delta_s[i - 1].exp;
                            const double r =
                                diff > 60 ? 0.0
                                          : std::ldexp(delta_s[i - 1].mant / delta_s[i].mant, -diff);
                            d_s[i] = scale_div_double(delta_s[i - 1], aw + bw * r);
                        } else {
                            const int diff = delta_s[i - 1].exp - delta_s[i].exp;
                            const double r =
                                diff > 60 ? 0.0
                                          : std::ldexp(delta_s[i].mant / delta_s[i - 1].mant, -diff);
                            d_s[i] = scale_div_double(delta_s[i], aw * r + bw);
                        }
                    }
                }
                d_s[0] = pchip_endpoint_slope_scaled(h[0], h[1], delta_s[0], delta_s[1]);
                d_s[count - 1] = pchip_endpoint_slope_scaled(
                    h[count - 2], h[count - 3], delta_s[count - 2], delta_s[count - 3]);
            }
            for(std::size_t i = 0; i + 1 < count; ++i) {
                d1_0_s[i] = d_s[i];
                d1_1_s[i] = d_s[i + 1];
                sc0_s[i] = scale_sub(d_s[i], delta_s[i]);
                sc1_s[i] = scale_sub(d_s[i + 1], delta_s[i]);
                d2_0_s[i] = scale_div_double(
                    scale_mul_double(
                        scale_add(scale_mul_double(sc0_s[i], -2.0),
                                  scale_mul_double(sc1_s[i], -1.0)),
                        2.0),
                    h[i]);
                d2_1_s[i] = scale_div_double(
                    scale_mul_double(
                        scale_add(sc0_s[i], scale_mul_double(sc1_s[i], 2.0)),
                        2.0),
                    h[i]);
                if(!std::isfinite(materialize_scaled(d2_0_s[i])) ||
                   !std::isfinite(materialize_scaled(d2_1_s[i]))) {
                    return rt::ErrorCode::invalid_argument;
                }
            }
        } else {
            // Natural cubic spline solved directly in local dimensionless nodal
            // curvature z[i] = (h[i-1] + h[i]) * m2[i] (z[0] = z[n-1] = 0):
            //   alpha[i] * z[i-1] + 2 * z[i] + beta[i] * z[i+1] = 6 * (delta[i] - delta[i-1])
            // with an optional power-of-two shift when all secants are tiny
            // (< 2^-500) so even subnormal-secant tables retain 53-bit precision.
            // Nodal curvatures m2[i] = z[i] / (h[i-1] + h[i]) are stored directly
            // in d2_0/d2_1 so interior knots keep 0-ULP C2 continuity without
            // sc0/sc1 subtraction cancellation.
            const int e_shift = (has_nonzero_delta && max_delta_exp < -500) ? (-max_delta_exp) : 0;
            double z_shifted[MaxPoints] = {};
            if(count > 2) {
                double diag[MaxPoints] = {};
                double rhs[MaxPoints] = {};
                for(std::size_t i = 1; i + 1 < count; ++i) {
                    diag[i] = 2.0;
                    const ScaledTerm diff_s = scale_sub(delta_s[i], delta_s[i - 1]);
                    if(diff_s.nonzero) {
                        const int shifted_exp = diff_s.exp + e_shift;
                        if(shifted_exp < -1021 || shifted_exp > 1020) {
                            return rt::ErrorCode::invalid_argument;
                        }
                        rhs[i] = 6.0 * std::ldexp(diff_s.mant, shifted_exp);
                    } else {
                        rhs[i] = 0.0;
                    }
                    if(!std::isfinite(rhs[i])) {
                        return rt::ErrorCode::invalid_argument;
                    }
                }
                for(std::size_t i = 2; i + 1 < count; ++i) {
                    const double alpha_i = safe_ratio_sum(h[i - 1], h[i - 2]);
                    const double beta_prev = safe_ratio_sum(h[i - 1], h[i]);
                    const double diag_sub = (alpha_i * beta_prev) / diag[i - 1];
                    const ScaledTerm rhs_term =
                        ratio_mul_div_scaled(h[i - 1], h[i - 2], rhs[i - 1], diag[i - 1]);
                    double rhs_sub = 0.0;
                    if(!materialize_against(rhs_term, rhs[i], rhs_sub)) {
                        return rt::ErrorCode::invalid_argument;
                    }
                    diag[i] -= diag_sub;
                    rhs[i] -= rhs_sub;
                    if(!std::isfinite(diag_sub) || !std::isfinite(diag[i]) ||
                       !(diag[i] > 0.0) || !std::isfinite(rhs[i])) {
                        return rt::ErrorCode::invalid_argument;
                    }
                }
                for(std::size_t i = count - 2; i >= 1; --i) {
                    double above = 0.0;
                    if(i + 2 < count) {
                        const ScaledTerm above_term =
                            ratio_mul_div_scaled(h[i], h[i + 1], z_shifted[i + 1], 1.0);
                        if(!materialize_against(above_term, rhs[i], above)) {
                            return rt::ErrorCode::invalid_argument;
                        }
                    }
                    z_shifted[i] = (rhs[i] - above) / diag[i];
                    if(!std::isfinite(z_shifted[i])) {
                        return rt::ErrorCode::invalid_argument;
                    }
                    if(i == 1) {
                        break;
                    }
                }
            }
            ScaledTerm m2_s[MaxPoints] = {};
            for(std::size_t i = 1; i + 1 < count; ++i) {
                m2_s[i] = exact_div_sum_scaled(z_shifted[i], -e_shift, h[i - 1], h[i]);
                if(!std::isfinite(materialize_scaled(m2_s[i]))) {
                    return rt::ErrorCode::invalid_argument;
                }
            }
            for(std::size_t i = 0; i + 1 < count; ++i) {
                ScaledTerm left_s =
                    (i > 0) ? ratio_mul_div_scaled(h[i], h[i - 1], z_shifted[i], 6.0)
                            : ScaledTerm{0.0, 0, false};
                ScaledTerm right_s =
                    (i + 2 < count) ? ratio_mul_div_scaled(h[i], h[i + 1], z_shifted[i + 1], 6.0)
                                    : ScaledTerm{0.0, 0, false};
                if(left_s.nonzero) left_s.exp -= e_shift;
                if(right_s.nonzero) right_s.exp -= e_shift;
                sc0_s[i] = scale_add(scale_mul_double(left_s, -2.0),
                                     scale_mul_double(right_s, -1.0));
                sc1_s[i] = scale_add(left_s, scale_mul_double(right_s, 2.0));
                d1_0_s[i] = scale_add(delta_s[i], sc0_s[i]);
                d1_1_s[i] = scale_add(delta_s[i], sc1_s[i]);
                d2_0_s[i] = m2_s[i];
                d2_1_s[i] = m2_s[i + 1];
            }
        }

        // Exact analytical strict-monotonicity / invertibility & finiteness guard:
        //   1. Verify |e'(x)| <= 0.5 everywhere on every interval [x_i, x_{i+1}],
        //      guaranteeing f'(x) = 1 + e'(x) >= 0.5 > 0 globally.
        //   2. Materialize slope helpers used by invert_position and verify all
        //      stored quantities and second-derivative endpoints are finite.
        double delta[MaxPoints] = {};
        double sc0[MaxPoints] = {};
        double sc1[MaxPoints] = {};
        double d1_0[MaxPoints] = {};
        double d1_1[MaxPoints] = {};
        for(std::size_t i = 0; i + 1 < count; ++i) {
            if(!abs_le_half(d1_0_s[i]) || !abs_le_half(d1_1_s[i])) {
                return rt::ErrorCode::invalid_argument;
            }
            const ScaledTerm s_sum_s = scale_add(sc0_s[i], sc1_s[i]);
            if(s_sum_s.nonzero) {
                const ScaledTerm c2_s = scale_add(scale_mul_double(sc0_s[i], 2.0), sc1_s[i]);
                const ScaledTerm u_star_s =
                    exact_div_scaled_terms(c2_s, scale_mul_double(s_sum_s, 3.0));
                const double u_star = materialize_scaled(u_star_s);
                if(std::isfinite(u_star) && u_star > 0.0 && u_star < 1.0) {
                    const ScaledTerm slope_mid_s = scale_add(
                        d1_0_s[i],
                        scale_mul_double(
                            scale_add(scale_mul_double(c2_s, -2.0),
                                      scale_mul_double(s_sum_s, 3.0 * u_star)),
                            u_star));
                    if(!abs_le_half(slope_mid_s)) {
                        return rt::ErrorCode::invalid_argument;
                    }
                }
            }
            delta[i] = materialize_scaled(delta_s[i]);
            sc0[i] = materialize_scaled(sc0_s[i]);
            sc1[i] = materialize_scaled(sc1_s[i]);
            d1_0[i] = materialize_scaled(d1_0_s[i]);
            d1_1[i] = materialize_scaled(d1_1_s[i]);
            if(!std::isfinite(delta[i]) || !std::isfinite(sc0[i]) || !std::isfinite(sc1[i]) ||
               !std::isfinite(d1_0[i]) || !std::isfinite(d1_1[i]) ||
               !std::isfinite(materialize_scaled(d2_0_s[i])) ||
               !std::isfinite(materialize_scaled(d2_1_s[i]))) {
                return rt::ErrorCode::invalid_argument;
            }
        }

        // Atomic commit after all checks succeed.
        size_ = count;
        mode_ = mode;
        for(std::size_t i = 0; i < count; ++i) {
            points_[i] = points[i];
            motor_knots_[i] = motor_knots[i];
        }
        for(std::size_t i = 0; i + 1 < count; ++i) {
            h_[i] = h[i];
            delta_[i] = delta[i];
            sc0_[i] = sc0[i];
            sc1_[i] = sc1[i];
            d1_0_[i] = d1_0[i];
            d1_1_[i] = d1_1[i];
            sc0_s_[i] = sc0_s[i];
            sc1_s_[i] = sc1_s[i];
            d1_0_s_[i] = d1_0_s[i];
            d1_1_s_[i] = d1_1_s[i];
            d2_0_s_[i] = d2_0_s[i];
            d2_1_s_[i] = d2_1_s[i];
        }
        return rt::ErrorCode::ok;
    }

    bool valid() const { return size_ >= 2; }
    std::size_t size() const { return size_; }
    PitchInterpolationMode mode() const { return mode_; }

    rt::Result<PitchErrorSample> evaluate(double nominal_position) const
    {
        if(!valid()) {
            return rt::Result<PitchErrorSample>::failure(rt::ErrorCode::precondition_failed);
        }
        if(!std::isfinite(nominal_position)) {
            return rt::Result<PitchErrorSample>::failure(rt::ErrorCode::invalid_argument);
        }

        // KB-095 boundary contract: strictly outside the table clamps error to
        // the endpoint value with exact zero derivatives; exact boundary knots
        // evaluate the true one-sided interior derivatives.
        if(nominal_position < points_[0].nominal) {
            return rt::Result<PitchErrorSample>::success(
                PitchErrorSample{points_[0].error, 0.0, 0.0});
        }
        if(nominal_position > points_[size_ - 1].nominal) {
            return rt::Result<PitchErrorSample>::success(
                PitchErrorSample{points_[size_ - 1].error, 0.0, 0.0});
        }

        const std::size_t idx = locate_nominal_interval(nominal_position);
        const PitchErrorSample sample = evaluate_in_interval(idx, nominal_position);
        if(!std::isfinite(sample.error) || !std::isfinite(sample.first_derivative) ||
           !std::isfinite(sample.second_derivative)) {
            return rt::Result<PitchErrorSample>::failure(rt::ErrorCode::invalid_argument);
        }
        return rt::Result<PitchErrorSample>::success(sample);
    }

    rt::Result<otg::State1D> compensate_state(otg::State1D nominal) const
    {
        if(!valid()) {
            return rt::Result<otg::State1D>::failure(rt::ErrorCode::precondition_failed);
        }
        if(!otg::is_finite(nominal)) {
            return rt::Result<otg::State1D>::failure(rt::ErrorCode::invalid_argument);
        }
        const rt::Result<PitchErrorSample> s = evaluate(nominal.position);
        if(!s) {
            return rt::Result<otg::State1D>::failure(s.error());
        }
        const PitchErrorSample &e = s.value();
        const double factor = 1.0 + e.first_derivative;
        const otg::State1D motor{
            nominal.position + e.error,
            factor * nominal.velocity,
            factor * nominal.acceleration + e.second_derivative * nominal.velocity * nominal.velocity,
        };
        if(!otg::is_finite(motor)) {
            return rt::Result<otg::State1D>::failure(rt::ErrorCode::invalid_argument);
        }
        return rt::Result<otg::State1D>::success(motor);
    }

    rt::Result<double> invert_position(double motor_position) const
    {
        if(!valid()) {
            return rt::Result<double>::failure(rt::ErrorCode::precondition_failed);
        }
        if(!std::isfinite(motor_position)) {
            return rt::Result<double>::failure(rt::ErrorCode::invalid_argument);
        }

        if(motor_position < motor_knots_[0]) {
            const double p = motor_position - points_[0].error;
            return std::isfinite(p) ? rt::Result<double>::success(p)
                                    : rt::Result<double>::failure(rt::ErrorCode::invalid_argument);
        }
        if(motor_position > motor_knots_[size_ - 1]) {
            const double p = motor_position - points_[size_ - 1].error;
            return std::isfinite(p) ? rt::Result<double>::success(p)
                                    : rt::Result<double>::failure(rt::ErrorCode::invalid_argument);
        }

        const std::size_t idx = locate_motor_interval(motor_position);
        const double x0 = points_[idx].nominal;
        const double x1 = points_[idx + 1].nominal;
        const double hi_span = h_[idx];
        const double m0 = motor_knots_[idx];
        const double m1 = motor_knots_[idx + 1];
        if(motor_position == m0) {
            return rt::Result<double>::success(x0);
        }
        if(motor_position == m1) {
            return rt::Result<double>::success(x1);
        }

        // Solve from whichever knot (m0 or m1) is closer so tiny offsets from
        // either endpoint in huge intervals (e.g. H = 2^54, p = 1) retain full
        // 53-bit relative precision via slope-derived initial bracketing
        // (0.5 <= G' <= 1.5 => target/1.5 <= t <= target/0.5).
        const double dist_left = motor_position - m0;
        const double dist_right = m1 - motor_position;
        if(!std::isfinite(dist_left) || !std::isfinite(dist_right)) {
            return rt::Result<double>::failure(rt::ErrorCode::invalid_argument);
        }
        const bool from_left = dist_left <= dist_right;
        const double local_dist = from_left ? dist_left : dist_right;
        const double one_plus_delta = 1.0 + delta_[idx];
        const double target_scaled = local_dist / hi_span;
        if(!std::isfinite(target_scaled)) {
            return rt::Result<double>::failure(rt::ErrorCode::invalid_argument);
        }

        constexpr double kEps = std::numeric_limits<double>::epsilon();
        double nominal = 0.0;
        if(target_scaled < 1.0e-20) {
            // Asymptotic regime (including subnormal/zero underflow of local_dist / hi_span):
            // quadratic/cubic terms are O(t) < 1e-19 << 2^-53 relative to the linear term,
            // so dividing directly by the exact endpoint derivative 1 + e'(x_near) recovers
            // the root to full 53-bit precision without scaling underflow.
            const double slope_near =
                1.0 + (from_left ? d1_0_[idx] : d1_1_[idx]);
            if(!std::isfinite(slope_near) || !(slope_near > 0.0)) {
                return rt::Result<double>::failure(rt::ErrorCode::invalid_argument);
            }
            const double dx = local_dist / slope_near;
            if(!std::isfinite(dx)) {
                return rt::Result<double>::failure(rt::ErrorCode::invalid_argument);
            }
            nominal = from_left ? (x0 + dx) : (x1 - dx);
        } else if(target_scaled >= one_plus_delta) {
            nominal = from_left ? x1 : x0;
        } else {
            double lo = target_scaled / 1.500001;
            double hi = target_scaled / 0.499999;
            if(lo < 0.0) lo = 0.0;
            if(hi > 1.0) hi = 1.0;
            double t = target_scaled / one_plus_delta;
            if(!std::isfinite(t) || t < lo) t = lo;
            if(t > hi) t = hi;

            // Relative tolerance in target_scaled preserves full position accuracy
            // even when t = O(1/H) is tiny inside a huge span H = 2^54.
            const double res_tol = 64.0 * kEps * target_scaled;
            const double bracket_tol = 64.0 * kEps * target_scaled;
            bool converged = false;

            auto eval_g = [&](double param, double &g_val, double &dg_val) {
                const double u = from_left ? param : (1.0 - param);
                const double v = from_left ? (1.0 - param) : param;
                const double cubic_corr = u * v * (v * sc0_[idx] - u * sc1_[idx]);
                g_val = param * one_plus_delta + (from_left ? cubic_corr : (-cubic_corr));
                dg_val = one_plus_delta +
                         v * (v - 2.0 * u) * sc0_[idx] +
                         u * (u - 2.0 * v) * sc1_[idx];
            };

            for(int iter = 0; iter < 64; ++iter) {
                double g_val = 0.0;
                double dg_val = 0.0;
                eval_g(t, g_val, dg_val);
                const double resid = g_val - target_scaled;
                if(!std::isfinite(resid)) {
                    return rt::Result<double>::failure(rt::ErrorCode::invalid_argument);
                }
                if(std::fabs(resid) <= res_tol) {
                    converged = true;
                    break;
                }
                if(resid < 0.0) {
                    lo = t;
                } else {
                    hi = t;
                }
                const double mid = 0.5 * (lo + hi);
                if((hi - lo) <= bracket_tol || !(mid > lo && mid < hi)) {
                    t = mid;
                    double gf = 0.0;
                    double dgf = 0.0;
                    eval_g(t, gf, dgf);
                    const double rf = gf - target_scaled;
                    if(std::isfinite(rf) && (rf == 0.0 || std::fabs(rf) <= 1.0e-9 * target_scaled)) {
                        converged = true;
                    }
                    break;
                }
                double next_t = mid;
                if(std::isfinite(dg_val) && dg_val > 0.0) {
                    const double cand = t - resid / dg_val;
                    if(std::isfinite(cand) && cand > lo && cand < hi) {
                        next_t = cand;
                    }
                }
                t = next_t;
            }
            if(!converged) {
                return rt::Result<double>::failure(rt::ErrorCode::invalid_argument);
            }

            nominal = from_left
                          ? ((t <= 0.0) ? x0 : ((t >= 1.0) ? x1 : (x0 + hi_span * t)))
                          : ((t <= 0.0) ? x1 : ((t >= 1.0) ? x0 : (x1 - hi_span * t)));
        }
        if(!std::isfinite(nominal) || nominal < x0 || nominal > x1) {
            return rt::Result<double>::failure(rt::ErrorCode::invalid_argument);
        }

        // Verify actual forward residual at the returned binary64 nominal position
        // on EVERY non-exact-knot return path (including underflow/asymptotic paths).
        const PitchErrorSample verify_s = evaluate_in_interval(idx, nominal);
        const double motor_verify = nominal + verify_s.error;
        if(!std::isfinite(verify_s.error) || !std::isfinite(motor_verify)) {
            return rt::Result<double>::failure(rt::ErrorCode::invalid_argument);
        }
        double coord_scale = std::fabs(motor_position);
        if(std::fabs(nominal) > coord_scale) coord_scale = std::fabs(nominal);
        if(std::fabs(verify_s.error) > coord_scale) coord_scale = std::fabs(verify_s.error);
        const double verify_scale = coord_scale > local_dist ? coord_scale : local_dist;
        const double verify_tol = (128.0 * kEps) * verify_scale;
        if(!std::isfinite(verify_tol) ||
           std::fabs(motor_verify - motor_position) > verify_tol) {
            return rt::Result<double>::failure(rt::ErrorCode::invalid_argument);
        }
        return rt::Result<double>::success(nominal);
    }

    rt::Result<otg::State1D> invert_state(otg::State1D motor) const
    {
        if(!valid()) {
            return rt::Result<otg::State1D>::failure(rt::ErrorCode::precondition_failed);
        }
        if(!otg::is_finite(motor)) {
            return rt::Result<otg::State1D>::failure(rt::ErrorCode::invalid_argument);
        }
        const rt::Result<double> nom_pos = invert_position(motor.position);
        if(!nom_pos) {
            return rt::Result<otg::State1D>::failure(nom_pos.error());
        }
        const rt::Result<PitchErrorSample> s = evaluate(nom_pos.value());
        if(!s) {
            return rt::Result<otg::State1D>::failure(s.error());
        }
        const PitchErrorSample &e = s.value();
        const double factor = 1.0 + e.first_derivative;
        const double nom_vel = motor.velocity / factor;
        const double nom_acc = (motor.acceleration - e.second_derivative * nom_vel * nom_vel) / factor;
        const otg::State1D nominal{nom_pos.value(), nom_vel, nom_acc};
        if(!otg::is_finite(nominal)) {
            return rt::Result<otg::State1D>::failure(rt::ErrorCode::invalid_argument);
        }
        return rt::Result<otg::State1D>::success(nominal);
    }

private:
    struct ScaledTerm
    {
        double mant = 0.0;
        int exp = 0;
        bool nonzero = false;
    };

    static double safe_ratio_sum(double a, double b)
    {
        const double hi = a >= b ? a : b;
        return (a / hi) / ((a / hi) + (b / hi));
    }

    // Computes (a / (a + b)) * (val / div) in exact exponent-separated form
    // (mant * 2^exp) without intermediate overflow or underflow for any
    // positive finite a, b, div and finite val.
    static ScaledTerm ratio_mul_div_scaled(double a, double b, double val, double div)
    {
        if(val == 0.0) {
            return ScaledTerm{0.0, 0, false};
        }
        int ea = 0;
        int eb = 0;
        const double ma = std::frexp(a, &ea);
        const double mb = std::frexp(b, &eb);
        double mf = 0.0;
        int ef = 0;
        if(ea >= eb) {
            const double r = b / a;
            mf = std::frexp(1.0 / (1.0 + r), &ef);
        } else {
            const double r = a / b;
            int ef_extra = 0;
            mf = std::frexp((ma / mb) / (1.0 + r), &ef_extra);
            ef = (ea - eb) + ef_extra;
        }
        int ev = 0;
        int ed = 0;
        int e_extra = 0;
        const double mv = std::frexp(val, &ev);
        const double md = std::frexp(div, &ed);
        const double m_res = std::frexp((mf * mv) / md, &e_extra);
        return ScaledTerm{m_res, ef + ev - ed + e_extra, true};
    }

    static bool materialize_against(const ScaledTerm &term, double base, double &out)
    {
        if(!term.nonzero) {
            out = 0.0;
            return true;
        }
        if(term.exp > 1024) {
            return false;
        }
        if(term.exp < -1021) {
            if(base != 0.0) {
                int eb = 0;
                (void)std::frexp(base, &eb);
                if(eb - term.exp > 60) {
                    out = 0.0;
                    return true;
                }
            }
            return false;
        }
        out = std::ldexp(term.mant, term.exp);
        return std::isfinite(out);
    }

    static bool abs_le_half(const ScaledTerm &t)
    {
        if(!t.nonzero) {
            return true;
        }
        if(t.exp < 0) {
            return true;
        }
        if(t.exp == 0 && std::fabs(t.mant) == 0.5) {
            return true;
        }
        return false;
    }

    static bool abs_gt_scaled(const ScaledTerm &a, const ScaledTerm &b)
    {
        if(!a.nonzero) return false;
        if(!b.nonzero) return true;
        if(a.exp != b.exp) return a.exp > b.exp;
        return std::fabs(a.mant) > std::fabs(b.mant);
    }

    static ScaledTerm exact_div_scaled(double num, double den)
    {
        if(num == 0.0) {
            return ScaledTerm{0.0, 0, false};
        }
        int en = 0;
        int ed = 0;
        int e_extra = 0;
        const double mn = std::frexp(num, &en);
        const double md = std::frexp(den, &ed);
        const double m_out = std::frexp(mn / md, &e_extra);
        return ScaledTerm{m_out, en - ed + e_extra, true};
    }

    static ScaledTerm exact_div_scaled_terms(const ScaledTerm &num, const ScaledTerm &den)
    {
        if(!num.nonzero || !den.nonzero) {
            return ScaledTerm{0.0, 0, false};
        }
        int e_extra = 0;
        const double m_out = std::frexp(num.mant / den.mant, &e_extra);
        return ScaledTerm{m_out, num.exp - den.exp + e_extra, true};
    }

    static ScaledTerm scale_mul_double(const ScaledTerm &t, double factor)
    {
        if(!t.nonzero || factor == 0.0) {
            return ScaledTerm{0.0, 0, false};
        }
        int ef = 0;
        int e_extra = 0;
        const double mf = std::frexp(factor, &ef);
        const double m_out = std::frexp(t.mant * mf, &e_extra);
        return ScaledTerm{m_out, t.exp + ef + e_extra, true};
    }

    static ScaledTerm scale_div_double(const ScaledTerm &t, double den)
    {
        if(!t.nonzero) {
            return ScaledTerm{0.0, 0, false};
        }
        int ed = 0;
        int e_extra = 0;
        const double md = std::frexp(den, &ed);
        const double m_out = std::frexp(t.mant / md, &e_extra);
        return ScaledTerm{m_out, t.exp - ed + e_extra, true};
    }

    static ScaledTerm scale_add(const ScaledTerm &a, const ScaledTerm &b)
    {
        if(!a.nonzero) return b;
        if(!b.nonzero) return a;
        const ScaledTerm *hi = &a;
        const ScaledTerm *lo = &b;
        if(abs_gt_scaled(b, a)) {
            hi = &b;
            lo = &a;
        }
        const int diff = hi->exp - lo->exp;
        if(diff > 60) {
            return *hi;
        }
        const double sum_m = hi->mant + std::ldexp(lo->mant, -diff);
        if(sum_m == 0.0) {
            return ScaledTerm{0.0, 0, false};
        }
        int e_extra = 0;
        const double m_out = std::frexp(sum_m, &e_extra);
        return ScaledTerm{m_out, hi->exp + e_extra, true};
    }

    static ScaledTerm scale_sub(const ScaledTerm &a, const ScaledTerm &b)
    {
        return scale_add(a, ScaledTerm{-b.mant, b.exp, b.nonzero});
    }

    static double materialize_scaled(const ScaledTerm &t)
    {
        if(!t.nonzero) {
            return 0.0;
        }
        return std::ldexp(t.mant, t.exp);
    }

    static ScaledTerm from_double(double v)
    {
        if(v == 0.0) {
            return ScaledTerm{0.0, 0, false};
        }
        int e = 0;
        const double m = std::frexp(v, &e);
        return ScaledTerm{m, e, true};
    }

    static ScaledTerm scale_mul_terms(const ScaledTerm &a, const ScaledTerm &b)
    {
        if(!a.nonzero || !b.nonzero) {
            return ScaledTerm{0.0, 0, false};
        }
        int e_extra = 0;
        const double m_out = std::frexp(a.mant * b.mant, &e_extra);
        return ScaledTerm{m_out, a.exp + b.exp + e_extra, true};
    }

    static ScaledTerm exact_div_sum_scaled(double val, int exp_delta, double a, double b)
    {
        if(val == 0.0) {
            return ScaledTerm{0.0, 0, false};
        }
        const double hi = a >= b ? a : b;
        const double lo = a >= b ? b : a;
        const double denom_norm = 1.0 + (lo / hi);
        int ev = 0;
        int eh = 0;
        int ed = 0;
        int e_extra = 0;
        const double mv = std::frexp(val, &ev);
        const double mh = std::frexp(hi, &eh);
        const double md = std::frexp(denom_norm, &ed);
        const double m_out = std::frexp(mv / (mh * md), &e_extra);
        return ScaledTerm{m_out, ev + exp_delta - eh - ed + e_extra, true};
    }

    static ScaledTerm pchip_endpoint_slope_scaled(double h0, double h1,
                                                  const ScaledTerm &d0,
                                                  const ScaledTerm &d1)
    {
        if(!d0.nonzero) {
            return ScaledTerm{0.0, 0, false};
        }
        const double h_pair = h0 > h1 ? h0 : h1;
        const double hs0 = h0 / h_pair;
        const double hs1 = h1 / h_pair;
        const double w0 = (2.0 * hs0 + hs1) / (hs0 + hs1);
        const double w1 = hs0 / (hs0 + hs1);
        const ScaledTerm slope =
            scale_add(scale_mul_double(d0, w0), scale_mul_double(d1, -w1));
        const bool same_sign =
            slope.nonzero && ((slope.mant > 0.0 && d0.mant > 0.0) ||
                              (slope.mant < 0.0 && d0.mant < 0.0));
        if(!same_sign) {
            return ScaledTerm{0.0, 0, false};
        }
        const bool opp =
            d1.nonzero && ((d0.mant > 0.0 && d1.mant < 0.0) ||
                           (d0.mant < 0.0 && d1.mant > 0.0));
        if(opp) {
            const ScaledTerm lim = scale_mul_double(d0, 3.0);
            if(abs_gt_scaled(slope, lim)) {
                return lim;
            }
        }
        return slope;
    }

    std::size_t locate_nominal_interval(double x) const
    {
        std::size_t lo = 0;
        std::size_t hi = size_ - 2;
        while(lo < hi) {
            const std::size_t mid = lo + (hi - lo) / 2;
            if(x > points_[mid + 1].nominal) {
                lo = mid + 1;
            } else {
                hi = mid;
            }
        }
        return lo;
    }

    std::size_t locate_motor_interval(double pm) const
    {
        std::size_t lo = 0;
        std::size_t hi = size_ - 2;
        while(lo < hi) {
            const std::size_t mid = lo + (hi - lo) / 2;
            if(pm > motor_knots_[mid + 1]) {
                lo = mid + 1;
            } else {
                hi = mid;
            }
        }
        return lo;
    }

    PitchErrorSample evaluate_in_interval(std::size_t idx, double x) const
    {
        const double x0 = points_[idx].nominal;
        const double x1 = points_[idx + 1].nominal;
        const double hi_span = h_[idx];
        const ScaledTerm &sc0_s = sc0_s_[idx];
        const ScaledTerm &sc1_s = sc1_s_[idx];
        const ScaledTerm &d1_0_s = d1_0_s_[idx];
        const ScaledTerm &d1_1_s = d1_1_s_[idx];
        const ScaledTerm &d2_0_s = d2_0_s_[idx];
        const ScaledTerm &d2_1_s = d2_1_s_[idx];
        if(x <= x0) {
            return PitchErrorSample{
                points_[idx].error, materialize_scaled(d1_0_s), materialize_scaled(d2_0_s)};
        }
        if(x >= x1) {
            return PitchErrorSample{
                points_[idx + 1].error, materialize_scaled(d1_1_s), materialize_scaled(d2_1_s)};
        }

        // Unified exponent-separated 53-bit ScaledTerm Taylor evaluation from
        // the nearer knot for all three orders (e, e', e''):
        //   - avoids premature exponent underflow/overflow of u, sc0/sc1,
        //     d1_0/d1_1, and d2_0/d2_1 (closing delta=dy/h, nested u*(...),
        //     0.5*q + 0.5*q subnormal curvature, and sc0/sc1 cancellation);
        //   - defers double materialization to output (standard 53-bit
        //     mantissa arithmetic: not a correctly-rounded arbitrary-precision
        //     oracle; subnormal half-ULP tie boundaries can double-round by
        //     at most 1 * DBL_TRUE_MIN).
        const double dx_left = x - x0;
        const double dx_right = x1 - x;
        const ScaledTerm one_s{0.5, 1, true};
        const ScaledTerm s_sum_s = scale_add(sc0_s, sc1_s);
        if(dx_left <= dx_right) {
            const ScaledTerm u_s = exact_div_scaled(dx_left, hi_span);
            const ScaledTerm v_s = scale_sub(one_s, u_s);
            const ScaledTerm c2_s = scale_add(scale_mul_double(sc0_s, 2.0), sc1_s);
            const ScaledTerm u_s_sum = scale_mul_terms(u_s, s_sum_s);
            const ScaledTerm t1_s = scale_mul_double(d1_0_s, dx_left);
            const ScaledTerm quad_s = scale_add(scale_mul_double(c2_s, -1.0), u_s_sum);
            const ScaledTerm t23_s = scale_mul_double(scale_mul_terms(u_s, quad_s), dx_left);
            const ScaledTerm delta_y_s = scale_add(t1_s, t23_s);
            const double val =
                materialize_scaled(scale_add(from_double(points_[idx].error), delta_y_s));

            const ScaledTerm d1_corr_s = scale_mul_terms(
                u_s,
                scale_add(scale_mul_double(c2_s, -2.0), scale_mul_double(u_s_sum, 3.0)));
            const double d1 = materialize_scaled(scale_add(d1_0_s, d1_corr_s));

            const ScaledTerm d2_s =
                scale_add(scale_mul_terms(v_s, d2_0_s), scale_mul_terms(u_s, d2_1_s));
            const double d2 = materialize_scaled(d2_s);
            return PitchErrorSample{val, d1, d2};
        }

        const ScaledTerm v_s = exact_div_scaled(dx_right, hi_span);
        const ScaledTerm u_s = scale_sub(one_s, v_s);
        const ScaledTerm c2_s = scale_add(sc0_s, scale_mul_double(sc1_s, 2.0));
        const ScaledTerm v_s_sum = scale_mul_terms(v_s, s_sum_s);
        const ScaledTerm t1_s = scale_mul_double(d1_1_s, dx_right);
        const ScaledTerm quad_s = scale_add(scale_mul_double(c2_s, -1.0), v_s_sum);
        const ScaledTerm t23_s = scale_mul_double(scale_mul_terms(v_s, quad_s), dx_right);
        const ScaledTerm delta_y_s = scale_add(t1_s, t23_s);
        const double val =
            materialize_scaled(scale_sub(from_double(points_[idx + 1].error), delta_y_s));

        const ScaledTerm d1_corr_s = scale_mul_terms(
            v_s,
            scale_add(scale_mul_double(c2_s, -2.0), scale_mul_double(v_s_sum, 3.0)));
        const double d1 = materialize_scaled(scale_add(d1_1_s, d1_corr_s));

        const ScaledTerm d2_s =
            scale_add(scale_mul_terms(v_s, d2_0_s), scale_mul_terms(u_s, d2_1_s));
        const double d2 = materialize_scaled(d2_s);
        return PitchErrorSample{val, d1, d2};
    }

    PitchErrorPoint points_[MaxPoints]{};
    double motor_knots_[MaxPoints]{};
    double h_[MaxPoints]{};
    double delta_[MaxPoints]{};
    double sc0_[MaxPoints]{};
    double sc1_[MaxPoints]{};
    double d1_0_[MaxPoints]{};
    double d1_1_[MaxPoints]{};
    ScaledTerm sc0_s_[MaxPoints]{};
    ScaledTerm sc1_s_[MaxPoints]{};
    ScaledTerm d1_0_s_[MaxPoints]{};
    ScaledTerm d1_1_s_[MaxPoints]{};
    ScaledTerm d2_0_s_[MaxPoints]{};
    ScaledTerm d2_1_s_[MaxPoints]{};
    std::size_t size_ = 0;
    PitchInterpolationMode mode_ = PitchInterpolationMode::pchip;
};

enum class BacklashBias
{
    symmetric = 0,
    positive_side = 1,
    negative_side = 2,
};

struct BacklashConfig
{
    // Total mechanical play b >= 0 (0.0 disables backlash offset).
    double backlash_amount = 0.0;
    // Position-extremum hysteresis deadband delta_db >= 0: reverse cumulative
    // travel from the active extremum anchor <= reversal_deadband triggers zero
    // reversals.
    double reversal_deadband = 0.0;
    // Integer cycle count T_r in [1, 100000] for the C2 quintic Hermite ramp.
    std::int64_t ramp_cycles = 1;
    // Directional offset convention for engaged (+1 / -1) states.
    BacklashBias bias = BacklashBias::symmetric;
};

class BacklashCompensator1D
{
public:
    static constexpr std::int64_t MaxRampCycles = 100000;

    rt::ErrorCode configure(const BacklashConfig &config)
    {
        if(!std::isfinite(config.backlash_amount) || config.backlash_amount < 0.0 ||
           !std::isfinite(config.reversal_deadband) || config.reversal_deadband < 0.0 ||
           config.ramp_cycles < 1 || config.ramp_cycles > MaxRampCycles) {
            return rt::ErrorCode::invalid_argument;
        }
        switch(config.bias) {
        case BacklashBias::symmetric:
        case BacklashBias::positive_side:
        case BacklashBias::negative_side:
            break;
        default:
            return rt::ErrorCode::invalid_argument;
        }
        config_ = config;
        reset();
        return rt::ErrorCode::ok;
    }

    const BacklashConfig &config() const { return config_; }
    otg::State1D offset_state() const { return offset_; }
    int engaged_direction() const { return engaged_dir_; }
    bool in_transition() const { return in_transition_; }
    std::uint64_t reversal_count() const { return reversal_count_; }

    void reset()
    {
        primed_ = false;
        anchor_ = 0.0;
        engaged_dir_ = 0;
        offset_ = otg::State1D{};
        in_transition_ = false;
        ramp_tick_ = 0;
        target_offset_ = 0.0;
        for(int i = 0; i < 6; ++i) {
            c_[i] = 0.0;
        }
        reversal_count_ = 0;
    }

    // Initializes the compensator at a known position and engagement direction
    // (-1, 0, or +1) at rest without triggering a startup reversal ramp.
    rt::ErrorCode prime(double position, int initial_direction = 0)
    {
        if(!std::isfinite(position) ||
           (initial_direction != -1 && initial_direction != 0 && initial_direction != 1)) {
            return rt::ErrorCode::invalid_argument;
        }
        primed_ = true;
        anchor_ = position;
        engaged_dir_ = initial_direction;
        const double off = target_offset_for(initial_direction);
        offset_ = otg::State1D{off, 0.0, 0.0};
        in_transition_ = false;
        ramp_tick_ = 0;
        target_offset_ = off;
        for(int i = 0; i < 6; ++i) {
            c_[i] = 0.0;
        }
        return rt::ErrorCode::ok;
    }

    // Advances the hysteresis state machine and C2 quintic Hermite offset ramp
    // by one cycle, returning nominal + offset atomically.
    rt::ErrorCode step(otg::State1D nominal, otg::State1D &compensated)
    {
        if(!otg::is_finite(nominal)) {
            return rt::ErrorCode::invalid_argument;
        }
        if(!primed_) {
            primed_ = true;
            anchor_ = nominal.position;
            engaged_dir_ = 0;
            offset_ = otg::State1D{0.0, 0.0, 0.0};
            in_transition_ = false;
            ramp_tick_ = 0;
            target_offset_ = 0.0;
            for(int i = 0; i < 6; ++i) {
                c_[i] = 0.0;
            }
            compensated = nominal;
            return rt::ErrorCode::ok;
        }

        double next_anchor = anchor_;
        int next_dir = engaged_dir_;
        bool trigger_reversal = false;

        if(engaged_dir_ == 0) {
            if(exceeds_deadband(nominal.position, anchor_, config_.reversal_deadband)) {
                next_dir = 1;
                next_anchor = nominal.position;
                trigger_reversal = true;
            } else if(exceeds_deadband(anchor_, nominal.position, config_.reversal_deadband)) {
                next_dir = -1;
                next_anchor = nominal.position;
                trigger_reversal = true;
            }
        } else if(engaged_dir_ > 0) {
            if(nominal.position >= anchor_) {
                next_anchor = nominal.position;
            } else if(exceeds_deadband(anchor_, nominal.position, config_.reversal_deadband)) {
                next_dir = -1;
                next_anchor = nominal.position;
                trigger_reversal = true;
            }
        } else {
            if(nominal.position <= anchor_) {
                next_anchor = nominal.position;
            } else if(exceeds_deadband(nominal.position, anchor_, config_.reversal_deadband)) {
                next_dir = 1;
                next_anchor = nominal.position;
                trigger_reversal = true;
            }
        }

        // Compute candidate transition state locally before committing so any
        // non-finite overflow preserves state atomically.
        bool next_in_trans = in_transition_;
        std::int64_t next_tick = ramp_tick_;
        double next_target = target_offset_;
        double next_c[6] = {c_[0], c_[1], c_[2], c_[3], c_[4], c_[5]};
        otg::State1D next_offset = offset_;

        if(trigger_reversal) {
            next_target = target_offset_for(next_dir);
            if((offset_.position == next_target && offset_.velocity == 0.0 &&
                offset_.acceleration == 0.0) ||
               config_.ramp_cycles == 1) {
                // Single-cycle ramp or already at target settles immediately
                // without synthesizing unused polynomial coefficients.
                next_in_trans = false;
                next_tick = 0;
                next_offset = otg::State1D{next_target, 0.0, 0.0};
                for(int i = 0; i < 6; ++i) {
                    next_c[i] = 0.0;
                }
            } else {
                // Closed-form C2 quintic Hermite from live (phi0, v0, a0)
                // to (next_target, 0, 0) over T = config_.ramp_cycles.
                const double t_span = static_cast<double>(config_.ramp_cycles);
                const double c0 = offset_.position;
                const double c1 = t_span * offset_.velocity;
                const double c2 = 0.5 * t_span * t_span * offset_.acceleration;
                const double delta = next_target - c0;
                next_c[0] = c0;
                next_c[1] = c1;
                next_c[2] = c2;
                next_c[3] = 10.0 * delta - 6.0 * c1 - 3.0 * c2;
                next_c[4] = -15.0 * delta + 8.0 * c1 + 3.0 * c2;
                next_c[5] = 6.0 * delta - 3.0 * c1 - c2;
                for(int i = 0; i < 6; ++i) {
                    if(!std::isfinite(next_c[i])) {
                        return rt::ErrorCode::invalid_argument;
                    }
                }
                next_in_trans = true;
                next_tick = 0;
            }
        }

        if(next_in_trans) {
            ++next_tick;
            if(next_tick >= config_.ramp_cycles) {
                next_offset = otg::State1D{next_target, 0.0, 0.0};
                next_in_trans = false;
                next_tick = 0;
                for(int i = 0; i < 6; ++i) {
                    next_c[i] = 0.0;
                }
            } else {
                const double t_span = static_cast<double>(config_.ramp_cycles);
                const double inv_t = 1.0 / t_span;
                const double u = static_cast<double>(next_tick) * inv_t;
                const double phi =
                    next_c[0] + u * (next_c[1] + u * (next_c[2] + u * (next_c[3] + u * (next_c[4] + u * next_c[5]))));
                const double dphi =
                    (next_c[1] + u * (2.0 * next_c[2] + u * (3.0 * next_c[3] + u * (4.0 * next_c[4] + u * 5.0 * next_c[5])))) * inv_t;
                const double ddphi =
                    (2.0 * next_c[2] + u * (6.0 * next_c[3] + u * (12.0 * next_c[4] + u * 20.0 * next_c[5]))) * (inv_t * inv_t);
                next_offset = otg::State1D{phi, dphi, ddphi};
            }
        }

        const otg::State1D candidate{
            nominal.position + next_offset.position,
            nominal.velocity + next_offset.velocity,
            nominal.acceleration + next_offset.acceleration,
        };
        if(!otg::is_finite(next_offset) || !otg::is_finite(candidate)) {
            return rt::ErrorCode::invalid_argument;
        }

        anchor_ = next_anchor;
        engaged_dir_ = next_dir;
        offset_ = next_offset;
        in_transition_ = next_in_trans;
        ramp_tick_ = next_tick;
        target_offset_ = next_target;
        for(int i = 0; i < 6; ++i) {
            c_[i] = next_c[i];
        }
        if(trigger_reversal) {
            ++reversal_count_;
        }
        compensated = candidate;
        return rt::ErrorCode::ok;
    }

private:
    // Overflow-free check for (high - low) > deadband with deadband >= 0.
    static bool exceeds_deadband(double high, double low, double deadband)
    {
        if(!(high > low)) {
            return false;
        }
        if(high > 1.0 && low < -1.0) {
            return (0.5 * high - 0.5 * low) > (0.5 * deadband);
        }
        return (high - low) > deadband;
    }

    double target_offset_for(int dir) const
    {
        const double b = config_.backlash_amount;
        if(dir == 0 || b == 0.0) {
            return 0.0;
        }
        if(config_.bias == BacklashBias::symmetric) {
            return dir > 0 ? (0.5 * b) : (-0.5 * b);
        }
        if(config_.bias == BacklashBias::positive_side) {
            return dir > 0 ? b : 0.0;
        }
        return dir > 0 ? 0.0 : (-b);
    }

    BacklashConfig config_{};
    bool primed_ = false;
    double anchor_ = 0.0;
    int engaged_dir_ = 0;
    otg::State1D offset_{};
    bool in_transition_ = false;
    std::int64_t ramp_tick_ = 0;
    double target_offset_ = 0.0;
    double c_[6]{};
    std::uint64_t reversal_count_ = 0;
};

} // namespace plcopen::core::exec
