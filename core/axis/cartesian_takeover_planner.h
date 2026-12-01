#pragma once

// Math-Max Step 5 (Y7b2b): bounded, zero-heap Cartesian LINE aborting-takeover
// planner consuming an optional kin::TranslationPathDifferential companion.
// Normative spec: doc/compliance/cartesian-target-takeover-semantics.md (D04-D09).
//
// RT-SAFE: fixed-capacity stack/value storage, zero heap allocation, no locks,
// no exceptions, no OS calls, no wall-clock access, no floating-point time
// state. All planning and tick-by-tick replay run in the planning domain
// (submit); the cycle path executes strictly 1 inverse() per tick plus O(N)
// residual offset sampling.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "axis/state.h"
#include "geom/geometry.h"
#include "kin/differential.h"
#include "kin/kinematics.h"
#include "otg/profile1d.h"
#include "otg/time_optimal.h"
#include "rt/cycle.h"
#include "rt/error.h"

namespace plcopen::core::axis
{

struct CartesianTakeoverTemplate
{
    // Scale applied to weighted-projected tangential speed s_dot* in [0, 1].
    double vel_scale = 1.0;
    // Scale applied to optimal s_ddot*(s_dot_0) in [0, 1].
    double acc_scale = 1.0;
    // Floor on per-axis residual limit fraction in [0, 0.995].
    // 0.0 uses tight adaptive reserve max(rho_min_i * 1.08 + 0.04, 0.12).
    double res_floor = 0.0;
    // Base-path velocity limit scale in (0, 1] (effective max_velocity is
    // still >= s_dot_0 so the initial tangential speed is admissible).
    double base_vel_scale = 1.0;
    // Base-path acceleration/jerk scale:
    //   > 0.0: direct scale in (0, 1];
    //   <= 0.0: adaptive complement max(0.15, 1.0 - max_rho_min).
    double base_acc_scale = 1.0;
    // Base-path deceleration scale:
    //   > 0.0: direct scale in (0, 1];
    //   <= 0.0: same as effective base_acc_scale.
    double base_dec_scale = 0.0;
    // Cap s_dot_0 to non-overshooting braking speed along path length L.
    bool cap_to_brake = false;
    // If optimal base duration < H <= H_max, synchronize base arrival to H.
    bool sync_short_base = true;
    // When only discrete odometer history is available (no analytical
    // continuous seed), controls the exact admissible past-jerk shift delta_i
    // in [-J_i, +J_i] mapping backward differences (v_out, a_out) to a
    // convex-jerk-safe continuous t=0 state:
    //   a_seed = a_out + delta_i,  v_seed = v_out + 0.5*a_out + (1/3)*delta_i
    // Modes:
    //   0: neutral midpoint (delta_i = 0, minimally clamped for viability)
    //   1: damp-acceleration pull (pull a_seed toward 0 by up to 0.96*J_i)
    //   2: brake-velocity pull (pull delta_i against v_out by 0.96*J_i)
    //   3: raw odometer seed (v_seed = v_out, a_seed = a_out)
    int seed_mode = 0;
};

struct CartesianTakeoverCallCounts
{
    std::size_t differential = 0;
    std::size_t inverse = 0;
    std::size_t forward = 0;
};

struct CartesianTakeoverInput
{
    const kin::Kinematics *kinematics = nullptr;
    const kin::TranslationPathDifferential *differential = nullptr;
    double min_singularity_margin = 0.0;
    std::size_t joint_count = 0;

    // Plugin-space Cartesian LINE segment:
    //   x_base(s) = start_point + delta * clamp(s / path_length, 0, 1).
    // When has_path_delta is true, `path_delta` is used directly so planner
    // replay is bit-identical to AxisGroup::cartesian_point_at() at all scales.
    geom::Vec3 start_point{};
    geom::Vec3 unit_direction{};
    double path_length = 0.0;
    bool has_path_delta = false;
    geom::Vec3 path_delta{};

    // Optional pre-populated 33-point base joint grid from prevalidation
    // (0..32 along [0, path_length]) so envelope analysis avoids duplicate IK.
    bool has_prevalidated_grid = false;
    std::array<std::array<double, 3>, 33> prevalidated_grid{};

    // Exact starting base joint configuration (FK(start_joints) == start_point).
    std::array<double, 3> start_joints{};
    // Exact discrete member output velocity/acceleration from unified odometer
    // (q_0 - q_{-1} and (q_0 - q_{-1}) - (q_{-1} - q_{-2})). Always used as
    // the authoritative first-tick validation baseline in D09 replay.
    std::array<double, 3> captured_velocity{};
    std::array<double, 3> captured_acceleration{};

    // Optional analytical continuous boundary state (e.g. from an active joint
    // linear/circular source). When false, continuous t=0 state is derived
    // from captured_velocity / captured_acceleration.
    bool has_continuous_seed = false;
    std::array<double, 3> continuous_velocity{};
    std::array<double, 3> continuous_acceleration{};

    // Cartesian path command scalar limits (base profile).
    otg::Limits1D base_command_limits{};
    // Per-member hard MotionLimits (velocity, accel, decel, jerk, soft limits).
    std::array<MotionLimits, 3> member_limits{};

    // Pre-registered absolute TCP tube limit (plugin Cartesian length units).
    double max_tcp_tube = 0.05;
};

struct CartesianTakeoverPlan
{
    otg::Profile1D base_profile{};
    std::int64_t base_duration = 0;
    std::array<otg::Profile1D, 3> residual_profiles{};
    std::int64_t residual_duration = 0;
    double tcp_tube = 0.0;
    double max_limit_ratio = 0.0;
    int selected_template_index = -1;
};

struct CartesianTakeoverStopInput
{
    const kin::Kinematics *kinematics = nullptr;
    double min_singularity_margin = 0.0;
    std::size_t joint_count = 0;

    geom::Vec3 start_point{};
    geom::Vec3 unit_direction{};
    double path_length = 0.0;
    bool has_path_delta = false;
    geom::Vec3 path_delta{};

    otg::State1D live_base_state{};
    std::array<double, 3> live_base_joints{};
    std::array<double, 3> live_output_joints{};
    std::array<double, 3> captured_velocity{};
    std::array<double, 3> captured_acceleration{};
    std::array<otg::State1D, 3> live_residuals{};

    otg::Limits1D base_stop_limits{};
    std::array<MotionLimits, 3> member_limits{};
    double max_tcp_tube = 0.05;
};

struct CartesianTakeoverStopPlan
{
    otg::Profile1D base_profile{};
    std::array<otg::Profile1D, 3> residual_profiles{};
    std::int64_t duration = 0;
    double tcp_tube = 0.0;
};

class CartesianTakeoverPlanner
{
public:
    static constexpr double DefaultCartesianTcpTubeLimit = 0.05;
    static constexpr std::int64_t MaxResidualCycles = 128;
    static constexpr std::int64_t MaxReplayCycles = MaxResidualCycles + 2;
    static constexpr std::size_t MaxCandidates = 12;
    static constexpr std::size_t PrevalidationSamples = 32; // 33 points: 0..32
    static constexpr double DynamicsTolerance = 1.0e-9;
    static constexpr double RelativeLimitTolerance = 1.0e-9;
    static constexpr double CertifiedHeadroomScale = 1.0 - 1.0e-8;
    static constexpr double MaxPlanCyclesDouble = 1.0e12;
    static constexpr double SoftLimitTolerance = 1.0e-9;
    static constexpr double StateZeroTolerance = 1.0e-12;
    static constexpr double ProjectionDenomFloor = 1.0e-12;

    // Compact K = 6 Pareto-knee template table locked strictly from the
    // Stage-5A offline 64-scenario training set-cover/Pareto sweep (reaches
    // 100% of the 1655-template oracle with K <= MaxCandidates = 12 and
    // AvgTube within 4e-5 of K=12, never tuned on holdout). Ordered with the
    // neutral aligned template first for tightest primary-key branch-and-bound
    // pruning (all templates still evaluated for strict D08 lexicographic order).
    static constexpr std::size_t DefaultTemplateCount = 6;
    static const std::array<CartesianTakeoverTemplate, DefaultTemplateCount> &default_templates()
    {
        static constexpr std::array<CartesianTakeoverTemplate, DefaultTemplateCount> kTemplates = {{
            // 0: Neutral-midpoint aligned fast path (adaptive base + full braking).
            {1.00, 1.00, 0.99, 1.00, 0.00, 1.00, false, true, 0},
            // 1: Full tangential zero-accel, gentle base accel + full braking, pre-brake seed.
            {1.00, 0.00, 0.99, 1.00, 0.15, 1.00, false, true, 2},
            // 2: Full tangential zero-accel, gentle base accel + full braking, damp seed.
            {1.00, 0.00, 0.99, 1.00, 0.15, 1.00, false, true, 1},
            // 3: Full tangential adaptive complement, damp seed.
            {1.00, 1.00, 0.94, 1.00, 0.00, 0.00, false, true, 1},
            // 4: Full tangential full base, pre-brake seed.
            {1.00, 1.00, 0.99, 1.00, 1.00, 0.00, false, true, 2},
            // 5: Full tangential adaptive complement, pre-brake seed.
            {1.00, 1.00, 0.99, 1.00, 0.00, 0.00, false, true, 2},
        }};
        return kTemplates;
    }

    static bool member_limits_valid(const MotionLimits &m)
    {
        return std::isfinite(m.max_velocity) && m.max_velocity > 0.0 &&
               std::isfinite(m.max_acceleration) && m.max_acceleration > 0.0 &&
               std::isfinite(m.max_deceleration) && m.max_deceleration > 0.0 &&
               std::isfinite(m.max_jerk) && m.max_jerk > 0.0 &&
               (!m.min_position_enabled || std::isfinite(m.min_position)) &&
               (!m.max_position_enabled || std::isfinite(m.max_position)) &&
               (!(m.min_position_enabled && m.max_position_enabled) ||
                m.min_position <= m.max_position);
    }

    static bool discrete_member_within_limits(const MotionLimits &ml,
                                              double vk,
                                              double ak,
                                              double jk)
    {
        const double v_tol = std::min(DynamicsTolerance, 1.0e-6 * ml.max_velocity);
        const double a_tol = std::min(DynamicsTolerance, 1.0e-6 * ml.max_acceleration);
        const double d_tol = std::min(DynamicsTolerance, 1.0e-6 * ml.max_deceleration);
        const double j_tol = std::min(DynamicsTolerance, 1.0e-6 * ml.max_jerk);
        return std::isfinite(vk) && std::isfinite(ak) && std::isfinite(jk) &&
               std::fabs(vk) <= ml.max_velocity + v_tol &&
               ak <= ml.max_acceleration + a_tol &&
               ak >= -ml.max_deceleration - d_tol &&
               std::fabs(jk) <= ml.max_jerk + j_tol;
    }

    static bool inside_soft_limits(const MotionLimits &m, double pos)
    {
        if(!std::isfinite(pos)) {
            return false;
        }
        if(m.min_position_enabled && pos < m.min_position - SoftLimitTolerance) {
            return false;
        }
        if(m.max_position_enabled && pos > m.max_position + SoftLimitTolerance) {
            return false;
        }
        return true;
    }

    static geom::Vec3 resolved_delta(geom::Vec3 unit_direction,
                                     double path_length,
                                     bool has_path_delta,
                                     geom::Vec3 path_delta)
    {
        if(has_path_delta) {
            return path_delta;
        }
        return geom::Vec3{
            unit_direction.x * path_length,
            unit_direction.y * path_length,
            unit_direction.z * path_length,
        };
    }

    // Shared bit-identical line point evaluation matching AxisGroup::cycle()
    // + AxisGroup::cartesian_point_at(): ratio = clamp(s / L, 0, 1),
    // point = start + delta * ratio.
    static geom::Vec3 eval_line_point(geom::Vec3 start_point,
                                      geom::Vec3 delta,
                                      double path_length,
                                      double s_position)
    {
        double ratio = (path_length > 0.0) ? (s_position / path_length) : 1.0;
        if(ratio < 0.0) ratio = 0.0;
        if(ratio > 1.0) ratio = 1.0;
        return geom::Vec3{
            start_point.x + delta.x * ratio,
            start_point.y + delta.y * ratio,
            start_point.z + delta.z * ratio,
        };
    }

    // 33-point base Cartesian line prevalidation matching AxisGroup's
    // prevalidate_cartesian_linear() budget (33 inverse() calls max). Checks
    // branch-continuous IK, singularity margin, and member soft limits along
    // [0, path_length] inclusive, optionally populating `grid_out`.
    static rt::ErrorCode prevalidate_base_line(
        const CartesianTakeoverInput &in,
        CartesianTakeoverCallCounts &calls,
        std::array<std::array<double, 3>, PrevalidationSamples + 1> *grid_out = nullptr)
    {
        if(in.kinematics == nullptr || in.joint_count < 2 || in.joint_count > 3 ||
           in.kinematics->joint_count() != in.joint_count ||
           !std::isfinite(in.path_length) || in.path_length <= StateZeroTolerance ||
           !std::isfinite(in.min_singularity_margin) || in.min_singularity_margin < 0.0) {
            return rt::ErrorCode::invalid_argument;
        }
        const geom::Vec3 delta =
            resolved_delta(in.unit_direction, in.path_length, in.has_path_delta, in.path_delta);
        if(!kin::detail::is_finite_vec3(in.start_point) || !kin::detail::is_finite_vec3(delta)) {
            return rt::ErrorCode::invalid_argument;
        }
        const std::size_t n = in.joint_count;
        double seed[3] = {in.start_joints[0], in.start_joints[1], in.start_joints[2]};
        double solved[3] = {};
        for(std::size_t step = 0; step <= PrevalidationSamples; ++step) {
            const double frac =
                static_cast<double>(step) / static_cast<double>(PrevalidationSamples);
            const double s = in.path_length * frac;
            const geom::Vec3 pt = eval_line_point(in.start_point, delta, in.path_length, s);
            ++calls.inverse;
            const rt::ErrorCode rc = in.kinematics->inverse(pt, seed, n, solved);
            if(rc != rt::ErrorCode::ok) {
                return rc;
            }
            const double margin = in.kinematics->singularity_margin(solved, n);
            if(!std::isfinite(margin) || margin < in.min_singularity_margin) {
                return rt::ErrorCode::infeasible;
            }
            for(std::size_t i = 0; i < n; ++i) {
                if(!inside_soft_limits(in.member_limits[i], solved[i])) {
                    return rt::ErrorCode::infeasible;
                }
                seed[i] = solved[i];
                if(grid_out != nullptr) {
                    (*grid_out)[step][i] = solved[i];
                }
            }
        }
        return rt::ErrorCode::ok;
    }

    // Exact Rolle-theorem extremum isolation on normalized u = x / T in [u_lo, u_hi].
    // Guarantees zero sampling blind spots for jerk (deg 2), accel (deg 3),
    // velocity (deg 4 via monotone bisection of a(u)=0), and position (deg 5
    // via monotone bisection of v(u)=0).
    struct SegmentExtrema
    {
        double p_min = 0.0;
        double p_max = 0.0;
        double v_abs_max = 0.0;
        double a_min = 0.0;
        double a_max = 0.0;
        double j_abs_max = 0.0;
    };

    static bool segment_exact_extrema_window(const otg::Segment1D &seg,
                                             double u_lo,
                                             double u_hi,
                                             bool compute_position_extrema,
                                             SegmentExtrema &out,
                                             const otg::Limits1D *limit_prune = nullptr)
    {
        const double T = static_cast<double>(seg.duration_cycles);
        if(!(T > 0.0) || !std::isfinite(T) || !std::isfinite(u_lo) || !std::isfinite(u_hi) ||
           u_lo < 0.0 || u_hi > 1.0 || u_lo > u_hi) {
            return false;
        }
        const double T2 = T * T;
        const double T3 = T2 * T;
        const double T4 = T2 * T2;
        const double T5 = T4 * T;
        const double d0 = seg.c0;
        const double d1 = seg.c1 * T;
        const double d2 = seg.c2 * T2;
        const double d3 = seg.c3 * T3;
        const double d4 = seg.c4 * T4;
        const double d5 = seg.c5 * T5;
        if(!std::isfinite(d0) || !std::isfinite(d1) || !std::isfinite(d2) ||
           !std::isfinite(d3) || !std::isfinite(d4) || !std::isfinite(d5)) {
            return false;
        }

        const double invT = 1.0 / T;
        const double invT2 = 1.0 / T2;
        const double invT3 = 1.0 / T3;

        auto eval_p = [&](double u) {
            return d0 + u * (d1 + u * (d2 + u * (d3 + u * (d4 + u * d5))));
        };
        auto eval_v_scaled = [&](double u) {
            return d1 + u * (2.0 * d2 + u * (3.0 * d3 + u * (4.0 * d4 + u * 5.0 * d5)));
        };
        auto eval_a_scaled = [&](double u) {
            return 2.0 * d2 + u * (6.0 * d3 + u * (12.0 * d4 + u * 20.0 * d5));
        };
        auto eval_j_scaled = [&](double u) {
            return 6.0 * d3 + u * (24.0 * d4 + u * 60.0 * d5);
        };

        auto insert_sorted = [](double *arr, std::size_t &cnt, std::size_t cap, double val) {
            if(!std::isfinite(val) || cnt >= cap) return;
            for(std::size_t i = 0; i < cnt; ++i) {
                if(std::fabs(arr[i] - val) <= 1.0e-15) return;
            }
            std::size_t pos = cnt;
            while(pos > 0 && arr[pos - 1] > val) {
                arr[pos] = arr[pos - 1];
                --pos;
            }
            arr[pos] = val;
            ++cnt;
        };

        // Exact 53-bit closed-form fast path for cubic constant-jerk segments
        // (d4 == 0 && d5 == 0): avoids all bisection loops while preserving full
        // subnormal-safe scale invariance via direct max-coefficient division.
        if(d4 == 0.0 && d5 == 0.0) {
            const double j_abs_max = std::fabs(6.0 * d3) * invT3;
            const double a_lo = (2.0 * d2 + 6.0 * d3 * u_lo) * invT2;
            const double a_hi = (2.0 * d2 + 6.0 * d3 * u_hi) * invT2;
            if(!std::isfinite(j_abs_max) || !std::isfinite(a_lo) || !std::isfinite(a_hi)) {
                return false;
            }
            const double a_min = a_lo < a_hi ? a_lo : a_hi;
            const double a_max = a_lo > a_hi ? a_lo : a_hi;

            double v_abs_max = std::max(std::fabs(eval_v_scaled(u_lo)),
                                        std::fabs(eval_v_scaled(u_hi))) * invT;
            if(d3 != 0.0) {
                const double ua = -d2 / (3.0 * d3);
                if(std::isfinite(ua) && ua > u_lo && ua < u_hi) {
                    const double va = std::fabs(eval_v_scaled(ua)) * invT;
                    if(va > v_abs_max) v_abs_max = va;
                }
            }
            if(!std::isfinite(v_abs_max)) return false;

            double p_min = 0.0;
            double p_max = 0.0;
            if(compute_position_extrema) {
                p_min = eval_p(u_lo);
                p_max = p_min;
                auto upd_p = [&](double u) -> bool {
                    const double pv = eval_p(u);
                    if(!std::isfinite(pv)) return false;
                    if(pv < p_min) p_min = pv;
                    if(pv > p_max) p_max = pv;
                    return true;
                };
                if(!std::isfinite(p_min) || !upd_p(u_hi)) return false;
                const double va = 3.0 * d3;
                const double vb = 2.0 * d2;
                const double vc = d1;
                const double vmax_c = std::max(std::fabs(va), std::max(std::fabs(vb), std::fabs(vc)));
                if(!std::isfinite(vmax_c)) return false;
                if(vmax_c > 0.0) {
                    const double nva = va / vmax_c;
                    const double nvb = vb / vmax_c;
                    const double nvc = vc / vmax_c;
                    if(!std::isfinite(nva) || !std::isfinite(nvb) || !std::isfinite(nvc)) {
                        return false;
                    }
                    if(std::fabs(nva) > 1.0e-15) {
                        const double disc = nvb * nvb - 4.0 * nva * nvc;
                        if(!std::isfinite(disc)) return false;
                        if(disc >= 0.0) {
                            const double sq = std::sqrt(disc);
                            const double q = -0.5 * (nvb + (nvb >= 0.0 ? sq : -sq));
                            double r1 = 0.0;
                            double r2 = 0.0;
                            if(std::fabs(q) > 0.0) {
                                r1 = q / nva;
                                r2 = nvc / q;
                            } else {
                                r1 = (-nvb - sq) / (2.0 * nva);
                                r2 = (-nvb + sq) / (2.0 * nva);
                            }
                            if(!std::isfinite(r1) || !std::isfinite(r2)) return false;
                            if(r1 > u_lo && r1 < u_hi && !upd_p(r1)) return false;
                            if(r2 > u_lo && r2 < u_hi && !upd_p(r2)) return false;
                        }
                    } else if(std::fabs(nvb) > 1.0e-15) {
                        const double r = -nvc / nvb;
                        if(!std::isfinite(r)) return false;
                        if(r > u_lo && r < u_hi && !upd_p(r)) return false;
                    }
                }
                if(u_lo == 0.0) {
                    if(!std::isfinite(seg.start.position)) return false;
                    if(seg.start.position < p_min) p_min = seg.start.position;
                    if(seg.start.position > p_max) p_max = seg.start.position;
                }
                if(u_hi == 1.0) {
                    if(!std::isfinite(seg.finish.position)) return false;
                    if(seg.finish.position < p_min) p_min = seg.finish.position;
                    if(seg.finish.position > p_max) p_max = seg.finish.position;
                }
            }
            out.p_min = p_min;
            out.p_max = p_max;
            out.v_abs_max = v_abs_max;
            out.a_min = a_min;
            out.a_max = a_max;
            out.j_abs_max = j_abs_max;
            return true;
        }

        const double prune_scale = 1.0 + RelativeLimitTolerance;
        const double prune_v = limit_prune != nullptr ? limit_prune->max_velocity * prune_scale : 0.0;
        const double prune_a = limit_prune != nullptr ? limit_prune->max_acceleration * prune_scale : 0.0;
        const double prune_d = limit_prune != nullptr ? limit_prune->max_deceleration * prune_scale : 0.0;
        const double prune_j = limit_prune != nullptr ? limit_prune->max_jerk * prune_scale : 0.0;

        // 1. Exact maximum of quadratic jerk j(u) on [u_lo, u_hi].
        double j_abs_max = std::max(std::fabs(eval_j_scaled(u_lo)),
                                    std::fabs(eval_j_scaled(u_hi))) * invT3;
        if(std::fabs(d5) > 0.0) {
            const double uv = -d4 / (5.0 * d5);
            if(std::isfinite(uv) && uv > u_lo && uv < u_hi) {
                const double jv = std::fabs(eval_j_scaled(uv)) * invT3;
                if(jv > j_abs_max) j_abs_max = jv;
            }
        }
        if(!std::isfinite(j_abs_max)) return false;
        if(limit_prune != nullptr && j_abs_max > prune_j) return false;

        // 2. Exact roots of quadratic j(u) = 0 inside (u_lo, u_hi) -> monotone breaks of a(u).
        double a_breaks[6] = {};
        std::size_t a_cnt = 0;
        insert_sorted(a_breaks, a_cnt, 6, u_lo);
        insert_sorted(a_breaks, a_cnt, 6, u_hi);
        const double qa = 60.0 * d5;
        const double qb = 24.0 * d4;
        const double qc = 6.0 * d3;
        const double q_max = std::max(std::fabs(qa), std::max(std::fabs(qb), std::fabs(qc)));
        if(!std::isfinite(q_max)) return false;
        if(q_max > 0.0) {
            // Direct division by max coefficient preserves subnormal accuracy
            // without 1/q_scale overflow across ALL IEEE-754 finite numbers.
            const double nqa = qa / q_max;
            const double nqb = qb / q_max;
            const double nqc = qc / q_max;
            if(!std::isfinite(nqa) || !std::isfinite(nqb) || !std::isfinite(nqc)) {
                return false;
            }
            if(std::fabs(nqa) > 1.0e-15) {
                const double disc = nqb * nqb - 4.0 * nqa * nqc;
                if(!std::isfinite(disc)) return false;
                if(disc >= 0.0) {
                    const double sq = std::sqrt(disc);
                    const double q = -0.5 * (nqb + (nqb >= 0.0 ? sq : -sq));
                    double r1 = 0.0;
                    double r2 = 0.0;
                    if(std::fabs(q) > 0.0) {
                        r1 = q / nqa;
                        r2 = nqc / q;
                    } else {
                        r1 = (-nqb - sq) / (2.0 * nqa);
                        r2 = (-nqb + sq) / (2.0 * nqa);
                    }
                    if(!std::isfinite(r1) || !std::isfinite(r2)) return false;
                    if(r1 > u_lo && r1 < u_hi) insert_sorted(a_breaks, a_cnt, 6, r1);
                    if(r2 > u_lo && r2 < u_hi) insert_sorted(a_breaks, a_cnt, 6, r2);
                }
            } else if(std::fabs(nqb) > 1.0e-15) {
                const double r = -nqc / nqb;
                if(!std::isfinite(r)) return false;
                if(r > u_lo && r < u_hi) insert_sorted(a_breaks, a_cnt, 6, r);
            }
        }

        double a_min = eval_a_scaled(a_breaks[0]) * invT2;
        double a_max = a_min;
        for(std::size_t i = 1; i < a_cnt; ++i) {
            const double av = eval_a_scaled(a_breaks[i]) * invT2;
            if(av < a_min) a_min = av;
            if(av > a_max) a_max = av;
        }
        if(!std::isfinite(a_min) || !std::isfinite(a_max)) return false;
        if(limit_prune != nullptr && (a_max > prune_a || a_min < -prune_d)) {
            return false;
        }

        // 3. Isolate ALL real roots of cubic a(u) = 0 on monotone sub-intervals
        //    [a_breaks[m], a_breaks[m+1]] -> monotone breaks of v(u).
        double v_breaks[10] = {};
        std::size_t v_cnt = 0;
        double v_abs_max = 0.0;
        for(std::size_t i = 0; i < a_cnt; ++i) {
            insert_sorted(v_breaks, v_cnt, 10, a_breaks[i]);
            if(limit_prune != nullptr) {
                const double vv = std::fabs(eval_v_scaled(a_breaks[i])) * invT;
                if(!std::isfinite(vv) || vv > prune_v) return false;
                if(vv > v_abs_max) v_abs_max = vv;
            }
        }
        for(std::size_t m = 0; m + 1 < a_cnt; ++m) {
            double lo = a_breaks[m];
            double hi = a_breaks[m + 1];
            double flo = eval_a_scaled(lo);
            double fhi = eval_a_scaled(hi);
            if((flo < 0.0 && fhi > 0.0) || (flo > 0.0 && fhi < 0.0)) {
                for(int it = 0; it < 48; ++it) {
                    const double mid = 0.5 * (lo + hi);
                    const double fmid = eval_a_scaled(mid);
                    if(fmid == 0.0) {
                        lo = mid;
                        hi = mid;
                        break;
                    }
                    if((flo < 0.0 && fmid <= 0.0) || (flo > 0.0 && fmid >= 0.0)) {
                        lo = mid;
                        flo = fmid;
                    } else {
                        hi = mid;
                    }
                }
                const double root = 0.5 * (lo + hi);
                insert_sorted(v_breaks, v_cnt, 10, root);
                if(limit_prune != nullptr) {
                    const double vv = std::fabs(eval_v_scaled(root)) * invT;
                    if(!std::isfinite(vv) || vv > prune_v) return false;
                    if(vv > v_abs_max) v_abs_max = vv;
                }
            }
        }

        if(limit_prune == nullptr) {
            for(std::size_t i = 0; i < v_cnt; ++i) {
                const double vv = std::fabs(eval_v_scaled(v_breaks[i])) * invT;
                if(!std::isfinite(vv)) return false;
                if(vv > v_abs_max) v_abs_max = vv;
            }
        }

        double p_min = 0.0;
        double p_max = 0.0;
        if(compute_position_extrema) {
            // 4. Isolate ALL real roots of quartic v(u) = 0 on monotone
            //    sub-intervals [v_breaks[m], v_breaks[m+1]].
            double p_pts[16] = {};
            std::size_t p_cnt = 0;
            for(std::size_t i = 0; i < v_cnt; ++i) {
                insert_sorted(p_pts, p_cnt, 16, v_breaks[i]);
            }
            for(std::size_t m = 0; m + 1 < v_cnt; ++m) {
                double lo = v_breaks[m];
                double hi = v_breaks[m + 1];
                double flo = eval_v_scaled(lo);
                double fhi = eval_v_scaled(hi);
                if((flo < 0.0 && fhi > 0.0) || (flo > 0.0 && fhi < 0.0)) {
                    for(int it = 0; it < 48; ++it) {
                        const double mid = 0.5 * (lo + hi);
                        const double fmid = eval_v_scaled(mid);
                        if((flo < 0.0 && fmid <= 0.0) || (flo > 0.0 && fmid >= 0.0)) {
                            lo = mid;
                            flo = fmid;
                        } else {
                            hi = mid;
                        }
                    }
                    insert_sorted(p_pts, p_cnt, 16, 0.5 * (lo + hi));
                }
            }
            p_min = eval_p(p_pts[0]);
            p_max = p_min;
            for(std::size_t i = 1; i < p_cnt; ++i) {
                const double pv = eval_p(p_pts[i]);
                if(!std::isfinite(pv)) return false;
                if(pv < p_min) p_min = pv;
                if(pv > p_max) p_max = pv;
            }
            if(u_lo == 0.0) {
                if(!std::isfinite(seg.start.position)) return false;
                if(seg.start.position < p_min) p_min = seg.start.position;
                if(seg.start.position > p_max) p_max = seg.start.position;
            }
            if(u_hi == 1.0) {
                if(!std::isfinite(seg.finish.position)) return false;
                if(seg.finish.position < p_min) p_min = seg.finish.position;
                if(seg.finish.position > p_max) p_max = seg.finish.position;
            }
        }

        out.p_min = p_min;
        out.p_max = p_max;
        out.v_abs_max = v_abs_max;
        out.a_min = a_min;
        out.a_max = a_max;
        out.j_abs_max = j_abs_max;
        return true;
    }

    // Verifies a 1D base scalar profile stays within [0, path_length] at every
    // segment endpoint and EVERY exact interior root of v(u) = 0 (cubic AND
    // quintic segments, zero sampling blind spots).
    static bool base_profile_within_bounds(const otg::Profile1D &profile, double path_length)
    {
        const double tol = RelativeLimitTolerance * path_length;
        const std::size_t n = profile.segment_count();
        if(n == 0 || !std::isfinite(path_length) || path_length <= 0.0) {
            return false;
        }
        for(std::size_t idx = 0; idx < n; ++idx) {
            const otg::Segment1D &seg = profile.segment(idx);
            if(seg.duration_cycles <= 0) {
                continue;
            }
            if(!std::isfinite(seg.start.position) || !std::isfinite(seg.finish.position) ||
               seg.start.position < -tol || seg.start.position > path_length + tol ||
               seg.finish.position < -tol || seg.finish.position > path_length + tol) {
                return false;
            }
            SegmentExtrema ext{};
            if(!segment_exact_extrema_window(seg, 0.0, 1.0, true, ext)) {
                return false;
            }
            if(ext.p_min < -tol || ext.p_max > path_length + tol) {
                return false;
            }
        }
        return true;
    }

    // Derives an exact convex-jerk-safe continuous t=0 member velocity and
    // acceleration seed from the discrete backward-difference odometer:
    //   a_seed = a_out + delta,  v_seed = v_out + 0.5*a_out + (1/3)*delta
    // For any delta in [-J, +J] and initial continuous jerk j0 in [-J, +J],
    // the first two discrete jerks are exact convex combinations
    //   j1 = (5/6)*delta + (1/6)*j0,  j2 = (1/6)*delta + (5/6)*j0,
    // both strictly inside [-J, +J]. Minimal viability clamping also prevents
    // fictitious velocity-limit overshoot near accel->cruise transitions and
    // spurious sign flips near decel->stop transitions.
    static void compute_seed_state(const CartesianTakeoverInput &in,
                                   int seed_mode,
                                   double v_seed[3],
                                   double a_seed[3])
    {
        const std::size_t n = in.joint_count;
        for(std::size_t i = 0; i < n; ++i) {
            if(in.has_continuous_seed && seed_mode == 0) {
                v_seed[i] = in.continuous_velocity[i];
                a_seed[i] = in.continuous_acceleration[i];
                continue;
            }
            const double v_out = in.captured_velocity[i];
            const double a_out = in.captured_acceleration[i];
            if(seed_mode == 3) {
                v_seed[i] = v_out;
                a_seed[i] = a_out;
                continue;
            }
            const double V = in.member_limits[i].max_velocity;
            const double A = in.member_limits[i].max_acceleration;
            const double D = in.member_limits[i].max_deceleration;
            const double J = in.member_limits[i].max_jerk;
            const double max_delta = 0.98 * J;

            double delta = 0.0;
            if(seed_mode == 1) {
                // Pull a_seed toward 0 by up to max_delta.
                if(a_out > 0.0) {
                    delta = -std::min(a_out, max_delta);
                } else if(a_out < 0.0) {
                    delta = std::min(-a_out, max_delta);
                }
            } else if(seed_mode == 2) {
                // Pre-brake against v_out using admissible past-jerk slack.
                if(v_out > StateZeroTolerance) {
                    delta = -max_delta;
                } else if(v_out < -StateZeroTolerance) {
                    delta = max_delta;
                } else if(a_out > 0.0) {
                    delta = -std::min(a_out, max_delta);
                } else if(a_out < 0.0) {
                    delta = std::min(-a_out, max_delta);
                }
            }

            // Clamp delta to respect acceleration limits [-D, +A].
            double d_lo = std::max(-max_delta, -D - a_out);
            double d_hi = std::min(max_delta, A - a_out);
            if(d_lo > d_hi) {
                d_lo = -max_delta;
                d_hi = max_delta;
            }
            if(delta < d_lo) delta = d_lo;
            if(delta > d_hi) delta = d_hi;

            auto peak_pos_vel = [&](double d) {
                const double as = a_out + d;
                const double vs = v_out + 0.5 * a_out + d / 3.0;
                return as > 0.0 ? (vs + (as * as) / (2.0 * J)) : vs;
            };
            auto peak_neg_vel = [&](double d) {
                const double as = a_out + d;
                const double vs = v_out + 0.5 * a_out + d / 3.0;
                return as < 0.0 ? (vs - (as * as) / (2.0 * J)) : vs;
            };

            // Prevent fictitious +V overshoot during accel->cruise ramp-down.
            if(peak_pos_vel(delta) > V) {
                if(peak_pos_vel(d_lo) <= V) {
                    double lo = d_lo, hi = delta;
                    for(int it = 0; it < 12; ++it) {
                        const double mid = 0.5 * (lo + hi);
                        if(peak_pos_vel(mid) <= V) lo = mid;
                        else hi = mid;
                    }
                    delta = lo;
                } else {
                    delta = d_lo;
                }
            }
            // Prevent fictitious -V overshoot during decel->neg-cruise ramp-up.
            if(peak_neg_vel(delta) < -V) {
                if(peak_neg_vel(d_hi) >= -V) {
                    double lo = delta, hi = d_hi;
                    for(int it = 0; it < 12; ++it) {
                        const double mid = 0.5 * (lo + hi);
                        if(peak_neg_vel(mid) >= -V) hi = mid;
                        else lo = mid;
                    }
                    delta = hi;
                } else {
                    delta = d_hi;
                }
            }
            // Prevent spurious zero-crossing during decel->stop in neutral/damp modes.
            if(seed_mode != 2) {
                if(v_out > StateZeroTolerance && peak_neg_vel(delta) < 0.0 &&
                   peak_neg_vel(d_hi) >= 0.0) {
                    double lo = delta, hi = d_hi;
                    for(int it = 0; it < 12; ++it) {
                        const double mid = 0.5 * (lo + hi);
                        if(peak_neg_vel(mid) >= 0.0) hi = mid;
                        else lo = mid;
                    }
                    delta = hi;
                } else if(v_out < -StateZeroTolerance && peak_pos_vel(delta) > 0.0 &&
                          peak_pos_vel(d_lo) <= 0.0) {
                    double lo = d_lo, hi = delta;
                    for(int it = 0; it < 12; ++it) {
                        const double mid = 0.5 * (lo + hi);
                        if(peak_pos_vel(mid) <= 0.0) lo = mid;
                        else hi = mid;
                    }
                    delta = lo;
                }
            }

            double as = a_out + delta;
            double vs = v_out + 0.5 * a_out + delta / 3.0;
            if(vs > V) { vs = V; if(as > 0.0) as = 0.0; }
            if(vs < -V) { vs = -V; if(as < 0.0) as = 0.0; }
            if(as > A) as = A;
            if(as < -D) as = -D;
            v_seed[i] = vs;
            a_seed[i] = as;
        }
    }

    // Exact Rolle-theorem limit check for a single Segment1D over [0, T].
    // Isolates all real extrema of jerk (deg 2), accel (deg 3 via j=0 roots),
    // and velocity (deg 4 via monotone bisection of a=0 roots) on normalized
    // u = x / T in [0, 1] with zero sampling blind spots.
    static bool quintic_within_limits_fast(const otg::Segment1D &seg,
                                           const otg::Limits1D &lim)
    {
        SegmentExtrema ext{};
        if(!segment_exact_extrema_window(seg, 0.0, 1.0, false, ext, &lim)) {
            return false;
        }
        const double scale = 1.0 + RelativeLimitTolerance;
        return ext.j_abs_max <= lim.max_jerk * scale &&
               ext.a_max <= lim.max_acceleration * scale &&
               ext.a_min >= -lim.max_deceleration * scale &&
               ext.v_abs_max <= lim.max_velocity * scale;
    }

    // Fast estimate of peak |position| of a Profile1D returning to 0, used to
    // prefer minimum-excursion residual decay profiles over shorter-duration
    // but higher-overshoot shapes.
    static double profile_peak_abs_position(const otg::Profile1D &p)
    {
        double peak = 0.0;
        const std::size_t n = p.segment_count();
        for(std::size_t idx = 0; idx < n; ++idx) {
            const otg::Segment1D &seg = p.segment(idx);
            const double p0 = std::fabs(seg.start.position);
            const double p1 = std::fabs(seg.finish.position);
            if(p0 > peak) peak = p0;
            if(p1 > peak) peak = p1;
            const std::int64_t T = seg.duration_cycles;
            if(T > 1) {
                for(int s = 1; s <= 4; ++s) {
                    const std::int64_t c = (T * s) / 5;
                    const double ps = std::fabs(otg::sample_segment(seg, c).position);
                    if(ps > peak) peak = ps;
                }
            }
        }
        return peak;
    }

    // Fast bounded-WCET 1D OTG planner for CartesianTakeoverPlanner (planning
    // domain only, zero heap). Reuses otg::detail::build_multiphase with a
    // 44-bit cruise bisection and an O(1) closed-form quintic check, avoiding
    // otg::plan_time_optimal's unconditional 5-strategy + 80-attempt plan()
    // overhead while staying 100% compatible with otg::Profile1D.
    static rt::Result<otg::Profile1D> plan_fast_1d(
        otg::State1D from,
        double target_position,
        const otg::Limits1D &limits,
        std::int64_t max_cycles_cap = 0)
    {
        const otg::Target1D to{target_position, 0.0, 0.0};
        if(!otg::is_finite(from) || !std::isfinite(target_position) || !otg::is_finite(limits) ||
           limits.max_velocity <= 0.0 || limits.max_acceleration <= 0.0 ||
           limits.max_deceleration <= 0.0 || limits.max_jerk <= 0.0) {
            return rt::Result<otg::Profile1D>::failure(rt::ErrorCode::invalid_argument);
        }
        if(from.acceleration > limits.max_acceleration ||
           from.acceleration < -limits.max_deceleration) {
            return rt::Result<otg::Profile1D>::failure(rt::ErrorCode::infeasible);
        }

        const bool is_residual_return = (from.position == 0.0 && target_position == 0.0);

        otg::State1D state = from;
        double zero_cycles = 0.0;
        if(from.acceleration != 0.0) {
            zero_cycles = std::ceil(std::fabs(from.acceleration) / limits.max_jerk);
            if(!std::isfinite(zero_cycles) || zero_cycles < 0.0 ||
               zero_cycles > MaxPlanCyclesDouble) {
                return rt::Result<otg::Profile1D>::failure(rt::ErrorCode::infeasible);
            }
            state.velocity = from.velocity + 0.5 * from.acceleration * zero_cycles;
            state.position = from.position + from.velocity * zero_cycles +
                             from.acceleration * zero_cycles * zero_cycles / 3.0;
            state.acceleration = 0.0;
            if(!otg::is_finite(state)) {
                return rt::Result<otg::Profile1D>::failure(rt::ErrorCode::infeasible);
            }
        }

        const double distance = target_position - state.position;
        const double v0 = state.velocity;
        const double vt = 0.0;

        double cruise_velocity = 0.0;
        double cruise_duration = 0.0;
        const double d_at_vmax = otg::detail::ramp_chain_distance(v0, limits.max_velocity, vt, limits);
        const double d_at_vmin = otg::detail::ramp_chain_distance(v0, -limits.max_velocity, vt, limits);
        if(d_at_vmax <= distance) {
            cruise_velocity = limits.max_velocity;
            cruise_duration = (distance - d_at_vmax) / limits.max_velocity;
        } else if(d_at_vmin >= distance) {
            cruise_velocity = -limits.max_velocity;
            cruise_duration = (distance - d_at_vmin) / (-limits.max_velocity);
        } else {
            const double d_direct = otg::detail::ramp_between(v0, vt, limits).distance;
            double low = -limits.max_velocity;
            double high = limits.max_velocity;
            if(distance >= d_direct) {
                const double branch_low = v0 > 0.0 ? v0 : 0.0;
                if(branch_low <= limits.max_velocity &&
                   otg::detail::ramp_chain_distance(v0, branch_low, vt, limits) <= distance) {
                    low = branch_low;
                }
            } else {
                const double branch_high = v0 < 0.0 ? v0 : 0.0;
                if(branch_high >= -limits.max_velocity &&
                   otg::detail::ramp_chain_distance(v0, branch_high, vt, limits) >= distance) {
                    high = branch_high;
                }
            }
            for(int it = 0; it < 44; ++it) {
                const double mid = 0.5 * (low + high);
                if(otg::detail::ramp_chain_distance(v0, mid, vt, limits) < distance) {
                    low = mid;
                } else {
                    high = mid;
                }
            }
            cruise_velocity = 0.5 * (low + high);
            cruise_duration = 0.0;
        }

        const double r1_dur = otg::detail::ramp_between(v0, cruise_velocity, limits).duration;
        const double r2_dur = otg::detail::ramp_between(cruise_velocity, vt, limits).duration;
        const double est = zero_cycles + cruise_duration + r1_dur + r2_dur;
        if(!std::isfinite(cruise_duration) || cruise_duration < 0.0 ||
           cruise_duration > MaxPlanCyclesDouble ||
           !std::isfinite(r1_dur) || r1_dur < 0.0 || r1_dur > MaxPlanCyclesDouble ||
           !std::isfinite(r2_dur) || r2_dur < 0.0 || r2_dur > MaxPlanCyclesDouble ||
           !std::isfinite(est) || est < 0.0 || est > MaxPlanCyclesDouble) {
            return rt::Result<otg::Profile1D>::failure(rt::ErrorCode::infeasible);
        }
        if(max_cycles_cap > 0 && est > static_cast<double>(max_cycles_cap) + 6.0) {
            return rt::Result<otg::Profile1D>::failure(rt::ErrorCode::infeasible);
        }

        otg::Profile1D best{};
        bool have_best = false;
        double best_peak = 0.0;
        auto consider = [&](const rt::Result<otg::Profile1D> &r) {
            if(!r) return;
            const std::int64_t dur = r.value().duration_cycles();
            if(dur < 1 || (max_cycles_cap > 0 && dur > max_cycles_cap)) return;
            if(is_residual_return && dur < 2) return;
            if(!is_residual_return && have_best && dur >= best.duration_cycles()) return;
            if(!is_residual_return && from.position == 0.0 && target_position > 0.0 &&
               !base_profile_within_bounds(r.value(), target_position)) {
                return;
            }
            // Guard against otg::within_limits()'s duration==1 integer-tick sampling
            // blind spot: verify any 1-cycle segment analytically on [0, 1].
            const std::size_t seg_count = r.value().segment_count();
            for(std::size_t idx = 0; idx < seg_count; ++idx) {
                const otg::Segment1D &seg = r.value().segment(idx);
                if(seg.duration_cycles == 1 && !quintic_within_limits_fast(seg, limits)) {
                    return;
                }
            }
            if(is_residual_return) {
                const double pk = profile_peak_abs_position(r.value());
                if(!have_best || pk < best_peak - 1.0e-12 ||
                   (std::fabs(pk - best_peak) <= 1.0e-12 && dur < best.duration_cycles())) {
                    best = r.value();
                    best_peak = pk;
                    have_best = true;
                }
            } else if(!have_best || dur < best.duration_cycles()) {
                best = r.value();
                have_best = true;
            }
        };

        // Compare fast closed-form direct quintic probe (~0.2 us) against
        // exact multiphase construction (~2.5 us). Direct quintic preserves
        // active braking accelerations without build_multiphase's zeroing ramp,
        // while exact multiphase gives minimal bang-bang excursion when a0 == 0
        // or long cruises dominate.
        {
            const double q_est_raw = est - (is_residual_return ? 2.0 * zero_cycles : 0.0);
            std::int64_t q_start =
                (std::isfinite(q_est_raw) && q_est_raw >= 2.0 && q_est_raw <= MaxPlanCyclesDouble)
                    ? static_cast<std::int64_t>(std::floor(q_est_raw))
                    : 2;
            if(q_start < 2) q_start = 2;
            const bool fwd = !is_residual_return && from.velocity >= 0.0 && target_position > from.position;
            const bool bwd = !is_residual_return && from.velocity <= 0.0 && target_position < from.position;
            const double v_shape_tol = RelativeLimitTolerance * limits.max_velocity;
            for(int a = 0; a < 8; ++a) {
                const std::int64_t cyc = q_start + a;
                if(max_cycles_cap > 0 && cyc > max_cycles_cap) break;
                const otg::Segment1D seg = otg::make_quintic_segment(from, to, cyc);
                if(!quintic_within_limits_fast(seg, limits)) continue;
                bool shape_ok = true;
                if(fwd || bwd) {
                    for(int s = 1; s < 16; ++s) {
                        const double u = static_cast<double>(s) / 16.0;
                        const double x = static_cast<double>(cyc) * u;
                        const double vx =
                            seg.c1 + x * (2.0 * seg.c2 + x * (3.0 * seg.c3 +
                            x * (4.0 * seg.c4 + 5.0 * seg.c5 * x)));
                        if((fwd && vx < -v_shape_tol) || (bwd && vx > v_shape_tol)) {
                            shape_ok = false;
                            break;
                        }
                    }
                }
                if(shape_ok) {
                    otg::Profile1D p{};
                    if(p.add_segment(seg) == rt::ErrorCode::ok) {
                        consider(rt::Result<otg::Profile1D>::success(p));
                        break;
                    }
                }
            }
        }
        // For base moves (!is_residual_return), RampRounding::floored ALWAYS
        // runs first because flooring ramp durations undershoots L and avoids
        // s > L overshoot (whereas RampRounding::exact ceils durations and can
        // overshoot L). For residual returns, compare the fast direct quintic
        // (preserves active braking a0) against floored multiphase (minimal
        // bang-bang excursion when a0 == 0) by smallest peak excursion.
        if(!have_best ||
           is_residual_return ||
           best.duration_cycles() > static_cast<std::int64_t>(std::ceil(est)) + 2) {
            consider(otg::detail::build_multiphase(
                from, to, limits, cruise_velocity, cruise_duration,
                otg::detail::RampRounding::floored));
            if(!have_best ||
               (!is_residual_return &&
                best.duration_cycles() > static_cast<std::int64_t>(std::ceil(est)) + 16)) {
                consider(otg::detail::build_multiphase(
                    from, to, limits, cruise_velocity, cruise_duration,
                    otg::detail::RampRounding::exact));
                if(cruise_duration > 1.0 &&
                   (!have_best ||
                    (!is_residual_return &&
                     best.duration_cycles() > static_cast<std::int64_t>(std::ceil(est)) + 16))) {
                    const double trimmed = cruise_duration > 2.0 ? (cruise_duration - 2.0) : 0.0;
                    consider(otg::detail::build_multiphase(
                        from, to, limits, cruise_velocity, trimmed,
                        otg::detail::RampRounding::exact));
                }
            }
        }

        if(!have_best) {
            return rt::Result<otg::Profile1D>::failure(rt::ErrorCode::infeasible);
        }
        return rt::Result<otg::Profile1D>::success(best);
    }

    struct ResidualCacheEntry
    {
        double rv = 0.0;
        double ra = 0.0;
        double lim_v = 0.0;
        double lim_a = 0.0;
        double lim_d = 0.0;
        double lim_j = 0.0;
        bool ok = false;
        otg::Profile1D profile{};
    };

    struct ResidualCache
    {
        static constexpr std::size_t Capacity = 36; // <= 12 templates * 3 axes
        std::array<ResidualCacheEntry, Capacity> entries{};
        std::size_t count = 0;

        bool lookup(double rv, double ra, const otg::Limits1D &lim,
                    bool &ok_out, otg::Profile1D &prof_out) const
        {
            for(std::size_t i = 0; i < count; ++i) {
                const ResidualCacheEntry &e = entries[i];
                if(e.rv == rv && e.ra == ra &&
                   e.lim_v == lim.max_velocity &&
                   e.lim_a == lim.max_acceleration &&
                   e.lim_d == lim.max_deceleration &&
                   e.lim_j == lim.max_jerk) {
                    ok_out = e.ok;
                    if(e.ok) prof_out = e.profile;
                    return true;
                }
            }
            return false;
        }

        void store(double rv, double ra, const otg::Limits1D &lim,
                   bool ok, const otg::Profile1D &prof)
        {
            if(count >= Capacity) return;
            ResidualCacheEntry &e = entries[count++];
            e.rv = rv;
            e.ra = ra;
            e.lim_v = lim.max_velocity;
            e.lim_a = lim.max_acceleration;
            e.lim_d = lim.max_deceleration;
            e.lim_j = lim.max_jerk;
            e.ok = ok;
            if(ok) e.profile = prof;
        }
    };

    // Global path-wide joint derivative envelope over s in [0, path_length].
    // `certified == true` ONLY when the companion supplies mathematically proven
    // interval upper bounds via TranslationPathDifferential::line_derivative_bounds().
    // Uncertified plugins (default `unsupported`) are restricted to full
    // tick-by-tick replay (base_dur + 2 <= MaxReplayCycles) and NEVER extrapolated.
    struct BasePathEnvelope
    {
        std::array<std::array<double, 3>, PrevalidationSamples + 1> q_grid{};
        double qs_pos[3] = {};
        double qs_neg[3] = {};
        double qs_abs[3] = {};
        double qss_abs[3] = {};
        double qsss_abs[3] = {};
        bool certified = false;
        bool has_grid = false;
    };

    static rt::ErrorCode compute_base_path_envelope(const CartesianTakeoverInput &in,
                                                    const double q_s_0[3],
                                                    const double q_ss_0[3],
                                                    BasePathEnvelope &env)
    {
        env = BasePathEnvelope{};
        const std::size_t n = in.joint_count;
        const double L = in.path_length;
        if(n < 2 || n > 3 || !(L > StateZeroTolerance)) {
            return rt::ErrorCode::invalid_argument;
        }

        if(in.has_prevalidated_grid) {
            env.q_grid = in.prevalidated_grid;
            env.has_grid = true;
            for(std::size_t m = 0; m <= PrevalidationSamples; ++m) {
                for(std::size_t i = 0; i < n; ++i) {
                    if(!std::isfinite(env.q_grid[m][i]) ||
                       !inside_soft_limits(in.member_limits[i], env.q_grid[m][i])) {
                        return rt::ErrorCode::infeasible;
                    }
                }
            }
        }

        auto seed_from_start = [&]() {
            for(std::size_t i = 0; i < n; ++i) {
                const double v = q_s_0[i];
                const double av = std::fabs(v);
                env.qs_pos[i] = v > 0.0 ? v : 0.0;
                env.qs_neg[i] = v < 0.0 ? -v : 0.0;
                env.qs_abs[i] = av;
                env.qss_abs[i] = std::fabs(q_ss_0[i]);
                env.qsss_abs[i] = 0.0;
            }
        };

        kin::LineDerivativeBounds cert{};
        const rt::ErrorCode brc = in.differential->line_derivative_bounds(
            in.start_point, in.unit_direction, L, in.start_joints.data(), n, cert);
        if(brc == rt::ErrorCode::unsupported) {
            // Uncertified plugin: seed initial mapping from exact s = 0 derivatives
            // only; long tails (base_dur + 2 > MaxReplayCycles) will be rejected.
            seed_from_start();
            env.certified = false;
            return rt::ErrorCode::ok;
        }
        if(brc != rt::ErrorCode::ok) {
            return brc;
        }

        if(!std::isfinite(cert.min_singularity_margin) ||
           cert.min_singularity_margin < in.min_singularity_margin) {
            return rt::ErrorCode::infeasible;
        }

        const double ds = L / static_cast<double>(PrevalidationSamples);
        for(std::size_t i = 0; i < n; ++i) {
            if(!std::isfinite(cert.qs_pos[i]) || cert.qs_pos[i] < 0.0 ||
               !std::isfinite(cert.qs_neg[i]) || cert.qs_neg[i] < 0.0 ||
               !std::isfinite(cert.qs_abs[i]) || cert.qs_abs[i] < 0.0 ||
               !std::isfinite(cert.qss_abs[i]) || cert.qss_abs[i] < 0.0 ||
               !std::isfinite(cert.qsss_abs[i]) || cert.qsss_abs[i] < 0.0) {
                return rt::ErrorCode::invalid_argument;
            }
            // Consistency check against exact analytical s = 0 derivatives.
            const double qs0_pos = q_s_0[i] > 0.0 ? q_s_0[i] : 0.0;
            const double qs0_neg = q_s_0[i] < 0.0 ? -q_s_0[i] : 0.0;
            const double qs0_abs = std::fabs(q_s_0[i]);
            const double qss0_abs = std::fabs(q_ss_0[i]);
            const double qs_cons_tol = RelativeLimitTolerance * qs0_abs + 1.0e-15;
            const double qss_cons_tol = RelativeLimitTolerance * qss0_abs + 1.0e-15;
            if(cert.qs_pos[i] + qs_cons_tol < qs0_pos ||
               cert.qs_neg[i] + qs_cons_tol < qs0_neg ||
               cert.qs_abs[i] + qs_cons_tol < qs0_abs ||
               cert.qss_abs[i] + qss_cons_tol < qss0_abs) {
                return rt::ErrorCode::infeasible;
            }
            env.qs_pos[i] = std::max(cert.qs_pos[i], qs0_pos);
            env.qs_neg[i] = std::max(cert.qs_neg[i], qs0_neg);
            env.qs_abs[i] = std::max(std::max(cert.qs_abs[i], qs0_abs),
                                     std::max(env.qs_pos[i], env.qs_neg[i]));
            env.qss_abs[i] = std::max(cert.qss_abs[i], qss0_abs);
            env.qsss_abs[i] = cert.qsss_abs[i];

            // Rigorous global soft-limit containment check over all s in [0, L].
            bool have_range = false;
            double q_lo = 0.0;
            double q_hi = 0.0;
            if(cert.has_joint_range) {
                if(!std::isfinite(cert.q_min[i]) || !std::isfinite(cert.q_max[i]) ||
                   cert.q_min[i] > cert.q_max[i]) {
                    return rt::ErrorCode::invalid_argument;
                }
                q_lo = cert.q_min[i];
                q_hi = cert.q_max[i];
                have_range = true;
            }
            if(env.has_grid) {
                // Exact linear-interpolation remainder / MVT superset over 32 subintervals:
                //   |q(s) - P_1(s)| <= min((1/8)*Q2*ds^2, (1/2)*Q1*ds).
                const double pad_mvt = 0.5 * env.qs_abs[i] * ds;
                const double pad_curv = 0.125 * env.qss_abs[i] * ds * ds;
                const double pad = std::min(pad_mvt, pad_curv);
                double g_lo = env.q_grid[0][i];
                double g_hi = env.q_grid[0][i];
                for(std::size_t m = 1; m <= PrevalidationSamples; ++m) {
                    if(env.q_grid[m][i] < g_lo) g_lo = env.q_grid[m][i];
                    if(env.q_grid[m][i] > g_hi) g_hi = env.q_grid[m][i];
                }
                const double grid_lo = g_lo - pad;
                const double grid_hi = g_hi + pad;
                if(have_range) {
                    // Intersection of two proven supersets is still a proven superset.
                    if(grid_lo > q_lo) q_lo = grid_lo;
                    if(grid_hi < q_hi) q_hi = grid_hi;
                } else {
                    q_lo = grid_lo;
                    q_hi = grid_hi;
                    have_range = true;
                }
            }
            if(!have_range || q_lo > q_hi + SoftLimitTolerance ||
               !inside_soft_limits(in.member_limits[i], q_lo) ||
               !inside_soft_limits(in.member_limits[i], q_hi)) {
                return rt::ErrorCode::infeasible;
            }
        }
        env.certified = true;
        return rt::ErrorCode::ok;
    }

    // Computes conservative path-wide scalar base limits from command limits,
    // member MotionLimits, and the path-wide joint derivative envelope so that
    // EVERY base trajectory planned within `eff_out` satisfies the continuous
    // (and via Peano Kernel Theorem, discrete) chain-rule bounds over [0, L].
    // Uses exact `> 0.0` derivative guards (never drops tiny nonzero Q1/Q2/Q3)
    // and verifies all chain-rule product inequalities directly before returning.
    static bool compute_global_base_limits(const otg::Limits1D &cmd_limits,
                                           const BasePathEnvelope &env,
                                           const std::array<MotionLimits, 3> &member_limits,
                                           std::size_t n,
                                           otg::Limits1D &eff_out)
    {
        eff_out = cmd_limits;
        if(!otg::is_finite(eff_out) ||
           eff_out.max_velocity <= 0.0 || eff_out.max_acceleration <= 0.0 ||
           eff_out.max_deceleration <= 0.0 || eff_out.max_jerk <= 0.0) {
            return false;
        }
        // 1. Velocity cap from Q1, Q2 centripetal, and Q3 jerk terms (ALL > 0.0).
        for(std::size_t i = 0; i < n; ++i) {
            const double vi = member_limits[i].max_velocity;
            const double ai = member_limits[i].max_acceleration;
            const double di = member_limits[i].max_deceleration;
            const double ji = member_limits[i].max_jerk;
            const double abar = std::min(ai, di);
            if(env.qs_abs[i] > 0.0) {
                const double v_cap = vi / env.qs_abs[i];
                if(std::isfinite(v_cap) && v_cap < eff_out.max_velocity) {
                    eff_out.max_velocity = v_cap;
                }
            }
            if(env.qss_abs[i] > 0.0) {
                const double v_cent = std::sqrt((0.55 * abar) / env.qss_abs[i]);
                if(std::isfinite(v_cent) && v_cent < eff_out.max_velocity) {
                    eff_out.max_velocity = v_cent;
                }
            }
            if(env.qsss_abs[i] > 0.0) {
                const double v_j3 = std::cbrt((0.45 * ji) / env.qsss_abs[i]);
                if(std::isfinite(v_j3) && v_j3 < eff_out.max_velocity) {
                    eff_out.max_velocity = v_j3;
                }
            }
        }
        if(!std::isfinite(eff_out.max_velocity) || !(eff_out.max_velocity > 0.0)) {
            return false;
        }

        // 2. Signed acceleration / deceleration cap leaving centripetal headroom.
        const double v_lim = eff_out.max_velocity;
        for(std::size_t i = 0; i < n; ++i) {
            const double ai = member_limits[i].max_acceleration;
            const double di = member_limits[i].max_deceleration;
            const double ji = member_limits[i].max_jerk;
            const double cent = env.qss_abs[i] * v_lim * v_lim;
            if(!std::isfinite(cent)) {
                return false;
            }
            const double a_rem_pos = ai - cent;
            const double a_rem_neg = di - cent;
            if(!(a_rem_pos > 0.0) || !(a_rem_neg > 0.0)) {
                return false;
            }
            if(env.qs_pos[i] > 0.0) {
                const double ac = a_rem_pos / env.qs_pos[i];
                const double dc = a_rem_neg / env.qs_pos[i];
                if(std::isfinite(ac) && ac < eff_out.max_acceleration) eff_out.max_acceleration = ac;
                if(std::isfinite(dc) && dc < eff_out.max_deceleration) eff_out.max_deceleration = dc;
            }
            if(env.qs_neg[i] > 0.0) {
                const double ac = a_rem_neg / env.qs_neg[i];
                const double dc = a_rem_pos / env.qs_neg[i];
                if(std::isfinite(ac) && ac < eff_out.max_acceleration) eff_out.max_acceleration = ac;
                if(std::isfinite(dc) && dc < eff_out.max_deceleration) eff_out.max_deceleration = dc;
            }
            const double j_vel_term = env.qsss_abs[i] * v_lim * v_lim * v_lim;
            if(!std::isfinite(j_vel_term)) {
                return false;
            }
            const double j_avail = ji - j_vel_term;
            if(!(j_avail > 0.0)) {
                return false;
            }
            if(env.qss_abs[i] > 0.0) {
                const double denom_ja = 3.0 * env.qss_abs[i] * v_lim;
                if(std::isfinite(denom_ja) && denom_ja > 0.0) {
                    const double a_by_j = (0.50 * j_avail) / denom_ja;
                    if(std::isfinite(a_by_j) && a_by_j < eff_out.max_acceleration) {
                        eff_out.max_acceleration = a_by_j;
                    }
                    if(std::isfinite(a_by_j) && a_by_j < eff_out.max_deceleration) {
                        eff_out.max_deceleration = a_by_j;
                    }
                }
            }
        }
        if(!std::isfinite(eff_out.max_acceleration) || !(eff_out.max_acceleration > 0.0) ||
           !std::isfinite(eff_out.max_deceleration) || !(eff_out.max_deceleration > 0.0)) {
            return false;
        }

        // 3. Jerk cap leaving 3*q_ss*v*a and q_sss*v^3 headroom.
        const double a_peak = std::max(eff_out.max_acceleration, eff_out.max_deceleration);
        for(std::size_t i = 0; i < n; ++i) {
            const double ji = member_limits[i].max_jerk;
            const double j_rem =
                ji - 3.0 * env.qss_abs[i] * v_lim * a_peak -
                env.qsss_abs[i] * v_lim * v_lim * v_lim;
            if(!std::isfinite(j_rem) || !(j_rem > 0.0)) {
                return false;
            }
            if(env.qs_abs[i] > 0.0) {
                const double jc = j_rem / env.qs_abs[i];
                if(std::isfinite(jc) && jc < eff_out.max_jerk) {
                    eff_out.max_jerk = jc;
                }
            }
        }
        if(!std::isfinite(eff_out.max_jerk) || !(eff_out.max_jerk > 0.0)) {
            return false;
        }

        // 4. Apply CertifiedHeadroomScale (1 - 1e-8) and directly verify EVERY
        //    chain-rule product inequality against member MotionLimits at the
        //    Rolle-verified upper envelope (1 + 1e-9) so certified profiles are
        //    strictly within member limits at ALL scales without slack leakage.
        eff_out.max_velocity *= CertifiedHeadroomScale;
        eff_out.max_acceleration *= CertifiedHeadroomScale;
        eff_out.max_deceleration *= CertifiedHeadroomScale;
        eff_out.max_jerk *= CertifiedHeadroomScale;
        if(!otg::is_finite(eff_out) ||
           !(eff_out.max_velocity > 0.0) || !(eff_out.max_acceleration > 0.0) ||
           !(eff_out.max_deceleration > 0.0) || !(eff_out.max_jerk > 0.0)) {
            return false;
        }
        const double rscale = 1.0 + RelativeLimitTolerance;
        const double V = eff_out.max_velocity * rscale;
        const double A = eff_out.max_acceleration * rscale;
        const double D = eff_out.max_deceleration * rscale;
        const double J = eff_out.max_jerk * rscale;
        const double Apk = std::max(A, D);
        for(std::size_t i = 0; i < n; ++i) {
            const MotionLimits &ml = member_limits[i];
            const double v_chk = env.qs_abs[i] * V;
            const double cent_chk = env.qss_abs[i] * V * V;
            const double apos_chk =
                std::max(env.qs_pos[i] * A, env.qs_neg[i] * D) + cent_chk;
            const double aneg_chk =
                std::max(env.qs_pos[i] * D, env.qs_neg[i] * A) + cent_chk;
            const double j_chk =
                env.qs_abs[i] * J + 3.0 * env.qss_abs[i] * V * Apk +
                env.qsss_abs[i] * V * V * V;
            if(!std::isfinite(v_chk) || !std::isfinite(apos_chk) ||
               !std::isfinite(aneg_chk) || !std::isfinite(j_chk) ||
               v_chk > ml.max_velocity ||
               apos_chk > ml.max_acceleration ||
               aneg_chk > ml.max_deceleration ||
               j_chk > ml.max_jerk) {
                return false;
            }
        }
        return true;
    }

    // Proves all discrete backward-difference ticks k > tail_end (including
    // arrival stop ticks base_dur+1, base_dur+2) stay strictly inside member
    // MotionLimits via the exact Peano Kernel Theorem on [tail_proof_start, base_dur].
    static bool verify_tail_peano_bounds(const otg::Profile1D &base_profile,
                                         std::int64_t tail_proof_start,
                                         std::int64_t base_dur,
                                         const BasePathEnvelope &env,
                                         const std::array<MotionLimits, 3> &member_limits,
                                         std::size_t n,
                                         double &peak_limit_ratio)
    {
        if(tail_proof_start < 0) tail_proof_start = 0;
        double v_tail = 0.0;
        double a_tail_pos = 0.0;
        double a_tail_neg = 0.0;
        double j_tail = 0.0;

        std::int64_t seg_begin = 0;
        const std::size_t seg_count = base_profile.segment_count();
        for(std::size_t idx = 0; idx < seg_count; ++idx) {
            const otg::Segment1D &seg = base_profile.segment(idx);
            const std::int64_t dur = seg.duration_cycles;
            const std::int64_t seg_end = seg_begin + dur;
            if(dur > 0 && seg_end > tail_proof_start && seg_begin < base_dur) {
                const std::int64_t ov_lo = std::max(seg_begin, tail_proof_start);
                const std::int64_t ov_hi = std::min(seg_end, base_dur);
                const double u_lo =
                    static_cast<double>(ov_lo - seg_begin) / static_cast<double>(dur);
                const double u_hi =
                    static_cast<double>(ov_hi - seg_begin) / static_cast<double>(dur);
                SegmentExtrema ext{};
                if(!segment_exact_extrema_window(seg, u_lo, u_hi, false, ext)) {
                    return false;
                }
                if(ext.v_abs_max > v_tail) v_tail = ext.v_abs_max;
                if(ext.a_max > a_tail_pos) a_tail_pos = ext.a_max;
                if(-ext.a_min > a_tail_neg) a_tail_neg = -ext.a_min;
                if(ext.j_abs_max > j_tail) j_tail = ext.j_abs_max;
            }
            seg_begin = seg_end;
        }

        const double rscale = 1.0 + RelativeLimitTolerance;
        const double a_tail_abs = std::max(a_tail_pos, a_tail_neg);
        for(std::size_t i = 0; i < n; ++i) {
            const MotionLimits &ml = member_limits[i];
            const double v_bnd = env.qs_abs[i] * v_tail;
            const double cent = env.qss_abs[i] * v_tail * v_tail;
            const double a_pos_bnd =
                std::max(env.qs_pos[i] * a_tail_pos, env.qs_neg[i] * a_tail_neg) + cent;
            const double a_neg_bnd =
                std::max(env.qs_pos[i] * a_tail_neg, env.qs_neg[i] * a_tail_pos) + cent;
            const double j_bnd =
                env.qs_abs[i] * j_tail +
                3.0 * env.qss_abs[i] * v_tail * a_tail_abs +
                env.qsss_abs[i] * v_tail * v_tail * v_tail;
            if(!std::isfinite(v_bnd) || !std::isfinite(a_pos_bnd) ||
               !std::isfinite(a_neg_bnd) || !std::isfinite(j_bnd) ||
               v_bnd > ml.max_velocity * rscale ||
               a_pos_bnd > ml.max_acceleration * rscale ||
               a_neg_bnd > ml.max_deceleration * rscale ||
               j_bnd > ml.max_jerk * rscale) {
                return false;
            }
            const double vr = v_bnd / ml.max_velocity;
            const double ar_pos = a_pos_bnd / ml.max_acceleration;
            const double ar_neg = a_neg_bnd / ml.max_deceleration;
            const double jr = j_bnd / ml.max_jerk;
            if(vr > peak_limit_ratio) peak_limit_ratio = vr;
            if(ar_pos > peak_limit_ratio) peak_limit_ratio = ar_pos;
            if(ar_neg > peak_limit_ratio) peak_limit_ratio = ar_neg;
            if(jr > peak_limit_ratio) peak_limit_ratio = jr;
        }
        return true;
    }

    // Evaluates a single candidate template against the full D09 replay oracle
    // plus Peano-Kernel full-tail proof when base_dur > MaxReplayCycles.
    static bool evaluate_single_candidate(const CartesianTakeoverInput &in,
                                          geom::Vec3 delta,
                                          const BasePathEnvelope &env,
                                          const double q_s[3],
                                          const double q_ss[3],
                                          const double w_v[3],
                                          const double w_a[3],
                                          double denom_v,
                                          double denom_a,
                                          const CartesianTakeoverTemplate &tpl,
                                          bool has_best,
                                          double best_tcp_tube,
                                          std::int64_t best_residual_duration,
                                          double best_max_limit_ratio,
                                          std::size_t max_inv_budget,
                                          ResidualCache &res_cache,
                                          CartesianTakeoverPlan &cand_out,
                                          CartesianTakeoverCallCounts &calls)
    {
        const std::size_t n = in.joint_count;
        const double L = in.path_length;

        // 0. Select continuous boundary seed (convex-jerk-safe odometer reconstruction).
        double v_seed[3] = {};
        double a_seed[3] = {};
        compute_seed_state(in, tpl.seed_mode, v_seed, a_seed);

        // 1. MotionLimits-weighted dimensionless tangential speed projection (D06).
        double num_v = 0.0;
        for(std::size_t i = 0; i < n; ++i) {
            num_v += w_v[i] * q_s[i] * v_seed[i];
        }
        if(!std::isfinite(num_v)) {
            return false;
        }
        double s_dot_star = num_v / denom_v;
        if(!std::isfinite(s_dot_star)) {
            return false;
        }
        if(s_dot_star < 0.0) {
            s_dot_star = 0.0;
        } else if(s_dot_star > in.base_command_limits.max_velocity) {
            s_dot_star = in.base_command_limits.max_velocity;
        }

        double s_dot_0 = s_dot_star * tpl.vel_scale;
        if(!std::isfinite(s_dot_0) || s_dot_0 < 0.0) {
            s_dot_0 = 0.0;
        }
        if(s_dot_0 > in.base_command_limits.max_velocity) {
            s_dot_0 = in.base_command_limits.max_velocity;
        }

        // Preliminary base limits for braking cap.
        const double prelim_vel_scale =
            std::min(1.0, std::max(0.05, tpl.base_vel_scale));
        const double prelim_acc_scale =
            tpl.base_acc_scale > 0.0 ? std::min(1.0, std::max(0.05, tpl.base_acc_scale)) : 0.5;
        const double prelim_dec_scale =
            tpl.base_dec_scale > 0.0 ? std::min(1.0, std::max(0.05, tpl.base_dec_scale)) : prelim_acc_scale;
        otg::Limits1D base_limits{
            std::max(in.base_command_limits.max_velocity * prelim_vel_scale, s_dot_0),
            in.base_command_limits.max_acceleration * prelim_acc_scale,
            in.base_command_limits.max_deceleration * prelim_dec_scale,
            in.base_command_limits.max_jerk * std::max(prelim_acc_scale, prelim_dec_scale),
        };
        if(tpl.cap_to_brake && s_dot_0 > StateZeroTolerance) {
            const double stop_d =
                otg::detail::ramp_between(s_dot_0, 0.0, base_limits).distance;
            if(stop_d > 0.96 * L) {
                double lo = 0.0;
                double hi = s_dot_0;
                for(int b = 0; b < 12; ++b) {
                    const double mid = 0.5 * (lo + hi);
                    if(otg::detail::ramp_between(mid, 0.0, base_limits).distance <= 0.96 * L) {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                s_dot_0 = lo;
            }
        }

        // 2. Recompute weighted tangential acceleration projection at actual s_dot_0
        //    so the centripetal term q_ss * s_dot_0^2 matches the candidate speed.
        double num_a = 0.0;
        for(std::size_t i = 0; i < n; ++i) {
            const double a_tan = a_seed[i] - q_ss[i] * s_dot_0 * s_dot_0;
            num_a += w_a[i] * q_s[i] * a_tan;
        }
        if(!std::isfinite(num_a)) {
            return false;
        }
        double s_ddot_star = num_a / denom_a;
        if(!std::isfinite(s_ddot_star)) {
            return false;
        }
        if(s_ddot_star > in.base_command_limits.max_acceleration) {
            s_ddot_star = in.base_command_limits.max_acceleration;
        } else if(s_ddot_star < -in.base_command_limits.max_deceleration) {
            s_ddot_star = -in.base_command_limits.max_deceleration;
        }
        double s_ddot_0 = s_ddot_star * tpl.acc_scale;
        if(s_dot_0 <= StateZeroTolerance && s_ddot_0 < 0.0) {
            // Cannot accelerate backward into negative arc length s < 0.
            s_ddot_0 = 0.0;
        }

        // 3. Compute initial per-axis residual state and exact analytical
        //    minimum required member fraction rho_min_i.
        std::array<otg::State1D, 3> residuals{};
        std::array<double, 3> rho_min{};
        double max_rho_min = 0.0;
        bool any_residual = false;

        auto recompute_residuals = [&]() -> bool {
            max_rho_min = 0.0;
            any_residual = false;
            for(std::size_t i = 0; i < n; ++i) {
                const double rv = v_seed[i] - q_s[i] * s_dot_0;
                const double ra = a_seed[i] -
                                  (q_ss[i] * s_dot_0 * s_dot_0 + q_s[i] * s_ddot_0);
                if(!std::isfinite(rv) || !std::isfinite(ra)) {
                    return false;
                }
                residuals[i] = {0.0, rv, ra};
                rho_min[i] = 0.0;
                if(std::fabs(rv) > StateZeroTolerance || std::fabs(ra) > StateZeroTolerance) {
                    any_residual = true;
                    const double v_ratio = std::fabs(rv) / in.member_limits[i].max_velocity;
                    const double a_lim = ra >= 0.0 ? in.member_limits[i].max_acceleration
                                                   : in.member_limits[i].max_deceleration;
                    const double a_ratio = std::fabs(ra) / a_lim;
                    rho_min[i] = v_ratio > a_ratio ? v_ratio : a_ratio;
                    if(rho_min[i] > 1.0 + 1.0e-9) {
                        return false;
                    }
                    if(rho_min[i] > 1.0) rho_min[i] = 1.0;
                    if(rho_min[i] > max_rho_min) {
                        max_rho_min = rho_min[i];
                    }
                }
            }
            return true;
        };

        if(!recompute_residuals()) {
            return false;
        }

        // 4. Determine adaptive base limits and clamp s_ddot_0 into them.
        double eff_acc_scale = tpl.base_acc_scale;
        if(eff_acc_scale <= 0.0) {
            eff_acc_scale = any_residual ? std::max(0.15, 1.0 - max_rho_min) : 1.0;
        }
        eff_acc_scale = std::min(1.0, std::max(0.05, eff_acc_scale));
        double eff_dec_scale =
            tpl.base_dec_scale > 0.0 ? std::min(1.0, std::max(0.05, tpl.base_dec_scale))
                                     : eff_acc_scale;
        const double eff_vel_scale = std::min(1.0, std::max(0.05, tpl.base_vel_scale));
        const double eff_jerk_scale = std::max(eff_acc_scale, eff_dec_scale);

        base_limits = otg::Limits1D{
            std::max(in.base_command_limits.max_velocity * eff_vel_scale, s_dot_0),
            in.base_command_limits.max_acceleration * eff_acc_scale,
            in.base_command_limits.max_deceleration * eff_dec_scale,
            in.base_command_limits.max_jerk * eff_jerk_scale,
        };
        if(s_ddot_0 > base_limits.max_acceleration) {
            s_ddot_0 = base_limits.max_acceleration;
            if(!recompute_residuals()) {
                return false;
            }
        } else if(s_ddot_0 < -base_limits.max_deceleration) {
            s_ddot_0 = -base_limits.max_deceleration;
            if(!recompute_residuals()) {
                return false;
            }
        }

        // 5. Plan time-optimal per-axis residual profiles converging to {0,0,0}
        //    within H = max_i dur_i <= MaxResidualCycles (shorter axes settle
        //    early and hold exact zero through H, eliminating slow fixed-time
        //    residual solves while keeping identical H convergence).
        std::array<otg::Profile1D, 3> res_profiles{};
        std::array<otg::Limits1D, 3> res_limits{};
        std::array<bool, 3> res_active{};
        std::int64_t H = 0;
        if(any_residual) {
            for(std::size_t i = 0; i < n; ++i) {
                if(std::fabs(residuals[i].velocity) <= StateZeroTolerance &&
                   std::fabs(residuals[i].acceleration) <= StateZeroTolerance) {
                    continue;
                }
                res_active[i] = true;
                double rho_i = rho_min[i] * 1.08 + 0.04;
                if(tpl.res_floor > 0.0) {
                    if(tpl.res_floor > rho_i) rho_i = tpl.res_floor;
                } else {
                    if(rho_i < 0.12) rho_i = 0.12;
                }
                if(rho_i > 0.998) rho_i = 0.998;
                if(rho_i < rho_min[i] + 1.0e-6) {
                    rho_i = std::min(1.0, rho_min[i] + 1.0e-6);
                }
                res_limits[i] = otg::Limits1D{
                    in.member_limits[i].max_velocity * rho_i,
                    in.member_limits[i].max_acceleration * rho_i,
                    in.member_limits[i].max_deceleration * rho_i,
                    in.member_limits[i].max_jerk * rho_i,
                };
                bool res_ok = false;
                otg::Profile1D prof{};
                if(!res_cache.lookup(residuals[i].velocity, residuals[i].acceleration,
                                     res_limits[i], res_ok, prof)) {
                    const rt::Result<otg::Profile1D> opt =
                        plan_fast_1d(residuals[i], 0.0, res_limits[i], MaxResidualCycles);
                    if(opt) {
                        const std::int64_t dur = opt.value().duration_cycles();
                        if(dur > 0 && dur <= MaxResidualCycles) {
                            const otg::State1D term =
                                otg::sample(opt.value(), rt::CycleTick::from_cycles(dur));
                            if(std::fabs(term.position) <= StateZeroTolerance &&
                               std::fabs(term.velocity) <= StateZeroTolerance &&
                               std::fabs(term.acceleration) <= StateZeroTolerance) {
                                res_ok = true;
                                prof = opt.value();
                            }
                        }
                    }
                    res_cache.store(residuals[i].velocity, residuals[i].acceleration,
                                    res_limits[i], res_ok, prof);
                }
                if(!res_ok) {
                    return false;
                }
                const std::int64_t dur = prof.duration_cycles();
                if(dur > H) {
                    H = dur;
                }
                res_profiles[i] = prof;
            }
            for(std::size_t i = 0; i < n; ++i) {
                if(!res_active[i]) {
                    continue;
                }
                const otg::State1D term =
                    otg::sample(res_profiles[i], rt::CycleTick::from_cycles(H));
                if(std::fabs(term.position) > StateZeroTolerance ||
                   std::fabs(term.velocity) > StateZeroTolerance ||
                   std::fabs(term.acceleration) > StateZeroTolerance) {
                    return false;
                }
            }
        }

        // 6. Plan base Cartesian scalar profile and enforce H <= base_duration
        //    and strict [0, L] containment.
        const rt::Result<otg::Profile1D> base_opt =
            plan_fast_1d({0.0, s_dot_0, s_ddot_0}, L, base_limits, 0);
        if(!base_opt) {
            return false;
        }
        otg::Profile1D base_profile = base_opt.value();
        std::int64_t base_dur = base_profile.duration_cycles();
        if(base_dur <= 0) {
            return false;
        }
        if(H > base_dur) {
            if(!tpl.sync_short_base) {
                return false;
            }
            // Fast O(1) stretch to H via exact quintic segment (avoids
            // solve_fixed_time's O(T^2 * 500) fallback search inside submit).
            const otg::Segment1D qseg = otg::make_quintic_segment(
                {0.0, s_dot_0, s_ddot_0}, {L, 0.0, 0.0}, H);
            if(!quintic_within_limits_fast(qseg, base_limits)) {
                return false;
            }
            otg::Profile1D stretched{};
            if(stretched.add_segment(qseg) != rt::ErrorCode::ok) {
                return false;
            }
            base_profile = stretched;
            base_dur = base_profile.duration_cycles();
            if(base_dur < H || !base_profile_within_bounds(base_profile, L)) {
                return false;
            }
        }

        // 7. Full tick-by-tick replay verification (D09) over k = 1 .. replay_end:
        //    - Pure q_base seed isolation (NEVER polluted by residual)
        //    - IK + singularity margin on BOTH q_base and q_out
        //    - Enabled member soft limits on q_out
        //    - Discrete 3rd-order v/a/j against member MotionLimits using true
        //      odometer (captured_velocity, captured_acceleration) baseline
        //    - Absolute TCP tube <= max_tcp_tube via forward(q_out)
        const std::int64_t replay_end =
            (H > 0) ? (H + 2) : std::min<std::int64_t>(base_dur + 2, 6);
        double q_base_prev[3] = {in.start_joints[0], in.start_joints[1], in.start_joints[2]};
        double q_out_prev[3] = {in.start_joints[0], in.start_joints[1], in.start_joints[2]};
        double v_out_prev[3] = {
            in.captured_velocity[0], in.captured_velocity[1], in.captured_velocity[2]};
        double a_out_prev[3] = {
            in.captured_acceleration[0], in.captured_acceleration[1], in.captured_acceleration[2]};
        double q_base_cur[3] = {};
        double q_out_cur[3] = {};

        double peak_tcp_tube = 0.0;
        double peak_limit_ratio = 0.0;
        const double path_tol = RelativeLimitTolerance * L;

        for(std::int64_t k = 1; k <= replay_end; ++k) {
            double s_k = L;
            if(k <= base_dur) {
                const otg::State1D bs = otg::sample(base_profile, rt::CycleTick::from_cycles(k));
                if(!std::isfinite(bs.position) || bs.position < -path_tol ||
                   bs.position > L + path_tol) {
                    return false;
                }
                s_k = bs.position < 0.0 ? 0.0 : (bs.position > L ? L : bs.position);
            }
            const geom::Vec3 x_base_k = eval_line_point(in.start_point, delta, L, s_k);

            if(k <= base_dur || k == 1) {
                if(calls.inverse >= max_inv_budget) {
                    return false;
                }
                ++calls.inverse;
                const rt::ErrorCode ik_rc =
                    in.kinematics->inverse(x_base_k, q_base_prev, n, q_base_cur);
                if(ik_rc != rt::ErrorCode::ok) {
                    return false;
                }
                const double base_margin = in.kinematics->singularity_margin(q_base_cur, n);
                if(!std::isfinite(base_margin) || base_margin < in.min_singularity_margin) {
                    return false;
                }
            } else {
                for(std::size_t i = 0; i < n; ++i) {
                    q_base_cur[i] = q_base_prev[i];
                }
            }

            for(std::size_t i = 0; i < n; ++i) {
                const double r_off =
                    (k <= H && res_active[i])
                        ? otg::sample(res_profiles[i], rt::CycleTick::from_cycles(k)).position
                        : 0.0;
                q_out_cur[i] = q_base_cur[i] + r_off;
                if(!inside_soft_limits(in.member_limits[i], q_out_cur[i])) {
                    return false;
                }
            }

            const double out_margin = in.kinematics->singularity_margin(q_out_cur, n);
            if(!std::isfinite(out_margin) || out_margin < in.min_singularity_margin) {
                return false;
            }

            for(std::size_t i = 0; i < n; ++i) {
                const double vk = q_out_cur[i] - q_out_prev[i];
                const double ak = vk - v_out_prev[i];
                const double jk = ak - a_out_prev[i];
                const MotionLimits &ml = in.member_limits[i];
                const double v_tol = std::min(DynamicsTolerance, 1.0e-6 * ml.max_velocity);
                const double a_tol = std::min(DynamicsTolerance, 1.0e-6 * ml.max_acceleration);
                const double d_tol = std::min(DynamicsTolerance, 1.0e-6 * ml.max_deceleration);
                const double j_tol = std::min(DynamicsTolerance, 1.0e-6 * ml.max_jerk);
                if(!std::isfinite(vk) || !std::isfinite(ak) || !std::isfinite(jk) ||
                   std::fabs(vk) > ml.max_velocity + v_tol ||
                   ak > ml.max_acceleration + a_tol ||
                   ak < -ml.max_deceleration - d_tol ||
                   std::fabs(jk) > ml.max_jerk + j_tol) {
                    return false;
                }
                const double vr = std::fabs(vk) / ml.max_velocity;
                const double ar = ak >= 0.0 ? (ak / ml.max_acceleration)
                                            : (-ak / ml.max_deceleration);
                const double jr = std::fabs(jk) / ml.max_jerk;
                if(vr > peak_limit_ratio) peak_limit_ratio = vr;
                if(ar > peak_limit_ratio) peak_limit_ratio = ar;
                if(jr > peak_limit_ratio) peak_limit_ratio = jr;
                v_out_prev[i] = vk;
                a_out_prev[i] = ak;
            }

            if(H > 0 && k <= H) {
                geom::Vec3 x_actual{};
                ++calls.forward;
                if(in.kinematics->forward(q_out_cur, n, x_actual) != rt::ErrorCode::ok) {
                    return false;
                }
                const double tcp_err = kin::detail::norm3_safe(
                    x_actual.x - x_base_k.x,
                    x_actual.y - x_base_k.y,
                    x_actual.z - x_base_k.z);
                if(!std::isfinite(tcp_err) || tcp_err > in.max_tcp_tube + 1.0e-12) {
                    return false;
                }
                // Exact strict-lexicographic prune on primary key (tcp_tube):
                // never prunes a tied tube that could win on H or limit ratio.
                if(has_best && tcp_err > best_tcp_tube) {
                    return false;
                }
                if(tcp_err > peak_tcp_tube) {
                    peak_tcp_tube = tcp_err;
                }
            }

            for(std::size_t i = 0; i < n; ++i) {
                q_base_prev[i] = q_base_cur[i];
                q_out_prev[i] = q_out_cur[i];
            }
        }

        cand_out = CartesianTakeoverPlan{};
        cand_out.base_profile = base_profile;
        cand_out.base_duration = base_dur;
        cand_out.residual_profiles = res_profiles;
        cand_out.residual_duration = H;
        cand_out.tcp_tube = peak_tcp_tube;
        cand_out.max_limit_ratio = peak_limit_ratio;

        // If this candidate cannot improve on the current best (and peak_limit_ratio
        // can only stay equal or increase over the tail), skip extra tail checks.
        if(has_best && !is_better_plan_metrics(cand_out.tcp_tube, cand_out.residual_duration,
                                               cand_out.max_limit_ratio,
                                               best_tcp_tube, best_residual_duration,
                                               best_max_limit_ratio)) {
            return false;
        }

        // For improving candidates, replay the pure-base tail up to
        // min(base_dur + 2, MaxReplayCycles) tick-by-tick. When base_dur + 2
        // exceeds MaxReplayCycles, prove ALL remaining ticks (including arrival
        // ticks base_dur + 1, base_dur + 2) via the exact Peano Kernel Theorem
        // over [tail_proof_start, base_dur] plus endpoint arrival verification.
        const std::int64_t tail_end =
            std::min<std::int64_t>(base_dur + 2, MaxReplayCycles);
        for(std::int64_t k = replay_end + 1; k <= tail_end; ++k) {
            double s_k = L;
            if(k <= base_dur) {
                const otg::State1D bs = otg::sample(base_profile, rt::CycleTick::from_cycles(k));
                if(!std::isfinite(bs.position) || bs.position < -path_tol ||
                   bs.position > L + path_tol) {
                    return false;
                }
                s_k = bs.position < 0.0 ? 0.0 : (bs.position > L ? L : bs.position);
            }
            const geom::Vec3 x_base_k = eval_line_point(in.start_point, delta, L, s_k);
            if(k <= base_dur) {
                if(calls.inverse >= max_inv_budget) {
                    return false;
                }
                ++calls.inverse;
                const rt::ErrorCode ik_rc =
                    in.kinematics->inverse(x_base_k, q_base_prev, n, q_base_cur);
                if(ik_rc != rt::ErrorCode::ok) {
                    return false;
                }
                const double base_margin = in.kinematics->singularity_margin(q_base_cur, n);
                if(!std::isfinite(base_margin) || base_margin < in.min_singularity_margin) {
                    return false;
                }
            } else {
                for(std::size_t i = 0; i < n; ++i) {
                    q_base_cur[i] = q_base_prev[i];
                }
            }
            for(std::size_t i = 0; i < n; ++i) {
                q_out_cur[i] = q_base_cur[i];
                if(!inside_soft_limits(in.member_limits[i], q_out_cur[i])) {
                    return false;
                }
                const double vk = q_out_cur[i] - q_out_prev[i];
                const double ak = vk - v_out_prev[i];
                const double jk = ak - a_out_prev[i];
                const MotionLimits &ml = in.member_limits[i];
                const double v_tol = std::min(DynamicsTolerance, 1.0e-6 * ml.max_velocity);
                const double a_tol = std::min(DynamicsTolerance, 1.0e-6 * ml.max_acceleration);
                const double d_tol = std::min(DynamicsTolerance, 1.0e-6 * ml.max_deceleration);
                const double j_tol = std::min(DynamicsTolerance, 1.0e-6 * ml.max_jerk);
                if(!std::isfinite(vk) || !std::isfinite(ak) || !std::isfinite(jk) ||
                   std::fabs(vk) > ml.max_velocity + v_tol ||
                   ak > ml.max_acceleration + a_tol ||
                   ak < -ml.max_deceleration - d_tol ||
                   std::fabs(jk) > ml.max_jerk + j_tol) {
                    return false;
                }
                const double vr = std::fabs(vk) / ml.max_velocity;
                const double ar = ak >= 0.0 ? (ak / ml.max_acceleration)
                                            : (-ak / ml.max_deceleration);
                const double jr = std::fabs(jk) / ml.max_jerk;
                if(vr > peak_limit_ratio) peak_limit_ratio = vr;
                if(ar > peak_limit_ratio) peak_limit_ratio = ar;
                if(jr > peak_limit_ratio) peak_limit_ratio = jr;
                v_out_prev[i] = vk;
                a_out_prev[i] = ak;
                q_base_prev[i] = q_base_cur[i];
                q_out_prev[i] = q_out_cur[i];
            }
        }

        if(base_dur + 2 > tail_end) {
            // R2-F1 fail-closed rule: NEVER extrapolate beyond MaxReplayCycles
            // without mathematically certified global bounds from the companion.
            if(!env.certified) {
                return false;
            }
            const std::int64_t tail_proof_start =
                std::max<std::int64_t>(H, tail_end - 3);
            if(!verify_tail_peano_bounds(base_profile, tail_proof_start, base_dur,
                                         env, in.member_limits, n, peak_limit_ratio)) {
                return false;
            }
            // Also directly verify the final arrival window [base_dur-3..base_dur+2]
            // seeded backwards from env.q_grid[32] when grid and budget permit.
            if(env.has_grid && base_dur >= 4 && calls.inverse + 3 <= max_inv_budget) {
                const double s_m3 =
                    otg::sample(base_profile, rt::CycleTick::from_cycles(base_dur - 3)).position;
                const double last_grid_s =
                    L * (static_cast<double>(PrevalidationSamples - 1) /
                         static_cast<double>(PrevalidationSamples));
                if(std::isfinite(s_m3) && s_m3 >= last_grid_s - path_tol) {
                    double q_arr[4][3] = {}; // [3]=base_dur, [2]=base_dur-1, [1]=base_dur-2, [0]=base_dur-3
                    for(std::size_t i = 0; i < n; ++i) {
                        q_arr[3][i] = env.q_grid[PrevalidationSamples][i];
                    }
                    bool arr_ok = true;
                    for(int step = 2; step >= 0; --step) {
                        const std::int64_t tk = base_dur - (3 - step);
                        const double st =
                            otg::sample(base_profile, rt::CycleTick::from_cycles(tk)).position;
                        const double sc = st < 0.0 ? 0.0 : (st > L ? L : st);
                        const geom::Vec3 pt = eval_line_point(in.start_point, delta, L, sc);
                        ++calls.inverse;
                        if(in.kinematics->inverse(pt, q_arr[step + 1], n, q_arr[step]) !=
                           rt::ErrorCode::ok) {
                            arr_ok = false;
                            break;
                        }
                        const double mg = in.kinematics->singularity_margin(q_arr[step], n);
                        if(!std::isfinite(mg) || mg < in.min_singularity_margin) {
                            arr_ok = false;
                            break;
                        }
                        for(std::size_t i = 0; i < n; ++i) {
                            if(!inside_soft_limits(in.member_limits[i], q_arr[step][i])) {
                                arr_ok = false;
                                break;
                            }
                        }
                        if(!arr_ok) break;
                    }
                    if(!arr_ok) {
                        return false;
                    }
                    // Check discrete v, a, j at ticks base_dur, base_dur+1, base_dur+2.
                    for(std::size_t i = 0; i < n; ++i) {
                        const MotionLimits &ml = in.member_limits[i];
                        const double q_seq[6] = {
                            q_arr[0][i], q_arr[1][i], q_arr[2][i],
                            q_arr[3][i], q_arr[3][i], q_arr[3][i]};
                        for(int idx = 3; idx <= 5; ++idx) {
                            const double v1 = q_seq[idx] - q_seq[idx - 1];
                            const double v0 = q_seq[idx - 1] - q_seq[idx - 2];
                            const double vm = q_seq[idx - 2] - q_seq[idx - 3];
                            const double a1 = v1 - v0;
                            const double a0 = v0 - vm;
                            const double j1 = a1 - a0;
                            if(!discrete_member_within_limits(ml, v1, a1, j1)) {
                                return false;
                            }
                        }
                    }
                }
            }
        }
        cand_out.max_limit_ratio = peak_limit_ratio;
        return true;
    }

    static bool is_better_plan_metrics(double cand_tube,
                                       std::int64_t cand_h,
                                       double cand_ratio,
                                       double best_tube,
                                       std::int64_t best_h,
                                       double best_ratio)
    {
        if(cand_tube != best_tube) {
            return cand_tube < best_tube;
        }
        if(cand_h != best_h) {
            return cand_h < best_h;
        }
        return cand_ratio < best_ratio;
    }

    static bool is_better_plan(const CartesianTakeoverPlan &cand,
                               const CartesianTakeoverPlan &best)
    {
        return is_better_plan_metrics(cand.tcp_tube, cand.residual_duration,
                                      cand.max_limit_ratio,
                                      best.tcp_tube, best.residual_duration,
                                      best.max_limit_ratio);
    }

    // Plans the optimal verified Cartesian LINE aborting-takeover connector
    // across `templates[0..template_count-1]` (bounded by `MaxCandidates` in
    // production mode unless `enforce_candidate_cap == false` for offline
    // Stage-5A training Pareto compression).
    static rt::ErrorCode plan_with_templates(
        const CartesianTakeoverInput &in,
        const CartesianTakeoverTemplate *templates,
        std::size_t template_count,
        CartesianTakeoverPlan &best_out,
        CartesianTakeoverCallCounts &calls,
        bool enforce_candidate_cap = true,
        otg::Limits1D *safe_base_limits_out = nullptr,
        bool *safe_base_limits_proven_out = nullptr)
    {
        calls = CartesianTakeoverCallCounts{};
        best_out = CartesianTakeoverPlan{};
        if(safe_base_limits_proven_out != nullptr) {
            *safe_base_limits_proven_out = false;
        }

        if(in.kinematics == nullptr || in.differential == nullptr ||
           templates == nullptr || template_count == 0 ||
           (enforce_candidate_cap && template_count > MaxCandidates) ||
           in.joint_count < 2 || in.joint_count > 3 ||
           in.kinematics->joint_count() != in.joint_count ||
           in.differential->joint_count() != in.joint_count ||
           !std::isfinite(in.path_length) || in.path_length <= StateZeroTolerance ||
           !std::isfinite(in.max_tcp_tube) || in.max_tcp_tube <= 0.0 ||
           !std::isfinite(in.min_singularity_margin) || in.min_singularity_margin < 0.0 ||
           !std::isfinite(in.base_command_limits.max_velocity) ||
           in.base_command_limits.max_velocity <= 0.0 ||
           !std::isfinite(in.base_command_limits.max_acceleration) ||
           in.base_command_limits.max_acceleration <= 0.0 ||
           !std::isfinite(in.base_command_limits.max_deceleration) ||
           in.base_command_limits.max_deceleration <= 0.0 ||
           !std::isfinite(in.base_command_limits.max_jerk) ||
           in.base_command_limits.max_jerk <= 0.0) {
            return rt::ErrorCode::invalid_argument;
        }

        const geom::Vec3 delta =
            resolved_delta(in.unit_direction, in.path_length, in.has_path_delta, in.path_delta);
        if(!kin::detail::is_finite_vec3(in.start_point) || !kin::detail::is_finite_vec3(delta)) {
            return rt::ErrorCode::invalid_argument;
        }

        const std::size_t n = in.joint_count;
        bool any_motion = false;
        for(std::size_t i = 0; i < n; ++i) {
            if(!member_limits_valid(in.member_limits[i]) ||
               !std::isfinite(in.start_joints[i]) ||
               !std::isfinite(in.captured_velocity[i]) ||
               !std::isfinite(in.captured_acceleration[i])) {
                return rt::ErrorCode::invalid_argument;
            }
            if(in.has_continuous_seed &&
               (!std::isfinite(in.continuous_velocity[i]) ||
                !std::isfinite(in.continuous_acceleration[i]))) {
                return rt::ErrorCode::invalid_argument;
            }
            if(!inside_soft_limits(in.member_limits[i], in.start_joints[i])) {
                return rt::ErrorCode::infeasible;
            }
            if(std::fabs(in.captured_velocity[i]) > StateZeroTolerance ||
               std::fabs(in.captured_acceleration[i]) > StateZeroTolerance ||
               (in.has_continuous_seed &&
                (std::fabs(in.continuous_velocity[i]) > StateZeroTolerance ||
                 std::fabs(in.continuous_acceleration[i]) > StateZeroTolerance))) {
                any_motion = true;
            }
        }
        const double start_margin = in.kinematics->singularity_margin(in.start_joints.data(), n);
        if(!std::isfinite(start_margin) || start_margin < in.min_singularity_margin) {
            return rt::ErrorCode::infeasible;
        }

        // Single closed-form analytical differential evaluation at s = 0 (D06).
        double q_s[3] = {};
        double q_ss[3] = {};
        ++calls.differential;
        const rt::ErrorCode diff_rc = in.differential->line_derivatives(
            in.start_point, in.unit_direction, in.start_joints.data(), n, q_s, q_ss);
        if(diff_rc != rt::ErrorCode::ok) {
            return diff_rc;
        }

        // Build certified global path-wide derivative envelope via companion
        // line_derivative_bounds() (zero extra IK calls; uncertified plugins
        // mark env.certified = false and require full tick-by-tick replay).
        BasePathEnvelope env{};
        const rt::ErrorCode env_rc = compute_base_path_envelope(in, q_s, q_ss, env);
        if(env_rc != rt::ErrorCode::ok) {
            return env_rc;
        }

        // Precompute MotionLimits-weighted dimensionless metric (D06) and
        // path-wide conservative scalar base limits.
        double w_v[3] = {};
        double w_a[3] = {};
        double denom_v = 0.0;
        double denom_a = 0.0;
        for(std::size_t i = 0; i < n; ++i) {
            const double vi = in.member_limits[i].max_velocity;
            const double ai = in.member_limits[i].max_acceleration;
            const double di = in.member_limits[i].max_deceleration;
            const double abar = std::min(ai, di);
            w_v[i] = 1.0 / (vi * vi);
            w_a[i] = 1.0 / (abar * abar);
            denom_v += w_v[i] * q_s[i] * q_s[i];
            denom_a += w_a[i] * q_s[i] * q_s[i];
        }
        otg::Limits1D eff_cmd_limits{};
        if(!std::isfinite(denom_v) || denom_v <= ProjectionDenomFloor ||
           !std::isfinite(denom_a) || denom_a <= ProjectionDenomFloor ||
           !compute_global_base_limits(in.base_command_limits, env, in.member_limits, n,
                                       eff_cmd_limits)) {
            return rt::ErrorCode::infeasible;
        }
        if(!env.certified && !any_motion) {
            return rt::ErrorCode::infeasible;
        }
        if(env.certified) {
            if(safe_base_limits_out != nullptr) {
                *safe_base_limits_out = eff_cmd_limits;
            }
            if(safe_base_limits_proven_out != nullptr) {
                *safe_base_limits_proven_out = true;
            }
            if(!any_motion) {
                return rt::ErrorCode::infeasible;
            }
        }

        CartesianTakeoverInput eff_in = in;
        eff_in.base_command_limits = eff_cmd_limits;

        // Hard D07 inverse() call ceiling inside plan_with_templates:
        // total submit IK = 33 (prevalidation) + calls.inverse <= 1593.
        const std::size_t max_inv_budget =
            enforce_candidate_cap
                ? (MaxCandidates * static_cast<std::size_t>(MaxReplayCycles))
                : static_cast<std::size_t>(100000000);

        bool has_best = false;
        CartesianTakeoverPlan best{};
        CartesianTakeoverPlan current{};
        ResidualCache res_cache{};
        for(std::size_t idx = 0; idx < template_count; ++idx) {
            if(evaluate_single_candidate(
                   eff_in, delta, env, q_s, q_ss, w_v, w_a, denom_v, denom_a,
                   templates[idx], has_best, best.tcp_tube,
                   best.residual_duration, best.max_limit_ratio,
                   max_inv_budget, res_cache, current, calls)) {
                current.selected_template_index = static_cast<int>(idx);
                if(!has_best || is_better_plan(current, best)) {
                    best = current;
                    has_best = true;
                }
            }
        }
        if(!has_best) {
            return rt::ErrorCode::infeasible;
        }
        best_out = best;
        return rt::ErrorCode::ok;
    }

    static rt::ErrorCode plan(const CartesianTakeoverInput &in,
                              CartesianTakeoverPlan &best_out,
                              CartesianTakeoverCallCounts &calls,
                              otg::Limits1D *safe_base_limits_out = nullptr,
                              bool *safe_base_limits_proven_out = nullptr)
    {
        const auto &tpls = default_templates();
        return plan_with_templates(in, tpls.data(), tpls.size(), best_out, calls, true,
                                   safe_base_limits_out, safe_base_limits_proven_out);
    }

    // Exact Rolle-theorem dynamic-limit verifier across EVERY segment of a 1D profile.
    // Uses strictly scale-invariant relative tolerance (never unit-unaware +1e-9).
    static bool profile_within_limits_exact(const otg::Profile1D &profile,
                                            const otg::Limits1D &limits)
    {
        const std::size_t seg_count = profile.segment_count();
        if(seg_count == 0 || profile.duration_cycles() <= 0) {
            return false;
        }
        const double rscale = 1.0 + RelativeLimitTolerance;
        for(std::size_t idx = 0; idx < seg_count; ++idx) {
            const otg::Segment1D &seg = profile.segment(idx);
            SegmentExtrema ext{};
            if(!segment_exact_extrema_window(seg, 0.0, 1.0, false, ext)) {
                return false;
            }
            if(ext.v_abs_max > limits.max_velocity * rscale ||
               ext.a_max > limits.max_acceleration * rscale ||
               -ext.a_min > limits.max_deceleration * rscale ||
               ext.j_abs_max > limits.max_jerk * rscale) {
                return false;
            }
        }
        return true;
    }

    // Plans a strictly [0, path_length]-bounded and exact-Rolle-limit-verified
    // 1D profile from `from` to `{target_pos, 0, 0}`. NEVER returns an unverified
    // or out-of-bounds profile (fail-closed `infeasible` if all candidates fail).
    // Optional `verify_limits` specifies the certified envelope to verify against
    // (defaults to `limits`; allows override deceleration from v0 > scaled_v
    // while strictly enforcing `v(t) <= safe_limits.max_velocity`).
    static rt::Result<otg::Profile1D> plan_bounded_1d_profile(
        const otg::State1D &from,
        double target_pos,
        double path_length,
        const otg::Limits1D &limits,
        const otg::Limits1D *verify_limits = nullptr)
    {
        const otg::Limits1D &vlim = verify_limits != nullptr ? *verify_limits : limits;
        if(!otg::is_finite(from) || !otg::is_finite(limits) || !otg::is_finite(vlim) ||
           !std::isfinite(target_pos) || !std::isfinite(path_length) ||
           path_length <= StateZeroTolerance ||
           limits.max_velocity <= 0.0 || limits.max_acceleration <= 0.0 ||
           limits.max_deceleration <= 0.0 || limits.max_jerk <= 0.0) {
            return rt::Result<otg::Profile1D>::failure(rt::ErrorCode::invalid_argument);
        }
        const double path_tol = RelativeLimitTolerance * path_length;
        if(target_pos < -path_tol || target_pos > path_length + path_tol) {
            return rt::Result<otg::Profile1D>::failure(rt::ErrorCode::infeasible);
        }
        const double clamped_target =
            target_pos < 0.0 ? 0.0 : (target_pos > path_length ? path_length : target_pos);
        const double v_tol = RelativeLimitTolerance * vlim.max_velocity;
        const double a_min_vlim = std::min(vlim.max_acceleration, vlim.max_deceleration);
        const double a_tol = RelativeLimitTolerance * a_min_vlim;

        // Guard against out-of-range float-to-int64 cycle conversions BEFORE
        // invoking any 1D OTG solver or ramp builder.
        const double dist_est = std::fabs(clamped_target - from.position);
        const double a_min_lim = std::min(limits.max_acceleration, limits.max_deceleration);
        const double a_max_lim = std::max(limits.max_acceleration, limits.max_deceleration);
        const double min_v_cyc = dist_est / limits.max_velocity;
        const double min_z_cyc = std::fabs(from.acceleration) / limits.max_jerk;
        const double min_b_cyc = std::fabs(from.velocity) / a_min_lim;
        if(!std::isfinite(min_v_cyc) || min_v_cyc > MaxPlanCyclesDouble ||
           !std::isfinite(min_z_cyc) || min_z_cyc > MaxPlanCyclesDouble ||
           !std::isfinite(min_b_cyc) || min_b_cyc > MaxPlanCyclesDouble) {
            return rt::Result<otg::Profile1D>::failure(rt::ErrorCode::infeasible);
        }
        if(from.velocity == 0.0 && from.acceleration == 0.0 && dist_est > 0.0) {
            const double min_a_cyc = std::sqrt((2.0 * dist_est) / a_min_lim);
            const double min_j_cyc = std::cbrt((6.0 * dist_est) / limits.max_jerk);
            if(!std::isfinite(min_a_cyc) || min_a_cyc > MaxPlanCyclesDouble ||
               !std::isfinite(min_j_cyc) || min_j_cyc > MaxPlanCyclesDouble) {
                return rt::Result<otg::Profile1D>::failure(rt::ErrorCode::infeasible);
            }
        }

        auto valid_candidate = [&](const rt::Result<otg::Profile1D> &r) -> bool {
            if(!r) return false;
            const otg::Profile1D &p = r.value();
            if(!base_profile_within_bounds(p, path_length) ||
               !profile_within_limits_exact(p, vlim)) {
                return false;
            }
            const otg::State1D end =
                otg::sample(p, rt::CycleTick::from_cycles(p.duration_cycles()));
            return std::isfinite(end.position) && std::isfinite(end.velocity) &&
                   std::isfinite(end.acceleration) &&
                   std::fabs(end.position - clamped_target) <= path_tol &&
                   std::fabs(end.velocity) <= v_tol &&
                   std::fabs(end.acceleration) <= a_tol;
        };

        const rt::Result<otg::Profile1D> fast =
            plan_fast_1d(from, clamped_target, limits, 0);
        if(valid_candidate(fast)) {
            return fast;
        }
        const rt::Result<otg::Profile1D> opt =
            otg::plan_time_optimal(from, {clamped_target, 0.0, 0.0}, limits);
        if(valid_candidate(opt)) {
            return opt;
        }
        // Strongly asymmetric A != D fallback: attempt tighter symmetric acceleration
        // min(A, D) (strictly inside `limits`), still verifying full Rolle bounds.
        if(limits.max_acceleration != limits.max_deceleration) {
            const double a_sym = std::min(limits.max_acceleration, limits.max_deceleration);
            if(std::fabs(from.acceleration) <= a_sym * (1.0 + RelativeLimitTolerance)) {
                otg::State1D from_sym = from;
                if(from_sym.acceleration > a_sym) from_sym.acceleration = a_sym;
                if(from_sym.acceleration < -a_sym) from_sym.acceleration = -a_sym;
                const otg::Limits1D sym{limits.max_velocity, a_sym, a_sym, limits.max_jerk};
                const rt::Result<otg::Profile1D> fast_sym =
                    plan_fast_1d(from_sym, clamped_target, sym, 0);
                if(valid_candidate(fast_sym)) {
                    return fast_sym;
                }
                const rt::Result<otg::Profile1D> opt_sym =
                    otg::plan_time_optimal(from_sym, {clamped_target, 0.0, 0.0}, sym);
                if(valid_candidate(opt_sym)) {
                    return opt_sym;
                }
            }
        }
        // Slight sub-tick headroom scale (0.98x) absorbs correction-quintic sub-cycle
        // ripple inside `vlim` while remaining strictly within `limits` and `[0, L]`.
        {
            const double a_cap = std::min(limits.max_acceleration, limits.max_deceleration);
            const otg::Limits1D soft_lim{
                0.98 * limits.max_velocity,
                0.98 * a_cap,
                0.98 * a_cap,
                0.98 * limits.max_jerk};
            if(std::fabs(from.acceleration) <= soft_lim.max_acceleration) {
                const rt::Result<otg::Profile1D> f_soft =
                    plan_fast_1d(from, clamped_target, soft_lim, 0);
                if(valid_candidate(f_soft)) {
                    return f_soft;
                }
                const rt::Result<otg::Profile1D> o_soft =
                    otg::plan_time_optimal(from, {clamped_target, 0.0, 0.0}, soft_lim);
                if(valid_candidate(o_soft)) {
                    return o_soft;
                }
            }
        }
        // Undershoot-guarded exact-ramp multiphase construction for non-negative
        // forward travel: computes quantized RampRounding::exact entry + exit
        // distances directly, floors integer cruise cycles so state.position
        // NEVER exceeds clamped_target, and closes the nonnegative remainder
        // with a strictly monotone rest-to-rest quintic. Handles v0 > limits.v
        // (override deceleration) and extreme asymmetric A != D with zero overshoot.
        if(clamped_target >= from.position - path_tol && from.velocity >= -v_tol) {
            auto assemble_forward_exact = [&](const otg::Limits1D &lim,
                                              double v_cruise,
                                              bool append_quintic,
                                              otg::Profile1D &out_prof,
                                              double &end_pos_out) -> bool {
                out_prof = otg::Profile1D{};
                otg::State1D st = from;
                if(st.velocity < 0.0) st.velocity = 0.0;
                if(st.acceleration != 0.0) {
                    const double n0 = std::ceil(std::fabs(st.acceleration) / lim.max_jerk);
                    if(!std::isfinite(n0) || n0 < 1.0 || n0 > MaxPlanCyclesDouble) return false;
                    const double j0 = -st.acceleration / n0;
                    if(otg::detail::push_cubic_phase(out_prof, st, j0, n0) != rt::ErrorCode::ok) {
                        return false;
                    }
                    st.acceleration = 0.0;
                }
                if(st.velocity < -v_tol) return false;
                if(otg::detail::push_ramp(out_prof, st, v_cruise, lim,
                                          otg::detail::RampRounding::exact) != rt::ErrorCode::ok) {
                    return false;
                }
                // Measure exact quantized exit ramp distance from v_cruise -> 0.
                otg::Profile1D exit_probe{};
                otg::State1D exit_st{0.0, st.velocity, 0.0};
                if(otg::detail::push_ramp(exit_probe, exit_st, 0.0, lim,
                                          otg::detail::RampRounding::exact) != rt::ErrorCode::ok) {
                    return false;
                }
                const double d_exit = exit_st.position;
                const double d_avail = clamped_target - st.position - d_exit;
                if(!std::isfinite(d_avail)) return false;
                if(d_avail < -path_tol) {
                    end_pos_out = st.position + d_exit;
                    return false;
                }
                if(v_cruise > 0.0 && d_avail > 0.0) {
                    const double n_c = std::floor(d_avail / v_cruise);
                    if(!std::isfinite(n_c) || n_c > MaxPlanCyclesDouble) return false;
                    if(n_c >= 1.0) {
                        if(otg::detail::push_cubic_phase(out_prof, st, 0.0, n_c) !=
                           rt::ErrorCode::ok) {
                            return false;
                        }
                    }
                }
                if(otg::detail::push_ramp(out_prof, st, 0.0, lim,
                                          otg::detail::RampRounding::exact) != rt::ErrorCode::ok) {
                    return false;
                }
                st.velocity = 0.0;
                st.acceleration = 0.0;
                end_pos_out = st.position;
                if(!append_quintic) {
                    return st.position <= clamped_target + path_tol;
                }
                const double rem = clamped_target - st.position;
                if(rem < -path_tol) return false;
                if(rem > path_tol) {
                    const double a_min = std::min(lim.max_acceleration, lim.max_deceleration);
                    const double tv = (15.0 * rem) / (8.0 * lim.max_velocity);
                    const double ta = std::sqrt((10.0 * rem) / (std::sqrt(3.0) * a_min));
                    const double tj = std::cbrt((60.0 * rem) / lim.max_jerk);
                    const double t_need = std::max(tv, std::max(ta, tj));
                    if(!std::isfinite(t_need) || t_need > MaxPlanCyclesDouble) return false;
                    const std::int64_t cyc =
                        std::max<std::int64_t>(2, static_cast<std::int64_t>(std::ceil(t_need)) + 1);
                    const otg::Segment1D qseg = otg::make_quintic_segment(
                        st, {clamped_target, 0.0, 0.0}, cyc);
                    if(out_prof.add_segment(qseg) != rt::ErrorCode::ok) return false;
                } else if(out_prof.segment_count() == 0) {
                    return false;
                }
                return true;
            };

            otg::Profile1D exact_prof{};
            double end_pos = 0.0;
            if(assemble_forward_exact(limits, limits.max_velocity, true, exact_prof, end_pos)) {
                const rt::Result<otg::Profile1D> er =
                    rt::Result<otg::Profile1D>::success(exact_prof);
                if(valid_candidate(er)) {
                    return er;
                }
            } else {
                // Full cruise overshot target: bisect v_cruise in [0, limits.max_velocity].
                double lo = 0.0;
                double hi = limits.max_velocity;
                otg::Profile1D probe{};
                if(assemble_forward_exact(limits, 0.0, false, probe, end_pos)) {
                    for(int it = 0; it < 28; ++it) {
                        const double mid = 0.5 * (lo + hi);
                        if(assemble_forward_exact(limits, mid, false, probe, end_pos)) {
                            lo = mid;
                        } else {
                            hi = mid;
                        }
                    }
                    if(assemble_forward_exact(limits, lo, true, exact_prof, end_pos)) {
                        const rt::Result<otg::Profile1D> er =
                            rt::Result<otg::Profile1D>::success(exact_prof);
                        if(valid_candidate(er)) {
                            return er;
                        }
                    }
                }
            }
        }
        // Guaranteed monotone rest-to-rest single quintic fallback:
        //   s(u) = p0 + dist * (10 u^3 - 15 u^4 + 6 u^5) is strictly monotone on [0, 1]
        //   with exact peak |v| = 15|dist|/(8T), |a| = (10/sqrt(3))|dist|/T^2, |j| = 60|dist|/T^3.
        if(from.velocity == 0.0 && from.acceleration == 0.0) {
            const double dist = std::fabs(clamped_target - from.position);
            if(dist > 0.0) {
                const double a_min = std::min(limits.max_acceleration, limits.max_deceleration);
                const double t_v = (15.0 * dist) / (8.0 * limits.max_velocity);
                const double t_a = std::sqrt((10.0 * dist) / (std::sqrt(3.0) * a_min));
                const double t_j = std::cbrt((60.0 * dist) / limits.max_jerk);
                const double t_need = std::max(t_v, std::max(t_a, t_j));
                if(std::isfinite(t_need) && t_need >= 0.0 && t_need <= MaxPlanCyclesDouble) {
                    const std::int64_t cyc =
                        std::max<std::int64_t>(2, static_cast<std::int64_t>(std::ceil(t_need)) + 1);
                    otg::Profile1D qp{};
                    const otg::Segment1D qseg = otg::make_quintic_segment(
                        from, {clamped_target, 0.0, 0.0}, cyc);
                    if(qp.add_segment(qseg) == rt::ErrorCode::ok) {
                        const rt::Result<otg::Profile1D> qr =
                            rt::Result<otg::Profile1D>::success(qp);
                        if(valid_candidate(qr)) {
                            return qr;
                        }
                    }
                }
            }
        }
        return rt::Result<otg::Profile1D>::failure(rt::ErrorCode::infeasible);
    }

    // Plans a rest-to-rest scalar base profile strictly contained in [0, path_length]
    // and strictly within `limits` (verified by exact Rolle root isolation).
    // Fails closed with `infeasible` if no bounded profile exists.
    static rt::Result<otg::Profile1D> plan_rest_base_profile(
        double path_length, const otg::Limits1D &limits)
    {
        return plan_bounded_1d_profile({0.0, 0.0, 0.0}, path_length, path_length, limits);
    }

    // Direct tick-by-tick rest-start verification for uncertified short paths
    // (rest_dur + 2 <= MaxReplayCycles) within D07's inverse() call budget.
    static bool verify_rest_start_replay(const CartesianTakeoverInput &in,
                                         const otg::Profile1D &rest_profile,
                                         CartesianTakeoverCallCounts &calls,
                                         std::size_t max_inv_budget)
    {
        const std::size_t n = in.joint_count;
        const double L = in.path_length;
        const std::int64_t dur = rest_profile.duration_cycles();
        if(in.kinematics == nullptr || n < 2 || n > 3 || dur <= 0 ||
           dur + 2 > MaxReplayCycles ||
           calls.inverse + static_cast<std::size_t>(dur) > max_inv_budget ||
           !base_profile_within_bounds(rest_profile, L)) {
            return false;
        }
        const geom::Vec3 delta =
            resolved_delta(in.unit_direction, L, in.has_path_delta, in.path_delta);
        double q_prev[3] = {in.start_joints[0], in.start_joints[1], in.start_joints[2]};
        double v_prev[3] = {0.0, 0.0, 0.0};
        double a_prev[3] = {0.0, 0.0, 0.0};
        double q_cur[3] = {};
        for(std::int64_t k = 1; k <= dur + 2; ++k) {
            if(k <= dur) {
                const double s_raw =
                    otg::sample(rest_profile, rt::CycleTick::from_cycles(k)).position;
                const double s_k = s_raw < 0.0 ? 0.0 : (s_raw > L ? L : s_raw);
                const geom::Vec3 pt = eval_line_point(in.start_point, delta, L, s_k);
                ++calls.inverse;
                if(in.kinematics->inverse(pt, q_prev, n, q_cur) != rt::ErrorCode::ok) {
                    return false;
                }
                const double mg = in.kinematics->singularity_margin(q_cur, n);
                if(!std::isfinite(mg) || mg < in.min_singularity_margin) {
                    return false;
                }
            } else {
                for(std::size_t i = 0; i < n; ++i) q_cur[i] = q_prev[i];
            }
            for(std::size_t i = 0; i < n; ++i) {
                const MotionLimits &ml = in.member_limits[i];
                if(!inside_soft_limits(ml, q_cur[i])) {
                    return false;
                }
                const double vk = q_cur[i] - q_prev[i];
                const double ak = vk - v_prev[i];
                const double jk = ak - a_prev[i];
                const double v_tol = std::min(DynamicsTolerance, 1.0e-6 * ml.max_velocity);
                const double a_tol = std::min(DynamicsTolerance, 1.0e-6 * ml.max_acceleration);
                const double d_tol = std::min(DynamicsTolerance, 1.0e-6 * ml.max_deceleration);
                const double j_tol = std::min(DynamicsTolerance, 1.0e-6 * ml.max_jerk);
                if(!std::isfinite(vk) || !std::isfinite(ak) || !std::isfinite(jk) ||
                   std::fabs(vk) > ml.max_velocity + v_tol ||
                   ak > ml.max_acceleration + a_tol ||
                   ak < -ml.max_deceleration - d_tol ||
                   std::fabs(jk) > ml.max_jerk + j_tol) {
                    return false;
                }
                v_prev[i] = vk;
                a_prev[i] = ak;
                q_prev[i] = q_cur[i];
            }
        }
        return true;
    }

    // Dedicated replay-verified controlled stop while a Cartesian takeover
    // connector is active (D11). Never snaps active residuals to zero; tries
    // returning residuals to 0 first (landing on the line), then braking
    // residuals to a stationary rest offset inside soft limits, v/a/j,
    // singularity margin, and max_tcp_tube.
    static rt::ErrorCode plan_stop(const CartesianTakeoverStopInput &in,
                                   CartesianTakeoverStopPlan &plan_out)
    {
        constexpr std::int64_t MaxStopCycles = 256;
        plan_out = CartesianTakeoverStopPlan{};

        if(in.kinematics == nullptr || in.joint_count < 2 || in.joint_count > 3 ||
           in.kinematics->joint_count() != in.joint_count ||
           !std::isfinite(in.path_length) || in.path_length <= StateZeroTolerance ||
           !std::isfinite(in.max_tcp_tube) || in.max_tcp_tube <= 0.0 ||
           !std::isfinite(in.min_singularity_margin) || in.min_singularity_margin < 0.0 ||
           !otg::is_finite(in.live_base_state) ||
           !otg::is_finite(in.base_stop_limits) ||
           in.base_stop_limits.max_velocity <= 0.0 ||
           in.base_stop_limits.max_acceleration <= 0.0 ||
           in.base_stop_limits.max_deceleration <= 0.0 ||
           in.base_stop_limits.max_jerk <= 0.0) {
            return rt::ErrorCode::invalid_argument;
        }
        const std::size_t n = in.joint_count;
        const double L = in.path_length;
        const geom::Vec3 delta =
            resolved_delta(in.unit_direction, L, in.has_path_delta, in.path_delta);
        if(!kin::detail::is_finite_vec3(in.start_point) || !kin::detail::is_finite_vec3(delta)) {
            return rt::ErrorCode::invalid_argument;
        }
        const double path_tol = RelativeLimitTolerance * L;
        if(in.live_base_state.position < -path_tol ||
           in.live_base_state.position > L + path_tol) {
            return rt::ErrorCode::infeasible;
        }
        for(std::size_t i = 0; i < n; ++i) {
            if(!member_limits_valid(in.member_limits[i]) ||
               !std::isfinite(in.live_base_joints[i]) ||
               !std::isfinite(in.live_output_joints[i]) ||
               !std::isfinite(in.captured_velocity[i]) ||
               !std::isfinite(in.captured_acceleration[i]) ||
               !otg::is_finite(in.live_residuals[i])) {
                return rt::ErrorCode::invalid_argument;
            }
        }

        const otg::State1D s0 = in.live_base_state;
        const double s_clamped = s0.position < 0.0 ? 0.0 : (s0.position > L ? L : s0.position);

        // 1. Plan base deceleration along remaining [s0.position, L].
        otg::Profile1D base_stop{};
        std::int64_t base_dur = 0;
        double s_stop = s_clamped;
        const bool base_moving = s0.velocity != 0.0 || s0.acceleration != 0.0;
        if(base_moving) {
            const double rscale = 1.0 + RelativeLimitTolerance;
            if(s0.acceleration > in.base_stop_limits.max_acceleration * rscale ||
               s0.acceleration < -in.base_stop_limits.max_deceleration * rscale) {
                return rt::ErrorCode::infeasible;
            }
            otg::State1D s0_fit = s0;
            if(s0_fit.acceleration > in.base_stop_limits.max_acceleration) {
                s0_fit.acceleration = in.base_stop_limits.max_acceleration;
            } else if(s0_fit.acceleration < -in.base_stop_limits.max_deceleration) {
                s0_fit.acceleration = -in.base_stop_limits.max_deceleration;
            }
            otg::Limits1D blim = in.base_stop_limits;
            if(std::fabs(s0_fit.velocity) > blim.max_velocity) {
                blim.max_velocity = std::fabs(s0_fit.velocity);
            }
            double v_brake = s0_fit.velocity;
            double shift = 0.0;
            if(s0_fit.acceleration != 0.0) {
                const double zc = std::ceil(std::fabs(s0_fit.acceleration) / blim.max_jerk);
                v_brake += 0.5 * s0_fit.acceleration * zc;
                shift += s0_fit.velocity * zc + s0_fit.acceleration * zc * zc / 3.0;
            }
            if(v_brake < 0.0) v_brake = 0.0;
            const double d_min =
                shift + otg::detail::ramp_between(v_brake, 0.0, blim).distance;
            s_stop = s0_fit.position + d_min;
            if(s_stop < s_clamped) s_stop = s_clamped;
            if(s_stop > L) s_stop = L;

            const rt::Result<otg::Profile1D> bp =
                plan_fast_1d(s0_fit, s_stop, blim, MaxStopCycles);
            if(!bp) {
                return rt::ErrorCode::infeasible;
            }
            base_stop = bp.value();
            base_dur = base_stop.duration_cycles();
            if(base_dur <= 0 || base_dur > MaxStopCycles ||
               !base_profile_within_bounds(base_stop, L)) {
                return rt::ErrorCode::infeasible;
            }
        }

        // 2. Try residual stop options:
        //    mode 0: return residuals to exact 0.0 (stop on Cartesian line)
        //    mode 1: brake residuals to stationary offset inside TCP tube
        constexpr double kScales[2] = {0.95, 0.65};
        for(int mode = 0; mode < 2; ++mode) {
            for(double sc : kScales) {
                std::array<otg::Profile1D, 3> res_stops{};
                std::array<bool, 3> res_has_prof{};
                std::int64_t total_dur = base_dur;
                bool res_ok = true;

                for(std::size_t i = 0; i < n; ++i) {
                    const otg::State1D r0 = in.live_residuals[i];
                    const bool r_moving = r0.velocity != 0.0 || r0.acceleration != 0.0;
                    const bool r_offset = r0.position != 0.0;
                    if(!r_moving && (!r_offset || mode == 1)) {
                        // Already stationary (and either at 0 or holding rest offset).
                        if(r_offset) {
                            // Hold constant r0.position via trivial segment later.
                            res_has_prof[i] = false;
                        }
                        continue;
                    }
                    const MotionLimits &ml = in.member_limits[i];
                    const double v_req = std::fabs(r0.velocity) / ml.max_velocity;
                    const double a_lim = r0.acceleration >= 0.0 ? ml.max_acceleration
                                                                : ml.max_deceleration;
                    const double a_req = std::fabs(r0.acceleration) / a_lim;
                    double rho = std::max(sc, std::max(v_req, a_req) + 1.0e-4);
                    if(rho > 1.0) rho = 1.0;
                    otg::Limits1D rlim{
                        ml.max_velocity * rho,
                        ml.max_acceleration * rho,
                        ml.max_deceleration * rho,
                        ml.max_jerk * rho,
                    };
                    const double rscale = 1.0 + RelativeLimitTolerance;
                    if(r0.acceleration > rlim.max_acceleration * rscale ||
                       r0.acceleration < -rlim.max_deceleration * rscale) {
                        res_ok = false;
                        break;
                    }
                    otg::State1D r0_fit = r0;
                    if(r0_fit.acceleration > rlim.max_acceleration) {
                        r0_fit.acceleration = rlim.max_acceleration;
                    } else if(r0_fit.acceleration < -rlim.max_deceleration) {
                        r0_fit.acceleration = -rlim.max_deceleration;
                    }
                    if(std::fabs(r0_fit.velocity) > rlim.max_velocity) {
                        rlim.max_velocity = std::fabs(r0_fit.velocity);
                    }

                    double r_target = 0.0;
                    if(mode == 1) {
                        double vr = r0_fit.velocity;
                        double rshift = 0.0;
                        if(r0_fit.acceleration != 0.0) {
                            const double zc = std::ceil(std::fabs(r0_fit.acceleration) / rlim.max_jerk);
                            vr += 0.5 * r0_fit.acceleration * zc;
                            rshift += r0_fit.velocity * zc + r0_fit.acceleration * zc * zc / 3.0;
                        }
                        r_target = r0_fit.position + rshift +
                                   otg::detail::ramp_between(vr, 0.0, rlim).distance;
                    }
                    const rt::Result<otg::Profile1D> rp =
                        plan_fast_1d(r0_fit, r_target, rlim, MaxStopCycles);
                    if(!rp) {
                        res_ok = false;
                        break;
                    }
                    const std::int64_t rd = rp.value().duration_cycles();
                    if(rd <= 0 || rd > MaxStopCycles) {
                        res_ok = false;
                        break;
                    }
                    res_stops[i] = rp.value();
                    res_has_prof[i] = true;
                    if(rd > total_dur) total_dur = rd;
                }
                if(!res_ok) continue;
                if(total_dur <= 0) total_dur = 1;

                // Ensure base_stop has a valid profile even when base was already stationary,
                // and ensure stationary non-zero residuals hold their constant offset.
                otg::Profile1D base_final = base_stop;
                if(base_dur == 0) {
                    otg::Profile1D hold{};
                    if(hold.add_segment(otg::make_quintic_segment(
                           {s_clamped, 0.0, 0.0}, {s_clamped, 0.0, 0.0}, total_dur)) !=
                       rt::ErrorCode::ok) {
                        continue;
                    }
                    base_final = hold;
                }
                for(std::size_t i = 0; i < n; ++i) {
                    if(!res_has_prof[i] && in.live_residuals[i].position != 0.0) {
                        otg::Profile1D hold{};
                        const double p = in.live_residuals[i].position;
                        if(hold.add_segment(otg::make_quintic_segment(
                               {p, 0.0, 0.0}, {p, 0.0, 0.0}, total_dur)) == rt::ErrorCode::ok) {
                            res_stops[i] = hold;
                            res_has_prof[i] = true;
                        }
                    }
                }

                // 3. Full tick-by-tick replay verification over k = 1 .. total_dur + 2.
                double q_base_prev[3] = {
                    in.live_base_joints[0], in.live_base_joints[1], in.live_base_joints[2]};
                double q_out_prev[3] = {
                    in.live_output_joints[0], in.live_output_joints[1], in.live_output_joints[2]};
                double v_out_prev[3] = {
                    in.captured_velocity[0], in.captured_velocity[1], in.captured_velocity[2]};
                double a_out_prev[3] = {
                    in.captured_acceleration[0], in.captured_acceleration[1], in.captured_acceleration[2]};
                double q_base_cur[3] = {};
                double q_out_cur[3] = {};
                double peak_tube = 0.0;
                bool replay_ok = true;

                for(std::int64_t k = 1; k <= total_dur + 2; ++k) {
                    double s_k = s_stop;
                    if(k <= base_final.duration_cycles()) {
                        const double sp =
                            otg::sample(base_final, rt::CycleTick::from_cycles(k)).position;
                        if(!std::isfinite(sp) || sp < -path_tol || sp > L + path_tol) {
                            replay_ok = false;
                            break;
                        }
                        s_k = sp < 0.0 ? 0.0 : (sp > L ? L : sp);
                    }
                    const geom::Vec3 x_base_k = eval_line_point(in.start_point, delta, L, s_k);
                    if(k <= total_dur) {
                        if(in.kinematics->inverse(x_base_k, q_base_prev, n, q_base_cur) !=
                           rt::ErrorCode::ok) {
                            replay_ok = false;
                            break;
                        }
                        const double bm = in.kinematics->singularity_margin(q_base_cur, n);
                        if(!std::isfinite(bm) || bm < in.min_singularity_margin) {
                            replay_ok = false;
                            break;
                        }
                    } else {
                        for(std::size_t i = 0; i < n; ++i) q_base_cur[i] = q_base_prev[i];
                    }

                    for(std::size_t i = 0; i < n; ++i) {
                        const double r_off =
                            res_has_prof[i]
                                ? otg::sample(res_stops[i], rt::CycleTick::from_cycles(k)).position
                                : 0.0;
                        q_out_cur[i] = q_base_cur[i] + r_off;
                        if(!inside_soft_limits(in.member_limits[i], q_out_cur[i])) {
                            replay_ok = false;
                            break;
                        }
                    }
                    if(!replay_ok) break;

                    const double om = in.kinematics->singularity_margin(q_out_cur, n);
                    if(!std::isfinite(om) || om < in.min_singularity_margin) {
                        replay_ok = false;
                        break;
                    }

                    for(std::size_t i = 0; i < n; ++i) {
                        const double vk = q_out_cur[i] - q_out_prev[i];
                        const double ak = vk - v_out_prev[i];
                        const double jk = ak - a_out_prev[i];
                        const MotionLimits &ml = in.member_limits[i];
                        if(!discrete_member_within_limits(ml, vk, ak, jk)) {
                            replay_ok = false;
                            break;
                        }
                        v_out_prev[i] = vk;
                        a_out_prev[i] = ak;
                    }
                    if(!replay_ok) break;

                    if(k <= total_dur) {
                        geom::Vec3 x_act{};
                        if(in.kinematics->forward(q_out_cur, n, x_act) != rt::ErrorCode::ok) {
                            replay_ok = false;
                            break;
                        }
                        const double err = kin::detail::norm3_safe(
                            x_act.x - x_base_k.x, x_act.y - x_base_k.y, x_act.z - x_base_k.z);
                        const double tube_tol = std::min(1.0e-12, RelativeLimitTolerance * in.max_tcp_tube);
                        if(!std::isfinite(err) || err > in.max_tcp_tube + tube_tol) {
                            replay_ok = false;
                            break;
                        }
                        if(err > peak_tube) peak_tube = err;
                    }

                    for(std::size_t i = 0; i < n; ++i) {
                        q_base_prev[i] = q_base_cur[i];
                        q_out_prev[i] = q_out_cur[i];
                    }
                }
                if(!replay_ok) continue;

                plan_out.base_profile = base_final;
                plan_out.residual_profiles = res_stops;
                plan_out.duration = total_dur;
                plan_out.tcp_tube = peak_tube;
                return rt::ErrorCode::ok;
            }
        }
        return rt::ErrorCode::infeasible;
    }
};

} // namespace plcopen::core::axis
