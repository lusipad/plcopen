#pragma once

// Y3 TOPP-RA executor integration (algorithm contract §3).
//
// Bridge between TOPP planning-domain solvers (return optimal_time) and
// the RT-domain executor (needs Profile1D with integer-tick segments).
//
// Pipeline:
//   1. TOPP solver → ToppTimedResult (optimal_time, velocity profile)
//   2. build_topp_timed_profile() → Profile1D via solve_fixed_time
//   3. verify_joint_limits() → check per-axis limits along the path
//   4. sample_profiled_path() → RT sampling (existing infrastructure)
//
// The scalar Profile1D distributes time uniformly (curvature-unaware).
// TOPP's value is the globally optimal duration — joint-limit safety
// is verified post-hoc at grid points, with fallback to scalar OTG.

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "geom/geometry.h"
#include "otg/profile1d.h"
#include "otg/time_optimal.h"
#include "plan/topp.h"
#include "plan/topp_jerk.h"
#include "rt/error.h"

namespace plcopen::core::plan
{

struct ToppVelocityProfile
{
    static constexpr int MaxGrid = 1024;
    double sdot_sq[MaxGrid] = {};
    double cumulative_time[MaxGrid] = {};
    int grid_points = 0;
    double ds = 0.0;
    double path_length = 0.0;
    double optimal_time = 0.0;
    std::int64_t quantized_cycles = 0;

    double sdot_at(int k) const
    {
        if(k < 0 || k >= grid_points) {
            return 0.0;
        }
        return std::sqrt(std::max(sdot_sq[k], 0.0));
    }

    double interpolate_sdot(double s) const
    {
        if(ds <= 0.0 || grid_points < 2) {
            return 0.0;
        }
        const double fk = s / ds;
        const int k = static_cast<int>(fk);
        if(k < 0) {
            return sdot_at(0);
        }
        if(k >= grid_points - 1) {
            return sdot_at(grid_points - 1);
        }
        const double t = fk - static_cast<double>(k);
        return (1.0 - t) * sdot_at(k) + t * sdot_at(k + 1);
    }
};

namespace topp_executor_detail
{

inline bool valid_l1_limits(const ToppAxisLimits limits[3])
{
    for(int i = 0; i < 3; ++i) {
        if(!std::isfinite(limits[i].max_velocity) || limits[i].max_velocity < 0.0 ||
           !std::isfinite(limits[i].max_acceleration) || limits[i].max_acceleration < 0.0) {
            return false;
        }
    }
    return true;
}

inline bool valid_l2_limits(const ToppJerkAxisLimits limits[3])
{
    for(int i = 0; i < 3; ++i) {
        if(!std::isfinite(limits[i].max_velocity) || limits[i].max_velocity < 0.0 ||
           !std::isfinite(limits[i].max_acceleration) || limits[i].max_acceleration < 0.0 ||
           !std::isfinite(limits[i].max_jerk) || limits[i].max_jerk < 0.0) {
            return false;
        }
    }
    return true;
}

inline rt::Result<ToppVelocityProfile> finalize_topp_profile(
    const double x_profile[],
    int grid_size,
    double ds,
    double path_length)
{
    if(grid_size < 2 || grid_size + 1 > ToppVelocityProfile::MaxGrid ||
       !std::isfinite(ds) || ds <= 0.0 || !std::isfinite(path_length) || path_length <= 0.0) {
        return rt::Result<ToppVelocityProfile>::failure(
            rt::ErrorCode::invalid_argument);
    }
    ToppVelocityProfile vp{};
    vp.cumulative_time[0] = 0.0;
    double total_time = 0.0;
    for(int k = 0; k < grid_size; ++k) {
        if(!std::isfinite(x_profile[k]) || !std::isfinite(x_profile[k + 1])) {
            return rt::Result<ToppVelocityProfile>::failure(
                rt::ErrorCode::infeasible);
        }
        const double sd_k = std::sqrt(std::max(x_profile[k], 0.0));
        const double sd_k1 = std::sqrt(std::max(x_profile[k + 1], 0.0));
        const double sum = sd_k + sd_k1;
        if(sum < 1e-30) {
            return rt::Result<ToppVelocityProfile>::failure(
                rt::ErrorCode::infeasible);
        }
        total_time += 2.0 * ds / sum;
        if(!std::isfinite(total_time) || total_time > 9.0e15) {
            return rt::Result<ToppVelocityProfile>::failure(
                rt::ErrorCode::infeasible);
        }
        vp.cumulative_time[k + 1] = total_time;
    }
    if(!std::isfinite(total_time) || total_time <= 0.0 || total_time > 9.0e15) {
        return rt::Result<ToppVelocityProfile>::failure(
            rt::ErrorCode::infeasible);
    }
    for(int k = 0; k <= grid_size; ++k) {
        vp.sdot_sq[k] = std::max(x_profile[k], 0.0);
    }
    vp.grid_points = grid_size + 1;
    vp.ds = ds;
    vp.path_length = path_length;
    vp.optimal_time = total_time;
    vp.quantized_cycles = std::max<std::int64_t>(
        1, static_cast<std::int64_t>(std::ceil(total_time)));
    return rt::Result<ToppVelocityProfile>::success(vp);
}

inline rt::Result<ToppVelocityProfile> solve_topp_profile_l1(
    const geom::PathSegment &path,
    const ToppAxisLimits limits[3],
    int grid_size)
{
    if(grid_size < 2 || !valid_l1_limits(limits)) {
        return rt::Result<ToppVelocityProfile>::failure(
            rt::ErrorCode::invalid_argument);
    }
    const double L = path.length();
    if(L <= 0.0) {
        ToppVelocityProfile vp{};
        vp.grid_points = 1;
        return rt::Result<ToppVelocityProfile>::success(vp);
    }

    constexpr int MaxGrid = ToppVelocityProfile::MaxGrid;
    if(grid_size + 1 > MaxGrid) {
        return rt::Result<ToppVelocityProfile>::failure(
            rt::ErrorCode::invalid_argument);
    }

    const int N = grid_size;
    const double ds = L / static_cast<double>(N);

    double x_mvc[MaxGrid];
    geom::Vec3 qs[MaxGrid];
    geom::Vec3 qss[MaxGrid];

    for(int k = 0; k <= N; ++k) {
        const double s = ds * static_cast<double>(k);
        qs[k] = path.path_derivative(s);
        qss[k] = path.path_second_derivative(s);

        double mvc = topp_detail::velocity_limit_squared(qs[k], limits);
        const double cs[3] = {qs[k].x, qs[k].y, qs[k].z};
        const double css[3] = {qss[k].x, qss[k].y, qss[k].z};
        for(int i = 0; i < 3; ++i) {
            mvc = std::min(mvc,
                           topp_detail::acceleration_velocity_limit(
                               cs[i], css[i], limits[i].max_acceleration));
        }
        mvc = std::min(mvc,
                       topp_detail::cross_axis_velocity_limit(cs, css, limits));
        x_mvc[k] = mvc;
    }

    double x_back[MaxGrid];
    x_back[N] = 0.0;
    for(int k = N - 1; k >= 0; --k) {
        const double cs[3] = {qs[k].x, qs[k].y, qs[k].z};
        const double css[3] = {qss[k].x, qss[k].y, qss[k].z};
        double x_max = 1e30;
        for(int i = 0; i < 3; ++i) {
            x_max = std::min(x_max,
                             topp_detail::axis_backward_reach(
                                 cs[i], css[i], limits[i].max_acceleration,
                                 x_back[k + 1], ds));
        }
        x_max = std::min(x_max, x_mvc[k]);
        x_back[k] = std::max(x_max, 0.0);
    }

    double x_fwd[MaxGrid];
    x_fwd[0] = 0.0;
    for(int k = 0; k < N; ++k) {
        const double cs[3] = {qs[k].x, qs[k].y, qs[k].z};
        const double css[3] = {qss[k].x, qss[k].y, qss[k].z};
        double x_next = 1e30;
        for(int i = 0; i < 3; ++i) {
            x_next = std::min(x_next,
                              topp_detail::axis_forward_reach(
                                  cs[i], css[i], limits[i].max_acceleration,
                                  x_fwd[k], ds));
        }
        x_next = std::min(x_next, x_back[k + 1]);
        x_next = std::min(x_next, x_mvc[k + 1]);
        x_fwd[k + 1] = std::max(x_next, 0.0);
    }

    return finalize_topp_profile(x_fwd, N, ds, L);
}

inline bool enforce_feasible_accel_state(
    const double q_s[3],
    const double q_ss[3],
    const ToppJerkAxisLimits limits[3],
    double x_prev,
    double ds,
    double &x_next,
    double &a_next)
{
    x_next = std::max(x_next, 0.0);
    auto ai = topp_jerk_detail::acceleration_interval(q_s, q_ss, x_next, limits);
    if(!ai.feasible()) {
        double scale = 1.0 - 1e-9;
        for(int attempt = 0; attempt < 8 && !ai.feasible(); ++attempt) {
            x_next *= scale;
            ai = topp_jerk_detail::acceleration_interval(q_s, q_ss, x_next, limits);
            scale *= 0.99;
        }
        if(!ai.feasible()) {
            return false;
        }
        a_next = (x_next - x_prev) / (2.0 * ds);
    }
    a_next = std::max(a_next, ai.lo);
    a_next = std::min(a_next, ai.hi);
    return true;
}

// Layer 2 jerk-shaped phase-plane velocity envelope (KB-062 symmetric S-curve
// forward/backward sweep projected into L1 velocity + acceleration reachability).
// Note: piecewise-constant-acceleration sampling guarantees velocity and total
// acceleration (including centripetal q_ss*sdot^2) bounds across all grid cells,
// while continuous-time C2 jerk continuity across phase-plane switch/grid
// junctions is NOT claimed.
inline rt::Result<ToppVelocityProfile> solve_topp_profile_l2_jerk(
    const geom::PathSegment &path,
    const ToppJerkAxisLimits limits[3],
    int grid_size)
{
    if(grid_size < 2 || !valid_l2_limits(limits)) {
        return rt::Result<ToppVelocityProfile>::failure(
            rt::ErrorCode::invalid_argument);
    }
    const double L = path.length();
    if(L <= 0.0) {
        ToppVelocityProfile vp{};
        vp.grid_points = 1;
        return rt::Result<ToppVelocityProfile>::success(vp);
    }

    constexpr int MaxGrid = ToppVelocityProfile::MaxGrid;
    if(grid_size + 1 > MaxGrid) {
        return rt::Result<ToppVelocityProfile>::failure(
            rt::ErrorCode::invalid_argument);
    }

    const int N = grid_size;
    const double ds = L / static_cast<double>(N);

    ToppAxisLimits l1[3];
    for(int i = 0; i < 3; ++i) {
        l1[i] = {limits[i].max_velocity, limits[i].max_acceleration};
    }

    double x_mvc[MaxGrid];
    double qs_arr[MaxGrid][3];
    double qss_arr[MaxGrid][3];
    double qsss_arr[MaxGrid][3];

    for(int k = 0; k <= N; ++k) {
        const double s = ds * static_cast<double>(k);
        const geom::Vec3 q_s = path.path_derivative(s);
        const geom::Vec3 q_ss = path.path_second_derivative(s);
        const geom::Vec3 q_sss = path.path_third_derivative(s);

        qs_arr[k][0] = q_s.x;
        qs_arr[k][1] = q_s.y;
        qs_arr[k][2] = q_s.z;
        qss_arr[k][0] = q_ss.x;
        qss_arr[k][1] = q_ss.y;
        qss_arr[k][2] = q_ss.z;
        qsss_arr[k][0] = q_sss.x;
        qsss_arr[k][1] = q_sss.y;
        qsss_arr[k][2] = q_sss.z;

        double mvc = topp_detail::velocity_limit_squared(q_s, l1);
        for(int i = 0; i < 3; ++i) {
            mvc = std::min(mvc,
                           topp_detail::acceleration_velocity_limit(
                               qs_arr[k][i], qss_arr[k][i], l1[i].max_acceleration));
        }
        mvc = std::min(mvc,
                       topp_detail::cross_axis_velocity_limit(
                           qs_arr[k], qss_arr[k], l1));
        x_mvc[k] = mvc;
    }

    // L1 acceleration reachability envelope so interval transitions stay
    // feasible under centripetal + tangential acceleration bounds.
    double x_l1_back[MaxGrid];
    x_l1_back[N] = 0.0;
    for(int k = N - 1; k >= 0; --k) {
        double x_max = 1e30;
        for(int i = 0; i < 3; ++i) {
            x_max = std::min(x_max,
                             topp_detail::axis_backward_reach(
                                 qs_arr[k][i], qss_arr[k][i], l1[i].max_acceleration,
                                 x_l1_back[k + 1], ds));
        }
        x_l1_back[k] = std::max(std::min(x_max, x_mvc[k]), 0.0);
    }

    double x_l1_fwd[MaxGrid];
    x_l1_fwd[0] = 0.0;
    for(int k = 0; k < N; ++k) {
        double x_next = 1e30;
        for(int i = 0; i < 3; ++i) {
            x_next = std::min(x_next,
                              topp_detail::axis_forward_reach(
                                  qs_arr[k][i], qss_arr[k][i], l1[i].max_acceleration,
                                  x_l1_fwd[k], ds));
        }
        x_next = std::min(x_next, x_l1_back[k + 1]);
        x_l1_fwd[k + 1] = std::max(std::min(x_next, x_mvc[k + 1]), 0.0);
    }

    double x_fwd[MaxGrid];
    double a_fwd[MaxGrid];
    x_fwd[0] = 0.0;
    a_fwd[0] = 0.0;
    for(int k = 0; k < N; ++k) {
        const double v_k = std::sqrt(std::max(x_fwd[k], 0.0));
        double x_next = 0.0;
        double a_next = 0.0;
        if(v_k < 1e-15) {
            const double j_eff =
                topp_jerk_detail::effective_jerk_max(qs_arr[k], limits);
            const double a_eff =
                topp_jerk_detail::effective_accel_max(qs_arr[k], limits);
            if(j_eff <= 1e-30 || a_eff <= 1e-30) {
                return rt::Result<ToppVelocityProfile>::failure(
                    rt::ErrorCode::infeasible);
            }
            const auto su = topp_jerk_detail::scurve_startup(ds, j_eff, a_eff);
            x_next = su.x;
            a_next = su.a;
        } else {
            x_next = x_fwd[k] + 2.0 * a_fwd[k] * ds;
            const auto ji = topp_jerk_detail::jerk_interval(
                qs_arr[k], qss_arr[k], qsss_arr[k],
                x_fwd[k], a_fwd[k], limits);
            const double j = ji.feasible() ? ji.hi : 0.0;
            a_next = a_fwd[k] + j * ds / v_k;
        }
        if(x_next > x_l1_fwd[k + 1]) {
            x_next = x_l1_fwd[k + 1];
            a_next = (x_next - x_fwd[k]) / (2.0 * ds);
        }
        if(!enforce_feasible_accel_state(
               qs_arr[k + 1], qss_arr[k + 1], limits, x_fwd[k], ds, x_next, a_next)) {
            return rt::Result<ToppVelocityProfile>::failure(
                rt::ErrorCode::infeasible);
        }
        x_fwd[k + 1] = x_next;
        a_fwd[k + 1] = a_next;
    }

    double x_dec[MaxGrid];
    double a_dec[MaxGrid];
    x_dec[N] = 0.0;
    a_dec[N] = 0.0;
    for(int k = N - 1; k >= 0; --k) {
        const double v_prev = std::sqrt(std::max(x_dec[k + 1], 0.0));
        double x_next = 0.0;
        double a_next = 0.0;
        if(v_prev < 1e-15) {
            const double j_eff =
                topp_jerk_detail::effective_jerk_max(qs_arr[k + 1], limits);
            const double a_eff =
                topp_jerk_detail::effective_accel_max(qs_arr[k + 1], limits);
            if(j_eff <= 1e-30 || a_eff <= 1e-30) {
                return rt::Result<ToppVelocityProfile>::failure(
                    rt::ErrorCode::infeasible);
            }
            const auto su = topp_jerk_detail::scurve_startup(ds, j_eff, a_eff);
            x_next = su.x;
            a_next = su.a;
        } else {
            x_next = x_dec[k + 1] + 2.0 * a_dec[k + 1] * ds;
            const double qs_r[3] = {
                -qs_arr[k + 1][0], -qs_arr[k + 1][1], -qs_arr[k + 1][2]};
            const double qsss_r[3] = {
                -qsss_arr[k + 1][0], -qsss_arr[k + 1][1], -qsss_arr[k + 1][2]};
            const auto ji = topp_jerk_detail::jerk_interval(
                qs_r, qss_arr[k + 1], qsss_r,
                x_dec[k + 1], a_dec[k + 1], limits);
            const double j = ji.feasible() ? ji.hi : 0.0;
            a_next = a_dec[k + 1] + j * ds / v_prev;
        }
        if(x_next > x_l1_back[k]) {
            x_next = x_l1_back[k];
            a_next = (x_next - x_dec[k + 1]) / (2.0 * ds);
        }
        const double qs_out[3] = {
            -qs_arr[k][0], -qs_arr[k][1], -qs_arr[k][2]};
        if(!enforce_feasible_accel_state(
               qs_out, qss_arr[k], limits, x_dec[k + 1], ds, x_next, a_next)) {
            return rt::Result<ToppVelocityProfile>::failure(
                rt::ErrorCode::infeasible);
        }
        x_dec[k] = x_next;
        a_dec[k] = a_next;
    }

    double x_min[MaxGrid];
    for(int k = 0; k <= N; ++k) {
        x_min[k] = std::min({x_fwd[k], x_dec[k], x_l1_fwd[k], x_l1_back[k]});
    }
    // Final L1 backward + forward projection ensures every grid interval
    // transition across the forward/backward switch point remains strictly
    // inside velocity and centripetal+tangential acceleration bounds.
    x_min[N] = 0.0;
    for(int k = N - 1; k >= 0; --k) {
        double x_max = x_min[k];
        for(int i = 0; i < 3; ++i) {
            x_max = std::min(x_max,
                             topp_detail::axis_backward_reach(
                                 qs_arr[k][i], qss_arr[k][i], l1[i].max_acceleration,
                                 x_min[k + 1], ds));
        }
        x_min[k] = std::max(x_max, 0.0);
    }
    x_min[0] = 0.0;
    for(int k = 0; k < N; ++k) {
        double x_max = x_min[k + 1];
        for(int i = 0; i < 3; ++i) {
            x_max = std::min(x_max,
                             topp_detail::axis_forward_reach(
                                 qs_arr[k][i], qss_arr[k][i], l1[i].max_acceleration,
                                 x_min[k], ds));
        }
        x_min[k + 1] = std::max(x_max, 0.0);
    }
    return finalize_topp_profile(x_min, N, ds, L);
}

inline otg::State1D sample_topp_cycle_unchecked(
    const ToppVelocityProfile &vp,
    rt::CycleTick tick)
{
    const std::int64_t m = tick.cycles();
    if(m <= 0) {
        return {0.0, 0.0, 0.0};
    }
    if(m >= vp.quantized_cycles) {
        return {vp.path_length, 0.0, 0.0};
    }

    const double total_time = vp.cumulative_time[vp.grid_points - 1];
    const double eta = total_time / static_cast<double>(vp.quantized_cycles);
    const double tau = static_cast<double>(m) * eta;

    int lo = 0;
    int hi = vp.grid_points - 2;
    while(lo < hi) {
        const int mid = lo + (hi - lo + 1) / 2;
        if(vp.cumulative_time[mid] <= tau) {
            lo = mid;
        } else {
            hi = mid - 1;
        }
    }

    const double span = vp.cumulative_time[lo + 1] - vp.cumulative_time[lo];
    const double sd_0 = vp.sdot_at(lo);
    const double sd_1 = vp.sdot_at(lo + 1);
    const double a_s = span > 0.0 ? (sd_1 - sd_0) / span : 0.0;
    const double step_u = tau - vp.cumulative_time[lo];
    const double s_base = vp.ds * static_cast<double>(lo);
    double s = s_base + sd_0 * step_u + 0.5 * a_s * step_u * step_u;
    if(s < 0.0) {
        s = 0.0;
    } else if(s > vp.path_length) {
        s = vp.path_length;
    }
    const double sdot_cycle = eta * (sd_0 + a_s * step_u);
    const double sddot_cycle = eta * eta * a_s;
    return {s, sdot_cycle, sddot_cycle};
}

} // namespace topp_executor_detail

struct ToppJointSample
{
    geom::Vec3 position{};
    geom::Vec3 velocity{};
    geom::Vec3 acceleration{};
};

inline bool is_valid_topp_profile(const ToppVelocityProfile &vp)
{
    if(vp.grid_points < 2 || vp.grid_points > ToppVelocityProfile::MaxGrid ||
       vp.quantized_cycles <= 0 || !std::isfinite(vp.path_length) ||
       vp.path_length <= 0.0 || !std::isfinite(vp.ds) || vp.ds <= 0.0 ||
       !std::isfinite(vp.optimal_time) || vp.optimal_time <= 0.0 ||
       vp.optimal_time > 9.0e15 ||
       !std::isfinite(vp.cumulative_time[0]) || vp.cumulative_time[0] < 0.0 ||
       !std::isfinite(vp.sdot_sq[0]) || vp.sdot_sq[0] < 0.0) {
        return false;
    }
    for(int k = 0; k + 1 < vp.grid_points; ++k) {
        if(!std::isfinite(vp.cumulative_time[k + 1]) ||
           vp.cumulative_time[k + 1] <= vp.cumulative_time[k] ||
           !std::isfinite(vp.sdot_sq[k + 1]) || vp.sdot_sq[k + 1] < 0.0) {
            return false;
        }
    }
    const double total = vp.cumulative_time[vp.grid_points - 1];
    if(!std::isfinite(total) || total <= 0.0 ||
       std::fabs(total - vp.optimal_time) > 1e-6 * std::max(1.0, vp.optimal_time)) {
        return false;
    }
    return true;
}

inline otg::State1D sample_topp_cycle(const ToppVelocityProfile &vp, rt::CycleTick tick)
{
    if(!is_valid_topp_profile(vp)) {
        return {};
    }
    return topp_executor_detail::sample_topp_cycle_unchecked(vp, tick);
}

inline ToppJointSample sample_topp_joint_state(
    const geom::PathSegment &path,
    const ToppVelocityProfile &vp,
    rt::CycleTick tick)
{
    if(path.length() <= 0.0) {
        return {};
    }
    const otg::State1D scalar = sample_topp_cycle(vp, tick);
    const geom::Vec3 pos = path.sample(scalar.position);
    const geom::Vec3 q_s = path.path_derivative(scalar.position);
    const geom::Vec3 q_ss = path.path_second_derivative(scalar.position);
    const geom::Vec3 vel = q_s * scalar.velocity;
    const geom::Vec3 acc =
        q_ss * (scalar.velocity * scalar.velocity) + q_s * scalar.acceleration;
    return {pos, vel, acc};
}

// Planning-domain post-hoc verifier for a curvature-aware ToppVelocityProfile.
// Default tolerance = 1.02 accounts for finite-grid phase-plane discretization
// margin; strict hardware callers should scale limits or pass tolerance = 1.0.
// Verification work is resource-bounded to at most MaxVerifySamples ticks plus
// all grid-node transition ticks, using O(log N) binary search per sample.
inline bool verify_topp_joint_limits(
    const geom::PathSegment &path,
    const ToppVelocityProfile &vp,
    const ToppAxisLimits limits[3],
    double tolerance = 1.02)
{
    if(!std::isfinite(tolerance) || tolerance <= 0.0 ||
       !topp_executor_detail::valid_l1_limits(limits)) {
        return false;
    }
    const double length = path.length();
    if(length <= 0.0) {
        return vp.path_length == 0.0 && vp.quantized_cycles == 0;
    }
    if(!is_valid_topp_profile(vp)) {
        return false;
    }
    if(std::fabs(vp.path_length - length) > 1e-9 * std::max(1.0, length)) {
        return false;
    }

    auto check_tick = [&](std::int64_t m) -> bool {
        const otg::State1D scalar =
            topp_executor_detail::sample_topp_cycle_unchecked(
                vp, rt::CycleTick::from_cycles(m));
        const geom::Vec3 q_s = path.path_derivative(scalar.position);
        const geom::Vec3 q_ss = path.path_second_derivative(scalar.position);
        const geom::Vec3 vel_v = q_s * scalar.velocity;
        const geom::Vec3 acc_v =
            q_ss * (scalar.velocity * scalar.velocity) + q_s * scalar.acceleration;
        const double vel[3] = {vel_v.x, vel_v.y, vel_v.z};
        const double acc[3] = {acc_v.x, acc_v.y, acc_v.z};
        for(int i = 0; i < 3; ++i) {
            if(!std::isfinite(vel[i]) || !std::isfinite(acc[i])) {
                return false;
            }
            if(limits[i].max_velocity > 0.0 &&
               std::fabs(vel[i]) > limits[i].max_velocity * tolerance) {
                return false;
            }
            if(limits[i].max_acceleration > 0.0 &&
               std::fabs(acc[i]) > limits[i].max_acceleration * tolerance) {
                return false;
            }
        }
        return true;
    };

    constexpr std::int64_t MaxVerifySamples = 100000;
    const std::int64_t stride =
        vp.quantized_cycles > MaxVerifySamples
            ? (vp.quantized_cycles / MaxVerifySamples + 1)
            : 1;
    for(std::int64_t m = 0; m <= vp.quantized_cycles; m += stride) {
        if(!check_tick(m)) {
            return false;
        }
    }
    if(!check_tick(vp.quantized_cycles)) {
        return false;
    }
    if(stride > 1) {
        const double total_time = vp.cumulative_time[vp.grid_points - 1];
        const double inv_eta = static_cast<double>(vp.quantized_cycles) / total_time;
        for(int k = 1; k + 1 < vp.grid_points; ++k) {
            const std::int64_t m = static_cast<std::int64_t>(
                std::llround(vp.cumulative_time[k] * inv_eta));
            if(m >= 0 && m <= vp.quantized_cycles && !check_tick(m)) {
                return false;
            }
        }
    }
    return true;
}

// Compute effective scalar limits from per-axis limits and worst-case tangent
// envelope across 17 uniform samples along the path.
inline otg::Limits1D effective_scalar_limits(
    const geom::PathSegment &path,
    const ToppAxisLimits limits[3])
{
    double worst_qs[3] = {0.0, 0.0, 0.0};
    const double length = path.length();
    if(length > 0.0) {
        constexpr int Samples = 16;
        for(int k = 0; k <= Samples; ++k) {
            const double s = length * static_cast<double>(k) / static_cast<double>(Samples);
            const geom::Vec3 q_s = path.path_derivative(s);
            worst_qs[0] = std::max(worst_qs[0], std::fabs(q_s.x));
            worst_qs[1] = std::max(worst_qs[1], std::fabs(q_s.y));
            worst_qs[2] = std::max(worst_qs[2], std::fabs(q_s.z));
        }
    }

    double v_eff = 1e30;
    double a_eff = 1e30;
    for(int i = 0; i < 3; ++i) {
        const double a = worst_qs[i];
        if(a > 1e-15) {
            if(limits[i].max_velocity > 0.0) {
                v_eff = std::min(v_eff, limits[i].max_velocity / a);
            }
            a_eff = std::min(a_eff, limits[i].max_acceleration / a);
        }
    }
    if(v_eff > 1e29) {
        v_eff = 1.0;
    }
    if(a_eff > 1e29) {
        a_eff = 1.0;
    }

    return {v_eff, a_eff, a_eff, a_eff * a_eff / std::max(v_eff * 0.01, 1e-15)};
}

inline otg::Limits1D effective_scalar_limits(
    const geom::PathSegment &path,
    const ToppJerkAxisLimits limits[3])
{
    double worst_qs[3] = {0.0, 0.0, 0.0};
    const double length = path.length();
    if(length > 0.0) {
        constexpr int Samples = 16;
        for(int k = 0; k <= Samples; ++k) {
            const double s = length * static_cast<double>(k) / static_cast<double>(Samples);
            const geom::Vec3 q_s = path.path_derivative(s);
            worst_qs[0] = std::max(worst_qs[0], std::fabs(q_s.x));
            worst_qs[1] = std::max(worst_qs[1], std::fabs(q_s.y));
            worst_qs[2] = std::max(worst_qs[2], std::fabs(q_s.z));
        }
    }

    double v_eff = 1e30;
    double a_eff = 1e30;
    double j_eff = 1e30;
    for(int i = 0; i < 3; ++i) {
        const double a = worst_qs[i];
        if(a > 1e-15) {
            if(limits[i].max_velocity > 0.0) {
                v_eff = std::min(v_eff, limits[i].max_velocity / a);
            }
            a_eff = std::min(a_eff, limits[i].max_acceleration / a);
            j_eff = std::min(j_eff, limits[i].max_jerk / a);
        }
    }
    if(v_eff > 1e29) {
        v_eff = 1.0;
    }
    if(a_eff > 1e29) {
        a_eff = 1.0;
    }
    if(j_eff > 1e29) {
        j_eff = a_eff * 10.0;
    }

    return {v_eff, a_eff, a_eff, j_eff};
}

// Verify that the Profile1D trajectory respects per-axis joint limits
// when mapped through the given path geometry.
// Returns true if all sampled points are within tolerance.
inline bool verify_joint_limits(
    const otg::Profile1D &profile,
    const geom::PathSegment &path,
    const ToppAxisLimits limits[3],
    int num_samples = 64,
    double tolerance = 1.01)
{
    const std::int64_t total = profile.duration_cycles();
    if(total <= 0) {
        return true;
    }

    const int step = std::max(
        static_cast<int>(total / static_cast<std::int64_t>(num_samples)), 1);

    for(std::int64_t t = 0; t <= total; t += step) {
        const otg::State1D st =
            otg::sample(profile, rt::CycleTick::from_cycles(t));
        const double s = st.position;
        const double sdot = st.velocity;

        if(s < 0.0 || s > path.length() * 1.001) {
            continue;
        }

        const geom::Vec3 q_s = path.path_derivative(
            std::min(s, path.length()));
        const double qs[3] = {q_s.x, q_s.y, q_s.z};

        for(int i = 0; i < 3; ++i) {
            const double vi = std::fabs(qs[i] * sdot);
            if(limits[i].max_velocity > 0.0 &&
               vi > limits[i].max_velocity * tolerance) {
                return false;
            }
        }
    }
    return true;
}

struct ToppProfileResult
{
    otg::Profile1D profile{};
    ToppVelocityProfile velocity_profile{};
    double topp_time = 0.0;
    std::int64_t quantized_cycles = 0;
    bool curvature_verified = false;
};

inline rt::Result<ToppProfileResult> plan_topp_curvature_aware(
    const geom::PathSegment &path,
    const ToppAxisLimits limits[3],
    int grid_size = 128)
{
    const auto topp = topp_executor_detail::solve_topp_profile_l1(
        path, limits, grid_size);
    if(!topp) {
        return rt::Result<ToppProfileResult>::failure(topp.error());
    }
    ToppProfileResult r{};
    r.velocity_profile = topp.value();
    r.topp_time = r.velocity_profile.optimal_time;
    r.quantized_cycles = r.velocity_profile.quantized_cycles;
    r.curvature_verified = verify_topp_joint_limits(
        path, r.velocity_profile, limits);
    return rt::Result<ToppProfileResult>::success(r);
}

inline rt::Result<ToppProfileResult> plan_topp_curvature_aware_jerk(
    const geom::PathSegment &path,
    const ToppJerkAxisLimits limits[3],
    int grid_size = 128)
{
    const auto topp = topp_executor_detail::solve_topp_profile_l2_jerk(
        path, limits, grid_size);
    if(!topp) {
        return rt::Result<ToppProfileResult>::failure(topp.error());
    }
    ToppAxisLimits verify_limits[3];
    for(int i = 0; i < 3; ++i) {
        verify_limits[i] = {limits[i].max_velocity, limits[i].max_acceleration};
    }
    ToppProfileResult r{};
    r.velocity_profile = topp.value();
    r.topp_time = r.velocity_profile.optimal_time;
    r.quantized_cycles = r.velocity_profile.quantized_cycles;
    r.curvature_verified = verify_topp_joint_limits(
        path, r.velocity_profile, verify_limits);
    return rt::Result<ToppProfileResult>::success(r);
}

// Full TOPP executor pipeline: solve TOPP → quantize → build Profile1D.
//
// For acceleration-limited TOPP (Layer 1). Uses solve_fixed_time with
// ceil(T_topp) cycles as the prescribed duration. The resulting Profile1D
// traverses path_length in exactly that many cycles.
//
// If the TOPP time is shorter than the scalar OTG minimum (rare — happens
// when effective scalar limits are more conservative than the per-axis
// TOPP limits at non-midpoint sections), the scalar OTG minimum wins.
inline rt::Result<ToppProfileResult> plan_topp_profiled(
    const geom::PathSegment &path,
    const ToppAxisLimits limits[3],
    int grid_size = 128)
{
    const auto topp = topp_executor_detail::solve_topp_profile_l1(
        path, limits, grid_size);
    if(!topp) {
        return rt::Result<ToppProfileResult>::failure(topp.error());
    }

    const ToppVelocityProfile &vp = topp.value();
    if(vp.path_length <= 0.0) {
        ToppProfileResult r{};
        r.curvature_verified = true;
        return rt::Result<ToppProfileResult>::success(r);
    }

    const otg::Limits1D scalar = effective_scalar_limits(path, limits);

    const auto scalar_min = otg::plan_time_optimal(
        {0.0, 0.0, 0.0}, {vp.path_length, 0.0, 0.0}, scalar);
    const std::int64_t t_scalar_min =
        scalar_min ? scalar_min.value().duration_cycles() : 1;

    if(!std::isfinite(vp.optimal_time) || vp.optimal_time > 9.0e15) {
        return rt::Result<ToppProfileResult>::failure(rt::ErrorCode::infeasible);
    }
    std::int64_t total_cycles =
        static_cast<std::int64_t>(std::ceil(vp.optimal_time));
    if(total_cycles < t_scalar_min) {
        total_cycles = t_scalar_min;
    }
    if(total_cycles < 1) {
        total_cycles = 1;
    }

    const auto profile = otg::solve_fixed_time(
        {0.0, 0.0, 0.0},
        {vp.path_length, 0.0, 0.0},
        scalar,
        total_cycles);
    if(!profile) {
        return rt::Result<ToppProfileResult>::failure(profile.error());
    }

    ToppProfileResult r{};
    r.profile = profile.value();
    r.velocity_profile = vp;
    r.topp_time = vp.optimal_time;
    r.quantized_cycles = total_cycles;
    r.curvature_verified = verify_joint_limits(
        r.profile, path, limits);

    return rt::Result<ToppProfileResult>::success(r);
}

// Full TOPP executor pipeline with jerk-aware solver (Layer 2).
inline rt::Result<ToppProfileResult> plan_topp_profiled_jerk(
    const geom::PathSegment &path,
    const ToppJerkAxisLimits limits[3],
    int grid_size = 128)
{
    const auto topp = topp_executor_detail::solve_topp_profile_l2_jerk(
        path, limits, grid_size);
    if(!topp) {
        return rt::Result<ToppProfileResult>::failure(topp.error());
    }

    const double T = topp.value().optimal_time;
    const double L = path.length();
    if(L <= 0.0) {
        ToppProfileResult r{};
        r.velocity_profile = topp.value();
        r.curvature_verified = true;
        return rt::Result<ToppProfileResult>::success(r);
    }

    const otg::Limits1D scalar = effective_scalar_limits(path, limits);

    const auto scalar_min = otg::plan_time_optimal(
        {0.0, 0.0, 0.0}, {L, 0.0, 0.0}, scalar);
    const std::int64_t t_scalar_min =
        scalar_min ? scalar_min.value().duration_cycles() : 1;

    if(!std::isfinite(T) || T > 9.0e15) {
        return rt::Result<ToppProfileResult>::failure(rt::ErrorCode::infeasible);
    }
    std::int64_t total_cycles =
        static_cast<std::int64_t>(std::ceil(T));
    if(total_cycles < t_scalar_min) {
        total_cycles = t_scalar_min;
    }
    if(total_cycles < 1) {
        total_cycles = 1;
    }

    const auto profile = otg::solve_fixed_time(
        {0.0, 0.0, 0.0},
        {L, 0.0, 0.0},
        scalar,
        total_cycles);
    if(!profile) {
        return rt::Result<ToppProfileResult>::failure(profile.error());
    }

    ToppAxisLimits verify_limits[3];
    for(int i = 0; i < 3; ++i) {
        verify_limits[i] = {limits[i].max_velocity, limits[i].max_acceleration};
    }

    ToppProfileResult r{};
    r.profile = profile.value();
    r.velocity_profile = topp.value();
    r.topp_time = T;
    r.quantized_cycles = total_cycles;
    r.curvature_verified = verify_joint_limits(
        r.profile, path, verify_limits);

    return rt::Result<ToppProfileResult>::success(r);
}

} // namespace plcopen::core::plan
