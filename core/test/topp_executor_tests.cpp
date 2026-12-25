// Y3 TOPP-RA executor integration tests (algorithm contract §3).
//
// Verifies the full pipeline: TOPP solver → quantized Profile1D →
// executor sampling, for both Layer 1 (accel-limited) and Layer 2
// (jerk-aware).
//
// Test strategy:
//   A. Straight line: TOPP time ≈ scalar OTG time (no curvature)
//   B. Arc: TOPP time > scalar baseline (centripetal cost)
//   C. Profile correctness: duration == ceil(T_topp), endpoints exact
//   D. Joint limits verified at sampled points
//   E. Executor sampling: sample_profiled_path returns correct positions
//   F. Quantization ceiling: profile is never shorter than TOPP time

#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>

#include "exec/sampler.h"
#include "geom/geometry.h"
#include "plan/topp_executor.h"

namespace
{

using namespace plcopen::core;

bool near(double a, double b, double tol)
{
    return std::fabs(a - b) <= tol;
}

int fail(const char *name)
{
    std::printf("FAIL %s\n", name);
    return 1;
}

// A: straight line — TOPP profile matches scalar OTG closely.
int check_line_profile()
{
    const auto seg = geom::make_line({0.0, 0.0, 0.0}, {3.0, 4.0, 0.0});
    if(!seg) {
        return fail("line_profile: make_line failed");
    }
    const geom::PathSegment path = geom::as_path_segment(seg.value());

    const plan::ToppAxisLimits limits[3] = {
        {1.0, 2.0}, {1.0, 2.0}, {1.0, 2.0}};

    const auto result = plan::plan_topp_profiled(path, limits);
    if(!result) {
        return fail("line_profile: plan_topp_profiled failed");
    }

    const auto &r = result.value();
    if(r.quantized_cycles <= 0) {
        return fail("line_profile: zero duration");
    }

    const otg::State1D start =
        otg::sample(r.profile, rt::CycleTick::from_cycles(0));
    const otg::State1D finish =
        otg::sample(r.profile, rt::CycleTick::from_cycles(r.quantized_cycles));

    if(!near(start.position, 0.0, 1e-9)) {
        return fail("line_profile: start position not zero");
    }
    if(!near(finish.position, path.length(), 1e-6)) {
        std::printf("  finish.position=%.9f, expected=%.9f\n",
                    finish.position, path.length());
        return fail("line_profile: finish position mismatch");
    }
    if(!near(finish.velocity, 0.0, 1e-6)) {
        return fail("line_profile: finish velocity not zero");
    }

    if(r.profile.duration_cycles() != r.quantized_cycles) {
        return fail("line_profile: duration != quantized_cycles");
    }

    if(!r.curvature_verified) {
        return fail("line_profile: joint limits violated on a straight line");
    }

    std::printf("PASS line_profile (T_topp=%.3f, cycles=%lld)\n",
                r.topp_time, static_cast<long long>(r.quantized_cycles));
    return 0;
}

// B: arc — TOPP time should be larger than straight line of same length.
// Uses high velocity limits so centripetal acceleration constrains the arc
// (with low v_max the velocity constraint binds first and the arc's
// per-axis splitting actually makes it faster than a single-axis line).
int check_arc_slower()
{
    const auto arc = geom::make_arc(
        {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {-1.0, 0.0, 0.0});
    if(!arc) {
        return fail("arc_slower: make_arc failed");
    }
    const geom::PathSegment arc_path = geom::as_path_segment(arc.value());

    const auto line = geom::make_line(
        {0.0, 0.0, 0.0}, {arc_path.length(), 0.0, 0.0});
    if(!line) {
        return fail("arc_slower: make_line failed");
    }
    const geom::PathSegment line_path = geom::as_path_segment(line.value());

    const plan::ToppAxisLimits limits[3] = {
        {10.0, 2.0}, {10.0, 2.0}, {10.0, 2.0}};

    const auto arc_result = plan::plan_topp_profiled(arc_path, limits);
    const auto line_result = plan::plan_topp_profiled(line_path, limits);

    if(!arc_result || !line_result) {
        return fail("arc_slower: solve failed");
    }

    if(arc_result.value().topp_time <= line_result.value().topp_time) {
        std::printf("  arc_time=%.3f, line_time=%.3f\n",
                    arc_result.value().topp_time,
                    line_result.value().topp_time);
        return fail("arc_slower: arc not slower than line");
    }

    std::printf("PASS arc_slower (arc=%.3f, line=%.3f, ratio=%.2f)\n",
                arc_result.value().topp_time,
                line_result.value().topp_time,
                arc_result.value().topp_time / line_result.value().topp_time);
    return 0;
}

// C: quantization ceiling — profile duration >= TOPP time.
int check_quantization_ceiling()
{
    const auto seg = geom::make_line({0.0, 0.0, 0.0}, {2.0, 3.0, 0.0});
    if(!seg) {
        return fail("quantization_ceiling: make_line failed");
    }
    const geom::PathSegment path = geom::as_path_segment(seg.value());

    const plan::ToppAxisLimits limits[3] = {
        {0.5, 1.0}, {0.8, 1.5}, {1.0, 2.0}};

    const auto result = plan::plan_topp_profiled(path, limits);
    if(!result) {
        return fail("quantization_ceiling: solve failed");
    }

    const auto &r = result.value();
    if(static_cast<double>(r.quantized_cycles) < r.topp_time - 1e-9) {
        std::printf("  cycles=%lld < topp_time=%.3f\n",
                    static_cast<long long>(r.quantized_cycles), r.topp_time);
        return fail("quantization_ceiling: profile shorter than TOPP");
    }

    std::printf("PASS quantization_ceiling (T_topp=%.3f, cycles=%lld)\n",
                r.topp_time, static_cast<long long>(r.quantized_cycles));
    return 0;
}

// D: executor sampling — sample_profiled_path returns path positions.
int check_executor_sampling()
{
    const auto seg = geom::make_line({1.0, 2.0, 0.0}, {4.0, 6.0, 0.0});
    if(!seg) {
        return fail("executor_sampling: make_line failed");
    }
    const geom::PathSegment path = geom::as_path_segment(seg.value());

    const plan::ToppAxisLimits limits[3] = {
        {1.0, 2.0}, {1.0, 2.0}, {1.0, 2.0}};

    const auto result = plan::plan_topp_profiled(path, limits);
    if(!result) {
        return fail("executor_sampling: solve failed");
    }

    exec::CommittedPath<4> committed;
    committed.push(path);

    const geom::Vec3 start = exec::sample_profiled_path(
        committed, result.value().profile, rt::CycleTick::from_cycles(0));
    if(!near(start.x, 1.0, 1e-6) || !near(start.y, 2.0, 1e-6)) {
        std::printf("  start=(%.6f, %.6f)\n", start.x, start.y);
        return fail("executor_sampling: start position wrong");
    }

    const geom::Vec3 finish = exec::sample_profiled_path(
        committed, result.value().profile,
        rt::CycleTick::from_cycles(result.value().quantized_cycles));
    if(!near(finish.x, 4.0, 1e-6) || !near(finish.y, 6.0, 1e-6)) {
        std::printf("  finish=(%.6f, %.6f)\n", finish.x, finish.y);
        return fail("executor_sampling: finish position wrong");
    }

    std::printf("PASS executor_sampling\n");
    return 0;
}

// E: jerk-aware pipeline — Layer 2 produces valid profile.
int check_jerk_aware_pipeline()
{
    const auto seg = geom::make_line({0.0, 0.0, 0.0}, {5.0, 0.0, 0.0});
    if(!seg) {
        return fail("jerk_aware: make_line failed");
    }
    const geom::PathSegment path = geom::as_path_segment(seg.value());

    const plan::ToppJerkAxisLimits limits[3] = {
        {1.0, 2.0, 5.0}, {1.0, 2.0, 5.0}, {1.0, 2.0, 5.0}};

    const auto result = plan::plan_topp_profiled_jerk(path, limits);
    if(!result) {
        return fail("jerk_aware: plan_topp_profiled_jerk failed");
    }

    const auto &r = result.value();
    if(r.quantized_cycles <= 0) {
        return fail("jerk_aware: zero duration");
    }

    const otg::State1D finish =
        otg::sample(r.profile, rt::CycleTick::from_cycles(r.quantized_cycles));
    if(!near(finish.position, path.length(), 1e-6)) {
        return fail("jerk_aware: finish position mismatch");
    }

    std::printf("PASS jerk_aware (T_topp=%.3f, cycles=%lld)\n",
                r.topp_time, static_cast<long long>(r.quantized_cycles));
    return 0;
}

// F: velocity profile stored correctly in ToppVelocityProfile.
int check_velocity_profile_storage()
{
    const auto seg = geom::make_line({0.0, 0.0, 0.0}, {5.0, 0.0, 0.0});
    if(!seg) {
        return fail("velocity_profile: make_line failed");
    }
    const geom::PathSegment path = geom::as_path_segment(seg.value());

    const plan::ToppAxisLimits limits[3] = {
        {1.0, 2.0}, {1.0, 2.0}, {1.0, 2.0}};

    const auto result = plan::topp_executor_detail::solve_topp_profile_l1(
        path, limits, 64);
    if(!result) {
        return fail("velocity_profile: solve failed");
    }

    const auto &vp = result.value();
    if(vp.grid_points != 65) {
        std::printf("  grid_points=%d, expected 65\n", vp.grid_points);
        return fail("velocity_profile: wrong grid size");
    }

    if(!near(vp.sdot_at(0), 0.0, 1e-9)) {
        return fail("velocity_profile: start velocity not zero");
    }
    if(!near(vp.sdot_at(vp.grid_points - 1), 0.0, 1e-9)) {
        return fail("velocity_profile: end velocity not zero");
    }

    double peak = 0.0;
    for(int k = 0; k < vp.grid_points; ++k) {
        peak = std::max(peak, vp.sdot_at(k));
    }
    if(peak <= 0.0) {
        return fail("velocity_profile: no positive velocity");
    }
    if(peak > limits[0].max_velocity + 1e-9) {
        std::printf("  peak=%.9f, limit=%.9f\n", peak, limits[0].max_velocity);
        return fail("velocity_profile: peak exceeds limit");
    }

    double t_from_profile = 0.0;
    for(int k = 0; k < vp.grid_points - 1; ++k) {
        const double sum = vp.sdot_at(k) + vp.sdot_at(k + 1);
        if(sum > 1e-30) {
            t_from_profile += 2.0 * vp.ds / sum;
        }
    }
    if(!near(t_from_profile, vp.optimal_time, 1e-9)) {
        return fail("velocity_profile: recomputed time mismatch");
    }

    std::printf("PASS velocity_profile (peak_v=%.3f, T=%.3f)\n",
                peak, vp.optimal_time);
    return 0;
}

// G: arc curvature verification — line passes, arc with tight limits may warn.
int check_arc_curvature_verification()
{
    const auto arc = geom::make_arc(
        {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {-1.0, 0.0, 0.0});
    if(!arc) {
        return fail("arc_curvature: make_arc failed");
    }
    const geom::PathSegment path = geom::as_path_segment(arc.value());

    const plan::ToppAxisLimits limits[3] = {
        {1.0, 2.0}, {1.0, 2.0}, {1.0, 2.0}};

    const auto result = plan::plan_topp_profiled(path, limits);
    if(!result) {
        return fail("arc_curvature: solve failed");
    }

    std::printf("PASS arc_curvature (verified=%s, T_topp=%.3f, cycles=%lld)\n",
                result.value().curvature_verified ? "true" : "false",
                result.value().topp_time,
                static_cast<long long>(result.value().quantized_cycles));
    return 0;
}

int check_public_boundaries()
{
    plan::ToppVelocityProfile vp{};
    vp.grid_points = 3;
    vp.ds = 1.0;
    vp.sdot_sq[0] = 0.0;
    vp.sdot_sq[1] = 4.0;
    vp.sdot_sq[2] = 0.0;
    if(vp.sdot_at(-1) != 0.0 || vp.sdot_at(3) != 0.0 ||
       !near(vp.interpolate_sdot(0.5), 1.0, 1e-12) ||
       vp.interpolate_sdot(-1.0) != 0.0 || vp.interpolate_sdot(3.0) != 0.0) {
        return fail("public_boundaries: velocity profile sampling");
    }
    plan::ToppVelocityProfile invalid{};
    if(invalid.interpolate_sdot(0.0) != 0.0) {
        return fail("public_boundaries: invalid velocity profile");
    }

    const geom::PathSegment empty{};
    const plan::ToppAxisLimits limits[3] = {{1.0, 2.0}, {1.0, 2.0}, {1.0, 2.0}};
    const auto grid_line = geom::make_line({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0});
    if(!grid_line) {
        return fail("public_boundaries: grid fixture");
    }
    if(plan::topp_executor_detail::solve_topp_profile_l1(empty, limits, 1).error() !=
           rt::ErrorCode::invalid_argument ||
       plan::topp_executor_detail::solve_topp_profile_l1(
           geom::as_path_segment(grid_line.value()), limits,
           plan::ToppVelocityProfile::MaxGrid).error() !=
           rt::ErrorCode::invalid_argument) {
        return fail("public_boundaries: grid validation");
    }
    const auto zero = plan::plan_topp_profiled(empty, limits);
    if(!zero || zero.value().quantized_cycles != 0 || !zero.value().curvature_verified) {
        return fail("public_boundaries: empty path");
    }

    const otg::Limits1D scalar = plan::effective_scalar_limits(empty, limits);
    const plan::ToppJerkAxisLimits jerk_limits[3] = {
        {1.0, 2.0, 3.0}, {1.0, 2.0, 3.0}, {1.0, 2.0, 3.0}};
    const otg::Limits1D jerk_scalar = plan::effective_scalar_limits(empty, jerk_limits);
    if(!near(scalar.max_velocity, 1.0, 1e-12) ||
       !near(scalar.max_acceleration, 1.0, 1e-12) ||
       !near(jerk_scalar.max_velocity, 1.0, 1e-12) ||
       !near(jerk_scalar.max_jerk, 10.0, 1e-12)) {
        return fail("public_boundaries: scalar limit fallback");
    }

    const auto line = geom::make_line({0.0, 0.0, 0.0}, {2.0, 0.0, 0.0});
    const auto profile = otg::plan_time_optimal(
        {0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {2.0, 2.0, 2.0, 2.0});
    if(!line || !profile) {
        return fail("public_boundaries: fixture planning");
    }
    const geom::PathSegment path = geom::as_path_segment(line.value());
    const plan::ToppAxisLimits tight[3] = {
        {0.01, 2.0}, {0.0, 2.0}, {0.0, 2.0}};
    if(!plan::verify_joint_limits(otg::Profile1D{}, path, tight) ||
       plan::verify_joint_limits(profile.value(), path, tight, 64, 1.0)) {
        return fail("public_boundaries: joint limit verification");
    }
    const plan::ToppAxisLimits zero_limits[3] = {};
    if(plan::solve_topp_ra(path, limits, 1).error() !=
           rt::ErrorCode::invalid_argument ||
       !plan::solve_topp_ra(empty, limits, 2) ||
       plan::solve_topp_ra(path, limits, 1024).error() !=
           rt::ErrorCode::invalid_argument ||
       plan::solve_topp_ra(path, zero_limits, 8).error() !=
           rt::ErrorCode::infeasible) {
        return fail("public_boundaries: direct TOPP validation");
    }
    const plan::ToppJerkAxisLimits tiny_jerk_limits[3] = {
        {1.0, 1.0, 1e-31}, {1.0, 1.0, 1.0}, {1.0, 1.0, 1.0}};
    if(plan::solve_topp_ra_jerk(path, jerk_limits, 1).error() !=
           rt::ErrorCode::invalid_argument ||
       !plan::solve_topp_ra_jerk(empty, jerk_limits, 2) ||
       plan::solve_topp_ra_jerk(path, jerk_limits, 1024).error() !=
           rt::ErrorCode::invalid_argument ||
       plan::solve_topp_ra_jerk(path, tiny_jerk_limits, 8).error() !=
           rt::ErrorCode::infeasible) {
        return fail("public_boundaries: direct jerk TOPP validation");
    }
    return 0;
}

} // namespace

int check_curvature_aware_arc_and_cubic()
{
    const auto arc = geom::make_arc({0.5, 0.0, 0.0}, {0.0, 0.5, 0.0}, {-0.5, 0.0, 0.0});
    const auto cubic = geom::make_cubic_bezier(
        {0.0, 0.0, 0.0}, {0.0, 5.0, 0.0}, {5.0, 0.0, 0.0}, {5.0, 5.0, 0.0});
    if(!arc || !cubic) {
        return fail("curvature_aware: fixture construction");
    }

    const plan::ToppAxisLimits l1[3] = {{3.0, 4.0}, {3.0, 4.0}, {3.0, 4.0}};
    const plan::ToppJerkAxisLimits l2[3] = {
        {3.0, 4.0, 30.0}, {3.0, 4.0, 30.0}, {3.0, 4.0, 30.0}};

    const geom::PathSegment paths[2] = {
        geom::as_path_segment(arc.value()),
        geom::as_path_segment(cubic.value())};

    for(int idx = 0; idx < 2; ++idx) {
        const auto res1 = plan::plan_topp_curvature_aware(paths[idx], l1, 200);
        const auto res2 = plan::plan_topp_curvature_aware_jerk(paths[idx], l2, 200);
        if(!res1 || !res2) {
            return fail("curvature_aware: solver failed");
        }
        const plan::ToppProfileResult *cases[2] = {&res1.value(), &res2.value()};
        for(const plan::ToppProfileResult *r : cases) {
            if(!r->curvature_verified || r->quantized_cycles <= 0) {
                return fail("curvature_aware: envelope not verified");
            }
            const otg::State1D s0 = plan::sample_topp_cycle(
                r->velocity_profile, rt::CycleTick::from_cycles(0));
            const otg::State1D s_end = plan::sample_topp_cycle(
                r->velocity_profile, rt::CycleTick::from_cycles(r->quantized_cycles));
            if(!near(s0.position, 0.0, 1e-9) || !near(s0.velocity, 0.0, 1e-9) ||
               !near(s_end.position, paths[idx].length(), 1e-9) ||
               !near(s_end.velocity, 0.0, 1e-9)) {
                return fail("curvature_aware: rest boundary mismatch");
            }
            for(std::int64_t m = 0; m <= r->quantized_cycles; ++m) {
                const plan::ToppJointSample js = plan::sample_topp_joint_state(
                    paths[idx], r->velocity_profile, rt::CycleTick::from_cycles(m));
                const double vel[3] = {js.velocity.x, js.velocity.y, js.velocity.z};
                const double acc[3] = {js.acceleration.x, js.acceleration.y, js.acceleration.z};
                for(int i = 0; i < 3; ++i) {
                    if(std::fabs(vel[i]) > l1[i].max_velocity * 1.02 + 1e-9 ||
                       std::fabs(acc[i]) > l1[i].max_acceleration * 1.02 + 1e-9) {
                        return fail("curvature_aware: per-cycle joint bound violated");
                    }
                }
            }
        }
    }

    // Verify S-curve slows down at the high-curvature bend compared to peak speed.
    const auto s_res = plan::plan_topp_curvature_aware(paths[1], l1, 200);
    if(!s_res) {
        return fail("curvature_aware: S-curve recheck");
    }
    const auto &vp = s_res.value().velocity_profile;
    double max_sdot = 0.0;
    double min_interior_sdot = 1e30;
    for(int k = 10; k < vp.grid_points - 10; ++k) {
        const double sd = vp.sdot_at(k);
        if(sd > max_sdot) max_sdot = sd;
        if(sd < min_interior_sdot) min_interior_sdot = sd;
    }
    if(min_interior_sdot >= max_sdot * 0.95) {
        return fail("curvature_aware: S-curve did not modulate speed across bends");
    }

    std::printf("  PASS curvature_aware_arc_and_cubic\n");
    return 0;
}

int check_curvature_aware_efficiency_vs_conservative_uniform()
{
    const auto cubic = geom::make_cubic_bezier(
        {0.0, 0.0, 0.0}, {0.0, 8.0, 0.0}, {8.0, 0.0, 0.0}, {8.0, 8.0, 0.0});
    if(!cubic) {
        return fail("efficiency: cubic construction");
    }
    const geom::PathSegment path = geom::as_path_segment(cubic.value());
    const plan::ToppAxisLimits l1[3] = {{4.0, 5.0}, {4.0, 5.0}, {4.0, 5.0}};

    const auto aware = plan::plan_topp_curvature_aware(path, l1, 200);
    if(!aware || !aware.value().curvature_verified) {
        return fail("efficiency: curvature-aware solve");
    }

    // Conservative uniform scalar baseline: speed capped by worst curvature across path.
    double worst_kappa = 0.0;
    for(int k = 0; k <= 200; ++k) {
        const double s = path.length() * static_cast<double>(k) / 200.0;
        const double kappa = geom::norm(path.path_second_derivative(s));
        if(kappa > worst_kappa) worst_kappa = kappa;
    }
    const double v_uniform_safe = std::min(
        4.0, std::sqrt(5.0 / std::max(worst_kappa, 1e-12)));
    const otg::Limits1D conservative{v_uniform_safe, 5.0, 5.0, 50.0};
    const auto uniform = otg::plan_time_optimal(
        {0.0, 0.0, 0.0}, {path.length(), 0.0, 0.0}, conservative);
    if(!uniform) {
        return fail("efficiency: uniform baseline");
    }

    if(static_cast<double>(aware.value().quantized_cycles) >
       0.85 * static_cast<double>(uniform.value().duration_cycles())) {
        std::printf("  aware=%lld uniform=%lld\n",
                    static_cast<long long>(aware.value().quantized_cycles),
                    static_cast<long long>(uniform.value().duration_cycles()));
        return fail("efficiency: curvature-aware not >=15% faster than worst-case uniform");
    }

    std::printf("  PASS curvature_aware_efficiency (aware=%lld vs uniform=%lld)\n",
                static_cast<long long>(aware.value().quantized_cycles),
                static_cast<long long>(uniform.value().duration_cycles()));
    return 0;
}

int check_topp_cycle_sampler_boundaries()
{
    const geom::PathSegment empty{};
    const plan::ToppAxisLimits l1[3] = {{2.0, 4.0}, {2.0, 4.0}, {2.0, 4.0}};
    const plan::ToppJerkAxisLimits l2[3] = {
        {2.0, 4.0, 20.0}, {2.0, 4.0, 20.0}, {2.0, 4.0, 20.0}};

    const auto empty_aware = plan::plan_topp_curvature_aware(empty, l1, 16);
    const auto empty_jerk = plan::plan_topp_curvature_aware_jerk(empty, l2, 16);
    if(!empty_aware || !empty_jerk || empty_aware.value().quantized_cycles != 0 ||
       !empty_aware.value().curvature_verified) {
        return fail("sampler_boundaries: empty path");
    }

    const auto line = geom::make_line({0.0, 0.0, 0.0}, {2.0, 0.0, 0.0});
    if(!line) {
        return fail("sampler_boundaries: line");
    }
    const geom::PathSegment line_path = geom::as_path_segment(line.value());
    const plan::ToppJerkAxisLimits zero_jerk[3] = {};
    if(plan::topp_executor_detail::solve_topp_profile_l2_jerk(line_path, l2, 1).error() !=
           rt::ErrorCode::invalid_argument ||
       plan::topp_executor_detail::solve_topp_profile_l2_jerk(
           line_path, l2, plan::ToppVelocityProfile::MaxGrid).error() !=
           rt::ErrorCode::invalid_argument ||
       plan::topp_executor_detail::solve_topp_profile_l2_jerk(line_path, zero_jerk, 8).error() !=
           rt::ErrorCode::infeasible) {
        return fail("sampler_boundaries: solve_topp_profile_l2_jerk errors");
    }

    const auto res = plan::plan_topp_curvature_aware(line_path, l1, 64);
    if(!res) {
        return fail("sampler_boundaries: line solve");
    }
    const auto &vp = res.value().velocity_profile;
    const otg::State1D neg = plan::sample_topp_cycle(vp, rt::CycleTick::from_cycles(-5));
    const otg::State1D over = plan::sample_topp_cycle(
        vp, rt::CycleTick::from_cycles(vp.quantized_cycles + 10));
    if(!near(neg.position, 0.0, 1e-12) || !near(neg.velocity, 0.0, 1e-12) ||
       !near(over.position, line_path.length(), 1e-12) || !near(over.velocity, 0.0, 1e-12)) {
        return fail("sampler_boundaries: tick clamping");
    }

    // Invalid non-monotone cumulative_time and grid_points < 2 must fail safe
    // AND be rejected by is_valid_topp_profile / verify_topp_joint_limits.
    plan::ToppVelocityProfile bad = vp;
    bad.cumulative_time[2] = bad.cumulative_time[1];
    if(plan::is_valid_topp_profile(bad) ||
       plan::verify_topp_joint_limits(line_path, bad, l1)) {
        return fail("sampler_boundaries: non-monotone profile rejected by verify");
    }
    const otg::State1D bad_sample = plan::sample_topp_cycle(bad, rt::CycleTick::from_cycles(1));
    if(bad_sample.position != 0.0 || bad_sample.velocity != 0.0 ||
       bad_sample.acceleration != 0.0) {
        return fail("sampler_boundaries: non-monotone cumulative_time");
    }
    bad.grid_points = 1;
    const otg::State1D tiny_sample = plan::sample_topp_cycle(bad, rt::CycleTick::from_cycles(1));
    if(tiny_sample.position != 0.0 || tiny_sample.velocity != 0.0 ||
       plan::verify_topp_joint_limits(line_path, bad, l1)) {
        return fail("sampler_boundaries: grid_points < 2");
    }
    const auto other_line = geom::make_line({0.0, 0.0, 0.0}, {4.0, 0.0, 0.0});
    if(!other_line ||
       plan::verify_topp_joint_limits(geom::as_path_segment(other_line.value()), vp, l1)) {
        return fail("sampler_boundaries: mismatched path length rejected");
    }
    const plan::ToppAxisLimits neg_l1[3] = {{-1.0, 2.0}, {2.0, 2.0}, {2.0, 2.0}};
    const plan::ToppJerkAxisLimits neg_l2[3] = {
        {2.0, -1.0, 10.0}, {2.0, 2.0, 10.0}, {2.0, 2.0, 10.0}};
    if(plan::plan_topp_curvature_aware(line_path, neg_l1, 16).error() !=
           rt::ErrorCode::invalid_argument ||
       plan::plan_topp_curvature_aware_jerk(line_path, neg_l2, 16).error() !=
           rt::ErrorCode::invalid_argument) {
        return fail("sampler_boundaries: negative limits rejected");
    }

    std::printf("  PASS topp_cycle_sampler_boundaries\n");
    return 0;
}

int check_topp_validation_and_edge_branches()
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    const auto line_r = geom::make_line({0.0, 0.0, 0.0}, {4.0, 0.0, 0.0});
    if(!line_r) {
        return fail("topp_edges: line fixture");
    }
    const geom::PathSegment line = geom::as_path_segment(line_r.value());
    const geom::PathSegment empty{};

    // interpolate_sdot with ds > 0 && grid_points < 2
    {
        plan::ToppVelocityProfile vp{};
        vp.ds = 1.0;
        vp.grid_points = 1;
        if(vp.interpolate_sdot(0.5) != 0.0) {
            return fail("topp_edges: interpolate_sdot grid_points < 2");
        }
    }

    // valid_l1_limits & valid_l2_limits: every invalid field (NaN, Inf, negative)
    {
        const plan::ToppAxisLimits l1_cases[][3] = {
            {{nan, 1.0}, {1.0, 1.0}, {1.0, 1.0}},
            {{-1.0, 1.0}, {1.0, 1.0}, {1.0, 1.0}},
            {{1.0, inf}, {1.0, 1.0}, {1.0, 1.0}},
            {{1.0, -1.0}, {1.0, 1.0}, {1.0, 1.0}},
        };
        for(const auto &lim : l1_cases) {
            if(plan::plan_topp_curvature_aware(line, lim, 16).error() !=
               rt::ErrorCode::invalid_argument) {
                return fail("topp_edges: l1 invalid limits");
            }
        }
        const plan::ToppJerkAxisLimits l2_cases[][3] = {
            {{nan, 1.0, 1.0}, {1.0, 1.0, 1.0}, {1.0, 1.0, 1.0}},
            {{-1.0, 1.0, 1.0}, {1.0, 1.0, 1.0}, {1.0, 1.0, 1.0}},
            {{1.0, inf, 1.0}, {1.0, 1.0, 1.0}, {1.0, 1.0, 1.0}},
            {{1.0, -1.0, 1.0}, {1.0, 1.0, 1.0}, {1.0, 1.0, 1.0}},
            {{1.0, 1.0, nan}, {1.0, 1.0, 1.0}, {1.0, 1.0, 1.0}},
            {{1.0, 1.0, -1.0}, {1.0, 1.0, 1.0}, {1.0, 1.0, 1.0}},
        };
        for(const auto &lim : l2_cases) {
            if(plan::plan_topp_curvature_aware_jerk(line, lim, 16).error() !=
               rt::ErrorCode::invalid_argument) {
                return fail("topp_edges: l2 invalid limits");
            }
        }
    }

    // finalize_topp_profile direct validation and overflow/underflow guards
    {
        const double good_x[4] = {0.0, 1.0, 1.0, 0.0};
        if(plan::topp_executor_detail::finalize_topp_profile(good_x, 1, 1.0, 1.0).error() !=
               rt::ErrorCode::invalid_argument ||
           plan::topp_executor_detail::finalize_topp_profile(
               good_x, plan::ToppVelocityProfile::MaxGrid, 1.0, 1.0).error() !=
               rt::ErrorCode::invalid_argument ||
           plan::topp_executor_detail::finalize_topp_profile(good_x, 3, nan, 3.0).error() !=
               rt::ErrorCode::invalid_argument ||
           plan::topp_executor_detail::finalize_topp_profile(good_x, 3, 0.0, 3.0).error() !=
               rt::ErrorCode::invalid_argument ||
           plan::topp_executor_detail::finalize_topp_profile(good_x, 3, 1.0, inf).error() !=
               rt::ErrorCode::invalid_argument ||
           plan::topp_executor_detail::finalize_topp_profile(good_x, 3, 1.0, 0.0).error() !=
               rt::ErrorCode::invalid_argument) {
            return fail("topp_edges: finalize_topp_profile arg guards");
        }
        const double nan_first[4] = {nan, 1.0, 1.0, 0.0};
        const double nan_next[4] = {0.0, nan, 1.0, 0.0};
        const double tiny_x[4] = {1e-20, 1e-20, 1e-20, 1e-20};
        const double huge_x[4] = {1e308, 1e308, 1e308, 1e308};
        if(plan::topp_executor_detail::finalize_topp_profile(nan_first, 3, 1.0, 3.0).error() !=
               rt::ErrorCode::infeasible ||
           plan::topp_executor_detail::finalize_topp_profile(nan_next, 3, 1.0, 3.0).error() !=
               rt::ErrorCode::infeasible ||
           plan::topp_executor_detail::finalize_topp_profile(tiny_x, 3, 1e10, 3e10).error() !=
               rt::ErrorCode::infeasible ||
           plan::topp_executor_detail::finalize_topp_profile(tiny_x, 3, 1e308, 1.0).error() !=
               rt::ErrorCode::infeasible ||
           plan::topp_executor_detail::finalize_topp_profile(huge_x, 3, 1e-300, 3e-300).error() !=
               rt::ErrorCode::infeasible) {
            return fail("topp_edges: finalize_topp_profile infeasible guards");
        }
    }

    // enforce_feasible_accel_state exhausting all 8 backoff attempts
    {
        const double q_s[3] = {0.0, 1.0, 0.0};
        const double q_ss[3] = {10.0, 0.0, 0.0};
        const plan::ToppJerkAxisLimits lim[3] = {
            {1.0, 1.0, 1.0}, {1.0, 1.0, 1.0}, {1.0, 1.0, 1.0}};
        double x_next = 1.0;
        double a_next = 0.0;
        if(plan::topp_executor_detail::enforce_feasible_accel_state(
               q_s, q_ss, lim, 0.0, 0.1, x_next, a_next)) {
            return fail("topp_edges: enforce_feasible_accel_state should fail");
        }
    }

    // solve_topp_profile_l2_jerk startup j_eff / a_eff <= 1e-30 in both forward & backward passes
    {
        const plan::ToppJerkAxisLimits tiny_j[3] = {
            {1.0, 1.0, 1e-31}, {1.0, 1.0, 1.0}, {1.0, 1.0, 1.0}};
        const plan::ToppJerkAxisLimits tiny_a[3] = {
            {1.0, 1e-31, 1.0}, {1.0, 1.0, 1.0}, {1.0, 1.0, 1.0}};
        if(plan::topp_executor_detail::solve_topp_profile_l2_jerk(line, tiny_j, 8).error() !=
               rt::ErrorCode::infeasible ||
           plan::topp_executor_detail::solve_topp_profile_l2_jerk(line, tiny_a, 8).error() !=
               rt::ErrorCode::infeasible) {
            return fail("topp_edges: l2 forward startup infeasible");
        }

        // Quarter-arc from (R, 0) via (R*cos45, R*sin45) to (0, R):
        // start tangent is +Y (axis 1), end tangent is -X (axis 0), so forward startup uses Y
        // (valid) while backward startup uses X (tiny_j or tiny_a).
        const double R = 100.0;
        const double c45 = R * 0.7071067811865475;
        const auto qarc_r = geom::make_arc({R, 0.0, 0.0}, {c45, c45, 0.0}, {0.0, R, 0.0});
        if(!qarc_r) {
            return fail("topp_edges: quarter arc fixture");
        }
        const geom::PathSegment qarc = geom::as_path_segment(qarc_r.value());
        if(plan::topp_executor_detail::solve_topp_profile_l2_jerk(qarc, tiny_j, 4).error() !=
               rt::ErrorCode::infeasible ||
           plan::topp_executor_detail::solve_topp_profile_l2_jerk(qarc, tiny_a, 4).error() !=
               rt::ErrorCode::infeasible) {
            return fail("topp_edges: l2 backward startup infeasible");
        }
        // Cubic turning from +Y (start) to +X (end) with tiny X accel hits L407 a_eff <= 1e-30
        const auto turn_c = geom::make_cubic_bezier(
            {0.0, 0.0, 0.0}, {0.0, 10.0, 0.0}, {10.0, 20.0, 0.0}, {20.0, 20.0, 0.0});
        if(!turn_c ||
           plan::topp_executor_detail::solve_topp_profile_l2_jerk(
               geom::as_path_segment(turn_c.value()), tiny_a, 2).error() !=
               rt::ErrorCode::infeasible) {
            return fail("topp_edges: l2 backward startup a_eff infeasible");
        }
        // Semicircle with tight Y jerk forces infeasible jerk_interval at apex (L378 false)
        const auto semi_r = geom::make_arc({1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {-1.0, 0.0, 0.0});
        const plan::ToppJerkAxisLimits tight_jy[3] = {
            {5.0, 5.0, 10.0}, {5.0, 5.0, 1e-4}, {5.0, 5.0, 10.0}};
        if(!semi_r || !plan::topp_executor_detail::solve_topp_profile_l2_jerk(
               geom::as_path_segment(semi_r.value()), tight_jy, 16)) {
            return fail("topp_edges: l2 infeasible jerk interval handled");
        }
    }

    // is_valid_topp_profile exhaustive rejection matrix
    {
        const plan::ToppAxisLimits l1[3] = {{2.0, 4.0}, {2.0, 4.0}, {2.0, 4.0}};
        using ToppRes = decltype(plan::plan_topp_curvature_aware(line, l1, 16));
        const auto valid_r = std::make_unique<ToppRes>(
            plan::plan_topp_curvature_aware(line, l1, 16));
        if(!(*valid_r)) {
            return fail("topp_edges: valid profile fixture");
        }
        const auto base =
            std::make_unique<plan::ToppVelocityProfile>(valid_r->value().velocity_profile);
        auto candidate = std::make_unique<plan::ToppVelocityProfile>();
        auto check_bad = [&](const char *label) {
            if(plan::is_valid_topp_profile(*candidate)) {
                return fail(label);
            }
            return 0;
        };
        auto reset_candidate = [&]() -> plan::ToppVelocityProfile & {
            *candidate = *base;
            return *candidate;
        };

        reset_candidate().grid_points = plan::ToppVelocityProfile::MaxGrid + 1;
        if(check_bad("is_valid: grid_points > MaxGrid")) return 1;

        reset_candidate().quantized_cycles = 0;
        if(check_bad("is_valid: quantized_cycles <= 0")) return 1;

        reset_candidate().path_length = nan;
        if(check_bad("is_valid: path_length nan")) return 1;

        reset_candidate().path_length = 0.0;
        if(check_bad("is_valid: path_length <= 0")) return 1;

        reset_candidate().ds = inf;
        if(check_bad("is_valid: ds inf")) return 1;

        reset_candidate().ds = 0.0;
        if(check_bad("is_valid: ds <= 0")) return 1;

        reset_candidate().optimal_time = nan;
        if(check_bad("is_valid: optimal_time nan")) return 1;

        reset_candidate().optimal_time = 0.0;
        if(check_bad("is_valid: optimal_time <= 0")) return 1;

        reset_candidate().optimal_time = 1.0e16;
        if(check_bad("is_valid: optimal_time > 9e15")) return 1;

        reset_candidate().cumulative_time[0] = nan;
        if(check_bad("is_valid: ct[0] nan")) return 1;

        reset_candidate().cumulative_time[0] = -1.0;
        if(check_bad("is_valid: ct[0] < 0")) return 1;

        reset_candidate().sdot_sq[0] = nan;
        if(check_bad("is_valid: sdot_sq[0] nan")) return 1;

        reset_candidate().sdot_sq[0] = -0.1;
        if(check_bad("is_valid: sdot_sq[0] < 0")) return 1;

        reset_candidate().cumulative_time[2] = inf;
        if(check_bad("is_valid: ct[k+1] inf")) return 1;

        reset_candidate().sdot_sq[2] = nan;
        if(check_bad("is_valid: sdot_sq[k+1] nan")) return 1;

        reset_candidate().sdot_sq[2] = -1.0;
        if(check_bad("is_valid: sdot_sq[k+1] < 0")) return 1;

        reset_candidate().optimal_time = base->optimal_time + 1.0;
        if(check_bad("is_valid: optimal_time mismatch > 1")) return 1;

        {
            // optimal_time < 1.0 branch of std::max(1.0, vp.optimal_time)
            auto &p = reset_candidate();
            for(int k = 0; k < p.grid_points; ++k) {
                p.cumulative_time[k] *= 0.1;
            }
            p.optimal_time = p.cumulative_time[p.grid_points - 1] + 0.01;
            if(check_bad("is_valid: optimal_time mismatch < 1")) return 1;
        }

        // sample_topp_cycle clamping s > path_length (valid profile with fast cell exceeding path_length)
        {
            auto fast_vp = std::make_unique<plan::ToppVelocityProfile>();
            fast_vp->grid_points = 3;
            fast_vp->ds = 1.0;
            fast_vp->path_length = 1.5;
            fast_vp->optimal_time = 2.0;
            fast_vp->quantized_cycles = 4;
            fast_vp->cumulative_time[0] = 0.0;
            fast_vp->cumulative_time[1] = 1.0;
            fast_vp->cumulative_time[2] = 2.0;
            fast_vp->sdot_sq[0] = 1.0;
            fast_vp->sdot_sq[1] = 4.0;
            fast_vp->sdot_sq[2] = 4.0;
            const otg::State1D clamped = plan::sample_topp_cycle(
                *fast_vp, rt::CycleTick::from_cycles(3));
            if(!near(clamped.position, 1.5, 1e-12)) {
                return fail("topp_edges: sample_topp_cycle clamp s > path_length");
            }
        }

        // sample_topp_joint_state with empty path
        {
            const plan::ToppJointSample js = plan::sample_topp_joint_state(
                empty, *base, rt::CycleTick::from_cycles(0));
            if(js.position.x != 0.0 || js.velocity.x != 0.0 || js.acceleration.x != 0.0) {
                return fail("topp_edges: empty path sample_topp_joint_state");
            }
        }
    }

    // verify_topp_joint_limits: invalid args, empty path mismatch, zero limits, vel/acc violation,
    // and stride > 1 (quantized_cycles > MaxVerifySamples = 100000)
    {
        const plan::ToppAxisLimits l1[3] = {{2.0, 0.5}, {2.0, 0.5}, {2.0, 0.5}};
        const plan::ToppAxisLimits bad_lim[3] = {{-1.0, 4.0}, {2.0, 4.0}, {2.0, 4.0}};
        const plan::ToppAxisLimits unconstrained_y[3] = {{2.0, 0.5}, {0.0, 0.0}, {0.0, 0.0}};
        const plan::ToppAxisLimits tight_v[3] = {{0.1, 4.0}, {2.0, 4.0}, {2.0, 4.0}};
        const plan::ToppAxisLimits tight_a[3] = {{10.0, 0.05}, {10.0, 4.0}, {10.0, 4.0}};

        const auto valid_r = plan::plan_topp_curvature_aware(line, l1, 16);
        if(!valid_r) {
            return fail("topp_edges: verify fixture");
        }
        const plan::ToppVelocityProfile &vp = valid_r.value().velocity_profile;

        // Invalid tolerance and invalid limits
        if(plan::verify_topp_joint_limits(line, vp, l1, nan) ||
           plan::verify_topp_joint_limits(line, vp, l1, 0.0) ||
           plan::verify_topp_joint_limits(line, vp, bad_lim, 1.02)) {
            return fail("topp_edges: verify_topp_joint_limits arg validation");
        }
        // Empty path with non-zero path_length or non-zero quantized_cycles
        {
            auto non_empty_p = std::make_unique<plan::ToppVelocityProfile>();
            non_empty_p->path_length = 1.0;
            auto non_empty_c = std::make_unique<plan::ToppVelocityProfile>();
            non_empty_c->quantized_cycles = 1;
            if(plan::verify_topp_joint_limits(empty, *non_empty_p, l1) ||
               plan::verify_topp_joint_limits(empty, *non_empty_c, l1)) {
                return fail("topp_edges: verify_topp_joint_limits empty mismatch");
            }
        }
        // Unconstrained axis (max_velocity == 0 && max_acceleration == 0) passes
        if(!plan::verify_topp_joint_limits(line, vp, unconstrained_y, 1.02)) {
            return fail("topp_edges: verify_topp_joint_limits unconstrained axis");
        }
        // Tight velocity violation and tight acceleration violation fail
        if(plan::verify_topp_joint_limits(line, vp, tight_v, 1.0) ||
           plan::verify_topp_joint_limits(line, vp, tight_a, 1.0)) {
            return fail("topp_edges: verify_topp_joint_limits detects violations");
        }

        // stride > 1 path (quantized_cycles > 100000) — both passing and failing at interior node
        {
            const plan::ToppAxisLimits slow_lim[3] = {
                {0.00002, 0.0001}, {0.00002, 0.0001}, {0.00002, 0.0001}};
            using SlowRes = decltype(plan::plan_topp_curvature_aware(line, slow_lim, 16));
            const auto slow_r = std::make_unique<SlowRes>(
                plan::plan_topp_curvature_aware(line, slow_lim, 16));
            if(!(*slow_r) || slow_r->value().quantized_cycles <= 100000 ||
               !slow_r->value().curvature_verified) {
                return fail("topp_edges: stride > 1 passing verify");
            }
            // Construct a narrow interior cell (width < stride) with an over-limit spike at a
            // non-stride tick so the stride pass succeeds and the grid-node check (L650) catches it.
            auto narrow = std::make_unique<plan::ToppVelocityProfile>();
            narrow->grid_points = 5;
            narrow->ds = 1.0;
            narrow->path_length = 4.0;
            narrow->optimal_time = 20000000.0;
            narrow->quantized_cycles = 20000000;
            narrow->cumulative_time[0] = 0.0;
            narrow->cumulative_time[1] = 100000.0;
            narrow->cumulative_time[2] = 100000.5;
            narrow->cumulative_time[3] = 10000000.0;
            narrow->cumulative_time[4] = 20000000.0;
            narrow->sdot_sq[0] = 0.0;
            narrow->sdot_sq[1] = 1e-12;
            narrow->sdot_sq[2] = 1.0; // spike only inside narrow cell [1,2] around tick 100000
            narrow->sdot_sq[3] = 1e-12;
            narrow->sdot_sq[4] = 0.0;
            if(plan::verify_topp_joint_limits(line, *narrow, slow_lim, 1.02)) {
                return fail("topp_edges: stride > 1 grid-node check catches narrow spike");
            }
        }
    }

    // effective_scalar_limits with zero max_velocity on active axis (L1 and L2)
    {
        const plan::ToppAxisLimits l1_zero_v[3] = {{0.0, 2.0}, {1.0, 2.0}, {1.0, 2.0}};
        const plan::ToppJerkAxisLimits l2_zero_v[3] = {
            {0.0, 2.0, 5.0}, {1.0, 2.0, 5.0}, {1.0, 2.0, 5.0}};
        const otg::Limits1D s1 = plan::effective_scalar_limits(line, l1_zero_v);
        const otg::Limits1D s2 = plan::effective_scalar_limits(line, l2_zero_v);
        if(!near(s1.max_velocity, 1.0, 1e-12) || !near(s2.max_velocity, 1.0, 1e-12)) {
            return fail("topp_edges: effective_scalar_limits zero v fallback");
        }
    }

    // verify_joint_limits out-of-range s < 0 and s > path.length() * 1.001
    {
        const auto over_prof = otg::plan_time_optimal(
            {-1.0, 0.0, 0.0}, {10.0, 0.0, 0.0}, {2.0, 2.0, 2.0, 2.0});
        const plan::ToppAxisLimits l1[3] = {{5.0, 5.0}, {5.0, 5.0}, {5.0, 5.0}};
        if(!over_prof || !plan::verify_joint_limits(over_prof.value(), line, l1, 64, 1.01)) {
            return fail("topp_edges: verify_joint_limits out-of-range s skipped");
        }
    }

    // plan_topp_profiled & plan_topp_profiled_jerk error propagation, empty path,
    // and total_cycles < t_scalar_min / total_cycles >= t_scalar_min branches
    {
        const plan::ToppAxisLimits l1[3] = {{1.0, 100.0}, {1.0, 100.0}, {1.0, 100.0}};
        const plan::ToppJerkAxisLimits l2[3] = {
            {10.0, 2.0, 20.0}, {10.0, 2.0, 20.0}, {10.0, 2.0, 20.0}};
        if(plan::plan_topp_profiled(line, l1, 1).error() != rt::ErrorCode::invalid_argument ||
           plan::plan_topp_profiled_jerk(line, l2, 1).error() != rt::ErrorCode::invalid_argument) {
            return fail("topp_edges: profiled error propagation");
        }
        const auto empty_jerk = plan::plan_topp_profiled_jerk(empty, l2, 16);
        if(!empty_jerk || empty_jerk.value().quantized_cycles != 0 ||
           !empty_jerk.value().curvature_verified) {
            return fail("topp_edges: plan_topp_profiled_jerk empty path");
        }
        // Quarter-arc with high accel limit: TOPP exploits diagonal speed > v_max so
        // ceil(T_topp) < t_scalar_min in plan_topp_profiled.
        const double R = 20.0;
        const double c45 = R * 0.7071067811865475;
        const auto qarc_r = geom::make_arc({R, 0.0, 0.0}, {c45, c45, 0.0}, {0.0, R, 0.0});
        if(!qarc_r) {
            return fail("topp_edges: qarc fixture");
        }
        const geom::PathSegment qarc = geom::as_path_segment(qarc_r.value());
        const auto fast_arc = plan::plan_topp_profiled(qarc, l1, 64);
        if(!fast_arc || fast_arc.value().quantized_cycles <= 0) {
            return fail("topp_edges: plan_topp_profiled total_cycles < t_scalar_min");
        }
        // High v_max / low a_max line: effective_scalar_limits yields small j_eff so scalar OTG
        // minimum exceeds L1 TOPP time -> hits total_cycles < t_scalar_min (L874)
        const plan::ToppAxisLimits high_v_low_a[3] = {
            {1000.0, 0.1}, {1000.0, 0.1}, {1000.0, 0.1}};
        const auto slow_scalar = plan::plan_topp_profiled(line, high_v_low_a, 32);
        if(!slow_scalar || slow_scalar.value().quantized_cycles <= 0) {
            return fail("topp_edges: plan_topp_profiled total_cycles < t_scalar_min");
        }
        // Tight-curvature arc with high v_max: centripetal accel dominates so
        // ceil(T_topp) >= t_scalar_min in plan_topp_profiled_jerk.
        const auto tight_arc_r = geom::make_arc({1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {-1.0, 0.0, 0.0});
        if(!tight_arc_r) {
            return fail("topp_edges: tight arc fixture");
        }
        const auto slow_jerk_arc = plan::plan_topp_profiled_jerk(
            geom::as_path_segment(tight_arc_r.value()), l2, 64);
        if(!slow_jerk_arc || slow_jerk_arc.value().quantized_cycles <= 0) {
            return fail("topp_edges: plan_topp_profiled_jerk total_cycles >= t_scalar_min");
        }
    }

    std::printf("  PASS topp_validation_and_edge_branches\n");
    return 0;
}

int main()
{
    int failures = 0;

    failures += check_line_profile();
    failures += check_arc_slower();
    failures += check_quantization_ceiling();
    failures += check_executor_sampling();
    failures += check_jerk_aware_pipeline();
    failures += check_velocity_profile_storage();
    failures += check_arc_curvature_verification();
    failures += check_public_boundaries();
    failures += check_curvature_aware_arc_and_cubic();
    failures += check_curvature_aware_efficiency_vs_conservative_uniform();
    failures += check_topp_cycle_sampler_boundaries();
    failures += check_topp_validation_and_edge_branches();

    std::printf("\n=== %d failures ===\n", failures);
    return failures > 0 ? 1 : 0;
}
