// Math-Max Step 5 (Y7b2b) Stage-5A Verification Suite:
//   1. Analytic TranslationPathDifferential FD-oracle conformance (>= 500 samples
//      each across 2D/3D Gantry & 2R/2R+Z +/- elbow SCARA + rejection atomicity)
//   2. Independent unseen Holdout (32 Gantry + 32 SCARA) with locked K=6 table
//   3. Three dedicated soft-limit & singularity stress holdout classes
//   4. Hard IK/FK/differential call bounds & Windows Release submit P99 WCET gate
//
// Normative thresholds: doc/compliance/cartesian-target-takeover-semantics.md S4.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <vector>

#include "axis/cartesian_takeover_planner.h"
#include "axis/state.h"
#include "geom/geometry.h"
#include "kin/differential.h"
#include "kin/gantry.h"
#include "kin/scara.h"
#include "kin/verify.h"
#include "otg/profile1d.h"
#include "otg/time_optimal.h"
#include "rt/cycle.h"
#include "rt/error.h"

using namespace plcopen::core;

namespace
{

constexpr double kPi = 3.14159265358979323846;

struct XorShift64
{
    std::uint64_t state;
    explicit XorShift64(std::uint64_t seed) : state(seed) {}
    std::uint64_t next_u64()
    {
        std::uint64_t x = state;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        state = x;
        return x;
    }
    double uniform(double lo, double hi)
    {
        const double u =
            static_cast<double>(next_u64() >> 11) * (1.0 / 9007199254740992.0);
        return lo + (hi - lo) * u;
    }
};

axis::MotionLimits make_ml(double v, double a, double d, double j,
                           double pmin, double pmax)
{
    axis::MotionLimits m{};
    m.max_velocity = v;
    m.max_acceleration = a;
    m.max_deceleration = d;
    m.max_jerk = j;
    m.min_position = pmin;
    m.max_position = pmax;
    m.min_position_enabled = true;
    m.max_position_enabled = true;
    return m;
}

bool simulate_cartesian_source(
    const kin::Kinematics &kin_model,
    std::size_t n,
    geom::Vec3 x_start,
    geom::Vec3 x_end,
    const double q_init[3],
    otg::Limits1D src_limits,
    std::int64_t interrupt_tick,
    geom::Vec3 &x_now,
    std::array<double, 3> &q_now,
    std::array<double, 3> &v_cap,
    std::array<double, 3> &a_cap)
{
    const double dx = x_end.x - x_start.x;
    const double dy = x_end.y - x_start.y;
    const double dz = x_end.z - x_start.z;
    const double L = std::sqrt(dx * dx + dy * dy + dz * dz);
    if(L <= 1e-12) return false;
    const geom::Vec3 u{dx / L, dy / L, dz / L};

    const auto prof_res =
        otg::plan_time_optimal({0.0, 0.0, 0.0}, {L, 0.0, 0.0}, src_limits);
    if(!prof_res) return false;
    const otg::Profile1D &prof = prof_res.value();
    if(interrupt_tick < 2 || interrupt_tick >= prof.duration_cycles()) return false;

    double q_prev2[3] = {q_init[0], q_init[1], q_init[2]};
    double q_prev1[3] = {q_init[0], q_init[1], q_init[2]};
    double q_cur[3] = {q_init[0], q_init[1], q_init[2]};

    for(std::int64_t k = 1; k <= interrupt_tick; ++k) {
        const double s = otg::sample(prof, rt::CycleTick::from_cycles(k)).position;
        const geom::Vec3 xk{x_start.x + u.x * s, x_start.y + u.y * s, x_start.z + u.z * s};
        double q_next[3] = {};
        if(kin_model.inverse(xk, q_cur, n, q_next) != rt::ErrorCode::ok) {
            return false;
        }
        for(std::size_t i = 0; i < n; ++i) {
            q_prev2[i] = q_prev1[i];
            q_prev1[i] = q_cur[i];
            q_cur[i] = q_next[i];
        }
    }

    if(kin_model.forward(q_cur, n, x_now) != rt::ErrorCode::ok) return false;
    for(std::size_t i = 0; i < 3; ++i) {
        if(i < n) {
            q_now[i] = q_cur[i];
            v_cap[i] = q_cur[i] - q_prev1[i];
            a_cap[i] = v_cap[i] - (q_prev1[i] - q_prev2[i]);
        } else {
            q_now[i] = 0.0;
            v_cap[i] = 0.0;
            a_cap[i] = 0.0;
        }
    }
    return true;
}

// Independent full-trajectory oracle verifying EVERY tick k = 1 .. base_dur + 2:
//   - soft limits, singularity margin (both q_base and q_out), branch continuity
//   - discrete 3rd-order v/a/j against member MotionLimits
//   - absolute TCP tube <= max_tcp_tube and exact match to plan.tcp_tube
//   - residual convergence <= 1e-12 and final target endpoint accuracy <= 1e-9
int verify_full_trajectory(const axis::CartesianTakeoverInput &in,
                           const axis::CartesianTakeoverPlan &plan,
                           bool is_scara)
{
    const std::size_t n = in.joint_count;
    const std::int64_t total = plan.base_duration + 2;
    double q_base_prev[3] = {in.start_joints[0], in.start_joints[1], in.start_joints[2]};
    double q_out_prev[3] = {in.start_joints[0], in.start_joints[1], in.start_joints[2]};
    double v_prev[3] = {
        in.captured_velocity[0], in.captured_velocity[1], in.captured_velocity[2]};
    double a_prev[3] = {
        in.captured_acceleration[0], in.captured_acceleration[1], in.captured_acceleration[2]};
    double q_base_cur[3] = {};
    double q_out_cur[3] = {};
    double max_tube = 0.0;
    const double tol = 1e-9;
    const double start_elbow_sign = (is_scara && in.start_joints[1] < 0.0) ? -1.0 : 1.0;

    for(std::int64_t k = 1; k <= total; ++k) {
        const double s_k =
            (k <= plan.base_duration)
                ? otg::sample(plan.base_profile, rt::CycleTick::from_cycles(k)).position
                : in.path_length;
        if(s_k < -1e-9 * std::max(1.0, in.path_length) ||
           s_k > in.path_length + 1e-9 * std::max(1.0, in.path_length)) {
            return 1;
        }
        const double sc = std::min(std::max(s_k, 0.0), in.path_length);
        const geom::Vec3 x_base{
            in.start_point.x + in.unit_direction.x * sc,
            in.start_point.y + in.unit_direction.y * sc,
            in.start_point.z + in.unit_direction.z * sc,
        };
        if(k <= plan.base_duration) {
            if(in.kinematics->inverse(x_base, q_base_prev, n, q_base_cur) != rt::ErrorCode::ok) {
                return 2;
            }
            if(in.kinematics->singularity_margin(q_base_cur, n) < in.min_singularity_margin) {
                return 3;
            }
            if(is_scara && q_base_cur[1] * start_elbow_sign <= 0.0) {
                return 14; // Branch flip on q_base!
            }
        } else {
            for(std::size_t i = 0; i < n; ++i) q_base_cur[i] = q_base_prev[i];
        }
        for(std::size_t i = 0; i < n; ++i) {
            const double r =
                (k <= plan.residual_duration && plan.residual_profiles[i].segment_count() > 0)
                    ? otg::sample(plan.residual_profiles[i], rt::CycleTick::from_cycles(k)).position
                    : 0.0;
            q_out_cur[i] = q_base_cur[i] + r;
            if(!axis::CartesianTakeoverPlanner::inside_soft_limits(
                   in.member_limits[i], q_out_cur[i])) {
                return 4;
            }
        }
        if(in.kinematics->singularity_margin(q_out_cur, n) < in.min_singularity_margin) {
            return 5;
        }
        if(is_scara && q_out_cur[1] * start_elbow_sign <= 0.0) {
            return 15; // Branch flip on q_out!
        }
        for(std::size_t i = 0; i < n; ++i) {
            const double vk = q_out_cur[i] - q_out_prev[i];
            const double ak = vk - v_prev[i];
            const double jk = ak - a_prev[i];
            const auto &ml = in.member_limits[i];
            if(std::fabs(vk) > ml.max_velocity + tol) return 6;
            if(ak > ml.max_acceleration + tol || ak < -ml.max_deceleration - tol) return 7;
            if(std::fabs(jk) > ml.max_jerk + tol) return 8;
            v_prev[i] = vk;
            a_prev[i] = ak;
        }
        if(k <= plan.residual_duration) {
            geom::Vec3 x_act{};
            if(in.kinematics->forward(q_out_cur, n, x_act) != rt::ErrorCode::ok) return 9;
            const double err = kin::detail::norm3_safe(
                x_act.x - x_base.x, x_act.y - x_base.y, x_act.z - x_base.z);
            if(err > in.max_tcp_tube + 1e-12) return 10;
            if(err > max_tube) max_tube = err;
        }
        for(std::size_t i = 0; i < n; ++i) {
            q_base_prev[i] = q_base_cur[i];
            q_out_prev[i] = q_out_cur[i];
        }
    }
    if(std::fabs(max_tube - plan.tcp_tube) > 1e-12) return 11;
    // Residual terminal convergence check
    if(plan.residual_duration > 0) {
        for(std::size_t i = 0; i < n; ++i) {
            if(plan.residual_profiles[i].segment_count() == 0) continue;
            const otg::State1D term = otg::sample(
                plan.residual_profiles[i], rt::CycleTick::from_cycles(plan.residual_duration));
            if(std::fabs(term.position) > 1e-12 ||
               std::fabs(term.velocity) > 1e-12 ||
               std::fabs(term.acceleration) > 1e-12) {
                return 16;
            }
        }
    }
    // Endpoint exactness check
    geom::Vec3 x_end_act{};
    if(in.kinematics->forward(q_out_prev, n, x_end_act) != rt::ErrorCode::ok) return 12;
    const geom::Vec3 x_target{
        in.start_point.x + in.unit_direction.x * in.path_length,
        in.start_point.y + in.unit_direction.y * in.path_length,
        in.start_point.z + in.unit_direction.z * in.path_length,
    };
    const double end_err = kin::detail::norm3_safe(
        x_end_act.x - x_target.x, x_end_act.y - x_target.y, x_end_act.z - x_target.z);
    return end_err <= 1e-9 ? 0 : 13;
}

// ============================================================================
// PART 1: Analytic TranslationPathDifferential FD-Oracle & Rejection Tests
// ============================================================================
bool run_companion_oracle_tests()
{
    int total_verified_samples = 0;

    // 1A. 2D Gantry (non-unit + negative scale, nonzero offset), >= 500 samples
    {
        const double scale[2] = {1.5, -0.75};
        const double offset[2] = {0.2, -0.3};
        const kin::CartesianGantry k(2, scale, offset);
        const kin::CartesianGantryDifferential d(2, scale, offset);
        const kin::VerifyRange ranges[2] = {{-2.5, 2.5}, {-2.5, 2.5}};
        kin::DifferentialVerifyReport rep{};
        const rt::ErrorCode rc = kin::verify_translation_path_differential(
            k, d, ranges, 550, 1.0e-9, 1.0e-7, rep, 0.0);
        if(rc != rt::ErrorCode::ok || rep.verified_samples < 500 ||
           rep.worst_qs_error > 1e-9 || rep.worst_qss_error > 1e-7) {
            std::printf("FAIL 2D Gantry FD oracle: rc=%d verified=%d qs=%.3e qss=%.3e\n",
                        static_cast<int>(rc), rep.verified_samples,
                        rep.worst_qs_error, rep.worst_qss_error);
            return false;
        }
        total_verified_samples += rep.verified_samples;
    }

    // 1B. 3D Gantry (non-unit + negative scale, nonzero offset), >= 500 samples
    {
        const double scale[3] = {2.0, -1.25, 0.8};
        const double offset[3] = {-0.1, 0.4, 0.25};
        const kin::CartesianGantry k(3, scale, offset);
        const kin::CartesianGantryDifferential d(3, scale, offset);
        const kin::VerifyRange ranges[3] = {{-2.0, 2.0}, {-2.0, 2.0}, {-2.0, 2.0}};
        kin::DifferentialVerifyReport rep{};
        const rt::ErrorCode rc = kin::verify_translation_path_differential(
            k, d, ranges, 550, 1.0e-9, 1.0e-7, rep, 0.0);
        if(rc != rt::ErrorCode::ok || rep.verified_samples < 500 ||
           rep.worst_qs_error > 1e-9 || rep.worst_qss_error > 1e-7) {
            std::printf("FAIL 3D Gantry FD oracle: rc=%d verified=%d qs=%.3e qss=%.3e\n",
                        static_cast<int>(rc), rep.verified_samples,
                        rep.worst_qs_error, rep.worst_qss_error);
            return false;
        }
        total_verified_samples += rep.verified_samples;
    }

    // 1C. 2R SCARA (+elbow and -elbow), >= 500 verified samples each
    for(int sign : {1, -1}) {
        const kin::Scara k(0.60, 0.45, false);
        const kin::ScaraDifferential d(0.60, 0.45, false);
        const kin::VerifyRange ranges[2] = {
            {-2.8, 2.8},
            sign > 0 ? kin::VerifyRange{0.25, kPi - 0.25}
                     : kin::VerifyRange{-(kPi - 0.25), -0.25},
        };
        kin::DifferentialVerifyReport rep{};
        const rt::ErrorCode rc = kin::verify_translation_path_differential(
            k, d, ranges, 600, 1.0e-9, 1.0e-7, rep, 0.15);
        if(rc != rt::ErrorCode::ok || rep.verified_samples < 500 ||
           rep.worst_qs_error > 1e-9 || rep.worst_qss_error > 1e-7) {
            std::printf("FAIL 2R SCARA (sign=%d) FD oracle: rc=%d verified=%d qs=%.3e qss=%.3e\n",
                        sign, static_cast<int>(rc), rep.verified_samples,
                        rep.worst_qs_error, rep.worst_qss_error);
            return false;
        }
        total_verified_samples += rep.verified_samples;
    }

    // 1D. 2R+Z SCARA (+elbow and -elbow), >= 500 verified samples each
    for(int sign : {1, -1}) {
        const kin::Scara k(0.55, 0.40, true);
        const kin::ScaraDifferential d(0.55, 0.40, true);
        const kin::VerifyRange ranges[3] = {
            {-2.8, 2.8},
            sign > 0 ? kin::VerifyRange{0.25, kPi - 0.25}
                     : kin::VerifyRange{-(kPi - 0.25), -0.25},
            {-1.0, 1.0},
        };
        kin::DifferentialVerifyReport rep{};
        const rt::ErrorCode rc = kin::verify_translation_path_differential(
            k, d, ranges, 600, 1.0e-9, 1.0e-7, rep, 0.15);
        if(rc != rt::ErrorCode::ok || rep.verified_samples < 500 ||
           rep.worst_qs_error > 1e-9 || rep.worst_qss_error > 1e-7) {
            std::printf("FAIL 2R+Z SCARA (sign=%d) FD oracle: rc=%d verified=%d qs=%.3e qss=%.3e\n",
                        sign, static_cast<int>(rc), rep.verified_samples,
                        rep.worst_qs_error, rep.worst_qss_error);
            return false;
        }
        total_verified_samples += rep.verified_samples;
    }

    // 1E. Fail-closed rejection & output buffer atomicity checks
    {
        const double scale[2] = {1.0, 1.0};
        const double offset[2] = {0.0, 0.0};
        const kin::CartesianGantryDifferential g2(2, scale, offset);
        const kin::Scara s3_kin(0.5, 0.4, true);
        const kin::ScaraDifferential s3(0.5, 0.4, true);
        const kin::ScaraDifferential s2(0.5, 0.4, false);

        auto check_rejected_atomic = [&](const kin::TranslationPathDifferential &diff,
                                         geom::Vec3 pt, geom::Vec3 dir,
                                         const double *q, std::size_t n,
                                         const char *label) -> bool {
            double qs[3] = {123.45, -67.89, 42.0};
            double qss[3] = {98.76, -54.32, 11.25};
            const rt::ErrorCode rc = diff.line_derivatives(pt, dir, q, n, qs, qss);
            if(rc == rt::ErrorCode::ok) {
                std::printf("FAIL rejection '%s': unexpectedly returned ok\n", label);
                return false;
            }
            if(qs[0] != 123.45 || qs[1] != -67.89 || qs[2] != 42.0 ||
               qss[0] != 98.76 || qss[1] != -54.32 || qss[2] != 11.25) {
                std::printf("FAIL rejection '%s': mutated output buffers on failure\n", label);
                return false;
            }
            return true;
        };

        const double q_g[2] = {0.5, -0.25};
        // 2D Gantry nonzero dz
        if(!check_rejected_atomic(g2, {0.5, -0.25, 0.0}, {0.0, 0.0, 1.0}, q_g, 2, "g2_dz")) return false;
        // 2D Gantry FK mismatch
        if(!check_rejected_atomic(g2, {0.501, -0.25, 0.0}, {1.0, 0.0, 0.0}, q_g, 2, "g2_fk_mismatch")) return false;
        // 2D Gantry non-unit dir
        if(!check_rejected_atomic(g2, {0.5, -0.25, 0.0}, {0.5, 0.0, 0.0}, q_g, 2, "g2_non_unit")) return false;
        // 2D Gantry wrong joint count
        if(!check_rejected_atomic(g2, {0.5, -0.25, 0.0}, {1.0, 0.0, 0.0}, q_g, 3, "g2_wrong_n")) return false;
        // NaN input
        const double q_nan[2] = {std::numeric_limits<double>::quiet_NaN(), 0.0};
        if(!check_rejected_atomic(g2, {0.5, -0.25, 0.0}, {1.0, 0.0, 0.0}, q_nan, 2, "g2_nan")) return false;

        // SCARA singular theta2 = 0 and theta2 = pi and near-singular 5e-7
        const double q_sing0[3] = {0.3, 0.0, 0.1};
        geom::Vec3 pt_s0{};
        s3_kin.forward(q_sing0, 3, pt_s0);
        if(!check_rejected_atomic(s3, pt_s0, {1.0, 0.0, 0.0}, q_sing0, 3, "s3_sing_zero")) return false;

        const double q_sing_pi[3] = {0.3, kPi, 0.1};
        geom::Vec3 pt_spi{};
        s3_kin.forward(q_sing_pi, 3, pt_spi);
        if(!check_rejected_atomic(s3, pt_spi, {1.0, 0.0, 0.0}, q_sing_pi, 3, "s3_sing_pi")) return false;

        const double q_sing_eps[3] = {0.3, 5.0e-7, 0.1};
        geom::Vec3 pt_seps{};
        s3_kin.forward(q_sing_eps, 3, pt_seps);
        if(!check_rejected_atomic(s3, pt_seps, {1.0, 0.0, 0.0}, q_sing_eps, 3, "s3_sing_eps")) return false;

        // SCARA FK mismatch
        const double q_ok[3] = {0.4, 1.1, 0.2};
        geom::Vec3 pt_ok{};
        s3_kin.forward(q_ok, 3, pt_ok);
        if(!check_rejected_atomic(s3, {pt_ok.x + 1e-4, pt_ok.y, pt_ok.z}, {1.0, 0.0, 0.0}, q_ok, 3, "s3_fk_mismatch")) return false;

        // 2R SCARA nonzero dz
        if(!check_rejected_atomic(s2, {pt_ok.x, pt_ok.y, 0.0}, {0.6, 0.0, 0.8}, q_ok, 2, "s2_dz")) return false;
    }

    std::printf("PASS Part 1: Companion FD Oracle (%d verified samples across 6 configs + 10 atomic rejections)\n",
                total_verified_samples);
    return true;
}

// ============================================================================
// PART 2: Independent Unseen Holdout (32 Gantry + 32 SCARA)
// ============================================================================
struct HoldoutScenario
{
    bool is_scara = false;
    bool is_aligned = false;
    axis::CartesianTakeoverInput input{};
};

struct HoldoutRig
{
    // Unseen 2D Gantry (non-unit + negative scale, nonzero offset)
    double g2_scale[2] = {1.5, -0.8};
    double g2_offset[2] = {0.25, -0.15};
    kin::CartesianGantry g2_kin{2, g2_scale, g2_offset};
    kin::CartesianGantryDifferential g2_diff{2, g2_scale, g2_offset};

    // Unseen 3D Gantry (non-unit + negative scale, nonzero offset)
    double g3_scale[3] = {0.8, 1.25, -1.0};
    double g3_offset[3] = {-0.1, 0.2, 0.05};
    kin::CartesianGantry g3_kin{3, g3_scale, g3_offset};
    kin::CartesianGantryDifferential g3_diff{3, g3_scale, g3_offset};

    // Unseen 2R SCARA (-elbow, larger links L1=0.90, L2=0.65)
    kin::Scara s2_kin{0.90, 0.65, false};
    kin::ScaraDifferential s2_diff{0.90, 0.65, false};

    // Unseen 2R+Z SCARA (+elbow, medium links L1=0.75, L2=0.55)
    kin::Scara s3_kin{0.75, 0.55, true};
    kin::ScaraDifferential s3_diff{0.75, 0.55, true};

    std::vector<HoldoutScenario> scenarios;

    bool build()
    {
        scenarios.clear();

        // --- 16 Unseen 2D Gantry Scenarios (asymmetric A != D, negative scale) ---
        {
            const double q0[3] = {0.0, 0.0, 0.0};
            geom::Vec3 src_start{};
            g2_kin.forward(q0, 2, src_start);
            const geom::Vec3 src_end{src_start.x + 1.4, src_start.y + 0.7, 0.0};
            const double sdx = src_end.x - src_start.x;
            const double sdy = src_end.y - src_start.y;
            const double sL = std::sqrt(sdx * sdx + sdy * sdy);
            const geom::Vec3 su{sdx / sL, sdy / sL, 0.0};
            const geom::Vec3 e1{-su.y, su.x, 0.0};

            // Asymmetric command and member limits (scaled to each axis's scale factor)
            const otg::Limits1D cmd{0.018, 0.0035, 0.0050, 0.0022};
            const std::array<axis::MotionLimits, 3> ml = {{
                // |scale_x| = 1.5 -> joint speed = tcp / 1.5
                make_ml(0.015, 0.0030, 0.0042, 0.0020, -4.0, 4.0),
                // |scale_y| = 0.8 -> joint speed = tcp / 0.8
                make_ml(0.026, 0.0052, 0.0072, 0.0034, -4.0, 4.0),
                make_ml(1.0, 1.0, 1.0, 1.0, -4.0, 4.0),
            }};

            const auto sp = otg::plan_time_optimal({0.0, 0.0, 0.0}, {sL, 0.0, 0.0}, cmd).value();
            const std::int64_t sdur = sp.duration_cycles();
            const std::int64_t phases[2] = {5, sdur / 2};

            struct TSpec { double deg; double len; bool aligned; };
            const TSpec targets[8] = {
                {0.0,   0.85, true},
                {0.0,   0.10, true},
                {12.0,  0.70, false},
                {-28.0, 0.65, false},
                {50.0,  0.55, false},
                {-80.0, 0.50, false},
                {105.0, 0.45, false},
                {180.0, 0.45, false},
            };
            for(int p = 0; p < 2; ++p) {
                geom::Vec3 x_now{};
                std::array<double, 3> q_now{}, v_cap{}, a_cap{};
                if(!simulate_cartesian_source(g2_kin, 2, src_start, src_end, q0, cmd,
                                              phases[p], x_now, q_now, v_cap, a_cap)) {
                    return false;
                }
                for(int t = 0; t < 8; ++t) {
                    const double rad = targets[t].deg * kPi / 180.0;
                    const geom::Vec3 dir{
                        std::cos(rad) * su.x + std::sin(rad) * e1.x,
                        std::cos(rad) * su.y + std::sin(rad) * e1.y,
                        0.0,
                    };
                    HoldoutScenario sc{};
                    sc.is_scara = false;
                    sc.is_aligned = targets[t].aligned;
                    sc.input.kinematics = &g2_kin;
                    sc.input.differential = &g2_diff;
                    sc.input.min_singularity_margin = 0.0;
                    sc.input.joint_count = 2;
                    sc.input.start_point = x_now;
                    sc.input.unit_direction = dir;
                    sc.input.path_length = targets[t].len;
                    sc.input.start_joints = q_now;
                    sc.input.captured_velocity = v_cap;
                    sc.input.captured_acceleration = a_cap;
                    sc.input.base_command_limits = cmd;
                    sc.input.member_limits = ml;
                    sc.input.max_tcp_tube = 0.05;
                    scenarios.push_back(sc);
                }
            }
        }

        // --- 16 Unseen 3D Gantry Scenarios (asymmetric A != D, 3D oblique + short) ---
        {
            const double q0[3] = {0.1, -0.2, 0.05};
            geom::Vec3 src_start{};
            g3_kin.forward(q0, 3, src_start);
            const geom::Vec3 src_end{src_start.x + 1.1, src_start.y - 0.8, src_start.z + 0.45};
            const double sdx = src_end.x - src_start.x;
            const double sdy = src_end.y - src_start.y;
            const double sdz = src_end.z - src_start.z;
            const double sL = std::sqrt(sdx * sdx + sdy * sdy + sdz * sdz);
            const geom::Vec3 su{sdx / sL, sdy / sL, sdz / sL};
            const double e1l = std::sqrt(su.x * su.x + su.y * su.y);
            const geom::Vec3 e1{-su.y / e1l, su.x / e1l, 0.0};
            const geom::Vec3 e2{
                su.y * e1.z - su.z * e1.y,
                su.z * e1.x - su.x * e1.z,
                su.x * e1.y - su.y * e1.x,
            };

            const otg::Limits1D cmd{0.020, 0.0040, 0.0055, 0.0025};
            const std::array<axis::MotionLimits, 3> ml = {{
                // |scale_x| = 0.8
                make_ml(0.028, 0.0058, 0.0076, 0.0036, -4.0, 4.0),
                // |scale_y| = 1.25
                make_ml(0.018, 0.0038, 0.0050, 0.0024, -4.0, 4.0),
                // |scale_z| = 1.0
                make_ml(0.022, 0.0045, 0.0060, 0.0028, -4.0, 4.0),
            }};

            const auto sp = otg::plan_time_optimal({0.0, 0.0, 0.0}, {sL, 0.0, 0.0}, cmd).value();
            const std::int64_t sdur = sp.duration_cycles();
            const std::int64_t phases[2] = {6, sdur - 5};

            struct TSpec { double deg; double tilt; double len; bool aligned; };
            const TSpec targets[8] = {
                {0.0,    0.0,  0.80, true},
                {0.0,    0.0,  0.11, true},
                {-14.0,  6.0,  0.70, false},
                {33.0,  -10.0, 0.65, false},
                {-55.0,  14.0, 0.55, false},
                {85.0,  -8.0,  0.50, false},
                {-115.0, 5.0,  0.45, false},
                {180.0,  0.0,  0.45, false},
            };
            for(int p = 0; p < 2; ++p) {
                geom::Vec3 x_now{};
                std::array<double, 3> q_now{}, v_cap{}, a_cap{};
                if(!simulate_cartesian_source(g3_kin, 3, src_start, src_end, q0, cmd,
                                              phases[p], x_now, q_now, v_cap, a_cap)) {
                    return false;
                }
                for(int t = 0; t < 8; ++t) {
                    const double rad = targets[t].deg * kPi / 180.0;
                    const double til = targets[t].tilt * kPi / 180.0;
                    geom::Vec3 dir{
                        std::cos(til) * (std::cos(rad) * su.x + std::sin(rad) * e1.x) + std::sin(til) * e2.x,
                        std::cos(til) * (std::cos(rad) * su.y + std::sin(rad) * e1.y) + std::sin(til) * e2.y,
                        std::cos(til) * (std::cos(rad) * su.z + std::sin(rad) * e1.z) + std::sin(til) * e2.z,
                    };
                    const double dn = kin::detail::norm3_safe(dir.x, dir.y, dir.z);
                    dir.x /= dn; dir.y /= dn; dir.z /= dn;
                    HoldoutScenario sc{};
                    sc.is_scara = false;
                    sc.is_aligned = targets[t].aligned;
                    sc.input.kinematics = &g3_kin;
                    sc.input.differential = &g3_diff;
                    sc.input.min_singularity_margin = 0.0;
                    sc.input.joint_count = 3;
                    sc.input.start_point = x_now;
                    sc.input.unit_direction = dir;
                    sc.input.path_length = targets[t].len;
                    sc.input.start_joints = q_now;
                    sc.input.captured_velocity = v_cap;
                    sc.input.captured_acceleration = a_cap;
                    sc.input.base_command_limits = cmd;
                    sc.input.member_limits = ml;
                    sc.input.max_tcp_tube = 0.05;
                    scenarios.push_back(sc);
                }
            }
        }

        // --- 16 Unseen 2R SCARA Scenarios (-elbow branch, L1=0.90, L2=0.65, asymmetric A!=D) ---
        {
            const double q_seed[3] = {0.4, -1.2, 0.0};
            const geom::Vec3 src_start{0.95, 0.25, 0.0};
            const geom::Vec3 src_end{0.30, 0.98, 0.0};
            double q0[3] = {};
            if(s2_kin.inverse(src_start, q_seed, 2, q0) != rt::ErrorCode::ok) return false;
            const double sdx = src_end.x - src_start.x;
            const double sdy = src_end.y - src_start.y;
            const double sL = std::sqrt(sdx * sdx + sdy * sdy);
            const geom::Vec3 su{sdx / sL, sdy / sL, 0.0};
            const geom::Vec3 e1{-su.y, su.x, 0.0};

            const otg::Limits1D cmd{0.022, 0.0040, 0.0052, 0.0026};
            const std::array<axis::MotionLimits, 3> ml = {{
                make_ml(0.065, 0.011, 0.014, 0.0085, -3.1, 3.1),
                make_ml(0.065, 0.011, 0.014, 0.0085, -3.1, 3.1),
                make_ml(1.0, 1.0, 1.0, 1.0, -2.0, 2.0),
            }};

            const auto sp = otg::plan_time_optimal({0.0, 0.0, 0.0}, {sL, 0.0, 0.0}, cmd).value();
            const std::int64_t sdur = sp.duration_cycles();
            const std::int64_t phases[2] = {5, sdur / 2};

            struct TSpec { double deg; double len; bool aligned; };
            const TSpec targets[8] = {
                {0.0,    0.36, true},
                {0.0,    0.13, true},
                {-18.0,  0.32, false},
                {40.0,   0.30, false},
                {-65.0,  0.28, false},
                {90.0,   0.26, false},
                {-135.0, 0.30, false},
                {180.0,  0.34, false},
            };
            for(int p = 0; p < 2; ++p) {
                geom::Vec3 x_now{};
                std::array<double, 3> q_now{}, v_cap{}, a_cap{};
                if(!simulate_cartesian_source(s2_kin, 2, src_start, src_end, q0, cmd,
                                              phases[p], x_now, q_now, v_cap, a_cap)) {
                    return false;
                }
                for(int t = 0; t < 8; ++t) {
                    const double rad = targets[t].deg * kPi / 180.0;
                    geom::Vec3 dir{
                        std::cos(rad) * su.x + std::sin(rad) * e1.x,
                        std::cos(rad) * su.y + std::sin(rad) * e1.y,
                        0.0,
                    };
                    double len = targets[t].len;
                    auto ensure_ws = [&]() {
                        axis::CartesianTakeoverInput probe{};
                        probe.kinematics = &s2_kin;
                        probe.min_singularity_margin = 0.10;
                        probe.joint_count = 2;
                        probe.start_point = x_now;
                        probe.unit_direction = dir;
                        probe.path_length = len;
                        probe.start_joints = q_now;
                        probe.member_limits = ml;
                        axis::CartesianTakeoverCallCounts c{};
                        return axis::CartesianTakeoverPlanner::prevalidate_base_line(probe, c) ==
                               rt::ErrorCode::ok;
                    };
                    if(!ensure_ws()) {
                        dir.x = std::cos(rad) * su.x - std::sin(rad) * e1.x;
                        dir.y = std::cos(rad) * su.y - std::sin(rad) * e1.y;
                        if(!ensure_ws()) len = 0.16;
                    }
                    HoldoutScenario sc{};
                    sc.is_scara = true;
                    sc.is_aligned = targets[t].aligned;
                    sc.input.kinematics = &s2_kin;
                    sc.input.differential = &s2_diff;
                    sc.input.min_singularity_margin = 0.10;
                    sc.input.joint_count = 2;
                    sc.input.start_point = x_now;
                    sc.input.unit_direction = dir;
                    sc.input.path_length = len;
                    sc.input.start_joints = q_now;
                    sc.input.captured_velocity = v_cap;
                    sc.input.captured_acceleration = a_cap;
                    sc.input.base_command_limits = cmd;
                    sc.input.member_limits = ml;
                    sc.input.max_tcp_tube = 0.05;
                    scenarios.push_back(sc);
                }
            }
        }

        // --- 16 Unseen 2R+Z SCARA Scenarios (+elbow, L1=0.75, L2=0.55, asymmetric A!=D) ---
        {
            const double q_seed[3] = {0.1, 1.15, 0.0};
            const geom::Vec3 src_start{0.82, 0.22, -0.15};
            const geom::Vec3 src_end{0.25, 0.85, 0.25};
            double q0[3] = {};
            if(s3_kin.inverse(src_start, q_seed, 3, q0) != rt::ErrorCode::ok) return false;
            const double sdx = src_end.x - src_start.x;
            const double sdy = src_end.y - src_start.y;
            const double sdz = src_end.z - src_start.z;
            const double sL = std::sqrt(sdx * sdx + sdy * sdy + sdz * sdz);
            const geom::Vec3 su{sdx / sL, sdy / sL, sdz / sL};
            const double e1l = std::sqrt(su.x * su.x + su.y * su.y);
            const geom::Vec3 e1{-su.y / e1l, su.x / e1l, 0.0};
            const geom::Vec3 e2{
                su.y * e1.z - su.z * e1.y,
                su.z * e1.x - su.x * e1.z,
                su.x * e1.y - su.y * e1.x,
            };

            const otg::Limits1D cmd{0.020, 0.0038, 0.0048, 0.0024};
            const std::array<axis::MotionLimits, 3> ml = {{
                make_ml(0.070, 0.012, 0.015, 0.009, -3.1, 3.1),
                make_ml(0.070, 0.012, 0.015, 0.009, -3.1, 3.1),
                make_ml(0.032, 0.006, 0.008, 0.0045, -1.2, 1.2),
            }};

            const auto sp = otg::plan_time_optimal({0.0, 0.0, 0.0}, {sL, 0.0, 0.0}, cmd).value();
            const std::int64_t sdur = sp.duration_cycles();
            const std::int64_t phases[2] = {6, sdur - 5};

            struct TSpec { double deg; double tilt; double len; bool aligned; };
            const TSpec targets[8] = {
                {0.0,    0.0,  0.34, true},
                {0.0,    0.0,  0.12, true},
                {22.0,  -6.0,  0.30, false},
                {-38.0,  9.0,  0.28, false},
                {62.0,  -8.0,  0.26, false},
                {-92.0,  5.0,  0.26, false},
                {130.0, -6.0,  0.28, false},
                {180.0,  0.0,  0.30, false},
            };
            for(int p = 0; p < 2; ++p) {
                geom::Vec3 x_now{};
                std::array<double, 3> q_now{}, v_cap{}, a_cap{};
                if(!simulate_cartesian_source(s3_kin, 3, src_start, src_end, q0, cmd,
                                              phases[p], x_now, q_now, v_cap, a_cap)) {
                    return false;
                }
                for(int t = 0; t < 8; ++t) {
                    const double rad = targets[t].deg * kPi / 180.0;
                    const double til = targets[t].tilt * kPi / 180.0;
                    geom::Vec3 dir{
                        std::cos(til) * (std::cos(rad) * su.x + std::sin(rad) * e1.x) + std::sin(til) * e2.x,
                        std::cos(til) * (std::cos(rad) * su.y + std::sin(rad) * e1.y) + std::sin(til) * e2.y,
                        std::cos(til) * (std::cos(rad) * su.z + std::sin(rad) * e1.z) + std::sin(til) * e2.z,
                    };
                    double dn = kin::detail::norm3_safe(dir.x, dir.y, dir.z);
                    dir.x /= dn; dir.y /= dn; dir.z /= dn;
                    double len = targets[t].len;
                    auto ensure_ws = [&]() {
                        axis::CartesianTakeoverInput probe{};
                        probe.kinematics = &s3_kin;
                        probe.min_singularity_margin = 0.10;
                        probe.joint_count = 3;
                        probe.start_point = x_now;
                        probe.unit_direction = dir;
                        probe.path_length = len;
                        probe.start_joints = q_now;
                        probe.member_limits = ml;
                        axis::CartesianTakeoverCallCounts c{};
                        return axis::CartesianTakeoverPlanner::prevalidate_base_line(probe, c) ==
                               rt::ErrorCode::ok;
                    };
                    if(!ensure_ws()) {
                        dir.x = std::cos(rad) * su.x - std::sin(rad) * e1.x;
                        dir.y = std::cos(rad) * su.y - std::sin(rad) * e1.y;
                        dir.z = su.z * std::cos(rad);
                        dn = kin::detail::norm3_safe(dir.x, dir.y, dir.z);
                        dir.x /= dn; dir.y /= dn; dir.z /= dn;
                        if(!ensure_ws()) len = 0.16;
                    }
                    HoldoutScenario sc{};
                    sc.is_scara = true;
                    sc.is_aligned = targets[t].aligned;
                    sc.input.kinematics = &s3_kin;
                    sc.input.differential = &s3_diff;
                    sc.input.min_singularity_margin = 0.10;
                    sc.input.joint_count = 3;
                    sc.input.start_point = x_now;
                    sc.input.unit_direction = dir;
                    sc.input.path_length = len;
                    sc.input.start_joints = q_now;
                    sc.input.captured_velocity = v_cap;
                    sc.input.captured_acceleration = a_cap;
                    sc.input.base_command_limits = cmd;
                    sc.input.member_limits = ml;
                    sc.input.max_tcp_tube = 0.05;
                    scenarios.push_back(sc);
                }
            }
        }
        return scenarios.size() == 64;
    }
};

bool run_independent_holdout(HoldoutRig &rig)
{
    if(!rig.build()) {
        std::printf("FAIL Part 2: failed to construct holdout scenarios\n");
        return false;
    }

    int g_total = 0, g_act = 0, ga_total = 0, ga_act = 0;
    int s_total = 0, s_act = 0, sa_total = 0, sa_act = 0;
    std::size_t max_diff = 0, max_inv = 0, max_fwd = 0;
    double worst_tube = 0.0;

    for(std::size_t idx = 0; idx < rig.scenarios.size(); ++idx) {
        const auto &sc = rig.scenarios[idx];
        axis::CartesianTakeoverInput in_copy = sc.input;
        axis::CartesianTakeoverCallCounts pv_calls{};
        if(axis::CartesianTakeoverPlanner::prevalidate_base_line(
               in_copy, pv_calls, &in_copy.prevalidated_grid) != rt::ErrorCode::ok) {
            std::printf("FAIL Part 2: holdout scenario %zu base line invalid\n", idx);
            return false;
        }
        in_copy.has_prevalidated_grid = true;
        axis::CartesianTakeoverPlan plan{};
        axis::CartesianTakeoverCallCounts plan_calls{};
        const rt::ErrorCode rc = axis::CartesianTakeoverPlanner::plan(in_copy, plan, plan_calls);

        const std::size_t total_diff = plan_calls.differential;
        const std::size_t total_inv = pv_calls.inverse + plan_calls.inverse;
        const std::size_t total_fwd = 1 + plan_calls.forward; // +1 initial FK in AxisGroup
        if(total_diff > max_diff) max_diff = total_diff;
        if(total_inv > max_inv) max_inv = total_inv;
        if(total_fwd > max_fwd) max_fwd = total_fwd;

        // Pre-registered hard call budgets (D07 / S4 #4)
        if(total_diff > 1 || total_inv > 1593 || total_fwd > 1561) {
            std::printf("FAIL Part 2: call budget exceeded on holdout %zu (diff=%zu inv=%zu fwd=%zu)\n",
                        idx, total_diff, total_inv, total_fwd);
            return false;
        }

        if(sc.is_scara) {
            ++s_total;
            if(sc.is_aligned) ++sa_total;
        } else {
            ++g_total;
            if(sc.is_aligned) ++ga_total;
        }

        if(rc == rt::ErrorCode::ok) {
            if(plan.tcp_tube > 0.05 + 1e-12) {
                std::printf("FAIL Part 2: holdout %zu tcp_tube=%.6f > 0.05\n", idx, plan.tcp_tube);
                return false;
            }
            const int vrc = verify_full_trajectory(sc.input, plan, sc.is_scara);
            if(vrc != 0) {
                std::printf("FAIL Part 2: holdout %zu full trajectory verify error %d\n", idx, vrc);
                return false;
            }
            if(plan.tcp_tube > worst_tube) worst_tube = plan.tcp_tube;
            if(sc.is_scara) {
                ++s_act;
                if(sc.is_aligned) ++sa_act;
            } else {
                ++g_act;
                if(sc.is_aligned) ++ga_act;
            }
        }
    }

    const double g_pct = 100.0 * g_act / g_total;
    const double ga_pct = 100.0 * ga_act / ga_total;
    const double s_pct = 100.0 * s_act / s_total;
    const double sa_pct = 100.0 * sa_act / sa_total;

    std::printf("Holdout Results (64 unseen scenarios):\n");
    std::printf("  Gantry: %d/%d (%.1f%%, gate >=50%%) | Aligned: %d/%d (%.1f%%, gate >=85%%)\n",
                g_act, g_total, g_pct, ga_act, ga_total, ga_pct);
    std::printf("  SCARA : %d/%d (%.1f%%, gate >=55%%) | Aligned: %d/%d (%.1f%%, gate >=85%%)\n",
                s_act, s_total, s_pct, sa_act, sa_total, sa_pct);
    std::printf("  Worst TCP tube: %.6f (<=0.05) | Peak calls: diff=%zu/1 inv=%zu/1593 fwd=%zu/1561\n",
                worst_tube, max_diff, max_inv, max_fwd);

    if(ga_pct < 85.0 || sa_pct < 85.0 || g_pct < 50.0 || s_pct < 55.0) {
        std::printf("FAIL Part 2: Pre-registered Stage-5A holdout threshold NOT met!\n");
        return false;
    }
    std::printf("PASS Part 2: Independent Holdout passed ALL pre-registered thresholds\n");
    return true;
}

// ============================================================================
// PART 3: Three Dedicated Soft-Limit & Singularity Stress Holdout Classes
// ============================================================================
bool run_stress_holdouts()
{
    const double g_scale[2] = {1.0, 1.0};
    const double g_offset[2] = {0.0, 0.0};
    const kin::CartesianGantry gantry_k(2, g_scale, g_offset);
    const kin::CartesianGantryDifferential gantry_d(2, g_scale, g_offset);

    const kin::Scara scara_k(0.60, 0.45, false);
    const kin::ScaraDifferential scara_d(0.60, 0.45, false);

    // ---- Class S1: Near-limit safe pass (3 Gantry + 3 SCARA) ----
    {
        // Gantry S1: moving +X at v=0.012, turning +Y; X excursion ~ 0.018.
        // Put max_position on X at x0 + 0.028 (tight safe margin ~0.010).
        for(int c = 0; c < 3; ++c) {
            const double vx = 0.008 + 0.002 * c;
            axis::CartesianTakeoverInput in{};
            in.kinematics = &gantry_k;
            in.differential = &gantry_d;
            in.min_singularity_margin = 0.0;
            in.joint_count = 2;
            in.start_point = {1.0, 0.5, 0.0};
            in.unit_direction = {0.0, 1.0, 0.0};
            in.path_length = 0.40;
            in.start_joints = {1.0, 0.5, 0.0};
            in.captured_velocity = {vx, 0.0, 0.0};
            in.captured_acceleration = {0.0, 0.0, 0.0};
            in.base_command_limits = {0.020, 0.005, 0.005, 0.003};
            in.member_limits[0] = make_ml(0.020, 0.005, 0.005, 0.003, -2.0, 1.0 + 0.032);
            in.member_limits[1] = make_ml(0.020, 0.005, 0.005, 0.003, 0.495, 0.905);
            in.max_tcp_tube = 0.05;

            axis::CartesianTakeoverPlan plan{};
            axis::CartesianTakeoverCallCounts calls{};
            if(axis::CartesianTakeoverPlanner::prevalidate_base_line(in, calls) != rt::ErrorCode::ok ||
               axis::CartesianTakeoverPlanner::plan(in, plan, calls) != rt::ErrorCode::ok ||
               verify_full_trajectory(in, plan, false) != 0) {
                std::printf("FAIL Stress S1 Gantry case %d\n", c);
                return false;
            }
        }
        // SCARA S1: near theta2 upper soft limit, safe pass
        for(int c = 0; c < 3; ++c) {
            const double q_seed[3] = {0.2, 1.2 + 0.1 * c, 0.0};
            geom::Vec3 x0{};
            scara_k.forward(q_seed, 2, x0);
            const geom::Vec3 dir{0.0, 1.0, 0.0};
            axis::CartesianTakeoverInput in{};
            in.kinematics = &scara_k;
            in.differential = &scara_d;
            in.min_singularity_margin = 0.12;
            in.joint_count = 2;
            in.start_point = x0;
            in.unit_direction = dir;
            in.path_length = 0.18;
            in.start_joints = {q_seed[0], q_seed[1], 0.0};
            // Obtain actual aligned velocity via differential
            double qs[2] = {}, qss[2] = {};
            scara_d.line_derivatives(x0, dir, q_seed, 2, qs, qss);
            in.captured_velocity = {qs[0] * 0.010, qs[1] * 0.010, 0.0};
            in.captured_acceleration = {qss[0] * 0.0001, qss[1] * 0.0001, 0.0};
            in.base_command_limits = {0.018, 0.004, 0.004, 0.0025};
            // Check endpoint joints to place tight safe soft limits (+/- 0.015 around range)
            double q_end[2] = {};
            const geom::Vec3 xe{x0.x, x0.y + in.path_length, 0.0};
            scara_k.inverse(xe, q_seed, 2, q_end);
            const double t0_lo = std::min(q_seed[0], q_end[0]) - 0.05;
            const double t0_hi = std::max(q_seed[0], q_end[0]) + 0.05;
            const double t1_lo = std::min(q_seed[1], q_end[1]) - 0.05;
            const double t1_hi = std::max(q_seed[1], q_end[1]) + 0.05;
            in.member_limits[0] = make_ml(0.08, 0.015, 0.015, 0.010, t0_lo, t0_hi);
            in.member_limits[1] = make_ml(0.08, 0.015, 0.015, 0.010, t1_lo, t1_hi);
            in.max_tcp_tube = 0.05;

            axis::CartesianTakeoverPlan plan{};
            axis::CartesianTakeoverCallCounts calls{};
            if(axis::CartesianTakeoverPlanner::prevalidate_base_line(in, calls) != rt::ErrorCode::ok ||
               axis::CartesianTakeoverPlanner::plan(in, plan, calls) != rt::ErrorCode::ok ||
               verify_full_trajectory(in, plan, true) != 0) {
                std::printf("FAIL Stress S1 SCARA case %d\n", c);
                return false;
            }
        }
    }

    // ---- Class S2: Mid-connector residual soft-limit violation MUST reject (3 Gantry + 3 SCARA) ----
    {
        // Gantry S2: base line moves +Y at x=1.0 (100% inside x <= 1.001!),
        // but lateral speed vx = +0.015 > 0.001 immediately pushes q_out[0] past 1.001!
        for(int c = 0; c < 3; ++c) {
            axis::CartesianTakeoverInput in{};
            in.kinematics = &gantry_k;
            in.differential = &gantry_d;
            in.min_singularity_margin = 0.0;
            in.joint_count = 2;
            in.start_point = {1.0, 0.5, 0.0};
            in.unit_direction = {0.0, 1.0, 0.0};
            in.path_length = 0.40;
            in.start_joints = {1.0, 0.5, 0.0};
            in.captured_velocity = {0.012 + 0.002 * c, 0.0, 0.0};
            in.captured_acceleration = {0.0, 0.0, 0.0};
            in.base_command_limits = {0.020, 0.005, 0.005, 0.003};
            in.member_limits[0] = make_ml(0.020, 0.005, 0.005, 0.003, -2.0, 1.0005);
            in.member_limits[1] = make_ml(0.020, 0.005, 0.005, 0.003, -2.0, 2.0);
            in.max_tcp_tube = 0.05;

            axis::CartesianTakeoverCallCounts pv{};
            if(axis::CartesianTakeoverPlanner::prevalidate_base_line(in, pv) != rt::ErrorCode::ok) {
                std::printf("FAIL Stress S2 Gantry %d: base line should be valid\n", c);
                return false;
            }
            axis::CartesianTakeoverPlan plan{};
            axis::CartesianTakeoverCallCounts calls{};
            if(axis::CartesianTakeoverPlanner::plan(in, plan, calls) == rt::ErrorCode::ok) {
                std::printf("FAIL Stress S2 Gantry %d: mid-connector wall breach was NOT rejected!\n", c);
                return false;
            }
        }
        // SCARA S2: base line stays strictly inside theta2 <= q0[1] + 0.001 (moving outward reduces theta2),
        // while captured joint velocity +0.025 on theta2 pushes q_out[1] past max_position!
        for(int c = 0; c < 3; ++c) {
            const double q0[2] = {0.3, 1.3 + 0.1 * c};
            geom::Vec3 x0{};
            scara_k.forward(q0, 2, x0);
            const double r0 = std::sqrt(x0.x * x0.x + x0.y * x0.y);
            // Outward radial line decreases theta2 monotonically along base!
            const geom::Vec3 dir{x0.x / r0, x0.y / r0, 0.0};
            axis::CartesianTakeoverInput in{};
            in.kinematics = &scara_k;
            in.differential = &scara_d;
            in.min_singularity_margin = 0.10;
            in.joint_count = 2;
            in.start_point = x0;
            in.unit_direction = dir;
            in.path_length = 0.12;
            in.start_joints = {q0[0], q0[1], 0.0};
            in.captured_velocity = {0.0, 0.025 + 0.005 * c, 0.0}; // moving +theta2 into wall!
            in.captured_acceleration = {0.0, 0.0, 0.0};
            in.base_command_limits = {0.015, 0.003, 0.003, 0.002};
            in.member_limits[0] = make_ml(0.08, 0.015, 0.015, 0.010, -3.0, 3.0);
            in.member_limits[1] = make_ml(0.08, 0.015, 0.015, 0.010, 0.2, q0[1] + 0.001);
            in.max_tcp_tube = 0.05;

            axis::CartesianTakeoverCallCounts pv{};
            if(axis::CartesianTakeoverPlanner::prevalidate_base_line(in, pv) != rt::ErrorCode::ok) {
                std::printf("FAIL Stress S2 SCARA %d: base line should be valid\n", c);
                return false;
            }
            axis::CartesianTakeoverPlan plan{};
            axis::CartesianTakeoverCallCounts calls{};
            if(axis::CartesianTakeoverPlanner::plan(in, plan, calls) == rt::ErrorCode::ok) {
                std::printf("FAIL Stress S2 SCARA %d: mid-connector theta2 wall breach NOT rejected!\n", c);
                return false;
            }
        }
    }

    // ---- Class S3: Endpoint & Singularity-neighborhood violations MUST reject ----
    {
        // S3a: Gantry endpoint breaches max_position (prevalidate_base_line rejects)
        {
            axis::CartesianTakeoverInput in{};
            in.kinematics = &gantry_k;
            in.differential = &gantry_d;
            in.min_singularity_margin = 0.0;
            in.joint_count = 2;
            in.start_point = {0.0, 0.0, 0.0};
            in.unit_direction = {1.0, 0.0, 0.0};
            in.path_length = 1.0;
            in.start_joints = {0.0, 0.0, 0.0};
            in.captured_velocity = {0.01, 0.0, 0.0};
            in.base_command_limits = {0.02, 0.004, 0.004, 0.002};
            in.member_limits[0] = make_ml(0.02, 0.004, 0.004, 0.002, -2.0, 0.80);
            in.member_limits[1] = make_ml(0.02, 0.004, 0.004, 0.002, -2.0, 2.0);
            in.max_tcp_tube = 0.05;
            axis::CartesianTakeoverCallCounts pv{};
            if(axis::CartesianTakeoverPlanner::prevalidate_base_line(in, pv) == rt::ErrorCode::ok) {
                std::printf("FAIL Stress S3a: Gantry endpoint soft-limit breach passed prevalidate!\n");
                return false;
            }
        }
        // S3b: SCARA endpoint breaches min_singularity_margin (near full extension theta2 -> 0)
        {
            const double q0[2] = {0.1, 0.35};
            geom::Vec3 x0{};
            scara_k.forward(q0, 2, x0);
            const double r0 = std::sqrt(x0.x * x0.x + x0.y * x0.y);
            axis::CartesianTakeoverInput in{};
            in.kinematics = &scara_k;
            in.differential = &scara_d;
            in.min_singularity_margin = 0.18;
            in.joint_count = 2;
            in.start_point = x0;
            in.unit_direction = {x0.x / r0, x0.y / r0, 0.0};
            in.path_length = (0.60 + 0.45 - 0.002) - r0; // drives theta2 < 0.18
            in.start_joints = {q0[0], q0[1], 0.0};
            in.captured_velocity = {0.0, -0.01, 0.0};
            in.base_command_limits = {0.015, 0.003, 0.003, 0.002};
            in.member_limits[0] = make_ml(0.08, 0.015, 0.015, 0.010, -3.0, 3.0);
            in.member_limits[1] = make_ml(0.08, 0.015, 0.015, 0.010, -3.0, 3.0);
            in.max_tcp_tube = 0.05;
            axis::CartesianTakeoverCallCounts pv{};
            if(axis::CartesianTakeoverPlanner::prevalidate_base_line(in, pv) == rt::ErrorCode::ok) {
                std::printf("FAIL Stress S3b: SCARA endpoint singularity breach passed prevalidate!\n");
                return false;
            }
        }
        // S3c: SCARA base line moves AWAY from singularity (inward, increasing theta2 >= 0.21),
        //      so prevalidate passes, BUT residual velocity -0.035 on theta2 pushes q_out[1]
        //      below min_singularity_margin = 0.20! Planner MUST reject!
        for(int c = 0; c < 2; ++c) {
            const double q0[2] = {0.2, 0.205 + 0.002 * c};
            geom::Vec3 x0{};
            scara_k.forward(q0, 2, x0);
            const double r0 = std::sqrt(x0.x * x0.x + x0.y * x0.y);
            // Inward radial line increases theta2 monotonically!
            axis::CartesianTakeoverInput in{};
            in.kinematics = &scara_k;
            in.differential = &scara_d;
            in.min_singularity_margin = 0.20;
            in.joint_count = 2;
            in.start_point = x0;
            in.unit_direction = {-x0.x / r0, -x0.y / r0, 0.0};
            in.path_length = 0.18;
            in.start_joints = {q0[0], q0[1], 0.0};
            in.captured_velocity = {0.0, -0.035, 0.0}; // drives q_out[1] < 0.20!
            in.captured_acceleration = {0.0, 0.0, 0.0};
            in.base_command_limits = {0.015, 0.003, 0.003, 0.002};
            in.member_limits[0] = make_ml(0.08, 0.015, 0.015, 0.010, -3.0, 3.0);
            in.member_limits[1] = make_ml(0.08, 0.015, 0.015, 0.010, -3.0, 3.0);
            in.max_tcp_tube = 0.05;

            axis::CartesianTakeoverCallCounts pv{};
            if(axis::CartesianTakeoverPlanner::prevalidate_base_line(in, pv) != rt::ErrorCode::ok) {
                std::printf("FAIL Stress S3c %d: base line should be valid\n", c);
                return false;
            }
            axis::CartesianTakeoverPlan plan{};
            axis::CartesianTakeoverCallCounts calls{};
            if(axis::CartesianTakeoverPlanner::plan(in, plan, calls) == rt::ErrorCode::ok) {
                std::printf("FAIL Stress S3c %d: mid-connector singularity breach NOT rejected!\n", c);
                return false;
            }
        }
        // S3d: SCARA start configuration already below min_singularity_margin -> reject!
        {
            const double q0[2] = {0.2, 0.10};
            geom::Vec3 x0{};
            scara_k.forward(q0, 2, x0);
            axis::CartesianTakeoverInput in{};
            in.kinematics = &scara_k;
            in.differential = &scara_d;
            in.min_singularity_margin = 0.20;
            in.joint_count = 2;
            in.start_point = x0;
            in.unit_direction = {-1.0, 0.0, 0.0};
            in.path_length = 0.15;
            in.start_joints = {q0[0], q0[1], 0.0};
            in.captured_velocity = {0.0, 0.01, 0.0};
            in.base_command_limits = {0.015, 0.003, 0.003, 0.002};
            in.member_limits[0] = make_ml(0.08, 0.015, 0.015, 0.010, -3.0, 3.0);
            in.member_limits[1] = make_ml(0.08, 0.015, 0.015, 0.010, -3.0, 3.0);
            in.max_tcp_tube = 0.05;
            axis::CartesianTakeoverPlan plan{};
            axis::CartesianTakeoverCallCounts calls{};
            if(axis::CartesianTakeoverPlanner::plan(in, plan, calls) == rt::ErrorCode::ok) {
                std::printf("FAIL Stress S3d: singular start NOT rejected!\n");
                return false;
            }
        }
    }

    std::printf("PASS Part 3: Soft-Limit & Singularity Stress Holdouts (S1=6/6 pass, S2=6/6 caught, S3=5/5 caught)\n");
    return true;
}

// ============================================================================
// PART 4: Submit Latency WCET Benchmark (Enforced <= 250 us P99 in Release)
// ============================================================================
bool run_wcet_benchmark(const HoldoutRig &rig, bool enforce_release_gate)
{
    std::vector<double> gantry_us;
    std::vector<double> scara_us;
    constexpr std::size_t kWarmup = 3;
    constexpr std::size_t kReps = 20; // 32 * 20 = 640 measured submissions per topology
    gantry_us.reserve(std::size_t{32} * kReps);
    scara_us.reserve(std::size_t{32} * kReps);

    volatile double sink = 0.0;
    for(std::size_t r = 0; r < kWarmup + kReps; ++r) {
        for(const auto &sc : rig.scenarios) {
            axis::CartesianTakeoverInput in_copy = sc.input;
            axis::CartesianTakeoverPlan plan{};
            axis::CartesianTakeoverCallCounts pv_calls{};
            axis::CartesianTakeoverCallCounts plan_calls{};
            const auto t0 = std::chrono::steady_clock::now();
            const rt::ErrorCode pv_rc =
                axis::CartesianTakeoverPlanner::prevalidate_base_line(
                    in_copy, pv_calls, &in_copy.prevalidated_grid);
            if(pv_rc == rt::ErrorCode::ok) {
                in_copy.has_prevalidated_grid = true;
            }
            const rt::ErrorCode rc =
                (pv_rc == rt::ErrorCode::ok)
                    ? axis::CartesianTakeoverPlanner::plan(in_copy, plan, plan_calls)
                    : pv_rc;
            const auto t1 = std::chrono::steady_clock::now();
            sink += (rc == rt::ErrorCode::ok ? plan.tcp_tube : 0.0);
            if(r >= kWarmup) {
                const double us =
                    std::chrono::duration<double, std::micro>(t1 - t0).count();
                if(sc.is_scara) scara_us.push_back(us);
                else gantry_us.push_back(us);
            }
        }
    }
    (void)sink;

    std::sort(gantry_us.begin(), gantry_us.end());
    std::sort(scara_us.begin(), scara_us.end());
    const double g_med = gantry_us[gantry_us.size() / 2];
    const double g_p99 = gantry_us[(gantry_us.size() * 99) / 100];
    const double s_med = scara_us[scara_us.size() / 2];
    const double s_p99 = scara_us[(scara_us.size() * 99) / 100];

    std::printf("Submit Latency (%zu samples/topology, prevalidate + K=%zu plan):\n",
                gantry_us.size(), axis::CartesianTakeoverPlanner::DefaultTemplateCount);
    std::printf("  Gantry: median=%.2f us, P99=%.2f us\n", g_med, g_p99);
    std::printf("  SCARA : median=%.2f us, P99=%.2f us\n", s_med, s_p99);

    if(enforce_release_gate) {
        if(g_p99 > 250.0 || s_p99 > 250.0) {
            std::printf("FAIL Part 4: Release submit P99 WCET exceeded 250 us gate!\n");
            return false;
        }
        std::printf("PASS Part 4: Release submit P99 WCET strictly <= 250 us\n");
    } else {
        std::printf("INFO Part 4: Debug build timing recorded (WCET gate enforced in Release / --enforce-wcet)\n");
    }
    return true;
}

// ============================================================================
// Part 5: Independent Adversarial Counterexample Regressions (Codex Audit R1)
// ============================================================================
bool run_adversarial_regressions()
{
    // R1-F7: Correlated (q_s, q_ss) mutant MUST be rejected by independent FK-IFT oracle
    {
        class CorrelatedMutantDiff final : public kin::TranslationPathDifferential
        {
        public:
            std::size_t joint_count() const override { return 2; }
            rt::ErrorCode line_derivatives(geom::Vec3 p, geom::Vec3 d, const double *,
                                           std::size_t n, double *qs, double *qss) const override
            {
                if(n != 2 || !qs || !qss) return rt::ErrorCode::invalid_argument;
                qs[0] = d.x + 5.0e-10 * std::sin(1000.0 * p.x);
                qs[1] = d.y;
                qss[0] = 5.0e-7 * d.x * std::cos(1000.0 * p.x);
                qss[1] = 0.0;
                return rt::ErrorCode::ok;
            }
        };
        const double sc[2] = {1.0, 1.0};
        const double off[2] = {0.0, 0.0};
        const kin::CartesianGantry gantry(2, sc, off);
        const CorrelatedMutantDiff mutant;
        const kin::VerifyRange rng[2] = {{-1.0, 1.0}, {-1.0, 1.0}};
        kin::DifferentialVerifyReport rep{};
        if(kin::verify_translation_path_differential(
               gantry, mutant, rng, 550, 1.0e-9, 1.0e-7, rep, 0.0) == rt::ErrorCode::ok) {
            std::printf("FAIL R1-F7: correlated (q_s, q_ss) mutant bypassed FD oracle!\n");
            return false;
        }
    }

    // R1-F8: Alternating +0.0 / -0.0 companion MUST be rejected by bitwise determinism check
    {
        class SignedZeroFlipDiff final : public kin::TranslationPathDifferential
        {
        public:
            std::size_t joint_count() const override { return 2; }
            rt::ErrorCode line_derivatives(geom::Vec3, geom::Vec3 d, const double *,
                                           std::size_t n, double *qs, double *qss) const override
            {
                if(n != 2 || !qs || !qss) return rt::ErrorCode::invalid_argument;
                flip_ = !flip_;
                qs[0] = d.x;
                qs[1] = d.y;
                qss[0] = flip_ ? 0.0 : -0.0;
                qss[1] = 0.0;
                return rt::ErrorCode::ok;
            }
        private:
            mutable bool flip_ = false;
        };
        const double sc[2] = {1.0, 1.0};
        const double off[2] = {0.0, 0.0};
        const kin::CartesianGantry gantry(2, sc, off);
        const SignedZeroFlipDiff flipper;
        const kin::VerifyRange rng[2] = {{-1.0, 1.0}, {-1.0, 1.0}};
        kin::DifferentialVerifyReport rep{};
        if(kin::verify_translation_path_differential(
               gantry, flipper, rng, 20, 1.0e-9, 1.0e-7, rep, 0.0) !=
           rt::ErrorCode::precondition_failed) {
            std::printf("FAIL R1-F8: +0.0/-0.0 signed-zero flip not rejected as non-deterministic!\n");
            return false;
        }
    }

    // R1-F4: Exact Rolle root-isolation rejects both quintic sampling counterexamples
    {
        const otg::Segment1D seg_vel =
            otg::make_quintic_segment({0.0, 0.2, 0.0}, {80.0, 0.0, 0.0}, 160);
        const otg::Limits1D lim_vel{0.85187421875, 1.0, 1.0, 1.0};
        if(axis::CartesianTakeoverPlanner::quintic_within_limits_fast(seg_vel, lim_vel)) {
            std::printf("FAIL R1-F4a: quintic_within_limits_fast missed interior velocity overshoot!\n");
            return false;
        }

        const otg::Segment1D seg_pos =
            otg::make_quintic_segment({0.0, 0.69e-3, 14.857e-6}, {1.0, 0.0, 0.0}, 1000);
        otg::Profile1D prof_pos{};
        if(prof_pos.add_segment(seg_pos) != rt::ErrorCode::ok ||
           axis::CartesianTakeoverPlanner::base_profile_within_bounds(prof_pos, 1.0)) {
            std::printf("FAIL R1-F4b: base_profile_within_bounds missed interior position overshoot!\n");
            return false;
        }
    }

    // R1-F5: Strict D08 tertiary ordering (no premature H==0 && tube==0 break)
    {
        const double sc[2] = {1.0, 1.0};
        const double off[2] = {0.0, 0.0};
        const kin::CartesianGantry gantry(2, sc, off);
        const kin::CartesianGantryDifferential gdiff(2, sc, off);
        axis::CartesianTakeoverInput in{};
        in.kinematics = &gantry;
        in.differential = &gdiff;
        in.min_singularity_margin = 0.0;
        in.joint_count = 2;
        in.start_point = {0.0, 0.0, 0.0};
        in.unit_direction = {1.0, 0.0, 0.0};
        in.path_length = 10.0;
        in.start_joints = {0.0, 0.0, 0.0};
        in.captured_velocity = {0.1, 0.0, 0.0};
        in.captured_acceleration = {0.0, 0.0, 0.0};
        in.has_continuous_seed = true;
        in.continuous_velocity = {0.1, 0.0, 0.0};
        in.continuous_acceleration = {0.0, 0.0, 0.0};
        in.base_command_limits = {1.0, 1.0, 1.0, 1.0};
        in.member_limits[0] = make_ml(1.0, 1.0, 1.0, 1.0, -100.0, 100.0);
        in.member_limits[1] = make_ml(1.0, 1.0, 1.0, 1.0, -100.0, 100.0);
        in.max_tcp_tube = 0.05;
        axis::CartesianTakeoverCallCounts pv{};
        if(axis::CartesianTakeoverPlanner::prevalidate_base_line(
               in, pv, &in.prevalidated_grid) != rt::ErrorCode::ok) {
            std::printf("FAIL R1-F5: prevalidate failed\n");
            return false;
        }
        in.has_prevalidated_grid = true;
        axis::CartesianTakeoverPlan plan{};
        axis::CartesianTakeoverCallCounts calls{};
        if(axis::CartesianTakeoverPlanner::plan(in, plan, calls) != rt::ErrorCode::ok ||
           plan.residual_duration != 0 || plan.tcp_tube != 0.0 ||
           plan.max_limit_ratio > 0.96) {
            std::printf("FAIL R1-F5: did not select optimal D08 tertiary limit_ratio (tpl=%d ratio=%.6f)\n",
                        plan.selected_template_index, plan.max_limit_ratio);
            return false;
        }
    }

    // R1-F1: Long nonlinear SCARA path (base_dur >> 130 approaching x=1.999)
    // MUST stay strictly within member MotionLimits across EVERY tick 1..base_dur+2!
    {
        const kin::Scara scara(1.0, 1.0, false);
        const kin::ScaraDifferential sdiff(1.0, 1.0, false);
        const double q0[2] = {-0.5, 1.0};
        geom::Vec3 x0{};
        if(scara.forward(q0, 2, x0) != rt::ErrorCode::ok) return false;
        const double L = 1.999 - x0.x;
        // Compute exact 2-tick IK backward-diff capture along +X
        double qm1[2] = {}, qm2[2] = {};
        if(scara.inverse({x0.x - 1.0e-4, 0.0, 0.0}, q0, 2, qm1) != rt::ErrorCode::ok ||
           scara.inverse({x0.x - 2.0e-4, 0.0, 0.0}, qm1, 2, qm2) != rt::ErrorCode::ok) {
            return false;
        }
        axis::CartesianTakeoverInput in{};
        in.kinematics = &scara;
        in.differential = &sdiff;
        in.min_singularity_margin = 0.001;
        in.joint_count = 2;
        in.start_point = x0;
        in.unit_direction = {1.0, 0.0, 0.0};
        in.path_length = L;
        in.has_path_delta = true;
        in.path_delta = {L, 0.0, 0.0};
        in.start_joints = {q0[0], q0[1], 0.0};
        for(std::size_t i = 0; i < 2; ++i) {
            const double v0 = q0[i] - qm1[i];
            const double vm1 = qm1[i] - qm2[i];
            in.captured_velocity[i] = v0;
            in.captured_acceleration[i] = v0 - vm1;
            in.member_limits[i] = make_ml(0.001, 1.0e-5, 1.0e-5, 2.0e-6, -3.14, 3.14);
        }
        in.has_continuous_seed = false;
        in.base_command_limits = {0.0005, 1.0e-5, 1.0e-5, 2.0e-6};
        in.max_tcp_tube = 0.05;

        axis::CartesianTakeoverCallCounts pv{};
        if(axis::CartesianTakeoverPlanner::prevalidate_base_line(
               in, pv, &in.prevalidated_grid) != rt::ErrorCode::ok) {
            std::printf("FAIL R1-F1: prevalidate failed\n");
            return false;
        }
        in.has_prevalidated_grid = true;
        axis::CartesianTakeoverPlan plan{};
        axis::CartesianTakeoverCallCounts calls{};
        otg::Limits1D safe_rest_limits = in.base_command_limits;
        const rt::ErrorCode rc =
            axis::CartesianTakeoverPlanner::plan(in, plan, calls, &safe_rest_limits);
        if(pv.inverse + calls.inverse > 1593 || 1 + calls.forward > 1561 ||
           calls.differential > 1) {
            std::printf("FAIL R1-F1: call budget exceeded (diff=%zu inv=%zu fwd=%zu)\n",
                        calls.differential, pv.inverse + calls.inverse, 1 + calls.forward);
            return false;
        }
        if(rc == rt::ErrorCode::ok) {
            const int viol = verify_full_trajectory(in, plan, true);
            if(viol != 0) {
                std::printf("FAIL R1-F1: long SCARA path accepted with full-trajectory violation %d (base_dur=%lld)!\n",
                            viol, static_cast<long long>(plan.base_duration));
                return false;
            }
            std::printf("  R1-F1 long SCARA accepted safely: base_dur=%lld H=%lld inv=%zu viol=0\n",
                        static_cast<long long>(plan.base_duration),
                        static_cast<long long>(plan.residual_duration),
                        pv.inverse + calls.inverse);
        } else {
            // Also verify safe_rest_limits rest-start fallback across ALL ticks 1..base_dur+2!
            const auto rest_res =
                axis::CartesianTakeoverPlanner::plan_rest_base_profile(L, safe_rest_limits);
            if(!rest_res ||
               !axis::CartesianTakeoverPlanner::base_profile_within_bounds(rest_res.value(), L)) {
                std::printf("FAIL R1-F1: safe_rest_limits produced unplannable or out-of-bounds rest-start\n");
                return false;
            }
            axis::CartesianTakeoverPlan rest_plan{};
            rest_plan.base_profile = rest_res.value();
            rest_plan.base_duration = rest_res.value().duration_cycles();
            rest_plan.residual_duration = 0;
            axis::CartesianTakeoverInput rest_in = in;
            rest_in.captured_velocity = {0.0, 0.0, 0.0};
            rest_in.captured_acceleration = {0.0, 0.0, 0.0};
            const int viol = verify_full_trajectory(rest_in, rest_plan, true);
            if(viol != 0) {
                std::printf("FAIL R1-F1: safe_rest_limits fallback violated member limits (%d)! rc=%d safe=(%.3e,%.3e,%.3e,%.3e) dur=%lld\n",
                            viol, static_cast<int>(rc),
                            safe_rest_limits.max_velocity, safe_rest_limits.max_acceleration,
                            safe_rest_limits.max_deceleration, safe_rest_limits.max_jerk,
                            static_cast<long long>(rest_plan.base_duration));
                return false;
            }
            std::printf("  R1-F1a long SCARA rejected connector safely; safe rest-start base_dur=%lld viol=0\n",
                        static_cast<long long>(rest_plan.base_duration));
        }
    }

    // R1-F1b: Long nonlinear SCARA path (base_dur > 400) where connector MUST
    // succeed and pass full-trajectory verification across ALL ticks 1..base_dur+2!
    {
        const kin::Scara scara(1.0, 1.0, false);
        const kin::ScaraDifferential sdiff(1.0, 1.0, false);
        const double q_init[3] = {0.2, 1.4, 0.0};
        geom::Vec3 x_src0{};
        if(scara.forward(q_init, 2, x_src0) != rt::ErrorCode::ok) return false;
        const geom::Vec3 x_src1{x_src0.x + 0.04, x_src0.y + 0.03, 0.0};
        geom::Vec3 x_now{};
        std::array<double, 3> q_now{};
        std::array<double, 3> v_cap{};
        std::array<double, 3> a_cap{};
        if(!simulate_cartesian_source(
               scara, 2, x_src0, x_src1, q_init, {0.001, 2.0e-4, 2.0e-4, 1.0e-4},
               20, x_now, q_now, v_cap, a_cap)) {
            std::printf("FAIL R1-F1b: source setup failed\n");
            return false;
        }
        const geom::Vec3 x_tgt{1.82, 0.0, 0.0};
        const geom::Vec3 dvec{x_tgt.x - x_now.x, x_tgt.y - x_now.y, 0.0};
        const double L = std::sqrt(dvec.x * dvec.x + dvec.y * dvec.y);
        axis::CartesianTakeoverInput in{};
        in.kinematics = &scara;
        in.differential = &sdiff;
        in.min_singularity_margin = 0.05;
        in.joint_count = 2;
        in.start_point = x_now;
        in.unit_direction = {dvec.x / L, dvec.y / L, 0.0};
        in.path_length = L;
        in.has_path_delta = true;
        in.path_delta = dvec;
        in.start_joints = q_now;
        in.captured_velocity = v_cap;
        in.captured_acceleration = a_cap;
        in.has_continuous_seed = false;
        in.base_command_limits = {0.002, 2.0e-4, 2.0e-4, 1.0e-4};
        for(std::size_t i = 0; i < 2; ++i) {
            in.member_limits[i] = make_ml(0.004, 5.0e-4, 5.0e-4, 3.0e-4, -3.14, 3.14);
        }
        in.max_tcp_tube = 0.05;
        axis::CartesianTakeoverCallCounts pv{};
        if(axis::CartesianTakeoverPlanner::prevalidate_base_line(
               in, pv, &in.prevalidated_grid) != rt::ErrorCode::ok) {
            std::printf("FAIL R1-F1b: prevalidate failed\n");
            return false;
        }
        in.has_prevalidated_grid = true;
        axis::CartesianTakeoverPlan plan{};
        axis::CartesianTakeoverCallCounts calls{};
        if(axis::CartesianTakeoverPlanner::plan(in, plan, calls) != rt::ErrorCode::ok ||
           plan.base_duration <= 400 ||
           pv.inverse + calls.inverse > 1593 ||
           1 + calls.forward > 1561 ||
           calls.differential > 1) {
            std::printf("FAIL R1-F1b: expected accepted long SCARA (base_dur=%lld inv=%zu)\n",
                        static_cast<long long>(plan.base_duration), pv.inverse + calls.inverse);
            return false;
        }
        const int viol = verify_full_trajectory(in, plan, true);
        if(viol != 0) {
            std::printf("FAIL R1-F1b: accepted long SCARA violated full trajectory (%d)!\n", viol);
            return false;
        }
        std::printf("  R1-F1b long SCARA accepted safely: base_dur=%lld H=%lld inv=%zu viol=0\n",
                    static_cast<long long>(plan.base_duration),
                    static_cast<long long>(plan.residual_duration),
                    pv.inverse + calls.inverse);
    }

    // R2-F1a: Uncertified custom C3 bump plugin (does NOT override line_derivative_bounds)
    // MUST be rejected fail-closed on long trajectories (> MaxReplayCycles) with
    // safe_base_limits_proven == false (both linear-outside-bump and +1e-6*x^2 variants).
    for(double quad : {0.0, 1.0e-6}) {
        class SmoothBumpKin final : public kin::Kinematics
        {
        public:
            explicit SmoothBumpKin(double q) : quad_(q) {}
            static double bump(double x)
            {
                const double u = (x - 6.1) / 0.08;
                if(std::fabs(u) >= 1.0) return 0.0;
                const double t = 1.0 - u * u;
                return 0.1 * t * t * t * t;
            }
            std::size_t joint_count() const override { return 2; }
            std::size_t cartesian_count() const override { return 2; }
            rt::ErrorCode forward(const double *q, std::size_t n, geom::Vec3 &p) const override
            {
                if(n != 2 || !q) return rt::ErrorCode::invalid_argument;
                p = {q[0], q[1] - bump(q[0]) - quad_ * q[0] * q[0], 0.0};
                return rt::ErrorCode::ok;
            }
            rt::ErrorCode inverse(geom::Vec3 p, const double *, std::size_t n,
                                  double *q) const override
            {
                if(n != 2 || !q) return rt::ErrorCode::invalid_argument;
                q[0] = p.x;
                q[1] = p.y + bump(p.x) + quad_ * p.x * p.x;
                return rt::ErrorCode::ok;
            }
            double singularity_margin(const double *, std::size_t) const override { return 1.0; }
        private:
            double quad_ = 0.0;
        };

        class SmoothBumpDiff final : public kin::TranslationPathDifferential
        {
        public:
            explicit SmoothBumpDiff(double q) : quad_(q) {}
            std::size_t joint_count() const override { return 2; }
            rt::ErrorCode line_derivatives(geom::Vec3 p, geom::Vec3 d, const double *,
                                           std::size_t n, double *qs, double *qss) const override
            {
                if(n != 2 || !qs || !qss) return rt::ErrorCode::invalid_argument;
                const double u = (p.x - 6.1) / 0.08;
                double bp = 0.0;
                double bpp = 0.0;
                if(std::fabs(u) < 1.0) {
                    const double t = 1.0 - u * u;
                    bp = 0.1 * 4.0 * t * t * t * (-2.0 * u) / 0.08;
                    bpp = 0.1 * (12.0 * t * t * (4.0 * u * u) - 8.0 * t * t * t) / (0.08 * 0.08);
                }
                const double fp = bp + 2.0 * quad_ * p.x;
                const double fpp = bpp + 2.0 * quad_;
                qs[0] = d.x;
                qs[1] = d.y + fp * d.x;
                qss[0] = 0.0;
                qss[1] = fpp * d.x * d.x;
                return rt::ErrorCode::ok;
            }
            // Deliberately inherits default line_derivative_bounds() -> unsupported
        private:
            double quad_ = 0.0;
        };

        const SmoothBumpKin bkin(quad);
        const SmoothBumpDiff bdiff(quad);
        axis::CartesianTakeoverInput in{};
        in.kinematics = &bkin;
        in.differential = &bdiff;
        in.min_singularity_margin = 0.0;
        in.joint_count = 2;
        in.start_point = {0.0, 0.0, 0.0};
        in.unit_direction = {1.0, 0.0, 0.0};
        in.path_length = 10.0;
        in.start_joints = {0.0, 0.0, 0.0};
        in.captured_velocity = {0.01, 0.0, 0.0};
        in.captured_acceleration = {0.0, 0.0, 0.0};
        in.base_command_limits = {0.02, 0.005, 0.005, 0.002};
        in.member_limits[0] = make_ml(0.05, 0.01, 0.01, 0.01, -20.0, 20.0);
        in.member_limits[1] = make_ml(0.05, 0.01, 0.01, 0.01, -0.05, 0.05);
        in.max_tcp_tube = 0.05;

        axis::CartesianTakeoverCallCounts pv{};
        if(axis::CartesianTakeoverPlanner::prevalidate_base_line(
               in, pv, &in.prevalidated_grid) != rt::ErrorCode::ok) {
            std::printf("FAIL R2-F1a (quad=%.1e): prevalidate should pass grid check\n", quad);
            return false;
        }
        in.has_prevalidated_grid = true;
        axis::CartesianTakeoverPlan plan{};
        axis::CartesianTakeoverCallCounts calls{};
        otg::Limits1D safe_lim = in.base_command_limits;
        bool safe_proven = true;
        const rt::ErrorCode rc = axis::CartesianTakeoverPlanner::plan(
            in, plan, calls, &safe_lim, &safe_proven);
        if(rc == rt::ErrorCode::ok || safe_proven) {
            std::printf("FAIL R2-F1a (quad=%.1e): uncertified C3 bump bypassed fail-closed gate (rc=%d proven=%d)!\n",
                        quad, static_cast<int>(rc), safe_proven ? 1 : 0);
            return false;
        }
    }

    // R2-F1b: Exact closed-form ScaraDifferential::line_derivative_bounds() must dominate
    // dense ground truth at extreme outer (x -> 1.99999999) and inner (r -> 0.50000001) singularities.
    {
        // Outer singularity: L1=1, L2=1, x0 ~ 1.755 -> 1.99999999
        const kin::Scara sk(1.0, 1.0, false);
        const kin::ScaraDifferential sd(1.0, 1.0, false);
        const double q0[2] = {-0.5, 1.0};
        geom::Vec3 x0{};
        if(sk.forward(q0, 2, x0) != rt::ErrorCode::ok) return false;
        const double L = 1.99999999 - x0.x;
        kin::LineDerivativeBounds b{};
        if(sd.line_derivative_bounds(x0, {1.0, 0.0, 0.0}, L, q0, 2, b) != rt::ErrorCode::ok) {
            std::printf("FAIL R2-F1b outer: line_derivative_bounds failed\n");
            return false;
        }
        // True values at x=1.99999999 (L1=L2=1):
        //   c = (x^2 - 2)/2 = 1 - 2e-8 -> sin(theta2) = sqrt(4e-8) = 2.0e-4,
        //   |q2_s| = x / (L1*L2*sin) = 10000.0, |q2_ss| = 5.0e11.
        if(b.qs_abs[1] < 9999.0 || b.qss_abs[1] < 4.9e11 ||
           b.min_singularity_margin > 2.01e-4 || b.min_singularity_margin < 1.99e-4) {
            std::printf("FAIL R2-F1b outer: underestimated singularity peak (qs1=%.2f qss1=%.3e smin=%.3e)\n",
                        b.qs_abs[1], b.qss_abs[1], b.min_singularity_margin);
            return false;
        }

        // Inner singularity chord: L1=1.0, L2=0.5, tangent to r_min = 0.50000001 at y=0.50000001
        const kin::Scara ski(1.0, 0.5, false);
        const kin::ScaraDifferential sdi(1.0, 0.5, false);
        const geom::Vec3 xi_start{-0.3, 0.50000001, 0.0};
        const double q_seed[2] = {0.5, 2.0};
        double qi0[2] = {};
        if(ski.inverse(xi_start, q_seed, 2, qi0) != rt::ErrorCode::ok) return false;
        kin::LineDerivativeBounds bi{};
        if(sdi.line_derivative_bounds(xi_start, {1.0, 0.0, 0.0}, 0.6, qi0, 2, bi) != rt::ErrorCode::ok) {
            std::printf("FAIL R2-F1b inner: line_derivative_bounds failed\n");
            return false;
        }
        // Verify bounds strictly dominate sampled analytic derivatives including exact closest approach s=0.3
        double q_prev[2] = {qi0[0], qi0[1]};
        for(int k = 0; k <= 60; ++k) {
            const double s = 0.6 * static_cast<double>(k) / 60.0;
            const geom::Vec3 xp{xi_start.x + s, xi_start.y, 0.0};
            double qk[2] = {}, qs[2] = {}, qss[2] = {};
            if(ski.inverse(xp, q_prev, 2, qk) != rt::ErrorCode::ok ||
               sdi.line_derivatives(xp, {1.0, 0.0, 0.0}, qk, 2, qs, qss) != rt::ErrorCode::ok) {
                std::printf("FAIL R2-F1b inner: sample %d failed\n", k);
                return false;
            }
            const double sm = ski.singularity_margin(qk, 2);
            if(bi.min_singularity_margin > sm + 1e-12 ||
               bi.qs_abs[0] + 1e-9 < std::fabs(qs[0]) ||
               bi.qs_abs[1] + 1e-9 < std::fabs(qs[1]) ||
               bi.qss_abs[0] + 1e-6 < std::fabs(qss[0]) ||
               bi.qss_abs[1] + 1e-6 < std::fabs(qss[1]) ||
               qk[0] < bi.q_min[0] - 1e-12 || qk[0] > bi.q_max[0] + 1e-12 ||
               qk[1] < bi.q_min[1] - 1e-12 || qk[1] > bi.q_max[1] + 1e-12) {
                std::printf("FAIL R2-F1b inner: bound violated at sample %d (s=%.3f)\n", k, s);
                return false;
            }
            q_prev[0] = qk[0];
            q_prev[1] = qk[1];
        }
    }

    // R2-F2: plan_rest_base_profile() must NEVER return an out-of-bounds or limit-violating profile
    // (exact Codex counterexample L=400, {0.01, 0.003, 2e-7, 0.001}).
    {
        const otg::Limits1D asym{0.01, 0.003, 2.0e-7, 0.001};
        const auto res = axis::CartesianTakeoverPlanner::plan_rest_base_profile(400.0, asym);
        if(res) {
            const otg::Profile1D &p = res.value();
            if(!axis::CartesianTakeoverPlanner::base_profile_within_bounds(p, 400.0) ||
               !axis::CartesianTakeoverPlanner::profile_within_limits_exact(p, asym)) {
                std::printf("FAIL R2-F2: plan_rest_base_profile returned out-of-bounds/limit-violating profile!\n");
                return false;
            }
            const otg::State1D end_st =
                otg::sample(p, rt::CycleTick::from_cycles(p.duration_cycles()));
            if(std::fabs(end_st.position - 400.0) > 1e-9 ||
               std::fabs(end_st.velocity) > 1e-9 ||
               std::fabs(end_st.acceleration) > 1e-9) {
                std::printf("FAIL R2-F2: terminal state mismatch (p=%.6f v=%.3e a=%.3e)\n",
                            end_st.position, end_st.velocity, end_st.acceleration);
                return false;
            }
        }
    }

    // R2-F6: Small-scale CartesianGantry (scale={0.001, -0.001}, zero & large offset) must pass
    // FK-only 6th-order oracle, while a tiny mutant on the same small scale must still be rejected.
    {
        const double sc[2] = {0.001, -0.001};
        const double off0[2] = {0.0, 0.0};
        const double off_big[2] = {1000.0, -1000.0};
        const kin::VerifyRange rng[2] = {{-1.0, 1.0}, {-1.0, 1.0}};
        for(const double *off : {off0, off_big}) {
            const kin::CartesianGantry k(2, sc, off);
            const kin::CartesianGantryDifferential d(2, sc, off);
            kin::DifferentialVerifyReport rep{};
            const rt::ErrorCode rc = kin::verify_translation_path_differential(
                k, d, rng, 550, 1.0e-9, 1.0e-7, rep, 0.0);
            if(rc != rt::ErrorCode::ok || rep.verified_samples != 550 ||
               rep.worst_qs_error > 1.0e-9 || rep.worst_qss_error > 1.0e-7) {
                std::printf("FAIL R2-F6 (off0=%.1f): valid small-scale Gantry rejected (rc=%d n=%d qs=%.3e qss=%.3e)\n",
                            off[0], static_cast<int>(rc), rep.verified_samples,
                            rep.worst_qs_error, rep.worst_qss_error);
                return false;
            }
        }
        // Mutant on same small scale MUST still be rejected!
        class SmallScaleMutantDiff final : public kin::TranslationPathDifferential
        {
        public:
            std::size_t joint_count() const override { return 2; }
            rt::ErrorCode line_derivatives(geom::Vec3, geom::Vec3 d, const double *,
                                           std::size_t n, double *qs, double *qss) const override
            {
                if(n != 2 || !qs || !qss) return rt::ErrorCode::invalid_argument;
                qs[0] = d.x / 0.001;
                qs[1] = d.y / (-0.001);
                qss[0] = 2.0e-7; // exceeds 1e-7 tolerance
                qss[1] = 0.0;
                return rt::ErrorCode::ok;
            }
        };
        const kin::CartesianGantry k0(2, sc, off0);
        const SmallScaleMutantDiff m0;
        kin::DifferentialVerifyReport mrep{};
        if(kin::verify_translation_path_differential(
               k0, m0, rng, 50, 1.0e-9, 1.0e-7, mrep, 0.0) == rt::ErrorCode::ok) {
            std::printf("FAIL R2-F6: small-scale q_ss mutant bypassed FK oracle!\n");
            return false;
        }
    }

    // R3-F1: Near-pure-Z long SCARA segment (dir={1e-16, 0, 1}, L=5e15) must NOT
    // hit pure-Z fast path and must report accurate planar range, margin, and bounds!
    {
        const kin::ScaraDifferential sd3(1.0, 1.0, true);
        const double q0[3] = {0.0, 0.5 * kPi, 0.0};
        const geom::Vec3 p0{1.0, 1.0, 0.0};
        const geom::Vec3 dir{1.0e-16, 0.0, 1.0};
        kin::LineDerivativeBounds b{};
        if(sd3.line_derivative_bounds(p0, dir, 5.0e15, q0, 3, b) != rt::ErrorCode::ok) {
            std::printf("FAIL R3-F1: near-pure-Z SCARA line_derivative_bounds failed\n");
            return false;
        }
        // True endpoint (1.5, 1.0, 5e15): q1=0.14017, q2=0.89566, |sin(q2)|=0.780625, |q2_s|>=1.92e-16
        if(b.min_singularity_margin > 0.7807 || b.min_singularity_margin < 0.7805 ||
           b.qs_abs[1] < 1.92e-16 || b.q_max[0] < 0.1401 || b.q_min[1] > 0.8957) {
            std::printf("FAIL R3-F1: bogus near-pure-Z certificate (smin=%.6f qs1=%.3e q0max=%.5f q1min=%.5f)\n",
                        b.min_singularity_margin, b.qs_abs[1], b.q_max[0], b.q_min[1]);
            return false;
        }
    }

    // R3-F2: Huge-scale Gantry (scale={1e12, 1}, Q1=1e-12) must NOT drop Q1 <= 1e-12
    // constraints when certifying safe_base_limits!
    {
        const double sc[2] = {1.0e12, 1.0};
        const double off[2] = {0.0, 0.0};
        const kin::CartesianGantry gk(2, sc, off);
        const kin::CartesianGantryDifferential gd(2, sc, off);
        axis::CartesianTakeoverInput in{};
        in.kinematics = &gk;
        in.differential = &gd;
        in.min_singularity_margin = 0.0;
        in.joint_count = 2;
        in.start_point = {0.0, 0.0, 0.0};
        in.unit_direction = {1.0, 0.0, 0.0};
        in.path_length = 1.0e9;
        in.start_joints = {0.0, 0.0, 0.0};
        in.captured_velocity = {0.0, 0.0, 0.0};
        in.captured_acceleration = {0.0, 0.0, 0.0};
        in.base_command_limits = {1.0e6, 1.0e4, 1.0e4, 1.0e3};
        in.member_limits[0] = make_ml(1.0e-7, 1.0e-8, 1.0e-8, 1.0e-9, -1.0, 1.0);
        in.member_limits[1] = make_ml(1.0, 1.0, 1.0, 1.0, -10.0, 10.0);
        in.max_tcp_tube = 0.05;
        axis::CartesianTakeoverCallCounts pv{}, calls{};
        if(axis::CartesianTakeoverPlanner::prevalidate_base_line(
               in, pv, &in.prevalidated_grid) != rt::ErrorCode::ok) {
            std::printf("FAIL R3-F2: prevalidate failed\n");
            return false;
        }
        in.has_prevalidated_grid = true;
        axis::CartesianTakeoverPlan plan{};
        otg::Limits1D safe{};
        bool proven = false;
        (void)axis::CartesianTakeoverPlanner::plan(in, plan, calls, &safe, &proven);
        if(!proven || safe.max_velocity > 1.0e5 ||
           safe.max_acceleration > 1.0e4 || safe.max_jerk > 1.0e3) {
            std::printf("FAIL R3-F2: Q1=1e-12 constraint skipped! proven=%d safe=(%.3e,%.3e,%.3e,%.3e)\n",
                        proven ? 1 : 0, safe.max_velocity, safe.max_acceleration,
                        safe.max_deceleration, safe.max_jerk);
            return false;
        }
        const auto rest = axis::CartesianTakeoverPlanner::plan_rest_base_profile(1.0e9, safe);
        if(!rest) {
            std::printf("FAIL R3-F2: safe rest-start failed\n");
            return false;
        }
        const otg::Profile1D &rp = rest.value();
        const std::int64_t dur = rp.duration_cycles();
        const double mid_v =
            (otg::sample(rp, rt::CycleTick::from_cycles(dur / 2)).position -
             otg::sample(rp, rt::CycleTick::from_cycles(dur / 2 - 1)).position) / 1.0e12;
        if(std::fabs(mid_v) > 1.0e-7) {
            std::printf("FAIL R3-F2: member velocity violated on huge-scale Gantry (%.6e > 1e-7)\n", mid_v);
            return false;
        }
    }

    // R3-F3: Scale-invariant relative tolerance prevents unit-unaware +1e-9 blowup on
    // micro-scale (1e-6) Gantry (exact Codex L=1e-8, {1e-9,1e-9,1e-9,1e-9} counterexample).
    {
        const otg::Limits1D tiny{1.0e-9, 1.0e-9, 1.0e-9, 1.0e-9};
        const auto res = axis::CartesianTakeoverPlanner::plan_rest_base_profile(1.0e-8, tiny);
        if(!res) {
            std::printf("FAIL R3-F3: micro-scale rest profile failed\n");
            return false;
        }
        const otg::Profile1D &p = res.value();
        const std::int64_t dur = p.duration_cycles();
        double q_prev = 0.0, v_prev = 0.0, a_prev = 0.0;
        for(std::int64_t k = 1; k <= dur + 2; ++k) {
            const double s_k = (k <= dur)
                ? otg::sample(p, rt::CycleTick::from_cycles(k)).position
                : 1.0e-8;
            const double q_k = s_k / 1.0e-6; // member axis on scale=1e-6 Gantry (limit=0.001)
            const double vk = q_k - q_prev;
            const double ak = vk - v_prev;
            const double jk = ak - a_prev;
            if(std::fabs(vk) > 0.001 + 1.0e-9 ||
               std::fabs(ak) > 0.001 + 1.0e-9 ||
               std::fabs(jk) > 0.001 + 1.0e-9) {
                std::printf("FAIL R3-F3: micro-scale member limit violated at k=%lld (v=%.6f a=%.6f j=%.6f)\n",
                            static_cast<long long>(k), vk, ak, jk);
                return false;
            }
            q_prev = q_k;
            v_prev = vk;
            a_prev = ak;
        }
    }

    // R3-F6 & R4-F1: Finite positive extreme-slow limits (including A or D = 1e-300
    // through both plan_rest_base_profile and baseline otg::plan) must fail closed cleanly!
    {
        const otg::Limits1D cases[4] = {
            {1.0e-300, 1.0, 1.0, 1.0},
            {1.0, 1.0e-300, 1.0, 1.0},
            {1.0, 1.0, 1.0e-300, 1.0},
            {1.0, 1.0, 1.0, 1.0e-300},
        };
        for(int c = 0; c < 4; ++c) {
            const auto r = axis::CartesianTakeoverPlanner::plan_rest_base_profile(1.0, cases[c]);
            if(r || r.error() != rt::ErrorCode::infeasible) {
                std::printf("FAIL R3-F6/R4-F1 rest case %d: expected clean infeasible\n", c);
                return false;
            }
            const auto rb = otg::plan({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, cases[c]);
            if(rb || rb.error() != rt::ErrorCode::infeasible) {
                std::printf("FAIL R4-F1 otg::plan case %d: expected clean infeasible\n", c);
                return false;
            }
        }
    }

    // R4-F2: plan_stop() must NOT treat tiny nonzero speed (<1e-12) as stationary
    // or accept micro-scale instantaneous-hold violations via absolute +1e-9 tolerance!
    {
        const double sc[2] = {1.0, 1.0};
        const double off[2] = {0.0, 0.0};
        const kin::CartesianGantry gk(2, sc, off);
        axis::CartesianTakeoverStopInput sin{};
        sin.kinematics = &gk;
        sin.min_singularity_margin = 0.0;
        sin.joint_count = 2;
        sin.start_point = {0.0, 0.0, 0.0};
        sin.unit_direction = {1.0, 0.0, 0.0};
        sin.path_length = std::ldexp(1.0, -7);
        sin.has_path_delta = true;
        sin.path_delta = {sin.path_length, 0.0, 0.0};
        const double p0 = std::ldexp(1.0, -8);
        const double v0 = std::ldexp(1.0, -44);
        sin.live_base_state = {p0, v0, 0.0};
        sin.live_base_joints = {p0, 0.0, 0.0};
        sin.live_output_joints = {p0, 0.0, 0.0};
        sin.captured_velocity = {v0, 0.0, 0.0};
        sin.captured_acceleration = {0.0, 0.0, 0.0};
        const double V = std::ldexp(1.0, -43);
        const double A = std::ldexp(1.0, -47);
        const double J = std::ldexp(1.0, -50);
        sin.base_stop_limits = {V, A, A, J};
        sin.member_limits[0] = make_ml(V, A, A, J, -1.0, 1.0);
        sin.member_limits[1] = make_ml(1.0, 1.0, 1.0, 1.0, -1.0, 1.0);
        sin.max_tcp_tube = 0.05;
        axis::CartesianTakeoverStopPlan splan{};
        const rt::ErrorCode rc = axis::CartesianTakeoverPlanner::plan_stop(sin, splan);
        if(rc == rt::ErrorCode::ok) {
            // If feasible, EVERY tick 1..dur+2 MUST strictly obey (V, A, D, J)!
            double q_prev = p0, vp = v0, ap = 0.0;
            for(std::int64_t k = 1; k <= splan.duration + 2; ++k) {
                const double sk = (k <= splan.base_profile.duration_cycles())
                    ? otg::sample(splan.base_profile, rt::CycleTick::from_cycles(k)).position
                    : otg::sample(splan.base_profile,
                                  rt::CycleTick::from_cycles(splan.base_profile.duration_cycles())).position;
                const double vk = sk - q_prev;
                const double ak = vk - vp;
                const double jk = ak - ap;
                if(std::fabs(vk) > V * (1.0 + 1.0e-6) ||
                   std::fabs(ak) > A * (1.0 + 1.0e-6) ||
                   std::fabs(jk) > J * (1.0 + 1.0e-6)) {
                    std::printf("FAIL R4-F2: plan_stop violated micro-scale member limits at k=%lld!\n",
                                static_cast<long long>(k));
                    return false;
                }
                q_prev = sk; vp = vk; ap = ak;
            }
        }
    }

    // R4-F3: Strictly scale-invariant Rolle root isolation (exact Codex 1e-22 / 1e-24 counterexample)
    {
        const otg::Limits1D tiny_lim{1.0e-24, 1.0e-24, 1.0e-24, 1.0e-23};
        // T=101 quintic has true peak velocity 1.8564e-24 > 1e-24 and MUST be rejected!
        const otg::Segment1D bad_q =
            otg::make_quintic_segment({0.0, 0.0, 0.0}, {1.0e-22, 0.0, 0.0}, 101);
        if(axis::CartesianTakeoverPlanner::quintic_within_limits_fast(bad_q, tiny_lim)) {
            std::printf("FAIL R4-F3: root isolator missed interior velocity peak at 1e-24 scale!\n");
            return false;
        }
        const auto res = axis::CartesianTakeoverPlanner::plan_bounded_1d_profile(
            {0.0, 0.0, 0.0}, 1.0e-22, 1.0e-8, tiny_lim);
        if(!res) {
            std::printf("FAIL R4-F3: plan_bounded_1d_profile failed on valid 1e-22 move\n");
            return false;
        }
        // Verify true sampled peak velocity across dense interior grid (1000 points)
        const otg::Profile1D &p = res.value();
        const std::int64_t dur = p.duration_cycles();
        for(std::int64_t k = 0; k <= dur; ++k) {
            const otg::State1D st = otg::sample(p, rt::CycleTick::from_cycles(k));
            if(std::fabs(st.velocity) > tiny_lim.max_velocity * (1.0 + 1.0e-8)) {
                std::printf("FAIL R4-F3: returned profile exceeded 1e-24 velocity limit (%.6e)!\n",
                            st.velocity);
                return false;
            }
        }
    }

    // R4-F4: SCARA higher-order derivative bound underflow to 0.0 MUST fail closed!
    {
        const kin::ScaraDifferential sd3(1.0, 1.0, true);
        const double q0[3] = {0.0, 0.5 * kPi, 0.0};
        const geom::Vec3 p0{1.0, 1.0, 0.0};
        const geom::Vec3 dir{1.0e-200, 0.0, 1.0};
        kin::LineDerivativeBounds b{};
        if(sd3.line_derivative_bounds(p0, dir, 5.0e199, q0, 3, b) != rt::ErrorCode::infeasible) {
            std::printf("FAIL R4-F4: underflowing SCARA Q2/Q3 bounds were not rejected as infeasible!\n");
            return false;
        }
    }

    // R5-F1 / R6-F1: MaxPlanCycles exact boundary checks in within_limits() and solve_fixed_time()!
    {
        const otg::Limits1D unit_lim{1.0, 1.0, 1.0, 1.0};
        otg::Segment1D seg{};
        seg.duration_cycles = otg::MaxPlanCycles;
        if(!otg::within_limits(seg, unit_lim)) {
            std::printf("FAIL R6-F1: within_limits() rejected valid MaxPlanCycles boundary!\n");
            return false;
        }
        seg.duration_cycles = otg::MaxPlanCycles + 1;
        if(otg::within_limits(seg, unit_lim)) {
            std::printf("FAIL R6-F1: within_limits() accepted MaxPlanCycles + 1!\n");
            return false;
        }
        seg.duration_cycles = 0;
        if(otg::within_limits(seg, unit_lim)) {
            std::printf("FAIL R6-F1: within_limits() accepted duration_cycles == 0!\n");
            return false;
        }
        seg.duration_cycles = -1;
        if(otg::within_limits(seg, unit_lim)) {
            std::printf("FAIL R6-F1: within_limits() accepted duration_cycles == -1!\n");
            return false;
        }
        const auto r_plus1 = otg::solve_fixed_time(
            {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, unit_lim, otg::MaxPlanCycles + 1);
        if(r_plus1 || r_plus1.error() != rt::ErrorCode::infeasible) {
            std::printf("FAIL R6-F1: solve_fixed_time(MaxPlanCycles + 1) did not return infeasible!\n");
            return false;
        }
        const auto r_max = otg::solve_fixed_time(
            {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, unit_lim,
            std::numeric_limits<std::int64_t>::max());
        if(r_max || r_max.error() != rt::ErrorCode::infeasible) {
            std::printf("FAIL R5-F1: solve_fixed_time(INT64_MAX) did not return infeasible!\n");
            return false;
        }
    }

    // R5-F2: otg::plan() growth loop and estimate guard must never return a profile exceeding MaxPlanCycles (1e15)!
    {
        const auto r_unit = otg::plan(
            {0.0, 0.0, 0.0}, {1.0e25, 0.0, 0.0}, {1.0, 1.0, 1.0, 1.0});
        if(r_unit || r_unit.error() != rt::ErrorCode::infeasible) {
            std::printf("FAIL R5-F2: otg::plan(1e25, unit_limits) did not return infeasible!\n");
            return false;
        }
        const auto r_growth = otg::plan(
            {0.0, 0.0, 0.0}, {1.0e25, 0.0, 0.0},
            {1.0e12, 6.611570247933885e-5, 6.611570247933885e-5, 1.0});
        if(r_growth || r_growth.error() != rt::ErrorCode::infeasible) {
            std::printf("FAIL R5-F2: otg::plan() growth loop returned duration > 1e15!\n");
            return false;
        }
    }

    // R5-F3: Subnormal quintic extrema isolation must catch interior velocity peak without 1/q_scale overflow!
    {
        const otg::Limits1D sub_lim{1.0e-314, 1.0e-314, 1.0e-314, 1.0e-313};
        const otg::Segment1D bad_sub =
            otg::make_quintic_segment({0.0, 0.0, 0.0}, {1.0e-313, 0.0, 0.0}, 11);
        if(axis::CartesianTakeoverPlanner::quintic_within_limits_fast(bad_sub, sub_lim)) {
            std::printf("FAIL R5-F3: subnormal quintic interior velocity peak (67.65%% overshoot) was missed!\n");
            return false;
        }
        const otg::Segment1D ok_sub =
            otg::make_quintic_segment({0.0, 0.0, 0.0}, {1.0e-313, 0.0, 0.0}, 20);
        if(!axis::CartesianTakeoverPlanner::quintic_within_limits_fast(ok_sub, sub_lim)) {
            std::printf("FAIL R5-F3: valid subnormal quintic (T=20) was falsely rejected!\n");
            return false;
        }
    }

    std::printf("PASS Part 5: Adversarial Regressions (R1..R5 all verified)\n");
    return true;
}

} // namespace

int main(int argc, char **argv)
{
#ifdef NDEBUG
    bool enforce_wcet = true;
#else
    bool enforce_wcet = false;
#endif
    for(int i = 1; i < argc; ++i) {
        if(std::strcmp(argv[i], "--enforce-wcet") == 0) {
            enforce_wcet = true;
        } else if(std::strcmp(argv[i], "--skip-wcet") == 0) {
            enforce_wcet = false;
        }
    }

    if(!run_companion_oracle_tests()) return 1;
    HoldoutRig rig;
    if(!run_independent_holdout(rig)) return 1;
    if(!run_stress_holdouts()) return 1;
    if(!run_wcet_benchmark(rig, enforce_wcet)) return 1;
    if(!run_adversarial_regressions()) return 1;

    std::printf("Y7B2B_STAGE5A PASS\n");
    return 0;
}
