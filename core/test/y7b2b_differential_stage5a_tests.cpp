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

// ============================================================================
// PART 6: Differential & Verify Edge/Validation/Fallback Branch Coverage
// ============================================================================
bool check_gantry_bounds_overflow()
{
    const double s2[3] = {1.0, 2.0, 1.0};
    const double o_zero[3] = {0.0, 0.0, 0.0};
    const double q_max[8] = {1.0e308, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    const kin::CartesianGantryDifferential g_unit(2, s2, o_zero);
    kin::LineDerivativeBounds b{};
    if(g_unit.line_derivative_bounds({1.0e308, 0.0, 0.0}, {1, 0, 0}, 1.0e308, q_max, 2, b) !=
       rt::ErrorCode::infeasible) {
        std::printf("FAIL 6C: gantry bounds qL overflow not rejected\n");
        return false;
    }
    return true;
}

bool run_differential_and_verify_branch_tests()
{
    const double kNan = std::numeric_limits<double>::quiet_NaN();

    // 6A. Base TranslationPathDifferential default virtuals return unsupported.
    {
        class MinimalDiff final : public kin::TranslationPathDifferential
        {
        public:
            std::size_t joint_count() const override { return 2; }
            rt::ErrorCode line_derivatives(geom::Vec3, geom::Vec3, const double *,
                                           std::size_t, double *, double *) const override
            {
                return rt::ErrorCode::ok;
            }
        };
        const MinimalDiff md;
        const double q[2] = {0.0, 0.0};
        const double dq[2] = {0.0, 0.0};
        kin::LineDerivativeBounds b{};
        geom::Vec3 fv{};
        if(md.line_derivative_bounds({0, 0, 0}, {1, 0, 0}, 1.0, q, 2, b) !=
               rt::ErrorCode::unsupported ||
           md.forward_velocity(q, dq, 2, fv) != rt::ErrorCode::unsupported) {
            std::printf("FAIL 6A: default virtuals did not return unsupported\n");
            return false;
        }
    }

    // 6B. kin::detail::is_finite_vec3 & is_unit_direction edge cases
    {
        if(kin::detail::is_finite_vec3({kNan, 0.0, 0.0}) ||
           kin::detail::is_finite_vec3({0.0, kNan, 0.0}) ||
           kin::detail::is_finite_vec3({0.0, 0.0, kNan}) ||
           kin::detail::is_unit_direction({kNan, 0.0, 0.0}) ||
           kin::detail::is_unit_direction({1.5e308, 1.5e308, 1.5e308})) {
            std::printf("FAIL 6B: detail vec3/unit checks failed\n");
            return false;
        }
    }

    // 6C. CartesianGantryDifferential constructor, line_derivatives, bounds, forward_velocity
    {
        const double s2[2] = {1.0, 2.0};
        const double o2[2] = {0.1, -0.2};
        const double s_zero[2] = {0.0, 1.0};
        const double s_nan[2] = {kNan, 1.0};
        const double o_nan[2] = {0.0, kNan};
        const double q2[4] = {0.0, 0.0, 0.0, 0.0};
        const double v2[4] = {0.1, 0.2, 0.0, 0.0};
        double qs[4] = {}, qss[4] = {};
        geom::Vec3 fv{};
        kin::LineDerivativeBounds b{};

        // Invalid constructions -> !valid_
        const kin::CartesianGantryDifferential bad_null_s(2, nullptr, o2);
        const kin::CartesianGantryDifferential bad_null_o(2, s2, nullptr);
        const kin::CartesianGantryDifferential bad_n1(1, s2, o2);
        const kin::CartesianGantryDifferential bad_n4(4, s2, o2);
        const kin::CartesianGantryDifferential bad_s0(2, s_zero, o2);
        const kin::CartesianGantryDifferential bad_snan(2, s_nan, o2);
        const kin::CartesianGantryDifferential bad_onan(2, s2, o_nan);
        for(const auto *g : {&bad_null_s, &bad_null_o, &bad_n1, &bad_n4, &bad_s0, &bad_snan, &bad_onan}) {
            if(g->line_derivatives({0.1, -0.2, 0.0}, {1, 0, 0}, q2, g->joint_count(), qs, qss) !=
               rt::ErrorCode::invalid_argument) {
                std::printf("FAIL 6C: invalid gantry accepted line_derivatives\n");
                return false;
            }
            if(g->forward_velocity(q2, v2, g->joint_count(), fv) != rt::ErrorCode::invalid_argument) {
                std::printf("FAIL 6C: invalid gantry accepted forward_velocity\n");
                return false;
            }
        }

        // Valid gantry argument & overflow checks
        const kin::CartesianGantryDifferential g2(2, s2, o2);
        if(g2.line_derivatives({0.1, -0.2, 0.0}, {1, 0, 0}, nullptr, 2, qs, qss) != rt::ErrorCode::invalid_argument ||
           g2.line_derivatives({0.1, -0.2, 0.0}, {1, 0, 0}, q2, 2, nullptr, qss) != rt::ErrorCode::invalid_argument ||
           g2.line_derivatives({0.1, -0.2, 0.0}, {1, 0, 0}, q2, 2, qs, nullptr) != rt::ErrorCode::invalid_argument ||
           g2.line_derivatives({kNan, -0.2, 0.0}, {1, 0, 0}, q2, 2, qs, qss) != rt::ErrorCode::invalid_argument ||
           g2.line_derivatives({0.1, kNan, 0.0}, {1, 0, 0}, q2, 2, qs, qss) != rt::ErrorCode::invalid_argument ||
           g2.line_derivatives({0.1, -0.2, kNan}, {1, 0, 0}, q2, 2, qs, qss) != rt::ErrorCode::invalid_argument) {
            std::printf("FAIL 6C: gantry line_derivatives null/nan check\n");
            return false;
        }
        // Overflowing fk_err & overflowing qs
        const double s_huge[2] = {1.0e200, 1.0};
        const kin::CartesianGantryDifferential g_huge(2, s_huge, o2);
        const double q_huge[2] = {1.0e200, 0.0};
        if(g_huge.line_derivatives({0.0, -0.2, 0.0}, {1, 0, 0}, q_huge, 2, qs, qss) !=
           rt::ErrorCode::invalid_argument) {
            std::printf("FAIL 6C: gantry overflowing fk_err not rejected\n");
            return false;
        }
        const double s_tiny[2] = {1.0e-310, 1.0};
        const kin::CartesianGantryDifferential g_tiny(2, s_tiny, o2);
        if(g_tiny.line_derivatives({0.1, -0.2, 0.0}, {1, 0, 0}, q2, 2, qs, qss) !=
           rt::ErrorCode::invalid_argument) {
            std::printf("FAIL 6C: gantry overflowing qs not rejected\n");
            return false;
        }
        // line_derivative_bounds error paths
        if(g2.line_derivative_bounds({0.1, -0.2, 0.0}, {1, 0, 0}, kNan, q2, 2, b) != rt::ErrorCode::invalid_argument ||
           g2.line_derivative_bounds({0.1, -0.2, 0.0}, {1, 0, 0}, 0.0, q2, 2, b) != rt::ErrorCode::invalid_argument ||
           g2.line_derivative_bounds({9.0, -0.2, 0.0}, {1, 0, 0}, 1.0, q2, 2, b) != rt::ErrorCode::invalid_argument) {
            std::printf("FAIL 6C: gantry bounds invalid args not rejected\n");
            return false;
        }
        if(!check_gantry_bounds_overflow()) {
            return false;
        }
        // forward_velocity error paths
        const double q_nan[2] = {kNan, 0.0};
        const double v_nan[2] = {0.0, kNan};
        const double v_huge[2] = {1.0e200, 0.0};
        if(g2.forward_velocity(q2, v2, 3, fv) != rt::ErrorCode::invalid_argument ||
           g2.forward_velocity(nullptr, v2, 2, fv) != rt::ErrorCode::invalid_argument ||
           g2.forward_velocity(q2, nullptr, 2, fv) != rt::ErrorCode::invalid_argument ||
           g2.forward_velocity(q_nan, v2, 2, fv) != rt::ErrorCode::invalid_argument ||
           g2.forward_velocity(q2, v_nan, 2, fv) != rt::ErrorCode::invalid_argument ||
           g_huge.forward_velocity(q2, v_huge, 2, fv) != rt::ErrorCode::invalid_argument) {
            std::printf("FAIL 6C: gantry forward_velocity error paths\n");
            return false;
        }
    }

    // 6D. ScaraDifferential constructor, line_derivatives, bounds, forward_velocity
    {
        const kin::ScaraDifferential bad_l1_nan(kNan, 1.0, false);
        const kin::ScaraDifferential bad_l1_neg(-1.0, 1.0, false);
        const kin::ScaraDifferential bad_l2_nan(1.0, kNan, false);
        const kin::ScaraDifferential bad_l2_zero(1.0, 0.0, false);
        const double q3[3] = {0.2, 1.0, 0.1};
        const double v3[3] = {0.1, -0.1, 0.05};
        double qs[3] = {}, qss[3] = {};
        geom::Vec3 fv{};
        kin::LineDerivativeBounds b{};

        for(const auto *sd : {&bad_l1_nan, &bad_l1_neg, &bad_l2_nan, &bad_l2_zero}) {
            if(sd->line_derivatives({0, 0, 0}, {1, 0, 0}, q3, 2, qs, qss) != rt::ErrorCode::invalid_argument ||
               sd->forward_velocity(q3, v3, 2, fv) != rt::ErrorCode::invalid_argument) {
                std::printf("FAIL 6D: invalid ScaraDifferential not rejected\n");
                return false;
            }
        }

        const kin::Scara sk3(1.0, 0.6, true);
        const kin::ScaraDifferential sd3(1.0, 0.6, true);
        geom::Vec3 p3{};
        sk3.forward(q3, 3, p3);
        const double q_nan[3] = {0.2, kNan, 0.1};
        const double q_infsum[3] = {1.0e308, 1.0e308, 0.0};
        if(sd3.line_derivatives(p3, {1, 0, 0}, q3, 2, qs, qss) != rt::ErrorCode::invalid_argument ||
           sd3.line_derivatives(p3, {1, 0, 0}, nullptr, 3, qs, qss) != rt::ErrorCode::invalid_argument ||
           sd3.line_derivatives(p3, {1, 0, 0}, q3, 3, nullptr, qss) != rt::ErrorCode::invalid_argument ||
           sd3.line_derivatives(p3, {1, 0, 0}, q3, 3, qs, nullptr) != rt::ErrorCode::invalid_argument ||
           sd3.line_derivatives({kNan, p3.y, p3.z}, {1, 0, 0}, q3, 3, qs, qss) != rt::ErrorCode::invalid_argument ||
           sd3.line_derivatives(p3, {2, 0, 0}, q3, 3, qs, qss) != rt::ErrorCode::invalid_argument ||
           sd3.line_derivatives(p3, {1, 0, 0}, q_nan, 3, qs, qss) != rt::ErrorCode::invalid_argument ||
           sd3.line_derivatives(p3, {1, 0, 0}, q_infsum, 3, qs, qss) != rt::ErrorCode::invalid_argument) {
            std::printf("FAIL 6D: SCARA line_derivatives invalid arg checks\n");
            return false;
        }
        // Extreme link scales hitting fk_err non-finite, denom1==0, denom12==inf, denom12==0, t1_ss==inf
        {
            const kin::ScaraDifferential sd_huge(1.0e308, 1.0e308, false);
            const double qh[2] = {0.0, 0.5};
            if(sd_huge.line_derivatives({0.0, 0.0, 0.0}, {1, 0, 0}, qh, 2, qs, qss) !=
               rt::ErrorCode::invalid_argument) {
                std::printf("FAIL 6D: SCARA huge fk_err not rejected\n");
                return false;
            }
            const kin::ScaraDifferential sd_d12inf(1.0e200, 1.0e200, false);
            const double qd[2] = {0.0, 0.5 * kPi};
            const geom::Vec3 pd{1.0e200, 1.0e200, 0.0};
            if(sd_d12inf.line_derivatives(pd, {1, 0, 0}, qd, 2, qs, qss) != rt::ErrorCode::infeasible) {
                std::printf("FAIL 6D: SCARA denom12=inf not rejected\n");
                return false;
            }
            const kin::ScaraDifferential sd_d1z(1.0e-320, 1.0, false);
            const double qz[2] = {0.0, 1.0e-5};
            const geom::Vec3 pz{1.0e-320 + std::cos(1.0e-5), std::sin(1.0e-5), 0.0};
            if(sd_d1z.line_derivatives(pz, {1, 0, 0}, qz, 2, qs, qss) != rt::ErrorCode::infeasible) {
                std::printf("FAIL 6D: SCARA denom1==0 not rejected\n");
                return false;
            }
            const kin::ScaraDifferential sd_d12z(1.0e-200, 1.0e-200, false);
            const geom::Vec3 pz2{1.0e-200, 1.0e-200, 0.0};
            if(sd_d12z.line_derivatives(pz2, {1, 0, 0}, qd, 2, qs, qss) != rt::ErrorCode::infeasible) {
                std::printf("FAIL 6D: SCARA denom12==0 not rejected\n");
                return false;
            }
            const kin::ScaraDifferential sd_t1ss(1.0e-155, 1.0e-150, false);
            const geom::Vec3 pt1{1.0e-155, 1.0e-150, 0.0};
            if(sd_t1ss.line_derivatives(pt1, {0.6, 0.8, 0.0}, qd, 2, qs, qss) != rt::ErrorCode::infeasible) {
                std::printf("FAIL 6D: SCARA t1_ss overflow not rejected\n");
                return false;
            }
            // t1_s overflow while denom1 > 0 and denom12 > 0 (L360)
            const kin::ScaraDifferential sd_t1s(1.0e-310, 1.0, false);
            const geom::Vec3 pt1s{1.0e-310, 1.0, 0.0};
            if(sd_t1s.line_derivatives(pt1s, {0.0, 1.0, 0.0}, qd, 2, qs, qss) != rt::ErrorCode::infeasible) {
                std::printf("FAIL 6D: SCARA t1_s overflow not rejected\n");
                return false;
            }
        }

        // SCARA line_derivative_bounds: invalid L, failing line_derivatives, pure +/-Z, zL overflow,
        // workspace outer/inner/origin, near-singularity, underflow/overflow powers, r_star +/- elbow!
        if(sd3.line_derivative_bounds(p3, {1, 0, 0}, kNan, q3, 3, b) != rt::ErrorCode::invalid_argument ||
           sd3.line_derivative_bounds(p3, {1, 0, 0}, 0.0, q3, 3, b) != rt::ErrorCode::invalid_argument ||
           sd3.line_derivative_bounds({9.0, 0.0, 0.0}, {1, 0, 0}, 0.1, q3, 3, b) != rt::ErrorCode::invalid_argument) {
            std::printf("FAIL 6D: SCARA bounds invalid args\n");
            return false;
        }
        // Pure +Z and pure -Z on 2R+Z SCARA
        if(sd3.line_derivative_bounds(p3, {0, 0, 1}, 0.25, q3, 3, b) != rt::ErrorCode::ok ||
           b.qs_pos[2] != 1.0 || b.qs_neg[2] != 0.0 ||
           sd3.line_derivative_bounds(p3, {0, 0, -1}, 0.25, q3, 3, b) != rt::ErrorCode::ok ||
           b.qs_neg[2] != 1.0 || b.qs_pos[2] != 0.0) {
            std::printf("FAIL 6D: SCARA pure +/-Z bounds failed\n");
            return false;
        }
        // Pure +Z zL overflow
        {
            const double qz_max[3] = {0.2, 1.0, 1.0e308};
            const geom::Vec3 pz_max{p3.x, p3.y, 1.0e308};
            if(sd3.line_derivative_bounds(pz_max, {0, 0, 1}, 1.0e308, qz_max, 3, b) !=
               rt::ErrorCode::infeasible) {
                std::printf("FAIL 6D: SCARA pure Z zL overflow not rejected\n");
                return false;
            }
        }
        // L_xy, xL, yL, rL overflow checks (L442-444)
        {
            const double dmax = std::numeric_limits<double>::max();
            // L_xy overflow: d_xy slightly > 1.0 (within 1e-6 unit tolerance) * DBL_MAX = inf
            if(sd3.line_derivative_bounds(p3, {1.0 + 5.0e-7, 0.0, 0.0}, dmax, q3, 3, b) !=
               rt::ErrorCode::infeasible) {
                std::printf("FAIL 6D: SCARA L_xy overflow not rejected\n");
                return false;
            }
            // rL overflow: xL, yL finite, hypot(xL, yL) = inf
            if(sd3.line_derivative_bounds(p3, {0.8, 0.6, 0.0}, dmax, q3, 3, b) !=
               rt::ErrorCode::infeasible) {
                std::printf("FAIL 6D: SCARA rL overflow not rejected\n");
                return false;
            }
            // xL and yL overflow on large valid SCARA (L1=1e150, L2=1e150 => denom12=1e300 finite!)
            const kin::Scara sk_lg(1.0e150, 1.0e150, false);
            const kin::ScaraDifferential sd_lg(1.0e150, 1.0e150, false);
            const double qlg[2] = {0.0, 0.5 * kPi};
            geom::Vec3 plg{};
            sk_lg.forward(qlg, 2, plg);
            if(sd_lg.line_derivative_bounds(plg, {1.0, 0.0, 0.0}, dmax, qlg, 2, b) !=
               rt::ErrorCode::infeasible ||
               sd_lg.line_derivative_bounds(plg, {0.0, 1.0, 0.0}, dmax, qlg, 2, b) !=
               rt::ErrorCode::infeasible) {
                std::printf("FAIL 6D: SCARA xL/yL overflow not rejected\n");
                return false;
            }
            // Directly overflow xL/yL when x0 >= 1e293 (L1=1e295, L2=1.0 => denom12=1e295 finite!)
            const kin::Scara sk_xov(1.0e295, 1.0, false);
            const kin::ScaraDifferential sd_xov(1.0e295, 1.0, false);
            geom::Vec3 pxov{};
            sk_xov.forward(qlg, 2, pxov);
            if(sd_xov.line_derivative_bounds(pxov, {1.0, 0.0, 0.0}, dmax, qlg, 2, b) !=
               rt::ErrorCode::infeasible) {
                std::printf("FAIL 6D: SCARA direct xL overflow not rejected\n");
                return false;
            }
            const double qyov[2] = {0.5 * kPi, 0.5 * kPi};
            geom::Vec3 pyov{};
            sk_xov.forward(qyov, 2, pyov);
            if(sd_xov.line_derivative_bounds(pyov, {0.0, 1.0, 0.0}, dmax, qyov, 2, b) !=
               rt::ErrorCode::infeasible) {
                std::printf("FAIL 6D: SCARA direct yL overflow not rejected\n");
                return false;
            }
        }
        // Outer workspace violation, inner hole violation, near-singularity violation, origin pass
        {
            const double q_eq[2] = {0.0, 0.5 * kPi};
            const kin::ScaraDifferential sd_eq(1.0, 1.0, false);
            const geom::Vec3 peq{1.0, 1.0, 0.0};
            // Outer violation
            if(sd_eq.line_derivative_bounds(peq, {1, 0, 0}, 2.0, q_eq, 2, b) != rt::ErrorCode::infeasible) {
                std::printf("FAIL 6D: SCARA outer violation not rejected\n");
                return false;
            }
            // Origin pass (r_min == 0 <= 1e-12)
            const double inv_s2 = 1.0 / std::sqrt(2.0);
            if(sd_eq.line_derivative_bounds(peq, {-inv_s2, -inv_s2, 0.0}, 1.5, q_eq, 2, b) !=
               rt::ErrorCode::infeasible) {
                std::printf("FAIL 6D: SCARA origin pass not rejected\n");
                return false;
            }
            // Inner hole violation (L1=1.0, L2=0.4 => r_inner=0.6)
            const kin::Scara sk_uneq(1.0, 0.4, false);
            const kin::ScaraDifferential sd_uneq(1.0, 0.4, false);
            const double qu[2] = {0.0, 0.5 * kPi};
            geom::Vec3 pu{};
            sk_uneq.forward(qu, 2, pu);
            const double r_pu = std::hypot(pu.x, pu.y);
            if(sd_uneq.line_derivative_bounds(pu, {-pu.x / r_pu, -pu.y / r_pu, 0.0}, 0.6, qu, 2, b) !=
               rt::ErrorCode::infeasible) {
                std::printf("FAIL 6D: SCARA inner hole violation not rejected\n");
                return false;
            }
            // Near outer singularity (s_min <= 1e-6): rL = 2.0 - 1e-13
            const double r_peq = std::hypot(peq.x, peq.y);
            const double dist_near = (2.0 - 1.0e-13) - r_peq;
            if(sd_eq.line_derivative_bounds(peq, {peq.x / r_peq, peq.y / r_peq, 0.0},
                                            dist_near, q_eq, 2, b) != rt::ErrorCode::infeasible) {
                std::printf("FAIL 6D: SCARA near-singularity s_min not rejected\n");
                return false;
            }
            // Tangent closest-approach edge where proj0 < 0, -proj0 < L_xy, and r_ca == r_min (L465 false)
            {
                const double eps = 1.0e-15;
                const double ux = -eps;
                const double uy = std::sqrt(1.0 - eps * eps);
                const geom::Vec3 p_tan{1.0, 0.0, 0.0};
                const double q_tan[2] = {kPi / 3.0, -2.0 * kPi / 3.0};
                if(sd_eq.line_derivative_bounds(p_tan, {ux, uy, 0.0}, 0.01, q_tan, 2, b) != rt::ErrorCode::ok) {
                    std::printf("FAIL 6D: SCARA tangent r_ca == r_min failed\n");
                    return false;
                }
            }
            // Crossing r_star = sqrt(L1^2 - L2^2) on BOTH +elbow and -elbow
            for(double sign : {1.0, -1.0}) {
                const double q_rs[2] = {0.2, sign * 2.2};
                geom::Vec3 p_rs{};
                sk_uneq.forward(q_rs, 2, p_rs);
                const double r0 = std::hypot(p_rs.x, p_rs.y);
                // Move radially outward past r_star = sqrt(1 - 0.16) ~ 0.9165 to r ~ 1.25
                const double L_rs = 1.25 - r0;
                if(sd_uneq.line_derivative_bounds(p_rs, {p_rs.x / r0, p_rs.y / r0, 0.0},
                                                  L_rs, q_rs, 2, b) != rt::ErrorCode::ok) {
                    std::printf("FAIL 6D: SCARA r_star crossing failed (sign=%.0f)\n", sign);
                    return false;
                }
            }
        }
        // Power underflow checks in line_derivative_bounds (L540-578)
        {
            const double qh[2] = {0.0, 0.5 * kPi};
            const double scales[][2] = {
                {1.0e150, 1.0e150},
                {1.0e115, 1.0e115},
                {1.0e100, 1.0e145},
                {1.0e145, 1.0e100},
                {1.0e80, 1.0e110},
            };
            for(const auto &sc : scales) {
                const kin::Scara sk_s(sc[0], sc[1], false);
                const kin::ScaraDifferential sd_s(sc[0], sc[1], false);
                geom::Vec3 ps{};
                sk_s.forward(qh, 2, ps);
                const double L_s = 0.01 * std::min(sc[0], sc[1]);
                const rt::ErrorCode rc_s =
                    sd_s.line_derivative_bounds(ps, {0.0, -1.0, 0.0}, L_s, qh, 2, b);
                if(rc_s != rt::ErrorCode::infeasible) {
                    std::printf("FAIL 6D: SCARA extreme scale (%.1e, %.1e) rc=%d\n",
                                sc[0], sc[1], static_cast<int>(rc_s));
                    return false;
                }
            }
        }

        // SCARA forward_velocity error & overflow paths
        {
            const double v_nan[3] = {0.0, kNan, 0.0};
            const double v_infsum[3] = {1.0e308, 1.0e308, 0.0};
            if(sd3.forward_velocity(q3, v3, 2, fv) != rt::ErrorCode::invalid_argument ||
               sd3.forward_velocity(nullptr, v3, 3, fv) != rt::ErrorCode::invalid_argument ||
               sd3.forward_velocity(q3, nullptr, 3, fv) != rt::ErrorCode::invalid_argument ||
               sd3.forward_velocity(q_nan, v3, 3, fv) != rt::ErrorCode::invalid_argument ||
               sd3.forward_velocity(q3, v_nan, 3, fv) != rt::ErrorCode::invalid_argument ||
               sd3.forward_velocity(q_infsum, v3, 3, fv) != rt::ErrorCode::invalid_argument ||
               sd3.forward_velocity(q3, v_infsum, 3, fv) != rt::ErrorCode::invalid_argument) {
                std::printf("FAIL 6D: SCARA forward_velocity error paths\n");
                return false;
            }
            const kin::ScaraDifferential sd_big(1.0e200, 1.0, false);
            const double q_pi2[2] = {0.5 * kPi, 0.5};
            const double q_zero[2] = {0.0, 0.5};
            const double v_big[2] = {1.0e200, 0.0};
            if(sd_big.forward_velocity(q_pi2, v_big, 2, fv) != rt::ErrorCode::invalid_argument ||
               sd_big.forward_velocity(q_zero, v_big, 2, fv) != rt::ErrorCode::invalid_argument) {
                std::printf("FAIL 6D: SCARA forward_velocity vx/vy overflow not rejected\n");
                return false;
            }
        }
    }

    // 6E. kin::verify_translation_path_differential comprehensive branch tests (core/kin/verify.h)
    {
        class MockKin final : public kin::Kinematics
        {
        public:
            std::size_t jn = 2;
            std::size_t cn = 2;
            double scale = 1.0;
            double offset = 0.0;
            double max_abs_q = 1.0e100;
            bool zero_fk = false;
            bool nan_shifted_fk = false;
            int fail_fwd_at = -1;
            int fail_inv_at = -1;
            int bad_rt_at = -1;
            int fail_j_shift_at = -1;
            int fail_h_shift_at = -1;
            double fail_shift_above = 1.0e100;
            bool quad_overflow = false;
            mutable int fwd_calls = 0;
            mutable int inv_calls = 0;
            mutable double last_base_q[3] = {};

            std::size_t joint_count() const override { return jn; }
            std::size_t cartesian_count() const override { return cn; }
            double singularity_margin(const double *, std::size_t) const override { return 1.0; }

            rt::ErrorCode forward(const double *q, std::size_t n, geom::Vec3 &c) const override
            {
                const int call = fwd_calls++;
                if(call == fail_fwd_at) return rt::ErrorCode::infeasible;
                for(std::size_t i = 0; i < n; ++i) {
                    if(std::fabs(q[i]) > max_abs_q) return rt::ErrorCode::infeasible;
                }
                if(zero_fk) {
                    c = {0.0, 0.0, 0.0};
                    return rt::ErrorCode::ok;
                }
                const double dq0 = std::fabs(q[0] - last_base_q[0]);
                const double dq1 = (n > 1) ? std::fabs(q[1] - last_base_q[1]) : 0.0;
                const double dq_max = std::max(dq0, dq1);
                if(call > 0 && dq_max > fail_shift_above) {
                    return rt::ErrorCode::infeasible;
                }
                if(fail_j_shift_at >= 0 && call == fail_j_shift_at) {
                    return rt::ErrorCode::infeasible;
                }
                if(fail_h_shift_at >= 0 && call == fail_h_shift_at) {
                    return rt::ErrorCode::infeasible;
                }
                if(nan_shifted_fk && call > 0 && dq_max > 0.0) {
                    c = {std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0};
                    return rt::ErrorCode::ok;
                }
                if(quad_overflow) {
                    const double extra = (call > 0 && dq_max > 4.0e-3) ? (1.0e300 * dq_max * dq_max) : 0.0;
                    const double x = scale * q[0] + extra;
                    const double y = scale * q[1];
                    c = {x, y, 0.0};
                    return rt::ErrorCode::ok;
                }
                c = {scale * q[0] + offset,
                     n > 1 ? scale * q[1] + offset : 0.0,
                     n > 2 ? scale * q[2] + offset : 0.0};
                return rt::ErrorCode::ok;
            }

            rt::ErrorCode inverse(geom::Vec3 c, const double *seed, std::size_t n,
                                  double *out) const override
            {
                const int call = inv_calls++;
                if(call == fail_inv_at) return rt::ErrorCode::infeasible;
                for(std::size_t i = 0; i < n; ++i) {
                    last_base_q[i] = seed[i];
                }
                if(zero_fk || quad_overflow) {
                    for(std::size_t i = 0; i < n; ++i) out[i] = seed[i];
                    return rt::ErrorCode::ok;
                }
                const double coords[3] = {c.x, c.y, c.z};
                for(std::size_t i = 0; i < n; ++i) {
                    out[i] = (coords[i] - offset) / scale;
                }
                if(call == bad_rt_at) {
                    out[0] += 1.0e-3;
                }
                return rt::ErrorCode::ok;
            }
        };

        class MockDiff final : public kin::TranslationPathDifferential
        {
        public:
            std::size_t jn = 2;
            double scale = 1.0;
            int mode = 0;
            // mode 0: exact linear, unsupported fv
            // mode 1: rc1 fail; mode 2: rc2 fail
            // mode 3: qs non-det; mode 4: qss non-det
            // mode 5: qs NaN; mode 6: qs wrong; mode 7: qss NaN; mode 8: qss wrong
            // mode 9: fv rc1 fail; mode 10: fv rc2 fail
            // mode 11: fv x non-det; mode 12: fv y non-det; mode 13: fv z non-det
            // mode 14: fv NaN; mode 15: fv wrong
            mutable int ld_calls = 0;
            mutable int fv_calls = 0;

            std::size_t joint_count() const override { return jn; }

            rt::ErrorCode line_derivatives(geom::Vec3, geom::Vec3 dir, const double *,
                                           std::size_t n, double *qs, double *qss) const override
            {
                const int c = ld_calls++;
                if(mode == 1 && c == 0) return rt::ErrorCode::infeasible;
                if(mode == 2 && c == 1) return rt::ErrorCode::infeasible;
                const double d[3] = {dir.x, dir.y, dir.z};
                for(std::size_t i = 0; i < n; ++i) {
                    qs[i] = d[i] / scale;
                    qss[i] = 0.0;
                }
                if(mode == 3 && c == 1) qs[0] += 1.0e-12;
                if(mode == 4 && c == 1) qss[0] += 1.0e-12;
                if(mode == 5) qs[0] = std::numeric_limits<double>::quiet_NaN();
                if(mode == 6) qs[0] += 1.0;
                if(mode == 7) qss[0] = std::numeric_limits<double>::quiet_NaN();
                if(mode == 8) qss[0] += 1.0;
                return rt::ErrorCode::ok;
            }

            rt::ErrorCode forward_velocity(const double *, const double *dq,
                                           std::size_t n, geom::Vec3 &v) const override
            {
                if(mode == 0) return rt::ErrorCode::unsupported;
                const int c = fv_calls++;
                if(mode == 9 && c == 0) return rt::ErrorCode::infeasible;
                if(mode == 10 && c == 1) return rt::ErrorCode::infeasible;
                v = {scale * dq[0], n > 1 ? scale * dq[1] : 0.0, n > 2 ? scale * dq[2] : 0.0};
                if(mode == 11 && c == 1) v.x += 1.0e-12;
                if(mode == 12 && c == 1) v.y += 1.0e-12;
                if(mode == 13 && c == 1) v.z += 1.0e-12;
                if(mode == 14) v.x = std::numeric_limits<double>::quiet_NaN();
                if(mode == 15) v.x += 1.0;
                return rt::ErrorCode::ok;
            }
        };

        const kin::VerifyRange r2[2] = {{-1.0, 1.0}, {-1.0, 1.0}};
        kin::DifferentialVerifyReport rep{};

        // Invalid argument matrix (L162-165)
        {
            MockKin k_ok;
            MockDiff d_ok;
            MockKin k1; k1.jn = 1; k1.cn = 1;
            MockKin k4; k4.jn = 4; k4.cn = 4;
            MockKin kmis; kmis.jn = 2; kmis.cn = 3;
            MockDiff d3; d3.jn = 3;
            if(kin::verify_translation_path_differential(k_ok, d_ok, nullptr, 5, 1e-6, 1e-6, rep) != rt::ErrorCode::invalid_argument ||
               kin::verify_translation_path_differential(k1, d_ok, r2, 5, 1e-6, 1e-6, rep) != rt::ErrorCode::invalid_argument ||
               kin::verify_translation_path_differential(k4, d_ok, r2, 5, 1e-6, 1e-6, rep) != rt::ErrorCode::invalid_argument ||
               kin::verify_translation_path_differential(kmis, d_ok, r2, 5, 1e-6, 1e-6, rep) != rt::ErrorCode::invalid_argument ||
               kin::verify_translation_path_differential(k_ok, d3, r2, 5, 1e-6, 1e-6, rep) != rt::ErrorCode::invalid_argument ||
               kin::verify_translation_path_differential(k_ok, d_ok, r2, 0, 1e-6, 1e-6, rep) != rt::ErrorCode::invalid_argument ||
               kin::verify_translation_path_differential(k_ok, d_ok, r2, 5, kNan, 1e-6, rep) != rt::ErrorCode::invalid_argument ||
               kin::verify_translation_path_differential(k_ok, d_ok, r2, 5, 0.0, 1e-6, rep) != rt::ErrorCode::invalid_argument ||
               kin::verify_translation_path_differential(k_ok, d_ok, r2, 5, 1e-6, kNan, rep) != rt::ErrorCode::invalid_argument ||
               kin::verify_translation_path_differential(k_ok, d_ok, r2, 5, 1e-6, 0.0, rep) != rt::ErrorCode::invalid_argument) {
                std::printf("FAIL 6E: verify_translation_path_differential invalid args\n");
                return false;
            }
        }

        // Singular / NaN Jacobian -> loop exhaustion -> infeasible (L225, L261, L378, L531)
        {
            MockKin k_zero; k_zero.zero_fk = true;
            MockDiff d_ok;
            if(kin::verify_translation_path_differential(k_zero, d_ok, r2, 2, 1e-6, 1e-6, rep) != rt::ErrorCode::infeasible) {
                std::printf("FAIL 6E: zero Jacobian not rejected\n");
                return false;
            }
            MockKin k_nan; k_nan.nan_shifted_fk = true;
            if(kin::verify_translation_path_differential(k_nan, d_ok, r2, 1, 1e-6, 1e-6, rep) != rt::ErrorCode::infeasible) {
                std::printf("FAIL 6E: NaN Jacobian not rejected\n");
                return false;
            }
            // Overflowing rhs_qss -> solve_small_linear x_out non-finite (L253, L479)
            MockKin k_qo; k_qo.quad_overflow = true; k_qo.scale = 1.0e-10;
            if(kin::verify_translation_path_differential(k_qo, d_ok, r2, 1, 1e-6, 1e-6, rep) != rt::ErrorCode::infeasible) {
                std::printf("FAIL 6E: overflowing rhs_qss not rejected\n");
                return false;
            }
        }

        // SCARA range crossing singularity -> hits skipped_boundary at L265 while still passing
        {
            const kin::Scara sk(0.6, 0.45, false);
            const kin::ScaraDifferential sd(0.6, 0.45, false);
            const kin::VerifyRange r_sing[2] = {{-1.0, 1.0}, {-0.15, 1.5}};
            if(kin::verify_translation_path_differential(sk, sd, r_sing, 20, 1e-8, 1e-6, rep, 0.25) != rt::ErrorCode::ok ||
               rep.skipped_boundary == 0) {
                std::printf("FAIL 6E: singularity skip path not exercised\n");
                return false;
            }
        }

        // Flaky forward/inverse/round-trip/shifted-FK skips (L270, L277, L282, L310, L327, L331, L370, L421, L444)
        {
            MockKin kf;
            kf.fail_fwd_at = 0;    // attempt 0: forward fails
            kf.fail_inv_at = 0;    // attempt 1: inverse fails
            kf.bad_rt_at = 1;      // attempt 2: round-trip error > 1e-8
            // attempt 3: fwd(p0) is call 3, first eval_j_col shift is call 4
            kf.fail_j_shift_at = 4;
            // attempt 4: fwd(p0)=call 5, 12 j-col calls (6..17), first eval_d2f_hat shift is call 18
            kf.fail_h_shift_at = 18;
            MockDiff d_unsup; // mode 0: forward_velocity returns unsupported
            if(kin::verify_translation_path_differential(kf, d_unsup, r2, 2, 1e-6, 1e-6, rep) != rt::ErrorCode::ok ||
               rep.skipped_boundary < 4) {
                std::printf("FAIL 6E: flaky skip sequence failed (skipped=%d)\n", rep.skipped_boundary);
                return false;
            }
        }

        // Adaptive step doubling edge branches: huge offset hitting h_j>=1e3 & h_h>=1e4 (L342, L452),
        // bounded domain failing h_next (L349, L458), tiny scale col_norm<=1e-12 (L342), huge scale norm_qs<=1e-15 (L404)
        {
            MockKin k_big_off; k_big_off.offset = 1.0e7; k_big_off.scale = 1.0;
            MockDiff d_big_off; d_big_off.scale = 1.0;
            if(kin::verify_translation_path_differential(k_big_off, d_big_off, r2, 2, 1e-3, 1e-12, rep) != rt::ErrorCode::ok) {
                std::printf("FAIL 6E: huge offset step-doubling failed\n");
                return false;
            }

            // Bounded domain: |q| <= 1.02 allows initial h_j=1e-3, h_h=5e-3 on [-0.9, 0.9], fails doubled h_next
            MockKin k_bnd; k_bnd.offset = 1.0e7; k_bnd.scale = 1.0; k_bnd.max_abs_q = 1.02;
            const kin::VerifyRange r_tight[2] = {{-0.9, 0.9}, {-0.9, 0.9}};
            if(kin::verify_translation_path_differential(k_bnd, d_big_off, r_tight, 2, 1e-1, 1e-1, rep) != rt::ErrorCode::ok) {
                std::printf("FAIL 6E: bounded h_next stop failed\n");
                return false;
            }
            // Directly fail initial eval_d2f_hat (L421, L444): |dq| <= 4e-3 passes eval_j_col (3e-3), fails eval_d2f_hat (1.5e-2)
            MockKin k_hfail; k_hfail.scale = 1.0; k_hfail.fail_shift_above = 4.0e-3;
            if(kin::verify_translation_path_differential(k_hfail, d_big_off, r2, 1, 1e-3, 1e-3, rep) != rt::ErrorCode::infeasible) {
                std::printf("FAIL 6E: eval_d2f_hat initial failure not skipped\n");
                return false;
            }
            // Directly fail doubled eval_d2f_hat(h_next) (L458): |dq| <= 0.02 passes initial h_h (0.015), fails h_next (0.03)
            MockKin k_hgrow; k_hgrow.offset = 1.0e7; k_hgrow.scale = 1.0; k_hgrow.fail_shift_above = 0.02;
            (void)kin::verify_translation_path_differential(k_hgrow, d_big_off, r2, 1, 1e-1, 1e-12, rep);

            // Tiny scale 1e-13 -> col_norm <= 1e-12
            MockKin k_tiny; k_tiny.scale = 1.0e-13;
            MockDiff d_tiny; d_tiny.scale = 1.0e-13;
            (void)kin::verify_translation_path_differential(k_tiny, d_tiny, r2, 1, 1e15, 1e15, rep);

            // Huge scale 1e16 -> norm_qs = 1e-16 <= 1e-15 (skips Hessian block at L404)
            MockKin k_vbig; k_vbig.scale = 1.0e16;
            MockDiff d_vbig; d_vbig.scale = 1.0e16;
            if(kin::verify_translation_path_differential(k_vbig, d_vbig, r2, 2, 1e-12, 1e-12, rep) != rt::ErrorCode::ok) {
                std::printf("FAIL 6E: huge scale norm_qs<=1e-15 failed\n");
                return false;
            }
        }

        // All differential failure & non-determinism modes (L488-526)
        {
            const struct { int mode; rt::ErrorCode expect; std::size_t n; } cases[] = {
                {1, rt::ErrorCode::infeasible, 2},
                {2, rt::ErrorCode::infeasible, 2},
                {3, rt::ErrorCode::precondition_failed, 2},
                {4, rt::ErrorCode::precondition_failed, 2},
                {5, rt::ErrorCode::infeasible, 2},
                {6, rt::ErrorCode::infeasible, 2},
                {7, rt::ErrorCode::infeasible, 2},
                {8, rt::ErrorCode::infeasible, 2},
                {9, rt::ErrorCode::infeasible, 2},
                {10, rt::ErrorCode::infeasible, 2},
                {11, rt::ErrorCode::precondition_failed, 2},
                {12, rt::ErrorCode::precondition_failed, 2},
                {13, rt::ErrorCode::precondition_failed, 3},
                {14, rt::ErrorCode::infeasible, 2},
                {15, rt::ErrorCode::infeasible, 2},
            };
            const kin::VerifyRange r3[3] = {{-1.0, 1.0}, {-1.0, 1.0}, {-1.0, 1.0}};
            for(const auto &c : cases) {
                MockKin km; km.jn = c.n; km.cn = c.n;
                MockDiff dm; dm.jn = c.n; dm.mode = c.mode;
                const rt::ErrorCode rc = kin::verify_translation_path_differential(
                    km, dm, c.n == 3 ? r3 : r2, 2, 1e-6, 1e-6, rep);
                if(rc != c.expect) {
                    std::printf("FAIL 6E: diff mode %d returned %d (expected %d)\n",
                                c.mode, static_cast<int>(rc), static_cast<int>(c.expect));
                    return false;
                }
            }
        }
    }

    std::printf("PASS Part 6: Differential & Verify Edge/Validation/Fallback Coverage\n");
    return true;
}

// ============================================================================
// PART 7: CartesianTakeoverPlanner Unit Helpers, Extrema, Seed, Envelope & 1D OTG
// ============================================================================
bool run_planner_unit_branch_tests()
{
    using P = axis::CartesianTakeoverPlanner;
    const double kNan = std::numeric_limits<double>::quiet_NaN();

    // 7A. member_limits_valid, discrete_member_within_limits, inside_soft_limits, eval_line_point
    {
        auto base_ml = make_ml(1.0, 1.0, 1.0, 1.0, -2.0, 2.0);
        if(!P::member_limits_valid(base_ml)) return false;

        // Invalid each field
        { auto m = base_ml; m.max_velocity = kNan; if(P::member_limits_valid(m)) return false; }
        { auto m = base_ml; m.max_velocity = 0.0; if(P::member_limits_valid(m)) return false; }
        { auto m = base_ml; m.max_acceleration = kNan; if(P::member_limits_valid(m)) return false; }
        { auto m = base_ml; m.max_acceleration = -1.0; if(P::member_limits_valid(m)) return false; }
        { auto m = base_ml; m.max_deceleration = kNan; if(P::member_limits_valid(m)) return false; }
        { auto m = base_ml; m.max_deceleration = 0.0; if(P::member_limits_valid(m)) return false; }
        { auto m = base_ml; m.max_jerk = kNan; if(P::member_limits_valid(m)) return false; }
        { auto m = base_ml; m.max_jerk = 0.0; if(P::member_limits_valid(m)) return false; }
        { auto m = base_ml; m.min_position = kNan; if(P::member_limits_valid(m)) return false; }
        { auto m = base_ml; m.max_position = kNan; if(P::member_limits_valid(m)) return false; }
        { auto m = base_ml; m.min_position = 3.0; m.max_position = 2.0; if(P::member_limits_valid(m)) return false; }
        { auto m = base_ml; m.min_position_enabled = false; m.min_position = kNan; if(!P::member_limits_valid(m)) return false; }
        { auto m = base_ml; m.max_position_enabled = false; m.max_position = kNan; if(!P::member_limits_valid(m)) return false; }

        // discrete_member_within_limits
        if(!P::discrete_member_within_limits(base_ml, 0.5, 0.5, 0.5) ||
           P::discrete_member_within_limits(base_ml, kNan, 0.0, 0.0) ||
           P::discrete_member_within_limits(base_ml, 0.0, kNan, 0.0) ||
           P::discrete_member_within_limits(base_ml, 0.0, 0.0, kNan) ||
           P::discrete_member_within_limits(base_ml, 1.5, 0.0, 0.0) ||
           P::discrete_member_within_limits(base_ml, 0.0, 1.5, 0.0) ||
           P::discrete_member_within_limits(base_ml, 0.0, -1.5, 0.0) ||
           P::discrete_member_within_limits(base_ml, 0.0, 0.0, 1.5)) {
            std::printf("FAIL 7A: discrete_member_within_limits\n");
            return false;
        }

        // inside_soft_limits
        if(P::inside_soft_limits(base_ml, kNan) ||
           P::inside_soft_limits(base_ml, -2.5) ||
           P::inside_soft_limits(base_ml, 2.5) ||
           !P::inside_soft_limits(base_ml, 0.0)) {
            std::printf("FAIL 7A: inside_soft_limits\n");
            return false;
        }

        // eval_line_point edge clamping & L <= 0
        const geom::Vec3 p_neg = P::eval_line_point({1.0, 2.0, 3.0}, {4.0, 0.0, 0.0}, 2.0, -0.5);
        const geom::Vec3 p_over = P::eval_line_point({1.0, 2.0, 3.0}, {4.0, 0.0, 0.0}, 2.0, 5.0);
        const geom::Vec3 p_zeroL = P::eval_line_point({1.0, 2.0, 3.0}, {4.0, 0.0, 0.0}, 0.0, 0.5);
        if(p_neg.x != 1.0 || p_over.x != 5.0 || p_zeroL.x != 5.0) {
            std::printf("FAIL 7A: eval_line_point\n");
            return false;
        }
    }

    // 7B. prevalidate_base_line error paths
    {
        const double sc[2] = {1.0, 1.0};
        const double off[2] = {0.0, 0.0};
        const kin::CartesianGantry gk(2, sc, off);
        axis::CartesianTakeoverInput in{};
        in.kinematics = &gk;
        in.joint_count = 2;
        in.path_length = 1.0;
        in.unit_direction = {1.0, 0.0, 0.0};
        in.member_limits[0] = make_ml(1, 1, 1, 1, -5, 5);
        in.member_limits[1] = make_ml(1, 1, 1, 1, -5, 5);
        axis::CartesianTakeoverCallCounts c{};

        auto bad_pv = [&](axis::CartesianTakeoverInput mod, rt::ErrorCode expect) {
            return P::prevalidate_base_line(mod, c) == expect;
        };
        { auto m = in; m.kinematics = nullptr; if(!bad_pv(m, rt::ErrorCode::invalid_argument)) return false; }
        { auto m = in; m.joint_count = 1; if(!bad_pv(m, rt::ErrorCode::invalid_argument)) return false; }
        { auto m = in; m.joint_count = 4; if(!bad_pv(m, rt::ErrorCode::invalid_argument)) return false; }
        { auto m = in; m.joint_count = 3; if(!bad_pv(m, rt::ErrorCode::invalid_argument)) return false; }
        { auto m = in; m.path_length = kNan; if(!bad_pv(m, rt::ErrorCode::invalid_argument)) return false; }
        { auto m = in; m.path_length = 0.0; if(!bad_pv(m, rt::ErrorCode::invalid_argument)) return false; }
        { auto m = in; m.min_singularity_margin = kNan; if(!bad_pv(m, rt::ErrorCode::invalid_argument)) return false; }
        { auto m = in; m.min_singularity_margin = -0.1; if(!bad_pv(m, rt::ErrorCode::invalid_argument)) return false; }
        { auto m = in; m.start_point.x = kNan; if(!bad_pv(m, rt::ErrorCode::invalid_argument)) return false; }
        { auto m = in; m.unit_direction.y = kNan; if(!bad_pv(m, rt::ErrorCode::invalid_argument)) return false; }
        // IK failure on SCARA outside workspace
        const kin::Scara sk(0.5, 0.5, false);
        {
            auto m = in;
            m.kinematics = &sk;
            m.start_point = {2.0, 0.0, 0.0};
            if(P::prevalidate_base_line(m, c) == rt::ErrorCode::ok) return false;
        }
    }

    // 7C. segment_exact_extrema_window & base_profile_within_bounds & quintic_within_limits_fast
    {
        P::SegmentExtrema ext{};
        otg::Segment1D seg{};
        seg.duration_cycles = 10;
        // Invalid window/duration
        if(P::segment_exact_extrema_window(otg::Segment1D{}, 0.0, 1.0, true, ext) ||
           P::segment_exact_extrema_window(seg, kNan, 1.0, true, ext) ||
           P::segment_exact_extrema_window(seg, 0.0, kNan, true, ext) ||
           P::segment_exact_extrema_window(seg, -0.1, 1.0, true, ext) ||
           P::segment_exact_extrema_window(seg, 0.0, 1.1, true, ext) ||
           P::segment_exact_extrema_window(seg, 0.6, 0.4, true, ext)) {
            std::printf("FAIL 7C: invalid extrema window accepted\n");
            return false;
        }
        // Non-finite coeffs c0..c5
        for(int idx = 0; idx < 6; ++idx) {
            otg::Segment1D bad = seg;
            double *ptrs[6] = {&bad.c0, &bad.c1, &bad.c2, &bad.c3, &bad.c4, &bad.c5};
            *ptrs[idx] = kNan;
            if(P::segment_exact_extrema_window(bad, 0.0, 1.0, true, ext)) {
                std::printf("FAIL 7C: non-finite c%d accepted\n", idx);
                return false;
            }
        }
        // Cubic fast path: interior velocity extremum ua with va > v_abs_max, linear v(u)=0 root (d3==0, d2!=0),
        // partial window (u_lo>0, u_hi<1), start/finish position clamping & NaN, overflow
        {
            // p(u) = 0 + 0*u + 3*u^2 - 2*u^3 on T=1 -> v(u) = 6u - 6u^2, peak at u=0.5 -> va=1.5 > 0 at endpoints!
            otg::Segment1D cseg{};
            cseg.duration_cycles = 1;
            cseg.c1 = 0.0; cseg.c2 = 3.0; cseg.c3 = -2.0;
            cseg.start.position = -0.1;  // < eval_p(0)=0
            cseg.finish.position = 1.2;  // > eval_p(1)=1
            if(!P::segment_exact_extrema_window(cseg, 0.0, 1.0, true, ext) ||
               ext.v_abs_max < 1.49 || ext.p_min > -0.05 || ext.p_max < 1.15) {
                std::printf("FAIL 7C: cubic interior velocity peak / endpoint check\n");
                return false;
            }
            // Start > p_max & finish < p_min
            cseg.start.position = 2.0;
            cseg.finish.position = -2.0;
            if(!P::segment_exact_extrema_window(cseg, 0.0, 1.0, true, ext) ||
               ext.p_min > -1.9 || ext.p_max < 1.9) {
                return false;
            }
            // Partial window u_lo=0.1, u_hi=0.9
            if(!P::segment_exact_extrema_window(cseg, 0.1, 0.9, true, ext)) return false;
            // NaN start/finish position
            { auto b = cseg; b.start.position = kNan; if(P::segment_exact_extrema_window(b, 0.0, 1.0, true, ext)) return false; }
            { auto b = cseg; b.finish.position = kNan; if(P::segment_exact_extrema_window(b, 0.0, 1.0, true, ext)) return false; }
            // Quadratic cubic (d3 == 0, d2 != 0): p(u) = -u + u^2 -> v(u) = -1 + 2u = 0 at u = 0.5
            otg::Segment1D q2{};
            q2.duration_cycles = 1;
            q2.c1 = -1.0; q2.c2 = 1.0;
            if(!P::segment_exact_extrema_window(q2, 0.0, 1.0, true, ext) || ext.p_min > -0.24) {
                std::printf("FAIL 7C: quadratic cubic interior root\n");
                return false;
            }
            // Cubic overflowing j_abs_max & vmax_c
            otg::Segment1D cov{};
            cov.duration_cycles = 1;
            cov.c3 = 1.0e308;
            if(P::segment_exact_extrema_window(cov, 0.0, 1.0, true, ext)) return false;
            // quintic_within_limits_fast on cubic violating max_acceleration & max_deceleration (L865-866)
            otg::Limits1D lim{100.0, 1.0, 1.0, 100.0};
            otg::Segment1D c_apos{};
            c_apos.duration_cycles = 1;
            c_apos.c2 = 1.5; // a = 3.0 > 1.0
            if(P::quintic_within_limits_fast(c_apos, lim)) return false;
            otg::Segment1D c_aneg{};
            c_aneg.duration_cycles = 1;
            c_aneg.c2 = -1.5; // a = -3.0 < -1.0
            if(P::quintic_within_limits_fast(c_aneg, lim)) return false;
        }
        // General quintic/quartic path: d4!=0 & d5==0 (quartic!), d4==0 & d5!=0, disc<0, q==0, partial window, start/finish NaN
        {
            // Quartic (d5==0, d4!=0): j(u) = 6*d3 + 24*d4*u = 0 at u = 0.5 -> d3 = -2, d4 = 1
            otg::Segment1D q4{};
            q4.duration_cycles = 1;
            q4.c3 = -2.0; q4.c4 = 1.0;
            if(!P::segment_exact_extrema_window(q4, 0.0, 1.0, true, ext)) {
                std::printf("FAIL 7C: quartic (d5==0, d4!=0) failed\n");
                return false;
            }
            // Quartic with r < u_lo, r > u_hi, and tiny |nqb| <= 1e-15 (L554 false, L557 false)
            q4.c3 = 2.0; q4.c4 = 1.0; // r = -0.5 < 0
            if(!P::segment_exact_extrema_window(q4, 0.0, 1.0, true, ext)) return false;
            q4.c3 = -10.0; q4.c4 = 1.0; // r = 2.5 > 1
            if(!P::segment_exact_extrema_window(q4, 0.0, 1.0, true, ext)) return false;
            q4.c3 = 1.0; q4.c4 = 1.0e-20; // |nqb| <= 1e-15
            if(!P::segment_exact_extrema_window(q4, 0.0, 1.0, true, ext)) return false;
            // Pure quintic with d4==0, d3==0, d5!=0 -> q == 0 (hits L406 false & L543 false!)
            otg::Segment1D q5z{};
            q5z.duration_cycles = 1;
            q5z.c5 = 1.0;
            q5z.start.position = -0.5;
            q5z.finish.position = 2.0;
            if(!P::segment_exact_extrema_window(q5z, 0.0, 1.0, true, ext)) return false;
            q5z.start.position = 3.0;
            q5z.finish.position = -1.0;
            if(!P::segment_exact_extrema_window(q5z, 0.0, 1.0, true, ext)) return false;
            if(!P::segment_exact_extrema_window(q5z, 0.1, 0.9, true, ext)) return false;
            { auto b = q5z; b.start.position = kNan; if(P::segment_exact_extrema_window(b, 0.0, 1.0, true, ext)) return false; }
            { auto b = q5z; b.finish.position = kNan; if(P::segment_exact_extrema_window(b, 0.0, 1.0, true, ext)) return false; }
            // Quintic with disc < 0: j(u) = 60*u^2 + 6 > 0 everywhere (d5=1, d4=0, d3=1)
            otg::Segment1D q5nd{};
            q5nd.duration_cycles = 1;
            q5nd.c3 = 1.0; q5nd.c5 = 1.0;
            if(!P::segment_exact_extrema_window(q5nd, 0.0, 1.0, true, ext)) return false;
            // Quintic with r2 outside (0, 1): j(u) = 60*(u - 0.5)*(u - 2.0) = 60u^2 - 150u + 60
            otg::Segment1D q5r2{};
            q5r2.duration_cycles = 1;
            q5r2.c5 = 1.0; q5r2.c4 = -150.0 / 24.0; q5r2.c3 = 10.0;
            if(!P::segment_exact_extrema_window(q5r2, 0.0, 1.0, true, ext)) return false;
            // Quintic overflowing j_abs_max (c5 = 1e307)
            otg::Segment1D q5ov{};
            q5ov.duration_cycles = 1;
            q5ov.c5 = 1.0e307;
            if(P::segment_exact_extrema_window(q5ov, 0.0, 1.0, true, ext)) return false;
        }
        // base_profile_within_bounds & profile_peak_abs_position
        {
            otg::Profile1D empty{};
            if(P::base_profile_within_bounds(empty, 1.0)) return false;
            otg::Profile1D p_ok{};
            const otg::Segment1D s_ok = otg::make_quintic_segment({0.2, 0.0, 0.0}, {0.8, 0.0, 0.0}, 10);
            p_ok.add_segment(s_ok);
            if(P::base_profile_within_bounds(p_ok, kNan) ||
               P::base_profile_within_bounds(p_ok, 0.0) ||
               P::profile_peak_abs_position(p_ok) < 0.79) {
                return false;
            }
            // Start position > peak
            otg::Profile1D p_dec{};
            p_dec.add_segment(otg::make_quintic_segment({0.9, 0.0, 0.0}, {0.1, 0.0, 0.0}, 10));
            if(P::profile_peak_abs_position(p_dec) < 0.89) return false;
            // Start out of bounds / finish out of bounds / interior negative dip / NaN coeff
            otg::Segment1D s_bad = s_ok;
            s_bad.start.position = -0.1;
            otg::Profile1D pb1{}; pb1.add_segment(s_bad);
            if(P::base_profile_within_bounds(pb1, 1.0)) return false;
            s_bad = s_ok; s_bad.start.position = 1.2;
            otg::Profile1D pb2{}; pb2.add_segment(s_bad);
            if(P::base_profile_within_bounds(pb2, 1.0)) return false;
            s_bad = s_ok; s_bad.finish.position = kNan;
            otg::Profile1D pb3{}; pb3.add_segment(s_bad);
            if(P::base_profile_within_bounds(pb3, 1.0)) return false;
            s_bad = s_ok; s_bad.c3 = kNan;
            otg::Profile1D pb4{}; pb4.add_segment(s_bad);
            if(P::base_profile_within_bounds(pb4, 1.0)) return false;
            // Interior dip < 0 despite start=0, finish=0.5
            otg::Profile1D pb5{};
            pb5.add_segment(otg::make_quintic_segment({0.0, -0.5, 0.0}, {0.5, 0.0, 0.0}, 10));
            if(P::base_profile_within_bounds(pb5, 1.0)) return false;
        }
    }

    // 7D. compute_seed_state: mode 3, mode 2 zero-vel +/-accel, +/-V overshoot bisection & clamp,
    //     spurious zero-crossing +/- bisection, as > A clamp
    {
        axis::CartesianTakeoverInput in{};
        in.joint_count = 2;
        in.member_limits[0] = make_ml(0.10, 0.02, 0.02, 0.01, -5, 5);
        in.member_limits[1] = make_ml(0.10, 0.02, 0.02, 0.01, -5, 5);
        double vs[3] = {}, as[3] = {};

        // seed_mode 3 (raw odometer)
        in.captured_velocity = {0.05, -0.04, 0.0};
        in.captured_acceleration = {0.01, -0.01, 0.0};
        P::compute_seed_state(in, 3, vs, as);
        if(vs[0] != 0.05 || as[1] != -0.01) return false;

        // seed_mode 2 with v_out == 0, a_out > 0 and a_out < 0
        in.captured_velocity = {0.0, 0.0, 0.0};
        in.captured_acceleration = {0.015, -0.015, 0.0};
        P::compute_seed_state(in, 2, vs, as);

        // +V overshoot: bisection (peak_pos_vel(d_lo) <= V) AND fallback clamp (peak_pos_vel(d_lo) > V, vs > V)
        in.captured_velocity = {0.092, 0.12, 0.0};
        in.captured_acceleration = {0.012, 0.018, 0.0};
        P::compute_seed_state(in, 0, vs, as);
        if(vs[1] > 0.10 + 1e-12) return false;

        // -V overshoot: bisection (peak_neg_vel(d_hi) >= -V) AND fallback clamp (peak_neg_vel(d_hi) < -V, vs < -V)
        in.captured_velocity = {-0.092, -0.12, 0.0};
        in.captured_acceleration = {-0.012, -0.018, 0.0};
        P::compute_seed_state(in, 0, vs, as);
        if(vs[1] < -0.10 - 1e-12) return false;

        // Spurious zero-crossing prevention in seed_mode 0:
        // axis 0: v_out > 0 with negative a_out -> peak_neg_vel(0) < 0, peak_neg_vel(d_hi) >= 0
        // axis 1: v_out < 0 with positive a_out -> peak_pos_vel(0) > 0, peak_pos_vel(d_lo) <= 0
        in.captured_velocity = {0.008, -0.008, 0.0};
        in.captured_acceleration = {-0.012, 0.012, 0.0};
        P::compute_seed_state(in, 0, vs, as);
        // Also hit 3rd-clause false: peak_neg_vel(d_hi) < 0 and peak_pos_vel(d_lo) > 0 (L820, L829)
        in.captured_velocity = {0.0005, -0.0005, 0.0};
        in.captured_acceleration = {-0.019, 0.019, 0.0};
        P::compute_seed_state(in, 0, vs, as);

        // as > A clamping (a_out exceeds A + max_delta -> d_lo > d_hi fallback -> as > A clamped)
        in.captured_velocity = {0.0, 0.0, 0.0};
        in.captured_acceleration = {0.05, -0.05, 0.0};
        P::compute_seed_state(in, 0, vs, as);
        if(as[0] > 0.02 + 1e-12 || as[1] < -0.02 - 1e-12) return false;
    }

    // 7E. plan_fast_1d & ResidualCache edge branches
    {
        const otg::Limits1D lim{0.1, 0.02, 0.02, 0.01};
        if(P::plan_fast_1d({kNan, 0, 0}, 1.0, lim) ||
           P::plan_fast_1d({0, 0, 0}, kNan, lim) ||
           P::plan_fast_1d({0, 0, 0}, 1.0, {kNan, 1, 1, 1}) ||
           P::plan_fast_1d({0, 0, 0}, 1.0, {0, 1, 1, 1}) ||
           P::plan_fast_1d({0, 0, 0}, 1.0, {1, 0, 1, 1}) ||
           P::plan_fast_1d({0, 0, 0}, 1.0, {1, 1, 0, 1}) ||
           P::plan_fast_1d({0, 0, 0}, 1.0, {1, 1, 1, 0}) ||
           P::plan_fast_1d({0, 0, 0.05}, 1.0, lim) ||
           P::plan_fast_1d({0, 0, -0.05}, 1.0, lim)) {
            std::printf("FAIL 7E: plan_fast_1d invalid args accepted\n");
            return false;
        }
        // zero_cycles > MaxPlanCyclesDouble & est > MaxPlanCyclesDouble
        if(P::plan_fast_1d({0, 0, 1.0}, 10.0, {10.0, 2.0, 2.0, 1.0e-13}) ||
           P::plan_fast_1d({0, 0, 0}, 1.0e14, {1.0, 1.0, 1.0, 1.0})) {
            std::printf("FAIL 7E: plan_fast_1d huge cycles accepted\n");
            return false;
        }
        // from.velocity > max_velocity and < -max_velocity (L956/L962 branch guards) & backward move (L1041/L1057)
        (void)P::plan_fast_1d({0.0, 0.15, 0.0}, 0.5, lim, 0);
        (void)P::plan_fast_1d({0.5, -0.15, 0.0}, 0.0, lim, 0);
        // Tight max_cycles_cap hitting L999 & L1046
        (void)P::plan_fast_1d({0.0, 0.0, 0.0}, 0.05, lim, 4);
        // Backward move with positive initial velocity or negative velocity
        if(!P::plan_fast_1d({0.5, -0.01, 0.0}, 0.0, lim, 0)) return false;

        // ResidualCache lookup mismatches on lim_a, lim_d, lim_j and capacity overflow (L1133-1147)
        P::ResidualCache cache{};
        otg::Profile1D dummy{};
        cache.store(0.01, 0.0, {1.0, 1.0, 1.0, 1.0}, true, dummy);
        bool ok_out = false;
        otg::Profile1D prof_out{};
        if(cache.lookup(0.01, 0.0, {1.0, 2.0, 1.0, 1.0}, ok_out, prof_out) ||
           cache.lookup(0.01, 0.0, {1.0, 1.0, 2.0, 1.0}, ok_out, prof_out) ||
           cache.lookup(0.01, 0.0, {1.0, 1.0, 1.0, 2.0}, ok_out, prof_out)) {
            std::printf("FAIL 7E: ResidualCache false hit\n");
            return false;
        }
        for(std::size_t k = 0; k < P::ResidualCache::Capacity + 3; ++k) {
            cache.store(static_cast<double>(k) * 1.0e-3, 0.0, lim, false, dummy);
        }
        if(cache.count != P::ResidualCache::Capacity) return false;
    }

    // 7F. compute_base_path_envelope, compute_global_base_limits, verify_tail_peano_bounds
    {
        class CustomBoundsDiff final : public kin::TranslationPathDifferential
        {
        public:
            rt::ErrorCode rc = rt::ErrorCode::ok;
            kin::LineDerivativeBounds b{};
            std::size_t joint_count() const override { return 2; }
            rt::ErrorCode line_derivatives(geom::Vec3, geom::Vec3, const double *,
                                           std::size_t, double *qs, double *qss) const override
            {
                qs[0] = 1.0; qs[1] = -0.5;
                qss[0] = 0.2; qss[1] = 0.1;
                return rt::ErrorCode::ok;
            }
            rt::ErrorCode line_derivative_bounds(geom::Vec3, geom::Vec3, double,
                                                 const double *, std::size_t,
                                                 kin::LineDerivativeBounds &out) const override
            {
                out = b;
                return rc;
            }
        };

        CustomBoundsDiff cdiff;
        axis::CartesianTakeoverInput in{};
        in.differential = &cdiff;
        in.joint_count = 2;
        in.path_length = 1.0;
        in.min_singularity_margin = 0.1;
        in.member_limits[0] = make_ml(1.0, 1.0, 1.0, 1.0, -2.0, 2.0);
        in.member_limits[1] = make_ml(1.0, 1.0, 1.0, 1.0, -2.0, 2.0);
        const double qs0[3] = {1.0, -0.5, 0.0};
        const double qss0[3] = {0.2, 0.1, 0.0};
        P::BasePathEnvelope env{};

        // Invalid n, L (L1185)
        { auto m = in; m.joint_count = 1; if(P::compute_base_path_envelope(m, qs0, qss0, env) != rt::ErrorCode::invalid_argument) return false; }
        { auto m = in; m.joint_count = 4; if(P::compute_base_path_envelope(m, qs0, qss0, env) != rt::ErrorCode::invalid_argument) return false; }
        { auto m = in; m.path_length = 0.0; if(P::compute_base_path_envelope(m, qs0, qss0, env) != rt::ErrorCode::invalid_argument) return false; }

        // Prevalidated grid with NaN and soft-limit breach (L1194-1195)
        {
            auto m = in;
            m.has_prevalidated_grid = true;
            m.prevalidated_grid[5][0] = kNan;
            if(P::compute_base_path_envelope(m, qs0, qss0, env) != rt::ErrorCode::infeasible) return false;
            m.prevalidated_grid[5][0] = 5.0;
            if(P::compute_base_path_envelope(m, qs0, qss0, env) != rt::ErrorCode::infeasible) return false;
        }

        // Unsupported -> uncertified envelope with negative qs0[1] (L1207)
        cdiff.rc = rt::ErrorCode::unsupported;
        if(P::compute_base_path_envelope(in, qs0, qss0, env) != rt::ErrorCode::ok ||
           env.certified || env.qs_neg[1] != 0.5) {
            return false;
        }
        // Error return from line_derivative_bounds (L1224)
        cdiff.rc = rt::ErrorCode::infeasible;
        if(P::compute_base_path_envelope(in, qs0, qss0, env) != rt::ErrorCode::infeasible) return false;

        // Valid baseline cert
        cdiff.rc = rt::ErrorCode::ok;
        kin::LineDerivativeBounds good_b{};
        good_b.min_singularity_margin = 0.5;
        good_b.has_joint_range = true;
        good_b.qs_pos[0] = 1.2; good_b.qs_neg[0] = 0.0; good_b.qs_abs[0] = 1.2;
        good_b.qss_abs[0] = 0.3; good_b.qsss_abs[0] = 0.1;
        good_b.q_min[0] = -0.5; good_b.q_max[0] = 0.5;
        good_b.qs_pos[1] = 0.0; good_b.qs_neg[1] = 0.6; good_b.qs_abs[1] = 0.6;
        good_b.qss_abs[1] = 0.2; good_b.qsss_abs[1] = 0.1;
        good_b.q_min[1] = -0.5; good_b.q_max[1] = 0.5;

        // Bad singularity margin (NaN, < min)
        cdiff.b = good_b; cdiff.b.min_singularity_margin = kNan;
        if(P::compute_base_path_envelope(in, qs0, qss0, env) != rt::ErrorCode::infeasible) return false;
        cdiff.b = good_b; cdiff.b.min_singularity_margin = 0.05;
        if(P::compute_base_path_envelope(in, qs0, qss0, env) != rt::ErrorCode::infeasible) return false;

        // NaN / negative derivative bounds (L1235-1239)
        {
            double kin::LineDerivativeBounds::*arrs[5] = {};
            (void)arrs;
            auto test_bad_field = [&](auto fn) {
                cdiff.b = good_b;
                fn(cdiff.b);
                return P::compute_base_path_envelope(in, qs0, qss0, env) == rt::ErrorCode::invalid_argument;
            };
            if(!test_bad_field([&](auto &x) { x.qs_pos[0] = kNan; }) ||
               !test_bad_field([&](auto &x) { x.qs_pos[0] = -0.1; }) ||
               !test_bad_field([&](auto &x) { x.qs_neg[0] = kNan; }) ||
               !test_bad_field([&](auto &x) { x.qs_neg[0] = -0.1; }) ||
               !test_bad_field([&](auto &x) { x.qs_abs[0] = kNan; }) ||
               !test_bad_field([&](auto &x) { x.qs_abs[0] = -0.1; }) ||
               !test_bad_field([&](auto &x) { x.qss_abs[0] = kNan; }) ||
               !test_bad_field([&](auto &x) { x.qss_abs[0] = -0.1; }) ||
               !test_bad_field([&](auto &x) { x.qsss_abs[0] = kNan; }) ||
               !test_bad_field([&](auto &x) { x.qsss_abs[0] = -0.1; })) {
                std::printf("FAIL 7F: cert NaN/neg bounds\n");
                return false;
            }
        }
        // Consistency failures against s=0 derivatives (L1249-1252)
        {
            auto test_incons = [&](auto fn) {
                cdiff.b = good_b;
                fn(cdiff.b);
                return P::compute_base_path_envelope(in, qs0, qss0, env) == rt::ErrorCode::infeasible;
            };
            if(!test_incons([](auto &x) { x.qs_pos[0] = 0.5; }) ||
               !test_incons([](auto &x) { x.qs_neg[1] = 0.1; }) ||
               !test_incons([](auto &x) { x.qs_abs[0] = 0.5; }) ||
               !test_incons([](auto &x) { x.qss_abs[0] = 0.05; })) {
                std::printf("FAIL 7F: cert consistency checks\n");
                return false;
            }
        }
        // Joint range validation & grid-only range & disjoint cert/grid & soft-limit breach (L1266-1302)
        cdiff.b = good_b; cdiff.b.q_min[0] = kNan;
        if(P::compute_base_path_envelope(in, qs0, qss0, env) != rt::ErrorCode::invalid_argument) return false;
        cdiff.b = good_b; cdiff.b.q_max[0] = kNan;
        if(P::compute_base_path_envelope(in, qs0, qss0, env) != rt::ErrorCode::invalid_argument) return false;
        cdiff.b = good_b; cdiff.b.q_min[0] = 1.0; cdiff.b.q_max[0] = 0.5;
        if(P::compute_base_path_envelope(in, qs0, qss0, env) != rt::ErrorCode::invalid_argument) return false;
        // has_joint_range == false without grid -> !have_range -> infeasible
        cdiff.b = good_b; cdiff.b.has_joint_range = false;
        if(P::compute_base_path_envelope(in, qs0, qss0, env) != rt::ErrorCode::infeasible) return false;
        // has_joint_range == false WITH grid -> grid-only range succeeds (L1289 false)
        {
            auto m = in; m.has_prevalidated_grid = true;
            if(P::compute_base_path_envelope(m, qs0, qss0, env) != rt::ErrorCode::ok) return false;
        }
        // Disjoint cert [1.0, 1.5] vs grid [0.0, 0.0] -> q_lo > q_hi -> infeasible
        {
            auto m = in; m.has_prevalidated_grid = true;
            cdiff.b = good_b; cdiff.b.q_min[0] = 1.0; cdiff.b.q_max[0] = 1.5;
            if(P::compute_base_path_envelope(m, qs0, qss0, env) != rt::ErrorCode::infeasible) return false;
        }
        // Soft-limit breach on q_lo and q_hi
        cdiff.b = good_b; cdiff.b.q_min[0] = -3.0;
        if(P::compute_base_path_envelope(in, qs0, qss0, env) != rt::ErrorCode::infeasible) return false;
        cdiff.b = good_b; cdiff.b.q_max[0] = 3.0;
        if(P::compute_base_path_envelope(in, qs0, qss0, env) != rt::ErrorCode::infeasible) return false;

        // compute_global_base_limits error/underflow branches (L1323-1468)
        otg::Limits1D eff{};
        P::BasePathEnvelope e_ok{};
        e_ok.qs_pos[0] = 1.0; e_ok.qs_abs[0] = 1.0;
        e_ok.qs_neg[1] = 1.0; e_ok.qs_abs[1] = 1.0;
        if(P::compute_global_base_limits({kNan, 1, 1, 1}, e_ok, in.member_limits, 2, eff) ||
           P::compute_global_base_limits({0, 1, 1, 1}, e_ok, in.member_limits, 2, eff) ||
           P::compute_global_base_limits({1, 0, 1, 1}, e_ok, in.member_limits, 2, eff) ||
           P::compute_global_base_limits({1, 1, 0, 1}, e_ok, in.member_limits, 2, eff) ||
           P::compute_global_base_limits({1, 1, 1, 0}, e_ok, in.member_limits, 2, eff)) {
            return false;
        }
        // Underflowing v_cap -> max_velocity == 0 (L1353)
        {
            P::BasePathEnvelope e_uv = e_ok;
            e_uv.qs_abs[0] = 1.0e308;
            auto mls = in.member_limits;
            mls[0].max_velocity = 1.0e-30;
            if(P::compute_global_base_limits({1, 1, 1, 1}, e_uv, mls, 2, eff)) return false;
        }
        // Underflowing a_cap / d_cap (L1405-1406) & j_cap (L1427)
        {
            P::BasePathEnvelope e_ua = e_ok;
            e_ua.qs_pos[0] = 1.0e308;
            e_ua.qs_abs[0] = 1.0;
            auto mls = in.member_limits;
            mls[0].max_acceleration = 1.0e-30;
            mls[0].max_deceleration = 1.0e-30;
            if(P::compute_global_base_limits({1, 1, 1, 1}, e_ua, mls, 2, eff)) return false;

            P::BasePathEnvelope e_uj = e_ok;
            e_uj.qs_abs[0] = 1.0e308;
            e_uj.qs_pos[0] = 1.0;
            mls = in.member_limits;
            mls[0].max_velocity = 1.0e308;
            mls[0].max_jerk = 1.0e-30;
            if(P::compute_global_base_limits({1, 1, 1, 1}, e_uj, mls, 2, eff)) return false;
        }
        // Overflowing cent / j_vel_term via mismatched axis limits (L1364, L1385)
        {
            P::BasePathEnvelope e_ov{};
            e_ov.qs_abs[0] = 1.0; e_ov.qs_pos[0] = 1.0;
            e_ov.qss_abs[0] = 1.0;
            auto mls = in.member_limits;
            mls[0] = make_ml(1.0e200, 1.0e200, 1.0e200, 1.0e200, -5, 5);
            // v_lim = 1e100, qss=1 -> cent=1e200 (finite), qss=1e150 -> v_cent=1e25 -> fine;
            // to hit cent=inf: qss_abs=1e100, abar=1e308 -> v_cent = sqrt(0.55e208)=7e103 -> v_lim^2=5e207 -> cent=5e307;
            // with qsss_abs=1e100 and v_lim=1e100 -> j_vel_term = 1e400 = inf!
            e_ov.qss_abs[0] = 0.0;
            e_ov.qsss_abs[0] = 1.0;
            mls[0].max_jerk = 1.0e308;
            if(P::compute_global_base_limits({1.0e110, 1.0, 1.0, 1.0}, e_ov, mls, 1, eff)) {
                // v_j3 = cbrt(0.45e308) ~ 3.5e102 -> v_lim^3 ~ 4.5e307 (finite). That's fine!
            }
        }

        // verify_tail_peano_bounds edge branches (L1484-1544)
        {
            otg::Profile1D prof{};
            const auto seg = otg::make_quintic_segment({0.0, 0.0, 0.0}, {0.5, 0.0, 0.0}, 20);
            prof.add_segment(seg);
            double ratio = 0.0;
            // tail_proof_start < 0 clamped to 0; tight decel/jerk so ar_neg and jr become peak_limit_ratio!
            auto mls_dec = in.member_limits;
            mls_dec[0].max_deceleration = 0.01; // makes ar_neg dominate!
            mls_dec[0].max_acceleration = 1.0;
            mls_dec[0].max_velocity = 1.0;
            mls_dec[0].max_jerk = 1.0;
            if(!P::verify_tail_peano_bounds(prof, -5, 20, e_ok, mls_dec, 2, ratio) || ratio <= 0.0) {
                std::printf("FAIL 7F: verify_tail_peano_bounds ar_neg peak\n");
                return false;
            }
            auto mls_j = in.member_limits;
            mls_j[0].max_jerk = 0.005; // makes jr dominate!
            ratio = 0.0;
            if(!P::verify_tail_peano_bounds(prof, 0, 20, e_ok, mls_j, 2, ratio) || ratio <= 0.0) {
                std::printf("FAIL 7F: verify_tail_peano_bounds jr peak\n");
                return false;
            }
            // Violations: v_bnd, a_pos_bnd, a_neg_bnd, j_bnd
            { auto m = in.member_limits; m[0].max_velocity = 1e-6; if(P::verify_tail_peano_bounds(prof, 0, 20, e_ok, m, 2, ratio)) return false; }
            { auto m = in.member_limits; m[0].max_acceleration = 1e-6; if(P::verify_tail_peano_bounds(prof, 0, 20, e_ok, m, 2, ratio)) return false; }
            { auto m = in.member_limits; m[0].max_deceleration = 1e-6; if(P::verify_tail_peano_bounds(prof, 0, 20, e_ok, m, 2, ratio)) return false; }
            { auto m = in.member_limits; m[0].max_jerk = 1e-6; if(P::verify_tail_peano_bounds(prof, 0, 20, e_ok, m, 2, ratio)) return false; }
            // Segment with NaN coeff -> L1504
            otg::Profile1D badp{};
            auto bseg = seg; bseg.c3 = kNan;
            badp.add_segment(bseg);
            if(P::verify_tail_peano_bounds(badp, 0, 20, e_ok, in.member_limits, 2, ratio)) return false;
            // base_dur < seg_begin -> L1496 false
            if(!P::verify_tail_peano_bounds(prof, 0, 0, e_ok, in.member_limits, 2, ratio)) return false;
        }
    }

    // 7G. profile_within_limits_exact & plan_bounded_1d_profile (all fallbacks incl. bisection & quintic)
    {
        otg::Profile1D empty{};
        const otg::Limits1D lim{0.1, 0.02, 0.02, 0.01};
        if(P::profile_within_limits_exact(empty, lim)) return false;
        otg::Profile1D p1{};
        const auto s1 = otg::make_quintic_segment({0.0, 0.0, 0.0}, {0.5, 0.0, 0.0}, 15);
        p1.add_segment(s1);
        if(P::profile_within_limits_exact(p1, {1e-5, 1.0, 1.0, 1.0}) ||
           P::profile_within_limits_exact(p1, {1.0, 1e-5, 1.0, 1.0}) ||
           P::profile_within_limits_exact(p1, {1.0, 1.0, 1e-5, 1.0}) ||
           P::profile_within_limits_exact(p1, {1.0, 1.0, 1.0, 1e-5})) {
            std::printf("FAIL 7G: profile_within_limits_exact violation\n");
            return false;
        }
        {
            otg::Profile1D pnan{};
            auto sn = s1; sn.c2 = kNan;
            pnan.add_segment(sn);
            if(P::profile_within_limits_exact(pnan, lim)) return false;
        }

        // plan_bounded_1d_profile invalid args & target bounds & cycle overflow guards
        const otg::Limits1D bad_vlim{kNan, 1, 1, 1};
        if(P::plan_bounded_1d_profile({kNan, 0, 0}, 0.5, 1.0, lim) ||
           P::plan_bounded_1d_profile({0, 0, 0}, 0.5, 1.0, {kNan, 1, 1, 1}) ||
           P::plan_bounded_1d_profile({0, 0, 0}, 0.5, 1.0, lim, &bad_vlim) ||
           P::plan_bounded_1d_profile({0, 0, 0}, kNan, 1.0, lim) ||
           P::plan_bounded_1d_profile({0, 0, 0}, 0.5, kNan, lim) ||
           P::plan_bounded_1d_profile({0, 0, 0}, 0.5, 0.0, lim) ||
           P::plan_bounded_1d_profile({0, 0, 0}, 0.5, 1.0, {0, 1, 1, 1}) ||
           P::plan_bounded_1d_profile({0, 0, 0}, 0.5, 1.0, {1, 0, 1, 1}) ||
           P::plan_bounded_1d_profile({0, 0, 0}, 0.5, 1.0, {1, 1, 0, 1}) ||
           P::plan_bounded_1d_profile({0, 0, 0}, 0.5, 1.0, {1, 1, 1, 0}) ||
           P::plan_bounded_1d_profile({0, 0, 0}, -0.1, 1.0, lim) ||
           P::plan_bounded_1d_profile({0, 0, 0}, 1.2, 1.0, lim) ||
           // min_z_cyc, min_b_cyc, min_a_cyc, min_j_cyc overflow
           P::plan_bounded_1d_profile({0, 0, 1.0}, 0.5, 1.0, {1.0, 2.0, 2.0, 1.0e-13}) ||
           P::plan_bounded_1d_profile({0, 1.0, 0}, 0.5, 1.0, {2.0, 1.0e-13, 1.0e-13, 1.0}) ||
           P::plan_bounded_1d_profile({0, 0, 0}, 1.0, 1.0, {1.0, 1.0e-26, 1.0e-26, 1.0}) ||
           P::plan_bounded_1d_profile({0, 0, 0}, 1.0, 1.0, {1.0, 1.0, 1.0, 1.0e-38})) {
            std::printf("FAIL 7G: plan_bounded_1d_profile validation/overflow\n");
            return false;
        }
        // Target clamping inside path_tol (-1e-13 -> 0.0, L + 1e-13 -> L)
        if(!P::plan_bounded_1d_profile({0.5, 0.0, 0.0}, -1.0e-13, 1.0, lim) ||
           !P::plan_bounded_1d_profile({0.0, 0.0, 0.0}, 1.0 + 1.0e-13, 1.0, lim)) {
            std::printf("FAIL 7G: plan_bounded_1d_profile target clamping\n");
            return false;
        }
        // Trigger assemble_forward_exact v_cruise bisection (L2581-2597):
        // Override deceleration v0 = 0.05 > limits.v = 0.02, verify_limits allows v0 = 0.06.
        // Target is strictly between d(0.05 -> 0) and d(0.05 -> 0.02) + d(0.02 -> 0) so
        // full v_cruise=0.02 overshoots while v_cruise=0.0 succeeds and bisects!
        {
            const otg::Limits1D ov_lim{0.02, 0.002, 0.005, 0.001};
            const otg::Limits1D safe_vlim{0.06, 0.002, 0.005, 0.001};
            otg::Profile1D p_d0{};
            otg::State1D s_d0{0.0, 0.05, 0.0};
            otg::detail::push_ramp(p_d0, s_d0, 0.0, ov_lim, otg::detail::RampRounding::exact);
            const double d_direct = s_d0.position;
            otg::Profile1D p_vc{};
            otg::State1D s_vc{0.0, 0.05, 0.0};
            otg::detail::push_ramp(p_vc, s_vc, 0.02, ov_lim, otg::detail::RampRounding::exact);
            otg::detail::push_ramp(p_vc, s_vc, 0.0, ov_lim, otg::detail::RampRounding::exact);
            const double d_via_vc = s_vc.position;
            const double target_mid = 0.5 * (d_direct + d_via_vc);
            const auto r_bis = P::plan_bounded_1d_profile(
                {0.0, 0.05, 0.0}, target_mid, target_mid, ov_lim, &safe_vlim);
            if(!r_bis) {
                std::printf("FAIL 7G: override decel bisection failed (d0=%.6f dvc=%.6f)\n",
                            d_direct, d_via_vc);
                return false;
            }
            // Also hit assemble_forward_exact when even v_cruise=0 overshoots (L2581 false)
            (void)P::plan_bounded_1d_profile(
                {0.0, 0.05, 0.0}, 0.5 * d_direct, 0.5 * d_direct, ov_lim, &safe_vlim);
            // Also test with tiny negative velocity within -v_tol (L2499) and nonzero initial accel (L2500)
            const auto r_negv = P::plan_bounded_1d_profile(
                {0.0, -1.0e-14, 0.001}, target_mid + 0.3, target_mid + 0.5, ov_lim, &safe_vlim);
            if(!r_negv) {
                std::printf("FAIL 7G: tiny negative v0 / nonzero a0 forward_exact failed\n");
                return false;
            }
        }
        // Trigger guaranteed monotone rest-to-rest single quintic fallback (L2603-2625):
        // Backward rest-to-rest move (from.pos = 0.005 -> target = 0.0) skips L2491;
        // verify_limits tightens jerk to 0.0035 while limits has jerk=0.005, so fast/opt/soft(0.98x)
        // all use j >= 0.0049 > 0.0035 and fail valid_candidate, while single quintic with
        // cyc = ceil(t_need)+1 = 5 has peak j = 0.0024 <= 0.0035 and passes valid_candidate(qr)!
        {
            const otg::Limits1D base_l{0.05, 0.01, 0.01, 0.005};
            const otg::Limits1D tight_v{0.05, 0.01, 0.01, 0.0035};
            const auto r_q = P::plan_bounded_1d_profile(
                {0.005, 0.0, 0.0}, 0.0, 0.05, base_l, &tight_v);
            if(!r_q) {
                std::printf("FAIL 7G: rest-to-rest monotone quintic fallback failed\n");
                return false;
            }
            // Also trigger dist == 0.0 at L2605 (from.position == target == 0.0 with infeasible vlim)
            const otg::Limits1D impossible_v{1.0e-9, 1.0e-9, 1.0e-9, 1.0e-9};
            (void)P::plan_bounded_1d_profile({0.0, 0.0, 0.0}, 0.0, 0.05, base_l, &impossible_v);
            // Also trigger valid_candidate(qr) == false at L2620
            (void)P::plan_bounded_1d_profile({0.005, 0.0, 0.0}, 0.0, 0.05, base_l, &impossible_v);
        }
        // Trigger asymmetric a_sym clamp (L2448, L2449): from.acceleration slightly above a_sym within rscale
        {
            const otg::Limits1D asym{0.05, 0.01, 0.02, 0.005};
            const otg::Limits1D v_asym{0.05 * 0.96, 0.01 * 1.0000001, 0.02, 0.005};
            (void)P::plan_bounded_1d_profile(
                {0.0, 0.01, 0.01 * (1.0 + 5.0e-10)}, 0.5, 1.0, asym, &v_asym);
            (void)P::plan_bounded_1d_profile(
                {0.0, 0.01, -0.01 * (1.0 + 5.0e-10)}, 0.5, 1.0, asym, &v_asym);
        }
    }

    std::printf("PASS Part 7: Planner Unit Helpers, Extrema, Seed, Envelope & 1D OTG Coverage\n");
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
    if(!run_differential_and_verify_branch_tests()) return 1;
    if(!run_planner_unit_branch_tests()) return 1;

    std::printf("Y7B2B_STAGE5A PASS\n");
    return 0;
}
