// Math-Max Step 5 (Y7b2b) Stage-5B Production Integration Tests:
//   1. Companion binding lifecycle, stale auto-clear, TCP tube limit atomicity (D02/D04/D14)
//   2. Legacy unbound plugin invariance (zero behavior change)
//   3. Strict submit call-budget audit & strictly 1 inverse()/cycle runtime invariant (D07/D10)
//   4. Gantry (2D/3D) & SCARA (2R/2R+Z, +/- elbow) C^2 boundary continuity,
//      submit<->run match <= 1e-14, TCP tube readback accuracy <= 1e-12,
//      joint-LINE/joint-circular -> Cartesian-LINE cross-domain takeover (D03/D09/S4 #5)
//   5. Mid-connector re-entry (Cartesian->Cartesian->Cartesian, Cartesian->joint LINE/circ, D12)
//   6. Dedicated Cartesian connector GroupStop (feasible & infeasible freeze),
//      GroupInterrupt / GroupSetOverride / blend unsupported gates (D11)
//   7. Fail-closed rest-start fallback & scope exclusions (ARC, dynamic PCS, tight tube/wall)

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <vector>

#include "axis/cartesian_takeover_planner.h"
#include "axis/group.h"
#include "axis/state.h"
#include "kin/differential.h"
#include "kin/gantry.h"
#include "kin/pose.h"
#include "kin/scara.h"

using namespace plcopen::core;

namespace
{

constexpr double kPi = 3.14159265358979323846;

bool near(double a, double b, double tol)
{
    return std::fabs(a - b) <= tol;
}

int fail(const char *msg)
{
    std::printf("FAIL y7b2b_stage5b: %s\n", msg);
    return 1;
}

class CountingKinematics final : public kin::Kinematics
{
public:
    explicit CountingKinematics(const kin::Kinematics &inner) : inner_(inner) {}

    std::size_t joint_count() const override { return inner_.joint_count(); }
    std::size_t cartesian_count() const override { return inner_.cartesian_count(); }

    rt::ErrorCode forward(const double *joints, std::size_t joint_count,
                          geom::Vec3 &cartesian) const override
    {
        ++forward_calls;
        return inner_.forward(joints, joint_count, cartesian);
    }

    rt::ErrorCode inverse(geom::Vec3 cartesian, const double *seed_joints,
                          std::size_t joint_count, double *joints_out) const override
    {
        ++inverse_calls;
        return inner_.inverse(cartesian, seed_joints, joint_count, joints_out);
    }

    double singularity_margin(const double *joints, std::size_t joint_count) const override
    {
        return inner_.singularity_margin(joints, joint_count);
    }

    void reset_counts() const
    {
        forward_calls = 0;
        inverse_calls = 0;
    }

    mutable std::size_t forward_calls = 0;
    mutable std::size_t inverse_calls = 0;

private:
    const kin::Kinematics &inner_;
};

class CountingDifferential final : public kin::TranslationPathDifferential
{
public:
    explicit CountingDifferential(const kin::TranslationPathDifferential &inner)
        : inner_(inner)
    {
    }

    std::size_t joint_count() const override { return inner_.joint_count(); }

    rt::ErrorCode line_derivatives(geom::Vec3 plugin_point,
                                   geom::Vec3 unit_direction,
                                   const double *base_joints,
                                   std::size_t joint_count,
                                   double *q_s_out,
                                   double *q_ss_out) const override
    {
        ++diff_calls;
        return inner_.line_derivatives(
            plugin_point, unit_direction, base_joints, joint_count, q_s_out, q_ss_out);
    }

    rt::ErrorCode line_derivative_bounds(geom::Vec3 plugin_point,
                                         geom::Vec3 unit_direction,
                                         double path_length,
                                         const double *start_joints,
                                         std::size_t joint_count,
                                         kin::LineDerivativeBounds &bounds_out) const override
    {
        return inner_.line_derivative_bounds(
            plugin_point, unit_direction, path_length, start_joints, joint_count, bounds_out);
    }

    rt::ErrorCode forward_velocity(const double *joints,
                                   const double *joint_velocities,
                                   std::size_t joint_count,
                                   geom::Vec3 &linear_velocity_out) const override
    {
        return inner_.forward_velocity(joints, joint_velocities, joint_count, linear_velocity_out);
    }

    void reset_counts() const { diff_calls = 0; }

    mutable std::size_t diff_calls = 0;

private:
    const kin::TranslationPathDifferential &inner_;
};

class DummyPoseKinematics final : public kin::PoseKinematics
{
public:
    std::size_t joint_count() const override { return 6; }
    void forward(const double *joints, kin::Pose6 &pose) const override
    {
        pose = kin::Pose6{};
        for(std::size_t i = 0; i < 3; ++i) pose.position[i] = joints[i];
    }
    rt::ErrorCode inverse(const kin::Pose6 &pose, const double *seed, double,
                          double *joints_out) const override
    {
        for(std::size_t i = 0; i < 3; ++i) joints_out[i] = pose.position[i];
        for(std::size_t i = 3; i < 6; ++i) joints_out[i] = seed[i];
        return rt::ErrorCode::ok;
    }
    double singularity_margin(const double *) const override { return 1.0; }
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

bool setup_axis(axis::AxisModel &ax, const axis::MotionLimits &ml)
{
    return ax.configure_limits(ml) == rt::ErrorCode::ok &&
           ax.set_power(true) == rt::ErrorCode::ok;
}

int run_to_standby(axis::AxisGroup &group, int limit = 20000)
{
    for(int k = 0; k < limit; ++k) {
        group.cycle();
        if(group.status() == axis::GroupStatus::errorstop) return -2;
        if(group.status() == axis::GroupStatus::standby) return k + 1;
    }
    return -1;
}

axis::GroupCommand make_cart_line(std::size_t n, double x, double y, double z,
                                  double v, double a, double d, double j,
                                  axis::BufferMode mode = axis::BufferMode::aborting)
{
    axis::GroupCommand cmd{};
    cmd.target.size = n;
    cmd.target.value[0] = x;
    cmd.target.value[1] = y;
    if(n > 2) cmd.target.value[2] = z;
    cmd.velocity = v;
    cmd.acceleration = a;
    cmd.deceleration = d;
    cmd.jerk = j;
    cmd.coord_system = axis::CoordSystem::mcs;
    cmd.interpolation_space = axis::InterpolationSpace::cartesian;
    cmd.buffer_mode = mode;
    return cmd;
}

// ============================================================================
// TEST 1: Lifecycle, Stale Auto-Clear, and TCP Tube Limit Atomicity (D02/D04)
// ============================================================================
int test_lifecycle_and_stale_clear()
{
    const double s2[2] = {1.0, 1.0};
    const double o2[2] = {0.0, 0.0};
    const double s3[3] = {1.0, 1.0, 1.0};
    const double o3[3] = {0.0, 0.0, 0.0};
    const kin::CartesianGantry g2(2, s2, o2);
    const kin::CartesianGantry g2_alt(2, s2, o2);
    const kin::CartesianGantryDifferential d2(2, s2, o2);
    const kin::CartesianGantryDifferential d3(3, s3, o3);

    axis::AxisModel a0, a1;
    a0.set_power(true);
    a1.set_power(true);
    axis::AxisGroup group;
    group.add_axis(a0);
    group.add_axis(a1);
    group.enable();

    // Default state
    if(group.translation_path_differential() != nullptr) return fail("lifecycle: initial diff non-null");
    if(!near(group.cartesian_takeover_tcp_tube_limit(), 0.05, 1e-15)) return fail("lifecycle: default tube != 0.05");
    if(group.cartesian_connector_active() || group.cartesian_connector_tcp_tube() != 0.0) {
        return fail("lifecycle: initial connector active");
    }

    // Reject binding without kinematics
    if(group.set_translation_path_differential(&d2) != rt::ErrorCode::invalid_argument ||
       group.translation_path_differential() != nullptr) {
        return fail("lifecycle: bound without kinematics");
    }
    // Bind 2D kinematics
    if(group.set_kinematics(&g2) != rt::ErrorCode::ok) return fail("lifecycle: set_kinematics");
    // Reject joint_count mismatch
    if(group.set_translation_path_differential(&d3) != rt::ErrorCode::invalid_argument ||
       group.translation_path_differential() != nullptr) {
        return fail("lifecycle: bound mismatched joint_count");
    }
    // Valid binding
    if(group.set_translation_path_differential(&d2) != rt::ErrorCode::ok ||
       group.translation_path_differential() != &d2) {
        return fail("lifecycle: valid binding failed");
    }
    // Auto-clear on set_kinematics()
    if(group.set_kinematics(&g2_alt) != rt::ErrorCode::ok ||
       group.translation_path_differential() != nullptr) {
        return fail("lifecycle: set_kinematics did not auto-clear companion");
    }
    // Auto-clear on immediate submit_kinematics()
    if(group.set_translation_path_differential(&d2) != rt::ErrorCode::ok) return fail("lifecycle: rebind 1");
    axis::KinTransformRef kref{axis::KinTransformKind::kinematics, &g2, nullptr};
    if(!group.submit_kinematics(kref, 0.0, 1.0, axis::ExecutionMode::immediately) ||
       group.translation_path_differential() != nullptr) {
        return fail("lifecycle: submit_kinematics(immediately) did not auto-clear");
    }
    // Auto-clear on queued submit_kinematics() once executed
    if(group.set_translation_path_differential(&d2) != rt::ErrorCode::ok) return fail("lifecycle: rebind 2");
    if(!group.submit_linear(make_cart_line(2, 0.2, 0.0, 0.0, 0.02, 0.004, 0.004, 0.002))) {
        return fail("lifecycle: start move for queued kin");
    }
    // Reject binding/tube limit while moving
    if(group.set_translation_path_differential(nullptr) != rt::ErrorCode::invalid_argument ||
       group.translation_path_differential() != &d2) {
        return fail("lifecycle: cleared while moving");
    }
    if(group.set_cartesian_takeover_tcp_tube_limit(0.08) != rt::ErrorCode::invalid_argument ||
       !near(group.cartesian_takeover_tcp_tube_limit(), 0.05, 1e-15)) {
        return fail("lifecycle: tube limit changed while moving");
    }
    if(!group.submit_kinematics(kref, 0.0, 1.0, axis::ExecutionMode::queued)) {
        return fail("lifecycle: submit_kinematics(queued) failed");
    }
    if(run_to_standby(group) < 0) return fail("lifecycle: queued kin did not settle");
    if(group.translation_path_differential() != nullptr) {
        return fail("lifecycle: queued submit_kinematics did not auto-clear");
    }

    // Tube limit validation atomicity
    if(group.set_cartesian_takeover_tcp_tube_limit(0.0) != rt::ErrorCode::invalid_argument ||
       group.set_cartesian_takeover_tcp_tube_limit(-0.02) != rt::ErrorCode::invalid_argument ||
       group.set_cartesian_takeover_tcp_tube_limit(std::numeric_limits<double>::quiet_NaN()) != rt::ErrorCode::invalid_argument ||
       group.set_cartesian_takeover_tcp_tube_limit(std::numeric_limits<double>::infinity()) != rt::ErrorCode::invalid_argument ||
       !near(group.cartesian_takeover_tcp_tube_limit(), 0.05, 1e-15)) {
        return fail("lifecycle: invalid tube limit not rejected atomically");
    }
    if(group.set_cartesian_takeover_tcp_tube_limit(0.03) != rt::ErrorCode::ok ||
       !near(group.cartesian_takeover_tcp_tube_limit(), 0.03, 1e-15)) {
        return fail("lifecycle: valid tube limit update failed");
    }

    // Auto-clear on member-list mutations (remove_axis / ungroup_all_axes)
    if(group.set_translation_path_differential(&d2) != rt::ErrorCode::ok) {
        return fail("lifecycle: rebind before remove_axis");
    }
    if(group.disable() != rt::ErrorCode::ok ||
       group.remove_axis(a1) != rt::ErrorCode::ok ||
       group.translation_path_differential() != nullptr) {
        return fail("lifecycle: remove_axis did not auto-clear companion");
    }
    if(group.add_axis(a1) != rt::ErrorCode::ok ||
       group.enable() != rt::ErrorCode::ok ||
       group.set_translation_path_differential(&d2) != rt::ErrorCode::ok) {
        return fail("lifecycle: rebind before ungroup");
    }
    if(group.ungroup_all_axes() != rt::ErrorCode::ok ||
       group.translation_path_differential() != nullptr) {
        return fail("lifecycle: ungroup_all_axes did not auto-clear companion");
    }

    // Pose kinematics rejects companion binding
    {
        axis::AxisModel paxes[6];
        axis::AxisGroup pgroup;
        for(auto &ax : paxes) {
            ax.set_power(true);
            pgroup.add_axis(ax);
        }
        pgroup.enable();
        const DummyPoseKinematics pkin;
        if(pgroup.set_pose_kinematics(&pkin, 0.0, 2.0) != rt::ErrorCode::ok) {
            return fail("lifecycle: set_pose_kinematics");
        }
        if(pgroup.set_translation_path_differential(&d2) != rt::ErrorCode::invalid_argument) {
            return fail("lifecycle: bound companion on pose group");
        }
    }

    std::printf("PASS Test 1: Lifecycle, Stale Auto-Clear, and Tube Limit Atomicity\n");
    return 0;
}

// ============================================================================
// TEST 2: Legacy Unbound Plugin Invariance
// ============================================================================
int test_legacy_unbound_invariance()
{
    const kin::Scara scara(0.55, 0.40, true);
    axis::AxisModel a[3];
    axis::AxisGroup g;
    for(int i = 0; i < 3; ++i) {
        if(!setup_axis(a[i], make_ml(0.08, 0.015, 0.015, 0.010, -3.0, 3.0))) {
            return fail("legacy: axis setup");
        }
        g.add_axis(a[i]);
    }
    g.enable();
    if(g.set_kinematics(&scara, 0.08) != rt::ErrorCode::ok) return fail("legacy: set_kinematics");

    // Approach to valid SCARA workspace
    axis::GroupCommand init{};
    init.target.size = 3;
    init.target.value[0] = 0.2;
    init.target.value[1] = 1.1;
    init.target.value[2] = 0.0;
    init.velocity = 0.05;
    init.acceleration = 0.01;
    init.deceleration = 0.01;
    init.jerk = 0.008;
    if(!g.submit_linear(init) || run_to_standby(g) < 0) return fail("legacy: approach");

    geom::Vec3 p0{};
    const double q0[3] = {
        a[0].snapshot().command_position,
        a[1].snapshot().command_position,
        a[2].snapshot().command_position};
    scara.forward(q0, 3, p0);

    // Start Cartesian LINE without companion
    if(!g.submit_linear(make_cart_line(3, p0.x - 0.15, p0.y + 0.15, 0.05, 0.015, 0.003, 0.003, 0.002))) {
        return fail("legacy: source submit");
    }
    for(int k = 0; k < 10; ++k) g.cycle();

    // Abort to oblique inward Cartesian LINE without companion -> must NOT activate takeover connector
    geom::Vec3 pm{};
    const double qm[3] = {
        a[0].snapshot().command_position,
        a[1].snapshot().command_position,
        a[2].snapshot().command_position};
    scara.forward(qm, 3, pm);
    if(!g.submit_linear(make_cart_line(3, pm.x - 0.10, pm.y - 0.12, pm.z + 0.04, 0.015, 0.003, 0.003, 0.002))) {
        return fail("legacy: abort target submit");
    }
    if(g.cartesian_connector_active() || g.cartesian_connector_tcp_tube() != 0.0 ||
       g.connector_active() || g.connector_tube_radius() != 0.0) {
        return fail("legacy: unbound plugin unexpectedly activated connector");
    }
    if(run_to_standby(g) < 0) return fail("legacy: target did not settle");

    std::printf("PASS Test 2: Legacy Unbound Plugin Invariance\n");
    return 0;
}

// ============================================================================
// Helper: Odometer tracker & full live Cartesian takeover auditor
// ============================================================================
struct OdometerTracker
{
    std::size_t n = 0;
    double q_prev2[3] = {};
    double q_prev1[3] = {};
    double q_cur[3] = {};

    void init(axis::AxisModel *axes, std::size_t count)
    {
        n = count;
        for(std::size_t i = 0; i < n; ++i) {
            const double p = axes[i].snapshot().command_position;
            q_prev2[i] = q_prev1[i] = q_cur[i] = p;
        }
    }

    void step(axis::AxisModel *axes)
    {
        for(std::size_t i = 0; i < n; ++i) {
            q_prev2[i] = q_prev1[i];
            q_prev1[i] = q_cur[i];
            q_cur[i] = axes[i].snapshot().command_position;
        }
    }

    double v(std::size_t i) const { return q_cur[i] - q_prev1[i]; }
    double a(std::size_t i) const { return (q_cur[i] - q_prev1[i]) - (q_prev1[i] - q_prev2[i]); }
};

int execute_and_audit_takeover(
    axis::AxisGroup &group,
    axis::AxisModel *axes,
    std::size_t n,
    OdometerTracker &odo,
    const CountingKinematics &ckin,
    const CountingDifferential &cdiff,
    const kin::Kinematics &raw_kin,
    const kin::TranslationPathDifferential &raw_diff,
    double min_margin,
    const axis::GroupCommand &target_cmd,
    bool is_scara,
    bool expect_connector_active,
    bool check_exact_replay,
    const char *label)
{
    geom::Vec3 x_start{};
    raw_kin.forward(odo.q_cur, n, x_start);
    const geom::Vec3 x_target{
        target_cmd.target.value[0],
        target_cmd.target.value[1],
        n > 2 ? target_cmd.target.value[2] : 0.0,
    };
    const double dx = x_target.x - x_start.x;
    const double dy = x_target.y - x_start.y;
    const double dz = x_target.z - x_start.z;
    const double L = std::sqrt(dx * dx + dy * dy + dz * dz);

    // Standalone planner mirror to verify <= 1e-14 submit<->run match (hard gate: never skipped)
    axis::CartesianTakeoverPlan ref_plan{};
    if(check_exact_replay) {
        axis::CartesianTakeoverInput rin{};
        rin.kinematics = &raw_kin;
        rin.differential = &raw_diff;
        rin.min_singularity_margin = min_margin;
        rin.joint_count = n;
        rin.start_point = x_start;
        rin.unit_direction = {dx / L, dy / L, dz / L};
        rin.path_length = L;
        rin.has_path_delta = true;
        rin.path_delta = {dx, dy, dz};
        rin.has_continuous_seed = false;
        for(std::size_t i = 0; i < n; ++i) {
            rin.start_joints[i] = odo.q_cur[i];
            rin.captured_velocity[i] = odo.v(i);
            rin.captured_acceleration[i] = odo.a(i);
            rin.member_limits[i] = axes[i].motion_limits();
        }
        rin.base_command_limits = {
            target_cmd.velocity, target_cmd.acceleration,
            target_cmd.deceleration, target_cmd.jerk};
        rin.max_tcp_tube = group.cartesian_takeover_tcp_tube_limit();
        axis::CartesianTakeoverCallCounts pv{};
        if(axis::CartesianTakeoverPlanner::prevalidate_base_line(
               rin, pv, &rin.prevalidated_grid) != rt::ErrorCode::ok) {
            std::printf("FAIL %s: reference prevalidate_base_line failed\n", label);
            return 1;
        }
        rin.has_prevalidated_grid = true;
        axis::CartesianTakeoverCallCounts rc{};
        if(axis::CartesianTakeoverPlanner::plan(rin, ref_plan, rc) != rt::ErrorCode::ok) {
            std::printf("FAIL %s: reference CartesianTakeoverPlanner::plan failed\n", label);
            return 1;
        }
    }

    ckin.reset_counts();
    cdiff.reset_counts();
    if(!group.submit_linear(target_cmd)) {
        std::printf("FAIL %s: submit_linear rejected\n", label);
        return 1;
    }

    // Check D07 hard submit call budgets
    if(cdiff.diff_calls > 1 || ckin.inverse_calls > 1593 || ckin.forward_calls > 1561) {
        std::printf("FAIL %s: submit call budget exceeded (diff=%zu inv=%zu fwd=%zu)\n",
                    label, cdiff.diff_calls, ckin.inverse_calls, ckin.forward_calls);
        return 1;
    }
    if(group.connector_active() || group.connector_tube_radius() != 0.0) {
        std::printf("FAIL %s: joint connector_tube_radius polluted (%.3e)\n",
                    label, group.connector_tube_radius());
        return 1;
    }
    if(expect_connector_active && !group.cartesian_connector_active()) {
        std::printf("FAIL %s: expected cartesian_connector_active()==true\n", label);
        return 1;
    }
    const double reported_tube = group.cartesian_connector_tcp_tube();
    if(expect_connector_active &&
       (reported_tube <= 0.0 || reported_tube > group.cartesian_takeover_tcp_tube_limit() + 1e-12)) {
        std::printf("FAIL %s: invalid reported tcp tube %.6e (limit=%.6e)\n",
                    label, reported_tube, group.cartesian_takeover_tcp_tube_limit());
        return 1;
    }

    // Run cycle-by-cycle and audit EVERYTHING
    double v_prev[3] = {odo.v(0), odo.v(1), odo.v(2)};
    double a_prev[3] = {odo.a(0), odo.a(1), odo.a(2)};
    double q_prev[3] = {odo.q_cur[0], odo.q_cur[1], odo.q_cur[2]};
    double q_base_ref[3] = {odo.q_cur[0], odo.q_cur[1], odo.q_cur[2]};
    const double start_elbow_sign = (is_scara && q_prev[1] < 0.0) ? -1.0 : 1.0;

    double measured_peak_tube = 0.0;
    double max_replay_diff = 0.0;
    std::int64_t tick = 0;

    for(int guard = 0; guard < 20000; ++guard) {
        const bool was_conn_active = group.cartesian_connector_active();
        ckin.reset_counts();
        cdiff.reset_counts();
        group.cycle();
        ++tick;
        odo.step(axes);

        if(group.status() == axis::GroupStatus::errorstop) {
            std::printf("FAIL %s: entered errorstop at tick %lld\n", label, static_cast<long long>(tick));
            return 1;
        }
        // Strictly 1 inverse() per cycle, 0 forward(), 0 diff()
        if(ckin.inverse_calls != 1 || ckin.forward_calls != 0 || cdiff.diff_calls != 0) {
            std::printf("FAIL %s: cycle %lld calls inv=%zu fwd=%zu diff=%zu (expected 1,0,0)\n",
                        label, static_cast<long long>(tick),
                        ckin.inverse_calls, ckin.forward_calls, cdiff.diff_calls);
            return 1;
        }
        if(group.connector_tube_radius() != 0.0) {
            std::printf("FAIL %s: connector_tube_radius non-zero during run\n", label);
            return 1;
        }

        double q_now[3] = {};
        for(std::size_t i = 0; i < n; ++i) {
            q_now[i] = axes[i].snapshot().command_position;
            const auto &ml = axes[i].motion_limits();
            if(!axis::CartesianTakeoverPlanner::inside_soft_limits(ml, q_now[i])) {
                std::printf("FAIL %s: soft limit violation axis %zu tick %lld\n",
                            label, i, static_cast<long long>(tick));
                return 1;
            }
            const double vk = q_now[i] - q_prev[i];
            const double ak = vk - v_prev[i];
            const double jk = ak - a_prev[i];
            if(std::fabs(vk) > ml.max_velocity + 1e-9 ||
               ak > ml.max_acceleration + 1e-9 ||
               ak < -ml.max_deceleration - 1e-9 ||
               std::fabs(jk) > ml.max_jerk + 1e-9) {
                std::printf("FAIL %s: v/a/j violation axis %zu tick %lld (v=%.5e a=%.5e j=%.5e)\n",
                            label, i, static_cast<long long>(tick), vk, ak, jk);
                return 1;
            }
            v_prev[i] = vk;
            a_prev[i] = ak;
            q_prev[i] = q_now[i];
        }
        if(raw_kin.singularity_margin(q_now, n) < min_margin) {
            std::printf("FAIL %s: singularity margin violation at tick %lld\n",
                        label, static_cast<long long>(tick));
            return 1;
        }
        if(is_scara && q_now[1] * start_elbow_sign <= 0.0) {
            std::printf("FAIL %s: SCARA elbow branch flip at tick %lld\n",
                        label, static_cast<long long>(tick));
            return 1;
        }

        if(check_exact_replay) {
            const double s_k =
                (tick <= ref_plan.base_duration)
                    ? otg::sample(ref_plan.base_profile, rt::CycleTick::from_cycles(tick)).position
                    : L;
            const double sc = std::min(std::max(s_k, 0.0), L);
            const geom::Vec3 x_base_k = axis::CartesianTakeoverPlanner::eval_line_point(
                x_start, {dx, dy, dz}, L, sc);
            double qb_cur[3] = {};
            if(raw_kin.inverse(x_base_k, q_base_ref, n, qb_cur) != rt::ErrorCode::ok) {
                std::printf("FAIL %s: reference replay IK failed at tick %lld\n",
                            label, static_cast<long long>(tick));
                return 1;
            }
            for(std::size_t i = 0; i < n; ++i) {
                const double r_off =
                    (tick <= ref_plan.residual_duration &&
                     ref_plan.residual_profiles[i].segment_count() > 0)
                        ? otg::sample(ref_plan.residual_profiles[i],
                                      rt::CycleTick::from_cycles(tick)).position
                        : 0.0;
                const double q_expected = qb_cur[i] + r_off;
                const double d = std::fabs(q_now[i] - q_expected);
                if(d > max_replay_diff) max_replay_diff = d;
                q_base_ref[i] = qb_cur[i];
            }
            if(was_conn_active) {
                geom::Vec3 x_act{};
                raw_kin.forward(q_now, n, x_act);
                const double err = kin::detail::norm3_safe(
                    x_act.x - x_base_k.x, x_act.y - x_base_k.y, x_act.z - x_base_k.z);
                if(err > measured_peak_tube) measured_peak_tube = err;
            }
        }

        if(group.status() == axis::GroupStatus::standby) break;
    }

    if(group.status() != axis::GroupStatus::standby) {
        std::printf("FAIL %s: did not reach standby\n", label);
        return 1;
    }
    if(group.cartesian_connector_active() || group.cartesian_connector_tcp_tube() != 0.0) {
        std::printf("FAIL %s: connector did not deactivate cleanly at standby\n", label);
        return 1;
    }
    // Check stopping discrete a/j over 2 idle ticks
    for(int idle = 0; idle < 2; ++idle) {
        for(std::size_t i = 0; i < n; ++i) {
            const auto &ml = axes[i].motion_limits();
            const double vk = 0.0;
            const double ak = vk - v_prev[i];
            const double jk = ak - a_prev[i];
            if(ak > ml.max_acceleration + 1e-9 ||
               ak < -ml.max_deceleration - 1e-9 ||
               std::fabs(jk) > ml.max_jerk + 1e-9) {
                std::printf("FAIL %s: arrival stop dynamics violation axis %zu\n", label, i);
                return 1;
            }
            v_prev[i] = vk;
            a_prev[i] = ak;
        }
    }
    // Endpoint accuracy <= 1e-9
    geom::Vec3 x_final{};
    raw_kin.forward(q_prev, n, x_final);
    const double end_err = kin::detail::norm3_safe(
        x_final.x - x_target.x, x_final.y - x_target.y, x_final.z - x_target.z);
    if(end_err > 1e-9) {
        std::printf("FAIL %s: endpoint error %.3e > 1e-9\n", label, end_err);
        return 1;
    }
    // Submit<->run consistency <= 1e-14 & TCP tube readback accuracy <= 1e-12
    if(check_exact_replay) {
        if(max_replay_diff > 1e-14) {
            std::printf("FAIL %s: submit<->run replay diff %.3e > 1e-14\n", label, max_replay_diff);
            return 1;
        }
        if(expect_connector_active && std::fabs(measured_peak_tube - reported_tube) > 1e-12) {
            std::printf("FAIL %s: tcp tube mismatch reported=%.6e measured=%.6e\n",
                        label, reported_tube, measured_peak_tube);
            return 1;
        }
    }
    return 0;
}

// ============================================================================
// TEST 3 & 4: Gantry (2D/3D) & SCARA (2R/2R+Z) Full Takeover Matrix + Cross-Domain
// ============================================================================
int test_gantry_and_scara_takeovers()
{
    // 4A. 2D Negative-Scale Asymmetric Gantry: Cartesian -> Cartesian (aligned, oblique, orthogonal)
    {
        const double sc[2] = {1.5, -0.8};
        const double off[2] = {0.25, -0.15};
        const kin::CartesianGantry raw_kin(2, sc, off);
        const kin::CartesianGantryDifferential raw_diff(2, sc, off);
        const CountingKinematics ckin(raw_kin);
        const CountingDifferential cdiff(raw_diff);

        for(int tc = 0; tc < 3; ++tc) {
            axis::AxisModel a[2];
            if(!setup_axis(a[0], make_ml(0.016, 0.0035, 0.0045, 0.0022, -4.0, 4.0)) ||
               !setup_axis(a[1], make_ml(0.028, 0.0060, 0.0075, 0.0038, -4.0, 4.0))) {
                return fail("gantry2d: axis setup");
            }
            axis::AxisGroup g;
            g.add_axis(a[0]);
            g.add_axis(a[1]);
            g.enable();
            if(g.set_kinematics(&ckin, 0.0) != rt::ErrorCode::ok ||
               g.set_translation_path_differential(&cdiff) != rt::ErrorCode::ok) {
                return fail("gantry2d: setup");
            }
            OdometerTracker odo;
            odo.init(a, 2);

            // Launch source Cartesian LINE along +X
            if(!g.submit_linear(make_cart_line(2, 1.45, -0.15, 0.0, 0.018, 0.0035, 0.0045, 0.0022))) {
                return fail("gantry2d: source submit");
            }
            for(int k = 0; k < 15; ++k) { g.cycle(); odo.step(a); }

            geom::Vec3 x_now{};
            raw_kin.forward(odo.q_cur, 2, x_now);
            axis::GroupCommand tgt{};
            bool expect_conn = false;
            const char *name = "";
            if(tc == 0) {
                // Aligned continuation (+X)
                tgt = make_cart_line(2, x_now.x + 0.6, x_now.y, 0.0, 0.018, 0.0035, 0.0045, 0.0022);
                expect_conn = false;
                name = "gantry2d_aligned";
            } else if(tc == 1) {
                // Oblique 45 deg
                tgt = make_cart_line(2, x_now.x + 0.4, x_now.y + 0.4, 0.0, 0.018, 0.0035, 0.0045, 0.0022);
                expect_conn = true;
                name = "gantry2d_oblique45";
            } else {
                // Orthogonal 90 deg
                tgt = make_cart_line(2, x_now.x, x_now.y + 0.5, 0.0, 0.018, 0.0035, 0.0045, 0.0022);
                expect_conn = true;
                name = "gantry2d_ortho90";
            }
            if(execute_and_audit_takeover(g, a, 2, odo, ckin, cdiff, raw_kin, raw_diff,
                                          0.0, tgt, false, expect_conn, true, name) != 0) {
                return 1;
            }
        }
    }

    // 4A2. 3D Gantry (anisotropic + mixed sign): Cartesian -> Cartesian oblique 3D turn
    {
        const double sc[3] = {1.2, -0.9, 1.0};
        const double off[3] = {0.1, -0.2, 0.05};
        const kin::CartesianGantry raw_kin(3, sc, off);
        const kin::CartesianGantryDifferential raw_diff(3, sc, off);
        const CountingKinematics ckin(raw_kin);
        const CountingDifferential cdiff(raw_diff);

        axis::AxisModel a[3];
        if(!setup_axis(a[0], make_ml(0.022, 0.0045, 0.0055, 0.0028, -4.0, 4.0)) ||
           !setup_axis(a[1], make_ml(0.028, 0.0060, 0.0070, 0.0035, -4.0, 4.0)) ||
           !setup_axis(a[2], make_ml(0.025, 0.0050, 0.0060, 0.0030, -4.0, 4.0))) {
            return fail("gantry3d: axis setup");
        }
        axis::AxisGroup g;
        g.add_axis(a[0]); g.add_axis(a[1]); g.add_axis(a[2]);
        g.enable();
        if(g.set_kinematics(&ckin, 0.0) != rt::ErrorCode::ok ||
           g.set_translation_path_differential(&cdiff) != rt::ErrorCode::ok) {
            return fail("gantry3d: setup");
        }
        OdometerTracker odo;
        odo.init(a, 3);
        if(!g.submit_linear(make_cart_line(3, 1.1, -0.2, 0.45, 0.018, 0.0035, 0.0045, 0.0022))) {
            return fail("gantry3d: source");
        }
        for(int k = 0; k < 14; ++k) { g.cycle(); odo.step(a); }
        geom::Vec3 x_now{};
        raw_kin.forward(odo.q_cur, 3, x_now);
        const axis::GroupCommand tgt = make_cart_line(
            3, x_now.x + 0.25, x_now.y + 0.35, x_now.z - 0.20, 0.018, 0.0035, 0.0045, 0.0022);
        if(execute_and_audit_takeover(g, a, 3, odo, ckin, cdiff, raw_kin, raw_diff,
                                      0.0, tgt, false, true, true, "gantry3d_oblique") != 0) {
            return 1;
        }
    }

    // 4B. 3D SCARA (2R+Z, +elbow): Cartesian -> Cartesian + Joint LINE/Circ -> Cartesian
    {
        const kin::Scara raw_kin(0.65, 0.50, true);
        const kin::ScaraDifferential raw_diff(0.65, 0.50, true);
        const CountingKinematics ckin(raw_kin);
        const CountingDifferential cdiff(raw_diff);

        for(int mode = 0; mode < 4; ++mode) {
            axis::AxisModel a[3];
            if(!setup_axis(a[0], make_ml(0.075, 0.013, 0.015, 0.009, -3.1, 3.1)) ||
               !setup_axis(a[1], make_ml(0.075, 0.013, 0.015, 0.009, -3.1, 3.1)) ||
               !setup_axis(a[2], make_ml(0.032, 0.006, 0.007, 0.0045, -1.2, 1.2))) {
                return fail("scara3d: axis setup");
            }
            axis::AxisGroup g;
            g.add_axis(a[0]);
            g.add_axis(a[1]);
            g.add_axis(a[2]);
            g.enable();
            if(g.set_kinematics(&ckin, 0.10) != rt::ErrorCode::ok ||
               g.set_translation_path_differential(&cdiff) != rt::ErrorCode::ok) {
                return fail("scara3d: setup");
            }

            // Approach to starting workspace point
            axis::GroupCommand approach{};
            approach.target.size = 3;
            approach.target.value[0] = 0.25;
            approach.target.value[1] = 1.10;
            approach.target.value[2] = 0.0;
            approach.velocity = 0.05;
            approach.acceleration = 0.01;
            approach.deceleration = 0.01;
            approach.jerk = 0.008;
            if(!g.submit_linear(approach) || run_to_standby(g) < 0) return fail("scara3d: approach");

            OdometerTracker odo;
            odo.init(a, 3);
            geom::Vec3 x0{};
            raw_kin.forward(odo.q_cur, 3, x0);

            bool check_exact_replay = true;
            if(mode < 2) {
                // Source = plain Cartesian LINE
                if(!g.submit_linear(make_cart_line(3, x0.x - 0.28, x0.y + 0.24, 0.15,
                                                   0.018, 0.0035, 0.0042, 0.0022))) {
                    return fail("scara3d: cart source");
                }
                for(int k = 0; k < 14; ++k) { g.cycle(); odo.step(a); }
            } else if(mode == 2) {
                // Source = plain joint LINE (cross-domain D03!)
                axis::GroupCommand jsrc{};
                jsrc.target.size = 3;
                jsrc.target.value[0] = 0.55;
                jsrc.target.value[1] = 1.35;
                jsrc.target.value[2] = 0.12;
                jsrc.velocity = 0.020;
                jsrc.acceleration = 0.004;
                jsrc.deceleration = 0.004;
                jsrc.jerk = 0.0025;
                if(!g.submit_linear(jsrc)) return fail("scara3d: joint line source");
                for(int k = 0; k < 10; ++k) { g.cycle(); odo.step(a); }
                check_exact_replay = false; // uses analytical continuous seed from joint source
            } else {
                // Source = plain joint circular arc (cross-domain D03!)
                axis::GroupCommand csrc{};
                csrc.target.size = 3;
                csrc.aux.size = 3;
                csrc.aux.value[0] = 0.25 + 0.25 * (1.0 - std::sqrt(0.5));
                csrc.aux.value[1] = 1.10 + 0.25 * std::sqrt(0.5);
                csrc.aux.value[2] = 0.05;
                csrc.target.value[0] = 0.50;
                csrc.target.value[1] = 1.35;
                csrc.target.value[2] = 0.10;
                csrc.path_choice = axis::CircPathChoice::clockwise;
                csrc.velocity = 0.020;
                csrc.acceleration = 0.004;
                csrc.deceleration = 0.004;
                csrc.jerk = 0.0025;
                if(!g.submit_circular(csrc)) return fail("scara3d: joint circ source");
                for(int k = 0; k < 10; ++k) { g.cycle(); odo.step(a); }
                check_exact_replay = false;
            }

            geom::Vec3 xm{};
            raw_kin.forward(odo.q_cur, 3, xm);
            axis::GroupCommand tgt{};
            const char *name = "";
            if(mode == 0) {
                // Oblique Cartesian target
                tgt = make_cart_line(3, xm.x - 0.18, xm.y - 0.12, xm.z + 0.06,
                                     0.018, 0.0035, 0.0042, 0.0022);
                name = "scara3d_cart_oblique";
            } else if(mode == 1) {
                // Reverse Cartesian target (heading back toward x0!)
                tgt = make_cart_line(3, x0.x, x0.y, 0.0,
                                     0.018, 0.0035, 0.0042, 0.0022);
                name = "scara3d_cart_reverse";
            } else if(mode == 2) {
                tgt = make_cart_line(3, xm.x + 0.16, xm.y - 0.10, xm.z + 0.05,
                                     0.016, 0.0032, 0.0040, 0.0020);
                name = "scara3d_joint_line_to_cart";
            } else {
                tgt = make_cart_line(3, xm.x + 0.15, xm.y - 0.12, xm.z + 0.04,
                                     0.016, 0.0032, 0.0040, 0.0020);
                name = "scara3d_joint_circ_to_cart";
            }
            if(execute_and_audit_takeover(g, a, 3, odo, ckin, cdiff, raw_kin, raw_diff,
                                          0.10, tgt, true, true, check_exact_replay, name) != 0) {
                return 1;
            }
        }
    }

    // 4C. 2R SCARA (planar, -elbow branch): Cartesian -> Cartesian oblique turn with branch preservation
    {
        const kin::Scara raw_kin(0.65, 0.50, false);
        const kin::ScaraDifferential raw_diff(0.65, 0.50, false);
        const CountingKinematics ckin(raw_kin);
        const CountingDifferential cdiff(raw_diff);

        axis::AxisModel a[2];
        if(!setup_axis(a[0], make_ml(0.075, 0.013, 0.015, 0.009, -3.1, 3.1)) ||
           !setup_axis(a[1], make_ml(0.075, 0.013, 0.015, 0.009, -3.1, 3.1))) {
            return fail("scara2r_neg: axis setup");
        }
        axis::AxisGroup g;
        g.add_axis(a[0]); g.add_axis(a[1]);
        g.enable();
        if(g.set_kinematics(&ckin, 0.10) != rt::ErrorCode::ok ||
           g.set_translation_path_differential(&cdiff) != rt::ErrorCode::ok) {
            return fail("scara2r_neg: setup");
        }
        axis::GroupCommand approach{};
        approach.target.size = 2;
        approach.target.value[0] = 0.25;
        approach.target.value[1] = -1.10; // negative elbow branch!
        approach.velocity = 0.05; approach.acceleration = 0.01;
        approach.deceleration = 0.01; approach.jerk = 0.008;
        if(!g.submit_linear(approach) || run_to_standby(g) < 0) return fail("scara2r_neg: approach");

        OdometerTracker odo;
        odo.init(a, 2);
        geom::Vec3 x0{};
        raw_kin.forward(odo.q_cur, 2, x0);
        if(!g.submit_linear(make_cart_line(2, x0.x - 0.24, x0.y - 0.20, 0.0,
                                           0.018, 0.0035, 0.0042, 0.0022))) {
            return fail("scara2r_neg: source");
        }
        for(int k = 0; k < 14; ++k) { g.cycle(); odo.step(a); }
        geom::Vec3 xm{};
        raw_kin.forward(odo.q_cur, 2, xm);
        const axis::GroupCommand tgt = make_cart_line(
            2, xm.x - 0.16, xm.y + 0.18, 0.0, 0.018, 0.0035, 0.0042, 0.0022);
        if(execute_and_audit_takeover(g, a, 2, odo, ckin, cdiff, raw_kin, raw_diff,
                                      0.10, tgt, true, true, true, "scara2r_neg_elbow") != 0) {
            return 1;
        }
    }

    std::printf("PASS Test 3 & 4: Gantry (2D/3D) & SCARA (2R/2R+Z, +/-elbow) C^2 Continuity, Call Budget, 1 IK/Cycle, and Submit<->Run Match\n");
    return 0;
}

// ============================================================================
// TEST 5: Mid-Connector Re-Entry (D12: Cart->Cart->Cart & Cart->Joint LINE/Circ)
// ============================================================================
int test_reentry()
{
    const kin::Scara raw_kin(0.65, 0.50, true);
    const kin::ScaraDifferential raw_diff(0.65, 0.50, true);
    const CountingKinematics ckin(raw_kin);
    const CountingDifferential cdiff(raw_diff);

    // 5A. Cartesian LINE -> Connector #1 -> mid-connector re-entry to Cartesian LINE #3
    {
        axis::AxisModel a[3];
        if(!setup_axis(a[0], make_ml(0.075, 0.013, 0.015, 0.009, -3.1, 3.1)) ||
           !setup_axis(a[1], make_ml(0.075, 0.013, 0.015, 0.009, -3.1, 3.1)) ||
           !setup_axis(a[2], make_ml(0.032, 0.006, 0.007, 0.0045, -1.2, 1.2))) {
            return fail("reentry_cart: axis setup");
        }
        axis::AxisGroup g;
        g.add_axis(a[0]); g.add_axis(a[1]); g.add_axis(a[2]);
        g.enable();
        if(g.set_kinematics(&ckin, 0.10) != rt::ErrorCode::ok ||
           g.set_translation_path_differential(&cdiff) != rt::ErrorCode::ok) {
            return fail("reentry_cart: setup");
        }
        axis::GroupCommand approach{};
        approach.target.size = 3;
        approach.target.value[0] = 0.25;
        approach.target.value[1] = 1.10;
        approach.target.value[2] = 0.0;
        approach.velocity = 0.05; approach.acceleration = 0.01;
        approach.deceleration = 0.01; approach.jerk = 0.008;
        if(!g.submit_linear(approach) || run_to_standby(g) < 0) return fail("reentry_cart: approach");

        OdometerTracker odo;
        odo.init(a, 3);
        geom::Vec3 x0{};
        raw_kin.forward(odo.q_cur, 3, x0);

        // Segment 1
        if(!g.submit_linear(make_cart_line(3, x0.x - 0.28, x0.y + 0.24, 0.15,
                                           0.018, 0.0035, 0.0042, 0.0022))) {
            return fail("reentry_cart: seg1");
        }
        for(int k = 0; k < 14; ++k) { g.cycle(); odo.step(a); }

        // Segment 2 (activates Cartesian connector #1)
        geom::Vec3 x1{};
        raw_kin.forward(odo.q_cur, 3, x1);
        if(!g.submit_linear(make_cart_line(3, x1.x - 0.18, x1.y - 0.12, x1.z + 0.06,
                                           0.018, 0.0035, 0.0042, 0.0022))) {
            return fail("reentry_cart: seg2");
        }
        if(!g.cartesian_connector_active()) return fail("reentry_cart: seg2 connector inactive");

        // Advance 3 ticks while connector #1 is STILL active!
        for(int k = 0; k < 3; ++k) {
            g.cycle();
            odo.step(a);
        }
        if(!g.cartesian_connector_active()) return fail("reentry_cart: seg2 connector ended before re-entry");

        // Segment 3: mid-connector re-entry back toward x0 + Z!
        geom::Vec3 x2{};
        raw_kin.forward(odo.q_cur, 3, x2);
        const axis::GroupCommand seg3 = make_cart_line(
            3, x0.x + 0.02, x0.y + 0.04, x2.z + 0.08,
            0.018, 0.0035, 0.0042, 0.0022);
        if(execute_and_audit_takeover(g, a, 3, odo, ckin, cdiff, raw_kin, raw_diff,
                                      0.10, seg3, true, true, true, "reentry_cart_seg3") != 0) {
            return 1;
        }
    }

    // 5B. Active Cartesian connector interrupted by plain joint LINE target (D12)
    {
        const double sc[2] = {1.0, 1.0};
        const double off[2] = {0.0, 0.0};
        const kin::CartesianGantry gk(2, sc, off);
        const kin::CartesianGantryDifferential gd(2, sc, off);
        axis::AxisModel a[2];
        if(!setup_axis(a[0], make_ml(0.025, 0.005, 0.005, 0.003, -4.0, 4.0)) ||
           !setup_axis(a[1], make_ml(0.025, 0.005, 0.005, 0.003, -4.0, 4.0))) {
            return fail("reentry_joint: axis setup");
        }
        axis::AxisGroup g;
        g.add_axis(a[0]); g.add_axis(a[1]);
        g.enable();
        g.set_kinematics(&gk, 0.0);
        g.set_translation_path_differential(&gd);

        OdometerTracker odo;
        odo.init(a, 2);
        g.submit_linear(make_cart_line(2, 1.0, 0.0, 0.0, 0.018, 0.004, 0.004, 0.002));
        for(int k = 0; k < 12; ++k) { g.cycle(); odo.step(a); }
        g.submit_linear(make_cart_line(2, odo.q_cur[0], odo.q_cur[1] + 0.6, 0.0,
                                       0.018, 0.004, 0.004, 0.002));
        if(!g.cartesian_connector_active()) return fail("reentry_joint: cart connector inactive");
        for(int k = 0; k < 3; ++k) { g.cycle(); odo.step(a); }
        if(!g.cartesian_connector_active()) return fail("reentry_joint: cart connector ended early");

        // Abort into plain joint LINE (command limits consistent with member limits)
        axis::GroupCommand jtgt{};
        jtgt.target.size = 2;
        jtgt.target.value[0] = odo.q_cur[0] + 0.5;
        jtgt.target.value[1] = odo.q_cur[1] - 0.3;
        jtgt.velocity = 0.025;
        jtgt.acceleration = 0.005;
        jtgt.deceleration = 0.005;
        jtgt.jerk = 0.003;
        jtgt.buffer_mode = axis::BufferMode::aborting;
        double v_prev[2] = {odo.v(0), odo.v(1)};
        double a_prev[2] = {odo.a(0), odo.a(1)};
        double q_prev[2] = {odo.q_cur[0], odo.q_cur[1]};
        if(!g.submit_linear(jtgt)) return fail("reentry_joint: joint submit failed");
        if(g.cartesian_connector_active()) return fail("reentry_joint: cart connector not cleared");
        if(!g.connector_active()) return fail("reentry_joint: joint takeover connector did not activate");
        for(int k = 0; k < 5000; ++k) {
            g.cycle();
            if(g.status() == axis::GroupStatus::errorstop) {
                return fail("reentry_joint: entered errorstop");
            }
            for(int i = 0; i < 2; ++i) {
                const auto &ml = a[i].motion_limits();
                const double q_now = a[i].snapshot().command_position;
                if(!axis::CartesianTakeoverPlanner::inside_soft_limits(ml, q_now)) {
                    return fail("reentry_joint: soft limit violated");
                }
                const double vk = q_now - q_prev[i];
                const double ak = vk - v_prev[i];
                const double jk = ak - a_prev[i];
                if(std::fabs(vk) > ml.max_velocity + 1e-9 ||
                   ak > ml.max_acceleration + 1e-9 ||
                   ak < -ml.max_deceleration - 1e-9 ||
                   std::fabs(jk) > ml.max_jerk + 1e-9) {
                    return fail("reentry_joint: member MotionLimits violated on cart->joint re-entry");
                }
                v_prev[i] = vk;
                a_prev[i] = ak;
                q_prev[i] = q_now;
            }
            if(g.status() == axis::GroupStatus::standby) break;
        }
        if(g.status() != axis::GroupStatus::standby) return fail("reentry_joint: did not settle");
        for(int idle = 0; idle < 2; ++idle) {
            for(int i = 0; i < 2; ++i) {
                const auto &ml = a[i].motion_limits();
                const double vk = 0.0;
                const double ak = vk - v_prev[i];
                const double jk = ak - a_prev[i];
                if(ak > ml.max_acceleration + 1e-9 ||
                   ak < -ml.max_deceleration - 1e-9 ||
                   std::fabs(jk) > ml.max_jerk + 1e-9) {
                    return fail("reentry_joint: post-arrival stop dynamics violated");
                }
                v_prev[i] = vk;
                a_prev[i] = ak;
            }
        }
        if(!near(a[0].snapshot().command_position, jtgt.target.value[0], 1e-9) ||
           !near(a[1].snapshot().command_position, jtgt.target.value[1], 1e-9)) {
            return fail("reentry_joint: endpoint mismatch");
        }
    }

    // 5C. Active Cartesian connector interrupted by plain joint circular arc target (D12)
    {
        const double sc[2] = {1.0, 1.0};
        const double off[2] = {0.0, 0.0};
        const kin::CartesianGantry gk(2, sc, off);
        const kin::CartesianGantryDifferential gd(2, sc, off);
        axis::AxisModel a[2];
        // Member MotionLimits honestly match jcirc envelope (0.035 / 0.009 / 0.009 / 0.006).
        if(!setup_axis(a[0], make_ml(0.035, 0.009, 0.009, 0.006, -4.0, 4.0)) ||
           !setup_axis(a[1], make_ml(0.035, 0.009, 0.009, 0.006, -4.0, 4.0))) {
            return fail("reentry_jcirc: axis setup");
        }
        axis::AxisGroup g;
        g.add_axis(a[0]); g.add_axis(a[1]);
        g.enable();
        g.set_kinematics(&gk, 0.0);
        g.set_translation_path_differential(&gd);

        OdometerTracker odo;
        odo.init(a, 2);
        g.submit_linear(make_cart_line(2, 1.0, 0.0, 0.0, 0.004, 0.001, 0.001, 0.0005));
        for(int k = 0; k < 8; ++k) { g.cycle(); odo.step(a); }
        g.submit_linear(make_cart_line(2, odo.q_cur[0], odo.q_cur[1] + 0.6, 0.0,
                                       0.004, 0.001, 0.001, 0.0005));
        if(!g.cartesian_connector_active()) return fail("reentry_jcirc: cart connector inactive");
        for(int k = 0; k < 2; ++k) { g.cycle(); odo.step(a); }
        if(!g.cartesian_connector_active()) return fail("reentry_jcirc: cart connector ended early");

        axis::GroupCommand jcirc{};
        jcirc.target.size = 2;
        jcirc.aux.size = 2;
        jcirc.aux.value[0] = odo.q_cur[0] + 0.8 * (1.0 - std::sqrt(0.5));
        jcirc.aux.value[1] = odo.q_cur[1] + 0.8 * std::sqrt(0.5);
        jcirc.target.value[0] = odo.q_cur[0] + 0.8;
        jcirc.target.value[1] = odo.q_cur[1] + 0.8;
        jcirc.path_choice = axis::CircPathChoice::clockwise;
        jcirc.velocity = 0.035;
        jcirc.acceleration = 0.009;
        jcirc.deceleration = 0.009;
        jcirc.jerk = 0.006;
        jcirc.buffer_mode = axis::BufferMode::aborting;
        double v_prev[2] = {odo.v(0), odo.v(1)};
        double a_prev[2] = {odo.a(0), odo.a(1)};
        double q_prev[2] = {odo.q_cur[0], odo.q_cur[1]};
        if(!g.submit_circular(jcirc)) return fail("reentry_jcirc: joint circ submit failed");
        if(g.cartesian_connector_active()) return fail("reentry_jcirc: cart connector not cleared");
        if(!g.connector_active()) return fail("reentry_jcirc: joint circ connector did not activate");
        for(int k = 0; k < 5000; ++k) {
            g.cycle();
            if(g.status() == axis::GroupStatus::errorstop) {
                return fail("reentry_jcirc: entered errorstop");
            }
            for(int i = 0; i < 2; ++i) {
                const auto &ml = a[i].motion_limits();
                const double q_now = a[i].snapshot().command_position;
                if(!axis::CartesianTakeoverPlanner::inside_soft_limits(ml, q_now)) {
                    return fail("reentry_jcirc: soft limit violated");
                }
                const double vk = q_now - q_prev[i];
                const double ak = vk - v_prev[i];
                const double jk = ak - a_prev[i];
                if(std::fabs(vk) > ml.max_velocity + 1e-9 ||
                   ak > ml.max_acceleration + 1e-9 ||
                   ak < -ml.max_deceleration - 1e-9 ||
                   std::fabs(jk) > ml.max_jerk + 1e-9) {
                    return fail("reentry_jcirc: member MotionLimits violated");
                }
                v_prev[i] = vk;
                a_prev[i] = ak;
                q_prev[i] = q_now;
            }
            if(g.status() == axis::GroupStatus::standby) break;
        }
        if(g.status() != axis::GroupStatus::standby) return fail("reentry_jcirc: did not settle");
        for(int idle = 0; idle < 2; ++idle) {
            for(int i = 0; i < 2; ++i) {
                const auto &ml = a[i].motion_limits();
                const double vk = 0.0;
                const double ak = vk - v_prev[i];
                const double jk = ak - a_prev[i];
                if(ak > ml.max_acceleration + 1e-9 ||
                   ak < -ml.max_deceleration - 1e-9 ||
                   std::fabs(jk) > ml.max_jerk + 1e-9) {
                    return fail("reentry_jcirc: post-arrival stop dynamics violated");
                }
                v_prev[i] = vk;
                a_prev[i] = ak;
            }
        }
        if(!near(a[0].snapshot().command_position, jcirc.target.value[0], 1e-9) ||
           !near(a[1].snapshot().command_position, jcirc.target.value[1], 1e-9)) {
            return fail("reentry_jcirc: endpoint mismatch");
        }
    }

    std::printf("PASS Test 5: Mid-Connector Re-Entry (Cart->Cart->Cart & Cart->Joint)\n");
    return 0;
}

// ============================================================================
// TEST 6: Dedicated Cartesian Connector GroupStop & Control Gates (D11)
// ============================================================================
int test_cartesian_connector_stop_and_gates()
{
    const kin::Scara raw_kin(0.65, 0.50, true);
    const kin::ScaraDifferential raw_diff(0.65, 0.50, true);

    struct ActiveConnectorContext
    {
        geom::Vec3 seg_start{};
        geom::Vec3 seg_delta{};
        double seg_length = 0.0;
        axis::CartesianTakeoverPlan seg_plan{};
        std::array<double, 3> live_base_joints{};
        std::int64_t live_tick = 0;
    };

    auto make_active_connector = [&](axis::AxisModel a[3], axis::AxisGroup &g,
                                     OdometerTracker &odo,
                                     ActiveConnectorContext *ctx_out = nullptr) -> bool {
        if(!setup_axis(a[0], make_ml(0.075, 0.013, 0.015, 0.009, -3.1, 3.1)) ||
           !setup_axis(a[1], make_ml(0.075, 0.013, 0.015, 0.009, -3.1, 3.1)) ||
           !setup_axis(a[2], make_ml(0.032, 0.006, 0.007, 0.0045, -1.2, 1.2))) {
            return false;
        }
        g.add_axis(a[0]); g.add_axis(a[1]); g.add_axis(a[2]);
        g.enable();
        if(g.set_kinematics(&raw_kin, 0.10) != rt::ErrorCode::ok ||
           g.set_translation_path_differential(&raw_diff) != rt::ErrorCode::ok) {
            return false;
        }
        axis::GroupCommand approach{};
        approach.target.size = 3;
        approach.target.value[0] = 0.25;
        approach.target.value[1] = 1.10;
        approach.target.value[2] = 0.0;
        approach.velocity = 0.05; approach.acceleration = 0.01;
        approach.deceleration = 0.01; approach.jerk = 0.008;
        if(!g.submit_linear(approach) || run_to_standby(g) < 0) return false;

        odo.init(a, 3);
        geom::Vec3 x0{};
        raw_kin.forward(odo.q_cur, 3, x0);
        if(!g.submit_linear(make_cart_line(3, x0.x - 0.28, x0.y + 0.24, 0.15,
                                           0.018, 0.0035, 0.0042, 0.0022))) {
            return false;
        }
        for(int k = 0; k < 14; ++k) { g.cycle(); odo.step(a); }
        geom::Vec3 x1{};
        raw_kin.forward(odo.q_cur, 3, x1);
        const geom::Vec3 x2{x1.x - 0.18, x1.y - 0.12, x1.z + 0.06};
        const geom::Vec3 d2{x2.x - x1.x, x2.y - x1.y, x2.z - x1.z};
        const double L2 = std::sqrt(d2.x * d2.x + d2.y * d2.y + d2.z * d2.z);

        axis::CartesianTakeoverPlan ref_seg2{};
        double q_base_seed[3] = {odo.q_cur[0], odo.q_cur[1], odo.q_cur[2]};
        if(ctx_out != nullptr) {
            axis::CartesianTakeoverInput rin{};
            rin.kinematics = &raw_kin;
            rin.differential = &raw_diff;
            rin.min_singularity_margin = 0.10;
            rin.joint_count = 3;
            rin.start_point = x1;
            rin.unit_direction = {d2.x / L2, d2.y / L2, d2.z / L2};
            rin.path_length = L2;
            rin.has_path_delta = true;
            rin.path_delta = d2;
            rin.has_continuous_seed = false;
            for(std::size_t i = 0; i < 3; ++i) {
                rin.start_joints[i] = odo.q_cur[i];
                rin.captured_velocity[i] = odo.v(i);
                rin.captured_acceleration[i] = odo.a(i);
                rin.member_limits[i] = a[i].motion_limits();
            }
            rin.base_command_limits = {0.018, 0.0035, 0.0042, 0.0022};
            rin.max_tcp_tube = g.cartesian_takeover_tcp_tube_limit();
            axis::CartesianTakeoverCallCounts pv{}, pc{};
            if(axis::CartesianTakeoverPlanner::prevalidate_base_line(
                   rin, pv, &rin.prevalidated_grid) != rt::ErrorCode::ok) {
                return false;
            }
            rin.has_prevalidated_grid = true;
            if(axis::CartesianTakeoverPlanner::plan(rin, ref_seg2, pc) != rt::ErrorCode::ok) {
                return false;
            }
        }

        if(!g.submit_linear(make_cart_line(3, x2.x, x2.y, x2.z,
                                           0.018, 0.0035, 0.0042, 0.0022))) {
            return false;
        }
        if(!g.cartesian_connector_active()) return false;
        for(int k = 1; k <= 3; ++k) {
            g.cycle();
            odo.step(a);
            if(ctx_out != nullptr) {
                const double sk =
                    otg::sample(ref_seg2.base_profile, rt::CycleTick::from_cycles(k)).position;
                const geom::Vec3 xbk =
                    axis::CartesianTakeoverPlanner::eval_line_point(x1, d2, L2, sk);
                double qb[3] = {};
                if(raw_kin.inverse(xbk, q_base_seed, 3, qb) != rt::ErrorCode::ok) return false;
                for(std::size_t i = 0; i < 3; ++i) q_base_seed[i] = qb[i];
            }
        }
        if(ctx_out != nullptr) {
            ctx_out->seg_start = x1;
            ctx_out->seg_delta = d2;
            ctx_out->seg_length = L2;
            ctx_out->seg_plan = ref_seg2;
            ctx_out->live_base_joints = {q_base_seed[0], q_base_seed[1], q_base_seed[2]};
            ctx_out->live_tick = 3;
        }
        return g.cartesian_connector_active();
    };

    // 6A. Control gates (interrupt, override, blend -> unsupported) + Feasible GroupStop
    //     with full replay consistency <= 1e-14, TCP tube match <= 1e-12, and +2 post-arrival ticks
    {
        axis::AxisModel a[3];
        axis::AxisGroup g;
        OdometerTracker odo;
        ActiveConnectorContext ctx{};
        if(!make_active_connector(a, g, odo, &ctx)) return fail("stop_feasible: setup");

        if(g.interrupt(0.004, 0.002) != rt::ErrorCode::unsupported) {
            return fail("stop_gates: interrupt not unsupported during cart connector");
        }
        if(g.set_group_override(0.5) != rt::ErrorCode::unsupported) {
            return fail("stop_gates: set_group_override not unsupported during cart connector");
        }
        // Blending onto active Cartesian connector must return unsupported
        geom::Vec3 xnow{};
        raw_kin.forward(odo.q_cur, 3, xnow);
        axis::GroupCommand blend = make_cart_line(
            3, xnow.x + 0.10, xnow.y + 0.10, xnow.z,
            0.018, 0.0035, 0.0042, 0.0022, axis::BufferMode::blending_low);
        blend.transition_mode = axis::TransitionMode::max_corner_deviation;
        blend.transition_parameter = 0.01;
        const auto bres = g.submit_linear(blend);
        if(bres || bres.error() != rt::ErrorCode::unsupported) {
            return fail("stop_gates: blend onto active cart connector not rejected");
        }

        // Mirror CartesianTakeoverPlanner::plan_stop() at live_tick == 3
        axis::CartesianTakeoverStopInput sin{};
        sin.kinematics = &raw_kin;
        sin.min_singularity_margin = 0.10;
        sin.joint_count = 3;
        sin.start_point = ctx.seg_start;
        sin.unit_direction = {
            ctx.seg_delta.x / ctx.seg_length,
            ctx.seg_delta.y / ctx.seg_length,
            ctx.seg_delta.z / ctx.seg_length};
        sin.path_length = ctx.seg_length;
        sin.has_path_delta = true;
        sin.path_delta = ctx.seg_delta;
        sin.live_base_state = otg::sample(
            ctx.seg_plan.base_profile, rt::CycleTick::from_cycles(ctx.live_tick));
        for(std::size_t i = 0; i < 3; ++i) {
            sin.live_base_joints[i] = ctx.live_base_joints[i];
            sin.live_output_joints[i] = odo.q_cur[i];
            sin.captured_velocity[i] = odo.v(i);
            sin.captured_acceleration[i] = odo.a(i);
            sin.live_residuals[i] =
                ctx.seg_plan.residual_profiles[i].segment_count() > 0
                    ? otg::sample(ctx.seg_plan.residual_profiles[i],
                                  rt::CycleTick::from_cycles(ctx.live_tick))
                    : otg::State1D{};
            sin.member_limits[i] = a[i].motion_limits();
        }
        sin.base_stop_limits = {
            std::max(0.018, std::fabs(sin.live_base_state.velocity)),
            0.0035, 0.005, 0.003};
        sin.max_tcp_tube = g.cartesian_takeover_tcp_tube_limit();
        axis::CartesianTakeoverStopPlan ref_stop{};
        if(axis::CartesianTakeoverPlanner::plan_stop(sin, ref_stop) != rt::ErrorCode::ok) {
            return fail("stop_feasible: reference plan_stop failed");
        }

        // Feasible GroupStop: smooth, replay-verified braking to standby
        double v_prev[3] = {odo.v(0), odo.v(1), odo.v(2)};
        double a_prev[3] = {odo.a(0), odo.a(1), odo.a(2)};
        double q_prev[3] = {odo.q_cur[0], odo.q_cur[1], odo.q_cur[2]};
        double q_base_ref[3] = {
            ctx.live_base_joints[0], ctx.live_base_joints[1], ctx.live_base_joints[2]};

        const rt::ErrorCode stop_rc = g.stop(0.005, 0.003);
        if(stop_rc != rt::ErrorCode::ok || g.status() != axis::GroupStatus::stopping) {
            return fail("stop_feasible: stop did not enter stopping");
        }
        const double reported_stop_tube = g.cartesian_connector_tcp_tube();
        if(reported_stop_tube < 0.0 ||
           reported_stop_tube > g.cartesian_takeover_tcp_tube_limit() + 1e-12) {
            return fail("stop_feasible: reported stop TCP tube out of range");
        }

        double measured_stop_tube = 0.0;
        double max_stop_replay_diff = 0.0;
        std::int64_t stop_tick = 0;
        for(int k = 0; k < 5000; ++k) {
            g.cycle();
            ++stop_tick;
            odo.step(a);
            if(g.status() == axis::GroupStatus::errorstop) return fail("stop_feasible: errorstop");

            const double s_k =
                ref_stop.base_profile.segment_count() > 0
                    ? otg::sample(ref_stop.base_profile,
                                  rt::CycleTick::from_cycles(stop_tick)).position
                    : sin.live_base_state.position;
            const double sc = std::min(std::max(s_k, 0.0), ctx.seg_length);
            const geom::Vec3 x_base_k = axis::CartesianTakeoverPlanner::eval_line_point(
                ctx.seg_start, ctx.seg_delta, ctx.seg_length, sc);
            double qb_cur[3] = {};
            if(raw_kin.inverse(x_base_k, q_base_ref, 3, qb_cur) != rt::ErrorCode::ok) {
                return fail("stop_feasible: reference stop replay IK failed");
            }

            double q_now_vec[3] = {};
            for(int i = 0; i < 3; ++i) {
                const double q_now = a[i].snapshot().command_position;
                q_now_vec[i] = q_now;
                const auto &ml = a[i].motion_limits();
                if(!axis::CartesianTakeoverPlanner::inside_soft_limits(ml, q_now)) {
                    return fail("stop_feasible: soft limit breached during stop");
                }
                const double vk = q_now - q_prev[i];
                const double ak = vk - v_prev[i];
                const double jk = ak - a_prev[i];
                if(std::fabs(vk) > ml.max_velocity + 1e-9 ||
                   ak > ml.max_acceleration + 1e-9 ||
                   ak < -ml.max_deceleration - 1e-9 ||
                   std::fabs(jk) > ml.max_jerk + 1e-9) {
                    return fail("stop_feasible: v/a/j breached during stop");
                }
                const double r_off =
                    ref_stop.residual_profiles[i].segment_count() > 0
                        ? otg::sample(ref_stop.residual_profiles[i],
                                      rt::CycleTick::from_cycles(stop_tick)).position
                        : 0.0;
                const double diff = std::fabs(q_now - (qb_cur[i] + r_off));
                if(diff > max_stop_replay_diff) max_stop_replay_diff = diff;
                q_base_ref[i] = qb_cur[i];
                v_prev[i] = vk;
                a_prev[i] = ak;
                q_prev[i] = q_now;
            }
            geom::Vec3 x_act{};
            raw_kin.forward(q_now_vec, 3, x_act);
            const double err = kin::detail::norm3_safe(
                x_act.x - x_base_k.x, x_act.y - x_base_k.y, x_act.z - x_base_k.z);
            if(err > measured_stop_tube) measured_stop_tube = err;
            if(raw_kin.singularity_margin(q_prev, 3) < 0.10) {
                return fail("stop_feasible: singularity margin breached during stop");
            }
            if(g.status() == axis::GroupStatus::standby) break;
        }
        if(g.status() != axis::GroupStatus::standby || g.cartesian_connector_active()) {
            return fail("stop_feasible: did not cleanly reach standby");
        }
        // Verify 2 post-arrival idle ticks against member MotionLimits
        for(int idle = 0; idle < 2; ++idle) {
            for(int i = 0; i < 3; ++i) {
                const auto &ml = a[i].motion_limits();
                const double vk = 0.0;
                const double ak = vk - v_prev[i];
                const double jk = ak - a_prev[i];
                if(ak > ml.max_acceleration + 1e-9 ||
                   ak < -ml.max_deceleration - 1e-9 ||
                   std::fabs(jk) > ml.max_jerk + 1e-9) {
                    return fail("stop_feasible: post-arrival stop dynamics violated");
                }
                v_prev[i] = vk;
                a_prev[i] = ak;
            }
        }
        if(max_stop_replay_diff > 1e-14) {
            std::printf("FAIL stop_feasible: replay diff %.3e > 1e-14\n", max_stop_replay_diff);
            return 1;
        }
        if(std::fabs(measured_stop_tube - reported_stop_tube) > 1e-12) {
            std::printf("FAIL stop_feasible: tcp tube mismatch reported=%.6e measured=%.6e\n",
                        reported_stop_tube, measured_stop_tube);
            return 1;
        }
    }

    // 6B. Infeasible GroupStop: freezes at last commanded point without snapping residual to 0
    {
        axis::AxisModel a[3];
        axis::AxisGroup g;
        OdometerTracker odo;
        if(!make_active_connector(a, g, odo)) return fail("stop_infeasible: setup");
        const double frozen_q[3] = {
            a[0].snapshot().command_position,
            a[1].snapshot().command_position,
            a[2].snapshot().command_position};
        // Tiny stop decel/jerk cannot fit in MaxStopCycles or remaining distance -> infeasible freeze
        const rt::ErrorCode stop_rc = g.stop(1.0e-7, 1.0e-9);
        if(stop_rc != rt::ErrorCode::infeasible ||
           g.status() != axis::GroupStatus::standby ||
           g.cartesian_connector_active()) {
            return fail("stop_infeasible: did not freeze cleanly with infeasible");
        }
        for(int i = 0; i < 3; ++i) {
            if(a[i].snapshot().command_position != frozen_q[i]) {
                return fail("stop_infeasible: snapped member position on freeze");
            }
        }
    }

    std::printf("PASS Test 6: Cartesian Connector GroupStop (Feasible & Infeasible Freeze) & Control Gates\n");
    return 0;
}

// ============================================================================
// TEST 7: Fail-Closed Rest-Start Fallback & Scope Exclusions (D03/D05/D07/D14)
// ============================================================================
int test_fallback_and_exclusions()
{
    const double sc[2] = {1.0, 1.0};
    const double off[2] = {0.0, 0.0};
    const kin::CartesianGantry gk(2, sc, off);
    const kin::CartesianGantryDifferential gd(2, sc, off);

    // 7A. Impossible tight TCP tube (1e-5) on 90 deg turn -> clean fail-closed fallback to rest-start
    {
        axis::AxisModel a[2];
        if(!setup_axis(a[0], make_ml(0.02, 0.004, 0.004, 0.002, -4.0, 4.0)) ||
           !setup_axis(a[1], make_ml(0.02, 0.004, 0.004, 0.002, -4.0, 4.0))) {
            return fail("fallback_tube: axis setup");
        }
        axis::AxisGroup g;
        g.add_axis(a[0]); g.add_axis(a[1]);
        g.enable();
        g.set_kinematics(&gk, 0.0);
        g.set_translation_path_differential(&gd);
        if(g.set_cartesian_takeover_tcp_tube_limit(1.0e-5) != rt::ErrorCode::ok) {
            return fail("fallback_tube: set limit");
        }
        g.submit_linear(make_cart_line(2, 1.0, 0.0, 0.0, 0.02, 0.004, 0.004, 0.002));
        for(int k = 0; k < 15; ++k) g.cycle();
        const double x0 = a[0].snapshot().command_position;
        if(!g.submit_linear(make_cart_line(2, x0, 0.5, 0.0, 0.02, 0.004, 0.004, 0.002))) {
            return fail("fallback_tube: target submit");
        }
        if(g.cartesian_connector_active() || g.cartesian_connector_tcp_tube() != 0.0) {
            return fail("fallback_tube: activated despite impossible tube");
        }
        if(run_to_standby(g) < 0 ||
           !near(a[0].snapshot().command_position, x0, 1e-9) ||
           !near(a[1].snapshot().command_position, 0.5, 1e-9)) {
            return fail("fallback_tube: rest-start fallback did not reach target");
        }
    }

    // 7B. Mid-connector soft-limit wall -> fail-closed fallback to rest-start (0 soft-limit violations)
    {
        axis::AxisModel a[2];
        // Wall at x <= 0.290 with slower member decel/jerk (0.0025 / 0.0012):
        // source runs to 0.285 and at x >= 0.250 has +X stopping distance ~0.06
        // (> 0.290 - 0.250 = 0.040), so any smooth +X->+Y connector would cross
        // 0.290 while the target line (x_now -> (x_now, 0.4)) stays inside.
        // Planner MUST reject connector and fall back cleanly to rest-start.
        if(!setup_axis(a[0], make_ml(0.025, 0.004, 0.0025, 0.0012, -4.0, 0.290)) ||
           !setup_axis(a[1], make_ml(0.025, 0.004, 0.004, 0.002, -4.0, 4.0))) {
            return fail("fallback_wall: axis setup");
        }
        axis::AxisGroup g;
        g.add_axis(a[0]); g.add_axis(a[1]);
        g.enable();
        g.set_kinematics(&gk, 0.0);
        g.set_translation_path_differential(&gd);
        g.submit_linear(make_cart_line(2, 0.285, 0.0, 0.0, 0.02, 0.004, 0.004, 0.002));
        while(a[0].snapshot().command_position < 0.245 && g.status() == axis::GroupStatus::moving) {
            g.cycle();
        }
        const double x_now = a[0].snapshot().command_position;
        if(!g.submit_linear(make_cart_line(2, x_now, 0.4, 0.0, 0.02, 0.004, 0.004, 0.002))) {
            return fail("fallback_wall: target submit");
        }
        if(g.cartesian_connector_active()) {
            return fail("fallback_wall: activated despite mid-connector soft-limit wall");
        }
        for(int k = 0; k < 5000; ++k) {
            g.cycle();
            if(a[0].snapshot().command_position > 0.290 + 1e-9) {
                return fail("fallback_wall: soft limit violated");
            }
            if(g.status() == axis::GroupStatus::standby) break;
        }
        if(g.status() != axis::GroupStatus::standby) return fail("fallback_wall: did not settle");
    }

    // 7C. Cartesian ARC target & 7D. Dynamic PCS target excluded even with companion bound
    {
        const double sc3[3] = {1.0, 1.0, 1.0};
        const double off3[3] = {0.0, 0.0, 0.0};
        const kin::CartesianGantry gk3(3, sc3, off3);
        const kin::CartesianGantryDifferential gd3(3, sc3, off3);
        axis::AxisModel a[3];
        axis::AxisGroup g;
        for(int i = 0; i < 3; ++i) {
            if(!setup_axis(a[i], make_ml(0.05, 0.01, 0.01, 0.01, -4.0, 4.0))) {
                return fail("excl_arc: axis setup");
            }
            g.add_axis(a[i]);
        }
        g.enable();
        g.set_kinematics(&gk3, 0.0);
        g.set_translation_path_differential(&gd3);
        g.submit_linear(make_cart_line(3, 1.0, 0.0, 0.0, 0.02, 0.004, 0.004, 0.002));
        for(int k = 0; k < 20; ++k) g.cycle();
        // Submit Cartesian circular arc aborting target
        axis::GroupCommand arc{};
        arc.target.size = 3;
        arc.aux.size = 3;
        const double sx = a[0].snapshot().command_position;
        arc.aux.value[0] = sx + 0.5 * std::sqrt(0.5);
        arc.aux.value[1] = 0.5 * (1.0 - std::sqrt(0.5));
        arc.aux.value[2] = 0.0;
        arc.target.value[0] = sx + 0.5;
        arc.target.value[1] = 0.5;
        arc.target.value[2] = 0.0;
        arc.velocity = 0.02; arc.acceleration = 0.004;
        arc.deceleration = 0.004; arc.jerk = 0.002;
        arc.coord_system = axis::CoordSystem::mcs;
        arc.interpolation_space = axis::InterpolationSpace::cartesian;
        arc.path_choice = axis::CircPathChoice::counter_clockwise;
        arc.buffer_mode = axis::BufferMode::aborting;
        if(!g.submit_circular(arc)) return fail("excl_arc: submit");
        if(g.cartesian_connector_active() || g.cartesian_connector_tcp_tube() != 0.0) {
            return fail("excl_arc: ARC target activated Cartesian takeover connector");
        }
    }

    // 7D. Dynamic PCS (conveyor tracking) Cartesian LINE target excluded
    {
        const double sc3[3] = {1.0, 1.0, 1.0};
        const double off3[3] = {0.0, 0.0, 0.0};
        const kin::CartesianGantry gk3(3, sc3, off3);
        const kin::CartesianGantryDifferential gd3(3, sc3, off3);
        axis::AxisModel a[3];
        axis::AxisModel conv;
        if(!setup_axis(conv, make_ml(0.05, 0.01, 0.01, 0.01, -10.0, 10.0))) {
            return fail("excl_pcs: conveyor setup");
        }
        axis::AxisGroup g;
        for(int i = 0; i < 3; ++i) {
            if(!setup_axis(a[i], make_ml(0.05, 0.01, 0.01, 0.01, -4.0, 4.0))) {
                return fail("excl_pcs: axis setup");
            }
            g.add_axis(a[i]);
        }
        g.enable();
        g.set_kinematics(&gk3, 0.0);
        g.set_translation_path_differential(&gd3);
        axis::ToolData identity{};
        if(!g.track_conveyor(conv, identity, identity, axis::CoordSystem::pcs,
                             axis::BufferMode::aborting)) {
            return fail("excl_pcs: track_conveyor");
        }
        if(!g.submit_linear(make_cart_line(3, 1.0, 0.0, 0.0, 0.02, 0.004, 0.004, 0.002))) {
            return fail("excl_pcs: mcs source");
        }
        for(int k = 0; k < 12; ++k) {
            conv.cycle();
            g.cycle();
        }
        axis::GroupCommand pcs_tgt = make_cart_line(
            3, a[0].snapshot().command_position, 0.5, 0.0, 0.02, 0.004, 0.004, 0.002);
        pcs_tgt.coord_system = axis::CoordSystem::pcs;
        if(!g.submit_linear(pcs_tgt)) return fail("excl_pcs: pcs submit");
        if(g.cartesian_connector_active() || g.cartesian_connector_tcp_tube() != 0.0) {
            return fail("excl_pcs: dynamic PCS target activated Cartesian takeover connector");
        }
    }

    std::printf("PASS Test 7: Fail-Closed Fallback & Scope Exclusions\n");
    return 0;
}

// ============================================================================
// TEST 8: Codex Round-1 Adversarial Integration Regressions (F1, F2, F3, F6)
// ============================================================================
int test_codex_round1_regressions()
{
    // 8A (R1-F2): Interior soft-limit breach on bound companion MUST be rejected
    // atomically with out_of_range BEFORE abort_motion(), keeping active move alive!
    {
        const kin::Scara raw_kin(1.0, 1.0, false);
        const kin::ScaraDifferential raw_diff(1.0, 1.0, false);
        axis::AxisModel a[2];
        if(!setup_axis(a[0], make_ml(0.05, 0.01, 0.01, 0.005, -3.14, 3.14)) ||
           !setup_axis(a[1], make_ml(0.05, 0.01, 0.01, 0.005, -3.14, 1.50))) {
            return fail("r1_f2: axis setup");
        }
        axis::AxisGroup g;
        g.add_axis(a[0]); g.add_axis(a[1]);
        g.enable();
        if(g.set_kinematics(&raw_kin, 0.01) != rt::ErrorCode::ok ||
           g.set_translation_path_differential(&raw_diff) != rt::ErrorCode::ok) {
            return fail("r1_f2: group setup");
        }
        // Approach to (1.4, -0.6) on +elbow branch (q2 = acos((1.4^2+0.6^2-2)/2) ~ 1.409 <= 1.50)
        double q_init[2] = {};
        const double q_seed[2] = {-1.1, 1.4};
        if(raw_kin.inverse({1.4, -0.6, 0.0}, q_seed, 2, q_init) != rt::ErrorCode::ok) {
            return fail("r1_f2: inverse start");
        }
        axis::GroupCommand approach{};
        approach.target.size = 2;
        approach.target.value[0] = q_init[0];
        approach.target.value[1] = q_init[1];
        approach.velocity = 0.04; approach.acceleration = 0.008;
        approach.deceleration = 0.008; approach.jerk = 0.004;
        if(!g.submit_linear(approach) || run_to_standby(g) < 0) {
            return fail("r1_f2: approach");
        }

        // Source Cartesian LINE: (1.4, -0.6) -> (1.4, -0.47) (entirely within q2 <= 1.50)
        if(!g.submit_linear(make_cart_line(2, 1.4, -0.47, 0.0, 0.005, 0.001, 0.001, 0.0005))) {
            return fail("r1_f2: source submit");
        }
        // Advance until near y ~ -0.525 while still moving
        for(int k = 0; k < 40; ++k) {
            g.cycle();
            const double q_now[2] = {
                a[0].snapshot().command_position, a[1].snapshot().command_position};
            geom::Vec3 x_now{};
            raw_kin.forward(q_now, 2, x_now);
            if(x_now.y >= -0.53) break;
        }
        if(g.status() != axis::GroupStatus::moving) {
            return fail("r1_f2: source unexpectedly stopped");
        }

        // Submit illegal Aborting target (1.4, +0.525): endpoints legal, midpoint q2 ~ 1.591 > 1.50!
        const auto bad = g.submit_linear(
            make_cart_line(2, 1.4, 0.525, 0.0, 0.005, 0.001, 0.001, 0.0005));
        if(bad || bad.error() != rt::ErrorCode::out_of_range) {
            return fail("r1_f2: interior soft-limit breach not rejected with out_of_range");
        }
        if(g.status() != axis::GroupStatus::moving || g.cartesian_connector_active()) {
            return fail("r1_f2: rejected submit disrupted active motion");
        }
        // Verify original motion completes cleanly to (1.4, -0.47) with q2 <= 1.50 everywhere
        for(int k = 0; k < 5000; ++k) {
            g.cycle();
            if(a[1].snapshot().command_position > 1.50 + 1e-9) {
                return fail("r1_f2: q2 soft limit breached while finishing source");
            }
            if(g.status() == axis::GroupStatus::standby) break;
        }
        if(g.status() != axis::GroupStatus::standby) {
            return fail("r1_f2: source did not finish cleanly");
        }
        const double q_end[2] = {
            a[0].snapshot().command_position, a[1].snapshot().command_position};
        geom::Vec3 x_end{};
        raw_kin.forward(q_end, 2, x_end);
        if(!near(x_end.x, 1.4, 1e-9) || !near(x_end.y, -0.47, 1e-9)) {
            return fail("r1_f2: source did not reach original target (1.4, -0.47)");
        }
    }

    // 8B (R1-F3): Active Cartesian connector read_cartesian_twist in ACS, MCS, and PCS
    // (1) 2D Negative-Scale Gantry orthogonal takeover: verifies transverse residual velocity
    {
        const double sc[2] = {1.5, -0.8};
        const double off[2] = {0.25, -0.15};
        const kin::CartesianGantry raw_kin(2, sc, off);
        const kin::CartesianGantryDifferential raw_diff(2, sc, off);
        axis::AxisModel a[2];
        if(!setup_axis(a[0], make_ml(0.016, 0.0035, 0.0045, 0.0022, -4.0, 4.0)) ||
           !setup_axis(a[1], make_ml(0.028, 0.0060, 0.0075, 0.0038, -4.0, 4.0))) {
            return fail("r1_f3_gantry: axis setup");
        }
        axis::AxisGroup g;
        g.add_axis(a[0]); g.add_axis(a[1]);
        g.enable();
        g.set_kinematics(&raw_kin, 0.0);
        g.set_translation_path_differential(&raw_diff);
        OdometerTracker odo;
        odo.init(a, 2);

        g.submit_linear(make_cart_line(2, 1.45, -0.15, 0.0, 0.018, 0.0035, 0.0045, 0.0022));
        for(int k = 0; k < 15; ++k) { g.cycle(); odo.step(a); }
        geom::Vec3 x0{};
        raw_kin.forward(odo.q_cur, 2, x0);
        const geom::Vec3 x1{x0.x, x0.y + 0.5, 0.0};
        const geom::Vec3 dvec{x1.x - x0.x, x1.y - x0.y, 0.0};
        const double L = 0.5;

        axis::CartesianTakeoverInput rin{};
        rin.kinematics = &raw_kin;
        rin.differential = &raw_diff;
        rin.min_singularity_margin = 0.0;
        rin.joint_count = 2;
        rin.start_point = x0;
        rin.unit_direction = {0.0, 1.0, 0.0};
        rin.path_length = L;
        rin.has_path_delta = true;
        rin.path_delta = dvec;
        rin.has_continuous_seed = false;
        for(std::size_t i = 0; i < 2; ++i) {
            rin.start_joints[i] = odo.q_cur[i];
            rin.captured_velocity[i] = odo.v(i);
            rin.captured_acceleration[i] = odo.a(i);
            rin.member_limits[i] = a[i].motion_limits();
        }
        rin.base_command_limits = {0.018, 0.0035, 0.0045, 0.0022};
        rin.max_tcp_tube = g.cartesian_takeover_tcp_tube_limit();
        axis::CartesianTakeoverCallCounts pv{}, pc{};
        if(axis::CartesianTakeoverPlanner::prevalidate_base_line(
               rin, pv, &rin.prevalidated_grid) != rt::ErrorCode::ok) {
            return fail("r1_f3_gantry: ref prevalidate");
        }
        rin.has_prevalidated_grid = true;
        axis::CartesianTakeoverPlan ref{};
        if(axis::CartesianTakeoverPlanner::plan(rin, ref, pc) != rt::ErrorCode::ok) {
            return fail("r1_f3_gantry: ref plan");
        }

        if(!g.submit_linear(make_cart_line(2, x1.x, x1.y, 0.0, 0.018, 0.0035, 0.0045, 0.0022)) ||
           !g.cartesian_connector_active()) {
            return fail("r1_f3_gantry: submit");
        }
        bool saw_nonzero_transverse = false;
        for(int k = 0; k <= 3; ++k) {
            if(k > 0) {
                g.cycle();
                odo.step(a);
            }
            if(!g.cartesian_connector_active()) break;
            const double s_dot = otg::sample(ref.base_profile, rt::CycleTick::from_cycles(k)).velocity;
            const double r0_dot =
                ref.residual_profiles[0].segment_count() > 0
                    ? otg::sample(ref.residual_profiles[0], rt::CycleTick::from_cycles(k)).velocity
                    : 0.0;
            const double r1_dot =
                ref.residual_profiles[1].segment_count() > 0
                    ? otg::sample(ref.residual_profiles[1], rt::CycleTick::from_cycles(k)).velocity
                    : 0.0;
            // Base direction is +Y -> q_s = (0, 1/sc[1]). Composite dq = (r0_dot, s_dot/sc[1] + r1_dot)
            const double dq0_exp = r0_dot;
            const double dq1_exp = s_dot / sc[1] + r1_dot;
            const double vx_exp = sc[0] * dq0_exp;
            const double vy_exp = sc[1] * dq1_exp;

            axis::CartesianTwist tw_acs{}, tw_mcs{}, tw_pcs{};
            if(g.read_cartesian_twist(axis::CoordSystem::acs, axis::PositionSource::command, tw_acs) != rt::ErrorCode::ok ||
               g.read_cartesian_twist(axis::CoordSystem::mcs, axis::PositionSource::command, tw_mcs) != rt::ErrorCode::ok ||
               g.read_cartesian_twist(axis::CoordSystem::pcs, axis::PositionSource::command, tw_pcs) != rt::ErrorCode::ok) {
                return fail("r1_f3_gantry: read_cartesian_twist failed");
            }
            if(!near(tw_acs.linear.x, dq0_exp, 1e-9) || !near(tw_acs.linear.y, dq1_exp, 1e-9) ||
               !near(tw_mcs.linear.x, vx_exp, 1e-9) || !near(tw_mcs.linear.y, vy_exp, 1e-9) ||
               !near(tw_pcs.linear.x, vx_exp, 1e-9) || !near(tw_pcs.linear.y, vy_exp, 1e-9)) {
                return fail("r1_f3_gantry: twist mismatch against composite residual velocity");
            }
            if(std::fabs(vx_exp) > 1e-4 && std::fabs(tw_mcs.linear.x) > 1e-4) {
                saw_nonzero_transverse = true;
            }
        }
        if(!saw_nonzero_transverse) {
            return fail("r1_f3_gantry: did not observe nonzero transverse residual twist");
        }
    }

    // (2) 3D SCARA oblique takeover with rotated static workpiece PCS frame + twist during stop
    {
        const double l1 = 0.65, l2 = 0.50;
        const kin::Scara raw_kin(l1, l2, true);
        const kin::ScaraDifferential raw_diff(l1, l2, true);
        axis::AxisModel a[3];
        if(!setup_axis(a[0], make_ml(0.075, 0.013, 0.015, 0.009, -3.1, 3.1)) ||
           !setup_axis(a[1], make_ml(0.075, 0.013, 0.015, 0.009, -3.1, 3.1)) ||
           !setup_axis(a[2], make_ml(0.032, 0.006, 0.007, 0.0045, -1.2, 1.2))) {
            return fail("r1_f3_scara: axis setup");
        }
        axis::AxisGroup g;
        g.add_axis(a[0]); g.add_axis(a[1]); g.add_axis(a[2]);
        g.enable();
        g.set_kinematics(&raw_kin, 0.10);
        g.set_translation_path_differential(&raw_diff);
        const double rot_z = 0.61;
        if(g.set_workpiece_frame(0.12, -0.08, 0.03, rot_z) != rt::ErrorCode::ok) {
            return fail("r1_f3_scara: set_workpiece_frame");
        }
        axis::GroupCommand approach{};
        approach.target.size = 3;
        approach.target.value[0] = 0.25; approach.target.value[1] = 1.10; approach.target.value[2] = 0.0;
        approach.velocity = 0.05; approach.acceleration = 0.01;
        approach.deceleration = 0.01; approach.jerk = 0.008;
        if(!g.submit_linear(approach) || run_to_standby(g) < 0) {
            return fail("r1_f3_scara: approach");
        }
        OdometerTracker odo;
        odo.init(a, 3);
        geom::Vec3 x0{};
        raw_kin.forward(odo.q_cur, 3, x0);
        g.submit_linear(make_cart_line(3, x0.x - 0.28, x0.y + 0.24, 0.15,
                                       0.018, 0.0035, 0.0042, 0.0022));
        for(int k = 0; k < 14; ++k) { g.cycle(); odo.step(a); }

        geom::Vec3 x1{};
        raw_kin.forward(odo.q_cur, 3, x1);
        const geom::Vec3 x2{x1.x - 0.18, x1.y - 0.12, x1.z + 0.06};
        const geom::Vec3 dvec{x2.x - x1.x, x2.y - x1.y, x2.z - x1.z};
        const double L = std::sqrt(dvec.x * dvec.x + dvec.y * dvec.y + dvec.z * dvec.z);
        const geom::Vec3 udir{dvec.x / L, dvec.y / L, dvec.z / L};

        axis::CartesianTakeoverInput rin{};
        rin.kinematics = &raw_kin;
        rin.differential = &raw_diff;
        rin.min_singularity_margin = 0.10;
        rin.joint_count = 3;
        rin.start_point = x1;
        rin.unit_direction = udir;
        rin.path_length = L;
        rin.has_path_delta = true;
        rin.path_delta = dvec;
        rin.has_continuous_seed = false;
        for(std::size_t i = 0; i < 3; ++i) {
            rin.start_joints[i] = odo.q_cur[i];
            rin.captured_velocity[i] = odo.v(i);
            rin.captured_acceleration[i] = odo.a(i);
            rin.member_limits[i] = a[i].motion_limits();
        }
        rin.base_command_limits = {0.018, 0.0035, 0.0042, 0.0022};
        rin.max_tcp_tube = g.cartesian_takeover_tcp_tube_limit();
        axis::CartesianTakeoverCallCounts pv{}, pc{};
        if(axis::CartesianTakeoverPlanner::prevalidate_base_line(
               rin, pv, &rin.prevalidated_grid) != rt::ErrorCode::ok) {
            return fail("r1_f3_scara: ref prevalidate");
        }
        rin.has_prevalidated_grid = true;
        axis::CartesianTakeoverPlan ref{};
        if(axis::CartesianTakeoverPlanner::plan(rin, ref, pc) != rt::ErrorCode::ok) {
            return fail("r1_f3_scara: ref plan");
        }

        if(!g.submit_linear(make_cart_line(3, x2.x, x2.y, x2.z, 0.018, 0.0035, 0.0042, 0.0022)) ||
           !g.cartesian_connector_active()) {
            return fail("r1_f3_scara: submit");
        }
        double q_base[3] = {odo.q_cur[0], odo.q_cur[1], odo.q_cur[2]};
        const double cz = std::cos(rot_z);
        const double sz = std::sin(rot_z);
        for(int k = 0; k <= 3; ++k) {
            if(k > 0) {
                g.cycle();
                odo.step(a);
                const double sk = otg::sample(ref.base_profile, rt::CycleTick::from_cycles(k)).position;
                const geom::Vec3 xbk = axis::CartesianTakeoverPlanner::eval_line_point(x1, dvec, L, sk);
                double qb_next[3] = {};
                if(raw_kin.inverse(xbk, q_base, 3, qb_next) != rt::ErrorCode::ok) {
                    return fail("r1_f3_scara: ref base IK");
                }
                for(int i = 0; i < 3; ++i) q_base[i] = qb_next[i];
            }
            if(!g.cartesian_connector_active()) break;
            const otg::State1D bs = otg::sample(ref.base_profile, rt::CycleTick::from_cycles(k));
            const geom::Vec3 xbk = axis::CartesianTakeoverPlanner::eval_line_point(x1, dvec, L, bs.position);
            double qs[3] = {}, qss[3] = {};
            if(raw_diff.line_derivatives(xbk, udir, q_base, 3, qs, qss) != rt::ErrorCode::ok) {
                return fail("r1_f3_scara: ref diff");
            }
            double dq_exp[3] = {};
            for(int i = 0; i < 3; ++i) {
                const double rd =
                    ref.residual_profiles[i].segment_count() > 0
                        ? otg::sample(ref.residual_profiles[i], rt::CycleTick::from_cycles(k)).velocity
                        : 0.0;
                dq_exp[i] = qs[i] * bs.velocity + rd;
            }
            // Exact analytical SCARA Jacobian at live q_out
            const double q1 = a[0].snapshot().command_position;
            const double q2 = a[1].snapshot().command_position;
            const double s1 = std::sin(q1), c1 = std::cos(q1);
            const double s12 = std::sin(q1 + q2), c12 = std::cos(q1 + q2);
            const double vx_mcs = (-l1 * s1 - l2 * s12) * dq_exp[0] + (-l2 * s12) * dq_exp[1];
            const double vy_mcs = (l1 * c1 + l2 * c12) * dq_exp[0] + (l2 * c12) * dq_exp[1];
            const double vz_mcs = dq_exp[2];
            // Rotate MCS -> PCS by R_z(-rot_z)
            const double vx_pcs = cz * vx_mcs + sz * vy_mcs;
            const double vy_pcs = -sz * vx_mcs + cz * vy_mcs;
            const double vz_pcs = vz_mcs;

            axis::CartesianTwist tw_acs{}, tw_mcs{}, tw_pcs{};
            if(g.read_cartesian_twist(axis::CoordSystem::acs, axis::PositionSource::command, tw_acs) != rt::ErrorCode::ok ||
               g.read_cartesian_twist(axis::CoordSystem::mcs, axis::PositionSource::command, tw_mcs) != rt::ErrorCode::ok ||
               g.read_cartesian_twist(axis::CoordSystem::pcs, axis::PositionSource::command, tw_pcs) != rt::ErrorCode::ok) {
                return fail("r1_f3_scara: read_cartesian_twist failed");
            }
            if(!near(tw_acs.linear.x, dq_exp[0], 1e-8) ||
               !near(tw_acs.linear.y, dq_exp[1], 1e-8) ||
               !near(tw_acs.linear.z, dq_exp[2], 1e-8) ||
               !near(tw_mcs.linear.x, vx_mcs, 1e-8) ||
               !near(tw_mcs.linear.y, vy_mcs, 1e-8) ||
               !near(tw_mcs.linear.z, vz_mcs, 1e-8) ||
               !near(tw_pcs.linear.x, vx_pcs, 1e-8) ||
               !near(tw_pcs.linear.y, vy_pcs, 1e-8) ||
               !near(tw_pcs.linear.z, vz_pcs, 1e-8)) {
                return fail("r1_f3_scara: ACS/MCS/PCS twist mismatch on curved SCARA");
            }
        }
        // Also check read_cartesian_twist succeeds cleanly during active GroupStop
        if(g.stop(0.005, 0.003) != rt::ErrorCode::ok) {
            return fail("r1_f3_scara: stop failed");
        }
        g.cycle();
        axis::CartesianTwist tw_stop{};
        if(g.read_cartesian_twist(axis::CoordSystem::mcs, axis::PositionSource::command, tw_stop) != rt::ErrorCode::ok ||
           !std::isfinite(tw_stop.linear.x) || !std::isfinite(tw_stop.linear.y)) {
            return fail("r1_f3_scara: read_cartesian_twist failed during connector stop");
        }
    }

    // 8C (R1-F6): 1e6-scaled Negative-Scale Gantry oblique takeover must achieve <= 1e-14 replay match!
    {
        constexpr double S = 1.0e6;
        const double sc[2] = {1.5, -0.8};
        const double off[2] = {0.25 * S, -0.15 * S};
        const kin::CartesianGantry raw_kin(2, sc, off);
        const kin::CartesianGantryDifferential raw_diff(2, sc, off);
        const CountingKinematics ckin(raw_kin);
        const CountingDifferential cdiff(raw_diff);

        axis::AxisModel a[2];
        if(!setup_axis(a[0], make_ml(0.016 * S, 0.0035 * S, 0.0045 * S, 0.0022 * S, -4.0 * S, 4.0 * S)) ||
           !setup_axis(a[1], make_ml(0.028 * S, 0.0060 * S, 0.0075 * S, 0.0038 * S, -4.0 * S, 4.0 * S))) {
            return fail("r1_f6: axis setup");
        }
        axis::AxisGroup g;
        g.add_axis(a[0]); g.add_axis(a[1]);
        g.enable();
        g.set_kinematics(&ckin, 0.0);
        g.set_translation_path_differential(&cdiff);
        if(g.set_cartesian_takeover_tcp_tube_limit(0.05 * S) != rt::ErrorCode::ok) {
            return fail("r1_f6: set tube");
        }
        OdometerTracker odo;
        odo.init(a, 2);
        if(!g.submit_linear(make_cart_line(2, 1.45 * S, -0.15 * S, 0.0,
                                           0.018 * S, 0.0035 * S, 0.0045 * S, 0.0022 * S))) {
            return fail("r1_f6: source");
        }
        for(int k = 0; k < 15; ++k) { g.cycle(); odo.step(a); }
        geom::Vec3 x_now{};
        raw_kin.forward(odo.q_cur, 2, x_now);
        const axis::GroupCommand tgt = make_cart_line(
            2, x_now.x + 0.4 * S, x_now.y + 0.4 * S, 0.0,
            0.018 * S, 0.0035 * S, 0.0045 * S, 0.0022 * S);
        if(execute_and_audit_takeover(g, a, 2, odo, ckin, cdiff, raw_kin, raw_diff,
                                      0.0, tgt, false, true, true, "r1_f6_gantry_1e6") != 0) {
            return 1;
        }
    }

    // 8D (R1-F1): End-to-End AxisGroup Long Nonlinear SCARA (base_dur > 400 accepted
    // AND exact Codex x->1.999 counterexample safe fallback with zero tail violations!)
    {
        const kin::Scara raw_kin(1.0, 1.0, false);
        const kin::ScaraDifferential raw_diff(1.0, 1.0, false);
        const CountingKinematics ckin(raw_kin);
        const CountingDifferential cdiff(raw_diff);

        // (1) Accepted long nonlinear SCARA (base_dur > 400, H > 0)
        {
            axis::AxisModel a[2];
            if(!setup_axis(a[0], make_ml(0.004, 5.0e-4, 5.0e-4, 3.0e-4, -3.14, 3.14)) ||
               !setup_axis(a[1], make_ml(0.004, 5.0e-4, 5.0e-4, 3.0e-4, -3.14, 3.14))) {
                return fail("r1_f1_accept: axis setup");
            }
            axis::AxisGroup g;
            g.add_axis(a[0]); g.add_axis(a[1]);
            g.enable();
            g.set_kinematics(&ckin, 0.05);
            g.set_translation_path_differential(&cdiff);
            axis::GroupCommand approach{};
            approach.target.size = 2;
            approach.target.value[0] = 0.2; approach.target.value[1] = 1.4;
            approach.velocity = 0.004; approach.acceleration = 5.0e-4;
            approach.deceleration = 5.0e-4; approach.jerk = 3.0e-4;
            if(!g.submit_linear(approach) || run_to_standby(g) < 0) {
                return fail("r1_f1_accept: approach");
            }
            OdometerTracker odo;
            odo.init(a, 2);
            geom::Vec3 x0{};
            raw_kin.forward(odo.q_cur, 2, x0);
            if(!g.submit_linear(make_cart_line(2, x0.x + 0.04, x0.y + 0.03, 0.0,
                                               0.001, 2.0e-4, 2.0e-4, 1.0e-4))) {
                return fail("r1_f1_accept: source");
            }
            for(int k = 0; k < 20; ++k) { g.cycle(); odo.step(a); }
            const axis::GroupCommand tgt = make_cart_line(
                2, 1.82, 0.0, 0.0, 0.002, 2.0e-4, 2.0e-4, 1.0e-4);
            if(execute_and_audit_takeover(g, a, 2, odo, ckin, cdiff, raw_kin, raw_diff,
                                          0.05, tgt, true, true, true, "r1_f1_long_scara") != 0) {
                return 1;
            }
        }

        // (2) Exact Codex x->1.999 counterexample through live AxisGroup:
        //     must NOT accept an unsafe connector and its safe rest-start fallback
        //     must stay strictly within member MotionLimits through standby + 2 idle ticks!
        {
            axis::AxisModel a[2];
            if(!setup_axis(a[0], make_ml(0.001, 1.0e-5, 1.0e-5, 2.0e-6, -3.14, 3.14)) ||
               !setup_axis(a[1], make_ml(0.001, 1.0e-5, 1.0e-5, 2.0e-6, -3.14, 3.14))) {
                return fail("r1_f1_safe_fallback: axis setup");
            }
            axis::AxisGroup g;
            g.add_axis(a[0]); g.add_axis(a[1]);
            g.enable();
            g.set_kinematics(&raw_kin, 0.001);
            g.set_translation_path_differential(&raw_diff);
            // Approach to q = (-0.5, 1.0) -> x ~ (1.755165, 0)
            axis::GroupCommand approach{};
            approach.target.size = 2;
            approach.target.value[0] = -0.5; approach.target.value[1] = 1.0;
            approach.velocity = 0.001; approach.acceleration = 1.0e-5;
            approach.deceleration = 1.0e-5; approach.jerk = 2.0e-6;
            if(!g.submit_linear(approach) || run_to_standby(g) < 0) {
                return fail("r1_f1_safe_fallback: approach");
            }
            // Start moving along +X
            if(!g.submit_linear(make_cart_line(2, 1.85, 0.0, 0.0,
                                               0.0005, 1.0e-5, 1.0e-5, 2.0e-6))) {
                return fail("r1_f1_safe_fallback: source");
            }
            for(int k = 0; k < 25; ++k) g.cycle();
            // Abort toward x = 1.999
            if(!g.submit_linear(make_cart_line(2, 1.999, 0.0, 0.0,
                                               0.0005, 1.0e-5, 1.0e-5, 2.0e-6))) {
                return fail("r1_f1_safe_fallback: target submit");
            }
            if(g.cartesian_connector_active()) {
                return fail("r1_f1_safe_fallback: unexpectedly activated unsafe connector");
            }
            // Audit rest-start trajectory from rest baseline (0, 0) through standby + 2 idle ticks
            double q_prev[2] = {
                a[0].snapshot().command_position, a[1].snapshot().command_position};
            double v_prev[2] = {0.0, 0.0};
            double a_prev[2] = {0.0, 0.0};
            for(int k = 0; k < 30000; ++k) {
                g.cycle();
                if(g.status() == axis::GroupStatus::errorstop) {
                    return fail("r1_f1_safe_fallback: entered errorstop");
                }
                double q_now[2] = {
                    a[0].snapshot().command_position, a[1].snapshot().command_position};
                if(raw_kin.singularity_margin(q_now, 2) < 0.001) {
                    return fail("r1_f1_safe_fallback: singularity margin breached");
                }
                for(int i = 0; i < 2; ++i) {
                    const auto &ml = a[i].motion_limits();
                    const double vk = q_now[i] - q_prev[i];
                    const double ak = vk - v_prev[i];
                    const double jk = ak - a_prev[i];
                    if(std::fabs(vk) > ml.max_velocity + 1e-9 ||
                       ak > ml.max_acceleration + 1e-9 ||
                       ak < -ml.max_deceleration - 1e-9 ||
                       std::fabs(jk) > ml.max_jerk + 1e-9) {
                        return fail("r1_f1_safe_fallback: member MotionLimits violated on tail");
                    }
                    v_prev[i] = vk;
                    a_prev[i] = ak;
                    q_prev[i] = q_now[i];
                }
                if(g.status() == axis::GroupStatus::standby) break;
            }
            if(g.status() != axis::GroupStatus::standby) {
                return fail("r1_f1_safe_fallback: did not reach standby");
            }
            for(int idle = 0; idle < 2; ++idle) {
                for(int i = 0; i < 2; ++i) {
                    const auto &ml = a[i].motion_limits();
                    const double vk = 0.0;
                    const double ak = vk - v_prev[i];
                    const double jk = ak - a_prev[i];
                    if(ak > ml.max_acceleration + 1e-9 ||
                       ak < -ml.max_deceleration - 1e-9 ||
                       std::fabs(jk) > ml.max_jerk + 1e-9) {
                        return fail("r1_f1_safe_fallback: post-arrival stop dynamics violated");
                    }
                    v_prev[i] = vk;
                    a_prev[i] = ak;
                }
            }
            geom::Vec3 x_end{};
            raw_kin.forward(q_prev, 2, x_end);
            if(!near(x_end.x, 1.999, 1e-9) || !near(x_end.y, 0.0, 1e-9)) {
                return fail("r1_f1_safe_fallback: endpoint mismatch");
            }
        }
    }

    std::printf("PASS Test 8: Codex Round-1 Adversarial Integration Regressions (F1, F2, F3, F6)\n");
    return 0;
}

// ============================================================================
// TEST 9: Codex Round-2 Adversarial Integration Regressions (R2-F1..F5)
// ============================================================================
int test_codex_round2_regressions()
{
    // 9A (R2-F1 live AxisGroup): Uncertified custom C3 bump plugin (no
    // line_derivative_bounds override) moving across hidden interior bump at x=6.1
    // MUST be rejected atomically BEFORE abort_motion(), keeping active move alive!
    {
        class SmoothBumpKin final : public kin::Kinematics
        {
        public:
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
                p = {q[0], q[1] - bump(q[0]), 0.0};
                return rt::ErrorCode::ok;
            }
            rt::ErrorCode inverse(geom::Vec3 p, const double *, std::size_t n,
                                  double *q) const override
            {
                if(n != 2 || !q) return rt::ErrorCode::invalid_argument;
                q[0] = p.x;
                q[1] = p.y + bump(p.x);
                return rt::ErrorCode::ok;
            }
            double singularity_margin(const double *, std::size_t) const override { return 1.0; }
        };

        class SmoothBumpDiff final : public kin::TranslationPathDifferential
        {
        public:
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
                qs[0] = d.x;
                qs[1] = d.y + bp * d.x;
                qss[0] = 0.0;
                qss[1] = bpp * d.x * d.x;
                return rt::ErrorCode::ok;
            }
        };

        const SmoothBumpKin bkin;
        const SmoothBumpDiff bdiff;
        axis::AxisModel a[2];
        if(!setup_axis(a[0], make_ml(0.05, 0.01, 0.01, 0.01, -20.0, 20.0)) ||
           !setup_axis(a[1], make_ml(0.05, 0.01, 0.01, 0.01, -0.05, 0.05))) {
            return fail("r2_f1: axis setup");
        }
        axis::AxisGroup g;
        g.add_axis(a[0]); g.add_axis(a[1]);
        g.enable();
        g.set_kinematics(&bkin, 0.0);
        g.set_translation_path_differential(&bdiff);

        // Source Cartesian move (0,0) -> (2,0) (completely away from x=6.1 bump)
        if(!g.submit_linear(make_cart_line(2, 2.0, 0.0, 0.0, 0.02, 0.005, 0.005, 0.002))) {
            return fail("r2_f1: source submit");
        }
        for(int k = 0; k < 15; ++k) g.cycle();
        if(g.status() != axis::GroupStatus::moving) {
            return fail("r2_f1: source stopped early");
        }
        // Submit Cartesian Aborting to (10, 0) crossing hidden bump at x=6.1 (q1=0.1 > 0.05)
        const auto bad = g.submit_linear(make_cart_line(2, 10.0, 0.0, 0.0, 0.02, 0.005, 0.005, 0.002));
        if(bad) {
            return fail("r2_f1: uncertified long C3 bump trajectory was NOT rejected!");
        }
        if(g.status() != axis::GroupStatus::moving || g.cartesian_connector_active()) {
            return fail("r2_f1: rejected uncertified takeover disrupted active move");
        }
        // Verify original source completes cleanly to (2.0, 0.0) with q1 == 0 everywhere
        for(int k = 0; k < 5000; ++k) {
            g.cycle();
            if(std::fabs(a[1].snapshot().command_position) > 0.05 + 1e-9) {
                return fail("r2_f1: soft limit breached while finishing source");
            }
            if(g.status() == axis::GroupStatus::standby) break;
        }
        if(g.status() != axis::GroupStatus::standby ||
           !near(a[0].snapshot().command_position, 2.0, 1e-9) ||
           !near(a[1].snapshot().command_position, 0.0, 1e-9)) {
            return fail("r2_f1: original source did not finish cleanly");
        }
    }

    // 9B (R2-F2 live AxisGroup): Extreme asymmetric decel (L=400, A=0.003, D=2e-7, J=0.001)
    // must NEVER execute an out-of-bounds/overshooting rest-start profile!
    {
        const double sc[2] = {1.0, 1.0};
        const double off[2] = {0.0, 0.0};
        const kin::CartesianGantry gk(2, sc, off);
        const kin::CartesianGantryDifferential gd(2, sc, off);
        axis::AxisModel a[2];
        if(!setup_axis(a[0], make_ml(0.01, 0.003, 2.0e-7, 0.001, -1000.0, 1000.0)) ||
           !setup_axis(a[1], make_ml(0.01, 0.003, 0.003, 0.001, -1000.0, 1000.0))) {
            return fail("r2_f2: axis setup");
        }
        axis::AxisGroup g;
        g.add_axis(a[0]); g.add_axis(a[1]);
        g.enable();
        g.set_kinematics(&gk, 0.0);
        g.set_translation_path_differential(&gd);
        if(g.set_cartesian_takeover_tcp_tube_limit(1.0e-12) != rt::ErrorCode::ok) {
            return fail("r2_f2: set tube");
        }

        // Start joint move to (0, 1), step 20 ticks
        axis::GroupCommand jsrc{};
        jsrc.target.size = 2;
        jsrc.target.value[0] = 0.0; jsrc.target.value[1] = 1.0;
        jsrc.velocity = 0.01; jsrc.acceleration = 0.003;
        jsrc.deceleration = 0.003; jsrc.jerk = 0.001;
        if(!g.submit_linear(jsrc)) return fail("r2_f2: jsrc");
        for(int k = 0; k < 20; ++k) g.cycle();
        const double cur_y = a[1].snapshot().command_position;

        const auto sub = g.submit_linear(
            make_cart_line(2, 400.0, cur_y, 0.0, 0.01, 0.003, 2.0e-7, 0.001));
        if(sub) {
            // If accepted (safe rest-start), EVERY tick must obey member MotionLimits and s in [0, 400]
            double q_prev[2] = {
                a[0].snapshot().command_position, a[1].snapshot().command_position};
            double v_prev[2] = {0.0, 0.0};
            double a_prev[2] = {0.0, 0.0};
            for(int k = 0; k < 250000; ++k) {
                g.cycle();
                if(g.status() == axis::GroupStatus::errorstop) {
                    return fail("r2_f2: entered errorstop");
                }
                const double q_now[2] = {
                    a[0].snapshot().command_position, a[1].snapshot().command_position};
                if(q_now[0] < -1e-6 || q_now[0] > 400.0 + 1e-6) {
                    return fail("r2_f2: position overshot [0, 400] bounds!");
                }
                for(int i = 0; i < 2; ++i) {
                    const auto &ml = a[i].motion_limits();
                    const double vk = q_now[i] - q_prev[i];
                    const double ak = vk - v_prev[i];
                    const double jk = ak - a_prev[i];
                    if(std::fabs(vk) > ml.max_velocity + 1e-9 ||
                       ak > ml.max_acceleration + 1e-9 ||
                       ak < -ml.max_deceleration - 1e-9 ||
                       std::fabs(jk) > ml.max_jerk + 1e-9) {
                        return fail("r2_f2: member MotionLimits violated on asymmetric rest-start!");
                    }
                    v_prev[i] = vk;
                    a_prev[i] = ak;
                    q_prev[i] = q_now[i];
                }
                if(g.status() == axis::GroupStatus::standby) break;
            }
            if(g.status() != axis::GroupStatus::standby ||
               !near(a[0].snapshot().command_position, 400.0, 1e-6) ||
               !near(a[1].snapshot().command_position, cur_y, 1e-6)) {
                return fail("r2_f2: did not finish cleanly at (400, cur_y)");
            }
            for(int idle = 0; idle < 2; ++idle) {
                for(int i = 0; i < 2; ++i) {
                    const auto &ml = a[i].motion_limits();
                    const double ak = 0.0 - v_prev[i];
                    const double jk = ak - a_prev[i];
                    if(ak > ml.max_acceleration + 1e-9 ||
                       ak < -ml.max_deceleration - 1e-9 ||
                       std::fabs(jk) > ml.max_jerk + 1e-9) {
                        return fail("r2_f2: post-arrival stop dynamics violated!");
                    }
                    v_prev[i] = 0.0;
                    a_prev[i] = ak;
                }
            }
        } else {
            // Rejected atomically BEFORE abort_motion(): active joint move must continue cleanly!
            if(g.status() != axis::GroupStatus::moving) {
                return fail("r2_f2: rejected submit aborted active joint move");
            }
            if(run_to_standby(g) < 0 || !near(a[1].snapshot().command_position, 1.0, 1e-9)) {
                return fail("r2_f2: active joint move failed to finish after atomic rejection");
            }
        }
    }

    // 9C (R2-F3 live AxisGroup): Singular SCARA start (sin(q2)==0, min_margin==0)
    // where planner fails before certifying safe_base_limits MUST fail atomically
    // BEFORE abort_motion() instead of launching unverified raw-limit rest-start!
    {
        const kin::Scara raw_kin(1.0, 1.0, false);
        const kin::ScaraDifferential raw_diff(1.0, 1.0, false);
        axis::AxisModel a[2];
        if(!setup_axis(a[0], make_ml(0.001, 1.0e-5, 1.0e-5, 2.0e-6, -3.14, 3.14)) ||
           !setup_axis(a[1], make_ml(0.001, 1.0e-5, 1.0e-5, 2.0e-6, -3.14, 3.14))) {
            return fail("r2_f3: axis setup");
        }
        axis::AxisGroup g;
        g.add_axis(a[0]); g.add_axis(a[1]);
        g.enable();
        g.set_kinematics(&raw_kin, 0.0);
        g.set_translation_path_differential(&raw_diff);

        // Joint linear move (0,0) -> (0.1, 0) keeps q2 == 0 (singular!)
        axis::GroupCommand jsrc{};
        jsrc.target.size = 2;
        jsrc.target.value[0] = 0.1; jsrc.target.value[1] = 0.0;
        jsrc.velocity = 0.001; jsrc.acceleration = 1.0e-5;
        jsrc.deceleration = 1.0e-5; jsrc.jerk = 2.0e-6;
        if(!g.submit_linear(jsrc)) return fail("r2_f3: jsrc");
        for(int k = 0; k < 20; ++k) g.cycle();
        if(g.status() != axis::GroupStatus::moving) return fail("r2_f3: jsrc not moving");

        const double q_before[2] = {
            a[0].snapshot().command_position, a[1].snapshot().command_position};
        geom::Vec3 x_now{};
        raw_kin.forward(q_before, 2, x_now);
        const auto bad = g.submit_linear(
            make_cart_line(2, 0.95 * x_now.x, 0.95 * x_now.y, 0.0,
                           0.001, 1.0e-5, 1.0e-5, 2.0e-6));
        if(bad) {
            return fail("r2_f3: singular SCARA takeover unexpectedly succeeded with unverified rest-start!");
        }
        if(g.status() != axis::GroupStatus::moving || g.cartesian_connector_active() ||
           a[0].snapshot().command_position != q_before[0] ||
           a[1].snapshot().command_position != q_before[1]) {
            return fail("r2_f3: failed singular submit disrupted active motion!");
        }
        // Step remaining joint move and confirm q2 stays 0.0 (no 0.0011547 jump!)
        for(int k = 0; k < 5000; ++k) {
            g.cycle();
            if(std::fabs(a[1].snapshot().command_position) > 1e-12) {
                return fail("r2_f3: q2 moved unexpectedly after rejected singular takeover");
            }
            if(g.status() == axis::GroupStatus::standby) break;
        }
        if(g.status() != axis::GroupStatus::standby ||
           !near(a[0].snapshot().command_position, 0.1, 1e-9)) {
            return fail("r2_f3: original joint move did not finish cleanly");
        }
    }

    // 9D (R2-F4 live AxisGroup): Post-connector set_group_override, stop, interrupt+continue
    // MUST enforce active_safe_limits_ for the entire segment lifetime!
    {
        const kin::Scara raw_kin(1.0, 1.0, false);
        const kin::ScaraDifferential raw_diff(1.0, 1.0, false);

        // (1) Exact Codex accepted long SCARA (cmd.v=0.02 >> member.v=0.004) + override(0.99 / 0.5 / 1.0)
        {
            axis::AxisModel a[2];
            if(!setup_axis(a[0], make_ml(0.004, 5.0e-4, 5.0e-4, 3.0e-4, -3.14, 3.14)) ||
               !setup_axis(a[1], make_ml(0.004, 5.0e-4, 5.0e-4, 3.0e-4, -3.14, 3.14))) {
                return fail("r2_f4_override: axis setup");
            }
            axis::AxisGroup g;
            g.add_axis(a[0]); g.add_axis(a[1]);
            g.enable();
            g.set_kinematics(&raw_kin, 0.05);
            g.set_translation_path_differential(&raw_diff);

            axis::GroupCommand approach{};
            approach.target.size = 2;
            approach.target.value[0] = 0.2; approach.target.value[1] = 1.4;
            approach.velocity = 0.004; approach.acceleration = 5.0e-4;
            approach.deceleration = 5.0e-4; approach.jerk = 3.0e-4;
            if(!g.submit_linear(approach) || run_to_standby(g) < 0) {
                return fail("r2_f4_override: approach");
            }
            OdometerTracker odo;
            odo.init(a, 2);
            geom::Vec3 x0{};
            raw_kin.forward(odo.q_cur, 2, x0);
            if(!g.submit_linear(make_cart_line(2, x0.x + 0.04, x0.y + 0.03, 0.0,
                                               0.001, 2.0e-4, 2.0e-4, 1.0e-4))) {
                return fail("r2_f4_override: source");
            }
            for(int k = 0; k < 20; ++k) { g.cycle(); odo.step(a); }

            // Intentionally high command velocity 0.02 (>> member max 0.004)
            if(!g.submit_linear(make_cart_line(2, 1.82, 0.0, 0.0,
                                               0.02, 2.0e-4, 2.0e-4, 1.0e-4)) ||
               !g.cartesian_connector_active()) {
                return fail("r2_f4_override: takeover submit");
            }

            double q_prev[2] = {odo.q_cur[0], odo.q_cur[1]};
            double v_prev[2] = {odo.v(0), odo.v(1)};
            double a_prev[2] = {odo.a(0), odo.a(1)};
            bool did_99 = false, did_50 = false, did_100 = false;
            for(int k = 1; k <= 20000; ++k) {
                if(k == 199 && !g.cartesian_connector_active()) {
                    if(g.set_group_override(0.99) != rt::ErrorCode::ok) {
                        return fail("r2_f4_override: set_group_override(0.99) failed");
                    }
                    did_99 = true;
                } else if(k == 260 && !g.cartesian_connector_active()) {
                    if(g.set_group_override(0.5) != rt::ErrorCode::ok) {
                        return fail("r2_f4_override: set_group_override(0.5) failed");
                    }
                    did_50 = true;
                } else if(k == 330 && !g.cartesian_connector_active()) {
                    if(g.set_group_override(1.0) != rt::ErrorCode::ok) {
                        return fail("r2_f4_override: set_group_override(1.0) failed");
                    }
                    did_100 = true;
                }
                g.cycle();
                if(g.status() == axis::GroupStatus::errorstop) {
                    return fail("r2_f4_override: entered errorstop");
                }
                const double q_now[2] = {
                    a[0].snapshot().command_position, a[1].snapshot().command_position};
                if(raw_kin.singularity_margin(q_now, 2) < 0.05) {
                    return fail("r2_f4_override: singularity margin breached");
                }
                for(int i = 0; i < 2; ++i) {
                    const auto &ml = a[i].motion_limits();
                    const double vk = q_now[i] - q_prev[i];
                    const double ak = vk - v_prev[i];
                    const double jk = ak - a_prev[i];
                    if(std::fabs(vk) > ml.max_velocity + 1e-9 ||
                       ak > ml.max_acceleration + 1e-9 ||
                       ak < -ml.max_deceleration - 1e-9 ||
                       std::fabs(jk) > ml.max_jerk + 1e-9) {
                        return fail("r2_f4_override: member MotionLimits violated after override!");
                    }
                    v_prev[i] = vk;
                    a_prev[i] = ak;
                    q_prev[i] = q_now[i];
                }
                if(g.status() == axis::GroupStatus::standby) break;
            }
            if(!did_99 || !did_50 || !did_100 || g.status() != axis::GroupStatus::standby) {
                return fail("r2_f4_override: did not complete all override transitions cleanly");
            }
            for(int idle = 0; idle < 2; ++idle) {
                for(int i = 0; i < 2; ++i) {
                    const auto &ml = a[i].motion_limits();
                    const double ak = 0.0 - v_prev[i];
                    const double jk = ak - a_prev[i];
                    if(ak > ml.max_acceleration + 1e-9 ||
                       ak < -ml.max_deceleration - 1e-9 ||
                       std::fabs(jk) > ml.max_jerk + 1e-9) {
                        return fail("r2_f4_override: post-arrival stop dynamics violated");
                    }
                    v_prev[i] = 0.0;
                    a_prev[i] = ak;
                }
            }
            geom::Vec3 x_end{};
            raw_kin.forward(q_prev, 2, x_end);
            if(!near(x_end.x, 1.82, 1e-9) || !near(x_end.y, 0.0, 1e-9)) {
                return fail("r2_f4_override: endpoint mismatch");
            }
        }

        // (2) Exact Codex x->1.999 SCARA safe rest-start: stop() AND interrupt()+continue_motion()
        for(int mode = 0; mode < 2; ++mode) {
            axis::AxisModel a[2];
            if(!setup_axis(a[0], make_ml(0.001, 1.0e-5, 1.0e-5, 2.0e-6, -3.14, 3.14)) ||
               !setup_axis(a[1], make_ml(0.001, 1.0e-5, 1.0e-5, 2.0e-6, -3.14, 3.14))) {
                return fail("r2_f4_stop_int: axis setup");
            }
            axis::AxisGroup g;
            g.add_axis(a[0]); g.add_axis(a[1]);
            g.enable();
            g.set_kinematics(&raw_kin, 0.001);
            g.set_translation_path_differential(&raw_diff);

            axis::GroupCommand approach{};
            approach.target.size = 2;
            approach.target.value[0] = -0.5; approach.target.value[1] = 1.0;
            approach.velocity = 0.001; approach.acceleration = 1.0e-5;
            approach.deceleration = 1.0e-5; approach.jerk = 2.0e-6;
            if(!g.submit_linear(approach) || run_to_standby(g) < 0) {
                return fail("r2_f4_stop_int: approach");
            }
            if(!g.submit_linear(make_cart_line(2, 1.85, 0.0, 0.0,
                                               0.0005, 1.0e-5, 1.0e-5, 2.0e-6))) {
                return fail("r2_f4_stop_int: source");
            }
            for(int k = 0; k < 25; ++k) g.cycle();
            if(!g.submit_linear(make_cart_line(2, 1.999, 0.0, 0.0,
                                               0.0005, 1.0e-5, 1.0e-5, 2.0e-6)) ||
               g.cartesian_connector_active()) {
                return fail("r2_f4_stop_int: expected safe rest-start");
            }

            double q_prev[2] = {
                a[0].snapshot().command_position, a[1].snapshot().command_position};
            double v_prev[2] = {0.0, 0.0};
            double a_prev[2] = {0.0, 0.0};
            bool triggered = false;
            bool resumed = false;
            for(int k = 1; k <= 50000; ++k) {
                if(k == 200 && !triggered) {
                    triggered = true;
                    if(mode == 0) {
                        if(g.stop(1.0e-5, 2.0e-6) != rt::ErrorCode::ok) {
                            return fail("r2_f4_stop: stop() failed");
                        }
                    } else {
                        if(g.interrupt(1.0e-5, 2.0e-6) != rt::ErrorCode::ok) {
                            return fail("r2_f4_interrupt: interrupt() failed");
                        }
                    }
                }
                if(mode == 1 && triggered && !resumed &&
                   g.status() == axis::GroupStatus::interrupted) {
                    // Check 2 idle ticks at interrupted pause point
                    for(int idle = 0; idle < 2; ++idle) {
                        for(int i = 0; i < 2; ++i) {
                            const auto &ml = a[i].motion_limits();
                            const double ak = 0.0 - v_prev[i];
                            const double jk = ak - a_prev[i];
                            if(ak > ml.max_acceleration + 1e-9 ||
                               ak < -ml.max_deceleration - 1e-9 ||
                               std::fabs(jk) > ml.max_jerk + 1e-9) {
                                return fail("r2_f4_interrupt: pause dynamics violated");
                            }
                            v_prev[i] = 0.0;
                            a_prev[i] = ak;
                        }
                    }
                    if(g.continue_motion() != rt::ErrorCode::ok) {
                        return fail("r2_f4_interrupt: continue_motion() failed");
                    }
                    resumed = true;
                }
                g.cycle();
                if(g.status() == axis::GroupStatus::errorstop) {
                    return fail("r2_f4_stop_int: entered errorstop");
                }
                const double q_now[2] = {
                    a[0].snapshot().command_position, a[1].snapshot().command_position};
                if(raw_kin.singularity_margin(q_now, 2) < 0.001) {
                    return fail("r2_f4_stop_int: singularity margin breached");
                }
                for(int i = 0; i < 2; ++i) {
                    const auto &ml = a[i].motion_limits();
                    const double vk = q_now[i] - q_prev[i];
                    const double ak = vk - v_prev[i];
                    const double jk = ak - a_prev[i];
                    if(std::fabs(vk) > ml.max_velocity + 1e-9 ||
                       ak > ml.max_acceleration + 1e-9 ||
                       ak < -ml.max_deceleration - 1e-9 ||
                       std::fabs(jk) > ml.max_jerk + 1e-9) {
                        return fail(mode == 0 ? "r2_f4_stop: member MotionLimits violated!"
                                              : "r2_f4_interrupt: member MotionLimits violated!");
                    }
                    v_prev[i] = vk;
                    a_prev[i] = ak;
                    q_prev[i] = q_now[i];
                }
                if(g.status() == axis::GroupStatus::standby) break;
            }
            if(g.status() != axis::GroupStatus::standby) {
                return fail("r2_f4_stop_int: did not reach standby");
            }
            if(mode == 1 && !resumed) {
                return fail("r2_f4_interrupt: did not pause and resume");
            }
            for(int idle = 0; idle < 2; ++idle) {
                for(int i = 0; i < 2; ++i) {
                    const auto &ml = a[i].motion_limits();
                    const double ak = 0.0 - v_prev[i];
                    const double jk = ak - a_prev[i];
                    if(ak > ml.max_acceleration + 1e-9 ||
                       ak < -ml.max_deceleration - 1e-9 ||
                       std::fabs(jk) > ml.max_jerk + 1e-9) {
                        return fail("r2_f4_stop_int: post-arrival stop dynamics violated");
                    }
                    v_prev[i] = 0.0;
                    a_prev[i] = ak;
                }
            }
            if(mode == 1) {
                geom::Vec3 x_end{};
                raw_kin.forward(q_prev, 2, x_end);
                if(!near(x_end.x, 1.999, 1e-9) || !near(x_end.y, 0.0, 1e-9)) {
                    return fail("r2_f4_interrupt: resumed endpoint mismatch");
                }
            }
        }
    }

    // 9E (R2-F5 live AxisGroup): Tiny-scale (1e-6) Gantry read_cartesian_twist(ACS)
    // must NEVER drop nonzero scaled base joint velocity via 1e-12 deadzone!
    {
        const double sc[2] = {1.5e-6, -0.8e-6};
        const double off[2] = {0.25e-6, -0.15e-6};
        const kin::CartesianGantry gk(2, sc, off);
        const kin::CartesianGantryDifferential gd(2, sc, off);
        axis::AxisModel a[2];
        if(!setup_axis(a[0], make_ml(0.015, 0.003, 0.0042, 0.002, -4.0, 4.0)) ||
           !setup_axis(a[1], make_ml(0.026, 0.0052, 0.0072, 0.0034, -4.0, 4.0))) {
            return fail("r2_f5: axis setup");
        }
        axis::AxisGroup g;
        g.add_axis(a[0]); g.add_axis(a[1]);
        g.enable();
        g.set_kinematics(&gk, 0.0);
        g.set_translation_path_differential(&gd);
        if(g.set_cartesian_takeover_tcp_tube_limit(5.0e-8) != rt::ErrorCode::ok) {
            return fail("r2_f5: set tube");
        }

        // Source along +X (so axis 1 starts at rest), then orthogonal abort along +Y
        // with tiny Cartesian command velocity ~9e-10 (so s_dot on tick 1 is << 1e-12!)
        if(!g.submit_linear(make_cart_line(2, 0.25e-6 + 5.0e-7, -0.15e-6, 0.0,
                                           9.0e-10, 3.5e-9, 4.5e-9, 2.2e-9))) {
            return fail("r2_f5: source");
        }
        for(int k = 0; k < 15; ++k) g.cycle();
        const double q_now[2] = {
            a[0].snapshot().command_position, a[1].snapshot().command_position};
        geom::Vec3 x_now{};
        gk.forward(q_now, 2, x_now);
        if(!g.submit_linear(make_cart_line(2, x_now.x, x_now.y + 4.0e-7, 0.0,
                                           9.0e-10, 3.5e-9, 4.5e-9, 2.2e-9)) ||
           !g.cartesian_connector_active()) {
            return fail("r2_f5: takeover submit");
        }
        bool saw_nonzero_acs_y = false;
        for(int k = 1; k <= 3; ++k) {
            g.cycle();
            if(!g.cartesian_connector_active()) break;
            axis::CartesianTwist tw_acs{}, tw_mcs{};
            if(g.read_cartesian_twist(axis::CoordSystem::acs, axis::PositionSource::command, tw_acs) != rt::ErrorCode::ok ||
               g.read_cartesian_twist(axis::CoordSystem::mcs, axis::PositionSource::command, tw_mcs) != rt::ErrorCode::ok) {
                return fail("r2_f5: read_cartesian_twist failed");
            }
            if(std::fabs(tw_acs.linear.y) > 1.0e-9) {
                saw_nonzero_acs_y = true;
            }
            if(std::fabs(sc[1] * tw_acs.linear.y - tw_mcs.linear.y) > 1.0e-15 ||
               std::fabs(sc[0] * tw_acs.linear.x - tw_mcs.linear.x) > 1.0e-15) {
                return fail("r2_f5: ACS/MCS twist Jacobian mismatch on 1e-6 scale!");
            }
        }
        if(!saw_nonzero_acs_y) {
            return fail("r2_f5: tiny-scale ACS twist linear.y was dropped by deadzone!");
        }
    }

    std::printf("PASS Test 9: Codex Round-2 Adversarial Integration Regressions (R2-F1..F5)\n");
    return 0;
}

// ============================================================================
// TEST 10: Codex Round-3 Adversarial Integration Regressions (R3-F3, R3-F4, R3-F5)
// ============================================================================
int test_codex_round3_regressions()
{
    // 10A (R3-F4): All 3 override(0) cross-API state chains on safe-enveloped SCARA:
    //   Chain 1a: override(0) -> still braking -> stop() -> reaches standby cleanly
    //   Chain 1b: override(0) -> still braking -> interrupt() -> interrupted -> override(1) -> continue -> standby
    //   Chain 2 : override(0) -> paused (v=0) -> interrupt() -> override(1) -> continue -> standby
    //   Chain 3 : override(0) -> paused -> failed override(1, 0, 1) -> stays paused -> valid override(1,1,1) -> standby
    {
        const kin::Scara raw_kin(1.0, 1.0, false);
        const kin::ScaraDifferential raw_diff(1.0, 1.0, false);

        for(int chain = 0; chain < 4; ++chain) {
            axis::AxisModel a[2];
            if(!setup_axis(a[0], make_ml(0.004, 5.0e-4, 5.0e-4, 3.0e-4, -3.14, 3.14)) ||
               !setup_axis(a[1], make_ml(0.004, 5.0e-4, 5.0e-4, 3.0e-4, -3.14, 3.14))) {
                return fail("r3_f4: axis setup");
            }
            axis::AxisGroup g;
            g.add_axis(a[0]); g.add_axis(a[1]);
            g.enable();
            g.set_kinematics(&raw_kin, 0.05);
            g.set_translation_path_differential(&raw_diff);

            axis::GroupCommand approach{};
            approach.target.size = 2;
            approach.target.value[0] = 0.2; approach.target.value[1] = 1.4;
            approach.velocity = 0.004; approach.acceleration = 5.0e-4;
            approach.deceleration = 5.0e-4; approach.jerk = 3.0e-4;
            if(!g.submit_linear(approach) || run_to_standby(g) < 0) {
                return fail("r3_f4: approach");
            }
            OdometerTracker odo;
            odo.init(a, 2);
            geom::Vec3 x0{};
            raw_kin.forward(odo.q_cur, 2, x0);
            if(!g.submit_linear(make_cart_line(2, x0.x + 0.04, x0.y + 0.03, 0.0,
                                               0.001, 2.0e-4, 2.0e-4, 1.0e-4))) {
                return fail("r3_f4: source");
            }
            for(int k = 0; k < 20; ++k) { g.cycle(); odo.step(a); }
            if(!g.submit_linear(make_cart_line(2, 1.82, 0.0, 0.0,
                                               0.02, 2.0e-4, 2.0e-4, 1.0e-4)) ||
               !g.cartesian_connector_active()) {
                return fail("r3_f4: takeover submit");
            }

            double q_prev[2] = {odo.q_cur[0], odo.q_cur[1]};
            double v_prev[2] = {odo.v(0), odo.v(1)};
            double a_prev[2] = {odo.a(0), odo.a(1)};
            auto step_and_audit = [&]() -> bool {
                g.cycle();
                if(g.status() == axis::GroupStatus::errorstop) return false;
                const double q_now[2] = {
                    a[0].snapshot().command_position, a[1].snapshot().command_position};
                if(raw_kin.singularity_margin(q_now, 2) < 0.05) return false;
                for(int i = 0; i < 2; ++i) {
                    const auto &ml = a[i].motion_limits();
                    const double vk = q_now[i] - q_prev[i];
                    const double ak = vk - v_prev[i];
                    const double jk = ak - a_prev[i];
                    if(std::fabs(vk) > ml.max_velocity + 1e-9 ||
                       ak > ml.max_acceleration + 1e-9 ||
                       ak < -ml.max_deceleration - 1e-9 ||
                       std::fabs(jk) > ml.max_jerk + 1e-9) {
                        return false;
                    }
                    v_prev[i] = vk;
                    a_prev[i] = ak;
                    q_prev[i] = q_now[i];
                }
                return true;
            };

            // Advance past residual convergence to tick 150
            for(int k = 0; k < 150; ++k) {
                if(!step_and_audit()) return fail("r3_f4: pre-pause audit");
            }
            if(g.cartesian_connector_active() || g.status() != axis::GroupStatus::moving) {
                return fail("r3_f4: expected post-connector moving state");
            }
            if(g.set_group_override(0.0) != rt::ErrorCode::ok) {
                return fail("r3_f4: set_group_override(0.0) failed");
            }

            if(chain == 0) {
                // Chain 1a: still braking -> stop() -> must reach standby cleanly
                for(int k = 0; k < 3; ++k) {
                    if(!step_and_audit()) return fail("r3_f4_c1a: braking audit");
                }
                if(g.stop(1.0e-4, 1.0e-4) != rt::ErrorCode::ok) {
                    return fail("r3_f4_c1a: stop() failed");
                }
                for(int k = 0; k < 5000 && g.status() != axis::GroupStatus::standby; ++k) {
                    if(!step_and_audit()) return fail("r3_f4_c1a: stop audit");
                }
                if(g.status() != axis::GroupStatus::standby) {
                    return fail("r3_f4_c1a: stuck in stopping after override(0)->stop!");
                }
            } else if(chain == 1) {
                // Chain 1b: still braking -> interrupt() -> interrupted -> override(1) -> continue -> standby
                for(int k = 0; k < 3; ++k) {
                    if(!step_and_audit()) return fail("r3_f4_c1b: braking audit");
                }
                if(g.interrupt(1.0e-4, 1.0e-4) != rt::ErrorCode::ok) {
                    return fail("r3_f4_c1b: interrupt() failed");
                }
                for(int k = 0; k < 5000 && g.status() != axis::GroupStatus::interrupted; ++k) {
                    if(!step_and_audit()) return fail("r3_f4_c1b: interrupt audit");
                }
                if(g.status() != axis::GroupStatus::interrupted) {
                    return fail("r3_f4_c1b: stuck in stopping after override(0)->interrupt!");
                }
                if(g.set_group_override(1.0) != rt::ErrorCode::ok ||
                   g.continue_motion() != rt::ErrorCode::ok) {
                    return fail("r3_f4_c1b: resume failed");
                }
                for(int k = 0; k < 15000 && g.status() != axis::GroupStatus::standby; ++k) {
                    if(!step_and_audit()) return fail("r3_f4_c1b: continue audit");
                }
                geom::Vec3 xe{};
                raw_kin.forward(q_prev, 2, xe);
                if(g.status() != axis::GroupStatus::standby ||
                   !near(xe.x, 1.82, 1e-9) || !near(xe.y, 0.0, 1e-9)) {
                    return fail("r3_f4_c1b: did not complete to (1.82, 0)");
                }
            } else if(chain == 2) {
                // Chain 2: fully paused -> interrupt() -> override(1) -> continue() -> standby
                for(int k = 0; k < 300; ++k) {
                    if(!step_and_audit()) return fail("r3_f4_c2: settle pause audit");
                }
                if(g.status() != axis::GroupStatus::moving) {
                    return fail("r3_f4_c2: expected paused moving status");
                }
                if(g.interrupt(1.0e-4, 1.0e-4) != rt::ErrorCode::ok ||
                   g.status() != axis::GroupStatus::interrupted) {
                    return fail("r3_f4_c2: interrupt from paused failed");
                }
                if(g.set_group_override(1.0) != rt::ErrorCode::ok ||
                   g.continue_motion() != rt::ErrorCode::ok) {
                    return fail("r3_f4_c2: continue after paused interrupt failed");
                }
                for(int k = 0; k < 15000 && g.status() != axis::GroupStatus::standby; ++k) {
                    if(!step_and_audit()) return fail("r3_f4_c2: continue audit");
                }
                geom::Vec3 xe{};
                raw_kin.forward(q_prev, 2, xe);
                if(g.status() != axis::GroupStatus::standby ||
                   !near(xe.x, 1.82, 1e-9) || !near(xe.y, 0.0, 1e-9)) {
                    return fail("r3_f4_c2: hung or missed target after paused interrupt->continue!");
                }
            } else {
                // Chain 3: fully paused -> failed override(1, 0, 1) must preserve pause!
                for(int k = 0; k < 300; ++k) {
                    if(!step_and_audit()) return fail("r3_f4_c3: settle pause audit");
                }
                const double q_paused[2] = {q_prev[0], q_prev[1]};
                if(g.set_group_override(1.0, 0.0, 1.0) == rt::ErrorCode::ok) {
                    return fail("r3_f4_c3: zero-accel override unexpectedly succeeded");
                }
                for(int k = 0; k < 5; ++k) {
                    if(!step_and_audit()) return fail("r3_f4_c3: post-failed-override audit");
                    if(g.status() != axis::GroupStatus::moving ||
                       !near(q_prev[0], q_paused[0], 1e-12) ||
                       !near(q_prev[1], q_paused[1], 1e-12)) {
                        return fail("r3_f4_c3: failed override(1,0,1) cleared pause flag and prematurely completed!");
                    }
                }
                if(g.set_group_override(1.0, 1.0, 1.0) != rt::ErrorCode::ok) {
                    return fail("r3_f4_c3: valid resume override(1,1,1) failed");
                }
                for(int k = 0; k < 15000 && g.status() != axis::GroupStatus::standby; ++k) {
                    if(!step_and_audit()) return fail("r3_f4_c3: resume audit");
                }
                geom::Vec3 xe{};
                raw_kin.forward(q_prev, 2, xe);
                if(g.status() != axis::GroupStatus::standby ||
                   !near(xe.x, 1.82, 1e-9) || !near(xe.y, 0.0, 1e-9)) {
                    return fail("r3_f4_c3: did not complete cleanly after valid resume");
                }
            }
        }
    }

    // 10B (R3-F5): Zero-FD analytical MCS/PCS read_cartesian_twist() on micro-scale +
    // huge-offset Gantry (scale={1e-6,-1e-6}, offset={1e6,-1e6}) with 0 FK calls!
    {
        const double sc[2] = {1.0e-6, -1.0e-6};
        const double off[2] = {1.0e6, -1.0e6};
        const kin::CartesianGantry raw_kin(2, sc, off);
        const kin::CartesianGantryDifferential raw_diff(2, sc, off);
        const CountingKinematics ckin(raw_kin);
        const CountingDifferential cdiff(raw_diff);

        axis::AxisModel a[2];
        if(!setup_axis(a[0], make_ml(0.05, 0.01, 0.01, 0.005, -10.0, 10.0)) ||
           !setup_axis(a[1], make_ml(0.05, 0.01, 0.01, 0.005, -10.0, 10.0))) {
            return fail("r3_f5: axis setup");
        }
        axis::AxisGroup g;
        g.add_axis(a[0]); g.add_axis(a[1]);
        g.enable();
        g.set_kinematics(&ckin, 0.0);
        g.set_translation_path_differential(&cdiff);
        if(g.set_cartesian_takeover_tcp_tube_limit(5.0e-7) != rt::ErrorCode::ok ||
           g.set_workpiece_frame(0.0, 0.0, 0.0, 0.5) != rt::ErrorCode::ok) {
            return fail("r3_f5: group config");
        }

        // Source along +X (in MCS), abort orthogonally along +Y
        if(!g.submit_linear(make_cart_line(2, off[0] + 1.0e-6, off[1], 0.0,
                                           2.0e-8, 5.0e-9, 5.0e-9, 2.5e-9))) {
            return fail("r3_f5: source");
        }
        for(int k = 0; k < 15; ++k) g.cycle();
        const double q_now[2] = {
            a[0].snapshot().command_position, a[1].snapshot().command_position};
        geom::Vec3 x_now{};
        raw_kin.forward(q_now, 2, x_now);
        if(!g.submit_linear(make_cart_line(2, x_now.x, x_now.y + 1.0e-6, 0.0,
                                           2.0e-8, 5.0e-9, 5.0e-9, 2.5e-9)) ||
           !g.cartesian_connector_active()) {
            return fail("r3_f5: takeover submit");
        }
        bool verified_twist = false;
        const double cw = std::cos(0.5), sw = std::sin(0.5);
        for(int k = 1; k <= 3; ++k) {
            g.cycle();
            if(!g.cartesian_connector_active()) break;
            const std::size_t fwd_before = ckin.forward_calls;
            axis::CartesianTwist tw_acs{}, tw_mcs{}, tw_pcs{};
            if(g.read_cartesian_twist(axis::CoordSystem::acs, axis::PositionSource::command, tw_acs) != rt::ErrorCode::ok ||
               g.read_cartesian_twist(axis::CoordSystem::mcs, axis::PositionSource::command, tw_mcs) != rt::ErrorCode::ok ||
               g.read_cartesian_twist(axis::CoordSystem::pcs, axis::PositionSource::command, tw_pcs) != rt::ErrorCode::ok) {
                return fail("r3_f5: read_cartesian_twist failed");
            }
            if(ckin.forward_calls != fwd_before) {
                return fail("r3_f5: MCS/PCS twist performed FK finite difference instead of analytic forward_velocity!");
            }
            const double exp_vx = sc[0] * tw_acs.linear.x;
            const double exp_vy = sc[1] * tw_acs.linear.y;
            const double exp_px =  cw * exp_vx + sw * exp_vy;
            const double exp_py = -sw * exp_vx + cw * exp_vy;
            if(std::fabs(exp_vx) > 1.0e-10 && std::fabs(exp_vy) > 1.0e-10) {
                verified_twist = true;
            }
            if(std::fabs(tw_mcs.linear.x - exp_vx) > 1.0e-18 ||
               std::fabs(tw_mcs.linear.y - exp_vy) > 1.0e-18 ||
               std::fabs(tw_pcs.linear.x - exp_px) > 1.0e-18 ||
               std::fabs(tw_pcs.linear.y - exp_py) > 1.0e-18) {
                return fail("r3_f5: micro-scale + huge-offset MCS/PCS twist cancelled or inaccurate!");
            }
        }
        if(!verified_twist) {
            return fail("r3_f5: did not observe nonzero micro-scale MCS twist");
        }
    }

    // 10C (R3-F3 live AxisGroup): Micro-scale (1e-6) Gantry certified rest-start (L=1e-8)
    // must strictly obey member MotionLimits (0.001) with zero 53.38% overshoot!
    {
        const double sc[2] = {1.0e-6, 1.0e-6};
        const double off[2] = {0.0, 0.0};
        const kin::CartesianGantry gk(2, sc, off);
        const kin::CartesianGantryDifferential gd(2, sc, off);
        axis::AxisModel a[2];
        if(!setup_axis(a[0], make_ml(0.001, 0.001, 0.001, 0.001, -10.0, 10.0)) ||
           !setup_axis(a[1], make_ml(0.001, 0.001, 0.001, 0.001, -10.0, 10.0))) {
            return fail("r3_f3_live: axis setup");
        }
        axis::AxisGroup g;
        g.add_axis(a[0]); g.add_axis(a[1]);
        g.enable();
        g.set_kinematics(&gk, 0.0);
        g.set_translation_path_differential(&gd);
        if(g.set_cartesian_takeover_tcp_tube_limit(1.0e-12) != rt::ErrorCode::ok) {
            return fail("r3_f3_live: set tube");
        }
        // Start tiny joint move along +Y, then abort toward (1e-8, cur_y) forcing safe rest-start
        axis::GroupCommand jsrc{};
        jsrc.target.size = 2;
        jsrc.target.value[0] = 0.0; jsrc.target.value[1] = 0.05;
        jsrc.velocity = 0.001; jsrc.acceleration = 0.001;
        jsrc.deceleration = 0.001; jsrc.jerk = 0.001;
        if(!g.submit_linear(jsrc)) return fail("r3_f3_live: jsrc");
        for(int k = 0; k < 5; ++k) g.cycle();
        const double cur_y_mcs = sc[1] * a[1].snapshot().command_position;
        if(!g.submit_linear(make_cart_line(2, 1.0e-8, cur_y_mcs, 0.0,
                                           1.0e-9, 1.0e-9, 1.0e-9, 1.0e-9))) {
            return fail("r3_f3_live: submit micro-scale target");
        }
        double q_prev[2] = {
            a[0].snapshot().command_position, a[1].snapshot().command_position};
        double v_prev[2] = {0.0, 0.0};
        double a_prev[2] = {0.0, 0.0};
        for(int k = 1; k <= 500; ++k) {
            g.cycle();
            const double q_now[2] = {
                a[0].snapshot().command_position, a[1].snapshot().command_position};
            for(int i = 0; i < 2; ++i) {
                const double vk = q_now[i] - q_prev[i];
                const double ak = vk - v_prev[i];
                const double jk = ak - a_prev[i];
                if(std::fabs(vk) > 0.001 + 1e-9 ||
                   std::fabs(ak) > 0.001 + 1e-9 ||
                   std::fabs(jk) > 0.001 + 1e-9) {
                    return fail("r3_f3_live: micro-scale rest-start violated member limit 0.001!");
                }
                v_prev[i] = vk;
                a_prev[i] = ak;
                q_prev[i] = q_now[i];
            }
            if(g.status() == axis::GroupStatus::standby) break;
        }
        if(g.status() != axis::GroupStatus::standby ||
           !near(a[0].snapshot().command_position, 0.01, 1e-9)) {
            return fail("r3_f3_live: did not reach exact micro-scale target");
        }
    }

    // 10D (R4-F5): Rejected invalid Aborting command (NaN target) while interrupted
    // must NOT clear interrupted_plain_ / break subsequent continue_motion()!
    {
        const kin::Scara raw_kin(1.0, 1.0, false);
        const kin::ScaraDifferential raw_diff(1.0, 1.0, false);
        axis::AxisModel a[2];
        if(!setup_axis(a[0], make_ml(0.004, 5.0e-4, 5.0e-4, 3.0e-4, -3.14, 3.14)) ||
           !setup_axis(a[1], make_ml(0.004, 5.0e-4, 5.0e-4, 3.0e-4, -3.14, 3.14))) {
            return fail("r4_f5: axis setup");
        }
        axis::AxisGroup g;
        g.add_axis(a[0]); g.add_axis(a[1]);
        g.enable();
        g.set_kinematics(&raw_kin, 0.05);
        g.set_translation_path_differential(&raw_diff);

        axis::GroupCommand approach{};
        approach.target.size = 2;
        approach.target.value[0] = 0.2; approach.target.value[1] = 1.4;
        approach.velocity = 0.004; approach.acceleration = 5.0e-4;
        approach.deceleration = 5.0e-4; approach.jerk = 3.0e-4;
        if(!g.submit_linear(approach) || run_to_standby(g) < 0) {
            return fail("r4_f5: approach");
        }
        geom::Vec3 x0{};
        const double q0[2] = {0.2, 1.4};
        raw_kin.forward(q0, 2, x0);
        if(!g.submit_linear(make_cart_line(2, x0.x + 0.04, x0.y + 0.03, 0.0,
                                           0.001, 2.0e-4, 2.0e-4, 1.0e-4))) {
            return fail("r4_f5: source");
        }
        for(int k = 0; k < 20; ++k) g.cycle();
        if(!g.submit_linear(make_cart_line(2, 1.82, 0.0, 0.0,
                                           0.02, 2.0e-4, 2.0e-4, 1.0e-4))) {
            return fail("r4_f5: takeover");
        }
        for(int k = 0; k < 150; ++k) g.cycle();
        if(g.interrupt(1.0e-4, 1.0e-4) != rt::ErrorCode::ok) {
            return fail("r4_f5: interrupt");
        }
        for(int k = 0; k < 2000 && g.status() != axis::GroupStatus::interrupted; ++k) {
            g.cycle();
        }
        if(g.status() != axis::GroupStatus::interrupted) {
            return fail("r4_f5: did not reach interrupted");
        }
        // Submit invalid Aborting command (valid dynamics, NaN target): MUST fail atomically!
        axis::GroupCommand bad = make_cart_line(
            2, std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0,
            0.002, 2.0e-4, 2.0e-4, 1.0e-4);
        const auto bad_res = g.submit_linear(bad);
        if(bad_res || bad_res.error() != rt::ErrorCode::invalid_argument ||
           g.status() != axis::GroupStatus::interrupted) {
            return fail("r4_f5: invalid NaN aborting submit corrupted interrupted status!");
        }
        // continue_motion() MUST still resume and complete to exact target (1.82, 0.0)!
        if(g.continue_motion() != rt::ErrorCode::ok || g.status() != axis::GroupStatus::moving) {
            return fail("r4_f5: continue_motion failed or skipped resume after rejected NaN submit!");
        }
        if(run_to_standby(g) < 0) return fail("r4_f5: resumed move did not finish");
        const double qe[2] = {
            a[0].snapshot().command_position, a[1].snapshot().command_position};
        geom::Vec3 xe{};
        raw_kin.forward(qe, 2, xe);
        if(!near(xe.x, 1.82, 1e-9) || !near(xe.y, 0.0, 1e-9)) {
            return fail("r4_f5: resumed move missed original target (1.82, 0.0)!");
        }
    }

    std::printf("PASS Test 10: Codex Round-3 & Round-4 Adversarial Integration Regressions (R3-F3..F5, R4-F5)\n");
    return 0;
}

} // namespace

int main()
{
    if(test_lifecycle_and_stale_clear() != 0) return 1;
    if(test_legacy_unbound_invariance() != 0) return 1;
    if(test_gantry_and_scara_takeovers() != 0) return 1;
    if(test_reentry() != 0) return 1;
    if(test_cartesian_connector_stop_and_gates() != 0) return 1;
    if(test_fallback_and_exclusions() != 0) return 1;
    if(test_codex_round1_regressions() != 0) return 1;
    if(test_codex_round2_regressions() != 0) return 1;
    if(test_codex_round3_regressions() != 0) return 1;
    std::printf("Y7B2B_STAGE5B PASS\n");
    return 0;
}
