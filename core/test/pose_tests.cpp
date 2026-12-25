// Orientation-batch acceptance tests (approved matrix:
// doc/compliance/orientation-semantics.md): the 6-DOF pose pipeline on the
// group. RPY targets compose with the full rigid workpiece frame and the
// flange-to-TCP tool transform, the analytic inverse (seeded by the segment
// start joints, KB-041 gates) lands 6 ACS joint targets at submit, and the
// result is verified cycle-by-cycle against hand-composed ACS oracles plus
// an end-to-end forward-pose check. The rejection matrix is explicit.

#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <memory>

#include "axis/group.h"
#include "axis/state.h"
#include "geom/frame.h"
#include "kin/differential.h"
#include "kin/gantry.h"
#include "kin/scara.h"
#include "kin/wrist6r.h"

namespace
{

using namespace plcopen::core;

int fail(const char *name)
{
    std::printf("FAIL %s\n", name);
    return 1;
}

bool near(double lhs, double rhs, double tolerance)
{
    return std::fabs(lhs - rhs) <= tolerance;
}

struct PoseRig
{
    axis::AxisModel axes[6];
    axis::AxisGroup group;

    PoseRig()
    {
        for(auto &axis_model : axes) {
            axis_model.set_power(true);
            group.add_axis(axis_model);
        }
        group.enable();
    }

    double position(std::size_t index) const
    {
        return axes[index].snapshot().command_position;
    }
};

axis::GroupCommand pose_command(double x,
                                double y,
                                double z,
                                double roll,
                                double pitch,
                                double yaw)
{
    axis::GroupCommand command{};
    command.target.size = 6;
    command.target.value[0] = x;
    command.target.value[1] = y;
    command.target.value[2] = z;
    command.target.value[3] = roll;
    command.target.value[4] = pitch;
    command.target.value[5] = yaw;
    command.velocity = 0.05;
    command.acceleration = 0.004;
    command.deceleration = 0.004;
    command.jerk = 0.004;
    command.coord_system = axis::CoordSystem::mcs;
    return command;
}

axis::GroupCommand joint_command(const double *joints)
{
    axis::GroupCommand command{};
    command.target.size = 6;
    for(std::size_t i = 0; i < 6; ++i) {
        command.target.value[i] = joints[i];
    }
    command.velocity = 0.05;
    command.acceleration = 0.004;
    command.deceleration = 0.004;
    command.jerk = 0.004;
    return command;
}

kin::Pose6 to_pose(const geom::RigidTransform &transform)
{
    kin::Pose6 pose{};
    pose.position[0] = transform.translation.x;
    pose.position[1] = transform.translation.y;
    pose.position[2] = transform.translation.z;
    for(int i = 0; i < 3; ++i) {
        for(int j = 0; j < 3; ++j) {
            pose.rotation[i][j] = transform.rotation[i][j];
        }
    }
    return pose;
}

// Runs both rigs to standby comparing every cycle (spec: pipeline
// equivalence oracle, <= 1e-9 per cycle).
int run_pair(const char *name, PoseRig &probe, PoseRig &oracle)
{
    for(int tick = 0; tick < 20000; ++tick) {
        probe.group.cycle();
        oracle.group.cycle();
        for(std::size_t i = 0; i < 6; ++i) {
            if(!near(probe.position(i), oracle.position(i), 1e-9)) {
                std::printf("FAIL %s diverges at tick %d joint %zu (%.12f vs %.12f)\n",
                            name, tick, i, probe.position(i), oracle.position(i));
                return 1;
            }
        }
        if(probe.group.status() == axis::GroupStatus::standby &&
           oracle.group.status() == axis::GroupStatus::standby) {
            return 0;
        }
    }
    std::printf("FAIL %s did not settle\n", name);
    return 1;
}

// End-to-end check (spec: forward(actual joints) vs the expected flange
// pose, position and rotation elements <= 1e-8).
int check_settled_pose(const char *name,
                       const kin::SphericalWrist6R &arm,
                       const PoseRig &rig,
                       const geom::RigidTransform &flange)
{
    double joints[6];
    for(std::size_t i = 0; i < 6; ++i) {
        joints[i] = rig.position(i);
    }
    kin::Pose6 reached{};
    arm.forward(joints, reached);
    if(!near(reached.position[0], flange.translation.x, 1e-8) ||
       !near(reached.position[1], flange.translation.y, 1e-8) ||
       !near(reached.position[2], flange.translation.z, 1e-8)) {
        return fail(name);
    }
    for(int i = 0; i < 3; ++i) {
        for(int j = 0; j < 3; ++j) {
            if(!near(reached.rotation[i][j], flange.rotation[i][j], 1e-8)) {
                return fail(name);
            }
        }
    }
    return 0;
}

// MCS pose command == hand-composed inverse run as a plain ACS joint
// command on a twin group, cycle by cycle; then the settled forward pose
// matches the commanded TCP pose (no tool: flange == TCP).
int check_mcs_pose_oracle()
{
    static const kin::SphericalWrist6R arm(0.3, 0.4, 0.35, 0.08);

    static PoseRig probe;
    if(probe.group.set_pose_kinematics(&arm, 0.0, 3.0) != rt::ErrorCode::ok) {
        return fail("mcs pose configure");
    }

    const geom::RigidTransform target =
        geom::make_rpy_transform(0.35, 0.15, 0.55, 0.3, -0.5, 1.2);
    const double seed[6] = {};
    double joints[6];
    if(arm.inverse(to_pose(target), seed, 3.0, joints) != rt::ErrorCode::ok) {
        return fail("mcs pose oracle inverse");
    }

    static PoseRig oracle;
    if(!probe.group.submit_linear(pose_command(0.35, 0.15, 0.55, 0.3, -0.5, 1.2)) ||
       !oracle.group.submit_linear(joint_command(joints))) {
        return fail("mcs pose submit");
    }
    if(run_pair("mcs pose oracle", probe, oracle) != 0) {
        return 1;
    }
    return check_settled_pose("mcs pose end-to-end", arm, probe, target);
}

// PCS + full-RPY workpiece frame + flange-to-TCP tool transform: the base
// TCP pose is workpiece o local, the flange target is that o tool^-1, and
// the settled forward pose composed with the tool reproduces the TCP pose.
int check_pcs_workpiece_tool()
{
    static const kin::SphericalWrist6R arm(0.3, 0.4, 0.35, 0.08);

    const geom::RigidTransform workpiece =
        geom::make_rpy_transform(0.1, -0.05, 0.02, 0.1, 0.2, 0.3);
    const geom::RigidTransform tool =
        geom::make_rpy_transform(0.01, 0.02, 0.03, -0.2, 0.1, 0.4);
    const geom::RigidTransform local =
        geom::make_rpy_transform(0.3, 0.1, 0.5, -0.4, 0.25, 0.8);
    const geom::RigidTransform base_tcp = geom::compose(workpiece, local);
    const geom::RigidTransform flange = geom::compose(base_tcp, geom::invert(tool));

    const double seed[6] = {};
    double joints[6];
    if(arm.inverse(to_pose(flange), seed, 3.0, joints) != rt::ErrorCode::ok) {
        return fail("pcs pose oracle inverse");
    }

    static PoseRig probe;
    if(probe.group.set_pose_kinematics(&arm, 0.0, 3.0) != rt::ErrorCode::ok ||
       probe.group.set_workpiece_frame_rpy(0.1, -0.05, 0.02, 0.1, 0.2, 0.3) !=
           rt::ErrorCode::ok ||
       probe.group.set_tool_transform_rpy(0.01, 0.02, 0.03, -0.2, 0.1, 0.4) !=
           rt::ErrorCode::ok) {
        return fail("pcs pose configure");
    }
    axis::GroupCommand command = pose_command(0.3, 0.1, 0.5, -0.4, 0.25, 0.8);
    command.coord_system = axis::CoordSystem::pcs;

    static PoseRig oracle;
    if(!probe.group.submit_linear(command) ||
       !oracle.group.submit_linear(joint_command(joints))) {
        return fail("pcs pose submit");
    }
    if(run_pair("pcs workpiece tool", probe, oracle) != 0) {
        return 1;
    }
    if(check_settled_pose("pcs flange end-to-end", arm, probe, flange) != 0) {
        return 1;
    }

    // TCP semantics: forward(actual) o tool == workpiece o local.
    double settled[6];
    for(std::size_t i = 0; i < 6; ++i) {
        settled[i] = probe.position(i);
    }
    kin::Pose6 reached{};
    arm.forward(settled, reached);
    geom::RigidTransform reached_flange{};
    reached_flange.translation =
        geom::Vec3{reached.position[0], reached.position[1], reached.position[2]};
    for(int i = 0; i < 3; ++i) {
        for(int j = 0; j < 3; ++j) {
            reached_flange.rotation[i][j] = reached.rotation[i][j];
        }
    }
    const geom::RigidTransform reached_tcp = geom::compose(reached_flange, tool);
    for(int i = 0; i < 3; ++i) {
        for(int j = 0; j < 3; ++j) {
            if(!near(reached_tcp.rotation[i][j], base_tcp.rotation[i][j], 1e-8)) {
                return fail("pcs tcp rotation");
            }
        }
    }
    if(!near(reached_tcp.translation.x, base_tcp.translation.x, 1e-8) ||
       !near(reached_tcp.translation.y, base_tcp.translation.y, 1e-8) ||
       !near(reached_tcp.translation.z, base_tcp.translation.z, 1e-8)) {
        return fail("pcs tcp position");
    }
    return 0;
}

// Decision #8: ACS commands bypass the pose pipeline on a configured group.
int check_acs_passthrough()
{
    static const kin::SphericalWrist6R arm(0.3, 0.4, 0.35, 0.08);
    static PoseRig rig;
    if(rig.group.set_pose_kinematics(&arm, 0.0, 3.0) != rt::ErrorCode::ok) {
        return fail("acs passthrough configure");
    }
    const double joints[6] = {0.3, 0.5, 0.9, -0.4, 1.0, 0.2};
    if(!rig.group.submit_linear(joint_command(joints))) {
        return fail("acs passthrough submit");
    }
    for(int tick = 0; tick < 20000; ++tick) {
        rig.group.cycle();
        if(rig.group.status() == axis::GroupStatus::standby) {
            for(std::size_t i = 0; i < 6; ++i) {
                if(!near(rig.position(i), joints[i], 1e-9)) {
                    return fail("acs passthrough target");
                }
            }
            return 0;
        }
    }
    return fail("acs passthrough settle");
}

// The full rejection table from the approved matrix: explicit error codes,
// zero silent downgrades.
int check_rejections()
{
    static const kin::SphericalWrist6R arm(0.3, 0.4, 0.35, 0.08);

    // Group axis count != 6.
    {
        static axis::AxisModel a;
        static axis::AxisModel b;
        static axis::AxisModel c;
        a.set_power(true);
        b.set_power(true);
        c.set_power(true);
        static axis::AxisGroup three;
        three.add_axis(a);
        three.add_axis(b);
        three.add_axis(c);
        three.enable();
        if(three.set_pose_kinematics(&arm, 0.0, 3.0) != rt::ErrorCode::invalid_argument) {
            return fail("reject non-6 group");
        }
        // Mutual exclusion: a configured translational plugin blocks the
        // pose plugin (and the 6-axis constraint holds regardless).
        const double scale[3] = {1.0, 1.0, 1.0};
        const double offset[3] = {0.0, 0.0, 0.0};
        static const kin::CartesianGantry gantry(3, scale, offset);
        if(three.set_kinematics(&gantry) != rt::ErrorCode::ok ||
           three.set_pose_kinematics(&arm, 0.0, 3.0) != rt::ErrorCode::invalid_argument) {
            return fail("reject dual plugins");
        }
    }

    static PoseRig rig;
    if(rig.group.set_pose_kinematics(&arm, 0.0, 3.0) != rt::ErrorCode::ok) {
        return fail("reject rig configure");
    }

    // Relative pose targets are v1 unsupported.
    {
        axis::GroupCommand relative = pose_command(0.35, 0.15, 0.55, 0.0, 0.0, 0.0);
        relative.relative = true;
        const rt::Result<std::uint32_t> rejected = rig.group.submit_linear(relative);
        if(rejected || rejected.error() != rt::ErrorCode::unsupported) {
            return fail("reject relative");
        }
    }

    // Blending transitions are v1 unsupported on the pose pipeline (this
    // combination is accepted by the translational pipeline).
    {
        axis::GroupCommand blending = pose_command(0.35, 0.15, 0.55, 0.0, 0.0, 0.0);
        blending.buffer_mode = axis::BufferMode::blending_low;
        blending.transition_mode = axis::TransitionMode::max_corner_deviation;
        blending.transition_parameter = 0.005;
        const rt::Result<std::uint32_t> rejected = rig.group.submit_linear(blending);
        if(rejected || rejected.error() != rt::ErrorCode::unsupported) {
            return fail("reject blending");
        }
    }

    // Circular pose commands are v1 unsupported (valid BORDER geometry, so
    // the rejection is the pose pipeline's, not a geometry error).
    {
        axis::GroupCommand arc{};
        arc.target.size = 6;
        arc.aux.size = 6;
        arc.target.value[0] = 0.2;
        arc.aux.value[0] = 0.1;
        arc.aux.value[1] = 0.1;
        arc.velocity = 0.05;
        arc.acceleration = 0.004;
        arc.deceleration = 0.004;
        arc.jerk = 0.004;
        arc.coord_system = axis::CoordSystem::mcs;
        arc.path_kind = axis::GroupPathKind::circular;
        const rt::Result<std::uint32_t> rejected = rig.group.submit_circular(arc);
        if(rejected || rejected.error() != rt::ErrorCode::unsupported) {
            return fail("reject circular");
        }
    }

    // Unreachable pose: infeasible.
    {
        const rt::Result<std::uint32_t> rejected =
            rig.group.submit_linear(pose_command(5.0, 5.0, 5.0, 0.0, 0.0, 0.0));
        if(rejected || rejected.error() != rt::ErrorCode::infeasible) {
            return fail("reject unreachable");
        }
    }

    // No same-turn candidate inside a tiny step bound: infeasible.
    {
        static PoseRig gated;
        if(gated.group.set_pose_kinematics(&arm, 0.0, 1e-6) != rt::ErrorCode::ok) {
            return fail("reject gate configure");
        }
        const rt::Result<std::uint32_t> rejected =
            gated.group.submit_linear(pose_command(0.35, 0.15, 0.55, 0.3, -0.5, 1.2));
        if(rejected || rejected.error() != rt::ErrorCode::infeasible) {
            return fail("reject joint step");
        }
    }

    // Singularity margin pre-check on the endpoint: precondition_failed.
    {
        static PoseRig margined;
        if(margined.group.set_pose_kinematics(&arm, 10.0, 3.0) != rt::ErrorCode::ok) {
            return fail("reject margin configure");
        }
        const rt::Result<std::uint32_t> rejected =
            margined.group.submit_linear(pose_command(0.35, 0.15, 0.55, 0.3, -0.5, 1.2));
        if(rejected || rejected.error() != rt::ErrorCode::precondition_failed) {
            return fail("reject margin");
        }
    }

    // Configuration is standby-only: mid-motion setters are rejected.
    {
        const double joints[6] = {0.2, 0.4, 0.8, -0.3, 0.9, 0.1};
        if(!rig.group.submit_linear(joint_command(joints))) {
            return fail("reject moving submit");
        }
        for(int tick = 0; tick < 5; ++tick) {
            rig.group.cycle();
        }
        if(rig.group.status() != axis::GroupStatus::moving) {
            return fail("reject moving state");
        }
        if(rig.group.set_pose_kinematics(&arm, 0.0, 3.0) != rt::ErrorCode::invalid_argument ||
           rig.group.set_workpiece_frame_rpy(0.0, 0.0, 0.0, 0.0, 0.0, 0.0) !=
               rt::ErrorCode::invalid_argument ||
           rig.group.set_tool_transform_rpy(0.0, 0.0, 0.0, 0.0, 0.0, 0.0) !=
               rt::ErrorCode::invalid_argument) {
            return fail("reject moving setters");
        }
        for(int tick = 0; tick < 20000; ++tick) {
            rig.group.cycle();
            if(rig.group.status() == axis::GroupStatus::standby) {
                break;
            }
        }
    }

    // Non-finite frame inputs are invalid.
    {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        static PoseRig fresh;
        if(fresh.group.set_workpiece_frame_rpy(0.0, 0.0, 0.0, nan, 0.0, 0.0) !=
               rt::ErrorCode::invalid_argument ||
           fresh.group.set_tool_transform_rpy(0.0, 0.0, 0.0, 0.0, nan, 0.0) !=
               rt::ErrorCode::invalid_argument) {
            return fail("reject non-finite frames");
        }
    }

    return 0;
}

// The Z-only legacy workpiece setter stays a special case of the full rigid
// frame: a PCS command through set_workpiece_frame matches the RPY(0,0,rz)
// configuration cycle by cycle (translational pipeline regression guard).
int check_legacy_frame_special_case()
{
    static PoseRig probe;
    static PoseRig oracle;
    if(probe.group.set_workpiece_frame(0.5, -0.25, 0.1, 0.7) != rt::ErrorCode::ok ||
       oracle.group.set_workpiece_frame_rpy(0.5, -0.25, 0.1, 0.0, 0.0, 0.7) !=
           rt::ErrorCode::ok) {
        return fail("legacy frame setup");
    }
    axis::GroupCommand pcs = pose_command(1.0, 0.5, 0.25, 0.0, 0.0, 0.0);
    pcs.coord_system = axis::CoordSystem::pcs;
    axis::GroupCommand twin = pcs;
    if(!probe.group.submit_linear(pcs) || !oracle.group.submit_linear(twin)) {
        return fail("legacy frame submit");
    }
    return run_pair("legacy frame special case", probe, oracle);
}

// ---------- Coverage-gate behavioral tests for group_pose_frames_impl.h ----------

class ConfigurableKinematics final : public kin::Kinematics
{
public:
    std::size_t joints = 3;
    std::size_t cartesians = 3;
    mutable int forward_calls = 0;
    int fail_forward_on_call = 0; // 1-based; -1 = always fail
    bool return_nan_x = false;
    bool return_nan_y = false;
    bool return_nan_z = false;
    bool zero_col = false;
    bool noisy = false;
    bool zero_output = false;
    bool large_z = false;
    double margin = 1.0;

    std::size_t joint_count() const override { return joints; }
    std::size_t cartesian_count() const override { return cartesians; }

    rt::ErrorCode forward(const double *q, std::size_t n,
                          geom::Vec3 &out) const override
    {
        ++forward_calls;
        if(fail_forward_on_call < 0 ||
           (fail_forward_on_call > 0 && forward_calls == fail_forward_on_call)) {
            return rt::ErrorCode::infeasible;
        }
        const double nan = std::numeric_limits<double>::quiet_NaN();
        if(zero_output) {
            out = {0.0, 0.0, 0.0};
            return rt::ErrorCode::ok;
        }
        double x = n > 0 ? q[0] : 0.0;
        double y = n > 1 ? q[1] : 0.0;
        double z = n > 2 ? q[2] : 0.0;
        if(zero_col) {
            y = 0.0;
        }
        if(noisy) {
            x += (forward_calls % 2 == 0) ? 0.05 : -0.05;
        }
        if(large_z) {
            z += 100.0;
        }
        if(return_nan_x) x = nan;
        if(return_nan_y) y = nan;
        if(return_nan_z) z = nan;
        out = {x, y, z};
        return rt::ErrorCode::ok;
    }

    rt::ErrorCode inverse(geom::Vec3 p, const double *, std::size_t n,
                          double *q_out) const override
    {
        if(n > 0) q_out[0] = p.x;
        if(n > 1) q_out[1] = p.y;
        if(n > 2) q_out[2] = large_z ? (p.z - 100.0) : p.z;
        return rt::ErrorCode::ok;
    }

    double singularity_margin(const double *, std::size_t) const override
    {
        return margin;
    }
};

class ConfigurablePoseKinematics final : public kin::PoseKinematics
{
public:
    mutable int forward_calls = 0;
    std::size_t joints = 6;
    bool return_nan_pos = false;
    bool return_nan_rot = false;
    bool zero_last_col = false;
    bool all_zero_cols = false;
    bool noisy = false;
    double margin = 1.0;

    std::size_t joint_count() const override { return joints; }

    void forward(const double *q, kin::Pose6 &pose) const override
    {
        ++forward_calls;
        pose = kin::Pose6{};
        if(all_zero_cols) {
            return;
        }
        const double nan = std::numeric_limits<double>::quiet_NaN();
        pose.position[0] = q[0];
        pose.position[1] = q[1];
        pose.position[2] = q[2];
        if(noisy) {
            pose.position[0] += (forward_calls % 2 == 0) ? 0.05 : -0.05;
        }
        const double r = q[3];
        const double p = q[4];
        const double y = zero_last_col ? 0.0 : q[5];
        const geom::RigidTransform tf =
            geom::make_rpy_transform(0.0, 0.0, 0.0, r, p, y);
        for(int i = 0; i < 3; ++i) {
            for(int j = 0; j < 3; ++j) {
                pose.rotation[i][j] = tf.rotation[i][j];
            }
        }
        if(return_nan_pos) {
            pose.position[0] = nan;
        }
        if(return_nan_rot) {
            pose.rotation[0][1] = nan;
        }
    }

    rt::ErrorCode inverse(const kin::Pose6 &pose, const double *, double,
                          double *q_out) const override
    {
        q_out[0] = pose.position[0];
        q_out[1] = pose.position[1];
        q_out[2] = pose.position[2];
        double r = 0.0;
        double p = 0.0;
        double y = 0.0;
        geom::extract_rpy(pose.rotation, r, p, y);
        q_out[3] = r;
        q_out[4] = p;
        q_out[5] = y;
        return rt::ErrorCode::ok;
    }

    double singularity_margin(const double *) const override { return margin; }
};

class ConfigurableDifferential final : public kin::TranslationPathDifferential
{
public:
    std::size_t joints = 3;
    rt::ErrorCode fv_result = rt::ErrorCode::ok;
    rt::ErrorCode ld_result = rt::ErrorCode::ok;
    bool ld_nan = false;

    std::size_t joint_count() const override { return joints; }

    rt::ErrorCode line_derivatives(geom::Vec3, geom::Vec3 unit_dir,
                                   const double *, std::size_t n,
                                   double *q_s_out,
                                   double *q_ss_out) const override
    {
        if(ld_result != rt::ErrorCode::ok) {
            return ld_result;
        }
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const double d[3] = {unit_dir.x, unit_dir.y, unit_dir.z};
        for(std::size_t i = 0; i < n; ++i) {
            q_s_out[i] = ld_nan ? nan : (i < 3 ? d[i] : 0.0);
            q_ss_out[i] = 0.0;
        }
        return rt::ErrorCode::ok;
    }

    rt::ErrorCode forward_velocity(const double *, const double *dq,
                                   std::size_t n,
                                   geom::Vec3 &out) const override
    {
        if(fv_result != rt::ErrorCode::ok) {
            return fv_result;
        }
        out = {n > 0 ? dq[0] : 0.0, n > 1 ? dq[1] : 0.0, n > 2 ? dq[2] : 0.0};
        return rt::ErrorCode::ok;
    }
};

template <std::size_t N>
struct GenericRig
{
    axis::AxisModel axes[N];
    std::unique_ptr<axis::AxisGroup> group_storage{std::make_unique<axis::AxisGroup>()};
    axis::AxisGroup &group{*group_storage};

    GenericRig()
    {
        for(std::size_t i = 0; i < N; ++i) {
            axes[i].set_power(true);
            group.add_axis(axes[i]);
        }
        group.enable();
    }
};

int settle_group(axis::AxisGroup &group, int limit = 40000)
{
    for(int t = 0; t < limit; ++t) {
        group.cycle();
        if(group.status() == axis::GroupStatus::standby) {
            return t + 1;
        }
        if(group.status() == axis::GroupStatus::errorstop) {
            return -2;
        }
    }
    return -1;
}

int check_pose_frame_and_kin_config_validation()
{
    const double nan = std::numeric_limits<double>::quiet_NaN();

    // 1. Numbered tool mode blocks legacy tool setters and TCS transform.
    {
        GenericRig<3> rig;
        axis::ToolData td{{0.01, 0.02, 0.03, 0.0, 0.0, 0.0}};
        if(rig.group.write_tool_data(1, td) != rt::ErrorCode::ok ||
           rig.group.select_tool(1) != rt::ErrorCode::ok) {
            return fail("cfg: select_tool");
        }
        if(rig.group.set_tool_transform_rpy(0.0, 0.0, 0.0, 0.0, 0.0, 0.0) !=
               rt::ErrorCode::precondition_failed ||
           rig.group.set_tool_offset(0.0, 0.0, 0.0) !=
               rt::ErrorCode::precondition_failed ||
           rig.group.set_coordinate_transform(
               axis::CoordSystem::tcs, td, axis::ExecutionMode::immediately) !=
               rt::ErrorCode::precondition_failed) {
            return fail("cfg: numbered tool mode guards");
        }
        const auto qres = rig.group.submit_coordinate_transform(
            axis::CoordSystem::tcs, td, axis::ExecutionMode::queued);
        if(qres || qres.error() != rt::ErrorCode::precondition_failed) {
            return fail("cfg: submit_coordinate_transform tcs numbered");
        }
    }

    // 2. set_pose_kinematics / set_kinematics / set_translation_path_differential /
    //    set_cartesian_velocity_limit / set_cartesian_takeover_tcp_tube_limit / kin_transform
    {
        GenericRig<6> rig6;
        ConfigurablePoseKinematics bad_pose;
        bad_pose.joints = 7;
        ConfigurablePoseKinematics good_pose;
        ConfigurableDifferential diff3;
        diff3.joints = 3;
        if(rig6.group.set_pose_kinematics(&good_pose, -1.0, 1.0) !=
               rt::ErrorCode::invalid_argument ||
           rig6.group.set_pose_kinematics(&good_pose, nan, 1.0) !=
               rt::ErrorCode::invalid_argument ||
           rig6.group.set_pose_kinematics(&good_pose, 0.0, 0.0) !=
               rt::ErrorCode::invalid_argument ||
           rig6.group.set_pose_kinematics(&good_pose, 0.0, nan) !=
               rt::ErrorCode::invalid_argument ||
           rig6.group.set_pose_kinematics(&bad_pose, 0.0, 1.0) !=
               rt::ErrorCode::invalid_argument) {
            return fail("cfg: set_pose_kinematics validation");
        }
        if(rig6.group.kin_transform().kind != axis::KinTransformKind::none) {
            return fail("cfg: kin_transform none");
        }
        if(rig6.group.set_pose_kinematics(&good_pose, 0.0, 1.0) != rt::ErrorCode::ok ||
           rig6.group.kin_transform().kind != axis::KinTransformKind::pose) {
            return fail("cfg: kin_transform pose");
        }
        if(rig6.group.set_translation_path_differential(&diff3) !=
           rt::ErrorCode::invalid_argument) {
            return fail("cfg: diff rejected with pose kinematics");
        }
        if(rig6.group.set_pose_kinematics(nullptr, 0.0, 1.0) != rt::ErrorCode::ok) {
            return fail("cfg: clear pose kinematics");
        }
    }

    {
        GenericRig<3> rig3;
        ConfigurableKinematics k_mismatch;
        k_mismatch.joints = 3;
        k_mismatch.cartesians = 2;
        ConfigurableKinematics k_one;
        k_one.joints = 1;
        k_one.cartesians = 1;
        ConfigurableKinematics k_four;
        k_four.joints = 4;
        k_four.cartesians = 4;
        ConfigurableKinematics k_good;
        k_good.joints = 3;
        k_good.cartesians = 3;
        ConfigurableDifferential diff_bad;
        diff_bad.joints = 2;
        ConfigurableDifferential diff_good;
        diff_good.joints = 3;

        if(rig3.group.set_kinematics(&k_good, -0.1) != rt::ErrorCode::invalid_argument ||
           rig3.group.set_kinematics(&k_good, nan) != rt::ErrorCode::invalid_argument ||
           rig3.group.set_kinematics(&k_mismatch) != rt::ErrorCode::invalid_argument) {
            return fail("cfg: set_kinematics mismatch/margin");
        }
        // 1-axis and 4-axis groups test cartesian_count < 2 and > 3
        GenericRig<1> rig1;
        if(rig1.group.set_kinematics(&k_one) != rt::ErrorCode::invalid_argument) {
            return fail("cfg: set_kinematics cart<2");
        }
        GenericRig<4> rig4;
        if(rig4.group.set_kinematics(&k_four) != rt::ErrorCode::invalid_argument) {
            return fail("cfg: set_kinematics cart>3");
        }

        if(rig3.group.set_translation_path_differential(&diff_good) !=
               rt::ErrorCode::invalid_argument ||
           rig3.group.set_translation_path_differential(nullptr) != rt::ErrorCode::ok) {
            return fail("cfg: diff before kinematics");
        }
        if(rig3.group.set_kinematics(&k_good) != rt::ErrorCode::ok ||
           rig3.group.kin_transform().kind != axis::KinTransformKind::kinematics ||
           rig3.group.set_translation_path_differential(&diff_bad) !=
               rt::ErrorCode::invalid_argument ||
           rig3.group.set_translation_path_differential(&diff_good) != rt::ErrorCode::ok ||
           rig3.group.set_translation_path_differential(nullptr) != rt::ErrorCode::ok) {
            return fail("cfg: kinematics & diff binding");
        }
        if(rig3.group.set_cartesian_velocity_limit(-1.0) !=
               rt::ErrorCode::invalid_argument ||
           rig3.group.set_cartesian_velocity_limit(nan) !=
               rt::ErrorCode::invalid_argument ||
           rig3.group.set_cartesian_velocity_limit(0.5) != rt::ErrorCode::ok ||
           rig3.group.set_cartesian_takeover_tcp_tube_limit(0.0) !=
               rt::ErrorCode::invalid_argument ||
           rig3.group.set_cartesian_takeover_tcp_tube_limit(nan) !=
               rt::ErrorCode::invalid_argument ||
           rig3.group.set_cartesian_takeover_tcp_tube_limit(0.05) != rt::ErrorCode::ok ||
           rig3.group.set_tool_offset(nan, 0.0, 0.0) != rt::ErrorCode::invalid_argument ||
           rig3.group.set_tool_offset(0.0, nan, 0.0) != rt::ErrorCode::invalid_argument ||
           rig3.group.set_tool_offset(0.0, 0.0, nan) != rt::ErrorCode::invalid_argument) {
            return fail("cfg: limits & tool offset validation");
        }

        // Mid-motion rejection for setters
        axis::GroupCommand move{};
        move.target.size = 3;
        move.target.value[0] = 0.5;
        move.velocity = 0.02;
        move.acceleration = 0.002;
        move.deceleration = 0.002;
        move.jerk = 0.002;
        if(!rig3.group.submit_linear(move)) return fail("cfg: mid-motion start");
        rig3.group.cycle();
        if(rig3.group.set_tool_offset(0.0, 0.0, 0.0) != rt::ErrorCode::invalid_argument ||
           rig3.group.set_cartesian_velocity_limit(0.1) !=
               rt::ErrorCode::invalid_argument ||
           rig3.group.set_kinematics(&k_good) != rt::ErrorCode::invalid_argument ||
           rig3.group.set_translation_path_differential(&diff_good) !=
               rt::ErrorCode::invalid_argument ||
           rig3.group.set_cartesian_takeover_tcp_tube_limit(0.05) !=
               rt::ErrorCode::invalid_argument) {
            return fail("cfg: moving setters rejected");
        }
        if(settle_group(rig3.group) < 0) return fail("cfg: mid-motion settle");
    }

    // 3. validate_kinematics / apply_kinematics / validate_coordinate_transform /
    //    apply_coordinate_transform via submit_kinematics & submit_coordinate_transform
    {
        GenericRig<6> rig6;
        ConfigurablePoseKinematics good_pose;
        ConfigurablePoseKinematics bad_pose;
        bad_pose.joints = 7;
        ConfigurableKinematics good_kin;
        good_kin.joints = 3;
        good_kin.cartesians = 3;

        // Invalid margin
        if(rig6.group.submit_kinematics({}, -1.0, 1.0, axis::ExecutionMode::immediately)) {
            return fail("cfg: submit_kin negative margin");
        }
        if(rig6.group.submit_kinematics({}, nan, 1.0, axis::ExecutionMode::immediately)) {
            return fail("cfg: submit_kin nan margin");
        }
        // KinTransformKind::none with non-null pointers
        if(rig6.group.submit_kinematics(
               {axis::KinTransformKind::none, &good_kin, nullptr}, 0.0, 1.0,
               axis::ExecutionMode::immediately) ||
           rig6.group.submit_kinematics(
               {axis::KinTransformKind::none, nullptr, &good_pose}, 0.0, 1.0,
               axis::ExecutionMode::immediately)) {
            return fail("cfg: submit_kin none with ptr");
        }
        // KinTransformKind::pose invalid variants
        if(rig6.group.submit_kinematics(
               {axis::KinTransformKind::pose, nullptr, nullptr}, 0.0, 1.0,
               axis::ExecutionMode::immediately) ||
           rig6.group.submit_kinematics(
               {axis::KinTransformKind::pose, &good_kin, &good_pose}, 0.0, 1.0,
               axis::ExecutionMode::immediately) ||
           rig6.group.submit_kinematics(
               {axis::KinTransformKind::pose, nullptr, &good_pose}, 0.0, 0.0,
               axis::ExecutionMode::immediately) ||
           rig6.group.submit_kinematics(
               {axis::KinTransformKind::pose, nullptr, &good_pose}, 0.0, nan,
               axis::ExecutionMode::immediately) ||
           rig6.group.submit_kinematics(
               {axis::KinTransformKind::pose, nullptr, &bad_pose}, 0.0, 1.0,
               axis::ExecutionMode::immediately)) {
            return fail("cfg: submit_kin pose invalids");
        }
        // Invalid enum kind
        int raw_bad_kind = 99;
        axis::KinTransformKind bad_kind = axis::KinTransformKind::none;
        static_assert(sizeof(bad_kind) == sizeof(raw_bad_kind), "KinTransformKind size");
        std::memcpy(&bad_kind, &raw_bad_kind, sizeof(bad_kind));
        if(rig6.group.submit_kinematics(
               {bad_kind, nullptr, nullptr}, 0.0, 1.0,
               axis::ExecutionMode::immediately)) {
            return fail("cfg: submit_kin bad enum");
        }
        // Valid pose immediate + queued none + queued PCS/TCS coordinate transforms
        if(!rig6.group.submit_kinematics(
               {axis::KinTransformKind::pose, nullptr, &good_pose}, 0.0, 1.0,
               axis::ExecutionMode::immediately)) {
            return fail("cfg: submit_kin pose ok");
        }
        axis::ToolData wp{{0.1, 0.2, 0.3, 0.05, 0.0, 0.1}};
        axis::ToolData tl{{0.01, 0.02, 0.03, 0.0, 0.0, 0.05}};
        axis::ToolData bad_td{{nan, 0.0, 0.0, 0.0, 0.0, 0.0}};
        if(rig6.group.set_coordinate_transform(axis::CoordSystem::pcs, wp,
                                               axis::ExecutionMode::queued) !=
               rt::ErrorCode::unsupported ||
           rig6.group.set_coordinate_transform(axis::CoordSystem::acs, wp,
                                               axis::ExecutionMode::immediately) !=
               rt::ErrorCode::unsupported ||
           rig6.group.submit_coordinate_transform(axis::CoordSystem::acs, wp,
                                                  axis::ExecutionMode::queued) ||
           rig6.group.submit_coordinate_transform(axis::CoordSystem::pcs, bad_td,
                                                  axis::ExecutionMode::queued)) {
            return fail("cfg: coord transform invalids");
        }
        // Queue a short move, then queued PCS & TCS transforms and queued kin none
        const double q1[6] = {0.1, 0.0, 0.0, 0.0, 0.0, 0.0};
        if(!rig6.group.submit_linear(joint_command(q1))) return fail("cfg: q move");
        if(!rig6.group.submit_coordinate_transform(axis::CoordSystem::pcs, wp,
                                                   axis::ExecutionMode::queued) ||
           !rig6.group.submit_coordinate_transform(axis::CoordSystem::tcs, tl,
                                                   axis::ExecutionMode::queued) ||
           !rig6.group.submit_kinematics(
               {axis::KinTransformKind::none, nullptr, nullptr}, 0.0, 1.0,
               axis::ExecutionMode::queued)) {
            return fail("cfg: queued mgmt commands");
        }
        if(settle_group(rig6.group) < 0) return fail("cfg: queued mgmt settle");
        for(int k = 0; k < 10; ++k) rig6.group.cycle();
        axis::ToolData out_td{};
        if(rig6.group.coordinate_transform(axis::CoordSystem::pcs, out_td) !=
               rt::ErrorCode::ok ||
           !near(out_td.value[0], 0.1, 1e-12) ||
           rig6.group.coordinate_transform(axis::CoordSystem::tcs, out_td) !=
               rt::ErrorCode::ok ||
           !near(out_td.value[2], 0.03, 1e-12) ||
           rig6.group.coordinate_transform(axis::CoordSystem::acs, out_td) !=
               rt::ErrorCode::unsupported) {
            return fail("cfg: coordinate_transform readback");
        }

        // KinTransformKind::kinematics invalid variants on 3-axis, 1-axis, 4-axis
        GenericRig<3> rig3;
        ConfigurableKinematics k_bad_cart;
        k_bad_cart.joints = 3;
        k_bad_cart.cartesians = 2;
        ConfigurableKinematics k_bad_j;
        k_bad_j.joints = 2;
        k_bad_j.cartesians = 2;
        ConfigurableKinematics k_ok;
        k_ok.joints = 3;
        k_ok.cartesians = 3;
        if(rig3.group.submit_kinematics(
               {axis::KinTransformKind::pose, nullptr, &good_pose}, 0.0, 1.0,
               axis::ExecutionMode::immediately) ||
           rig3.group.submit_kinematics(
               {axis::KinTransformKind::kinematics, nullptr, nullptr}, 0.0, 1.0,
               axis::ExecutionMode::immediately) ||
           rig3.group.submit_kinematics(
               {axis::KinTransformKind::kinematics, &k_ok, &good_pose}, 0.0, 1.0,
               axis::ExecutionMode::immediately) ||
           rig3.group.submit_kinematics(
               {axis::KinTransformKind::kinematics, &k_bad_j, nullptr}, 0.0, 1.0,
               axis::ExecutionMode::immediately) ||
           rig3.group.submit_kinematics(
               {axis::KinTransformKind::kinematics, &k_bad_cart, nullptr}, 0.0, 1.0,
               axis::ExecutionMode::immediately)) {
            return fail("cfg: submit_kin kinematics invalids");
        }
        GenericRig<1> rig1;
        ConfigurableKinematics k1;
        k1.joints = 1;
        k1.cartesians = 1;
        if(rig1.group.submit_kinematics(
               {axis::KinTransformKind::kinematics, &k1, nullptr}, 0.0, 1.0,
               axis::ExecutionMode::immediately)) {
            return fail("cfg: submit_kin cart<2");
        }
        GenericRig<4> rig4;
        ConfigurableKinematics k4;
        k4.joints = 4;
        k4.cartesians = 4;
        if(rig4.group.submit_kinematics(
               {axis::KinTransformKind::kinematics, &k4, nullptr}, 0.0, 1.0,
               axis::ExecutionMode::immediately)) {
            return fail("cfg: submit_kin cart>3");
        }
        if(!rig3.group.submit_kinematics(
               {axis::KinTransformKind::kinematics, &k_ok, nullptr}, 0.0, 1.0,
               axis::ExecutionMode::immediately)) {
            return fail("cfg: submit_kin kinematics ok");
        }
    }

    // 4. active_tool_transform_applies while stopping & interrupted + read_cartesian forward failure + 1-axis
    {
        GenericRig<3> rig3;
        ConfigurableKinematics k_fail;
        k_fail.joints = 3;
        k_fail.cartesians = 3;
        k_fail.fail_forward_on_call = -1;
        if(rig3.group.set_kinematics(&k_fail) != rt::ErrorCode::ok) {
            return fail("cfg: k_fail setup");
        }
        axis::GroupPosition pos{};
        if(rig3.group.read_cartesian(axis::CoordSystem::mcs,
                                     axis::PositionSource::command, pos) !=
           rt::ErrorCode::infeasible) {
            return fail("cfg: read_cartesian forward error");
        }
        bool sing = false;
        axis::GroupPosition in_pos{};
        in_pos.size = 3;
        if(rig3.group.transform_position(in_pos, axis::CoordSystem::acs,
                                         axis::CoordSystem::mcs, pos, sing) !=
           rt::ErrorCode::infeasible) {
            return fail("cfg: transform_position forward error");
        }
    }

    {
        GenericRig<1> rig1;
        axis::GroupPosition pos{};
        if(rig1.group.read_cartesian(axis::CoordSystem::mcs,
                                     axis::PositionSource::command, pos) !=
           rt::ErrorCode::ok) {
            return fail("cfg: 1-axis read_cartesian");
        }
    }

    {
        GenericRig<3> rig3;
        axis::GroupCommand m{};
        m.target.size = 3;
        m.target.value[0] = 2.0;
        m.velocity = 0.02;
        m.acceleration = 0.002;
        m.deceleration = 0.002;
        m.jerk = 0.002;
        if(!rig3.group.submit_linear(m)) return fail("cfg: interrupt move");
        for(int k = 0; k < 20; ++k) rig3.group.cycle();
        if(rig3.group.interrupt(0.01, 0.01) != rt::ErrorCode::ok) {
            return fail("cfg: interrupt");
        }
        // Stopping state -> active_tool_transform_applies() true via stopping
        axis::GroupPosition pos{};
        if(rig3.group.read_cartesian(axis::CoordSystem::mcs,
                                     axis::PositionSource::command, pos) !=
           rt::ErrorCode::ok) {
            return fail("cfg: read_cartesian while stopping");
        }
        for(int k = 0; k < 500 && rig3.group.status() != axis::GroupStatus::interrupted; ++k) {
            rig3.group.cycle();
        }
        if(rig3.group.status() != axis::GroupStatus::interrupted) {
            return fail("cfg: did not reach interrupted");
        }
        // Interrupted state -> active_tool_transform_applies() true via interrupted
        if(rig3.group.read_cartesian(axis::CoordSystem::mcs,
                                     axis::PositionSource::command, pos) !=
           rt::ErrorCode::ok) {
            return fail("cfg: read_cartesian while interrupted");
        }
    }

    return 0;
}

int check_twist_from_joints_and_differential_edges()
{
    const double nan = std::numeric_limits<double>::quiet_NaN();

    // Empty / disabled / bad CS / bad sizes / non-finite
    {
        axis::AxisGroup empty_g;
        axis::GroupPosition q{}, dq{};
        axis::CartesianTwist tw{};
        if(empty_g.read_cartesian_twist_from_joints(axis::CoordSystem::mcs, q, dq, tw) !=
               rt::ErrorCode::invalid_argument ||
           empty_g.read_cartesian_twist(axis::CoordSystem::mcs,
                                        axis::PositionSource::command, tw) !=
               rt::ErrorCode::invalid_argument) {
            return fail("twist: empty group");
        }

        axis::AxisModel a;
        a.set_power(true);
        axis::AxisGroup dis_g;
        dis_g.add_axis(a);
        q.size = 1;
        dq.size = 1;
        if(dis_g.read_cartesian_twist_from_joints(axis::CoordSystem::mcs, q, dq, tw) !=
               rt::ErrorCode::invalid_argument ||
           dis_g.read_cartesian_twist(axis::CoordSystem::mcs,
                                      axis::PositionSource::command, tw) !=
               rt::ErrorCode::invalid_argument) {
            return fail("twist: disabled group");
        }

        dis_g.enable();
        if(dis_g.read_cartesian_twist_from_joints(axis::CoordSystem::wcs, q, dq, tw) !=
           rt::ErrorCode::unsupported) {
            return fail("twist: unsupported cs");
        }
        axis::GroupPosition wrong{};
        wrong.size = 2;
        if(dis_g.read_cartesian_twist_from_joints(axis::CoordSystem::acs, wrong, dq, tw) !=
               rt::ErrorCode::invalid_argument ||
           dis_g.read_cartesian_twist_from_joints(axis::CoordSystem::acs, q, wrong, tw) !=
               rt::ErrorCode::invalid_argument) {
            return fail("twist: size mismatch");
        }
        q.value[0] = nan;
        if(dis_g.read_cartesian_twist_from_joints(axis::CoordSystem::acs, q, dq, tw) !=
           rt::ErrorCode::invalid_argument) {
            return fail("twist: nan q");
        }
        q.value[0] = 0.0;
        dq.value[0] = nan;
        if(dis_g.read_cartesian_twist_from_joints(axis::CoordSystem::acs, q, dq, tw) !=
           rt::ErrorCode::invalid_argument) {
            return fail("twist: nan dq");
        }
        // 1-axis valid acs and mcs twist (covers axes_.size() > 1 false on L203, L228)
        dq.value[0] = 0.25;
        if(dis_g.read_cartesian_twist_from_joints(axis::CoordSystem::acs, q, dq, tw) !=
               rt::ErrorCode::ok ||
           !near(tw.linear.x, 0.25, 1e-12) ||
           dis_g.read_cartesian_twist_from_joints(axis::CoordSystem::mcs, q, dq, tw) !=
               rt::ErrorCode::ok ||
           !near(tw.linear.x, 0.25, 1e-12)) {
            return fail("twist: 1-axis acs/mcs");
        }
    }

    // Differential forward_velocity: ok / unsupported (fallback FD) / error + FD edge cases
    {
        GenericRig<3> rig;
        ConfigurableKinematics kin3;
        ConfigurableDifferential diff3;
        if(rig.group.set_kinematics(&kin3) != rt::ErrorCode::ok ||
           rig.group.set_translation_path_differential(&diff3) != rt::ErrorCode::ok) {
            return fail("twist: diff setup");
        }
        axis::GroupPosition q{}, dq{};
        q.size = 3;
        dq.size = 3;
        dq.value[0] = 0.1;
        axis::CartesianTwist tw{};
        // ok
        if(rig.group.read_cartesian_twist_from_joints(axis::CoordSystem::mcs, q, dq, tw) !=
           rt::ErrorCode::ok) {
            return fail("twist: diff ok");
        }
        // unsupported -> falls through to FD
        diff3.fv_result = rt::ErrorCode::unsupported;
        if(rig.group.read_cartesian_twist_from_joints(axis::CoordSystem::mcs, q, dq, tw) !=
               rt::ErrorCode::ok ||
           !near(tw.linear.x, 0.1, 1e-8)) {
            return fail("twist: diff unsupported fallback");
        }
        // error -> returns error directly
        diff3.fv_result = rt::ErrorCode::infeasible;
        if(rig.group.read_cartesian_twist_from_joints(axis::CoordSystem::mcs, q, dq, tw) !=
           rt::ErrorCode::infeasible) {
            return fail("twist: diff error");
        }

        // Remove differential to test FD paths directly
        rig.group.set_translation_path_differential(nullptr);
        // dq_norm <= 1e-15 -> zero twist
        dq.value[0] = 1e-16;
        if(rig.group.read_cartesian_twist_from_joints(axis::CoordSystem::mcs, q, dq, tw) !=
               rt::ErrorCode::ok ||
           tw.linear.x != 0.0) {
            return fail("twist: tiny dq_norm");
        }
        // scale overflow (!std::isfinite(scale))
        dq.value[0] = 1.0e305;
        if(rig.group.read_cartesian_twist_from_joints(axis::CoordSystem::mcs, q, dq, tw) !=
           rt::ErrorCode::invalid_argument) {
            return fail("twist: scale overflow");
        }
        // forward fails on 1st call (q_plus) and on 2nd call (q_minus)
        dq.value[0] = 0.1;
        kin3.forward_calls = 0;
        kin3.fail_forward_on_call = 1;
        if(rig.group.read_cartesian_twist_from_joints(axis::CoordSystem::mcs, q, dq, tw) !=
           rt::ErrorCode::infeasible) {
            return fail("twist: forward r1 fail");
        }
        kin3.forward_calls = 0;
        kin3.fail_forward_on_call = 2;
        if(rig.group.read_cartesian_twist_from_joints(axis::CoordSystem::mcs, q, dq, tw) !=
           rt::ErrorCode::infeasible) {
            return fail("twist: forward r2 fail");
        }
        // Non-finite linear x, y, z
        kin3.fail_forward_on_call = 0;
        kin3.return_nan_x = true;
        if(rig.group.read_cartesian_twist_from_joints(axis::CoordSystem::mcs, q, dq, tw) !=
           rt::ErrorCode::invalid_argument) {
            return fail("twist: nan linear x");
        }
        kin3.return_nan_x = false;
        kin3.return_nan_y = true;
        if(rig.group.read_cartesian_twist_from_joints(axis::CoordSystem::mcs, q, dq, tw) !=
           rt::ErrorCode::invalid_argument) {
            return fail("twist: nan linear y");
        }
        kin3.return_nan_y = false;
        kin3.return_nan_z = true;
        if(rig.group.read_cartesian_twist_from_joints(axis::CoordSystem::mcs, q, dq, tw) !=
           rt::ErrorCode::invalid_argument) {
            return fail("twist: nan linear z");
        }
    }

    // Non-finite angular x/y/z in PoseKinematics twist
    {
        GenericRig<6> rig6;
        ConfigurablePoseKinematics pkin;
        pkin.return_nan_rot = true;
        if(rig6.group.set_pose_kinematics(&pkin, 0.0, 3.0) != rt::ErrorCode::ok) {
            return fail("twist: pose nan setup");
        }
        axis::GroupPosition q{}, dq{};
        q.size = 6;
        dq.size = 6;
        dq.value[3] = 0.1;
        axis::CartesianTwist tw{};
        if(rig6.group.read_cartesian_twist_from_joints(axis::CoordSystem::mcs, q, dq, tw) !=
           rt::ErrorCode::invalid_argument) {
            return fail("twist: pose nan angular");
        }
    }

    return 0;
}

int check_command_velocities_and_jacobian_solvers()
{
    // 1. Joint look-ahead window stopping + arc + curve command_member_velocities
    {
        GenericRig<3> rig;
        auto make_jlin = [](double x, double y, double z, bool blend) {
            axis::GroupCommand c{};
            c.target.size = 3;
            c.target.value[0] = x;
            c.target.value[1] = y;
            c.target.value[2] = z;
            c.velocity = 0.02;
            c.acceleration = 0.002;
            c.deceleration = 0.002;
            c.jerk = 0.002;
            if(blend) {
                c.buffer_mode = axis::BufferMode::blending_high;
                c.transition_mode = axis::TransitionMode::max_corner_deviation;
                c.transition_parameter = 0.05;
            }
            return c;
        };
        auto make_jarc = [](double ax, double ay, double az, double tx, double ty,
                            double tz, axis::CircPathChoice choice, bool blend) {
            axis::GroupCommand c{};
            c.target.size = 3;
            c.target.value[0] = tx;
            c.target.value[1] = ty;
            c.target.value[2] = tz;
            c.aux.size = 3;
            c.aux.value[0] = ax;
            c.aux.value[1] = ay;
            c.aux.value[2] = az;
            c.path_kind = axis::GroupPathKind::circular;
            c.path_choice = choice;
            c.velocity = 0.02;
            c.acceleration = 0.002;
            c.deceleration = 0.002;
            c.jerk = 0.002;
            if(blend) {
                c.buffer_mode = axis::BufferMode::blending_high;
                c.transition_mode = axis::TransitionMode::max_corner_deviation;
                c.transition_parameter = 0.05;
            }
            return c;
        };

        // Run a full joint window: line -> curved corner -> line -> tangent arc (3 axes)
        // querying acs twist every cycle so curve & arc live branches execute.
        if(!rig.group.submit_linear(make_jlin(1.0, 0.0, 0.2, false))) {
            return fail("jw: seg0");
        }
        rig.group.cycle();
        if(!rig.group.submit_linear(make_jlin(1.0, 1.0, 0.4, true))) {
            return fail("jw: seg1");
        }
        // Tangent CCW quarter-circle from (1,1) heading +Y: center (0,1), radius 1 -> via (1-0.2929, 1+0.7071) to (0,2)
        const double s2 = std::sqrt(0.5);
        if(!rig.group.submit_circular(
               make_jarc(s2, 1.0 + s2, 0.5, 0.0, 2.0, 0.6,
                         axis::CircPathChoice::counter_clockwise, true))) {
            return fail("jw: seg2 arc");
        }
        axis::CartesianTwist tw{};
        for(int k = 0; k < 20000; ++k) {
            rig.group.cycle();
            if(rig.group.read_cartesian_twist(axis::CoordSystem::acs,
                                              axis::PositionSource::command, tw) !=
               rt::ErrorCode::ok) {
                return fail("jw: live twist");
            }
            if(rig.group.status() == axis::GroupStatus::standby) break;
        }
        if(rig.group.status() != axis::GroupStatus::standby) {
            return fail("jw: live settle");
        }

        // Now test stopping in joint window across line -> curve -> line -> arc with slow decel
        // so halt traverses line, curve, next line, and arc!
        {
            GenericRig<3> srig;
            if(!srig.group.submit_linear(make_jlin(0.3, 0.0, 0.1, false))) {
                return fail("jw-stop: seg0");
            }
            srig.group.cycle();
            if(!srig.group.submit_linear(make_jlin(0.3, 0.3, 0.2, true))) {
                return fail("jw-stop: seg1");
            }
            if(!srig.group.submit_circular(
                   make_jarc(0.3 - (1.0 - s2) * 0.5, 0.3 + s2 * 0.5, 0.25,
                             -0.2, 0.8, 0.3,
                             axis::CircPathChoice::counter_clockwise, true))) {
                return fail("jw-stop: seg2");
            }
            for(int k = 0; k < 15; ++k) srig.group.cycle();
            if(srig.group.stop(0.0002, 0.0002) != rt::ErrorCode::ok) {
                return fail("jw-stop: stop");
            }
            for(int k = 0; k < 20000; ++k) {
                srig.group.cycle();
                if(srig.group.read_cartesian_twist(axis::CoordSystem::acs,
                                                   axis::PositionSource::command, tw) !=
                   rt::ErrorCode::ok) {
                    return fail("jw-stop: twist");
                }
                if(srig.group.status() == axis::GroupStatus::standby) break;
            }
        }
        // Also stop across a collinear (has_curve == false) joint window junction
        {
            GenericRig<3> crig;
            if(!crig.group.submit_linear(make_jlin(0.2, 0.0, 0.0, false))) {
                return fail("jw-col: seg0");
            }
            crig.group.cycle();
            if(!crig.group.submit_linear(make_jlin(0.8, 0.0, 0.0, true))) {
                return fail("jw-col: seg1");
            }
            for(int k = 0; k < 12; ++k) crig.group.cycle();
            if(crig.group.stop(0.0003, 0.0003) != rt::ErrorCode::ok) {
                return fail("jw-col: stop");
            }
            for(int k = 0; k < 20000; ++k) {
                crig.group.cycle();
                (void)crig.group.read_cartesian_twist(axis::CoordSystem::acs,
                                                      axis::PositionSource::command, tw);
                if(crig.group.status() == axis::GroupStatus::standby) break;
            }
        }

        // Plain 3-axis joint circular move twist (L1058)
        {
            GenericRig<3> cirig;
            if(!cirig.group.submit_circular(
                   make_jarc(0.5, 0.5, 0.1, 1.0, 0.0, 0.2,
                             axis::CircPathChoice::clockwise, false))) {
                return fail("jcirc: submit");
            }
            for(int k = 0; k < 5; ++k) cirig.group.cycle();
            if(cirig.group.read_cartesian_twist(axis::CoordSystem::acs,
                                                axis::PositionSource::command, tw) !=
               rt::ErrorCode::ok) {
                return fail("jcirc: twist");
            }
        }
    }

    // 2. Pose Cartesian: pure rotation (angle_driven), single-chain blend, planar & spatial arcs,
    //    Cartesian window running & stopping (both ACS and PCS twist).
    {
        static const kin::SphericalWrist6R arm(0.3, 0.4, 0.35, 0.08);
        GenericRig<6> rig;
        if(rig.group.set_pose_kinematics(&arm, 0.0, 3.0) != rt::ErrorCode::ok ||
           rig.group.set_workpiece_frame_rpy(0.05, -0.02, 0.01, 0.0, 0.0, 0.2) !=
               rt::ErrorCode::ok) {
            return fail("pcart: setup");
        }
        const double q0[6] = {0.3, 0.6, 1.0, -0.4, 0.9, 0.2};
        if(!rig.group.submit_linear(joint_command(q0)) || settle_group(rig.group) < 0) {
            return fail("pcart: approach");
        }
        axis::GroupPosition p0{};
        if(rig.group.read_cartesian(axis::CoordSystem::mcs,
                                    axis::PositionSource::command, p0) !=
           rt::ErrorCode::ok) {
            return fail("pcart: read p0");
        }

        // Pure rotation (angle_driven == true) + tick-0 zero velocity (L490-491)
        axis::GroupCommand rot_cmd = pose_command(
            p0.value[0], p0.value[1], p0.value[2],
            p0.value[3], p0.value[4], p0.value[5] + 0.3);
        rot_cmd.interpolation_space = axis::InterpolationSpace::cartesian;
        rot_cmd.velocity = 0.01;
        rot_cmd.acceleration = 0.002;
        rot_cmd.deceleration = 0.002;
        rot_cmd.jerk = 0.002;
        if(!rig.group.submit_linear(rot_cmd)) return fail("pcart: rot submit");
        axis::CartesianTwist tw_acs{}, tw_pcs{};
        // Tick 0: st.velocity == 0 -> hits zero twist early exit in solve_cartesian_joint_velocities
        if(rig.group.read_cartesian_twist(axis::CoordSystem::acs,
                                          axis::PositionSource::command, tw_acs) !=
           rt::ErrorCode::ok) {
            return fail("pcart: rot tick0 twist");
        }
        for(int k = 0; k < 10; ++k) rig.group.cycle();
        if(rig.group.read_cartesian_twist(axis::CoordSystem::acs,
                                          axis::PositionSource::command, tw_acs) !=
               rt::ErrorCode::ok ||
           rig.group.read_cartesian_twist(axis::CoordSystem::pcs,
                                          axis::PositionSource::command, tw_pcs) !=
               rt::ErrorCode::ok) {
            return fail("pcart: rot mid twist");
        }
        if(settle_group(rig.group) < 0) return fail("pcart: rot settle");

        // Single-chain Cartesian blend (pose_window_enabled_ == false) -> query acs & pcs on every cycle
        axis::GroupCommand b1 = pose_command(
            p0.value[0] + 0.08, p0.value[1], p0.value[2],
            p0.value[3], p0.value[4], p0.value[5] + 0.3);
        b1.interpolation_space = axis::InterpolationSpace::cartesian;
        b1.velocity = 0.005;
        b1.acceleration = 0.001;
        b1.deceleration = 0.001;
        b1.jerk = 0.001;
        if(!rig.group.submit_linear(b1)) return fail("pcart: chain b1");
        rig.group.cycle();
        axis::GroupCommand b2 = pose_command(
            p0.value[0] + 0.08, p0.value[1] + 0.08, p0.value[2],
            p0.value[3], p0.value[4], p0.value[5] + 0.4);
        b2.interpolation_space = axis::InterpolationSpace::cartesian;
        b2.buffer_mode = axis::BufferMode::blending_high;
        b2.transition_mode = axis::TransitionMode::max_corner_deviation;
        b2.transition_parameter = 0.015;
        b2.velocity = 0.005;
        b2.acceleration = 0.001;
        b2.deceleration = 0.001;
        b2.jerk = 0.001;
        if(!rig.group.submit_linear(b2)) return fail("pcart: chain b2");
        for(int k = 0; k < 20000; ++k) {
            rig.group.cycle();
            if(rig.group.read_cartesian_twist(axis::CoordSystem::acs,
                                              axis::PositionSource::command, tw_acs) !=
                   rt::ErrorCode::ok ||
               rig.group.read_cartesian_twist(axis::CoordSystem::pcs,
                                              axis::PositionSource::command, tw_pcs) !=
                   rt::ErrorCode::ok) {
                return fail("pcart: chain twist");
            }
            if(rig.group.status() == axis::GroupStatus::standby) break;
        }

        // Planar helical Cartesian arc (xy_helical -> !seg.arc.spatial)
        axis::GroupPosition pa{};
        rig.group.read_cartesian(axis::CoordSystem::mcs, axis::PositionSource::command, pa);
        axis::GroupCommand arc_xy = pose_command(
            pa.value[0] - 0.06, pa.value[1], pa.value[2] + 0.02,
            pa.value[3], pa.value[4], pa.value[5]);
        arc_xy.aux = arc_xy.target;
        arc_xy.aux.value[0] = pa.value[0] - 0.03;
        arc_xy.aux.value[1] = pa.value[1] - 0.03;
        arc_xy.aux.value[2] = pa.value[2] + 0.01;
        arc_xy.path_kind = axis::GroupPathKind::circular;
        arc_xy.path_choice = axis::CircPathChoice::clockwise;
        arc_xy.interpolation_space = axis::InterpolationSpace::cartesian;
        arc_xy.velocity = 0.005;
        arc_xy.acceleration = 0.001;
        arc_xy.deceleration = 0.001;
        arc_xy.jerk = 0.001;
        if(!rig.group.submit_circular(arc_xy)) return fail("pcart: arc_xy");
        for(int k = 0; k < 10; ++k) rig.group.cycle();
        if(rig.group.read_cartesian_twist(axis::CoordSystem::acs,
                                          axis::PositionSource::command, tw_acs) !=
               rt::ErrorCode::ok ||
           rig.group.read_cartesian_twist(axis::CoordSystem::pcs,
                                          axis::PositionSource::command, tw_pcs) !=
               rt::ErrorCode::ok) {
            return fail("pcart: arc_xy twist");
        }
        if(settle_group(rig.group) < 0) return fail("pcart: arc_xy settle");

        // Pose Cartesian window: running (line + corner, with orientation change) + stopping across pieces
        if(!rig.group.submit_linear(joint_command(q0)) || settle_group(rig.group) < 0) {
            return fail("pcart: reset q0");
        }
        if(rig.group.set_pose_window_enabled(true) != rt::ErrorCode::ok) {
            return fail("pcart: enable pose window");
        }
        axis::GroupPosition pw{};
        rig.group.read_cartesian(axis::CoordSystem::mcs, axis::PositionSource::command, pw);
        axis::GroupCommand w1 = pose_command(
            pw.value[0] + 0.04, pw.value[1], pw.value[2],
            pw.value[3], pw.value[4], pw.value[5] + 0.15);
        w1.interpolation_space = axis::InterpolationSpace::cartesian;
        w1.velocity = 0.005;
        w1.acceleration = 0.001;
        w1.deceleration = 0.001;
        w1.jerk = 0.001;
        if(!rig.group.submit_linear(w1)) return fail("pcart: w1");
        rig.group.cycle();
        axis::GroupCommand w2 = pose_command(
            pw.value[0] + 0.04, pw.value[1] + 0.04, pw.value[2],
            pw.value[3], pw.value[4], pw.value[5] + 0.30);
        w2.interpolation_space = axis::InterpolationSpace::cartesian;
        w2.buffer_mode = axis::BufferMode::blending_high;
        w2.transition_mode = axis::TransitionMode::max_corner_deviation;
        w2.transition_parameter = 0.015;
        w2.velocity = 0.005;
        w2.acceleration = 0.001;
        w2.deceleration = 0.001;
        w2.jerk = 0.001;
        if(!rig.group.submit_linear(w2)) return fail("pcart: w2");
        for(int k = 0; k < 20000; ++k) {
            rig.group.cycle();
            if(rig.group.read_cartesian_twist(axis::CoordSystem::acs,
                                              axis::PositionSource::command, tw_acs) !=
                   rt::ErrorCode::ok ||
               rig.group.read_cartesian_twist(axis::CoordSystem::pcs,
                                              axis::PositionSource::command, tw_pcs) !=
                   rt::ErrorCode::ok) {
                return fail("pcart: window live twist");
            }
            if(rig.group.status() == axis::GroupStatus::standby) break;
        }
        // Now stop mid-window with gentle decel so halt crosses corner into second line!
        rig.group.read_cartesian(axis::CoordSystem::mcs, axis::PositionSource::command, pw);
        w1 = pose_command(pw.value[0] - 0.04, pw.value[1], pw.value[2],
                          pw.value[3], pw.value[4], pw.value[5] - 0.1);
        w1.interpolation_space = axis::InterpolationSpace::cartesian;
        w1.velocity = 0.005;
        w1.acceleration = 0.001;
        w1.deceleration = 0.001;
        w1.jerk = 0.001;
        if(!rig.group.submit_linear(w1)) return fail("pcart: ws1");
        rig.group.cycle();
        w2 = pose_command(pw.value[0] - 0.04, pw.value[1] + 0.06, pw.value[2],
                          pw.value[3], pw.value[4], pw.value[5] - 0.2);
        w2.interpolation_space = axis::InterpolationSpace::cartesian;
        w2.buffer_mode = axis::BufferMode::blending_high;
        w2.transition_mode = axis::TransitionMode::max_corner_deviation;
        w2.transition_parameter = 0.01;
        w2.velocity = 0.005;
        w2.acceleration = 0.001;
        w2.deceleration = 0.001;
        w2.jerk = 0.001;
        if(!rig.group.submit_linear(w2)) return fail("pcart: ws2");
        for(int k = 0; k < 6; ++k) rig.group.cycle();
        if(rig.group.stop(0.0001, 0.0001) != rt::ErrorCode::infeasible) {
            return fail("pcart: window stop infeasible");
        }
        if(rig.group.stop(0.002, 0.002) != rt::ErrorCode::ok) {
            return fail("pcart: window stop");
        }
        for(int k = 0; k < 20000; ++k) {
            rig.group.cycle();
            if(rig.group.read_cartesian_twist(axis::CoordSystem::acs,
                                              axis::PositionSource::command, tw_acs) !=
                   rt::ErrorCode::ok ||
               rig.group.read_cartesian_twist(axis::CoordSystem::pcs,
                                              axis::PositionSource::command, tw_pcs) !=
                   rt::ErrorCode::ok) {
                return fail("pcart: window stop twist");
            }
            if(rig.group.status() == axis::GroupStatus::standby) break;
        }
    }

    // 3. Direct path & dynamic PCS twist (L346, L1035)
    {
        GenericRig<2> drig;
        axis::GroupCommand dcmd{};
        dcmd.target.size = 2;
        dcmd.target.value[0] = 1.0;
        dcmd.target.value[1] = 0.5;
        dcmd.velocity = 0.05;
        dcmd.acceleration = 0.01;
        dcmd.deceleration = 0.01;
        dcmd.jerk = 0.01;
        if(!drig.group.submit_direct(dcmd)) return fail("direct: submit");
        for(int k = 0; k < 5; ++k) drig.group.cycle();
        axis::CartesianTwist tw{};
        if(drig.group.read_cartesian_twist(axis::CoordSystem::acs,
                                           axis::PositionSource::command, tw) !=
           rt::ErrorCode::ok) {
            return fail("direct: twist");
        }
    }

    {
        GenericRig<3> dynrig;
        ConfigurableKinematics kin3;
        if(dynrig.group.set_kinematics(&kin3) != rt::ErrorCode::ok) {
            return fail("dynpcs: kin");
        }
        axis::AxisModel conv;
        conv.set_power(true);
        axis::ToolData id{};
        if(!dynrig.group.track_conveyor(conv, id, id, axis::CoordSystem::pcs,
                                        axis::BufferMode::aborting)) {
            return fail("dynpcs: track");
        }
        axis::GroupCommand c{};
        c.target.size = 3;
        c.target.value[0] = 0.5;
        c.coord_system = axis::CoordSystem::pcs;
        c.interpolation_space = axis::InterpolationSpace::cartesian;
        c.velocity = 0.02;
        c.acceleration = 0.002;
        c.deceleration = 0.002;
        c.jerk = 0.002;
        if(!dynrig.group.submit_linear(c)) return fail("dynpcs: submit");
        for(int k = 0; k < 5; ++k) dynrig.group.cycle();
        axis::CartesianTwist tw{};
        if(dynrig.group.read_cartesian_twist(axis::CoordSystem::acs,
                                             axis::PositionSource::command, tw) !=
           rt::ErrorCode::ok) {
            return fail("dynpcs: acs twist");
        }
    }

    // 4. Jacobian edge cases via ConfigurablePoseKinematics & ConfigurableKinematics
    //    during active Cartesian linear motion (calling read_cartesian_twist(acs, command)).
    {
        // Pose Jacobian: zero_last_col (at_cap + singular), all_zero_cols (max_diag<=1e-24),
        // noisy (!converged), return_nan_pos (col_out nan), huge q (h > kMaxStep).
        auto run_pose_jac = [](auto configure_fn, rt::ErrorCode expected) -> bool {
            GenericRig<6> rig;
            ConfigurablePoseKinematics pkin;
            if(rig.group.set_pose_kinematics(&pkin, 0.0, 10.0) != rt::ErrorCode::ok) {
                return false;
            }
            axis::GroupCommand c = pose_command(0.5, 0.2, 0.1, 0.1, 0.0, 0.0);
            c.interpolation_space = axis::InterpolationSpace::cartesian;
            c.velocity = 0.02;
            c.acceleration = 0.004;
            c.deceleration = 0.004;
            c.jerk = 0.004;
            if(!rig.group.submit_linear(c)) return false;
            for(int k = 0; k < 5; ++k) rig.group.cycle();
            configure_fn(pkin, rig);
            axis::CartesianTwist tw{};
            return rig.group.read_cartesian_twist(
                       axis::CoordSystem::acs, axis::PositionSource::command, tw) ==
                   expected;
        };

        if(!run_pose_jac([](ConfigurablePoseKinematics &p, GenericRig<6> &) {
               p.zero_last_col = true;
           }, rt::ErrorCode::precondition_failed)) {
            return fail("jac-pose: zero_last_col");
        }
        if(!run_pose_jac([](ConfigurablePoseKinematics &p, GenericRig<6> &) {
               p.all_zero_cols = true;
           }, rt::ErrorCode::precondition_failed)) {
            return fail("jac-pose: all_zero_cols");
        }
        if(!run_pose_jac([](ConfigurablePoseKinematics &p, GenericRig<6> &) {
               p.noisy = true;
           }, rt::ErrorCode::precondition_failed)) {
            return fail("jac-pose: noisy");
        }
        if(!run_pose_jac([](ConfigurablePoseKinematics &p, GenericRig<6> &) {
               p.return_nan_pos = true;
           }, rt::ErrorCode::invalid_argument)) {
            return fail("jac-pose: nan pos");
        }
        if(!run_pose_jac([](ConfigurablePoseKinematics &, GenericRig<6> &) {},
                         rt::ErrorCode::ok)) {
            return fail("jac-pose: baseline");
        }
        // Huge joint position (h = 512 * eps * |q| > kMaxStep = 1e-2)
        {
            GenericRig<6> rig;
            ConfigurablePoseKinematics pkin;
            if(rig.axes[0].set_position(1.0e14) != rt::ErrorCode::ok ||
               rig.group.set_pose_kinematics(&pkin, 0.0, 1.0e15) != rt::ErrorCode::ok) {
                return fail("jac-pose: huge q setup");
            }
            axis::GroupCommand c = pose_command(1.0e14 + 0.5, 0.2, 0.1, 0.1, 0.0, 0.0);
            c.interpolation_space = axis::InterpolationSpace::cartesian;
            c.velocity = 0.02;
            c.acceleration = 0.004;
            c.deceleration = 0.004;
            c.jerk = 0.004;
            if(!rig.group.submit_linear(c)) return fail("jac-pose: huge q submit");
            for(int k = 0; k < 5; ++k) rig.group.cycle();
            axis::CartesianTwist tw{};
            if(rig.group.read_cartesian_twist(axis::CoordSystem::acs,
                                              axis::PositionSource::command, tw) !=
               rt::ErrorCode::precondition_failed) {
                return fail("jac-pose: huge q h>kMaxStep");
            }
        }
    }

    {
        // Translational Jacobian: 2D (m==2), 3D large_z (mz>m_max), zero_output (m_max==0),
        // fail_forward_on_call 1 & 2, nan, zero_col (at_cap + singular), noisy (!converged).
        GenericRig<2> rig2;
        ConfigurableKinematics k2;
        k2.joints = 2;
        k2.cartesians = 2;
        if(rig2.group.set_kinematics(&k2) != rt::ErrorCode::ok) return fail("jac-2d: kin");
        axis::GroupCommand c2{};
        c2.target.size = 2;
        c2.target.value[0] = 0.5;
        c2.target.value[1] = 0.3;
        c2.coord_system = axis::CoordSystem::mcs;
        c2.interpolation_space = axis::InterpolationSpace::cartesian;
        c2.velocity = 0.02;
        c2.acceleration = 0.004;
        c2.deceleration = 0.004;
        c2.jerk = 0.004;
        if(!rig2.group.submit_linear(c2)) return fail("jac-2d: submit");
        for(int k = 0; k < 5; ++k) rig2.group.cycle();
        axis::CartesianTwist tw{};
        if(rig2.group.read_cartesian_twist(axis::CoordSystem::acs,
                                           axis::PositionSource::command, tw) !=
           rt::ErrorCode::ok) {
            return fail("jac-2d: twist");
        }

        auto run_kin3_jac = [](auto configure_fn, rt::ErrorCode expected) -> bool {
            GenericRig<3> rig;
            ConfigurableKinematics k3;
            if(rig.group.set_kinematics(&k3) != rt::ErrorCode::ok) return false;
            axis::GroupCommand c{};
            c.target.size = 3;
            c.target.value[0] = 0.5;
            c.target.value[1] = 0.3;
            c.target.value[2] = 0.2;
            c.coord_system = axis::CoordSystem::mcs;
            c.interpolation_space = axis::InterpolationSpace::cartesian;
            c.velocity = 0.02;
            c.acceleration = 0.004;
            c.deceleration = 0.004;
            c.jerk = 0.004;
            if(!rig.group.submit_linear(c)) return false;
            for(int k = 0; k < 5; ++k) rig.group.cycle();
            configure_fn(k3);
            axis::CartesianTwist out{};
            return rig.group.read_cartesian_twist(
                       axis::CoordSystem::acs, axis::PositionSource::command, out) ==
                   expected;
        };

        if(!run_kin3_jac([](ConfigurableKinematics &k) { k.large_z = true; },
                         rt::ErrorCode::ok) ||
           !run_kin3_jac([](ConfigurableKinematics &k) { k.zero_output = true; },
                         rt::ErrorCode::precondition_failed) ||
           !run_kin3_jac([](ConfigurableKinematics &k) {
               k.forward_calls = 0;
               k.fail_forward_on_call = 1;
           }, rt::ErrorCode::infeasible) ||
           !run_kin3_jac([](ConfigurableKinematics &k) {
               k.forward_calls = 0;
               k.fail_forward_on_call = 2;
           }, rt::ErrorCode::infeasible) ||
           !run_kin3_jac([](ConfigurableKinematics &k) { k.return_nan_x = true; },
                         rt::ErrorCode::invalid_argument) ||
           !run_kin3_jac([](ConfigurableKinematics &k) { k.zero_col = true; },
                         rt::ErrorCode::precondition_failed) ||
           !run_kin3_jac([](ConfigurableKinematics &k) { k.noisy = true; },
                         rt::ErrorCode::precondition_failed)) {
            return fail("jac-3d: cases");
        }
    }

    // 5. Cartesian takeover active command_member_velocities error / NaN / zero-residual axis
    {
        GenericRig<3> rig;
        const double scale[3] = {1.0, 1.0, 1.0};
        const double offset[3] = {0.0, 0.0, 0.0};
        kin::CartesianGantry gantry(3, scale, offset);
        ConfigurableDifferential diff;
        if(rig.group.set_kinematics(&gantry) != rt::ErrorCode::ok ||
           rig.group.set_translation_path_differential(&diff) != rt::ErrorCode::ok) {
            return fail("ctake-vel: setup");
        }
        axis::GroupCommand c1{};
        c1.target.size = 3;
        c1.target.value[0] = 2.0;
        c1.coord_system = axis::CoordSystem::mcs;
        c1.interpolation_space = axis::InterpolationSpace::cartesian;
        c1.velocity = 0.02;
        c1.acceleration = 0.002;
        c1.deceleration = 0.002;
        c1.jerk = 0.002;
        if(!rig.group.submit_linear(c1)) return fail("ctake-vel: c1");
        for(int k = 0; k < 25; ++k) rig.group.cycle();
        // Takeover in XY only (Z has zero residual -> segment_count() == 0)
        axis::GroupCommand c2 = c1;
        c2.target.value[0] = 1.0;
        c2.target.value[1] = 2.0;
        c2.target.value[2] = 0.0;
        c2.buffer_mode = axis::BufferMode::aborting;
        if(!rig.group.submit_linear(c2) || !rig.group.cartesian_connector_active()) {
            return fail("ctake-vel: c2 takeover");
        }
        rig.group.cycle();
        axis::CartesianTwist tw{};
        if(rig.group.read_cartesian_twist(axis::CoordSystem::acs,
                                          axis::PositionSource::command, tw) !=
           rt::ErrorCode::ok) {
            return fail("ctake-vel: ok twist");
        }
        diff.ld_result = rt::ErrorCode::infeasible;
        if(rig.group.read_cartesian_twist(axis::CoordSystem::acs,
                                          axis::PositionSource::command, tw) !=
           rt::ErrorCode::infeasible) {
            return fail("ctake-vel: ld error");
        }
        diff.ld_result = rt::ErrorCode::ok;
        diff.ld_nan = true;
        if(rig.group.read_cartesian_twist(axis::CoordSystem::acs,
                                          axis::PositionSource::command, tw) !=
           rt::ErrorCode::invalid_argument) {
            return fail("ctake-vel: ld nan");
        }
    }

    return 0;
}

int check_coordinate_frame_and_target_branches()
{
    // 1. select_orientation_interpolation: shortest_path with ACS on pose group -> unsupported (L1698)
    //    and apply_coordinate_frame blending_high on pose group -> unsupported (L1745)
    {
        static const kin::SphericalWrist6R arm(0.3, 0.4, 0.35, 0.08);
        GenericRig<6> rig;
        if(rig.group.set_pose_kinematics(&arm, 0.0, 3.0) != rt::ErrorCode::ok) {
            return fail("frame: pose setup");
        }
        axis::GroupCommand acs_orient = pose_command(0.1, 0.1, 0.1, 0.0, 0.0, 0.0);
        acs_orient.coord_system = axis::CoordSystem::acs;
        acs_orient.orientation_mode = axis::OrientationMode::shortest_path;
        const auto r1 = rig.group.submit_linear(acs_orient);
        if(r1 || r1.error() != rt::ErrorCode::unsupported) {
            return fail("frame: orient acs unsupported");
        }
        axis::GroupCommand bh = pose_command(0.35, 0.15, 0.55, 0.0, 0.0, 0.0);
        bh.buffer_mode = axis::BufferMode::blending_high;
        bh.transition_mode = axis::TransitionMode::max_corner_deviation;
        bh.transition_parameter = 0.01;
        const auto r2 = rig.group.submit_linear(bh);
        if(r2 || r2.error() != rt::ErrorCode::unsupported) {
            return fail("frame: pose blending_high unsupported");
        }
    }

    // 2. Translational kinematics: circular border/radius, cartesian_velocity_limit
    //    (euclidean, zero-length, forward fail, circular), relative MCS & PCS + forward fail.
    {
        GenericRig<3> rig;
        static const kin::Scara scara(0.4, 0.3, true);
        if(rig.group.set_kinematics(&scara) != rt::ErrorCode::ok ||
           rig.group.set_workpiece_frame_rpy(0.05, 0.02, 0.01, 0.0, 0.0, 0.1) !=
               rt::ErrorCode::ok) {
            return fail("frame: scara setup");
        }
        // Move to reachable point
        axis::GroupCommand init{};
        init.target.size = 3;
        init.target.value[0] = 0.4;
        init.target.value[1] = 0.2;
        init.target.value[2] = 0.1;
        init.coord_system = axis::CoordSystem::mcs;
        init.velocity = 0.05;
        init.acceleration = 0.01;
        init.deceleration = 0.01;
        init.jerk = 0.01;
        if(!rig.group.submit_linear(init) || settle_group(rig.group) < 0) {
            return fail("frame: scara init");
        }
        // Relative MCS and PCS linear (hits solve_cartesian_target relative=true pcs=false/true)
        axis::GroupCommand rel_mcs = init;
        rel_mcs.relative = true;
        rel_mcs.target.value[0] = 0.02;
        rel_mcs.target.value[1] = -0.02;
        rel_mcs.target.value[2] = 0.01;
        if(!rig.group.submit_linear(rel_mcs) || settle_group(rig.group) < 0) {
            return fail("frame: scara rel mcs");
        }
        axis::GroupCommand rel_pcs = rel_mcs;
        rel_pcs.coord_system = axis::CoordSystem::pcs;
        if(!rig.group.submit_linear(rel_pcs) || settle_group(rig.group) < 0) {
            return fail("frame: scara rel pcs");
        }
        // Joint-space circular in MCS with border (valid & unreachable aux) and radius
        axis::GroupCommand circ_b = init;
        circ_b.path_kind = axis::GroupPathKind::circular;
        circ_b.circ_mode = axis::CircMode::border;
        circ_b.target.value[0] = 0.35;
        circ_b.target.value[1] = 0.25;
        circ_b.target.value[2] = 0.1;
        circ_b.aux.size = 3;
        circ_b.aux.value[0] = 5.0; // unreachable aux -> L1807
        circ_b.aux.value[1] = 5.0;
        circ_b.aux.value[2] = 0.1;
        const auto bad_aux = rig.group.submit_circular(circ_b);
        if(bad_aux || bad_aux.error() != rt::ErrorCode::infeasible) {
            return fail("frame: scara circ bad aux");
        }
        circ_b.aux.value[0] = 0.38;
        circ_b.aux.value[1] = 0.23;
        if(!rig.group.submit_circular(circ_b) || settle_group(rig.group) < 0) {
            return fail("frame: scara circ border ok");
        }
        // Cartesian velocity limit + euclidean metric + zero-length move + circular
        if(rig.group.set_cartesian_velocity_limit(0.01) != rt::ErrorCode::ok) {
            return fail("frame: vel limit");
        }
        axis::GroupCommand euc = init;
        euc.target.value[0] = 0.30;
        euc.target.value[1] = 0.28;
        euc.target.value[2] = 0.12;
        euc.linear_metric = axis::LinearPathMetric::euclidean;
        if(!rig.group.submit_linear(euc) || settle_group(rig.group) < 0) {
            return fail("frame: euc vel limit");
        }
        // Zero-length move with cartesian_velocity_limit > 0 (L1834 false)
        if(!rig.group.submit_linear(euc) || settle_group(rig.group) < 0) {
            return fail("frame: zero-len vel limit");
        }
        // Circular with cartesian_velocity_limit > 0 (L1818 !circular false)
        circ_b.target.value[0] = 0.35;
        circ_b.target.value[1] = 0.22;
        circ_b.aux.value[0] = 0.33;
        circ_b.aux.value[1] = 0.26;
        circ_b.path_choice = axis::CircPathChoice::clockwise;
        if(!rig.group.submit_circular(circ_b) || settle_group(rig.group) < 0) {
            return fail("frame: circ vel limit");
        }
    }

    // Forward failure inside solve_cartesian_target (L1919) and chord sampling (L1849)
    {
        GenericRig<3> rig;
        ConfigurableKinematics kin3;
        if(rig.group.set_kinematics(&kin3) != rt::ErrorCode::ok ||
           rig.group.set_cartesian_velocity_limit(0.01) != rt::ErrorCode::ok) {
            return fail("frame: kin3 setup");
        }
        axis::GroupCommand c{};
        c.target.size = 3;
        c.target.value[0] = 0.3;
        c.coord_system = axis::CoordSystem::mcs;
        c.velocity = 0.05;
        c.acceleration = 0.01;
        c.deceleration = 0.01;
        c.jerk = 0.01;
        // Chord sampling forward fail (L1849)
        kin3.forward_calls = 0;
        kin3.fail_forward_on_call = 1;
        if(rig.group.submit_linear(c)) {
            return fail("frame: chord forward fail");
        }
        // Relative forward fail (L1919)
        c.relative = true;
        kin3.forward_calls = 0;
        kin3.fail_forward_on_call = 1;
        if(rig.group.submit_linear(c)) {
            return fail("frame: relative forward fail");
        }
    }

    // 3. No-kinematics apply_coordinate_frame: relative & absolute, MCS & PCS, linear & circular border
    {
        GenericRig<3> rig;
        if(rig.group.set_workpiece_frame_rpy(0.1, 0.2, 0.0, 0.0, 0.0, 0.3) !=
               rt::ErrorCode::ok ||
           rig.group.set_tool_offset(0.01, 0.02, 0.0) != rt::ErrorCode::ok) {
            return fail("frame: identity setup");
        }
        auto make_c = [](axis::CoordSystem cs, bool rel, double tx, double ty) {
            axis::GroupCommand c{};
            c.target.size = 3;
            c.target.value[0] = tx;
            c.target.value[1] = ty;
            c.coord_system = cs;
            c.relative = rel;
            c.velocity = 0.05;
            c.acceleration = 0.01;
            c.deceleration = 0.01;
            c.jerk = 0.01;
            return c;
        };
        // Relative linear MCS (L1876 false) and PCS (L1876 true)
        if(!rig.group.submit_linear(make_c(axis::CoordSystem::mcs, true, 0.1, 0.0)) ||
           settle_group(rig.group) < 0 ||
           !rig.group.submit_linear(make_c(axis::CoordSystem::pcs, true, 0.1, 0.0)) ||
           settle_group(rig.group) < 0) {
            return fail("frame: identity rel linear");
        }
        // Relative circular border MCS (L1880 true, L1882 false) and PCS (L1882 true)
        axis::GroupCommand rcm = make_c(axis::CoordSystem::mcs, true, 0.2, 0.0);
        rcm.path_kind = axis::GroupPathKind::circular;
        rcm.aux.size = 3;
        rcm.aux.value[0] = 0.1;
        rcm.aux.value[1] = 0.1;
        rcm.path_choice = axis::CircPathChoice::clockwise;
        if(!rig.group.submit_circular(rcm) || settle_group(rig.group) < 0) {
            return fail("frame: identity rel circ mcs");
        }
        axis::GroupCommand rcp = rcm;
        rcp.coord_system = axis::CoordSystem::pcs;
        if(!rig.group.submit_circular(rcp) || settle_group(rig.group) < 0) {
            return fail("frame: identity rel circ pcs");
        }
        // Absolute circular border MCS (L1894 true, L1896 false) and PCS (L1896 true)
        axis::GroupPosition cur{};
        rig.group.read_cartesian(axis::CoordSystem::mcs, axis::PositionSource::command, cur);
        axis::GroupCommand acm = make_c(axis::CoordSystem::mcs, false,
                                        cur.value[0] + 0.2, cur.value[1]);
        acm.path_kind = axis::GroupPathKind::circular;
        acm.aux.size = 3;
        acm.aux.value[0] = cur.value[0] + 0.1;
        acm.aux.value[1] = cur.value[1] + 0.1;
        acm.path_choice = axis::CircPathChoice::clockwise;
        if(!rig.group.submit_circular(acm) || settle_group(rig.group) < 0) {
            return fail("frame: identity abs circ mcs");
        }
        rig.group.read_cartesian(axis::CoordSystem::pcs, axis::PositionSource::command, cur);
        axis::GroupCommand acp = make_c(axis::CoordSystem::pcs, false,
                                        cur.value[0] + 0.2, cur.value[1]);
        acp.path_kind = axis::GroupPathKind::circular;
        acp.aux.size = 3;
        acp.aux.value[0] = cur.value[0] + 0.1;
        acp.aux.value[1] = cur.value[1] + 0.1;
        acp.path_choice = axis::CircPathChoice::clockwise;
        if(!rig.group.submit_circular(acp) || settle_group(rig.group) < 0) {
            return fail("frame: identity abs circ pcs");
        }
        // CircMode::radius for identity relative & absolute (L1880 false, L1894 false)
        axis::GroupCommand rrad = make_c(axis::CoordSystem::mcs, true, 0.2, 0.0);
        rrad.path_kind = axis::GroupPathKind::circular;
        rrad.circ_mode = axis::CircMode::radius;
        rrad.circ_radius = 0.2;
        if(!rig.group.submit_circular(rrad) || settle_group(rig.group) < 0) {
            return fail("frame: identity rel circ radius");
        }
        rig.group.read_cartesian(axis::CoordSystem::mcs, axis::PositionSource::command, cur);
        axis::GroupCommand arad = make_c(axis::CoordSystem::mcs, false,
                                         cur.value[0] + 0.2, cur.value[1]);
        arad.path_kind = axis::GroupPathKind::circular;
        arad.circ_mode = axis::CircMode::radius;
        arad.circ_radius = 0.2;
        if(!rig.group.submit_circular(arad) || settle_group(rig.group) < 0) {
            return fail("frame: identity abs circ radius");
        }
    }

    // 4. transform_position full matrix (identity / Kinematics / PoseKinematics,
    //    ACS/MCS/PCS, errors, singularity) + read_cartesian gimbal_lock & actual +
    //    h>=kMaxStep Jacobian cap (L660, L807) + errorstop twist (L1106)
    {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        bool sing = false;
        axis::GroupPosition in{}, out{};

        // Empty group & bad size & NaN & unsupported CS & same CS
        axis::AxisGroup empty_g;
        if(empty_g.transform_position(in, axis::CoordSystem::acs,
                                      axis::CoordSystem::mcs, out, sing) !=
               rt::ErrorCode::invalid_argument ||
           empty_g.read_cartesian(axis::CoordSystem::wcs,
                                  axis::PositionSource::command, out) !=
               rt::ErrorCode::unsupported ||
           empty_g.read_cartesian(axis::CoordSystem::acs,
                                  axis::PositionSource::command, out) !=
               rt::ErrorCode::invalid_argument) {
            return fail("tp: empty guards");
        }

        // Identity 3-axis: ACS <-> MCS <-> PCS
        GenericRig<3> idrig;
        idrig.group.set_workpiece_frame_rpy(0.1, 0.2, 0.3, 0.0, 0.0, 0.4);
        idrig.group.set_tool_offset(0.01, 0.02, 0.03);
        in.size = 2;
        if(idrig.group.transform_position(in, axis::CoordSystem::acs,
                                          axis::CoordSystem::mcs, out, sing) !=
           rt::ErrorCode::invalid_argument) {
            return fail("tp: wrong size");
        }
        in.size = 3;
        in.value[0] = nan;
        if(idrig.group.transform_position(in, axis::CoordSystem::acs,
                                          axis::CoordSystem::mcs, out, sing) !=
           rt::ErrorCode::invalid_argument) {
            return fail("tp: nan");
        }
        in.value = {0.5, 0.3, 0.2};
        if(idrig.group.transform_position(in, axis::CoordSystem::wcs,
                                          axis::CoordSystem::mcs, out, sing) !=
               rt::ErrorCode::unsupported ||
           idrig.group.transform_position(in, axis::CoordSystem::acs,
                                          axis::CoordSystem::tcs, out, sing) !=
               rt::ErrorCode::unsupported ||
           idrig.group.transform_position(in, axis::CoordSystem::acs,
                                          axis::CoordSystem::acs, out, sing) !=
               rt::ErrorCode::ok) {
            return fail("tp: cs guards");
        }
        axis::GroupPosition mcs{}, pcs{}, back_acs{};
        if(idrig.group.transform_position(in, axis::CoordSystem::acs,
                                          axis::CoordSystem::mcs, mcs, sing) != rt::ErrorCode::ok ||
           idrig.group.transform_position(mcs, axis::CoordSystem::mcs,
                                          axis::CoordSystem::pcs, pcs, sing) != rt::ErrorCode::ok ||
           idrig.group.transform_position(pcs, axis::CoordSystem::pcs,
                                          axis::CoordSystem::acs, back_acs, sing) != rt::ErrorCode::ok ||
           !near(back_acs.value[0], in.value[0], 1e-9)) {
            return fail("tp: identity roundtrip");
        }

        // Translational Kinematics: ACS <-> MCS <-> PCS + inverse failure + singularity + radius circ (L1805 false)
        GenericRig<3> krig;
        static const kin::Scara scara(0.4, 0.3, true);
        krig.group.set_kinematics(&scara, 0.5);
        krig.group.set_workpiece_frame_rpy(0.05, 0.02, 0.01, 0.0, 0.0, 0.2);
        in.size = 3;
        in.value = {0.3, 0.8, 0.1};
        if(krig.group.transform_position(in, axis::CoordSystem::acs,
                                         axis::CoordSystem::pcs, pcs, sing) != rt::ErrorCode::ok ||
           krig.group.transform_position(pcs, axis::CoordSystem::pcs,
                                         axis::CoordSystem::acs, back_acs, sing) != rt::ErrorCode::ok) {
            return fail("tp: scara roundtrip");
        }
        axis::GroupPosition far{};
        far.size = 3;
        far.value = {5.0, 5.0, 0.0};
        if(krig.group.transform_position(far, axis::CoordSystem::mcs,
                                         axis::CoordSystem::acs, out, sing) !=
           rt::ErrorCode::infeasible) {
            return fail("tp: scara inverse fail");
        }
        // Joint-space circular CircMode::radius with Kinematics (L1805 false)
        axis::GroupCommand kinit{};
        kinit.target.size = 3;
        kinit.target.value = {0.4, 0.2, 0.1};
        kinit.coord_system = axis::CoordSystem::mcs;
        kinit.velocity = 0.05; kinit.acceleration = 0.01; kinit.deceleration = 0.01; kinit.jerk = 0.01;
        if(!krig.group.submit_linear(kinit) || settle_group(krig.group) < 0) {
            return fail("tp: scara init");
        }
        axis::GroupCommand krad = kinit;
        krad.path_kind = axis::GroupPathKind::circular;
        krad.circ_mode = axis::CircMode::radius;
        krad.circ_radius = 2.0;
        krad.target.value = {0.35, 0.25, 0.1};
        const auto krad_res = krig.group.submit_circular(krad);
        if(krad_res || krad_res.error() != rt::ErrorCode::unsupported) {
            return fail("tp: scara radius circ unsupported");
        }

        // PoseKinematics: ACS <-> MCS <-> PCS + inverse failure + read_cartesian gimbal_lock & actual
        static const kin::SphericalWrist6R arm(0.3, 0.4, 0.35, 0.08);
        GenericRig<6> prig;
        prig.group.set_pose_kinematics(&arm, 0.0, 3.0);
        prig.group.set_workpiece_frame_rpy(0.05, 0.02, 0.01, 0.0, 0.0, 0.2);
        prig.group.set_tool_transform_rpy(0.01, 0.02, 0.03, 0.0, 0.0, 0.1);
        axis::GroupPosition pq{};
        pq.size = 6;
        pq.value = {0.3, 0.6, 1.0, -0.4, 0.9, 0.2};
        axis::GroupPosition pmcs{}, ppcs{}, pback{};
        if(prig.group.transform_position(pq, axis::CoordSystem::acs,
                                         axis::CoordSystem::mcs, pmcs, sing) != rt::ErrorCode::ok ||
           prig.group.transform_position(pmcs, axis::CoordSystem::mcs,
                                         axis::CoordSystem::pcs, ppcs, sing) != rt::ErrorCode::ok ||
           prig.group.transform_position(ppcs, axis::CoordSystem::pcs,
                                         axis::CoordSystem::acs, pback, sing) != rt::ErrorCode::ok) {
            return fail("tp: pose roundtrip");
        }
        axis::GroupPosition pfar{};
        pfar.size = 6;
        pfar.value = {5.0, 5.0, 5.0, 0.0, 0.0, 0.0};
        if(prig.group.transform_position(pfar, axis::CoordSystem::mcs,
                                         axis::CoordSystem::acs, out, sing) !=
           rt::ErrorCode::infeasible) {
            return fail("tp: pose inverse fail");
        }
        bool gimbal = false;
        if(prig.group.read_cartesian(axis::CoordSystem::mcs, axis::PositionSource::actual,
                                     out, &gimbal) != rt::ErrorCode::ok ||
           prig.group.read_cartesian(axis::CoordSystem::acs, axis::PositionSource::actual,
                                     out, &gimbal) != rt::ErrorCode::ok) {
            return fail("tp: read_cartesian actual & gimbal");
        }

        // Jacobian h >= kMaxStep break (L660, L807) by starting q0 = 1e9 (h_init ~ 1.1e-4, hits kMaxStep by attempt 2)
        {
            GenericRig<6> hrig;
            ConfigurablePoseKinematics hpkin;
            hrig.axes[0].set_position(1.0e9);
            hrig.group.set_pose_kinematics(&hpkin, 0.0, 1.0e10);
            axis::GroupCommand hc = pose_command(1.0e9 + 0.5, 0.2, 0.1, 0.1, 0.0, 0.0);
            hc.interpolation_space = axis::InterpolationSpace::cartesian;
            hc.velocity = 0.02; hc.acceleration = 0.004; hc.deceleration = 0.004; hc.jerk = 0.004;
            if(!hrig.group.submit_linear(hc)) return fail("jac: h>=kMaxStep pose submit");
            for(int k = 0; k < 5; ++k) hrig.group.cycle();
            hpkin.noisy = true;
            axis::CartesianTwist htw{};
            if(hrig.group.read_cartesian_twist(axis::CoordSystem::acs,
                                               axis::PositionSource::command, htw) !=
               rt::ErrorCode::precondition_failed) {
                return fail("jac: h>=kMaxStep pose L660");
            }
        }
        {
            GenericRig<3> hrig;
            ConfigurableKinematics hkin;
            hrig.axes[0].set_position(1.0e9);
            hrig.group.set_kinematics(&hkin);
            axis::GroupCommand hc{};
            hc.target.size = 3;
            hc.target.value = {1.0e9 + 0.5, 0.2, 0.1};
            hc.coord_system = axis::CoordSystem::mcs;
            hc.interpolation_space = axis::InterpolationSpace::cartesian;
            hc.velocity = 0.02; hc.acceleration = 0.004; hc.deceleration = 0.004; hc.jerk = 0.004;
            if(!hrig.group.submit_linear(hc)) return fail("jac: h>=kMaxStep trans submit");
            for(int k = 0; k < 5; ++k) hrig.group.cycle();
            hkin.noisy = true;
            axis::CartesianTwist htw{};
            if(hrig.group.read_cartesian_twist(axis::CoordSystem::acs,
                                               axis::PositionSource::command, htw) !=
               rt::ErrorCode::precondition_failed) {
                return fail("jac: h>=kMaxStep trans L807");
            }
        }

        // read_cartesian_twist in errorstop (L1106)
        {
            GenericRig<3> erig;
            erig.group.set_group_power(false); // transitions standby -> errorstop
            axis::CartesianTwist etw{};
            if(erig.group.status() == axis::GroupStatus::errorstop &&
               erig.group.read_cartesian_twist(axis::CoordSystem::mcs,
                                               axis::PositionSource::command, etw) !=
                   rt::ErrorCode::ok) {
                return fail("tp: errorstop twist L1106");
            }
        }
    }

    return 0;
}

} // namespace

int main()
{
    int failures = 0;
    failures += check_mcs_pose_oracle();
    failures += check_pcs_workpiece_tool();
    failures += check_acs_passthrough();
    failures += check_rejections();
    failures += check_legacy_frame_special_case();
    failures += check_pose_frame_and_kin_config_validation();
    failures += check_twist_from_joints_and_differential_edges();
    failures += check_command_velocities_and_jacobian_solvers();
    failures += check_coordinate_frame_and_target_branches();
    if(failures == 0) {
        std::printf("pose tests passed\n");
    }
    return failures;
}
