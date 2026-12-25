// Cartesian-interpolation acceptance tests (approved matrix:
// doc/compliance/cartesian-interpolation-semantics.md): opt-in per-cycle
// inverse kinematics on linear segments — the TCP rides a true Cartesian
// line (SCARA/6R linearity oracles), orientation rides the geodesic
// (independent quaternion-slerp oracle), joint steps stay inside the
// velocity budget, mid-segment solver failure is an explicit group
// errorstop, and the whole rejection table reports precise codes.

#include <cmath>
#include <cstdio>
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

struct TriRig
{
    axis::AxisModel x;
    axis::AxisModel y;
    axis::AxisModel z;
    std::unique_ptr<axis::AxisGroup> group_storage{std::make_unique<axis::AxisGroup>()};
    axis::AxisGroup &group{*group_storage};

    TriRig()
    {
        x.set_power(true);
        y.set_power(true);
        z.set_power(true);
        group.add_axis(x);
        group.add_axis(y);
        group.add_axis(z);
        group.enable();
    }

    double position(std::size_t index) const
    {
        const axis::AxisModel *axes[3] = {&x, &y, &z};
        return axes[index]->snapshot().command_position;
    }
};

struct PoseRig
{
    axis::AxisModel axes[6];
    std::unique_ptr<axis::AxisGroup> group_storage{std::make_unique<axis::AxisGroup>()};
    axis::AxisGroup &group{*group_storage};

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

axis::GroupCommand command_for(std::size_t size, const double *target)
{
    axis::GroupCommand command{};
    command.target.size = size;
    for(std::size_t i = 0; i < size; ++i) {
        command.target.value[i] = target[i];
    }
    command.velocity = 0.01;
    command.acceleration = 0.002;
    command.deceleration = 0.002;
    command.jerk = 0.002;
    return command;
}

int settle(axis::AxisGroup &group)
{
    for(int tick = 0; tick < 60000; ++tick) {
        group.cycle();
        if(group.status() == axis::GroupStatus::standby) {
            return 0;
        }
    }
    return 1;
}

// Distance from a point to the segment line through a/b.
double cross_track(geom::Vec3 point, geom::Vec3 a, geom::Vec3 b)
{
    const geom::Vec3 d = b - a;
    const double len2 = d.x * d.x + d.y * d.y + d.z * d.z;
    if(len2 <= 0.0) {
        return geom::norm(point - a);
    }
    const geom::Vec3 r = point - a;
    const double t = (r.x * d.x + r.y * d.y + r.z * d.z) / len2;
    const geom::Vec3 foot{a.x + d.x * t, a.y + d.y * t, a.z + d.z * t};
    return geom::norm(point - foot);
}

// Minimal quaternion utilities for the independent slerp oracle.
struct Quat
{
    double w, x, y, z;
};

Quat quat_from(const double r[3][3])
{
    Quat q{};
    const double trace = r[0][0] + r[1][1] + r[2][2];
    if(trace > 0.0) {
        const double s = std::sqrt(trace + 1.0) * 2.0;
        q.w = 0.25 * s;
        q.x = (r[2][1] - r[1][2]) / s;
        q.y = (r[0][2] - r[2][0]) / s;
        q.z = (r[1][0] - r[0][1]) / s;
    } else if(r[0][0] > r[1][1] && r[0][0] > r[2][2]) {
        const double s = std::sqrt(1.0 + r[0][0] - r[1][1] - r[2][2]) * 2.0;
        q.w = (r[2][1] - r[1][2]) / s;
        q.x = 0.25 * s;
        q.y = (r[0][1] + r[1][0]) / s;
        q.z = (r[0][2] + r[2][0]) / s;
    } else if(r[1][1] > r[2][2]) {
        const double s = std::sqrt(1.0 + r[1][1] - r[0][0] - r[2][2]) * 2.0;
        q.w = (r[0][2] - r[2][0]) / s;
        q.x = (r[0][1] + r[1][0]) / s;
        q.y = 0.25 * s;
        q.z = (r[1][2] + r[2][1]) / s;
    } else {
        const double s = std::sqrt(1.0 + r[2][2] - r[0][0] - r[1][1]) * 2.0;
        q.w = (r[1][0] - r[0][1]) / s;
        q.x = (r[0][2] + r[2][0]) / s;
        q.y = (r[1][2] + r[2][1]) / s;
        q.z = 0.25 * s;
    }
    return q;
}

void quat_to_matrix(Quat q, double r[3][3])
{
    const double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    q.w /= n;
    q.x /= n;
    q.y /= n;
    q.z /= n;
    r[0][0] = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    r[0][1] = 2.0 * (q.x * q.y - q.z * q.w);
    r[0][2] = 2.0 * (q.x * q.z + q.y * q.w);
    r[1][0] = 2.0 * (q.x * q.y + q.z * q.w);
    r[1][1] = 1.0 - 2.0 * (q.x * q.x + q.z * q.z);
    r[1][2] = 2.0 * (q.y * q.z - q.x * q.w);
    r[2][0] = 2.0 * (q.x * q.z - q.y * q.w);
    r[2][1] = 2.0 * (q.y * q.z + q.x * q.w);
    r[2][2] = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
}

void slerp(const Quat &a, Quat b, double t, double r[3][3])
{
    double dot = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
    if(dot < 0.0) {
        b.w = -b.w;
        b.x = -b.x;
        b.y = -b.y;
        b.z = -b.z;
        dot = -dot;
    }
    double wa;
    double wb;
    if(dot > 1.0 - 1e-12) {
        wa = 1.0 - t;
        wb = t;
    } else {
        const double theta = std::acos(dot);
        wa = std::sin((1.0 - t) * theta) / std::sin(theta);
        wb = std::sin(t * theta) / std::sin(theta);
    }
    const Quat mix{wa * a.w + wb * b.w, wa * a.x + wb * b.x, wa * a.y + wb * b.y,
                   wa * a.z + wb * b.z};
    quat_to_matrix(mix, r);
}

// SCARA linearity: with cartesian interpolation the per-cycle TCP stays on
// the commanded line to 1e-8; the default joint-space path measurably bows
// away on the same geometry (proving the flag changes the physics).
int check_scara_linearity()
{
    static const kin::Scara scara(0.4, 0.3, true);
    const geom::Vec3 p0{0.35, 0.25, 0.1};
    const geom::Vec3 p1{0.15, 0.45, 0.3};

    // Reference: joint-space bow on the same segment.
    double joint_bow = 0.0;
    {
        static TriRig rig;
        if(rig.group.set_kinematics(&scara) != rt::ErrorCode::ok) {
            return fail("scara joint setup");
        }
        const double approach[3] = {p0.x, p0.y, p0.z};
        axis::GroupCommand first = command_for(3, approach);
        first.coord_system = axis::CoordSystem::mcs;
        if(!rig.group.submit_linear(first) || settle(rig.group) != 0) {
            return fail("scara joint approach");
        }
        const double target[3] = {p1.x, p1.y, p1.z};
        axis::GroupCommand segment = command_for(3, target);
        segment.coord_system = axis::CoordSystem::mcs;
        if(!rig.group.submit_linear(segment)) {
            return fail("scara joint segment");
        }
        for(int tick = 0; tick < 60000; ++tick) {
            rig.group.cycle();
            double joints[3] = {rig.position(0), rig.position(1), rig.position(2)};
            geom::Vec3 point{};
            if(scara.forward(joints, 3, point) != rt::ErrorCode::ok) {
                return fail("scara joint forward");
            }
            const double bow = cross_track(point, p0, p1);
            if(bow > joint_bow) {
                joint_bow = bow;
            }
            if(rig.group.status() == axis::GroupStatus::standby) {
                break;
            }
        }
        if(joint_bow < 1e-6) {
            return fail("scara joint bow sanity");
        }
    }

    // Probe: cartesian interpolation stays on the line every cycle.
    {
        static TriRig rig;
        if(rig.group.set_kinematics(&scara) != rt::ErrorCode::ok) {
            return fail("scara cart setup");
        }
        const double approach[3] = {p0.x, p0.y, p0.z};
        axis::GroupCommand first = command_for(3, approach);
        first.coord_system = axis::CoordSystem::mcs;
        if(!rig.group.submit_linear(first) || settle(rig.group) != 0) {
            return fail("scara cart approach");
        }
        const double target[3] = {p1.x, p1.y, p1.z};
        axis::GroupCommand segment = command_for(3, target);
        segment.coord_system = axis::CoordSystem::mcs;
        segment.interpolation_space = axis::InterpolationSpace::cartesian;
        if(!rig.group.submit_linear(segment)) {
            return fail("scara cart segment");
        }
        bool stopped_checked = false;
        for(int tick = 0; tick < 60000; ++tick) {
            rig.group.cycle();
            double joints[3] = {rig.position(0), rig.position(1), rig.position(2)};
            geom::Vec3 point{};
            if(scara.forward(joints, 3, point) != rt::ErrorCode::ok) {
                return fail("scara cart forward");
            }
            if(cross_track(point, p0, p1) > 1e-8) {
                std::printf("off line at tick %d: %.3e\n", tick,
                            cross_track(point, p0, p1));
                return fail("scara cart linearity");
            }
            // GroupStop stays on the line too (decision #10): brake once
            // mid-segment, then resume with a fresh cartesian command.
            if(!stopped_checked && tick == 15 &&
               rig.group.status() == axis::GroupStatus::moving) {
                if(rig.group.stop(0.002, 0.002) != rt::ErrorCode::ok) {
                    return fail("scara cart stop");
                }
                stopped_checked = true;
            }
            if(rig.group.status() == axis::GroupStatus::standby) {
                break;
            }
        }
        if(!stopped_checked) {
            return fail("scara cart stop never armed");
        }
        // Finish the segment after the stop.
        axis::GroupCommand resume = command_for(3, target);
        resume.coord_system = axis::CoordSystem::mcs;
        resume.interpolation_space = axis::InterpolationSpace::cartesian;
        if(!rig.group.submit_linear(resume) || settle(rig.group) != 0) {
            return fail("scara cart resume");
        }
        double joints[3] = {rig.position(0), rig.position(1), rig.position(2)};
        geom::Vec3 point{};
        if(scara.forward(joints, 3, point) != rt::ErrorCode::ok ||
           geom::norm(point - p1) > 1e-8) {
            return fail("scara cart endpoint");
        }
    }
    return 0;
}

// 6R pose segment: TCP position on the line, orientation on the geodesic
// (independent quaternion slerp oracle), joint steps inside the budget.
int check_pose_geodesic()
{
    static const kin::SphericalWrist6R arm(0.3, 0.4, 0.35, 0.08);
    static PoseRig rig;
    const double step_gate = 0.5;
    if(rig.group.set_pose_kinematics(&arm, 0.0, step_gate) != rt::ErrorCode::ok ||
       rig.group.set_tool_transform_rpy(0.01, 0.02, 0.03, -0.2, 0.1, 0.4) !=
           rt::ErrorCode::ok) {
        return fail("pose cart setup");
    }
    const double q0[6] = {0.3, 0.6, 1.0, -0.4, 0.9, 0.2};
    if(!rig.group.submit_linear(command_for(6, q0)) || settle(rig.group) != 0) {
        return fail("pose cart approach");
    }

    // Start TCP from the settled joints; target TCP as an RPY command.
    kin::Pose6 start_flange{};
    {
        double joints[6];
        for(std::size_t i = 0; i < 6; ++i) {
            joints[i] = rig.position(i);
        }
        arm.forward(joints, start_flange);
    }
    const geom::RigidTransform tool =
        geom::make_rpy_transform(0.01, 0.02, 0.03, -0.2, 0.1, 0.4);
    geom::RigidTransform start_tcp{};
    start_tcp.translation = geom::Vec3{start_flange.position[0],
                                       start_flange.position[1],
                                       start_flange.position[2]};
    for(int i = 0; i < 3; ++i) {
        for(int j = 0; j < 3; ++j) {
            start_tcp.rotation[i][j] = start_flange.rotation[i][j];
        }
    }
    start_tcp = geom::compose(start_tcp, tool);

    const double target[6] = {0.32, 0.18, 0.5, 0.5, -0.3, 0.9};
    const geom::RigidTransform target_tcp =
        geom::make_rpy_transform(0.32, 0.18, 0.5, 0.5, -0.3, 0.9);
    axis::GroupCommand segment = command_for(6, target);
    segment.coord_system = axis::CoordSystem::mcs;
    segment.interpolation_space = axis::InterpolationSpace::cartesian;
    if(!rig.group.submit_linear(segment)) {
        return fail("pose cart segment");
    }

    const Quat qa = quat_from(start_tcp.rotation);
    const Quat qb = quat_from(target_tcp.rotation);
    const geom::Vec3 a = start_tcp.translation;
    const geom::Vec3 b = target_tcp.translation;
    const double total = geom::norm(b - a);

    double previous[6];
    for(std::size_t i = 0; i < 6; ++i) {
        previous[i] = rig.position(i);
    }
    for(int tick = 0; tick < 120000; ++tick) {
        rig.group.cycle();
        double joints[6];
        double worst_step = 0.0;
        for(std::size_t i = 0; i < 6; ++i) {
            joints[i] = rig.position(i);
            const double step = std::fabs(joints[i] - previous[i]);
            if(step > worst_step) {
                worst_step = step;
            }
            previous[i] = joints[i];
        }
        if(worst_step > 0.5 * step_gate) {
            return fail("pose cart joint budget");
        }
        kin::Pose6 flange{};
        arm.forward(joints, flange);
        geom::RigidTransform tcp{};
        tcp.translation =
            geom::Vec3{flange.position[0], flange.position[1], flange.position[2]};
        for(int i = 0; i < 3; ++i) {
            for(int j = 0; j < 3; ++j) {
                tcp.rotation[i][j] = flange.rotation[i][j];
            }
        }
        tcp = geom::compose(tcp, tool);
        if(cross_track(tcp.translation, a, b) > 1e-8) {
            return fail("pose cart linearity");
        }
        // Geodesic check: slerp parameter from the travelled fraction.
        const double t =
            total > 0.0 ? geom::norm(tcp.translation - a) / total : 1.0;
        double oracle[3][3];
        slerp(qa, qb, t, oracle);
        for(int i = 0; i < 3; ++i) {
            for(int j = 0; j < 3; ++j) {
                if(!near(tcp.rotation[i][j], oracle[i][j], 1e-8)) {
                    return fail("pose cart geodesic");
                }
            }
        }
        if(rig.group.status() == axis::GroupStatus::standby) {
            if(geom::norm(tcp.translation - b) > 1e-8) {
                return fail("pose cart endpoint");
            }
            return 0;
        }
    }
    return fail("pose cart settle");
}

double point_to_segment(geom::Vec3 p, geom::Vec3 a, geom::Vec3 b)
{
    const geom::Vec3 d = b - a;
    const double len2 = d.x * d.x + d.y * d.y + d.z * d.z;
    if(len2 <= 0.0) {
        return geom::norm(p - a);
    }
    double t = ((p.x - a.x) * d.x + (p.y - a.y) * d.y + (p.z - a.z) * d.z) / len2;
    t = t < 0.0 ? 0.0 : (t > 1.0 ? 1.0 : t);
    const geom::Vec3 foot{a.x + d.x * t, a.y + d.y * t, a.z + d.z * t};
    return geom::norm(p - foot);
}

// Cartesian v2-C: the fused chain rides line-corner-line inside the
// tolerance band without stopping at the corner; reflex successors degrade
// to BUFFERED (reported); committed chains are not extensible; joint-mode
// actives reject cartesian blending successors.
int check_cartesian_blend()
{
    static const kin::Scara scara(0.4, 0.3, true);
    const geom::Vec3 p0{0.35, 0.25, 0.1};
    const geom::Vec3 corner{0.15, 0.45, 0.3};
    const geom::Vec3 p2{0.0497, 0.6382, 0.4305}; // gentle ~15 degree turn
    const double tolerance = 0.02;

    static TriRig rig;
    if(rig.group.set_kinematics(&scara) != rt::ErrorCode::ok) {
        return fail("blend setup");
    }
    const double approach[3] = {p0.x, p0.y, p0.z};
    axis::GroupCommand first = command_for(3, approach);
    first.coord_system = axis::CoordSystem::mcs;
    if(!rig.group.submit_linear(first) || settle(rig.group) != 0) {
        return fail("blend approach");
    }
    const double leg[3] = {corner.x, corner.y, corner.z};
    axis::GroupCommand a = command_for(3, leg);
    a.coord_system = axis::CoordSystem::mcs;
    a.interpolation_space = axis::InterpolationSpace::cartesian;
    if(!rig.group.submit_linear(a)) {
        return fail("blend leg a");
    }
    for(int tick = 0; tick < 10; ++tick) {
        rig.group.cycle();
    }
    if(rig.group.status() != axis::GroupStatus::moving) {
        return fail("blend still moving");
    }

    const double succ[3] = {p2.x, p2.y, p2.z};
    axis::GroupCommand b = command_for(3, succ);
    b.coord_system = axis::CoordSystem::mcs;
    b.interpolation_space = axis::InterpolationSpace::cartesian;
    b.buffer_mode = axis::BufferMode::blending_low;
    b.transition_mode = axis::TransitionMode::max_corner_deviation;
    b.transition_parameter = tolerance;
    const rt::Result<std::uint32_t> fused = rig.group.submit_linear(b);
    if(!fused) {
        return fail("blend submit");
    }
    if(rig.group.last_blend_degraded_command() == fused.value()) {
        return fail("blend unexpectedly degraded");
    }

    // v3 window: the committed geometry IS extensible now — append a third
    // gentle segment and expect acceptance (not degraded).
    const geom::Vec3 p3{-0.0123, 0.6932, 0.4865};
    axis::GroupCommand extend = b;
    extend.target.value[0] = p3.x;
    extend.target.value[1] = p3.y;
    extend.target.value[2] = p3.z;
    const rt::Result<std::uint32_t> extended = rig.group.submit_linear(extend);
    if(!extended ||
       rig.group.last_blend_degraded_command() == extended.value()) {
        return fail("window extend");
    }

    double min_speed_near_corner = 1e9;
    geom::Vec3 previous_point{};
    bool have_previous = false;
    for(int tick = 0; tick < 60000; ++tick) {
        rig.group.cycle();
        if(rig.group.status() == axis::GroupStatus::errorstop) {
            return fail("blend errorstop");
        }
        double joints[3] = {rig.position(0), rig.position(1), rig.position(2)};
        geom::Vec3 point{};
        if(scara.forward(joints, 3, point) != rt::ErrorCode::ok) {
            return fail("blend forward");
        }
        const double off1 = point_to_segment(point, p0, corner);
        const double off2 = point_to_segment(point, corner, p2);
        const double off3 = point_to_segment(point, p2, p3);
        double off = off1 < off2 ? off1 : off2;
        off = off < off3 ? off : off3;
        if(off > tolerance + 1e-9) {
            std::printf("blend off-path %.3e at tick %d\n", off, tick);
            return fail("blend tolerance band");
        }
        if(have_previous && geom::norm(point - corner) < 0.05) {
            const double speed = geom::norm(point - previous_point);
            if(speed < min_speed_near_corner) {
                min_speed_near_corner = speed;
            }
        }
        previous_point = point;
        have_previous = true;
        if(rig.group.status() == axis::GroupStatus::standby) {
            if(geom::norm(point - p3) > 1e-8) {
                return fail("blend endpoint");
            }
            break;
        }
    }
    if(min_speed_near_corner < 1e-4) {
        std::printf("corner speed %.3e\n", min_speed_near_corner);
        return fail("blend corner stopped");
    }

    // Reflex successor degrades to BUFFERED and still completes.
    {
        static TriRig reflex_rig;
        if(reflex_rig.group.set_kinematics(&scara) != rt::ErrorCode::ok) {
            return fail("reflex setup");
        }
        axis::GroupCommand start = command_for(3, approach);
        start.coord_system = axis::CoordSystem::mcs;
        if(!reflex_rig.group.submit_linear(start) ||
           settle(reflex_rig.group) != 0) {
            return fail("reflex approach");
        }
        axis::GroupCommand leg_a = command_for(3, leg);
        leg_a.coord_system = axis::CoordSystem::mcs;
        leg_a.interpolation_space = axis::InterpolationSpace::cartesian;
        if(!reflex_rig.group.submit_linear(leg_a)) {
            return fail("reflex leg");
        }
        for(int tick = 0; tick < 10; ++tick) {
            reflex_rig.group.cycle();
        }
        axis::GroupCommand back = command_for(3, approach);
        back.coord_system = axis::CoordSystem::mcs;
        back.interpolation_space = axis::InterpolationSpace::cartesian;
        back.buffer_mode = axis::BufferMode::blending_low;
        back.transition_mode = axis::TransitionMode::max_corner_deviation;
        back.transition_parameter = tolerance;
        const rt::Result<std::uint32_t> degraded =
            reflex_rig.group.submit_linear(back);
        if(!degraded ||
           reflex_rig.group.last_blend_degraded_command() != degraded.value()) {
            return fail("reflex not degraded");
        }
        if(settle(reflex_rig.group) != 0) {
            return fail("reflex settle");
        }
        double joints[3] = {reflex_rig.position(0), reflex_rig.position(1),
                            reflex_rig.position(2)};
        geom::Vec3 point{};
        if(scara.forward(joints, 3, point) != rt::ErrorCode::ok ||
           geom::norm(point - p0) > 1e-8) {
            return fail("reflex endpoint");
        }
    }

    // Mixed-mode: a joint-space active rejects a cartesian blending successor.
    {
        static TriRig mixed;
        if(mixed.group.set_kinematics(&scara) != rt::ErrorCode::ok) {
            return fail("mixed setup");
        }
        axis::GroupCommand start = command_for(3, approach);
        start.coord_system = axis::CoordSystem::mcs;
        if(!mixed.group.submit_linear(start) || settle(mixed.group) != 0) {
            return fail("mixed approach");
        }
        axis::GroupCommand joint_leg = command_for(3, leg);
        joint_leg.coord_system = axis::CoordSystem::mcs;
        if(!mixed.group.submit_linear(joint_leg)) {
            return fail("mixed leg");
        }
        for(int tick = 0; tick < 10; ++tick) {
            mixed.group.cycle();
        }
        axis::GroupCommand cart_blend = command_for(3, succ);
        cart_blend.coord_system = axis::CoordSystem::mcs;
        cart_blend.interpolation_space = axis::InterpolationSpace::cartesian;
        cart_blend.buffer_mode = axis::BufferMode::blending_low;
        cart_blend.transition_mode = axis::TransitionMode::max_corner_deviation;
        cart_blend.transition_parameter = tolerance;
        const rt::Result<std::uint32_t> rejected =
            mixed.group.submit_linear(cart_blend);
        if(rejected || rejected.error() != rt::ErrorCode::unsupported) {
            return fail("mixed rejection");
        }
        if(settle(mixed.group) != 0) {
            return fail("mixed settle");
        }
    }
    return 0;
}

// Cartesian v3 window: a zigzag polyline of gentle corners beats the
// full-stop baseline by the spec margin; a 90-degree corner is accepted
// (slowed at the node, not degraded); GroupStop brakes on the geometry;
// an unreachable extension rejects without disturbing the window.
int check_cartesian_window()
{
    static const kin::Scara scara(0.4, 0.3, true);
    const double tolerance = 0.02;
    constexpr int Points = 7;
    geom::Vec3 pts[Points];
    for(int k = 0; k < Points; ++k) {
        const double theta = 0.6 + 0.35 * static_cast<double>(k);
        pts[k] = geom::Vec3{0.45 * std::cos(theta), 0.45 * std::sin(theta),
                            0.1 + 0.03 * static_cast<double>(k)};
    }

    // Baseline: sequential buffered Cartesian segments (full stop at each).
    long baseline_cycles = 0;
    {
        static TriRig rig;
        if(rig.group.set_kinematics(&scara) != rt::ErrorCode::ok) {
            return fail("window baseline setup");
        }
        const double first[3] = {pts[0].x, pts[0].y, pts[0].z};
        axis::GroupCommand approach = command_for(3, first);
        approach.coord_system = axis::CoordSystem::mcs;
        if(!rig.group.submit_linear(approach) || settle(rig.group) != 0) {
            return fail("window baseline approach");
        }
        for(int k = 1; k < Points; ++k) {
            const double target[3] = {pts[k].x, pts[k].y, pts[k].z};
            axis::GroupCommand seg = command_for(3, target);
            seg.coord_system = axis::CoordSystem::mcs;
            seg.interpolation_space = axis::InterpolationSpace::cartesian;
            seg.buffer_mode = axis::BufferMode::buffered;
            if(!rig.group.submit_linear(seg)) {
                return fail("window baseline segment");
            }
        }
        for(long tick = 0; tick < 200000; ++tick) {
            rig.group.cycle();
            ++baseline_cycles;
            if(rig.group.status() == axis::GroupStatus::standby) {
                break;
            }
        }
    }

    // Probe: the same polyline as one look-ahead window.
    long window_cycles = 0;
    {
        static TriRig rig;
        if(rig.group.set_kinematics(&scara) != rt::ErrorCode::ok) {
            return fail("window setup");
        }
        if(rig.group.set_cartesian_velocity_limit(0.009) != rt::ErrorCode::ok) {
            return fail("window Cartesian velocity limit");
        }
        const double first[3] = {pts[0].x, pts[0].y, pts[0].z};
        axis::GroupCommand approach = command_for(3, first);
        approach.coord_system = axis::CoordSystem::mcs;
        if(!rig.group.submit_linear(approach) || settle(rig.group) != 0) {
            return fail("window approach");
        }
        const double leg1[3] = {pts[1].x, pts[1].y, pts[1].z};
        axis::GroupCommand seg = command_for(3, leg1);
        seg.coord_system = axis::CoordSystem::mcs;
        seg.interpolation_space = axis::InterpolationSpace::cartesian;
        if(!rig.group.submit_linear(seg)) {
            return fail("window first leg");
        }
        for(int tick = 0; tick < 5; ++tick) {
            rig.group.cycle();
            ++window_cycles;
        }
        for(int k = 2; k < Points; ++k) {
            const double target[3] = {pts[k].x, pts[k].y, pts[k].z};
            axis::GroupCommand blend = command_for(3, target);
            blend.coord_system = axis::CoordSystem::mcs;
            blend.interpolation_space = axis::InterpolationSpace::cartesian;
            blend.buffer_mode = axis::BufferMode::blending_low;
            blend.transition_mode = axis::TransitionMode::max_corner_deviation;
            blend.transition_parameter = tolerance;
            const rt::Result<std::uint32_t> accepted =
                rig.group.submit_linear(blend);
            if(!accepted ||
               rig.group.last_blend_degraded_command() == accepted.value()) {
                std::printf("window segment %d degraded\n", k);
                return fail("window extension degraded");
            }
        }
        // Unreachable extension rejects and leaves the window running.
        {
            const double far[3] = {0.9, 0.0, 0.0};
            axis::GroupCommand bad = command_for(3, far);
            bad.coord_system = axis::CoordSystem::mcs;
            bad.interpolation_space = axis::InterpolationSpace::cartesian;
            bad.buffer_mode = axis::BufferMode::blending_low;
            bad.transition_mode = axis::TransitionMode::max_corner_deviation;
            bad.transition_parameter = tolerance;
            const rt::Result<std::uint32_t> rejected = rig.group.submit_linear(bad);
            if(rejected || rejected.error() != rt::ErrorCode::infeasible) {
                return fail("window unreachable extension");
            }
        }
        for(long tick = 0; tick < 200000; ++tick) {
            rig.group.cycle();
            ++window_cycles;
            if(rig.group.status() == axis::GroupStatus::errorstop) {
                return fail("window errorstop");
            }
            double joints[3] = {rig.position(0), rig.position(1), rig.position(2)};
            geom::Vec3 point{};
            if(scara.forward(joints, 3, point) != rt::ErrorCode::ok) {
                return fail("window forward");
            }
            double off = 1e9;
            for(int k = 0; k + 1 < Points; ++k) {
                const double d = point_to_segment(point, pts[k], pts[k + 1]);
                off = d < off ? d : off;
            }
            if(off > tolerance + 1e-9) {
                std::printf("window off-path %.3e\n", off);
                return fail("window tolerance band");
            }
            if(rig.group.status() == axis::GroupStatus::standby) {
                if(geom::norm(point - pts[Points - 1]) > 1e-8) {
                    return fail("window endpoint");
                }
                break;
            }
        }
    }
    if(static_cast<double>(window_cycles) >
       0.8 * static_cast<double>(baseline_cycles)) {
        std::printf("window %ld vs baseline %ld cycles\n", window_cycles,
                    baseline_cycles);
        return fail("window beats baseline");
    }

    // A 90-degree corner joins the window (slowed, not degraded).
    {
        static TriRig rig;
        if(rig.group.set_kinematics(&scara) != rt::ErrorCode::ok) {
            return fail("sharp setup");
        }
        const geom::Vec3 a{0.45, 0.15, 0.1};
        const geom::Vec3 b{0.45, 0.45, 0.1};
        const geom::Vec3 c{0.15, 0.45, 0.1};
        const double first[3] = {a.x, a.y, a.z};
        axis::GroupCommand approach = command_for(3, first);
        approach.coord_system = axis::CoordSystem::mcs;
        if(!rig.group.submit_linear(approach) || settle(rig.group) != 0) {
            return fail("sharp approach");
        }
        const double leg[3] = {b.x, b.y, b.z};
        axis::GroupCommand seg = command_for(3, leg);
        seg.coord_system = axis::CoordSystem::mcs;
        seg.interpolation_space = axis::InterpolationSpace::cartesian;
        if(!rig.group.submit_linear(seg)) {
            return fail("sharp leg");
        }
        for(int tick = 0; tick < 5; ++tick) {
            rig.group.cycle();
        }
        const double succ[3] = {c.x, c.y, c.z};
        axis::GroupCommand blend = command_for(3, succ);
        blend.coord_system = axis::CoordSystem::mcs;
        blend.interpolation_space = axis::InterpolationSpace::cartesian;
        blend.buffer_mode = axis::BufferMode::blending_high;
        blend.transition_mode = axis::TransitionMode::max_corner_deviation;
        blend.transition_parameter = 0.01;
        const rt::Result<std::uint32_t> accepted = rig.group.submit_linear(blend);
        if(!accepted ||
           rig.group.last_blend_degraded_command() == accepted.value()) {
            return fail("sharp corner degraded");
        }
        if(settle(rig.group) != 0) {
            return fail("sharp settle");
        }
        double joints[3] = {rig.position(0), rig.position(1), rig.position(2)};
        geom::Vec3 point{};
        if(scara.forward(joints, 3, point) != rt::ErrorCode::ok ||
           geom::norm(point - c) > 1e-8) {
            return fail("sharp endpoint");
        }
    }

    // PCS commands use the same Cartesian window machinery after the
    // workpiece transform is resolved at submit time.
    {
        static TriRig rig;
        if(rig.group.set_kinematics(&scara) != rt::ErrorCode::ok ||
           rig.group.set_workpiece_frame(0.02, -0.01, 0.0, 0.0) != rt::ErrorCode::ok) {
            return fail("PCS window setup");
        }
        const double a[3] = {0.40, 0.10, 0.10};
        const double b[3] = {0.38, 0.18, 0.12};
        const double c[3] = {0.32, 0.24, 0.14};
        axis::GroupCommand approach = command_for(3, a);
        approach.coord_system = axis::CoordSystem::pcs;
        if(!rig.group.submit_linear(approach) || settle(rig.group) != 0) {
            return fail("PCS window approach");
        }
        axis::GroupCommand first = command_for(3, b);
        first.coord_system = axis::CoordSystem::pcs;
        first.interpolation_space = axis::InterpolationSpace::cartesian;
        if(!rig.group.submit_linear(first)) return fail("PCS window first leg");
        for(int tick = 0; tick < 5; ++tick) rig.group.cycle();
        axis::GroupCommand blend = command_for(3, c);
        blend.coord_system = axis::CoordSystem::pcs;
        blend.interpolation_space = axis::InterpolationSpace::cartesian;
        blend.buffer_mode = axis::BufferMode::blending_low;
        blend.transition_mode = axis::TransitionMode::max_corner_deviation;
        blend.transition_parameter = 0.01;
        if(!rig.group.submit_linear(blend) || settle(rig.group) != 0) {
            return fail("PCS window blend");
        }
        const double joints[3] = {rig.position(0), rig.position(1), rig.position(2)};
        geom::Vec3 reached{};
        const geom::Vec3 expected{c[0] + 0.02, c[1] - 0.01, c[2]};
        if(scara.forward(joints, 3, reached) != rt::ErrorCode::ok ||
           geom::norm(reached - expected) > 1e-8) {
            return fail("PCS window endpoint");
        }
    }

    // GroupStop mid-window: controlled stop on the geometry.
    {
        static TriRig rig;
        if(rig.group.set_kinematics(&scara) != rt::ErrorCode::ok) {
            return fail("stop setup");
        }
        const double first[3] = {pts[0].x, pts[0].y, pts[0].z};
        axis::GroupCommand approach = command_for(3, first);
        approach.coord_system = axis::CoordSystem::mcs;
        if(!rig.group.submit_linear(approach) || settle(rig.group) != 0) {
            return fail("stop approach");
        }
        const double leg1[3] = {pts[1].x, pts[1].y, pts[1].z};
        axis::GroupCommand seg = command_for(3, leg1);
        seg.coord_system = axis::CoordSystem::mcs;
        seg.interpolation_space = axis::InterpolationSpace::cartesian;
        if(!rig.group.submit_linear(seg)) {
            return fail("stop leg");
        }
        for(int tick = 0; tick < 5; ++tick) {
            rig.group.cycle();
        }
        for(int k = 2; k < 5; ++k) {
            const double target[3] = {pts[k].x, pts[k].y, pts[k].z};
            axis::GroupCommand blend = command_for(3, target);
            blend.coord_system = axis::CoordSystem::mcs;
            blend.interpolation_space = axis::InterpolationSpace::cartesian;
            blend.buffer_mode = axis::BufferMode::blending_low;
            blend.transition_mode = axis::TransitionMode::max_corner_deviation;
            blend.transition_parameter = tolerance;
            if(!rig.group.submit_linear(blend)) {
                return fail("stop extension");
            }
        }
        for(int tick = 0; tick < 40; ++tick) {
            rig.group.cycle();
        }
        if(rig.group.interrupt(0.002, 0.002) != rt::ErrorCode::unsupported ||
           rig.group.status() != axis::GroupStatus::moving) {
            return fail("cartesian window rejects interrupt");
        }
        if(rig.group.stop(std::nan(""), 0.002) != rt::ErrorCode::invalid_argument ||
           rig.group.stop(0.0, 0.002) != rt::ErrorCode::invalid_argument ||
           rig.group.stop(0.002, std::nan("")) != rt::ErrorCode::invalid_argument ||
           rig.group.stop(0.002, 0.0) != rt::ErrorCode::invalid_argument ||
           rig.group.status() != axis::GroupStatus::moving) {
            return fail("cartesian window rejects invalid stop dynamics");
        }
        if(rig.group.stop(0.002, 0.002) != rt::ErrorCode::ok ||
           rig.group.status() != axis::GroupStatus::stopping) {
            return fail("stop request");
        }
        if(rig.group.stop(0.002, 0.002) != rt::ErrorCode::ok ||
           rig.group.status() != axis::GroupStatus::stopping) {
            return fail("cartesian window stop is idempotent");
        }
        for(long tick = 0; tick < 200000; ++tick) {
            rig.group.cycle();
            if(rig.group.status() == axis::GroupStatus::errorstop) {
                return fail("stop errorstop");
            }
            double joints[3] = {rig.position(0), rig.position(1), rig.position(2)};
            geom::Vec3 point{};
            if(scara.forward(joints, 3, point) != rt::ErrorCode::ok) {
                return fail("stop forward");
            }
            double off = 1e9;
            for(int k = 0; k + 1 < Points; ++k) {
                const double d = point_to_segment(point, pts[k], pts[k + 1]);
                off = d < off ? d : off;
            }
            if(off > tolerance + 1e-9) {
                return fail("stop off geometry");
            }
            if(rig.group.status() == axis::GroupStatus::standby) {
                return 0;
            }
        }
        return fail("stop never settled");
    }
}

int check_cartesian_window_boundaries()
{
    static const kin::Scara scara(0.4, 0.3, true);
    const geom::Vec3 a{0.45, 0.15, 0.10};
    const geom::Vec3 b{0.42, 0.22, 0.12};
    for(int scenario = 0; scenario < 15; ++scenario) {
        TriRig rig;
        axis::ToolData tool{};
        axis::PayloadData payload{};
        if(rig.group.set_kinematics(&scara) != rt::ErrorCode::ok ||
           ((scenario == 12 || scenario == 14) &&
            rig.group.write_tool_data(1, tool) != rt::ErrorCode::ok) ||
           (scenario == 13 &&
            rig.group.write_payload_data(1, payload) != rt::ErrorCode::ok)) {
            return fail("window boundary setup");
        }
        const double approach_values[3] = {a.x, a.y, a.z};
        axis::GroupCommand approach = command_for(3, approach_values);
        approach.coord_system = axis::CoordSystem::mcs;
        if(!rig.group.submit_linear(approach) || settle(rig.group) != 0) {
            return fail("window boundary approach");
        }
        const double leg_values[3] = {b.x, b.y, b.z};
        axis::GroupCommand leg = command_for(3, leg_values);
        leg.coord_system = axis::CoordSystem::mcs;
        leg.interpolation_space = axis::InterpolationSpace::cartesian;
        if(!rig.group.submit_linear(leg)) {
            return fail("window boundary active leg");
        }
        for(int tick = 0; tick < 5; ++tick) rig.group.cycle();
        if(((scenario == 12 || scenario == 14) &&
            rig.group.select_tool(1) != rt::ErrorCode::ok) ||
           (scenario == 13 &&
            rig.group.select_payload(1) != rt::ErrorCode::ok)) {
            return fail("window boundary active selection");
        }

        geom::Vec3 target{0.34, 0.28, 0.14};
        if(scenario == 2) target = b;
        if(scenario == 3) target = a;
        if(scenario == 4 || scenario == 7) target = b + (b - a);
        if(scenario == 14) target = geom::Vec3{5.0, 5.0, 5.0};
        const double target_values[3] = {target.x, target.y, target.z};
        axis::GroupCommand successor = command_for(3, target_values);
        successor.coord_system = scenario == 0 ? axis::CoordSystem::acs
                                                : axis::CoordSystem::mcs;
        successor.interpolation_space = axis::InterpolationSpace::cartesian;
        successor.buffer_mode = axis::BufferMode::blending_low;
        successor.transition_mode = axis::TransitionMode::max_corner_deviation;
        successor.transition_parameter = 0.015;
        successor.relative = scenario == 1;
        if(scenario == 5) successor.command_id = 900;
        if(scenario == 6) successor.transition_velocity = 0.005;
        if(scenario == 7) successor.transition_velocity = 1e-6;
        if(scenario == 8) {
            successor.velocity = 0.02;
            successor.acceleration = 0.004;
            successor.deceleration = 0.004;
            successor.jerk = 0.004;
        }
        if(scenario == 9) successor.transition_parameter = 1e-14;
        if(scenario == 10) successor.coord_system = axis::CoordSystem::pcs;
        if(scenario == 11) {
            successor.acceleration = 0.003;
            successor.deceleration = 0.004;
        }
        const rt::Result<std::uint32_t> result =
            rig.group.submit_linear(successor);
        if((scenario == 0 || scenario == 1) &&
           result.error() != rt::ErrorCode::unsupported) {
            return fail("window boundary rejects unsupported shape");
        }
        if((scenario == 2 || scenario == 3) &&
           (!result || rig.group.last_blend_degraded_command() != result.value())) {
            return fail("window boundary reports degradation");
        }
        if(scenario == 9 &&
           (!result || rig.group.last_blend_degraded_command() != result.value())) {
            return fail("window boundary reports tiny-corner degradation");
        }
        if(scenario >= 4 && scenario != 14 && !result) {
            return fail("window boundary accepts successor");
        }
        if(scenario == 5 && result.value() != 900) {
            return fail("window boundary preserves command id");
        }
        if((scenario == 12 || scenario == 13) &&
           rig.group.last_blend_degraded_command() != result.value()) {
            return fail("window boundary reports selection degradation");
        }
        if(scenario == 14 && result.error() != rt::ErrorCode::infeasible) {
            return fail("window boundary rejects unreachable selected tool target");
        }
    }
    return 0;
}

// Cartesian v2-C on the pose pipeline: the whole chain rides one geodesic —
// every mid-chain orientation shares the fixed relative rotation axis.
int check_pose_cartesian_blend()
{
    static const kin::SphericalWrist6R arm(0.3, 0.4, 0.35, 0.08);
    static PoseRig rig;
    if(rig.group.set_pose_kinematics(&arm, 0.0, 3.0) != rt::ErrorCode::ok) {
        return fail("pose blend setup");
    }
    const double q0[6] = {0.3, 0.6, 1.0, -0.4, 0.9, 0.2};
    if(!rig.group.submit_linear(command_for(6, q0)) || settle(rig.group) != 0) {
        return fail("pose blend approach");
    }
    kin::Pose6 start_pose{};
    {
        double joints[6];
        for(std::size_t i = 0; i < 6; ++i) {
            joints[i] = rig.position(i);
        }
        arm.forward(joints, start_pose);
    }
    const geom::Vec3 p0{start_pose.position[0], start_pose.position[1],
                        start_pose.position[2]};
    const geom::Vec3 corner{p0.x - 0.1, p0.y + 0.06, p0.z + 0.04};
    const geom::Vec3 p2{p0.x - 0.05, p0.y + 0.16, p0.z + 0.02};

    double c_roll = 0.0;
    double c_pitch = 0.0;
    double c_yaw = 0.0;
    geom::extract_rpy(start_pose.rotation, c_roll, c_pitch, c_yaw);
    const double leg_target[6] = {corner.x, corner.y, corner.z,
                                  c_roll, c_pitch, c_yaw};
    axis::GroupCommand a = command_for(6, leg_target);
    a.coord_system = axis::CoordSystem::mcs;
    a.interpolation_space = axis::InterpolationSpace::cartesian;
    if(!rig.group.submit_linear(a)) {
        return fail("pose blend leg");
    }
    for(int tick = 0; tick < 10; ++tick) {
        rig.group.cycle();
    }
    const double succ_target[6] = {p2.x, p2.y, p2.z, 0.5, -0.3, 0.9};
    const geom::RigidTransform final_tcp =
        geom::make_rpy_transform(p2.x, p2.y, p2.z, 0.5, -0.3, 0.9);
    axis::GroupCommand b = command_for(6, succ_target);
    b.coord_system = axis::CoordSystem::mcs;
    b.interpolation_space = axis::InterpolationSpace::cartesian;
    b.buffer_mode = axis::BufferMode::blending_high;
    b.transition_mode = axis::TransitionMode::max_corner_deviation;
    b.transition_parameter = 0.015;
    const rt::Result<std::uint32_t> fused = rig.group.submit_linear(b);
    if(!fused || rig.group.last_blend_degraded_command() == fused.value()) {
        return fail("pose blend submit");
    }

    // The chain geodesic axis: relative rotation from the live start.
    kin::Pose6 live_pose{};
    {
        double joints[6];
        for(std::size_t i = 0; i < 6; ++i) {
            joints[i] = rig.position(i);
        }
        arm.forward(joints, live_pose);
    }
    double chain_axis[3];
    double chain_angle = 0.0;
    geom::relative_axis_angle(live_pose.rotation, final_tcp.rotation, chain_axis,
                              chain_angle);

    for(int tick = 0; tick < 120000; ++tick) {
        rig.group.cycle();
        if(rig.group.status() == axis::GroupStatus::errorstop) {
            return fail("pose blend errorstop");
        }
        double joints[6];
        for(std::size_t i = 0; i < 6; ++i) {
            joints[i] = rig.position(i);
        }
        kin::Pose6 reached{};
        arm.forward(joints, reached);
        double axis_now[3];
        double angle_now = 0.0;
        geom::relative_axis_angle(live_pose.rotation, reached.rotation, axis_now,
                                  angle_now);
        if(angle_now > 1e-4) {
            const double align = axis_now[0] * chain_axis[0] +
                                 axis_now[1] * chain_axis[1] +
                                 axis_now[2] * chain_axis[2];
            if(align < 1.0 - 1e-6) {
                return fail("pose blend geodesic axis");
            }
        }
        if(rig.group.status() == axis::GroupStatus::standby) {
            for(int i = 0; i < 3; ++i) {
                for(int j = 0; j < 3; ++j) {
                    if(!near(reached.rotation[i][j], final_tcp.rotation[i][j],
                             1e-8)) {
                        return fail("pose blend final orientation");
                    }
                }
            }
            return 0;
        }
    }
    return fail("pose blend settle");
}

int check_pose_cartesian_blend_boundaries()
{
    static const kin::SphericalWrist6R arm(0.3, 0.4, 0.35, 0.08);
    for(int scenario = 0; scenario < 13; ++scenario) {
        PoseRig rig;
        if(rig.group.set_pose_kinematics(&arm, 0.0, 3.0) != rt::ErrorCode::ok) {
            return fail("pose blend boundary setup");
        }
        const double q0[6] = {0.3, 0.6, 1.0, -0.4, 0.9, 0.2};
        if(!rig.group.submit_linear(command_for(6, q0)) || settle(rig.group) != 0) {
            return fail("pose blend boundary approach");
        }
        double joints[6]{};
        for(std::size_t i = 0; i < 6; ++i) joints[i] = rig.position(i);
        kin::Pose6 start_pose{};
        arm.forward(joints, start_pose);
        double roll = 0.0;
        double pitch = 0.0;
        double yaw = 0.0;
        geom::extract_rpy(start_pose.rotation, roll, pitch, yaw);
        const geom::Vec3 p0{start_pose.position[0], start_pose.position[1],
                            start_pose.position[2]};
        const geom::Vec3 corner{p0.x - 0.1, p0.y + 0.06, p0.z + 0.04};
        const double leg_target[6] = {corner.x, corner.y, corner.z,
                                      roll, pitch, yaw};
        axis::GroupCommand leg = command_for(6, leg_target);
        leg.coord_system = axis::CoordSystem::mcs;
        leg.interpolation_space = axis::InterpolationSpace::cartesian;
        if(!rig.group.submit_linear(leg)) {
            return fail("pose blend boundary active leg");
        }
        for(int tick = 0; tick < 10; ++tick) rig.group.cycle();

        geom::Vec3 target{p0.x - 0.05, p0.y + 0.16, p0.z + 0.02};
        if(scenario == 2) target = corner;
        if(scenario == 3) target = p0;
        if(scenario == 4) target = corner + (corner - p0);
        const double target_values[6] = {target.x, target.y, target.z,
                                         roll, pitch,
                                         scenario == 7 ? yaw + 3.14159265358979323846
                                                       : yaw + 0.2};
        axis::GroupCommand successor = command_for(6, target_values);
        successor.coord_system = scenario == 0 ? axis::CoordSystem::acs
                                                : axis::CoordSystem::mcs;
        successor.interpolation_space = axis::InterpolationSpace::cartesian;
        successor.buffer_mode = axis::BufferMode::blending_high;
        successor.transition_mode = axis::TransitionMode::max_corner_deviation;
        successor.transition_parameter = scenario == 5 ? 10.0 : 0.015;
        successor.relative = scenario == 1;
        if(scenario == 6) {
            successor.orientation_mode = axis::OrientationMode::constant;
        }
        if(scenario == 8) successor.command_id = 901;
        if(scenario == 9) successor.coord_system = axis::CoordSystem::pcs;
        if(scenario == 10) successor.transition_velocity = 1e-6;
        if(scenario == 11) {
            successor.velocity = 0.005;
            successor.acceleration = 0.001;
            successor.deceleration = 0.003;
            successor.jerk = 0.001;
        }
        if(scenario == 12) {
            successor.velocity = 0.02;
            successor.acceleration = 0.004;
            successor.deceleration = 0.004;
            successor.jerk = 0.004;
        }
        const rt::Result<std::uint32_t> result =
            rig.group.submit_linear(successor);
        if((scenario == 0 || scenario == 1) &&
           result.error() != rt::ErrorCode::unsupported) {
            return fail("pose blend boundary rejects unsupported shape");
        }
        if((scenario == 2 || scenario == 3) &&
           (!result || rig.group.last_blend_degraded_command() != result.value())) {
            return fail("pose blend boundary reports degradation");
        }
        if(((scenario >= 4 && scenario <= 6) || scenario >= 8) && !result) {
            return fail("pose blend boundary accepts finite successor");
        }
        if(scenario == 8 && result.value() != 901) {
            return fail("pose blend boundary preserves command id");
        }
        if(scenario == 7 && result.error() != rt::ErrorCode::invalid_argument) {
            return fail("pose blend boundary rejects half turn");
        }
    }
    return 0;
}

// Circumcenter of three XY points (test-side oracle).
bool circumcenter_xy(geom::Vec3 a, geom::Vec3 b, geom::Vec3 c, double &cx,
                     double &cy, double &radius)
{
    const double d = 2.0 * (a.x * (b.y - c.y) + b.x * (c.y - a.y) +
                            c.x * (a.y - b.y));
    if(std::fabs(d) < 1e-12) {
        return false;
    }
    const double a2 = a.x * a.x + a.y * a.y;
    const double b2 = b.x * b.x + b.y * b.y;
    const double c2 = c.x * c.x + c.y * c.y;
    cx = (a2 * (b.y - c.y) + b2 * (c.y - a.y) + c2 * (a.y - b.y)) / d;
    cy = (a2 * (c.x - b.x) + b2 * (a.x - c.x) + c2 * (b.x - a.x)) / d;
    radius = std::sqrt((a.x - cx) * (a.x - cx) + (a.y - cy) * (a.y - cy));
    return true;
}

axis::CircPathChoice derived_choice(geom::Vec3 a, geom::Vec3 b, geom::Vec3 c)
{
    const double orientation =
        (b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x);
    return orientation >= 0.0 ? axis::CircPathChoice::counter_clockwise
                              : axis::CircPathChoice::clockwise;
}

// Cartesian v2-B: a SCARA arc rides the Cartesian circle through the
// per-cycle inverse — per-cycle radius error <= 1e-8, endpoint exact.
int check_scara_cartesian_arc()
{
    static const kin::Scara scara(0.4, 0.3, true);
    static TriRig rig;
    if(rig.group.set_kinematics(&scara) != rt::ErrorCode::ok) {
        return fail("cart arc setup");
    }
    const geom::Vec3 p0{0.35, 0.25, 0.1};
    const geom::Vec3 aux{0.28, 0.36, 0.2};
    const geom::Vec3 p1{0.15, 0.45, 0.3};
    const double approach[3] = {p0.x, p0.y, p0.z};
    axis::GroupCommand first = command_for(3, approach);
    first.coord_system = axis::CoordSystem::mcs;
    if(!rig.group.submit_linear(first) || settle(rig.group) != 0) {
        return fail("cart arc approach");
    }
    double cx = 0.0;
    double cy = 0.0;
    double radius = 0.0;
    if(!circumcenter_xy(p0, aux, p1, cx, cy, radius)) {
        return fail("cart arc oracle degenerate");
    }

    axis::GroupCommand arc{};
    arc.target.size = 3;
    arc.aux.size = 3;
    arc.target.value[0] = p1.x;
    arc.target.value[1] = p1.y;
    arc.target.value[2] = p1.z;
    arc.aux.value[0] = aux.x;
    arc.aux.value[1] = aux.y;
    arc.aux.value[2] = aux.z;
    arc.velocity = 0.01;
    arc.acceleration = 0.002;
    arc.deceleration = 0.002;
    arc.jerk = 0.002;
    arc.coord_system = axis::CoordSystem::mcs;
    arc.interpolation_space = axis::InterpolationSpace::cartesian;
    arc.path_choice = derived_choice(p0, aux, p1);
    if(!rig.group.submit_circular(arc)) {
        return fail("cart arc submit");
    }
    for(int tick = 0; tick < 60000; ++tick) {
        rig.group.cycle();
        if(rig.group.status() == axis::GroupStatus::errorstop) {
            return fail("cart arc errorstop");
        }
        double joints[3] = {rig.position(0), rig.position(1), rig.position(2)};
        geom::Vec3 point{};
        if(scara.forward(joints, 3, point) != rt::ErrorCode::ok) {
            return fail("cart arc forward");
        }
        const double r = std::sqrt((point.x - cx) * (point.x - cx) +
                                   (point.y - cy) * (point.y - cy));
        if(std::fabs(r - radius) > 1e-8) {
            std::printf("radius error %.3e at tick %d\n", r - radius, tick);
            return fail("cart arc radius");
        }
        if(rig.group.status() == axis::GroupStatus::standby) {
            if(!near(point.x, p1.x, 1e-8) || !near(point.y, p1.y, 1e-8) ||
               !near(point.z, p1.z, 1e-8)) {
                return fail("cart arc endpoint");
            }
            return 0;
        }
    }
    return fail("cart arc settle");
}

int check_buffered_scara_cartesian_arc()
{
    static const kin::Scara scara(0.4, 0.3, true);
    static TriRig rig;
    if(rig.group.set_kinematics(&scara) != rt::ErrorCode::ok) {
        return fail("buffered cart arc setup");
    }
    const geom::Vec3 p0{0.42, 0.12, 0.10};
    const geom::Vec3 start{0.36, 0.22, 0.14};
    const geom::Vec3 via{0.29, 0.31, 0.18};
    const geom::Vec3 finish{0.20, 0.36, 0.22};
    const double approach[3] = {p0.x, p0.y, p0.z};
    axis::GroupCommand initial = command_for(3, approach);
    initial.coord_system = axis::CoordSystem::mcs;
    if(!rig.group.submit_linear(initial) || settle(rig.group) != 0) {
        return fail("buffered cart arc approach");
    }
    const double line_target[3] = {start.x, start.y, start.z};
    axis::GroupCommand line = command_for(3, line_target);
    line.coord_system = axis::CoordSystem::mcs;
    line.interpolation_space = axis::InterpolationSpace::cartesian;
    if(!rig.group.submit_linear(line)) return fail("buffered cart arc active line");

    axis::GroupCommand arc{};
    arc.target.size = 3;
    arc.aux.size = 3;
    arc.target.value[0] = finish.x;
    arc.target.value[1] = finish.y;
    arc.target.value[2] = finish.z;
    arc.aux.value[0] = via.x;
    arc.aux.value[1] = via.y;
    arc.aux.value[2] = via.z;
    arc.velocity = 0.01;
    arc.acceleration = 0.002;
    arc.deceleration = 0.002;
    arc.jerk = 0.002;
    arc.buffer_mode = axis::BufferMode::buffered;
    arc.coord_system = axis::CoordSystem::mcs;
    arc.interpolation_space = axis::InterpolationSpace::cartesian;
    arc.path_choice = derived_choice(start, via, finish);
    if(!rig.group.submit_circular(arc) || settle(rig.group) != 0) {
        return fail("buffered cart arc queued execution");
    }
    const double joints[3] = {rig.position(0), rig.position(1), rig.position(2)};
    geom::Vec3 reached{};
    if(scara.forward(joints, 3, reached) != rt::ErrorCode::ok ||
       geom::norm(reached - finish) > 1e-8) {
        return fail("buffered cart arc endpoint");
    }
    return 0;
}

// Cartesian v2-B on the pose pipeline: position rides the circle, the
// orientation rides the start-to-target geodesic in the sweep fraction
// (independent quaternion slerp oracle).
int check_pose_cartesian_arc()
{
    static const kin::SphericalWrist6R arm(0.3, 0.4, 0.35, 0.08);
    static PoseRig rig;
    if(rig.group.set_pose_kinematics(&arm, 0.0, 3.0) != rt::ErrorCode::ok) {
        return fail("pose arc setup");
    }
    const double q0[6] = {0.3, 0.6, 1.0, -0.4, 0.9, 0.2};
    if(!rig.group.submit_linear(command_for(6, q0)) || settle(rig.group) != 0) {
        return fail("pose arc approach");
    }
    kin::Pose6 start_pose{};
    {
        double joints[6];
        for(std::size_t i = 0; i < 6; ++i) {
            joints[i] = rig.position(i);
        }
        arm.forward(joints, start_pose);
    }
    const geom::Vec3 p0{start_pose.position[0], start_pose.position[1],
                        start_pose.position[2]};
    const geom::Vec3 aux{p0.x - 0.05, p0.y + 0.06, p0.z + 0.02};
    const geom::Vec3 p1{p0.x - 0.11, p0.y + 0.08, p0.z + 0.05};
    const geom::RigidTransform target_tcp =
        geom::make_rpy_transform(p1.x, p1.y, p1.z, 0.5, -0.3, 0.9);

    axis::GroupCommand arc{};
    arc.target.size = 6;
    arc.aux.size = 6;
    arc.target.value[0] = p1.x;
    arc.target.value[1] = p1.y;
    arc.target.value[2] = p1.z;
    arc.target.value[3] = 0.5;
    arc.target.value[4] = -0.3;
    arc.target.value[5] = 0.9;
    arc.aux.value[0] = aux.x;
    arc.aux.value[1] = aux.y;
    arc.aux.value[2] = aux.z;
    arc.velocity = 0.005;
    arc.acceleration = 0.001;
    arc.deceleration = 0.001;
    arc.jerk = 0.001;
    arc.coord_system = axis::CoordSystem::mcs;
    arc.interpolation_space = axis::InterpolationSpace::cartesian;
    arc.path_choice = derived_choice(p0, aux, p1);
    if(!rig.group.submit_circular(arc)) {
        return fail("pose arc submit");
    }

    double cx = 0.0;
    double cy = 0.0;
    double radius = 0.0;
    if(!circumcenter_xy(p0, aux, p1, cx, cy, radius)) {
        return fail("pose arc oracle degenerate");
    }
    const Quat qa = quat_from(start_pose.rotation);
    const Quat qb = quat_from(target_tcp.rotation);
    const double sweep_start = std::atan2(p0.y - cy, p0.x - cx);
    double sweep_total = std::atan2(p1.y - cy, p1.x - cx) - sweep_start;
    const double sign = derived_choice(p0, aux, p1) ==
                                axis::CircPathChoice::counter_clockwise
                            ? 1.0
                            : -1.0;
    const double two_pi = 2.0 * 3.14159265358979323846;
    while(sweep_total * sign < 0.0) {
        sweep_total += sign * two_pi;
    }

    for(int tick = 0; tick < 120000; ++tick) {
        rig.group.cycle();
        if(rig.group.status() == axis::GroupStatus::errorstop) {
            return fail("pose arc errorstop");
        }
        double joints[6];
        for(std::size_t i = 0; i < 6; ++i) {
            joints[i] = rig.position(i);
        }
        kin::Pose6 reached{};
        arm.forward(joints, reached);
        const double r = std::sqrt((reached.position[0] - cx) *
                                       (reached.position[0] - cx) +
                                   (reached.position[1] - cy) *
                                       (reached.position[1] - cy));
        if(std::fabs(r - radius) > 1e-8) {
            return fail("pose arc radius");
        }
        double swept = std::atan2(reached.position[1] - cy,
                                  reached.position[0] - cx) -
                       sweep_start;
        while(swept * sign < -1e-9) {
            swept += sign * two_pi;
        }
        double t = sweep_total != 0.0 ? swept / sweep_total : 1.0;
        t = t < 0.0 ? 0.0 : (t > 1.0 ? 1.0 : t);
        double oracle[3][3];
        slerp(qa, qb, t, oracle);
        for(int i = 0; i < 3; ++i) {
            for(int j = 0; j < 3; ++j) {
                if(!near(reached.rotation[i][j], oracle[i][j], 1e-8)) {
                    return fail("pose arc geodesic");
                }
            }
        }
        if(rig.group.status() == axis::GroupStatus::standby) {
            return 0;
        }
    }
    return fail("pose arc settle");
}

// Cartesian arc rejection rows.
int check_cartesian_arc_rejections()
{
    static const kin::Scara scara(0.4, 0.3, true);
    static TriRig rig;
    if(rig.group.set_kinematics(&scara) != rt::ErrorCode::ok) {
        return fail("arc reject setup");
    }
    axis::GroupCommand arc{};
    arc.target.size = 3;
    arc.aux.size = 3;
    arc.target.value[0] = 0.15;
    arc.target.value[1] = 0.45;
    arc.aux.value[0] = 0.28;
    arc.aux.value[1] = 0.36;
    arc.velocity = 0.01;
    arc.acceleration = 0.002;
    arc.deceleration = 0.002;
    arc.jerk = 0.002;
    arc.coord_system = axis::CoordSystem::mcs;
    arc.interpolation_space = axis::InterpolationSpace::cartesian;

    axis::GroupCommand relative = arc;
    relative.relative = true;
    rt::Result<std::uint32_t> rejected = rig.group.submit_circular(relative);
    if(rejected || rejected.error() != rt::ErrorCode::unsupported) {
        return fail("arc reject relative");
    }
    axis::GroupCommand blending = arc;
    blending.buffer_mode = axis::BufferMode::blending_low;
    rejected = rig.group.submit_circular(blending);
    if(rejected || rejected.error() != rt::ErrorCode::unsupported) {
        return fail("arc reject blending");
    }
    static TriRig identity;
    rejected = identity.group.submit_circular(arc);
    if(rejected || rejected.error() != rt::ErrorCode::unsupported) {
        return fail("arc reject identity");
    }
    axis::GroupCommand wrong = arc;
    wrong.path_choice = axis::CircPathChoice::clockwise;
    axis::GroupCommand right = arc;
    right.path_choice = axis::CircPathChoice::counter_clockwise;
    const rt::Result<std::uint32_t> wrong_result = rig.group.submit_circular(wrong);
    const rt::Result<std::uint32_t> right_result = rig.group.submit_circular(right);
    if(bool(wrong_result) == bool(right_result)) {
        return fail("arc reject path choice");
    }
    if(settle(rig.group) != 0) {
        return fail("arc reject settle");
    }
    return 0;
}

// Wrist-singularity pass-through (approved cartesian v2-A): a Cartesian
// segment whose geodesic sweeps q5 through zero completes without
// errorstop, stays on the line, and keeps joint steps inside the gate.
int check_wrist_singularity_pass()
{
    static const kin::SphericalWrist6R arm(0.3, 0.4, 0.35, 0.08);
    static PoseRig rig;
    const double gate = 1.0;
    if(rig.group.set_pose_kinematics(&arm, 0.0, gate) != rt::ErrorCode::ok) {
        return fail("wrist pass setup");
    }
    const double q0[6] = {0.3, 0.6, 1.0, -0.4, 0.4, 0.2};
    if(!rig.group.submit_linear(command_for(6, q0)) || settle(rig.group) != 0) {
        return fail("wrist pass approach");
    }
    // Target = same arm, wrist pitch mirrored: the geodesic crosses q5 = 0.
    double qt[6] = {0.3, 0.6, 1.0, -0.4, -0.4, 0.2};
    kin::Pose6 target_pose{};
    arm.forward(qt, target_pose);
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    geom::extract_rpy(target_pose.rotation, roll, pitch, yaw);
    const double target[6] = {target_pose.position[0], target_pose.position[1],
                              target_pose.position[2], roll, pitch, yaw};
    axis::GroupCommand segment = command_for(6, target);
    segment.coord_system = axis::CoordSystem::mcs;
    segment.interpolation_space = axis::InterpolationSpace::cartesian;
    if(!rig.group.submit_linear(segment)) {
        return fail("wrist pass submit");
    }
    kin::Pose6 start_pose{};
    arm.forward(q0, start_pose);
    const geom::Vec3 a{start_pose.position[0], start_pose.position[1],
                       start_pose.position[2]};
    const geom::Vec3 b{target_pose.position[0], target_pose.position[1],
                       target_pose.position[2]};
    double previous[6];
    for(std::size_t i = 0; i < 6; ++i) {
        previous[i] = rig.position(i);
    }
    bool crossed = false;
    for(int tick = 0; tick < 120000; ++tick) {
        rig.group.cycle();
        if(rig.group.status() == axis::GroupStatus::errorstop) {
            return fail("wrist pass errorstop");
        }
        double joints[6];
        for(std::size_t i = 0; i < 6; ++i) {
            joints[i] = rig.position(i);
            // The singular reorientation concentrates in a measure-zero
            // parameter interval, so the 0.5 budget cannot cover it; the
            // step gate itself is the declared bound there (v2-A record).
            if(std::fabs(joints[i] - previous[i]) > gate) {
                std::printf("step joint %zu tick %d: %.6f -> %.6f (q5=%.6f)\n", i,
                            tick, previous[i], joints[i], rig.position(4));
                return fail("wrist pass joint step");
            }
            previous[i] = joints[i];
        }
        if(joints[4] < 0.0) {
            crossed = true;
        }
        kin::Pose6 reached{};
        arm.forward(joints, reached);
        const geom::Vec3 point{reached.position[0], reached.position[1],
                               reached.position[2]};
        if(cross_track(point, a, b) > 1e-8) {
            return fail("wrist pass linearity");
        }
        if(rig.group.status() == axis::GroupStatus::standby) {
            if(!crossed) {
                return fail("wrist pass never crossed");
            }
            return 0;
        }
    }
    return fail("wrist pass settle");
}

// Mock pose plugin whose inverse fails in a band strictly between the 33
// pre-validation samples: submit passes, the cycle path hits the band and
// the group reports the declared errorstop semantics.
class BandFailPlugin final : public kin::PoseKinematics
{
public:
    double band_low = 0.0;
    double band_high = 0.0;

    std::size_t joint_count() const override
    {
        return 6;
    }

    void forward(const double *joints, kin::Pose6 &pose) const override
    {
        pose = kin::Pose6{};
        pose.position[0] = joints[0];
        pose.position[1] = joints[1];
        pose.position[2] = joints[2];
    }

    rt::ErrorCode inverse(const kin::Pose6 &pose,
                          const double *seed,
                          double max_joint_step,
                          double *joints_out) const override
    {
        (void)seed;
        (void)max_joint_step;
        if(pose.position[0] > band_low && pose.position[0] < band_high) {
            return rt::ErrorCode::infeasible;
        }
        joints_out[0] = pose.position[0];
        joints_out[1] = pose.position[1];
        joints_out[2] = pose.position[2];
        joints_out[3] = 0.0;
        joints_out[4] = 0.0;
        joints_out[5] = 0.0;
        return rt::ErrorCode::ok;
    }

    double singularity_margin(const double *) const override
    {
        return 1.0;
    }
};

int check_mid_segment_fault()
{
    static BandFailPlugin plugin;
    // Segment from x=0 to x=1: samples sit at k/32; the band hides strictly
    // between 10/32 and 11/32 and is wider than the 0.01 cruise step so the
    // cycle path cannot step over it.
    plugin.band_low = 10.0 / 32.0 + 0.002;
    plugin.band_high = 10.75 / 32.0 - 0.002;

    static PoseRig rig;
    if(rig.group.set_pose_kinematics(&plugin, 0.0, 3.0) != rt::ErrorCode::ok) {
        return fail("fault setup");
    }
    const double target[6] = {1.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    axis::GroupCommand segment = command_for(6, target);
    segment.coord_system = axis::CoordSystem::mcs;
    segment.interpolation_space = axis::InterpolationSpace::cartesian;
    if(!rig.group.submit_linear(segment)) {
        return fail("fault submit (pre-validation should pass)");
    }
    double last_x = 0.0;
    for(int tick = 0; tick < 120000; ++tick) {
        rig.group.cycle();
        if(rig.group.status() == axis::GroupStatus::errorstop) {
            // Members hold the last good setpoint, strictly before the band.
            if(rig.position(0) >= plugin.band_low || rig.position(0) < 0.2) {
                return fail("fault hold position");
            }
            if(rig.group.last_cartesian_error() != rt::ErrorCode::infeasible) {
                return fail("fault error code");
            }
            if(rig.position(0) != last_x) {
                return fail("fault setpoint frozen");
            }
            // Recoverable through the normal reset path.
            if(rig.group.reset() != rt::ErrorCode::ok) {
                return fail("fault reset");
            }
            return 0;
        }
        last_x = rig.position(0);
    }
    return fail("fault never tripped");
}

// Takeover continuity: aborting a joint-mode motion with a cartesian
// segment (and vice versa) keeps member positions continuous — the fresh
// profile starts from rest, so per-cycle steps stay tiny across the switch.
int check_takeover_continuity()
{
    static const kin::Scara scara(0.4, 0.3, true);
    static TriRig rig;
    if(rig.group.set_kinematics(&scara) != rt::ErrorCode::ok) {
        return fail("takeover setup");
    }
    const double approach[3] = {0.35, 0.25, 0.1};
    axis::GroupCommand first = command_for(3, approach);
    first.coord_system = axis::CoordSystem::mcs;
    if(!rig.group.submit_linear(first) || settle(rig.group) != 0) {
        return fail("takeover approach");
    }

    // Joint-mode motion, aborted mid-flight by a cartesian segment.
    const double away[3] = {0.15, 0.45, 0.3};
    axis::GroupCommand joint_move = command_for(3, away);
    joint_move.coord_system = axis::CoordSystem::mcs;
    if(!rig.group.submit_linear(joint_move)) {
        return fail("takeover joint move");
    }
    for(int tick = 0; tick < 30; ++tick) {
        rig.group.cycle();
    }
    if(rig.group.status() != axis::GroupStatus::moving) {
        return fail("takeover still moving");
    }
    double before[3] = {rig.position(0), rig.position(1), rig.position(2)};
    const double back[3] = {0.35, 0.25, 0.1};
    axis::GroupCommand takeover = command_for(3, back);
    takeover.coord_system = axis::CoordSystem::mcs;
    takeover.interpolation_space = axis::InterpolationSpace::cartesian;
    takeover.buffer_mode = axis::BufferMode::aborting;
    if(!rig.group.submit_linear(takeover)) {
        return fail("takeover cart submit");
    }
    rig.group.cycle();
    for(std::size_t i = 0; i < 3; ++i) {
        if(std::fabs(rig.position(i) - before[i]) > 1e-3) {
            return fail("takeover continuity");
        }
    }
    if(settle(rig.group) != 0) {
        return fail("takeover settle");
    }
    return 0;
}

// The rejection table: precise codes, zero silent downgrades.
int check_rejections()
{
    static const kin::SphericalWrist6R arm(0.3, 0.4, 0.35, 0.08);
    static const kin::Scara scara(0.4, 0.3, true);

    // No plugin (identity group): unsupported.
    {
        static TriRig identity;
        const double target[3] = {0.1, 0.1, 0.1};
        axis::GroupCommand command = command_for(3, target);
        command.coord_system = axis::CoordSystem::mcs;
        command.interpolation_space = axis::InterpolationSpace::cartesian;
        const rt::Result<std::uint32_t> rejected = identity.group.submit_linear(command);
        if(rejected || rejected.error() != rt::ErrorCode::unsupported) {
            return fail("reject identity group");
        }
    }

    static PoseRig rig;
    if(rig.group.set_pose_kinematics(&arm, 0.0, 3.0) != rt::ErrorCode::ok) {
        return fail("reject rig setup");
    }
    const double good[6] = {0.35, 0.15, 0.55, 0.3, -0.5, 1.2};

    // ACS + cartesian: unsupported.
    {
        axis::GroupCommand command = command_for(6, good);
        command.interpolation_space = axis::InterpolationSpace::cartesian;
        const rt::Result<std::uint32_t> rejected = rig.group.submit_linear(command);
        if(rejected || rejected.error() != rt::ErrorCode::unsupported) {
            return fail("reject acs");
        }
    }
    // Relative: unsupported.
    {
        axis::GroupCommand command = command_for(6, good);
        command.coord_system = axis::CoordSystem::mcs;
        command.relative = true;
        command.interpolation_space = axis::InterpolationSpace::cartesian;
        const rt::Result<std::uint32_t> rejected = rig.group.submit_linear(command);
        if(rejected || rejected.error() != rt::ErrorCode::unsupported) {
            return fail("reject relative");
        }
    }
    // Blending transition: unsupported.
    {
        axis::GroupCommand command = command_for(6, good);
        command.coord_system = axis::CoordSystem::mcs;
        command.interpolation_space = axis::InterpolationSpace::cartesian;
        command.buffer_mode = axis::BufferMode::blending_low;
        command.transition_mode = axis::TransitionMode::max_corner_deviation;
        command.transition_parameter = 0.005;
        const rt::Result<std::uint32_t> rejected = rig.group.submit_linear(command);
        if(rejected || rejected.error() != rt::ErrorCode::unsupported) {
            return fail("reject blending");
        }
    }
    // Circular + cartesian: unsupported.
    {
        axis::GroupCommand arc{};
        arc.target.size = 6;
        arc.aux.size = 6;
        arc.target.value[0] = 0.2;
        arc.aux.value[0] = 0.1;
        arc.aux.value[1] = 0.1;
        arc.velocity = 0.01;
        arc.acceleration = 0.002;
        arc.deceleration = 0.002;
        arc.jerk = 0.002;
        arc.coord_system = axis::CoordSystem::acs;
        arc.path_kind = axis::GroupPathKind::circular;
        arc.interpolation_space = axis::InterpolationSpace::cartesian;
        const rt::Result<std::uint32_t> rejected = rig.group.submit_circular(arc);
        if(rejected || rejected.error() != rt::ErrorCode::unsupported) {
            return fail("reject circular");
        }
    }
    // Unreachable target: infeasible from pre-validation.
    {
        const double far[6] = {5.0, 5.0, 5.0, 0.0, 0.0, 0.0};
        axis::GroupCommand command = command_for(6, far);
        command.coord_system = axis::CoordSystem::mcs;
        command.interpolation_space = axis::InterpolationSpace::cartesian;
        const rt::Result<std::uint32_t> rejected = rig.group.submit_linear(command);
        if(rejected || rejected.error() != rt::ErrorCode::infeasible) {
            return fail("reject unreachable");
        }
    }
    // Margin violation: precondition_failed.
    {
        static PoseRig margined;
        if(margined.group.set_pose_kinematics(&arm, 10.0, 3.0) != rt::ErrorCode::ok) {
            return fail("reject margin setup");
        }
        axis::GroupCommand command = command_for(6, good);
        command.coord_system = axis::CoordSystem::mcs;
        command.interpolation_space = axis::InterpolationSpace::cartesian;
        const rt::Result<std::uint32_t> rejected = margined.group.submit_linear(command);
        if(rejected || rejected.error() != rt::ErrorCode::precondition_failed) {
            return fail("reject margin");
        }
    }
    // 180-degree flip: invalid_argument (geodesic not unique).
    {
        static PoseRig flip;
        if(flip.group.set_pose_kinematics(&arm, 0.0, 6.0) != rt::ErrorCode::ok) {
            return fail("reject flip setup");
        }
        const double q0[6] = {0.3, 0.6, 1.0, -0.4, 0.9, 0.2};
        if(!flip.group.submit_linear(command_for(6, q0)) || settle(flip.group) != 0) {
            return fail("reject flip approach");
        }
        // Target = start TCP rotated exactly pi about Z, same position.
        kin::Pose6 flange{};
        double joints[6];
        for(std::size_t i = 0; i < 6; ++i) {
            joints[i] = flip.group.member(i)->snapshot().command_position;
        }
        arm.forward(joints, flange);
        double roll = 0.0;
        double pitch = 0.0;
        double yaw = 0.0;
        geom::extract_rpy(flange.rotation, roll, pitch, yaw);
        geom::RigidTransform flipped = geom::compose(
            geom::make_rpy_transform(0.0, 0.0, 0.0, 0.0, 0.0, 3.14159265358979323846),
            geom::make_rpy_transform(0.0, 0.0, 0.0, roll, pitch, yaw));
        double f_roll = 0.0;
        double f_pitch = 0.0;
        double f_yaw = 0.0;
        geom::extract_rpy(flipped.rotation, f_roll, f_pitch, f_yaw);
        const double target[6] = {flange.position[0], flange.position[1],
                                  flange.position[2], f_roll, f_pitch, f_yaw};
        axis::GroupCommand command = command_for(6, target);
        command.coord_system = axis::CoordSystem::mcs;
        command.interpolation_space = axis::InterpolationSpace::cartesian;
        const rt::Result<std::uint32_t> rejected = flip.group.submit_linear(command);
        if(rejected || rejected.error() != rt::ErrorCode::invalid_argument) {
            return fail("reject flip");
        }
    }
    // Default joint mode stays accepted on the same rig (regression guard).
    {
        axis::GroupCommand command = command_for(6, good);
        command.coord_system = axis::CoordSystem::mcs;
        if(!rig.group.submit_linear(command) || settle(rig.group) != 0) {
            return fail("reject default-joint regression");
        }
    }
    return 0;
}

// ---------- Coverage-gate behavioral tests for group_cartesian_impl.h ----------

class FaultableTransKin final : public kin::Kinematics
{
public:
    std::size_t dims = 3;
    bool fail_forward = false;
    int fail_inverse_after = -1; // >=0: fail when inverse_calls > value
    mutable int inverse_calls = 0;
    double margin = 1.0;

    std::size_t joint_count() const override { return dims; }
    std::size_t cartesian_count() const override { return dims; }

    rt::ErrorCode forward(const double *q, std::size_t n,
                          geom::Vec3 &out) const override
    {
        if(fail_forward) return rt::ErrorCode::infeasible;
        out = {n > 0 ? q[0] : 0.0, n > 1 ? q[1] : 0.0, n > 2 ? q[2] : 0.0};
        return rt::ErrorCode::ok;
    }

    rt::ErrorCode inverse(geom::Vec3 p, const double *, std::size_t n,
                          double *q_out) const override
    {
        ++inverse_calls;
        if(fail_inverse_after >= 0 && inverse_calls > fail_inverse_after) {
            return rt::ErrorCode::infeasible;
        }
        if(n > 0) q_out[0] = p.x;
        if(n > 1) q_out[1] = p.y;
        if(n > 2) q_out[2] = p.z;
        return rt::ErrorCode::ok;
    }

    double singularity_margin(const double *, std::size_t) const override
    {
        return margin;
    }
};

class FaultablePoseKin final : public kin::PoseKinematics
{
public:
    double margin = 1.0;
    bool fail_inverse = false;

    std::size_t joint_count() const override { return 6; }

    void forward(const double *q, kin::Pose6 &pose) const override
    {
        pose = kin::Pose6{};
        pose.position[0] = q[0];
        pose.position[1] = q[1];
        pose.position[2] = q[2];
        const geom::RigidTransform tf =
            geom::make_rpy_transform(0.0, 0.0, 0.0, q[3], q[4], q[5]);
        for(int i = 0; i < 3; ++i) {
            for(int j = 0; j < 3; ++j) {
                pose.rotation[i][j] = tf.rotation[i][j];
            }
        }
    }

    rt::ErrorCode inverse(const kin::Pose6 &pose, const double *, double,
                          double *q_out) const override
    {
        if(fail_inverse) return rt::ErrorCode::infeasible;
        q_out[0] = pose.position[0];
        q_out[1] = pose.position[1];
        q_out[2] = pose.position[2];
        double r = 0.0, p = 0.0, y = 0.0;
        geom::extract_rpy(pose.rotation, r, p, y);
        q_out[3] = r;
        q_out[4] = p;
        q_out[5] = y;
        return rt::ErrorCode::ok;
    }

    double singularity_margin(const double *) const override { return margin; }
};

class UncertifiedGantryDiff final : public kin::TranslationPathDifferential
{
public:
    std::size_t joint_count() const override { return 3; }

    rt::ErrorCode line_derivatives(geom::Vec3, geom::Vec3 unit_dir,
                                   const double *, std::size_t n,
                                   double *q_s_out,
                                   double *q_ss_out) const override
    {
        const double d[3] = {unit_dir.x, unit_dir.y, unit_dir.z};
        for(std::size_t i = 0; i < n; ++i) {
            q_s_out[i] = (i < 3) ? d[i] : 0.0;
            q_ss_out[i] = 0.0;
        }
        return rt::ErrorCode::ok;
    }
    // Uses default line_derivative_bounds -> rt::ErrorCode::unsupported
};

int check_verify_profile_monotonic_branches()
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    const double huge = 1.0e305;

    auto make_prof = [](const otg::Segment1D &s) {
        otg::Profile1D p{};
        p.add_segment(s);
        return p;
    };

    // 1. Invalid length
    {
        otg::Profile1D empty{};
        if(axis::AxisGroup::verify_profile_monotonic(empty, -1.0) ||
           axis::AxisGroup::verify_profile_monotonic(empty, nan) ||
           axis::AxisGroup::verify_profile_monotonic(empty, inf)) {
            return fail("vpm: invalid length");
        }
    }

    // 2. Bad segment metadata (negative duration, non-finite start/finish/c0..c5)
    {
        otg::Segment1D base{};
        base.duration_cycles = 10;
        base.start = {0.0, 0.0, 0.0};
        base.finish = {1.0, 0.0, 0.0};

        auto bad = [&](auto mut) {
            otg::Segment1D s = base;
            mut(s);
            return !axis::AxisGroup::verify_profile_monotonic(make_prof(s), 1.0);
        };
        if(!bad([](otg::Segment1D &s) { s.duration_cycles = -1; }) ||
           !bad([&](otg::Segment1D &s) { s.start.position = nan; }) ||
           !bad([&](otg::Segment1D &s) { s.finish.velocity = nan; }) ||
           !bad([&](otg::Segment1D &s) { s.c0 = nan; }) ||
           !bad([&](otg::Segment1D &s) { s.c1 = nan; }) ||
           !bad([&](otg::Segment1D &s) { s.c2 = nan; }) ||
           !bad([&](otg::Segment1D &s) { s.c3 = nan; }) ||
           !bad([&](otg::Segment1D &s) { s.c4 = nan; }) ||
           !bad([&](otg::Segment1D &s) { s.c5 = nan; })) {
            return fail("vpm: non-finite segment fields");
        }
        // Bad start/finish bounds
        if(!bad([](otg::Segment1D &s) { s.start.velocity = -0.01; }) ||
           !bad([](otg::Segment1D &s) { s.start.position = -0.01; }) ||
           !bad([](otg::Segment1D &s) { s.finish.position = 1.01; }) ||
           !bad([](otg::Segment1D &s) { s.finish.velocity = -0.01; })) {
            return fail("vpm: start/finish state_ok");
        }
        // Zero-duration segment continues cleanly
        otg::Segment1D z = base;
        z.duration_cycles = 0;
        if(!axis::AxisGroup::verify_profile_monotonic(make_prof(z), 1.0)) {
            return fail("vpm: zero duration");
        }
        // Overflow in scaled polynomial coeffs d1..d5 / v1..v4
        if(!bad([&](otg::Segment1D &s) { s.duration_cycles = 100000; s.c1 = huge; }) ||
           !bad([&](otg::Segment1D &s) { s.duration_cycles = 100000; s.c2 = huge; }) ||
           !bad([&](otg::Segment1D &s) { s.duration_cycles = 100000; s.c3 = huge; }) ||
           !bad([&](otg::Segment1D &s) { s.duration_cycles = 100000; s.c4 = huge; }) ||
           !bad([&](otg::Segment1D &s) { s.duration_cycles = 100000; s.c5 = huge; })) {
            return fail("vpm: scaled coeff overflow");
        }
    }

    // 3. Step 1 root cases on [0, 1] with dur_d = 1.0 (c_k == d_k, v_k = k*c_k)
    //    j_u(u) = 12*v4*u^2 + 6*v3*u + 2*v2 = 60*c5*u^2 + 24*c4*u + 6*c3.
    {
        auto make_u_seg = [](std::int64_t dur, double c0, double c1, double c2,
                             double c3, double c4, double c5) {
            const double d = static_cast<double>(dur);
            otg::Segment1D s{};
            s.duration_cycles = dur;
            s.c0 = c0;
            s.c1 = c1 / d;
            s.c2 = c2 / (d * d);
            s.c3 = c3 / (d * d * d);
            s.c4 = c4 / (d * d * d * d);
            s.c5 = c5 / (d * d * d * d * d);
            s.start = {0.0, 0.0, 0.0};
            s.finish = {1.0, 0.0, 0.0};
            return s;
        };

        // 3a. qa != 0, disc > 0, two distinct roots in (0,1):
        //     j_u(u) = 60*(u - 0.25)*(u - 0.75) = 60*u^2 - 60*u + 11.25
        //     -> c5 = 1, c4 = -2.5, c3 = 1.875. Add large c1 = 10 so v > 0 and p stays in [0, 20].
        {
            const otg::Segment1D s = make_u_seg(1, 0.0, 10.0, 0.0, 1.875, -2.5, 1.0);
            if(!axis::AxisGroup::verify_profile_monotonic(make_prof(s), 20.0)) {
                return fail("vpm: two roots in (0,1)");
            }
        }
        // 3b. qa != 0, disc > 0, roots outside (0,1):
        //     j_u(u) = 60*(u + 1)*(u - 2) = 60*u^2 - 60*u - 120 -> c5=1, c4=-2.5, c3=-20
        {
            const otg::Segment1D s = make_u_seg(10, 0.0, 200.0, 0.0, -20.0, -2.5, 1.0);
            if(!axis::AxisGroup::verify_profile_monotonic(make_prof(s), 500.0)) {
                return fail("vpm: two roots outside (0,1)");
            }
        }
        // 3c. qa != 0, qb == 0, qc == 0 -> q_tmp == 0 (L682 false)
        {
            const otg::Segment1D s = make_u_seg(10, 0.0, 1.0, 0.0, 0.0, 0.0, 0.1);
            if(!axis::AxisGroup::verify_profile_monotonic(make_prof(s), 10.0)) {
                return fail("vpm: q_tmp == 0");
            }
        }
        // 3d. qa != 0, disc < 0 with rv in (0,1) AND rv outside (0,1) (L678 false, L692 true/false)
        //     j_u(u) = 60*((u - 0.5)^2 + 0.1) = 60*u^2 - 60*u + 21 -> c5=1, c4=-2.5, c3=3.5
        {
            const otg::Segment1D s_in = make_u_seg(10, 0.0, 10.0, 0.0, 3.5, -2.5, 1.0);
            if(!axis::AxisGroup::verify_profile_monotonic(make_prof(s_in), 50.0)) {
                return fail("vpm: disc<0 rv in (0,1)");
            }
            // rv = -1.0 outside (0,1): 60*((u+1)^2 + 0.1) = 60*u^2 + 120*u + 66 -> c5=1, c4=5, c3=11
            const otg::Segment1D s_out = make_u_seg(10, 0.0, 10.0, 0.0, 11.0, 5.0, 1.0);
            if(!axis::AxisGroup::verify_profile_monotonic(make_prof(s_out), 100.0)) {
                return fail("vpm: disc<0 rv outside");
            }
        }
        // 3e. qa == 0, qb != 0 (linear jerk, L696 true): r1 in (0,1) and outside (0,1)
        //     j_u(u) = 24*c4*u + 6*c3 = 0 -> u = -c3 / (4*c4)
        {
            const otg::Segment1D s_in = make_u_seg(10, 0.0, 10.0, 0.0, -2.0, 1.0, 0.0); // r1 = 0.5
            const otg::Segment1D s_out = make_u_seg(10, 0.0, 10.0, 0.0, 2.0, 1.0, 0.0); // r1 = -0.5
            if(!axis::AxisGroup::verify_profile_monotonic(make_prof(s_in), 50.0) ||
               !axis::AxisGroup::verify_profile_monotonic(make_prof(s_out), 50.0)) {
                return fail("vpm: linear jerk roots");
            }
        }
        // 3f. v(u) sign changes both - -> + and + -> -, failing check_u on interior root (L750, L756, L763)
        //     Choose p(u) = u*(u - 0.5)^2? Wait: v(u) = (u - 0.3)*(u - 0.7) = u^2 - u + 0.21:
        //     v(0) = 0.21 > 0, v(0.5) = -0.04 < 0, v(1) = 0.21 > 0.
        //     p(u) = 0.21*u - 0.5*u^2 + (1/3)*u^3 -> c1=0.21, c2=-0.5, c3=1/3.
        //     Here v crosses +->- at 0.3 and -->+ at 0.7, and fails at u=0.5 (v < 0).
        //     To reach L750 (v-root bisection) WITHOUT failing earlier at a_u=0 (u=0.5),
        //     we need check_u(v_breaks) to PASS while v still crosses 0 — e.g., p(u) exceeds length at v=0!
        //     Take p(u) = 1.0005 - 0.5*(u - 0.5)^2 -> v(u) = -(u - 0.5): v(0)=+0.5, v(0.5)=0, v(1)=-0.5.
        //     Wait: at u=0.5, a_u=-1 (no a_u root!), so v_breaks={0,1}, vlo=+0.5, vhi=-0.5 -> bisects to u=0.5 -> p(0.5)=1.0005 > 1 -> FAILS L763!
        {
            const otg::Segment1D s_pos_neg = make_u_seg(10, 0.8755, 0.5, -0.5, 0.0, 0.0, 0.0);
            if(axis::AxisGroup::verify_profile_monotonic(make_prof(s_pos_neg), 1.0)) {
                return fail("vpm: v +->- bisection fail");
            }
            // Reverse sign: p(u) = -0.0005 + 0.5*(u - 0.5)^2 -> v(u) = u - 0.5: vlo=-0.5, vhi=+0.5 -> bisects to u=0.5 -> p(0.5)=-0.0005 < 0 -> FAILS L763!
            const otg::Segment1D s_neg_pos = make_u_seg(10, 0.1245, -0.5, 0.5, 0.0, 0.0, 0.0);
            if(axis::AxisGroup::verify_profile_monotonic(make_prof(s_neg_pos), 1.0)) {
                return fail("vpm: v -->+ bisection fail");
            }
        }
        // 3g. check_u passes at u=0.45 (a_u=0) but fails at uf=0.4 (L655) and at uc=0.5 (L660)!
        //     For L655: v(u) = -10*(u - 0.45)^2 -> v(0.45)=0 (passes), v(0.4)=-0.025 (fails at uf!).
        //     Integrate: p(u) = 0.5 - (10/3)*(u - 0.45)^3
        //       = (0.5 + 10/3*0.45^3) - 10*0.45^2*u + 10*0.45*u^2 - (10/3)*u^3.
        {
            const double u0 = 0.45;
            const double c0 = 0.5 + (10.0 / 3.0) * u0 * u0 * u0;
            const double c1 = -10.0 * u0 * u0;
            const double c2 = 10.0 * u0;
            const double c3 = -10.0 / 3.0;
            const otg::Segment1D s_uf = make_u_seg(10, c0, c1, c2, c3, 0.0, 0.0);
            if(axis::AxisGroup::verify_profile_monotonic(make_prof(s_uf), 1.0)) {
                return fail("vpm: check_u uf fail");
            }
        }
        //     For L660: a_u(0.45)=0 (inflection), v>=0 everywhere, p(0.4)<=1, p(0.45)<=1, p(0.5)>1.0001!
        //     p(u) = 0.999999 + 0.001*(u - 0.45) + 1.0*(u - 0.45)^3 ->
        //     v(u) = 0.001 + 3*(u - 0.45)^2 > 0 everywhere; a_u(u) = 6*(u - 0.45) = 0 at u=0.45;
        //     p(0.4) = 0.999824 <= 1, p(0.45) = 0.999999 <= 1, p(0.5) = 1.000174 > 1 + 1e-7 -> FAILS L660!
        {
            const double u0 = 0.45;
            const double c0 = 0.999999 - 0.001 * u0 - u0 * u0 * u0;
            const double c1 = 0.001 + 3.0 * u0 * u0;
            const double c2 = -3.0 * u0;
            const double c3 = 1.0;
            const otg::Segment1D s_uc = make_u_seg(10, c0, c1, c2, c3, 0.0, 0.0);
            if(axis::AxisGroup::verify_profile_monotonic(make_prof(s_uc), 1.0)) {
                return fail("vpm: check_u uc fail");
            }
        }
    }
    return 0;
}

int check_cartesian_window_and_blend_coverage()
{
    static const kin::SphericalWrist6R arm(0.3, 0.4, 0.35, 0.08);

    // 1. Pose Cartesian window: PCS target (L84), OrientationMode::constant (L154),
    //    collinear passthrough (L356/L359/L314/L265) with transition_velocity cap (L373),
    //    extend on tail_index == piece_index_ (L138-144), extend while riding corner (L235),
    //    stop while riding corner (L1104-1106), stop at zero velocity (L1135-1136),
    //    rejections (relative, arc active, angle_driven active, stopping window, capacity_exceeded).
    {
        PoseRig rig;
        if(rig.group.set_pose_kinematics(&arm, 0.0, 3.0) != rt::ErrorCode::ok ||
           rig.group.set_pose_window_enabled(true) != rt::ErrorCode::ok ||
           rig.group.set_workpiece_frame_rpy(0.02, -0.01, 0.0, 0.0, 0.0, 0.1) !=
               rt::ErrorCode::ok) {
            return fail("cw-pose: setup");
        }
        const double q0[6] = {0.3, 0.6, 1.0, -0.4, 0.9, 0.2};
        if(!rig.group.submit_linear(command_for(6, q0)) || settle(rig.group) != 0) {
            return fail("cw-pose: approach");
        }
        axis::GroupPosition p0{};
        rig.group.read_cartesian(axis::CoordSystem::mcs, axis::PositionSource::command, p0);

        auto make_p = [](const double *v, bool blend, double tol = 0.01) {
            axis::GroupCommand c = command_for(6, v);
            c.coord_system = axis::CoordSystem::mcs;
            c.interpolation_space = axis::InterpolationSpace::cartesian;
            c.velocity = 0.005;
            c.acceleration = 0.001;
            c.deceleration = 0.001;
            c.jerk = 0.001;
            if(blend) {
                c.buffer_mode = axis::BufferMode::blending_high;
                c.transition_mode = axis::TransitionMode::max_corner_deviation;
                c.transition_parameter = tol;
            }
            return c;
        };

        // 1a. Start leg 1, test relative rejection (L18), then collinear passthrough with
        //     OrientationMode::constant (L154) and transition_velocity (L373) -> L356/L359!
        const double t1[6] = {p0.value[0] + 0.04, p0.value[1], p0.value[2],
                              p0.value[3], p0.value[4], p0.value[5] + 0.1};
        if(!rig.group.submit_linear(make_p(t1, false))) return fail("cw-pose: leg1");
        rig.group.cycle();
        {
            axis::GroupCommand rel = make_p(t1, true);
            rel.relative = true;
            if(rig.group.submit_linear(rel)) return fail("cw-pose: relative reject");
        }
        const double t2[6] = {p0.value[0] + 0.08, p0.value[1], p0.value[2],
                              p0.value[3], p0.value[4], p0.value[5] + 0.2};
        axis::GroupCommand pass_cmd = make_p(t2, true);
        pass_cmd.orientation_mode = axis::OrientationMode::constant;
        pass_cmd.transition_velocity = 0.002;
        if(!rig.group.submit_linear(pass_cmd)) return fail("cw-pose: passthrough");
        // Extend with PCS target + collinear passthrough while on piece 0 -> L84, L314 false
        axis::GroupPosition pcs_cur{};
        rig.group.read_cartesian(axis::CoordSystem::pcs, axis::PositionSource::command, pcs_cur);
        // Step until we are riding the LAST piece (tail_index == piece_index_) then extend! (L138-144)
        for(int k = 0; k < 20; ++k) rig.group.cycle();
        const double t3[6] = {p0.value[0] + 0.08, p0.value[1] + 0.04, p0.value[2],
                              p0.value[3], p0.value[4], p0.value[5] + 0.15};
        axis::GroupCommand ext_cmd = make_p(t3, true);
        ext_cmd.transition_velocity = 0.002; // hits L230
        if(!rig.group.submit_linear(ext_cmd)) return fail("cw-pose: extend on tail");
        // Also test PCS target extension
        const double t4_mcs[6] = {p0.value[0] + 0.04, p0.value[1] + 0.04, p0.value[2],
                                  p0.value[3], p0.value[4], p0.value[5] + 0.15};
        geom::RigidTransform t4_tf = geom::make_rpy_transform(
            t4_mcs[0], t4_mcs[1], t4_mcs[2], t4_mcs[3], t4_mcs[4], t4_mcs[5]);
        geom::RigidTransform wp_tf = geom::make_rpy_transform(0.02, -0.01, 0.0, 0.0, 0.0, 0.1);
        geom::RigidTransform t4_pcs_tf = geom::compose(geom::invert(wp_tf), t4_tf);
        double rr = 0.0, pp = 0.0, yy = 0.0;
        geom::extract_rpy(t4_pcs_tf.rotation, rr, pp, yy);
        const double t4_pcs[6] = {t4_pcs_tf.translation.x, t4_pcs_tf.translation.y,
                                  t4_pcs_tf.translation.z, rr, pp, yy};
        axis::GroupCommand pcs_ext = make_p(t4_pcs, true);
        pcs_ext.coord_system = axis::CoordSystem::pcs;
        if(!rig.group.submit_linear(pcs_ext)) return fail("cw-pose: pcs extend");
        if(settle(rig.group) != 0) return fail("cw-pose: settle 1a");

        // 1b. Active angle_driven (pure rotation) rejects Cartesian window (L54)
        if(!rig.group.submit_linear(command_for(6, q0)) || settle(rig.group) != 0) {
            return fail("cw-pose: reset q0");
        }
        const double rot_t[6] = {p0.value[0], p0.value[1], p0.value[2],
                                 p0.value[3], p0.value[4], p0.value[5] + 0.25};
        if(!rig.group.submit_linear(make_p(rot_t, false))) return fail("cw-pose: rot");
        rig.group.cycle();
        if(rig.group.submit_linear(make_p(t1, true))) {
            return fail("cw-pose: angle_driven should reject window");
        }
        if(settle(rig.group) != 0) return fail("cw-pose: rot settle");

        // 1c. Tiny trim (L194) degrades cleanly; unreadable/unreachable degraded target fails L560;
        //     extending while stopping rejects (L58); stopping while on corner (L1104-1106);
        //     extending while on corner degrades (L235).
        if(!rig.group.submit_linear(command_for(6, q0)) || settle(rig.group) != 0) {
            return fail("cw-pose: reset q0 1c");
        }
        if(!rig.group.submit_linear(make_p(t1, false))) return fail("cw-pose: 1c leg1");
        rig.group.cycle();
        // Tiny transition_parameter -> trim <= 1e-9 -> degrade (L194)
        const double t1c_deg[6] = {p0.value[0] + 0.04, p0.value[1] + 0.03, p0.value[2],
                                   p0.value[3], p0.value[4], p0.value[5] + 0.1};
        if(!rig.group.submit_linear(make_p(t1c_deg, true, 1e-12))) {
            return fail("cw-pose: tiny trim degrade");
        }
        // Now queue is non-empty -> another window submit rejected (L18)
        if(rig.group.submit_linear(make_p(t1, true))) {
            return fail("cw-pose: non-empty queue reject");
        }
        if(settle(rig.group) != 0) return fail("cw-pose: 1c settle");

        // Unreachable reflex target -> degrades, then prepare_cartesian_linear fails (L560)
        if(!rig.group.submit_linear(command_for(6, q0)) || settle(rig.group) != 0) {
            return fail("cw-pose: reset q0 1d");
        }
        if(!rig.group.submit_linear(make_p(t1, false))) return fail("cw-pose: 1d leg1");
        rig.group.cycle();
        const double far_back[6] = {p0.value[0] - 5.0, p0.value[1], p0.value[2],
                                    p0.value[3], p0.value[4], p0.value[5]};
        if(rig.group.submit_linear(make_p(far_back, true))) {
            return fail("cw-pose: far reflex should fail L560");
        }
        if(settle(rig.group) != 0) return fail("cw-pose: 1d settle");

        // Tight pose_max_joint_step hits velocity cap (L495)
        {
            PoseRig tight;
            if(tight.group.set_pose_kinematics(&arm, 0.0, 0.05) != rt::ErrorCode::ok ||
               tight.group.set_pose_window_enabled(true) != rt::ErrorCode::ok) {
                return fail("cw-pose: tight setup");
            }
            if(!tight.group.submit_linear(command_for(6, q0)) || settle(tight.group) != 0) {
                return fail("cw-pose: tight q0");
            }
            axis::GroupCommand c1 = make_p(t1, false);
            c1.velocity = 0.5;
            if(!tight.group.submit_linear(c1)) return fail("cw-pose: tight c1");
            tight.group.cycle();
            axis::GroupCommand c2 = make_p(t1c_deg, true);
            c2.velocity = 0.5;
            if(!tight.group.submit_linear(c2) || settle(tight.group) != 0) {
                return fail("cw-pose: tight c2");
            }
        }
    }

    // 2. Translational Cartesian window: capacity_exceeded (L225), riding corner -> degrade (L235)
    //    and stop while riding corner (L1104-1106), extend while stopping (L58),
    //    stop at zero velocity (L1135-1136), mid-window singularity/IK faults (L938/L941/L1003/L1034),
    //    backstep/corner IK & margin failures (L417/L452/L504).
    {
        TriRig rig;
        FaultableTransKin kin3;
        if(rig.group.set_kinematics(&kin3, 0.5) != rt::ErrorCode::ok) {
            return fail("cw-tr: setup");
        }
        auto make_t = [](double x, double y, double z, bool blend, double tol = 0.05) {
            const double p[3] = {x, y, z};
            axis::GroupCommand c = command_for(3, p);
            c.coord_system = axis::CoordSystem::mcs;
            c.interpolation_space = axis::InterpolationSpace::cartesian;
            c.velocity = 0.02;
            c.acceleration = 0.004;
            c.deceleration = 0.004;
            c.jerk = 0.004;
            if(blend) {
                c.buffer_mode = axis::BufferMode::blending_high;
                c.transition_mode = axis::TransitionMode::max_corner_deviation;
                c.transition_parameter = tol;
            }
            return c;
        };

        // Capacity exceeded (> 32 pieces = 16 corners + 17 lines): zig-zag 17 legs
        if(!rig.group.submit_linear(make_t(0.5, 0.0, 0.0, false))) return fail("cw-tr: cap 0");
        rig.group.cycle();
        bool hit_cap = false;
        double cx = 0.5, cy = 0.0;
        for(int i = 1; i <= 20; ++i) {
            if(i % 2 == 1) cy += 0.5;
            else cx += 0.5;
            const auto r = rig.group.submit_linear(make_t(cx, cy, 0.0, true));
            if(!r) {
                if(r.error() == rt::ErrorCode::capacity_exceeded) {
                    hit_cap = true;
                    break;
                }
                return fail("cw-tr: cap unexpected error");
            }
        }
        if(!hit_cap) return fail("cw-tr: did not hit capacity_exceeded");
        // Stop while stopping -> extending rejected (L58)
        if(rig.group.stop(0.01, 0.01) != rt::ErrorCode::ok) return fail("cw-tr: cap stop");
        if(rig.group.submit_linear(make_t(cx + 0.5, cy, 0.0, true))) {
            return fail("cw-tr: stopping extend should reject");
        }
        if(settle(rig.group) != 0) return fail("cw-tr: cap settle");

        // Ride right into a corner piece -> test extending on corner (degrades L235)
        // and stopping on corner (L1104-1106).
        {
            TriRig crig;
            FaultableTransKin ck;
            crig.group.set_kinematics(&ck, 0.0);
            if(!crig.group.submit_linear(make_t(0.2, 0.0, 0.0, false))) return fail("cw-cr: l0");
            crig.group.cycle();
            if(!crig.group.submit_linear(make_t(0.2, 0.5, 0.0, true, 0.08))) {
                return fail("cw-cr: l1");
            }
            // Advance until x > 0.1 and y > 0.001 (inside the corner piece!)
            bool in_corner = false;
            for(int t = 0; t < 500; ++t) {
                crig.group.cycle();
                if(crig.position(0) > 0.05 && crig.position(0) < 0.199 &&
                   crig.position(1) > 1e-4) {
                    in_corner = true;
                    break;
                }
            }
            if(!in_corner) return fail("cw-cr: never entered corner");
            // Extend while on corner -> degrades to buffered (L235)
            const auto deg = crig.group.submit_linear(make_t(0.5, 0.5, 0.0, true, 0.05));
            if(!deg || crig.group.last_blend_degraded_command() != deg.value()) {
                return fail("cw-cr: corner extend should degrade");
            }
            // Stop while on corner (L1104-1106)
            if(crig.group.stop(0.01, 0.01) != rt::ErrorCode::ok) {
                return fail("cw-cr: stop on corner");
            }
            if(settle(crig.group) != 0) return fail("cw-cr: corner stop settle");
        }

        // Stop at zero velocity right at piece_tick_ == 0 with tiny decel (L1135-1136)
        {
            TriRig zrig;
            FaultableTransKin zk;
            zrig.group.set_kinematics(&zk, 0.0);
            if(!zrig.group.submit_linear(make_t(0.5, 0.0, 0.0, false))) return fail("cw-z: l0");
            // At tick 0, active_tick_ == 0 -> velocity == 0, accel == 0!
            // Submit blend immediately -> window starts with piece_tick_ == 0, entry_v == 0, entry_a == 0!
            if(!zrig.group.submit_linear(make_t(0.5, 0.5, 0.0, true, 0.05))) {
                return fail("cw-z: l1");
            }
            // stop at tick 0 with tiny decel where target == 0 -> halt fails -> L1135-1136 standby!
            if(zrig.group.stop(0.001, 0.001) != rt::ErrorCode::ok) {
                return fail("cw-z: stop at zero vel");
            }
            if(zrig.group.status() != axis::GroupStatus::standby) {
                settle(zrig.group);
            }
        }

        // Mid-window faults: translational margin drop during normal (L938/L941/L1034)
        // and during stopping (L1003), plus backstep/corner prevalidation failure (L417/L452/L504).
        {
            TriRig frig;
            FaultableTransKin fk;
            frig.group.set_kinematics(&fk, 0.5);
            if(!frig.group.submit_linear(make_t(0.5, 0.0, 0.0, false))) return fail("cw-f: l0");
            frig.group.cycle();
            // Backstep IK fail (L452)
            fk.inverse_calls = 0;
            fk.fail_inverse_after = 2;
            if(frig.group.submit_linear(make_t(0.5, 0.5, 0.0, true))) {
                return fail("cw-f: backstep fail");
            }
            // Corner prevalidate IK fail (L504)
            fk.inverse_calls = 0;
            fk.fail_inverse_after = 12;
            if(frig.group.submit_linear(make_t(0.5, 0.5, 0.0, true))) {
                return fail("cw-f: corner fail");
            }
            // Margin fail during solve_sample_ik (L417)
            fk.fail_inverse_after = -1;
            fk.margin = 0.1;
            if(frig.group.submit_linear(make_t(0.5, 0.5, 0.0, true))) {
                return fail("cw-f: margin fail");
            }
            // Succeed window, then drop margin mid-cycle (L938/L941/L1034)
            fk.margin = 1.0;
            if(!frig.group.submit_linear(make_t(0.5, 0.5, 0.0, true))) {
                return fail("cw-f: ok window");
            }
            frig.group.cycle();
            fk.margin = 0.1;
            frig.group.cycle();
            if(frig.group.status() != axis::GroupStatus::errorstop) {
                return fail("cw-f: mid-cycle margin errorstop");
            }
        }
        {
            TriRig frig;
            FaultableTransKin fk;
            frig.group.set_kinematics(&fk, 0.5);
            if(!frig.group.submit_linear(make_t(0.5, 0.0, 0.0, false))) return fail("cw-fs: l0");
            frig.group.cycle();
            if(!frig.group.submit_linear(make_t(0.5, 0.5, 0.0, true))) return fail("cw-fs: l1");
            for(int k = 0; k < 5; ++k) frig.group.cycle();
            if(frig.group.stop(0.01, 0.01) != rt::ErrorCode::ok) return fail("cw-fs: stop");
            fk.margin = 0.1;
            frig.group.cycle();
            if(frig.group.status() != axis::GroupStatus::errorstop) {
                return fail("cw-fs: stopping margin errorstop");
            }
        }

        // Pose mid-window margin drop (L407, L972, L975, L997, L1030)
        {
            PoseRig prig;
            FaultablePoseKin pk;
            prig.group.set_pose_kinematics(&pk, 0.5, 5.0);
            prig.group.set_pose_window_enabled(true);
            auto mp = [](double x, double y, bool blend) {
                const double p[6] = {x, y, 0.0, 0.0, 0.0, 0.0};
                axis::GroupCommand c = command_for(6, p);
                c.coord_system = axis::CoordSystem::mcs;
                c.interpolation_space = axis::InterpolationSpace::cartesian;
                c.velocity = 0.02;
                c.acceleration = 0.004;
                c.deceleration = 0.004;
                c.jerk = 0.004;
                if(blend) {
                    c.buffer_mode = axis::BufferMode::blending_high;
                    c.transition_mode = axis::TransitionMode::max_corner_deviation;
                    c.transition_parameter = 0.05;
                }
                return c;
            };
            if(!prig.group.submit_linear(mp(0.5, 0.0, false))) return fail("cw-pf: l0");
            prig.group.cycle();
            pk.margin = 0.1;
            if(prig.group.submit_linear(mp(0.5, 0.5, true))) return fail("cw-pf: L407");
            pk.margin = 1.0;
            if(!prig.group.submit_linear(mp(0.5, 0.5, true))) return fail("cw-pf: l1");
            prig.group.cycle();
            pk.margin = 0.1;
            prig.group.cycle();
            if(prig.group.status() != axis::GroupStatus::errorstop) {
                return fail("cw-pf: L1030 errorstop");
            }
        }
        {
            PoseRig prig;
            FaultablePoseKin pk;
            prig.group.set_pose_kinematics(&pk, 0.5, 5.0);
            prig.group.set_pose_window_enabled(true);
            const double p1[6] = {0.5, 0.0, 0.0, 0.0, 0.0, 0.0};
            const double p2[6] = {0.5, 0.5, 0.0, 0.0, 0.0, 0.0};
            axis::GroupCommand c1 = command_for(6, p1);
            c1.coord_system = axis::CoordSystem::mcs;
            c1.interpolation_space = axis::InterpolationSpace::cartesian;
            c1.velocity = 0.02; c1.acceleration = 0.004; c1.deceleration = 0.004; c1.jerk = 0.004;
            axis::GroupCommand c2 = command_for(6, p2);
            c2.coord_system = axis::CoordSystem::mcs;
            c2.interpolation_space = axis::InterpolationSpace::cartesian;
            c2.buffer_mode = axis::BufferMode::blending_high;
            c2.transition_mode = axis::TransitionMode::max_corner_deviation;
            c2.transition_parameter = 0.05;
            c2.velocity = 0.02; c2.acceleration = 0.004; c2.deceleration = 0.004; c2.jerk = 0.004;
            if(!prig.group.submit_linear(c1)) return fail("cw-pfs: c1");
            prig.group.cycle();
            if(!prig.group.submit_linear(c2)) return fail("cw-pfs: c2");
            for(int k = 0; k < 5; ++k) prig.group.cycle();
            if(prig.group.stop(0.01, 0.01) != rt::ErrorCode::ok) return fail("cw-pfs: stop");
            pk.margin = 0.1;
            prig.group.cycle();
            if(prig.group.status() != axis::GroupStatus::errorstop) {
                return fail("cw-pfs: L997 errorstop");
            }
        }
    }

    // 3. submit_cartesian_blend (single-chain, pose_window_enabled_ == false):
    //    guards (active chain, active angle_driven, active arc), tiny trim (L1271),
    //    transition_velocity cap (L1350), prevalidate failure (L1370).
    {
        PoseRig rig;
        FaultablePoseKin pk;
        rig.group.set_pose_kinematics(&pk, 0.5, 5.0);
        auto mp = [](double x, double y, double yaw, bool blend, double tol = 0.05) {
            const double p[6] = {x, y, 0.0, 0.0, 0.0, yaw};
            axis::GroupCommand c = command_for(6, p);
            c.coord_system = axis::CoordSystem::mcs;
            c.interpolation_space = axis::InterpolationSpace::cartesian;
            c.velocity = 0.02; c.acceleration = 0.004; c.deceleration = 0.004; c.jerk = 0.004;
            if(blend) {
                c.buffer_mode = axis::BufferMode::blending_high;
                c.transition_mode = axis::TransitionMode::max_corner_deviation;
                c.transition_parameter = tol;
            }
            return c;
        };
        // Blend with transition_velocity cap (L1350), then try 3rd blend on active chain (L1201)
        if(!rig.group.submit_linear(mp(0.5, 0.0, 0.0, false))) return fail("cb: l0");
        rig.group.cycle();
        axis::GroupCommand b1 = mp(0.5, 0.5, 0.2, true);
        b1.transition_velocity = 0.005;
        if(!rig.group.submit_linear(b1)) return fail("cb: l1");
        if(rig.group.submit_linear(mp(1.0, 0.5, 0.2, true))) {
            return fail("cb: chain should reject 3rd blend");
        }
        if(settle(rig.group) != 0) return fail("cb: settle 1");

        // Tiny trim degrades (L1271)
        if(!rig.group.submit_linear(mp(1.0, 0.5, 0.2, false))) return fail("cb: l2");
        rig.group.cycle();
        if(!rig.group.submit_linear(mp(1.0, 1.0, 0.2, true, 1e-12))) {
            return fail("cb: tiny trim degrade");
        }
        if(settle(rig.group) != 0) return fail("cb: settle 2");

        // Prevalidate failure during blend (L1370)
        if(!rig.group.submit_linear(mp(1.5, 1.0, 0.2, false))) return fail("cb: l3");
        rig.group.cycle();
        pk.margin = 0.1;
        if(rig.group.submit_linear(mp(1.5, 1.5, 0.2, true))) {
            return fail("cb: margin fail L1370");
        }
        pk.margin = 1.0;
        if(settle(rig.group) != 0) return fail("cb: settle 3");
    }

    return 0;
}

int check_prepare_linear_circular_and_takeover_coverage()
{
    // 1. Pose relative linear (MCS/PCS + constant/shortest_path, L1450-1476),
    //    pose relative & absolute circular (border/center/radius, xy_helical + tolerance + flip L1558-1707),
    //    cartesian_guards (L1727-1730), spatial_3d on 2-axis kin (L1533-1534),
    //    translational forward fail (L1500, L1608), PCS border/radius (L1624-1630).
    {
        PoseRig rig;
        FaultablePoseKin pk;
        if(rig.group.set_pose_kinematics(&pk, 0.5, 10.0) != rt::ErrorCode::ok ||
           rig.group.set_workpiece_frame_rpy(0.1, 0.2, 0.0, 0.0, 0.0, 0.25) !=
               rt::ErrorCode::ok ||
           rig.group.set_cartesian_velocity_limit(0.015) != rt::ErrorCode::ok) {
            return fail("prep-p: setup");
        }
        // Relative PCS linear with OrientationMode::constant (L1452, L1456-1458)
        {
            const double d[6] = {0.2, 0.1, 0.0, 0.0, 0.0, 0.5};
            axis::GroupCommand c = command_for(6, d);
            c.coord_system = axis::CoordSystem::pcs;
            c.relative = true;
            c.orientation_mode = axis::OrientationMode::constant;
            c.velocity = 0.05; // triggers L1855 cartesian_velocity_limit cap!
            if(!rig.group.submit_linear(c) || settle(rig.group) != 0) {
                return fail("prep-p: rel pcs constant");
            }
        }
        // Relative PCS circular border with constant orientation (L1558, L1560, L1565, L1568)
        {
            const double d[6] = {0.2, 0.0, 0.0, 0.0, 0.0, 0.4};
            axis::GroupCommand c = command_for(6, d);
            c.coord_system = axis::CoordSystem::pcs;
            c.relative = true;
            c.orientation_mode = axis::OrientationMode::constant;
            c.path_kind = axis::GroupPathKind::circular;
            c.circ_mode = axis::CircMode::border;
            c.aux.size = 6;
            c.aux.value[0] = 0.1;
            c.aux.value[1] = 0.1;
            c.path_choice = axis::CircPathChoice::clockwise;
            if(!rig.group.submit_circular(c) || settle(rig.group) != 0) {
                return fail("prep-p: rel pcs circ border constant");
            }
        }
        // Relative PCS circular radius with shortest_path (L1560 false, L1565 false, L1568 false)
        {
            const double d[6] = {0.2, 0.0, 0.0, 0.0, 0.0, 0.2};
            axis::GroupCommand c = command_for(6, d);
            c.coord_system = axis::CoordSystem::pcs;
            c.relative = true;
            c.orientation_mode = axis::OrientationMode::shortest_path;
            c.path_kind = axis::GroupPathKind::circular;
            c.circ_mode = axis::CircMode::radius;
            c.circ_radius = 0.2;
            c.path_choice = axis::CircPathChoice::counter_clockwise;
            if(!rig.group.submit_circular(c) || settle(rig.group) != 0) {
                return fail("prep-p: rel pcs circ radius");
            }
        }
        // Absolute PCS circular radius with constant orientation (L1581 false, L1585-1587 true)
        {
            axis::GroupPosition cur{};
            rig.group.read_cartesian(axis::CoordSystem::pcs, axis::PositionSource::command, cur);
            const double tgt[6] = {cur.value[0] + 0.2, cur.value[1], cur.value[2],
                                   0.0, 0.0, 0.9};
            axis::GroupCommand c = command_for(6, tgt);
            c.coord_system = axis::CoordSystem::pcs;
            c.orientation_mode = axis::OrientationMode::constant;
            c.path_kind = axis::GroupPathKind::circular;
            c.circ_mode = axis::CircMode::radius;
            c.circ_radius = 0.2;
            c.path_choice = axis::CircPathChoice::counter_clockwise;
            if(!rig.group.submit_circular(c) || settle(rig.group) != 0) {
                return fail("prep-p: abs pcs circ radius constant");
            }
            // Invalid radius (too small < chord/2 -> L1704)
            c.circ_radius = 0.01;
            if(rig.group.submit_circular(c)) return fail("prep-p: bad radius L1704");
        }
        // xy_helical CircMode::center valid & invalid (L1695, L1698),
        // CircMode::border edge rejections (coincident L1665-1666, collinear L1671, huge radius L1674,
        // tolerance pass & fail L1683/L1691), 180-deg flip (L1601), cartesian_guards (L1727-1730)
        {
            axis::GroupPosition cur{};
            rig.group.read_cartesian(axis::CoordSystem::mcs, axis::PositionSource::command, cur);
            const double tgt[6] = {cur.value[0] + 0.2, cur.value[1], cur.value[2] + 0.02,
                                   cur.value[3], cur.value[4], cur.value[5]};
            axis::GroupCommand c = command_for(6, tgt);
            c.coord_system = axis::CoordSystem::mcs;
            c.interpolation_space = axis::InterpolationSpace::cartesian;
            c.path_kind = axis::GroupPathKind::circular;
            // Center mode valid (center at mid) & invalid (equidistance broken)
            c.circ_mode = axis::CircMode::center;
            c.aux = cur;
            c.aux.value[0] = cur.value[0] + 0.1;
            c.path_choice = axis::CircPathChoice::counter_clockwise;
            if(!rig.group.submit_circular(c) || settle(rig.group) != 0) {
                return fail("prep-p: xy center ok");
            }
            rig.group.read_cartesian(axis::CoordSystem::mcs, axis::PositionSource::command, cur);
            c.target = cur;
            c.target.value[0] += 0.2;
            c.aux = cur;
            c.aux.value[0] += 0.5; // invalid center
            if(rig.group.submit_circular(c)) return fail("prep-p: xy center bad L1698");

            // Border mode: coincident aux==start, aux==finish, finish==start (L1665-1666)
            c.circ_mode = axis::CircMode::border;
            c.aux = cur;
            if(rig.group.submit_circular(c)) return fail("prep-p: coincident aux==start");
            c.aux = c.target;
            if(rig.group.submit_circular(c)) return fail("prep-p: coincident aux==finish");
            c.target = cur;
            c.aux = cur;
            c.aux.value[0] += 0.1;
            if(rig.group.submit_circular(c)) return fail("prep-p: coincident finish==start");

            // Collinear points (L1671)
            c.target = cur;
            c.target.value[0] += 0.2;
            c.aux = cur;
            c.aux.value[0] += 0.1;
            if(rig.group.submit_circular(c)) return fail("prep-p: collinear L1671");

            // Nearly collinear -> huge radius > 1e6 * chord (L1674)
            c.aux.value[1] += 1e-8;
            if(rig.group.submit_circular(c)) return fail("prep-p: huge radius L1674");

            // Helical tolerance pass & fail (L1683, L1691)
            c.target = cur;
            c.target.value[0] += 0.2;
            c.target.value[2] += 0.04;
            c.aux = cur;
            c.aux.value[0] += 0.1;
            c.aux.value[1] += 0.1;
            c.aux.value[2] += 0.05; // expected z is +0.02, error is 0.03
            c.path_choice = axis::CircPathChoice::clockwise;
            c.tolerance = 0.005;
            if(rig.group.submit_circular(c)) return fail("prep-p: helical tol fail L1691");
            c.tolerance = 0.1;
            if(!rig.group.submit_circular(c) || settle(rig.group) != 0) {
                return fail("prep-p: helical tol ok");
            }

            // 180-deg flip on circular (L1601)
            rig.group.read_cartesian(axis::CoordSystem::mcs, axis::PositionSource::command, cur);
            c.target = cur;
            c.target.value[0] += 0.2;
            c.target.value[5] += 3.14159265358979323846;
            c.aux = cur;
            c.aux.value[0] += 0.1;
            c.aux.value[1] += 0.1;
            c.tolerance = 0.0;
            if(rig.group.submit_circular(c)) return fail("prep-p: circ flip L1601");

            // cartesian_guards on submit_circular (L1727-1730)
            c.target.value[5] = cur.value[5];
            c.buffer_mode = axis::BufferMode::blending_low;
            if(rig.group.submit_circular(c)) return fail("prep-p: guard blending_low");
            c.buffer_mode = axis::BufferMode::blending_high;
            if(rig.group.submit_circular(c)) return fail("prep-p: guard blending_high");
            c.buffer_mode = axis::BufferMode::aborting;
            c.transition_mode = axis::TransitionMode::max_corner_deviation;
            if(rig.group.submit_circular(c)) return fail("prep-p: guard trans_mode");
            c.transition_mode = axis::TransitionMode::none;
            c.transition_parameter = 0.01;
            if(rig.group.submit_circular(c)) return fail("prep-p: guard trans_param");
        }
    }

    // 2. Translational kinematics: spatial_3d rejected on 2D kin (L1533-1534),
    //    forward fail on linear/circular (L1500, L1608), PCS circular border & radius (L1624-1630),
    //    prevalidate margin violation (L1811), mid-cycle margin drop (L1938/L1946).
    {
        axis::AxisModel a, b;
        a.set_power(true);
        b.set_power(true);
        auto g2_ptr = std::make_unique<axis::AxisGroup>();
        axis::AxisGroup &g2 = *g2_ptr;
        g2.add_axis(a);
        g2.add_axis(b);
        g2.enable();
        FaultableTransKin k2;
        k2.dims = 2;
        g2.set_kinematics(&k2);
        const double p[2] = {0.2, 0.0};
        axis::GroupCommand c = command_for(2, p);
        c.coord_system = axis::CoordSystem::mcs;
        c.interpolation_space = axis::InterpolationSpace::cartesian;
        c.path_kind = axis::GroupPathKind::circular;
        c.circ_plane_mode = axis::CircPlaneMode::spatial_3d;
        c.circ_mode = axis::CircMode::radius;
        c.circ_radius = 0.2;
        if(g2.submit_circular(c)) return fail("prep-t: 2D spatial_3d reject L1534");
    }

    {
        TriRig rig;
        FaultableTransKin k3;
        rig.group.set_kinematics(&k3, 0.5);
        rig.group.set_workpiece_frame_rpy(0.1, 0.1, 0.0, 0.0, 0.0, 0.2);

        const double p[3] = {0.3, 0.0, 0.0};
        axis::GroupCommand cl = command_for(3, p);
        cl.coord_system = axis::CoordSystem::pcs;
        cl.interpolation_space = axis::InterpolationSpace::cartesian;
        k3.fail_forward = true;
        if(rig.group.submit_linear(cl)) return fail("prep-t: linear forward fail L1500");

        axis::GroupCommand cc = cl;
        cc.path_kind = axis::GroupPathKind::circular;
        cc.circ_mode = axis::CircMode::border;
        cc.aux.size = 3;
        cc.aux.value[0] = 0.15;
        cc.aux.value[1] = 0.15;
        cc.path_choice = axis::CircPathChoice::clockwise;
        if(rig.group.submit_circular(cc)) return fail("prep-t: circ forward fail L1608");

        k3.fail_forward = false;
        // PCS circular border & radius (L1624, L1625, L1630)
        if(!rig.group.submit_circular(cc) || settle(rig.group) != 0) {
            return fail("prep-t: pcs circ border");
        }
        cc.circ_mode = axis::CircMode::radius;
        cc.circ_radius = 0.2;
        cc.target.value[0] = 0.0;
        if(!rig.group.submit_circular(cc) || settle(rig.group) != 0) {
            return fail("prep-t: pcs circ radius");
        }

        // Prevalidate margin fail (L1811)
        k3.margin = 0.1;
        if(rig.group.submit_linear(cl)) return fail("prep-t: prevalidate margin L1811");
        k3.margin = 1.0;

        // Mid-cycle margin drop in cartesian_cycle (L1946)
        if(!rig.group.submit_linear(cl)) return fail("prep-t: mid-cycle start");
        rig.group.cycle();
        k3.margin = 0.1;
        rig.group.cycle();
        if(rig.group.status() != axis::GroupStatus::errorstop) {
            return fail("prep-t: mid-cycle margin L1946");
        }
    }

    // Pose mid-cycle margin drop in cartesian_cycle (L1938)
    {
        PoseRig rig;
        FaultablePoseKin pk;
        rig.group.set_pose_kinematics(&pk, 0.5, 5.0);
        const double p[6] = {0.4, 0.0, 0.0, 0.0, 0.0, 0.0};
        axis::GroupCommand c = command_for(6, p);
        c.coord_system = axis::CoordSystem::mcs;
        c.interpolation_space = axis::InterpolationSpace::cartesian;
        if(!rig.group.submit_linear(c)) return fail("prep-pm: start");
        rig.group.cycle();
        pk.margin = 0.1;
        rig.group.cycle();
        if(rig.group.status() != axis::GroupStatus::errorstop) {
            return fail("prep-pm: mid-cycle margin L1938");
        }
    }

    // 3. Companion soft limit enforcement (L1830), certified rest-start fallback (L2055),
    //    uncertified short rest-start replay fallback (L2078 true) & long fail-closed (L2089),
    //    Cartesian takeover completion (L1970-1971) & stop infeasible (L2152) + zero-residual axis (L2133).
    {
        axis::AxisModel ax, ay, az;
        axis::MotionLimits lim{};
        lim.min_position = -1.0;
        lim.max_position = 1.0;
        lim.min_position_enabled = true;
        lim.max_position_enabled = true;
        lim.max_velocity = 0.05;
        lim.max_acceleration = 0.005;
        lim.max_deceleration = 0.005;
        lim.max_jerk = 0.005;
        ax.configure_limits(lim);
        ay.configure_limits(lim);
        az.configure_limits(lim);
        ax.set_power(true);
        ay.set_power(true);
        az.set_power(true);
        auto group_ptr = std::make_unique<axis::AxisGroup>();
        axis::AxisGroup &group = *group_ptr;
        group.add_axis(ax);
        group.add_axis(ay);
        group.add_axis(az);
        group.enable();

        const double scale[3] = {1.0, 1.0, 1.0};
        const double offset[3] = {0.0, 0.0, 0.0};
        kin::CartesianGantry gantry(3, scale, offset);
        kin::CartesianGantryDifferential diff(3, scale, offset);
        group.set_kinematics(&gantry);
        group.set_translation_path_differential(&diff);

        // Exceeds soft limit with companion -> L1830 out_of_range
        const double oob[3] = {2.0, 0.0, 0.0};
        axis::GroupCommand coob = command_for(3, oob);
        coob.coord_system = axis::CoordSystem::mcs;
        coob.interpolation_space = axis::InterpolationSpace::cartesian;
        if(group.submit_linear(coob)) return fail("ctake: soft limit L1830");

        // Tiny tube limit forces certified rest-start fallback (L2055)
        group.set_cartesian_takeover_tcp_tube_limit(1.0e-7);
        const double p1[3] = {0.8, 0.0, 0.0};
        axis::GroupCommand c1 = command_for(3, p1);
        c1.coord_system = axis::CoordSystem::mcs;
        c1.interpolation_space = axis::InterpolationSpace::cartesian;
        c1.velocity = 0.02; c1.acceleration = 0.002; c1.deceleration = 0.002; c1.jerk = 0.002;
        if(!group.submit_linear(c1)) return fail("ctake: c1");
        for(int k = 0; k < 20; ++k) group.cycle();
        const double p2[3] = {0.4, 0.6, 0.0};
        axis::GroupCommand c2 = command_for(3, p2);
        c2.coord_system = axis::CoordSystem::mcs;
        c2.interpolation_space = axis::InterpolationSpace::cartesian;
        c2.buffer_mode = axis::BufferMode::aborting;
        c2.velocity = 0.02; c2.acceleration = 0.002; c2.deceleration = 0.002; c2.jerk = 0.002;
        if(!group.submit_linear(c2) || group.cartesian_connector_active()) {
            return fail("ctake: certified rest fallback L2055");
        }
        if(settle(group) != 0) return fail("ctake: rest fallback settle");

        // Normal takeover with generous tube limit: run until residual completes (L1970-1971),
        // and also test plan_cartesian_connector_stop infeasible + ok with Z zero-residual (L2133, L2152)
        group.set_cartesian_takeover_tcp_tube_limit(1.0);
        if(!group.submit_linear(c1)) return fail("ctake: c1 run2");
        for(int k = 0; k < 15; ++k) group.cycle();
        if(!group.submit_linear(c2) || !group.cartesian_connector_active()) {
            return fail("ctake: active connector");
        }
        group.cycle();
        // Tiny decel stop -> plan_cartesian_connector_stop fails (L2152)
        if(group.stop(1.0e-7, 1.0e-7) == rt::ErrorCode::ok) {
            return fail("ctake: stop infeasible L2152");
        }
        // Valid stop during Cartesian connector (L2133 with Z residual empty)
        if(group.stop(0.005, 0.005) != rt::ErrorCode::ok) {
            return fail("ctake: stop ok L2133");
        }
        if(settle(group) != 0) return fail("ctake: stop settle");

        // Let a Cartesian takeover run naturally until residual finishes (L1970-1971)
        if(!group.submit_linear(c1)) return fail("ctake: c1 natural");
        for(int k = 0; k < 15; ++k) group.cycle();
        if(!group.submit_linear(c2) || !group.cartesian_connector_active()) {
            return fail("ctake: active natural");
        }
        if(settle(group) != 0 || group.cartesian_connector_active()) {
            return fail("ctake: natural residual completion L1971");
        }

        // Also test submit_cartesian_window rejected while active takeover is running (L52)
        if(!group.submit_linear(c1)) return fail("ctake: c1 win-guard");
        for(int k = 0; k < 15; ++k) group.cycle();
        if(!group.submit_linear(c2) || !group.cartesian_connector_active()) {
            return fail("ctake: active win-guard");
        }
        axis::GroupCommand w_rej = c1;
        w_rej.buffer_mode = axis::BufferMode::blending_high;
        w_rej.transition_mode = axis::TransitionMode::max_corner_deviation;
        w_rej.transition_parameter = 0.05;
        if(group.submit_linear(w_rej)) return fail("ctake: window reject during takeover L52");
        if(settle(group) != 0) return fail("ctake: win-guard settle");
    }

    // Additional high-yield Cartesian branches:
    // - pose relative MCS linear with shortest_path (L1452 false, L1456 false)
    // - pose absolute MCS linear with constant orientation (L1470-1472)
    // - pose relative MCS circular (L1558 false)
    // - submit_cartesian_blend rejected on standby / joint linear / active arc / active angle_driven (L1196-1200)
    // - Cartesian window extending on tail_index == piece_index_ (L138-144) & backward pass tightening (L811/L816)
    {
        PoseRig rig;
        FaultablePoseKin pk;
        rig.group.set_pose_kinematics(&pk, 0.0, 10.0);

        // Standby cartesian blend rejected (L1196)
        const double p1[6] = {0.5, 0.0, 0.0, 0.0, 0.0, 0.0};
        axis::GroupCommand b_rej = command_for(6, p1);
        b_rej.coord_system = axis::CoordSystem::mcs;
        b_rej.interpolation_space = axis::InterpolationSpace::cartesian;
        b_rej.buffer_mode = axis::BufferMode::blending_high;
        b_rej.transition_mode = axis::TransitionMode::max_corner_deviation;
        b_rej.transition_parameter = 0.05;
        if(rig.group.submit_linear(b_rej)) return fail("cb-extra: standby reject");

        // Relative MCS linear with shortest_path (L1452 false, L1456 false)
        const double rd[6] = {0.2, 0.0, 0.0, 0.0, 0.0, 0.3};
        axis::GroupCommand rl = command_for(6, rd);
        rl.coord_system = axis::CoordSystem::mcs;
        rl.relative = true;
        rl.orientation_mode = axis::OrientationMode::shortest_path;
        if(!rig.group.submit_linear(rl) || settle(rig.group) != 0) {
            return fail("cb-extra: rel mcs shortest_path");
        }
        // Absolute MCS linear with constant orientation (L1470-1472)
        const double abs_c[6] = {0.4, 0.0, 0.0, 0.0, 0.0, 1.0};
        axis::GroupCommand al = command_for(6, abs_c);
        al.coord_system = axis::CoordSystem::mcs;
        al.orientation_mode = axis::OrientationMode::constant;
        if(!rig.group.submit_linear(al) || settle(rig.group) != 0) {
            return fail("cb-extra: abs mcs constant");
        }
        // Relative MCS circular (L1558 false) + reject cartesian blend during active arc (L1200)
        const double rcd[6] = {0.2, 0.0, 0.0, 0.0, 0.0, 0.2};
        axis::GroupCommand rc = command_for(6, rcd);
        rc.coord_system = axis::CoordSystem::mcs;
        rc.relative = true;
        rc.orientation_mode = axis::OrientationMode::shortest_path;
        rc.path_kind = axis::GroupPathKind::circular;
        rc.circ_mode = axis::CircMode::radius;
        rc.circ_radius = 0.2;
        if(!rig.group.submit_circular(rc)) return fail("cb-extra: rel mcs circ");
        rig.group.cycle();
        if(rig.group.submit_linear(b_rej)) return fail("cb-extra: blend on arc L1200");
        if(settle(rig.group) != 0) return fail("cb-extra: rel mcs circ settle");

        // Pure rotation (angle_driven) rejects cartesian blend (L1200)
        axis::GroupPosition cur{};
        rig.group.read_cartesian(axis::CoordSystem::mcs, axis::PositionSource::command, cur);
        cur.value[5] += 0.3;
        axis::GroupCommand rot = command_for(6, cur.value.data());
        rot.coord_system = axis::CoordSystem::mcs;
        rot.interpolation_space = axis::InterpolationSpace::cartesian;
        if(!rig.group.submit_linear(rot)) return fail("cb-extra: rot");
        rig.group.cycle();
        if(rig.group.submit_linear(b_rej)) return fail("cb-extra: blend on angle_driven L1200");
        if(settle(rig.group) != 0) return fail("cb-extra: rot settle");

        // Cartesian window: extend while riding LAST piece (tail_index == piece_index_ -> L138-144)
        // AND backward pass tightening (short slow final leg -> L811, L816)
        TriRig trig;
        FaultableTransKin tk;
        trig.group.set_kinematics(&tk, 0.0);
        auto mt = [](double x, double y, double v, bool blend) {
            const double p[3] = {x, y, 0.0};
            axis::GroupCommand c = command_for(3, p);
            c.coord_system = axis::CoordSystem::mcs;
            c.interpolation_space = axis::InterpolationSpace::cartesian;
            c.velocity = v; c.acceleration = 0.004; c.deceleration = 0.004; c.jerk = 0.004;
            if(blend) {
                c.buffer_mode = axis::BufferMode::blending_high;
                c.transition_mode = axis::TransitionMode::max_corner_deviation;
                c.transition_parameter = 0.04;
            }
            return c;
        };
        if(!trig.group.submit_linear(mt(0.3, 0.0, 0.02, false))) return fail("cw-tail: l0");
        trig.group.cycle();
        if(!trig.group.submit_linear(mt(0.3, 0.8, 0.02, true))) return fail("cw-tail: l1");
        // Advance until clearly past corner (x >= 0.2999 and y > 0.2 -> riding tail piece index 2!)
        bool on_tail = false;
        for(int t = 0; t < 500; ++t) {
            trig.group.cycle();
            if(trig.position(0) > 0.299 && trig.position(1) > 0.2) {
                on_tail = true;
                break;
            }
        }
        if(!on_tail) return fail("cw-tail: did not reach tail piece");
        // Extend while on tail with a short slow leg -> hits L138-144 AND backward tightening L811/L816!
        if(!trig.group.submit_linear(mt(0.36, 0.8, 0.004, true))) {
            return fail("cw-tail: extend on tail");
        }
        if(settle(trig.group) != 0) return fail("cw-tail: settle");

        // Joint window active rejects both submit_cartesian_window (L18) and submit_cartesian_blend (L1201),
        // plus active joint-linear rejects submit_cartesian_blend (L1197), and !queue_.empty() (L1201),
        // plus transition_velocity >= cap (L230 false, L373 false, L1350 false) and asymmetric decel (L1345).
        {
            TriRig jrig;
            FaultableTransKin jk;
            jrig.group.set_kinematics(&jk, 0.0);
            const double j0[3] = {0.5, 0.0, 0.0};
            const double j1[3] = {0.5, 0.5, 0.0};
            const double j2[3] = {1.0, 0.5, 0.0};
            if(!jrig.group.submit_linear(command_for(3, j0))) return fail("cw-jw: j0");
            jrig.group.cycle();
            axis::GroupCommand jb = command_for(3, j1);
            jb.buffer_mode = axis::BufferMode::blending_high;
            jb.transition_mode = axis::TransitionMode::max_corner_deviation;
            jb.transition_parameter = 0.05;
            if(!jrig.group.submit_linear(jb)) return fail("cw-jw: j1");
            axis::GroupCommand cb = command_for(3, j2);
            cb.coord_system = axis::CoordSystem::mcs;
            cb.interpolation_space = axis::InterpolationSpace::cartesian;
            cb.buffer_mode = axis::BufferMode::blending_high;
            cb.transition_mode = axis::TransitionMode::max_corner_deviation;
            cb.transition_parameter = 0.05;
            if(jrig.group.submit_linear(cb)) return fail("cw-jw: cart window during joint window L18");
            if(settle(jrig.group) != 0) return fail("cw-jw: settle");

            // Collinear passthrough with transition_velocity == velocity (L373 false)
            // and corner with transition_velocity == velocity > corner_cap (L230 false)
            if(!jrig.group.submit_linear(mt(1.0, 0.0, 0.05, false))) return fail("cw-tv: l0");
            jrig.group.cycle();
            axis::GroupCommand pcmd = mt(1.5, 0.0, 0.05, true);
            pcmd.transition_velocity = 0.05; // L373 false
            if(!jrig.group.submit_linear(pcmd)) return fail("cw-tv: pass");
            axis::GroupCommand ccmd = mt(1.5, 0.5, 0.05, true);
            ccmd.transition_velocity = 0.05; // > corner_cap -> L230 false
            if(!jrig.group.submit_linear(ccmd)) return fail("cw-tv: corner");
            if(settle(jrig.group) != 0) return fail("cw-tv: settle");
        }

        // Pose single-chain blend guards: active joint-linear (L1197), joint_window (L1201),
        // !queue_.empty() (L1201), asymmetric decel (L1345), transition_velocity >= fused.velocity (L1350 false)
        {
            PoseRig prig;
            FaultablePoseKin ppk;
            prig.group.set_pose_kinematics(&ppk, 0.0, 10.0);
            const double p0[6] = {0.5, 0.0, 0.0, 0.0, 0.0, 0.0};
            const double p1[6] = {0.5, 0.5, 0.0, 0.0, 0.0, 0.0};
            const double p2[6] = {1.0, 0.5, 0.0, 0.0, 0.0, 0.0};
            if(!prig.group.submit_linear(command_for(6, p0))) return fail("cb-g: j0");
            prig.group.cycle();
            axis::GroupCommand cb = command_for(6, p1);
            cb.coord_system = axis::CoordSystem::mcs;
            cb.interpolation_space = axis::InterpolationSpace::cartesian;
            cb.buffer_mode = axis::BufferMode::blending_high;
            cb.transition_mode = axis::TransitionMode::max_corner_deviation;
            cb.transition_parameter = 0.05;
            if(prig.group.submit_linear(cb)) return fail("cb-g: joint-linear reject L1197");
            axis::GroupCommand jb = command_for(6, p1);
            jb.buffer_mode = axis::BufferMode::blending_high;
            jb.transition_mode = axis::TransitionMode::max_corner_deviation;
            jb.transition_parameter = 0.05;
            if(!prig.group.submit_linear(jb)) return fail("cb-g: j1");
            if(prig.group.submit_linear(cb)) return fail("cb-g: joint_window reject L1201");
            if(settle(prig.group) != 0) return fail("cb-g: settle 1");

            // Active cartesian linear with non-empty queue (L1201)
            axis::GroupCommand cl = command_for(6, p0);
            cl.coord_system = axis::CoordSystem::mcs;
            cl.interpolation_space = axis::InterpolationSpace::cartesian;
            cl.velocity = 0.02; cl.acceleration = 0.004; cl.deceleration = 0.002; cl.jerk = 0.004;
            if(!prig.group.submit_linear(cl)) return fail("cb-g: cl0");
            axis::GroupCommand cbuf = command_for(6, p1);
            cbuf.coord_system = axis::CoordSystem::mcs;
            cbuf.interpolation_space = axis::InterpolationSpace::cartesian;
            cbuf.buffer_mode = axis::BufferMode::buffered;
            if(!prig.group.submit_linear(cbuf)) return fail("cb-g: cbuf");
            if(prig.group.submit_linear(cb)) return fail("cb-g: non-empty queue L1201");
            if(settle(prig.group) != 0) return fail("cb-g: settle 2");

            // Asymmetric decel (command.deceleration < active_command_.deceleration -> L1345)
            // and transition_velocity >= fused.velocity (L1350 false)
            cl.target.value[0] = 0.5; cl.target.value[1] = 0.0;
            cl.deceleration = 0.004;
            if(!prig.group.submit_linear(cl)) return fail("cb-g: asym0");
            prig.group.cycle();
            axis::GroupCommand cb2 = command_for(6, p2);
            cb2.coord_system = axis::CoordSystem::mcs;
            cb2.interpolation_space = axis::InterpolationSpace::cartesian;
            cb2.buffer_mode = axis::BufferMode::blending_high;
            cb2.transition_mode = axis::TransitionMode::max_corner_deviation;
            cb2.transition_parameter = 0.05;
            cb2.velocity = 0.02; cb2.acceleration = 0.004; cb2.deceleration = 0.002; cb2.jerk = 0.004;
            cb2.transition_velocity = 0.02; // >= fused.velocity -> L1350 false
            if(!prig.group.submit_linear(cb2) || settle(prig.group) != 0) {
                return fail("cb-g: asym decel L1345/L1350");
            }
        }
    }

    // Uncertified differential: short rest-start replay fallback (L2078 true) & long fail-closed (L2089)
    {
        TriRig rig;
        const double scale[3] = {1.0, 1.0, 1.0};
        const double offset[3] = {0.0, 0.0, 0.0};
        kin::CartesianGantry gantry(3, scale, offset);
        UncertifiedGantryDiff udiff;
        rig.group.set_kinematics(&gantry);
        rig.group.set_translation_path_differential(&udiff);
        rig.group.set_cartesian_takeover_tcp_tube_limit(1.0e-7);

        const double p1[3] = {1.0, 0.0, 0.0};
        axis::GroupCommand c1 = command_for(3, p1);
        c1.coord_system = axis::CoordSystem::mcs;
        c1.interpolation_space = axis::InterpolationSpace::cartesian;
        c1.velocity = 0.02; c1.acceleration = 0.002; c1.deceleration = 0.002; c1.jerk = 0.002;
        if(!rig.group.submit_linear(c1)) return fail("ctake-u: c1");
        for(int k = 0; k < 20; ++k) rig.group.cycle();
        // Long uncertified target (> MaxReplayCycles) fails closed (L2089)
        const double p_long[3] = {0.4, 200.0, 0.0};
        axis::GroupCommand c_long = command_for(3, p_long);
        c_long.coord_system = axis::CoordSystem::mcs;
        c_long.interpolation_space = axis::InterpolationSpace::cartesian;
        c_long.buffer_mode = axis::BufferMode::aborting;
        c_long.velocity = 0.02; c_long.acceleration = 0.002; c_long.deceleration = 0.002; c_long.jerk = 0.002;
        if(rig.group.submit_linear(c_long)) return fail("ctake-u: long fail-closed L2089");
        // Short uncertified target passes verify_rest_start_replay (L2078 true)
        const double p_short[3] = {0.4, 0.4, 0.0};
        axis::GroupCommand c_short = command_for(3, p_short);
        c_short.coord_system = axis::CoordSystem::mcs;
        c_short.interpolation_space = axis::InterpolationSpace::cartesian;
        c_short.buffer_mode = axis::BufferMode::aborting;
        c_short.velocity = 0.02; c_short.acceleration = 0.002; c_short.deceleration = 0.002; c_short.jerk = 0.002;
        if(!rig.group.submit_linear(c_short) || rig.group.cartesian_connector_active()) {
            return fail("ctake-u: short rest replay L2078");
        }
        if(settle(rig.group) != 0) return fail("ctake-u: settle");
    }

    return 0;
}

} // namespace

int main()
{
    int failures = 0;
    failures += check_scara_linearity();
    failures += check_pose_geodesic();
    failures += check_cartesian_blend();
    failures += check_cartesian_window();
    failures += check_cartesian_window_boundaries();
    failures += check_pose_cartesian_blend();
    failures += check_pose_cartesian_blend_boundaries();
    failures += check_scara_cartesian_arc();
    failures += check_buffered_scara_cartesian_arc();
    failures += check_pose_cartesian_arc();
    failures += check_cartesian_arc_rejections();
    failures += check_wrist_singularity_pass();
    failures += check_mid_segment_fault();
    failures += check_takeover_continuity();
    failures += check_rejections();
    failures += check_verify_profile_monotonic_branches();
    failures += check_cartesian_window_and_blend_coverage();
    failures += check_prepare_linear_circular_and_takeover_coverage();
    if(failures == 0) {
        std::printf("cartesian tests passed\n");
    }
    return failures;
}
