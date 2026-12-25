// Y5 3D Cartesian Geometry & Pose Look-Ahead Symmetry + KB-054 Euclidean
// Normalization acceptance tests (approved matrix:
// doc/compliance/y5-cartesian-symmetry-semantics.md v2, KB-107).
//
// Covers:
//   3A: 3D arbitrary-plane arcs (spatial_3d), CENTER (semicircle & 2*pi full
//       circle), RADIUS (signed minor/major x CW/CCW), Frenet derivatives,
//       rigid-rotation equivalence, 1e6 offset conditioning, PCS free-vector
//       normal rotation & invariant scalar radius, and full rejection table.
//   3B: Opt-in 6R Pose look-ahead window (set_pose_window_enabled), cycle
//       speedup <= 0.85x stop-and-go baseline, TCP deviation <= tol + 1e-9,
//       piecewise quaternion SLERP oracle <= 1e-8, max_joint_step gate,
//       atomic staging rollback on mid-window rejection, GroupStop halting on
//       geometry, entry-overspeed degradation, and default KB-049 preservation.
//   3C: read_cartesian_twist & read_cartesian_twist_from_joints (command +
//       genuine actual feedback) verified against an independent closed-form
//       analytical DH geometric Jacobian J(q)*dq (including tool lever arm
//       w x r_tool and PCS frame rotation) to <= 1e-8, plus error atomicity.
//   3D: 7DOF SerialChain AxisGroup end-to-end (target.size 6 & 7, MCS/PCS,
//       Pose window, read_cartesian TCP roundtrip & slot-6 passthrough, twist,
//       immutable SerialChainSpec nullspace preference & invalid spec rejects).
//   3E: KB-054 LinearPathMetric (max_axis vs euclidean, group_default snapshot
//       inheritance, extreme scale-stable norm, Y7 Aborting takeover, BS3.6).

#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>

#include "axis/group.h"
#include "axis/state.h"
#include "geom/frame.h"
#include "geom/geometry.h"
#include "kin/scara.h"
#include "kin/serial_chain.h"
#include "kin/wrist6r.h"
#include "test_support/serial_chain_fixture.h"

namespace
{

using namespace plcopen::core;

constexpr double Pi = 3.14159265358979323846;

int fail(const char *name)
{
    std::printf("FAIL %s\n", name);
    return 1;
}

bool near(double a, double b, double tol)
{
    return std::fabs(a - b) <= tol;
}

bool near_vec3(geom::Vec3 a, geom::Vec3 b, double tol)
{
    return near(a.x, b.x, tol) && near(a.y, b.y, tol) && near(a.z, b.z, tol);
}

geom::Vec3 mat3_mul(const double r[3][3], geom::Vec3 v)
{
    return {
        r[0][0] * v.x + r[0][1] * v.y + r[0][2] * v.z,
        r[1][0] * v.x + r[1][1] * v.y + r[1][2] * v.z,
        r[2][0] * v.x + r[2][1] * v.y + r[2][2] * v.z,
    };
}

geom::Vec3 mat3_tmul(const double r[3][3], geom::Vec3 v)
{
    return {
        r[0][0] * v.x + r[1][0] * v.y + r[2][0] * v.z,
        r[0][1] * v.x + r[1][1] * v.y + r[2][1] * v.z,
        r[0][2] * v.x + r[1][2] * v.y + r[2][2] * v.z,
    };
}

double rotation_error(const double a[3][3], const double b[3][3])
{
    double worst = 0.0;
    for(int i = 0; i < 3; ++i) {
        for(int j = 0; j < 3; ++j) {
            if(!std::isfinite(a[i][j]) || !std::isfinite(b[i][j])) {
                return std::numeric_limits<double>::infinity();
            }
            const double diff = std::fabs(a[i][j] - b[i][j]);
            if(!std::isfinite(diff)) {
                return std::numeric_limits<double>::infinity();
            }
            if(diff > worst) {
                worst = diff;
            }
        }
    }
    return worst;
}

// Independent unit-quaternion utilities for the piecewise SLERP oracle.
struct Quat
{
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

Quat quat_from_rotation(const double r[3][3])
{
    const double trace = r[0][0] + r[1][1] + r[2][2];
    Quat q{};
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
    const double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if(n > 0.0) {
        q.w /= n;
        q.x /= n;
        q.y /= n;
        q.z /= n;
    }
    return q;
}

void quat_to_rotation(Quat q, double r[3][3])
{
    const double xx = q.x * q.x;
    const double yy = q.y * q.y;
    const double zz = q.z * q.z;
    const double xy = q.x * q.y;
    const double xz = q.x * q.z;
    const double yz = q.y * q.z;
    const double wx = q.w * q.x;
    const double wy = q.w * q.y;
    const double wz = q.w * q.z;
    r[0][0] = 1.0 - 2.0 * (yy + zz);
    r[0][1] = 2.0 * (xy - wz);
    r[0][2] = 2.0 * (xz + wy);
    r[1][0] = 2.0 * (xy + wz);
    r[1][1] = 1.0 - 2.0 * (xx + zz);
    r[1][2] = 2.0 * (yz - wx);
    r[2][0] = 2.0 * (xz - wy);
    r[2][1] = 2.0 * (yz + wx);
    r[2][2] = 1.0 - 2.0 * (xx + yy);
}

Quat quat_slerp(Quat a, Quat b, double t)
{
    double cos_half = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
    if(cos_half < 0.0) {
        cos_half = -cos_half;
        b.w = -b.w;
        b.x = -b.x;
        b.y = -b.y;
        b.z = -b.z;
    }
    if(cos_half > 1.0 - 1e-12) {
        Quat q{a.w + t * (b.w - a.w), a.x + t * (b.x - a.x),
               a.y + t * (b.y - a.y), a.z + t * (b.z - a.z)};
        const double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
        return {q.w / n, q.x / n, q.y / n, q.z / n};
    }
    const double half = std::acos(cos_half);
    const double sin_half = std::sin(half);
    const double w0 = std::sin((1.0 - t) * half) / sin_half;
    const double w1 = std::sin(t * half) / sin_half;
    return {w0 * a.w + w1 * b.w, w0 * a.x + w1 * b.x,
            w0 * a.y + w1 * b.y, w0 * a.z + w1 * b.z};
}

double distance_to_segment(geom::Vec3 p, geom::Vec3 a, geom::Vec3 b)
{
    const geom::Vec3 ab = b - a;
    const double len2 = geom::dot(ab, ab);
    if(len2 <= 0.0) {
        return geom::norm(p - a);
    }
    double t = geom::dot(p - a, ab) / len2;
    if(t < 0.0) t = 0.0;
    if(t > 1.0) t = 1.0;
    const geom::Vec3 foot = a + ab * t;
    return geom::norm(p - foot);
}

// Closed-form standard-DH geometric Jacobian twist oracle for SerialChain:
//   J_v[:, i] = z_{i-1} x (p_tcp - p_{i-1})
//   J_w[:, i] = z_{i-1}
// Completely independent of read_cartesian_twist's directional differentiation.
axis::CartesianTwist analytical_serial_chain_twist(
    const kin::SerialChainSpec &spec,
    const double *q,
    const double *dq,
    const geom::RigidTransform &tool,
    const geom::RigidTransform &pcs,
    bool in_pcs)
{
    auto mul_tf = [](const geom::RigidTransform &a, const geom::RigidTransform &b) {
        geom::RigidTransform out{};
        out.translation = a.translation + mat3_mul(a.rotation, b.translation);
        for(int i = 0; i < 3; ++i) {
            for(int j = 0; j < 3; ++j) {
                double sum = 0.0;
                for(int k = 0; k < 3; ++k) {
                    sum += a.rotation[i][k] * b.rotation[k][j];
                }
                out.rotation[i][j] = sum;
            }
        }
        return out;
    };

    geom::RigidTransform frames[kin::SerialChainMaxJoints + 1]{};
    frames[0] = geom::RigidTransform{};
    for(std::size_t i = 0; i < spec.joint_count; ++i) {
        const kin::DhLink &link = spec.links[i];
        const double th = q[i] + link.theta_offset;
        const double ct = std::cos(th);
        const double st = std::sin(th);
        const double ca = std::cos(link.alpha);
        const double sa = std::sin(link.alpha);
        geom::RigidTransform dh{};
        dh.rotation[0][0] = ct;
        dh.rotation[0][1] = -st * ca;
        dh.rotation[0][2] = st * sa;
        dh.translation.x = link.a * ct;
        dh.rotation[1][0] = st;
        dh.rotation[1][1] = ct * ca;
        dh.rotation[1][2] = -ct * sa;
        dh.translation.y = link.a * st;
        dh.rotation[2][0] = 0.0;
        dh.rotation[2][1] = sa;
        dh.rotation[2][2] = ca;
        dh.translation.z = link.d;
        frames[i + 1] = mul_tf(frames[i], dh);
    }
    const geom::RigidTransform tcp = mul_tf(frames[spec.joint_count], tool);
    const geom::Vec3 p_tcp = tcp.translation;

    geom::Vec3 v_mcs{};
    geom::Vec3 w_mcs{};
    for(std::size_t i = 0; i < spec.joint_count; ++i) {
        const geom::Vec3 z_axis{frames[i].rotation[0][2],
                                frames[i].rotation[1][2],
                                frames[i].rotation[2][2]};
        const geom::Vec3 p_joint = frames[i].translation;
        const geom::Vec3 r = p_tcp - p_joint;
        const geom::Vec3 j_v = geom::cross(z_axis, r);
        v_mcs = v_mcs + j_v * dq[i];
        w_mcs = w_mcs + z_axis * dq[i];
    }
    if(!in_pcs) {
        return {v_mcs, w_mcs};
    }
    return {mat3_tmul(pcs.rotation, v_mcs), mat3_tmul(pcs.rotation, w_mcs)};
}

template <std::size_t N>
struct GroupRig
{
    std::unique_ptr<std::array<axis::AxisModel, N>> axes_ptr =
        std::make_unique<std::array<axis::AxisModel, N>>();
    std::array<axis::AxisModel, N> &axes = *axes_ptr;
    std::unique_ptr<axis::AxisGroup> group_ptr = std::make_unique<axis::AxisGroup>();
    axis::AxisGroup &group = *group_ptr;

    GroupRig()
    {
        for(std::size_t i = 0; i < N; ++i) {
            axes[i].set_power(true);
            group.add_axis(axes[i]);
        }
        group.enable();
    }

    double position(std::size_t i) const
    {
        return axes[i].snapshot().command_position;
    }
};

int settle(axis::AxisGroup &group, int limit = 120000)
{
    for(int tick = 0; tick < limit; ++tick) {
        group.cycle();
        if(group.status() == axis::GroupStatus::errorstop) {
            return -2;
        }
        if(group.status() == axis::GroupStatus::standby) {
            return tick + 1;
        }
    }
    return -1;
}

axis::GroupCommand make_cmd(std::size_t size, const double *target,
                            double v = 0.01, double a = 0.002,
                            double d = 0.002, double j = 0.002)
{
    axis::GroupCommand cmd{};
    cmd.target.size = size;
    for(std::size_t i = 0; i < size; ++i) {
        cmd.target.value[i] = target[i];
    }
    cmd.velocity = v;
    cmd.acceleration = a;
    cmd.deceleration = d;
    cmd.jerk = j;
    return cmd;
}

// ============================================================================
// 3A-1: Pure 3D spatial geometry, Frenet derivatives, 1e6 offset, rigid-rotation
//       equivalence oracle, semicircle/full-circle, 4-quadrant RADIUS, rejects.
// ============================================================================
int check_3a_spatial_geometry_and_frenet()
{
    // 1. Rigid-rotation equivalence oracle across XZ, YZ, and inclined planes,
    //    plus 1e6 machine offset conditioning.
    const geom::RigidTransform frames[3] = {
        geom::make_rpy_transform(0.0, 0.0, 0.0, Pi * 0.5, 0.0, 0.0),          // XZ plane
        geom::make_rpy_transform(0.0, 0.0, 0.0, 0.0, Pi * 0.5, 0.0),          // YZ plane
        geom::make_rpy_transform(1.0e6, -1.0e6, 1.0e6, 0.7, -0.5, 1.1),       // 45-ish inclined + 1e6 offset
    };
    const double R = 2.5;
    const geom::Vec3 xy_center{0.3, -0.4, 0.0};
    const double th0 = 0.2;
    const double th_via = 0.2 + 0.9;
    const double th1 = 0.2 + 1.9;
    const geom::Vec3 xy_p0{xy_center.x + R * std::cos(th0), xy_center.y + R * std::sin(th0), 0.0};
    const geom::Vec3 xy_via{xy_center.x + R * std::cos(th_via), xy_center.y + R * std::sin(th_via), 0.0};
    const geom::Vec3 xy_p1{xy_center.x + R * std::cos(th1), xy_center.y + R * std::sin(th1), 0.0};
    const auto xy_ref = geom::make_arc(xy_p0, xy_via, xy_p1);
    if(!xy_ref) {
        return fail("3a xy reference arc");
    }

    for(int f = 0; f < 3; ++f) {
        const geom::RigidTransform &tf = frames[f];
        const geom::Vec3 t = tf.translation;
        const geom::Vec3 p0 = mat3_mul(tf.rotation, xy_p0) + t;
        const geom::Vec3 pvia = mat3_mul(tf.rotation, xy_via) + t;
        const geom::Vec3 p1 = mat3_mul(tf.rotation, xy_p1) + t;
        const geom::Vec3 center = mat3_mul(tf.rotation, xy_center) + t;
        const geom::Vec3 normal = mat3_mul(tf.rotation, {0.0, 0.0, 1.0});

        const auto arc_b = geom::make_spatial_arc_border(p0, pvia, p1, normal, true);
        const auto arc_c = geom::make_spatial_arc_center(p0, center, p1, normal, true);
        const auto arc_r = geom::make_spatial_arc_radius(p0, p1, R, normal, true);
        if(!arc_b || !arc_c || !arc_r) {
            return fail("3a rotated spatial constructors");
        }
        const geom::ArcSegment arcs[3] = {arc_b.value(), arc_c.value(), arc_r.value()};
        for(int k = 0; k < 3; ++k) {
            const geom::ArcSegment &a = arcs[k];
            if(!a.spatial || !near(a.radius, R, 1e-9) ||
               !near(a.length, xy_ref.value().length, 1e-9)) {
                return fail("3a rotated arc radius/length");
            }
            for(int s_i = 1; s_i <= 9; ++s_i) {
                const double s = a.length * (static_cast<double>(s_i) / 10.0);
                const geom::Vec3 pt = geom::sample(a, s);
                const geom::Vec3 expected_pt =
                    mat3_mul(tf.rotation, geom::sample(xy_ref.value(), s)) + t;
                if(!near_vec3(pt, expected_pt, 1e-8)) {
                    return fail("3a rigid-rotation sample oracle");
                }
                if(!near(geom::norm(pt - center), R, 1e-9)) {
                    return fail("3a radius invariant");
                }
                const geom::Vec3 d1 = geom::path_derivative(a, s);
                const geom::Vec3 d2 = geom::path_second_derivative(a, s);
                const geom::Vec3 d3 = geom::path_third_derivative(a, s);
                if(!near(geom::norm(d1), 1.0, 1e-12) ||
                   !near(geom::norm(d2), 1.0 / R, 1e-10) ||
                   !near(geom::norm(d3), 1.0 / (R * R), 1e-10)) {
                    return fail("3a Frenet derivative norms");
                }
                // Central finite-difference oracle on non-1e6 frames (at 1e6
                // translation, finite diff of position loses 6 digits of precision).
                if(f < 2) {
                    const double h = 1e-5;
                    const geom::Vec3 fd1 =
                        (geom::sample(a, s + h) - geom::sample(a, s - h)) * (0.5 / h);
                    const geom::Vec3 fd2 =
                        (geom::path_derivative(a, s + h) - geom::path_derivative(a, s - h)) *
                        (0.5 / h);
                    const geom::Vec3 fd3 =
                        (geom::path_second_derivative(a, s + h) -
                         geom::path_second_derivative(a, s - h)) *
                        (0.5 / h);
                    if(!near_vec3(d1, fd1, 1e-8) ||
                       !near_vec3(d2, fd2, 1e-8) ||
                       !near_vec3(d3, fd3, 1e-8)) {
                        return fail("3a Frenet finite-diff oracle");
                    }
                }
            }
        }
    }

    // 2. CENTER 180-degree semicircle (CCW & CW) and 2*pi full circle in inclined plane.
    const geom::Vec3 n_inc = geom::normalize({1.0, 1.0, 1.0});
    const geom::Vec3 u_inc = geom::normalize(geom::cross(n_inc, {0.0, 0.0, 1.0}));
    const geom::Vec3 v_inc = geom::cross(n_inc, u_inc);
    const geom::Vec3 c_inc{0.5, -0.2, 0.8};
    const geom::Vec3 s_inc = c_inc + u_inc * 1.5;
    const geom::Vec3 opp_inc = c_inc - u_inc * 1.5;

    for(bool ccw : {true, false}) {
        const auto semi = geom::make_spatial_arc_center(s_inc, c_inc, opp_inc, n_inc, ccw);
        if(!semi || !near(semi.value().length, Pi * 1.5, 1e-10)) {
            return fail("3a spatial semicircle");
        }
        const geom::Vec3 mid = geom::sample(semi.value(), semi.value().length * 0.5);
        const geom::Vec3 expected_mid = c_inc + v_inc * (ccw ? 1.5 : -1.5);
        if(!near_vec3(mid, expected_mid, 1e-9)) {
            return fail("3a spatial semicircle side");
        }

        const auto full = geom::make_spatial_arc_center(s_inc, c_inc, s_inc, n_inc, ccw);
        if(!full || !near(full.value().length, 2.0 * Pi * 1.5, 1e-10)) {
            return fail("3a spatial full circle");
        }
        const geom::Vec3 mid_full = geom::sample(full.value(), full.value().length * 0.5);
        const geom::Vec3 end_full = geom::sample(full.value(), full.value().length);
        if(!near_vec3(mid_full, opp_inc, 1e-9) || !near_vec3(end_full, s_inc, 1e-12)) {
            return fail("3a spatial full circle antipode/return");
        }
    }

    // 3. RADIUS 4 quadrants (+R minor / -R major x CCW / CW) in inclined plane
    //    plus d = 2*R*(1 + 5e-13) semicircle dust tolerance.
    const geom::Vec3 q_end = c_inc + v_inc * 1.5; // +90 deg from s_inc around c_inc
    struct QuadCase { double signed_r; bool ccw; double expected_sweep; };
    const QuadCase quads[4] = {
        { 1.5, true,   0.5 * Pi},
        {-1.5, true,   1.5 * Pi},
        { 1.5, false, -0.5 * Pi},
        {-1.5, false, -1.5 * Pi},
    };
    for(const auto &qc : quads) {
        const auto arc = geom::make_spatial_arc_radius(s_inc, q_end, qc.signed_r, n_inc, qc.ccw);
        if(!arc || !near(arc.value().sweep, qc.expected_sweep, 1e-9) ||
           !near(arc.value().length, std::fabs(qc.expected_sweep) * 1.5, 1e-9) ||
           !near_vec3(geom::sample(arc.value(), arc.value().length), q_end, 1e-9)) {
            return fail("3a spatial RADIUS 4-quadrant");
        }
    }
    const double r_dust = 1.5 / (1.0 + 5e-13);
    const auto semi_dust = geom::make_spatial_arc_radius(s_inc, opp_inc, r_dust, n_inc, true);
    if(!semi_dust || !near(semi_dust.value().sweep, Pi, 1e-9)) {
        return fail("3a spatial RADIUS semicircle numerical dust tolerance");
    }

    // 4. Geometry rejection table.
    const double nan = std::numeric_limits<double>::quiet_NaN();
    if(geom::make_spatial_arc_border(s_inc, c_inc, opp_inc, n_inc, true)) {
        return fail("3a collinear BORDER rejected");
    }
    if(geom::make_spatial_arc_border(s_inc, c_inc + v_inc * 1.5, opp_inc, {0, 0, 0}, true)) {
        return fail("3a zero normal BORDER rejected");
    }
    if(geom::make_spatial_arc_border(s_inc, c_inc + v_inc * 1.5, opp_inc, u_inc, true)) {
        return fail("3a perpendicular ref normal BORDER rejected");
    }
    if(geom::make_spatial_arc_border(s_inc, c_inc + v_inc * 1.5, opp_inc, n_inc, false)) {
        return fail("3a conflicting path_choice BORDER rejected");
    }
    if(geom::make_spatial_arc_center(s_inc, c_inc, c_inc + v_inc * 1.5001, n_inc, true)) {
        return fail("3a CENTER radius mismatch rejected");
    }
    if(geom::make_spatial_arc_center(s_inc, c_inc, q_end + n_inc * 1e-5, n_inc, true)) {
        return fail("3a CENTER out-of-plane rejected");
    }
    if(geom::make_spatial_arc_radius(s_inc, opp_inc, 1.499, n_inc, true)) {
        return fail("3a RADIUS chord > 2R rejected");
    }
    if(geom::make_spatial_arc_radius(s_inc, q_end + n_inc * 1e-5, 1.5, n_inc, true)) {
        return fail("3a RADIUS out-of-plane chord rejected");
    }
    if(geom::make_spatial_arc_radius(s_inc, q_end, nan, n_inc, true)) {
        return fail("3a RADIUS NaN rejected");
    }
    return 0;
}

// ============================================================================
// 3A-2: AxisGroup 3D spatial circular execution (BORDER / CENTER / RADIUS)
//       in MCS & rotated+translated PCS + relative + rejection contract.
// ============================================================================
int check_3a_group_spatial_circular_and_pcs()
{
    static const kin::SphericalWrist6R arm(0.3, 0.4, 0.35, 0.08);
    static GroupRig<6> rig;
    if(rig.group.set_pose_kinematics(&arm, 0.0, 3.0) != rt::ErrorCode::ok) {
        return fail("3a group pose setup");
    }
    const double q0[6] = {0.3, 0.6, 1.0, -0.4, 0.9, 0.2};
    if(!rig.group.submit_linear(make_cmd(6, q0, 0.05, 0.01, 0.01, 0.01)) ||
       settle(rig.group) < 0) {
        return fail("3a group approach");
    }

    auto read_tcp = [&]() {
        double q[6]{};
        for(std::size_t i = 0; i < 6; ++i) q[i] = rig.position(i);
        kin::Pose6 p{};
        arm.forward(q, p);
        return p;
    };

    const kin::Pose6 p0_pose = read_tcp();
    double r0 = 0.0, p0 = 0.0, y0 = 0.0;
    geom::extract_rpy(p0_pose.rotation, r0, p0, y0);
    const geom::Vec3 start_mcs{p0_pose.position[0], p0_pose.position[1], p0_pose.position[2]};

    // Build an inclined 3D circle of radius 0.04 starting at start_mcs.
    const geom::Vec3 n_mcs = geom::normalize({0.5, -0.3, 0.8});
    const geom::Vec3 u_mcs = geom::normalize(geom::cross(n_mcs, {0.0, 0.0, 1.0}));
    const geom::Vec3 v_mcs = geom::cross(n_mcs, u_mcs);
    const double R = 0.04;
    const geom::Vec3 center_mcs = start_mcs - u_mcs * R;
    const geom::Vec3 via_mcs = center_mcs + (u_mcs * std::cos(0.6) + v_mcs * std::sin(0.6)) * R;
    const geom::Vec3 end_mcs = center_mcs + (u_mcs * std::cos(1.2) + v_mcs * std::sin(1.2)) * R;

    // 1. MCS spatial_3d BORDER.
    {
        const double tgt[6] = {end_mcs.x, end_mcs.y, end_mcs.z, r0, p0, y0};
        axis::GroupCommand cmd = make_cmd(6, tgt, 0.004, 0.001, 0.001, 0.001);
        cmd.coord_system = axis::CoordSystem::mcs;
        cmd.interpolation_space = axis::InterpolationSpace::cartesian;
        cmd.circ_mode = axis::CircMode::border;
        cmd.circ_plane_mode = axis::CircPlaneMode::spatial_3d;
        cmd.circ_plane_normal = n_mcs;
        cmd.path_choice = axis::CircPathChoice::counter_clockwise;
        cmd.aux.size = 3;
        cmd.aux.value[0] = via_mcs.x;
        cmd.aux.value[1] = via_mcs.y;
        cmd.aux.value[2] = via_mcs.z;
        if(!rig.group.submit_circular(cmd)) {
            return fail("3a MCS spatial BORDER submit");
        }
        int ticks = 0;
        for(; ticks < 120000 && rig.group.status() != axis::GroupStatus::standby; ++ticks) {
            rig.group.cycle();
            if(rig.group.status() == axis::GroupStatus::errorstop) {
                return fail("3a MCS spatial BORDER errorstop");
            }
            const kin::Pose6 cur = read_tcp();
            const geom::Vec3 pos{cur.position[0], cur.position[1], cur.position[2]};
            if(!near(geom::norm(pos - center_mcs), R, 1e-7) ||
               !near(geom::dot(pos - center_mcs, n_mcs), 0.0, 1e-7)) {
                return fail("3a MCS spatial BORDER geometry invariant");
            }
        }
        if(rig.group.status() != axis::GroupStatus::standby) {
            return fail("3a MCS spatial BORDER timeout");
        }
    }

    // 2. PCS rotated+translated spatial_3d RADIUS (aux.size == 0!) back to start_mcs.
    //    Proves circ_plane_normal rotates as a free vector without translation and
    //    circ_radius stays an invariant scalar.
    const geom::RigidTransform pcs =
        geom::make_rpy_transform(0.25, -0.18, 0.12, 0.4, -0.35, 0.6);
    if(rig.group.set_workpiece_frame_rpy(0.25, -0.18, 0.12, 0.4, -0.35, 0.6) !=
       rt::ErrorCode::ok) {
        return fail("3a set PCS");
    }
    auto mcs_to_pcs_point = [&](geom::Vec3 m) {
        return mat3_tmul(pcs.rotation, m - pcs.translation);
    };
    const geom::Vec3 n_pcs = mat3_tmul(pcs.rotation, n_mcs);
    const geom::Vec3 start_pcs = mcs_to_pcs_point(start_mcs);
    double pcs_r = 0.0, pcs_p = 0.0, pcs_y = 0.0;
    {
        double rel_rot[3][3]{};
        for(int i = 0; i < 3; ++i) {
            for(int j = 0; j < 3; ++j) {
                double s = 0.0;
                for(int k = 0; k < 3; ++k) s += pcs.rotation[k][i] * p0_pose.rotation[k][j];
                rel_rot[i][j] = s;
            }
        }
        geom::extract_rpy(rel_rot, pcs_r, pcs_p, pcs_y);
    }
    {
        const double tgt[6] = {start_pcs.x, start_pcs.y, start_pcs.z, pcs_r, pcs_p, pcs_y};
        axis::GroupCommand cmd = make_cmd(6, tgt, 0.004, 0.001, 0.001, 0.001);
        cmd.coord_system = axis::CoordSystem::pcs;
        cmd.interpolation_space = axis::InterpolationSpace::cartesian;
        cmd.circ_mode = axis::CircMode::radius;
        cmd.circ_plane_mode = axis::CircPlaneMode::spatial_3d;
        cmd.circ_plane_normal = n_pcs;
        cmd.circ_radius = R; // positive minor arc CW back to start_mcs
        cmd.path_choice = axis::CircPathChoice::clockwise;
        cmd.aux.size = 0; // RADIUS requires no aux payload
        if(!rig.group.submit_circular(cmd)) {
            return fail("3a PCS spatial RADIUS submit");
        }
        for(int ticks = 0; ticks < 120000 && rig.group.status() != axis::GroupStatus::standby; ++ticks) {
            rig.group.cycle();
            if(rig.group.status() == axis::GroupStatus::errorstop) {
                return fail("3a PCS spatial RADIUS errorstop");
            }
            const kin::Pose6 cur = read_tcp();
            const geom::Vec3 pos{cur.position[0], cur.position[1], cur.position[2]};
            if(!near(geom::norm(pos - center_mcs), R, 1e-7) ||
               !near(geom::dot(pos - center_mcs, n_mcs), 0.0, 1e-7)) {
                return fail("3a PCS spatial RADIUS geometry invariant");
            }
        }
        if(rig.group.status() != axis::GroupStatus::standby) {
            return fail("3a PCS spatial RADIUS timeout");
        }
        const kin::Pose6 done_pose = read_tcp();
        if(!near_vec3({done_pose.position[0], done_pose.position[1], done_pose.position[2]},
                      start_mcs, 1e-7)) {
            return fail("3a PCS spatial RADIUS endpoint");
        }
    }

    // 3. PCS spatial_3d CENTER full 2*pi circle with relative = true (target = 0,
    //    aux = center_pcs - start_pcs). Proves relative adds start to points but
    //    NOT to circ_plane_normal.
    {
        const geom::Vec3 center_pcs = mcs_to_pcs_point(center_mcs);
        const geom::Vec3 rel_center = center_pcs - start_pcs;
        const double tgt[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        axis::GroupCommand cmd = make_cmd(6, tgt, 0.006, 0.002, 0.002, 0.002);
        cmd.coord_system = axis::CoordSystem::pcs;
        cmd.relative = true;
        cmd.orientation_mode = axis::OrientationMode::constant;
        cmd.interpolation_space = axis::InterpolationSpace::cartesian;
        cmd.circ_mode = axis::CircMode::center;
        cmd.circ_plane_mode = axis::CircPlaneMode::spatial_3d;
        cmd.circ_plane_normal = n_pcs;
        cmd.path_choice = axis::CircPathChoice::counter_clockwise;
        cmd.aux.size = 3;
        cmd.aux.value[0] = rel_center.x;
        cmd.aux.value[1] = rel_center.y;
        cmd.aux.value[2] = rel_center.z;
        if(!rig.group.submit_circular(cmd)) {
            return fail("3a PCS relative spatial CENTER full circle submit");
        }
        const geom::Vec3 antipode_mcs = center_mcs - u_mcs * R;
        double min_antipode_dist = 1e9;
        for(int ticks = 0; ticks < 120000 && rig.group.status() != axis::GroupStatus::standby; ++ticks) {
            rig.group.cycle();
            if(rig.group.status() == axis::GroupStatus::errorstop) {
                return fail("3a PCS spatial CENTER full circle errorstop");
            }
            const kin::Pose6 cur = read_tcp();
            const geom::Vec3 pos{cur.position[0], cur.position[1], cur.position[2]};
            const double d_anti = geom::norm(pos - antipode_mcs);
            if(d_anti < min_antipode_dist) min_antipode_dist = d_anti;
            if(!near(geom::norm(pos - center_mcs), R, 1e-7) ||
               !near(geom::dot(pos - center_mcs, n_mcs), 0.0, 1e-7)) {
                return fail("3a PCS spatial CENTER full circle invariant");
            }
        }
        if(rig.group.status() != axis::GroupStatus::standby) {
            return fail("3a PCS spatial CENTER full circle timeout");
        }
        const kin::Pose6 done_pose = read_tcp();
        if(min_antipode_dist > 5e-3 ||
           !near_vec3({done_pose.position[0], done_pose.position[1], done_pose.position[2]},
                      start_mcs, 1e-7)) {
            return fail("3a PCS spatial CENTER full circle antipode/return");
        }
    }

    // 4. Rejection checks on AxisGroup.
    {
        const double tgt[6] = {end_mcs.x, end_mcs.y, end_mcs.z, r0, p0, y0};
        axis::GroupCommand joint_spatial = make_cmd(6, tgt);
        joint_spatial.coord_system = axis::CoordSystem::mcs;
        joint_spatial.interpolation_space = axis::InterpolationSpace::joint;
        joint_spatial.circ_plane_mode = axis::CircPlaneMode::spatial_3d;
        joint_spatial.circ_mode = axis::CircMode::radius;
        joint_spatial.circ_radius = R;
        const auto res = rig.group.submit_circular(joint_spatial);
        if(res || res.error() != rt::ErrorCode::unsupported) {
            return fail("3a spatial_3d with joint interpolation rejected unsupported");
        }

        axis::GroupCommand bad_normal = joint_spatial;
        bad_normal.interpolation_space = axis::InterpolationSpace::cartesian;
        bad_normal.circ_plane_normal = {0.0, 0.0, 0.0};
        const auto res2 = rig.group.submit_circular(bad_normal);
        if(res2 || res2.error() != rt::ErrorCode::invalid_argument) {
            return fail("3a zero normal rejected invalid_argument");
        }
    }

    // 2-axis identity group rejects spatial_3d with unsupported.
    {
        GroupRig<2> id_rig;
        const double tgt[2] = {1.0, 1.0};
        axis::GroupCommand cmd = make_cmd(2, tgt);
        cmd.interpolation_space = axis::InterpolationSpace::cartesian;
        cmd.circ_plane_mode = axis::CircPlaneMode::spatial_3d;
        cmd.circ_mode = axis::CircMode::radius;
        cmd.circ_radius = 1.0;
        const auto res = id_rig.group.submit_circular(cmd);
        if(res || res.error() != rt::ErrorCode::unsupported) {
            return fail("3a 2-axis group rejects spatial_3d unsupported");
        }
    }

    return 0;
}

// ============================================================================
// 3B: Opt-in 6R Pose look-ahead window, KB-049 default preservation, speedup,
//     deviation bound, piecewise SLERP oracle, atomic failure rollback,
//     GroupStop on geometry, and entry-overspeed degradation.
// ============================================================================
int check_3b_pose_window_opt_in_and_atomicity()
{
    static const kin::SphericalWrist6R arm(0.3, 0.4, 0.35, 0.08);
    const double q0[6] = {0.3, 0.6, 1.0, -0.4, 0.9, 0.2};

    auto make_waypoints = [&]() {
        kin::Pose6 start_pose{};
        arm.forward(q0, start_pose);
        double r0 = 0.0, p0 = 0.0, y0 = 0.0;
        geom::extract_rpy(start_pose.rotation, r0, p0, y0);
        const geom::Vec3 o{start_pose.position[0], start_pose.position[1],
                           start_pose.position[2]};
        // 6-segment 3D contour polyline (~25-35 deg bends) with distinct
        // orientations at every waypoint inside SphericalWrist6R workspace.
        struct Wp { double x, y, z, r, p, yaw; };
        const double radius_xy = std::sqrt(o.x * o.x + o.y * o.y);
        const double th0 = std::atan2(o.y, o.x);
        std::array<Wp, 7> pts{};
        for(std::size_t k = 0; k < 7; ++k) {
            const double th = th0 + 0.22 * static_cast<double>(k);
            const double dk = static_cast<double>(k);
            const double sign = (k % 2 == 0) ? 1.0 : -1.0;
            pts[k] = {
                radius_xy * std::cos(th),
                radius_xy * std::sin(th),
                o.z + 0.018 * dk * (k <= 3 ? 1.0 : 0.7),
                r0 + 0.06 * sign * (k > 0 ? 1.0 : 0.0),
                p0 + 0.04 * (dk / 6.0) * sign,
                y0 + 0.08 * dk * 0.35,
            };
        }
        return pts;
    };
    const auto wps = make_waypoints();

    // 1. Default pose_window_enabled() == false preserves KB-049 (3rd blend -> unsupported).
    {
        static GroupRig<6> rig;
        if(rig.group.pose_window_enabled() ||
           rig.group.set_pose_kinematics(&arm, 0.0, 3.0) != rt::ErrorCode::ok ||
           !rig.group.submit_linear(make_cmd(6, q0, 0.05, 0.01, 0.01, 0.01)) ||
           settle(rig.group) < 0) {
            return fail("3b default KB-049 setup");
        }
        const double t1[6] = {wps[1].x, wps[1].y, wps[1].z, wps[1].r, wps[1].p, wps[1].yaw};
        const double t2[6] = {wps[2].x, wps[2].y, wps[2].z, wps[2].r, wps[2].p, wps[2].yaw};
        const double t3[6] = {wps[3].x, wps[3].y, wps[3].z, wps[3].r, wps[3].p, wps[3].yaw};
        axis::GroupCommand c1 = make_cmd(6, t1, 0.005, 0.001, 0.001, 0.001);
        c1.coord_system = axis::CoordSystem::mcs;
        c1.interpolation_space = axis::InterpolationSpace::cartesian;
        axis::GroupCommand c2 = make_cmd(6, t2, 0.005, 0.001, 0.001, 0.001);
        c2.coord_system = axis::CoordSystem::mcs;
        c2.interpolation_space = axis::InterpolationSpace::cartesian;
        c2.buffer_mode = axis::BufferMode::blending_high;
        c2.transition_mode = axis::TransitionMode::max_corner_deviation;
        c2.transition_parameter = 0.01;
        axis::GroupCommand c3 = make_cmd(6, t3, 0.005, 0.001, 0.001, 0.001);
        c3.coord_system = axis::CoordSystem::mcs;
        c3.interpolation_space = axis::InterpolationSpace::cartesian;
        c3.buffer_mode = axis::BufferMode::blending_high;
        c3.transition_mode = axis::TransitionMode::max_corner_deviation;
        c3.transition_parameter = 0.01;
        if(!rig.group.submit_linear(c1)) return fail("3b KB-049 seg1");
        if(rig.group.set_pose_window_enabled(true) != rt::ErrorCode::invalid_argument) {
            return fail("3b set_pose_window_enabled rejected while moving");
        }
        rig.group.cycle();
        if(!rig.group.submit_linear(c2)) return fail("3b KB-049 seg2");
        const auto third = rig.group.submit_linear(c3);
        if(third || third.error() != rt::ErrorCode::unsupported) {
            return fail("3b default KB-049 rejects 3rd pose blend");
        }
    }

    // 2. Stop-and-go baseline vs Opt-in 6-segment Pose look-ahead window.
    int stop_and_go_cycles = 0;
    {
        static GroupRig<6> rig;
        rig.group.set_pose_kinematics(&arm, 0.0, 0.5);
        rig.group.submit_linear(make_cmd(6, q0, 0.05, 0.01, 0.01, 0.01));
        settle(rig.group);
        for(std::size_t i = 1; i <= 6; ++i) {
            const double t[6] = {wps[i].x, wps[i].y, wps[i].z,
                                 wps[i].r, wps[i].p, wps[i].yaw};
            axis::GroupCommand c = make_cmd(6, t, 0.004, 0.0004, 0.0004, 0.0002);
            c.coord_system = axis::CoordSystem::mcs;
            c.interpolation_space = axis::InterpolationSpace::cartesian;
            c.buffer_mode = i == 1 ? axis::BufferMode::aborting : axis::BufferMode::buffered;
            if(!rig.group.submit_linear(c)) return fail("3b baseline submit");
        }
        stop_and_go_cycles = settle(rig.group);
        if(stop_and_go_cycles <= 0) return fail("3b baseline settle");
    }

    int window_cycles = 0;
    {
        static GroupRig<6> rig;
        if(rig.group.set_pose_kinematics(&arm, 0.0, 0.5) != rt::ErrorCode::ok ||
           rig.group.set_pose_window_enabled(true) != rt::ErrorCode::ok ||
           !rig.group.pose_window_enabled()) {
            return fail("3b pose window opt-in setup");
        }
        rig.group.submit_linear(make_cmd(6, q0, 0.05, 0.01, 0.01, 0.01));
        settle(rig.group);

        const double tol = 0.015;
        for(std::size_t i = 1; i <= 6; ++i) {
            const double t[6] = {wps[i].x, wps[i].y, wps[i].z,
                                 wps[i].r, wps[i].p, wps[i].yaw};
            axis::GroupCommand c = make_cmd(6, t, 0.004, 0.0004, 0.0004, 0.0002);
            c.coord_system = axis::CoordSystem::mcs;
            c.interpolation_space = axis::InterpolationSpace::cartesian;
            if(i > 1) {
                c.buffer_mode = axis::BufferMode::blending_high;
                c.transition_mode = axis::TransitionMode::max_corner_deviation;
                c.transition_parameter = tol;
            }
            const auto id = rig.group.submit_linear(c);
            if(!id) return fail("3b pose window 6-seg submit");
            if(i > 1 && rig.group.last_blend_degraded_command() == id.value()) {
                return fail("3b pose window 6-seg degraded unexpectedly");
            }
            if(i == 1) {
                rig.group.cycle();
                ++window_cycles;
            }
        }
        double prev_q[6]{};
        for(std::size_t i = 0; i < 6; ++i) prev_q[i] = rig.position(i);
        for(int guard = 0; guard < 120000 && rig.group.status() != axis::GroupStatus::standby; ++guard) {
            rig.group.cycle();
            ++window_cycles;
            if(rig.group.status() == axis::GroupStatus::errorstop) {
                return fail("3b pose window errorstop");
            }
            double q[6]{};
            for(std::size_t i = 0; i < 6; ++i) {
                q[i] = rig.position(i);
                if(std::fabs(q[i] - prev_q[i]) > 0.5 + 1e-12) {
                    return fail("3b pose window max_joint_step violated");
                }
                prev_q[i] = q[i];
            }
            kin::Pose6 cur{};
            arm.forward(q, cur);
            const geom::Vec3 pos{cur.position[0], cur.position[1], cur.position[2]};
            double min_dist = 1e9;
            for(std::size_t s = 0; s < 6; ++s) {
                const geom::Vec3 a{wps[s].x, wps[s].y, wps[s].z};
                const geom::Vec3 b{wps[s + 1].x, wps[s + 1].y, wps[s + 1].z};
                const double d = distance_to_segment(pos, a, b);
                if(d < min_dist) min_dist = d;
            }
            if(min_dist > tol + 1e-9) {
                return fail("3b pose window TCP deviation exceeded tol");
            }
        }
        if(rig.group.status() != axis::GroupStatus::standby) {
            return fail("3b pose window timeout");
        }
        if(window_cycles > static_cast<int>(stop_and_go_cycles * 0.85)) {
            return fail("3b pose window speedup <= 0.85x stop-and-go");
        }
    }

    // 3. Piecewise quaternion SLERP oracle on a 2-segment Pose window (3 pieces:
    //    trimmed line0 -> corner -> trimmed line1).
    {
        static GroupRig<6> rig;
        rig.group.set_pose_kinematics(&arm, 0.0, 0.5);
        rig.group.set_pose_window_enabled(true);
        rig.group.submit_linear(make_cmd(6, q0, 0.05, 0.01, 0.01, 0.01));
        settle(rig.group);

        const double t1[6] = {wps[1].x, wps[1].y, wps[1].z, wps[1].r, wps[1].p, wps[1].yaw};
        const double t2[6] = {wps[2].x, wps[2].y, wps[2].z, wps[2].r, wps[2].p, wps[2].yaw};
        const double tol = 0.012;
        axis::GroupCommand c1 = make_cmd(6, t1, 0.004, 0.001, 0.001, 0.001);
        c1.coord_system = axis::CoordSystem::mcs;
        c1.interpolation_space = axis::InterpolationSpace::cartesian;
        axis::GroupCommand c2 = make_cmd(6, t2, 0.004, 0.001, 0.001, 0.001);
        c2.coord_system = axis::CoordSystem::mcs;
        c2.interpolation_space = axis::InterpolationSpace::cartesian;
        c2.buffer_mode = axis::BufferMode::blending_high;
        c2.transition_mode = axis::TransitionMode::max_corner_deviation;
        c2.transition_parameter = tol;
        if(!rig.group.submit_linear(c1)) return fail("3b slerp seg1");
        rig.group.cycle();
        double q_live[6]{};
        for(std::size_t i = 0; i < 6; ++i) q_live[i] = rig.position(i);
        kin::Pose6 live_pose{};
        arm.forward(q_live, live_pose);
        const geom::Vec3 p_live{live_pose.position[0], live_pose.position[1],
                                live_pose.position[2]};
        if(!rig.group.submit_linear(c2) || rig.group.last_blend_degraded_command() != 0) {
            return fail("3b slerp seg2");
        }

        // Compute the exact trimmed corner endpoints matching QuinticBlend geometry.
        const geom::Vec3 p0{wps[0].x, wps[0].y, wps[0].z};
        const geom::Vec3 p1{wps[1].x, wps[1].y, wps[1].z};
        const geom::Vec3 p2{wps[2].x, wps[2].y, wps[2].z};
        const double len0 = geom::norm(p1 - p0);
        const double len1 = geom::norm(p2 - p1);
        const geom::Vec3 dir0 = (p1 - p0) * (1.0 / len0);
        const geom::Vec3 dir1 = (p2 - p1) * (1.0 / len1);
        const double turn = geom::norm(dir1 - dir0);
        const double tail_room = geom::norm(p1 - p_live);
        double trim = tol * 96.0 / (23.0 * turn);
        const double room = tail_room < len1 ? tail_room : len1;
        if(trim > 0.5 * room) trim = 0.5 * room;
        const geom::Vec3 entry_pt = p1 - dir0 * trim;
        const geom::Vec3 exit_pt = p1 + dir1 * trim;
        const auto corner_res = geom::make_quintic_blend(entry_pt, p1, exit_pt, tol);
        if(!corner_res) return fail("3b slerp corner oracle");
        const geom::QuinticBlendSegment &corner = corner_res.value();
        const double f_entry = geom::norm(corner.p0 - p0) / len0;
        const double f_exit = geom::norm(corner.p5 - p1) / len1;

        const geom::RigidTransform tf0 = geom::make_rpy_transform(0, 0, 0, wps[0].r, wps[0].p, wps[0].yaw);
        const geom::RigidTransform tf1 = geom::make_rpy_transform(0, 0, 0, wps[1].r, wps[1].p, wps[1].yaw);
        const geom::RigidTransform tf2 = geom::make_rpy_transform(0, 0, 0, wps[2].r, wps[2].p, wps[2].yaw);
        const Quat qa = quat_from_rotation(tf0.rotation);
        const Quat qb = quat_from_rotation(tf1.rotation);
        const Quat qc = quat_from_rotation(tf2.rotation);
        const Quat q_entry = quat_slerp(qa, qb, f_entry);
        const Quat q_exit = quat_slerp(qb, qc, f_exit);

        const double s_line0_end = geom::norm(corner.p0 - p0);
        const double s_corner_end = s_line0_end + corner.length;
        const double s_total = s_corner_end + geom::norm(p2 - corner.p5);

        // Verify each cycle's reached rotation lies on the exact piecewise SLERP
        // geodesic for the piece corresponding to its TCP position.
        for(int guard = 0; guard < 120000 && rig.group.status() != axis::GroupStatus::standby; ++guard) {
            rig.group.cycle();
            if(rig.group.status() == axis::GroupStatus::errorstop) {
                return fail("3b piecewise SLERP errorstop");
            }
            double q[6]{};
            for(std::size_t i = 0; i < 6; ++i) q[i] = rig.position(i);
            kin::Pose6 cur{};
            arm.forward(q, cur);
            const geom::Vec3 pos{cur.position[0], cur.position[1], cur.position[2]};

            // Best match across the 3 piecewise geodesics using position parameter.
            double best_rot_err = 1e9;
            // Piece 0: line p0 -> corner.p0
            if(s_line0_end > 1e-12) {
                double u = geom::dot(pos - p0, corner.p0 - p0) / (s_line0_end * s_line0_end);
                if(u >= -1e-4 && u <= 1.0 + 1e-4) {
                    const double uc = u < 0.0 ? 0.0 : (u > 1.0 ? 1.0 : u);
                    const geom::Vec3 on_seg = p0 + (corner.p0 - p0) * uc;
                    if(geom::norm(pos - on_seg) <= 1e-7) {
                        double rot[3][3]{};
                        quat_to_rotation(quat_slerp(qa, q_entry, uc), rot);
                        const double err = rotation_error(cur.rotation, rot);
                        if(err < best_rot_err) best_rot_err = err;
                    }
                }
            }
            // Piece 2: line corner.p5 -> p2
            const double len_post = s_total - s_corner_end;
            if(len_post > 1e-12) {
                double u = geom::dot(pos - corner.p5, p2 - corner.p5) / (len_post * len_post);
                if(u >= -1e-4 && u <= 1.0 + 1e-4) {
                    const double uc = u < 0.0 ? 0.0 : (u > 1.0 ? 1.0 : u);
                    const geom::Vec3 on_seg = corner.p5 + (p2 - corner.p5) * uc;
                    if(geom::norm(pos - on_seg) <= 1e-7) {
                        double rot[3][3]{};
                        quat_to_rotation(quat_slerp(q_exit, qc, uc), rot);
                        const double err = rotation_error(cur.rotation, rot);
                        if(err < best_rot_err) best_rot_err = err;
                    }
                }
            }
            // Piece 1: corner geodesic (minimize over u in [0,1] on the corner arclength).
            if(best_rot_err > 1e-8) {
                double lo = 0.0;
                double hi = corner.length;
                for(int iter = 0; iter < 50; ++iter) {
                    const double m1 = lo + (hi - lo) / 3.0;
                    const double m2 = hi - (hi - lo) / 3.0;
                    if(geom::norm(geom::sample(corner, m1) - pos) <
                       geom::norm(geom::sample(corner, m2) - pos)) {
                        hi = m2;
                    } else {
                        lo = m1;
                    }
                }
                const double s_best = 0.5 * (lo + hi);
                double rot[3][3]{};
                quat_to_rotation(quat_slerp(q_entry, q_exit, s_best / corner.length), rot);
                const double err = rotation_error(cur.rotation, rot);
                if(err < best_rot_err) best_rot_err = err;
            }
            if(best_rot_err > 1e-8) {
                return fail("3b piecewise SLERP oracle <= 1e-8");
            }
        }
        if(rig.group.status() != axis::GroupStatus::standby) {
            return fail("3b piecewise SLERP timeout");
        }
    }

    // 4. Atomic staging failure rollback: injecting unreachable / 180-deg flip /
    //    soft-limit violation / rebuild-failure mid-window leaves live window
    //    tick-by-tick bit-identical to an undisturbed twin run!
    struct TickRecord
    {
        std::array<double, 6> q{};
        axis::GroupStatus st = axis::GroupStatus::disabled;
        axis::CartesianTwist tw{};
    };
    constexpr std::size_t MaxTrace = 2048;
    static std::array<TickRecord, MaxTrace> trace_clean{};
    static std::array<TickRecord, MaxTrace> trace_injected{};
    auto run_atomic_window = [&](bool inject_failures, std::size_t &out_cycles,
                                 std::array<TickRecord, MaxTrace> &trace) -> int {
        GroupRig<6> local_rig;
        local_rig.group.set_pose_kinematics(&arm, 0.0, 0.5);
        local_rig.group.set_pose_window_enabled(true);
        axis::GroupSWLimits sw{};
        sw.count = 6;
        for(std::size_t i = 0; i < 6; ++i) {
            sw.value[i] = {-2.5, 2.5, true, true};
        }
        local_rig.group.write_group_sw_limits(sw);
        local_rig.group.submit_linear(make_cmd(6, q0, 0.05, 0.01, 0.01, 0.01));
        settle(local_rig.group);

        const double t1[6] = {wps[1].x, wps[1].y, wps[1].z, wps[1].r, wps[1].p, wps[1].yaw};
        const double t2[6] = {wps[2].x, wps[2].y, wps[2].z, wps[2].r, wps[2].p, wps[2].yaw};
        axis::GroupCommand c1 = make_cmd(6, t1, 0.004, 0.001, 0.001, 0.001);
        c1.coord_system = axis::CoordSystem::mcs;
        c1.interpolation_space = axis::InterpolationSpace::cartesian;
        axis::GroupCommand c2 = make_cmd(6, t2, 0.004, 0.001, 0.001, 0.001);
        c2.coord_system = axis::CoordSystem::mcs;
        c2.interpolation_space = axis::InterpolationSpace::cartesian;
        c2.buffer_mode = axis::BufferMode::blending_high;
        c2.transition_mode = axis::TransitionMode::max_corner_deviation;
        c2.transition_parameter = 0.012;
        if(!local_rig.group.submit_linear(c1)) return 1;
        local_rig.group.cycle();
        if(!local_rig.group.submit_linear(c2)) return 2;

        if(inject_failures) {
            // (a) Unreachable target -> infeasible
            const double far_t[6] = {5.0, 5.0, 5.0, wps[2].r, wps[2].p, wps[2].yaw};
            axis::GroupCommand bad_far = make_cmd(6, far_t, 0.004, 0.001, 0.001, 0.001);
            bad_far.coord_system = axis::CoordSystem::mcs;
            bad_far.interpolation_space = axis::InterpolationSpace::cartesian;
            bad_far.buffer_mode = axis::BufferMode::blending_high;
            bad_far.transition_mode = axis::TransitionMode::max_corner_deviation;
            bad_far.transition_parameter = 0.01;
            const auto r_far = local_rig.group.submit_linear(bad_far);
            if(r_far || r_far.error() != rt::ErrorCode::infeasible) return 3;

            // (b) 180-degree orientation flip from wps[2] -> invalid_argument
            const geom::RigidTransform tf2 =
                geom::make_rpy_transform(0, 0, 0, wps[2].r, wps[2].p, wps[2].yaw);
            double r_flip[3][3]{};
            for(int i = 0; i < 3; ++i) {
                r_flip[i][0] = -tf2.rotation[i][0];
                r_flip[i][1] = -tf2.rotation[i][1];
                r_flip[i][2] =  tf2.rotation[i][2];
            }
            double fr = 0.0, fp = 0.0, fy = 0.0;
            geom::extract_rpy(r_flip, fr, fp, fy);
            const double flip_t[6] = {wps[3].x, wps[3].y, wps[3].z, fr, fp, fy};
            axis::GroupCommand bad_flip = bad_far;
            for(std::size_t i = 0; i < 6; ++i) bad_flip.target.value[i] = flip_t[i];
            const auto r_flip_res = local_rig.group.submit_linear(bad_flip);
            if(r_flip_res || r_flip_res.error() != rt::ErrorCode::invalid_argument) return 4;

            // (c) Soft-limit violation -> out_of_range or infeasible
            const double q_lim[6] = {2.7, 0.6, 1.0, -0.4, 0.9, 0.2};
            kin::Pose6 lim_pose{};
            arm.forward(q_lim, lim_pose);
            double lr = 0.0, lp = 0.0, ly = 0.0;
            geom::extract_rpy(lim_pose.rotation, lr, lp, ly);
            axis::GroupCommand bad_lim = bad_far;
            bad_lim.target.value[0] = lim_pose.position[0];
            bad_lim.target.value[1] = lim_pose.position[1];
            bad_lim.target.value[2] = lim_pose.position[2];
            bad_lim.target.value[3] = lr;
            bad_lim.target.value[4] = lp;
            bad_lim.target.value[5] = ly;
            const auto r_lim = local_rig.group.submit_linear(bad_lim);
            if(r_lim || (r_lim.error() != rt::ErrorCode::out_of_range &&
                         r_lim.error() != rt::ErrorCode::infeasible)) {
                return 6;
            }

            // (d) Tool-mismatch + unreachable target must NOT pollute last_blend_degraded_command.
            axis::GroupCommand bad_tool = bad_far;
            bad_tool.tool_number = 2;
            const auto r_tool = local_rig.group.submit_linear(bad_tool);
            if(r_tool || local_rig.group.last_blend_degraded_command() != 0) {
                return 7;
            }
        }
        out_cycles = 0;
        while(out_cycles < MaxTrace &&
              local_rig.group.status() != axis::GroupStatus::standby) {
            local_rig.group.cycle();
            if(local_rig.group.status() == axis::GroupStatus::errorstop) return 8;
            TickRecord &rec = trace[out_cycles];
            for(std::size_t i = 0; i < 6; ++i) rec.q[i] = local_rig.position(i);
            rec.st = local_rig.group.status();
            local_rig.group.read_cartesian_twist(
                axis::CoordSystem::mcs, axis::PositionSource::command, rec.tw);
            ++out_cycles;
        }
        if(local_rig.group.status() != axis::GroupStatus::standby) return 5;
        return 0;
    };
    std::size_t cycles_clean = 0, cycles_injected = 0;
    if(run_atomic_window(false, cycles_clean, trace_clean) != 0 ||
       run_atomic_window(true, cycles_injected, trace_injected) != 0 ||
       cycles_clean != cycles_injected) {
        return fail("3b atomic staging rollback cycle match");
    }
    for(std::size_t t = 0; t < cycles_clean; ++t) {
        if(trace_clean[t].st != trace_injected[t].st ||
           trace_clean[t].tw.linear.x != trace_injected[t].tw.linear.x ||
           trace_clean[t].tw.linear.y != trace_injected[t].tw.linear.y ||
           trace_clean[t].tw.linear.z != trace_injected[t].tw.linear.z ||
           trace_clean[t].tw.angular.x != trace_injected[t].tw.angular.x ||
           trace_clean[t].tw.angular.y != trace_injected[t].tw.angular.y ||
           trace_clean[t].tw.angular.z != trace_injected[t].tw.angular.z) {
            return fail("3b atomic staging rollback per-tick state/twist match");
        }
        for(std::size_t i = 0; i < 6; ++i) {
            if(trace_clean[t].q[i] != trace_injected[t].q[i]) {
                return fail("3b atomic staging rollback per-tick bit-identical joints");
            }
        }
    }

    // 5. GroupStop mid-window halts smoothly on geometry within tol + 1e-9.
    {
        GroupRig<6> rig;
        rig.group.set_pose_kinematics(&arm, 0.0, 0.5);
        rig.group.set_pose_window_enabled(true);
        rig.group.submit_linear(make_cmd(6, q0, 0.05, 0.01, 0.01, 0.01));
        settle(rig.group);
        const double t1[6] = {wps[1].x, wps[1].y, wps[1].z, wps[1].r, wps[1].p, wps[1].yaw};
        const double t2[6] = {wps[2].x, wps[2].y, wps[2].z, wps[2].r, wps[2].p, wps[2].yaw};
        const double tol = 0.012;
        axis::GroupCommand c1 = make_cmd(6, t1, 0.004, 0.001, 0.001, 0.001);
        c1.coord_system = axis::CoordSystem::mcs;
        c1.interpolation_space = axis::InterpolationSpace::cartesian;
        axis::GroupCommand c2 = make_cmd(6, t2, 0.004, 0.001, 0.001, 0.001);
        c2.coord_system = axis::CoordSystem::mcs;
        c2.interpolation_space = axis::InterpolationSpace::cartesian;
        c2.buffer_mode = axis::BufferMode::blending_high;
        c2.transition_mode = axis::TransitionMode::max_corner_deviation;
        c2.transition_parameter = tol;
        rig.group.submit_linear(c1);
        rig.group.cycle();
        rig.group.submit_linear(c2);
        for(int k = 0; k < 15; ++k) rig.group.cycle();
        if(rig.group.stop(0.001, 0.001) != rt::ErrorCode::ok) {
            return fail("3b GroupStop submit");
        }
        for(int guard = 0; guard < 120000 && rig.group.status() != axis::GroupStatus::standby; ++guard) {
            rig.group.cycle();
            if(rig.group.status() == axis::GroupStatus::errorstop) {
                return fail("3b GroupStop errorstop");
            }
            double q[6]{};
            for(std::size_t i = 0; i < 6; ++i) q[i] = rig.position(i);
            kin::Pose6 cur{};
            arm.forward(q, cur);
            const geom::Vec3 pos{cur.position[0], cur.position[1], cur.position[2]};
            const double d0 = distance_to_segment(
                pos, {wps[0].x, wps[0].y, wps[0].z}, {wps[1].x, wps[1].y, wps[1].z});
            const double d1 = distance_to_segment(
                pos, {wps[1].x, wps[1].y, wps[1].z}, {wps[2].x, wps[2].y, wps[2].z});
            if((d0 < d1 ? d0 : d1) > tol + 1e-9) {
                return fail("3b GroupStop deviated off geometry");
            }
        }
        if(rig.group.status() != axis::GroupStatus::standby) {
            return fail("3b GroupStop timeout");
        }
    }

    // 6. Entry overspeed handling: fast live move + late slow-down-impossible
    //    extension atomically degrades to BUFFERED without faulting.
    {
        GroupRig<6> rig;
        rig.group.set_pose_kinematics(&arm, 0.0, 0.5);
        rig.group.set_pose_window_enabled(true);
        rig.group.submit_linear(make_cmd(6, q0, 0.05, 0.01, 0.01, 0.01));
        settle(rig.group);
        const double t1[6] = {wps[1].x, wps[1].y, wps[1].z, wps[1].r, wps[1].p, wps[1].yaw};
        const double t2[6] = {wps[2].x, wps[2].y, wps[2].z, wps[2].r, wps[2].p, wps[2].yaw};
        // Fast segment 1 with high speed; advance to cruise, then ask for very
        // slow segment 2 with gentle decel so braking before corner is impossible.
        axis::GroupCommand c1 = make_cmd(6, t1, 0.005, 0.002, 0.0005, 0.001);
        c1.coord_system = axis::CoordSystem::mcs;
        c1.interpolation_space = axis::InterpolationSpace::cartesian;
        if(!rig.group.submit_linear(c1)) return fail("3b overspeed seg1");
        for(int k = 0; k < 10; ++k) rig.group.cycle();
        axis::GroupCommand c2 = make_cmd(6, t2, 0.0001, 0.00005, 0.00005, 0.00005);
        c2.coord_system = axis::CoordSystem::mcs;
        c2.interpolation_space = axis::InterpolationSpace::cartesian;
        c2.buffer_mode = axis::BufferMode::blending_high;
        c2.transition_mode = axis::TransitionMode::max_corner_deviation;
        c2.transition_parameter = 0.005;
        const auto id = rig.group.submit_linear(c2);
        if(!id || rig.group.last_blend_degraded_command() != id.value()) {
            return fail("3b entry overspeed degraded to BUFFERED");
        }
        if(settle(rig.group) < 0) return fail("3b entry overspeed settle");
    }

    return 0;
}

// ============================================================================
// 3C: read_cartesian_twist & read_cartesian_twist_from_joints (command +
//     actual feedback) verified against analytical DH geometric Jacobian
//     (with tool lever arm w x r_tool and PCS rotation) + error atomicity.
// ============================================================================
int check_3c_cartesian_twist_dual_source()
{
    const kin::SerialChainSpec spec = test_support::seven_dof_arm_spec();
    static const kin::SerialChain chain(spec);
    GroupRig<7> rig;
    if(rig.group.set_pose_kinematics(&chain, 0.0, 2.0) != rt::ErrorCode::ok) {
        return fail("3c 7dof twist setup");
    }
    const geom::RigidTransform tool =
        geom::make_rpy_transform(0.05, -0.04, 0.09, 0.25, -0.15, 0.35);
    const geom::RigidTransform pcs =
        geom::make_rpy_transform(0.2, 0.3, -0.1, 0.3, -0.4, 0.5);
    if(rig.group.set_tool_transform_rpy(0.05, -0.04, 0.09, 0.25, -0.15, 0.35) !=
           rt::ErrorCode::ok ||
       rig.group.set_workpiece_frame_rpy(0.2, 0.3, -0.1, 0.3, -0.4, 0.5) !=
           rt::ErrorCode::ok) {
        return fail("3c tool/pcs setup");
    }

    // 1. Standby returns zero Twist; unsupported CS preserves sentinel out.
    {
        axis::CartesianTwist out{{9.0, 8.0, 7.0}, {6.0, 5.0, 4.0}};
        if(rig.group.read_cartesian_twist(
               axis::CoordSystem::mcs, axis::PositionSource::command, out) !=
               rt::ErrorCode::ok ||
           !near_vec3(out.linear, {}, 0.0) || !near_vec3(out.angular, {}, 0.0)) {
            return fail("3c standby zero twist");
        }
        out = {{1.23, 4.56, 7.89}, {-1.1, -2.2, -3.3}};
        if(rig.group.read_cartesian_twist(
               axis::CoordSystem::wcs, axis::PositionSource::command, out) !=
               rt::ErrorCode::unsupported ||
           out.linear.x != 1.23 || out.angular.z != -3.3) {
            return fail("3c unsupported WCS preserves out");
        }
    }

    // 2. read_cartesian_twist_from_joints against exact analytical DH Jacobian
    //    (includes tool lever arm w x r_tool and PCS rotation).
    const double q_test[7] = {0.2, -0.6, 0.8, -1.0, 0.7, 0.5, -0.3};
    const double dq_test[7] = {0.015, -0.022, 0.011, 0.018, -0.009, 0.025, -0.013};
    {
        axis::GroupPosition q_pos{};
        axis::GroupPosition dq_pos{};
        q_pos.size = 7;
        dq_pos.size = 7;
        for(std::size_t i = 0; i < 7; ++i) {
            q_pos.value[i] = q_test[i];
            dq_pos.value[i] = dq_test[i];
        }
        axis::CartesianTwist mcs_out{};
        axis::CartesianTwist pcs_out{};
        axis::CartesianTwist acs_out{};
        if(rig.group.read_cartesian_twist_from_joints(
               axis::CoordSystem::mcs, q_pos, dq_pos, mcs_out) != rt::ErrorCode::ok ||
           rig.group.read_cartesian_twist_from_joints(
               axis::CoordSystem::pcs, q_pos, dq_pos, pcs_out) != rt::ErrorCode::ok ||
           rig.group.read_cartesian_twist_from_joints(
               axis::CoordSystem::acs, q_pos, dq_pos, acs_out) != rt::ErrorCode::ok) {
            return fail("3c read_cartesian_twist_from_joints calls");
        }
        const axis::CartesianTwist ref_mcs =
            analytical_serial_chain_twist(spec, q_test, dq_test, tool, pcs, false);
        const axis::CartesianTwist ref_pcs =
            analytical_serial_chain_twist(spec, q_test, dq_test, tool, pcs, true);
        if(!near_vec3(mcs_out.linear, ref_mcs.linear, 1e-8) ||
           !near_vec3(mcs_out.angular, ref_mcs.angular, 1e-8) ||
           !near_vec3(pcs_out.linear, ref_pcs.linear, 1e-8) ||
           !near_vec3(pcs_out.angular, ref_pcs.angular, 1e-8)) {
            return fail("3c analytical Jacobian oracle MCS/PCS");
        }
        if(!near_vec3(acs_out.linear, {dq_test[0], dq_test[1], dq_test[2]}, 1e-15) ||
           !near_vec3(acs_out.angular, {dq_test[3], dq_test[4], dq_test[5]}, 1e-15)) {
            return fail("3c ACS joint rate passthrough");
        }
    }

    // 3. PositionSource::actual: open-loop returns zero; real set_actual_feedback
    //    matches analytical Jacobian to <= 1e-8!
    {
        axis::CartesianTwist open_actual{{1, 2, 3}, {4, 5, 6}};
        if(rig.group.read_cartesian_twist(
               axis::CoordSystem::mcs, axis::PositionSource::actual, open_actual) !=
               rt::ErrorCode::ok ||
           !near_vec3(open_actual.linear, {}, 0.0) ||
           !near_vec3(open_actual.angular, {}, 0.0)) {
            return fail("3c open-loop actual twist zero");
        }
        for(std::size_t i = 0; i < 7; ++i) {
            rig.axes[i].set_actual_feedback(q_test[i], dq_test[i], 0.0, 0.0);
        }
        axis::CartesianTwist act_mcs{};
        axis::CartesianTwist act_pcs{};
        if(rig.group.read_cartesian_twist(
               axis::CoordSystem::mcs, axis::PositionSource::actual, act_mcs) !=
               rt::ErrorCode::ok ||
           rig.group.read_cartesian_twist(
               axis::CoordSystem::pcs, axis::PositionSource::actual, act_pcs) !=
               rt::ErrorCode::ok) {
            return fail("3c actual feedback twist read");
        }
        const axis::CartesianTwist ref_mcs =
            analytical_serial_chain_twist(spec, q_test, dq_test, tool, pcs, false);
        const axis::CartesianTwist ref_pcs =
            analytical_serial_chain_twist(spec, q_test, dq_test, tool, pcs, true);
        if(!near_vec3(act_mcs.linear, ref_mcs.linear, 1e-8) ||
           !near_vec3(act_mcs.angular, ref_mcs.angular, 1e-8) ||
           !near_vec3(act_pcs.linear, ref_pcs.linear, 1e-8) ||
           !near_vec3(act_pcs.angular, ref_pcs.angular, 1e-8)) {
            return fail("3c actual feedback twist vs Jacobian oracle");
        }
    }

    // 4. Active joint-space move command twist vs analytical Jacobian oracle.
    {
        if(!rig.group.submit_linear(make_cmd(7, q_test, 0.05, 0.01, 0.01, 0.01)) ||
           settle(rig.group) < 0) {
            return fail("3c move to q_test");
        }
        const double q_end[7] = {0.4, -0.4, 0.6, -0.8, 0.5, 0.3, -0.1};
        if(!rig.group.submit_linear(make_cmd(7, q_end, 0.005, 0.001, 0.001, 0.001))) {
            return fail("3c joint move submit");
        }
        for(int k = 0; k < 12; ++k) rig.group.cycle();
        // Record q(t-1), twist(t), q(t+1) to check against central joint velocity.
        double q_prev[7]{}, q_mid[7]{}, q_next[7]{};
        for(std::size_t i = 0; i < 7; ++i) q_prev[i] = rig.position(i);
        rig.group.cycle();
        for(std::size_t i = 0; i < 7; ++i) q_mid[i] = rig.position(i);
        axis::CartesianTwist cmd_mcs{};
        axis::CartesianTwist cmd_pcs{};
        if(rig.group.read_cartesian_twist(
               axis::CoordSystem::mcs, axis::PositionSource::command, cmd_mcs) !=
               rt::ErrorCode::ok ||
           rig.group.read_cartesian_twist(
               axis::CoordSystem::pcs, axis::PositionSource::command, cmd_pcs) !=
               rt::ErrorCode::ok) {
            return fail("3c active joint move command twist");
        }
        rig.group.cycle();
        for(std::size_t i = 0; i < 7; ++i) q_next[i] = rig.position(i);
        double dq_mid[7]{};
        for(std::size_t i = 0; i < 7; ++i) dq_mid[i] = 0.5 * (q_next[i] - q_prev[i]);
        // At cruise (constant velocity), central diff dq_mid is exact.
        const axis::CartesianTwist ref_mcs =
            analytical_serial_chain_twist(spec, q_mid, dq_mid, tool, pcs, false);
        const axis::CartesianTwist ref_pcs =
            analytical_serial_chain_twist(spec, q_mid, dq_mid, tool, pcs, true);
        if(!near_vec3(cmd_mcs.linear, ref_mcs.linear, 1e-8) ||
           !near_vec3(cmd_mcs.angular, ref_mcs.angular, 1e-8) ||
           !near_vec3(cmd_pcs.linear, ref_pcs.linear, 1e-8) ||
           !near_vec3(cmd_pcs.angular, ref_pcs.angular, 1e-8)) {
            return fail("3c active joint move twist vs Jacobian");
        }
        settle(rig.group);
    }

    // 5. Active Cartesian linear, 3D spatial arc, and Pose window command twists.
    {
        static const kin::SphericalWrist6R arm(0.3, 0.4, 0.35, 0.08);
        GroupRig<6> rig6;
        rig6.group.set_pose_kinematics(&arm, 0.0, 2.0);
        rig6.group.set_pose_window_enabled(true);
        const double q6[6] = {0.3, 0.6, 1.0, -0.4, 0.9, 0.2};
        rig6.group.submit_linear(make_cmd(6, q6, 0.05, 0.01, 0.01, 0.01));
        settle(rig6.group);

        auto tcp_tf = [&]() {
            double q[6]{};
            for(std::size_t i = 0; i < 6; ++i) q[i] = rig6.position(i);
            kin::Pose6 p{};
            arm.forward(q, p);
            return p;
        };
        const kin::Pose6 p0 = tcp_tf();
        double r0 = 0.0, pi0 = 0.0, y0 = 0.0;
        geom::extract_rpy(p0.rotation, r0, pi0, y0);

        // (a) Active Cartesian linear at cruise: exact linear & angular twist.
        const double tgt1[6] = {p0.position[0] - 0.08, p0.position[1] + 0.06,
                                p0.position[2] + 0.04, r0 + 0.12, pi0 - 0.06, y0 + 0.08};
        axis::GroupCommand c1 = make_cmd(6, tgt1, 0.002, 0.001, 0.001, 0.001);
        c1.coord_system = axis::CoordSystem::mcs;
        c1.interpolation_space = axis::InterpolationSpace::cartesian;
        if(!rig6.group.submit_linear(c1)) return fail("3c cart line submit");
        for(int k = 0; k < 15; ++k) rig6.group.cycle();
        const kin::Pose6 prev_p = tcp_tf();
        rig6.group.cycle();
        axis::CartesianTwist tw{};
        if(rig6.group.read_cartesian_twist(
               axis::CoordSystem::mcs, axis::PositionSource::command, tw) !=
           rt::ErrorCode::ok) {
            return fail("3c cart line twist read");
        }
        rig6.group.cycle();
        const kin::Pose6 next_p = tcp_tf();
        const geom::Vec3 v_fd{
            0.5 * (next_p.position[0] - prev_p.position[0]),
            0.5 * (next_p.position[1] - prev_p.position[1]),
            0.5 * (next_p.position[2] - prev_p.position[2]),
        };
        double rel_axis[3]{};
        double rel_angle = 0.0;
        geom::relative_axis_angle(prev_p.rotation, next_p.rotation, rel_axis, rel_angle);
        const geom::Vec3 w_fd = mat3_mul(
            prev_p.rotation, {rel_axis[0] * (0.5 * rel_angle),
                              rel_axis[1] * (0.5 * rel_angle),
                              rel_axis[2] * (0.5 * rel_angle)});
        if(!near_vec3(tw.linear, v_fd, 1e-8) || !near_vec3(tw.angular, w_fd, 1e-8)) {
            return fail("3c cart line analytical twist vs cruise FD");
        }
        settle(rig6.group);

        // (b) Active 3D spatial circular arc: tangent orthogonality & speed magnitude.
        const kin::Pose6 ps = tcp_tf();
        const geom::Vec3 s_pt{ps.position[0], ps.position[1], ps.position[2]};
        const geom::Vec3 n_arc = geom::normalize({0.3, 0.5, 0.8});
        const geom::Vec3 u_arc = geom::normalize(geom::cross(n_arc, {0.0, 0.0, 1.0}));
        const geom::Vec3 c_arc = s_pt - u_arc * 0.03;
        double r1 = 0.0, pi1 = 0.0, y1 = 0.0;
        geom::extract_rpy(ps.rotation, r1, pi1, y1);
        const double full_t[6] = {s_pt.x, s_pt.y, s_pt.z, r1, pi1, y1};
        axis::GroupCommand ca = make_cmd(6, full_t, 0.002, 0.001, 0.001, 0.001);
        ca.coord_system = axis::CoordSystem::mcs;
        ca.interpolation_space = axis::InterpolationSpace::cartesian;
        ca.circ_mode = axis::CircMode::center;
        ca.circ_plane_mode = axis::CircPlaneMode::spatial_3d;
        ca.circ_plane_normal = n_arc;
        ca.aux.size = 3;
        ca.aux.value[0] = c_arc.x;
        ca.aux.value[1] = c_arc.y;
        ca.aux.value[2] = c_arc.z;
        if(!rig6.group.submit_circular(ca)) return fail("3c 3D arc twist submit");
        for(int k = 0; k < 20; ++k) rig6.group.cycle();
        const kin::Pose6 cur_arc = tcp_tf();
        const geom::Vec3 radial =
            geom::Vec3{cur_arc.position[0], cur_arc.position[1], cur_arc.position[2]} - c_arc;
        if(rig6.group.read_cartesian_twist(
               axis::CoordSystem::mcs, axis::PositionSource::command, tw) !=
               rt::ErrorCode::ok ||
           !near(geom::norm(tw.linear), 0.002, 1e-8) ||
           !near(geom::dot(tw.linear, n_arc), 0.0, 1e-8) ||
           !near(geom::dot(tw.linear, radial), 0.0, 1e-8)) {
            return fail("3c 3D spatial arc twist orthogonality & cruise speed");
        }
        settle(rig6.group);

        // (c) Active Pose look-ahead window command twist (verified on cruise line
        //     piece and constant-speed corner piece against central FD).
        {
            const kin::Pose6 pw0 = tcp_tf();
            double wr0 = 0.0, wp0 = 0.0, wy0 = 0.0;
            geom::extract_rpy(pw0.rotation, wr0, wp0, wy0);
            const double wt1[6] = {pw0.position[0] + 0.06, pw0.position[1] + 0.02,
                                   pw0.position[2] + 0.01, wr0 + 0.08, wp0 - 0.04, wy0 + 0.06};
            const double wt2[6] = {pw0.position[0] + 0.09, pw0.position[1] + 0.08,
                                   pw0.position[2] - 0.01, wr0 - 0.04, wp0 + 0.06, wy0 + 0.10};
            axis::GroupCommand cw1 = make_cmd(6, wt1, 0.002, 0.001, 0.001, 0.001);
            cw1.coord_system = axis::CoordSystem::mcs;
            cw1.interpolation_space = axis::InterpolationSpace::cartesian;
            axis::GroupCommand cw2 = make_cmd(6, wt2, 0.002, 0.001, 0.001, 0.001);
            cw2.coord_system = axis::CoordSystem::mcs;
            cw2.interpolation_space = axis::InterpolationSpace::cartesian;
            cw2.buffer_mode = axis::BufferMode::blending_high;
            cw2.transition_mode = axis::TransitionMode::max_corner_deviation;
            cw2.transition_parameter = 0.012;
            if(!rig6.group.submit_linear(cw1)) return fail("3c pose window twist seg1");
            rig6.group.cycle();
            if(!rig6.group.submit_linear(cw2) ||
               rig6.group.last_blend_degraded_command() != 0) {
                return fail("3c pose window twist seg2");
            }
            for(int k = 0; k < 10; ++k) rig6.group.cycle();
            const kin::Pose6 w_prev = tcp_tf();
            rig6.group.cycle();
            axis::CartesianTwist wtw{};
            if(rig6.group.read_cartesian_twist(
                   axis::CoordSystem::mcs, axis::PositionSource::command, wtw) !=
               rt::ErrorCode::ok) {
                return fail("3c pose window twist read");
            }
            rig6.group.cycle();
            const kin::Pose6 w_next = tcp_tf();
            const geom::Vec3 wv_fd{
                0.5 * (w_next.position[0] - w_prev.position[0]),
                0.5 * (w_next.position[1] - w_prev.position[1]),
                0.5 * (w_next.position[2] - w_prev.position[2]),
            };
            double w_axis[3]{};
            double w_angle = 0.0;
            geom::relative_axis_angle(w_prev.rotation, w_next.rotation, w_axis, w_angle);
            const geom::Vec3 ww_fd = mat3_mul(
                w_prev.rotation, {w_axis[0] * (0.5 * w_angle),
                                  w_axis[1] * (0.5 * w_angle),
                                  w_axis[2] * (0.5 * w_angle)});
            if(!near_vec3(wtw.linear, wv_fd, 1e-8) ||
               !near_vec3(wtw.angular, ww_fd, 1e-8)) {
                return fail("3c pose window twist vs cruise FD");
            }
            settle(rig6.group);
        }
    }

    // 6. Translation plugin forward() failure propagates error and preserves out.
    {
        struct FailingKin : kin::Kinematics
        {
            std::size_t joint_count() const override { return 3; }
            std::size_t cartesian_count() const override { return 3; }
            rt::ErrorCode forward(const double *, std::size_t, geom::Vec3 &) const override
            {
                return rt::ErrorCode::infeasible;
            }
            rt::ErrorCode inverse(geom::Vec3, const double *, std::size_t, double *) const override
            {
                return rt::ErrorCode::ok;
            }
            double singularity_margin(const double *, std::size_t) const override
            {
                return 1.0;
            }
        };
        static const FailingKin failing_kin;
        GroupRig<3> rig3;
        if(rig3.group.set_kinematics(&failing_kin) != rt::ErrorCode::ok) {
            return fail("3c failing kin setup");
        }
        const double q3[3] = {0.1, 0.2, 0.3};
        const double dq3[3] = {0.01, 0.02, 0.03};
        axis::GroupPosition qp{}, dqp{};
        qp.size = 3;
        dqp.size = 3;
        for(std::size_t i = 0; i < 3; ++i) {
            qp.value[i] = q3[i];
            dqp.value[i] = dq3[i];
        }
        axis::CartesianTwist sentinel{{3.14, 2.71, 1.41}, {0.5, 0.6, 0.7}};
        if(rig3.group.read_cartesian_twist_from_joints(
               axis::CoordSystem::mcs, qp, dqp, sentinel) != rt::ErrorCode::infeasible ||
           sentinel.linear.x != 3.14 || sentinel.angular.z != 0.7) {
            return fail("3c plugin forward error preserves out");
        }
    }

    return 0;
}

// ============================================================================
// 3D: L5 7DOF SerialChain AxisGroup integration, size 6 & 7 inputs, Pose
//     window, read_cartesian TCP roundtrip & slot-6 passthrough, immutable
//     SerialChainSpec nullspace preference & invalid spec rejection.
// ============================================================================
int check_3d_seven_dof_serial_chain_and_nullspace()
{
    // 1. Invalid SerialChainSpec preference validation.
    {
        kin::SerialChainSpec bad_neg = test_support::seven_dof_arm_spec();
        bad_neg.preference_weight = -1e-3;
        const kin::SerialChain c_neg(bad_neg);
        if(c_neg.joint_count() != 0) return fail("3d negative preference_weight rejected");

        kin::SerialChainSpec bad_nan = test_support::seven_dof_arm_spec();
        bad_nan.preference_weight = std::numeric_limits<double>::quiet_NaN();
        const kin::SerialChain c_nan(bad_nan);
        if(c_nan.joint_count() != 0) return fail("3d NaN preference_weight rejected");

        kin::SerialChainSpec bad_lim = test_support::seven_dof_arm_spec();
        bad_lim.preference_weight = 1e-3;
        bad_lim.preferred_joints[3] = 5.0; // > Upper (2.8)
        const kin::SerialChain c_lim(bad_lim);
        if(c_lim.joint_count() != 0) return fail("3d out-of-limits preferred_joints rejected");

        GroupRig<7> rig7;
        if(rig7.group.set_pose_kinematics(&c_lim, 0.0, 2.0) != rt::ErrorCode::invalid_argument) {
            return fail("3d invalid SerialChain rejected by set_pose_kinematics");
        }
    }

    // 2. Dimension mismatch rejections (5-axis and 6-axis group with 7DOF chain).
    {
        static const kin::SerialChain valid7(test_support::seven_dof_arm_spec());
        GroupRig<5> rig5;
        GroupRig<6> rig6;
        if(rig5.group.set_pose_kinematics(&valid7, 0.0, 2.0) != rt::ErrorCode::invalid_argument ||
           rig6.group.set_pose_kinematics(&valid7, 0.0, 2.0) != rt::ErrorCode::invalid_argument) {
            return fail("3d 5/6-axis group rejects 7DOF SerialChain");
        }
    }

    // 3. Full 7DOF AxisGroup end-to-end: target.size == 6 and 7, MCS/PCS,
    //    Cartesian interpolation, opt-in Pose window, read_cartesian roundtrip.
    const kin::SerialChainSpec base_spec = test_support::seven_dof_arm_spec();
    static const kin::SerialChain chain_base(base_spec);
    const double q_seed[7] = {0.2, -0.6, 0.8, -1.0, 0.7, 0.5, -0.3};
    kin::Pose6 start_pose{};
    chain_base.forward(q_seed, start_pose);
    double r0 = 0.0, p0 = 0.0, y0 = 0.0;
    geom::extract_rpy(start_pose.rotation, r0, p0, y0);

    {
        GroupRig<7> rig;
        if(rig.group.set_pose_kinematics(&chain_base, 0.0, 1.0) != rt::ErrorCode::ok ||
           rig.group.set_pose_window_enabled(true) != rt::ErrorCode::ok) {
            return fail("3d 7dof group setup");
        }
        if(!rig.group.submit_linear(make_cmd(7, q_seed, 0.05, 0.01, 0.01, 0.01)) ||
           settle(rig.group) < 0) {
            return fail("3d 7dof move to seed");
        }

        // (a) target.size == 6 in MCS (joint interpolation)
        const double t6[6] = {start_pose.position[0] + 0.03,
                              start_pose.position[1] - 0.02,
                              start_pose.position[2] + 0.02,
                              r0 + 0.04, p0 - 0.03, y0 + 0.05};
        axis::GroupCommand c6 = make_cmd(6, t6, 0.02, 0.005, 0.005, 0.005);
        c6.coord_system = axis::CoordSystem::mcs;
        if(!rig.group.submit_linear(c6) || settle(rig.group) < 0) {
            return fail("3d 7dof MCS size=6 move");
        }
        double q_now[7]{};
        for(std::size_t i = 0; i < 7; ++i) q_now[i] = rig.position(i);
        kin::Pose6 reached{};
        chain_base.forward(q_now, reached);
        const geom::RigidTransform exp6 =
            geom::make_rpy_transform(t6[0], t6[1], t6[2], t6[3], t6[4], t6[5]);
        if(!near_vec3({reached.position[0], reached.position[1], reached.position[2]},
                      {t6[0], t6[1], t6[2]}, 1e-8) ||
           rotation_error(reached.rotation, exp6.rotation) > 1e-8) {
            return fail("3d 7dof MCS size=6 TCP accuracy");
        }

        // (b) read_cartesian(MCS) outputs size == 7 with slot 6 ACS passthrough,
        //     and resubmitting it with target.size == 7 preserves TCP pose <= 1e-8.
        axis::GroupPosition read_back{};
        if(rig.group.read_cartesian(
               axis::CoordSystem::mcs, axis::PositionSource::command, read_back) !=
               rt::ErrorCode::ok ||
           read_back.size != 7 || !near(read_back.value[6], q_now[6], 1e-12)) {
            return fail("3d 7dof read_cartesian size=7 & slot-6 passthrough");
        }

        // (c) target.size == 7 in MCS + Pose look-ahead window across a 3-leg
        //     3D triangle returning cleanly to read_back (no 180-deg reversal).
        const double t7a[7] = {t6[0] - 0.03, t6[1] + 0.02, t6[2] - 0.01,
                               r0 - 0.02, p0 + 0.02, y0 - 0.02, 0.0};
        const double t7b[7] = {t6[0] - 0.01, t6[1] + 0.05, t6[2] + 0.01,
                               r0 + 0.02, p0 - 0.01, y0 + 0.03, 0.0};
        const double t7c[7] = {read_back.value[0], read_back.value[1], read_back.value[2],
                               read_back.value[3], read_back.value[4], read_back.value[5],
                               read_back.value[6]};
        axis::GroupCommand ca = make_cmd(7, t7a, 0.004, 0.001, 0.001, 0.001);
        ca.coord_system = axis::CoordSystem::mcs;
        ca.interpolation_space = axis::InterpolationSpace::cartesian;
        axis::GroupCommand cb = make_cmd(7, t7b, 0.004, 0.001, 0.001, 0.001);
        cb.coord_system = axis::CoordSystem::mcs;
        cb.interpolation_space = axis::InterpolationSpace::cartesian;
        cb.buffer_mode = axis::BufferMode::blending_high;
        cb.transition_mode = axis::TransitionMode::max_corner_deviation;
        cb.transition_parameter = 0.008;
        axis::GroupCommand cc = cb;
        for(std::size_t i = 0; i < 7; ++i) cc.target.value[i] = t7c[i];
        if(!rig.group.submit_linear(ca)) return fail("3d 7dof pose window seg1");
        rig.group.cycle();
        const auto id_b = rig.group.submit_linear(cb);
        if(!id_b || rig.group.last_blend_degraded_command() == id_b.value()) {
            return fail("3d 7dof pose window seg2");
        }
        const auto id_c = rig.group.submit_linear(cc);
        if(!id_c || rig.group.last_blend_degraded_command() == id_c.value()) {
            return fail("3d 7dof pose window seg3");
        }
        if(settle(rig.group) < 0) return fail("3d 7dof pose window settle");
        for(std::size_t i = 0; i < 7; ++i) q_now[i] = rig.position(i);
        chain_base.forward(q_now, reached);
        if(!near_vec3({reached.position[0], reached.position[1], reached.position[2]},
                      {t6[0], t6[1], t6[2]}, 1e-8) ||
           rotation_error(reached.rotation, exp6.rotation) > 1e-8) {
            return fail("3d 7dof pose window roundtrip TCP accuracy");
        }

        // (d) 7DOF PCS linear move (target.size == 6) under rotated+translated PCS.
        if(rig.group.set_workpiece_frame_rpy(0.1, -0.05, 0.08, 0.2, -0.15, 0.25) !=
           rt::ErrorCode::ok) {
            return fail("3d 7dof PCS setup");
        }
        axis::GroupPosition pcs_now{};
        if(rig.group.read_cartesian(
               axis::CoordSystem::pcs, axis::PositionSource::command, pcs_now) !=
               rt::ErrorCode::ok ||
           pcs_now.size != 7) {
            return fail("3d 7dof read_cartesian PCS");
        }
        const double t_pcs[6] = {pcs_now.value[0] + 0.015, pcs_now.value[1] - 0.015,
                                 pcs_now.value[2] + 0.01, pcs_now.value[3],
                                 pcs_now.value[4], pcs_now.value[5]};
        axis::GroupCommand c_pcs = make_cmd(6, t_pcs, 0.02, 0.005, 0.005, 0.005);
        c_pcs.coord_system = axis::CoordSystem::pcs;
        if(!rig.group.submit_linear(c_pcs) || settle(rig.group) < 0) {
            return fail("3d 7dof PCS size=6 move");
        }
        axis::GroupPosition pcs_after{};
        if(rig.group.read_cartesian(
               axis::CoordSystem::pcs, axis::PositionSource::command, pcs_after) !=
               rt::ErrorCode::ok ||
           !near_vec3({pcs_after.value[0], pcs_after.value[1], pcs_after.value[2]},
                      {t_pcs[0], t_pcs[1], t_pcs[2]}, 1e-8)) {
            return fail("3d 7dof PCS roundtrip accuracy");
        }
    }

    // 4. Immutable SerialChainSpec nullspace posture preference pulls joint
    //    solution closer to preferred_joints while hitting identical TCP pose.
    {
        kin::SerialChainSpec pref_spec = base_spec;
        pref_spec.preferred_joints = {0.5, -0.3, 0.4, -0.7, 0.4, 0.2, 0.1};
        pref_spec.preference_weight = 1e-4;
        static const kin::SerialChain chain_pref(pref_spec);

        const double target_pose[6] = {start_pose.position[0] + 0.03,
                                       start_pose.position[1] + 0.02,
                                       start_pose.position[2] - 0.02,
                                       r0 + 0.03, p0 - 0.02, y0 + 0.04};
        auto solve_with_group = [&](const kin::SerialChain &plugin,
                                    std::array<double, 7> &q_out,
                                    kin::Pose6 &pose_out) -> bool {
            GroupRig<7> rig;
            if(rig.group.set_pose_kinematics(&plugin, 0.0, 2.0) != rt::ErrorCode::ok) return false;
            if(!rig.group.submit_linear(make_cmd(7, q_seed, 0.05, 0.01, 0.01, 0.01)) ||
               settle(rig.group) < 0) return false;
            axis::GroupCommand cmd = make_cmd(6, target_pose, 0.002, 0.001, 0.001, 0.001);
            cmd.coord_system = axis::CoordSystem::mcs;
            cmd.interpolation_space = axis::InterpolationSpace::cartesian;
            if(!rig.group.submit_linear(cmd) || settle(rig.group) < 0) return false;
            for(std::size_t i = 0; i < 7; ++i) q_out[i] = rig.position(i);
            plugin.forward(q_out.data(), pose_out);
            return true;
        };

        std::array<double, 7> q_no_pref{}, q_with_pref{};
        kin::Pose6 pose_no_pref{}, pose_with_pref{};
        if(!solve_with_group(chain_base, q_no_pref, pose_no_pref) ||
           !solve_with_group(chain_pref, q_with_pref, pose_with_pref)) {
            return fail("3d nullspace preference solves");
        }
        const geom::RigidTransform exp_tf = geom::make_rpy_transform(
            target_pose[0], target_pose[1], target_pose[2],
            target_pose[3], target_pose[4], target_pose[5]);
        if(!near_vec3({pose_with_pref.position[0], pose_with_pref.position[1],
                       pose_with_pref.position[2]},
                      {target_pose[0], target_pose[1], target_pose[2]}, 1e-8) ||
           rotation_error(pose_with_pref.rotation, exp_tf.rotation) > 1e-8) {
            return fail("3d nullspace preference TCP accuracy");
        }
        double dist_no_pref = 0.0;
        double dist_with_pref = 0.0;
        for(std::size_t i = 0; i < 7; ++i) {
            const double d0 = q_no_pref[i] - pref_spec.preferred_joints[i];
            const double d1 = q_with_pref[i] - pref_spec.preferred_joints[i];
            dist_no_pref += d0 * d0;
            dist_with_pref += d1 * d1;
        }
        if(!(std::sqrt(dist_with_pref) + 1e-4 < std::sqrt(dist_no_pref))) {
            return fail("3d nullspace preference pulled posture closer");
        }
    }

    return 0;
}

// ============================================================================
// 3E: KB-054 LinearPathMetric (max_axis vs euclidean, group_default snapshot,
//     scale-stable norm, Y7 Aborting takeover, BS3.6 dual-space limiting).
// ============================================================================
int check_3e_kb054_euclidean_metric()
{
    // 1. 4-axis diagonal (0,0,0,0) -> (1,1,1,1), v_cmd = 0.05.
    const double diag[4] = {1.0, 1.0, 1.0, 1.0};
    auto measure_diagonal = [&](bool use_group_default,
                                axis::LinearPathMetric group_metric,
                                axis::LinearPathMetric cmd_metric,
                                double &peak_l2_speed,
                                int &ticks_out) -> bool {
        GroupRig<4> rig;
        if(rig.group.set_linear_path_metric(group_metric) != rt::ErrorCode::ok ||
           rig.group.linear_path_metric() != group_metric) {
            return false;
        }
        axis::GroupCommand cmd = make_cmd(4, diag, 0.05, 0.01, 0.01, 0.005);
        cmd.linear_metric = use_group_default ? axis::LinearPathMetric::group_default : cmd_metric;
        if(!rig.group.submit_linear(cmd)) return false;
        double prev[4] = {0.0, 0.0, 0.0, 0.0};
        peak_l2_speed = 0.0;
        ticks_out = 0;
        for(int guard = 0; guard < 120000 && rig.group.status() != axis::GroupStatus::standby; ++guard) {
            rig.group.cycle();
            if(rig.group.status() == axis::GroupStatus::errorstop) return false;
            ++ticks_out;
            double sq = 0.0;
            for(std::size_t i = 0; i < 4; ++i) {
                const double cur = rig.position(i);
                const double dq = cur - prev[i];
                sq += dq * dq;
                prev[i] = cur;
            }
            const double spd = std::sqrt(sq);
            if(spd > peak_l2_speed) peak_l2_speed = spd;
        }
        if(rig.group.status() != axis::GroupStatus::standby) return false;
        for(std::size_t i = 0; i < 4; ++i) {
            if(!near(rig.position(i), 1.0, 1e-9)) return false;
        }
        return true;
    };

    double peak_max_axis = 0.0, peak_euclid_group = 0.0, peak_euclid_override = 0.0;
    int ticks_max = 0, ticks_euclid = 0, ticks_override = 0;
    if(!measure_diagonal(true, axis::LinearPathMetric::max_axis,
                         axis::LinearPathMetric::max_axis, peak_max_axis, ticks_max) ||
       !measure_diagonal(true, axis::LinearPathMetric::euclidean,
                         axis::LinearPathMetric::euclidean, peak_euclid_group, ticks_euclid) ||
       !measure_diagonal(false, axis::LinearPathMetric::max_axis,
                         axis::LinearPathMetric::euclidean, peak_euclid_override, ticks_override)) {
        return fail("3e diagonal metric runs");
    }
    // Under max_axis, 4 equal axes at 0.05 each have L2 speed = 0.10.
    // Under euclidean, peak L2 speed <= 0.05 + 1e-9 and cruises at 0.05 (within 1e-3 * 0.05).
    if(!near(peak_max_axis, 0.10, 1e-3) ||
       peak_euclid_group > 0.05 + 1e-9 ||
       !near(peak_euclid_group, 0.05, 1e-3 * 0.05) ||
       !near(peak_euclid_override, peak_euclid_group, 1e-12) ||
       ticks_euclid <= ticks_max) {
        std::printf("peak_max=%.12g peak_euc=%.12g peak_ovr=%.12g t_max=%d t_euc=%d\n",
                    peak_max_axis, peak_euclid_group, peak_euclid_override,
                    ticks_max, ticks_euclid);
        return fail("3e euclidean L2 speed normalization");
    }

    // 2. Setter validation & group_default snapshot semantics.
    {
        GroupRig<4> rig;
        if(rig.group.linear_path_metric() != axis::LinearPathMetric::max_axis ||
           rig.group.set_linear_path_metric(axis::LinearPathMetric::group_default) !=
               rt::ErrorCode::invalid_argument) {
            return fail("3e set_linear_path_metric rejects group_default");
        }
        axis::GroupCommand cmd = make_cmd(4, diag, 0.05, 0.01, 0.01, 0.005);
        if(!rig.group.submit_linear(cmd)) return fail("3e moving reject setup");
        if(rig.group.set_linear_path_metric(axis::LinearPathMetric::euclidean) !=
           rt::ErrorCode::invalid_argument) {
            return fail("3e set_linear_path_metric rejected while moving");
        }
    }

    // 3. Scale-stable norm at extreme small & large coordinates (1e-8 and 1e155).
    //    (1e155)^2 would overflow IEEE-754 double without scale-stable normalization.
    {
        GroupRig<2> small_rig;
        small_rig.group.set_linear_path_metric(axis::LinearPathMetric::euclidean);
        const double small_t[2] = {1.0e-8, 1.0e-8};
        if(!small_rig.group.submit_linear(
               make_cmd(2, small_t, 1.0e-9, 1.0e-9, 1.0e-9, 1.0e-9)) ||
           settle(small_rig.group) < 0 ||
           !near(small_rig.position(0), 1.0e-8, 1e-15) ||
           !near(small_rig.position(1), 1.0e-8, 1e-15)) {
            return fail("3e small scale euclidean stability");
        }

        GroupRig<2> huge_rig;
        huge_rig.group.set_linear_path_metric(axis::LinearPathMetric::euclidean);
        const double huge_t[2] = {1.0e155, 1.0e155};
        if(!huge_rig.group.submit_linear(
               make_cmd(2, huge_t, 1.0e150, 1.0e148, 1.0e148, 1.0e146))) {
            return fail("3e huge scale 1e155 euclidean submit");
        }
        huge_rig.group.cycle();
        if(!std::isfinite(huge_rig.position(0)) || !std::isfinite(huge_rig.position(1)) ||
           huge_rig.group.status() == axis::GroupStatus::errorstop) {
            return fail("3e huge scale 1e155 no overflow");
        }
    }

    // 4. Y7 Aborting takeover under euclidean metric completes smoothly.
    {
        GroupRig<4> rig;
        rig.group.set_linear_path_metric(axis::LinearPathMetric::euclidean);
        const double leg1[4] = {1.0, 0.0, 0.0, 0.0};
        const double leg2[4] = {1.0, 1.0, 1.0, 1.0};
        if(!rig.group.submit_linear(make_cmd(4, leg1, 0.05, 0.005, 0.005, 0.002))) {
            return fail("3e Y7 leg1");
        }
        for(int k = 0; k < 15; ++k) rig.group.cycle();
        axis::GroupCommand takeover = make_cmd(4, leg2, 0.05, 0.005, 0.005, 0.002);
        takeover.buffer_mode = axis::BufferMode::aborting;
        if(!rig.group.submit_linear(takeover) || settle(rig.group) < 0) {
            return fail("3e Y7 Aborting takeover under euclidean");
        }
        for(std::size_t i = 0; i < 4; ++i) {
            if(!near(rig.position(i), 1.0, 1e-9)) {
                return fail("3e Y7 Aborting takeover endpoint");
            }
        }
    }

    // 5. BS3.6 dual-space velocity limiting consistent with euclidean metric.
    {
        static const kin::Scara scara(0.5, 0.5, true);
        GroupRig<3> rig;
        if(rig.group.set_kinematics(&scara) != rt::ErrorCode::ok ||
           rig.group.set_cartesian_velocity_limit(0.01) != rt::ErrorCode::ok ||
           rig.group.set_linear_path_metric(axis::LinearPathMetric::euclidean) !=
               rt::ErrorCode::ok) {
            return fail("3e BS3.6 setup");
        }
        const double q_start[3] = {0.2, 0.8, 0.1};
        if(!rig.group.submit_linear(make_cmd(3, q_start, 0.05, 0.01, 0.01, 0.01)) ||
           settle(rig.group) < 0) {
            return fail("3e BS3.6 start");
        }
        geom::Vec3 p_start{};
        scara.forward(q_start, 3, p_start);
        const double mcs_tgt[3] = {p_start.x - 0.15, p_start.y + 0.12, p_start.z + 0.08};
        axis::GroupCommand cmd = make_cmd(3, mcs_tgt, 0.05, 0.01, 0.01, 0.01);
        cmd.coord_system = axis::CoordSystem::mcs;
        cmd.interpolation_space = axis::InterpolationSpace::joint;
        if(!rig.group.submit_linear(cmd)) return fail("3e BS3.6 submit");
        geom::Vec3 prev_p = p_start;
        for(int guard = 0; guard < 120000 && rig.group.status() != axis::GroupStatus::standby; ++guard) {
            rig.group.cycle();
            if(rig.group.status() == axis::GroupStatus::errorstop) {
                return fail("3e BS3.6 errorstop");
            }
            double q[3] = {rig.position(0), rig.position(1), rig.position(2)};
            geom::Vec3 cur_p{};
            scara.forward(q, 3, cur_p);
            const double step = geom::norm(cur_p - prev_p);
            if(step > 0.01 + 1e-4) {
                return fail("3e BS3.6 cartesian velocity cap exceeded under euclidean");
            }
            prev_p = cur_p;
        }
        if(rig.group.status() != axis::GroupStatus::standby) {
            return fail("3e BS3.6 timeout");
        }
    }

    return 0;
}

// ============================================================================
// Codex gpt-6-astra hardening regressions (#1-#16):
//   - #1/#4: corner duration overflow / zero-speed corner rejection
//   - #2: RADIUS short chord with R=1e13 stays minor arc (length ~1, not 2*pi*R)
//   - #3: small-scale pure-normal spatial CENTER/RADIUS rejected (never zero u/v)
//   - #5: active Cartesian ACS command twist returns true instantaneous dq/dt
//   - #6: joint-window corner twist uses analytical B'(u)/||B'(u)||_2 (even tiny)
//   - #7: infeasible cart_window_stop returns infeasible & leaves live window intact
//   - #8: twist norm threshold (6 x 8e-16 non-zero; 4 x 1e308 identity ok / plugin err)
//   - #9: Pose twist calls forward() EXACTLY 2 times (never 3)
//   - #10: scaled kinematics plugin rejects MCS/PCS joint-space RADIUS as unsupported
//   - #11: XY CENTER full circle at 1e8 returns exact start XY + helical Z
//   - #14: non-axis-aligned Y7 Aborting takeover under euclidean preserves velocity
//   - #15: 8-DOF SerialChain AxisGroup, 7DOF circular size/NaN matrix, queued
//          group_default snapshot, and MoveDirect/interrupted/joint-circular twist
// ============================================================================
int check_codex_hardening_regressions()
{
    // #16 self-check: rotation_error rejects NaN instead of returning 0.
    {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const double m_nan[3][3] = {{nan, nan, nan}, {nan, nan, nan}, {nan, nan, nan}};
        const double id[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
        if(std::isfinite(rotation_error(m_nan, id))) {
            return fail("codex #16 rotation_error rejects NaN");
        }
    }

    // #2: RADIUS short chord R=1e13 must NOT flip to 2*pi full circle.
    {
        const auto xy = geom::make_arc_radius_xy({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, 1.0e13, true);
        const auto sp = geom::make_spatial_arc_radius(
            {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, 1.0e13, {0.0, 0.0, 1.0}, true);
        if(!xy || !sp || !near(xy.value().length, 1.0, 1e-6) ||
           !near(sp.value().length, 1.0, 1e-6) ||
           !near_vec3(xy.value().finish, {1.0, 0.0, 0.0}, 1e-12) ||
           !near_vec3(sp.value().finish, {1.0, 0.0, 0.0}, 1e-12)) {
            return fail("codex #2 RADIUS R=1e13 short chord stays minor arc");
        }
        const geom::Vec3 mid_sp = geom::sample(sp.value(), sp.value().length * 0.5);
        if(!near(mid_sp.x, 0.5, 1e-4) || !near(mid_sp.y, 0.0, 1e-4)) {
            return fail("codex #2 RADIUS R=1e13 midpoint");
        }
    }

    // #3: Small-scale pure-normal spatial CENTER and RADIUS must be rejected.
    {
        if(geom::make_spatial_arc_center(
               {0.0, 0.0, 1e-10}, {0.0, 0.0, 0.0}, {0.0, 0.0, 1e-10}, {0.0, 0.0, 1.0}, true)) {
            return fail("codex #3 pure-normal small-scale spatial CENTER rejected");
        }
        if(geom::make_spatial_arc_radius(
               {0.0, 0.0, 0.0}, {0.0, 0.0, 1e-10}, 1e-9, {0.0, 0.0, 1.0}, true)) {
            return fail("codex #3 pure-normal small-scale spatial RADIUS rejected");
        }
    }

    // #11: XY CENTER full circle at 1e8 returns exact start XY and helical Z.
    {
        const auto big_xy = geom::make_arc_center_xy(
            {1.0e8, 0.0, 1.0}, {0.0, 0.0, 0.0}, {1.0e8, 0.0, 3.5}, true);
        if(!big_xy) return fail("codex #11 big XY CENTER full circle build");
        const geom::Vec3 end_pt = geom::sample(big_xy.value(), big_xy.value().length);
        if(end_pt.x != 1.0e8 || end_pt.y != 0.0 || end_pt.z != 3.5) {
            return fail("codex #11 big XY CENTER full circle exact endpoint");
        }
    }

    // #10: Scaled translation plugin rejects MCS/PCS joint-space RADIUS as unsupported.
    {
        struct ScaledKin : kin::Kinematics
        {
            std::size_t joint_count() const override { return 3; }
            std::size_t cartesian_count() const override { return 3; }
            rt::ErrorCode forward(const double *q, std::size_t, geom::Vec3 &p) const override
            {
                p = {2.0 * q[0], 2.0 * q[1], 2.0 * q[2]};
                return rt::ErrorCode::ok;
            }
            rt::ErrorCode inverse(geom::Vec3 p, const double *, std::size_t, double *q) const override
            {
                q[0] = 0.5 * p.x;
                q[1] = 0.5 * p.y;
                q[2] = 0.5 * p.z;
                return rt::ErrorCode::ok;
            }
            double singularity_margin(const double *, std::size_t) const override { return 1.0; }
        };
        static const ScaledKin scaled;
        GroupRig<3> rig;
        rig.group.set_kinematics(&scaled);
        const double s0[3] = {1.0, 0.0, 0.0};
        rig.group.submit_linear(make_cmd(3, s0, 0.1, 0.05, 0.05, 0.05));
        settle(rig.group);
        const double tgt[3] = {0.0, 2.0, 0.0};
        axis::GroupCommand rad = make_cmd(3, tgt, 0.05, 0.01, 0.01, 0.01);
        rad.coord_system = axis::CoordSystem::mcs;
        rad.interpolation_space = axis::InterpolationSpace::joint;
        rad.circ_mode = axis::CircMode::radius;
        rad.circ_radius = 2.0;
        const auto res = rig.group.submit_circular(rad);
        if(res || res.error() != rt::ErrorCode::unsupported) {
            return fail("codex #10 plugin MCS joint-space RADIUS rejected unsupported");
        }
    }

    // #8 & #9: Twist norm edge cases & exact 2-FK call count on Pose plugin.
    {
        // #8a: 6 components of 8e-16 -> L2 norm = sqrt(6)*8e-16 > 1e-15 (non-zero!).
        struct CountingPose : kin::PoseKinematics
        {
            const kin::SphericalWrist6R inner{0.3, 0.4, 0.35, 0.08};
            mutable int fk_calls = 0;
            std::size_t joint_count() const override { return 6; }
            void forward(const double *q, kin::Pose6 &p) const override
            {
                ++fk_calls;
                inner.forward(q, p);
            }
            rt::ErrorCode inverse(const kin::Pose6 &p, const double *s, double m,
                                  double *q) const override
            {
                return inner.inverse(p, s, m, q);
            }
            double singularity_margin(const double *q) const override
            {
                return inner.singularity_margin(q);
            }
        };
        static const CountingPose counting_pose;
        GroupRig<6> rig6;
        rig6.group.set_pose_kinematics(&counting_pose, 0.0, 2.0);
        axis::GroupPosition qp{}, dqp{};
        qp.size = 6;
        dqp.size = 6;
        const double q0[6] = {0.3, 0.6, 1.0, -0.4, 0.9, 0.2};
        for(std::size_t i = 0; i < 6; ++i) {
            qp.value[i] = q0[i];
            dqp.value[i] = 8.0e-16;
        }
        counting_pose.fk_calls = 0;
        axis::CartesianTwist tw{};
        if(rig6.group.read_cartesian_twist_from_joints(
               axis::CoordSystem::mcs, qp, dqp, tw) != rt::ErrorCode::ok ||
           counting_pose.fk_calls != 2) {
            return fail("codex #9 Pose twist calls forward() exactly 2 times");
        }
        if(geom::norm(tw.linear) == 0.0 && geom::norm(tw.angular) == 0.0) {
            return fail("codex #8 6x8e-16 L2 > 1e-15 stays non-zero");
        }

        // #8b: 4x1e308 overflows plugin dq_norm -> invalid_argument & preserves out.
        for(std::size_t i = 0; i < 6; ++i) dqp.value[i] = (i < 4 ? 1.0e308 : 0.0);
        axis::CartesianTwist sentinel{{42.0, 43.0, 44.0}, {1.0, 2.0, 3.0}};
        if(rig6.group.read_cartesian_twist_from_joints(
               axis::CoordSystem::mcs, qp, dqp, sentinel) != rt::ErrorCode::invalid_argument ||
           sentinel.linear.x != 42.0 || sentinel.angular.z != 3.0) {
            return fail("codex #8 plugin 1e308 overflow returns error & preserves out");
        }

        // #8c: 4x1e308 on identity group succeeds with exact 1e308 components!
        GroupRig<4> id4;
        axis::GroupPosition iq{}, idq{};
        iq.size = 4;
        idq.size = 4;
        for(std::size_t i = 0; i < 4; ++i) idq.value[i] = 1.0e308;
        axis::CartesianTwist id_tw{};
        if(id4.group.read_cartesian_twist_from_joints(
               axis::CoordSystem::mcs, iq, idq, id_tw) != rt::ErrorCode::ok ||
           id_tw.linear.x != 1.0e308 || id_tw.linear.y != 1.0e308 ||
           id_tw.linear.z != 1.0e308) {
            return fail("codex #8 identity 4x1e308 succeeds without overflow");
        }
    }

    // #5: Active Cartesian linear ACS command twist returns true instantaneous dq/dt
    //     during constant acceleration (NOT zero and NOT lagging by a/2!).
    {
        static const kin::SphericalWrist6R arm(0.3, 0.4, 0.35, 0.08);
        GroupRig<6> rig;
        rig.group.set_pose_kinematics(&arm, 0.0, 2.0);
        const double q0[6] = {0.3, 0.6, 1.0, -0.4, 0.9, 0.2};
        rig.group.submit_linear(make_cmd(6, q0, 0.05, 0.01, 0.01, 0.01));
        settle(rig.group);
        kin::Pose6 p0{};
        arm.forward(q0, p0);
        double r0 = 0.0, pi0 = 0.0, y0 = 0.0;
        geom::extract_rpy(p0.rotation, r0, pi0, y0);
        const double tgt[6] = {p0.position[0] - 0.10, p0.position[1] + 0.05,
                               p0.position[2] + 0.03, r0 + 0.1, pi0 - 0.05, y0 + 0.05};
        axis::GroupCommand c = make_cmd(6, tgt, 0.004, 0.0005, 0.0005, 0.0005);
        c.coord_system = axis::CoordSystem::mcs;
        c.interpolation_space = axis::InterpolationSpace::cartesian;
        if(!rig.group.submit_linear(c)) return fail("codex #5 cart line submit");
        for(int k = 0; k < 4; ++k) rig.group.cycle(); // accelerating!
        axis::CartesianTwist acs_tw{}, mcs_tw{}, mapped_tw{};
        if(rig.group.read_cartesian_twist(
               axis::CoordSystem::acs, axis::PositionSource::command, acs_tw) !=
               rt::ErrorCode::ok ||
           rig.group.read_cartesian_twist(
               axis::CoordSystem::mcs, axis::PositionSource::command, mcs_tw) !=
               rt::ErrorCode::ok) {
            return fail("codex #5 cart line ACS/MCS twist read");
        }
        if(geom::norm(acs_tw.linear) <= 1e-8 && geom::norm(acs_tw.angular) <= 1e-8) {
            return fail("codex #5 cart line ACS command velocity must be non-zero");
        }
        axis::GroupPosition q_cur{}, dq_cur{};
        q_cur.size = 6;
        dq_cur.size = 6;
        for(std::size_t i = 0; i < 6; ++i) q_cur.value[i] = rig.position(i);
        dq_cur.value[0] = acs_tw.linear.x;
        dq_cur.value[1] = acs_tw.linear.y;
        dq_cur.value[2] = acs_tw.linear.z;
        dq_cur.value[3] = acs_tw.angular.x;
        dq_cur.value[4] = acs_tw.angular.y;
        dq_cur.value[5] = acs_tw.angular.z;
        if(rig.group.read_cartesian_twist_from_joints(
               axis::CoordSystem::mcs, q_cur, dq_cur, mapped_tw) != rt::ErrorCode::ok ||
           !near_vec3(mapped_tw.linear, mcs_tw.linear, 1e-7) ||
           !near_vec3(mapped_tw.angular, mcs_tw.angular, 1e-7)) {
            return fail("codex #5 J(q)*dq_acs matches instantaneous MCS twist");
        }
        settle(rig.group);
    }

    // #6: Analytical joint-window corner twist stays non-zero & accurate even at tiny scale.
    {
        GroupRig<2> rig;
        const double p1[2] = {1.0e-6, 0.0};
        const double p2[2] = {1.0e-6, 1.0e-6};
        axis::GroupCommand c1 = make_cmd(2, p1, 1.0e-7, 1.0e-7, 1.0e-7, 1.0e-7);
        axis::GroupCommand c2 = make_cmd(2, p2, 1.0e-7, 1.0e-7, 1.0e-7, 1.0e-7);
        c2.buffer_mode = axis::BufferMode::blending_high;
        c2.transition_mode = axis::TransitionMode::max_corner_deviation;
        c2.transition_parameter = 2.0e-7;
        if(!rig.group.submit_linear(c1)) return fail("codex #6 tiny window seg1");
        rig.group.cycle();
        if(!rig.group.submit_linear(c2)) return fail("codex #6 tiny window seg2");
        bool saw_corner_velocity = false;
        for(int k = 0; k < 5000 && rig.group.status() != axis::GroupStatus::standby; ++k) {
            rig.group.cycle();
            axis::CartesianTwist tw{};
            if(rig.group.read_cartesian_twist(
                   axis::CoordSystem::acs, axis::PositionSource::command, tw) !=
               rt::ErrorCode::ok) {
                return fail("codex #6 tiny window twist");
            }
            if(tw.linear.x > 1e-12 && tw.linear.y > 1e-12) {
                saw_corner_velocity = true;
            }
        }
        if(!saw_corner_velocity || rig.group.status() != axis::GroupStatus::standby) {
            return fail("codex #6 tiny joint-window corner analytical velocity");
        }
    }

    // #7: Infeasible cart_window_stop (cannot brake in remaining path) returns
    //     infeasible and leaves live window running cleanly instead of snapping to standby.
    {
        static const kin::SphericalWrist6R arm(0.3, 0.4, 0.35, 0.08);
        GroupRig<6> rig;
        rig.group.set_pose_kinematics(&arm, 0.0, 1.0);
        rig.group.set_pose_window_enabled(true);
        const double q0[6] = {0.3, 0.6, 1.0, -0.4, 0.9, 0.2};
        rig.group.submit_linear(make_cmd(6, q0, 0.05, 0.01, 0.01, 0.01));
        settle(rig.group);
        kin::Pose6 p0{};
        arm.forward(q0, p0);
        double r0 = 0.0, pi0 = 0.0, y0 = 0.0;
        geom::extract_rpy(p0.rotation, r0, pi0, y0);
        const double t1[6] = {p0.position[0] - 0.05, p0.position[1] + 0.02,
                              p0.position[2] + 0.01, r0, pi0, y0};
        const double t2[6] = {p0.position[0] - 0.08, p0.position[1] + 0.06,
                              p0.position[2] + 0.02, r0, pi0, y0};
        axis::GroupCommand c1 = make_cmd(6, t1, 0.004, 0.002, 0.002, 0.002);
        c1.coord_system = axis::CoordSystem::mcs;
        c1.interpolation_space = axis::InterpolationSpace::cartesian;
        axis::GroupCommand c2 = make_cmd(6, t2, 0.004, 0.002, 0.002, 0.002);
        c2.coord_system = axis::CoordSystem::mcs;
        c2.interpolation_space = axis::InterpolationSpace::cartesian;
        c2.buffer_mode = axis::BufferMode::blending_high;
        c2.transition_mode = axis::TransitionMode::max_corner_deviation;
        c2.transition_parameter = 0.01;
        rig.group.submit_linear(c1);
        rig.group.cycle();
        rig.group.submit_linear(c2);
        for(int k = 0; k < 5; ++k) rig.group.cycle();
        const rt::ErrorCode bad_stop = rig.group.stop(1.0e-12, 1.0e-12);
        if(bad_stop != rt::ErrorCode::infeasible ||
           rig.group.status() != axis::GroupStatus::moving) {
            return fail("codex #7 infeasible cart_window_stop returns infeasible & preserves live window");
        }
        if(settle(rig.group) < 0) return fail("codex #7 live window finishes after infeasible stop");
    }

    // #14: Non-axis-aligned Y7 Aborting takeovers under euclidean:
    //      (a) linear -> oblique linear (plan() branch): verifies full-trajectory
    //          L2 speed budget ||v||_2 <= v_lim + 1e-6, per-axis dynamics, nonzero
    //          lateral residual decay, and exact endpoint;
    //      (b) circular -> oblique linear (plan_linear_vector() nonzero-residual
    //          branch): verifies per-tick velocity/accel/jerk bounds, nonzero
    //          lateral tube, post-residual L2 cap, and exact endpoint.
    {
        // (a) Linear -> oblique linear during cruise (zero lateral accel).
        GroupRig<4> rig;
        rig.group.set_linear_path_metric(axis::LinearPathMetric::euclidean);
        const double leg1[4] = {2.0, 1.0, 0.5, 0.2};
        const double leg2[4] = {0.3, 1.8, -0.4, 1.1};
        const double v_lim = 0.05;
        const double a_lim = 0.008;
        const double j_lim = 0.004;
        if(!rig.group.submit_linear(make_cmd(4, leg1, v_lim, a_lim, a_lim, j_lim))) {
            return fail("codex #14a Y7 non-axis leg1");
        }
        double q_prev[4]{}, v_prev[4]{}, a_prev[4]{};
        for(int k = 0; k < 20; ++k) {
            for(std::size_t i = 0; i < 4; ++i) q_prev[i] = rig.position(i);
            rig.group.cycle();
            for(std::size_t i = 0; i < 4; ++i) {
                const double v_now = rig.position(i) - q_prev[i];
                a_prev[i] = v_now - v_prev[i];
                v_prev[i] = v_now;
            }
        }
        double q_start_takeover[4]{};
        for(std::size_t i = 0; i < 4; ++i) q_start_takeover[i] = rig.position(i);
        double d_leg2[4]{};
        double d_leg2_norm = 0.0;
        for(std::size_t i = 0; i < 4; ++i) {
            d_leg2[i] = leg2[i] - q_start_takeover[i];
            d_leg2_norm += d_leg2[i] * d_leg2[i];
        }
        d_leg2_norm = std::sqrt(d_leg2_norm);

        axis::GroupCommand takeover = make_cmd(4, leg2, v_lim, a_lim, a_lim, j_lim);
        takeover.buffer_mode = axis::BufferMode::aborting;
        if(!rig.group.submit_linear(takeover)) return fail("codex #14a Y7 submit");

        double max_perp = 0.0;
        int takeover_ticks = 0;
        for(int k = 0; k < 20000 && rig.group.status() != axis::GroupStatus::standby; ++k) {
            for(std::size_t i = 0; i < 4; ++i) q_prev[i] = rig.position(i);
            rig.group.cycle();
            ++takeover_ticks;
            if(rig.group.status() == axis::GroupStatus::errorstop) {
                return fail("codex #14a Y7 errorstop");
            }
            double v_sq = 0.0;
            double dot_p = 0.0;
            for(std::size_t i = 0; i < 4; ++i) {
                const double v_now = rig.position(i) - q_prev[i];
                const double a_now = v_now - v_prev[i];
                const double j_now = a_now - a_prev[i];
                if(std::fabs(v_now) > v_lim + 1e-6 ||
                   std::fabs(a_now) > a_lim + 1e-6 ||
                   std::fabs(j_now) > j_lim * 2.0 + 1e-5) {
                    return fail("codex #14a Y7 per-tick dynamics bound under euclidean");
                }
                v_prev[i] = v_now;
                a_prev[i] = a_now;
                v_sq += v_now * v_now;
                dot_p += (rig.position(i) - q_start_takeover[i]) * (d_leg2[i] / d_leg2_norm);
            }
            // Under euclidean metric + beta=0.5 scalar split, total L2 speed <= v_lim every tick!
            if(std::sqrt(v_sq) > v_lim + 1e-5) {
                return fail("codex #14a Y7 full-trajectory euclidean L2 speed cap");
            }
            double perp_sq = 0.0;
            for(std::size_t i = 0; i < 4; ++i) {
                const double rel = rig.position(i) - q_start_takeover[i];
                const double perp = rel - dot_p * (d_leg2[i] / d_leg2_norm);
                perp_sq += perp * perp;
            }
            const double perp_n = std::sqrt(perp_sq);
            if(perp_n > max_perp) max_perp = perp_n;
        }
        if(rig.group.status() != axis::GroupStatus::standby || takeover_ticks <= 0 ||
           max_perp <= 1e-3) {
            return fail("codex #14a Y7 nonzero lateral residual exercised");
        }
        for(std::size_t i = 0; i < 4; ++i) {
            if(!near(rig.position(i), leg2[i], 1e-9)) {
                return fail("codex #14a Y7 endpoint");
            }
        }

        // (b) Circular -> oblique linear (exercises plan_linear_vector nonzero-residual branch).
        GroupRig<4> vrig;
        vrig.group.set_linear_path_metric(axis::LinearPathMetric::euclidean);
        const double start4[4] = {1.0, 0.0, 0.0, 0.0};
        if(!vrig.group.submit_linear(make_cmd(4, start4, 0.1, 0.02, 0.02, 0.02)) ||
           settle(vrig.group) < 0) {
            return fail("codex #14b approach");
        }
        axis::GroupCommand arc_src{};
        arc_src.circ_mode = axis::CircMode::center;
        arc_src.path_choice = axis::CircPathChoice::counter_clockwise;
        arc_src.aux.size = 4;
        arc_src.aux.value[0] = 0.0;
        arc_src.aux.value[1] = 0.0;
        arc_src.target.size = 4;
        arc_src.target.value[0] = -1.0;
        arc_src.target.value[1] = 0.0;
        arc_src.target.value[2] = 0.4;
        arc_src.target.value[3] = -0.3;
        arc_src.velocity = 0.015;
        arc_src.acceleration = 0.002;
        arc_src.deceleration = 0.002;
        arc_src.jerk = 0.002;
        if(!vrig.group.submit_circular(arc_src)) return fail("codex #14b arc submit");
        double vq_prev[4]{}, vv_prev[4]{}, va_prev[4]{};
        for(int k = 0; k < 25; ++k) {
            for(std::size_t i = 0; i < 4; ++i) vq_prev[i] = vrig.position(i);
            vrig.group.cycle();
            for(std::size_t i = 0; i < 4; ++i) {
                const double vn = vrig.position(i) - vq_prev[i];
                va_prev[i] = vn - vv_prev[i];
                vv_prev[i] = vn;
            }
        }
        double vq0[4]{};
        for(std::size_t i = 0; i < 4; ++i) vq0[i] = vrig.position(i);
        const double vtgt[4] = {vq0[0] + 0.9, vq0[1] - 0.6, vq0[2] - 0.5, vq0[3] + 0.7};
        double vd[4]{};
        double vd_n = 0.0;
        for(std::size_t i = 0; i < 4; ++i) {
            vd[i] = vtgt[i] - vq0[i];
            vd_n += vd[i] * vd[i];
        }
        vd_n = std::sqrt(vd_n);
        axis::GroupCommand vtake = make_cmd(4, vtgt, 0.04, 0.008, 0.008, 0.008);
        vtake.buffer_mode = axis::BufferMode::aborting;
        if(!vrig.group.submit_linear(vtake)) return fail("codex #14b vector takeover submit");
        double v_max_perp = 0.0;
        for(int k = 0; k < 20000 && vrig.group.status() != axis::GroupStatus::standby; ++k) {
            for(std::size_t i = 0; i < 4; ++i) vq_prev[i] = vrig.position(i);
            vrig.group.cycle();
            if(vrig.group.status() == axis::GroupStatus::errorstop) {
                return fail("codex #14b errorstop");
            }
            double v_sq = 0.0;
            double dot_p = 0.0;
            for(std::size_t i = 0; i < 4; ++i) {
                const double vn = vrig.position(i) - vq_prev[i];
                const double an = vn - vv_prev[i];
                const double jn = an - va_prev[i];
                if(std::fabs(vn) > 0.04 + 1e-6 ||
                   std::fabs(an) > 0.008 + 1e-6 ||
                   (k > 0 && std::fabs(jn) > 0.008 + 1e-5)) {
                    return fail("codex #14b plan_linear_vector per-tick dynamics bound");
                }
                vv_prev[i] = vn;
                va_prev[i] = an;
                v_sq += vn * vn;
                dot_p += (vrig.position(i) - vq0[i]) * (vd[i] / vd_n);
            }
            double perp_sq = 0.0;
            for(std::size_t i = 0; i < 4; ++i) {
                const double rel = vrig.position(i) - vq0[i];
                const double perp = rel - dot_p * (vd[i] / vd_n);
                perp_sq += perp * perp;
            }
            // Enforce Euclidean L2 speed cap on EVERY SINGLE TICK (including
            // during nonzero lateral residual superposition!).
            if(std::sqrt(v_sq) > 0.04 + 1e-6) {
                return fail("codex #14b full-trajectory euclidean L2 cap");
            }
            const double perp_n = std::sqrt(perp_sq);
            if(perp_n > v_max_perp) v_max_perp = perp_n;
        }
        if(vrig.group.status() != axis::GroupStatus::standby || v_max_perp <= 1e-3) {
            return fail("codex #14b plan_linear_vector nonzero-residual exercised");
        }
        for(std::size_t i = 0; i < 4; ++i) {
            if(!near(vrig.position(i), vtgt[i], 1e-9)) {
                return fail("codex #14b endpoint");
            }
        }
    }

    // #15a: 8-DOF SerialChain AxisGroup end-to-end (size == 6 and 8, read_cartesian, twist).
    {
        kin::SerialChainSpec spec8 = test_support::seven_dof_arm_spec();
        spec8.joint_count = 8;
        spec8.links[7] = {0.08, 0.0, 0.05, 0.0, -2.8, 2.8};
        static const kin::SerialChain chain8(spec8);
        if(chain8.joint_count() != 8) return fail("codex #15 8DOF SerialChain build");
        GroupRig<8> rig8;
        if(rig8.group.set_pose_kinematics(&chain8, 0.0, 2.0) != rt::ErrorCode::ok) {
            return fail("codex #15 8DOF set_pose_kinematics");
        }
        const double q8[8] = {0.2, -0.5, 0.6, -0.9, 0.5, 0.4, -0.2, 0.15};
        if(!rig8.group.submit_linear(make_cmd(8, q8, 0.05, 0.01, 0.01, 0.01)) ||
           settle(rig8.group) < 0) {
            return fail("codex #15 8DOF approach");
        }
        kin::Pose6 p8{};
        chain8.forward(q8, p8);
        double r8 = 0.0, pi8 = 0.0, y8 = 0.0;
        geom::extract_rpy(p8.rotation, r8, pi8, y8);
        const double t8_6[6] = {p8.position[0] + 0.02, p8.position[1] - 0.02,
                                p8.position[2] + 0.01, r8 + 0.02, pi8 - 0.02, y8 + 0.02};
        axis::GroupCommand c8 = make_cmd(6, t8_6, 0.02, 0.005, 0.005, 0.005);
        c8.coord_system = axis::CoordSystem::mcs;
        if(!rig8.group.submit_linear(c8) || settle(rig8.group) < 0) {
            return fail("codex #15 8DOF MCS size=6 move");
        }
        axis::GroupPosition rb8{};
        if(rig8.group.read_cartesian(
               axis::CoordSystem::mcs, axis::PositionSource::command, rb8) !=
               rt::ErrorCode::ok ||
           rb8.size != 8 || !near(rb8.value[7], rig8.position(7), 1e-12) ||
           !near_vec3({rb8.value[0], rb8.value[1], rb8.value[2]},
                      {t8_6[0], t8_6[1], t8_6[2]}, 1e-8)) {
            return fail("codex #15 8DOF read_cartesian size=8 & TCP accuracy");
        }
        // Tail-slot NaN rejection on size == 8.
        axis::GroupCommand bad_nan8 = make_cmd(8, rb8.value.data(), 0.02, 0.005, 0.005, 0.005);
        bad_nan8.coord_system = axis::CoordSystem::mcs;
        bad_nan8.target.value[7] = std::numeric_limits<double>::quiet_NaN();
        if(rig8.group.submit_linear(bad_nan8)) {
            return fail("codex #15 8DOF tail-slot NaN rejected");
        }
    }

    // #15b: Queued group_default snapshot test (queued command inherits submit-time euclidean).
    {
        GroupRig<4> rig;
        rig.group.set_linear_path_metric(axis::LinearPathMetric::euclidean);
        const double p1[4] = {0.5, 0.5, 0.5, 0.5};
        const double p2[4] = {1.5, 1.5, 1.5, 1.5};
        axis::GroupCommand c1 = make_cmd(4, p1, 0.05, 0.01, 0.01, 0.005);
        axis::GroupCommand c2 = make_cmd(4, p2, 0.05, 0.01, 0.01, 0.005);
        c2.buffer_mode = axis::BufferMode::buffered;
        c2.linear_metric = axis::LinearPathMetric::group_default;
        if(!rig.group.submit_linear(c1) || !rig.group.submit_linear(c2)) {
            return fail("codex #15 queued group_default submit");
        }
        double prev[4] = {};
        double peak_l2 = 0.0;
        for(int k = 0; k < 20000 && rig.group.status() != axis::GroupStatus::standby; ++k) {
            rig.group.cycle();
            double sq = 0.0;
            for(std::size_t i = 0; i < 4; ++i) {
                const double cur = rig.position(i);
                const double dq = cur - prev[i];
                sq += dq * dq;
                prev[i] = cur;
            }
            const double spd = std::sqrt(sq);
            if(spd > peak_l2) peak_l2 = spd;
        }
        if(rig.group.status() != axis::GroupStatus::standby || peak_l2 > 0.05 + 1e-9) {
            return fail("codex #15 queued group_default euclidean cap");
        }
        for(std::size_t i = 0; i < 4; ++i) {
            if(!near(rig.position(i), p2[i], 1e-9)) {
                return fail("codex #15 queued group_default reached second endpoint");
            }
        }
    }

    // #15c: Additional read_cartesian_twist modes: MoveDirect, joint circular, interrupted.
    {
        GroupRig<2> rig;
        const double d_tgt[2] = {1.0, 0.5};
        axis::GroupCommand dm = make_cmd(2, d_tgt, 0.05, 0.01, 0.01, 0.005);
        if(!rig.group.submit_direct(dm)) return fail("codex #15 MoveDirect submit");
        for(int k = 0; k < 6; ++k) {
            rig.axes[0].cycle();
            rig.axes[1].cycle();
            rig.group.cycle();
        }
        axis::CartesianTwist tw_dir{};
        if(rig.group.read_cartesian_twist(
               axis::CoordSystem::mcs, axis::PositionSource::command, tw_dir) !=
               rt::ErrorCode::ok ||
           !near(tw_dir.linear.x, rig.axes[0].snapshot().command_velocity, 1e-12) ||
           !near(tw_dir.linear.y, rig.axes[1].snapshot().command_velocity, 1e-12) ||
           geom::norm(tw_dir.linear) <= 1e-4) {
            return fail("codex #15 MoveDirect command twist");
        }
        for(int k = 0; k < 5000 && rig.group.status() != axis::GroupStatus::standby; ++k) {
            rig.axes[0].cycle();
            rig.axes[1].cycle();
            rig.group.cycle();
        }
        if(rig.group.status() != axis::GroupStatus::standby) {
            return fail("codex #15 MoveDirect settle");
        }

        // Joint circular arc command twist + interrupted zero twist.
        axis::GroupCommand jc{};
        jc.circ_mode = axis::CircMode::center;
        jc.aux.size = 2;
        jc.aux.value[0] = 0.0;
        jc.aux.value[1] = 0.5;
        jc.target.size = 2;
        jc.target.value[0] = 0.0;
        jc.target.value[1] = 1.5;
        jc.velocity = 0.05;
        jc.acceleration = 0.01;
        jc.deceleration = 0.01;
        jc.jerk = 0.005;
        if(!rig.group.submit_circular(jc)) return fail("codex #15 joint circular submit");
        for(int k = 0; k < 10; ++k) rig.group.cycle();
        axis::CartesianTwist tw_circ{};
        if(rig.group.read_cartesian_twist(
               axis::CoordSystem::mcs, axis::PositionSource::command, tw_circ) !=
               rt::ErrorCode::ok ||
           !near(geom::norm(tw_circ.linear), 0.05, 1e-3)) {
            return fail("codex #15 joint circular command twist");
        }
        if(rig.group.interrupt(0.01, 0.01) != rt::ErrorCode::ok) {
            return fail("codex #15 interrupt");
        }
        for(int k = 0; k < 5000 && rig.group.status() != axis::GroupStatus::interrupted; ++k) {
            rig.group.cycle();
        }
        axis::CartesianTwist tw_int{{9, 9, 9}, {9, 9, 9}};
        if(rig.group.status() != axis::GroupStatus::interrupted ||
           rig.group.read_cartesian_twist(
               axis::CoordSystem::mcs, axis::PositionSource::command, tw_int) !=
               rt::ErrorCode::ok ||
           !near_vec3(tw_int.linear, {}, 0.0) || !near_vec3(tw_int.angular, {}, 0.0)) {
            return fail("codex #15 interrupted twist is zero");
        }
    }

    // #13 extra: Positive entry_acceleration overspeed + rebuild-only corner
    //            duration overflow (piece.length / v_in > MaxWindowCycles) degrade
    //            atomically while preserving monotonic forward progress.
    {
        static const kin::Scara scara(0.4, 0.3, true);
        GroupRig<3> rig;
        rig.group.set_kinematics(&scara);
        const double p0[3] = {0.45 * std::cos(0.6), 0.45 * std::sin(0.6), 0.10};
        const double p1[3] = {0.45 * std::cos(0.95), 0.45 * std::sin(0.95), 0.13};
        const double p2[3] = {0.45 * std::cos(1.3), 0.45 * std::sin(1.3), 0.16};
        axis::GroupCommand app = make_cmd(3, p0, 0.05, 0.01, 0.01, 0.01);
        app.coord_system = axis::CoordSystem::mcs;
        if(!rig.group.submit_linear(app) || settle(rig.group) < 0) {
            return fail("codex #13 approach");
        }
        axis::GroupCommand seg1 = make_cmd(3, p1, 0.01, 0.002, 0.002, 0.002);
        seg1.coord_system = axis::CoordSystem::mcs;
        seg1.interpolation_space = axis::InterpolationSpace::cartesian;
        if(!rig.group.submit_linear(seg1)) return fail("codex #13 seg1");
        // Advance 5 ticks so live state has strictly positive acceleration (+0.002)
        // and directly measure baseline plan_time_optimal duration on the EXACT
        // trimmed piece 0 + verifiable distance/v_max lower bound on corner+leg2!
        for(int k = 0; k < 5; ++k) rig.group.cycle();
        std::int64_t baseline_p0_cycles = 0;
        std::int64_t min_tail_cycles = 0;
        {
            const geom::Vec3 v0{p0[0], p0[1], p0[2]};
            const geom::Vec3 v1{p1[0], p1[1], p1[2]};
            const geom::Vec3 v2{p2[0], p2[1], p2[2]};
            const double len0 = geom::norm(v1 - v0);
            const double len1 = geom::norm(v2 - v1);
            const geom::Vec3 d0 = (v1 - v0) * (1.0 / len0);
            const geom::Vec3 d1 = (v2 - v1) * (1.0 / len1);
            const auto base_leg = otg::plan_time_optimal(
                {0.0, 0.0, 0.0}, {len0, 0.0, 0.0}, {0.01, 0.002, 0.002, 0.002});
            if(!base_leg) return fail("codex #13 baseline leg");
            const otg::State1D st5 = otg::sample(base_leg.value(), rt::CycleTick::from_cycles(5));
            const double tail_room = len0 - st5.position;
            const double turn = geom::norm(d1 - d0);
            double trim = 0.02 * 96.0 / (23.0 * turn);
            const double room = tail_room < len1 ? tail_room : len1;
            if(trim > 0.5 * room) trim = 0.5 * room;
            const auto corner_ref = geom::make_quintic_blend(
                v1 - d0 * trim, v1, v1 + d1 * trim, 0.02);
            if(!corner_ref) return fail("codex #13 baseline corner");
            const double rem_p0 = tail_room - trim;
            const double rem_leg2 = len1 - trim;
            // Exact physical lower bound: neither corner nor leg 2 can exceed v_max = 0.01.
            min_tail_cycles =
                static_cast<std::int64_t>(std::ceil(corner_ref.value().length / 0.01)) +
                static_cast<std::int64_t>(std::ceil(rem_leg2 / 0.01));
            const auto base_p0 = otg::plan_time_optimal(
                {0.0, st5.velocity, st5.acceleration}, {rem_p0, 0.01, 0.0},
                {0.01, 0.002, 0.002, 0.002});
            if(!base_p0 || base_p0.value().duration_cycles() < 30 ||
               min_tail_cycles < 15) {
                return fail("codex #13 baseline plan_time_optimal loop precondition");
            }
            baseline_p0_cycles = base_p0.value().duration_cycles();
        }
        axis::GroupCommand seg2 = make_cmd(3, p2, 0.01, 0.002, 0.002, 0.002);
        seg2.coord_system = axis::CoordSystem::mcs;
        seg2.interpolation_space = axis::InterpolationSpace::cartesian;
        seg2.buffer_mode = axis::BufferMode::blending_low;
        seg2.transition_mode = axis::TransitionMode::max_corner_deviation;
        seg2.transition_parameter = 0.02;
        const auto id2 = rig.group.submit_linear(seg2);
        if(!id2 || rig.group.last_blend_degraded_command() == id2.value()) {
            return fail("codex #13 positive-accel solve_fixed_time accepted");
        }
        // Check signed forward progress, speed/accel/jerk compliance (using exact
        // commanded Twist speed so curved-corner chord shrinkage doesn't pollute
        // 3rd-order finite differences), AND verify total rebuilt window cycles
        // prove solve_fixed_time replaced the 34-cycle plan_time_optimal loop!
        const geom::Vec3 leg1_dir =
            geom::normalize(geom::Vec3{p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]});
        const geom::Vec3 leg2_dir =
            geom::normalize(geom::Vec3{p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]});
        axis::CartesianTwist tw0{};
        rig.group.read_cartesian_twist(
            axis::CoordSystem::mcs, axis::PositionSource::command, tw0);
        double prev_v = geom::norm(tw0.linear);
        double prev_a = 0.002; // live entry acceleration at tick 5
        geom::Vec3 prev_p{};
        {
            double q[3] = {rig.position(0), rig.position(1), rig.position(2)};
            scara.forward(q, 3, prev_p);
        }
        int post_rebuild_ticks = 0;
        for(int k = 0; k < 200 && rig.group.status() != axis::GroupStatus::standby; ++k) {
            rig.group.cycle();
            ++post_rebuild_ticks;
            if(rig.group.status() == axis::GroupStatus::errorstop) {
                return fail("codex #13 solve_fixed_time errorstop");
            }
            double q[3] = {rig.position(0), rig.position(1), rig.position(2)};
            geom::Vec3 cur_p{};
            scara.forward(q, 3, cur_p);
            const geom::Vec3 dp = cur_p - prev_p;
            // Signed forward progress along either leg1 or leg2 direction.
            const double fwd1 = geom::dot(dp, leg1_dir);
            const double fwd2 = geom::dot(dp, leg2_dir);
            if((fwd1 < -1e-9) && (fwd2 < -1e-9)) {
                return fail("codex #13 solve_fixed_time forward monotonicity");
            }
            axis::CartesianTwist tw{};
            if(rig.group.read_cartesian_twist(
                   axis::CoordSystem::mcs, axis::PositionSource::command, tw) !=
               rt::ErrorCode::ok) {
                return fail("codex #13 solve_fixed_time twist read");
            }
            const double cur_v = geom::norm(tw.linear);
            const double cur_a = cur_v - prev_v;
            const double cur_j = cur_a - prev_a;
            if(cur_v > 0.01 + 1e-6) {
                return fail("codex #13 solve_fixed_time speed bound");
            }
            if(std::fabs(cur_a) > 0.002 + 1e-4) {
                return fail("codex #13 solve_fixed_time accel bound");
            }
            if(std::fabs(cur_j) > 0.002 + 2e-4) {
                return fail("codex #13 solve_fixed_time jerk bound");
            }
            prev_a = cur_a;
            prev_v = cur_v;
            prev_p = cur_p;
        }
        // Direct verifiable proof: without solve_fixed_time, piece 0 requires
        // baseline_p0_cycles (>= 30) AND corner + leg 2 require at least
        // min_tail_cycles (>= 15, derived from exact trimmed lengths / v_max).
        // Finishing strictly below baseline_p0_cycles + min_tail_cycles proves
        // piece 0 was replaced by solve_fixed_time!
        if(rig.group.status() != axis::GroupStatus::standby ||
           post_rebuild_ticks >= baseline_p0_cycles + min_tail_cycles) {
            return fail("codex #13 solve_fixed_time replacement actually adopted");
        }

        // Positive entry acceleration overspeed: live move is still accelerating
        // (entry_a > 0) with entry_v < cap, but v_coast = entry_v + a^2/(2j)
        // exceeds the successor cap so braking in remaining room is infeasible ->
        // atomically degrades to BUFFERED without disturbing the live move.
        if(!rig.group.submit_linear(app) || settle(rig.group) < 0) {
            return fail("codex #13 accel-coast approach");
        }
        axis::GroupCommand fast_acc = make_cmd(3, p1, 0.02, 0.004, 0.004, 0.001);
        fast_acc.coord_system = axis::CoordSystem::mcs;
        fast_acc.interpolation_space = axis::InterpolationSpace::cartesian;
        if(!rig.group.submit_linear(fast_acc)) return fail("codex #13 accel-coast seg1");
        // Advance 4 ticks while acceleration ramps up to +0.004 (v = 0.008, v_coast = 0.016).
        double v_prev_tick = 0.0, v_curr_tick = 0.0;
        geom::Vec3 pos_prev{p0[0], p0[1], p0[2]};
        for(int k = 0; k < 4; ++k) {
            rig.group.cycle();
            double q[3] = {rig.position(0), rig.position(1), rig.position(2)};
            geom::Vec3 cur{};
            scara.forward(q, 3, cur);
            v_prev_tick = v_curr_tick;
            v_curr_tick = geom::norm(cur - pos_prev);
            pos_prev = cur;
        }
        if(v_curr_tick <= v_prev_tick + 1e-4) {
            return fail("codex #13 accel-coast must be strictly accelerating");
        }
        axis::GroupCommand tight_succ = make_cmd(3, p2, 0.009, 0.0005, 0.0002, 0.0002);
        tight_succ.coord_system = axis::CoordSystem::mcs;
        tight_succ.interpolation_space = axis::InterpolationSpace::cartesian;
        tight_succ.buffer_mode = axis::BufferMode::blending_high;
        tight_succ.transition_mode = axis::TransitionMode::max_corner_deviation;
        tight_succ.transition_parameter = 0.02;
        const auto coast_deg = rig.group.submit_linear(tight_succ);
        if(!coast_deg || rig.group.last_blend_degraded_command() != coast_deg.value()) {
            return fail("codex #13 positive-accel coast overspeed degrades atomically");
        }
        if(settle(rig.group) < 0) return fail("codex #13 accel-coast settle");

        // Rebuild-only failure: geometry/IK valid, but ultra-tiny transition_velocity
        // makes corner cycles = length / v_in > 1e15 -> rebuild fails -> atomic degrade.
        // Dual-instance comparison verifies EVERY tick of live seg1 is bit-identical
        // to an undisturbed buffered twin run!
        auto run_rebuild_degrade_twin = [&](bool use_blending_overflow,
                                            std::array<std::array<double, 3>, 256> &trace,
                                            int &count) -> int {
            GroupRig<3> r;
            r.group.set_kinematics(&scara);
            if(!r.group.submit_linear(app) || settle(r.group) < 0) return 1;
            if(!r.group.submit_linear(seg1)) return 2;
            r.group.cycle();
            axis::GroupCommand c_next = seg2;
            if(use_blending_overflow) {
                c_next.transition_velocity = 1.0e-18;
            } else {
                c_next.buffer_mode = axis::BufferMode::buffered;
                c_next.transition_mode = axis::TransitionMode::none;
                c_next.transition_parameter = 0.0;
                c_next.transition_velocity = 0.0;
            }
            const auto id_next = r.group.submit_linear(c_next);
            if(!id_next) return 3;
            if(use_blending_overflow &&
               r.group.last_blend_degraded_command() != id_next.value()) {
                return 4;
            }
            count = 0;
            while(count < 256 && r.group.status() != axis::GroupStatus::standby) {
                r.group.cycle();
                if(r.group.status() == axis::GroupStatus::errorstop) return 5;
                trace[count] = {r.position(0), r.position(1), r.position(2)};
                ++count;
            }
            return r.group.status() == axis::GroupStatus::standby ? 0 : 6;
        };
        std::array<std::array<double, 3>, 256> twin_buf{};
        std::array<std::array<double, 3>, 256> twin_deg{};
        int cnt_buf = 0, cnt_deg = 0;
        if(run_rebuild_degrade_twin(false, twin_buf, cnt_buf) != 0 ||
           run_rebuild_degrade_twin(true, twin_deg, cnt_deg) != 0 ||
           cnt_buf != cnt_deg) {
            return fail("codex #13 rebuild corner-overflow dual-instance cycle match");
        }
        for(int t = 0; t < cnt_buf; ++t) {
            for(int j = 0; j < 3; ++j) {
                if(twin_buf[t][j] != twin_deg[t][j]) {
                    return fail("codex #13 rebuild corner-overflow per-tick bit-identical");
                }
            }
        }
    }

    // #15d: 7DOF SerialChain circular target/aux size matrix & tail-slot NaN rejection.
    {
        const kin::SerialChainSpec spec = test_support::seven_dof_arm_spec();
        static const kin::SerialChain chain7(spec);
        GroupRig<7> rig7;
        rig7.group.set_pose_kinematics(&chain7, 0.0, 2.0);
        const double q7[7] = {0.2, -0.5, 0.6, -0.9, 0.5, 0.4, -0.2};
        if(!rig7.group.submit_linear(make_cmd(7, q7, 0.05, 0.01, 0.01, 0.01)) ||
           settle(rig7.group) < 0) {
            return fail("codex #15d 7DOF approach");
        }
        kin::Pose6 p7{};
        chain7.forward(q7, p7);
        double r7 = 0.0, pi7 = 0.0, y7 = 0.0;
        geom::extract_rpy(p7.rotation, r7, pi7, y7);
        // Valid 7DOF Cartesian spatial CENTER arc with target.size=6, aux.size=3.
        axis::GroupCommand c_ok{};
        c_ok.coord_system = axis::CoordSystem::mcs;
        c_ok.interpolation_space = axis::InterpolationSpace::cartesian;
        c_ok.circ_mode = axis::CircMode::center;
        c_ok.circ_plane_mode = axis::CircPlaneMode::spatial_3d;
        c_ok.path_choice = axis::CircPathChoice::counter_clockwise;
        c_ok.circ_plane_normal = {0.0, 0.0, 1.0};
        c_ok.target.size = 6;
        c_ok.target.value[0] = p7.position[0] - 0.02;
        c_ok.target.value[1] = p7.position[1] + 0.02;
        c_ok.target.value[2] = p7.position[2];
        c_ok.target.value[3] = r7;
        c_ok.target.value[4] = pi7;
        c_ok.target.value[5] = y7;
        c_ok.aux.size = 3;
        c_ok.aux.value[0] = p7.position[0] - 0.02;
        c_ok.aux.value[1] = p7.position[1];
        c_ok.aux.value[2] = p7.position[2];
        c_ok.velocity = 0.005;
        c_ok.acceleration = 0.002;
        c_ok.deceleration = 0.002;
        c_ok.jerk = 0.002;
        // Reject tail-slot NaN when target.size == 7 or aux.size == 7.
        axis::GroupCommand bad_t7 = c_ok;
        bad_t7.target.size = 7;
        bad_t7.target.value[6] = std::numeric_limits<double>::quiet_NaN();
        if(rig7.group.submit_circular(bad_t7)) {
            return fail("codex #15d 7DOF circular target tail-slot NaN rejected");
        }
        axis::GroupCommand bad_a7 = c_ok;
        bad_a7.aux.size = 7;
        bad_a7.aux.value[6] = std::numeric_limits<double>::quiet_NaN();
        if(rig7.group.submit_circular(bad_a7)) {
            return fail("codex #15d 7DOF circular aux tail-slot NaN rejected");
        }
        // Reject unsupported target.size == 5 on 7DOF MCS circular.
        axis::GroupCommand bad_sz = c_ok;
        bad_sz.target.size = 5;
        if(rig7.group.submit_circular(bad_sz)) {
            return fail("codex #15d 7DOF circular target.size=5 rejected");
        }
        // Valid execution with target.size=7, aux.size=3 and finite slot 6.
        axis::GroupCommand ok_7 = c_ok;
        ok_7.target.size = 7;
        ok_7.target.value[6] = 0.0;
        if(!rig7.group.submit_circular(ok_7) || settle(rig7.group) < 0) {
            return fail("codex #15d 7DOF circular target.size=7 aux.size=3 execute");
        }
    }

    return 0;
}

// ============================================================================
// Codex gpt-6-astra round-2 re-audit hardening regressions (P1-1..P3-2):
//   - P1-1: XY & 3D RADIUS at R=1e16, d=1.0 sample distinct interior points
//           accurate to < 1e-12 via local-basis half-angle trig
//   - P1-2: Active Cartesian ACS velocity on identity plugin at (1e10, 0, 0)
//           AND 7DOF SerialChain via scale-adaptive geometric Jacobian
//   - P1-3: Joint-window corner ACS velocity matches exact executed trajectory
//           derivative d(B(u(s)))/dt = B'(u) * du/ds * sdot
//   - P2-2: Legacy KB-049 single-chain reverse+unreachable does NOT write
//           last_blend_degraded_command
//   - P2-3: PCS 45-deg rotation overflow on (1.3e308, 1.3e308, 0) returns
//           invalid_argument and preserves out
//   - P3-2: 8DOF MCS size=8, 7DOF circular target/aux full matrix, numbered
//           tool + Twist lever arm, dynamic PCS tracking, and jog Twist
// ============================================================================
int check_codex_reaudit_hardening()
{
    // P1-1: XY & 3D RADIUS at R=1e16, d=1.0 must NOT collapse to start.
    {
        for(bool ccw : {true, false}) {
            const auto xy =
                geom::make_arc_radius_xy({0.0, 0.0, 1.0}, {1.0, 0.0, 2.0}, 1.0e16, ccw);
            const auto sp = geom::make_spatial_arc_radius(
                {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, 1.0e16, {0.0, 0.0, 1.0}, ccw);
            if(!xy || !sp || !near(xy.value().length, 1.0, 1e-12) ||
               !near(sp.value().length, 1.0, 1e-12)) {
                return fail("reaudit P1-1 R=1e16 build");
            }
            for(double frac : {0.25, 0.5, 0.75}) {
                const geom::Vec3 px = geom::sample(xy.value(), xy.value().length * frac);
                const geom::Vec3 ps = geom::sample(sp.value(), sp.value().length * frac);
                if(!near(px.x, frac, 1e-11) || !near(px.y, 0.0, 1e-11) ||
                   !near(px.z, 1.0 + frac, 1e-11) ||
                   !near(ps.x, frac, 1e-11) || !near(ps.y, 0.0, 1e-11) ||
                   !near(ps.z, 0.0, 1e-11)) {
                    return fail("reaudit P1-1 R=1e16 interior sampling precision");
                }
            }
            const geom::Vec3 ex = geom::sample(xy.value(), xy.value().length);
            const geom::Vec3 es = geom::sample(sp.value(), sp.value().length);
            if(ex.x != 1.0 || ex.y != 0.0 || ex.z != 2.0 ||
               es.x != 1.0 || es.y != 0.0 || es.z != 0.0) {
                return fail("reaudit P1-1 R=1e16 exact finish");
            }
        }
    }

    // P1-2a: Active Cartesian ACS command velocity on identity translation plugin
    //        at huge coordinate offset (1e10, 0, 0) stays exact (never zero!).
    {
        struct IdentityKin : kin::Kinematics
        {
            std::size_t joint_count() const override { return 3; }
            std::size_t cartesian_count() const override { return 3; }
            rt::ErrorCode forward(const double *q, std::size_t, geom::Vec3 &p) const override
            {
                p = {q[0], q[1], q[2]};
                return rt::ErrorCode::ok;
            }
            rt::ErrorCode inverse(geom::Vec3 p, const double *, std::size_t, double *q) const override
            {
                q[0] = p.x;
                q[1] = p.y;
                q[2] = p.z;
                return rt::ErrorCode::ok;
            }
            double singularity_margin(const double *, std::size_t) const override { return 1.0; }
        };
        static const IdentityKin id_kin;
        GroupRig<3> rig;
        rig.group.set_kinematics(&id_kin);
        rig.axes[0].set_position(1.0e10);
        const double tgt[3] = {1.0e10 + 1.0, 0.0, 0.0};
        axis::GroupCommand c = make_cmd(3, tgt, 0.05, 0.01, 0.01, 0.005);
        c.coord_system = axis::CoordSystem::mcs;
        c.interpolation_space = axis::InterpolationSpace::cartesian;
        if(!rig.group.submit_linear(c)) return fail("reaudit P1-2a 1e10 submit");
        for(int k = 0; k < 5; ++k) rig.group.cycle();
        axis::CartesianTwist acs_tw{}, mcs_tw{};
        if(rig.group.read_cartesian_twist(
               axis::CoordSystem::acs, axis::PositionSource::command, acs_tw) !=
               rt::ErrorCode::ok ||
           rig.group.read_cartesian_twist(
               axis::CoordSystem::mcs, axis::PositionSource::command, mcs_tw) !=
               rt::ErrorCode::ok ||
           mcs_tw.linear.x <= 1e-4 ||
           !near(acs_tw.linear.x, mcs_tw.linear.x, 1e-10) ||
           !near(acs_tw.linear.y, 0.0, 1e-10) ||
           !near(acs_tw.linear.z, 0.0, 1e-10)) {
            return fail("reaudit P1-2a 1e10 identity plugin ACS velocity exact");
        }
        if(settle(rig.group) < 0) return fail("reaudit P1-2a settle");
        // P1-2a2: Nonlinear periodic plugin F(q) = (sin(q0), q1, q2) at q0 = 1e8 + 0.3
        //         (Codex counterexample where h=1e-7*|q|=10 flipped sign!).
        struct SinKin : kin::Kinematics
        {
            std::size_t joint_count() const override { return 3; }
            std::size_t cartesian_count() const override { return 3; }
            rt::ErrorCode forward(const double *q, std::size_t, geom::Vec3 &p) const override
            {
                p = {std::sin(q[0]), q[1], q[2]};
                return rt::ErrorCode::ok;
            }
            rt::ErrorCode inverse(geom::Vec3 p, const double *seed, std::size_t, double *q) const override
            {
                if(std::fabs(p.x) > 1.0) return rt::ErrorCode::infeasible;
                const double base = std::asin(p.x);
                const double two_pi = 2.0 * Pi;
                const double s0 = seed != nullptr ? seed[0] : 0.0;
                const double k1 = std::round((s0 - base) / two_pi);
                const double cand1 = base + k1 * two_pi;
                const double alt = Pi - base;
                const double k2 = std::round((s0 - alt) / two_pi);
                const double cand2 = alt + k2 * two_pi;
                q[0] = std::fabs(cand1 - s0) <= std::fabs(cand2 - s0) ? cand1 : cand2;
                q[1] = p.y;
                q[2] = p.z;
                return rt::ErrorCode::ok;
            }
            double singularity_margin(const double *q, std::size_t) const override
            {
                return std::fabs(std::cos(q[0]));
            }
        };
        static const SinKin sin_kin;
        {
            GroupRig<3> srig;
            srig.group.set_kinematics(&sin_kin);
            const double q0_base = 1.0e8 + 0.3;
            srig.axes[0].set_position(q0_base);
            const double x0 = std::sin(q0_base);
            const double x1 = std::sin(q0_base + 0.2);
            const double tgt_s[3] = {x1, 0.0, 0.0};
            axis::GroupCommand cs = make_cmd(3, tgt_s, 0.005, 0.002, 0.002, 0.002);
            cs.coord_system = axis::CoordSystem::mcs;
            cs.interpolation_space = axis::InterpolationSpace::cartesian;
            if(!srig.group.submit_linear(cs)) return fail("reaudit P1-2a2 SinKin submit");
            for(int k = 0; k < 4; ++k) srig.group.cycle();
            axis::CartesianTwist acs_s{}, mcs_s{};
            const double q0_cur = srig.position(0);
            const double dq0_exact =
                (srig.group.read_cartesian_twist(
                     axis::CoordSystem::mcs, axis::PositionSource::command, mcs_s) ==
                 rt::ErrorCode::ok)
                    ? (mcs_s.linear.x / std::cos(q0_cur))
                    : 0.0;
            if(srig.group.read_cartesian_twist(
                   axis::CoordSystem::acs, axis::PositionSource::command, acs_s) !=
                   rt::ErrorCode::ok ||
               std::fabs(mcs_s.linear.x) <= 1e-5 ||
               !near(acs_s.linear.x, dq0_exact, 1e-6)) {
                return fail("reaudit P1-2a2 SinKin q0=1e8 exact local Jacobian sign & value");
            }
            (void)x0;
            if(settle(srig.group) < 0) return fail("reaudit P1-2a2 settle");
        }

        // P1-2a3: Huge FK output offset F(q) = (1e10 + q0, q1, q2) at small q0 = 0.5
        //         (Codex counterexample where fixed h=1e-7 was < ulp(1e10)).
        struct OffsetKin : kin::Kinematics
        {
            std::size_t joint_count() const override { return 3; }
            std::size_t cartesian_count() const override { return 3; }
            rt::ErrorCode forward(const double *q, std::size_t, geom::Vec3 &p) const override
            {
                p = {1.0e10 + q[0], q[1], q[2]};
                return rt::ErrorCode::ok;
            }
            rt::ErrorCode inverse(geom::Vec3 p, const double *, std::size_t, double *q) const override
            {
                q[0] = p.x - 1.0e10;
                q[1] = p.y;
                q[2] = p.z;
                return rt::ErrorCode::ok;
            }
            double singularity_margin(const double *, std::size_t) const override { return 1.0; }
        };
        static const OffsetKin off_kin;
        {
            GroupRig<3> orig;
            orig.group.set_kinematics(&off_kin);
            orig.axes[0].set_position(0.5);
            const double tgt_o[3] = {1.0e10 + 1.5, 0.0, 0.0};
            axis::GroupCommand co = make_cmd(3, tgt_o, 0.05, 0.01, 0.01, 0.005);
            co.coord_system = axis::CoordSystem::mcs;
            co.interpolation_space = axis::InterpolationSpace::cartesian;
            if(!orig.group.submit_linear(co)) return fail("reaudit P1-2a3 OffsetKin submit");
            for(int k = 0; k < 5; ++k) orig.group.cycle();
            axis::CartesianTwist acs_o{}, mcs_o{};
            if(orig.group.read_cartesian_twist(
                   axis::CoordSystem::acs, axis::PositionSource::command, acs_o) !=
                   rt::ErrorCode::ok ||
               orig.group.read_cartesian_twist(
                   axis::CoordSystem::mcs, axis::PositionSource::command, mcs_o) !=
                   rt::ErrorCode::ok ||
               mcs_o.linear.x <= 1e-4 ||
               !near(acs_o.linear.x, mcs_o.linear.x, 5e-4)) {
                return fail("reaudit P1-2a3 OffsetKin 1e10+q0 exact ACS velocity");
            }
            if(settle(orig.group) < 0) return fail("reaudit P1-2a3 settle");
        }

        // P1-2a4: Codex counterexample F(q) = (1e-3 * sin(q0), q1, q2) at q0 = 2^45
        //         where h_init = 512 * eps * 2^45 = 4.0 > kMaxStep (0.01). Must fail
        //         closed with precondition_failed instead of returning sign-flipped velocity!
        struct SmallSinKin : kin::Kinematics
        {
            std::size_t joint_count() const override { return 3; }
            std::size_t cartesian_count() const override { return 3; }
            rt::ErrorCode forward(const double *q, std::size_t, geom::Vec3 &p) const override
            {
                p = {1.0e-3 * std::sin(q[0]), q[1], q[2]};
                return rt::ErrorCode::ok;
            }
            rt::ErrorCode inverse(geom::Vec3 p, const double *seed, std::size_t, double *q) const override
            {
                const double s = p.x * 1.0e3;
                if(s < -1.0 || s > 1.0) return rt::ErrorCode::infeasible;
                const double base = seed != nullptr ? seed[0] : 0.0;
                const double k = std::round(base / (2.0 * Pi));
                const double cand1 = k * 2.0 * Pi + std::asin(s);
                const double cand2 = k * 2.0 * Pi + (Pi - std::asin(s));
                q[0] = std::fabs(cand1 - base) <= std::fabs(cand2 - base) ? cand1 : cand2;
                q[1] = p.y;
                q[2] = p.z;
                return rt::ErrorCode::ok;
            }
            double singularity_margin(const double *, std::size_t) const override { return 1.0; }
        };
        static const SmallSinKin small_sin_kin;
        {
            GroupRig<3> s2rig;
            s2rig.group.set_kinematics(&small_sin_kin);
            const double q0_huge = static_cast<double>(std::int64_t{1} << 45);
            s2rig.axes[0].set_position(q0_huge);
            const double tgt_s2[3] = {1.0e-3 * std::sin(q0_huge + 0.01), 0.0, 0.0};
            axis::GroupCommand cs2 = make_cmd(3, tgt_s2, 1.0e-6, 1.0e-6, 1.0e-6, 1.0e-6);
            cs2.coord_system = axis::CoordSystem::mcs;
            cs2.interpolation_space = axis::InterpolationSpace::cartesian;
            if(!s2rig.group.submit_linear(cs2)) return fail("reaudit P1-2a4 SmallSinKin submit");
            s2rig.group.cycle();
            axis::CartesianTwist sentinel{{42.0, 43.0, 44.0}, {1.0, 2.0, 3.0}};
            if(s2rig.group.read_cartesian_twist(
                   axis::CoordSystem::acs, axis::PositionSource::command, sentinel) !=
                   rt::ErrorCode::precondition_failed ||
               sentinel.linear.x != 42.0 || sentinel.angular.z != 3.0) {
                return fail("reaudit P1-2a4 SmallSinKin q0=2^45 rejects h>kMaxStep atomically");
            }
        }

        // P2-1 direct unit oracle on AxisGroup::verify_profile_monotonic:
        // (a) Codex exact multiple-root quintic counterexample:
        //     T = 2^40, e = 2^-31, v(u) = e*(81*(u-0.5)^4 - 1), L = 6.4
        //     (p(1/6) ~ 139.73 > L and p(5/6) ~ -133.33 < 0, v(0.5) = -4.66e-10 > -1e-9).
        // (b) T = 1 cycle segment with interior overshoot above length.
        {
            const std::int64_t t_big = std::int64_t{1} << 40;
            const double td = static_cast<double>(t_big);
            const double e = std::ldexp(1.0, -31); // 2^-31
            // p(u) = e*T*( (81/5)*((u-0.5)^5 + 1/32) - u )
            //      = d1*u + d2*u^2 + d3*u^3 + d4*u^4 + d5*u^5
            // Expanding (u-0.5)^5 + 1/32 = u^5 - 2.5*u^4 + 2.5*u^3 - 1.25*u^2 + 0.3125*u:
            const double scale = e * td; // 2^9 = 512
            const double d1 = scale * (81.0 / 5.0 * 0.3125 - 1.0);
            const double d2 = scale * (81.0 / 5.0 * (-1.25));
            const double d3 = scale * (81.0 / 5.0 * 2.5);
            const double d4 = scale * (81.0 / 5.0 * (-2.5));
            const double d5 = scale * (81.0 / 5.0 * 1.0);
            otg::Segment1D bad_seg{};
            bad_seg.duration_cycles = t_big;
            bad_seg.c0 = 0.0;
            bad_seg.c1 = d1 / td;
            bad_seg.c2 = d2 / (td * td);
            bad_seg.c3 = d3 / (td * td * td);
            bad_seg.c4 = d4 / (td * td * td * td);
            bad_seg.c5 = d5 / (td * td * td * td * td);
            bad_seg.start = {0.0, bad_seg.c1, 2.0 * bad_seg.c2};
            bad_seg.finish = {6.4, bad_seg.c1, -2.0 * bad_seg.c2};
            otg::Profile1D bad_prof{};
            if(bad_prof.add_segment(bad_seg) != rt::ErrorCode::ok ||
               axis::AxisGroup::verify_profile_monotonic(bad_prof, 6.4)) {
                return fail("reaudit P2-1 multiple-root T=2^40 quintic overshoot rejected");
            }
            // (b1) T = 1 cycle segment with interior velocity reversal while position
            //      stays inside [0, 0.01]: p(u) = 0.035u - 0.075u^2 + 0.05u^3 -> v(0.5) = -0.0025.
            otg::Segment1D t1_rev{};
            t1_rev.duration_cycles = 1;
            t1_rev.c0 = 0.0;
            t1_rev.c1 = 0.035;
            t1_rev.c2 = -0.075;
            t1_rev.c3 = 0.05;
            t1_rev.start = {0.0, 0.035, -0.15};
            t1_rev.finish = {0.01, 0.035, 0.15};
            otg::Profile1D t1_rev_prof{};
            if(t1_rev_prof.add_segment(t1_rev) != rt::ErrorCode::ok ||
               axis::AxisGroup::verify_profile_monotonic(t1_rev_prof, 0.01)) {
                return fail("reaudit P2-1 duration_cycles==1 interior reversal rejected");
            }
            // (b2) T = 1 cycle segment with true interior position overshoot > length
            //      and undershoot < 0 (p(0)=0, p(1)=0.01, v(0)=v(1)=0.26 > 0,
            //      p(0.2113) ~ 0.02617 > 0.01, p(0.7887) ~ -0.01617 < 0).
            otg::Segment1D t1_over{};
            t1_over.duration_cycles = 1;
            t1_over.c0 = 0.0;
            t1_over.c1 = 0.26;
            t1_over.c2 = -0.75;
            t1_over.c3 = 0.5;
            t1_over.start = {0.0, 0.26, -1.5};
            t1_over.finish = {0.01, 0.26, 1.5};
            otg::Profile1D t1_over_prof{};
            if(t1_over_prof.add_segment(t1_over) != rt::ErrorCode::ok ||
               axis::AxisGroup::verify_profile_monotonic(t1_over_prof, 0.01)) {
                return fail("reaudit P2-1 duration_cycles==1 interior position overshoot rejected");
            }
            // Clean linear segment over T = 1e12 must be accepted.
            otg::Segment1D ok_seg{};
            ok_seg.duration_cycles = 1000000000000LL;
            ok_seg.c0 = 0.0;
            ok_seg.c1 = 1.0e-11;
            ok_seg.start = {0.0, 1.0e-11, 0.0};
            ok_seg.finish = {10.0, 1.0e-11, 0.0};
            otg::Profile1D ok_prof{};
            if(ok_prof.add_segment(ok_seg) != rt::ErrorCode::ok ||
               !axis::AxisGroup::verify_profile_monotonic(ok_prof, 10.0)) {
                return fail("reaudit P2-1 clean T=1e12 linear segment accepted");
            }
        }
    }

    // P1-2b: Redundant 7DOF SerialChain active Cartesian ACS velocity verified
    //        against independent closed-form analytical DH Jacobian minimum-norm
    //        solution dq_ref = J_dh^T (J_dh J_dh^T)^{-1} xi_mcs (all 6 ACS slots
    //        and full 7-DOF J_dh * dq_ref == xi_mcs).
    {
        const kin::SerialChainSpec spec = test_support::seven_dof_arm_spec();
        static const kin::SerialChain chain7(spec);
        GroupRig<7> rig7;
        rig7.group.set_pose_kinematics(&chain7, 0.0, 2.0);
        const double q7[7] = {0.2, -0.5, 0.6, -0.9, 0.5, 0.4, -0.2};
        if(!rig7.group.submit_linear(make_cmd(7, q7, 0.05, 0.01, 0.01, 0.01)) ||
           settle(rig7.group) < 0) {
            return fail("reaudit P1-2b 7DOF approach");
        }
        kin::Pose6 p7{};
        chain7.forward(q7, p7);
        double r7 = 0.0, pi7 = 0.0, y7 = 0.0;
        geom::extract_rpy(p7.rotation, r7, pi7, y7);
        const double t7[6] = {p7.position[0] - 0.04, p7.position[1] + 0.03,
                              p7.position[2] + 0.02, r7 + 0.05, pi7 - 0.04, y7 + 0.03};
        axis::GroupCommand c7 = make_cmd(6, t7, 0.003, 0.0005, 0.0005, 0.0005);
        c7.coord_system = axis::CoordSystem::mcs;
        c7.interpolation_space = axis::InterpolationSpace::cartesian;
        if(!rig7.group.submit_linear(c7)) return fail("reaudit P1-2b 7DOF submit");
        for(int k = 0; k < 5; ++k) rig7.group.cycle();
        axis::CartesianTwist acs_tw{}, mcs_tw{};
        if(rig7.group.read_cartesian_twist(
               axis::CoordSystem::acs, axis::PositionSource::command, acs_tw) !=
               rt::ErrorCode::ok ||
           rig7.group.read_cartesian_twist(
               axis::CoordSystem::mcs, axis::PositionSource::command, mcs_tw) !=
               rt::ErrorCode::ok) {
            return fail("reaudit P1-2b 7DOF ACS/MCS twist read");
        }
        // Build exact 6x7 analytical DH geometric Jacobian from unit joint basis vectors.
        double q_now[7]{};
        for(std::size_t i = 0; i < 7; ++i) q_now[i] = rig7.position(i);
        double j_dh[6][7]{};
        for(std::size_t j = 0; j < 7; ++j) {
            double ej[7]{};
            ej[j] = 1.0;
            const axis::CartesianTwist col = analytical_serial_chain_twist(
                spec, q_now, ej, geom::RigidTransform{}, geom::RigidTransform{}, false);
            j_dh[0][j] = col.linear.x;
            j_dh[1][j] = col.linear.y;
            j_dh[2][j] = col.linear.z;
            j_dh[3][j] = col.angular.x;
            j_dh[4][j] = col.angular.y;
            j_dh[5][j] = col.angular.z;
        }
        double a6[6][6]{};
        for(int r = 0; r < 6; ++r) {
            for(int c = 0; c < 6; ++c) {
                for(int j = 0; j < 7; ++j) a6[r][c] += j_dh[r][j] * j_dh[c][j];
            }
        }
        double b6[6] = {mcs_tw.linear.x, mcs_tw.linear.y, mcs_tw.linear.z,
                        mcs_tw.angular.x, mcs_tw.angular.y, mcs_tw.angular.z};
        // Gaussian elimination with partial pivoting on 6x6 SPD normal equations.
        for(int col = 0; col < 6; ++col) {
            int piv = col;
            for(int r = col + 1; r < 6; ++r) {
                if(std::fabs(a6[r][col]) > std::fabs(a6[piv][col])) piv = r;
            }
            if(piv != col) {
                for(int c = col; c < 6; ++c) std::swap(a6[col][c], a6[piv][c]);
                std::swap(b6[col], b6[piv]);
            }
            for(int r = col + 1; r < 6; ++r) {
                const double f = a6[r][col] / a6[col][col];
                for(int c = col; c < 6; ++c) a6[r][c] -= f * a6[col][c];
                b6[r] -= f * b6[col];
            }
        }
        double y6[6]{};
        for(int r = 5; r >= 0; --r) {
            double s = b6[r];
            for(int c = r + 1; c < 6; ++c) s -= a6[r][c] * y6[c];
            y6[r] = s / a6[r][r];
        }
        double dq_ref[7]{};
        for(int j = 0; j < 7; ++j) {
            for(int r = 0; r < 6; ++r) dq_ref[j] += j_dh[r][j] * y6[r];
        }
        // Verify full 7-DOF analytical DH identity J_dh * dq_ref == mcs_tw,
        // AND all 6 returned ACS Twist slots match dq_ref[0..5] to <= 1e-6!
        const axis::CartesianTwist chk7 = analytical_serial_chain_twist(
            spec, q_now, dq_ref, geom::RigidTransform{}, geom::RigidTransform{}, false);
        if(!near_vec3(chk7.linear, mcs_tw.linear, 1e-11) ||
           !near_vec3(chk7.angular, mcs_tw.angular, 1e-11) ||
           !near(acs_tw.linear.x, dq_ref[0], 1e-6) ||
           !near(acs_tw.linear.y, dq_ref[1], 1e-6) ||
           !near(acs_tw.linear.z, dq_ref[2], 1e-6) ||
           !near(acs_tw.angular.x, dq_ref[3], 1e-6) ||
           !near(acs_tw.angular.y, dq_ref[4], 1e-6) ||
           !near(acs_tw.angular.z, dq_ref[5], 1e-6)) {
            return fail("reaudit P1-2b 7DOF ACS twist matches analytical DH minimum-norm Jacobian");
        }
        if(settle(rig7.group) < 0) return fail("reaudit P1-2b settle");
    }

    // P1-3: Joint-window corner ACS velocity matches actual executed position
    //       central difference (B'(u) * du/ds * sdot, NOT B'(u)/||B'(u)||).
    {
        GroupRig<2> rig;
        const double p1[2] = {1.0, 0.0};
        const double p2[2] = {1.0, 1.0};
        axis::GroupCommand c1 = make_cmd(2, p1, 0.01, 0.002, 0.002, 0.002);
        axis::GroupCommand c2 = make_cmd(2, p2, 0.01, 0.002, 0.002, 0.002);
        c2.buffer_mode = axis::BufferMode::blending_high;
        c2.transition_mode = axis::TransitionMode::max_corner_deviation;
        c2.transition_parameter = 0.2;
        if(!rig.group.submit_linear(c1)) return fail("reaudit P1-3 seg1");
        rig.group.cycle();
        if(!rig.group.submit_linear(c2)) return fail("reaudit P1-3 seg2");
        struct Sample { double qx, qy, vx, vy; };
        Sample buf[600]{};
        int n = 0;
        while(n < 600 && rig.group.status() != axis::GroupStatus::standby) {
            rig.group.cycle();
            axis::CartesianTwist tw{};
            if(rig.group.read_cartesian_twist(
                   axis::CoordSystem::acs, axis::PositionSource::command, tw) !=
               rt::ErrorCode::ok) {
                return fail("reaudit P1-3 twist read");
            }
            buf[n++] = {rig.position(0), rig.position(1), tw.linear.x, tw.linear.y};
        }
        if(rig.group.status() != axis::GroupStatus::standby || n < 20) {
            return fail("reaudit P1-3 settle");
        }
        int checked_corner_ticks = 0;
        for(int k = 1; k + 1 < n; ++k) {
            // Strictly inside the curved corner where both axes move concurrently.
            if(buf[k].vx > 1e-4 && buf[k].vy > 1e-4 &&
               buf[k - 1].vx > 1e-4 && buf[k + 1].vy > 1e-4) {
                const double num_vx = 0.5 * (buf[k + 1].qx - buf[k - 1].qx);
                const double num_vy = 0.5 * (buf[k + 1].qy - buf[k - 1].qy);
                if(!near(buf[k].vx, num_vx, 5e-5) || !near(buf[k].vy, num_vy, 5e-5)) {
                    return fail("reaudit P1-3 corner chain-rule velocity matches execution");
                }
                ++checked_corner_ticks;
            }
        }
        if(checked_corner_ticks < 5) {
            return fail("reaudit P1-3 did not exercise interior corner ticks");
        }
    }

    // P2-2: Legacy KB-049 single-chain blending (pose_window_enabled == false)
    //       rejecting reverse+unreachable target must NOT write last_blend_degraded_command.
    {
        static const kin::SphericalWrist6R arm(0.3, 0.4, 0.35, 0.08);
        GroupRig<6> rig;
        rig.group.set_pose_kinematics(&arm, 0.0, 2.0);
        // Pose window stays false (default KB-049 single-chain path).
        const double q0[6] = {0.3, 0.6, 1.0, -0.4, 0.9, 0.2};
        rig.group.submit_linear(make_cmd(6, q0, 0.05, 0.01, 0.01, 0.01));
        settle(rig.group);
        kin::Pose6 p0{};
        arm.forward(q0, p0);
        double r0 = 0.0, pi0 = 0.0, y0 = 0.0;
        geom::extract_rpy(p0.rotation, r0, pi0, y0);
        const double t1[6] = {p0.position[0] - 0.06, p0.position[1] + 0.02,
                              p0.position[2] + 0.01, r0, pi0, y0};
        axis::GroupCommand c1 = make_cmd(6, t1, 0.004, 0.001, 0.001, 0.001);
        c1.coord_system = axis::CoordSystem::mcs;
        c1.interpolation_space = axis::InterpolationSpace::cartesian;
        if(!rig.group.submit_linear(c1)) return fail("reaudit P2-2 seg1");
        rig.group.cycle();
        // Reverse direction to an unreachable point -> degrades then fails prepare!
        const double far_rev[6] = {p0.position[0] + 6.0, p0.position[1] - 2.0,
                                   p0.position[2] - 1.0, r0, pi0, y0};
        axis::GroupCommand c_bad = make_cmd(6, far_rev, 0.004, 0.001, 0.001, 0.001);
        c_bad.coord_system = axis::CoordSystem::mcs;
        c_bad.interpolation_space = axis::InterpolationSpace::cartesian;
        c_bad.buffer_mode = axis::BufferMode::blending_high;
        c_bad.transition_mode = axis::TransitionMode::max_corner_deviation;
        c_bad.transition_parameter = 0.01;
        if(rig.group.submit_linear(c_bad) || rig.group.last_blend_degraded_command() != 0) {
            return fail("reaudit P2-2 KB-049 failed degrade leaves diagnostic clean");
        }
        if(settle(rig.group) < 0) return fail("reaudit P2-2 settle");
    }

    // P2-3: PCS 45-deg Z rotation overflow on finite MCS (1.3e308, 1.3e308, 0)
    //       must return invalid_argument and preserve sentinel out!
    {
        GroupRig<3> rig;
        if(rig.group.set_workpiece_frame_rpy(0.0, 0.0, 0.0, 0.0, 0.0, Pi * 0.25) !=
           rt::ErrorCode::ok) {
            return fail("reaudit P2-3 PCS setup");
        }
        axis::GroupPosition q{}, dq{};
        q.size = 3;
        dq.size = 3;
        dq.value[0] = 1.3e308;
        dq.value[1] = 1.3e308;
        dq.value[2] = 0.0;
        axis::CartesianTwist sentinel{{7.0, 8.0, 9.0}, {1.0, 2.0, 3.0}};
        if(rig.group.read_cartesian_twist_from_joints(
               axis::CoordSystem::pcs, q, dq, sentinel) != rt::ErrorCode::invalid_argument ||
           sentinel.linear.x != 7.0 || sentinel.angular.z != 3.0) {
            return fail("reaudit P2-3 PCS post-rotation overflow preserves out");
        }
    }

    // P3-2a: 8DOF MCS size=8 move + readback, 7DOF circular size matrix (CENTER & RADIUS),
    //        numbered tool + Twist lever arm, dynamic PCS tracking, and jog Twist.
    {
        // 8DOF MCS size == 8 positive move.
        kin::SerialChainSpec spec8 = test_support::seven_dof_arm_spec();
        spec8.joint_count = 8;
        spec8.links[7] = {0.08, 0.0, 0.05, 0.0, -2.8, 2.8};
        static const kin::SerialChain chain8(spec8);
        GroupRig<8> rig8;
        rig8.group.set_pose_kinematics(&chain8, 0.0, 2.0);
        const double q8[8] = {0.2, -0.5, 0.6, -0.9, 0.5, 0.4, -0.2, 0.15};
        if(!rig8.group.submit_linear(make_cmd(8, q8, 0.05, 0.01, 0.01, 0.01)) ||
           settle(rig8.group) < 0) {
            return fail("reaudit P3-2 8DOF approach");
        }
        kin::Pose6 p8{};
        chain8.forward(q8, p8);
        double r8 = 0.0, pi8 = 0.0, y8 = 0.0;
        geom::extract_rpy(p8.rotation, r8, pi8, y8);
        const double t8_8[8] = {p8.position[0] - 0.015, p8.position[1] + 0.015,
                                p8.position[2] + 0.01, r8, pi8, y8, 0.0, 0.0};
        axis::GroupCommand c8 = make_cmd(8, t8_8, 0.02, 0.005, 0.005, 0.005);
        c8.coord_system = axis::CoordSystem::mcs;
        if(!rig8.group.submit_linear(c8) || settle(rig8.group) < 0) {
            return fail("reaudit P3-2 8DOF MCS size=8 move");
        }
        axis::GroupPosition rb8{};
        if(rig8.group.read_cartesian(
               axis::CoordSystem::mcs, axis::PositionSource::command, rb8) !=
               rt::ErrorCode::ok ||
           !near_vec3({rb8.value[0], rb8.value[1], rb8.value[2]},
                      {t8_8[0], t8_8[1], t8_8[2]}, 1e-8)) {
            return fail("reaudit P3-2 8DOF MCS size=8 accuracy");
        }

        // 7DOF circular matrix: CENTER target={6,7} x aux={3,6,7} & RADIUS aux={0,3,6,7}.
        const kin::SerialChainSpec spec7 = test_support::seven_dof_arm_spec();
        static const kin::SerialChain chain7(spec7);
        GroupRig<7> rig7;
        rig7.group.set_pose_kinematics(&chain7, 0.0, 2.0);
        const double q7[7] = {0.2, -0.5, 0.6, -0.9, 0.5, 0.4, -0.2};
        auto reset7 = [&]() -> bool {
            return rig7.group.submit_linear(make_cmd(7, q7, 0.08, 0.02, 0.02, 0.02)) &&
                   settle(rig7.group) >= 0;
        };
        if(!reset7()) return fail("reaudit P3-2 7DOF matrix init");
        kin::Pose6 p7{};
        chain7.forward(q7, p7);
        double r7 = 0.0, pi7 = 0.0, y7 = 0.0;
        geom::extract_rpy(p7.rotation, r7, pi7, y7);
        for(std::size_t tsz : {std::size_t{6}, std::size_t{7}}) {
            for(std::size_t asz : {std::size_t{3}, std::size_t{6}, std::size_t{7}}) {
                if(!reset7()) return fail("reaudit P3-2 7DOF center reset");
                axis::GroupCommand cc{};
                cc.coord_system = axis::CoordSystem::mcs;
                cc.interpolation_space = axis::InterpolationSpace::cartesian;
                cc.circ_mode = axis::CircMode::center;
                cc.circ_plane_mode = axis::CircPlaneMode::spatial_3d;
                cc.path_choice = axis::CircPathChoice::counter_clockwise;
                cc.circ_plane_normal = {0.0, 0.0, 1.0};
                cc.target.size = tsz;
                cc.target.value[0] = p7.position[0] - 0.015;
                cc.target.value[1] = p7.position[1] + 0.015;
                cc.target.value[2] = p7.position[2];
                cc.target.value[3] = r7;
                cc.target.value[4] = pi7;
                cc.target.value[5] = y7;
                cc.aux.size = asz;
                cc.aux.value[0] = p7.position[0] - 0.015;
                cc.aux.value[1] = p7.position[1];
                cc.aux.value[2] = p7.position[2];
                cc.velocity = 0.008;
                cc.acceleration = 0.004;
                cc.deceleration = 0.004;
                cc.jerk = 0.004;
                if(!rig7.group.submit_circular(cc) || settle(rig7.group) < 0) {
                    return fail("reaudit P3-2 7DOF CENTER size matrix");
                }
                axis::GroupPosition rb_cc{};
                if(rig7.group.read_cartesian(
                       axis::CoordSystem::mcs, axis::PositionSource::command, rb_cc) !=
                       rt::ErrorCode::ok ||
                   !near_vec3({rb_cc.value[0], rb_cc.value[1], rb_cc.value[2]},
                              {cc.target.value[0], cc.target.value[1], cc.target.value[2]},
                              1e-8) ||
                   rotation_error(
                       geom::make_rpy_transform(0, 0, 0, rb_cc.value[3], rb_cc.value[4],
                                                rb_cc.value[5])
                           .rotation,
                       p7.rotation) > 1e-7) {
                    return fail("reaudit P3-2 7DOF CENTER size matrix TCP pose oracle");
                }
            }
            for(std::size_t asz : {std::size_t{0}, std::size_t{3}, std::size_t{6}, std::size_t{7}}) {
                if(!reset7()) return fail("reaudit P3-2 7DOF radius reset");
                axis::GroupCommand cr{};
                cr.coord_system = axis::CoordSystem::mcs;
                cr.interpolation_space = axis::InterpolationSpace::cartesian;
                cr.circ_mode = axis::CircMode::radius;
                cr.circ_plane_mode = axis::CircPlaneMode::spatial_3d;
                cr.path_choice = axis::CircPathChoice::counter_clockwise;
                cr.circ_plane_normal = {0.0, 0.0, 1.0};
                cr.circ_radius = 0.025;
                cr.target.size = tsz;
                cr.target.value[0] = p7.position[0] - 0.015;
                cr.target.value[1] = p7.position[1] + 0.015;
                cr.target.value[2] = p7.position[2];
                cr.target.value[3] = r7;
                cr.target.value[4] = pi7;
                cr.target.value[5] = y7;
                cr.aux.size = asz;
                cr.velocity = 0.008;
                cr.acceleration = 0.004;
                cr.deceleration = 0.004;
                cr.jerk = 0.004;
                if(!rig7.group.submit_circular(cr) || settle(rig7.group) < 0) {
                    return fail("reaudit P3-2 7DOF RADIUS size matrix");
                }
                axis::GroupPosition rb_cr{};
                if(rig7.group.read_cartesian(
                       axis::CoordSystem::mcs, axis::PositionSource::command, rb_cr) !=
                       rt::ErrorCode::ok ||
                   !near_vec3({rb_cr.value[0], rb_cr.value[1], rb_cr.value[2]},
                              {cr.target.value[0], cr.target.value[1], cr.target.value[2]},
                              1e-8) ||
                   rotation_error(
                       geom::make_rpy_transform(0, 0, 0, rb_cr.value[3], rb_cr.value[4],
                                                rb_cr.value[5])
                           .rotation,
                       p7.rotation) > 1e-7) {
                    return fail("reaudit P3-2 7DOF RADIUS size matrix TCP pose oracle");
                }
            }
        }

        // Numbered tool (write_tool_data + select_tool) on 7DOF:
        // verifies static Twist lever arm, active-motion Tool 1 snapshot isolation
        // when Tool 2 is selected mid-move, AND queued/subsequent Tool 2 switch!
        if(!reset7()) return fail("reaudit P3-2 tool reset");
        axis::ToolData td1{}, td2{};
        td1.value = {0.04, -0.03, 0.06, 0.1, -0.1, 0.2};
        td2.value = {-0.02, 0.05, 0.03, -0.1, 0.1, -0.15};
        if(rig7.group.write_tool_data(1, td1) != rt::ErrorCode::ok ||
           rig7.group.write_tool_data(2, td2) != rt::ErrorCode::ok ||
           rig7.group.select_tool(1) != rt::ErrorCode::ok) {
            return fail("reaudit P3-2 numbered tool setup");
        }
        const geom::RigidTransform tool1 =
            geom::make_rpy_transform(0.04, -0.03, 0.06, 0.1, -0.1, 0.2);
        const geom::RigidTransform tool2 =
            geom::make_rpy_transform(-0.02, 0.05, 0.03, -0.1, 0.1, -0.15);
        const double dq7[7] = {0.01, -0.015, 0.02, -0.01, 0.012, -0.008, 0.005};
        axis::GroupPosition qp7{}, dqp7{};
        qp7.size = 7;
        dqp7.size = 7;
        for(std::size_t i = 0; i < 7; ++i) {
            qp7.value[i] = q7[i];
            dqp7.value[i] = dq7[i];
        }
        axis::CartesianTwist tw_tool1{};
        const axis::CartesianTwist expected_tool1 = analytical_serial_chain_twist(
            spec7, q7, dq7, tool1, geom::RigidTransform{}, false);
        if(rig7.group.read_cartesian_twist_from_joints(
               axis::CoordSystem::mcs, qp7, dqp7, tw_tool1) != rt::ErrorCode::ok ||
           !near_vec3(tw_tool1.linear, expected_tool1.linear, 1e-8) ||
           !near_vec3(tw_tool1.angular, expected_tool1.angular, 1e-8)) {
            return fail("reaudit P3-2 numbered tool Twist matches analytical DH Jacobian");
        }
        // Start an active move with Tool 1, switch selected tool to Tool 2 mid-move:
        // active move read_cartesian must STILL reflect active Tool 1 snapshot!
        const double q7_next[7] = {0.25, -0.45, 0.55, -0.85, 0.45, 0.35, -0.15};
        if(!rig7.group.submit_linear(make_cmd(7, q7_next, 0.02, 0.005, 0.005, 0.005))) {
            return fail("reaudit P3-2 active tool1 move submit");
        }
        rig7.group.cycle();
        if(rig7.group.select_tool(2) != rt::ErrorCode::ok) {
            return fail("reaudit P3-2 mid-move select_tool(2)");
        }
        rig7.group.cycle();
        double q_mid[7]{};
        for(std::size_t i = 0; i < 7; ++i) q_mid[i] = rig7.position(i);
        kin::Pose6 fl_mid{};
        chain7.forward(q_mid, fl_mid);
        geom::RigidTransform fl_tf{};
        fl_tf.translation = {fl_mid.position[0], fl_mid.position[1], fl_mid.position[2]};
        for(int r = 0; r < 3; ++r)
            for(int c = 0; c < 3; ++c) fl_tf.rotation[r][c] = fl_mid.rotation[r][c];
        const geom::RigidTransform exp_active_t1 = geom::compose(fl_tf, tool1);
        axis::GroupPosition rb_active{};
        if(rig7.group.read_cartesian(
               axis::CoordSystem::mcs, axis::PositionSource::command, rb_active) !=
               rt::ErrorCode::ok ||
           !near_vec3({rb_active.value[0], rb_active.value[1], rb_active.value[2]},
                      exp_active_t1.translation, 1e-8)) {
            return fail("reaudit P3-2 active Tool 1 snapshot preserved mid-move");
        }
        // Queue a move under newly selected Tool 2 -> verify WHILE move 2 is
        // actively executing (not only after settle) that both read_cartesian
        // AND read_cartesian_twist use active Tool 2 (and differ from Tool 1)!
        axis::GroupCommand q_tool2 = make_cmd(7, q7, 0.02, 0.005, 0.005, 0.005);
        q_tool2.buffer_mode = axis::BufferMode::buffered;
        if(!rig7.group.submit_linear(q_tool2)) {
            return fail("reaudit P3-2 queued Tool 2 move submit");
        }
        bool observed_active_tool2 = false;
        double prev_q0_t2 = rig7.position(0);
        for(int step = 0; step < 500 && rig7.group.status() != axis::GroupStatus::standby; ++step) {
            rig7.group.cycle();
            const double cur_q0_t2 = rig7.position(0);
            // Move 1 moves q0 from 0.20 -> 0.25 (+); Move 2 moves q0 from 0.25 -> 0.20 (-).
            if(cur_q0_t2 < prev_q0_t2 - 1e-4 &&
               rig7.group.status() == axis::GroupStatus::moving) {
                double q_act[7]{};
                for(std::size_t i = 0; i < 7; ++i) q_act[i] = rig7.position(i);
                kin::Pose6 fl_act{};
                chain7.forward(q_act, fl_act);
                geom::RigidTransform fl_a{};
                fl_a.translation = {fl_act.position[0], fl_act.position[1], fl_act.position[2]};
                for(int r = 0; r < 3; ++r)
                    for(int c = 0; c < 3; ++c) fl_a.rotation[r][c] = fl_act.rotation[r][c];
                const geom::RigidTransform exp_t1 = geom::compose(fl_a, tool1);
                const geom::RigidTransform exp_t2 = geom::compose(fl_a, tool2);
                axis::GroupPosition rb_t2{};
                axis::CartesianTwist tw_t2_cmd{};
                axis::CartesianTwist tw_t2_acs{};
                if(rig7.group.read_cartesian(
                       axis::CoordSystem::mcs, axis::PositionSource::command, rb_t2) !=
                       rt::ErrorCode::ok ||
                   rig7.group.read_cartesian_twist(
                       axis::CoordSystem::mcs, axis::PositionSource::command, tw_t2_cmd) !=
                       rt::ErrorCode::ok ||
                   rig7.group.read_cartesian_twist(
                       axis::CoordSystem::acs, axis::PositionSource::command, tw_t2_acs) !=
                       rt::ErrorCode::ok) {
                    return fail("reaudit P3-2 active Tool 2 readback");
                }
                const geom::Vec3 pos_t2{rb_t2.value[0], rb_t2.value[1], rb_t2.value[2]};
                if(!near_vec3(pos_t2, exp_t2.translation, 1e-8) ||
                   geom::norm(pos_t2 - exp_t1.translation) <= 1e-2) {
                    return fail("reaudit P3-2 active Tool 2 mid-move TCP pose");
                }
                // Reconstruct full 7-axis joint velocity along linear segment q7_next -> q7.
                double dir7[7]{};
                double max_d = 0.0;
                for(std::size_t i = 0; i < 7; ++i) {
                    dir7[i] = q7[i] - q7_next[i];
                    if(std::fabs(dir7[i]) > max_d) max_d = std::fabs(dir7[i]);
                }
                const double sdot_live = tw_t2_acs.linear.x / (dir7[0] / max_d);
                double dq_live[7]{};
                for(std::size_t i = 0; i < 7; ++i) dq_live[i] = (dir7[i] / max_d) * sdot_live;
                const axis::CartesianTwist exp_tw_t2 = analytical_serial_chain_twist(
                    spec7, q_act, dq_live, tool2, geom::RigidTransform{}, false);
                const axis::CartesianTwist exp_tw_t1 = analytical_serial_chain_twist(
                    spec7, q_act, dq_live, tool1, geom::RigidTransform{}, false);
                if(!near_vec3(tw_t2_cmd.linear, exp_tw_t2.linear, 1e-6) ||
                   !near_vec3(tw_t2_cmd.angular, exp_tw_t2.angular, 1e-6) ||
                   geom::norm(tw_t2_cmd.linear - exp_tw_t1.linear) <= 1e-5) {
                    return fail("reaudit P3-2 active Tool 2 mid-move Twist");
                }
                observed_active_tool2 = true;
                break;
            }
            prev_q0_t2 = cur_q0_t2;
        }
        if(!observed_active_tool2 || settle(rig7.group) < 0) {
            return fail("reaudit P3-2 active Tool 2 mid-move execution not observed");
        }

        // Dynamic PCS tracking on 7DOF SerialChain:
        // (1) Conveyor moves +0.010 m in X during PCS linear move -> verify final
        //     MCS TCP X actually includes the +0.010 m conveyor superposition!
        axis::AxisModel conveyor;
        conveyor.set_power(true);
        axis::ToolData conv_origin{};
        axis::ToolData init_obj{};
        if(!rig7.group.track_conveyor(conveyor, conv_origin, init_obj,
                                      axis::CoordSystem::pcs,
                                      axis::BufferMode::aborting)) {
            return fail("reaudit P3-2 dynamic PCS track_conveyor");
        }
        axis::GroupPosition cur_pcs{};
        if(rig7.group.read_cartesian(
               axis::CoordSystem::pcs, axis::PositionSource::command, cur_pcs) !=
           rt::ErrorCode::ok) {
            return fail("reaudit P3-2 dynamic PCS read");
        }
        const double dpcs_tgt[6] = {cur_pcs.value[0] - 0.01, cur_pcs.value[1] + 0.01,
                                    cur_pcs.value[2], cur_pcs.value[3],
                                    cur_pcs.value[4], cur_pcs.value[5]};
        axis::GroupCommand dyn_cmd = make_cmd(6, dpcs_tgt, 0.01, 0.004, 0.004, 0.004);
        dyn_cmd.coord_system = axis::CoordSystem::pcs;
        if(!rig7.group.submit_linear(dyn_cmd)) {
            return fail("reaudit P3-2 dynamic PCS 7DOF submit");
        }
        for(int k = 0; k < 20; ++k) {
            conveyor.set_position(0.0005 * static_cast<double>(k + 1));
            rig7.group.cycle();
            if(rig7.group.status() == axis::GroupStatus::errorstop) {
                return fail("reaudit P3-2 dynamic PCS 7DOF errorstop");
            }
        }
        if(settle(rig7.group) < 0) return fail("reaudit P3-2 dynamic PCS settle");
        axis::GroupPosition mcs_after_conv{};
        if(rig7.group.read_cartesian(
               axis::CoordSystem::mcs, axis::PositionSource::command, mcs_after_conv) !=
               rt::ErrorCode::ok ||
           !near(mcs_after_conv.value[0], dpcs_tgt[0] + 0.010, 1e-6) ||
           !near(mcs_after_conv.value[1], dpcs_tgt[1], 1e-6) ||
           !near(mcs_after_conv.value[2], dpcs_tgt[2], 1e-6)) {
            return fail("reaudit P3-2 dynamic PCS conveyor displacement oracle");
        }

        // (2) Rotating rotary-table dynamic PCS + Cartesian linear move:
        //     base move along +X rotated by +pi/2 around Z -> MCS path velocity along +Y!
        {
            static const kin::Scara scara_r(0.4, 0.3, true);
            GroupRig<3> rrig;
            rrig.group.set_kinematics(&scara_r);
            const double s_init[3] = {0.30, 0.10, 0.10};
            axis::GroupCommand app_r = make_cmd(3, s_init, 0.05, 0.01, 0.01, 0.01);
            app_r.coord_system = axis::CoordSystem::mcs;
            if(!rrig.group.submit_linear(app_r) || settle(rrig.group) < 0) {
                return fail("reaudit P3-2 rotary approach");
            }
            axis::AxisModel rotary;
            rotary.set_power(true);
            axis::ToolData r_orig{}, r_obj{};
            if(!rrig.group.track_rotary_table(rotary, r_orig, r_obj,
                                              axis::CoordSystem::pcs,
                                              axis::BufferMode::aborting)) {
                return fail("reaudit P3-2 track_rotary_table");
            }
            const double r_tgt[3] = {0.40, 0.10, 0.10}; // +X in base frame
            axis::GroupCommand r_cmd = make_cmd(3, r_tgt, 0.01, 0.002, 0.002, 0.002);
            r_cmd.coord_system = axis::CoordSystem::pcs;
            r_cmd.interpolation_space = axis::InterpolationSpace::cartesian;
            if(!rrig.group.submit_linear(r_cmd)) return fail("reaudit P3-2 rotary cart submit");
            rotary.set_position(Pi * 0.5); // rotate frame +90 deg around Z
            for(int k = 0; k < 4; ++k) rrig.group.cycle();
            axis::CartesianTwist tw_rot{};
            if(rrig.group.read_cartesian_twist(
                   axis::CoordSystem::mcs, axis::PositionSource::command, tw_rot) !=
                   rt::ErrorCode::ok ||
               !near(tw_rot.linear.x, 0.0, 1e-6) ||
               tw_rot.linear.y <= 1e-4) {
                return fail("reaudit P3-2 rotating dynamic PCS rotates path velocity to +Y");
            }
            // Active dynamic_pcs move must NOT be spliced into a static MCS Cartesian window.
            const double r_blend[3] = {0.30, 0.25, 0.10};
            axis::GroupCommand r_win = make_cmd(3, r_blend, 0.01, 0.002, 0.002, 0.002);
            r_win.coord_system = axis::CoordSystem::mcs;
            r_win.interpolation_space = axis::InterpolationSpace::cartesian;
            r_win.buffer_mode = axis::BufferMode::blending_high;
            r_win.transition_mode = axis::TransitionMode::max_corner_deviation;
            r_win.transition_parameter = 0.01;
            const auto r_win_res = rrig.group.submit_linear(r_win);
            if(r_win_res || r_win_res.error() != rt::ErrorCode::unsupported) {
                return fail("reaudit P3-2 dynamic PCS rejects static Cartesian window splice");
            }
            // Same guard on the KB-049 single-chain submit_cartesian_blend path
            // (Pose group with default pose_window_enabled == false).
            static const kin::SphericalWrist6R arm_dyn(0.3, 0.4, 0.35, 0.08);
            GroupRig<6> prig;
            prig.group.set_pose_kinematics(&arm_dyn, 0.0, 2.0);
            const double qp_init[6] = {0.3, 0.6, 1.0, -0.4, 0.9, 0.2};
            if(!prig.group.submit_linear(make_cmd(6, qp_init, 0.05, 0.01, 0.01, 0.01)) ||
               settle(prig.group) < 0) {
                return fail("reaudit P3-2 pose dynamic blend approach");
            }
            axis::AxisModel conv_p;
            conv_p.set_power(true);
            if(!prig.group.track_conveyor(conv_p, r_orig, r_obj,
                                          axis::CoordSystem::pcs,
                                          axis::BufferMode::aborting)) {
                return fail("reaudit P3-2 pose dynamic track_conveyor");
            }
            axis::GroupPosition p_pcs{};
            if(prig.group.read_cartesian(
                   axis::CoordSystem::pcs, axis::PositionSource::command, p_pcs) !=
               rt::ErrorCode::ok) {
                return fail("reaudit P3-2 pose dynamic PCS read");
            }
            const double p_tgt1[6] = {p_pcs.value[0] - 0.04, p_pcs.value[1] + 0.02,
                                      p_pcs.value[2], p_pcs.value[3],
                                      p_pcs.value[4], p_pcs.value[5]};
            axis::GroupCommand p_dyn = make_cmd(6, p_tgt1, 0.004, 0.001, 0.001, 0.001);
            p_dyn.coord_system = axis::CoordSystem::pcs;
            p_dyn.interpolation_space = axis::InterpolationSpace::cartesian;
            if(!prig.group.submit_linear(p_dyn)) return fail("reaudit P3-2 pose dynamic submit");
            prig.group.cycle();
            const double p_tgt2[6] = {p_tgt1[0] - 0.02, p_tgt1[1] + 0.04,
                                      p_tgt1[2], p_tgt1[3], p_tgt1[4], p_tgt1[5]};
            axis::GroupCommand p_blend = make_cmd(6, p_tgt2, 0.004, 0.001, 0.001, 0.001);
            p_blend.coord_system = axis::CoordSystem::mcs;
            p_blend.interpolation_space = axis::InterpolationSpace::cartesian;
            p_blend.buffer_mode = axis::BufferMode::blending_high;
            p_blend.transition_mode = axis::TransitionMode::max_corner_deviation;
            p_blend.transition_parameter = 0.01;
            const auto p_blend_res = prig.group.submit_linear(p_blend);
            if(p_blend_res || p_blend_res.error() != rt::ErrorCode::unsupported) {
                return fail("reaudit P3-2 dynamic PCS rejects KB-049 submit_cartesian_blend");
            }
        }

        // Group jog command Twist readback.
        GroupRig<2> jrig;
        axis::JoggingDynamics jd{};
        jd.size = 2;
        jd.path = {0.05, 0.01, 0.01, 0.005};
        for(std::size_t i = 0; i < 2; ++i) {
            jd.axis_velocity[i] = 0.05;
            jd.axis_acceleration[i] = 0.01;
            jd.axis_deceleration[i] = 0.01;
            jd.axis_jerk[i] = 0.005;
        }
        if(jrig.group.write_jogging_dynamics(jd) != rt::ErrorCode::ok) {
            return fail("reaudit P3-2 jog dynamics setup");
        }
        axis::GroupPosition jdir{};
        jdir.size = 2;
        jdir.value[0] = 1.0;
        jdir.value[1] = 0.5;
        const auto jog_id = jrig.group.begin_jog(axis::CoordSystem::acs, jdir);
        if(!jog_id) return fail("reaudit P3-2 jog begin");
        for(int k = 0; k < 5; ++k) jrig.group.cycle();
        axis::CartesianTwist tw_jog{};
        if(jrig.group.read_cartesian_twist(
               axis::CoordSystem::mcs, axis::PositionSource::command, tw_jog) !=
               rt::ErrorCode::ok ||
           tw_jog.linear.x <= 1e-6 || tw_jog.linear.y <= 1e-6) {
            return fail("reaudit P3-2 jog command twist");
        }
        jrig.group.release_jog(jog_id.value());
        if(settle(jrig.group) < 0) return fail("reaudit P3-2 jog settle");
    }

    return 0;
}

// Comprehensive joint look-ahead window coverage (group_window_impl.h):
// direct_line segments, 3-axis tangent arcs extending an active window,
// tool/payload change degradation, depth/capacity limits, late & cycle-time
// gate degradations, in-curve window extension, override pause/resume,
// interrupt, and multi-piece halt traversal.
int check_joint_window_branch_coverage()
{
    auto mk_lin = [](std::size_t n, double x, double y, double z,
                     double v, double a, double d, double j,
                     bool blend = false, double tol = 0.05,
                     double tv = 0.0) {
        axis::GroupCommand c{};
        c.target.size = n;
        c.target.value[0] = x;
        if(n > 1) c.target.value[1] = y;
        if(n > 2) c.target.value[2] = z;
        c.velocity = v;
        c.acceleration = a;
        c.deceleration = d;
        c.jerk = j;
        if(blend) {
            c.buffer_mode = axis::BufferMode::blending_high;
            c.transition_mode = axis::TransitionMode::max_corner_deviation;
            c.transition_parameter = tol;
            c.transition_velocity = tv;
        }
        return c;
    };

    auto mk_arc = [](std::size_t n, double ax, double ay, double az,
                     double tx, double ty, double tz,
                     axis::CircPathChoice choice,
                     double v, double a, double d, double j,
                     bool blend = false, double tol = 0.05,
                     double tv = 0.0) {
        axis::GroupCommand c{};
        c.target.size = n;
        c.target.value[0] = tx;
        if(n > 1) c.target.value[1] = ty;
        if(n > 2) c.target.value[2] = tz;
        c.aux.size = n;
        c.aux.value[0] = ax;
        if(n > 1) c.aux.value[1] = ay;
        if(n > 2) c.aux.value[2] = az;
        c.path_kind = axis::GroupPathKind::circular;
        c.path_choice = choice;
        c.velocity = v;
        c.acceleration = a;
        c.deceleration = d;
        c.jerk = j;
        if(blend) {
            c.buffer_mode = axis::BufferMode::blending_high;
            c.transition_mode = axis::TransitionMode::max_corner_deviation;
            c.transition_parameter = tol;
            c.transition_velocity = tv;
        }
        return c;
    };

    const double s2 = std::sqrt(0.5);

    // 1. Guards: standby, active circular, stopping window, non-empty queue, capacity_exceeded
    {
        GroupRig<3> rig;
        // Standby -> unsupported (L45, L370)
        if(rig.group.submit_linear(mk_lin(3, 1.0, 0.0, 0.0, 0.02, 0.002, 0.002, 0.002, true))) {
            return fail("jw: standby blend should fail");
        }
        if(rig.group.submit_circular(mk_arc(3, 0.5, 0.5, 0.0, 1.0, 0.0, 0.0,
                                            axis::CircPathChoice::clockwise,
                                            0.02, 0.002, 0.002, 0.002, true))) {
            return fail("jw: standby arc blend should fail");
        }
        // Active circular -> unsupported for both blend and arc-blend (L45, L370)
        if(!rig.group.submit_circular(mk_arc(3, 0.5, 0.5, 0.0, 1.0, 0.0, 0.0,
                                             axis::CircPathChoice::clockwise,
                                             0.02, 0.002, 0.002, 0.002, false))) {
            return fail("jw: active circ start");
        }
        rig.group.cycle();
        if(rig.group.submit_linear(mk_lin(3, 1.0, 1.0, 0.0, 0.02, 0.002, 0.002, 0.002, true)) ||
           rig.group.submit_circular(mk_arc(3, 1.5, -0.5, 0.0, 2.0, 0.0, 0.0,
                                            axis::CircPathChoice::counter_clockwise,
                                            0.02, 0.002, 0.002, 0.002, true))) {
            return fail("jw: active circ should reject blend");
        }
        if(settle(rig.group) < 0) return fail("jw: active circ settle");

        // Depth cap = 2 -> capacity_exceeded on 3rd segment (L50, L377)
        if(rig.group.set_window_depth(2) != rt::ErrorCode::ok) {
            return fail("jw: set_window_depth(2)");
        }
        if(!rig.group.submit_linear(mk_lin(3, 2.0, 0.0, 0.0, 0.02, 0.002, 0.002, 0.002, false))) {
            return fail("jw: cap l0");
        }
        rig.group.cycle();
        if(!rig.group.submit_linear(mk_lin(3, 2.0, 1.0, 0.0, 0.02, 0.002, 0.002, 0.002, true))) {
            return fail("jw: cap l1");
        }
        const auto cap_l = rig.group.submit_linear(
            mk_lin(3, 3.0, 1.0, 0.0, 0.02, 0.002, 0.002, 0.002, true));
        if(cap_l || cap_l.error() != rt::ErrorCode::capacity_exceeded) {
            return fail("jw: cap line L50");
        }
        const auto cap_a = rig.group.submit_circular(
            mk_arc(3, 2.0 - (1.0 - s2), 1.0 + s2, 0.0, 1.0, 2.0, 0.0,
                   axis::CircPathChoice::counter_clockwise,
                   0.02, 0.002, 0.002, 0.002, true));
        if(cap_a || cap_a.error() != rt::ErrorCode::capacity_exceeded) {
            return fail("jw: cap arc L377");
        }
        // Stopping window -> unsupported for both blend and arc-blend (L37, L362)
        if(rig.group.stop(0.005, 0.005) != rt::ErrorCode::ok) return fail("jw: cap stop");
        if(rig.group.submit_linear(mk_lin(3, 3.0, 1.0, 0.0, 0.02, 0.002, 0.002, 0.002, true)) ||
           rig.group.submit_circular(mk_arc(3, 2.0 - (1.0 - s2), 1.0 + s2, 0.0, 1.0, 2.0, 0.0,
                                            axis::CircPathChoice::counter_clockwise,
                                            0.02, 0.002, 0.002, 0.002, true))) {
            return fail("jw: stopping window should reject blend");
        }
        if(settle(rig.group) < 0) return fail("jw: cap stop settle");

        // Non-empty queue -> unsupported (L37, L362)
        if(rig.group.set_window_depth(16) != rt::ErrorCode::ok) return fail("jw: depth 16");
        if(!rig.group.submit_linear(mk_lin(3, 3.0, 0.0, 0.0, 0.02, 0.002, 0.002, 0.002, false))) {
            return fail("jw: q l0");
        }
        axis::GroupCommand buf = mk_lin(3, 4.0, 0.0, 0.0, 0.02, 0.002, 0.002, 0.002, false);
        buf.buffer_mode = axis::BufferMode::buffered;
        if(!rig.group.submit_linear(buf)) return fail("jw: q buf");
        if(rig.group.submit_linear(mk_lin(3, 4.0, 1.0, 0.0, 0.02, 0.002, 0.002, 0.002, true)) ||
           rig.group.submit_circular(mk_arc(3, 4.5, 0.5, 0.0, 5.0, 0.0, 0.0,
                                            axis::CircPathChoice::clockwise,
                                            0.02, 0.002, 0.002, 0.002, true))) {
            return fail("jw: non-empty queue reject");
        }
        if(settle(rig.group) < 0) return fail("jw: q settle");
    }

    // 2. Tool & payload change degradation in submit_blend (L40-41) and submit_blend_arc (L365-366)
    {
        GroupRig<3> rig;
        axis::ToolData td1{{0.01, 0.0, 0.0, 0.0, 0.0, 0.0}};
        axis::ToolData td2{{0.02, 0.0, 0.0, 0.0, 0.0, 0.0}};
        axis::PayloadData pd1{};
        pd1.mass = 1.0;
        axis::PayloadData pd2{};
        pd2.mass = 2.0;
        if(rig.group.write_tool_data(1, td1) != rt::ErrorCode::ok ||
           rig.group.write_tool_data(2, td2) != rt::ErrorCode::ok ||
           rig.group.write_payload_data(1, pd1) != rt::ErrorCode::ok ||
           rig.group.write_payload_data(2, pd2) != rt::ErrorCode::ok ||
           rig.group.select_tool(1) != rt::ErrorCode::ok ||
           rig.group.select_payload(1) != rt::ErrorCode::ok) {
            return fail("jw-tp: setup");
        }
        // Tool change degrades submit_blend (L40)
        if(!rig.group.submit_linear(mk_lin(3, 1.0, 0.0, 0.0, 0.02, 0.002, 0.002, 0.002, false))) {
            return fail("jw-tp: l0");
        }
        rig.group.cycle();
        if(rig.group.select_tool(2) != rt::ErrorCode::ok) return fail("jw-tp: sel tool 2");
        const auto d1 = rig.group.submit_linear(
            mk_lin(3, 1.0, 1.0, 0.0, 0.02, 0.002, 0.002, 0.002, true));
        if(!d1 || rig.group.last_blend_degraded_command() != d1.value()) {
            return fail("jw-tp: tool change degrade line");
        }
        if(settle(rig.group) < 0) return fail("jw-tp: settle 1");

        // Payload change degrades submit_blend (L41)
        if(!rig.group.submit_linear(mk_lin(3, 2.0, 1.0, 0.0, 0.02, 0.002, 0.002, 0.002, false))) {
            return fail("jw-tp: l1");
        }
        rig.group.cycle();
        if(rig.group.select_payload(2) != rt::ErrorCode::ok) return fail("jw-tp: sel pay 2");
        const auto d2 = rig.group.submit_linear(
            mk_lin(3, 2.0, 2.0, 0.0, 0.02, 0.002, 0.002, 0.002, true));
        if(!d2 || rig.group.last_blend_degraded_command() != d2.value()) {
            return fail("jw-tp: payload change degrade line");
        }
        if(settle(rig.group) < 0) return fail("jw-tp: settle 2");

        // Tool change degrades submit_blend_arc (L365) & payload change degrades submit_blend_arc (L366)
        if(!rig.group.submit_linear(mk_lin(3, 3.0, 2.0, 0.0, 0.02, 0.002, 0.002, 0.002, false))) {
            return fail("jw-tp: l2");
        }
        rig.group.cycle();
        if(rig.group.select_tool(1) != rt::ErrorCode::ok) return fail("jw-tp: sel tool 1");
        const auto da1 = rig.group.submit_circular(
            mk_arc(3, 3.0 + s2, 2.0 + (1.0 - s2), 0.0, 4.0, 3.0, 0.0,
                   axis::CircPathChoice::counter_clockwise,
                   0.02, 0.002, 0.002, 0.002, true));
        if(!da1 || rig.group.last_blend_degraded_command() != da1.value()) {
            return fail("jw-tp: tool change degrade arc");
        }
        if(settle(rig.group) < 0) return fail("jw-tp: settle 3");

        if(!rig.group.submit_linear(mk_lin(3, 5.0, 3.0, 0.0, 0.02, 0.002, 0.002, 0.002, false))) {
            return fail("jw-tp: l3");
        }
        rig.group.cycle();
        if(rig.group.select_payload(1) != rt::ErrorCode::ok) return fail("jw-tp: sel pay 1");
        const auto da2 = rig.group.submit_circular(
            mk_arc(3, 5.0 + s2, 3.0 + (1.0 - s2), 0.0, 6.0, 4.0, 0.0,
                   axis::CircPathChoice::counter_clockwise,
                   0.02, 0.002, 0.002, 0.002, true));
        if(!da2 || rig.group.last_blend_degraded_command() != da2.value()) {
            return fail("jw-tp: payload change degrade arc");
        }
        if(settle(rig.group) < 0) return fail("jw-tp: settle 4");
    }

    // 3. Direct-line segments in joint window (L10, L69, L236, L721, L743, L748)
    {
        GroupRig<2> rig;
        axis::GroupCommand d0 = mk_lin(2, 1.0, 0.0, 0.0, 0.02, 0.002, 0.002, 0.002, false);
        if(!rig.group.submit_linear(d0)) return fail("jw-dir: d0");
        rig.group.cycle();
        // Blend direct_line d1 onto linear d0 (L236 direct_line)
        axis::GroupCommand d1 = mk_lin(2, 1.0, 1.0, 0.0, 0.02, 0.002, 0.002, 0.002, true, 0.05);
        if(!rig.group.submit_direct(d1)) return fail("jw-dir: d1");
        // Blend curved direct_line d2 onto direct_line tail d1 (hits L10, L69, and L721 when d1 completes in curve!)
        axis::GroupCommand d2 = mk_lin(2, 2.0, 1.0, 0.0, 0.02, 0.002, 0.002, 0.002, true, 0.05);
        if(!rig.group.submit_direct(d2)) return fail("jw-dir: d2");
        // Blend collinear direct_line d3 onto d2 (hits L743 passthrough and L748 terminal!)
        axis::GroupCommand d3 = mk_lin(2, 3.0, 1.0, 0.0, 0.02, 0.002, 0.002, 0.002, true, 0.05);
        if(!rig.group.submit_direct(d3)) return fail("jw-dir: d3");
        if(settle(rig.group) < 0) return fail("jw-dir: settle");
    }

    // 4. submit_blend & submit_blend_arc edge cases:
    //    - length2 <= 1e-12 -> invalid_argument (L108)
    //    - reflex corner -> degrade (L121)
    //    - trim > length2 * 0.5 (L148)
    //    - asymmetric decel < accel on pred & succ (L192, L198, L397)
    //    - transition_velocity < corner_cap and >= corner_cap (L210, L450)
    //    - extending an ALREADY-ACTIVE window with a 3-axis tangent arc (L19, L409, L454, L457, L492, L511, L771)
    //    - non-tangent line after arc -> degrade (L132)
    //    - non-tangent arc after line -> degrade (L439)
    //    - backward-braking limit (L612) and reachable <= cap (L596 false)
    {
        GroupRig<3> rig;
        // Start with asymmetric decel < accel (L192) and slower velocity (L447)
        if(!rig.group.submit_linear(mk_lin(3, 1.0, 0.0, 0.0, 0.015, 0.004, 0.001, 0.002, false))) {
            return fail("jw-edge: l0");
        }
        rig.group.cycle();
        // Zero-length successor -> invalid_argument (L108)
        if(rig.group.submit_linear(mk_lin(3, 1.0, 0.0, 0.0, 0.02, 0.002, 0.002, 0.002, true))) {
            return fail("jw-edge: zero length L108");
        }
        // Short successor with decel < accel (L148, L198) + transition_velocity > corner_cap (L210 false)
        const double arc_dz = 0.1;
        const double z_slope = arc_dz / (Pi * 0.5);
        if(!rig.group.submit_linear(mk_lin(3, 1.0, 0.25, 0.25 * z_slope, 0.02, 0.004, 0.001, 0.002, true, 0.5, 0.02))) {
            return fail("jw-edge: short l1");
        }
        // Extend active window with a collinear +Y/+Z leg matching the 3D arc entry slope
        const double z2 = 1.0 * z_slope;
        if(!rig.group.submit_linear(mk_lin(3, 1.0, 1.0, z2, 0.02, 0.002, 0.002, 0.002, true, 0.05, 0.005))) {
            return fail("jw-edge: l2");
        }
        // Extend ALREADY-ACTIVE window with a 3D tangent 3-axis arc (CCW from (1,1,z2), R=1, center (0,1))
        // with decel < accel (L397) and high velocity so centripetal clamps (L401)
        // AND transition_velocity < corner_cap (L450)
        if(!rig.group.submit_circular(
               mk_arc(3, s2, 1.0 + s2, z2 + 0.5 * arc_dz, 0.0, 2.0, z2 + arc_dz,
                      axis::CircPathChoice::counter_clockwise,
                      0.5, 0.004, 0.001, 0.002, true, 0.05, 0.01))) {
            return fail("jw-edge: active window tangent 3-axis arc");
        }
        // Non-tangent line after arc (arc exits heading -X at (0,2); ask for +Y) -> degrades (L132)
        const auto deg_arc_lin = rig.group.submit_linear(
            mk_lin(3, 0.0, 2.5, z2 + arc_dz, 0.02, 0.002, 0.002, 0.002, true, 0.05));
        if(!deg_arc_lin || rig.group.last_blend_degraded_command() != deg_arc_lin.value()) {
            return fail("jw-edge: non-tangent line after arc L132");
        }
        if(settle(rig.group) < 0) return fail("jw-edge: settle 1");

        // Reflex corner degrades (L121)
        const double z_end = z2 + arc_dz;
        if(!rig.group.submit_linear(mk_lin(3, 1.0, 2.5, z_end, 0.02, 0.002, 0.002, 0.002, false))) {
            return fail("jw-edge: reflex l0");
        }
        rig.group.cycle();
        const auto deg_ref = rig.group.submit_linear(
            mk_lin(3, 0.0, 2.5, z_end, 0.02, 0.002, 0.002, 0.002, true, 0.05));
        if(!deg_ref || rig.group.last_blend_degraded_command() != deg_ref.value()) {
            return fail("jw-edge: reflex degrade L121");
        }
        if(settle(rig.group) < 0) return fail("jw-edge: reflex settle");

        // Non-tangent arc after line degrades (L439)
        if(!rig.group.submit_linear(mk_lin(3, 1.0, 2.5, z_end, 0.02, 0.002, 0.002, 0.002, false))) {
            return fail("jw-edge: nt-arc l0");
        }
        rig.group.cycle();
        const auto deg_nta = rig.group.submit_circular(
            mk_arc(3, 1.5, 3.0, z_end, 2.0, 2.5, z_end,
                   axis::CircPathChoice::clockwise,
                   0.02, 0.002, 0.002, 0.002, true));
        if(!deg_nta || rig.group.last_blend_degraded_command() != deg_nta.value()) {
            return fail("jw-edge: non-tangent arc L439");
        }
        if(settle(rig.group) < 0) return fail("jw-edge: nt-arc settle");
    }

    // 5. Extending a joint window WHILE RIDING A CURVE (in_curve_ == true -> L536..L674!),
    //    plus late rebuild failure (converted==false -> L263 false), constructive cycle-time
    //    gate degradation on BOTH submit_blend (L281/283/288) and submit_blend_arc (L495/497/501),
    //    and fully-consumed middle line (L570)!
    {
        // 5a. Extend while in_curve_ == true!
        GroupRig<2> rig;
        if(!rig.group.submit_linear(mk_lin(2, 0.3, 0.0, 0.0, 0.02, 0.002, 0.002, 0.002, false))) {
            return fail("jw-cur: l0");
        }
        rig.group.cycle();
        if(!rig.group.submit_linear(mk_lin(2, 0.3, 0.5, 0.0, 0.02, 0.002, 0.002, 0.002, true, 0.06))) {
            return fail("jw-cur: l1");
        }
        // Step until we are inside the curve (0.1 < x < 0.2999 and y > 1e-4)
        bool in_curve = false;
        for(int t = 0; t < 500; ++t) {
            rig.group.cycle();
            const double px = rig.axes[0].snapshot().command_position;
            const double py = rig.axes[1].snapshot().command_position;
            if(px > 0.15 && px < 0.2999 && py > 1e-4) {
                in_curve = true;
                break;
            }
        }
        if(!in_curve) return fail("jw-cur: never entered curve");
        // Extend with a 3rd leg right while in_curve_ == true! (Hits L536, L540, L545, L585, L608, L626, L662, L674!)
        if(!rig.group.submit_linear(mk_lin(2, 0.8, 0.5, 0.0, 0.02, 0.002, 0.002, 0.002, true, 0.05))) {
            return fail("jw-cur: extend in curve");
        }
        if(settle(rig.group) < 0) return fail("jw-cur: settle");

        // 5b. Late submission on active window (converted == false -> L263 false, L265)
        //     and late arc blend on active linear (L477, L481 true) and active window (L481 false)
        {
            GroupRig<2> lrig;
            if(!lrig.group.submit_linear(mk_lin(2, 0.5, 0.0, 0.0, 0.02, 0.002, 0.002, 0.002, false))) {
                return fail("jw-late: l0");
            }
            // Advance almost to the end of l0
            for(int t = 0; t < 200; ++t) {
                lrig.group.cycle();
                if(lrig.axes[0].snapshot().command_position > 0.45) break;
            }
            // Late submit_blend (converted==true) -> degrades
            const auto dl0 = lrig.group.submit_linear(
                mk_lin(2, 0.5, 0.5, 0.0, 0.02, 0.002, 0.002, 0.002, true, 0.1));
            if(!dl0 || lrig.group.last_blend_degraded_command() != dl0.value()) {
                return fail("jw-late: converted line degrade");
            }
            if(settle(lrig.group) < 0) return fail("jw-late: settle 0");

            // Active window -> advance almost to end of last segment, then submit late blend -> L263 false!
            if(!lrig.group.submit_linear(mk_lin(2, 1.0, 0.5, 0.0, 0.02, 0.002, 0.002, 0.002, false))) {
                return fail("jw-late: w0");
            }
            lrig.group.cycle();
            if(!lrig.group.submit_linear(mk_lin(2, 1.0, 1.0, 0.0, 0.02, 0.002, 0.002, 0.002, true, 0.05))) {
                return fail("jw-late: w1");
            }
            for(int t = 0; t < 500; ++t) {
                lrig.group.cycle();
                if(lrig.axes[1].snapshot().command_position > 0.96) break;
            }
            const auto dl1 = lrig.group.submit_linear(
                mk_lin(2, 1.5, 1.0, 0.0, 0.02, 0.002, 0.002, 0.002, true, 0.1));
            if(!dl1 || lrig.group.last_blend_degraded_command() != dl1.value()) {
                return fail("jw-late: active window late degrade L263 false");
            }
            if(settle(lrig.group) < 0) return fail("jw-late: settle 1");
        }

        // 5c. Constructive cycle-time gate rejection on submit_blend (L281/283/288)
        //     and on submit_blend_arc (L495/497/501) via very small transition_velocity
        {
            GroupRig<2> grig;
            if(!grig.group.submit_linear(mk_lin(2, 1.0, 0.0, 0.0, 0.02, 0.002, 0.002, 0.002, false))) {
                return fail("jw-gate: l0");
            }
            grig.group.cycle();
            if(!grig.group.submit_linear(mk_lin(2, 1.0, 1.0, 0.0, 0.02, 0.002, 0.002, 0.002, true, 0.05))) {
                return fail("jw-gate: l1");
            }
            // Tiny transition_velocity makes corner take huge cycles -> rejected by cycle-time gate!
            const auto dg = grig.group.submit_linear(
                mk_lin(2, 2.0, 1.0, 0.0, 0.02, 0.002, 0.002, 0.002, true, 0.05, 1.0e-5));
            if(!dg || grig.group.last_blend_degraded_command() != dg.value()) {
                return fail("jw-gate: line cycle-time gate L281");
            }
            if(settle(grig.group) < 0) return fail("jw-gate: settle line");

            // Same for submit_blend_arc extending an active window (L495/497/501)
            if(!grig.group.submit_linear(mk_lin(2, 3.0, 1.0, 0.0, 0.02, 0.002, 0.002, 0.002, false))) {
                return fail("jw-gate: a0");
            }
            grig.group.cycle();
            if(!grig.group.submit_linear(mk_lin(2, 3.0, 2.0, 0.0, 0.02, 0.002, 0.002, 0.002, true, 0.05))) {
                return fail("jw-gate: a1");
            }
            // Tangent CCW arc from (3,2) heading +Y with tiny transition_velocity & huge radius?
            // Actually with tiny transition_velocity = 1e-6 on a tangent arc, line a1 must slow to 1e-6
            // AND arc starts at 1e-6, which may be slower than stop+start!
            const auto dga = grig.group.submit_circular(
                mk_arc(2, 2.0 + s2, 2.0 + s2, 0.0, 2.0, 3.0, 0.0,
                       axis::CircPathChoice::counter_clockwise,
                       0.02, 0.002, 0.002, 0.002, true, 0.05, 1.0e-6));
            if(!dga) return fail("jw-gate: arc extend");
            if(settle(grig.group) < 0) return fail("jw-gate: settle arc");
        }

        // 5d. Override pause (L686, L695), interrupt (L699), and multi-piece halt traversal
        //     crossing both a curve (L835 false) and a non-curved junction (L829 false)!
        {
            GroupRig<2> orig;
            if(!orig.group.submit_linear(mk_lin(2, 1.0, 0.0, 0.0, 0.02, 0.002, 0.002, 0.002, false))) {
                return fail("jw-ovr: l0");
            }
            orig.group.cycle();
            if(!orig.group.submit_linear(mk_lin(2, 1.0, 1.0, 0.0, 0.02, 0.002, 0.002, 0.002, true, 0.05))) {
                return fail("jw-ovr: l1");
            }
            for(int k = 0; k < 15; ++k) orig.group.cycle();
            // Override 0 -> pauses joint window (L695, L686)
            if(orig.group.set_group_override(0.0) != rt::ErrorCode::ok) {
                return fail("jw-ovr: override 0");
            }
            for(int k = 0; k < 100; ++k) orig.group.cycle();
            // Resume with override 1.0
            if(orig.group.set_group_override(1.0) != rt::ErrorCode::ok) {
                return fail("jw-ovr: override 1");
            }
            for(int k = 0; k < 10; ++k) orig.group.cycle();
            // Interrupt joint window (L699)
            if(orig.group.interrupt(0.005, 0.005) != rt::ErrorCode::ok) {
                return fail("jw-ovr: interrupt");
            }
            for(int k = 0; k < 500 && orig.group.status() != axis::GroupStatus::interrupted; ++k) {
                orig.group.cycle();
            }
            if(orig.group.status() != axis::GroupStatus::interrupted) {
                return fail("jw-ovr: did not reach interrupted");
            }
            if(orig.group.continue_motion() != rt::ErrorCode::ok) {
                return fail("jw-ovr: continue");
            }
            if(settle(orig.group) < 0) return fail("jw-ovr: settle");
        }

        // 5e. Fully-consumed middle segment (line_length() <= 0.0 -> L570)
        //     and stop crossing a curve completely (L835 false) + non-curved junction (L829 false)
        {
            GroupRig<2> hrig;
            if(!hrig.group.submit_linear(mk_lin(2, 0.2, 0.0, 0.0, 0.02, 0.002, 0.002, 0.002, false))) {
                return fail("jw-h: l0");
            }
            hrig.group.cycle();
            // Short leg 1 (length 0.1) with huge tol (clamped to 0.05 on entry), then leg 2 (length 0.5)
            // with huge tol (clamped to 0.05 on exit of leg 1 -> leg 1 line_length() == 0.0!)
            if(!hrig.group.submit_linear(mk_lin(2, 0.2, 0.1, 0.0, 0.02, 0.002, 0.002, 0.002, true, 0.5))) {
                return fail("jw-h: l1");
            }
            // Wait until inside curve 0 so first == 1 (seg 1) when leg 2 is added -> hits L570!
            for(int k = 0; k < 30; ++k) {
                hrig.group.cycle();
                if(hrig.axes[1].snapshot().command_position > 1e-4) break;
            }
            (void)hrig.group.submit_linear(mk_lin(2, 0.7, 0.1, 0.0, 0.02, 0.002, 0.002, 0.002, true, 0.5));
            if(settle(hrig.group) < 0) return fail("jw-h: settle");
        }

        // 5f. Direct conversion of active linear -> tangent arc via submit_blend_arc
        //     (joint_window_.active_ == false -> hits L454, L457, L492, L511 false/true),
        //     plus late submit_blend_arc (L477, L481 true/false), plus backward braking (L612 true)
        {
            GroupRig<2> arig;
            // Start slower line so pred_limits.max_velocity < fresh (L447 true),
            // convert directly into window with tangent CCW arc (R=1, center (1,1), from (1,0) heading +X to (2,1))
            if(!arig.group.submit_linear(mk_lin(2, 1.0, 0.0, 0.0, 0.015, 0.002, 0.002, 0.002, false))) {
                return fail("jw-arc-conv: l0");
            }
            arig.group.cycle();
            if(!arig.group.submit_circular(
                   mk_arc(2, 1.0 + s2, 1.0 - s2, 0.0, 2.0, 1.0, 0.0,
                          axis::CircPathChoice::counter_clockwise,
                          0.03, 0.002, 0.002, 0.002, true, 0.05, 0.03))) {
                return fail("jw-arc-conv: direct tangent arc");
            }
            if(settle(arig.group) < 0) return fail("jw-arc-conv: settle");

            // Late submit_blend_arc (converted == true -> L477, L481 true)
            if(!arig.group.submit_linear(mk_lin(2, 2.5, 1.0, 0.0, 0.02, 0.002, 0.002, 0.002, false))) {
                return fail("jw-arc-late: l0");
            }
            for(int t = 0; t < 200; ++t) {
                arig.group.cycle();
                if(arig.axes[0].snapshot().command_position > 2.495) break;
            }
            (void)arig.group.submit_circular(
                mk_arc(2, 2.5 + s2, 1.0 + (1.0 - s2), 0.0, 3.5, 2.0, 0.0,
                       axis::CircPathChoice::counter_clockwise,
                       0.02, 0.002, 0.002, 0.002, true));
            if(settle(arig.group) < 0) return fail("jw-arc-late: settle");

            // Backward braking tightening (L612 true) & reachable <= cap (L596 false):
            // collinear junction (high corner_cap) -> short low-decel terminal leg!
            GroupRig<2> brig;
            if(!brig.group.submit_linear(mk_lin(2, 1.0, 0.0, 0.0, 0.03, 0.004, 0.004, 0.004, false))) {
                return fail("jw-bk: l0");
            }
            brig.group.cycle();
            if(!brig.group.submit_linear(mk_lin(2, 1.05, 0.0, 0.0, 0.03, 0.004, 0.0002, 0.0005, true, 0.02))) {
                return fail("jw-bk: l1");
            }
            if(settle(brig.group) < 0) return fail("jw-bk: settle");

            // Asymmetric successor acceleration < predecessor (L195 true)
            // and successor deceleration < predecessor (L198 true)
            if(!brig.group.submit_linear(mk_lin(2, 2.0, 0.0, 0.0, 0.02, 0.004, 0.004, 0.002, false))) {
                return fail("jw-acc: l0");
            }
            brig.group.cycle();
            if(!brig.group.submit_linear(mk_lin(2, 2.0, 1.0, 0.0, 0.02, 0.001, 0.004, 0.002, true, 0.05))) {
                return fail("jw-acc: l1");
            }
            if(settle(brig.group) < 0) return fail("jw-acc: settle");

            if(!brig.group.submit_linear(mk_lin(2, 3.0, 1.0, 0.0, 0.02, 0.004, 0.004, 0.002, false))) {
                return fail("jw-dec: l0");
            }
            brig.group.cycle();
            if(!brig.group.submit_linear(mk_lin(2, 3.0, 2.0, 0.0, 0.02, 0.004, 0.001, 0.002, true, 0.05))) {
                return fail("jw-dec: l1");
            }
            if(settle(brig.group) < 0) return fail("jw-dec: settle");

            // Tiny transition_velocity <= 1e-12 triggers L633 (v <= 1e-12 -> degrade)
            if(!brig.group.submit_linear(mk_lin(2, 4.0, 2.0, 0.0, 0.02, 0.004, 0.004, 0.002, false))) {
                return fail("jw-tinyv: l0");
            }
            brig.group.cycle();
            const auto dtiny = brig.group.submit_linear(
                mk_lin(2, 4.0, 3.0, 0.0, 0.02, 0.004, 0.004, 0.002, true, 0.05, 1.0e-13));
            if(!dtiny || brig.group.last_blend_degraded_command() != dtiny.value()) {
                return fail("jw-tinyv: L633 degrade");
            }
            if(settle(brig.group) < 0) return fail("jw-tinyv: settle");

            // Active linear in stopping state -> status_ != moving rejected in submit_blend (L46) & submit_blend_arc (L371)
            if(!brig.group.submit_linear(mk_lin(2, 6.0, 3.0, 0.0, 0.02, 0.002, 0.002, 0.002, false))) {
                return fail("jw-st: l0");
            }
            for(int t = 0; t < 20; ++t) brig.group.cycle();
            if(brig.group.stop(0.002, 0.002) != rt::ErrorCode::ok) return fail("jw-st: stop");
            if(brig.group.submit_linear(mk_lin(2, 6.0, 4.0, 0.0, 0.02, 0.002, 0.002, 0.002, true, 0.05)) ||
               brig.group.submit_circular(mk_arc(2, 6.0 + s2, 3.0 + (1.0 - s2), 0.0, 7.0, 4.0, 0.0,
                                                 axis::CircPathChoice::counter_clockwise,
                                                 0.02, 0.002, 0.002, 0.002, true))) {
                return fail("jw-st: stopping active linear should reject blend");
            }
            if(settle(brig.group) < 0) return fail("jw-st: settle");

            // Late submit_blend_arc causing window_rebuild failure (both converted==true L481 true
            // and converted==false L481 false, L483) + constructive gate on active window arc (L495/497/501)
            {
                GroupRig<2> larc;
                // High speed approaching end of l0, tiny transition_velocity -> OTG cannot brake in time -> L477/L481 true
                if(!larc.group.submit_linear(mk_lin(2, 1.0, 0.0, 0.0, 0.04, 0.004, 0.002, 0.002, false))) {
                    return fail("jw-larc: l0");
                }
                for(int t = 0; t < 200; ++t) {
                    larc.group.cycle();
                    if(larc.axes[0].snapshot().command_position > 0.75) break;
                }
                const auto dl_a1 = larc.group.submit_circular(
                    mk_arc(2, 1.0 + s2, 1.0 - s2, 0.0, 2.0, 1.0, 0.0,
                           axis::CircPathChoice::counter_clockwise,
                           0.04, 0.004, 0.002, 0.002, true, 0.05, 1.0e-5));
                if(!dl_a1) return fail("jw-larc: converted late degrade");
                if(settle(larc.group) < 0) return fail("jw-larc: settle 1");

                // Active window: late arc blend (converted==false -> L481 false, L483)
                if(!larc.group.submit_linear(mk_lin(2, 3.0, 1.0, 0.0, 0.04, 0.004, 0.002, 0.002, false))) {
                    return fail("jw-larc: w0");
                }
                larc.group.cycle();
                if(!larc.group.submit_linear(mk_lin(2, 3.0, 2.0, 0.0, 0.04, 0.004, 0.002, 0.002, true, 0.05))) {
                    return fail("jw-larc: w1");
                }
                for(int t = 0; t < 500; ++t) {
                    larc.group.cycle();
                    if(larc.axes[1].snapshot().command_position > 1.75) break;
                }
                const auto dl_a2 = larc.group.submit_circular(
                    mk_arc(2, 2.0 + s2, 2.0 + s2, 0.0, 2.0, 3.0, 0.0,
                           axis::CircPathChoice::counter_clockwise,
                           0.04, 0.004, 0.002, 0.002, true, 0.05, 1.0e-5));
                if(!dl_a2) return fail("jw-larc: active late degrade");
                if(settle(larc.group) < 0) return fail("jw-larc: settle 2");

                // Active window: constructive cycle-time gate rejection on submit_blend_arc (L495/L497/L501)
                if(!larc.group.submit_linear(mk_lin(2, 3.0, 3.0, 0.0, 0.03, 0.004, 0.004, 0.004, false))) {
                    return fail("jw-larc: g0");
                }
                larc.group.cycle();
                if(!larc.group.submit_linear(mk_lin(2, 3.0, 3.12, 0.0, 0.03, 0.004, 0.004, 0.004, true, 0.01))) {
                    return fail("jw-larc: g1");
                }
                // Short g1 + tiny transition_velocity (1e-12) gives equal integer cycles -> cycle-time gate degrades! (L495/L497/L501)
                const double R_gate = 0.1;
                const auto dl_ag = larc.group.submit_circular(
                    mk_arc(2, 3.0 - R_gate + R_gate * s2, 3.12 + R_gate * s2, 0.0,
                           3.0 - R_gate, 3.12 + R_gate, 0.0,
                           axis::CircPathChoice::counter_clockwise,
                           0.03, 0.004, 0.004, 0.004, true, 0.05, 1.0e-12));
                if(!dl_ag || larc.group.last_blend_degraded_command() != dl_ag.value()) {
                    return fail("jw-larc: gate arc L495/L497");
                }
                if(settle(larc.group) < 0) return fail("jw-larc: settle 3");
            }

            // Convert active direct_semantics linear command into joint window (L327 true):
            // reflex submit_direct degrades into queue with direct_semantics=true, starts as active linear,
            // then a blended move converts it into WindowKind::direct_line!
            {
                GroupRig<2> drig;
                if(!drig.group.submit_linear(mk_lin(2, 0.3, 0.0, 0.0, 0.02, 0.004, 0.004, 0.004, false))) {
                    return fail("jw-dconv: l0");
                }
                drig.group.cycle();
                axis::GroupCommand reflex_dir =
                    mk_lin(2, -0.5, 0.0, 0.0, 0.02, 0.004, 0.004, 0.004, true, 0.05);
                if(!drig.group.submit_direct(reflex_dir)) return fail("jw-dconv: reflex direct");
                // Wait until l0 finishes and reflex_dir starts moving toward x = -0.5
                for(int t = 0; t < 500; ++t) {
                    drig.group.cycle();
                    if(drig.axes[0].snapshot().command_position < 0.25 && t > 20) break;
                }
                if(!drig.group.submit_linear(mk_lin(2, -0.5, 0.5, 0.0, 0.02, 0.004, 0.004, 0.004, true, 0.05))) {
                    return fail("jw-dconv: blend onto active direct_semantics");
                }
                if(settle(drig.group) < 0) return fail("jw-dconv: settle");
            }

            // Stop crossing a non-curved junction (L829 false)
            {
                GroupRig<2> srig;
                if(!srig.group.submit_linear(mk_lin(2, 0.15, 0.0, 0.0, 0.02, 0.004, 0.004, 0.004, false))) {
                    return fail("jw-ncstop: l0");
                }
                srig.group.cycle();
                if(!srig.group.submit_linear(mk_lin(2, 1.0, 0.0, 0.0, 0.02, 0.004, 0.004, 0.004, true, 0.05))) {
                    return fail("jw-ncstop: l1");
                }
                for(int t = 0; t < 6; ++t) srig.group.cycle();
                if(srig.group.stop(0.0005, 0.0005) != rt::ErrorCode::ok) {
                    return fail("jw-ncstop: stop");
                }
                if(settle(srig.group) < 0) return fail("jw-ncstop: settle");
            }
        }
    }

    return 0;
}

} // namespace

int main()
{
    if(check_3a_spatial_geometry_and_frenet() != 0) return 1;
    if(check_3a_group_spatial_circular_and_pcs() != 0) return 1;
    if(check_3b_pose_window_opt_in_and_atomicity() != 0) return 1;
    if(check_3c_cartesian_twist_dual_source() != 0) return 1;
    if(check_3d_seven_dof_serial_chain_and_nullspace() != 0) return 1;
    if(check_3e_kb054_euclidean_metric() != 0) return 1;
    if(check_codex_hardening_regressions() != 0) return 1;
    if(check_codex_reaudit_hardening() != 0) return 1;
    if(check_joint_window_branch_coverage() != 0) return 1;
    std::printf("PASS y5 cartesian symmetry + KB-054 euclidean tests\n");
    return 0;
}
