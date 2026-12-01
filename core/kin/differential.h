#pragma once

// Math-Max Step 5 (Y7b2b): optional non-breaking companion interface providing
// exact closed-form first and second joint arc-length derivatives (dq/ds,
// d^2q/ds^2) along translational Cartesian LINE paths without modifying
// kin::Kinematics vtables or introducing RTTI.
// Normative spec: doc/compliance/cartesian-target-takeover-semantics.md (D01).
//
// RT-SAFE: zero heap allocation, no locks, no exceptions, no OS calls, no
// wall-clock access, no floating-point time state, no finite differences.

#include <cmath>
#include <cstddef>

#include "geom/geometry.h"
#include "rt/error.h"

namespace plcopen::core::kin
{

// Provable global interval upper bounds for (q_s, q_ss, q_sss) and joint range
// along an entire translational line segment x(s) = plugin_point + s * unit_direction
// for s in [0, path_length] on the configuration branch of `start_joints`.
// Used by CartesianTakeoverPlanner to certify long tails (base_dur > MaxReplayCycles)
// via the Peano Kernel Theorem without heuristic sampling or finite differences.
struct LineDerivativeBounds
{
    double qs_pos[3] = {};
    double qs_neg[3] = {};
    double qs_abs[3] = {};
    double qss_abs[3] = {};
    double qsss_abs[3] = {};
    double q_min[3] = {};
    double q_max[3] = {};
    double min_singularity_margin = 0.0;
    bool has_joint_range = false;
};

class TranslationPathDifferential
{
public:
    virtual ~TranslationPathDifferential() = default;

    virtual std::size_t joint_count() const = 0;

    // Evaluates closed-form first and second joint derivatives with respect to
    // Cartesian arc length s along x(s) = plugin_point + s * unit_direction at
    // s = 0 on the exact configuration branch of `base_joints`.
    // Does not mutate q_s_out / q_ss_out on failure.
    virtual rt::ErrorCode line_derivatives(geom::Vec3 plugin_point,
                                           geom::Vec3 unit_direction,
                                           const double *base_joints,
                                           std::size_t joint_count,
                                           double *q_s_out,
                                           double *q_ss_out) const = 0;

    // Optional certified global interval bounds over the entire segment
    // s in [0, path_length]. Implementations overriding this MUST return
    // mathematically proven upper bounds (never finite-difference heuristics).
    // Default returns rt::ErrorCode::unsupported, causing the planner to
    // require full tick-by-tick replay (base_dur + 2 <= MaxReplayCycles) and
    // reject uncertified long tails fail-closed.
    virtual rt::ErrorCode line_derivative_bounds(geom::Vec3 plugin_point,
                                                 geom::Vec3 unit_direction,
                                                 double path_length,
                                                 const double *start_joints,
                                                 std::size_t joint_count,
                                                 LineDerivativeBounds &bounds_out) const
    {
        (void)plugin_point;
        (void)unit_direction;
        (void)path_length;
        (void)start_joints;
        (void)joint_count;
        (void)bounds_out;
        return rt::ErrorCode::unsupported;
    }

    // Optional closed-form forward velocity mapping v_tcp = J(q) * dq in the
    // plugin's Cartesian frame (zero finite differences, immune to large-offset
    // subtraction cancellation). Default returns `unsupported`.
    virtual rt::ErrorCode forward_velocity(const double *joints,
                                           const double *joint_velocities,
                                           std::size_t joint_count,
                                           geom::Vec3 &linear_velocity_out) const
    {
        (void)joints;
        (void)joint_velocities;
        (void)joint_count;
        (void)linear_velocity_out;
        return rt::ErrorCode::unsupported;
    }
};

namespace detail
{

inline bool is_finite_vec3(geom::Vec3 v)
{
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

inline double norm3_safe(double x, double y, double z)
{
    return std::hypot(std::hypot(x, y), z);
}

inline bool is_unit_direction(geom::Vec3 d)
{
    if(!is_finite_vec3(d)) {
        return false;
    }
    const double n = norm3_safe(d.x, d.y, d.z);
    return std::isfinite(n) && std::fabs(n - 1.0) <= 1.0e-6;
}

} // namespace detail

// Closed-form differential companion for kin::CartesianGantry:
//   x_i = scale_i * q_i + offset_i  =>  dq_i/ds = d_i / scale_i, d^2q_i/ds^2 = 0.
class CartesianGantryDifferential final : public TranslationPathDifferential
{
public:
    static constexpr double FkConsistencyTolerance = 1.0e-6;

    CartesianGantryDifferential(std::size_t axis_count,
                                const double *scale,
                                const double *offset)
        : count_(axis_count)
    {
        if(scale != nullptr && offset != nullptr && axis_count >= 2 && axis_count <= 3) {
            bool ok = true;
            for(std::size_t i = 0; i < axis_count; ++i) {
                scale_[i] = scale[i];
                offset_[i] = offset[i];
                if(!std::isfinite(scale_[i]) || scale_[i] == 0.0 || !std::isfinite(offset_[i])) {
                    ok = false;
                }
            }
            valid_ = ok;
        }
    }

    std::size_t joint_count() const override
    {
        return count_;
    }

    rt::ErrorCode line_derivatives(geom::Vec3 plugin_point,
                                   geom::Vec3 unit_direction,
                                   const double *base_joints,
                                   std::size_t joint_count,
                                   double *q_s_out,
                                   double *q_ss_out) const override
    {
        if(!valid_ || joint_count != count_ || base_joints == nullptr ||
           q_s_out == nullptr || q_ss_out == nullptr ||
           !detail::is_finite_vec3(plugin_point) ||
           !detail::is_unit_direction(unit_direction)) {
            return rt::ErrorCode::invalid_argument;
        }
        if(count_ == 2 && std::fabs(unit_direction.z) > 1.0e-6) {
            return rt::ErrorCode::invalid_argument;
        }
        for(std::size_t i = 0; i < count_; ++i) {
            if(!std::isfinite(base_joints[i])) {
                return rt::ErrorCode::invalid_argument;
            }
        }

        const double fk_x = scale_[0] * base_joints[0] + offset_[0];
        const double fk_y = scale_[1] * base_joints[1] + offset_[1];
        const double fk_z = count_ > 2 ? (scale_[2] * base_joints[2] + offset_[2]) : 0.0;
        const double fk_err = detail::norm3_safe(
            fk_x - plugin_point.x, fk_y - plugin_point.y, fk_z - plugin_point.z);
        if(!std::isfinite(fk_err) || fk_err > FkConsistencyTolerance) {
            return rt::ErrorCode::invalid_argument;
        }

        const double dir[3] = {unit_direction.x, unit_direction.y, unit_direction.z};
        double qs[3] = {};
        for(std::size_t i = 0; i < count_; ++i) {
            qs[i] = dir[i] / scale_[i];
            if(!std::isfinite(qs[i])) {
                return rt::ErrorCode::invalid_argument;
            }
        }
        for(std::size_t i = 0; i < count_; ++i) {
            q_s_out[i] = qs[i];
            q_ss_out[i] = 0.0;
        }
        return rt::ErrorCode::ok;
    }

    rt::ErrorCode line_derivative_bounds(geom::Vec3 plugin_point,
                                         geom::Vec3 unit_direction,
                                         double path_length,
                                         const double *start_joints,
                                         std::size_t joint_count,
                                         LineDerivativeBounds &bounds_out) const override
    {
        if(!std::isfinite(path_length) || path_length <= 1.0e-12) {
            return rt::ErrorCode::invalid_argument;
        }
        double qs[3] = {};
        double qss[3] = {};
        const rt::ErrorCode rc = line_derivatives(
            plugin_point, unit_direction, start_joints, joint_count, qs, qss);
        if(rc != rt::ErrorCode::ok) {
            return rc;
        }
        LineDerivativeBounds b{};
        b.min_singularity_margin = 1.0;
        b.has_joint_range = true;
        for(std::size_t i = 0; i < count_; ++i) {
            const double q0 = start_joints[i];
            const double qL = q0 + qs[i] * path_length;
            if(!std::isfinite(qL)) {
                return rt::ErrorCode::infeasible;
            }
            const double aq = std::fabs(qs[i]);
            b.qs_pos[i] = qs[i] > 0.0 ? qs[i] : 0.0;
            b.qs_neg[i] = qs[i] < 0.0 ? -qs[i] : 0.0;
            b.qs_abs[i] = aq;
            b.qss_abs[i] = 0.0;
            b.qsss_abs[i] = 0.0;
            b.q_min[i] = q0 < qL ? q0 : qL;
            b.q_max[i] = q0 > qL ? q0 : qL;
        }
        bounds_out = b;
        return rt::ErrorCode::ok;
    }

    rt::ErrorCode forward_velocity(const double *joints,
                                   const double *joint_velocities,
                                   std::size_t joint_count,
                                   geom::Vec3 &linear_velocity_out) const override
    {
        if(!valid_ || joint_count != count_ || joints == nullptr ||
           joint_velocities == nullptr) {
            return rt::ErrorCode::invalid_argument;
        }
        double v[3] = {0.0, 0.0, 0.0};
        for(std::size_t i = 0; i < count_; ++i) {
            if(!std::isfinite(joints[i]) || !std::isfinite(joint_velocities[i])) {
                return rt::ErrorCode::invalid_argument;
            }
            v[i] = scale_[i] * joint_velocities[i];
            if(!std::isfinite(v[i])) {
                return rt::ErrorCode::invalid_argument;
            }
        }
        linear_velocity_out = {v[0], v[1], v[2]};
        return rt::ErrorCode::ok;
    }

private:
    std::size_t count_ = 0;
    double scale_[3] = {1.0, 1.0, 1.0};
    double offset_[3] = {0.0, 0.0, 0.0};
    bool valid_ = false;
};

// Closed-form differential companion for kin::Scara (2R or 2R+Z):
//   x = L1*cos(t1) + L2*cos(t1+t2)
//   y = L1*sin(t1) + L2*sin(t1+t2)
//   z = q2 (when with_z)
// Exact first and second arc-length derivatives along x''(s) = 0 on the branch
// of base_joints; fails closed with `infeasible` when |sin(t2)| <= 1e-6.
class ScaraDifferential final : public TranslationPathDifferential
{
public:
    static constexpr double FkConsistencyTolerance = 1.0e-6;
    static constexpr double MinSinTheta2 = 1.0e-6;

    ScaraDifferential(double link1, double link2, bool with_z)
        : link1_(link1)
        , link2_(link2)
        , with_z_(with_z)
        , valid_(std::isfinite(link1) && link1 > 0.0 && std::isfinite(link2) && link2 > 0.0)
    {
    }

    std::size_t joint_count() const override
    {
        return with_z_ ? 3 : 2;
    }

    rt::ErrorCode line_derivatives(geom::Vec3 plugin_point,
                                   geom::Vec3 unit_direction,
                                   const double *base_joints,
                                   std::size_t joint_count,
                                   double *q_s_out,
                                   double *q_ss_out) const override
    {
        const std::size_t expected = this->joint_count();
        if(!valid_ || joint_count != expected || base_joints == nullptr ||
           q_s_out == nullptr || q_ss_out == nullptr ||
           !detail::is_finite_vec3(plugin_point) ||
           !detail::is_unit_direction(unit_direction)) {
            return rt::ErrorCode::invalid_argument;
        }
        if(!with_z_ && std::fabs(unit_direction.z) > 1.0e-6) {
            return rt::ErrorCode::invalid_argument;
        }
        for(std::size_t i = 0; i < expected; ++i) {
            if(!std::isfinite(base_joints[i])) {
                return rt::ErrorCode::invalid_argument;
            }
        }

        const double t1 = base_joints[0];
        const double t2 = base_joints[1];
        const double t12 = t1 + t2;
        if(!std::isfinite(t12)) {
            return rt::ErrorCode::invalid_argument;
        }
        const double c1 = std::cos(t1);
        const double s1 = std::sin(t1);
        const double c2 = std::cos(t2);
        const double s2 = std::sin(t2);
        const double c12 = std::cos(t12);
        const double s12 = std::sin(t12);

        const double fk_x = link1_ * c1 + link2_ * c12;
        const double fk_y = link1_ * s1 + link2_ * s12;
        const double fk_z = with_z_ ? base_joints[2] : 0.0;
        const double fk_err = detail::norm3_safe(
            fk_x - plugin_point.x, fk_y - plugin_point.y, fk_z - plugin_point.z);
        if(!std::isfinite(fk_err) || fk_err > FkConsistencyTolerance) {
            return rt::ErrorCode::invalid_argument;
        }

        if(!std::isfinite(s2) || std::fabs(s2) <= MinSinTheta2) {
            return rt::ErrorCode::infeasible;
        }

        const double denom1 = link1_ * s2;
        const double denom12 = link1_ * link2_ * s2;
        if(!std::isfinite(denom1) || denom1 == 0.0 ||
           !std::isfinite(denom12) || denom12 == 0.0) {
            return rt::ErrorCode::infeasible;
        }

        const double dx = unit_direction.x;
        const double dy = unit_direction.y;
        const double t1_s = (c12 * dx + s12 * dy) / denom1;
        const double t2_s =
            (-(link1_ * c1 + link2_ * c12) * dx - (link1_ * s1 + link2_ * s12) * dy) / denom12;
        const double w12 = t1_s + t2_s;
        const double w1_sq = t1_s * t1_s;
        const double w12_sq = w12 * w12;

        const double t1_ss = (link1_ * c2 * w1_sq + link2_ * w12_sq) / denom1;
        const double t2_ss =
            -((link1_ + link2_ * c2) * link1_ * w1_sq +
              (link2_ + link1_ * c2) * link2_ * w12_sq) /
            denom12;

        if(!std::isfinite(t1_s) || !std::isfinite(t2_s) ||
           !std::isfinite(t1_ss) || !std::isfinite(t2_ss)) {
            return rt::ErrorCode::infeasible;
        }

        q_s_out[0] = t1_s;
        q_s_out[1] = t2_s;
        q_ss_out[0] = t1_ss;
        q_ss_out[1] = t2_ss;
        if(with_z_) {
            q_s_out[2] = unit_direction.z;
            q_ss_out[2] = 0.0;
        }
        return rt::ErrorCode::ok;
    }

    // Closed-form provable global interval upper bounds for (q_s, q_ss, q_sss),
    // singularity margin min |sin(t2)|, and unwrapped joint ranges [q_min, q_max]
    // over the entire segment s in [0, path_length].
    rt::ErrorCode line_derivative_bounds(geom::Vec3 plugin_point,
                                         geom::Vec3 unit_direction,
                                         double path_length,
                                         const double *start_joints,
                                         std::size_t joint_count,
                                         LineDerivativeBounds &bounds_out) const override
    {
        if(!std::isfinite(path_length) || path_length <= 1.0e-12) {
            return rt::ErrorCode::invalid_argument;
        }
        double qs0[3] = {};
        double qss0[3] = {};
        const rt::ErrorCode rc = line_derivatives(
            plugin_point, unit_direction, start_joints, joint_count, qs0, qss0);
        if(rc != rt::ErrorCode::ok) {
            return rc;
        }

        const double t1_0 = start_joints[0];
        const double t2_0 = start_joints[1];
        const double s2_0 = std::sin(t2_0);
        const double sigma = s2_0 >= 0.0 ? 1.0 : -1.0;

        const double x0 = plugin_point.x;
        const double y0 = plugin_point.y;
        const double dx = unit_direction.x;
        const double dy = unit_direction.y;
        const double d_xy = std::hypot(dx, dy);

        LineDerivativeBounds b{};
        b.has_joint_range = true;

        if(dx == 0.0 && dy == 0.0) {
            // Exact pure Z translation: planar joints are strictly stationary.
            b.min_singularity_margin = std::fabs(s2_0);
            b.q_min[0] = b.q_max[0] = t1_0;
            b.q_min[1] = b.q_max[1] = t2_0;
            if(with_z_) {
                const double z0 = start_joints[2];
                const double zL = z0 + unit_direction.z * path_length;
                if(!std::isfinite(zL)) {
                    return rt::ErrorCode::infeasible;
                }
                b.qs_pos[2] = unit_direction.z > 0.0 ? unit_direction.z : 0.0;
                b.qs_neg[2] = unit_direction.z < 0.0 ? -unit_direction.z : 0.0;
                b.qs_abs[2] = std::fabs(unit_direction.z);
                b.q_min[2] = z0 < zL ? z0 : zL;
                b.q_max[2] = z0 > zL ? z0 : zL;
            }
            bounds_out = b;
            return rt::ErrorCode::ok;
        }
        if(!std::isfinite(d_xy) || !(d_xy > 0.0)) {
            return rt::ErrorCode::infeasible;
        }

        const double ux = dx / d_xy;
        const double uy = dy / d_xy;
        const double L_xy = d_xy * path_length;
        const double xL = x0 + dx * path_length;
        const double yL = y0 + dy * path_length;
        const double r0 = std::hypot(x0, y0);
        const double rL = std::hypot(xL, yL);
        if(!std::isfinite(ux) || !std::isfinite(uy) || !std::isfinite(L_xy) ||
           !std::isfinite(xL) || !std::isfinite(yL) ||
           !std::isfinite(r0) || !std::isfinite(rL)) {
            return rt::ErrorCode::infeasible;
        }

        // r^2(s) is a convex parabola on [0, L]:
        //   max r is at {0, L}; min r is at {0, L, s_ca}.
        // Computing planar closest approach in unit planar direction (ux, uy)
        // avoids d_xy^2 underflow even for near-pure-Z long segments.
        double r_max = r0 > rL ? r0 : rL;
        double r_min = r0 < rL ? r0 : rL;
        const double dot0 = x0 * dx + y0 * dy;
        const double proj0 = x0 * ux + y0 * uy;
        if(!std::isfinite(dot0) || !std::isfinite(proj0)) {
            return rt::ErrorCode::infeasible;
        }
        if(proj0 < 0.0 && (-proj0) < L_xy) {
            // Cancellation-free closest-approach radius: |p0 x u_xy|.
            const double r_ca = std::fabs(x0 * uy - y0 * ux);
            if(!std::isfinite(r_ca)) {
                return rt::ErrorCode::infeasible;
            }
            if(r_ca < r_min) {
                r_min = r_ca;
            }
        }

        const double r_outer = link1_ + link2_;
        const double r_inner = std::fabs(link1_ - link2_);
        if(!(r_max < r_outer) || !(r_min > r_inner) || !(r_min > 1.0e-12)) {
            return rt::ErrorCode::infeasible;
        }

        const double two_l1_l2 = 2.0 * link1_ * link2_;
        // Cancellation-free algebraic forms for 1 - c_max and 1 + c_min.
        const double one_minus_cmax =
            ((r_outer - r_max) * (r_outer + r_max)) / two_l1_l2;
        const double one_plus_cmax =
            ((r_max - r_inner) * (r_max + r_inner)) / two_l1_l2;
        const double one_minus_cmin =
            ((r_outer - r_min) * (r_outer + r_min)) / two_l1_l2;
        const double one_plus_cmin =
            ((r_min - r_inner) * (r_min + r_inner)) / two_l1_l2;
        if(!(one_minus_cmax > 0.0) || !(one_plus_cmax > 0.0) ||
           !(one_minus_cmin > 0.0) || !(one_plus_cmin > 0.0)) {
            return rt::ErrorCode::infeasible;
        }

        const double sin_at_rmax = std::sqrt(one_minus_cmax * one_plus_cmax);
        const double sin_at_rmin = std::sqrt(one_minus_cmin * one_plus_cmin);
        // Concavity of sin on [0, pi] guarantees global minimum occurs at {r_min, r_max}.
        const double s_min_raw = sin_at_rmax < sin_at_rmin ? sin_at_rmax : sin_at_rmin;
        const double s_min = s_min_raw * (1.0 - 1.0e-12);
        if(!std::isfinite(s_min) || s_min <= MinSinTheta2) {
            return rt::ErrorCode::infeasible;
        }

        const double c_max = 1.0 - one_minus_cmax;
        const double c_min = one_plus_cmin - 1.0;
        const double abs_cmax = std::fabs(c_max);
        const double abs_cmin = std::fabs(c_min);
        const double C_max = abs_cmax > abs_cmin ? abs_cmax : abs_cmin;

        // Exact analytical global upper bounds over all s in [0, path_length]:
        //   |t1_s|      <= d_xy / (L1 * S_min)
        //   |t1_s+t2_s| <= d_xy / (L2 * S_min)
        //   t2_s(s)      = -(x(s)*dx + y(s)*dy) / (L1 * L2 * sin(t2(s)))
        //   t1_ss        = (L1*cos(t2)*t1_s^2 + L2*(t1_s+t2_s)^2) / (L1*sin(t2))
        //   (t1+t2)_ss   = -(L1*t1_s^2 + L2*cos(t2)*(t1_s+t2_s)^2) / (L2*sin(t2))
        //   t2_ss        = -(d_xy^2 + L1*L2*cos(t2)*t2_s^2) / (L1*L2*sin(t2))
        //   t1_sss       = t1_s^3 + (3*L1*cos(t2)*t1_s*t1_ss + 3*L2*w12*w12_ss) / (L1*sin(t2))
        //   t2_sss       = t2_s^3 - 3*(cos(t2)/sin(t2))*t2_s*t2_ss
        constexpr double kRoundPad = 1.0 + 1.0e-12;
        const double u0 = -dot0;
        const double uL = -(xL * dx + yL * dy);
        const double p_max = std::fabs(u0) > std::fabs(uL) ? std::fabs(u0) : std::fabs(uL);

        const double q1_1 = (d_xy / (link1_ * s_min)) * kRoundPad;
        const double q12_1 = (d_xy / (link2_ * s_min)) * kRoundPad;
        const double denom12_min = link1_ * link2_ * s_min;
        const double q2_1 = (p_max / denom12_min) * kRoundPad;

        const double sig_u0 = sigma * u0;
        const double sig_uL = sigma * uL;
        const double sig_u_hi = sig_u0 > sig_uL ? sig_u0 : sig_uL;
        const double sig_u_lo = sig_u0 < sig_uL ? sig_u0 : sig_uL;
        const double q2_pos = (sig_u_hi > 0.0 ? (sig_u_hi / denom12_min) : 0.0) * kRoundPad;
        const double q2_neg = (sig_u_lo < 0.0 ? (-sig_u_lo / denom12_min) : 0.0) * kRoundPad;

        const double d_xy_sq = d_xy * d_xy;
        const double q1_1_sq = q1_1 * q1_1;
        const double q12_1_sq = q12_1 * q12_1;
        const double q2_1_sq = q2_1 * q2_1;
        const double q1_1_cb = q1_1_sq * q1_1;
        const double q2_1_cb = q2_1_sq * q2_1;
        // Fail closed if any strictly positive planar power underflows to 0.0
        // (prevents returning non-conservative zero Q2/Q3 certificates).
        if(!std::isfinite(q1_1) || !(q1_1 > 0.0) ||
           !std::isfinite(q12_1) || !(q12_1 > 0.0) ||
           !std::isfinite(q2_1) || (p_max > 0.0 && !(q2_1 > 0.0)) ||
           !std::isfinite(d_xy_sq) || !(d_xy_sq > 0.0) ||
           !std::isfinite(q1_1_sq) || !(q1_1_sq > 0.0) ||
           !std::isfinite(q12_1_sq) || !(q12_1_sq > 0.0) ||
           !std::isfinite(q1_1_cb) || !(q1_1_cb > 0.0) ||
           (q2_1 > 0.0 && (!std::isfinite(q2_1_sq) || !(q2_1_sq > 0.0) ||
                           !std::isfinite(q2_1_cb) || !(q2_1_cb > 0.0)))) {
            return rt::ErrorCode::infeasible;
        }

        const double q1_2 =
            ((link1_ * C_max * q1_1_sq + link2_ * q12_1_sq) / (link1_ * s_min)) * kRoundPad;
        const double q12_2 =
            ((link1_ * q1_1_sq + link2_ * C_max * q12_1_sq) / (link2_ * s_min)) * kRoundPad;
        const double q2_2 =
            ((d_xy_sq + link1_ * link2_ * C_max * q2_1_sq) / denom12_min) * kRoundPad;

        const double q1_12_prod = q1_1 * q1_2;
        const double q12_12_prod = q12_1 * q12_2;
        const double q2_12_prod = q2_1 * q2_2;
        const double q1_3 =
            (q1_1_cb +
             (3.0 * link1_ * C_max * q1_12_prod + 3.0 * link2_ * q12_12_prod) /
                 (link1_ * s_min)) * kRoundPad;
        const double q2_3 =
            (q2_1_cb + (3.0 * C_max / s_min) * q2_12_prod) * kRoundPad;

        if(!std::isfinite(q1_2) || !(q1_2 > 0.0) ||
           !std::isfinite(q12_2) || !(q12_2 > 0.0) ||
           !std::isfinite(q2_2) || !(q2_2 > 0.0) ||
           !std::isfinite(q1_12_prod) || !(q1_12_prod > 0.0) ||
           !std::isfinite(q12_12_prod) || !(q12_12_prod > 0.0) ||
           !std::isfinite(q1_3) || !(q1_3 > 0.0) ||
           !std::isfinite(q2_3) ||
           (q2_1 > 0.0 && (!std::isfinite(q2_12_prod) || !(q2_12_prod > 0.0) || !(q2_3 > 0.0)))) {
            return rt::ErrorCode::infeasible;
        }

        b.min_singularity_margin = s_min;
        b.qs_pos[0] = q1_1;
        b.qs_neg[0] = q1_1;
        b.qs_abs[0] = q1_1;
        b.qss_abs[0] = q1_2;
        b.qsss_abs[0] = q1_3;

        b.qs_pos[1] = q2_pos;
        b.qs_neg[1] = q2_neg;
        b.qs_abs[1] = q2_1;
        b.qss_abs[1] = q2_2;
        b.qsss_abs[1] = q2_3;

        // Exact unwrapped joint ranges over [0, path_length]:
        // t2 is monotone in r, anchored at t2_0's 2*pi branch offset.
        // atan2(sin, cos) keeps full 53-bit accuracy even as c -> +/-1.
        const double t2_abs_lo = std::atan2(sin_at_rmax, c_max);
        const double t2_abs_hi = std::atan2(sin_at_rmin, c_min);
        const double t2_principal_0 =
            sigma * std::atan2(std::fabs(s2_0), std::cos(t2_0));
        const double t2_wrap_offset = t2_0 - t2_principal_0;
        const double t2_a = t2_wrap_offset + sigma * t2_abs_lo;
        const double t2_b = t2_wrap_offset + sigma * t2_abs_hi;
        b.q_min[1] = (t2_a < t2_b ? t2_a : t2_b) - 1.0e-12;
        b.q_max[1] = (t2_a > t2_b ? t2_a : t2_b) + 1.0e-12;

        // t1(s) = phi(s) - psi(r(s)); polar angle phi(s) is strictly monotone with
        // |delta_phi| < pi (segment avoids origin since r_min > 1e-12), and psi(r)
        // has at most one interior stationary radius r* = sqrt(L1^2 - L2^2) (when L1 > L2).
        const double delta_phi = std::atan2(x0 * yL - y0 * xL, x0 * xL + y0 * yL);
        auto eval_psi = [&](double rad) -> double {
            const double c_val =
                (rad * rad - link1_ * link1_ - link2_ * link2_) / two_l1_l2;
            const double omc = ((r_outer - rad) * (r_outer + rad)) / two_l1_l2;
            const double opc = ((rad - r_inner) * (rad + r_inner)) / two_l1_l2;
            const double s_abs =
                (omc > 0.0 && opc > 0.0) ? std::sqrt(omc * opc) : 0.0;
            return sigma * std::atan2(link2_ * s_abs, link1_ + link2_ * c_val);
        };
        const double psi_0 = eval_psi(r0);
        double psi_lo = eval_psi(r_min);
        double psi_hi = eval_psi(r_max);
        if(psi_lo > psi_hi) {
            const double tmp = psi_lo;
            psi_lo = psi_hi;
            psi_hi = tmp;
        }
        if(link1_ > link2_) {
            const double r_star = std::sqrt(link1_ * link1_ - link2_ * link2_);
            if(r_star > r_min && r_star < r_max) {
                const double psi_star = eval_psi(r_star);
                if(psi_star < psi_lo) psi_lo = psi_star;
                if(psi_star > psi_hi) psi_hi = psi_star;
            }
        }
        const double dphi_lo = delta_phi < 0.0 ? delta_phi : 0.0;
        const double dphi_hi = delta_phi > 0.0 ? delta_phi : 0.0;
        b.q_min[0] = t1_0 + dphi_lo - (psi_hi - psi_0) - 1.0e-12;
        b.q_max[0] = t1_0 + dphi_hi - (psi_lo - psi_0) + 1.0e-12;

        if(with_z_) {
            const double z0 = start_joints[2];
            const double zL = z0 + unit_direction.z * path_length;
            if(!std::isfinite(zL)) {
                return rt::ErrorCode::infeasible;
            }
            b.qs_pos[2] = unit_direction.z > 0.0 ? unit_direction.z : 0.0;
            b.qs_neg[2] = unit_direction.z < 0.0 ? -unit_direction.z : 0.0;
            b.qs_abs[2] = std::fabs(unit_direction.z);
            b.qss_abs[2] = 0.0;
            b.qsss_abs[2] = 0.0;
            b.q_min[2] = z0 < zL ? z0 : zL;
            b.q_max[2] = z0 > zL ? z0 : zL;
        }

        bounds_out = b;
        return rt::ErrorCode::ok;
    }

    rt::ErrorCode forward_velocity(const double *joints,
                                   const double *joint_velocities,
                                   std::size_t joint_count,
                                   geom::Vec3 &linear_velocity_out) const override
    {
        const std::size_t expected = this->joint_count();
        if(!valid_ || joint_count != expected || joints == nullptr ||
           joint_velocities == nullptr) {
            return rt::ErrorCode::invalid_argument;
        }
        for(std::size_t i = 0; i < expected; ++i) {
            if(!std::isfinite(joints[i]) || !std::isfinite(joint_velocities[i])) {
                return rt::ErrorCode::invalid_argument;
            }
        }
        const double t1 = joints[0];
        const double t12 = t1 + joints[1];
        const double w1 = joint_velocities[0];
        const double w12 = w1 + joint_velocities[1];
        if(!std::isfinite(t12) || !std::isfinite(w12)) {
            return rt::ErrorCode::invalid_argument;
        }
        const double vx = -link1_ * std::sin(t1) * w1 - link2_ * std::sin(t12) * w12;
        const double vy =  link1_ * std::cos(t1) * w1 + link2_ * std::cos(t12) * w12;
        const double vz = with_z_ ? joint_velocities[2] : 0.0;
        if(!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(vz)) {
            return rt::ErrorCode::invalid_argument;
        }
        linear_velocity_out = {vx, vy, vz};
        return rt::ErrorCode::ok;
    }

private:
    double link1_ = 1.0;
    double link2_ = 1.0;
    bool with_z_ = false;
    bool valid_ = false;
};

} // namespace plcopen::core::kin
