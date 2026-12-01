#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>

#include "rt/error.h"
#include "rt/static_vector.h"

namespace plcopen::core::geom
{

struct Vec3
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

inline Vec3 operator+(Vec3 lhs, Vec3 rhs)
{
    return {lhs.x + rhs.x, lhs.y + rhs.y, lhs.z + rhs.z};
}

inline Vec3 operator-(Vec3 lhs, Vec3 rhs)
{
    return {lhs.x - rhs.x, lhs.y - rhs.y, lhs.z - rhs.z};
}

inline Vec3 operator*(Vec3 value, double scale)
{
    return {value.x * scale, value.y * scale, value.z * scale};
}

inline double dot(Vec3 lhs, Vec3 rhs)
{
    return lhs.x * rhs.x + lhs.y * rhs.y + lhs.z * rhs.z;
}

inline Vec3 cross(Vec3 lhs, Vec3 rhs)
{
    return {lhs.y * rhs.z - lhs.z * rhs.y,
            lhs.z * rhs.x - lhs.x * rhs.z,
            lhs.x * rhs.y - lhs.y * rhs.x};
}

inline double norm(Vec3 value)
{
    return std::sqrt(dot(value, value));
}

inline Vec3 normalize(Vec3 value)
{
    const double length = norm(value);
    if(length <= 0.0) {
        return {};
    }
    return value * (1.0 / length);
}

inline double clamp_arclength(double value, double length)
{
    if(value <= 0.0) {
        return 0.0;
    }
    if(value >= length) {
        return length;
    }
    return value;
}

struct LineSegment
{
    Vec3 start{};
    Vec3 finish{};
    double length = 0.0;
};

inline rt::Result<LineSegment> make_line(Vec3 start, Vec3 finish)
{
    const double length = norm(finish - start);
    if(!std::isfinite(length) || length <= 1e-12) {
        return rt::Result<LineSegment>::failure(rt::ErrorCode::invalid_argument);
    }
    return rt::Result<LineSegment>::success({start, finish, length});
}

inline Vec3 sample(LineSegment line, double arclength)
{
    const double ratio = clamp_arclength(arclength, line.length) / line.length;
    return line.start + (line.finish - line.start) * ratio;
}

inline Vec3 tangent(LineSegment line)
{
    return normalize(line.finish - line.start);
}

inline Vec3 path_derivative(LineSegment line)
{
    return (line.finish - line.start) * (1.0 / line.length);
}

inline Vec3 path_second_derivative(LineSegment)
{
    return {0.0, 0.0, 0.0};
}

inline Vec3 path_third_derivative(LineSegment)
{
    return {0.0, 0.0, 0.0};
}

struct ArcSegment
{
    Vec3 start{};
    Vec3 via{};
    Vec3 finish{};
    Vec3 center{};
    Vec3 u{1.0, 0.0, 0.0};
    Vec3 v{0.0, 1.0, 0.0};
    double radius = 0.0;
    double start_angle = 0.0;
    double sweep = 0.0;
    double length = 0.0;
    bool spatial = false;
    bool full_circle = false;
    bool local_basis = false;
};

struct CubicBezierSegment
{
    static constexpr std::size_t TableSize = 65;
    Vec3 p0{};
    Vec3 p1{};
    Vec3 p2{};
    Vec3 p3{};
    double length = 0.0;
    double cumulative[TableSize] = {};
};

struct QuadraticBlendSegment
{
    static constexpr std::size_t TableSize = 65;
    Vec3 start{};
    Vec3 control{};
    Vec3 finish{};
    double length = 0.0;
    double max_deviation = 0.0;
    double cumulative[TableSize] = {};
};

// A4 corner blend: symmetric quintic Bezier with collinear control triples
// (P0,P1,P2 on the incoming line, P3,P4,P5 on the outgoing line), which makes
// the curve C2 against straight lines: tangent along the lines and zero
// curvature at both junctions. Sampling runs through an embedded arc-length
// table so the spatial speed stays continuous across the junctions.
struct QuinticBlendSegment
{
    static constexpr std::size_t TableSize = 65;
    Vec3 p0{};
    Vec3 p1{};
    Vec3 p2{};
    Vec3 p3{};
    Vec3 p4{};
    Vec3 p5{};
    double length = 0.0;
    double max_deviation = 0.0;
    double max_curvature = 0.0;
    double cumulative[TableSize] = {};
};

inline double angle_of(Vec3 point, Vec3 center)
{
    return std::atan2(point.y - center.y, point.x - center.x);
}

inline double normalize_sweep(double sweep, double orientation)
{
    constexpr double Tau = 6.28318530717958647692;
    if(orientation >= 0.0) {
        while(sweep < 0.0) {
            sweep += Tau;
        }
    } else {
        while(sweep > 0.0) {
            sweep -= Tau;
        }
    }
    return sweep;
}

inline rt::Result<ArcSegment> make_arc(Vec3 start, Vec3 via, Vec3 finish)
{
    // Solve the circumcenter in centroid-relative coordinates: the |p|^2
    // terms then cancel on the triangle's own scale instead of against the
    // absolute origin, so the fit stays conditioned at machine offsets
    // (PCS translation, tool offsets). Mathematically identical to the
    // absolute-coordinate determinant form.
    const double gx = (start.x + via.x + finish.x) / 3.0;
    const double gy = (start.y + via.y + finish.y) / 3.0;
    const double ax = start.x - gx;
    const double ay = start.y - gy;
    const double bx = via.x - gx;
    const double by = via.y - gy;
    const double cx = finish.x - gx;
    const double cy = finish.y - gy;
    const double d = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by));

    if(!std::isfinite(d) || std::fabs(d) <= 1e-12) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }

    const double a2 = ax * ax + ay * ay;
    const double b2 = bx * bx + by * by;
    const double c2 = cx * cx + cy * cy;
    const Vec3 center{
        (a2 * (by - cy) + b2 * (cy - ay) + c2 * (ay - by)) / d + gx,
        (a2 * (cx - bx) + b2 * (ax - cx) + c2 * (bx - ax)) / d + gy,
        0.0,
    };
    const double radius = norm({start.x - center.x, start.y - center.y, 0.0});
    if(!std::isfinite(radius) || radius <= 1e-12) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }

    const double orientation =
        (via.x - start.x) * (finish.y - via.y) - (via.y - start.y) * (finish.x - via.x);
    const double start_angle = angle_of(start, center);
    const double raw_sweep = angle_of(finish, center) - start_angle;
    const double sweep = normalize_sweep(raw_sweep, orientation);
    if(std::fabs(sweep) <= 1e-12) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }

    ArcSegment arc{};
    arc.start = start;
    arc.via = via;
    arc.finish = finish;
    arc.center = center;
    arc.radius = radius;
    arc.start_angle = start_angle;
    arc.sweep = sweep;
    arc.length = std::fabs(sweep) * radius;
    return rt::Result<ArcSegment>::success(arc);
}

inline Vec3 sample(ArcSegment arc, double arclength)
{
    if(arc.local_basis) {
        if(arclength <= 0.0) {
            return arc.start;
        }
        if(arclength >= arc.length) {
            return arc.finish;
        }
        const double ratio = arclength / arc.length;
        const double phi = arc.sweep * ratio;
        const double s_half = std::sin(0.5 * phi);
        const Vec3 delta =
            (arc.u * (-2.0 * s_half * s_half) + arc.v * std::sin(phi)) * arc.radius;
        if(arc.spatial) {
            return arc.start + delta;
        }
        return {
            arc.start.x + delta.x,
            arc.start.y + delta.y,
            arc.start.z + (arc.finish.z - arc.start.z) * ratio,
        };
    }
    if(arc.spatial) {
        if(arclength <= 0.0) {
            return arc.start;
        }
        if(arclength >= arc.length) {
            return arc.finish;
        }
        const double ratio = arclength / arc.length;
        const double angle = arc.start_angle + arc.sweep * ratio;
        return arc.center + (arc.u * std::cos(angle) + arc.v * std::sin(angle)) * arc.radius;
    }
    if(arc.full_circle) {
        if(arclength <= 0.0) {
            return arc.start;
        }
        if(arclength >= arc.length) {
            return {arc.start.x, arc.start.y, arc.finish.z};
        }
    }
    const double ratio = clamp_arclength(arclength, arc.length) / arc.length;
    const double angle = arc.start_angle + arc.sweep * ratio;
    return {
        arc.center.x + std::cos(angle) * arc.radius,
        arc.center.y + std::sin(angle) * arc.radius,
        arc.start.z + (arc.finish.z - arc.start.z) * ratio,
    };
}

inline Vec3 tangent(ArcSegment arc, double arclength)
{
    const double ratio = clamp_arclength(arclength, arc.length) / arc.length;
    const double angle = arc.local_basis ? (arc.sweep * ratio)
                                         : (arc.start_angle + arc.sweep * ratio);
    const double direction = arc.sweep >= 0.0 ? 1.0 : -1.0;
    if(arc.spatial || arc.local_basis) {
        return (arc.u * (-std::sin(angle)) + arc.v * std::cos(angle)) * direction;
    }
    return {-std::sin(angle) * direction, std::cos(angle) * direction, 0.0};
}

inline Vec3 path_derivative(ArcSegment arc, double arclength)
{
    const double ratio = clamp_arclength(arclength, arc.length) / arc.length;
    const double angle = arc.local_basis ? (arc.sweep * ratio)
                                         : (arc.start_angle + arc.sweep * ratio);
    const double omega = arc.sweep / arc.length;
    if(arc.spatial) {
        return (arc.u * (-std::sin(angle)) + arc.v * std::cos(angle)) * (arc.radius * omega);
    }
    if(arc.local_basis) {
        const Vec3 d =
            (arc.u * (-std::sin(angle)) + arc.v * std::cos(angle)) * (arc.radius * omega);
        return {d.x, d.y, (arc.finish.z - arc.start.z) / arc.length};
    }
    return {-arc.radius * std::sin(angle) * omega,
            arc.radius * std::cos(angle) * omega,
            (arc.finish.z - arc.start.z) / arc.length};
}

inline Vec3 path_second_derivative(ArcSegment arc, double arclength)
{
    const double ratio = clamp_arclength(arclength, arc.length) / arc.length;
    const double angle = arc.local_basis ? (arc.sweep * ratio)
                                         : (arc.start_angle + arc.sweep * ratio);
    const double omega2 = (arc.sweep / arc.length) * (arc.sweep / arc.length);
    if(arc.spatial || arc.local_basis) {
        return (arc.u * (-std::cos(angle)) + arc.v * (-std::sin(angle))) * (arc.radius * omega2);
    }
    return {-arc.radius * std::cos(angle) * omega2,
            -arc.radius * std::sin(angle) * omega2,
            0.0};
}

inline Vec3 path_third_derivative(ArcSegment arc, double arclength)
{
    const double ratio = clamp_arclength(arclength, arc.length) / arc.length;
    const double angle = arc.local_basis ? (arc.sweep * ratio)
                                         : (arc.start_angle + arc.sweep * ratio);
    const double omega = arc.sweep / arc.length;
    const double omega3 = omega * omega * omega;
    if(arc.spatial || arc.local_basis) {
        return (arc.u * std::sin(angle) + arc.v * (-std::cos(angle))) * (arc.radius * omega3);
    }
    return {arc.radius * std::sin(angle) * omega3,
            -arc.radius * std::cos(angle) * omega3,
            0.0};
}

inline rt::Result<ArcSegment> make_arc_center_xy(Vec3 start,
                                                 Vec3 center,
                                                 Vec3 finish,
                                                 bool counter_clockwise)
{
    constexpr double Tau = 6.28318530717958647692;
    if(!std::isfinite(start.x) || !std::isfinite(start.y) || !std::isfinite(start.z) ||
       !std::isfinite(center.x) || !std::isfinite(center.y) || !std::isfinite(center.z) ||
       !std::isfinite(finish.x) || !std::isfinite(finish.y) || !std::isfinite(finish.z)) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }
    const double r0 = norm({start.x - center.x, start.y - center.y, 0.0});
    const double r1 = norm({finish.x - center.x, finish.y - center.y, 0.0});
    const double rtol = 1e-9 * r0;
    if(!std::isfinite(r0) || !std::isfinite(r1) || r0 <= 1e-12 ||
       std::fabs(r1 - r0) > rtol) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }
    const double start_angle = angle_of(start, center);
    const double chord_xy = norm({finish.x - start.x, finish.y - start.y, 0.0});
    const bool is_full = chord_xy <= 1e-12 * r0;
    double sweep = 0.0;
    if(is_full) {
        sweep = counter_clockwise ? Tau : -Tau;
    } else {
        double raw = angle_of(finish, center) - start_angle;
        if(counter_clockwise) {
            while(raw <= 0.0) {
                raw += Tau;
            }
            while(raw > Tau) {
                raw -= Tau;
            }
        } else {
            while(raw >= 0.0) {
                raw -= Tau;
            }
            while(raw < -Tau) {
                raw += Tau;
            }
        }
        sweep = raw;
    }
    const double length = std::fabs(sweep) * r0;
    if(!std::isfinite(sweep) || std::fabs(sweep) <= 1e-12 || !std::isfinite(length) ||
       length <= 0.0) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }
    ArcSegment arc{};
    arc.start = start;
    arc.via = center;
    arc.finish = is_full ? Vec3{start.x, start.y, finish.z} : finish;
    arc.center = {center.x, center.y, 0.0};
    arc.radius = r0;
    arc.start_angle = start_angle;
    arc.sweep = sweep;
    arc.length = length;
    arc.spatial = false;
    arc.full_circle = is_full;
    return rt::Result<ArcSegment>::success(arc);
}

inline rt::Result<ArcSegment> make_arc_radius_xy(Vec3 start,
                                                 Vec3 finish,
                                                 double signed_radius,
                                                 bool counter_clockwise)
{
    constexpr double Tau = 6.28318530717958647692;
    if(!std::isfinite(start.x) || !std::isfinite(start.y) || !std::isfinite(start.z) ||
       !std::isfinite(finish.x) || !std::isfinite(finish.y) || !std::isfinite(finish.z) ||
       !std::isfinite(signed_radius)) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }
    const double r = std::fabs(signed_radius);
    const double dx = finish.x - start.x;
    const double dy = finish.y - start.y;
    const double d = std::sqrt(dx * dx + dy * dy);
    if(r <= 1e-12 || !std::isfinite(d) || d <= 1e-12 || d > 2.0 * r * (1.0 + 1e-12)) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }
    const double half_d = 0.5 * d;
    const double eff_r = half_d > r ? half_d : r;
    double ratio = half_d / eff_r;
    if(ratio > 1.0) {
        ratio = 1.0;
    }
    const double cos_half_sq = 1.0 - ratio * ratio;
    const double cos_half = cos_half_sq > 0.0 ? std::sqrt(cos_half_sq) : 0.0;
    const double h = eff_r * cos_half;
    const double ex = dx / d;
    const double ey = dy / d;
    const double mx = -ey;
    const double my = ex;
    const double side =
        (counter_clockwise ? 1.0 : -1.0) * (signed_radius > 0.0 ? 1.0 : -1.0);
    const Vec3 center{
        0.5 * (start.x + finish.x) + side * h * mx,
        0.5 * (start.y + finish.y) + side * h * my,
        0.0,
    };
    const double minor_sweep = 2.0 * std::asin(ratio);
    const double mag_sweep = signed_radius > 0.0 ? minor_sweep : (Tau - minor_sweep);
    const double sweep = counter_clockwise ? mag_sweep : -mag_sweep;
    const double length = mag_sweep * eff_r;
    if(!std::isfinite(center.x) || !std::isfinite(center.y) ||
       !std::isfinite(sweep) || std::fabs(sweep) <= 0.0 ||
       !std::isfinite(length) || length <= 0.0) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }
    const double ux = -ratio * ex - side * cos_half * mx;
    const double uy = -ratio * ey - side * cos_half * my;
    ArcSegment arc{};
    arc.start = start;
    arc.via = center;
    arc.finish = finish;
    arc.center = center;
    arc.u = {ux, uy, 0.0};
    arc.v = {-uy, ux, 0.0};
    arc.radius = eff_r;
    arc.start_angle = 0.0;
    arc.sweep = sweep;
    arc.length = length;
    arc.spatial = false;
    arc.full_circle = false;
    arc.local_basis = true;
    return rt::Result<ArcSegment>::success(arc);
}

inline rt::Result<ArcSegment> make_spatial_arc_border(Vec3 start,
                                                      Vec3 via,
                                                      Vec3 finish,
                                                      Vec3 ref_normal,
                                                      bool counter_clockwise)
{
    constexpr double Tau = 6.28318530717958647692;
    if(!std::isfinite(start.x) || !std::isfinite(start.y) || !std::isfinite(start.z) ||
       !std::isfinite(via.x) || !std::isfinite(via.y) || !std::isfinite(via.z) ||
       !std::isfinite(finish.x) || !std::isfinite(finish.y) || !std::isfinite(finish.z) ||
       !std::isfinite(ref_normal.x) || !std::isfinite(ref_normal.y) ||
       !std::isfinite(ref_normal.z)) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }
    const double n_ref_len = norm(ref_normal);
    if(!std::isfinite(n_ref_len) || n_ref_len <= 1e-12) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }
    const Vec3 n_ref = ref_normal * (1.0 / n_ref_len);

    const Vec3 a = via - start;
    const Vec3 b = finish - start;
    const Vec3 c = finish - via;
    const double la = norm(a);
    const double lb = norm(b);
    const double lc = norm(c);
    if(!std::isfinite(la) || !std::isfinite(lb) || !std::isfinite(lc) ||
       la <= 1e-12 || lb <= 1e-12 || lc <= 1e-12) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }
    const Vec3 w = cross(a, b);
    const double nw = norm(w);
    if(!std::isfinite(nw) || nw <= 1e-12 * la * lb) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }
    const Vec3 n_tri = w * (1.0 / nw);
    const double align = dot(n_tri, n_ref);
    if(std::fabs(align) < 1e-6) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }
    const bool derived_ccw = align > 0.0;
    if(derived_ccw != counter_clockwise) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }

    // Centroid-shifted 2D projection inside the arc plane preserves KB-097
    // conditioning at large machine offsets (1e6).
    const Vec3 g{(start.x + via.x + finish.x) / 3.0,
                 (start.y + via.y + finish.y) / 3.0,
                 (start.z + via.z + finish.z) / 3.0};
    const Vec3 p0 = start - g;
    const Vec3 p1 = via - g;
    const Vec3 p2 = finish - g;
    const Vec3 e1 = normalize(p1 - p0);
    const Vec3 e2 = cross(n_tri, e1);
    const double ax = dot(p0, e1);
    const double ay = dot(p0, e2);
    const double bx = dot(p1, e1);
    const double by = dot(p1, e2);
    const double cx = dot(p2, e1);
    const double cy = dot(p2, e2);
    const double det = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by));
    if(!std::isfinite(det) || std::fabs(det) <= 1e-12 * la * lb) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }
    const double a2 = ax * ax + ay * ay;
    const double b2 = bx * bx + by * by;
    const double c2 = cx * cx + cy * cy;
    const double ox = (a2 * (by - cy) + b2 * (cy - ay) + c2 * (ay - by)) / det;
    const double oy = (a2 * (cx - bx) + b2 * (ax - cx) + c2 * (bx - ax)) / det;
    const Vec3 center = g + e1 * ox + e2 * oy;
    const double radius = norm(start - center);
    if(!std::isfinite(radius) || radius <= 1e-12 || radius > lb * 1e6) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }

    // Orient plane basis (u, v) so n_basis aligns with +n_ref: CCW has
    // sweep > 0 and CW has sweep < 0.
    const Vec3 n_basis = counter_clockwise ? n_tri : n_tri * (-1.0);
    const Vec3 u = normalize(start - center);
    const Vec3 v = cross(n_basis, u);
    const Vec3 rf = finish - center;
    double sweep = std::atan2(dot(rf, v), dot(rf, u));
    if(counter_clockwise) {
        while(sweep <= 0.0) {
            sweep += Tau;
        }
        while(sweep > Tau) {
            sweep -= Tau;
        }
    } else {
        while(sweep >= 0.0) {
            sweep -= Tau;
        }
        while(sweep < -Tau) {
            sweep += Tau;
        }
    }
    if(!std::isfinite(sweep) || std::fabs(sweep) <= 1e-12) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }

    ArcSegment arc{};
    arc.start = start;
    arc.via = via;
    arc.finish = finish;
    arc.center = center;
    arc.u = u;
    arc.v = v;
    arc.radius = radius;
    arc.start_angle = 0.0;
    arc.sweep = sweep;
    arc.length = std::fabs(sweep) * radius;
    arc.spatial = true;
    return rt::Result<ArcSegment>::success(arc);
}

inline rt::Result<ArcSegment> make_spatial_arc_center(Vec3 start,
                                                      Vec3 center,
                                                      Vec3 finish,
                                                      Vec3 plane_normal,
                                                      bool counter_clockwise)
{
    constexpr double Tau = 6.28318530717958647692;
    if(!std::isfinite(start.x) || !std::isfinite(start.y) || !std::isfinite(start.z) ||
       !std::isfinite(center.x) || !std::isfinite(center.y) || !std::isfinite(center.z) ||
       !std::isfinite(finish.x) || !std::isfinite(finish.y) || !std::isfinite(finish.z) ||
       !std::isfinite(plane_normal.x) || !std::isfinite(plane_normal.y) ||
       !std::isfinite(plane_normal.z)) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }
    const double n_len = norm(plane_normal);
    if(!std::isfinite(n_len) || n_len <= 1e-12) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }
    const Vec3 n = plane_normal * (1.0 / n_len);
    const Vec3 r0 = start - center;
    const Vec3 r1 = finish - center;
    const double rad0 = norm(r0);
    const double rad1 = norm(r1);
    const double rtol = 1e-9 * rad0;
    if(!std::isfinite(rad0) || !std::isfinite(rad1) || rad0 <= 1e-12 ||
       std::fabs(rad1 - rad0) > rtol || std::fabs(dot(r0, n)) > rtol ||
       std::fabs(dot(r1, n)) > rtol) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }

    const Vec3 r0_in_plane = r0 - n * dot(r0, n);
    const double r0_plane_len = norm(r0_in_plane);
    if(!std::isfinite(r0_plane_len) || r0_plane_len <= 1e-12 ||
       r0_plane_len < 0.5 * rad0) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }
    const Vec3 u = r0_in_plane * (1.0 / r0_plane_len);
    const Vec3 v = cross(n, u);
    if(!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z) ||
       norm(v) < 0.5) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }
    const double chord = norm(finish - start);
    const bool is_full = chord <= 1e-12 * rad0;
    double sweep = 0.0;
    if(is_full) {
        sweep = counter_clockwise ? Tau : -Tau;
    } else {
        double phi = std::atan2(dot(r1, v), dot(r1, u));
        if(counter_clockwise) {
            while(phi <= 0.0) {
                phi += Tau;
            }
            while(phi > Tau) {
                phi -= Tau;
            }
        } else {
            while(phi >= 0.0) {
                phi -= Tau;
            }
            while(phi < -Tau) {
                phi += Tau;
            }
        }
        sweep = phi;
    }
    const double length = std::fabs(sweep) * rad0;
    if(!std::isfinite(sweep) || std::fabs(sweep) <= 1e-12 || !std::isfinite(length) ||
       length <= 0.0) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }

    ArcSegment arc{};
    arc.start = start;
    arc.via = center;
    arc.finish = is_full ? start : finish;
    arc.center = center;
    arc.u = u;
    arc.v = v;
    arc.radius = rad0;
    arc.start_angle = 0.0;
    arc.sweep = sweep;
    arc.length = length;
    arc.spatial = true;
    arc.full_circle = is_full;
    return rt::Result<ArcSegment>::success(arc);
}

inline rt::Result<ArcSegment> make_spatial_arc_radius(Vec3 start,
                                                      Vec3 finish,
                                                      double signed_radius,
                                                      Vec3 plane_normal,
                                                      bool counter_clockwise)
{
    constexpr double Tau = 6.28318530717958647692;
    if(!std::isfinite(start.x) || !std::isfinite(start.y) || !std::isfinite(start.z) ||
       !std::isfinite(finish.x) || !std::isfinite(finish.y) || !std::isfinite(finish.z) ||
       !std::isfinite(signed_radius) || !std::isfinite(plane_normal.x) ||
       !std::isfinite(plane_normal.y) || !std::isfinite(plane_normal.z)) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }
    const double n_len = norm(plane_normal);
    const double r = std::fabs(signed_radius);
    const Vec3 d_vec = finish - start;
    const double d = norm(d_vec);
    if(!std::isfinite(n_len) || n_len <= 1e-12 || r <= 1e-12 ||
       !std::isfinite(d) || d <= 1e-12 || d > 2.0 * r * (1.0 + 1e-12)) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }
    const Vec3 n = plane_normal * (1.0 / n_len);
    const double plane_tol = 1e-9 * d;
    if(std::fabs(dot(d_vec, n)) > plane_tol) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }
    const Vec3 d_in_plane = d_vec - n * dot(d_vec, n);
    const double d_plane_len = norm(d_in_plane);
    if(!std::isfinite(d_plane_len) || d_plane_len <= 1e-12 || d_plane_len < 0.5 * d) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }
    const Vec3 e = d_in_plane * (1.0 / d_plane_len);
    const Vec3 m = cross(n, e);
    if(!std::isfinite(m.x) || !std::isfinite(m.y) || !std::isfinite(m.z) ||
       norm(m) < 0.5) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }
    const double half_d = 0.5 * d;
    const double eff_r = half_d > r ? half_d : r;
    double ratio = half_d / eff_r;
    if(ratio > 1.0) {
        ratio = 1.0;
    }
    const double cos_half_sq = 1.0 - ratio * ratio;
    const double cos_half = cos_half_sq > 0.0 ? std::sqrt(cos_half_sq) : 0.0;
    const double h = eff_r * cos_half;
    const double side =
        (counter_clockwise ? 1.0 : -1.0) * (signed_radius > 0.0 ? 1.0 : -1.0);
    const Vec3 center = (start + finish) * 0.5 + m * (side * h);
    const double minor_sweep = 2.0 * std::asin(ratio);
    const double mag_sweep = signed_radius > 0.0 ? minor_sweep : (Tau - minor_sweep);
    const double sweep = counter_clockwise ? mag_sweep : -mag_sweep;
    const double length = mag_sweep * eff_r;
    if(!std::isfinite(center.x) || !std::isfinite(center.y) || !std::isfinite(center.z) ||
       !std::isfinite(sweep) || std::fabs(sweep) <= 0.0 ||
       !std::isfinite(length) || length <= 0.0) {
        return rt::Result<ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    }
    const Vec3 u = e * (-ratio) + m * (-side * cos_half);
    const Vec3 v = cross(n, u);

    ArcSegment arc{};
    arc.start = start;
    arc.via = center;
    arc.finish = finish;
    arc.center = center;
    arc.u = u;
    arc.v = v;
    arc.radius = eff_r;
    arc.start_angle = 0.0;
    arc.sweep = sweep;
    arc.length = length;
    arc.spatial = true;
    arc.full_circle = false;
    arc.local_basis = true;
    return rt::Result<ArcSegment>::success(arc);
}

namespace detail
{

inline bool finite_vec3(Vec3 value)
{
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

// 5-point Gauss-Legendre quadrature of ||d1(u)|| on [u_a, u_b].
template <typename DerivFn>
inline double gauss_legendre_5_arclength(double u_a, double u_b, DerivFn deriv_fn)
{
    constexpr double Nodes[5] = {
        -0.90617984593866399280,
        -0.53846931010568309104,
        0.0,
        0.53846931010568309104,
        0.90617984593866399280,
    };
    constexpr double Weights[5] = {
        0.23692688505618908751,
        0.47862867049936646804,
        0.56888888888888888889,
        0.47862867049936646804,
        0.23692688505618908751,
    };
    const double half = 0.5 * (u_b - u_a);
    if(std::fabs(half) <= 1e-18) {
        return 0.0;
    }
    const double mid = 0.5 * (u_a + u_b);
    double sum = 0.0;
    for(int i = 0; i < 5; ++i) {
        sum += Weights[i] * norm(deriv_fn(mid + half * Nodes[i]));
    }
    return half * sum;
}

template <std::size_t TableSize, typename DerivFn>
inline double build_arclength_table(double (&cumulative)[TableSize], DerivFn deriv_fn)
{
    constexpr std::size_t Intervals = TableSize - 1;
    double accumulated = 0.0;
    cumulative[0] = 0.0;
    for(std::size_t i = 0; i < Intervals; ++i) {
        const double u_a = static_cast<double>(i) / static_cast<double>(Intervals);
        const double u_b = static_cast<double>(i + 1) / static_cast<double>(Intervals);
        accumulated += gauss_legendre_5_arclength(u_a, u_b, deriv_fn);
        cumulative[i + 1] = accumulated;
    }
    return accumulated;
}

template <std::size_t TableSize, typename DerivFn>
inline double invert_arclength_table(const double (&cumulative)[TableSize],
                                     double total_length,
                                     double arclength,
                                     DerivFn deriv_fn)
{
    if(total_length <= 0.0 || !std::isfinite(total_length)) {
        return 0.0;
    }
    const double target = clamp_arclength(arclength, total_length);
    if(target <= 0.0) {
        return 0.0;
    }
    if(target >= total_length) {
        return 1.0;
    }

    constexpr std::size_t Last = TableSize - 1;
    std::size_t lo = 0;
    std::size_t hi = Last - 1;
    while(lo < hi) {
        const std::size_t mid = lo + (hi - lo + 1) / 2;
        if(cumulative[mid] <= target) {
            lo = mid;
        } else {
            hi = mid - 1;
        }
    }

    const double u_a = static_cast<double>(lo) / static_cast<double>(Last);
    const double u_b = static_cast<double>(lo + 1) / static_cast<double>(Last);
    const double s_a = cumulative[lo];
    const double seg = cumulative[lo + 1] - s_a;
    double u = seg > 0.0 ? u_a + (u_b - u_a) * ((target - s_a) / seg) : u_a;

    const double tol = 1e-13 * (total_length > 1.0 ? total_length : 1.0);
    double b_lo = u_a;
    double b_hi = u_b;
    for(int step = 0; step < 4; ++step) {
        const double s_est = s_a + gauss_legendre_5_arclength(u_a, u, deriv_fn);
        if(!std::isfinite(s_est)) {
            u = 0.5 * (b_lo + b_hi);
            break;
        }
        const double err = s_est - target;
        if(std::fabs(err) <= tol) {
            break;
        }
        if(err < 0.0) {
            b_lo = u;
        } else {
            b_hi = u;
        }
        if(b_hi <= b_lo) {
            u = b_lo;
            break;
        }
        const double speed = norm(deriv_fn(u));
        if(!std::isfinite(speed) || speed <= 1e-15) {
            u = 0.5 * (b_lo + b_hi);
            continue;
        }
        double next_u = u - err / speed;
        if(!std::isfinite(next_u) || next_u <= b_lo || next_u >= b_hi) {
            next_u = 0.5 * (b_lo + b_hi);
        }
        u = next_u;
    }
    return u;
}

inline double quadratic_min_speed(Vec3 start, Vec3 control, Vec3 finish)
{
    const Vec3 a = (control - start) * 2.0;
    const Vec3 b = (finish - control * 2.0 + start) * 2.0;
    double min_speed = std::min(norm(a), norm(a + b));
    const double b2 = dot(b, b);
    if(b2 > 1e-30) {
        double u_star = -dot(a, b) / b2;
        if(u_star > 0.0 && u_star < 1.0) {
            min_speed = std::min(min_speed, norm(a + b * u_star));
        }
    }
    return min_speed;
}

inline void sample_quadratic_roots_speed(double a,
                                         double b,
                                         double c,
                                         Vec3 c0,
                                         Vec3 c1,
                                         Vec3 c2,
                                         double &min_speed)
{
    auto eval_speed = [&](double u) {
        if(u > 0.0 && u < 1.0) {
            const Vec3 d = c0 + c1 * u + c2 * (u * u);
            min_speed = std::min(min_speed, norm(d));
        }
    };
    if(std::fabs(a) <= 1e-18) {
        if(std::fabs(b) > 1e-18) {
            eval_speed(-c / b);
        }
        return;
    }
    const double disc = b * b - 4.0 * a * c;
    if(disc < 0.0 || !std::isfinite(disc)) {
        return;
    }
    const double root_disc = std::sqrt(disc);
    eval_speed((-b - root_disc) / (2.0 * a));
    eval_speed((-b + root_disc) / (2.0 * a));
}

inline double cubic_min_speed(Vec3 p0, Vec3 p1, Vec3 p2, Vec3 p3)
{
    const Vec3 c0 = (p1 - p0) * 3.0;
    const Vec3 c1 = (p2 - p1 * 2.0 + p0) * 6.0;
    const Vec3 c2 = (p3 - p2 * 3.0 + p1 * 3.0 - p0) * 3.0;
    double min_speed = std::min(norm(c0), norm(c0 + c1 + c2));
    for(int k = 1; k < 64; ++k) {
        const double u = static_cast<double>(k) / 64.0;
        min_speed = std::min(min_speed, norm(c0 + c1 * u + c2 * (u * u)));
    }
    sample_quadratic_roots_speed(c2.x, c1.x, c0.x, c0, c1, c2, min_speed);
    sample_quadratic_roots_speed(c2.y, c1.y, c0.y, c0, c1, c2, min_speed);
    sample_quadratic_roots_speed(c2.z, c1.z, c0.z, c0, c1, c2, min_speed);
    return min_speed;
}

inline Vec3 arc_length_first_derivative(Vec3 d1)
{
    const double sigma = norm(d1);
    if(sigma <= 1e-15) {
        return {0.0, 0.0, 0.0};
    }
    return d1 * (1.0 / sigma);
}

inline Vec3 arc_length_second_derivative(Vec3 d1, Vec3 d2)
{
    const double sigma2 = dot(d1, d1);
    if(sigma2 <= 1e-30) {
        return {0.0, 0.0, 0.0};
    }
    return (d2 - d1 * (dot(d2, d1) / sigma2)) * (1.0 / sigma2);
}

inline Vec3 arc_length_third_derivative(Vec3 d1, Vec3 d2, Vec3 d3)
{
    const double sigma2 = dot(d1, d1);
    if(sigma2 <= 1e-30) {
        return {0.0, 0.0, 0.0};
    }
    const double alpha = dot(d1, d2);
    const double beta = dot(d2, d2) + dot(d1, d3);
    const double sigma5 = sigma2 * sigma2 * std::sqrt(sigma2);
    return (d3 * sigma2 - d2 * (3.0 * alpha) + d1 * (4.0 * alpha * alpha / sigma2 - beta)) *
           (1.0 / sigma5);
}

} // namespace detail

inline Vec3 bezier_point(Vec3 p0, Vec3 p1, Vec3 p2, Vec3 p3, double u)
{
    const double one_minus = 1.0 - u;
    return p0 * (one_minus * one_minus * one_minus) +
           p1 * (3.0 * one_minus * one_minus * u) +
           p2 * (3.0 * one_minus * u * u) +
           p3 * (u * u * u);
}

inline Vec3 bezier_derivative(Vec3 p0, Vec3 p1, Vec3 p2, Vec3 p3, double u)
{
    const double one_minus = 1.0 - u;
    return (p1 - p0) * (3.0 * one_minus * one_minus) +
           (p2 - p1) * (6.0 * one_minus * u) +
           (p3 - p2) * (3.0 * u * u);
}

inline Vec3 bezier_second_derivative(Vec3 p0, Vec3 p1, Vec3 p2, Vec3 p3, double u)
{
    return (p2 - p1 * 2.0 + p0) * (6.0 * (1.0 - u)) +
           (p3 - p2 * 2.0 + p1) * (6.0 * u);
}

inline Vec3 bezier_third_derivative(Vec3 p0, Vec3 p1, Vec3 p2, Vec3 p3)
{
    return (p3 - p2 * 3.0 + p1 * 3.0 - p0) * 6.0;
}

inline Vec3 quadratic_point(Vec3 p0, Vec3 p1, Vec3 p2, double u)
{
    const double one_minus = 1.0 - u;
    return p0 * (one_minus * one_minus) + p1 * (2.0 * one_minus * u) + p2 * (u * u);
}

inline Vec3 quadratic_derivative(Vec3 p0, Vec3 p1, Vec3 p2, double u)
{
    return (p1 - p0) * (2.0 * (1.0 - u)) + (p2 - p1) * (2.0 * u);
}

inline Vec3 quadratic_second_derivative(Vec3 p0, Vec3 p1, Vec3 p2)
{
    return (p2 - p1 * 2.0 + p0) * 2.0;
}

inline rt::Result<CubicBezierSegment> make_cubic_bezier(Vec3 p0, Vec3 p1, Vec3 p2, Vec3 p3)
{
    if(!detail::finite_vec3(p0) || !detail::finite_vec3(p1) || !detail::finite_vec3(p2) ||
       !detail::finite_vec3(p3)) {
        return rt::Result<CubicBezierSegment>::failure(rt::ErrorCode::invalid_argument);
    }
    CubicBezierSegment curve{};
    curve.p0 = p0;
    curve.p1 = p1;
    curve.p2 = p2;
    curve.p3 = p3;
    curve.length = detail::build_arclength_table(
        curve.cumulative, [&](double u) { return bezier_derivative(p0, p1, p2, p3, u); });
    if(!std::isfinite(curve.length) || curve.length <= 1e-12) {
        return rt::Result<CubicBezierSegment>::failure(rt::ErrorCode::invalid_argument);
    }
    const double min_speed = detail::cubic_min_speed(p0, p1, p2, p3);
    if(!std::isfinite(min_speed) || min_speed <= 1e-9 * curve.length) {
        return rt::Result<CubicBezierSegment>::failure(rt::ErrorCode::invalid_argument);
    }
    return rt::Result<CubicBezierSegment>::success(curve);
}

inline double cubic_parameter_at_length(const CubicBezierSegment &curve, double arclength)
{
    return detail::invert_arclength_table(curve.cumulative, curve.length, arclength, [&](double u) {
        return bezier_derivative(curve.p0, curve.p1, curve.p2, curve.p3, u);
    });
}

inline Vec3 sample(const CubicBezierSegment &curve, double arclength)
{
    const double u = cubic_parameter_at_length(curve, arclength);
    return bezier_point(curve.p0, curve.p1, curve.p2, curve.p3, u);
}

inline Vec3 tangent(const CubicBezierSegment &curve, double arclength)
{
    const double u = cubic_parameter_at_length(curve, arclength);
    return normalize(bezier_derivative(curve.p0, curve.p1, curve.p2, curve.p3, u));
}

inline Vec3 path_derivative(const CubicBezierSegment &curve, double arclength)
{
    const double u = cubic_parameter_at_length(curve, arclength);
    return detail::arc_length_first_derivative(
        bezier_derivative(curve.p0, curve.p1, curve.p2, curve.p3, u));
}

inline Vec3 path_second_derivative(const CubicBezierSegment &curve, double arclength)
{
    const double u = cubic_parameter_at_length(curve, arclength);
    return detail::arc_length_second_derivative(
        bezier_derivative(curve.p0, curve.p1, curve.p2, curve.p3, u),
        bezier_second_derivative(curve.p0, curve.p1, curve.p2, curve.p3, u));
}

inline Vec3 path_third_derivative(const CubicBezierSegment &curve, double arclength)
{
    const double u = cubic_parameter_at_length(curve, arclength);
    return detail::arc_length_third_derivative(
        bezier_derivative(curve.p0, curve.p1, curve.p2, curve.p3, u),
        bezier_second_derivative(curve.p0, curve.p1, curve.p2, curve.p3, u),
        bezier_third_derivative(curve.p0, curve.p1, curve.p2, curve.p3));
}

inline rt::Result<QuadraticBlendSegment> make_quadratic_blend(Vec3 start,
                                                              Vec3 control,
                                                              Vec3 finish,
                                                              double tolerance)
{
    if(tolerance <= 0.0 || !std::isfinite(tolerance) || !detail::finite_vec3(start) ||
       !detail::finite_vec3(control) || !detail::finite_vec3(finish)) {
        return rt::Result<QuadraticBlendSegment>::failure(rt::ErrorCode::invalid_argument);
    }

    const Vec3 chord = finish - start;
    const double chord_length = norm(chord);
    if(chord_length <= 1e-12) {
        return rt::Result<QuadraticBlendSegment>::failure(rt::ErrorCode::invalid_argument);
    }

    QuadraticBlendSegment blend{};
    blend.start = start;
    blend.control = control;
    blend.finish = finish;
    blend.length = detail::build_arclength_table(blend.cumulative, [&](double u) {
        return quadratic_derivative(start, control, finish, u);
    });
    if(!std::isfinite(blend.length) || blend.length <= 1e-12) {
        return rt::Result<QuadraticBlendSegment>::failure(rt::ErrorCode::invalid_argument);
    }
    const double min_speed = detail::quadratic_min_speed(start, control, finish);
    if(!std::isfinite(min_speed) || min_speed <= 1e-9 * blend.length) {
        return rt::Result<QuadraticBlendSegment>::failure(rt::ErrorCode::invalid_argument);
    }

    const double deviation =
        norm(control - (start + chord * (dot(control - start, chord) / dot(chord, chord)))) * 0.5;
    if(deviation > tolerance + 1e-12) {
        return rt::Result<QuadraticBlendSegment>::failure(rt::ErrorCode::out_of_range);
    }
    blend.max_deviation = deviation;

    return rt::Result<QuadraticBlendSegment>::success(blend);
}

inline double quadratic_parameter_at_length(const QuadraticBlendSegment &blend, double arclength)
{
    return detail::invert_arclength_table(blend.cumulative, blend.length, arclength, [&](double u) {
        return quadratic_derivative(blend.start, blend.control, blend.finish, u);
    });
}

inline Vec3 sample(const QuadraticBlendSegment &blend, double arclength)
{
    const double u = quadratic_parameter_at_length(blend, arclength);
    return quadratic_point(blend.start, blend.control, blend.finish, u);
}

inline Vec3 tangent(const QuadraticBlendSegment &blend, double arclength)
{
    const double u = quadratic_parameter_at_length(blend, arclength);
    return normalize(quadratic_derivative(blend.start, blend.control, blend.finish, u));
}

inline Vec3 path_derivative(const QuadraticBlendSegment &blend, double arclength)
{
    const double u = quadratic_parameter_at_length(blend, arclength);
    return detail::arc_length_first_derivative(
        quadratic_derivative(blend.start, blend.control, blend.finish, u));
}

inline Vec3 path_second_derivative(const QuadraticBlendSegment &blend, double arclength)
{
    const double u = quadratic_parameter_at_length(blend, arclength);
    return detail::arc_length_second_derivative(
        quadratic_derivative(blend.start, blend.control, blend.finish, u),
        quadratic_second_derivative(blend.start, blend.control, blend.finish));
}

inline Vec3 path_third_derivative(const QuadraticBlendSegment &blend, double arclength)
{
    const double u = quadratic_parameter_at_length(blend, arclength);
    return detail::arc_length_third_derivative(
        quadratic_derivative(blend.start, blend.control, blend.finish, u),
        quadratic_second_derivative(blend.start, blend.control, blend.finish),
        {0.0, 0.0, 0.0});
}

inline Vec3 quintic_point(const QuinticBlendSegment &blend, double u)
{
    const double v = 1.0 - u;
    const double v2 = v * v;
    const double u2 = u * u;
    return blend.p0 * (v2 * v2 * v) + blend.p1 * (5.0 * v2 * v2 * u) +
           blend.p2 * (10.0 * v2 * v * u2) + blend.p3 * (10.0 * v2 * u2 * u) +
           blend.p4 * (5.0 * v * u2 * u2) + blend.p5 * (u2 * u2 * u);
}

inline Vec3 quintic_derivative(const QuinticBlendSegment &blend, double u)
{
    const double v = 1.0 - u;
    const double v2 = v * v;
    const double u2 = u * u;
    return (blend.p1 - blend.p0) * (5.0 * v2 * v2) +
           (blend.p2 - blend.p1) * (20.0 * v2 * v * u) +
           (blend.p3 - blend.p2) * (30.0 * v2 * u2) +
           (blend.p4 - blend.p3) * (20.0 * v * u2 * u) +
           (blend.p5 - blend.p4) * (5.0 * u2 * u2);
}

inline Vec3 quintic_second_derivative(const QuinticBlendSegment &blend, double u)
{
    const double v = 1.0 - u;
    const Vec3 d0 = blend.p2 - blend.p1 * 2.0 + blend.p0;
    const Vec3 d1 = blend.p3 - blend.p2 * 2.0 + blend.p1;
    const Vec3 d2 = blend.p4 - blend.p3 * 2.0 + blend.p2;
    const Vec3 d3 = blend.p5 - blend.p4 * 2.0 + blend.p3;
    return d0 * (20.0 * v * v * v) + d1 * (60.0 * v * v * u) + d2 * (60.0 * v * u * u) +
           d3 * (20.0 * u * u * u);
}

inline Vec3 quintic_third_derivative(const QuinticBlendSegment &blend, double u)
{
    const double v = 1.0 - u;
    const Vec3 e0 = blend.p3 - blend.p2 * 3.0 + blend.p1 * 3.0 - blend.p0;
    const Vec3 e1 = blend.p4 - blend.p3 * 3.0 + blend.p2 * 3.0 - blend.p1;
    const Vec3 e2 = blend.p5 - blend.p4 * 3.0 + blend.p3 * 3.0 - blend.p2;
    return e0 * (60.0 * v * v) + e1 * (120.0 * v * u) + e2 * (60.0 * u * u);
}

// start/finish are the truncated junction points on the adjacent segments;
// corner is the original path corner. The maximum deviation of the symmetric
// uniform-thirds construction is closed-form: |B(1/2) - corner| =
// (23/96)|(finish-corner) - (corner-start)|.
inline rt::Result<QuinticBlendSegment> make_quintic_blend(Vec3 start,
                                                          Vec3 corner,
                                                          Vec3 finish,
                                                          double tolerance)
{
    if(tolerance <= 0.0 || !std::isfinite(tolerance)) {
        return rt::Result<QuinticBlendSegment>::failure(rt::ErrorCode::invalid_argument);
    }
    const Vec3 in = corner - start;
    const Vec3 out = finish - corner;
    if(norm(in) <= 1e-12 || norm(out) <= 1e-12) {
        return rt::Result<QuinticBlendSegment>::failure(rt::ErrorCode::invalid_argument);
    }

    QuinticBlendSegment blend{};
    blend.p0 = start;
    blend.p1 = corner - in * (2.0 / 3.0);
    blend.p2 = corner - in * (1.0 / 3.0);
    blend.p3 = corner + out * (1.0 / 3.0);
    blend.p4 = corner + out * (2.0 / 3.0);
    blend.p5 = finish;

    blend.max_deviation = norm(quintic_point(blend, 0.5) - corner);
    if(blend.max_deviation > tolerance + 1e-12) {
        return rt::Result<QuinticBlendSegment>::failure(rt::ErrorCode::out_of_range);
    }

    // Arc-length table (planning-phase work) for junction-continuous sampling.
    double accumulated = 0.0;
    Vec3 previous = quintic_point(blend, 0.0);
    blend.cumulative[0] = 0.0;
    for(std::size_t i = 1; i < QuinticBlendSegment::TableSize; ++i) {
        const double u =
            static_cast<double>(i) / static_cast<double>(QuinticBlendSegment::TableSize - 1);
        const Vec3 current = quintic_point(blend, u);
        accumulated += norm(current - previous);
        blend.cumulative[i] = accumulated;
        previous = current;
    }
    blend.length = accumulated;
    if(!std::isfinite(blend.length) || blend.length <= 1e-12) {
        return rt::Result<QuinticBlendSegment>::failure(rt::ErrorCode::invalid_argument);
    }

    double max_curvature = 0.0;
    for(std::size_t i = 0; i <= 64; ++i) {
        const double u = static_cast<double>(i) / 64.0;
        const Vec3 d1 = quintic_derivative(blend, u);
        const Vec3 d2 = quintic_second_derivative(blend, u);
        const double speed = norm(d1);
        if(speed <= 1e-12) {
            continue;
        }
        const double curvature = norm(cross(d1, d2)) / (speed * speed * speed);
        if(curvature > max_curvature) {
            max_curvature = curvature;
        }
    }
    blend.max_curvature = max_curvature;
    return rt::Result<QuinticBlendSegment>::success(blend);
}

inline double quintic_parameter_at_length(const QuinticBlendSegment &blend, double arclength)
{
    const double target = clamp_arclength(arclength, blend.length);
    constexpr std::size_t Last = QuinticBlendSegment::TableSize - 1;
    std::size_t low = 0;
    for(std::size_t i = 1; i <= Last; ++i) {
        if(blend.cumulative[i] >= target) {
            low = i - 1;
            break;
        }
        low = i - 1;
    }
    const double segment = blend.cumulative[low + 1] - blend.cumulative[low];
    const double fraction = segment > 0.0 ? (target - blend.cumulative[low]) / segment : 0.0;
    return (static_cast<double>(low) + fraction) / static_cast<double>(Last);
}

inline Vec3 sample(const QuinticBlendSegment &blend, double arclength)
{
    return quintic_point(blend, quintic_parameter_at_length(blend, arclength));
}

inline Vec3 tangent(const QuinticBlendSegment &blend, double arclength)
{
    return normalize(quintic_derivative(blend, quintic_parameter_at_length(blend, arclength)));
}

inline Vec3 path_derivative(const QuinticBlendSegment &blend, double arclength)
{
    const double u = quintic_parameter_at_length(blend, arclength);
    const Vec3 d1 = quintic_derivative(blend, u);
    const double sigma = norm(d1);
    if(sigma <= 1e-15) {
        return {0.0, 0.0, 0.0};
    }
    return d1 * (1.0 / sigma);
}

inline Vec3 path_second_derivative(const QuinticBlendSegment &blend, double arclength)
{
    const double u = quintic_parameter_at_length(blend, arclength);
    const Vec3 d1 = quintic_derivative(blend, u);
    const Vec3 d2 = quintic_second_derivative(blend, u);
    const double sigma2 = dot(d1, d1);
    if(sigma2 <= 1e-30) {
        return {0.0, 0.0, 0.0};
    }
    return (d2 - d1 * (dot(d2, d1) / sigma2)) * (1.0 / sigma2);
}

inline Vec3 path_third_derivative(const QuinticBlendSegment &blend, double arclength)
{
    const double u = quintic_parameter_at_length(blend, arclength);
    const Vec3 d1 = quintic_derivative(blend, u);
    const Vec3 d2 = quintic_second_derivative(blend, u);
    const Vec3 d3 = quintic_third_derivative(blend, u);
    const double sigma2 = dot(d1, d1);
    if(sigma2 <= 1e-30) {
        return {0.0, 0.0, 0.0};
    }
    const double alpha = dot(d1, d2);
    const double beta = dot(d2, d2) + dot(d1, d3);
    const double sigma5 = sigma2 * sigma2 * std::sqrt(sigma2);
    return (d3 * sigma2 - d2 * (3.0 * alpha) + d1 * (4.0 * alpha * alpha / sigma2 - beta)) *
           (1.0 / sigma5);
}

enum class SegmentKind
{
    line,
    arc,
    cubic_bezier,
    quadratic_blend,
    quintic_blend,
};

struct PathSegment
{
    SegmentKind kind = SegmentKind::line;
    LineSegment line{};
    ArcSegment arc{};
    CubicBezierSegment cubic{};
    QuadraticBlendSegment blend{};
    QuinticBlendSegment quintic{};

    double length() const
    {
        if(kind == SegmentKind::line) {
            return line.length;
        }
        if(kind == SegmentKind::arc) {
            return arc.length;
        }
        if(kind == SegmentKind::quintic_blend) {
            return quintic.length;
        }
        return kind == SegmentKind::cubic_bezier ? cubic.length : blend.length;
    }

    Vec3 sample(double arclength) const
    {
        if(kind == SegmentKind::line) {
            return geom::sample(line, arclength);
        }
        if(kind == SegmentKind::arc) {
            return geom::sample(arc, arclength);
        }
        if(kind == SegmentKind::quintic_blend) {
            return geom::sample(quintic, arclength);
        }
        return kind == SegmentKind::cubic_bezier ? geom::sample(cubic, arclength)
                                                 : geom::sample(blend, arclength);
    }

    Vec3 tangent(double arclength) const
    {
        if(kind == SegmentKind::line) {
            return geom::tangent(line);
        }
        if(kind == SegmentKind::arc) {
            return geom::tangent(arc, arclength);
        }
        if(kind == SegmentKind::quintic_blend) {
            return geom::tangent(quintic, arclength);
        }
        return kind == SegmentKind::cubic_bezier ? geom::tangent(cubic, arclength)
                                                 : geom::tangent(blend, arclength);
    }

    Vec3 path_derivative(double arclength) const
    {
        if(kind == SegmentKind::line) {
            return geom::path_derivative(line);
        }
        if(kind == SegmentKind::arc) {
            return geom::path_derivative(arc, arclength);
        }
        if(kind == SegmentKind::quintic_blend) {
            return geom::path_derivative(quintic, arclength);
        }
        return kind == SegmentKind::cubic_bezier ? geom::path_derivative(cubic, arclength)
                                                  : geom::path_derivative(blend, arclength);
    }

    Vec3 path_second_derivative(double arclength) const
    {
        if(kind == SegmentKind::line) {
            return geom::path_second_derivative(line);
        }
        if(kind == SegmentKind::arc) {
            return geom::path_second_derivative(arc, arclength);
        }
        if(kind == SegmentKind::quintic_blend) {
            return geom::path_second_derivative(quintic, arclength);
        }
        return kind == SegmentKind::cubic_bezier
                   ? geom::path_second_derivative(cubic, arclength)
                   : geom::path_second_derivative(blend, arclength);
    }

    Vec3 path_third_derivative(double arclength) const
    {
        if(kind == SegmentKind::line) {
            return geom::path_third_derivative(line);
        }
        if(kind == SegmentKind::arc) {
            return geom::path_third_derivative(arc, arclength);
        }
        if(kind == SegmentKind::quintic_blend) {
            return geom::path_third_derivative(quintic, arclength);
        }
        return kind == SegmentKind::cubic_bezier
                   ? geom::path_third_derivative(cubic, arclength)
                   : geom::path_third_derivative(blend, arclength);
    }

    Vec3 start() const
    {
        return sample(0.0);
    }

    Vec3 finish() const
    {
        return sample(length());
    }
};

inline PathSegment as_path_segment(LineSegment line)
{
    PathSegment segment{};
    segment.kind = SegmentKind::line;
    segment.line = line;
    return segment;
}

inline PathSegment as_path_segment(ArcSegment arc)
{
    PathSegment segment{};
    segment.kind = SegmentKind::arc;
    segment.arc = arc;
    return segment;
}

inline PathSegment as_path_segment(const CubicBezierSegment &cubic)
{
    PathSegment segment{};
    segment.kind = SegmentKind::cubic_bezier;
    segment.cubic = cubic;
    return segment;
}

inline PathSegment as_path_segment(const QuadraticBlendSegment &blend)
{
    PathSegment segment{};
    segment.kind = SegmentKind::quadratic_blend;
    segment.blend = blend;
    return segment;
}

inline PathSegment as_path_segment(const QuinticBlendSegment &blend)
{
    PathSegment segment{};
    segment.kind = SegmentKind::quintic_blend;
    segment.quintic = blend;
    return segment;
}

template <std::size_t Capacity> class ArcLengthTable
{
public:
    rt::ErrorCode build(const PathSegment &segment)
    {
        lengths_.clear();
        for(std::size_t i = 0; i < Capacity; ++i) {
            const double ratio = static_cast<double>(i) / static_cast<double>(Capacity - 1);
            const rt::ErrorCode pushed = lengths_.push_back(segment.length() * ratio);
            if(pushed != rt::ErrorCode::ok) {
                return pushed;
            }
        }
        return rt::ErrorCode::ok;
    }

    std::size_t size() const
    {
        return lengths_.size();
    }

    double total_length() const
    {
        return lengths_.empty() ? 0.0 : lengths_[lengths_.size() - 1];
    }

    double parameter_at_length(double arclength) const
    {
        if(lengths_.empty() || total_length() <= 0.0) {
            return 0.0;
        }
        return clamp_arclength(arclength, total_length()) / total_length();
    }

private:
    static_assert(Capacity >= 2, "ArcLengthTable capacity must be at least two");
    rt::StaticVector<double, Capacity> lengths_{};
};

} // namespace plcopen::core::geom
