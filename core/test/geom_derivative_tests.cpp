// Path derivative contract tests (Y3 prerequisite: geom q_s/q_ss).
//
// Oracle: central finite differences of sample() verify analytical
// path_derivative() and path_second_derivative() for all segment types.

#include <cmath>
#include <cstdio>
#include <limits>

#include "geom/geometry.h"

namespace
{

using namespace plcopen::core;

bool near(double lhs, double rhs, double tolerance)
{
    return std::fabs(lhs - rhs) <= tolerance;
}

bool vec_near(geom::Vec3 a, geom::Vec3 b, double tolerance)
{
    return near(a.x, b.x, tolerance) && near(a.y, b.y, tolerance) &&
           near(a.z, b.z, tolerance);
}

int fail(const char *name)
{
    std::printf("FAIL %s\n", name);
    return 1;
}

template <typename F>
geom::Vec3 numerical_first_derivative(F sample_fn, double s, double h)
{
    const geom::Vec3 forward = sample_fn(s + h);
    const geom::Vec3 backward = sample_fn(s - h);
    return (forward - backward) * (0.5 / h);
}

template <typename F>
geom::Vec3 numerical_second_derivative(F sample_fn, double s, double h)
{
    const geom::Vec3 forward = sample_fn(s + h);
    const geom::Vec3 center = sample_fn(s);
    const geom::Vec3 backward = sample_fn(s - h);
    return (forward - center * 2.0 + backward) * (1.0 / (h * h));
}

int check_line_derivatives()
{
    const auto result = geom::make_line({1.0, 2.0, 3.0}, {4.0, 6.0, 3.0});
    if(!result) { return fail("line construction"); }
    const geom::LineSegment line = result.value();

    const geom::Vec3 q_s = geom::path_derivative(line);
    const double expected_length = 5.0;
    if(!near(line.length, expected_length, 1e-12)) {
        return fail("line length");
    }
    if(!vec_near(q_s, {3.0 / 5.0, 4.0 / 5.0, 0.0}, 1e-12)) {
        return fail("line q_s value");
    }
    if(!near(geom::norm(q_s), 1.0, 1e-12)) {
        return fail("line q_s unit magnitude");
    }
    const geom::Vec3 q_ss = geom::path_second_derivative(line);
    if(!vec_near(q_ss, {0.0, 0.0, 0.0}, 1e-15)) {
        return fail("line q_ss zero");
    }

    const double h = 1e-6;
    auto sample_fn = [&](double s) { return geom::sample(line, s); };
    const geom::Vec3 num_d1 = numerical_first_derivative(sample_fn, line.length * 0.4, h);
    if(!vec_near(q_s, num_d1, 1e-6)) {
        return fail("line q_s vs numerical");
    }

    std::printf("  PASS line_derivatives\n");
    return 0;
}

int check_arc_derivatives()
{
    const auto result = geom::make_arc({1.0, 0.0, 0.0}, {0.0, 1.0, 1.0}, {-1.0, 0.0, 2.0});
    if(!result) { return fail("arc construction"); }
    const geom::ArcSegment arc = result.value();

    const double h1 = 1e-7;
    const double h2 = 1e-4;
    auto sample_fn = [&](double s) { return geom::sample(arc, s); };

    for(int k = 1; k <= 4; ++k) {
        const double s = arc.length * k / 5.0;
        const geom::Vec3 q_s = geom::path_derivative(arc, s);
        const geom::Vec3 q_ss = geom::path_second_derivative(arc, s);

        const geom::Vec3 num_d1 = numerical_first_derivative(sample_fn, s, h1);
        const geom::Vec3 num_d2 = numerical_second_derivative(sample_fn, s, h2);

        if(!vec_near(q_s, num_d1, 1e-5)) {
            return fail("arc q_s vs numerical");
        }
        if(!vec_near(q_ss, num_d2, 1e-4)) {
            return fail("arc q_ss vs numerical");
        }
    }

    const geom::Vec3 q_s_start = geom::path_derivative(arc, 0.0);
    const geom::Vec3 tangent_start = geom::tangent(arc, 0.0);
    const geom::Vec3 q_s_xy = {q_s_start.x, q_s_start.y, 0.0};
    const double alignment = geom::dot(geom::normalize(q_s_xy), tangent_start);
    if(!near(std::fabs(alignment), 1.0, 1e-10)) {
        return fail("arc q_s XY aligned with tangent");
    }

    std::printf("  PASS arc_derivatives\n");
    return 0;
}

int check_cubic_bezier_derivatives()
{
    const auto result = geom::make_cubic_bezier(
        {0.0, 0.0, 0.0}, {0.0, 5.0, 0.0}, {5.0, 0.0, 0.0}, {5.0, 5.0, 0.0});
    if(!result) { return fail("cubic construction"); }
    const geom::CubicBezierSegment curve = result.value();

    const double h1 = 1e-7;
    const double h2 = 1e-4;
    auto sample_fn = [&](double s) { return geom::sample(curve, s); };

    for(int k = 1; k <= 8; ++k) {
        const double s = curve.length * k / 9.0;
        const geom::Vec3 q_s = geom::path_derivative(curve, s);
        const geom::Vec3 q_ss = geom::path_second_derivative(curve, s);

        if(!near(geom::norm(q_s), 1.0, 1e-9)) {
            std::printf("  cubic |q_s|=%.12f at s=%.3f\n", geom::norm(q_s), s);
            return fail("cubic q_s unit magnitude");
        }
        if(!near(geom::dot(q_s, q_ss), 0.0, 1e-9)) {
            std::printf("  cubic q_s.q_ss=%.12f at s=%.3f\n", geom::dot(q_s, q_ss), s);
            return fail("cubic q_s orthogonal to q_ss");
        }

        const geom::Vec3 num_d1 = numerical_first_derivative(sample_fn, s, h1);
        const geom::Vec3 num_d2 = numerical_second_derivative(sample_fn, s, h2);

        if(!vec_near(q_s, num_d1, 1e-6)) {
            return fail("cubic q_s vs numerical");
        }
        if(!vec_near(q_ss, num_d2, 1e-4)) {
            return fail("cubic q_ss vs numerical");
        }
    }

    const geom::Vec3 tangent_mid = geom::tangent(curve, curve.length * 0.5);
    const geom::Vec3 q_s_mid = geom::path_derivative(curve, curve.length * 0.5);
    const double alignment = geom::dot(geom::normalize(q_s_mid), tangent_mid);
    if(!near(std::fabs(alignment), 1.0, 1e-10)) {
        return fail("cubic q_s direction matches tangent");
    }

    // 256-step uniform arc-length chord ripple < 0.01% (1e-4).
    constexpr int Steps = 256;
    const double ds = curve.length / static_cast<double>(Steps);
    double min_chord = 1e30;
    double max_chord = 0.0;
    geom::Vec3 prev = geom::sample(curve, 0.0);
    for(int i = 1; i <= Steps; ++i) {
        const geom::Vec3 curr = geom::sample(curve, ds * static_cast<double>(i));
        const double chord = geom::norm(curr - prev);
        if(chord < min_chord) min_chord = chord;
        if(chord > max_chord) max_chord = chord;
        prev = curr;
    }
    const double ripple = (max_chord - min_chord) / ds;
    if(ripple >= 1e-4) {
        std::printf("  cubic 256-step chord ripple=%.6e\n", ripple);
        return fail("cubic 256-step chord ripple < 0.01%");
    }

    std::printf("  PASS cubic_bezier_derivatives (ripple=%.3e)\n", ripple);
    return 0;
}

int check_quadratic_blend_derivatives()
{
    const auto result = geom::make_quadratic_blend(
        {0.0, 0.0, 0.0}, {2.0, 3.0, 0.0}, {4.0, 0.0, 0.0}, 10.0);
    if(!result) { return fail("quadratic construction"); }
    const geom::QuadraticBlendSegment blend = result.value();

    const double h1 = 1e-7;
    const double h2 = 1e-4;
    auto sample_fn = [&](double s) { return geom::sample(blend, s); };

    for(int k = 1; k <= 8; ++k) {
        const double s = blend.length * k / 9.0;
        const geom::Vec3 q_s = geom::path_derivative(blend, s);
        const geom::Vec3 q_ss = geom::path_second_derivative(blend, s);

        if(!near(geom::norm(q_s), 1.0, 1e-9)) {
            std::printf("  quadratic |q_s|=%.12f at s=%.3f\n", geom::norm(q_s), s);
            return fail("quadratic q_s unit magnitude");
        }
        if(!near(geom::dot(q_s, q_ss), 0.0, 1e-9)) {
            std::printf("  quadratic q_s.q_ss=%.12f at s=%.3f\n", geom::dot(q_s, q_ss), s);
            return fail("quadratic q_s orthogonal to q_ss");
        }

        const geom::Vec3 num_d1 = numerical_first_derivative(sample_fn, s, h1);
        const geom::Vec3 num_d2 = numerical_second_derivative(sample_fn, s, h2);

        if(!vec_near(q_s, num_d1, 1e-6)) {
            return fail("quadratic q_s vs numerical");
        }
        if(!vec_near(q_ss, num_d2, 1e-4)) {
            return fail("quadratic q_ss vs numerical");
        }
    }

    const geom::Vec3 q_ss_sym1 = geom::path_second_derivative(blend, blend.length * 0.2);
    const geom::Vec3 q_ss_sym2 = geom::path_second_derivative(blend, blend.length * 0.8);
    if(!near(geom::norm(q_ss_sym1), geom::norm(q_ss_sym2), 1e-9)) {
        return fail("quadratic symmetric curvature magnitude");
    }

    constexpr int Steps = 256;
    const double ds = blend.length / static_cast<double>(Steps);
    double min_chord = 1e30;
    double max_chord = 0.0;
    geom::Vec3 prev = geom::sample(blend, 0.0);
    for(int i = 1; i <= Steps; ++i) {
        const geom::Vec3 curr = geom::sample(blend, ds * static_cast<double>(i));
        const double chord = geom::norm(curr - prev);
        if(chord < min_chord) min_chord = chord;
        if(chord > max_chord) max_chord = chord;
        prev = curr;
    }
    const double ripple = (max_chord - min_chord) / ds;
    if(ripple >= 1e-4) {
        std::printf("  quadratic 256-step chord ripple=%.6e\n", ripple);
        return fail("quadratic 256-step chord ripple < 0.01%");
    }

    std::printf("  PASS quadratic_blend_derivatives (ripple=%.3e)\n", ripple);
    return 0;
}

int check_quintic_blend_derivatives()
{
    const auto result = geom::make_quintic_blend(
        {0.0, 0.0, 0.0}, {5.0, 5.0, 0.0}, {10.0, 0.0, 0.0}, 10.0);
    if(!result) { return fail("quintic construction"); }
    const geom::QuinticBlendSegment blend = result.value();

    const double h1 = 1e-7;
    const double h2 = 1e-4;
    auto sample_fn = [&](double s) { return geom::sample(blend, s); };

    for(int k = 1; k <= 8; ++k) {
        const double s = blend.length * k / 9.0;
        const geom::Vec3 q_s = geom::path_derivative(blend, s);
        const geom::Vec3 q_ss = geom::path_second_derivative(blend, s);

        const geom::Vec3 num_d1 = numerical_first_derivative(sample_fn, s, h1);
        const geom::Vec3 num_d2 = numerical_second_derivative(sample_fn, s, h2);

        if(!vec_near(q_s, num_d1, 2e-3)) {
            std::printf("  quintic q_s at s=%.3f: analytical=(%.6f,%.6f,%.6f) "
                        "numerical=(%.6f,%.6f,%.6f)\n",
                        s, q_s.x, q_s.y, q_s.z, num_d1.x, num_d1.y, num_d1.z);
            return fail("quintic q_s vs numerical");
        }
        if(!vec_near(q_ss, num_d2, 1e-2)) {
            std::printf("  quintic q_ss at s=%.3f: analytical=(%.6f,%.6f,%.6f) "
                        "numerical=(%.6f,%.6f,%.6f)\n",
                        s, q_ss.x, q_ss.y, q_ss.z, num_d2.x, num_d2.y, num_d2.z);
            return fail("quintic q_ss vs numerical");
        }
    }

    const geom::Vec3 q_s_unit = geom::path_derivative(blend, blend.length * 0.5);
    if(!near(geom::norm(q_s_unit), 1.0, 1e-3)) {
        return fail("quintic q_s approximately unit");
    }

    std::printf("  PASS quintic_blend_derivatives\n");
    return 0;
}

int check_path_segment_dispatcher()
{
    const auto line_r = geom::make_line({0.0, 0.0, 0.0}, {3.0, 4.0, 0.0});
    if(!line_r) { return fail("segment line"); }
    geom::PathSegment seg = geom::as_path_segment(line_r.value());

    const geom::Vec3 q_s = seg.path_derivative(2.5);
    const geom::Vec3 q_ss = seg.path_second_derivative(2.5);
    if(!vec_near(q_s, {0.6, 0.8, 0.0}, 1e-12)) {
        return fail("segment dispatcher q_s");
    }
    if(!vec_near(q_ss, {0.0, 0.0, 0.0}, 1e-15)) {
        return fail("segment dispatcher q_ss");
    }

    const auto arc_r = geom::make_arc({1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {-1.0, 0.0, 0.0});
    if(!arc_r) { return fail("segment arc"); }
    seg = geom::as_path_segment(arc_r.value());
    const geom::Vec3 arc_q_s = seg.path_derivative(arc_r.value().length * 0.5);
    if(geom::norm(arc_q_s) < 0.5) {
        return fail("segment arc q_s nonzero");
    }

    std::printf("  PASS path_segment_dispatcher\n");
    return 0;
}

int check_arc_curvature_from_q_ss()
{
    const auto result = geom::make_arc({2.0, 0.0, 0.0}, {0.0, 2.0, 0.0}, {-2.0, 0.0, 0.0});
    if(!result) { return fail("curvature arc"); }
    const geom::ArcSegment arc = result.value();

    const geom::Vec3 q_ss = geom::path_second_derivative(arc, arc.length * 0.5);
    const double curvature = geom::norm(q_ss);
    const double expected_curvature = 1.0 / arc.radius;

    if(!near(curvature, expected_curvature, 1e-10)) {
        std::printf("  curvature=%.10f expected=%.10f\n", curvature, expected_curvature);
        return fail("arc curvature from q_ss");
    }

    std::printf("  PASS arc_curvature_from_q_ss\n");
    return 0;
}

int check_straight_bezier_exact_inversion_and_singularity_rejection()
{
    // Codex #9 regression: uniform-speed straight-line cubic & quadratic Beziers
    // where linear table interpolation yields err == 0 must NOT jump to midpoint.
    const auto line_cubic_r = geom::make_cubic_bezier(
        {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {3.0, 0.0, 0.0});
    const auto line_quad_r = geom::make_quadratic_blend(
        {0.0, 0.0, 0.0}, {1.5, 0.0, 0.0}, {3.0, 0.0, 0.0}, 1.0);
    if(!line_cubic_r || !line_quad_r) {
        return fail("straight bezier construction");
    }
    const geom::CubicBezierSegment line_cubic = line_cubic_r.value();
    const geom::QuadraticBlendSegment line_quad = line_quad_r.value();
    if(!near(line_cubic.length, 3.0, 1e-12) || !near(line_quad.length, 3.0, 1e-12)) {
        return fail("straight bezier length");
    }
    for(int k = 0; k <= 257; ++k) {
        const double s = 3.0 * static_cast<double>(k) / 257.0;
        const geom::Vec3 pc = geom::sample(line_cubic, s);
        const geom::Vec3 pq = geom::sample(line_quad, s);
        if(!vec_near(pc, {s, 0.0, 0.0}, 1e-12)) {
            std::printf("  straight cubic s=%.9f -> x=%.12f\n", s, pc.x);
            return fail("straight cubic exact arc-length inversion");
        }
        if(!vec_near(pq, {s, 0.0, 0.0}, 1e-12)) {
            std::printf("  straight quad s=%.9f -> x=%.12f\n", s, pq.x);
            return fail("straight quad exact arc-length inversion");
        }
    }

    // Codex #10 regression: endpoint stationary points and interior cusps must
    // be rejected at construction instead of returning zero arc-length derivatives.
    if(geom::make_cubic_bezier({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {1.0, 1.0, 0.0}, {2.0, 0.0, 0.0})
               .error() != rt::ErrorCode::invalid_argument ||
       geom::make_cubic_bezier({0.0, 0.0, 0.0}, {1.0, 1.0, 0.0}, {2.0, 0.0, 0.0}, {2.0, 0.0, 0.0})
               .error() != rt::ErrorCode::invalid_argument ||
       geom::make_cubic_bezier({0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {-1.0, 0.0, 0.0}, {1.0, 0.0, 0.0})
               .error() != rt::ErrorCode::invalid_argument) {
        return fail("singular cubic bezier rejected");
    }
    if(geom::make_quadratic_blend({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, 10.0)
               .error() != rt::ErrorCode::invalid_argument ||
       geom::make_quadratic_blend({0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, 10.0)
               .error() != rt::ErrorCode::invalid_argument ||
       geom::make_quadratic_blend({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 10.0)
               .error() != rt::ErrorCode::invalid_argument) {
        return fail("singular quadratic blend rejected");
    }

    std::printf("  PASS straight_bezier_exact_inversion_and_singularity_rejection\n");
    return 0;
}

int check_arc_constructors_and_derivatives()
{
    constexpr double kPi = 3.14159265358979323846;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    // make_line invalid/degenerate
    if(geom::make_line({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}).error() !=
           rt::ErrorCode::invalid_argument ||
       geom::make_line({nan, 0.0, 0.0}, {1.0, 0.0, 0.0}).error() !=
           rt::ErrorCode::invalid_argument) {
        return fail("make_line invalid inputs");
    }
    if(!vec_near(geom::normalize({0.0, 0.0, 0.0}), {0.0, 0.0, 0.0}, 1e-15)) {
        return fail("normalize zero vector");
    }

    // make_arc: CW arc (hits negative orientation branch), overflow radius, tiny sweep
    {
        const auto ccw_wrap = geom::make_arc({0.0, 1.0, 0.0}, {-1.0, 0.0, 0.0}, {1.0, 0.0, 0.0});
        const auto cw = geom::make_arc({1.0, 0.0, 0.0}, {0.0, -1.0, 0.0}, {-1.0, 0.0, 0.0});
        if(!ccw_wrap || ccw_wrap.value().sweep <= 0.0 || !cw || cw.value().sweep >= 0.0) {
            return fail("make_arc CCW wrap / CW");
        }
        // Negative orientation with positive raw_sweep -> normalize_sweep subtracts Tau
        const auto cw_wrap = geom::make_arc({0.0, -1.0, 0.0}, {-1.0, 0.0, 0.0}, {1.0, 0.0, 0.0});
        if(!cw_wrap || cw_wrap.value().sweep >= 0.0) {
            return fail("make_arc CW wrap");
        }
        // Collinear rejected
        if(geom::make_arc({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {2.0, 0.0, 0.0}).error() !=
           rt::ErrorCode::invalid_argument) {
            return fail("make_arc collinear");
        }
        // Finite determinant (~1e306) whose circumcenter numerator overflows -> !isfinite(radius)
        if(geom::make_arc({0.0, 0.0, 0.0}, {1e153, 0.0, 0.0}, {0.0, 1e153, 0.0}).error() !=
           rt::ErrorCode::invalid_argument) {
            return fail("make_arc overflow radius");
        }
        // Nearly flat short arc where d > 1e-12 but circumcircle sweep <= 1e-12
        if(geom::make_arc({0.0, 0.0, 0.0}, {50.0, -1e-11, 0.0}, {100.0, 0.0, 0.0}).error() !=
           rt::ErrorCode::invalid_argument) {
            return fail("make_arc tiny sweep rejected");
        }
    }

    // make_arc_center_xy: CCW/CW, full circle, wraparound, and all validation branches
    {
        // Full circle CCW and CW + boundary sampling (s <= 0, middle, s >= length)
        const auto full_ccw = geom::make_arc_center_xy(
            {1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {1.0, 0.0, 2.0}, true);
        const auto full_cw = geom::make_arc_center_xy(
            {1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {1.0, 0.0, 2.0}, false);
        if(!full_ccw || !full_cw || !full_ccw.value().full_circle || !full_cw.value().full_circle ||
           full_ccw.value().sweep <= 0.0 || full_cw.value().sweep >= 0.0) {
            return fail("make_arc_center_xy full circle");
        }
        if(!vec_near(geom::sample(full_ccw.value(), 0.0), {1.0, 0.0, 0.0}, 1e-12) ||
           !vec_near(geom::sample(full_ccw.value(), -1.0), {1.0, 0.0, 0.0}, 1e-12) ||
           !vec_near(geom::sample(full_ccw.value(), full_ccw.value().length), {1.0, 0.0, 2.0}, 1e-12) ||
           !vec_near(geom::sample(full_ccw.value(), full_ccw.value().length * 0.5), {-1.0, 0.0, 1.0}, 1e-12)) {
            return fail("make_arc_center_xy full circle sample");
        }

        // CCW with raw <= 0 (wraps +Tau), CW with raw >= 0 (wraps -Tau), CW with raw < 0
        const auto ccw_wrap = geom::make_arc_center_xy(
            {0.0, 1.0, 0.0}, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, true);
        const auto cw_wrap = geom::make_arc_center_xy(
            {1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, false);
        const auto cw_direct = geom::make_arc_center_xy(
            {0.0, 1.0, 0.0}, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, false);
        if(!ccw_wrap || !cw_wrap || !cw_direct ||
           !near(ccw_wrap.value().sweep, 1.5 * kPi, 1e-10) ||
           !near(cw_wrap.value().sweep, -1.5 * kPi, 1e-10) ||
           !near(cw_direct.value().sweep, -0.5 * kPi, 1e-10)) {
            return fail("make_arc_center_xy wrap cases");
        }

        // Non-finite inputs across all 9 components
        const geom::Vec3 valid_s{1.0, 0.0, 0.0};
        const geom::Vec3 valid_c{0.0, 0.0, 0.0};
        const geom::Vec3 valid_f{0.0, 1.0, 0.0};
        const geom::Vec3 bad_vecs[3] = {{nan, 0.0, 0.0}, {0.0, inf, 0.0}, {0.0, 0.0, nan}};
        for(const geom::Vec3 &bv : bad_vecs) {
            if(geom::make_arc_center_xy(bv, valid_c, valid_f, true).error() !=
                   rt::ErrorCode::invalid_argument ||
               geom::make_arc_center_xy(valid_s, bv, valid_f, true).error() !=
                   rt::ErrorCode::invalid_argument ||
               geom::make_arc_center_xy(valid_s, valid_c, bv, true).error() !=
                   rt::ErrorCode::invalid_argument) {
                return fail("make_arc_center_xy non-finite rejected");
            }
        }
        // Radius mismatch, zero radius, and norm overflow
        if(geom::make_arc_center_xy(valid_c, valid_c, valid_f, true).error() !=
               rt::ErrorCode::invalid_argument ||
           geom::make_arc_center_xy(valid_s, valid_c, {2.0, 0.0, 0.0}, true).error() !=
               rt::ErrorCode::invalid_argument ||
           geom::make_arc_center_xy({1e200, 0.0, 0.0}, valid_c, valid_f, true).error() !=
               rt::ErrorCode::invalid_argument ||
           geom::make_arc_center_xy(valid_s, valid_c, {1e200, 0.0, 0.0}, true).error() !=
               rt::ErrorCode::invalid_argument) {
            return fail("make_arc_center_xy radius validation");
        }
    }

    // make_arc_radius_xy: local_basis derivatives, minor/major, CCW/CW, semicircle clamping, errors
    {
        const auto minor_ccw = geom::make_arc_radius_xy({0.0, 0.0, 0.0}, {2.0, 0.0, 1.0}, 2.0, true);
        const auto major_cw = geom::make_arc_radius_xy({0.0, 0.0, 0.0}, {2.0, 0.0, 1.0}, -2.0, false);
        const auto semi_clamp =
            geom::make_arc_radius_xy({0.0, 0.0, 0.0}, {2.0 + 1e-12, 0.0, 0.0}, 1.0, true);
        if(!minor_ccw || !major_cw || !semi_clamp || !minor_ccw.value().local_basis ||
           !major_cw.value().local_basis || major_cw.value().sweep >= -kPi) {
            return fail("make_arc_radius_xy construction");
        }

        const geom::ArcSegment arcs[2] = {minor_ccw.value(), major_cw.value()};
        for(const geom::ArcSegment &a : arcs) {
            if(!vec_near(geom::sample(a, 0.0), a.start, 1e-12) ||
               !vec_near(geom::sample(a, a.length), a.finish, 1e-12)) {
                return fail("local_basis XY arc endpoints");
            }
            const double s = a.length * 0.4;
            const geom::Vec3 q_s = geom::path_derivative(a, s);
            const geom::Vec3 q_ss = geom::path_second_derivative(a, s);
            const geom::Vec3 q_sss = geom::path_third_derivative(a, s);
            const geom::Vec3 tan = geom::tangent(a, s);
            auto sample_fn = [&](double p) { return geom::sample(a, p); };
            if(!vec_near(q_s, numerical_first_derivative(sample_fn, s, 1e-6), 1e-5) ||
               !vec_near(q_ss, numerical_second_derivative(sample_fn, s, 1e-4), 1e-4) ||
               !near(geom::norm(tan), 1.0, 1e-10) ||
               !near(geom::norm(q_sss), 1.0 / (a.radius * a.radius), 1e-9)) {
                return fail("local_basis XY arc derivatives");
            }
        }

        // Validation branches
        const geom::Vec3 bad_vecs[3] = {{nan, 0.0, 0.0}, {0.0, inf, 0.0}, {0.0, 0.0, nan}};
        for(const geom::Vec3 &bv : bad_vecs) {
            if(geom::make_arc_radius_xy(bv, {1.0, 0.0, 0.0}, 1.0, true).error() !=
                   rt::ErrorCode::invalid_argument ||
               geom::make_arc_radius_xy({0.0, 0.0, 0.0}, bv, 1.0, true).error() !=
                   rt::ErrorCode::invalid_argument) {
                return fail("make_arc_radius_xy non-finite points");
            }
        }
        if(geom::make_arc_radius_xy({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, nan, true).error() !=
               rt::ErrorCode::invalid_argument ||
           geom::make_arc_radius_xy({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, 0.0, true).error() !=
               rt::ErrorCode::invalid_argument ||
           geom::make_arc_radius_xy({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 1.0, true).error() !=
               rt::ErrorCode::invalid_argument ||
           geom::make_arc_radius_xy({-1e308, 0.0, 0.0}, {1e308, 0.0, 0.0}, 1e308, true).error() !=
               rt::ErrorCode::invalid_argument ||
           geom::make_arc_radius_xy({0.0, 0.0, 0.0}, {5.0, 0.0, 0.0}, 1.0, true).error() !=
               rt::ErrorCode::invalid_argument ||
           geom::make_arc_radius_xy({1e308, 0.0, 0.0}, {1e308, 1.0, 0.0}, 1.0, true).error() !=
               rt::ErrorCode::invalid_argument ||
           geom::make_arc_radius_xy({0.0, 1e308, 0.0}, {1.0, 1e308, 0.0}, 1.0, true).error() !=
               rt::ErrorCode::invalid_argument ||
           geom::make_arc_radius_xy({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, -1e308, true).error() !=
               rt::ErrorCode::invalid_argument) {
            return fail("make_arc_radius_xy error branches");
        }
    }

    // make_spatial_arc_border: CCW/CW, minor/major wrap, derivatives, validation
    {
        const geom::Vec3 n_z{0.0, 0.0, 1.0};
        const auto s_ccw_major = geom::make_spatial_arc_border(
            {1.0, 0.0, 0.0}, {-1.0, 0.0, 0.0}, {0.0, -1.0, 0.0}, n_z, true);
        const auto s_cw_minor = geom::make_spatial_arc_border(
            {1.0, 0.0, 0.0}, {0.0, -1.0, 0.0}, {-1.0, 0.0, 0.0}, n_z, false);
        const auto s_cw_major = geom::make_spatial_arc_border(
            {1.0, 0.0, 0.0}, {-1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, n_z, false);
        if(!s_ccw_major || !s_cw_minor || !s_cw_major ||
           !near(s_ccw_major.value().sweep, 1.5 * kPi, 1e-10) ||
           !near(s_cw_minor.value().sweep, -kPi, 1e-10) ||
           !near(s_cw_major.value().sweep, -1.5 * kPi, 1e-10)) {
            return fail("make_spatial_arc_border CCW/CW");
        }
        // Spatial arc sample endpoints, interior (L275), and derivatives
        const geom::ArcSegment &sa = s_cw_major.value();
        if(!vec_near(geom::sample(sa, 0.0), sa.start, 1e-12) ||
           !vec_near(geom::sample(sa, sa.length), sa.finish, 1e-12) ||
           !near(geom::norm(geom::sample(sa, sa.length * 0.5) - sa.center), sa.radius, 1e-10) ||
           !near(geom::norm(geom::tangent(sa, sa.length * 0.5)), 1.0, 1e-10) ||
           !near(geom::norm(geom::path_derivative(sa, sa.length * 0.5)), 1.0, 1e-10) ||
           !near(geom::norm(geom::path_second_derivative(sa, sa.length * 0.5)), 1.0 / sa.radius, 1e-9) ||
           !near(geom::norm(geom::path_third_derivative(sa, sa.length * 0.5)),
                 1.0 / (sa.radius * sa.radius), 1e-9)) {
            return fail("spatial arc border derivatives");
        }

        const geom::Vec3 bad_vecs[3] = {{nan, 0.0, 0.0}, {0.0, inf, 0.0}, {0.0, 0.0, nan}};
        for(const geom::Vec3 &bv : bad_vecs) {
            if(geom::make_spatial_arc_border(bv, {0.0, 1.0, 0.0}, {-1.0, 0.0, 0.0}, n_z, true)
                       .error() != rt::ErrorCode::invalid_argument ||
               geom::make_spatial_arc_border({1.0, 0.0, 0.0}, bv, {-1.0, 0.0, 0.0}, n_z, true)
                       .error() != rt::ErrorCode::invalid_argument ||
               geom::make_spatial_arc_border({1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, bv, n_z, true)
                       .error() != rt::ErrorCode::invalid_argument ||
               geom::make_spatial_arc_border({1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {-1.0, 0.0, 0.0},
                                             bv, true)
                       .error() != rt::ErrorCode::invalid_argument) {
                return fail("make_spatial_arc_border non-finite");
            }
        }
        // Zero/overflow normal, coincident points, overflow la/lb/lc, collinear, overflow cross,
        // perpendicular normal, orientation mismatch, excessive radius
        if(geom::make_spatial_arc_border({1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {-1.0, 0.0, 0.0},
                                         {0.0, 0.0, 0.0}, true).error() != rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_border({1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {-1.0, 0.0, 0.0},
                                         {1e200, 0.0, 0.0}, true).error() != rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_border({1.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {-1.0, 0.0, 0.0},
                                         n_z, true).error() != rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_border({1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {1.0, 0.0, 0.0},
                                         n_z, true).error() != rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_border({1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 1.0, 0.0},
                                         n_z, true).error() != rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_border({0.0, 0.0, 0.0}, {1e200, 0.0, 0.0}, {0.0, 1.0, 0.0},
                                         n_z, true).error() != rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_border({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1e200, 0.0},
                                         n_z, true).error() != rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_border({0.0, 0.0, 0.0}, {-1e154, 0.0, 0.0}, {1e154, 0.0, 0.0},
                                         n_z, true).error() != rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_border({0.0, 0.0, 0.0}, {1e153, 0.0, 0.0}, {-1e153, 1e153, 0.0},
                                         n_z, true).error() != rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_border({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {2.0, 0.0, 0.0},
                                         n_z, true).error() != rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_border({1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {-1.0, 0.0, 0.0},
                                         {1.0, 0.0, 0.0}, true).error() != rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_border({1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {-1.0, 0.0, 0.0},
                                         n_z, false).error() != rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_border({0.0, 0.0, 0.0}, {1.0, -1e-7, 0.0}, {2.0, 0.0, 0.0},
                                         n_z, true).error() != rt::ErrorCode::invalid_argument) {
            return fail("make_spatial_arc_border error branches");
        }
    }

    // make_spatial_arc_center: CCW/CW wrap, full circle, and all error branches
    {
        const geom::Vec3 n_z{0.0, 0.0, 1.0};
        const auto sc_ccw_wrap = geom::make_spatial_arc_center(
            {1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, -1.0, 0.0}, n_z, true);
        const auto sc_cw_wrap = geom::make_spatial_arc_center(
            {1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, n_z, false);
        const auto sc_cw_direct = geom::make_spatial_arc_center(
            {1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, -1.0, 0.0}, n_z, false);
        const auto sc_full_ccw = geom::make_spatial_arc_center(
            {1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, n_z, true);
        const auto sc_full_cw = geom::make_spatial_arc_center(
            {1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, n_z, false);
        if(!sc_ccw_wrap || !sc_cw_wrap || !sc_cw_direct || !sc_full_ccw || !sc_full_cw ||
           !near(sc_ccw_wrap.value().sweep, 1.5 * kPi, 1e-10) ||
           !near(sc_cw_wrap.value().sweep, -1.5 * kPi, 1e-10) ||
           !near(sc_cw_direct.value().sweep, -0.5 * kPi, 1e-10) ||
           !sc_full_ccw.value().full_circle || !sc_full_cw.value().full_circle) {
            return fail("make_spatial_arc_center wrap cases");
        }
        const geom::Vec3 bad_vecs[3] = {{nan, 0.0, 0.0}, {0.0, inf, 0.0}, {0.0, 0.0, nan}};
        for(const geom::Vec3 &bv : bad_vecs) {
            if(geom::make_spatial_arc_center(bv, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, n_z, true)
                       .error() != rt::ErrorCode::invalid_argument ||
               geom::make_spatial_arc_center({1.0, 0.0, 0.0}, bv, {0.0, 1.0, 0.0}, n_z, true)
                       .error() != rt::ErrorCode::invalid_argument ||
               geom::make_spatial_arc_center({1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, bv, n_z, true)
                       .error() != rt::ErrorCode::invalid_argument ||
               geom::make_spatial_arc_center({1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0},
                                             bv, true)
                       .error() != rt::ErrorCode::invalid_argument) {
                return fail("make_spatial_arc_center non-finite");
            }
        }
        if(geom::make_spatial_arc_center({1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0},
                                         {0.0, 0.0, 0.0}, true).error() != rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_center({1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0},
                                         {1e200, 0.0, 0.0}, true).error() != rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_center({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0},
                                         n_z, true).error() != rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_center({1e200, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0},
                                         n_z, true).error() != rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_center({1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {1e200, 0.0, 0.0},
                                         n_z, true).error() != rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_center({1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {2.0, 0.0, 0.0},
                                         n_z, true).error() != rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_center({1.0, 0.0, 1.0}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0},
                                         n_z, true).error() != rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_center({1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 1.0, 1.0},
                                         n_z, true).error() != rt::ErrorCode::invalid_argument) {
            return fail("make_spatial_arc_center error branches");
        }
    }

    // make_spatial_arc_radius: local_basis+spatial sampling/derivatives + all error branches
    {
        const geom::Vec3 n_z{0.0, 0.0, 1.0};
        const auto sr_minor = geom::make_spatial_arc_radius(
            {0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, 2.0, n_z, true);
        const auto sr_major_cw = geom::make_spatial_arc_radius(
            {0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, -2.0, n_z, false);
        const auto sr_semi = geom::make_spatial_arc_radius(
            {0.0, 0.0, 0.0}, {2.0 + 1e-12, 0.0, 0.0}, 1.0, n_z, true);
        if(!sr_minor || !sr_major_cw || !sr_semi) {
            return fail("make_spatial_arc_radius valid cases");
        }
        const geom::ArcSegment &a = sr_minor.value();
        if(!vec_near(geom::sample(a, 0.0), a.start, 1e-12) ||
           !vec_near(geom::sample(a, a.length), a.finish, 1e-12) ||
           !near(geom::norm(geom::sample(a, a.length * 0.5) - a.center), a.radius, 1e-10) ||
           !near(geom::norm(geom::path_derivative(a, a.length * 0.5)), 1.0, 1e-10) ||
           !near(geom::norm(geom::path_second_derivative(a, a.length * 0.5)), 1.0 / a.radius, 1e-9) ||
           !near(geom::norm(geom::path_third_derivative(a, a.length * 0.5)),
                 1.0 / (a.radius * a.radius), 1e-9)) {
            return fail("spatial local_basis arc derivatives");
        }

        const geom::Vec3 bad_vecs[3] = {{nan, 0.0, 0.0}, {0.0, inf, 0.0}, {0.0, 0.0, nan}};
        for(const geom::Vec3 &bv : bad_vecs) {
            if(geom::make_spatial_arc_radius(bv, {1.0, 0.0, 0.0}, 1.0, n_z, true).error() !=
                   rt::ErrorCode::invalid_argument ||
               geom::make_spatial_arc_radius({0.0, 0.0, 0.0}, bv, 1.0, n_z, true).error() !=
                   rt::ErrorCode::invalid_argument ||
               geom::make_spatial_arc_radius({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, 1.0, bv, true)
                       .error() != rt::ErrorCode::invalid_argument) {
                return fail("make_spatial_arc_radius non-finite");
            }
        }
        if(geom::make_spatial_arc_radius({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, nan, n_z, true).error() !=
               rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_radius({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, 1.0, {0.0, 0.0, 0.0}, true)
               .error() != rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_radius({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, 1.0, {1e200, 0.0, 0.0}, true)
               .error() != rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_radius({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, 0.0, n_z, true).error() !=
               rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_radius({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 1.0, n_z, true).error() !=
               rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_radius({0.0, 0.0, 0.0}, {1e200, 0.0, 0.0}, 1e200, n_z, true).error() !=
               rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_radius({0.0, 0.0, 0.0}, {5.0, 0.0, 0.0}, 1.0, n_z, true).error() !=
               rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_radius({0.0, 0.0, 0.0}, {1.0, 0.0, 1.0}, 1.0, n_z, true).error() !=
               rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_radius({1e308, 0.0, 0.0}, {1e308, 1.0, 0.0}, 1.0, n_z, true).error() !=
               rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_radius({0.0, 1e308, 0.0}, {1.0, 1e308, 0.0}, 1.0, n_z, true).error() !=
               rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_radius({0.0, 0.0, 1e308}, {1.0, 0.0, 1e308}, 1.0, n_z, true).error() !=
               rt::ErrorCode::invalid_argument ||
           geom::make_spatial_arc_radius({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, -1e308, n_z, true).error() !=
               rt::ErrorCode::invalid_argument) {
            return fail("make_spatial_arc_radius error branches");
        }
    }

    std::printf("  PASS arc_constructors_and_derivatives\n");
    return 0;
}

int check_bezier_blend_and_dispatcher_edges()
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    // Non-finite control points across all components (.x, .y, .z)
    const geom::Vec3 bad_vecs[3] = {{nan, 0.0, 0.0}, {0.0, inf, 0.0}, {0.0, 0.0, nan}};
    for(const geom::Vec3 &bv : bad_vecs) {
        if(geom::make_cubic_bezier(bv, {1.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {3.0, 0.0, 0.0}).error() !=
               rt::ErrorCode::invalid_argument ||
           geom::make_cubic_bezier({0.0, 0.0, 0.0}, bv, {2.0, 0.0, 0.0}, {3.0, 0.0, 0.0}).error() !=
               rt::ErrorCode::invalid_argument ||
           geom::make_cubic_bezier({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, bv, {3.0, 0.0, 0.0}).error() !=
               rt::ErrorCode::invalid_argument ||
           geom::make_cubic_bezier({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, bv).error() !=
               rt::ErrorCode::invalid_argument ||
           geom::make_quadratic_blend(bv, {1.0, 1.0, 0.0}, {2.0, 0.0, 0.0}, 5.0).error() !=
               rt::ErrorCode::invalid_argument ||
           geom::make_quadratic_blend({0.0, 0.0, 0.0}, bv, {2.0, 0.0, 0.0}, 5.0).error() !=
               rt::ErrorCode::invalid_argument ||
           geom::make_quadratic_blend({0.0, 0.0, 0.0}, {1.0, 1.0, 0.0}, bv, 5.0).error() !=
               rt::ErrorCode::invalid_argument) {
            return fail("bezier/quadratic non-finite rejected");
        }
    }

    // Degenerate zero-length & overflow cubic/quadratic/quintic
    if(geom::make_cubic_bezier({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0})
               .error() != rt::ErrorCode::invalid_argument ||
       geom::make_cubic_bezier({0.0, 0.0, 0.0}, {1e200, 0.0, 0.0}, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0})
               .error() != rt::ErrorCode::invalid_argument ||
       geom::make_quadratic_blend({0.0, 0.0, 0.0}, {1.0, 1.0, 0.0}, {2.0, 0.0, 0.0}, 0.0)
               .error() != rt::ErrorCode::invalid_argument ||
       geom::make_quadratic_blend({0.0, 0.0, 0.0}, {1.0, 1.0, 0.0}, {2.0, 0.0, 0.0}, nan)
               .error() != rt::ErrorCode::invalid_argument ||
       geom::make_quadratic_blend({0.0, 0.0, 0.0}, {1.0, 1.0, 0.0}, {0.0, 0.0, 0.0}, 5.0)
               .error() != rt::ErrorCode::invalid_argument ||
       geom::make_quadratic_blend({0.0, 0.0, 0.0}, {1e200, 0.0, 0.0}, {1.0, 0.0, 0.0}, 5.0)
               .error() != rt::ErrorCode::invalid_argument ||
       geom::make_quadratic_blend({0.0, 0.0, 0.0}, {2.0, 5.0, 0.0}, {4.0, 0.0, 0.0}, 0.1)
               .error() != rt::ErrorCode::out_of_range ||
       geom::make_quintic_blend({0.0, 0.0, 0.0}, {1.0, 1.0, 0.0}, {2.0, 0.0, 0.0}, 0.0)
               .error() != rt::ErrorCode::invalid_argument ||
       geom::make_quintic_blend({0.0, 0.0, 0.0}, {1.0, 1.0, 0.0}, {2.0, 0.0, 0.0}, inf)
               .error() != rt::ErrorCode::invalid_argument ||
       geom::make_quintic_blend({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, 5.0)
               .error() != rt::ErrorCode::invalid_argument ||
       geom::make_quintic_blend({0.0, 0.0, 0.0}, {1.0, 1.0, 0.0}, {1.0, 1.0, 0.0}, 5.0)
               .error() != rt::ErrorCode::invalid_argument ||
       geom::make_quintic_blend({0.0, 0.0, 0.0}, {1.0, 5.0, 0.0}, {2.0, 0.0, 0.0}, 0.1)
               .error() != rt::ErrorCode::out_of_range ||
       geom::make_quintic_blend({0.0, 0.0, 0.0}, {1e200, 0.0, 0.0}, {2e200, 0.0, 0.0}, 10.0)
               .error() != rt::ErrorCode::invalid_argument) {
        return fail("bezier/blend validation branches");
    }

    // Large-scale cubic where norm is finite (~1e153) so length is finite, but quadratic
    // discriminant in cubic_min_speed overflows to +inf -> !std::isfinite(disc)
    {
        const auto huge_c = geom::make_cubic_bezier(
            {0.0, 0.0, 0.0}, {1e153, 1e153, 0.0}, {2e153, 0.0, 0.0}, {3e153, 1e153, 0.0});
        (void)huge_c;
    }

    // Short (< 1.0) cubic and quadratic segments to hit total_length <= 1.0 tolerance branch,
    // exact table-node lookup (hits gauss_legendre_5 half <= 1e-18), and PathSegment dispatchers
    {
        const auto short_c = geom::make_cubic_bezier(
            {0.0, 0.0, 0.0}, {0.0, 0.3, 0.0}, {0.3, 0.0, 0.0}, {0.3, 0.3, 0.0});
        const auto short_q = geom::make_quadratic_blend(
            {0.0, 0.0, 0.0}, {0.1, 0.2, 0.0}, {0.2, 0.0, 0.0}, 1.0);
        const auto short_k = geom::make_quintic_blend(
            {0.0, 0.0, 0.0}, {0.2, 0.2, 0.0}, {0.4, 0.0, 0.0}, 1.0);
        if(!short_c || !short_q || !short_k) {
            return fail("short bezier/blend construction");
        }
        // Sample at exact cumulative table entries (half == 0 in gauss_legendre_5)
        (void)geom::sample(short_c.value(), short_c.value().cumulative[16]);
        (void)geom::sample(short_q.value(), short_q.value().cumulative[16]);
        (void)geom::sample(short_c.value(), 0.0);
        (void)geom::sample(short_c.value(), short_c.value().length);
        (void)geom::sample(short_q.value(), 0.0);
        (void)geom::sample(short_q.value(), short_q.value().length);

        // Near-cusp cubic and quadratic to force Newton overshoot (next_u <= b_lo || next_u >= b_hi)
        const auto sharp_c = geom::make_cubic_bezier(
            {0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}, {-9.95, 0.05, 0.0}, {0.05, 0.05, 0.0});
        const auto sharp_q = geom::make_quadratic_blend(
            {0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}, {0.0, 0.05, 0.0}, 20.0);
        if(sharp_c) {
            for(int i = 1; i < 64; ++i) {
                (void)geom::sample(sharp_c.value(), sharp_c.value().length * i / 64.0);
            }
        }
        if(sharp_q) {
            for(int i = 1; i < 64; ++i) {
                (void)geom::sample(sharp_q.value(), sharp_q.value().length * i / 64.0);
            }
        }

        // Hairpin quintic blend (180-deg reversal): d1(0.5) == 0 hits speed <= 1e-12 in constructor
        // and sigma <= 1e-15 / sigma2 <= 1e-30 in path derivatives
        const auto hairpin = geom::make_quintic_blend(
            {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 10.0);
        if(!hairpin) {
            return fail("hairpin quintic blend");
        }
        const double mid_s = hairpin.value().length * 0.5;
        (void)geom::path_derivative(hairpin.value(), mid_s);
        (void)geom::path_second_derivative(hairpin.value(), mid_s);
        (void)geom::path_third_derivative(hairpin.value(), mid_s);

        // PathSegment full dispatch across all 5 kinds (including path_third_derivative & tangent)
        const geom::PathSegment segs[5] = {
            geom::as_path_segment(geom::make_line({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}).value()),
            geom::as_path_segment(
                geom::make_arc({1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {-1.0, 0.0, 0.0}).value()),
            geom::as_path_segment(short_c.value()),
            geom::as_path_segment(short_q.value()),
            geom::as_path_segment(short_k.value()),
        };
        for(const geom::PathSegment &seg : segs) {
            const double half = seg.length() * 0.5;
            (void)seg.start();
            (void)seg.finish();
            (void)seg.tangent(half);
            (void)seg.path_derivative(half);
            (void)seg.path_second_derivative(half);
            (void)seg.path_third_derivative(half);
        }

        // ArcLengthTable empty, zero-length segment, and built
        geom::ArcLengthTable<8> table;
        if(table.size() != 0 || table.total_length() != 0.0 ||
           table.parameter_at_length(0.5) != 0.0) {
            return fail("ArcLengthTable empty");
        }
        geom::PathSegment zero_seg{};
        if(table.build(zero_seg) != rt::ErrorCode::ok || table.parameter_at_length(0.5) != 0.0) {
            return fail("ArcLengthTable zero-length segment");
        }
        if(table.build(segs[0]) != rt::ErrorCode::ok || table.size() != 8 ||
           !near(table.total_length(), segs[0].length(), 1e-12) ||
           !near(table.parameter_at_length(0.5), 0.5, 1e-12)) {
            return fail("ArcLengthTable built");
        }
    }

    // Defensive fallback branches in invert_arclength_table and arc_length_*_derivative
    // when given manually constructed degenerate/corrupted segments.
    {
        geom::CubicBezierSegment zero_c{};
        if(geom::cubic_parameter_at_length(zero_c, 0.5) != 0.0) {
            return fail("degenerate cubic zero length");
        }
        if(!vec_near(geom::path_derivative(zero_c, 0.0), {0.0, 0.0, 0.0}, 1e-15) ||
           !vec_near(geom::path_second_derivative(zero_c, 0.0), {0.0, 0.0, 0.0}, 1e-15) ||
           !vec_near(geom::path_third_derivative(zero_c, 0.0), {0.0, 0.0, 0.0}, 1e-15)) {
            return fail("degenerate cubic zero speed derivatives");
        }
        geom::CubicBezierSegment nan_len_c{};
        nan_len_c.length = nan;
        if(geom::cubic_parameter_at_length(nan_len_c, 0.5) != 0.0) {
            return fail("degenerate cubic nan length");
        }
        // Zero-speed interior at NON-node target (0.76 != 24*2/64=0.75) -> hits speed <= 1e-15 + 4 steps
        geom::CubicBezierSegment stall_c{};
        stall_c.length = 2.0;
        for(std::size_t i = 0; i < geom::CubicBezierSegment::TableSize; ++i) {
            stall_c.cumulative[i] = 2.0 * static_cast<double>(i) / 64.0;
        }
        (void)geom::cubic_parameter_at_length(stall_c, 0.76);
        // Flat last cell (seg == 0 at lo = Last-1)
        geom::CubicBezierSegment flat_c = stall_c;
        flat_c.cumulative[63] = 1.9;
        flat_c.cumulative[64] = 1.9;
        (void)geom::cubic_parameter_at_length(flat_c, 1.95);
        // Non-finite s_est at non-node target
        stall_c.p1.x = nan;
        (void)geom::cubic_parameter_at_length(stall_c, 0.76);
        // Newton step overshoot next_u >= b_hi and next_u <= b_lo
        {
            geom::CubicBezierSegment hi_c = stall_c;
            hi_c.p0 = {0.0, 0.0, 0.0}; hi_c.p1 = {1.0, 0.0, 0.0};
            hi_c.p2 = {2.0, 0.0, 0.0}; hi_c.p3 = {3.0, 0.0, 0.0};
            hi_c.cumulative[24] = 0.0;
            hi_c.cumulative[25] = 2.0;
            (void)geom::cubic_parameter_at_length(hi_c, 1.9);

            geom::CubicBezierSegment lo_c = stall_c;
            lo_c.p0 = {0.0, 0.0, 0.0}; lo_c.p1 = {0.01, 0.0, 0.0};
            lo_c.p2 = {0.02, 0.0, 0.0}; lo_c.p3 = {0.03, 0.0, 0.0};
            lo_c.cumulative[24] = 1.8;
            lo_c.cumulative[25] = 2.0;
            (void)geom::cubic_parameter_at_length(lo_c, 1.8001);
        }

        // Same defensive checks for QuadraticBlendSegment
        geom::QuadraticBlendSegment zero_q{};
        if(geom::quadratic_parameter_at_length(zero_q, 0.5) != 0.0) {
            return fail("degenerate quad zero length");
        }
        geom::QuadraticBlendSegment nan_len_q{};
        nan_len_q.length = nan;
        if(geom::quadratic_parameter_at_length(nan_len_q, 0.5) != 0.0) {
            return fail("degenerate quad nan length");
        }
        geom::QuadraticBlendSegment stall_q{};
        stall_q.length = 2.0;
        for(std::size_t i = 0; i < geom::QuadraticBlendSegment::TableSize; ++i) {
            stall_q.cumulative[i] = 2.0 * static_cast<double>(i) / 64.0;
        }
        (void)geom::quadratic_parameter_at_length(stall_q, 0.76);
        geom::QuadraticBlendSegment flat_q = stall_q;
        flat_q.cumulative[63] = 1.9;
        flat_q.cumulative[64] = 1.9;
        (void)geom::quadratic_parameter_at_length(flat_q, 1.95);
        stall_q.control.x = nan;
        (void)geom::quadratic_parameter_at_length(stall_q, 0.76);
        {
            geom::QuadraticBlendSegment hi_q = stall_q;
            hi_q.start = {0.0, 0.0, 0.0}; hi_q.control = {1.5, 0.0, 0.0}; hi_q.finish = {3.0, 0.0, 0.0};
            hi_q.cumulative[24] = 0.0;
            hi_q.cumulative[25] = 2.0;
            (void)geom::quadratic_parameter_at_length(hi_q, 1.9);

            geom::QuadraticBlendSegment lo_q = stall_q;
            lo_q.start = {0.0, 0.0, 0.0}; lo_q.control = {0.015, 0.0, 0.0}; lo_q.finish = {0.03, 0.0, 0.0};
            lo_q.cumulative[24] = 1.8;
            lo_q.cumulative[25] = 2.0;
            (void)geom::quadratic_parameter_at_length(lo_q, 1.8001);
        }

        // QuinticBlendSegment zero-table fallback (segment == 0 and loop end)
        geom::QuinticBlendSegment zero_k{};
        zero_k.length = 1.0;
        (void)geom::quintic_parameter_at_length(zero_k, 0.5);
        (void)geom::path_derivative(zero_k, 0.5);
        (void)geom::path_second_derivative(zero_k, 0.5);
        (void)geom::path_third_derivative(zero_k, 0.5);
    }

    std::printf("  PASS bezier_blend_and_dispatcher_edges\n");
    return 0;
}

} // namespace

int main()
{
    std::printf("Geometry path derivative tests\n");
    int failures = 0;
    failures += check_line_derivatives();
    failures += check_arc_derivatives();
    failures += check_cubic_bezier_derivatives();
    failures += check_quadratic_blend_derivatives();
    failures += check_quintic_blend_derivatives();
    failures += check_path_segment_dispatcher();
    failures += check_arc_curvature_from_q_ss();
    failures += check_straight_bezier_exact_inversion_and_singularity_rejection();
    failures += check_arc_constructors_and_derivatives();
    failures += check_bezier_blend_and_dispatcher_edges();
    std::printf("---\n%d failures\n", failures);
    return failures;
}
