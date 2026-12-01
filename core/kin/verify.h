#pragma once

// Kinematics plugin conformance harness (approved matrix, decisions #2/#8):
// round-trip consistency (inverse(forward(q), seed=q) == q), seed-branch
// stability along continuous joint paths, and singularity-margin sanity,
// driven by a deterministic LCG over caller-supplied joint ranges. The
// contract is asserted here, not trusted: every reference implementation and
// every third-party plugin runs the same harness.

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "kin/differential.h"
#include "kin/kinematics.h"

namespace plcopen::core::kin
{

struct VerifyRange
{
    double minimum = -1.0;
    double maximum = 1.0;
};

struct VerifyReport
{
    int round_trips = 0;
    int branch_steps = 0;
    double worst_round_trip_error = 0.0;
};

namespace detail
{

struct Lcg
{
    std::uint32_t state = 0x4B1D5EEDu;

    double range(double minimum, double maximum)
    {
        state = state * 1664525u + 1013904223u;
        const double unit = static_cast<double>(state >> 8) / 16777216.0;
        return minimum + unit * (maximum - minimum);
    }
};

} // namespace detail

// Returns ok when the plugin honors the contract over `iterations` random
// joint states; the first violation aborts with the failing error code.
inline rt::ErrorCode verify_kinematics(const Kinematics &plugin,
                                       const VerifyRange *joint_ranges,
                                       int iterations,
                                       double tolerance,
                                       VerifyReport &report)
{
    const std::size_t joints = plugin.joint_count();
    if(joints < 1 || joints > 8 || plugin.cartesian_count() < 2 ||
       plugin.cartesian_count() > 3) {
        return rt::ErrorCode::invalid_argument;
    }

    detail::Lcg rng{};
    double q[8] = {};
    double solved[8] = {};

    // Round trip: inverse(forward(q), seed=q) must reproduce q.
    for(int i = 0; i < iterations; ++i) {
        for(std::size_t j = 0; j < joints; ++j) {
            q[j] = rng.range(joint_ranges[j].minimum, joint_ranges[j].maximum);
        }
        geom::Vec3 cartesian{};
        rt::ErrorCode result = plugin.forward(q, joints, cartesian);
        if(result != rt::ErrorCode::ok) {
            return result;
        }
        result = plugin.inverse(cartesian, q, joints, solved);
        if(result != rt::ErrorCode::ok) {
            return result;
        }
        for(std::size_t j = 0; j < joints; ++j) {
            const double error = std::fabs(solved[j] - q[j]);
            if(error > report.worst_round_trip_error) {
                report.worst_round_trip_error = error;
            }
            if(error > tolerance) {
                return rt::ErrorCode::infeasible;
            }
        }
        ++report.round_trips;
    }

    // Branch stability: along a continuous joint-space walk, solving each
    // pose with the previous solution as the seed must not jump branches
    // (bounded joint steps).
    for(std::size_t j = 0; j < joints; ++j) {
        q[j] = 0.5 * (joint_ranges[j].minimum + joint_ranges[j].maximum);
    }
    double previous[8] = {};
    for(std::size_t j = 0; j < joints; ++j) {
        previous[j] = q[j];
    }
    const int walk = iterations < 512 ? iterations : 512;
    for(int i = 0; i < walk; ++i) {
        for(std::size_t j = 0; j < joints; ++j) {
            const double span = joint_ranges[j].maximum - joint_ranges[j].minimum;
            double next = q[j] + rng.range(-0.01, 0.01) * span;
            if(next < joint_ranges[j].minimum) {
                next = joint_ranges[j].minimum;
            } else if(next > joint_ranges[j].maximum) {
                next = joint_ranges[j].maximum;
            }
            q[j] = next;
        }
        geom::Vec3 cartesian{};
        if(plugin.forward(q, joints, cartesian) != rt::ErrorCode::ok) {
            return rt::ErrorCode::infeasible;
        }
        if(plugin.inverse(cartesian, previous, joints, solved) != rt::ErrorCode::ok) {
            return rt::ErrorCode::infeasible;
        }
        for(std::size_t j = 0; j < joints; ++j) {
            const double span = joint_ranges[j].maximum - joint_ranges[j].minimum;
            if(std::fabs(solved[j] - previous[j]) > 0.25 * span) {
                return rt::ErrorCode::precondition_failed; // branch jump
            }
            previous[j] = solved[j];
        }
        ++report.branch_steps;
    }

    return rt::ErrorCode::ok;
}

struct DifferentialVerifyReport
{
    int verified_samples = 0;
    int skipped_boundary = 0;
    double worst_qs_error = 0.0;
    double worst_qss_error = 0.0;
};

// Compliance-layer oracle (D01, test/verification only — never called in
// production): validates an analytical TranslationPathDifferential against an
// independent 6th-order FK-only Implicit-Function-Theorem central finite-
// difference oracle (with offset-stabilized differences and scale-adaptive
// step selection) and checks bitwise determinism via object representation.
inline rt::ErrorCode verify_translation_path_differential(
    const Kinematics &plugin,
    const TranslationPathDifferential &differential,
    const VerifyRange *joint_ranges,
    int iterations,
    double qs_tolerance,
    double qss_tolerance,
    DifferentialVerifyReport &report,
    double min_singularity_margin = 0.15)
{
    report = DifferentialVerifyReport{};
    const std::size_t joints = plugin.joint_count();
    if(joint_ranges == nullptr || joints < 2 || joints > 3 ||
       plugin.cartesian_count() != joints || differential.joint_count() != joints ||
       iterations <= 0 || !std::isfinite(qs_tolerance) || qs_tolerance <= 0.0 ||
       !std::isfinite(qss_tolerance) || qss_tolerance <= 0.0) {
        return rt::ErrorCode::invalid_argument;
    }

    detail::Lcg rng{};
    rng.state = 0x7B2B5EEDu;
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kEps = 2.2204460492503131e-16;
    // Independent Implicit-Function-Theorem (FK-only) 6th-order FD oracle:
    // NEVER calls `differential.line_derivatives()` at shifted points.
    // Because F(q(s)) = p0 + s*d identically on any smooth branch:
    //   J(q) * q_s = d
    //   J(q) * q_ss = -D^2 F(q)[q_s, q_s]
    // Offset-stabilized symmetric differences and scale-adaptive step doubling
    // (accepted only while doubled-step shift stays inside estimated roundoff)
    // prevent false rejections on small-scale / large-offset affine plugins
    // without sacrificing 6th-order accuracy on curved mechanisms.
    constexpr double kStepJInit = 1.0e-3;
    constexpr double kStepHInit = 5.0e-3;
    double q[3] = {};
    double q_check[3] = {};
    double qs[3] = {};
    double qss[3] = {};
    double qs_repeat[3] = {};
    double qss_repeat[3] = {};

    auto same_double_bits = [](double a, double b) {
        static_assert(sizeof(std::uint64_t) == sizeof(double),
                      "IEEE-754 binary64 size expected");
        std::uint64_t bits_a = 0;
        std::uint64_t bits_b = 0;
        std::memcpy(&bits_a, &a, sizeof(double));
        std::memcpy(&bits_b, &b, sizeof(double));
        return bits_a == bits_b;
    };

    auto vec3_comp = [](const geom::Vec3 &v, std::size_t idx) -> double {
        return idx == 0 ? v.x : (idx == 1 ? v.y : v.z);
    };

    auto solve_small_linear = [&](const double A_in[3][3], const double b_in[3],
                                  double x_out[3]) -> bool {
        double A[3][3] = {};
        double b[3] = {};
        for(std::size_t r = 0; r < joints; ++r) {
            b[r] = b_in[r];
            for(std::size_t c = 0; c < joints; ++c) {
                A[r][c] = A_in[r][c];
            }
        }
        for(std::size_t col = 0; col < joints; ++col) {
            std::size_t piv = col;
            double best = std::fabs(A[col][col]);
            for(std::size_t r = col + 1; r < joints; ++r) {
                const double v = std::fabs(A[r][col]);
                if(v > best) {
                    best = v;
                    piv = r;
                }
            }
            if(!std::isfinite(best) || best <= 1.0e-12) {
                return false;
            }
            if(piv != col) {
                for(std::size_t c = col; c < joints; ++c) {
                    const double tmp = A[col][c];
                    A[col][c] = A[piv][c];
                    A[piv][c] = tmp;
                }
                const double tb = b[col];
                b[col] = b[piv];
                b[piv] = tb;
            }
            for(std::size_t r = col + 1; r < joints; ++r) {
                const double f = A[r][col] / A[col][col];
                for(std::size_t c = col + 1; c < joints; ++c) {
                    A[r][c] -= f * A[col][c];
                }
                b[r] -= f * b[col];
            }
        }
        for(std::size_t k = joints; k > 0; --k) {
            const std::size_t r = k - 1;
            double sum = b[r];
            for(std::size_t c = r + 1; c < joints; ++c) {
                sum -= A[r][c] * x_out[c];
            }
            x_out[r] = sum / A[r][r];
            if(!std::isfinite(x_out[r])) {
                return false;
            }
        }
        return true;
    };

    const int max_attempts = iterations * 8;
    for(int attempt = 0; attempt < max_attempts && report.verified_samples < iterations; ++attempt) {
        for(std::size_t j = 0; j < joints; ++j) {
            q[j] = rng.range(joint_ranges[j].minimum, joint_ranges[j].maximum);
        }
        if(plugin.singularity_margin(q, joints) < min_singularity_margin) {
            ++report.skipped_boundary;
            continue;
        }
        geom::Vec3 p0{};
        if(plugin.forward(q, joints, p0) != rt::ErrorCode::ok ||
           plugin.inverse(p0, q, joints, q_check) != rt::ErrorCode::ok) {
            ++report.skipped_boundary;
            continue;
        }
        bool rt_ok = true;
        for(std::size_t j = 0; j < joints; ++j) {
            if(std::fabs(q_check[j] - q[j]) > 1.0e-8) {
                rt_ok = false;
                break;
            }
        }
        if(!rt_ok) {
            ++report.skipped_boundary;
            continue;
        }

        // Random unit direction (2D planar or 3D unit sphere).
        const double azimuth = rng.range(0.0, 2.0 * kPi);
        geom::Vec3 dir{};
        if(joints == 2) {
            dir = geom::Vec3{std::cos(azimuth), std::sin(azimuth), 0.0};
        } else {
            const double dz = rng.range(-1.0, 1.0);
            const double radial = std::sqrt(1.0 - dz * dz);
            dir = geom::Vec3{radial * std::cos(azimuth), radial * std::sin(azimuth), dz};
        }

        // 1. Independent FK Jacobian J(q) via offset-stabilized 6th-order central FD
        //    with scale-adaptive step doubling when roundoff dominates.
        double J[3][3] = {};
        bool fk_ok = true;
        constexpr double kOff[6] = {-3.0, -2.0, -1.0, 1.0, 2.0, 3.0};
        auto eval_j_col = [&](std::size_t col, double h, double col_out[3],
                              double &f_mag_out) -> bool {
            geom::Vec3 fp[6]{};
            f_mag_out = 0.0;
            for(int s = 0; s < 6; ++s) {
                double q_shift[3] = {q[0], q[1], q[2]};
                q_shift[col] += kOff[s] * h;
                if(plugin.forward(q_shift, joints, fp[s]) != rt::ErrorCode::ok) {
                    return false;
                }
                for(std::size_t row = 0; row < joints; ++row) {
                    const double mag = std::fabs(vec3_comp(fp[s], row));
                    if(mag > f_mag_out) f_mag_out = mag;
                }
            }
            const double inv_denom = 1.0 / (60.0 * h);
            for(std::size_t row = 0; row < joints; ++row) {
                const double d1 = vec3_comp(fp[3], row) - vec3_comp(fp[2], row);
                const double d2 = vec3_comp(fp[4], row) - vec3_comp(fp[1], row);
                const double d3 = vec3_comp(fp[5], row) - vec3_comp(fp[0], row);
                col_out[row] = (45.0 * d1 - 9.0 * d2 + d3) * inv_denom;
            }
            return true;
        };
        for(std::size_t col = 0; col < joints && fk_ok; ++col) {
            double h_j = kStepJInit;
            double col_cur[3] = {};
            double f_mag = 0.0;
            if(!eval_j_col(col, h_j, col_cur, f_mag)) {
                fk_ok = false;
                break;
            }
            for(int grow = 0; grow < 20; ++grow) {
                double col_norm = 0.0;
                for(std::size_t r = 0; r < joints; ++r) {
                    const double av = std::fabs(col_cur[r]);
                    if(av > col_norm) col_norm = av;
                }
                const double rnd_cur = 16.0 * kEps * (f_mag + 1.0e-300) / h_j;
                if(rnd_cur <= 1.0e-12 * (col_norm > 1.0e-12 ? col_norm : 1.0e-12) ||
                   h_j >= 1.0e3) {
                    break;
                }
                double col_next[3] = {};
                double f_mag_next = 0.0;
                const double h_next = h_j * 2.0;
                if(!eval_j_col(col, h_next, col_next, f_mag_next)) {
                    break;
                }
                const double rnd_next = 16.0 * kEps * (f_mag_next + 1.0e-300) / h_next;
                double diff_inf = 0.0;
                for(std::size_t r = 0; r < joints; ++r) {
                    const double d = std::fabs(col_next[r] - col_cur[r]);
                    if(d > diff_inf) diff_inf = d;
                }
                if(diff_inf <= 4.0 * (rnd_cur + rnd_next)) {
                    h_j = h_next;
                    f_mag = f_mag_next;
                    for(std::size_t r = 0; r < joints; ++r) col_cur[r] = col_next[r];
                } else {
                    break;
                }
            }
            for(std::size_t row = 0; row < joints; ++row) {
                J[row][col] = col_cur[row];
            }
        }
        if(!fk_ok) {
            ++report.skipped_boundary;
            continue;
        }

        // 2. Solve J * fd_qs = dir independently of `differential` and estimate ||J^{-1}||_inf.
        const double rhs_qs[3] = {dir.x, dir.y, dir.z};
        double fd_qs[3] = {};
        if(!solve_small_linear(J, rhs_qs, fd_qs)) {
            ++report.skipped_boundary;
            continue;
        }
        double inv_j_norm = 1.0;
        for(std::size_t k = 0; k < joints; ++k) {
            double ek[3] = {0.0, 0.0, 0.0};
            ek[k] = 1.0;
            double col_inv[3] = {};
            if(solve_small_linear(J, ek, col_inv)) {
                for(std::size_t r = 0; r < joints; ++r) {
                    const double av = std::fabs(col_inv[r]);
                    if(av > inv_j_norm) inv_j_norm = av;
                }
            }
        }

        // 3. Compute directional 2nd derivative H = D^2 F(q)[fd_qs, fd_qs] via
        //    offset-stabilized 6th-order central 2nd FD of F(q + tau * v_hat)
        //    with scale-adaptive step doubling, then solve J * fd_qss = -H.
        double norm_qs = 0.0;
        for(std::size_t j = 0; j < joints; ++j) {
            norm_qs += fd_qs[j] * fd_qs[j];
        }
        norm_qs = std::sqrt(norm_qs);
        double fd_qss[3] = {};
        if(norm_qs > 1.0e-15) {
            double v_hat[3] = {};
            for(std::size_t j = 0; j < joints; ++j) {
                v_hat[j] = fd_qs[j] / norm_qs;
            }
            auto eval_d2f_hat = [&](double h, double d2_out[3], double &f_mag_out) -> bool {
                geom::Vec3 fh[6]{};
                f_mag_out = 0.0;
                for(std::size_t row = 0; row < joints; ++row) {
                    const double m0 = std::fabs(vec3_comp(p0, row));
                    if(m0 > f_mag_out) f_mag_out = m0;
                }
                for(int s = 0; s < 6; ++s) {
                    double q_shift[3] = {q[0], q[1], q[2]};
                    for(std::size_t j = 0; j < joints; ++j) {
                        q_shift[j] += kOff[s] * h * v_hat[j];
                    }
                    if(plugin.forward(q_shift, joints, fh[s]) != rt::ErrorCode::ok) {
                        return false;
                    }
                    for(std::size_t row = 0; row < joints; ++row) {
                        const double mag = std::fabs(vec3_comp(fh[s], row));
                        if(mag > f_mag_out) f_mag_out = mag;
                    }
                }
                const double inv_h2 = 1.0 / (180.0 * h * h);
                for(std::size_t row = 0; row < joints; ++row) {
                    const double c0 = vec3_comp(p0, row);
                    // Paired offset-stabilized differences around p0 prevent offset cancellation.
                    const double s1 = (vec3_comp(fh[3], row) - c0) + (vec3_comp(fh[2], row) - c0);
                    const double s2 = (vec3_comp(fh[4], row) - c0) + (vec3_comp(fh[1], row) - c0);
                    const double s3 = (vec3_comp(fh[5], row) - c0) + (vec3_comp(fh[0], row) - c0);
                    d2_out[row] = (270.0 * s1 - 27.0 * s2 + 2.0 * s3) * inv_h2;
                }
                return true;
            };

            double h_h = kStepHInit;
            double d2_cur[3] = {};
            double f_mag_h = 0.0;
            if(!eval_d2f_hat(h_h, d2_cur, f_mag_h)) {
                ++report.skipped_boundary;
                continue;
            }
            const double qs_sq = norm_qs * norm_qs;
            for(int grow = 0; grow < 24; ++grow) {
                const double rnd_d2_cur = 32.0 * kEps * (f_mag_h + 1.0e-300) / (h_h * h_h);
                const double sigma_qss = rnd_d2_cur * qs_sq * inv_j_norm;
                if(sigma_qss <= 0.02 * qss_tolerance || h_h >= 1.0e4) {
                    break;
                }
                double d2_next[3] = {};
                double f_mag_next = 0.0;
                const double h_next = h_h * 2.0;
                if(!eval_d2f_hat(h_next, d2_next, f_mag_next)) {
                    break;
                }
                const double rnd_d2_next = 32.0 * kEps * (f_mag_next + 1.0e-300) / (h_next * h_next);
                double diff_inf = 0.0;
                for(std::size_t r = 0; r < joints; ++r) {
                    const double d = std::fabs(d2_next[r] - d2_cur[r]);
                    if(d > diff_inf) diff_inf = d;
                }
                if(diff_inf <= 4.0 * (rnd_d2_cur + rnd_d2_next)) {
                    h_h = h_next;
                    f_mag_h = f_mag_next;
                    for(std::size_t r = 0; r < joints; ++r) d2_cur[r] = d2_next[r];
                } else {
                    break;
                }
            }
            double rhs_qss[3] = {};
            for(std::size_t row = 0; row < joints; ++row) {
                rhs_qss[row] = -(d2_cur[row] * qs_sq);
            }
            if(!solve_small_linear(J, rhs_qss, fd_qss)) {
                ++report.skipped_boundary;
                continue;
            }
        }

        const rt::ErrorCode rc1 = differential.line_derivatives(p0, dir, q, joints, qs, qss);
        const rt::ErrorCode rc2 =
            differential.line_derivatives(p0, dir, q, joints, qs_repeat, qss_repeat);
        if(rc1 != rt::ErrorCode::ok || rc2 != rt::ErrorCode::ok) {
            return rc1 != rt::ErrorCode::ok ? rc1 : rc2;
        }
        for(std::size_t j = 0; j < joints; ++j) {
            if(!same_double_bits(qs[j], qs_repeat[j]) ||
               !same_double_bits(qss[j], qss_repeat[j])) {
                return rt::ErrorCode::precondition_failed; // non-deterministic (bitwise)
            }
            const double err_qs = std::fabs(qs[j] - fd_qs[j]);
            const double err_qss = std::fabs(qss[j] - fd_qss[j]);
            if(err_qs > report.worst_qs_error) {
                report.worst_qs_error = err_qs;
            }
            if(err_qss > report.worst_qss_error) {
                report.worst_qss_error = err_qss;
            }
            if(!std::isfinite(err_qs) || err_qs > qs_tolerance ||
               !std::isfinite(err_qss) || err_qss > qss_tolerance) {
                return rt::ErrorCode::infeasible;
            }
        }
        geom::Vec3 fv1{};
        geom::Vec3 fv2{};
        const rt::ErrorCode fv_rc1 = differential.forward_velocity(q, qs, joints, fv1);
        if(fv_rc1 != rt::ErrorCode::unsupported) {
            const rt::ErrorCode fv_rc2 = differential.forward_velocity(q, qs, joints, fv2);
            if(fv_rc1 != rt::ErrorCode::ok || fv_rc2 != rt::ErrorCode::ok) {
                return fv_rc1 != rt::ErrorCode::ok ? fv_rc1 : fv_rc2;
            }
            if(!same_double_bits(fv1.x, fv2.x) ||
               !same_double_bits(fv1.y, fv2.y) ||
               !same_double_bits(fv1.z, fv2.z)) {
                return rt::ErrorCode::precondition_failed;
            }
            const double fv_err = detail::norm3_safe(
                fv1.x - dir.x, fv1.y - dir.y, fv1.z - dir.z);
            if(!std::isfinite(fv_err) || fv_err > qs_tolerance) {
                return rt::ErrorCode::infeasible;
            }
        }
        ++report.verified_samples;
    }

    if(report.verified_samples < iterations) {
        return rt::ErrorCode::infeasible;
    }
    return rt::ErrorCode::ok;
}

} // namespace plcopen::core::kin
