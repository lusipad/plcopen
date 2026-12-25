#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>

#include "otg/profile1d.h"
#include "otg/time_optimal.h"

namespace
{

using namespace plcopen::core;

int fail(const char *name)
{
    std::printf("FAIL %s\n", name);
    return 1;
}

struct Lcg
{
    unsigned int state = 0x0A9F00D5;

    unsigned int next_u32()
    {
        state = state * 1664525u + 1013904223u;
        return state;
    }

    double range(double low, double high)
    {
        const double unit = static_cast<double>(next_u32()) / 4294967295.0;
        return low + (high - low) * unit;
    }
};

// Envelope + endpoint + continuity assertions shared by all cases. Every cycle
// of the profile is checked (the profiles are short enough to sample densely).
int verify_profile(const char *name,
                   const otg::Profile1D &profile,
                   otg::State1D from,
                   otg::Target1D to,
                   otg::Limits1D limits)
{
    const double tolerance = 1e-7;
    if(profile.duration_cycles() < 1) {
        std::printf("FAIL %s empty profile\n", name);
        return 1;
    }

    otg::State1D previous = otg::sample(profile, rt::CycleTick::from_cycles(0));
    if(std::fabs(previous.position - from.position) > tolerance ||
       std::fabs(previous.velocity - from.velocity) > tolerance) {
        std::printf("FAIL %s start state\n", name);
        return 1;
    }

    // An entry velocity above the limit is allowed to decay monotonically
    // into the envelope; the transient bound covers the zeroing ramp.
    const double entry_bound =
        std::fabs(from.velocity) +
        std::fabs(from.acceleration) *
            std::ceil(std::fabs(from.acceleration) / limits.max_jerk);
    const double velocity_bound =
        limits.max_velocity > entry_bound ? limits.max_velocity : entry_bound;
    for(std::int64_t cycle = 1; cycle <= profile.duration_cycles(); ++cycle) {
        const otg::State1D state = otg::sample(profile, rt::CycleTick::from_cycles(cycle));
        if(std::fabs(state.velocity) > velocity_bound + tolerance ||
           state.acceleration > limits.max_acceleration + tolerance ||
           state.acceleration < -limits.max_deceleration - tolerance) {
            std::printf("FAIL %s envelope at cycle %lld (v=%.9f a=%.9f)\n", name,
                        static_cast<long long>(cycle), state.velocity, state.acceleration);
            return 1;
        }
        // Per-cycle displacement must be consistent with the velocity range in
        // the cycle (first-order continuity guard against segment seams).
        const double step = state.position - previous.position;
        const double bound =
            (std::fabs(state.velocity) > std::fabs(previous.velocity) ? std::fabs(state.velocity)
                                                                      : std::fabs(previous.velocity)) +
            limits.max_acceleration + limits.max_jerk + tolerance;
        if(std::fabs(step) > bound) {
            std::printf("FAIL %s continuity at cycle %lld (step=%.9f)\n", name,
                        static_cast<long long>(cycle), step);
            return 1;
        }
        previous = state;
    }

    const otg::State1D finish =
        otg::sample(profile, rt::CycleTick::from_cycles(profile.duration_cycles()));
    if(std::fabs(finish.position - to.position) > 1e-6 ||
       std::fabs(finish.velocity - to.velocity) > 1e-6 ||
       std::fabs(finish.acceleration - to.acceleration) > 1e-6) {
        std::printf("FAIL %s endpoint (p=%.9f v=%.9f a=%.9f)\n", name, finish.position,
                    finish.velocity, finish.acceleration);
        return 1;
    }
    return 0;
}

int check_case(const char *name, otg::State1D from, otg::Target1D to, otg::Limits1D limits)
{
    const rt::Result<otg::Profile1D> planned = otg::plan_time_optimal(from, to, limits);
    if(!planned) {
        std::printf("FAIL %s plan error=%d\n", name, static_cast<int>(planned.error()));
        return 1;
    }
    return verify_profile(name, planned.value(), from, to, limits);
}

int check_fixed_cases()
{
    const otg::Limits1D limits{3.0, 2.0, 2.0, 2.5};

    if(check_case("rest-to-rest", {0.0, 0.0, 0.0}, {8.0, 0.0, 0.0}, limits) != 0 ||
       check_case("rest-to-rest-negative", {2.0, 0.0, 0.0}, {-6.0, 0.0, 0.0}, limits) != 0 ||
       check_case("nonzero-entry", {0.0, 1.5, 0.0}, {10.0, 0.0, 0.0}, limits) != 0 ||
       check_case("nonzero-exit", {0.0, 0.0, 0.0}, {10.0, 1.0, 0.0}, limits) != 0 ||
       check_case("reverse-entry", {0.0, -2.0, 0.0}, {6.0, 0.0, 0.0}, limits) != 0 ||
       check_case("overshoot-return", {0.0, 2.9, 0.0}, {0.5, 0.0, 0.0}, limits) != 0 ||
       check_case("short-distance", {1.0, 0.1, 0.0}, {1.2, 0.0, 0.0}, limits) != 0 ||
       check_case("zero-distance", {3.0, 0.0, 0.0}, {3.0, 0.0, 0.0}, limits) != 0 ||
       check_case("velocity-transition-in-place", {0.0, 1.0, 0.0}, {0.0, -1.0, 0.0}, limits) !=
           0 ||
       check_case("cruise-at-limit", {0.0, 0.0, 0.0}, {200.0, 0.0, 0.0}, limits) != 0 ||
       check_case("takeover-accelerating", {0.0, 1.0, 1.5}, {8.0, 0.0, 0.0}, limits) != 0 ||
       check_case("takeover-decelerating", {0.0, 2.0, -1.8}, {6.0, 0.5, 0.0}, limits) != 0 ||
       check_case("takeover-reverse-accel", {0.0, -1.0, 1.0}, {-5.0, 0.0, 0.0}, limits) != 0 ||
       check_case("nightly-target-accel-38049",
                  {9.9142301780903317, 1.3051241193444292, 0.71593428623535083},
                  {-8.382270265925273, 0.63063432407347353, -0.46510880602642635},
                  limits) != 0) {
        return 1;
    }
    return 0;
}

int check_validation()
{
    const otg::Limits1D limits{3.0, 2.0, 2.0, 2.5};

    if(check_case("nonzero-target-accel-basic", {0.0, 0.0, 0.0}, {1.0, 0.0, 0.5}, limits) != 0) {
        return fail("nonzero target acceleration should be supported");
    }
    if(otg::plan_time_optimal({0.0, 0.0, 0.0}, {1.0, 0.0, 5.0}, limits).error() !=
       rt::ErrorCode::infeasible) {
        return fail("target acceleration above limit is infeasible");
    }
    if(otg::plan_time_optimal({0.0, 0.0, 0.0}, {1.0, 0.0, -5.0}, limits).error() !=
       rt::ErrorCode::infeasible) {
        return fail("target deceleration above limit is infeasible");
    }
    if(otg::plan_time_optimal({0.0, 0.0, 5.0}, {1.0, 0.0, 0.0}, limits).error() !=
       rt::ErrorCode::infeasible) {
        return fail("entry acceleration above limit is infeasible");
    }
    // Entry above the velocity limit decelerates into the envelope
    // (takeover by a tighter command).
    if(check_case("entry-above-limit", {0.0, 5.0, 0.0}, {30.0, 0.0, 0.0}, limits) != 0) {
        return fail("entry velocity above limit plans a deceleration entry");
    }
    if(otg::plan_time_optimal({0.0, 0.0, 0.0}, {1.0, 5.0, 0.0}, limits).error() !=
       rt::ErrorCode::infeasible) {
        return fail("target velocity above limit is infeasible");
    }
    if(otg::plan_time_optimal({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 1.0, 1.0}).error() !=
       rt::ErrorCode::invalid_argument) {
        return fail("non-positive limits rejected");
    }
    return 0;
}

int check_public_input_contracts()
{
    const otg::State1D from{0.0, 0.0, 0.0};
    const otg::Target1D to{1.0, 0.0, 0.0};
    const otg::Limits1D limits{3.0, 2.0, 2.0, 2.5};
    const auto plan_invalid = [&](otg::State1D candidate_from,
                                  otg::Target1D candidate_to,
                                  otg::Limits1D candidate_limits) {
        return otg::plan_time_optimal(candidate_from, candidate_to,
                                      candidate_limits).error() ==
               rt::ErrorCode::invalid_argument;
    };

    otg::State1D invalid_from = from;
    invalid_from.position = NAN;
    if(!plan_invalid(invalid_from, to, limits)) return fail("NaN entry position rejected");
    invalid_from = from;
    invalid_from.velocity = INFINITY;
    if(!plan_invalid(invalid_from, to, limits)) return fail("Inf entry velocity rejected");
    invalid_from = from;
    invalid_from.acceleration = NAN;
    if(!plan_invalid(invalid_from, to, limits)) return fail("NaN entry acceleration rejected");

    otg::Target1D invalid_to = to;
    invalid_to.position = INFINITY;
    if(!plan_invalid(from, invalid_to, limits)) return fail("Inf target position rejected");
    invalid_to = to;
    invalid_to.velocity = NAN;
    if(!plan_invalid(from, invalid_to, limits)) return fail("NaN target velocity rejected");
    invalid_to = to;
    invalid_to.acceleration = INFINITY;
    if(!plan_invalid(from, invalid_to, limits)) return fail("Inf target acceleration rejected");

    otg::Limits1D invalid_limits = limits;
    invalid_limits.max_velocity = NAN;
    if(!plan_invalid(from, to, invalid_limits)) return fail("NaN velocity limit rejected");
    invalid_limits = limits;
    invalid_limits.max_acceleration = INFINITY;
    if(!plan_invalid(from, to, invalid_limits)) return fail("Inf acceleration limit rejected");
    invalid_limits = limits;
    invalid_limits.max_deceleration = NAN;
    if(!plan_invalid(from, to, invalid_limits)) return fail("NaN deceleration limit rejected");
    invalid_limits = limits;
    invalid_limits.max_jerk = INFINITY;
    if(!plan_invalid(from, to, invalid_limits)) return fail("Inf jerk limit rejected");
    invalid_limits = limits;
    invalid_limits.max_acceleration = 0.0;
    if(!plan_invalid(from, to, invalid_limits)) return fail("zero acceleration limit rejected");
    invalid_limits = limits;
    invalid_limits.max_deceleration = -1.0;
    if(!plan_invalid(from, to, invalid_limits)) return fail("negative deceleration limit rejected");
    invalid_limits = limits;
    invalid_limits.max_jerk = 0.0;
    if(!plan_invalid(from, to, invalid_limits)) return fail("zero jerk limit rejected");

    const auto fixed_invalid = [&](otg::State1D candidate_from,
                                   otg::Target1D candidate_to,
                                   otg::Limits1D candidate_limits,
                                   std::int64_t cycles) {
        return otg::solve_fixed_time(candidate_from, candidate_to,
                                     candidate_limits, cycles).error() ==
               rt::ErrorCode::invalid_argument;
    };
    if(!fixed_invalid(from, to, limits, 0) ||
       !fixed_invalid(from, to, limits, -1)) {
        return fail("fixed-time rejects non-positive duration");
    }
    invalid_from = from;
    invalid_from.position = NAN;
    if(!fixed_invalid(invalid_from, to, limits, 10))
        return fail("fixed-time rejects non-finite entry");
    invalid_to = to;
    invalid_to.velocity = INFINITY;
    if(!fixed_invalid(from, invalid_to, limits, 10))
        return fail("fixed-time rejects non-finite target");
    invalid_limits = limits;
    invalid_limits.max_velocity = 0.0;
    if(!fixed_invalid(from, to, invalid_limits, 10))
        return fail("fixed-time rejects invalid limits");
    for(int field = 0; field < 3; ++field) {
        invalid_from = from;
        double *values[] = {&invalid_from.position, &invalid_from.velocity,
                            &invalid_from.acceleration};
        *values[field] = NAN;
        if(!fixed_invalid(invalid_from, to, limits, 10))
            return fail("fixed-time rejects each non-finite entry field");
        invalid_to = to;
        double *targets[] = {&invalid_to.position, &invalid_to.velocity,
                             &invalid_to.acceleration};
        *targets[field] = NAN;
        if(!fixed_invalid(from, invalid_to, limits, 10))
            return fail("fixed-time rejects each non-finite target field");
    }
    for(int field = 0; field < 4; ++field) {
        invalid_limits = limits;
        double *values[] = {&invalid_limits.max_velocity,
                            &invalid_limits.max_acceleration,
                            &invalid_limits.max_deceleration,
                            &invalid_limits.max_jerk};
        *values[field] = 0.0;
        if(!fixed_invalid(from, to, invalid_limits, 10))
            return fail("fixed-time rejects each non-positive limit");
    }
    if(otg::solve_fixed_time(from, {1.0, 0.0, 5.0}, limits, 100).error() !=
       rt::ErrorCode::infeasible) {
        return fail("fixed-time propagates infeasible target state");
    }

    const auto verify_fixed_from_optimal = [&](const char *name,
                                               otg::State1D dynamic_from,
                                               otg::Target1D dynamic_to) {
        const rt::Result<otg::Profile1D> optimal =
            otg::plan_time_optimal(dynamic_from, dynamic_to, limits);
        if(!optimal) return fail(name);
        const std::int64_t cycles = optimal.value().duration_cycles() + 8;
        const rt::Result<otg::Profile1D> fixed =
            otg::solve_fixed_time(dynamic_from, dynamic_to, limits, cycles);
        if(!fixed || fixed.value().duration_cycles() != cycles)
            return fail(name);
        return verify_profile(name, fixed.value(), dynamic_from, dynamic_to, limits);
    };
    if(verify_fixed_from_optimal("fixed zero-distance velocity reversal",
                                 {2.0, 1.0, 0.0}, {2.0, -1.0, 0.0}) != 0 ||
       verify_fixed_from_optimal("fixed zero-distance acceleration transition",
                                 {2.0, 0.0, 1.0}, {2.0, 0.0, -1.0}) != 0 ||
       verify_fixed_from_optimal("fixed target opposes displacement",
                                 {0.0, 1.0, 0.0}, {-2.0, -1.0, 0.0}) != 0) {
        return 1;
    }
    return 0;
}

int check_nonzero_target_accel_cases()
{
    const otg::Limits1D limits{3.0, 2.0, 2.0, 2.5};

    if(check_case("rest-to-accel", {0.0, 0.0, 0.0}, {8.0, 0.0, 1.5}, limits) != 0 ||
       check_case("rest-to-decel", {0.0, 0.0, 0.0}, {8.0, 0.0, -1.5}, limits) != 0 ||
       check_case("accel-to-decel", {0.0, 0.0, 1.5}, {8.0, 0.0, -1.0}, limits) != 0 ||
       check_case("matching-accel", {0.0, 1.0, 1.0}, {10.0, 2.0, 1.0}, limits) != 0 ||
       check_case("reverse-target-accel", {0.0, 0.0, 0.0}, {5.0, -1.0, -1.5}, limits) != 0 ||
       check_case("target-at-amax", {0.0, 0.0, 0.0}, {20.0, 0.0, 2.0}, limits) != 0 ||
       check_case("target-at-dmax", {0.0, 0.0, 0.0}, {-10.0, 0.0, -2.0}, limits) != 0 ||
       check_case("accel-same-sign", {0.0, 1.0, 1.0}, {10.0, 1.0, 0.5}, limits) != 0 ||
       check_case("cruise-with-at", {0.0, 0.0, 0.0}, {200.0, 1.0, 1.0}, limits) != 0 ||
       check_case("short-with-at", {1.0, 0.5, 0.0}, {1.5, 0.5, 1.0}, limits) != 0 ||
       check_case("a0-and-at", {0.0, 1.0, 1.5}, {15.0, 0.5, -1.0}, limits) != 0 ||
       check_case("zero-distance-at", {3.0, 0.0, 0.0}, {3.0, 0.0, 1.0}, limits) != 0) {
        return 1;
    }
    return 0;
}

int check_pin_boundary_cases()
{
    const otg::Limits1D lim{3.0, 2.0, 2.0, 2.5};

    if(// v0 at exact +v_max
       check_case("pin-v0-vmax", {0.0, 3.0, 0.0}, {20.0, 0.0, 0.0}, lim) != 0 ||
       // vt at exact +v_max
       check_case("pin-vt-vmax", {0.0, 0.0, 0.0}, {20.0, 3.0, 0.0}, lim) != 0 ||
       // both at +v_max
       check_case("pin-both-vmax", {0.0, 3.0, 0.0}, {30.0, 3.0, 0.0}, lim) != 0 ||
       // v0 at -v_max, vt at +v_max (reversal at limits)
       check_case("pin-reverse-limits", {0.0, -3.0, 0.0}, {0.0, 3.0, 0.0}, lim) != 0 ||
       // a0 at exact +a_max
       check_case("pin-a0-amax", {0.0, 0.0, 2.0}, {10.0, 0.0, 0.0}, lim) != 0 ||
       // a0 at exact -d_max
       check_case("pin-a0-dmax", {0.0, 2.0, -2.0}, {10.0, 0.0, 0.0}, lim) != 0 ||
       // at at exact a_max with vt at v_max (v_eff fallback path)
       check_case("pin-at-vt-limits", {0.0, 0.0, 0.0}, {20.0, 3.0, 2.0}, lim) != 0 ||
       // at at exact a_max with vt=0 (pure targeting ramp)
       check_case("pin-at-amax-vt0", {0.0, 0.0, 0.0}, {10.0, 0.0, 2.0}, lim) != 0 ||
       // a0 at a_max and at at -d_max simultaneously
       check_case("pin-a0-at-opposite", {0.0, 0.0, 2.0}, {15.0, 0.0, -2.0}, lim) != 0 ||
       // v0 at v_max with at != 0 (targeting ramp from cruise)
       check_case("pin-v0max-with-at", {0.0, 3.0, 0.0}, {30.0, 1.0, 1.5}, lim) != 0 ||
       // zero distance, opposite velocities at limits
       check_case("pin-zero-dist-rev", {5.0, 3.0, 0.0}, {5.0, -3.0, 0.0}, lim) != 0 ||
       // very short distance at velocity limits
       check_case("pin-short-at-vlim", {0.0, 2.9, 0.0}, {0.1, 2.8, 0.0}, lim) != 0) {
        return 1;
    }
    return 0;
}

int check_fuzz_nonzero_target_accel(int iterations)
{
    Lcg rng{0xA1C0A1C0u};
    const otg::Limits1D limits{3.0, 2.0, 2.0, 2.5};

    for(int i = 0; i < iterations; ++i) {
        const otg::State1D from{rng.range(-10.0, 10.0), rng.range(-2.0, 2.0),
                                rng.range(-1.8, 1.8)};
        const double at_sign = rng.range(0.0, 1.0) > 0.5 ? 1.0 : -1.0;
        const double at_bound = at_sign > 0 ? limits.max_acceleration : limits.max_deceleration;
        const double at = at_sign * rng.range(0.1, 0.95) * at_bound;
        const otg::Target1D to{rng.range(-10.0, 10.0), rng.range(-2.0, 2.0), at};

        const rt::Result<otg::Profile1D> planned = otg::plan_time_optimal(from, to, limits);
        if(!planned) {
            std::printf("FAIL fuzz-nonzero-at i=%d error=%d\n", i,
                        static_cast<int>(planned.error()));
            return 1;
        }
        if(verify_profile("fuzz-nonzero-at", planned.value(), from, to, limits) != 0) {
            std::printf("  seed=0x%08X i=%d from=(%.4f,%.4f,%.4f) to=(%.4f,%.4f,%.4f)\n",
                        rng.state, i, from.position, from.velocity, from.acceleration,
                        to.position, to.velocity, to.acceleration);
            return 1;
        }
    }
    std::printf("nonzero-target-accel fuzz: %d cases\n", iterations);
    return 0;
}

// Randomized cross-check against the baseline feasible planner: the
// time-optimal profile must respect the same contract and must not be slower.
int check_fuzz_against_baseline(int iterations)
{
    Lcg rng{};
    const otg::Limits1D limits{3.0, 2.0, 2.0, 2.5};
    long long optimal_total = 0;
    long long baseline_total = 0;

    for(int i = 0; i < iterations; ++i) {
        // The velocity/acceleration ranges keep the zeroing-ramp exit velocity
        // inside the envelope, so every sampled case must plan successfully.
        const otg::State1D from{rng.range(-10.0, 10.0), rng.range(-2.0, 2.0),
                                rng.range(-1.8, 1.8)};
        const otg::Target1D to{rng.range(-10.0, 10.0), rng.range(-2.0, 2.0), 0.0};

        const rt::Result<otg::Profile1D> optimal = otg::plan_time_optimal(from, to, limits);
        if(!optimal) {
            std::printf("FAIL fuzz seed=0x%08X iteration=%d plan error=%d\n", rng.state, i,
                        static_cast<int>(optimal.error()));
            return 1;
        }
        if(verify_profile("fuzz", optimal.value(), from, to, limits) != 0) {
            std::printf("FAIL fuzz seed=0x%08X iteration=%d\n", rng.state, i);
            return 1;
        }
        optimal_total += optimal.value().duration_cycles();

        const rt::Result<otg::Profile1D> baseline = otg::plan(from, to, limits);
        if(baseline) {
            baseline_total += baseline.value().duration_cycles();
            if(optimal.value().duration_cycles() > baseline.value().duration_cycles()) {
                std::printf("FAIL fuzz seed=0x%08X iteration=%d optimality (%lld > %lld)\n",
                            rng.state, i,
                            static_cast<long long>(optimal.value().duration_cycles()),
                            static_cast<long long>(baseline.value().duration_cycles()));
                return 1;
            }
        }
    }

    std::printf("time-optimal fuzz: %d cases, total cycles %lld vs baseline %lld (%.1f%%)\n",
                iterations, optimal_total, baseline_total,
                baseline_total > 0 ? 100.0 * static_cast<double>(optimal_total) /
                                         static_cast<double>(baseline_total)
                                   : 0.0);
    return 0;
}

// Quality gate for the nonzero-target-velocity cruise regime (found during
// A4): the selected profile must be near time-optimal, not the pathological
// residue-burning correction, and must not reverse when a forward-only
// solution exists.
int check_case_quality(const char *name,
                       otg::State1D from,
                       otg::Target1D to,
                       otg::Limits1D limits)
{
    const rt::Result<otg::Profile1D> planned = otg::plan_time_optimal(from, to, limits);
    if(!planned) {
        std::printf("FAIL %s plan error=%d\n", name, static_cast<int>(planned.error()));
        return 1;
    }
    if(verify_profile(name, planned.value(), from, to, limits) != 0) {
        return 1;
    }

    // Duration sanity: cruise time plus a generous ramp allowance.
    const double distance = std::fabs(to.position - from.position);
    const double ramp_allowance =
        2.0 * (limits.max_velocity / (limits.max_acceleration < limits.max_deceleration
                                          ? limits.max_acceleration
                                          : limits.max_deceleration) +
               limits.max_acceleration / limits.max_jerk + 8.0);
    const double bound = 1.25 * distance / limits.max_velocity + ramp_allowance;
    if(static_cast<double>(planned.value().duration_cycles()) > bound) {
        std::printf("FAIL %s near-optimal duration (%lld > bound %.0f)\n", name,
                    static_cast<long long>(planned.value().duration_cycles()), bound);
        return 1;
    }

    // Forward-only: with non-negative boundary velocities and enough distance
    // the optimal profile never reverses.
    if(from.velocity >= 0.0 && to.velocity >= 0.0 &&
       to.position >= from.position +
                          otg::detail::ramp_chain_distance(from.velocity, 0.0, to.velocity,
                                                           limits)) {
        for(std::int64_t cycle = 0; cycle <= planned.value().duration_cycles(); ++cycle) {
            const otg::State1D state =
                otg::sample(planned.value(), rt::CycleTick::from_cycles(cycle));
            if(state.velocity < -1e-7) {
                std::printf("FAIL %s reverse motion at cycle %lld (v=%.9f)\n", name,
                            static_cast<long long>(cycle), state.velocity);
                return 1;
            }
        }
    }
    return 0;
}

int check_nonzero_target_velocity_quality()
{
    // The A4-found pathological case: tiny limits, target velocity at 99% of
    // the limit — previously planned 317 cycles with transient reverse motion
    // (optimum is ~100).
    if(check_case_quality("a4-blend-handover", {0.0152, 0.002, 0.0004},
                          {1.597, 0.0198, 0.0},
                          {0.02, 0.0004, 0.0004, 0.0004}) != 0) {
        return 1;
    }
    const otg::Limits1D limits{3.0, 2.0, 2.0, 2.5};
    // Target velocity exactly at the limit.
    if(check_case_quality("exit-at-vmax", {0.0, 0.0, 0.0}, {50.0, 3.0, 0.0}, limits) != 0) {
        return 1;
    }
    // Target velocity within 0.3% of the limit.
    if(check_case_quality("exit-near-vmax", {0.0, 0.5, 0.0}, {60.0, 2.99, 0.0}, limits) != 0) {
        return 1;
    }
    // Nonzero entry acceleration into a nonzero-velocity handover.
    if(check_case_quality("takeover-into-handover", {0.0, 1.0, 1.5}, {40.0, 2.5, 0.0},
                          limits) != 0) {
        return 1;
    }
    return 0;
}

// Quality gate for the ramp-splitting bump zone (found during B9): with both
// boundary velocities same-signed and d_direct < distance < d_at_vmax, the
// chain distance D(vc) is NOT monotone across [-vmax, vmax] — splitting the
// direct ramp adds jerk phases and extra distance — so a global bisection can
// land on a spurious crossing (e.g. a negative cruise velocity for a short
// forward move) and every fast candidate degenerates. The optimum is a small
// hump above the faster boundary velocity: bounded by ramping all the way to
// vmax and back.
// require_forward asserts the tracking-representative shape (no reversal);
// the solver's own contract allows overshoot-and-return, so the randomized
// tier only enforces the duration sanity that the B9 defect violated.
int check_bump_zone_case(const char *name,
                         otg::State1D from,
                         otg::Target1D to,
                         otg::Limits1D limits,
                         bool require_forward)
{
    const rt::Result<otg::Profile1D> planned = otg::plan_time_optimal(from, to, limits);
    if(!planned) {
        std::printf("FAIL %s plan error=%d\n", name, static_cast<int>(planned.error()));
        return 1;
    }
    if(verify_profile(name, planned.value(), from, to, limits) != 0) {
        return 1;
    }

    const double direction = to.position >= from.position ? 1.0 : -1.0;
    const double peak = direction * limits.max_velocity;
    const double worst_ramps =
        otg::detail::ramp_between(from.velocity, peak, limits).duration +
        otg::detail::ramp_between(peak, to.velocity, limits).duration;
    const double zeroing =
        from.acceleration != 0.0
            ? std::ceil(std::fabs(from.acceleration) / limits.max_jerk)
            : 0.0;
    const double bound = worst_ramps + zeroing + 12.0;
    if(static_cast<double>(planned.value().duration_cycles()) > bound) {
        std::printf("FAIL %s bump-zone duration (%lld > bound %.0f)\n", name,
                    static_cast<long long>(planned.value().duration_cycles()), bound);
        return 1;
    }

    // Same-signed forward boundaries with forward distance must never reverse.
    if(require_forward && from.velocity >= 0.0 && to.velocity >= 0.0 &&
       to.position >= from.position) {
        for(std::int64_t cycle = 0; cycle <= planned.value().duration_cycles(); ++cycle) {
            const otg::State1D state =
                otg::sample(planned.value(), rt::CycleTick::from_cycles(cycle));
            if(state.velocity < -1e-7) {
                std::printf("FAIL %s bump-zone reverse at cycle %lld (v=%.9f)\n", name,
                            static_cast<long long>(cycle), state.velocity);
                return 1;
            }
        }
    }
    return 0;
}

int check_bump_zone_quality()
{
    // The B9 stream-tracking case: deceleration takeover, target slightly
    // beyond the direct-ramp distance. The old global bisection selected a
    // negative cruise velocity and the plan degenerated to a 68-cycle brake
    // arc (optimum ~20).
    if(check_bump_zone_case("stream-takeover-bump", {41.0495, 0.3794, -0.00944},
                            {46.4, 0.2, 0.0}, {0.4, 0.02, 0.02, 0.005}, true) != 0) {
        return 1;
    }
    // Same zone with a zero entry acceleration.
    if(check_bump_zone_case("bump-zero-accel", {0.0, 0.37, 0.0}, {4.6, 0.2, 0.0},
                            {0.4, 0.02, 0.02, 0.005}, true) != 0) {
        return 1;
    }
    // Zero-target-velocity takeover in the bump zone (stopping distance just
    // below the travel distance).
    if(check_bump_zone_case("bump-to-rest", {0.0, 0.37, 0.0}, {4.5, 0.0, 0.0},
                            {0.4, 0.02, 0.02, 0.005}, true) != 0) {
        return 1;
    }
    return 0;
}

// Randomized tier for the bump zone: same-signed boundary velocities with the
// distance sampled strictly between d_direct and d_at_vmax.
int check_fuzz_bump_zone(int iterations)
{
    Lcg rng{0xB09B09B0u};
    const otg::Limits1D limits{3.0, 2.0, 2.0, 2.5};
    int exercised = 0;
    for(int i = 0; i < iterations; ++i) {
        const double v0 = rng.range(0.05, 2.5);
        const double vt = rng.range(0.05, 2.5);
        const otg::State1D from{rng.range(-10.0, 10.0), v0, 0.0};
        const double d_direct = otg::detail::ramp_between(v0, vt, limits).distance;
        const double d_at_vmax =
            otg::detail::ramp_chain_distance(v0, limits.max_velocity, vt, limits);
        if(d_at_vmax <= d_direct + 1e-9) {
            continue;
        }
        const double fraction = rng.range(0.05, 0.95);
        const otg::Target1D to{from.position + d_direct + fraction * (d_at_vmax - d_direct),
                               vt, 0.0};
        if(check_bump_zone_case("fuzz-bump-zone", from, to, limits, false) != 0) {
            std::printf("FAIL bump-zone fuzz seed=0x%08X iteration=%d\n", rng.state, i);
            return 1;
        }
        ++exercised;
    }
    std::printf("bump-zone fuzz: %d cases exercised\n", exercised);
    return 0;
}

// Randomized quality tier for cruise-regime nonzero target velocities.
int check_fuzz_nonzero_target(int iterations)
{
    Lcg rng{0x51D3B00Fu};
    const otg::Limits1D limits{3.0, 2.0, 2.0, 2.5};
    for(int i = 0; i < iterations; ++i) {
        const double v0 = rng.range(0.0, 2.0);
        const double vt = rng.range(0.2, 2.995);
        const otg::State1D from{rng.range(-10.0, 10.0), v0, 0.0};
        const double reach =
            otg::detail::ramp_chain_distance(v0, limits.max_velocity, vt, limits);
        const otg::Target1D to{from.position + reach + rng.range(5.0, 400.0), vt, 0.0};

        if(check_case_quality("fuzz-nonzero-target", from, to, limits) != 0) {
            std::printf("FAIL nonzero-target fuzz seed=0x%08X iteration=%d\n", rng.state, i);
            return 1;
        }
    }
    std::printf("nonzero-target fuzz: %d cruise-regime cases\n", iterations);
    return 0;
}

// --- solve_fixed_time tests ---

int check_fixed_time_basic()
{
    const otg::Limits1D limits{3.0, 2.0, 2.0, 2.5};

    // Helper: verify a fixed-time profile.
    const auto verify_ft = [&](const char *name, otg::State1D from,
                               otg::Target1D to, const otg::Limits1D &lim,
                               std::int64_t target_cycles) -> int {
        const rt::Result<otg::Profile1D> result =
            otg::solve_fixed_time(from, to, lim, target_cycles);
        if(!result) {
            std::printf("FAIL %s: solve_fixed_time error=%d\n", name,
                        static_cast<int>(result.error()));
            return 1;
        }
        const otg::Profile1D &p = result.value();
        if(p.duration_cycles() != target_cycles) {
            std::printf("FAIL %s: duration %lld != target %lld\n", name,
                        static_cast<long long>(p.duration_cycles()),
                        static_cast<long long>(target_cycles));
            return 1;
        }
        return verify_profile(name, p, from, to, lim);
    };

    // T = T_min: should return the optimal profile.
    {
        const otg::State1D from{0.0, 0.0, 0.0};
        const otg::Target1D to{10.0, 0.0, 0.0};
        const rt::Result<otg::Profile1D> opt =
            otg::plan_time_optimal(from, to, limits);
        if(!opt) return fail("opt plan failed");
        if(verify_ft("ft-at-tmin", from, to, limits,
                     opt.value().duration_cycles()) != 0)
            return 1;
    }

    // T = T_min + 1: one extra cycle.
    {
        const otg::State1D from{0.0, 0.0, 0.0};
        const otg::Target1D to{10.0, 0.0, 0.0};
        const rt::Result<otg::Profile1D> opt =
            otg::plan_time_optimal(from, to, limits);
        if(!opt) return fail("opt plan failed");
        if(verify_ft("ft-tmin-plus-1", from, to, limits,
                     opt.value().duration_cycles() + 1) != 0)
            return 1;
    }

    // T = 2 * T_min: double the optimal time (single quintic likely works).
    {
        const otg::State1D from{0.0, 0.0, 0.0};
        const otg::Target1D to{10.0, 0.0, 0.0};
        const rt::Result<otg::Profile1D> opt =
            otg::plan_time_optimal(from, to, limits);
        if(!opt) return fail("opt plan failed");
        if(verify_ft("ft-double-tmin", from, to, limits,
                     2 * opt.value().duration_cycles()) != 0)
            return 1;
    }

    // Nonzero target velocity.
    {
        const otg::State1D from{0.0, 0.0, 0.0};
        const otg::Target1D to{20.0, 2.0, 0.0};
        const rt::Result<otg::Profile1D> opt =
            otg::plan_time_optimal(from, to, limits);
        if(!opt) return fail("opt plan failed");
        if(verify_ft("ft-nonzero-vt", from, to, limits,
                     opt.value().duration_cycles() + 5) != 0)
            return 1;
    }

    // Nonzero entry acceleration.
    {
        const otg::State1D from{0.0, 1.0, 1.5};
        const otg::Target1D to{15.0, 0.0, 0.0};
        const rt::Result<otg::Profile1D> opt =
            otg::plan_time_optimal(from, to, limits);
        if(!opt) return fail("opt plan failed");
        if(verify_ft("ft-nonzero-a0", from, to, limits,
                     opt.value().duration_cycles() + 3) != 0)
            return 1;
    }

    // Nonzero target acceleration.
    {
        const otg::State1D from{0.0, 0.0, 0.0};
        const otg::Target1D to{10.0, 1.0, 1.0};
        const rt::Result<otg::Profile1D> opt =
            otg::plan_time_optimal(from, to, limits);
        if(!opt) return fail("opt plan failed");
        if(verify_ft("ft-nonzero-at", from, to, limits,
                     opt.value().duration_cycles() + 4) != 0)
            return 1;
    }

    // Reverse direction.
    {
        const otg::State1D from{10.0, 0.0, 0.0};
        const otg::Target1D to{0.0, 0.0, 0.0};
        const rt::Result<otg::Profile1D> opt =
            otg::plan_time_optimal(from, to, limits);
        if(!opt) return fail("opt plan failed");
        if(verify_ft("ft-reverse", from, to, limits,
                     opt.value().duration_cycles() + 10) != 0)
            return 1;
    }

    // Long fixed-time rendezvous with nonzero endpoint accelerations. The
    // direct quintic and short-profile candidates cannot satisfy this state;
    // the cruise/ramp construction must preserve the full endpoint contract.
    {
        const otg::Limits1D multiphase_limits{
            2.256943205184573, 3.7310100034320794,
            3.7310100034320794, 0.98312819876087354};
        const otg::State1D from{-1.1324699777161484,
                                -0.54192425874882288,
                                2.3156714872936544};
        const otg::Target1D to{5.3495609122731835,
                               1.9703988783284589,
                               1.6895544973892977};
        if(verify_ft("ft-multiphase-rendezvous", from, to,
                     multiphase_limits, 262) != 0)
            return 1;
    }

    // Zero-cruise fallback: every sign-correct cruise candidate fails, while
    // the pure ramp chain plus exact correction satisfies the short rendezvous.
    {
        const otg::Limits1D zero_cruise_limits{
            6.2804649130637928, 1.6357425016773797,
            1.6357425016773797, 1.3780019888403898};
        const otg::State1D from{9.4186027187090247,
                                -2.1716399927411132,
                                -1.412106117258801};
        const otg::Target1D to{-23.430258653713537,
                               -6.1681080710883558,
                               0.34985703444682148};
        if(verify_ft("ft-zero-cruise-rendezvous", from, to,
                     zero_cruise_limits, 43) != 0)
            return 1;
    }

    // Overshoot-and-return fallback: reaching the endpoint state at the
    // requested cycle requires an initial cruise opposite the net distance.
    {
        const otg::Limits1D overshoot_limits{
            5.9524489239437006, 2.2826188759581529,
            2.2826188759581529, 2.4943457967591187};
        const otg::State1D from{-12.332406727840597,
                                4.2023361494014031,
                                1.5400203272720856};
        const otg::Target1D to{14.303979387476415,
                               5.8051131478075595,
                               -0.43131590912157608};
        if(verify_ft("ft-overshoot-return-rendezvous", from, to,
                     overshoot_limits, 39) != 0)
            return 1;
    }

    struct FixedCandidateCase {
        const char *name;
        otg::State1D from;
        otg::Target1D to;
        otg::Limits1D limits;
        std::int64_t cycles;
    };
    const FixedCandidateCase candidate_cases[] = {
        {"ft-zeroing-direct-quintic",
         {1.1231679423373153, 1.2196521868312959, 0.36289031978639591},
         {4.6689710449242643, -0.98730353729434384, 0.13738251377307598},
         {4.5734543241336088, 0.41333147742713217,
          0.41333147742713217, 1.1443204312678237}, 11},
        {"ft-three-cubic",
         {-9.7945857654614805, -2.6720573932407441, 1.4600276351608086},
         {-6.8343913305067954, 0.33167569628736077, 0.40320085098393943},
         {3.6665111682038907, 2.1813911778738833,
          2.1813911778738833, 0.44963412353164689}, 10},
        {"ft-four-cubic",
         {9.3100031500447322, 0.62685514812410159, 2.0123917090292278},
         {-7.8520831267531737, -1.9414647376680245, -0.67383615099008221},
         {2.9565309028714752, 2.0943401326440818,
          2.0943401326440818, 1.0110346705156408}, 18},
        {"ft-quintic-cubic",
         {-7.8268870769583483, -1.8799089638906255, 0.87846122864310427},
         {8.4005031185803158, -2.8123516069621166, 0.11767404731308657},
         {4.7571491007438285, 1.8114664985205005,
          1.8114664985205005, 1.2681774382764308}, 12},
    };
    for(const FixedCandidateCase &candidate : candidate_cases) {
        if(verify_ft(candidate.name, candidate.from, candidate.to,
                     candidate.limits, candidate.cycles) != 0)
            return 1;
    }

    // T far below physical minimum: should return infeasible.
    {
        const otg::State1D from{0.0, 0.0, 0.0};
        const otg::Target1D to{10.0, 0.0, 0.0};
        const rt::Result<otg::Profile1D> result =
            otg::solve_fixed_time(from, to, limits, 1);
        if(result) {
            return fail("ft-too-short should be infeasible");
        }
    }

    // T = T_min - 1: multi-cubic may find a valid profile below quintic T_min.
    {
        const otg::State1D from{0.0, 0.0, 0.0};
        const otg::Target1D to{10.0, 0.0, 0.0};
        const rt::Result<otg::Profile1D> opt =
            otg::plan_time_optimal(from, to, limits);
        if(!opt) return fail("opt plan failed");
        const rt::Result<otg::Profile1D> result =
            otg::solve_fixed_time(from, to, limits,
                                  opt.value().duration_cycles() - 1);
        if(result) {
            const auto fin = otg::sample(result.value(),
                rt::CycleTick::from_cycles(result.value().duration_cycles()));
            if(std::fabs(fin.position - to.position) > 1e-9 ||
               std::fabs(fin.velocity - to.velocity) > 1e-9)
                return fail("ft-below-tmin endpoint error");
        }
    }

    // Large T (10x optimal): single quintic path.
    {
        const otg::State1D from{0.0, 1.0, 0.0};
        const otg::Target1D to{5.0, -1.0, 0.0};
        const rt::Result<otg::Profile1D> opt =
            otg::plan_time_optimal(from, to, limits);
        if(!opt) return fail("opt plan failed");
        if(verify_ft("ft-large-T", from, to, limits,
                     10 * opt.value().duration_cycles()) != 0)
            return 1;
    }

    std::printf("solve_fixed_time basic: OK\n");
    return 0;
}

int check_fixed_time_short_profile()
{
    const otg::Limits1D lim{3.0, 2.0, 2.0, 2.5};

    const auto verify_ft = [&](const char *name, otg::State1D from,
                               otg::Target1D to, std::int64_t target) -> int {
        const rt::Result<otg::Profile1D> result =
            otg::solve_fixed_time(from, to, lim, target);
        if(!result) {
            std::printf("FAIL %s: solve_fixed_time error=%d\n", name,
                        static_cast<int>(result.error()));
            return 1;
        }
        if(result.value().duration_cycles() != target) {
            std::printf("FAIL %s: duration %lld != target %lld\n", name,
                        static_cast<long long>(result.value().duration_cycles()),
                        static_cast<long long>(target));
            return 1;
        }
        int rc = verify_profile(name, result.value(), from, to, lim);
        if(rc != 0) return rc;
        const otg::State1D finish = otg::sample(
            result.value(),
            rt::CycleTick::from_cycles(result.value().duration_cycles()));
        if(std::fabs(finish.position - to.position) > 1e-9 ||
           std::fabs(finish.velocity - to.velocity) > 1e-9 ||
           std::fabs(finish.acceleration - to.acceleration) > 1e-9) {
            std::printf("FAIL %s T43 ep=%.2e ev=%.2e ea=%.2e\n", name,
                        std::fabs(finish.position - to.position),
                        std::fabs(finish.velocity - to.velocity),
                        std::fabs(finish.acceleration - to.acceleration));
            return 1;
        }
        return 0;
    };

    if(verify_ft("short-3cubic-1",
                 {4.291401590, -1.727409789, -0.271236005},
                 {-0.752272585, -1.116843684, 1.226577094}, 4) != 0 ||
       verify_ft("short-3cubic-2",
                 {-4.704778018, -0.427996515, 1.280746636},
                 {-3.493035626, 0.730142466, -1.074662344}, 5) != 0 ||
       verify_ft("short-3cubic-3",
                 {-6.024168737, -0.735716093, -0.875860967},
                 {-8.493271146, -0.101226114, 1.408505554}, 4) != 0 ||
       verify_ft("short-3cubic-4",
                 {-8.691380616, 0.136316266, 1.165097326},
                 {-6.638704744, 0.894145115, -0.560010216}, 5) != 0 ||
       verify_ft("short-4cubic-5",
                 {4.320893947, -1.771252201, -1.472196077},
                 {-2.112991324, -1.980602211, 0.138525667}, 5) != 0 ||
       verify_ft("short-3cubic-6",
                 {-9.284109161, 1.973558113, 1.208912068},
                 {-2.476291685, 0.679574412, -1.269371879}, 6) != 0 ||
       verify_ft("short-3cubic-7",
                 {-8.197958021, 1.979704230, -0.502585022},
                 {-3.372841148, 1.037739357, -1.376086989}, 5) != 0 ||
       verify_ft("short-hybrid-8",
                 {-4.763297553, -0.051817595, -0.625082527},
                 {-6.230770304, -0.502296019, 1.484631336}, 3) != 0) {
        return 1;
    }

    std::printf("solve_fixed_time short-profile regressions: OK\n");
    return 0;
}

int check_fixed_time_tight_fuzz(int iterations)
{
    Lcg rng{0xFEED1234u};
    const otg::Limits1D limits{3.0, 2.0, 2.0, 2.5};
    int solved = 0;

    for(int i = 0; i < iterations; ++i) {
        const otg::State1D from{rng.range(-10.0, 10.0), rng.range(-2.0, 2.0),
                                rng.range(-1.8, 1.8)};
        const double at_sign = rng.range(0.0, 1.0) > 0.5 ? 1.0 : -1.0;
        const double at_bound =
            at_sign > 0 ? limits.max_acceleration : limits.max_deceleration;
        const double at = at_sign * rng.range(0.0, 0.9) * at_bound;
        const otg::Target1D to{rng.range(-10.0, 10.0), rng.range(-2.0, 2.0),
                                at};

        const rt::Result<otg::Profile1D> opt =
            otg::plan_time_optimal(from, to, limits);
        if(!opt) continue;

        const std::int64_t target = opt.value().duration_cycles() + 1;
        const rt::Result<otg::Profile1D> result =
            otg::solve_fixed_time(from, to, limits, target);
        if(!result) {
            std::printf("FAIL tight-fuzz i=%d error=%d t_min=%lld target=%lld\n",
                        i, static_cast<int>(result.error()),
                        static_cast<long long>(opt.value().duration_cycles()),
                        static_cast<long long>(target));
            std::printf("  from=(%.9f,%.9f,%.9f) to=(%.9f,%.9f,%.9f)\n",
                        from.position, from.velocity, from.acceleration,
                        to.position, to.velocity, to.acceleration);
            return 1;
        }
        if(result.value().duration_cycles() != target) {
            std::printf("FAIL tight-fuzz i=%d duration %lld != %lld\n", i,
                        static_cast<long long>(result.value().duration_cycles()),
                        static_cast<long long>(target));
            return 1;
        }
        if(verify_profile("tight-fuzz", result.value(), from, to, limits) != 0) {
            std::printf("  i=%d from=(%.9f,%.9f,%.9f) to=(%.9f,%.9f,%.9f) "
                        "target=%lld\n",
                        i, from.position, from.velocity, from.acceleration,
                        to.position, to.velocity, to.acceleration,
                        static_cast<long long>(target));
            return 1;
        }
        const otg::State1D finish = otg::sample(
            result.value(),
            rt::CycleTick::from_cycles(result.value().duration_cycles()));
        if(std::fabs(finish.position - to.position) > 1e-9 ||
           std::fabs(finish.velocity - to.velocity) > 1e-9 ||
           std::fabs(finish.acceleration - to.acceleration) > 1e-9) {
            std::printf("FAIL tight-fuzz T43 i=%d ep=%.2e ev=%.2e ea=%.2e\n",
                        i,
                        std::fabs(finish.position - to.position),
                        std::fabs(finish.velocity - to.velocity),
                        std::fabs(finish.acceleration - to.acceleration));
            return 1;
        }
        ++solved;
    }
    std::printf("solve_fixed_time tight fuzz (extra=1): %d/%d cases\n",
                solved, iterations);
    return 0;
}

int check_fixed_time_fuzz(int iterations)
{
    Lcg rng{0xF1AED};
    const otg::Limits1D limits{3.0, 2.0, 2.0, 2.5};
    double worst_p = 0.0, worst_v = 0.0, worst_a = 0.0;

    for(int i = 0; i < iterations; ++i) {
        const otg::State1D from{rng.range(-10.0, 10.0), rng.range(-2.0, 2.0),
                                rng.range(-1.8, 1.8)};
        const double at_sign = rng.range(0.0, 1.0) > 0.5 ? 1.0 : -1.0;
        const double at_bound =
            at_sign > 0 ? limits.max_acceleration : limits.max_deceleration;
        const double at = at_sign * rng.range(0.0, 0.9) * at_bound;
        const otg::Target1D to{rng.range(-10.0, 10.0), rng.range(-2.0, 2.0),
                                at};

        const rt::Result<otg::Profile1D> opt =
            otg::plan_time_optimal(from, to, limits);
        if(!opt) continue;

        const std::int64_t t_min = opt.value().duration_cycles();
        const std::int64_t extra =
            static_cast<std::int64_t>(rng.range(1.0, 30.0));
        const std::int64_t target = t_min + extra;

        const rt::Result<otg::Profile1D> result =
            otg::solve_fixed_time(from, to, limits, target);
        if(!result) {
            std::printf("FAIL fuzz-ft i=%d error=%d t_min=%lld target=%lld\n",
                        i, static_cast<int>(result.error()),
                        static_cast<long long>(t_min),
                        static_cast<long long>(target));
            std::printf("  from=(%.6f,%.6f,%.6f) to=(%.6f,%.6f,%.6f)\n",
                        from.position, from.velocity, from.acceleration,
                        to.position, to.velocity, to.acceleration);
            return 1;
        }
        if(result.value().duration_cycles() != target) {
            std::printf("FAIL fuzz-ft i=%d duration %lld != target %lld\n", i,
                        static_cast<long long>(result.value().duration_cycles()),
                        static_cast<long long>(target));
            return 1;
        }
        if(verify_profile("fuzz-ft", result.value(), from, to, limits) != 0) {
            std::printf("  i=%d from=(%.6f,%.6f,%.6f) to=(%.6f,%.6f,%.6f) "
                        "target=%lld\n",
                        i, from.position, from.velocity, from.acceleration,
                        to.position, to.velocity, to.acceleration,
                        static_cast<long long>(target));
            return 1;
        }
        const otg::State1D finish = otg::sample(
            result.value(),
            rt::CycleTick::from_cycles(result.value().duration_cycles()));
        const double ep = std::fabs(finish.position - to.position);
        const double ev = std::fabs(finish.velocity - to.velocity);
        const double ea = std::fabs(finish.acceleration - to.acceleration);
        if(ep > worst_p) worst_p = ep;
        if(ev > worst_v) worst_v = ev;
        if(ea > worst_a) worst_a = ea;
        if(ep > 1e-9 || ev > 1e-9 || ea > 1e-9) {
            std::printf("FAIL fuzz-ft T43 i=%d ep=%.2e ev=%.2e ea=%.2e\n",
                        i, ep, ev, ea);
            std::printf("  from=(%.9f,%.9f,%.9f) to=(%.9f,%.9f,%.9f) "
                        "target=%lld\n",
                        from.position, from.velocity, from.acceleration,
                        to.position, to.velocity, to.acceleration,
                        static_cast<long long>(target));
            return 1;
        }
    }
    std::printf("solve_fixed_time fuzz: %d cases, T43 worst "
                "ep=%.2e ev=%.2e ea=%.2e\n",
                iterations, worst_p, worst_v, worst_a);
    return 0;
}

// Targeted tests for the solve_fixed_time fallback candidates. These are
// cases where the direct quintic (candidate 1) and split-optimal (1a) fail,
// forcing the solver into idle-insertion (1c), inner quintic (1b), 3-cubic
// (1d), 4-cubic (1e), or quintic-cubic hybrid (1f) paths.
int check_fixed_time_idle_insertion()
{
    // Velocity-reversal cases produce an optimal profile with a v=0, a=0
    // segment boundary (the turnaround). Requesting extra cycles should
    // insert idle time at that point (candidate 1c).
    const otg::Limits1D limits{3.0, 2.0, 2.0, 2.5};
    struct Case {
        const char *name;
        otg::State1D from;
        otg::Target1D to;
        std::int64_t extra;
    };
    const Case cases[] = {
        {"idle-reversal-1", {0.0, 2.5, 0.0}, {0.5, 0.0, 0.0}, 5},
        {"idle-reversal-2", {0.0, -2.0, 0.0}, {-0.3, 0.0, 0.0}, 8},
        {"idle-reversal-3", {0.0, 2.9, 0.0}, {0.2, -0.5, 0.0}, 3},
        {"idle-v0-exceed", {0.0, 3.5, 0.0}, {0.5, 0.0, 0.0}, 10},
        {"idle-long-return", {0.0, 2.0, 0.0}, {-5.0, 0.0, 0.0}, 15},
    };
    for(const Case &c : cases) {
        const rt::Result<otg::Profile1D> opt =
            otg::plan_time_optimal(c.from, c.to, limits);
        if(!opt) continue;
        const std::int64_t target = opt.value().duration_cycles() + c.extra;
        const rt::Result<otg::Profile1D> result =
            otg::solve_fixed_time(c.from, c.to, limits, target);
        if(!result) {
            std::printf("FAIL %s: fixed-time error=%d\n", c.name,
                        static_cast<int>(result.error()));
            return 1;
        }
        if(result.value().duration_cycles() != target) {
            std::printf("FAIL %s: duration %lld != target %lld\n", c.name,
                        static_cast<long long>(result.value().duration_cycles()),
                        static_cast<long long>(target));
            return 1;
        }
        if(verify_profile(c.name, result.value(), c.from, c.to, limits) != 0) {
            return 1;
        }
    }
    std::printf("solve_fixed_time idle insertion: OK\n");
    return 0;
}

int check_fixed_time_tight_jerk_fuzz(int iterations)
{
    // Tight jerk limits force the solver through 3-cubic/4-cubic/quintic-cubic
    // candidates that the standard fuzz (with loose limits) never reaches.
    Lcg rng{0xC0DE1234u};
    int solved = 0;
    int tried_short = 0;

    for(int i = 0; i < iterations; ++i) {
        // Random tight limits: jerk is 0.3-0.8x acceleration for stress.
        const double max_a = rng.range(0.5, 3.0);
        const double max_j = rng.range(0.15, 0.6) * max_a;
        const otg::Limits1D limits{rng.range(1.0, 5.0), max_a, max_a, max_j};

        const otg::State1D from{rng.range(-5.0, 5.0),
                                rng.range(-1.5, 1.5),
                                rng.range(-0.7, 0.7) * max_a};
        const double at_sign = rng.range(0.0, 1.0) > 0.5 ? 1.0 : -1.0;
        const double at = at_sign * rng.range(0.0, 0.5) * max_a;
        const otg::Target1D to{rng.range(-5.0, 5.0),
                               rng.range(-1.5, 1.5), at};

        const rt::Result<otg::Profile1D> opt =
            otg::plan_time_optimal(from, to, limits);
        if(!opt) continue;

        // Try T_min + small extras (1-5) to stress the short-time candidates.
        for(int extra = 1; extra <= 5; ++extra) {
            const std::int64_t target = opt.value().duration_cycles() + extra;
            ++tried_short;
            const rt::Result<otg::Profile1D> result =
                otg::solve_fixed_time(from, to, limits, target);
            if(!result) continue;
            if(result.value().duration_cycles() != target) {
                std::printf("FAIL tight-jerk-fuzz i=%d extra=%d duration mismatch\n",
                            i, extra);
                return 1;
            }
            const otg::State1D finish = otg::sample(
                result.value(),
                rt::CycleTick::from_cycles(result.value().duration_cycles()));
            if(std::fabs(finish.position - to.position) > 1e-6 ||
               std::fabs(finish.velocity - to.velocity) > 1e-6) {
                std::printf("FAIL tight-jerk-fuzz i=%d extra=%d pv endpoint\n", i, extra);
                return 1;
            }
            ++solved;
        }
    }
    std::printf("solve_fixed_time tight-jerk fuzz: %d/%d solved\n", solved, tried_short);
    return 0;
}

// Fuzz that targets very short fixed-time durations (3-12 cycles) where
// the single quintic is more likely to violate limits and the cubic
// candidates kick in.
int check_fixed_time_very_short_fuzz(int iterations)
{
    Lcg rng{0xD0D0FADEu};
    int solved = 0;

    for(int i = 0; i < iterations; ++i) {
        const double max_a = rng.range(1.0, 4.0);
        const double max_j = rng.range(0.5, 2.0);
        const otg::Limits1D limits{rng.range(2.0, 6.0), max_a, max_a, max_j};

        const otg::State1D from{rng.range(-3.0, 3.0),
                                rng.range(-2.0, 2.0),
                                rng.range(-0.95, 0.95) * max_a};
        const double at = rng.range(-0.95, 0.95) * max_a;
        const otg::Target1D to{rng.range(-3.0, 3.0),
                               rng.range(-2.0, 2.0), at};

        // Target durations in the 3-12 cycle range where cubics dominate.
        const std::int64_t target =
            static_cast<std::int64_t>(rng.range(3.0, 12.0));
        const rt::Result<otg::Profile1D> result =
            otg::solve_fixed_time(from, to, limits, target);
        if(!result) continue;
        if(result.value().duration_cycles() != target) {
            std::printf("FAIL very-short-fuzz i=%d duration %lld != %lld\n", i,
                        static_cast<long long>(result.value().duration_cycles()),
                        static_cast<long long>(target));
            return 1;
        }
        if(verify_profile("very-short-fuzz", result.value(), from, to, limits) != 0) {
            std::printf("  i=%d target=%lld from=(%.4f,%.4f,%.4f) to=(%.4f,%.4f,%.4f)\n",
                        i, static_cast<long long>(target),
                        from.position, from.velocity, from.acceleration,
                        to.position, to.velocity, to.acceleration);
            return 1;
        }
        ++solved;
    }
    std::printf("solve_fixed_time very-short fuzz: %d/%d solved\n", solved, iterations);
    return 0;
}

int check_time_optimal_edge_branches()
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    const otg::Limits1D lim{3.0, 2.0, 2.0, 2.5};

    // Negative entry acceleration below -max_deceleration (L642)
    if(otg::plan_time_optimal({0.0, 0.0, -5.0}, {1.0, 0.0, 0.0}, lim).error() !=
       rt::ErrorCode::infeasible) {
        return fail("edge: entry acceleration below -max_deceleration");
    }

    // solve_fixed_time: non-finite limits (L853) and total_cycles > MaxPlanCycles (L858)
    {
        otg::Limits1D bad_lim = lim;
        bad_lim.max_jerk = nan;
        if(otg::solve_fixed_time({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, bad_lim, 10).error() !=
           rt::ErrorCode::invalid_argument) {
            return fail("edge: solve_fixed_time NaN limit");
        }
        if(otg::solve_fixed_time({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, lim,
                                 otg::MaxPlanCycles + 1).error() !=
           rt::ErrorCode::infeasible) {
            return fail("edge: solve_fixed_time cycles > MaxPlanCycles");
        }
    }

    // Takeover with |v0| > max_velocity in the non-cruise branch bracket (L700, L706):
    // branch_low = max(v0, vt) > max_velocity (positive) and branch_high = min(v0, vt) < -max_velocity (negative)
    {
        const double v0_pos = 5.0;
        const double d_dir = otg::detail::ramp_between(v0_pos, 0.0, lim).distance;
        const double d_vmax = otg::detail::ramp_chain_distance(v0_pos, lim.max_velocity, 0.0, lim);
        const double target_pos = 0.5 * (d_dir + d_vmax);
        if(check_case("edge-takeover-branch-low", {0.0, v0_pos, 0.0}, {target_pos, 0.0, 0.0}, lim) != 0) {
            return 1;
        }
        const double v0_neg = -5.0;
        const double d_dir_n = otg::detail::ramp_between(v0_neg, 0.0, lim).distance;
        const double d_vmin = otg::detail::ramp_chain_distance(v0_neg, -lim.max_velocity, 0.0, lim);
        const double target_neg = 0.5 * (d_dir_n + d_vmin);
        if(check_case("edge-takeover-branch-high", {0.0, v0_neg, 0.0}, {target_neg, 0.0, 0.0}, lim) != 0) {
            return 1;
        }
    }

    // Huge distance / tiny jerk overflow guards in plan_time_optimal, build_multiphase,
    // build_refined_cruise, and tramp (L424, L481, L525, L752, L790)
    {
        const otg::Limits1D tiny_j{3.0, 2.0, 2.0, 1e-17};
        if(otg::plan_time_optimal({0.0, 0.0, 1.0}, {10.0, 0.5, 0.0}, tiny_j).error() !=
           rt::ErrorCode::infeasible) {
            return fail("edge: tiny jerk entry zeroing > 1e15");
        }
        // Zero initial acceleration, nonzero target acceleration with tiny jerk -> tramp fails at L752
        const otg::Limits1D huge_v_tiny_j{1.0e17, 2.0, 2.0, 1.0e-17};
        const auto tramp_overflow =
            otg::plan_time_optimal({0.0, 0.0, 0.0}, {10.0, 0.0, 1.0}, huge_v_tiny_j);
        if(tramp_overflow && tramp_overflow.value().duration_cycles() < 1) {
            return fail("edge: tiny jerk target ramp > 1e15 invalid profile");
        }
        if(!tramp_overflow && tramp_overflow.error() != rt::ErrorCode::infeasible) {
            return fail("edge: tiny jerk target ramp > 1e15 unexpected error");
        }
        // Zero-distance at exact vmax -> estimate == 0.0 -> cycles < 1 clamp (L792)
        if(check_case("edge-zero-dist-at-vmax", {0.0, 3.0, 0.0}, {0.0, 3.0, 0.0}, lim) != 0) {
            return 1;
        }
        // solve_fixed_time n0 > 1e15 (L887) and nt > 1e15 (L902)
        {
            const otg::Limits1D ultra_tiny_j{3.0, 2.0, 2.0, 1.0e-26};
            // plan_time_optimal succeeds via single quintic (zero jerk constant accel) in 1 cycle
            const otg::State1D f_a0{0.0, 0.0, 1.0e-10};
            const otg::Target1D t_a0{0.5e-10, 1.0e-10, 1.0e-10};
            (void)otg::solve_fixed_time(f_a0, {1.0, 0.0, 0.0}, ultra_tiny_j, 2);
            if(otg::plan_time_optimal(f_a0, t_a0, ultra_tiny_j)) {
                (void)otg::solve_fixed_time(f_a0, {0.5e-10 + 1.0e-6, 1.0e-10, 1.0e-10},
                                            ultra_tiny_j, 2);
            }
            const otg::State1D f_zero{0.0, 0.0, 0.0};
            const otg::Target1D t_at{0.0, 0.0, 1.0e-10};
            (void)otg::solve_fixed_time(f_zero, t_at, ultra_tiny_j, 2);
        }
        // Huge distance with nonzero target velocity -> base_cycles_f > 1e15 in build_refined_cruise
        const auto huge_cruise = otg::plan_time_optimal(
            {0.0, 0.0, 0.0}, {1.0e17, 0.5, 0.0}, {1.0, 1.0, 1.0, 1.0});
        if(huge_cruise) {
            return fail("edge: huge distance > MaxPlanCycles infeasible");
        }
    }

    // solve_fixed_time: Candidate 2 try_build with from.acceleration == 0.0 (L1239),
    // Candidate 1c with v==0 && a!=0 at segment finish (L958), Candidate 1b with nt==0 (L1015)
    {
        const otg::State1D from{0.0, 0.0, 0.0};
        const otg::Target1D to{200.0, 2.9, 0.0};
        const auto opt_long = otg::plan_time_optimal(from, to, lim);
        if(opt_long) {
            const auto res = otg::solve_fixed_time(
                from, to, lim, opt_long.value().duration_cycles() + 15);
            if(!res || verify_profile("edge-ft-long-zero-a0", res.value(), from, to, lim) != 0) {
                return fail("edge: solve_fixed_time long zero a0");
            }
        }
        // Reversal with nonzero target acceleration so optimal ends with v==0, a!=0
        const otg::State1D rev_from{0.0, 2.5, 0.0};
        const otg::Target1D rev_to{0.5, 0.0, 1.5};
        const auto opt_rev = otg::plan_time_optimal(rev_from, rev_to, lim);
        if(opt_rev) {
            const auto res_rev = otg::solve_fixed_time(
                rev_from, rev_to, lim, opt_rev.value().duration_cycles() + 3);
            if(!res_rev || verify_profile("edge-ft-rev-with-at", res_rev.value(), rev_from, rev_to, lim) != 0) {
                return fail("edge: solve_fixed_time rev with at");
            }
        }
        // Nonzero target accel with zero entry accel, short tight duration reaching Candidate 1b' (n0==0, nt>0)
        const otg::Target1D to_at{20.0, 0.0, 1.8};
        const auto opt_at = otg::plan_time_optimal(from, to_at, lim);
        if(!opt_at) {
            return fail("edge: opt_at failed");
        }
        const auto res_at = otg::solve_fixed_time(from, to_at, lim, opt_at.value().duration_cycles() + 1);
        if(!res_at || verify_profile("edge-ft-zero-a0-with-at", res_at.value(), from, to_at, lim) != 0) {
            return fail("edge: solve_fixed_time zero a0 with at");
        }
        (void)otg::solve_fixed_time(from, to_at, lim, opt_at.value().duration_cycles() - 1);
    }

    // Direct contract tests for otg::detail helpers (push_cubic_phase, push_ramp,
    // push_ramp_with_crossing, push_quintic_correction, solve_3cubic, build_multiphase,
    // build_refined_cruise)
    {
        // push_cubic_phase: negative duration, NaN, overflow, force_finish_derivatives errors,
        // and segment capacity exhaustion
        otg::Profile1D prof{};
        otg::State1D st{0.0, 0.0, 0.0};
        if(otg::detail::push_cubic_phase(prof, st, 0.0, -1.0) != rt::ErrorCode::infeasible ||
           otg::detail::push_cubic_phase(prof, st, 0.0, nan) != rt::ErrorCode::infeasible ||
           otg::detail::push_cubic_phase(prof, st, 0.0, 2.0e15) != rt::ErrorCode::infeasible) {
            return fail("edge: push_cubic_phase invalid duration");
        }
        // force_finish_derivatives: non-finite velocity, non-finite accel, vel mismatch, accel mismatch, exact match
        if(otg::detail::push_cubic_phase(prof, st, 0.0, 2.0, true, nan, 0.0) != rt::ErrorCode::infeasible ||
           otg::detail::push_cubic_phase(prof, st, 0.0, 2.0, true, 0.0, inf) != rt::ErrorCode::infeasible ||
           otg::detail::push_cubic_phase(prof, st, 0.0, 2.0, true, 5.0, 0.0) != rt::ErrorCode::infeasible ||
           otg::detail::push_cubic_phase(prof, st, 0.0, 2.0, true, 0.0, 5.0) != rt::ErrorCode::infeasible ||
           otg::detail::push_cubic_phase(prof, st, 0.0, 2.0, true, 0.0, 0.0) != rt::ErrorCode::ok) {
            return fail("edge: push_cubic_phase force_finish_derivatives");
        }

        // Fill profile to MaxSegments and verify capacity failure propagation across
        // push_cubic_phase, push_ramp(floored/exact), push_ramp_with_crossing
        auto make_almost_full = [](std::size_t free_slots) {
            otg::Profile1D p{};
            otg::State1D s{};
            const std::size_t count = otg::Profile1D::MaxSegments - free_slots;
            for(std::size_t i = 0; i < count; ++i) {
                (void)otg::detail::push_cubic_phase(p, s, 0.0, 1.0);
            }
            return p;
        };
        {
            otg::Profile1D full = make_almost_full(0);
            otg::State1D s{0.0, 0.0, 0.0};
            if(otg::detail::push_cubic_phase(full, s, 0.0, 1.0) != rt::ErrorCode::capacity_exceeded) {
                return fail("edge: push_cubic_phase capacity_exceeded");
            }
            // Floored ramp: fail on phase 1 (0 slots) and phase 2 hold (1 slot)
            otg::Profile1D f0 = make_almost_full(0);
            otg::State1D sf0{0.0, 0.0, 0.0};
            if(otg::detail::push_ramp(f0, sf0, 3.0, {3.0, 1.0, 1.0, 0.5},
                                      otg::detail::RampRounding::floored) == rt::ErrorCode::ok) {
                return fail("edge: push_ramp floored phase 1 capacity");
            }
            otg::Profile1D f1 = make_almost_full(1);
            otg::State1D sf1{0.0, 0.0, 0.0};
            if(otg::detail::push_ramp(f1, sf1, 3.0, {3.0, 1.0, 1.0, 0.5},
                                      otg::detail::RampRounding::floored) == rt::ErrorCode::ok) {
                return fail("edge: push_ramp floored phase 2 hold capacity");
            }
            // Exact ramp: fail on phase 1 (0 slots) and phase 2 hold (1 slot)
            otg::Profile1D e0 = make_almost_full(0);
            otg::State1D se0{0.0, 0.0, 0.0};
            if(otg::detail::push_ramp(e0, se0, 3.0, {3.0, 1.0, 1.0, 0.5},
                                      otg::detail::RampRounding::exact) == rt::ErrorCode::ok) {
                return fail("edge: push_ramp exact phase 1 capacity");
            }
            otg::Profile1D e1 = make_almost_full(1);
            otg::State1D se1{0.0, 0.0, 0.0};
            if(otg::detail::push_ramp(e1, se1, 3.0, {3.0, 1.0, 1.0, 0.5},
                                      otg::detail::RampRounding::exact) == rt::ErrorCode::ok) {
                return fail("edge: push_ramp exact phase 2 hold capacity");
            }
            // Zero-crossing ramp failing on first half
            otg::Profile1D c0 = make_almost_full(0);
            otg::State1D sc0{0.0, -1.0, 0.0};
            if(otg::detail::push_ramp_with_crossing(c0, sc0, 1.0, lim,
                                                    otg::detail::RampRounding::exact) == rt::ErrorCode::ok) {
                return fail("edge: push_ramp_with_crossing capacity");
            }
        }

        // push_ramp exact overflow/non-finite phase checks (L204, L205)
        {
            otg::Profile1D p{};
            otg::State1D s{0.0, 0.0, 0.0};
            if(otg::detail::push_ramp(p, s, 1e16, {1e17, 1.0, 1.0, 1.0},
                                      otg::detail::RampRounding::exact) != rt::ErrorCode::infeasible ||
               otg::detail::push_ramp(p, s, 1e31, {1e32, 1e16, 1e16, 1.0},
                                      otg::detail::RampRounding::exact) != rt::ErrorCode::infeasible ||
               otg::detail::push_ramp(p, s, 1.0, {3.0, 1.0, 1.0, 0.0},
                                      otg::detail::RampRounding::exact) != rt::ErrorCode::infeasible ||
               otg::detail::push_ramp(p, s, 1e16, {1e17, 0.0, 0.0, 1.0},
                                      otg::detail::RampRounding::exact) != rt::ErrorCode::infeasible) {
                return fail("edge: push_ramp exact phase overflow guards");
            }
        }

        // push_quintic_correction: at_target accel mismatch (L290), dp==0 (L307), da==0 (L315),
        // estimate > MaxPlanCycles / inf (L319), cycles > MaxPlanCycles in loop (L325)
        {
            otg::Profile1D p{};
            if(otg::detail::push_quintic_correction(p, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.5}, lim) !=
                   rt::ErrorCode::ok ||
               otg::detail::push_quintic_correction(p, {0.0, 0.0, 0.5}, {1.0, 0.0, 0.5}, lim) !=
                   rt::ErrorCode::ok ||
               otg::detail::push_quintic_correction(p, {0.0, 0.0, 0.5}, {1e17, 0.0, 0.0}, lim) !=
                   rt::ErrorCode::infeasible ||
               otg::detail::push_quintic_correction(p, {0.0, 0.0, 0.5}, {1e308, 0.0, 0.0},
                                                    {1e-10, 1.0, 1.0, 1.0}) !=
                   rt::ErrorCode::infeasible) {
                return fail("edge: push_quintic_correction estimate branches");
            }
            // Loop growth exceeding MaxPlanCycles (L325)
            otg::Profile1D p_grow{};
            if(otg::detail::push_quintic_correction(
                   p_grow, {0.0, 0.0, 0.5}, {9.0e14, 0.0, 0.0},
                   {1.0, 1.0, 1.0, 1e-20}) != rt::ErrorCode::infeasible) {
                return fail("edge: push_quintic_correction loop > MaxPlanCycles");
            }
        }

        // solve_3cubic singular determinant (L364)
        {
            const otg::detail::CubicSolution sing = otg::detail::solve_3cubic(
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0);
            if(sing.valid) {
                return fail("edge: solve_3cubic singular should be invalid");
            }
        }

        // build_multiphase with cruise_duration > 0 && cruise_velocity == 0 (L435)
        // and build_refined_cruise with cruise_hint == 0 (L469)
        {
            const auto mp = otg::detail::build_multiphase(
                {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, lim, 0.0, 5.0,
                otg::detail::RampRounding::exact);
            if(!mp) {
                return fail("edge: build_multiphase zero cruise velocity");
            }
            if(otg::detail::build_refined_cruise(
                   {0.0, 0.0, 0.0}, {10.0, 1.0, 0.0}, lim, 0.0).error() !=
               rt::ErrorCode::infeasible) {
                return fail("edge: build_refined_cruise zero hint");
            }
        }
    }

    std::printf("time-optimal edge branches: OK\n");
    return 0;
}

int parse_iterations(int argc, char **argv)
{
    int iterations = 5000;
    for(int i = 1; i + 1 < argc; ++i) {
        if(std::strcmp(argv[i], "--iterations") == 0) {
            iterations = std::atoi(argv[i + 1]);
        }
    }
    if(iterations < 1) {
        iterations = 1;
    }
    return iterations;
}

} // namespace

int main(int argc, char **argv)
{
    const int iterations = parse_iterations(argc, argv);
    const int quality_iterations = iterations / 5 > 1000 ? 1000 : (iterations / 5 < 1 ? 1 : iterations / 5);
    if(check_fixed_cases() != 0 || check_validation() != 0 ||
       check_public_input_contracts() != 0 ||
       check_nonzero_target_accel_cases() != 0 || check_pin_boundary_cases() != 0 ||
       check_fixed_time_basic() != 0 ||
       check_fixed_time_short_profile() != 0 ||
       check_fixed_time_idle_insertion() != 0 ||
       check_fixed_time_tight_jerk_fuzz(quality_iterations) != 0 ||
       check_fixed_time_very_short_fuzz(quality_iterations) != 0 ||
       check_nonzero_target_velocity_quality() != 0 || check_bump_zone_quality() != 0 ||
       check_fuzz_bump_zone(quality_iterations) != 0 ||
       check_fuzz_nonzero_target(quality_iterations) != 0 ||
       check_fuzz_nonzero_target_accel(quality_iterations) != 0 ||
       check_fixed_time_tight_fuzz(quality_iterations) != 0 ||
       check_fixed_time_fuzz(quality_iterations) != 0 ||
       check_fuzz_against_baseline(iterations) != 0 ||
       check_time_optimal_edge_branches() != 0) {
        return 1;
    }
    std::printf("PASS otg time-optimal tests\n");
    return 0;
}
