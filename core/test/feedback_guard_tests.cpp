// T28 (KB-105) acceptance tests for doc/compliance/feedback-toxicity-semantics.md.
// Covers all 11 rejection/degradation rules in section 3 plus a 10,000-tick
// deterministic toxic-sample fuzz gate.

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>

#include "adapters/feedback_guard.h"
#include "adapters/servo.h"
#include "axis/state.h"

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

adapters::ServoFeedback make_feedback(double pos, double vel, double acc, double trq)
{
    adapters::ServoFeedback fb{};
    fb.position = pos;
    fb.velocity = vel;
    fb.acceleration = acc;
    fb.torque = trq;
    fb.info.communication_ready = true;
    fb.info.ready_for_power_on = true;
    return fb;
}

// Rule 1: bridge_feedback must reject non-finite numeric fields atomically
// without overwriting digital inputs or AxisInfoInputs.
int check_bridge_feedback_atomic_rejection()
{
    axis::AxisModel axis;
    axis.set_power(true);

    adapters::ServoFeedback clean = make_feedback(1.25, 0.5, -0.25, 0.75);
    clean.digital_inputs[0] = true;
    clean.digital_inputs[1] = false;
    clean.info.home_abs_switch = true;
    clean.info.limit_switch_pos = false;
    clean.info.warning = false;
    if(adapters::bridge_feedback(axis, clean) != rt::ErrorCode::ok) {
        return fail("bridge_feedback clean baseline");
    }

    const double qnan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    const double bad_values[2] = {qnan, inf};

    for(int field = 0; field < 4; ++field) {
        for(double bad : bad_values) {
            adapters::ServoFeedback toxic = make_feedback(9.0, 9.0, 9.0, 9.0);
            toxic.digital_inputs[0] = false;
            toxic.digital_inputs[1] = true;
            toxic.info.home_abs_switch = false;
            toxic.info.limit_switch_pos = true;
            toxic.info.warning = true;
            if(field == 0) toxic.position = bad;
            if(field == 1) toxic.velocity = bad;
            if(field == 2) toxic.acceleration = bad;
            if(field == 3) toxic.torque = bad;

            if(adapters::bridge_feedback(axis, toxic) != rt::ErrorCode::invalid_argument) {
                return fail("bridge_feedback rejects non-finite field");
            }
            const axis::AxisSnapshot snap = axis.snapshot();
            if(!near(snap.actual_position, 1.25, 1e-12) ||
               !near(snap.actual_velocity, 0.5, 1e-12) ||
               !near(snap.actual_acceleration, -0.25, 1e-12) ||
               !near(snap.actual_torque, 0.75, 1e-12)) {
                return fail("bridge_feedback preserves actuals on reject");
            }
            if(!axis.digital_input(0).value() || axis.digital_input(1).value()) {
                return fail("bridge_feedback does not partially overwrite digital inputs");
            }
            const axis::AxisModel::AxisInfoInputs info = axis.axis_info_inputs();
            if(!info.home_abs_switch || info.limit_switch_pos || info.warning) {
                return fail("bridge_feedback does not partially overwrite axis info");
            }
        }
    }
    return 0;
}

// Rule 2: invalid FeedbackGuardConfig is rejected and leaves existing config untouched.
int check_configure_validation()
{
    adapters::FeedbackGuard guard;
    adapters::FeedbackGuardConfig valid{};
    valid.max_position_step = 0.25;
    valid.max_velocity_abs = 5.0;
    valid.max_acceleration_abs = 20.0;
    valid.max_torque_abs = 15.0;
    valid.max_consecutive_rejects = 2;
    if(guard.configure(valid) != rt::ErrorCode::ok) {
        return fail("configure accepts valid config");
    }

    const double qnan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    const double bad_thresholds[3] = {-0.01, qnan, inf};

    for(int field = 0; field < 4; ++field) {
        for(double bad : bad_thresholds) {
            adapters::FeedbackGuardConfig cfg = valid;
            if(field == 0) cfg.max_position_step = bad;
            if(field == 1) cfg.max_velocity_abs = bad;
            if(field == 2) cfg.max_acceleration_abs = bad;
            if(field == 3) cfg.max_torque_abs = bad;
            if(guard.configure(cfg) != rt::ErrorCode::invalid_argument) {
                return fail("configure rejects invalid threshold");
            }
        }
    }

    adapters::FeedbackGuardConfig zero_k = valid;
    zero_k.max_consecutive_rejects = 0;
    if(guard.configure(zero_k) != rt::ErrorCode::invalid_argument) {
        return fail("configure rejects zero consecutive rejects");
    }

    adapters::FeedbackGuardConfig over_k = valid;
    over_k.max_consecutive_rejects = adapters::FeedbackGuard::MaxConsecutiveRejectLimit + 1U;
    if(guard.configure(over_k) != rt::ErrorCode::invalid_argument) {
        return fail("configure rejects consecutive rejects above limit");
    }

    if(!near(guard.config().max_position_step, 0.25, 1e-12) ||
       !near(guard.config().max_velocity_abs, 5.0, 1e-12) ||
       !near(guard.config().max_acceleration_abs, 20.0, 1e-12) ||
       !near(guard.config().max_torque_abs, 15.0, 1e-12) ||
       guard.config().max_consecutive_rejects != 2U) {
        return fail("configure preserves previous valid config on error");
    }
    return 0;
}

// Rule 3: unprimed first valid sample establishes baseline without jump check.
int check_first_sample_priming()
{
    axis::AxisModel axis;
    axis.set_power(true);

    adapters::FeedbackGuard guard;
    adapters::FeedbackGuardConfig cfg{};
    cfg.max_position_step = 0.1;
    cfg.max_velocity_abs = 5.0;
    if(guard.configure(cfg) != rt::ErrorCode::ok) {
        return fail("priming configure");
    }
    if(guard.primed() || guard.last_outcome() != adapters::FeedbackGuardOutcome::none) {
        return fail("guard initially unprimed");
    }

    const adapters::ServoFeedback initial = make_feedback(1234.5, 1.0, 0.0, 0.0);
    if(guard.apply(axis, initial) != rt::ErrorCode::ok) {
        return fail("first sample accepted despite large nonzero position");
    }
    if(!guard.primed() || guard.tripped() ||
       guard.last_outcome() != adapters::FeedbackGuardOutcome::applied ||
       !near(guard.last_valid_position(), 1234.5, 1e-12) ||
       !near(axis.snapshot().actual_position, 1234.5, 1e-12)) {
        return fail("first sample primes baseline");
    }
    return 0;
}

// Rule 4: transient spikes < K hold last good state without tripping, then recover.
int check_transient_glitch_hold_and_recover()
{
    axis::AxisModel axis;
    axis.set_power(true);

    adapters::FeedbackGuard guard;
    adapters::FeedbackGuardConfig cfg{};
    cfg.max_position_step = 0.2;
    cfg.max_consecutive_rejects = 3;
    if(guard.configure(cfg) != rt::ErrorCode::ok) {
        return fail("glitch configure");
    }

    adapters::ServoFeedback clean = make_feedback(1.0, 0.1, 0.0, 0.0);
    clean.digital_inputs[0] = true;
    if(guard.apply(axis, clean) != rt::ErrorCode::ok) {
        return fail("glitch baseline");
    }

    for(int spike = 0; spike < 2; ++spike) {
        adapters::ServoFeedback jump = make_feedback(50.0 + spike, 0.1, 0.0, 0.0);
        jump.digital_inputs[0] = false;
        jump.info.warning = true;
        if(guard.apply(axis, jump) != rt::ErrorCode::ok) {
            return fail("glitch within tolerance holds last good");
        }
        if(guard.tripped() || !axis.snapshot().powered ||
           axis.status() == axis::AxisStatus::errorstop ||
           guard.last_outcome() != adapters::FeedbackGuardOutcome::rejected_held) {
            return fail("glitch below K does not trip");
        }
        if(!near(axis.snapshot().actual_position, 1.0, 1e-12) ||
           !axis.digital_input(0).value() || axis.axis_info_inputs().warning) {
            return fail("glitch below K keeps last clean actuals and IO");
        }
    }
    if(guard.total_rejects() != 2U || guard.consecutive_rejects() != 2U ||
       guard.last_fault() != adapters::FeedbackFaultKind::position_jump) {
        return fail("glitch counters and fault kind");
    }

    adapters::ServoFeedback recovered = make_feedback(1.15, 0.15, 0.0, 0.0);
    recovered.digital_inputs[0] = false;
    if(guard.apply(axis, recovered) != rt::ErrorCode::ok) {
        return fail("valid sample after glitch accepted");
    }
    if(guard.consecutive_rejects() != 0U || guard.total_rejects() != 2U ||
       !near(guard.last_valid_position(), 1.15, 1e-12) ||
       !near(axis.snapshot().actual_position, 1.15, 1e-12) ||
       axis.digital_input(0).value()) {
        return fail("valid sample clears consecutive rejects and updates state");
    }
    return 0;
}

// Rules 5 & 6: reaching K consecutive rejects on jump or vel/acc/trq envelope trips ErrorStop.
int check_trip_on_jump_and_envelopes()
{
    struct CaseSpec
    {
        adapters::FeedbackFaultKind expected_fault;
        adapters::ServoFeedback toxic;
    };

    const CaseSpec cases[4] = {
        {adapters::FeedbackFaultKind::position_jump, make_feedback(2.0, 0.5, 0.5, 0.5)},
        {adapters::FeedbackFaultKind::velocity_envelope, make_feedback(0.05, 5.1, 0.5, 0.5)},
        {adapters::FeedbackFaultKind::acceleration_envelope, make_feedback(0.05, 0.5, -10.1, 0.5)},
        {adapters::FeedbackFaultKind::torque_envelope, make_feedback(0.05, 0.5, 0.5, 8.5)},
    };

    for(const CaseSpec &spec : cases) {
        axis::AxisModel axis;
        axis.set_power(true);

        adapters::FeedbackGuard guard;
        adapters::FeedbackGuardConfig cfg{};
        cfg.max_position_step = 0.2;
        cfg.max_velocity_abs = 5.0;
        cfg.max_acceleration_abs = 10.0;
        cfg.max_torque_abs = 8.0;
        cfg.max_consecutive_rejects = 1;
        if(guard.configure(cfg) != rt::ErrorCode::ok) {
            return fail("trip configure");
        }
        if(guard.apply(axis, make_feedback(0.0, 0.0, 0.0, 0.0)) != rt::ErrorCode::ok) {
            return fail("trip baseline");
        }

        adapters::ServoFeedback toxic = spec.toxic;
        toxic.digital_inputs[1] = true;
        if(guard.apply(axis, toxic) != rt::ErrorCode::precondition_failed) {
            return fail("toxic sample trips with precondition_failed");
        }
        axis.cycle();
        if(!guard.tripped() || guard.last_fault() != spec.expected_fault ||
           guard.last_outcome() != adapters::FeedbackGuardOutcome::tripped ||
           axis.status() != axis::AxisStatus::errorstop || axis.snapshot().powered) {
            return fail("trip enters ErrorStop and records fault");
        }
        if(!near(axis.snapshot().actual_position, 0.0, 1e-12) ||
           !near(axis.snapshot().actual_velocity, 0.0, 1e-12) ||
           !near(axis.snapshot().actual_acceleration, 0.0, 1e-12) ||
           !near(axis.snapshot().actual_torque, 0.0, 1e-12) ||
           axis.digital_input(1).value()) {
            return fail("trip does not pollute actuals or digital inputs");
        }
    }
    return 0;
}

// Rules 7 & 8: fail-closed latching once tripped, explicit reset() clears latch.
int check_latched_fail_closed_and_reset()
{
    axis::AxisModel axis;
    axis.set_power(true);

    adapters::FeedbackGuard guard;
    adapters::FeedbackGuardConfig cfg{};
    cfg.max_position_step = 0.1;
    cfg.max_consecutive_rejects = 1;
    if(guard.configure(cfg) != rt::ErrorCode::ok) {
        return fail("latch configure");
    }
    if(guard.apply(axis, make_feedback(0.0, 0.0, 0.0, 0.0)) != rt::ErrorCode::ok) {
        return fail("latch baseline");
    }
    if(guard.apply(axis, make_feedback(1.0, 0.0, 0.0, 0.0)) !=
       rt::ErrorCode::precondition_failed) {
        return fail("latch initial trip");
    }

    // Valid sample after trip must still be rejected without self-recovery.
    if(guard.apply(axis, make_feedback(0.01, 0.0, 0.0, 0.0)) !=
       rt::ErrorCode::precondition_failed) {
        return fail("latched guard rejects subsequent valid feedback");
    }
    if(!guard.tripped() ||
       guard.last_fault() != adapters::FeedbackFaultKind::latched_tripped ||
       !near(axis.snapshot().actual_position, 0.0, 1e-12)) {
        return fail("latched state preserved");
    }

    // Explicit reset clears latch and priming, allowing re-priming after axis recovery.
    guard.reset();
    if(guard.tripped() || guard.primed() || guard.consecutive_rejects() != 0U ||
       guard.last_fault() != adapters::FeedbackFaultKind::none ||
       guard.last_outcome() != adapters::FeedbackGuardOutcome::none) {
        return fail("reset clears runtime latch state");
    }

    // Disabled (unpowered) axis trip latches guard and keeps axis disabled (not ErrorStop).
    {
        axis::AxisModel disabled_axis;
        adapters::FeedbackGuard disabled_guard;
        if(disabled_guard.configure(cfg) != rt::ErrorCode::ok ||
           disabled_guard.apply(disabled_axis, make_feedback(0.0, 0.0, 0.0, 0.0)) !=
               rt::ErrorCode::ok ||
           disabled_guard.apply(disabled_axis, make_feedback(1.0, 0.0, 0.0, 0.0)) !=
               rt::ErrorCode::precondition_failed ||
           !disabled_guard.tripped() ||
           disabled_guard.last_outcome() != adapters::FeedbackGuardOutcome::tripped ||
           disabled_axis.status() != axis::AxisStatus::disabled) {
            return fail("disabled axis trip preserves disabled status");
        }
    }
    axis.set_power_feedback(true);
    axis.reset_error();
    axis.set_power(true);
    if(guard.apply(axis, make_feedback(5.0, 0.0, 0.0, 0.0)) != rt::ErrorCode::ok) {
        return fail("apply succeeds after reset");
    }
    if(!guard.primed() || !near(axis.snapshot().actual_position, 5.0, 1e-12)) {
        return fail("re-primed position after reset");
    }
    return 0;
}

// Rule 9: reanchor() exempts legitimate homing/set_position remapping.
int check_reanchor_remapping()
{
    axis::AxisModel axis;
    axis.set_power(true);

    adapters::FeedbackGuard guard;
    adapters::FeedbackGuardConfig cfg{};
    cfg.max_position_step = 0.05;
    if(guard.configure(cfg) != rt::ErrorCode::ok) {
        return fail("reanchor configure");
    }
    if(guard.apply(axis, make_feedback(10.0, 0.0, 0.0, 0.0)) != rt::ErrorCode::ok) {
        return fail("reanchor baseline");
    }

    const double qnan = std::numeric_limits<double>::quiet_NaN();
    if(guard.reanchor(qnan) != rt::ErrorCode::invalid_argument ||
       !near(guard.last_valid_position(), 10.0, 1e-12)) {
        return fail("reanchor rejects non-finite position");
    }

    axis.home_direct(0.0);
    if(guard.reanchor(0.0) != rt::ErrorCode::ok) {
        return fail("reanchor accepts finite remapped position");
    }
    if(guard.apply(axis, make_feedback(0.02, 0.0, 0.0, 0.0)) != rt::ErrorCode::ok) {
        return fail("post-reanchor step accepted");
    }
    if(!near(axis.snapshot().actual_position, 0.02, 1e-12) || guard.tripped()) {
        return fail("post-reanchor updates actuals cleanly");
    }

    // Reanchor while tripped must fail with precondition_failed.
    if(guard.apply(axis, make_feedback(5.0, 0.0, 0.0, 0.0)) !=
       rt::ErrorCode::precondition_failed) {
        return fail("reanchor setup trip");
    }
    if(guard.reanchor(0.0) != rt::ErrorCode::precondition_failed) {
        return fail("reanchor fails while tripped");
    }
    return 0;
}

// Rule 10: threshold == 0.0 disables checking for that channel.
int check_disabled_thresholds()
{
    axis::AxisModel axis;
    axis.set_power(true);

    adapters::FeedbackGuard guard;
    adapters::FeedbackGuardConfig cfg{};
    cfg.max_position_step = 0.0;
    cfg.max_velocity_abs = 0.0;
    cfg.max_acceleration_abs = 0.0;
    cfg.max_torque_abs = 0.0;
    if(guard.configure(cfg) != rt::ErrorCode::ok) {
        return fail("disabled thresholds configure");
    }
    if(guard.apply(axis, make_feedback(0.0, 0.0, 0.0, 0.0)) != rt::ErrorCode::ok) {
        return fail("disabled thresholds baseline");
    }
    if(guard.apply(axis, make_feedback(1e9, -1e8, 1e8, -1e8)) != rt::ErrorCode::ok) {
        return fail("disabled thresholds permit large finite values");
    }
    if(!near(axis.snapshot().actual_position, 1e9, 1e-3)) {
        return fail("disabled thresholds write actual position");
    }
    return 0;
}

// Rule 11: 10,000-tick deterministic toxic fuzz invariants.
int check_toxic_fuzz_invariants()
{
    axis::AxisModel axis;
    axis.set_power(true);

    adapters::FeedbackGuard guard;
    adapters::FeedbackGuardConfig cfg{};
    cfg.max_position_step = 0.25;
    cfg.max_velocity_abs = 4.0;
    cfg.max_acceleration_abs = 25.0;
    cfg.max_torque_abs = 12.0;
    cfg.max_consecutive_rejects = 2;
    if(guard.configure(cfg) != rt::ErrorCode::ok) {
        return fail("fuzz configure");
    }
    if(guard.apply(axis, make_feedback(0.0, 0.0, 0.0, 0.0)) != rt::ErrorCode::ok) {
        return fail("fuzz prime");
    }

    std::uint64_t rng = 0x5EED12349ABCDEF0ULL;
    auto next_u32 = [&rng]() -> std::uint32_t {
        rng ^= rng >> 12U;
        rng ^= rng << 25U;
        rng ^= rng >> 27U;
        return static_cast<std::uint32_t>((rng * 0x2545F4914F6CDD1DULL) >> 32U);
    };

    double pos_cursor = 0.0;
    std::uint64_t observed_rejects = 0;

    for(int tick = 0; tick < 10000; ++tick) {
        if(guard.tripped()) {
            guard.reset();
            axis.set_power_feedback(true);
            axis.reset_error();
            axis.set_power(true);
            if(guard.apply(axis, make_feedback(pos_cursor, 0.0, 0.0, 0.0)) != rt::ErrorCode::ok) {
                return fail("fuzz re-prime after trip");
            }
        }

        const std::uint32_t mode = next_u32() % 10U;
        adapters::ServoFeedback fb = make_feedback(pos_cursor + 0.01, 1.0, 2.0, -3.0);

        if(mode == 0U) {
            fb.position = std::numeric_limits<double>::quiet_NaN();
            ++observed_rejects;
        } else if(mode == 1U) {
            fb.velocity = std::numeric_limits<double>::infinity();
            ++observed_rejects;
        } else if(mode == 2U) {
            fb.position = pos_cursor + 5.0;
            ++observed_rejects;
        } else if(mode == 3U) {
            fb.velocity = 9.0;
            ++observed_rejects;
        } else if(mode == 4U) {
            fb.acceleration = -30.0;
            ++observed_rejects;
        } else if(mode == 5U) {
            fb.torque = 20.0;
            ++observed_rejects;
        } else {
            pos_cursor += 0.01;
            fb.position = pos_cursor;
        }

        (void)guard.apply(axis, fb);
        const axis::AxisSnapshot snap = axis.snapshot();
        if(!std::isfinite(snap.actual_position) || !std::isfinite(snap.actual_velocity) ||
           !std::isfinite(snap.actual_acceleration) || !std::isfinite(snap.actual_torque)) {
            return fail("fuzz actuals always finite");
        }
        if(std::fabs(snap.actual_velocity) > cfg.max_velocity_abs ||
           std::fabs(snap.actual_acceleration) > cfg.max_acceleration_abs ||
           std::fabs(snap.actual_torque) > cfg.max_torque_abs) {
            return fail("fuzz actuals always within envelope");
        }
    }

    if(observed_rejects == 0U || guard.total_rejects() < observed_rejects) {
        return fail("fuzz observed toxic injections");
    }
    return 0;
}

} // namespace

int main()
{
    if(check_bridge_feedback_atomic_rejection() != 0 ||
       check_configure_validation() != 0 ||
       check_first_sample_priming() != 0 ||
       check_transient_glitch_hold_and_recover() != 0 ||
       check_trip_on_jump_and_envelopes() != 0 ||
       check_latched_fail_closed_and_reset() != 0 ||
       check_reanchor_remapping() != 0 ||
       check_disabled_thresholds() != 0 ||
       check_toxic_fuzz_invariants() != 0) {
        return 1;
    }
    std::printf("PASS feedback guard tests\n");
    return 0;
}
