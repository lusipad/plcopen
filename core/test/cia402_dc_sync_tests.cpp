#include "adapters/cia402_dc_sync.h"

#include <cstdint>
#include <cstdio>
#include <limits>

namespace
{
using namespace plcopen::core;
using adapters::DcPhaseServo;
using adapters::DcPhaseServoConfig;
using adapters::DcPhaseStepOutput;
using adapters::DcSyncDefaultPeriodNs;
using adapters::DcSyncMaxPeriodNs;
using adapters::DcSyncMinPeriodNs;
using adapters::FieldbusCycleMonitor;
using adapters::FieldbusCycleMonitorConfig;
using adapters::FieldbusCycleSample;
using adapters::wrap_dc_phase_error_ns;

int fail(const char *reason)
{
    std::printf("FAIL KB-119 %s\n", reason);
    return 1;
}

std::int64_t iabs64(std::int64_t v)
{
    return v < 0 ? -v : v;
}

int check_phase_wrap_and_rejections()
{
    constexpr std::int64_t kPeriod = 1000000LL;
    constexpr std::int64_t kLargeEpoch = 1000000000000000000LL; // 10^18 ns (~31.7 years)

    std::int64_t err = -999;
    if (wrap_dc_phase_error_ns(0LL, 0LL, kPeriod, err) != rt::ErrorCode::ok || err != 0LL)
    {
        return fail("wrap zero timestamp");
    }

    // Half-period boundaries: must fold into left-closed, right-open [-500000, +500000).
    if (wrap_dc_phase_error_ns(499999LL, 0LL, kPeriod, err) != rt::ErrorCode::ok || err != 499999LL)
    {
        return fail("wrap +499999");
    }
    if (wrap_dc_phase_error_ns(500000LL, 0LL, kPeriod, err) != rt::ErrorCode::ok ||
        err != -500000LL)
    {
        return fail("wrap +500000 right-open boundary");
    }
    if (wrap_dc_phase_error_ns(-500000LL, 0LL, kPeriod, err) != rt::ErrorCode::ok ||
        err != -500000LL)
    {
        return fail("wrap -500000 left-closed boundary");
    }
    if (wrap_dc_phase_error_ns(-500001LL, 0LL, kPeriod, err) != rt::ErrorCode::ok ||
        err != 499999LL)
    {
        return fail("wrap -500001 negative wraparound");
    }

    // 10^18 ns large positive and negative epochs with target_offset_ns.
    if (wrap_dc_phase_error_ns(kLargeEpoch + 180000LL, 0LL, kPeriod, err) != rt::ErrorCode::ok ||
        err != 180000LL)
    {
        return fail("wrap 10^18 + 180000");
    }
    if (wrap_dc_phase_error_ns(kLargeEpoch + 500000LL, 0LL, kPeriod, err) != rt::ErrorCode::ok ||
        err != -500000LL)
    {
        return fail("wrap 10^18 + 500000 half-period");
    }
    if (wrap_dc_phase_error_ns(kLargeEpoch + 499999LL, 0LL, kPeriod, err) != rt::ErrorCode::ok ||
        err != 499999LL)
    {
        return fail("wrap 10^18 + 499999");
    }
    if (wrap_dc_phase_error_ns(kLargeEpoch - 1LL, 0LL, kPeriod, err) != rt::ErrorCode::ok ||
        err != -1LL)
    {
        return fail("wrap 10^18 - 1");
    }
    if (wrap_dc_phase_error_ns(-kLargeEpoch + 250000LL, 500000LL, kPeriod, err) !=
            rt::ErrorCode::ok ||
        err != -250000LL)
    {
        return fail("wrap -10^18 with +500000 target offset");
    }
    if (wrap_dc_phase_error_ns(kLargeEpoch + 100000LL, -499999LL, kPeriod, err) !=
            rt::ErrorCode::ok ||
        err != -400001LL)
    {
        return fail("wrap +10^18 with -499999 target offset");
    }

    // INT64_MIN and INT64_MAX extremes: must never trigger signed overflow when subtracting offset.
    // INT64_MIN = -9223372036854775808 -> (-775808 - 500000) mod 1000000 = -275808.
    const auto min_res =
        wrap_dc_phase_error_ns(std::numeric_limits<std::int64_t>::min(), 500000LL, kPeriod);
    if (!min_res || min_res.value() != -275808LL)
    {
        return fail("wrap INT64_MIN - 500000 overflow safety");
    }
    // INT64_MAX = +9223372036854775807 -> (775807 - (-499999)) mod 1000000 = +275806.
    const auto max_res =
        wrap_dc_phase_error_ns(std::numeric_limits<std::int64_t>::max(), -499999LL, kPeriod);
    if (!max_res || max_res.value() != 275806LL)
    {
        return fail("wrap INT64_MAX - (-499999) overflow safety");
    }

    // Valid period bounds: 100,000 ns (100 us) and 100,000,000 ns (100 ms).
    if (!wrap_dc_phase_error_ns(150000LL, 0LL, DcSyncMinPeriodNs) ||
        wrap_dc_phase_error_ns(150000LL, 0LL, DcSyncMinPeriodNs).value() != -50000LL)
    {
        return fail("wrap min period 100 us");
    }
    if (!wrap_dc_phase_error_ns(125000000LL, 0LL, DcSyncMaxPeriodNs) ||
        wrap_dc_phase_error_ns(125000000LL, 0LL, DcSyncMaxPeriodNs).value() != 25000000LL)
    {
        return fail("wrap max period 100 ms");
    }

    // Invalid period and target_offset rejections (must not mutate out_error_ns).
    std::int64_t sentinel = 123456LL;
    if (wrap_dc_phase_error_ns(0LL, 0LL, DcSyncMinPeriodNs - 1LL, sentinel) !=
            rt::ErrorCode::invalid_argument ||
        wrap_dc_phase_error_ns(0LL, 0LL, DcSyncMaxPeriodNs + 1LL, sentinel) !=
            rt::ErrorCode::invalid_argument ||
        wrap_dc_phase_error_ns(0LL, 0LL, 0LL, sentinel) != rt::ErrorCode::invalid_argument ||
        wrap_dc_phase_error_ns(0LL, 0LL, -kPeriod, sentinel) != rt::ErrorCode::invalid_argument ||
        wrap_dc_phase_error_ns(0LL, -500000LL, kPeriod, sentinel) !=
            rt::ErrorCode::invalid_argument ||
        wrap_dc_phase_error_ns(0LL, 500001LL, kPeriod, sentinel) !=
            rt::ErrorCode::invalid_argument ||
        sentinel != 123456LL)
    {
        return fail("wrap invalid period/offset rejection");
    }

    return 0;
}

int check_servo_config_and_preconditions()
{
    DcPhaseServo servo;
    DcPhaseStepOutput out{};

    if (servo.configured() || servo.locked() ||
        servo.step(true, 0LL, out) != rt::ErrorCode::precondition_failed ||
        out.next_period_ns != 0LL)
    {
        return fail("unconfigured servo step must fail with precondition_failed");
    }

    const DcPhaseServoConfig valid{};
    auto expect_invalid = [&](DcPhaseServoConfig bad, const char *label) -> int {
        if (servo.configure(bad) != rt::ErrorCode::invalid_argument)
        {
            return fail(label);
        }
        return 0;
    };

    {
        auto c = valid;
        c.period_ns = 99999LL;
        if (expect_invalid(c, "period_ns < 100000") != 0)
            return 1;
        c.period_ns = 100000001LL;
        if (expect_invalid(c, "period_ns > 100000000") != 0)
            return 1;
    }
    {
        auto c = valid;
        c.target_offset_ns = -500000LL;
        if (expect_invalid(c, "target_offset_ns == -period_ns/2") != 0)
            return 1;
        c.target_offset_ns = 500001LL;
        if (expect_invalid(c, "target_offset_ns > period_ns/2") != 0)
            return 1;
    }
    {
        auto c = valid;
        c.kp_permille = -1LL;
        if (expect_invalid(c, "kp_permille < 0") != 0)
            return 1;
        c.kp_permille = 1001LL;
        if (expect_invalid(c, "kp_permille > 1000") != 0)
            return 1;
    }
    {
        auto c = valid;
        c.ki_ppm = -1LL;
        if (expect_invalid(c, "ki_ppm < 0") != 0)
            return 1;
        c.ki_ppm = 200001LL;
        if (expect_invalid(c, "ki_ppm > 200000") != 0)
            return 1;
    }
    {
        auto c = valid;
        c.max_adjust_ns = 0LL;
        if (expect_invalid(c, "max_adjust_ns == 0") != 0)
            return 1;
        c.max_adjust_ns = 100001LL;
        if (expect_invalid(c, "max_adjust_ns > period_ns/10") != 0)
            return 1;
    }
    {
        auto c = valid;
        c.lock_tolerance_ns = 0LL;
        if (expect_invalid(c, "lock_tolerance_ns == 0") != 0)
            return 1;
        c.lock_tolerance_ns = 250001LL;
        if (expect_invalid(c, "lock_tolerance_ns > period_ns/4") != 0)
            return 1;
    }
    {
        auto c = valid;
        c.unlock_threshold_ns = c.lock_tolerance_ns - 1LL;
        if (expect_invalid(c, "unlock_threshold_ns < lock_tolerance_ns") != 0)
            return 1;
        c.unlock_threshold_ns = 500001LL;
        if (expect_invalid(c, "unlock_threshold_ns > period_ns/2") != 0)
            return 1;
    }
    {
        auto c = valid;
        c.lock_confirm_cycles = 0U;
        if (expect_invalid(c, "lock_confirm_cycles == 0") != 0)
            return 1;
        c.lock_confirm_cycles = 1025U;
        if (expect_invalid(c, "lock_confirm_cycles > 1024") != 0)
            return 1;
    }

    // Must still be unconfigured after all rejected configs.
    if (servo.configured() || servo.step(true, 0LL, out) != rt::ErrorCode::precondition_failed)
    {
        return fail("rejected configure mutated unconfigured state");
    }

    // Configure valid, lock it, then verify a failed configure preserves config AND lock state.
    DcPhaseServoConfig fast_lock = valid;
    fast_lock.lock_confirm_cycles = 2U;
    if (servo.configure(fast_lock) != rt::ErrorCode::ok || !servo.configured())
    {
        return fail("configure valid fast_lock");
    }
    if (servo.step(true, 1000LL, out) != rt::ErrorCode::ok || out.locked ||
        servo.step(true, 1000LL, out) != rt::ErrorCode::ok || !out.locked || !servo.locked())
    {
        return fail("two-cycle lock confirmation");
    }
    const std::int64_t saved_integral = servo.integral_ppm();
    DcPhaseServoConfig bad_after = fast_lock;
    bad_after.max_adjust_ns = 0LL;
    if (servo.configure(bad_after) != rt::ErrorCode::invalid_argument || !servo.configured() ||
        !servo.locked() || servo.config().lock_confirm_cycles != 2U ||
        servo.integral_ppm() != saved_integral)
    {
        return fail("failed configure mutated active servo state");
    }

    // Sign convention & clamping check:
    // phase_error_ns > 0 (late wakeup) -> adjust_ns > 0 -> next_period_ns < period_ns.
    // phase_error_ns < 0 (early wakeup) -> adjust_ns < 0 -> next_period_ns > period_ns.
    servo.reset();
    if (servo.locked() || servo.integral_ppm() != 0LL)
    {
        return fail("servo reset cleared runtime state");
    }
    if (servo.step(true, 10000LL, out) != rt::ErrorCode::ok || out.phase_error_ns != 10000LL ||
        out.adjust_ns <= 0LL || out.next_period_ns != DcSyncDefaultPeriodNs - out.adjust_ns)
    {
        return fail("late wakeup sign convention");
    }
    servo.reset();
    if (servo.step(true, -10000LL, out) != rt::ErrorCode::ok || out.phase_error_ns != -10000LL ||
        out.adjust_ns >= 0LL || out.next_period_ns != DcSyncDefaultPeriodNs - out.adjust_ns)
    {
        return fail("early wakeup sign convention");
    }
    servo.reset();
    if (servo.step(true, 400000LL, out) != rt::ErrorCode::ok || out.adjust_ns != 20000LL ||
        out.next_period_ns != 980000LL)
    {
        return fail("positive max_adjust_ns clamp");
    }
    servo.reset();
    if (servo.step(true, -400000LL, out) != rt::ErrorCode::ok || out.adjust_ns != -20000LL ||
        out.next_period_ns != 1020000LL)
    {
        return fail("negative max_adjust_ns clamp");
    }

    return 0;
}

int check_crystal_drift_lock_and_relock()
{
    constexpr std::int64_t kEpoch = 1000000000000000000LL; // 10^18 ns
    constexpr std::int64_t kPeriod = 1000000LL;            // 1 ms
    constexpr std::int64_t kInitialPhaseNs = 180000LL;     // +180 us initial phase offset
    constexpr std::int64_t kDriftPerCycleNs = 150LL;       // +150 ppm crystal drift (+150 ns/ms)

    // 1. Open-loop baseline over 1,000 cycles: constant 1 ms sleep accumulates +150,000 ns drift.
    std::int64_t open_loop_dc_ns = kEpoch;
    for (int k = 0; k < 1000; ++k)
    {
        open_loop_dc_ns += kPeriod + kDriftPerCycleNs;
    }
    const auto open_loop_err = wrap_dc_phase_error_ns(open_loop_dc_ns, 0LL, kPeriod);
    if (!open_loop_err || open_loop_err.value() != 150000LL)
    {
        return fail("open-loop 1000-cycle +150 ppm drift baseline");
    }

    // 2. Closed-loop PI phase lock from +180,000 ns initial offset under +150 ppm crystal drift.
    DcPhaseServo servo;
    const DcPhaseServoConfig cfg{};
    if (servo.configure(cfg) != rt::ErrorCode::ok)
    {
        return fail("configure default DcPhaseServo");
    }

    std::int64_t slave_dc_ns = kEpoch + kInitialPhaseNs;
    DcPhaseStepOutput out{};
    for (int k = 0; k < 300; ++k)
    {
        if (servo.step(true, slave_dc_ns, out) != rt::ErrorCode::ok)
        {
            return fail("closed-loop step during 300-cycle convergence");
        }
        if (out.next_period_ns < kPeriod - cfg.max_adjust_ns ||
            out.next_period_ns > kPeriod + cfg.max_adjust_ns)
        {
            return fail("closed-loop next_period_ns exceeded +-max_adjust_ns");
        }
        slave_dc_ns += out.next_period_ns + kDriftPerCycleNs;
    }

    if (!servo.locked() || !out.locked || iabs64(out.phase_error_ns) > 2000LL)
    {
        return fail("closed-loop failed to lock within 300 cycles to |e| <= 2000 ns");
    }

    // Continue through cycle 1000 to verify zero unidirectional cumulative drift.
    for (int k = 300; k < 1000; ++k)
    {
        if (servo.step(true, slave_dc_ns, out) != rt::ErrorCode::ok || !servo.locked() ||
            iabs64(out.phase_error_ns) > 2000LL)
        {
            return fail("closed-loop steady-state drift hold over 1000 cycles");
        }
        slave_dc_ns += out.next_period_ns + kDriftPerCycleNs;
    }

    // 3. Hysteresis band: perturbation with lock_tolerance_ns < |e| <= unlock_threshold_ns
    // keeps locked() == true while zeroing consecutive_in_band_cycles(); when unlocked, a sample
    // in the hysteresis band also resets consecutive_in_band_cycles() to 0 without locking.
    {
        DcPhaseStepOutput hyst_out{};
        const std::int64_t aligned_base = (slave_dc_ns / kPeriod) * kPeriod;
        if (servo.step(true, aligned_base + 12000LL, hyst_out) != rt::ErrorCode::ok ||
            !servo.locked() || !hyst_out.locked || servo.consecutive_in_band_cycles() != 0U)
        {
            return fail("hysteresis band should preserve lock while resetting streak");
        }

        DcPhaseServo unlocked_hyst;
        if (unlocked_hyst.configure(cfg) != rt::ErrorCode::ok)
        {
            return fail("configure unlocked_hyst");
        }
        for (int k = 0; k < 31; ++k)
        {
            if (unlocked_hyst.step(true, 1000LL, hyst_out) != rt::ErrorCode::ok ||
                unlocked_hyst.locked())
            {
                return fail("unlocked_hyst 31 in-band cycles");
            }
        }
        if (unlocked_hyst.consecutive_in_band_cycles() != 31U ||
            unlocked_hyst.step(true, 12000LL, hyst_out) != rt::ErrorCode::ok ||
            unlocked_hyst.locked() || unlocked_hyst.consecutive_in_band_cycles() != 0U)
        {
            return fail("unlocked hysteresis band must reset streak without locking");
        }
    }

    // 4. Single-tick !dc_valid dropout: immediately unlocks, holds integral unchanged,
    // outputs adjust_ns == 0 and next_period_ns == period_ns, then requires full 32-cycle relock.
    const std::int64_t held_integral = servo.integral_ppm();
    if (servo.step(false, slave_dc_ns, out) != rt::ErrorCode::ok || servo.locked() || out.locked ||
        servo.consecutive_in_band_cycles() != 0U || servo.integral_ppm() != held_integral ||
        out.adjust_ns != 0LL || out.next_period_ns != kPeriod)
    {
        return fail("!dc_valid must immediately unlock, hold integral, and emit nominal period");
    }
    slave_dc_ns += out.next_period_ns + kDriftPerCycleNs;

    // Next 31 valid in-band cycles must stay unlocked; 32nd cycle (or soon after if transient
    // settles within band) re-locks once 32 consecutive in-band samples accumulate.
    int relock_cycles = -1;
    for (int k = 0; k < 80; ++k)
    {
        if (servo.step(true, slave_dc_ns, out) != rt::ErrorCode::ok)
        {
            return fail("step after !dc_valid");
        }
        if (k < 31 && servo.locked())
        {
            return fail("relocked before full 32-cycle confirmation window after !dc_valid");
        }
        if (servo.locked() && relock_cycles < 0)
        {
            relock_cycles = k + 1;
        }
        slave_dc_ns += out.next_period_ns + kDriftPerCycleNs;
    }
    if (relock_cycles < 32 || !servo.locked() || iabs64(out.phase_error_ns) > 2000LL)
    {
        return fail("failed to re-lock after !dc_valid recovery");
    }

    // 5. Phase jump > unlock_threshold_ns (+45,000 ns > 25,000 ns): immediately unlocks,
    // then re-converges and re-locks under ongoing +150 ppm drift.
    slave_dc_ns += 45000LL;
    if (servo.step(true, slave_dc_ns, out) != rt::ErrorCode::ok || servo.locked() || out.locked ||
        servo.consecutive_in_band_cycles() != 0U)
    {
        return fail("large phase jump > unlock_threshold_ns failed to unlock immediately");
    }
    slave_dc_ns += out.next_period_ns + kDriftPerCycleNs;

    for (int k = 0; k < 250; ++k)
    {
        if (servo.step(true, slave_dc_ns, out) != rt::ErrorCode::ok)
        {
            return fail("step during phase-jump recovery");
        }
        slave_dc_ns += out.next_period_ns + kDriftPerCycleNs;
    }
    if (!servo.locked() || iabs64(out.phase_error_ns) > 2000LL)
    {
        return fail("failed to re-lock after +45 us phase jump");
    }

    return 0;
}

int check_fieldbus_cycle_monitor()
{
    FieldbusCycleMonitor mon;
    FieldbusCycleSample sample{};
    sample.scheduled_wakeup_ns = 1000000LL;
    sample.actual_wakeup_ns = 1000000LL;
    sample.io_duration_ns = 40000LL;
    sample.cycle_total_ns = 120000LL;
    sample.dc_valid = true;
    sample.dc_phase_error_ns = 0LL;
    sample.observed_wkc = 3U;

    if (mon.configured() || mon.record(sample) != rt::ErrorCode::precondition_failed ||
        mon.passes_timing_gate(50000LL, 50000LL))
    {
        return fail("unconfigured monitor must reject record and fail timing gate");
    }

    // Invalid configuration checks.
    const FieldbusCycleMonitorConfig valid_cfg{};
    {
        auto bad = valid_cfg;
        bad.period_ns = 99999LL;
        if (mon.configure(bad) != rt::ErrorCode::invalid_argument)
            return fail("monitor period_ns < 100000");
        bad.period_ns = 100000001LL;
        if (mon.configure(bad) != rt::ErrorCode::invalid_argument)
            return fail("monitor period_ns > 100000000");
    }
    {
        auto bad = valid_cfg;
        bad.io_budget_ns = 0LL;
        if (mon.configure(bad) != rt::ErrorCode::invalid_argument)
            return fail("monitor io_budget_ns == 0");
        bad.io_budget_ns = 1000001LL;
        if (mon.configure(bad) != rt::ErrorCode::invalid_argument)
            return fail("monitor io_budget_ns > period_ns");
    }
    {
        auto bad = valid_cfg;
        bad.expected_wkc = 0U;
        if (mon.configure(bad) != rt::ErrorCode::invalid_argument)
            return fail("monitor expected_wkc == 0");
    }

    if (mon.configure(valid_cfg) != rt::ErrorCode::ok || !mon.configured() ||
        mon.passes_timing_gate(50000LL, 50000LL))
    {
        return fail("configured empty monitor must fail timing gate until total_cycles > 0");
    }

    // Record 3 clean nominal cycles with known wakeup jitter, DC valid/invalid mix, and I/O budget
    // exceedance (without cycle overrun).
    // Cycle 1: scheduled 1,000,000, actual 998,000 (-2,000 latency), dc_valid = true (-1,500).
    FieldbusCycleSample c1{};
    c1.scheduled_wakeup_ns = 1000000LL;
    c1.actual_wakeup_ns = 998000LL;
    c1.io_duration_ns = 60000LL;
    c1.cycle_total_ns = 180000LL;
    c1.dc_valid = true;
    c1.dc_phase_error_ns = -1500LL;
    c1.observed_wkc = 3U;
    if (mon.record(c1) != rt::ErrorCode::ok)
    {
        return fail("record clean cycle 1");
    }

    // Cycle 2: scheduled 2,000,000, actual 2,005,000 (+5,000 latency; interval = 1,007,000 ->
    // +7,000 interval error), io_duration = 125,000 (> 100,000 budget, <= 1,000,000 period),
    // dc_valid = false (ignored dc_phase_error_ns = 999,999).
    FieldbusCycleSample c2{};
    c2.scheduled_wakeup_ns = 2000000LL;
    c2.actual_wakeup_ns = 2005000LL;
    c2.io_duration_ns = 125000LL;
    c2.cycle_total_ns = 240000LL;
    c2.dc_valid = false;
    c2.dc_phase_error_ns = 999999LL;
    c2.observed_wkc = 3U;
    if (mon.record(c2) != rt::ErrorCode::ok)
    {
        return fail("record clean cycle 2");
    }

    // Cycle 3: scheduled 3,000,000, actual 2,996,000 (-4,000 latency; interval = 991,000 ->
    // -9,000 interval error), dc_valid = true (+3,200).
    FieldbusCycleSample c3{};
    c3.scheduled_wakeup_ns = 3000000LL;
    c3.actual_wakeup_ns = 2996000LL;
    c3.io_duration_ns = 80000LL;
    c3.cycle_total_ns = 190000LL;
    c3.dc_valid = true;
    c3.dc_phase_error_ns = 3200LL;
    c3.observed_wkc = 3U;
    if (mon.record(c3) != rt::ErrorCode::ok)
    {
        return fail("record clean cycle 3");
    }

    // Non-mutation on failed configure after valid data is collected.
    {
        auto bad = valid_cfg;
        bad.expected_wkc = 0U;
        if (mon.configure(bad) != rt::ErrorCode::invalid_argument ||
            mon.summary().total_cycles != 3U)
        {
            return fail("failed monitor configure mutated summary");
        }
    }

    const auto &s = mon.summary();
    if (s.total_cycles != 3U || s.min_wakeup_latency_ns != -4000LL ||
        s.max_wakeup_latency_ns != 5000LL || s.max_abs_wakeup_latency_ns != 5000LL ||
        s.interval_samples != 2U || s.min_interval_error_ns != -9000LL ||
        s.max_interval_error_ns != 7000LL || s.max_abs_interval_error_ns != 9000LL ||
        s.missed_tick_count != 0U || s.max_io_duration_ns != 125000LL ||
        s.io_budget_exceeded_count != 1U || s.overrun_count != 0U || s.wkc_mismatch_count != 0U ||
        s.dc_samples != 2U || s.min_dc_phase_error_ns != -1500LL ||
        s.max_dc_phase_error_ns != 3200LL || s.max_abs_dc_phase_error_ns != 3200LL ||
        s.starvation_count != 0U || s.timestamp_violation_count != 0U)
    {
        return fail("summary field mismatch on 3-cycle baseline");
    }

    // Threshold checks on passes_timing_gate:
    if (!mon.passes_timing_gate(9000LL, 3200LL) || mon.passes_timing_gate(8999LL, 3200LL) ||
        mon.passes_timing_gate(9000LL, 3199LL) || mon.passes_timing_gate(-1LL, 5000LL) ||
        mon.passes_timing_gate(10000LL, -1LL))
    {
        return fail("passes_timing_gate threshold boundary");
    }

    // Now test each hard gate failure condition independently:
    // A. 3 ms gap (2 missed ticks)
    {
        FieldbusCycleMonitor m = mon;
        FieldbusCycleSample gap = c3;
        gap.scheduled_wakeup_ns = 6000000LL;
        gap.actual_wakeup_ns = 5996000LL; // interval = 3,000,000 ns -> 2 missed ticks
        if (m.record(gap) != rt::ErrorCode::ok || m.summary().missed_tick_count != 2U ||
            m.summary().max_interval_error_ns != 2000000LL ||
            m.passes_timing_gate(5000000LL, 5000000LL))
        {
            return fail("3 ms gap missed_tick_count == 2 and timing gate flip");
        }
    }

    // B. Cycle total overrun (> 1,000,000 ns)
    {
        FieldbusCycleMonitor m = mon;
        FieldbusCycleSample ovr = c3;
        ovr.scheduled_wakeup_ns = 4000000LL;
        ovr.actual_wakeup_ns = 3996000LL;
        ovr.cycle_total_ns = 1000001LL;
        if (m.record(ovr) != rt::ErrorCode::ok || m.summary().overrun_count != 1U ||
            m.passes_timing_gate(50000LL, 50000LL))
        {
            return fail("cycle overrun_count and timing gate flip");
        }
    }

    // C. WKC mismatch (observed_wkc != expected_wkc)
    {
        FieldbusCycleMonitor m = mon;
        FieldbusCycleSample wkc = c3;
        wkc.scheduled_wakeup_ns = 4000000LL;
        wkc.actual_wakeup_ns = 3996000LL;
        wkc.observed_wkc = 2U;
        if (m.record(wkc) != rt::ErrorCode::ok || m.summary().wkc_mismatch_count != 1U ||
            m.passes_timing_gate(50000LL, 50000LL))
        {
            return fail("wkc_mismatch_count and timing gate flip");
        }
    }

    // D. Planning starvation
    {
        FieldbusCycleMonitor m = mon;
        FieldbusCycleSample stv = c3;
        stv.scheduled_wakeup_ns = 4000000LL;
        stv.actual_wakeup_ns = 3996000LL;
        stv.planning_starved = true;
        if (m.record(stv) != rt::ErrorCode::ok || m.summary().starvation_count != 1U ||
            m.passes_timing_gate(50000LL, 50000LL))
        {
            return fail("starvation_count and timing gate flip");
        }
    }

    // E. Negative durations and non-monotonic wakeup timestamps (equal & backward)
    {
        FieldbusCycleMonitor m = mon;
        FieldbusCycleSample neg_io = c3;
        neg_io.actual_wakeup_ns = 3996000LL;
        neg_io.io_duration_ns = -1LL;
        if (m.record(neg_io) != rt::ErrorCode::invalid_argument ||
            m.summary().timestamp_violation_count != 1U || m.summary().total_cycles != 3U ||
            m.passes_timing_gate(50000LL, 50000LL))
        {
            return fail("negative io_duration_ns rejection");
        }

        FieldbusCycleSample neg_tot = c3;
        neg_tot.actual_wakeup_ns = 3996000LL;
        neg_tot.cycle_total_ns = -5LL;
        if (m.record(neg_tot) != rt::ErrorCode::invalid_argument ||
            m.summary().timestamp_violation_count != 2U)
        {
            return fail("negative cycle_total_ns rejection");
        }

        FieldbusCycleSample eq_ts = c3; // actual_wakeup_ns == 2,996,000 (prev)
        if (m.record(eq_ts) != rt::ErrorCode::invalid_argument ||
            m.summary().timestamp_violation_count != 3U)
        {
            return fail("equal actual_wakeup_ns rejection");
        }

        FieldbusCycleSample back_ts = c3;
        back_ts.actual_wakeup_ns = 2995999LL; // < prev
        if (m.record(back_ts) != rt::ErrorCode::invalid_argument ||
            m.summary().timestamp_violation_count != 4U || m.summary().total_cycles != 3U)
        {
            return fail("backward actual_wakeup_ns rejection");
        }

        // Even after a subsequent valid cycle, timestamp_violation_count keeps gate false.
        FieldbusCycleSample after = c3;
        after.scheduled_wakeup_ns = 4000000LL;
        after.actual_wakeup_ns = 3996000LL;
        if (m.record(after) != rt::ErrorCode::ok || m.summary().total_cycles != 4U ||
            m.passes_timing_gate(50000LL, 50000LL))
        {
            return fail("timestamp_violation_count must keep timing gate permanently false");
        }

        // reset() clears summary & violations while preserving configuration.
        m.reset();
        if (!m.configured() || m.summary().total_cycles != 0U ||
            m.summary().timestamp_violation_count != 0U || m.record(c1) != rt::ErrorCode::ok ||
            !m.passes_timing_gate(5000LL, 5000LL))
        {
            return fail("monitor reset failed to clear violation state");
        }
    }

    return 0;
}

} // namespace

int main()
{
    if (check_phase_wrap_and_rejections() != 0 || check_servo_config_and_preconditions() != 0 ||
        check_crystal_drift_lock_and_relock() != 0 || check_fieldbus_cycle_monitor() != 0)
    {
        return 1;
    }
    std::printf("PASS KB-119 cia402_dc_sync_tests\n");
    return 0;
}
