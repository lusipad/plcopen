#include "bench_audit.h"
#include "failing_csv_buffer.h"
#include "../../core/demo/cia402_single_axis_runner.h"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

using namespace plcopen::tools::twin;

namespace
{

BenchRunHeader make_header(const char *run_id = "run_a0", std::int64_t period_ns = 1'000'000,
                           const char *load_tag = "disc_1kg", double counts_per_unit = 4096.0)
{
    BenchRunHeader h{};
    h.run_id = run_id;
    h.period_ns = period_ns;
    h.load_tag = load_tag;
    h.counts_per_unit = counts_per_unit;
    h.zero_offset_counts = 100;
    h.expected_wkc = 3;
    h.has_load_sensor = false;
    return h;
}

BenchRunLog make_settling_run(const char *run_id, std::int64_t period_ns, const char *load_tag,
                              int settle_enter_tick, double peak_units, int total_ticks = 400,
                              bool with_sample_seq = true, bool all_missing = false,
                              int wkc_override_at_10 = -1)
{
    BenchRunLog log{};
    log.header = make_header(run_id, period_ns, load_tag, 10000.0);
    const double target = 1.0;
    for (int k = 0; k < total_ticks; ++k)
    {
        BenchCycleRow row{};
        row.cmd_seq = static_cast<std::uint64_t>(k);
        row.has_sample_seq = with_sample_seq;
        row.sample_seq = with_sample_seq ? (static_cast<std::uint64_t>(k) + 1ULL) : 0ULL;
        row.host_ns = static_cast<std::int64_t>(k) * period_ns;
        row.dc_ns = 500'000 + row.host_ns;
        const double cmd_pos = (k < 40) ? (target * static_cast<double>(k) / 40.0) : target;
        double meas_pos = target;
        if (k < settle_enter_tick)
        {
            const double progress =
                static_cast<double>(k) / static_cast<double>(settle_enter_tick);
            if (k == settle_enter_tick / 2)
                meas_pos = peak_units;
            else
                meas_pos = progress * 0.98 * target; // stays outside [0.99, 1.01] until enter tick
        }
        else
        {
            // Small sub-tolerance post-settle ripple (+/- 0.002 units inside +/- 0.01 band).
            meas_pos = target + ((k % 2 == 0) ? 0.002 : -0.002);
        }
        row.sent_counts = log.header.zero_offset_counts +
                          static_cast<std::int64_t>(std::llround(cmd_pos * log.header.counts_per_unit));
        row.raw_encoder_counts =
            log.header.zero_offset_counts +
            static_cast<std::int64_t>(std::llround(meas_pos * log.header.counts_per_unit));
        row.statusword = 0x1237;
        row.wkc = (k == 10 && wkc_override_at_10 >= 0) ? wkc_override_at_10 : log.header.expected_wkc;
        row.valid = !all_missing;
        log.rows.push_back(row);
    }
    return log;
}

int check_single_run_ramp_and_freshness()
{
    // §5 / D1: +64 counts/tick constant-step ramp with 1-tick feedback lag.
    BenchRunLog ramp{};
    ramp.header = make_header("ramp_64", 1'000'000, "no_load", 4096.0);
    ramp.header.zero_offset_counts = 0;
    for (int k = 0; k < 50; ++k)
    {
        BenchCycleRow row{};
        row.cmd_seq = static_cast<std::uint64_t>(k);
        row.has_sample_seq = true;
        row.sample_seq = static_cast<std::uint64_t>(k) + 100ULL;
        row.host_ns = static_cast<std::int64_t>(k) * 1'000'000;
        row.dc_ns = 10'000 + row.host_ns + ((k == 25) ? -12'500 : 4'000);
        row.sent_counts = (static_cast<std::int64_t>(k) + 1) * 64;
        row.raw_encoder_counts = static_cast<std::int64_t>(k) * 64;
        row.statusword = 0x0237;
        row.wkc = 3;
        row.valid = true;
        ramp.rows.push_back(row);
    }

    SingleRunAudit audit{};
    if (!audit_single_run(ramp, audit))
    {
        std::puts("FAIL audit_single_run rejected valid +64 ramp");
        return 1;
    }
    const double expected_err = 64.0 / 4096.0;
    if (!audit.ramp_one_step_verified || audit.ramp_step_counts != 64 ||
        audit.total_cycles != 50 || audit.valid_samples != 50 || audit.missing_samples != 0 ||
        audit.freshness_unknown_samples != 0 || audit.stale_or_out_of_order_samples != 0 ||
        audit.wkc_anomaly_count != 0 || audit.cycle_overrun_count != 0 ||
        audit.max_abs_dc_drift_ns != 16'500 ||
        audit.sensor_scope != SensorScope::motor_only ||
        std::string(sensor_scope_name(audit.sensor_scope)) != "motor_only" ||
        std::abs(audit.peak_following_error_units - expected_err) > 1e-12 ||
        std::abs(audit.rms_following_error_units - expected_err) > 1e-12)
    {
        std::puts("FAIL +64 ramp metrics or DC drift mismatch");
        return 1;
    }

    // Load sensor flag switches scope to load_and_motor; perturbing 1 encoder reading breaks ramp.
    ramp.header.has_load_sensor = true;
    ramp.rows[17].raw_encoder_counts += 1;
    if (!audit_single_run(ramp, audit) || audit.ramp_one_step_verified ||
        audit.sensor_scope != SensorScope::load_and_motor ||
        std::string(sensor_scope_name(audit.sensor_scope)) != "load_and_motor")
    {
        std::puts("FAIL perturbed ramp or load_and_motor scope");
        return 1;
    }

    // Anti-spoofing rule: normal WKC and incrementing cmd_seq MUST NOT imply sample freshness
    // when has_sample_seq is false. Also verify stale/reordered sample_seq, WKC, and overrun counts.
    BenchRunLog mixed{};
    mixed.header = make_header("mixed_anomalies", 1'000'000, "disc_1kg", 1000.0);
    for (int k = 0; k < 6; ++k)
    {
        BenchCycleRow row{};
        row.cmd_seq = static_cast<std::uint64_t>(k);
        row.host_ns = static_cast<std::int64_t>(k) * 1'000'000 + (k >= 4 ? 800'000 : 0);
        row.dc_ns = row.host_ns;
        row.sent_counts = 1000;
        row.raw_encoder_counts = 900;
        row.statusword = 0x0237;
        row.wkc = (k == 2) ? 1 : 3;
        row.valid = (k != 5);
        row.has_sample_seq = (k >= 2 && k <= 4);
        if (k == 2 || k == 3)
            row.sample_seq = 10; // stale duplicate at tick 3
        else if (k == 4)
            row.sample_seq = 9; // out-of-order
        mixed.rows.push_back(row);
    }
    if (!audit_single_run(mixed, audit) || audit.total_cycles != 6 || audit.valid_samples != 5 ||
        audit.missing_samples != 1 || audit.freshness_unknown_samples != 2 ||
        audit.stale_or_out_of_order_samples != 2 || audit.wkc_anomaly_count != 1 ||
        audit.cycle_overrun_count != 1)
    {
        std::puts("FAIL freshness_unknown, stale, wkc, or overrun accounting");
        return 1;
    }

    // Metadata and empty-row rejections.
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    BenchRunLog bad = ramp;
    bad.rows.clear();
    if (audit_single_run(bad, audit))
    {
        std::puts("FAIL empty rows accepted");
        return 1;
    }
    bad = ramp;
    bad.header.period_ns = 0;
    if (audit_single_run(bad, audit))
    {
        std::puts("FAIL zero period_ns accepted");
        return 1;
    }
    bad = ramp;
    bad.header.load_tag.clear();
    if (audit_single_run(bad, audit))
    {
        std::puts("FAIL empty load_tag accepted");
        return 1;
    }
    for (double bad_scale : {0.0, nan, inf, -inf})
    {
        bad = ramp;
        bad.header.counts_per_unit = bad_scale;
        if (audit_single_run(bad, audit))
        {
            std::puts("FAIL invalid counts_per_unit accepted");
            return 1;
        }
    }
    bad = ramp;
    bad.header.expected_wkc = 0;
    if (audit_single_run(bad, audit))
    {
        std::puts("FAIL non-positive expected_wkc accepted");
        return 1;
    }
    return 0;
}

int check_probe_events()
{
    BenchRunHeader header = make_header("probe_run", 1'000'000, "fixture", 4000.0);
    header.zero_offset_counts = 200;

    // hw_units = (4200 - 200) / 4000 = 1.0000; (8204 - 200) / 4000 = 2.0010.
    std::vector<ProbeLatchEvent> events = {
        {1, 4200, 1.0005, 0},
        {2, 8204, 2.0000, 1},
    };
    ProbeAuditSummary summary{};
    if (!audit_probe_events(header, events, 0.002, 1, summary) || !summary.all_passed ||
        summary.total_events != 2 || summary.passed_events != 2 || summary.failed_events != 0 ||
        std::abs(summary.max_observed_unit_diff - 0.001) > 1e-12 ||
        summary.max_observed_tick_delta != 1)
    {
        std::puts("FAIL within-tolerance probe audit");
        return 1;
    }

    // Event 3 exceeds unit tolerance; event 4 exceeds tick tolerance.
    events.push_back({3, 4220, 1.0000, 1}); // hw=1.005, diff=0.005 > 0.002
    events.push_back({4, 4200, 1.0000, 3}); // tick_delta=3 > 1
    if (!audit_probe_events(header, events, 0.002, 1, summary) || summary.all_passed ||
        summary.total_events != 4 || summary.passed_events != 2 || summary.failed_events != 2 ||
        std::abs(summary.max_observed_unit_diff - 0.005) > 1e-12 ||
        summary.max_observed_tick_delta != 3)
    {
        std::puts("FAIL out-of-tolerance probe detection");
        return 1;
    }

    // Empty probe table does not claim all_passed.
    if (!audit_probe_events(header, {}, 0.002, 1, summary) || summary.all_passed ||
        summary.total_events != 0)
    {
        std::puts("FAIL empty probe table handling");
        return 1;
    }

    // Malformed tolerance / event rejection.
    if (audit_probe_events(header, events, -0.001, 1, summary) ||
        audit_probe_events(header, events, 0.002, -1, summary) ||
        audit_probe_events(header, {{1, 4200, std::numeric_limits<double>::quiet_NaN(), 0}}, 0.002,
                           1, summary))
    {
        std::puts("FAIL invalid probe inputs accepted");
        return 1;
    }
    return 0;
}

int check_ab_evaluation_five_verdicts()
{
    AbProcessGate gate{};
    gate.target_units = 1.0;
    gate.tolerance_units = 0.01;
    gate.confirm_window_ms = 20.0;
    gate.timeout_ms = 350.0;
    gate.max_overshoot_pct = 5.0;
    gate.min_meaningful_gain_ms = 10.0;

    // 1. effective: T_A = {220, 224, 222} (confirm at +20 => {240, 244, 242}, range 4 ms),
    //    T_B = {100, 103, 101} (confirm at +20 => {120, 123, 121}, range 3 ms).
    //    Paired gains = {120, 121, 121}, median = 121 ms > repeat_noise (4 ms) and >= 10 ms.
    std::vector<BenchRunLog> a_eff = {
        make_settling_run("a0", 1'000'000, "disc_1kg", 220, 1.03),
        make_settling_run("a1", 1'000'000, "disc_1kg", 224, 1.03),
        make_settling_run("a2", 1'000'000, "disc_1kg", 222, 1.03),
    };
    std::vector<BenchRunLog> b_eff = {
        make_settling_run("b0", 1'000'000, "disc_1kg", 100, 1.01),
        make_settling_run("b1", 1'000'000, "disc_1kg", 103, 1.01),
        make_settling_run("b2", 1'000'000, "disc_1kg", 101, 1.01),
    };
    AbEvaluationResult res{};
    if (!evaluate_ab_runs(a_eff, b_eff, gate, res) || res.verdict != AbVerdict::effective ||
        std::string(ab_verdict_name(res.verdict)) != "effective" ||
        std::abs(res.repeat_noise_ms - 4.0) > 1e-9 || !res.median_gain_ms ||
        std::abs(*res.median_gain_ms - 121.0) > 1e-9 || !res.worst_gain_ms ||
        std::abs(*res.worst_gain_ms - 120.0) > 1e-9 ||
        std::abs(res.max_post_settle_ripple_b_units - 0.002) > 1e-9)
    {
        std::puts("FAIL effective A/B verdict or paired median/noise stats");
        return 1;
    }

    // Verify missing sample inside the confirmation window resets the 20 ms hold window.
    BenchRunLog b_drop = make_settling_run("b_drop", 1'000'000, "disc_1kg", 100, 1.005);
    b_drop.rows[110].valid = false; // breaks [100..120], restarts at 111 -> confirms at 131 ms
    if (!evaluate_ab_runs({a_eff[0]}, {b_drop}, gate, res) ||
        res.metrics_b[0].confirmed_ms != 131.0)
    {
        std::puts("FAIL missing sample did not reset confirmation window");
        return 1;
    }

    // 2. within_noise: improvement (3 ms) <= repeat_noise_ms (6 ms).
    AbProcessGate low_gate = gate;
    low_gate.min_meaningful_gain_ms = 2.0;
    std::vector<BenchRunLog> a_noisy = {
        make_settling_run("an0", 1'000'000, "disc_1kg", 200, 1.02),
        make_settling_run("an1", 1'000'000, "disc_1kg", 206, 1.02),
    };
    std::vector<BenchRunLog> b_noisy = {
        make_settling_run("bn0", 1'000'000, "disc_1kg", 197, 1.01),
        make_settling_run("bn1", 1'000'000, "disc_1kg", 203, 1.01),
    };
    if (!evaluate_ab_runs(a_noisy, b_noisy, low_gate, res) ||
        res.verdict != AbVerdict::within_noise ||
        std::string(ab_verdict_name(res.verdict)) != "within_noise")
    {
        std::puts("FAIL within_noise verdict");
        return 1;
    }

    // 3. condition_mismatch: 1 ms vs 2 ms period, and differing load_tag.
    std::vector<BenchRunLog> b_2ms = {
        make_settling_run("b_2ms", 2'000'000, "disc_1kg", 50, 1.01, 200),
    };
    if (!evaluate_ab_runs({a_eff[0]}, b_2ms, gate, res) ||
        res.verdict != AbVerdict::condition_mismatch || !res.period_mismatch ||
        res.load_mismatch || res.period_ns_a != 1'000'000 || res.period_ns_b != 2'000'000 ||
        res.median_gain_ms.has_value())
    {
        std::puts("FAIL period condition_mismatch verdict");
        return 1;
    }
    std::vector<BenchRunLog> b_heavy = {
        make_settling_run("b_heavy", 1'000'000, "disc_2kg", 100, 1.01),
    };
    if (!evaluate_ab_runs({a_eff[0]}, b_heavy, gate, res) ||
        res.verdict != AbVerdict::condition_mismatch || res.period_mismatch || !res.load_mismatch ||
        res.median_gain_ms.has_value())
    {
        std::puts("FAIL load_tag condition_mismatch verdict");
        return 1;
    }

    // 4. pending_verification: all samples missing OR all freshness unknown.
    std::vector<BenchRunLog> b_missing = {
        make_settling_run("b_miss", 1'000'000, "disc_1kg", 100, 1.01, 400, true, true),
    };
    if (!evaluate_ab_runs({a_eff[0]}, b_missing, gate, res) ||
        res.verdict != AbVerdict::pending_verification)
    {
        std::puts("FAIL all-missing pending_verification verdict");
        return 1;
    }
    std::vector<BenchRunLog> b_unverified = {
        make_settling_run("b_noseq", 1'000'000, "disc_1kg", 100, 1.01, 400, false, false),
    };
    if (!evaluate_ab_runs({a_eff[0]}, b_unverified, gate, res) ||
        res.verdict != AbVerdict::pending_verification)
    {
        std::puts("FAIL freshness-unknown pending_verification verdict");
        return 1;
    }

    // 5. constraint_violated: overshoot > 5%, timeout, or WKC anomaly in candidate B.
    std::vector<BenchRunLog> b_overshoot = {
        make_settling_run("b_os", 1'000'000, "disc_1kg", 100, 1.085), // 8.5% > 5.0%
    };
    if (!evaluate_ab_runs({a_eff[0]}, b_overshoot, gate, res) ||
        res.verdict != AbVerdict::constraint_violated)
    {
        std::puts("FAIL overshoot constraint_violated verdict");
        return 1;
    }
    std::vector<BenchRunLog> b_wkc = {
        make_settling_run("b_wkc", 1'000'000, "disc_1kg", 100, 1.01, 400, true, false, 1),
    };
    if (!evaluate_ab_runs({a_eff[0]}, b_wkc, gate, res) ||
        res.verdict != AbVerdict::constraint_violated)
    {
        std::puts("FAIL WKC constraint_violated verdict");
        return 1;
    }
    return 0;
}

int check_csv_and_cli()
{
    // Bad CLI invocations -> exit code 2, empty stdout.
    {
        std::ostringstream out;
        std::ostringstream err;
        const char *argv_none[] = {"plcopen_bench_audit"};
        if (run_bench_audit_cli(1, argv_none, out, err) != 2 || !out.str().empty() ||
            err.str().empty())
        {
            std::puts("FAIL empty CLI args must exit 2");
            return 1;
        }
        out.str("");
        err.str("");
        const char *argv_conflict[] = {"plcopen_bench_audit", "--self-check", "--single", "x.csv"};
        if (run_bench_audit_cli(4, argv_conflict, out, err) != 2 || !out.str().empty())
        {
            std::puts("FAIL conflicting CLI flags must exit 2");
            return 1;
        }
    }

    // --self-check -> exit code 0, deterministic CSV covering §5 ramp and §7 verdicts.
    {
        std::ostringstream out;
        std::ostringstream err;
        const char *argv_self[] = {"plcopen_bench_audit", "--self-check"};
        if (run_bench_audit_cli(2, argv_self, out, err) != 0 || !err.str().empty())
        {
            std::puts("FAIL --self-check exit code");
            return 1;
        }
        const std::string csv = out.str();
        if (csv.find("ramp_one_step_verified") == std::string::npos ||
            csv.find("effective") == std::string::npos ||
            csv.find("condition_mismatch") == std::string::npos)
        {
            std::puts("FAIL --self-check missing §5 or §7 reference checks");
            return 1;
        }
    }

    // Stream CSV rejections: empty, missing column header, NaN value, zero counts_per_unit.
    const char *bad_csvs[] = {
        "",
        "# run_id=r0\n# period_ns=1000000\n# load_tag=l\n# counts_per_unit=4096\n# expected_wkc=3\n"
        "0,1,1,0,0,64,0,4663,3,1\n",
        "# run_id=r0\n# period_ns=1000000\n# load_tag=l\n# counts_per_unit=0\n# expected_wkc=3\n"
        "cmd_seq,has_sample_seq,sample_seq,host_ns,dc_ns,sent_counts,raw_encoder_counts,statusword,wkc,valid\n"
        "0,1,1,0,0,64,0,4663,3,1\n",
        "# run_id=r0\n# period_ns=1000000\n# load_tag=l\n# counts_per_unit=nan\n# expected_wkc=3\n"
        "cmd_seq,has_sample_seq,sample_seq,host_ns,dc_ns,sent_counts,raw_encoder_counts,statusword,wkc,valid\n"
        "0,1,1,0,0,64,0,4663,3,1\n",
    };
    for (const char *text : bad_csvs)
    {
        std::istringstream in(text);
        BenchRunLog parsed{};
        std::string error;
        if (parse_single_bench_run_csv(in, parsed, error))
        {
            std::puts("FAIL malformed CSV accepted by parser");
            return 1;
        }
    }

    // Never open or remove files in a pre-existing directory.
    std::string dir;
    std::error_code ec;
    for (int i = 0; i < 8; ++i)
    {
        const auto candidate = "plcopen_bench_audit_tmp_" + std::to_string(i);
        if (std::filesystem::create_directory(candidate, ec))
        {
            dir = candidate;
            break;
        }
    }
    if (dir.empty())
    {
        std::puts("FAIL could not create exclusive bench CSV test directory");
        return 1;
    }
    const std::string single_path = dir + "/single.csv";
    const std::string comp_a_path = dir + "/a.csv";
    const std::string comp_b_path = dir + "/b.csv";
    const std::string bad_path = dir + "/bad.csv";

    {
        std::ofstream f(single_path, std::ios::binary);
        f << "# plcopen_test_owned=1\n"
          << "# run_id=single_ramp\n"
          << "# period_ns=1000000\n"
          << "# load_tag=no_load\n"
          << "# counts_per_unit=4096\n"
          << "# zero_offset_counts=0\n"
          << "# expected_wkc=3\n"
          << "# has_load_sensor=0\n"
          << "# probe_max_abs_unit_diff=0.002\n"
          << "# probe_max_tick_delta=1\n"
          << "# probe_event=1,4096,1.0005,1\n"
          << "cmd_seq,has_sample_seq,sample_seq,host_ns,dc_ns,sent_counts,raw_encoder_counts,statusword,wkc,valid\n"
          << "0,1,10,0,0,64,0,0x1237,3,1\n"
          << "1,1,11,1000000,1000000,128,64,0x1237,3,1\n"
          << "2,1,12,2000000,2000000,192,128,0x1237,3,1\n";
    }
    {
        std::ofstream fa(comp_a_path, std::ios::binary);
        fa << "# period_ns=1000000\n# load_tag=disc_1kg\n# counts_per_unit=1000\n# expected_wkc=3\n"
           << "# target_units=1.0\n# tolerance_units=0.02\n# confirm_window_ms=2.0\n"
           << "# timeout_ms=20.0\n# max_overshoot_pct=5.0\n# min_meaningful_gain_ms=2.0\n"
           << "rep_id,cmd_seq,has_sample_seq,sample_seq,host_ns,dc_ns,sent_counts,raw_encoder_counts,statusword,wkc,valid\n";
        for (int rep = 0; rep < 2; ++rep)
        {
            for (int k = 0; k < 10; ++k)
            {
                const int enc = (k < 6 + rep) ? 500 : 1000;
                fa << "a" << rep << ',' << k << ",1," << (k + 1) << ',' << (k * 1'000'000) << ','
                   << (k * 1'000'000) << ",1000," << enc << ",4663,3,1\n";
            }
        }
    }
    {
        std::ofstream fb(comp_b_path, std::ios::binary);
        fb << "# period_ns=1000000\n# load_tag=disc_1kg\n# counts_per_unit=1000\n# expected_wkc=3\n"
           << "rep_id,cmd_seq,has_sample_seq,sample_seq,host_ns,dc_ns,sent_counts,raw_encoder_counts,statusword,wkc,valid\n";
        for (int rep = 0; rep < 2; ++rep)
        {
            for (int k = 0; k < 10; ++k)
            {
                const int enc = (k < 2 + rep) ? 500 : 1000;
                fb << "b" << rep << ',' << k << ",1," << (k + 1) << ',' << (k * 1'000'000) << ','
                   << (k * 1'000'000) << ",1000," << enc << ",4663,3,1\n";
            }
        }
    }
    {
        std::ofstream fbad(bad_path, std::ios::binary);
        fbad << "# run_id=bad\n# period_ns=0\n# load_tag=disc\n# counts_per_unit=1000\n# expected_wkc=3\n"
             << "cmd_seq,has_sample_seq,sample_seq,host_ns,dc_ns,sent_counts,raw_encoder_counts,statusword,wkc,valid\n"
             << "0,1,1,0,0,100,0,4663,3,1\n";
    }

    int rc = 0;
    {
        std::ostringstream out;
        std::ostringstream err;
        const char *argv_single[] = {"plcopen_bench_audit", "--single", single_path.c_str()};
        if (run_bench_audit_cli(3, argv_single, out, err) != 0 ||
            out.str().find("single_ramp") == std::string::npos ||
            out.str().find("motor_only") == std::string::npos)
        {
            std::puts("FAIL --single valid CSV CLI execution");
            rc = 1;
        }
    }
    {
        std::ostringstream out;
        std::ostringstream err;
        const char *argv_cmp[] = {"plcopen_bench_audit", "--compare", comp_a_path.c_str(),
                                  comp_b_path.c_str()};
        if (run_bench_audit_cli(4, argv_cmp, out, err) != 0 ||
            out.str().find("effective") == std::string::npos)
        {
            std::puts("FAIL --compare multi-rep valid CSV CLI execution");
            rc = 1;
        }
    }
    {
        std::ostringstream out;
        std::ostringstream err;
        const char *argv_bad[] = {"plcopen_bench_audit", "--single", bad_path.c_str()};
        if (run_bench_audit_cli(3, argv_bad, out, err) != 1 || !out.str().empty() ||
            err.str().empty())
        {
            std::puts("FAIL --single malformed CSV must exit 1 with empty stdout");
            rc = 1;
        }
    }

    for (const auto &path : {single_path, comp_a_path, comp_b_path, bad_path, dir})
        if (!std::filesystem::remove(path, ec))
            rc = 1;
    return rc;
}

int check_feedback_after_confirmation()
{
    const auto a = make_settling_run("a", 1'000'000, "disc", 220, 1.01);
    auto b = make_settling_run("b", 1'000'000, "disc", 100, 1.01);
    AbEvaluationResult result{};
    // A gap after the initial confirmation at 120 ms invalidates that window.
    b.rows[160].valid = false;
    if (!evaluate_ab_runs({a}, {b}, {}, result) || result.metrics_b[0].confirmed_ms != 181.0)
        return 1;
    b.rows[190].has_sample_seq = false;
    if (!evaluate_ab_runs({a}, {b}, {}, result) || result.metrics_b[0].confirmed_ms != 211.0)
        return 1;
    b.rows[220].sample_seq = b.rows[219].sample_seq;
    if (!evaluate_ab_runs({a}, {b}, {}, result) || result.metrics_b[0].confirmed_ms != 241.0 ||
        result.verdict != AbVerdict::within_noise)
    {
        std::puts("FAIL bench retained confirmation across missing or stale feedback");
        return 1;
    }
    b.rows.back().valid = false;
    if (!evaluate_ab_runs({a}, {b}, {}, result) || result.metrics_b[0].confirmed_ms ||
        result.verdict != AbVerdict::constraint_violated || result.median_gain_ms)
    {
        std::puts("FAIL unconfirmed tail reported an A/B improvement");
        return 1;
    }
    return 0;
}

int check_cia402_demo_bench_csv_chain()
{
    static plcopen::core::demo::Cia402SingleAxisScenarioReport rep{};
    static char csv_buf[16384] = {};
    if (!plcopen::core::demo::run_cia402_single_axis_scenario(rep))
    {
        std::puts("FAIL KB-122 run_cia402_single_axis_scenario failed in bench_audit_tests");
        return 1;
    }
    const std::size_t n =
        plcopen::core::demo::format_cia402_bench_csv_buffer(rep, csv_buf, sizeof(csv_buf));
    if (n == 0U || n >= sizeof(csv_buf))
    {
        std::puts("FAIL KB-122 format_cia402_bench_csv_buffer returned empty/overflow");
        return 1;
    }
    const std::string csv(csv_buf, n);
    std::istringstream in(csv);
    BenchRunLog log{};
    std::string err;
    SingleRunAudit audit{};
    ProbeAuditSummary probe_sum{};
    if (!parse_single_bench_run_csv(in, log, err) || !audit_single_run(log, audit) ||
        !audit_probe_events(log.header, log.probe_events, log.probe_max_abs_unit_diff,
                            log.probe_max_tick_delta, probe_sum))
    {
        std::puts("FAIL KB-122 bench_audit failed to parse or audit single-axis demo CSV");
        return 1;
    }
    if (audit.total_cycles != plcopen::core::demo::Cia402DemoNominalCycles ||
        audit.missing_samples != 0U || audit.freshness_unknown_samples != 0U ||
        audit.wkc_anomaly_count != 0U || !probe_sum.all_passed)
    {
        std::puts("FAIL KB-122 audited single-axis demo CSV reported unexpected anomalies");
        return 1;
    }
    FailingCsvBuffer interrupted(csv);
    if (parse_single_bench_run_csv(interrupted.stream, log, err) || err.empty())
    {
        std::puts("FAIL bench accepted a read error after a complete run");
        return 1;
    }
    return 0;
}

} // namespace

int main()
{
    if (check_single_run_ramp_and_freshness() != 0 || check_probe_events() != 0 ||
        check_ab_evaluation_five_verdicts() != 0 || check_csv_and_cli() != 0 ||
        check_cia402_demo_bench_csv_chain() != 0 || check_feedback_after_confirmation() != 0)
        return 1;
    return 0;
}
