#include "bench_audit.h"
#include "failing_csv_buffer.h"
#include "../../core/demo/cia402_single_axis_runner.h"

#include <atomic>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#ifdef _WIN32
#include <process.h>
#else
#include <unistd.h>
#endif

using namespace plcopen::tools::twin;

namespace
{

unsigned long current_pid() noexcept
{
#ifdef _WIN32
    return static_cast<unsigned long>(_getpid());
#else
    return static_cast<unsigned long>(::getpid());
#endif
}

struct ScopedTempDir
{
    std::filesystem::path dir;
    std::vector<std::filesystem::path> owned_files;
    bool active = false;

    bool create()
    {
        std::error_code ec;
        const std::filesystem::path base = std::filesystem::temp_directory_path(ec);
        if (ec || base.empty())
            return false;

        static std::atomic<std::uint64_t> counter{0};
        const unsigned long pid = current_pid();
        for (int attempt = 0; attempt < 64; ++attempt)
        {
            const std::uint64_t seq = ++counter;
            const std::filesystem::path candidate =
                base / ("plcopen_bench_audit_tmp_" + std::to_string(pid) + "_" + std::to_string(seq));
            ec.clear();
            if (std::filesystem::create_directory(candidate, ec) && !ec)
            {
                dir = candidate;
                active = true;
                return true;
            }
        }
        return false;
    }

    bool write_file(const char *filename, const std::string &content, std::filesystem::path &out_path)
    {
        if (!active)
            return false;
        const std::filesystem::path path = dir / filename;
        std::ofstream f(path, std::ios::binary);
        if (!f.is_open())
            return false;
        f.write(content.data(), static_cast<std::streamsize>(content.size()));
        f.flush();
        const bool ok = f.good();
        f.close();
        owned_files.push_back(path);
        out_path = path;
        return ok;
    }

    bool cleanup()
    {
        if (!active)
            return true;
        bool ok = true;
        std::error_code ec;
        for (const std::filesystem::path &p : owned_files)
        {
            ec.clear();
            if (!std::filesystem::remove(p, ec) || ec)
                ok = false;
        }
        owned_files.clear();
        ec.clear();
        if (!std::filesystem::remove(dir, ec) || ec)
            ok = false;
        active = false;
        return ok;
    }

    ~ScopedTempDir()
    {
        (void)cleanup();
    }
};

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
    // ST-01: Reject run_id / load_tag containing CSV/line delimiters.
    for (const char *bad_tok : {"id,with,comma", "id\rbad", "id\nbad"})
    {
        bad = ramp;
        bad.header.run_id = bad_tok;
        if (audit_single_run(bad, audit))
        {
            std::puts("FAIL dirty run_id accepted");
            return 1;
        }
        bad = ramp;
        bad.header.load_tag = bad_tok;
        if (audit_single_run(bad, audit))
        {
            std::puts("FAIL dirty load_tag accepted");
            return 1;
        }
    }
    // Omitted cycle in a ramp must break ramp_one_step_verified and be counted.
    {
        BenchRunLog gapped_ramp = ramp;
        gapped_ramp.rows.erase(gapped_ramp.rows.begin() + 10);
        if (!audit_single_run(gapped_ramp, audit) || audit.ramp_one_step_verified ||
            audit.cmd_seq_gap_count != 1 || audit.omitted_cmd_cycles != 1 ||
            audit.cycle_overrun_count != 1 || audit.host_time_gap_count != 1)
        {
            std::puts("FAIL gapped ramp not detected or falsely verified");
            return 1;
        }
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

    // Stream CSV rejections: empty, missing column header, NaN value, zero counts_per_unit,
    // comma-decimal (locale-independent classic parsing), and delimiter-polluted tags (ST-01).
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
        "# run_id=r0\n# period_ns=1000000\n# load_tag=l\n# counts_per_unit=4096,5\n# expected_wkc=3\n"
        "cmd_seq,has_sample_seq,sample_seq,host_ns,dc_ns,sent_counts,raw_encoder_counts,statusword,wkc,valid\n"
        "0,1,1,0,0,64,0,4663,3,1\n",
        "# run_id=r0,bad\n# period_ns=1000000\n# load_tag=l\n# counts_per_unit=4096\n# expected_wkc=3\n"
        "cmd_seq,has_sample_seq,sample_seq,host_ns,dc_ns,sent_counts,raw_encoder_counts,statusword,wkc,valid\n"
        "0,1,1,0,0,64,0,4663,3,1\n",
        "# run_id=r0\n# period_ns=1000000\n# load_tag=disc,1kg\n# counts_per_unit=4096\n# expected_wkc=3\n"
        "cmd_seq,has_sample_seq,sample_seq,host_ns,dc_ns,sent_counts,raw_encoder_counts,statusword,wkc,valid\n"
        "0,1,1,0,0,64,0,4663,3,1\n",
        "# run_id=r0\n# period_ns=1000000\n# load_tag=disc\n# counts_per_unit=4096\n# expected_wkc=3\n"
        "rep_id,cmd_seq,has_sample_seq,sample_seq,host_ns,dc_ns,sent_counts,raw_encoder_counts,statusword,wkc,valid\n"
        "a\r0,0,1,1,0,0,64,0,4663,3,1\n",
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

    // ST-02: Exclusive temp directory under temp_directory_path() with PID + counter and RAII cleanup.
    ScopedTempDir tmp;
    if (!tmp.create())
    {
        std::puts("FAIL could not create exclusive bench CSV test directory");
        return 1;
    }

    std::filesystem::path single_path;
    std::filesystem::path comp_a_path;
    std::filesystem::path comp_b_path;
    std::filesystem::path comp_b_same_gate_path;
    std::filesystem::path comp_b_conflict_gate_path;
    std::filesystem::path bad_path;

    {
        std::ostringstream s;
        s << "# plcopen_test_owned=1\n"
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
        if (!tmp.write_file("single.csv", s.str(), single_path))
        {
            std::puts("FAIL writing single.csv");
            return 1;
        }
    }
    {
        std::ostringstream fa;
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
        if (!tmp.write_file("a.csv", fa.str(), comp_a_path))
        {
            std::puts("FAIL writing a.csv");
            return 1;
        }
    }
    const auto make_comp_b_body = []()
    {
        std::ostringstream rows;
        rows << "rep_id,cmd_seq,has_sample_seq,sample_seq,host_ns,dc_ns,sent_counts,raw_encoder_counts,statusword,wkc,valid\n";
        for (int rep = 0; rep < 2; ++rep)
        {
            for (int k = 0; k < 10; ++k)
            {
                const int enc = (k < 2 + rep) ? 500 : 1000;
                rows << "b" << rep << ',' << k << ",1," << (k + 1) << ',' << (k * 1'000'000) << ','
                     << (k * 1'000'000) << ",1000," << enc << ",4663,3,1\n";
            }
        }
        return rows.str();
    };
    const std::string comp_b_rows = make_comp_b_body();
    if (!tmp.write_file(
            "b.csv",
            "# period_ns=1000000\n# load_tag=disc_1kg\n# counts_per_unit=1000\n# expected_wkc=3\n" +
                comp_b_rows,
            comp_b_path) ||
        !tmp.write_file(
            "b_same_gate.csv",
            "# period_ns=1000000\n# load_tag=disc_1kg\n# counts_per_unit=1000\n# expected_wkc=3\n"
            "# target_units=1.0\n# tolerance_units=0.02\n# confirm_window_ms=2.0\n"
            "# timeout_ms=20.0\n# max_overshoot_pct=5.0\n# min_meaningful_gain_ms=2.0\n" +
                comp_b_rows,
            comp_b_same_gate_path) ||
        !tmp.write_file(
            "b_conflict_gate.csv",
            "# period_ns=1000000\n# load_tag=disc_1kg\n# counts_per_unit=1000\n# expected_wkc=3\n"
            "# target_units=1.0\n# tolerance_units=0.02\n# confirm_window_ms=2.0\n"
            "# timeout_ms=20.0\n# max_overshoot_pct=12.0\n# min_meaningful_gain_ms=2.0\n" +
                comp_b_rows,
            comp_b_conflict_gate_path))
    {
        std::puts("FAIL writing b comparison CSVs");
        return 1;
    }
    if (!tmp.write_file(
            "bad.csv",
            "# run_id=bad\n# period_ns=0\n# load_tag=disc\n# counts_per_unit=1000\n# expected_wkc=3\n"
            "cmd_seq,has_sample_seq,sample_seq,host_ns,dc_ns,sent_counts,raw_encoder_counts,statusword,wkc,valid\n"
            "0,1,1,0,0,100,0,4663,3,1\n",
            bad_path))
    {
        std::puts("FAIL writing bad.csv");
        return 1;
    }

    const std::string single_str = single_path.string();
    const std::string comp_a_str = comp_a_path.string();
    const std::string comp_b_str = comp_b_path.string();
    const std::string comp_b_same_str = comp_b_same_gate_path.string();
    const std::string comp_b_conflict_str = comp_b_conflict_gate_path.string();
    const std::string bad_str = bad_path.string();

    {
        std::ostringstream out;
        std::ostringstream err;
        const char *argv_single[] = {"plcopen_bench_audit", "--single", single_str.c_str()};
        if (run_bench_audit_cli(3, argv_single, out, err) != 0 ||
            out.str().find("single_ramp") == std::string::npos ||
            out.str().find("motor_only") == std::string::npos)
        {
            std::puts("FAIL --single valid CSV CLI execution");
            return 1;
        }
    }
    {
        std::ostringstream out;
        std::ostringstream err;
        const char *argv_cmp[] = {"plcopen_bench_audit", "--compare", comp_a_str.c_str(),
                                  comp_b_str.c_str()};
        if (run_bench_audit_cli(4, argv_cmp, out, err) != 0 ||
            out.str().find("effective") == std::string::npos)
        {
            std::puts("FAIL --compare multi-rep valid CSV CLI execution");
            return 1;
        }
    }
    // SP-01: Matching file-level gates in A and B pass; conflicting gates in A and B must exit 1.
    {
        std::ostringstream out;
        std::ostringstream err;
        const char *argv_same[] = {"plcopen_bench_audit", "--compare", comp_a_str.c_str(),
                                   comp_b_same_str.c_str()};
        if (run_bench_audit_cli(4, argv_same, out, err) != 0 ||
            out.str().find("effective") == std::string::npos)
        {
            std::puts("FAIL --compare matching file gates must succeed");
            return 1;
        }
    }
    {
        std::ostringstream out;
        std::ostringstream err;
        const char *argv_conflict_gate[] = {"plcopen_bench_audit", "--compare", comp_a_str.c_str(),
                                            comp_b_conflict_str.c_str()};
        if (run_bench_audit_cli(4, argv_conflict_gate, out, err) != 1 || !out.str().empty() ||
            err.str().empty())
        {
            std::puts("FAIL --compare conflicting A/B file gates must exit 1 with empty stdout");
            return 1;
        }
    }
    {
        std::ostringstream out;
        std::ostringstream err;
        const char *argv_bad[] = {"plcopen_bench_audit", "--single", bad_str.c_str()};
        if (run_bench_audit_cli(3, argv_bad, out, err) != 1 || !out.str().empty() ||
            err.str().empty())
        {
            std::puts("FAIL --single malformed CSV must exit 1 with empty stdout");
            return 1;
        }
    }

    if (!tmp.cleanup())
    {
        std::puts("FAIL cleaning up temporary bench CSV test directory");
        return 1;
    }
    return 0;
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

// Read the actual CSV header and the corresponding value, not a source literal.
std::string csv_value(const std::string &csv, const std::string &key)
{
    std::istringstream stream(csv);
    std::string header, row, column, value;
    if (!std::getline(stream, header) || !std::getline(stream, row))
        return {};
    std::istringstream headers(header), values(row);
    while (std::getline(headers, column, ',') && std::getline(values, value, ','))
        if (column == key)
            return value;
    return {};
}

int check_omitted_rows_and_cmd_seq_integrity()
{
    AbProcessGate gate{};
    gate.target_units = 1.0;
    gate.tolerance_units = 0.01;
    gate.confirm_window_ms = 20.0;
    gate.timeout_ms = 350.0;
    gate.max_overshoot_pct = 5.0;
    gate.min_meaningful_gain_ms = 10.0;

    const auto a = make_settling_run("a0", 1'000'000, "disc_1kg", 220, 1.01); // confirms at 240 ms
    const auto b_clean = make_settling_run("b0", 1'000'000, "disc_1kg", 100, 1.01); // confirms at 120 ms

    // 1. Regression for probe-adversarial #6 (P4.2e):
    // Candidate B actually settles at 280 ms (40 ms SLOWER than A's 240 ms),
    // but 150 cycles [110..259] are omitted from the CSV.
    {
        BenchRunLog b_omitted{};
        b_omitted.header = b_clean.header;
        b_omitted.header.run_id = "b_omitted_150";
        for (int k = 0; k < 400; ++k)
        {
            if (k >= 110 && k < 260)
                continue;
            BenchCycleRow row{};
            row.cmd_seq = static_cast<std::uint64_t>(k);
            row.has_sample_seq = true;
            row.sample_seq = static_cast<std::uint64_t>(k) + 1ULL;
            row.host_ns = static_cast<std::int64_t>(k) * 1'000'000;
            row.dc_ns = row.host_ns;
            row.sent_counts = b_omitted.header.zero_offset_counts + 10000;
            row.raw_encoder_counts =
                b_omitted.header.zero_offset_counts + ((k < 260) ? 5000 : 10000);
            row.statusword = 0x1637;
            row.wkc = 3;
            row.valid = true;
            b_omitted.rows.push_back(row);
        }
        AbEvaluationResult res{};
        const bool ok_eval = evaluate_ab_runs({a}, {b_omitted}, gate, res);
        const auto confirmed_b0 =
            (ok_eval && !res.metrics_b.empty()) ? res.metrics_b[0].confirmed_ms : std::nullopt;
        if (!ok_eval || res.verdict != AbVerdict::constraint_violated ||
            res.constraint_violation_count_b != 1 || res.median_gain_ms.has_value() ||
            res.metrics_b[0].timing_clean ||
            res.metrics_b[0].audit.cycle_overrun_count != 1 ||
            res.metrics_b[0].audit.host_time_gap_count != 1 ||
            res.metrics_b[0].audit.cmd_seq_gap_count != 1 ||
            res.metrics_b[0].audit.omitted_cmd_cycles != 150 ||
            !confirmed_b0.has_value() || std::abs(*confirmed_b0 - 280.0) > 1e-9)
        {
            std::puts("FAIL P4.2e omitted-rows regression misreported timing or verdict");
            return 1;
        }
        std::ostringstream single, comparison;
        if (!write_single_run_audit_csv(b_omitted, single) ||
            csv_value(single.str(), "cmd_seq_gap_count") != "1" ||
            csv_value(single.str(), "cmd_seq_out_of_order_count") != "0" ||
            csv_value(single.str(), "omitted_cmd_cycles") != "150" ||
            csv_value(single.str(), "host_time_gap_count") != "1" ||
            !write_ab_evaluation_csv(res, comparison) ||
            csv_value(comparison.str(), "cmd_seq_gap_count_a") != "0" ||
            csv_value(comparison.str(), "cmd_seq_gap_count_b") != "1" ||
            csv_value(comparison.str(), "omitted_cmd_cycles_b") != "150" ||
            csv_value(comparison.str(), "host_time_gap_count_b") != "1" ||
            csv_value(comparison.str(), "cycle_overrun_count_b") != "1" ||
            csv_value(comparison.str(), "cmd_seq_out_of_order_count_b") != "0")
        {
            std::puts("FAIL omitted-row diagnostics missing from CSV exports");
            return 1;
        }
        AbEvaluationResult repeated{};
        std::ostringstream repeated_csv;
        if (!evaluate_ab_runs({a, a}, {b_omitted, b_omitted}, gate, repeated) ||
            !write_ab_evaluation_csv(repeated, repeated_csv) ||
            csv_value(repeated_csv.str(), "omitted_cmd_cycles_a") != "0" ||
            csv_value(repeated_csv.str(), "omitted_cmd_cycles_b") != "300" ||
            csv_value(repeated_csv.str(), "cmd_seq_gap_count_b") != "2")
        {
            std::puts("FAIL repeated-run timing diagnostics not aggregated per side");
            return 1;
        }
        // Extreme sequence ranges may occur in malformed logs. Never wrap totals.
        repeated.metrics_b[0].audit.omitted_cmd_cycles = std::numeric_limits<std::uint64_t>::max();
        std::ostringstream saturated_csv;
        if (!write_ab_evaluation_csv(repeated, saturated_csv) ||
            csv_value(saturated_csv.str(), "omitted_cmd_cycles_b") != "18446744073709551615")
        {
            std::puts("FAIL omitted-cycle total wrapped around");
            return 1;
        }
    }

    // 2. Omitted rows inside the 20 ms confirmation window break the window even when host_ns
    //    jumps forward across the gap (must not merge pre-gap and post-gap into one 20 ms hold).
    {
        auto b_mid_gap = b_clean;
        b_mid_gap.rows.erase(b_mid_gap.rows.begin() + 110, b_mid_gap.rows.begin() + 120);
        AbEvaluationResult res{};
        const bool ok_eval = evaluate_ab_runs({a}, {b_mid_gap}, gate, res);
        const auto confirmed_b0 =
            (ok_eval && !res.metrics_b.empty()) ? res.metrics_b[0].confirmed_ms : std::nullopt;
        if (!ok_eval || res.verdict != AbVerdict::constraint_violated ||
            res.metrics_b[0].timing_clean || !confirmed_b0.has_value() ||
            std::abs(*confirmed_b0 - 140.0) > 1e-9)
        {
            std::puts("FAIL mid-window omitted rows did not restart host_ns confirmation window");
            return 1;
        }
    }

    // 3. Omitted rows at the tail revoke prior confirmation.
    {
        auto b_tail_gap = b_clean;
        b_tail_gap.rows.erase(b_tail_gap.rows.begin() + 385, b_tail_gap.rows.begin() + 395);
        AbEvaluationResult res{};
        if (!evaluate_ab_runs({a}, {b_tail_gap}, gate, res) ||
            res.verdict != AbVerdict::constraint_violated ||
            res.metrics_b[0].confirmed_ms.has_value())
        {
            std::puts("FAIL tail omitted rows did not revoke confirmation");
            return 1;
        }
    }

    // 4. Forged contiguous host_ns (zero cycle overruns) with cmd_seq gap, duplicate, or backward
    //    breaks the confirmation window and blocks effective verdict.
    {
        auto b_cmd_gap = b_clean;
        for (std::size_t k = 110; k < b_cmd_gap.rows.size(); ++k)
            b_cmd_gap.rows[k].cmd_seq += 5;
        AbEvaluationResult res{};
        const bool ok_eval = evaluate_ab_runs({a}, {b_cmd_gap}, gate, res);
        const auto confirmed_b0 =
            (ok_eval && !res.metrics_b.empty()) ? res.metrics_b[0].confirmed_ms : std::nullopt;
        if (!ok_eval || res.verdict != AbVerdict::constraint_violated ||
            res.metrics_b[0].audit.cmd_seq_gap_count != 1 ||
            res.metrics_b[0].audit.omitted_cmd_cycles != 5 || !confirmed_b0.has_value() ||
            std::abs(*confirmed_b0 - 130.0) > 1e-9)
        {
            std::puts("FAIL cmd_seq gap with contiguous host_ns not gated or did not reset window");
            return 1;
        }

        auto b_cmd_dup = b_clean;
        b_cmd_dup.rows[399].cmd_seq = b_cmd_dup.rows[398].cmd_seq;
        if (!evaluate_ab_runs({a}, {b_cmd_dup}, gate, res) ||
            res.verdict != AbVerdict::constraint_violated ||
            res.metrics_b[0].audit.cmd_seq_out_of_order_count != 1 ||
            res.metrics_b[0].confirmed_ms.has_value())
        {
            std::puts("FAIL duplicate cmd_seq at tail did not revoke confirmation");
            return 1;
        }
        std::ostringstream duplicate_csv;
        if (!write_single_run_audit_csv(b_cmd_dup, duplicate_csv) ||
            csv_value(duplicate_csv.str(), "cmd_seq_out_of_order_count") != "1" ||
            csv_value(duplicate_csv.str(), "cmd_seq_gap_count") != "0")
        {
            std::puts("FAIL duplicate sequence diagnostics missing from CSV");
            return 1;
        }

        auto b_cmd_back = b_clean;
        b_cmd_back.rows[399].cmd_seq = b_cmd_back.rows[397].cmd_seq;
        if (!evaluate_ab_runs({a}, {b_cmd_back}, gate, res) ||
            res.verdict != AbVerdict::constraint_violated ||
            res.metrics_b[0].audit.cmd_seq_out_of_order_count != 1 ||
            res.metrics_b[0].confirmed_ms.has_value())
        {
            std::puts("FAIL backward cmd_seq at tail did not revoke confirmation");
            return 1;
        }
    }

    // 5. Forged contiguous cmd_seq + huge custom overrun_threshold_ns still cannot hide a >=2*period
    //    whole-row host_ns jump.
    {
        auto b_forged = b_clean;
        b_forged.header.overrun_threshold_ns = 500'000'000;
        b_forged.rows.erase(b_forged.rows.begin() + 110, b_forged.rows.begin() + 130);
        for (std::size_t k = 0; k < b_forged.rows.size(); ++k)
            b_forged.rows[k].cmd_seq = static_cast<std::uint64_t>(k);
        AbEvaluationResult res{};
        if (!evaluate_ab_runs({a}, {b_forged}, gate, res) ||
            res.verdict != AbVerdict::constraint_violated ||
            res.metrics_b[0].audit.host_time_gap_count != 1 ||
            res.metrics_b[0].timing_clean)
        {
            std::puts("FAIL host_ns whole-row jump hidden by large overrun_threshold_ns");
            return 1;
        }
    }

    // 6. Baseline A with a cycle overrun / omitted row must not yield effective.
    {
        auto a_gap = a;
        a_gap.rows.erase(a_gap.rows.begin() + 50, a_gap.rows.begin() + 55);
        AbEvaluationResult res{};
        if (!evaluate_ab_runs({a_gap}, {b_clean}, gate, res) ||
            res.verdict != AbVerdict::pending_verification)
        {
            std::puts("FAIL omitted rows in baseline A did not downgrade to pending_verification");
            return 1;
        }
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

int check_soem_dropped_frame_dc_drift()
{
    constexpr std::int64_t kSoemEpochNs = 850'000'000'000'000'000LL;
    constexpr std::int64_t kPeriodNs = 1'000'000;

    // 1. Mid-run single dropped frame (valid=0, wkc=0, dc_ns=0) at 2026 SOEM DC epoch must not
    //    pollute max_abs_dc_drift_ns, while missing_samples and wkc_anomaly_count are accounted.
    {
        BenchRunLog log{};
        log.header = make_header("soem_mid_drop", kPeriodNs, "disc_1kg", 4096.0);
        for (int k = 0; k < 20; ++k)
        {
            BenchCycleRow row{};
            row.cmd_seq = static_cast<std::uint64_t>(k);
            row.host_ns = static_cast<std::int64_t>(k) * kPeriodNs;
            row.sent_counts = 100 + static_cast<std::int64_t>(k) * 64;
            row.raw_encoder_counts = row.sent_counts;
            row.statusword = 0x1237;
            if (k == 7)
            {
                row.has_sample_seq = false;
                row.sample_seq = 0;
                row.dc_ns = 0;
                row.wkc = 0;
                row.valid = false;
            }
            else
            {
                std::int64_t drift = 0;
                if (k == 12)
                    drift = -4'200;
                else if (k == 4)
                    drift = 1'800;
                row.has_sample_seq = true;
                row.sample_seq = static_cast<std::uint64_t>(k) + 1ULL;
                row.dc_ns = kSoemEpochNs + row.host_ns + drift;
                row.wkc = 3;
                row.valid = true;
            }
            log.rows.push_back(row);
        }

        SingleRunAudit audit{};
        if (!audit_single_run(log, audit) || audit.total_cycles != 20 || audit.valid_samples != 19 ||
            audit.missing_samples != 1 || audit.wkc_anomaly_count != 1 ||
            audit.max_abs_dc_drift_ns != 4'200)
        {
            std::puts("FAIL KB-121/KB-125 mid-run dropped frame polluted DC drift or accounting");
            return 1;
        }
    }

    // 2. Tick-0 dropped frame (valid=0, wkc=0, dc_ns=0) with tick>=1 valid at 8.5e17 + k*period:
    //    must anchor dc0/host0 on tick 1 without overflow or 8.5e17 drift pollution.
    {
        BenchRunLog log{};
        log.header = make_header("soem_tick0_drop", kPeriodNs, "disc_1kg", 4096.0);
        for (int k = 0; k < 20; ++k)
        {
            BenchCycleRow row{};
            row.cmd_seq = static_cast<std::uint64_t>(k);
            row.host_ns = static_cast<std::int64_t>(k) * kPeriodNs;
            row.sent_counts = 100 + static_cast<std::int64_t>(k) * 64;
            row.raw_encoder_counts = row.sent_counts;
            row.statusword = 0x1237;
            if (k == 0)
            {
                row.has_sample_seq = false;
                row.sample_seq = 0;
                row.dc_ns = 0;
                row.wkc = 0;
                row.valid = false;
            }
            else
            {
                std::int64_t drift = 0;
                if (k == 10)
                    drift = 3'750;
                else if (k == 15)
                    drift = -2'100;
                row.has_sample_seq = true;
                row.sample_seq = static_cast<std::uint64_t>(k);
                row.dc_ns = kSoemEpochNs + row.host_ns + drift;
                row.wkc = 3;
                row.valid = true;
            }
            log.rows.push_back(row);
        }

        SingleRunAudit audit{};
        if (!audit_single_run(log, audit) || audit.total_cycles != 20 || audit.valid_samples != 19 ||
            audit.missing_samples != 1 || audit.wkc_anomaly_count != 1 ||
            audit.max_abs_dc_drift_ns != 3'750)
        {
            std::puts("FAIL KB-121/KB-125 tick-0 dropped frame did not anchor DC drift on first valid cycle");
            return 1;
        }
    }

    // 3. All cycles invalid: max_abs_dc_drift_ns stays 0 and missing_samples == total_cycles.
    {
        BenchRunLog log{};
        log.header = make_header("soem_all_drop", kPeriodNs, "disc_1kg", 4096.0);
        for (int k = 0; k < 5; ++k)
        {
            BenchCycleRow row{};
            row.cmd_seq = static_cast<std::uint64_t>(k);
            row.host_ns = static_cast<std::int64_t>(k) * kPeriodNs;
            row.dc_ns = 0;
            row.sent_counts = 100;
            row.raw_encoder_counts = 100;
            row.statusword = 0;
            row.wkc = 0;
            row.valid = false;
            log.rows.push_back(row);
        }

        SingleRunAudit audit{};
        if (!audit_single_run(log, audit) || audit.total_cycles != 5 || audit.valid_samples != 0 ||
            audit.missing_samples != 5 || audit.wkc_anomaly_count != 5 ||
            audit.max_abs_dc_drift_ns != 0)
        {
            std::puts("FAIL KB-121/KB-125 all-invalid log did not keep max_abs_dc_drift_ns == 0");
            return 1;
        }
    }

    return 0;
}

} // namespace

int main()
{
    if (check_single_run_ramp_and_freshness() != 0 || check_probe_events() != 0 ||
        check_ab_evaluation_five_verdicts() != 0 || check_csv_and_cli() != 0 ||
        check_cia402_demo_bench_csv_chain() != 0 || check_feedback_after_confirmation() != 0 ||
        check_omitted_rows_and_cmd_seq_integrity() != 0 ||
        check_soem_dropped_frame_dc_drift() != 0)
        return 1;
    return 0;
}
