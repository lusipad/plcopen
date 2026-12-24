#pragma once

#include <cstddef>
#include <cstdint>
#include <iosfwd>
#include <optional>
#include <string>
#include <vector>

namespace plcopen::tools::twin
{

// KB-121: §5/§7 bench cycle-log credibility audit, probe latch reconciliation,
// and paired A/B repeated-run efficacy gate.

enum class SensorScope
{
    motor_only,
    load_and_motor
};

enum class AbVerdict
{
    condition_mismatch,
    pending_verification,
    constraint_violated,
    within_noise,
    effective
};

const char *sensor_scope_name(SensorScope scope) noexcept;
const char *ab_verdict_name(AbVerdict verdict) noexcept;

struct BenchRunHeader
{
    std::string run_id;
    std::int64_t period_ns = 0;
    std::string load_tag;
    double counts_per_unit = 0.0;
    std::int64_t zero_offset_counts = 0;
    int expected_wkc = 0;
    bool has_load_sensor = false;
    std::int64_t overrun_threshold_ns = 0; // 0 => default 1.5 * period_ns
};

struct BenchCycleRow
{
    std::uint64_t cmd_seq = 0;
    bool has_sample_seq = false;
    std::uint64_t sample_seq = 0;
    std::int64_t host_ns = 0;
    std::int64_t dc_ns = 0;
    std::int64_t sent_counts = 0;
    std::int64_t raw_encoder_counts = 0;
    std::uint16_t statusword = 0;
    int wkc = 0;
    bool valid = false;
};

struct ProbeLatchEvent
{
    std::uint64_t event_id = 0;
    std::int64_t hw_latch_counts = 0;
    double sw_capture_units = 0.0;
    std::int64_t abs_tick_delta = 0;
};

struct BenchRunLog
{
    BenchRunHeader header{};
    std::vector<BenchCycleRow> rows;
    std::vector<ProbeLatchEvent> probe_events;
    double probe_max_abs_unit_diff = 0.01;
    std::int64_t probe_max_tick_delta = 1;
};

struct SingleRunAudit
{
    std::string run_id;
    std::int64_t period_ns = 0;
    std::string load_tag;
    SensorScope sensor_scope = SensorScope::motor_only;
    std::size_t total_cycles = 0;
    std::size_t valid_samples = 0;
    std::size_t missing_samples = 0;
    std::size_t freshness_unknown_samples = 0;
    std::size_t stale_or_out_of_order_samples = 0;
    std::size_t wkc_anomaly_count = 0;
    std::size_t cycle_overrun_count = 0;
    std::size_t cmd_seq_gap_count = 0;
    std::size_t cmd_seq_out_of_order_count = 0;
    std::uint64_t omitted_cmd_cycles = 0;
    std::size_t host_time_gap_count = 0;
    std::int64_t max_abs_dc_drift_ns = 0;
    double peak_following_error_units = 0.0;
    double rms_following_error_units = 0.0;
    bool ramp_one_step_verified = false;
    std::int64_t ramp_step_counts = 0;
};

struct ProbeAuditSummary
{
    std::size_t total_events = 0;
    std::size_t passed_events = 0;
    std::size_t failed_events = 0;
    double pass_rate = 0.0;
    double max_observed_unit_diff = 0.0;
    std::int64_t max_observed_tick_delta = 0;
    bool all_passed = false;
};

struct AbProcessGate
{
    double target_units = 1.0;
    double tolerance_units = 0.01;
    double confirm_window_ms = 20.0;
    double timeout_ms = 2000.0;
    double max_overshoot_pct = 5.0;
    double min_meaningful_gain_ms = 5.0;
};

struct AbRunMetrics
{
    SingleRunAudit audit{};
    std::size_t fresh_valid_samples = 0;
    std::optional<double> confirmed_ms;
    double overshoot_pct = 0.0;
    double peak_error_units = 0.0;
    double rms_error_units = 0.0;
    double post_settle_ripple_units = 0.0;
    bool within_timeout = false;
    bool within_overshoot = false;
    bool wkc_clean = false;
    bool timing_clean = false;
};

struct AbEvaluationResult
{
    AbVerdict verdict = AbVerdict::pending_verification;
    std::int64_t period_ns_a = 0;
    std::int64_t period_ns_b = 0;
    std::string load_tag_a;
    std::string load_tag_b;
    bool period_mismatch = false;
    bool load_mismatch = false;
    std::size_t runs_a_count = 0;
    std::size_t runs_b_count = 0;
    std::size_t constraint_violation_count_b = 0;
    double repeat_noise_ms = 0.0;
    std::optional<double> median_confirm_a_ms;
    std::optional<double> median_confirm_b_ms;
    std::optional<double> median_gain_ms;
    std::optional<double> worst_gain_ms;
    double max_overshoot_a_pct = 0.0;
    double max_overshoot_b_pct = 0.0;
    double max_post_settle_ripple_a_units = 0.0;
    double max_post_settle_ripple_b_units = 0.0;
    std::vector<AbRunMetrics> metrics_a;
    std::vector<AbRunMetrics> metrics_b;
};

bool audit_single_run(const BenchRunLog &log, SingleRunAudit &out);

bool audit_probe_events(const BenchRunHeader &header, const std::vector<ProbeLatchEvent> &events,
                        double max_abs_unit_diff, std::int64_t max_tick_delta,
                        ProbeAuditSummary &out);

bool evaluate_ab_runs(const std::vector<BenchRunLog> &runs_a,
                      const std::vector<BenchRunLog> &runs_b, const AbProcessGate &gate,
                      AbEvaluationResult &out);

bool parse_bench_runs_csv(std::istream &in, std::vector<BenchRunLog> &runs_out,
                          std::optional<AbProcessGate> &file_gate_out, std::string &error_out);

bool parse_single_bench_run_csv(std::istream &in, BenchRunLog &run_out, std::string &error_out);

bool write_single_run_audit_csv(const BenchRunLog &log, std::ostream &out);
bool write_ab_evaluation_csv(const AbEvaluationResult &result, std::ostream &out);
bool write_bench_self_check_csv(std::ostream &out);

int run_bench_audit_cli(int argc, const char *const *argv, std::ostream &out, std::ostream &err);

} // namespace plcopen::tools::twin
