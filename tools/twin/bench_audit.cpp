#include "bench_audit.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <istream>
#include <limits>
#include <locale>
#include <ostream>
#include <sstream>
#include <string_view>

namespace plcopen::tools::twin
{

const char *sensor_scope_name(SensorScope scope) noexcept
{
    switch (scope)
    {
    case SensorScope::motor_only:
        return "motor_only";
    case SensorScope::load_and_motor:
        return "load_and_motor";
    }
    return "unknown";
}

const char *ab_verdict_name(AbVerdict verdict) noexcept
{
    switch (verdict)
    {
    case AbVerdict::condition_mismatch:
        return "condition_mismatch";
    case AbVerdict::pending_verification:
        return "pending_verification";
    case AbVerdict::constraint_violated:
        return "constraint_violated";
    case AbVerdict::within_noise:
        return "within_noise";
    case AbVerdict::effective:
        return "effective";
    }
    return "unknown";
}

namespace
{

bool checked_sub_i64(std::int64_t a, std::int64_t b, std::int64_t &out) noexcept
{
    if ((b > 0 && a < std::numeric_limits<std::int64_t>::min() + b) ||
        (b < 0 && a > std::numeric_limits<std::int64_t>::max() + b))
        return false;
    out = a - b;
    return true;
}

bool checked_abs_i64(std::int64_t value, std::int64_t &out) noexcept
{
    if (value == std::numeric_limits<std::int64_t>::min())
        return false;
    out = value < 0 ? -value : value;
    return true;
}

std::string_view trim_view(std::string_view s) noexcept
{
    while (!s.empty() &&
           (s.front() == ' ' || s.front() == '\t' || s.front() == '\r' || s.front() == '\n'))
        s.remove_prefix(1);
    while (!s.empty() &&
           (s.back() == ' ' || s.back() == '\t' || s.back() == '\r' || s.back() == '\n'))
        s.remove_suffix(1);
    return s;
}

bool has_interior_space(std::string_view s) noexcept
{
    return s.find_first_of(" \t\r\n") != std::string_view::npos;
}

bool is_clean_token(std::string_view text) noexcept
{
    if (text.empty())
        return false;
    for (char ch : text)
    {
        if (ch == ',' || ch == '\r' || ch == '\n')
            return false;
    }
    return true;
}

bool compute_overrun_threshold_ns(const BenchRunHeader &header, std::int64_t &out) noexcept
{
    if (header.period_ns <= 0 || header.overrun_threshold_ns < 0)
        return false;
    if (header.overrun_threshold_ns > 0)
    {
        out = header.overrun_threshold_ns;
        return true;
    }
    const std::int64_t half_period = header.period_ns / 2;
    if (header.period_ns > std::numeric_limits<std::int64_t>::max() - half_period)
        return false;
    out = header.period_ns + half_period;
    return true;
}

bool is_whole_row_time_gap(std::int64_t dt_ns, std::int64_t period_ns) noexcept
{
    return period_ns > 0 && period_ns <= std::numeric_limits<std::int64_t>::max() / 2 &&
           dt_ns >= 2 * period_ns;
}

bool gates_equal(const AbProcessGate &a, const AbProcessGate &b) noexcept
{
    return a.target_units == b.target_units && a.tolerance_units == b.tolerance_units &&
           a.confirm_window_ms == b.confirm_window_ms && a.timeout_ms == b.timeout_ms &&
           a.max_overshoot_pct == b.max_overshoot_pct &&
           a.min_meaningful_gain_ms == b.min_meaningful_gain_ms;
}

bool parse_i64_strict(std::string_view raw, std::int64_t &out) noexcept
{
    std::string_view s = trim_view(raw);
    if (s.empty() || has_interior_space(s))
        return false;
    if (s.front() == '+')
    {
        s.remove_prefix(1);
        if (s.empty() || s.front() == '-' || s.front() == '+')
            return false;
    }
    const auto res = std::from_chars(s.data(), s.data() + s.size(), out, 10);
    return res.ec == std::errc{} && res.ptr == s.data() + s.size();
}

bool parse_u64_strict(std::string_view raw, std::uint64_t &out) noexcept
{
    std::string_view s = trim_view(raw);
    if (s.empty() || has_interior_space(s) || s.front() == '-')
        return false;
    if (s.front() == '+')
    {
        s.remove_prefix(1);
        if (s.empty() || s.front() == '+')
            return false;
    }
    const auto res = std::from_chars(s.data(), s.data() + s.size(), out, 10);
    return res.ec == std::errc{} && res.ptr == s.data() + s.size();
}

bool parse_int_strict(std::string_view raw, int &out) noexcept
{
    std::string_view s = trim_view(raw);
    if (s.empty() || has_interior_space(s))
        return false;
    if (s.front() == '+')
    {
        s.remove_prefix(1);
        if (s.empty() || s.front() == '-' || s.front() == '+')
            return false;
    }
    const auto res = std::from_chars(s.data(), s.data() + s.size(), out, 10);
    return res.ec == std::errc{} && res.ptr == s.data() + s.size();
}

bool parse_u16_dec_or_hex(std::string_view raw, std::uint16_t &out) noexcept
{
    std::string_view s = trim_view(raw);
    if (s.empty() || has_interior_space(s) || s.front() == '-')
        return false;
    int base = 10;
    if (s.size() > 2 && s[0] == '0' && (s[1] == 'x' || s[1] == 'X'))
    {
        s.remove_prefix(2);
        base = 16;
    }
    const auto res = std::from_chars(s.data(), s.data() + s.size(), out, base);
    return res.ec == std::errc{} && res.ptr == s.data() + s.size();
}

bool parse_bool_strict(std::string_view raw, bool &out) noexcept
{
    const std::string_view s = trim_view(raw);
    if (s == "1" || s == "true" || s == "TRUE")
    {
        out = true;
        return true;
    }
    if (s == "0" || s == "false" || s == "FALSE")
    {
        out = false;
        return true;
    }
    return false;
}

bool parse_double_strict(std::string_view raw, double &out)
{
    const std::string_view s = trim_view(raw);
    if (s.empty() || s.size() >= 128 || has_interior_space(s))
        return false;
    std::istringstream stream(std::string(s.data(), s.size()));
    stream.imbue(std::locale::classic());
    double val = 0.0;
    char extra = '\0';
    if (!(stream >> val) || (stream >> extra) || !std::isfinite(val))
        return false;
    out = val;
    return true;
}

void split_csv_fields(std::string_view line, std::vector<std::string_view> &fields)
{
    fields.clear();
    std::size_t start = 0;
    while (start <= line.size())
    {
        const std::size_t comma = line.find(',', start);
        if (comma == std::string_view::npos)
        {
            fields.push_back(trim_view(line.substr(start)));
            break;
        }
        fields.push_back(trim_view(line.substr(start, comma - start)));
        start = comma + 1;
    }
}

std::optional<double> compute_median(std::vector<double> values)
{
    if (values.empty())
        return std::nullopt;
    for (double v : values)
        if (!std::isfinite(v))
            return std::nullopt;
    std::sort(values.begin(), values.end());
    const std::size_t n = values.size();
    const double med =
        (n % 2 == 1) ? values[n / 2] : 0.5 * (values[(n / 2) - 1] + values[n / 2]);
    if (!std::isfinite(med))
        return std::nullopt;
    return med;
}

bool evaluate_single_ab_run(const BenchRunLog &log, const AbProcessGate &gate, AbRunMetrics &out)
{
    out = {};
    if (!audit_single_run(log, out.audit))
        return false;

    out.peak_error_units = out.audit.peak_following_error_units;
    out.rms_error_units = out.audit.rms_following_error_units;

    const double scale = log.header.counts_per_unit;
    const std::int64_t offset = log.header.zero_offset_counts;
    std::int64_t overrun_threshold = 0;
    if (!compute_overrun_threshold_ns(log.header, overrun_threshold))
        return false;

    std::int64_t init_delta_counts = 0;
    if (log.rows[0].valid)
    {
        if (!checked_sub_i64(log.rows[0].raw_encoder_counts, offset, init_delta_counts))
            return false;
    }
    else
    {
        if (!checked_sub_i64(log.rows[0].sent_counts, offset, init_delta_counts))
            return false;
    }
    const double initial_units = static_cast<double>(init_delta_counts) / scale;
    if (!std::isfinite(initial_units))
        return false;

    double stroke = gate.target_units - initial_units;
    if (std::abs(stroke) <= 1e-12)
        stroke = gate.target_units;
    const double direction = (stroke >= 0.0) ? 1.0 : -1.0;
    const double amplitude = std::abs(stroke);

    const std::int64_t host0 = log.rows[0].host_ns;
    std::uint64_t max_seen_cmd_seq = log.rows[0].cmd_seq;
    std::optional<std::uint64_t> max_seen_sample_seq;
    std::int64_t enter_elapsed_ns = -1;
    std::int64_t confirmed_elapsed_ns = -1;
    std::int64_t confirmed_row_idx = -1;
    double max_excursion = 0.0;

    std::vector<std::pair<std::int64_t, double>> fresh_positions;
    fresh_positions.reserve(log.rows.size());

    for (std::size_t k = 0; k < log.rows.size(); ++k)
    {
        const BenchCycleRow &row = log.rows[k];
        std::int64_t host_elapsed_ns = 0;
        if (!checked_sub_i64(row.host_ns, host0, host_elapsed_ns) || host_elapsed_ns < 0)
            return false;

        bool cmd_out_of_order = false;
        bool cmd_gap = false;
        bool timing_jump = false;
        if (k > 0)
        {
            std::int64_t dt_ns = 0;
            if (!checked_sub_i64(row.host_ns, log.rows[k - 1].host_ns, dt_ns) || dt_ns < 0)
                return false;
            timing_jump = (dt_ns > overrun_threshold) ||
                          is_whole_row_time_gap(dt_ns, log.header.period_ns);
            if (row.cmd_seq <= max_seen_cmd_seq)
            {
                cmd_out_of_order = true;
            }
            else
            {
                cmd_gap = (row.cmd_seq - max_seen_cmd_seq) > 1ULL;
                max_seen_cmd_seq = row.cmd_seq;
            }
        }

        bool is_fresh_valid = false;
        if (row.valid && row.has_sample_seq)
        {
            if (!max_seen_sample_seq.has_value() || row.sample_seq > *max_seen_sample_seq)
            {
                max_seen_sample_seq = row.sample_seq;
                is_fresh_valid = true;
            }
        }

        if (cmd_out_of_order || cmd_gap || timing_jump)
        {
            enter_elapsed_ns = -1;
            confirmed_elapsed_ns = -1;
            confirmed_row_idx = -1;
        }

        if (!is_fresh_valid || cmd_out_of_order)
        {
            enter_elapsed_ns = -1;
            confirmed_elapsed_ns = -1;
            confirmed_row_idx = -1;
            continue;
        }

        ++out.fresh_valid_samples;
        std::int64_t delta_counts = 0;
        if (!checked_sub_i64(row.raw_encoder_counts, offset, delta_counts))
            return false;
        const double pos_units = static_cast<double>(delta_counts) / scale;
        if (!std::isfinite(pos_units))
            return false;

        fresh_positions.emplace_back(static_cast<std::int64_t>(k), pos_units);

        const double excursion = (pos_units - gate.target_units) * direction;
        if (!std::isfinite(excursion))
            return false;
        max_excursion = std::max(max_excursion, excursion);

        const bool in_band = std::abs(pos_units - gate.target_units) <= gate.tolerance_units;
        if (confirmed_elapsed_ns < 0)
        {
            if (!in_band)
            {
                enter_elapsed_ns = -1;
            }
            else
            {
                if (enter_elapsed_ns < 0)
                    enter_elapsed_ns = host_elapsed_ns;
                std::int64_t held_ns = 0;
                if (!checked_sub_i64(host_elapsed_ns, enter_elapsed_ns, held_ns))
                    return false;
                const double held_ms = static_cast<double>(held_ns) / 1'000'000.0;
                if (held_ms + 1e-12 >= gate.confirm_window_ms)
                {
                    confirmed_elapsed_ns = host_elapsed_ns;
                    confirmed_row_idx = static_cast<std::int64_t>(k);
                }
            }
        }
        else if (!in_band)
        {
            confirmed_elapsed_ns = -1;
            confirmed_row_idx = -1;
            enter_elapsed_ns = -1;
        }
    }

    out.overshoot_pct =
        (amplitude > 1e-12 && max_excursion > 0.0) ? (100.0 * max_excursion / amplitude) : 0.0;
    if (!std::isfinite(out.overshoot_pct))
        return false;

    if (confirmed_elapsed_ns >= 0)
    {
        const double confirm_ms = static_cast<double>(confirmed_elapsed_ns) / 1'000'000.0;
        if (std::isfinite(confirm_ms) && confirm_ms <= gate.timeout_ms + 1e-12)
        {
            out.confirmed_ms = confirm_ms;
            out.within_timeout = true;
            double max_ripple = 0.0;
            for (const auto &[row_idx, pos] : fresh_positions)
            {
                if (row_idx > confirmed_row_idx)
                    max_ripple = std::max(max_ripple, std::abs(pos - gate.target_units));
            }
            out.post_settle_ripple_units = max_ripple;
        }
    }

    out.within_overshoot = out.overshoot_pct <= gate.max_overshoot_pct + 1e-12;
    out.wkc_clean = (out.audit.wkc_anomaly_count == 0);
    out.timing_clean = (out.audit.cycle_overrun_count == 0 && out.audit.host_time_gap_count == 0 &&
                        out.audit.cmd_seq_gap_count == 0 &&
                        out.audit.cmd_seq_out_of_order_count == 0);
    return true;
}

void write_opt_double(std::ostream &out, const std::optional<double> &val)
{
    if (val.has_value())
        out << *val;
}

} // namespace

bool audit_single_run(const BenchRunLog &log, SingleRunAudit &out)
{
    if (!is_clean_token(log.header.run_id) || log.header.period_ns <= 0 ||
        !is_clean_token(log.header.load_tag) || !std::isfinite(log.header.counts_per_unit) ||
        log.header.counts_per_unit == 0.0 || log.header.expected_wkc <= 0 ||
        log.header.overrun_threshold_ns < 0 || log.rows.empty())
        return false;

    std::int64_t overrun_threshold = 0;
    if (!compute_overrun_threshold_ns(log.header, overrun_threshold))
        return false;

    out = {};
    out.run_id = log.header.run_id;
    out.period_ns = log.header.period_ns;
    out.load_tag = log.header.load_tag;
    out.sensor_scope =
        log.header.has_load_sensor ? SensorScope::load_and_motor : SensorScope::motor_only;
    out.total_cycles = log.rows.size();

    bool has_dc_anchor = false;
    std::int64_t host0 = 0;
    std::int64_t dc0 = 0;
    std::uint64_t max_seen_cmd_seq = log.rows[0].cmd_seq;
    std::optional<std::uint64_t> max_seen_sample_seq;
    double peak_err = 0.0;
    double sum_sq_err = 0.0;

    for (std::size_t k = 0; k < log.rows.size(); ++k)
    {
        const BenchCycleRow &row = log.rows[k];
        if (k > 0)
        {
            if (row.host_ns < log.rows[k - 1].host_ns)
                return false;
            std::int64_t dt_ns = 0;
            if (!checked_sub_i64(row.host_ns, log.rows[k - 1].host_ns, dt_ns))
                return false;
            if (dt_ns > overrun_threshold)
                ++out.cycle_overrun_count;
            if (is_whole_row_time_gap(dt_ns, log.header.period_ns))
                ++out.host_time_gap_count;

            if (row.cmd_seq <= max_seen_cmd_seq)
            {
                ++out.cmd_seq_out_of_order_count;
            }
            else
            {
                const std::uint64_t cmd_step = row.cmd_seq - max_seen_cmd_seq;
                if (cmd_step > 1ULL)
                {
                    ++out.cmd_seq_gap_count;
                    const std::uint64_t omitted = cmd_step - 1ULL;
                    if (out.omitted_cmd_cycles >
                        std::numeric_limits<std::uint64_t>::max() - omitted)
                        out.omitted_cmd_cycles = std::numeric_limits<std::uint64_t>::max();
                    else
                        out.omitted_cmd_cycles += omitted;
                }
                max_seen_cmd_seq = row.cmd_seq;
            }
        }

        if (row.wkc != log.header.expected_wkc)
            ++out.wkc_anomaly_count;

        if (!row.valid)
        {
            ++out.missing_samples;
            continue;
        }

        if (!has_dc_anchor)
        {
            host0 = row.host_ns;
            dc0 = row.dc_ns;
            has_dc_anchor = true;
        }
        else
        {
            std::int64_t dc_elapsed = 0;
            std::int64_t host_elapsed = 0;
            std::int64_t drift_signed = 0;
            std::int64_t drift_abs = 0;
            if (!checked_sub_i64(row.dc_ns, dc0, dc_elapsed) ||
                !checked_sub_i64(row.host_ns, host0, host_elapsed) ||
                !checked_sub_i64(dc_elapsed, host_elapsed, drift_signed) ||
                !checked_abs_i64(drift_signed, drift_abs))
                return false;
            out.max_abs_dc_drift_ns = std::max(out.max_abs_dc_drift_ns, drift_abs);
        }

        ++out.valid_samples;
        if (!row.has_sample_seq)
        {
            ++out.freshness_unknown_samples;
        }
        else if (max_seen_sample_seq.has_value() && row.sample_seq <= *max_seen_sample_seq)
        {
            ++out.stale_or_out_of_order_samples;
        }
        else
        {
            max_seen_sample_seq = row.sample_seq;
        }

        std::int64_t err_counts = 0;
        if (!checked_sub_i64(row.sent_counts, row.raw_encoder_counts, err_counts))
            return false;
        const double err_units =
            std::abs(static_cast<double>(err_counts) / log.header.counts_per_unit);
        if (!std::isfinite(err_units))
            return false;
        peak_err = std::max(peak_err, err_units);
        sum_sq_err += err_units * err_units;
        if (!std::isfinite(sum_sq_err))
            return false;
    }

    out.peak_following_error_units = peak_err;
    out.rms_following_error_units =
        out.valid_samples > 0 ? std::sqrt(sum_sq_err / static_cast<double>(out.valid_samples))
                              : 0.0;
    if (!std::isfinite(out.rms_following_error_units))
        return false;

    if (log.rows.size() >= 2 && out.cycle_overrun_count == 0 && out.host_time_gap_count == 0 &&
        out.cmd_seq_gap_count == 0 && out.cmd_seq_out_of_order_count == 0)
    {
        std::int64_t step_counts = 0;
        std::int64_t abs_step = 0;
        if (checked_sub_i64(log.rows[1].sent_counts, log.rows[0].sent_counts, step_counts) &&
            step_counts != 0 && checked_abs_i64(step_counts, abs_step))
        {
            bool ramp_ok = true;
            for (std::size_t k = 1; k < log.rows.size(); ++k)
            {
                std::int64_t cmd_step = 0;
                std::int64_t lag_err = 0;
                std::int64_t abs_lag_err = 0;
                if (!log.rows[k].valid ||
                    !checked_sub_i64(log.rows[k].sent_counts, log.rows[k - 1].sent_counts,
                                     cmd_step) ||
                    cmd_step != step_counts ||
                    log.rows[k].raw_encoder_counts != log.rows[k - 1].sent_counts ||
                    !checked_sub_i64(log.rows[k].sent_counts, log.rows[k].raw_encoder_counts,
                                     lag_err) ||
                    !checked_abs_i64(lag_err, abs_lag_err) || abs_lag_err != abs_step)
                {
                    ramp_ok = false;
                    break;
                }
            }
            if (ramp_ok)
            {
                out.ramp_one_step_verified = true;
                out.ramp_step_counts = step_counts;
            }
        }
    }
    return true;
}

bool audit_probe_events(const BenchRunHeader &header, const std::vector<ProbeLatchEvent> &events,
                        double max_abs_unit_diff, std::int64_t max_tick_delta,
                        ProbeAuditSummary &out)
{
    if (!std::isfinite(header.counts_per_unit) || header.counts_per_unit == 0.0 ||
        !std::isfinite(max_abs_unit_diff) || max_abs_unit_diff < 0.0 || max_tick_delta < 0)
        return false;

    out = {};
    out.total_events = events.size();
    for (const ProbeLatchEvent &ev : events)
    {
        if (!std::isfinite(ev.sw_capture_units) || ev.abs_tick_delta < 0)
            return false;
        std::int64_t delta_counts = 0;
        if (!checked_sub_i64(ev.hw_latch_counts, header.zero_offset_counts, delta_counts))
            return false;
        const double hw_units = static_cast<double>(delta_counts) / header.counts_per_unit;
        const double diff = std::abs(hw_units - ev.sw_capture_units);
        if (!std::isfinite(hw_units) || !std::isfinite(diff))
            return false;

        out.max_observed_unit_diff = std::max(out.max_observed_unit_diff, diff);
        out.max_observed_tick_delta = std::max(out.max_observed_tick_delta, ev.abs_tick_delta);
        if (diff <= max_abs_unit_diff && ev.abs_tick_delta <= max_tick_delta)
            ++out.passed_events;
        else
            ++out.failed_events;
    }

    out.pass_rate =
        events.empty() ? 0.0 : static_cast<double>(out.passed_events) / static_cast<double>(events.size());
    out.all_passed = !events.empty() && (out.passed_events == events.size());
    return true;
}

bool evaluate_ab_runs(const std::vector<BenchRunLog> &runs_a,
                      const std::vector<BenchRunLog> &runs_b, const AbProcessGate &gate,
                      AbEvaluationResult &out)
{
    if (runs_a.empty() || runs_b.empty() || !std::isfinite(gate.target_units) ||
        !std::isfinite(gate.tolerance_units) || gate.tolerance_units <= 0.0 ||
        !std::isfinite(gate.confirm_window_ms) || gate.confirm_window_ms <= 0.0 ||
        !std::isfinite(gate.timeout_ms) || gate.timeout_ms <= 0.0 ||
        !std::isfinite(gate.max_overshoot_pct) || gate.max_overshoot_pct < 0.0 ||
        !std::isfinite(gate.min_meaningful_gain_ms) || gate.min_meaningful_gain_ms < 0.0)
        return false;

    out = {};
    out.runs_a_count = runs_a.size();
    out.runs_b_count = runs_b.size();
    out.period_ns_a = runs_a.front().header.period_ns;
    out.period_ns_b = runs_b.front().header.period_ns;
    out.load_tag_a = runs_a.front().header.load_tag;
    out.load_tag_b = runs_b.front().header.load_tag;

    out.metrics_a.resize(runs_a.size());
    out.metrics_b.resize(runs_b.size());

    for (std::size_t i = 0; i < runs_a.size(); ++i)
    {
        if (!evaluate_single_ab_run(runs_a[i], gate, out.metrics_a[i]))
            return false;
        if (runs_a[i].header.period_ns != out.period_ns_a)
        {
            out.period_mismatch = true;
            if (out.period_ns_b == out.period_ns_a)
                out.period_ns_b = runs_a[i].header.period_ns;
        }
        if (runs_a[i].header.load_tag != out.load_tag_a)
        {
            out.load_mismatch = true;
            if (out.load_tag_b == out.load_tag_a)
                out.load_tag_b = runs_a[i].header.load_tag;
        }
        out.max_overshoot_a_pct = std::max(out.max_overshoot_a_pct, out.metrics_a[i].overshoot_pct);
        out.max_post_settle_ripple_a_units = std::max(out.max_post_settle_ripple_a_units,
                                                      out.metrics_a[i].post_settle_ripple_units);
    }

    for (std::size_t i = 0; i < runs_b.size(); ++i)
    {
        if (!evaluate_single_ab_run(runs_b[i], gate, out.metrics_b[i]))
            return false;
        if (runs_b[i].header.period_ns != out.period_ns_a)
        {
            out.period_mismatch = true;
            out.period_ns_b = runs_b[i].header.period_ns;
        }
        if (runs_b[i].header.load_tag != out.load_tag_a)
        {
            out.load_mismatch = true;
            out.load_tag_b = runs_b[i].header.load_tag;
        }
        out.max_overshoot_b_pct = std::max(out.max_overshoot_b_pct, out.metrics_b[i].overshoot_pct);
        out.max_post_settle_ripple_b_units = std::max(out.max_post_settle_ripple_b_units,
                                                      out.metrics_b[i].post_settle_ripple_units);
        if (!out.metrics_b[i].within_timeout || !out.metrics_b[i].within_overshoot ||
            !out.metrics_b[i].wkc_clean || !out.metrics_b[i].timing_clean)
        {
            ++out.constraint_violation_count_b;
        }
    }

    if (out.period_mismatch || out.load_mismatch)
    {
        out.verdict = AbVerdict::condition_mismatch;
        return true;
    }

    for (const AbRunMetrics &m : out.metrics_a)
        if (m.audit.valid_samples == 0 || m.fresh_valid_samples == 0 || !m.timing_clean)
        {
            out.verdict = AbVerdict::pending_verification;
            return true;
        }
    for (const AbRunMetrics &m : out.metrics_b)
        if (m.audit.valid_samples == 0 || m.fresh_valid_samples == 0)
        {
            out.verdict = AbVerdict::pending_verification;
            return true;
        }

    if (out.constraint_violation_count_b > 0)
    {
        out.verdict = AbVerdict::constraint_violated;
        return true;
    }

    std::vector<double> confirm_a;
    std::vector<double> confirm_b;
    confirm_a.reserve(out.metrics_a.size());
    confirm_b.reserve(out.metrics_b.size());
    for (const AbRunMetrics &m : out.metrics_a)
    {
        if (!m.confirmed_ms.has_value())
        {
            out.verdict = AbVerdict::pending_verification;
            return true;
        }
        confirm_a.push_back(*m.confirmed_ms);
    }
    for (const AbRunMetrics &m : out.metrics_b)
    {
        if (!m.confirmed_ms.has_value())
        {
            out.verdict = AbVerdict::constraint_violated;
            return true;
        }
        confirm_b.push_back(*m.confirmed_ms);
    }

    const auto [min_a, max_a] = std::minmax_element(confirm_a.begin(), confirm_a.end());
    const auto [min_b, max_b] = std::minmax_element(confirm_b.begin(), confirm_b.end());
    const double range_a = *max_a - *min_a;
    const double range_b = *max_b - *min_b;
    out.repeat_noise_ms = std::max(range_a, range_b);
    out.median_confirm_a_ms = compute_median(confirm_a);
    out.median_confirm_b_ms = compute_median(confirm_b);
    if (!std::isfinite(out.repeat_noise_ms) || !out.median_confirm_a_ms || !out.median_confirm_b_ms)
        return false;

    std::vector<double> gains;
    if (confirm_a.size() == confirm_b.size())
    {
        gains.reserve(confirm_a.size());
        for (std::size_t i = 0; i < confirm_a.size(); ++i)
            gains.push_back(confirm_a[i] - confirm_b[i]);
    }
    else
    {
        gains.reserve(confirm_a.size() * confirm_b.size());
        for (double ta : confirm_a)
            for (double tb : confirm_b)
                gains.push_back(ta - tb);
    }

    out.worst_gain_ms = *std::min_element(gains.begin(), gains.end());
    out.median_gain_ms = compute_median(std::move(gains));
    if (!out.median_gain_ms || !std::isfinite(*out.worst_gain_ms))
        return false;

    if (*out.median_gain_ms >= gate.min_meaningful_gain_ms &&
        *out.median_gain_ms > out.repeat_noise_ms)
        out.verdict = AbVerdict::effective;
    else
        out.verdict = AbVerdict::within_noise;
    return true;
}

bool parse_bench_runs_csv(std::istream &in, std::vector<BenchRunLog> &runs_out,
                          std::optional<AbProcessGate> &file_gate_out, std::string &error_out)
{
    runs_out.clear();
    file_gate_out.reset();
    error_out.clear();

    BenchRunHeader base_header{};
    base_header.run_id = "run_0";
    bool has_period = false;
    bool has_load = false;
    bool has_scale = false;
    bool has_wkc = false;
    double probe_max_unit_diff = 0.01;
    std::int64_t probe_max_tick_delta = 1;
    std::vector<ProbeLatchEvent> probe_events;

    AbProcessGate gate{};
    bool has_any_gate = false;

    bool saw_column_header = false;
    bool has_rep_id_col = false;

    std::vector<std::string_view> fields;
    std::string line;
    std::size_t line_no = 0;

    while (std::getline(in, line))
    {
        ++line_no;
        const std::string_view trimmed = trim_view(line);
        if (trimmed.empty())
            continue;

        if (trimmed.front() == '#')
        {
            if (saw_column_header)
            {
                error_out = "metadata comment appeared after CSV column header";
                return false;
            }
            const std::string_view body = trim_view(trimmed.substr(1));
            const std::size_t eq = body.find('=');
            if (eq == std::string_view::npos)
                continue;
            const std::string_view key = trim_view(body.substr(0, eq));
            const std::string_view val = trim_view(body.substr(eq + 1));

            if (key == "run_id")
            {
                if (!is_clean_token(val))
                {
                    error_out = "invalid run_id in header";
                    return false;
                }
                base_header.run_id.assign(val.data(), val.size());
            }
            else if (key == "period_ns")
            {
                if (!parse_i64_strict(val, base_header.period_ns) || base_header.period_ns <= 0)
                {
                    error_out = "invalid period_ns in header";
                    return false;
                }
                has_period = true;
            }
            else if (key == "load_tag")
            {
                if (!is_clean_token(val))
                {
                    error_out = "invalid load_tag in header";
                    return false;
                }
                base_header.load_tag.assign(val.data(), val.size());
                has_load = true;
            }
            else if (key == "counts_per_unit")
            {
                if (!parse_double_strict(val, base_header.counts_per_unit) ||
                    base_header.counts_per_unit == 0.0)
                {
                    error_out = "invalid counts_per_unit in header";
                    return false;
                }
                has_scale = true;
            }
            else if (key == "zero_offset_counts")
            {
                if (!parse_i64_strict(val, base_header.zero_offset_counts))
                {
                    error_out = "invalid zero_offset_counts in header";
                    return false;
                }
            }
            else if (key == "expected_wkc")
            {
                if (!parse_int_strict(val, base_header.expected_wkc) ||
                    base_header.expected_wkc <= 0)
                {
                    error_out = "invalid expected_wkc in header";
                    return false;
                }
                has_wkc = true;
            }
            else if (key == "has_load_sensor")
            {
                if (!parse_bool_strict(val, base_header.has_load_sensor))
                {
                    error_out = "invalid has_load_sensor in header";
                    return false;
                }
            }
            else if (key == "overrun_threshold_ns")
            {
                if (!parse_i64_strict(val, base_header.overrun_threshold_ns) ||
                    base_header.overrun_threshold_ns < 0)
                {
                    error_out = "invalid overrun_threshold_ns in header";
                    return false;
                }
            }
            else if (key == "probe_max_abs_unit_diff")
            {
                if (!parse_double_strict(val, probe_max_unit_diff) || probe_max_unit_diff < 0.0)
                {
                    error_out = "invalid probe_max_abs_unit_diff in header";
                    return false;
                }
            }
            else if (key == "probe_max_tick_delta")
            {
                if (!parse_i64_strict(val, probe_max_tick_delta) || probe_max_tick_delta < 0)
                {
                    error_out = "invalid probe_max_tick_delta in header";
                    return false;
                }
            }
            else if (key == "probe_event")
            {
                split_csv_fields(val, fields);
                if (fields.size() != 4)
                {
                    error_out = "malformed probe_event entry";
                    return false;
                }
                ProbeLatchEvent ev{};
                if (!parse_u64_strict(fields[0], ev.event_id) ||
                    !parse_i64_strict(fields[1], ev.hw_latch_counts) ||
                    !parse_double_strict(fields[2], ev.sw_capture_units) ||
                    !parse_i64_strict(fields[3], ev.abs_tick_delta) || ev.abs_tick_delta < 0)
                {
                    error_out = "invalid numeric value in probe_event";
                    return false;
                }
                probe_events.push_back(ev);
            }
            else if (key == "target_units")
            {
                if (!parse_double_strict(val, gate.target_units))
                {
                    error_out = "invalid target_units";
                    return false;
                }
                has_any_gate = true;
            }
            else if (key == "tolerance_units")
            {
                if (!parse_double_strict(val, gate.tolerance_units) || gate.tolerance_units <= 0.0)
                {
                    error_out = "invalid tolerance_units";
                    return false;
                }
                has_any_gate = true;
            }
            else if (key == "confirm_window_ms")
            {
                if (!parse_double_strict(val, gate.confirm_window_ms) ||
                    gate.confirm_window_ms <= 0.0)
                {
                    error_out = "invalid confirm_window_ms";
                    return false;
                }
                has_any_gate = true;
            }
            else if (key == "timeout_ms")
            {
                if (!parse_double_strict(val, gate.timeout_ms) || gate.timeout_ms <= 0.0)
                {
                    error_out = "invalid timeout_ms";
                    return false;
                }
                has_any_gate = true;
            }
            else if (key == "max_overshoot_pct")
            {
                if (!parse_double_strict(val, gate.max_overshoot_pct) ||
                    gate.max_overshoot_pct < 0.0)
                {
                    error_out = "invalid max_overshoot_pct";
                    return false;
                }
                has_any_gate = true;
            }
            else if (key == "min_meaningful_gain_ms")
            {
                if (!parse_double_strict(val, gate.min_meaningful_gain_ms) ||
                    gate.min_meaningful_gain_ms < 0.0)
                {
                    error_out = "invalid min_meaningful_gain_ms";
                    return false;
                }
                has_any_gate = true;
            }
            continue;
        }

        split_csv_fields(trimmed, fields);
        if (!saw_column_header)
        {
            static constexpr std::string_view kCols[10] = {
                "cmd_seq",     "has_sample_seq",     "sample_seq", "host_ns", "dc_ns",
                "sent_counts", "raw_encoder_counts", "statusword", "wkc",     "valid"};

            if (fields.size() == 10)
            {
                for (std::size_t i = 0; i < 10; ++i)
                    if (fields[i] != kCols[i])
                    {
                        error_out = "missing or mismatched CSV column header";
                        return false;
                    }
                has_rep_id_col = false;
            }
            else if (fields.size() == 11 && fields[0] == "rep_id")
            {
                for (std::size_t i = 0; i < 10; ++i)
                    if (fields[i + 1] != kCols[i])
                    {
                        error_out = "missing or mismatched CSV column header";
                        return false;
                    }
                has_rep_id_col = true;
            }
            else
            {
                error_out = "missing or malformed CSV column header";
                return false;
            }

            if (!has_period || !has_load || !has_scale || !has_wkc)
            {
                error_out = "missing required metadata header (period_ns, load_tag, "
                            "counts_per_unit, expected_wkc)";
                return false;
            }
            saw_column_header = true;
            continue;
        }

        const std::size_t expected_cols = has_rep_id_col ? 11 : 10;
        if (fields.size() != expected_cols)
        {
            error_out = "CSV row column count mismatch at line " + std::to_string(line_no);
            return false;
        }

        const std::size_t base = has_rep_id_col ? 1 : 0;
        std::string rep_id = base_header.run_id;
        if (has_rep_id_col)
        {
            if (!is_clean_token(fields[0]))
            {
                error_out = "invalid rep_id cell";
                return false;
            }
            rep_id.assign(fields[0].data(), fields[0].size());
        }

        BenchCycleRow row{};
        if (!parse_u64_strict(fields[base + 0], row.cmd_seq) ||
            !parse_bool_strict(fields[base + 1], row.has_sample_seq))
        {
            error_out = "invalid cmd_seq or has_sample_seq";
            return false;
        }
        if (!row.has_sample_seq && fields[base + 2].empty())
        {
            row.sample_seq = 0;
        }
        else if (!parse_u64_strict(fields[base + 2], row.sample_seq))
        {
            error_out = "invalid sample_seq";
            return false;
        }
        if (!parse_i64_strict(fields[base + 3], row.host_ns) ||
            !parse_i64_strict(fields[base + 4], row.dc_ns) ||
            !parse_i64_strict(fields[base + 5], row.sent_counts) ||
            !parse_i64_strict(fields[base + 6], row.raw_encoder_counts) ||
            !parse_u16_dec_or_hex(fields[base + 7], row.statusword) ||
            !parse_int_strict(fields[base + 8], row.wkc) ||
            !parse_bool_strict(fields[base + 9], row.valid))
        {
            error_out = "invalid cycle numeric field at line " + std::to_string(line_no);
            return false;
        }

        BenchRunLog *target_run = nullptr;
        for (BenchRunLog &existing : runs_out)
        {
            if (existing.header.run_id == rep_id)
            {
                target_run = &existing;
                break;
            }
        }
        if (target_run == nullptr)
        {
            BenchRunLog created{};
            created.header = base_header;
            created.header.run_id = rep_id;
            created.probe_max_abs_unit_diff = probe_max_unit_diff;
            created.probe_max_tick_delta = probe_max_tick_delta;
            if (runs_out.empty())
                created.probe_events = probe_events;
            runs_out.push_back(std::move(created));
            target_run = &runs_out.back();
        }
        target_run->rows.push_back(row);
    }

    if (in.bad() || !in.eof())
    {
        runs_out.clear();
        error_out = "failed to read bench CSV";
        return false;
    }
    if (!saw_column_header || runs_out.empty())
    {
        error_out = "empty or headerless CSV log";
        return false;
    }

    for (const BenchRunLog &run : runs_out)
    {
        SingleRunAudit check{};
        if (!audit_single_run(run, check))
        {
            error_out = "run failed credibility audit validation: " + run.header.run_id;
            return false;
        }
        ProbeAuditSummary probe_check{};
        if (!audit_probe_events(run.header, run.probe_events, run.probe_max_abs_unit_diff,
                                run.probe_max_tick_delta, probe_check))
        {
            error_out = "run failed probe latch audit validation: " + run.header.run_id;
            return false;
        }
    }

    if (has_any_gate)
        file_gate_out = gate;
    return true;
}

bool parse_single_bench_run_csv(std::istream &in, BenchRunLog &run_out, std::string &error_out)
{
    std::vector<BenchRunLog> runs;
    std::optional<AbProcessGate> unused_gate;
    if (!parse_bench_runs_csv(in, runs, unused_gate, error_out))
        return false;
    if (runs.size() != 1)
    {
        error_out = "--single expects exactly 1 run in CSV";
        return false;
    }
    run_out = std::move(runs.front());
    return true;
}

bool write_single_run_audit_csv(const BenchRunLog &log, std::ostream &out)
{
    SingleRunAudit audit{};
    ProbeAuditSummary probe{};
    if (!audit_single_run(log, audit) ||
        !audit_probe_events(log.header, log.probe_events, log.probe_max_abs_unit_diff,
                            log.probe_max_tick_delta, probe))
        return false;

    std::ostringstream buf;
    buf.imbue(std::locale::classic());
    buf << std::setprecision(15);
    buf << "run_id,period_ns,load_tag,sensor_scope,total_cycles,valid_samples,missing_samples,"
           "freshness_unknown_samples,stale_or_out_of_order_samples,wkc_anomaly_count,"
           "cycle_overrun_count,max_abs_dc_drift_ns,peak_following_error_units,"
           "rms_following_error_units,ramp_one_step_verified,ramp_step_counts,"
           "probe_total_events,probe_passed_events,probe_max_unit_diff,probe_max_tick_delta,"
           "probe_all_passed,cmd_seq_gap_count,cmd_seq_out_of_order_count,"
           "omitted_cmd_cycles,host_time_gap_count\n";
    buf << audit.run_id << ',' << audit.period_ns << ',' << audit.load_tag << ','
        << sensor_scope_name(audit.sensor_scope) << ',' << audit.total_cycles << ','
        << audit.valid_samples << ',' << audit.missing_samples << ','
        << audit.freshness_unknown_samples << ',' << audit.stale_or_out_of_order_samples << ','
        << audit.wkc_anomaly_count << ',' << audit.cycle_overrun_count << ','
        << audit.max_abs_dc_drift_ns << ',' << audit.peak_following_error_units << ','
        << audit.rms_following_error_units << ',' << (audit.ramp_one_step_verified ? 1 : 0) << ','
        << audit.ramp_step_counts << ',' << probe.total_events << ',' << probe.passed_events << ','
        << probe.max_observed_unit_diff << ',' << probe.max_observed_tick_delta << ','
        << (probe.all_passed ? 1 : 0) << ',' << audit.cmd_seq_gap_count << ','
        << audit.cmd_seq_out_of_order_count << ',' << audit.omitted_cmd_cycles << ','
        << audit.host_time_gap_count << '\n';

    out << buf.str();
    return out.good();
}

bool write_ab_evaluation_csv(const AbEvaluationResult &result, std::ostream &out)
{
    if (!is_clean_token(result.load_tag_a) || !is_clean_token(result.load_tag_b))
        return false;

    std::ostringstream buf;
    buf.imbue(std::locale::classic());
    buf << std::setprecision(15);
    buf << "verdict,period_ns_a,period_ns_b,period_mismatch,load_tag_a,load_tag_b,load_mismatch,"
           "runs_a,runs_b,constraint_violations_b,repeat_noise_ms,median_confirm_a_ms,"
           "median_confirm_b_ms,median_gain_ms,worst_gain_ms,max_overshoot_a_pct,"
           "max_overshoot_b_pct,max_post_settle_ripple_a_units,max_post_settle_ripple_b_units,"
           "cycle_overrun_count_a,cmd_seq_gap_count_a,cmd_seq_out_of_order_count_a,"
           "omitted_cmd_cycles_a,host_time_gap_count_a,"
           "cycle_overrun_count_b,cmd_seq_gap_count_b,cmd_seq_out_of_order_count_b,"
           "omitted_cmd_cycles_b,host_time_gap_count_b\n";
    buf << ab_verdict_name(result.verdict) << ',' << result.period_ns_a << ',' << result.period_ns_b
        << ',' << (result.period_mismatch ? 1 : 0) << ',' << result.load_tag_a << ','
        << result.load_tag_b << ',' << (result.load_mismatch ? 1 : 0) << ','
        << result.runs_a_count << ',' << result.runs_b_count << ','
        << result.constraint_violation_count_b << ',' << result.repeat_noise_ms << ',';
    write_opt_double(buf, result.median_confirm_a_ms);
    buf << ',';
    write_opt_double(buf, result.median_confirm_b_ms);
    buf << ',';
    write_opt_double(buf, result.median_gain_ms);
    buf << ',';
    write_opt_double(buf, result.worst_gain_ms);
    buf << ',' << result.max_overshoot_a_pct << ',' << result.max_overshoot_b_pct << ','
        << result.max_post_settle_ripple_a_units << ',' << result.max_post_settle_ripple_b_units;

    // Report totals per comparison side, including rejected/timing-unclean runs.
    // Saturation prevents malformed or extreme uint64 sequence gaps from wrapping.
    const auto append_timing_counts = [&buf](const std::vector<AbRunMetrics> &metrics)
    {
        std::array<std::uint64_t, 5> totals{};
        for (const AbRunMetrics &m : metrics)
        {
            const std::array<std::uint64_t, 5> counts{
                m.audit.cycle_overrun_count, m.audit.cmd_seq_gap_count,
                m.audit.cmd_seq_out_of_order_count, m.audit.omitted_cmd_cycles,
                m.audit.host_time_gap_count};
            for (std::size_t i = 0; i < totals.size(); ++i)
            {
                const auto limit = std::numeric_limits<std::uint64_t>::max();
                totals[i] = totals[i] > limit - counts[i] ? limit : totals[i] + counts[i];
            }
        }
        for (const auto count : totals)
            buf << ',' << count;
    };
    append_timing_counts(result.metrics_a);
    append_timing_counts(result.metrics_b);
    buf << '\n';

    out << buf.str();
    return out.good();
}

bool write_bench_self_check_csv(std::ostream &out)
{
    // 1. §5 constant-step (+64 counts/tick, 1-tick lag) ramp check.
    BenchRunLog ramp{};
    ramp.header.run_id = "sec5_ramp_64";
    ramp.header.period_ns = 1'000'000;
    ramp.header.load_tag = "no_load";
    ramp.header.counts_per_unit = 4096.0;
    ramp.header.zero_offset_counts = 0;
    ramp.header.expected_wkc = 3;
    ramp.header.has_load_sensor = false;
    for (int k = 0; k < 40; ++k)
    {
        BenchCycleRow row{};
        row.cmd_seq = static_cast<std::uint64_t>(k);
        row.has_sample_seq = true;
        row.sample_seq = static_cast<std::uint64_t>(k) + 1ULL;
        row.host_ns = static_cast<std::int64_t>(k) * 1'000'000;
        row.dc_ns = row.host_ns;
        row.sent_counts = (static_cast<std::int64_t>(k) + 1) * 64;
        row.raw_encoder_counts = static_cast<std::int64_t>(k) * 64;
        row.statusword = 0x1237;
        row.wkc = 3;
        row.valid = true;
        ramp.rows.push_back(row);
    }
    SingleRunAudit ramp_audit{};
    if (!audit_single_run(ramp, ramp_audit) || !ramp_audit.ramp_one_step_verified ||
        ramp_audit.ramp_step_counts != 64)
        return false;

    // 2. §7 paired A/B checks: matched effective case vs period/load condition_mismatch case.
    const auto make_ab_run = [](const char *id, std::int64_t period_ns, const char *load_tag,
                                int enter_tick)
    {
        BenchRunLog log{};
        log.header.run_id = id;
        log.header.period_ns = period_ns;
        log.header.load_tag = load_tag;
        log.header.counts_per_unit = 10000.0;
        log.header.expected_wkc = 3;
        for (int k = 0; k < 300; ++k)
        {
            BenchCycleRow row{};
            row.cmd_seq = static_cast<std::uint64_t>(k);
            row.has_sample_seq = true;
            row.sample_seq = static_cast<std::uint64_t>(k) + 1ULL;
            row.host_ns = static_cast<std::int64_t>(k) * period_ns;
            row.dc_ns = row.host_ns;
            row.sent_counts = 10000;
            row.raw_encoder_counts = (k < enter_tick) ? (k * 9000 / enter_tick) : 10000;
            row.statusword = 0x1237;
            row.wkc = 3;
            row.valid = true;
            log.rows.push_back(row);
        }
        return log;
    };

    AbProcessGate gate{};
    gate.target_units = 1.0;
    gate.tolerance_units = 0.01;
    gate.confirm_window_ms = 20.0;
    gate.timeout_ms = 280.0;
    gate.max_overshoot_pct = 5.0;
    gate.min_meaningful_gain_ms = 10.0;

    const std::vector<BenchRunLog> a_runs = {
        make_ab_run("a0", 1'000'000, "disc_1kg", 200),
        make_ab_run("a1", 1'000'000, "disc_1kg", 204),
    };
    const std::vector<BenchRunLog> b_effective = {
        make_ab_run("b0", 1'000'000, "disc_1kg", 90),
        make_ab_run("b1", 1'000'000, "disc_1kg", 93),
    };
    const std::vector<BenchRunLog> b_mismatch = {
        make_ab_run("bm0", 2'000'000, "disc_2kg", 45),
    };

    AbEvaluationResult eff{};
    AbEvaluationResult mis{};
    if (!evaluate_ab_runs(a_runs, b_effective, gate, eff) || eff.verdict != AbVerdict::effective ||
        !evaluate_ab_runs({a_runs[0]}, b_mismatch, gate, mis) ||
        mis.verdict != AbVerdict::condition_mismatch)
        return false;

    std::ostringstream buf;
    buf.imbue(std::locale::classic());
    buf << std::setprecision(15);
    buf << "check_id,category,verdict,ramp_one_step_verified,period_ns_a,period_ns_b,"
           "load_tag_a,load_tag_b,repeat_noise_ms,median_gain_ms\n";
    buf << "sec5_ramp_64,single_run,ramp_verified,1," << ramp.header.period_ns << ",,"
        << ramp.header.load_tag << ",,,\n";
    buf << "sec7_ab_effective,ab_compare," << ab_verdict_name(eff.verdict) << ",0,"
        << eff.period_ns_a << ',' << eff.period_ns_b << ',' << eff.load_tag_a << ','
        << eff.load_tag_b << ',' << eff.repeat_noise_ms << ',';
    write_opt_double(buf, eff.median_gain_ms);
    buf << '\n';
    buf << "sec7_ab_mismatch,ab_compare," << ab_verdict_name(mis.verdict) << ",0,"
        << mis.period_ns_a << ',' << mis.period_ns_b << ',' << mis.load_tag_a << ','
        << mis.load_tag_b << ',' << mis.repeat_noise_ms << ',';
    write_opt_double(buf, mis.median_gain_ms);
    buf << '\n';

    out << buf.str();
    return out.good();
}

int run_bench_audit_cli(int argc, const char *const *argv, std::ostream &out, std::ostream &err)
{
    const auto write_usage = [&]()
    {
        err << "Usage:\n"
               "  plcopen_bench_audit --self-check\n"
               "  plcopen_bench_audit --single <run.csv>\n"
               "  plcopen_bench_audit --compare <a.csv> <b.csv> [--target <v>] [--tolerance <v>] "
               "[--confirm-window-ms <v>] [--timeout-ms <v>] [--max-overshoot-pct <v>] "
               "[--min-gain-ms <v>]\n";
    };

    if (argc < 2)
    {
        write_usage();
        return 2;
    }

    const std::string_view mode = argv[1];
    if (mode == "--self-check")
    {
        if (argc != 2)
        {
            write_usage();
            return 2;
        }
        if (!write_bench_self_check_csv(out) || !out.flush())
        {
            err << "bench_audit: self-check failed\n";
            return 1;
        }
        return 0;
    }

    if (mode == "--single")
    {
        if (argc != 3)
        {
            write_usage();
            return 2;
        }
        std::ifstream file(argv[2], std::ios::binary);
        if (!file.is_open())
        {
            err << "bench_audit: cannot open " << argv[2] << '\n';
            return 1;
        }
        BenchRunLog log{};
        std::string parse_err;
        if (!parse_single_bench_run_csv(file, log, parse_err))
        {
            err << "bench_audit: " << parse_err << '\n';
            return 1;
        }
        if (!write_single_run_audit_csv(log, out) || !out.flush())
        {
            err << "bench_audit: failed to write single-run audit report\n";
            return 1;
        }
        return 0;
    }

    if (mode == "--compare")
    {
        if (argc < 4)
        {
            write_usage();
            return 2;
        }
        const char *path_a = argv[2];
        const char *path_b = argv[3];

        std::optional<double> opt_target;
        std::optional<double> opt_tol;
        std::optional<double> opt_window;
        std::optional<double> opt_timeout;
        std::optional<double> opt_overshoot;
        std::optional<double> opt_gain;

        for (int i = 4; i < argc; i += 2)
        {
            if (i + 1 >= argc)
            {
                write_usage();
                return 2;
            }
            const std::string_view flag = argv[i];
            double val = 0.0;
            if (!parse_double_strict(argv[i + 1], val))
            {
                write_usage();
                return 2;
            }
            if (flag == "--target")
                opt_target = val;
            else if (flag == "--tolerance")
                opt_tol = val;
            else if (flag == "--confirm-window-ms")
                opt_window = val;
            else if (flag == "--timeout-ms")
                opt_timeout = val;
            else if (flag == "--max-overshoot-pct")
                opt_overshoot = val;
            else if (flag == "--min-gain-ms")
                opt_gain = val;
            else
            {
                write_usage();
                return 2;
            }
        }

        std::ifstream file_a(path_a, std::ios::binary);
        if (!file_a.is_open())
        {
            err << "bench_audit: cannot open " << path_a << '\n';
            return 1;
        }
        std::ifstream file_b(path_b, std::ios::binary);
        if (!file_b.is_open())
        {
            err << "bench_audit: cannot open " << path_b << '\n';
            return 1;
        }

        std::vector<BenchRunLog> runs_a;
        std::vector<BenchRunLog> runs_b;
        std::optional<AbProcessGate> gate_a;
        std::optional<AbProcessGate> gate_b;
        std::string parse_err;
        if (!parse_bench_runs_csv(file_a, runs_a, gate_a, parse_err))
        {
            err << "bench_audit: baseline A: " << parse_err << '\n';
            return 1;
        }
        if (!parse_bench_runs_csv(file_b, runs_b, gate_b, parse_err))
        {
            err << "bench_audit: candidate B: " << parse_err << '\n';
            return 1;
        }

        if (gate_a.has_value() && gate_b.has_value() && !gates_equal(*gate_a, *gate_b))
        {
            err << "bench_audit: baseline A and candidate B declare conflicting process gate "
                   "metadata\n";
            return 1;
        }
        AbProcessGate gate = gate_a.value_or(gate_b.value_or(AbProcessGate{}));
        if (opt_target)
            gate.target_units = *opt_target;
        if (opt_tol)
            gate.tolerance_units = *opt_tol;
        if (opt_window)
            gate.confirm_window_ms = *opt_window;
        if (opt_timeout)
            gate.timeout_ms = *opt_timeout;
        if (opt_overshoot)
            gate.max_overshoot_pct = *opt_overshoot;
        if (opt_gain)
            gate.min_meaningful_gain_ms = *opt_gain;

        AbEvaluationResult eval{};
        if (!evaluate_ab_runs(runs_a, runs_b, gate, eval))
        {
            err << "bench_audit: invalid process gate or run metrics\n";
            return 1;
        }
        if (!write_ab_evaluation_csv(eval, out) || !out.flush())
        {
            err << "bench_audit: failed to write A/B evaluation report\n";
            return 1;
        }
        return 0;
    }

    write_usage();
    return 2;
}

} // namespace plcopen::tools::twin
