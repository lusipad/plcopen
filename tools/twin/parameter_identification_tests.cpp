#include "parameter_identification.h"

#include "failing_csv_buffer.h"
#include "feedback_link.h"
#include "mechanical_load.h"
#include "otg/time_optimal.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

namespace
{
using namespace plcopen::tools::twin;

bool parse_u64(const std::string &text, std::uint64_t &out)
{
    std::istringstream stream(text);
    char extra = '\0';
    return !text.empty() && (stream >> out) && !(stream >> extra);
}

bool parse_i32(const std::string &text, int &out)
{
    std::istringstream stream(text);
    char extra = '\0';
    return !text.empty() && (stream >> out) && !(stream >> extra);
}

bool parse_f64(const std::string &text, double &out)
{
    std::istringstream stream(text);
    char extra = '\0';
    return !text.empty() && (stream >> out) && !(stream >> extra) && std::isfinite(out);
}

std::vector<std::string> split_csv(const std::string &line)
{
    std::vector<std::string> fields;
    std::size_t start = 0;
    while (true)
    {
        const std::size_t comma = line.find(',', start);
        if (comma == std::string::npos)
        {
            fields.push_back(line.substr(start));
            break;
        }
        fields.push_back(line.substr(start, comma - start));
        start = comma + 1;
    }
    return fields;
}

bool make_otg_command(double target_delta, double vmax, double amax, double jmax, Series &command)
{
    using namespace plcopen::core;
    const auto plan =
        otg::plan_time_optimal({0.0, 0.0, 0.0}, {target_delta, 0.0, 0.0}, {vmax, amax, amax, jmax});
    if (!plan)
        return false;
    const std::int64_t duration = plan.value().duration_cycles();
    for (int k = 0; k <= EndMs; ++k)
    {
        const auto tick = rt::CycleTick::from_cycles(std::min<std::int64_t>(k, duration));
        command[k] = otg::sample(plan.value(), tick).position;
    }
    return true;
}

bool make_test_stroke(const std::string &id, DatasetSplit split, double target_delta, Model plant,
                      IdentificationStroke &stroke)
{
    stroke = {};
    stroke.stroke_id = id;
    stroke.split = split;
    stroke.target_delta = target_delta;
    if (!make_otg_command(target_delta, 0.02, 0.001, 0.0002, stroke.command))
        return false;
    Series pos{};
    if (!simulate(plant, stroke.command, pos))
        return false;
    stroke.valid.fill(true);
    for (int k = 0; k <= EndMs; ++k)
    {
        const auto counts = encoder_counts(pos[k], 4096.0);
        if (!counts)
            return false;
        stroke.feedback[k] = static_cast<double>(*counts) / 4096.0;
    }
    return true;
}

bool check_leakage_and_malformed_rejections()
{
    if (!dataset_split_name(DatasetSplit::calibration) ||
        std::strcmp(dataset_split_name(DatasetSplit::calibration), "calibration") != 0 ||
        !dataset_split_name(DatasetSplit::holdout) ||
        std::strcmp(dataset_split_name(DatasetSplit::holdout), "holdout") != 0 ||
        dataset_split_name(static_cast<DatasetSplit>(77)) != nullptr) // NOLINT(clang-analyzer-optin.core.EnumCastOutOfRange)
        return false;

    if (!verdict_name(IdentificationVerdict::validated) ||
        std::strcmp(verdict_name(IdentificationVerdict::validated), "validated") != 0 ||
        !verdict_name(IdentificationVerdict::out_of_tolerance) ||
        std::strcmp(verdict_name(IdentificationVerdict::out_of_tolerance), "out_of_tolerance") !=
            0 ||
        verdict_name(static_cast<IdentificationVerdict>(77)) != nullptr) // NOLINT(clang-analyzer-optin.core.EnumCastOutOfRange)
        return false;

    constexpr Model plant{Model::second_order, 22.5, 0.08, 3};
    IdentificationStroke cal{};
    IdentificationStroke hold{};
    if (!make_test_stroke("cal_a", DatasetSplit::calibration, 0.8, plant, cal) ||
        !make_test_stroke("hold_a", DatasetSplit::holdout, -1.1, plant, hold))
        return false;

    const std::vector<IdentificationStroke> valid_pair = {cal, hold};
    if (!validate_identification_strokes(valid_pair))
        return false;

    std::vector<StrokeEvaluation> evals;
    IdentificationSummary summary{};
    const ValidationThresholds defaults{};

    // Empty dataset, missing holdout, missing calibration.
    if (validate_identification_strokes({}) ||
        run_parameter_identification({}, defaults, "test", evals, summary) ||
        validate_identification_strokes({cal}) ||
        run_parameter_identification({cal}, defaults, "test", evals, summary) ||
        validate_identification_strokes({hold}) ||
        run_parameter_identification({hold}, defaults, "test", evals, summary))
        return false;

    // Empty or delimiter-tainted stroke_id.
    for (const char *bad_id : {"", "bad,id", "bad\nid", "bad\rid"})
    {
        auto bad = valid_pair;
        bad[0].stroke_id = bad_id;
        if (validate_identification_strokes(bad) ||
            run_parameter_identification(bad, defaults, "test", evals, summary))
            return false;
    }

    // Duplicate stroke_id within calibration, within holdout, and across splits (anti-leakage!).
    {
        auto dup_cal = valid_pair;
        dup_cal.push_back(cal);
        if (validate_identification_strokes(dup_cal))
            return false;

        auto dup_hold = valid_pair;
        dup_hold.push_back(hold);
        if (validate_identification_strokes(dup_hold))
            return false;

        auto cross_leak = valid_pair;
        cross_leak[1].stroke_id = cross_leak[0].stroke_id;
        if (validate_identification_strokes(cross_leak) ||
            run_parameter_identification(cross_leak, defaults, "test", evals, summary))
            return false;
    }

    // Invalid split enum.
    {
        auto bad_split = valid_pair;
        bad_split[1].split = static_cast<DatasetSplit>(99); // NOLINT(clang-analyzer-optin.core.EnumCastOutOfRange)
        if (validate_identification_strokes(bad_split))
            return false;
    }

    // Zero, near-zero, NaN, and Inf target_delta.
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    for (double bad_delta : {0.0, 1e-9, -1e-9, 0.5e-9, nan, inf, -inf})
    {
        auto bad = valid_pair;
        bad[1].target_delta = bad_delta;
        if (validate_identification_strokes(bad))
            return false;
    }

    // Non-finite command and non-finite valid feedback.
    {
        auto bad_cmd = valid_pair;
        bad_cmd[0].command[50] = nan;
        if (validate_identification_strokes(bad_cmd))
            return false;

        bad_cmd[0].command[50] = inf;
        if (validate_identification_strokes(bad_cmd))
            return false;

        auto bad_fb = valid_pair;
        bad_fb[1].feedback[120] = nan;
        if (validate_identification_strokes(bad_fb))
            return false;

        // If valid[120] is false, missing feedback slot does not represent a valid reading.
        bad_fb[1].valid[120] = false;
        bad_fb[1].feedback[120] = 0.0;
        if (!validate_identification_strokes(bad_fb))
            return false;
    }

    // Fewer than 40 valid samples must fail; exactly 40 valid samples passes structural validation.
    {
        auto scarce = valid_pair;
        scarce[0].valid.fill(false);
        for (int k = 0; k < 39; ++k)
            scarce[0].valid[k] = true;
        if (validate_identification_strokes(scarce))
            return false;
        scarce[0].valid[39] = true;
        if (!validate_identification_strokes(scarce))
            return false;
    }

    // fit_calibration_strokes must refuse empty inputs, holdout strokes, or invalid delay bounds.
    FrozenIdentifiedModel fitted{};
    if (fit_calibration_strokes({}, fitted) || fit_calibration_strokes({cal, hold}, fitted) ||
        fit_calibration_strokes({hold}, fitted) || fit_calibration_strokes({cal}, fitted, -1) ||
        fit_calibration_strokes({cal}, fitted, EndMs + 1))
        return false;

    // Invalid thresholds or invalid source label.
    if (run_parameter_identification(valid_pair, {-0.01, 5.0, 15}, "test", evals, summary) ||
        run_parameter_identification(valid_pair, {nan, 5.0, 15}, "test", evals, summary) ||
        run_parameter_identification(valid_pair, {0.02, -1.0, 15}, "test", evals, summary) ||
        run_parameter_identification(valid_pair, {0.02, 5.0, -1}, "test", evals, summary) ||
        run_parameter_identification(valid_pair, defaults, "", evals, summary) ||
        run_parameter_identification(valid_pair, defaults, "bad,source", evals, summary))
        return false;

    return true;
}

bool check_csv_import_and_rejections()
{
    constexpr Model plant{Model::second_order, 22.5, 0.08, 3};
    IdentificationStroke cal{};
    IdentificationStroke hold{};
    if (!make_test_stroke("csv_cal", DatasetSplit::calibration, 0.6, plant, cal) ||
        !make_test_stroke("csv_hold", DatasetSplit::holdout, -0.9, plant, hold))
        return false;
    // Rounding the smallest admissible delta to 1e-9 would invalidate this stroke.
    cal.target_delta = std::nextafter(1e-9, 1.0);
    hold.feedback[1] = std::nextafter(-1.0, 0.0);
    cal.valid[75] = false;
    cal.feedback[75] = 0.0;
    hold.valid[120] = false;
    hold.feedback[120] = 0.0;

    const std::vector<IdentificationStroke> original = {cal, hold};
    std::ostringstream out;
    out << std::fixed;
    if (!format_identification_strokes_csv(out, original))
        return false;

    // Round-trip both LF and CRLF line endings in memory.
    for (bool crlf : {false, true})
    {
        std::string text = out.str();
        if (crlf)
        {
            std::string converted;
            converted.reserve(text.size() + 4100);
            for (char ch : text)
            {
                if (ch == '\n')
                    converted.push_back('\r');
                converted.push_back(ch);
            }
            text = std::move(converted);
        }
        std::istringstream in(text);
        std::vector<IdentificationStroke> parsed;
        if (!parse_identification_strokes_csv(in, parsed) || parsed.size() != 2)
        {
            std::puts("FAIL SIM-5 could not re-import a near-threshold stroke");
            return false;
        }
        for (std::size_t s = 0; s < 2; ++s)
        {
            if (parsed[s].stroke_id != original[s].stroke_id ||
                parsed[s].split != original[s].split ||
                parsed[s].target_delta != original[s].target_delta ||
                parsed[s].command != original[s].command || parsed[s].valid != original[s].valid ||
                parsed[s].feedback != original[s].feedback)
                return false;
        }
    }

    const auto expect_bad_csv = [](const std::string &csv_text)
    {
        std::istringstream in(csv_text);
        std::vector<IdentificationStroke> parsed;
        return !parse_identification_strokes_csv(in, parsed) && parsed.empty();
    };

    const std::string valid_csv = out.str();
    const std::string header = "stroke_id,split,target_delta,t_ms,command,valid,feedback\n";

    // A complete pair may still be only the prefix of an interrupted batch.
    {
        std::vector<IdentificationStroke> parsed;
        std::istringstream no_final_lf(valid_csv.substr(0, valid_csv.size() - 1));
        if (!parse_identification_strokes_csv(no_final_lf, parsed) || parsed.size() != 2)
            return false;
        FailingCsvBuffer buffer(valid_csv);
        if (parse_identification_strokes_csv(buffer.stream, parsed) || !parsed.empty())
        {
            std::puts("FAIL SIM-5 accepted a read error after two complete strokes");
            return false;
        }
    }

    // Empty, wrong header, wrong column counts, invalid split, out-of-range ticks, NaN.
    if (!expect_bad_csv("") || !expect_bad_csv("bad,header\n") ||
        !expect_bad_csv(header + "s1,calibration,1.0,0,0.0,1\n") ||
        !expect_bad_csv(header + "s1,calibration,1.0,0,0.0,1,0.0,extra\n") ||
        !expect_bad_csv(header + "s1,train,1.0,0,0.0,1,0.0\n") ||
        !expect_bad_csv(header + "s1,calibration,1.0,-1,0.0,1,0.0\n") ||
        !expect_bad_csv(header + "s1,calibration,1.0,2001,0.0,1,0.0\n") ||
        !expect_bad_csv(header + "s1,calibration,1.0,1.5,0.0,1,0.0\n") ||
        !expect_bad_csv(header + "s1,calibration,1.0,0,0.0,2,0.0\n") ||
        !expect_bad_csv(header + "s1,calibration,1.0,0,0.0,1,\n") ||
        !expect_bad_csv(header + "s1,calibration,1.0,0,nan,1,0.0\n") ||
        !expect_bad_csv(header + "s1,calibration,1.0,0,0.0,1,nan\n") ||
        !expect_bad_csv(header + "s1,calibration,1.0,0,0.0,0,inf\n"))
        return false;

    // Incomplete stroke (missing last tick) must be rejected.
    {
        const std::size_t last_nl = valid_csv.find_last_of('\n', valid_csv.size() - 2);
        if (last_nl == std::string::npos || !expect_bad_csv(valid_csv.substr(0, last_nl + 1)))
            return false;
    }

    // Cross-split duplicate stroke_id in CSV must be rejected.
    {
        std::string leaked = valid_csv;
        const std::string needle = "\ncsv_hold,holdout,";
        const std::string replacement = "\ncsv_cal,holdout,";
        std::size_t pos = 0;
        while ((pos = leaked.find(needle, pos)) != std::string::npos)
        {
            leaked.replace(pos, needle.size(), replacement);
            pos += replacement.size();
        }
        if (!expect_bad_csv(leaked))
            return false;
    }

    return true;
}

bool check_motion_coverage()
{
    // KB-124: all these strokes meet the CSV minimum, even when only rest is visible.
    const FrozenIdentifiedModel model{22.5, 0.08, 3};
    FrozenIdentifiedModel fitted{};
    StrokeEvaluation evaluation{};
    IdentificationStroke stroke{};
    stroke.stroke_id = "coverage";
    const auto rejected = [&]()
    {
        auto holdout = stroke;
        holdout.split = DatasetSplit::holdout;
        return !fit_calibration_strokes({stroke}, fitted) &&
               !evaluate_identification_stroke(model, holdout, {}, evaluation);
    };
    for (double target : {1.0, -1.0})
    {
        stroke.target_delta = target;
        stroke.command.fill(0.0);
        stroke.valid.fill(true);
        if (!rejected())
            return false;

        constexpr int k = 100;
        stroke.command[k - 1] = -target; // opposite direction cannot trigger the window
        stroke.command[k] = 0.01 * target;
        std::fill(stroke.command.begin() + k + 1, stroke.command.end(), target);
        stroke.valid.fill(false);
        std::fill_n(stroke.valid.begin(), 40, true);
        if (!rejected())
            return false;
        stroke.valid.fill(false);
        std::fill(stroke.valid.end() - 40, stroke.valid.end(), true);
        if (!rejected())
            return false;

        stroke.valid[k] = stroke.valid[k + 61] = true;
        std::fill_n(stroke.valid.begin() + k + 1, 39, true);
        if (!rejected())
            return false;
        stroke.valid[k + 60] = true;
        if (!evaluate_identification_stroke(model, stroke, {}, evaluation) ||
            !fit_calibration_strokes({stroke}, fitted))
            return false;

        // Only the 39 or 40 remaining ticks after onset can count.
        stroke.valid.fill(true);
        stroke.command.fill(0.0);
        std::fill(stroke.command.end() - 40, stroke.command.end(), target);
        if (!rejected())
            return false;
        stroke.command[EndMs - 40] = target;
        if (!evaluate_identification_stroke(model, stroke, {}, evaluation))
            return false;
    }

    std::vector<IdentificationStroke> strokes;
    if (!build_synthetic_identification_dataset(strokes))
        return false;
    for (auto &s : strokes)
    {
        if (s.split != DatasetSplit::holdout)
            continue;
        std::fill(s.valid.begin(), s.valid.end() - 40, false);
        if (evaluate_identification_stroke(model, s, {}, evaluation))
            return false;
    }
    std::vector<StrokeEvaluation> evaluations;
    IdentificationSummary summary{};
    return validate_identification_strokes(strokes) &&
           !run_parameter_identification(strokes, {}, "tail_only", evaluations, summary) &&
           evaluations.empty() && summary.verdict != IdentificationVerdict::validated;
}

bool check_observation_metrics_and_window_interrupt()
{
    Series cmd{};
    Series obs{};
    std::array<bool, EndMs + 1> valid{};
    valid.fill(true);

    // Positive stroke: target_delta = +2.0, inclusive +-1% band [1.98, 2.02] (2.02 is 1% overshoot).
    cmd.fill(2.0);
    obs.fill(1.98);
    obs.back() = 2.02;
    StrokeObservationMetrics m{};
    if (!measure_stroke_observations(2.0, cmd, valid, obs, m) || m.valid_samples != EndMs + 1 ||
        m.confirmed_ms != 20 || std::abs(m.overshoot_pct - 1.0) > 1e-12)
        return false;

    obs[100] = 2.25; // +0.25 beyond +2.0 = 12.5% overshoot; re-enters at 101 -> confirms at 121.
    if (!measure_stroke_observations(2.0, cmd, valid, obs, m) || m.confirmed_ms != 121 ||
        std::abs(m.overshoot_pct - 12.5) > 1e-12)
        return false;

    // Missing sample at tick 110 interrupts [101..121] window; restarts at 111 -> confirms at 131.
    valid[110] = false;
    if (!measure_stroke_observations(2.0, cmd, valid, obs, m) || m.valid_samples != EndMs ||
        m.confirmed_ms != 131)
        return false;

    // Missing sample inside final 20 ms leaves stroke unconfirmed.
    valid[EndMs - 10] = false;
    if (!measure_stroke_observations(2.0, cmd, valid, obs, m) || m.confirmed_ms.has_value())
        return false;

    // Negative stroke: target_delta = -1.5, excursion to -1.65 -> 10.0% overshoot.
    valid.fill(true);
    cmd.fill(-1.5);
    obs.fill(-1.5);
    obs[50] = -1.65;
    if (!measure_stroke_observations(-1.5, cmd, valid, obs, m) || m.confirmed_ms != 71 ||
        std::abs(m.overshoot_pct - 10.0) > 1e-12 || std::abs(m.following_peak - 0.15) > 1e-12)
        return false;

    return true;
}

bool check_synthetic_identification_and_anti_leakage()
{
    std::vector<IdentificationStroke> strokes;
    {
        std::ostringstream csv;
        if (!build_synthetic_identification_dataset(strokes) ||
            !format_identification_strokes_csv(csv, strokes))
            return false;
        std::istringstream in(csv.str());
        if (!parse_identification_strokes_csv(in, strokes))
            return false;
    }

    std::size_t cal_count = 0;
    std::size_t hold_count = 0;
    bool cal_pos = false;
    bool cal_neg = false;
    bool any_dropped = false;
    for (const auto &s : strokes)
    {
        const auto valid_n =
            static_cast<std::size_t>(std::count(s.valid.begin(), s.valid.end(), true));
        if (valid_n < MinValidStrokeSamples)
            return false;
        if (valid_n < s.valid.size())
            any_dropped = true;
        if (s.split == DatasetSplit::calibration)
        {
            ++cal_count;
            cal_pos = cal_pos || (s.target_delta > 0.0);
            cal_neg = cal_neg || (s.target_delta < 0.0);
        }
        else
        {
            ++hold_count;
        }
    }
    if (cal_count == 0 || hold_count == 0 || !cal_pos || !cal_neg || !any_dropped)
        return false;

    std::vector<StrokeEvaluation> evals;
    IdentificationSummary summary{};
    if (!run_parameter_identification(strokes, ValidationThresholds{}, "synthetic_fixture", evals,
                                      summary))
        return false;

    // Matrix §4: ground truth hz = 22.5, damping = 0.08, delay_ms = 3.
    // Must recover delay_ms == 3, hz relative error <= 2%, damping abs error <= 0.01, validated.
    if (summary.model.delay_ms != 3 ||
        std::abs(summary.model.hz - 22.5) / 22.5 > 0.02 ||
        std::abs(summary.model.damping - 0.08) > 0.01 ||
        summary.verdict != IdentificationVerdict::validated ||
        summary.calibration_strokes != cal_count ||
        summary.holdout_strokes != hold_count ||
        summary.holdout_passed_strokes != hold_count ||
        summary.holdout_unconfirmed_strokes != 0 ||
        !summary.has_positive_stroke || !summary.has_negative_stroke ||
        summary.min_abs_stroke <= 0.0 || summary.max_abs_stroke <= summary.min_abs_stroke)
        return false;

    // Anti-leakage proof: arbitrarily corrupting holdout strokes MUST NOT alter
    // FrozenIdentifiedModel by a single bit!
    auto perturbed = strokes;
    for (auto &s : perturbed)
    {
        if (s.split == DatasetSplit::holdout)
        {
            for (int k = 0; k <= EndMs; ++k)
                s.feedback[k] = -2.5 * s.command[k];
        }
    }
    std::vector<StrokeEvaluation> evals_perturbed;
    IdentificationSummary summary_perturbed{};
    if (!run_parameter_identification(perturbed, ValidationThresholds{}, "synthetic_fixture",
                                      evals_perturbed, summary_perturbed))
        return false;
    if (summary_perturbed.model.hz != summary.model.hz ||
        summary_perturbed.model.damping != summary.model.damping ||
        summary_perturbed.model.delay_ms != summary.model.delay_ms ||
        summary_perturbed.model.calibration_norm_rmse != summary.model.calibration_norm_rmse ||
        summary_perturbed.verdict != IdentificationVerdict::out_of_tolerance)
        return false;

    // Off-grid ground-truth checks (low-damping 31.7 Hz / 0.137 / 5 ms, and high-damping 47.3 Hz / 0.68 / 2 ms).
    constexpr Model off_grid_truth{Model::second_order, 31.7, 0.137, 5};
    IdentificationStroke c1{};
    IdentificationStroke c2{};
    IdentificationStroke h1{};
    IdentificationStroke h2{};
    if (!make_test_stroke("og_c1", DatasetSplit::calibration, 0.7, off_grid_truth, c1) ||
        !make_test_stroke("og_c2", DatasetSplit::calibration, -1.1, off_grid_truth, c2) ||
        !make_test_stroke("og_h1", DatasetSplit::holdout, 1.45, off_grid_truth, h1) ||
        !make_test_stroke("og_h2", DatasetSplit::holdout, -0.45, off_grid_truth, h2))
        return false;
    std::vector<StrokeEvaluation> og_evals;
    IdentificationSummary og_summary{};
    if (!run_parameter_identification({c1, c2, h1, h2}, ValidationThresholds{}, "off_grid",
                                      og_evals, og_summary))
        return false;
    if (og_summary.model.delay_ms != 5 ||
        std::abs(og_summary.model.hz - 31.7) / 31.7 > 0.02 ||
        std::abs(og_summary.model.damping - 0.137) > 0.01 ||
        og_summary.verdict != IdentificationVerdict::validated)
        return false;

    constexpr Model mod_damp_truth{Model::second_order, 16.8, 0.24, 2};
    if (!make_test_stroke("md_c1", DatasetSplit::calibration, 0.9, mod_damp_truth, c1) ||
        !make_test_stroke("md_c2", DatasetSplit::calibration, -0.6, mod_damp_truth, c2) ||
        !make_test_stroke("md_h1", DatasetSplit::holdout, 1.3, mod_damp_truth, h1) ||
        !make_test_stroke("md_h2", DatasetSplit::holdout, -1.2, mod_damp_truth, h2))
        return false;
    if (!run_parameter_identification({c1, c2, h1, h2}, ValidationThresholds{}, "mod_damp",
                                      og_evals, og_summary))
        return false;
    return og_summary.model.delay_ms == 2 &&
           std::abs(og_summary.model.hz - 16.8) / 16.8 <= 0.02 &&
           std::abs(og_summary.model.damping - 0.24) <= 0.01 &&
           og_summary.verdict == IdentificationVerdict::validated;
}

bool check_structural_mismatch_and_csv_recomputation()
{
    // 1. Structural mismatch: calibration sees clean 2nd-order motor response, while holdout
    // measures a compliant torsional load with significant backlash (unmodeled dynamics).
    std::vector<IdentificationStroke> strokes;
    if (!build_synthetic_identification_dataset(strokes))
        return false;

    constexpr Model motor_truth{Model::second_order, 22.5, 0.08, 3};
    constexpr LoadModel soft_backlash_load{0.0015, 8.0, 0.015, 0.015};
    for (auto &s : strokes)
    {
        if (s.split == DatasetSplit::holdout)
        {
            Series motor_pos{};
            Series load_pos{};
            if (!simulate(motor_truth, s.command, motor_pos) ||
                !simulate_load(soft_backlash_load, motor_pos, load_pos))
                return false;
            for (int k = 0; k <= EndMs; ++k)
            {
                if (s.valid[k])
                {
                    const auto counts = encoder_counts(load_pos[k], 4096.0);
                    if (!counts)
                        return false;
                    s.feedback[k] = static_cast<double>(*counts) / 4096.0;
                }
            }
        }
    }

    std::vector<StrokeEvaluation> mismatch_evals;
    IdentificationSummary mismatch_summary{};
    if (!run_parameter_identification(strokes, ValidationThresholds{}, "mismatch_fixture",
                                      mismatch_evals, mismatch_summary))
        return false;
    if (mismatch_summary.model.calibration_norm_rmse >= 0.005 ||
        mismatch_summary.verdict != IdentificationVerdict::out_of_tolerance ||
        mismatch_summary.holdout_passed_strokes == mismatch_summary.holdout_strokes ||
        (mismatch_summary.holdout_max_norm_following_rmse_diff <= 0.02 &&
         mismatch_summary.holdout_max_overshoot_pct_diff <= 5.0 &&
         mismatch_summary.holdout_max_confirm_time_diff_ms.value_or(100) <= 15))
        return false;

    // 2. Unconfirmed holdout stroke leaves confirmation fields empty in trace CSV and degrades.
    std::vector<IdentificationStroke> unconf_strokes;
    if (!build_synthetic_identification_dataset(unconf_strokes))
        return false;
    for (auto &s : unconf_strokes)
    {
        if (s.split == DatasetSplit::holdout)
        {
            s.valid[EndMs - 5] = false;
            s.feedback[EndMs - 5] = 0.0;
            break;
        }
    }
    std::vector<StrokeEvaluation> unconf_evals;
    IdentificationSummary unconf_summary{};
    std::ostringstream unconf_trace;
    if (!run_parameter_identification(unconf_strokes, ValidationThresholds{}, "unconfirmed_fixture",
                                      unconf_evals, unconf_summary) ||
        unconf_summary.verdict != IdentificationVerdict::out_of_tolerance ||
        unconf_summary.holdout_unconfirmed_strokes != 1 ||
        !write_identification_report(unconf_trace, unconf_summary, unconf_evals, true))
        return false;
    if (unconf_trace.str().find(",,,0\n") == std::string::npos)
        return false;

    // 3. Default CLI CSV outputs (--identify vs --identify --trace) independent recomputation.
    std::ostringstream summary_csv;
    std::ostringstream trace_csv;
    if (!write_identification_comparison(summary_csv, false) ||
        !write_identification_comparison(trace_csv, true))
        return false;

    std::istringstream trace_stream(trace_csv.str());
    std::string line;
    const std::string expected_trace_header =
        "source,stroke_id,split,target_delta,valid_samples,"
        "identified_hz,identified_damping,identified_delay_ms,position_norm_rmse,"
        "meas_following_rmse,pred_following_rmse,norm_following_rmse_diff,"
        "meas_following_peak,pred_following_peak,norm_following_peak_diff,"
        "meas_overshoot_pct,pred_overshoot_pct,overshoot_pct_diff,"
        "meas_confirm_ms,pred_confirm_ms,confirm_time_diff_ms,passed";
    if (!std::getline(trace_stream, line) || line != expected_trace_header)
        return false;

    std::string common_source;
    std::string common_hz;
    std::string common_damping;
    std::string common_delay;
    std::size_t cal_rows = 0;
    std::size_t hold_rows = 0;
    std::size_t hold_passed = 0;
    std::size_t hold_unconf = 0;
    double cal_weighted_sq = 0.0;
    std::uint64_t cal_total_valid = 0;
    double max_rmse_diff = 0.0;
    double max_peak_diff = 0.0;
    double max_os_diff = 0.0;
    bool has_confirm_diff = false;
    int max_confirm_diff = 0;
    double min_abs = std::numeric_limits<double>::infinity();
    double max_abs = 0.0;
    bool has_pos = false;
    bool has_neg = false;

    while (std::getline(trace_stream, line))
    {
        const auto cols = split_csv(line);
        if (cols.size() != 22)
            return false;
        if (common_source.empty())
        {
            common_source = cols[0];
            common_hz = cols[5];
            common_damping = cols[6];
            common_delay = cols[7];
        }
        else if (cols[0] != common_source || cols[5] != common_hz || cols[6] != common_damping ||
                 cols[7] != common_delay)
        {
            return false;
        }

        double target_delta = 0.0;
        std::uint64_t valid_n = 0;
        double pos_norm_rmse = 0.0;
        double meas_rmse = 0.0;
        double pred_rmse = 0.0;
        double rmse_diff = 0.0;
        double meas_peak = 0.0;
        double pred_peak = 0.0;
        double peak_diff = 0.0;
        double meas_os = 0.0;
        double pred_os = 0.0;
        double os_diff = 0.0;
        int passed_flag = -1;

        if (!parse_f64(cols[3], target_delta) || std::abs(target_delta) <= 1e-9 ||
            !parse_u64(cols[4], valid_n) || valid_n < MinValidStrokeSamples ||
            !parse_f64(cols[8], pos_norm_rmse) || !parse_f64(cols[9], meas_rmse) ||
            !parse_f64(cols[10], pred_rmse) || !parse_f64(cols[11], rmse_diff) ||
            !parse_f64(cols[12], meas_peak) || !parse_f64(cols[13], pred_peak) ||
            !parse_f64(cols[14], peak_diff) || !parse_f64(cols[15], meas_os) ||
            !parse_f64(cols[16], pred_os) || !parse_f64(cols[17], os_diff) ||
            !parse_i32(cols[21], passed_flag) || (passed_flag != 0 && passed_flag != 1))
            return false;

        const double abs_delta = std::abs(target_delta);
        if (std::abs(std::abs(pred_rmse - meas_rmse) / abs_delta - rmse_diff) > 1e-12 ||
            std::abs(std::abs(pred_peak - meas_peak) / abs_delta - peak_diff) > 1e-12 ||
            std::abs(std::abs(pred_os - meas_os) - os_diff) > 1e-12)
            return false;

        int meas_t = 0;
        int pred_t = 0;
        int diff_t = 0;
        const bool has_meas_t = !cols[18].empty() && parse_i32(cols[18], meas_t);
        const bool has_pred_t = !cols[19].empty() && parse_i32(cols[19], pred_t);
        const bool has_diff_t = !cols[20].empty() && parse_i32(cols[20], diff_t);
        if ((!cols[18].empty() && !has_meas_t) || (!cols[19].empty() && !has_pred_t) ||
            (!cols[20].empty() && !has_diff_t))
            return false;
        if ((has_meas_t && has_pred_t) != has_diff_t)
            return false;
        if (has_diff_t && std::abs(pred_t - meas_t) != diff_t)
            return false;

        const bool expected_pass =
            has_diff_t && rmse_diff <= 0.02 && os_diff <= 5.0 && diff_t <= 15;
        if ((passed_flag == 1) != expected_pass)
            return false;

        if (cols[2] == "calibration")
        {
            ++cal_rows;
            cal_weighted_sq += static_cast<double>(valid_n) * pos_norm_rmse * pos_norm_rmse;
            cal_total_valid += valid_n;
        }
        else if (cols[2] == "holdout")
        {
            ++hold_rows;
            if (passed_flag == 1)
                ++hold_passed;
            if (!has_diff_t)
                ++hold_unconf;
            else
            {
                max_confirm_diff = has_confirm_diff ? std::max(max_confirm_diff, diff_t) : diff_t;
                has_confirm_diff = true;
            }
            max_rmse_diff = std::max(max_rmse_diff, rmse_diff);
            max_peak_diff = std::max(max_peak_diff, peak_diff);
            max_os_diff = std::max(max_os_diff, os_diff);
            min_abs = std::min(min_abs, abs_delta);
            max_abs = std::max(max_abs, abs_delta);
            has_pos = has_pos || (target_delta > 0.0);
            has_neg = has_neg || (target_delta < 0.0);
        }
        else
        {
            return false;
        }
    }

    if (cal_rows == 0 || hold_rows == 0 || cal_total_valid == 0)
        return false;
    const double recomputed_cal_rmse =
        std::sqrt(cal_weighted_sq / static_cast<double>(cal_total_valid));

    std::istringstream sum_stream(summary_csv.str());
    const std::string expected_sum_header =
        "source,calibration_strokes,holdout_strokes,holdout_passed_strokes,"
        "holdout_unconfirmed_strokes,identified_hz,identified_damping,identified_delay_ms,"
        "calibration_norm_rmse,holdout_max_norm_following_rmse_diff,"
        "holdout_max_norm_following_peak_diff,holdout_max_overshoot_pct_diff,"
        "holdout_max_confirm_time_diff_ms,min_abs_stroke,max_abs_stroke,"
        "has_positive_stroke,has_negative_stroke,verdict";
    if (!std::getline(sum_stream, line) || line != expected_sum_header ||
        !std::getline(sum_stream, line))
        return false;
    const auto sum = split_csv(line);
    if (sum.size() != 18 || std::getline(sum_stream, line))
        return false;

    std::uint64_t s_cal = 0;
    std::uint64_t s_hold = 0;
    std::uint64_t s_pass = 0;
    std::uint64_t s_unconf = 0;
    double s_cal_rmse = 0.0;
    double s_rmse_diff = 0.0;
    double s_peak_diff = 0.0;
    double s_os_diff = 0.0;
    int s_dt = 0;
    double s_min_abs = 0.0;
    double s_max_abs = 0.0;
    int s_pos = -1;
    int s_neg = -1;

    if (sum[0] != common_source || common_source != "synthetic_fixture" ||
        !parse_u64(sum[1], s_cal) || s_cal != cal_rows ||
        !parse_u64(sum[2], s_hold) || s_hold != hold_rows ||
        !parse_u64(sum[3], s_pass) || s_pass != hold_passed ||
        !parse_u64(sum[4], s_unconf) || s_unconf != hold_unconf ||
        sum[5] != common_hz || sum[6] != common_damping || sum[7] != common_delay ||
        !parse_f64(sum[8], s_cal_rmse) || std::abs(s_cal_rmse - recomputed_cal_rmse) > 1e-12 ||
        !parse_f64(sum[9], s_rmse_diff) || std::abs(s_rmse_diff - max_rmse_diff) > 1e-12 ||
        !parse_f64(sum[10], s_peak_diff) || std::abs(s_peak_diff - max_peak_diff) > 1e-12 ||
        !parse_f64(sum[11], s_os_diff) || std::abs(s_os_diff - max_os_diff) > 1e-12)
        return false;

    if (has_confirm_diff ? (!parse_i32(sum[12], s_dt) || s_dt != max_confirm_diff)
                         : !sum[12].empty())
        return false;

    const std::string expected_verdict =
        (hold_passed == hold_rows) ? "validated" : "out_of_tolerance";
    return parse_f64(sum[13], s_min_abs) && std::abs(s_min_abs - min_abs) <= 1e-12 &&
           parse_f64(sum[14], s_max_abs) && std::abs(s_max_abs - max_abs) <= 1e-12 &&
           parse_i32(sum[15], s_pos) && s_pos == (has_pos ? 1 : 0) &&
           parse_i32(sum[16], s_neg) && s_neg == (has_neg ? 1 : 0) &&
           sum[17] == expected_verdict && sum[17] == "validated";
}

} // namespace

int main()
{
    if (!check_leakage_and_malformed_rejections())
    {
        std::puts("FAIL SIM-5 stroke split isolation, anti-leakage or malformed rejection");
        return 1;
    }
    if (!check_csv_import_and_rejections())
    {
        std::puts("FAIL SIM-5 per-tick stroke CSV import or malformed CSV rejection");
        return 1;
    }
    if (!check_motion_coverage())
    {
        std::puts("FAIL KB-124 SIM-5 motion onset coverage");
        return 1;
    }
    if (!check_observation_metrics_and_window_interrupt())
    {
        std::puts("FAIL SIM-5 observation metrics or missing-sample window reset");
        return 1;
    }
    if (!check_synthetic_identification_and_anti_leakage())
    {
        std::puts("FAIL SIM-5 synthetic ground-truth recovery or holdout invariance");
        return 1;
    }
    if (!check_structural_mismatch_and_csv_recomputation())
    {
        std::puts("FAIL SIM-5 structural mismatch degradation or trace-to-summary recomputation");
        return 1;
    }
    return 0;
}
