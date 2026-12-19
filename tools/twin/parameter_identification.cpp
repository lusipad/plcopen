#include "parameter_identification.h"

#include "feedback_link.h"
#include "otg/time_optimal.h"
#include "parameter_sweep.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <iomanip>
#include <istream>
#include <limits>
#include <locale>
#include <ostream>
#include <sstream>

namespace plcopen::tools::twin
{

const char *dataset_split_name(DatasetSplit split) noexcept
{
    switch (split)
    {
    case DatasetSplit::calibration:
        return "calibration";
    case DatasetSplit::holdout:
        return "holdout";
    }
    return nullptr;
}

const char *verdict_name(IdentificationVerdict verdict) noexcept
{
    switch (verdict)
    {
    case IdentificationVerdict::validated:
        return "validated";
    case IdentificationVerdict::out_of_tolerance:
        return "out_of_tolerance";
    }
    return nullptr;
}

namespace
{

constexpr double MinIdentifiableHz = 5.0;
constexpr double MaxIdentifiableHz = 80.0;
constexpr double MinIdentifiableDamping = 0.01;
constexpr double MaxIdentifiableDamping = 0.95;
constexpr double MinTargetDelta = 1e-9;

bool is_clean_token(const std::string &text) noexcept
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

bool valid_thresholds(const ValidationThresholds &thresholds) noexcept
{
    return std::isfinite(thresholds.max_norm_following_rmse_diff) &&
           thresholds.max_norm_following_rmse_diff >= 0.0 &&
           std::isfinite(thresholds.max_overshoot_pct_diff) &&
           thresholds.max_overshoot_pct_diff >= 0.0 && thresholds.max_confirm_time_diff_ms >= 0;
}

bool validate_single_stroke(const IdentificationStroke &stroke, std::size_t &valid_count) noexcept
{
    valid_count = 0;
    if (!dataset_split_name(stroke.split) || !is_clean_token(stroke.stroke_id) ||
        !std::isfinite(stroke.target_delta) || std::abs(stroke.target_delta) <= MinTargetDelta)
        return false;

    for (int k = 0; k <= EndMs; ++k)
    {
        if (!std::isfinite(stroke.command[k]))
            return false;
        if (stroke.valid[k])
        {
            if (!std::isfinite(stroke.feedback[k]))
                return false;
            ++valid_count;
        }
    }
    return valid_count >= static_cast<std::size_t>(MinValidStrokeSamples);
}

// KB-124: keep sparse CSV records readable, but require feedback during motion.
bool has_motion_coverage(const IdentificationStroke &stroke) noexcept
{
    const double threshold = 0.01 * stroke.target_delta;
    for (int k = 0; k <= EndMs; ++k)
    {
        if (threshold > 0.0 ? stroke.command[k] < threshold : stroke.command[k] > threshold)
            continue;
        const int last = std::min(k + 60, EndMs);
        return std::count(stroke.valid.begin() + k + 1, stroke.valid.begin() + last + 1, true) >=
               MinValidStrokeSamples;
    }
    return false;
}

bool has_unique_stroke_ids(const std::vector<IdentificationStroke> &strokes)
{
    std::vector<std::string> ids;
    ids.reserve(strokes.size());
    for (const IdentificationStroke &stroke : strokes)
        ids.push_back(stroke.stroke_id);
    std::sort(ids.begin(), ids.end());
    return std::adjacent_find(ids.begin(), ids.end()) == ids.end();
}

bool compute_calibration_objective(const std::vector<IdentificationStroke> &calibration_strokes,
                                   double hz, double damping, int delay_ms, double &out_rmse)
{
    double sum_sq = 0.0;
    std::size_t total_valid = 0;
    Series pred{};
    for (const IdentificationStroke &stroke : calibration_strokes)
    {
        if (!simulate(Model{Model::second_order, hz, damping, delay_ms}, stroke.command, pred))
            return false;
        const double inv_scale = 1.0 / std::abs(stroke.target_delta);
        for (int k = 0; k <= EndMs; ++k)
        {
            if (!stroke.valid[k])
                continue;
            const double diff = (pred[k] - stroke.feedback[k]) * inv_scale;
            sum_sq += diff * diff;
            ++total_valid;
        }
    }
    if (total_valid == 0 || !std::isfinite(sum_sq))
        return false;
    out_rmse = std::sqrt(sum_sq / static_cast<double>(total_valid));
    return std::isfinite(out_rmse);
}

bool parse_strict_int(const std::string &text, int &out)
{
    if (text.empty() || std::isspace(static_cast<unsigned char>(text.front())) ||
        std::isspace(static_cast<unsigned char>(text.back())))
        return false;
    std::istringstream stream(text);
    stream.imbue(std::locale::classic());
    long long parsed = 0;
    char extra = '\0';
    if (!(stream >> parsed) || (stream >> extra) || parsed < std::numeric_limits<int>::min() ||
        parsed > std::numeric_limits<int>::max())
        return false;
    out = static_cast<int>(parsed);
    return true;
}

bool parse_strict_double(const std::string &text, double &out)
{
    if (text.empty() || std::isspace(static_cast<unsigned char>(text.front())) ||
        std::isspace(static_cast<unsigned char>(text.back())))
        return false;
    std::istringstream stream(text);
    stream.imbue(std::locale::classic());
    double parsed = 0.0;
    char extra = '\0';
    if (!(stream >> parsed) || (stream >> extra) || !std::isfinite(parsed))
        return false;
    out = parsed;
    return true;
}

std::vector<std::string> split_csv_line(const std::string &line)
{
    std::vector<std::string> cols;
    cols.reserve(7);
    std::size_t start = 0;
    while (true)
    {
        const std::size_t comma = line.find(',', start);
        if (comma == std::string::npos)
        {
            cols.push_back(line.substr(start));
            break;
        }
        cols.push_back(line.substr(start, comma - start));
        start = comma + 1;
    }
    return cols;
}

void write_optional_int(std::ostream &out, std::optional<int> value)
{
    if (value)
        out << *value;
}

} // namespace

bool validate_identification_strokes(const std::vector<IdentificationStroke> &strokes)
{
    if (strokes.size() < 2)
        return false;

    std::size_t cal_count = 0;
    std::size_t hold_count = 0;
    for (const IdentificationStroke &stroke : strokes)
    {
        std::size_t valid_count = 0;
        if (!validate_single_stroke(stroke, valid_count))
            return false;
        if (stroke.split == DatasetSplit::calibration)
            ++cal_count;
        else if (stroke.split == DatasetSplit::holdout)
            ++hold_count;
    }
    if (cal_count == 0 || hold_count == 0)
        return false;
    return has_unique_stroke_ids(strokes);
}

bool fit_calibration_strokes(const std::vector<IdentificationStroke> &calibration_strokes,
                             FrozenIdentifiedModel &out_model, int max_delay_ms)
{
    if (calibration_strokes.empty() || max_delay_ms < 0 || max_delay_ms > EndMs)
        return false;

    for (const IdentificationStroke &stroke : calibration_strokes)
    {
        std::size_t valid_count = 0;
        if (stroke.split != DatasetSplit::calibration ||
            !validate_single_stroke(stroke, valid_count) || !has_motion_coverage(stroke))
            return false;
    }
    if (!has_unique_stroke_ids(calibration_strokes))
        return false;

    constexpr std::array<double, 16> CoarseHz = {5.0,  10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0,
                                                 45.0, 50.0, 55.0, 60.0, 65.0, 70.0, 75.0, 80.0};
    constexpr std::array<double, 11> CoarseDamping = {0.01, 0.03, 0.06, 0.10, 0.15, 0.22,
                                                      0.32, 0.45, 0.60, 0.78, 0.95};
    constexpr int Offsets[8][2] = {{-1, 0},  {1, 0},  {0, -1}, {0, 1},
                                   {-1, -1}, {-1, 1}, {1, -1}, {1, 1}};

    bool has_global_best = false;
    FrozenIdentifiedModel global_best{};

    for (int delay_ms = 0; delay_ms <= max_delay_ms; ++delay_ms)
    {
        bool has_delay_best = false;
        double best_hz = CoarseHz[0];
        double best_damping = CoarseDamping[0];
        double best_rmse = std::numeric_limits<double>::infinity();

        // Stage 1: deterministic coarse grid over [5.0, 80.0] Hz x [0.01, 0.95].
        for (double hz : CoarseHz)
        {
            for (double damping : CoarseDamping)
            {
                double rmse = 0.0;
                if (!compute_calibration_objective(calibration_strokes, hz, damping, delay_ms,
                                                   rmse))
                    return false;
                if (!has_delay_best || rmse + 1e-15 < best_rmse)
                {
                    has_delay_best = true;
                    best_hz = hz;
                    best_damping = damping;
                    best_rmse = rmse;
                }
            }
        }

        // Stage 2: deterministic local fine grid around coarse winner.
        const double center_hz = best_hz;
        const double center_damping = best_damping;
        const double fine_step_hz = 1.1;
        const double fine_step_damping = std::max(0.017, 0.2 * center_damping);
        for (int ih = -2; ih <= 2; ++ih)
        {
            const double hz = std::clamp(center_hz + static_cast<double>(ih) * fine_step_hz,
                                         MinIdentifiableHz, MaxIdentifiableHz);
            for (int iz = -2; iz <= 2; ++iz)
            {
                if (ih == 0 && iz == 0)
                    continue;
                const double damping =
                    std::clamp(center_damping + static_cast<double>(iz) * fine_step_damping,
                               MinIdentifiableDamping, MaxIdentifiableDamping);
                double rmse = 0.0;
                if (!compute_calibration_objective(calibration_strokes, hz, damping, delay_ms,
                                                   rmse))
                    return false;
                if (rmse + 1e-15 < best_rmse)
                {
                    best_hz = hz;
                    best_damping = damping;
                    best_rmse = rmse;
                }
            }
        }

        // Stage 3: fixed-round coordinate pattern search with step halving.
        double step_hz = fine_step_hz;
        double step_damping = fine_step_damping;
        for (int round = 0; round < 11; ++round)
        {
            for (int iter = 0; iter < 6; ++iter)
            {
                bool improved = false;
                double next_hz = best_hz;
                double next_damping = best_damping;
                double next_rmse = best_rmse;
                for (const auto &offset : Offsets)
                {
                    const double cand_hz = std::clamp(
                        best_hz + static_cast<double>(offset[0]) * step_hz, MinIdentifiableHz,
                        MaxIdentifiableHz);
                    const double cand_damping = std::clamp(
                        best_damping + static_cast<double>(offset[1]) * step_damping,
                        MinIdentifiableDamping, MaxIdentifiableDamping);
                    if (cand_hz == best_hz && cand_damping == best_damping)
                        continue;
                    double rmse = 0.0;
                    if (!compute_calibration_objective(calibration_strokes, cand_hz, cand_damping,
                                                       delay_ms, rmse))
                        return false;
                    if (rmse + 1e-15 < next_rmse)
                    {
                        improved = true;
                        next_hz = cand_hz;
                        next_damping = cand_damping;
                        next_rmse = rmse;
                    }
                }
                if (!improved)
                    break;
                best_hz = next_hz;
                best_damping = next_damping;
                best_rmse = next_rmse;
            }
            step_hz *= 0.5;
            step_damping *= 0.5;
        }

        if (!has_global_best || best_rmse + 1e-15 < global_best.calibration_norm_rmse)
        {
            has_global_best = true;
            global_best = {best_hz, best_damping, delay_ms, best_rmse};
        }
    }

    if (!has_global_best)
        return false;
    out_model = global_best;
    return true;
}

bool measure_stroke_observations(double target_delta, const Series &command,
                                 const std::array<bool, EndMs + 1> &valid, const Series &series,
                                 StrokeObservationMetrics &out)
{
    if (!std::isfinite(target_delta) || std::abs(target_delta) <= MinTargetDelta)
        return false;
    for (double cmd : command)
        if (!std::isfinite(cmd))
            return false;

    const double abs_target = std::abs(target_delta);
    const double band = 0.01 * abs_target;
    const double lo = target_delta - band;
    const double hi = target_delta + band;

    std::size_t valid_n = 0;
    double err_sq_sum = 0.0;
    double err_peak = 0.0;
    double max_norm_progress = 1.0;
    int first_inside = 0;

    for (int t = 0; t <= EndMs; ++t)
    {
        if (!valid[t])
        {
            first_inside = t + 1;
            continue;
        }
        const double y = series[t];
        if (!std::isfinite(y))
            return false;
        ++valid_n;
        const double err = std::abs(command[t] - y);
        const double norm_progress = y / target_delta;
        if (!std::isfinite(err) || !std::isfinite(norm_progress))
            return false;
        err_sq_sum += err * err;
        err_peak = std::max(err_peak, err);
        max_norm_progress = std::max(max_norm_progress, norm_progress);
        if (y < lo || y > hi)
            first_inside = t + 1;
    }

    if (valid_n == 0 || !std::isfinite(err_sq_sum))
        return false;

    out = {};
    out.valid_samples = valid_n;
    out.following_rmse = std::sqrt(err_sq_sum / static_cast<double>(valid_n));
    out.following_peak = err_peak;
    out.overshoot_pct = 100.0 * (max_norm_progress - 1.0);
    if (first_inside + 20 <= EndMs)
        out.confirmed_ms = first_inside + 20;
    return std::isfinite(out.following_rmse) && std::isfinite(out.following_peak) &&
           std::isfinite(out.overshoot_pct);
}

bool evaluate_identification_stroke(const FrozenIdentifiedModel &model,
                                    const IdentificationStroke &stroke,
                                    const ValidationThresholds &thresholds, StrokeEvaluation &out)
{
    std::size_t valid_n = 0;
    if (!valid_thresholds(thresholds) || !validate_single_stroke(stroke, valid_n) ||
        !has_motion_coverage(stroke))
        return false;

    Series pred{};
    if (!simulate(Model{Model::second_order, model.hz, model.damping, model.delay_ms},
                  stroke.command, pred))
        return false;

    StrokeObservationMetrics meas{};
    StrokeObservationMetrics pred_metrics{};
    if (!measure_stroke_observations(stroke.target_delta, stroke.command, stroke.valid,
                                     stroke.feedback, meas) ||
        !measure_stroke_observations(stroke.target_delta, stroke.command, stroke.valid, pred,
                                     pred_metrics))
        return false;

    const double abs_target = std::abs(stroke.target_delta);
    const double inv_scale = 1.0 / abs_target;
    double pos_sq_sum = 0.0;
    for (int k = 0; k <= EndMs; ++k)
    {
        if (!stroke.valid[k])
            continue;
        const double diff = (pred[k] - stroke.feedback[k]) * inv_scale;
        pos_sq_sum += diff * diff;
    }
    if (!std::isfinite(pos_sq_sum))
        return false;

    out = {};
    out.stroke_id = stroke.stroke_id;
    out.split = stroke.split;
    out.target_delta = stroke.target_delta;
    out.valid_samples = valid_n;
    out.position_norm_rmse = std::sqrt(pos_sq_sum / static_cast<double>(valid_n));
    out.measured = meas;
    out.predicted = pred_metrics;
    out.norm_following_rmse_diff =
        std::abs(pred_metrics.following_rmse - meas.following_rmse) * inv_scale;
    out.norm_following_peak_diff =
        std::abs(pred_metrics.following_peak - meas.following_peak) * inv_scale;
    out.overshoot_pct_diff = std::abs(pred_metrics.overshoot_pct - meas.overshoot_pct);
    if (meas.confirmed_ms && pred_metrics.confirmed_ms)
        out.confirm_time_diff_ms = std::abs(*pred_metrics.confirmed_ms - *meas.confirmed_ms);

    if (!std::isfinite(out.position_norm_rmse) || !std::isfinite(out.norm_following_rmse_diff) ||
        !std::isfinite(out.norm_following_peak_diff) || !std::isfinite(out.overshoot_pct_diff))
        return false;

    out.passed = out.confirm_time_diff_ms.has_value() &&
                 out.norm_following_rmse_diff <= thresholds.max_norm_following_rmse_diff &&
                 out.overshoot_pct_diff <= thresholds.max_overshoot_pct_diff &&
                 *out.confirm_time_diff_ms <= thresholds.max_confirm_time_diff_ms;
    return true;
}

bool run_parameter_identification(const std::vector<IdentificationStroke> &strokes,
                                  const ValidationThresholds &thresholds, const std::string &source,
                                  std::vector<StrokeEvaluation> &evaluations,
                                  IdentificationSummary &summary, int max_delay_ms)
{
    evaluations.clear();
    summary = {};
    if (!is_clean_token(source) || !valid_thresholds(thresholds) ||
        !validate_identification_strokes(strokes))
        return false;

    // D1/D2 structural holdout isolation: extract ONLY calibration strokes before fitting.
    std::vector<IdentificationStroke> calibration_only;
    for (const IdentificationStroke &stroke : strokes)
    {
        if (stroke.split == DatasetSplit::calibration)
            calibration_only.push_back(stroke);
    }

    FrozenIdentifiedModel frozen_model{};
    if (!fit_calibration_strokes(calibration_only, frozen_model, max_delay_ms))
        return false;

    evaluations.reserve(strokes.size());
    summary.source = source;
    summary.model = frozen_model;
    summary.min_abs_stroke = std::numeric_limits<double>::infinity();
    summary.max_abs_stroke = 0.0;

    for (const IdentificationStroke &stroke : strokes)
    {
        StrokeEvaluation eval{};
        if (!evaluate_identification_stroke(frozen_model, stroke, thresholds, eval))
        {
            evaluations.clear();
            summary = {};
            return false;
        }
        if (eval.split == DatasetSplit::calibration)
        {
            ++summary.calibration_strokes;
        }
        else
        {
            ++summary.holdout_strokes;
            if (eval.passed)
                ++summary.holdout_passed_strokes;
            if (!eval.confirm_time_diff_ms)
                ++summary.holdout_unconfirmed_strokes;
            else if (!summary.holdout_max_confirm_time_diff_ms ||
                     *eval.confirm_time_diff_ms > *summary.holdout_max_confirm_time_diff_ms)
                summary.holdout_max_confirm_time_diff_ms = eval.confirm_time_diff_ms;

            summary.holdout_max_norm_following_rmse_diff =
                std::max(summary.holdout_max_norm_following_rmse_diff, eval.norm_following_rmse_diff);
            summary.holdout_max_norm_following_peak_diff =
                std::max(summary.holdout_max_norm_following_peak_diff, eval.norm_following_peak_diff);
            summary.holdout_max_overshoot_pct_diff =
                std::max(summary.holdout_max_overshoot_pct_diff, eval.overshoot_pct_diff);

            const double abs_delta = std::abs(eval.target_delta);
            summary.min_abs_stroke = std::min(summary.min_abs_stroke, abs_delta);
            summary.max_abs_stroke = std::max(summary.max_abs_stroke, abs_delta);
            if (eval.target_delta > 0.0)
                summary.has_positive_stroke = true;
            if (eval.target_delta < 0.0)
                summary.has_negative_stroke = true;
        }
        evaluations.push_back(std::move(eval));
    }

    if (summary.calibration_strokes == 0 || summary.holdout_strokes == 0)
    {
        evaluations.clear();
        summary = {};
        return false;
    }

    summary.verdict = (summary.holdout_passed_strokes == summary.holdout_strokes)
                          ? IdentificationVerdict::validated
                          : IdentificationVerdict::out_of_tolerance;
    return true;
}

bool build_synthetic_identification_dataset(std::vector<IdentificationStroke> &strokes)
{
    strokes.clear();
    struct StrokeSpec
    {
        const char *id;
        DatasetSplit split;
        double target_delta;
        double max_vel;
        double max_acc;
        double max_jerk;
    };

    constexpr StrokeSpec Specs[] = {
        {"cal_pos_short", DatasetSplit::calibration, 0.50, 0.015, 0.0008, 0.00015},
        {"cal_neg_short", DatasetSplit::calibration, -0.45, 0.015, 0.0008, 0.00015},
        {"cal_pos_med", DatasetSplit::calibration, 1.00, 0.025, 0.0012, 0.00025},
        {"cal_neg_med", DatasetSplit::calibration, -0.90, 0.025, 0.0012, 0.00025},
        {"hold_pos_fine", DatasetSplit::holdout, 0.35, 0.010, 0.0005, 0.00010},
        {"hold_neg_mid", DatasetSplit::holdout, -0.75, 0.020, 0.0010, 0.00020},
        {"hold_pos_long", DatasetSplit::holdout, 1.60, 0.032, 0.0016, 0.00035},
        {"hold_neg_long", DatasetSplit::holdout, -1.40, 0.028, 0.0014, 0.00030},
    };

    constexpr Model TruthPlant{Model::second_order, 22.5, 0.08, 3};
    constexpr double CountsPerRad = 4096.0;

    strokes.reserve(std::size(Specs));
    for (std::size_t idx = 0; idx < std::size(Specs); ++idx)
    {
        const StrokeSpec &spec = Specs[idx];
        const auto plan = plcopen::core::otg::plan_time_optimal(
            {0.0, 0.0, 0.0}, {spec.target_delta, 0.0, 0.0},
            {spec.max_vel, spec.max_acc, spec.max_acc, spec.max_jerk});
        if (!plan)
        {
            strokes.clear();
            return false;
        }

        IdentificationStroke stroke{};
        stroke.stroke_id = spec.id;
        stroke.split = spec.split;
        stroke.target_delta = spec.target_delta;

        const std::int64_t duration = plan.value().duration_cycles();
        for (int k = 0; k <= EndMs; ++k)
        {
            const auto tick =
                plcopen::core::rt::CycleTick::from_cycles(std::min<std::int64_t>(k, duration));
            stroke.command[k] = plcopen::core::otg::sample(plan.value(), tick).position;
        }

        Series truth_pos{};
        if (!simulate(TruthPlant, stroke.command, truth_pos))
        {
            strokes.clear();
            return false;
        }

        const int guaranteed_drop_tick = 35 + static_cast<int>(idx) * 19;
        for (int k = 0; k <= EndMs; ++k)
        {
            bool dropped = (k == guaranteed_drop_tick);
            if (!dropped && k >= 15 && k <= 220)
            {
                const std::uint64_t h = splitmix64(
                    DefaultIdentificationSeed ^
                    ((static_cast<std::uint64_t>(idx) << 16) + static_cast<std::uint64_t>(k)));
                dropped = (h % 47ULL) == 0ULL;
            }
            if (dropped)
            {
                stroke.valid[k] = false;
                stroke.feedback[k] = 0.0;
            }
            else
            {
                const auto counts = encoder_counts(truth_pos[k], CountsPerRad);
                if (!counts)
                {
                    strokes.clear();
                    return false;
                }
                stroke.valid[k] = true;
                stroke.feedback[k] = static_cast<double>(*counts) / CountsPerRad;
            }
        }
        strokes.push_back(std::move(stroke));
    }

    return validate_identification_strokes(strokes);
}

bool format_identification_strokes_csv(std::ostream &out,
                                       const std::vector<IdentificationStroke> &strokes)
{
    if (!out || !validate_identification_strokes(strokes))
        return false;

    // Keep caller formatting (e.g. fixed notation) out of the raw exchange format.
    std::ostream csv(out.rdbuf());
    csv.imbue(std::locale::classic());
    csv << std::setprecision(std::numeric_limits<double>::max_digits10)
        << "stroke_id,split,target_delta,t_ms,command,valid,feedback\n";
    for (const IdentificationStroke &stroke : strokes)
    {
        const char *split_tag = dataset_split_name(stroke.split);
        if (split_tag == nullptr)
            return false;
        for (int k = 0; k <= EndMs; ++k)
        {
            csv << stroke.stroke_id << ',' << split_tag << ',' << stroke.target_delta << ',' << k
                << ',' << stroke.command[k] << ',' << (stroke.valid[k] ? 1 : 0) << ',';
            if (stroke.valid[k])
                csv << stroke.feedback[k];
            csv << '\n';
        }
    }
    return csv.good();
}

bool parse_identification_strokes_csv(std::istream &in, std::vector<IdentificationStroke> &strokes)
{
    strokes.clear();
    std::string line;
    if (!std::getline(in, line))
        return false;
    if (!line.empty() && line.back() == '\r')
        line.pop_back();
    if (line != "stroke_id,split,target_delta,t_ms,command,valid,feedback")
        return false;

    std::vector<std::array<bool, EndMs + 1>> seen_ticks;
    while (std::getline(in, line))
    {
        if (!line.empty() && line.back() == '\r')
            line.pop_back();
        if (line.empty() && in.eof())
            break;

        const auto cols = split_csv_line(line);
        if (cols.size() != 7 || !is_clean_token(cols[0]))
        {
            strokes.clear();
            return false;
        }

        DatasetSplit split = DatasetSplit::calibration;
        if (cols[1] == "calibration")
            split = DatasetSplit::calibration;
        else if (cols[1] == "holdout")
            split = DatasetSplit::holdout;
        else
        {
            strokes.clear();
            return false;
        }

        double target_delta = 0.0;
        int tick_ms = -1;
        double command_val = 0.0;
        if (!parse_strict_double(cols[2], target_delta) ||
            std::abs(target_delta) <= MinTargetDelta || !parse_strict_int(cols[3], tick_ms) ||
            tick_ms < 0 || tick_ms > EndMs || !parse_strict_double(cols[4], command_val))
        {
            strokes.clear();
            return false;
        }

        bool is_valid = false;
        if (cols[5] == "1")
            is_valid = true;
        else if (cols[5] == "0")
            is_valid = false;
        else
        {
            strokes.clear();
            return false;
        }

        double feedback_val = 0.0;
        if (is_valid)
        {
            if (!parse_strict_double(cols[6], feedback_val))
            {
                strokes.clear();
                return false;
            }
        }
        else if (!cols[6].empty() && !parse_strict_double(cols[6], feedback_val))
        {
            strokes.clear();
            return false;
        }

        std::size_t stroke_index = strokes.size();
        for (std::size_t i = 0; i < strokes.size(); ++i)
        {
            if (strokes[i].stroke_id == cols[0])
            {
                stroke_index = i;
                break;
            }
        }

        if (stroke_index == strokes.size())
        {
            IdentificationStroke fresh{};
            fresh.stroke_id = cols[0];
            fresh.split = split;
            fresh.target_delta = target_delta;
            strokes.push_back(std::move(fresh));
            seen_ticks.emplace_back();
        }
        else if (strokes[stroke_index].split != split ||
                 strokes[stroke_index].target_delta != target_delta)
        {
            strokes.clear();
            return false;
        }

        if (seen_ticks[stroke_index][tick_ms])
        {
            strokes.clear();
            return false;
        }
        seen_ticks[stroke_index][tick_ms] = true;
        strokes[stroke_index].command[tick_ms] = command_val;
        strokes[stroke_index].valid[tick_ms] = is_valid;
        strokes[stroke_index].feedback[tick_ms] = is_valid ? feedback_val : 0.0;
    }

    for (const auto &mask : seen_ticks)
    {
        for (int k = 0; k <= EndMs; ++k)
        {
            if (!mask[k])
            {
                strokes.clear();
                return false;
            }
        }
    }

    if (in.bad() || !in.eof() || !validate_identification_strokes(strokes))
    {
        strokes.clear();
        return false;
    }
    return true;
}

bool write_identification_report(std::ostream &out, const IdentificationSummary &summary,
                                 const std::vector<StrokeEvaluation> &evaluations, bool trace)
{
    const char *verdict_tag = verdict_name(summary.verdict);
    if (!is_clean_token(summary.source) || !verdict_tag || summary.calibration_strokes == 0 ||
        summary.holdout_strokes == 0 ||
        evaluations.size() != summary.calibration_strokes + summary.holdout_strokes)
        return false;

    out << std::setprecision(15);
    if (trace)
    {
        out << "source,stroke_id,split,target_delta,valid_samples,"
               "identified_hz,identified_damping,identified_delay_ms,position_norm_rmse,"
               "meas_following_rmse,pred_following_rmse,norm_following_rmse_diff,"
               "meas_following_peak,pred_following_peak,norm_following_peak_diff,"
               "meas_overshoot_pct,pred_overshoot_pct,overshoot_pct_diff,"
               "meas_confirm_ms,pred_confirm_ms,confirm_time_diff_ms,passed\n";
        for (const StrokeEvaluation &row : evaluations)
        {
            const char *split_tag = dataset_split_name(row.split);
            if (!split_tag || !is_clean_token(row.stroke_id))
                return false;
            out << summary.source << ',' << row.stroke_id << ',' << split_tag << ','
                << row.target_delta << ',' << row.valid_samples << ',' << summary.model.hz << ','
                << summary.model.damping << ',' << summary.model.delay_ms << ','
                << row.position_norm_rmse << ',' << row.measured.following_rmse << ','
                << row.predicted.following_rmse << ',' << row.norm_following_rmse_diff << ','
                << row.measured.following_peak << ',' << row.predicted.following_peak << ','
                << row.norm_following_peak_diff << ',' << row.measured.overshoot_pct << ','
                << row.predicted.overshoot_pct << ',' << row.overshoot_pct_diff << ',';
            write_optional_int(out, row.measured.confirmed_ms);
            out << ',';
            write_optional_int(out, row.predicted.confirmed_ms);
            out << ',';
            write_optional_int(out, row.confirm_time_diff_ms);
            out << ',' << (row.passed ? 1 : 0) << '\n';
        }
        return out.good();
    }

    out << "source,calibration_strokes,holdout_strokes,holdout_passed_strokes,"
           "holdout_unconfirmed_strokes,identified_hz,identified_damping,identified_delay_ms,"
           "calibration_norm_rmse,holdout_max_norm_following_rmse_diff,"
           "holdout_max_norm_following_peak_diff,holdout_max_overshoot_pct_diff,"
           "holdout_max_confirm_time_diff_ms,min_abs_stroke,max_abs_stroke,"
           "has_positive_stroke,has_negative_stroke,verdict\n";
    out << summary.source << ',' << summary.calibration_strokes << ',' << summary.holdout_strokes
        << ',' << summary.holdout_passed_strokes << ',' << summary.holdout_unconfirmed_strokes
        << ',' << summary.model.hz << ',' << summary.model.damping << ',' << summary.model.delay_ms
        << ',' << summary.model.calibration_norm_rmse << ','
        << summary.holdout_max_norm_following_rmse_diff << ','
        << summary.holdout_max_norm_following_peak_diff << ','
        << summary.holdout_max_overshoot_pct_diff << ',';
    write_optional_int(out, summary.holdout_max_confirm_time_diff_ms);
    out << ',' << summary.min_abs_stroke << ',' << summary.max_abs_stroke << ','
        << (summary.has_positive_stroke ? 1 : 0) << ',' << (summary.has_negative_stroke ? 1 : 0)
        << ',' << verdict_tag << '\n';
    return out.good();
}

bool write_identification_comparison(std::ostream &out, bool trace)
{
    std::vector<IdentificationStroke> strokes;
    std::vector<StrokeEvaluation> evaluations;
    IdentificationSummary summary{};
    if (!build_synthetic_identification_dataset(strokes) ||
        !run_parameter_identification(strokes, ValidationThresholds{}, "synthetic_fixture",
                                      evaluations, summary))
        return false;
    return write_identification_report(out, summary, evaluations, trace);
}

} // namespace plcopen::tools::twin
