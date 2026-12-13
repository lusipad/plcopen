#pragma once

#include "servo_response.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <iosfwd>
#include <optional>
#include <string>
#include <vector>

namespace plcopen::tools::twin
{

// SIM-5 / KB-118: offline servo parameter identification and holdout verification.
inline constexpr std::uint64_t DefaultIdentificationSeed = 0x53494D35ULL;
inline constexpr int MinValidStrokeSamples = 40;
inline constexpr int DefaultMaxIdentificationDelayMs = 12;

enum class DatasetSplit
{
    calibration,
    holdout
};

enum class IdentificationVerdict
{
    validated,
    out_of_tolerance
};

struct IdentificationStroke
{
    std::string stroke_id;
    DatasetSplit split = DatasetSplit::calibration;
    double target_delta = 0.0;
    Series command{};
    std::array<bool, EndMs + 1> valid{};
    Series feedback{};
};

struct FrozenIdentifiedModel
{
    double hz = 0.0;
    double damping = 0.0;
    int delay_ms = 0;
    double calibration_norm_rmse = 0.0;
};

struct ValidationThresholds
{
    double max_norm_following_rmse_diff = 0.02;
    double max_overshoot_pct_diff = 5.0;
    int max_confirm_time_diff_ms = 15;
};

struct StrokeObservationMetrics
{
    std::size_t valid_samples = 0;
    double following_rmse = 0.0;
    double following_peak = 0.0;
    double overshoot_pct = 0.0;
    std::optional<int> confirmed_ms;
};

struct StrokeEvaluation
{
    std::string stroke_id;
    DatasetSplit split = DatasetSplit::calibration;
    double target_delta = 0.0;
    std::size_t valid_samples = 0;
    double position_norm_rmse = 0.0;
    StrokeObservationMetrics measured{};
    StrokeObservationMetrics predicted{};
    double norm_following_rmse_diff = 0.0;
    double norm_following_peak_diff = 0.0;
    double overshoot_pct_diff = 0.0;
    std::optional<int> confirm_time_diff_ms;
    bool passed = false;
};

struct IdentificationSummary
{
    std::string source = "synthetic_fixture";
    std::size_t calibration_strokes = 0;
    std::size_t holdout_strokes = 0;
    std::size_t holdout_passed_strokes = 0;
    std::size_t holdout_unconfirmed_strokes = 0;
    FrozenIdentifiedModel model{};
    double holdout_max_norm_following_rmse_diff = 0.0;
    double holdout_max_norm_following_peak_diff = 0.0;
    double holdout_max_overshoot_pct_diff = 0.0;
    std::optional<int> holdout_max_confirm_time_diff_ms;
    double min_abs_stroke = 0.0;
    double max_abs_stroke = 0.0;
    bool has_positive_stroke = false;
    bool has_negative_stroke = false;
    IdentificationVerdict verdict = IdentificationVerdict::out_of_tolerance;
};

const char *dataset_split_name(DatasetSplit split) noexcept;
const char *verdict_name(IdentificationVerdict verdict) noexcept;
bool validate_identification_strokes(const std::vector<IdentificationStroke> &strokes);
bool fit_calibration_strokes(const std::vector<IdentificationStroke> &calibration_strokes,
                             FrozenIdentifiedModel &out_model,
                             int max_delay_ms = DefaultMaxIdentificationDelayMs);
bool measure_stroke_observations(double target_delta, const Series &command,
                                 const std::array<bool, EndMs + 1> &valid, const Series &series,
                                 StrokeObservationMetrics &out);
bool evaluate_identification_stroke(const FrozenIdentifiedModel &model,
                                    const IdentificationStroke &stroke,
                                    const ValidationThresholds &thresholds,
                                    StrokeEvaluation &out);
bool run_parameter_identification(const std::vector<IdentificationStroke> &strokes,
                                  const ValidationThresholds &thresholds,
                                  const std::string &source,
                                  std::vector<StrokeEvaluation> &evaluations,
                                  IdentificationSummary &summary,
                                  int max_delay_ms = DefaultMaxIdentificationDelayMs);
bool build_synthetic_identification_dataset(std::vector<IdentificationStroke> &strokes);
bool format_identification_strokes_csv(std::ostream &out,
                                       const std::vector<IdentificationStroke> &strokes);
bool parse_identification_strokes_csv(std::istream &in, std::vector<IdentificationStroke> &strokes);
bool write_identification_report(std::ostream &out, const IdentificationSummary &summary,
                                 const std::vector<StrokeEvaluation> &evaluations, bool trace);
bool write_identification_comparison(std::ostream &out, bool trace);

} // namespace plcopen::tools::twin
