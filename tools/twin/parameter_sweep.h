#pragma once

#include "feedback_link.h"
#include "mechanical_load.h"

#include <cstddef>
#include <cstdint>
#include <iosfwd>
#include <optional>
#include <vector>

namespace plcopen::tools::twin
{

// SIM-4 / KB-114: deterministic multi-factor uncertainty and feedback perturbation sweep.
inline constexpr std::uint64_t DefaultSweepSeed = 0x53494D34ULL;

enum class FeedbackProfile
{
    nominal,
    jittered,
    degraded
};

enum class SweepOutcome
{
    b_dominates,
    tradeoff,
    reversal,
    b_rescues,
    both_unconfirmed
};

struct Quantiles
{
    double min = 0.0;
    double median = 0.0;
    double max = 0.0;
};

struct SweepGrid
{
    std::vector<double> frequencies_hz;
    std::vector<double> dampings;
    std::vector<double> inertias;
    std::vector<double> gaps_rad;
    std::vector<FeedbackProfile> profiles;
    double stiffness = 10.0;
    double friction = 0.02;
    double counts_per_rad = 4096.0;
    int motor_delay_ms = 0;
    std::uint64_t seed = DefaultSweepSeed;
};

struct SweepCase
{
    std::size_t index = 0;
    double frequency_hz = 0.0;
    double damping = 0.0;
    double inertia = 0.0;
    double gap_rad = 0.0;
    FeedbackProfile profile = FeedbackProfile::nominal;
    Metrics load_a{};
    Metrics load_b{};
    std::optional<int> obs_confirm_a_ms;
    std::optional<int> obs_confirm_b_ms;
    int longest_gap_ms = 0;
    std::array<int, 6> delivery_counts{};
    SweepOutcome outcome = SweepOutcome::both_unconfirmed;
};

struct SweepSummary
{
    std::uint64_t seed = DefaultSweepSeed;
    std::size_t total_cases = 0;
    std::array<std::size_t, 5> outcome_counts{};
    std::size_t load_unconfirmed_a = 0;
    std::size_t load_unconfirmed_b = 0;
    std::size_t obs_unconfirmed_a = 0;
    std::size_t obs_unconfirmed_b = 0;
    std::optional<Quantiles> delta_load_ms;
    std::optional<Quantiles> delta_obs_ms;
    std::optional<Quantiles> delta_overshoot_pct;
    std::optional<SweepCase> worst_reversal;
};

std::uint64_t splitmix64(std::uint64_t state) noexcept;
const char *profile_name(FeedbackProfile profile) noexcept;
const char *outcome_name(SweepOutcome outcome) noexcept;
SweepGrid default_sweep_grid();
bool build_feedback_link(FeedbackProfile profile, std::uint64_t seed, double counts_per_rad,
                         FeedbackLink &out);
SweepOutcome classify_pair(const Metrics &load_a, const Metrics &load_b,
                           std::optional<int> obs_confirm_a_ms,
                           std::optional<int> obs_confirm_b_ms) noexcept;
std::optional<Quantiles> compute_quantiles(std::vector<double> values);
bool summarize_cases(std::uint64_t seed, const std::vector<SweepCase> &cases, SweepSummary &out);
bool run_parameter_sweep(const SweepGrid &grid, std::vector<SweepCase> &cases, SweepSummary &summary);
bool write_sweep_comparison(std::ostream &out, bool trace);

} // namespace plcopen::tools::twin
