#include "parameter_sweep.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <ostream>

namespace plcopen::tools::twin
{

std::uint64_t splitmix64(std::uint64_t state) noexcept
{
    state += 0x9E3779B97F4A7C15ULL;
    state = (state ^ (state >> 30)) * 0xBF58476D1CE4E5B9ULL;
    state = (state ^ (state >> 27)) * 0x94D049BB133111EBULL;
    return state ^ (state >> 31);
}

const char *profile_name(FeedbackProfile profile) noexcept
{
    switch (profile)
    {
    case FeedbackProfile::nominal:
        return "nominal";
    case FeedbackProfile::jittered:
        return "jittered";
    case FeedbackProfile::degraded:
        return "degraded";
    }
    return nullptr;
}

const char *outcome_name(SweepOutcome outcome) noexcept
{
    switch (outcome)
    {
    case SweepOutcome::b_dominates:
        return "b_dominates";
    case SweepOutcome::tradeoff:
        return "tradeoff";
    case SweepOutcome::reversal:
        return "reversal";
    case SweepOutcome::b_rescues:
        return "b_rescues";
    case SweepOutcome::both_unconfirmed:
        return "both_unconfirmed";
    }
    return nullptr;
}

SweepGrid default_sweep_grid()
{
    SweepGrid grid{};
    grid.frequencies_hz = {14.0, 17.0, 20.0, 23.0, 26.0, 30.0};
    grid.dampings = {0.03, 0.05, 0.12};
    grid.inertias = {0.0007, 0.0010, 0.0015};
    grid.gaps_rad = {0.0, 0.002, 0.005};
    grid.profiles = {FeedbackProfile::nominal, FeedbackProfile::jittered,
                     FeedbackProfile::degraded};
    return grid;
}

bool build_feedback_link(FeedbackProfile profile, std::uint64_t seed, double counts_per_rad,
                         FeedbackLink &out)
{
    if (!std::isfinite(counts_per_rad) || counts_per_rad <= 0.0)
        return false;
    out = {};
    out.counts_per_rad = counts_per_rad;
    switch (profile)
    {
    case FeedbackProfile::nominal:
        out.delay_ms = 0;
        out.max_age_ms = 0;
        return true;
    case FeedbackProfile::jittered:
        out.delay_ms = 2;
        out.max_age_ms = 4;
        for (int k = 0; k <= EndMs; ++k)
        {
            const std::uint64_t h =
                splitmix64(seed ^ (0x100000ULL + static_cast<std::uint64_t>(k)));
            const std::uint64_t slot = h % 100ULL;
            if (slot == 0ULL)
                out.jitter_ms[k] = -1;
            else if (slot <= 2ULL)
                out.jitter_ms[k] = 1;
            else if (slot == 3ULL)
                out.jitter_ms[k] = 2;
            else
                out.jitter_ms[k] = 0;
        }
        return true;
    case FeedbackProfile::degraded:
        out.delay_ms = 2;
        out.max_age_ms = 4;
        for (int k = 0; k <= EndMs; ++k)
        {
            const std::uint64_t h =
                splitmix64(seed ^ (0x200000ULL + static_cast<std::uint64_t>(k)));
            const std::uint64_t slot = h % 100ULL;
            if (slot < 2ULL)
                out.jitter_ms[k] = -1;
            else if (slot < 4ULL)
                out.jitter_ms[k] = 1;
            else if (slot < 6ULL)
                out.jitter_ms[k] = 2;
            else if (slot < 8ULL)
                out.jitter_ms[k] = 3;
            else
                out.jitter_ms[k] = 0;
            out.drop[k] = ((h >> 16) % 50ULL) == 0ULL;
        }
        return true;
    }
    return false;
}

SweepOutcome classify_pair(const Metrics &load_a, const Metrics &load_b,
                           std::optional<int> obs_confirm_a_ms,
                           std::optional<int> obs_confirm_b_ms) noexcept
{
    if (!obs_confirm_a_ms && !obs_confirm_b_ms)
        return SweepOutcome::both_unconfirmed;
    if (!obs_confirm_a_ms && obs_confirm_b_ms)
        return SweepOutcome::b_rescues;
    if (obs_confirm_a_ms && !obs_confirm_b_ms)
        return SweepOutcome::reversal;

    const int dt = *obs_confirm_b_ms - *obs_confirm_a_ms;
    const double dos = load_b.overshoot_pct - load_a.overshoot_pct;
    if (dt <= 0 && dos <= 0.0 && (dt < 0 || dos < 0.0))
        return SweepOutcome::b_dominates;
    if (dt >= 0 && dos >= 0.0)
        return SweepOutcome::reversal;
    return SweepOutcome::tradeoff;
}

std::optional<Quantiles> compute_quantiles(std::vector<double> values)
{
    if (values.empty())
        return std::nullopt;
    for (double value : values)
        if (!std::isfinite(value))
            return std::nullopt;
    std::sort(values.begin(), values.end());
    const std::size_t n = values.size();
    const double median =
        (n % 2 == 1) ? values[n / 2] : 0.5 * (values[n / 2 - 1] + values[n / 2]);
    if (!std::isfinite(median))
        return std::nullopt;
    return Quantiles{values.front(), median, values.back()};
}

namespace
{
bool is_worse_reversal(const SweepCase &candidate, const SweepCase &current) noexcept
{
    const bool cand_unconfirmed = !candidate.obs_confirm_b_ms.has_value();
    const bool curr_unconfirmed = !current.obs_confirm_b_ms.has_value();
    if (cand_unconfirmed != curr_unconfirmed)
        return cand_unconfirmed;
    if (!cand_unconfirmed && candidate.obs_confirm_a_ms && current.obs_confirm_a_ms)
    {
        const int cand_dt = *candidate.obs_confirm_b_ms - *candidate.obs_confirm_a_ms;
        const int curr_dt = *current.obs_confirm_b_ms - *current.obs_confirm_a_ms;
        if (cand_dt != curr_dt)
            return cand_dt > curr_dt;
    }
    const double cand_dos = candidate.load_b.overshoot_pct - candidate.load_a.overshoot_pct;
    const double curr_dos = current.load_b.overshoot_pct - current.load_a.overshoot_pct;
    if (cand_dos != curr_dos)
        return cand_dos > curr_dos;
    return candidate.index < current.index;
}

void write_optional_int(std::ostream &out, std::optional<int> value)
{
    if (value)
        out << *value;
}

void write_optional_quantiles(std::ostream &out, const std::optional<Quantiles> &q)
{
    if (q)
        out << q->min << ',' << q->median << ',' << q->max;
    else
        out << ",,";
}
} // namespace

bool summarize_cases(std::uint64_t seed, const std::vector<SweepCase> &cases, SweepSummary &out)
{
    if (cases.empty())
        return false;

    out = {};
    out.seed = seed;
    out.total_cases = cases.size();

    std::vector<double> delta_load;
    std::vector<double> delta_obs;
    std::vector<double> delta_overshoot;
    delta_load.reserve(cases.size());
    delta_obs.reserve(cases.size());
    delta_overshoot.reserve(cases.size());

    for (const SweepCase &item : cases)
    {
        const std::size_t bucket = static_cast<std::size_t>(item.outcome);
        if (bucket >= out.outcome_counts.size() || !std::isfinite(item.load_a.overshoot_pct) ||
            !std::isfinite(item.load_b.overshoot_pct))
            return false;
        const double dos = item.load_b.overshoot_pct - item.load_a.overshoot_pct;
        if (!std::isfinite(dos))
            return false;

        ++out.outcome_counts[bucket];
        delta_overshoot.push_back(dos);

        if (!item.load_a.confirmed_ms)
            ++out.load_unconfirmed_a;
        if (!item.load_b.confirmed_ms)
            ++out.load_unconfirmed_b;
        if (item.load_a.confirmed_ms && item.load_b.confirmed_ms)
            delta_load.push_back(
                static_cast<double>(*item.load_b.confirmed_ms - *item.load_a.confirmed_ms));

        if (!item.obs_confirm_a_ms)
            ++out.obs_unconfirmed_a;
        if (!item.obs_confirm_b_ms)
            ++out.obs_unconfirmed_b;
        if (item.obs_confirm_a_ms && item.obs_confirm_b_ms)
            delta_obs.push_back(
                static_cast<double>(*item.obs_confirm_b_ms - *item.obs_confirm_a_ms));

        if (item.outcome == SweepOutcome::reversal &&
            (!out.worst_reversal || is_worse_reversal(item, *out.worst_reversal)))
        {
            out.worst_reversal = item;
        }
    }

    if (!delta_load.empty())
    {
        out.delta_load_ms = compute_quantiles(std::move(delta_load));
        if (!out.delta_load_ms)
            return false;
    }
    if (!delta_obs.empty())
    {
        out.delta_obs_ms = compute_quantiles(std::move(delta_obs));
        if (!out.delta_obs_ms)
            return false;
    }
    out.delta_overshoot_pct = compute_quantiles(std::move(delta_overshoot));
    return out.delta_overshoot_pct.has_value();
}

bool run_parameter_sweep(const SweepGrid &grid, std::vector<SweepCase> &cases, SweepSummary &summary)
{
    cases.clear();
    if (grid.frequencies_hz.empty() || grid.dampings.empty() || grid.inertias.empty() ||
        grid.gaps_rad.empty() || grid.profiles.empty())
        return false;

    std::vector<FeedbackLink> links(grid.profiles.size());
    for (std::size_t p = 0; p < grid.profiles.size(); ++p)
    {
        if (!profile_name(grid.profiles[p]) ||
            !build_feedback_link(grid.profiles[p], grid.seed, grid.counts_per_rad, links[p]))
            return false;
    }

    Series plain{};
    Series shaped{};
    if (!comparison_commands(plain, shaped))
        return false;

    const std::size_t expected_total = grid.frequencies_hz.size() * grid.dampings.size() *
                                       grid.inertias.size() * grid.gaps_rad.size() *
                                       grid.profiles.size();
    cases.reserve(expected_total);

    Series motor_a{};
    Series motor_b{};
    Series load_a{};
    Series load_b{};
    Feedback fb_a{};
    Feedback fb_b{};
    std::size_t next_index = 0;

    for (double hz : grid.frequencies_hz)
    {
        for (double damping : grid.dampings)
        {
            const Model motor{Model::second_order, hz, damping, grid.motor_delay_ms};
            if (!simulate(motor, plain, motor_a) || !simulate(motor, shaped, motor_b))
            {
                cases.clear();
                return false;
            }
            for (double inertia : grid.inertias)
            {
                for (double gap : grid.gaps_rad)
                {
                    const LoadModel load_model{inertia, grid.stiffness, grid.friction, gap};
                    Metrics metrics_a{};
                    Metrics metrics_b{};
                    if (!simulate_load(load_model, motor_a, load_a) ||
                        !simulate_load(load_model, motor_b, load_b) ||
                        !measure(load_a, metrics_a) || !measure(load_b, metrics_b))
                    {
                        cases.clear();
                        return false;
                    }
                    for (std::size_t p = 0; p < grid.profiles.size(); ++p)
                    {
                        if (!simulate_feedback(links[p], load_a, fb_a) ||
                            !simulate_feedback(links[p], load_b, fb_b))
                        {
                            cases.clear();
                            return false;
                        }
                        SweepCase row{};
                        row.index = next_index++;
                        row.frequency_hz = hz;
                        row.damping = damping;
                        row.inertia = inertia;
                        row.gap_rad = gap;
                        row.profile = grid.profiles[p];
                        row.load_a = metrics_a;
                        row.load_b = metrics_b;
                        row.obs_confirm_a_ms = fb_a.confirmed_ms;
                        row.obs_confirm_b_ms = fb_b.confirmed_ms;
                        row.longest_gap_ms = fb_a.longest_gap_ms;
                        for (std::size_t d = 0; d < row.delivery_counts.size(); ++d)
                        {
                            row.delivery_counts[d] = static_cast<int>(std::count(
                                fb_a.emitted.begin(), fb_a.emitted.end(), static_cast<Delivery>(d)));
                        }
                        row.outcome = classify_pair(row.load_a, row.load_b, row.obs_confirm_a_ms,
                                                    row.obs_confirm_b_ms);
                        cases.push_back(row);
                    }
                }
            }
        }
    }

    if (!summarize_cases(grid.seed, cases, summary))
    {
        cases.clear();
        return false;
    }
    return true;
}

bool write_sweep_comparison(std::ostream &out, bool trace)
{
    std::vector<SweepCase> cases;
    SweepSummary summary{};
    if (!run_parameter_sweep(default_sweep_grid(), cases, summary))
        return false;

    out << std::setprecision(15);
    if (trace)
    {
        out << "case_index,hz,damping,inertia,gap_rad,profile,load_confirm_A_ms,load_confirm_B_ms,"
               "obs_confirm_A_ms,obs_confirm_B_ms,load_overshoot_A_pct,load_overshoot_B_pct,"
               "longest_gap_ms,accepted,dropped,outside,expired,reordered,merged,outcome\n";
        for (const SweepCase &row : cases)
        {
            const char *prof = profile_name(row.profile);
            const char *tag = outcome_name(row.outcome);
            if (!prof || !tag)
                return false;
            out << row.index << ',' << row.frequency_hz << ',' << row.damping << ',' << row.inertia
                << ',' << row.gap_rad << ',' << prof << ',';
            write_optional_int(out, row.load_a.confirmed_ms);
            out << ',';
            write_optional_int(out, row.load_b.confirmed_ms);
            out << ',';
            write_optional_int(out, row.obs_confirm_a_ms);
            out << ',';
            write_optional_int(out, row.obs_confirm_b_ms);
            out << ',' << row.load_a.overshoot_pct << ',' << row.load_b.overshoot_pct << ','
                << row.longest_gap_ms;
            for (int count : row.delivery_counts)
                out << ',' << count;
            out << ',' << tag << '\n';
        }
        return out.good();
    }

    out << "seed,total_cases,b_dominates,tradeoff,reversal,b_rescues,both_unconfirmed,"
           "load_unconfirmed_A,load_unconfirmed_B,obs_unconfirmed_A,obs_unconfirmed_B,"
           "delta_load_ms_min,delta_load_ms_median,delta_load_ms_max,"
           "delta_obs_ms_min,delta_obs_ms_median,delta_obs_ms_max,"
           "delta_overshoot_pct_min,delta_overshoot_pct_median,delta_overshoot_pct_max,"
           "worst_reversal_index,worst_reversal_hz,worst_reversal_damping,"
           "worst_reversal_inertia,worst_reversal_gap_rad,worst_reversal_profile,"
           "worst_reversal_delta_obs_ms,worst_reversal_delta_overshoot_pct\n";
    out << summary.seed << ',' << summary.total_cases;
    for (std::size_t count : summary.outcome_counts)
        out << ',' << count;
    out << ',' << summary.load_unconfirmed_a << ',' << summary.load_unconfirmed_b << ','
        << summary.obs_unconfirmed_a << ',' << summary.obs_unconfirmed_b << ',';
    write_optional_quantiles(out, summary.delta_load_ms);
    out << ',';
    write_optional_quantiles(out, summary.delta_obs_ms);
    out << ',';
    write_optional_quantiles(out, summary.delta_overshoot_pct);
    if (summary.worst_reversal)
    {
        const SweepCase &worst = *summary.worst_reversal;
        const char *prof = profile_name(worst.profile);
        if (!prof)
            return false;
        out << ',' << worst.index << ',' << worst.frequency_hz << ',' << worst.damping << ','
            << worst.inertia << ',' << worst.gap_rad << ',' << prof << ',';
        if (worst.obs_confirm_a_ms && worst.obs_confirm_b_ms)
            out << (*worst.obs_confirm_b_ms - *worst.obs_confirm_a_ms);
        out << ',' << (worst.load_b.overshoot_pct - worst.load_a.overshoot_pct);
    }
    else
    {
        out << ",,,,,,,,";
    }
    out << '\n';
    return out.good();
}

} // namespace plcopen::tools::twin
