#include "parameter_sweep.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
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

bool check_generator()
{
    // Exact SplitMix64 reference vectors so Windows and Linux cannot diverge.
    std::uint64_t expected_seed_hash = DefaultSweepSeed + 0x9E3779B97F4A7C15ULL;
    expected_seed_hash = (expected_seed_hash ^ (expected_seed_hash >> 30)) * 0xBF58476D1CE4E5B9ULL;
    expected_seed_hash = (expected_seed_hash ^ (expected_seed_hash >> 27)) * 0x94D049BB133111EBULL;
    expected_seed_hash ^= (expected_seed_hash >> 31);
    if (splitmix64(0ULL) != 0xE220A8397B1DCDAFULL ||
        splitmix64(DefaultSweepSeed) != expected_seed_hash)
        return false;

    FeedbackLink nominal{};
    FeedbackLink jittered{};
    FeedbackLink degraded{};
    if (!build_feedback_link(FeedbackProfile::nominal, DefaultSweepSeed, 4096.0, nominal) ||
        !build_feedback_link(FeedbackProfile::jittered, DefaultSweepSeed, 4096.0, jittered) ||
        !build_feedback_link(FeedbackProfile::degraded, DefaultSweepSeed, 4096.0, degraded))
        return false;

    if (nominal.delay_ms != 0 || nominal.max_age_ms != 0)
        return false;
    for (int k = 0; k <= EndMs; ++k)
    {
        if (nominal.jitter_ms[k] != 0 || nominal.drop[k])
            return false;
        if (jittered.jitter_ms[k] < -1 || jittered.jitter_ms[k] > 2 || jittered.drop[k])
            return false;
        if (degraded.jitter_ms[k] < -1 || degraded.jitter_ms[k] > 3)
            return false;
    }
    const auto dropped_count = std::count(degraded.drop.begin(), degraded.drop.end(), true);
    const auto expired_count =
        std::count(degraded.jitter_ms.begin(), degraded.jitter_ms.end(), 3);
    if (dropped_count <= 0 || expired_count <= 0)
        return false;
    for (int j : {-1, 0, 1, 2})
        if (std::count(jittered.jitter_ms.begin(), jittered.jitter_ms.end(), j) == 0 ||
            std::count(degraded.jitter_ms.begin(), degraded.jitter_ms.end(), j) == 0)
            return false;

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    FeedbackLink bad{};
    if (build_feedback_link(FeedbackProfile::nominal, DefaultSweepSeed, 0.0, bad) ||
        build_feedback_link(FeedbackProfile::nominal, DefaultSweepSeed, -4.0, bad) ||
        build_feedback_link(FeedbackProfile::nominal, DefaultSweepSeed, nan, bad) ||
        build_feedback_link(FeedbackProfile::nominal, DefaultSweepSeed, inf, bad) ||
        build_feedback_link(static_cast<FeedbackProfile>(99), DefaultSweepSeed, 4096.0, bad))
        return false;

    // Cross-check nominal single point against SIM-2 and SIM-3.
    LoadComparison sim2{};
    Feedback obs_a{};
    Feedback obs_b{};
    if (!run_load_comparison(sim2) || !simulate_feedback(nominal, sim2.load_a, obs_a) ||
        !simulate_feedback(nominal, sim2.load_b, obs_b))
        return false;

    SweepGrid single = default_sweep_grid();
    single.frequencies_hz = {20.0};
    single.dampings = {0.05};
    single.inertias = {0.001};
    single.gaps_rad = {0.002};
    single.profiles = {FeedbackProfile::nominal};
    std::vector<SweepCase> cases;
    SweepSummary summary{};
    if (!run_parameter_sweep(single, cases, summary) || cases.size() != 1)
        return false;
    const SweepCase &c = cases[0];
    return c.load_a.confirmed_ms == 656 && c.load_b.confirmed_ms == 318 &&
           c.obs_confirm_a_ms == obs_a.confirmed_ms && c.obs_confirm_b_ms == obs_b.confirmed_ms &&
           c.delivery_counts[0] == EndMs + 1 && c.longest_gap_ms == 0;
}

bool check_classification_and_quantiles()
{
    if (classify_pair({200, 15.0}, {150, 5.0}, 200, 150) != SweepOutcome::b_dominates ||
        classify_pair({200, 15.0}, {200, 5.0}, 200, 200) != SweepOutcome::b_dominates ||
        classify_pair({200, 5.0}, {150, 5.0}, 200, 150) != SweepOutcome::b_dominates)
        return false;
    if (classify_pair({200, 15.0}, {220, 5.0}, 200, 220) != SweepOutcome::tradeoff ||
        classify_pair({200, 5.0}, {150, 10.0}, 200, 150) != SweepOutcome::tradeoff)
        return false;
    if (classify_pair({200, 5.0}, {200, 5.0}, 200, 200) != SweepOutcome::reversal ||
        classify_pair({200, 5.0}, {230, 8.0}, 200, 230) != SweepOutcome::reversal ||
        classify_pair({200, 15.0}, {std::nullopt, 2.0}, 200, std::nullopt) !=
            SweepOutcome::reversal)
        return false;
    if (classify_pair({std::nullopt, 25.0}, {180, 4.0}, std::nullopt, 180) !=
            SweepOutcome::b_rescues ||
        classify_pair({std::nullopt, 25.0}, {std::nullopt, 4.0}, std::nullopt, std::nullopt) !=
            SweepOutcome::both_unconfirmed)
        return false;

    if (compute_quantiles({}) || compute_quantiles({1.0, std::numeric_limits<double>::quiet_NaN()}))
        return false;
    const auto odd = compute_quantiles({9.0, -3.0, 5.0});
    const auto even = compute_quantiles({10.0, -2.0, 4.0, 0.0});
    if (!odd || odd->min != -3.0 || odd->median != 5.0 || odd->max != 9.0 || !even ||
        even->min != -2.0 || even->median != 2.0 || even->max != 10.0)
        return false;

    // Worst reversal tie-breaking: unconfirmed B beats finite lag, then larger delta_obs,
    // then larger delta_overshoot, then lower index.
    SweepCase r0{};
    r0.index = 0;
    r0.load_a = {200, 5.0};
    r0.load_b = {210, 8.0};
    r0.obs_confirm_a_ms = 200;
    r0.obs_confirm_b_ms = 210;
    r0.outcome = SweepOutcome::reversal;

    SweepCase r1 = r0;
    r1.index = 1;
    r1.load_b = {210, 12.0};

    SweepCase r2 = r1;
    r2.index = 2;

    SweepSummary summary{};
    if (!summarize_cases(DefaultSweepSeed, {r0, r1, r2}, summary) || !summary.worst_reversal ||
        summary.worst_reversal->index != 1)
        return false;

    SweepCase r_unconfirmed = r0;
    r_unconfirmed.index = 3;
    r_unconfirmed.obs_confirm_b_ms.reset();
    if (!summarize_cases(DefaultSweepSeed, {r0, r1, r2, r_unconfirmed}, summary) ||
        !summary.worst_reversal || summary.worst_reversal->index != 3)
        return false;

    SweepCase both_missing{};
    both_missing.index = 0;
    both_missing.load_a = {std::nullopt, 20.0};
    both_missing.load_b = {std::nullopt, 5.0};
    both_missing.outcome = SweepOutcome::both_unconfirmed;
    return summarize_cases(DefaultSweepSeed, {both_missing}, summary) && !summary.worst_reversal &&
           !summary.delta_load_ms && !summary.delta_obs_ms && summary.delta_overshoot_pct &&
           summary.delta_overshoot_pct->median == -15.0 && !summarize_cases(0, {}, summary);
}

bool check_rejections()
{
    std::vector<SweepCase> cases;
    SweepSummary summary{};
    const SweepGrid valid = default_sweep_grid();
    if (valid.frequencies_hz.size() * valid.dampings.size() * valid.inertias.size() *
            valid.gaps_rad.size() * valid.profiles.size() !=
        486)
        return false;

    SweepGrid empty = valid;
    empty.frequencies_hz.clear();
    if (run_parameter_sweep(empty, cases, summary))
        return false;

    SweepGrid bad_freq = valid;
    bad_freq.frequencies_hz.push_back(500.0);
    if (run_parameter_sweep(bad_freq, cases, summary))
        return false;

    SweepGrid bad_damping = valid;
    bad_damping.dampings.push_back(1.0);
    if (run_parameter_sweep(bad_damping, cases, summary))
        return false;

    SweepGrid bad_inertia = valid;
    bad_inertia.inertias.push_back(0.0);
    if (run_parameter_sweep(bad_inertia, cases, summary))
        return false;

    SweepGrid bad_gap = valid;
    bad_gap.gaps_rad.push_back(-0.001);
    if (run_parameter_sweep(bad_gap, cases, summary))
        return false;

    SweepGrid bad_scale = valid;
    bad_scale.counts_per_rad = 0.0;
    if (run_parameter_sweep(bad_scale, cases, summary))
        return false;

    // A stiff off-design plant (45 Hz, K=1000) must surface a real dynamic reversal/tradeoff.
    SweepGrid stiff = valid;
    stiff.stiffness = 1000.0;
    stiff.frequencies_hz = {20.0, 45.0};
    stiff.dampings = {0.20};
    stiff.inertias = {0.0005};
    stiff.gaps_rad = {0.0};
    stiff.profiles = {FeedbackProfile::nominal};
    return run_parameter_sweep(stiff, cases, summary) && cases.size() == 2 &&
           (summary.outcome_counts[1] + summary.outcome_counts[2]) >= 1;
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

double median_of(std::vector<double> values)
{
    std::sort(values.begin(), values.end());
    const std::size_t n = values.size();
    return (n % 2 == 1) ? values[n / 2] : 0.5 * (values[n / 2 - 1] + values[n / 2]);
}

bool check_full_sweep_recomputation()
{
    std::ostringstream summary_csv;
    std::ostringstream trace_csv;
    if (!write_sweep_comparison(summary_csv, false) || !write_sweep_comparison(trace_csv, true))
        return false;

    std::istringstream trace_stream(trace_csv.str());
    std::string line;
    const std::string expected_trace_header =
        "case_index,hz,damping,inertia,gap_rad,profile,load_confirm_A_ms,load_confirm_B_ms,"
        "obs_confirm_A_ms,obs_confirm_B_ms,load_overshoot_A_pct,load_overshoot_B_pct,"
        "longest_gap_ms,accepted,dropped,outside,expired,reordered,merged,outcome";
    if (!std::getline(trace_stream, line) || line != expected_trace_header)
        return false;

    std::size_t counts[5]{};
    std::size_t load_unconf_a = 0;
    std::size_t load_unconf_b = 0;
    std::size_t obs_unconf_a = 0;
    std::size_t obs_unconf_b = 0;
    std::vector<double> d_load;
    std::vector<double> d_obs;
    std::vector<double> d_over;

    struct WorstCandidate
    {
        bool valid = false;
        bool b_unconfirmed = false;
        int delta_obs = 0;
        double delta_over = 0.0;
        std::size_t index = 0;
        std::string hz;
        std::string damping;
        std::string inertia;
        std::string gap;
        std::string profile;
    } worst;

    for (std::size_t idx = 0; idx < 486; ++idx)
    {
        if (!std::getline(trace_stream, line))
            return false;
        const auto cols = split_csv(line);
        std::uint64_t row_idx = 0;
        if (cols.size() != 20 || !parse_u64(cols[0], row_idx) || row_idx != idx)
            return false;

        int la = 0;
        int lb = 0;
        int oa = 0;
        int ob = 0;
        const bool has_la = !cols[6].empty() && parse_i32(cols[6], la);
        const bool has_lb = !cols[7].empty() && parse_i32(cols[7], lb);
        const bool has_oa = !cols[8].empty() && parse_i32(cols[8], oa);
        const bool has_ob = !cols[9].empty() && parse_i32(cols[9], ob);
        if ((!cols[6].empty() && !has_la) || (!cols[7].empty() && !has_lb) ||
            (!cols[8].empty() && !has_oa) || (!cols[9].empty() && !has_ob))
            return false;

        if (!has_la)
            ++load_unconf_a;
        if (!has_lb)
            ++load_unconf_b;
        if (!has_oa)
            ++obs_unconf_a;
        if (!has_ob)
            ++obs_unconf_b;
        if (has_la && has_lb)
            d_load.push_back(static_cast<double>(lb - la));
        if (has_oa && has_ob)
            d_obs.push_back(static_cast<double>(ob - oa));

        double over_a = 0.0;
        double over_b = 0.0;
        if (!parse_f64(cols[10], over_a) || !parse_f64(cols[11], over_b))
            return false;
        const double delta_over = over_b - over_a;
        d_over.push_back(delta_over);

        int total_frames = 0;
        for (int f = 13; f < 19; ++f)
        {
            int count = 0;
            if (!parse_i32(cols[f], count))
                return false;
            total_frames += count;
        }
        if (total_frames != EndMs + 1)
            return false;

        const std::string &tag = cols[19];
        if (tag == "b_dominates")
            ++counts[0];
        else if (tag == "tradeoff")
            ++counts[1];
        else if (tag == "reversal")
        {
            ++counts[2];
            const bool b_unconf = !has_ob;
            const int delta_obs = (has_oa && has_ob) ? (ob - oa) : 0;
            const bool better =
                !worst.valid || (b_unconf && !worst.b_unconfirmed) ||
                (b_unconf == worst.b_unconfirmed &&
                 ((!b_unconf && delta_obs > worst.delta_obs) ||
                  ((b_unconf || delta_obs == worst.delta_obs) && delta_over > worst.delta_over)));
            if (better)
            {
                worst = {true,    b_unconf, delta_obs, delta_over, idx,
                         cols[1], cols[2],  cols[3],   cols[4],    cols[5]};
            }
        }
        else if (tag == "b_rescues")
            ++counts[3];
        else if (tag == "both_unconfirmed")
            ++counts[4];
        else
            return false;
    }
    if (std::getline(trace_stream, line))
        return false;
    if (counts[0] + counts[1] + counts[2] + counts[3] + counts[4] != 486 || counts[0] == 0)
        return false;

    std::istringstream sum_stream(summary_csv.str());
    const std::string expected_sum_header =
        "seed,total_cases,b_dominates,tradeoff,reversal,b_rescues,both_unconfirmed,"
        "load_unconfirmed_A,load_unconfirmed_B,obs_unconfirmed_A,obs_unconfirmed_B,"
        "delta_load_ms_min,delta_load_ms_median,delta_load_ms_max,"
        "delta_obs_ms_min,delta_obs_ms_median,delta_obs_ms_max,"
        "delta_overshoot_pct_min,delta_overshoot_pct_median,delta_overshoot_pct_max,"
        "worst_reversal_index,worst_reversal_hz,worst_reversal_damping,"
        "worst_reversal_inertia,worst_reversal_gap_rad,worst_reversal_profile,"
        "worst_reversal_delta_obs_ms,worst_reversal_delta_overshoot_pct";
    if (!std::getline(sum_stream, line) || line != expected_sum_header ||
        !std::getline(sum_stream, line))
        return false;
    const auto sum = split_csv(line);
    if (sum.size() != 28 || std::getline(sum_stream, line))
        return false;

    const std::uint64_t expected_ints[11] = {
        DefaultSweepSeed, 486,          counts[0],        counts[1],        counts[2], counts[3],
        counts[4],        load_unconf_a, load_unconf_b, obs_unconf_a, obs_unconf_b};
    for (int i = 0; i < 11; ++i)
    {
        std::uint64_t val = 0;
        if (!parse_u64(sum[i], val) || val != expected_ints[i])
            return false;
    }

    auto check_q = [&](std::size_t col, const std::vector<double> &vals) {
        if (vals.empty())
            return sum[col].empty() && sum[col + 1].empty() && sum[col + 2].empty();
        double v_min = 0.0;
        double v_med = 0.0;
        double v_max = 0.0;
        if (!parse_f64(sum[col], v_min) || !parse_f64(sum[col + 1], v_med) ||
            !parse_f64(sum[col + 2], v_max))
            return false;
        const auto [mn, mx] = std::minmax_element(vals.begin(), vals.end());
        return std::abs(v_min - *mn) <= 1e-9 && std::abs(v_med - median_of(vals)) <= 1e-9 &&
               std::abs(v_max - *mx) <= 1e-9;
    };
    if (!check_q(11, d_load) || !check_q(14, d_obs) || !check_q(17, d_over))
        return false;

    if (!worst.valid)
        return sum[20].empty();
    std::uint64_t worst_idx = 0;
    if (!parse_u64(sum[20], worst_idx) || worst_idx != worst.index || sum[21] != worst.hz ||
        sum[22] != worst.damping || sum[23] != worst.inertia || sum[24] != worst.gap ||
        sum[25] != worst.profile)
        return false;
    int worst_dt = 0;
    if (worst.b_unconfirmed ? !sum[26].empty()
                            : (!parse_i32(sum[26], worst_dt) || worst_dt != worst.delta_obs))
        return false;
    double worst_dos = 0.0;
    return parse_f64(sum[27], worst_dos) && std::abs(worst_dos - worst.delta_over) <= 1e-9;
}

} // namespace

int main()
{
    if (!check_generator())
    {
        std::puts("FAIL SIM-4 deterministic perturbation generator or nominal single-point check");
        return 1;
    }
    if (!check_classification_and_quantiles() || !check_rejections())
    {
        std::puts("FAIL SIM-4 pairwise classification, quantiles or grid rejection");
        return 1;
    }
    if (!check_full_sweep_recomputation())
    {
        std::puts("FAIL SIM-4 486-case sweep or independent CSV recomputation");
        return 1;
    }
    return 0;
}
