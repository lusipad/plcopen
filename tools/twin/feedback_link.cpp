#include "feedback_link.h"
#include "mechanical_load.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <ostream>

namespace plcopen::tools::twin
{

std::optional<std::int32_t> encoder_counts(double radians, double counts_per_rad)
{
    if (!std::isfinite(radians) || !std::isfinite(counts_per_rad) || counts_per_rad <= 0)
        return std::nullopt;
    const double counts = std::round(radians * counts_per_rad);
    if (!std::isfinite(counts) || counts < INT32_MIN || counts > INT32_MAX)
        return std::nullopt;
    return static_cast<std::int32_t>(counts);
}

bool simulate_feedback(const FeedbackLink &link, const Series &load, Feedback &out)
{
    if (link.delay_ms < 0 || link.delay_ms > EndMs || link.max_age_ms < 0 ||
        link.max_age_ms > EndMs)
        return false;

    // Bucket by arrival tick. Prepending in source order puts the newest frame first.
    std::array<int, EndMs + 1> head{};
    std::array<int, EndMs + 1> next{};
    std::array<std::int32_t, EndMs + 1> counts{};
    head.fill(-1);
    out = {};
    for (int k = 0; k <= EndMs; ++k)
    {
        const auto raw = encoder_counts(load[k], link.counts_per_rad);
        const auto delay = static_cast<std::int64_t>(link.delay_ms) + link.jitter_ms[k];
        if (!raw || delay < 0 || delay > EndMs)
            return false;
        counts[k] = *raw;
        const int arrival = k + static_cast<int>(delay);
        if (link.drop[k])
            out.emitted[k] = Delivery::dropped;
        else if (arrival > EndMs)
            out.emitted[k] = Delivery::outside;
        else if (delay > link.max_age_ms)
            out.emitted[k] = Delivery::expired;
        else
        {
            next[k] = head[arrival];
            head[arrival] = k;
        }
    }

    int last_source = -1;
    int gap = 0;
    int first_inside = 0;
    for (int t = 0; t <= EndMs; ++t)
    {
        auto &reading = out.received[t];
        for (int k = head[t]; k >= 0; k = next[k])
        {
            if (k <= last_source)
                out.emitted[k] = Delivery::reordered;
            else if (reading)
                out.emitted[k] = Delivery::merged;
            else
            {
                out.emitted[k] = Delivery::accepted;
                reading = Reading{k, counts[k], counts[k] / link.counts_per_rad};
            }
        }
        if (!reading)
        {
            out.longest_gap_ms = std::max(out.longest_gap_ms, ++gap);
            first_inside = t + 1;
            continue;
        }
        gap = 0;
        last_source = reading->source_tick;
        const double y = reading->angle;
        const double quantization = std::abs(y - load[last_source]);
        const double observation = std::abs(y - load[t]);
        if (!std::isfinite(quantization) || !std::isfinite(observation))
            return false;
        if (!out.peaks)
            out.peaks.emplace();
        out.peaks->age_ms = std::max(out.peaks->age_ms, t - last_source);
        out.peaks->quantization_rad = std::max(out.peaks->quantization_rad, quantization);
        out.peaks->observation_rad = std::max(out.peaks->observation_rad, observation);
        if (y < 0.99 || y > 1.01)
            first_inside = t + 1;
    }
    if (first_inside + 20 <= EndMs)
        out.confirmed_ms = first_inside + 20;
    return true;
}

namespace
{
constexpr const char *Labels[] = {"accepted", "dropped",   "outside",
                                  "expired",  "reordered", "merged"};

bool write_summary(std::ostream &out, const char *channel, const Series &load, const Feedback &data)
{
    Metrics model{};
    if (!measure(load, model))
        return false;
    out << channel << ',';
    if (model.confirmed_ms)
        out << *model.confirmed_ms;
    out << ',';
    if (data.confirmed_ms)
        out << *data.confirmed_ms;
    out << ',';
    if (data.peaks)
        out << data.peaks->age_ms;
    out << ',' << data.longest_gap_ms << ',';
    if (data.peaks)
        out << data.peaks->quantization_rad << ',' << data.peaks->observation_rad;
    else
        out << ',';
    for (std::size_t i = 0; i < std::size(Labels); ++i)
        out << ','
            << std::count(data.emitted.begin(), data.emitted.end(), static_cast<Delivery>(i));
    out << '\n';
    return out.good();
}
} // namespace

bool write_feedback_comparison(std::ostream &out, bool trace)
{
    FeedbackLink link;
    link.delay_ms = 2;
    link.max_age_ms = 4;
    link.jitter_ms[60] = 2;
    link.jitter_ms[62] = -1;
    link.jitter_ms[64] = 3;
    for (int k : {63, 300, 301})
        link.drop[k] = true;

    LoadComparison run{};
    Feedback a{};
    Feedback b{};
    if (!run_load_comparison(run) || !simulate_feedback(link, run.load_a, a) ||
        !simulate_feedback(link, run.load_b, b))
        return false;

    out << std::setprecision(15);
    if (!trace)
    {
        out << "channel,model_confirm_ms,observed_confirm_ms,max_age_ms,longest_gap_ms,"
               "max_quantization_error_rad,max_observation_error_rad";
        for (const auto *label : Labels)
            out << ',' << label;
        out << '\n';
        return write_summary(out, "load_A", run.load_a, a) &&
               write_summary(out, "load_B", run.load_b, b);
    }

    out << "t_ms,load_A,load_B,emitted_status,source_tick,age_ms,"
           "counts_A,counts_B,observed_A,observed_B\n";
    for (int t = 0; t <= EndMs; ++t)
    {
        const auto &ra = a.received[t];
        const auto &rb = b.received[t];
        out << t << ',' << run.load_a[t] << ',' << run.load_b[t] << ','
            << Labels[static_cast<std::size_t>(a.emitted[t])];
        if (ra && rb)
            out << ',' << ra->source_tick << ',' << t - ra->source_tick << ',' << ra->counts << ','
                << rb->counts << ',' << ra->angle << ',' << rb->angle;
        else
            out << ",,,,,,";
        out << '\n';
    }
    return out.good();
}

} // namespace plcopen::tools::twin
