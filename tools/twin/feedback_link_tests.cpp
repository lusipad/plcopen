#include "feedback_link.h"
#include "mechanical_load.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <sstream>
#include <string>

namespace
{
using namespace plcopen::tools::twin;

bool check_encoder()
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    return encoder_counts(0.125, 4) == 1 && encoder_counts(-0.125, 4) == -1 &&
           encoder_counts(0.0, 4096) == 0 && encoder_counts(INT32_MIN, 1) == INT32_MIN &&
           encoder_counts(INT32_MAX, 1) == INT32_MAX && !encoder_counts(INT32_MIN - 0.5, 1) &&
           !encoder_counts(INT32_MAX + 0.5, 1) && !encoder_counts(1, 0) && !encoder_counts(1, -1) &&
           !encoder_counts(nan, 10) && !encoder_counts(1, inf) && !encoder_counts(1, nan) &&
           !encoder_counts(std::numeric_limits<double>::max(), 2);
}

bool check_delivery()
{
    Series load{};
    load.fill(1);
    FeedbackLink link;
    Feedback result{};
    if (!simulate_feedback(link, load, result) || result.confirmed_ms != 20 ||
        result.longest_gap_ms != 0 || !result.peaks || result.peaks->age_ms != 0)
        return false;
    for (int k = 0; k <= EndMs; ++k)
    {
        const auto &sample = result.received[k];
        if (!sample || sample->source_tick != k || sample->counts != 4096 ||
            result.emitted[k] != Delivery::accepted)
            return false;
    }

    link.delay_ms = 2;
    link.max_age_ms = 4;
    link.jitter_ms[60] = 2;
    link.jitter_ms[62] = -1;
    link.jitter_ms[64] = 3;
    for (int k : {63, 300, 301})
        link.drop[k] = true;
    if (!simulate_feedback(link, load, result))
        return false;
    const auto &collision = result.received[63];
    const auto &frames = result.emitted;
    if (!collision || collision->source_tick != 62 || result.received[64] ||
        frames[60] != Delivery::reordered || frames[61] != Delivery::merged ||
        frames[63] != Delivery::dropped || frames[64] != Delivery::expired ||
        frames[1999] != Delivery::outside || frames[2000] != Delivery::outside ||
        std::count(frames.begin(), frames.end(), Delivery::accepted) != 1993 ||
        result.longest_gap_ms != 3 || result.confirmed_ms != 324)
        return false;

    // All three arrive at tick 2. Age 2 is valid; a later collision picks the newest.
    link = {};
    link.max_age_ms = 2;
    link.jitter_ms[0] = 2;
    link.jitter_ms[1] = 1;
    if (!simulate_feedback(link, load, result) || frames[0] != Delivery::merged ||
        frames[1] != Delivery::merged || frames[2] != Delivery::accepted)
        return false;
    link.drop[1] = link.drop[2] = true;
    load[0] = 0.125;
    link.counts_per_rad = 4;
    if (!simulate_feedback(link, load, result) || !result.peaks || result.peaks->age_ms != 2 ||
        result.peaks->quantization_rad != 0.125 || result.peaks->observation_rad != 0.75)
        return false;

    // A late frame competes with a new one. Expiry is checked before reordering,
    // and reordering against the previous host tick before merging.
    link = {};
    link.max_age_ms = 2;
    link.jitter_ms[0] = 3;
    link.jitter_ms[1] = 2;
    if (!simulate_feedback(link, load, result) || frames[0] != Delivery::expired ||
        frames[1] != Delivery::reordered || frames[3] != Delivery::accepted)
        return false;

    link = {};
    link.drop.fill(true);
    if (!simulate_feedback(link, load, result) || result.peaks || result.confirmed_ms ||
        result.longest_gap_ms != EndMs + 1)
        return false;
    link.drop.fill(false);
    link.drop[EndMs - 21] = true;
    if (!simulate_feedback(link, load, result) || result.confirmed_ms != EndMs)
        return false;
    load[EndMs - 20] = 0;
    if (!simulate_feedback(link, load, result) || result.confirmed_ms)
        return false;
    load[EndMs - 20] = 1;
    link.drop[EndMs] = true;
    return simulate_feedback(link, load, result) && !result.confirmed_ms;
}

bool check_rejections()
{
    Series load{};
    Feedback result{};
    FeedbackLink link;
    for (int invalid : {-1, EndMs + 1})
    {
        link = {};
        link.delay_ms = invalid;
        if (simulate_feedback(link, load, result))
            return false;
        link = {};
        link.max_age_ms = invalid;
        if (simulate_feedback(link, load, result))
            return false;
    }
    link = {};
    link.delay_ms = 1;
    for (int invalid : {-2, EndMs, INT32_MAX})
    {
        link.jitter_ms[0] = invalid;
        if (simulate_feedback(link, load, result))
            return false;
    }
    link = {};
    link.counts_per_rad = 4e-309;
    load[0] = std::numeric_limits<double>::max();
    if (simulate_feedback(link, load, result))
        return false;
    link = {};
    load[0] = 0;
    link.drop.back() = true;
    load.back() = std::numeric_limits<double>::infinity();
    return !simulate_feedback(link, load, result);
}

bool check_comparison()
{
    std::ostringstream summary;
    std::ostringstream trace;
    if (!write_feedback_comparison(summary, false) || !write_feedback_comparison(trace, true))
        return false;
    // Independent reference values from the unchanged SIM-2 load trajectory.
    std::istringstream rows(summary.str());
    std::string line;
    if (!std::getline(rows, line) ||
        line != "channel,model_confirm_ms,observed_confirm_ms,max_age_ms,longest_gap_ms,"
                "max_quantization_error_rad,max_observation_error_rad,"
                "accepted,dropped,outside,expired,reordered,merged")
        return false;
    const double quantization[] = {0.000121281027452, 0.000121832001120};
    const double observation[] = {0.172133671419760, 0.057271082942154};
    for (int i = 0; i < 2; ++i)
    {
        if (!std::getline(rows, line) ||
            line.find(i == 0 ? "load_A,656,658,2,3," : "load_B,318,324,2,3,") != 0 ||
            line.find(",1993,3,2,1,1,1") == std::string::npos)
            return false;
        std::replace(line.begin(), line.end(), ',', ' ');
        std::istringstream fields(line);
        std::string channel;
        int unused = 0;
        double q = 0;
        double e = 0;
        if (!(fields >> channel >> unused >> unused >> unused >> unused >> q >> e) ||
            std::abs(q - quantization[i]) > 1e-12 || std::abs(e - observation[i]) > 1e-12 ||
            q > 0.5 / 4096 + 1e-12)
            return false;
    }
    if (std::getline(rows, line))
        return false;
    LoadComparison sim2{};
    std::ostringstream repeat;
    if (!run_load_comparison(sim2) || !write_feedback_comparison(repeat, true) ||
        repeat.str() != trace.str())
        return false;
    const Series *loads[] = {&sim2.load_a, &sim2.load_b};
    std::istringstream ticks(trace.str());
    constexpr auto header = "t_ms,load_A,load_B,emitted_status,source_tick,age_ms,"
                            "counts_A,counts_B,observed_A,observed_B";
    if (!std::getline(ticks, line) || line != header)
        return false;
    int last_out[2] = {-1, -1};
    double max_quant[2]{};
    double max_error[2]{};
    int received = 0;
    for (int k = 0; k <= EndMs; ++k)
    {
        if (!std::getline(ticks, line) || std::count(line.begin(), line.end(), ',') != 9 ||
            line.find(std::to_string(k) + ",") != 0)
            return false;
        if ((k == 0 && line != "0,0,0,accepted,,,,,,") ||
            (k == 2 && line.find(",accepted,0,2,0,0,0,0") == std::string::npos) ||
            (k == 63 && line.find(",dropped,62,1,") == std::string::npos) ||
            (k == 64 && line.find(",expired,,,,,,") == std::string::npos))
            return false;
        const bool missing = line.back() == ',';
        std::replace(line.begin(), line.end(), ',', ' ');
        std::istringstream row(line);
        int tick = 0;
        std::string status;
        double model[2]{};
        if (!(row >> tick >> model[0] >> model[1] >> status) || tick != k ||
            std::abs(model[0] - sim2.load_a[k]) > 1e-12 ||
            std::abs(model[1] - sim2.load_b[k]) > 1e-12)
            return false;
        if (missing)
        {
            last_out[0] = last_out[1] = k;
            continue;
        }
        int source = 0;
        int age = 0;
        int counts[2]{};
        double observed[2]{};
        if (!(row >> source >> age >> counts[0] >> counts[1] >> observed[0] >> observed[1]) ||
            source < 0 || source > k || age != k - source)
            return false;
        ++received;
        for (int i = 0; i < 2; ++i)
        {
            if (observed[i] != counts[i] / 4096.0)
                return false;
            if (observed[i] < 0.99 || observed[i] > 1.01)
                last_out[i] = k;
            max_quant[i] = std::max(max_quant[i], std::abs(observed[i] - (*loads[i])[source]));
            max_error[i] = std::max(max_error[i], std::abs(observed[i] - model[i]));
        }
    }
    for (int i = 0; i < 2; ++i)
        if (std::abs(max_quant[i] - quantization[i]) > 1e-12 ||
            std::abs(max_error[i] - observation[i]) > 1e-12)
            return false;
    return received == 1993 && last_out[0] + 21 == 658 && last_out[1] + 21 == 324 &&
           !std::getline(ticks, line);
}
} // namespace

int main()
{
    if (!check_encoder())
    {
        std::puts("FAIL SIM-3 encoder rounding and range");
        return 1;
    }
    if (!check_delivery() || !check_rejections())
    {
        std::puts("FAIL SIM-3 feedback delivery, timing or rejection");
        return 1;
    }
    if (!check_comparison())
    {
        std::puts("FAIL SIM-3 A/B comparison");
        return 1;
    }
    return 0;
}
