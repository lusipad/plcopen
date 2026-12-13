#include "servo_response.h"

#include "otg/time_optimal.h"
#include "stream/input_shaper.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <ostream>

namespace plcopen::tools::twin
{

bool simulate(Model model, const Series &command, Series &position)
{
    if (model.delay_ms < 0 || model.delay_ms > EndMs)
        return false;
    for (double value : command)
        if (!std::isfinite(value))
            return false;

    // State transition for (position relative to held input, velocity).
    // The first-order model retains 80% of the previous position error.
    double xx = 0.8;
    double xv = 0.0;
    double vx = 0.0;
    double vv = 0.0;
    if (model.kind == Model::second_order)
    {
        if (!std::isfinite(model.hz) || model.hz <= 0 || model.hz >= 500 ||
            !std::isfinite(model.damping) || model.damping < 0 || model.damping >= 1)
            return false;
        constexpr double dt = 0.001;
        const double w = 2.0 * std::acos(-1.0) * model.hz;
        const double a = model.damping * w;
        const double b = w * std::sqrt(1.0 - model.damping * model.damping);
        const double decay = std::exp(-a * dt);
        const double c = decay * std::cos(b * dt);
        xv = decay * (b == 0.0 ? dt : std::sin(b * dt) / b);
        xx = c + a * xv;
        vx = -w * w * xv;
        vv = c - a * xv;
    }

    double velocity = 0.0;
    position[0] = 0.0;
    for (int k = 0; k < EndMs; ++k)
    {
        const double u = k < model.delay_ms ? 0.0 : command[k - model.delay_ms];
        const double x = position[k] - u;
        position[k + 1] = u + xx * x + xv * velocity;
        velocity = vx * x + vv * velocity;
        if (!std::isfinite(position[k + 1]) || !std::isfinite(velocity))
            return false;
    }
    return true;
}

bool measure(const Series &position, Metrics &result)
{
    // Retrospective settling for a normalized 0 -> 1 move, including later excursions.
    int first_inside = 0;
    double peak = 1.0;
    for (int k = 0; k <= EndMs; ++k)
    {
        const double y = position[k];
        if (!std::isfinite(y))
            return false;
        if (y < 0.99 || y > 1.01)
            first_inside = k + 1;
        peak = std::max(peak, y);
    }
    constexpr int hold_ms = 20;
    result.confirmed_ms.reset();
    if (first_inside + hold_ms <= EndMs)
        result.confirmed_ms = first_inside + hold_ms;
    result.overshoot_pct = 100.0 * (peak - 1.0);
    return std::isfinite(result.overshoot_pct);
}

std::optional<std::size_t> comparison_commands(Series &plain, Series &shaped)
{
    using namespace plcopen::core;
    constexpr int move_ms = 60;
    const auto plan =
        otg::solve_fixed_time({0, 0, 0}, {1, 0, 0}, {0.04, 0.002, 0.002, 0.0004}, move_ms);
    if (!plan)
        return std::nullopt;

    stream::InputShaperConfig config{};
    config.mode_count = 1;
    config.mode[0] = {stream::InputShaperType::zvd, 20.0 / 1000, 0.05};
    stream::InputShaper1D shaper;
    if (shaper.configure(config) != rt::ErrorCode::ok || shaper.prime(0.0) != rt::ErrorCode::ok)
        return std::nullopt;

    for (int k = 0; k <= EndMs; ++k)
    {
        const auto tick = rt::CycleTick::from_cycles(std::min(k, move_ms));
        const auto input = otg::sample(plan.value(), tick);
        otg::State1D output{};
        if (shaper.step(input, output) != rt::ErrorCode::ok)
            return std::nullopt;
        plain[k] = input.position;
        shaped[k] = output.position;
    }
    return shaper.settling_cycles();
}

bool write_comparison(std::ostream &out, bool trace)
{
    Series plain{};
    Series shaped{};
    const auto tail = comparison_commands(plain, shaped);
    if (!tail)
        return false;

    out << std::setprecision(15) << "model,hz,damping,delay_ms,";
    out << (trace ? "t_ms,cmd_A,cmd_B,position_A,position_B\n"
                  : "shaper_tail_ms,A_confirm_ms,B_confirm_ms,B_minus_A_ms,"
                    "A_overshoot_pct,B_overshoot_pct\n");

    const auto run = [&](Model model)
    {
        Series a{};
        Series b{};
        Metrics ma{};
        Metrics mb{};
        if (!simulate(model, plain, a) || !simulate(model, shaped, b) || !measure(a, ma) ||
            !measure(b, mb))
            return false;

        const auto prefix = [&]()
        {
            out << (model.kind == Model::first_order ? "first_order" : "second_order") << ','
                << model.hz << ',' << model.damping << ',' << model.delay_ms << ',';
        };
        if (trace)
        {
            for (int k = 0; k <= EndMs; ++k)
            {
                prefix();
                out << k << ',' << plain[k] << ',' << shaped[k] << ',' << a[k] << ',' << b[k]
                    << '\n';
            }
        }
        else
        {
            prefix();
            out << *tail << ',';
            if (ma.confirmed_ms)
                out << *ma.confirmed_ms;
            out << ',';
            if (mb.confirmed_ms)
                out << *mb.confirmed_ms;
            out << ',';
            if (ma.confirmed_ms && mb.confirmed_ms)
                out << *mb.confirmed_ms - *ma.confirmed_ms;
            out << ',' << ma.overshoot_pct << ',' << mb.overshoot_pct << '\n';
        }
        return out.good();
    };

    if (!run({Model::first_order, 0, 0, 0}))
        return false;
    for (int hz = 10; hz <= 60; hz += 5)
        for (double damping : {0.05, 0.20})
            for (int delay : {0, 2})
                if (!run({Model::second_order, static_cast<double>(hz), damping, delay}))
                    return false;
    return true;
}

} // namespace plcopen::tools::twin
