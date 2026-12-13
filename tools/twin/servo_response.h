#pragma once

#include <array>
#include <cstddef>
#include <iosfwd>
#include <optional>

namespace plcopen::tools::twin
{

// SIM-1 / KB-110: 1 ms ticks, including the initial sample at t=0.
inline constexpr int EndMs = 2000;
using Series = std::array<double, EndMs + 1>;

struct Model
{
    enum Kind
    {
        first_order,
        second_order
    } kind;
    double hz;
    double damping;
    int delay_ms;
};

bool simulate(Model model, const Series &command, Series &position);

struct Metrics
{
    std::optional<int> confirmed_ms;
    double overshoot_pct;
};

bool measure(const Series &position, Metrics &result);
// Generate the shared SIM-1/SIM-2 inputs and return the shaper tail in ticks.
std::optional<std::size_t> comparison_commands(Series &plain, Series &shaped);
bool write_comparison(std::ostream &out, bool trace);

} // namespace plcopen::tools::twin
