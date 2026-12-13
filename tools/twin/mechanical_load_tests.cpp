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

bool matches(LoadState state, double angle, double velocity)
{
    return std::abs(state.angle - angle) <= 1e-12 && std::abs(state.velocity - velocity) <= 1e-10;
}

bool check_contact()
{
    // In free motion without friction, inertia cannot change the velocity.
    LoadState coasting{0, 0.25};
    if (!step_load({std::numeric_limits<double>::denorm_min(), 1, 0, 1}, 0, coasting) ||
        !matches(coasting, 0.000025, 0.25))
        return false;

    constexpr LoadModel model{1e-6, 100, 0.01, 0.00025};
    LoadState state{};
    if (!step_load(model, 0.001, state) || !matches(state, 0.00025, 2.5))
        return false;
    auto reverse = state;
    return step_load(model, 0.000375, state) && matches(state, 0.000375, 1.25) &&
           step_load(model, -0.001, reverse) && matches(reverse, 0, -2.5);
}

bool check_rejection()
{
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    constexpr double inf = std::numeric_limits<double>::infinity();
    constexpr double huge = std::numeric_limits<double>::max();
    constexpr LoadModel invalid[] = {
        {0, 1, 0, 0},   {-1, 1, 0, 0}, {nan, 1, 0, 0}, {1, 0, 0, 0},  {1, -1, 0, 0},
        {1, inf, 0, 0}, {1, 1, -1, 0}, {1, 1, nan, 0}, {1, 1, 0, -1}, {1, 1, 0, inf},
    };
    LoadState state{1, -2};
    for (const auto &model : invalid)
        if (step_load(model, 1, state) || state.angle != 1 || state.velocity != -2)
            return false;
    constexpr LoadModel valid{1, 1, 0, 0};
    if (step_load(valid, nan, state) || step_load({huge, 1, huge, 0}, 1, state) ||
        step_load({1, huge, 0, 0}, huge, state) || state.angle != 1 || state.velocity != -2)
        return false;
    LoadState bad_angle{inf, 0};
    LoadState bad_velocity{0, nan};
    return !step_load(valid, 0, bad_angle) && bad_angle.angle == inf && bad_angle.velocity == 0 &&
           !step_load(valid, 0, bad_velocity) && bad_velocity.angle == 0 &&
           std::isnan(bad_velocity.velocity);
}

double energy(LoadModel model, LoadState state)
{
    const double travel = std::max(std::abs(1.0 - state.angle) - model.gap, 0.0);
    return 0.5 *
           (model.inertia * state.velocity * state.velocity + model.stiffness * travel * travel);
}

bool check_energy()
{
    constexpr LoadModel damped{0.001, 10, 0.02, 0.002};
    constexpr LoadModel undamped{0.001, 10, 0, 0};
    LoadState a{};
    LoadState b{};
    for (int n = 1; n <= EndMs * 10; ++n)
    {
        const double before = energy(damped, a);
        if (!step_load(damped, 1.0, a) || energy(damped, a) > before + 1e-12 ||
            !step_load(undamped, 1.0, b))
            return false;
        if ((n == 10 || n == 1000 || n == 20000) &&
            std::abs(energy(undamped, b) - 5.0 / std::pow(1.0001, n)) > 1e-9)
            return false;
    }
    return true;
}

bool check_sequence()
{
    constexpr LoadModel model{0.001, 10, 0.02, 0.002};
    Series motor{};
    Series positive{};
    Series negative{};
    motor.fill(model.gap);
    if (!simulate_load(model, motor, positive) || positive != Series{})
        return false;
    motor.fill(1.0);
    if (!simulate_load(model, motor, positive) || positive[0] != 0 || positive[1] <= 0)
        return false;
    motor.fill(-1.0);
    if (!simulate_load(model, motor, negative))
        return false;
    for (int k = 0; k <= EndMs; ++k)
        if (std::abs(positive[k] + negative[k]) > 1e-10)
            return false;

    // For an undamped unit step the discrete pole is 1 / (1 - 0.01i).
    motor.fill(0);
    motor[1] = 1.0;
    const double expected = 1 - std::cos(10 * std::atan(0.01)) / std::pow(1.0001, 5);
    if (!simulate_load({0.001, 10, 0, 0}, motor, positive) || positive[1] != 0 ||
        std::abs(positive[2] - expected) > 1e-12)
        return false;
    motor.back() = std::numeric_limits<double>::quiet_NaN();
    return !simulate_load(model, motor, positive);
}

bool check_comparison()
{
    std::ostringstream summary;
    std::ostringstream trace;
    if (!write_load_comparison(summary, false) || !write_load_comparison(trace, true))
        return false;

    // Recompute all four scores from the published positions, without calling measure().
    std::istringstream samples(trace.str());
    std::string line;
    if (!std::getline(samples, line) || line != "t_ms,cmd_A,cmd_B,motor_A,motor_B,load_A,load_B")
        return false;
    int last_out[4] = {-1, -1, -1, -1};
    double peak[4] = {1, 1, 1, 1};
    for (int k = 0; k <= EndMs; ++k)
    {
        if (!std::getline(samples, line) || std::count(line.begin(), line.end(), ',') != 6)
            return false;
        std::replace(line.begin(), line.end(), ',', ' ');
        std::istringstream row(line);
        int tick = 0;
        double a = 0;
        double b = 0;
        if (!(row >> tick >> a >> b) || tick != k || (k == 60 && (a != 1 || b >= 1)))
            return false;
        for (int i = 0; i < 4; ++i)
        {
            double position = 0;
            if (!(row >> position) || !std::isfinite(position))
                return false;
            if (position < 0.99 || position > 1.01)
                last_out[i] = k;
            peak[i] = std::max(peak[i], position);
        }
    }
    if (std::getline(samples, line) || last_out[0] + 21 != 582 || last_out[1] + 21 != 113 ||
        last_out[2] == last_out[0] || last_out[3] == last_out[1])
        return false;

    std::istringstream scores(summary.str());
    if (!std::getline(scores, line) || line != "channel,confirm_ms,overshoot_pct")
        return false;
    const char *names[] = {"motor_A", "motor_B", "load_A", "load_B"};
    for (int i = 0; i < 4; ++i)
    {
        std::string name;
        std::string time;
        double overshoot = 0;
        const int expected = last_out[i] + 21;
        if (!std::getline(scores, line))
            return false;
        std::istringstream row(line);
        if (!std::getline(row, name, ',') || name != names[i] || !std::getline(row, time, ',') ||
            time != (expected <= EndMs ? std::to_string(expected) : "") || !(row >> overshoot) ||
            std::abs(overshoot - 100 * (peak[i] - 1)) > 1e-9)
            return false;
    }
    return !std::getline(scores, line);
}
} // namespace

int main()
{
    if (!check_contact())
    {
        std::puts("FAIL mechanical contact, coasting or reversal");
        return 1;
    }
    if (!check_rejection())
    {
        std::puts("FAIL invalid state or parameter accepted, or partial state update");
        return 1;
    }
    if (!check_energy() || !check_sequence())
    {
        std::puts("FAIL mechanical energy, sign symmetry or substep timing");
        return 1;
    }
    if (!check_comparison())
    {
        std::puts("FAIL command, motor and load comparison");
        return 1;
    }
    return 0;
}
