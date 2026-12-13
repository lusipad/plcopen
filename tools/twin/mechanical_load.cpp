#include "mechanical_load.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <ostream>

namespace plcopen::tools::twin
{

bool step_load(LoadModel model, double motor, LoadState &state)
{
    if (!std::isfinite(model.inertia) || model.inertia <= 0 || !std::isfinite(model.stiffness) ||
        model.stiffness <= 0 || !std::isfinite(model.friction) || model.friction < 0 ||
        !std::isfinite(model.gap) || model.gap < 0 || !std::isfinite(motor) ||
        !std::isfinite(state.angle) || !std::isfinite(state.velocity))
        return false;

    // Implicit Euler: select contact at the free end position, then solve
    // the active linear spring branch at the end of this 0.1 ms substep.
    constexpr double h = 0.0001;
    const double mass = model.inertia + h * model.friction;
    const double denominator = mass + h * h * model.stiffness;
    if (!std::isfinite(denominator))
        return false;
    // Form the bounded decay factor first so J * v cannot underflow during free motion.
    const double free_velocity = (model.inertia / mass) * state.velocity;
    const double gap_error = motor - (state.angle + h * free_velocity);
    if (!std::isfinite(gap_error))
        return false;
    const double contact = gap_error - std::clamp(gap_error, -model.gap, model.gap);
    const double velocity = free_velocity + h * model.stiffness * contact / denominator;
    const double angle = state.angle + h * velocity;
    if (!std::isfinite(velocity) || !std::isfinite(angle))
        return false;
    state = {angle, velocity};
    return true;
}

bool simulate_load(LoadModel model, const Series &motor, Series &load)
{
    if (!std::isfinite(motor.back()))
        return false;
    LoadState state{};
    load[0] = 0.0;
    for (int k = 0; k < EndMs; ++k)
    {
        for (int sub = 0; sub < 10; ++sub)
            if (!step_load(model, motor[k], state))
                return false;
        load[k + 1] = state.angle;
    }
    return true;
}

bool run_load_comparison(LoadComparison &run)
{
    constexpr Model motor{Model::second_order, 20, 0.05, 0};
    constexpr LoadModel load{0.001, 10, 0.02, 0.002};
    return comparison_commands(run.plain, run.shaped) && simulate(motor, run.plain, run.motor_a) &&
           simulate(motor, run.shaped, run.motor_b) &&
           simulate_load(load, run.motor_a, run.load_a) &&
           simulate_load(load, run.motor_b, run.load_b);
}

bool write_load_comparison(std::ostream &out, bool trace)
{
    LoadComparison run{};
    if (!run_load_comparison(run))
        return false;
    const auto &[plain, shaped, motor_a, motor_b, load_a, load_b] = run;
    out << std::setprecision(15);
    if (trace)
    {
        out << "t_ms,cmd_A,cmd_B,motor_A,motor_B,load_A,load_B\n";
        for (int k = 0; k <= EndMs; ++k)
            out << k << ',' << plain[k] << ',' << shaped[k] << ',' << motor_a[k] << ','
                << motor_b[k] << ',' << load_a[k] << ',' << load_b[k] << '\n';
    }
    else
    {
        const char *names[] = {"motor_A", "motor_B", "load_A", "load_B"};
        const Series *positions[] = {&motor_a, &motor_b, &load_a, &load_b};
        Metrics scores[4]{};
        for (int i = 0; i < 4; ++i)
            if (!measure(*positions[i], scores[i]))
                return false;
        out << "channel,confirm_ms,overshoot_pct\n";
        for (int i = 0; i < 4; ++i)
        {
            const Metrics &score = scores[i];
            out << names[i] << ',';
            if (score.confirmed_ms)
                out << *score.confirmed_ms;
            out << ',' << score.overshoot_pct << '\n';
        }
    }
    return out.good();
}

} // namespace plcopen::tools::twin
