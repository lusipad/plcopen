#pragma once

#include "servo_response.h"

namespace plcopen::tools::twin
{

// SIM-2 / KB-112: motor motion is prescribed, with no load reaction on the motor.
struct LoadModel
{
    double inertia;   // kg m^2
    double stiffness; // N m/rad
    double friction;  // N m s/rad
    double gap;       // rad, one-sided
};

struct LoadState
{
    double angle = 0.0;
    double velocity = 0.0;
};

bool step_load(LoadModel model, double motor, LoadState &state);
bool simulate_load(LoadModel model, const Series &motor, Series &load);

struct LoadComparison
{
    Series plain;
    Series shaped;
    Series motor_a;
    Series motor_b;
    Series load_a;
    Series load_b;
};

bool run_load_comparison(LoadComparison &run);
bool write_load_comparison(std::ostream &out, bool trace);

} // namespace plcopen::tools::twin
