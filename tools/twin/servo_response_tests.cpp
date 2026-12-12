#include "servo_response.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <sstream>
#include <string>

using namespace plcopen::tools::twin;

int check_response()
{
    Series command{};
    Series position{};
    command.fill(1.0);
    if (!simulate({Model::first_order, 0, 0, 2}, command, position) || position[0] != 0 ||
        position[1] != 0 || position[2] != 0 || std::abs(position[3] - 0.2) > 1e-12 ||
        std::abs(position[4] - 0.36) > 1e-12)
    {
        std::puts("FAIL first-order step with two ticks of extra delay");
        return 1;
    }
    // Unit step with damped phase pi/2 per tick.
    const double root2 = std::sqrt(2.0);
    if (!simulate({Model::second_order, 250 * root2, 1 / root2, 0}, command, position) ||
        std::abs(position[1] - 0.7921204236492381) > 1e-12 ||
        std::abs(position[2] - 1.0432139182637723) > 1e-12)
    {
        std::puts("FAIL second-order analytical step response");
        return 1;
    }

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    const Model invalid[] = {
        {Model::first_order, 0, 0, -1},   {Model::second_order, 20, 0, 2001},
        {Model::second_order, 0, 0, 0},   {Model::second_order, 500, 0, 0},
        {Model::second_order, nan, 0, 0}, {Model::second_order, 20, inf, 0},
        {Model::second_order, 20, -1, 0}, {Model::second_order, 20, 1, 0},
    };
    for (const auto &model : invalid)
        if (simulate(model, command, position))
        {
            std::puts("FAIL invalid configuration accepted");
            return 1;
        }
    if (!simulate({Model::second_order, 20, 0, 2000}, command, position) || position.back() != 0.0)
    {
        std::puts("FAIL maximum delay");
        return 1;
    }
    command.back() = nan;
    if (simulate({Model::first_order, 0, 0, 0}, command, position))
    {
        std::puts("FAIL non-finite command accepted");
        return 1;
    }
    command.fill(std::numeric_limits<double>::max());
    if (simulate({Model::second_order, 250, 0, 0}, command, position))
    {
        std::puts("FAIL non-finite response accepted");
        return 1;
    }
    return 0;
}

int check_metrics()
{
    Series command{};
    Series position{};
    command.fill(1.0);
    Metrics m{};
    if (!simulate({Model::first_order, 0, 0, 2}, command, position) || !measure(position, m) ||
        m.confirmed_ms != 43 || m.overshoot_pct != 0.0)
    {
        std::puts("FAIL first-order settling time");
        return 1;
    }

    position.fill(0.99);
    position.back() = 1.01;
    if (!measure(position, m) || m.confirmed_ms != 20)
    {
        std::puts("FAIL inclusive band boundaries");
        return 1;
    }
    position[EndMs - 21] = 1.125;
    if (!measure(position, m) || m.confirmed_ms != EndMs || m.overshoot_pct != 12.5)
    {
        std::puts("FAIL final 21 samples after overshoot");
        return 1;
    }
    position[EndMs - 20] = 0.98;
    if (!measure(position, m) || m.confirmed_ms || m.overshoot_pct != 12.5)
    {
        std::puts("FAIL 20 samples do not span 20 ms");
        return 1;
    }
    position[0] = std::numeric_limits<double>::quiet_NaN();
    if (measure(position, m))
    {
        std::puts("FAIL non-finite sample accepted");
        return 1;
    }
    return 0;
}

int check_comparison()
{
    std::ostringstream output;
    if (!write_comparison(output, false))
    {
        std::puts("FAIL cannot generate comparison");
        return 1;
    }
    const std::string csv = output.str();
    if (std::count(csv.begin(), csv.end(), '\n') != 46 ||
        csv.find("first_order,0,0,0,52,83,126,43,") == std::string::npos ||
        csv.find("second_order,20,0.05,0,52,582,113,-469,") == std::string::npos ||
        csv.find("second_order,40,0.05,0,52,153,178,25,") == std::string::npos ||
        csv.find("second_order,40,0.05,2,52,155,180,25,") == std::string::npos)
    {
        std::puts("FAIL 45 cases, settling order or delay");
        return 1;
    }

    std::ostringstream trace;
    if (!write_comparison(trace, true))
    {
        std::puts("FAIL cannot generate trace");
        return 1;
    }
    const std::string rows = trace.str();
    if (std::count(rows.begin(), rows.end(), '\n') != 1 + 45 * 2001 ||
        rows.find("t_ms,cmd_A,cmd_B,position_A,position_B\nfirst_order,0,0,0,0,0,0,0,0\n") ==
            std::string::npos ||
        rows.find("second_order,60,0.2,2,2000,") == std::string::npos)
    {
        std::puts("FAIL trace coverage or fields");
        return 1;
    }
    return 0;
}

int main()
{
    if (check_response() != 0 || check_metrics() != 0 || check_comparison() != 0)
        return 1;
    return 0;
}
