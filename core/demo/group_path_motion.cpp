// Demo: Part 4 path motion on the rewrite core — a linear approach, an A4
// quintic-blended corner (MaxCornerDeviation), and an A3 three-point BORDER
// arc, driven through the PLCopen function-block facades.
//
// Prints one CSV-ish sample line every few cycles; pipe it into a plotting
// tool to see the blended corner and the arc. With --corner-json, emit both
// corner modes as [cycle, command x, command y, command vx, command vy] rows
// (positions in length units, velocities in length units per cycle).

#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include "axis/group.h"
#include "fb/motion.h"

using namespace plcopen::core;

namespace
{

constexpr double CornerX = 2.0;
constexpr double EndX = 3.73205080756888; // 2 + 2*cos(30 deg)
constexpr double EndY = 1.0;
constexpr double CornerTolerance = 0.05;

struct Sample
{
    double x, y, vx, vy;
};

int run_path(axis::BufferMode mode, std::vector<Sample> *samples)
{
    axis::AxisModel x;
    axis::AxisModel y;
    x.set_power(true);
    y.set_power(true);
    axis::AxisGroup group;
    group.add_axis(x);
    group.add_axis(y);
    group.enable();

    std::int64_t tick = 0;
    auto record = [&]() {
        const auto &xs = x.snapshot();
        const auto &ys = y.snapshot();
        if(samples) {
            // Group interpolation publishes commanded TCP velocity through the twist readback.
            axis::CartesianTwist twist{};
            if(group.read_cartesian_twist(axis::CoordSystem::mcs, axis::PositionSource::command,
                                          twist) != rt::ErrorCode::ok) {
                std::fprintf(stderr, "demo: command twist unavailable\n");
                return false;
            }
            samples->push_back({xs.command_position, ys.command_position,
                                twist.linear.x, twist.linear.y});
        } else if(tick % 8 == 0) {
            std::printf("%lld,%.6f,%.6f\n", static_cast<long long>(tick),
                        xs.command_position, ys.command_position);
        }
        return true;
    };
    auto cycle = [&]() {
        group.cycle();
        ++tick;
        return record();
    };
    auto run_until_standby = [&]() {
        for(int i = 0; i < 20000; ++i) {
            if(!cycle()) return false;
            if(group.status() == axis::GroupStatus::standby) return true;
        }
        return false;
    };
    if(samples) {
        if(!record()) return 1;
    } else {
        std::printf("tick,x,y\n");
    }

    // Leg 1: linear approach to (2, 0).
    fb::FbMoveLinearAbsolute leg1;
    leg1.group_ref = &group;
    leg1.position.size = 2;
    leg1.position.value[0] = CornerX;
    leg1.velocity = 0.02;
    leg1.acceleration = 0.0008;
    leg1.deceleration = 0.0008;
    leg1.jerk = 0.0008;
    leg1.execute = true;
    leg1.call();
    if(!leg1.outputs.command_accepted) {
        std::fprintf(stderr, "demo: leg1 rejected\n");
        return 1;
    }
    for(int i = 0; i < 5; ++i) {
        if(!cycle()) return 1;
    }

    // Leg 2 compares a buffered stop with a 30-degree blended turn (KB-031).
    fb::FbMoveLinearAbsolute leg2;
    leg2.group_ref = &group;
    leg2.position.size = 2;
    leg2.position.value[0] = EndX;
    leg2.position.value[1] = EndY;
    leg2.velocity = 0.02;
    leg2.acceleration = 0.0008;
    leg2.deceleration = 0.0008;
    leg2.jerk = 0.0008;
    leg2.buffer_mode = mode;
    if(mode == axis::BufferMode::blending_high) {
        leg2.transition_mode = axis::TransitionMode::max_corner_deviation;
        leg2.transition_parameter = CornerTolerance;
    }
    leg2.execute = true;
    leg2.call();
    if(!leg2.outputs.command_accepted) {
        std::fprintf(stderr, "demo: second leg rejected\n");
        return 1;
    }
    if(mode == axis::BufferMode::blending_high &&
       group.last_blend_degraded_command() == leg2.outputs.command_id) {
        std::fprintf(stderr, "demo: blend degraded to buffered (still correct, corner stop)\n");
        if(samples) return 1;
    }
    if(!run_until_standby()) {
        std::fprintf(stderr, "demo: corner chain did not finish\n");
        return 1;
    }
    if(samples) return 0;

    // Leg 3: A3 BORDER arc back up — quarter circle around (3.732, 2.0).
    fb::FbMoveCircularAbsolute arc;
    arc.group_ref = &group;
    arc.aux_point.size = 2;
    arc.aux_point.value[0] = 3.73205080756888 + std::sqrt(0.5) - 0.0;
    arc.aux_point.value[1] = 2.0 - std::sqrt(0.5);
    arc.end_point.size = 2;
    arc.end_point.value[0] = 4.73205080756888;
    arc.end_point.value[1] = 2.0;
    arc.velocity = 0.02;
    arc.acceleration = 0.0008;
    arc.deceleration = 0.0008;
    arc.jerk = 0.0008;
    arc.path_choice = axis::CircPathChoice::counter_clockwise;
    arc.execute = true;
    arc.call();
    if(!arc.outputs.command_accepted) {
        std::printf("demo: arc rejected (error=%d)\n",
                    static_cast<int>(arc.outputs.error_id));
        return 1;
    }
    if(!run_until_standby()) {
        std::printf("demo: arc did not finish\n");
        return 1;
    }

    std::printf("demo: path motion complete at (%.6f, %.6f) after %lld cycles\n",
                x.snapshot().command_position, y.snapshot().command_position,
                static_cast<long long>(tick));
    return 0;
}

void print_samples(const std::vector<Sample> &samples)
{
    for(std::size_t i = 0; i < samples.size(); ++i) {
        const Sample &s = samples[i];
        std::printf("%s[%zu,%.17g,%.17g,%.17g,%.17g]", i == 0 ? "" : ",\n",
                    i, s.x, s.y, s.vx, s.vy);
    }
}

} // namespace

int main(int argc, char **argv)
{
    if(argc == 1) return run_path(axis::BufferMode::blending_high, nullptr);
    if(argc != 2 || std::strcmp(argv[1], "--corner-json") != 0) {
        std::fprintf(stderr, "usage: plcopen_core_group_path_motion [--corner-json]\n");
        return 1;
    }
    std::vector<Sample> buffered, blending;
    if(run_path(axis::BufferMode::buffered, &buffered) != 0 ||
       run_path(axis::BufferMode::blending_high, &blending) != 0) {
        return 1;
    }
    std::printf("{\"path\":[[0,0],[%.17g,0],[%.17g,%.17g]],\"tolerance\":%.17g,\n"
                "\"buffered\":[\n", CornerX, EndX, EndY, CornerTolerance);
    print_samples(buffered);
    std::printf("],\n\"blending\":[\n");
    print_samples(blending);
    std::printf("]}\n");
    return std::fflush(stdout) == 0 ? 0 : 1;
}
