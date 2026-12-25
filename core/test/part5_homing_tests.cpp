#include <cmath>
#include <cstdio>
#include <limits>

#include "adapters/servo.h"
#include "axis/group.h"
#include "axis/state.h"
#include "fb/homing.h"
#include "fb/management.h"

namespace
{

using namespace plcopen::core;

bool near(double lhs, double rhs, double tolerance) { return std::fabs(lhs - rhs) <= tolerance; }

bool same_snapshot(const axis::AxisSnapshot &lhs, const axis::AxisSnapshot &rhs)
{
    return lhs.status == rhs.status && lhs.command_position == rhs.command_position &&
           lhs.command_velocity == rhs.command_velocity &&
           lhs.command_acceleration == rhs.command_acceleration &&
           lhs.actual_position == rhs.actual_position &&
           lhs.actual_velocity == rhs.actual_velocity &&
           lhs.actual_acceleration == rhs.actual_acceleration &&
           lhs.actual_torque == rhs.actual_torque &&
           lhs.command_torque_limit == rhs.command_torque_limit && lhs.powered == rhs.powered &&
           lhs.homed == rhs.homed && lhs.error == rhs.error &&
           lhs.active_command_reached_target == rhs.active_command_reached_target &&
           lhs.active_command_id == rhs.active_command_id &&
           lhs.last_completed_command_id == rhs.last_completed_command_id;
}

int fail(const char *name)
{
    std::printf("FAIL %s\n", name);
    return 1;
}

rt::Result<std::uint32_t> submit_takeover(axis::AxisModel &axis, double position)
{
    axis::AxisCommand command{};
    command.kind = axis::CommandKind::move_absolute;
    command.value = position;
    command.velocity = 0.2;
    command.acceleration = 0.1;
    command.deceleration = 0.1;
    command.jerk = 0.1;
    return axis.submit(command);
}

bool aborted_without_revival(const fb::MotionOutputs &outputs)
{
    return outputs.command_aborted && !outputs.done && !outputs.busy && !outputs.active &&
           !outputs.error;
}

bool outputs_cleared(const fb::MotionOutputs &outputs)
{
    return !outputs.done && !outputs.busy && !outputs.active && !outputs.command_accepted &&
           !outputs.command_aborted && !outputs.error && outputs.error_id == rt::ErrorCode::ok &&
           outputs.command_id == 0;
}

// --- MC_HomeDirect ---

int check_step_direct_basic()
{
    axis::AxisModel axis;
    axis.set_power(true);

    fb::FbHomeDirect step;
    step.axis_ref = &axis;
    step.set_position = 42.0;
    step.execute = true;
    step.call();

    if (!step.outputs.done || step.outputs.error)
    {
        return fail("step_direct done");
    }
    if (!near(axis.snapshot().command_position, 42.0, 1e-12))
    {
        return fail("step_direct position");
    }
    if (!axis.snapshot().homed)
    {
        return fail("home_direct sets homed");
    }

    step.execute = false;
    step.call();
    if (step.outputs.done)
    {
        return fail("step_direct clears on falling edge");
    }

    std::printf("  PASS step_direct_basic\n");
    return 0;
}

int check_step_direct_null_axis()
{
    fb::FbHomeDirect step;
    step.set_position = 0.0;
    step.execute = true;
    step.call();
    if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::invalid_argument)
    {
        return fail("step_direct null axis error");
    }
    std::printf("  PASS step_direct_null_axis\n");
    return 0;
}

int check_step_direct_aborting_takeover()
{
    axis::AxisModel axis;
    axis.set_power(true);

    fb::FbMoveAbsolute move;
    move.axis_ref = &axis;
    move.position = 10.0;
    move.velocity = 0.1;
    move.acceleration = 0.1;
    move.deceleration = 0.1;
    move.jerk = 0.1;
    move.execute = true;
    move.call();
    axis.cycle();
    if (!move.outputs.busy || move.outputs.error)
    {
        return fail("step_direct motion setup");
    }

    fb::FbHomeDirect step;
    step.axis_ref = &axis;
    step.set_position = 2.0;
    step.execute = true;
    step.call();
    move.call();
    if (!step.outputs.done || step.outputs.error || step.outputs.busy || step.outputs.active ||
        axis.status() != axis::AxisStatus::standstill ||
        !near(axis.snapshot().command_position, 2.0, 1e-12) || !axis.snapshot().homed)
    {
        return fail("step_direct aborting takeover completes");
    }
    if (!move.outputs.command_aborted || move.outputs.error || move.outputs.done ||
        move.outputs.busy || move.outputs.active)
    {
        return fail("step_direct aborts prior command");
    }

    step.execute = false;
    step.call();
    if (step.outputs.error || step.outputs.done)
    {
        return fail("step_direct falling edge resets result");
    }

    std::printf("  PASS step_direct_aborting_takeover\n");
    return 0;
}

int check_step_direct_rejects_errorstop_until_reset()
{
    axis::AxisModel axis;
    axis.set_power(true);
    axis.set_position(3.0);

    axis::AxisCommand move{};
    move.kind = axis::CommandKind::move_absolute;
    move.value = 3.25;
    const rt::Result<std::uint32_t> accepted = axis.submit(move);
    if (!accepted)
    {
        return fail("step_direct errorstop setup submit");
    }
    for (int i = 0; i < 64 && axis.snapshot().last_completed_command_id != accepted.value(); ++i)
    {
        axis.cycle();
    }
    if (axis.snapshot().last_completed_command_id != accepted.value())
    {
        return fail("step_direct errorstop setup completes command");
    }
    axis.set_homed();
    axis.trigger_error();
    const axis::AxisSnapshot before = axis.snapshot();

    fb::FbHomeDirect step;
    step.axis_ref = &axis;
    step.set_position = 42.0;
    step.execute = true;
    step.call();

    if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::invalid_argument ||
        step.outputs.done || step.outputs.busy || step.outputs.active ||
        !same_snapshot(axis.snapshot(), before))
    {
        return fail("step_direct rejects errorstop without side effects");
    }

    if (axis.reset_error() != rt::ErrorCode::ok)
    {
        return fail("step_direct errorstop requires reset");
    }
    step.execute = false;
    step.call();
    step.execute = true;
    step.call();
    if (!step.outputs.done || step.outputs.error || axis.status() != axis::AxisStatus::standstill ||
        axis.snapshot().error || !axis.snapshot().homed ||
        !near(axis.snapshot().command_position, 42.0, 1e-12))
    {
        return fail("step_direct succeeds after reset");
    }

    std::printf("  PASS step_direct_rejects_errorstop_until_reset\n");
    return 0;
}

int check_step_direct_rejects_active_group_member()
{
    axis::AxisModel axes[2];
    axis::AxisGroup group;
    for (auto &member : axes)
    {
        member.set_power(true);
        member.set_homed();
        group.add_axis(member);
    }
    group.enable();

    axis::GroupCommand command{};
    command.target.size = 2;
    command.target.value[0] = 10.0;
    command.target.value[1] = 5.0;
    command.velocity = 0.1;
    command.acceleration = 0.1;
    command.deceleration = 0.1;
    command.jerk = 0.1;
    if (!group.submit_linear(command))
    {
        return fail("step_direct group motion setup");
    }
    for (int i = 0; i < 4; ++i)
    {
        group.cycle();
        for (auto &member : axes)
        {
            member.cycle();
        }
    }
    if (group.status() != axis::GroupStatus::moving)
    {
        return fail("step_direct group remains moving setup");
    }

    const axis::AxisSnapshot before = axes[0].snapshot();
    fb::FbHomeDirect step;
    step.axis_ref = &axes[0];
    step.set_position = 42.0;
    step.execute = true;
    step.call();

    const axis::AxisSnapshot &after = axes[0].snapshot();
    if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::invalid_argument ||
        step.outputs.done || step.outputs.busy || step.outputs.active ||
        group.status() != axis::GroupStatus::moving || !same_snapshot(after, before))
    {
        return fail("step_direct rejects active group member without side effects");
    }

    for (int i = 0; i < 4; ++i)
    {
        group.cycle();
        for (auto &member : axes)
        {
            member.cycle();
        }
    }
    if (group.status() != axis::GroupStatus::moving ||
        axes[0].snapshot().command_position == before.command_position)
    {
        return fail("step_direct rejected group path continues");
    }

    std::printf("  PASS step_direct_rejects_active_group_member\n");
    return 0;
}

int check_step_direct_group_binding_lifetime()
{
    axis::AxisModel axis;
    axis.set_power(true);
    {
        axis::AxisGroup group;
        group.add_axis(axis);
        group.enable();

        fb::FbHomeDirect step;
        step.axis_ref = &axis;
        step.set_position = 3.0;
        step.execute = true;
        step.call();
        if (!step.outputs.done || step.outputs.error ||
            group.status() != axis::GroupStatus::standby ||
            !near(axis.snapshot().command_position, 3.0, 1e-12))
        {
            return fail("step_direct allows standby group member");
        }
    }
    if (axis.group_owner() != nullptr || axis.home_direct(4.0) != rt::ErrorCode::ok ||
        !near(axis.snapshot().command_position, 4.0, 1e-12))
    {
        return fail("step_direct group destruction detaches member");
    }

    axis::AxisModel removed;
    removed.set_power(true);
    axis::AxisGroup group;
    if (group.add_axis(removed) != rt::ErrorCode::ok ||
        group.remove_axis(removed) != rt::ErrorCode::ok || removed.group_owner() != nullptr ||
        removed.home_direct(5.0) != rt::ErrorCode::ok)
    {
        return fail("step_direct group removal detaches member");
    }

    std::printf("  PASS step_direct_group_binding_lifetime\n");
    return 0;
}

// --- MC_FinishHoming ---

int check_finish_homing_no_park()
{
    axis::AxisModel axis;
    axis.set_power(true);

    fb::FbStepAbsoluteSwitch step;
    step.axis_ref = &axis;
    step.reference_signal.input = 0;
    step.execute = true;
    step.call();
    if (step.outputs.error || axis.status() != axis::AxisStatus::homing)
    {
        return fail("finish_homing active step setup");
    }

    fb::FbFinishHoming finish;
    finish.axis_ref = &axis;
    finish.execute = true;
    finish.call();
    step.call();

    if (!finish.outputs.done || finish.outputs.error || !step.outputs.command_aborted ||
        axis.status() != axis::AxisStatus::standstill)
    {
        return fail("finish_homing done");
    }
    if (!axis.snapshot().homed)
    {
        return fail("finish_homing sets homed");
    }

    std::printf("  PASS finish_homing_no_park\n");
    return 0;
}

int check_finish_homing_with_park()
{
    axis::AxisModel axis;
    axis.set_power(true);

    fb::FbFinishHoming finish;
    finish.axis_ref = &axis;
    finish.distance = 10.0;
    finish.velocity = 1.0;
    finish.acceleration = 0.5;
    finish.deceleration = 0.5;
    finish.jerk = 0.5;
    finish.execute = true;
    finish.call();

    if (!finish.outputs.busy || finish.outputs.done)
    {
        return fail("finish_homing park busy");
    }
    if (!axis.snapshot().homed)
    {
        return fail("finish_homing sets homed before park");
    }

    for (int i = 0; i < 2000 && !finish.outputs.done; ++i)
    {
        axis.cycle();
        finish.call();
    }
    if (!finish.outputs.done || finish.outputs.error)
    {
        return fail("finish_homing park done");
    }
    if (!near(axis.snapshot().command_position, 10.0, 1e-9))
    {
        return fail("finish_homing park position");
    }

    std::printf("  PASS finish_homing_with_park\n");
    return 0;
}

int check_finish_homing_null_axis()
{
    fb::FbFinishHoming finish;
    finish.execute = true;
    finish.call();

    if (!finish.outputs.error || finish.outputs.error_id != rt::ErrorCode::invalid_argument ||
        finish.outputs.busy || finish.outputs.active)
    {
        return fail("finish_homing null axis error");
    }

    std::printf("  PASS finish_homing_null_axis\n");
    return 0;
}

int check_finish_homing_rejects_unsupported_buffer_mode()
{
    axis::AxisModel axis;
    axis.set_power(true);
    const axis::AxisSnapshot before = axis.snapshot();

    fb::FbFinishHoming finish;
    finish.axis_ref = &axis;
    finish.buffer_mode = axis::BufferMode::blending_low;
    finish.execute = true;
    finish.call();

    if (!finish.outputs.error || finish.outputs.error_id != rt::ErrorCode::unsupported ||
        !same_snapshot(axis.snapshot(), before))
    {
        return fail("finish_homing rejects unsupported buffer mode");
    }
    return 0;
}

int check_finish_homing_clears_done_on_falling_edge()
{
    axis::AxisModel axis;
    axis.set_power(true);

    fb::FbFinishHoming finish;
    finish.axis_ref = &axis;
    finish.execute = true;
    finish.call();
    if (!finish.outputs.done)
    {
        return fail("finish_homing falling edge setup");
    }

    finish.execute = false;
    finish.call();
    if (!outputs_cleared(finish.outputs))
    {
        return fail("finish_homing falling edge clears done");
    }
    return 0;
}

int check_finish_homing_rejects_invalid_park_atomically()
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    const auto rejects =
        [](double park, double velocity, double acceleration, double deceleration, double jerk)
    {
        axis::AxisModel axis;
        axis.set_power(true);
        const axis::AxisSnapshot before = axis.snapshot();
        fb::FbFinishHoming finish;
        finish.axis_ref = &axis;
        finish.distance = park;
        finish.velocity = velocity;
        finish.acceleration = acceleration;
        finish.deceleration = deceleration;
        finish.jerk = jerk;
        finish.execute = true;
        finish.call();
        return finish.outputs.error && finish.outputs.error_id == rt::ErrorCode::invalid_argument &&
               !finish.outputs.done && !finish.outputs.busy && !finish.outputs.active &&
               same_snapshot(axis.snapshot(), before);
    };
    if (!rejects(nan, 1.0, 1.0, 1.0, 1.0) || !rejects(0.0, nan, 1.0, 1.0, 1.0) ||
        !rejects(0.0, 1.0, 0.0, 1.0, 1.0) || !rejects(0.0, 1.0, 1.0, inf, 1.0) ||
        !rejects(0.0, 1.0, 1.0, 1.0, -1.0))
    {
        return fail("finish_homing invalid park is atomic");
    }
    return 0;
}

int check_finish_homing_rejects_soft_limit_park_atomically()
{
    axis::MotionLimits limits{};
    limits.max_position = 1.0;
    limits.max_position_enabled = true;

    axis::AxisModel axis;
    if (axis.configure_limits(limits) != rt::ErrorCode::ok)
    {
        return fail("finish_homing soft limit configure");
    }
    axis.set_power(true);
    axis.clear_homed();
    const rt::Result<std::uint32_t> moving = submit_takeover(axis, 2.0);
    if (!moving)
    {
        return fail("finish_homing soft limit suspended setup");
    }
    axis.cycle();
    const axis::AxisSnapshot before = axis.snapshot();
    if (before.active_command_id != moving.value())
    {
        return fail("finish_homing soft limit active setup");
    }

    fb::FbFinishHoming finish;
    finish.axis_ref = &axis;
    finish.distance = 3.0;
    finish.velocity = 0.2;
    finish.acceleration = 0.1;
    finish.deceleration = 0.1;
    finish.jerk = 0.1;
    finish.execute = true;
    finish.call();

    if (!finish.outputs.error || finish.outputs.error_id != rt::ErrorCode::out_of_range ||
        finish.outputs.done || finish.outputs.busy || finish.outputs.active ||
        !same_snapshot(axis.snapshot(), before))
    {
        return fail("finish_homing rejects soft limit park without side effects");
    }
    if (!submit_takeover(axis, 4.0))
    {
        return fail("finish_homing rejected park keeps soft limits suspended");
    }

    std::printf("  PASS finish_homing_rejects_soft_limit_park_atomically\n");
    return 0;
}

int check_finish_homing_rejects_unpowered_and_errorstop_atomically()
{
    axis::MotionLimits limits{};
    limits.max_position = 1.0;
    limits.max_position_enabled = true;

    {
        axis::AxisModel axis;
        if (axis.configure_limits(limits) != rt::ErrorCode::ok)
        {
            return fail("finish_homing unpowered limit configure");
        }
        axis.clear_homed();
        const axis::AxisSnapshot before = axis.snapshot();

        fb::FbFinishHoming finish;
        finish.axis_ref = &axis;
        finish.distance = 0.5;
        finish.execute = true;
        finish.call();

        if (!finish.outputs.error || finish.outputs.error_id != rt::ErrorCode::invalid_argument ||
            finish.outputs.done || finish.outputs.busy || finish.outputs.active ||
            !same_snapshot(axis.snapshot(), before))
        {
            return fail("finish_homing rejects unpowered axis without side effects");
        }
        axis.set_power(true);
        if (!submit_takeover(axis, 2.0))
        {
            return fail("finish_homing unpowered rejection keeps soft limits suspended");
        }
    }

    {
        axis::AxisModel axis;
        if (axis.configure_limits(limits) != rt::ErrorCode::ok)
        {
            return fail("finish_homing errorstop limit configure");
        }
        axis.set_power(true);
        axis.set_position(0.25);
        axis.clear_homed();
        axis.trigger_error();
        const axis::AxisSnapshot before = axis.snapshot();

        fb::FbFinishHoming finish;
        finish.axis_ref = &axis;
        finish.distance = 0.5;
        finish.execute = true;
        finish.call();

        if (!finish.outputs.error || finish.outputs.error_id != rt::ErrorCode::invalid_argument ||
            finish.outputs.done || finish.outputs.busy || finish.outputs.active ||
            !same_snapshot(axis.snapshot(), before))
        {
            return fail("finish_homing rejects errorstop axis without side effects");
        }
        if (axis.reset_error() != rt::ErrorCode::ok || !submit_takeover(axis, 2.0))
        {
            return fail("finish_homing errorstop rejection keeps soft limits suspended");
        }
    }

    std::printf("  PASS finish_homing_rejects_unpowered_and_errorstop_atomically\n");
    return 0;
}

int check_finish_homing_rejects_active_group_member_atomically()
{
    axis::MotionLimits limits{};
    limits.max_position = 1.0;
    limits.max_position_enabled = true;

    axis::AxisModel axes[2];
    axis::AxisGroup group;
    for (auto &member : axes)
    {
        if (member.configure_limits(limits) != rt::ErrorCode::ok)
        {
            return fail("finish_homing group limit configure");
        }
        member.set_power(true);
        member.set_homed();
        if (group.add_axis(member) != rt::ErrorCode::ok)
        {
            return fail("finish_homing group member setup");
        }
    }
    if (group.enable() != rt::ErrorCode::ok)
    {
        return fail("finish_homing group enable setup");
    }

    axis::GroupCommand command{};
    command.target.size = 2;
    command.target.value[0] = 0.5;
    command.target.value[1] = 0.25;
    command.velocity = 0.1;
    command.acceleration = 0.1;
    command.deceleration = 0.1;
    command.jerk = 0.1;
    if (!group.submit_linear(command))
    {
        return fail("finish_homing group motion setup");
    }
    for (int i = 0; i < 4; ++i)
    {
        group.cycle();
        for (auto &member : axes)
        {
            member.cycle();
        }
    }
    if (group.status() != axis::GroupStatus::moving)
    {
        return fail("finish_homing group moving setup");
    }

    axes[0].clear_homed();
    const axis::AxisSnapshot before = axes[0].snapshot();
    const axis::GroupStatus group_before = group.status();

    fb::FbFinishHoming finish;
    finish.axis_ref = &axes[0];
    finish.distance = 0.75;
    finish.velocity = 0.1;
    finish.acceleration = 0.1;
    finish.deceleration = 0.1;
    finish.jerk = 0.1;
    finish.execute = true;
    finish.call();

    if (!finish.outputs.error || finish.outputs.error_id != rt::ErrorCode::invalid_argument ||
        finish.outputs.done || finish.outputs.busy || finish.outputs.active ||
        group.status() != group_before || !same_snapshot(axes[0].snapshot(), before))
    {
        return fail("finish_homing rejects active group member without side effects");
    }

    for (int i = 0; i < 4; ++i)
    {
        group.cycle();
        for (auto &member : axes)
        {
            member.cycle();
        }
    }
    if (group.status() != axis::GroupStatus::moving ||
        axes[0].snapshot().command_position == before.command_position)
    {
        return fail("finish_homing rejected group path continues");
    }

    group.disable();
    if (group.remove_axis(axes[0]) != rt::ErrorCode::ok || !submit_takeover(axes[0], 2.0))
    {
        return fail("finish_homing group rejection keeps soft limits suspended");
    }

    std::printf("  PASS finish_homing_rejects_active_group_member_atomically\n");
    return 0;
}

// --- MC_StepAbsSwitch ---

int check_step_abs_switch_basic()
{
    axis::AxisModel axis;
    axis.set_power(true);
    axis.set_homed();

    fb::FbStepAbsoluteSwitch step;
    step.axis_ref = &axis;
    step.velocity = 0.05;
    step.set_position = 0.0;
    step.direction = axis::HomeDirection::positive;
    step.reference_signal.input = 0;
    step.execute = true;
    step.call();

    if (!step.outputs.busy || step.outputs.error)
    {
        return fail("abs_switch busy");
    }
    if (axis.snapshot().homed)
    {
        return fail("abs_switch clears homed on start");
    }

    bool switch_fired = false;
    for (int i = 0; i < 5000 && !step.outputs.done && !step.outputs.error; ++i)
    {
        if (!switch_fired && axis.snapshot().command_position > 2.0)
        {
            axis.set_digital_input(0, true);
            switch_fired = true;
        }
        axis.cycle();
        step.call();
    }

    if (!step.outputs.done || step.outputs.error)
    {
        return fail("abs_switch completes");
    }
    if (!near(axis.snapshot().command_position, 0.0, 1e-9))
    {
        return fail("abs_switch final position = SetPosition");
    }

    std::printf("  PASS step_abs_switch_basic\n");
    return 0;
}

int check_step_abs_switch_escape()
{
    axis::AxisModel axis;
    axis.set_power(true);
    axis.set_digital_input(0, true);

    fb::FbStepAbsoluteSwitch step;
    step.axis_ref = &axis;
    step.velocity = 0.05;
    step.set_position = 0.0;
    step.direction = axis::HomeDirection::switch_positive;
    step.switch_mode = axis::SwitchMode::falling_edge;
    step.reference_signal.input = 0;
    step.execute = true;
    step.call();

    if (!step.outputs.busy || step.outputs.error)
    {
        return fail("abs_switch_escape busy");
    }

    bool switch_cleared = false;
    for (int i = 0; i < 10000 && !step.outputs.done && !step.outputs.error; ++i)
    {
        if (!switch_cleared && axis.snapshot().command_position < -1.0)
        {
            axis.set_digital_input(0, false);
            switch_cleared = true;
        }
        axis.cycle();
        step.call();
    }

    if (!step.outputs.done || step.outputs.error)
    {
        return fail("abs_switch_escape completes");
    }
    if (!near(axis.snapshot().command_position, 0.0, 1e-9))
    {
        return fail("abs_switch_escape final position");
    }

    std::printf("  PASS step_abs_switch_escape\n");
    return 0;
}

int check_search_validation_errors()
{
    axis::AxisModel axis;
    axis.set_power(true);

    fb::FbStepAbsoluteSwitch abs_switch;
    abs_switch.execute = true;
    abs_switch.call();
    if (!abs_switch.outputs.error || abs_switch.outputs.error_id != rt::ErrorCode::invalid_argument)
    {
        return fail("abs_switch validates axis");
    }

    fb::FbStepLimitSwitch limit_switch;
    limit_switch.axis_ref = &axis;
    limit_switch.velocity = 0.0;
    limit_switch.execute = true;
    limit_switch.call();
    if (!limit_switch.outputs.error ||
        limit_switch.outputs.error_id != rt::ErrorCode::invalid_argument)
    {
        return fail("limit_switch validates velocity");
    }

    fb::FbStepReferencePulse ref_pulse;
    ref_pulse.axis_ref = &axis;
    ref_pulse.reference_signal.input = axis::AxisModel::DigitalInputCount;
    ref_pulse.execute = true;
    ref_pulse.call();
    if (!ref_pulse.outputs.error || ref_pulse.outputs.error_id != rt::ErrorCode::invalid_argument)
    {
        return fail("ref_pulse validates input");
    }

    std::printf("  PASS search_validation_errors\n");
    return 0;
}

int check_search_validation_matrix()
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    double fb::HomingSearchFb::*const positive[] = {
        &fb::HomingSearchFb::velocity,
    };
    double fb::HomingSearchFb::*const finite[] = {
        &fb::HomingSearchFb::set_position,
    };
    const auto rejects = [](double fb::HomingSearchFb::*member, double value)
    {
        axis::AxisModel axis;
        axis.set_power(true);
        const axis::AxisSnapshot before = axis.snapshot();
        fb::FbStepReferencePulse step;
        step.axis_ref = &axis;
        step.execute = true;
        step.*member = value;
        step.call();
        return step.outputs.error && step.outputs.error_id == rt::ErrorCode::invalid_argument &&
               !step.outputs.busy && !step.outputs.active && same_snapshot(before, axis.snapshot());
    };
    for (double fb::HomingSearchFb::*member : positive)
    {
        if (!rejects(member, nan) || !rejects(member, 0.0))
        {
            return fail("search validation matrix is atomic");
        }
    }
    for (double fb::HomingSearchFb::*member : finite)
    {
        if (!rejects(member, nan))
            return fail("search validation matrix is atomic");
    }
    if (!rejects(&fb::HomingSearchFb::torque_limit, nan) ||
        !rejects(&fb::HomingSearchFb::torque_limit, -1.0))
    {
        return fail("search torque limit validation is atomic");
    }
    {
        axis::AxisModel axis;
        axis.set_power(true);
        const axis::AxisSnapshot before = axis.snapshot();
        fb::FbStepReferencePulse step;
        step.axis_ref = &axis;
        step.reference_signal.input = 0;
        step.direction = static_cast<axis::HomeDirection>(99);
        step.execute = true;
        step.call();
        if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::invalid_argument ||
            !same_snapshot(before, axis.snapshot()))
        {
            return fail("search validation matrix is atomic");
        }
    }
    {
        axis::AxisModel axis;
        axis.set_power(true);
        fb::FbStepLimitSwitch step;
        step.axis_ref = &axis;
        step.direction = static_cast<axis::HomeDirection>(99);
        step.execute = true;
        step.call();
        if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::invalid_argument)
            return fail("limit search rejects direction enum");
    }
    {
        axis::AxisModel axis;
        axis.set_power(true);
        fb::FbStepLimitSwitch step;
        step.axis_ref = &axis;
        step.limit_switch_mode = static_cast<axis::SwitchMode>(99);
        step.execute = true;
        step.call();
        if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::invalid_argument)
            return fail("limit search rejects switch mode enum");
    }
    std::printf("  PASS search_validation_matrix\n");
    return 0;
}

int check_search_fbs_reject_unsupported_buffer_mode()
{
    {
        axis::AxisModel axis;
        axis.set_power(true);
        fb::FbStepAbsoluteSwitch step;
        step.axis_ref = &axis;
        step.buffer_mode = axis::BufferMode::blending_low;
        step.execute = true;
        step.call();
        if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::unsupported)
            return fail("abs_switch rejects unsupported buffer mode");
    }
    {
        axis::AxisModel axis;
        axis.set_power(true);
        fb::FbStepLimitSwitch step;
        step.axis_ref = &axis;
        step.buffer_mode = axis::BufferMode::blending_high;
        step.execute = true;
        step.call();
        if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::unsupported)
            return fail("limit_switch rejects unsupported buffer mode");
    }
    {
        axis::AxisModel axis;
        axis.set_power(true);
        fb::FbStepReferencePulse step;
        step.axis_ref = &axis;
        step.buffer_mode = axis::BufferMode::blending_low;
        step.execute = true;
        step.call();
        if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::unsupported)
            return fail("reference_pulse rejects unsupported buffer mode");
    }
    return 0;
}

int check_search_error_clears_on_falling_edge()
{
    fb::FbStepAbsoluteSwitch step;
    step.execute = true;
    step.call();
    if (!step.outputs.error)
        return fail("search error falling edge setup");

    step.execute = false;
    step.call();
    if (!outputs_cleared(step.outputs))
        return fail("search falling edge clears error");
    return 0;
}

int check_search_aborted_clears_on_falling_edge()
{
    axis::AxisModel axis;
    axis.set_power(true);
    fb::FbStepReferencePulse step;
    step.axis_ref = &axis;
    step.reference_signal.input = 1;
    step.execute = true;
    step.call();
    const rt::Result<std::uint32_t> takeover = submit_takeover(axis, 1.0);
    const rt::Result<std::uint32_t> replacement = axis.arm_touch_probe(1, false, 0.0, 0.0);
    if (!takeover || !replacement)
        return fail("search aborted falling edge setup");
    step.call();
    if (!step.outputs.command_aborted)
    {
        return fail("search aborted terminal setup");
    }

    step.execute = false;
    step.call();
    if (!outputs_cleared(step.outputs))
        return fail("search falling edge clears aborted");
    return 0;
}

int check_search_low_execute_error_is_one_cycle()
{
    axis::AxisModel axis;
    axis.set_power(true);
    fb::FbStepAbsoluteSwitch step;
    step.axis_ref = &axis;
    step.reference_signal.input = 0;
    step.time_limit = 2;
    step.execute = true;
    step.call();
    step.execute = false;
    for (int cycle = 0; cycle < 10 && !step.outputs.error; ++cycle)
    {
        axis.cycle();
        step.call();
    }
    if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::out_of_range)
        return fail("search low execute error setup");

    step.call();
    if (!outputs_cleared(step.outputs))
        return fail("search low execute error is one cycle");
    return 0;
}

int check_search_buffered_queue_activates_without_early_probe()
{
    axis::AxisModel axis;
    axis.set_power(true);
    if (!submit_takeover(axis, 0.02))
        return fail("search buffered queue motion setup");

    fb::FbStepReferencePulse step;
    step.axis_ref = &axis;
    step.reference_signal.input = 0;
    step.buffer_mode = axis::BufferMode::buffered;
    step.execute = true;
    step.call();
    if (!step.outputs.busy || step.outputs.active || axis.probe_command_id(0) != 0)
        return fail("search buffered queue stays inactive without probe");

    for (int cycle = 0; cycle < 2000 && !step.outputs.active && !step.outputs.error; ++cycle)
    {
        axis.cycle();
        step.call();
    }
    if (!step.outputs.active || step.outputs.error || axis.probe_command_id(0) == 0)
        return fail("search buffered queue activates and arms probe");
    return 0;
}

int check_search_buffered_queue_reports_abort()
{
    axis::AxisModel axis;
    axis.set_power(true);
    if (!submit_takeover(axis, 10.0))
        return fail("search queued abort motion setup");

    fb::FbStepReferencePulse step;
    step.axis_ref = &axis;
    step.reference_signal.input = 0;
    step.buffer_mode = axis::BufferMode::buffered;
    step.execute = true;
    step.call();
    if (!step.outputs.busy || step.outputs.active || axis.probe_command_id(0) != 0)
        return fail("search queued abort pending setup");
    if (!submit_takeover(axis, 1.0))
        return fail("search queued abort takeover setup");

    step.call();
    if (!step.outputs.command_aborted || step.outputs.error || step.outputs.busy ||
        step.outputs.active || axis.probe_command_id(0) != 0)
    {
        return fail("search buffered queue reports abort");
    }
    return 0;
}

int check_search_start_errors()
{
    axis::AxisModel escape_axis;
    escape_axis.set_homed();
    escape_axis.set_digital_input(0, true);
    const axis::AxisSnapshot escape_before = escape_axis.snapshot();
    fb::FbStepAbsoluteSwitch escape;
    escape.axis_ref = &escape_axis;
    escape.reference_signal.input = 0;
    escape.execute = true;
    escape.call();
    if (!escape.outputs.error || escape.outputs.error_id != rt::ErrorCode::invalid_argument ||
        escape.outputs.busy || escape.outputs.active ||
        !same_snapshot(escape_axis.snapshot(), escape_before))
    {
        return fail("abs_switch escape submit error");
    }

    axis::AxisModel search_axis;
    search_axis.set_homed();
    const axis::AxisSnapshot search_before = search_axis.snapshot();
    fb::FbStepAbsoluteSwitch search;
    search.axis_ref = &search_axis;
    search.reference_signal.input = 0;
    search.execute = true;
    search.call();
    if (!search.outputs.error || search.outputs.error_id != rt::ErrorCode::invalid_argument ||
        search.outputs.busy || search.outputs.active ||
        !same_snapshot(search_axis.snapshot(), search_before))
    {
        return fail("abs_switch search submit error");
    }

    axis::AxisModel limit_axis;
    limit_axis.set_homed();
    const axis::AxisSnapshot limit_before = limit_axis.snapshot();
    fb::FbStepLimitSwitch limit;
    limit.axis_ref = &limit_axis;
    limit.execute = true;
    limit.call();
    if (!limit.outputs.error || limit.outputs.error_id != rt::ErrorCode::invalid_argument ||
        limit.outputs.busy || limit.outputs.active ||
        !same_snapshot(limit_axis.snapshot(), limit_before))
    {
        return fail("limit_switch search submit error");
    }

    axis::AxisModel pulse_axis;
    pulse_axis.set_homed();
    const axis::AxisSnapshot pulse_before = pulse_axis.snapshot();
    fb::FbStepReferencePulse pulse;
    pulse.axis_ref = &pulse_axis;
    pulse.reference_signal.input = 2;
    pulse.execute = true;
    pulse.call();
    if (!pulse.outputs.error || pulse.outputs.error_id != rt::ErrorCode::invalid_argument ||
        pulse.outputs.busy || pulse.outputs.active ||
        !same_snapshot(pulse_axis.snapshot(), pulse_before))
    {
        return fail("ref_pulse search submit error");
    }

    axis::AxisModel errorstop_axis;
    errorstop_axis.set_power(true);
    errorstop_axis.set_position(7.0);
    errorstop_axis.set_homed();
    errorstop_axis.trigger_error();
    const axis::AxisSnapshot errorstop_before = errorstop_axis.snapshot();
    fb::FbStepAbsoluteSwitch errorstop;
    errorstop.axis_ref = &errorstop_axis;
    errorstop.reference_signal.input = 0;
    errorstop.execute = true;
    errorstop.call();
    if (!errorstop.outputs.error || errorstop.outputs.error_id != rt::ErrorCode::invalid_argument ||
        errorstop.outputs.busy || errorstop.outputs.active ||
        !same_snapshot(errorstop_axis.snapshot(), errorstop_before))
    {
        return fail("abs_switch rejects errorstop without side effects");
    }

    std::printf("  PASS search_start_errors\n");
    return 0;
}

int check_search_step_group_guard()
{
    axis::AxisModel axes[2];
    axis::AxisGroup group;
    for (auto &member : axes)
    {
        member.set_power(true);
        member.set_homed();
        group.add_axis(member);
    }
    group.enable();

    axis::GroupCommand command{};
    command.target.size = 2;
    command.target.value[0] = 10.0;
    command.target.value[1] = 5.0;
    command.velocity = 0.1;
    command.acceleration = 0.1;
    command.deceleration = 0.1;
    command.jerk = 0.1;
    if (!group.submit_linear(command))
    {
        return fail("search group guard setup");
    }
    for (int i = 0; i < 4; ++i)
    {
        group.cycle();
        for (auto &member : axes)
        {
            member.cycle();
        }
    }
    const axis::AxisSnapshot before = axes[0].snapshot();

    fb::FbStepAbsoluteSwitch rejected;
    rejected.axis_ref = &axes[0];
    rejected.reference_signal.input = 0;
    rejected.execute = true;
    rejected.call();
    if (!rejected.outputs.error || rejected.outputs.error_id != rt::ErrorCode::invalid_argument ||
        rejected.outputs.busy || rejected.outputs.active ||
        group.status() != axis::GroupStatus::moving || !same_snapshot(axes[0].snapshot(), before))
    {
        return fail("search rejects active group member without side effects");
    }

    for (int i = 0; i < 4; ++i)
    {
        group.cycle();
        for (auto &member : axes)
        {
            member.cycle();
        }
    }
    if (group.status() != axis::GroupStatus::moving ||
        axes[0].snapshot().command_position == before.command_position)
    {
        return fail("search rejected group path continues");
    }

    axis::AxisModel standby_axis;
    standby_axis.set_power(true);
    standby_axis.set_homed();
    axis::AxisGroup standby_group;
    standby_group.add_axis(standby_axis);
    standby_group.enable();
    fb::FbStepReferencePulse allowed;
    allowed.axis_ref = &standby_axis;
    allowed.reference_signal.input = 0;
    allowed.execute = true;
    allowed.call();
    if (allowed.outputs.error || !allowed.outputs.busy || !allowed.outputs.active ||
        standby_group.status() != axis::GroupStatus::standby ||
        standby_axis.status() != axis::AxisStatus::homing || standby_axis.snapshot().homed)
    {
        return fail("search allows standby group member");
    }

    std::printf("  PASS search_step_group_guard\n");
    return 0;
}

int check_search_axis_error_and_reset()
{
    axis::AxisModel axis;
    axis.set_power(true);

    fb::FbStepAbsoluteSwitch step;
    step.axis_ref = &axis;
    step.reference_signal.input = 0;
    step.execute = true;
    step.call();
    if (!step.outputs.busy || step.outputs.error)
    {
        return fail("search axis error setup");
    }

    axis.trigger_error();
    step.call();
    if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::precondition_failed ||
        step.outputs.busy || step.outputs.active)
    {
        return fail("search reports axis errorstop");
    }
    if (axis.reset_error() != rt::ErrorCode::ok)
    {
        return fail("search axis reset");
    }

    step.execute = false;
    step.call();
    if (step.outputs.error || step.outputs.busy || step.outputs.active)
    {
        return fail("search falling edge clears error");
    }
    step.execute = true;
    step.call();
    if (!step.outputs.busy || !step.outputs.active || step.outputs.error)
    {
        return fail("search restarts after reset");
    }

    std::printf("  PASS search_axis_error_and_reset\n");
    return 0;
}

int check_abs_switch_escape_takeover()
{
    axis::AxisModel axis;
    axis.set_power(true);
    axis.set_digital_input(0, true);

    fb::FbStepAbsoluteSwitch step;
    step.axis_ref = &axis;
    step.reference_signal.input = 0;
    step.execute = true;
    step.call();
    const std::uint32_t search_id = axis.snapshot().active_command_id;
    const rt::Result<std::uint32_t> takeover = submit_takeover(axis, 1.0);
    if (search_id == 0 || !takeover || takeover.value() == search_id)
    {
        return fail("abs_switch escape takeover setup");
    }
    step.call();
    if (!aborted_without_revival(step.outputs) || axis.probe_command_id(0) != 0)
    {
        return fail("abs_switch escape reports takeover");
    }
    for (int cycle = 0;
         cycle < 1000 && axis.snapshot().last_completed_command_id != takeover.value(); ++cycle)
    {
        axis.cycle();
        step.call();
        if (!aborted_without_revival(step.outputs))
        {
            return fail("abs_switch escape does not revive");
        }
    }
    if (axis.snapshot().last_completed_command_id != takeover.value())
    {
        return fail("abs_switch escape takeover completes");
    }
    return 0;
}

int check_limit_switch_search_takeover()
{
    axis::AxisModel axis;
    axis.set_power(true);

    fb::FbStepLimitSwitch step;
    step.axis_ref = &axis;
    step.execute = true;
    step.call();
    const std::uint32_t search_id = axis.snapshot().active_command_id;
    const rt::Result<std::uint32_t> takeover = submit_takeover(axis, 1.0);
    if (search_id == 0 || !takeover || takeover.value() == search_id)
    {
        return fail("limit_switch search takeover setup");
    }
    step.call();
    if (!aborted_without_revival(step.outputs) || axis.probe_command_id(1) != 0)
    {
        return fail("limit_switch search reports takeover");
    }
    for (int cycle = 0;
         cycle < 1000 && axis.snapshot().last_completed_command_id != takeover.value(); ++cycle)
    {
        axis.cycle();
        step.call();
        if (!aborted_without_revival(step.outputs))
        {
            return fail("limit_switch search does not revive");
        }
    }
    if (axis.snapshot().last_completed_command_id != takeover.value())
    {
        return fail("limit_switch search takeover completes");
    }
    return 0;
}

int check_ref_pulse_halting_takeover()
{
    axis::AxisModel axis;
    axis.set_power(true);

    fb::FbStepReferencePulse step;
    step.axis_ref = &axis;
    step.reference_signal.input = 2;
    step.execute = true;
    step.call();
    axis.set_digital_input(2, true);
    axis.cycle();
    step.call();
    const std::uint32_t halt_id = axis.snapshot().active_command_id;
    const rt::Result<std::uint32_t> takeover = submit_takeover(axis, 1.0);
    if (halt_id == 0 || !takeover || takeover.value() == halt_id)
    {
        return fail("ref_pulse halting takeover setup");
    }
    step.call();
    if (!aborted_without_revival(step.outputs) || axis.probe_command_id(2) != 0)
    {
        return fail("ref_pulse halting reports takeover");
    }
    for (int cycle = 0;
         cycle < 1000 && axis.snapshot().last_completed_command_id != takeover.value(); ++cycle)
    {
        axis.cycle();
        step.call();
        if (!aborted_without_revival(step.outputs))
        {
            return fail("ref_pulse halting does not revive");
        }
    }
    if (axis.snapshot().last_completed_command_id != takeover.value())
    {
        return fail("ref_pulse halting takeover completes");
    }
    return 0;
}

int check_ref_pulse_positioning_takeover()
{
    axis::AxisModel axis;
    axis.set_power(true);

    fb::FbStepReferencePulse step;
    step.axis_ref = &axis;
    step.reference_signal.input = 2;
    step.execute = true;
    step.call();
    axis.set_digital_input(2, true);
    axis.cycle();
    step.call();
    const std::uint32_t halt_id = axis.snapshot().active_command_id;
    for (int cycle = 0; cycle < 1000 && axis.snapshot().last_completed_command_id != halt_id;
         ++cycle)
    {
        axis.cycle();
        step.call();
    }
    const std::uint32_t positioning_id = axis.snapshot().active_command_id;
    const rt::Result<std::uint32_t> takeover = submit_takeover(axis, 2.0);
    if (halt_id == 0 || positioning_id == 0 || positioning_id == halt_id || !takeover ||
        takeover.value() == positioning_id)
    {
        return fail("ref_pulse positioning takeover setup");
    }
    step.call();
    if (!aborted_without_revival(step.outputs) || axis.probe_command_id(2) != 0)
    {
        return fail("ref_pulse positioning reports takeover");
    }
    for (int cycle = 0;
         cycle < 1000 && axis.snapshot().last_completed_command_id != takeover.value(); ++cycle)
    {
        axis.cycle();
        step.call();
        if (!aborted_without_revival(step.outputs))
        {
            return fail("ref_pulse positioning does not revive");
        }
    }
    if (axis.snapshot().last_completed_command_id != takeover.value())
    {
        return fail("ref_pulse positioning takeover completes");
    }
    return 0;
}

int check_search_falling_edge_stops_motion()
{
    axis::AxisModel axis;
    axis.set_power(true);

    fb::FbStepAbsoluteSwitch step;
    step.axis_ref = &axis;
    step.reference_signal.input = 1;
    step.execute = true;
    step.call();
    const std::uint32_t search_id = axis.snapshot().active_command_id;
    if (search_id == 0)
    {
        return fail("search falling edge setup");
    }

    step.execute = false;
    step.call();
    if (!step.outputs.busy || !step.outputs.active || step.outputs.done ||
        step.outputs.command_aborted || step.outputs.error ||
        axis.snapshot().active_command_id != search_id)
    {
        return fail("search falling edge retains accepted command");
    }
    axis.set_digital_input(1, true);
    for (int cycle = 0; cycle < 2000 && !step.outputs.done && !step.outputs.error; ++cycle)
    {
        axis.cycle();
        step.call();
    }
    if (!step.outputs.done || step.outputs.error || axis.status() != axis::AxisStatus::homing)
    {
        return fail("search falling edge completes accepted command");
    }
    step.call();
    if (step.outputs.done || step.outputs.busy || step.outputs.active || step.outputs.error ||
        step.outputs.command_aborted)
    {
        return fail("search low Execute pulses terminal for one cycle");
    }
    return 0;
}

int check_search_does_not_abort_rearmed_probe()
{
    axis::AxisModel axis;
    axis.set_power(true);

    fb::FbStepReferencePulse step;
    step.axis_ref = &axis;
    step.reference_signal.input = 1;
    step.execute = true;
    step.call();
    const std::uint32_t old_probe = axis.probe_command_id(1);
    const rt::Result<std::uint32_t> takeover = submit_takeover(axis, 1.0);
    const rt::Result<std::uint32_t> replacement = axis.arm_touch_probe(1, false, 0.0, 0.0);
    if (old_probe == 0 || !takeover || !replacement || replacement.value() == old_probe)
    {
        return fail("search probe rearm setup");
    }

    step.call();
    if (!aborted_without_revival(step.outputs) || axis.probe_command_id(1) != replacement.value())
    {
        return fail("old search preserves rearmed probe");
    }
    axis.set_digital_input(1, true);
    axis.cycle();
    step.call();
    if (!axis.probe_captured(1) || axis.probe_command_id(1) != replacement.value() ||
        !aborted_without_revival(step.outputs))
    {
        return fail("old search does not consume replacement probe");
    }
    return 0;
}

int check_homing_soft_limit_lifecycle()
{
    axis::MotionLimits limits{};
    limits.min_position = -1.0;
    limits.max_position = 1.0;
    limits.min_position_enabled = true;
    limits.max_position_enabled = true;

    axis::AxisModel axis;
    if (axis.configure_limits(limits) != rt::ErrorCode::ok)
    {
        return fail("homing soft limit configure");
    }
    axis.set_power(true);
    fb::FbStepReferencePulse step;
    step.axis_ref = &axis;
    step.velocity = 0.05;
    step.reference_signal.input = 2;
    step.execute = true;
    step.call();
    bool fired = false;
    for (int cycle = 0; cycle < 5000 && !step.outputs.done && !step.outputs.error; ++cycle)
    {
        if (!fired && axis.snapshot().command_position > 0.5)
        {
            axis.set_digital_input(2, true);
            fired = true;
        }
        axis.cycle();
        step.call();
    }
    if (!step.outputs.done || step.outputs.error)
    {
        return fail("homing positioning bypasses old soft limit");
    }

    fb::FbFinishHoming finish;
    finish.axis_ref = &axis;
    finish.execute = true;
    finish.call();
    if (!finish.outputs.done || finish.outputs.error ||
        submit_takeover(axis, 2.0).error() != rt::ErrorCode::out_of_range)
    {
        return fail("finish homing restores soft limits");
    }

    axis::AxisModel direct;
    if (direct.configure_limits(limits) != rt::ErrorCode::ok)
    {
        return fail("home_direct limit configure");
    }
    direct.set_power(true);
    if (direct.home_direct(0.0) != rt::ErrorCode::ok ||
        submit_takeover(direct, 2.0).error() != rt::ErrorCode::out_of_range)
    {
        return fail("home_direct does not suspend soft limits");
    }

    axis::AxisModel member;
    if (member.configure_limits(limits) != rt::ErrorCode::ok)
    {
        return fail("group_home limit configure");
    }
    member.set_power(true);
    axis::AxisGroup group;
    group.add_axis(member);
    group.enable();
    fb::FbGroupHome group_home;
    group_home.group_ref = &group;
    group_home.execute = true;
    group_home.call();
    if (!group_home.outputs.busy || group_home.outputs.done || group_home.outputs.error)
    {
        return fail("group_home queued lifecycle");
    }
    group.cycle();
    group_home.call();
    if (!group_home.outputs.done || group_home.outputs.error ||
        submit_takeover(member, 2.0).error() != rt::ErrorCode::out_of_range)
    {
        return fail("group_home does not suspend soft limits");
    }
    return 0;
}

// --- MC_StepLimitSwitch ---

int check_step_limit_switch_basic()
{
    axis::AxisModel axis;
    axis.set_power(true);

    fb::FbStepLimitSwitch step;
    step.axis_ref = &axis;
    step.velocity = 0.05;
    step.set_position = 0.0;
    step.direction = axis::HomeDirection::positive;
    step.execute = true;
    step.call();

    if (!step.outputs.busy || step.outputs.error)
    {
        return fail("limit_switch busy");
    }

    bool switch_fired = false;
    for (int i = 0; i < 5000 && !step.outputs.done && !step.outputs.error; ++i)
    {
        if (!switch_fired && axis.snapshot().command_position > 3.0)
        {
            axis::AxisModel::AxisInfoInputs info = axis.axis_info_inputs();
            info.limit_switch_pos = true;
            axis.set_axis_info_inputs(info);
            switch_fired = true;
        }
        axis.cycle();
        step.call();
    }

    if (!step.outputs.done || step.outputs.error)
    {
        return fail("limit_switch completes");
    }
    if (!near(axis.snapshot().command_position, 0.0, 1e-9))
    {
        return fail("limit_switch final position");
    }

    std::printf("  PASS step_limit_switch_basic\n");
    return 0;
}

int check_step_limit_switch_already_triggered()
{
    axis::AxisModel axis;
    axis.set_power(true);
    axis::AxisModel::AxisInfoInputs info = axis.axis_info_inputs();
    info.limit_switch_pos = true;
    axis.set_axis_info_inputs(info);

    fb::FbStepLimitSwitch step;
    step.axis_ref = &axis;
    step.velocity = 0.05;
    step.set_position = 0.0;
    step.direction = axis::HomeDirection::positive;
    step.execute = true;
    step.call();
    axis.cycle();
    step.call();

    if (step.outputs.error || !step.outputs.busy || axis.snapshot().command_velocity >= 0.0)
    {
        return fail("limit_switch initial state starts reverse escape");
    }
    info.limit_switch_pos = false;
    axis.set_axis_info_inputs(info);
    axis.cycle();
    step.call();
    axis.cycle();
    step.call();
    if (step.outputs.error || axis.snapshot().command_velocity <= 0.0)
    {
        return fail("limit_switch restarts configured direction after release");
    }
    info.limit_switch_pos = true;
    axis.set_axis_info_inputs(info);
    for (int cycle = 0; cycle < 2000 && !step.outputs.done && !step.outputs.error; ++cycle)
    {
        axis.cycle();
        step.call();
    }
    if (!step.outputs.done || step.outputs.error)
    {
        return fail("limit_switch initial state completes after re-entry");
    }

    std::printf("  PASS step_limit_switch_already_triggered\n");
    return 0;
}

// --- MC_StepRefPulse ---

int check_step_ref_pulse_basic()
{
    axis::AxisModel axis;
    axis.set_power(true);

    fb::FbStepReferencePulse step;
    step.axis_ref = &axis;
    step.velocity = 0.05;
    step.set_position = 100.0;
    step.direction = axis::HomeDirection::negative;
    step.reference_signal.input = 2;
    step.execute = true;
    step.call();

    if (!step.outputs.busy || step.outputs.error)
    {
        return fail("ref_pulse busy");
    }

    bool pulse_fired = false;
    for (int i = 0; i < 5000 && !step.outputs.done && !step.outputs.error; ++i)
    {
        if (!pulse_fired && axis.snapshot().command_position < -1.5)
        {
            axis.set_digital_input(2, true);
            pulse_fired = true;
        }
        if (pulse_fired && axis.snapshot().command_position < -1.7)
        {
            axis.set_digital_input(2, false);
        }
        axis.cycle();
        step.call();
    }

    if (!step.outputs.done || step.outputs.error)
    {
        return fail("ref_pulse completes");
    }
    if (!near(axis.snapshot().command_position, 100.0, 1e-9))
    {
        return fail("ref_pulse final position = SetPosition");
    }

    std::printf("  PASS step_ref_pulse_basic\n");
    return 0;
}

// --- Timeout / distance limit ---

int check_step_timeout()
{
    axis::AxisModel axis;
    axis.set_power(true);

    fb::FbStepAbsoluteSwitch step;
    step.axis_ref = &axis;
    step.velocity = 0.05;
    step.set_position = 0.0;
    step.direction = axis::HomeDirection::positive;
    step.reference_signal.input = 0;
    step.time_limit = 50;
    step.execute = true;
    step.call();

    for (int i = 0; i < 200 && !step.outputs.done && !step.outputs.error; ++i)
    {
        axis.cycle();
        step.call();
    }

    if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::out_of_range)
    {
        return fail("step_timeout triggers error");
    }

    std::printf("  PASS step_timeout\n");
    return 0;
}

int check_step_distance_limit()
{
    axis::AxisModel axis;
    axis.set_power(true);

    fb::FbStepAbsoluteSwitch step;
    step.axis_ref = &axis;
    step.velocity = 0.05;
    step.set_position = 0.0;
    step.direction = axis::HomeDirection::positive;
    step.reference_signal.input = 0;
    step.distance_limit = 0.5;
    step.execute = true;
    step.call();

    for (int i = 0; i < 5000 && !step.outputs.done && !step.outputs.error; ++i)
    {
        axis.cycle();
        step.call();
    }

    if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::out_of_range)
    {
        return fail("step_distance_limit triggers error");
    }

    std::printf("  PASS step_distance_limit\n");
    return 0;
}

// --- Homed lifecycle ---

int check_homed_lifecycle()
{
    axis::AxisModel axis;
    axis.set_power(true);

    fb::FbHomeDirect step;
    step.axis_ref = &axis;
    step.set_position = 0.0;
    step.execute = true;
    step.call();
    if (!axis.snapshot().homed)
    {
        return fail("homed_lifecycle: HomeDirect finalizes homing");
    }

    fb::FbFinishHoming finish;
    finish.axis_ref = &axis;
    finish.execute = true;
    finish.call();
    if (!axis.snapshot().homed)
    {
        return fail("homed_lifecycle: finish sets homed");
    }

    step.execute = false;
    step.call();
    step.execute = true;
    step.call();
    if (!axis.snapshot().homed)
    {
        return fail("homed_lifecycle: repeated HomeDirect stays homed");
    }

    std::printf("  PASS homed_lifecycle\n");
    return 0;
}

// --- Full homing sequence ---

int check_full_homing_sequence()
{
    axis::AxisModel axis;
    axis.set_power(true);

    fb::FbStepAbsoluteSwitch step;
    step.axis_ref = &axis;
    step.velocity = 0.05;
    step.set_position = 0.0;
    step.direction = axis::HomeDirection::positive;
    step.reference_signal.input = 0;
    step.execute = true;
    step.call();

    bool switch_fired = false;
    for (int i = 0; i < 5000 && !step.outputs.done && !step.outputs.error; ++i)
    {
        if (!switch_fired && axis.snapshot().command_position > 2.0)
        {
            axis.set_digital_input(0, true);
            switch_fired = true;
        }
        axis.cycle();
        step.call();
    }
    if (!step.outputs.done)
    {
        return fail("full_sequence: step done");
    }
    if (axis.snapshot().homed)
    {
        return fail("full_sequence: not homed after step");
    }

    step.execute = false;
    step.call();

    fb::FbFinishHoming finish;
    finish.axis_ref = &axis;
    finish.distance = 5.0;
    finish.velocity = 1.0;
    finish.acceleration = 0.5;
    finish.deceleration = 0.5;
    finish.jerk = 0.5;
    finish.execute = true;
    finish.call();

    for (int i = 0; i < 2000 && !finish.outputs.done; ++i)
    {
        axis.cycle();
        finish.call();
    }
    if (!finish.outputs.done || finish.outputs.error)
    {
        return fail("full_sequence: finish done");
    }
    if (!axis.snapshot().homed)
    {
        return fail("full_sequence: homed after finish");
    }
    if (!near(axis.snapshot().command_position, 5.0, 1e-9))
    {
        return fail("full_sequence: parked at 5.0");
    }

    std::printf("  PASS full_homing_sequence\n");
    return 0;
}

int check_step_block_feedback_hold_and_position()
{
    axis::AxisModel axis;
    axis.set_power(true);

    fb::FbStepBlock step;
    step.axis_ref = &axis;
    step.execute = true;
    step.direction = axis::HomeDirection::positive;
    step.velocity = 0.5;
    step.set_position = 3.0;
    step.set_position_enabled = true;
    step.detection_velocity_limit = 0.01;
    step.detection_velocity_time = 3;
    step.torque_limit = 2.0;
    step.call();
    if (step.outputs.error || !step.outputs.busy)
    {
        return fail("step_block: starts");
    }

    axis.set_actual_feedback(0.0, 0.0, 0.0, 2.5);
    step.call();
    step.call();
    axis.set_actual_feedback(0.0, 0.02, 0.0, 2.5);
    step.call();
    if (step.outputs.done)
    {
        return fail("step_block: interrupted hold resets");
    }
    axis.set_actual_feedback(0.0, 0.0, 0.0, 2.5);
    for (int i = 0; i < 3; ++i)
        step.call();
    if (step.outputs.done)
    {
        return fail("step_block: halt before done");
    }
    for (int i = 0; i < 2000 && !step.outputs.done; ++i)
    {
        axis.cycle();
        step.call();
    }
    if (!step.outputs.done || step.outputs.error ||
        !near(axis.snapshot().command_position, 3.0, 1e-12))
    {
        return fail("step_block: done and positioned");
    }
    if (axis.snapshot().homed)
    {
        return fail("step_block: step does not finish homing");
    }
    std::printf("  PASS step_block_feedback_hold_and_position\n");
    return 0;
}

int check_step_block_zero_hold_and_bridge()
{
    axis::AxisModel axis;
    axis.set_power(true);
    adapters::ServoFeedback feedback{};
    feedback.position = 0.0;
    feedback.velocity = 0.0;
    feedback.torque = 4.0;
    adapters::bridge_feedback(axis, feedback);
    if (axis.snapshot().actual_torque != 4.0)
    {
        return fail("step_block: bridge torque");
    }
    adapters::ServoSim sim;
    sim.write_setpoints({0.0, 0.0, 0.0, 3.0});
    adapters::ServoFeedback simulated{};
    sim.read_feedback(simulated);
    adapters::bridge_feedback(axis, simulated);
    if (axis.snapshot().actual_torque != 3.0)
    {
        return fail("step_block: ServoSim independent torque");
    }
    fb::FbStepBlock step;
    step.axis_ref = &axis;
    step.execute = true;
    step.velocity = 0.5;
    step.detection_velocity_limit = 0.01;
    step.detection_velocity_time = 0;
    step.torque_limit = 0.0;
    step.call();
    step.call();
    if (step.outputs.error || !step.outputs.busy)
    {
        return fail("step_block: zero hold accepts first condition");
    }
    std::printf("  PASS step_block_zero_hold_and_bridge\n");
    return 0;
}

int check_step_block_invalid_inputs_atomic()
{
    axis::AxisModel axis;
    axis.set_power(true);
    const axis::AxisSnapshot before = axis.snapshot();
    fb::FbStepBlock step;
    step.axis_ref = &axis;
    step.execute = true;
    step.velocity = -1.0;
    step.call();
    if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::invalid_argument ||
        !same_snapshot(before, axis.snapshot()))
    {
        return fail("step_block: invalid velocity atomic");
    }
    std::printf("  PASS step_block_invalid_inputs_atomic\n");
    return 0;
}

int check_step_block_validation_matrix()
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    double fb::FbStepBlock::*const positive[] = {
        &fb::FbStepBlock::velocity,
    };
    double fb::FbStepBlock::*const nonnegative[] = {
        &fb::FbStepBlock::detection_velocity_limit,
        &fb::FbStepBlock::torque_limit,
        &fb::FbStepBlock::distance_limit,
    };
    const auto rejects_double = [](double fb::FbStepBlock::*member, double value)
    {
        axis::AxisModel axis;
        axis.set_power(true);
        const axis::AxisSnapshot before = axis.snapshot();
        fb::FbStepBlock step;
        step.axis_ref = &axis;
        step.execute = true;
        step.*member = value;
        step.call();
        return step.outputs.error && step.outputs.error_id == rt::ErrorCode::invalid_argument &&
               !step.outputs.busy && !step.outputs.active && same_snapshot(before, axis.snapshot());
    };
    const auto rejects_integer = [](std::int64_t fb::FbStepBlock::*member)
    {
        axis::AxisModel axis;
        axis.set_power(true);
        const axis::AxisSnapshot before = axis.snapshot();
        fb::FbStepBlock step;
        step.axis_ref = &axis;
        step.execute = true;
        step.*member = -1;
        step.call();
        return step.outputs.error && step.outputs.error_id == rt::ErrorCode::invalid_argument &&
               !step.outputs.busy && !step.outputs.active && same_snapshot(before, axis.snapshot());
    };
    for (double fb::FbStepBlock::*member : positive)
    {
        if (!rejects_double(member, nan) || !rejects_double(member, 0.0))
        {
            return fail("step_block: validation matrix is atomic");
        }
    }
    if (!rejects_double(&fb::FbStepBlock::set_position, nan))
    {
        return fail("step_block: validation matrix is atomic");
    }
    for (double fb::FbStepBlock::*member : nonnegative)
    {
        if (!rejects_double(member, nan) || !rejects_double(member, -1.0))
        {
            return fail("step_block: validation matrix is atomic");
        }
    }
    if (!rejects_integer(&fb::FbStepBlock::detection_velocity_time) ||
        !rejects_integer(&fb::FbStepBlock::time_limit))
    {
        return fail("step_block: validation matrix is atomic");
    }
    std::printf("  PASS step_block_validation_matrix\n");
    return 0;
}

int check_step_block_limits()
{
    {
        axis::AxisModel axis;
        axis.set_power(true);
        fb::FbStepBlock step;
        step.axis_ref = &axis;
        step.execute = true;
        step.velocity = 0.5;
        step.detection_velocity_limit = 0.0;
        step.torque_limit = 10.0;
        step.time_limit = 2;
        step.call();
        for (int i = 0; i < 3; ++i)
            step.call();
        if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::out_of_range ||
            axis.status() != axis::AxisStatus::errorstop)
        {
            return fail("step_block: time limit");
        }
    }
    {
        axis::AxisModel axis;
        axis.set_power(true);
        fb::FbStepBlock step;
        step.axis_ref = &axis;
        step.execute = true;
        step.velocity = 1.0;
        step.detection_velocity_limit = 0.0;
        step.torque_limit = 10.0;
        step.distance_limit = 0.01;
        step.call();
        for (int i = 0; i < 100 && !step.outputs.error; ++i)
        {
            axis.cycle();
            step.call();
        }
        if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::out_of_range)
        {
            return fail("step_block: distance limit");
        }
    }
    std::printf("  PASS step_block_limits\n");
    return 0;
}

int check_step_block_takeover()
{
    axis::AxisModel axis;
    axis.set_power(true);
    fb::FbStepBlock step;
    step.axis_ref = &axis;
    step.execute = true;
    step.velocity = 0.2;
    step.torque_limit = 10.0;
    step.call();
    if (!submit_takeover(axis, 1.0))
    {
        return fail("step_block: takeover submitted");
    }
    step.call();
    if (!aborted_without_revival(step.outputs))
    {
        return fail("step_block: takeover aborted");
    }
    std::printf("  PASS step_block_takeover\n");
    return 0;
}

int check_step_block_rejects_unsupported_buffer_mode()
{
    axis::AxisModel axis;
    axis.set_power(true);
    const axis::AxisSnapshot before = axis.snapshot();
    fb::FbStepBlock step;
    step.axis_ref = &axis;
    step.buffer_mode = axis::BufferMode::blending_low;
    step.execute = true;
    step.call();
    if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::unsupported ||
        !same_snapshot(axis.snapshot(), before))
    {
        return fail("step_block rejects unsupported buffer mode");
    }
    return 0;
}

int check_step_block_rejects_invalid_direction()
{
    axis::AxisModel axis;
    axis.set_power(true);
    const axis::AxisSnapshot before = axis.snapshot();
    fb::FbStepBlock step;
    step.axis_ref = &axis;
    step.direction = static_cast<axis::HomeDirection>( // NOLINT(clang-analyzer-optin.core.EnumCastOutOfRange)
        99);
    step.execute = true;
    step.call();
    if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::invalid_argument ||
        !same_snapshot(axis.snapshot(), before))
    {
        return fail("step_block rejects invalid direction");
    }
    return 0;
}

int check_step_block_rejects_null_axis()
{
    fb::FbStepBlock step;
    step.execute = true;
    step.call();
    if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::invalid_argument)
        return fail("step_block rejects null axis");
    return 0;
}

int check_step_block_done_clears_on_falling_edge()
{
    axis::AxisModel axis;
    axis.set_power(true);
    fb::FbStepBlock step;
    step.axis_ref = &axis;
    step.velocity = 0.5;
    step.detection_velocity_limit = 1.0;
    step.execute = true;
    step.call();
    for (int cycle = 0; cycle < 2000 && !step.outputs.done && !step.outputs.error; ++cycle)
    {
        axis.cycle();
        step.call();
    }
    if (!step.outputs.done)
        return fail("step_block done falling edge setup");

    step.execute = false;
    step.call();
    if (!outputs_cleared(step.outputs))
        return fail("step_block falling edge clears done");
    return 0;
}

int check_step_block_low_execute_error_is_one_cycle()
{
    axis::AxisModel axis;
    axis.set_power(true);
    fb::FbStepBlock step;
    step.axis_ref = &axis;
    step.velocity = 0.5;
    step.torque_limit = 10.0;
    step.time_limit = 1;
    step.execute = true;
    step.call();
    if (!step.outputs.busy || step.outputs.error)
        return fail("step_block low execute error owner setup");
    step.execute = false;
    step.call();
    if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::out_of_range)
        return fail("step_block low execute error setup");

    step.call();
    if (!outputs_cleared(step.outputs))
        return fail("step_block low execute error is one cycle");
    return 0;
}

int check_step_block_low_execute_aborted_is_one_cycle()
{
    axis::AxisModel axis;
    axis.set_power(true);
    fb::FbStepBlock step;
    step.axis_ref = &axis;
    step.velocity = 0.5;
    step.torque_limit = 10.0;
    step.execute = true;
    step.call();
    step.execute = false;
    step.call();
    if (!submit_takeover(axis, 1.0))
        return fail("step_block low execute aborted setup");
    step.call();
    if (!step.outputs.command_aborted)
        return fail("step_block low execute aborted terminal");

    step.call();
    if (!outputs_cleared(step.outputs))
        return fail("step_block low execute aborted is one cycle");
    return 0;
}

int check_step_block_buffered_queue_activates()
{
    axis::AxisModel axis;
    axis.set_power(true);
    if (!submit_takeover(axis, 0.02))
        return fail("step_block buffered queue motion setup");

    fb::FbStepBlock step;
    step.axis_ref = &axis;
    step.buffer_mode = axis::BufferMode::buffered;
    step.velocity = 0.5;
    step.torque_limit = 10.0;
    step.execute = true;
    step.call();
    if (!step.outputs.busy || step.outputs.active)
        return fail("step_block buffered queue stays inactive");

    for (int cycle = 0; cycle < 2000 && !step.outputs.active && !step.outputs.error; ++cycle)
    {
        axis.cycle();
        step.call();
    }
    if (!step.outputs.active || step.outputs.error)
        return fail("step_block buffered queue activates");
    return 0;
}

int check_step_distance_coded_unique_match()
{
    fb::DistanceCodeMap map;
    map.tolerance = 10.0;
    map.entries[0] = {2.0, 12.0};
    map.count = 1;

    axis::AxisModel axis;
    axis.set_power(true);
    fb::FbStepDistanceCoded step;
    step.axis_ref = &axis;
    step.bind_distance_code_map(&map);
    step.execute = true;
    step.direction = axis::HomeDirection::positive;
    step.velocity = 0.5;
    step.call();
    axis.set_digital_input(0, true);
    axis.cycle();
    step.call();
    axis.set_digital_input(0, false);
    axis.cycle();
    step.call();
    axis.set_digital_input(0, true);
    axis.cycle();
    step.call();
    for (int i = 0; i < 2000 && !step.outputs.done; ++i)
    {
        axis.cycle();
        step.call();
    }
    if (!step.outputs.done || step.outputs.error ||
        !near(axis.snapshot().command_position, 12.0, 1e-12))
    {
        return fail("distance_coded: unique match position");
    }
    step.execute = false;
    step.call();
    if (!outputs_cleared(step.outputs))
    {
        return fail("distance_coded: falling edge clears done");
    }
    std::printf("  PASS step_distance_coded_unique_match\n");
    return 0;
}

int check_step_distance_coded_rejects_map_ambiguity()
{
    fb::DistanceCodeMap map;
    map.tolerance = 0.1;
    map.entries[0] = {2.0, 12.0};
    map.entries[1] = {2.05, 22.0};
    map.count = 2;
    axis::AxisModel axis;
    axis.set_power(true);
    fb::FbStepDistanceCoded step;
    step.axis_ref = &axis;
    step.bind_distance_code_map(&map);
    step.execute = true;
    step.call();
    if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::invalid_argument)
    {
        return fail("distance_coded: ambiguous map rejected");
    }
    std::printf("  PASS step_distance_coded_rejects_map_ambiguity\n");
    return 0;
}

int check_step_distance_coded_map_validation_matrix()
{
    enum class InvalidMap
    {
        missing,
        empty,
        over_capacity,
        tolerance_nonfinite,
        tolerance_negative,
        distance_nonfinite,
        position_nonfinite,
        distance_zero,
    };
    const InvalidMap cases[] = {
        InvalidMap::missing,
        InvalidMap::empty,
        InvalidMap::over_capacity,
        InvalidMap::tolerance_nonfinite,
        InvalidMap::tolerance_negative,
        InvalidMap::distance_nonfinite,
        InvalidMap::position_nonfinite,
        InvalidMap::distance_zero,
    };
    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (InvalidMap invalid : cases)
    {
        fb::DistanceCodeMap map;
        map.count = 1;
        map.entries[0] = {1.0, 10.0};
        switch (invalid)
        {
        case InvalidMap::missing:
            break;
        case InvalidMap::empty:
            map.count = 0;
            break;
        case InvalidMap::over_capacity:
            map.count = fb::DistanceCodeMap::Capacity + 1;
            break;
        case InvalidMap::tolerance_nonfinite:
            map.tolerance = nan;
            break;
        case InvalidMap::tolerance_negative:
            map.tolerance = -1.0;
            break;
        case InvalidMap::distance_nonfinite:
            map.entries[0].signed_distance = nan;
            break;
        case InvalidMap::position_nonfinite:
            map.entries[0].second_mark_position = nan;
            break;
        case InvalidMap::distance_zero:
            map.entries[0].signed_distance = 0.0;
            break;
        }

        axis::AxisModel axis;
        axis.set_power(true);
        const axis::AxisSnapshot before = axis.snapshot();
        fb::FbStepDistanceCoded step;
        step.axis_ref = &axis;
        step.bind_distance_code_map(invalid == InvalidMap::missing ? nullptr : &map);
        step.execute = true;
        step.call();
        if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::invalid_argument ||
            step.outputs.busy || step.outputs.active || !same_snapshot(before, axis.snapshot()))
        {
            return fail("distance_coded: invalid map is atomic");
        }
    }
    std::printf("  PASS step_distance_coded_map_validation_matrix\n");
    return 0;
}

int check_step_distance_coded_reverse_and_no_match()
{
    fb::DistanceCodeMap map;
    map.tolerance = 0.01;
    map.entries[0] = {-3.0, -12.0};
    map.count = 1;
    axis::AxisModel axis;
    axis.set_power(true);
    fb::FbStepDistanceCoded step;
    step.axis_ref = &axis;
    step.bind_distance_code_map(&map);
    step.execute = true;
    step.direction = axis::HomeDirection::negative;
    step.velocity = 0.5;
    step.call();
    axis.set_digital_input(0, true);
    axis.cycle();
    step.call();
    axis.set_digital_input(0, false);
    axis.cycle();
    step.call();
    for (int i = 0; i < 4; ++i)
        axis.cycle();
    axis.set_digital_input(0, true);
    axis.cycle();
    step.call();
    for (int i = 0; i < 2000 && !step.outputs.done; ++i)
    {
        axis.cycle();
        step.call();
    }
    if (!step.outputs.done || !near(axis.snapshot().command_position, -12.0, 1e-12))
    {
        return fail("distance_coded: reverse match");
    }

    fb::DistanceCodeMap missing_map;
    missing_map.tolerance = 0.0;
    missing_map.entries[0] = {100.0, 1.0};
    missing_map.count = 1;
    axis::AxisModel missing_axis;
    missing_axis.set_power(true);
    fb::FbStepDistanceCoded missing;
    missing.axis_ref = &missing_axis;
    missing.bind_distance_code_map(&missing_map);
    missing.execute = true;
    missing.call();
    missing_axis.set_digital_input(0, true);
    missing_axis.cycle();
    missing.call();
    missing_axis.set_digital_input(0, false);
    missing_axis.cycle();
    missing.call();
    missing_axis.set_digital_input(0, true);
    missing_axis.cycle();
    missing.call();
    if (!missing.outputs.error || missing.outputs.error_id != rt::ErrorCode::out_of_range ||
        missing_axis.snapshot().homed)
    {
        return fail("distance_coded: no match rejected");
    }
    std::printf("  PASS step_distance_coded_reverse_and_no_match\n");
    return 0;
}

int check_step_distance_coded_cancel_and_takeover()
{
    fb::DistanceCodeMap map;
    map.entries[0] = {1.0, 10.0};
    map.count = 1;

    axis::AxisModel cancelled_axis;
    cancelled_axis.set_power(true);
    fb::FbStepDistanceCoded cancelled;
    cancelled.axis_ref = &cancelled_axis;
    cancelled.bind_distance_code_map(&map);
    cancelled.execute = true;
    cancelled.call();
    const std::uint32_t cancelled_command = cancelled_axis.snapshot().active_command_id;
    if (cancelled_command == 0 || cancelled_axis.probe_command_id(0) == 0)
    {
        return fail("distance_coded: cancel setup");
    }
    cancelled.execute = false;
    cancelled.call();
    if (!cancelled.outputs.busy || !cancelled.outputs.active || cancelled.outputs.done ||
        cancelled.outputs.command_aborted || cancelled.outputs.error ||
        cancelled_axis.probe_command_id(0) == 0 ||
        cancelled_axis.snapshot().active_command_id != cancelled_command)
    {
        return fail("distance_coded: falling edge retains accepted command");
    }
    const rt::Result<std::uint32_t> cancelled_takeover = submit_takeover(cancelled_axis, 2.0);
    cancelled.call();
    if (!cancelled_takeover || !cancelled.outputs.command_aborted || cancelled.outputs.busy ||
        cancelled.outputs.active || cancelled_axis.probe_command_id(0) != 0 ||
        cancelled_axis.snapshot().active_command_id != cancelled_takeover.value())
    {
        return fail("distance_coded: retained command observes takeover");
    }

    axis::AxisModel takeover_axis;
    takeover_axis.set_power(true);
    fb::FbStepDistanceCoded taken_over;
    taken_over.axis_ref = &takeover_axis;
    taken_over.bind_distance_code_map(&map);
    taken_over.execute = true;
    taken_over.call();
    const rt::Result<std::uint32_t> takeover = submit_takeover(takeover_axis, 5.0);
    if (!takeover)
        return fail("distance_coded: takeover setup");
    taken_over.call();
    if (!taken_over.outputs.command_aborted || taken_over.outputs.busy ||
        taken_over.outputs.active || taken_over.outputs.error ||
        takeover_axis.probe_command_id(0) != 0 ||
        takeover_axis.snapshot().active_command_id != takeover.value())
    {
        return fail("distance_coded: takeover releases ownership");
    }
    std::printf("  PASS step_distance_coded_cancel_and_takeover\n");
    return 0;
}

int check_step_distance_coded_input_validation_matrix()
{
    fb::DistanceCodeMap map;
    map.entries[0] = {1.0, 10.0};
    map.count = 1;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const auto rejects_double = [&](double fb::FbStepDistanceCoded::*member, double value)
    {
        axis::AxisModel axis;
        axis.set_power(true);
        const axis::AxisSnapshot before = axis.snapshot();
        fb::FbStepDistanceCoded step;
        step.axis_ref = &axis;
        step.bind_distance_code_map(&map);
        step.execute = true;
        step.*member = value;
        step.call();
        return step.outputs.error && step.outputs.error_id == rt::ErrorCode::invalid_argument &&
               !step.outputs.busy && !step.outputs.active && same_snapshot(before, axis.snapshot());
    };
    double fb::FbStepDistanceCoded::*positive_fields[] = {
        &fb::FbStepDistanceCoded::velocity,
    };
    for (const auto member : positive_fields)
    {
        if (!rejects_double(member, 0.0) || !rejects_double(member, nan))
        {
            return fail("distance_coded: positive input matrix");
        }
    }
    if (!rejects_double(&fb::FbStepDistanceCoded::torque_limit, -1.0) ||
        !rejects_double(&fb::FbStepDistanceCoded::torque_limit, nan) ||
        !rejects_double(&fb::FbStepDistanceCoded::distance_limit, -1.0) ||
        !rejects_double(&fb::FbStepDistanceCoded::distance_limit, nan))
    {
        return fail("distance_coded: nonnegative input matrix");
    }
    {
        axis::AxisModel axis;
        axis.set_power(true);
        const axis::AxisSnapshot before = axis.snapshot();
        fb::FbStepDistanceCoded step;
        step.axis_ref = &axis;
        step.bind_distance_code_map(&map);
        step.execute = true;
        step.time_limit = -1;
        step.call();
        if (!step.outputs.error || !same_snapshot(before, axis.snapshot()))
        {
            return fail("distance_coded: negative time rejected");
        }
    }
    {
        axis::AxisModel axis;
        axis.set_power(true);
        const axis::AxisSnapshot before = axis.snapshot();
        fb::FbStepDistanceCoded step;
        step.axis_ref = &axis;
        step.bind_distance_code_map(&map);
        axis::ReferenceSignalRef invalid_reference{};
        invalid_reference.input = axis::AxisModel::DigitalInputCount;
        if (step.bind_reference_signal(invalid_reference) != rt::ErrorCode::invalid_argument ||
            !same_snapshot(before, axis.snapshot()))
        {
            return fail("distance_coded: trigger range rejected");
        }
    }
    {
        axis::AxisModel axis;
        axis.set_power(true);
        axis.trigger_error();
        fb::FbStepDistanceCoded step;
        step.axis_ref = &axis;
        step.bind_distance_code_map(&map);
        step.execute = true;
        step.call();
        if (!step.outputs.error || axis.probe_command_id(0) != 0)
        {
            return fail("distance_coded: errorstop rejected");
        }
    }
    {
        axis::AxisModel members[2];
        axis::AxisGroup group;
        for (auto &member : members)
        {
            member.set_power(true);
            group.add_axis(member);
        }
        group.enable();
        axis::GroupCommand motion{};
        motion.target.size = 2;
        motion.target.value[0] = 1.0;
        motion.target.value[1] = 1.0;
        motion.velocity = 0.2;
        motion.acceleration = 0.1;
        motion.deceleration = 0.1;
        motion.jerk = 0.1;
        group.submit_linear(motion);
        fb::FbStepDistanceCoded step;
        step.axis_ref = &members[0];
        step.bind_distance_code_map(&map);
        step.execute = true;
        step.call();
        if (!step.outputs.error || members[0].probe_command_id(0) != 0)
        {
            return fail("distance_coded: active group member rejected");
        }
    }
    std::printf("  PASS step_distance_coded_input_validation_matrix\n");
    return 0;
}

int check_step_distance_coded_rejects_unsupported_buffer_mode()
{
    fb::DistanceCodeMap map;
    map.entries[0] = {1.0, 10.0};
    map.count = 1;
    axis::AxisModel axis;
    axis.set_power(true);
    const axis::AxisSnapshot before = axis.snapshot();
    fb::FbStepDistanceCoded step;
    step.axis_ref = &axis;
    step.bind_distance_code_map(&map);
    step.buffer_mode = axis::BufferMode::blending_low;
    step.execute = true;
    step.call();
    if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::unsupported ||
        !same_snapshot(axis.snapshot(), before))
    {
        return fail("distance_coded rejects unsupported buffer mode");
    }
    return 0;
}

int check_step_distance_coded_rejects_invalid_direction()
{
    fb::DistanceCodeMap map;
    map.entries[0] = {1.0, 10.0};
    map.count = 1;
    axis::AxisModel axis;
    axis.set_power(true);
    const axis::AxisSnapshot before = axis.snapshot();
    fb::FbStepDistanceCoded step;
    step.axis_ref = &axis;
    step.bind_distance_code_map(&map);
    step.direction = static_cast<axis::HomeDirection>( // NOLINT(clang-analyzer-optin.core.EnumCastOutOfRange)
        99);
    step.execute = true;
    step.call();
    if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::invalid_argument ||
        !same_snapshot(axis.snapshot(), before))
    {
        return fail("distance_coded rejects invalid direction");
    }
    return 0;
}

int check_step_distance_coded_rejects_null_axis()
{
    fb::DistanceCodeMap map;
    map.entries[0] = {1.0, 10.0};
    map.count = 1;
    fb::FbStepDistanceCoded step;
    step.bind_distance_code_map(&map);
    step.execute = true;
    step.call();
    if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::invalid_argument)
        return fail("distance_coded rejects null axis");
    return 0;
}

int check_step_distance_coded_low_execute_aborted_is_one_cycle()
{
    fb::DistanceCodeMap map;
    map.entries[0] = {1.0, 10.0};
    map.count = 1;
    axis::AxisModel axis;
    axis.set_power(true);
    fb::FbStepDistanceCoded step;
    step.axis_ref = &axis;
    step.bind_distance_code_map(&map);
    step.execute = true;
    step.call();
    step.execute = false;
    step.call();
    if (!submit_takeover(axis, 1.0))
        return fail("distance_coded low execute aborted setup");
    step.call();
    if (!step.outputs.command_aborted)
        return fail("distance_coded low execute aborted terminal");

    step.call();
    if (!outputs_cleared(step.outputs))
        return fail("distance_coded low execute aborted is one cycle");
    return 0;
}

int check_step_distance_coded_buffered_queue_activates()
{
    fb::DistanceCodeMap map;
    map.entries[0] = {1.0, 10.0};
    map.count = 1;
    axis::AxisModel axis;
    axis.set_power(true);
    if (!submit_takeover(axis, 0.02))
        return fail("distance_coded buffered queue motion setup");

    fb::FbStepDistanceCoded step;
    step.axis_ref = &axis;
    step.bind_distance_code_map(&map);
    step.buffer_mode = axis::BufferMode::buffered;
    step.execute = true;
    step.call();
    if (!step.outputs.busy || step.outputs.active || axis.probe_command_id(0) != 0)
        return fail("distance_coded buffered queue stays inactive");

    for (int cycle = 0; cycle < 2000 && !step.outputs.active && !step.outputs.error; ++cycle)
    {
        axis.cycle();
        step.call();
    }
    if (!step.outputs.active || step.outputs.error || axis.probe_command_id(0) == 0)
        return fail("distance_coded buffered queue activates and arms probe");
    return 0;
}

int check_distance_coded_and_passive_limits()
{
    fb::DistanceCodeMap map;
    map.entries[0] = {1.0, 10.0};
    map.count = 1;
    for (int mode = 0; mode < 2; ++mode)
    {
        axis::AxisModel axis;
        axis.set_power(true);
        fb::FbStepDistanceCoded step;
        step.axis_ref = &axis;
        step.bind_distance_code_map(&map);
        step.velocity = 0.2;
        step.time_limit = mode == 0 ? 1 : 0;
        step.distance_limit = mode == 1 ? 1e-6 : 0.0;
        step.execute = true;
        step.call();
        for (int cycle = 0; cycle < 100 && !step.outputs.error; ++cycle)
        {
            axis.cycle();
            step.call();
        }
        if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::out_of_range ||
            axis.probe_command_id(0) != 0)
        {
            return fail("distance coded enforces time and distance limits");
        }
    }
    for (int mode = 0; mode < 2; ++mode)
    {
        axis::AxisModel axis;
        axis.set_power(true);
        if (!submit_takeover(axis, 10.0))
            return fail("passive limit motion setup");
        fb::FbStepReferenceFlyingRefPulse step;
        step.axis_ref = &axis;
        step.reference_signal.input = 0;
        step.time_limit = mode == 0 ? 1 : 0;
        step.distance_limit = mode == 1 ? 1e-6 : 0.0;
        step.execute = true;
        step.call();
        for (int cycle = 0; cycle < 100 && !step.outputs.error; ++cycle)
        {
            axis.cycle();
            step.call();
        }
        if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::out_of_range)
        {
            return fail("passive homing enforces time and distance limits");
        }
    }
    return 0;
}

int check_home_absolute_source_contract()
{
    axis::AxisModel axis;
    axis.set_power(true);
    axis.set_position(5.0);
    double absolute_position = -12.5;
    fb::FbHomeAbsolute home;
    home.axis_ref = &axis;
    if (home.bind_source(&absolute_position) != rt::ErrorCode::ok)
    {
        return fail("home_absolute: source binds");
    }
    const std::uint32_t command_before = axis.snapshot().active_command_id;
    home.execute = true;
    home.call();
    if (!home.outputs.done || home.outputs.error ||
        !near(axis.snapshot().command_position, -12.5, 1e-12) || !axis.snapshot().homed ||
        axis.snapshot().active_command_id != command_before)
    {
        return fail("home_absolute: static position and homed");
    }
    double replacement = 7.0;
    if (home.bind_source(&replacement) != rt::ErrorCode::precondition_failed)
    {
        return fail("home_absolute: running rebind rejected");
    }
    std::printf("  PASS home_absolute_source_contract\n");
    return 0;
}

int check_home_absolute_rejects_missing_and_nonfinite()
{
    axis::AxisModel axis;
    axis.set_power(true);
    fb::FbHomeAbsolute missing;
    missing.axis_ref = &axis;
    missing.execute = true;
    missing.call();
    if (!missing.outputs.error || missing.outputs.error_id != rt::ErrorCode::invalid_argument)
    {
        return fail("home_absolute: missing source");
    }
    double invalid = std::numeric_limits<double>::quiet_NaN();
    fb::FbHomeAbsolute nonfinite;
    nonfinite.axis_ref = &axis;
    nonfinite.bind_source(&invalid);
    nonfinite.execute = true;
    nonfinite.call();
    if (!nonfinite.outputs.error || nonfinite.outputs.error_id != rt::ErrorCode::invalid_argument)
    {
        return fail("home_absolute: nonfinite source");
    }
    std::printf("  PASS home_absolute_rejects_missing_and_nonfinite\n");
    return 0;
}

int check_home_absolute_zero_and_active_takeover()
{
    axis::AxisModel axis;
    axis.set_power(true);
    double zero = 0.0;
    fb::FbHomeAbsolute home;
    home.axis_ref = &axis;
    home.bind_source(&zero);
    home.execute = true;
    home.call();
    if (!home.outputs.done || axis.snapshot().command_position != 0.0)
    {
        return fail("home_absolute: zero source");
    }

    axis::AxisModel moving;
    moving.set_power(true);
    if (!submit_takeover(moving, 10.0))
        return fail("home_absolute: motion starts");
    double position = 2.0;
    fb::FbHomeAbsolute takeover;
    takeover.axis_ref = &moving;
    takeover.bind_source(&position);
    takeover.execute = true;
    takeover.call();
    if (!takeover.outputs.done || takeover.outputs.error ||
        moving.snapshot().active_command_id != 0 ||
        moving.status() != axis::AxisStatus::standstill || !moving.snapshot().homed ||
        !near(moving.snapshot().command_position, position, 1e-12))
    {
        return fail("home_absolute: active motion aborting takeover");
    }
    std::printf("  PASS home_absolute_zero_and_active_takeover\n");
    return 0;
}

int check_home_absolute_rejects_unsupported_buffer_mode()
{
    axis::AxisModel axis;
    axis.set_power(true);
    const axis::AxisSnapshot before = axis.snapshot();
    double source = 1.0;
    fb::FbHomeAbsolute home;
    home.axis_ref = &axis;
    home.bind_source(&source);
    home.buffer_mode = axis::BufferMode::buffered;
    home.execute = true;
    home.call();
    if (!home.outputs.error || home.outputs.error_id != rt::ErrorCode::unsupported ||
        !same_snapshot(axis.snapshot(), before))
    {
        return fail("home_absolute rejects unsupported buffer mode");
    }
    return 0;
}

int check_home_absolute_rejects_null_axis()
{
    double source = 1.0;
    fb::FbHomeAbsolute home;
    home.bind_source(&source);
    home.execute = true;
    home.call();
    if (!home.outputs.error || home.outputs.error_id != rt::ErrorCode::invalid_argument)
        return fail("home_absolute rejects null axis");
    return 0;
}

int check_home_absolute_clears_done_on_falling_edge()
{
    axis::AxisModel axis;
    axis.set_power(true);
    double source = 1.0;
    fb::FbHomeAbsolute home;
    home.axis_ref = &axis;
    home.bind_source(&source);
    home.execute = true;
    home.call();
    if (!home.outputs.done)
        return fail("home_absolute falling edge setup");

    home.execute = false;
    home.call();
    if (!outputs_cleared(home.outputs))
        return fail("home_absolute falling edge clears done");
    return 0;
}

int check_flying_switch_preserves_motion()
{
    axis::AxisModel axis;
    axis.set_power(true);
    const rt::Result<std::uint32_t> motion = submit_takeover(axis, 10.0);
    if (!motion)
        return fail("flying_switch: motion starts");
    axis::AxisCommand queued{};
    queued.kind = axis::CommandKind::move_absolute;
    queued.value = 20.0;
    queued.velocity = 0.2;
    queued.acceleration = 0.1;
    queued.deceleration = 0.1;
    queued.jerk = 0.1;
    queued.buffer_mode = axis::BufferMode::buffered;
    const rt::Result<std::uint32_t> queued_motion = axis.submit(queued);
    if (!queued_motion)
        return fail("flying_switch: queued motion starts");
    for (int i = 0; i < 5; ++i)
        axis.cycle();
    const std::uint32_t command_id = axis.snapshot().active_command_id;
    const double velocity_before = axis.snapshot().command_velocity;
    fb::FbStepReferenceFlyingSwitch flying;
    flying.axis_ref = &axis;
    flying.reference_signal.input = 0;
    flying.execute = true;
    flying.switch_mode = axis::SwitchMode::rising_edge;
    flying.set_position = 100.0;
    flying.call();
    axis.set_digital_input(0, true);
    axis.cycle();
    flying.call();
    if (!flying.outputs.done || flying.outputs.error ||
        axis.snapshot().active_command_id != command_id ||
        axis.snapshot().command_velocity != velocity_before)
    {
        return fail("flying_switch: capture keeps command");
    }
    const double shifted = axis.snapshot().command_position;
    axis.cycle();
    if (!near(shifted, 100.0, 1e-12) || !std::isfinite(axis.snapshot().command_position) ||
        std::fabs(axis.snapshot().command_position - shifted) > 0.2 + 1e-9 ||
        axis.snapshot().active_command_id != command_id)
    {
        return fail("flying_switch: replanned profile stays continuous");
    }
    for (int i = 0; i < 3000 && axis.snapshot().active_command_id != 0; ++i)
        axis.cycle();
    if (!near(axis.snapshot().command_position, 20.0, 1e-6) ||
        axis.snapshot().last_completed_command_id != queued_motion.value())
    {
        return fail("flying_switch: absolute targets remain unchanged");
    }
    std::printf("  PASS flying_switch_preserves_motion\n");
    return 0;
}

int check_flying_pulse_and_abort()
{
    axis::AxisModel axis;
    axis.set_power(true);
    if (!submit_takeover(axis, 10.0))
        return fail("flying_pulse: motion starts");
    axis.cycle();
    fb::FbStepReferenceFlyingRefPulse pulse;
    pulse.axis_ref = &axis;
    pulse.reference_signal.input = 0;
    pulse.execute = true;
    pulse.reference_signal.input = 1;
    pulse.set_position = 20.0;
    pulse.call();
    if (!pulse.outputs.busy)
        return fail("flying_pulse: busy");

    fb::FbAbortPassiveHoming abort;
    abort.axis_ref = &axis;
    abort.execute = true;
    abort.call();
    pulse.call();
    if (!abort.outputs.done || !pulse.outputs.command_aborted ||
        axis.snapshot().active_command_id == 0)
    {
        return fail("flying_pulse: abort session only");
    }
    std::printf("  PASS flying_pulse_and_abort\n");
    return 0;
}

int check_flying_rejections_and_takeover()
{
    axis::AxisModel idle;
    idle.set_power(true);
    fb::FbStepReferenceFlyingSwitch no_motion;
    no_motion.axis_ref = &idle;
    no_motion.reference_signal.input = 0;
    no_motion.execute = true;
    no_motion.call();
    if (!no_motion.outputs.error ||
        no_motion.outputs.error_id != rt::ErrorCode::precondition_failed)
    {
        return fail("flying_switch: idle rejected");
    }

    axis::AxisModel zero_velocity;
    zero_velocity.set_power(true);
    if (!submit_takeover(zero_velocity, 10.0))
        return fail("flying_switch: zero setup");
    fb::FbStepReferenceFlyingSwitch directional;
    directional.axis_ref = &zero_velocity;
    directional.reference_signal.input = 0;
    directional.execute = true;
    directional.switch_mode = axis::SwitchMode::edge_positive;
    directional.call();
    if (!directional.outputs.error ||
        directional.outputs.error_id != rt::ErrorCode::precondition_failed)
    {
        return fail("flying_switch: zero velocity rejected");
    }

    axis::AxisModel takeover_axis;
    takeover_axis.set_power(true);
    if (!submit_takeover(takeover_axis, 10.0))
        return fail("flying_switch: takeover setup");
    takeover_axis.cycle();
    fb::FbStepReferenceFlyingRefPulse first;
    first.axis_ref = &takeover_axis;
    first.reference_signal.input = 0;
    first.execute = true;
    first.call();
    fb::FbStepReferenceFlyingRefPulse second;
    second.axis_ref = &takeover_axis;
    second.reference_signal.input = 0;
    second.execute = true;
    second.call();
    first.call();
    if (!first.outputs.command_aborted || !second.outputs.busy)
    {
        return fail("flying_pulse: second owner takes over");
    }
    std::printf("  PASS flying_rejections_and_takeover\n");
    return 0;
}

int check_passive_homing_rejects_unsupported_buffer_mode()
{
    axis::AxisModel axis;
    axis.set_power(true);
    if (!submit_takeover(axis, 1.0))
        return fail("passive unsupported buffer setup");
    axis.cycle();
    fb::FbStepReferenceFlyingRefPulse step;
    step.axis_ref = &axis;
    step.buffer_mode = axis::BufferMode::buffered;
    step.execute = true;
    step.call();
    if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::unsupported)
        return fail("passive homing rejects unsupported buffer mode");
    return 0;
}

int check_passive_homing_rejects_null_axis()
{
    fb::FbStepReferenceFlyingSwitch step;
    step.execute = true;
    step.call();
    if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::invalid_argument)
        return fail("passive homing rejects null axis");
    return 0;
}

int check_passive_homing_low_execute_done_is_one_cycle()
{
    axis::AxisModel axis;
    axis.set_power(true);
    if (!submit_takeover(axis, 10.0))
        return fail("passive low execute done motion setup");
    axis.cycle();
    fb::FbStepReferenceFlyingRefPulse step;
    step.axis_ref = &axis;
    step.reference_signal.input = 0;
    step.execute = true;
    step.call();
    step.execute = false;
    step.call();
    axis.set_digital_input(0, true);
    axis.cycle();
    step.call();
    if (!step.outputs.done || step.outputs.error)
        return fail("passive low execute done terminal");

    step.call();
    if (!outputs_cleared(step.outputs))
        return fail("passive low execute done is one cycle");
    return 0;
}

int check_passive_homing_low_execute_aborted_is_one_cycle()
{
    axis::AxisModel axis;
    axis.set_power(true);
    if (!submit_takeover(axis, 10.0))
        return fail("passive low execute aborted motion setup");
    axis.cycle();
    fb::FbStepReferenceFlyingRefPulse step;
    step.axis_ref = &axis;
    step.reference_signal.input = 0;
    step.execute = true;
    step.call();
    if (!step.outputs.busy || step.outputs.error)
        return fail("passive low execute aborted owner setup");
    step.execute = false;
    step.call();
    if (!step.outputs.busy || step.outputs.error || step.outputs.command_aborted)
        return fail("passive low execute aborted retains owner");
    fb::FbAbortPassiveHoming abort;
    abort.axis_ref = &axis;
    abort.execute = true;
    abort.call();
    step.call();
    if (!step.outputs.command_aborted)
        return fail("passive low execute aborted terminal");

    step.call();
    if (!outputs_cleared(step.outputs))
        return fail("passive low execute aborted is one cycle");
    return 0;
}

int check_passive_homing_low_execute_error_is_one_cycle()
{
    axis::AxisModel axis;
    axis.set_power(true);
    if (!submit_takeover(axis, 10.0))
        return fail("passive low execute error motion setup");
    axis.cycle();
    fb::FbStepReferenceFlyingRefPulse step;
    step.axis_ref = &axis;
    step.reference_signal.input = 0;
    step.time_limit = 1;
    step.execute = true;
    step.call();
    if (!step.outputs.busy || step.outputs.error)
        return fail("passive low execute error owner setup");
    step.execute = false;
    for (int cycle = 0; cycle < 4 && !step.outputs.error; ++cycle)
        step.call();
    if (!step.outputs.error || step.outputs.error_id != rt::ErrorCode::out_of_range)
        return fail("passive low execute error terminal");

    step.call();
    if (!outputs_cleared(step.outputs))
        return fail("passive low execute error is one cycle");
    return 0;
}

int check_abort_passive_homing_null_axis_and_falling_edge()
{
    fb::FbAbortPassiveHoming abort;
    abort.execute = true;
    abort.call();
    if (!abort.outputs.error || abort.outputs.error_id != rt::ErrorCode::invalid_argument)
        return fail("abort passive homing rejects null axis");

    abort.execute = false;
    abort.call();
    if (!outputs_cleared(abort.outputs))
        return fail("abort passive homing falling edge clears error");
    return 0;
}

int check_flying_directional_edge_matrix()
{
    struct EdgeCase // NOLINT(clang-analyzer-optin.performance.Padding)
    {
        axis::SwitchMode mode;
        double target;
        bool capture_on_rising;
    };
    const EdgeCase cases[] = {
        {axis::SwitchMode::edge_positive, 10.0, true},
        {axis::SwitchMode::edge_positive, -10.0, false},
        {axis::SwitchMode::edge_negative, -10.0, true},
        {axis::SwitchMode::edge_negative, 10.0, false},
    };
    for (const EdgeCase &edge : cases)
    {
        axis::AxisModel axis;
        axis.set_power(true);
        const rt::Result<std::uint32_t> motion = submit_takeover(axis, edge.target);
        if (!motion)
            return fail("flying_switch: directional motion setup");
        axis.cycle();
        if ((edge.target > 0.0 && axis.snapshot().actual_velocity <= 0.0) ||
            (edge.target < 0.0 && axis.snapshot().actual_velocity >= 0.0))
        {
            return fail("flying_switch: directional velocity setup");
        }

        fb::FbStepReferenceFlyingSwitch flying;
        flying.axis_ref = &axis;
        flying.reference_signal.input = 0;
        flying.execute = true;
        flying.switch_mode = edge.mode;
        flying.set_position = axis.snapshot().actual_position;
        flying.call();
        axis.set_digital_input(0, true);
        axis.cycle();
        flying.call();
        if (!edge.capture_on_rising)
        {
            if (flying.outputs.done || !flying.outputs.busy)
            {
                return fail("flying_switch: directional rising ignored");
            }
            axis.set_digital_input(0, false);
            axis.cycle();
            flying.call();
        }
        if (!flying.outputs.done || flying.outputs.error || flying.outputs.command_aborted ||
            axis.snapshot().active_command_id != motion.value())
        {
            return fail("flying_switch: directional edge capture");
        }
    }
    std::printf("  PASS flying_directional_edge_matrix\n");
    return 0;
}

int check_flying_level_and_falling_modes()
{
    const axis::SwitchMode modes[] = {
        axis::SwitchMode::on,
        axis::SwitchMode::off,
        axis::SwitchMode::falling_edge,
    };
    for (axis::SwitchMode mode : modes)
    {
        axis::AxisModel axis;
        axis.set_power(true);
        if (mode != axis::SwitchMode::on)
            axis.set_digital_input(0, true);
        const rt::Result<std::uint32_t> motion = submit_takeover(axis, 10.0);
        if (!motion)
            return fail("flying_switch: level mode motion setup");
        axis.cycle();
        fb::FbStepReferenceFlyingSwitch flying;
        flying.axis_ref = &axis;
        flying.reference_signal.input = 0;
        flying.execute = true;
        flying.switch_mode = mode;
        flying.set_position = axis.snapshot().actual_position;
        flying.call();
        if (mode == axis::SwitchMode::on)
        {
            if (flying.outputs.done)
                return fail("flying_switch: on waits for high");
            axis.set_digital_input(0, true);
        }
        else
        {
            if (mode == axis::SwitchMode::falling_edge && flying.outputs.done)
            {
                return fail("flying_switch: falling waits for edge");
            }
            axis.set_digital_input(0, false);
        }
        axis.cycle();
        flying.call();
        if (!flying.outputs.done || flying.outputs.error || flying.outputs.command_aborted ||
            axis.snapshot().active_command_id != motion.value())
        {
            return fail("flying_switch: level mode capture");
        }
    }
    std::printf("  PASS flying_level_and_falling_modes\n");
    return 0;
}

int check_passive_homing_validation_matrix()
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const auto rejects_double = [](double fb::PassiveHomingFb::*member, double value)
    {
        axis::AxisModel axis;
        axis.set_power(true);
        const axis::AxisSnapshot before = axis.snapshot();
        fb::FbStepReferenceFlyingRefPulse step;
        step.axis_ref = &axis;
        step.execute = true;
        step.*member = value;
        step.call();
        return step.outputs.error && step.outputs.error_id == rt::ErrorCode::invalid_argument &&
               !step.outputs.busy && !step.outputs.active && same_snapshot(before, axis.snapshot());
    };
    if (!rejects_double(&fb::PassiveHomingFb::set_position, nan) ||
        !rejects_double(&fb::PassiveHomingFb::distance_limit, nan) ||
        !rejects_double(&fb::PassiveHomingFb::distance_limit, -1.0))
    {
        return fail("passive homing validation matrix is atomic");
    }
    {
        axis::AxisModel axis;
        axis.set_power(true);
        const axis::AxisSnapshot before = axis.snapshot();
        fb::FbStepReferenceFlyingRefPulse step;
        step.axis_ref = &axis;
        step.execute = true;
        step.time_limit = -1;
        step.call();
        if (!step.outputs.error || !same_snapshot(before, axis.snapshot()))
        {
            return fail("passive homing validation matrix is atomic");
        }
    }
    {
        axis::AxisModel axis;
        axis.set_power(true);
        const axis::AxisSnapshot before = axis.snapshot();
        fb::FbStepReferenceFlyingRefPulse step;
        step.axis_ref = &axis;
        step.execute = true;
        step.reference_signal.input = axis::AxisModel::DigitalInputCount;
        step.call();
        if (!step.outputs.error || !same_snapshot(before, axis.snapshot()))
        {
            return fail("passive homing validation matrix is atomic");
        }
    }
    std::printf("  PASS passive_homing_validation_matrix\n");
    return 0;
}

int check_flying_initial_level_and_soft_limit()
{
    axis::AxisModel axis;
    axis.set_digital_input(0, true);
    axis::MotionLimits limits{};
    limits.max_velocity = 10.0;
    limits.max_acceleration = 10.0;
    limits.max_deceleration = 10.0;
    limits.max_jerk = 10.0;
    limits.max_position = 20.0;
    limits.max_position_enabled = true;
    if (axis.configure_limits(limits) != rt::ErrorCode::ok)
    {
        return fail("flying_switch: soft limit setup");
    }
    axis.set_power(true);
    if (!submit_takeover(axis, 10.0))
        return fail("flying_switch: initial level setup");
    axis.cycle();
    fb::FbStepReferenceFlyingSwitch flying;
    flying.axis_ref = &axis;
    flying.reference_signal.input = 0;
    flying.execute = true;
    flying.switch_mode = axis::SwitchMode::rising_edge;
    flying.set_position = 100.0;
    flying.call();
    axis.cycle();
    flying.call();
    if (flying.outputs.done || !flying.outputs.busy)
    {
        return fail("flying_switch: initial high does not capture");
    }
    axis.set_digital_input(0, false);
    axis.cycle();
    flying.call();
    axis.set_digital_input(0, true);
    axis.cycle();
    const axis::AxisSnapshot before = axis.snapshot();
    flying.call();
    if (!flying.outputs.error || axis.status() != axis::AxisStatus::errorstop ||
        axis.snapshot().command_position != before.command_position)
    {
        return fail("flying_switch: soft limit shift rejected atomically");
    }

    axis::AxisModel empty;
    fb::FbAbortPassiveHoming abort;
    abort.axis_ref = &empty;
    abort.execute = true;
    abort.call();
    if (!abort.outputs.error || abort.outputs.error_id != rt::ErrorCode::precondition_failed)
    {
        return fail("abort_passive: empty session rejected");
    }
    std::printf("  PASS flying_initial_level_and_soft_limit\n");
    return 0;
}

int check_homing_branch_coverage_extensions()
{
    const double nan = std::numeric_limits<double>::quiet_NaN();

    // 1. FbHomeDirect: steady-high (!rising), NaN set_position, unsupported buffer_mode
    {
        axis::AxisModel axis;
        axis.set_power(true);
        fb::FbHomeDirect direct;
        direct.axis_ref = &axis;
        direct.set_position = 5.0;
        direct.execute = true;
        direct.call();
        direct.call(); // steady high (!rising)
        if (!direct.outputs.done || direct.outputs.error)
        {
            return fail("ext: home_direct steady high");
        }
        direct.execute = false;
        direct.call();

        direct.set_position = nan;
        direct.execute = true;
        direct.call();
        if (!direct.outputs.error || direct.outputs.error_id != rt::ErrorCode::invalid_argument)
        {
            return fail("ext: home_direct NaN position");
        }
        direct.execute = false;
        direct.call();

        direct.set_position = 1.0;
        direct.buffer_mode = axis::BufferMode::buffered;
        direct.execute = true;
        direct.call();
        if (!direct.outputs.error || direct.outputs.error_id != rt::ErrorCode::unsupported)
        {
            return fail("ext: home_direct unsupported buffer mode");
        }
    }

    // 2. FbFinishHoming: buffered park, remaining invalid params, errorstop no-park
    {
        axis::AxisModel axis;
        axis.set_power(true);
        if (!submit_takeover(axis, 0.5))
        {
            return fail("ext: finish_homing buffered setup");
        }
        axis.cycle();

        fb::FbFinishHoming fin;
        fin.axis_ref = &axis;
        fin.distance = 0.5;
        fin.velocity = 0.2;
        fin.acceleration = 0.1;
        fin.deceleration = 0.1;
        fin.jerk = 0.1;
        fin.buffer_mode = axis::BufferMode::buffered;
        fin.execute = true;
        fin.call(); // queued (active == false, done == false)
        if (!fin.outputs.busy || fin.outputs.active || fin.outputs.error)
        {
            return fail("ext: finish_homing buffered queued");
        }
        for (int i = 0; i < 2000 && !fin.outputs.done; ++i)
        {
            axis.cycle();
            fin.call();
        }
        if (!fin.outputs.done || !axis.snapshot().homed)
        {
            return fail("ext: finish_homing buffered completes");
        }

        // Buffered park that completes before fin.call() is polled while active -> hits
        // !homed_applied_ && !outputs.active && outputs.done (L143)
        {
            axis::AxisModel ax_fast;
            ax_fast.set_power(true);
            (void)submit_takeover(ax_fast, 0.1);
            ax_fast.cycle();
            fb::FbFinishHoming fin_fast;
            fin_fast.axis_ref = &ax_fast;
            fin_fast.distance = 0.1;
            fin_fast.velocity = 0.5;
            fin_fast.acceleration = 0.5;
            fin_fast.deceleration = 0.5;
            fin_fast.jerk = 0.5;
            fin_fast.buffer_mode = axis::BufferMode::buffered;
            fin_fast.execute = true;
            fin_fast.call(); // queued
            for (int i = 0; i < 200; ++i)
            {
                ax_fast.cycle(); // runs both moves to completion before polling fin_fast
            }
            fin_fast.call(); // observes done directly while !active
            if (!fin_fast.outputs.done || !ax_fast.snapshot().homed)
            {
                return fail("ext: finish_homing buffered direct done");
            }
        }

        // Remaining invalid parameter branches (velocity <= 0, NaN accel, decel <= 0, NaN jerk)
        const auto bad_fin = [&](double v, double a, double d, double j)
        {
            axis::AxisModel ax;
            ax.set_power(true);
            fb::FbFinishHoming f;
            f.axis_ref = &ax;
            f.distance = 1.0;
            f.velocity = v;
            f.acceleration = a;
            f.deceleration = d;
            f.jerk = j;
            f.execute = true;
            f.call();
            return f.outputs.error && f.outputs.error_id == rt::ErrorCode::invalid_argument;
        };
        if (!bad_fin(0.0, 1.0, 1.0, 1.0) || !bad_fin(1.0, nan, 1.0, 1.0) ||
            !bad_fin(1.0, 1.0, 0.0, 1.0) || !bad_fin(1.0, 1.0, 1.0, nan))
        {
            return fail("ext: finish_homing invalid params");
        }

        // No-park finish_homing_now() failure on errorstop axis
        axis::AxisModel err_ax;
        err_ax.set_power(true);
        err_ax.trigger_error();
        fb::FbFinishHoming fin_err;
        fin_err.axis_ref = &err_ax;
        fin_err.distance = 0.0;
        fin_err.execute = true;
        fin_err.call();
        if (!fin_err.outputs.error)
        {
            return fail("ext: finish_homing no-park errorstop");
        }
    }

    // 3. HomingSearchFb: queued_escape, escape precondition/submit/takeover/timeout/search-fail
    {
        // Queued escape on FbStepLimitSwitch (buffered behind active move, already on +limit)
        axis::AxisModel axis;
        axis.set_power(true);
        axis::AxisModel::AxisInfoInputs info = axis.axis_info_inputs();
        info.limit_switch_pos = true;
        axis.set_axis_info_inputs(info);
        if (!submit_takeover(axis, 0.3))
        {
            return fail("ext: queued_escape setup move");
        }
        axis.cycle();

        fb::FbStepLimitSwitch lim;
        lim.axis_ref = &axis;
        lim.velocity = 0.05;
        lim.direction = axis::HomeDirection::positive;
        lim.buffer_mode = axis::BufferMode::buffered;
        lim.execute = true;
        lim.call();
        if (!lim.outputs.busy || lim.outputs.active || lim.outputs.error)
        {
            return fail("ext: queued_escape pending");
        }
        bool cleared = false;
        bool retriggered = false;
        for (int i = 0; i < 4000 && !lim.outputs.done && !lim.outputs.error; ++i)
        {
            axis.cycle();
            lim.call();
            if (lim.outputs.active && !cleared && axis.snapshot().command_position < 0.1)
            {
                info.limit_switch_pos = false;
                axis.set_axis_info_inputs(info);
                cleared = true;
            }
            else if (cleared && !retriggered && axis.snapshot().command_position > 0.2)
            {
                info.limit_switch_pos = true;
                axis.set_axis_info_inputs(info);
                retriggered = true;
            }
        }
        if (!lim.outputs.done || lim.outputs.error)
        {
            return fail("ext: queued_escape completes");
        }
        lim.execute = false;
        lim.call();
        if (!outputs_cleared(lim.outputs))
        {
            return fail("ext: search done clears on falling edge");
        }
    }

    {
        // start_escape precondition failure (errorstop) and submit failure (unpowered)
        axis::AxisModel err_ax;
        err_ax.set_power(true);
        axis::AxisModel::AxisInfoInputs info = err_ax.axis_info_inputs();
        info.limit_switch_pos = true;
        err_ax.set_axis_info_inputs(info);
        err_ax.trigger_error();
        fb::FbStepLimitSwitch lim_err;
        lim_err.axis_ref = &err_ax;
        lim_err.execute = true;
        lim_err.call();
        if (!lim_err.outputs.error)
        {
            return fail("ext: start_escape errorstop");
        }

        axis::AxisModel off_ax;
        off_ax.set_axis_info_inputs(info);
        fb::FbStepLimitSwitch lim_off;
        lim_off.axis_ref = &off_ax;
        lim_off.execute = true;
        lim_off.call();
        if (!lim_off.outputs.error)
        {
            return fail("ext: start_escape unpowered");
        }
    }

    {
        // Phase::escaping takeover, timeout, and start_search failure when exiting escape
        axis::AxisModel ax1;
        ax1.set_power(true);
        axis::AxisModel::AxisInfoInputs info = ax1.axis_info_inputs();
        info.limit_switch_pos = true;
        ax1.set_axis_info_inputs(info);
        fb::FbStepLimitSwitch l1;
        l1.axis_ref = &ax1;
        l1.velocity = 0.05;
        l1.execute = true;
        l1.call();
        ax1.cycle();
        if (!submit_takeover(ax1, 2.0))
        {
            return fail("ext: escaping takeover submit");
        }
        l1.call();
        if (!aborted_without_revival(l1.outputs))
        {
            return fail("ext: escaping takeover aborts");
        }

        axis::AxisModel ax2;
        ax2.set_power(true);
        ax2.set_axis_info_inputs(info);
        fb::FbStepLimitSwitch l2;
        l2.axis_ref = &ax2;
        l2.velocity = 0.05;
        l2.time_limit = 2;
        l2.execute = true;
        l2.call();
        for (int i = 0; i < 10 && !l2.outputs.error; ++i)
        {
            ax2.cycle();
            l2.call();
        }
        if (!l2.outputs.error || l2.outputs.error_id != rt::ErrorCode::out_of_range)
        {
            return fail("ext: escaping timeout");
        }

        // Disable positive feed enable while escaping negatively so start_search(+1) fails
        axis::AxisModel ax3;
        ax3.set_power(true, false, true);
        ax3.set_axis_info_inputs(info);
        fb::FbStepLimitSwitch l3;
        l3.axis_ref = &ax3;
        l3.velocity = 0.05;
        l3.direction = axis::HomeDirection::positive;
        l3.execute = true;
        l3.call(); // escaping in negative direction (allowed)
        ax3.cycle();
        info.limit_switch_pos = false;
        ax3.set_axis_info_inputs(info);
        l3.call(); // tries start_search in +direction -> fails
        if (!l3.outputs.error || l3.outputs.error_id != rt::ErrorCode::precondition_failed)
        {
            return fail("ext: escaping -> start_search failure");
        }
    }

    // 4. Probe stolen during searching (hits L377, L497, L498, L515), reverse_on_limit_
    //    with pos & neg limit and failed escape (L386, L387, L397), halting/positioning
    //    power-off abort (L422, L451), move_absolute fail (L437), set_position fail (L457, L460)
    {
        axis::AxisModel ax;
        ax.set_power(true);
        fb::FbStepReferencePulse pulse;
        pulse.axis_ref = &ax;
        pulse.velocity = 0.05;
        pulse.reference_signal.input = 0;
        pulse.execute = true;
        pulse.call();
        ax.cycle();
        // Externally abort trigger -> probe_command_id becomes 0 while velocity cmd is still active
        ax.abort_trigger(0);
        pulse.call();
        if (!aborted_without_revival(pulse.outputs))
        {
            return fail("ext: stolen probe aborts ref pulse and halts");
        }
    }

    {
        // FbStepAbsoluteSwitch reverse_on_limit_ with limit_switch_pos (succeeds, L386/L397)
        // and with limit_switch_neg + disabled negative feed (escape fails)
        axis::AxisModel ax_ok;
        ax_ok.set_power(true);
        fb::FbStepAbsoluteSwitch sw_ok;
        sw_ok.axis_ref = &ax_ok;
        sw_ok.velocity = 0.05;
        sw_ok.direction = axis::HomeDirection::positive;
        sw_ok.buffer_mode = axis::BufferMode::buffered; // hits L721 false & L220
        sw_ok.reference_signal.input = 0;
        sw_ok.execute = true;
        sw_ok.call();
        ax_ok.cycle();
        axis::AxisModel::AxisInfoInputs info_ok = ax_ok.axis_info_inputs();
        info_ok.limit_switch_pos = true;
        ax_ok.set_axis_info_inputs(info_ok);
        sw_ok.call(); // reverse_on_limit_ via limit_switch_pos -> starts escape cleanly
        if (!sw_ok.outputs.busy || sw_ok.outputs.error)
        {
            return fail("ext: abs_switch reverse_on_limit pos starts escape");
        }

        axis::AxisModel ax;
        ax.set_power(true, true, false); // + allowed, - disabled
        fb::FbStepAbsoluteSwitch sw;
        sw.axis_ref = &ax;
        sw.velocity = 0.05;
        sw.direction = axis::HomeDirection::positive;
        sw.reference_signal.input = 0;
        sw.execute = true;
        sw.call();
        ax.cycle();
        axis::AxisModel::AxisInfoInputs info = ax.axis_info_inputs();
        info.limit_switch_neg = true;
        ax.set_axis_info_inputs(info);
        sw.call(); // hits reverse_on_limit_ via limit_switch_neg, tries escape in -dir -> fails
        if (!sw.outputs.error || sw.outputs.error_id != rt::ErrorCode::precondition_failed)
        {
            return fail("ext: abs_switch reverse_on_limit neg & escape failure");
        }
    }

    {
        // Halting power-off abort (active_command_id == 0 && last_completed != phase_command_id_)
        // and positioning power-off abort, plus set_position_enabled = false and set_position fail
        auto run_to_halting = [](axis::AxisModel &ax, fb::FbStepAbsoluteSwitch &sw)
        {
            ax.set_power(true);
            sw.axis_ref = &ax;
            sw.velocity = 0.05;
            sw.reference_signal.input = 0;
            sw.execute = true;
            sw.call();
            for (int i = 0; i < 10; ++i)
            {
                ax.cycle();
                sw.call();
            }
            ax.set_digital_input(0, true);
            ax.cycle();
            sw.call(); // enters halting
        };

        axis::AxisModel ax_halt;
        fb::FbStepAbsoluteSwitch sw_halt;
        run_to_halting(ax_halt, sw_halt);
        ax_halt.set_power(false);
        sw_halt.call();
        if (!aborted_without_revival(sw_halt.outputs))
        {
            return fail("ext: halting power-off aborts");
        }

        // Halting completes -> move_absolute fails when reverse feed is disabled
        axis::AxisModel ax_mov;
        ax_mov.set_power(true, true, false); // + enabled, - disabled
        fb::FbStepAbsoluteSwitch sw_mov;
        sw_mov.axis_ref = &ax_mov;
        sw_mov.velocity = 0.05;
        sw_mov.reference_signal.input = 0;
        sw_mov.execute = true;
        sw_mov.call();
        for (int i = 0; i < 20; ++i)
        {
            ax_mov.cycle();
            sw_mov.call();
        }
        ax_mov.set_digital_input(0, true);
        ax_mov.cycle();
        sw_mov.call(); // halting
        for (int i = 0; i < 500 && !sw_mov.outputs.error && !sw_mov.outputs.done; ++i)
        {
            ax_mov.cycle();
            sw_mov.call();
        }
        if (!sw_mov.outputs.error)
        {
            return fail("ext: halting->positioning move_absolute failure");
        }

        // Positioning power-off abort
        axis::AxisModel ax_pos;
        fb::FbStepAbsoluteSwitch sw_pos;
        run_to_halting(ax_pos, sw_pos);
        // Wait for halting to finish and positioning to start
        for (int i = 0; i < 500; ++i)
        {
            const std::uint32_t before_id = ax_pos.snapshot().active_command_id;
            ax_pos.cycle();
            sw_pos.call();
            if (ax_pos.snapshot().active_command_id != 0 &&
                ax_pos.snapshot().active_command_id != before_id)
            {
                break;
            }
        }
        ax_pos.set_power(false);
        sw_pos.call();
        if (!aborted_without_revival(sw_pos.outputs))
        {
            return fail("ext: positioning power-off aborts");
        }

        // set_position_enabled = false
        axis::AxisModel ax_noset;
        fb::FbStepAbsoluteSwitch sw_noset;
        sw_noset.set_position_enabled = false;
        run_to_halting(ax_noset, sw_noset);
        for (int i = 0; i < 2000 && !sw_noset.outputs.done && !sw_noset.outputs.error; ++i)
        {
            ax_noset.cycle();
            sw_noset.call();
        }
        if (!sw_noset.outputs.done || sw_noset.outputs.error)
        {
            return fail("ext: set_position_enabled=false completes");
        }

        // set_position fails against soft limit
        axis::AxisModel ax_setfail;
        axis::MotionLimits slim{};
        slim.max_position = 5.0;
        slim.max_position_enabled = true;
        ax_setfail.configure_limits(slim);
        fb::FbStepAbsoluteSwitch sw_setfail;
        sw_setfail.set_position = 100.0;
        run_to_halting(ax_setfail, sw_setfail);
        for (int i = 0; i < 2000 && !sw_setfail.outputs.done && !sw_setfail.outputs.error; ++i)
        {
            ax_setfail.cycle();
            sw_setfail.call();
        }
        if (!sw_setfail.outputs.error || sw_setfail.outputs.error_id != rt::ErrorCode::invalid_argument)
        {
            return fail("ext: set_position soft-limit failure");
        }
    }

    // 5. SwitchMode & HomeDirection matrices across FbStepAbsoluteSwitch, FbStepLimitSwitch,
    //    FbStepReferencePulse
    {
        // FbStepAbsoluteSwitch: edge_positive/edge_negative in both + and - directions,
        // switch_positive(false), switch_negative(false/true), invalid enum values
        const axis::SwitchMode edge_modes[2] = {
            axis::SwitchMode::edge_positive, axis::SwitchMode::edge_negative};
        const axis::HomeDirection dirs[2] = {
            axis::HomeDirection::positive, axis::HomeDirection::negative};
        for (axis::SwitchMode mode : edge_modes)
        {
            for (axis::HomeDirection dir : dirs)
            {
                axis::AxisModel ax;
                ax.set_power(true);
                const bool need_falling =
                    (mode == axis::SwitchMode::edge_positive && dir == axis::HomeDirection::negative) ||
                    (mode == axis::SwitchMode::edge_negative && dir == axis::HomeDirection::positive);
                ax.set_digital_input(0, need_falling);
                fb::FbStepAbsoluteSwitch sw;
                sw.axis_ref = &ax;
                sw.velocity = 0.05;
                sw.direction = dir;
                sw.switch_mode = mode;
                sw.reference_signal.input = 0;
                sw.execute = true;
                sw.call();
                for (int i = 0; i < 2000 && !sw.outputs.done && !sw.outputs.error; ++i)
                {
                    if (i == 5)
                    {
                        ax.set_digital_input(0, !need_falling);
                    }
                    ax.cycle();
                    sw.call();
                }
                if (!sw.outputs.done || sw.outputs.error)
                {
                    return fail("ext: abs_switch edge_positive/edge_negative matrix");
                }
            }
        }

        // switch_positive with initial low, switch_negative with initial low & high
        for (bool init_level : {false, true})
        {
            for (axis::HomeDirection d :
                 {axis::HomeDirection::switch_positive, axis::HomeDirection::switch_negative})
            {
                axis::AxisModel ax;
                ax.set_power(true);
                ax.set_digital_input(0, init_level);
                fb::FbStepAbsoluteSwitch sw;
                sw.axis_ref = &ax;
                sw.velocity = 0.05;
                sw.direction = d;
                sw.switch_mode = init_level ? axis::SwitchMode::off : axis::SwitchMode::on;
                sw.reference_signal.input = 0;
                sw.execute = true;
                sw.call();
                ax.cycle();
                ax.set_digital_input(0, !init_level);
                for (int i = 0; i < 1000 && !sw.outputs.done && !sw.outputs.error; ++i)
                {
                    ax.cycle();
                    sw.call();
                }
                if (!sw.outputs.done || sw.outputs.error)
                {
                    return fail("ext: abs_switch switch_positive/negative init levels");
                }
            }
        }

        // Invalid switch_mode and invalid direction enum casts on FbStepAbsoluteSwitch
        {
            axis::AxisModel ax;
            ax.set_power(true);
            fb::FbStepAbsoluteSwitch sw1;
            sw1.axis_ref = &ax;
            sw1.reference_signal.input = 0;
            sw1.switch_mode = static_cast<axis::SwitchMode>(99);
            sw1.execute = true;
            sw1.call();
            fb::FbStepAbsoluteSwitch sw2;
            sw2.axis_ref = &ax;
            sw2.reference_signal.input = 0;
            sw2.direction = static_cast<axis::HomeDirection>(99);
            sw2.execute = true;
            sw2.call();
            if (!sw1.outputs.error || !sw2.outputs.error)
            {
                return fail("ext: abs_switch invalid enum casts");
            }
        }

        // FbStepLimitSwitch: negative direction (hits negative_limit read_signal),
        // modes on/off/falling_edge and rejected edge_positive
        {
            for (axis::SwitchMode m :
                 {axis::SwitchMode::on, axis::SwitchMode::off, axis::SwitchMode::falling_edge})
            {
                axis::AxisModel ax;
                ax.set_power(true);
                fb::FbStepLimitSwitch lim;
                lim.axis_ref = &ax;
                lim.velocity = 0.05;
                lim.direction = axis::HomeDirection::negative;
                lim.limit_switch_mode = m;
                lim.execute = true;
                lim.call();
                if (!lim.outputs.busy || lim.outputs.error)
                {
                    return fail("ext: limit_switch negative dir mode start");
                }
            }
            axis::AxisModel ax;
            ax.set_power(true);
            fb::FbStepLimitSwitch bad_lim;
            bad_lim.axis_ref = &ax;
            bad_lim.direction = axis::HomeDirection::negative;
            bad_lim.limit_switch_mode = axis::SwitchMode::edge_positive;
            bad_lim.execute = true;
            bad_lim.call();
            if (!bad_lim.outputs.error || bad_lim.outputs.error_id != rt::ErrorCode::invalid_argument)
            {
                return fail("ext: limit_switch rejects edge_positive");
            }
        }

        // FbStepReferencePulse: switch_positive/switch_negative rejected (L643, L648),
        // starting on limit_switch_pos and on limit_switch_neg (L848, L849, L850, L854)
        {
            axis::AxisModel ax;
            ax.set_power(true);
            for (axis::HomeDirection d :
                 {axis::HomeDirection::switch_positive, axis::HomeDirection::switch_negative})
            {
                fb::FbStepReferencePulse p;
                p.axis_ref = &ax;
                p.reference_signal.input = 0;
                p.direction = d;
                p.execute = true;
                p.call();
                if (!p.outputs.error || p.outputs.error_id != rt::ErrorCode::invalid_argument)
                {
                    return fail("ext: ref_pulse rejects switch_* directions");
                }
            }
            for (bool use_pos : {true, false})
            {
                axis::AxisModel ax_lim;
                ax_lim.set_power(true);
                axis::AxisModel::AxisInfoInputs info = ax_lim.axis_info_inputs();
                info.limit_switch_pos = use_pos;
                info.limit_switch_neg = !use_pos;
                ax_lim.set_axis_info_inputs(info);
                fb::FbStepReferencePulse p;
                p.axis_ref = &ax_lim;
                p.velocity = 0.05;
                p.reference_signal.input = 0;
                p.execute = true;
                p.call();
                if (!p.outputs.busy || p.outputs.error)
                {
                    return fail("ext: ref_pulse starts escape on limit switch");
                }
            }
        }
    }

    // 6. FbStepBlock: negative direction, unpowered submit fail, queued error vs queued abort,
    //    halting power-off abort, set_position soft-limit fail, falling-edge clear on aborted/error
    {
        // Negative direction + falling edge clear on error & aborted
        axis::AxisModel ax;
        fb::FbStepBlock blk_off;
        blk_off.axis_ref = &ax; // unpowered -> submit fails (L946)
        blk_off.direction = axis::HomeDirection::negative;
        blk_off.execute = true;
        blk_off.call();
        if (!blk_off.outputs.error)
        {
            return fail("ext: step_block unpowered fails");
        }
        blk_off.execute = false;
        blk_off.call();
        if (!outputs_cleared(blk_off.outputs))
        {
            return fail("ext: step_block falling edge clears error");
        }

        // Queued FbStepBlock: axis trigger_error -> command_error != ok (L983 true)
        axis::AxisModel ax_qerr;
        ax_qerr.set_power(true);
        (void)submit_takeover(ax_qerr, 5.0);
        ax_qerr.cycle();
        fb::FbStepBlock blk_qerr;
        blk_qerr.axis_ref = &ax_qerr;
        blk_qerr.buffer_mode = axis::BufferMode::buffered;
        blk_qerr.execute = true;
        blk_qerr.call();
        ax_qerr.trigger_error();
        blk_qerr.call();
        if (!blk_qerr.outputs.error)
        {
            return fail("ext: step_block queued error");
        }

        // Queued FbStepBlock: takeover -> command_error == ok -> abort (L983 false) + falling clear
        axis::AxisModel ax_qab;
        ax_qab.set_power(true);
        (void)submit_takeover(ax_qab, 5.0);
        ax_qab.cycle();
        fb::FbStepBlock blk_qab;
        blk_qab.axis_ref = &ax_qab;
        blk_qab.buffer_mode = axis::BufferMode::buffered;
        blk_qab.execute = true;
        blk_qab.call();
        (void)submit_takeover(ax_qab, 10.0);
        blk_qab.call();
        if (!aborted_without_revival(blk_qab.outputs))
        {
            return fail("ext: step_block queued abort");
        }
        blk_qab.execute = false;
        blk_qab.call();
        if (!outputs_cleared(blk_qab.outputs))
        {
            return fail("ext: step_block falling edge clears aborted");
        }

        // Halting power-off abort (L1037) and set_position soft-limit failure (L1044)
        axis::AxisModel ax_hp;
        ax_hp.set_power(true);
        fb::FbStepBlock blk_hp;
        blk_hp.axis_ref = &ax_hp;
        blk_hp.velocity = 0.5;
        blk_hp.torque_limit = 5.0;
        blk_hp.detection_velocity_limit = 0.01;
        blk_hp.detection_velocity_time = 1;
        blk_hp.execute = true;
        blk_hp.call();
        for (int i = 0; i < 10; ++i)
        {
            ax_hp.cycle();
            blk_hp.call();
        }
        ax_hp.set_actual_feedback(ax_hp.snapshot().command_position, 0.0, 0.0, 6.0);
        blk_hp.call(); // enters halting while moving at velocity 0.5
        ax_hp.set_power(false);
        blk_hp.call();
        if (!aborted_without_revival(blk_hp.outputs))
        {
            return fail("ext: step_block halting power-off aborts");
        }

        axis::AxisModel ax_sp;
        axis::MotionLimits slim{};
        slim.max_position = 5.0;
        slim.max_position_enabled = true;
        ax_sp.configure_limits(slim);
        ax_sp.set_power(true);
        fb::FbStepBlock blk_sp;
        blk_sp.axis_ref = &ax_sp;
        blk_sp.velocity = 0.05;
        blk_sp.detection_velocity_limit = 0.01;
        blk_sp.detection_velocity_time = 1;
        blk_sp.set_position_enabled = true;
        blk_sp.set_position = 100.0;
        blk_sp.execute = true;
        blk_sp.call();
        for (int i = 0; i < 500 && !blk_sp.outputs.error && !blk_sp.outputs.done; ++i)
        {
            ax_sp.cycle();
            ax_sp.set_actual_feedback(ax_sp.snapshot().command_position, 0.0, 0.0, 0.0);
            blk_sp.call();
        }
        if (!blk_sp.outputs.error || blk_sp.outputs.error_id != rt::ErrorCode::invalid_argument)
        {
            return fail("ext: step_block set_position soft-limit fail");
        }
    }

    // 7. FbStepDistanceCoded: busy bind rejection, invalid reference input, valid 2-entry map,
    //    multi-match (matches > 1 -> invalid_argument), unpowered submit fail, queued abort,
    //    halting power-off abort, set_position soft-limit fail, stolen probe release, falling clear
    {
        fb::DistanceCodeMap map2{};
        map2.count = 2;
        map2.tolerance = 0.2;
        map2.entries[0] = {1.0, 10.0};
        map2.entries[1] = {1.3, 20.0}; // |1.3 - 1.0| = 0.3 > 0.2 (valid map), overlap at 1.15!

        axis::AxisModel ax_off;
        fb::FbStepDistanceCoded dc_off;
        if (dc_off.bind_reference_signal({axis::AxisModel::DigitalInputCount}) !=
            rt::ErrorCode::invalid_argument)
        {
            return fail("ext: dc invalid reference input");
        }
        dc_off.axis_ref = &ax_off;
        dc_off.bind_distance_code_map(&map2);
        dc_off.bind_reference_signal({0});
        dc_off.execute = true;
        dc_off.call(); // unpowered -> submit fail (L1228)
        if (!dc_off.outputs.error)
        {
            return fail("ext: dc unpowered fails");
        }
        dc_off.execute = false;
        dc_off.call();
        if (!outputs_cleared(dc_off.outputs))
        {
            return fail("ext: dc falling edge clears error");
        }

        // Busy bind rejection + queued abort + falling edge clears aborted
        axis::AxisModel ax_q;
        ax_q.set_power(true);
        (void)submit_takeover(ax_q, 5.0);
        ax_q.cycle();
        fb::FbStepDistanceCoded dc_q;
        dc_q.axis_ref = &ax_q;
        dc_q.bind_distance_code_map(&map2);
        dc_q.bind_reference_signal({0});
        dc_q.buffer_mode = axis::BufferMode::buffered;
        dc_q.execute = true;
        dc_q.call();
        if (dc_q.bind_distance_code_map(&map2) != rt::ErrorCode::precondition_failed ||
            dc_q.bind_reference_signal({0}) != rt::ErrorCode::precondition_failed)
        {
            return fail("ext: dc busy bind rejected");
        }
        (void)submit_takeover(ax_q, 10.0);
        dc_q.call();
        if (!aborted_without_revival(dc_q.outputs))
        {
            return fail("ext: dc queued abort");
        }
        dc_q.execute = false;
        dc_q.call();
        if (!outputs_cleared(dc_q.outputs))
        {
            return fail("ext: dc falling edge clears aborted");
        }

        // Multi-match (matches == 2 -> invalid_argument, L1314 false)
        axis::AxisModel ax_mm;
        ax_mm.set_power(true);
        fb::FbStepDistanceCoded dc_mm;
        dc_mm.axis_ref = &ax_mm;
        dc_mm.velocity = 0.05;
        dc_mm.bind_distance_code_map(&map2);
        dc_mm.bind_reference_signal({0});
        dc_mm.execute = true;
        dc_mm.call();
        bool mark1 = false;
        double mark1_pos = 0.0;
        bool mark2 = false;
        for (int i = 0; i < 4000 && !dc_mm.outputs.error && !dc_mm.outputs.done; ++i)
        {
            if (!mark1 && ax_mm.snapshot().command_position >= 0.5)
            {
                ax_mm.set_digital_input(0, true);
                ax_mm.cycle();
                mark1_pos = ax_mm.snapshot().command_position;
                dc_mm.call();
                ax_mm.set_digital_input(0, false);
                mark1 = true;
                continue;
            }
            if (mark1 && !mark2 && ax_mm.snapshot().command_position - mark1_pos >= 1.10)
            {
                ax_mm.set_digital_input(0, true);
                ax_mm.cycle();
                dc_mm.call();
                mark2 = true;
                continue;
            }
            ax_mm.cycle();
            dc_mm.call();
        }
        if (!dc_mm.outputs.error || dc_mm.outputs.error_id != rt::ErrorCode::invalid_argument)
        {
            return fail("ext: dc multi-match returns invalid_argument");
        }

        // Halting power-off abort (L1337), soft-limit set_position fail (L1342),
        // and release_probe when probe was rearmed externally (L1374)
        fb::DistanceCodeMap map1{};
        map1.count = 1;
        map1.tolerance = 0.1;
        map1.entries[0] = {1.0, 100.0};

        auto run_dc_to_halting = [&](axis::AxisModel &ax, fb::FbStepDistanceCoded &dc)
        {
            dc.axis_ref = &ax;
            dc.velocity = 0.05;
            dc.bind_distance_code_map(&map1);
            dc.bind_reference_signal({0});
            dc.execute = true;
            dc.call();
            bool m1 = false;
            double m1_p = 0.0;
            for (int i = 0; i < 4000; ++i)
            {
                if (!m1 && ax.snapshot().command_position >= 0.3)
                {
                    ax.set_digital_input(0, true);
                    ax.cycle();
                    m1_p = ax.snapshot().command_position;
                    dc.call();
                    ax.set_digital_input(0, false);
                    m1 = true;
                    continue;
                }
                if (m1 && ax.snapshot().command_position - m1_p >= 1.0)
                {
                    ax.set_digital_input(0, true);
                    ax.cycle();
                    dc.call(); // enters halting
                    return;
                }
                ax.cycle();
                dc.call();
            }
        };

        axis::AxisModel ax_dch;
        ax_dch.set_power(true);
        fb::FbStepDistanceCoded dc_h;
        run_dc_to_halting(ax_dch, dc_h);
        ax_dch.set_power(false);
        dc_h.call();
        if (!aborted_without_revival(dc_h.outputs))
        {
            return fail("ext: dc halting power-off abort");
        }

        axis::AxisModel ax_dcs;
        axis::MotionLimits slim{};
        slim.max_position = 5.0;
        slim.max_position_enabled = true;
        ax_dcs.configure_limits(slim);
        ax_dcs.set_power(true);
        fb::FbStepDistanceCoded dc_s;
        run_dc_to_halting(ax_dcs, dc_s);
        for (int i = 0; i < 500 && !dc_s.outputs.error && !dc_s.outputs.done; ++i)
        {
            ax_dcs.cycle();
            dc_s.call();
        }
        if (!dc_s.outputs.error || dc_s.outputs.error_id != rt::ErrorCode::invalid_argument)
        {
            return fail("ext: dc set_position soft-limit fail");
        }

        // Stolen probe before abort -> release_probe does not abort rearmed probe (L1374)
        axis::AxisModel ax_dcp;
        ax_dcp.set_power(true);
        fb::FbStepDistanceCoded dc_p;
        dc_p.axis_ref = &ax_dcp;
        dc_p.velocity = 0.05;
        dc_p.bind_distance_code_map(&map1);
        dc_p.bind_reference_signal({0});
        dc_p.execute = true;
        dc_p.call();
        const auto ext_probe = ax_dcp.arm_touch_probe(0, false, 0.0, 0.0);
        (void)submit_takeover(ax_dcp, 5.0);
        dc_p.call();
        if (!aborted_without_revival(dc_p.outputs) ||
            ax_dcp.probe_command_id(0) != ext_probe.value())
        {
            return fail("ext: dc does not abort rearmed probe");
        }
    }

    // 8. FbHomeAbsolute: bind_source(nullptr), steady-high (!rising), home_direct errorstop fail
    {
        axis::AxisModel ax;
        ax.set_power(true);
        double src = 7.5;
        fb::FbHomeAbsolute ha;
        if (ha.bind_source(nullptr) != rt::ErrorCode::invalid_argument ||
            ha.bind_source(&src) != rt::ErrorCode::ok)
        {
            return fail("ext: home_absolute bind_source");
        }
        ha.axis_ref = &ax;
        ha.execute = true;
        ha.call();
        ha.call(); // steady high (!rising)
        if (!ha.outputs.done || ha.outputs.error)
        {
            return fail("ext: home_absolute steady high");
        }
        ha.execute = false;
        ha.call();

        ax.trigger_error();
        ha.execute = true;
        ha.call();
        if (!ha.outputs.error)
        {
            return fail("ext: home_absolute errorstop fail");
        }
    }

    // 9. PassiveHomingFb / FbStepReferenceFlyingSwitch / FbAbortPassiveHoming:
    //    falling-edge clear on done/aborted/error (L1491), invalid switch_mode (L1608, L1673),
    //    finish_passive_homing precondition fail after double preemption (L1566/1569/1571),
    //    and FbAbortPassiveHoming steady-high (!rising, L1709/1716)
    {
        // Falling-edge clear on done, aborted, error
        axis::AxisModel ax;
        ax.set_power(true);
        (void)submit_takeover(ax, 10.0);
        ax.cycle();
        fb::FbStepReferenceFlyingSwitch f_done;
        f_done.axis_ref = &ax;
        f_done.reference_signal.input = 0;
        f_done.switch_mode = axis::SwitchMode::on;
        f_done.set_position = 1.0;
        ax.set_digital_input(0, true);
        f_done.execute = true;
        f_done.call(); // completes while execute == true
        if (!f_done.outputs.done)
        {
            return fail("ext: passive done setup");
        }
        f_done.execute = false;
        f_done.call();
        if (!outputs_cleared(f_done.outputs))
        {
            return fail("ext: passive falling clears done");
        }

        // Falling-edge clear on error (invalid switch_mode)
        fb::FbStepReferenceFlyingSwitch f_err;
        f_err.axis_ref = &ax;
        f_err.reference_signal.input = 0;
        f_err.switch_mode = static_cast<axis::SwitchMode>(99);
        f_err.execute = true;
        f_err.call();
        if (!f_err.outputs.error || f_err.outputs.error_id != rt::ErrorCode::invalid_argument)
        {
            return fail("ext: flying switch invalid switch_mode");
        }
        f_err.execute = false;
        f_err.call();
        if (!outputs_cleared(f_err.outputs))
        {
            return fail("ext: passive falling clears error");
        }

        // Falling-edge clear on aborted + FbAbortPassiveHoming steady high
        ax.set_digital_input(0, false);
        fb::FbStepReferenceFlyingSwitch f_ab;
        f_ab.axis_ref = &ax;
        f_ab.reference_signal.input = 0;
        f_ab.switch_mode = axis::SwitchMode::rising_edge;
        f_ab.execute = true;
        f_ab.call();
        fb::FbAbortPassiveHoming ab;
        ab.axis_ref = &ax;
        ab.execute = true;
        ab.call();
        ab.call(); // steady high (!rising)
        if (!ab.outputs.done || ab.outputs.error)
        {
            return fail("ext: abort_passive steady high");
        }
        f_ab.call();
        if (!aborted_without_revival(f_ab.outputs))
        {
            return fail("ext: passive aborted setup");
        }
        f_ab.execute = false;
        f_ab.call();
        if (!outputs_cleared(f_ab.outputs))
        {
            return fail("ext: passive falling clears aborted");
        }

        // Double preemption so owner1 is no longer passive_homing_aborted_id_ nor passive_homing_id_:
        // when owner1 triggers, set_position_on_the_fly succeeds but finish_passive_homing fails!
        axis::AxisModel ax3;
        ax3.set_power(true);
        (void)submit_takeover(ax3, 10.0);
        ax3.cycle();
        fb::FbStepReferenceFlyingSwitch o1, o2, o3;
        o1.axis_ref = &ax3; o1.reference_signal.input = 0; o1.switch_mode = axis::SwitchMode::rising_edge; o1.execute = true; o1.call();
        o2.axis_ref = &ax3; o2.reference_signal.input = 1; o2.switch_mode = axis::SwitchMode::rising_edge; o2.execute = true; o2.call();
        o3.axis_ref = &ax3; o3.reference_signal.input = 2; o3.switch_mode = axis::SwitchMode::rising_edge; o3.execute = true; o3.call();
        ax3.set_digital_input(0, true);
        ax3.cycle();
        o1.call();
        if (!o1.outputs.error || o1.outputs.error_id != rt::ErrorCode::precondition_failed)
        {
            return fail("ext: passive stale owner finish_passive_homing fails");
        }

        // Null axis idle call on passive FBs (L1537, L1624)
        fb::FbStepReferenceFlyingRefPulse null_pulse;
        null_pulse.call();
        fb::FbStepReferenceFlyingSwitch null_sw;
        null_sw.call();
        if (null_pulse.outputs.error || null_sw.outputs.error)
        {
            return fail("ext: passive idle null axis is no-op");
        }
    }

    std::printf("  PASS homing_branch_coverage_extensions\n");
    return 0;
}

} // anonymous namespace

int main()
{
    std::printf("Part 5 homing tests\n");
    int failures = 0;
    failures += check_step_direct_basic();
    failures += check_step_direct_null_axis();
    failures += check_step_direct_aborting_takeover();
    failures += check_step_direct_rejects_errorstop_until_reset();
    failures += check_step_direct_rejects_active_group_member();
    failures += check_step_direct_group_binding_lifetime();
    failures += check_finish_homing_no_park();
    failures += check_finish_homing_with_park();
    failures += check_finish_homing_null_axis();
    failures += check_finish_homing_rejects_unsupported_buffer_mode();
    failures += check_finish_homing_clears_done_on_falling_edge();
    failures += check_finish_homing_rejects_invalid_park_atomically();
    failures += check_finish_homing_rejects_soft_limit_park_atomically();
    failures += check_finish_homing_rejects_unpowered_and_errorstop_atomically();
    failures += check_finish_homing_rejects_active_group_member_atomically();
    failures += check_step_abs_switch_basic();
    failures += check_step_abs_switch_escape();
    failures += check_search_validation_errors();
    failures += check_search_validation_matrix();
    failures += check_search_fbs_reject_unsupported_buffer_mode();
    failures += check_search_error_clears_on_falling_edge();
    failures += check_search_aborted_clears_on_falling_edge();
    failures += check_search_low_execute_error_is_one_cycle();
    failures += check_search_buffered_queue_activates_without_early_probe();
    failures += check_search_buffered_queue_reports_abort();
    failures += check_search_start_errors();
    failures += check_search_step_group_guard();
    failures += check_search_axis_error_and_reset();
    failures += check_abs_switch_escape_takeover();
    failures += check_limit_switch_search_takeover();
    failures += check_ref_pulse_halting_takeover();
    failures += check_ref_pulse_positioning_takeover();
    failures += check_search_falling_edge_stops_motion();
    failures += check_search_does_not_abort_rearmed_probe();
    failures += check_homing_soft_limit_lifecycle();
    failures += check_step_limit_switch_basic();
    failures += check_step_limit_switch_already_triggered();
    failures += check_step_ref_pulse_basic();
    failures += check_step_timeout();
    failures += check_step_distance_limit();
    failures += check_homed_lifecycle();
    failures += check_full_homing_sequence();
    failures += check_step_block_feedback_hold_and_position();
    failures += check_step_block_zero_hold_and_bridge();
    failures += check_step_block_invalid_inputs_atomic();
    failures += check_step_block_validation_matrix();
    failures += check_step_block_limits();
    failures += check_step_block_takeover();
    failures += check_step_block_rejects_unsupported_buffer_mode();
    failures += check_step_block_rejects_invalid_direction();
    failures += check_step_block_rejects_null_axis();
    failures += check_step_block_done_clears_on_falling_edge();
    failures += check_step_block_low_execute_error_is_one_cycle();
    failures += check_step_block_low_execute_aborted_is_one_cycle();
    failures += check_step_block_buffered_queue_activates();
    failures += check_step_distance_coded_unique_match();
    failures += check_step_distance_coded_rejects_map_ambiguity();
    failures += check_step_distance_coded_map_validation_matrix();
    failures += check_step_distance_coded_reverse_and_no_match();
    failures += check_step_distance_coded_cancel_and_takeover();
    failures += check_step_distance_coded_input_validation_matrix();
    failures += check_step_distance_coded_rejects_unsupported_buffer_mode();
    failures += check_step_distance_coded_rejects_invalid_direction();
    failures += check_step_distance_coded_rejects_null_axis();
    failures += check_step_distance_coded_low_execute_aborted_is_one_cycle();
    failures += check_step_distance_coded_buffered_queue_activates();
    failures += check_distance_coded_and_passive_limits();
    failures += check_home_absolute_source_contract();
    failures += check_home_absolute_rejects_missing_and_nonfinite();
    failures += check_home_absolute_zero_and_active_takeover();
    failures += check_home_absolute_rejects_unsupported_buffer_mode();
    failures += check_home_absolute_rejects_null_axis();
    failures += check_home_absolute_clears_done_on_falling_edge();
    failures += check_flying_switch_preserves_motion();
    failures += check_flying_pulse_and_abort();
    failures += check_flying_rejections_and_takeover();
    failures += check_passive_homing_rejects_unsupported_buffer_mode();
    failures += check_passive_homing_rejects_null_axis();
    failures += check_passive_homing_low_execute_done_is_one_cycle();
    failures += check_passive_homing_low_execute_aborted_is_one_cycle();
    failures += check_passive_homing_low_execute_error_is_one_cycle();
    failures += check_abort_passive_homing_null_axis_and_falling_edge();
    failures += check_flying_directional_edge_matrix();
    failures += check_flying_level_and_falling_modes();
    failures += check_passive_homing_validation_matrix();
    failures += check_flying_initial_level_and_soft_limit();
    failures += check_homing_branch_coverage_extensions();
    std::printf("---\n%d failures\n", failures);
    return failures;
}
