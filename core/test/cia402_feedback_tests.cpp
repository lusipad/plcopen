#include "virtual_cia402_axis.h"

#include <cstdio>
#include <limits>

namespace
{
using namespace plcopen::core;
using test::PositionScale;
using test::Request;
using test::Result;
using test::Sample;
using test::VirtualAxis;
using test::VirtualCia402Slave;

int fail(const char *reason)
{
    std::printf("FAIL T20 %s\n", reason);
    return 1;
}

int check_counts()
{
    const PositionScale forward{4, -10};
    const PositionScale reverse{-4, 100};
    if (forward.encode(0.125) != -9 || forward.encode(-0.125) != -11 ||
        reverse.encode(2.25) != 91 || reverse.decode(91) != 2.25)
        return fail("signed scale and half-count rounding before offset");

    const PositionScale unit{1, 0};
    const PositionScale offset{1, INT32_MIN};
    if (unit.encode(INT32_MIN) != INT32_MIN || unit.encode(INT32_MAX) != INT32_MAX ||
        offset.decode(INT32_MAX) != 4294967295.0 || offset.encode(4294967295.0) != INT32_MAX ||
        unit.encode(INT32_MIN - 0.5) || unit.encode(INT32_MAX + 0.5))
        return fail("int32 boundaries");

    const auto inf = std::numeric_limits<double>::infinity();
    const auto nan = std::numeric_limits<double>::quiet_NaN();
    for (double scale : {0.0, nan, inf})
        if (PositionScale{scale, 0}.encode(0) || PositionScale{scale, 0}.decode(0))
            return fail("invalid scale");
    if (unit.encode(inf) || unit.encode(nan) || forward.encode(std::numeric_limits<double>::max()))
        return fail("non-finite position or product");
    for (int i = -100; i <= 100; ++i)
    {
        const double position = i / 13.0;
        const auto counts = reverse.encode(position);
        if (!counts)
            return fail("valid count rejected");
        const auto restored = reverse.decode(*counts);
        if (!restored || std::abs((*restored - position) * reverse.counts_per_unit) > 0.5 + 1e-12)
            return fail("round trip");
    }
    return 0;
}

void prepare(VirtualCia402Slave &drive)
{
    drive.power.initialize();
    drive.receive({0x06, 0, 0, 0, 0, 0});
    drive.receive({0x0f, 0, 14, 0, 0, 0});
}

int check_roundtrip()
{
    VirtualCia402Slave drive;
    prepare(drive);
    VirtualAxis host({4, 10});
    Sample sample{};
    sample.sequence = 100;
    if (host.stage(0) || host.step(drive, sample).sent)
        return fail("disabled host accepted a target");
    sample.sequence = 101;
    sample.csp = false;
    if (host.step(drive, sample, Request::enable).result != Result::waiting || host.stage(0) ||
        host.axis.powered())
        return fail("enable request is not a mode confirmation");
    sample.sequence = 102;
    sample.csp = true;
    const auto first = host.step(drive, sample);
    if (first.result != Result::aligned || first.sent != 14 || first.received != 14 ||
        first.status != axis::AxisStatus::standstill ||
        host.axis.snapshot().command_position != 1.0)
        return fail("first target must match nonzero feedback");

    // Same position, new sequence. One tick of lag in both directions.
    int previous = 14;
    for (int delta : {3, 3, -3, -3, 0})
    {
        ++*sample.sequence;
        if (!host.stage((previous + delta - 10) / 4.0))
            return fail("motion rejected after alignment");
        const auto r = host.step(drive, sample);
        if (r.result != Result::sent || r.sequence != r.tick + 100 || !r.sent ||
            r.received != previous || *r.sent - r.received != delta ||
            host.axis.snapshot().actual_position != (previous - 10) / 4.0)
            return fail("one-tick signed error");
        previous += delta;
        const VirtualCia402Slave::Pdo expected{0x27, 0, static_cast<std::uint8_t>(previous),
                                               0,    0, 0};
        if (drive.transmit() != expected)
            return fail("position PDO bytes");
    }
    return 0;
}
int check_confirmation()
{
    VirtualCia402Slave drive;
    drive.power.initialize();
    VirtualAxis host({1, 0});
    Sample sample{};
    sample.sequence = 1;
    if (host.step(drive, sample, Request::enable).result != Result::waiting)
        return fail("wait for actual drive status");
    sample.sequence = 2;
    auto row = host.step(drive, sample, Request::enable);
    if (row.sent || row.status != axis::AxisStatus::disabled || row.result != Result::handshake)
        return fail("repeated requests must not extend the two-tick window");
    prepare(drive);
    sample.sequence = 3;
    if (host.step(drive, sample, Request::enable).result != Result::latched)
        return fail("late confirmation must not unlock");
    VirtualAxis refused({1, 0});
    sample.denied = true;
    if (refused.step(drive, sample, Request::enable).result != Result::handshake)
        return fail("explicit refusal must immediately latch");
    return 0;
}

int check_faults()
{
    enum class Fault
    {
        duplicate,
        reversed,
        expired,
        unknown,
        link,
        wkc,
        position,
        power,
        drive,
        disabled,
        mode,
        starving,
        overflow
    };
    for (auto fault : {Fault::duplicate, Fault::reversed, Fault::expired, Fault::unknown,
                       Fault::link, Fault::wkc, Fault::position, Fault::power, Fault::drive,
                       Fault::disabled, Fault::mode, Fault::starving, Fault::overflow})
    {
        VirtualCia402Slave drive;
        prepare(drive);
        VirtualAxis host({1, 0});
        Sample sample{};
        sample.sequence = 10;
        if (host.step(drive, sample, Request::enable).result != Result::aligned)
            return fail("fault fixture alignment");
        sample.sequence = 11;
        if (host.step(drive, sample).result != Result::idle)
            return fail("standstill is not starvation");
        drive.receive({0x0f, 0, 15, 0, 0, 0});
        sample.input = true;
        sample.sequence = 12;
        sample.motion_due = true;
        if (fault != Fault::starving && !host.stage(fault == Fault::overflow ? 1e20 : 17.0))
            return fail("stage target");

        Result expected = Result::stale;
        switch (fault)
        {
        case Fault::duplicate:
            sample.sequence = 11;
            break;
        case Fault::reversed:
            sample.sequence = 9;
            break;
        case Fault::expired:
            sample.current = false;
            break;
        case Fault::unknown:
            sample.sequence.reset();
            break;
        case Fault::link:
            sample.connected = false;
            expected = Result::transport;
            break;
        case Fault::wkc:
            sample.wkc_ok = false;
            expected = Result::transport;
            break;
        case Fault::position:
            sample.position_valid = false;
            expected = Result::missing;
            break;
        case Fault::power:
            sample.power_available = false;
            expected = Result::drive;
            break;
        case Fault::drive:
            drive.power.fault_event();
            expected = Result::drive;
            break;
        case Fault::disabled:
            drive.power.command(adapters::Cia402Command::disable_voltage);
            expected = Result::drive;
            break;
        case Fault::mode:
            sample.csp = false;
            expected = Result::drive;
            break;
        case Fault::starving:
            expected = Result::starved;
            break;
        case Fault::overflow:
            expected = Result::range;
            break;
        }
        const auto row = host.step(drive, sample);
        const bool accepted = fault == Fault::starving || fault == Fault::overflow;
        if (row.sent || row.result != expected || row.status != axis::AxisStatus::errorstop ||
            host.axis.powered() || host.axis.digital_input(0).value() != accepted ||
            host.axis.snapshot().actual_position != (accepted ? 15.0 : 14.0))
        {
            std::printf("fault=%d\n", static_cast<int>(fault));
            return fail("fault reaction or feedback atomicity");
        }
    }
    return 0;
}
int check_numeric_rejection()
{
    VirtualCia402Slave drive;
    prepare(drive);
    adapters::FeedbackGuardConfig limits{};
    limits.max_position_step = 2;
    VirtualAxis host({1, 0}, limits);
    Sample sample{};
    sample.sequence = 1;
    if (host.step(drive, sample, Request::enable).sent != 14 || !host.stage(16))
        return fail("numeric fixture alignment");
    drive.receive({0x0f, 0, 60, 0, 0, 0});
    sample.sequence = 2;
    sample.input = true;
    const auto held = host.step(drive, sample);
    if (held.result != Result::held || held.sent || host.axis.snapshot().actual_position != 14 ||
        host.axis.digital_input(0).value() || !host.axis.powered())
        return fail("T28 ok with held outcome must not consume the target");
    drive.receive({0x0f, 0, 15, 0, 0, 0});
    sample.sequence = 3;
    sample.stationary = false;
    if (host.step(drive, sample).sent != 16 || !host.axis.digital_input(0).value())
        return fail("resume on new valid sample");
    sample.velocity = std::numeric_limits<double>::quiet_NaN();
    sample.sequence = 4;
    if (host.step(drive, sample).result != Result::held)
        return fail("single non-finite sample");
    sample.sequence = 5;
    const auto fault = host.step(drive, sample);
    if (fault.result != Result::rejected || fault.sent ||
        fault.status != axis::AxisStatus::errorstop)
        return fail("consecutive rejection must latch");
    return 0;
}

int check_missing_measurements()
{
    for (int missing = 0; missing < 3; ++missing)
    {
        VirtualCia402Slave drive;
        prepare(drive);
        adapters::FeedbackGuardConfig limits{};
        limits.max_velocity_abs = limits.max_acceleration_abs = limits.max_torque_abs = 5;
        VirtualAxis host({1, 0}, limits);
        Sample sample{};
        sample.sequence = 1;
        sample.velocity = sample.acceleration = sample.torque = 0;
        if (!host.step(drive, sample, Request::enable).sent)
            return fail("required measurement fixture");
        sample.sequence = 2;
        if (missing == 0)
            sample.velocity.reset();
        if (missing == 1)
            sample.acceleration.reset();
        if (missing == 2)
            sample.torque.reset();
        if (host.step(drive, sample).result != Result::missing || host.axis.powered())
            return fail("missing measurement accepted as zero");
    }
    return 0;
}
int check_restart()
{
    VirtualCia402Slave drive;
    prepare(drive);
    adapters::FeedbackGuardConfig limits{};
    limits.max_position_step = 2;
    VirtualAxis host({1, 0}, limits);
    Sample sample{};
    sample.sequence = 1;
    if (host.step(drive, sample, Request::enable).sent != 14)
        return fail("restart alignment");
    axis::AxisCommand move{};
    move.value = 24;
    const auto active = host.axis.submit(move);
    move.buffer_mode = axis::BufferMode::buffered;
    move.value = 30;
    const auto queued = host.axis.submit(move);
    if (!active || !queued || !host.axis.command_pending(queued.value()) || !host.stage(17))
        return fail("prepare active, buffered and staged work");

    sample.connected = false;
    if (host.step(drive, sample).sent || host.axis.status() != axis::AxisStatus::errorstop ||
        host.axis.command_error(active.value()) != rt::ErrorCode::precondition_failed ||
        host.axis.command_error(queued.value()) != rt::ErrorCode::precondition_failed ||
        host.axis.command_pending(queued.value()))
        return fail("power loss must retire both command IDs");

    // The virtual axis has moved to -2 counts during the disconnection.
    drive.receive({0x0f, 0, 0xfe, 0xff, 0xff, 0xff});
    sample.connected = true;
    sample.sequence = 2;
    if (host.step(drive, sample, Request::reset).result != Result::latched)
        return fail("cannot reset with enabled drive");
    drive.power.command(adapters::Cia402Command::disable_voltage);
    sample.sequence = 3;
    sample.stationary = false;
    if (host.step(drive, sample, Request::reset).result != Result::latched)
        return fail("cannot reset while moving");
    sample.stationary = true;
    if (host.step(drive, sample, Request::reset).result != Result::latched)
        return fail("cannot reset with an old sample");
    sample.sequence = 4;
    if (host.step(drive, sample).result != Result::latched || host.stage(18))
        return fail("good feedback alone must not clear a fault");
    sample.sequence = 5;
    const auto reset = host.step(drive, sample, Request::reset);
    if (reset.sent || reset.result != Result::reset || reset.status != axis::AxisStatus::disabled)
        return fail("reset returns to disabled");
    drive.power.command(adapters::Cia402Command::shutdown);
    drive.power.command(adapters::Cia402Command::switch_on);
    drive.power.command(adapters::Cia402Command::enable_operation);
    sample.sequence = 6;
    if (host.step(drive, sample).sent || host.stage(19))
        return fail("reset cannot implicitly request enable");
    sample.sequence = 7;
    if (host.step(drive, sample, Request::enable).sent != -2 ||
        host.axis.snapshot().command_position != -2)
        return fail("re-enable must adopt the new position");
    sample.sequence = 8;
    if (host.step(drive, sample).sent || drive.actual_position() != -2 || !host.stage(-3))
        return fail("stale target after recovery");
    sample.sequence = 9;
    if (host.step(drive, sample).sent != -3 ||
        drive.transmit() != VirtualCia402Slave::Pdo{0x27, 0, 0xfd, 0xff, 0xff, 0xff})
        return fail("new command after recovery");
    return 0;
}

int check_reset_validation()
{
    VirtualCia402Slave drive;
    drive.power.initialize();
    Sample sample{};
    sample.sequence = 1;
    adapters::FeedbackGuardConfig limits{};
    limits.max_velocity_abs = -1;
    VirtualAxis invalid({1, 0}, limits);
    if (invalid.step(drive, sample, Request::reset).result != Result::latched)
        return fail("reset must not bypass invalid limits");

    limits.max_velocity_abs = 2;
    VirtualAxis host({1, 0}, limits);
    if (host.step(drive, sample, Request::enable).result != Result::missing)
        return fail("missing required velocity on enable");
    sample.sequence = 2;
    if (host.step(drive, sample, Request::reset).result != Result::latched)
        return fail("missing required velocity on reset");
    sample.velocity = 0;
    sample.sequence = 3;
    if (host.step(drive, sample, Request::reset).result != Result::reset)
        return fail("complete disabled feedback must allow explicit reset");
    return 0;
}

int check_optional_measurements()
{
    VirtualCia402Slave drive;
    prepare(drive);
    VirtualAxis host({1, 0});
    Sample sample{};
    sample.sequence = 1;
    if (host.step(drive, sample, Request::enable).result != Result::aligned)
        return fail("optional measurement fixture");
    sample.sequence = 2;
    sample.stationary = false;
    sample.velocity = 0.25;
    sample.acceleration = -0.5;
    sample.torque = 1;
    if (!host.stage(15) || host.step(drive, sample).sent != 15)
        return fail("finite optional measurements");
    sample = {};
    sample.sequence = 3;
    const auto row = host.step(drive, sample);
    const auto &actual = host.axis.snapshot();
    if (row.result != Result::idle || actual.actual_position != 15 ||
        actual.actual_velocity != 0.25 || actual.actual_acceleration != -0.5 ||
        actual.actual_torque != 1)
        return fail("missing optional measurements must not synthesize zero");
    return 0;
}
} // namespace

int main()
{
    if (check_counts() != 0 || check_roundtrip() != 0 || check_confirmation() != 0 ||
        check_faults() != 0 || check_numeric_rejection() != 0 ||
        check_missing_measurements() != 0 || check_restart() != 0 ||
        check_reset_validation() != 0 || check_optional_measurements() != 0)
        return 1;
    return 0;
}
