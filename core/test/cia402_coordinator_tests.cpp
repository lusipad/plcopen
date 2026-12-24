#include "adapters/cia402_axis_coordinator.h"
#include "virtual_cia402_slave.h"

#include <cmath>
#include <cstdio>
#include <limits>

namespace
{
using namespace plcopen::core;
using adapters::Cia402AxisCoordinator;
using adapters::Cia402CoordinatorConfig;
using adapters::Cia402CoordinatorRequest;
using adapters::Cia402CycleSample;
using adapters::Cia402ModeCsp;
using adapters::Cia402PositionScale;
using adapters::Cia402State;
using adapters::Cia402StepOutcome;
using adapters::decode_cia402_statusword;
using test::VirtualCia402Slave;

int fail(const char *reason)
{
    std::printf("FAIL KB-115 %s\n", reason);
    return 1;
}

int check_statusword_decoding()
{
    struct Case
    {
        std::uint16_t word;
        Cia402State expected;
    };
    // Include canonical low-byte FSA patterns plus realistic 16-bit drive flags
    // (Voltage enabled bit 4, Warning bit 7, Remote bit 9, Target reached bit 10,
    // Internal limit bit 11, CSP drive-follows-command bit 12, vendor bits 14..15).
    const Case valid_cases[] = {
        {0x0000U, Cia402State::not_ready_to_switch_on},
        {0x0210U, Cia402State::not_ready_to_switch_on},
        {0x0040U, Cia402State::switch_on_disabled},
        {0x0250U, Cia402State::switch_on_disabled},
        {0x8670U, Cia402State::switch_on_disabled},
        {0x0021U, Cia402State::ready_to_switch_on},
        {0x0231U, Cia402State::ready_to_switch_on},
        {0x0023U, Cia402State::switched_on},
        {0x0633U, Cia402State::switched_on},
        {0x0027U, Cia402State::operation_enabled},
        {0x1637U, Cia402State::operation_enabled},
        {0xD6B7U, Cia402State::operation_enabled},
        {0x0007U, Cia402State::quick_stop_active},
        {0x0217U, Cia402State::quick_stop_active},
        {0x000FU, Cia402State::fault_reaction_active},
        {0x023FU, Cia402State::fault_reaction_active},
        {0x0008U, Cia402State::fault},
        {0x0228U, Cia402State::fault},
    };
    for (const Case &item : valid_cases)
    {
        const auto decoded = decode_cia402_statusword(item.word);
        if (!decoded || decoded.value() != item.expected)
        {
            return fail("valid 16-bit statusword decode");
        }
    }

    const std::uint16_t invalid_words[] = {
        0x0001U, // Quick stop cleared while only Ready-to-switch-on set
        0x0003U, // Quick stop cleared in Switched-on bit pattern
        0x0002U, // Switched-on without Ready-to-switch-on
        0x0004U, // Operation-enabled bit alone
        0x0048U, // Switch-on-disabled and Fault simultaneously
        0x0047U, // Switch-on-disabled and Operation-enabled simultaneously
        0x000CU, // Fault + Operation-enabled without Fault-reaction bits
    };
    for (std::uint16_t bad : invalid_words)
    {
        const auto decoded = decode_cia402_statusword(bad);
        if (decoded || decoded.error() != rt::ErrorCode::invalid_argument)
        {
            return fail("undefined statusword bit pattern accepted");
        }
    }
    return 0;
}

int check_position_scale()
{
    const Cia402PositionScale forward{4.0, -10};
    const Cia402PositionScale reverse{-4.0, 100};
    if (!forward.valid() || !reverse.valid())
    {
        return fail("scale validity");
    }
    if (!forward.encode(0.125) || forward.encode(0.125).value() != -9 ||
        !forward.encode(-0.125) || forward.encode(-0.125).value() != -11 ||
        !reverse.encode(2.25) || reverse.encode(2.25).value() != 91 ||
        !reverse.decode(91) || reverse.decode(91).value() != 2.25)
    {
        return fail("signed scale half-count rounding");
    }

    const Cia402PositionScale unit{1.0, 0};
    const Cia402PositionScale min_offset{1.0, INT32_MIN};
    if (unit.encode(static_cast<double>(INT32_MIN)).value() != INT32_MIN ||
        unit.encode(static_cast<double>(INT32_MAX)).value() != INT32_MAX ||
        min_offset.decode(INT32_MAX).value() != 4294967295.0 ||
        min_offset.encode(4294967295.0).value() != INT32_MAX ||
        unit.encode(static_cast<double>(INT32_MIN) - 0.5).error() != rt::ErrorCode::out_of_range ||
        unit.encode(static_cast<double>(INT32_MAX) + 0.5).error() != rt::ErrorCode::out_of_range)
    {
        return fail("int32 boundaries and overflow error codes");
    }

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    for (double bad_scale : {0.0, nan, inf, -inf})
    {
        const Cia402PositionScale bad{bad_scale, 0};
        if (bad.valid() || bad.encode(0.0).error() != rt::ErrorCode::invalid_argument ||
            bad.decode(0).error() != rt::ErrorCode::invalid_argument)
        {
            return fail("invalid scale rejection");
        }
    }
    if (unit.encode(nan).error() != rt::ErrorCode::invalid_argument ||
        unit.encode(inf).error() != rt::ErrorCode::invalid_argument ||
        forward.encode(std::numeric_limits<double>::max()).error() != rt::ErrorCode::out_of_range)
    {
        return fail("non-finite position or product overflow");
    }
    const Cia402PositionScale tiny{1e-308, INT32_MIN};
    if (tiny.decode(INT32_MAX).error() != rt::ErrorCode::out_of_range)
    {
        return fail("decode overflow must report out_of_range");
    }
    return 0;
}

int check_config_and_timeouts()
{
    Cia402AxisCoordinator unconfigured;
    axis::AxisModel axis;
    axis.set_power_feedback(false);
    Cia402CycleSample sample{};
    sample.has_sequence = true;
    sample.sequence = 1U;
    sample.statusword = 0x1637U;
    if (!unconfigured.latched() ||
        unconfigured.step(axis, sample, Cia402CoordinatorRequest::enable).outcome !=
            Cia402StepOutcome::latched_fault)
    {
        return fail("unconfigured coordinator must start latched");
    }

    for (std::uint32_t bad_timeout : {0U, 65U})
    {
        Cia402CoordinatorConfig cfg{};
        cfg.confirm_timeout_cycles = bad_timeout;
        Cia402AxisCoordinator coord;
        if (coord.configure(cfg) != rt::ErrorCode::invalid_argument || !coord.latched())
        {
            return fail("invalid confirm_timeout_cycles accepted");
        }
    }

    // Timeout = 1: must confirm on the request tick itself.
    {
        Cia402CoordinatorConfig cfg{};
        cfg.confirm_timeout_cycles = 1U;
        Cia402AxisCoordinator coord;
        axis::AxisModel ax;
        ax.set_power_feedback(false);
        if (coord.configure(cfg) != rt::ErrorCode::ok || coord.latched())
        {
            return fail("timeout=1 configure");
        }
        Cia402CycleSample s{};
        s.has_sequence = true;
        s.sequence = 1U;
        s.statusword = 0x0233U; // Switched on, not yet Operation enabled
        const auto r = coord.step(ax, s, Cia402CoordinatorRequest::enable);
        if (r.outcome != Cia402StepOutcome::handshake_fault || !coord.latched() ||
            r.has_target_counts)
        {
            return fail("timeout=1 must fault on unconfirmed request tick");
        }
    }

    // Timeout = 5: 4 ticks waiting (with 16-bit statuswords and mode_display != 8),
    // confirming on tick 5 with Inovance-style 0x1637 and mode_display == 8.
    {
        Cia402CoordinatorConfig cfg{};
        cfg.scale = {10.0, 100};
        cfg.confirm_timeout_cycles = 5U;
        Cia402AxisCoordinator coord;
        axis::AxisModel ax;
        ax.set_power_feedback(false);
        if (coord.configure(cfg) != rt::ErrorCode::ok)
        {
            return fail("timeout=5 configure");
        }
        Cia402CycleSample s{};
        s.has_sequence = true;
        s.raw_position_counts = 125;
        s.statusword = 0x1637U;
        s.mode_display = 1; // Profile position mode, not CSP (8) yet
        for (std::uint64_t k = 1U; k <= 4U; ++k)
        {
            s.sequence = k;
            const auto r = coord.step(
                ax, s, k <= 2U ? Cia402CoordinatorRequest::enable : Cia402CoordinatorRequest::none);
            if (r.outcome != Cia402StepOutcome::waiting || !coord.waiting_enable() ||
                r.has_target_counts || ax.powered())
            {
                return fail("timeout=5 waiting ticks");
            }
        }
        s.sequence = 5U;
        s.mode_display = Cia402ModeCsp;
        const auto aligned = coord.step(ax, s);
        if (aligned.outcome != Cia402StepOutcome::aligned || coord.waiting_enable() ||
            !aligned.has_target_counts || aligned.target_counts != 125 || !ax.powered() ||
            std::abs(ax.snapshot().command_position - 2.5) > 1e-12)
        {
            return fail("timeout=5 confirmation on 5th tick with 0x1637");
        }
    }
    return 0;
}

int check_runtime_statusword_and_mode_faults()
{
    Cia402CoordinatorConfig cfg{};
    cfg.guard.max_consecutive_rejects = 2U;
    cfg.guard.max_position_step = 5.0;
    Cia402AxisCoordinator coord;
    axis::AxisModel ax;
    ax.set_power_feedback(false);
    if (coord.configure(cfg) != rt::ErrorCode::ok)
    {
        return fail("runtime coordinator configure");
    }

    Cia402CycleSample s{};
    s.has_sequence = true;
    s.sequence = 10U;
    s.raw_position_counts = 20;
    s.statusword = 0x1637U;
    if (coord.step(ax, s, Cia402CoordinatorRequest::enable).outcome != Cia402StepOutcome::aligned)
    {
        return fail("runtime alignment");
    }

    // Undefined 16-bit statusword while powered must immediately latch drive_fault.
    s.sequence = 11U;
    s.statusword = 0x0047U;
    if (coord.stage_target(ax, 21.0) != rt::ErrorCode::ok)
    {
        return fail("stage before statusword fault");
    }
    const auto faulted = coord.step(ax, s);
    if (faulted.outcome != Cia402StepOutcome::drive_fault || faulted.has_target_counts ||
        coord.has_staged_target() || ax.status() != axis::AxisStatus::errorstop)
    {
        return fail("undefined statusword while powered must latch drive_fault");
    }

    // Reset with realistic 16-bit Switch-on-disabled statusword (0x0250: Remote + Voltage enabled).
    s.sequence = 12U;
    s.statusword = 0x0250U;
    s.raw_position_counts = -8;
    const auto reset = coord.step(ax, s, Cia402CoordinatorRequest::reset);
    if (reset.outcome != Cia402StepOutcome::reset_complete || coord.latched() ||
        ax.status() != axis::AxisStatus::disabled)
    {
        return fail("reset with 16-bit 0x0250 switch_on_disabled");
    }

    // Re-enable at the new -8 position, verify rejected_held preserves staged target,
    // and verify active + buffered command retirement on hard mode_display loss.
    s.sequence = 13U;
    s.statusword = 0x1637U;
    const auto realigned = coord.step(ax, s, Cia402CoordinatorRequest::enable);
    if (realigned.outcome != Cia402StepOutcome::aligned || !realigned.has_target_counts ||
        realigned.target_counts != -8 || ax.snapshot().command_position != -8.0)
    {
        return fail("re-enable zero-step alignment at -8");
    }

    if (coord.stage_target(ax, -6.0) != rt::ErrorCode::ok ||
        coord.stage_target(ax, -5.0) != rt::ErrorCode::precondition_failed)
    {
        return fail("duplicate stage_target must reject");
    }
    s.sequence = 14U;
    s.raw_position_counts = 100; // jump > 5.0 -> rejected_held, target -6.0 preserved
    const auto held = coord.step(ax, s);
    if (held.outcome != Cia402StepOutcome::held || held.has_target_counts ||
        !coord.has_staged_target() || !ax.powered())
    {
        return fail("rejected_held must preserve staged target");
    }

    s.sequence = 15U;
    s.raw_position_counts = -8;
    s.stationary = false;
    const auto resumed = coord.step(ax, s);
    if (resumed.outcome != Cia402StepOutcome::sent || !resumed.has_target_counts ||
        resumed.target_counts != -6 || coord.has_staged_target())
    {
        return fail("clean sample after held must emit preserved target");
    }

    axis::AxisCommand move{};
    move.value = 10.0;
    const auto active = ax.submit(move);
    move.buffer_mode = axis::BufferMode::buffered;
    move.value = 20.0;
    const auto buffered = ax.submit(move);
    if (!active || !buffered)
    {
        return fail("submit active and buffered commands");
    }
    s.sequence = 16U;
    s.mode_display = 9; // Switch away from CSP (8) -> drive_fault
    const auto lost_mode = coord.step(ax, s);
    if (lost_mode.outcome != Cia402StepOutcome::drive_fault || !coord.latched() ||
        ax.status() != axis::AxisStatus::errorstop ||
        ax.command_error(active.value()) != rt::ErrorCode::precondition_failed ||
        ax.command_error(buffered.value()) != rt::ErrorCode::precondition_failed)
    {
        return fail("mode_display loss must retire active and buffered commands");
    }
    return 0;
}

int check_unconfigured_sequence_and_reconfigure_reset()
{
    // SPEC-7: unconfigured step() must not pollute last_sequence_, and configure()
    // must reset sequence tracking and staged targets cleanly.
    Cia402AxisCoordinator coord;
    axis::AxisModel ax;
    ax.set_power_feedback(false);

    Cia402CycleSample s{};
    s.has_sequence = true;
    s.sequence = 100U;
    s.statusword = 0x1637U;
    if (coord.step(ax, s, Cia402CoordinatorRequest::enable).outcome !=
        Cia402StepOutcome::latched_fault)
    {
        return fail("SPEC-7 unconfigured step must return latched_fault");
    }

    Cia402CoordinatorConfig cfg{};
    cfg.scale = {1.0, 0};
    cfg.guard.max_position_step = 5.0;
    cfg.guard.max_consecutive_rejects = 2U;
    cfg.confirm_timeout_cycles = 2U;
    if (coord.configure(cfg) != rt::ErrorCode::ok || coord.latched())
    {
        return fail("SPEC-7 configure after unconfigured step");
    }

    s.sequence = 1U;
    s.raw_position_counts = 10;
    const auto aligned = coord.step(ax, s, Cia402CoordinatorRequest::enable);
    if (aligned.outcome != Cia402StepOutcome::aligned || aligned.target_counts != 10 ||
        !ax.powered())
    {
        return fail("SPEC-7 first session sample seq=1 falsely rejected as stale_fault");
    }

    // Reconfigure on a previously used coordinator with higher sequence and staged target.
    if (coord.stage_target(ax, 11.0) != rt::ErrorCode::ok || !coord.has_staged_target())
    {
        return fail("SPEC-7 stage before reconfigure");
    }
    s.sequence = 500U;
    (void)coord.step(ax, s);
    (void)ax.set_power(false);
    ax.set_power_feedback(false);
    if (coord.configure(cfg) != rt::ErrorCode::ok || coord.has_staged_target())
    {
        return fail("SPEC-7 reconfigure must clear staged target and sequence");
    }
    s.sequence = 1U;
    s.raw_position_counts = 20;
    const auto realigned = coord.step(ax, s, Cia402CoordinatorRequest::enable);
    if (realigned.outcome != Cia402StepOutcome::aligned || realigned.target_counts != 20)
    {
        return fail("SPEC-7 fresh session seq=1 after reconfigure failed");
    }
    return 0;
}

int check_disabled_travel_reanchor_and_stale_target_cleanup()
{
    // SPEC-3: normal disable/quick_stop and post-reset disabled movement > max_position_step
    // must not spuriously trip position_jump on re-enable, and must never replay pre-disable
    // staged targets, while keeping non-finite/velocity/acceleration/torque checks active.
    Cia402CoordinatorConfig cfg{};
    cfg.scale = {1.0, 0};
    cfg.guard.max_position_step = 5.0;
    cfg.guard.max_velocity_abs = 20.0;
    cfg.guard.max_consecutive_rejects = 2U;
    cfg.confirm_timeout_cycles = 2U;

    Cia402AxisCoordinator coord;
    axis::AxisModel ax;
    ax.set_power_feedback(false);
    if (coord.configure(cfg) != rt::ErrorCode::ok)
    {
        return fail("SPEC-3 configure");
    }

    Cia402CycleSample s{};
    s.has_sequence = true;
    s.sequence = 1U;
    s.raw_position_counts = 10;
    s.statusword = 0x1637U;
    s.has_velocity = true;
    s.velocity = 0.0;
    if (coord.step(ax, s, Cia402CoordinatorRequest::enable).outcome != Cia402StepOutcome::aligned)
    {
        return fail("SPEC-3 initial align");
    }

    // Stage a target, preserve it via single-tick rejected_held, then disable normally.
    if (coord.stage_target(ax, 12.0) != rt::ErrorCode::ok)
    {
        return fail("SPEC-3 stage target");
    }
    s.sequence = 2U;
    s.raw_position_counts = 100; // jump > 5 -> held, staged target preserved
    if (coord.step(ax, s).outcome != Cia402StepOutcome::held || !coord.has_staged_target())
    {
        return fail("SPEC-3 held must preserve staged target while powered");
    }

    // Host disables axis normally; disabled axis travels +50 counts (> max_position_step = 5).
    (void)ax.set_power(false);
    s.sequence = 3U;
    s.raw_position_counts = 30;
    if (coord.step(ax, s).outcome != Cia402StepOutcome::idle || coord.has_staged_target())
    {
        return fail("SPEC-3 idle after normal disable must clear staged target");
    }

    // Re-enable at 60 counts (delta 50 from pre-disable anchor 10): must align cleanly!
    s.sequence = 4U;
    s.raw_position_counts = 60;
    const auto realigned = coord.step(ax, s, Cia402CoordinatorRequest::enable);
    if (realigned.outcome != Cia402StepOutcome::aligned || !realigned.has_target_counts ||
        realigned.target_counts != 60 || !ax.powered() || coord.has_staged_target())
    {
        return fail("SPEC-3 re-enable after disabled travel must align without position_jump");
    }

    // Next cycle with no new target must be idle (must NOT replay pre-disable target 12.0).
    s.sequence = 5U;
    s.raw_position_counts = 60;
    const auto idle_after = coord.step(ax, s);
    if (idle_after.outcome != Cia402StepOutcome::idle || idle_after.has_target_counts)
    {
        return fail("SPEC-3 cycle after re-enable must not replay stale pre-disable target");
    }

    // Single-tick position jump MUST still be caught immediately after alignment.
    s.sequence = 6U;
    s.raw_position_counts = 80; // jump 20 > 5
    if (coord.step(ax, s).outcome != Cia402StepOutcome::held)
    {
        return fail("SPEC-3 position_jump guard must remain active after re-enable");
    }

    // Trip via consecutive jump, reset at 60, move disabled axis to 120, verify velocity
    // toxicity is STILL rejected on enable-confirm, then reset & re-enable cleanly at 120.
    s.sequence = 7U;
    s.raw_position_counts = 80;
    if (coord.step(ax, s).outcome != Cia402StepOutcome::rejected_fault || !coord.latched())
    {
        return fail("SPEC-3 second consecutive jump must trip rejected_fault");
    }
    s.sequence = 8U;
    s.statusword = 0x0240U;
    s.raw_position_counts = 60;
    if (coord.step(ax, s, Cia402CoordinatorRequest::reset).outcome !=
        Cia402StepOutcome::reset_complete)
    {
        return fail("SPEC-3 reset at 60");
    }

    // Disabled axis moves to 120 (> max_position_step from reset pos 60), but toxic velocity
    // (> 20.0) on enable-confirm must still trip rejected_fault!
    s.sequence = 9U;
    s.statusword = 0x1637U;
    s.raw_position_counts = 120;
    s.velocity = 99.0;
    if (coord.step(ax, s, Cia402CoordinatorRequest::enable).outcome !=
            Cia402StepOutcome::rejected_fault ||
        ax.powered())
    {
        return fail("SPEC-3 toxic velocity on enable-confirm must still trip rejected_fault");
    }

    // Reset again at 60, move while disabled to 120 with clean velocity -> re-enable aligns at 120.
    s.sequence = 10U;
    s.statusword = 0x0240U;
    s.raw_position_counts = 60;
    s.velocity = 0.0;
    if (coord.step(ax, s, Cia402CoordinatorRequest::reset).outcome !=
        Cia402StepOutcome::reset_complete)
    {
        return fail("SPEC-3 second reset at 60");
    }
    s.sequence = 11U;
    s.statusword = 0x1637U;
    s.raw_position_counts = 120;
    const auto post_reset_align = coord.step(ax, s, Cia402CoordinatorRequest::enable);
    if (post_reset_align.outcome != Cia402StepOutcome::aligned ||
        post_reset_align.target_counts != 120 || !ax.powered())
    {
        return fail("SPEC-3 post-reset disabled travel must align cleanly at 120");
    }
    return 0;
}

} // namespace

int main()
{
    if (check_statusword_decoding() != 0 || check_position_scale() != 0 ||
        check_config_and_timeouts() != 0 || check_runtime_statusword_and_mode_faults() != 0 ||
        check_unconfigured_sequence_and_reconfigure_reset() != 0 ||
        check_disabled_travel_reanchor_and_stale_target_cleanup() != 0)
    {
        return 1;
    }
    return 0;
}
