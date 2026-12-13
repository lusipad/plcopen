#pragma once

// T20 / KB-111 & KB-115: thin in-memory test wrapper delegating single-axis
// CiA 402 coordination to production adapters::Cia402AxisCoordinator.
#include "adapters/cia402_axis_coordinator.h"
#include "virtual_cia402_slave.h"

#include <cstdint>
#include <cstring>
#include <optional>

namespace plcopen::core::test
{

struct PositionScale
{
    double counts_per_unit;
    std::int32_t zero;

    adapters::Cia402PositionScale as_adapter_scale() const noexcept
    {
        return {counts_per_unit, zero};
    }

    std::optional<std::int32_t> encode(double position) const
    {
        const auto res = as_adapter_scale().encode(position);
        if (!res)
        {
            return std::nullopt;
        }
        return res.value();
    }

    std::optional<double> decode(std::int32_t raw) const
    {
        const auto res = as_adapter_scale().decode(raw);
        if (!res)
        {
            return std::nullopt;
        }
        return res.value();
    }
};

// These signals are supplied by the test, not encoded in the position PDO.
struct Sample
{
    std::optional<std::uint64_t> sequence;
    bool connected = true;
    bool wkc_ok = true;
    bool current = true;
    bool position_valid = true;
    bool power_available = true;
    bool csp = true;
    bool stationary = true;
    bool denied = false;
    bool input = false;
    bool motion_due = false;
    std::optional<double> velocity;
    std::optional<double> acceleration;
    std::optional<double> torque;
};

enum class Request
{
    none,
    enable,
    reset
};

enum class Result
{
    idle,
    waiting,
    aligned,
    sent,
    held,
    handshake,
    transport,
    stale,
    missing,
    drive,
    rejected,
    starved,
    range,
    latched,
    reset
};

struct Observation
{
    std::uint64_t tick;
    std::optional<std::uint64_t> sequence;
    std::int32_t received;
    std::optional<std::int32_t> sent;
    axis::AxisStatus status;
    Result result;
};

class VirtualAxis
{
  public:
    explicit VirtualAxis(PositionScale scale, adapters::FeedbackGuardConfig limits = {})
    {
        adapters::Cia402CoordinatorConfig config{};
        config.scale = scale.as_adapter_scale();
        config.guard = limits;
        config.guard.max_consecutive_rejects = 2U;
        config.confirm_timeout_cycles = 2U;
        (void)coordinator_.configure(config);
        axis.set_power_feedback(false);
    }

    axis::AxisModel axis;

    bool stage(double position)
    {
        return coordinator_.stage_target(axis, position) == rt::ErrorCode::ok;
    }

    Observation step(VirtualCia402Slave &drive, const Sample &sample,
                     Request request = Request::none)
    {
        const auto tx = drive.transmit();
        const std::uint16_t statusword =
            static_cast<std::uint16_t>(tx[0]) |
            static_cast<std::uint16_t>(static_cast<std::uint16_t>(tx[1]) << 8U);
        const std::uint32_t bits = std::uint32_t{tx[2]} | (std::uint32_t{tx[3]} << 8U) |
                                   (std::uint32_t{tx[4]} << 16U) | (std::uint32_t{tx[5]} << 24U);
        std::int32_t raw = 0;
        std::memcpy(&raw, &bits, sizeof(raw));

        adapters::Cia402CycleSample cycle_sample{};
        cycle_sample.transport_ok = sample.connected && sample.wkc_ok;
        cycle_sample.has_sequence = sample.sequence.has_value();
        cycle_sample.sequence = sample.sequence.value_or(0U);
        cycle_sample.sample_current = sample.current;
        cycle_sample.position_valid = sample.position_valid;
        cycle_sample.raw_position_counts = raw;
        cycle_sample.statusword = statusword;
        cycle_sample.mode_display = sample.csp ? adapters::Cia402ModeCsp : static_cast<std::int8_t>(0);
        cycle_sample.power_available = sample.power_available;
        cycle_sample.stationary = sample.stationary;
        cycle_sample.handshake_denied = sample.denied;
        cycle_sample.motion_due = sample.motion_due;
        cycle_sample.has_velocity = sample.velocity.has_value();
        cycle_sample.velocity = sample.velocity.value_or(0.0);
        cycle_sample.has_acceleration = sample.acceleration.has_value();
        cycle_sample.acceleration = sample.acceleration.value_or(0.0);
        cycle_sample.has_torque = sample.torque.has_value();
        cycle_sample.torque = sample.torque.value_or(0.0);
        cycle_sample.digital_inputs[0] = sample.input;

        adapters::Cia402CoordinatorRequest req = adapters::Cia402CoordinatorRequest::none;
        if (request == Request::enable)
        {
            req = adapters::Cia402CoordinatorRequest::enable;
        }
        else if (request == Request::reset)
        {
            req = adapters::Cia402CoordinatorRequest::reset;
        }

        const adapters::Cia402StepOutput out = coordinator_.step(axis, cycle_sample, req);
        Observation row{out.cycle, sample.sequence, raw, {}, out.axis_status, map_outcome(out.outcome)};
        if (out.has_target_counts)
        {
            row.sent = out.target_counts;
            const auto word = static_cast<std::uint32_t>(out.target_counts);
            drive.receive(
                {0x0fU, 0U, static_cast<std::uint8_t>(word), static_cast<std::uint8_t>(word >> 8U),
                 static_cast<std::uint8_t>(word >> 16U), static_cast<std::uint8_t>(word >> 24U)});
        }
        return row;
    }

  private:
    static Result map_outcome(adapters::Cia402StepOutcome outcome) noexcept
    {
        switch (outcome)
        {
        case adapters::Cia402StepOutcome::idle:
            return Result::idle;
        case adapters::Cia402StepOutcome::waiting:
            return Result::waiting;
        case adapters::Cia402StepOutcome::aligned:
            return Result::aligned;
        case adapters::Cia402StepOutcome::sent:
            return Result::sent;
        case adapters::Cia402StepOutcome::held:
            return Result::held;
        case adapters::Cia402StepOutcome::handshake_fault:
            return Result::handshake;
        case adapters::Cia402StepOutcome::transport_fault:
            return Result::transport;
        case adapters::Cia402StepOutcome::stale_fault:
            return Result::stale;
        case adapters::Cia402StepOutcome::missing_fault:
            return Result::missing;
        case adapters::Cia402StepOutcome::drive_fault:
            return Result::drive;
        case adapters::Cia402StepOutcome::rejected_fault:
            return Result::rejected;
        case adapters::Cia402StepOutcome::starved_fault:
            return Result::starved;
        case adapters::Cia402StepOutcome::range_fault:
            return Result::range;
        case adapters::Cia402StepOutcome::latched_fault:
            return Result::latched;
        case adapters::Cia402StepOutcome::reset_complete:
            return Result::reset;
        }
        return Result::latched;
    }

    adapters::Cia402AxisCoordinator coordinator_;
};

} // namespace plcopen::core::test
