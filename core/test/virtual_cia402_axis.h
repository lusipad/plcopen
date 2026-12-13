#pragma once

// T20 / KB-111. In-memory fixture only. No fieldbus or physical stop policy.
#include "adapters/feedback_guard.h"
#include "virtual_cia402_slave.h"

#include <cmath>
#include <cstring>
#include <optional>

namespace plcopen::core::test
{

struct PositionScale
{
    double counts_per_unit;
    std::int32_t zero;

    std::optional<std::int32_t> encode(double position) const
    {
        if (!std::isfinite(counts_per_unit) || counts_per_unit == 0 || !std::isfinite(position))
            return std::nullopt;
        const double raw = zero + std::round(position * counts_per_unit);
        if (!std::isfinite(raw) || raw < INT32_MIN || raw > INT32_MAX)
            return std::nullopt;
        return static_cast<std::int32_t>(raw);
    }

    std::optional<double> decode(std::int32_t raw) const
    {
        if (!std::isfinite(counts_per_unit) || counts_per_unit == 0)
            return std::nullopt;
        const double position = (static_cast<double>(raw) - zero) / counts_per_unit;
        if (!std::isfinite(position))
            return std::nullopt;
        return position;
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
        : scale_(scale), limits_(limits)
    {
        limits_.max_consecutive_rejects = 2;
        latched_ = guard_.configure(limits_) != rt::ErrorCode::ok;
        axis.set_power_feedback(false);
    }

    axis::AxisModel axis;
    bool stage(double position)
    {
        if (!axis.powered() || pending_)
            return false;
        pending_ = position;
        return true;
    }

    Observation step(VirtualCia402Slave &drive, const Sample &sample,
                     Request request = Request::none)
    {
        const auto tx = drive.transmit();
        const auto bits = std::uint32_t{tx[2]} | (std::uint32_t{tx[3]} << 8) |
                          (std::uint32_t{tx[4]} << 16) | (std::uint32_t{tx[5]} << 24);
        std::int32_t raw;
        std::memcpy(&raw, &bits, sizeof(raw));
        Observation row{tick_++, sample.sequence, raw, {}, axis.status(), Result::idle};
        row.result = process(tx[0], sample, request, row);
        row.status = axis.status();
        if (row.sent)
        {
            const auto word = static_cast<std::uint32_t>(*row.sent);
            drive.receive(
                {0x0f, 0, static_cast<std::uint8_t>(word), static_cast<std::uint8_t>(word >> 8),
                 static_cast<std::uint8_t>(word >> 16), static_cast<std::uint8_t>(word >> 24)});
        }
        return row;
    }

  private:
    Result trip(Result cause)
    {
        pending_.reset();
        waiting_ = false;
        latched_ = true;
        axis.set_power_feedback(false);
        return cause;
    }

    adapters::FeedbackGuardOutcome apply(const Sample &sample, double position)
    {
        // Missing optional channels retain their last values. Only the sample
        // carries validity; the ServoFeedback ABI has no validity bits.
        adapters::ServoFeedback feedback{};
        feedback.position = position;
        feedback.velocity = sample.velocity.value_or(axis.snapshot().actual_velocity);
        feedback.acceleration = sample.acceleration.value_or(axis.snapshot().actual_acceleration);
        feedback.torque = sample.torque.value_or(axis.snapshot().actual_torque);
        feedback.digital_inputs[0] = sample.input;
        guard_.apply(axis, feedback);
        return guard_.last_outcome();
    }

    Result process(std::uint8_t status, const Sample &sample, Request request, Observation &row)
    {
        const bool transport_ok = sample.connected && sample.wkc_ok;
        const bool fresh = transport_ok && sample.current && sample.sequence &&
                           (!sequence_ || *sample.sequence > *sequence_);
        if (fresh)
            sequence_ = sample.sequence;
        const auto position = scale_.decode(row.received);
        const bool missing = !sample.position_valid ||
                             (!sample.velocity && limits_.max_velocity_abs > 0) ||
                             (!sample.acceleration && limits_.max_acceleration_abs > 0) ||
                             (!sample.torque && limits_.max_torque_abs > 0);
        if (latched_)
        {
            if (request != Request::reset || !fresh || missing || !position || !sample.stationary ||
                status != 0x40 || !sample.power_available || sample.denied ||
                guard_.configure(limits_) != rt::ErrorCode::ok)
                return Result::latched;
            guard_.reset();
            if (apply(sample, *position) != adapters::FeedbackGuardOutcome::applied)
                return Result::latched;
            if (axis.status() == axis::AxisStatus::errorstop &&
                axis.reset_error() != rt::ErrorCode::ok)
                return Result::latched;
            latched_ = false;
            return Result::reset;
        }
        if (!axis.powered() && !waiting_ && request != Request::enable)
            return Result::idle;
        if (!transport_ok)
            return trip(Result::transport);
        if (!fresh)
            return trip(Result::stale);
        if (missing)
            return trip(Result::missing);
        if (!sample.power_available || status == 0x08 || status == 0x0f)
            return trip(Result::drive);
        if (sample.denied)
            return trip(Result::handshake);
        const bool confirmed = status == 0x27 && sample.csp;
        if (!position)
            return trip(Result::range);
        if (axis.powered() && !confirmed)
            return trip(Result::drive);
        if (!axis.powered() && (!confirmed || !sample.stationary))
        {
            if (waiting_)
                return trip(Result::handshake);
            waiting_ = true;
            return Result::waiting;
        }

        const auto outcome = apply(sample, *position);
        if (axis.powered() && outcome == adapters::FeedbackGuardOutcome::rejected_held)
            return Result::held;
        if (outcome != adapters::FeedbackGuardOutcome::applied)
            return trip(Result::rejected);

        if (!axis.powered())
        {
            waiting_ = false;
            axis.set_power_feedback(true);
            if (axis.set_position(*position) != rt::ErrorCode::ok ||
                axis.set_power(true) != rt::ErrorCode::ok)
                return trip(Result::drive);
            row.sent = row.received;
            return Result::aligned;
        }
        if (!pending_)
            return sample.motion_due ? trip(Result::starved) : Result::idle;
        row.sent = scale_.encode(*pending_);
        pending_.reset();
        return row.sent ? Result::sent : trip(Result::range);
    }

    PositionScale scale_;
    adapters::FeedbackGuardConfig limits_;
    adapters::FeedbackGuard guard_;
    std::uint64_t tick_ = 0;
    bool waiting_ = false;
    bool latched_ = false;
    std::optional<std::uint64_t> sequence_;
    std::optional<double> pending_;
};

} // namespace plcopen::core::test
