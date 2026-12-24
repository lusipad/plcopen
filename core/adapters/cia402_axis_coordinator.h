#pragma once

// KB-115: deterministic, allocation-free single-axis CiA 402 (IEC 61800-7-201)
// cyclic synchronous position coordinator (doc/compliance/cia402-axis-coordinator-semantics.md).
// Composes 16-bit statusword mask decoding, signed count conversion, enable
// alignment, transport/freshness preconditions, FeedbackGuard toxicity checks,
// and latched fault command retirement without any OS or fieldbus dependency.

#include <cmath>
#include <cstddef>
#include <cstdint>

#include "adapters/cia402.h"
#include "adapters/feedback_guard.h"
#include "adapters/servo.h"
#include "axis/state.h"
#include "rt/error.h"

namespace plcopen::core::adapters
{

inline constexpr std::int8_t Cia402ModeCsp = 8;

inline rt::Result<Cia402State> decode_cia402_statusword(std::uint16_t statusword) noexcept
{
    const std::uint16_t low4f = static_cast<std::uint16_t>(statusword & 0x004FU);
    if (low4f == 0x0000U)
    {
        return rt::Result<Cia402State>::success(Cia402State::not_ready_to_switch_on);
    }
    if (low4f == 0x0040U)
    {
        return rt::Result<Cia402State>::success(Cia402State::switch_on_disabled);
    }
    if (low4f == 0x000FU)
    {
        return rt::Result<Cia402State>::success(Cia402State::fault_reaction_active);
    }
    if (low4f == 0x0008U)
    {
        return rt::Result<Cia402State>::success(Cia402State::fault);
    }

    const std::uint16_t low6f = static_cast<std::uint16_t>(statusword & 0x006FU);
    if (low6f == 0x0021U)
    {
        return rt::Result<Cia402State>::success(Cia402State::ready_to_switch_on);
    }
    if (low6f == 0x0023U)
    {
        return rt::Result<Cia402State>::success(Cia402State::switched_on);
    }
    if (low6f == 0x0027U)
    {
        return rt::Result<Cia402State>::success(Cia402State::operation_enabled);
    }
    if (low6f == 0x0007U)
    {
        return rt::Result<Cia402State>::success(Cia402State::quick_stop_active);
    }
    return rt::Result<Cia402State>::failure(rt::ErrorCode::invalid_argument);
}

struct Cia402PositionScale
{
    double counts_per_unit = 1.0;
    std::int32_t zero_offset = 0;

    bool valid() const noexcept
    {
        return std::isfinite(counts_per_unit) && counts_per_unit != 0.0;
    }

    rt::Result<std::int32_t> encode(double position) const noexcept
    {
        if (!valid() || !std::isfinite(position))
        {
            return rt::Result<std::int32_t>::failure(rt::ErrorCode::invalid_argument);
        }
        const double raw =
            static_cast<double>(zero_offset) + std::round(position * counts_per_unit);
        if (!std::isfinite(raw) || raw < static_cast<double>(INT32_MIN) ||
            raw > static_cast<double>(INT32_MAX))
        {
            return rt::Result<std::int32_t>::failure(rt::ErrorCode::out_of_range);
        }
        return rt::Result<std::int32_t>::success(static_cast<std::int32_t>(raw));
    }

    rt::Result<double> decode(std::int32_t raw_counts) const noexcept
    {
        if (!valid())
        {
            return rt::Result<double>::failure(rt::ErrorCode::invalid_argument);
        }
        const double position =
            (static_cast<double>(raw_counts) - static_cast<double>(zero_offset)) / counts_per_unit;
        if (!std::isfinite(position))
        {
            return rt::Result<double>::failure(rt::ErrorCode::out_of_range);
        }
        return rt::Result<double>::success(position);
    }
};

struct Cia402CoordinatorConfig
{
    static constexpr std::uint32_t MaxConfirmTimeoutCycles = 64U;

    Cia402PositionScale scale{};
    FeedbackGuardConfig guard{};
    std::uint32_t confirm_timeout_cycles = 2U;
};

enum class Cia402CoordinatorRequest : std::uint8_t
{
    none = 0,
    enable,
    reset,
};

enum class Cia402StepOutcome : std::uint8_t
{
    idle = 0,
    waiting,
    aligned,
    sent,
    held,
    handshake_fault,
    transport_fault,
    stale_fault,
    missing_fault,
    drive_fault,
    rejected_fault,
    starved_fault,
    range_fault,
    latched_fault,
    reset_complete,
};

struct Cia402CycleSample
{
    bool transport_ok = true;
    bool has_sequence = false;
    std::uint64_t sequence = 0U;
    bool sample_current = true;
    bool position_valid = true;
    std::int32_t raw_position_counts = 0;
    std::uint16_t statusword = 0U;
    std::int8_t mode_display = Cia402ModeCsp;
    bool power_available = true;
    bool stationary = true;
    bool handshake_denied = false;
    bool motion_due = false;
    bool has_velocity = false;
    double velocity = 0.0;
    bool has_acceleration = false;
    double acceleration = 0.0;
    bool has_torque = false;
    double torque = 0.0;
    bool digital_inputs[ServoFeedback::DigitalInputCount] = {};
    axis::AxisModel::AxisInfoInputs info{};
};

struct Cia402StepOutput
{
    std::uint64_t cycle = 0U;
    bool has_target_counts = false;
    std::int32_t target_counts = 0;
    Cia402StepOutcome outcome = Cia402StepOutcome::idle;
    axis::AxisStatus axis_status = axis::AxisStatus::disabled;
};

class Cia402AxisCoordinator
{
  public:
    rt::ErrorCode configure(const Cia402CoordinatorConfig &config) noexcept
    {
        if (!config.scale.valid() || config.confirm_timeout_cycles == 0U ||
            config.confirm_timeout_cycles > Cia402CoordinatorConfig::MaxConfirmTimeoutCycles)
        {
            configured_ = false;
            latched_ = true;
            waiting_cycles_ = 0U;
            has_last_sequence_ = false;
            last_sequence_ = 0U;
            has_staged_target_ = false;
            return rt::ErrorCode::invalid_argument;
        }
        FeedbackGuard candidate;
        if (candidate.configure(config.guard) != rt::ErrorCode::ok)
        {
            configured_ = false;
            latched_ = true;
            waiting_cycles_ = 0U;
            has_last_sequence_ = false;
            last_sequence_ = 0U;
            has_staged_target_ = false;
            return rt::ErrorCode::invalid_argument;
        }
        config_ = config;
        guard_ = candidate;
        configured_ = true;
        latched_ = false;
        waiting_cycles_ = 0U;
        has_last_sequence_ = false;
        last_sequence_ = 0U;
        has_staged_target_ = false;
        return rt::ErrorCode::ok;
    }

    const Cia402CoordinatorConfig &config() const noexcept { return config_; }

    bool latched() const noexcept { return latched_; }
    bool waiting_enable() const noexcept { return waiting_cycles_ > 0U; }
    bool has_staged_target() const noexcept { return has_staged_target_; }

    void clear_staged_target() noexcept { has_staged_target_ = false; }

    bool is_sample_fresh(const Cia402CycleSample &sample) const noexcept
    {
        return sample.transport_ok && sample.sample_current && sample.has_sequence &&
               (!has_last_sequence_ || sample.sequence > last_sequence_);
    }

    bool has_missing_channels(const Cia402CycleSample &sample) const noexcept
    {
        return !sample.position_valid ||
               (!sample.has_velocity && config_.guard.max_velocity_abs > 0.0) ||
               (!sample.has_acceleration && config_.guard.max_acceleration_abs > 0.0) ||
               (!sample.has_torque && config_.guard.max_torque_abs > 0.0);
    }

    FeedbackGuardOutcome preview_feedback_outcome(const Cia402CycleSample &sample,
                                                  double position, bool axis_powered,
                                                  bool ignore_guard_latch = false) const noexcept
    {
        if (!configured_)
        {
            return FeedbackGuardOutcome::tripped;
        }
        if (!ignore_guard_latch && guard_.tripped())
        {
            return FeedbackGuardOutcome::tripped;
        }
        bool fault = !std::isfinite(position) ||
                     (sample.has_velocity && !std::isfinite(sample.velocity)) ||
                     (sample.has_acceleration && !std::isfinite(sample.acceleration)) ||
                     (sample.has_torque && !std::isfinite(sample.torque));
        if (!fault && axis_powered && !ignore_guard_latch && guard_.primed() &&
            config_.guard.max_position_step > 0.0 &&
            std::fabs(position - guard_.last_valid_position()) > config_.guard.max_position_step)
        {
            fault = true;
        }
        if (!fault && sample.has_velocity && config_.guard.max_velocity_abs > 0.0 &&
            std::fabs(sample.velocity) > config_.guard.max_velocity_abs)
        {
            fault = true;
        }
        if (!fault && sample.has_acceleration && config_.guard.max_acceleration_abs > 0.0 &&
            std::fabs(sample.acceleration) > config_.guard.max_acceleration_abs)
        {
            fault = true;
        }
        if (!fault && sample.has_torque && config_.guard.max_torque_abs > 0.0 &&
            std::fabs(sample.torque) > config_.guard.max_torque_abs)
        {
            fault = true;
        }
        if (!fault)
        {
            return FeedbackGuardOutcome::applied;
        }
        if (!axis_powered || ignore_guard_latch)
        {
            return FeedbackGuardOutcome::tripped;
        }
        return (guard_.consecutive_rejects() + 1U >= config_.guard.max_consecutive_rejects)
                   ? FeedbackGuardOutcome::tripped
                   : FeedbackGuardOutcome::rejected_held;
    }

    rt::ErrorCode stage_target(const axis::AxisModel &axis, double position) noexcept
    {
        if (!configured_ || latched_ || !axis.powered() || has_staged_target_)
        {
            return rt::ErrorCode::precondition_failed;
        }
        staged_target_ = position;
        has_staged_target_ = true;
        return rt::ErrorCode::ok;
    }

    Cia402StepOutput step(axis::AxisModel &axis, const Cia402CycleSample &sample,
                          Cia402CoordinatorRequest request = Cia402CoordinatorRequest::none) noexcept
    {
        Cia402StepOutput output{};
        output.cycle = cycle_++;
        output.outcome = process(axis, sample, request, output);
        output.axis_status = axis.status();
        return output;
    }

  private:
    Cia402StepOutcome trip(axis::AxisModel &axis, Cia402StepOutcome cause) noexcept
    {
        has_staged_target_ = false;
        waiting_cycles_ = 0U;
        latched_ = true;
        axis.set_power_feedback(false);
        return cause;
    }

    FeedbackGuardOutcome apply_feedback(axis::AxisModel &axis, const Cia402CycleSample &sample,
                                        double position) noexcept
    {
        // Optional velocity/acceleration/torque channels preserve previous actuals
        // when absent; validity is carried on Cia402CycleSample rather than ServoFeedback.
        const axis::AxisSnapshot &snap = axis.snapshot();
        ServoFeedback feedback{};
        feedback.position = position;
        feedback.velocity = sample.has_velocity ? sample.velocity : snap.actual_velocity;
        feedback.acceleration =
            sample.has_acceleration ? sample.acceleration : snap.actual_acceleration;
        feedback.torque = sample.has_torque ? sample.torque : snap.actual_torque;
        for (std::size_t i = 0U; i < ServoFeedback::DigitalInputCount; ++i)
        {
            feedback.digital_inputs[i] = sample.digital_inputs[i];
        }
        feedback.info = sample.info;
        (void)guard_.apply(axis, feedback);
        return guard_.last_outcome();
    }

    Cia402StepOutcome process(axis::AxisModel &axis, const Cia402CycleSample &sample,
                              Cia402CoordinatorRequest request, Cia402StepOutput &output) noexcept
    {
        if (!configured_)
        {
            latched_ = true;
            return Cia402StepOutcome::latched_fault;
        }

        const bool fresh = is_sample_fresh(sample);
        if (fresh)
        {
            has_last_sequence_ = true;
            last_sequence_ = sample.sequence;
        }

        const rt::Result<double> decoded_pos = config_.scale.decode(sample.raw_position_counts);
        const rt::Result<Cia402State> decoded_state = decode_cia402_statusword(sample.statusword);
        const bool missing = has_missing_channels(sample);

        if (latched_)
        {
            has_staged_target_ = false;
            if (request != Cia402CoordinatorRequest::reset || !fresh || missing || !decoded_pos ||
                !sample.stationary || !decoded_state ||
                decoded_state.value() != Cia402State::switch_on_disabled ||
                !sample.power_available || sample.handshake_denied ||
                guard_.configure(config_.guard) != rt::ErrorCode::ok)
            {
                return Cia402StepOutcome::latched_fault;
            }
            guard_.reset();
            if (apply_feedback(axis, sample, decoded_pos.value()) != FeedbackGuardOutcome::applied)
            {
                return Cia402StepOutcome::latched_fault;
            }
            if (axis.status() == axis::AxisStatus::errorstop &&
                axis.reset_error() != rt::ErrorCode::ok)
            {
                return Cia402StepOutcome::latched_fault;
            }
            // Clear primed position anchor while unpowered so disabled travel before
            // re-enable does not falsely trip position_jump on enable confirmation.
            guard_.reset();
            waiting_cycles_ = 0U;
            has_staged_target_ = false;
            latched_ = false;
            return Cia402StepOutcome::reset_complete;
        }

        if (!axis.powered())
        {
            has_staged_target_ = false;
        }
        if (!axis.powered() && waiting_cycles_ == 0U && request != Cia402CoordinatorRequest::enable)
        {
            guard_.reset();
            return Cia402StepOutcome::idle;
        }
        if (!sample.transport_ok)
        {
            return trip(axis, Cia402StepOutcome::transport_fault);
        }
        if (!fresh)
        {
            return trip(axis, Cia402StepOutcome::stale_fault);
        }
        if (missing)
        {
            return trip(axis, Cia402StepOutcome::missing_fault);
        }
        if (!sample.power_available || !decoded_state ||
            decoded_state.value() == Cia402State::fault ||
            decoded_state.value() == Cia402State::fault_reaction_active)
        {
            return trip(axis, Cia402StepOutcome::drive_fault);
        }
        if (sample.handshake_denied)
        {
            return trip(axis, Cia402StepOutcome::handshake_fault);
        }
        if (!decoded_pos)
        {
            return trip(axis, Cia402StepOutcome::range_fault);
        }
        if (!axis.powered() && sample.motion_due)
        {
            return trip(axis, Cia402StepOutcome::starved_fault);
        }

        const bool confirmed = (decoded_state.value() == Cia402State::operation_enabled) &&
                               (sample.mode_display == Cia402ModeCsp);
        if (axis.powered() && !confirmed)
        {
            return trip(axis, Cia402StepOutcome::drive_fault);
        }
        if (!axis.powered() && (!confirmed || !sample.stationary))
        {
            ++waiting_cycles_;
            if (waiting_cycles_ >= config_.confirm_timeout_cycles)
            {
                return trip(axis, Cia402StepOutcome::handshake_fault);
            }
            return Cia402StepOutcome::waiting;
        }

        if (!axis.powered())
        {
            // Reset primed position-jump anchor prior to first-enable alignment while
            // preserving non-finite and velocity/acceleration/torque toxicity checks.
            guard_.reset();
        }
        const FeedbackGuardOutcome guard_outcome =
            apply_feedback(axis, sample, decoded_pos.value());
        if (axis.powered() && guard_outcome == FeedbackGuardOutcome::rejected_held)
        {
            if (sample.motion_due && !has_staged_target_)
            {
                return trip(axis, Cia402StepOutcome::starved_fault);
            }
            return Cia402StepOutcome::held;
        }
        if (guard_outcome != FeedbackGuardOutcome::applied)
        {
            return trip(axis, Cia402StepOutcome::rejected_fault);
        }

        if (!axis.powered())
        {
            waiting_cycles_ = 0U;
            has_staged_target_ = false;
            axis.set_power_feedback(true);
            if (axis.set_position(decoded_pos.value()) != rt::ErrorCode::ok ||
                axis.set_power(true) != rt::ErrorCode::ok ||
                guard_.reanchor(decoded_pos.value()) != rt::ErrorCode::ok)
            {
                return trip(axis, Cia402StepOutcome::drive_fault);
            }
            output.has_target_counts = true;
            output.target_counts = sample.raw_position_counts;
            return Cia402StepOutcome::aligned;
        }

        if (!has_staged_target_)
        {
            return sample.motion_due ? trip(axis, Cia402StepOutcome::starved_fault)
                                     : Cia402StepOutcome::idle;
        }
        const rt::Result<std::int32_t> encoded = config_.scale.encode(staged_target_);
        has_staged_target_ = false;
        if (!encoded)
        {
            return trip(axis, Cia402StepOutcome::range_fault);
        }
        output.has_target_counts = true;
        output.target_counts = encoded.value();
        return Cia402StepOutcome::sent;
    }

    Cia402CoordinatorConfig config_{};
    FeedbackGuard guard_{};
    std::uint64_t cycle_ = 0U;
    std::uint32_t waiting_cycles_ = 0U;
    bool configured_ = false;
    bool latched_ = true;
    bool has_last_sequence_ = false;
    std::uint64_t last_sequence_ = 0U;
    bool has_staged_target_ = false;
    double staged_target_ = 0.0;
};

} // namespace plcopen::core::adapters
