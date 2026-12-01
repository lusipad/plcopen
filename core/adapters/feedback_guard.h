#pragma once

// T28 (KB-105): deterministic, allocation-free feedback toxicity guard for the
// cycle boundary (doc/compliance/feedback-toxicity-semantics.md). Rejects
// non-finite values, per-tick position jumps, and velocity/acceleration/torque
// envelope violations before any sample reaches AxisModel::set_actual_feedback.

#include <cmath>
#include <cstdint>

#include "adapters/servo.h"
#include "axis/state.h"
#include "rt/error.h"

namespace plcopen::core::adapters
{

enum class FeedbackFaultKind
{
    none = 0,
    non_finite,
    position_jump,
    velocity_envelope,
    acceleration_envelope,
    torque_envelope,
    latched_tripped,
};

enum class FeedbackGuardOutcome
{
    none = 0,
    applied,
    rejected_held,
    tripped,
};

struct FeedbackGuardConfig
{
    // Non-negative thresholds; 0.0 disables checking for that channel.
    double max_position_step = 0.0;
    double max_velocity_abs = 0.0;
    double max_acceleration_abs = 0.0;
    double max_torque_abs = 0.0;
    // Consecutive rejected frames required to latch ErrorStop (1..16).
    std::uint32_t max_consecutive_rejects = 1;
};

class FeedbackGuard
{
public:
    static constexpr std::uint32_t MaxConsecutiveRejectLimit = 16;

    rt::ErrorCode configure(const FeedbackGuardConfig &config)
    {
        if(!valid_threshold(config.max_position_step) ||
           !valid_threshold(config.max_velocity_abs) ||
           !valid_threshold(config.max_acceleration_abs) ||
           !valid_threshold(config.max_torque_abs) ||
           config.max_consecutive_rejects == 0U ||
           config.max_consecutive_rejects > MaxConsecutiveRejectLimit) {
            return rt::ErrorCode::invalid_argument;
        }
        config_ = config;
        return rt::ErrorCode::ok;
    }

    const FeedbackGuardConfig &config() const { return config_; }

    void reset()
    {
        primed_ = false;
        tripped_ = false;
        last_valid_position_ = 0.0;
        consecutive_rejects_ = 0U;
        last_fault_ = FeedbackFaultKind::none;
        last_outcome_ = FeedbackGuardOutcome::none;
    }

    // Re-anchors the position reference after an intentional coordinate remap
    // (such as homing or MC_SetPosition) so the next frame is not flagged.
    rt::ErrorCode reanchor(double position)
    {
        if(tripped_) {
            return rt::ErrorCode::precondition_failed;
        }
        if(!std::isfinite(position)) {
            return rt::ErrorCode::invalid_argument;
        }
        primed_ = true;
        last_valid_position_ = position;
        consecutive_rejects_ = 0U;
        return rt::ErrorCode::ok;
    }

    // Applies feedback through toxicity checks.
    // Returns:
    //   - ok with last_outcome() == applied: frame accepted and bridged.
    //   - ok with last_outcome() == rejected_held: frame dropped below K;
    //     axis actuals/IO and last_valid_position_ remain anchored at last
    //     clean sample.
    //   - precondition_failed with last_outcome() == tripped: reached K
    //     consecutive rejects (or already latched); calls
    //     axis.set_power_feedback(false), which drives a powered axis into
    //     ErrorStop (an already-disabled axis remains disabled).
    rt::ErrorCode apply(axis::AxisModel &axis, const ServoFeedback &feedback)
    {
        if(tripped_) {
            last_fault_ = FeedbackFaultKind::latched_tripped;
            last_outcome_ = FeedbackGuardOutcome::tripped;
            return rt::ErrorCode::precondition_failed;
        }

        const FeedbackFaultKind fault = classify_fault(feedback);
        if(fault != FeedbackFaultKind::none) {
            return record_rejection(axis, fault, rt::ErrorCode::ok);
        }

        const rt::ErrorCode bridged = bridge_feedback(axis, feedback);
        if(bridged != rt::ErrorCode::ok) {
            return record_rejection(axis, FeedbackFaultKind::non_finite, bridged);
        }

        primed_ = true;
        last_valid_position_ = feedback.position;
        consecutive_rejects_ = 0U;
        last_outcome_ = FeedbackGuardOutcome::applied;
        return rt::ErrorCode::ok;
    }

    bool primed() const { return primed_; }
    bool tripped() const { return tripped_; }
    double last_valid_position() const { return last_valid_position_; }
    std::uint32_t consecutive_rejects() const { return consecutive_rejects_; }
    std::uint64_t total_rejects() const { return total_rejects_; }
    FeedbackFaultKind last_fault() const { return last_fault_; }
    FeedbackGuardOutcome last_outcome() const { return last_outcome_; }

private:
    rt::ErrorCode record_rejection(axis::AxisModel &axis,
                                   FeedbackFaultKind fault,
                                   rt::ErrorCode hold_code)
    {
        last_fault_ = fault;
        ++total_rejects_;
        ++consecutive_rejects_;
        if(consecutive_rejects_ >= config_.max_consecutive_rejects) {
            tripped_ = true;
            last_outcome_ = FeedbackGuardOutcome::tripped;
            (void)axis.set_power_feedback(false);
            return rt::ErrorCode::precondition_failed;
        }
        last_outcome_ = FeedbackGuardOutcome::rejected_held;
        return hold_code;
    }
    static bool valid_threshold(double value)
    {
        return std::isfinite(value) && value >= 0.0;
    }

    FeedbackFaultKind classify_fault(const ServoFeedback &feedback) const
    {
        if(!std::isfinite(feedback.position) || !std::isfinite(feedback.velocity) ||
           !std::isfinite(feedback.acceleration) || !std::isfinite(feedback.torque)) {
            return FeedbackFaultKind::non_finite;
        }
        if(primed_ && config_.max_position_step > 0.0 &&
           std::fabs(feedback.position - last_valid_position_) > config_.max_position_step) {
            return FeedbackFaultKind::position_jump;
        }
        if(config_.max_velocity_abs > 0.0 &&
           std::fabs(feedback.velocity) > config_.max_velocity_abs) {
            return FeedbackFaultKind::velocity_envelope;
        }
        if(config_.max_acceleration_abs > 0.0 &&
           std::fabs(feedback.acceleration) > config_.max_acceleration_abs) {
            return FeedbackFaultKind::acceleration_envelope;
        }
        if(config_.max_torque_abs > 0.0 &&
           std::fabs(feedback.torque) > config_.max_torque_abs) {
            return FeedbackFaultKind::torque_envelope;
        }
        return FeedbackFaultKind::none;
    }

    FeedbackGuardConfig config_{};
    bool primed_ = false;
    bool tripped_ = false;
    double last_valid_position_ = 0.0;
    std::uint32_t consecutive_rejects_ = 0U;
    std::uint64_t total_rejects_ = 0U;
    FeedbackFaultKind last_fault_ = FeedbackFaultKind::none;
    FeedbackGuardOutcome last_outcome_ = FeedbackGuardOutcome::none;
};

} // namespace plcopen::core::adapters
