#pragma once

// KB-119: zero-allocation integer-nanosecond distributed clock (DC) SYNC0
// phase-locked loop and cycle timing/WKC/starvation budget monitor
// (doc/compliance/dc-phase-sync-semantics.md).
// Shared by in-process and X5 IPC fieldbus hosts without OS clock, socket,
// heap allocation, exception, or floating-point dependencies.

#include <algorithm>
#include <cstdint>
#include <limits>

#include "rt/error.h"

namespace plcopen::core::adapters
{

inline constexpr std::int64_t DcSyncMinPeriodNs = 100000LL;
inline constexpr std::int64_t DcSyncMaxPeriodNs = 100000000LL;
inline constexpr std::int64_t DcSyncDefaultPeriodNs = 1000000LL;
inline constexpr std::int64_t DcSyncMaxKpPermille = 1000LL;
inline constexpr std::int64_t DcSyncMaxKiPpm = 200000LL;
inline constexpr std::uint32_t DcSyncMaxLockConfirmCycles = 1024U;

namespace detail
{

constexpr std::int64_t clamp_i64(std::int64_t value, std::int64_t low, std::int64_t high) noexcept
{
    if (value < low)
    {
        return low;
    }
    if (value > high)
    {
        return high;
    }
    return value;
}

constexpr bool checked_sub_i64(std::int64_t lhs, std::int64_t rhs, std::int64_t &out) noexcept
{
    if ((rhs < 0 && lhs > std::numeric_limits<std::int64_t>::max() + rhs) ||
        (rhs > 0 && lhs < std::numeric_limits<std::int64_t>::min() + rhs))
    {
        return false;
    }
    out = lhs - rhs;
    return true;
}

constexpr bool checked_abs_i64(std::int64_t value, std::int64_t &out) noexcept
{
    if (value == std::numeric_limits<std::int64_t>::min())
    {
        return false;
    }
    out = (value < 0) ? -value : value;
    return true;
}

constexpr bool valid_dc_period_and_offset(std::int64_t period_ns,
                                          std::int64_t target_offset_ns) noexcept
{
    if (period_ns < DcSyncMinPeriodNs || period_ns > DcSyncMaxPeriodNs)
    {
        return false;
    }
    const std::int64_t half_period = period_ns / 2LL;
    return target_offset_ns > -half_period && target_offset_ns <= half_period;
}

} // namespace detail

// Folds (slave_dc_ns - target_offset_ns) modulo period_ns into the half-open
// interval [-period_ns / 2, +period_ns / 2) using pure 64-bit integer modular
// reduction, safe across negative timestamps and 10^18 ns epochs without
// signed overflow.
constexpr rt::ErrorCode wrap_dc_phase_error_ns(std::int64_t slave_dc_ns,
                                               std::int64_t target_offset_ns,
                                               std::int64_t period_ns,
                                               std::int64_t &out_error_ns) noexcept
{
    if (!detail::valid_dc_period_and_offset(period_ns, target_offset_ns))
    {
        return rt::ErrorCode::invalid_argument;
    }

    std::int64_t rem_slave = slave_dc_ns % period_ns;
    if (rem_slave < 0)
    {
        rem_slave += period_ns;
    }
    std::int64_t rem_offset = target_offset_ns % period_ns;
    if (rem_offset < 0)
    {
        rem_offset += period_ns;
    }

    std::int64_t diff = rem_slave - rem_offset;
    if (diff < 0)
    {
        diff += period_ns;
    }

    const std::int64_t upper_half = period_ns - (period_ns / 2LL);
    out_error_ns = (diff >= upper_half) ? (diff - period_ns) : diff;
    return rt::ErrorCode::ok;
}

constexpr rt::Result<std::int64_t> wrap_dc_phase_error_ns(std::int64_t slave_dc_ns,
                                                          std::int64_t target_offset_ns,
                                                          std::int64_t period_ns) noexcept
{
    std::int64_t wrapped = 0;
    const rt::ErrorCode code =
        wrap_dc_phase_error_ns(slave_dc_ns, target_offset_ns, period_ns, wrapped);
    if (code != rt::ErrorCode::ok)
    {
        return rt::Result<std::int64_t>::failure(code);
    }
    return rt::Result<std::int64_t>::success(wrapped);
}

struct DcPhaseServoConfig
{
    std::int64_t period_ns = DcSyncDefaultPeriodNs;
    std::int64_t target_offset_ns = 0;
    std::int64_t kp_permille = 150;
    std::int64_t ki_ppm = 5000;
    std::int64_t max_adjust_ns = 20000;
    std::int64_t lock_tolerance_ns = 5000;
    std::int64_t unlock_threshold_ns = 25000;
    std::uint32_t lock_confirm_cycles = 32U;
};

struct DcPhaseStepOutput
{
    bool dc_valid = false;
    std::int64_t phase_error_ns = 0;
    std::int64_t adjust_ns = 0;
    std::int64_t next_period_ns = 0;
    bool locked = false;
    std::uint32_t consecutive_in_band_cycles = 0U;
};

class DcPhaseServo
{
  public:
    rt::ErrorCode configure(const DcPhaseServoConfig &config) noexcept
    {
        if (!detail::valid_dc_period_and_offset(config.period_ns, config.target_offset_ns) ||
            config.kp_permille < 0 || config.kp_permille > DcSyncMaxKpPermille ||
            config.ki_ppm < 0 || config.ki_ppm > DcSyncMaxKiPpm || config.max_adjust_ns < 1 ||
            config.max_adjust_ns > (config.period_ns / 10LL) || config.lock_tolerance_ns < 1 ||
            config.lock_tolerance_ns > (config.period_ns / 4LL) ||
            config.unlock_threshold_ns < config.lock_tolerance_ns ||
            config.unlock_threshold_ns > (config.period_ns / 2LL) ||
            config.lock_confirm_cycles < 1U ||
            config.lock_confirm_cycles > DcSyncMaxLockConfirmCycles)
        {
            return rt::ErrorCode::invalid_argument;
        }

        config_ = config;
        configured_ = true;
        reset();
        return rt::ErrorCode::ok;
    }

    void reset() noexcept
    {
        integral_ppm_acc_ = 0;
        last_phase_error_ns_ = 0;
        last_adjust_ns_ = 0;
        consecutive_in_band_cycles_ = 0U;
        locked_ = false;
    }

    bool configured() const noexcept { return configured_; }
    const DcPhaseServoConfig &config() const noexcept { return config_; }
    bool locked() const noexcept { return locked_; }
    std::uint32_t consecutive_in_band_cycles() const noexcept
    {
        return consecutive_in_band_cycles_;
    }
    std::int64_t integral_ppm() const noexcept { return integral_ppm_acc_; }
    std::int64_t last_phase_error_ns() const noexcept { return last_phase_error_ns_; }
    std::int64_t last_adjust_ns() const noexcept { return last_adjust_ns_; }

    // Positive phase_error_ns means master woke late relative to target_offset_ns
    // on the reference slave DC clock, so adjust_ns > 0 shortens next_period_ns.
    rt::ErrorCode step(bool dc_valid, std::int64_t slave_dc_ns, DcPhaseStepOutput &out) noexcept
    {
        if (!configured_)
        {
            out = {};
            return rt::ErrorCode::precondition_failed;
        }

        if (!dc_valid)
        {
            locked_ = false;
            consecutive_in_band_cycles_ = 0U;
            last_phase_error_ns_ = 0;
            last_adjust_ns_ = 0;
            out.dc_valid = false;
            out.phase_error_ns = 0;
            out.adjust_ns = 0;
            out.next_period_ns = config_.period_ns;
            out.locked = false;
            out.consecutive_in_band_cycles = 0U;
            return rt::ErrorCode::ok;
        }

        std::int64_t phase_error_ns = 0;
        const rt::ErrorCode wrap_code = wrap_dc_phase_error_ns(
            slave_dc_ns, config_.target_offset_ns, config_.period_ns, phase_error_ns);
        if (wrap_code != rt::ErrorCode::ok)
        {
            out = {};
            return wrap_code;
        }

        const std::int64_t abs_err =
            (phase_error_ns < 0) ? -phase_error_ns : phase_error_ns;
        if (abs_err > config_.unlock_threshold_ns)
        {
            locked_ = false;
            consecutive_in_band_cycles_ = 0U;
        }
        else if (abs_err <= config_.lock_tolerance_ns)
        {
            if (consecutive_in_band_cycles_ < std::numeric_limits<std::uint32_t>::max())
            {
                ++consecutive_in_band_cycles_;
            }
            if (consecutive_in_band_cycles_ >= config_.lock_confirm_cycles)
            {
                locked_ = true;
            }
        }
        else
        {
            consecutive_in_band_cycles_ = 0U;
        }

        const std::int64_t integral_limit_ppm = config_.max_adjust_ns * 1000000LL;
        integral_ppm_acc_ = detail::clamp_i64(
            integral_ppm_acc_ + (config_.ki_ppm * phase_error_ns),
            -integral_limit_ppm,
            integral_limit_ppm);

        const std::int64_t p_term_ns = (config_.kp_permille * phase_error_ns) / 1000LL;
        const std::int64_t i_term_ns = integral_ppm_acc_ / 1000000LL;
        const std::int64_t adjust_ns = detail::clamp_i64(
            p_term_ns + i_term_ns, -config_.max_adjust_ns, config_.max_adjust_ns);
        const std::int64_t next_period_ns = config_.period_ns - adjust_ns;

        last_phase_error_ns_ = phase_error_ns;
        last_adjust_ns_ = adjust_ns;

        out.dc_valid = true;
        out.phase_error_ns = phase_error_ns;
        out.adjust_ns = adjust_ns;
        out.next_period_ns = next_period_ns;
        out.locked = locked_;
        out.consecutive_in_band_cycles = consecutive_in_band_cycles_;
        return rt::ErrorCode::ok;
    }

  private:
    DcPhaseServoConfig config_{};
    std::int64_t integral_ppm_acc_ = 0;
    std::int64_t last_phase_error_ns_ = 0;
    std::int64_t last_adjust_ns_ = 0;
    std::uint32_t consecutive_in_band_cycles_ = 0U;
    bool configured_ = false;
    bool locked_ = false;
};

struct FieldbusCycleMonitorConfig
{
    std::int64_t period_ns = DcSyncDefaultPeriodNs;
    std::int64_t io_budget_ns = 100000LL;
    std::uint16_t expected_wkc = 3U;
};

struct FieldbusCycleSample
{
    std::int64_t scheduled_wakeup_ns = 0;
    std::int64_t actual_wakeup_ns = 0;
    std::int64_t io_duration_ns = 0;
    std::int64_t cycle_total_ns = 0;
    bool dc_valid = false;
    std::int64_t dc_phase_error_ns = 0;
    std::uint16_t observed_wkc = 0U;
    bool planning_starved = false;
};

struct FieldbusCycleSummary
{
    std::uint64_t total_cycles = 0U;
    std::int64_t min_wakeup_latency_ns = 0;
    std::int64_t max_wakeup_latency_ns = 0;
    std::int64_t max_abs_wakeup_latency_ns = 0;
    std::uint64_t interval_samples = 0U;
    std::int64_t min_interval_error_ns = 0;
    std::int64_t max_interval_error_ns = 0;
    std::int64_t max_abs_interval_error_ns = 0;
    std::uint64_t missed_tick_count = 0U;
    std::int64_t max_io_duration_ns = 0;
    std::uint64_t io_budget_exceeded_count = 0U;
    std::uint64_t overrun_count = 0U;
    std::uint64_t wkc_mismatch_count = 0U;
    std::uint64_t dc_samples = 0U;
    std::int64_t min_dc_phase_error_ns = 0;
    std::int64_t max_dc_phase_error_ns = 0;
    std::int64_t max_abs_dc_phase_error_ns = 0;
    std::uint64_t starvation_count = 0U;
    std::uint64_t timestamp_violation_count = 0U;
};

class FieldbusCycleMonitor
{
  public:
    rt::ErrorCode configure(const FieldbusCycleMonitorConfig &config) noexcept
    {
        if (config.period_ns < DcSyncMinPeriodNs || config.period_ns > DcSyncMaxPeriodNs ||
            config.io_budget_ns < 1 || config.io_budget_ns > config.period_ns ||
            config.expected_wkc == 0U)
        {
            return rt::ErrorCode::invalid_argument;
        }

        config_ = config;
        configured_ = true;
        reset();
        return rt::ErrorCode::ok;
    }

    void reset() noexcept
    {
        summary_ = {};
        prev_actual_wakeup_ns_ = 0;
        has_prev_wakeup_ = false;
    }

    bool configured() const noexcept { return configured_; }
    const FieldbusCycleMonitorConfig &config() const noexcept { return config_; }
    const FieldbusCycleSummary &summary() const noexcept { return summary_; }

    rt::ErrorCode record(const FieldbusCycleSample &sample) noexcept
    {
        if (!configured_)
        {
            return rt::ErrorCode::precondition_failed;
        }

        if (sample.io_duration_ns < 0 || sample.cycle_total_ns < 0 ||
            (has_prev_wakeup_ && sample.actual_wakeup_ns <= prev_actual_wakeup_ns_))
        {
            ++summary_.timestamp_violation_count;
            return rt::ErrorCode::invalid_argument;
        }

        std::int64_t wakeup_latency_ns = 0;
        std::int64_t abs_wakeup_latency_ns = 0;
        if (!detail::checked_sub_i64(
                sample.actual_wakeup_ns, sample.scheduled_wakeup_ns, wakeup_latency_ns) ||
            !detail::checked_abs_i64(wakeup_latency_ns, abs_wakeup_latency_ns))
        {
            ++summary_.timestamp_violation_count;
            return rt::ErrorCode::invalid_argument;
        }

        std::int64_t interval_ns = 0;
        std::int64_t interval_error_ns = 0;
        std::int64_t abs_interval_error_ns = 0;
        if (has_prev_wakeup_)
        {
            if (!detail::checked_sub_i64(
                    sample.actual_wakeup_ns, prev_actual_wakeup_ns_, interval_ns))
            {
                ++summary_.timestamp_violation_count;
                return rt::ErrorCode::invalid_argument;
            }
            interval_error_ns = interval_ns - config_.period_ns;
            if (!detail::checked_abs_i64(interval_error_ns, abs_interval_error_ns))
            {
                ++summary_.timestamp_violation_count;
                return rt::ErrorCode::invalid_argument;
            }
        }

        std::int64_t abs_dc_phase_error_ns = 0;
        if (sample.dc_valid &&
            !detail::checked_abs_i64(sample.dc_phase_error_ns, abs_dc_phase_error_ns))
        {
            ++summary_.timestamp_violation_count;
            return rt::ErrorCode::invalid_argument;
        }

        if (summary_.total_cycles == 0U)
        {
            summary_.min_wakeup_latency_ns = wakeup_latency_ns;
            summary_.max_wakeup_latency_ns = wakeup_latency_ns;
            summary_.max_abs_wakeup_latency_ns = abs_wakeup_latency_ns;
        }
        else
        {
            summary_.min_wakeup_latency_ns =
                (std::min)(wakeup_latency_ns, summary_.min_wakeup_latency_ns);
            summary_.max_wakeup_latency_ns =
                (std::max)(wakeup_latency_ns, summary_.max_wakeup_latency_ns);
            summary_.max_abs_wakeup_latency_ns =
                (std::max)(abs_wakeup_latency_ns, summary_.max_abs_wakeup_latency_ns);
        }

        if (has_prev_wakeup_)
        {
            if (summary_.interval_samples == 0U)
            {
                summary_.min_interval_error_ns = interval_error_ns;
                summary_.max_interval_error_ns = interval_error_ns;
                summary_.max_abs_interval_error_ns = abs_interval_error_ns;
            }
            else
            {
                summary_.min_interval_error_ns =
                    (std::min)(interval_error_ns, summary_.min_interval_error_ns);
                summary_.max_interval_error_ns =
                    (std::max)(interval_error_ns, summary_.max_interval_error_ns);
                summary_.max_abs_interval_error_ns =
                    (std::max)(abs_interval_error_ns, summary_.max_abs_interval_error_ns);
            }
            ++summary_.interval_samples;

            if (interval_ns >= 2LL * config_.period_ns)
            {
                summary_.missed_tick_count +=
                    static_cast<std::uint64_t>((interval_ns / config_.period_ns) - 1LL);
            }
        }

        ++summary_.total_cycles;
        prev_actual_wakeup_ns_ = sample.actual_wakeup_ns;
        has_prev_wakeup_ = true;

        summary_.max_io_duration_ns =
            (std::max)(sample.io_duration_ns, summary_.max_io_duration_ns);
        if (sample.io_duration_ns > config_.io_budget_ns)
        {
            ++summary_.io_budget_exceeded_count;
        }
        if (sample.cycle_total_ns > config_.period_ns)
        {
            ++summary_.overrun_count;
        }
        if (sample.observed_wkc != config_.expected_wkc)
        {
            ++summary_.wkc_mismatch_count;
        }

        if (sample.dc_valid)
        {
            if (summary_.dc_samples == 0U)
            {
                summary_.min_dc_phase_error_ns = sample.dc_phase_error_ns;
                summary_.max_dc_phase_error_ns = sample.dc_phase_error_ns;
                summary_.max_abs_dc_phase_error_ns = abs_dc_phase_error_ns;
            }
            else
            {
                summary_.min_dc_phase_error_ns =
                    (std::min)(sample.dc_phase_error_ns, summary_.min_dc_phase_error_ns);
                summary_.max_dc_phase_error_ns =
                    (std::max)(sample.dc_phase_error_ns, summary_.max_dc_phase_error_ns);
                summary_.max_abs_dc_phase_error_ns =
                    (std::max)(abs_dc_phase_error_ns, summary_.max_abs_dc_phase_error_ns);
            }
            ++summary_.dc_samples;
        }

        if (sample.planning_starved)
        {
            ++summary_.starvation_count;
        }

        return rt::ErrorCode::ok;
    }

    bool passes_timing_gate(std::int64_t max_abs_interval_err_ns,
                            std::int64_t max_abs_dc_err_ns) const noexcept
    {
        if (!configured_ || max_abs_interval_err_ns < 0 || max_abs_dc_err_ns < 0)
        {
            return false;
        }
        if (summary_.total_cycles == 0U || summary_.overrun_count != 0U ||
            summary_.missed_tick_count != 0U || summary_.wkc_mismatch_count != 0U ||
            summary_.starvation_count != 0U || summary_.timestamp_violation_count != 0U)
        {
            return false;
        }
        if (summary_.max_abs_interval_error_ns > max_abs_interval_err_ns ||
            summary_.max_abs_dc_phase_error_ns > max_abs_dc_err_ns)
        {
            return false;
        }
        return true;
    }

  private:
    FieldbusCycleMonitorConfig config_{};
    FieldbusCycleSummary summary_{};
    std::int64_t prev_actual_wakeup_ns_ = 0;
    bool configured_ = false;
    bool has_prev_wakeup_ = false;
};

} // namespace plcopen::core::adapters
