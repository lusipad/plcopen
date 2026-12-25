#pragma once

// KB-120: deterministic, zero-allocation master-call boundary single-axis CiA 402
// fieldbus bridge supporting direct in-process execution, X5 ServoIpcRegion
// shared-memory lockstep execution, and touch-probe latch verification
// (doc/compliance/cia402-fieldbus-bridge-semantics.md).

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

#include "adapters/cia402.h"
#include "adapters/cia402_axis_coordinator.h"
#include "adapters/cia402_pdo_replay.h"
#include "adapters/cia402_static_mapping.h"
#include "adapters/ipc_transport.h"
#include "rt/error.h"
#include "rt/ipc_channel.h"

namespace plcopen::core::adapters
{

inline constexpr std::uint16_t Cia402CwDisableVoltage = 0x0000U;
inline constexpr std::uint16_t Cia402CwQuickStop = 0x0002U;
inline constexpr std::uint16_t Cia402CwShutdown = 0x0006U;
inline constexpr std::uint16_t Cia402CwSwitchOn = 0x0007U;
inline constexpr std::uint16_t Cia402CwEnableOp = 0x000FU;
inline constexpr std::uint16_t Cia402CwFaultReset = 0x0080U;

inline constexpr std::uint16_t Cia402ObjTouchProbeFunction = 0x60B8U;
inline constexpr std::uint16_t Cia402ObjTouchProbeStatus = 0x60B9U;
inline constexpr std::uint16_t Cia402ObjTouchProbePos1Pos = 0x60BAU;
inline constexpr std::uint16_t Cia402ObjTouchProbePos1Neg = 0x60BBU;

inline constexpr std::uint16_t Cia402Probe1EnabledBit = 0x0001U;
inline constexpr std::uint16_t Cia402Probe1PosStoredBit = 0x0002U;
inline constexpr std::uint16_t Cia402Probe1NegStoredBit = 0x0004U;

struct Cia402ExchangeMeta
{
    bool has_sequence = false;
    std::uint64_t sequence = 0U;
    bool stationary = false;
    bool dc_valid = false;
    std::int64_t slave_dc_ns = 0;
};

// Host fieldbus process-data callback contract (KB-125, SOEM 2.x alignment):
// - Cycle k=0 passes rx_bytes == nullptr and rx_len == 0U; the host must pre-fill
//   its output IOmap before loop entry (for example via mapper.pack_rx with
//   Cia402CwDisableVoltage and initial actual counts), preserve that buffer when
//   rx_bytes == nullptr, and still execute the bus send+receive cycle.
// - Shutdown (disable / quick_stop) and fault trips buffer the final RxPDO inside
//   pending_rx_ for the following exchange; the host must flush at least 1 extra
//   cycle (or transmit pending_rx_bytes()) before exiting its RT loop.
// - Negative bus receive counts (such as EC_NOFRAME < 0) must be clamped to
//   wkc_out = 0U with a non-ok ErrorCode rather than cast directly to uint16_t.
// - meta_out.stationary defaults to false; the host must populate it from
//   observed encoder motion so enable alignment and fault reset can succeed.
using Cia402ProcessExchangeFn = rt::ErrorCode (*)(void *ctx, const std::uint8_t *rx_bytes,
                                                  std::uint8_t rx_len, std::uint8_t *tx_out,
                                                  std::uint8_t &tx_len_out,
                                                  std::uint16_t &wkc_out,
                                                  Cia402ExchangeMeta &meta_out) noexcept;

// Non-owning pointer lifecycle contract (KB-101, see core/README.md):
// - mapper and exchange_ctx must outlive any Cia402FieldbusBridge configured with them,
//   and mapper must remain admitted with the same config_version throughout operation.
// - profile is copied by value inside configure(); the raw pointer is cleared and not retained.
struct Cia402FieldbusBridgeConfig
{
    const Cia402StaticPdoMapper *mapper = nullptr;
    const Cia402StaticDriveProfile *profile = nullptr;
    Cia402CoordinatorConfig coordinator{};
    Cia402ProcessExchangeFn exchange_fn = nullptr;
    void *exchange_ctx = nullptr;
    std::uint16_t expected_wkc = 1U;
    std::uint32_t max_ipc_starvation_cycles = 3U;
};

struct Cia402TouchProbeSample
{
    bool mapped_status = false;
    std::uint16_t status_60b9 = 0U;
    bool pos_edge_latched = false;
    std::int32_t pos_latch_60ba = 0;
    bool neg_edge_latched = false;
    std::int32_t neg_latch_60bb = 0;
};

struct Cia402ProbeVerifyResult
{
    double hw_latch_position = 0.0;
    double sw_capture_position = 0.0;
    double abs_position_diff = 0.0;
    std::int64_t abs_tick_delta = 0;
    bool within_tolerance = false;
    bool out_of_tolerance = true;
};

namespace detail
{

struct ResolvedCia402ProbeOffsets
{
    bool has_rx_60b8 = false;
    std::uint8_t rx_60b8 = 0U;
    bool has_tx_60b9 = false;
    std::uint8_t tx_60b9 = 0U;
    bool has_tx_60ba = false;
    std::uint8_t tx_60ba = 0U;
    bool has_tx_60bb = false;
    std::uint8_t tx_60bb = 0U;
};

inline bool resolve_probe_offsets(const Cia402StaticDriveProfile &profile,
                                  ResolvedCia402ProbeOffsets &out) noexcept
{
    out = {};
    for (std::size_t i = 0U; i < static_cast<std::size_t>(profile.rx_entry_count); ++i)
    {
        const Cia402PdoEntrySpec &entry = profile.rx_entries[i];
        if (entry.index == Cia402ObjTouchProbeFunction && entry.subindex == 0x00U)
        {
            if (entry.bit_length != 16U)
            {
                return false;
            }
            out.has_rx_60b8 = true;
            out.rx_60b8 = entry.byte_offset;
        }
    }
    for (std::size_t i = 0U; i < static_cast<std::size_t>(profile.tx_entry_count); ++i)
    {
        const Cia402PdoEntrySpec &entry = profile.tx_entries[i];
        if (entry.index == Cia402ObjTouchProbeStatus && entry.subindex == 0x00U)
        {
            if (entry.bit_length != 16U)
            {
                return false;
            }
            out.has_tx_60b9 = true;
            out.tx_60b9 = entry.byte_offset;
        }
        else if (entry.index == Cia402ObjTouchProbePos1Pos && entry.subindex == 0x00U)
        {
            if (entry.bit_length != 32U)
            {
                return false;
            }
            out.has_tx_60ba = true;
            out.tx_60ba = entry.byte_offset;
        }
        else if (entry.index == Cia402ObjTouchProbePos1Neg && entry.subindex == 0x00U)
        {
            if (entry.bit_length != 32U)
            {
                return false;
            }
            out.has_tx_60bb = true;
            out.tx_60bb = entry.byte_offset;
        }
    }
    return true;
}

template <std::size_t Depth>
inline bool valid_running_ipc_region(const ipc::ServoIpcRegion<Depth> &region) noexcept
{
    return region.attach_status() == ipc::AttachStatus::ok &&
           region.state() == ipc::TransportState::running && region.header.axis_count >= 1U &&
           region.header.axis_count <= ipc::MaxAxes;
}

} // namespace detail

inline rt::ErrorCode unpack_touch_probe_tx(const Cia402StaticDriveProfile &profile,
                                           const std::uint8_t *tx_bytes, std::size_t tx_len,
                                           Cia402TouchProbeSample &out) noexcept
{
    out = {};
    if (tx_bytes == nullptr || validate_drive_profile(profile) != rt::ErrorCode::ok)
    {
        return rt::ErrorCode::invalid_argument;
    }
    detail::ResolvedCia402ProbeOffsets probe{};
    if (!detail::resolve_probe_offsets(profile, probe))
    {
        return rt::ErrorCode::invalid_argument;
    }
    if (!probe.has_tx_60b9 || (!probe.has_tx_60ba && !probe.has_tx_60bb))
    {
        return rt::ErrorCode::unsupported;
    }
    if (tx_len != static_cast<std::size_t>(profile.tx_byte_length))
    {
        return rt::ErrorCode::out_of_range;
    }
    const rt::Result<std::uint16_t> status_word =
        read_pdo_le_u16(tx_bytes, tx_len, static_cast<std::size_t>(probe.tx_60b9));
    if (!status_word)
    {
        return status_word.error();
    }
    out.mapped_status = true;
    out.status_60b9 = status_word.value();
    if (probe.has_tx_60ba)
    {
        const rt::Result<std::int32_t> pos_counts =
            read_pdo_le_i32(tx_bytes, tx_len, static_cast<std::size_t>(probe.tx_60ba));
        if (!pos_counts)
        {
            out = {};
            return pos_counts.error();
        }
        out.pos_latch_60ba = pos_counts.value();
        out.pos_edge_latched = (out.status_60b9 & Cia402Probe1PosStoredBit) != 0U;
    }
    if (probe.has_tx_60bb)
    {
        const rt::Result<std::int32_t> neg_counts =
            read_pdo_le_i32(tx_bytes, tx_len, static_cast<std::size_t>(probe.tx_60bb));
        if (!neg_counts)
        {
            out = {};
            return neg_counts.error();
        }
        out.neg_latch_60bb = neg_counts.value();
        out.neg_edge_latched = (out.status_60b9 & Cia402Probe1NegStoredBit) != 0U;
    }
    return rt::ErrorCode::ok;
}

inline rt::ErrorCode verify_probe_latch_capture(std::int32_t hw_latch_counts,
                                                double sw_capture_position,
                                                Cia402PositionScale scale,
                                                std::int64_t abs_tick_delta,
                                                double max_position_tol,
                                                std::int64_t max_tick_delta,
                                                Cia402ProbeVerifyResult &out) noexcept
{
    out = {};
    if (!scale.valid() || !std::isfinite(sw_capture_position) || !std::isfinite(max_position_tol) ||
        max_position_tol < 0.0 || abs_tick_delta < 0 || max_tick_delta < 0)
    {
        return rt::ErrorCode::invalid_argument;
    }
    const rt::Result<double> hw_units = scale.decode(hw_latch_counts);
    if (!hw_units)
    {
        return hw_units.error();
    }
    const double diff = std::fabs(hw_units.value() - sw_capture_position);
    if (!std::isfinite(diff))
    {
        return rt::ErrorCode::out_of_range;
    }
    out.hw_latch_position = hw_units.value();
    out.sw_capture_position = sw_capture_position;
    out.abs_position_diff = diff;
    out.abs_tick_delta = abs_tick_delta;
    out.within_tolerance = (diff <= max_position_tol) && (abs_tick_delta <= max_tick_delta);
    out.out_of_tolerance = !out.within_tolerance;
    return rt::ErrorCode::ok;
}

enum class Cia402BridgeRequest : std::uint8_t
{
    none = 0,
    enable,
    disable,
    quick_stop,
    fault_reset,
};

struct Cia402BridgeCommand
{
    Cia402BridgeRequest request = Cia402BridgeRequest::none;
    bool has_target = false;
    double target_position = 0.0;
    std::uint16_t probe_function_60b8 = 0U;
    bool motion_due = false;
};

struct Cia402BridgeStepResult
{
    std::uint16_t wkc = 0U;
    std::uint16_t controlword = 0U;
    std::int32_t target_counts = 0;
    bool starvation_detected = false;
    std::uint32_t starvation_streak = 0U;
    bool probe_pos_rising_edge = false;
    bool probe_neg_rising_edge = false;
    bool transport_ok = false;
    bool sample_valid = false;
    std::uint16_t statusword = 0U;
    std::int32_t raw_position_counts = 0;
    std::int8_t mode_display = 0;
    bool has_error_code_603f = false;
    std::uint16_t error_code_603f = 0U;
    Cia402ExchangeMeta exchange_meta{};
    Cia402ProcessTraceRecord trace{};
    Cia402TouchProbeSample touch_probe{};
};

struct Cia402IpcOwners
{
    std::uint64_t setpoint_writer = 0x1001ULL;
    std::uint64_t feedback_reader = 0x1002ULL;
    std::uint64_t setpoint_reader = 0x2001ULL;
    std::uint64_t feedback_writer = 0x2002ULL;
    std::uint64_t status_writer = 0x2003ULL;
};

// KB-125: companion fixed-size control frame for split-process X5 IPC without
// altering ServoIpcRegion<8> (9344 B) or TransportHeader (128 B) ABI layout.
struct Cia402IpcControlFrame
{
    std::uint64_t tick = 0ULL;
    std::uint32_t request = 0U;
    std::uint16_t probe_function_60b8 = 0U;
    std::uint8_t has_target = 0U;
    std::uint8_t motion_due = 0U;
    std::uint32_t flags = 0U;
    std::uint32_t reserved[3] = {};
};

static_assert(sizeof(Cia402IpcControlFrame) == 32U,
              "Cia402IpcControlFrame ABI must stay fixed at 32 bytes");
static_assert(std::is_trivially_copyable_v<Cia402IpcControlFrame>,
              "Cia402IpcControlFrame must be trivially copyable");

inline bool is_valid_ipc_control_frame(const Cia402IpcControlFrame &frame) noexcept
{
    return frame.request <= static_cast<std::uint32_t>(Cia402BridgeRequest::fault_reset) &&
           frame.has_target <= 1U && frame.motion_due <= 1U && frame.reserved[0] == 0U &&
           frame.reserved[1] == 0U && frame.reserved[2] == 0U;
}

class Cia402IpcControlChannel
{
  public:
    static constexpr std::uint64_t DefaultExecutorOwner = 0x1003ULL;
    static constexpr std::uint64_t DefaultBusOwner = 0x2004ULL;
    static constexpr std::size_t DefaultReadRetries = 8U;

    void reset() noexcept
    {
        buffer_.initialize();
        bus_reader_owner_.store(0ULL, std::memory_order_relaxed);
    }

    bool claim_executor(std::uint64_t owner) noexcept { return buffer_.claim_writer(owner); }

    bool claim_bus(std::uint64_t owner) noexcept
    {
        return rt::detail::claim_owner(bus_reader_owner_, owner);
    }

    bool has_executor() const noexcept { return buffer_.has_writer(); }

    bool has_bus() const noexcept
    {
        return bus_reader_owner_.load(std::memory_order_acquire) != 0ULL;
    }

    bool is_bus_owner(std::uint64_t owner) const noexcept
    {
        return rt::detail::owner_matches(bus_reader_owner_, owner);
    }

    rt::ErrorCode publish(std::uint64_t executor_owner,
                          const Cia402IpcControlFrame &frame) noexcept
    {
        if (!is_valid_ipc_control_frame(frame))
        {
            return rt::ErrorCode::invalid_argument;
        }
        const rt::IpcStatus st = buffer_.publish(executor_owner, frame);
        return (st == rt::IpcStatus::ok) ? rt::ErrorCode::ok : rt::ErrorCode::precondition_failed;
    }

    rt::ErrorCode poll_latest(std::uint64_t bus_owner, Cia402IpcControlFrame &out,
                              bool &has_frame_out,
                              std::size_t max_retries = DefaultReadRetries) const noexcept
    {
        out = {};
        has_frame_out = false;
        if (!is_bus_owner(bus_owner))
        {
            return rt::ErrorCode::precondition_failed;
        }
        Cia402IpcControlFrame candidate{};
        std::uint64_t seq = 0ULL;
        const rt::IpcStatus st = buffer_.read(candidate, seq, max_retries);
        if (st == rt::IpcStatus::empty)
        {
            return rt::ErrorCode::ok;
        }
        if (st != rt::IpcStatus::ok)
        {
            return rt::ErrorCode::precondition_failed;
        }
        if (!is_valid_ipc_control_frame(candidate))
        {
            return rt::ErrorCode::invalid_argument;
        }
        out = candidate;
        has_frame_out = true;
        return rt::ErrorCode::ok;
    }

    rt::ErrorCode read_latest(std::uint64_t bus_owner, Cia402IpcControlFrame &out,
                              std::size_t max_retries = DefaultReadRetries) const noexcept
    {
        bool has_frame = false;
        const rt::ErrorCode rc = poll_latest(bus_owner, out, has_frame, max_retries);
        if (rc != rt::ErrorCode::ok)
        {
            return rc;
        }
        return has_frame ? rt::ErrorCode::ok : rt::ErrorCode::precondition_failed;
    }

  private:
    rt::IpcDoubleBuffer<Cia402IpcControlFrame> buffer_{};
    std::atomic<std::uint64_t> bus_reader_owner_{0ULL};
};

class Cia402FieldbusBridge
{
  public:
    rt::ErrorCode configure(const Cia402FieldbusBridgeConfig &config) noexcept
    {
        configured_ = false;
        latched_tx_ = {};
        has_pending_rx_ = false;
        pending_rx_len_ = 0U;
        std::memset(pending_rx_, 0, sizeof(pending_rx_));
        pre_enable_cycles_ = 0U;
        starvation_streak_ = 0U;
        last_controlword_ = Cia402CwDisableVoltage;
        last_safe_target_counts_ = 0;
        last_safe_position_units_ = 0.0;
        bus_axis_powered_ = false;
        has_prev_probe_status_ = false;
        prev_probe_status_60b9_ = 0U;
        ipc_status_ = {};

        if (config.mapper == nullptr || !config.mapper->admitted() || config.profile == nullptr ||
            config.exchange_fn == nullptr || config.expected_wkc == 0U ||
            config.max_ipc_starvation_cycles == 0U)
        {
            return rt::ErrorCode::invalid_argument;
        }
        if (validate_drive_profile(*config.profile) != rt::ErrorCode::ok ||
            config.mapper->config_version() != config.profile->config_version)
        {
            return rt::ErrorCode::invalid_argument;
        }
        detail::ResolvedCia402ProbeOffsets resolved_probe{};
        if (!detail::resolve_probe_offsets(*config.profile, resolved_probe))
        {
            return rt::ErrorCode::invalid_argument;
        }
        Cia402AxisCoordinator candidate_coord{};
        if (candidate_coord.configure(config.coordinator) != rt::ErrorCode::ok)
        {
            return rt::ErrorCode::invalid_argument;
        }
        const double prof_scale = config.profile->scale.counts_per_unit;
        const double coord_scale = config.coordinator.scale.counts_per_unit;
        const bool scale_same_sign =
            (prof_scale > 0.0 && coord_scale > 0.0) || (prof_scale < 0.0 && coord_scale < 0.0);
        const double scale_tol = 1e-12 * std::fabs(prof_scale);
        if (!scale_same_sign || std::fabs(coord_scale - prof_scale) > scale_tol ||
            config.coordinator.scale.zero_offset != config.profile->scale.zero_offset)
        {
            return rt::ErrorCode::invalid_argument;
        }

        config_ = config;
        profile_ = *config.profile;
        config_.profile = nullptr;
        probe_offsets_ = resolved_probe;
        has_tx_probe_ =
            resolved_probe.has_tx_60b9 && (resolved_probe.has_tx_60ba || resolved_probe.has_tx_60bb);
        coordinator_ = candidate_coord;
        last_safe_target_counts_ = config.coordinator.scale.zero_offset;
        configured_ = true;
        return rt::ErrorCode::ok;
    }

    bool configured() const noexcept { return configured_; }
    const Cia402AxisCoordinator &coordinator() const noexcept { return coordinator_; }
    std::uint32_t starvation_streak() const noexcept { return starvation_streak_; }
    std::uint16_t last_controlword() const noexcept { return last_controlword_; }
    std::int32_t last_safe_target_counts() const noexcept { return last_safe_target_counts_; }
    const Cia402ExchangeMeta &last_exchange_meta() const noexcept { return latched_tx_.meta; }
    const std::uint8_t *pending_rx_bytes() const noexcept
    {
        return has_pending_rx_ ? pending_rx_ : nullptr;
    }
    std::uint8_t pending_rx_length() const noexcept
    {
        return has_pending_rx_ ? pending_rx_len_ : 0U;
    }

    rt::ErrorCode step_direct(axis::AxisModel &axis, const Cia402BridgeCommand &cmd,
                              Cia402BridgeStepResult &out) noexcept
    {
        out = {};
        if (!ready())
        {
            return rt::ErrorCode::precondition_failed;
        }
        read_and_latch_bus_tx();
        return complete_latched_bus_cycle(axis, cmd, false, out);
    }

    template <std::size_t Depth>
    static bool claim_ipc_bus_owners(ipc::ServoIpcRegion<Depth> &region,
                                     const Cia402IpcOwners &owners = {}) noexcept
    {
        return region.setpoints.claim_reader(owners.setpoint_reader) &&
               region.feedback.claim_writer(owners.feedback_writer) &&
               region.status.claim_writer(owners.status_writer);
    }

    template <std::size_t Depth>
    static bool claim_ipc_executor_owners(ipc::ServoIpcRegion<Depth> &region,
                                          const Cia402IpcOwners &owners = {}) noexcept
    {
        return region.setpoints.claim_writer(owners.setpoint_writer) &&
               region.feedback.claim_reader(owners.feedback_reader);
    }

    template <std::size_t Depth>
    rt::ErrorCode bus_publish_feedback_to_ipc(ipc::ServoIpcRegion<Depth> &region,
                                              const Cia402IpcOwners &owners = {}) noexcept
    {
        if (!ready() || !detail::valid_running_ipc_region(region))
        {
            return rt::ErrorCode::precondition_failed;
        }

        read_and_latch_bus_tx();
        const LatchedBusSample &f = latched_tx_;
        const std::size_t axis_count = static_cast<std::size_t>(region.header.axis_count);

        const bool fresh = coordinator_.is_sample_fresh(f.sample);
        const bool missing = coordinator_.has_missing_channels(f.sample);
        const bool state_ok = f.transport_ok && f.decoded_state_ok;
        const bool drive_in_fault = !state_ok || f.drive_state == Cia402State::fault ||
                                    f.drive_state == Cia402State::fault_reaction_active;
        const bool confirmed_op = state_ok && (f.drive_state == Cia402State::operation_enabled) &&
                                  (f.sample.mode_display == Cia402ModeCsp);
        const FeedbackGuardOutcome preview_guard =
            (f.transport_ok && f.decoded_pos_ok && fresh && !missing)
                ? coordinator_.preview_feedback_outcome(f.sample, f.decoded_pos_units,
                                                        bus_axis_powered_, false)
                : FeedbackGuardOutcome::tripped;
        const FeedbackGuardOutcome preview_reset_guard =
            (f.transport_ok && f.decoded_pos_ok && fresh && !missing)
                ? coordinator_.preview_feedback_outcome(f.sample, f.decoded_pos_units, false, true)
                : FeedbackGuardOutcome::tripped;
        const bool reset_preconditions_ok =
            f.transport_ok && fresh && !missing && f.decoded_pos_ok && f.sample.stationary &&
            f.decoded_state_ok && (f.drive_state == Cia402State::switch_on_disabled) &&
            f.sample.power_available && !f.sample.handshake_denied &&
            (preview_reset_guard == FeedbackGuardOutcome::applied);
        const bool runtime_fault_now =
            bus_axis_powered_ &&
            (!f.transport_ok || !fresh || missing || !f.sample.power_available || drive_in_fault ||
             !confirmed_op || f.sample.handshake_denied || !f.decoded_pos_ok ||
             preview_guard == FeedbackGuardOutcome::tripped);
        const bool publish_decoded_pos =
            coordinator_.latched()
                ? reset_preconditions_ok
                : (f.transport_ok && f.decoded_pos_ok && fresh && !missing &&
                   preview_guard == FeedbackGuardOutcome::applied);

        ServoFeedback feedbacks[ipc::MaxAxes]{};
        feedbacks[0].position =
            publish_decoded_pos ? f.decoded_pos_units : last_safe_position_units_;
        feedbacks[0].info.communication_ready = f.transport_ok && !runtime_fault_now;
        feedbacks[0].info.ready_for_power_on =
            !coordinator_.latched() && !runtime_fault_now && f.transport_ok && fresh && !missing &&
            f.decoded_pos_ok && f.sample.power_available && !f.sample.handshake_denied &&
            confirmed_op && (bus_axis_powered_ || f.sample.stationary) &&
            (preview_guard == FeedbackGuardOutcome::applied ||
             (bus_axis_powered_ && preview_guard == FeedbackGuardOutcome::rejected_held));
        feedbacks[0].info.warning =
            (coordinator_.latched() && !reset_preconditions_ok) || runtime_fault_now;

        const std::uint64_t next_tick =
            region.header.phase_tick.load(std::memory_order_acquire) + 1ULL;
        ipc::ServoFeedbackFrame fb_frame{};
        if (!ipc::encode_feedback(next_tick, feedbacks, axis_count, fb_frame))
        {
            latched_tx_.active = false;
            return rt::ErrorCode::invalid_argument;
        }

        const rt::IpcStatus push_st = region.feedback.push(owners.feedback_writer, fb_frame);
        if (push_st == rt::IpcStatus::invalid_owner)
        {
            latched_tx_.active = false;
            return rt::ErrorCode::precondition_failed;
        }
        if (push_st == rt::IpcStatus::ok)
        {
            ++ipc_status_.feedback_published;
            ipc_status_.last_feedback_tick = next_tick;
        }
        else
        {
            ++ipc_status_.feedback_dropped;
        }

        region.header.bus_heartbeat.store(next_tick, std::memory_order_release);
        region.header.phase_tick.store(next_tick, std::memory_order_release);
        return rt::ErrorCode::ok;
    }

    template <std::size_t Depth>
    static rt::ErrorCode executor_step_via_ipc(ipc::ServoIpcRegion<Depth> &region,
                                               axis::AxisModel &executor_axis,
                                               const Cia402BridgeCommand &cmd,
                                               const Cia402IpcOwners &owners = {}) noexcept
    {
        ServoFeedback fb0{};
        std::uint64_t fb_tick = 0ULL;
        const rt::ErrorCode fb_rc =
            apply_ipc_feedback_to_executor(region, executor_axis, cmd.request, owners, fb0, fb_tick);
        if (fb_rc != rt::ErrorCode::ok)
        {
            return fb_rc;
        }

        const std::size_t axis_count = static_cast<std::size_t>(region.header.axis_count);
        ServoSetpoints setpoints[ipc::MaxAxes]{};
        setpoints[0] = make_setpoints(executor_axis.snapshot());
        if (cmd.has_target)
        {
            setpoints[0].position = cmd.target_position;
            setpoints[0].torque_direction = axis::Direction::positive;
        }
        else
        {
            setpoints[0].position = fb0.position;
            setpoints[0].torque_direction = axis::Direction::negative;
        }
        setpoints[0].torque_mode = cmd.motion_due;

        ipc::ServoSetpointFrame sp_frame{};
        if (!ipc::encode_setpoints(fb_tick, setpoints, axis_count, sp_frame))
        {
            return rt::ErrorCode::invalid_argument;
        }

        const rt::IpcStatus push_st = region.setpoints.push(owners.setpoint_writer, sp_frame);
        if (push_st == rt::IpcStatus::invalid_owner)
        {
            return rt::ErrorCode::precondition_failed;
        }
        if (push_st != rt::IpcStatus::ok)
        {
            return rt::ErrorCode::capacity_exceeded;
        }

        const std::uint64_t hb =
            region.header.executor_heartbeat.load(std::memory_order_relaxed) + 1ULL;
        region.header.executor_heartbeat.store(hb, std::memory_order_release);
        return rt::ErrorCode::ok;
    }

    template <std::size_t Depth>
    static rt::ErrorCode executor_step_via_ipc(
        ipc::ServoIpcRegion<Depth> &region, Cia402IpcControlChannel &control_channel,
        axis::AxisModel &executor_axis, const Cia402BridgeCommand &cmd,
        const Cia402IpcOwners &owners = {},
        std::uint64_t control_executor_owner =
            Cia402IpcControlChannel::DefaultExecutorOwner) noexcept
    {
        ServoFeedback fb0{};
        std::uint64_t fb_tick = 0ULL;
        const rt::ErrorCode fb_rc =
            apply_ipc_feedback_to_executor(region, executor_axis, cmd.request, owners, fb0, fb_tick);
        if (fb_rc != rt::ErrorCode::ok)
        {
            return fb_rc;
        }

        const std::size_t axis_count = static_cast<std::size_t>(region.header.axis_count);
        ServoSetpoints setpoints[ipc::MaxAxes]{};
        setpoints[0] = make_setpoints(executor_axis.snapshot());
        setpoints[0].position = cmd.has_target ? cmd.target_position : fb0.position;

        ipc::ServoSetpointFrame sp_frame{};
        if (!ipc::encode_setpoints(fb_tick, setpoints, axis_count, sp_frame))
        {
            return rt::ErrorCode::invalid_argument;
        }

        Cia402IpcControlFrame ctrl_frame{};
        ctrl_frame.tick = fb_tick;
        ctrl_frame.request = static_cast<std::uint32_t>(cmd.request);
        ctrl_frame.probe_function_60b8 = cmd.probe_function_60b8;
        ctrl_frame.has_target = cmd.has_target ? 1U : 0U;
        ctrl_frame.motion_due = cmd.motion_due ? 1U : 0U;
        ctrl_frame.flags = 0U;
        const rt::ErrorCode ctrl_rc = control_channel.publish(control_executor_owner, ctrl_frame);
        if (ctrl_rc != rt::ErrorCode::ok)
        {
            return ctrl_rc;
        }

        const rt::IpcStatus push_st = region.setpoints.push(owners.setpoint_writer, sp_frame);
        if (push_st == rt::IpcStatus::invalid_owner)
        {
            return rt::ErrorCode::precondition_failed;
        }
        if (push_st != rt::IpcStatus::ok)
        {
            return rt::ErrorCode::capacity_exceeded;
        }

        const std::uint64_t hb =
            region.header.executor_heartbeat.load(std::memory_order_relaxed) + 1ULL;
        region.header.executor_heartbeat.store(hb, std::memory_order_release);
        return rt::ErrorCode::ok;
    }

    template <std::size_t Depth>
    rt::ErrorCode bus_consume_setpoint_from_ipc(ipc::ServoIpcRegion<Depth> &region,
                                                axis::AxisModel &bus_axis,
                                                Cia402BridgeRequest request,
                                                Cia402BridgeStepResult &out,
                                                std::uint16_t probe_function_60b8 = 0U,
                                                const Cia402IpcOwners &owners = {}) noexcept
    {
        out = {};
        if (!ready() || !latched_tx_.active || !detail::valid_running_ipc_region(region))
        {
            return rt::ErrorCode::precondition_failed;
        }

        ipc::ServoSetpointFrame sp_frame{};
        std::size_t drained_count = 0U;
        const rt::ErrorCode drain_rc =
            drain_latest_setpoint(region, owners.setpoint_reader, sp_frame, drained_count);
        if (drain_rc != rt::ErrorCode::ok)
        {
            latched_tx_.active = false;
            return drain_rc;
        }

        Cia402BridgeCommand bus_cmd{};
        bus_cmd.request = request;
        bus_cmd.probe_function_60b8 = probe_function_60b8;
        bool force_starvation_quick_stop = false;

        if (drained_count > 0U)
        {
            const std::size_t axis_count = static_cast<std::size_t>(region.header.axis_count);
            ServoSetpoints sp[ipc::MaxAxes]{};
            std::uint64_t sp_tick = 0ULL;
            if (!ipc::decode_setpoints(sp_frame, sp, axis_count, sp_tick))
            {
                latched_tx_.active = false;
                return rt::ErrorCode::invalid_argument;
            }
            starvation_streak_ = 0U;
            ipc_status_.setpoints_consumed += static_cast<std::uint64_t>(drained_count);
            ipc_status_.last_setpoint_tick = sp_tick;
            const bool sp_has_target = (sp[0].torque_direction != axis::Direction::negative);
            if (bus_axis.powered())
            {
                bus_cmd.has_target = sp_has_target;
                if (sp_has_target)
                {
                    bus_cmd.target_position = sp[0].position;
                }
                bus_cmd.motion_due = sp[0].torque_mode;
            }
        }
        else
        {
            ++starvation_streak_;
            ++ipc_status_.setpoint_starvation;
            out.starvation_detected = true;
            out.starvation_streak = starvation_streak_;
            if (starvation_streak_ >= config_.max_ipc_starvation_cycles)
            {
                force_starvation_quick_stop = true;
                bus_cmd.motion_due = true;
            }
        }

        return finalize_ipc_bus_cycle(region, bus_axis, bus_cmd, force_starvation_quick_stop,
                                      owners, out);
    }

    template <std::size_t Depth>
    rt::ErrorCode bus_consume_setpoint_from_ipc(
        ipc::ServoIpcRegion<Depth> &region, const Cia402IpcControlChannel &control_channel,
        axis::AxisModel &bus_axis, Cia402BridgeStepResult &out,
        const Cia402IpcOwners &owners = {},
        std::uint64_t control_bus_owner = Cia402IpcControlChannel::DefaultBusOwner) noexcept
    {
        out = {};
        if (!ready() || !latched_tx_.active || !detail::valid_running_ipc_region(region))
        {
            return rt::ErrorCode::precondition_failed;
        }
        if (!control_channel.is_bus_owner(control_bus_owner))
        {
            latched_tx_.active = false;
            return rt::ErrorCode::precondition_failed;
        }

        ipc::ServoSetpointFrame sp_frame{};
        std::size_t drained_count = 0U;
        const rt::ErrorCode drain_rc =
            drain_latest_setpoint(region, owners.setpoint_reader, sp_frame, drained_count);
        if (drain_rc != rt::ErrorCode::ok)
        {
            latched_tx_.active = false;
            return drain_rc;
        }

        Cia402BridgeCommand bus_cmd{};
        bool force_starvation_quick_stop = false;

        if (drained_count > 0U)
        {
            const std::size_t axis_count = static_cast<std::size_t>(region.header.axis_count);
            ServoSetpoints sp[ipc::MaxAxes]{};
            std::uint64_t sp_tick = 0ULL;
            if (!ipc::decode_setpoints(sp_frame, sp, axis_count, sp_tick))
            {
                latched_tx_.active = false;
                return rt::ErrorCode::invalid_argument;
            }

            Cia402IpcControlFrame ctrl_frame{};
            const rt::ErrorCode ctrl_rc =
                control_channel.read_latest(control_bus_owner, ctrl_frame);
            if (ctrl_rc != rt::ErrorCode::ok)
            {
                latched_tx_.active = false;
                return ctrl_rc;
            }

            starvation_streak_ = 0U;
            ipc_status_.setpoints_consumed += static_cast<std::uint64_t>(drained_count);
            ipc_status_.last_setpoint_tick = sp_tick;
            bus_cmd.request = static_cast<Cia402BridgeRequest>(ctrl_frame.request);
            bus_cmd.probe_function_60b8 = ctrl_frame.probe_function_60b8;
            bus_cmd.motion_due = (ctrl_frame.motion_due != 0U);
            const bool sp_has_target = (ctrl_frame.has_target != 0U);
            if (bus_axis.powered())
            {
                bus_cmd.has_target = sp_has_target;
                if (sp_has_target)
                {
                    bus_cmd.target_position = sp[0].position;
                }
            }
        }
        else
        {
            Cia402IpcControlFrame ctrl_frame{};
            bool has_ctrl = false;
            const rt::ErrorCode ctrl_rc =
                control_channel.poll_latest(control_bus_owner, ctrl_frame, has_ctrl);
            if (ctrl_rc != rt::ErrorCode::ok)
            {
                latched_tx_.active = false;
                return ctrl_rc;
            }
            if (has_ctrl)
            {
                bus_cmd.probe_function_60b8 = ctrl_frame.probe_function_60b8;
                const auto last_req = static_cast<Cia402BridgeRequest>(ctrl_frame.request);
                if (last_req != Cia402BridgeRequest::fault_reset)
                {
                    bus_cmd.request = last_req;
                }
            }
            ++starvation_streak_;
            ++ipc_status_.setpoint_starvation;
            out.starvation_detected = true;
            out.starvation_streak = starvation_streak_;
            if (starvation_streak_ >= config_.max_ipc_starvation_cycles)
            {
                force_starvation_quick_stop = true;
                bus_cmd.motion_due = true;
            }
        }

        return finalize_ipc_bus_cycle(region, bus_axis, bus_cmd, force_starvation_quick_stop,
                                      owners, out);
    }

    template <std::size_t Depth>
    rt::ErrorCode step_ipc_lockstep(ipc::ServoIpcRegion<Depth> &region,
                                    axis::AxisModel &executor_axis, axis::AxisModel &bus_axis,
                                    const Cia402BridgeCommand &cmd, Cia402BridgeStepResult &out,
                                    const Cia402IpcOwners &owners = {}) noexcept
    {
        const rt::ErrorCode pub_rc = bus_publish_feedback_to_ipc(region, owners);
        if (pub_rc != rt::ErrorCode::ok)
        {
            out = {};
            return pub_rc;
        }
        const rt::ErrorCode exec_rc = executor_step_via_ipc(region, executor_axis, cmd, owners);
        if (exec_rc != rt::ErrorCode::ok)
        {
            out = {};
            latched_tx_.active = false;
            return exec_rc;
        }
        return bus_consume_setpoint_from_ipc(region, bus_axis, cmd.request, out,
                                             cmd.probe_function_60b8, owners);
    }

    template <std::size_t Depth>
    rt::ErrorCode step_ipc_lockstep(
        ipc::ServoIpcRegion<Depth> &region, Cia402IpcControlChannel &control_channel,
        axis::AxisModel &executor_axis, axis::AxisModel &bus_axis, const Cia402BridgeCommand &cmd,
        Cia402BridgeStepResult &out, const Cia402IpcOwners &owners = {},
        std::uint64_t control_executor_owner = Cia402IpcControlChannel::DefaultExecutorOwner,
        std::uint64_t control_bus_owner = Cia402IpcControlChannel::DefaultBusOwner) noexcept
    {
        const rt::ErrorCode pub_rc = bus_publish_feedback_to_ipc(region, owners);
        if (pub_rc != rt::ErrorCode::ok)
        {
            out = {};
            return pub_rc;
        }
        const rt::ErrorCode exec_rc = executor_step_via_ipc(
            region, control_channel, executor_axis, cmd, owners, control_executor_owner);
        if (exec_rc != rt::ErrorCode::ok)
        {
            out = {};
            latched_tx_.active = false;
            return exec_rc;
        }
        return bus_consume_setpoint_from_ipc(region, control_channel, bus_axis, out, owners,
                                             control_bus_owner);
    }

  private:
    template <std::size_t Depth>
    static rt::ErrorCode apply_ipc_feedback_to_executor(ipc::ServoIpcRegion<Depth> &region,
                                                        axis::AxisModel &executor_axis,
                                                        Cia402BridgeRequest request,
                                                        const Cia402IpcOwners &owners,
                                                        ServoFeedback &fb0_out,
                                                        std::uint64_t &fb_tick_out) noexcept
    {
        fb0_out = {};
        fb_tick_out = 0ULL;
        if (!detail::valid_running_ipc_region(region))
        {
            return rt::ErrorCode::precondition_failed;
        }

        ipc::ServoFeedbackFrame fb_frame{};
        bool has_frame = false;
        for (std::size_t drained = 0U; drained <= Depth; ++drained)
        {
            ipc::ServoFeedbackFrame candidate{};
            const rt::IpcStatus pop_st = region.feedback.pop(owners.feedback_reader, candidate);
            if (pop_st == rt::IpcStatus::invalid_owner)
            {
                return rt::ErrorCode::precondition_failed;
            }
            if (pop_st != rt::IpcStatus::ok)
            {
                break;
            }
            fb_frame = candidate;
            has_frame = true;
        }
        if (!has_frame)
        {
            return rt::ErrorCode::precondition_failed;
        }

        const std::size_t axis_count = static_cast<std::size_t>(region.header.axis_count);
        ServoFeedback feedbacks[ipc::MaxAxes]{};
        if (!ipc::decode_feedback(fb_frame, feedbacks, axis_count, fb_tick_out))
        {
            return rt::ErrorCode::invalid_argument;
        }

        const ServoFeedback &fb0 = feedbacks[0];
        if (!fb0.info.communication_ready)
        {
            (void)executor_axis.set_power_feedback(false);
        }
        else
        {
            if (!fb0.info.ready_for_power_on)
            {
                (void)executor_axis.set_power_feedback(false);
            }
            (void)bridge_feedback(executor_axis, fb0);
            if (!fb0.info.ready_for_power_on)
            {
                if (request == Cia402BridgeRequest::fault_reset && !fb0.info.warning &&
                    executor_axis.status() == axis::AxisStatus::errorstop)
                {
                    (void)executor_axis.reset_error();
                }
            }
            else
            {
                (void)executor_axis.set_power_feedback(true);
                if (request == Cia402BridgeRequest::disable ||
                    request == Cia402BridgeRequest::quick_stop)
                {
                    if (executor_axis.powered())
                    {
                        (void)executor_axis.set_power(false);
                    }
                }
                else if (request == Cia402BridgeRequest::enable && !executor_axis.powered() &&
                         executor_axis.status() != axis::AxisStatus::errorstop)
                {
                    if (executor_axis.set_position(fb0.position) == rt::ErrorCode::ok)
                    {
                        (void)executor_axis.set_power(true);
                    }
                }
            }
        }
        fb0_out = fb0;
        return rt::ErrorCode::ok;
    }

    template <std::size_t Depth>
    static rt::ErrorCode drain_latest_setpoint(ipc::ServoIpcRegion<Depth> &region,
                                               std::uint64_t setpoint_reader,
                                               ipc::ServoSetpointFrame &latest_out,
                                               std::size_t &drained_count_out) noexcept
    {
        latest_out = {};
        drained_count_out = 0U;
        for (std::size_t drained = 0U; drained <= Depth; ++drained)
        {
            ipc::ServoSetpointFrame candidate{};
            const rt::IpcStatus pop_st = region.setpoints.pop(setpoint_reader, candidate);
            if (pop_st == rt::IpcStatus::invalid_owner)
            {
                return rt::ErrorCode::precondition_failed;
            }
            if (pop_st != rt::IpcStatus::ok)
            {
                break;
            }
            latest_out = candidate;
            ++drained_count_out;
        }
        return rt::ErrorCode::ok;
    }

    template <std::size_t Depth>
    rt::ErrorCode finalize_ipc_bus_cycle(ipc::ServoIpcRegion<Depth> &region,
                                         axis::AxisModel &bus_axis,
                                         const Cia402BridgeCommand &bus_cmd,
                                         bool force_starvation_quick_stop,
                                         const Cia402IpcOwners &owners,
                                         Cia402BridgeStepResult &out) noexcept
    {
        const rt::ErrorCode step_rc =
            complete_latched_bus_cycle(bus_axis, bus_cmd, force_starvation_quick_stop, out);
        if (step_rc != rt::ErrorCode::ok)
        {
            return step_rc;
        }

        ipc_status_.generation = region.header.generation;
        const std::uint64_t exec_hb =
            region.header.executor_heartbeat.load(std::memory_order_acquire);
        ipc_status_.feedback_consumed = exec_hb;
        ipc_status_.setpoints_published = std::max(exec_hb, ipc_status_.setpoints_consumed);
        if (region.status.publish(owners.status_writer, ipc_status_) ==
            rt::IpcStatus::invalid_owner)
        {
            return rt::ErrorCode::precondition_failed;
        }
        return rt::ErrorCode::ok;
    }

    struct LatchedBusSample
    {
        bool active = false;
        rt::ErrorCode exchange_rc = rt::ErrorCode::ok;
        std::uint8_t tx_bytes[Cia402MaxPdoBytes] = {};
        std::uint8_t tx_len = 0U;
        std::uint16_t wkc = 0U;
        Cia402ExchangeMeta meta{};
        Cia402CycleSample sample{};
        bool unpack_ok = false;
        bool transport_ok = false;
        bool decoded_state_ok = false;
        Cia402State drive_state = Cia402State::not_ready_to_switch_on;
        bool decoded_pos_ok = false;
        double decoded_pos_units = 0.0;
        bool has_error_code_603f = false;
        std::uint16_t error_code_603f = 0U;
        Cia402TouchProbeSample probe{};
        bool probe_pos_rising = false;
        bool probe_neg_rising = false;
    };

    bool ready() const noexcept
    {
        return configured_ && config_.mapper != nullptr && config_.mapper->admitted() &&
               config_.mapper->config_version() == profile_.config_version &&
               config_.exchange_fn != nullptr;
    }

    void read_and_latch_bus_tx() noexcept
    {
        LatchedBusSample frame{};
        frame.active = true;
        const std::uint8_t *rx_ptr = has_pending_rx_ ? pending_rx_ : nullptr;
        const std::uint8_t rx_len = has_pending_rx_ ? pending_rx_len_ : 0U;
        frame.exchange_rc = config_.exchange_fn(config_.exchange_ctx, rx_ptr, rx_len,
                                                frame.tx_bytes, frame.tx_len, frame.wkc,
                                                frame.meta);
        if (frame.tx_len > static_cast<std::uint8_t>(Cia402MaxPdoBytes))
        {
            frame.tx_len = 0U;
        }
        if (frame.exchange_rc == rt::ErrorCode::ok && frame.tx_len == profile_.tx_byte_length)
        {
            frame.unpack_ok =
                (config_.mapper->unpack_tx(frame.tx_bytes, static_cast<std::size_t>(frame.tx_len),
                                           frame.sample) == rt::ErrorCode::ok);
        }
        frame.transport_ok = (frame.exchange_rc == rt::ErrorCode::ok) && frame.unpack_ok &&
                             (frame.wkc == config_.expected_wkc);
        frame.sample.transport_ok = frame.transport_ok;
        frame.sample.has_sequence = frame.meta.has_sequence;
        frame.sample.sequence = frame.meta.sequence;
        frame.sample.sample_current = true;
        frame.sample.position_valid = frame.unpack_ok;
        frame.sample.stationary = frame.meta.stationary;

        if (frame.unpack_ok)
        {
            const rt::Result<Cia402State> decoded_st =
                decode_cia402_statusword(frame.sample.statusword);
            if (decoded_st)
            {
                frame.decoded_state_ok = true;
                frame.drive_state = decoded_st.value();
            }
            const rt::Result<double> decoded_pos =
                config_.coordinator.scale.decode(frame.sample.raw_position_counts);
            if (decoded_pos)
            {
                frame.decoded_pos_ok = true;
                frame.decoded_pos_units = decoded_pos.value();
            }
            if (frame.transport_ok && config_.mapper->has_error_code_603f())
            {
                std::uint16_t err_code = 0U;
                if (config_.mapper->unpack_error_code_603f(frame.tx_bytes, frame.tx_len,
                                                           err_code) == rt::ErrorCode::ok)
                {
                    frame.has_error_code_603f = true;
                    frame.error_code_603f = err_code;
                }
            }
            if (has_tx_probe_ && frame.transport_ok &&
                unpack_touch_probe_tx(profile_, frame.tx_bytes,
                                      static_cast<std::size_t>(frame.tx_len),
                                      frame.probe) == rt::ErrorCode::ok)
            {
                if (has_prev_probe_status_)
                {
                    const bool prev_pos =
                        (prev_probe_status_60b9_ & Cia402Probe1PosStoredBit) != 0U;
                    const bool prev_neg =
                        (prev_probe_status_60b9_ & Cia402Probe1NegStoredBit) != 0U;
                    frame.probe_pos_rising = frame.probe.pos_edge_latched && !prev_pos;
                    frame.probe_neg_rising = frame.probe.neg_edge_latched && !prev_neg;
                }
                has_prev_probe_status_ = true;
                prev_probe_status_60b9_ = frame.probe.status_60b9;
            }
        }
        latched_tx_ = frame;
    }

    static std::uint16_t select_enable_ladder_cw(Cia402State state) noexcept
    {
        switch (state)
        {
        case Cia402State::not_ready_to_switch_on:
        case Cia402State::switch_on_disabled:
            return Cia402CwShutdown;
        case Cia402State::ready_to_switch_on:
            return Cia402CwSwitchOn;
        case Cia402State::switched_on:
        case Cia402State::quick_stop_active:
        case Cia402State::operation_enabled:
            return Cia402CwEnableOp;
        case Cia402State::fault_reaction_active:
        case Cia402State::fault:
            return Cia402CwDisableVoltage;
        }
        return Cia402CwDisableVoltage;
    }

    rt::ErrorCode complete_latched_bus_cycle(axis::AxisModel &axis, const Cia402BridgeCommand &cmd,
                                             bool ipc_starvation_quick_stop,
                                             Cia402BridgeStepResult &out) noexcept
    {
        const LatchedBusSample f = latched_tx_;
        latched_tx_.active = false;

        out.wkc = f.wkc;
        out.transport_ok = f.transport_ok;
        out.sample_valid = f.transport_ok && f.decoded_state_ok && f.decoded_pos_ok;
        if (f.unpack_ok)
        {
            out.statusword = f.sample.statusword;
            out.raw_position_counts = f.sample.raw_position_counts;
            out.mode_display = f.sample.mode_display;
        }
        out.has_error_code_603f = f.has_error_code_603f;
        out.error_code_603f = f.error_code_603f;
        out.exchange_meta = f.meta;
        out.touch_probe = f.probe;
        out.probe_pos_rising_edge = f.probe_pos_rising;
        out.probe_neg_rising_edge = f.probe_neg_rising;

        Cia402CycleSample sample = f.sample;
        sample.motion_due = cmd.motion_due;

        std::uint16_t controlword = Cia402CwDisableVoltage;
        rt::ErrorCode trace_error = rt::ErrorCode::ok;
        Cia402StepOutput coord_out{};
        Cia402StepOutcome effective_outcome = Cia402StepOutcome::idle;

        if (cmd.request == Cia402BridgeRequest::disable ||
            cmd.request == Cia402BridgeRequest::quick_stop)
        {
            pre_enable_cycles_ = 0U;
            if (!f.transport_ok)
            {
                coord_out = coordinator_.step(axis, sample, Cia402CoordinatorRequest::enable);
                effective_outcome = coord_out.outcome;
                trace_error = (f.exchange_rc != rt::ErrorCode::ok)
                                  ? f.exchange_rc
                                  : rt::ErrorCode::precondition_failed;
                controlword = Cia402CwDisableVoltage;
            }
            else
            {
                if (axis.powered())
                {
                    (void)axis.set_power(false);
                }
                coord_out = coordinator_.step(axis, sample, Cia402CoordinatorRequest::none);
                effective_outcome = coord_out.outcome;
                if (f.decoded_pos_ok && !coordinator_.latched())
                {
                    last_safe_target_counts_ = sample.raw_position_counts;
                    last_safe_position_units_ = f.decoded_pos_units;
                }
                controlword = (cmd.request == Cia402BridgeRequest::quick_stop &&
                               !coordinator_.latched())
                                  ? Cia402CwQuickStop
                                  : Cia402CwDisableVoltage;
            }
        }
        else if (cmd.request == Cia402BridgeRequest::fault_reset)
        {
            pre_enable_cycles_ = 0U;
            starvation_streak_ = 0U;
            coord_out = coordinator_.step(axis, sample, Cia402CoordinatorRequest::reset);
            effective_outcome = coord_out.outcome;
            if (!f.transport_ok)
            {
                controlword = Cia402CwDisableVoltage;
                trace_error = (f.exchange_rc != rt::ErrorCode::ok)
                                  ? f.exchange_rc
                                  : rt::ErrorCode::precondition_failed;
            }
            else if (f.decoded_state_ok && f.drive_state == Cia402State::fault)
            {
                controlword = ((last_controlword_ & Cia402CwFaultReset) != 0U)
                                  ? Cia402CwDisableVoltage
                                  : Cia402CwFaultReset;
            }
            else
            {
                controlword = Cia402CwDisableVoltage;
                if (f.decoded_pos_ok && !coordinator_.latched())
                {
                    last_safe_target_counts_ = sample.raw_position_counts;
                    last_safe_position_units_ = f.decoded_pos_units;
                }
            }
        }
        else if (!f.transport_ok)
        {
            pre_enable_cycles_ = 0U;
            coord_out = coordinator_.step(axis, sample, Cia402CoordinatorRequest::enable);
            effective_outcome = coord_out.outcome;
            controlword = Cia402CwDisableVoltage;
            trace_error = (f.exchange_rc != rt::ErrorCode::ok)
                              ? f.exchange_rc
                              : rt::ErrorCode::precondition_failed;
        }
        else if (coordinator_.latched())
        {
            pre_enable_cycles_ = 0U;
            coord_out = coordinator_.step(axis, sample, Cia402CoordinatorRequest::none);
            effective_outcome = coord_out.outcome;
            controlword = Cia402CwDisableVoltage;
        }
        else if (axis.powered())
        {
            pre_enable_cycles_ = 0U;
            if (ipc_starvation_quick_stop)
            {
                coordinator_.clear_staged_target();
            }
            else if (cmd.has_target && !coordinator_.has_staged_target())
            {
                (void)coordinator_.stage_target(axis, cmd.target_position);
            }
            coord_out = coordinator_.step(axis, sample, Cia402CoordinatorRequest::none);
            effective_outcome = coord_out.outcome;
            if (coordinator_.latched() || !axis.powered())
            {
                controlword = Cia402CwDisableVoltage;
                trace_error = axis.snapshot().error ? axis.snapshot().error_id
                                                    : rt::ErrorCode::precondition_failed;
            }
            else
            {
                controlword = Cia402CwEnableOp;
                if (coord_out.has_target_counts)
                {
                    last_safe_target_counts_ = coord_out.target_counts;
                }
                if (effective_outcome != Cia402StepOutcome::held && f.decoded_pos_ok)
                {
                    last_safe_position_units_ = f.decoded_pos_units;
                }
            }
        }
        else if (cmd.request == Cia402BridgeRequest::none)
        {
            pre_enable_cycles_ = 0U;
            coord_out = coordinator_.step(axis, sample, Cia402CoordinatorRequest::none);
            effective_outcome = coord_out.outcome;
            controlword = Cia402CwDisableVoltage;
            if (f.decoded_pos_ok)
            {
                last_safe_target_counts_ = sample.raw_position_counts;
                last_safe_position_units_ = f.decoded_pos_units;
            }
        }
        else
        {
            // cmd.request == Cia402BridgeRequest::enable while !axis.powered()
            if (!f.decoded_state_ok || f.drive_state == Cia402State::fault ||
                f.drive_state == Cia402State::fault_reaction_active ||
                !coordinator_.is_sample_fresh(sample) || ipc_starvation_quick_stop)
            {
                pre_enable_cycles_ = 0U;
                coord_out = coordinator_.step(axis, sample, Cia402CoordinatorRequest::enable);
                effective_outcome = coord_out.outcome;
                controlword = Cia402CwDisableVoltage;
                trace_error = rt::ErrorCode::precondition_failed;
            }
            else if (f.drive_state != Cia402State::operation_enabled)
            {
                if (f.decoded_pos_ok)
                {
                    last_safe_target_counts_ = sample.raw_position_counts;
                    last_safe_position_units_ = f.decoded_pos_units;
                }
                const std::uint32_t max_ladder_cycles =
                    3U + (4U * config_.coordinator.confirm_timeout_cycles);
                ++pre_enable_cycles_;
                if (pre_enable_cycles_ > max_ladder_cycles)
                {
                    sample.handshake_denied = true;
                    coord_out = coordinator_.step(axis, sample, Cia402CoordinatorRequest::enable);
                    effective_outcome = coord_out.outcome;
                    controlword = Cia402CwDisableVoltage;
                    trace_error = rt::ErrorCode::precondition_failed;
                }
                else
                {
                    coord_out = coordinator_.step(axis, sample, Cia402CoordinatorRequest::none);
                    effective_outcome = Cia402StepOutcome::waiting;
                    controlword = select_enable_ladder_cw(f.drive_state);
                }
            }
            else
            {
                pre_enable_cycles_ = 0U;
                coord_out = coordinator_.step(axis, sample, Cia402CoordinatorRequest::enable);
                effective_outcome = coord_out.outcome;
                if (coordinator_.latched())
                {
                    controlword = Cia402CwDisableVoltage;
                    trace_error = rt::ErrorCode::precondition_failed;
                }
                else
                {
                    controlword = Cia402CwEnableOp;
                    if (coord_out.has_target_counts)
                    {
                        last_safe_target_counts_ = coord_out.target_counts;
                    }
                    else if (f.decoded_pos_ok)
                    {
                        last_safe_target_counts_ = sample.raw_position_counts;
                    }
                    if (f.decoded_pos_ok)
                    {
                        last_safe_position_units_ = f.decoded_pos_units;
                    }
                }
            }
        }

        bus_axis_powered_ = axis.powered();

        const std::int32_t target_counts = last_safe_target_counts_;
        if (ipc_starvation_quick_stop &&
            (!f.decoded_state_ok || f.drive_state != Cia402State::fault))
        {
            controlword = Cia402CwQuickStop;
        }

        const rt::ErrorCode pack_rc = config_.mapper->pack_rx(
            controlword, target_counts, pending_rx_, sizeof(pending_rx_), pending_rx_len_);
        if (pack_rc != rt::ErrorCode::ok)
        {
            return pack_rc;
        }
        if (probe_offsets_.has_rx_60b8)
        {
            const rt::ErrorCode probe_rc = write_pdo_le_u16(
                pending_rx_, static_cast<std::size_t>(pending_rx_len_),
                static_cast<std::size_t>(probe_offsets_.rx_60b8), cmd.probe_function_60b8);
            if (probe_rc != rt::ErrorCode::ok)
            {
                return probe_rc;
            }
        }
        has_pending_rx_ = true;
        last_controlword_ = controlword;

        out.controlword = controlword;
        out.target_counts = target_counts;
        out.trace = {};
        out.trace.cycle = coord_out.cycle;
        out.trace.has_sequence = f.meta.has_sequence;
        out.trace.sequence = f.meta.sequence;
        out.trace.tx_length = f.tx_len;
        if (f.tx_len > 0U)
        {
            std::memcpy(out.trace.tx_bytes, f.tx_bytes, f.tx_len);
        }
        out.trace.rx_emitted = true;
        out.trace.rx_length = pending_rx_len_;
        std::memcpy(out.trace.rx_bytes, pending_rx_, pending_rx_len_);
        out.trace.outcome = effective_outcome;
        out.trace.axis_status = axis.status();
        out.trace.error = trace_error;
        return rt::ErrorCode::ok;
    }

    Cia402FieldbusBridgeConfig config_{};
    Cia402StaticDriveProfile profile_{};
    detail::ResolvedCia402ProbeOffsets probe_offsets_{};
    Cia402AxisCoordinator coordinator_{};
    LatchedBusSample latched_tx_{};
    ipc::TransportStatusSnapshot ipc_status_{};
    std::uint8_t pending_rx_[Cia402MaxPdoBytes] = {};
    std::uint8_t pending_rx_len_ = 0U;
    bool has_pending_rx_ = false;
    bool configured_ = false;
    bool bus_axis_powered_ = false;
    bool has_tx_probe_ = false;
    bool has_prev_probe_status_ = false;
    std::uint16_t prev_probe_status_60b9_ = 0U;
    std::uint16_t last_controlword_ = Cia402CwDisableVoltage;
    std::int32_t last_safe_target_counts_ = 0;
    double last_safe_position_units_ = 0.0;
    std::uint32_t pre_enable_cycles_ = 0U;
    std::uint32_t starvation_streak_ = 0U;
};

} // namespace plcopen::core::adapters
