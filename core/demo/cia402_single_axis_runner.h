#pragma once

// KB-122: platform-independent single-axis CiA 402 offline runner shared by
// Windows MSVC and Linux GCC/Clang builds
// (doc/compliance/cia402-cross-platform-runner-semantics.md).

#include <array>
#include <cinttypes>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "adapters/cia402.h"
#include "adapters/cia402_dc_sync.h"
#include "adapters/cia402_fieldbus_bridge.h"
#include "adapters/cia402_pdo_replay.h"
#include "adapters/cia402_static_mapping.h"

namespace plcopen::core::demo
{

inline constexpr std::size_t Cia402DemoCycles = 64U;
inline constexpr std::size_t Cia402DemoNominalCycles = 44U;
inline constexpr std::uint64_t ExpectedCia402DemoPdoDigest = 0x7b48728487f1abffULL;

struct Cia402SingleAxisBenchRow
{
    std::uint64_t cmd_seq = 0U;
    std::uint64_t sample_seq = 0U;
    std::int64_t host_ns = 0;
    std::int64_t dc_ns = 0;
    std::int32_t sent_counts = 0;
    std::int32_t raw_encoder_counts = 0;
    std::uint16_t statusword = 0U;
    std::uint16_t wkc = 0U;
};

struct Cia402SingleAxisScenarioReport
{
    bool dc_locked = false;
    bool timing_gate_passed = false;
    std::int64_t steady_dc_phase_error_ns = 0;
    bool static_admitted = false;
    bool initial_aligned = false;
    bool probe_verified = false;
    std::int32_t probe_hw_latch_counts = 0;
    double probe_sw_capture_mm = 0.0;
    double probe_abs_diff_mm = 0.0;
    bool glitch_held = false;
    bool wkc_fault_latched = false;
    bool fault_reset_emitted = false;
    bool fault_recovered = false;
    bool direct_ipc_matched = false;
    const char *failure_stage = nullptr;
    adapters::Cia402TraceComparison direct_ipc_compare{};
    std::uint64_t pdo_digest = 0U;
    std::array<adapters::Cia402ProcessTraceRecord, Cia402DemoCycles> direct_traces{};
    std::array<adapters::Cia402ProcessTraceRecord, Cia402DemoCycles> ipc_traces{};
    std::array<Cia402SingleAxisBenchRow, Cia402DemoNominalCycles> nominal_bench_rows{};
};

namespace detail
{

inline adapters::Cia402StaticDriveProfile make_demo_sv660n_profile() noexcept
{
    using namespace adapters;
    Cia402StaticDriveProfile p{};
    p.config_version = 20261214U;
    p.vendor_id = 0x00100000U;
    p.product_code = 0x000C0108U;
    p.min_revision = 0x00010000U;
    p.max_revision = 0x0001FFFFU;
    p.expected_dc_cycle_ns = 1000000U;
    p.reference_counts_per_motor_rev = 131072U;
    p.gear_motor_revolutions = 5U;
    p.gear_shaft_revolutions = 1U;
    p.engineering_units_per_shaft_rev = 10.0;
    p.expected_polarity = Cia402PolarityPositionInvertBit;
    p.scale = {-65536.0, 1000};
    p.mode_display_source = Cia402ModeDisplaySource::tx_pdo;

    p.assigned_rx_pdo = 0x1702U;
    p.rx_byte_length = 19U;
    p.rx_entry_count = 7U;
    p.rx_entries[0] = {Cia402ObjControlword, 0x00U, 16U, 0U};
    p.rx_entries[1] = {Cia402ObjTargetPosition, 0x00U, 32U, 2U};
    p.rx_entries[2] = {0x60FFU, 0x00U, 32U, 6U};
    p.rx_entries[3] = {0x6071U, 0x00U, 16U, 10U};
    p.rx_entries[4] = {Cia402ObjModeOperation, 0x00U, 8U, 12U};
    p.rx_entries[5] = {Cia402ObjTouchProbeFunction, 0x00U, 16U, 13U};
    p.rx_entries[6] = {0x607FU, 0x00U, 32U, 15U};

    p.assigned_tx_pdo = 0x1B02U;
    p.tx_byte_length = 25U;
    p.tx_entry_count = 9U;
    p.tx_entries[0] = {0x603FU, 0x00U, 16U, 0U};
    p.tx_entries[1] = {Cia402ObjStatusword, 0x00U, 16U, 2U};
    p.tx_entries[2] = {Cia402ObjActualPosition, 0x00U, 32U, 4U};
    p.tx_entries[3] = {0x6077U, 0x00U, 16U, 8U};
    p.tx_entries[4] = {0x60F4U, 0x00U, 32U, 10U};
    p.tx_entries[5] = {Cia402ObjModeDisplay, 0x00U, 8U, 14U};
    p.tx_entries[6] = {Cia402ObjTouchProbeStatus, 0x00U, 16U, 15U};
    p.tx_entries[7] = {Cia402ObjTouchProbePos1Pos, 0x00U, 32U, 17U};
    p.tx_entries[8] = {0x60FDU, 0x00U, 32U, 21U};
    return p;
}

inline adapters::Cia402SlaveReadback
make_matching_demo_readback(const adapters::Cia402StaticDriveProfile &p) noexcept
{
    adapters::Cia402SlaveReadback r{};
    r.vendor_id = p.vendor_id;
    r.product_code = p.product_code;
    r.revision = p.min_revision;
    r.dc_sync0_enabled = true;
    r.dc_cycle_ns = p.expected_dc_cycle_ns;
    r.reference_counts_per_motor_rev = p.reference_counts_per_motor_rev;
    r.gear_motor_revolutions = p.gear_motor_revolutions;
    r.gear_shaft_revolutions = p.gear_shaft_revolutions;
    r.polarity = p.expected_polarity;
    r.assigned_rx_pdo = p.assigned_rx_pdo;
    r.rx_byte_length = p.rx_byte_length;
    r.rx_entry_count = p.rx_entry_count;
    std::memcpy(r.rx_entries, p.rx_entries, sizeof(p.rx_entries));
    r.assigned_tx_pdo = p.assigned_tx_pdo;
    r.tx_byte_length = p.tx_byte_length;
    r.tx_entry_count = p.tx_entry_count;
    std::memcpy(r.tx_entries, p.tx_entries, sizeof(p.tx_entries));
    r.requested_mode_6060 = adapters::Cia402ModeCsp;
    r.mode_display_valid = true;
    r.mode_display_6061 = adapters::Cia402ModeCsp;
    return r;
}

struct DemoSv660nVirtualSlave
{
    // Initial actual position: +1.25 mm under {-65536, 1000} -> 1000 - 81920 = -80920 counts.
    static constexpr std::int32_t InitialCounts = -80920;
    // Touch probe trigger threshold: +1.75 mm -> 1000 - 114688 = -113688 counts.
    static constexpr std::int32_t ProbeTriggerCounts = -113688;

    adapters::Cia402State state = adapters::Cia402State::switch_on_disabled;
    std::int32_t actual_counts = InitialCounts;
    std::int8_t mode_display = adapters::Cia402ModeCsp;
    std::uint16_t probe_function_60b8 = 0U;
    std::uint16_t probe_status_60b9 = 0U;
    std::int32_t probe_pos_latch_60ba = 0;
    bool prev_fault_reset_bit = false;
    std::uint64_t cycle_index = 0U;
    std::int64_t dc_clock_ns = 1000000000000LL;

    void reset() noexcept { *this = DemoSv660nVirtualSlave{}; }

    static std::uint16_t encode_statusword(adapters::Cia402State st) noexcept
    {
        switch (st)
        {
        case adapters::Cia402State::not_ready_to_switch_on:
            return 0x0000U;
        case adapters::Cia402State::switch_on_disabled:
            return 0x0240U;
        case adapters::Cia402State::ready_to_switch_on:
            return 0x0221U;
        case adapters::Cia402State::switched_on:
            return 0x0223U;
        case adapters::Cia402State::operation_enabled:
            return 0x1637U;
        case adapters::Cia402State::quick_stop_active:
            return 0x0207U;
        case adapters::Cia402State::fault_reaction_active:
            return 0x020FU;
        case adapters::Cia402State::fault:
            return 0x0208U;
        }
        return 0x0240U;
    }

    void apply_rx(const std::uint8_t *rx_bytes, std::uint8_t rx_len) noexcept
    {
        if (rx_bytes == nullptr || rx_len != 19U)
        {
            return;
        }
        const std::uint16_t cw = adapters::read_pdo_le_u16(rx_bytes, 19U, 0U).value();
        const std::int32_t target = adapters::read_pdo_le_i32(rx_bytes, 19U, 2U).value();
        mode_display = adapters::read_pdo_i8(rx_bytes, 19U, 12U).value();
        probe_function_60b8 = adapters::read_pdo_le_u16(rx_bytes, 19U, 13U).value();

        const bool fault_reset_bit = (cw & adapters::Cia402CwFaultReset) != 0U;
        if (state == adapters::Cia402State::fault)
        {
            if (fault_reset_bit && !prev_fault_reset_bit)
            {
                state = adapters::Cia402State::switch_on_disabled;
            }
            prev_fault_reset_bit = fault_reset_bit;
            return;
        }
        prev_fault_reset_bit = fault_reset_bit;

        if ((cw & 0x0002U) == 0U)
        {
            state = adapters::Cia402State::switch_on_disabled;
            return;
        }
        if ((cw & 0x0004U) == 0U)
        {
            state = (state == adapters::Cia402State::operation_enabled)
                        ? adapters::Cia402State::quick_stop_active
                        : adapters::Cia402State::switch_on_disabled;
            return;
        }
        if ((cw & 0x000FU) == adapters::Cia402CwShutdown)
        {
            if (state == adapters::Cia402State::switch_on_disabled ||
                state == adapters::Cia402State::switched_on ||
                state == adapters::Cia402State::operation_enabled)
            {
                state = adapters::Cia402State::ready_to_switch_on;
            }
        }
        else if ((cw & 0x000FU) == adapters::Cia402CwSwitchOn)
        {
            if (state == adapters::Cia402State::ready_to_switch_on ||
                state == adapters::Cia402State::operation_enabled)
            {
                state = adapters::Cia402State::switched_on;
            }
        }
        else if ((cw & 0x000FU) == adapters::Cia402CwEnableOp)
        {
            if (state == adapters::Cia402State::switched_on ||
                state == adapters::Cia402State::operation_enabled ||
                state == adapters::Cia402State::quick_stop_active)
            {
                state = adapters::Cia402State::operation_enabled;
            }
        }

        if (state == adapters::Cia402State::operation_enabled &&
            mode_display == adapters::Cia402ModeCsp)
        {
            const std::int32_t prev_counts = actual_counts;
            actual_counts = target;
            if ((probe_function_60b8 & adapters::Cia402Probe1EnabledBit) != 0U)
            {
                probe_status_60b9 |= adapters::Cia402Probe1EnabledBit;
                // Under negative scale (-65536 counts/mm), positive motion decreases counts.
                if ((probe_status_60b9 & adapters::Cia402Probe1PosStoredBit) == 0U &&
                    prev_counts > ProbeTriggerCounts && actual_counts <= ProbeTriggerCounts)
                {
                    probe_pos_latch_60ba = ProbeTriggerCounts;
                    probe_status_60b9 |= adapters::Cia402Probe1PosStoredBit;
                }
            }
        }
    }

    static rt::ErrorCode exchange_cb(void *ctx, const std::uint8_t *rx_bytes, std::uint8_t rx_len,
                                     std::uint8_t *tx_out, std::uint8_t &tx_len_out,
                                     std::uint16_t &wkc_out,
                                     adapters::Cia402ExchangeMeta &meta_out) noexcept
    {
        if (ctx == nullptr || tx_out == nullptr)
        {
            return rt::ErrorCode::invalid_argument;
        }
        auto *self = static_cast<DemoSv660nVirtualSlave *>(ctx);
        if (rx_bytes != nullptr && rx_len > 0U)
        {
            self->apply_rx(rx_bytes, rx_len);
        }

        const std::uint64_t k = self->cycle_index;
        ++self->cycle_index;
        self->dc_clock_ns += 1000000LL;

        std::int32_t reported_counts = self->actual_counts;
        if (k == 44U)
        {
            // Phase 4: single-cycle encoder spike (+7.629 mm jump > 2.0 mm guard threshold).
            reported_counts -= 500000;
        }
        if (k == 48U)
        {
            // Phase 5: WKC communication dropout latches slave into CiA 402 Fault (0x0208)
            // so Phase 6 exercises a genuine 0x0080 rising-edge fault reset.
            self->state = adapters::Cia402State::fault;
        }

        std::memset(tx_out, 0, 25U);
        (void)adapters::write_pdo_le_u16(tx_out, 25U, 0U, 0x0000U);
        (void)adapters::write_pdo_le_u16(tx_out, 25U, 2U, encode_statusword(self->state));
        (void)adapters::write_pdo_le_i32(tx_out, 25U, 4U, reported_counts);
        (void)adapters::write_pdo_i8(tx_out, 25U, 14U, self->mode_display);
        (void)adapters::write_pdo_le_u16(tx_out, 25U, 15U, self->probe_status_60b9);
        (void)adapters::write_pdo_le_i32(tx_out, 25U, 17U, self->probe_pos_latch_60ba);
        tx_len_out = 25U;

        // Phase 5: inject WKC communication dropout on cycle 48.
        wkc_out = (k == 48U) ? 0U : 2U;

        meta_out = {};
        meta_out.has_sequence = true;
        meta_out.sequence = 1000ULL + k;
        meta_out.stationary = (k <= 3U || (k >= 36U && k <= 43U) || (k >= 49U && k <= 55U));
        meta_out.dc_valid = (k != 48U);
        meta_out.slave_dc_ns = self->dc_clock_ns;
        return rt::ErrorCode::ok;
    }
};

inline const char *outcome_label(adapters::Cia402StepOutcome outcome) noexcept
{
    switch (outcome)
    {
    case adapters::Cia402StepOutcome::idle:
        return "idle";
    case adapters::Cia402StepOutcome::waiting:
        return "waiting";
    case adapters::Cia402StepOutcome::aligned:
        return "aligned";
    case adapters::Cia402StepOutcome::sent:
        return "sent";
    case adapters::Cia402StepOutcome::held:
        return "held";
    case adapters::Cia402StepOutcome::handshake_fault:
        return "handshake_fault";
    case adapters::Cia402StepOutcome::transport_fault:
        return "transport_fault";
    case adapters::Cia402StepOutcome::stale_fault:
        return "stale_fault";
    case adapters::Cia402StepOutcome::missing_fault:
        return "missing_fault";
    case adapters::Cia402StepOutcome::drive_fault:
        return "drive_fault";
    case adapters::Cia402StepOutcome::rejected_fault:
        return "rejected_fault";
    case adapters::Cia402StepOutcome::starved_fault:
        return "starved_fault";
    case adapters::Cia402StepOutcome::range_fault:
        return "range_fault";
    case adapters::Cia402StepOutcome::latched_fault:
        return "latched_fault";
    case adapters::Cia402StepOutcome::reset_complete:
        return "reset_complete";
    }
    return "unknown";
}

} // namespace detail

inline bool run_cia402_single_axis_scenario(Cia402SingleAxisScenarioReport &report) noexcept
{
    report = {};

    // Phase 1: DC SYNC0 phase-lock acquisition under +180 us initial skew and +150 ppm drift.
    adapters::DcPhaseServo dc_servo;
    adapters::DcPhaseServoConfig dc_cfg{};
    dc_cfg.period_ns = 1000000LL;
    dc_cfg.target_offset_ns = 0LL;
    dc_cfg.kp_permille = 150LL;
    dc_cfg.ki_ppm = 5000LL;
    dc_cfg.max_adjust_ns = 20000LL;
    dc_cfg.lock_tolerance_ns = 5000LL;
    dc_cfg.unlock_threshold_ns = 25000LL;
    dc_cfg.lock_confirm_cycles = 32U;
    if (dc_servo.configure(dc_cfg) != rt::ErrorCode::ok)
    {
        report.failure_stage = "dc_configure";
        return false;
    }

    adapters::FieldbusCycleMonitor monitor;
    adapters::FieldbusCycleMonitorConfig mon_cfg{};
    mon_cfg.period_ns = 1000000LL;
    mon_cfg.io_budget_ns = 100000LL;
    mon_cfg.expected_wkc = 2U;
    if (monitor.configure(mon_cfg) != rt::ErrorCode::ok)
    {
        report.failure_stage = "dc_monitor_configure";
        return false;
    }

    std::int64_t host_wakeup_ns = 1000000000LL;
    std::int64_t slave_dc_ns = 1000000000000LL + 180000LL;
    std::int64_t next_sleep_ns = 1000000LL;
    adapters::DcPhaseStepOutput dc_out{};
    for (int pre = 0; pre < 260; ++pre)
    {
        if (dc_servo.step(true, slave_dc_ns, dc_out) != rt::ErrorCode::ok)
        {
            report.failure_stage = "dc_step";
            return false;
        }
        if (pre >= 200)
        {
            // Record timing window once initial 180 us slew has settled into lock band.
            adapters::FieldbusCycleSample sample{};
            sample.scheduled_wakeup_ns = host_wakeup_ns;
            sample.actual_wakeup_ns = host_wakeup_ns;
            sample.io_duration_ns = 42000LL;
            sample.cycle_total_ns = 95000LL;
            sample.dc_valid = true;
            sample.dc_phase_error_ns = dc_out.phase_error_ns;
            sample.observed_wkc = 2U;
            sample.planning_starved = false;
            if (monitor.record(sample) != rt::ErrorCode::ok)
            {
                report.failure_stage = "dc_monitor_record";
                return false;
            }
        }
        next_sleep_ns = dc_out.next_period_ns;
        host_wakeup_ns += next_sleep_ns;
        // Master clock is 150 ppm slower than slave DC clock, so advancing by next_sleep_ns
        // advances slave DC clock by next_sleep_ns + 150 ns.
        slave_dc_ns += next_sleep_ns + 150LL;
    }
    report.dc_locked = dc_servo.locked();
    report.steady_dc_phase_error_ns = dc_out.phase_error_ns;
    report.timing_gate_passed = monitor.passes_timing_gate(25000LL, 5000LL);
    if (!report.dc_locked || !report.timing_gate_passed)
    {
        report.failure_stage = "dc_lock_or_timing_gate";
        return false;
    }

    // Static topology admission (SV660N 19/25-byte fixture).
    const adapters::Cia402StaticDriveProfile profile = detail::make_demo_sv660n_profile();
    const adapters::Cia402SlaveReadback readback = detail::make_matching_demo_readback(profile);
    adapters::Cia402StaticPdoMapper mapper;
    if (mapper.admit(profile, readback) != rt::ErrorCode::ok || !mapper.admitted())
    {
        report.failure_stage = "static_admission";
        return false;
    }
    report.static_admitted = true;

    detail::DemoSv660nVirtualSlave direct_slave{};
    detail::DemoSv660nVirtualSlave ipc_slave{};
    adapters::Cia402FieldbusBridge direct_bridge;
    adapters::Cia402FieldbusBridge ipc_bridge;
    adapters::ipc::ServoIpcRegion<8> ipc_region{};
    const adapters::Cia402IpcOwners ipc_owners{};

    adapters::Cia402FieldbusBridgeConfig dcfg{};
    dcfg.mapper = &mapper;
    dcfg.profile = &profile;
    dcfg.coordinator.scale = profile.scale;
    dcfg.coordinator.guard.max_position_step = 2.0;
    dcfg.coordinator.guard.max_consecutive_rejects = 2U;
    dcfg.coordinator.confirm_timeout_cycles = 2U;
    dcfg.exchange_fn = &detail::DemoSv660nVirtualSlave::exchange_cb;
    dcfg.exchange_ctx = &direct_slave;
    dcfg.expected_wkc = 2U;
    dcfg.max_ipc_starvation_cycles = 3U;

    adapters::Cia402FieldbusBridgeConfig icfg = dcfg;
    icfg.exchange_ctx = &ipc_slave;

    if (direct_bridge.configure(dcfg) != rt::ErrorCode::ok ||
        ipc_bridge.configure(icfg) != rt::ErrorCode::ok ||
        !ipc_region.initialize(1U, 1000000ULL, 1ULL) ||
        !adapters::Cia402FieldbusBridge::claim_ipc_bus_owners(ipc_region, ipc_owners) ||
        !adapters::Cia402FieldbusBridge::claim_ipc_executor_owners(ipc_region, ipc_owners) ||
        !ipc_region.transition(adapters::ipc::TransportState::priming,
                               adapters::ipc::TransportState::running))
    {
        report.failure_stage = "bridge_or_ipc_configure";
        return false;
    }

    axis::AxisModel direct_axis;
    axis::AxisModel ipc_exec_axis;
    axis::AxisModel ipc_bus_axis;
    direct_axis.set_power_feedback(false);
    ipc_exec_axis.set_power_feedback(false);
    ipc_bus_axis.set_power_feedback(false);

    for (std::size_t k = 0U; k < Cia402DemoCycles; ++k)
    {
        adapters::Cia402BridgeCommand cmd{};
        cmd.probe_function_60b8 = (k >= 4U && k <= 19U) ? adapters::Cia402Probe1EnabledBit : 0U;

        if (k <= 48U)
        {
            cmd.request = adapters::Cia402BridgeRequest::enable;
            if (k >= 4U && k <= 19U)
            {
                cmd.has_target = true;
                cmd.target_position = 1.25 + static_cast<double>(k - 3U) * 0.0625;
            }
            else if (k >= 20U && k <= 35U)
            {
                cmd.has_target = true;
                cmd.target_position = 2.25 - static_cast<double>(k - 19U) * 0.0625;
            }
            else if (k >= 36U && k <= 43U)
            {
                cmd.has_target = true;
                cmd.target_position = 1.25;
            }
            else if (k >= 44U && k <= 48U)
            {
                cmd.has_target = true;
                // Cycle 44 hits FeedbackGuard glitch hold; cycles 45..47 step cleanly;
                // cycle 48 hits WKC dropout and retires the staged target.
                cmd.target_position = (k == 44U)
                                          ? 1.3125
                                          : (1.25 + static_cast<double>(k - 44U) * 0.0625);
            }
        }
        else if (k == 49U || k == 50U)
        {
            cmd.request = adapters::Cia402BridgeRequest::fault_reset;
        }
        else if (k == 51U)
        {
            cmd.request = adapters::Cia402BridgeRequest::disable;
        }
        else
        {
            cmd.request = adapters::Cia402BridgeRequest::enable;
            if (k >= 56U)
            {
                cmd.has_target = true;
                cmd.target_position = 1.4375 + static_cast<double>(k - 55U) * 0.0625;
            }
        }

        adapters::Cia402BridgeStepResult direct_res{};
        adapters::Cia402BridgeStepResult ipc_res{};
        if (direct_bridge.step_direct(direct_axis, cmd, direct_res) != rt::ErrorCode::ok ||
            ipc_bridge.step_ipc_lockstep(ipc_region, ipc_exec_axis, ipc_bus_axis, cmd, ipc_res,
                                         ipc_owners) != rt::ErrorCode::ok)
        {
            report.failure_stage = "cycle_step";
            return false;
        }
        if (direct_axis.status() != ipc_bus_axis.status() ||
            direct_axis.status() != ipc_exec_axis.status())
        {
            report.failure_stage = "executor_axis_status_mismatch";
            return false;
        }

        report.direct_traces[k] = direct_res.trace;
        report.ipc_traces[k] = ipc_res.trace;

        if (k == 3U && direct_res.trace.outcome == adapters::Cia402StepOutcome::aligned &&
            direct_res.target_counts == detail::DemoSv660nVirtualSlave::InitialCounts)
        {
            report.initial_aligned = true;
        }
        if (direct_res.probe_pos_rising_edge)
        {
            adapters::Cia402ProbeVerifyResult pv{};
            if (adapters::verify_probe_latch_capture(
                    direct_res.touch_probe.pos_latch_60ba, 1.75, profile.scale, 0, 1e-4, 1, pv) ==
                    rt::ErrorCode::ok &&
                pv.within_tolerance)
            {
                report.probe_verified = true;
                report.probe_hw_latch_counts = direct_res.touch_probe.pos_latch_60ba;
                report.probe_sw_capture_mm = pv.sw_capture_position;
                report.probe_abs_diff_mm = pv.abs_position_diff;
            }
        }
        if (k == 44U && direct_res.trace.outcome == adapters::Cia402StepOutcome::held &&
            direct_axis.powered())
        {
            report.glitch_held = true;
        }
        if (k == 48U && direct_res.trace.outcome == adapters::Cia402StepOutcome::transport_fault &&
            direct_res.trace.axis_status == axis::AxisStatus::errorstop)
        {
            report.wkc_fault_latched = true;
        }
        if (k == 49U && direct_res.controlword == adapters::Cia402CwFaultReset &&
            ipc_res.controlword == adapters::Cia402CwFaultReset &&
            direct_res.trace.outcome == adapters::Cia402StepOutcome::latched_fault &&
            direct_res.trace.axis_status == axis::AxisStatus::errorstop)
        {
            report.fault_reset_emitted = true;
        }
        if (k == 63U && direct_axis.powered() &&
            direct_res.trace.outcome == adapters::Cia402StepOutcome::sent &&
            direct_res.target_counts == (1000 - 126976)) // 1.9375 mm * 65536 = 126976
        {
            report.fault_recovered = true;
        }

        if (k < Cia402DemoNominalCycles)
        {
            Cia402SingleAxisBenchRow &brow = report.nominal_bench_rows[k];
            brow.cmd_seq = static_cast<std::uint64_t>(k + 1U);
            brow.sample_seq = direct_res.exchange_meta.sequence;
            brow.host_ns = 2000000000LL + static_cast<std::int64_t>(k) * 1000000LL;
            brow.dc_ns = direct_res.exchange_meta.slave_dc_ns;
            brow.sent_counts = direct_res.target_counts;
            brow.raw_encoder_counts =
                adapters::read_pdo_le_i32(direct_res.trace.tx_bytes, 25U, 4U).value();
            brow.statusword =
                adapters::read_pdo_le_u16(direct_res.trace.tx_bytes, 25U, 2U).value();
            brow.wkc = direct_res.wkc;
        }
    }

    report.direct_ipc_compare =
        adapters::compare_pdo_traces(report.direct_traces.data(), report.direct_traces.size(),
                                     report.ipc_traces.data(), report.ipc_traces.size());
    report.direct_ipc_matched = report.direct_ipc_compare.matched;
    const rt::Result<std::uint64_t> digest =
        adapters::compute_pdo_trace_digest(report.direct_traces.data(), report.direct_traces.size());
    if (!digest)
    {
        report.failure_stage = "digest_compute";
        return false;
    }
    report.pdo_digest = digest.value();
    if (!report.direct_ipc_matched)
    {
        report.failure_stage = "direct_ipc_mismatch";
        return false;
    }
    if (!report.initial_aligned)
    {
        report.failure_stage = "initial_align";
        return false;
    }
    if (!report.probe_verified)
    {
        report.failure_stage = "probe_verify";
        return false;
    }
    if (!report.glitch_held)
    {
        report.failure_stage = "glitch_hold";
        return false;
    }
    if (!report.wkc_fault_latched)
    {
        report.failure_stage = "wkc_fault_latch";
        return false;
    }
    if (!report.fault_reset_emitted)
    {
        report.failure_stage = "fault_reset_emit";
        return false;
    }
    if (!report.fault_recovered)
    {
        report.failure_stage = "fault_recovery";
        return false;
    }
    return true;
}

inline bool write_cia402_pdo_csv(const Cia402SingleAxisScenarioReport &report,
                                 std::FILE *stream) noexcept
{
    if (stream == nullptr)
    {
        return false;
    }
    if (std::fprintf(stream,
                     "index,cycle,sequence,tx_len,tx_hex,rx_len,rx_hex,outcome,axis_status,error\n") <
        0)
    {
        return false;
    }
    for (std::size_t i = 0U; i < Cia402DemoCycles; ++i)
    {
        const adapters::Cia402ProcessTraceRecord &rec = report.direct_traces[i];
        char tx_hex[65] = {};
        char rx_hex[65] = {};
        for (std::uint8_t b = 0U; b < rec.tx_length && b < 32U; ++b)
        {
            std::snprintf(&tx_hex[static_cast<std::size_t>(b) * 2U], 3U, "%02x", rec.tx_bytes[b]);
        }
        for (std::uint8_t b = 0U; b < rec.rx_length && b < 32U; ++b)
        {
            std::snprintf(&rx_hex[static_cast<std::size_t>(b) * 2U], 3U, "%02x", rec.rx_bytes[b]);
        }
        if (std::fprintf(stream,
                         "%zu,%" PRIu64 ",%" PRIu64 ",%u,%s,%u,%s,%s,%u,%u\n",
                         i,
                         rec.cycle,
                         rec.sequence,
                         static_cast<unsigned>(rec.tx_length),
                         tx_hex,
                         static_cast<unsigned>(rec.rx_length),
                         rx_hex,
                         detail::outcome_label(rec.outcome),
                         static_cast<unsigned>(rec.axis_status),
                         static_cast<unsigned>(rec.error)) < 0)
        {
            return false;
        }
    }
    return true;
}

inline std::size_t format_cia402_bench_csv_buffer(const Cia402SingleAxisScenarioReport &report,
                                                  char *buf, std::size_t capacity) noexcept
{
    if (buf == nullptr || capacity == 0U)
    {
        return 0U;
    }
    std::size_t used = 0U;
    const int hdr = std::snprintf(
        buf, capacity,
        "# run_id = sv660n_offline_nominal\n"
        "# period_ns = 1000000\n"
        "# load_tag = sv660n_1702_1b02_virtual\n"
        "# counts_per_unit = -65536\n"
        "# zero_offset_counts = 1000\n"
        "# expected_wkc = 2\n"
        "# has_load_sensor = 0\n"
        "# probe_max_abs_unit_diff = 0.001\n"
        "# probe_max_tick_delta = 1\n"
        "# probe_event = 1,%" PRId32 ",%.6f,0\n"
        "cmd_seq,has_sample_seq,sample_seq,host_ns,dc_ns,sent_counts,raw_encoder_counts,"
        "statusword,wkc,valid\n",
        report.probe_hw_latch_counts,
        report.probe_sw_capture_mm);
    if (hdr <= 0 || static_cast<std::size_t>(hdr) >= capacity)
    {
        return 0U;
    }
    used = static_cast<std::size_t>(hdr);

    for (std::size_t i = 0U; i < Cia402DemoNominalCycles; ++i)
    {
        const Cia402SingleAxisBenchRow &r = report.nominal_bench_rows[i];
        const int row_n = std::snprintf(
            buf + used, capacity - used,
            "%" PRIu64 ",1,%" PRIu64 ",%" PRId64 ",%" PRId64 ",%" PRId32 ",%" PRId32 ",%u,%u,1\n",
            r.cmd_seq,
            r.sample_seq,
            r.host_ns,
            r.dc_ns,
            r.sent_counts,
            r.raw_encoder_counts,
            static_cast<unsigned>(r.statusword),
            static_cast<unsigned>(r.wkc));
        if (row_n <= 0 || used + static_cast<std::size_t>(row_n) >= capacity)
        {
            return 0U;
        }
        used += static_cast<std::size_t>(row_n);
    }
    return used;
}

inline bool write_cia402_bench_csv(const Cia402SingleAxisScenarioReport &report,
                                   std::FILE *stream) noexcept
{
    if (stream == nullptr)
    {
        return false;
    }
    char buf[16384] = {};
    const std::size_t n = format_cia402_bench_csv_buffer(report, buf, sizeof(buf));
    if (n == 0U)
    {
        return false;
    }
    return std::fwrite(buf, 1U, n, stream) == n;
}

inline void write_cia402_demo_failure(const Cia402SingleAxisScenarioReport &report,
                                      std::uint64_t expected_digest, std::FILE *err) noexcept
{
    if (err == nullptr)
    {
        return;
    }
    const char *stage = (report.failure_stage != nullptr)
                            ? report.failure_stage
                            : ((report.pdo_digest != expected_digest) ? "pdo_digest_mismatch"
                                                                      : "unknown");
    if (!report.direct_ipc_matched && !report.direct_ipc_compare.matched)
    {
        (void)std::fprintf(
            err,
            "CIA402 DEMO FAIL stage=%s mismatch_cycle=%zu mismatch_field=%u mismatch_byte=%zu "
            "digest=0x%016" PRIx64 " expected=0x%016" PRIx64 "\n",
            stage, report.direct_ipc_compare.record_index,
            static_cast<unsigned>(report.direct_ipc_compare.field),
            report.direct_ipc_compare.byte_offset, report.pdo_digest, expected_digest);
        return;
    }
    (void)std::fprintf(err,
                       "CIA402 DEMO FAIL stage=%s digest=0x%016" PRIx64 " expected=0x%016" PRIx64
                       "\n",
                       stage, report.pdo_digest, expected_digest);
}

inline int run_cia402_single_axis_cli(int argc, const char *const *argv, std::FILE *out,
                                      std::FILE *err) noexcept
{
    bool check_mode = false;
    bool dump_pdo = false;
    bool dump_bench = false;

    for (int i = 1; i < argc; ++i)
    {
        if (argv == nullptr || argv[i] == nullptr)
        {
            return 2;
        }
        const bool any_mode = check_mode || dump_pdo || dump_bench;
        if (!any_mode && std::strcmp(argv[i], "--check") == 0)
        {
            check_mode = true;
        }
        else if (!any_mode && std::strcmp(argv[i], "--dump-pdo-csv") == 0)
        {
            dump_pdo = true;
        }
        else if (!any_mode && std::strcmp(argv[i], "--dump-bench-csv") == 0)
        {
            dump_bench = true;
        }
        else
        {
            if (err != nullptr)
            {
                (void)std::fprintf(
                    err,
                    "Usage: plcopen_core_cia402_single_axis_demo [--check | --dump-pdo-csv | "
                    "--dump-bench-csv]\n");
            }
            return 2;
        }
    }

    static Cia402SingleAxisScenarioReport report{};
    if (!run_cia402_single_axis_scenario(report) ||
        report.pdo_digest != ExpectedCia402DemoPdoDigest)
    {
        write_cia402_demo_failure(report, ExpectedCia402DemoPdoDigest, err);
        return 1;
    }

    if (out == nullptr)
    {
        return 0;
    }

    if (dump_pdo)
    {
        return write_cia402_pdo_csv(report, out) ? 0 : 1;
    }
    if (dump_bench)
    {
        return write_cia402_bench_csv(report, out) ? 0 : 1;
    }

    if (std::fprintf(out,
                     "dc_locked=%d timing_gate=%d admitted=%d aligned=%d probe_verified=%d "
                     "glitch_held=%d wkc_fault_latched=%d fault_reset_emitted=%d "
                     "fault_recovered=%d direct_ipc_matched=%d pdo_digest=0x%016" PRIx64 "\n",
                     report.dc_locked ? 1 : 0,
                     report.timing_gate_passed ? 1 : 0,
                     report.static_admitted ? 1 : 0,
                     report.initial_aligned ? 1 : 0,
                     report.probe_verified ? 1 : 0,
                     report.glitch_held ? 1 : 0,
                     report.wkc_fault_latched ? 1 : 0,
                     report.fault_reset_emitted ? 1 : 0,
                     report.fault_recovered ? 1 : 0,
                     report.direct_ipc_matched ? 1 : 0,
                     report.pdo_digest) < 0)
    {
        return 1;
    }
    return 0;
}

} // namespace plcopen::core::demo
