#include "adapters/cia402_fieldbus_bridge.h"
#include "virtual_cia402_slave.h"

#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

namespace
{

using namespace plcopen::core;
using adapters::Cia402BridgeCommand;
using adapters::Cia402BridgeRequest;
using adapters::Cia402BridgeStepResult;
using adapters::Cia402CoordinatorConfig;
using adapters::Cia402CwDisableVoltage;
using adapters::Cia402CwEnableOp;
using adapters::Cia402CwFaultReset;
using adapters::Cia402CwQuickStop;
using adapters::Cia402CwShutdown;
using adapters::Cia402CwSwitchOn;
using adapters::Cia402ExchangeMeta;
using adapters::Cia402FieldbusBridge;
using adapters::Cia402FieldbusBridgeConfig;
using adapters::Cia402IpcControlChannel;
using adapters::Cia402IpcControlFrame;
using adapters::Cia402IpcOwners;
using adapters::is_valid_ipc_control_frame;
using adapters::Cia402ModeCsp;
using adapters::Cia402ModeDisplaySource;
using adapters::Cia402ObjActualPosition;
using adapters::Cia402ObjControlword;
using adapters::Cia402ObjModeDisplay;
using adapters::Cia402ObjModeOperation;
using adapters::Cia402ObjStatusword;
using adapters::Cia402ObjTargetPosition;
using adapters::Cia402ObjTouchProbeFunction;
using adapters::Cia402ObjTouchProbePos1Neg;
using adapters::Cia402ObjTouchProbePos1Pos;
using adapters::Cia402ObjTouchProbeStatus;
using adapters::Cia402PolarityPositionInvertBit;
using adapters::Cia402PositionScale;
using adapters::Cia402Probe1EnabledBit;
using adapters::Cia402Probe1NegStoredBit;
using adapters::Cia402Probe1PosStoredBit;
using adapters::Cia402ProbeVerifyResult;
using adapters::Cia402ProcessTraceRecord;
using adapters::Cia402SlaveReadback;
using adapters::Cia402State;
using adapters::Cia402StaticDriveProfile;
using adapters::Cia402StaticPdoMapper;
using adapters::Cia402StepOutcome;
using adapters::Cia402TouchProbeSample;
using adapters::compare_pdo_traces;
using adapters::compute_pdo_trace_digest;
using adapters::read_pdo_i8;
using adapters::read_pdo_le_i16;
using adapters::read_pdo_le_i32;
using adapters::read_pdo_le_u16;
using adapters::read_pdo_le_u32;
using adapters::unpack_touch_probe_tx;
using adapters::verify_probe_latch_capture;
using adapters::write_pdo_i8;
using adapters::write_pdo_le_i16;
using adapters::write_pdo_le_i32;
using adapters::write_pdo_le_u16;
using adapters::write_pdo_le_u32;

static_assert(sizeof(adapters::ipc::TransportHeader) == 128U,
              "X5 TransportHeader ABI must stay untouched");
static_assert(sizeof(adapters::ipc::ServoIpcRegion<8>) == 9344U,
              "X5 ServoIpcRegion<8> ABI must stay untouched");

int fail(const char *reason)
{
    std::printf("FAIL KB-120 %s\n", reason);
    return 1;
}

Cia402StaticDriveProfile make_f2_minimal_profile()
{
    Cia402StaticDriveProfile p{};
    p.config_version = 1U;
    p.vendor_id = 0x00000100U;
    p.product_code = 0x00000402U;
    p.min_revision = 0x00010000U;
    p.max_revision = 0x00010000U;
    p.expected_dc_cycle_ns = 1000000U;
    p.reference_counts_per_motor_rev = 4096U;
    p.gear_motor_revolutions = 1U;
    p.gear_shaft_revolutions = 1U;
    p.engineering_units_per_shaft_rev = 1024.0;
    p.expected_polarity = 0U;
    p.scale = {4.0, 0};
    p.mode_display_source = Cia402ModeDisplaySource::verified_sdo;
    p.assigned_rx_pdo = 0x1600U;
    p.rx_byte_length = 6U;
    p.rx_entry_count = 2U;
    p.rx_entries[0] = {Cia402ObjControlword, 0x00U, 16U, 0U};
    p.rx_entries[1] = {Cia402ObjTargetPosition, 0x00U, 32U, 2U};
    p.assigned_tx_pdo = 0x1A00U;
    p.tx_byte_length = 6U;
    p.tx_entry_count = 2U;
    p.tx_entries[0] = {Cia402ObjStatusword, 0x00U, 16U, 0U};
    p.tx_entries[1] = {Cia402ObjActualPosition, 0x00U, 32U, 2U};
    return p;
}

Cia402StaticDriveProfile make_sv660n_1702_1b02_profile()
{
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

Cia402SlaveReadback make_matching_readback(const Cia402StaticDriveProfile &p)
{
    Cia402SlaveReadback r{};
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
    r.requested_mode_6060 = Cia402ModeCsp;
    r.mode_display_valid = true;
    r.mode_display_6061 = Cia402ModeCsp;
    return r;
}

// Wraps VirtualCia402Slave (6B FSA + ServoSim core) into SV660N 19B Rx / 25B Tx
// process data frames so VirtualCia402Slave executes all CiA 402 state transitions.
struct VirtualSv660nSlave
{
    test::VirtualCia402Slave core{};
    std::int32_t pre_enable_counts = 0;
    bool seeded_operational_position = false;
    std::int8_t mode_display_6061 = Cia402ModeCsp;
    std::uint16_t probe_function_60b8 = 0U;
    std::uint16_t probe_status_60b9 = 0U;
    std::int32_t probe_latch_pos_60ba = 0;
    std::uint16_t error_code_603f = 0U;
    std::uint16_t next_wkc = 2U;
    std::uint64_t next_sequence = 100U;
    bool stationary = true;
    bool inject_glitch = false;
    std::int32_t glitch_counts = 0;
    bool freeze_sequence = false;
    bool override_stationary = false;
    bool override_stationary_value = true;

    void initialize(std::int32_t initial_counts)
    {
        core = test::VirtualCia402Slave{};
        core.power.initialize(); // -> switch_on_disabled (0x40)
        pre_enable_counts = initial_counts;
        seeded_operational_position = false;
        mode_display_6061 = Cia402ModeCsp;
        probe_function_60b8 = 0U;
        probe_status_60b9 = 0U;
        probe_latch_pos_60ba = 0;
        error_code_603f = 0U;
        next_wkc = 2U;
        next_sequence = 100U;
        stationary = true;
        inject_glitch = false;
        glitch_counts = 0;
        freeze_sequence = false;
        override_stationary = false;
        override_stationary_value = true;
    }

    std::int32_t actual_counts()
    {
        if (seeded_operational_position)
        {
            return core.actual_position();
        }
        return pre_enable_counts;
    }

    void apply_rx_19b(const std::uint8_t *rx, std::uint8_t rx_len)
    {
        if (rx == nullptr || rx_len != 19U)
        {
            return;
        }
        const std::uint16_t cw = read_pdo_le_u16(rx, 19U, 0U).value();
        const std::int32_t target = read_pdo_le_i32(rx, 19U, 2U).value();
        probe_function_60b8 = read_pdo_le_u16(rx, 19U, 13U).value();

        test::VirtualCia402Slave::Pdo f2_rx{};
        (void)write_pdo_le_u16(f2_rx.data(), 6U, 0U, cw);
        (void)write_pdo_le_i32(f2_rx.data(), 6U, 2U, target);
        const std::int32_t prev_pos = actual_counts();
        core.receive(f2_rx);
        if (core.power.operational())
        {
            seeded_operational_position = true;
            stationary = (core.actual_position() == prev_pos);
        }
        else
        {
            pre_enable_counts = actual_counts();
            stationary = true;
        }
    }

    void build_tx_25b(std::uint8_t *tx_out, std::uint8_t &tx_len_out)
    {
        const auto f2_tx = core.transmit();
        std::uint16_t sw = read_pdo_le_u16(f2_tx.data(), 6U, 0U).value();
        if (core.power.operational())
        {
            sw = static_cast<std::uint16_t>(sw | 0x1610U); // voltage + remote + target bits -> 0x1637
        }
        const std::int32_t pos = inject_glitch ? glitch_counts : actual_counts();
        std::memset(tx_out, 0, 25U);
        (void)write_pdo_le_u16(tx_out, 25U, 0U, error_code_603f);
        (void)write_pdo_le_u16(tx_out, 25U, 2U, sw);
        (void)write_pdo_le_i32(tx_out, 25U, 4U, pos);
        (void)write_pdo_i8(tx_out, 25U, 14U, mode_display_6061);
        (void)write_pdo_le_u16(tx_out, 25U, 15U, probe_status_60b9);
        (void)write_pdo_le_i32(tx_out, 25U, 17U, probe_latch_pos_60ba);
        tx_len_out = 25U;
    }

    static rt::ErrorCode exchange_cb(void *ctx, const std::uint8_t *rx_bytes, std::uint8_t rx_len,
                                     std::uint8_t *tx_out, std::uint8_t &tx_len_out,
                                     std::uint16_t &wkc_out, Cia402ExchangeMeta &meta_out) noexcept
    {
        auto *self = static_cast<VirtualSv660nSlave *>(ctx);
        if (self == nullptr || tx_out == nullptr)
        {
            return rt::ErrorCode::invalid_argument;
        }
        if (rx_bytes != nullptr && rx_len > 0U && self->next_wkc != 0U)
        {
            self->apply_rx_19b(rx_bytes, rx_len);
        }
        self->build_tx_25b(tx_out, tx_len_out);
        wkc_out = self->next_wkc;
        meta_out.has_sequence = true;
        meta_out.sequence = self->freeze_sequence ? self->next_sequence : self->next_sequence++;
        meta_out.stationary =
            self->override_stationary ? self->override_stationary_value : self->stationary;
        meta_out.dc_valid = true;
        meta_out.slave_dc_ns = static_cast<std::int64_t>(meta_out.sequence) * 1000000LL;
        return rt::ErrorCode::ok;
    }
};

int check_configure_rejections_and_preconditions()
{
    static axis::AxisModel axis_a;
    static axis::AxisModel axis_b;
    static adapters::ipc::ServoIpcRegion<8> region{};
    (void)region.initialize(1U, 1000000ULL, 1ULL);
    const Cia402IpcOwners owners{};
    (void)Cia402FieldbusBridge::claim_ipc_bus_owners(region, owners);
    (void)Cia402FieldbusBridge::claim_ipc_executor_owners(region, owners);
    (void)region.transition(adapters::ipc::TransportState::priming,
                            adapters::ipc::TransportState::running);

    Cia402FieldbusBridge bridge;
    Cia402BridgeStepResult res{};
    if (bridge.configured() ||
        bridge.step_direct(axis_a, {}, res) != rt::ErrorCode::precondition_failed ||
        bridge.bus_publish_feedback_to_ipc(region, owners) != rt::ErrorCode::precondition_failed ||
        bridge.bus_consume_setpoint_from_ipc(region, axis_b, Cia402BridgeRequest::none, res, 0U,
                                             owners) != rt::ErrorCode::precondition_failed ||
        bridge.step_ipc_lockstep(region, axis_a, axis_b, {}, res, owners) !=
            rt::ErrorCode::precondition_failed)
    {
        return fail("unconfigured bridge must reject steps with precondition_failed");
    }

    const auto sv660 = make_sv660n_1702_1b02_profile();
    Cia402StaticPdoMapper unadmitted_mapper;
    Cia402StaticPdoMapper admitted_mapper;
    if (admitted_mapper.admit(sv660, make_matching_readback(sv660)) != rt::ErrorCode::ok)
    {
        return fail("SV660N mapper admit");
    }

    VirtualSv660nSlave slave{};
    slave.initialize(1000);

    Cia402FieldbusBridgeConfig valid_cfg{};
    valid_cfg.mapper = &admitted_mapper;
    valid_cfg.profile = &sv660;
    valid_cfg.coordinator.scale = sv660.scale;
    valid_cfg.coordinator.guard.max_position_step = 5.0;
    valid_cfg.coordinator.guard.max_consecutive_rejects = 2U;
    valid_cfg.coordinator.confirm_timeout_cycles = 2U;
    valid_cfg.exchange_fn = &VirtualSv660nSlave::exchange_cb;
    valid_cfg.exchange_ctx = &slave;
    valid_cfg.expected_wkc = 2U;
    valid_cfg.max_ipc_starvation_cycles = 3U;

    {
        auto c = valid_cfg;
        c.mapper = nullptr;
        if (bridge.configure(c) != rt::ErrorCode::invalid_argument || bridge.configured())
        {
            return fail("null mapper must return invalid_argument");
        }
    }
    {
        auto c = valid_cfg;
        c.mapper = &unadmitted_mapper;
        if (bridge.configure(c) != rt::ErrorCode::invalid_argument || bridge.configured())
        {
            return fail("unadmitted mapper must return invalid_argument");
        }
    }
    {
        auto c = valid_cfg;
        c.profile = nullptr;
        if (bridge.configure(c) != rt::ErrorCode::invalid_argument || bridge.configured())
        {
            return fail("null profile must return invalid_argument");
        }
    }
    {
        auto mismatched_ver = sv660;
        mismatched_ver.config_version += 1U;
        auto c = valid_cfg;
        c.profile = &mismatched_ver;
        if (bridge.configure(c) != rt::ErrorCode::invalid_argument || bridge.configured())
        {
            return fail("mapper/profile version mismatch must return invalid_argument");
        }
    }
    {
        auto c = valid_cfg;
        c.exchange_fn = nullptr;
        if (bridge.configure(c) != rt::ErrorCode::invalid_argument || bridge.configured())
        {
            return fail("null exchange_fn must return invalid_argument");
        }
    }
    {
        auto c = valid_cfg;
        c.expected_wkc = 0U;
        if (bridge.configure(c) != rt::ErrorCode::invalid_argument || bridge.configured())
        {
            return fail("zero expected_wkc must return invalid_argument");
        }
    }
    {
        auto c = valid_cfg;
        c.max_ipc_starvation_cycles = 0U;
        if (bridge.configure(c) != rt::ErrorCode::invalid_argument || bridge.configured())
        {
            return fail("zero max_ipc_starvation_cycles must return invalid_argument");
        }
    }
    {
        auto c = valid_cfg;
        c.coordinator.scale.counts_per_unit = 0.0;
        if (bridge.configure(c) != rt::ErrorCode::invalid_argument || bridge.configured())
        {
            return fail("invalid coordinator scale must return invalid_argument");
        }
    }
    // KB-125: coordinator.scale must match profile.scale (sign, magnitude, zero_offset).
    {
        auto c_mag = valid_cfg;
        c_mag.coordinator.scale.counts_per_unit = -32768.0;
        auto c_sign = valid_cfg;
        c_sign.coordinator.scale.counts_per_unit = 65536.0;
        auto c_zero = valid_cfg;
        c_zero.coordinator.scale.zero_offset = 0;
        if (bridge.configure(c_mag) != rt::ErrorCode::invalid_argument || bridge.configured() ||
            bridge.configure(c_sign) != rt::ErrorCode::invalid_argument || bridge.configured() ||
            bridge.configure(c_zero) != rt::ErrorCode::invalid_argument || bridge.configured())
        {
            return fail("KB-125 coordinator/profile scale mismatch must return invalid_argument");
        }
    }

    if (bridge.configure(valid_cfg) != rt::ErrorCode::ok || !bridge.configured())
    {
        return fail("valid bridge configuration failed");
    }

    // Reconfiguring with bad arguments must clear readiness fail-closed.
    {
        auto bad = valid_cfg;
        bad.expected_wkc = 0U;
        if (bridge.configure(bad) != rt::ErrorCode::invalid_argument || bridge.configured() ||
            bridge.step_direct(axis_a, {}, res) != rt::ErrorCode::precondition_failed)
        {
            return fail("failed reconfigure must leave bridge unready");
        }
    }
    return 0;
}

int check_cia402_power_ladder_wkc_loss_and_fault_reset()
{
    const auto sv660 = make_sv660n_1702_1b02_profile();
    Cia402StaticPdoMapper mapper;
    if (mapper.admit(sv660, make_matching_readback(sv660)) != rt::ErrorCode::ok)
    {
        return fail("admit SV660N mapper for ladder test");
    }

    // Initial position +1.25 mm -> 1000 + round(1.25 * -65536.0) = 1000 - 81920 = -80920 counts.
    constexpr std::int32_t InitCounts = -80920;
    VirtualSv660nSlave slave{};
    slave.initialize(InitCounts);

    Cia402FieldbusBridgeConfig cfg{};
    cfg.mapper = &mapper;
    cfg.profile = &sv660;
    cfg.coordinator.scale = sv660.scale;
    cfg.coordinator.guard.max_position_step = 4.0;
    cfg.coordinator.guard.max_consecutive_rejects = 2U;
    cfg.coordinator.confirm_timeout_cycles = 2U;
    cfg.exchange_fn = &VirtualSv660nSlave::exchange_cb;
    cfg.exchange_ctx = &slave;
    cfg.expected_wkc = 2U;
    cfg.max_ipc_starvation_cycles = 3U;

    Cia402FieldbusBridge bridge;
    if (bridge.configure(cfg) != rt::ErrorCode::ok)
    {
        return fail("configure bridge for ladder test");
    }

    static axis::AxisModel axis;
    axis.set_power_feedback(false);
    Cia402BridgeStepResult res{};

    // Cycle 0: passive none -> 0x0000 Disable Voltage, echoes actual -80920 into 0x607A.
    if (bridge.step_direct(axis, {Cia402BridgeRequest::none}, res) != rt::ErrorCode::ok ||
        res.controlword != Cia402CwDisableVoltage || res.target_counts != InitCounts ||
        res.trace.outcome != Cia402StepOutcome::idle ||
        read_pdo_le_u16(res.trace.rx_bytes, 19U, 0U).value() != Cia402CwDisableVoltage ||
        read_pdo_le_i32(res.trace.rx_bytes, 19U, 2U).value() != InitCounts ||
        read_pdo_i8(res.trace.rx_bytes, 19U, 12U).value() != Cia402ModeCsp)
    {
        return fail("cycle 0 passive pre-enable echo");
    }

    // Cycle 1: enable from Switch On Disabled (0x0040) -> emits 0x0006 Shutdown.
    if (bridge.step_direct(axis, {Cia402BridgeRequest::enable}, res) != rt::ErrorCode::ok ||
        res.controlword != Cia402CwShutdown || res.target_counts != InitCounts ||
        res.trace.outcome != Cia402StepOutcome::waiting ||
        axis.status() != axis::AxisStatus::disabled)
    {
        return fail("cycle 1 ladder 0x0006 Shutdown");
    }

    // Cycle 2: slave in Ready To Switch On (0x0021) -> emits 0x0007 Switch On.
    if (bridge.step_direct(axis, {Cia402BridgeRequest::enable}, res) != rt::ErrorCode::ok ||
        slave.core.power.state() != Cia402State::ready_to_switch_on ||
        res.controlword != Cia402CwSwitchOn || res.target_counts != InitCounts ||
        res.trace.outcome != Cia402StepOutcome::waiting)
    {
        return fail("cycle 2 ladder 0x0007 Switch On");
    }

    // Cycle 3: slave in Switched On (0x0023) -> emits 0x000F Enable Operation.
    if (bridge.step_direct(axis, {Cia402BridgeRequest::enable}, res) != rt::ErrorCode::ok ||
        slave.core.power.state() != Cia402State::switched_on ||
        res.controlword != Cia402CwEnableOp || res.target_counts != InitCounts ||
        res.trace.outcome != Cia402StepOutcome::waiting)
    {
        return fail("cycle 3 ladder 0x000F Enable Operation");
    }

    // Cycle 4: slave enters Operation Enabled (0x1637) -> zero-jump alignment!
    if (bridge.step_direct(axis, {Cia402BridgeRequest::enable}, res) != rt::ErrorCode::ok ||
        slave.core.power.state() != Cia402State::operation_enabled ||
        res.controlword != Cia402CwEnableOp || res.target_counts != InitCounts ||
        res.trace.outcome != Cia402StepOutcome::aligned || !axis.powered() ||
        axis.status() != axis::AxisStatus::standstill ||
        std::fabs(axis.snapshot().command_position - 1.25) > 1e-12 ||
        std::fabs(axis.snapshot().actual_position - 1.25) > 1e-12)
    {
        return fail("cycle 4 zero-jump alignment in Operation Enabled");
    }

    // Cycle 5: move to +1.75 mm -> 1000 - 114688 = -113688 counts.
    constexpr std::int32_t Counts175 = -113688;
    if (bridge.step_direct(axis, {Cia402BridgeRequest::enable, true, 1.75, 0x0011U}, res) !=
            rt::ErrorCode::ok ||
        res.trace.outcome != Cia402StepOutcome::sent || res.target_counts != Counts175 ||
        read_pdo_le_i32(res.trace.rx_bytes, 19U, 2U).value() != Counts175 ||
        read_pdo_le_u16(res.trace.rx_bytes, 19U, 13U).value() != 0x0011U)
    {
        return fail("cycle 5 forward motion target and 0x60B8 packing");
    }

    // Cycle 6: slave now reports -113688 (+1.75 mm); command reverse to +0.50 mm (-31768 counts).
    constexpr std::int32_t Counts050 = -31768;
    if (bridge.step_direct(axis, {Cia402BridgeRequest::enable, true, 0.50, 0x0011U}, res) !=
            rt::ErrorCode::ok ||
        slave.actual_counts() != Counts175 || slave.probe_function_60b8 != 0x0011U ||
        std::fabs(axis.snapshot().actual_position - 1.75) > 1e-12 ||
        res.trace.outcome != Cia402StepOutcome::sent || res.target_counts != Counts050)
    {
        return fail("cycle 6 reverse motion target");
    }

    // Cycle 7: step once at +0.50 mm so slave latches Counts050, then queue active + buffered
    // commands on AxisModel and inject WKC mismatch (wkc = 0 != 2) on Cycle 8!
    if (bridge.step_direct(axis, {Cia402BridgeRequest::enable, false, 0.0}, res) !=
            rt::ErrorCode::ok ||
        slave.actual_counts() != Counts050 || res.trace.outcome != Cia402StepOutcome::idle ||
        res.target_counts != Counts050)
    {
        return fail("cycle 7 hold at +0.50 mm");
    }

    axis::AxisCommand cmd1{};
    cmd1.kind = axis::CommandKind::move_absolute;
    cmd1.value = 10.0;
    axis::AxisCommand cmd2 = cmd1;
    cmd2.value = 20.0;
    cmd2.buffer_mode = axis::BufferMode::buffered;
    const auto id1 = axis.submit(cmd1);
    const auto id2 = axis.submit(cmd2);
    if (!id1 || !id2 || !axis.has_standalone_motion())
    {
        return fail("queue active + buffered commands before WKC drop");
    }

    slave.next_wkc = 0U;
    if (bridge.step_direct(axis, {Cia402BridgeRequest::enable, true, 3.0}, res) !=
            rt::ErrorCode::ok ||
        res.wkc != 0U || res.trace.outcome != Cia402StepOutcome::transport_fault ||
        res.trace.axis_status != axis::AxisStatus::errorstop ||
        res.trace.error != rt::ErrorCode::precondition_failed || axis.powered() ||
        axis.status() != axis::AxisStatus::errorstop || axis.has_standalone_motion() ||
        bridge.coordinator().has_staged_target() || res.controlword != Cia402CwDisableVoltage ||
        res.target_counts != Counts050)
    {
        return fail("WKC mismatch must latch ErrorStop, clear queue, and suppress +3.0 target");
    }

    // Drive enters Fault (0x0008) and communication recovers (wkc = 2).
    slave.core.power.fault_event();
    slave.core.power.fault_reaction_complete();
    slave.next_wkc = 2U;
    if (slave.core.power.state() != Cia402State::fault)
    {
        return fail("slave enter fault state");
    }

    // Fault reset cycle A: emits 0x0080 rising edge while drive reports 0x0008 (fault).
    if (bridge.step_direct(axis, {Cia402BridgeRequest::fault_reset}, res) != rt::ErrorCode::ok ||
        res.controlword != Cia402CwFaultReset ||
        res.trace.outcome != Cia402StepOutcome::latched_fault)
    {
        return fail("fault_reset cycle A must emit 0x0080 rising edge");
    }

    // Fault reset cycle B: slave applied 0x0080 -> Switch On Disabled (0x0040) -> reset_complete!
    if (bridge.step_direct(axis, {Cia402BridgeRequest::fault_reset}, res) != rt::ErrorCode::ok ||
        slave.core.power.state() != Cia402State::switch_on_disabled ||
        res.trace.outcome != Cia402StepOutcome::reset_complete ||
        res.controlword != Cia402CwDisableVoltage || axis.snapshot().error ||
        axis.status() != axis::AxisStatus::disabled)
    {
        return fail("fault_reset cycle B must complete reset and drop bit 7");
    }

    // Re-enable after fault reset: climbs 0x0006 -> 0x0007 -> 0x000F -> aligned at +0.50 mm
    // without re-sending old +3.0 / 10.0 / 20.0 targets!
    for (int step = 0; step < 4; ++step)
    {
        if (bridge.step_direct(axis, {Cia402BridgeRequest::enable}, res) != rt::ErrorCode::ok ||
            res.target_counts != Counts050)
        {
            return fail("re-enable after fault_reset must never resend stale targets");
        }
    }
    if (res.trace.outcome != Cia402StepOutcome::aligned || !axis.powered() ||
        axis.status() != axis::AxisStatus::standstill ||
        std::fabs(axis.snapshot().command_position - 0.50) > 1e-12)
    {
        return fail("re-enable alignment at +0.50 mm");
    }

    // Host quick_stop -> emits 0x0002, slave transitions to quick_stop_active on next exchange.
    if (bridge.step_direct(axis, {Cia402BridgeRequest::quick_stop}, res) != rt::ErrorCode::ok ||
        res.controlword != Cia402CwQuickStop || axis.powered() ||
        axis.status() != axis::AxisStatus::disabled)
    {
        return fail("host quick_stop must emit 0x0002 and disable axis");
    }
    if (bridge.step_direct(axis, {Cia402BridgeRequest::disable}, res) != rt::ErrorCode::ok ||
        slave.core.power.state() != Cia402State::quick_stop_active ||
        res.controlword != Cia402CwDisableVoltage)
    {
        return fail("slave quick_stop_active and disable voltage transition");
    }
    return 0;
}

int check_direct_vs_x5_ipc_trace_equivalence_and_starvation()
{
    const auto sv660 = make_sv660n_1702_1b02_profile();
    Cia402StaticPdoMapper mapper;
    if (mapper.admit(sv660, make_matching_readback(sv660)) != rt::ErrorCode::ok)
    {
        return fail("admit SV660N mapper for IPC test");
    }

    // Check X5 IPC precondition rejections first (§3 row 2).
    {
        VirtualSv660nSlave dummy_slave{};
        dummy_slave.initialize(0);
        Cia402FieldbusBridge bridge;
        Cia402FieldbusBridgeConfig cfg{};
        cfg.mapper = &mapper;
        cfg.profile = &sv660;
        cfg.coordinator.scale = sv660.scale;
        cfg.coordinator.guard.max_position_step = 4.0;
        cfg.coordinator.guard.max_consecutive_rejects = 2U;
        cfg.coordinator.confirm_timeout_cycles = 2U;
        cfg.exchange_fn = &VirtualSv660nSlave::exchange_cb;
        cfg.exchange_ctx = &dummy_slave;
        cfg.expected_wkc = 2U;
        cfg.max_ipc_starvation_cycles = 3U;
        if (bridge.configure(cfg) != rt::ErrorCode::ok)
        {
            return fail("configure dummy IPC bridge");
        }

        static axis::AxisModel exec_ax;
        static axis::AxisModel bus_ax;
        static adapters::ipc::ServoIpcRegion<8> bad_region{};
        Cia402BridgeStepResult out{};
        const Cia402IpcOwners owners{};

        // 1. Uninitialized region
        if (bridge.bus_publish_feedback_to_ipc(bad_region, owners) !=
                rt::ErrorCode::precondition_failed ||
            Cia402FieldbusBridge::executor_step_via_ipc(bad_region, exec_ax, {}, owners) !=
                rt::ErrorCode::precondition_failed)
        {
            return fail("uninitialized ServoIpcRegion must be rejected");
        }

        // 2. Priming state (not yet running)
        if (!bad_region.initialize(1U, 1000000ULL, 7ULL) ||
            !Cia402FieldbusBridge::claim_ipc_bus_owners(bad_region, owners) ||
            !Cia402FieldbusBridge::claim_ipc_executor_owners(bad_region, owners))
        {
            return fail("initialize bad_region in priming");
        }
        if (bridge.bus_publish_feedback_to_ipc(bad_region, owners) !=
            rt::ErrorCode::precondition_failed)
        {
            return fail("priming ServoIpcRegion must be rejected until running");
        }

        // 3. Corrupted magic & invalid axis_count while running
        (void)bad_region.transition(adapters::ipc::TransportState::priming,
                                    adapters::ipc::TransportState::running);
        bad_region.header.magic = 0U;
        if (bridge.bus_publish_feedback_to_ipc(bad_region, owners) !=
            rt::ErrorCode::precondition_failed)
        {
            return fail("invalid magic must be rejected");
        }
        bad_region.header.magic = adapters::ipc::TransportMagic;
        bad_region.header.axis_count = 0U;
        if (bridge.bus_publish_feedback_to_ipc(bad_region, owners) !=
            rt::ErrorCode::precondition_failed)
        {
            return fail("zero axis_count must be rejected");
        }
        bad_region.header.axis_count = 1U;
        bad_region.set_error(adapters::ipc::TransportError::peer_lost);
        if (bridge.step_ipc_lockstep(bad_region, exec_ax, bus_ax, {}, out, owners) !=
            rt::ErrorCode::precondition_failed)
        {
            return fail("faulted ServoIpcRegion must be rejected");
        }
    }

    // Run 12-cycle scenario (4 power-up/align cycles + 8 bidirectional motion & glitch cycles)
    // in BOTH Direct mode and X5 ServoIpcRegion<8> two-side IPC mode!
    constexpr std::size_t TraceLen = 12U;
    constexpr std::int32_t StartCounts = 1000 - 65536; // +1.0 mm
    const std::array<double, TraceLen> targets = {
        1.0, 1.0, 1.0, 1.0, // cycles 0..3: 0x0006 -> 0x0007 -> 0x000F -> aligned at +1.0 mm
        1.4, 1.9, 1.2, 0.3, -0.4, -0.9, -0.2, 0.0};

    static std::array<Cia402ProcessTraceRecord, TraceLen> direct_trace{};
    static std::array<Cia402ProcessTraceRecord, TraceLen> ipc_trace{};

    // --- Direct mode run ---
    {
        VirtualSv660nSlave direct_slave{};
        direct_slave.initialize(StartCounts);

        Cia402FieldbusBridge direct_bridge;
        Cia402FieldbusBridgeConfig cfg{};
        cfg.mapper = &mapper;
        cfg.profile = &sv660;
        cfg.coordinator.scale = sv660.scale;
        cfg.coordinator.guard.max_position_step = 2.0;
        cfg.coordinator.guard.max_consecutive_rejects = 2U;
        cfg.coordinator.confirm_timeout_cycles = 2U;
        cfg.exchange_fn = &VirtualSv660nSlave::exchange_cb;
        cfg.exchange_ctx = &direct_slave;
        cfg.expected_wkc = 2U;
        cfg.max_ipc_starvation_cycles = 3U;
        if (direct_bridge.configure(cfg) != rt::ErrorCode::ok)
        {
            return fail("configure direct_bridge");
        }

        static axis::AxisModel direct_axis;
        direct_axis.set_power_feedback(false);
        for (std::size_t k = 0U; k < TraceLen; ++k)
        {
            // Inject a single-cycle encoder glitch on cycle 8 (+10.0 mm jump > 2.0 mm limit)
            direct_slave.inject_glitch = (k == 8U);
            direct_slave.glitch_counts = 1000 - (12 * 65536);

            Cia402BridgeCommand cmd{};
            cmd.request = Cia402BridgeRequest::enable;
            cmd.has_target = (k >= 4U);
            cmd.target_position = targets[k];

            Cia402BridgeStepResult out{};
            if (direct_bridge.step_direct(direct_axis, cmd, out) != rt::ErrorCode::ok)
            {
                return fail("direct_bridge step failed");
            }
            direct_trace[k] = out.trace;
        }
    }

    // --- X5 ServoIpcRegion<8> two-side IPC run + starvation test ---
    {
        VirtualSv660nSlave ipc_slave{};
        ipc_slave.initialize(StartCounts);

        Cia402FieldbusBridge ipc_bridge;
        Cia402FieldbusBridgeConfig cfg{};
        cfg.mapper = &mapper;
        cfg.profile = &sv660;
        cfg.coordinator.scale = sv660.scale;
        cfg.coordinator.guard.max_position_step = 2.0;
        cfg.coordinator.guard.max_consecutive_rejects = 2U;
        cfg.coordinator.confirm_timeout_cycles = 2U;
        cfg.exchange_fn = &VirtualSv660nSlave::exchange_cb;
        cfg.exchange_ctx = &ipc_slave;
        cfg.expected_wkc = 2U;
        cfg.max_ipc_starvation_cycles = 3U;
        if (ipc_bridge.configure(cfg) != rt::ErrorCode::ok)
        {
            return fail("configure ipc_bridge");
        }

        static adapters::ipc::ServoIpcRegion<8> region{};
        const Cia402IpcOwners owners{};
        if (!region.initialize(1U, 1000000ULL, 42ULL) ||
            !Cia402FieldbusBridge::claim_ipc_bus_owners(region, owners) ||
            !Cia402FieldbusBridge::claim_ipc_executor_owners(region, owners) ||
            !region.transition(adapters::ipc::TransportState::priming,
                               adapters::ipc::TransportState::running))
        {
            return fail("initialize running ServoIpcRegion<8>");
        }

        static axis::AxisModel executor_axis;
        static axis::AxisModel bus_axis;
        executor_axis.set_power_feedback(false);
        bus_axis.set_power_feedback(false);

        for (std::size_t k = 0U; k < TraceLen; ++k)
        {
            ipc_slave.inject_glitch = (k == 8U);
            ipc_slave.glitch_counts = 1000 - (12 * 65536);

            Cia402BridgeCommand cmd{};
            cmd.request = Cia402BridgeRequest::enable;
            cmd.has_target = (k >= 4U);
            cmd.target_position = targets[k];

            Cia402BridgeStepResult out{};
            // Exercise both explicit two-side bus/executor split and step_ipc_lockstep.
            if ((k & 1U) == 0U)
            {
                if (ipc_bridge.bus_publish_feedback_to_ipc(region, owners) != rt::ErrorCode::ok ||
                    Cia402FieldbusBridge::executor_step_via_ipc(region, executor_axis, cmd,
                                                                owners) != rt::ErrorCode::ok ||
                    ipc_bridge.bus_consume_setpoint_from_ipc(region, bus_axis, cmd.request, out,
                                                             cmd.probe_function_60b8,
                                                             owners) != rt::ErrorCode::ok)
                {
                    return fail("two-side IPC step failed");
                }
            }
            else
            {
                if (ipc_bridge.step_ipc_lockstep(region, executor_axis, bus_axis, cmd, out,
                                                 owners) != rt::ErrorCode::ok)
                {
                    return fail("lockstep IPC step failed");
                }
            }
            ipc_trace[k] = out.trace;
        }

        const auto cmp = compare_pdo_traces(direct_trace.data(), direct_trace.size(),
                                            ipc_trace.data(), ipc_trace.size());
        if (!cmp.matched)
        {
            std::printf("trace mismatch at index=%zu field=%u byte=%zu\n", cmp.record_index,
                        static_cast<unsigned>(cmp.field), cmp.byte_offset);
            return fail("Direct vs X5 IPC PDO traces must match 100%");
        }
        const auto d_direct = compute_pdo_trace_digest(direct_trace.data(), direct_trace.size());
        const auto d_ipc = compute_pdo_trace_digest(ipc_trace.data(), ipc_trace.size());
        if (!d_direct || !d_ipc || d_direct.value() != d_ipc.value())
        {
            return fail("Direct vs X5 IPC trace digest mismatch");
        }

        // Verify phase_tick, heartbeats, and TransportStatusSnapshot after 12 lockstep cycles.
        adapters::ipc::TransportStatusSnapshot snap{};
        std::uint64_t snap_seq = 0U;
        if (region.header.phase_tick.load(std::memory_order_acquire) != TraceLen ||
            region.header.bus_heartbeat.load(std::memory_order_acquire) != TraceLen ||
            region.header.executor_heartbeat.load(std::memory_order_acquire) != TraceLen ||
            region.status.read(snap, snap_seq, 8U) != rt::IpcStatus::ok ||
            snap.generation != 42ULL || snap.feedback_published != TraceLen ||
            snap.feedback_consumed != TraceLen || snap.setpoints_published != TraceLen ||
            snap.setpoints_consumed != TraceLen || snap.setpoint_starvation != 0U ||
            snap.feedback_dropped != 0U)
        {
            return fail("X5 IPC header heartbeats or TransportStatusSnapshot counters");
        }

        // D5: Inject 3 consecutive IPC setpoint starvation cycles (executor stops pushing).
        const std::int32_t safe_counts_before_starve = ipc_bridge.last_safe_target_counts();
        ipc_slave.inject_glitch = false;
        for (std::uint32_t s = 1U; s <= 3U; ++s)
        {
            Cia402BridgeStepResult starve_out{};
            if (ipc_bridge.bus_publish_feedback_to_ipc(region, owners) != rt::ErrorCode::ok ||
                ipc_bridge.bus_consume_setpoint_from_ipc(
                    region, bus_axis, Cia402BridgeRequest::enable, starve_out, 0U, owners) !=
                    rt::ErrorCode::ok)
            {
                return fail("IPC bus starvation cycle step");
            }
            if (!starve_out.starvation_detected || starve_out.starvation_streak != s ||
                starve_out.target_counts != safe_counts_before_starve)
            {
                return fail("IPC starvation streak or held safe target counts");
            }
            if (s < 3U)
            {
                if (starve_out.controlword != Cia402CwEnableOp)
                {
                    return fail("below starvation threshold must hold 0x000F");
                }
            }
            else
            {
                if (starve_out.controlword != Cia402CwQuickStop ||
                    read_pdo_le_u16(starve_out.trace.rx_bytes, 19U, 0U).value() !=
                        Cia402CwQuickStop ||
                    starve_out.trace.outcome != Cia402StepOutcome::starved_fault ||
                    bus_axis.status() != axis::AxisStatus::errorstop)
                {
                    return fail("reaching max_ipc_starvation_cycles must force 0x0002 quick stop");
                }
            }
        }

        if (region.status.read(snap, snap_seq, 8U) != rt::IpcStatus::ok ||
            snap.setpoint_starvation != 3U || snap.feedback_published != (TraceLen + 3U) ||
            snap.setpoints_consumed != TraceLen)
        {
            return fail("TransportStatusSnapshot setpoint_starvation counter");
        }

        // One more bus read confirms slave received 0x0002 and entered quick_stop_active.
        if (ipc_bridge.bus_publish_feedback_to_ipc(region, owners) != rt::ErrorCode::ok ||
            ipc_slave.core.power.state() != Cia402State::quick_stop_active)
        {
            return fail("slave must enter quick_stop_active after 0x0002 starvation quick-stop");
        }
    }
    return 0;
}

int check_touch_probe_latch_unpack_and_verification()
{
    const auto f2 = make_f2_minimal_profile();
    const auto sv660 = make_sv660n_1702_1b02_profile();

    // 1. Profile without 0x60B9/0x60BA/0x60BB (F2 6/6) -> unsupported
    {
        const std::uint8_t f2_tx[6] = {};
        Cia402TouchProbeSample sample{};
        if (unpack_touch_probe_tx(f2, f2_tx, 6U, sample) != rt::ErrorCode::unsupported ||
            sample.mapped_status || sample.pos_edge_latched || sample.neg_edge_latched)
        {
            return fail("F2 6/6 minimal profile must return unsupported for touch probe");
        }
    }

    // 2. Null buffer & length mismatch bounds checks
    {
        const std::uint8_t sv_tx[25] = {};
        Cia402TouchProbeSample sample{};
        if (unpack_touch_probe_tx(sv660, nullptr, 25U, sample) != rt::ErrorCode::invalid_argument ||
            unpack_touch_probe_tx(sv660, sv_tx, 24U, sample) != rt::ErrorCode::out_of_range ||
            unpack_touch_probe_tx(sv660, sv_tx, 26U, sample) != rt::ErrorCode::out_of_range)
        {
            return fail("unpack_touch_probe_tx null or length mismatch checks");
        }
    }

    // 3. SV660N 0x1B02 25B TxPDO positive edge latch extraction & rising-edge detection in bridge
    {
        // +2.0 mm under scale {-65536.0, 1000} -> 1000 - 131072 = -130072 counts
        constexpr std::int32_t LatchCounts2Mm = -130072;
        std::uint8_t tx[25] = {};
        (void)write_pdo_le_u16(tx, 25U, 15U, Cia402Probe1EnabledBit);
        (void)write_pdo_le_i32(tx, 25U, 17U, LatchCounts2Mm);

        Cia402TouchProbeSample sample{};
        if (unpack_touch_probe_tx(sv660, tx, 25U, sample) != rt::ErrorCode::ok ||
            !sample.mapped_status || sample.status_60b9 != Cia402Probe1EnabledBit ||
            sample.pos_edge_latched || sample.neg_edge_latched)
        {
            return fail("armed but unlatched 0x60B9 must not set pos_edge_latched");
        }

        (void)write_pdo_le_u16(
            tx, 25U, 15U,
            static_cast<std::uint16_t>(Cia402Probe1EnabledBit | Cia402Probe1PosStoredBit));
        if (unpack_touch_probe_tx(sv660, tx, 25U, sample) != rt::ErrorCode::ok ||
            !sample.mapped_status || !sample.pos_edge_latched ||
            sample.pos_latch_60ba != LatchCounts2Mm || sample.neg_edge_latched)
        {
            return fail("SV660N 0x1B02 positive edge latch decode");
        }

        // Dual-edge profile mapping 0x60B9 + 0x60BA + 0x60BB (e.g. 0x1B01 with verified_sdo 0x6061)
        auto dual_prof = sv660;
        dual_prof.mode_display_source = Cia402ModeDisplaySource::verified_sdo;
        dual_prof.assigned_tx_pdo = 0x1B01U;
        dual_prof.tx_byte_length = 28U;
        dual_prof.tx_entry_count = 9U;
        dual_prof.tx_entries[0] = {0x603FU, 0x00U, 16U, 0U};
        dual_prof.tx_entries[1] = {Cia402ObjStatusword, 0x00U, 16U, 2U};
        dual_prof.tx_entries[2] = {Cia402ObjActualPosition, 0x00U, 32U, 4U};
        dual_prof.tx_entries[3] = {0x6077U, 0x00U, 16U, 8U};
        dual_prof.tx_entries[4] = {0x60F4U, 0x00U, 32U, 10U};
        dual_prof.tx_entries[5] = {Cia402ObjTouchProbeStatus, 0x00U, 16U, 14U};
        dual_prof.tx_entries[6] = {Cia402ObjTouchProbePos1Pos, 0x00U, 32U, 16U};
        dual_prof.tx_entries[7] = {Cia402ObjTouchProbePos1Neg, 0x00U, 32U, 20U};
        dual_prof.tx_entries[8] = {0x60FDU, 0x00U, 32U, 24U};

        std::uint8_t dual_tx[28] = {};
        (void)write_pdo_le_u16(
            dual_tx, 28U, 14U,
            static_cast<std::uint16_t>(Cia402Probe1EnabledBit | Cia402Probe1NegStoredBit));
        (void)write_pdo_le_i32(dual_tx, 28U, 16U, 12345);
        (void)write_pdo_le_i32(dual_tx, 28U, 20U, -64536);

        Cia402TouchProbeSample dual_sample{};
        if (unpack_touch_probe_tx(dual_prof, dual_tx, 28U, dual_sample) != rt::ErrorCode::ok ||
            !dual_sample.mapped_status || dual_sample.pos_edge_latched ||
            !dual_sample.neg_edge_latched || dual_sample.neg_latch_60bb != -64536)
        {
            return fail("dual-edge 0x60BB negative edge latch decode");
        }
    }

    // 4. verify_probe_latch_capture tolerance pass, position fail, tick fail, and invalid arguments
    {
        const Cia402PositionScale scale{-65536.0, 1000};
        constexpr std::int32_t LatchCounts2Mm = -130072; // exact +2.0 mm
        Cia402ProbeVerifyResult ver{};

        if (verify_probe_latch_capture(LatchCounts2Mm, 2.004, scale, 1, 0.01, 1, ver) !=
                rt::ErrorCode::ok ||
            !ver.within_tolerance || ver.out_of_tolerance ||
            std::fabs(ver.hw_latch_position - 2.0) > 1e-12 ||
            std::fabs(ver.abs_position_diff - 0.004) > 1e-12 || ver.abs_tick_delta != 1)
        {
            return fail("verify_probe_latch_capture within tolerance");
        }

        if (verify_probe_latch_capture(LatchCounts2Mm, 2.025, scale, 1, 0.01, 1, ver) !=
                rt::ErrorCode::ok ||
            ver.within_tolerance || !ver.out_of_tolerance)
        {
            return fail("verify_probe_latch_capture position out of tolerance");
        }

        if (verify_probe_latch_capture(LatchCounts2Mm, 2.001, scale, 2, 0.01, 1, ver) !=
                rt::ErrorCode::ok ||
            ver.within_tolerance || !ver.out_of_tolerance)
        {
            return fail("verify_probe_latch_capture tick delta out of tolerance");
        }

        const double nan = std::numeric_limits<double>::quiet_NaN();
        const double inf = std::numeric_limits<double>::infinity();
        if (verify_probe_latch_capture(LatchCounts2Mm, nan, scale, 0, 0.01, 1, ver) !=
                rt::ErrorCode::invalid_argument ||
            verify_probe_latch_capture(LatchCounts2Mm, inf, scale, 0, 0.01, 1, ver) !=
                rt::ErrorCode::invalid_argument ||
            verify_probe_latch_capture(LatchCounts2Mm, 2.0, {0.0, 0}, 0, 0.01, 1, ver) !=
                rt::ErrorCode::invalid_argument ||
            verify_probe_latch_capture(LatchCounts2Mm, 2.0, scale, -1, 0.01, 1, ver) !=
                rt::ErrorCode::invalid_argument ||
            verify_probe_latch_capture(LatchCounts2Mm, 2.0, scale, 0, -0.001, 1, ver) !=
                rt::ErrorCode::invalid_argument ||
            verify_probe_latch_capture(LatchCounts2Mm, 2.0, scale, 0, nan, 1, ver) !=
                rt::ErrorCode::invalid_argument ||
            verify_probe_latch_capture(LatchCounts2Mm, 2.0, scale, 0, 0.01, -1, ver) !=
                rt::ErrorCode::invalid_argument)
        {
            return fail("verify_probe_latch_capture invalid argument rejections");
        }
    }
    return 0;
}

struct F2MinimalExchangeCtx
{
    test::VirtualCia402Slave slave{};
    std::uint64_t next_seq = 1U;
    bool freeze_state = false;

    static rt::ErrorCode exchange_cb(void *ctx, const std::uint8_t *rx_bytes, std::uint8_t rx_len,
                                     std::uint8_t *tx_out, std::uint8_t &tx_len_out,
                                     std::uint16_t &wkc_out, Cia402ExchangeMeta &meta_out) noexcept
    {
        auto *self = static_cast<F2MinimalExchangeCtx *>(ctx);
        if (self == nullptr || tx_out == nullptr)
        {
            return rt::ErrorCode::invalid_argument;
        }
        if (rx_bytes != nullptr && rx_len == 6U && !self->freeze_state)
        {
            test::VirtualCia402Slave::Pdo rx{};
            std::memcpy(rx.data(), rx_bytes, 6U);
            self->slave.receive(rx);
        }
        const auto tx = self->slave.transmit();
        std::memcpy(tx_out, tx.data(), 6U);
        tx_len_out = 6U;
        wkc_out = 1U;
        meta_out.has_sequence = true;
        meta_out.sequence = self->next_seq++;
        meta_out.stationary = true;
        return rt::ErrorCode::ok;
    }
};

int check_f2_minimal_ladder_timeout_and_probe_edges()
{
    // 1. F2 6/6-byte minimal verified_sdo profile runs full ladder & motion, plus stalled-ladder
    // handshake_fault timeout when slave ignores power-up controlwords.
    const auto f2 = make_f2_minimal_profile();
    Cia402StaticPdoMapper f2_mapper;
    if (f2_mapper.admit(f2, make_matching_readback(f2)) != rt::ErrorCode::ok)
    {
        return fail("admit F2 minimal mapper");
    }

    {
        F2MinimalExchangeCtx f2_ctx{};
        f2_ctx.slave.power.initialize();

        Cia402FieldbusBridge f2_bridge;
        Cia402FieldbusBridgeConfig cfg{};
        cfg.mapper = &f2_mapper;
        cfg.profile = &f2;
        cfg.coordinator.scale = f2.scale;
        cfg.coordinator.guard.max_position_step = 10.0;
        cfg.coordinator.guard.max_consecutive_rejects = 2U;
        cfg.coordinator.confirm_timeout_cycles = 2U;
        cfg.exchange_fn = &F2MinimalExchangeCtx::exchange_cb;
        cfg.exchange_ctx = &f2_ctx;
        cfg.expected_wkc = 1U;
        cfg.max_ipc_starvation_cycles = 2U;
        if (f2_bridge.configure(cfg) != rt::ErrorCode::ok)
        {
            return fail("configure F2 minimal bridge");
        }

        static axis::AxisModel f2_axis;
        f2_axis.set_power_feedback(false);
        Cia402BridgeStepResult res{};
        for (int step = 0; step < 4; ++step)
        {
            if (f2_bridge.step_direct(f2_axis, {Cia402BridgeRequest::enable}, res) !=
                rt::ErrorCode::ok)
            {
                return fail("F2 minimal ladder step");
            }
        }
        if (res.trace.outcome != Cia402StepOutcome::aligned || !f2_axis.powered() ||
            res.touch_probe.mapped_status)
        {
            return fail("F2 minimal alignment");
        }
        if (f2_bridge.step_direct(f2_axis, {Cia402BridgeRequest::enable, true, 3.5}, res) !=
                rt::ErrorCode::ok ||
            res.target_counts != 14 || res.trace.rx_length != 6U)
        {
            return fail("F2 minimal motion target encoding");
        }
    }

    // Stalled ladder must trip handshake_fault in bounded cycles (3 + 4 * confirm_timeout_cycles).
    {
        F2MinimalExchangeCtx stuck_ctx{};
        stuck_ctx.slave.power.initialize();
        stuck_ctx.freeze_state = true;

        Cia402FieldbusBridge stuck_bridge;
        Cia402FieldbusBridgeConfig cfg{};
        cfg.mapper = &f2_mapper;
        cfg.profile = &f2;
        cfg.coordinator.scale = f2.scale;
        cfg.coordinator.guard.max_position_step = 10.0;
        cfg.coordinator.guard.max_consecutive_rejects = 2U;
        cfg.coordinator.confirm_timeout_cycles = 2U;
        cfg.exchange_fn = &F2MinimalExchangeCtx::exchange_cb;
        cfg.exchange_ctx = &stuck_ctx;
        cfg.expected_wkc = 1U;
        cfg.max_ipc_starvation_cycles = 2U;
        if (stuck_bridge.configure(cfg) != rt::ErrorCode::ok)
        {
            return fail("configure stuck ladder bridge");
        }

        static axis::AxisModel stuck_axis;
        stuck_axis.set_power_feedback(false);
        Cia402BridgeStepResult res{};
        bool saw_handshake_fault = false;
        for (int step = 0; step < 16; ++step)
        {
            if (stuck_bridge.step_direct(stuck_axis, {Cia402BridgeRequest::enable}, res) !=
                rt::ErrorCode::ok)
            {
                return fail("stuck ladder step");
            }
            if (res.trace.outcome == Cia402StepOutcome::handshake_fault)
            {
                saw_handshake_fault = true;
                break;
            }
        }
        if (!saw_handshake_fault || !stuck_bridge.coordinator().latched())
        {
            return fail("stalled CiA 402 ladder must trip handshake_fault");
        }
    }

    // 2. Stateful touch-probe rising-edge detection across cycles + invalid IPC owner rejection.
    {
        const auto sv660 = make_sv660n_1702_1b02_profile();
        Cia402StaticPdoMapper sv_mapper;
        if (sv_mapper.admit(sv660, make_matching_readback(sv660)) != rt::ErrorCode::ok)
        {
            return fail("admit SV660N mapper for probe edge check");
        }
        VirtualSv660nSlave slave{};
        slave.initialize(1000);
        slave.probe_status_60b9 = Cia402Probe1EnabledBit;
        slave.probe_latch_pos_60ba = -64536;

        Cia402FieldbusBridge bridge;
        Cia402FieldbusBridgeConfig cfg{};
        cfg.mapper = &sv_mapper;
        cfg.profile = &sv660;
        cfg.coordinator.scale = sv660.scale;
        cfg.coordinator.guard.max_position_step = 4.0;
        cfg.coordinator.guard.max_consecutive_rejects = 2U;
        cfg.coordinator.confirm_timeout_cycles = 2U;
        cfg.exchange_fn = &VirtualSv660nSlave::exchange_cb;
        cfg.exchange_ctx = &slave;
        cfg.expected_wkc = 2U;
        cfg.max_ipc_starvation_cycles = 2U;
        if (bridge.configure(cfg) != rt::ErrorCode::ok)
        {
            return fail("configure bridge for probe edge check");
        }

        static axis::AxisModel ax;
        ax.set_power_feedback(false);
        Cia402BridgeStepResult r1{};
        Cia402BridgeStepResult r2{};
        Cia402BridgeStepResult r3{};
        if (bridge.step_direct(ax, {Cia402BridgeRequest::none}, r1) != rt::ErrorCode::ok ||
            r1.probe_pos_rising_edge || r1.touch_probe.pos_edge_latched)
        {
            return fail("probe cycle 1 unlatched");
        }
        slave.probe_status_60b9 =
            static_cast<std::uint16_t>(Cia402Probe1EnabledBit | Cia402Probe1PosStoredBit);
        if (bridge.step_direct(ax, {Cia402BridgeRequest::none}, r2) != rt::ErrorCode::ok ||
            !r2.probe_pos_rising_edge || !r2.touch_probe.pos_edge_latched ||
            r2.touch_probe.pos_latch_60ba != -64536)
        {
            return fail("probe cycle 2 rising edge must fire once");
        }
        if (bridge.step_direct(ax, {Cia402BridgeRequest::none}, r3) != rt::ErrorCode::ok ||
            r3.probe_pos_rising_edge || !r3.touch_probe.pos_edge_latched)
        {
            return fail("probe cycle 3 held high must not re-fire rising edge");
        }

        static adapters::ipc::ServoIpcRegion<8> region{};
        const Cia402IpcOwners claimed{};
        Cia402IpcOwners wrong = claimed;
        wrong.feedback_writer = 0x9999ULL;
        if (!region.initialize(1U, 1000000ULL, 1ULL) ||
            !Cia402FieldbusBridge::claim_ipc_bus_owners(region, claimed) ||
            !Cia402FieldbusBridge::claim_ipc_executor_owners(region, claimed) ||
            !region.transition(adapters::ipc::TransportState::priming,
                               adapters::ipc::TransportState::running))
        {
            return fail("init region for wrong owner test");
        }
        if (bridge.bus_publish_feedback_to_ipc(region, wrong) !=
            rt::ErrorCode::precondition_failed)
        {
            return fail("wrong IPC feedback_writer owner must return precondition_failed");
        }
    }
    return 0;
}

int check_powered_idle_direct_vs_ipc_parity()
{
    // SPEC-1 / P1.1: powered idle (cmd.has_target == false) after move (+1.25 -> +2.00 mm)
    // must output outcome=idle and hold 0x607A = -130072 (+2.00 mm) identically in Direct & X5 IPC.
    const auto sv660 = make_sv660n_1702_1b02_profile();
    Cia402StaticPdoMapper mapper;
    if (mapper.admit(sv660, make_matching_readback(sv660)) != rt::ErrorCode::ok)
    {
        return fail("SPEC-1 admit SV660N mapper");
    }

    constexpr std::int32_t Counts125 = -80920;  // +1.25 mm
    constexpr std::int32_t Counts200 = -130072; // +2.00 mm
    VirtualSv660nSlave d_slave{};
    VirtualSv660nSlave i_slave{};
    d_slave.initialize(Counts125);
    i_slave.initialize(Counts125);

    Cia402FieldbusBridge d_bridge;
    Cia402FieldbusBridge i_bridge;
    Cia402FieldbusBridgeConfig dcfg{};
    dcfg.mapper = &mapper;
    dcfg.profile = &sv660;
    dcfg.coordinator.scale = sv660.scale;
    dcfg.coordinator.guard.max_position_step = 4.0;
    dcfg.coordinator.guard.max_consecutive_rejects = 2U;
    dcfg.coordinator.confirm_timeout_cycles = 2U;
    dcfg.exchange_fn = &VirtualSv660nSlave::exchange_cb;
    dcfg.exchange_ctx = &d_slave;
    dcfg.expected_wkc = 2U;
    dcfg.max_ipc_starvation_cycles = 3U;
    auto icfg = dcfg;
    icfg.exchange_ctx = &i_slave;

    static adapters::ipc::ServoIpcRegion<8> region{};
    const Cia402IpcOwners owners{};
    if (d_bridge.configure(dcfg) != rt::ErrorCode::ok ||
        i_bridge.configure(icfg) != rt::ErrorCode::ok ||
        !region.initialize(1U, 1000000ULL, 101ULL) ||
        !Cia402FieldbusBridge::claim_ipc_bus_owners(region, owners) ||
        !Cia402FieldbusBridge::claim_ipc_executor_owners(region, owners) ||
        !region.transition(adapters::ipc::TransportState::priming,
                           adapters::ipc::TransportState::running))
    {
        return fail("SPEC-1 configure bridges and IPC");
    }

    static axis::AxisModel d_axis;
    static axis::AxisModel i_exec_axis;
    static axis::AxisModel i_bus_axis;
    d_axis.set_power_feedback(false);
    i_exec_axis.set_power_feedback(false);
    i_bus_axis.set_power_feedback(false);

    std::array<Cia402ProcessTraceRecord, 7U> d_traces{};
    std::array<Cia402ProcessTraceRecord, 7U> i_traces{};
    for (std::size_t k = 0U; k < 7U; ++k)
    {
        Cia402BridgeCommand cmd{};
        cmd.request = Cia402BridgeRequest::enable;
        if (k == 4U)
        {
            cmd.has_target = true;
            cmd.target_position = 2.00;
        }
        // k == 5, 6: powered idle (has_target = false, motion_due = false)
        Cia402BridgeStepResult dres{};
        Cia402BridgeStepResult ires{};
        if (d_bridge.step_direct(d_axis, cmd, dres) != rt::ErrorCode::ok ||
            i_bridge.step_ipc_lockstep(region, i_exec_axis, i_bus_axis, cmd, ires, owners) !=
                rt::ErrorCode::ok)
        {
            return fail("SPEC-1 step");
        }
        d_traces[k] = dres.trace;
        i_traces[k] = ires.trace;
    }

    if (d_traces[5].outcome != Cia402StepOutcome::idle ||
        i_traces[5].outcome != Cia402StepOutcome::idle ||
        read_pdo_le_i32(d_traces[5].rx_bytes, 19U, 2U).value() != Counts200 ||
        read_pdo_le_i32(i_traces[5].rx_bytes, 19U, 2U).value() != Counts200 ||
        !compare_pdo_traces(d_traces.data(), d_traces.size(), i_traces.data(), i_traces.size())
             .matched)
    {
        return fail("SPEC-1 powered idle diverged or snapped back 0x607A");
    }
    return 0;
}

int check_ipc_executor_guard_fault_and_reset_parity()
{
    // SPEC-2 / P1.2b, P1.3a, P1.4a, P1.4b, P1.5a, P1.5b, P1.6, non-stationary enable.
    const auto sv660 = make_sv660n_1702_1b02_profile();
    Cia402StaticPdoMapper mapper;
    if (mapper.admit(sv660, make_matching_readback(sv660)) != rt::ErrorCode::ok)
    {
        return fail("SPEC-2 admit SV660N mapper");
    }

    constexpr std::int32_t Counts125 = -80920; // +1.25 mm
    auto make_ipc_setup = [&](VirtualSv660nSlave &slave, Cia402FieldbusBridge &bridge,
                              adapters::ipc::ServoIpcRegion<8> &region, axis::AxisModel &exec_ax,
                              axis::AxisModel &bus_ax, std::uint64_t gen) -> bool {
        slave.initialize(Counts125);
        Cia402FieldbusBridgeConfig cfg{};
        cfg.mapper = &mapper;
        cfg.profile = &sv660;
        cfg.coordinator.scale = sv660.scale;
        cfg.coordinator.guard.max_position_step = 2.0;
        cfg.coordinator.guard.max_consecutive_rejects = 2U;
        cfg.coordinator.confirm_timeout_cycles = 2U;
        cfg.exchange_fn = &VirtualSv660nSlave::exchange_cb;
        cfg.exchange_ctx = &slave;
        cfg.expected_wkc = 2U;
        cfg.max_ipc_starvation_cycles = 3U;
        exec_ax.set_power_feedback(false);
        bus_ax.set_power_feedback(false);
        const Cia402IpcOwners owners{};
        return bridge.configure(cfg) == rt::ErrorCode::ok && region.initialize(1U, 1000000ULL, gen) &&
               Cia402FieldbusBridge::claim_ipc_bus_owners(region, owners) &&
               Cia402FieldbusBridge::claim_ipc_executor_owners(region, owners) &&
               region.transition(adapters::ipc::TransportState::priming,
                                 adapters::ipc::TransportState::running);
    };

    const Cia402IpcOwners owners{};
    static adapters::ipc::ServoIpcRegion<8> region{};

    // 1. P1.3a + P1.4a + P1.4b: single-tick glitch does not pollute executor_axis;
    //    2nd consecutive glitch trips executor_axis + clears active/buffered queue on the same tick;
    //    fault_reset + 4x enable cleanly recovers executor_axis (never wedged in ErrorStop).
    {
        static axis::AxisModel exec_ax;
        static axis::AxisModel bus_ax;
        VirtualSv660nSlave slave{};
        Cia402FieldbusBridge bridge;
        if (!make_ipc_setup(slave, bridge, region, exec_ax, bus_ax, 201ULL))
        {
            return fail("SPEC-2 setup 1");
        }
        Cia402BridgeStepResult res{};
        for (int k = 0; k < 4; ++k)
        {
            if (bridge.step_ipc_lockstep(region, exec_ax, bus_ax, {Cia402BridgeRequest::enable},
                                         res, owners) != rt::ErrorCode::ok)
            {
                return fail("SPEC-2 enable 1");
            }
        }
        if (!exec_ax.powered() || !bus_ax.powered() ||
            std::fabs(exec_ax.snapshot().actual_position - 1.25) > 1e-12)
        {
            return fail("SPEC-2 initial align 1");
        }

        // Queue active + buffered motion on executor_axis.
        axis::AxisCommand c1{};
        c1.kind = axis::CommandKind::move_absolute;
        c1.value = 5.0;
        axis::AxisCommand c2 = c1;
        c2.value = 8.0;
        c2.buffer_mode = axis::BufferMode::buffered;
        const auto id1 = exec_ax.submit(c1);
        const auto id2 = exec_ax.submit(c2);
        if (!id1 || !id2 || !exec_ax.has_standalone_motion())
        {
            return fail("SPEC-2 submit active/buffered on executor_axis");
        }

        // Tick 1 glitch (+10 mm spike -> rejected_held): executor_axis actual stays 1.25!
        slave.inject_glitch = true;
        slave.glitch_counts = 1000 - (10 * 65536); // +10.0 mm
        if (bridge.step_ipc_lockstep(region, exec_ax, bus_ax, {Cia402BridgeRequest::enable}, res,
                                     owners) != rt::ErrorCode::ok ||
            res.trace.outcome != Cia402StepOutcome::held || !exec_ax.powered() ||
            std::fabs(exec_ax.snapshot().actual_position - 1.25) > 1e-12)
        {
            return fail("SPEC-2 P1.3a single-tick glitch polluted executor_axis");
        }

        // Tick 2 consecutive glitch (K=2 -> rejected_fault): executor_axis must enter ErrorStop
        // and retire active + buffered queue on the exact trip tick!
        if (bridge.step_ipc_lockstep(region, exec_ax, bus_ax, {Cia402BridgeRequest::enable}, res,
                                     owners) != rt::ErrorCode::ok ||
            res.trace.outcome != Cia402StepOutcome::rejected_fault ||
            bus_ax.status() != axis::AxisStatus::errorstop ||
            exec_ax.status() != axis::AxisStatus::errorstop || exec_ax.powered() ||
            exec_ax.has_standalone_motion() ||
            exec_ax.command_error(id1.value()) != rt::ErrorCode::precondition_failed ||
            exec_ax.command_error(id2.value()) != rt::ErrorCode::precondition_failed)
        {
            return fail("SPEC-2 P1.4a K=2 trip did not fault executor_axis or clear queue");
        }

        // Immediate fault_reset + 4x enable must cleanly recover both bus_ax and exec_ax.
        slave.inject_glitch = false;
        if (bridge.step_ipc_lockstep(region, exec_ax, bus_ax, {Cia402BridgeRequest::fault_reset},
                                     res, owners) != rt::ErrorCode::ok ||
            res.trace.outcome != Cia402StepOutcome::reset_complete ||
            bus_ax.status() != axis::AxisStatus::disabled ||
            exec_ax.status() != axis::AxisStatus::disabled)
        {
            return fail("SPEC-2 P1.4b fault_reset wedged executor_axis");
        }
        for (int k = 0; k < 4; ++k)
        {
            if (bridge.step_ipc_lockstep(region, exec_ax, bus_ax, {Cia402BridgeRequest::enable},
                                         res, owners) != rt::ErrorCode::ok)
            {
                return fail("SPEC-2 P1.4b re-enable step");
            }
        }
        if (res.trace.outcome != Cia402StepOutcome::aligned || !bus_ax.powered() ||
            !exec_ax.powered() || exec_ax.status() != axis::AxisStatus::standstill)
        {
            return fail("SPEC-2 P1.4b executor_axis failed to re-enable after fault_reset");
        }
    }

    // 2. P1.5a + P1.5b: fault_reset while drive is still in Fault (0x0008) must hold ErrorStop
    //    on executor_axis until 0x0080 transitions slave to switch_on_disabled.
    {
        static axis::AxisModel exec_ax;
        static axis::AxisModel bus_ax;
        VirtualSv660nSlave slave{};
        Cia402FieldbusBridge bridge;
        if (!make_ipc_setup(slave, bridge, region, exec_ax, bus_ax, 202ULL))
        {
            return fail("SPEC-2 setup 2");
        }
        Cia402BridgeStepResult res{};
        for (int k = 0; k < 4; ++k)
        {
            (void)bridge.step_ipc_lockstep(region, exec_ax, bus_ax, {Cia402BridgeRequest::enable},
                                           res, owners);
        }
        slave.core.power.fault_event();
        slave.core.power.fault_reaction_complete();
        if (bridge.step_ipc_lockstep(region, exec_ax, bus_ax, {Cia402BridgeRequest::enable}, res,
                                     owners) != rt::ErrorCode::ok ||
            exec_ax.status() != axis::AxisStatus::errorstop ||
            bus_ax.status() != axis::AxisStatus::errorstop)
        {
            return fail("SPEC-2 P1.5 drive fault did not enter ErrorStop");
        }

        // Cycle A: fault_reset while slave is STILL in Fault (0x0008) -> emits 0x0080,
        // BOTH bus_ax and exec_ax MUST remain in ErrorStop!
        if (bridge.step_ipc_lockstep(region, exec_ax, bus_ax, {Cia402BridgeRequest::fault_reset},
                                     res, owners) != rt::ErrorCode::ok ||
            res.controlword != Cia402CwFaultReset ||
            bus_ax.status() != axis::AxisStatus::errorstop ||
            exec_ax.status() != axis::AxisStatus::errorstop)
        {
            return fail("SPEC-2 P1.5a executor_axis prematurely exited ErrorStop while in Fault");
        }

        // Cycle B: slave applied 0x0080 -> switch_on_disabled -> both reset to disabled!
        if (bridge.step_ipc_lockstep(region, exec_ax, bus_ax, {Cia402BridgeRequest::fault_reset},
                                     res, owners) != rt::ErrorCode::ok ||
            res.trace.outcome != Cia402StepOutcome::reset_complete ||
            bus_ax.status() != axis::AxisStatus::disabled ||
            exec_ax.status() != axis::AxisStatus::disabled)
        {
            return fail("SPEC-2 P1.5b reset completion after 0x0080");
        }
    }

    // 3. P1.6: frozen sample_seq while powered must immediately fault executor_axis & clear queue.
    {
        static axis::AxisModel exec_ax;
        static axis::AxisModel bus_ax;
        VirtualSv660nSlave slave{};
        Cia402FieldbusBridge bridge;
        if (!make_ipc_setup(slave, bridge, region, exec_ax, bus_ax, 203ULL))
        {
            return fail("SPEC-2 setup 3");
        }
        Cia402BridgeStepResult res{};
        for (int k = 0; k < 4; ++k)
        {
            (void)bridge.step_ipc_lockstep(region, exec_ax, bus_ax, {Cia402BridgeRequest::enable},
                                           res, owners);
        }
        axis::AxisCommand c1{};
        c1.kind = axis::CommandKind::move_absolute;
        c1.value = 5.0;
        const auto id1 = exec_ax.submit(c1);
        if (!id1 || !exec_ax.has_standalone_motion())
        {
            return fail("SPEC-2 P1.6 submit");
        }

        slave.freeze_sequence = true;
        // First frozen call repeats next_sequence; decrement by 1 to duplicate last seen seq!
        --slave.next_sequence;
        if (bridge.step_ipc_lockstep(region, exec_ax, bus_ax, {Cia402BridgeRequest::enable}, res,
                                     owners) != rt::ErrorCode::ok ||
            res.trace.outcome != Cia402StepOutcome::stale_fault ||
            bus_ax.status() != axis::AxisStatus::errorstop ||
            exec_ax.status() != axis::AxisStatus::errorstop || exec_ax.powered() ||
            exec_ax.has_standalone_motion())
        {
            return fail("SPEC-2 P1.6 stale sample_seq did not fault executor_axis");
        }
    }

    // 4. P1.2b + non-stationary enable: latched coordinator or !stationary must prevent
    //    executor_axis from powering on.
    {
        static axis::AxisModel exec_ax;
        static axis::AxisModel bus_ax;
        VirtualSv660nSlave slave{};
        Cia402FieldbusBridge bridge;
        if (!make_ipc_setup(slave, bridge, region, exec_ax, bus_ax, 204ULL))
        {
            return fail("SPEC-2 setup 4");
        }
        Cia402BridgeStepResult res{};
        // Climb ladder to switched_on (cycles 0..2), then drop WKC right on cycle 3 when
        // slave would enter operation_enabled (and WKC=0 skips applying 0x0000).
        for (int k = 0; k < 3; ++k)
        {
            (void)bridge.step_ipc_lockstep(region, exec_ax, bus_ax, {Cia402BridgeRequest::enable},
                                           res, owners);
        }
        // Advance slave into operation_enabled manually, then drop WKC on cycle 3.
        slave.core.power.command(adapters::Cia402Command::enable_operation);
        slave.next_wkc = 0U;
        if (bridge.step_ipc_lockstep(region, exec_ax, bus_ax, {Cia402BridgeRequest::enable}, res,
                                     owners) != rt::ErrorCode::ok ||
            res.trace.outcome != Cia402StepOutcome::transport_fault ||
            !bridge.coordinator().latched() || exec_ax.powered() || bus_ax.powered())
        {
            return fail("SPEC-2 P1.2b WKC drop at op_enabled");
        }
        // WKC recovers while slave is STILL operation_enabled (0x0000 lost), coordinator latched!
        slave.next_wkc = 2U;
        if (bridge.step_ipc_lockstep(region, exec_ax, bus_ax, {Cia402BridgeRequest::enable}, res,
                                     owners) != rt::ErrorCode::ok ||
            res.trace.outcome != Cia402StepOutcome::latched_fault || exec_ax.powered() ||
            bus_ax.powered())
        {
            return fail("SPEC-2 P1.2b executor_axis powered on while coordinator latched");
        }
    }

    // 5. Non-stationary at operation_enabled: executor_axis must stay disabled alongside bus_axis.
    {
        static axis::AxisModel exec_ax;
        static axis::AxisModel bus_ax;
        VirtualSv660nSlave slave{};
        Cia402FieldbusBridge bridge;
        if (!make_ipc_setup(slave, bridge, region, exec_ax, bus_ax, 205ULL))
        {
            return fail("SPEC-2 setup 5");
        }
        slave.override_stationary = true;
        slave.override_stationary_value = false;
        Cia402BridgeStepResult res{};
        for (int k = 0; k < 4; ++k)
        {
            if (bridge.step_ipc_lockstep(region, exec_ax, bus_ax, {Cia402BridgeRequest::enable},
                                         res, owners) != rt::ErrorCode::ok)
            {
                return fail("SPEC-2 non-stationary step");
            }
        }
        if (bus_ax.powered() || exec_ax.powered())
        {
            return fail("SPEC-2 non-stationary enable must not power on executor_axis");
        }
    }
    return 0;
}

int check_probe_cycle0_baseline_and_wkc0_gating()
{
    // SPEC-4 & probe #5 (P2.3a, P2.3c):
    // 1. Cycle 0 with 0x60B9 bit 1 already 1 must NOT fire probe_pos_rising_edge.
    // 2. WKC=0 corrupted frame with 0x60B9 latch bits must NOT leak into out.touch_probe.
    const auto sv660 = make_sv660n_1702_1b02_profile();
    Cia402StaticPdoMapper mapper;
    if (mapper.admit(sv660, make_matching_readback(sv660)) != rt::ErrorCode::ok)
    {
        return fail("SPEC-4 admit SV660N mapper");
    }

    VirtualSv660nSlave slave{};
    slave.initialize(1000);
    slave.probe_status_60b9 =
        static_cast<std::uint16_t>(Cia402Probe1EnabledBit | Cia402Probe1PosStoredBit);
    slave.probe_latch_pos_60ba = -64536;

    Cia402FieldbusBridge bridge;
    Cia402FieldbusBridgeConfig cfg{};
    cfg.mapper = &mapper;
    cfg.profile = &sv660;
    cfg.coordinator.scale = sv660.scale;
    cfg.coordinator.guard.max_position_step = 4.0;
    cfg.coordinator.guard.max_consecutive_rejects = 2U;
    cfg.coordinator.confirm_timeout_cycles = 2U;
    cfg.exchange_fn = &VirtualSv660nSlave::exchange_cb;
    cfg.exchange_ctx = &slave;
    cfg.expected_wkc = 2U;
    cfg.max_ipc_starvation_cycles = 2U;
    if (bridge.configure(cfg) != rt::ErrorCode::ok)
    {
        return fail("SPEC-4 configure");
    }

    static axis::AxisModel ax;
    ax.set_power_feedback(false);

    // Cycle 0: pre-existing latch bit = 1 establishes baseline, NO rising edge!
    Cia402BridgeStepResult r0{};
    if (bridge.step_direct(ax, {Cia402BridgeRequest::none}, r0) != rt::ErrorCode::ok ||
        r0.probe_pos_rising_edge || !r0.touch_probe.pos_edge_latched)
    {
        return fail("SPEC-4 P2.3a Cycle 0 pre-existing latch must not fire rising edge");
    }

    // Cycle 1: still held high -> still no rising edge.
    Cia402BridgeStepResult r1{};
    if (bridge.step_direct(ax, {Cia402BridgeRequest::none}, r1) != rt::ErrorCode::ok ||
        r1.probe_pos_rising_edge)
    {
        return fail("SPEC-4 P2.3a held high must not fire rising edge");
    }

    // Cycle 2: cleared to 0, then Cycle 3: 0 -> 1 fires rising edge once!
    slave.probe_status_60b9 = Cia402Probe1EnabledBit;
    Cia402BridgeStepResult r2{};
    if (bridge.step_direct(ax, {Cia402BridgeRequest::none}, r2) != rt::ErrorCode::ok ||
        r2.probe_pos_rising_edge || r2.touch_probe.pos_edge_latched)
    {
        return fail("SPEC-4 clear latch");
    }
    slave.probe_status_60b9 =
        static_cast<std::uint16_t>(Cia402Probe1EnabledBit | Cia402Probe1PosStoredBit);
    Cia402BridgeStepResult r3{};
    if (bridge.step_direct(ax, {Cia402BridgeRequest::none}, r3) != rt::ErrorCode::ok ||
        !r3.probe_pos_rising_edge || !r3.touch_probe.pos_edge_latched)
    {
        return fail("SPEC-4 re-armed 0->1 transition must fire rising edge");
    }

    // P2.3c: WKC=0 corrupted frame must not leak touch_probe fields into out.touch_probe.
    slave.next_wkc = 0U;
    slave.probe_status_60b9 =
        static_cast<std::uint16_t>(Cia402Probe1EnabledBit | Cia402Probe1PosStoredBit);
    slave.probe_latch_pos_60ba = 777777;
    Cia402BridgeStepResult r_wkc0{};
    if (bridge.step_direct(ax, {Cia402BridgeRequest::none}, r_wkc0) != rt::ErrorCode::ok ||
        r_wkc0.touch_probe.mapped_status || r_wkc0.touch_probe.pos_edge_latched ||
        r_wkc0.touch_probe.pos_latch_60ba != 0 || r_wkc0.probe_pos_rising_edge)
    {
        return fail("SPEC-4 P2.3c WKC=0 leaked unverified touch_probe latch");
    }
    return 0;
}

int check_wkc_disable_stale_ladder_and_starvation_boundaries()
{
    // SPEC-5 & probe #3/#4 & SPEC-3 bridge-level checks.
    const auto sv660 = make_sv660n_1702_1b02_profile();
    Cia402StaticPdoMapper mapper;
    if (mapper.admit(sv660, make_matching_readback(sv660)) != rt::ErrorCode::ok)
    {
        return fail("SPEC-5 admit SV660N mapper");
    }
    constexpr std::int32_t Counts125 = -80920; // +1.25 mm

    // 1. Same-cycle disable + WKC drop on powered axis -> ErrorStop + retired queue!
    {
        VirtualSv660nSlave slave{};
        slave.initialize(Counts125);
        Cia402FieldbusBridge bridge;
        Cia402FieldbusBridgeConfig cfg{};
        cfg.mapper = &mapper;
        cfg.profile = &sv660;
        cfg.coordinator.scale = sv660.scale;
        cfg.coordinator.guard.max_position_step = 4.0;
        cfg.coordinator.guard.max_consecutive_rejects = 2U;
        cfg.coordinator.confirm_timeout_cycles = 2U;
        cfg.exchange_fn = &VirtualSv660nSlave::exchange_cb;
        cfg.exchange_ctx = &slave;
        cfg.expected_wkc = 2U;
        cfg.max_ipc_starvation_cycles = 3U;
        if (bridge.configure(cfg) != rt::ErrorCode::ok)
        {
            return fail("SPEC-5.1 configure");
        }
        static axis::AxisModel ax;
        ax.set_power_feedback(false);
        Cia402BridgeStepResult res{};
        for (int k = 0; k < 4; ++k)
        {
            (void)bridge.step_direct(ax, {Cia402BridgeRequest::enable}, res);
        }
        axis::AxisCommand c1{};
        c1.kind = axis::CommandKind::move_absolute;
        c1.value = 5.0;
        const auto id1 = ax.submit(c1);
        if (!id1 || !ax.powered())
        {
            return fail("SPEC-5.1 prep");
        }
        slave.next_wkc = 0U;
        if (bridge.step_direct(ax, {Cia402BridgeRequest::disable}, res) != rt::ErrorCode::ok ||
            res.trace.outcome != Cia402StepOutcome::transport_fault ||
            ax.status() != axis::AxisStatus::errorstop || ax.has_standalone_motion() ||
            ax.command_error(id1.value()) != rt::ErrorCode::precondition_failed ||
            res.controlword != Cia402CwDisableVoltage)
        {
            return fail("SPEC-5.1 disable + WKC drop must enter ErrorStop and retire queue");
        }
    }

    // 2. probe #3: enabling ladder with frozen sample_seq must trip stale_fault and emit 0x0000
    //    (must NEVER emit 0x0007 or 0x000F on stale sample!).
    {
        VirtualSv660nSlave slave{};
        slave.initialize(Counts125);
        Cia402FieldbusBridge bridge;
        Cia402FieldbusBridgeConfig cfg{};
        cfg.mapper = &mapper;
        cfg.profile = &sv660;
        cfg.coordinator.scale = sv660.scale;
        cfg.coordinator.guard.max_position_step = 4.0;
        cfg.coordinator.guard.max_consecutive_rejects = 2U;
        cfg.coordinator.confirm_timeout_cycles = 2U;
        cfg.exchange_fn = &VirtualSv660nSlave::exchange_cb;
        cfg.exchange_ctx = &slave;
        cfg.expected_wkc = 2U;
        cfg.max_ipc_starvation_cycles = 3U;
        if (bridge.configure(cfg) != rt::ErrorCode::ok)
        {
            return fail("SPEC-5.2 configure");
        }
        static axis::AxisModel ax;
        ax.set_power_feedback(false);
        Cia402BridgeStepResult res{};
        // Cycle 0 fresh: switch_on_disabled -> 0x0006 Shutdown
        if (bridge.step_direct(ax, {Cia402BridgeRequest::enable}, res) != rt::ErrorCode::ok ||
            res.controlword != Cia402CwShutdown)
        {
            return fail("SPEC-5.2 cycle 0 shutdown");
        }
        // Cycle 1 frozen sequence: slave is ready_to_switch_on, MUST trip stale_fault & emit 0x0000!
        slave.freeze_sequence = true;
        --slave.next_sequence;
        if (bridge.step_direct(ax, {Cia402BridgeRequest::enable}, res) != rt::ErrorCode::ok ||
            res.trace.outcome != Cia402StepOutcome::stale_fault ||
            res.controlword != Cia402CwDisableVoltage || !bridge.coordinator().latched() ||
            ax.powered())
        {
            return fail("SPEC-5.2 enabling ladder bypassed stale sample_seq");
        }
    }

    // 3. probe #4 (enabling x ipc_starve): hitting max_ipc_starvation_cycles right when
    //    drive reaches operation_enabled must NOT report aligned/ok alongside 0x0002 QuickStop.
    {
        VirtualSv660nSlave slave{};
        slave.initialize(Counts125);
        Cia402FieldbusBridge bridge;
        Cia402FieldbusBridgeConfig cfg{};
        cfg.mapper = &mapper;
        cfg.profile = &sv660;
        cfg.coordinator.scale = sv660.scale;
        cfg.coordinator.guard.max_position_step = 4.0;
        cfg.coordinator.guard.max_consecutive_rejects = 2U;
        cfg.coordinator.confirm_timeout_cycles = 2U;
        cfg.exchange_fn = &VirtualSv660nSlave::exchange_cb;
        cfg.exchange_ctx = &slave;
        cfg.expected_wkc = 2U;
        cfg.max_ipc_starvation_cycles = 3U;

        static adapters::ipc::ServoIpcRegion<8> region{};
        const Cia402IpcOwners owners{};
        if (bridge.configure(cfg) != rt::ErrorCode::ok ||
            !region.initialize(1U, 1000000ULL, 301ULL) ||
            !Cia402FieldbusBridge::claim_ipc_bus_owners(region, owners) ||
            !Cia402FieldbusBridge::claim_ipc_executor_owners(region, owners) ||
            !region.transition(adapters::ipc::TransportState::priming,
                               adapters::ipc::TransportState::running))
        {
            return fail("SPEC-5.3 setup");
        }
        static axis::AxisModel exec_ax;
        static axis::AxisModel bus_ax;
        exec_ax.set_power_feedback(false);
        bus_ax.set_power_feedback(false);

        Cia402BridgeStepResult res{};
        // Cycle 0 lockstep -> 0x0006
        (void)bridge.step_ipc_lockstep(region, exec_ax, bus_ax, {Cia402BridgeRequest::enable}, res,
                                       owners);
        // Cycles 1, 2, 3: executor stops pushing setpoints (starvation streak 1, 2, 3);
        // on cycle 3 slave reaches operation_enabled right at streak==3!
        for (int s = 1; s <= 3; ++s)
        {
            if (bridge.bus_publish_feedback_to_ipc(region, owners) != rt::ErrorCode::ok ||
                bridge.bus_consume_setpoint_from_ipc(region, bus_ax, Cia402BridgeRequest::enable,
                                                     res, 0U, owners) != rt::ErrorCode::ok)
            {
                return fail("SPEC-5.3 starve ladder step");
            }
        }
        if (res.controlword != Cia402CwQuickStop ||
            res.trace.outcome != Cia402StepOutcome::starved_fault ||
            res.trace.error == rt::ErrorCode::ok || bus_ax.powered() ||
            !bridge.coordinator().latched())
        {
            return fail("SPEC-5.3 enabling starvation contradiction");
        }
    }

    // 4. SPEC-5 #2: max_ipc_starvation_cycles == 1 right after a held cycle must NOT consume
    //    old staged_target_ or overwrite last_safe_target_counts_.
    //    PLUS post-starvation executor wakeup must drain FIFO to latest fault frame.
    {
        VirtualSv660nSlave slave{};
        slave.initialize(Counts125);
        Cia402FieldbusBridge bridge;
        Cia402FieldbusBridgeConfig cfg{};
        cfg.mapper = &mapper;
        cfg.profile = &sv660;
        cfg.coordinator.scale = sv660.scale;
        cfg.coordinator.guard.max_position_step = 2.0;
        cfg.coordinator.guard.max_consecutive_rejects = 2U;
        cfg.coordinator.confirm_timeout_cycles = 2U;
        cfg.exchange_fn = &VirtualSv660nSlave::exchange_cb;
        cfg.exchange_ctx = &slave;
        cfg.expected_wkc = 2U;
        cfg.max_ipc_starvation_cycles = 1U;

        static adapters::ipc::ServoIpcRegion<8> region{};
        const Cia402IpcOwners owners{};
        if (bridge.configure(cfg) != rt::ErrorCode::ok ||
            !region.initialize(1U, 1000000ULL, 302ULL) ||
            !Cia402FieldbusBridge::claim_ipc_bus_owners(region, owners) ||
            !Cia402FieldbusBridge::claim_ipc_executor_owners(region, owners) ||
            !region.transition(adapters::ipc::TransportState::priming,
                               adapters::ipc::TransportState::running))
        {
            return fail("SPEC-5.4 setup");
        }
        static axis::AxisModel exec_ax;
        static axis::AxisModel bus_ax;
        exec_ax.set_power_feedback(false);
        bus_ax.set_power_feedback(false);

        Cia402BridgeStepResult res{};
        for (int k = 0; k < 4; ++k)
        {
            (void)bridge.step_ipc_lockstep(region, exec_ax, bus_ax, {Cia402BridgeRequest::enable},
                                           res, owners);
        }
        // Glitch cycle with staged target +2.00 mm -> held (has_staged_target() == true),
        // last_safe_target_counts_ remains Counts125.
        slave.inject_glitch = true;
        slave.glitch_counts = 1000 - (10 * 65536);
        if (bridge.step_ipc_lockstep(region, exec_ax, bus_ax,
                                     {Cia402BridgeRequest::enable, true, 2.00}, res,
                                     owners) != rt::ErrorCode::ok ||
            res.trace.outcome != Cia402StepOutcome::held ||
            !bridge.coordinator().has_staged_target() ||
            bridge.last_safe_target_counts() != Counts125)
        {
            return fail("SPEC-5.4 held cycle setup");
        }

        // Next cycle: clean feedback, executor stalls (no setpoint pushed) -> streak==1 >= max(1)!
        slave.inject_glitch = false;
        if (bridge.bus_publish_feedback_to_ipc(region, owners) != rt::ErrorCode::ok ||
            bridge.bus_consume_setpoint_from_ipc(region, bus_ax, Cia402BridgeRequest::enable, res,
                                                 0U, owners) != rt::ErrorCode::ok)
        {
            return fail("SPEC-5.4 starvation cycle");
        }
        if (res.trace.outcome != Cia402StepOutcome::starved_fault ||
            res.controlword != Cia402CwQuickStop || res.target_counts != Counts125 ||
            bridge.last_safe_target_counts() != Counts125 ||
            bus_ax.status() != axis::AxisStatus::errorstop ||
            bridge.coordinator().has_staged_target())
        {
            return fail("SPEC-5.4 starvation after held consumed stale target or failed to fault");
        }

        // Bus publishes one more feedback frame after latching starvation; region.feedback now
        // holds an older frame (ready_for_power_on=true) followed by the latched frame (false).
        // When executor wakes up, it MUST drain to the latest frame and enter ErrorStop!
        if (bridge.bus_publish_feedback_to_ipc(region, owners) != rt::ErrorCode::ok ||
            Cia402FieldbusBridge::executor_step_via_ipc(
                region, exec_ax, {Cia402BridgeRequest::enable}, owners) != rt::ErrorCode::ok ||
            exec_ax.powered() || exec_ax.status() != axis::AxisStatus::errorstop)
        {
            return fail("SPEC-5.4 post-starvation executor wakeup popped stale FIFO frame");
        }
    }

    // 5. SPEC-3 bridge-level: disable after held + disabled travel > max_position_step + re-enable.
    {
        VirtualSv660nSlave slave{};
        slave.initialize(Counts125);
        Cia402FieldbusBridge bridge;
        Cia402FieldbusBridgeConfig cfg{};
        cfg.mapper = &mapper;
        cfg.profile = &sv660;
        cfg.coordinator.scale = sv660.scale;
        cfg.coordinator.guard.max_position_step = 2.0;
        cfg.coordinator.guard.max_consecutive_rejects = 2U;
        cfg.coordinator.confirm_timeout_cycles = 2U;
        cfg.exchange_fn = &VirtualSv660nSlave::exchange_cb;
        cfg.exchange_ctx = &slave;
        cfg.expected_wkc = 2U;
        cfg.max_ipc_starvation_cycles = 3U;
        if (bridge.configure(cfg) != rt::ErrorCode::ok)
        {
            return fail("SPEC-5.5 configure");
        }
        static axis::AxisModel ax;
        ax.set_power_feedback(false);
        Cia402BridgeStepResult res{};
        for (int k = 0; k < 4; ++k)
        {
            (void)bridge.step_direct(ax, {Cia402BridgeRequest::enable}, res);
        }
        slave.inject_glitch = true;
        slave.glitch_counts = 1000 - (10 * 65536);
        (void)bridge.step_direct(ax, {Cia402BridgeRequest::enable, true, 2.00}, res);
        slave.inject_glitch = false;
        // Normal disable clears staged target; slave then travels to +5.0 mm while disabled!
        if (bridge.step_direct(ax, {Cia402BridgeRequest::disable}, res) != rt::ErrorCode::ok ||
            ax.powered() || bridge.coordinator().has_staged_target())
        {
            return fail("SPEC-5.5 disable after held");
        }
        constexpr std::int32_t Counts500 = 1000 - (5 * 65536); // +5.0 mm (delta 3.75 > 2.0)
        slave.seeded_operational_position = false;
        slave.pre_enable_counts = Counts500;
        slave.core.power.command(adapters::Cia402Command::disable_voltage);
        for (int k = 0; k < 4; ++k)
        {
            if (bridge.step_direct(ax, {Cia402BridgeRequest::enable}, res) != rt::ErrorCode::ok)
            {
                return fail("SPEC-5.5 re-enable ladder");
            }
        }
        if (res.trace.outcome != Cia402StepOutcome::aligned || !ax.powered() ||
            res.target_counts != Counts500 || bridge.coordinator().has_staged_target())
        {
            return fail("SPEC-5.5 bridge re-enable after disabled travel failed");
        }
    }
    return 0;
}

int check_kb125_companion_control_channel_drain_and_telemetry()
{
    static_assert(sizeof(Cia402IpcControlFrame) == 32U,
                  "Cia402IpcControlFrame must stay 32 bytes");
    static_assert(std::is_trivially_copyable_v<Cia402IpcControlFrame>,
                  "Cia402IpcControlFrame must be trivially copyable");

    // 1. Control frame validation & control channel owner / empty / corruption checks.
    {
        Cia402IpcControlFrame valid{};
        valid.tick = 10ULL;
        valid.request = static_cast<std::uint32_t>(Cia402BridgeRequest::enable);
        valid.probe_function_60b8 = 0x0011U;
        valid.has_target = 1U;
        valid.motion_due = 0U;
        valid.flags = 0xA5U;
        if (!is_valid_ipc_control_frame(valid))
        {
            return fail("KB-125 valid Cia402IpcControlFrame rejected");
        }

        auto bad_req = valid;
        bad_req.request = static_cast<std::uint32_t>(Cia402BridgeRequest::fault_reset) + 1U;
        auto bad_target = valid;
        bad_target.has_target = 2U;
        auto bad_due = valid;
        bad_due.motion_due = 2U;
        auto bad_res0 = valid;
        bad_res0.reserved[0] = 1U;
        auto bad_res2 = valid;
        bad_res2.reserved[2] = 0xFFU;
        if (is_valid_ipc_control_frame(bad_req) || is_valid_ipc_control_frame(bad_target) ||
            is_valid_ipc_control_frame(bad_due) || is_valid_ipc_control_frame(bad_res0) ||
            is_valid_ipc_control_frame(bad_res2))
        {
            return fail("KB-125 invalid Cia402IpcControlFrame accepted");
        }

        static Cia402IpcControlChannel ch{};
        ch.reset();
        Cia402IpcControlFrame out{};
        bool has_frame = true;
        if (ch.has_executor() || ch.has_bus() || ch.claim_executor(0ULL) || ch.claim_bus(0ULL) ||
            ch.publish(0x1003ULL, valid) != rt::ErrorCode::precondition_failed ||
            ch.read_latest(0x2004ULL, out) != rt::ErrorCode::precondition_failed ||
            !ch.claim_executor(0x1003ULL) || !ch.has_executor() || ch.claim_executor(0x1003ULL) ||
            ch.claim_executor(0x1004ULL) || !ch.claim_bus(0x2004ULL) || !ch.has_bus() ||
            ch.claim_bus(0x2004ULL) || ch.claim_bus(0x2005ULL) ||
            ch.read_latest(0x2004ULL, out) != rt::ErrorCode::precondition_failed ||
            ch.poll_latest(0x2004ULL, out, has_frame) != rt::ErrorCode::ok || has_frame ||
            ch.publish(0x1003ULL, bad_req) != rt::ErrorCode::invalid_argument ||
            ch.publish(0x9999ULL, valid) != rt::ErrorCode::precondition_failed ||
            ch.publish(0x1003ULL, valid) != rt::ErrorCode::ok ||
            ch.read_latest(0x9999ULL, out) != rt::ErrorCode::precondition_failed ||
            ch.read_latest(0x2004ULL, out) != rt::ErrorCode::ok || out.tick != 10ULL ||
            out.request != static_cast<std::uint32_t>(Cia402BridgeRequest::enable) ||
            out.probe_function_60b8 != 0x0011U || out.has_target != 1U || out.motion_due != 0U ||
            out.flags != 0xA5U)
        {
            return fail("KB-125 Cia402IpcControlChannel lifecycle checks");
        }
    }

    // 2. True split-process companion control channel (enable, target + 0x60B8, fault_reset,
    //    quick_stop, disable, non-zero rx_default_bytes, 0x603F telemetry, pending_rx/meta
    //    accessors, and NO torque_direction/torque_mode borrowing) vs step_direct parity!
    auto sv660 = make_sv660n_1702_1b02_profile();
    sv660.use_rx_default_bytes = true;
    (void)write_pdo_le_u32(sv660.rx_default_bytes, 19U, 15U, 0x0055AA33U); // 0x607F limit

    Cia402StaticPdoMapper mapper;
    if (mapper.admit(sv660, make_matching_readback(sv660)) != rt::ErrorCode::ok ||
        !mapper.has_error_code_603f())
    {
        return fail("KB-125 admit SV660N mapper with rx_default_bytes");
    }

    constexpr std::int32_t InitCounts = -80920; // +1.25 mm
    VirtualSv660nSlave d_slave{};
    VirtualSv660nSlave i_slave{};
    d_slave.initialize(InitCounts);
    i_slave.initialize(InitCounts);

    Cia402FieldbusBridge d_bridge;
    Cia402FieldbusBridge i_bridge;
    Cia402FieldbusBridgeConfig dcfg{};
    dcfg.mapper = &mapper;
    dcfg.profile = &sv660;
    dcfg.coordinator.scale = sv660.scale;
    dcfg.coordinator.guard.max_position_step = 4.0;
    dcfg.coordinator.guard.max_consecutive_rejects = 2U;
    dcfg.coordinator.confirm_timeout_cycles = 2U;
    dcfg.exchange_fn = &VirtualSv660nSlave::exchange_cb;
    dcfg.exchange_ctx = &d_slave;
    dcfg.expected_wkc = 2U;
    dcfg.max_ipc_starvation_cycles = 2U;

    auto icfg = dcfg;
    icfg.exchange_ctx = &i_slave;

    static adapters::ipc::ServoIpcRegion<8> region{};
    static Cia402IpcControlChannel ctrl{};
    const Cia402IpcOwners owners{};
    constexpr std::uint64_t CtrlExecOwner = 0x3101ULL;
    constexpr std::uint64_t CtrlBusOwner = 0x3201ULL;
    ctrl.reset();
    if (d_bridge.configure(dcfg) != rt::ErrorCode::ok ||
        i_bridge.configure(icfg) != rt::ErrorCode::ok ||
        d_bridge.pending_rx_bytes() != nullptr || d_bridge.pending_rx_length() != 0U ||
        !region.initialize(1U, 1000000ULL, 55ULL) ||
        !Cia402FieldbusBridge::claim_ipc_bus_owners(region, owners) ||
        !Cia402FieldbusBridge::claim_ipc_executor_owners(region, owners) ||
        !ctrl.claim_executor(CtrlExecOwner) || !ctrl.claim_bus(CtrlBusOwner) ||
        !region.transition(adapters::ipc::TransportState::priming,
                           adapters::ipc::TransportState::running))
    {
        return fail("KB-125 setup companion IPC region and control channel");
    }

    static axis::AxisModel d_axis;
    static axis::AxisModel i_exec_axis;
    static axis::AxisModel i_bus_axis;
    d_axis.set_power_feedback(false);
    i_exec_axis.set_power_feedback(false);
    i_bus_axis.set_power_feedback(false);

    // 14 cycles:
    // 0..3: enable ladder -> aligned at +1.25 mm
    // 4: move +1.75 mm with probe_function_60b8 = 0x0011U (verify NO torque borrowing!)
    // 5: powered idle (has_target = false, probe_function_60b8 = 0x0011U)
    // 6: WKC = 0 dropout + error_code_603f = 0x7300U (untrusted under WKC=0 -> has_error_code_603f=false)
    // 7: drive enters Fault (0x0008) with 0x603F = 0x7300U, WKC=2 -> fault_reset emits 0x0080 & exposes 0x7300U!
    // 8: fault_reset cycle B -> reset_complete (0x603F cleared to 0)
    // 9..12: re-enable ladder -> aligned
    // 13: quick_stop -> emits 0x0002 over companion channel without bus passing local request!
    constexpr std::size_t TotalCycles = 14U;
    std::array<Cia402ProcessTraceRecord, TotalCycles> d_traces{};
    std::array<Cia402ProcessTraceRecord, TotalCycles> i_traces{};

    for (std::size_t k = 0U; k < TotalCycles; ++k)
    {
        Cia402BridgeCommand cmd{};
        if (k <= 5U || (k >= 9U && k <= 12U))
        {
            cmd.request = Cia402BridgeRequest::enable;
        }
        else if (k == 6U)
        {
            cmd.request = Cia402BridgeRequest::enable;
            cmd.has_target = true;
            cmd.target_position = 2.50;
        }
        else if (k == 7U || k == 8U)
        {
            cmd.request = Cia402BridgeRequest::fault_reset;
        }
        else if (k == 13U)
        {
            cmd.request = Cia402BridgeRequest::quick_stop;
        }

        if (k == 4U)
        {
            cmd.has_target = true;
            cmd.target_position = 1.75;
            cmd.probe_function_60b8 = 0x0011U;
        }
        else if (k == 5U)
        {
            cmd.probe_function_60b8 = 0x0011U;
        }

        if (k == 6U)
        {
            d_slave.next_wkc = 0U;
            i_slave.next_wkc = 0U;
            d_slave.error_code_603f = 0x7300U;
            i_slave.error_code_603f = 0x7300U;
        }
        else if (k == 7U)
        {
            d_slave.core.power.fault_event();
            d_slave.core.power.fault_reaction_complete();
            i_slave.core.power.fault_event();
            i_slave.core.power.fault_reaction_complete();
            d_slave.next_wkc = 2U;
            i_slave.next_wkc = 2U;
        }
        else if (k == 8U)
        {
            d_slave.error_code_603f = 0U;
            i_slave.error_code_603f = 0U;
        }

        Cia402BridgeStepResult dres{};
        Cia402BridgeStepResult ires{};
        if (d_bridge.step_direct(d_axis, cmd, dres) != rt::ErrorCode::ok)
        {
            return fail("KB-125 step_direct failed");
        }
        if ((k & 1U) == 0U)
        {
            if (i_bridge.bus_publish_feedback_to_ipc(region, owners) != rt::ErrorCode::ok)
            {
                return fail("KB-125 bus_publish_feedback_to_ipc failed");
            }
            // Verify last_exchange_meta() is immediately available after bus_publish_feedback_to_ipc!
            if (!i_bridge.last_exchange_meta().has_sequence ||
                !i_bridge.last_exchange_meta().dc_valid ||
                i_bridge.last_exchange_meta().slave_dc_ns != dres.exchange_meta.slave_dc_ns)
            {
                return fail("KB-125 last_exchange_meta() mismatch after publish");
            }
            if (Cia402FieldbusBridge::executor_step_via_ipc(
                    region, ctrl, i_exec_axis, cmd, owners, CtrlExecOwner) != rt::ErrorCode::ok)
            {
                return fail("KB-125 companion executor_step_via_ipc failed");
            }
            if (k == 4U || k == 5U)
            {
                // Verify companion path does NOT borrow torque_direction/torque_mode!
                adapters::ipc::ServoSetpointFrame peek_sp{};
                if (region.setpoints.pop(owners.setpoint_reader, peek_sp) != rt::IpcStatus::ok)
                {
                    return fail("KB-125 peek setpoint frame");
                }
                adapters::ServoSetpoints sp_dec[adapters::ipc::MaxAxes]{};
                std::uint64_t sp_tick = 0ULL;
                if (!adapters::ipc::decode_setpoints(peek_sp, sp_dec, 1U, sp_tick) ||
                    sp_dec[0].torque_direction != axis::Direction::current ||
                    sp_dec[0].torque_mode)
                {
                    return fail("KB-125 companion path polluted torque_direction or torque_mode");
                }
                if (region.setpoints.push(owners.setpoint_writer, peek_sp) != rt::IpcStatus::ok)
                {
                    return fail("KB-125 re-push peeked setpoint frame");
                }
            }
            if (i_bridge.bus_consume_setpoint_from_ipc(region, ctrl, i_bus_axis, ires, owners,
                                                       CtrlBusOwner) != rt::ErrorCode::ok)
            {
                return fail("KB-125 companion bus_consume_setpoint_from_ipc failed");
            }
        }
        else
        {
            if (i_bridge.step_ipc_lockstep(region, ctrl, i_exec_axis, i_bus_axis, cmd, ires,
                                           owners, CtrlExecOwner, CtrlBusOwner) !=
                rt::ErrorCode::ok)
            {
                return fail("KB-125 companion step_ipc_lockstep failed");
            }
        }

        // Verify non-zero rx_default_bytes (0x607F = 0x0055AA33U) is preserved on every cycle!
        if (read_pdo_le_u32(dres.trace.rx_bytes, 19U, 15U).value() != 0x0055AA33U ||
            read_pdo_le_u32(ires.trace.rx_bytes, 19U, 15U).value() != 0x0055AA33U ||
            i_bridge.pending_rx_bytes() == nullptr || i_bridge.pending_rx_length() != 19U ||
            std::memcmp(i_bridge.pending_rx_bytes(), ires.trace.rx_bytes, 19U) != 0)
        {
            return fail("KB-125 rx_default_bytes or pending_rx_bytes mismatch");
        }

        // Verify direct KB-121 & 0x603F telemetry fields.
        if (k == 6U)
        {
            if (dres.transport_ok || dres.sample_valid || dres.has_error_code_603f ||
                ires.transport_ok || ires.sample_valid || ires.has_error_code_603f)
            {
                return fail("KB-125 WKC=0 cycle must clear transport_ok/sample_valid/603f");
            }
        }
        else
        {
            if (!dres.transport_ok || !dres.sample_valid || !ires.transport_ok ||
                !ires.sample_valid || dres.statusword != ires.statusword ||
                dres.raw_position_counts != ires.raw_position_counts ||
                dres.mode_display != Cia402ModeCsp || ires.mode_display != Cia402ModeCsp ||
                !dres.has_error_code_603f || !ires.has_error_code_603f ||
                dres.error_code_603f != ires.error_code_603f)
            {
                return fail("KB-125 step result telemetry mismatch");
            }
            if (k == 7U && (dres.error_code_603f != 0x7300U || ires.error_code_603f != 0x7300U))
            {
                return fail("KB-125 fault cycle 0x603F code 0x7300 not exposed");
            }
        }

        if (k == 5U && (d_slave.probe_function_60b8 != 0x0011U ||
                        i_slave.probe_function_60b8 != 0x0011U))
        {
            return fail("KB-125 companion 0x60B8 did not reach slave on cycle 5");
        }

        d_traces[k] = dres.trace;
        i_traces[k] = ires.trace;
    }

    if (!compare_pdo_traces(d_traces.data(), d_traces.size(), i_traces.data(), i_traces.size())
             .matched ||
        i_slave.probe_function_60b8 != 0U ||
        read_pdo_le_u16(i_traces[4].rx_bytes, 19U, 13U).value() != 0x0011U ||
        read_pdo_le_u16(i_traces[7].rx_bytes, 19U, 0U).value() != Cia402CwFaultReset ||
        read_pdo_le_u16(i_traces[13].rx_bytes, 19U, 0U).value() != Cia402CwQuickStop)
    {
        return fail("KB-125 companion control channel direct vs IPC parity");
    }

    // 3. Bounded drain on executor burst: push 3 setpoints, bus consumes all 3 in 1 cycle
    //    and lands directly on the latest target without lag!
    {
        VirtualSv660nSlave burst_slave{};
        burst_slave.initialize(InitCounts);
        Cia402FieldbusBridge burst_bridge;
        auto bcfg = dcfg;
        bcfg.exchange_ctx = &burst_slave;
        static adapters::ipc::ServoIpcRegion<8> burst_region{};
        static Cia402IpcControlChannel burst_ctrl{};
        burst_ctrl.reset();
        if (burst_bridge.configure(bcfg) != rt::ErrorCode::ok ||
            !burst_region.initialize(1U, 1000000ULL, 88ULL) ||
            !Cia402FieldbusBridge::claim_ipc_bus_owners(burst_region, owners) ||
            !Cia402FieldbusBridge::claim_ipc_executor_owners(burst_region, owners) ||
            !burst_ctrl.claim_executor(CtrlExecOwner) || !burst_ctrl.claim_bus(CtrlBusOwner) ||
            !burst_region.transition(adapters::ipc::TransportState::priming,
                                     adapters::ipc::TransportState::running))
        {
            return fail("KB-125 burst drain setup");
        }
        static axis::AxisModel b_exec_ax;
        static axis::AxisModel b_bus_ax;
        b_exec_ax.set_power_feedback(false);
        b_bus_ax.set_power_feedback(false);
        Cia402BridgeStepResult res{};
        for (int k = 0; k < 4; ++k)
        {
            if (burst_bridge.step_ipc_lockstep(burst_region, burst_ctrl, b_exec_ax, b_bus_ax,
                                               {Cia402BridgeRequest::enable}, res, owners,
                                               CtrlExecOwner, CtrlBusOwner) != rt::ErrorCode::ok)
            {
                return fail("KB-125 burst drain enable");
            }
        }
        if (burst_bridge.bus_publish_feedback_to_ipc(burst_region, owners) != rt::ErrorCode::ok)
        {
            return fail("KB-125 burst drain publish");
        }
        // Executor bursts 3 setpoint frames into region.setpoints before bus consumes!
        const double burst_positions[3] = {1.30, 1.50, 1.80};
        for (std::size_t idx = 0U; idx < 3U; ++idx)
        {
            adapters::ServoSetpoints sp[adapters::ipc::MaxAxes]{};
            sp[0].position = burst_positions[idx];
            adapters::ipc::ServoSetpointFrame sp_frame{};
            if (!adapters::ipc::encode_setpoints(10ULL + static_cast<std::uint64_t>(idx), sp, 1U,
                                                 sp_frame) ||
                burst_region.setpoints.push(owners.setpoint_writer, sp_frame) != rt::IpcStatus::ok)
            {
                return fail("KB-125 push burst setpoint");
            }
        }
        Cia402IpcControlFrame cf{};
        cf.tick = 12ULL;
        cf.request = static_cast<std::uint32_t>(Cia402BridgeRequest::enable);
        cf.has_target = 1U;
        if (burst_ctrl.publish(CtrlExecOwner, cf) != rt::ErrorCode::ok ||
            burst_bridge.bus_consume_setpoint_from_ipc(burst_region, burst_ctrl, b_bus_ax, res,
                                                       owners, CtrlBusOwner) != rt::ErrorCode::ok)
        {
            return fail("KB-125 bus_consume burst drain");
        }
        const std::int32_t expected_counts_180 = sv660.scale.encode(1.80).value();
        adapters::ipc::ServoSetpointFrame leftover{};
        if (res.target_counts != expected_counts_180 ||
            burst_region.setpoints.pop(owners.setpoint_reader, leftover) != rt::IpcStatus::empty)
        {
            return fail("KB-125 burst drain did not jump to latest setpoint and empty ring");
        }

        // Wrong control_bus_owner rejected fail-closed and clears latched_tx_.active.
        if (burst_bridge.bus_publish_feedback_to_ipc(burst_region, owners) != rt::ErrorCode::ok ||
            burst_bridge.bus_consume_setpoint_from_ipc(burst_region, burst_ctrl, b_bus_ax, res,
                                                       owners, 0x9999ULL) !=
                rt::ErrorCode::precondition_failed)
        {
            return fail("KB-125 wrong control_bus_owner must fail-closed");
        }

        // Companion starvation reaches max_ipc_starvation_cycles (2) -> QuickStop 0x0002!
        for (std::uint32_t s = 1U; s <= 2U; ++s)
        {
            if (burst_bridge.bus_publish_feedback_to_ipc(burst_region, owners) !=
                    rt::ErrorCode::ok ||
                burst_bridge.bus_consume_setpoint_from_ipc(burst_region, burst_ctrl, b_bus_ax, res,
                                                           owners, CtrlBusOwner) !=
                    rt::ErrorCode::ok)
            {
                return fail("KB-125 companion starvation cycle");
            }
            if (!res.starvation_detected || res.starvation_streak != s)
            {
                return fail("KB-125 companion starvation streak");
            }
        }
        if (res.controlword != Cia402CwQuickStop ||
            res.trace.outcome != Cia402StepOutcome::starved_fault)
        {
            return fail("KB-125 companion starvation did not trip QuickStop");
        }
    }
    return 0;
}

} // namespace

int main()
{
    if (check_configure_rejections_and_preconditions() != 0 ||
        check_cia402_power_ladder_wkc_loss_and_fault_reset() != 0 ||
        check_direct_vs_x5_ipc_trace_equivalence_and_starvation() != 0 ||
        check_touch_probe_latch_unpack_and_verification() != 0 ||
        check_f2_minimal_ladder_timeout_and_probe_edges() != 0 ||
        check_powered_idle_direct_vs_ipc_parity() != 0 ||
        check_ipc_executor_guard_fault_and_reset_parity() != 0 ||
        check_probe_cycle0_baseline_and_wkc0_gating() != 0 ||
        check_wkc_disable_stale_ladder_and_starvation_boundaries() != 0 ||
        check_kb125_companion_control_channel_drain_and_telemetry() != 0)
    {
        return 1;
    }
    std::printf("PASS KB-120 CiA 402 fieldbus bridge tests\n");
    return 0;
}
