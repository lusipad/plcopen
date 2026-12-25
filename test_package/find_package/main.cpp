#include "axis/group.h"
#include "fb/motion.h"

#if PLCOPEN_SMOKE_REQUIRE_H3
#include "dyn/fixed_base_chain.h"
#define PLCOPEN_SMOKE_HAS_H3 1
#elif __has_include("dyn/fixed_base_chain.h")
#include "dyn/fixed_base_chain.h"
#define PLCOPEN_SMOKE_HAS_H3 1
#else
#define PLCOPEN_SMOKE_HAS_H3 0
#endif

#if PLCOPEN_SMOKE_REQUIRE_H1
#include "stream/joint_group.h"
#define PLCOPEN_SMOKE_HAS_H1 1
#else
#define PLCOPEN_SMOKE_HAS_H1 0
#endif

#if PLCOPEN_SMOKE_REQUIRE_SERIAL_CHAIN
#include "kin/serial_chain.h"
#define PLCOPEN_SMOKE_HAS_SERIAL_CHAIN 1
#elif __has_include("kin/serial_chain.h")
#include "kin/serial_chain.h"
#define PLCOPEN_SMOKE_HAS_SERIAL_CHAIN 1
#else
#define PLCOPEN_SMOKE_HAS_SERIAL_CHAIN 0
#endif

#if PLCOPEN_SMOKE_REQUIRE_CIA402_BRIDGE
#include "adapters/cia402_dc_sync.h"
#include "adapters/cia402_fieldbus_bridge.h"
#define PLCOPEN_SMOKE_HAS_CIA402_BRIDGE 1
#elif __has_include("adapters/cia402_fieldbus_bridge.h") && __has_include("adapters/cia402_dc_sync.h")
#include "adapters/cia402_dc_sync.h"
#include "adapters/cia402_fieldbus_bridge.h"
#define PLCOPEN_SMOKE_HAS_CIA402_BRIDGE 1
#else
#define PLCOPEN_SMOKE_HAS_CIA402_BRIDGE 0
#endif

#include <cmath>

namespace
{

bool verify_h1_joint_stream()
{
#if PLCOPEN_SMOKE_HAS_H1
    using namespace plcopen::core;

    stream::JointStreamGroupConfig config{};
    config.joint_count = 1;
    config.mode = stream::JointFrameMode::direct;
    config.gain_ramp_cycles = 2;
    config.joints[0].filter.limits = {1.0, 0.1, 0.1, 0.01};
    config.joints[0].filter.timeout_cycles = 10;
    config.joints[0].filter.extrapolation_cycles = 4;
    config.joints[0].max_abs_tau_ff = 2.0;
    config.joints[0].max_kp = 20.0;
    config.joints[0].max_kd = 5.0;
    config.joints[0].safe_kp = 1.0;
    config.joints[0].safe_kd = 0.5;

    stream::JointStreamGroup stream_group;
    if(stream_group.configure_frame(config) != rt::ErrorCode::ok ||
       stream_group.reset(0, {}) != rt::ErrorCode::ok) {
        return false;
    }

    stream::JointCommandFrame frame{};
    frame.joint_count = 1;
    frame.timestamp_cycles = 1;
    frame.joints[0] = {0.25, 0.1, 0.5, 5.0, 2.0};
    if(stream_group.push_frame(frame) != rt::ErrorCode::ok) {
        return false;
    }
    stream_group.cycle();

    const stream::JointSetpointFrame &setpoint = stream_group.read_setpoint_frame();
    return setpoint.joint_count == 1 && setpoint.frame_sequence == 1 &&
           setpoint.producer_timestamp_cycles == 1 &&
           std::fabs(setpoint.joints[0].position - 0.25) < 1e-12 &&
           std::fabs(setpoint.joints[0].velocity - 0.1) < 1e-12 &&
           std::fabs(setpoint.joints[0].tau_ff - 0.5) < 1e-12;
#else
    return true;
#endif
}

bool verify_h3_dynamics()
{
#if PLCOPEN_SMOKE_HAS_H3
    using namespace plcopen::core;

    dyn::FixedBaseChainSpec spec{};
    spec.joint_count = 1;
    spec.bodies[0].joint_axis = {0.0, 0.0, 1.0};
    spec.bodies[0].mass = 2.0;
    spec.bodies[0].center_of_mass = {0.4, 0.0, 0.0};
    spec.bodies[0].inertia_com[0][0] = 0.20;
    spec.bodies[0].inertia_com[1][1] = 0.25;
    spec.bodies[0].inertia_com[2][2] = 0.30;
    const dyn::FixedBaseChain chain(spec);
    const double zero[1] = {};
    const double acceleration[1] = {1.0};
    const double gravity[3] = {};
    double tau[1] = {};
    return chain.valid() &&
           chain.inverse_dynamics(zero, zero, acceleration, gravity, tau) ==
               rt::ErrorCode::ok &&
           std::fabs(tau[0] - 0.62) < 1e-12;
#else
    return true;
#endif
}

bool verify_cia402_fieldbus_stack()
{
#if PLCOPEN_SMOKE_HAS_CIA402_BRIDGE
    using namespace plcopen::core;

    adapters::DcPhaseServo dc;
    adapters::DcPhaseStepOutput dc_out{};
    if (dc.configure(adapters::DcPhaseServoConfig{}) != rt::ErrorCode::ok ||
        dc.step(true, 1000000LL, dc_out) != rt::ErrorCode::ok || dc_out.phase_error_ns != 0)
    {
        return false;
    }

    adapters::Cia402StaticDriveProfile prof{};
    prof.config_version = 1U;
    prof.vendor_id = 0x100U;
    prof.product_code = 0x402U;
    prof.min_revision = 1U;
    prof.max_revision = 1U;
    prof.expected_dc_cycle_ns = 1000000U;
    prof.reference_counts_per_motor_rev = 4096U;
    prof.gear_motor_revolutions = 1U;
    prof.gear_shaft_revolutions = 1U;
    prof.engineering_units_per_shaft_rev = 1024.0;
    prof.scale = {4.0, 0};
    prof.mode_display_source = adapters::Cia402ModeDisplaySource::verified_sdo;
    prof.assigned_rx_pdo = 0x1600U;
    prof.rx_byte_length = 6U;
    prof.rx_entry_count = 2U;
    prof.rx_entries[0] = {adapters::Cia402ObjControlword, 0U, 16U, 0U};
    prof.rx_entries[1] = {adapters::Cia402ObjTargetPosition, 0U, 32U, 2U};
    prof.assigned_tx_pdo = 0x1A00U;
    prof.tx_byte_length = 6U;
    prof.tx_entry_count = 2U;
    prof.tx_entries[0] = {adapters::Cia402ObjStatusword, 0U, 16U, 0U};
    prof.tx_entries[1] = {adapters::Cia402ObjActualPosition, 0U, 32U, 2U};

    adapters::Cia402SlaveReadback rb{};
    rb.vendor_id = prof.vendor_id;
    rb.product_code = prof.product_code;
    rb.revision = 1U;
    rb.dc_sync0_enabled = true;
    rb.dc_cycle_ns = 1000000U;
    rb.reference_counts_per_motor_rev = 4096U;
    rb.gear_motor_revolutions = 1U;
    rb.gear_shaft_revolutions = 1U;
    rb.assigned_rx_pdo = prof.assigned_rx_pdo;
    rb.rx_byte_length = 6U;
    rb.rx_entry_count = 2U;
    rb.rx_entries[0] = prof.rx_entries[0];
    rb.rx_entries[1] = prof.rx_entries[1];
    rb.assigned_tx_pdo = prof.assigned_tx_pdo;
    rb.tx_byte_length = 6U;
    rb.tx_entry_count = 2U;
    rb.tx_entries[0] = prof.tx_entries[0];
    rb.tx_entries[1] = prof.tx_entries[1];
    rb.mode_display_valid = true;
    rb.mode_display_6061 = adapters::Cia402ModeCsp;

    adapters::Cia402StaticPdoMapper mapper;
    if (mapper.admit(prof, rb) != rt::ErrorCode::ok || !mapper.admitted())
    {
        return false;
    }

    struct SmokeSlave
    {
        adapters::Cia402State state = adapters::Cia402State::switch_on_disabled;
        std::int32_t actual_counts = 12;
        std::uint64_t seq = 1U;

        static rt::ErrorCode exchange(void *ctx, const std::uint8_t *rx, std::uint8_t rx_len,
                                      std::uint8_t *tx, std::uint8_t &tx_len, std::uint16_t &wkc,
                                      adapters::Cia402ExchangeMeta &meta) noexcept
        {
            auto *self = static_cast<SmokeSlave *>(ctx);
            if (self == nullptr || tx == nullptr)
            {
                return rt::ErrorCode::invalid_argument;
            }
            if (rx != nullptr && rx_len == 6U)
            {
                const std::uint16_t cw = adapters::read_pdo_le_u16(rx, 6U, 0U).value();
                const std::int32_t target = adapters::read_pdo_le_i32(rx, 6U, 2U).value();
                if ((cw & 0x000FU) == adapters::Cia402CwShutdown)
                {
                    self->state = adapters::Cia402State::ready_to_switch_on;
                }
                else if ((cw & 0x000FU) == adapters::Cia402CwSwitchOn)
                {
                    self->state = adapters::Cia402State::switched_on;
                }
                else if ((cw & 0x000FU) == adapters::Cia402CwEnableOp)
                {
                    self->state = adapters::Cia402State::operation_enabled;
                    self->actual_counts = target;
                }
            }
            std::uint16_t sw = 0x0040U;
            if (self->state == adapters::Cia402State::ready_to_switch_on)
            {
                sw = 0x0021U;
            }
            else if (self->state == adapters::Cia402State::switched_on)
            {
                sw = 0x0023U;
            }
            else if (self->state == adapters::Cia402State::operation_enabled)
            {
                sw = 0x1637U;
            }
            (void)adapters::write_pdo_le_u16(tx, 6U, 0U, sw);
            (void)adapters::write_pdo_le_i32(tx, 6U, 2U, self->actual_counts);
            tx_len = 6U;
            wkc = 1U;
            meta = {};
            meta.has_sequence = true;
            meta.sequence = self->seq++;
            meta.stationary = true;
            return rt::ErrorCode::ok;
        }
    };

    SmokeSlave direct_slave{};
    SmokeSlave ipc_slave{};
    adapters::Cia402FieldbusBridge direct_bridge;
    adapters::Cia402FieldbusBridge ipc_bridge;
    adapters::Cia402FieldbusBridgeConfig cfg{};
    cfg.mapper = &mapper;
    cfg.profile = &prof;
    cfg.coordinator.scale = prof.scale;
    cfg.coordinator.guard.max_position_step = 10.0;
    cfg.coordinator.guard.max_consecutive_rejects = 2U;
    cfg.coordinator.confirm_timeout_cycles = 2U;
    cfg.exchange_fn = &SmokeSlave::exchange;
    cfg.exchange_ctx = &direct_slave;
    cfg.expected_wkc = 1U;
    cfg.max_ipc_starvation_cycles = 2U;

    adapters::Cia402FieldbusBridgeConfig ipc_cfg = cfg;
    ipc_cfg.exchange_ctx = &ipc_slave;

    std::uint8_t codec_buf[8] = {};
    if (adapters::write_pdo_le_u32(codec_buf, sizeof(codec_buf), 1U, 0x12345678U) !=
            rt::ErrorCode::ok ||
        adapters::read_pdo_le_u32(codec_buf, sizeof(codec_buf), 1U).value() != 0x12345678U ||
        adapters::write_pdo_le_i16(codec_buf, sizeof(codec_buf), 5U, static_cast<std::int16_t>(-321)) !=
            rt::ErrorCode::ok ||
        adapters::read_pdo_le_i16(codec_buf, sizeof(codec_buf), 5U).value() != -321)
    {
        return false;
    }

    static adapters::ipc::ServoIpcRegion<8> region{};
    static adapters::Cia402IpcControlChannel control_channel{};
    const adapters::Cia402IpcOwners owners{};
    control_channel.reset();
    if (direct_bridge.configure(cfg) != rt::ErrorCode::ok ||
        ipc_bridge.configure(ipc_cfg) != rt::ErrorCode::ok ||
        !region.initialize(1U, 1000000ULL, 1ULL) ||
        region.setpoints.has_writer() || region.setpoints.has_reader() ||
        region.status.has_writer() || control_channel.has_executor() ||
        control_channel.has_bus() ||
        !adapters::Cia402FieldbusBridge::claim_ipc_bus_owners(region, owners) ||
        !adapters::Cia402FieldbusBridge::claim_ipc_executor_owners(region, owners) ||
        !control_channel.claim_executor(adapters::Cia402IpcControlChannel::DefaultExecutorOwner) ||
        !control_channel.claim_bus(adapters::Cia402IpcControlChannel::DefaultBusOwner) ||
        !region.setpoints.has_writer() || !region.setpoints.has_reader() ||
        !region.status.has_writer() || !control_channel.has_executor() ||
        !control_channel.has_bus() ||
        !region.transition(adapters::ipc::TransportState::priming,
                           adapters::ipc::TransportState::running))
    {
        return false;
    }

    axis::AxisModel direct_axis;
    axis::AxisModel ipc_exec_axis;
    axis::AxisModel ipc_bus_axis;
    direct_axis.set_power_feedback(false);
    ipc_exec_axis.set_power_feedback(false);
    ipc_bus_axis.set_power_feedback(false);

    adapters::Cia402ProcessTraceRecord direct_traces[6] = {};
    adapters::Cia402ProcessTraceRecord ipc_traces[6] = {};
    for (int k = 0; k < 6; ++k)
    {
        adapters::Cia402BridgeCommand cmd{};
        cmd.request = adapters::Cia402BridgeRequest::enable;
        if (k == 4)
        {
            cmd.has_target = true;
            cmd.target_position = 5.0; // 20 counts under scale 4.0
        }
        adapters::Cia402BridgeStepResult d_res{};
        adapters::Cia402BridgeStepResult i_res{};
        if (direct_bridge.step_direct(direct_axis, cmd, d_res) != rt::ErrorCode::ok ||
            ipc_bridge.step_ipc_lockstep(region, control_channel, ipc_exec_axis, ipc_bus_axis, cmd,
                                         i_res, owners) != rt::ErrorCode::ok ||
            !d_res.transport_ok || !d_res.sample_valid || !i_res.transport_ok ||
            !i_res.sample_valid || d_res.statusword != i_res.statusword ||
            d_res.raw_position_counts != i_res.raw_position_counts ||
            d_res.mode_display != adapters::Cia402ModeCsp)
        {
            return false;
        }
        direct_traces[k] = d_res.trace;
        ipc_traces[k] = i_res.trace;
    }
    return direct_axis.powered() && ipc_bus_axis.powered() && ipc_exec_axis.powered() &&
           direct_bridge.pending_rx_bytes() != nullptr && direct_bridge.pending_rx_length() == 6U &&
           direct_bridge.last_exchange_meta().has_sequence &&
           direct_traces[3].outcome == adapters::Cia402StepOutcome::aligned &&
           direct_traces[4].outcome == adapters::Cia402StepOutcome::sent &&
           direct_traces[5].outcome == adapters::Cia402StepOutcome::idle &&
           direct_bridge.last_safe_target_counts() == 20 &&
           adapters::compare_pdo_traces(direct_traces, 6U, ipc_traces, 6U).matched;
#else
    return true;
#endif
}

} // namespace

int main()
{
    using namespace plcopen::core;

    axis::AxisModel x;
    axis::AxisModel y;
    if(x.set_power(true) != rt::ErrorCode::ok || y.set_power(true) != rt::ErrorCode::ok) {
        return 1;
    }

    axis::AxisGroup group;
    if(group.add_axis(x) != rt::ErrorCode::ok || group.add_axis(y) != rt::ErrorCode::ok) {
        return 2;
    }

    fb::FbGroupEnable enable;
    enable.group_ref = &group;
    enable.execute = true;
    enable.call();
    if(!enable.outputs.done) {
        return 3;
    }

#if PLCOPEN_SMOKE_HAS_SERIAL_CHAIN
    kin::SerialChainSpec chain_spec{};
    chain_spec.joint_count = 1;
    chain_spec.links[0] = {1.0, 0.0, 0.0, 0.0, -1.0, 1.0};
    const kin::SerialChain chain(chain_spec);
    const double joint[1] = {0.25};
    kin::Pose6 pose{};
    chain.forward(joint, pose);
    if(chain.joint_count() != 1 ||
       std::fabs(pose.position[0] - std::cos(joint[0])) > 1e-12 ||
       std::fabs(pose.position[1] - std::sin(joint[0])) > 1e-12) {
        return 4;
    }
#endif

    fb::FbMoveLinearAbsolute move;
    move.group_ref = &group;
    move.position.size = 2;
    move.position.value[0] = 3.0;
    move.position.value[1] = 4.0;
    move.velocity = 2.0;
    move.execute = true;
    move.call();
    for(int cycle = 0; cycle < 100 && !move.outputs.done; ++cycle) {
        group.cycle();
        move.call();
    }

    return move.outputs.done && !move.outputs.error && verify_h1_joint_stream() &&
                   verify_h3_dynamics() && verify_cia402_fieldbus_stack() &&
                   std::fabs(x.snapshot().command_position - 3.0) < 1e-8 &&
                   std::fabs(y.snapshot().command_position - 4.0) < 1e-8
               ? 0
               : 5;
}
