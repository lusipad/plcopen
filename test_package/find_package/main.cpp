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

#if __has_include("adapters/cia402_fieldbus_bridge.h") && __has_include("adapters/cia402_dc_sync.h")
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
    return mapper.admit(prof, rb) == rt::ErrorCode::ok && mapper.admitted();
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
