// A2 freeze-window allocation assertion (rewrite-plan DoD section 5 item 3,
// software side): after the setup phase every motion cycle path must be
// heap-allocation free. The test replaces the global allocation operators
// with counting wrappers, freezes, then drives the widest per-cycle branch
// set in the rewrite core; any allocation inside the frozen window is a
// failure. --cycles N scales the frozen window for the nightly soak tier
// (the 72h on-target run reuses this binary).

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "adapters/cia402_axis_coordinator.h"
#include "adapters/cia402_dc_sync.h"
#include "adapters/cia402_fieldbus_bridge.h"
#include "adapters/cia402_pdo_replay.h"
#include "adapters/cia402_static_mapping.h"
#include "adapters/feedback_guard.h"
#include "adapters/feetech.h"
#include "axis/group.h"
#include "axis/state.h"
#include "exec/master_filter.h"
#include "exec/mechanical_compensation.h"
#include "fb/group.h"
#include "fb/homing.h"
#include "kin/differential.h"
#include "kin/scara.h"
#include "kin/serial_chain.h"
#include "plan/topp_executor.h"
#include "stream/input_shaper.h"
#include "test_support/serial_chain_fixture.h"

namespace
{

bool g_frozen = false;
unsigned long long g_frozen_allocations = 0;

} // namespace

void *operator new(std::size_t size)
{
    if (g_frozen)
    {
        ++g_frozen_allocations;
    }
    return std::malloc(size ? size : 1);
}

void *operator new[](std::size_t size)
{
    if (g_frozen)
    {
        ++g_frozen_allocations;
    }
    return std::malloc(size ? size : 1);
}

void operator delete(void *pointer) noexcept { std::free(pointer); }

void operator delete[](void *pointer) noexcept { std::free(pointer); }

void operator delete(void *pointer, std::size_t) noexcept { std::free(pointer); }

void operator delete[](void *pointer, std::size_t) noexcept { std::free(pointer); }

namespace
{

using namespace plcopen::core;

int fail(const char *name)
{
    std::printf("FAIL %s\n", name);
    return 1;
}

long long parse_cycles(int argc, char **argv)
{
    long long cycles = 20000;
    for (int i = 1; i + 1 < argc; ++i)
    {
        if (std::strcmp(argv[i], "--cycles") == 0)
        {
            cycles = std::atoll(argv[i + 1]);
        }
    }
    return cycles < 1 ? 1 : cycles;
}

struct A2Sv660nSim
{
    adapters::Cia402Machine power{};
    std::int32_t counts = 1000;
    std::uint64_t seq = 1U;
    bool stationary = true;

    void reset()
    {
        power = adapters::Cia402Machine{};
        power.initialize();
        counts = 1000;
        seq = 1U;
        stationary = true;
    }

    std::uint16_t statusword() const
    {
        switch (power.state())
        {
        case adapters::Cia402State::not_ready_to_switch_on:
            return 0x0000U;
        case adapters::Cia402State::switch_on_disabled:
            return 0x0040U;
        case adapters::Cia402State::ready_to_switch_on:
            return 0x0021U;
        case adapters::Cia402State::switched_on:
            return 0x0023U;
        case adapters::Cia402State::operation_enabled:
            return 0x1637U;
        case adapters::Cia402State::quick_stop_active:
            return 0x0007U;
        case adapters::Cia402State::fault_reaction_active:
            return 0x000FU;
        case adapters::Cia402State::fault:
            return 0x0008U;
        }
        return 0x0000U;
    }

    static rt::ErrorCode exchange_cb(void *ctx, const std::uint8_t *rx_bytes, std::uint8_t rx_len,
                                     std::uint8_t *tx_out, std::uint8_t &tx_len_out,
                                     std::uint16_t &wkc_out,
                                     adapters::Cia402ExchangeMeta &meta_out) noexcept
    {
        auto *self = static_cast<A2Sv660nSim *>(ctx);
        if (self == nullptr || tx_out == nullptr)
        {
            return rt::ErrorCode::invalid_argument;
        }
        if (rx_bytes != nullptr && rx_len == 19U)
        {
            const std::uint16_t cw = adapters::read_pdo_le_u16(rx_bytes, 19U, 0U).value();
            const std::int32_t target = adapters::read_pdo_le_i32(rx_bytes, 19U, 2U).value();
            if ((cw & 0x0080U) != 0U)
            {
                (void)self->power.command(adapters::Cia402Command::fault_reset);
            }
            else if ((cw & 0x0002U) == 0U)
            {
                (void)self->power.command(adapters::Cia402Command::disable_voltage);
            }
            else if ((cw & 0x0004U) == 0U)
            {
                (void)self->power.command(adapters::Cia402Command::quick_stop);
            }
            else if ((cw & 0x0001U) == 0U)
            {
                (void)self->power.command(adapters::Cia402Command::shutdown);
            }
            else if ((cw & 0x0008U) == 0U)
            {
                (void)self->power.command(self->power.operational()
                                              ? adapters::Cia402Command::disable_operation
                                              : adapters::Cia402Command::switch_on);
            }
            else
            {
                if (self->power.state() == adapters::Cia402State::ready_to_switch_on)
                {
                    (void)self->power.command(adapters::Cia402Command::switch_on);
                }
                (void)self->power.command(adapters::Cia402Command::enable_operation);
            }
            if (self->power.operational())
            {
                self->stationary = (target == self->counts);
                self->counts = target;
            }
            else
            {
                self->stationary = true;
            }
        }
        std::memset(tx_out, 0, 25U);
        (void)adapters::write_pdo_le_u16(tx_out, 25U, 0U, 0x7300U);
        (void)adapters::write_pdo_le_u16(tx_out, 25U, 2U, self->statusword());
        (void)adapters::write_pdo_le_i32(tx_out, 25U, 4U, self->counts);
        (void)adapters::write_pdo_i8(tx_out, 25U, 14U, adapters::Cia402ModeCsp);
        (void)adapters::write_pdo_le_u16(
            tx_out, 25U, 15U,
            static_cast<std::uint16_t>(adapters::Cia402Probe1EnabledBit |
                                       adapters::Cia402Probe1PosStoredBit));
        (void)adapters::write_pdo_le_i32(tx_out, 25U, 17U, self->counts);
        tx_len_out = 25U;
        wkc_out = 2U;
        meta_out.has_sequence = true;
        meta_out.sequence = self->seq++;
        meta_out.stationary = self->stationary;
        return rt::ErrorCode::ok;
    }
};

} // namespace

int main(int argc, char **argv)
{
    const long long frozen_cycles = parse_cycles(argc, argv);

    // ---- Setup phase (allocation is allowed here) ----------------------

    // Single-axis branch set: discrete profile + superimposed offset + armed
    // probe, gear-synchronized slave (the widest per-cycle set from R3).
    static axis::AxisModel master;
    static axis::AxisModel slave;
    master.set_power(true);
    slave.set_power(true);
    {
        axis::AxisCommand move{};
        move.kind = axis::CommandKind::move_absolute;
        move.value = 1.0e12;
        move.velocity = 0.001;
        move.acceleration = 0.001;
        move.deceleration = 0.001;
        move.jerk = 0.001;
        master.submit(move);
        master.submit_superimposed(1.0e12, 0.0005, 0.001, 0.001, 0.001);
        master.arm_touch_probe(0, false, 0.0, 0.0);
        axis::GearInCommand gear{};
        gear.master = &master;
        gear.ratio_numerator = 2.0;
        slave.gear_in(gear);
    }

    // Group with a blended look-ahead window ending in a long circular arc:
    // covers the window line/curve sampling and the arc-length branch.
    static axis::AxisModel gx;
    static axis::AxisModel gy;
    gx.set_power(true);
    gy.set_power(true);
    static axis::AxisGroup group;
    group.add_axis(gx);
    group.add_axis(gy);
    group.enable();
    {
        axis::GroupCommand first{};
        first.target.size = 2;
        first.target.value[0] = 2.0;
        first.velocity = 0.0002;
        first.acceleration = 0.00002;
        first.deceleration = 0.00002;
        first.jerk = 0.00002;
        group.submit_linear(first);
        for (int i = 0; i < 5; ++i)
        {
            group.cycle();
        }
        axis::GroupCommand blend = first;
        blend.target.value[0] = 3.73205080756888;
        blend.target.value[1] = 1.0;
        blend.buffer_mode = axis::BufferMode::blending_high;
        blend.transition_mode = axis::TransitionMode::max_corner_deviation;
        blend.transition_parameter = 0.05;
        if (!group.submit_linear(blend))
        {
            return fail("setup window accepted");
        }
    }

    static axis::AxisModel cx;
    static axis::AxisModel cy;
    cx.set_power(true);
    cy.set_power(true);
    static axis::AxisGroup circle_group;
    circle_group.add_axis(cx);
    circle_group.add_axis(cy);
    circle_group.enable();
    {
        axis::GroupCommand approach{};
        approach.target.size = 2;
        approach.target.value[0] = 1.0;
        approach.velocity = 0.5;
        circle_group.submit_linear(approach);
        for (int i = 0; i < 100 && circle_group.status() != axis::GroupStatus::standby; ++i)
        {
            circle_group.cycle();
        }
        axis::GroupCommand arc{};
        arc.target.size = 2;
        arc.aux.size = 2;
        arc.aux.value[0] = 0.70710678118654752;
        arc.aux.value[1] = 0.70710678118654752;
        arc.target.value[0] = 0.0;
        arc.target.value[1] = 1.0;
        arc.velocity = 1.0e-9; // stays inside the arc for the whole window
        arc.path_choice = axis::CircPathChoice::counter_clockwise;
        if (!circle_group.submit_circular(arc))
        {
            return fail("setup arc accepted");
        }
    }

    // Warm up stdio before freezing (first printf may allocate its buffer).
    std::printf("a2 alloc guard: frozen window of %lld cycles\n", frozen_cycles);

    static axis::AxisModel homing_axis;
    homing_axis.set_power(true);
    fb::FbStepBlock step_block;
    step_block.axis_ref = &homing_axis;
    step_block.execute = true;
    step_block.velocity = 0.001;
    step_block.torque_limit = 1.0;
    step_block.call();
    fb::FbStepReferenceFlyingRefPulse flying;
    flying.axis_ref = &master;
    flying.execute = true;
    flying.reference_signal.input = 1;
    flying.call();

    static axis::AxisModel read_axes[2];
    static axis::AxisGroup read_group;
    for (auto &axis : read_axes)
    {
        axis.set_power(true);
        read_group.add_axis(axis);
    }
    read_group.enable();
    fb::FbGroupReadPosition read_position;
    read_position.group_ref = &read_group;
    read_position.enable = true;
    fb::FbGroupReadVelocity read_velocity;
    read_velocity.group_ref = &read_group;
    read_velocity.enable = true;
    fb::FbGroupReadAcceleration read_acceleration;
    read_acceleration.group_ref = &read_group;
    read_acceleration.enable = true;
    fb::FbGroupReadMotionState read_motion;
    read_motion.group_ref = &read_group;
    read_motion.enable = true;
    fb::FbGroupReadSWLimits read_limits;
    read_limits.group_ref = &read_group;
    read_limits.enable = true;

    static axis::AxisModel jog_axes[2];
    static axis::AxisGroup jog_group;
    for (auto &axis : jog_axes)
    {
        axis.set_power(true);
        jog_group.add_axis(axis);
    }
    jog_group.enable();
    axis::JoggingDynamics jog_dynamics{};
    jog_dynamics.size = 2;
    jog_dynamics.path = {0.01, 0.001, 0.001, 0.0001};
    for (std::size_t i = 0; i < 2; ++i)
    {
        jog_dynamics.axis_velocity[i] = 0.001;
        jog_dynamics.axis_acceleration[i] = 0.0001;
        jog_dynamics.axis_deceleration[i] = 0.0001;
        jog_dynamics.axis_jerk[i] = 0.00001;
    }
    jog_group.write_jogging_dynamics(jog_dynamics);
    fb::FbGroupJog jog;
    jog.group_ref = &jog_group;
    jog.enable = true;
    jog.jog_positive.count = 2;
    jog.jog_negative.count = 2;
    jog.jog_positive.value[0] = true;
    jog.call();

    const std::uint8_t feetech_ids[] = {1, 2};
    adapters::FeetechBus feetech;
    adapters::FeetechSim feetech_sim;
    feetech.bind(feetech_ids, 2);
    feetech_sim.bind(feetech_ids, 2);
    adapters::FeetechServo feetech_servo(feetech, 0);
    adapters::FeetechPacket feetech_write{};
    adapters::FeetechPacket feetech_read{};
    adapters::FeetechPacket feetech_responses[2] = {};

    const kin::SerialChain serial_chain(test_support::seven_dof_arm_spec());
    const double serial_target_joints[7] = {0.2, -0.6, 0.8, -1.0, 0.7, 0.5, -0.3};
    const double serial_seed[7] = {0.20001, -0.60001, 0.80001, -0.99999,
                                   0.69999, 0.50001,  -0.29999};
    const double serial_preferred[7] = {0.5, -0.3, 0.4, -0.7, 0.4, 0.2, 0.1};
    kin::SerialChainSolveOptions serial_options{};
    serial_options.preferred_joints = serial_preferred;
    serial_options.preference_weight = 1e-4;
    kin::Pose6 serial_target{};
    serial_chain.forward(serial_target_joints, serial_target);
    double serial_output[7] = {};
    rt::ErrorCode serial_status = rt::ErrorCode::invalid_argument;
    kin::SerialChainSolveResult serial_best{};

    adapters::FeedbackGuardConfig guard_config{};
    guard_config.max_position_step = 0.5;
    guard_config.max_velocity_abs = 5.0;
    guard_config.max_acceleration_abs = 20.0;
    guard_config.max_torque_abs = 10.0;
    guard_config.max_consecutive_rejects = 2;
    adapters::FeedbackGuard feedback_guard;
    if (feedback_guard.configure(guard_config) != rt::ErrorCode::ok)
    {
        return fail("feedback guard configure");
    }
    adapters::ServoFeedback guard_clean{};
    guard_clean.info.communication_ready = true;
    guard_clean.info.ready_for_power_on = true;
    adapters::ServoFeedback guard_glitch = guard_clean;
    guard_glitch.position = 10.0;
    if (feedback_guard.apply(master, guard_clean) != rt::ErrorCode::ok)
    {
        return fail("feedback guard prime");
    }

    const auto topp_cubic = geom::make_cubic_bezier(
        {0.0, 0.0, 0.0}, {0.0, 5.0, 0.0}, {5.0, 0.0, 0.0}, {5.0, 5.0, 0.0});
    if (!topp_cubic)
    {
        return fail("topp cubic fixture");
    }
    static geom::PathSegment topp_path = geom::as_path_segment(topp_cubic.value());
    const plan::ToppAxisLimits topp_limits[3] = {{3.0, 4.0}, {3.0, 4.0}, {3.0, 4.0}};
    const auto topp_planned = plan::plan_topp_curvature_aware(topp_path, topp_limits, 128);
    if (!topp_planned || !topp_planned.value().curvature_verified)
    {
        return fail("topp curvature aware setup");
    }
    static plan::ToppVelocityProfile topp_vp = topp_planned.value().velocity_profile;
    plan::ToppJointSample topp_sample{};

    // Step 3 (KB-107): 7DOF SerialChain AxisGroup with opt-in Pose look-ahead
    // window, read_cartesian_twist, and 3D spatial circular arc sampling.
    static axis::AxisModel dof7_axes[7];
    static axis::AxisGroup dof7_group;
    for (std::size_t i = 0; i < 7; ++i)
    {
        dof7_axes[i].set_power(true);
        dof7_group.add_axis(dof7_axes[i]);
    }
    dof7_group.enable();
    if (dof7_group.set_pose_kinematics(&serial_chain, 0.0, 2.0) != rt::ErrorCode::ok ||
        dof7_group.set_pose_window_enabled(true) != rt::ErrorCode::ok)
    {
        return fail("7dof pose window setup");
    }
    {
        axis::GroupCommand approach{};
        approach.target.size = 7;
        for (std::size_t i = 0; i < 7; ++i)
            approach.target.value[i] = serial_target_joints[i];
        approach.velocity = 0.5;
        approach.acceleration = 0.2;
        approach.deceleration = 0.2;
        approach.jerk = 0.2;
        if (!dof7_group.submit_linear(approach))
            return fail("7dof pose window approach submit");
        for (int guard = 0;
             guard < 20000 && dof7_group.status() != axis::GroupStatus::standby;
             ++guard)
        {
            dof7_group.cycle();
            if (dof7_group.status() == axis::GroupStatus::errorstop)
                return fail("7dof pose window approach errorstop");
        }
        if (dof7_group.status() != axis::GroupStatus::standby)
            return fail("7dof pose window approach timeout");

        double r0 = 0.0, p0 = 0.0, y0 = 0.0;
        geom::extract_rpy(serial_target.rotation, r0, p0, y0);
        axis::GroupCommand w1{};
        w1.coord_system = axis::CoordSystem::mcs;
        w1.interpolation_space = axis::InterpolationSpace::cartesian;
        w1.target.size = 6;
        w1.target.value[0] = serial_target.position[0] + 0.04;
        w1.target.value[1] = serial_target.position[1] - 0.03;
        w1.target.value[2] = serial_target.position[2] + 0.02;
        w1.target.value[3] = r0 + 0.05;
        w1.target.value[4] = p0 - 0.03;
        w1.target.value[5] = y0 + 0.04;
        w1.velocity = 1e-5;
        w1.acceleration = 1e-6;
        w1.deceleration = 1e-6;
        w1.jerk = 1e-6;
        if (!dof7_group.submit_linear(w1))
            return fail("7dof pose window seg1");
        dof7_group.cycle();
        axis::GroupCommand w2 = w1;
        w2.target.value[0] = serial_target.position[0] + 0.02;
        w2.target.value[1] = serial_target.position[1] + 0.04;
        w2.target.value[2] = serial_target.position[2] - 0.02;
        w2.target.value[3] = r0 - 0.03;
        w2.target.value[4] = p0 + 0.04;
        w2.target.value[5] = y0 - 0.02;
        w2.buffer_mode = axis::BufferMode::blending_high;
        w2.transition_mode = axis::TransitionMode::max_corner_deviation;
        w2.transition_parameter = 0.008;
        if (!dof7_group.submit_linear(w2))
            return fail("7dof pose window seg2");
    }
    const auto spatial_arc = geom::make_spatial_arc_center(
        {1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, true);
    if (!spatial_arc)
    {
        return fail("spatial arc setup");
    }
    geom::Vec3 spatial_sample{};
    axis::CartesianTwist frozen_twist{};

    // Step 4 (KB-108): T6 MasterTrackingFilter + T11a InputShaper1D + T11b
    // PitchErrorTable & BacklashCompensator1D in the frozen zero-alloc window.
    exec::MasterTrackingFilter step4_master_filter;
    {
        exec::MasterFilterConfig mf_cfg{};
        mf_cfg.mode = exec::MasterFilterMode::alpha_beta_gamma;
        mf_cfg.pole_radius = 0.8;
        mf_cfg.lead_cycles = 1.0;
        mf_cfg.modulo_period = 360.0;
        if (step4_master_filter.configure(mf_cfg) != rt::ErrorCode::ok ||
            step4_master_filter.prime(0.0, 0.5, 0.0) != rt::ErrorCode::ok)
        {
            return fail("step4 master filter setup");
        }
    }
    static stream::InputShaper1D step4_shaper;
    {
        stream::InputShaperConfig sh_cfg{};
        sh_cfg.mode_count = 2;
        sh_cfg.mode[0] = {stream::InputShaperType::zvd, 0.031, 0.08, 0.05};
        sh_cfg.mode[1] = {stream::InputShaperType::ei, 0.083, 0.05, 0.05};
        if (step4_shaper.configure(sh_cfg) != rt::ErrorCode::ok ||
            step4_shaper.prime(0.0) != rt::ErrorCode::ok)
        {
            return fail("step4 input shaper setup");
        }
    }
    static exec::PitchErrorTable step4_pitch;
    {
        exec::PitchErrorPoint pts[16]{};
        for (std::size_t k = 0; k < 16; ++k)
        {
            pts[k] = {static_cast<double>(k) * 10.0 - 50.0,
                      0.02 * std::sin(static_cast<double>(k) * 0.4)};
        }
        if (step4_pitch.build(pts, 16, exec::PitchInterpolationMode::pchip) != rt::ErrorCode::ok)
        {
            return fail("step4 pitch error table setup");
        }
    }
    exec::BacklashCompensator1D step4_backlash;
    if (step4_backlash.configure({0.02, 0.002, 20, exec::BacklashBias::symmetric}) !=
            rt::ErrorCode::ok ||
        step4_backlash.prime(0.0, 1) != rt::ErrorCode::ok)
    {
        return fail("step4 backlash setup");
    }
    exec::MasterFilterState step4_mf_out{};
    otg::State1D step4_shaper_out{};
    otg::State1D step4_backlash_out{};
    otg::State1D step4_pitch_inv_out{};
    bool step4_all_ok = true;

    // Step 5 (Y7b2b / KB-109): bound-companion SCARA Cartesian LINE aborting
    // takeover (both submit planning/replay and cycle execution) in the frozen
    // zero-allocation window.
    const kin::Scara step5_scara(0.65, 0.50, true);
    const kin::ScaraDifferential step5_scara_diff(0.65, 0.50, true);
    static axis::AxisModel step5_axes[3];
    static axis::AxisGroup step5_group;
    for (std::size_t k = 0; k < 3; ++k)
    {
        axis::MotionLimits ml{};
        ml.max_velocity = k < 2 ? 0.075 : 0.032;
        ml.max_acceleration = k < 2 ? 0.013 : 0.006;
        ml.max_deceleration = k < 2 ? 0.015 : 0.007;
        ml.max_jerk = k < 2 ? 0.009 : 0.0045;
        ml.min_position = k < 2 ? -3.1 : -1.2;
        ml.max_position = k < 2 ? 3.1 : 1.2;
        ml.min_position_enabled = true;
        ml.max_position_enabled = true;
        if (step5_axes[k].configure_limits(ml) != rt::ErrorCode::ok ||
            step5_axes[k].set_power(true) != rt::ErrorCode::ok)
        {
            return fail("step5 axis limits/power setup");
        }
        step5_group.add_axis(step5_axes[k]);
    }
    step5_group.enable();
    if (step5_group.set_kinematics(&step5_scara, 0.10) != rt::ErrorCode::ok ||
        step5_group.set_translation_path_differential(&step5_scara_diff) != rt::ErrorCode::ok)
    {
        return fail("step5 scara companion setup");
    }
    geom::Vec3 step5_p0{};
    {
        axis::GroupCommand approach{};
        approach.target.size = 3;
        approach.target.value[0] = 0.25;
        approach.target.value[1] = 1.10;
        approach.target.value[2] = 0.0;
        approach.velocity = 0.05;
        approach.acceleration = 0.01;
        approach.deceleration = 0.01;
        approach.jerk = 0.008;
        if (!step5_group.submit_linear(approach))
        {
            return fail("step5 approach submit");
        }
        for (int g = 0; g < 2000 && step5_group.status() != axis::GroupStatus::standby; ++g)
        {
            step5_group.cycle();
        }
        if (step5_group.status() != axis::GroupStatus::standby)
        {
            return fail("step5 approach standby");
        }
        const double q0[3] = {
            step5_axes[0].snapshot().command_position,
            step5_axes[1].snapshot().command_position,
            step5_axes[2].snapshot().command_position};
        step5_scara.forward(q0, 3, step5_p0);
        axis::GroupCommand leg0{};
        leg0.target.size = 3;
        leg0.target.value[0] = step5_p0.x - 0.28;
        leg0.target.value[1] = step5_p0.y + 0.24;
        leg0.target.value[2] = 0.15;
        leg0.velocity = 0.018;
        leg0.acceleration = 0.0035;
        leg0.deceleration = 0.0042;
        leg0.jerk = 0.0022;
        leg0.coord_system = axis::CoordSystem::mcs;
        leg0.interpolation_space = axis::InterpolationSpace::cartesian;
        if (!step5_group.submit_linear(leg0))
        {
            return fail("step5 leg0 submit");
        }
        for (int g = 0; g < 14; ++g)
        {
            step5_group.cycle();
        }
    }
    bool step5_activated = false;
    bool step5_all_ok = true;

    // KB-115: single-axis CiA402 coordinator per-cycle staging, 16-bit statusword
    // decoding, and FeedbackGuard glitch hold in the frozen zero-alloc window.
    static axis::AxisModel cia402_coord_axis;
    static adapters::Cia402AxisCoordinator cia402_coord;
    static adapters::Cia402ProcessTraceRecord cia402_trace_pair[2];
    static adapters::Cia402StaticPdoMapper cia402_mapper;
    static adapters::DcPhaseServo cia402_dc_servo;
    static adapters::FieldbusCycleMonitor cia402_cycle_monitor;
    {
        if (cia402_dc_servo.configure(adapters::DcPhaseServoConfig{}) != rt::ErrorCode::ok ||
            cia402_cycle_monitor.configure(adapters::FieldbusCycleMonitorConfig{}) !=
                rt::ErrorCode::ok)
        {
            return fail("cia402 dc sync configure");
        }
    }
    {
        adapters::Cia402StaticDriveProfile prof{};
        prof.config_version = 1U;
        prof.vendor_id = 0x100U;
        prof.product_code = 0x402U;
        prof.min_revision = 1U;
        prof.max_revision = 1U;
        prof.expected_dc_cycle_ns = 1000000U;
        prof.reference_counts_per_motor_rev = 1000U;
        prof.gear_motor_revolutions = 1U;
        prof.gear_shaft_revolutions = 1U;
        prof.engineering_units_per_shaft_rev = 10.0;
        prof.scale = {100.0, 0};
        prof.mode_display_source = adapters::Cia402ModeDisplaySource::tx_pdo;
        prof.assigned_rx_pdo = 0x1702U;
        prof.rx_byte_length = 7U;
        prof.rx_entry_count = 3U;
        prof.rx_entries[0] = {adapters::Cia402ObjControlword, 0U, 16U, 0U};
        prof.rx_entries[1] = {adapters::Cia402ObjTargetPosition, 0U, 32U, 2U};
        prof.rx_entries[2] = {adapters::Cia402ObjModeOperation, 0U, 8U, 6U};
        prof.assigned_tx_pdo = 0x1B02U;
        prof.tx_byte_length = 7U;
        prof.tx_entry_count = 3U;
        prof.tx_entries[0] = {adapters::Cia402ObjStatusword, 0U, 16U, 0U};
        prof.tx_entries[1] = {adapters::Cia402ObjActualPosition, 0U, 32U, 2U};
        prof.tx_entries[2] = {adapters::Cia402ObjModeDisplay, 0U, 8U, 6U};
        adapters::Cia402SlaveReadback rb{};
        rb.vendor_id = prof.vendor_id;
        rb.product_code = prof.product_code;
        rb.revision = 1U;
        rb.dc_sync0_enabled = true;
        rb.dc_cycle_ns = 1000000U;
        rb.reference_counts_per_motor_rev = 1000U;
        rb.gear_motor_revolutions = 1U;
        rb.gear_shaft_revolutions = 1U;
        rb.assigned_rx_pdo = prof.assigned_rx_pdo;
        rb.rx_byte_length = prof.rx_byte_length;
        rb.rx_entry_count = prof.rx_entry_count;
        std::memcpy(rb.rx_entries, prof.rx_entries, sizeof(prof.rx_entries));
        rb.assigned_tx_pdo = prof.assigned_tx_pdo;
        rb.tx_byte_length = prof.tx_byte_length;
        rb.tx_entry_count = prof.tx_entry_count;
        std::memcpy(rb.tx_entries, prof.tx_entries, sizeof(prof.tx_entries));
        rb.mode_display_valid = true;
        rb.mode_display_6061 = adapters::Cia402ModeCsp;
        if (cia402_mapper.admit(prof, rb) != rt::ErrorCode::ok)
        {
            return fail("cia402 static mapper admit");
        }
    }
    cia402_coord_axis.set_power_feedback(false);
    {
        adapters::Cia402CoordinatorConfig coord_cfg{};
        coord_cfg.scale = {100.0, 0};
        coord_cfg.guard.max_position_step = 1.0;
        coord_cfg.guard.max_consecutive_rejects = 2U;
        coord_cfg.confirm_timeout_cycles = 2U;
        if (cia402_coord.configure(coord_cfg) != rt::ErrorCode::ok)
        {
            return fail("cia402 coordinator configure");
        }
        adapters::Cia402CycleSample init_sample{};
        init_sample.has_sequence = true;
        init_sample.sequence = 1U;
        init_sample.raw_position_counts = 0;
        init_sample.statusword = 0x1637U;
        if (cia402_coord
                .step(cia402_coord_axis, init_sample, adapters::Cia402CoordinatorRequest::enable)
                .outcome != adapters::Cia402StepOutcome::aligned)
        {
            return fail("cia402 coordinator initial alignment");
        }
    }

    // KB-120: dual-topology Cia402FieldbusBridge (in-process direct + X5
    // ServoIpcRegion<8> lockstep) and touch-probe latch unpack/verify in the
    // frozen zero-allocation window. Keep large objects static for MSVC 1 MB stack.
    static adapters::Cia402StaticDriveProfile kb120_profile{};
    static adapters::Cia402StaticPdoMapper kb120_mapper;
    static A2Sv660nSim kb120_direct_sim{};
    static A2Sv660nSim kb120_ipc_sim{};
    static adapters::Cia402FieldbusBridge kb120_direct_bridge;
    static adapters::Cia402FieldbusBridge kb120_ipc_bridge;
    static adapters::ipc::ServoIpcRegion<8> kb120_ipc_region{};
    static adapters::Cia402IpcControlChannel kb125_ctrl_channel{};
    static axis::AxisModel kb120_direct_axis;
    static axis::AxisModel kb120_ipc_exec_axis;
    static axis::AxisModel kb120_ipc_bus_axis;
    static adapters::Cia402BridgeStepResult kb120_direct_res{};
    static adapters::Cia402BridgeStepResult kb120_ipc_res{};
    const adapters::Cia402IpcOwners kb120_owners{};
    {
        kb120_profile = {};
        kb120_profile.config_version = 20261214U;
        kb120_profile.vendor_id = 0x00100000U;
        kb120_profile.product_code = 0x000C0108U;
        kb120_profile.min_revision = 0x00010000U;
        kb120_profile.max_revision = 0x0001FFFFU;
        kb120_profile.expected_dc_cycle_ns = 1000000U;
        kb120_profile.reference_counts_per_motor_rev = 131072U;
        kb120_profile.gear_motor_revolutions = 5U;
        kb120_profile.gear_shaft_revolutions = 1U;
        kb120_profile.engineering_units_per_shaft_rev = 10.0;
        kb120_profile.expected_polarity = adapters::Cia402PolarityPositionInvertBit;
        kb120_profile.scale = {-65536.0, 1000};
        kb120_profile.mode_display_source = adapters::Cia402ModeDisplaySource::tx_pdo;
        kb120_profile.assigned_rx_pdo = 0x1702U;
        kb120_profile.rx_byte_length = 19U;
        kb120_profile.rx_entry_count = 7U;
        kb120_profile.rx_entries[0] = {adapters::Cia402ObjControlword, 0U, 16U, 0U};
        kb120_profile.rx_entries[1] = {adapters::Cia402ObjTargetPosition, 0U, 32U, 2U};
        kb120_profile.rx_entries[2] = {0x60FFU, 0U, 32U, 6U};
        kb120_profile.rx_entries[3] = {0x6071U, 0U, 16U, 10U};
        kb120_profile.rx_entries[4] = {adapters::Cia402ObjModeOperation, 0U, 8U, 12U};
        kb120_profile.rx_entries[5] = {adapters::Cia402ObjTouchProbeFunction, 0U, 16U, 13U};
        kb120_profile.rx_entries[6] = {0x607FU, 0U, 32U, 15U};
        kb120_profile.use_rx_default_bytes = true;
        (void)adapters::write_pdo_le_u32(kb120_profile.rx_default_bytes, 19U, 15U, 0x00112233U);
        kb120_profile.assigned_tx_pdo = 0x1B02U;
        kb120_profile.tx_byte_length = 25U;
        kb120_profile.tx_entry_count = 9U;
        kb120_profile.tx_entries[0] = {0x603FU, 0U, 16U, 0U};
        kb120_profile.tx_entries[1] = {adapters::Cia402ObjStatusword, 0U, 16U, 2U};
        kb120_profile.tx_entries[2] = {adapters::Cia402ObjActualPosition, 0U, 32U, 4U};
        kb120_profile.tx_entries[3] = {0x6077U, 0U, 16U, 8U};
        kb120_profile.tx_entries[4] = {0x60F4U, 0U, 32U, 10U};
        kb120_profile.tx_entries[5] = {adapters::Cia402ObjModeDisplay, 0U, 8U, 14U};
        kb120_profile.tx_entries[6] = {adapters::Cia402ObjTouchProbeStatus, 0U, 16U, 15U};
        kb120_profile.tx_entries[7] = {adapters::Cia402ObjTouchProbePos1Pos, 0U, 32U, 17U};
        kb120_profile.tx_entries[8] = {0x60FDU, 0U, 32U, 21U};

        adapters::Cia402SlaveReadback rb{};
        rb.vendor_id = kb120_profile.vendor_id;
        rb.product_code = kb120_profile.product_code;
        rb.revision = kb120_profile.min_revision;
        rb.dc_sync0_enabled = true;
        rb.dc_cycle_ns = kb120_profile.expected_dc_cycle_ns;
        rb.reference_counts_per_motor_rev = kb120_profile.reference_counts_per_motor_rev;
        rb.gear_motor_revolutions = kb120_profile.gear_motor_revolutions;
        rb.gear_shaft_revolutions = kb120_profile.gear_shaft_revolutions;
        rb.polarity = kb120_profile.expected_polarity;
        rb.assigned_rx_pdo = kb120_profile.assigned_rx_pdo;
        rb.rx_byte_length = kb120_profile.rx_byte_length;
        rb.rx_entry_count = kb120_profile.rx_entry_count;
        std::memcpy(rb.rx_entries, kb120_profile.rx_entries, sizeof(kb120_profile.rx_entries));
        rb.assigned_tx_pdo = kb120_profile.assigned_tx_pdo;
        rb.tx_byte_length = kb120_profile.tx_byte_length;
        rb.tx_entry_count = kb120_profile.tx_entry_count;
        std::memcpy(rb.tx_entries, kb120_profile.tx_entries, sizeof(kb120_profile.tx_entries));
        rb.requested_mode_6060 = adapters::Cia402ModeCsp;
        rb.mode_display_valid = true;
        rb.mode_display_6061 = adapters::Cia402ModeCsp;
        if (kb120_mapper.admit(kb120_profile, rb) != rt::ErrorCode::ok)
        {
            return fail("kb120 mapper admit");
        }

        kb120_direct_sim.reset();
        kb120_ipc_sim.reset();
        kb120_direct_axis.set_power_feedback(false);
        kb120_ipc_exec_axis.set_power_feedback(false);
        kb120_ipc_bus_axis.set_power_feedback(false);

        adapters::Cia402FieldbusBridgeConfig dcfg{};
        dcfg.mapper = &kb120_mapper;
        dcfg.profile = &kb120_profile;
        dcfg.coordinator.scale = kb120_profile.scale;
        dcfg.coordinator.guard.max_position_step = 4.0;
        dcfg.coordinator.guard.max_consecutive_rejects = 2U;
        dcfg.coordinator.confirm_timeout_cycles = 2U;
        dcfg.exchange_fn = &A2Sv660nSim::exchange_cb;
        dcfg.exchange_ctx = &kb120_direct_sim;
        dcfg.expected_wkc = 2U;
        dcfg.max_ipc_starvation_cycles = 3U;

        adapters::Cia402FieldbusBridgeConfig icfg = dcfg;
        icfg.exchange_ctx = &kb120_ipc_sim;
        kb125_ctrl_channel.reset();
        if (kb120_direct_bridge.configure(dcfg) != rt::ErrorCode::ok ||
            kb120_ipc_bridge.configure(icfg) != rt::ErrorCode::ok ||
            !kb120_ipc_region.initialize(1U, 1000000ULL, 1ULL) ||
            !adapters::Cia402FieldbusBridge::claim_ipc_bus_owners(kb120_ipc_region, kb120_owners) ||
            !adapters::Cia402FieldbusBridge::claim_ipc_executor_owners(kb120_ipc_region,
                                                                       kb120_owners) ||
            !kb125_ctrl_channel.claim_executor(
                adapters::Cia402IpcControlChannel::DefaultExecutorOwner) ||
            !kb125_ctrl_channel.claim_bus(adapters::Cia402IpcControlChannel::DefaultBusOwner) ||
            !kb120_ipc_region.transition(adapters::ipc::TransportState::priming,
                                         adapters::ipc::TransportState::running))
        {
            return fail("kb120 bridge/ipc setup");
        }
    }

    // ---- Frozen window: any heap allocation is a defect -----------------
    g_frozen_allocations = 0;
    g_frozen = true;
    for (long long i = 0; i < frozen_cycles; ++i)
    {
        {
            adapters::Cia402BridgeCommand kb120_cmd{};
            kb120_cmd.request = adapters::Cia402BridgeRequest::enable;
            kb120_cmd.has_target = (i >= 4LL);
            kb120_cmd.target_position = 0.25 * std::sin(0.01 * static_cast<double>(i));
            kb120_cmd.probe_function_60b8 = 0x0011U;
            if (kb120_direct_bridge.step_direct(kb120_direct_axis, kb120_cmd, kb120_direct_res) !=
                    rt::ErrorCode::ok ||
                kb120_ipc_bridge.step_ipc_lockstep(kb120_ipc_region, kb125_ctrl_channel,
                                                   kb120_ipc_exec_axis, kb120_ipc_bus_axis,
                                                   kb120_cmd, kb120_ipc_res, kb120_owners) !=
                    rt::ErrorCode::ok ||
                !kb120_direct_res.transport_ok || !kb120_direct_res.sample_valid ||
                !kb120_direct_res.has_error_code_603f ||
                kb120_direct_res.error_code_603f != 0x7300U ||
                !kb120_ipc_res.has_error_code_603f || kb120_ipc_res.error_code_603f != 0x7300U ||
                adapters::read_pdo_le_u32(kb120_ipc_res.trace.rx_bytes, 19U, 15U).value() !=
                    0x00112233U ||
                !adapters::compare_pdo_traces(&kb120_direct_res.trace, 1U, &kb120_ipc_res.trace,
                                              1U)
                     .matched)
            {
                g_frozen = false;
                return fail("kb120/kb125 fieldbus bridge frozen direct/ipc lockstep");
            }
            adapters::Cia402TouchProbeSample probe_sample{};
            adapters::Cia402ProbeVerifyResult probe_verify{};
            const double expected_probe_pos =
                kb120_profile.scale.decode(kb120_direct_res.touch_probe.pos_latch_60ba).value();
            if (adapters::unpack_touch_probe_tx(
                    kb120_profile, kb120_direct_res.trace.tx_bytes,
                    static_cast<std::size_t>(kb120_direct_res.trace.tx_length),
                    probe_sample) != rt::ErrorCode::ok ||
                !probe_sample.pos_edge_latched ||
                adapters::verify_probe_latch_capture(probe_sample.pos_latch_60ba,
                                                     expected_probe_pos, kb120_profile.scale, 0,
                                                     1e-6, 1, probe_verify) != rt::ErrorCode::ok ||
                !probe_verify.within_tolerance)
            {
                g_frozen = false;
                return fail("kb120 touch probe frozen unpack/verify");
            }
        }
        {
            adapters::Cia402CycleSample coord_sample{};
            coord_sample.has_sequence = true;
            coord_sample.sequence = static_cast<std::uint64_t>(i) + 2U;
            coord_sample.statusword = 0x1637U;
            coord_sample.stationary = false;
            if ((i & 1LL) == 0)
            {
                coord_sample.raw_position_counts = 0;
                if ((!cia402_coord.has_staged_target() &&
                     cia402_coord.stage_target(cia402_coord_axis, 0.05) != rt::ErrorCode::ok) ||
                    cia402_coord.step(cia402_coord_axis, coord_sample).outcome !=
                        adapters::Cia402StepOutcome::sent)
                {
                    g_frozen = false;
                    return fail("cia402 coordinator frozen sent");
                }
            }
            else
            {
                if (cia402_coord.stage_target(cia402_coord_axis, 0.0) != rt::ErrorCode::ok)
                {
                    g_frozen = false;
                    return fail("cia402 coordinator frozen stage before glitch");
                }
                coord_sample.raw_position_counts = 500; // 5.0 > max_position_step (1.0) -> held
                if (cia402_coord.step(cia402_coord_axis, coord_sample).outcome !=
                    adapters::Cia402StepOutcome::held)
                {
                    g_frozen = false;
                    return fail("cia402 coordinator frozen held");
                }
            }
            cia402_trace_pair[0].cycle = coord_sample.sequence;
            cia402_trace_pair[0].has_sequence = true;
            cia402_trace_pair[0].sequence = coord_sample.sequence;
            cia402_trace_pair[0].tx_length = 6U;
            (void)adapters::write_pdo_le_u16(cia402_trace_pair[0].tx_bytes, 6U, 0U, 0x1637U);
            (void)adapters::write_pdo_le_i32(cia402_trace_pair[0].tx_bytes, 6U, 2U,
                                             coord_sample.raw_position_counts);
            cia402_trace_pair[1] = cia402_trace_pair[0];
            if (!adapters::compare_pdo_traces(&cia402_trace_pair[0], 1U, &cia402_trace_pair[1], 1U)
                     .matched ||
                !adapters::compute_pdo_trace_digest(&cia402_trace_pair[0], 1U))
            {
                g_frozen = false;
                return fail("cia402 pdo replay frozen compare");
            }
            std::uint8_t mapped_tx[7] = {0x37U, 0x16U, 0U, 0U, 0U, 0U, 8U};
            std::uint8_t mapped_rx[7] = {};
            std::uint8_t mapped_rx_len = 0U;
            adapters::Cia402CycleSample mapped_sample{};
            if (cia402_mapper.unpack_tx(mapped_tx, 7U, mapped_sample) != rt::ErrorCode::ok ||
                cia402_mapper.pack_rx(0x000FU, 5, mapped_rx, 7U, mapped_rx_len) !=
                    rt::ErrorCode::ok)
            {
                g_frozen = false;
                return fail("cia402 static mapper frozen unpack/pack");
            }
            const std::int64_t sched_ns = (static_cast<std::int64_t>(i) + 1LL) * 1000000LL;
            const std::int64_t slave_dc_ns =
                1000000000000000000LL + sched_ns + ((i & 7LL) - 3LL) * 200LL;
            adapters::DcPhaseStepOutput dc_out{};
            if (cia402_dc_servo.step(true, slave_dc_ns, dc_out) != rt::ErrorCode::ok ||
                dc_out.next_period_ns <= 0)
            {
                g_frozen = false;
                return fail("cia402 dc servo frozen step");
            }
            adapters::FieldbusCycleSample mon_sample{};
            mon_sample.scheduled_wakeup_ns = sched_ns;
            mon_sample.actual_wakeup_ns = sched_ns + ((i & 3LL) - 1LL) * 500LL;
            mon_sample.io_duration_ns = 45000LL;
            mon_sample.cycle_total_ns = 120000LL;
            mon_sample.dc_valid = true;
            mon_sample.dc_phase_error_ns = dc_out.phase_error_ns;
            mon_sample.observed_wkc = 3U;
            mon_sample.planning_starved = false;
            if (cia402_cycle_monitor.record(mon_sample) != rt::ErrorCode::ok ||
                !cia402_cycle_monitor.passes_timing_gate(10000LL, 10000LL))
            {
                g_frozen = false;
                return fail("cia402 dc monitor frozen record");
            }
        }
        if (feedback_guard.apply(master, (i & 1LL) != 0 ? guard_glitch : guard_clean) !=
            rt::ErrorCode::ok)
        {
            g_frozen = false;
            return fail("feedback guard frozen apply");
        }
        master.cycle();
        slave.cycle();
        group.cycle();
        circle_group.cycle();
        jog_group.cycle();
        dof7_group.cycle();
        dof7_group.read_cartesian_twist(
            axis::CoordSystem::mcs, axis::PositionSource::command, frozen_twist);
        spatial_sample = geom::sample(
            spatial_arc.value(),
            spatial_arc.value().length * (static_cast<double>(i & 1023) / 1024.0));
        jog.call();
        homing_axis.cycle();
        step_block.call();
        flying.call();
        read_position.call();
        read_velocity.call();
        read_acceleration.call();
        read_motion.call();
        read_limits.call();
        adapters::ServoSetpoints feetech_setpoints{};
        feetech_setpoints.position =
            static_cast<double>(i & 4095) * adapters::FeetechConfig::RadiansPerCount;
        feetech_servo.write_setpoints(feetech_setpoints);
        feetech.build_cycle(feetech_write, feetech_read);
        feetech_sim.exchange(feetech_write, feetech_read, feetech_responses, 2);
        feetech.begin_feedback_cycle();
        for (const auto &response : feetech_responses)
            feetech.consume(response);
        feetech.end_feedback_cycle();
        serial_status =
            serial_chain.solve(serial_target, serial_seed, 0.25, serial_options, serial_output);
        serial_best =
            serial_chain.solve_best_effort(serial_target, serial_seed, 0.25, serial_options);
        topp_sample = plan::sample_topp_joint_state(
            topp_path, topp_vp,
            rt::CycleTick::from_cycles(i % (topp_vp.quantized_cycles + 1)));
        if (step4_master_filter.update(std::fmod(0.5 * static_cast<double>(i), 360.0),
                                       step4_mf_out) != rt::ErrorCode::ok)
        {
            step4_all_ok = false;
        }
        if (step4_shaper.step({std::sin(0.01 * static_cast<double>(i)), 0.01, 0.0},
                              step4_shaper_out) != rt::ErrorCode::ok)
        {
            step4_all_ok = false;
        }
        const auto pitched_s = step4_pitch.compensate_state(step4_shaper_out);
        if (!pitched_s)
        {
            step4_all_ok = false;
        }
        else
        {
            const auto inv_s = step4_pitch.invert_state(pitched_s.value());
            if (!inv_s)
            {
                step4_all_ok = false;
            }
            else
            {
                step4_pitch_inv_out = inv_s.value();
            }
            if (step4_backlash.step(pitched_s.value(), step4_backlash_out) != rt::ErrorCode::ok)
            {
                step4_all_ok = false;
            }
        }
        // Step 5 frozen window: exercise Cartesian takeover submit (planning +
        // replay) periodically plus continuous cycle execution with 0 heap allocs.
        if (i == 0 || (i % 60 == 0 && i < 600))
        {
            const bool to_alt = ((i / 60) % 2) == 0;
            axis::GroupCommand step5_abort{};
            step5_abort.target.size = 3;
            step5_abort.target.value[0] = to_alt ? (step5_p0.x - 0.24) : step5_p0.x;
            step5_abort.target.value[1] = to_alt ? (step5_p0.y - 0.08) : (step5_p0.y + 0.18);
            step5_abort.target.value[2] = to_alt ? 0.08 : -0.04;
            step5_abort.velocity = 0.018;
            step5_abort.acceleration = 0.0035;
            step5_abort.deceleration = 0.0042;
            step5_abort.jerk = 0.0022;
            step5_abort.coord_system = axis::CoordSystem::mcs;
            step5_abort.interpolation_space = axis::InterpolationSpace::cartesian;
            step5_abort.buffer_mode = axis::BufferMode::aborting;
            if (!step5_group.submit_linear(step5_abort))
            {
                step5_all_ok = false;
            }
            if (step5_group.cartesian_connector_active())
            {
                step5_activated = true;
            }
        }
        step5_group.cycle();
        if (step5_group.status() == axis::GroupStatus::errorstop)
        {
            step5_all_ok = false;
        }
    }
    g_frozen = false;

    if (!step4_all_ok || !step5_all_ok || !step5_activated)
    {
        return fail("step4/step5 frozen cycle operator failed");
    }
    if (!std::isfinite(topp_sample.position.x) || !std::isfinite(spatial_sample.x) ||
        !std::isfinite(frozen_twist.linear.x) || !std::isfinite(step4_mf_out.position) ||
        !std::isfinite(step4_shaper_out.position) || !std::isfinite(step4_pitch_inv_out.position) ||
        !std::isfinite(step4_backlash_out.position) ||
        dof7_group.status() == axis::GroupStatus::errorstop)
    {
        return fail("topp/y5/step4 frozen sample");
    }

    if (g_frozen_allocations != 0)
    {
        std::printf("FAIL frozen cycle path allocated %llu time(s)\n", g_frozen_allocations);
        return 1;
    }
    if (serial_status != rt::ErrorCode::ok || serial_best.code != rt::ErrorCode::ok)
    {
        return fail("serial chain frozen solve");
    }

    // Sanity: the guard itself works (an allocation while frozen is counted).
    // The probe calls ::operator new directly: C++14 allocation elision only
    // applies to new/delete *expressions*, and clang at -O2 really does elide
    // a paired `new int`/`delete`, which silently disarmed this self-check on
    // the Linux clang lane. A direct call is an ordinary function call and
    // cannot be elided.
    g_frozen = true;
    void *probe = ::operator new(sizeof(int));
    g_frozen = false;
    ::operator delete(probe);
    if (g_frozen_allocations != 1)
    {
        return fail("allocation guard self-check");
    }

    std::printf("PASS a2 alloc guard (%lld frozen cycles, zero allocations)\n", frozen_cycles);
    return 0;
}
