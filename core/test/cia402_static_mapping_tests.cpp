#include "adapters/cia402_static_mapping.h"

#include <array>
#include <cstdio>
#include <cstring>

namespace
{
using namespace plcopen::core;
using adapters::Cia402AxisCoordinator;
using adapters::Cia402CoordinatorConfig;
using adapters::Cia402CoordinatorRequest;
using adapters::Cia402CycleSample;
using adapters::Cia402MappingFault;
using adapters::Cia402ModeCsp;
using adapters::Cia402ModeDisplaySource;
using adapters::Cia402ObjActualPosition;
using adapters::Cia402ObjControlword;
using adapters::Cia402ObjErrorCode;
using adapters::Cia402ObjModeDisplay;
using adapters::Cia402ObjModeOperation;
using adapters::Cia402ObjPadding;
using adapters::Cia402ObjStatusword;
using adapters::Cia402ObjTargetPosition;
using adapters::Cia402PolarityPositionInvertBit;
using adapters::Cia402ProcessTraceRecord;
using adapters::Cia402SlaveReadback;
using adapters::Cia402StaticDriveProfile;
using adapters::Cia402StaticPdoMapper;
using adapters::Cia402StepOutcome;
using adapters::compare_pdo_traces;
using adapters::read_pdo_i8;
using adapters::read_pdo_le_i16;
using adapters::read_pdo_le_i32;
using adapters::read_pdo_le_u16;
using adapters::read_pdo_le_u32;
using adapters::validate_drive_profile;
using adapters::verify_static_drive_admission;
using adapters::write_pdo_i8;
using adapters::write_pdo_le_i16;
using adapters::write_pdo_le_i32;
using adapters::write_pdo_le_u16;
using adapters::write_pdo_le_u32;

int fail(const char *reason)
{
    std::printf("FAIL KB-117 %s\n", reason);
    return 1;
}

// Fixture 1: F2 minimal 6/6-byte CSP layout with verified SDO 0x6061 readback.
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

// Fixture 2: Inovance SV660N Advanced User Guide p.417 fixed PDO 0x1702 (19B Rx) /
// 0x1B02 (25B Tx) containing inline 0x6060 / 0x6061 mode pair.
// Product code 0x000C0108 is used ONLY as a test-fixture value so conflict
// against appendix p.520 0x000C010D can be explicitly tested.
Cia402StaticDriveProfile make_sv660n_1702_1b02_fixture()
{
    Cia402StaticDriveProfile p{};
    p.config_version = 20261213U;
    p.vendor_id = 0x00100000U;
    p.product_code = 0x000C0108U;
    p.min_revision = 0x00010000U;
    p.max_revision = 0x0001FFFFU;
    p.expected_dc_cycle_ns = 1000000U; // 1 ms = 8 * 125 us
    p.reference_counts_per_motor_rev = 131072U;
    p.gear_motor_revolutions = 5U;
    p.gear_shaft_revolutions = 1U;
    p.engineering_units_per_shaft_rev = 10.0; // 10 mm/rev ballscrew -> 65536 counts/mm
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
    p.rx_entries[5] = {0x60B8U, 0x00U, 16U, 13U};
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
    p.tx_entries[6] = {0x60B9U, 0x00U, 16U, 15U};
    p.tx_entries[7] = {0x60BAU, 0x00U, 32U, 17U};
    p.tx_entries[8] = {0x60FDU, 0x00U, 32U, 21U};
    return p;
}

Cia402SlaveReadback matching_readback(const Cia402StaticDriveProfile &p)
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

int check_profile_validation()
{
    const auto f2 = make_f2_minimal_profile();
    const auto sv660 = make_sv660n_1702_1b02_fixture();
    if (validate_drive_profile(f2) != rt::ErrorCode::ok ||
        validate_drive_profile(sv660) != rt::ErrorCode::ok)
    {
        return fail("valid F2 6/6 and SV660N 19/25 profiles rejected");
    }
    {
        Cia402StaticPdoMapper f2_mapper;
        if (f2_mapper.admit(f2, matching_readback(f2)) != rt::ErrorCode::ok ||
            !f2_mapper.admitted() || f2_mapper.config_version() != 1U)
        {
            return fail("F2 6/6 positive admission failed");
        }
    }

    // Explicit padding object (0x0000) filling a gap must be accepted.
    {
        auto padded = f2;
        padded.rx_byte_length = 8U;
        padded.rx_entry_count = 3U;
        padded.rx_entries[2] = {Cia402ObjPadding, 0x00U, 16U, 6U};
        if (validate_drive_profile(padded) != rt::ErrorCode::ok)
        {
            return fail("explicit byte-aligned padding entry rejected");
        }
    }

    // SV660N 0x1701/0x1B01 (12/28B without 0x6061 in TxPDO) must fail when configured
    // as tx_pdo mode_display_source.
    {
        auto no_mode_pdo = sv660;
        no_mode_pdo.assigned_rx_pdo = 0x1701U;
        no_mode_pdo.rx_byte_length = 12U;
        no_mode_pdo.rx_entry_count = 4U;
        no_mode_pdo.rx_entries[0] = {Cia402ObjControlword, 0x00U, 16U, 0U};
        no_mode_pdo.rx_entries[1] = {Cia402ObjTargetPosition, 0x00U, 32U, 2U};
        no_mode_pdo.rx_entries[2] = {0x60B8U, 0x00U, 16U, 6U};
        no_mode_pdo.rx_entries[3] = {0x60FEU, 0x01U, 32U, 8U};
        no_mode_pdo.assigned_tx_pdo = 0x1B01U;
        no_mode_pdo.tx_byte_length = 28U;
        no_mode_pdo.tx_entry_count = 9U;
        no_mode_pdo.tx_entries[0] = {0x603FU, 0x00U, 16U, 0U};
        no_mode_pdo.tx_entries[1] = {Cia402ObjStatusword, 0x00U, 16U, 2U};
        no_mode_pdo.tx_entries[2] = {Cia402ObjActualPosition, 0x00U, 32U, 4U};
        no_mode_pdo.tx_entries[3] = {0x6077U, 0x00U, 16U, 8U};
        no_mode_pdo.tx_entries[4] = {0x60F4U, 0x00U, 32U, 10U};
        no_mode_pdo.tx_entries[5] = {0x60B9U, 0x00U, 16U, 14U};
        no_mode_pdo.tx_entries[6] = {0x60BAU, 0x00U, 32U, 16U};
        no_mode_pdo.tx_entries[7] = {0x60BBU, 0x00U, 32U, 20U};
        no_mode_pdo.tx_entries[8] = {0x60FDU, 0x00U, 32U, 24U};
        Cia402StaticPdoMapper rejected_mapper;
        if (validate_drive_profile(no_mode_pdo) != rt::ErrorCode::invalid_argument ||
            rejected_mapper.admit(no_mode_pdo, matching_readback(no_mode_pdo)) !=
                rt::ErrorCode::invalid_argument ||
            rejected_mapper.admitted() || rejected_mapper.config_version() != 20261213U)
        {
            return fail("0x1B01 lacking inline 0x6061 accepted under tx_pdo mode source");
        }
    }

    // Overlapping bytes, unclosed byte gap, non-byte-aligned bit width, zero version,
    // inconsistent scale vs gear/polarity must all fail with invalid_argument.
    {
        auto overlap = f2;
        overlap.rx_entries[1].byte_offset = 1U;
        auto gap = f2;
        gap.rx_byte_length = 8U;
        auto bit_misaligned = f2;
        bit_misaligned.rx_entries[0].bit_length = 12U;
        auto zero_ver = f2;
        zero_ver.config_version = 0U;
        auto bad_scale_sign = sv660;
        bad_scale_sign.scale.counts_per_unit = 65536.0; // Polarity bit 7 is set -> must be negative!
        if (validate_drive_profile(overlap) != rt::ErrorCode::invalid_argument ||
            validate_drive_profile(gap) != rt::ErrorCode::invalid_argument ||
            validate_drive_profile(bit_misaligned) != rt::ErrorCode::invalid_argument ||
            validate_drive_profile(zero_ver) != rt::ErrorCode::invalid_argument ||
            validate_drive_profile(bad_scale_sign) != rt::ErrorCode::invalid_argument)
        {
            return fail("malformed profile accepted");
        }
    }

    // SPEC-8: tiny scale (< 5e-10) must strictly check sign equality and relative tolerance.
    {
        auto tiny_pos = f2;
        tiny_pos.reference_counts_per_motor_rev = 1U;
        tiny_pos.gear_motor_revolutions = 1U;
        tiny_pos.gear_shaft_revolutions = 1U;
        tiny_pos.engineering_units_per_shaft_rev = 1e12; // expected scale = +1e-12
        tiny_pos.expected_polarity = 0U;
        tiny_pos.scale = {1e-12, 0};
        if (validate_drive_profile(tiny_pos) != rt::ErrorCode::ok)
        {
            return fail("SPEC-8 valid tiny positive scale rejected");
        }

        auto tiny_wrong_sign = tiny_pos;
        tiny_wrong_sign.scale.counts_per_unit = -1e-12;
        auto tiny_relative_drift = tiny_pos;
        tiny_relative_drift.scale.counts_per_unit = 2e-12;
        auto tiny_neg_expected = tiny_pos;
        tiny_neg_expected.expected_polarity = Cia402PolarityPositionInvertBit;
        tiny_neg_expected.scale.counts_per_unit = -1e-12;
        auto tiny_neg_wrong_sign = tiny_neg_expected;
        tiny_neg_wrong_sign.scale.counts_per_unit = 1e-12;

        if (validate_drive_profile(tiny_wrong_sign) != rt::ErrorCode::invalid_argument ||
            validate_drive_profile(tiny_relative_drift) != rt::ErrorCode::invalid_argument ||
            validate_drive_profile(tiny_neg_expected) != rt::ErrorCode::ok ||
            validate_drive_profile(tiny_neg_wrong_sign) != rt::ErrorCode::invalid_argument)
        {
            return fail("SPEC-8 tiny scale sign flip or relative drift mishandled");
        }
    }
    return 0;
}

int check_seven_mismatch_rejections()
{
    const auto sv660 = make_sv660n_1702_1b02_fixture();
    const auto clean_rb = matching_readback(sv660);

    Cia402StaticPdoMapper mapper;
    std::uint8_t rx_buf[32] = {};
    std::uint8_t rx_len = 0U;
    if (mapper.admitted() ||
        mapper.pack_rx(0x000FU, 0, rx_buf, sizeof(rx_buf), rx_len) !=
            rt::ErrorCode::precondition_failed)
    {
        return fail("unadmitted mapper allowed pack_rx");
    }

    if (mapper.admit(sv660, clean_rb) != rt::ErrorCode::ok || !mapper.admitted() ||
        mapper.config_version() != 20261213U || mapper.last_fault() != Cia402MappingFault::none)
    {
        return fail("clean SV660N fixture admission failed");
    }

    // 1. invalid_profile
    {
        auto bad_prof = sv660;
        bad_prof.product_code = 0U;
        if (mapper.admit(bad_prof, clean_rb) != rt::ErrorCode::invalid_argument ||
            mapper.admitted() || mapper.last_fault() != Cia402MappingFault::invalid_profile)
        {
            return fail("mismatch 1: invalid_profile");
        }
    }

    // 2. identity_mismatch: SV660N manual p.317 (0x000C0108) vs appendix p.520 (0x000C010D)!
    {
        auto rb = clean_rb;
        rb.product_code = 0x000C010DU;
        const auto rep = verify_static_drive_admission(sv660, rb);
        if (rep.code != rt::ErrorCode::precondition_failed ||
            rep.fault != Cia402MappingFault::identity_mismatch)
        {
            return fail("mismatch 2: product_code conflict 0x000C0108 vs 0x000C010D not caught");
        }
    }

    // 3. revision_mismatch
    {
        auto rb = clean_rb;
        rb.revision = 0x00020000U;
        const auto rep = verify_static_drive_admission(sv660, rb);
        if (rep.code != rt::ErrorCode::precondition_failed ||
            rep.fault != Cia402MappingFault::revision_mismatch)
        {
            return fail("mismatch 3: revision_mismatch");
        }
    }

    // 4. dc_cycle_mismatch (not 1,000,000 ns or SYNC0 disabled)
    {
        auto rb_period = clean_rb;
        rb_period.dc_cycle_ns = 2000000U;
        auto rb_disabled = clean_rb;
        rb_disabled.dc_sync0_enabled = false;
        if (verify_static_drive_admission(sv660, rb_period).fault !=
                Cia402MappingFault::dc_cycle_mismatch ||
            verify_static_drive_admission(sv660, rb_disabled).fault !=
                Cia402MappingFault::dc_cycle_mismatch)
        {
            return fail("mismatch 4: dc_cycle_mismatch");
        }
    }

    // 5. scale_or_polarity_mismatch (electronic gear 0x6091 or polarity 0x607E mismatch)
    {
        auto rb_gear = clean_rb;
        rb_gear.gear_motor_revolutions = 4U;
        auto rb_pol = clean_rb;
        rb_pol.polarity = 0U;
        if (verify_static_drive_admission(sv660, rb_gear).fault !=
                Cia402MappingFault::scale_or_polarity_mismatch ||
            verify_static_drive_admission(sv660, rb_pol).fault !=
                Cia402MappingFault::scale_or_polarity_mismatch)
        {
            return fail("mismatch 5: scale_or_polarity_mismatch");
        }
    }

    // 6. pdo_layout_mismatch (entry order/width/offset altered at Tx entry 5)
    {
        auto rb_pdo = clean_rb;
        rb_pdo.tx_entries[5].index = 0x6060U; // Request object mapped where 0x6061 display belongs
        const auto rep = verify_static_drive_admission(sv660, rb_pdo);
        if (rep.code != rt::ErrorCode::precondition_failed ||
            rep.fault != Cia402MappingFault::pdo_layout_mismatch || rep.entry_index != 5U)
        {
            return fail("mismatch 6: pdo_layout_mismatch entry index");
        }
    }

    // 7. mode_display_mismatch: 0x6060 request == 8 (CSP), but 0x6061 display == 1 (PP)!
    {
        if (mapper.admit(sv660, clean_rb) != rt::ErrorCode::ok || !mapper.admitted())
        {
            return fail("re-admit clean SV660N before mode_display test");
        }
        auto rb_mode = clean_rb;
        rb_mode.requested_mode_6060 = Cia402ModeCsp;
        rb_mode.mode_display_6061 = 1;
        if (mapper.admit(sv660, rb_mode) != rt::ErrorCode::precondition_failed ||
            mapper.admitted() ||
            mapper.last_fault() != Cia402MappingFault::mode_display_mismatch ||
            mapper.pack_rx(0x000FU, 1000, rx_buf, sizeof(rx_buf), rx_len) !=
                rt::ErrorCode::precondition_failed)
        {
            return fail("mismatch 7: 0x6060 request accepted in place of 0x6061 display");
        }
    }
    return 0;
}

int check_end_to_end_sv660n_offline_chain()
{
    const auto sv660 = make_sv660n_1702_1b02_fixture();
    const auto rb = matching_readback(sv660);
    Cia402StaticPdoMapper mapper;
    if (mapper.admit(sv660, rb) != rt::ErrorCode::ok)
    {
        return fail("admit SV660N 19/25 mapper");
    }

    Cia402CoordinatorConfig cfg{};
    cfg.scale = sv660.scale; // {-65536.0, 1000}
    cfg.guard.max_position_step = 2.0;
    cfg.guard.max_consecutive_rejects = 2U;
    cfg.confirm_timeout_cycles = 2U;

    Cia402AxisCoordinator coord;
    axis::AxisModel axis;
    axis.set_power_feedback(false);
    if (coord.configure(cfg) != rt::ErrorCode::ok)
    {
        return fail("configure coordinator with SV660N scale");
    }

    std::array<Cia402ProcessTraceRecord, 3U> run_a{};
    std::array<Cia402ProcessTraceRecord, 3U> run_b{};

    auto execute_run = [&](std::array<Cia402ProcessTraceRecord, 3U> &trace) -> bool {
        Cia402AxisCoordinator local_coord = coord;
        axis::AxisModel local_axis;
        local_axis.set_power_feedback(false);
        std::int32_t drive_counts = 1000 - 65536; // +1.0 mm initial position under {-65536, 1000}

        for (std::size_t k = 0U; k < 3U; ++k)
        {
            std::uint8_t tx[25] = {};
            if (write_pdo_le_u16(tx, 25U, 0U, 0x0000U) != rt::ErrorCode::ok ||
                write_pdo_le_u16(tx, 25U, 2U, 0x1637U) != rt::ErrorCode::ok ||
                write_pdo_le_i32(tx, 25U, 4U, drive_counts) != rt::ErrorCode::ok ||
                write_pdo_i8(tx, 25U, 14U, Cia402ModeCsp) != rt::ErrorCode::ok)
            {
                return false;
            }

            if (k == 1U && local_coord.stage_target(local_axis, 1.5) != rt::ErrorCode::ok)
            {
                return false;
            }
            if (k == 2U && local_coord.stage_target(local_axis, 0.75) != rt::ErrorCode::ok)
            {
                return false;
            }

            Cia402CycleSample sample{};
            sample.has_sequence = true;
            sample.sequence = 500U + k;
            sample.stationary = (k == 0U);
            if (mapper.unpack_tx(tx, 25U, sample) != rt::ErrorCode::ok)
            {
                return false;
            }

            const auto req = (k == 0U) ? Cia402CoordinatorRequest::enable
                                       : Cia402CoordinatorRequest::none;
            const auto out = local_coord.step(local_axis, sample, req);

            Cia402ProcessTraceRecord &rec = trace[k];
            rec = {};
            rec.cycle = out.cycle;
            rec.has_sequence = true;
            rec.sequence = sample.sequence;
            rec.tx_length = 25U;
            std::memcpy(rec.tx_bytes, tx, 25U);
            rec.outcome = out.outcome;
            rec.axis_status = out.axis_status;
            if (!out.has_target_counts)
            {
                return false;
            }
            rec.rx_emitted = true;
            if (mapper.pack_rx(0x000FU, out.target_counts, rec.rx_bytes, sizeof(rec.rx_bytes),
                               rec.rx_length) != rt::ErrorCode::ok ||
                rec.rx_length != 19U)
            {
                return false;
            }
            if (read_pdo_le_u16(rec.rx_bytes, 19U, 0U).value() != 0x000FU ||
                read_pdo_i8(rec.rx_bytes, 19U, 12U).value() != Cia402ModeCsp)
            {
                return false;
            }
            drive_counts = read_pdo_le_i32(rec.rx_bytes, 19U, 2U).value();
        }
        // k=0 aligned at -64536 (+1.0 mm); k=1 +1.5 mm -> 1000 - 98304 = -97304;
        // k=2 +0.75 mm -> 1000 - 49152 = -48152.
        return read_pdo_le_i32(trace[0].rx_bytes, 19U, 2U).value() == -64536 &&
               read_pdo_le_i32(trace[1].rx_bytes, 19U, 2U).value() == -97304 &&
               read_pdo_le_i32(trace[2].rx_bytes, 19U, 2U).value() == -48152;
    };

    if (!execute_run(run_a) || !execute_run(run_b))
    {
        return fail("SV660N 19/25 offline chain execution");
    }
    if (!compare_pdo_traces(run_a.data(), run_a.size(), run_b.data(), run_b.size()).matched)
    {
        return fail("SV660N 19/25 trace comparison");
    }
    return 0;
}

int check_kb125_rx_defaults_and_error_code_603f()
{
    const auto f2 = make_f2_minimal_profile();
    const auto sv660_base = make_sv660n_1702_1b02_fixture();

    // 1. Unadmitted mapper must report has_error_code_603f() == false and precondition_failed.
    {
        Cia402StaticPdoMapper unadmitted;
        std::uint8_t tx[25] = {};
        std::uint16_t code = 0xFFFFU;
        if (unadmitted.has_error_code_603f() ||
            unadmitted.unpack_error_code_603f(tx, 25U, code) !=
                rt::ErrorCode::precondition_failed ||
            code != 0U)
        {
            return fail("KB-125 unadmitted mapper 0x603F precondition");
        }
    }

    // 2. Profile without 0x603F (F2 6/6) -> has_error_code_603f() == false, unpack -> unsupported.
    {
        Cia402StaticPdoMapper f2_mapper;
        if (f2_mapper.admit(f2, matching_readback(f2)) != rt::ErrorCode::ok)
        {
            return fail("KB-125 F2 admit");
        }
        std::uint8_t tx[6] = {};
        std::uint16_t code = 0x1234U;
        if (f2_mapper.has_error_code_603f() ||
            f2_mapper.unpack_error_code_603f(tx, 6U, code) != rt::ErrorCode::unsupported ||
            code != 0U)
        {
            return fail("KB-125 F2 missing 0x603F must return unsupported");
        }
    }

    // 3. Invalid 0x603F bit_length (!= 16) must be rejected at validate_drive_profile.
    {
        auto bad_603f = sv660_base;
        bad_603f.tx_entries[0] = {Cia402ObjErrorCode, 0x00U, 32U, 0U};
        bad_603f.tx_entries[1].byte_offset = 4U;
        bad_603f.tx_entries[2].byte_offset = 6U;
        bad_603f.tx_entries[3].byte_offset = 10U;
        bad_603f.tx_entries[4].byte_offset = 12U;
        bad_603f.tx_entries[5].byte_offset = 16U;
        bad_603f.tx_entries[6].byte_offset = 17U;
        bad_603f.tx_entries[7].byte_offset = 19U;
        bad_603f.tx_entries[8].byte_offset = 23U;
        bad_603f.tx_byte_length = 27U;
        if (validate_drive_profile(bad_603f) != rt::ErrorCode::invalid_argument)
        {
            return fail("KB-125 32-bit 0x603F must be rejected");
        }
    }

    // 4. SV660N 0x1702/0x1B02 with use_rx_default_bytes=true preserves 0x607F/0x6071 defaults
    //    while overwriting 0x6040, 0x607A, 0x6060; and unpacks 0x603F error code cleanly.
    {
        auto sv660 = sv660_base;
        sv660.use_rx_default_bytes = true;
        // Fill 0x6071 (offset 10, i16) = -250 and 0x607F (offset 15, u32) = 0x00123456.
        // Also put sentinel bytes into 0x6040/0x607A/0x6060 to confirm pack_rx overwrites them.
        std::memset(sv660.rx_default_bytes, 0xAA, 19U);
        if (write_pdo_le_i16(sv660.rx_default_bytes, 19U, 10U, static_cast<std::int16_t>(-250)) !=
                rt::ErrorCode::ok ||
            write_pdo_le_u32(sv660.rx_default_bytes, 19U, 15U, 0x00123456U) != rt::ErrorCode::ok)
        {
            return fail("KB-125 seed rx_default_bytes");
        }

        Cia402StaticPdoMapper mapper;
        if (mapper.admit(sv660, matching_readback(sv660)) != rt::ErrorCode::ok ||
            !mapper.has_error_code_603f())
        {
            return fail("KB-125 admit SV660N with rx_default_bytes and 0x603F");
        }

        std::uint8_t rx[19] = {};
        std::uint8_t rx_len = 0U;
        if (mapper.pack_rx(0x000FU, -64536, rx, sizeof(rx), rx_len) != rt::ErrorCode::ok ||
            rx_len != 19U || read_pdo_le_u16(rx, 19U, 0U).value() != 0x000FU ||
            read_pdo_le_i32(rx, 19U, 2U).value() != -64536 ||
            read_pdo_le_i16(rx, 19U, 10U).value() != -250 ||
            read_pdo_i8(rx, 19U, 12U).value() != Cia402ModeCsp ||
            read_pdo_le_u32(rx, 19U, 15U).value() != 0x00123456U)
        {
            return fail("KB-125 pack_rx failed to preserve rx_default_bytes");
        }

        // Default use_rx_default_bytes=false still zeroes non-core slots (zero regression).
        Cia402StaticPdoMapper default_mapper;
        if (default_mapper.admit(sv660_base, matching_readback(sv660_base)) != rt::ErrorCode::ok ||
            default_mapper.pack_rx(0x000FU, -64536, rx, sizeof(rx), rx_len) != rt::ErrorCode::ok ||
            read_pdo_le_u32(rx, 19U, 15U).value() != 0U ||
            read_pdo_le_i16(rx, 19U, 10U).value() != 0)
        {
            return fail("KB-125 default use_rx_default_bytes=false must zero non-core slots");
        }

        // Unpack 0x603F positive & boundary checks.
        std::uint8_t tx[25] = {};
        (void)write_pdo_le_u16(tx, 25U, 0U, 0x7300U);
        std::uint16_t err_code = 0U;
        if (mapper.unpack_error_code_603f(tx, 25U, err_code) != rt::ErrorCode::ok ||
            err_code != 0x7300U ||
            mapper.unpack_error_code_603f(nullptr, 25U, err_code) !=
                rt::ErrorCode::invalid_argument ||
            err_code != 0U ||
            mapper.unpack_error_code_603f(tx, 24U, err_code) != rt::ErrorCode::out_of_range ||
            err_code != 0U)
        {
            return fail("KB-125 unpack_error_code_603f checks");
        }
    }
    return 0;
}

} // namespace

int main()
{
    if (check_profile_validation() != 0 || check_seven_mismatch_rejections() != 0 ||
        check_end_to_end_sv660n_offline_chain() != 0 ||
        check_kb125_rx_defaults_and_error_code_603f() != 0)
    {
        return 1;
    }
    return 0;
}
