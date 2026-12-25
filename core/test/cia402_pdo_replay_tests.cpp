#include "adapters/cia402_pdo_replay.h"
#include "virtual_cia402_slave.h"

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
using adapters::Cia402MaxPdoBytes;
using adapters::Cia402ModeCsp;
using adapters::Cia402PositionScale;
using adapters::Cia402ProcessTraceRecord;
using adapters::Cia402StepOutcome;
using adapters::Cia402StepOutput;
using adapters::Cia402TraceComparison;
using adapters::Cia402TraceMismatchField;
using adapters::compare_pdo_traces;
using adapters::compute_pdo_trace_digest;
using adapters::read_pdo_i8;
using adapters::read_pdo_le_i16;
using adapters::read_pdo_le_i32;
using adapters::read_pdo_le_u16;
using adapters::read_pdo_le_u32;
using adapters::write_pdo_i8;
using adapters::write_pdo_le_i16;
using adapters::write_pdo_le_i32;
using adapters::write_pdo_le_u16;
using adapters::write_pdo_le_u32;
using test::VirtualCia402Slave;

int fail(const char *reason)
{
    std::printf("FAIL KB-116 %s\n", reason);
    return 1;
}

int check_endian_codec()
{
    // Unaligned multi-field buffer (25 bytes, matching SV660N 0x1B02 width):
    // byte 1..2: 0x1637, byte 3..6: INT32_MIN, byte 7..10: INT32_MAX,
    // byte 11..14: -3, byte 18: +8 (CSP), byte 24: -1.
    std::uint8_t buf[25] = {};
    std::memset(buf, 0xA5, sizeof(buf));
    if (write_pdo_le_u16(buf, 25U, 1U, 0x1637U) != rt::ErrorCode::ok ||
        write_pdo_le_i32(buf, 25U, 3U, INT32_MIN) != rt::ErrorCode::ok ||
        write_pdo_le_i32(buf, 25U, 7U, INT32_MAX) != rt::ErrorCode::ok ||
        write_pdo_le_i32(buf, 25U, 11U, -3) != rt::ErrorCode::ok ||
        write_pdo_i8(buf, 25U, 18U, Cia402ModeCsp) != rt::ErrorCode::ok ||
        write_pdo_i8(buf, 25U, 24U, static_cast<std::int8_t>(-1)) != rt::ErrorCode::ok)
    {
        return fail("valid unaligned little-endian writes");
    }

    // Independent manual byte check (no round-trip shortcut).
    if (buf[0] != 0xA5U || buf[1] != 0x37U || buf[2] != 0x16U ||
        buf[3] != 0x00U || buf[4] != 0x00U || buf[5] != 0x00U || buf[6] != 0x80U ||
        buf[7] != 0xFFU || buf[8] != 0xFFU || buf[9] != 0xFFU || buf[10] != 0x7FU ||
        buf[11] != 0xFDU || buf[12] != 0xFFU || buf[13] != 0xFFU || buf[14] != 0xFFU ||
        buf[18] != 0x08U || buf[24] != 0xFFU)
    {
        return fail("independent little-endian byte vector verification");
    }

    if (read_pdo_le_u16(buf, 25U, 1U).value() != 0x1637U ||
        read_pdo_le_i32(buf, 25U, 3U).value() != INT32_MIN ||
        read_pdo_le_i32(buf, 25U, 7U).value() != INT32_MAX ||
        read_pdo_le_i32(buf, 25U, 11U).value() != -3 ||
        read_pdo_i8(buf, 25U, 18U).value() != Cia402ModeCsp ||
        read_pdo_i8(buf, 25U, 24U).value() != static_cast<std::int8_t>(-1))
    {
        return fail("unaligned little-endian reads");
    }

    // KB-125: verify le_i16 and le_u32 unaligned writes/reads, extremes, and bounds.
    {
        std::uint8_t ext[16] = {};
        std::memset(ext, 0x5AU, sizeof(ext));
        if (write_pdo_le_i16(ext, 16U, 1U, INT16_MIN) != rt::ErrorCode::ok ||
            write_pdo_le_i16(ext, 16U, 3U, INT16_MAX) != rt::ErrorCode::ok ||
            write_pdo_le_i16(ext, 16U, 5U, static_cast<std::int16_t>(-250)) != rt::ErrorCode::ok ||
            write_pdo_le_u32(ext, 16U, 7U, 0xDEADBEEFU) != rt::ErrorCode::ok ||
            write_pdo_le_u32(ext, 16U, 11U, UINT32_MAX) != rt::ErrorCode::ok)
        {
            return fail("KB-125 le_i16/le_u32 valid unaligned writes");
        }
        // Independent little-endian byte verification:
        // -32768 = 0x8000 -> 00 80; 32767 = 0x7FFF -> FF 7F; -250 = 0xFF06 -> 06 FF;
        // 0xDEADBEEF -> EF BE AD DE; UINT32_MAX -> FF FF FF FF.
        if (ext[0] != 0x5AU || ext[1] != 0x00U || ext[2] != 0x80U || ext[3] != 0xFFU ||
            ext[4] != 0x7FU || ext[5] != 0x06U || ext[6] != 0xFFU || ext[7] != 0xEFU ||
            ext[8] != 0xBEU || ext[9] != 0xADU || ext[10] != 0xDEU || ext[11] != 0xFFU ||
            ext[12] != 0xFFU || ext[13] != 0xFFU || ext[14] != 0xFFU || ext[15] != 0x5AU)
        {
            return fail("KB-125 le_i16/le_u32 manual byte vector");
        }
        if (read_pdo_le_i16(ext, 16U, 1U).value() != INT16_MIN ||
            read_pdo_le_i16(ext, 16U, 3U).value() != INT16_MAX ||
            read_pdo_le_i16(ext, 16U, 5U).value() != -250 ||
            read_pdo_le_u32(ext, 16U, 7U).value() != 0xDEADBEEFU ||
            read_pdo_le_u32(ext, 16U, 11U).value() != UINT32_MAX)
        {
            return fail("KB-125 le_i16/le_u32 reads");
        }
        std::uint8_t ext_snap[16] = {};
        std::memcpy(ext_snap, ext, sizeof(ext));
        if (write_pdo_le_i16(nullptr, 16U, 0U, 1) != rt::ErrorCode::invalid_argument ||
            write_pdo_le_u32(nullptr, 16U, 0U, 1U) != rt::ErrorCode::invalid_argument ||
            read_pdo_le_i16(nullptr, 16U, 0U).error() != rt::ErrorCode::invalid_argument ||
            read_pdo_le_u32(nullptr, 16U, 0U).error() != rt::ErrorCode::invalid_argument ||
            write_pdo_le_i16(ext, 16U, 15U, 1) != rt::ErrorCode::out_of_range ||
            write_pdo_le_u32(ext, 16U, 13U, 1U) != rt::ErrorCode::out_of_range ||
            write_pdo_le_u32(ext, 33U, 0U, 1U) != rt::ErrorCode::out_of_range ||
            read_pdo_le_i16(ext, 16U, 15U).error() != rt::ErrorCode::out_of_range ||
            read_pdo_le_u32(ext, 16U, 13U).error() != rt::ErrorCode::out_of_range ||
            read_pdo_le_i16(ext, 33U, 0U).error() != rt::ErrorCode::out_of_range ||
            std::memcmp(ext_snap, ext, sizeof(ext)) != 0)
        {
            return fail("KB-125 le_i16/le_u32 null/bounds rejection");
        }
    }

    // Out-of-bounds and null pointer checks must not mutate the buffer.
    std::uint8_t snapshot[25] = {};
    std::memcpy(snapshot, buf, sizeof(buf));
    if (write_pdo_le_u16(nullptr, 25U, 0U, 1U) != rt::ErrorCode::invalid_argument ||
        write_pdo_le_i32(nullptr, 25U, 0U, 1) != rt::ErrorCode::invalid_argument ||
        write_pdo_i8(nullptr, 25U, 0U, 1) != rt::ErrorCode::invalid_argument ||
        read_pdo_le_u16(nullptr, 25U, 0U).error() != rt::ErrorCode::invalid_argument ||
        read_pdo_le_i32(nullptr, 25U, 0U).error() != rt::ErrorCode::invalid_argument ||
        read_pdo_i8(nullptr, 25U, 0U).error() != rt::ErrorCode::invalid_argument)
    {
        return fail("nullptr rejection");
    }
    if (write_pdo_le_u16(buf, 25U, 24U, 0x1234U) != rt::ErrorCode::out_of_range ||
        write_pdo_le_i32(buf, 25U, 22U, 42) != rt::ErrorCode::out_of_range ||
        write_pdo_i8(buf, 25U, 25U, 1) != rt::ErrorCode::out_of_range ||
        write_pdo_le_u16(buf, 33U, 0U, 1U) != rt::ErrorCode::out_of_range ||
        read_pdo_le_u16(buf, 25U, 24U).error() != rt::ErrorCode::out_of_range ||
        read_pdo_le_i32(buf, 25U, 22U).error() != rt::ErrorCode::out_of_range ||
        read_pdo_i8(buf, 25U, 25U).error() != rt::ErrorCode::out_of_range ||
        read_pdo_le_i32(buf, 33U, 0U).error() != rt::ErrorCode::out_of_range ||
        std::memcmp(snapshot, buf, sizeof(buf)) != 0)
    {
        return fail("bounds rejection or buffer mutation");
    }
    return 0;
}

constexpr std::size_t StandardTraceCount = 10U;

// Build the deterministic 10-cycle multi-stage reference trace:
// 0: disabled idle
// 1: enable requested, mode_display=0 -> waiting
// 2: CSP confirmed at nonzero +14 counts -> aligned (emits 14)
// 3: forward target +4.5 -> sent (+18 counts)
// 4: reverse target +3.0 -> sent (+12 counts)
// 5: single numeric jump +60 counts with staged +2.0 -> held (no Rx emitted)
// 6: clean recovery +12 counts -> sent preserved +2.0 (+8 counts)
// 7: link loss with active move command -> transport_fault & command retired
// 8: drive disabled at -4 counts, explicit reset -> reset_complete
// 9: re-enable at -4 counts -> aligned (emits -4)
bool build_standard_trace(Cia402PositionScale scale,
                          std::array<Cia402ProcessTraceRecord, StandardTraceCount> &trace)
{
    VirtualCia402Slave drive;
    drive.power.initialize();
    drive.receive({0x06U, 0U, 0U, 0U, 0U, 0U});
    drive.receive({0x0FU, 0U, 14U, 0U, 0U, 0U});

    Cia402CoordinatorConfig cfg{};
    cfg.scale = scale;
    cfg.guard.max_position_step = 4.0;
    cfg.guard.max_consecutive_rejects = 2U;
    cfg.confirm_timeout_cycles = 2U;

    Cia402AxisCoordinator coord;
    axis::AxisModel axis;
    axis.set_power_feedback(false);
    if (coord.configure(cfg) != rt::ErrorCode::ok)
    {
        return false;
    }

    double base_pos = 0.0;
    std::uint64_t cmd_id = 0U;
    for (std::size_t k = 0U; k < StandardTraceCount; ++k)
    {
        if (k == 5U)
        {
            drive.receive({0x0FU, 0U, 60U, 0U, 0U, 0U});
        }
        else if (k == 6U)
        {
            drive.receive({0x0FU, 0U, 12U, 0U, 0U, 0U});
        }
        else if (k == 8U)
        {
            drive.receive({0x0FU, 0U, 0xFCU, 0xFFU, 0xFFU, 0xFFU}); // -4 counts
            drive.power.command(adapters::Cia402Command::disable_voltage);
        }
        else if (k == 9U)
        {
            drive.power.command(adapters::Cia402Command::shutdown);
            drive.power.command(adapters::Cia402Command::switch_on);
            drive.power.command(adapters::Cia402Command::enable_operation);
        }

        if (k == 3U && coord.stage_target(axis, base_pos + 1.0) != rt::ErrorCode::ok)
        {
            return false;
        }
        if (k == 4U && coord.stage_target(axis, base_pos - 0.5) != rt::ErrorCode::ok)
        {
            return false;
        }
        if (k == 5U && coord.stage_target(axis, base_pos - 1.5) != rt::ErrorCode::ok)
        {
            return false;
        }
        if (k == 7U)
        {
            axis::AxisCommand move{};
            move.value = 10.0;
            const auto submitted = axis.submit(move);
            if (!submitted)
            {
                return false;
            }
            cmd_id = submitted.value();
        }

        const auto tx = drive.transmit();
        Cia402CycleSample sample{};
        sample.transport_ok = (k != 7U);
        sample.has_sequence = true;
        sample.sequence = 100U + k;
        sample.statusword = read_pdo_le_u16(tx.data(), tx.size(), 0U).value();
        sample.raw_position_counts = read_pdo_le_i32(tx.data(), tx.size(), 2U).value();
        sample.mode_display = (k == 1U) ? static_cast<std::int8_t>(0) : Cia402ModeCsp;
        sample.stationary = (k != 4U && k != 6U);

        Cia402CoordinatorRequest req = Cia402CoordinatorRequest::none;
        if (k == 1U || k == 9U)
        {
            req = Cia402CoordinatorRequest::enable;
        }
        else if (k == 8U)
        {
            req = Cia402CoordinatorRequest::reset;
        }

        const Cia402StepOutput out = coord.step(axis, sample, req);
        if (k == 2U)
        {
            base_pos = axis.snapshot().command_position;
        }
        Cia402ProcessTraceRecord &rec = trace[k];
        rec = {};
        rec.cycle = out.cycle;
        rec.has_sequence = sample.has_sequence;
        rec.sequence = sample.sequence;
        rec.tx_length = 6U;
        std::memcpy(rec.tx_bytes, tx.data(), 6U);
        rec.outcome = out.outcome;
        rec.axis_status = out.axis_status;
        rec.error = (k == 7U) ? axis.command_error(cmd_id) : rt::ErrorCode::ok;

        if (out.has_target_counts)
        {
            rec.rx_emitted = true;
            rec.rx_length = 6U;
            if (write_pdo_le_u16(rec.rx_bytes, 6U, 0U, 0x000FU) != rt::ErrorCode::ok ||
                write_pdo_le_i32(rec.rx_bytes, 6U, 2U, out.target_counts) != rt::ErrorCode::ok)
            {
                return false;
            }
            VirtualCia402Slave::Pdo rx_pdo{};
            std::memcpy(rx_pdo.data(), rec.rx_bytes, 6U);
            drive.receive(rx_pdo);
        }
    }
    return true;
}

int check_self_replay_and_mutations()
{
    std::array<Cia402ProcessTraceRecord, StandardTraceCount> baseline{};
    std::array<Cia402ProcessTraceRecord, StandardTraceCount> rerun{};
    if (!build_standard_trace({4.0, 0}, baseline) || !build_standard_trace({4.0, 0}, rerun))
    {
        return fail("build standard 10-cycle trace");
    }

    const Cia402TraceComparison ok_cmp =
        compare_pdo_traces(baseline.data(), baseline.size(), rerun.data(), rerun.size());
    if (!ok_cmp.matched || ok_cmp.field != Cia402TraceMismatchField::none)
    {
        return fail("identical multi-stage traces must match");
    }

    const auto digest1 = compute_pdo_trace_digest(baseline.data(), baseline.size());
    const auto digest2 = compute_pdo_trace_digest(rerun.data(), rerun.size());
    if (!digest1 || !digest2 || digest1.value() != digest2.value() || digest1.value() == 0U)
    {
        return fail("canonical trace digest mismatch");
    }

    // Empty trace match & invalid pointer/record checks.
    if (!compare_pdo_traces(baseline.data(), 0U, rerun.data(), 0U).matched ||
        compare_pdo_traces(nullptr, 1U, rerun.data(), 1U).field !=
            Cia402TraceMismatchField::invalid_record)
    {
        return fail("empty trace or nullptr boundary");
    }
    {
        auto bad_rec = baseline;
        bad_rec[4].tx_length = 33U;
        const auto cmp =
            compare_pdo_traces(baseline.data(), baseline.size(), bad_rec.data(), bad_rec.size());
        if (cmp.matched || cmp.record_index != 4U ||
            cmp.field != Cia402TraceMismatchField::invalid_record)
        {
            return fail("oversized tx_length must report invalid_record at index 4");
        }
    }

    // Mutation 1: PDO byte offset shifted by 1 byte on cycle 3 RxPDO.
    {
        auto mutated = baseline;
        std::memset(mutated[3].rx_bytes, 0, 6U);
        (void)write_pdo_le_u16(mutated[3].rx_bytes, 6U, 0U, 0x000FU);
        (void)write_pdo_le_i32(mutated[3].rx_bytes, 7U, 3U, 18); // Shifted from offset 2 to 3!
        const auto cmp =
            compare_pdo_traces(baseline.data(), baseline.size(), mutated.data(), mutated.size());
        if (cmp.matched || cmp.record_index != 3U ||
            cmp.field != Cia402TraceMismatchField::rx_pdo_bytes || cmp.byte_offset != 2U)
        {
            return fail("mutation 1: shifted RxPDO byte offset");
        }
    }

    // Mutation 2: Dropped logical cycle 4 (trace shifted left, length 9).
    {
        std::array<Cia402ProcessTraceRecord, StandardTraceCount - 1U> dropped{};
        for (std::size_t i = 0U; i < 4U; ++i)
        {
            dropped[i] = baseline[i];
        }
        for (std::size_t i = 4U; i < dropped.size(); ++i)
        {
            dropped[i] = baseline[i + 1U];
        }
        const auto cmp =
            compare_pdo_traces(baseline.data(), baseline.size(), dropped.data(), dropped.size());
        if (cmp.matched || cmp.record_index != 4U || cmp.expected_cycle != 4U ||
            cmp.actual_cycle != 5U || cmp.field != Cia402TraceMismatchField::cycle_index)
        {
            return fail("mutation 2: dropped middle logical cycle");
        }
    }

    // Mutation 3: Duplicate stale frame / sequence number on cycle 6.
    {
        auto dup = baseline;
        dup[6].sequence = dup[5].sequence;
        const auto cmp =
            compare_pdo_traces(baseline.data(), baseline.size(), dup.data(), dup.size());
        if (cmp.matched || cmp.record_index != 6U ||
            cmp.field != Cia402TraceMismatchField::sequence_number)
        {
            return fail("mutation 3: duplicate sequence number");
        }
    }

    // Mutation 4: Scale sign reversal (-4.0 instead of +4.0) -> diverges first at cycle 3 RxPDO!
    {
        std::array<Cia402ProcessTraceRecord, StandardTraceCount> reversed{};
        if (!build_standard_trace({-4.0, 0}, reversed))
        {
            return fail("build reversed-sign trace");
        }
        const auto cmp =
            compare_pdo_traces(baseline.data(), baseline.size(), reversed.data(), reversed.size());
        if (cmp.matched || cmp.record_index != 3U ||
            cmp.field != Cia402TraceMismatchField::rx_pdo_bytes || cmp.byte_offset != 2U)
        {
            return fail("mutation 4: scale sign reversal first divergence");
        }
    }

    // Mutation 5: Outcome / AxisStatus / ErrorCode & tail-truncation tampering.
    {
        auto bad_err = baseline;
        bad_err[7].error = rt::ErrorCode::ok;
        const auto cmp_err =
            compare_pdo_traces(baseline.data(), baseline.size(), bad_err.data(), bad_err.size());
        if (cmp_err.matched || cmp_err.record_index != 7U ||
            cmp_err.field != Cia402TraceMismatchField::error_code)
        {
            return fail("mutation 5a: error_code tampering");
        }

        auto bad_emit = baseline;
        bad_emit[5].rx_emitted = true;
        bad_emit[5].rx_length = 6U;
        const auto cmp_emit =
            compare_pdo_traces(baseline.data(), baseline.size(), bad_emit.data(), bad_emit.size());
        if (cmp_emit.matched || cmp_emit.record_index != 5U ||
            cmp_emit.field != Cia402TraceMismatchField::rx_emission_flag)
        {
            return fail("mutation 5b: unexpected Rx emission on held cycle");
        }

        const auto cmp_trunc =
            compare_pdo_traces(baseline.data(), baseline.size(), baseline.data(), 8U);
        if (cmp_trunc.matched || cmp_trunc.record_index != 8U ||
            cmp_trunc.field != Cia402TraceMismatchField::trace_length)
        {
            return fail("mutation 5c: truncated trace length");
        }

        auto bad_tx_len = baseline;
        bad_tx_len[2].tx_length = 8U;
        if (compare_pdo_traces(baseline.data(), baseline.size(), bad_tx_len.data(),
                               bad_tx_len.size())
                .field != Cia402TraceMismatchField::tx_pdo_length)
        {
            return fail("mutation 5d: tx_pdo_length mismatch");
        }

        auto bad_tx_byte = baseline;
        bad_tx_byte[2].tx_bytes[5] ^= 0x80U;
        const auto cmp_tx_b = compare_pdo_traces(baseline.data(), baseline.size(),
                                                 bad_tx_byte.data(), bad_tx_byte.size());
        if (cmp_tx_b.field != Cia402TraceMismatchField::tx_pdo_bytes || cmp_tx_b.byte_offset != 5U)
        {
            return fail("mutation 5e: tx_pdo_bytes mismatch");
        }

        auto bad_rx_len = baseline;
        bad_rx_len[2].rx_length = 8U;
        if (compare_pdo_traces(baseline.data(), baseline.size(), bad_rx_len.data(),
                               bad_rx_len.size())
                .field != Cia402TraceMismatchField::rx_pdo_length)
        {
            return fail("mutation 5f: rx_pdo_length mismatch");
        }

        auto bad_outcome = baseline;
        bad_outcome[2].outcome = Cia402StepOutcome::sent;
        if (compare_pdo_traces(baseline.data(), baseline.size(), bad_outcome.data(),
                               bad_outcome.size())
                .field != Cia402TraceMismatchField::step_outcome)
        {
            return fail("mutation 5g: step_outcome mismatch");
        }

        auto bad_status = baseline;
        bad_status[2].axis_status = axis::AxisStatus::disabled;
        if (compare_pdo_traces(baseline.data(), baseline.size(), bad_status.data(),
                               bad_status.size())
                .field != Cia402TraceMismatchField::axis_status)
        {
            return fail("mutation 5h: axis_status mismatch");
        }

        auto malformed_rx = baseline;
        malformed_rx[0].rx_length = 2U; // rx_emitted is false, non-zero rx_length is invalid!
        if (compare_pdo_traces(baseline.data(), baseline.size(), malformed_rx.data(),
                               malformed_rx.size())
                .field != Cia402TraceMismatchField::invalid_record ||
            compute_pdo_trace_digest(malformed_rx.data(), malformed_rx.size()))
        {
            return fail("mutation 5i: malformed rx_length when rx_emitted==false");
        }
    }
    return 0;
}

} // namespace

int main()
{
    if (check_endian_codec() != 0 || check_self_replay_and_mutations() != 0)
    {
        return 1;
    }
    return 0;
}
