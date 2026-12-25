#pragma once

// KB-116: platform-independent CiA 402 process-data cycle trace record,
// bounds-checked little-endian PDO field codec, and first-divergence locator
// (doc/compliance/f2-pdo-replay-comparator-semantics.md). Zero heap allocation,
// zero OS contact, excluding wall-clock and network interface identifiers.

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "adapters/cia402_axis_coordinator.h"
#include "rt/error.h"

namespace plcopen::core::adapters
{

inline constexpr std::size_t Cia402MaxPdoBytes = 32U;

namespace detail
{
inline rt::ErrorCode check_pdo_slice(const void *buffer, std::size_t pdo_length,
                                     std::size_t byte_offset, std::size_t width) noexcept
{
    if (buffer == nullptr)
    {
        return rt::ErrorCode::invalid_argument;
    }
    if (pdo_length > Cia402MaxPdoBytes || byte_offset > pdo_length ||
        width > (pdo_length - byte_offset))
    {
        return rt::ErrorCode::out_of_range;
    }
    return rt::ErrorCode::ok;
}

inline std::uint64_t fnv1a_byte(std::uint64_t hash, std::uint8_t byte) noexcept
{
    hash ^= static_cast<std::uint64_t>(byte);
    hash *= 1099511628211ULL;
    return hash;
}

inline std::uint64_t fnv1a_u64(std::uint64_t hash, std::uint64_t value) noexcept
{
    for (unsigned shift = 0U; shift < 64U; shift += 8U)
    {
        hash = fnv1a_byte(hash, static_cast<std::uint8_t>((value >> shift) & 0xFFULL));
    }
    return hash;
}
} // namespace detail

inline rt::Result<std::uint16_t> read_pdo_le_u16(const std::uint8_t *buffer, std::size_t pdo_length,
                                                 std::size_t byte_offset) noexcept
{
    const rt::ErrorCode check = detail::check_pdo_slice(buffer, pdo_length, byte_offset, 2U);
    if (check != rt::ErrorCode::ok)
    {
        return rt::Result<std::uint16_t>::failure(check);
    }
    const std::uint16_t value = static_cast<std::uint16_t>(buffer[byte_offset]) |
                                static_cast<std::uint16_t>(
                                    static_cast<std::uint16_t>(buffer[byte_offset + 1U]) << 8U);
    return rt::Result<std::uint16_t>::success(value);
}

inline rt::Result<std::int16_t> read_pdo_le_i16(const std::uint8_t *buffer, std::size_t pdo_length,
                                                std::size_t byte_offset) noexcept
{
    const rt::ErrorCode check = detail::check_pdo_slice(buffer, pdo_length, byte_offset, 2U);
    if (check != rt::ErrorCode::ok)
    {
        return rt::Result<std::int16_t>::failure(check);
    }
    const std::uint16_t bits = static_cast<std::uint16_t>(buffer[byte_offset]) |
                               static_cast<std::uint16_t>(
                                   static_cast<std::uint16_t>(buffer[byte_offset + 1U]) << 8U);
    std::int16_t value = 0;
    std::memcpy(&value, &bits, sizeof(value));
    return rt::Result<std::int16_t>::success(value);
}

inline rt::Result<std::uint32_t> read_pdo_le_u32(const std::uint8_t *buffer, std::size_t pdo_length,
                                                 std::size_t byte_offset) noexcept
{
    const rt::ErrorCode check = detail::check_pdo_slice(buffer, pdo_length, byte_offset, 4U);
    if (check != rt::ErrorCode::ok)
    {
        return rt::Result<std::uint32_t>::failure(check);
    }
    const std::uint32_t value =
        static_cast<std::uint32_t>(buffer[byte_offset]) |
        (static_cast<std::uint32_t>(buffer[byte_offset + 1U]) << 8U) |
        (static_cast<std::uint32_t>(buffer[byte_offset + 2U]) << 16U) |
        (static_cast<std::uint32_t>(buffer[byte_offset + 3U]) << 24U);
    return rt::Result<std::uint32_t>::success(value);
}

inline rt::Result<std::int32_t> read_pdo_le_i32(const std::uint8_t *buffer, std::size_t pdo_length,
                                                std::size_t byte_offset) noexcept
{
    const rt::ErrorCode check = detail::check_pdo_slice(buffer, pdo_length, byte_offset, 4U);
    if (check != rt::ErrorCode::ok)
    {
        return rt::Result<std::int32_t>::failure(check);
    }
    const std::uint32_t bits =
        static_cast<std::uint32_t>(buffer[byte_offset]) |
        (static_cast<std::uint32_t>(buffer[byte_offset + 1U]) << 8U) |
        (static_cast<std::uint32_t>(buffer[byte_offset + 2U]) << 16U) |
        (static_cast<std::uint32_t>(buffer[byte_offset + 3U]) << 24U);
    std::int32_t value = 0;
    std::memcpy(&value, &bits, sizeof(value));
    return rt::Result<std::int32_t>::success(value);
}

inline rt::Result<std::int8_t> read_pdo_i8(const std::uint8_t *buffer, std::size_t pdo_length,
                                           std::size_t byte_offset) noexcept
{
    const rt::ErrorCode check = detail::check_pdo_slice(buffer, pdo_length, byte_offset, 1U);
    if (check != rt::ErrorCode::ok)
    {
        return rt::Result<std::int8_t>::failure(check);
    }
    std::int8_t value = 0;
    std::memcpy(&value, &buffer[byte_offset], sizeof(value));
    return rt::Result<std::int8_t>::success(value);
}

inline rt::ErrorCode write_pdo_le_u16(std::uint8_t *buffer, std::size_t pdo_length,
                                      std::size_t byte_offset, std::uint16_t value) noexcept
{
    const rt::ErrorCode check = detail::check_pdo_slice(buffer, pdo_length, byte_offset, 2U);
    if (check != rt::ErrorCode::ok)
    {
        return check;
    }
    buffer[byte_offset] = static_cast<std::uint8_t>(value & 0xFFU);
    buffer[byte_offset + 1U] = static_cast<std::uint8_t>((value >> 8U) & 0xFFU);
    return rt::ErrorCode::ok;
}

inline rt::ErrorCode write_pdo_le_i16(std::uint8_t *buffer, std::size_t pdo_length,
                                      std::size_t byte_offset, std::int16_t value) noexcept
{
    const rt::ErrorCode check = detail::check_pdo_slice(buffer, pdo_length, byte_offset, 2U);
    if (check != rt::ErrorCode::ok)
    {
        return check;
    }
    std::uint16_t bits = 0U;
    std::memcpy(&bits, &value, sizeof(bits));
    buffer[byte_offset] = static_cast<std::uint8_t>(bits & 0xFFU);
    buffer[byte_offset + 1U] = static_cast<std::uint8_t>((bits >> 8U) & 0xFFU);
    return rt::ErrorCode::ok;
}

inline rt::ErrorCode write_pdo_le_u32(std::uint8_t *buffer, std::size_t pdo_length,
                                      std::size_t byte_offset, std::uint32_t value) noexcept
{
    const rt::ErrorCode check = detail::check_pdo_slice(buffer, pdo_length, byte_offset, 4U);
    if (check != rt::ErrorCode::ok)
    {
        return check;
    }
    buffer[byte_offset] = static_cast<std::uint8_t>(value & 0xFFU);
    buffer[byte_offset + 1U] = static_cast<std::uint8_t>((value >> 8U) & 0xFFU);
    buffer[byte_offset + 2U] = static_cast<std::uint8_t>((value >> 16U) & 0xFFU);
    buffer[byte_offset + 3U] = static_cast<std::uint8_t>((value >> 24U) & 0xFFU);
    return rt::ErrorCode::ok;
}

inline rt::ErrorCode write_pdo_le_i32(std::uint8_t *buffer, std::size_t pdo_length,
                                      std::size_t byte_offset, std::int32_t value) noexcept
{
    const rt::ErrorCode check = detail::check_pdo_slice(buffer, pdo_length, byte_offset, 4U);
    if (check != rt::ErrorCode::ok)
    {
        return check;
    }
    std::uint32_t bits = 0U;
    std::memcpy(&bits, &value, sizeof(bits));
    buffer[byte_offset] = static_cast<std::uint8_t>(bits & 0xFFU);
    buffer[byte_offset + 1U] = static_cast<std::uint8_t>((bits >> 8U) & 0xFFU);
    buffer[byte_offset + 2U] = static_cast<std::uint8_t>((bits >> 16U) & 0xFFU);
    buffer[byte_offset + 3U] = static_cast<std::uint8_t>((bits >> 24U) & 0xFFU);
    return rt::ErrorCode::ok;
}

inline rt::ErrorCode write_pdo_i8(std::uint8_t *buffer, std::size_t pdo_length,
                                  std::size_t byte_offset, std::int8_t value) noexcept
{
    const rt::ErrorCode check = detail::check_pdo_slice(buffer, pdo_length, byte_offset, 1U);
    if (check != rt::ErrorCode::ok)
    {
        return check;
    }
    std::memcpy(&buffer[byte_offset], &value, sizeof(value));
    return rt::ErrorCode::ok;
}

struct Cia402ProcessTraceRecord
{
    std::uint64_t cycle = 0U;
    bool has_sequence = false;
    std::uint64_t sequence = 0U;
    std::uint8_t tx_length = 0U;
    std::uint8_t tx_bytes[Cia402MaxPdoBytes] = {};
    bool rx_emitted = false;
    std::uint8_t rx_length = 0U;
    std::uint8_t rx_bytes[Cia402MaxPdoBytes] = {};
    Cia402StepOutcome outcome = Cia402StepOutcome::idle;
    axis::AxisStatus axis_status = axis::AxisStatus::disabled;
    rt::ErrorCode error = rt::ErrorCode::ok;
};

enum class Cia402TraceMismatchField : std::uint8_t
{
    none = 0,
    invalid_record,
    trace_length,
    cycle_index,
    sequence_number,
    tx_pdo_length,
    tx_pdo_bytes,
    rx_emission_flag,
    rx_pdo_length,
    rx_pdo_bytes,
    step_outcome,
    axis_status,
    error_code,
};

struct Cia402TraceComparison
{
    bool matched = true;
    std::size_t record_index = 0U;
    std::uint64_t expected_cycle = 0U;
    std::uint64_t actual_cycle = 0U;
    Cia402TraceMismatchField field = Cia402TraceMismatchField::none;
    std::size_t byte_offset = 0U;
};

inline bool is_valid_trace_record(const Cia402ProcessTraceRecord &record) noexcept
{
    return static_cast<std::size_t>(record.tx_length) <= Cia402MaxPdoBytes &&
           static_cast<std::size_t>(record.rx_length) <= Cia402MaxPdoBytes &&
           (record.rx_emitted || record.rx_length == 0U);
}

inline Cia402TraceComparison compare_pdo_traces(const Cia402ProcessTraceRecord *expected,
                                                std::size_t expected_count,
                                                const Cia402ProcessTraceRecord *actual,
                                                std::size_t actual_count) noexcept
{
    if ((expected_count > 0U && expected == nullptr) || (actual_count > 0U && actual == nullptr))
    {
        return {false, 0U, 0U, 0U, Cia402TraceMismatchField::invalid_record, 0U};
    }

    const std::size_t common = (expected_count < actual_count) ? expected_count : actual_count;
    for (std::size_t i = 0U; i < common; ++i)
    {
        const Cia402ProcessTraceRecord &exp = expected[i];
        const Cia402ProcessTraceRecord &act = actual[i];
        if (!is_valid_trace_record(exp) || !is_valid_trace_record(act))
        {
            return {false, i, exp.cycle, act.cycle, Cia402TraceMismatchField::invalid_record, 0U};
        }
        if (exp.cycle != act.cycle)
        {
            return {false, i, exp.cycle, act.cycle, Cia402TraceMismatchField::cycle_index, 0U};
        }
        if (exp.has_sequence != act.has_sequence ||
            (exp.has_sequence && exp.sequence != act.sequence))
        {
            return {false, i, exp.cycle, act.cycle, Cia402TraceMismatchField::sequence_number, 0U};
        }
        if (exp.tx_length != act.tx_length)
        {
            return {false, i, exp.cycle, act.cycle, Cia402TraceMismatchField::tx_pdo_length, 0U};
        }
        for (std::size_t b = 0U; b < static_cast<std::size_t>(exp.tx_length); ++b)
        {
            if (exp.tx_bytes[b] != act.tx_bytes[b])
            {
                return {false, i, exp.cycle, act.cycle, Cia402TraceMismatchField::tx_pdo_bytes, b};
            }
        }
        if (exp.rx_emitted != act.rx_emitted)
        {
            return {false, i, exp.cycle, act.cycle, Cia402TraceMismatchField::rx_emission_flag, 0U};
        }
        if (exp.rx_emitted)
        {
            if (exp.rx_length != act.rx_length)
            {
                return {false, i, exp.cycle, act.cycle, Cia402TraceMismatchField::rx_pdo_length,
                        0U};
            }
            for (std::size_t b = 0U; b < static_cast<std::size_t>(exp.rx_length); ++b)
            {
                if (exp.rx_bytes[b] != act.rx_bytes[b])
                {
                    return {false, i, exp.cycle, act.cycle, Cia402TraceMismatchField::rx_pdo_bytes,
                            b};
                }
            }
        }
        if (exp.outcome != act.outcome)
        {
            return {false, i, exp.cycle, act.cycle, Cia402TraceMismatchField::step_outcome, 0U};
        }
        if (exp.axis_status != act.axis_status)
        {
            return {false, i, exp.cycle, act.cycle, Cia402TraceMismatchField::axis_status, 0U};
        }
        if (exp.error != act.error)
        {
            return {false, i, exp.cycle, act.cycle, Cia402TraceMismatchField::error_code, 0U};
        }
    }

    for (std::size_t i = common; i < expected_count; ++i)
    {
        if (!is_valid_trace_record(expected[i]))
        {
            return {false, i, expected[i].cycle, 0U, Cia402TraceMismatchField::invalid_record, 0U};
        }
    }
    for (std::size_t i = common; i < actual_count; ++i)
    {
        if (!is_valid_trace_record(actual[i]))
        {
            return {false, i, 0U, actual[i].cycle, Cia402TraceMismatchField::invalid_record, 0U};
        }
    }
    if (expected_count != actual_count)
    {
        const std::uint64_t exp_cycle = (expected_count > common) ? expected[common].cycle : 0U;
        const std::uint64_t act_cycle = (actual_count > common) ? actual[common].cycle : 0U;
        return {false, common, exp_cycle, act_cycle, Cia402TraceMismatchField::trace_length, 0U};
    }
    return {};
}

inline rt::Result<std::uint64_t> compute_pdo_trace_digest(const Cia402ProcessTraceRecord *records,
                                                          std::size_t count) noexcept
{
    if (count > 0U && records == nullptr)
    {
        return rt::Result<std::uint64_t>::failure(rt::ErrorCode::invalid_argument);
    }
    std::uint64_t hash = 14695981039346656037ULL;
    hash = detail::fnv1a_u64(hash, static_cast<std::uint64_t>(count));
    for (std::size_t i = 0U; i < count; ++i)
    {
        const Cia402ProcessTraceRecord &rec = records[i];
        if (!is_valid_trace_record(rec))
        {
            return rt::Result<std::uint64_t>::failure(rt::ErrorCode::invalid_argument);
        }
        hash = detail::fnv1a_u64(hash, rec.cycle);
        hash = detail::fnv1a_byte(hash, rec.has_sequence ? 1U : 0U);
        hash = detail::fnv1a_u64(hash, rec.has_sequence ? rec.sequence : 0U);
        hash = detail::fnv1a_byte(hash, rec.tx_length);
        for (std::size_t b = 0U; b < static_cast<std::size_t>(rec.tx_length); ++b)
        {
            hash = detail::fnv1a_byte(hash, rec.tx_bytes[b]);
        }
        hash = detail::fnv1a_byte(hash, rec.rx_emitted ? 1U : 0U);
        hash = detail::fnv1a_byte(hash, rec.rx_emitted ? rec.rx_length : 0U);
        if (rec.rx_emitted)
        {
            for (std::size_t b = 0U; b < static_cast<std::size_t>(rec.rx_length); ++b)
            {
                hash = detail::fnv1a_byte(hash, rec.rx_bytes[b]);
            }
        }
        hash = detail::fnv1a_byte(hash, static_cast<std::uint8_t>(rec.outcome));
        hash = detail::fnv1a_byte(hash, static_cast<std::uint8_t>(rec.axis_status));
        hash = detail::fnv1a_byte(hash, static_cast<std::uint8_t>(rec.error));
    }
    return rt::Result<std::uint64_t>::success(hash);
}

} // namespace plcopen::core::adapters
