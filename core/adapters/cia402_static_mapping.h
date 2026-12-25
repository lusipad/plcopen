#pragma once

// KB-117: static CiA 402 drive topology descriptor, pre-motion admission
// verifier, and gated PDO field mapper (doc/compliance/f3-static-drive-mapping-semantics.md).
// Zero heap allocation, zero OS or XML dependency, and zero hardcoded vendor
// or unverified product-code defaults.

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "adapters/cia402_axis_coordinator.h"
#include "adapters/cia402_pdo_replay.h"
#include "rt/error.h"

namespace plcopen::core::adapters
{

inline constexpr std::size_t Cia402MaxPdoEntries = 12U;
inline constexpr std::uint8_t Cia402PolarityPositionInvertBit = 0x80U;

inline constexpr std::uint16_t Cia402ObjPadding = 0x0000U;
inline constexpr std::uint16_t Cia402ObjErrorCode = 0x603FU;
inline constexpr std::uint16_t Cia402ObjControlword = 0x6040U;
inline constexpr std::uint16_t Cia402ObjStatusword = 0x6041U;
inline constexpr std::uint16_t Cia402ObjModeOperation = 0x6060U;
inline constexpr std::uint16_t Cia402ObjModeDisplay = 0x6061U;
inline constexpr std::uint16_t Cia402ObjActualPosition = 0x6064U;
inline constexpr std::uint16_t Cia402ObjTargetPosition = 0x607AU;

struct Cia402PdoEntrySpec
{
    std::uint16_t index = 0U;
    std::uint8_t subindex = 0U;
    std::uint8_t bit_length = 0U;
    std::uint8_t byte_offset = 0U;
};

enum class Cia402ModeDisplaySource : std::uint8_t
{
    none = 0,
    tx_pdo,
    verified_sdo,
};

enum class Cia402MappingFault : std::uint8_t
{
    none = 0,
    invalid_profile,
    identity_mismatch,
    revision_mismatch,
    dc_cycle_mismatch,
    scale_or_polarity_mismatch,
    pdo_layout_mismatch,
    mode_display_mismatch,
};

struct Cia402StaticDriveProfile
{
    std::uint32_t config_version = 0U;
    std::uint32_t vendor_id = 0U;
    std::uint32_t product_code = 0U;
    std::uint32_t min_revision = 0U;
    std::uint32_t max_revision = 0U;
    std::uint32_t expected_dc_cycle_ns = 0U;
    std::uint32_t reference_counts_per_motor_rev = 0U;
    std::uint32_t gear_motor_revolutions = 0U;
    std::uint32_t gear_shaft_revolutions = 0U;
    double engineering_units_per_shaft_rev = 0.0;
    std::uint8_t expected_polarity = 0U;
    Cia402PositionScale scale{};
    Cia402ModeDisplaySource mode_display_source = Cia402ModeDisplaySource::none;
    std::uint16_t assigned_rx_pdo = 0U;
    std::uint8_t rx_byte_length = 0U;
    std::uint8_t rx_entry_count = 0U;
    Cia402PdoEntrySpec rx_entries[Cia402MaxPdoEntries] = {};
    std::uint16_t assigned_tx_pdo = 0U;
    std::uint8_t tx_byte_length = 0U;
    std::uint8_t tx_entry_count = 0U;
    Cia402PdoEntrySpec tx_entries[Cia402MaxPdoEntries] = {};
    bool use_rx_default_bytes = false;
    std::uint8_t rx_default_bytes[Cia402MaxPdoBytes] = {};
};

struct Cia402SlaveReadback
{
    std::uint32_t vendor_id = 0U;
    std::uint32_t product_code = 0U;
    std::uint32_t revision = 0U;
    bool dc_sync0_enabled = false;
    std::uint32_t dc_cycle_ns = 0U;
    std::uint32_t reference_counts_per_motor_rev = 0U;
    std::uint32_t gear_motor_revolutions = 0U;
    std::uint32_t gear_shaft_revolutions = 0U;
    std::uint8_t polarity = 0U;
    std::uint16_t assigned_rx_pdo = 0U;
    std::uint8_t rx_byte_length = 0U;
    std::uint8_t rx_entry_count = 0U;
    Cia402PdoEntrySpec rx_entries[Cia402MaxPdoEntries] = {};
    std::uint16_t assigned_tx_pdo = 0U;
    std::uint8_t tx_byte_length = 0U;
    std::uint8_t tx_entry_count = 0U;
    Cia402PdoEntrySpec tx_entries[Cia402MaxPdoEntries] = {};
    std::int8_t requested_mode_6060 = 0;
    bool mode_display_valid = false;
    std::int8_t mode_display_6061 = 0;
};

struct Cia402AdmissionReport
{
    rt::ErrorCode code = rt::ErrorCode::invalid_argument;
    Cia402MappingFault fault = Cia402MappingFault::invalid_profile;
    std::size_t entry_index = 0U;
};

namespace detail
{
struct ResolvedCia402Offsets
{
    std::uint8_t rx_controlword = 0U;
    std::uint8_t rx_target_position = 0U;
    bool has_rx_mode = false;
    std::uint8_t rx_mode = 0U;
    std::uint8_t tx_statusword = 0U;
    std::uint8_t tx_actual_position = 0U;
    bool has_tx_mode = false;
    std::uint8_t tx_mode = 0U;
    bool has_tx_error_code = false;
    std::uint8_t tx_error_code = 0U;
};

inline bool entries_equal(const Cia402PdoEntrySpec &lhs, const Cia402PdoEntrySpec &rhs) noexcept
{
    return lhs.index == rhs.index && lhs.subindex == rhs.subindex &&
           lhs.bit_length == rhs.bit_length && lhs.byte_offset == rhs.byte_offset;
}

inline bool validate_pdo_table(std::uint8_t byte_length, std::uint8_t entry_count,
                               const Cia402PdoEntrySpec *entries) noexcept
{
    if (entries == nullptr || byte_length == 0U ||
        static_cast<std::size_t>(byte_length) > Cia402MaxPdoBytes || entry_count == 0U ||
        static_cast<std::size_t>(entry_count) > Cia402MaxPdoEntries)
    {
        return false;
    }

    bool covered[Cia402MaxPdoBytes] = {};
    for (std::size_t i = 0U; i < static_cast<std::size_t>(entry_count); ++i)
    {
        const Cia402PdoEntrySpec &entry = entries[i];
        if (entry.bit_length < 8U || (entry.bit_length % 8U) != 0U)
        {
            return false;
        }
        const std::size_t width = static_cast<std::size_t>(entry.bit_length / 8U);
        const std::size_t offset = static_cast<std::size_t>(entry.byte_offset);
        const std::size_t total = static_cast<std::size_t>(byte_length);
        if (offset > total || width > (total - offset))
        {
            return false;
        }
        for (std::size_t b = offset; b < offset + width; ++b)
        {
            if (covered[b])
            {
                return false;
            }
            covered[b] = true;
        }
        if (entry.index != Cia402ObjPadding)
        {
            for (std::size_t j = 0U; j < i; ++j)
            {
                if (entries[j].index == entry.index && entries[j].subindex == entry.subindex)
                {
                    return false;
                }
            }
        }
    }

    for (std::size_t b = 0U; b < static_cast<std::size_t>(byte_length); ++b)
    {
        if (!covered[b])
        {
            return false;
        }
    }
    return true;
}

inline bool resolve_drive_profile(const Cia402StaticDriveProfile &profile,
                                  ResolvedCia402Offsets &offsets) noexcept
{
    if (profile.config_version == 0U || profile.vendor_id == 0U || profile.product_code == 0U ||
        profile.min_revision > profile.max_revision || profile.expected_dc_cycle_ns == 0U ||
        profile.reference_counts_per_motor_rev == 0U || profile.gear_motor_revolutions == 0U ||
        profile.gear_shaft_revolutions == 0U ||
        !std::isfinite(profile.engineering_units_per_shaft_rev) ||
        profile.engineering_units_per_shaft_rev <= 0.0 || !profile.scale.valid() ||
        profile.mode_display_source == Cia402ModeDisplaySource::none ||
        profile.assigned_rx_pdo == 0U || profile.assigned_tx_pdo == 0U)
    {
        return false;
    }

    const double abs_expected_scale =
        (static_cast<double>(profile.reference_counts_per_motor_rev) *
         static_cast<double>(profile.gear_motor_revolutions)) /
        (static_cast<double>(profile.gear_shaft_revolutions) *
         profile.engineering_units_per_shaft_rev);
    if (!std::isfinite(abs_expected_scale) || abs_expected_scale <= 0.0)
    {
        return false;
    }
    const bool invert_position =
        (profile.expected_polarity & Cia402PolarityPositionInvertBit) != 0U;
    const bool sign_matches = invert_position ? (profile.scale.counts_per_unit < 0.0)
                                              : (profile.scale.counts_per_unit > 0.0);
    if (!sign_matches)
    {
        return false;
    }
    const double signed_expected_scale =
        invert_position ? -abs_expected_scale : abs_expected_scale;
    const double scale_tol = 1e-9 * abs_expected_scale;
    if (std::fabs(profile.scale.counts_per_unit - signed_expected_scale) > scale_tol)
    {
        return false;
    }

    if (!validate_pdo_table(profile.rx_byte_length, profile.rx_entry_count, profile.rx_entries) ||
        !validate_pdo_table(profile.tx_byte_length, profile.tx_entry_count, profile.tx_entries))
    {
        return false;
    }

    offsets = {};
    bool has_cw = false;
    bool has_target = false;
    for (std::size_t i = 0U; i < static_cast<std::size_t>(profile.rx_entry_count); ++i)
    {
        const Cia402PdoEntrySpec &e = profile.rx_entries[i];
        if (e.index == Cia402ObjControlword && e.subindex == 0x00U)
        {
            if (e.bit_length != 16U)
            {
                return false;
            }
            has_cw = true;
            offsets.rx_controlword = e.byte_offset;
        }
        else if (e.index == Cia402ObjTargetPosition && e.subindex == 0x00U)
        {
            if (e.bit_length != 32U)
            {
                return false;
            }
            has_target = true;
            offsets.rx_target_position = e.byte_offset;
        }
        else if (e.index == Cia402ObjModeOperation && e.subindex == 0x00U)
        {
            if (e.bit_length != 8U)
            {
                return false;
            }
            offsets.has_rx_mode = true;
            offsets.rx_mode = e.byte_offset;
        }
    }
    if (!has_cw || !has_target)
    {
        return false;
    }

    bool has_sw = false;
    bool has_actual = false;
    for (std::size_t i = 0U; i < static_cast<std::size_t>(profile.tx_entry_count); ++i)
    {
        const Cia402PdoEntrySpec &e = profile.tx_entries[i];
        if (e.index == Cia402ObjStatusword && e.subindex == 0x00U)
        {
            if (e.bit_length != 16U)
            {
                return false;
            }
            has_sw = true;
            offsets.tx_statusword = e.byte_offset;
        }
        else if (e.index == Cia402ObjActualPosition && e.subindex == 0x00U)
        {
            if (e.bit_length != 32U)
            {
                return false;
            }
            has_actual = true;
            offsets.tx_actual_position = e.byte_offset;
        }
        else if (e.index == Cia402ObjModeDisplay && e.subindex == 0x00U)
        {
            if (e.bit_length != 8U)
            {
                return false;
            }
            offsets.has_tx_mode = true;
            offsets.tx_mode = e.byte_offset;
        }
        else if (e.index == Cia402ObjErrorCode && e.subindex == 0x00U)
        {
            if (e.bit_length != 16U)
            {
                return false;
            }
            offsets.has_tx_error_code = true;
            offsets.tx_error_code = e.byte_offset;
        }
    }
    if (!has_sw || !has_actual)
    {
        return false;
    }
    if (profile.mode_display_source == Cia402ModeDisplaySource::tx_pdo && !offsets.has_tx_mode)
    {
        return false;
    }
    if (profile.mode_display_source != Cia402ModeDisplaySource::tx_pdo &&
        profile.mode_display_source != Cia402ModeDisplaySource::verified_sdo)
    {
        return false;
    }
    return true;
}
inline Cia402AdmissionReport
verify_static_drive_admission_with_offsets(const Cia402StaticDriveProfile &profile,
                                           const Cia402SlaveReadback &readback,
                                           ResolvedCia402Offsets &offsets) noexcept
{
    offsets = {};
    if (!resolve_drive_profile(profile, offsets))
    {
        return {rt::ErrorCode::invalid_argument, Cia402MappingFault::invalid_profile, 0U};
    }
    if (readback.vendor_id != profile.vendor_id || readback.product_code != profile.product_code)
    {
        return {rt::ErrorCode::precondition_failed, Cia402MappingFault::identity_mismatch, 0U};
    }
    if (readback.revision < profile.min_revision || readback.revision > profile.max_revision)
    {
        return {rt::ErrorCode::precondition_failed, Cia402MappingFault::revision_mismatch, 0U};
    }
    if (!readback.dc_sync0_enabled || readback.dc_cycle_ns != profile.expected_dc_cycle_ns)
    {
        return {rt::ErrorCode::precondition_failed, Cia402MappingFault::dc_cycle_mismatch, 0U};
    }
    if (readback.reference_counts_per_motor_rev != profile.reference_counts_per_motor_rev ||
        readback.gear_motor_revolutions != profile.gear_motor_revolutions ||
        readback.gear_shaft_revolutions != profile.gear_shaft_revolutions ||
        readback.polarity != profile.expected_polarity)
    {
        return {rt::ErrorCode::precondition_failed, Cia402MappingFault::scale_or_polarity_mismatch,
                0U};
    }

    if (readback.assigned_rx_pdo != profile.assigned_rx_pdo ||
        readback.rx_byte_length != profile.rx_byte_length ||
        readback.rx_entry_count != profile.rx_entry_count)
    {
        return {rt::ErrorCode::precondition_failed, Cia402MappingFault::pdo_layout_mismatch, 0U};
    }
    for (std::size_t i = 0U; i < static_cast<std::size_t>(profile.rx_entry_count); ++i)
    {
        if (!entries_equal(readback.rx_entries[i], profile.rx_entries[i]))
        {
            return {rt::ErrorCode::precondition_failed, Cia402MappingFault::pdo_layout_mismatch, i};
        }
    }

    if (readback.assigned_tx_pdo != profile.assigned_tx_pdo ||
        readback.tx_byte_length != profile.tx_byte_length ||
        readback.tx_entry_count != profile.tx_entry_count)
    {
        return {rt::ErrorCode::precondition_failed, Cia402MappingFault::pdo_layout_mismatch, 0U};
    }
    for (std::size_t i = 0U; i < static_cast<std::size_t>(profile.tx_entry_count); ++i)
    {
        if (!entries_equal(readback.tx_entries[i], profile.tx_entries[i]))
        {
            return {rt::ErrorCode::precondition_failed, Cia402MappingFault::pdo_layout_mismatch, i};
        }
    }

    (void)readback.requested_mode_6060;
    if (!readback.mode_display_valid || readback.mode_display_6061 != Cia402ModeCsp)
    {
        return {rt::ErrorCode::precondition_failed, Cia402MappingFault::mode_display_mismatch, 0U};
    }
    return {rt::ErrorCode::ok, Cia402MappingFault::none, 0U};
}
} // namespace detail

inline rt::ErrorCode validate_drive_profile(const Cia402StaticDriveProfile &profile) noexcept
{
    detail::ResolvedCia402Offsets offsets{};
    return detail::resolve_drive_profile(profile, offsets) ? rt::ErrorCode::ok
                                                           : rt::ErrorCode::invalid_argument;
}

inline Cia402AdmissionReport
verify_static_drive_admission(const Cia402StaticDriveProfile &profile,
                              const Cia402SlaveReadback &readback) noexcept
{
    detail::ResolvedCia402Offsets offsets{};
    return detail::verify_static_drive_admission_with_offsets(profile, readback, offsets);
}

class Cia402StaticPdoMapper
{
  public:
    rt::ErrorCode admit(const Cia402StaticDriveProfile &profile,
                        const Cia402SlaveReadback &readback) noexcept
    {
        admitted_ = false;
        last_config_version_ = profile.config_version;
        detail::ResolvedCia402Offsets candidate_offsets{};
        const Cia402AdmissionReport report =
            detail::verify_static_drive_admission_with_offsets(profile, readback,
                                                               candidate_offsets);
        last_fault_ = report.fault;
        fault_entry_index_ = report.entry_index;
        if (report.code != rt::ErrorCode::ok)
        {
            return report.code;
        }
        profile_ = profile;
        offsets_ = candidate_offsets;
        sdo_mode_display_ = readback.mode_display_6061;
        admitted_ = true;
        return rt::ErrorCode::ok;
    }

    bool admitted() const noexcept { return admitted_; }
    std::uint32_t config_version() const noexcept { return last_config_version_; }
    Cia402MappingFault last_fault() const noexcept { return last_fault_; }
    std::size_t fault_entry_index() const noexcept { return fault_entry_index_; }
    bool has_error_code_603f() const noexcept { return admitted_ && offsets_.has_tx_error_code; }

    rt::ErrorCode unpack_error_code_603f(const std::uint8_t *tx_bytes, std::uint8_t tx_len,
                                         std::uint16_t &out_code) const noexcept
    {
        out_code = 0U;
        if (!admitted_)
        {
            return rt::ErrorCode::precondition_failed;
        }
        if (!offsets_.has_tx_error_code)
        {
            return rt::ErrorCode::unsupported;
        }
        if (tx_bytes == nullptr)
        {
            return rt::ErrorCode::invalid_argument;
        }
        if (tx_len != profile_.tx_byte_length)
        {
            return rt::ErrorCode::out_of_range;
        }
        const auto code = read_pdo_le_u16(tx_bytes, static_cast<std::size_t>(tx_len),
                                          static_cast<std::size_t>(offsets_.tx_error_code));
        if (!code)
        {
            return code.error();
        }
        out_code = code.value();
        return rt::ErrorCode::ok;
    }

    rt::ErrorCode unpack_tx(const std::uint8_t *tx_bytes, std::size_t tx_length,
                            Cia402CycleSample &sample) const noexcept
    {
        if (!admitted_)
        {
            return rt::ErrorCode::precondition_failed;
        }
        if (tx_bytes == nullptr)
        {
            return rt::ErrorCode::invalid_argument;
        }
        if (tx_length != static_cast<std::size_t>(profile_.tx_byte_length))
        {
            return rt::ErrorCode::out_of_range;
        }
        const auto sw =
            read_pdo_le_u16(tx_bytes, tx_length, static_cast<std::size_t>(offsets_.tx_statusword));
        const auto pos = read_pdo_le_i32(tx_bytes, tx_length,
                                         static_cast<std::size_t>(offsets_.tx_actual_position));
        if (!sw || !pos)
        {
            return rt::ErrorCode::out_of_range;
        }
        std::int8_t mode = sdo_mode_display_;
        if (profile_.mode_display_source == Cia402ModeDisplaySource::tx_pdo)
        {
            const auto inline_mode =
                read_pdo_i8(tx_bytes, tx_length, static_cast<std::size_t>(offsets_.tx_mode));
            if (!inline_mode)
            {
                return rt::ErrorCode::out_of_range;
            }
            mode = inline_mode.value();
        }
        sample.statusword = sw.value();
        sample.raw_position_counts = pos.value();
        sample.mode_display = mode;
        return rt::ErrorCode::ok;
    }

    rt::ErrorCode pack_rx(std::uint16_t controlword, std::int32_t target_counts,
                          std::uint8_t *rx_bytes, std::size_t rx_capacity,
                          std::uint8_t &out_rx_length) const noexcept
    {
        if (!admitted_)
        {
            return rt::ErrorCode::precondition_failed;
        }
        if (rx_bytes == nullptr)
        {
            return rt::ErrorCode::invalid_argument;
        }
        const std::size_t width = static_cast<std::size_t>(profile_.rx_byte_length);
        if (rx_capacity < width)
        {
            return rt::ErrorCode::out_of_range;
        }
        if (profile_.use_rx_default_bytes)
        {
            std::memcpy(rx_bytes, profile_.rx_default_bytes, width);
        }
        else
        {
            std::memset(rx_bytes, 0, width);
        }
        if (write_pdo_le_u16(rx_bytes, width, static_cast<std::size_t>(offsets_.rx_controlword),
                             controlword) != rt::ErrorCode::ok ||
            write_pdo_le_i32(rx_bytes, width, static_cast<std::size_t>(offsets_.rx_target_position),
                             target_counts) != rt::ErrorCode::ok)
        {
            return rt::ErrorCode::out_of_range;
        }
        if (offsets_.has_rx_mode &&
            write_pdo_i8(rx_bytes, width, static_cast<std::size_t>(offsets_.rx_mode),
                         Cia402ModeCsp) != rt::ErrorCode::ok)
        {
            return rt::ErrorCode::out_of_range;
        }
        out_rx_length = profile_.rx_byte_length;
        return rt::ErrorCode::ok;
    }

  private:
    Cia402StaticDriveProfile profile_{};
    detail::ResolvedCia402Offsets offsets_{};
    std::uint32_t last_config_version_ = 0U;
    std::int8_t sdo_mode_display_ = 0;
    bool admitted_ = false;
    Cia402MappingFault last_fault_ = Cia402MappingFault::invalid_profile;
    std::size_t fault_entry_index_ = 0U;
};

} // namespace plcopen::core::adapters
