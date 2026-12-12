#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <ostream>

#include "read_only_probe.h"

namespace plcopen::tools::so101
{

inline constexpr std::size_t So101JointCount = 6;

struct ServoConfigSnapshot
{
    bool present = false;
    std::uint8_t id = 0;
    std::uint8_t raw_status = 0;
    std::uint16_t model_number = 0;
    std::uint16_t min_position_limit = 0;
    std::uint16_t max_position_limit = 0;
    int homing_offset_counts = 0;
    std::uint8_t operating_mode = 0;
    std::uint8_t torque_enable = 0;
};

struct ServoPresentSample
{
    bool fresh = false;
    double host_rx_ms = 0.0;
    std::uint8_t raw_status = 0;
    std::uint16_t position_counts = 0;
    double position_rad = 0.0;
    int velocity_steps_s = 0;
    int load_counts = 0;
    std::uint8_t voltage_tenths_v = 0;
    std::uint8_t temperature_c = 0;
};

struct TelemetryCycleSample
{
    std::size_t tick = 0;
    double host_time_ms = 0.0;
    double read_duration_us = 0.0;
    std::size_t fresh_joints = 0;
    std::array<ServoPresentSample, So101JointCount> joints{};
};

struct JointTelemetrySummary
{
    std::size_t fresh_count = 0;
    std::size_t missing_count = 0;
    double max_fresh_gap_ms = 0.0;
    std::uint16_t min_counts = 0;
    std::uint16_t max_counts = 0;
    std::uint16_t p2p_counts = 0;
    double p2p_rad = 0.0;
    std::uint8_t last_voltage_tenths_v = 0;
    std::uint8_t max_temperature_c = 0;
    std::uint8_t status_or_mask = 0;
};

inline std::uint16_t decode_le16(const std::uint8_t *bytes)
{
    return static_cast<std::uint16_t>(
        static_cast<std::uint16_t>(bytes[0]) |
        (static_cast<std::uint16_t>(bytes[1]) << 8));
}

template<typename Clock = std::chrono::steady_clock, typename Transport>
ProbeResult read_register_block(Transport &transport, std::uint8_t id,
                                std::uint8_t start_address,
                                std::uint8_t length, int timeout_ms,
                                std::uint8_t *out_bytes,
                                std::uint8_t &raw_status)
{
    // Note: length != 2 ensures response parameter_count differs from READ request
    // parameter_count (2), guaranteeing immunity to half-duplex TX echo.
    if(id == 0 || id >= 0xFE || length == 0 || length == 2 || length > 64 ||
       timeout_ms <= 0 || out_bytes == nullptr) {
        return ProbeResult::invalid_argument;
    }
    if(!transport.discard_input()) return ProbeResult::io_error;

    const std::uint8_t params[2] = {start_address, length};
    core::adapters::FeetechPacket request{};
    if(core::adapters::encode_instruction(
           id, core::adapters::FeetechInstruction::read, params, 2, request) !=
       core::rt::ErrorCode::ok) {
        return ProbeResult::invalid_argument;
    }
    if(!transport.write_all(request.bytes, request.size)) {
        return ProbeResult::io_error;
    }

    core::adapters::FeetechParser parser;
    core::adapters::FeetechFrame frame{};
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
    while(true) {
        const auto now = Clock::now();
        if(now >= deadline) return ProbeResult::timeout;
        const auto remaining =
            std::chrono::ceil<std::chrono::milliseconds>(deadline - now).count();

        std::uint8_t byte = 0;
        const ReadResult read =
            transport.read_byte(byte, static_cast<int>(remaining));
        if(read == ReadResult::timeout) return ProbeResult::timeout;
        if(read == ReadResult::error) return ProbeResult::io_error;

        parser.push(byte, frame);
        if(frame.ready && frame.id == id && frame.parameter_count == length) {
            if(Clock::now() >= deadline) return ProbeResult::timeout;
            for(std::size_t i = 0; i < length; ++i) {
                out_bytes[i] = frame.parameters[i];
            }
            raw_status = frame.error;
            return ProbeResult::found;
        }
    }
}

template<typename Clock = std::chrono::steady_clock, typename Transport>
ProbeResult read_servo_config(Transport &transport, std::uint8_t id,
                              int timeout_ms, ServoConfigSnapshot &snapshot)
{
    snapshot = {};
    snapshot.id = id;

    std::uint8_t block_a[10] = {};
    std::uint8_t status_a = 0;
    const ProbeResult res_a =
        read_register_block<Clock>(transport, id, 3, 10, timeout_ms, block_a, status_a);
    if(res_a != ProbeResult::found) return res_a;

    std::uint8_t block_b[10] = {};
    std::uint8_t status_b = 0;
    const ProbeResult res_b = read_register_block<Clock>(
        transport, id, 31, 10, timeout_ms, block_b, status_b);
    if(res_b != ProbeResult::found) return res_b;

    snapshot.present = true;
    snapshot.raw_status = static_cast<std::uint8_t>(status_a | status_b);
    snapshot.model_number = decode_le16(&block_a[0]);
    snapshot.min_position_limit = decode_le16(&block_a[6]);
    snapshot.max_position_limit = decode_le16(&block_a[8]);
    snapshot.homing_offset_counts = core::adapters::decode_sign_magnitude(
        decode_le16(&block_b[0]), 0x0800u);
    snapshot.operating_mode = block_b[2];
    snapshot.torque_enable = block_b[9];
    return ProbeResult::found;
}

template<typename Transport, typename Clock>
ProbeResult poll_sync_read_present(Transport &transport, int timeout_ms,
                                   TelemetryCycleSample &sample,
                                   std::chrono::time_point<Clock> run_begin)
{
    if(timeout_ms <= 0) return ProbeResult::invalid_argument;
    sample.host_time_ms =
        std::chrono::duration<double, std::milli>(Clock::now() - run_begin).count();
    sample.fresh_joints = 0;
    for(auto &joint : sample.joints) joint = {};

    if(!transport.discard_input()) return ProbeResult::io_error;

    const std::uint8_t params[2 + So101JointCount] = {56, 8, 1, 2, 3, 4, 5, 6};
    core::adapters::FeetechPacket request{};
    if(core::adapters::encode_instruction(
           0xFE, core::adapters::FeetechInstruction::sync_read, params,
           sizeof(params), request) != core::rt::ErrorCode::ok) {
        return ProbeResult::invalid_argument;
    }

    const auto io_begin = Clock::now();
    if(!transport.write_all(request.bytes, request.size)) {
        return ProbeResult::io_error;
    }

    core::adapters::FeetechParser parser;
    core::adapters::FeetechFrame frame{};
    const auto deadline = io_begin + std::chrono::milliseconds(timeout_ms);

    while(sample.fresh_joints < So101JointCount) {
        const auto now = Clock::now();
        if(now >= deadline) break;
        const auto remaining =
            std::chrono::ceil<std::chrono::milliseconds>(deadline - now).count();

        std::uint8_t byte = 0;
        const ReadResult read =
            transport.read_byte(byte, static_cast<int>(remaining));
        if(read == ReadResult::timeout) break;
        if(read == ReadResult::error) return ProbeResult::io_error;

        parser.push(byte, frame);
        if(frame.ready && frame.id >= 1 && frame.id <= So101JointCount &&
           frame.parameter_count == 8) {
            const auto received = Clock::now();
            if(received >= deadline) break;
            const std::size_t index = static_cast<std::size_t>(frame.id - 1);
            ServoPresentSample &joint = sample.joints[index];
            if(joint.fresh) continue;
            joint.fresh = true;
            ++sample.fresh_joints;
            joint.host_rx_ms =
                std::chrono::duration<double, std::milli>(received - run_begin).count();
            joint.raw_status = frame.error;
            joint.position_counts = decode_le16(&frame.parameters[0]);
            joint.position_rad =
                (static_cast<int>(joint.position_counts) - 2048) *
                core::adapters::FeetechConfig::RadiansPerCount;
            joint.velocity_steps_s = core::adapters::decode_sign_magnitude(
                decode_le16(&frame.parameters[2]), 0x8000u);
            joint.load_counts = core::adapters::decode_sign_magnitude(
                decode_le16(&frame.parameters[4]), 0x0400u);
            joint.voltage_tenths_v = frame.parameters[6];
            joint.temperature_c = frame.parameters[7];
        }
    }

    const auto io_end = Clock::now();
    sample.read_duration_us =
        std::chrono::duration<double, std::micro>(io_end - io_begin).count();

    return sample.fresh_joints == So101JointCount ? ProbeResult::found
                                                  : ProbeResult::timeout;
}

inline void summarize_telemetry(
    const TelemetryCycleSample *samples, std::size_t sample_count,
    double total_span_ms,
    std::array<JointTelemetrySummary, So101JointCount> &summary)
{
    for(std::size_t j = 0; j < So101JointCount; ++j) {
        JointTelemetrySummary &item = summary[j];
        item = {};
        double last_fresh_ms = 0.0;
        bool has_fresh = false;

        for(std::size_t i = 0; i < sample_count; ++i) {
            const ServoPresentSample &joint = samples[i].joints[j];
            if(!joint.fresh) {
                ++item.missing_count;
                continue;
            }
            const double t_ms = joint.host_rx_ms;
            const double gap_ms = t_ms - last_fresh_ms;
            if(gap_ms > item.max_fresh_gap_ms) item.max_fresh_gap_ms = gap_ms;
            last_fresh_ms = t_ms;

            if(!has_fresh) {
                item.min_counts = joint.position_counts;
                item.max_counts = joint.position_counts;
                has_fresh = true;
            } else {
                if(joint.position_counts < item.min_counts) {
                    item.min_counts = joint.position_counts;
                }
                if(joint.position_counts > item.max_counts) {
                    item.max_counts = joint.position_counts;
                }
            }
            ++item.fresh_count;
            item.last_voltage_tenths_v = joint.voltage_tenths_v;
            if(joint.temperature_c > item.max_temperature_c) {
                item.max_temperature_c = joint.temperature_c;
            }
            item.status_or_mask =
                static_cast<std::uint8_t>(item.status_or_mask | joint.raw_status);
        }

        if(!has_fresh) {
            item.max_fresh_gap_ms = total_span_ms;
        } else {
            const double tail_gap_ms = total_span_ms - last_fresh_ms;
            if(tail_gap_ms > item.max_fresh_gap_ms) {
                item.max_fresh_gap_ms = tail_gap_ms;
            }
            item.p2p_counts =
                static_cast<std::uint16_t>(item.max_counts - item.min_counts);
            item.p2p_rad = static_cast<double>(item.p2p_counts) *
                           core::adapters::FeetechConfig::RadiansPerCount;
        }
    }
}

inline bool telemetry_complete(
    std::size_t configured,
    const std::array<JointTelemetrySummary, So101JointCount> &summary)
{
    if(configured != So101JointCount) return false;
    for(const auto &item : summary) {
        if(item.fresh_count == 0 || item.missing_count != 0) return false;
    }
    return true;
}

inline bool write_telemetry_csv(std::ostream &out,
                                const TelemetryCycleSample *samples,
                                std::size_t count)
{
    out << "tick,host_time_ms,read_duration_us,fresh_joints";
    for(std::size_t j = 1; j <= So101JointCount; ++j) {
        out << ",fresh_" << j
            << ",raw_status_" << j
            << ",counts_" << j
            << ",position_rad_" << j
            << ",velocity_steps_s_" << j
            << ",load_counts_" << j
            << ",voltage_tenths_v_" << j
            << ",temperature_c_" << j;
    }
    for(std::size_t j = 1; j <= So101JointCount; ++j) {
        out << ",host_rx_ms_" << j;
    }
    out << '\n' << std::setprecision(17);

    for(std::size_t i = 0; i < count; ++i) {
        const TelemetryCycleSample &sample = samples[i];
        out << sample.tick << ','
            << sample.host_time_ms << ','
            << sample.read_duration_us << ','
            << sample.fresh_joints;
        for(const auto &joint : sample.joints) {
            out << ',' << (joint.fresh ? 1 : 0)
                << ',' << static_cast<unsigned int>(joint.raw_status)
                << ',' << joint.position_counts
                << ',' << joint.position_rad
                << ',' << joint.velocity_steps_s
                << ',' << joint.load_counts
                << ',' << static_cast<unsigned int>(joint.voltage_tenths_v)
                << ',' << static_cast<unsigned int>(joint.temperature_c);
        }
        for(const auto &joint : sample.joints) {
            out << ',';
            if(joint.fresh) out << joint.host_rx_ms;
        }
        out << '\n';
    }
    return out.good();
}

} // namespace plcopen::tools::so101
