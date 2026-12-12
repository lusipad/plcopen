#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <thread>
#include <vector>

#include "read_only_telemetry.h"
#include "serial_port.h"

namespace
{

using plcopen::tools::so101::DefaultSerialDeviceExample;
using plcopen::tools::so101::JointTelemetrySummary;
using plcopen::tools::so101::NativeSerial;
using plcopen::tools::so101::ProbeResult;
using plcopen::tools::so101::ServoConfigSnapshot;
using plcopen::tools::so101::So101JointCount;
using plcopen::tools::so101::TelemetryCycleSample;

int usage(const char *program)
{
    std::fprintf(
        stderr,
        "usage: %s %s [--cycles 250] [--rate-hz 50] [--timeout-ms 12] "
        "[--output telemetry.csv]\n",
        program, DefaultSerialDeviceExample);
    return 64;
}

bool parse_positive_int(const char *text, int &out)
{
    if(text == nullptr || text[0] == '\0') return false;
    char *end = nullptr;
    const long val = std::strtol(text, &end, 10);
    if(end == text || *end != '\0' || val <= 0 || val > 1000000) return false;
    out = static_cast<int>(val);
    return true;
}

} // namespace

int main(int argc, char **argv)
{
    if(argc < 2 || argv[1][0] == '-') return usage(argv[0]);

    const char *device = argv[1];
    int cycles = 250;
    int rate_hz = 50;
    int timeout_ms = 12;
    const char *output_path = nullptr;

    for(int i = 2; i < argc; i += 2) {
        if(i + 1 >= argc) return usage(argv[0]);
        if(std::strcmp(argv[i], "--cycles") == 0) {
            if(!parse_positive_int(argv[i + 1], cycles)) return usage(argv[0]);
        } else if(std::strcmp(argv[i], "--rate-hz") == 0) {
            if(!parse_positive_int(argv[i + 1], rate_hz) || rate_hz > 500) {
                return usage(argv[0]);
            }
        } else if(std::strcmp(argv[i], "--timeout-ms") == 0) {
            if(!parse_positive_int(argv[i + 1], timeout_ms) ||
               timeout_ms > 1000) {
                return usage(argv[0]);
            }
        } else if(std::strcmp(argv[i], "--output") == 0) {
            if(argv[i + 1][0] == '\0') return usage(argv[0]);
            output_path = argv[i + 1];
        } else {
            return usage(argv[0]);
        }
    }

    NativeSerial serial;
    if(!serial.open_port(device)) {
        std::fprintf(stderr, "SO101_TELEMETRY ERROR open=%s reason=%s\n",
                     device, serial.error_text());
        return 1;
    }

    std::printf(
        "SO101_TELEMETRY mode=read-only instructions=READ,SYNC_READ "
        "baud=1000000 device=%s cycles=%d rate_hz=%d timeout_ms=%d\n",
        device, cycles, rate_hz, timeout_ms);

    std::size_t configured_found = 0;
    for(std::uint8_t id = 1; id <= So101JointCount; ++id) {
        ServoConfigSnapshot cfg{};
        const ProbeResult res =
            plcopen::tools::so101::read_servo_config(serial, id, 100, cfg);
        if(res == ProbeResult::found) {
            ++configured_found;
            std::printf(
                "SO101_CONFIG id=%u model=%u mode=%u torque_enable=%u "
                "min_limit=%u max_limit=%u homing_offset=%d raw_status=0x%02X\n",
                static_cast<unsigned int>(id),
                static_cast<unsigned int>(cfg.model_number),
                static_cast<unsigned int>(cfg.operating_mode),
                static_cast<unsigned int>(cfg.torque_enable),
                static_cast<unsigned int>(cfg.min_position_limit),
                static_cast<unsigned int>(cfg.max_position_limit),
                cfg.homing_offset_counts,
                static_cast<unsigned int>(cfg.raw_status));
        } else if(res == ProbeResult::timeout) {
            std::printf("SO101_CONFIG missing id=%u\n",
                        static_cast<unsigned int>(id));
        } else {
            std::fprintf(stderr,
                         "SO101_TELEMETRY ERROR config_id=%u reason=%s\n",
                         static_cast<unsigned int>(id), serial.error_text());
            return 1;
        }
    }

    std::vector<TelemetryCycleSample> samples;
    samples.reserve(static_cast<std::size_t>(cycles));

    const auto period = std::chrono::microseconds(1000000 / rate_hz);
    const auto run_begin = std::chrono::steady_clock::now();

    for(int tick = 0; tick < cycles; ++tick) {
        TelemetryCycleSample sample{};
        sample.tick = static_cast<std::size_t>(tick);

        const ProbeResult res = plcopen::tools::so101::poll_sync_read_present(
            serial, timeout_ms, sample, run_begin);
        if(res == ProbeResult::io_error) {
            std::fprintf(stderr,
                         "SO101_TELEMETRY ERROR tick=%d reason=%s\n",
                         tick, serial.error_text());
            return 1;
        }
        samples.push_back(sample);

        const auto next_wakeup =
            run_begin + period * static_cast<std::ptrdiff_t>(tick + 1);
        std::this_thread::sleep_until(next_wakeup);
    }

    const double total_span_ms =
        std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - run_begin)
            .count();

    std::array<JointTelemetrySummary, So101JointCount> summary{};
    plcopen::tools::so101::summarize_telemetry(
        samples.data(), samples.size(), total_span_ms, summary);

    for(std::size_t j = 0; j < So101JointCount; ++j) {
        const JointTelemetrySummary &item = summary[j];
        std::printf(
            "SO101_TELEMETRY_JOINT id=%zu fresh=%zu missing=%zu "
            "max_gap_ms=%.3f min_counts=%u max_counts=%u p2p_counts=%u "
            "p2p_rad=%.6f voltage_v=%.1f max_temp_c=%u status_or=0x%02X\n",
            j + 1, item.fresh_count, item.missing_count, item.max_fresh_gap_ms,
            static_cast<unsigned int>(item.min_counts),
            static_cast<unsigned int>(item.max_counts),
            static_cast<unsigned int>(item.p2p_counts), item.p2p_rad,
            static_cast<double>(item.last_voltage_tenths_v) * 0.1,
            static_cast<unsigned int>(item.max_temperature_c),
            static_cast<unsigned int>(item.status_or_mask));
    }

    if(output_path != nullptr) {
        std::ofstream out(output_path, std::ios::out | std::ios::trunc);
        if(out) {
            plcopen::tools::so101::write_telemetry_csv(out, samples.data(), samples.size());
            out.close();
        }
        if(!out) {
            std::fprintf(stderr, "SO101_TELEMETRY ERROR write_csv=%s\n", output_path);
            return 1;
        }
    }

    if(!plcopen::tools::so101::telemetry_complete(configured_found, summary)) {
        std::printf("SO101_TELEMETRY INCOMPLETE configured=%zu cycles=%zu\n",
                    configured_found, samples.size());
        return 2;
    }
    std::printf("SO101_TELEMETRY PASS configured=6 cycles=%zu span_ms=%.3f\n",
                samples.size(), total_span_ms);
    return 0;
}
