#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <sstream>
#include <string>

#include "read_only_telemetry.h"
#include "win32_port_path.h"

namespace
{

using plcopen::core::adapters::FeetechInstruction;
using plcopen::core::adapters::FeetechPacket;
using plcopen::tools::so101::JointTelemetrySummary;
using plcopen::tools::so101::ProbeResult;
using plcopen::tools::so101::ReadResult;
using plcopen::tools::so101::ServoConfigSnapshot;
using plcopen::tools::so101::So101JointCount;
using plcopen::tools::so101::TelemetryCycleSample;
using plcopen::tools::so101::telemetry_complete;

int fail(const char *name)
{
    std::printf("FAIL %s\n", name);
    return 1;
}

struct FakeClock : std::chrono::steady_clock
{
    using time_point = std::chrono::time_point<FakeClock>;
    inline static time_point current{};
    static time_point now() noexcept { return current; }
};

class QueuedFakeTransport
{
public:
    bool discard_input()
    {
        if(!discard_ok) return false;
        rx_pos = 0;
        rx_size = 0;
        return true;
    }

    bool write_all(const std::uint8_t *bytes, std::size_t size)
    {
        if(!write_ok || tx_packet_count >= MaxPackets || size > 64) return false;
        tx_sizes[tx_packet_count] = size;
        for(std::size_t i = 0; i < size; ++i) {
            tx_packets[tx_packet_count][i] = bytes[i];
        }
        // Verify strictly read-only instruction codes (PING=0x01, READ=0x02, SYNC_READ=0x82)
        if(size >= 5) {
            const std::uint8_t ins = bytes[4];
            if(ins != 0x01 && ins != 0x02 && ins != 0x82) {
                saw_forbidden_write = true;
            }
        }
        if(echo_tx_to_rx) {
            append_rx(bytes, size);
        }
        if(tx_packet_count < scripted_reply_count) {
            append_rx(scripted_replies[tx_packet_count],
                      scripted_reply_sizes[tx_packet_count]);
        }
        ++tx_packet_count;
        return true;
    }

    ReadResult read_byte(std::uint8_t &byte, int)
    {
        if(read_error) return ReadResult::error;
        if(rx_pos >= rx_size) return ReadResult::timeout;
        byte = rx_bytes[rx_pos++];
        FakeClock::current += byte_time;
        return ReadResult::byte;
    }

    void queue_reply(const FeetechPacket &packet)
    {
        if(scripted_reply_count >= MaxPackets) return;
        scripted_reply_sizes[scripted_reply_count] = packet.size;
        for(std::size_t i = 0; i < packet.size; ++i) {
            scripted_replies[scripted_reply_count][i] = packet.bytes[i];
        }
        ++scripted_reply_count;
    }

    void queue_concatenated_replies(const FeetechPacket *packets,
                                    std::size_t count)
    {
        if(scripted_reply_count >= MaxPackets) return;
        std::size_t offset = 0;
        for(std::size_t p = 0; p < count; ++p) {
            for(std::size_t i = 0; i < packets[p].size && offset < 256; ++i) {
                scripted_replies[scripted_reply_count][offset++] =
                    packets[p].bytes[i];
            }
        }
        scripted_reply_sizes[scripted_reply_count] = offset;
        ++scripted_reply_count;
    }

    static constexpr std::size_t MaxPackets = 8;
    bool discard_ok = true;
    bool write_ok = true;
    bool read_error = false;
    bool echo_tx_to_rx = false;
    bool saw_forbidden_write = false;
    std::chrono::microseconds byte_time{100};

    std::uint8_t tx_packets[MaxPackets][64] = {};
    std::size_t tx_sizes[MaxPackets] = {};
    std::size_t tx_packet_count = 0;

    std::uint8_t scripted_replies[MaxPackets][256] = {};
    std::size_t scripted_reply_sizes[MaxPackets] = {};
    std::size_t scripted_reply_count = 0;

    std::uint8_t rx_bytes[512] = {};
    std::size_t rx_pos = 0;
    std::size_t rx_size = 0;

private:
    void append_rx(const std::uint8_t *bytes, std::size_t size)
    {
        for(std::size_t i = 0; i < size && rx_size < sizeof(rx_bytes); ++i) {
            rx_bytes[rx_size++] = bytes[i];
        }
    }
};

int check_win32_com_path_normalization()
{
    char out[32] = {};
    if(!plcopen::tools::so101::format_win32_com_path("COM3", out, sizeof(out)) ||
       std::strcmp(out, "\\\\.\\COM3") != 0) {
        return fail("COM3 normalization");
    }
    if(!plcopen::tools::so101::format_win32_com_path("com14", out, sizeof(out)) ||
       std::strcmp(out, "\\\\.\\COM14") != 0) {
        return fail("com14 lowercase multi-digit normalization");
    }
    if(!plcopen::tools::so101::format_win32_com_path("\\\\.\\COM8", out,
                                                     sizeof(out)) ||
       std::strcmp(out, "\\\\.\\COM8") != 0) {
        return fail("already prefixed path");
    }
    if(plcopen::tools::so101::format_win32_com_path("", out, sizeof(out)) ||
       plcopen::tools::so101::format_win32_com_path(nullptr, out, sizeof(out)) ||
       plcopen::tools::so101::format_win32_com_path("COM", out, sizeof(out)) ||
       plcopen::tools::so101::format_win32_com_path("COM3A", out, sizeof(out)) ||
       plcopen::tools::so101::format_win32_com_path("COM12", out, 8)) {
        return fail("invalid com paths rejected");
    }
    return 0;
}

int check_read_servo_config_and_echo_immunity()
{
    QueuedFakeTransport transport;
    transport.echo_tx_to_rx = true;

    // Reply 1: addr 3..12 (10 bytes): Model=777 (0x0309), ..., Min=120, Max=3950
    const std::uint8_t block_a[10] = {
        0x09, 0x03, // 3..4: Model 777 (STS3215)
        0x01,       // 5: ID
        0x00,       // 6: Baud
        0x00,       // 7: Return delay
        0x01,       // 8: Response status level
        0x78, 0x00, // 9..10: Min limit = 120
        0x6E, 0x0F  // 11..12: Max limit = 3950
    };
    FeetechPacket reply_a{};
    plcopen::core::adapters::encode_status(2, 0x00, block_a, 10, reply_a);
    transport.queue_reply(reply_a);

    // Reply 2: addr 31..40 (10 bytes): Homing_Offset = -150 (bit11=0x0800 | 150 = 0x0896),
    // Operating_Mode = 0, ..., Torque_Enable = 0
    const std::uint8_t block_b[10] = {
        0x96, 0x08, // 31..32: Homing_Offset = -150
        0x00,       // 33: Operating_Mode = 0
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00        // 40: Torque_Enable = 0
    };
    FeetechPacket reply_b{};
    plcopen::core::adapters::encode_status(2, 0x04, block_b, 10, reply_b);
    transport.queue_reply(reply_b);

    ServoConfigSnapshot snapshot{};
    const ProbeResult res =
        plcopen::tools::so101::read_servo_config<FakeClock>(transport, 2, 20, snapshot);
    if(res != ProbeResult::found || transport.saw_forbidden_write ||
       !snapshot.present || snapshot.id != 2 ||
       snapshot.model_number != 777 || snapshot.min_position_limit != 120 ||
       snapshot.max_position_limit != 3950 ||
       snapshot.homing_offset_counts != -150 ||
       snapshot.operating_mode != 0 || snapshot.torque_enable != 0 ||
       snapshot.raw_status != 0x04) {
        return fail("servo config read and bit11 offset decode");
    }

    QueuedFakeTransport late;
    late.byte_time = std::chrono::microseconds(63);
    late.queue_reply(reply_a);
    late.queue_reply(reply_b);
    if(plcopen::tools::so101::read_servo_config<FakeClock>(late, 2, 1, snapshot) !=
           ProbeResult::timeout || snapshot.present || late.tx_packet_count != 1) {
        return fail("late config reply cannot count as complete");
    }
    return 0;
}

int check_sync_read_and_summary()
{
    QueuedFakeTransport transport;
    transport.echo_tx_to_rx = true;

    FeetechPacket replies[6] = {};
    for(std::uint8_t id = 1; id <= 6; ++id) {
        const std::uint16_t pos = static_cast<std::uint16_t>(2048 + id * 10);
        const std::uint16_t vel =
            plcopen::core::adapters::encode_sign_magnitude(-20 * id, 0x8000u);
        const std::uint16_t load =
            plcopen::core::adapters::encode_sign_magnitude(-5 * id, 0x0400u);
        const std::uint8_t present[8] = {
            static_cast<std::uint8_t>(pos & 0xFFu),
            static_cast<std::uint8_t>(pos >> 8),
            static_cast<std::uint8_t>(vel & 0xFFu),
            static_cast<std::uint8_t>(vel >> 8),
            static_cast<std::uint8_t>(load & 0xFFu),
            static_cast<std::uint8_t>(load >> 8),
            121, // 12.1 V
            31   // 31 C
        };
        plcopen::core::adapters::encode_status(id, id == 6 ? 0x01 : 0x00,
                                               present, 8, replies[id - 1]);
    }
    transport.queue_concatenated_replies(replies, 6);

    // Cycle 2: joint 4 drops out, others shift by +3 counts
    FeetechPacket partial_replies[5] = {};
    std::size_t out_idx = 0;
    for(std::uint8_t id = 1; id <= 6; ++id) {
        if(id == 4) continue;
        const std::uint16_t pos = static_cast<std::uint16_t>(2048 + id * 10 + 3);
        const std::uint8_t present[8] = {
            static_cast<std::uint8_t>(pos & 0xFFu),
            static_cast<std::uint8_t>(pos >> 8),
            0, 0, 0, 0, 120, 33
        };
        plcopen::core::adapters::encode_status(id, 0x00, present, 8,
                                               partial_replies[out_idx++]);
    }
    transport.queue_concatenated_replies(partial_replies, 5);

    TelemetryCycleSample samples[2] = {};
    const auto origin = FakeClock::now();
    samples[0].tick = 0;
    if(plcopen::tools::so101::poll_sync_read_present(transport, 15,
                                                     samples[0], origin) !=
           ProbeResult::found ||
       samples[0].fresh_joints != 6 || transport.saw_forbidden_write ||
       samples[0].joints[0].position_counts != 2058 ||
       samples[0].joints[0].velocity_steps_s != -20 ||
       samples[0].joints[0].load_counts != -5 ||
       samples[0].joints[5].raw_status != 0x01) {
        return fail("sync_read full 6-joint cycle");
    }

    // One 14-byte echo, then one 14-byte status frame per joint.
    if(std::fabs(samples[0].joints[0].host_rx_ms - 2.8) > 1e-9 ||
       std::fabs(samples[0].joints[5].host_rx_ms - 9.8) > 1e-9) {
        return fail("host time must identify each complete joint reply");
    }
    samples[1].tick = 1;
    FakeClock::current = origin + std::chrono::milliseconds(20);
    if(plcopen::tools::so101::poll_sync_read_present(transport, 15,
                                                     samples[1], origin) !=
           ProbeResult::timeout ||
       samples[1].fresh_joints != 5 || samples[1].joints[3].fresh ||
       samples[1].host_time_ms != 20.0 ||
       std::fabs(samples[1].joints[5].host_rx_ms - 28.4) > 1e-9) {
        return fail("sync_read partial cycle timeout");
    }

    std::array<JointTelemetrySummary, So101JointCount> summary{};
    plcopen::tools::so101::summarize_telemetry(samples, 1, 20.0, summary);
    if(!telemetry_complete(6, summary) || telemetry_complete(5, summary)) {
        return fail("full capture requires all six configurations");
    }
    plcopen::tools::so101::summarize_telemetry(samples, 2, 40.0, summary);
    if(telemetry_complete(6, summary)) {
        return fail("a joint seen once must not hide a later dropout");
    }
    if(summary[0].fresh_count != 2 || summary[0].missing_count != 0 ||
       summary[0].p2p_counts != 3 ||
       std::fabs(summary[0].max_fresh_gap_ms - 20.0) > 1e-9 ||
       summary[0].max_temperature_c != 33 ||
       summary[3].fresh_count != 1 || summary[3].missing_count != 1 ||
       std::fabs(summary[3].max_fresh_gap_ms - 33.0) > 1e-9 ||
       std::fabs(summary[5].max_fresh_gap_ms - 18.6) > 1e-9 ||
       summary[5].status_or_mask != 0x01) {
        return fail("telemetry summary metrics");
    }
    return 0;
}

int check_duplicate_and_late_reply()
{
    QueuedFakeTransport transport;
    // Three 14-byte replies: byte 41 arrives at 3.936 ms, byte 42 at 4.032 ms.
    transport.byte_time = std::chrono::microseconds(96);
    FeetechPacket replies[3] = {};
    for(std::size_t i = 0; i < 3; ++i) {
        const std::uint8_t payload[8] = {static_cast<std::uint8_t>(10 + i)};
        plcopen::core::adapters::encode_status(i < 2 ? 5 : 2, 0, payload, 8, replies[i]);
    }
    transport.queue_concatenated_replies(replies, 3);
    TelemetryCycleSample sample{};
    const auto result = plcopen::tools::so101::poll_sync_read_present(
        transport, 4, sample, FakeClock::now());
    if(result != ProbeResult::timeout || sample.fresh_joints != 1 ||
       sample.joints[1].fresh || !sample.joints[4].fresh ||
       sample.joints[4].position_counts != 10 ||
       std::fabs(sample.joints[4].host_rx_ms - 1.344) > 1e-9) {
        return fail("duplicate and late replies must not replace a valid sample");
    }
    return 0;
}

int check_csv_receive_times()
{
    TelemetryCycleSample sample{};
    sample.fresh_joints = 3;
    sample.joints[0].fresh = true;
    sample.joints[2].fresh = true;
    sample.joints[2].host_rx_ms = 1.25;
    sample.joints[5].fresh = true;
    sample.joints[5].host_rx_ms = 3.5;
    std::ostringstream out;
    if(!plcopen::tools::so101::write_telemetry_csv(out, &sample, 1)) {
        return fail("telemetry CSV serialization");
    }
    const std::string csv = out.str();
    if(csv.find("temperature_c_6,host_rx_ms_1,host_rx_ms_2,host_rx_ms_3,"
                "host_rx_ms_4,host_rx_ms_5,host_rx_ms_6\n") == std::string::npos ||
       csv.find(",0,,1.25,,,3.5\n") == std::string::npos) {
        return fail("CSV must distinguish a zero receipt time from a missing reply");
    }
    return 0;
}

} // namespace

int main()
{
    if(check_win32_com_path_normalization() != 0 ||
       check_read_servo_config_and_echo_immunity() != 0 ||
       check_sync_read_and_summary() != 0 ||
       check_duplicate_and_late_reply() != 0 ||
       check_csv_receive_times() != 0) {
        return 1;
    }
    std::printf("PASS SO-ARM101 read-only telemetry tests\n");
    return 0;
}
