// X5 default-gate contract tests. These tests use only process memory and
// threads; named shared memory and child processes belong to the explicit
// integration harness (AGENTS.md test-safety boundary).

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <new>
#include <thread>

#include "adapters/cia402_fieldbus_bridge.h"
#include "adapters/ipc_transport.h"
#include "rt/ipc_channel.h"

namespace
{

using namespace plcopen::core;

bool g_alloc_frozen = false;
int g_alloc_violations = 0;

void *allocate(std::size_t size)
{
    if(g_alloc_frozen) {
        ++g_alloc_violations;
    }
    void *ptr = std::malloc(size);
    if(ptr == nullptr) {
        std::abort();
    }
    return ptr;
}

int fail(const char *name)
{
    std::printf("FAIL %s\n", name);
    return 1;
}

int check_layout_and_header_validation()
{
    static_assert(sizeof(adapters::ipc::TransportHeader) == 128,
                  "X5 TransportHeader ABI must stay 128 bytes");
    static_assert(sizeof(adapters::ipc::ServoIpcRegion<8>) == 9344,
                  "X5 ServoIpcRegion<8> ABI must stay 9344 bytes");
    static_assert(sizeof(adapters::ipc::ServoSetpointWire) == 80, "X5 setpoint wire size is ABI");
    static_assert(sizeof(adapters::ipc::ServoFeedbackWire) == 40, "X5 feedback wire size is ABI");
    static_assert(sizeof(adapters::ipc::ServoSetpointFrame) == 656,
                  "X5 setpoint frame size is ABI");
    static_assert(sizeof(adapters::ipc::ServoFeedbackFrame) == 336,
                  "X5 feedback frame size is ABI");

    adapters::ipc::ServoIpcRegion<4> region{};
    if(!region.initialize(2, 1'000'000, 42) ||
       region.attach_status() != adapters::ipc::AttachStatus::ok) {
        return fail("X5-A01 valid header attaches");
    }

    const std::uint32_t magic = region.header.magic;
    region.header.magic = 0;
    if(region.attach_status() != adapters::ipc::AttachStatus::invalid_magic) {
        return fail("X5-A01 magic mismatch rejected");
    }
    region.header.magic = magic;

    const std::uint32_t version = region.header.abi_version;
    region.header.abi_version = version + 1;
    if(region.attach_status() != adapters::ipc::AttachStatus::version_mismatch) {
        return fail("X5-A01 version mismatch rejected");
    }
    region.header.abi_version = version;

    const std::uint32_t bytes = region.header.region_bytes;
    region.header.region_bytes = bytes - 1;
    if(region.attach_status() != adapters::ipc::AttachStatus::layout_mismatch) {
        return fail("X5-A01 layout mismatch rejected");
    }
    region.header.region_bytes = bytes;

    region.header.axis_count = 0;
    if(region.attach_status() != adapters::ipc::AttachStatus::invalid_axis_count) {
        return fail("X5-A01 axis count rejected");
    }
    region.header.axis_count = 2;
    if(region.state() != adapters::ipc::TransportState::priming ||
       !region.transition(adapters::ipc::TransportState::priming,
                          adapters::ipc::TransportState::running) ||
       region.transition(adapters::ipc::TransportState::running,
                         adapters::ipc::TransportState::stopped) ||
       !region.transition(adapters::ipc::TransportState::running,
                          adapters::ipc::TransportState::draining) ||
       !region.transition(adapters::ipc::TransportState::draining,
                          adapters::ipc::TransportState::stopped)) {
        return fail("X5-A01 lifecycle rejects skipped draining state");
    }
    return 0;
}

int check_servo_wire_roundtrip()
{
    adapters::ServoSetpoints setpoints[2]{};
    setpoints[0].position = 1.0;
    setpoints[0].velocity = 2.0;
    setpoints[0].acceleration = 3.0;
    setpoints[0].torque = 4.0;
    setpoints[0].torque_limit = 5.0;
    setpoints[0].torque_velocity_limit = 6.0;
    setpoints[0].torque_acceleration_limit = 7.0;
    setpoints[0].torque_deceleration_limit = 8.0;
    setpoints[0].torque_jerk_limit = 9.0;
    setpoints[0].torque_direction = axis::Direction::negative;
    setpoints[0].torque_mode = true;
    setpoints[1] = setpoints[0];
    setpoints[1].position = -1.0;

    adapters::ipc::ServoSetpointFrame setpoint_frame{};
    adapters::ServoSetpoints decoded_setpoints[2]{};
    std::uint64_t setpoint_tick = 0;
    if(!adapters::ipc::encode_setpoints(77, setpoints, 2, setpoint_frame) ||
       !adapters::ipc::decode_setpoints(setpoint_frame, decoded_setpoints, 2, setpoint_tick) ||
       setpoint_tick != 77 || decoded_setpoints[0].position != 1.0 ||
       decoded_setpoints[0].torque_jerk_limit != 9.0 ||
       decoded_setpoints[0].torque_direction != axis::Direction::negative ||
       !decoded_setpoints[0].torque_mode || decoded_setpoints[1].position != -1.0) {
        return fail("X5-A02 setpoint wire roundtrip");
    }
    setpoint_frame.axes[0].torque_direction = 99;
    if(adapters::ipc::decode_setpoints(setpoint_frame, decoded_setpoints, 2, setpoint_tick)) {
        return fail("X5-A02 invalid direction rejected");
    }
    setpoints[0].torque_direction =
        static_cast<axis::Direction>(99); // NOLINT(clang-analyzer-optin.core.EnumCastOutOfRange)
    if(adapters::ipc::encode_setpoints(77, setpoints, 2, setpoint_frame)) {
        return fail("X5-A02 invalid source direction rejected");
    }
    setpoints[0].torque_direction = axis::Direction::negative;
    setpoints[0].position = std::numeric_limits<double>::infinity();
    if(adapters::ipc::encode_setpoints(77, setpoints, 2, setpoint_frame)) {
        return fail("X5-A02 non-finite setpoint source rejected");
    }
    setpoints[0].position = 1.0;
    if(!adapters::ipc::encode_setpoints(77, setpoints, 2, setpoint_frame)) {
        return fail("X5-A02 finite setpoint source accepted");
    }
    setpoint_frame.axes[1].torque_jerk_limit = std::numeric_limits<double>::quiet_NaN();
    decoded_setpoints[0].position = 101.0;
    decoded_setpoints[1].position = 202.0;
    if(adapters::ipc::decode_setpoints(setpoint_frame, decoded_setpoints, 2, setpoint_tick) ||
       decoded_setpoints[0].position != 101.0 || decoded_setpoints[1].position != 202.0) {
        return fail("X5-A02 invalid setpoint frame rejected atomically");
    }

    adapters::ServoFeedback feedback[2]{};
    feedback[0].position = 10.0;
    feedback[0].velocity = 11.0;
    feedback[0].acceleration = 12.0;
    feedback[0].torque = 13.0;
    feedback[0].digital_inputs[0] = true;
    feedback[0].digital_inputs[3] = true;
    feedback[0].info.communication_ready = true;
    feedback[0].info.ready_for_power_on = false;
    feedback[0].info.home_abs_switch = true;
    feedback[0].info.limit_switch_pos = true;
    feedback[0].info.limit_switch_neg = false;
    feedback[0].info.warning = true;
    feedback[1] = feedback[0];
    feedback[1].position = -10.0;

    adapters::ipc::ServoFeedbackFrame feedback_frame{};
    adapters::ServoFeedback decoded_feedback[2]{};
    std::uint64_t feedback_tick = 0;
    if(!adapters::ipc::encode_feedback(78, feedback, 2, feedback_frame) ||
       !adapters::ipc::decode_feedback(feedback_frame, decoded_feedback, 2, feedback_tick) ||
       feedback_tick != 78 || decoded_feedback[0].torque != 13.0 ||
       !decoded_feedback[0].digital_inputs[0] || !decoded_feedback[0].digital_inputs[3] ||
       !decoded_feedback[0].info.home_abs_switch || !decoded_feedback[0].info.limit_switch_pos ||
       !decoded_feedback[0].info.warning || decoded_feedback[0].info.ready_for_power_on ||
       decoded_feedback[1].position != -10.0) {
        return fail("X5-A02 feedback wire roundtrip");
    }
    feedback[0].torque = std::numeric_limits<double>::infinity();
    if(adapters::ipc::encode_feedback(78, feedback, 2, feedback_frame)) {
        return fail("X5-A02 non-finite feedback source rejected");
    }
    feedback[0].torque = 13.0;
    if(!adapters::ipc::encode_feedback(78, feedback, 2, feedback_frame)) {
        return fail("X5-A02 finite feedback source accepted");
    }
    feedback_frame.axes[1].velocity = std::numeric_limits<double>::quiet_NaN();
    decoded_feedback[0].position = 303.0;
    decoded_feedback[1].position = 404.0;
    if(adapters::ipc::decode_feedback(feedback_frame, decoded_feedback, 2, feedback_tick) ||
       decoded_feedback[0].position != 303.0 || decoded_feedback[1].position != 404.0) {
        return fail("X5-A02 invalid feedback frame rejected atomically");
    }
    return 0;
}

int check_ring_owner_fifo_and_wrap()
{
    rt::IpcSpscRing<std::uint64_t, 2> ring{};
    ring.initialize();
    std::uint64_t value = 0;
    if(ring.has_writer() || ring.has_reader() ||
       ring.push(11, 1) != rt::IpcStatus::invalid_owner || !ring.claim_writer(11) ||
       !ring.has_writer() || ring.has_reader() ||
       ring.claim_writer(12) || !ring.claim_reader(21) || !ring.has_reader() ||
       ring.claim_reader(22) ||
       ring.pop(21, value) != rt::IpcStatus::empty || ring.push(11, 1) != rt::IpcStatus::ok ||
       ring.push(11, 2) != rt::IpcStatus::ok || ring.push(11, 3) != rt::IpcStatus::full ||
       ring.pop(21, value) != rt::IpcStatus::ok || value != 1 ||
       ring.push(11, 3) != rt::IpcStatus::ok || ring.pop(21, value) != rt::IpcStatus::ok ||
       value != 2 || ring.pop(21, value) != rt::IpcStatus::ok || value != 3 ||
       ring.pop(21, value) != rt::IpcStatus::empty || ring.claim_writer(11) ||
       ring.claim_writer(12) || ring.claim_reader(21) || ring.claim_reader(22)) {
        return fail("X5-A03 ring owner FIFO full empty wrap");
    }
    return 0;
}

struct IntegrityPayload
{
    std::uint64_t sequence = 0;
    std::uint64_t complement = 0;
    std::uint64_t repeated = 0;
};

int check_ring_concurrent_integrity()
{
    rt::IpcSpscRing<IntegrityPayload, 32> ring{};
    ring.initialize();
    if(!ring.claim_writer(1) || !ring.claim_reader(2)) {
        return fail("X5-A04 ring owners claimed");
    }
    constexpr std::uint64_t Count = 100'000;
    std::atomic<bool> failed{false};
    std::thread writer([&]() {
        for(std::uint64_t sequence = 1; sequence <= Count; ++sequence) {
            const IntegrityPayload payload{sequence, ~sequence, sequence};
            while(ring.push(1, payload) == rt::IpcStatus::full) {
                std::this_thread::yield();
            }
        }
    });
    std::thread reader([&]() {
        for(std::uint64_t expected = 1; expected <= Count; ++expected) {
            IntegrityPayload payload{};
            while(ring.pop(2, payload) == rt::IpcStatus::empty) {
                std::this_thread::yield();
            }
            if(payload.sequence != expected || payload.complement != ~expected ||
               payload.repeated != expected) {
                failed.store(true, std::memory_order_relaxed);
            }
        }
    });
    writer.join();
    reader.join();
    if(failed.load(std::memory_order_relaxed)) {
        return fail("X5-A04 ring concurrent frame integrity");
    }
    return 0;
}

int check_snapshot_commit_and_bounded_read()
{
    rt::IpcDoubleBuffer<IntegrityPayload> snapshot{};
    snapshot.initialize();
    if(snapshot.has_writer() || !snapshot.claim_writer(7) || !snapshot.has_writer()) {
        return fail("X5-A05 snapshot writer claimed");
    }
    IntegrityPayload value{};
    std::uint64_t sequence = 0;
    if(snapshot.read(value, sequence, 8) != rt::IpcStatus::empty) {
        return fail("X5-A05 empty snapshot");
    }

    const IntegrityPayload first{1, ~std::uint64_t{1}, 1};
    if(snapshot.publish(7, first) != rt::IpcStatus::ok ||
       snapshot.read(value, sequence, 8) != rt::IpcStatus::ok || sequence != 1 ||
       value.sequence != 1 || value.complement != ~std::uint64_t{1}) {
        return fail("X5-A05 committed snapshot visible");
    }

    rt::IpcWriteReservation reservation{};
    const IntegrityPayload second{2, ~std::uint64_t{2}, 2};
    if(snapshot.begin_publish(7, reservation) != rt::IpcStatus::ok ||
       snapshot.begin_publish(7, reservation) != rt::IpcStatus::busy ||
       snapshot.write_pending(7, reservation, second) != rt::IpcStatus::ok ||
       snapshot.read(value, sequence, 8) != rt::IpcStatus::ok || sequence != 1 ||
       value.sequence != 1) {
        return fail("X5-A05 pending write remains invisible");
    }
    rt::IpcWriteReservation stale = reservation;
    if(snapshot.commit_publish(7, reservation) != rt::IpcStatus::ok ||
       snapshot.commit_publish(7, stale) != rt::IpcStatus::busy ||
       snapshot.read(value, sequence, 8) != rt::IpcStatus::ok || sequence != 2 ||
       value.sequence != 2 || value.complement != ~std::uint64_t{2} ||
       snapshot.read(value, sequence, 0) != rt::IpcStatus::busy || snapshot.claim_writer(7) ||
       snapshot.claim_writer(8)) {
        return fail("X5-A05 uncommitted invisible and read bounded");
    }
    return 0;
}

int check_snapshot_concurrent_integrity()
{
    rt::IpcDoubleBuffer<IntegrityPayload> snapshot{};
    snapshot.initialize();
    if(!snapshot.claim_writer(9)) {
        return fail("X5-A05 concurrent snapshot writer claimed");
    }
    constexpr std::uint64_t Count = 50'000;
    std::atomic<bool> done{false};
    std::atomic<bool> failed{false};
    std::thread writer([&]() {
        for(std::uint64_t sequence = 1; sequence <= Count; ++sequence) {
            const IntegrityPayload payload{sequence, ~sequence, sequence};
            if(snapshot.publish(9, payload) != rt::IpcStatus::ok) {
                failed.store(true, std::memory_order_relaxed);
                break;
            }
        }
        done.store(true, std::memory_order_release);
    });
    std::thread reader([&]() {
        std::uint64_t last = 0;
        while(!done.load(std::memory_order_acquire)) {
            IntegrityPayload payload{};
            std::uint64_t version = 0;
            const rt::IpcStatus status = snapshot.read(payload, version, 1);
            if(status == rt::IpcStatus::busy || status == rt::IpcStatus::empty) {
                continue;
            }
            if(status != rt::IpcStatus::ok || version < last ||
               payload.sequence != payload.repeated || payload.complement != ~payload.sequence) {
                failed.store(true, std::memory_order_relaxed);
                break;
            }
            last = version;
        }
    });
    writer.join();
    reader.join();
    IntegrityPayload final{};
    std::uint64_t final_sequence = 0;
    if(failed.load(std::memory_order_relaxed) ||
       snapshot.read(final, final_sequence, 8) != rt::IpcStatus::ok || final_sequence != Count ||
       final.sequence != Count || final.complement != ~Count) {
        return fail("X5-A05 concurrent snapshot integrity");
    }
    return 0;
}

int check_cycle_operations_do_not_allocate()
{
    rt::IpcSpscRing<IntegrityPayload, 4> ring{};
    rt::IpcDoubleBuffer<IntegrityPayload> snapshot{};
    ring.initialize();
    snapshot.initialize();
    ring.claim_writer(1);
    ring.claim_reader(2);
    snapshot.claim_writer(3);
    IntegrityPayload payload{1, ~std::uint64_t{1}, 1};
    std::uint64_t sequence = 0;

    g_alloc_frozen = true;
    for(int iteration = 0; iteration < 1000; ++iteration) {
        ring.push(1, payload);
        ring.pop(2, payload);
        snapshot.publish(3, payload);
        snapshot.read(payload, sequence, 8);
    }
    g_alloc_frozen = false;
    if(g_alloc_violations != 0) {
        return fail("X5-A06 cycle operations allocate");
    }
    return 0;
}

template <typename T, std::size_t Capacity>
int check_ring_contract_matrix(const T &sample, const char *label)
{
    rt::IpcSpscRing<T, Capacity> ring{};
    ring.initialize();
    T out{};

    if(ring.claim_writer(0) || ring.claim_reader(0) || ring.has_writer() || ring.has_reader()) {
        return fail(label);
    }
    if(ring.push(0, sample) != rt::IpcStatus::invalid_owner ||
       ring.push(11, sample) != rt::IpcStatus::invalid_owner ||
       ring.pop(0, out) != rt::IpcStatus::invalid_owner ||
       ring.pop(21, out) != rt::IpcStatus::invalid_owner) {
        return fail(label);
    }
    if(!ring.claim_writer(11) || !ring.claim_reader(21) || ring.claim_writer(0) ||
       ring.claim_writer(12) || ring.claim_reader(0) || ring.claim_reader(22)) {
        return fail(label);
    }
    if(ring.push(0, sample) != rt::IpcStatus::invalid_owner ||
       ring.push(99, sample) != rt::IpcStatus::invalid_owner ||
       ring.pop(0, out) != rt::IpcStatus::invalid_owner ||
       ring.pop(99, out) != rt::IpcStatus::invalid_owner ||
       ring.pop(21, out) != rt::IpcStatus::empty) {
        return fail(label);
    }
    for(std::size_t i = 0; i < Capacity; ++i) {
        if(ring.push(11, sample) != rt::IpcStatus::ok) {
            return fail(label);
        }
    }
    if(ring.push(11, sample) != rt::IpcStatus::full) {
        return fail(label);
    }
    for(std::size_t i = 0; i < Capacity; ++i) {
        if(ring.pop(21, out) != rt::IpcStatus::ok) {
            return fail(label);
        }
    }
    if(ring.pop(21, out) != rt::IpcStatus::empty) {
        return fail(label);
    }
    return 0;
}

template <typename T>
int check_double_buffer_contract_matrix(const T &sample_a, const T &sample_b, bool exercise_race,
                                        const char *label)
{
    rt::IpcDoubleBuffer<T> buf{};
    buf.initialize();
    T out{};
    std::uint64_t seq = 0;
    rt::IpcWriteReservation res{};

    if(buf.claim_writer(0) || buf.has_writer() ||
       buf.read(out, seq, 4) != rt::IpcStatus::empty) {
        return fail(label);
    }
    if(buf.publish(0, sample_a) != rt::IpcStatus::invalid_owner ||
       buf.publish(7, sample_a) != rt::IpcStatus::invalid_owner ||
       buf.begin_publish(0, res) != rt::IpcStatus::invalid_owner ||
       buf.begin_publish(7, res) != rt::IpcStatus::invalid_owner ||
       buf.write_pending(0, res, sample_a) != rt::IpcStatus::invalid_owner ||
       buf.write_pending(7, res, sample_a) != rt::IpcStatus::invalid_owner ||
       buf.commit_publish(0, res) != rt::IpcStatus::invalid_owner ||
       buf.commit_publish(7, res) != rt::IpcStatus::invalid_owner) {
        return fail(label);
    }
    if(!buf.claim_writer(7) || !buf.has_writer() || buf.claim_writer(0) || buf.claim_writer(8)) {
        return fail(label);
    }
    if(buf.publish(0, sample_a) != rt::IpcStatus::invalid_owner ||
       buf.publish(99, sample_a) != rt::IpcStatus::invalid_owner ||
       buf.begin_publish(0, res) != rt::IpcStatus::invalid_owner ||
       buf.begin_publish(99, res) != rt::IpcStatus::invalid_owner ||
       buf.write_pending(0, res, sample_a) != rt::IpcStatus::invalid_owner ||
       buf.write_pending(99, res, sample_a) != rt::IpcStatus::invalid_owner ||
       buf.commit_publish(0, res) != rt::IpcStatus::invalid_owner ||
       buf.commit_publish(99, res) != rt::IpcStatus::invalid_owner) {
        return fail(label);
    }

    rt::IpcWriteReservation inactive{1, 0, false};
    rt::IpcWriteReservation bad_slot{1, 2, true};
    rt::IpcWriteReservation phantom{1, 0, true};
    if(buf.write_pending(7, inactive, sample_a) != rt::IpcStatus::busy ||
       buf.write_pending(7, bad_slot, sample_a) != rt::IpcStatus::busy ||
       buf.write_pending(7, phantom, sample_a) != rt::IpcStatus::busy ||
       buf.commit_publish(7, inactive) != rt::IpcStatus::busy ||
       buf.commit_publish(7, bad_slot) != rt::IpcStatus::busy ||
       buf.commit_publish(7, phantom) != rt::IpcStatus::busy) {
        return fail(label);
    }

    if(buf.begin_publish(7, res) != rt::IpcStatus::ok) {
        return fail(label);
    }
    rt::IpcWriteReservation duplicate{};
    rt::IpcWriteReservation mismatched{res.sequence + 10u, res.slot, true};
    if(buf.begin_publish(7, duplicate) != rt::IpcStatus::busy ||
       buf.publish(7, sample_a) != rt::IpcStatus::busy ||
       buf.write_pending(7, mismatched, sample_a) != rt::IpcStatus::busy ||
       buf.commit_publish(7, mismatched) != rt::IpcStatus::busy ||
       buf.write_pending(7, res, sample_a) != rt::IpcStatus::ok ||
       buf.commit_publish(7, res) != rt::IpcStatus::ok) {
        return fail(label);
    }
    if(buf.read(out, seq, 0) != rt::IpcStatus::busy ||
       buf.read(out, seq, 4) != rt::IpcStatus::ok || seq != 1) {
        return fail(label);
    }

    if(exercise_race) {
        std::atomic<bool> done{false};
        std::atomic<bool> failed{false};
        constexpr std::uint64_t Iterations = 30'000;
        std::thread writer([&]() {
            for(std::uint64_t i = 0; i < Iterations; ++i) {
                const T &payload = (i & 1u) == 0 ? sample_a : sample_b;
                if(buf.publish(7, payload) != rt::IpcStatus::ok) {
                    failed.store(true, std::memory_order_relaxed);
                    break;
                }
            }
            done.store(true, std::memory_order_release);
        });
        std::thread reader([&]() {
            std::uint64_t last = 0;
            while(!done.load(std::memory_order_acquire)) {
                T observed{};
                std::uint64_t version = 0;
                const rt::IpcStatus status = buf.read(observed, version, 1);
                if(status == rt::IpcStatus::busy || status == rt::IpcStatus::empty) {
                    continue;
                }
                if(status != rt::IpcStatus::ok || version < last) {
                    failed.store(true, std::memory_order_relaxed);
                    break;
                }
                last = version;
            }
        });
        writer.join();
        reader.join();
        if(failed.load(std::memory_order_relaxed) ||
           buf.read(out, seq, 8) != rt::IpcStatus::ok || seq != 1 + Iterations) {
            return fail(label);
        }
    }
    return 0;
}

int check_channel_error_and_edge_matrix()
{
    const IntegrityPayload payload_a{1, ~std::uint64_t{1}, 1};
    const IntegrityPayload payload_b{2, ~std::uint64_t{2}, 2};
    adapters::ipc::ServoSetpointFrame sp_frame{};
    sp_frame.tick = 1;
    sp_frame.axis_count = 1;
    adapters::ipc::ServoFeedbackFrame fb_frame{};
    fb_frame.tick = 1;
    fb_frame.axis_count = 1;
    adapters::ipc::TransportStatusSnapshot status_a{};
    status_a.generation = 1;
    adapters::ipc::TransportStatusSnapshot status_b{};
    status_b.generation = 2;
    adapters::Cia402IpcControlFrame ctrl_a{};
    ctrl_a.tick = 1;
    adapters::Cia402IpcControlFrame ctrl_b{};
    ctrl_b.tick = 2;

    if(check_ring_contract_matrix<std::uint64_t, 2>(42u, "X5-E01 ring<u64,2>") != 0 ||
       check_ring_contract_matrix<IntegrityPayload, 32>(payload_a, "X5-E01 ring<payload,32>") != 0 ||
       check_ring_contract_matrix<IntegrityPayload, 4>(payload_a, "X5-E01 ring<payload,4>") != 0 ||
       check_ring_contract_matrix<adapters::ipc::ServoSetpointFrame, 8>(
           sp_frame, "X5-E01 ring<setpoint,8>") != 0 ||
       check_ring_contract_matrix<adapters::ipc::ServoFeedbackFrame, 8>(
           fb_frame, "X5-E01 ring<feedback,8>") != 0) {
        return 1;
    }
    if(check_double_buffer_contract_matrix<IntegrityPayload>(
           payload_a, payload_b, false, "X5-E02 doublebuf<payload>") != 0 ||
       check_double_buffer_contract_matrix<adapters::ipc::TransportStatusSnapshot>(
           status_a, status_b, true, "X5-E02 doublebuf<status>") != 0 ||
       check_double_buffer_contract_matrix<adapters::Cia402IpcControlFrame>(
           ctrl_a, ctrl_b, true, "X5-E02 doublebuf<cia402_ctrl>") != 0) {
        return 1;
    }
    return 0;
}

} // namespace

void *operator new(std::size_t size)
{
    return allocate(size);
}

void *operator new[](std::size_t size)
{
    return allocate(size);
}

void operator delete(void *ptr) noexcept
{
    std::free(ptr);
}

void operator delete[](void *ptr) noexcept
{
    std::free(ptr);
}

void operator delete(void *ptr, std::size_t) noexcept
{
    std::free(ptr);
}

void operator delete[](void *ptr, std::size_t) noexcept
{
    std::free(ptr);
}

int main()
{
    if(check_layout_and_header_validation() != 0 || check_servo_wire_roundtrip() != 0 ||
       check_ring_owner_fifo_and_wrap() != 0 || check_ring_concurrent_integrity() != 0 ||
       check_snapshot_commit_and_bounded_read() != 0 ||
       check_snapshot_concurrent_integrity() != 0 ||
       check_cycle_operations_do_not_allocate() != 0 ||
       check_channel_error_and_edge_matrix() != 0) {
        return 1;
    }
    std::printf("PASS X5 IPC transport tests\n");
    return 0;
}
