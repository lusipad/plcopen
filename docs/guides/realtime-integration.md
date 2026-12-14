# Real-time integration guide

## Recommended topology

Production systems use the ADR-0007 two-domain model:

1. The planning thread is the sole writer of `AxisGroup` and `AxisModel`. It
   drains commands, runs function blocks and `cycle()`, and fills the
   committed-trajectory ring.
2. The RT thread pops exactly one frame per cycle, calls the narrow drive
   interface, and publishes feedback.
3. The domains share only four SPSC queues: commands, committed trajectory,
   feedback, and state snapshots.

The RT thread does not call `submit_*`, look-ahead, kinematics solvers, or
planning functions that may grow storage. If planning slows down, look-ahead
depth falls; the RT cycle never waits for the planning thread. See
`core/demo/rt_executor_demo.cpp` for the reference implementation.

## Cycle skeleton

```cpp
// Planning domain owns these objects for their entire lifetime.
axis::AxisModel axis;
adapters::ServoSim servo;

// Planning domain: consume commands, call FBs, run cycle(), publish a frame.
axis.cycle();

// RT domain: consume exactly one committed frame and bridge feedback.
// Do not call planning APIs from this thread.
```

## Synchronized joint command frames

`stream::JointStreamGroup` provides the fixed-capacity H1 command primitive
for up to 48 joints. The group is planning-domain-owned and single-threaded:
`push_frame()`, `cycle()`, and `read_setpoint_frame()` must all run on the
owning planning thread, and a producer on any other thread must hand frames
over through its own SPSC queue first. Configure and reset every member before
the session, then submit complete frames through `push_frame()`:

```cpp
stream::JointStreamGroupConfig config{};
config.joint_count = 2;
config.mode = stream::JointFrameMode::direct;
// Fill every config.joints[i] filter, torque, gain, and safe-gain limit.

stream::JointStreamGroup joint_stream;
joint_stream.configure_frame(config);
joint_stream.reset(0, {});
joint_stream.reset(1, {});

stream::JointCommandFrame frame{};
frame.joint_count = 2;
frame.timestamp_cycles = 1; // ordering/echo only
frame.joints[0] = {0.2, 0.01, 0.0, 8.0, 2.0};
frame.joints[1] = {-0.2, -0.01, 0.0, 8.0, 2.0};
joint_stream.push_frame(frame);
joint_stream.cycle();
const auto &command = joint_stream.read_setpoint_frame();
```

The producer timestamp never schedules a future activation: the owning local
cycle controls activation and watchdog age. `direct` exposes accepted q/dq
fields together in the next cycle and does not claim jerk-limited smoothing.
`upsample` reuses the 1D OTG filter; fast-path joints respond together, while
slow replans are limited to 10 joints per cycle and may take up to five cycles
across a full 48-joint frame. Invalid member data rejects the whole frame.

The returned frame is a **command snapshot**, not actual feedback. H1 carries
`tau_ff` but does not authorize a drive adapter or executor to apply it; that
requires the separate T18 torque-limit, velocity-supervision, and position-
fence contract.

## Fixed-base dynamics feedforward

`dyn::FixedBaseChain` computes pure feedforward torque for one caller-owned
1–8 joint revolute chain. Build and validate the model during initialization,
then call the bounded O(n) RNEA with SI quantities:

```cpp
dyn::FixedBaseChain chain(spec);
if (!chain.valid()) {
    // Reject the configuration before starting the cyclic task.
}

double tau_ff[8]{};
const double gravity[3]{0.0, 0.0, -9.80665};
const auto error =
    chain.inverse_dynamics(q_rad, dq_rad_s, ddq_rad_s2, gravity, tau_ff);
```

An error leaves `tau_ff` unchanged. Separate arms, legs, and torso chains use
separate instances. H3 only produces numbers; a planning-domain producer may
copy them into an H1 command frame after unit and ownership checks, but the
drive/executor must continue ignoring `tau_ff` until T18 defines and verifies
torque limiting, velocity supervision, and position fencing.

For planning-domain Python experiments, the current source provides a narrow
q/dq-only facade over the same primitive:

```python
import pyplcopen

stream = pyplcopen.JointStreamSim(
    7, "upsample",
    velocity_limit=0.8,
    acceleration_limit=0.08,
    jerk_limit=0.02,
)
stream.reset([0.0] * 7)
stream.push_frame([0.1] * 7, timestamp_cycles=1, velocities=[0.0] * 7)
stream.cycle(10)
command = stream.setpoint_frame()
```

`JointStreamSim` validates every Python vector before touching the group and
rejects an invalid frame atomically. It is not a cross-thread RT API and does
not expose `tau_ff`, `kp`, or `kd`; use the C++ primitive for integration and
keep torque application disabled until the separate T18 contract closes.

Real EtherCAT access, thread scheduling, clock synchronization, and bus I/O
live outside this repository. At the cycle boundary, the host executor calls
`adapters::Servo` and returns feedback through hooks such as
`set_actual_feedback()` and `set_digital_input()`. The current Feetech STS
adapter is a software protocol layer only: it has no serial I/O and does not
replace an industrial real-time bus.

## Single-axis CiA 402 fieldbus adapter stack

For hosts driving a CiA 402 Cyclic Synchronous Position (CSP) servo at a fixed
cycle (such as `1 ms`), `core/adapters/` provides an allocation-free,
OS-independent protocol and timing stack that runs identically in an in-process
host or across the `X5` fixed-ABI shared-memory boundary (ADR-0006):

- **Static topology admission (`adapters/cia402_static_mapping.h`)**:
  `Cia402StaticDriveProfile` and `Cia402StaticPdoMapper` gate `unpack_tx()` and
  `pack_rx()` behind explicit startup checks on vendor/product/revision codes,
  DC `SYNC0` period, encoder scale and polarity, full PDO byte layout, and
  `0x6061 == 8` mode display. No unverified vendor product code is hard-coded.
- **Integer-nanosecond DC phase lock and cycle ledger
  (`adapters/cia402_dc_sync.h`)**: `DcPhaseServo` wraps reference-slave `SYNC0`
  phase error in `int64_t` nanoseconds and computes bounded fixed-point PI period
  trims without floating-point time accumulation; `FieldbusCycleMonitor` tracks
  wakeup latency, start-to-start period error, bus I/O budget (`100 us`),
  working-counter (WKC) mismatches, and frame starvation via
  `passes_timing_gate()`.
- **Cyclic CSP coordination and dual-topology master bridge
  (`adapters/cia402_axis_coordinator.h`, `adapters/cia402_fieldbus_bridge.h`)**:
  `Cia402AxisCoordinator` combines 16-bit IEC 61800-7-201 statusword masking,
  overflow-checked `INT32` count scaling, zero-jump enable alignment, monotonic
  sample freshness checks, `FeedbackGuard` single-cycle spike holding, and
  same-cycle fault latching. `Cia402FieldbusBridge` drives the CiA 402 power
  ladder (`0x0006 -> 0x0007 -> 0x000F`, `0x0002`, `0x0080`) over a replaceable
  `Cia402ProcessExchangeFn` callback in either direct mode (`step_direct`) or
  `X5` `ServoIpcRegion` process-isolated mode, and includes `0x60B8`–`0x60BB`
  touch-probe hardware-versus-software latch verification.
- **Byte-exact replay and offline bench audit
  (`adapters/cia402_pdo_replay.h`, `core/demo/cia402_single_axis_demo.cpp`)**:
  `Cia402ProcessTraceRecord` and `compare_pdo_traces()` pinpoint the first
  diverging cycle, field, and byte offset across platforms. The reference runner
  `plcopen_core_cia402_single_axis_demo` verifies byte-identical 64-cycle
  `TxPDO`/`RxPDO` traces across Windows (MSVC) and Linux (GCC/Clang) in both
  direct and `X5` IPC modes, and exports `--dump-bench-csv` logs directly
  consumable by `plcopen_bench_audit --single`.

NIC selection, SOEM `ecx_send_processdata` / `ecx_receive_processdata` calls, OS
real-time thread priority, and hardware STO/SS1 safety circuits remain owned by
the external fieldbus host.

## RT checklist

- No heap allocation, blocking lock, exception, or system call on the cyclic
  path.
- Use an integer cycle counter for time; never accumulate floating-point time.
- Prepare fixed-capacity containers during initialization or in the planning
  domain. RT reads only committed data.
- Drive adapters implement the narrow interface; do not move bus objects or
  thread ownership into the core.
- Feedback, commands, and snapshots use single-writer queues. Never share a
  mutable `AxisModel` between threads.

Run before submitting:

```bash
cmake --build build-sync --config Debug
ctest --test-dir build-sync -C Debug --output-on-failure
cmake -P cmake/rt_safety_scan.cmake
```

If a planning-domain submission fails, retain the current committed
trajectory and record its `rt::ErrorCode`; do not retry the same submission
from the RT thread. If the committed ring runs dry, the host monitors the ring
level and enters its own safety policy instead of blocking the drive thread
while it waits for planning.
