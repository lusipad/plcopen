# IEC 61131-3 ST — 30-minute journey

Use the built-in ST runtime when you want PLC-style sequencing on top of the
same motion kernel. The host still owns memory, binding, and scan scheduling;
the VM only executes the program.

In this journey you will compile one ST program, bind an `AXIS_REF`, drive
`MC_Power` and `MC_MoveAbsolute`, then observe completion through a host-side
symbol read. The exact host below is compiled and run in CI.

## Local ST simulation workbench

From the source repository, build the native runner and open the desktop editor.
The UI requires Python 3.10 or later with Tk.

```sh
cmake -S . -B build -DPLCOPEN_BUILD_DEMOS=ON
cmake --build build --config Release --target plcopen_st_workbench_runner
python tools/st_workbench/workbench.py
```

Press **F5** to run the preloaded three-segment program. The group travels in
the XY plane to `(12, 8, 0)`, then rises to `(4, 8, 6)`. Change the third
segment's `Target.value[2] := 6.0` to `9.0` and run again to see the new
endpoint in 3D. Save the ST source to reopen it, or export this run's cycle
numbers and commanded XYZ positions as CSV.

To revisit a segment change, reset, then press **F9** on `Segment := Segment + 1;` to set a breakpoint. Press
**F5**. Execution pauses before the assignment. Press **F10** to execute one
statement and watch `Segment` change. Cycle step advances to the end of the
current scan or the next breakpoint. Each completed scan appends one coordinate
sample. The workbench keeps one line breakpoint at a time. Press F9 on that line again to clear it.

The host runs one `PROGRAM` with a 1 ms virtual cycle. Declare `G : GROUP_REF`
for the enabled virtual three-axis group, or `AxisX`, `AxisY`, `AxisZ` as
`AXIS_REF`. Positions use program length units and motion parameters use the
kernel's per-cycle units. The program scans cyclically until paused or until
the session reaches 10,000 cycles. Pass `--runner <executable>` for a custom build directory.

### Offline browser demo

Open `plcopen-gantry-offline.html` directly in a browser. The file includes
the UI, the sample ST program, and the PLCopen core compiled to WebAssembly.
To rebuild it, activate the Emscripten SDK and use Python 3.10 or later to
package the output.

```sh
emcmake cmake -S . -B build-wasm -DCMAKE_BUILD_TYPE=Release -DPLCOPEN_BUILD_OFFLINE_WORKBENCH=ON -DPLCOPEN_BUILD_DEMOS=OFF -DBUILD_TESTING=OFF
cmake --build build-wasm --target plcopen_st_workbench_offline
```

Copy `build-wasm/plcopen-gantry-offline.html` anywhere and open it from there.
The default ST program is ready when the page opens. Use the one-click
trial to load a workpiece and start the cycle, or use the individual
load and start controls. The ST program waits for the
workpiece, clamps it, traces a rectangle, retracts, and opens the clamps.
The stop button decelerates along the active path and holds the clamp.
Press start again to resume. The toolbar run/pause control advances or
pauses PLC scans for debugging.

Click an I/O monitor entry to jump to its `AT %IX…` or `AT %QX…`
declaration. The virtual clamp reads `ClampCmd` after scan commit, and
the PLC reads `ClampClosed` or `ClampOpened` on the scan following
physical arrival. The signal timeline, events, and views share cycle
numbers. Set a breakpoint on the `ClampCmd` assignment to inspect the
output before the scan commits.

Edit the final height from `18.0` to `27.0`, recompile, place a workpiece,
and run again. The XY and rotatable 3D views share the commanded
coordinates with the history slider and CSV export. For development,
`python tools/st_workbench/demo_host.py --open` serves the same UI with the
native runner.

Use the fault controls below the equipment view to jam fixture closure or
drop the closed feedback during the contour. The first fault latches alarm
`101` after 250 ms and blocks motion. The second latches `102` in the scan
that sees the feedback fall, then decelerates on the path while holding the
clamp command. Jump to the alarm cycle in the signal timeline to compare
`%IX0.3` with `%QX0.4` or `%QX0.5`.

Clear the injected fault, wait for closed feedback and standstill, then
press alarm reset. The ST program consumes a one-scan pulse at `%IX0.5`
and holds until the operator starts the cycle again.

#### Machine configuration

Open the machine configuration dialog to set the upper travel limits for
X, Y and Z, the workpiece width and depth, each jaw's open X face, and the
fixture center Y. Travel starts at zero. The workpiece center stays at
`(57, 37)`. Apply and run starts a fresh simulation from the current ST
source, loads a workpiece and starts the cycle.

Run the defaults once, then change the workpiece width from `82` to
`88` with the other settings unchanged. The timeline reports that the
delay from the clamp command to closed feedback falls from 60 to 35
cycles. Moving the fixture center Y to `100` produces alarm `101`.
Setting X travel to `60` makes the PLCopen software limits reject the
program's `X=92` target.

#### Equipment layout and I/O binding

Open the equipment modeling dialog. Select an item and click in the XY plan,
or enter coordinates directly. Move the workpiece center, move the clamp
pair, or set the individual open positions. S1 detects a workpiece when its
point lies inside the part. S2 and S3 report closed and open when placed
within the left and right fixture base sensing areas, respectively.

Assign each sensor its own `%IX0` bit and give the clamp an output bit in
`%QX0`. Apply and trial updates the matching BOOL declarations in the
sample ST, recompiles, loads the workpiece and starts the cycle. For
example, assign `PartPresent` to `%IX0.6`, `ClampClosed` to `%IX0.7`,
and `ClampCmd` to `%QX0.6` and inspect the signal timeline. Moving S1
outside the part leaves the ST sequence waiting for the workpiece input.

The project file stores the applied placement and I/O bindings. Projects
without a saved equipment layout open with the default placement and bindings.

#### Save and open a project

Save project downloads a `.plcopen.json` file with the current editor
source and the applied machine settings. When you reopen the offline HTML,
open the project to restore the settings and compile the source. Use the
one-click trial to load a workpiece and start from tick zero. If compilation reports an
error, edit the restored source in the workbench.

#### Three example projects

Choose a built-in project from the examples dialog and run the one-click
trial. You can also import the matching files from
`tools/st_workbench/projects/`. Each project includes its machine settings
and complete ST source. Each fault case changes one setting from the normal project.

| File | What to observe |
| --- | --- |
| `normal-machining.plcopen.json` | The 88-unit workpiece clamps in 35 cycles. `CycleDone` rises after tracing the contour, retracting, and opening the fixture. |
| `clamp-timeout.plcopen.json` | The fixture center moves from Y=37 to Y=74. `ClampClosed` stays low, and alarm `101` rises 250 cycles after the clamp command. Use the alarm link to locate that edge on the timeline. |
| `travel-limit.plcopen.json` | X travel falls from 114 to 60. The workpiece clamps, PLCopen rejects `X=92` with `ErrorID=2`, and `ContourActive` falls on the timeline. |

## Requirements

- C++17 compiler (GCC 9+, Clang 10+, MSVC 2022+)
- CMake 3.21+
- An installed plcopen package or a local build prefix

## 0–10 minutes: understand the ownership model

The ST runtime does not hide host responsibilities:

- `compile()` is load-domain work and may allocate
- `scan()` is cycle-domain work and follows the RT rules
- the caller owns the aligned byte buffer passed to `Instance::load()`
- `AXIS_REF` / `GROUP_REF` objects stay in the host and are bound explicitly

That separation is deliberate. It keeps RT semantics obvious and testable.

## 10–20 minutes: build the canonical ST consumer

Create a directory containing this `CMakeLists.txt`:

```cmake
cmake_minimum_required(VERSION 3.21)
project(plcopen_st_journey LANGUAGES CXX)

find_package(plcopen CONFIG REQUIRED)
add_executable(st_motion st_motion.cpp)
target_compile_features(st_motion PRIVATE cxx_std_17)
target_link_libraries(st_motion PRIVATE plcopen::plcopen)
```

Copy this host program to `st_motion.cpp`:

```cpp
--8<-- "core/demo/st_motion.cpp"
```

Configure, build, and run it. Replace `/opt/plcopen` with your install prefix:

```bash
cmake -S . -B build -DCMAKE_PREFIX_PATH=/opt/plcopen
cmake --build build --config Release
./build/st_motion
```

Exit code `0` means:

- the ST source compiled
- the program loaded into a caller-owned buffer
- `bind_axis("AxisX", &axis)` succeeded
- repeated `scan()` + `axis.cycle()` drove the axis to position `1.25`

## 20–25 minutes: read the key boundary

The ST source embedded in the host uses per-cycle motion values:

- `Velocity := 1.0`
- `Acceleration := 2.0`
- `Deceleration := 2.0`
- `Jerk := 10.0`

Those values are interpreted as per-cycle quantities in the 1 kHz task passed
to `Instance::load()`. If your human-facing config is in SI units, convert
once in the host with `rt::CycleConfig`, then generate or inject the ST inputs
accordingly.

## 25–30 minutes: decide when ST is the right surface

Choose ST when:

- the machine logic should stay PLC-shaped
- sequencing belongs with IEC 61131-3 function blocks
- the hardware bridge still lives in a host application

Choose direct C++ when you want every motion call site under native code
control. You can also mix both: ST for sequencing, C++ for adapters.

## More detail

- [core/st/README.md](https://github.com/lusipad/plcopen/blob/main/core/st/README.md)
- [ST Language Server and VS Code](../guides/st-language-server.md)
- [ST runtime reference](../references/st-runtime.md)
- [Function-block reference](../references/fb-reference.md)
