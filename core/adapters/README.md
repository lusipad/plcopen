# L7 adapters

`core/adapters` owns the ADR-0004 hardware boundary: the stable narrow
`Servo` interface, the executor-side bridge helpers, the `ServoSim`
reference drive, the CiA402 (DS402) power state machine, and the
CSP/CSV/CST mode-manager skeleton。Feetech STS S2 协议层（KB-074）已交付：
协议 0 固定容量帧/流解析、`FeetechBus`、`FeetechServo` 与 `FeetechSim`，
不含串口 IO。官方动态单位与 Status 位仍由 4.8 真机关卡阻止 S5。

Composition rule (ADR-0004 +
[ADR-0007](../../doc/design/decisions/0007-executor-committed-trajectory.md)):
the core L5 never holds a `Servo` pointer。宿主执行器按 ADR-0007 双线程形态
组合：规划域线程拥有 `AxisGroup`/`AxisModel`、产出承诺轨迹环；RT 线程消费
环、在周期边界调用 `Servo` 接口并把反馈桥接回既有 `AxisModel` 钩子。
Adapters are outer-ring composition; the core keeps value semantics,
deterministic replay, and zero OS contact. The bridge is proven
semantics-free by the twin equivalence test (command domain identical cycle
by cycle). st 语言层（`core/st`）是与 adapters 平行的另一外圈消费面（只
消费 `fb/basic.h` 与 `rt/error.h`）。

X5 在该稳定 `Servo` 边界补齐 ADR-0006 的 IPC 软件形态：
`ipc_transport.h` 定义带 magic/version/record-size 的固定宽度 setpoint/
feedback SPSC 与状态双缓冲，`rt/ipc_channel.h` 提供映射期 owner 不可转让、
同 token 不可重复 claim、bounded、无 OS 接触的原语。Windows/Linux 命名共享内存只存在于显式
integration harness；默认 CTest 不创建进程，且该 harness 不构成权限边界。

B5 scope (real-drive context, plcopen-fieldbus repository): object-dictionary
mode handshakes, bus I/O, DC clock alignment. The interface itself stays
allocation-free and exception-free; 线程与时钟归宿主执行器所有（ADR-0007），
内核不触 OS 与总线。

T28 反馈通道毒性防线（KB-105，`servo.h` + `feedback_guard.h`）：`bridge_feedback`
对数值非有限反馈整帧原子拒绝（不部分覆写数字 IO 与 `AxisInfoInputs`）；
`FeedbackGuard` 为宿主执行器提供每轴零分配的有界状态机防护（首帧免跳变、单拍位置跳变
与速度/加速度/扭矩包络检查、可配连续容错次数 $K \in [1, 16]$、达限调用
`set_power_feedback(false)` 触发 `ErrorStop` 且锁存不自愈、`reanchor()` 支持合法
坐标重映射），规格见 `doc/compliance/feedback-toxicity-semantics.md`。

### F2 虚拟 CiA402 从站

`plcopen_core_cia402_pdo_tests` 在进程内交换两个固定的 6 字节 PDO。收发方向以从站为准，
字节偏移从每个 PDO 的起点计算。所有字段使用小端序，位置单位为编码器计数。

| 方向 | 字节 0–1（UINT16） | 字节 2–5（INT32） |
|------|-------------------|-------------------|
| RxPDO，主站写入 | `0x6040:00` 控制字 | `0x607A:00` 目标位置 |
| TxPDO，主站读回 | `0x6041:00` 状态字 | `0x6064:00` 实际位置 |

测试夹具先把控制字的状态机位交给 `Cia402Machine`。当拍进入或保持
`operation_enabled` 时，`ServoSim` 接受目标并在读回时报告该位置；其余状态保持上次接受的计数。
状态字只填状态机位。初始化、故障反应完成和快速停止完成由测试显式触发，
故障复位取控制字 bit 7 上升沿。控制字及状态字位型见
[驱动状态机表](https://doc.synapticon.com/circulo/system_integration/status_and_controlword.html)。

这是默认 CTest 的固定位置映射。在线 PDO 配置、驱动方言、EtherCAT 主站和物理停车留给后续总线与台架验证。
单独运行用 `ctest --test-dir build-sync -C Debug -R plcopen_core_cia402_pdo_tests --no-tests=error --output-on-failure`。

### T20 单轴反馈对拍与 CiA402 协调原语（KB-111 / KB-115）

公开头 `cia402_axis_coordinator.h`（KB-115）提供无 OS 依赖、零堆分配的单轴 CiA 402 CSP 周期协调器：
按 IEC 61800-7-201 16 位掩码解码 `0x6041` 状态字（兼容真机高字节动态标志位），校验 `0x6061 == 8`（CSP）与可配确认超时
`confirm_timeout_cycles ∈ [1, 64]`，执行有符号无溢出 `INT32` 计数换算、首拍零跳变实位对齐、采样序号单调新鲜度前置检查、
`FeedbackGuard` 单次毛刺保帧（`rejected_held` 不消耗待发目标）以及强故障当拍锁存并退役活动与缓冲命令。

[测试宿主](../test/virtual_cia402_axis.h)（KB-111）作为薄封装直接委托 `Cia402AxisCoordinator`，确保主仓单测与后续
`plcopen-fieldbus` 宿主共用同一份实现。见 [T20 矩阵](../../doc/compliance/t20-single-axis-feedback-semantics.md)、
[协调原语矩阵](../../doc/compliance/cia402-axis-coordinator-semantics.md)、`plcopen_core_cia402_feedback_tests`
与 `plcopen_core_cia402_coordinator_tests`。这些测试不访问网卡或驱动器，不证明实际停车效果。

### F2 过程数据逐拍回放与首失配定位（KB-116）

公开头 `cia402_pdo_replay.h`（KB-116）定义排除墙钟和网卡标识的定长 `Cia402ProcessTraceRecord`（`32` 字节 PDO 容量）、
无未对齐强转的小端读写原语与 `compare_pdo_traces` 首失配定位器，用于在主仓及后续 `plcopen-fieldbus` 双平台离线联调中逐拍比对
`TxPDO`/`RxPDO` 字节、采样序号、协调结果与错误码，精确报告首个分叉逻辑拍、字段与字节偏移。见
[F2 回放矩阵](../../doc/compliance/f2-pdo-replay-comparator-semantics.md) 与 `plcopen_core_cia402_pdo_replay_tests`。

### F3 首驱动静态拓扑映射与运动准入（KB-117）

公开头 `cia402_static_mapping.h`（KB-117）在真机和正式 ESI 到位前提供零分配、零内置厂商默认产品码的版本化驱动拓扑契约
`Cia402StaticDriveProfile`、从站启动期回读七类不匹配准入器 `verify_static_drive_admission` 以及门控 PDO 字段编解码器
`Cia402StaticPdoMapper`。仅当身份、修订、DC `SYNC0` 周期、电子齿轮/极性比例、完整 PDO 条目布局与 `0x6061 == 8`（CSP 显示值）
全部核验通过后才允许 `unpack_tx` / `pack_rx` 进入运动收发。见
[F3 静态映射矩阵](../../doc/compliance/f3-static-drive-mapping-semantics.md)、
[汇川驱动选型预审](../../doc/planning/inovance-drive-compatibility.md) 与 `plcopen_core_cia402_static_mapping_tests`。

### F1/F3 分布式时钟（DC）相位漂移锁相与周期时序账本（KB-119）

公开头 `cia402_dc_sync.h`（KB-119）提供纯 `int64_t` 纳秒运算、零浮点时间累加的参考从站 DC `SYNC0` 相位包裹与定点 PI 周期微调器
`DcPhaseServo`（抵消主从晶振频偏导致的唤醒相位单向累计漂移，带连续锁相确认窗与失锁滞回）以及在线 O(1) 周期时序统计器
`FieldbusCycleMonitor`（汇总唤醒延迟、周期起点间隔偏差、漏拍、I/O 超 `100 µs` 预算、周期超期、WKC 失配与供帧饥饿，给出动轴前准入门
`passes_timing_gate`）。见 [DC 锁相与时序矩阵](../../doc/compliance/dc-phase-sync-semantics.md) 与 `plcopen_core_cia402_dc_sync_tests`。

### F1/F2 主站调用边界双形态（直连 / X5 IPC）桥接与探针核对（KB-120）

公开头 `cia402_fieldbus_bridge.h`（KB-120）把已准入静态拓扑编解码器、CiA 402 控制字状态梯形（`0x0006 -> 0x0007 -> 0x000F`、`0x0002`、`0x0080`）、
`Cia402AxisCoordinator`、WKC 门控、逐拍回放记录以及**同进程直连（`step_direct`）和 `X5` `ServoIpcRegion` 两端分离/锁步 IPC 形态**收拢到统一的
无分配过程数据回调 `Cia402ProcessExchangeFn` 之上，使离线虚拟从站与后续 `plcopen-fieldbus` SOEM 主站在双形态下共用同一套收发核；同时提供
`0x60B8/0x60B9/0x60BA/0x60BB` 探针字段提取（`transport_ok` 门控与第 0 拍基线去抖）与软硬锁存偏差复核原语（不改动 `KB-022` 回零 FB）。
非拥有指针生命周期契约（`KB-101`）：`config.mapper` 与 `config.exchange_ctx` 须比 `Cia402FieldbusBridge` 长寿，`config.profile` 在 `configure()` 内按值拷贝不保留外指；
`X5` IPC 在不改动 `9344/128` 字节 ABI 的前提下保持已上电空闲拍（`has_target=false`）、毒反馈滤波、`executor_axis` 同拍故障锁存/复位与断流恢复排空语义与直连形态对等。见
[双形态桥接矩阵](../../doc/compliance/cia402-fieldbus-bridge-semantics.md) 与 `plcopen_core_cia402_fieldbus_bridge_tests`。

### F2/F3 跨平台单轴 CiA 402 离线主程序与双系统逐字节对拍（KB-122）

参考主程序 [`core/demo/cia402_single_axis_demo.cpp`](../demo/cia402_single_axis_demo.cpp)（目标 `plcopen_core_cia402_single_axis_demo`，
底层可复用运行头 [`core/demo/cia402_single_axis_runner.h`](../demo/cia402_single_axis_runner.h)）在单一进程内串联 `DcPhaseServo` 预锁相与
`FieldbusCycleMonitor` 准入、`Cia402StaticPdoMapper` SV660N `0x1702/0x1B02`（`19/25` 字节）准入、同进程直连与 `X5` `ServoIpcRegion<8>`
锁步双实例 64 拍全生命周期对拍（`+1.25 mm` 非零初位零跳变使能、正反向二进分数 CSP 步进、`0x60B9/0x60BA` 探针 1 正沿锁存核对、单拍毛刺
`FeedbackGuard` 保帧、WKC 失配同拍从站进 `Cia402State::fault` / 轴锁存 `ErrorStop` 与 `0x0080` 上升沿复位再使能，`fault_reset_emitted=1`），锁定跨平台 64 位 FNV-1a PDO 摘要
`0x7b48728487f1abff`，并支持 `--dump-pdo-csv` 与 `--dump-bench-csv`（可直接喂入 `plcopen_bench_audit --single`）。已在 Windows MSVC
（Debug/Release）与 WSL2 Ubuntu 24.04（GCC 13.3 / Clang 18.1.3 Release）下完成逐字节 CSV 等价与 `clang-tidy` 零告警验证。见
[跨平台主程序矩阵](../../doc/compliance/cia402-cross-platform-runner-semantics.md)、`plcopen_core_cia402_cross_platform_replay_tests` 与
`plcopen_core_cia402_single_axis_demo_smoke`。
