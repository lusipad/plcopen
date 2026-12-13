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

### T20 单轴反馈对拍（KB-111）

[测试宿主](../test/virtual_cia402_axis.h)逐拍读取上一拍反馈，再决定是否发出位置目标。
它将采样序号、WKC、模式确认及可选测量的有效性与位置 PDO 分开注入。单次毛刺保留待发目标，
锁存故障则撤销该目标，并检查轴模型的活动和缓冲命令错误记录。复位、重新使能和新运动分别验证。
两拍确认窗口与拒绝阈值只用于测试。见 [T20 矩阵](../../doc/compliance/t20-single-axis-feedback-semantics.md)
和 `plcopen_core_cia402_feedback_tests`。这些测试不访问网卡或驱动器，不证明实际停车效果。
