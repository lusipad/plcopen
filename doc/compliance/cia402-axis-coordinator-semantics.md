# 单轴 CiA402 协调原语语义矩阵（`core/adapters/` 生产头）

> 状态：**已批准（2026-12-13，维护者确认 D1～D5 及 16 位状态字/计数编解码、协调状态机与超时配置、RT 零分配与 T20 委托回归三个测试入口）**。
> 接续 [T20 单轴反馈对拍](t20-single-axis-feedback-semantics.md)（`KB-111`）与 [T28 反馈毒性防线](feedback-toxicity-semantics.md)（`KB-105`），对应 [EtherCAT 跨平台接入计划 §2、§3 第 4～6 项](../planning/ethercat-igh-work-breakdown.md)。
> 目标是将 `T20` 已验证的单轴计数换算、使能实位对齐、采样证据前置和故障锁存清队列提升为 `core/adapters/` 零 OS 依赖公开头文件，消除测试夹具与后续 `plcopen-fieldbus` 宿主的双份实现，并补齐真机 16 位状态字掩码与 `0x6061` 模式显示解码。

## 1. 定位与不变量

| 边界 | 不变量 |
|---|---|
| 分层与 RT 纪律 | 新增 `core/adapters/cia402_axis_coordinator.h`，仅依赖 `adapters/cia402.h`、`adapters/feedback_guard.h`、`adapters/servo.h`、`axis/state.h` 与 `rt/error.h`。纳入 `cmake/rt_safety_scan.cmake` 静态扫描、`plcopen_core_a2_alloc_guard` 冻结周期零分配门和 CMake `install` 头文件导出；无堆分配、无异常、无锁、无系统调用、无浮点时间累加 |
| 既有合同保持 | 不修改 `AxisModel`、`Cia402Machine`、`FeedbackGuard`、`Servo`、`X5 IPC` 的既有公开签名与行为，18 份黄金回放夹具逐位不变；停发位置目标仅描述宿主侧协调输出，不代替驱动器物理停稳或硬件 STO |
| 单一事实源 | 实现获批落地后，`core/test/virtual_cia402_axis.h` 改为薄封装委托该生产协调器，确保主仓 `plcopen_core_cia402_feedback_tests` 与后续 `plcopen-fieldbus` 双平台离线联调（第 6 项）执行同一份代码 |

## 2. 决策点与测试入口

| 编号 | 行为提案 | 理由 |
|---|---|---|
| D1 状态字掩码与计数换算 | ① `decode_cia402_statusword(std::uint16_t sw)` 按 IEC 61800-7-201 标准位掩码解码 `Cia402State`：`sw & 0x004F` 识别 `0x0000`（`not_ready_to_switch_on`）、`0x0040`（`switch_on_disabled`）、`0x000F`（`fault_reaction_active`）、`0x0008`（`fault`）；`sw & 0x006F` 识别 `0x0021`（`ready_to_switch_on`）、`0x0023`（`switched_on`）、`0x0027`（`operation_enabled`）、`0x0007`（`quick_stop_active`），忽略 `Remote`（bit 9）、`Warning`（bit 7）、`Target reached`（bit 10）、CSP `bit 12` 及厂商高字节位；未定义位组合显式返回 `invalid_argument`。② `Cia402PositionScale` 保持 `T20` D1：有限非零有符号 `counts_per_unit` 与 `std::int32_t zero_offset`，`raw = zero_offset + round(pos × scale)`，非有限或越出 `INT32` 显式返回 `out_of_range` / `invalid_argument`，不截断、不饱和 | 真机 `0x6041`（如汇川 SV660N 运行态 `0x1637`/`0x1237`）高字节动态置位，测试夹具原先的单字节相等比较（`tx[0] == 0x27`）在真机上会误判 |
| D2 周期帧与可配确认窗 | 定义纯值类型 `Cia402CycleSample`（含 `transport_ok`、`has_sequence`/`sequence`、`sample_current`、`position_valid`、`raw_position_counts`、16 位 `statusword`、有符号 8 位 `mode_display`［`0x6061:00`，CSP 固定为 `8`］、`power_available`、`stationary`、`handshake_denied`、可选 `velocity`/`acceleration`/`torque` 有效位与数值、数字输入与 `AxisInfoInputs`）及配置项 `confirm_timeout_cycles ∈ [1, 64]`（默认 `2` 拍，与 `T20` 夹具一致；真机可按驱动手册调整） | 用真实 `0x6061 == 8` 替代布尔模拟标志，同时兼容离线 2 拍反例与真机多拍模式切换确认 |
| D3 使能对齐与单拍准入 | 协调器 `step(axis, sample, request, staged_target)` 每拍先校验回读再决定输出：未使能且无 `enable` 请求时保持 `idle`、不发目标；收到 `enable` 后在 `confirm_timeout_cycles` 拍内等待 `Cia402State::operation_enabled`、`mode_display == 8` 且 `stationary`，重复请求不延长剩余超时窗口；确认当拍经 `FeedbackGuard` 接纳实位后，依次执行 `set_power_feedback(true)`、`set_position(pos)`、`set_power(true)`、`guard.reanchor(pos)`，并输出等于 `raw_position_counts` 的首拍对齐目标（零跳变），下一拍起才消费 `staged_target` | 严格保证非零初始位置或断线重连后首拍 `Δ0x607A == 0`，且等待期不缓存运动指令 |
| D4 分层故障与毛刺保持 | 已使能运行期依次校验：① 传输与 WKC（`transport_ok`）→ ② 采样新鲜度（`has_sequence && sample_current && sequence > last_sequence`，静止同值新帧合法）→ ③ 已启用 `FeedbackGuard` 限幅通道对应的测量有效位 → ④ 电源、`statusword` 仍为 `operation_enabled` 且 `mode_display == 8` → ⑤ `FeedbackGuard::apply()`：若 `last_outcome() == rejected_held`（连续数值毛刺 `< K`），保持上一拍反馈与 I/O、当拍不发目标且**保留 `staged_target` 不消费**；达到 `K` 次或命中 ①～④、目标编码越界、`motion_due` 供帧饥饿时当拍立即锁存 | 保持 `T28` 单拍抗毛刺能力与 `T20` 强故障零宽限边界完全自洽 |
| D5 锁存撤销与显式复位 | 锁存当拍清空待发目标，调用 `axis.set_power_feedback(false)`（已上电轴进入 `ErrorStop` 并以 `precondition_failed` 退役活动及缓冲命令；未上电轴保持 `disabled`）。锁存后健康帧与 `enable` 请求均不可解锁；仅在显式 `reset` 请求且同时满足 `transport_ok`、新鲜递增序号、必需字段齐全、状态字解码为 `switch_on_disabled`、`stationary`、`power_available`、`!handshake_denied`、配置合法且 `guard` 首帧接纳与 `axis.reset_error()` 成功时回到未使能态，不自动上电或续发旧目标 | 遵循 [现场安全与复位边界](sto-ss1-integration-boundary.md)，将复位、重新使能、新运动三步严格解耦 |

## 3. 拒绝与退化

| 条件 | 可观察结果 |
|---|---|
| `counts_per_unit` 非有限或为 `0`、`confirm_timeout_cycles` 不在 `[1, 64]`，或 `FeedbackGuardConfig` 非法 | `configure()` 返回 `invalid_argument`，协调器进入或保持锁存态，拒绝使能、发帧与复位 |
| `statusword` 命中 CiA 402 未定义位型，或 `mode_display != 8` | 状态字解码返回 `invalid_argument`；使能等待超窗或运行中失配均触发锁存，不发出 `0x607A` |
| 可选测量（速度/加速度/转矩）未提供有效位 | 若对应 `FeedbackGuardConfig` 阈值为 `0.0`（未启用该通道限幅），保留 `AxisModel` 上一拍对应实测值，绝不伪造 `0.0`；若对应阈值 `> 0.0`，按缺字段锁存 |
| 空闲静止拍无 `staged_target` 且 `motion_due == false` | 正常接纳新鲜反馈并返回 `idle`，当拍不报错、不计供帧饥饿；协调器输出标记 `has_target_counts == false`（由外层总线宿主按保持当前已对齐计数拍发 PDO，或由测试夹具核对无新目标） |

## 4. 验收指标

| 测试入口 | 独立判据 |
|---|---|
| 16 位状态字与计数编解码 | 覆盖全部 8 个标准 `Cia402State`（含 `0x1637`、`0x1237`、`0x0250` 等带 `Remote`/`Warning`/`Target reached`/厂商高字节位的真机状态字）及未定义位型拒绝；覆盖正反向比例、非零零偏、`±0.5` 取整、`INT32_MIN/MAX` 边界与溢出拒绝 |
| 协调状态机与超时配置 | 覆盖 `confirm_timeout_cycles = 1, 2, 5` 的边界确认与超窗锁存、重复 `enable` 不续窗、`0x6061` 非 `8` 拒绝、`rejected_held` 保帧续发、13 类故障原子锁存、活动与缓冲命令退役，以及断线位移后的复位→重使能实位对齐 |
| RT 零分配与 T20 委托回归 | `cmake/rt_safety_scan.cmake` 扫描通过（39 文件）；`plcopen_core_a2_alloc_guard` 覆盖协调器周期 `step()` 20,000 拍零堆分配；`virtual_cia402_axis.h` 委托生产头后 `plcopen_core_cia402_feedback_tests` 全绿，18 份黄金回放零差异 |

## 5. 范围外

| 暂缓 | 原因 |
|---|---|
| `0x6040` 控制字梯形自动下发序列与 `CSV`/`CST` 在线切模式握手 | 控制字步进已有 `Cia402Machine`，多模式在线切换待具体驱动对象字典（F3 定型）核准后单独扩展 |
| 真实采样序号来源（如探针/自定义 PDO 时间戳）与硬件回零锁存消费 | 依赖汇川具体型号、固件与 ESI 文件核定（见 [汇川选型预审](../planning/inovance-drive-compatibility.md)） |
| SOEM 套接字收发、DC 时钟 PI 锁相环与多轴协同故障停车 | 归独立工程 `plcopen-fieldbus`（F1/F2）及多轴故障矩阵另行审批 |

## 6. 实现记录（2026-12-13，KB-115）

- [生产协调原语头文件](../../core/adapters/cia402_axis_coordinator.h) 实现 `decode_cia402_statusword`、`Cia402PositionScale` 与 `Cia402AxisCoordinator`，纳入 `cmake/rt_safety_scan.cmake`（39 文件）及 CMake 安装目录导出。
- [专项回归测试](../../core/test/cia402_coordinator_tests.cpp) 经先行跑红后覆盖全部 8 个标准 CiA 402 状态与高字节标志（如 `0x1637`、`0x0250`）、未定义位型拒绝、有符号比例边界与溢出错误码、`confirm_timeout_cycles = 1 / 5`、`0x6061` 非 CSP 拒绝、`rejected_held` 保帧续发及活动/缓冲命令退役。
- [T20 测试宿主](../../core/test/virtual_cia402_axis.h) 已改为薄封装直接委托 `adapters::Cia402AxisCoordinator`，`plcopen_core_cia402_feedback_tests` 全绿；[冻结窗口分配门](../../core/test/a2_alloc_guard_tests.cpp) 验证周期交替正常发帧与单拍毛刺保持共 20,000 拍零堆分配，18 份黄金回放逐位不变。
