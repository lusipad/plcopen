# F1/F3 分布式时钟（DC）相位漂移锁相与周期时序预算账本语义矩阵

> 状态：**已批准（2026-12-14，维护者授权按跨平台接入计划全量推进纯软件阶段，覆盖 §2、§3 第 5·8 项及 §6）**。
> 接续 [ADR-0006 进程模型与 DC 时钟主从](../design/decisions/0006-fieldbus-process-model.md)、[单轴 CiA402 协调原语](cia402-axis-coordinator-semantics.md)（`KB-115`）与 [F3 静态拓扑映射](f3-static-drive-mapping-semantics.md)（`KB-117`），对应 [EtherCAT 跨平台接入计划 §2、§3 第 5·8 项与 §6](../planning/ethercat-igh-work-breakdown.md)。
> 目标是在 `core/adapters/` 提供零分配、纯整型纳秒的参考从站 DC `SYNC0` 相位漂移锁相控制器与周期时序/WKC/饥饿统计账本，供 `plcopen-fieldbus` 同进程直连与 `X5` IPC 双形态宿主共用，消除晶振频偏导致的唤醒相位单向累计漂移，并以统一整型口径判定 §6 周期健康门。

## 1. 定位与不变量

| 边界 | 不变量 |
|---|---|
| 分层与 RT 纪律 | 新增 `core/adapters/cia402_dc_sync.h`，仅依赖 `rt/error.h` 与标准整型头。纯定长值类型，零堆分配、零异常、零系统时钟/套接字调用、**零浮点时间累加**（全程 `std::int64_t` 纳秒与整数千分比/百万分比定点增益），纳入 `cmake/rt_safety_scan.cmake` 与 CMake `install` 导出 |
| 既有合同保持 | 不修改 `AxisModel`、`Cia402AxisCoordinator`、`ServoIpcRegion`（`sizeof(TransportHeader) == 128` 保持不变）及 18 份黄金回放；主机睡眠与网卡收发仍由外部宿主执行 |
| 诚实实时边界 | 本头提供确定性锁相控制律与时序统计判据；真实 Windows / Linux `PREEMPT_RT` 唤醒抖动与 72 小时 `p99.999 < 50 µs` 证据仍须在实机台架按 §6 独立采集核销 |

## 2. 决策点与测试入口

| 编号 | 行为提案 | 理由 |
|---|---|---|
| D1 大纪元安全的整型包裹相位差 | 定义 `wrap_dc_phase_error_ns(slave_dc_time_ns, target_offset_ns, period_ns)`：在合法周期 `period_ns ∈ [100,000, 100,000,000]`（覆盖 100 µs～100 ms，目标 `1,000,000` ns）与期望唤醒偏移 `target_offset_ns ∈ (-period_ns/2, +period_ns/2]` 下，用 64 位纯整型模运算将 `(slave_dc_time_ns - target_offset_ns)` 折叠到左闭右开区间 `[-period_ns/2, +period_ns/2)`，对负被除数和 `10^18` ns 大纪元时间戳零溢出、零浮点精度损失 | 符合硬规则 2“周期路径禁浮点时间累加”，避免运行数日后 `double` 纳秒尾数退化 |
| D2 有界定点 PI 周期微调（`DcPhaseServo`） | 配置 `DcPhaseServoConfig`：含 `period_ns`、`target_offset_ns`、比例增益 `kp_permille ∈ [0, 1000]`、积分增益 `ki_ppm ∈ [0, 200000]`、单拍最大周期调整幅值 `max_adjust_ns ∈ [1, period_ns / 10]`（如 1 ms 下 `20,000` ns = ±2%）、锁相容差 `lock_tolerance_ns ∈ [1, period_ns / 4]`、连续确认拍数 `lock_confirm_cycles ∈ [1, 1024]` 与失锁阈值 `unlock_threshold_ns ∈ [lock_tolerance_ns, period_ns / 2]`。每拍由包裹相位差更新带抗饱和钳位的积分项，输出有界调整量 `adjust_ns ∈ [-max_adjust_ns, +max_adjust_ns]` 与下一拍建议睡眠周期 `next_period_ns = period_ns - adjust_ns` | 正比例+积分环节可完全抵消主从晶振常值 ppm 频偏，单拍 `±10%` 以内硬限幅防止异常时间戳把控制周期压缩为零或剧烈跳变 |
| D3 锁相确认窗与失锁保护 | 仅当有效 DC 样本连续 `lock_confirm_cycles` 拍满足 `|phase_error_ns| <= lock_tolerance_ns` 时置 `locked() == true`；若当拍 `!dc_valid`（保持积分不发散并输出 `next_period_ns = period_ns`）或 `|phase_error_ns| > unlock_threshold_ns`，当即清除 `locked()` 并归零连续确认计数，须重新累积满窗方可恢复锁定 | 直接落实 §3 第 8 项“核实 DC 锁相收敛（唤醒相位相对 SYNC0 无单向累计漂移）”及 Windows 动轴前置护栏 |
| D4 §6 周期时序与总线健康账本（`FieldbusCycleMonitor`） | 定长 O(1) 统计器按拍接收 `(scheduled_wakeup_ns, actual_wakeup_ns, io_duration_ns, cycle_total_ns, dc_valid, dc_phase_error_ns, observed_wkc, planning_starved)`，累计总拍数、唤醒延迟最小/最大/最大绝对值、相邻周期起点间隔相对 `period_ns` 偏差最小/最大/最大绝对值、漏拍数（当相邻起点间隔 `>= 2 * period_ns` 时累加 `interval_ns / period_ns - 1`）、总线 I/O 耗时最大值与超 `io_budget_ns`（默认 `100,000` ns）次数、周期总耗时超 `period_ns` 超期次数、`observed_wkc != expected_wkc` 次数、DC 相位偏差极值与规划供帧饥饿次数 | 一一对应接入计划 §6 要求的全部实轴收发循环观测字段，无动态容器即可在线汇总 |
| D5 动轴前时序准入门判据 | `FieldbusCycleMonitor::passes_timing_gate(max_abs_interval_error_ns, max_abs_dc_error_ns)` 当且仅当 `total_cycles > 0`、`overrun_count == 0`、`missed_tick_count == 0`、`wkc_mismatch_count == 0`、`starvation_count == 0`、无非单调时间戳违约，且间隔偏差与有效 DC 相位偏差均不超过给定阈值时返回 `true` | 为第 8 项无运动联调升入第 9 项 CSP 动轴提供统一可测布尔门 |

## 3. 拒绝与退化

| 条件 | 结果 |
|---|---|
| `period_ns < 100,000` 或 `> 100,000,000`、`target_offset_ns` 越出 `(-period_ns/2, +period_ns/2]`、`max_adjust_ns == 0` 或 `> period_ns / 10`、`kp_permille`/`ki_ppm` 越界、`lock_tolerance_ns > unlock_threshold_ns` 或 `lock_confirm_cycles == 0` | `DcPhaseServo::configure` 返回 `invalid_argument`，保持原配置与未就绪状态不变 |
| 未成功 `configure` 调用 `DcPhaseServo::step` 或 `FieldbusCycleMonitor::record` | 返回 `precondition_failed`，不产出伪造锁相周期或统计通过位 |
| `FieldbusCycleMonitor::record` 收到负 `io_duration_ns`/`cycle_total_ns`，或相邻 `actual_wakeup_ns` 倒退（`<= prev_actual_wakeup_ns`） | 返回 `invalid_argument`，递增 `timestamp_violation_count` 且 `passes_timing_gate` 恒为 `false` |

## 4. 验收指标

| 测试入口 | 独立判据 |
|---|---|
| 大纪元相位包裹与非法配置拒绝 | 核对正/负时间戳、半周期临界点及 `10^18` ns 大纪元下的包裹相位差精确落在 `[-500,000, +500,000)` ns；覆盖 §3 全部非法配置与未配置调用拒绝 |
| 晶振频偏零累计漂移收敛与失锁重捕 | 在 1 ms 周期下注入初始相位差 `+180,000` ns 与恒定 `+150 ppm`（`+150` ns/拍）主从晶振频偏，验证闭环在 300 拍内将稳态相位差收敛到 `|e| <= 2,000` ns 并置 `locked() == true`（对比开环 1,000 拍单向漂移 `+150,000` ns）；随后注入单拍 `!dc_valid` 或大跳变验证当即失锁并在恢复稳定后重新满窗锁定 |
| §6 时序账本核算与冻结零分配 | 注入已知唤醒抖动、跨 3 ms 漏 2 拍、I/O 超 `100 µs`、周期超 `1 ms`、WKC 失配、供帧饥饿及时间戳倒退序列，逐字段核对计数与极值及 `passes_timing_gate` 翻转；纳入 `cmake/rt_safety_scan.cmake` 与 `plcopen_core_a2_alloc_guard` 20,000 冻结周期零分配 |

## 5. 范围外

| 暂缓 | 原因 |
|---|---|
| 操作系统高精度定时器（`clock_nanosleep` / Windows Waitable Timer）与网卡硬件时间戳调用 | OS 与驱动调用归独立仓 `plcopen-fieldbus` 平台层，主仓保持零系统调用 |
| 多从站传输延迟拓扑测距与参考时钟自动重选举 | 首期单轴以首台 CiA402 伺服为固定参考 DC 从站，多从站拓扑归后续阶段 |

## 6. 实现记录（2026-12-14，KB-119）

- 公开生产头 [`core/adapters/cia402_dc_sync.h`](../../core/adapters/cia402_dc_sync.h) 已落地大纪元防溢出的 64 位纯整型模包裹函数 `wrap_dc_phase_error_ns`、有界定点千分比/百万分比 PI 锁相器 `DcPhaseServo`（含锁相连续确认窗、失锁滞回与 `!dc_valid` 积分保持）以及 §6 周期时序/WKC/饥饿统计与准入门判据 `FieldbusCycleMonitor`，全程零浮点、零堆分配、零系统调用。
- 定向验收测试 [`core/test/cia402_dc_sync_tests.cpp`](../../core/test/cia402_dc_sync_tests.cpp)（`plcopen_core_cia402_dc_sync_tests`）经先行跑红后覆盖 `INT64_MIN/MAX` 与 `10^18` ns 大纪元包裹、非法配置拒绝、`+180 µs` 初偏叠加 `+150 ppm` 晶振频偏在 300 拍内收敛至 `|e| ≤ 2,000 ns` 并锁定（对比开环单向漂移 `+150,000 ns`）、失锁重捕及 §6 全部异常计数与 `passes_timing_gate` 翻转；20,000 冻结周期零分配检查已并入 [`core/test/a2_alloc_guard_tests.cpp`](../../core/test/a2_alloc_guard_tests.cpp)。
