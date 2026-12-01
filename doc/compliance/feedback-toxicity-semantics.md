# T28 反馈通道毒性防线语义矩阵（草案）

> 状态：**已批准（2026-11-28，维护者，按 v1 全范围）；已实现（KB-105）**。本文件是
> `long-term-plan.md` 难点 **T28（反馈通道毒性防线）** 及 `Stage-1` 物理闭环
> 中间基线的规范验收规格（normative）。
> 上位参照：[ADR-0004](../design/decisions/0004-servo-adapter-interface.md)（`Servo` 窄接口）、
> [commercial-gate-evidence.md](commercial-gate-evidence.md)（商用级 #1/#2/#4/#8）、
> [vms-plant-bridge-semantics.md](vms-plant-bridge-semantics.md)（D06/D07 协议毒样本与电源掉线语义）。

## 1. 定位与不变量

`T28` 负责保护 `core/adapters/` 与 `AxisModel` 反馈接入边界：阻止 `NaN`/`Inf`、
单拍异常位置跳变、超物理包络的速度/加速度/扭矩毒样本污染 `actual_*` 回读与
未来闭环控制，同时保持指令域规划输出逐位不变。**不改变以下既有合同**：

| 合同 | 保持 |
|---|---|
| `L0–L4` 核心层与 `L5` 命令域 | 零改动；命令规划、OTG、TOPP、blending、look-ahead 与 18 份黄金回放逐周期零差异 |
| `Servo` 窄接口（ADR-0004） | 不改变 `Servo::write_setpoints` / `Servo::read_feedback` 虚函数签名 |
| `AxisModel::set_actual_feedback` | 仍保持单帧有限性校验与值写入语义；防护逻辑集中在 `core/adapters/` |
| `rt::ErrorCode` 枚举 | 本批不新增 core `ErrorCode` 枚举值；故障触发沿用既有 `set_power_feedback(false)` → `ErrorStop` seam |
| 周期路径 RT 纪律 | `bridge_feedback` 与 `FeedbackGuard` 必须完全满足 `rt_safety_scan`：O(1) 时间、零堆分配、零阻塞锁、无异常、无系统调用、无浮点时间累加 |

## 2. 决策点（提案）

| 决策点 | 提案 | 理由 |
|---|---|---|
| `D01` `bridge_feedback` 整帧原子性 | 既有 `adapters::bridge_feedback(axis, feedback)` 返回 `rt::ErrorCode`。当 `feedback.{position, velocity, acceleration, torque}` 任一字段非有限（`NaN`/`Inf`）时，**整帧拒绝**并返回 `rt::ErrorCode::invalid_argument`，不得调用 `set_digital_input` 或 `set_axis_info_inputs` | 修复当前 `set_actual_feedback` 失败后数字 IO 与 `AxisInfoInputs` 仍被半帧覆写的原子性缺口 |
| `D02` 状态化防护器 `FeedbackGuard` | 在 `core/adapters/feedback_guard.h`（及 `core/adapters/` 出口）提供定长值语义、零分配的 `FeedbackGuard`（每轴一个实例，由宿主执行器持有）。配置 `FeedbackGuardConfig` 包含：`max_position_step`（单拍最大位置跳变绝对值，$>0$ 启用，`0` 禁用）、`max_velocity_abs`（速度绝对值上限，$>0$ 启用，`0` 禁用）、`max_acceleration_abs`（加速度绝对值上限，$>0$ 启用，`0` 禁用）、`max_torque_abs`（扭矩绝对值上限，$>0$ 启用，`0` 禁用）、`max_consecutive_rejects`（连续毒帧容忍上限，范围 `[1, 16]`，默认 `1`） | 既支持“单拍毒帧立即拉停（工业伺服默认 `1`）”，也支持在串口/编码器偶发单拍毛刺场景下配置 `K > 1` 做有限次容错保持 |
| `D03` 毒帧检测与分级处置 | 定义诊断枚举 `FeedbackFaultKind { none, non_finite, position_jump, velocity_envelope, acceleration_envelope, torque_envelope, latched_tripped }`。每次 `apply(axis, feedback)` 先校验有限性，再按位置跳变（`|pos - last_valid_pos| > max_position_step`）、速度、加速度、扭矩顺序判定。命中任一越界即判为毒帧：<br>1. **绝不**调用 `set_actual_feedback` / `set_digital_input` / `set_axis_info_inputs`（保留上一拍干净状态）；<br>2. 递增 `total_rejects` 与 `consecutive_rejects`，记录 `last_fault`；<br>3. 若 `consecutive_rejects < max_consecutive_rejects`：保持上一拍干净状态，返回 `rt::ErrorCode::ok`（计数可观测，合法帧到达后 `consecutive_rejects` 清零）；<br>4. 若 `consecutive_rejects >= max_consecutive_rejects`：置 `tripped = true`，同拍调用 `axis.set_power_feedback(false)`（对已上电轴经既有 `trigger_error` 进入 `ErrorStop`），返回 `rt::ErrorCode::precondition_failed` | 保证毒数据永远不进入核心 `actual` 快照；将单拍毛刺（Hold-Last-Good）与持续通道故障（Fail-Closed `ErrorStop`）清晰隔离 |
| `D04` 首帧基准与合法重映射豁免 | `FeedbackGuard` 初始处于 `primed == false`；首帧通过有限性与幅值校验后直接写入并建立 `last_valid_position`，**不做单拍位置跳变差分**。当宿主执行 `MC_Home`、`set_position` 或合法坐标重映射时，必须显式调用 `guard.reanchor(new_position)` 或 `guard.reset()` | 防止初始非零编码器位置或合法清零/回零坐标跳变被误判为物理编码器毒帧 |
| `D05` 故障不自愈（Fail-Closed） | 一旦 `tripped == true`，即使后续来帧恢复合法，`apply(axis, feedback)` 仍拒绝写入并维持 `tripped`（返回 `rt::ErrorCode::precondition_failed`、`last_fault == latched_tripped`），直到宿主显式调用 `guard.reset()` | 符合工业故障锁存纪律与 [vms-plant-bridge-semantics.md](vms-plant-bridge-semantics.md) D09 的不自愈原则 |
| `D06` 配置预检与不变性 | `configure(config)` 校验所有阈值为有限且 `>= 0.0`，且 `1 <= max_consecutive_rejects <= 16`。任意非法配置返回 `rt::ErrorCode::invalid_argument`，并保证原有配置与运行状态逐位不变 | 拒绝未定义阈值（负上限、NaN、零容忍次数）进入运行态 |
| `D07` `set_power_feedback(false)` 例外规则 | 毒帧被拒绝时，常规 `digital_inputs` 与 `info`（含 `communication_ready` / 限位位）一并冻结不更新；唯独当毒帧触发 `tripped` 时，防护器强制执行 `axis.set_power_feedback(false)` 通知核心断电停机 | 避免毒帧携带伪造限位/就绪位欺骗上层状态机，同时确保致命反馈故障必能拉停运动轴 |
| `D08` 上位工具对齐边界 | 本批锁定 `core/adapters/` C++ 契约与单元测试；Python `pyplcopen` 绑定暴露及 `tools/vms/` / `tools/so101/` 消费待本矩阵核心实现收口后另批或同批按需扩展 | 保持核心与工具面边界清晰、PR 评审粒度可控 |

## 3. 退化与拒绝规则（显式，进验收测试）

| # | 输入 / 状态 | 预期行为 | 验收方式 |
|---|---|---|---|
| 1 | `bridge_feedback` 收到 `position/velocity/acceleration/torque` 任一 `NaN` 或 `±Inf` | 返回 `invalid_argument`；`actual_*`、`digital_inputs` 与 `axis_info_inputs` 全部保持上一拍不变 | `adapters` 单测（半帧阻断断言） |
| 2 | `FeedbackGuard::configure` 传入负阈值、`NaN`/`Inf` 阈值或 `max_consecutive_rejects == 0` / `> 16` | 返回 `invalid_argument`；既有配置与内部状态逐位不变 | `FeedbackGuard` 配置单测 |
| 3 | `primed == false` 时首帧位置为 `1234.5`（远大于 `max_position_step`），其他字段合法 | 接纳首帧，`primed` 置 `true`，`last_valid_position = 1234.5`，不做跳变报错 | `FeedbackGuard` 首帧测试 |
| 4 | `max_consecutive_rejects = 3` 时连续收到 2 帧位置跳变毒帧，第 3 帧恢复合法 | 前 2 帧保持上一拍干净 `actual_*` 与数字 IO、`total_rejects == 2`、`consecutive_rejects == 2`、不拉停；第 3 帧恢复写入且 `consecutive_rejects` 归零 | 毛刺容错测试 |
| 5 | `max_consecutive_rejects = 1`（或累计连续达到 `K`）收到位置跳变毒帧 | 同拍置 `tripped = true`、调用 `set_power_feedback(false)` 令已上电轴进入 `ErrorStop`、`actual_*` 不被污染、返回 `precondition_failed` | 跳变拉停测试 |
| 6 | 速度 / 加速度 / 扭矩绝对值超过各自上限（即使位置未跳变） | 按对应 `FeedbackFaultKind` 拒绝写入，达到 `K` 拍后拉停 | 分字段包络测试 |
| 7 | `tripped == true` 后再送入完全合法的反馈帧 | 仍拒绝写入、保持 `ErrorStop`、不自动清除 `tripped`，返回 `precondition_failed` | 锁存不自愈测试 |
| 8 | 调用 `guard.reset()` 后重新送入合法首帧 | 清除 `tripped`、`consecutive_rejects` 与 `primed`，重新建立基准并恢复接纳 | 复位恢复测试 |
| 9 | 宿主在回零或 `set_position` 后调用 `guard.reanchor(new_pos)`，下一帧围绕 `new_pos` 微小步进 | 不触发 `position_jump`，正常接纳并更新为新基准 | 坐标重映射豁免测试 |
| 10 | 未启用某项限幅（阈值设为 `0.0`）时传入极大有限值 | 仅检查已启用的阈值字段，未启用字段放行 | 禁用字段测试 |
| 11 | 毒样本（随机 `NaN/Inf`/尖峰跳变）注入 `apply` 循环 | `AxisSnapshot::actual_*` 在任何时刻均有限且严格落在 `[min, max]` 合法区间内（对已启用限幅字段） | 毒样本 fuzz 测试 |

## 4. 纯软件验收指标

| 指标 | 硬门 |
|---|---|
| RT 安全性 | `cmake -P cmake/rt_safety_scan.cmake` 全绿；`FeedbackGuard` 无堆分配、无锁、无异常、无浮点时间累加 |
| 冻结窗口零分配 | 在 `FeedbackGuard::apply` 正常与毒帧路径上通过分配计数断言（0 次堆分配） |
| 既有回归与回放 | 全部现有 CTest 全绿；18 份黄金回放语料逐周期零差异 |
| 单测与边界覆盖 | 新增 `plcopen_core_feedback_guard_tests` 覆盖第 3 节全部 11 条规则，并运行 10,000 帧毒样本随机 fuzz |

## 5. 不做清单

| 非目标 | 原因 |
|---|---|
| 卡尔曼滤波 / 低通信号平滑 | T28 定位为确定性安全边界守门，不做状态估计或引入滤波相位滞后 |
| 修改命令域 `setpoint` | 反馈防护只保护 `actual` / IO 与故障联锁，不干预规划域输出（ADR-0004） |
| 新增 `rt::ErrorCode` 枚举 | 复用 `invalid_argument` / `precondition_failed` 与 `set_power_feedback(false)` 既有接口，避免破坏 ABI 与上层错误码映射 |
| 多轴联合相关性校验 | 首批按单轴独立守门；多轴协同停由既有轴组状态机与 H1 watchdog 承担 |
| 替代 T18 扭矩安全包络或硬件 STO | 本防线属软件反馈域健康检查，不构成功能安全（SIL/PL）或硬件 STO 替代 |

## 6. 实现记录（2026-11-28，KB-105；2026-11-29 审校加固）

- 整帧原子桥接：`core/adapters/servo.h` 的 `bridge_feedback` 升级返回 `rt::ErrorCode`，`set_actual_feedback` 失败时提前返回 `invalid_argument`，阻断 `digital_inputs` 与 `axis_info_inputs` 半帧覆写。
- 防护器实现：`core/adapters/feedback_guard.h` 实现 `FeedbackFaultKind`、`FeedbackGuardOutcome { none, applied, rejected_held, tripped }`、`FeedbackGuardConfig` 与 `FeedbackGuard`（零堆分配、定长值语义、`reset()` 保留 `total_rejects` 累计计数）。调用方可通过 `last_outcome()` 明确区分 `apply()` 返回 `ok` 时帧已被写入（`applied`）还是低于连续阈值被丢弃保持（`rejected_held`）；`bridge_feedback` 失败错误码被传播且绝不推进 `last_valid_position_`。当丢帧后恢复合法帧时，位置跳变仍相对于最后一次已接纳的 `last_valid_position_` 判定；触发 `tripped` 时调用 `axis.set_power_feedback(false)` 通知核心失电（已上电轴经既有 `trigger_error` 进入 `ErrorStop`，已禁用轴维持 `disabled`——不构成硬件 STO）。
- 验收与门禁：`core/test/feedback_guard_tests.cpp`（CTest `plcopen_core_feedback_guard_tests`）覆盖第 3 节全部 11 条规则、`last_outcome()` 状态机、禁用轴拉停语义与 10,000 帧毒样本 fuzz；`core/test/a2_alloc_guard_tests.cpp` 在冻结窗口内覆盖正常与毛刺保持路径（零分配）；RT 静态扫描与 18 份黄金回放零差异。
