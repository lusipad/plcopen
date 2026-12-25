# §5/§7/§8 台架记录可信度审计、A/B 配对效果复算与 VMS 二阶柔性从站语义矩阵

> 状态：**已批准（2026-12-14，维护者授权按跨平台接入计划全量推进纯软件阶段，覆盖 §3 第 9 项、§5、§7 与 §8 首行）**。
> 接续 [SIM-1～5 单轴离线对照链](sim4-parameter-sweep-semantics.md)（`KB-110/112/113/114`）与 [V1 VMS Plant 桥接语义](vms-plant-bridge-semantics.md)（`KB-104`），对应 [EtherCAT 跨平台接入计划 §3 第 9 项、§5、§7 与 §8](../planning/ethercat-igh-work-breakdown.md)。
> 目标是补齐离线工具面最后两块缺口：① 在 `tools/twin/` 提供统一的设备/离线周期日志可信度审计与同设备 A/B 配对效果复算工具（含 §5 固定步长延迟一拍斜坡自检、样本新鲜度未知标记、探针软硬锁存偏差、§7 周期/负载不一致单列与重复测量波动显著性门控）；② 在 `tools/vms/fake_plant.py` 为 `plcopen.plant/v1` 增加可选的指令延迟 + 二阶伺服 + 含间隙柔性负载 + 编码器量化单轴仿真模型，保留原一阶跟随模型为默认对照。

## 1. 定位与不变量

| 边界 | 不变量 |
|---|---|
| 运行范围与零核心侵入 | 仅新增 `tools/twin/bench_audit.{h,cpp}`、独立 CLI `plcopen_bench_audit` 与单测 `plcopen_bench_audit_tests`，并在 `tools/vms/fake_plant.py` 增加显式 opt-in 参数。`core/` 生产代码、18 份黄金回放、`plcopen_servo_compare` 既有模式及 `fake_plant.py` 默认一阶跟随行为（`KB-104`）逐字节不变 |
| 诚实归因纪律 | 工具对无负载端独立测量的日志显式标注结论限于电机编码器侧（`sensor_scope = motor_only`），对缺失反馈或改善未超过重复测量波动的对比保留为 `pending_verification` 或 `within_noise`，绝不虚报真机收益 |

## 2. 决策点与测试入口

| 编号 | 行为提案 | 理由 |
|---|---|---|
| D1 §5 周期记录可信度审计与固定步长斜坡校验 | 定义单次运行日志记录表（含头部锁定的 `period_ns`、`load_tag`、`counts_per_unit`、`zero_offset_counts`、`expected_wkc`、`has_load_sensor`，及逐拍 `cmd_seq`、`has_sample_seq`、`sample_seq`、`host_ns`、`dc_ns`、`sent_counts`、`raw_encoder_counts`、`statusword`、`wkc`、`valid`）。`audit_single_run` 统一核算有效样本峰值/均方根跟随误差、无效缺样数、**新鲜度未知拍数**（当 `!has_sample_seq` 时标为 `freshness_unknown`，绝不凭 `wkc == expected_wkc` 或 `cmd_seq` 递增冒充新采样）、WKC 异常数、周期超期与 DC 偏差，并内置 §5 斜坡核准器：对“每拍增加固定非零 `step_counts`、反馈落后一拍”的序列，逐拍核对首拍后绝对误差恰等于 `|step_counts|` | 逐字落实接入计划 §5“数据是否可信”与“故障是否可辨”全部核算与自检规则 |
| D2 §5 回零探针锁存对账表 | 支持对同一运行的回零/探针事件表 `(event_id, hw_latch_counts, sw_capture_units, tick_delta)` 按预设 `(max_abs_unit_diff, max_tick_delta)` 批量复核，输出最大软硬偏差、最大时间差与事件通过率，与 `KB-022` 软件捕获分开出账 | 为台架回零复核提供现成批处理判据 |
| D3 §7 / 第 9 项 同设备 A/B 重复试验复算门 | `evaluate_ab_runs` 接收基准 A 与候选 B 两组（每组 `1..N` 次重复运行）日志及预先锁定的工艺门 `(tolerance_units, confirm_window_ms, timeout_ms, max_overshoot_pct, min_meaningful_gain_ms)`：用同一确认窗规则（进入容差带连续保持满窗，缺样或出带重计）复算每次运行的停稳时间、过冲、跟随误差峰值/RMS 及停后残振；若 A、B 间 `period_ns` 或 `load_tag` 不一致，显式标记 `condition_mismatch` 并单列差异而不混算收益；计算逐对差值中位数与最坏值，并以同配置重复极差 `repeat_noise_ms = max(range(A), range(B))` 门控结论——仅当条件一致、零工艺越限、改善中位数 `>= min_meaningful_gain_ms` 且严格大于 `repeat_noise_ms` 时判为 `effective`，反馈缺失判为 `pending_verification` | 逐条落实 §3 第 9 项与 §7 第 1～4 步防伪造收益规则 |
| D4 独立 CLI `plcopen_bench_audit` | 提供零第三方依赖 CLI：`plcopen_bench_audit --self-check` 输出内置 §5 斜坡核准与 §7 A/B 对照基准 CSV；`--single <run.csv>` 输出单次可信度与探针审计 CSV；`--compare <a.csv> <b.csv>` 输出配对复算 CSV（支持同文件多重复 `rep_id`）。成功退出码 `0`，数据畸形或审计拒绝退出码 `1`，命令行参数错误退出码 `2` | 与 `plcopen_servo_compare` 职责解耦，真机第 9 项采回 CSV 后无需改代码即可直接复算双端记录 |
| D5 §8 VMS 锁步协议二阶柔性+量化单轴从站 | 在 `tools/vms/fake_plant.py` 新增可选 `--dynamics {first_order,servo_load}`（默认 `first_order` 保持 `KB-104` 完全不变）及 `--cmd-delay-ticks`、`--servo-hz`、`--servo-damping`、`--load-inertia`、`--load-stiffness`、`--load-friction`、`--load-gap`、`--encoder-counts-per-unit`：在 `LinearAxisKernel` 单轴模式下按整数 `period_ns` 模拟指令整拍延迟队列、二阶伺服电机、10 子步后向欧拉含间隙扭转负载及编码器量化回读，同时严格保持 `applied` 原样回显发送的 `command`（遵守 `KB-104` D06 防静默钳位合同） | 兑现 §8 首行“单轴复用 VMS 锁步协议，用独立模型模拟指令延迟、伺服响应、负载振动和反馈量化；现有一阶跟随模型只作对照” |

## 3. 拒绝与退化

| 条件 | 结果 |
|---|---|
| 日志为空、`counts_per_unit` 非有限或为 `0`、`period_ns == 0`、数值列含 `NaN`/`±Inf` 或 CSV 列头缺失 | `plcopen_bench_audit` 拒绝并写标准错误，返回退出码 `1`，不输出伪造误差或收益结论 |
| A、B 两端记录的 `period_ns` 或 `load_tag` 不同 | `evaluate_ab_runs` 强制输出 `verdict = condition_mismatch` 并单列两端周期与负载标签，禁止合并宣称算法有效 |
| 有效反馈缺失、观察窗内未确认停稳，或改善中位数 `<= repeat_noise_ms` / `< min_meaningful_gain_ms` | 分别归类为 `pending_verification`、`constraint_violated` 或 `within_noise`，绝不判为 `effective` |
| `fake_plant.py --dynamics servo_load` 传入负延迟、非正频率/惯量/刚度/编码器分辨率或负阻尼/摩擦/间隙 | 启动期参数校验拒绝（非零退出码），不进入锁步循环 |

## 4. 验收指标

| 测试入口 | 独立判据 |
|---|---|
| §5 斜坡校准、新鲜度未知与探针超差测试 | 验证固定步长 `+64` 计数/拍、反馈滞后 1 拍序列首拍后各拍绝对误差恒为 `64` 计数；无 `sample_seq` 但 `wkc` 正常的记录全部计入 `freshness_unknown`；探针软硬偏差在容差内通过、超容差或超时差精确检出 |
| §7 A/B 配对复算与四态门控测试 | 逐一构造：① 同周期同负载且改善显著大于重复噪声与门槛 → `effective`；② 改善落入重复测量波动带内 → `within_noise`；③ A 为 1 ms、B 为 2 ms 或负载不同 → `condition_mismatch`；④ 反馈全缺测 → `pending_verification`；⑤ 过冲越工艺上限 → `constraint_violated`，并校验 CLI 退出码与 CSV 字段 |
| §8 VMS `plcopen.plant/v1` 二阶柔性从站与排名反转 | 在 `tools/test_vms_protocol.py` 验证默认 `fake_plant.py` 输出与 `KB-104` 逐位一致；启用 `--dynamics servo_load` 后核对整拍延迟、量化台阶、`applied == command` 无损回显，以及在设计模态（`20 Hz`）与严重高频失配工况下直接轨迹 A 与整形轨迹 B 的过冲/停稳排名反转 |

### 时序诊断导出与固定周期约束

单次审计输出追加命令序号缺口、重复/乱序、漏拍及整行时间缺口计数；
A/B 导出分别汇总两侧的上述计数与周期超期数（包括失败的运行，合计饱和而非回绕）。
不改变现有列顺序、门控逻辑或 `--self-check` 格式。
VMS fake plant 在有效握手后锁定整数 `period_ns`，Step 提供的周期不符时在任何仿真状态
或故障注入更新前拒绝；支持的 0.5 ms / 1 ms 正常轨迹不变。进程内调用省略
Step 周期时仍使用已协商周期。
验收覆盖错周期、无握手、拒绝后的无状态污染、单次和重复运行 CSV 诊断字段。

## 5. 范围外

| 暂缓 | 原因 |
|---|---|
| 连接外部 VMS Node.js `plant-host.mjs` 或真机采集卡 | 保持 `KB-104` 边界，默认测试纯进程内确定性运行，不依赖外部 Node 仓库或网卡 |
| 多轴联动空间轮廓误差台架审计 | 首期聚焦汇川单轴带载定位与反向微调（§7 表第 1 行），多轴连续过弯留多轴阶段 |

## 6. 实现记录（2026-12-14，KB-121）

- [`tools/twin/bench_audit.h`](../../tools/twin/bench_audit.h)、[`tools/twin/bench_audit.cpp`](../../tools/twin/bench_audit.cpp) 与独立 CLI [`tools/twin/bench_audit_main.cpp`](../../tools/twin/bench_audit_main.cpp)（`plcopen_bench_audit`）已落地 §5 单运行日志可信度审计 `audit_single_run`（含固定步长延迟一拍斜坡校准与 `freshness_unknown_samples` 防伪装判定）、探针软硬锁存批量对账 `audit_probe_events` 及 §7/第 9 项配对 A/B 重复运行复算门 `evaluate_ab_runs`（`condition_mismatch`、`pending_verification`、`constraint_violated`、`within_noise`、`effective` 五态判定），支持 `--self-check`、`--single` 与 `--compare`。
- [`tools/vms/fake_plant.py`](../../tools/vms/fake_plant.py) 已新增显式 opt-in `--dynamics servo_load` 及 8 项物理参数校验与仿真（整拍延迟队列、ZOH 二阶电机、10 子步后向欧拉含间隙扭转负载、编码器量化与无损 `applied` 回显），默认 `first_order` 与 `--echo` 保持 `KB-104` 逐位不变。
- 定向纯内存测试 [`tools/twin/bench_audit_tests.cpp`](../../tools/twin/bench_audit_tests.cpp)（`plcopen_bench_audit_tests`）与进程内协议测试 [`tools/test_vms_protocol.py`](../../tools/test_vms_protocol.py) 经先行跑红后全部通过。复验入口见[工具说明](../../tools/twin/README.md)。

### 增量加固记录（2026-12-25，KB-125）

- **`!row.valid` 漂移过滤防大纪元污染**：[`tools/twin/bench_audit.cpp`](../../tools/twin/bench_audit.cpp) 的 `audit_single_run` 仅对 `row.valid == true` 的有效行锚定首个 `dc0` / `host0` 并核算 `max_abs_dc_drift_ns`（全日志无有效样本时保持 `0`，且 `missing_samples` / `wkc_anomaly_count` 等既有统计与判定门保持不变），防止真实 SOEM 2026 年纪元（`dc_ns ≈ 8.5e17 ns`）在第 0 拍或中途偶发丢帧（`valid = 0, wkc = 0, dc_ns = 0`）时污染 `8.5e17 ns` 级伪漂移或触发 `checked_sub_i64` 溢出导致整份台架日志审计失败。[`tools/twin/bench_audit_tests.cpp`](../../tools/twin/bench_audit_tests.cpp) 已补充 2026 年大纪元中途丢帧与第 0 拍丢帧专项回归测试。
