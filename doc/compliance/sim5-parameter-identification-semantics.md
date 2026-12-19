# SIM-5 离线伺服参数辨识与独立留出集复验语义矩阵

> 状态：**已批准（2026-12-14，维护者确认 D1～D5 并授权按跨平台接入计划全量推进纯软件阶段）**。
> 2026-12-20 补充：[KB-124 运动起段观测覆盖](sim5-motion-coverage-semantics.md) 适用于 D2、D3。通过 D1 结构校验的行程仍需满足起段覆盖要求才能用于拟合和复验。
> 接续 [SIM-1](sim1-servo-response-semantics.md)（`KB-110`）、[SIM-2](sim2-mechanical-load-semantics.md)（`KB-112`）、[SIM-3](sim3-feedback-semantics.md)（`KB-113`）与 [SIM-4](sim4-parameter-sweep-semantics.md)（`KB-114`），对应 [EtherCAT 接入计划 §8](../planning/ethercat-igh-work-breakdown.md)。
> 目标是在真机台架（`S1a`）日志到位前，在 `tools/twin/` 固化按完整行程严格切分标定集与独立留出集的离线辨识与防过拟合复验管线：仅用标定集拟合整拍延迟、固有频率与阻尼比，冻结参数后在未参与拟合的留出集上核算跟随误差、过冲和停稳确认时间预测偏差，超差时显式降级为未验证/超差。**默认内置样本仍为离线合成夹具，仅验证辨识管线与防泄漏判据，不冒充汇川真机标定结果。**

## 1. 定位与不变量

| 边界 | 不变量 |
|---|---|
| 运行范围与零回归 | 仅在 [tools/twin](../../tools/twin/README.md) 新增 C++17 离线辨识与留出复验模块及 `--identify [--trace]` CLI 入口。`core/` 生产内核、18 份黄金回放与 `SIM-1`～`SIM-4` 既有八种 CLI 输出逐字节不变 |
| 管线就绪与真机诚实边界 | 默认无外部文件运行时使用带编码器量化与整拍延迟的多行程合成夹具检验可辨识性与降级门；同时提供纯内存 CSV 行程表解析接口以便后续 `S1a` 实测日志直接导入复验（`SIM-6`），在实测日志合入前不作任何真机保真声明 |
| 跨平台确定性 | 采用整拍延迟枚举 + 连续参数（`hz`、`damping`）确定性多尺度网格与坐标局部精化，零随机数、零第三方数值库依赖，确保 Windows MSVC 与 Linux GCC/Clang 输出在给定容差内一致 |

## 2. 决策点与测试入口

| 编号 | 行为提案 | 目的 |
|---|---|---|
| D1 按完整行程隔离标定集与留出集 | 定义完整行程记录 `IdentificationStroke`：含唯一非空 `stroke_id`、显式数据集角色 `DatasetSplit::{calibration, holdout}`、有符号非零目标位移 `target_delta`（支持正反向与多档幅值）、1 ms 节拍已发指令 `command[k]` 及带有效位的主机反馈观测 `(valid[k], feedback[k])`（兼容 `SIM-3` 丢帧空洞）。入口强制校验 `calibration` 与 `holdout` 均非空，且任意 `stroke_id` 不得跨集共享或同集重复，严禁把单条行程按时间拍切分混入两侧 | 从数据结构上杜绝同一行程尾段泄漏到验证集造成虚假拟合精度 |
| D2 整拍延迟与二阶模态确定性拟合 | 仅读取 `calibration` 行程集合，以全部标定行程有效观测拍上的归一化均方根位置残差（按各行程 `|target_delta|` 归一化后汇总）为目标函数：对整数附加延迟 `delay_ms ∈ [0, MaxDelayMs]`（默认 `MaxDelayMs = 12`）逐档执行确定性粗网格扫描（`hz ∈ [5.0, 80.0]`、`damping ∈ [0.01, 0.95]`）与固定轮数坐标步长折半精化，产出唯一冻结模型 `FrozenIdentifiedModel{hz, damping, delay_ms, calibration_norm_rmse}`；拟合全过程禁止访问 `holdout` 集合 | 覆盖 1 ms 节拍下常见伺服闭环带宽与整拍传输/滤波延迟，且无需梯度求导即可稳定跨越整拍离散跳变 |
| D3 冻结模型留出集三指标复验 | 锁定 `FrozenIdentifiedModel` 后，对每条 `holdout` 行程以其真实下发 `command` 推进前向仿真，在有效观测拍上与该行程实测反馈逐项对比三类指标：① 归一化跟随误差均方根差 `|RMSE_err_pred − RMSE_err_meas| / |target_delta|` 与峰值差；② 相对行程幅值的百分比过冲绝对差 `|OS_pred_pct − OS_meas_pct|`；③ 停稳确认时刻绝对差 `|T_pred_ms − T_meas_ms|`（统一按进入终点 `±1% · |target_delta|` 容差带并连续保持满 `20 ms` 有效样本复算，缺测打断计窗） | 直接对齐接入计划 §8 第二行“比较预测与实测的跟随误差、过冲、停稳时间” |
| D4 适用范围门控与超差降级 | 定义显式验收阈值 `ValidationThresholds`（默认：留出集归一化跟随误差 RMSE 差 `≤ 0.02`［2%］、过冲绝对差 `≤ 5.0` 个百分点、停稳确认时刻绝对差 `≤ 15 ms` 且实测与预测停稳确认性一致）。仅当**全部** `holdout` 行程同时达标时，总判定为 `IdentificationVerdict::validated` 并给出留出集已验证行程区间 `[min_abs_stroke, max_abs_stroke]` 及正反向覆盖标志；任一留出行程超差或一侧未确认停稳，立即降级为 `out_of_tolerance` | 防止标定集拟合优良但在不同行程/方向或存在未建模间隙时外推失真却仍被采信 |
| D5 CLI 与 CSV 导入/导出格式 | `plcopen_servo_compare --identify` 输出单行确定性汇总 CSV（含数据来源标记 `synthetic_fixture`、标定/留出行程数、拟合 `hz, damping, delay_ms`、标定归一化 RMSE、留出集三项最坏偏差、覆盖行程范围与最终判定）；`--identify --trace` 逐行程输出标定与留出两侧的实测指标、预测指标、三项偏差与单行程达标位；另提供 `parse_identification_strokes_csv` 解析逐拍行程 CSV。`--identify` 与 `--load`、`--feedback`、`--sweep` 两两互斥 | 既可在默认测试中闭环复算，又为后续真机采集 CSV 留好无额外依赖的离线入口 |

## 3. 拒绝与退化

| 条件 | 结果 |
|---|---|
| `calibration` 为空、`holdout` 为空，或任一 `stroke_id` 为空、同集重名、同时出现在 `calibration` 与 `holdout` | 整次辨识拒绝返回 `false`（CLI 写标准错误并返回 `1`），不产出拟合模型或 `validated` 结论 |
| 任一行程 `|target_delta| ≤ 1e-9`、指令或有效反馈含非有限值（`NaN`/`±Inf`）、有效观测拍数 `< 40` 拍，或导入 CSV 缺列/角色标签非法/拍号越界 | 整次拒绝返回 `false`，不静默跳过坏行程继续拟合 |
| 留出集某行程实测或预测在观察窗内未确认停稳 | 逐行程 CSV 的对应确认时刻与 `ΔT_ms` 留空；该行程单行判为未达标，总判定自动降级为 `out_of_tolerance` |
| CLI 传入未知参数、重复参数，或 `--identify` 与 `--load` / `--feedback` / `--sweep` 同用 | 与既有 CLI 一致，写标准错误并返回退出码 `2` |

## 4. 验收指标

| 测试入口 | 独立判据 |
|---|---|
| 数据泄漏与畸形样本拒绝 | 逐一注入空标定集、空留出集、跨集重复 `stroke_id`、零位移行程、`NaN` 反馈、有效拍不足 40 拍及畸形 CSV 文本，验证全部返回 `false` 且不写伪造通过记录 |
| 合成真值辨识与留出集恢复 | 用已知二阶伺服真值（如 `hz = 22.5 Hz, damping = 0.08, delay_ms = 3`，叠加 `4096 计数/rad` 量化与偶发单拍缺测）生成标定行程集（正反向短/中行程）和未参与拟合的独立留出行程集（不同幅值与速率限值），验证冻结模型精确恢复 `delay_ms == 3`、`hz` 相对误差 `≤ 2%`、`damping` 绝对误差 `≤ 0.01`，留出集全部达标并判为 `validated` |
| 结构失配超差降级与 CLI 复算 | 在二阶电机标定模型保持低残差的条件下，向留出集注入含显著未建模柔性间隙/模态偏移的行程，验证三指标偏差越门并如实降级为 `out_of_tolerance`；从 `--identify --trace` 逐行程输出独立复算 `--identify` 汇总表一致，且 `SIM-1`～`SIM-4` 既有八种输出逐字节不变 |

## 5. 范围外

| 暂缓 | 原因 |
|---|---|
| 汇川 SV660N 真机实测日志标定与台架 A/B 复核（`SIM-6`） | 依赖 `S1a` 硬件台架、具体订货号/固件锁定及现场试验记录 |
| 仅凭电机端单编码器同时盲辨识电机模态 + 负载惯量 + 刚度 + 反向间隙全部参数 | 欠激励下多物理参数存在不可辨识耦合，无负载端测量时不得声称末端间隙/负载参数已唯一标定（见接入计划 §7 第 2 条与 §8） |
| 1 ms 实时周期内的在线自适应参数辨识 | `SIM-5` 属离线规划/工具域批处理分析，不进入 `core/` 实时控制循环 |

## 6. 实现记录（2026-12-14，KB-118）

- [`tools/twin/parameter_identification.h`](../../tools/twin/parameter_identification.h) 与 [`tools/twin/parameter_identification.cpp`](../../tools/twin/parameter_identification.cpp) 已落地完整行程防泄漏校验 `validate_identification_strokes`、标定集整拍延迟与二阶模态确定性拟合 `fit_calibration_strokes`、冻结留出集三指标复验与超差降级 `run_parameter_identification`、纯内存逐拍 CSV 导入/导出 `parse_identification_strokes_csv` / `format_identification_strokes_csv`，并在 [`tools/twin/servo_compare.cpp`](../../tools/twin/servo_compare.cpp) 新增互斥的 `--identify [--trace]`。
- 定向纯内存测试 [`tools/twin/parameter_identification_tests.cpp`](../../tools/twin/parameter_identification_tests.cpp)（`plcopen_parameter_identification_tests`）经先行跑红后验证跨集重名/缺集/非有限/不足 40 拍/畸形 CSV 拒绝、真值（`22.5 Hz, 0.08, 3 ms` 叠加 `4096 计数/rad` 量化与稀疏丢帧）恢复（`identified_hz = 22.5003 Hz`、`identified_damping = 0.08001`、`identified_delay_ms = 3`、留出集正反向 `[0.35, 1.6] rad` 全部达标判为 `validated`）、留出集注入未建模柔性间隙与模态偏移时如实降级为 `out_of_tolerance`，以及从 `--identify --trace` 独立复算 18 列 `--identify` 汇总表；原有 `SIM-1`～`SIM-4` 八种 CLI 输出逐字节不变。复验入口见[工具说明](../../tools/twin/README.md)。
