# 单轴伺服、机械负载与反馈链离线对照

用同一条 60 ms 的静止到静止轨迹，比较直接下发（A）和 ZVD 输入整形（B）。
两条指令分别驱动零初态模型。每拍 1 ms，观察 2 秒。全部参数为合成假设，
结果只描述这些模型，未用汇川真机标定。见 [KB-110 规格与验收](../../doc/compliance/sim1-servo-response-semantics.md)。

## 运行

从仓库根目录执行。只需 C++17 和 CMake，无需 Python、MuJoCo、VMS、网卡或伺服。
`PLCOPEN_BUILD_DEMOS` 控制演示工具，测试可独立构建。以下重定向会覆盖同名文件。

### Windows · PowerShell 7

```powershell
cmake -S . -B build-sim1-win -DBUILD_TESTING=ON -DPLCOPEN_BUILD_DEMOS=ON
cmake --build build-sim1-win --config Release --target plcopen_servo_compare plcopen_bench_audit plcopen_servo_response_tests plcopen_mechanical_load_tests plcopen_feedback_link_tests plcopen_parameter_sweep_tests plcopen_parameter_identification_tests plcopen_bench_audit_tests
ctest --test-dir build-sim1-win -C Release -R '^plcopen_(servo_response|mechanical_load|feedback_link|parameter_sweep|parameter_identification|bench_audit)_tests$' --no-tests=error --output-on-failure
build-sim1-win/tools/twin/Release/plcopen_servo_compare.exe > build-sim1-win/summary.csv
build-sim1-win/tools/twin/Release/plcopen_servo_compare.exe --trace > build-sim1-win/trace.csv
build-sim1-win/tools/twin/Release/plcopen_servo_compare.exe --load
build-sim1-win/tools/twin/Release/plcopen_servo_compare.exe --load --trace > build-sim1-win/load-trace.csv
build-sim1-win/tools/twin/Release/plcopen_servo_compare.exe --feedback > build-sim1-win/feedback.csv
build-sim1-win/tools/twin/Release/plcopen_servo_compare.exe --feedback --trace > build-sim1-win/feedback-trace.csv
build-sim1-win/tools/twin/Release/plcopen_servo_compare.exe --sweep > build-sim1-win/sweep.csv
build-sim1-win/tools/twin/Release/plcopen_servo_compare.exe --sweep --trace > build-sim1-win/sweep-trace.csv
build-sim1-win/tools/twin/Release/plcopen_servo_compare.exe --identify > build-sim1-win/identify.csv
build-sim1-win/tools/twin/Release/plcopen_servo_compare.exe --identify --trace > build-sim1-win/identify-trace.csv
build-sim1-win/tools/twin/Release/plcopen_bench_audit.exe --self-check > build-sim1-win/bench-self-check.csv
```

### Linux · GCC

```sh
cmake -S . -B build-sim1-gcc -DCMAKE_CXX_COMPILER=g++ -DCMAKE_BUILD_TYPE=Release -DPLCOPEN_BUILD_DEMOS=ON -DBUILD_TESTING=ON
cmake --build build-sim1-gcc --parallel 3 --target plcopen_servo_response_tests plcopen_mechanical_load_tests plcopen_feedback_link_tests plcopen_parameter_sweep_tests plcopen_parameter_identification_tests plcopen_bench_audit_tests plcopen_servo_compare plcopen_bench_audit
ctest --test-dir build-sim1-gcc -R '^plcopen_(servo_response|mechanical_load|feedback_link|parameter_sweep|parameter_identification|bench_audit)_tests$' --no-tests=error --output-on-failure
build-sim1-gcc/tools/twin/plcopen_servo_compare > build-sim1-gcc/summary.csv
build-sim1-gcc/tools/twin/plcopen_servo_compare --trace > build-sim1-gcc/trace.csv
build-sim1-gcc/tools/twin/plcopen_servo_compare --load
build-sim1-gcc/tools/twin/plcopen_servo_compare --load --trace > build-sim1-gcc/load-trace.csv
build-sim1-gcc/tools/twin/plcopen_servo_compare --feedback > build-sim1-gcc/feedback.csv
build-sim1-gcc/tools/twin/plcopen_servo_compare --feedback --trace > build-sim1-gcc/feedback-trace.csv
build-sim1-gcc/tools/twin/plcopen_servo_compare --sweep > build-sim1-gcc/sweep.csv
build-sim1-gcc/tools/twin/plcopen_servo_compare --sweep --trace > build-sim1-gcc/sweep-trace.csv
build-sim1-gcc/tools/twin/plcopen_servo_compare --identify > build-sim1-gcc/identify.csv
build-sim1-gcc/tools/twin/plcopen_servo_compare --identify --trace > build-sim1-gcc/identify-trace.csv
build-sim1-gcc/tools/twin/plcopen_bench_audit --self-check > build-sim1-gcc/bench-self-check.csv
```

## SIM-1 · 如何判读电机响应

一阶对照每拍消除 20% 的位置误差。二阶模型的固有频率从 10 到 60 Hz，每 5 Hz 一档，
阻尼比取 0.05 或 0.20，额外延迟取 0 或 2 拍。ZVD 固定按 20 Hz、阻尼比 0.05 配置，
以便观察模型偏离设计工况时的效果。

- `summary.csv` 每个工况一行，共 45 行数据。确认时刻从任务起点算起，已包含整形造成的延迟。
  `shaper_tail_ms` 为指令整形尾长，不能再次加到停稳时间上。`B_minus_A_ms` 为负表示 B 更早停稳。
- `trace.csv` 每组含第 0～2000 拍，共 90,045 行数据。按 `model,hz,damping,delay_ms` 分组，
  沿 `t_ms` 对照 `cmd_A/B` 与 `position_A/B`。第 k 拍输入影响第 k+1 拍及之后的位置。
- 归一化终点为 1。从最后一次出带后的首个带内样本起，连续保持在 [0.99, 1.01] 满 20 ms
  才确认停稳。若观察窗口不足，确认时刻与相关差值留空。过冲单独以行程百分比报告。

零额外延迟、阻尼比 0.05 时，20 Hz 模型从 582 ms 缩短到 113 ms，40 Hz 模型从 153 ms
延长到 178 ms。判断收益时要同时看过冲与任务时间。改变设备配置后需用独立测量复验。

## SIM-2 · 如何判读负载响应

`--load` 单独对比 20 Hz、阻尼比 0.05、零额外延迟的电机模型。模拟电机角度经有间隙的扭转弹簧
驱动惯性负载，目标为 1 rad。每个电机采样周期内，负载通过 10 个 0.1 ms 子步更新。
参数、单位与积分公式见 [KB-112 规格](../../doc/compliance/sim2-mechanical-load-semantics.md)。

- `--load` 分别报告 `motor_A`、`motor_B`、`load_A`、`load_B` 的停稳确认时刻和过冲。
  例如 B 的电机侧在 113 ms 确认，负载侧到 318 ms 才确认。若某一侧未确认，该通道时间留空。
- `--load --trace` 每拍输出一行，共 2001 行数据。按同一 `t_ms` 比较 `cmd_*`、`motor_*` 和 `load_*` 的角度。

本例只模拟电机对负载的单向驱动，未把负载反力传回电机。后向欧拉会引入数值耗散，
不能据此推断真实设备的阻尼、驱动转矩或最终节拍。

## SIM-3 · 主机何时能确认负载停稳

`--feedback` 给 SIM-2 的两条负载轨迹加上相同的合成编码器和反馈时序。
指令、模拟电机和负载运动保持不变。编码器为 4096 计数/rad，基础延迟 2 拍，
最大有效年龄 4 拍。扰动按固定拍号注入，详见 [KB-113 规格](../../doc/compliance/sim3-feedback-semantics.md)。
`--feedback` 和 `--load` 互斥，均可与 `--trace` 组合。

- 汇总按 A、B 各列一行。量化误差比较回读与**源拍**位置，同期观测误差比较回读与**到达拍**位置。
  缺测打断确认窗口。B 组负载在 318 ms 确认停稳，主机因第 302、303 拍缺测，从第 304 拍重新计时，到 324 ms 才确认。
- 逐拍 CSV 中，`emitted_status` 表示该拍发出帧在整个观察窗内的最终归类。
  `source_tick` 和 `age_ms` 则描述该拍收到并接纳的帧。第 63 拍发出的帧丢失，但主机同拍收到源拍 62 的反馈。
  未接纳新反馈时，后六列留空。有效计数为零时写 `0`。
- 扰动只影响主机能观察到的信息。该模型不执行真实协议栈，也不模拟掉线后的驱动反应。

## SIM-4 · 参数不确定性与反馈扰动扫描

`--sweep` 在固定名义 ZVD（20 Hz、阻尼比 0.05）下，扫过电机频率（14～30 Hz）、电机阻尼比（0.03～0.12）、
负载惯量（0.0007～0.0015 kg·m²）、单侧间隙（0～0.005 rad）和三档反馈扰动（`nominal`、`jittered`、`degraded`）
共 486 组工况。扰动由固定位宽 `SplitMix64` 种子 `0x53494D34` 确定性生成，详见
[KB-114 规格](../../doc/compliance/sim4-parameter-sweep-semantics.md)。`--sweep` 与 `--load`、`--feedback` 两两互斥。

- `--sweep` 输出单行 28 列聚合统计：五类结果计数（`b_dominates`、`tradeoff`、`reversal`、`b_rescues`、`both_unconfirmed`）、
  负载与观测未确认次数、时间差与负载过冲差的最小值/中位数/最大值，以及最差反转工况定位。
- `--sweep --trace` 逐工况输出 486 行，便于按五维参数筛选边界工况并独立复算整份汇总表。
- 默认软负载网格下，负载侧 B 在全部 486 组均停稳（过冲差中位数 `−59.53` 个百分点）；持续到观察末尾的偶发到达抖动会打断
  SIM-3 的末尾 20 ms 连续新鲜样本窗口，从而在观测侧体现为 `both_unconfirmed`，与物理未停稳分开计数。

## SIM-5 · 离线伺服参数辨识与留出集复验

拟合与复验先检查[起段观测覆盖（KB-124）](../../doc/compliance/sim5-motion-coverage-semantics.md)。
已发指令首次沿目标方向达到行程的 1% 后，接下来 60 拍内至少 40 拍反馈有效。
任一行程未达到起点或观测不足，整批返回 `false`，不出具辨识结论。原始 CSV 仍可保存和复查。

`--identify` 按完整行程严格隔离标定集（`calibration`）与独立留出集（`holdout`），仅在标定集有效观测拍上枚举整拍附加延迟（0～12 拍）并对二阶固有频率（5.0～80.0 Hz）与阻尼比（0.01～0.95）执行确定性多尺度网格与坐标步长折半精化，冻结 `FrozenIdentifiedModel` 后在未参与拟合的留出集上逐行程复验归一化跟随误差 RMSE 差（默认阈值 `≤ 0.02`）、百分比过冲绝对差（`≤ 5.0` 个百分点）和停稳确认时刻绝对差（`≤ 15 ms`，进入终点 `±1%` 容差带并连续保持满 20 ms 有效样本，缺测打断计窗）。详见 [KB-118 规格](../../doc/compliance/sim5-parameter-identification-semantics.md)。`--identify` 与 `--load`、`--feedback`、`--sweep` 两两互斥。

- `--identify` 输出单行 18 列汇总 CSV：数据来源标记（默认 `synthetic_fixture`）、标定/留出行程计数与达标数、拟合 `identified_hz,identified_damping,identified_delay_ms`、标定归一化位置 RMSE、留出集三项最坏偏差、留出行程覆盖区间 `[min_abs_stroke, max_abs_stroke]`、正反向覆盖位与最终判定（`validated` 或 `out_of_tolerance`）。
- `--identify --trace` 逐行程输出标定与留出两侧（默认各 4 条正反向不同幅值与速率限值的 OTG 行程）的实测指标、预测指标、偏差与单行程达标位，可独立复算整行汇总表；若某行程未确认停稳，对应确认时刻与时间差留空并触发 `out_of_tolerance` 降级。
- 默认内置样本由真值 `22.5 Hz`、阻尼比 `0.08`、附加延迟 `3 ms` 叠加 `4096 计数/rad` 编码器量化与固定种子稀疏单拍丢帧合成，仅用于离线验证防数据泄漏辨识管线与结构失配超差降级门；`parse_identification_strokes_csv` 提供纯内存逐拍行程 CSV 导入与校验接口供后续实测日志接入，在真机日志合入前不代表汇川伺服实测标定结果。

## 台架记录审计与 A/B 配对复算（`plcopen_bench_audit`，KB-121）

独立工具 `plcopen_bench_audit` 对应 [接入计划 §5、§7 与第 9 项](../../doc/planning/ethercat-igh-work-breakdown.md)，用同一套确认窗口和容差规则离线审计单次采集或双端 A/B 重复运行 CSV（详见 [KB-121 规格](../../doc/compliance/bench-audit-vms-plant-semantics.md)）：

- `--self-check`：执行内置 §5“每拍固定步长、反馈落后一拍（首拍后误差恒为一拍步长）”校准与 §7 A/B 有效改善 vs 周期/负载不一致单列基准，输出自检汇总 CSV。
- `--single <run.csv>`：核算有效样本跟随误差峰值/RMS、缺样数、新鲜度未知拍数（不以 WKC 正常冒充新采样）、WKC 异常、周期超期、DC 漂移、传感器覆盖范围（`motor_only` / `load_and_motor`）与探针硬件锁存对账表。
- `--compare <a.csv> <b.csv>`：对基准 A 与候选 B 的重复运行记录统一复算停稳时间与过冲，当 `period_ns` 或 `load_tag` 不一致时强制输出 `condition_mismatch`，并以同配置重复极差 `repeat_noise_ms` 门控 `effective`、`within_noise`、`constraint_violated` 与 `pending_verification`。

`--single` 在原有列之后追加 `cmd_seq_gap_count`、`cmd_seq_out_of_order_count`、
`omitted_cmd_cycles` 和 `host_time_gap_count`；`--compare` 在原有列后按 A/B 两侧
分别输出上述四项与 `cycle_overrun_count` 的跨重复运行合计，含不通过时序门控的运行。
计数为无符号整数，合计溢出时饱和到 uint64 最大值。建议 CSV 消费者按列名读取；
`--self-check` 格式、原始采集日志格式与 A/B 判定规则保持不变。

### SIM-6 接入前的离线核验

先用 [KB-122 单轴程序](../../core/adapters/README.md#f2f3-跨平台单轴-cia-402-离线主程序与双系统逐字节对拍kb-122) 检查台架格式。
在上面的 Windows 构建目录中执行以下命令，Linux 使用对应构建目录并去掉 `Release/` 和 `.exe`。

```powershell
cmake --build build-sim1-win --config Release --target plcopen_core_cia402_single_axis_demo plcopen_bench_audit
build-sim1-win/core/Release/plcopen_core_cia402_single_axis_demo.exe --dump-bench-csv > build-sim1-win/bench-demo.csv
build-sim1-win/tools/twin/Release/plcopen_bench_audit.exe --single build-sim1-win/bench-demo.csv
```

程序回放 64 拍，台架 CSV 只导出其中的 44 拍正常记录。预期 44 个有效样本、零缺测、零 WKC 异常、
1 个探针事件通过，`sensor_scope=motor_only`。这份文件用于验证审计链路，长度不足以辨识。

| 数据 | 接入要求 |
|---|---|
| 台架原始记录 | 保留导出样例的表头。固定 `period_ns`、`load_tag`、带符号的 `counts_per_unit`、`zero_offset_counts` 和 `expected_wkc`。另存设备、固件、整定与负载信息。按采集顺序逐拍记录，缺反馈仍保留该拍指令并标 `valid=0`。无采样序号时标 `has_sample_seq=0` |
| 采样核对 | 先核对原始时间戳、周期数和指令完整性。整行丢失时不能直接按行号推算时间。缺测、采样新鲜度未知、重复或乱序均使 A/B 停稳确认失效，从下一有效新样本重新计窗。不得用目标值回填反馈 |
| SIM-5 行程表 | 表头为 `stroke_id,split,target_delta,t_ms,command,valid,feedback`。每条行程有唯一 ID，按整条划入 `calibration` 或 `holdout`。每条必须覆盖 `t_ms=0…2000`，一拍 1 ms，每拍恰一行，全程至少 40 拍有效。缺测行写 `valid=0`，反馈留空 |
| 单位与零点 | 对指令和反馈使用同一已核定的起点及比例。先用 `(counts - zero_offset_counts) / counts_per_unit` 换算绝对位置，再减行程起点。用预定终点减起点得到带符号的 `target_delta`，保留原始延迟 |

台架日志与行程表分开保存。当前 `--identify` 只运行内置合成样本。外部行程表经
[`parse_identification_strokes_csv`](parameter_identification.h) 读入后调用 `run_parameter_identification`，
传入可追溯的来源标记。两种读取器遇到流读取错误都拒绝整批。
真机校准和独立复验仍需 [S1a 的完整实测记录](../../doc/planning/ethercat-igh-work-breakdown.md#8-以仿真为主时怎样减少真机试验)。
