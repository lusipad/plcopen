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
cmake --build build-sim1-win --config Release --target plcopen_servo_compare plcopen_servo_response_tests plcopen_mechanical_load_tests plcopen_feedback_link_tests plcopen_parameter_sweep_tests
ctest --test-dir build-sim1-win -C Release -R '^plcopen_(servo_response|mechanical_load|feedback_link|parameter_sweep)_tests$' --no-tests=error --output-on-failure
build-sim1-win/tools/twin/Release/plcopen_servo_compare.exe > build-sim1-win/summary.csv
build-sim1-win/tools/twin/Release/plcopen_servo_compare.exe --trace > build-sim1-win/trace.csv
build-sim1-win/tools/twin/Release/plcopen_servo_compare.exe --load
build-sim1-win/tools/twin/Release/plcopen_servo_compare.exe --load --trace > build-sim1-win/load-trace.csv
build-sim1-win/tools/twin/Release/plcopen_servo_compare.exe --feedback > build-sim1-win/feedback.csv
build-sim1-win/tools/twin/Release/plcopen_servo_compare.exe --feedback --trace > build-sim1-win/feedback-trace.csv
build-sim1-win/tools/twin/Release/plcopen_servo_compare.exe --sweep > build-sim1-win/sweep.csv
build-sim1-win/tools/twin/Release/plcopen_servo_compare.exe --sweep --trace > build-sim1-win/sweep-trace.csv
```

### Linux · GCC

```sh
cmake -S . -B build-sim1-gcc -DCMAKE_CXX_COMPILER=g++ -DCMAKE_BUILD_TYPE=Release -DPLCOPEN_BUILD_DEMOS=ON -DBUILD_TESTING=ON
cmake --build build-sim1-gcc --parallel 3 --target plcopen_servo_response_tests plcopen_mechanical_load_tests plcopen_feedback_link_tests plcopen_parameter_sweep_tests plcopen_servo_compare
ctest --test-dir build-sim1-gcc -R '^plcopen_(servo_response|mechanical_load|feedback_link|parameter_sweep)_tests$' --no-tests=error --output-on-failure
build-sim1-gcc/tools/twin/plcopen_servo_compare > build-sim1-gcc/summary.csv
build-sim1-gcc/tools/twin/plcopen_servo_compare --trace > build-sim1-gcc/trace.csv
build-sim1-gcc/tools/twin/plcopen_servo_compare --load
build-sim1-gcc/tools/twin/plcopen_servo_compare --load --trace > build-sim1-gcc/load-trace.csv
build-sim1-gcc/tools/twin/plcopen_servo_compare --feedback > build-sim1-gcc/feedback.csv
build-sim1-gcc/tools/twin/plcopen_servo_compare --feedback --trace > build-sim1-gcc/feedback-trace.csv
build-sim1-gcc/tools/twin/plcopen_servo_compare --sweep > build-sim1-gcc/sweep.csv
build-sim1-gcc/tools/twin/plcopen_servo_compare --sweep --trace > build-sim1-gcc/sweep-trace.csv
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
