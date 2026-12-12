# SO-ARM101 host tools

`plcopen_so101_discover` 是 Windows（原生 `COMx` / `\\.\COMx`）与 Linux/WSL2
（`/dev/ttyACM*`）下的首轮只读探测工具。它固定使用 1 Mbps、8N1，依次向
SO-ARM101 的舵机 ID 1～6 发送 `PING`，不发送寄存器写、`SYNC_WRITE`、校准或
运动命令。返回的 Status 只按原始字节打印，不解释尚未锁定的位定义。

`plcopen_so101_telemetry` 用于只读配置检查、连续回读和轨迹录制。
它仅发送 `READ`（读取型号、工作模式、扭矩使能、软限位与 `Homing_Offset`）和
周期性 `SYNC_READ`（地址 56..63 的位置/速度/负载/电压/温度），绝不写任何寄存器
或使能扭矩，用于核对标定零位、测量静止读数波动/回读间隔（实验预试第 2～3 步），
也可在自由状态下录制 Leader/手掰示范轨迹 CSV。

当前状态：Windows/Linux 软件测试已通过，真实 SO-ARM101 的反馈时序仍待[台架预试](../../doc/design/so101-joint-replay-experiment.md)验证。

`plcopen_so101_compare` 是不接触串口的离线 A/B 证据生成器。它让 naive
直通与 plcopen `JointStreamGroup` 使用同一组六轴目标、同一 50 Hz 周期和
同一场景，输出 command-only CSV；文件刻意不含 `actual`，避免把模拟命令
冒充真机反馈。

## 安全边界

- 先确认控制板、follower/leader 和电源电压标签；错误电压可能损坏舵机。
- 不要运行 `lerobot-setup-motors` 或其他 EEPROM 配置命令。
- USB 枚举可以在舵机电源关闭时完成；执行本工具前，须确认电源标签正确并
  清空机械臂运动范围。`PING` 不会使能运动。

## 构建与只读验证

### Windows 原生构建（推荐，免 `usbipd` 转发抖动）

```powershell
cmake -S . -B build-sync -DPLCOPEN_BUILD_SO101_TOOLS=ON
cmake --build build-sync --config Debug --target plcopen_so101_discover plcopen_so101_telemetry plcopen_so101_compare
.\build-sync\tools\so101\Debug\plcopen_so101_discover.exe COM3
.\build-sync\tools\so101\Debug\plcopen_so101_telemetry.exe COM3 --cycles 500 --rate-hz 50 --output stationary.csv
```

### Linux / WSL2 构建

将构建目录放在原生文件系统：

```bash
cmake -S /mnt/d/Repos/plcopen -B ~/build/plcopen-so101 \
  -DPLCOPEN_BUILD_SO101_TOOLS=ON \
  -DPLCOPEN_BUILD_DEMOS=OFF
cmake --build ~/build/plcopen-so101 --target plcopen_so101_discover plcopen_so101_telemetry
```

USB 控制板连接（WSL2 下经 `usbipd-win` 附加）后运行：

```bash
~/build/plcopen-so101/tools/so101/plcopen_so101_discover /dev/ttyACM0
~/build/plcopen-so101/tools/so101/plcopen_so101_telemetry /dev/ttyACM0 --cycles 500 --rate-hz 50
```

## 判断采集是否完整

发现工具要求 ID 1～6 都响应 PING。遥测工具要求六轴配置齐全，且**每一拍都在超时前收到六轴有效回包**。
满足对应条件返回 `0`。缺少配置或任一拍缺少关节回包时，遥测工具继续采集到指定拍数，
输出 `INCOMPLETE` 并返回 `2`。指定 `--output` 时仍会写出 CSV，覆盖同名文件。
串口或文件 I/O 错误返回 `1`，命令行参数错误返回 `64`。

CSV 保留原有列，在末尾追加 `host_rx_ms_1` 至 `host_rx_ms_6`。时间均相对于主机开始周期采集的单调时钟。

- `host_time_ms` 是该拍起点。`host_rx_ms_N` 是主机解析完关节 N 本拍首个有效回包的时刻。重复回包不覆盖首包。
- `fresh_N=0` 时对应时间留空，其他测量字段的占位零值不得当作实测数据。时间为零且 `fresh_N=1` 时记录有效。
- `max_gap_ms` 按各关节回包时刻独立统计，包含采集开始至首包、相邻回包、末包至采集结束的间隔。

`PASS` 只说明采集完整。串口缓冲与主机调度会影响回包解析时间，不能据此推断舵机内部采样时刻或保证实时性。

## 离线 A/B 证据

分别生成两种执行模式的相同 dropout 场景：

```bash
~/build/plcopen-so101/tools/so101/plcopen_so101_compare \
  --mode naive --scenario dropout --output naive.csv
~/build/plcopen-so101/tools/so101/plcopen_so101_compare \
  --mode plcopen --scenario dropout --output plcopen.csv
```

两个 CSV 均记录 `target`、`command_position`、`command_velocity`、
`command_acceleration`、整帧序号与 dropout 计数。场景在 3～6 秒停止发布
上层目标；plcopen 模式使用有界 upsample，并在组级 watchdog 到期后直接
进入 jerk 受限停止，naive 模式保持最后一次目标并在恢复时直接接收新目标。

当前确定性软件基线（GCC 13.3，未接硬件）：

| command-only 指标 | naive | plcopen |
|---|---:|---:|
| 最大速度 | 15.0 rad/s | 0.8 rad/s |
| 最大加速度 | 750.0 rad/s² | 5.0 rad/s² |
| 最大 jerk | 75,000.0 rad/s³ | 50.0 rad/s³ |
| dropout 识别 | 无 | 1 次，3.06 s |
| 六轴全部停稳 | 无 watchdog 状态 | 3.76 s |
| filter fault | 不适用 | 0 |

因此这组证据能直接展示三件事：同一输入下输出动力学有明确上限；任一帧流
断流会触发全组协同停车；序号、dropout 与 filter fault 都能由 CSV 审计。
它不能证明跟踪误差、舵机温升、负载能力或真机实时性，这些必须等实际反馈
接入后再补 `actual` 侧证据。
