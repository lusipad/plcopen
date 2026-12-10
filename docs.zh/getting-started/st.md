# IEC 61131-3 ST — 30 分钟上手

如果你希望在同一套运动内核之上使用 PLC 风格时序逻辑，就使用内置 ST 运行时。
内存、绑定和 scan 调度仍由宿主负责；VM 只负责执行程序。

这条上手路径会带你完成：编译一段 ST 程序、绑定一个 `AXIS_REF`、驱动
`MC_Power` 和 `MC_MoveAbsolute`，然后通过宿主侧的 symbol 读取观察完成状态。
下面这份完整宿主程序已在 CI 中编译并运行。

## 本地 ST 仿真工作台

在源码仓根目录运行以下命令。桌面界面需要带 Tk 的 Python 3.10 或更新版本。

```sh
cmake -S . -B build -DPLCOPEN_BUILD_DEMOS=ON
cmake --build build --config Release --target plcopen_st_workbench_runner
python tools/st_workbench/workbench.py
```

编辑器打开时自带一个三段直线程序。按 **F5** 运行，观察虚拟轴组先在 XY 平面走到
`(12, 8, 0)`，再抬升到 `(4, 8, 6)`。把第三段的 `Target.value[2] := 6.0`
改为 `9.0`，再次按 F5，查看三维视图中的新终点。**保存 ST** 保存可重新打开的源码，
**导出 CSV** 保存本次运行的周期号与 XYZ 指令位置。

要重看换段过程，点 **重置**，在 `Segment := Segment + 1;` 所在行按 **F9** 设置断点，再按 **F5**。
程序在执行该语句前暂停；按 **F10** 执行一条语句，观察 `Segment` 的变化。
**周期单步** 推进到本次扫描结束或下一个断点。完整扫描结束后才增加一个坐标样本，
因此源码单步时可以看到变量先改变、轨迹随后更新。一次可设置一个行断点；再次按 F9 可清除。

宿主以 1 ms 为一个虚拟周期，运行单个 `PROGRAM`。`G : GROUP_REF` 绑定到已使能的三轴组，
`AxisX`、`AxisY`、`AxisZ` 可声明为 `AXIS_REF`。位置使用程序长度单位，
运动参数沿用内核的每周期单位。ST 程序会循环扫描；点 **暂停** 可停止推进，每次运行最多
保留 10,000 个周期以及初始坐标。自定义构建目录可通过 `--runner <可执行文件路径>` 指定。

### 浏览器离线演示

双击 `plcopen-gantry-offline.html`，即可在浏览器里运行。HTML 包含页面、ST 示例和编译为
WebAssembly 的 PLCopen 内核，运行时只需要浏览器。要从源码重新生成，在已激活的
Emscripten SDK 环境中运行以下命令。打包步骤使用 Python 3.10 或更新版本。

```sh
emcmake cmake -S . -B build-wasm -DCMAKE_BUILD_TYPE=Release -DPLCOPEN_BUILD_OFFLINE_WORKBENCH=ON -DPLCOPEN_BUILD_DEMOS=OFF -DBUILD_TESTING=OFF
cmake --build build-wasm --target plcopen_st_workbench_offline
```

`build-wasm/plcopen-gantry-offline.html` 可复制到其他目录单独打开。页面会载入并编译默认
三轴龙门 ST 示例。点 **一键试跑**，工作台会自动放入工件并启动。也可以用 **放入工件**
和 **启动循环** 手动操作，观察夹紧、走矩形轮廓并抬升、松开。
按 **停止循环** 时，运动沿当前路径受控减速并保留夹紧。再次按 **启动循环** 从停点继续。
工具栏 **运行 / 暂停** 控制仿真扫描，便于调试。

点击 **I/O 监视** 中的信号，可跳到 ST 的 `AT %IX…` 或 `AT %QX…` 声明。
`ClampCmd` 在扫描结束时提交给虚拟夹具。夹具关闭或打开到位后，PLC 在下一拍读到
`ClampClosed` 或 `ClampOpened`。**信号时序**、事件日志和轨迹使用同一组周期编号。
可在 `ClampCmd := …` 所在行设置断点，比较语句单步和完整扫描对夹具的影响。

把末段抬升高度从 `18.0` 改成 `27.0`，编译并重新放入工件运行，再在 XY 和三维视图
对照指令坐标。拖动回放游标可定位历史点，**导出 CSV** 可保存逐周期坐标。
开发时也可用原生运行器执行同一页面，入口为 `python tools/st_workbench/demo_host.py --open`。

**故障注入**位于设备视图下方。两种故障由 ST 读取夹紧反馈后判定：

| 注入 | ST 联锁与报警 | 时序观察 |
| --- | --- | --- |
| 夹紧不到位 | 夹紧请求持续 250 ms 仍不到位时锁存 `101`，轮廓保持禁止 | `%QX0.0` 置位、`%IX0.3` 始终为零、`%QX0.4` 在超时后置位 |
| 夹紧反馈丢失 | 走轮廓时锁存 `102`，轴组沿路径减速并保持夹紧指令 | `%IX0.3` 下降与 `%QX0.5` 上升发生在同一拍，停稳后 `%QX0.3` 置位 |

从 **定位时序** 可以跳到报警首次出现的扫描周期。按 **解除注入** 后，等夹紧反馈恢复且轴组停稳，
再按 **报警复位**。复位通过 `%IX0.5` 向 ST 发出一个扫描周期的脉冲，程序仍保持等待 **启动循环**。

#### 机床配置

在页面右上角打开 **机床配置**。可改 X/Y/Z 行程上限、工件宽深，以及左右夹爪开位 X
和夹具中心 Y。坐标以原点 0 起算，工件中心固定在 `(57, 37)`。**应用并运行** 会用当前
ST 源码开启一次新仿真，自动放入工件并启动，轨迹和 I/O 记录从第 0 拍开始。

先用默认配置运行一次，再把工件宽度从 `82` 改到 `88`。两侧夹爪更早碰到工件，
**信号时序** 显示从夹紧指令上升到反馈置位的等待时间从 60 拍变为 35 拍。
把夹具中心 Y 移到 `100` 可演示夹具错位引发的 `101`；把 X 行程改成 `60`，
原 ST 的 `X=92` 目标会被 PLCopen 的软限位拒绝。

#### 设备摆放与 I/O 绑定

打开 **设备建模**。在左边选择要移动的设备，再点击 XY 平面，也可以直接输入坐标。
工件可移动中心，夹具可整体移动或分别调整左右爪开位。三只传感器按 **S1 工件到位**、
**S2 夹紧到位**、**S3 松开到位** 编号。S1 的检测点需要位于工件范围内，S2 和 S3
需要分别放在左、右夹具底座的感应区。

每只传感器都可绑定到不同的 `%IX0` 位，夹具的动作绑定到 `%QX0` 的一个位。
**应用并试跑** 会同步更新示例 ST 中同名 BOOL 变量的 `AT` 声明、重新编译并放件启动。
可以把 `PartPresent` 改为 `%IX0.6`、`ClampClosed` 改为 `%IX0.7`、
`ClampCmd` 改为 `%QX0.6`。点 **信号时序** 查看新地址。把 S1 移出工件范围
再试跑时，画面会保留已放入的工件，ST 则继续等待到位信号。

**保存工程**会一并写入已应用的布局与 I/O 绑定。已有工程会沿用默认的工件和传感器布局。

#### 保存与打开工程

在右上角点 **保存工程**，浏览器会下载一个 `.plcopen.json` 文件，包含当前编辑器里的
ST 源码和已应用的机床配置。下次打开离线 HTML 后，选 **打开工程** 导入文件。工作台
会恢复配置并编译源码，成功后可按 **一键试跑**，或手动放件和启动。每次打开工程都
从第 0 拍开始。若源码有编译错误，可以在原位置查看诊断并继续编辑。

#### 三个对照工程

在页面顶部点 **示例工程**，选择后即可 **一键试跑**。也可用 **打开工程** 导入
`tools/st_workbench/projects/` 下的文件。每份工程都含机床配置和完整 ST。
三个工程使用同一套轮廓和联锁逻辑，两个故障工程各改变一个机床参数。

| 文件 | 配置与观察点 |
| --- | --- |
| `normal-machining.plcopen.json` | 工件宽度 88，夹紧到位用时 35 拍。轮廓、抬升和松开完成后，`CycleDone` 置位。 |
| `clamp-timeout.plcopen.json` | 夹具中心 Y 从 37 移到 74。夹爪与工件错开，`ClampClosed` 保持为 0，夹紧指令置位后 250 拍触发 `101`。点 **定位时序** 看超时沿。 |
| `travel-limit.plcopen.json` | X 行程从 114 缩到 60。工件正常夹紧，PLCopen 拒绝 ST 的 `X=92` 目标，`ErrorID=2`，时序里的 `ContourActive` 变为 0。 |

## 环境要求

- C++17 编译器（GCC 9+、Clang 10+、MSVC 2022+）
- CMake 3.21+
- 一个已安装的 plcopen 包，或本地构建前缀

## 0–10 分钟：理解所有权模型

ST 运行时不会替你隐藏宿主职责：

- `compile()` 属于 load-domain 工作，允许内存分配
- `scan()` 属于 cycle-domain 工作，并遵守 RT 规则
- 调用方拥有传给 `Instance::load()` 的对齐字节缓冲区
- `AXIS_REF` / `GROUP_REF` 对象保留在宿主中，并通过显式方式绑定

这种分离是有意设计的。它让 RT 语义保持直观且可测试。

## 10–20 分钟：构建标准 ST consumer

创建一个目录，并放入下面这个 `CMakeLists.txt`：

```cmake
cmake_minimum_required(VERSION 3.21)
project(plcopen_st_journey LANGUAGES CXX)

find_package(plcopen CONFIG REQUIRED)
add_executable(st_motion st_motion.cpp)
target_compile_features(st_motion PRIVATE cxx_std_17)
target_link_libraries(st_motion PRIVATE plcopen::plcopen)
```

把下面这份宿主程序复制到 `st_motion.cpp`：

```cpp
--8<-- "core/demo/st_motion.cpp"
```

配置、构建并运行它。把 `/opt/plcopen` 替换成你的安装前缀：

```bash
cmake -S . -B build -DCMAKE_PREFIX_PATH=/opt/plcopen
cmake --build build --config Release
./build/st_motion
```

退出码为 `0` 表示：

- ST 源码已成功编译
- 程序已装载到调用方持有的 buffer 中
- `bind_axis("AxisX", &axis)` 成功
- 反复执行 `scan()` + `axis.cycle()` 后，轴到达位置 `1.25`

## 20–25 分钟：读懂关键边界

宿主内嵌的这段 ST 源码使用的是每周期 motion 值：

- `Velocity := 1.0`
- `Acceleration := 2.0`
- `Deceleration := 2.0`
- `Jerk := 10.0`

这些数值会按传给 `Instance::load()` 的 1 kHz task 中的每周期量来解释。如果你的
面向人的配置使用的是 SI 单位，请在宿主里用 `rt::CycleConfig` 先做一次转换，
再据此生成或注入 ST 输入。

## 25–30 分钟：判断 ST 是否是合适界面

在这些情况下选择 ST：

- 机器逻辑需要保持 PLC 形态
- 时序逻辑应该与 IEC 61131-3 功能块放在一起
- 硬件桥接仍然由宿主应用负责

在这些情况下选择直接 C++：

- 你希望所有运动调用点都由原生代码直接控制

你也可以混合使用两者：用 ST 做时序编排，用 C++ 做 adapter。

## 更多细节

- [core/st/README.md](https://github.com/lusipad/plcopen/blob/main/core/st/README.md)
- [ST Language Server 与 VS Code](../guides/st-language-server.md)
- [ST 运行时参考](../references/st-runtime.md)
- [Function-block reference](../references/fb-reference.md)
