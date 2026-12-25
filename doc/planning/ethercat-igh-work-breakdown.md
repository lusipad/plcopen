# EtherCAT 跨平台接入计划 · Windows 与 Linux 共用 SOEM

> 2026-12-25（方向确认于 2026-12-12）· 主仓纯软件前置与 `KB-125` 宿主接缝加固已全量闭合，两份 F1 待审草案（[F1 宿主语义矩阵](../compliance/f1-soem-host-semantics.md)、[F1 许可证与交付组合核对清单](f1-fieldbus-license-checklist.md)）已就绪待维护者拍板，真机待验证。Windows 与 Linux 共用一套应用、驱动映射和测试用例。
> Windows + Visual Studio 是主力开发环境，保留本机直连伺服调试。正式部署平台由实测决定。
> 首选汇川 EtherCAT 伺服，目标控制周期 1 ms（1 kHz）。具体型号、固件及对应 ESI 文件待核。
> 本文给出任务和验收方法。新语义、许可证结论、采购和上机仍需分别确认。

**首期交付**是同一份 C++ 单轴程序分别在 Windows 和 Linux 上构建、离线回放并直连一台 CiA402 伺服。
切换系统时只更换平台配置，保持运动逻辑、驱动参数、故障判定和记录格式一致。
两端分别验证驱动允许的周期与本机实测时序，再决定能否进行周期同步位置模式（CSP）动态试验。

## 1. 先做什么

1. **第 1～7 项纯软件前置与跨平台离线主程序（2026-12-12 ~ 24）**。已复验 F2 基线，完成 [T20 规格和单轴离线对拍](../compliance/t20-single-axis-feedback-semantics.md)，并将单轴协调、逐拍回放比对、静态拓扑七类准入、纯整型纳秒 DC 锁相与周期时序账本、同进程直连/`X5` IPC 双形态桥接及跨平台单轴离线主程序 [`plcopen_core_cia402_single_axis_demo`](../../core/demo/cia402_single_axis_demo.cpp)（[KB-115](../compliance/cia402-axis-coordinator-semantics.md)～[KB-117](../compliance/f3-static-drive-mapping-semantics.md)、[KB-119](../compliance/dc-phase-sync-semantics.md)～[KB-120](../compliance/cia402-fieldbus-bridge-semantics.md)、[KB-122](../compliance/cia402-cross-platform-runner-semantics.md)）全量落入主仓并在 Windows MSVC 与 WSL2 Linux GCC/Clang 四种构建下完成逐字节对拍。
   [汇川 F3 预审](inovance-drive-compatibility.md)保留 SV660N 为候选。产品码存在资料冲突，具体型号、固件、配套 ESI 与采样新鲜度依据待核。
2. **第 4～7 项在两端同步验证**。用现有虚拟从站与 `plcopen_core_cia402_single_axis_demo` 做离线回归，两端共用同一份测试输入和锁定 64 位 FNV-1a 预期摘要（`0x7b48728487f1abff`，含真实 `0x0080` 故障复位 `fault_reset_emitted=1`）。按 §8 在多组仿真工况（`SIM-1`～`SIM-5`、`fake_plant.py --dynamics servo_load` 与 `plcopen_bench_audit`）下筛选算法，无需等待独立工程 `plcopen-fieldbus` 接入 SOEM 或台架到位。
3. **第 8、9 项按平台分别验收**。Windows 本机无需 WSL 或外接控制器即可走直连调试路线。Linux 在原生主机上复验同一台架。两边可以独立排期，尚未实测的一端标为待验证。
4. **第 10 项决定部署平台**。比较两端实测结果。优先复用 SOEM，只有 Linux 端有具体需求时才评估 IgH。

首轮暂缓第二品牌、CSV/CST、通用 ESI/ENI 解析器、图形配置、热插拔、冗余和 Windows 硬实时。单轴通过后再决定是否增加第二轴验证同步。

## 2. 接入边界与前置决策

- **共享主站**。沿用 [ADR-0006](../design/decisions/0006-fieldbus-process-model.md) 的 SOEM 先行顺序。
  [SOEM 上游](https://github.com/OpenEtherCATsociety/SOEM)支持 Windows 和 Linux，两端锁定同一 [SOEM 2.x 版本](https://github.com/OpenEtherCATsociety/SOEM/releases)。
  Windows 评估 [Npcap 的 WinPcap 兼容接口](https://npcap.com/guide/npcap-devguide.html)（仅作开发机本机预装调试依赖，不随下游商用控制器打包再分发），Linux 使用 SOEM 的原生网络支持。
  F1 前核验 [SOEM 双许可](https://github.com/OpenEtherCATsociety/SOEM/blob/master/LICENSE.md)、
  [Npcap 使用及再分发条款](https://npcap.com/guide/npcap-users-guide.html)与实际交付方式。许可未决时继续纯内存工作。
  保留 [X5 IPC](../compliance/executor-ipc-semantics.md) 同机进程选项，主仓不捆绑主站库或网卡驱动。
- **下游闭源集成目标（维护者于 2026-12-12 确认）**。沿用[项目开源定位](long-term-plan.md)，
  plcopen 持续以 Apache-2.0 开源。支持设备商随控制器交付闭源应用，保留自有工艺和业务代码。
  主站可替换，在满足功能与时序要求的方案中优先降低额外授权费用。
  内部调试（同进程直连）与对外闭源交付分别核验：若开源主站许可证不允许同进程闭源链接，直接启用已落地的 [X5 固定 ABI `Servo` IPC](../compliance/executor-ipc-semantics.md)（独立开源总线进程 + 闭源业务宿主进程）作为零额外主站授权费的进程级隔离路径。
  逐项记录主站和网卡驱动的版本、交付方式、源码义务、授权费用及条款出处；第三方条款最终口径仍待维护者核验，不能据此承诺整套方案免费分发。
- **设备与 Windows 动轴护栏**。维护者按 [S1a 规划](master-plan.md) 确认自有、借用、共建或采购方案。
  现有 ¥3,000～5,000 是桌面台预算估算。先拿到候选驱动型号、固件、手册、ESI 和可用主机网卡信息，
  用下表第 2 项查缺，再定设备。确认方案与设备到货分开记录。现场负责人在第 8 项前记录运行条件、各项验收限值及其依据。
  [Windows 的调度特性](https://learn.microsoft.com/en-us/windows-hardware/drivers/kernel/always-preemptible-and-always-interruptible)
  决定了本机通信成功不能证明 1 ms 硬实时。断点和单步调试用于离线回放，真实周期任务运行时用异步记录观察。
  **Windows 本机进入第 9 项动轴前**，必须脱开机械负载、在驱动侧设窄跟随误差窗口（`0x6065`）与转矩限幅，且第 8 项实测周期超期落在驱动 `SYNC0` 容忍范围内；否则 Windows 端显式降频（如 2/4 ms）或仅停留在第 8 项无运动联调，防止桌面调度毛刺在 CSP 模式下引发多拍位置阶跃冲击，1 ms 带载 A/B 对照（§7）归 Linux `PREEMPT_RT` 执行。
- **代码归属**。遵循 [ADR-0004](../design/decisions/0004-servo-adapter-interface.md)
  和 [ADR-0007](../design/decisions/0007-executor-committed-trajectory.md)。规划线程独占轴模型，
  周期线程消费承诺帧，宿主负责主站调用、DC 时钟锁相和反馈传递。复用 [Servo](../../core/adapters/servo.h)
  接口及 CiA402 状态机。[T20](../compliance/t20-single-axis-feedback-semantics.md) 验证过的纯内存、零 OS 依赖单轴协调逻辑已按 [KB-115 协调原语规格](../compliance/cia402-axis-coordinator-semantics.md) 收拢为公开头 [`cia402_axis_coordinator.h`](../../core/adapters/cia402_axis_coordinator.h)（含 16 位状态字掩码与 `0x6061` 模式解码、无溢出计数换算、使能实位对齐与锁存清队列），主仓单测与 `plcopen-fieldbus` 宿主共用该实现。
  平台差异限定在网卡选择与权限、时钟与调度、系统依赖和构建配置。
  驱动映射、单位换算、故障判定不按操作系统分叉。独立工程另测周期预算与分配，日志在非实时侧落盘。
- **支持范围**。首期 SOEM 验收采用 Windows x64 和 Linux x86_64。
  [macOS 的 Python wheel](../../.github/workflows/wheels.yml) 与 [Linux ARM64 交叉编译](../../.github/workflows/linux-ci.yml) 保持原覆盖范围，EtherCAT 直连能力需另行实测。

## 3. 任务与验收

F2 的进程内夹具、F3 的选型调查可以前置，真栈工作仍按
[路线图](../../ROADMAP.md)的 F1 → F2 → F3 推进。每个新行为先写矩阵并记录维护者批准，再写失败测试和实现。

| 序号 | 交付物 | 依赖 | 完成判据与验证入口 |
|---|---|---|---|
| 1 | F2 虚拟从站基线 | 无 | 用 §4 在干净构建中复验三个目标，记录源码版本和未提交差异。核对状态转换、故障复位边沿、正负位置及极值的字节序。保留固定双 6 字节 PDO 作为测试样例。 |
| 2 | F3 汇川首款驱动选型表 | 无 | 按具体型号、固件对应的手册和 ESI 核对 CSP 与 1 ms 同步周期支持，逐项标明出处、支持、缺失或待核。至少覆盖厂商/产品/修订号、PDO 位宽与方向、模式请求及显示、计数比例与零偏、采样计数或更新标志、DC 周期、回零锁存、通信中断反应。缺失必需项时列出换型理由。 |
| 3 | T20 故障与反馈语义 | 无 | 为 §5 每个场景列输入、有效期、容忍拍数、当前状态、当拍输出、队列处置、故障锁存与复位条件。数值阈值写明来源。维护者批准记录是行为实现的入口。 |
| 4 | 单轴指令与反馈对拍 | 1 通过、3 获批 | 在纯内存夹具中走通指令、位置计数、延迟反馈与轴状态。测试符号、零偏、舍入、溢出拒绝、缺失测量字段及故障恢复。故意延迟一拍的反例必须能测出非零误差。 |
| 5 | F1 跨平台主站接入 | 2、§2 主站核验与台架决策完成 | 纯整型纳秒 DC `SYNC0` 相位漂移 PI 锁相器与 §6 周期时序/WKC/饥饿监控原语已按 [DC 锁相规格](../compliance/dc-phase-sync-semantics.md)（`KB-119`）落入 [`cia402_dc_sync.h`](../../core/adapters/cia402_dc_sync.h)；主仓宿主接缝与真机防坑加固（[KB-125](../compliance/known-boundaries.md)：伴生 32 B 无锁控制通道 `Cia402IpcControlChannel`、RxPDO 默认字节与 `0x603F` 故障码、`Cia402BridgeStepResult` 直出遥测、`rt/ipc_channel.h` `has_writer/has_reader`、`core/CMakeLists.txt` `$<COMPILE_LANGUAGE:CXX>` 守卫与 `PLCOPEN_SMOKE_REQUIRE_CIA402_BRIDGE` 硬门）及两份待审草案（[F1 宿主语义矩阵](../compliance/f1-soem-host-semantics.md)、[F1 许可证与交付组合核对清单](f1-fieldbus-license-checklist.md)）已就绪。待维护者审批草案与完成 §2 许可/仓库前置后，在独立工程使用同一 CMake 目标于 Windows/MSVC 和 Linux/GCC、Clang 构建并链接 SOEM 调试程序，同时支持同进程直连与 `X5` IPC + 伴生控制通道接入边界。记录两仓提交、运行库及构建参数；缺库、权限不足或网卡不可用时给出可定位诊断。主仓离线测试仍无需主站和驱动。 |
| 6 | F2 双平台离线联调 | 4、5 | 纯内存逐拍记录、小端编解码、首失配定位器（[KB-116](../compliance/f2-pdo-replay-comparator-semantics.md)，[`cia402_pdo_replay.h`](../../core/adapters/cia402_pdo_replay.h)）、同进程直连 / `X5` IPC 双形态可替换主站过程数据边界桥接器（[KB-120](../compliance/cia402-fieldbus-bridge-semantics.md) / [KB-125](../compliance/known-boundaries.md)，[`cia402_fieldbus_bridge.h`](../../core/adapters/cia402_fieldbus_bridge.h)）及跨平台单轴离线主程序 [`plcopen_core_cia402_single_axis_demo`](../../core/demo/cia402_single_axis_demo.cpp)（[KB-122](../compliance/cia402-cross-platform-runner-semantics.md)）已在 Windows MSVC 与 Linux GCC/Clang 四构建下完成逐字节对拍（直连与 `X5` IPC 64 拍 `TxPDO`/`RxPDO` 100% 相等，含真实 `0x0080` 故障复位 `fault_reset_emitted=1`，锁定 FNV-1a `0x7b48728487f1abff`，`--dump-bench-csv` 直通 `plcopen_bench_audit`）。F1 就绪后仅替换过程数据回调即可在双平台回放同一组轨迹与故障序列并定位首个分叉拍与字段。 |
| 7 | F3 首驱动静态映射 | 2、6 | 纯内存版本化拓扑自检、七类失配准入拒绝与门控 PDO 编解码器已按 [F3 静态映射与准入规格](../compliance/f3-static-drive-mapping-semantics.md)（`KB-117`；`KB-125` 补齐 `{use_rx_default_bytes, rx_default_bytes}` 与可选 `0x603F` 故障码解包）落入 [`cia402_static_mapping.h`](../../core/adapters/cia402_static_mapping.h)，并用 F2 `6/6` 字节与 SV660N 手册 `0x1702/1B02`（`19/25` 字节）双样例独立核对布局与 `0x6061` 模式显示（零内置未核默认产品码）。待具体订货号、固件与官方 ESI 核定后锁定实机生产配置。 |
| 8 | 双平台直连无运动验收 | 7、设备与现场验证条件就绪 | 每次只接一个主站，显式指定专用网卡，核实设备身份、实际 PDO/SDO 回读、模式显示、通信工作计数器（WKC）、反馈更新和分布式时钟（DC）锁相收敛（唤醒相位相对 `SYNC0` 无单向累计漂移）。分平台记录系统版本、网卡与驱动、实测周期、超期及同步偏差。任一必需项不符时该平台停在本阶段。 |
| 9 | 单轴调试与设备效果报告 | 该平台第 8 项通过、现场负责人确认试验条件与限值（Windows 另满足 §2 空载与超期护栏） | 离线可信度审计与同设备 A/B 重复运行复算工具 [`plcopen_bench_audit`](../../tools/twin/README.md) 已按 [台架审计规格](../compliance/bench-audit-vms-plant-semantics.md)（`KB-121`；`KB-125` 补齐 `!row.valid` 漂移过滤防 SOEM 丢帧污染大纪元）就绪。台架实测时按 §5 核对跟随误差、硬件锁存、上层断流与通信异常；按 §7 在同一台设备上对照基准和候选算法，用 `plcopen_bench_audit --compare` 统一复算两端记录（周期或负载不同时自动单列 `condition_mismatch`，未能独立观测的项目列为 `pending_verification`）。 |
| 10 | 部署选型与独立验收 | 8、9 的记录或明确的时序阻塞证据 | 按 §2 核实闭源应用交付条件（同进程直连 vs X5 IPC 进程隔离），比较授权费用、目标周期、超期和维护成本。若同进程组合无法保留设备商自有业务源码，切换 X5 IPC 隔离形态、评估商业授权或替换相关组件。按 §6 在目标环境复验短测，达标后安排长稳。平台或主站变更后重跑对应的构建、离线和台架验证。 |

## 4. 跨平台开发与验证入口

在仓库根目录执行。[F2 测试](../../core/test/cia402_pdo_tests.cpp)使用[虚拟从站](../../core/test/virtual_cia402_slave.h)，
与适配器、反馈防护测试一起在 [CMake](../../core/CMakeLists.txt) 中登记。
前三项验证适配器、虚拟 PDO 和反馈防护。第四～十一项 [T20 单轴对拍](../../core/test/cia402_feedback_tests.cpp)、
[KB-115 协调原语测试](../../core/test/cia402_coordinator_tests.cpp)、[KB-116 逐拍回放比对测试](../../core/test/cia402_pdo_replay_tests.cpp)、[KB-117 静态映射准入测试](../../core/test/cia402_static_mapping_tests.cpp)、[KB-119 DC 锁相与时序账本测试](../../core/test/cia402_dc_sync_tests.cpp)、[KB-120 双形态主站边界桥接测试](../../core/test/cia402_fieldbus_bridge_tests.cpp)、[KB-122 跨平台单轴回放与导出测试](../../core/test/cia402_cross_platform_replay_tests.cpp) 与[跨平台单轴离线主程序](../../core/demo/cia402_single_axis_demo.cpp)（`plcopen_core_cia402_single_axis_demo_smoke`）验证 16 位状态字掩码、`0x6061` 模式确认超时、计数换算、反馈准入、故障锁存、小端字节向量、首失配定位、七类静态拓扑准入拒绝、整型纳秒 DC 频偏锁相收敛、直连/X5 IPC 双形态逐拍对拍与探针锁存核对以及跨系统 64 拍全生命周期 FNV-1a 摘要与审计 CSV 导出。

### Windows · PowerShell / Visual Studio

```powershell
cmake -S . -B build-igh-plan -DPLCOPEN_BUILD_DEMOS=ON -DBUILD_TESTING=ON
if ($LASTEXITCODE) { throw "配置失败" }
foreach ($config in 'Debug', 'Release') {
    cmake --build build-igh-plan --config $config --parallel 1 --target plcopen_core_adapters_tests plcopen_core_cia402_pdo_tests plcopen_core_feedback_guard_tests plcopen_core_cia402_feedback_tests plcopen_core_cia402_coordinator_tests plcopen_core_cia402_pdo_replay_tests plcopen_core_cia402_static_mapping_tests plcopen_core_cia402_dc_sync_tests plcopen_core_cia402_fieldbus_bridge_tests plcopen_core_cia402_cross_platform_replay_tests plcopen_core_cia402_single_axis_demo
    if ($LASTEXITCODE) { throw "$config 构建失败" }
    ctest --test-dir build-igh-plan -C $config -R '^(plcopen_core_(adapters|cia402_pdo|feedback_guard|cia402_feedback|cia402_coordinator|cia402_pdo_replay|cia402_static_mapping|cia402_dc_sync|cia402_fieldbus_bridge|cia402_cross_platform_replay)_tests|plcopen_core_cia402_single_axis_demo_smoke)$' --no-tests=error --output-on-failure
    if ($LASTEXITCODE) { throw "$config 测试失败" }
}
```

在 Visual Studio 打开生成的 `build-igh-plan/plcopen.slnx`，选 Debug x64，将 `plcopen_core_cia402_single_axis_demo` 或 `plcopen_core_cia402_pdo_tests` 设为启动项目。

### Linux · Bash / GCC

```bash
set -eu
cmake -S . -B build-ethercat-linux -DCMAKE_BUILD_TYPE=Release -DPLCOPEN_BUILD_DEMOS=ON -DBUILD_TESTING=ON
cmake --build build-ethercat-linux --parallel 3 --target plcopen_core_adapters_tests plcopen_core_cia402_pdo_tests plcopen_core_feedback_guard_tests plcopen_core_cia402_feedback_tests plcopen_core_cia402_coordinator_tests plcopen_core_cia402_pdo_replay_tests plcopen_core_cia402_static_mapping_tests plcopen_core_cia402_dc_sync_tests plcopen_core_cia402_fieldbus_bridge_tests plcopen_core_cia402_cross_platform_replay_tests plcopen_core_cia402_single_axis_demo
ctest --test-dir build-ethercat-linux -R '^(plcopen_core_(adapters|cia402_pdo|feedback_guard|cia402_feedback|cia402_coordinator|cia402_pdo_replay|cia402_static_mapping|cia402_dc_sync|cia402_fieldbus_bridge|cia402_cross_platform_replay)_tests|plcopen_core_cia402_single_axis_demo_smoke)$' --no-tests=error --output-on-failure
```

Clang 复验时将上述三条命令的构建目录均换为 `build-ethercat-clang`，配置时指定本机编译器，例如 `-DCMAKE_CXX_COMPILER=/usr/bin/clang++-18`。

### 验证边界

- **本地基线（2026-12-24 更新）**。在 2026-12-12 `b97e789a` 四构建四项基线之上，Windows/MSVC Debug 与 Release、WSL2 Ubuntu 24.04 下 GCC 13.3.0 与 Clang 18.1.3 Release 四种构建已全部通过上述 11 项核心测试目标（加 `plcopen_core_ipc_transport_tests`、`plcopen_core_a2_alloc_guard` 与 `tools/twin` 6 项测试合计 19 项定向套件）、`clang-tidy-18` 静态检查与已安装 `find_package(plcopen)` 消费者冒烟；四端导出的 `plcopen_core_cia402_single_axis_demo --dump-pdo-csv`（含真实 `0x0080` 故障复位 `fault_reset_emitted=1`，新锁定 FNV-1a `0x7b48728487f1abff`）及 `--dump-bench-csv` 经 `diff -u` 复验逐字节零差异。尚未验证 SOEM 链接构建、真实网卡主站跨平台逐拍比对和真机通信。
- **默认测试**限于确定、有界的进程内测试。涉及周期路径的实现还需通过零分配检查、RT 扫描和黄金回放，未声明变更零差异。
- **显式集成**。网卡枚举、驱动访问、外部进程及真机联调均须单独启用，不进入默认 CTest 或普通 CI。未指定专用网卡时不访问总线。
- **正式部署**。若选择 [S1a](../compliance/commercial-gate-evidence.md) 路线，在 x86 Linux PREEMPT_RT 上先评估复用 SOEM，再按需对照 [IgH](https://etherlab.org/en_GB/ethercat)。进入 S1 前核对 `main` 分支保护与必需检查。
  [FakeEtherCAT](https://docs.etherlab.org/ethercat/1.6/doxygen/libfakeethercat.html) 仅用于 IgH 候选的显式集成。Windows 联调结果与 Linux 实时报告分开存档。

## 5. 怎么判定结果

**数据是否可信。** 将指令编号、采样序号或可核验的更新标志、主机单调时间、DC 时间、
实际发送的目标计数、原始编码器计数、状态字、WKC 与有效性一起记录。对齐规则和单位换算在采集前固定。
[部分轴运动路径](../../core/axis/state.h#L3545)会用指令位置回填快照。用同一时间基准下的已发目标与原始读数计算误差，
报告峰值、均方根和缺样数。用每拍增加固定非零计数、反馈落后一拍的输入，核对首拍后各拍的绝对误差恰为一个步长。

**首次使能与重连。** T20 矩阵应覆盖非零初始位置、断线期间位置变化、驱动拒绝使能和模式确认超时。
分别记录软件使能请求、驱动状态字与实际模式，核对首拍目标与已确认位置的差值。验证恢复时旧队列不会自动续发。

**故障是否可辨。** 区分静止轴同值新帧、重复旧帧、乱序、超时、WKC 不符、从站丢失、
驱动故障或失电、规划环饥饿和恢复。分开判断报文到达与编码器采样更新。
缺少驱动侧计数、更新标志或独立测量依据时，将样本新鲜度标为未知，不能仅凭 WKC 正常或指令编号递增判定。
[FeedbackGuard](../../core/adapters/feedback_guard.h) 负责数值与包络检查，传输有效性由宿主判定。
检查 `last_outcome()`，覆盖返回 `ok` 但结果为 `rejected_held` 的情形，验证被拒帧不覆写位置或 I/O。通信正常时的受控停与失联后的驱动实际反应分开验收。
失联窗口用独立观测核对位移与停稳时间，遵循[现场安全边界](../compliance/sto-ss1-integration-boundary.md)。

**回零是否可复核。** 对同一事件分别保存驱动锁存计数、软件捕获值和时间差，按预先约定的容差判定。
[KB-022](../compliance/known-boundaries.md) 的软件捕获不能证明硬件锁存。如需让 FB 直接消费锁存值，单独送批。

## 6. 性能目标与验收

**1 ms（1 kHz）是目标周期**。以下各项均待真机实测。按[长期规划 §1.2、§6.1](long-term-plan.md)
与[商用证据总账](../compliance/commercial-gate-evidence.md)分阶段记录。

| 阶段 | 目标与负载 | 验收证据 |
|---|---|---|
| Windows / Linux 直连调试 | 汇川单轴 CSP，目标 1 ms | 分平台记录请求周期、实际周期分布、最坏值、漏拍、超期、WKC 异常及 DC 偏差。若需降频，另列实际周期和原因，1 ms 目标保留为未达标或未验证 |
| S1a 桌面基线 | x86 Linux PREEMPT_RT，1～2 轴，1 ms 连续 72 小时 | 应有 259,200,000 拍。核对实际时长、有效拍数和缺样原因，报告周期抖动 p99.999、最大值及设备跟随误差。按试验前确定的限值判定 |
| S1b 满配门槛 | x86 Linux PREEMPT_RT，8 协调轴 + 32 单轴，1 ms 连续 72 小时 | **周期抖动 p99.999 < 50 µs**，运动周期路径零堆分配、零阻塞锁。仅满配实测可核销此项 |

复用 [RT 报告模板](r1-rt-report-template.md)的环境字段。在实轴收发循环分别记录唤醒延迟、
相邻周期起点间隔相对 1 ms 的偏差、总线 I/O 耗时和周期完成超期。另记规划线程供帧不足次数。
总线 I/O（帧收发与 PDO 映射）的 **100 µs** 是预算估算。现有 [jitter harness](../../core/bench/jitter_harness.cpp)
只用于软件负载对照。实时调度或锁页未生效、缺样无法解释、限值未事先确定时，实时验收不判通过。

## 7. 算法在设备上是否有效

首轮以汇川单轴带载定位为例。按 [ADR-0004](../design/decisions/0004-servo-adapter-interface.md)，
plcopen 规划指令，伺服驱动器执行位置环和速度环。先验证指令全程满足约束，再用实测反馈评估设备表现。
1 ms 是目标更新周期。计算耗时、指令持续时间、设备完成任务的时间分别报告。

| 任务 | 主指标 | 同时检查 |
|---|---|---|
| 单轴定位、反向微调 | 从宿主接受任务到实测位置进入容差带并连续保持满确认窗口的总时间，出带重新计窗 | 到位超时、过冲、跟随误差、停后残振及重复定位偏差 |
| 连续过弯（多轴阶段） | 满足轮廓公差时整条路径的实际通过时间 | 最大轮廓误差、过弯速度波动及各轴跟随误差。非零末速的中间段不作停稳判定 |

1. **建立设备基线**。记录驱动型号、固件、电机、传动机构、负载、伺服增益与滤波配置。
   按工艺要求预先确定容差、确认窗口、时限和有意义的最小改善量。用原始记录估计重复波动和测量分辨率。
2. **定位误差来源**。对齐任务目标、实际下发指令、驱动反馈与可用的负载端测量。保留原始延迟与缺样。
   只有电机编码器时，结论限于电机侧。工作台定位精度、反向间隙或末端残振需相应的负载端测量。
3. **按设备优化**。根据实测滞后、过冲或残振，分别评估轨迹限值、加加速度或输入整形，计入整形延迟。
   在同一平台固定负载、伺服参数和任务条件，
   交替重复运行基准 A 与候选 B。若同时改动驱动整定，只报告整套配置的效果。
4. **独立复验**。留出未参与调参的行程、方向和负载组合，冻结参数后复测。记录逐对差值、中位数、最坏值和全部越限。
   仅在满足工艺约束、改善超过预设门槛且能与测量波动区分时，才把收益归到已覆盖的工况。反馈缺失时保留为待验证。

## 8. 以仿真为主时，怎样减少真机试验

**SIM-1 已实现（KB-110，2026-12-12）**。[单轴离线对照](../../tools/twin/README.md)使用
现有 OTG 和 ZVD 整形器，在 45 组合成工况下比较停稳与过冲。独立运行，不要求 VMS、MuJoCo 或 EtherCAT。

**[SIM-2 柔性负载](../compliance/sim2-mechanical-load-semantics.md)首批已实现（KB-112）**。
用 `plcopen_servo_compare --load` 分别报告模拟电机和负载的停稳时间与过冲。
模型只考虑电机向负载的单向驱动，保留后向欧拉的数值耗散对照。参数未经实机标定。

**[SIM-3 反馈链](../compliance/sim3-feedback-semantics.md)首批已实现（KB-113）**。
用 `plcopen_servo_compare --feedback` 比较模型停稳时间与主机观测确认时间。固定工况含整拍到达抖动、
延迟、丢帧、乱序及负载编码器量化，未扰动指令链。

**[SIM-4 通用工况扫描](../compliance/sim4-parameter-sweep-semantics.md)首批已实现（KB-114）**。
用 `plcopen_servo_compare --sweep` 在 486 组电机模态失配、负载惯量/间隙漂移与固定种子三档反馈扰动下统计 A/B 排名稳定性、反转边界和未确认计数。

**[SIM-5 离线参数辨识与留出集复验](../compliance/sim5-parameter-identification-semantics.md)管线已实现（KB-118）**。
用 `plcopen_servo_compare --identify` 按完整行程隔离标定集与独立留出集，拟合整拍延迟、固有频率与阻尼比并在留出集复验三项指标偏差及 `out_of_tolerance` 降级门。
2026-12-20 补齐[起段覆盖检查（KB-124）](../compliance/sim5-motion-coverage-semantics.md)与[台架数据接入说明](../../tools/twin/README.md#sim-6-接入前的离线核验)。
下一步 `SIM-6` 需要 `S1a` 的实测记录和驱动配置。先审计原始逐拍日志，再按预先划分的完整行程准备 1 ms 行程表。默认 CLI 只验证合成数据。

日常用同一份运动程序和 1 ms 虚拟时钟逐拍推进，比较 §7 的任务指标。模型参数标明来自假设、手册还是实测。
每轮保存输入、程序版本、模型版本、参数、扰动种子和最差工况。仿真可加速运行，墙钟耗时不能作为 §6 的实时证据。

| 阶段 | 做法 | 结果能支持的判断 |
|---|---|---|
| 无真机 | 用 [虚拟 CiA402](../../core/adapters/README.md) 验证协议和故障。单轴复用 [VMS 锁步协议](../compliance/vms-plant-bridge-semantics.md)，用独立模型（[`fake_plant.py --dynamics servo_load`](../../tools/vms/fake_plant.py)，[KB-121](../compliance/bench-audit-vms-plant-semantics.md)）模拟指令延迟、伺服响应、负载振动和反馈量化。多关节任务再用 [MuJoCo 孪生](t2-mujoco-rerun-plan.md) | 筛出违反约束或对参数敏感的方案，记录在哪些工况下 A、B 排名反转。默认[一阶跟随模型](../../tools/vms/fake_plant.py)保留作对照 |
| 少量真机记录 | 保存带时间戳的已发指令、反馈、负载和驱动配置。按完整行程划分标定集和独立验证集，用前者拟合延迟、响应和阻尼，冻结模型后用后者复验 | 比较预测与实测的跟随误差、过冲、停稳时间。超出预定误差范围时缩小适用范围或重新标定，再用新留出数据复验 |
| 日常迭代 | 重放历史指令检查模型预测。评估新算法时，在同一组模型上分别运行 A、B，让模型按各自新指令生成反馈。扫过参数不确定范围和通信扰动 | 汇总逐对差值、超限次数和最坏表现。若收益与预测误差同量级、排序不稳或工况超出标定范围，结论保留为待验证 |
| 台架复核 | 优先复测最有希望的候选、预测差异最大的工况及排名反转点。设备或整定变化后复核模型 | 只对实测覆盖的硬件和负载报告设备收益。故障物理反应及 72 小时实时验收仍由真实台架完成 |

历史反馈只能说明原指令产生了什么结果。没有负载端测量时，电机侧模型的吻合程度不能证明末端精度。
默认测试只用进程内、确定且有界的样例。涉及外部进程的 VMS 联调和可选孪生依赖走显式集成验证。
