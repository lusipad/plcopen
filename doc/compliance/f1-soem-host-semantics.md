# F1 跨平台 SOEM 主站宿主与独立仓 `plcopen-fieldbus` 接入语义矩阵

> 状态：**草案，待维护者批准（F1 跨平台 SOEM 主站宿主与独立仓 plcopen-fieldbus 接入规格）**。
> 锁定主仓基线提交：`734a7d84865979ccb36ac3e6f497064012b456a8`（2026-12-24；2026-12-25 同步引用主仓已落地的 `KB-125` 宿主接缝加固）。
> 接续 [ADR-0004 Servo 适配器接口](../design/decisions/0004-servo-adapter-interface.md)、[ADR-0006 进程模型与许可证边界](../design/decisions/0006-fieldbus-process-model.md)、[ADR-0007 承诺轨迹形态](../design/decisions/0007-executor-committed-trajectory.md)、[X5 Executor IPC 合同](executor-ipc-semantics.md)、[单轴 CiA402 协调原语](cia402-axis-coordinator-semantics.md)（`KB-115`）、[F2 逐拍回放比较器](f2-pdo-replay-comparator-semantics.md)（`KB-116`）、[F3 静态拓扑准入器](f3-static-drive-mapping-semantics.md)（`KB-117`）、[DC 相位锁相与时序账本](dc-phase-sync-semantics.md)（`KB-119`）、[双形态主站边界桥接](cia402-fieldbus-bridge-semantics.md)（`KB-120` / `KB-125`）、[台架可信度审计](bench-audit-vms-plant-semantics.md)（`KB-121` / `KB-125`）与[跨平台单轴离线主程序](cia402-cross-platform-runner-semantics.md)（`KB-122`），对应 [EtherCAT 跨平台接入计划 §2、§3 第 5·6·8 项与 §6](../planning/ethercat-igh-work-breakdown.md)。
> 目标是定义独立仓 `plcopen-fieldbus` 消费本仓已安装头文件、接入 SOEM 2.x 跨平台主站（Windows x64 与 Linux x86_64）并落盘第 8 项双平台无运动验收产物的规范性行为边界。**本规格获维护者批准前，不登记 F1 独立仓实施 KB 编号、不写独立仓 F1/SOEM 代码。**

## 1. 定位与不变量

| 边界 | 不变量 |
|---|---|
| 主仓永久零 GPL 与独立仓消费 | 主仓 `plcopen`（Apache-2.0）永久零 GPL/SOEM/Npcap 依赖、头文件与源码；独立仓 `plcopen-fieldbus` 仅通过已安装包的 `find_package(plcopen REQUIRED CONFIG)` 链接 `plcopen::plcopen` 消费本仓公开头文件（`adapters/{cia402_axis_coordinator,cia402_pdo_replay,cia402_static_mapping,cia402_dc_sync,cia402_fieldbus_bridge,ipc_transport}.h` 等），禁止复制或分叉本仓逻辑 |
| 双平台同源单轴宿主 | Windows x64（MSVC + SOEM 2.x + 预装 Npcap 的 WinPcap 兼容开发接口，仅作开发机本机直连调试、不随下游商用控制器打包再分发）与 Linux x86_64（GCC/Clang + SOEM 2.x 原生 raw socket）共用同一套 C++ 单轴应用、驱动静态映射、故障判定与 `KB-121` 日志格式；平台差异严格限定在网卡选择与权限、时钟与调度、系统依赖与构建配置 |
| 离线默认与测试安全红线 | 遵守 [AGENTS.md](../../AGENTS.md) 测试安全红线：严禁在未显式指定 `--iface <nic>` 时扫描、打开或访问任何网卡或现场总线；默认单元测试必须在进程内纯内存离线确定运行，涉及真实网卡、SOEM 套接字、OS 命名共享内存多进程或硬件驱动的验证全部归入显式 opt-in 集成测试，不进入默认 CTest 或普通 CI |
| 主仓既有合同与 ABI 零变更 | 不改动本仓 `core/` 任何公开头文件签名与 ABI；不改动 `X5` `ServoIpcRegion<8>`（`9344` 字节）与 `TransportHeader`（`128` 字节、`TransportMagic = 0x49355850U`、`TransportAbiVersion = 1`）共享内存布局；不改动 [KB-022](known-boundaries.md) `MC_TouchProbe` 软件捕获语义；18 份黄金回放夹具逐字节不变 |
| 许可与安全边界诚实声明 | 独立仓自研源码 Apache-2.0，SOEM 2.x 绝不 vendor；组合二进制的 GPL 义务与 Npcap 使用/再分发条款最终口径属维护者人专属核验（见 [ADR-0006](../design/decisions/0006-fieldbus-process-model.md)），核清前不得对外宣称免费商用分发；普通 CiA 402 控制字（`0x0000`/`0x0002`）与 `ErrorStop` 绝不替代硬件 STO/SS1（见 [STO/SS1 集成安全边界](sto-ss1-integration-boundary.md)） |

## 2. 决策点（D1～D6）

| 编号 | 决策点与行为提案 | 理由 |
|---|---|---|
| **D1** | **独立仓消费与双形态构建矩阵**：`plcopen-fieldbus` 通过 `find_package(plcopen REQUIRED CONFIG)` 消费 `plcopen::plcopen`（兼容含 `KB-125` 的主仓安装面），以同一份 CMake 工程和适配器代码同时支持两种运行形态：① **同进程直连（`--transport direct`）**：单可执行体 `plcopen_fieldbus_host`（直接经 [`Cia402FieldbusBridge::step_direct`](../../core/adapters/cia402_fieldbus_bridge.h) 绑定 SOEM 过程数据回调）；② **`X5` 共享内存跨进程（`--transport ipc`）**：独立总线进程 `plcopen_fieldbus_busd`（链接 SOEM 2.x，调用 `claim_ipc_bus_owners`、`bus_publish_feedback_to_ipc`、伴生重载 `bus_consume_setpoint_from_ipc(region, control_channel, ...)`）与独立执行器进程 `plcopen_fieldbus_exec`（**零 SOEM/Npcap/GPL 链接**，仅链接 `plcopen::plcopen`，调用 `claim_ipc_executor_owners`、伴生重载 `executor_step_via_ipc(region, control_channel, ...)`），经 `ServoIpcRegion<8>` 与 `KB-125` 伴生 32 字节定长无锁控制通道 `Cia402IpcControlChannel`（基于 `rt::IpcDoubleBuffer<Cia402IpcControlFrame>`）传递 `Cia402BridgeRequest`、`probe_function_60b8`、`has_target` 与 `motion_due`——既不借用 `ServoSetpoints` 力矩字段，又保持 `X5` `ServoIpcRegion<8>`（`9344` 字节）与 `TransportHeader`（`128` 字节）ABI 逐字节不变，并结合 `rt/ipc_channel.h` 的 `has_writer()`/`has_reader()` 核验两进程附着就绪后由附着方触发 `priming -> running`，同时由宿主收窄 OS 共享内存访问权限（继承句柄/文件描述符或受限 ACL，不照搬 X5 harness 的可预测全局名与固定 token）。SOEM 2.x 绝不 vendor，仅通过系统包（`find_package`/pkg-config）或受控 CMake `FetchContent` 锁定精确 release tag 与源码哈希获取；构建期固化并在输出/指纹中记录 `plcopen_commit`、`fieldbus_commit`、SOEM 版本/tag、编译器、构建类型及 Windows Npcap/Linux 运行库指纹 | 兑现 [ADR-0006](../design/decisions/0006-fieldbus-process-model.md) 与接入计划 §2/§3 第 5 项：直连形态满足低延迟内部调试，`X5` IPC + 伴生 `Cia402IpcControlChannel` 提供零 GPL 符号污染且不改 `X5` ABI 的双进程完整控制闭环，两端共用同一套核心桥接器且全链路可追溯 |
| **D2** | **CLI 合同与失败诊断退出码**：统一可执行体参数面：`--mode {offline-selfcheck, bus-noop, bus-csp}`（默认 `offline-selfcheck`，绝不接触网卡）、`--transport {direct, ipc}`（默认 `direct`；`ipc` 另配 `--shm-channel <id>` 与角色参数）、`--iface <nic>`（仅 `bus-noop`/`bus-csp` 必需）、`--profile <json/static-id>`（静态拓扑配置文件路径或已注册离线夹具 ID）、`--period-ns <ns>`（整型纳秒，默认 `1000000`，范围 `[100000, 100000000]`）、`--cycles <N>`（正整数运行拍数上限）、`--dump-pdo-csv <path\|->`、`--dump-bench-csv <path\|->`（另设 D4 动轴护栏与 Linux RT 参数）。所有失败均向 `stderr` 输出单一结构化诊断行 `F1_HOST_ERR code=<code> category=<cat> detail=<msg> ...` 并返回确定非零退出码（见下表 D2 退出码矩阵），区分 CLI/缺 `--iface`（`2`）、缺库（`3`）、缺权限（`4`）、网卡不可用（`5`）、零从站（`6`）、SDO/静态准入失败（`7`）、IPC 故障（`8`）与运行期自检/门控失败（`1`） | 兑现接入计划第 5 项“缺库、权限不足或网卡不可用时给出可定位诊断”，让离线自动化负例测试与现场排障可直接按退出码和结构化字段精准分流 |
| **D3** | **SDO 回读 → `Cia402StaticPdoMapper::admit()` 静态准入**：真机启动处于 EtherCAT `PRE-OP` 阶段（**严格在迁移进入 `OP` 及发送任何使能控制字之前**），宿主对目标单轴从站通过 SOEM SDO 读接口逐项回读：`0x1018:01/02/03`（厂商/产品/修订号，另读 `0x1009`/`0x100A` 写入审计指纹）、`0x1C12`/`0x1C13` 分配索引及其指向的 Rx/Tx PDO 映射条目表、`0x1C32:02` 与 `0x1C33:02`（同步周期，须均等于 `expected_dc_cycle_ns` 且确认从站 DC `SYNC0` 已配置）、`0x607E:00`（位置极性）、`0x6091:01/02`（电子齿轮分子/分母）及参考单圈计数、`0x6060:00`（仅作辅助记录）与 `0x6061:00`（真实模式显示，置 `mode_display_valid = true`）。回读填入 [`Cia402SlaveReadback`](../../core/adapters/cia402_static_mapping.h) 后调用 `Cia402StaticPdoMapper::admit(profile, readback)`。生产代码与默认 profile 表**零内置未核汇川产品码**（`0x000C0108`/`0x000C010D` 仅属测试夹具，见 [汇川选型预审](../planning/inovance-drive-compatibility.md)）。任一必需 SDO 回读超时/Abort 或命中七类 `Cia402MappingFault` 任一失配时，立即终止并**拒入 `OP`**，返回退出码 `7` 并在 `stderr` 报告精确 `last_fault()` 与 `fault_entry_index()` | 复用主仓已验收 `KB-117` 静态门控，杜绝未核产品码、PDO 偏移错位、齿轮极性反转或以 `0x6060` 冒充 `0x6061` 导致真机飞车 |
| **D4** | **周期调度、SOEM 回调细则、DC `SYNC0` 锁相与 Windows 动轴护栏**：实时周期循环启动前一次性预分配全部工作区与定长无锁日志 SPSC 队列；对映射了 `0x607F`/`0x6072` 等非关键限值槽位的驱动配置（如 SV660N `0x1702`）启用 `KB-125` 的 `Cia402StaticDriveProfile::{use_rx_default_bytes, rx_default_bytes}` 防止 `pack_rx` 写零，并由 `Cia402StaticPdoMapper` 解包可选 `0x603F:00` 故障码。SOEM 过程数据回调 `Cia402ProcessExchangeFn` 须满足四项细则：① 循环启动前先以已准入 `mapper.pack_rx(Cia402CwDisableVoltage, initial_actual_counts, ...)` 预填 SOEM `slave.outputs`，第 `k = 0` 拍回调收到 `rx_bytes == nullptr` 时保留预填 `IOmap` 不覆写并照常执行 `ecx_send_processdata` + `ecx_receive_processdata`；② SOEM `ecx_receive_processdata` 返回负值（如 `EC_NOFRAME = -1`）时必须将 `wkc_out` 钳位为 `0U` 并返回非 `ok` 错误码，严禁强转 `uint16_t`；③ 基于实测编码器增量/速度维护 `Cia402ExchangeMeta::stationary`；④ 停机（`disable`/`quick_stop`）或故障锁存后，必须额外执行尾拍或显式读取 `pending_rx_bytes()`/`pending_rx_length()` 将最后一帧安全控制字 flush 上总线。进入周期后**仅调用**平台绝对截止期睡眠（Linux `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME)`；Windows 高精度可等待定时器 `CREATE_WAITABLE_TIMER_HIGH_RESOLUTION`）、SOEM `Cia402ProcessExchangeFn`、已准入 `Cia402StaticPdoMapper`、`DcPhaseServo::step`（纯整型纳秒 `next_period_ns` 调节下一拍截止期，消除晶振频偏累计漂移）、`FieldbusCycleMonitor::record`、`Cia402FieldbusBridge` 及无锁日志入队，非 RT 专用线程异步写盘（周期线程零堆分配、零锁、零异常、零文件 I/O、零浮点时间累加）。Linux 支持 1 ms 目标及 `mlockall` + `SCHED_FIFO` + 可选核绑定（请求 RT 策略但权限不足时默认 fail-closed 返回退出码 `4`，仅显式 `--allow-non-rt-debug` 允许非实时调试并标 `rt_policy_active=0`）。**Windows 本机进入 `--mode bus-csp` 动轴前强制双护栏**：① 必须显式传入 `--confirm-no-load`（确认机械负载已脱开且驱动侧已设窄跟随误差 `0x6065` 与转矩限幅）；② 必须通过同机同周期第 8 项 `bus-noop` 证据校验（`--timing-gate-evidence <csv>` 或前置无运动预检窗），证实 `passes_timing_gate == true`、`overrun_count == 0`、`missed_tick_count == 0` 且超期落在驱动 `SYNC0` 容忍内；否则强制拒绝 `bus-csp`（限 `bus-noop` 或显式降频如 2/4 ms 重测第 8 项），1 ms 带载 A/B 对照归 Linux `PREEMPT_RT` | 落实硬规则 2、接入计划 §2 Windows 动轴护栏、§6 预算边界与 `KB-125` 真机防坑契约，防止桌面抢占抖动、首拍清零 `0x6060`/`0x607F`、负 WKC 回绕或停机尾帧滞留在 CSP 模式下引发异常 |
| **D5** | **离线同源回放门（无需 SOEM/网卡）**：`--mode offline-selfcheck` 编译期与运行期均不触碰网卡、Npcap 或 SOEM 套接字，直接复用本仓 `core/adapters/` 全部已安装原语，在 Windows MSVC 与 Linux GCC/Clang 双端复跑与 [`KB-122`](cia402-cross-platform-runner-semantics.md)（[`cia402_single_axis_runner.h`](../../core/demo/cia402_single_axis_runner.h)）完全同源的 64 拍双形态（`step_direct` + `step_ipc_lockstep`）SV660N 手册 `0x1702/0x1B02`（`19/25` 字节、`1 ms`）虚拟从站全生命周期场景，锁定跨仓跨系统 64 位 FNV-1a 摘要 `0x7b48728487f1abff`（含 Cycle 48 真实 `Cia402State::fault` 与 Cycle 49 `0x0080` 上升沿 `fault_reset_emitted=1`、以及 `dc_locked=1`、`timing_gate=1`、`direct_ipc_matched=1`、`probe_verified=1`、`fault_recovered=1`），并支持 `--dump-pdo-csv` 与 `--dump-bench-csv`（正常 44 拍直通本仓 [`plcopen_bench_audit`](../../tools/twin/README.md) `--single` 零错误消费）。显式 opt-in 集成测试另验证 `--mode offline-selfcheck --transport ipc` 跨真实 OS 共享内存双进程跑通同源轨迹 | 确保独立仓在无硬件 CI 环境下持续锁定与主仓 `KB-122` 的逐字节等价性，真机联调前即可端到端验证双形态宿主与审计链 |
| **D6** | **第 8 项双平台无运动验收产物与环境指纹**：`--mode bus-noop` 完整执行显式网卡打开、单主站扫描、SDO 回读 + `admit()` 静态准入、DC `SYNC0` 锁相收敛与周期收发观测，同时强制保持 `Cia402BridgeRequest::none`（持续输出 `Cia402CwDisableVoltage = 0x0000`，绝不使能动轴）。周期采集直接消费 `KB-125` 在 `Cia402BridgeStepResult` 直出的权威遥测字段（`transport_ok`、`sample_valid`、`statusword`、`raw_position_counts`、`mode_display`、`has_error_code_603f`、`error_code_603f`）与只读 `last_exchange_meta()`，免去按固定偏移二次手解 `tx_bytes` 导致口径漂移。产出两类标准化文件：① `--dump-bench-csv` 输出符合 [`KB-121`](bench-audit-vms-plant-semantics.md) 规范的周期日志 CSV（含必需 `#` 元数据头与 10 列逐拍数据，可被 `plcopen_bench_audit --single` 直接复算——`KB-125` 已确保审计器仅对 `row.valid == true` 锚定 `dc0`/`host0` 与核算 `max_abs_dc_drift_ns`，避免偶发丢帧 `dc_ns = 0` 污染 2026 大纪元漂移；无已核采样序号时必须写 `has_sample_seq = 0`，严禁以 WKC/`cmd_seq` 冒充）；② 环境指纹与时序摘要元数据（以 CSV `#` 注释头或同基名 `.meta.json` 伴生落盘，字段对齐 [R1 RT 报告模板](../planning/r1-rt-report-template.md) 与 `FieldbusCycleSummary`），固定记录两仓提交、OS、内核与 `PREEMPT_RT` 级别、网卡与驱动版本、SOEM/Npcap 版本、RT 调度/锁页实态、驱动回读身份（含 `0x603F` 故障码摘要）、请求/实测周期分布、漏拍、超期、I/O 预算超限、WKC 失配、DC 锁定与偏差极值、日志丢样数及 `passes_timing_gate`（含阈值与降频原因） | 兑现接入计划 §3 第 8 项与 §6 分平台独立留证口径，配合 `KB-125` 直出遥测与 `!row.valid` 漂移过滤，使 Windows 调试报告与 Linux 实时报告格式统一且不可事后篡改归因 |

### D2 退出码与结构化诊断表

| 退出码 | 诊断类别 (`category`) | 触发条件 | `stderr` 必含定位字段 |
|---|---|---|---|
| `0` | — | 自检、无运动采集或 CSP 调试正常结束且全部门控通过 | 无错误行（正常汇总写 `stdout`） |
| `1` | `selfcheck_fail` / `windows_motion_guard` / `runtime_fault` / `log_incomplete` | 离线 FNV-1a 摘要或直连/IPC 对拍失配；Windows `bus-csp` 缺空载确认或未过第 8 项时序门；运行期 WKC 失配、驱动故障、持续 DC 失锁或日志丢样/落盘失败 | `stage=`、`digest=`/`expected=` 或 `overrun=`/`missed=`/`wkc_mismatch=`/`log_dropped=` |
| `2` | `cli_arg` | 未知或互斥选项、缺必需 `--iface`（`bus-noop`/`bus-csp`）或 `--profile`、`--period-ns` 越界、`--cycles == 0`、`bus-noop` 混入运动/使能参数、配置文件语法错误 | `option=`、`detail=`（零网卡访问） |
| `3` | `missing_dep` | SOEM 后端未编入、或 Windows 运行期缺少 Npcap `wpcap.dll`/`Packet.dll` / 动态运行库加载失败 | `library=`、`platform=` |
| `4` | `permission_denied` | Linux 缺 `CAP_NET_RAW`/`CAP_NET_ADMIN` 或 `mlockall`/`SCHED_FIFO` 权限不足（未设 `--allow-non-rt-debug`）；Windows 非管理员或 Npcap 驱动服务不可访问 | `capability=` 或 `win_error=`、`remedy=` |
| `5` | `iface_unavailable` | 指定 `--iface` 不存在、链路断开或 SOEM `ecx_init` 打开失败（绝不自动回退其他网卡） | `iface=`、`soem_rc=` |
| `6` | `no_slave` | 总线扫描 `slavecount == 0` 或目标从站槽位不存在 | `iface=`、`slave_count=` |
| `7` | `admission_rejected` | 启动期必需 SDO 回读超时/Abort，或 `Cia402StaticPdoMapper::admit()` 返回非 `ok`（七类 `Cia402MappingFault` 任一命中） | `sdo=`（若 SDO 失败）或 `fault=<Cia402MappingFault>`、`entry=<fault_entry_index>`、`config_version=`（**拒入 OP**） |
| `8` | `ipc_fault` | `X5` `ServoIpcRegion<8>` 创建/映射失败、`attach_status() != ok`、owner claim 冲突、`TransportState::faulted` 或对端心跳超时 | `attach_status=`、`transport_error=`、`peer=` |

### D3 SDO 回读至 `Cia402SlaveReadback` 字段映射表

| CoE 对象字典 / SOEM 来源 | 目标字段 (`Cia402SlaveReadback`) | 准入校验规则与失配故障 (`Cia402MappingFault`) |
|---|---|---|
| `0x1018:01` / `0x1018:02` | `vendor_id` / `product_code` | 与 `profile` 精确相等；不符报 `identity_mismatch`（零内置未核汇川默认值） |
| `0x1018:03`（另读 `0x1009`/`0x100A` 写指纹） | `revision` | 落入 `[profile.min_revision, profile.max_revision]`；越界报 `revision_mismatch` |
| DC `SYNC0` 配置态 + `0x1C32:02` & `0x1C33:02` | `dc_sync0_enabled`、`dc_cycle_ns` | `dc_sync0_enabled == true` 且 `0x1C32:02 == 0x1C33:02 == profile.expected_dc_cycle_ns`；任一不符报 `dc_cycle_mismatch` |
| `0x607E:00`、`0x6091:01/02`、参考单圈计数对象（如 `0x608F:01/02` 或驱动核定对象） | `polarity`、`gear_motor_revolutions`、`gear_shaft_revolutions`、`reference_counts_per_motor_rev` | 与 `profile` 一致且满足 `profile.scale` 符号与 `1e-9` 相对比例容差；不符报 `scale_or_polarity_mismatch` |
| `0x1C12`（SM2）及所指 RxPDO 条目、`0x1C13`（SM3）及所指 TxPDO 条目 | `assigned_rx_pdo`、`rx_byte_length`、`rx_entry_count`、`rx_entries[]` 与 Tx 对应字段 | 分配索引、总字节数（`≤ 32`）、条目数（`≤ 12`）及逐项 `{index, subindex, bit_length, byte_offset}` 精确一致；不符报 `pdo_layout_mismatch` 并报告首个失配下标 |
| `0x6060:00`（参考）、`0x6061:00`（必核） | `requested_mode_6060`、`mode_display_valid`、`mode_display_6061` | 必核 `mode_display_valid && mode_display_6061 == Cia402ModeCsp (8)`；拒绝用 `0x6060 == 8` 代替 `0x6061`，不符报 `mode_display_mismatch` |

## 3. 退化与拒绝规则

以下每条规则均须编写对应自动化单元测试（mock SOEM / 注入故障）或显式 CLI 负例测试：

| 编号 | 触发条件 | 可观察结果与断言判据 |
|---|---|---|
| **R01** | `--mode bus-noop` 或 `--mode bus-csp` 未显式提供 `--iface <nic>`（或传空字符串） | 返回退出码 `2`，`stderr` 含 `category=cli_arg` 与 `option=--iface`；spy 断言**零次**网卡枚举或 SOEM 初始化调用 |
| **R02** | `--mode bus-noop` / `--mode bus-csp` 未提供 `--profile`、路径不存在、JSON 畸形或 `validate_drive_profile(profile) != ok`（含 `config_version == 0`、零厂商/产品码、条目重叠或留缝） | 返回退出码 `2`（文件/语法错误）或 `7`（`fault=invalid_profile`），拒绝打开总线或进入 `OP` |
| **R03** | `--period-ns` 不在 `[100000, 100000000]`、`--cycles == 0`、传入未知选项、或将 `--dump-pdo-csv -` 与 `--dump-bench-csv -` 同时指向 `stdout` | 返回退出码 `2`，`stderr` 含 `category=cli_arg`，不访问网卡且不写半截 CSV |
| **R04** | Windows 缺少 Npcap `wpcap.dll`/`Packet.dll` 或未编入 SOEM 后端时启动 `bus-noop`/`bus-csp` | 返回退出码 `3`，`stderr` 含 `category=missing_dep` 与缺失库名；同等环境下 `--mode offline-selfcheck` 仍必须返回 `0` |
| **R05** | Linux 缺少 `CAP_NET_RAW` / `mlockall` / `SCHED_FIFO` 权限（且未显式传 `--allow-non-rt-debug`），或 Windows 非管理员/Npcap 服务未运行 | 返回退出码 `4`，`stderr` 含 `category=permission_denied` 与所需权限说明；不静默降级为普通线程后伪造实时通过 |
| **R06** | 指定 `--iface` 不存在、网卡未插线或 `ecx_init` 失败 | 返回退出码 `5`，`stderr` 含 `category=iface_unavailable` 与原 `--iface` 名；绝不自动尝试其他网卡 |
| **R07** | 总线扫描发现 `slavecount == 0` 或指定从站下标超界 | 返回退出码 `6`，`stderr` 含 `category=no_slave` 与 `slave_count=0`，立即关闭网卡句柄退出 |
| **R08** | 启动期 SDO 回读超时/Abort，或 `Cia402StaticPdoMapper::admit()` 命中七类 `Cia402MappingFault` 任一失配（含 `0x000C0108` vs `0x000C010D` 产品码冲突、`0x1C32:02 != 0x1C33:02`、`0x6060=8` 但 `0x6061!=8`） | 返回退出码 `7`，`stderr` 输出精确 `fault=<enum>` 与 `entry=<idx>`；mock SOEM 断言**未请求 `EC_STATE_OPERATIONAL`**、**未发出任何 `0x6040 != 0` 或 `0x607A` 写操作** |
| **R09** | `--mode bus-noop` 附加运动目标或使能选项；或运行期检查发出的 `RxPDO` 控制字 | 附加运动参数返回退出码 `2`；`bus-noop` 全程恒发 `Cia402CwDisableVoltage (0x0000)`，严禁进入 `operation_enabled` |
| **R10** | Windows 平台启动 `--mode bus-csp` 时缺少 `--confirm-no-load`、缺少第 8 项 `bus-noop` 证据、证据 `passes_timing_gate == false`（或 `overrun_count > 0` / `missed_tick_count > 0`）、或证据 `period_ns` 与当前 `--period-ns` 不符 | 返回退出码 `1`，`stderr` 含 `category=windows_motion_guard` 及降级 `bus-noop` 或降频（如 `2000000`/`4000000` ns）提示；驱动绝不使能 |
| **R11** | 运行期出现 `wkc != expected_wkc`、驱动进入 `fault`/`fault_reaction_active`、`0x6061 != 8`、或 `X5` IPC 连续供帧饥饿达到 `max_ipc_starvation_cycles` | 同拍按 `KB-115`/`KB-120` 锁存故障并清空待发目标，输出 `0x0000`（故障）或 `0x0002`（饥饿快速停止），停止推进轨迹并在结束后返回退出码 `1` |
| **R12** | 运行期 `DcPhaseServo` 收到 `!dc_valid` 或 `|phase_error_ns| > unlock_threshold_ns` | `DcPhaseServo::locked()` 当拍清零、保持积分不发散、输出 `next_period_ns = period_ns`；若在 `bus-csp` 持续失锁超出配置容忍拍数则停发运动目标并锁存返回退出码 `1` |
| **R13** | `X5` IPC 形态下 `ServoIpcRegion<8>` 的 `attach_status() != AttachStatus::ok`、owner 重复 claim 失败、或 `busd`/`exec` 心跳超时 | 立即标记 `TransportState::faulted`（含 `TransportError::peer_lost` 等）、总线侧执行安全停发并返回退出码 `8`；恢复必须销毁重建共享内存区，禁止绕过 owner 静默接管 |
| **R14** | 异步日志 SPSC 队列满或非 RT 落盘线程写文件失败 | 周期线程绝不阻塞、分配或抛异常，仅原子递增 `log_dropped_count`；非 RT 侧标记产物不完整并返回退出码 `1`（`category=log_incomplete`），不得判为验收通过 |
| **R15** | `--mode offline-selfcheck` 任一阶段失败、直连与 `X5` IPC 任一拍 `compare_pdo_traces` 失配，或 `pdo_digest != 0x7b48728487f1abff` | 返回退出码 `1`，`stderr` 输出失败阶段及首失配 `record_index`/`field`/`byte_offset` 与实测/预期摘要 |
| **R16** | 从站缺少已核编码器采样序号或更新标志 | 导出 `KB-121` CSV 时必须写 `has_sample_seq = 0`（供 `plcopen_bench_audit` 如实统计 `freshness_unknown_samples`），严禁填 `cmd_seq` 或凭 `wkc == expected_wkc` 伪造 `has_sample_seq = 1` |

## 4. 验收指标

严格区分 **A. 纯软件 / 离线 CI 验收** 与 **B. 第 8 / 9 项真机平台验收**，两类证据分开归档、绝不混淆。

| 分组 | 验收项 | 独立可验证判据 |
|---|---|---|
| **A. 纯软件 / 离线 CI**（无需网卡与伺服） | **A1 双仓隔离与双形态构建** | Windows x64（MSVC Debug/Release）与 Linux x86_64（GCC 13+ / Clang 18+ Release）经 `find_package(plcopen REQUIRED CONFIG)` 编出 `plcopen_fieldbus_host`、`plcopen_fieldbus_busd` 与 `plcopen_fieldbus_exec`；主仓 `plcopen` 零文件改动、零 SOEM/Npcap/GPL 引入；`ldd` / `dumpbin /dependents` 验证 `plcopen_fieldbus_exec` 零 SOEM/Npcap 动态或静态符号依赖 |
| **A. 纯软件 / 离线 CI** | **A2 离线同源 64 拍对拍门** | 双平台无网卡、无特权环境下执行 `--mode offline-selfcheck` 全绿，断言 `dc_locked=1`、`timing_gate=1`、`static_admitted=1`、`initial_aligned=1`、`probe_verified=1`、`glitch_held=1`、`wkc_fault_latched=1`、`fault_reset_emitted=1`、`fault_recovered=1`、`direct_ipc_matched=1` 与 `pdo_digest=0x7b48728487f1abff`；`--dump-pdo-csv` 与 `--dump-bench-csv`（统一 LF）经 `diff -u` 与主仓 `plcopen_core_cia402_single_axis_demo` 逐字节零差异；`--dump-bench-csv` 经 `plcopen_bench_audit --single` 审计零 WKC 异常、零缺样、探针 100% 通过 |
| **A. 纯软件 / 离线 CI** | **A3 §3 拒绝规则全覆盖单测** | 进程内 mock SOEM 单元测试与 CLI 负例测试覆盖 **R01～R16** 全部 16 条规则，逐条断言精确退出码（`1`～`8`）、`stderr` 诊断字段、未传 `--iface` 时零网卡调用、七类 `Cia402MappingFault` 拒入 `OP`、Windows `bus-csp` 双护栏拒绝及日志满队列周期零阻塞 |
| **A. 纯软件 / 离线 CI** | **A4 周期零分配与离线 IPC 跨进程门** | 独立仓周期步进函数在 mock 回调下通过 20,000 冻结周期零堆分配检查；显式 opt-in 集成测试在 Windows 与 Linux 启动真实 `plcopen_fieldbus_busd`（虚拟从站）+ `plcopen_fieldbus_exec` 经 OS 共享内存跑通 `ServoIpcRegion<8>` 同源轨迹并验证 peer 退出后 `faulted` 检测与重建；默认 CTest 列表零网卡/零外部进程用例；主仓 18 份黄金回放与 `KB-115`～`122` 全绿 |
| **B. 真机平台验收**（分 Windows / Linux 独立核销） | **B1 第 8 项双平台直连无运动验收** | 单主站显式 `--iface` 直连核定后的汇川 CiA 402 伺服运行 `--mode bus-noop`，完成 SDO 回读与 `admit()` 全七项通过；连续采集 `≥ 60,000` 拍（1 ms 下 60 s）且 `log_dropped_count == 0`、`wkc_mismatch_count == 0`、`DcPhaseServo::locked() == true`（唤醒相位相对 `SYNC0` 无单向累计漂移）；导出 `KB-121` CSV 与完整环境指纹，经 `plcopen_bench_audit --single` 复算并分平台归档实测周期分布、最坏抖动、漏拍、超期与 `passes_timing_gate`；任一必需项不符时该平台停在本阶段 |
| **B. 真机平台验收** | **B2 第 9 项单轴 CSP 调试与平台对照** | 仅在该平台 **B1** 通过且现场负责人书面确认试验限值后执行 `--mode bus-csp`（Windows 另强制满足 D4 空载确认与第 8 项零超期门控，否则显式降频或停在 B1）；核对非零初位零跳变使能、正反向定位、斜坡校准、硬件探针锁存对账与通信失联受控反应；1 ms 带载 A/B 重复试验由 Linux `PREEMPT_RT` 执行并经 `plcopen_bench_audit --compare` 统一复算；72 小时 `p99.999 < 50 µs` 长稳归 `S1a`/`S1b` 按 [R1 RT 报告模板](../planning/r1-rt-report-template.md) 独立核销 |

## 5. 不做 / 暂缓清单

| 暂缓项 | 原因与后续入口 |
|---|---|
| 第二品牌 EtherCAT 伺服适配（松下、安川、台达等） | 首期聚焦单一候选品牌（汇川），待单轴真机闭环定型后再按 F3 流程扩展 |
| `CSV`（周期同步速度）与 `CST`（周期同步转矩）运行及在线切模式握手 | 首期仅验收 `CSP`（`0x6061 == 8`），多模式切换待驱动对象字典与真机约束核准后另立矩阵 |
| 通用 ESI XML / ENI 解析器与在线 SDO 动态重映射（写 `0x1C12`/`0x1C13`） | 沿用接入计划 §1 与 `KB-117`：首期仅采用版本化静态 `Cia402StaticDriveProfile` 与只读回读准入 |
| 图形化配置界面（GUI）、自动网卡扫描向导或网络远程控制 | 首期严格限定确定性 CLI 与可审计 CSV/JSON 产物，杜绝未显式 `--iface` 时的静默网卡枚举 |
| 从站热插拔、环网冗余（Redundancy）、多轴菊花链拓扑编排与参考 DC 重选举 | 首期固定单轴单参考 DC 从站；多轴同步在单轴第 8/9 项通过后再决策 |
| Windows 1 ms 硬实时声明或将 Npcap 打包进下游商用/闭源控制器再分发 | Windows 桌面内核恒可抢占，仅作主力开发与本机直连调试；Npcap 仅限开发机本机预装，不打包再分发；1 ms 硬实时与带载对照归 Linux `PREEMPT_RT` |
| IgH EtherCAT Master 内核态绑定与 `FakeEtherCAT` 集成 | 沿用 [ADR-0006](../design/decisions/0006-fieldbus-process-model.md) SOEM 先行顺序，仅在第 10 项对比实测确有 Linux 内核态需求时再另行评估 |
| STO / SS1 / FSoE 功能安全实现、安全认证声明或以普通控制字代替安全通道 | 严格恪守 [STO/SS1 集成安全边界](sto-ss1-integration-boundary.md)，不形成任何 SIL/PL/Safe Motion 声明 |
| 规格批准前写入独立仓 F1/SOEM 代码、登记 F1 实施 KB 编号、内置未核汇川产品码或发布对外法务许可口径 | 遵守硬规则 1（语义矩阵先行）与 [ADR-0006](../design/decisions/0006-fieldbus-process-model.md) 人专属动作边界 |

---

## 6. 待维护者拍板清单（批准门）

进入测试先行与 `plcopen-fieldbus` 独立仓落地前，请维护者裁决以下四项：

1. **规格与 CLI/退出码锁定**：确认 **D1～D6**、可执行体命名（`plcopen_fieldbus_host` / `plcopen_fieldbus_busd` + `plcopen_fieldbus_exec`）及退出码 `0`～`8` 是否按本草案冻结。
2. **第三方许可与独立仓前置（人专属）**：核验锁定使用的 **SOEM 2.x 具体 release tag** 与 **Npcap**（仅开发机本机调试 vs 对外交付边界）许可证义务，确认 `plcopen-fieldbus` 独立仓库初始化口径。
3. **安全与权限门控策略**：确认 Windows `bus-csp` 强制 `--confirm-no-load` + 第 8 项 `passes_timing_gate` 双护栏，以及 Linux 缺 RT 权限默认 fail-closed（退出码 `4`，调试须显式 `--allow-non-rt-debug`）。
4. **第 8 项真机采集下限与驱动定型**：确认第 8 项无运动验收默认采集下限（提案 `≥ 60,000` 拍 @ 1 ms），并在取得目标汇川订货号、`0x1009/0x100A` 固件版本与官方 ESI 哈希后锁定实机静态配置。
