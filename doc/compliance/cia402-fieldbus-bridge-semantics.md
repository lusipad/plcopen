# F1/F2 主站调用边界双形态（直连 / X5 IPC）单轴桥接与探针锁存核对语义矩阵

> 状态：**已批准（2026-12-14，维护者授权按跨平台接入计划全量推进纯软件阶段，覆盖 §2、§3 第 5·6 项与 §5）**。
> 接续 [ADR-0006 双形态进程模型](../design/decisions/0006-fieldbus-process-model.md)、[X5 Executor IPC 合同](executor-ipc-semantics.md)、[单轴 CiA402 协调原语](cia402-axis-coordinator-semantics.md)（`KB-115`）、[F2 逐拍回放比较器](f2-pdo-replay-comparator-semantics.md)（`KB-116`）与 [F3 静态拓扑准入器](f3-static-drive-mapping-semantics.md)（`KB-117`），对应 [EtherCAT 跨平台接入计划 §2、§3 第 5·6 项与 §5](../planning/ethercat-igh-work-breakdown.md)。
> 目标是在 `core/adapters/` 提供零分配、无 GPL/OS 依赖的单轴主站过程数据调用边界桥接器：把静态映射编解码、CiA 402 控制字状态梯形、单轴协调器、WKC 门控、逐拍过程数据回放记录以及**同进程直连 / `X5` `ServoIpcRegion` 双运行形态**和 §5 探针硬件锁存对照收拢为统一可替换边界，使虚拟从站与后续 SOEM 主站仅替换过程数据回调即可在双形态下逐拍一致运行。

## 1. 定位与不变量

| 边界 | 不变量 |
|---|---|
| 分层、零 GPL 与 RT 纪律 | 新增 `core/adapters/cia402_fieldbus_bridge.h`，仅组合 `adapters/{cia402.h,cia402_axis_coordinator.h,cia402_pdo_replay.h,cia402_static_mapping.h,ipc_transport.h}` 与 `rt/error.h`。纯定长值类型，零堆分配、零异常、零套接字/SOEM/IgH 依赖，纳入 `cmake/rt_safety_scan.cmake` 与 CMake `install` 导出 |
| ABI 与既有语义零变更 | `X5` `ServoIpcRegion<8>`（`9344` 字节）与 `TransportHeader`（`128` 字节）ABI 逐字节不变；[KB-022](known-boundaries.md) 回零 FB 软件捕获语义与 18 份黄金回放不变（探针锁存核对仅作 §5 独立诊断/对账原语，不私自接入 FB 消费） |

## 2. 决策点与测试入口

| 编号 | 行为提案 | 理由 |
|---|---|---|
| D1 可替换过程数据交换边界 | 定义无分配回调契约 `Cia402ProcessExchangeFn(void *ctx, const uint8_t *rx, uint8_t rx_len, uint8_t *tx_out, uint8_t &tx_len_out, uint16_t &wkc_out, Cia402ExchangeMeta &meta_out)`（`meta_out` 含采样序号有效位/序号、从站静止位及可选 DC 时间戳）。桥接器绑定前强制要求 `Cia402StaticPdoMapper::admitted() == true` 且 `expected_wkc > 0` | 实现 §3 第 6 项“在主站调用边界替换过程数据来源”：离线测试挂虚拟从站，F1 真栈挂 SOEM `send/receive_processdata` |
| D2 控制字状态梯形与协调器闭环 | `Cia402FieldbusBridge` 每拍先用已准入 `mapper.unpack_tx` 解出 `0x6041`、`0x6064`、`0x6061` 并校验 `wkc == expected_wkc`；依据宿主请求（`none` / `enable` / `disable` / `quick_stop` / `fault_reset`）和解码后的 `DriveState` 自动生成符合 CiA 402 梯形的 `0x6040` 控制字（`0x0006 -> 0x0007 -> 0x000F`、`0x0002` 快速停止、`0x0080` 故障复位上升沿），在驱动未进入 `operation_enabled` 前持续把实测计数回写 `0x607A` 防预装跳变，进入 `operation_enabled` 后交由 `Cia402AxisCoordinator` 执行零跳变使能对齐、指令下发与故障锁存，并同步产出规范化 `Cia402ProcessTraceRecord` | 消除上层重复手写 `0x6040` 状态握手与预使能目标跟随的错拍隐患 |
| D3 同进程直连与 X5 IPC 双形态同源步进 | 提供两条共用同一状态机与 PDO 打包核的入口：① **同进程直连** `step_direct(axis, request, staged_target, ...)`；② **`X5` IPC 总线侧/执行器侧锁步对** `bus_publish_feedback_to_ipc(region, ...)` + `executor_step_via_ipc(region, axis, ...)` + `bus_consume_setpoint_from_ipc(region, ...)`（总线侧通过 `region.header.phase_tick` 导出 DC 节拍序号并维护 `bus_heartbeat` / `executor_heartbeat` 与 `TransportStatusSnapshot`）。在同一轨迹序列下，直连形态与锁步 IPC 形态驱动同一虚拟从站产生的过程数据状态与目标序列可由 `compare_pdo_traces` 逐拍核验一致 | 直接兑现 ADR-0006 与接入计划 §2/§3 第 5 项“同一份适配器逻辑支持同进程直连与 X5 IPC 隔离形态” |
| D4 §5 探针硬件锁存解包与软硬捕获对账 | 针对含探针对象的静态映射（如 SV660N `0x1702/0x1B02` 中的 `0x60B8` 功能、`0x60B9` 状态、`0x60BA` 探针 1 正沿锁存位置 `INT32`、或 `0x1B01` 中的 `0x60BB` 负沿锁存位置），提供无分配探针字段提取器 `unpack_touch_probe_tx`（检测 `0x60B9` bit 1 正沿锁存就绪 / bit 2 负沿锁存就绪边沿）及独立核对函数 `verify_probe_latch_capture(hw_latch_counts, sw_capture_position, scale, tick_delta, max_position_tol, max_tick_delta)`，输出换算后的硬件锁存工程位置、软硬位置绝对差与超差标志 | 满足 §5“对同一事件分别保存驱动锁存计数、软件捕获值和时间差，按预先约定的容差判定”且不越界改动 `KB-022` FB |
| D5 WKC 失配与 IPC 供帧饥饿保护 | 当过程数据交换返回 `wkc != expected_wkc` 时，当拍按通信失联触发协调器失电锁存（已上电轴进入 `ErrorStop`）、不发出新运动步进并在轨迹记录标明故障；当 `X5` IPC 处于非 `running` 态、`attach_status() != ok` 或当拍无新 `ServoSetpointFrame`（供帧饥饿）时，递增 `setpoint_starvation`，保持当前安全目标计数并在连续饥饿超阈值 `max_ipc_starvation_cycles` 时转入快速停止控制字 `0x0002` | 确保总线丢包与跨进程规划侧断流均 fail-closed，绝不写出未初始化 `RxPDO` 字节 |

## 3. 拒绝与退化

| 条件 | 结果 |
|---|---|
| `mapper == nullptr`、`!mapper->admitted()`、`exchange_fn == nullptr`、`expected_wkc == 0` 或 `max_ipc_starvation_cycles == 0` | `configure` 返回 `invalid_argument`，桥接器保持未就绪，后续步进一律返回 `precondition_failed` |
| `ServoIpcRegion` 未初始化、`attach_status() != AttachStatus::ok`、`axis_count < 1` 或 `state() != TransportState::running` | IPC 步进返回 `precondition_failed`，不向总线写出新运动目标 |
| 静态拓扑未映射 `0x60B9` / `0x60BA`（如 F2 `6/6` 最小映射）时调用 `unpack_touch_probe_tx` | 显式返回 `unsupported`，不读取越界字节；非有限软件捕获位置或非法 `scale` 调用 `verify_probe_latch_capture` 返回 `invalid_argument` |

## 4. 验收指标

| 测试入口 | 独立判据 |
|---|---|
| CiA 402 自动上电梯形、WKC 失配与故障复位 | 在 SV660N `19/25` 字节映射 + 虚拟从站上验证从 `Switch On Disabled` 经 `0x0006 -> 0x0007 -> 0x000F` 进入 `Operation Enabled` 并零跳变对齐实位；注入 `wkc != expected_wkc` 验证同拍锁存 `ErrorStop` 且队列清空；验证 `fault_reset` 产生 `0x0080` 边沿恢复待机且不重发旧目标 |
| 同进程直连 vs X5 IPC 双形态逐拍对拍与饥饿保护 | 用同一组多步正反向轨迹分别跑通 `step_direct` 与 `ServoIpcRegion` 锁步 IPC 通路（含 `phase_tick` 与心跳递增），用 `compare_pdo_traces` 验证进入运行态后的逐拍 `TxPDO`/`RxPDO` 字节与轴状态 100% 匹配；注入连续 IPC 断流验证 `setpoint_starvation` 计数递增并在超阈值当拍切入 `0x0002` 快速停止 |
| 探针硬件锁存对账与 20,000 拍零分配 | 在 SV660N `0x1B02` 25 字节 `TxPDO` 中注入 `0x60B9` 正沿锁存标志与 `0x60BA` 锁存计数，验证 `unpack_touch_probe_tx` 与 `verify_probe_latch_capture` 精确检出容差内通过与超差拒绝，并在 F2 `6/6` 映射上返回 `unsupported`；纳入 `cmake/rt_safety_scan.cmake` 与 `plcopen_core_a2_alloc_guard` 20,000 冻结周期零分配 |

## 5. 范围外

| 暂缓 | 原因 |
|---|---|
| 链接真实 GPL SOEM / Npcap 套接字或命名共享内存 OS 句柄创建 | 归独立仓 `plcopen-fieldbus` 宿主进程，待维护者完成 §2 许可证核验与仓库初始化后接入本头回调 |
| 让 `MC_Home` / Part 5 FB 直接消费 `0x60BA/0x60BB` 硬件锁存值 | 按接入计划 §5 第 127 行要求，改变标准 FB 回零输入源须另行单独送批 |

## 6. 实现记录（2026-12-14，KB-120）

- 公开生产头 [`core/adapters/cia402_fieldbus_bridge.h`](../../core/adapters/cia402_fieldbus_bridge.h) 已落地无分配过程数据回调边界 `Cia402ProcessExchangeFn`、控制字状态梯形与协调闭环 `Cia402FieldbusBridge`（覆盖同进程直连 `step_direct` 与 `X5` `ServoIpcRegion` 两端分离 `bus_publish_feedback_to_ipc` / `executor_step_via_ipc` / `bus_consume_setpoint_from_ipc` 及锁步 `step_ipc_lockstep`，同步导出 `phase_tick`、心跳和 `TransportStatusSnapshot`）、WKC 失配同拍锁存与连续 IPC 饥饿 `0x0002` 快速停止，以及 §5 探针字段解包 `unpack_touch_probe_tx` 与软硬偏差核对 `verify_probe_latch_capture`（不改变 `X5` ABI 或 `KB-022` FB）。
- 定向验收测试 [`core/test/cia402_fieldbus_bridge_tests.cpp`](../../core/test/cia402_fieldbus_bridge_tests.cpp)（`plcopen_core_cia402_fieldbus_bridge_tests`）经先行跑红后验证 SV660N `19/25` 字节映射下自动上电梯形（`0x0006 -> 0x0007 -> 0x000F`）与零跳变使能对齐、直连与 `X5` IPC 双形态轨迹经 `compare_pdo_traces` 与 FNV-1a 摘要 100% 匹配、WKC 失配清队列与 `0x0080` 边沿复位、IPC 供帧断流切换 `0x0002` 快速停止，以及 `0x60B9/0x60BA` 探针容差对账与 F2 `6/6` 映射 `unsupported` 拒绝；20,000 冻结周期零分配检查已并入 [`core/test/a2_alloc_guard_tests.cpp`](../../core/test/a2_alloc_guard_tests.cpp)。

### 增量加固记录（2026-12-25，KB-125）

- **伴生双进程控制通道（零改动 `X5` ABI）**：在 [`core/adapters/cia402_fieldbus_bridge.h`](../../core/adapters/cia402_fieldbus_bridge.h) 新增 32 字节定长平凡可拷贝 `Cia402IpcControlFrame` 与基于 `rt::IpcDoubleBuffer` 的无锁 `Cia402IpcControlChannel`（配套 `executor_step_via_ipc`、`bus_consume_setpoint_from_ipc` 与 `step_ipc_lockstep` 双进程重载），在保持 `X5` `ServoIpcRegion<8>`（`9344` 字节）与 `TransportHeader`（`128` 字节）ABI 零改动的前提下，于独立两进程间传递 `Cia402BridgeRequest`、`probe_function_60b8`、`has_target` 与 `motion_due` 而不借用 `ServoSetpoints` 力矩字段；既有单 `region` 重载 100% 向后兼容；[`core/rt/ipc_channel.h`](../../core/rt/ipc_channel.h) 同步补齐零体积变化的只读 `has_writer()` / `has_reader()`。
- **桥接防错、直出遥测字段与真机 PDO 保护**：`Cia402FieldbusBridge` 新增 `configure()` 中 `coordinator.scale` 与 `profile->scale` 一致性校验、`bus_publish_feedback_to_ipc` 在 `encode_feedback` 失败分支清理 `latched_tx_.active`、`bus_consume_setpoint_from_ipc` 有界 drain 至最新帧、只读 `last_exchange_meta()` / `pending_rx_bytes()` / `pending_rx_length()`，以及 `Cia402BridgeStepResult` 直出 `transport_ok`、`sample_valid`、`statusword`、`raw_position_counts`、`mode_display`、`has_error_code_603f` 与 `error_code_603f`；同步配合 [`core/adapters/cia402_static_mapping.h`](../../core/adapters/cia402_static_mapping.h) 的 `{use_rx_default_bytes, rx_default_bytes}` 与可选 `0x603F:00` 故障码解包、[`core/adapters/cia402_pdo_replay.h`](../../core/adapters/cia402_pdo_replay.h) 的 `read/write_pdo_le_i16`/`u32`、[`core/CMakeLists.txt`](../../core/CMakeLists.txt) 的 `$<COMPILE_LANGUAGE:CXX>` 严格浮点守卫及 [`test_package/find_package/CMakeLists.txt`](../../test_package/find_package/CMakeLists.txt) 默认 `ON` 的 `PLCOPEN_SMOKE_REQUIRE_CIA402_BRIDGE` 硬门控。`KB-122` 锁定摘要 `0x7b48728487f1abff` 与 18 份黄金回放逐字节不变，不含 SOEM/Npcap 链接。
