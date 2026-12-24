# F2/F3 跨平台单轴 CiA 402 离线主程序与双系统逐字节对拍语义矩阵

> 状态：**已批准（2026-12-14，维护者授权按跨平台接入计划全量推进纯软件阶段，覆盖 §1 首期单轴跨平台主程序、§3 第 6 项双平台逐字节回放与 §4 四构建基线）**。
> 接续 [单轴 CiA402 协调原语](cia402-axis-coordinator-semantics.md)（`KB-115`）、[F2 逐拍回放比较器](f2-pdo-replay-comparator-semantics.md)（`KB-116`）、[F3 静态拓扑准入器](f3-static-drive-mapping-semantics.md)（`KB-117`）、[DC 相位锁相与时序账本](dc-phase-sync-semantics.md)（`KB-119`）、[双形态主站边界桥接](cia402-fieldbus-bridge-semantics.md)（`KB-120`）与 [台架记录可信度审计](bench-audit-vms-plant-semantics.md)（`KB-121`），对应 [EtherCAT 跨平台接入计划 §1、§3 第 6 项与 §4](../planning/ethercat-igh-work-breakdown.md)。
> 目标是交付接入计划 §1 定义的“同一份 C++ 单轴程序分别在 Windows 和 Linux 上构建并离线回放”的生产级可执行入口：在同一可执行体内串联 DC 锁相、静态拓扑准入、同进程直连与 `X5` IPC 双形态主站收发、探针锁存核对、故障锁存与复位全生命周期，锁定跨操作系统（Windows MSVC 与 Linux GCC/Clang）逐字节一致的 `TxPDO`/`RxPDO` 轨迹与台架审计 CSV 导出，并同步已安装 C++ 消费者门与双语实时集成指南。

## 1. 定位与不变量

| 边界 | 不变量 |
|---|---|
| 运行范围与零核心改动 | 新增 `core/demo/cia402_single_axis_demo.cpp`（目标 `plcopen_core_cia402_single_axis_demo` 与默认 CTest `plcopen_core_cia402_single_axis_demo_smoke`），增量更新 `test_package/find_package/main.cpp` 及双语实时集成指南。`core/adapters/` 既有公开签名、`X5` ABI 与 18 份黄金回放夹具逐字节不变 |
| 平台无关与安全红线 | 主程序全程运行于进程内确定性内存夹具，不访问网卡、环境变量、用户目录或墙钟时间；Windows MSVC、Linux GCC 与 Linux Clang 仅切换构建工具链，运动逻辑、驱动参数、故障判定与输出格式 100% 同源 |

## 2. 决策点与测试入口

| 编号 | 行为提案 | 理由 |
|---|---|---|
| D1 64 拍全生命周期标准单轴场景 | 固定构造 SV660N 手册 `0x1702/0x1B02`（`19/25` 字节、`scale = {-65536.0, 1000}`、`1 ms` 周期）测试拓扑，依次覆盖六个阶段：① `DcPhaseServo` 对 `+180 µs` 初偏与 `+150 ppm` 频偏预锁相收敛并通过 `FieldbusCycleMonitor::passes_timing_gate`，随后 `Cia402StaticPdoMapper::admit` 准入；② `0x0006 -> 0x0007 -> 0x000F` 自动上电梯形与非零初位（`+1.25 mm`）零跳变使能对齐；③ 正反向多段 CSP 位置步进与 `0x60B9/0x60BA` 探针 1 正沿硬件锁存捕获核对；④ 单拍位置毛刺 `FeedbackGuard` `rejected_held` 保帧续发；⑤ 注入 WKC 通信失配触发同拍 `ErrorStop` 锁存与待发目标退役；⑥ `0x0080` 故障复位上升沿恢复并重新零跳变使能对齐 | 在单一确定性可执行体中完整闭环 §5 数据可信、使能重连、故障可辨与回零探针复核四类场景 |
| D2 直连与 X5 IPC 双形态同源互证 | 每次运行同步驱动**同进程直连（`step_direct`）**与 **`X5` `ServoIpcRegion<8>` 共享内存锁步（`step_ipc_lockstep`）**两条独立实例，用 `compare_pdo_traces` 逐拍核对 64 拍全部 `TxPDO`、`RxPDO`、协调结果、轴状态与错误码 100% 匹配，并校验 `compute_pdo_trace_digest` 精确等于跨平台锁定 64 位 FNV-1a 常量 | 用同一份可执行程序同时证明 ADR-0006 双交付形态的逐字节等价性 |
| D3 双格式确定性导出与台架审计衔接 | CLI 支持三种无副作用标准输出模式：① 默认 / `--check` 输出单行关键指标与 FNV-1a 摘要（供默认 CTest 正则断言）；② `--dump-pdo-csv` 输出 64 拍逻辑周期、采样序号、十六进制 `TxPDO`/`RxPDO` 字节、协调结果与轴状态 CSV；③ `--dump-bench-csv` 输出正常运动阶段（无人工注入 WKC 故障段）的 `KB-121` 标准周期日志与探针锁存事件 CSV，可直接被 `plcopen_bench_audit --single` 零错误消费 | 打通“跨平台单轴主程序产出日志 → `plcopen_bench_audit` 统一审计”的离线闭环，真机就绪后只需替换过程数据回调 |
| D4 已安装包消费者与双语指南同步 | 在 `test_package/find_package/main.cpp` 用 `__has_include("adapters/cia402_fieldbus_bridge.h")` 增量验证已安装头文件的静态映射准入、DC 锁相与双形态桥接（兼容 `v0.20.0` vcpkg overlay 消费者门）；在 `docs/guides/realtime-integration.md` 与 `docs.zh/guides/realtime-integration.md` 同步单轴 CiA 402 适配器栈与双形态集成边界 | 确保外部 `find_package(plcopen)` 用户与中英文文档站同步覆盖新增 `KB-115`～`120` 公开能力 |
| D5 Windows MSVC 与 Linux GCC/Clang 四构建对拍 | 在 Windows/MSVC（Debug & Release）及 WSL2 Ubuntu 24.04（GCC 13.3 & Clang 18.1.3 Release）下构建并执行全部 EtherCAT 核心测试、单轴主程序与 `tools/twin` 套件，比对两端导出的 `--dump-pdo-csv` 与 `--dump-bench-csv` 逐字节相等，并通过 `cmake/clang_tidy_gate.cmake` 静态分析 | 将接入计划 §4 的跨平台验证基线从早期 4 项推进到完整 11 项核心测试 + 离线工具全覆盖 |

## 3. 拒绝与退化

| 条件 | 结果 |
|---|---|
| 传入未知或互斥 CLI 选项（如同时指定 `--dump-pdo-csv` 与 `--dump-bench-csv`） | 向标准错误输出用法说明并返回退出码 `2` |
| DC 锁相未收敛、静态准入失败、探针软硬锁存超差、直连与 `X5` IPC 任一拍 `compare_pdo_traces` 失配，或 FNV-1a 摘要与跨平台锁定常量不符 | 向标准错误报告具体失败阶段或首失配拍/字段并返回退出码 `1` |

## 4. 验收指标

| 测试入口 | 独立判据 |
|---|---|
| 单轴主程序默认 CTest 冒烟 | `plcopen_core_cia402_single_axis_demo_smoke` 验证 `dc_locked=1`、`timing_gate=1`、`direct_ipc_matched=1`、`probe_verified=1`、`fault_reset_emitted=1`、`fault_recovered=1` 及固定 64 位 FNV-1a `pdo_digest` |
| 导出日志与 `plcopen_bench_audit` 联动测试 | 定向测试验证 `--dump-bench-csv` 输出经 `parse_single_bench_run_csv` / `audit_single_run` / `audit_probe_events` 审计零 WKC 异常、零缺样且探针事件 100% 通过；非法 CLI 参数返回 `2` |
| Windows / Linux 四构建逐字节一致性与静态门 | Windows MSVC Debug/Release、WSL2 GCC 13.3 Release、WSL2 Clang 18.1.3 Release 四端 `--dump-pdo-csv` 与 `--dump-bench-csv` 字节完全一致；`clang_tidy_gate.cmake`、`find_package`、`FetchContent` 与 `verify_docs_i18n.py` 全部通过 |

## 5. 范围外

| 暂缓 | 原因 |
|---|---|
| 真实网卡枚举、SOEM `ecx_send/receive_processdata` 链接与实轴运动 | 归独立仓 `plcopen-fieldbus` 与 `S1a` 台架（待 §2 许可证核验与汇川具体订货号/ESI 就绪） |

## 6. 实现记录（2026-12-14，KB-122）

- **交付物**：新增确定性单轴全生命周期离线运行器 [`core/demo/cia402_single_axis_runner.h`](../../core/demo/cia402_single_axis_runner.h) 与跨平台主程序 [`core/demo/cia402_single_axis_demo.cpp`](../../core/demo/cia402_single_axis_demo.cpp)（CMake 目标 `plcopen_core_cia402_single_axis_demo`、默认冒烟测试 `plcopen_core_cia402_single_axis_demo_smoke`），配套跨平台回放与导出单元测试 [`core/test/cia402_cross_platform_replay_tests.cpp`](../../core/test/cia402_cross_platform_replay_tests.cpp)（`plcopen_core_cia402_cross_platform_replay_tests`）、`plcopen_bench_audit_tests` 端到端串联测试 `check_cia402_demo_bench_csv_chain()`、已安装包消费者检查 [`test_package/find_package/main.cpp`](../../test_package/find_package/main.cpp) 以及双语实时集成指南同步。
- **跨系统四构建逐字节对拍证据**：
  1. 在 Windows/MSVC（Debug & Release）、WSL2 Ubuntu 24.04 GCC 13.3.0（Release）与 Clang 18.1.3（Release）四种构建下运行全部 EtherCAT 核心测试、单轴主程序与 `tools/twin` 测试，全部 100% 通过；
  2. 直连（`step_direct`）与 `X5` `ServoIpcRegion<8>` 共享内存锁步（`step_ipc_lockstep`）64 拍 `TxPDO`/`RxPDO` 轨迹经 `compare_pdo_traces` 核对 100% 一致（Cycle 48 WKC=0 注入真实 `Cia402State::fault`、Cycle 49 发出 `0x0080` 上升沿并确认 `fault_reset_emitted=1`、Cycle 50 收到 `0x0240` 完成 `reset_complete` 后重新零跳变对齐），规范化 64 位 FNV-1a 摘要在四端恒为 `0x7b48728487f1abff`；
  3. Windows MSVC、Linux GCC 13.3 与 Linux Clang 18.1.3 导出的 `--dump-pdo-csv`、`--dump-bench-csv`、`plcopen_servo_compare --identify` 与 `plcopen_bench_audit --self-check`（统一 LF 行尾后）经 `diff -u` 校验逐字节零差异；
  4. 新增 `KB-115`～`122` 全部核心测试与主程序编译单元经 `clang-tidy-18`（`.clang-tidy` `WarningsAsErrors`）静态分析零告警通过，已安装 `find_package(plcopen)` 消费者冒烟通过。
