# F2 双平台过程数据逐拍回放与差异定位语义矩阵

> 状态：**已批准（2026-12-13，维护者确认 D1～D5 及小端字节编解码、五类变异首拍定位与标准序列自对拍/零分配三个测试入口）**。
> 接续 [T20 单轴反馈对拍](t20-single-axis-feedback-semantics.md)（`KB-111`）与 [单轴 CiA402 协调原语](cia402-axis-coordinator-semantics.md)（`KB-115`），对应 [EtherCAT 跨平台接入计划 §3 第 6 项](../planning/ethercat-igh-work-breakdown.md)。
> 目标是在接入真实 SOEM 套接字前，在 `core/adapters/` 固化无 OS 依赖的过程数据逐拍记录格式、安全小端字节编解码与首个差异定位器，使 Windows 与 Linux 两端以及后续 `plcopen-fieldbus` 主站调用边界共用同一套逐字节离线对拍标尺。

## 1. 定位与不变量

| 边界 | 不变量 |
|---|---|
| 分层与 RT 纪律 | 新增 `core/adapters/cia402_pdo_replay.h`，仅依赖 `adapters/cia402_axis_coordinator.h` 与 `rt/error.h`。纯定长值语义，无堆分配、无异常、无文件/套接字/墙钟调用，纳入 `cmake/rt_safety_scan.cmake` 静态扫描与 CMake `install` 导出 |
| 平台无关性 | 记录结构显式排除墙钟时间戳、主机网卡名/MAC、线程/进程标识与宿主指针；同一输入序列在 Windows MSVC 与 Linux GCC/Clang 上生成的记录字节与比对结论必须逐位一致 |
| 既有合同保持 | 不修改 `Cia402AxisCoordinator`、`Cia402Machine`、`FeedbackGuard`、`AxisModel` 既有签名和输出；保留 F2 现有双 6 字节虚拟从站测试 `plcopen_core_cia402_pdo_tests` 与 18 份黄金回放不变 |

## 2. 决策点与测试入口

| 编号 | 行为提案 | 理由 |
|---|---|---|
| D1 定长过程帧记录 | 定义 `Cia402ProcessTraceRecord`，固定最大 PDO 容量 `MaxPdoBytes = 32U`（同时覆盖 F2 测试夹具 `6/6` 字节以及汇川 SV660N 固定映射 `0x1701/1B01` 的 `12/28` 字节、`0x1702/1B02` 的 `19/25` 字节）。单拍字段固定为：`cycle`（逻辑拍号）、`has_sequence`/`sequence`、`tx_length` 与 `tx_bytes[32]`（从站发往主站）、`rx_emitted`、`rx_length` 与 `rx_bytes[32]`（主站发往从站，未发目标拍 `rx_emitted == false`）、`outcome`（`Cia402StepOutcome`）、`axis_status`（`AxisStatus`）、`error`（`rt::ErrorCode`） | 覆盖首轮候选驱动全部 PDO 宽度且无需动态内存，后续 `plcopen-fieldbus` 可直接在 `ec_send/receive_processdata` 边界截取比对 |
| D2 安全小端字节编解码 | 提供逐字节移位组合的 `read_le_u16`、`read_le_i32`、`read_i8` 与 `write_le_u16`、`write_le_i32`、`write_i8` 辅助函数（禁止未对齐指针强转 UB）。当 `byte_offset + width > pdo_length` 或 `pdo_length > MaxPdoBytes` 时显式返回 `out_of_range`，写入失败不污染缓冲区 | 防止 PDO 偏移配置错误引发越界读写或跨架构未对齐访问风险，并可用独立手工字节向量逐位核对方向与符号 |
| D3 首个不一致精确定位 | `compare_pdo_traces(expected, expected_count, actual, actual_count)` 按拍号 `0..min(N,M)-1` 顺序扫描，每拍按固定字段优先级检查：`cycle_index` → `sequence_number` → `tx_pdo_length` → `tx_pdo_bytes` → `rx_emission_flag` → `rx_pdo_length` → `rx_pdo_bytes` → `step_outcome` → `axis_status` → `error_code`；前缀完全一致但 `N != M` 时报 `trace_length`（定位到 `min(N,M)`）。返回 `Cia402TraceComparison`（`matched`、首个差异下标 `record_index`、差异逻辑拍 `expected_cycle`/`actual_cycle`、差异字段 `field`、PDO 首个不等字节下标 `byte_offset`） | 故障联调时直接定位“第几拍、哪个字段、PDO 第几个字节首次分叉”，避免海量日志人工肉眼排查 |
| D4 标准离线回放序列 | 定义确定性多阶段标准回放场景（未使能静默 → 非零初位请求与延迟一拍 CSP 确认对齐 → 正反向有符号运动 → 单拍数值毛刺 `rejected_held` 保帧 → 传输/模式丢失锁存与命令退役 → `0x0250` 显式复位与新位置重使能），输出固定参考字节摘要与逐拍记录 | 作为主仓与未来 `plcopen-fieldbus` Windows/Linux 双端共用的离线联调黄金锚点 |
| D5 五类异常注入检出 | 对标准序列分别注入五类单点变异：① PDO 字段字节偏移错位 1 字节；② 中途漏掉 1 个逻辑拍；③ 重复上一拍帧/采样序号；④ 计数比例符号翻转；⑤ 协调状态或 `ErrorCode` 篡改。比对器须全部拒绝并精确报告对应的首拍下标、字段枚举和字节偏移 | 直接兑现接入计划第 6 项“故意错位、漏拍或重复帧须被检出”的硬判据 |

## 3. 拒绝与退化

| 条件 | 结果 |
|---|---|
| `expected` 或 `actual` 在非零长度下传入空指针，或任一记录的 `tx_length` / `rx_length > MaxPdoBytes` | 比对拒绝（`matched == false`，字段标记为 `invalid_record` 并指向首条非法记录下标），不发生越界读取 |
| `rx_emitted == false` 的逻辑拍 | 比对两侧 `rx_emitted` 均须为 `false` 且 `rx_length == 0`；若一侧未发而另一侧发出字节，首优报 `rx_emission_flag` 失配 |
| 两侧序列长度均为 `0` 且指针合法 | 视为空序列一致（`matched == true`） |

## 4. 验收指标

| 测试入口 | 独立判据 |
|---|---|
| 小端字节向量与越界 | 用独立手工字节数组核对 `0x1637`、`INT32_MIN`、`INT32_MAX`、`−1`、`+8` 在任意非对齐字节偏移（如偏移 `1`、`3`、`18`）上的读写往返；`offset + width > length` 与 `length > 32` 均返回 `out_of_range` 且缓冲零改动 |
| 五类变异首拍定位 | 对标准序列逐项注入错位、漏拍、重复帧、符号反转、状态/错误码变异及尾部截断/多帧，断言 `matched == false` 且 `record_index`、`field`、`byte_offset` 与注入位置 100% 精确相等 |
| 自对拍与零分配 | 标准多阶段序列重复运行两次 `compare_pdo_traces` 返回 `matched == true`；纳入 `cmake/rt_safety_scan.cmake`（40 文件）与 `plcopen_core_a2_alloc_guard` 冻结窗口比对零堆分配 |

## 5. 范围外

| 暂缓 | 原因 |
|---|---|
| 从 ESI XML / ENI 文件动态解析 PDO 偏移表 | 首轮暂缓通用 ESI/ENI 解析器，静态拓扑映射由第 7 项单独定义 |
| 独立工程 `plcopen-fieldbus` 中替换 SOEM `ec_send/receive_processdata` 的宿主胶水 | 依赖第 5 项（SOEM/Npcap 许可证核验与独立仓构建接入）完成后对接本头文件 |

## 6. 实现记录（2026-12-13，KB-116）

- [过程数据逐拍回放与比对头](../../core/adapters/cia402_pdo_replay.h) 实现定长 `Cia402ProcessTraceRecord`（排除墙钟与网卡标识）、无未对齐强转的小端读写函数、`compare_pdo_traces` 首失配定位器与 FNV-1a 规范化序列摘要 `compute_pdo_trace_digest`，纳入 `cmake/rt_safety_scan.cmake`（40 文件）及 CMake 安装导出。
- [专项测试](../../core/test/cia402_pdo_replay_tests.cpp) 经先行跑红后，以 25 字节非对齐手工向量验证正负极值与越界零改动，并在 10 拍多阶段标准序列（未使能 → 延迟确认对齐 → 正反向步进 → 单拍毛刺保持 → 掉线命令退役 → 显式复位与重使能）上逐一检出字节偏移错位、漏拍、重复采样序号、比例符号反转、状态/错误码篡改、非预期发帧与序列截断，首失配下标、字段枚举和字节偏移全部精确命中。
- [冻结窗口分配门](../../core/test/a2_alloc_guard_tests.cpp) 覆盖逐拍 PDO 写入、序列比对与摘要计算的 20,000 拍零堆分配检查，18 份黄金回放逐位不变。
