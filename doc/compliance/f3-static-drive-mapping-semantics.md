# F3 首驱动静态拓扑映射与运动准入校验语义矩阵

> 状态：**已批准（2026-12-13，维护者确认 D1～D5 及拓扑自检与手册双样例、七类不匹配注入拒绝、端到端离线闭环与零分配三个测试入口）**。
> 接续 [汇川驱动选型预审](../planning/inovance-drive-compatibility.md)、[单轴 CiA402 协调原语](cia402-axis-coordinator-semantics.md)（`KB-115`）与 [F2 逐拍回放与差异定位](f2-pdo-replay-comparator-semantics.md)（`KB-116`），对应 [EtherCAT 跨平台接入计划 §3 第 7 项](../planning/ethercat-igh-work-breakdown.md)。
> 目标是在真机与正式 ESI 到位前，在 `core/adapters/` 提供零分配静态驱动拓扑契约与运动前准入校验器：用手册固定映射样例独立验证字节布局和 `0x6061` 模式显示，并对身份、修订、DC 周期、比例/极性或 PDO 映射不匹配一律拒绝进入运动阶段。**在汇川产品码冲突未核清前，生产头不内置任何默认汇川产品码。**

## 1. 定位与不变量

| 边界 | 不变量 |
|---|---|
| 分层与 RT 纪律 | 新增 `core/adapters/cia402_static_mapping.h`，仅依赖 `adapters/cia402_axis_coordinator.h`、`adapters/cia402_pdo_replay.h` 与 `rt/error.h`。纯定长值类型，零堆分配、零异常、零文件/XML/总线 I/O，纳入 `cmake/rt_safety_scan.cmake` 与 CMake `install` 导出 |
| 禁内置未核硬件默认值 | 遵循 [汇川选型预审](../planning/inovance-drive-compatibility.md)：针对手册正文 `0x000C0108` 与附录 `0x000C010D` 的产品码冲突，生产代码严禁内置“默认汇川身份”常量；所有厂商号、产品码、修订号与比例必须由调用方在带 `config_version` 的拓扑配置中显式声明，手册数值仅作为测试正反例夹具 |
| 既有合同保持 | 不改动 `Cia402AxisCoordinator`、`FeedbackGuard`、`AxisModel` 既有接口与 18 份黄金回放；静态准入未通过前禁止向周期协调器签发任何运动使能或 PDO 打包 |

## 2. 决策点与测试入口

| 编号 | 行为提案 | 理由 |
|---|---|---|
| D1 版本化静态拓扑描述 | 定义定长 `Cia402StaticDriveProfile`：含非零 `config_version`、`0x1018:01` `vendor_id`、`0x1018:02` `product_code`、修订匹配策略（精确匹配 `expected_revision` 或闭区间 `[min_revision, max_revision]`）、期望 DC `SYNC0` 周期 `expected_dc_cycle_ns`（目标 `1,000,000` ns）、电子齿轮分子/分母（`0x6091:01/02`）、位置极性掩码（`0x607E`）、`Cia402PositionScale`、分配的 `0x1C12`/`0x1C13` PDO 索引以及定长有序条目表 `rx_entries[MaxEntries]` / `tx_entries[MaxEntries]`（每项含 `index`、`subindex`、`bit_length`、`byte_offset`，`MaxEntries = 12U`、总长 `≤ 32` 字节） | 把配置版本、身份、DC、齿轮比例和逐字段字节偏移合并为单一可审计快照，无需动态 XML 解析即可锁定拓扑 |
| D2 必需对象与布局自检 | `validate_drive_profile(profile)` 在准入前自检配置自身合法性：要求 `RxPDO` 必含 `0x6040:00`（`UINT16`）与 `0x607A:00`（`INT32`），`TxPDO` 必含 `0x6041:00`（`UINT16`）与 `0x6064:00`（`INT32`）；模式显示 `0x6061:00`（`INT8`）必须显式声明来自 `TxPDO` 条目或已核验的启动期 SDO 回读通道（禁止用 `0x6060:00` 请求值冒充）；所有条目按字节对齐、互不重叠且精确铺满声明的 PDO 字节总长（显式 padding 条目以 `index = 0x0000` 占位） | 防止漏填模式回读（如误把 SV660N 不含模式对的 `0x1701/1B01` 当成含在线 `0x6061` 映射使用）或字节错位静默放行 |
| D3 从站回读快照与七类失配拒绝 | `verify_static_drive_admission(profile, readback)` 对从站启动期 SDO/PDO 回读快照依次核验，任一不符返回 `precondition_failed`（配置自身非法返回 `invalid_argument`）并给出精确 `Cia402MappingFault`：① `invalid_profile`；② `identity_mismatch`（厂商或产品码不符，如配置 `0x000C0108` 而回读 `0x000C010D`）；③ `revision_mismatch`；④ `dc_cycle_mismatch`（DC 未激活或 `0x1C32/1C33:02` 周期不等于 `expected_dc_cycle_ns`）；⑤ `scale_or_polarity_mismatch`（`0x6091` 齿轮比、`0x607E` 极性或单圈计数与 `profile.scale` 矛盾）；⑥ `pdo_layout_mismatch`（`0x1C12/1C13` 索引、总字节数或任一条目的对象/子索引/位宽/偏移不符）；⑦ `mode_display_mismatch`（`0x6061:00 != 8`） | 逐项对应接入计划第 7 项要求，故障诊断一步指明首个不匹配维度和条目下标 |
| D4 手册双布局独立核对 | 测试侧独立构造两套手册级样例而不设生产默认值：① F2 最小 `6/6` 字节布局（配启动期 SDO `0x6061 == 8`）；② 汇川 SV660N 手册 p.417 的 `0x1702`（19 字节 Rx，含 `0x6040`、`0x607A`、`0x6060` 等）与 `0x1B02`（25 字节 Tx，含 `0x6041`、`0x6064`、`0x6061` 等）完整字节偏移样例，另以 `0x1701/1B01`（`12/28` 字节，无 PDO 内 `0x6061`）检验缺模式回读拒绝 | 在无真机阶段即可按手册逐字节核实非对称多字段 PDO 映射与 `0x6061` 解包 |
| D5 已准入 PDO 编解码门控 | 提供 `Cia402StaticPdoMapper`：仅在 `admit(profile, readback) == ok` 后置 `admitted() == true`，允许按已核定偏移从 `TxPDO` 提取 `statusword`、`raw_position_counts`、`mode_display` 填入 `Cia402CycleSample`，以及将 `controlword`、`target_counts`、`0x6060 = 8` 写入 `RxPDO`；任一重新配置或准入失败立即撤销 `admitted()`，未准入调用解包/打包一律返回 `precondition_failed` 且不改写输出缓冲 | 用状态门在代码层强制保证“身份/修订/比例/映射任一不匹配均无法进入运动收发阶段” |

## 3. 拒绝与退化

| 条件 | 结果 |
|---|---|
| `config_version == 0`、`vendor_id == 0`、`product_code == 0`、`expected_dc_cycle_ns == 0`、电子齿轮分子或分母为 `0`、`scale` 非法、PDO 条目重叠/留缝/超 32 字节 | `validate_drive_profile` 与 `admit` 返回 `invalid_argument`，故障码 `invalid_profile`，`admitted() == false` |
| `0x6060` 请求值为 `8` 但 `0x6061` 显示值不为 `8`（如 `0`、`1`）或回读无效 | `admit` 返回 `precondition_failed`，故障码 `mode_display_mismatch`，拒绝用请求值代替显示值 |
| 先前已准入的 `Cia402StaticPdoMapper` 再次调用 `admit` 传入失配从站回读 | 旧准入状态当即清除（`admitted() == false`），后续 `unpack_tx` / `pack_rx` 全部拒绝 |

## 4. 验收指标

| 测试入口 | 独立判据 |
|---|---|
| 拓扑自检与手册双样例 | 核对 F2 `6/6` 字节样例与 SV660N 手册 p.417 `0x1702/1B02`（`19/25` 字节）正例准入通过；条目重叠、字节总长不闭合、非字节对齐、缺必需对象、缺 `0x6061` 来源（如把 `0x1701/1B01` 配成要求在线 PDO 模式回读）全部拒绝并保持 `config_version` 可回读 |
| 七类不匹配注入拒绝 | 在已通过的正例上逐一单点注入产品码冲突（`0x000C0108` vs `0x000C010D`）、厂商号错误、修订越界、DC 周期非 `1,000,000` ns、齿轮比/极性与 `scale` 不符、PDO 顺序/位宽/偏移篡改、`0x6060=8` 而 `0x6061=1`，全部返回对应 `Cia402MappingFault` 且 `pack_rx` 拒绝写出 |
| 端到端离线闭环与零分配 | 将 `Cia402StaticPdoMapper`（`19/25` 字节映射）与 `Cia402AxisCoordinator`（`KB-115`）、`compare_pdo_traces`（`F2`）串联执行完整使能对齐与正反向步进，字节向量核对无误；纳入 `cmake/rt_safety_scan.cmake`（41 文件）与 `plcopen_core_a2_alloc_guard` 冻结周期零分配 |

## 5. 范围外

| 暂缓 | 原因 |
|---|---|
| 锁定某一汇川具体订货号的真机默认配置文件 | 须待维护者取得目标设备完整订货号、`0x1009/100A` 软硬件版本、官方配套 ESI 文件哈希及实机 `0x1018` 回读后另行定型 |
| 在线 SDO 写 `0x1C12/1C13` 动态重映射与多从站菊花链拓扑编排 | 首期单轴固定静态映射优先；总线 SDO 通信时序与多轴拓扑归 `plcopen-fieldbus` 后续阶段 |

## 6. 实现记录（2026-12-13，KB-117）

- 公开生产头 [`core/adapters/cia402_static_mapping.h`](../../core/adapters/cia402_static_mapping.h) 已落地 `Cia402StaticDriveProfile`、`Cia402SlaveReadback`、`validate_drive_profile`、`verify_static_drive_admission` 与门控编解码器 `Cia402StaticPdoMapper`，生产代码零内置厂商默认产品码。
- 定向验收测试 [`core/test/cia402_static_mapping_tests.cpp`](../../core/test/cia402_static_mapping_tests.cpp)（`plcopen_core_cia402_static_mapping_tests`）覆盖 F2 `6/6` 字节与 SV660N 手册 `0x1702/0x1B02`（`19/25` 字节）双正例、`0x1701/0x1B01` 缺在线 `0x6061` 拒绝、七类不匹配单点注入（含 `0x000C0108` vs `0x000C010D` 产品码冲突与 `0x6060=8`/`0x6061=1` 冒充）及端到端离线闭环；冻结窗口零分配验证已并入 [`core/test/a2_alloc_guard_tests.cpp`](../../core/test/a2_alloc_guard_tests.cpp)。
