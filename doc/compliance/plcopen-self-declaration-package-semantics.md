# #3a PLCopen 零成本自声明机读合规包与跨权威防漂移门禁语义矩阵

> 状态：**已批准（2026-12-14，维护者授权推进计划与当前承诺纯软件阶段，覆盖 ROADMAP §12 与商用证据总账 #3a 零成本自声明机读合规包）**。
> 接续 [PLCopen 全面合规审计](plcopen-conformance-audit.md)（`P-Part1-BIO` 与 §2 自声明程序核实）、[Part 1/2 C4 语义清零](part1-c4-semantics.md)（`KB-079`）、[Part 4 条款审计](plcopen-part4-clause-audit.md)（`KB-078`）、[Part 5 标准合同](part5-c5-semantics.md)（`KB-080`）、[ST-L2c 全集绑定](st-l2c-semantics.md) 与 [商用级八项证据总账](commercial-gate-evidence.md) 第 3 项（`#3a` / `#3b` 分级）。
> 目标是在不触碰任何付费会员/外部签署流程（`#3b`）且不夸大任何部分/未实现条款的前提下，闭合并交叉校验 Part 1 v2.0 附录 B3 全部 `43` 条款（`45` 个独立 FB，`235 B + 297 E = 532` 引脚）的逐引脚 `Supported` 与证据/边界声明，统一汇总 Part 1/2、Part 4、Part 5、IEC 61131-3 基础块、数据类型替代规则、项目 `V` 级扩展与显式排除集，生成可复验的未签署供应商自声明机读包并接入默认 CTest 防漂移门禁。

## 1. 定位与不变量

| 边界 | 不变量 |
|---|---|
| 零运行时改动与向后兼容 | 仅操作 `doc/compliance/`、`cmake/generate_part1_io_matrix.cmake`、`tools/` 与测试注册；`core/` 全部 C++ 生产源码、已生成 ST 绑定头（`core/st/generated/mc_pins.h`、`st_binding_*.h`）及 18 份黄金回放夹具逐字节不变 |
| 诚实声明与 `#3a`/`#3b` 硬隔离 | 所有生成产物首屏显式声明“本包为 `#3a` 未签署供应商工程自声明与机读测试证据，不代表 `#3b` PLCopen 官方复核批准、会员资格或 Motion Control Logo 授权”；商用总账 `#3` 总状态保持 `未关闭`（维持 `4/8` 关闭口径，绝不冒充 `5/8`） |

## 2. 决策点与测试入口

| 编号 | 行为提案 | 理由 |
|---|---|---|
| D1 Part 1 附录 B3 逐引脚 `B`/`E` 声明闭合（`P-Part1-BIO`） | 在 [`plcopen-motion-part1-io.yml`](plcopen-motion-part1-io.yml) 为全部 `43` 条规范条目（展开 `45` 个独立 FB，`235 B + 297 E = 532` 引脚）补齐 `support: Yes\|No` 与 `evidence: '...'`（复用 `tools/generate_st_binding_pin_catalog.py` 既有兼容语法），并同步升级 [`cmake/generate_part1_io_matrix.cmake`](../../cmake/generate_part1_io_matrix.cmake) 渲染 [`generated/plcopen-motion-part1-io.md`](generated/plcopen-motion-part1-io.md) 的 `Supported` 与 `Comments` 列且强制校验 `B` 级引脚必须为 `Yes`。按 C++ 真实行为逐条核定：`235/235` `B` 级引脚为 `Yes`；`297` 个 `E` 级引脚中 `295` 个为 `Yes`（如实注明 `MC_TorqueControl.BufferMode` 仅 `aborting`、`MC_CamTableSelect.ExecutionMode` 仅 `immediately`、`MC_CamIn.StartMode` 拒绝 `ramp_in`、`MC_TouchProbe` 扫描周期软件捕获等边界），仅暴露字段而运行期未消费的 `2` 个 `E` 级引脚（`MC_AccelerationProfile.ContinuousUpdate` 与 `MC_AccelerationProfile.BufferMode`）如实标为 `No` | 关闭 `plcopen-conformance-audit.md` §6 第 2 项 `P-Part1-BIO`，杜绝“字段存在即标支持”的虚报 |
| D2 跨权威交叉核验与自声明生成器 | 新增纯 Python 标准库工具 `tools/generate_plcopen_self_declaration.py`（默认 `--check` 零漂移校验，`--write` 更新生成物），一次性交叉核对 7 份仓内权威源：`plcopen-motion-part1-io.yml`（`43` 条款/`45` FB、`532` 引脚）、`plcopen-motion-v2-function-blocks.yml`、`plcopen-motion-part4-io.yml` + `plcopen-part4-clause-audit.md`（`68` FB、`386 B + 371 E = 757` 引脚，保留逐块 `✅ 已承接` vs `⚠️ 部分/偏差` 审计结论并单独标注 `9` 个 `E` 级 `adapter: constant` 常量引脚）、`plcopen-motion-part5-io.yml`（`11` FB、`45 B + 102 E = 147` 引脚）、`iec-basic-fb-io.yml`（`10` FB、`40` 引脚）、`st-binding-fb-catalog.yml` + `st-binding-types.yml`（`134` FB、`49` 绑定类型、`3` 个 C++ 扩展块）以及 `generated/st-binding-fb-pins.yml` + `generated/st-binding-native-gaps.yml`（`1476/1476` 已解析引脚、`missing_adapters == 0`），同时核实引用的 `core/fb/*.h` 原生类定义与 `core/test/*.cpp` 测试文件在磁盘上真实存在 | 把分散在 Part 1/4/5、条款审计与 ST 绑定层的合规事实收拢为单一确定性一致性证明 |
| D3 双格式机读清单与供应商自声明卷宗 | 生成并入库两份确定性产物：① `doc/compliance/generated/plcopen-self-declaration-manifest.json`（`schema: plcopen-self-declaration-v1`，含未签署免责声明、C++ 与 ST 双层数据类型替代映射表、四大功能块集逐块 `B`/`E` 统计、原生 C++ 类、ST 绑定状态、条款符合度分级、`V` 级项目扩展清单、显式排除规范集与测试证据入口）；② `doc/compliance/generated/plcopen-self-declaration-package.md`（按 PLCopen Part 1 附录 B 结构排版的可审阅自声明卷宗，待 `#3b` 触发时供维护者复核签署） | 同时满足自动化合规审计（JSON）与未来向 PLCopen 提交前的人工审阅（Markdown） |
| D4 默认 CTest 防漂移与篡改拒绝测试 | 新增 `tools/test_plcopen_self_declaration.py` 并在 `core/CMakeLists.txt`（`Python3_Interpreter_FOUND`）注册默认 CTest `plcopen_self_declaration_tests`：验证仓内 `--check` 零差异通过，并在隔离临时副本中构造多类篡改反例（`B` 级引脚改为 `No`、ST 适配器出现未解析缺口、Part 4 审计表出现未知/非法状态符号、原生头或测试证据路径缺失、生成文件手工篡改漂移）断言全部非零拒绝 | 符合 `AGENTS.md` 进程内/受控临时目录测试安全红线，防止后续修改导致声明与代码悄然漂移 |
| D5 商用证据总账与全局状态同步 | 更新 [`commercial-gate-evidence.md`](commercial-gate-evidence.md) 第 3 项，登记 `#3a` 零成本自声明机读包与防漂移门禁已就绪（附复验命令），明确 `#3` 整体仍为 `未关闭`（等待 `#3b` 会员确认、维护者签署与 PLCopen 官方提交审批）；同步 `plcopen-conformance-audit.md`、`known-boundaries.md`（`KB-123`）、`CHANGELOG.md`、`ROADMAP.md` 与 `STATUS.md` | 保持合规账本透明、可复验且边界清晰 |

## 3. 拒绝与退化

| 条件 | 结果 |
|---|---|
| 任一声明 `Supported = Yes` 的功能块存在 `class: B` 引脚缺失或 `support: No` | 生成器与 `generate_part1_io_matrix.cmake` 立即报错退出（非零退出码），拒绝产出伪合规表 |
| `generated/st-binding-native-gaps.yml` 中 `missing_adapters != 0`、`st-binding-fb-pins.yml` 存在 `unresolved` 引脚，或总计数偏离 `134` FB / `1476` 引脚 | `--check` / `--write` 报跨权威不一致错误并返回退出码 `1` |
| Part 4 条款审计表出现 `{✅, ⚠️}` 之外的未知/非法状态符号、生成产物被手工篡改漂移，或 `core/fb/*.h` / `core/test/*.cpp` 证据载体不存在 | `--check` / `--write` 报非法审计符号、漂移或断链错误并返回退出码 `1`（注：条款审计表本身即单一权威源，生成器校验其合法符号集与生成物一致，不另设独立硬编码白名单） |
| 入库生成文件与权威源重算结果存在任一字节差异，或传入非法 CLI 参数 | `--check` 报告具体漂移文件并返回退出码 `1`（非法 CLI 参数返回 `2`） |

## 4. 验收指标

| 测试入口 | 独立判据 |
|---|---|
| 既有 CMake 合规生成门 | `cmake -P cmake/generate_part1_part2_matrix.cmake`、`cmake -P cmake/generate_part1_io_matrix.cmake`、`cmake -P cmake/generate_part5_io_matrix.cmake` 与 `ctest -R plcopen_core_st_binding_fb_catalog_check` 全部零差异通过，且 `core/st/generated/mc_pins.h` 零改动 |
| 自声明防漂移与反例单测 | `plcopen_self_declaration_tests` 覆盖仓内 `--check` 幂等性与 ≥ 5 类隔离篡改反例，Windows 与 WSL2 Linux 双端通过 |
| 全仓门禁一致性 | Windows Debug 全量 CTest `126/126`、RT 静态扫描 `43` 文件、黄金回放 `18` 份（`2409` 样本）与文档相对链接校验全部通过 |

## 5. 范围外

| 暂缓 | 原因 |
|---|---|
| PLCopen 会员资格咨询/缴费、供应商法人签署、向 PLCopen 官方提交审批及 Motion Control Logo 使用（`#3b`） | 属 `CLAUDE.md` 人专属对外法律/商务承诺与外部机构流程，仅在商业赞助、联合开发或资助触发后由维护者执行 |
| Part 4 `⚠️` 条款剩余标准引用/动态组合扩展、Part 6 流体动力（`0/5` FB）、PLCopen OOP 接口族与 Safety/SafeMotion | 已有明确产品范围与 VISION 硬门控，在自声明卷宗中如实单列为 `partial` 或 `excluded`，绝不伪造兼容壳 |

## 6. 实现记录（2026-12-14，KB-123）

- **交付物**：
  1. 补齐 [`plcopen-motion-part1-io.yml`](plcopen-motion-part1-io.yml) 全部 `43` 条规范条目（`45` 个独立 FB，`235 B + 297 E = 532` 引脚）的 `support` 与 `evidence` 字段，并升级 [`cmake/generate_part1_io_matrix.cmake`](../../cmake/generate_part1_io_matrix.cmake) 同步生成 [`generated/plcopen-motion-part1-io.md`](generated/plcopen-motion-part1-io.md)（`235/235` `B` 级引脚 `Yes`、`295/297` `E` 级引脚 `Yes`、`MC_AccelerationProfile` 两个仅暴露绑定字段而未在运行期消费的 `E` 级引脚 `ContinuousUpdate` 与 `BufferMode` 如实标 `No`），同时保持 `core/st/generated/mc_pins.h` 与 ST 绑定生成头零字节变动；
  2. 新增跨 7 份权威源的纯标准库生成器与防漂移校验器 [`tools/generate_plcopen_self_declaration.py`](../../tools/generate_plcopen_self_declaration.py)（`--check` / `--write`），生成入库产物 [`generated/plcopen-self-declaration-manifest.json`](generated/plcopen-self-declaration-manifest.json) 与 [`generated/plcopen-self-declaration-package.md`](generated/plcopen-self-declaration-package.md)；
  3. 新增进程内防漂移与 6 类篡改拒绝测试 [`tools/test_plcopen_self_declaration.py`](../../tools/test_plcopen_self_declaration.py)，并在 [`core/CMakeLists.txt`](../../core/CMakeLists.txt) 注册默认 CTest `plcopen_self_declaration_tests`。
- **边界保持**：所有生成物首屏携带未签署 `#3a` 工程自声明免责声明；[`commercial-gate-evidence.md`](commercial-gate-evidence.md) 第 3 项总状态保持 `未关闭`（八项总账维持 `4/8` 关闭，不冒充 `#3b` 官方认证或 Logo 授权）。
