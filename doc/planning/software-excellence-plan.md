# 软件极致计划（Y/Z 系列，2026-07-06 立案）

> **活文档声明（2026-07-07 拷问后）**：本计划与难点账本是**参考资料**
> ——唯一的操作性活文档是 ROADMAP 里程碑表；批次收口只强制更新
> ROADMAP/STATUS/KB，本文只在复盘时修订（防计划表面积腐烂）。
>
> 性质：**候选批次清单**（复盘时定序），不是承诺——承诺看
> [ROADMAP](../../ROADMAP.md)。背景：`v1.0.0-alpha` 已作为历史实验预览
> 保留，当前 `v0.20.0` pre-1.0 候选已通过七组发布门禁；软件已立项
> 批次全部清零（KB-001~050）后，维护者定调"做到软件的极致"。
> 极致的定义按四条线各给可验证终点；每批仍走语义矩阵批准流程。

## 极致的可验证定义

| 线 | 终点标准 |
|----|---------|
| 算法质量（Y） | 声明的算法性妥协清零；与理论最优的差距**有度量**且收敛；关节/笛卡尔管线完全对称 |
| 标准完整（P） | Part 4 每个 FB 要么承接、要么显式声明不做——对照表零留白 |
| 工程证据（E） | ARM64 三平台 CI、clang-tidy 零 P0、变异分数进门禁、覆盖率 ≥90% |
| 采纳体验（Z） | `pip install pyplcopen` 五分钟数字孪生（PyPI publisher 与 tag 待维护者完成）；文档站可搜；C++ 包管理器可装 |

## 优先序（2026-07-07 维护者定调：先把 PLCopen 做好做扎实，其他领域自然继续）

> 当前主轴 = **PLCopen 域扎实化**：Y7 正确性修复 → P 系列标准面清零
> （Part 4 剩余 + Part 5 回零）→ 对抗性探测轮（组/FB 语义面系统扫描，
> KB-051 同族猎杀）→ **Y0 oracle（先立标尺）→ Y2 完整 OTG →
> Y4 定时同步（评审三关键，提入本里程碑）** → P 系列 → E 系列 →
> 收口 → Y3 TOPP。权威合同：algorithm-contracts.md。
> H/F/T 三轨的**设计资产已全部完成**（难点 T13-T29、ADR-0005/0006、
> H1 十二决策修订稿、快路径/oracle 设计）——设计不过期，实现在
> PLCopen 扎实化里程碑收口后自然接续。

## 三轨设计资产（2026-07-06 完成，实现待命）

> "现在人形机器人是真的非常重要的时候，务必优先；EtherCAT 这条要
> 走通；数字孪生我们都需要——都是软件层面上真正要解决的问题。"
> 以下三轨优先于 Y/P/Z/E 的默认序（Y7 正确性修复仍插队最前）。
>
> **规划先行（2026-07-06 维护者定调"先规划设计，不急写代码"）**：
> 难点分析 long-term-plan T13-T22、设计总图
> [priority-tracks-design](../design/core/priority-tracks-design.md)、
> 架构裁决 ADR-0005/0006 均 Accepted（0006 的 GPL 分发口径待人核验）。实现在里程碑接续时启动。

### H 轨：人形机器人（确定性关节执行层的补全）

| # | 批次 | 内容 | 缺口来源 |
|---|------|------|---------|
| H1 | **同步关节流组** | 解除 KB-035"不承诺关节间时间同步"：同组关节的带时间戳目标**批量提交、同拍生效**，跨关节相位一致性有承诺有验收；断流看门狗组级联动（一个关节断流的组级策略：全组受控停 vs 独立，显式语义） | 人形步态/全身控制的硬需求 |
| H2 | **数值 IK 兜底（已完成，2026-07-23，KB-089）** | 固定容量 DH/modified-DH `SerialChain`：数值雅可比 + 自适应 DLS + 关节限位 + 7DOF 零空间偏好；32 次上限、严格失败码与显式 best-effort 已交付。L5 位姿组仍限六轴 | 人形手臂全是 7DOF/偏置腕，解析 6R 接不住 |
| H3 | **动力学前馈（已完成并合入，2026-07-26，KB-094）** | 固定基座 1～8 关节 O(n) RNEA 重力/惯量/科氏纯前馈，独立 ABA/势能 oracle 与 48 关节预算硬门均已实现；CST 消费与安全监督仍归 T18 | RL 策略输出扭矩/力控接口 |
| H4 | 关节容量与预算档 | 流组 32→48+ 关节容量与 @1kHz 预算重测；组 MaxAxes 评估 | 全身 + 双手关节数 |

### F 轨：EtherCAT 跨平台接入

按[跨平台接入计划](ethercat-igh-work-breakdown.md)执行。虚拟从站、驱动选型调查与故障语义矩阵可先行，实际总线时序由台架验收。

| # | 批次 | 内容 |
|---|------|------|
| F1 | `plcopen-fieldbus` 独立工程 | Windows / Linux 优先共用 SOEM，复用 Servo 与 CiA402 接口。核验主站及网卡驱动的使用和分发条件 |
| F2 | 虚拟从站 CI | 两端用同一组输入逐拍比较 PDO 字节、状态转换和错误码，覆盖非零初始位置、使能确认、反馈拒绝与重连 |
| F3 | 汇川首款驱动适配 | 依据具体型号、固件手册和 ESI 核实 CSP、1 ms 同步周期、对象字典、反馈更新与硬件锁存能力 |

### T 轨：数字孪生三件套

| # | 批次 | 内容 |
|---|------|------|
| T1 | pip wheel（原 Z1） | pyplcopen 上 PyPI，cibuildwheel 三平台 |
| T2 | **MuJoCo 闭环孪生**（2026-07-06 升级） | 策略 → pyplcopen 流滤波 → MuJoCo 执行器（物理域，Menagerie 厂商参数模型用户侧下载不 vendor）→ 反馈回灌 → rerun 可视化；命令域由内核保真、物理域由 MuJoCo 承担、标定域声明真机专属。**独有主张：碰真机前把真实执行层放进仿真回路验证策略**（sim2real 鸿沟的执行层部分由此关闭） |
| T3 | 单位与配置层（原 Z2） | SI ↔ 每周期换算 + 机构参数配置结构 |
| Z0 | **冷用户测试（流程）** | 每次 T/Z 批收口后，干净环境模拟新用户从 README 走到跑通，失败即缺陷登记；首轮 Z0′ 已完成，后续由手动 `Cold User` workflow 与登记表持续执行 |

## Y 系列：算法（核心线）

> **单主路径原则（2026-07-07 评审定调）**：默认算法永远一条主路径
> ——严格 OTG/TOPP + 显式声明的 fallback（如快路径失败落全解），
> **不做用户可选算法菜单**；任何"可配置算法"提案先过此门。

| # | 批次 | 内容 | 域/预算处理 |
|---|------|------|------------|
| Y0 | **最优控制 oracle** | Pontryagin bang-bang 数值参照解算器进测试层，量化每个 OTG 解与理论最优的差距（趋势线指标） | 测试层，零运行时成本；**一切 Y 批的标尺，先做** |
| Y1 | 传送带/转台跟踪 | `MC_TrackConveyorBelt/RotaryTable`——机器人拾取闭环的最后一块标准板 | 周期路径新增有界跟踪项，随批预算门 |
| Y2 | OTG 补完整任意状态 | **补完整 state-to-state 形态**（评审定界）：非零目标加速度 at≠0、v0=vt=vmax 钉边界量化深潜、t_i≥0 epsilon 政策成声明项（钳零阈值+复验，附注 #2）；Ruckig 黑盒对照（ADR-0003）。整周期量化与 KB-050 两处妥协的撤销移交 Y4 cycle-exact| 规划域；声明变更走回放全流程；STREAM_METRICS 门看住单解耗时 |
| Y3 | reachability TOPP（两层，评审定界） | **第一层加速度级 TOPP-RA**：沿路径离散点递推可达/可控速度集（每点小 LP），速度/加速度/曲率/关节/笛卡尔限速统一进路径参数化（arXiv:1707.07239）；**第二层 jerk-aware 扩展**：状态 v → (v,a)。**先影子后换主**（附注 #3）：首次落地 = 窗口版 oracle 量化 excess_cycles，数字定去留；前置工程 = geom 路径导数合同（q_s/q_ss/q_sss 逐段解析）。**不做 clothoid/min-snap/MPC**；五次 Bezier blending 保留 | 规划域（允许 ms 级，周期路径只采样）；`window_replan_us` 基准指标，矩阵先声明预算 |
| Y4 | **solve_fixed_time 一等原语**（评审三关键之一；拱顶石——同步/cycle-exact 量化/流追赶/接管汇入同一求解，附注 #1）+ 拐角剖面化 | `T_sync = max(T_min[i])` 后逐轴 `solve_fixed_time(axis, T_sync)`——最优结构插入合法巡航/等待段或直接固定时长可行剖面；验收 duration==T_sync、终态 p/v/a ≤1e-9、全程在限（难点 T43）。相位同步变体、拐角内曲率约束变速穿越随批 | 周期路径零新增（仍是采样）；无此能力"全身同时到达"不成立 |
| Y5 | 笛卡尔管线对称收官 | 位姿组窗口化、任意空间弧平面、全圆/CENTER/RADIUS、twist 回读 | 沿用 KB-044 机制与门 |
| **Y7** | **组接管连续性修复**（KB-051/086/087/109，正确性级） | 公差管语义 v2.4：linear 与 plain joint-domain circular 已交付；Y7b2a 允许 plain Cartesian LINE 来源以真实成员输出历史接到 joint LINE/circular；**Y7b2b（KB-109，2026-12-01）已交付绑定 `kin::TranslationPathDifferential` 的 plain 绝对平移 Cartesian LINE 目标 $C^2$ 接管**。圆弧逐成员 residual、链式/端点复验及 connector 生命周期保持既有合同；Pose/6R、Cartesian ARC/chain、window、blending 与 dynamic PCS/tracking 保持显式排除 | 规划域；来源 bridge 不新增周期 IK，Y7b2b 运行期维持 1 IK/拍 |
| Y6 | 刚体动力学前馈（已并入 H3/KB-094） | 固定基座分链 RNEA 与独立 oracle 已由 H3 交付；不另建重复算法批次 | Release 6×8 实测 5.050µs，10µs 硬门；T18 扭矩消费另行批准 |

**性能纪律（写进每份 Y 矩阵验收表）**：平滑与最优性花规划域的钱；
周期路径每次花钱都过硬门（KB-044 先例）；6.6 反模式有效——不为
"先进"做无热点优化（现状：周期路径对 250µs 档占比 ~1-2%）。

## P 系列：PLCopen 标准面清零（2026-07-07 扩充为全 Part 对账）

- **Part 4 剩余 FB**：MC_GroupHome、MC_MoveDirectAbsolute/Relative、
  MC_GroupInterrupt/Continue、MC_GroupSetOverride、MC_PathSelect/
  MC_MovePath（路径表）、MC_SetKinTransform/MC_ReadCartesianTransform
  标准形态——逐块过矩阵；
- **Part 5 回零规程**（2026-07-07 维护者对账补入）：MC_StepAbsSwitch/
  MC_StepLimitSwitch/MC_StepRefPulse/MC_StepBlock 等标准回零步 FB
  ——现状仅 v0.x 承接的 home_direct 口径，标准规程面缺失；纯软件可
  验收（开关/脉冲信号经数字输入通道模拟）；
- **Part 3 用户指南**：非 FB 面——作为 Z3 文档站教程的场景组织参照；
- **显式门控**（进 VISION 解锁表）：Part 6 液压扩展（等行业信号）、
  PLCopen Safety FB 族（无认证的安全 FB 实现价值存疑，边界同商用级
  #8）、PLCopen XML/TC6（随层 4 编辑器）、SFC（随 ST/层 2）。

做不做都要显式（承接或声明/门控），终点是全 Part 对照零留白。

## Z 系列：采纳（门廊，不装修想象中的房间）

> Z1/Z3 起步细案见 [signal-channel-plan](signal-channel-plan.md)——拷问后拉进当前里程碑并行项 4b。

| # | 批次 | 内容 | 状态 |
|---|------|------|------|
| Z1 | **pip wheel** | pyplcopen 上 PyPI（cibuildwheel 三平台）+ "5 分钟数字孪生" notebook——第一个外部用户信号的最短路径 | **仓库交付完成（2026-07-22）**：`0.20.0` 三平台 wheels/sdist 已发布；notebook 与无 Jupyter smoke 门已接入 |
| Z2 | 单位与配置层 | SI ↔ 每周期换算辅助 + 轴/组配置结构（拆掉"每周期单位"这堵新人墙，核心约定不变） | **仓库交付完成（2026-07-22）**：`CycleConfig` + `AxisSiConfig`/`GroupSiConfig` 提供 C++/Python 加载域入口，1/4 kHz 等价与原子拒绝有回归测试；新增配置随下个获授权版本发布 |
| Z3 | 文档站 | 三条用户旅程 ×30 分钟教程、API 参考、算法白皮书（矩阵内容可读化） | **仓库交付完成（2026-07-22）**：Python/C++/ST 三条可执行旅程、Doxygen API 与 strict 文档门；算法白盒保留为参考页 |
| Z4 | C++ 包管理 | vcpkg + Conan 消费入口；中央 registry 收录由外部审核裁决 | **仓库交付完成（2026-07-22）**：Conan 2 `test_package`、vcpkg overlay port、CI 消费门及中央提交资产齐备；不冒充 ConanCenter/vcpkg 已收录 |
| Z5 | 诊断体验 | ErrorCode → 文本+排查提示；trace 可视化 | **仓库交付完成（2026-07-22）**：逐码结构化提示与 Python 入口、`PLCT v1` 单文件 HTML/SVG 导出及工具测试 |

**克制条款**：Z 只做无论谁来都需要的门廊；更深的 API 重设计等第一批
真实用户反馈（与 VISION 解锁纪律同源）。G-code/ST 仍属 Phase D 门控，
不进本计划。

## 已完成：L 系列 IEC 61131-3 语言层（2026-07-18 收口）

> 定位：PLCopen 扎实化收口后的里程碑主项。裁决：自研（MatIEC
> 仅作黑盒 oracle，ADR-0003 模式）；设计见
> [st-runtime-design](../design/core/st-runtime-design.md)；难点
> T30-T39 已全量识别。IL 显式不做；在线变更显式远期。
>
> **两条拷问结论（2026-07-07）**：① L 系列推进的是 VISION 层 1-2 的
> 身份完整性，对商用级八项硬指标零贡献——账目如实；② "完整级别" =
> **61131-3 自己的特性表机制**：我们声明支持的 feature table + 对
> 声明的逐条一致性（连 CODESYS 都非全实现），否则 L 系列无收口。

| # | 批次 | 内容 | 难点映射 |
|---|------|------|---------|
| L0 | ST 子集 + VM 地基 | **已交付（2026-07-11，KB-069）**：表达式/控制流/基本类型/VAR/直调 FB 面（basic.h 十 FB，MC_* 归 L2）；字节码 VM（零分配/指令预算看门狗）；确定性代码生成（跨平台锚点哈希门）；解析器自始容错（T40，增量接口形态留位） | T30/T37/T40 |
| L1 | 类型系统全量 | **已交付**：标量、枚举、子范围、聚合、STRING/WSTRING 与日期时间族 | T32 |
| L2 | POU 与实例模型 | **已交付**：FUNCTION/FB/PROGRAM、IN_OUT、EN/ENO 与 134 FB/1476 pins Bind Complete | T34 |
| L3 | 进程映像子系统 | **已交付**：%I/%Q/%M、扫描边界双缓冲、RETAIN/PERSISTENT、force | T33 |
| L4 | 标准函数/FB 库全量 | **已交付**：51 个固定标准函数与精确预算 | T31 |
| L5 | 任务模型 v1 | **已交付**：CONFIGURATION/RESOURCE、多周期/事件任务、看门狗与恢复 | T35 |
| L6 | SFC 执行语义 | **已交付**：文本 SFC、分支/汇合、九限定符与不安全网络诊断 | T36 |
| L7 | 调试监控面 | **已交付**：seqlock 监控、force、断点/单步/trace | T38 |
| L∀ | 一致性验证体系 | **已交付**：十二集合相等、feature-set `pending=0`、跨平台完成态门 | T39 |

## D 系列：开发者工具面（2026-07-07 立案，骑在 L 系列与 trace 资产上）

| # | 批次 | 内容 | 前置 |
|---|------|------|------|
| D1 | LSP + VS Code 扩展 | **已完成并合入（2026-07-24，KB-092）**：权威 C++ POU 工具索引 + 零第三方 Python stdio LSP + trusted-workspace 官方 VS Code client；固定 lock/许可证证据、本地 VSIX、双平台 workflow 与双语指南已落地；PR #26 及合并后 Windows/Linux/Language Tools/Twin/Documentation 五门全绿，不做跨文件 IDE 或未经授权的公共发布 | L0-L2（T40 容错前端为 L0 内置要求） |
| D2 | WASM Playground | 内核 + ST + 孪生可视化编译到浏览器——零安装试用/教学（采纳核弹：零依赖内核的独有能力） | L0 + T2；CI 先锁 wasm32 编译目标（T41） |
| D3 | 调试示波器 | **已完成并上线（2026-07-24，KB-091）**：`PLCT v1` 在线模式、触发窗口冻结、HTML/CSV 与可选 Rerun 渲染；RT 侧只发布 SPSC，不做文件 I/O；PR #23 与合并后四条主线工作流全绿 | X4 资产（T42） |

**仍门控**（VISION 层 4/5 原判不变，LSP/Web 地基降低未来解锁成本）：
LD/FBD/SFC 图形画布、HMI、TC6-XML 工程交换、cam 表图形编辑器。

## E 系列：工程证据（快批，可随时插队；2026-07-07 细案）

| # | 项 | 方案 | 门 |
|---|-----|------|-----|
| E1 | ARM64 CI | ubuntu runner + aarch64-linux-gnu 交叉编译全量目标 + qemu-user 跑非基准测试子集（基准数字无意义不跑） | 编译零错 + 子集全绿 |
| E2 | clang-tidy | 配置 `.clang-tidy`（bugprone-*/clang-analyzer-*/performance-* 为错误级；readability 类仅警告）；CI 对 core/ 增量执行 | 错误级零违例 |
| E3 | 变异分数门 | 既有周任务管线加阈值：抽查模块变异分数 ≥70%（ai-collaboration §5 既定健康线）失败即红 | ≥70% |
| E4 | 覆盖率 90% | 现状 ≥85%；按模块补盲区（探测轮发现的格子优先），门槛升至 90% | ≥90% |


## 计划补遗（2026-07-12 维护者指令盘点：挂号缺失的软件项）

> 触发：维护者问"还有什么软件方面的相关工作需要更新到计划里"。以下
> 均为**已存在的声明边界/开放项但此前无批次挂号**的软件工作，纳入
> 候选池；排序仍由复盘/维护者定。

| # | 批次 | 内容 | 来源/前置 |
|---|------|------|----------|
| Y7b | 组接管扩展 | **Y7b1/Y7b2a/Y7b2b 全部交付（KB-086/087/109）**：Y7b1 circular 与 Y7b2a plain Cartesian LINE 来源桥接已于 2026-07-21 完成；2026-07-21 早期固定 fraction A 与 B v0 `K=6` 方案的历史 NO-GO 结论及 B 路线 7 道硬门已由 2026-12-01 的 Math-Max Step 5（`KB-109`，[cartesian-target-takeover-semantics.md](../compliance/cartesian-target-takeover-semantics.md)）全面闭合——已显式绑定可选 `TranslationPathDifferential` 的 plain 绝对平移直线目标支持 $C^2$ 连续接管，未绑定旧插件继续 rest-start 逐位不变，Pose/ARC/window/dynamic PCS 显式划出 | KB-051/086/087/109；[Y7b1 计划](y7b1-circular-takeover-plan.md)；[历史 Y7b2 调研](y7b2-cartesian-takeover-plan.md)；[Y7b2b 规范](../compliance/cartesian-target-takeover-semantics.md) |
| Y4b | 组同步切换 | **已完成（2026-07-22，KB-088）**：向量接管 connector 的多成员 residual 以 `T_sync=max(T_min[i])` 逐轴 fixed-time 重解，同拍汇入既有共享标量路径；不改 MoveDirect 非协调语义、steady-state 组路径律或 GroupStop 独立制动合同 | [Y4b 语义矩阵](../compliance/group-synchronized-switch-semantics.md)与[实现记录](y4b-group-sync-switch-implementation-notes.md) |
| Y3′ | TOPP-RA 影子→换主裁决批 | 影子模式 excess_cycles 数据积累后的主路径采用裁决 + 独立门禁（含回放声明变更评估） | 算法评审终局"先影子后换主"；数据驱动，非日历驱动 |
| X5 | executor IPC 形态验证 | **完成（2026-07-22）**：保留 ADR-0007 进程内承诺环，在 `Servo` 边界交付固定 ABI setpoint/feedback SPSC + 状态双缓冲；owner 映射期不可转让，默认纯内存门、Windows/Linux 显式进程对拍与 Linux TSan 本地及 [Core Nightly](https://github.com/lusipad/plcopen/actions/runs/29873304328) 远端均通过 | ADR-0006/0007 显式开放项；**F 轨（EtherCAT IPC 形态）的真正软件前置** |
| E5 | 基准趋势管线（**CI 常驻**） | **完成（2026-07-22）**：基准数字（OTG excess_cycles vs 自有 oracle、ST 每指令成本、cartesian_ik_us、窗口重规划耗时）统一入趋势：历史留存 + report-only 退化比对；远端 bootstrap 与 [真实 base/head 比较](https://github.com/lusipad/plcopen/actions/runs/29874743112/job/88782685662) 均通过。**CI 只测我们自己**——零外部依赖是信任边界（不执行或下载别人的 benchmark） | Y0"基线入趋势"与 ST 5.9"入趋势"的基础设施补课 |
| E6 | 竞品对拍报告（**手动批次，不进 CI**） | 与 Intel RTmotion（Apache 2.0，可编译）黑盒对拍：算法质量（相对自有 oracle 的 excess_cycles 三路对照）/ 性能（规划耗时、内存、体积）/ 语义合规（逐周期 setpoint 对拍）。**先跑 30 分钟探针**（接口能否对齐、哪些域对不上），探针决定是否值得做。**三条铁律**：① 可能会输，输了如实发（"我们在 X 域慢 15%，原因 Y，修复计划 Z"比赢更建立信任）；② 没有对手的能力（Part 4）只列清单，**不宣称胜出**——没得比不叫赢；③ Beckhoff/CODESYS 闭源不可编译对拍，只能做公开规格对照，黑盒对照需 EULA 人工核验（多数商业 EULA 禁止发布 benchmark，**属人专属**） | 2026-07-12 维护者定调"不能盲目号称自己赢了"；对拍报告本身是最强推广内容 |
| Z0′ | 冷用户测试首轮 | **已完成（2026-07-22）**：只从公开 README/文档站/PyPI 出发，Linux CPython 3.13 binary wheel、Windows CPython 3.14 sdist 回退与 Python 指南五组示例均跑通；修正 3.14 本地编译提示与 SI 示例停稳后零速回读 | [实施记录](z0-cold-user-test-implementation-notes.md) |
| Z3′ | 文档站内容批 | **已完成（2026-07-22）**：Python/C++/ST 三条 30 分钟旅程均由可执行示例支撑，ST 直驱 `MC_Power`/`MC_MoveAbsolute` 已接安装消费者门 | Z3 DoD 余量 + L 系列联动 |

语言层侧的补遗（pyplcopen ST 暴露、语言层对抗探测轮、st 模块入变异
抽查、覆盖盲区盘点）挂在 [l-series-work-breakdown](l-series-work-breakdown.md)
并行项表。

## R 系列：真硬件机器人化（2026-07-12 立案，锚定 LeRobot 生态）

> 目的：把"零真机公里数"清零——这是当前所有优势无法变现的唯一堵点
> （深度已够，缺的是"被看见"）。**锚定依据是活跃度实测**，非直觉：
> LeRobot 25.7k stars / 每日提交；SO-ARM100 6.8k stars（LeRobot 标配臂，
> 飞特 STS3215 舵机）；SimpleFOC 2.9k stars 活跃。
> **反面教训（同日自纠）**：曾把 `kubabuda/ecat_servo` 的 CiA402 需求
> issue 当"公开真实需求"——该仓 **2024-02 后停更 2.5 年**，属弱信号。
> 生态选型必须查活跃度数据，不能凭印象。

| # | 批次 | 内容 | 成本 | 依据强度 |
|---|------|------|------|---------|
| R1 | 飞特总线舵机 adapter | SCS/STS 半双工串口协议自研（出处零风险）+ `adapters::Servo` 窄接口对接；**低速档语义矩阵**：50-100Hz 周期口径、丢包/超时/死区语义显式声明——**不许冒充工业实时** | ¥200（单舵机验协议） | 强 |
| R2 | SO-ARM100 六轴 demo | B9 流驱动六轴 + MuJoCo so_arm100 孪生对拍 + **对比视频**（同一台臂：naive 直控 vs 过 plcopen 内核——抖/冲击/超调 vs 丝滑/可预测/ST 可编程） | ¥800（臂套件） | 强 |
| R3 | LeRobot 集成层 + 参考设计 | 作为 LeRobot 确定性执行层后端；BOM + 打印件 + 组装指南全公开（**别人能复刻，复刻的人就是采纳者**） | 0 | 强 |
| R4 | SimpleFOC/ODrive + CiA402 桥（**假设待验证**） | 复用既有 CiA402 状态机（KB-040）；"开源驱动器缺工业语义"缺口可能真实但**证据弱**——等真实用户问起再做 | ¥300-500 | **弱** |

**诚实边界（写进每份 R 矩阵与每条对外内容）**：总线舵机 ≠ 工业伺服
（无力矩闭环、有死区、毫米级精度、50-100Hz）——**不关商用八项 #1
任何一格**。它买到的是：真硬件公里数、串口丢包/延迟/死区这些仿真里
学不到的课、可发布的真臂形象、LeRobot 生态门票。
**人形**：不造整机（机械设计非我们能力，AI 零杠杆）——腿在 MuJoCo
仿真（Menagerie 有 G1 模型），手在桌上真臂，执行层两边同一个内核；
真人形整机等灯塔（人形公司拿他们的机器人来，我们出执行层）。

## 里程碑方案索引（2026-07-07 全部起草）

| 项 | 方案文档 | 状态 |
|----|---------|------|
| Y7/Y7b1/Y7b2a/Y7b2b 组接管 | [group-takeover-semantics.md](../compliance/group-takeover-semantics.md) / [Cartesian 来源矩阵](../compliance/cartesian-takeover-semantics.md) / [Y7b2b 目标矩阵](../compliance/cartesian-target-takeover-semantics.md) | **全部交付（KB-051/086/087/109）**：linear + joint-domain circular + plain Cartesian LINE 来源桥接 + 显式绑定 `TranslationPathDifferential` 的 plain 绝对 translational Cartesian LINE 目标 $C^2$ 接管均已批准并交付（取代 2026-07-21 早期固定 fraction / v0 `K=6` 历史 NO-GO 草案；未绑定旧插件保持 rest-start，Pose/6R/ARC/window/dynamic PCS 显式划出） |
| P-Part5 回零 | [part5-homing-semantics.md](../compliance/part5-homing-semantics.md) | **已批准并交付**（25 测试） |
| P-Part4 管理组 | [part4-management-semantics.md](../compliance/part4-management-semantics.md) | **已批准并交付**（27 测试） |
| P-Part4 路径表/变换（第二批） | [part4-pathtable-semantics.md](../compliance/part4-pathtable-semantics.md) | **已批准并交付**（24 测试） |
| Z1～Z5 信号通道与采纳面 | [signal-channel-plan.md](signal-channel-plan.md) / [收口计划](z-series-completion-plan.md) | **仓库交付完成（2026-07-22）**；Z0 持续执行，Z4 外部收录等待上游审核 |
| 对抗性探测轮 | `.claude/skills/plcopen-adversarial-probe` | 已固化为技能 |
| **算法合同集（权威）** | [algorithm-contracts.md](../design/core/algorithm-contracts.md) | **已批准**（2026-07-07 维护者裁决，六合同 + 落地顺序） |
| Y0 oracle | [otg-oracle-design.md](../design/core/otg-oracle-design.md) | 设计已备（测试层免批） |
| ST 运行时 | [st-runtime-design.md](../design/core/st-runtime-design.md) | 已按选项 A 完成 L0-L7 与 L∀ 收口 |

## 当前推荐起手（2026-07-21 重基线）

P0 已由 `17932de` 完成，Windows/Linux 远端全绿。**P1 CI 时长恢复**已由
`0195739` 将 11 项 fuzz 分流到原生 Nightly，再由 `7336379` 将全量 81 TU
`clang-tidy` 改为 8 路并行并远端复验：ARM/QEMU 测试 28:40 → 4:57，
E2 22:17 → 10:31，Linux 总时长 27:59 → 16:46。`805a363` 随后完成
[A1 浮点数值语义合同](../design/core/floating-point-semantics.md)，严格选项、
运行值测试及 Windows/Linux/ARM64/三平台 Wheels 证据均已闭合。A2 T30
WCET 软件度量随后完成 87-opcode 成本表、无分配报告与环境化 Release
观测；G1 又完成贡献、决策/继任和 ST 安全边界公开。X5 于 2026-07-21
完成 `Servo` 边界固定 ABI IPC、不可转让 owner、整帧非有限值拒绝、
Windows/Linux 父子进程与 Linux TSan 本地证据；[Core Nightly](https://github.com/lusipad/plcopen/actions/runs/29873304328)
又以 9/9 job 全绿完成两平台进程与 TSan 远端复验。E5 基准趋势管线的
软件实现于 2026-07-21 完成：OTG 完整样本账、ST 混合指令成本、笛卡尔 IK
与 64 段窗口重规划进入同机 base/head 成对门和 90 天 JSON 历史；本地
自对拍已通过，[主干 Linux CI](https://github.com/lusipad/plcopen/actions/runs/29873287478)
完成首次 bootstrap，[PR #9](https://github.com/lusipad/plcopen/actions/runs/29874743112/job/88782685662)
又以 `mode=compare`、`verdict=pass` 完成真实远端比较。
AxisGroup 第 1-5 批 connector、joint look-ahead、Cartesian path/window、
frame/pose/kinematics 与 MoveDirect lifecycle/path 已于 2026-07-21 全部完成；
共享调度边界按设计保留。Y7b1 随后关闭 joint-domain circular 接管，Y7b2a
又关闭 plain Cartesian LINE 来源到 joint LINE/circular 的断崖。

## 5 步数学极致化（Math-Max）封顶序（2026-11-28 维护者批准定序）

在进入大规模硬件/总线适配前，先将纯数学与控制算子层做到理论封顶，再以窄接口注入物理硬件：

1. ✅ **Step 1：`T28` 反馈通道毒性防线（`KB-105`，已完成）**：`bridge_feedback` 整帧原子拒收 + 零分配 `adapters::FeedbackGuard`。
2. ✅ **Step 2：`KB-059` 全曲线严格弧长重参数化 + `Y3′` TOPP-RA 曲率感知离散周期执行器（`KB-106`，已完成）**：Gauss-Legendre 65 点弧长表 + 有界 2 步 Newton 反演 + 含向心项全周期验证的离散 TOPP 执行器。
3. ✅ **Step 3：`Y5` 三维笛卡尔几何（任意平面圆弧 / `CENTER` / `RADIUS`）+ 6–8 轴位姿前瞻窗口 + Spatial Twist 回读 + L5 7DOF 接入 + `KB-054` 欧氏归一化（`KB-107`，已完成，Codex `gpt-6-astra` 签发 `APPROVE`）**。
4. ✅ **Step 4：`T6 + T11` 控制物理纯数学算子化（`KB-108`，已完成）**：主从同步 $\alpha\text{-}\beta\text{-}\gamma$ PLL 零滞后跟踪滤波器 + 精确离散正权 ZV/ZVD/ZVDD/EI 抑振输入整形卷积算子 + 螺距/反向间隙平滑映射算子。
5. ✅ **Step 5：`Y7b2b` 笛卡尔微分流形 $C^2$ 连续 `Aborting` 接管（`KB-109`，已完成）**：可选伴生解析微分 `TranslationPathDifferential`（闭式 $q_s, q_{ss}$、全局界 `line_derivative_bounds()` 与零 FD `forward_velocity()`）+ 离线训练集 Pareto 锁定的 `K=6` 模板集 + 精确 Rolle/Peano 核证明 + `AxisGroup` 原子暂存与全生命周期安全包络集成（详见 [cartesian-target-takeover-semantics.md](../compliance/cartesian-target-takeover-semantics.md)）。

ADR-0006 许可证核验与 `S1a` 桌面最小台决策完成后，F 轨 `F1→F2→F3` 接续；其余 Y/D/E/R 候选仍由 ROADMAP 复盘定序。

---

*创建：2026-07-06。复盘时定序后，当期批次进 ROADMAP 里程碑表；
本文件只增删候选，不承载现状（现状看 STATUS.md）。*
