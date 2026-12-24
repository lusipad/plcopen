# ROADMAP

本文档只回答一件事：**当下承诺在做什么**。现状看 [STATUS.md](STATUS.md)，
长期方向看 [VISION.md](VISION.md)，战略与拆解看
[doc/planning/](doc/planning/README.md)，历史里程碑（v0.2 → v0.11 全部
sprint 记录）在 [doc/archive/roadmap-history.md](doc/archive/roadmap-history.md)。

## 当前承诺（2026-12-24，唯一优先级声明）

优先级只在本节声明一次，下列各节只承载明细，不再各自宣称"当前/最高"：

1. **P0 v0.22.0 正式发布（已完成，2026-12-02）**：汇总 `v0.21.0` 之后合入的 SO-ARM101 工具与断流
   停车加固（`KB-035`）、V1 VMS Plant 锁步桥接（`KB-104`）及 Math-Max Step 1～5 封顶
   队列（`KB-105`～`KB-109`）；`main` 5/5 主线 CI 全绿（Windows `46740826237`、Linux
   `46740826609`、Language Tools `46740826345`、Twin `46740826428`、Documentation
   `46740826168`），annotated tag `v0.22.0` 已推送（object
   `621b33c75df35fb5385161c75f4b1bb951e02cee` → target
   `4bcd0900ff1e8b02e5e82696d0afcececfe55b43`），tag 发布工作流 `46748596726` 5/5 全绿，
   [GitHub Release](https://github.com/lusipad/plcopen/releases/tag/v0.22.0) 为 Latest，
   [PyPI `pyplcopen==0.22.0`](https://pypi.org/project/pyplcopen/0.22.0/) 已公开 20 个 wheels 与
   1 个 sdist（详见 [v0.22.0 发布执行记录](doc/planning/v0.22.0-release-draft.md)）。
2. **P0 v0.21.0 正式发布（已完成）**：v0.20.0 之后已经合入的
   H1/H2/H3、T2a/T2b、D1/D3、Z1～Z5、X5 与组接管已收口为 pre-1.0 minor
   release。候选提交 `b4f2b87ea7a2cf5bdd0a9ee262dc5ddbcf1ca807` 的
   Windows/Linux/Language Tools/Twin/Docs/Wheels/Nightly/Coverage/Mutation
   共 9/9 候选门禁全绿；annotated tag `v0.21.0` 已推送（object
   `9985312fd8c862ae435bec28adcd5f2943966288` → target
   `08d62b1b16e841a88509284b4c8c75d778592efc`），
   [GitHub Release](https://github.com/lusipad/plcopen/releases/tag/v0.21.0)（已由 v0.22.0 接替为 Latest），[PyPI `pyplcopen==0.21.0`](https://pypi.org/project/pyplcopen/0.21.0/)
   已公开 20 个 wheels 与 1 个 sdist。`ports/plcopen` 与
   `packaging/conan-center` 仍按独立中央 registry 流程固定在 `v0.20.0`。
3. **P0 v0.20.0 正式发布（已完成）**：版本信号已校准回 pre-1.0，
   [GitHub Release](https://github.com/lusipad/plcopen/releases/tag/v0.20.0)
   与 [PyPI `pyplcopen==0.20.0`](https://pypi.org/project/pyplcopen/0.20.0/)
   已于 2026-07-20 上线；tag 固定到 `7788a85`。候选门禁：
   [Windows](https://github.com/lusipad/plcopen/actions/runs/29692190516)、
   [Linux](https://github.com/lusipad/plcopen/actions/runs/29692190521)、
   [Wheels](https://github.com/lusipad/plcopen/actions/runs/29692204896)、
   [Nightly](https://github.com/lusipad/plcopen/actions/runs/29692206177)、
   [Coverage](https://github.com/lusipad/plcopen/actions/runs/29692207269)、
   [Mutation](https://github.com/lusipad/plcopen/actions/runs/29692208327) 与
   [Docs](https://github.com/lusipad/plcopen/actions/runs/29692209416) 全绿。
   交付形态为 GitHub source/header-only Release + PyPI 三平台 wheels/sdist；
   [tag 发布工作流](https://github.com/lusipad/plcopen/actions/runs/29709944703)
   5/5 job 全绿，发布了 20 个 wheels 与 1 个 sdist。
4. **P0 主线复绿（已完成）**：`17932de` 已修复测试辅助函数无谓按值复制
   `st::Program`；[Windows CI](https://github.com/lusipad/plcopen/actions/runs/29680604789)
   与 [Linux CI](https://github.com/lusipad/plcopen/actions/runs/29680604785) 均通过，
   包括 Linux/Clang 81 文件 `clang-tidy`、GCC 与 ARM64。
5. **P1 CI 时长恢复（已完成）**：`0195739` 已把 11 项 fuzz CTest 统一移到原生
   Nightly，A2/X5 新增专项后日常门当前跑 82 项非 fuzz 测试；[Linux CI](https://github.com/lusipad/plcopen/actions/runs/29682295508)
   中 ARM/QEMU 测试由 28 分 40 秒降至 4 分 57 秒，[Core Nightly](https://github.com/lusipad/plcopen/actions/runs/29682299843)
   11/11 fuzz 仅用 5.30 秒并全绿。`7336379` 在不减少 81 个 TU 或检查项的
   前提下把全量 `clang-tidy` 改为 8 路并行；[远端复验](https://github.com/lusipad/plcopen/actions/runs/29687354905)
   E2 由 22 分 17 秒降至 10 分 31 秒，Linux 总时长由 27 分 59 秒降至
   16 分 46 秒；v0.20.0 候选复验 Linux 为 16 分 29 秒。PR 分支现仅由
   `pull_request` 触发，不再与 feature-branch `push` 重复运行主门禁。
6. **A1 浮点数值语义合同（已完成）**：`805a363` 已向 header-only consumer
   传递严格浮点选项，并以[数值语义合同](doc/design/core/floating-point-semantics.md)
   和跨平台运行值测试钉死 FMA、舍入、特殊值与超越函数容差；
   [Windows CI](https://github.com/lusipad/plcopen/actions/runs/29688920738)、
   [Linux CI](https://github.com/lusipad/plcopen/actions/runs/29688920705) 与
   [三平台 Wheels](https://github.com/lusipad/plcopen/actions/runs/29688932738) 复验通过。
7. **无外部前置的软件队列**：v0.20.0、A2 T30 WCET、G1 治理与 X5
   executor IPC 软件形态均已收口。X5 保留 ADR-0007 进程内承诺环，只在
   `Servo` 边界新增固定 ABI SPSC + 状态双缓冲；Windows/Linux 两进程与
   Linux TSan 已在 [Core Nightly](https://github.com/lusipad/plcopen/actions/runs/29873304328)
   远端复验，整轮 9/9 job 全绿。E5 基准趋势管线也已完成——指标由 Linux/GCC
   Release 同机 base/head 成对比较，结果保留 90 天且不回灌门禁，CI 只测
   本仓库、零外部 benchmark 依赖；[主干 Linux CI](https://github.com/lusipad/plcopen/actions/runs/29873287478)
   已完成首次 `record` bootstrap，随后 [PR #9 真实 base/head 比较](https://github.com/lusipad/plcopen/actions/runs/29874743112/job/88782685662)
   以 `mode=compare`、`verdict=pass` 闭环。AxisGroup
   第 1-5 批行为簇拆分已全部完成，`group.h` 7744→4487 行；共享调度边界按设计
   保留，不再作为该架构债挂账。H2 数值 IK 兜底已于 2026-07-23 交付
   （KB-089）：`SerialChain` 覆盖 1～8 轴 DH/modified-DH、严格失败分流与
   7DOF 偏好，Debug 实测低于 30 µs；L5 六轴 seam 不扩。T2a
   MuJoCo/Rerun 闭环孪生也已完成（KB-090）：默认依赖保持不变，
   本仓 primitive 双关节 fixture 闭合 stream→physics→feedback→`.rrd`，
   [PR #16](https://github.com/lusipad/plcopen/pull/16) 的
   [Windows/Linux Twin integration](https://github.com/lusipad/plcopen/actions/runs/30024648555)
   与 Windows/Linux 主门禁均已通过。
8. **维护者授权的软件队列（已完成）**：2026-07-24 已明确按
   **D3 Scope → D1 ST LSP → H1 同步关节流 → T2b 大模型孪生 →
   H3 动力学前馈** 顺序开发。D3 已由
   [PR #23](https://github.com/lusipad/plcopen/pull/23) 合并，合并后的
   [Windows](https://github.com/lusipad/plcopen/actions/runs/30071051259)、
   [Linux](https://github.com/lusipad/plcopen/actions/runs/30071051258)、
   [Twin/Scope](https://github.com/lusipad/plcopen/actions/runs/30071051277) 与
   [Documentation](https://github.com/lusipad/plcopen/actions/runs/30071051246)
   主线全绿。D1（KB-092）已由
   [PR #26](https://github.com/lusipad/plcopen/pull/26) 合并；合并后的
   [Windows](https://github.com/lusipad/plcopen/actions/runs/30104753037)、
   [Linux](https://github.com/lusipad/plcopen/actions/runs/30104753119)、
   [Language Tools](https://github.com/lusipad/plcopen/actions/runs/30104753368)、
   [Twin](https://github.com/lusipad/plcopen/actions/runs/30104753300) 与
   [Documentation](https://github.com/lusipad/plcopen/actions/runs/30104753259)
   主线全绿，中英文 ST Language Server 指南与两份 sitemap 公网复验为
   200。H1（KB-035）随后由
   [PR #29](https://github.com/lusipad/plcopen/pull/29) 合入：48 关节原子
   混合帧、direct/upsample、组级 watchdog/断流与命令快照已完成；合入后的
   [Windows](https://github.com/lusipad/plcopen/actions/runs/30132203965)、
   [Linux](https://github.com/lusipad/plcopen/actions/runs/30132203958)、
   [Language Tools](https://github.com/lusipad/plcopen/actions/runs/30132204009)、
   [Twin](https://github.com/lusipad/plcopen/actions/runs/30132203971) 与
   [Documentation](https://github.com/lusipad/plcopen/actions/runs/30132203996)
   主线全绿。T2b（KB-093）也已由
   [PR #32](https://github.com/lusipad/plcopen/pull/32) 合入：最小
   `JointStreamSim` q/dq facade、仓库自有七关节 primitive 模型、
   100 Hz→1 kHz H1 升频、2,000 tick/200 帧 MuJoCo/Rerun headless
   闭环与 T2a 回归均通过，最大末误差 `0.01133902048 rad`；合入后的
   [Windows](https://github.com/lusipad/plcopen/actions/runs/30136405358)、
   [Linux](https://github.com/lusipad/plcopen/actions/runs/30136405371)、
   [Language Tools](https://github.com/lusipad/plcopen/actions/runs/30136405372)、
   [Twin](https://github.com/lusipad/plcopen/actions/runs/30136405364) 与
   [Documentation](https://github.com/lusipad/plcopen/actions/runs/30136405336)
   主线全绿，双语公网四页复验为 200。H3（KB-094）固定基座动力学
   前馈实现候选现也已完成：1～8 关节固定容量 O(n) RNEA、严格物理模型
   与输入校验、失败输出原子性、解析单摆/2R、独立 ABA 往返和势能梯度
   oracle 均已落地；Windows Debug 91/91 非 fuzz + 11/11 fuzz、RT scan
   32 文件、两类消费者全绿，Release 六条 8 关节链实测
   `5.050 µs/cycle`（硬门 10 µs）。实现已由
   [PR #35](https://github.com/lusipad/plcopen/pull/35) 合入，合入后的
   [Windows](https://github.com/lusipad/plcopen/actions/runs/30197177055)、
   [Linux](https://github.com/lusipad/plcopen/actions/runs/30197177063)、
   [Language Tools](https://github.com/lusipad/plcopen/actions/runs/30197177059)、
   [Twin](https://github.com/lusipad/plcopen/actions/runs/30197177072) 与
   [Documentation](https://github.com/lusipad/plcopen/actions/runs/30197177048)
   主线全绿，D3→D1→H1→T2b→H3 授权功能均已交付。本批不消费
   H1 `tau_ff`，T18/浮动基座/接触/
   真机安全不在范围。独立
   [Coverage Gate 手动复验](https://github.com/lusipad/plcopen/actions/runs/30195318284)
   证明 H3 头 line 99.5% / branch 92.9%，同时暴露既有全局运动栈
   84.5% 与 ST 84.3% 漂移。该测试债已于 2026-07-27 用公开行为边界
   补测关闭：本地固定门复验为运动栈 85.014%（10319/12138）、ST
   85.003%（14810/17423），未放宽 85% 阈值或改变统计目录；
   [PR #37](https://github.com/lusipad/plcopen/pull/37) 的 Windows、
   Linux GCC/Clang/ARM64、Language Tools、Twin 与 Documentation 门禁
   均已通过。随后 v0.21.0 已于 2026-07-30 正式发布；Marketplace 仍未发布，
   `ports/plcopen` / `packaging/conan-center` 仍停留在 `v0.20.0`。D2 WASM
   Playground 与 RL 保留候选，不插入本队列。
9. **v0.21.0 后主干加固与桥接批（已完成，2026-08 ~ 11）**：
   - 评审加固批（`KB-095/097/101/103`）：边界节点导数、圆弧重心化、指针生命周期契约、310 行轴 `submit` 准入矩阵；
   - SO-ARM101 主机工具与断流停车加固（`KB-035`，PR #40 / #42）；
   - V1 VMS Plant 锁步桥接（`KB-104`，PR #41）：`plcopen.plant/v1`、fake plant 与 `pyplcopen` 反馈/电源/完成态绑定。
10. **“5 步数学极致化（Math-Max）”封顶队列（2026-11-28 维护者批准定序）**：
   先将纯数学与控制算子层推到无短板封顶，再进入物理硬件/总线闭环：
   - **Step 1 ✅ `T28` 反馈通道毒性防线（`KB-105`，已完成）**：`bridge_feedback` 整帧原子拒收与零分配 `adapters::FeedbackGuard` 已交付并通过全部 11 条拒绝规则、10,000 帧 fuzz 及冻结窗口零分配门；
   - **Step 2 ✅ `KB-059` 全曲线严格弧长重参数化 + `Y3′` TOPP-RA 曲率感知离散周期执行器（`KB-106`，已完成）**：`CubicBezierSegment` / `QuadraticBlendSegment` 完成 5 点 Gauss-Legendre 65 点弧长表重参数化与 Frenet 导数闭环，`topp_executor.h` 交付保包络 $\eta$ 拉伸周期采样与全周期向心校验（[topp-curvature-arclength-semantics.md](doc/compliance/topp-curvature-arclength-semantics.md)）；
   - **Step 3 ✅ `Y5` 三维笛卡尔几何（任意平面圆弧 / `CENTER` / `RADIUS`）+ 6–8 轴位姿前瞻窗口 + Spatial Twist 回读 + L5 7DOF 接入 + `KB-054` 欧氏归一化（`KB-107`，已完成并获 Codex `gpt-6-astra` 签发 `APPROVE`）**：全量落地 3A～3E 及暂存原子提交、冻结零分配门与黄金回放零差异（[y5-cartesian-symmetry-semantics.md](doc/compliance/y5-cartesian-symmetry-semantics.md)）；
   - **Step 4 ✅ `T6 + T11` 控制物理纯数学算子化（`KB-108`，已完成并获 Codex `gpt-6-astra` 签发 `APPROVE`）**：交付零分配 opt-in `exec::MasterTrackingFilter`（$\alpha\text{-}\beta\text{-}\gamma$ PLL 零滞后跟踪 + 严格 Jury 内域校验 + 独立精确整圈与 `std::remainder` Sterbenz 无舍入模解卷绕 + 相位超前外推）、`stream::InputShaper1D`（精确离散正权相量分裂 ZV/ZVD/ZVDD、经二阶分枝定界数值校验的离散双零点级联 EI 及双模态级联，严格凸保全阶包络并区分 `settling_cycles`/`mean_delay_cycles`）与 `exec::PitchErrorTable` / `exec::BacklashCompensator1D`（指数分离 `ScaledTerm` 全三阶求值 PCHIP / 无量纲节点曲率 $C^2$ 样条螺距映射配双向相对精度求逆与防溢出滞回死区 $C^2$ 五次 Hermite 反向间隙平滑），通过全量 `107/107` CTest、RT 扫描 36 文件、20,000 冻结周期零分配门及 18/18 黄金回放零差异（[control-physics-operators-semantics.md](doc/compliance/control-physics-operators-semantics.md)）；
   - **Step 5 ✅ `Y7b2b` 笛卡尔微分流形 $C^2$ 连续 `Aborting` 接管（`KB-109`，已完成并获 Codex `gpt-6-astra` 签发 `APPROVE`，Math-Max 5/5 封顶收口）**：交付零虚表改动、零 RTTI 的 `kin::TranslationPathDifferential`（内建 2D/3D Gantry 与 2R/2R+Z SCARA 闭式解析 $q_s, q_{ss}$ 与 `line_derivative_bounds()` 闭式全局界，生产全程零有限差分 + 独立隐函数定理纯 FK 6 阶 FD 合规 oracle 支持微尺度/大偏置与 `memcmp` 逐位确定性）、`CartesianTakeoverPlanner`（精确容许里程计种子 + `MotionLimits` 无量纲加权投影 + 离线训练集 Pareto 锁定紧凑 `K=6` 模板 + 精确 Rolle 根隔离多项式检验 + 逐拍回放、经认证闭式界长尾 Peano 核证明与 fail-closed `plan_bounded_1d_profile()`，独立 64 场景 holdout Gantry `32/32` / SCARA `32/32` 100%、3 类压力 holdout 0 违规、Windows Release 提交 P99 实测 `~117–124 us` 严格 `<= 250 us`）与 Stage-5B `AxisGroup` 集成（`abort_motion()` 前 `stage_cartesian_takeover()` 原子暂存、全生命周期 `active_safe_limits_` 约束 `Override`/`Stop`/`Interrupt`/`Continue`、严格 1 IK/拍、`q_base` seed 隔离、无死区复合 `read_cartesian_twist`、独立 `cartesian_connector_tcp_tube()`、中途再接管、专用 `GroupStop` 与 20,000 冻结周期零分配，18/18 黄金回放零差异；[cartesian-target-takeover-semantics.md](doc/compliance/cartesian-target-takeover-semantics.md)）。
11. **硬件与总线（2026-12-12 确认方向）**
   - **[EtherCAT 跨平台接入](doc/planning/ethercat-igh-work-breakdown.md)**。首选汇川 CiA402 伺服，目标控制周期 **1 ms（1 kHz）**。Windows 本机直连调试，Linux 独立验证，两端优先共用 SOEM。正式部署平台按实测选择，IgH 为 Linux 备选。
   - **离线验证**。`F2` 虚拟从站与逐拍回放比对器 [`cia402_pdo_replay.h`](core/adapters/cia402_pdo_replay.h)（[KB-116](doc/compliance/f2-pdo-replay-comparator-semantics.md)）已覆盖状态梯形、[固定位置 PDO 收发](core/adapters/README.md#f2-虚拟-cia402-从站)及错位/漏拍/重复帧首拍定位。[T20](doc/compliance/t20-single-axis-feedback-semantics.md) 与公开头 [`cia402_axis_coordinator.h`](core/adapters/cia402_axis_coordinator.h)（[KB-115](doc/compliance/cia402-axis-coordinator-semantics.md)）统一验证 16 位状态字掩码、首次使能实位对齐、故障锁存和断线恢复。`F3` 静态拓扑映射与七类准入校验器 [`cia402_static_mapping.h`](core/adapters/cia402_static_mapping.h)（[KB-117](doc/compliance/f3-static-drive-mapping-semantics.md)）已按手册样例验证 `19/25` 字节布局与 `0x6061` 模式显示（零内置未核默认产品码）；整型纳秒 DC `SYNC0` 锁相与周期时序预算账本 [`cia402_dc_sync.h`](core/adapters/cia402_dc_sync.h)（[KB-119](doc/compliance/dc-phase-sync-semantics.md)）、同进程直连 / `X5` IPC 双形态可替换主站边界桥接与探针核对器 [`cia402_fieldbus_bridge.h`](core/adapters/cia402_fieldbus_bridge.h)（[KB-120](doc/compliance/cia402-fieldbus-bridge-semantics.md)）及跨平台单轴全生命周期离线主程序 [`plcopen_core_cia402_single_axis_demo`](core/demo/cia402_single_axis_demo.cpp)（[KB-122](doc/compliance/cia402-cross-platform-runner-semantics.md)）已在 Windows MSVC 与 Linux GCC/Clang 四构建下完成逐字节对拍闭环（含 `fault_reset_emitted=1`，FNV-1a `0x7b48728487f1abff`）。[F3 预审](doc/planning/inovance-drive-compatibility.md)保留 SV660N 为候选，待核具体型号、固件、ESI 和产品码。
   - **仿真**。[SIM-2](doc/compliance/sim2-mechanical-load-semantics.md) 分开评估模拟电机与负载的定位效果，[SIM-3](doc/compliance/sim3-feedback-semantics.md) 量化反馈延迟、丢帧和编码器分辨率对主机判定的影响，[SIM-4](doc/compliance/sim4-parameter-sweep-semantics.md) 在 486 组参数不确定性与反馈扰动网格下统计 A/B 排名稳定性和反转边界，[SIM-5](doc/compliance/sim5-parameter-identification-semantics.md)（`KB-118`）与 [SIM-5 起段覆盖](doc/compliance/sim5-motion-coverage-semantics.md)（`KB-124`）落地按完整行程防泄漏切分的离线延迟/二阶模态辨识、起段有效观测覆盖与独立留出集复验管线；[台架审计 CLI 与 VMS 二阶柔性从站](doc/compliance/bench-audit-vms-plant-semantics.md)（`KB-121`）补齐周期日志可信度审计、同设备 A/B 重复运行复算与 `plcopen.plant/v1` 二阶柔性量化模型。
   - **真机与交付**。ADR-0006 许可证核验与 `S1a` 桌面台（¥3-5k，1～2 轴）决策完成后推进 `F1→F2→F3`。内核保持 Apache-2.0 开源，选型兼顾设备商闭源应用交付（含 X5 IPC 进程隔离选项）与授权成本。`S1b` 满配台架待共建或资助。
   - **`Stage-1` 物理闭环中间基线**：在连接 #2 开环精度与 #1/#4 产线部署之间补齐 `S1a` 动态跟随误差/硬件回零锁存及 `R2` SO-ARM101 串口真机闭环证据。
12. **完成面守护**：PLCopen/Beckhoff C0→C6 与 ST L0→L7、L∀ 已完成；只
   维护能力矩阵、特性表和限制注册表不漂移，不扩张到 IDE、Safety、CNC。
   商用门板已关闭的软件面保持不回退，台架、部署、认证和日历证据不以
   软件模拟冒充。
   #3（标准合规）拆为 `#3a` 零成本自声明包就绪（**已在仓库内闭合**，见 [`generated/plcopen-self-declaration-package.md`](doc/compliance/generated/plcopen-self-declaration-package.md) 与 [KB-123](doc/compliance/plcopen-self-declaration-package-semantics.md)，由默认 CTest `plcopen_self_declaration_tests` 持续防漂移）与 `#3b` 付费官方认证（人专属，待商业赞助/联合开发或资助触发，完成前 #3 总状态保持未关闭）。

真机在手时补做 H1 硬件证据并插队，但不以软件模拟冒充台架结论。这里的
“对等”限于核心可编程运动能力，不含 IDE、Safety、EtherCAT 产品化、
CNC/G-code 与品牌私有扩展。

## 已完成里程碑：PLCopen 扎实化（2026-Q3，2026-07-12 归档）

收口项全部关闭（AxisGroup 第 1 批、executor 双域 ADR-0007、Pages 上线、
soak 周期等效）；`v0.20.0` tag / GitHub Release / PyPI 已于 2026-07-20
完成，后续版本仍需维护者明确授权，台架采购决策仍为人专属。下表保留为
交付记录。

2026-07-07 维护者定调"先把 plcopen 做好做扎实，其他领域自然继续"。
人形/EtherCAT/孪生三轨设计资产已完成并待命（见软件极致计划），实现
在本里程碑收口后接续。

| # | 任务 | DoD | 状态 |
|---|------|-----|------|
| 1 | Y7/Y7b1/Y7b2a 组接管修复 | 公差管语义 v2.4：linear + plain joint-domain circular 的解析承接，并允许 plain Cartesian LINE 来源以真实成员输出历史接到 joint LINE/circular；Cartesian 目标等其余形态留后续 Y7b2b | **已交付**（KB-051/086/087，30 个顶层测试函数） |
| 2 | 对抗性探测轮 | 组/FB 语义面系统扫描，发现即 KB/修复 | **已交付**（KB-052/053/054） |
| 3 | Y0 最优性 oracle（评审定序提前：先立标尺再修算法） | 切换结构枚举表（第一交付物）+ 双 oracle + Ruckig 黑盒对照，excess_cycles 分域基线入趋势 | **主 oracle 已交付**：678 结构表 + Newton 打靶 + 4 域基线；副 oracle / Ruckig 对照随 Y2 |
| 4 | Y2 完整 OTG（评审三关键） | state-to-state 任意目标状态（非零 at）+ 钉边界 + epsilon 政策声明化；Ruckig 黑盒对照 | **软件全交付**（KB-055 非零 at + 12 固定 + 50k fuzz；KB-057 epsilon 政策声明化；Y0 oracle 678 结构表 + 4 域基线）；Ruckig 对照待 ADR-0003 人工审批 |
| 4c | Y4 solve_fixed_time 一等原语（评审三关键，紧跟 Y2） | 同步 + cycle-exact 量化（删 KB-050 尾段补丁）+ 流追赶汇合同一求解；终态 ≤1e-9（T43） | **求解器 + KB-050 集成 + 流 rendezvous + Y4b 组同步切换已交付**（KB-056：8 候选族 + below_tmin multi-cubic；KB-050：匀速骑行/退避梯子删除；KB-035：流跟踪律 solve_fixed_time rendezvous 优先——38/38 pass；KB-088：[Y4b 组同步切换矩阵](doc/compliance/group-synchronized-switch-semantics.md)） |
| 5a | P-Part4 剩余 FB | 管理组矩阵 + 路径表/变换 + P4-B2/P4-B3/C3 已实现 | ✅ Part 4 v2.0 **68/68 同名门面齐全**（KB-078）；旧 Position 回读包装已在 C6 删除，接口/语义边界逐项登记，见 [完整条款审计](doc/compliance/plcopen-part4-clause-audit.md) |
| 5b | P-Part5 回零规程 | MC_Step* 标准回零步 FB 面（数字输入通道模拟验收） | ✅ **C5 软件合同关闭**（KB-080）：11/11 标准 FB、45 B + 102 E 机读声明及软件语义闭合；硬件/认证边界不冒充 |
| 4b | **信号通道并行项 + Z 系列全量**（拷问后拉入） | T1/Z1 wheel+notebook、Z2 SI 配置、Z3/Z3′ 三旅程+API、Z4 包管理、Z5 诊断；Z0 持续冷用户流程 | **仓库交付完成（2026-07-22）**：`v0.20.0` wheels/sdist 已发布；notebook、轴/组 SI 配置、Python/C++/ST 可执行旅程、Doxygen API、Conan 2/vcpkg overlay 消费门、ErrorCode 提示和 trace HTML 已闭环。Z4 中央 registry 仅提供经验证的提交资产，外部账号/PR/审核仍由维护者与上游完成；Z0 由 `Cold User` workflow 持续执行 |
| 6 | E 系列证据 | ARM64 CI + clang-tidy 零 P0 + 变异分数门 | **已复绿（2026-07-19 v0.20.0 候选复验）**：Mutation 20/20、Coverage 全核 line 95.5% / 运动栈 branch 85.0% / ST branch 85.1%、Core Nightly 7/7 job 通过 |
| 7 | 台架采购决策 | 下单或共建协议（S1 之门，与本里程碑并行） | **人工** |
| 8 | 72h soak 回写 | 保存完整结束日志并回写 DoD 表 | **周期等效口径关闭（2026-07-11）**：07-06 墙钟版证据链断裂如实登记；25.92 亿冻结周期（72h@1kHz ×10）Release 零分配 PASS 回写 DoD；墙钟 72h 归 B7。口径调整开放维护者复核 |
| 9 | Part 4 原文核对 | 坐标矩阵 3 项线下核实 | ✅ **已完成并升级为 🟢 AI 全自主**（2026-07-12）：规格 PDF 公开免费、`pdftotext` 可直读——**全面原文审计已出**（[plcopen-conformance-audit](doc/compliance/plcopen-conformance-audit.md)），推翻两条覆盖率声明 + 一条认证假设 |

**算法主线现状**：T24 quintic 快路径及 Y3 TOPP-RA 两层求解、executor/
oracle 已落库；主路径采用和任何语义变化仍需独立门禁。权威口径见
[algorithm-contracts](doc/design/core/algorithm-contracts.md)。

**明确不做**（本里程碑）：H/F/T 三轨实现（设计已备待命）、扭矩通道、
G-code、硬件验证（S1）。

## 已完成里程碑：L 系列语言层（2026-07-18 收口）

维护者于 2026-07-11 拍板启动自研 IEC 61131-3 语言层。ST-L0/L1a/L1b、
L2b/L2c、L3/L4/L5/L6/L7 与 L∀ 均已实现并通过完成态门禁；basic 10 +
Part 1/2 45 + Part 4 68 + Part 5 11 共 134 个 FB、1476 个 pin 已全部接入
native adapter，feature-set `pending=0`。批次证据与范围外项见
[L 系列工作拆解](doc/planning/l-series-work-breakdown.md)，后续只按已批准
语义维护，不把 IDE、完整 IEC 平台或 PLCopen 官方认证倒推为已完成。

## PLCopen 合规补齐（2026-07-12 原文审计后重构）

原文审计推翻旧覆盖率声明并发现**认证不是黑箱**（自声明填表 + 提交 +
批准，无测试套件；"一个或多个 FB 即可合规"，关键是 **B 级 I/O 齐备**）。
详见 [合规补齐计划](doc/planning/plcopen-conformance-plan.md)。

| 批 | 内容 | 量级 | 出口 |
|----|------|------|------|
| **P1-A** | Part 1 首批结构性缺口 4 项（MoveAbsolute.Direction / SetOverride 电平化 / Phasing 主从双轴 / DigitalCamSwitch 完整化） | 0.5 L0 | **完成**；其余 D 项已由 C4/KB-079 清零 |
| **L2a**（矩阵重写） | 引脚表改以规格附录 B3 的 B/E 表为准——**L2a 就是合规面本身**；机读引脚表 → 自动生成合规声明 | 0.5 L0 | **首批绑定完成（KB-071）**；完整 ST MC 面与正式提交材料仍后续维护 |
| P5-B | Part 5 缺 6 项（StepBlock/DistanceCoded/HomeAbsolute/飞越式×2/AbortPassiveHoming） | 0.5 L0 | **完成（KB-072）**；后续 C5/KB-080 已关闭 11/11 软件合同 |
| **P4-B1** | Part 4 第一波缺口（组参数/动态/SW限位/回读/运动学信息，精确 19 项） | 1 L0 | **完成（KB-073）**：40/68 有同名门面，28 项仍缺失 |
| P-GUIDE / P-OFFICIAL | 对照全部 35 个已取回 PLCopen 官方技术文件：指南、OOP/Annex F、Safety、OPC UA、XML/TC6 | 0.3 L0 | ✅ **2047 页全文审计完成**；G/M/L/S/U/X 缺口已登记，门控领域未进入实现 |
| **P4-B2** | 工具/载荷 8 项 + 点动 2 项 | 0.8 L0 | **完成（KB-076）**：工具真实接入 TCP，载荷库与 ACS/MCS/PCS Jog 已交付；50/68 同名门面 |
| **P4-B3** | 同步/刚体动力学/跟踪 | 0.7 L0 | **完成（KB-077）**：axis↔group 双向同步、刚体动态与动态 PCS 跟踪已交付；57/68 同名门面 |
| **C3 / P4-B4** | 最后 11 个管理/变换/位置/Halt/Wait 门面 | 0.8 L0 | **完成（KB-078）**：68/68 同名门面；power-owner、queued transform/moving set-position 与非 Cartesian ref 仍为显式边界 |
| **C4 / P1-P2** | D-01～D-20 生命周期、状态、错误与持续控制语义清零 | 1 L0 | **完成（KB-079）**：20/20 关闭；正式 B/E/V 供应商声明与 PLCopen 认证仍未完成 |
| **C5 / Part 5** | 标准名称、派生类型、I/O 与可软件验证回零语义 | 1 L0 | **完成（KB-080）**：11/11、45 B + 102 E |
| **C6 / 对等验收** | Beckhoff 核心能力矩阵、迁移与限制一致性 | 0.3 L0 | **完成（KB-081）**：implemented/partial/excluded 总账；无兼容层 |

**人专属待裁**：OOP（排期/门控/永不）· OPC UA 触发条件（现为死锁条件）
· 向 PLCopen 确认提交是否需会员资格 · 合规声明提交动作。

## 商用门板穿插队列（2026-07-12 CEO 评审拍板，硬承诺非候选）

商用八项硬指标中四个纯软件可关切片均已关闭；下表保留交付记录，并登记
不会直接关闭硬指标、但仍需兑现的软件合同。当前执行顺序只以“当前承诺”
节为准：

| 批 | 内容 | 量级 | 关的门 |
|----|------|------|--------|
| **P#8** | STO/SS1 集成边界文档（不做什么/边界线/集成商责任/CiA402·STO 交互口径） | 0.1 L0 | **完成（2026-07-13）**：指标 #8 的诚实集成边界全闭；STO/SS1 实现与认证仍硬门控 |
| **P#5** | 分支覆盖首测 → 公开合同补盲 → workflow 加 85% 分支门 | **完成（2026-07-14）**：固定生产运动栈 73.4% → 85.0%（6004/7062，精确 85.006%），同提交启用 `--fail-under-branch 85` | 指标 #5 软件门关闭 |
| **P#2** | 精度证据套件：Bezier/圆弧稳速波动 <0.1% + cam 相位 <1 周期 + blending 汇总断言 + 八项证据总账 | **完成（2026-07-15）**：0.0775% / 约 7.6e-12% / 0 拍 / 公差利用率 100%；KB-075 声明升级 65 点弧长表 | 指标 #2 软件面关闭；总账见商用证据页 |
| **P#7** | 文档四件套 + 运维手册（全 FB 参考/实时集成/调优/TwinCAT·CODESYS 迁移/故障处置） | **完成（2026-07-15）**：5 页指南接入文档站，严格构建通过 | 指标 #7 软件文档主体关闭；现场/认证材料仍按总账管理 |
| G1 | 治理文档批：CONTRIBUTING + GOVERNANCE（决策/继任声明）+ SECURITY.md（含 ST 不可信输入面威胁模型与资源上限声明）；GitHub org 迁移列人专属 | 0.2 L0 | **完成（2026-07-21）**：三份根文档、公开入口和 issue 对齐点同步；bus factor=1、无指定继任者、无 SLA/LTS，私密漏洞报告/org 迁移保留为人侧动作 |
| A1 | 浮点数值语义合同：编译旗标钉死（FMA 收缩/舍入）+ 跨平台运行值容差/禁止项 + 双平台运行值对照测试 | 0.3 L0 | **完成（2026-07-19，`805a363`）**：严格选项传递到 consumer，Windows/Linux/ARM64 数值测试与三平台 Wheels 通过；[合同](doc/design/core/floating-point-semantics.md) |
| A2 | T30 WCET 度量工具：每指令成本表 + 静态无环路径长度 + 调用深度上界（compile 产物附带） | 0.2 L0 | **完成（2026-07-20）**：87-opcode 预算/时间分类、无分配机读报告、对象输入 exact-budget 修复与 Release 环境化 `observed_*` 校准；不改变 VM budget，不声称 certified WCET；[合同](doc/compliance/st-wcet-semantics.md) |
| X5 | executor ↔ fieldbus IPC 软件形态：固定 ABI Servo setpoint/feedback SPSC + 状态双缓冲；默认纯内存门、显式两进程门 | 0.2 L0 | **完成（2026-07-22）**：owner 映射期不可转让、NaN/Inf 整帧拒绝、Windows/Linux 父子进程与 Linux TSan 本地及 [Core Nightly](https://github.com/lusipad/plcopen/actions/runs/29873304328) 远端均通过；[合同](doc/compliance/executor-ipc-semantics.md) |

**2026-07-12 生态调研追加裁决**：竞品 Intel RTmotion 确认存在（Apache
2.0、活跃、Part 1/2、零 Part 4）——VISION 竞争表已校准，"生态位无人"
作废；**CI 只测我们自己**（E5 趋势管线常驻，零外部依赖），**竞品对拍
（E6）为手动报告批不进 CI**，三条铁律见软件极致计划 E 系列表；**R 系列
（真硬件，锚 LeRobot/SO-ARM100）立案**，维护者已确认采购设备；
**Feetech STS adapter**（SO-ARM100 舵机总线）语义矩阵已批准
（2026-07-12），S2 实现已排期。

另两条 CEO 评审裁决（2026-07-12）：L2b 的采纳信号检查点现转为 L 系列
闭合后的独立观察项，不反向改写 L3-L7 已完成事实；信号不足时调整后续
D/H/F 候选优先级。**main 强制门禁（branch protection + required checks）挂 S1 入口条件**
（灯塔接触前上，现阶段保持直推效率）。

## 其他候选（复盘时定）

候选清单已立案为[软件极致计划](doc/planning/software-excellence-plan.md)
（Y 算法 / P 标准面 / Z 采纳 / E 证据四线 + **2026-07-12 计划补遗**：
Y7b1 circular 接管（已完成）/ Y7b2a Cartesian LINE 来源桥接（joint LINE/circular，已完成）/
Y7b2b Cartesian 目标接管（`KB-109` 已通过 `TranslationPathDifferential` + `K=6` Pareto 模板与 Stage-5A/5B 全量门禁交付；Pose/ARC/window/dynamic PCS 显式划出）/ Y4b 组同步切换（已完成）/
Y3′ 影子换主 / X5 executor IPC 形态（已完成）/
E5 基准趋势管线 / Z0′ 冷用户首轮（已完成）/ Z3′ 文档站内容）；语言层批次的可
执行拆解见 [L 系列工作拆解](doc/planning/l-series-work-breakdown.md)
（含 pyplcopen ST 暴露、语言层探测轮等并行项）。已完成项与当前缺口
以本页表格为准。此外：

- **250µs 档启用**：预算证据已备（KB-044：占比 ~1-2%），随硬件阶段评估
- 硬件阶段任一触发项（B5 EtherCAT 真栈 / B6 HIL 台架 / B7 PREEMPT_RT
  72h 抖动报告；定义见[长期规划](doc/planning/long-term-plan.md) §3.2）
  到位则优先于软件线

## 全景总图

剩余工作的完整账（含 AI 能做/不能做的分栏、依赖链、人侧杠杆排序）见
[**主计划**](doc/planning/master-plan.md)——复盘第一入口。**一句话**：
L 系列、四项商用软件门、X5、Math-Max 5/5 与 F 轨主仓纯软件前置（`KB-110`～`124`）闭合后，剩余软件存货重估约 7.5 L0 当量（与[主计划](doc/planning/master-plan.md)一致），其中 F 轨剩余大头已归独立仓 `plcopen-fieldbus` 实机接入且仍是 #1/#4 的前置；**存货耗尽那天，项目速度
= 维护者的速度**——所以
人专属四件（台架决策 ★★★ / 许可证与出处三件 ★★：ADR-0001、ADR-0006
附录 A、PROVENANCE.md / R 系列设备 / P0 账号与申请）越早做，AI 的产出越
不会堆在仓库里。

## 复盘节奏

每季度第 1 周固定四问：上季完成度与原因、用户反馈是否改变优先级、
VISION 解锁条件是否触发、路线是否仍指向 VISION。产出只更新本页与
STATUS.md，不另写大文档。

## 当前不在路线图上的能力

IL（永不，Ed3 已弃用）、LD/FBD 图形画布与 IDE、cam 表图形编辑器、
TC6-XML 工程交换、工业通信协议（Modbus/OPC UA/EtherNet-IP）、
Web HMI、SIL/冗余、云原生——何时启动见
[VISION.md 解锁条件表](VISION.md#解锁条件)。
（ST/SFC 编译器已上路线图 = L 系列；编辑器的文本路线 = D1 LSP/
VS Code 扩展与 D2 WASM Playground，挂在 L 系列拆解的触发表。）

---

*最后更新：2026-12-24（同步 F 轨主仓纯软件前置 KB-110～124、#3a 自声明包与 SIM-5 起段覆盖）*
