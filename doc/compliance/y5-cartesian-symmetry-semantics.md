# `Y5` 三维笛卡尔几何与位姿前瞻对称化 + `KB-054` 欧氏归一化语义矩阵 v2

> 状态：**已批准（2026-11-29，维护者）；已实现（`KB-107`）**（2026-11-28 起草 v1；2026-11-29 按 Codex 独立审校全量修订为 v2 并获批准，随后完成实现与全门禁验收）。
> 本文件是 **Math-Max Step 3** 的规范级验收规格（normative 候选），覆盖五项正交几何/运动学数学升级：
> (1) 任意 3D 平面圆弧与 `CENTER` / `RADIUS` 圆弧构造模式（`KB-030` / `KB-047` 升级）；
> (2) 6R/冗余位姿组（`PoseKinematics`）笛卡尔前瞻窗口（显式 opt-in，保持 `KB-049` 默认兼容）；
> (3) TCP 原点线速度与空间角速度回读（`read_cartesian_twist`，兼顾 18 份黄金回放逐位不变）；
> (4) L5 6–8 轴（含 `7DOF`）`AxisGroup` 位姿接入闭环与不可变 `SerialChainSpec` 零空间偏好（`KB-089` L5 seam 解锁）；
> (5) `KB-054` ACS 直线运动欧氏路径长度归一化选项。

---

## 1. 定位、不变量与合同变更声明（Positioning, Invariants & Contract Changes）

| 合同 | 保持 / 经批准升级口径 |
|---|---|
| 18 份黄金回放零差异 | **绝对不变**：默认 `CircPlaneMode::xy_helical`、默认 `AxisGroup::pose_window_enabled() == false`、默认 `LinearPathMetric::max_axis`、且**不修改** `AxisModel::set_synchronized_position` 写入 `AxisSnapshot::command_velocity = 0` 的既有行为——全部 18 份黄金回放语料逐周期零差异 |
| 显式声明的既有错误码合同升级（需维护者本批批准） | **`CircMode::center` 与 `CircMode::radius` 升级**：[plcopen-motion-part4-circular-matrix.md](plcopen-motion-part4-circular-matrix.md) v1（`KB-030`）曾将二者标记为 `unsupported` 并明示“留到 v2”。批准本矩阵 v2 即授权将 `CircMode::center` 与 `CircMode::radius` 从 v1 占位 `unsupported` 升级为完整支持，并同步更新 `core/test/a3_circular_tests.cpp` 第 320–332 行与第 543–553 行的两处 v1 占位断言为 v2 验收/拒绝用例 |
| `KB-049` 6R 单链回归保护 | 6R 位姿前瞻窗口默认关闭（`set_pose_window_enabled(false)`）；默认下 6R blending 仍走 `KB-049` 单链测地，确保 `cartesian_tests.cpp` 中 `check_pose_cartesian_blend` 与 `check_pose_cartesian_blend_boundaries` 零回归；调用方显式开启 `set_pose_window_enabled(true)` 后进入多段前瞻窗口 |
| RT 安全与提交原子性 | 周期路径、窗口采样与 Twist 回读保持零堆分配、零锁、无异常、有界固定循环；窗口构建与重建在独立暂存区（staging）完成，**任何校验或 `rebuild` 失败均原子回滚，绝不污染活动运动状态、窗口队列或上周期 setpoint** |
| 插件 ABI 与不可变性 | 不修改 `kin::Kinematics` 与 `kin::PoseKinematics` 纯虚基类签名；`kin::SerialChain` 保持构造后完全不可变（零可变 setter、零跨组共享状态串扰、零并发数据竞争） |

---

## 2. 决策点矩阵（15 Decisions across 5 Sub-Components）

### 3A — 三维任意平面圆弧与 `CENTER` / `RADIUS` 模式（`KB-030` / `KB-047` 升级）

| # | 决策点 | 提案规范 | 理由 |
|---|---|---|---|
| 1 | `geom::ArcSegment` 3D 正交平面基 | `geom::ArcSegment` 新增平面正交基 `Vec3 u{1.0, 0.0, 0.0}`、`Vec3 v{0.0, 1.0, 0.0}` 与 `bool spatial = false`。当 `spatial == true` 时，弧上点与 1/2/3 阶弧长导数严格在 3D 平面求值：$\mathbf{P}(s) = \mathbf{C} + R(\cos\theta(s)\mathbf{u} + \sin\theta(s)\mathbf{v})$（$\theta(s) = \theta_0 + \Delta\theta\cdot(s/L)$），满足 $\|\mathbf{q}_s\|=1$、$\|\mathbf{q}_{ss}\|=1/R$、$\|\mathbf{q}_{sss}\|=1/R^2$；`spatial == false` 保持既有 `KB-030`/`KB-047` XY 圆弧 + 线性 Z 螺旋逐位不变 | 零回归既有 2D/螺旋语料，并赋予圆弧及高阶 Frenet 导数完整 $SE(3)$ 对称性 |
| 2 | 独立模式载荷字段（禁止塞入 `aux`） | `GroupCommand` 新增三个独立显式字段：<br>• `CircPlaneMode circ_plane_mode = CircPlaneMode::xy_helical;`（`{ xy_helical, spatial_3d }`）<br>• `geom::Vec3 circ_plane_normal{0.0, 0.0, 1.0};`（自由有向平面法向量）<br>• `double circ_radius = 0.0;`（`CircMode::radius` 专用有符号标量半径）<br>**坐标系变换规则严格按几何类型区分**：<br>• `target`（所有模式）与 `aux`（仅 `BORDER` 途经点 / `CENTER` 圆心点）按**点**变换（`PCS` 施完整刚体变换，`relative` 加起点，`tool_offset` 抵消）；<br>• `circ_plane_normal` 按**自由向量**变换（`PCS` 仅左乘 $\mathbf{R}_{\text{pcs}}$ 旋转，绝不平移、不受 `relative` 或工具偏置影响）；<br>• `circ_radius` 为**标量不变量**（绝不经帧变换或 `relative` 修改）。<br>`RADIUS` 模式下 `aux` 不承载参数，入口校验允许 `aux.size == 0 || aux.size == axes_.size()`（不再要求 2–3 轴组构造 4 槽 `aux`） | 彻底消除 Codex #3 指出的 2–3 轴组 `aux.size` 越界冲突与 PCS/relative 误变换半径/法向缺陷 |
| 3 | 统一有向法向与右手 CW/CCW 契约 | 所有 3D 圆弧的绕向均严格定义为相对**有向单位法向 $\hat{\mathbf{n}}$** 的右手定则：`counter_clockwise` 表示绕 $+\hat{\mathbf{n}}$ 正向扫角（$\Delta\theta > 0$），`clockwise` 表示绕 $+\hat{\mathbf{n}}$ 负向扫角（$\Delta\theta < 0$）。`xy_helical` 下法向固定 $\hat{\mathbf{n}} = (0,0,1)$；`spatial_3d` 仅适用于 `InterpolationSpace::cartesian` 且已配 3D 平移（`cartesian_count == 3`）或位姿（6–8 轴）插件组，并要求 `circ_plane_normal` 有限且 $\|\mathbf{n}_{\text{raw}}\| > 10^{-12}$ | 消除三维空间中“无参考法向时 CW/CCW 无定义”的根本数学歧义（Codex #2） |
| 4 | 3D `BORDER`（三点过弧）构造与尺度无关共线判据 | 令 $\mathbf{a} = \mathbf{P}_{\text{via}} - \mathbf{P}_0$、$\mathbf{b} = \mathbf{P}_1 - \mathbf{P}_0$、$\mathbf{c} = \mathbf{P}_1 - \mathbf{P}_{\text{via}}$、$\mathbf{w} = \mathbf{a} \times \mathbf{b}$。**先于归一化执行尺度无关共线检查**：若任一弦长 $\le 10^{-12}$ 或 $\|\mathbf{w}\| \le 10^{-12}\|\mathbf{a}\|\|\mathbf{b}\|$，拒绝（`invalid_argument`）。外心在重心 $\mathbf{G}=(\mathbf{P}_0+\mathbf{P}_{\text{via}}+\mathbf{P}_1)/3$ 平移系内求解（保留 `KB-097` 在 $10^6$ 偏置下的条件数优势），并拒绝病态弧 $R > \|\mathbf{b}\|\times 10^6$。三点自然法向 $\hat{\mathbf{n}}_{\text{tri}} = \mathbf{w}/\|\mathbf{w}\|$ 必须与参考法向 $\hat{\mathbf{n}}_{\text{ref}} = \widehat{\text{circ\_plane\_normal}}$ 不正交（$|\hat{\mathbf{n}}_{\text{tri}} \cdot \hat{\mathbf{n}}_{\text{ref}}| \ge 10^{-6}$，否则平面法向与参考法向垂直、方向未定，报 `invalid_argument`）；由 $\operatorname{sgn}(\hat{\mathbf{n}}_{\text{tri}} \cdot \hat{\mathbf{n}}_{\text{ref}})$ 推导出的 `counter_clockwise`/`clockwise` 若与 `path_choice` 冲突则报 `invalid_argument`（在默认 $\hat{\mathbf{n}}_{\text{ref}}=(0,0,1)$ 下退化为与 XY 既有规则完全恒等） | 既保 $10^6$ 偏置精度，又使任意斜平面 `BORDER` 的共线与 `path_choice` 判定完全自洽（Codex #2） |
| 5 | `CircMode::center`（圆心模式 + 180° 半圆 + $2\pi$ 整圆）与严格半径一致契约 | `aux` 为圆心点 $\mathbf{C}$；$\mathbf{r}_0 = \mathbf{P}_0 - \mathbf{C}$，$\mathbf{r}_1 = \mathbf{P}_1 - \mathbf{C}$，$R_0 = \|\mathbf{r}_0\|$，$R_1 = \|\mathbf{r}_1\|$。拒绝 $R_0 \le 10^{-12}$。**严格尺度比例共面与半径一致校验（闭合 Codex #14 / 审查 #3）**：`spatial_3d` 要求 $|\mathbf{r}_0 \cdot \hat{\mathbf{n}}| \le 10^{-9} R_0$、$|\mathbf{r}_1 \cdot \hat{\mathbf{n}}| \le 10^{-9} R_0$ 且面内投影半径 $\|\mathbf{r}_{0,\perp}\| > 10^{-12}$ 且 $\ge 0.5 R_0$（避免绝对容差吞没小尺度纯法向退化几何）；半径一致要求 $|R_1 - R_0| \le 10^{-9} R_0$，超差一律 `invalid_argument`。正交基固定 $\mathbf{u} = \mathbf{r}_{0,\perp}/\|\mathbf{r}_{0,\perp}\|$、$\mathbf{v} = \hat{\mathbf{n}} \times \mathbf{u}$（归一化前显式检查 $\|\mathbf{v}\| \ge 0.5$），起点角 $\theta_0 = 0$。<br>• **整圆**：若 $\|\mathbf{P}_1 - \mathbf{P}_0\| \le 10^{-12} R_0$，置 `ArcSegment::full_circle = true`，取 $\Delta\theta = +2\pi$（CCW）或 $-2\pi$（CW），并在终拍精确采样起点（`spatial_3d` 返回 $\mathbf{P}_0$，`xy_helical` 返回 `{P_0.x, P_0.y, P_1.z}`，不改变旧 `BORDER` 黄金回放）；<br>• **180° 半圆**：若 $\mathbf{r}_1 \cdot \mathbf{u} < 0$ 且 $|\mathbf{r}_1 \cdot \mathbf{v}| \le 10^{-12} R_0$，因 $\hat{\mathbf{n}}$ 已显式给出且与 $\mathbf{r}_0$ 正交，$\mathbf{v} = \hat{\mathbf{n}}\times\mathbf{u}$ 唯一确定，取 $\Delta\theta = +\pi$（CCW）或 $-\pi$（CW）；<br>• **一般弧**：$\phi = \operatorname{atan2}(\mathbf{r}_1\cdot\mathbf{v}, \mathbf{r}_1\cdot\mathbf{u})$，CCW 归一到 $(0, 2\pi)$，CW 归一到 $(-2\pi, 0)$ | 统一显式法向 $\hat{\mathbf{n}}$ 一次性无歧义闭合一般弧、180° 半圆与 $2\pi$ 整圆；严格尺度比例容差杜绝小尺度零平面基与大坐标整圆端点漂移 |
| 6 | `CircMode::radius`（带符号半径四象限构造） | 读取有符号标量 $R_{\text{signed}} = \text{command.circ\_radius}$，令 $R = |R_{\text{signed}}|$，$\mathbf{d} = \mathbf{P}_1 - \mathbf{P}_0$，$d = \|\mathbf{d}\|$。**统一尺度相对直径判据**：拒绝非有限 $R_{\text{signed}}$、$R \le 10^{-12}$、$d \le 10^{-12}$ 或 $d > 2R(1 + 10^{-12})$（`invalid_argument`）。在 `spatial_3d` 下要求弦矢量严格按自身尺度共面：$|\mathbf{d}\cdot\hat{\mathbf{n}}| \le 10^{-9} d$ 且面内投影弦长 $\|\mathbf{d}_\perp\| > 10^{-12}$ 且 $\ge 0.5 d$（否则 `invalid_argument`）。**直接解析构造与起点局部基半角采样（绝不转调 `CENTER` 整圆判定）**：令 $\rho = \operatorname{clamp}(d/(2R_{\text{eff}}), 0, 1)$、$\cos(\alpha/2) = \sqrt{1-\rho^2}$、半矢高 $h = R_{\text{eff}}\cos(\alpha/2)$、劣弧扫角 $\alpha = 2\arcsin(\rho)$、正交基由 $(\hat{\mathbf{e}}, \hat{\mathbf{m}})$ 直接合成 $\mathbf{u} = -\rho\hat{\mathbf{e}} - s_{\text{side}}\cos(\alpha/2)\hat{\mathbf{m}}$，并置 `ArcSegment::local_basis = true`，在 `XY` 与 `3D` 均以无消减半角公式 $\mathbf{P}(\phi) = \mathbf{P}_0 + R_{\text{eff}}\big((-2\sin^2(\phi/2))\mathbf{u} + \sin(\phi)\mathbf{v}\big)$ 采样（保精确起终点；即使 $d=1, R=10^{16}$ 亦无绝对起点角舍入退化，且不改变既有 `BORDER` 回放）。**插件关节插补半径单位闭合**：在配置了运动学插件的 `MCS`/`PCS` + `InterpolationSpace::joint` 组合下，因标量 `circ_radius` 属于笛卡尔域单位而无法对一般非线性/缩放 FK 做合法单位映射，显式返回 `unsupported`（需改用 `InterpolationSpace::cartesian`） | 杜绝短弦大半径误判整圆、绝对角舍入退化、小尺度零基与缩放插件混合单位歧义（Codex #2/#3/#10 / 复审 P1-1） |

### 3B — 位姿组（`PoseKinematics`）笛卡尔前瞻窗口（显式 Opt-In，`KB-049` / `KB-050` 对称化）

| # | 决策点 | 提案规范 | 理由 |
|---|---|---|---|
| 7 | 显式 Opt-In 开关与 `KB-049` 零回归 | `AxisGroup` 新增 `rt::ErrorCode set_pose_window_enabled(bool enabled)`（仅 `standby` 且空队列可写）与 `bool pose_window_enabled() const`（默认 `false`）。当 `pose_window_enabled_ == false` 时，位姿组 blending 仍走既有 `KB-049` `submit_cartesian_blend`；当 `true` 时走 `submit_cartesian_window`（最大 16 段 / 32 件） | 兼顾既有 `check_pose_cartesian_blend` 100% 回归与多段位姿前瞻能力（Codex #4） |
| 8 | 分件 $C^0$ 测地姿态语义与诚实边界 | `GroupCartesianState::Piece` 新增 `bool pose`、`double rotation_start[3][3]`、`double axis[3]`、`double angle`。直线段在裁剪点 $s_{\text{entry}}$ / $s_{\text{exit}}$ 按弧长分数切分原始段测地，得到 $\mathbf{R}_{\text{entry}}$ 与 $\mathbf{R}_{\text{exit}}$；五次 Bézier 拐角件在 TCP 位置走 $C^2$ 拐角的同时，姿态走 $\mathbf{R}_{\text{entry}} \to \mathbf{R}_{\text{exit}}$ 的最短测地（任一件相对角 $\ge \pi - 10^{-6}$ 报 `invalid_argument`）。**显式声明边界（闭合 Codex #5）**：<br>• 拐角位置与姿态均被公差裁剪，不承诺精确穿过未裁剪的中间角点位姿；<br>• 直线↔拐角连接处姿态**$C^0$ 连续、无姿态阶跃**，但不承诺空间角速度 $C^1$ 连续（拐角进入/退出时若前后段角速率不同，存在受 `pose_max_joint_step` 门控的有界角速度跳变） | 杜绝虚假 $C^2$ 姿态承诺，与真实数学性质 100% 一致（Codex #5） |
| 9 | 真实几何预验证、入口超速处理与暂存区原子提交 | **修复 Codex #5/#6 全部三项缺陷**：<br>1. **真实几何预验证**：不再仅采样未裁剪的后继直线，而是按种子链沿**实际裁剪后的拐角件（33 点）+ 新直线件（33 点）**执行 `pose_kinematics_->inverse` + `singularity_margin` + 成员软限位检查，并在每件上按最坏割线步比设置速度上限 $v_{\text{budget}} = 0.5\cdot\text{pose\_max\_joint\_step}/(\max|\Delta q|/\Delta s)$（明确声明：有限采样是工程预检护栏，运行期仍保留逐周期 `pose_max_joint_step` + `margin` 硬门）；<br>2. **入口超速处理**：若当前实时入口速度 `window_entry_velocity_` 高于新计算出的活体段或后继拐角 cap 且当前段剩余距离不足以按 `deceleration`/`jerk` 减速至目标结点速，**原子降级为 `BUFFERED`**（记录 `last_blend_degraded_command`）而非放任超速；<br>3. **原子暂存提交（Staging）**：所有窗口修改与 `cart_window_rebuild()` 在固定容量暂存快照（成员预分配 staging buffer，零堆分配）上完成；仅当重建成功才交换提交至活动窗口，失败时原活动窗口、实时状态、队列与 setpoint 逐位不变 | 彻底消除当前 `cart_window_rebuild()` 失败清空活动窗口违背原子性不变量的缺陷（Codex #6） |

### 3C — TCP 原点线速度与空间角速度回读（`Y5`）

| # | 决策点 | 提案规范 | 理由 |
|---|---|---|---|
| 10 | 物理定义、单位与零回放差异的数据源合同 | 新增 `struct CartesianTwist { geom::Vec3 linear{}; geom::Vec3 angular{}; };` 与只读 `rt::ErrorCode AxisGroup::read_cartesian_twist(CoordSystem cs, PositionSource source, CartesianTwist &out) const`（失败时 `out` 逐位不变；`PCS` 旋转后亦检查全分量有限性，溢出返 `invalid_argument` 且不写 `out`）。<br>**严格物理定义与单位（闭合 Codex #11）**：<br>• `MCS` / `PCS`：`linear` 为 **TCP 原点线速度**（`position_units/cycle`），`angular` 为 **TCP 刚体空间角速度**（`rad/cycle`），二者均在目标坐标系（`MCS` 或静态 `PCS`）坐标轴下表达——因此 `MCS → PCS` 为纯旋转 $\mathbf{R}_{\text{pcs}}^\top \mathbf{v}_{\text{mcs}}$、$\mathbf{R}_{\text{pcs}}^\top \boldsymbol{\omega}_{\text{mcs}}$（不含基座原点平移伴随项）；在 `active_command_.dynamic_pcs` 旋转/平移动态工件帧跟踪期（仅限单段 `cartesian_linear`，`submit_cartesian_window`/`submit_cartesian_blend` 显式拒收活动 `dynamic_pcs`），基础笛卡尔路径切向按瞬时相对旋转 $\mathbf{R}_\Delta = \mathbf{R}_{\text{wp}}\mathbf{R}_{\text{ref}}^\top$ 旋入当前 `MCS` 再投影至 `PCS`，不包含动态 PCS 坐标系自身运动导数 $\dot{\mathbf{T}}_{\text{pcs}}$（显式声明）。<br>• `ACS`：不代表物理 Cartesian Twist，仅按成员槽位透传原始关节速率（`linear = {dq[0..2]}`、`angular = {dq[3..5]}`，不足补零）。<br>**双源速度获取合同（闭合 Codex #1 且保黄金回放不变）**：<br>• `PositionSource::command`：**不修改** `set_synchronized_position` 写入 `AxisSnapshot::command_velocity = 0` 的既有回放契约；改由 `AxisGroup` 根据当前活动运动源求取瞬时命令速度——(a) 活动 `cartesian_linear` 与 `cartesian_.window_` 在 `MCS`/`PCS` 下直接输出解析 $\dot{s}\mathbf{P}'(s)$ 与 $\dot{s}(\theta/L)\mathbf{R}_{\text{start}}\hat{\mathbf{a}}$（零有限差分；活动单段 `dynamic_pcs` 同步左乘 $\mathbf{R}_\Delta$），在 `ACS` 下将上述解析笛卡尔 Twist 经局域自适应中心差分 FK 雅可比求解 $\mathbf{J}(\mathbf{q})\dot{\mathbf{q}} = \boldsymbol{\xi}$ 映射回瞬时关节速率（首次求值前强制检查 $h_j = \max(10^{-7}, 512\varepsilon\max(1,|q_j|)) \le 10^{-2}$，两次对照步长均严格 $\le 10^{-2}$ 且采用非 2 的幂步比 $1.5$，收敛同时要求纯相对步间差 $\le 10^{-3}\|\mathbf{c}\|$ 与尺度稳定输出舍入噪声界 $\le 2.5\times 10^{-4}\|\mathbf{c}\|$；冗余 $N>6$ 取最小范数 $\mathbf{J}^\top(\mathbf{J}\mathbf{J}^\top)^{-1}\boldsymbol{\xi}$，超步长护栏、不收敛或奇异统一返回 `precondition_failed` 且不改 `out`；注：冗余臂含零空间偏好时此回读表示任务一致最小范数关节速率，不含零空间漂移项）；(b) 活动关节 `linear` / `circular` / `joint_window_` 解析计算成员速度 $\dot{\mathbf{q}} = \dot{s}\mathbf{q}_s + \dot{\mathbf{y}}_{\text{lat}}$（其中 `joint_window_` 五次 Bézier 拐角严格按执行器 `sample_window_node` 所用表反解 $u(s)$ 链式求导 $\mathbf{B}'(u)\cdot \frac{du}{ds}\cdot\dot{s}$）；(c) `direct` / `jog` / `group_sync` 读取成员 `snapshot.command_velocity`；(d) `standby` / `interrupted` / `errorstop` 返回零。<br>• `PositionSource::actual`：严格读取成员 `AxisSnapshot::actual_position` 与 `actual_velocity`（由真实伺服/仿真器经 `set_actual_feedback` / `FeedbackGuard` 注入；显式声明：开环无反馈注入时 `set_synchronized_position` 写 `actual_velocity = 0`，故 `actual` 返回零 Twist，绝不伪造测量值） | 彻底破解 `set_synchronized_position` 写零缺陷，并在数值差分可行域内以步长硬上界与纯相对收敛守卫 fail-closed，同时保持黄金回放不变 |
| 11 | 关节速率到 TCP 速度映射与误差/原子性合同 | 当需要将关节速率 $(\mathbf{q}, \dot{\mathbf{q}})$ 经插件映射到 `MCS`/`PCS`（含 `PositionSource::actual` 及 `PositionSource::command` 下的关节空间运动）时：若任一输入非有限报 `invalid_argument`（不改 `out`）；若 $\|\dot{\mathbf{q}}\|_2 \le 10^{-15}$ 直接输出零 Twist；否则沿单位方向 $\hat{\mathbf{d}} = \dot{\mathbf{q}}/\|\dot{\mathbf{q}}\|_2$ 取中心步长 $h = 10^{-7}$ 调用 2 次 `forward` 复合 `active/configured` 工具变换 $\mathbf{T}_{\text{tool}}$（自动包含工具杠杆臂 $\boldsymbol{\omega}_{\text{flange}}\times(\mathbf{R}_{\text{flange}}\mathbf{p}_{\text{tool}})$）。若平移插件 `forward` 返回非 `ok` 错误码，立即透传错误并保持 `out` 原值。前提声明：插件 `forward` 须满足既有 RT 合同（零分配、无锁、确定性）；中心差分数值精度受坐标偏置与步长制约，标准工作空间内相对解析 Jacobian $\mathbf{J}(\mathbf{q})\dot{\mathbf{q}}$ 目标误差 $\le 10^{-8}$（不宣称无条件 $10^{-14}$）。同步提供只读校验辅助 `read_cartesian_twist_from_joints(cs, q, dq, out)` 供上层与测试直接对拍任意 $(\mathbf{q}, \dot{\mathbf{q}})$ | 零虚表 ABI 破坏，明确失败原子性、RT 前提与诚实数值精度界（Codex #11） |

### 3D — L5 6–8 轴（含 `7DOF`）`AxisGroup` 位姿接入闭环（`KB-089` L5 集成）

| # | 决策点 | 提案规范 | 理由 |
|---|---|---|---|
| 12 | 不可变 `SerialChainSpec` 零空间偏好 | 取消 v1 中在 `SerialChain` 上添加可变 `set_preferred_joints` 的提案（闭合 Codex #12）。改为在构造规格 `kin::SerialChainSpec` 中新增可选不可变字段：<br>`std::array<double, SerialChainMaxJoints> preferred_joints{};`<br>`double preference_weight = 0.0;`<br>在 `SerialChain::validate_spec` 构造校验中强制：`std::isfinite(preference_weight) && preference_weight >= 0.0`；当 `preference_weight > 0.0` 时，校验 `[0..joint_count-1]` 全部有限且位于 `[link.min_position, link.max_position]` 区间内。`SerialChain::inverse(...)` 在 `spec_.preference_weight > 0.0` 时以 `spec_.preferred_joints.data()` 构造局部 `SerialChainSolveOptions` 调用 `solve`。`SerialChain` 构造后 100% 不可变 | 消除共享 `const PoseKinematics*` 多组串扰、并发数据竞争与 `MaxJoints` 越界读风险（Codex #12） |
| 13 | 6–8 轴完整尺寸矩阵与内部归一化 | `set_pose_kinematics` 与 `validate_kinematics(KinTransformKind::pose)` 放宽为 `6 <= axes_.size() <= MaxAxes && plugin->joint_count() == axes_.size()`。<br>**完整输入尺寸矩阵（闭合 Codex #7）**：<br>• `ACS`（`submit_linear` / `submit_circular`）：严格要求 `target.size == axes_.size()`（圆弧 `BORDER`/`CENTER` 同时要求 `aux.size == axes_.size()`）。<br>• `MCS` / `PCS`（位姿组 `6 <= N <= 8`）：`submit_linear` 接受 `target.size == 6 || target.size == N`（消费前 6 槽 `[x,y,z,roll,pitch,yaw]`，且若 `size == N` 仍校验全部 `N` 槽有限性）；`submit_circular` 中 `target` 接受 `6` 或 `N`，`BORDER`/`CENTER` 的 `aux` 接受 `3`、`6` 或 `N`（消费前 3 槽位置），`RADIUS` 允许 `aux.size == 0 || aux.size == 3 || aux.size == 6 || aux.size == N`。<br>• **内部归一化**：经 `apply_coordinate_frame` 或 `prevalidate_cartesian` 完成 IK 写入全部 `N` 个关节后，**强制置 `command.target.size = axes_.size()`**，确保下游 `normalize`、`preflight_member_targets`、队列、`cart_tail_joints_` 与窗口 seed 全部完整携带 `N` 个关节。<br>• **往返语义声明**：`read_cartesian(mcs/pcs)` 输出 `out.size = N`，`[0..5]` 为 TCP 位姿 RPY、`[6..N-1]` 为信息性 ACS 关节直通；将读回对象重提交到 `mcs/pcs` 保证 **TCP 位姿往返（$\le 10^{-8}$）**，不保证冗余关节角逐位还原（受零空间偏好与 seed 决定） | 完整闭合 `target.size` / `aux.size` / seed / 限位预检全链路（Codex #7） |

### 3E — `KB-054` ACS 直线路径欧氏归一化选项

| # | 决策点 | 提案规范 | 理由 |
|---|---|---|---|
| 14 | 三态 `LinearPathMetric` 继承与尺度稳定范数 | 新增 `enum class LinearPathMetric { group_default, max_axis, euclidean };`：`GroupCommand::linear_metric = LinearPathMetric::group_default`；`AxisGroup` 新增 `set_linear_path_metric(LinearPathMetric)`（仅接受 `max_axis` / `euclidean`，传入 `group_default` 报 `invalid_argument`，仅 `standby` 且空队列可写，默认 `max_axis`）与 `linear_path_metric() const`。提交时 `submit_linear` 将 `group_default` 立即快照解析为组当前默认度量（队列中已有命令不受后续修改影响）。欧氏距离使用防溢出/下溢的**尺度稳定范数**：令 $m = \max_i |\Delta q_i|$，若 $m == 0$ 则 $L = 0$，否则 $L = m\sqrt{\sum_{i=0}^{N-1} (\Delta q_i / m)^2}$ | 清晰区分“继承组配置”与“显式指定 `max_axis`”，并消除极大/极小坐标平方溢出下溢（Codex #13） |
| 15 | 欧氏度量适用域与跨模块交互边界 | **明确适用域与交互合同（闭合 Codex #13 / 签发审校 P2-2）**：<br>• 生效路径：作用于 `GroupPathKind::linear` 的共享标量路径（即 ACS 直线与 `interpolation_space == joint` 下的 MCS/PCS 关节直线）；显式声明：在混合单位关节（如弧度+米）上该范数为**关节坐标矢量 $L_2$ 范数**，并非物理 TCP 欧氏速度（真 TCP 速度须使用 `InterpolationSpace::cartesian`）。<br>• `Y7` `GroupTakeoverConnector`：沿路基矢 $\mathbf{q}_s = \Delta \mathbf{q} / L$ 自动采用同一 `L`（接管入口投影 `s_dot0 = dot(q_dot, q_s)/dot(q_s, q_s)` 与残差分解保持一致）。在 `plan_linear_vector` / `plan_linear_vector_stop` 启用 `euclidean_metric` 时，将横向残差每轴速度预算按 $1/\sqrt{N}$ 缩放，并在 `validate_linear_profiles` 中分别以真实解析入口范数 $\|\mathbf{v}_{\text{analytic},0}\|_2$ 与真实离散入口范数 $\|\mathbf{v}_{\text{actual},0}\|_2$（不拼接逐轴取最大值的虚拟向量）对全轨迹逐周期校验解析与离散 $L_2$ 速度上限 $\le \max(v_{\text{cmd}}, v_{\text{entry},L_2}) + 10^{-9}$（入预算后锁定 $\le v_{\text{cmd}} + 10^{-9}$）；非向量的传统标量 `plan()` 仍遵循 Y7 既定 $\beta=0.5$ 分预算（且两项正交分量按勾股满足 $\|\mathbf{v}\|_2 \le \sqrt{0.5^2+0.5^2} v_{\text{cmd}} \approx 0.707 v_{\text{cmd}}$，含入口超速时渐进衰减至 $v_{\text{cmd}}$）。<br>• `A5` `GroupLookaheadWindow`：A5 窗口本身已原生采用 $N$ 维欧氏弧长（`KB-031`/`KB-032`），与 `euclidean` 天然一致；窗口激活期不按单命令混用度量。<br>• `BS3.6` `apply_coordinate_frame` 双空间限速：采样步长 `parameter_step` 按同一解析后的度量（`max_axis` 或 `euclidean`）计算，避免双空间缩放比例失配。<br>• `dynamic_pcs`：动态跟踪叠加的实时工件速度不在静态路径标量限速预算内（显式声明） | 完整闭合度量与 Y7 向量连接器（含多轴残差全程 $L_2$ 限速与 GroupStop）/ A5 / BS3.6 / 动态 PCS 交互盲区 |

---

## 3. 退化与拒绝规则（Degradation & Rejection Rules）

| 输入 / 状态组合 | 语义与处理 | 错误码 / 可观测输出 |
|---|---|---|
| `CircPlaneMode::spatial_3d` + `InterpolationSpace::joint` 或 2 轴平移插件 / 无插件恒等组 | 非完整 3D 笛卡尔空间 | `unsupported` |
| `spatial_3d` + `circ_plane_normal` 非有限或 $\|\mathbf{n}\| \le 10^{-12}$ | 平面法向无效 | `invalid_argument` |
| 3D `BORDER` 共线（$\|\mathbf{a}\times\mathbf{b}\| \le 10^{-12}\|\mathbf{a}\|\|\mathbf{b}\|$）/ 点重合 / $R > \text{chord}\times 10^6$ / $|\hat{\mathbf{n}}_{\text{tri}}\cdot\hat{\mathbf{n}}_{\text{ref}}| < 10^{-6}$ / `path_choice` 冲突 | 退化几何或方向歧义，绝不降级直线 | `invalid_argument` |
| `CircMode::center` + 零半径 / 不共面（$|\mathbf{r}\cdot\hat{\mathbf{n}}| > 10^{-9} R_0$ 或面内投影退化）/ 半径不一致（$|R_1-R_0| > 10^{-9} R_0$） | 严格尺度比例共面与圆周一致契约拒绝，不产生零平面基或终点跳变 | `invalid_argument` |
| `CircMode::radius` + 非有限半径 / $|R|\le 10^{-12}$ / 弦长 $\le 10^{-12}$ / $d > 2R(1+10^{-12})$ / 弦不在法向平面内（$|\mathbf{d}\cdot\hat{\mathbf{n}}| > 10^{-9} d$ 或面内投影退化） | 不可成圆或平面冲突 | `invalid_argument` |
| `CircMode::radius` + `MCS`/`PCS` + `InterpolationSpace::joint`（已绑定运动学插件） | 笛卡尔标量半径无法在一般插件关节域直接混用单位 | `unsupported` |
| 位姿窗口关闭（`pose_window_enabled() == false`）提交 6R 连续第 3 段 blending | 保持 `KB-049` 链不可扩展既有语义 | `unsupported` |
| 位姿窗口开启（`true`）：任一件测地角 $\ge \pi - 10^{-6}$；或裁剪拐角/新直线 33 采样预验证 IK 不可达 / 低于 margin / 越软限位 | 原子拒绝，原活动窗口、速度与队列完全不受影响（不写 `last_blend_degraded_command`） | `invalid_argument` / `infeasible` / `precondition_failed` / `out_of_range` |
| 位姿窗口开启（`true`）：反折（$\text{dot} \le -0.999$）、过迟、拐角件骑行中、工具/载荷号变更、入口超速/正加速度无法在剩余活体段保持前向单调、拐角零速或周期数超 $10^{15}$ 上界、暂存 `rebuild` 不可行 | 仅在 `prepare_cartesian_linear` 与 `queue_.push_back` 均成功后记录降级并原子降级 `BUFFERED`（不清空/不中断活动窗口） | `ok` + `last_blend_degraded_command() == cmd.command_id` |
| 笛卡尔窗口运行中 `GroupStop` 在剩余路径上按给定 `dec`/`jerk` 无法制动且当前非静止（$|v| > 10^{-12}$ 或 $|a| > 10^{-12}$） | 绝不丢弃当前速度假报静止，完整保留原活动窗口 | `infeasible` |
| `read_cartesian_twist` 传入 `WCS/FCS/TCS` 或空/禁用组；或平移插件 `forward` 失败 | 不修改 `out` | `unsupported` / `invalid_argument` / 透传插件错误码 |
| `set_pose_kinematics` 传入 `< 6` 或 `> 8` 轴或 `plugin->joint_count() != axes_.size()` | 维度不匹配 | `invalid_argument` |
| `SerialChainSpec` 含负/非有限 `preference_weight`，或 `preference_weight > 0` 时 `preferred_joints[0..N-1]` 非有限或越关节限位 | 构造标记无效（`joint_count() == 0`） | `set_pose_kinematics` / `solve` 返回 `invalid_argument` |
| `set_linear_path_metric(group_default)` 或运行中/非空队列修改 `set_linear_path_metric` / `set_pose_window_enabled` | 配置窗口外或非法枚举值 | `invalid_argument` |

---

## 4. 验收指标与既有合同迁移对照表（Acceptance & Regression Matrix）

### 4.1 新增能力定量验收指标

| # | 验收维度 | 度量口径 | 门槛 |
|---|---|---|---|
| 1 | 3D 空间圆弧精度、斜平面、180° 半圆与 $10^6$ 偏置 | 任意斜平面（含 XZ、YZ、45° 倾斜与 $10^6$ 偏置）`BORDER` / `CENTER`（含半圆与 $2\pi$ 整圆）/ `RADIUS`（正劣弧/负优弧 × CW/CCW）及刚体旋转等价 Oracle | 半径误差 $\le 10^{-9}$；$\|\mathbf{q}_s\|=1\pm 10^{-12}$；$\|\mathbf{q}_{ss}\|=1/R\pm 10^{-10}$；$\|\mathbf{q}_{sss}\|=1/R^2\pm 10^{-10}$；整圆回原点残差 $\le 10^{-9}$ 且中点抵达对跖点；数值差分 $\le 10^{-8}$ |
| 2 | 6R 位姿前瞻窗口（Opt-In）性能、连续性与原子性 | 6 段 6R 折线（各自不同中间姿态）：节拍 vs 全停基线；TCP 离路径公差带；分件 SLERP Oracle；运行中注入不可达扩展与 `rebuild` 失败验证原窗口零扰动；GroupStop 停稳在轨迹上 | 总周期 $\le 0.85\times$ 停车基线；TCP 偏离 $\le \text{tol} + 10^{-9}$；分件旋转矩阵 vs SLERP $\le 10^{-8}$；全周期 `max_joint_step` 守门通过；失败扩展后原窗口终态与未注入时逐位一致 |
| 3 | Twist 回读双源验证 | ① 活动笛卡尔直线/3D 圆弧/窗口下 `read_cartesian_twist(..., command)` vs 数值位置/旋转差分；② 活动关节运动下 `command` 与真实注入 `set_actual_feedback` 下 `actual` 对比独立解析刚体雅可比 $\mathbf{J}(\mathbf{q})\dot{\mathbf{q}}$（含 `pose_tool` 杠杆臂与 `pcs` 旋转）；③ 静止与空载开环 `actual` 为零验证 | 解析与方向差分均满足：各线/角速度分量最大误差 $\le 10^{-8}$；失败时 `out` 逐位不变 |
| 4 | 7DOF `SerialChain` L5 端到端闭环 | 7 轴 `AxisGroup` + 不可变 `SerialChainSpec` 零空间偏好：`target.size == 6` 与 `7` 两种输入、`MCS`/`PCS` 队列、位姿前瞻窗口、`read_cartesian`（验证 TCP 往返 $\le 10^{-8}$ 与槽 6 透传）及 `read_cartesian_twist`；加入 `a2_alloc_guard_tests` 冻结零分配门 | TCP 位置/旋转误差 $\le 10^{-8}$；开启偏好时零空间姿态显著贴近偏好值；周期路径 0 次堆分配 |
| 5 | `KB-054` 欧氏度量与跨模块联动 | 4 轴对角线 $(0,0,0,0)\to(1,1,1,1)$ 对比 `max_axis` vs `euclidean`；极大/极小尺度防溢出；Y7 接管在 `euclidean` 下连续且无超限；BS3.6 双空间限速按同度量一致 | `max_axis` 保持既有行为；`euclidean` 下静起段最大欧氏合速度 $\le v_{\text{cmd}} + 10^{-9}$、巡航速度误差 $\le 10^{-3} v_{\text{cmd}}$；Y7 接管/停止期遵循 §2 #15 继承入口上限 $\le \max(v_{\text{cmd}}, v_{\text{entry},L_2}) + 10^{-9}$ 并在入预算后锁定 $\le v_{\text{cmd}} + 10^{-9}$ |
| 6 | 全门禁护栏 | 全量 CTest + `cmake/rt_safety_scan.cmake` + `plcopen_core_replay_regression`（11 份内核回放）+ `cmake/verify_replay_fixtures.cmake`（18 份夹具）+ `a2_alloc_guard_tests` | 100% CTest 通过；RT scan 0 违规；11/11 内核回放逐周期匹配且 18/18 回放夹具完整校验通过（0 夹具改动） |

### 4.2 既有测试合同处置登记（显式，无偷改）

| 既有测试位置 | 原断言内容 | v2 处置方式 |
|---|---|---|
| `core/test/a3_circular_tests.cpp:320-332` | `CircMode::center` / `radius` 返回 `unsupported` | **经批准的声明升级**（落位 `plcopen-motion-part4-circular-matrix.md` v2）：替换为 `CENTER`/`RADIUS` 合法验收与非法几何（半径不等、$2|R|<d$）拒绝断言 |
| `core/test/a3_circular_tests.cpp:543-553` | FB 提交 `CircMode::center`（`R_start=1 != R_end=2`）返回 `unsupported` | **经批准的声明升级**：更新断言期望码为 `invalid_argument`（半径不一致拒绝），并补充合法 `CENTER` FB 生命周期通过用例 |
| `core/test/r3_group_fb_tests.cpp:1178-1185` | `CircMode::center`（`R_start=1 != R_end=sqrt(2)`）原子拒绝期望 `unsupported` | **同批 `CENTER` v2 升级联动**：scenario 14 改期望 `invalid_argument`（半径不一致原子拒绝），新增 scenario 15（`CircPlaneMode::spatial_3d` 在关节组）保留 `unsupported` 原子拒绝断言 |
| `core/test/state_transition_matrix_tests.cpp:1696-1698` | `CircMode::center` 作为“非法圆弧几何模式”拒绝测试 | **同批 `CENTER` v2 升级联动**：改为 `static_cast<CircMode>(99)` 与 `static_cast<CircPlaneMode>(99)` 校验非法枚举拒绝（与第 1613 行 `BufferMode(99)` 一致） |
| `core/test/cartesian_tests.cpp:1031-1224` | `check_pose_cartesian_blend`（单测地轴）与 `check_pose_cartesian_blend_boundaries` | **原样保留零修改**（因 `pose_window_enabled_` 默认 `false`，走既有 `KB-049` 路径） |
| `core/test/cartesian_tests.cpp:1254-1540` | SCARA/6R XY 螺旋圆弧与 `relative`/blending/identity 拒绝表 | **原样保留零修改**（因 `circ_plane_mode` 默认 `xy_helical`，所有既有断言 100% 保留） |
| 18 份 `testdata/replay/*.jsonl` | 全部黄金轨迹与命令速度回放 | **原样保留零修改、不重录** |

---

## 5. 不做（Explicit Out-of-Scope）

- 不改动 `AxisModel::set_synchronized_position` 写入 `AxisSnapshot::command_velocity = 0` 的既有契约（保障 18 份黄金回放逐位不变）；
- 不实现位姿前瞻窗口连接处的 $C^1$/$C^2$ 空间角加速度连续 $SO(3)$ 样条（本批诚实交付 $C^0$ 分件测地 + `pose_max_joint_step` 门控）；
- 不实现笛卡尔前瞻窗口内的圆弧-直线自动公差带拐角（仅直线段入笛卡尔窗口；关节域 `A5` 圆弧保持 `KB-033`）；
- 不在 `read_cartesian_twist` 中计入动态跟踪 `PCS` 坐标系自身的运动时间导数 $\dot{\mathbf{T}}_{\text{pcs}}$；
- 不修改 `kin::Kinematics` / `kin::PoseKinematics` 纯虚基类签名；不进入 Step 4（`T6/T11`）或 Step 5（`Y7b2b`）范围。

---

## 6. 实现与验收记录（2026-11-29，`KB-107`）

- **3A（三维任意平面圆弧 + `CENTER`/`RADIUS`）**：`core/geom/geometry.h` 扩展 `ArcSegment` 正交基 `{u, v}` 与 `spatial` 标志，新增 `make_arc_center_xy`、`make_arc_radius_xy`、`make_spatial_arc_border`、`make_spatial_arc_center`、`make_spatial_arc_radius` 及完整 3D Frenet 导数；`core/axis/group.h`、`core/axis/group_cartesian_impl.h` 与 `core/axis/group_pose_frames_impl.h` 新增独立字段 `circ_plane_mode`、`circ_plane_normal`（PCS 仅旋转不平移）、`circ_radius`（标量不变量），在关节域与笛卡尔域全量支持 `BORDER`/`CENTER`/`RADIUS`。
- **3B（Opt-in 6–8 轴位姿前瞻窗口与原子暂存）**：`core/axis/group_cartesian.h` 扩展 `Piece` 位姿测地字段与预分配 `staging_window_`；`AxisGroup` 新增 `set_pose_window_enabled(bool)`（默认 `false` 保持 `KB-049`）；`submit_cartesian_window` 与 `cart_window_rebuild_storage` 在暂存区执行实际裁剪拐角 + 新直线 33 点 IK/奇异/软限位预检、入口超速与前向单调性校验，仅成功后原子交换提交。
- **3C（双源 `read_cartesian_twist`）**：`core/axis/group_takeover_connector.h` 新增 `sample_lateral_velocities`；`core/axis/group_pose_frames_impl.h` 实现 `read_cartesian_twist` 与 `read_cartesian_twist_from_joints`，在不改动 `AxisModel::set_synchronized_position`（保障 18 份黄金回放逐位零差异）的前提下提供解析命令速度与真实 `actual_velocity` 反馈 Twist 回读。
- **3D（L5 7DOF `SerialChain` 接入与不可变零空间偏好）**：`core/kin/serial_chain.h` 在 `SerialChainSpec` 中新增构造期校验的不可变 `preferred_joints` / `preference_weight`；`AxisGroup` 位姿接入放宽至 `6 <= N <= 8` 并完成 `target.size` 归一化到 `N`。
- **3E（`KB-054` 欧氏路径归一化）**：`AxisGroup` 与 `GroupCommand` 新增三态 `LinearPathMetric`（`group_default`/`max_axis`/`euclidean`）、防溢出/下溢尺度稳定 $L_2$ 范数，并同步对齐 `BS3.6` 双空间限速与 `Y7` 接管。
- **验收证据**：新增 `core/test/y5_cartesian_symmetry_tests.cpp`（`plcopen_core_y5_cartesian_symmetry_tests`），同步迁移 §4.2 登记的四处 v1 `CENTER`/`RADIUS` 占位断言，并将 7DOF `SerialChain` 位姿窗口、`read_cartesian_twist` 与 3D 空间弧采样纳入 `plcopen_core_a2_alloc_guard` 20,000 周期零分配门。
- **Codex `gpt-6-astra` 多轮独立审校与全量加固（2026-11-29）**：
  - **第一轮审校（1 P0 + 6 P1 + 5 P2 + 5 P3）**：完成窗口周期数 $\le 10^{15}$ 上界防 UB、真实 `v_in` 拐角计时与零速拒绝、`RADIUS` 直接 `2*asin` 构基、空间 `CENTER`/`RADIUS` 严格尺度比例容差与投影预检、`XY CENTER` 整圆终拍精确端点、插件 `MCS`/`PCS` 关节插补 `RADIUS` 显式报 `unsupported`、`cart_window_stop` 无法制动且未静止时保留活窗口返 `infeasible`、Pose `read_cartesian_twist_from_joints` 严格 2 次 `forward`（`R_plus * R_minus^T`）及极端范数阈值/溢出修复。
  - **第二轮复审（0 P0 + 3 P1 + 3 P2 + 2 P3）**：关闭 `ArcSegment::local_basis` `RADIUS` 无消减半角采样、活动笛卡尔 `ACS` 雅可比求解、关节窗口拐角 `B'(u) * du/ds` 精确表反解导数、Rolle 区间定界 `profile_monotonic_ok`、`KB-049` 降级写序与 `PCS` 旋转后有限性校验、有界测试循环与回归矩阵扩展。
  - **第三–四轮签发审校与数学极限闭合**：① `solve_cartesian_joint_velocities` 在**首次求值前**强制检查 $h = \max(10^{-7}, 512\varepsilon\max(1,|q_j|)) \le 10^{-2}$，两次对照步长均严格 $\le 10^{-2}$（非 2 的幂步比 $1.5$），收敛同时检查纯相对差 $\le 10^{-3}\|\mathbf{c}\|$ 与尺度稳定输出舍入噪声界 $\le 2.5\times 10^{-4}\|\mathbf{c}\|$，在 $q_0=10^8$ 的 $\sin(q_0)$ 与 $10^{10}+q_0$ 偏置上收敛，并在 $q_0=2^{45}$ 的 $10^{-3}\sin(q_0)$ 反例上原子返回 `precondition_failed`；② 活动单段 `dynamic_pcs` 跟踪期按瞬时 $\mathbf{R}_\Delta = \mathbf{R}_{\text{wp}}\mathbf{R}_{\text{ref}}^\top$ 旋转路径切向与角速度，且 `submit_cartesian_window`/`submit_cartesian_blend` 显式拒收活动 `dynamic_pcs`（`unsupported`）；③ `AxisGroup::verify_profile_monotonic` 用于执行 §2 #9 活体入口超速（含正加速度滑行超速）护栏（在无量纲归一化时间 $u = x/T \in [0, 1]$ 上纳入 $j_u=0$ 根/重根顶点并无条件将全部内部 `a_breaks` 提升入 `v_breaks`，已实测拒收 $T=2^{40}, e=2^{-31}$ 重根五次纯位置越界反例与 $T=1$ 内部反转及位置越界段并接受 $T=10^{12}$ 合法单调段；非超速段保留 `KB-049`/`KB-073`/`KB-086` 既有准入合同）；④ `GroupTakeoverConnector::plan_linear_vector` / `plan_linear_vector_stop` / `validate_linear_profiles` 贯穿 `euclidean_metric`，分别以真实解析与真实离散入口 $L_2$ 范数校验全轨迹；⑤ 补齐 `y5_cartesian_symmetry_tests.cpp` 全部回归与实测 Oracle（7DOF 6 槽解析 DH 最小范数、`#13` 精确裁剪余段 `min_tail_cycles` 基线对照、7DOF 圆弧 14 组合终点位姿、动态 PCS 输送带位移与转台转向及窗口拼接拒绝、活动 Tool 1 隔离与**排队 Tool 2 运行中**实时 TCP 位姿+Twist 校验、`#14b` 非零残差全轨迹 $L_2$ 校验、$q_0=2^{45}$ 拒收及 $T=2^{40}$ 重根五次单测）。
  - **门禁与回放口径**：全量 CTest `106/106` 通过（含 `plcopen_core_replay_regression` 11/11 内核回放逐拍匹配与 `plcopen_core_a2_alloc_guard` 20,000 冻结周期 0 堆分配）、`cmake/rt_safety_scan.cmake`（33 文件 0 违规）、`cmake/verify_replay_fixtures.cmake`（18 份夹具 / 2,409 样本校验通过，0 夹具改动）。
