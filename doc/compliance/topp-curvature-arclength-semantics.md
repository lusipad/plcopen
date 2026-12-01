# Math-Max Step 2：`KB-059` 严格弧长重参数化与 `Y3′` 曲率感知离散 TOPP 执行器语义矩阵（草案）

> 状态：**已批准（2026-11-28，维护者，按 v1 全范围）；已实现（KB-106）**。
> 本文件是 `ROADMAP.md` 5 步“数学极致化（Math-Max）”封顶队列 **Step 2** 的规范验收规格（normative）。
> 上位参照：[algorithm-contracts.md](../design/core/algorithm-contracts.md)（§3 组路径运动 / TOPP 与附注 #3）、
> [known-boundaries.md](known-boundaries.md)（`KB-059`、`KB-060`、`KB-061`、`KB-062`、`KB-063`、`KB-065`）、
> [commercial-gate-evidence.md](commercial-gate-evidence.md)（商用级 #2 轨迹精度口径）。

## 1. 定位与不变量

Step 2 旨在彻底清零两处核心算法层的数学近似妥协：
1. **`KB-059` 几何弧长近似清零**：`CubicBezierSegment` 与 `QuadraticBlendSegment` 此前采用 $u = s/L$ 线性参数化与 32 段弦长求和，导致切矢模长波动（$|\mathbf{q}_s| \in [0.85, 1.28]$）、非正交（$\mathbf{q}_s \cdot \mathbf{q}_{ss} \neq 0$）且违背 Frenet 三阶恒等式（$\mathbf{q}_s \cdot \mathbf{q}_{sss} \neq -\|\mathbf{q}_{ss}\|^2$）；
2. **`KB-065` TOPP 执行器曲率盲区清零**：`topp_executor.h` 此前仅取路径中点切矢构造均匀弧长 `Profile1D`，丢失了 TOPP 相平面曲线 $\dot{s}(s)$ 的曲率变速分布（高曲率段未减速、直道未贴限，紧弧段易超轴向心加速度包络）。

**不改变以下既有合同**：

| 合同 | 保持 |
|---|---|
| `LineSegment` / `ArcSegment` / `QuinticBlendSegment` | 既有构造、65 点 `QuinticBlendSegment` 弧长表（`KB-075`）、采样与导数契约逐位不变 |
| 18 份黄金回放语料与现有 `AxisGroup` 外部 FB 签名 | 逐周期零差异；`AxisGroup` 外部接管与 `GroupCommand` 公共接口本批不动 |
| `L0–L4` 无 PLCopen 语义约束与 RT 纪律 | `core/geom`、`core/plan`、`core/exec` 零 PLCopen 语义；所有周期采样路径严格满足 `rt_safety_scan`（零堆分配、零阻塞锁、无异常、无系统调用、无浮点时间累加、有界时间复杂度） |

## 2. 决策点（提案）

| 决策点 | 提案 | 理由 |
|---|---|---|
| `D01` 5 点 Gauss-Legendre 弧长积分与 65 点累积表（`KB-059` 收口） | `CubicBezierSegment` 与 `QuadraticBlendSegment` 各自内嵌 `static constexpr std::size_t TableSize = 65` 与 `double cumulative[TableSize]`。在 `make_cubic_bezier` / `make_quadratic_blend`（规划域）中，对 `[0, 1]` 均匀划分的 64 个子区间各执行 5 点 Gauss-Legendre 求积，计算精确累积弧长 $s(u_k)$ 与总弧长 $L = s(1)$ | 5 点 Gauss-Legendre 对最高 9 次多项式被积函数精确求积，规划期一次性计算可将总弧长与表点误差压至 $10^{-11}$ 量级，消除 32 弦长折线误差（约 $2\times 10^{-4}$） |
| `D02` 有界区间二分 + 2 步括号内 Newton-Raphson 反演 $u(s)$ | 定义统一弧长反演 helper：给定 $s \in [0, L]$，先对单调递增表 `cumulative[65]` 执行二分查找定位唯一子区间 $[u_k, u_{k+1}]$ 并线性插值初值 $u^{(0)}$；随后执行固定 **2 步**括号内 Newton 修正：$u^{(m+1)} = u^{(m)} - (s_{\text{GL}}(u_k, u^{(m)}) + s_k - s) / \|\mathbf{B}'(u^{(m)})\|$。若求导分母 $\|\mathbf{B}'\| \le 10^{-15}$ 或步后越出 $[u_k, u_{k+1}]$，回退安全钳位/区间中点（不跳过区间边界） | 固定 6 次二分 + 2 次 Newton 为严格 $O(1)$ 有界操作，兼顾实时确定性与机器精度级别弧长反演（稳速弦长波动 `< 0.01%`），无迭代不收敛风险 |
| `D03` 严格弧长链式导数统一（$\mathbf{q}_s, \mathbf{q}_{ss}, \mathbf{q}_{sss}$） | `CubicBezierSegment` 与 `QuadraticBlendSegment` 的 `sample`、`tangent`、`path_derivative`、`path_second_derivative` 与 `path_third_derivative` 全部改由精确反演参数 $u(s)$ 驱动，并使用与 `QuinticBlendSegment` 同源的弧长链式法则：<br>$\mathbf{q}_s = \frac{\mathbf{d}_1}{\sigma}$，$\mathbf{q}_{ss} = \frac{\mathbf{d}_2 \sigma^2 - \mathbf{d}_1(\mathbf{d}_2\cdot\mathbf{d}_1)}{\sigma^4}$，$\mathbf{q}_{sss} = \frac{\mathbf{d}_3 \sigma^2 - 3\mathbf{d}_2\alpha + \mathbf{d}_1(4\alpha^2/\sigma^2 - \beta)}{\sigma^5}$（其中 $\sigma = \|\mathbf{d}_1\|, \alpha = \mathbf{d}_1\cdot\mathbf{d}_2, \beta = \|\mathbf{d}_2\|^2 + \mathbf{d}_1\cdot\mathbf{d}_3$） | 使全曲线族严格满足 $\|\mathbf{q}_s\| = 1$、$\mathbf{q}_s \cdot \mathbf{q}_{ss} = 0$ 与 Frenet 三阶恒等式 $\mathbf{q}_s \cdot \mathbf{q}_{sss} = -\|\mathbf{q}_{ss}\|^2$；注意二次曲线 $\mathbf{d}_3 = \mathbf{0}$，但因弧长因子 $\sigma(u)$ 非常数，其弧长三阶导 $\mathbf{q}_{sss}(s) \neq \mathbf{0}$ |
| `D04` `ToppVelocityProfile` 相平面时间表与 Layer 2 统一输出 | `ToppVelocityProfile` 扩展：`double cumulative_time[MaxGrid]`（记录各网格点累积连续时间 $t_k$，满足 $t_0 = 0, t_N = T_{\text{TOPP}}$）与 `std::int64_t quantized_cycles`（$M = \max(1, \lceil T_{\text{TOPP}} \rceil)$；空路径为 `0`）。新增 `solve_topp_profile_l2_jerk`，使 Layer 2 jerk-aware 求解器与 Layer 1 一样输出完整 `ToppVelocityProfile` | 保留规划域相平面曲线 $\dot{s}(s_k)$ 与各格点时间映射，不再在执行器出口把高维相平面压缩退化为单一标量斜坡 |
| `D05` 保包络时间拉伸（$\eta$-Scaling）与周期级采样器 `sample_topp_cycle` | 令整数周期总数 $M = \text{profile.quantized\_cycles}$，定义保包络时间压缩因子 $\eta = T_{\text{TOPP}} / M \in (0, 1]$。给定整型周期 `rt::CycleTick tick`（$m = \text{tick.cycles}$）：<br>- $m \le 0$ 返回 $(0, 0, 0)$；$m \ge M$ 精确返回 $(L, 0, 0)$；<br>- 否则计算连续相平面时刻 $\tau = m \cdot \eta \in (0, T_{\text{TOPP}})$，在 `cumulative_time` 中二分定位 $t_k \le \tau \le t_{k+1}$。区间内 $\Delta t_k = t_{k+1} - t_k$、$\ddot{s}_k = (\dot{s}_{k+1} - \dot{s}_k)/\Delta t_k$、$\delta t = \tau - t_k$，解析输出：<br>$s(m) = \text{clamp}(s_k + \dot{s}_k \delta t + \frac{1}{2}\ddot{s}_k \delta t^2, 0, L)$，$\dot{s}_{\text{cycle}}(m) = \eta(\dot{s}_k + \ddot{s}_k \delta t)$，$\ddot{s}_{\text{cycle}}(m) = \eta^2 \ddot{s}_k$ | 因为 $\eta \le 1$，将连续时间剖面等比例拉伸至整周期边界 $M \ge T_{\text{TOPP}}$ 会使实际 $\dot{s}_{\text{cycle}}$ 乘以 $\eta \le 1$、$\ddot{s}_{\text{cycle}}$ 乘以 $\eta^2 \le 1$，**构造性保证不突破 TOPP-RA 的任何速度/加速度/向心极限**，同时严格保证第 $M$ 拍静止到达终点 |
| `D06` 关节空间全阶映射采样器 `sample_topp_joint_state` | 提供 `ToppJointSample { geom::Vec3 position; geom::Vec3 velocity; geom::Vec3 acceleration; }` 与 `sample_topp_joint_state(path, vp, tick)`：调用 `sample_topp_cycle` 得 $(s, \dot{s}, \ddot{s})$，再由链式法则计算 $\mathbf{q} = \text{path.sample}(s)$、$\dot{\mathbf{q}} = \mathbf{q}_s(s)\dot{s}$、$\ddot{\mathbf{q}} = \mathbf{q}_{ss}(s)\dot{s}^2 + \mathbf{q}_s(s)\ddot{s}$ | 把曲线曲率产生的向心加速度项 $\mathbf{q}_{ss}\dot{s}^2$ 显式纳入周期采样输出与验证，彻底对齐算法合同 §3 |
| `D07` 全包络向心检验 `verify_topp_joint_limits` 与多点 `effective_scalar_limits` | 1. 新增 `verify_topp_joint_limits(path, vp, limits)` 在全周期 $m \in [0, M]$ 上检验三维轴速度 $|\dot{q}_i| \le v_{\max,i} \cdot \text{tol}$ **及含向心项的三维轴总加速度** $|\ddot{q}_i| \le a_{\max,i} \cdot \text{tol}$；<br>2. 将既有 `effective_scalar_limits` 从单中点采样升级为 **17 点均匀采样取最坏切矢包络** $\max_k |q_{s,i}(s_k)|$，修复既有的标量退化路径在曲率旋转路径上中点切矢低估非中点轴速度的隐患；<br>3. `plan_topp_profiled` / `plan_topp_profiled_jerk` 保留既有返回类型与标量 `Profile1D` 兼容性，同时在 `ToppProfileResult` 中或通过新增 `plan_topp_curvature_aware` / `plan_topp_curvature_aware_jerk` 交付曲率感知 `ToppVelocityProfile` 与 `curvature_verified`（基于真实全周期向心检验） | 既保持既有 `plan_topp_profiled` 消费者逐字节兼容，又通过新入口交付真正曲率感知、向心全校验的离散周期执行器 |
| `D08` `ArcLengthTable<Capacity>` 同步精确化 | `geom::ArcLengthTable<Capacity>` 保持接口与边界行为不变，在 `CubicBezierSegment` 与 `QuadraticBlendSegment` 重参数化后天然消费其精确 `length()` 与采样映射 | 与 `KB-059` 既有工具边界一致 |

## 3. 退化与拒绝规则（显式，进验收测试）

| # | 输入 / 状态 | 预期行为 | 验收方式 |
|---|---|---|---|
| 1 | `make_cubic_bezier` 控制点全部重合、含 `NaN`/`±Inf` 或总弧长 $\le 10^{-12}$ | 返回 `rt::ErrorCode::invalid_argument` | 构造拒绝单测 |
| 2 | `make_quadratic_blend` 非法容差（$\le 0$ / `NaN` / `Inf`）、共零点、长度 $\le 10^{-12}$ 或偏差 $> \text{tol} + 10^{-12}$ | 分别返回 `invalid_argument` / `out_of_range` | 构造拒绝单测 |
| 3 | 二次/三次 Bézier 退化为直线段或控制点具有局部高曲率尖峰（如 S 弯、急弯 $\mathbf{d}_1$ 骤缩） | 括号内 2 步 Newton 越界时自动钳位区间，单调映射不翻转、$\|\mathbf{q}_s\| = 1 \pm 10^{-9}$ | 弧长重参数化几何 Oracle |
| 4 | `solve_topp_profile_l1` / `solve_topp_profile_l2_jerk` 传入 `grid_size < 2` 或 `grid_size + 1 > MaxGrid`（`1024`） | 返回 `rt::ErrorCode::invalid_argument` | TOPP 边界单测 |
| 5 | `solve_topp_profile_l1` / `solve_topp_profile_l2_jerk` 传入空路径（`L <= 0`） | 返回 `quantized_cycles = 0, optimal_time = 0.0, grid_points = 1`，采样始终返回 $(0, 0, 0)$ | 空路径单测 |
| 6 | 三轴限值全部为零或不可行（$v_{\max}=0$ 或 $a_{\max}=0$ 或 $j_{\max}=0$） | 返回 `rt::ErrorCode::infeasible` | 不可行限值单测 |
| 7 | `sample_topp_cycle` 收到越界负周期 `tick < 0` 或超出终点 `tick >= quantized_cycles` | 分别严格返回 $(0, 0, 0)$ 与 $(L, 0, 0)$，无越界访问 | 采样钳位单测 |
| 8 | 含高曲率弯道（如紧圆弧 $R=0.5$ 或 S 形三次 Bézier）在 `plan_topp_curvature_aware` 下逐周期采样 | 弯道中段 $\dot{s}_{\text{cycle}}$ 自动降低，直道/缓弯贴近限值；全周期轴速度与总加速度（含 $\mathbf{q}_{ss}\dot{s}^2$ 向心项）100% 在限内 | 紧弯道向心全包络测试 |
| 9 | 紧弯道场景下对比曲率感知采样与全段按最坏曲率限速的保守均匀标量剖面 | 曲率感知离散周期总时长 $M$ 显著更短（快 $\ge 15\%$），同时全周期不超限 | TOPP 效率对比 Oracle |
| 10 | 校验 `cumulative_time` 非单调或 `grid_points < 2` 的非法 `ToppVelocityProfile` 输入 | `sample_topp_cycle` 安全返回 $(0, 0, 0)$，不触发除零或 `NaN` | 健壮性边界单测 |

## 4. 纯软件验收指标

| 指标 | 硬门 |
|---|---|
| 单位切矢精度（`CubicBezierSegment` / `QuadraticBlendSegment`） | 沿曲线全长 $|\|\mathbf{q}_s\| - 1| \le 10^{-9}$（替代旧 $0.85 \sim 1.28$ 范围） |
| 一二阶正交恒等式 | $|\mathbf{q}_s \cdot \mathbf{q}_{ss}| \le 10^{-9}$ |
| Frenet 三阶恒等式 | $|\mathbf{q}_s \cdot \mathbf{q}_{sss} + \|\mathbf{q}_{ss}\|^2| \le 10^{-7}$（全五类段均过中心差分数值 Oracle） |
| 等弧长步进稳速波动 | `CubicBezierSegment` 与 `QuadraticBlendSegment` 在 256 等弧长步进下离散弦长波动 $(\max - \min)/\text{step} < 0.01\%$ |
| 曲率感知离散 TOPP 全周期包络 | 紧圆弧（$R=0.5$）、半圆弧（$R=2.0$）、拱形/S 形三次 Bézier 与二次过渡段上，全周期三轴 $\|\dot{q}_i\| \le 1.02 v_{\max,i}$ 且 $\|\ddot{q}_i\| \le 1.02 a_{\max,i}$（含 $\mathbf{q}_{ss}\dot{s}^2$），终点残差 $\le 10^{-9}$ |
| 周期路径 RT 安全性与回放 | `cmake -P cmake/rt_safety_scan.cmake` 零违规；冻结窗口零分配测试加入 `sample_topp_joint_state` 后仍为 0 次堆分配；18 份黄金回放语料逐周期零差异 |

## 5. 不做清单

| 非目标 | 原因 |
|---|---|
| 修改 `QuinticBlendSegment` 既有 65 点表构造方式 | 保持 `KB-075` 既有生产商用门精度数值与 `core-group-cartesian-window` 回放基线逐位不变 |
| 在本批直接替换 `AxisGroup` 多段窗口规划器（`A5`）内部实现 | 遵守“先在 `core/geom` + `core/plan` 闭环严格弧长与曲率感知执行器，并保留现有 `AxisGroup` 与 18 份回放基线零差异”边界；跨段多段拓扑拼接在确认本批全量验收后单独评估 |
| 多段跨段非零边界速度拼接 | 本批 TOPP 执行器接口维持单段/单路径 rest-to-rest 合同 |
| 改变 `rt::ErrorCode` 枚举 | 复用现有 `invalid_argument` / `out_of_range` / `infeasible` |

## 6. 实现记录（2026-11-28，KB-106；2026-11-29 审校修复与加固）

- 严格弧长重参数化（`core/geom/geometry.h`）：`CubicBezierSegment` 与 `QuadraticBlendSegment` 内嵌 65 点累积弧长表（`build_arclength_table` 使用 64 区间 × 5 点 Gauss-Legendre 求积），运行期通过 `invert_arclength_table`（有界二分 + 最多 4 步括号内 Newton-Raphson，先检 `|err| <= 1e-13 * max(1, L)` 提前收敛，修复等速直线 Bézier `err == 0` 时的区间中点误替换 bug）反演参数 $u(s)$；一二三阶导数全部走统一弧长链式法则；构造期新增 $O(1)$ 正则性校验（解析二次极小速 + 三次导数分量二次根与 65 表点，拒绝端点/内部驻点与尖点 $\min\|\mathbf{B}'\| \le 10^{-9} L$）；`QuinticBlendSegment` 保持既有 `KB-075` 合同。
- 曲率感知离散 TOPP 执行器（`core/plan/topp_executor.h`）：`ToppVelocityProfile` 扩展 `cumulative_time[MaxGrid]` 与 `quantized_cycles`（含 `total_time <= 9e15` 有限与整型溢出防线），新增 `is_valid_topp_profile`、`solve_topp_profile_l2_jerk`（非法限值与加速度区间不可行即显式拒绝，并在前/后向取极小后执行 L1 双向可达性投影）、`sample_topp_cycle`（$\eta = T_{\text{TOPP}}/M$ 保包络拉伸）、`sample_topp_joint_state`（含 $\mathbf{q}_{ss}\dot{s}^2$ 向心项）、资源有界的规划域全包络检验 `verify_topp_joint_limits`（拒绝无效/长度不匹配剖面，内循环采用 $O(\log N)$ 无重复全表扫描采样，且声明默认 `tolerance = 1.02` 为有限网格离散裕量，非放宽物理硬限）、`plan_topp_curvature_aware` / `plan_topp_curvature_aware_jerk`，并将 `effective_scalar_limits` 升级为 17 点最坏切矢包络。**显式边界声明**：`plan_topp_curvature_aware_jerk` 输出的是 `KB-062` 对称 S-curve 整形相平面速度包络，其分段常加速度采样器严格保证全周期速度与总加速度（含向心项）在限内，不承诺网格交界与前后向切换点处的连续时间 $C^2$ jerk 连续。
- 验收与门禁：`plcopen_core_geom_derivative_tests`（含等速直线 Bézier 精确反解与驻点/尖点拒绝回归）、`plcopen_core_geom_third_derivative_tests`、`plcopen_core_topp_executor_tests`（含无效剖面/长度失配/负限值拒绝断言）、`plcopen_core_topp_oracle`、`plcopen_core_topp_jerk_oracle`、`plcopen_core_topp_shadow_oracle`、`plcopen_core_r2_tests` 与 `plcopen_core_a2_alloc_guard` 全绿；18 份黄金回放与 RT 静态扫描通过。
