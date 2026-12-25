# 商用级八项证据总账

> 状态：截至 **2026-12-25**，八项硬指标关闭 **4/8（#2、#5、#7、#8）**。
> 本页只汇总可复验事实；任何单项或软件切片通过，都不等于项目可对外
> 声明“商用级”。八项定义以
> [长期规划 §1.2](../planning/long-term-plan.md#12-商用级的可度量定义) 为准。

## 总览

| # | 硬指标 | 状态 | 当前证据 | 仍缺什么 |
|---|--------|------|----------|------------|
| 1 | 实时确定性 | 部分证据 | 周期路径静态扫描、冻结周期零分配、25.92 亿周期等效 soak、jitter harness 已有 | 分为两级：**`S1a` 桌面最小真机基线**（x86 `PREEMPT_RT` + 1～2 轴标准 CiA402 EtherCAT 伺服 72h 抖动基准）与 **`S1b` 全量满配基线**（8 协调轴 + 32 单轴，p99.999 < 50µs） |
| 2 | 轨迹精度 | **关闭（软件面）** | `plcopen_core_commercial_precision_tests`：Bezier 0.0775%、圆弧 `8.0e-14` 量级（`KB-097` 重心化改良后，1e6 偏置残差 `≤ 7.9e-12`）、cam 0 拍、blending 偏差 0.05/公差 0.05 | 真机跟随误差属 `Stage-1` 物理闭环基线及 #1/#4 台架证据，不改变本项的软件 setpoint 口径 |
| 3 | 标准合规 | 未关闭（`#3a` 已就绪） | **`#3a` 自声明机读合规包与防漂移门禁已闭合（`KB-123`）**：Part 1 附录 B3（`43` 条款/`45` FB，`235/235 B` + `295/297 E`）、Part 4（`68` 同名门面与逐块边界）、Part 5（`11` FB，`45/45 B` + `102/102 E`）、IEC 基础块（`10` FB）、数据类型替代规则与 ST `134/134` FB / `1476/1476` 引脚已统一生成未签署卷宗并通过 `plcopen_self_declaration_tests` 守门 | **`#3b` 外部流程未执行**：PLCopen 会员资格确认/缴费、供应商法人签署及向 PLCopen 官方提交复核（由商业赞助/联合开发或开源基金触发，完成前不声明官方合规或使用 Logo） |
| 4 | 真实验证 | 未关闭 | ServoSim、回放、Feetech 纯软件协议层；T2a/T2b MuJoCo 闭环孪生；SO-ARM101 只读探测与离线 A/B 断流停车工具（`KB-035`）；V1 VMS Plant 锁步桥接（`KB-104`） | 先完成 **`Stage-1` 物理闭环中间基线**（见下节），再经灯塔部署推进至 3 家设备商产线部署满 12 个月且至少 1 个公开案例 |
| 5 | 质量体系 | **关闭** | 固定生产运动栈 branch **88.1%**（`16,689/18,945`）、`core/st` branch **85.0%**（`14,813/17,425`）、全核 line **96.0%**（`56,214/58,546`，[Coverage Gate `51747945759`](https://github.com/lusipad/plcopen/actions/runs/51747945759)）；Mutation Score **100%**（`20/20`，[run `51747950582`](https://github.com/lusipad/plcopen/actions/runs/51747950582)）；百万级 fuzz、`clang-tidy`、18 份黄金回放 | 持续守住门槛；不得扩大口径或增加排除 |
| 6 | 版本承诺 | 未关闭 | v1.0.0-alpha 仅为历史实验预览；当前校准为 v0.22.0 pre-1.0，字节码格式已版本化 | 形成稳定 ABI/源码兼容政策与明确维护周期后，再进入 1.0/LTS 承诺 |
| 7 | 文档 | **关闭（软件文档主体）** | README、双语文档站、FB 参考、实时集成、调优、TwinCAT/CODESYS 迁移、运维手册 | 随 FB/合规变化持续维护；现场交付材料按项目裁剪 |
| 8 | 安全边界 | **关闭** | [STO/SS1 集成边界](sto-ss1-integration-boundary.md)已锁定责任、分域和宣传边界 | 不实现或宣称 SIL/PL；具体机器安全验证始终由集成商完成 |

## Stage-1 物理闭环中间基线（连接 #2 开环精度与 #1/#4 真机产线）

在 #2（软件指令域开环精度）与 #1/#4（满配台架 72h 抖动与 12 个月产线部署）之间，增设以下四项可量化中间门禁，防止“指令域完美”与“物理伺服闭环”脱节：

| 序号 | 中间基线项 | 验收口径 |
|------|-----------|----------|
| 1 | `T28` 反馈通道毒性防线 | 周期反馈入口阻断 NaN/Inf、单拍位置跳变、速度/加速度/扭矩越界与陈旧毒帧，毒样本绝不写入 `actual`，连续越界触发 `ErrorStop`（规格见 [feedback-toxicity-semantics.md](feedback-toxicity-semantics.md)） |
| 2 | `S1a` 1～2 轴 CiA402 动态跟随与回零锁存 | 桌面最小 EtherCAT 伺服台下：真实编码器反馈的动态跟随误差包络入账、Part 5 硬件回零锁存边沿一致性通过 |
| 3 | `R2` SO-ARM101 串口真机闭环 | 完成真臂串口发现与运动闭环（对照 `naive` 直通 vs `plcopen` 轨迹整形），补充真实 `actual` 侧跟随误差证据 |
| 4 | 断流 / 掉线受控停车物理裕度 | EtherCAT 从站掉线 / WKC 错误及上层关节流断流场景下，物理轴均在声明包络内受控停稳且无机械冲击飞车 |

## #2 轨迹精度

机器入口：

```text
ctest --test-dir build-sync -C Debug \
  -R plcopen_core_commercial_precision_tests --output-on-failure
```

| 子指标 | 测量口径 | 实测 | 门槛 |
|--------|----------|------|------|
| 样条稳速 | 生产路径使用的 C2 五次 Bezier blending 曲线；等弧长输入下 256 段离散弦长 `(max-min)/step` | 0.077475% | <0.1% |
| 圆弧稳速 | 长半圆恒速平台逐周期弦长波动 `(max-min)/commanded`，311 样本 | 7.598e-12% | <0.1% |
| cam 相位 | spline cam 的 slave setpoint 对同拍 master setpoint；误差除以该拍主轴位移 | 0 周期，600 样本 | <1 周期 |
| blending 公差 | 90° 公差带过渡到原拐角的最近距离，并断言非零过角速度 | 0.05 / 0.05（100% 利用率） | 偏差 ≤ 用户公差 |

这里的“样条”严格指当前生产路径公开能力中的 **C2 五次 Bezier 过渡曲线**。
仓库没有任意 spline 路径命令，不以 cam 的三次样条冒充通用路径 API；cam
C2 样条只承担同步相位和连续性证据。

专项测试先暴露 33 点弧长表的 Bezier 波动为 0.231434%，超过硬门；
`KB-075` 将固定表增至 65 点后降至 0.077475%。这是声明变更：黄金语料
`core-group-cartesian-window` 保持 384 样本与末端三轴逐位不变，中段
102 个样本更新，最大位置变化 3.08987480019951e-05；其余 17 份语料不变。

## #3a 零成本自声明机读合规包（未签署工程证据）

机器入口：

```text
cmake -P cmake/generate_part1_io_matrix.cmake
cmake -P cmake/generate_part5_io_matrix.cmake
cmake -P cmake/verify_st_binding_fb_catalog.cmake
python tools/generate_plcopen_self_declaration.py --check
ctest --test-dir build-sync -C Debug \
  -R plcopen_self_declaration_tests --output-on-failure
```

- 生成产物：[`generated/plcopen-self-declaration-manifest.json`](generated/plcopen-self-declaration-manifest.json) 与 [`generated/plcopen-self-declaration-package.md`](generated/plcopen-self-declaration-package.md)（规格见 [`plcopen-self-declaration-package-semantics.md`](plcopen-self-declaration-package-semantics.md)，`KB-123`）。
- 核验范围：跨 7 份仓内权威源校验 `134` 个标准 FB（IEC 基础 `10` + Part 1/2 `45` + Part 4 `68` + Part 5 `11`）、`1476` 个已绑定引脚（`missing_adapters = 0`）、Part 1 `235/235` 与 Part 5 `45/45` `B` 级强制引脚完整性、Part 1 `MC_AccelerationProfile` 两个未消费 `E` 级引脚如实标 `No`、Part 4 `10` 项子集承接与 `58` 项部分边界及 `9` 个 `E` 级常量默认引脚如实保留、`3` 个 C++ 项目扩展块（`V`）与 Part 6 / OOP / Safety 排除集，以及 `core/fb/*.h` 与 `core/test/*.cpp` 证据载体存在性。
- 硬边界：本包仅为 `#3a` 未签署供应商工程自声明材料，**不构成 `#3b` PLCopen 官方认证批准、会员资格或 Motion Control Logo 授权**；因此总表 #3 继续保持 `未关闭`。

## 维护规则

- 状态只允许由对应机器门、硬件报告或外部认证证据推进，不按“功能大致有”估算。
- #1 与 #4 的真机测量不得由仿真、周期等效 soak 或软件 setpoint 精度替代。
- #3 只有 PLCopen 正式流程完成后关闭；门面数量不等于合规。
- 任一已关闭指标回归时，本页与 `STATUS.md` 必须在同一变更中重新打开。
