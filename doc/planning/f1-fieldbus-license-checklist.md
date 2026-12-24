# F1 现场总线第三方许可证与交付组合核对清单

> 状态：**草案，待维护者人工法务核验（不构成法律意见）**。本清单仅整理一手条款出处与工程交付组合差异，不替代人工确认，亦不承诺任何第三方组件免费商用分发。

- **锁定基线提交**：`734a7d84865979ccb36ac3e6f497064012b456a8`
- **联网核查日期**：2026-12-24
- **关联规划与裁决**：[EtherCAT 跨平台接入计划 §2](ethercat-igh-work-breakdown.md#2-接入边界与前置决策)、[ADR-0006（含附录 A）](../design/decisions/0006-fieldbus-process-model.md)、[长期规划 §0.2 / §0.6](long-term-plan.md)、[X5 IPC 软件形态合同](../compliance/executor-ipc-semantics.md)、[PROVENANCE.md](../../PROVENANCE.md)
- **边界声明**：遵循 [CLAUDE.md](../../CLAUDE.md)「人专属动作」红线，本文仅作核验底稿，**不修改** `LICENSE`、`PROVENANCE.md` 或 `ADR-0006` 既有定案；最终对外合规口径、仓库初始化及第三方商业授权采购均由维护者人工拍板。

---

## 1. 逐组件版本、许可证、义务、费用与一手条款出处

> 说明：下表版本号为 2026-12-24 检索上游官方发布页所得；F1 独立仓初始化前，维护者应直接打开每项一手条款原文复核精确措辞与最新版本。

| 组件 | 核验版本与发布线索 | 许可证（SPDX / 类型） | 源码与分发义务 | 费用口径 | 一手条款与官方 URL |
|---|---|---|---|---|---|
| **`plcopen` 主仓** | 基线 `734a7d84865979ccb36ac3e6f497064012b456a8`（pre-1.0 线） | `Apache-2.0`（宽松开源；永久不做闭源/双许可） | 分发时保留 LICENSE 副本、版权/归属声明与修改通知（第 4 条）；**无 copyleft 传染**，允许下游闭源集成；主仓不捆绑主站库或网卡驱动 | 免费（开源本位，无额外运行期授权费） | 仓内 [LICENSE](../../LICENSE)；[Apache-2.0 官方原文](https://www.apache.org/licenses/LICENSE-2.0) |
| **SOEM 2.x（开源路线）** | 最新 2.x 发行版 **`v2.0.1`**（2026-10-15，安全与邮箱修复；基于 2025-07-11 `v2.0.0`，移除旧 `ec_*` API 改用 `ecx_*` 与 `<soem/soem.h>`） | **GPLv3**（双许可之一；⚠️ 自 `v2.0.0` 起已**移除** `v1.4.0` 曾有的 GPLv2 静态链接例外） | 仅内部运行不对外分发时通常不触发 GPL 分发义务（**待法务确认**）；**一旦对外分发**链接/集成 SOEM 的产品，须按 GPLv3 披露整个组合作品对应源码并履行反 TiVoization（第 6 条安装信息）等义务。Apache-2.0 与 GPLv3 仅单向兼容（组合后整体按 GPLv3 分发，**不能**保护同进程闭源业务代码） | 免费（仅限评估、内部调试或 GPLv3 兼容开源项目） | [SOEM Releases](https://github.com/OpenEtherCATsociety/SOEM/releases)；[SOEM LICENSE.md](https://github.com/OpenEtherCATsociety/SOEM/blob/master/LICENSE.md)；[GNU GPL v3.0 原文](https://www.gnu.org/licenses/gpl-3.0.en.html) |
| **SOEM 2.x（商业双许可）** | 同上（RT-Labs 商业维护发行线） | 商业专有许可（RT-Labs 授予） | 豁免 GPLv3 copyleft 义务，允许静态/动态链接进闭源商业产品；含商业支持、维护及工业认证验证点（按档位） | **付费**：按开发档位（Essentials / Standard / Enterprise）+ 产品部署/SKU 规模向 RT-Labs 询价（`sales@rt-labs.com`） | [SOEM LICENSE.md](https://github.com/OpenEtherCATsociety/SOEM/blob/master/LICENSE.md)；[RT-Labs EtherCAT / SOEM](https://rt-labs.com/ethercat/) |
| **Npcap Free / Demo**（Windows 开发调试依赖） | 最新版 **`1.90`**（2026-10-21，配套 SDK `1.17`；`1.89` 起 ComponentID 更名为 `nmap_npcap`、libpcap 升至 `1.10.7`） | **专有软件**（Npcap License，**非开源**） | ① 允许最终用户自行从 `npcap.com` 下载并在**最多 5 台系统**上免费使用（含内部商用调试；仅随 Nmap / Wireshark / Microsoft Defender for Identity 使用不计入 5 台）；② **严禁打包/捆绑再分发**，软件提供方只能指引用户自行下载安装；③ 无静默安装参数（`/S`）；④ 仍支持 **WinPcap API 兼容模式**（安装时勾选，导出 `wpcap.dll` 供 SOEM Windows 后端调用） | 免费（严格限于 ≤5 台设备且不对外再分发） | [Npcap 官网](https://npcap.com/)；[Npcap Changelog](https://npcap.com/changelog.html)；[Npcap LICENSE 原文](https://github.com/nmap/npcap/blob/master/LICENSE)；[用户指南](https://npcap.com/guide/npcap-users-guide.html)；[开发者指南](https://npcap.com/guide/npcap-devguide.html) |
| **Npcap OEM**（Windows 企业/商用分发） | 同上（OEM 专供构建） | 商业专有许可（Nmap Software, LLC） | 分为 **Internal-Use License**（突破组织内部 5 台上限）与 **Redistribution License**（允许随商业软件打包并静默再分发）；提供 `/S` 静默安装与商业支持 | **付费**：Internal-Use 100 席起至永久不限；Redistribution 按季度或永久不限授权，按企业规模向 `sales@nmap.com` 询价 | [Npcap OEM 许可说明](https://npcap.com/oem/)；[Npcap LICENSE 原文](https://github.com/nmap/npcap/blob/master/LICENSE) |
| **IgH EtherCAT Master 1.6（内核态）** | `stable-1.6` 语义化版本线（`1.6.0` 于 2024-06-11 发布，当前活跃迭代至 **`1.6.13` / `1.6.14`** 附近，支持较新 Linux 内核） | **GNU GPL v2**（内核模块 `master/`、原生网卡驱动及主站 CLI 工具；具体是否 `GPL-2.0-only` 须核验 `COPYING` 与文件头） | 分发含 IgH 内核模块的控制器系统镜像时，须履行 GPLv2 源码提供义务（内核模块及其所有修改的完整对应源码）；用户态通过字符设备/ioctl 调用内核模块按 Linux syscall 边界通行实践通常不传染用户态闭源应用（**待法务确认**） | 免费（开源，无授权费；需承担内核版本适配与系统镜像运维成本） | [IgH 官方页](https://etherlab.org/en_GB/ethercat)；[EtherLab GitLab Tags](https://gitlab.com/etherlab.org/ethercat/-/tags)；[Releases](https://gitlab.com/etherlab.org/ethercat/-/releases)；[GNU GPL v2.0 原文](https://www.gnu.org/licenses/old-licenses/gpl-2.0.en.html) |
| **IgH EtherCAT Master 1.6（用户态 `libethercat`）** | 同上（`lib/` 及公开头 `include/ecrt.h`） | **GNU LGPL v2.1**（仓内 `COPYING.LESSER`） | 允许 Apache-2.0 或闭源用户态应用**动态链接** `libethercat.so` 而不强制公开应用自身源码；须履行 LGPL v2.1 第 6 条：保留版权/LGPL 声明、提供 `libethercat` 源码（含修改），并**保障终端用户可自行替换/重链接（relinking）修改版 `libethercat.so`**（需确认设备安全启动/镜像签名不阻塞替换） | 免费（开源，无主站授权费） | [IgH 官方页](https://etherlab.org/en_GB/ethercat)；[EtherLab GitLab 仓库](https://gitlab.com/etherlab.org/ethercat)；[GNU LGPL v2.1 原文](https://www.gnu.org/licenses/old-licenses/lgpl-2.1.en.html) |
| **IgH `FakeEtherCAT`（`libfakeethercat`）** | IgH 1.6 内置用户态干跑库（`fake_lib/`，`--enable-fakeuserlib`） | ⚠️ **待逐文件核验**（公开检索对 `fake_lib/` 存在 LGPL v2.1 与仓主许可 GPL v2 两种口径；按项目边界仅限显式集成测试，**不进生产发布**） | 仅用于 Linux/IgH 候选的无硬件干跑与 CI 显式集成测试，不随生产产物分发时无对外分发义务；若日后需对外分发测试工具，必须先核验 `fake_lib/` 源码头 | 免费（仅开发/测试用途） | [IgH 1.6 FakeEtherCAT 文档](https://docs.etherlab.org/ethercat/1.6/doxygen/libfakeethercat.html)；[EtherLab GitLab 仓库](https://gitlab.com/etherlab.org/ethercat) |

### 1.1 ADR-0006 附录 A 先例核验：Intel `ecat-enablekit`

- **一手仓库位置**：[open-edge-platform/edge-ai-libraries](https://github.com/open-edge-platform/edge-ai-libraries) → [libraries/edge-control-libraries/fieldbus](https://github.com/open-edge-platform/edge-ai-libraries/tree/main/libraries/edge-control-libraries/fieldbus)（包含 `ecat-enablekit` / EtherCAT Masterstack，并与同套件内的 `plcopen-servo` / `RTmotion` 协作）。
- **核查口径**：`edge-ai-libraries` 主仓整体声明为 **Apache-2.0**，同时在根许可例外清单与 Edge Control Libraries 说明中将 **EtherCAT Masterstack / `ecat-enablekit`** 单列为 **GPL / LGPL 例外组件**（底层对接 IgH EtherCAT Master：内核态 GPL v2 + 用户态库 LGPL v2.1）。
- **对本项目的意义与限制**：
  1. **支持项**：为“Apache-2.0 上层运动控制框架 + Linux 下动态链接 IgH 用户态 `libethercat`（LGPL v2.1）并在模块边界单列 GPL/LGPL 声明”提供了大型工业厂商的公开工程先例（对应下表组合 ④）。
  2. **不可外推项**：该先例**严格依赖 IgH 用户态的 LGPL v2.1**，**不能外推至 SOEM 2.x**（SOEM 2.x 为 GPLv3 且已取消链接例外），也不能解除 Windows 下 Npcap 的 5 台上限与再分发禁令。
  3. **人工核验项**：维护者在关闭 ADR-0006 附录 A 前，仍需抽检 `ecat-enablekit` 最新主干提交中的目录级 `LICENSE` 与源码文件 `SPDX-License-Identifier` 头部，并确认本项目的分发介质（闭源固件/容器/裸机安装包）满足 LGPL v2.1 第 6 条重链接要求。

---

## 2. 四种工程交付组合对比矩阵

| 交付组合 | 组件栈与链接形态 | 适用场景 | 延迟与部署代价 | 闭源保护边界 | 费用与合规义务 | 待法务确认点 |
|---|---|---|---|---|---|---|
| **① 内部开发调试 · 同进程直连** | `plcopen`（Apache-2.0）+ 独立仓直连适配器 + SOEM `v2.0.1`（GPLv3）+ Windows Npcap `1.90` Free（WinPcap 兼容模式）或 Linux raw socket | 研发本机台架联调、单轴离线/直连回放对比、算法验证（**不对外交付二进制**） | **最低延迟**（进程内直连，无 IPC 额外一跳）；Windows 仅作开发/调试与无运动或降频护栏联调，不作 1 ms 硬实时承诺；Linux 需 `CAP_NET_RAW` 与 RT 调度配置 | 仅内部使用，不涉及外部客户二进制交付 | **零费用**（前提：组织内 Npcap Free ≤5 台且不打包再分发；不向外部第三方交付链接 SOEM 的可执行文件） | 1. 确认“仅组织内部研发使用、不向第三方分发”在所在法域下不触发 GPLv3 源码披露；<br>2. 确认研发/测试机器总数不超 Npcap 5 台红线（或仅在 Linux 上规模化部署） |
| **② 下游闭源业务交付 · `X5` IPC 进程隔离** | **闭源业务宿主进程**（闭源工艺代码 + Apache-2.0 `plcopen` 内核） ↔ `X5` 固定宽度共享内存 IPC ↔ **独立开源总线进程**（Apache-2.0 适配层 + SOEM `v2.0.1` GPLv3）；生产网卡推荐 Linux raw socket | 设备商交付闭源运动控制软件/整机，希望**零额外主站授权费**且跨平台代码一致 | **增加一跳 IPC 延迟**（数十 µs 级，需纳入 1 ms 周期预算与 S1 实测）；需额外运维双进程生命周期、共享内存权限收窄（ACL/fd 继承）与 DC 跨进程锁相 | **进程级隔离**：独立开源总线进程整体按 GPLv3 开源并附完整构建源码；闭源业务宿主仅通过版本化定宽 `ServoSetpoints`/`ServoFeedback` 数据通道通信，不包含 SOEM 头文件或符号 | **零主站授权费**（Linux raw socket 亦零网卡驱动费；若强行在 Windows 商业分发则仍需另购 Npcap OEM Redistribution）。必须随产品提供独立总线进程的 GPLv3 完整对应源码与声明 | 1. **核心法务点**：确认 `X5` 共享内存固定 ABI 通信在 GPLv3 下构成独立聚合体（aggregate）而非单一组合衍生作品（结合 FSF GPL FAQ 的进程间“arm's length”与非紧耦合数据结构标准）；<br>2. 确认总线进程是否触发 GPLv3 第 6 条（嵌入式设备用户可替换性/安装信息要求） |
| **③ 同进程商业授权** | 闭源业务宿主 + `plcopen`（Apache-2.0）+ **SOEM 商业许可**（RT-Labs）+ Linux raw socket（或 Windows **Npcap OEM Redistribution**） | 对延迟极致敏感（拒绝 IPC 一跳）、要求单进程部署、且愿意采购商业许可与原厂支持的商业控制器 | **最低延迟**（与组合 ① 一致，零 IPC 开销）；单进程部署与故障恢复最简单；Linux `PREEMPT_RT` 仍为 1 ms 硬实时首选 | **最清晰**：直接以商业合同豁免 GPLv3 copyleft，单进程内闭源业务代码无 GPL 传染争议 | **需付费**：SOEM 商业开发 + 部署许可费（RT-Labs 报价）；若生产交付 Windows 端还需 Npcap OEM Redistribution 费用（Linux raw socket 可省去此项） | 1. 核对 RT-Labs 商业合同是否允许与 Apache-2.0 `plcopen` 静态/动态组合并再授权给下游 OEM 客户；<br>2. 明确按项目买断、按产品 SKU 还是按出货台数计费，以及源码托管/支持条款 |
| **④ Linux 备选 · IgH `libethercat` 动态链接** | 闭源业务宿主 + `plcopen`（Apache-2.0）**动态链接** `libethercat.so`（IgH 1.6，LGPL v2.1）+ 系统内核侧 IgH 内核模块（GPL v2） | 仅限 Linux（如 x86 `PREEMPT_RT`）部署；需要原生内核态驱动性能或避开 SOEM GPLv3 / 商业授权费，同时避免 IPC 一跳 | **单进程无 IPC 一跳**；但仅支持 Linux（丧失 Windows 同栈调试一致性），且需维护 Linux 内核版本与 IgH 原生网卡驱动（如 `ec_igb`/`ec_igc`）的编译/升级同步 | **LGPL v2.1 动态链接边界**：闭源宿主不因动态链接 `libethercat.so` 而被迫开源；系统内 IgH 内核模块及其修改须遵守 GPL v2 | **零主站与网卡授权费**；须履行 LGPL v2.1 第 6 条（随附/提供 `libethercat` 源码并保证用户可替换 `.so` 重新链接）及 GPL v2 内核模块源码义务 | 1. 确认目标控制器镜像（含容器/只读根文件系统/Secure Boot）允许终端用户替换 `libethercat.so` 以满足 LGPL v2.1 重链接义务；<br>2. 核验 `ecrt.h` 头文件内联/宏使用不超出 LGPL v2.1 第 5 条阈值；<br>3. 若启用 `FakeEtherCAT` 测试，核验 `fake_lib/` 文件头并确保绝不随生产镜像分发 |

> **跨组合共通护栏**：
> 1. **主仓零沾染不变**：无论采用上述哪一种组合，`plcopen` 主仓均保持纯 Apache-2.0、零 GPL/LGPL 依赖、不 vendor 任何主站源码或 Npcap 安装包；所有主站适配均落在独立仓 `plcopen-fieldbus`（构建期拉取或系统包发现）。
> 2. **Windows 定位不变**：即便在组合 ③ 购入 Npcap OEM，Windows 桌面调度特性仍决定其不作为 1 ms 硬实时验收平台，仅在空载与超期护栏内调试或降频使用（见 [接入计划 §2](ethercat-igh-work-breakdown.md#2-接入边界与前置决策)）。

---

## 3. 维护者人工拍板检查单（解锁 F1 独立仓初始化与 ADR-0006 附录 A 关闭）

> 共 5 项；每项均需维护者**亲自查阅表 1 一手条款原文**后勾选定案，再推进 F1 独立仓 `plcopen-fieldbus` 初始化或修订 `ADR-0006` / `PROVENANCE.md`。

| 编号 | 待拍板事项 | 选项 A / 确认方向 | 选项 B / 替代方向 | 解锁目标 |
|---|---|---|---|---|
| **D1** | **F1 独立仓 SOEM 版本与许可基线** | 锁定 SOEM **`v2.0.1`**（GPLv3 / 商业双许可），明确接受 `v2.0+` 无链接例外，坚持不 vendor、仅构建期拉取并在独立仓 README 显式声明 GPLv3 组合义务 | 暂停 SOEM 2.x 接入，转而直接采用 Linux-only IgH 1.6 或采购商业主站栈 | 解锁 F1 独立仓 `CMakeLists.txt` 依赖锁定与构建脚本 |
| **D2** | **Windows 开发机 Npcap 合规边界** | 确认仅在本机 **≤5 台**研发/测试机手动安装 Npcap `1.90` Free（开启 WinPcap 兼容模式），仓库与任何交付物**绝不打包/再分发** Npcap；超过 5 台即购 Npcap OEM 或切 Linux | 为研发团队采购 Npcap OEM Internal-Use License，或放弃 Windows 真网卡直连、仅在 Windows 运行纯内存离线回放 | 解锁 Windows 本机 SOEM 真网卡直连调试（接入计划第 5、8 项） |
| **D3** | **下游闭源交付的对外默认推荐口径** | 在独立仓 README 中并列给出两条已验证路径：**零授权费路径 = `X5` IPC 独立总线进程（Linux + SOEM，须集成商自审 GPLv3 进程隔离合规）**、**单进程路径 = 采购 SOEM 商业许可（+ Windows 端 Npcap OEM）**，均不作“免费商用担保” | 仅将同进程商业授权（或 Linux IgH 动态链接）列为对外推荐的闭源交付路径，将 `X5` IPC 降为内部参考形态 | 解锁 `plcopen-fieldbus` 对外 README 与合规声明定稿 |
| **D4** | **ADR-0006 附录 A（Linux + IgH LGPL v2.1）关闭裁决** | **维持现行裁决**（SOEM 先行 + 直连/IPC 双形态），将“Linux + IgH 1.6 `libethercat` LGPL v2.1 动态链接”正式登记为 Linux 生产备选，待启用 IgH 评估时再逐文件核验 `COPYING.LESSER` 与 `fake_lib/` 源码头 | **修订 ADR-0006**，将 Linux 端默认分发路径改为 IgH 1.6 LGPL v2.1 动态链接，将 `X5` IPC 降级为性能/隔离可选形态 | 关闭 [ADR-0006 附录 A](../design/decisions/0006-fieldbus-process-model.md#附录-a许可证前提的证据重估2026-07-12待人工裁决) 与 [长期规划 §0.6](long-term-plan.md#06-人专属开放项ai-无法代办的清单随复盘核销) 对应开放项 |
| **D5** | **人专属文件回写与独立仓建仓授权** | 维护者复核 D1～D4 后，亲自修订 `ADR-0006` / `PROVENANCE.md` 并创建独立公开仓 `plcopen-fieldbus`（AI 仅提供草案，不代改法务定案文件） | 委托外部法务顾问先行审阅 `X5` IPC 隔离边界与 LGPL v2.1 重链接条款后再建仓，期间主仓继续零依赖软件工作 | 完成人专属动作合规闭环，正式放行 F1 独立仓代码落地 |
