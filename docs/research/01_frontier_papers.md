# 学术前沿主线

**范围**：视觉惯性里程计（VIO）、视觉 SLAM、状态估计。重点窗口 2024–2026，回溯 2022 作背景。
**调研日期**：2026-12-01。

## 0. 方法与证据分级（先读这一节）

本文所有论文条目均来自 arXiv 官方 API（`export.arxiv.org/api/query`）返回的**原始元数据**：
标题、首次提交年月、`journal_ref`（期刊卷期）、`comment`（作者自填的录用信息）。因此：

- 【事实】= 我在 API 返回/摘要原文里**实际读到**的字段，可直接核对（标题+年份+链接）。
- 【推断】= 我基于检索结果的**分布与密度**做的判断（例如"某方向已饱和"）。这类结论基于"检索到多少篇、彼此差异多小"，**不是**任何审稿意见或引用量统计。

必须说明的三个证据缺口（读者不要当它们是已验证结论）：

1. **未验证**：我没有读到任何 T-RO / IJRR / RA-L / TPAMI / ISPRS J / CVPR / ICRA 的**实际审稿意见**（OpenReview/CMT 未访问）。第 3 节的"审稿人关注点"是**推断**，依据是论文自己在 intro/limitation 里反复承认的问题，属于间接证据。
2. **未验证**：没有做引用量/下载量统计，所以"高讨论度"是按**发表密度 + 是否已有 survey 综述**代理判断的。
3. 检索末期 arXiv 触发 HTTP 429 限流，`4D dynamic SLAM` 与 `ti:event AND SLAM` 两条查询**未成功**，相关判断只能依赖已抓到的样本，覆盖不完整。

另外：`journal_ref` / `comment` 是作者自填，**不等于**已见刊；我在表格里保留原始字符串，未替作者"升级"发表处。

---

## 1. 技术主线

共识别出 **7 条**位置清晰的主线 + 1 条正在成形的（第 4 节）。按成熟度从高到低排列。

### 1.1 3DGS / 神经隐式表示作为 SLAM 的地图后端 —— 最热，且最拥挤

**核心想法**：把 NeRF/3DGS 这类可微渲染表示当作地图，位姿与地图交替优化（analysis-by-synthesis）。相机位姿通过最小化光度/深度渲染残差求，地图是一堆高斯基元。好处是地图自带 photorealistic 渲染与稠密几何，可直接喂给下游导航/仿真。

**代表工作**：

| 工作 | 年份 | 发表处 | 链接 |
|---|---|---|---|
| Gaussian Splatting SLAM（MonoGS） | 2023(2024) | CVPR 2024 Highlight（comment 自述） | https://arxiv.org/abs/2312.06741 |
| SplaTAM: Splat, Track & Map 3D Gaussians for Dense RGB-D SLAM | 2023(2024) | CVPR 2024（comment 自述） | https://arxiv.org/abs/2312.02126 |
| How NeRFs and 3D Gaussian Splatting are Reshaping SLAM: a Survey | 2024 | arXiv 综述（2024-11 更新） | https://arxiv.org/abs/2402.13255 |
| Towards Next-Generation SLAM: A Survey on 3DGS-SLAM | 2026 | arXiv 综述 | https://arxiv.org/abs/2602.04251 |

**成熟度：饱和（且已进入"综述阶段"）。** 【事实】2026-11 一次以 `abs:"Gaussian Splatting" AND abs:SLAM` 的检索、按时间倒序取前 20 条，全部落在 2026-09 至 2026-11 之间，标题形态高度同质：`GOLD-SLAM`(https://arxiv.org/abs/2611.32335)、`Facet-SLAM`(https://arxiv.org/abs/2611.23935)、`CoSphere-SLAM`(https://arxiv.org/abs/2611.22235)、`GEMOR-GS`(https://arxiv.org/abs/2611.13528)、`DPGS-SLAM`(https://arxiv.org/abs/2611.12038)、`SG^2SLAM`(https://arxiv.org/abs/2610.36312)、`D4GS`(https://arxiv.org/abs/2610.36853)、`BayesianGS-SLAM`(https://arxiv.org/abs/2609.24140)、`Dual Covariance Gaussian Splatting SLAM`(https://arxiv.org/abs/2609.25746)、`Cube-Splat`(ECCV 2026, https://arxiv.org/abs/2609.21347)。一个 3 个月内能出 20+ 篇同构论文的方向，其"加一个先验/换一个数据集/加一条正则"的空间已基本耗尽——这是**我的推断**，但支撑它的检索密度是事实。

### 1.2 3DGS 地图用于**定位/配准**（而非建图）—— 从 1.1 里分叉出的、更工程化的一支

**核心想法**：不追求渲染质量，而是把 3DGS 地图当成"可微的、稠密的、带外观的地标库"，用它做重定位与 tightly-coupled 定位，接 IMU/GNSS 做状态估计。这条线比 1.1 更接近 VIO 工程需求。

**代表工作**：

| 工作 | 年份 | 发表处 | 链接 |
|---|---|---|---|
| GS-GVINS: GNSS-Visual-Inertial Navigation Augmented by 3D Gaussian Splatting | 2025 | arXiv | https://arxiv.org/abs/2502.10975 |
| SplatTether: Tightly Coupled Visual-Inertial Localization with 3DGS Maps via Learned Correspondence Uncertainty | 2026 | arXiv | https://arxiv.org/abs/2611.35452 |
| Elevator-VIGS: Separating Elevator Motion from Robot Motion in VI-GS SLAM | 2026 | arXiv | https://arxiv.org/abs/2609.23491 |
| DAVIO: Dense Monocular-Inertial SLAM with Feed-Forward Initialization | 2026 | arXiv | https://arxiv.org/abs/2609.27702 |

**成熟度：成长期。** 【推断】把 3DGS 塞进 VIO 的工作数量远少于纯 3DGS-SLAM，且还在解决"指标尺度""IMU 与渲染残差如何加权"这类基础问题。

### 1.3 事件相机 VIO —— 已"经典化"，正在转向 benchmark 与标定

**核心想法**：事件相机输出异步亮度变化，微秒级时间分辨率、超高动态范围，适合高速/高动态场景。做法是把事件流累加成 time-surface / 体素，再做特征跟踪或直接法，与 IMU 紧耦合。

**代表工作**：

| 工作 | 年份 | 发表处 | 链接 |
|---|---|---|---|
| ESVO2: Direct Visual-Inertial Odometry with Stereo Event Cameras | 2024 | **IEEE T-RO 2025**（journal_ref 原文） | https://arxiv.org/abs/2410.09374 |
| ESVIO: Event-based Stereo Visual Inertial Odometry | 2022 | **RA-L 8(6), 2023**（journal_ref 原文） | https://arxiv.org/abs/2212.13184 |
| PL-EVIO: Robust Monocular Event-based VIO with Point and Line Features | 2022 | arXiv | https://arxiv.org/abs/2209.12160 |
| Event-based Stereo VIO with Voxel Map | 2025 | arXiv | https://arxiv.org/abs/2506.23078 |
| Event-based SLAM Benchmark for High-Speed Maneuvers | 2026 | arXiv | https://arxiv.org/abs/2604.24033 |

**成熟度：成熟/半饱和。** 【事实】ESVO2 已进 T-RO，说明"事件+IMU 紧耦合 VO"这一主干问题在方法层面被认为解决了。【推断】新论文的重心已从"再做一个 ESVIO"转到标定（`eKalibr-Inertial`, 连续时间时空标定, 2025, https://arxiv.org/abs/2509.05923）、动态场景（`PLED-VINS`, IROS 2026, https://arxiv.org/abs/2607.07374）和评测基准（见上）。这是典型的"方向见顶"信号：方法论文减少、基础设施论文增多。

### 1.4 学习式 IMU / 神经惯性里程计（Neural Inertial Odometry）—— 从"端到端黑箱"转向"几何先验 + 预积分一致性"

**核心想法**：用网络从 IMU 窗口直接回归运动增量，绕开传统预积分对噪声模型与 bias 建模的依赖；或用网络学 bias 动力学、学不确定性，再喂回滤波器/因子图。

**代表工作**：

| 工作 | 年份 | 发表处 | 链接 |
|---|---|---|---|
| GINIO: A Geometric SO(3)-Equivariant Interface for Neural Inertial Odometry | 2026 | **CoRL 2026**（comment 原文） | https://arxiv.org/abs/2609.25338 |
| MosaicIMU: Composing Carrier Experts for Generalizable Neural Inertial Odometry | 2026 | **CoRL 2026**（comment 原文） | https://arxiv.org/abs/2606.09355 |
| PLATO: Preintegration Learning from Accurate Trajectory Observations for Neural Inertial Odometry | 2026 | arXiv | https://arxiv.org/abs/2609.06450 |
| LBDU-VIO: Learned Bias Dynamics and Uncertainty for VIO with Unreliable Vision | 2026 | arXiv | https://arxiv.org/abs/2609.39125 |

**成熟度：成长期，但范式在收敛。** 【推断】2026 年的做法明显不再"纯黑箱"：GINIO 强调 SO(3) 等变性，PLATO 强调**预积分**（preintegration）作为学习目标的结构约束，LBDU 强调把学到的 bias/不确定性**接回**滤波器。也就是说，这一支正在把经典 VIO 的几何结构当作 inductive bias 收编，而不是取代它。

### 1.5 视觉基础模型 / 几何基础模型（GFM）进入 SLAM —— 2026 年最显著的新增量

**核心想法**：VGGT 这类 feed-forward 几何模型一次前向就能吐出稠密几何 + 相机位姿，天然替代 SfM 初始化与深度先验；但它**没有指标尺度**，而 IMU 恰好能观测尺度——于是"GFM + 惯性"成为一个自然组合。这条线里有两种哲学：**(a) 用因子图把 GFM 当测量**，**(b) 干脆用学习式融合头取代后端**。

**代表工作**：

| 工作 | 年份 | 发表处 | 链接 |
|---|---|---|---|
| FoundationVIO: Enforcing Metric Scale in Feed-forward VIO | 2026 | arXiv | https://arxiv.org/abs/2610.14951 |
| AnyVIO: Feed-Forward Streaming VIO Across Platforms | 2026 | arXiv | https://arxiv.org/abs/2611.26625 |
| DINO-VO: A Feature-based VO Leveraging a Visual Foundation Model | 2025 | **RA-L**（comment 原文） | https://arxiv.org/abs/2507.13145 |
| ScaRF-SLAM: Scale-Consistent Reconstruction with Feed-Forward Models and Classical Visual SLAM | 2026 | **RA-L 11(11), 2026**（journal_ref 原文） | https://arxiv.org/abs/2606.00307 |
| FoundationCov: Making Geometric Foundation Models Probabilistic with Predictive Covariances | 2026 | arXiv | https://arxiv.org/abs/2611.39478 |

【事实】FoundationVIO 摘要原文即写明：GFM 预测"locally consistent up-to-scale but not constrained by any direct physical measurements"，因此"integrates inertial sensing with GFM predictions to recover metric scale reconstruction using a factor-graph based approach"。AnyVIO 摘要原文则明确批评因子图路线会"reintroduce bespoke parameter tuning and optimization costs that grow with the trajectory"，改用"lightweight learned fusion head"单次前向融合。

**成熟度：早期—成长期，且是当前最"有位置"的方向。** 同一时期 VGGT 生态在爆炸（`VGGT-Long++` https://arxiv.org/abs/2611.41137、`Embodied-VGGT` https://arxiv.org/abs/2611.33964、`VGGT-μ` https://arxiv.org/abs/2611.36151、`LoopVGGT` https://arxiv.org/abs/2611.38227、`VGGT-GS SLAM` https://arxiv.org/abs/2609.19628），说明底座模型迭代极快——这既是机会（可复用）也是风险（你今天接的 API 明年就换了）。

### 1.6 不确定性建模、可证性与退化检测（degeneracy / certification）

**核心想法**：SLAM 的输出不只是位姿，还有"这个位姿能不能信"。三个层次：**(a) 一致的不确定性**（协方差别过度自信）、**(b) 退化/失效检测**（几何退化、传感器失效、静默失效）、**(c) 可证最优性**（certifiable，用 SDP 松弛给全局最优证书）。

**代表工作**：

| 工作 | 年份 | 发表处 | 链接 |
|---|---|---|---|
| Towards Certifiable State Estimation under Observability Degeneracy | 2026 | arXiv | https://arxiv.org/abs/2610.20490 |
| When Your State Estimator Has Lost The Plot: Detecting Estimator Failures Via Spectral Analysis | 2026 | arXiv | https://arxiv.org/abs/2608.10623 |
| SUPER: Sensitivity-based Uncertainty-aware Performance and Risk Assessment in VIO | 2025 | arXiv | https://arxiv.org/abs/2512.14189 |
| LODESTAR: Degeneracy-Aware LiDAR-Inertial Odometry with Adaptive Schmidt-Kalman Filter | 2025 | RA-L（comment 原文） | https://arxiv.org/abs/2511.09142 |
| MUSE: Multimodal Uncertainty Quantification of State Estimation | 2026 | arXiv | https://arxiv.org/abs/2605.17421 |

【事实】`2610.20490` 摘要指出：在严重物理退化下，SDP 松弛会"rank expansion"，使直接半定求解与谱舍入在代数上失效——即**经典可证性方法本身在退化场景会崩**，这是该文的核心动机。

**成熟度：早期但在快速升温。** 【推断】这是最"抗卷"的一支：它要求凸优化/谱理论/李群上的真功夫，不是调参能补的。

### 1.7 后端与优化结构创新（含 GPU 并行、端到端可微优化）

**核心想法**：前端已经卷完（ORB/光流/学习特征都够用），真正的工程瓶颈回到后端：如何让 BA 在 GPU 上真正并行、如何让二阶优化器在嵌入式上跑得动、如何让可微优化既快又不显存爆炸。

**代表工作**：

| 工作 | 年份 | 发表处 | 链接 |
|---|---|---|---|
| Bundle Adjustment in the Eager Mode | 2024 | **IEEE T-RO 2026**（journal_ref 原文） | https://arxiv.org/abs/2409.12190 |
| DROID-SLAM in the Wild | 2026 | **CVPR 2026**（comment 原文） | https://arxiv.org/abs/2603.19076 |
| OKVIS2-X: Open Keyframe-based VI SLAM Configurable with Dense Depth or LiDAR, and GNSS | 2025 | arXiv | https://arxiv.org/abs/2510.04612 |
| GLIO2: GPU-Parallelized Tightly-Coupled LiDAR-Inertial-GNSS | 2026 | arXiv | https://arxiv.org/abs/2610.12411 |
| UniLoop: Unified Loop Closure Detection from Retrieval to Geometric Verification and Relative Pose | 2026 | arXiv | https://arxiv.org/abs/2611.06378 |

**成熟度：中—成熟。** 【推断】"端到端可微优化"作为一个独立卖点已经不再新鲜（DROID 系列是 2021 年的事），2026 年它以"**用 GFM 初始化 + 经典 BA 精化**"的混合形态回归（见 1.5 的 ScaRF-SLAM），而不是纯端到端。

### 1.8 顺带成型的第 8 条：评测与失效基准（benchmark / dataset）

这条不是方法主线，但 2025–2026 的密度值得单列，因为它是"某方向已卷满"的直接证据——**当一个方向开始批量生产 benchmark，说明方法层面的共识已经形成**。

- Benchmarking VIO in Subterranean Environments Under Sensor Degradation, Miscalibration, and Dynamic Occlusion (2026) https://arxiv.org/abs/2609.18628
- Hilti-Trimble-Oxford Dataset: 360 Visual-Inertial Benchmark with Floor Plan Priors (2026) https://arxiv.org/abs/2607.06464
- Benchmarking Egocentric Visual-Inertial SLAM at City Scale (2025) https://arxiv.org/abs/2509.26639
- Sensor Configuration Matters: Multimodal SLAM on Quadruped Robots (2026) https://arxiv.org/abs/2606.19067
- Have We Mastered Scale in Deep Monocular Visual SLAM? The ScaleMaster Dataset (2026) https://arxiv.org/abs/2602.18174
- Confidently Lost: Silent Failure and Edge Deployment of Dense Visual SLAM under Photon Starvation (2026) https://arxiv.org/abs/2611.30173
- SubT-MRS Dataset (2023) https://arxiv.org/abs/2307.07607；Present and Future of SLAM in Extreme Underground Environments (2022) https://arxiv.org/abs/2208.01787

---

## 2. 饱和 vs 早期

判定标准（**我的推断框架**，非事实）：① 近 12 个月同构论文数量；② 是否已有 survey；③ 剩下的改进是否只剩"换数据集/加先验"；④ 是否已有 benchmark 固化。

### 已"卷满"（同质化、增量改进难发）

| 方向 | 证据 | 还剩什么能做 |
|---|---|---|
| **3DGS-SLAM 的"再提一个系统"** | 3 个月内 20+ 篇同构（1.1 的检索事实）；两篇 survey（2402.13255、2602.04251）已把设计空间讲完 | 只剩：极端场景（ endoscopic/水下/果园已有人占：https://arxiv.org/abs/2611.04358 、https://arxiv.org/abs/2604.11992 、https://arxiv.org/abs/2609.26315 ）、内存/边缘部署、与 VIO 的紧耦合 |
| **事件相机 VIO 主干方法** | ESVO2 已进 T-RO 2025；重心转向标定/benchmark | 只剩：动态场景、与 learning 前端结合、多传感器 |
| **"又一个 VIO 系统"** | OKVIS2-X、各类 VINS 衍生仍在出，但差异点越来越小 | 只剩：特定平台（微小型无人机 https://arxiv.org/abs/2609.30358 ）、极端环境 |
| **纯端到端可微 SLAM** | 卖点已被 DROID 系列消耗完；2026 年以"GFM+经典 BA"混合形态回归 | 见 4.1 |
| **静态、室内、RGB-D 的理想条件 SLAM** | 基准已饱和，审稿人默认要求真实平台 | — |

### 仍在早期（有位置）

1. **可证安全 / 退化下的可证性**（1.6）——理论门槛高，人少，且刚被证明"经典方法在退化下失效"（事实：2610.20490 摘要）。**这是我认为最值得押注的一条。**
2. **GFM 的概率化**：FoundationCov 明确指出现有 GFM "deterministic predictions with limited characterization of uncertainty"，导致难以"reliably incorporate their outputs into downstream geometric estimation and sensor fusion pipelines"（摘要原文）。把 GFM 输出变成**带协方差的测量**，是 VIO 工程直接可用的缺口。
3. **学习与几何的"最小学习"边界**：见 4.2，目前只有零星论文在问"到底该学多少"。
4. **多智能体 / 分布式一致性状态估计**：Distributed and Consistent Multi-Robot Visual-Inertial-Ranging Odometry on Lie Groups (2026) https://arxiv.org/abs/2602.19173 ；Collaborative SLAM with 3DGS survey (2025) https://arxiv.org/abs/2510.23988 。【推断】方法零散、尚无统一评测。
5. **失效检测与"静默失效"**：Confidently Lost (2026) 与 2608.10623 都在处理"系统自信地给出错误答案"。工程价值极高，学术上刚起步。

### 一个反直觉观察（**推断**）

【事实】2026-07 出现 `Does Robust VIO Need More Learning? Geometry-Verified Visual Measurements under Distribution Shift`（https://arxiv.org/abs/2607.17956），其摘要明确写道："learning more of the pipeline does not necessarily improve robustness when deployment conditions differ from the training distribution"，并主张把学习**限制在视觉测量生成**（SEA-RAFT 提供稠密对应 + 不确定性），时序跟踪、几何校验、状态估计保持显式。同期还有 `Not Losing Your Way: Mitigating VIO Drift through On-Demand Visual Feature Creation`（ICRA 2027 投稿中，https://arxiv.org/abs/2611.07687）。

【推断】这说明"学习式前端"这一支在 2024–2025 被过度承诺后，2026 年出现了**回调**：社区开始要求"学习必须带来可测量的鲁棒性增益，且不能牺牲可解释性/可调试性"。对做工程的学生，这是个好消息——经典几何 + 少量学习 仍有发表空间。

---

## 3. 顶会/顶刊审稿人当前最在意什么

**重要限定**：本节 100% 是**我的推断**。我没有读到任何真实审稿意见（未访问 OpenReview/CMT，见第 0 节）。依据只有两条间接证据：(a) 论文自己在 limitation/future work 里反复承认的问题；(b) 2025–2026 录用论文（comment 字段标了 venue 的那批）普遍具备的特征。

按我判断的权重排序：

1. **"你的 baseline 是不是自己搭的稻草人"**。3DGS-SLAM 领域已经积累了大量强 baseline；审稿人默认会问"和 SplaTAM / MonoGS / GSORB-SLAM（RA-L 2025, https://arxiv.org/abs/2410.11356 ）比了吗"。只跟两年前的 ORB-SLAM3 比，基本等于自杀。
2. **真实平台 vs 合成数据**。2026 年出现 Quadruped 传感器配置评测（2606.19067）、城市级 egocentric 基准（2509.26639）、地下退化基准（2609.18628），说明**"只在 Replica/TUM 上跑"已不足以支撑系统类论文**。
3. **鲁棒性必须是可量化的，不是形容词**。退化、失标定、动态遮挡、光子饥饿（2611.30173）都被做成了基准——审稿人会要求你**在这些条件下**报数字，而不是声称"robust"。
4. **效率与可部署性**。T-RO 收 `Bundle Adjustment in the Eager Mode`（2409.12190），RA-L 收 ScaRF-SLAM（2606.00307），都是在回答"这套东西能不能真跑"。嵌入式方向的综述甚至直接质问"Semantic SLAM 是否 ready for embedded systems"（https://arxiv.org/abs/2505.12384 ）。
5. **不确定性的诚实性**。报告协方差就必须做一致性检验（NEES/ATE vs 声称的 σ）；只报 ATE 均值会被追问。
6. **对"新瓶装旧酒"的敏感度**。同质化严重的子领域（3DGS-SLAM），审稿人对"换一个先验/换一个数据集"的容忍度已经很低——这是我的推断，但同构论文的密度（1.1）是事实支撑。
7. **可复现性**。2026 年样本里带 "Code / Project Page" 的比例明显高（如 2609.21347、2611.22335、2410.11356 的 GitHub 链接写在 comment 里）。开源不开源，越来越像硬门槛。

---

## 4. 新范式苗头（出现但还没被大量跟进）

### 4.1 "后端被前向网络吃掉"：feed-forward streaming VIO

**苗头**：AnyVIO（2026, https://arxiv.org/abs/2611.26625 ）把 VIO 做成"流式 GFM + 惯性基础模型（IFM）+ 轻量学习融合头"，**单次前向**出指标尺度位姿，明确以"因子图的计算随轨迹增长"为批评对象。
**对照**：FoundationVIO（2026, https://arxiv.org/abs/2610.14951 ）仍坚持因子图。
**为什么算新范式**：这不是"改个损失函数"，而是**取消滑动窗口优化器**这一 VIO 二十年不变的骨架。
**为什么还没被跟进**：只有个位数论文；缺少公开的、可复现的精度-延迟曲线；且【推断】一旦 GFM 换代，整套方法要重训——工业界不敢押。
**工程含义**：短期内不会取代 VIO 后端，但"用 GFM 做初始化、用经典后端做精化"（ScaRF-SLAM 路线）是确定性更高的中间态。

### 4.2 "最小学习"原则（minimal learning / geometry-verified learning）

**苗头**：2607.17956 主张学习只用于**生成测量 + 预测其不确定性**，几何校验与状态估计保持显式；其 pipeline（SEA-RAFT 稠密流 → 稀疏采样 → 不确定性过滤 → 双目极线一致性校验 → 滑窗 stereo-inertial 估计）实质上是在给"学习式前端"划边界。
**为什么算新范式**：它把可解释性/可调试性重新变成**一等公民**，而不是精度表格的脚注。
**状态**：极早期，目前是"提出质疑"多于"形成方法族"。

### 4.3 几何基础模型的概率化（covariance-aware GFM）

**苗头**：FoundationCov（2026, https://arxiv.org/abs/2611.39478 ）为 GFM 联合预测逐像素深度不确定性、6-DoF 相对位姿**全协方差**、以及内参协方差，并声称"without test-time calibration"就能在未见数据集上反映真实误差。
**为什么算新范式**：GFM 从"位姿生成器"变成"**带协方差的传感器**"，这才可能被塞进 EKF/因子图。这是 VIO 与 GFM 真正缝合的技术前提。
**状态**：单点突破，尚无 benchmark 检验协方差一致性（**未验证**：我没找到针对 GFM 协方差的 NEES 类基准）。

### 4.4 退化条件下的可证性（certifiable under degeneracy）

**苗头**：2610.20490 提出"candidate-driven dual certification"，绕过 SDP 的 rank expansion，在退化下仍能给出全局最优证书。
**为什么算新范式**：把"SLAM 输出可信吗"从经验指标（残差、内点率）升级为**数学证书**。
**状态**：极早期，计算复杂度与实时性的关系**未验证**（我没读到其 runtime 数据）。

### 4.5 表示之争的元层面反思

**苗头**：`What Is The Best 3D Scene Representation for Robotics? From Geometric to Foundation Models`（2025-12, https://arxiv.org/abs/2512.03422 ）不写方法，直接问"点云/体素/SDF/场景图/NeRF/3DGS/基础模型，到底该用哪个"。
**意义**：这类"元论文"的出现，通常标志着一个子领域（神经表示 SLAM）已从"百花齐放"进入"该收敛了"的阶段。【推断】

### 4.6 一个我**不确定**是否成气候的苗头

`RadarSplat-RIO`（2026, https://arxiv.org/abs/2604.13492 ）把 Gaussian Splatting 用到**毫米波雷达**的 BA 上。如果成立，说明"可微渲染 + 非视觉传感器"是可迁移的配方；但雷达的角分辨率与多径特性让这条路的可信度存疑，样本量也只有 1 篇，**我不敢下判断**。

---

## 5. 来源清单

所有 URL 均为 `https://arxiv.org/abs/<id>` 形式，由 arXiv API 返回的真实 ID 拼接；年份取首次提交年月（括号内为作者自填的 venue/comment 原文字段，**不代表已见刊**）。

| 标题 | 年份 | 发表处 | URL |
|---|---|---|---|
| Gaussian Splatting SLAM | 2023 | CVPR 2024 Highlight（comment 原文） | https://arxiv.org/abs/2312.06741 |
| SplaTAM: Splat, Track & Map 3D Gaussians for Dense RGB-D SLAM | 2023 | CVPR 2024（comment 原文） | https://arxiv.org/abs/2312.02126 |
| How NeRFs and 3D Gaussian Splatting are Reshaping SLAM: a Survey | 2024 | arXiv 综述（2024-11 更新） | https://arxiv.org/abs/2402.13255 |
| Towards Next-Generation SLAM: A Survey on 3DGS-SLAM | 2026 | arXiv 综述 | https://arxiv.org/abs/2602.04251 |
| A Survey on Collaborative SLAM with 3D Gaussian Splatting | 2025 | arXiv 综述 | https://arxiv.org/abs/2510.23988 |
| Gaussian Splatting for Real-Time Scene Reconstruction: Methods, Systems, and Trade-offs | 2026 | Pattern Recognition 172:115120, 2026（journal_ref 原文） | https://arxiv.org/abs/2610.17513 |
| FGO-SLAM: Enhancing Gaussian SLAM with Globally Consistent Opacity Radiance Field | 2025 | ICRA 2025（comment 原文） | https://arxiv.org/abs/2509.01547 |
| MMD-SLAM: Structure-Enhanced Multi-Meta Gaussian Distribution-Guided Visual SLAM | 2026 | ICRA 2026（comment 原文） | https://arxiv.org/abs/2606.19874 |
| Cube-Splat: 360° Gaussian Splatting SLAM via Cubemap Factorization | 2026 | ECCV 2026（comment 原文） | https://arxiv.org/abs/2609.21347 |
| GSORB-SLAM: Gaussian Splatting SLAM benefits from ORB features | 2024 | RA-L 2025（comment 原文） | https://arxiv.org/abs/2410.11356 |
| VPGS-SLAM: Voxel-based Progressive 3D Gaussian SLAM in Large-Scale Scenes | 2025 | arXiv | https://arxiv.org/abs/2505.18992 |
| Large-Scale Gaussian Splatting SLAM | 2025 | arXiv | https://arxiv.org/abs/2505.09915 |
| GRAND-SLAM: Local Optimization for Globally Consistent Large-Scale Multi-Agent Gaussian SLAM | 2025 | arXiv | https://arxiv.org/abs/2506.18885 |
| GOLD-SLAM: Gaussian-splatting Omnidirectional LiDAR-Depth SLAM | 2026 | arXiv | https://arxiv.org/abs/2611.32335 |
| Facet-SLAM: Real-Time Triangle Splatting SLAM | 2026 | arXiv | https://arxiv.org/abs/2611.23935 |
| CoSphere-SLAM: Multi-Agent Panoramic Gaussian Splatting SLAM | 2026 | arXiv | https://arxiv.org/abs/2611.22235 |
| GEMOR-GS: Global Extrinsic-calibration-refined Mapping and Online Relocalization for 3DGS SLAM | 2026 | arXiv | https://arxiv.org/abs/2611.13528 |
| DPGS-SLAM: Diffusion-Prior Monocular Gaussian Splatting SLAM | 2026 | arXiv | https://arxiv.org/abs/2611.12038 |
| SG^2SLAM: Spatial Geometry-Informed 3DGS SLAM for Monocular Outdoor Navigation | 2026 | arXiv | https://arxiv.org/abs/2610.36312 |
| D4GS: Efficient Gaussian Splatting SLAM with Depth Priors | 2026 | arXiv | https://arxiv.org/abs/2610.36853 |
| BayesianGS-SLAM: Uncertainty-Aware Neural Rendering SLAM via Probabilistic Formulation | 2026 | arXiv | https://arxiv.org/abs/2609.24140 |
| Dual Covariance Gaussian Splatting SLAM: Decoupling Rendering and Registration | 2026 | arXiv | https://arxiv.org/abs/2609.25746 |
| EndoS3: Endoscopic Semantic Splatting SLAM | 2026 | arXiv | https://arxiv.org/abs/2611.04358 |
| ReefMapGS: Large-Scale Underwater Reconstruction via Multimodal SLAM + GS | 2026 | arXiv | https://arxiv.org/abs/2604.11992 |
| ArborSplat: Online Semantic Gaussian Splatting SLAM for Orchards | 2026 | arXiv | https://arxiv.org/abs/2609.26315 |
| GS-GVINS: GNSS-Visual-Inertial Navigation Augmented by 3D Gaussian Splatting | 2025 | arXiv | https://arxiv.org/abs/2502.10975 |
| SplatTether: Tightly Coupled VI Localization with 3DGS Maps via Learned Correspondence Uncertainty | 2026 | arXiv | https://arxiv.org/abs/2611.35452 |
| Elevator-VIGS: Separating Elevator Motion from Robot Motion in VI-GS SLAM | 2026 | arXiv | https://arxiv.org/abs/2609.23491 |
| DAVIO: Dense Monocular-Inertial SLAM with Feed-Forward Initialization | 2026 | arXiv | https://arxiv.org/abs/2609.27702 |
| ESVO2: Direct Visual-Inertial Odometry with Stereo Event Cameras | 2024 | IEEE T-RO 2025（journal_ref 原文） | https://arxiv.org/abs/2410.09374 |
| ESVIO: Event-based Stereo Visual Inertial Odometry | 2022 | RA-L 8(6), 2023（journal_ref 原文） | https://arxiv.org/abs/2212.13184 |
| PL-EVIO: Robust Monocular Event-based VIO with Point and Line Features | 2022 | arXiv | https://arxiv.org/abs/2209.12160 |
| Event-based Stereo Visual-Inertial Odometry with Voxel Map | 2025 | arXiv | https://arxiv.org/abs/2506.23078 |
| PLED-VINS: A Point-Line Event-Based VI SLAM for Dynamic Environments | 2026 | IROS 2026（comment 原文） | https://arxiv.org/abs/2607.07374 |
| Event-based SLAM Benchmark for High-Speed Maneuvers | 2026 | arXiv | https://arxiv.org/abs/2604.24033 |
| eKalibr-Inertial: Continuous-Time Spatiotemporal Calibration for Event-Based VI Systems | 2025 | arXiv | https://arxiv.org/abs/2509.05923 |
| GINIO: A Geometric SO(3)-Equivariant Interface for Neural Inertial Odometry | 2026 | CoRL 2026（comment 原文） | https://arxiv.org/abs/2609.25338 |
| MosaicIMU: Composing Carrier Experts for Generalizable Neural Inertial Odometry | 2026 | CoRL 2026（comment 原文） | https://arxiv.org/abs/2606.09355 |
| PLATO: Preintegration Learning from Accurate Trajectory Observations for Neural Inertial Odometry | 2026 | arXiv | https://arxiv.org/abs/2609.06450 |
| LBDU-VIO: Learned Bias Dynamics and Uncertainty for VIO with Unreliable Vision | 2026 | arXiv | https://arxiv.org/abs/2609.39125 |
| FoundationVIO: Enforcing Metric Scale in Feed-forward Visual-Inertial Odometry | 2026 | arXiv | https://arxiv.org/abs/2610.14951 |
| AnyVIO: Feed-Forward Streaming Visual-Inertial Odometry Across Platforms | 2026 | arXiv | https://arxiv.org/abs/2611.26625 |
| DINO-VO: A Feature-based Visual Odometry Leveraging a Visual Foundation Model | 2025 | RA-L（comment 原文） | https://arxiv.org/abs/2507.13145 |
| ScaRF-SLAM: Scale-Consistent Reconstruction with Feed-Forward Models and Classical Visual SLAM | 2026 | RA-L 11(11), 2026（journal_ref 原文） | https://arxiv.org/abs/2606.00307 |
| FoundationCov: Making Geometric Foundation Models Probabilistic with Predictive Covariances | 2026 | arXiv | https://arxiv.org/abs/2611.39478 |
| VGGT-Long++: Globally Consistent Long-Sequence 3D Reconstruction | 2026 | arXiv | https://arxiv.org/abs/2611.41137 |
| Embodied-VGGT: Preserving Reliable Local Geometry for Long-Sequence Reconstruction | 2026 | arXiv | https://arxiv.org/abs/2611.33964 |
| VGGT-μ: Lightweight Relative Pose Regression at Scale | 2026 | arXiv | https://arxiv.org/abs/2611.36151 |
| LoopVGGT: Training-Free Looped Vision Geometry Transformers | 2026 | arXiv | https://arxiv.org/abs/2611.38227 |
| VGGT-GS SLAM: Uncalibrated Monocular Gaussian Splatting SLAM with Feed-Forward Priors | 2026 | arXiv | https://arxiv.org/abs/2609.19628 |
| Advances in Feed-Forward 3D Reconstruction and View Synthesis: A Survey | 2025 | arXiv 综述 | https://arxiv.org/abs/2507.14501 |
| What Is The Best 3D Scene Representation for Robotics? From Geometric to Foundation Models | 2025 | arXiv | https://arxiv.org/abs/2512.03422 |
| Towards Certifiable State Estimation under Observability Degeneracy | 2026 | arXiv | https://arxiv.org/abs/2610.20490 |
| When Your State Estimator Has Lost The Plot: Detecting Estimator Failures Via Spectral Analysis | 2026 | arXiv | https://arxiv.org/abs/2608.10623 |
| SUPER: Sensitivity-based Uncertainty-aware Performance and Risk Assessment in VIO | 2025 | arXiv | https://arxiv.org/abs/2512.14189 |
| MUSE: Multimodal Uncertainty Quantification of State Estimation | 2026 | arXiv | https://arxiv.org/abs/2605.17421 |
| LODESTAR: Degeneracy-Aware LiDAR-Inertial Odometry with Adaptive Schmidt-Kalman Filter | 2025 | RA-L（comment 原文） | https://arxiv.org/abs/2511.09142 |
| ALIVE-LIO: Degeneracy-Aware Learning of Inertial Velocity for ESKF-Based LIO | 2026 | arXiv | https://arxiv.org/abs/2604.02706 |
| D²-LIO: Enhanced Optimization for LiDAR-IMU Odometry Considering Directional Degeneracy | 2025 | arXiv | https://arxiv.org/abs/2508.14355 |
| FAST-LIVGO: A Degeneracy-Robust LiDAR-Inertial-Visual-GNSS Fusion Odometry | 2026 | IROS 2026（comment 原文） | https://arxiv.org/abs/2606.19190 |
| DGV-DLIVO: Degeneracy-Guided Visual Fusion for Direct LIVO in Tunnels | 2026 | arXiv | https://arxiv.org/abs/2611.22385 |
| Bundle Adjustment in the Eager Mode | 2024 | IEEE T-RO 2026（journal_ref 原文） | https://arxiv.org/abs/2409.12190 |
| DROID-SLAM in the Wild | 2026 | CVPR 2026（comment 原文） | https://arxiv.org/abs/2603.19076 |
| OKVIS2-X: Open Keyframe-based VI SLAM Configurable with Dense Depth or LiDAR, and GNSS | 2025 | arXiv | https://arxiv.org/abs/2510.04612 |
| GLIO2: GPU-Parallelized Tightly-Coupled LiDAR-Inertial-GNSS System | 2026 | arXiv | https://arxiv.org/abs/2610.12411 |
| UniLoop: Unified Loop Closure Detection from Retrieval to Geometric Verification | 2026 | arXiv | https://arxiv.org/abs/2611.06378 |
| Distributed and Consistent Multi-Robot Visual-Inertial-Ranging Odometry on Lie Groups | 2026 | arXiv | https://arxiv.org/abs/2602.19173 |
| Square-Root Inverse Filter-based GNSS-Visual-Inertial Navigation | 2024 | arXiv | https://arxiv.org/abs/2405.10874 |
| Does Robust VIO Need More Learning? Geometry-Verified Visual Measurements under Distribution Shift | 2026 | arXiv | https://arxiv.org/abs/2607.17956 |
| Not Losing Your Way: Mitigating VIO Drift through On-Demand Visual Feature Creation | 2026 | 投稿 ICRA 2027（comment 原文） | https://arxiv.org/abs/2611.07687 |
| Benchmarking VIO in Subterranean Environments Under Sensor Degradation, Miscalibration, Dynamic Occlusion | 2026 | arXiv | https://arxiv.org/abs/2609.18628 |
| Hilti-Trimble-Oxford Dataset: 360 Visual-Inertial Benchmark with Floor Plan Priors | 2026 | arXiv | https://arxiv.org/abs/2607.06464 |
| Benchmarking Egocentric Visual-Inertial SLAM at City Scale | 2025 | arXiv | https://arxiv.org/abs/2509.26639 |
| Sensor Configuration Matters: A Systematic Evaluation of Multimodal SLAM on Quadruped Robots | 2026 | arXiv | https://arxiv.org/abs/2606.19067 |
| Have We Mastered Scale in Deep Monocular Visual SLAM? The ScaleMaster Dataset | 2026 | arXiv | https://arxiv.org/abs/2602.18174 |
| Confidently Lost: Silent Failure and Edge Deployment of Dense Visual SLAM under Photon Starvation | 2026 | arXiv | https://arxiv.org/abs/2611.30173 |
| SubT-MRS Dataset: Pushing SLAM Towards All-weather Environments | 2023 | arXiv | https://arxiv.org/abs/2307.07607 |
| Present and Future of SLAM in Extreme Underground Environments | 2022 | arXiv | https://arxiv.org/abs/2208.01787 |
| Is Semantic SLAM Ready for Embedded Systems? A Comparative Survey | 2025 | Elsevier Robotics and Autonomous Systems（comment 原文） | https://arxiv.org/abs/2505.12384 |
| TinyCVIO: Constellation-Aided VIO for Nanodrones | 2026 | arXiv | https://arxiv.org/abs/2609.30358 |
| RadarSplat-RIO: Indoor Radar-Inertial Odometry with GS-Based Radar BA | 2026 | arXiv | https://arxiv.org/abs/2604.13492 |
| Monocular Event-Inertial Odometry with Adaptive Decay-based Time Surface | 2024 | IROS（comment 原文） | https://arxiv.org/abs/2409.13971 |
| Edged USLAM: Edge-Aware Event-Based SLAM with Learning-Based Depth Priors | 2026 | ICRA 2026（comment 原文） | https://arxiv.org/abs/2603.08150 |

### 未验证项（明确列出，避免读者误当事实）

- **未验证**：各期刊/会议 2025–2026 的**实际录用率、审稿意见、引用量排名**——未访问 OpenReview/CMT/Google Scholar。
- **未验证**：`comment` 字段标 "ICRA 2026 / IROS 2026 / CoRL 2026 / ECCV 2026 / CVPR 2026" 的论文是否**最终见刊**（作者自填，存在被拒后未更新的可能）。
- **未验证**：`4D dynamic SLAM`、`event + SLAM` 两条补充检索因 arXiv HTTP 429 限流失败，相关判断样本不完整。
- **未验证**：2610.20490 的实时性/runtime 表现；FoundationCov 的协方差一致性是否有第三方基准检验。
