# 未解决问题清单

> 领域：Visual-Inertial Odometry / Visual SLAM。写作日期 2026-12-01。
> 标注约定：**【事实】**＝本轮通过 arXiv API 实际取回标题/日期/摘要并核验过；**【判断】**＝调查员的推理与取舍建议；**【未核验】**＝仅凭领域常识或只核验了标题，摘要/正文/链接未逐条验证；
> **【未验证 URL】**＝该链接本轮因检索服务限流或域名不可达，未能打开，故不给可信 URL。
> 本轮工具预算受限（约 16 次调用），arXiv API 出现 HTTP 429 限流，因此**部分经典工作只核验到标题与年份层级**，下文如实标注。

---

## 0. 先给判据：怎么区分"真缝隙"与"伪缝隙"

给一个做 VIO 的学生，最重要的不是问题清单，而是**筛问题的尺子**。四条判据（全部为我的判断）：

1. **可失败性**：能否构造一个场景，让当前 SOTA 明确挂掉，而且挂得有统计意义（不是偶发 outlier）。挂不掉 = 伪缝隙。
2. **可观性/物理性**：问题是不是物理上不可观（纯旋转下的尺度、零激励下的时间偏移）。物理不可观的东西不能"解决"，只能"检测 + 降级"。把它当算法创新点写论文，是审稿人最容易打回的类型。
3. **评测存在性**：有没有公开数据 + 可复现协议。若评测都不存在，那"缝隙"其实是"缺 benchmark"，这**也是一种可攻的缝隙**（见 §1 第 1 条与 §3）。
4. **边际收益**：过去 24 个月该指标是否还在动。ATE 从 0.06 m 降到 0.055 m 的论文属于惯性续写。

---

## 1. 真缝隙（按可攻性排序）

排序依据：可攻性 = 评测可得性 × 单人在 6–12 个月内做出增量结果的可能性 × 问题的新鲜度。**不按"重要性"排序。**

### G1. 退化/失效的在线自省（introspection）与"静默失败"检测 —— 最可攻

**问题描述**：VIO 在视觉退化时很少"报错"，而是继续以满帧率输出错误位姿、且内部统计量（inlier ratio、残差、协方差）看起来一切正常。这不是鲁棒性问题，是**可信度问题**。

**为什么难**：
- 现有健康指标全是手工代理量（特征数、inlier 比例、光度残差、IMU 激励度），阈值靠手调，换场景即失效。
- 协方差本身不可信（见 G2），所以"用协方差判断是否失败"是循环论证。
- 学习式前端会**发明几何**：两帧纯噪声也能给出很高的自一致性。

**当前最好方案到什么程度（【事实】，摘要级）**：
- 《Confidently Lost: Silent Failure and Edge Deployment of Dense Visual SLAM under Photon Starvation》（2026-11，[arXiv:2611.30173](https://arxiv.org/abs/2611.30173)）实测：9 级量化噪声的两帧"无场景"输入，MASt3R-SLAM 的跨视图几何自一致度 0.936；真实暗帧对 0.935。暗光序列上系统吃掉 1605 帧、只产出 7 个关键帧、**拒绝 0 条 factor-graph 边**、报告满帧率，而被接受的对应中 >95% 违反 ground-truth 对极几何。更狠的一点：**同一个被膨胀的统计量被两个子系统按相反方向使用**——keyframing 因它挨饿，relocalization 因它几乎接受所有候选。这说明问题不是"阈值没调好"，而是"指标语义没定义"。
- 《When Your State Estimator Has Lost The Plot: Detecting Estimator Failures Via Spectral Analysis》（2026-08，[arXiv:2608.10623](https://arxiv.org/abs/2608.10623)）明确写道：covariance 一类不确定性度量依赖理想化假设、**倾向于过度自信（overconfident）**，而更新的数据驱动方法又被绑定在训练分布上；作者提出传感器无关的频域（速度估计功率谱）自省方法，在 VIO / LiDAR-inertial / radar-inertial 的户外飞行数据上评测。
- 《Benchmarking Visual-Inertial Odometry in Subterranean Environments Under Sensor Degradation, Miscalibration, and Dynamic Occlusion》（2026-09，[arXiv:2609.18628](https://arxiv.org/abs/2609.18628)）指出：现有评测**以标称条件精度为主，对"部署时到底何时失败"几乎无洞察**；他们用 CERBERUS 数据集做了 9 种实用扰动的 failure-centric 压力测试，覆盖滤波式、优化式、学习式三类共 4 个系统（IMU bias/noise 变化、相机内参/外参漂移、动态遮挡等）。

**还缺什么（【判断】）**：
- 没有一个**跨传感器、可校准、可解释**的"健康度"标量；现有工作各造各的指标，互不可比。
- 没有公认的 failure detection 评测协议：detection latency、false-alarm rate、以及"误报的代价"如何计入，都没有社区共识。benchmark 只报 ATE，而 ATE 恰恰对"静默失败"最不敏感（失败段长度短时被平均掉）。
- **可攻点**：把 G1 做成"协议 + 指标 + 基线"三件套，比再提一个 robustness loss 有价值得多。

### G2. 不确定性校准（calibration）与"协方差能不能被下游使用"

**问题描述**：VIO 输出的协方差几乎从不在真实数据上做统计校准检验（NEES/χ²），导致下游（规划、主动感知、多机融合、故障切换）无法把它当概率量用。

**为什么难**：
- 真实数据上 NEES 检验需要**与估计误差相关的** ground truth，且误差序列强自相关，标准 χ² 检验的前提不成立。
- 优化式 VIO 的协方差来自 Hessian 近似（含 marginalization 线性化误差、FEJ 近似），本身不是后验协方差。
- 学习前端输出的是**偶然不确定性（aleatoric）代理**，与状态后验的认知不确定性（epistemic）不是一回事，但文献里常混用。

**当前最好方案（【事实】，摘要级）**：
- 《SUPER: Sensitivity-based Uncertainty-aware Performance and Risk Assessment in Visual Inertial Odometry》（2025-12，[arXiv:2512.14189](https://arxiv.org/abs/2512.14189)）——把"不确定性"直接连到"性能与风险"，方向正确（标题已核验，正文未读）。
- 《MUSE: Multimodal Uncertainty Quantification of State Estimation》（2026-05，[arXiv:2605.17421](https://arxiv.org/abs/2605.17421)）、
  《LBDU-VIO: Learned Bias Dynamics and Uncertainty for Visual-Inertial Odometry with Unreliable Vision》（2026-09，[arXiv:2609.39125](https://arxiv.org/abs/2609.39125)）——说明"视觉不可靠时的不确定性"已成独立子话题（标题级核验）。
- 《Does Robust VIO Need More Learning? Geometry-Verified Visual Measurements under Distribution Shift》（2026-07，[arXiv:2607.17956](https://arxiv.org/abs/2607.17956)）：只用 SEA-RAFT 出稠密立体对应 + 对应不确定性，时序跟踪、几何验证、状态估计全部保持显式，直接质疑"学得越多越鲁棒"。

**还缺什么（【判断】）**：领域里 uncertainty / risk / failure probability 三个概念被混用，**没有统一的校准指标与报告规范**（类似天气预报的 reliability diagram + ECE，但针对 6-DoF 位姿）。谁把"位姿协方差的可复现校准评测"做出来，谁就拿到一个长期被引的坐标。

### G3. 退化条件下的融合权重自适应：learned measurement vs. explicit geometry 的边界

**问题描述**：视觉退化时该降权、该拒观测、还是该换模态？降多少？现有系统多用固定或启发式权重。

**为什么现在特别值得做（【事实】+【判断】）**：
- 2607.17956 的结论是一个**可以被复现/被反驳的强主张**："鲁棒 VIO 不需要更多学习，只需把学习限制在测量生成 + 不确定性预测"。这类"边界主张"是最好的选题——你既可以用新数据集支持它，也可以用一个反例推翻它，两种结果都能发。
- 2609.18628 提供了现成的扰动协议（9 种扰动）作为压力测试床。

### G4. 时空标定与可观测性：低激励下的"自洽但错误"

**问题描述**：IMU-相机时间偏移（td）与外参在低激励/匀速运动下不可观；在线估计器会收敛到一个**自洽但错误**的值，并且此后所有一致性检验都通过。

**为什么难**：这是典型的"不可观 → 估计器仍给数"问题。可观性分析能说"此刻不可观"，但工程系统不会因此停机。

**当前最好方案（【事实】，标题/摘要级）**：
- 《Universal Online Temporal Calibration for Optimization-based Visual-Inertial Navigation Systems》（2025-01，[arXiv:2501.01788](https://arxiv.org/abs/2501.01788)）。
- 《TON-VIO: Online Time Offset Modeling Networks for Robust Temporal Alignment in High Dynamic Motion VIO》（2024，[arXiv:2403.12504](https://arxiv.org/abs/2403.12504)）——直指**高动态运动**下时间对齐失败，说明"高动态"这一格仍有洞。
- 《Online Self-Calibration for Visual-Inertial Navigation Systems: Models, Analysis and Degeneracy》（2022，[arXiv:2201.09170](https://arxiv.org/abs/2201.09170)）——把 degeneracy 讲清楚了，是理论基线。
- 《DOGE: An Extrinsic Orientation and Gyroscope Bias Estimation for Visual-Inertial Odometry Initialization》（2024-12，[arXiv:2412.08135](https://arxiv.org/abs/2412.08135)）。
- 《Quantifying Motion Excitation for Metric Scale Observability in Monocular Visual-Inertial Odometry》（2026-03，[arXiv:2603.26740](https://arxiv.org/abs/2603.26740)）——把"激励够不够"变成可量化指标，这正是 G4 需要的工具。

**可攻点（【判断】）**：不是再写一个标定算法，而是**在线判据 + 拒绝机制**：给定当前激励，明确输出"td/外参此刻不可观，以下数值不可用于下游"。这与 G1 是同一个方法论母题。

### G5. 视觉长期多会话：外观变化下的地图维护与"变化 vs 动态"

**问题描述**：跨昼夜/季节/施工的多会话视觉重定位与地图维护。LiDAR 侧已相当成熟，视觉侧被外观变化卡住。

**事实/现状**：
- Hilti SLAM Challenge 2023 明确以**单会话 + 多会话**跨传感器组合为评测轴（[arXiv:2404.09765](https://arxiv.org/abs/2404.09765)，2024）——【事实，标题级】。
- 2026 年该系列仍在跑：Hilti-Trimble SLAM Challenge 2026 有参赛系统报告（[arXiv:2611.20568](https://arxiv.org/abs/2611.20568)），配套数据集为《Hilti-Trimble-Oxford Dataset: 360 Visual-Inertial Benchmark with Floor Plan Priors》（2026-07，[arXiv:2607.06464](https://arxiv.org/abs/2607.06464)）——【事实】。说明"多会话 + 先验平面图"仍是活跃的未解评测轴。
- 《Online Geometric Change Detection via Scene Decomposition》（2026-09，[arXiv:2609.17302](https://arxiv.org/abs/2609.17302)）、
  《Topology-Aware Decision Making for Multi-Session Localization and Mapping》（2026-02，[arXiv:2602.17226](https://arxiv.org/abs/2602.17226)）。
- 应用侧仍把"多会话"当卖点：水下沉船多会话 VI SLAM（2026-07，[arXiv:2607.10925](https://arxiv.org/abs/2607.10925)）。

**可攻性判断**：**中**。数据可得（Hilti 系列公开），但需要真机采集才能做出新东西；做纯算法增量可以，做"新场景"不行。

### G6. 回环/重定位的"自信错误"与拒绝能力

**问题描述**：perceptual aliasing 下回环验证的 precision 崩塌，而系统没有"我不确定"的输出通道；relocalization 在退化视觉下会接受几乎所有候选。

**事实**：2611.30173（2026-11）给出了极端但可复现的证据：因为同一个膨胀统计量被反向使用，relocalization 几乎接受每一个候选。【事实，摘要级】
**现状**：多相机 + relocalization 的系统化工程在推进（《GeoFlow-SLAM++》，2026-06，[arXiv:2606.22051](https://arxiv.org/abs/2606.22051)）。【事实，标题级】

**判断**：这是 G1 的一个特例，但评测指标不同（需要 place-recognition 的 precision-recall + "拒识率"）。单独立题也可以。

### G7. 学习式 / feed-forward VIO 的尺度与泛化（2025–2026 新缝隙，成长最快）

**为什么算真缝隙**：这是一整类**新系统范式**带来的新失败模式，且评测刚出现、标准未定，学生进去不算迟到。

**事实**：
- 《Have We Mastered Scale in Deep Monocular Visual SLAM? The ScaleMaster Dataset and Benchmark》（2026-02，[arXiv:2602.18174](https://arxiv.org/abs/2602.18174)）——标题本身就是一个 open question。
- 《FoundationVIO: Enforcing Metric Scale in Feed-forward Visual-Inertial Odometry》（2026-10，[arXiv:2610.14951](https://arxiv.org/abs/2610.14951)）；
  《ProManO: Beyond Sim(3) for Metric Upgrade of Feed-Forward Geometry with Visual-Inertial Anchors》（2026-11，[arXiv:2611.34480](https://arxiv.org/abs/2611.34480)）；
  《AnyVIO: Feed-Forward Streaming Visual-Inertial Odometry Across Platforms》（2026-11，[arXiv:2611.26625](https://arxiv.org/abs/2611.26625)）；
  《Accord: Universal Online Metric Localization and Dense Mapping from one Camera and an IMU》（2026-11，[arXiv:2611.25279](https://arxiv.org/abs/2611.25279)）；
  《Efficient Feature-Free Initialization for Monocular Visual-Inertial Systems Using a Feed-Forward 3D Model》（2026-05，[arXiv:2605.17327](https://arxiv.org/abs/2605.17327)）。
- 反面证据：《Does Robust VIO Need More Learning?》（2607.17956）显示"学得更多"≠"更鲁棒"。

**判断**：**最高性价比的新手选题区**——基线新、数据公开、失败模式清晰（尺度、跨平台/跨相机泛化、分布漂移），且"用经典几何方法打败一个 foundation-model 管线"是一条现成的论文叙事。

### G8. 动态场景：从"剔除人"到"半静态世界"

**问题描述**：真正没解决的不是"画面里有人"，而是（a）动态物体占据大部分视野、（b）动态物体与静态结构的耦合（遮挡/反光）、（c）**缓慢变化的结构**（门开关、货物堆放）与"动态"的区分。

**事实**：VIODE 数据集即为此而建（《VIODE: A Simulated Dataset to Address the Challenges of Visual-Inertial Odometry in Dynamic Environments》，2021，[arXiv:2102.05965](https://arxiv.org/abs/2102.05965)）；《STAG-VIO》（2024，[arXiv:2411.19289](https://arxiv.org/abs/2411.19289)）；《PLED-VINS: A Point-Line Event-Based Visual Inertial SLAM for Dynamic Environments》（2026-07，[arXiv:2607.07374](https://arxiv.org/abs/2607.07374)）；2609.18628 把 dynamic occlusion 纳入扰动矩阵。
**判断**：**"剔除动态物体"本身是伪缝隙**（见 §2），**"半静态/语义变化"是真缝隙**但偏难，且与 G5 重叠。

### G9. 事件相机 + 高速机动 + 运动模糊

**事实**：《Event-based SLAM Benchmark for High-Speed Maneuvers》（2026-04，[arXiv:2604.24033](https://arxiv.org/abs/2604.24033)）、ESVO2（2024，[arXiv:2410.09374](https://arxiv.org/abs/2410.09374)）。
**判断**：真缝隙，但**可攻性低**（需要事件相机硬件 + 同步）。除非实验室已有设备，不建议作为起步选题。

### G10. 边缘算力/能耗约束下的 VIO

**事实**：《RGB-D SLAM on the Edge: Benchmarking and Profiling RTAB-Map and ORB-SLAM3 on the Raspberry Pi 5》（2026-11，[arXiv:2611.16472](https://arxiv.org/abs/2611.16472)）；面向 micro/nano-UAV 的下视 VIO（2025-09，[arXiv:2509.10021](https://arxiv.org/abs/2509.10021)）。
**判断**：工程缝隙，不是科学缝隙。适合做"复现 + 系统级评测"型工作，不适合做理论贡献。

---

## 2. 伪缝隙（已被解决）

> 本节同时覆盖两种伪缝隙：**已被解决**的，以及**物理上不可解、但永远"看起来还开着"**的（后者更危险）。
> 这一节是本文最有用的部分：**下列题目在 2026 年做，大概率得到"审稿人：incremental"的评价**。每条给出理由，并特意区分"已解决"与"物理上不可解"两类——后者更危险，因为它永远"看起来还开着"。

| # | 表面上的问题 | 真实状态 | 判定依据 |
|---|---|---|---|
| P1 | **卷帘快门（rolling shutter）建模** | 已基本解决 | 连续时间 / RS 建模在 2019–2022 已闭环：Ctrl-VIO（2022，[arXiv:2208.12008](https://arxiv.org/abs/2208.12008)）、连续时间样条 VIO（2021，[arXiv:2109.09035](https://arxiv.org/abs/2109.09035)）、RS 直接法 VIO（2019，[arXiv:1911.01015](https://arxiv.org/abs/1911.01015)）。残余只在"极高速 + 极近景 + 无 IMU 支撑"的角落。【事实：标题/年份核验；判断：边际收益低】 |
| P2 | **单目 VIO 的尺度漂移** | 中短序列已解决 | DM-VIO 的 delayed marginalization 做尺度+重力精化（2022，[arXiv:2201.04114](https://arxiv.org/abs/2201.04114)）。剩余退化是长距离慢漂，属于"任何里程计都有"的普适问题。 |
| P3 | **纯旋转下的尺度/平移** | **物理不可观，不可"解决"** | 无平移激励 ⇒ 尺度不可观。正确做法是检测 + 降级 + 上报不可观，不是"新算法"。把它写成贡献会被直接质疑。参见 G4 的可观性工具（2603.26740）。 |
| P4 | **IMU 预积分理论** | 已闭合 | 2017 年 Forster 体系之后无本质缺口。多相机/多 IMU 的推广也已有（MAVIS 2023，[arXiv:2309.08142](https://arxiv.org/abs/2309.08142)）。 |
| P5 | **离线标定工具链（相机-IMU、多相机）** | 已成熟 | 离线时空标定 + 工具箱是标准流程；真正开着的只是"在线/低激励"分支（G4）。 |
| P6 | **动态场景里的"人"剔除** | 已饱和 | 语义 + 几何 + 多视图一致性在 Bonn/VIODE 一类数据上已打好；继续刷 seg-mask 精度是惯性续写。【判断】 |
| P7 | **EuRoC 室内小场景的 ATE 排名** | 已饱和 | 多年无实质变化，0.05–0.1 m 量级的差异多为调参/随机性。**换数据集或换指标**才有意义。【判断】 |
| P8 | **回环检测的 BoW / 词袋** | 已被取代 | DBoW 类方法在视觉侧已被学习描述子与 VPR 取代，基础层面无缝隙（但"验证与拒识"仍开着，见 G6）。 |
| P9 | **"加语义分割提升鲁棒性"** | 边际递减 | 大量 2021–2024 论文已覆盖；除非有新失败模式，否则是包装。【判断】 |
| P10 | **初始化（visual-inertial initialization）** | 接近解决 | 已有成熟闭式/优化式方案，2026 仍在出工程改进（如 2605.17327 的无特征初始化），属"好用但非科学缺口"。 |

**提醒（【判断】）**：P1/P2/P3 这类"看起来还开着"的题，在文献里会**持续**出现新论文——这正是"惯性续写"的机制：每篇都以"然而，在极端情况下……"开头。看到这种句式，先问"极端情况有多极端、有没有人真的会遇上"。

---

## 3. 验证手段的现实性

### 3.1 可以纯离线 / 仿真完成（**推荐起步区**）

| 手段 | 类型 | 适配问题 | 核验状态 |
|---|---|---|---|
| VIODE（2021，[arXiv:2102.05965](https://arxiv.org/abs/2102.05965)） | 仿真 + 动态物体 | G8、G1（动态遮挡） | 【事实】 |
| SubT-MRS（2023，[arXiv:2307.07607](https://arxiv.org/abs/2307.07607)） | 真实多模态，地下/退化 | G1、G5 | 【事实】 |
| CERBERUS-based 扰动压力测试协议（2026，[arXiv:2609.18628](https://arxiv.org/abs/2609.18628)） | 真实数据 + **9 种注入扰动** | **G1、G3 首选** | 【事实：摘要明确写了扰动种类】 |
| ScaleMaster（2026，[arXiv:2602.18174](https://arxiv.org/abs/2602.18174)） | 深度单目 SLAM 尺度 benchmark | G7 | 【事实，标题级】 |
| Hilti-Trimble-Oxford 360 VI Benchmark + floor plan 先验（2026，[arXiv:2607.06464](https://arxiv.org/abs/2607.06464)） | 真实，含单/多会话 | G5、G6 | 【事实，标题级】 |
| Oxford Day-and-Night（2025，[arXiv:2506.04242](https://arxiv.org/abs/2506.04242)） | 昼夜外观变化 | G5 | 【事实，标题级】 |
| SubTGraph（2026，[arXiv:2605.20917](https://arxiv.org/abs/2605.20917)） | **可控拓扑**的地下环境合成 | G1 压力测试的可扩展化 | 【事实，标题级】 |
| SLABIM（2025，[arXiv:2502.16856](https://arxiv.org/abs/2502.16856)） | SLAM-BIM 耦合 | G5 | 【事实，标题级】 |
| RTK-SLAM 数据集（2026，[arXiv:2604.07151](https://arxiv.org/abs/2604.07151)） | GNSS 退化下的绝对精度真值 | G2（真值质量） | 【事实，标题级】 |
| TUM VI（2018）、EuRoC（2016） | 经典真实基准 | 只适合做基线对照，**不适合做新贡献的唯一证据** | 【未核验】URL 未验证 |

**最强的一条现实路径（【判断】）**：不要去等"完美的退化数据集"，而是**拿一个已标定好的真实序列 + 自己在离线管线里注入退化**（外参漂移、td 偏移、时间戳抖动、加噪/motion blur、帧丢弃、光照 gamma 变换）。2609.18628 已经证明这条路能产出可发表的结论，而且**完全可复现、零采集成本**。这是单个学生最该用的武器。

### 3.2 需要标定过的真实序列 + 可信真值

- 《Spatiotemporal Calibration and Ground Truth Estimation for High-Precision SLAM Benchmarking in Extended Reality》（2025-12，[arXiv:2512.07221](https://arxiv.org/abs/2512.07221)）、
  《MoCap2GT: A High-Precision Ground Truth Estimator for SLAM Benchmarking Based on Motion Capture and IMU Fusion》（2025-07，[arXiv:2507.12920](https://arxiv.org/abs/2507.12920)）。
- 【判断】这一类说明：**真值本身就是一个未解决的工程问题**。要做 G2（协方差校准），你的瓶颈不是算法而是"参考位姿的协方差"。这既是障碍也是机会。

### 3.3 必须真机（**高风险选题区**）

- 极端光照（夜间、强逆光、进出隧道的光照阶跃）、雾/尘/雨。
- 真实 IMU 的振动、饱和、温漂（仿真 IMU 通常过于理想）。
- 跨季节/跨施工的长期外观变化（时间成本以月计，单人不现实）。
- 水下/特殊介质（折射、浑浊）：SVIn+（2026-10，[arXiv:2610.36454](https://arxiv.org/abs/2610.36454)）、GeVI-SLAM（2025-10，[arXiv:2510.24533](https://arxiv.org/abs/2510.24533)）。
- 事件相机（G9）、高速机动。
- 真实卷帘 + 高速运动模糊的耦合。

### 3.4 一个被普遍忽略的事实：**评测缺口本身是缝隙**

【判断】G1/G2 做不动的根本原因是：**公开数据集里几乎不存在"失败标注"和"真值协方差"**。所有 benchmark 都在比 ATE / RPE，没有比"你在第几秒该报警、你有没有报"。谁能交付一个带 failure label + 参考协方差的公开集（哪怕是注入退化造出来的），谁就定义了这个子领域的问题。这比再多一个 uncertainty-aware loss 值钱。

---

## 4. 三类重点问题的现状

### 4.1 传感器退化 / 条件恶化的在线检测与自适应

**结论：真缝隙，且是当下最可攻的一条。**

- **事实**：
  - 2609.18628 的出发点即"现有评测重标称精度、轻部署失败"，并给出 9 种扰动的 failure-centric 协议。【事实，摘要级】
  - 2611.30173 给出"静默失败"的定量证据链：噪声输入拿到 0.936 的自一致度、1605 帧产出 7 关键帧、拒绝 0 条边、>95% 对应违反真值对极几何、**同一统计量被两个子系统反向阈值化**。【事实，摘要级】
  - 2608.10623 指出 covariance **tends to be overconfident**、数据驱动自省绑定训练分布，并提出传感器无关的频域自省。【事实，摘要级】
- **判断**：
  - 领域现状是"一堆代理指标 + 手调阈值 + 事后调参"。缺的是**语义明确的健康度定义**（例如"当前位姿在 1 s 内的 3σ 误差界"）与**可比的报警评测**。
  - 自适应的主流仍是启发式降权，"何时该停/该问/该换模态"这类**决策层**问题几乎无人系统研究。这是缝隙里最结构性的一块。
  - 提醒：这条线的论文很容易写成"又一个鲁棒性 trick"。要立住，必须自带**新指标**（detection latency / false alarm / 报警后误差是否真的下降），否则会被归到 P9。

### 4.2 多传感器一致性与可观测性

**结论：理论工具已足够，缺的是"把可观测性接到在线决策上"。属于真缝隙但偏硬核。**

- **事实**：
  - 在线自标定的模型/分析/degeneracy 已被系统处理（2022，[arXiv:2201.09170](https://arxiv.org/abs/2201.09170)）。
  - 运动激励被量化成尺度可观性的指标（2026-03，[arXiv:2603.26740](https://arxiv.org/abs/2603.26740)）。
  - 可观测性仍在出新分析：双四元数下的观测条件与滤波器设计（2026-05，[arXiv:2605.02054](https://arxiv.org/abs/2605.02054)）、基于光流约束的几何观测器（2026-11，[arXiv:2611.20098](https://arxiv.org/abs/2611.20098)）。
  - 多机/分布式的一致性仍是活题：分布式一致的 multi-robot visual-inertial-ranging odometry on Lie groups（2026-02，[arXiv:2602.19173](https://arxiv.org/abs/2602.19173)）。
- **判断**：
  - "再写一个可观测性证明"边际很低（工具成熟、审稿人熟悉）。**真缝隙在闭环**：把可观测性/一致性度量喂进在线决策——什么时候该触发标定、该不该信任视觉、该不该重初始化。
  - 一致性的**实证验证**在 VIO 文献里几乎缺失：NEES 报告极少，原因是真值协方差难得（见 §3.2）。这是一个"方法论缺口"，比算法缺口更容易做出新东西。

### 4.3 不确定性校准与可信输出

**结论：论文数量爆发，但"校准"作为可测属性仍然缺位。真缝隙，且概念层面最容易做出区分度。**

- **事实**：2025–2026 出现密集产出——SUPER（风险/性能评估，2025-12，[arXiv:2512.14189](https://arxiv.org/abs/2512.14189)）、MUSE（多模态 UQ，2026-05，[arXiv:2605.17421](https://arxiv.org/abs/2605.17421)）、LBDU-VIO（视觉不可靠时的 bias/uncertainty，2026-09，[arXiv:2609.39125](https://arxiv.org/abs/2609.39125)）、SplatTether（学习对应的不确定性，2026-11，[arXiv:2611.35452](https://arxiv.org/abs/2611.35452)）、MAC-I²（度量感知协方差，2026-09，[arXiv:2609.07116](https://arxiv.org/abs/2609.07116)）、FoundationCov（把几何基础模型概率化，2026-11，[arXiv:2611.39478](https://arxiv.org/abs/2611.39478)）。
- **判断**：
  - 这一片是**概念最混乱**的地方：uncertainty（统计量）、risk（任务后果）、failure probability（事件概率）三者被混用，导致"我们的不确定性更准"无法被证伪。
  - 真正缺的是**定义与测量**：给 6-DoF 位姿定义一个可复现的 calibration 指标（reliability diagram / ECE / NEES 的稳健版本），并在注入退化下测"报警与置信是否单调对应"。**这是低成本、高辨识度的选题**：不需要新硬件，只需要严谨。
  - 风险提示：如果只是"在我们的 VIO 里加一个 learned covariance head 并在 EuRoC 上做 ATE 表"，就退化成 P7/P9 的伪缝隙。

---

## 5. 来源清单

> 全部为本轮实际检索所得条目（arXiv API / Web 搜索）。`核验` 列：**A** = 本轮取回标题+日期+摘要；**B** = 本轮取回标题+日期（摘要未读）；**C** = 仅凭领域常识，**本轮未核验**（不给可信链接断言）。

### 5.1 综述 / 挑战赛 / 立场性文献

| 文献 | 年 | 链接 | 核验 |
|---|---|---|---|
| Present and Future of SLAM in Extreme Underground Environments（DARPA SubT 实战队伍反思，含 open problems） | 2022 | [arXiv:2208.01787](https://arxiv.org/abs/2208.01787) | B |
| Hilti SLAM Challenge 2023: Benchmarking Single + Multi-session SLAM across Sensor Constellations in Construction | 2024 | [arXiv:2404.09765](https://arxiv.org/abs/2404.09765) | B |
| A Survey on Collaborative SLAM with 3D Gaussian Splatting | 2025 | [arXiv:2510.23988](https://arxiv.org/abs/2510.23988) | B |
| Place Recognition Meet Multiple Modalities: A Comprehensive Review, Current Challenges and Future Directions | 2025 | [arXiv:2505.14068](https://arxiv.org/abs/2505.14068) | B |
| Enabling Visual-Inertial Odometry Robustness and Accuracy in Challenging Environments（MDPI Robotics 14(6):71） | 2025 | <https://www.mdpi.com/2218-6581/14/6/71> | B（Web 搜索命中） |
| A Comprehensive Survey of Visual SLAM Technology: Methods, Challenges（IAES） | 2025 | <https://thesai.org/Downloads/Volume16No10/Paper_40-A_Comprehensive_Survey_of_Visual_SLAM_Technology.pdf> | B（Web 搜索命中） |
| Toward Specialized Learning-based Approaches for Visual Odometry: A Survey（JINT） | 2025 | <https://link.springer.com/article/10.1007/s10846-025-02245-0> | B（Web 搜索命中） |

> 说明：**我没有找到**一篇 2024–2026 年、被广泛引用的"VIO open challenges 权威综述"（arXiv 查询 `ti:survey AND ti:"visual-inertial"` 返回 0 条）。这本身是一个信号：【判断】该领域的"问题清单"目前散落在 benchmark 与挑战赛总结里，而非综述里——所以 §1 的组织方式是"从失败证据反推问题"，而不是"引用综述的列表"。

### 5.2 失败模式 / benchmark / 评测（核心证据）

| 文献 | 年 | 链接 | 核验 |
|---|---|---|---|
| Benchmarking Visual-Inertial Odometry in Subterranean Environments Under Sensor Degradation, Miscalibration, and Dynamic Occlusion | 2026 | [arXiv:2609.18628](https://arxiv.org/abs/2609.18628) | **A** |
| Confidently Lost: Silent Failure and Edge Deployment of Dense Visual SLAM under Photon Starvation | 2026 | [arXiv:2611.30173](https://arxiv.org/abs/2611.30173) | **A** |
| When Your State Estimator Has Lost The Plot: Detecting Estimator Failures Via Spectral Analysis | 2026 | [arXiv:2608.10623](https://arxiv.org/abs/2608.10623) | **A** |
| Does Robust VIO Need More Learning? Geometry-Verified Visual Measurements under Distribution Shift | 2026 | [arXiv:2607.17956](https://arxiv.org/abs/2607.17956) | **A** |
| Not Losing Your Way: Mitigating Visual-Inertial Odometry Drift through On-Demand Visual Feature Creation | 2026 | [arXiv:2611.07687](https://arxiv.org/abs/2611.07687) | B |
| Quantifying Motion Excitation for Metric Scale Observability in Monocular VIO | 2026 | [arXiv:2603.26740](https://arxiv.org/abs/2603.26740) | B |
| Have We Mastered Scale in Deep Monocular Visual SLAM? The ScaleMaster Dataset and Benchmark | 2026 | [arXiv:2602.18174](https://arxiv.org/abs/2602.18174) | B |
| Benchmarking Egocentric Visual-Inertial SLAM at City Scale | 2025 | [arXiv:2509.26639](https://arxiv.org/abs/2509.26639) | B |
| Towards Robust Sensor-Fusion Ground SLAM: A Comprehensive Benchmark and A Resilient Framework | 2025 | [arXiv:2507.08364](https://arxiv.org/abs/2507.08364) | B |
| Event-based SLAM Benchmark for High-Speed Maneuvers | 2026 | [arXiv:2604.24033](https://arxiv.org/abs/2604.24033) | B |
| COSMO-Bench: A Benchmark for Collaborative SLAM Optimization | 2025 | [arXiv:2508.16731](https://arxiv.org/abs/2508.16731) | B |
| RGB-D SLAM on the Edge: Benchmarking and Profiling RTAB-Map and ORB-SLAM3 on the Raspberry Pi 5 | 2026 | [arXiv:2611.16472](https://arxiv.org/abs/2611.16472) | B |
| VIODE: A Simulated Dataset to Address the Challenges of VIO in Dynamic Environments | 2021 | [arXiv:2102.05965](https://arxiv.org/abs/2102.05965) | **A**（摘要） |
| SubT-MRS Dataset: Pushing SLAM Towards All-weather Environments | 2023 | [arXiv:2307.07607](https://arxiv.org/abs/2307.07607) | B |
| Hilti-Trimble-Oxford Dataset: 360 Visual-Inertial Benchmark with Floor Plan Priors | 2026 | [arXiv:2607.06464](https://arxiv.org/abs/2607.06464) | B |
| sqrtVINS-Based 360 VI SLAM Systems: Hilti-Trimble SLAM Challenge 2026 Entry | 2026 | [arXiv:2611.20568](https://arxiv.org/abs/2611.20568) | B |
| SubTGraph: Large-Scale Subterranean Environment Synthesis with Controllable Topological Variability | 2026 | [arXiv:2605.20917](https://arxiv.org/abs/2605.20917) | B |
| Seeing in the Dark: Benchmarking Egocentric 3D Vision with the Oxford Day-and-Night Dataset | 2025 | [arXiv:2506.04242](https://arxiv.org/abs/2506.04242) | B |
| SLABIM: A SLAM-BIM Coupled Dataset in HKUST Main Building | 2025 | [arXiv:2502.16856](https://arxiv.org/abs/2502.16856) | B |
| An RTK-SLAM Dataset for Absolute Accuracy Evaluation in GNSS-Degraded Environments | 2026 | [arXiv:2604.07151](https://arxiv.org/abs/2604.07151) | B |
| Spatiotemporal Calibration and Ground Truth Estimation for High-Precision SLAM Benchmarking in XR | 2025 | [arXiv:2512.07221](https://arxiv.org/abs/2512.07221) | B |
| MoCap2GT: A High-Precision Ground Truth Estimator for SLAM Benchmarking | 2025 | [arXiv:2507.12920](https://arxiv.org/abs/2507.12920) | B |
| Smart Sensing / 多模态平台类：SMapper（多模态采集平台） | 2025 | [arXiv:2509.09509](https://arxiv.org/abs/2509.09509) | B |

### 5.3 不确定性 / 自省 / 标定 / 可观测性

| 文献 | 年 | 链接 | 核验 |
|---|---|---|---|
| SUPER: Sensitivity-based Uncertainty-aware Performance and Risk Assessment in VIO | 2025 | [arXiv:2512.14189](https://arxiv.org/abs/2512.14189) | B |
| MUSE: Multimodal Uncertainty Quantification of State Estimation | 2026 | [arXiv:2605.17421](https://arxiv.org/abs/2605.17421) | B |
| LBDU-VIO: Learned Bias Dynamics and Uncertainty for VIO with Unreliable Vision | 2026 | [arXiv:2609.39125](https://arxiv.org/abs/2609.39125) | B |
| SplatTether: Tightly Coupled VI Localization with 3DGS Maps via Learned Correspondence Uncertainty | 2026 | [arXiv:2611.35452](https://arxiv.org/abs/2611.35452) | B |
| MAC-I²: Learned Metrics-Aware Covariance for Robust VI Fusion in Initialization and Calibration | 2026 | [arXiv:2609.07116](https://arxiv.org/abs/2609.07116) | B |
| FoundationCov: Making Geometric Foundation Models Probabilistic with Predictive Covariances | 2026 | [arXiv:2611.39478](https://arxiv.org/abs/2611.39478) | B |
| Online Self-Calibration for VINS: Models, Analysis and Degeneracy | 2022 | [arXiv:2201.09170](https://arxiv.org/abs/2201.09170) | B |
| Universal Online Temporal Calibration for Optimization-based VINS | 2025 | [arXiv:2501.01788](https://arxiv.org/abs/2501.01788) | B |
| TON-VIO: Online Time Offset Modeling Networks for Robust Temporal Alignment in High Dynamic Motion VIO | 2024 | [arXiv:2403.12504](https://arxiv.org/abs/2403.12504) | B |
| DOGE: Extrinsic Orientation and Gyroscope Bias Estimation for VIO Initialization | 2024 | [arXiv:2412.08135](https://arxiv.org/abs/2412.08135) | B |
| Observability Conditions and Filter Design for Visual Pose Estimation via Dual Quaternions | 2026 | [arXiv:2605.02054](https://arxiv.org/abs/2605.02054) | B |
| A Geometric Observer for VIO using Optical-Flow Constraints | 2026 | [arXiv:2611.20098](https://arxiv.org/abs/2611.20098) | B |
| Distributed and Consistent Multi-Robot Visual-Inertial-Ranging Odometry on Lie Groups | 2026 | [arXiv:2602.19173](https://arxiv.org/abs/2602.19173) | B |
| Observability Analysis and Online Calibration of Visual-Inertial-Wheel Odometry for 4WIS4WID Robots | 2026 | [arXiv:2609.38462](https://arxiv.org/abs/2609.38462) | B |

### 5.4 学习式 / feed-forward VIO（G7）

| 文献 | 年 | 链接 | 核验 |
|---|---|---|---|
| FoundationVIO: Enforcing Metric Scale in Feed-forward VIO | 2026 | [arXiv:2610.14951](https://arxiv.org/abs/2610.14951) | B |
| AnyVIO: Feed-Forward Streaming VIO Across Platforms | 2026 | [arXiv:2611.26625](https://arxiv.org/abs/2611.26625) | B |
| Accord: Universal Online Metric Localization and Dense Mapping from one Camera and an IMU | 2026 | [arXiv:2611.25279](https://arxiv.org/abs/2611.25279) | B |
| ProManO: Beyond Sim(3) for Metric Upgrade of Feed-Forward Geometry with VI Anchors | 2026 | [arXiv:2611.34480](https://arxiv.org/abs/2611.34480) | B |
| OpenVIO: A Versatile Open-Source Visual-Inertial Odometry System | 2026 | [arXiv:2610.41671](https://arxiv.org/abs/2610.41671) | B（注意：该 ID 形态异常，DOI 解析未验证） |
| DAVIO: Dense Monocular-Inertial SLAM with Feed-Forward Initialization and Pose-Conditioned Mapping | 2026 | [arXiv:2609.27702](https://arxiv.org/abs/2609.27702) | B |
| DL-VINS-Factory: A Modular Framework for Learned Visual Front-Ends in VI SLAM | 2026 | [arXiv:2607.01757](https://arxiv.org/abs/2607.01757) | B |

### 5.5 其他系统类（供对照）

| 文献 | 年 | 链接 | 核验 |
|---|---|---|---|
| Ctrl-VIO: Continuous-Time VIO for Rolling Shutter Cameras | 2022 | [arXiv:2208.12008](https://arxiv.org/abs/2208.12008) | B |
| Continuous-Time Spline Visual-Inertial Odometry | 2021 | [arXiv:2109.09035](https://arxiv.org/abs/2109.09035) | B |
| Rolling-Shutter Modelling for Direct Visual-Inertial Odometry | 2019 | [arXiv:1911.01015](https://arxiv.org/abs/1911.01015) | B |
| DM-VIO: Delayed Marginalization Visual-Inertial Odometry | 2022 | [arXiv:2201.04114](https://arxiv.org/abs/2201.04114) | B |
| Multi-Visual-Inertial System: Analysis, Calibration and Estimation（MAVIS） | 2023 | [arXiv:2309.08142](https://arxiv.org/abs/2309.08142) | B |
| BAMF-SLAM: Bundle Adjusted Multi-Fisheye VI SLAM Using Recurrent Field Transforms | 2023 | [arXiv:2306.01173](https://arxiv.org/abs/2306.01173) | B |
| OKVIS2-X: Open Keyframe-based VI SLAM Configurable with Dense Depth or LiDAR, and GNSS | 2025 | [arXiv:2510.04612](https://arxiv.org/abs/2510.04612) | B |
| STAG-VIO: Robust Dynamic Visual-Inertial Odometry | 2024 | [arXiv:2411.19289](https://arxiv.org/abs/2411.19289) | B |
| ESVO2: Direct VIO with Stereo Event Cameras | 2024 | [arXiv:2410.09374](https://arxiv.org/abs/2410.09374) | B |
| GeoFlow-SLAM++: Robust Multi-Camera VI SLAM with Relocalization | 2026 | [arXiv:2606.22051](https://arxiv.org/abs/2606.22051) | B |
| Online Geometric Change Detection via Scene Decomposition | 2026 | [arXiv:2609.17302](https://arxiv.org/abs/2609.17302) | B |
| Mapping Pamir: Multi-Session VI SLAM and 3D Reconstruction of an Underwater Shipwreck | 2026 | [arXiv:2607.10925](https://arxiv.org/abs/2607.10925) | B |
| Portable Active Recovery under Timed and Position-Dependent Visual Outages | 2026 | [arXiv:2611.27121](https://arxiv.org/abs/2611.27121) | B |
| DGV-DLIVO: Degeneracy-Guided Visual Fusion for Direct LiDAR-Inertial-Visual Odometry in Degenerate Tunnels | 2026 | [arXiv:2611.22385](https://arxiv.org/abs/2611.22385) | B |

### 5.6 明确标注"未验证"的条目

- **TUM VI 数据集**（Schubert et al., 2018）：本轮**未能打开**官方页面（检索服务返回受限地址错误），故不提供 URL。数据集存在、常用于 VIO 评测，属公共知识，但链接未核验。
- **EuRoC MAV 数据集**（Burri et al., IJRR 2016）：同上，**未核验** URL。
- **UMA-VI 数据集**（低纹理 + 动态光照的 VI 数据集）：本轮以 `abs:"UMA-VI"` 检索只返回**引用它的**论文（如 2025-12 的 SUPER、2026-03 的 OTPL-VIO、2026-05 的一篇多范式评测），**未能取回其原始论文条目**。因此：数据集名与用途（low-texture + dynamic illumination）可信，**但年份与链接未验证**，本文不引用其 URL。
- **ETH3D SLAM benchmark**、**TartanAir**、**KITTI odometry**：本轮检索服务对这些域名返回受限地址错误，**未核验**，故只作名称提及，不给链接断言。
- **ORB-SLAM3**（Campos et al., IEEE T-RO 2021）：本次未检索其条目，**未核验**。
- 2610.41671（OpenVIO）的 arXiv ID 形态与常规编码不符，虽由 API 返回，**建议使用者自行复核**，不要直接引用。

---

## 附：给做 VIO 的学生的三句话总结（【判断】）

1. **别做"更准"，做"更诚实"。** ATE 榜已饱和（P7）；"我的系统知道自己什么时候错"这件事，2026 年仍然没有标准答案，而它恰好是 G1/G2 的交点——也是最容易用离线注入退化做出结果的地方。
2. **别做物理不可观的东西**（P3、G4 的低激励分支）。可观测性分析是工具，不是贡献；贡献在于"不可观时系统怎么表现"。
3. **选题前先问：我能造出让它失败的那个场景吗？** 能，就是真缝隙；造不出来，或者造出来也没人会在乎，就是伪缝隙。
