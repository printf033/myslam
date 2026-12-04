# 可发表性现实

> 读者设定：**没有机器人平台**，只有一台带 GPU 的工作站；可用公开数据集（EuRoC、TUM-VI、SubT、自采 rosbag）；目标 RA-L / ICRA / IROS，或国内核心 / SCI 期刊。
> 写作日期：2026-12-01。全文区分 **【事实】**（本次实际抓取/检索到的内容，附 URL 与年份）与 **【判断】**（作者推断，未经外部证实）。找不到证据的地方一律写「未验证」，不臆造论文与链接。

**调查方法与工具限制（重要）**：本次搜索引擎后端严重降级（DuckDuckGo 触发机器人挑战、Firecrawl 不可用、provider native 无结果，只剩 Bing 的中文噪声结果），因此改走两条可验证路径：

1. **arXiv 官方 API**（`https://export.arxiv.org/api/query`），按 `submittedDate` 倒序检索，读 `journal_ref` / `comment` 字段判断发表处；
2. **IEEE-RAS 官网 RA-L 页面直取**（浏览器 UA）。

`ieee-ras.org` / `2026.ieee-icra.org` 无 UA 抓取被 Cloudflare 403 拦截；ICRA、IROS 的 reviewer guideline 页在本机解析到受限地址，**未能读取**——凡涉及这类政策细节一律标「未验证」，只给【判断】。

---

## 1. 实验规模期望

### 1.1 硬性政策

**【事实】** RA-L（来源：https://www.ieee-ras.org/publications/ra-l ，访问 2026-12-01，HTTP 200）：

- 正文 **6 页**，最多 **+2 页**付费加页；
- 每篇分配 1 名 Senior Editor + 1 名 Associate Editor + **至少 2 名**独立审稿人；
- 承诺 **6 个月内**给出最终决定（投稿到 early access 平均约 4 个月）；
- 录用后 **270 天内**可在 ICRA / IROS / CASE 等 RAS 旗舰会议报告（journal-to-conference 通道）。

**【未验证】** ICRA / IROS / T-RO / IJRR 的页数限制、审稿表单条目、是否强求开源：官网被 Cloudflare 403 或本机 DNS 受限地址拦截，未取得原文。下文凡涉及这四者的一律是【判断】。

### 1.2 实际期望（【判断】，每条都配一个可核对的真实录用样例）

| 期望维度 | 现实水位 | 锚点（【事实】） |
|---|---|---|
| 数据集数量 | **2-4 个公开数据集是安全区；1 个也能过**，但仅当贡献是数学/理论性质 | RA-L 2025 录用的闭式 VI 初始化，摘要自述 "Extensive experiments on the EuRoC dataset"，只用 EuRoC 一个数据集：https://arxiv.org/abs/2511.18910 |
| 是否必须真机 | **不需要自己的机器人，但需要真实传感器数据**；纯仿真只在"分析 / 理论"类贡献上可行 | IROS 2026 录用的可观性/一致性分析论文，结果主体为仿真：https://arxiv.org/abs/2606.19307 |
| 自采 rosbag 是否必要 | 非必需。公开数据集足以支撑算法类贡献；自采数据只在"新场景 / 新平台 / 新失效模式"时才是卖点 | RA-L 2026 的 AERO-VIS 把"onboard UAV 实测"当卖点（vol.11 no.10）：https://arxiv.org/abs/2605.07885 |
| 是否必须开源 | 无官方硬性要求，但事实上已是默认期待 | 2026 年 SLAM 论文的 comment 里 "code / project page available" 极普遍，如 ICRA 2026 的 https://arxiv.org/abs/2608.15024 带项目页、https://arxiv.org/abs/2610.10564 自述开源 code + dataset |
| baseline 数量 | **3-5 个强 baseline + 一张消融表**是不被质疑的底线；VIO 系统类论文通常要覆盖 VINS-Fusion / ORB-SLAM3 / Basalt / OKVIS2 / VINS-Mono 中至少 3 个 | 【判断】，基于阅读摘要中的对比对象；未做审稿表单核实 |
| 篇幅与实验体量 | 6-8 页里要装下：系统图 + 方法 + 3-4 数据集表格 + 消融 + 耗时表 | 【事实】arXiv 收录版本普遍标注 "8 pages, 5 figures, N tables" |

### 1.3 一句话结论

**【判断】** RA-L 是这个画像最现实的目标：6 页、固定 6 个月周期、不要求自建平台、公开数据集即可；ICRA / IROS 同样可达，但 8 页内要讲完且受 deadline 压迫，"算法巧思 + 标准 benchmark + 诚实消融"是最省力的配方。T-RO / IJRR 需要 15-20 页的系统性与多年积累，**单人学生几乎不可行**（检索到的 OKVIS2-X 条目标注 "IEEE Transactions on Robotics (T-RO) - Special Issue"、4 人团队；其 arXiv 编号我未记录，故不给链接，状态视为【未验证】）。

---

## 2. 小团队成功案例（2024-2026）

检索方式【事实】：arXiv API，`abs:"visual-inertial" AND (abs:"EuRoC" OR abs:"TUM-VI")` 等 4 组查询，按提交日期倒序取前 40 条，读 `journal_ref` / `comment`。**发表处一律以 arXiv 元数据自述为准**，未逐一到 IEEE Xplore 核实。

### 2.1 An Efficient Closed-Form Solution to Full Visual-Inertial State Initialization
- **年份 / 发表处**：2025 / RA-L（comment 自述 "Accepted to RA-L"）
- **链接**：https://arxiv.org/abs/2511.18910
- **团队**：3 人（Samuel Cerezo, Seong Hun Lee, Javier Civera）
- **实验**：仅 EuRoC
- **为什么能过（【判断】）**：**新表示 / 闭式解**。它不造系统，只把"初始化"从迭代优化改成解析解，并给出三个可量化硬收益（误差低 10-20%、初始化窗口短 4x、计算量 5x）。审稿人无法用 "incremental" 打它（公式本身是新的），也无法用实验规模打它——贡献是数学性质，不是 SOTA 排名。
- **可复制性**：高。纸笔 + EuRoC + 一台机器做对比即可。

### 2.2 Observability and Consistency Analysis for Visual-Inertial Navigation with Anchored Feature Parameterizations
- **年份 / 发表处**：2026 / IROS 2026（comment "Accepted to IEEE/RSJ IROS"）
- **链接**：https://arxiv.org/abs/2606.19307
- **团队**：3 人
- **实验**：仿真为主
- **为什么能过（【判断】）**：**新分析（可观性 / 一致性）**。证明"不可观子空间与 landmark 状态无关"这类命题本身就是贡献，再顺带给出两种一致性修正方法。这是"没有机器人也能发 IROS"最干净的路径。

### 2.3 PLED-VINS: A Point-Line Event-Based Visual Inertial SLAM for Dynamic Environments
- **年份 / 发表处**：2026 / IROS 2026
- **链接**：https://arxiv.org/abs/2607.07374
- **团队**：4 人
- **为什么能过（【判断】）**：**新约束 + 交叉选题**。事件相机（时序统计）× 点线特征 × 动态场景；核心机制是 "entropy-recency score map" 给点/线特征算时间可靠性，再用统一的点线 robust BA 融合几何可靠性。在两个热门方向的交叉点，一个可解释的评分机制就够撑起一篇。

### 2.4 MotionGS-SLAM: Event-Modulated Gaussian Splatting for Motion-Blur Robust SLAM
- **年份 / 发表处**：2026 / ICRA 2026（journal_ref: pp. 14608-14615）
- **链接**：https://arxiv.org/abs/2608.15024
- **团队**：3 人
- **为什么能过（【判断】）**：**新表示**。把"去模糊"从病态逆问题改写成渲染管线内的正向模糊建模，用 event 调制的各向异性 Gaussian 核。这种"重新定义问题方向"的叙事 + 3DGS 热点，是 2026 年最容易通过的组合之一——但同时是最拥挤的赛道（见 §4）。

### 2.5 Does Dynamic-Point Filtering Help When Texture Is Scarce? A Controlled Study of ORB-SLAM2 Front-Ends
- **年份 / 发表处**：2026 / **preprint，comment 自述 "submitted to IROS 2026"，录用与否【未验证】**
- **链接**：https://arxiv.org/abs/2610.10564
- **团队**：**1 人**（Zekui Xue）
- **实验**：纯合成渲染（纹理 4 级 × 动态 3 级的因子实验网格），无任何真实机器人
- **为什么值得注意（【判断】）**：这是"**受控实验 + 失败分析 + 合成 benchmark**"的极端样本——把社区默认做法（动态点滤波）放到受控条件下检验，并公开代码与数据。它既是可复制的样板，也是诚实的风险提示：**至今仍是 preprint**，说明这类贡献在会议端的接受度偏窄。

**备用样本**：DL-VINS-Factory（2026，3 人，https://arxiv.org/abs/2607.01757 ）把 ALIKED / RaCo / SuperPoint / XFeat × LK / LightGlue 四种前端接进同一个 Ceres 后端，4 个数据集上得出"学习式前端并非普遍更优"的评测结论；comment 未标注发表处，录用情况【未验证】。

### 2.6 这些案例的共同点（【判断】）

1. **一句话能讲清的机制**：闭式解 / 不可观子空间 / 时间可靠性分数 / 正向模糊建模 / 受控因子实验。
2. **至少一个硬指标**：时间、内存、初始化延迟、误差下界、鲁棒性边界。
3. **在标准 benchmark 上不输**，并把失败模式写出来。极端例子是 SUPER（2025，3 人，https://arxiv.org/abs/2512.14189 ），v2 明确写 "claims no general accuracy improvement"，改以"风险评估 + 动作验证协议"为卖点；但它同样未标注录用——诚实负结果是加分项，不是通行证。

---

## 3. 贡献类型风险表

| 贡献类型 | 通过难度 | 主要风险 | 备注（【判断】） |
|---|---|---|---|
| 新算法（完整 VIO / SLAM 系统） | **很高** | 必须打过 ORB-SLAM3 / VINS-Fusion 这类打磨多年的系统；审稿人默认"你只是少了一个模块" | 不建议作为首篇主线 |
| **新表示（representation）** | 中 | 需证明表示的必要性（否则被问"换回原参数化会怎样"）；消融做不干净即拒 | **性价比最高**；见案例 2.1 / 2.4 |
| 新数据集 | 中 | 需独特性 + 规模 + 标定质量 + 长期可获取；单场景小数据集必拒 | 单卡工作站难做多传感器自采；可做"公开数据的再标注 / 新 GT" |
| 新 benchmark / 评测协议 | 中 | 易被评"工程报告"；必须覆盖 ≥3-5 个既有系统并揭示既有 benchmark 的系统性偏差 | 工作站友好；案例 2.5 的路线 |
| 新失败分析 | 学术价值高、**接受率低** | 会议偏好正结果；易被评"无方法贡献" | 更适合期刊（T-RO / IJRR）或 workshop，再扩展 |
| 系统集成与工程优化 | 中低 | "只是移植到 Jetson"的质疑；必须给可量化加速且不掉精度 | 可发 RA-L / 短文（检索到 Jetson-ORB-SLAM3 类工作，2026-08，3 人；编号未记录） |
| 复现与消融 | 低（单独成文时） | 新颖性不足 | 应作为其他贡献的第二节 |

---

## 4. 方向饱和度判断（2026-12）

**测量方法【事实】**：对每组查询用 arXiv API 按 `submittedDate` 倒序取前 40 条，看这 40 条覆盖多长时间。**同等地取 40 条，覆盖时间越短 = 该方向投稿越密集 = 越饱和。**

| 方向 | 前 40 条覆盖的跨度（arXiv，2026-12-01 测量） | 饱和度（【判断】） |
|---|---|---|
| 3DGS / 神经隐式 SLAM | 40 条，2026-07 → 2026-11（约 5 个月） | **极高** |
| 动态场景 SLAM | 40 条，2026-03 → 2026-11（约 9 个月） | 高 |
| VIO 总体（VI × EuRoC/TUM-VI） | 40 条，2022-05 → 2026-11（约 55 个月） | 高（但真问题仍开） |
| 事件相机 VIO | 21 条，2017-02 → 2026-07（约 114 个月） | **中低（未饱和）** |

> 注 1：表内"40 条"是 `max_results` 上限；若某查询在整个 arXiv 上匹配不足 40 条，则该行显示实际条数。
>
> 注 2（关键读数）：同为 40 条结果，3DGS/神经隐式 SLAM 只用了 **5 个月**，而 VIO+EuRoC/TUM-VI 用了 **55 个月**——投稿密度差约 **11 倍**。这是本文对"VIO 是否还有位置"最直接的一条量化证据：**拥挤的是 3DGS 分支，不是 VIO 本身**。
>
> 注 3（口径限制）：`abs:"visual-inertial" AND abs:"EuRoC"` 是严格口径（摘要须同时出现两组词），会漏掉大量只写 "VIO" 的论文，故该行跨度不能与 3DGS 行完全等价比较，只能作为方向性证据。

逐项理由：

- **3DGS / 神经隐式 SLAM：极高饱和**。【事实】仅 `abs:"SLAM" AND abs:"Gaussian splatting"` 的前 40 条就全部落在 2026 年下半年，且已细分到 endoscopic、underwater、panoramic、multi-agent、event、HDR、orchard、elevator 等场景。【判断】新人再"换场景 + 换传感器"只会被评 incremental；要进必须有"实时 / 内存 / 尺度漂移"级别的硬突破。
- **学习式 IMU 预积分：中高**。【判断】预积分本质是流形上的积分，表示层面可挖空间小；可做的是 IMU-only 预训练、跨设备（不同 IMU 噪声参数）泛化、与不确定性耦合。纯预积分改写在 2026 年很难单独成文。
- **事件相机 VIO：中低（未饱和）**。【事实】该检索式在整个 arXiv 上只匹配到 **21 条**（2017-02 至 2026-07 累计），社区很小。与此同时，2026 年仍有 RA-L（https://arxiv.org/abs/2605.07885 ，vol.11 no.10）、IROS 2026（https://arxiv.org/abs/2607.07374 ）、ICRA 2026（Edged USLAM，arXiv 2026-03，编号未记录）录用。【判断】硬件门槛可用公开事件数据集 + 事件仿真绕过，是这个画像里最好的"无机器人 VIO"缝隙之一；门槛在事件数据处理的工程细节。
- **动态场景 SLAM：高**（feature-based 层面已饱和）。【判断】活路在交叉（动态 × 事件 / 4DGS / 基础模型语义先验）；风险是审稿人要求动态 mask 与 GT，评测成本高。
- **在线标定：中**。【事实】continuous-time + 事件/多传感器的时空标定仍有新文（eKalibr-Inertial，2025-09，检索到但编号未记录）。【判断】经典 IMU-相机外参在线标定已饱和；"多传感器 + 事件 + 连续时间"的组合还有位置。
- **退化检测：中低**。【判断】做的人相对少，但极易被质疑"阈值调参 / 只在自家序列有效"；需要严格统计协议才立得住。
- **VIO 不确定性建模：中，且在升温**。【事实】2026 年集中出现一批：LBDU-VIO（arXiv 2026-09）、MAC-I²（2026-09）、Statistical Uncertainty Learning（2026-10）、SCOUT-SLAM（2026-09）、SUPER（https://arxiv.org/abs/2512.14189 ）。【判断】这是"理论味足 + 只需公开数据集 + 单卡可做"的最佳选题区，但窗口正在关闭；建议与"风险 / 安全决策"（而非纯协方差估计）绑定。
- **SLAM + 视觉基础模型：高，且被算力垄断**。【事实】2026 年 feed-forward / VGGT 系工作密集（VIDAR、VGGT-GS SLAM、HyVGGT-VO 等）。【判断】单卡学生做不过大团队；只适合做几何一致性校验、蒸馏、失败边界分析这类窄口。

---

## 5. 常见拒稿理由（【判断】，按我在 2024-2026 摘要与 comment 中反复看到的模式重排）

1. **Incremental**：与 ORB-SLAM3 / VINS-Fusion 的差别只在一个模块（换前端描述子、换鲁棒核）。
2. **实验规模不足**：1-2 个序列、单次运行、无中位数 / 方差（EuRoC 只报 MH_01~03 是典型）。
3. **baseline 过旧或缺失**：只比 VINS-Mono 而不比 VINS-Fusion / ORB-SLAM3 / Basalt。
4. **增益定位错误**：只在低纹理 / 暗光等特例有效，主 benchmark 无差异 → "no clear benefit"。
5. **cherry-picking**：不报告失败序列，没有"何时会挂"的讨论。
6. **实时性未证明**：宣称 real-time 却不给硬件型号、每帧耗时、线程与内存。
7. **假设未验证**：小旋转近似、常速度假设、平面假设——不给出适用边界（初始化类论文高发）。
8. **数据泄漏 / 训练测试不分离**（learning VIO 高发）：在测试序列上调超参。
9. **可复现性**：无代码、无配置、无随机种子；2026 年这条越来越致命。
10. **贡献陈述失配**：摘要里的 "novel" 无法对应到具体公式或实验。

---

## 6. 来源清单

### 6.1 直接抓取 / 官方接口（【事实】）

| # | URL | 年份 | 用途 |
|---|---|---|---|
| 1 | https://www.ieee-ras.org/publications/ra-l | 访问 2026-12-01 | RA-L 6 页 + 2 页加页、6 个月终审、≥2 审稿人、270 天 journal-to-conference |
| 2 | https://export.arxiv.org/api/query | 检索 2026-12-01 | 下文 4 组检索式；读 `journal_ref` / `comment` / 作者数 |
| 3 | https://arxiv.org/abs/2511.18910 | 2025 | 闭式 VI 初始化，RA-L（自述），3 人，仅 EuRoC |
| 4 | https://arxiv.org/abs/2606.19307 | 2026 | anchored feature 可观性/一致性，IROS 2026（自述），3 人，仿真为主 |
| 5 | https://arxiv.org/abs/2607.07374 | 2026 | PLED-VINS，IROS 2026（自述），4 人 |
| 6 | https://arxiv.org/abs/2608.15024 | 2026 | MotionGS-SLAM，ICRA 2026（pp.14608-14615），3 人 |
| 7 | https://arxiv.org/abs/2610.10564 | 2026 | 单作者受控实验，IROS 2026 投稿中（录用未验证） |
| 8 | https://arxiv.org/abs/2605.07885 | 2026 | AERO-VIS，RA-L vol.11 no.10 |
| 9 | https://arxiv.org/abs/2607.01757 | 2026 | DL-VINS-Factory，学习式前端评测，发表处未标注 |
| 10 | https://arxiv.org/abs/2512.14189 | 2025 | SUPER，VIO 不确定性/风险评估，发表处未标注 |
| 11 | https://arxiv.org/abs/2409.13106 | 2024 | UL-VIO，ECCV 2024 |

### 6.2 可复现的检索式（arXiv API，`sortBy=submittedDate&sortOrder=descending`）

- `abs:"visual-inertial" AND (abs:"EuRoC" OR abs:"TUM-VI")` → 40 条，2022-05 → 2026-11（约 55 个月）
- `abs:"SLAM" AND abs:"Gaussian splatting"` → 40 条，2026-07 → 2026-11（约 5 个月）
- `abs:"dynamic" AND abs:"SLAM" AND abs:"visual"` → 40 条，2026-03 → 2026-11（约 9 个月）
- `abs:"event camera" AND (abs:"visual-inertial" OR abs:"odometry")` → 21 条，2017-02 → 2026-07（约 114 个月）

### 6.3 未验证清单（明确标注，勿引用为事实）

- **ICRA / IROS / T-RO / IJRR 的页数限制、审稿表单条目、开源政策**：官网抓取被 Cloudflare 403 或本机 DNS 受限地址拦截，未取得原文；§1 与 §5 涉及部分均为【判断】。
- **各论文在 IEEE Xplore 的最终发表状态**：仅依据 arXiv `journal_ref` / `comment` 自述，未逐一核实。
- **各论文作者单位**：未核实；"小团队"以作者人数（≤4）作为代理指标，这可能误判（例如大实验室的小署名团队）。
- **OKVIS2-X 的 arXiv 编号、Edged USLAM 编号、eKalibr-Inertial 编号、Jetson-ORB-SLAM3 编号**：检索时见过标题与年份，但编号未记录，故不给链接。
- **搜索引擎侧证据**：本次 Bing 回退结果质量极低（返回"类风湿关节炎"等无关结果），未采用任何搜索结果作为依据。
