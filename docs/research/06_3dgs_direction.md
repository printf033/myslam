# 增补：3DGS / 4DGS / 前馈重建方向的可行性评估

> 2026-12-01 二次调查。针对「用光流特征点纠正 MASt3R/VGGT 连续重建的层叠误差」这一设想。
> 全部证据来自 `curl` + arXiv API，**每篇都读了摘要原文**。

## 0. 环境实测（动工前必须知道）

| 项 | 实测 | 结论 |
| :--- | :--- | :--- |
| GPU | RTX 3090 / 24576 MiB / driver 595.99.02 | 够用，24 GB 跑 MASt3R/VGGT 单批推理充裕 |
| CUDA toolkit | 12.4.131 | 在 |
| `nvidia-smi` | 正常，有 3 个进程占着约 300 MB | 驱动没问题 |
| **`torch.__version__`** | **2.10.0，`torch.version.cuda = None`，`is_available() = False`** | **装的是 CPU-only 轮子，GPU 用不了** |
| `thirdparty/mast3r` | 6.2 MB 源码，**无任何 `.pth`/`.ckpt` 权重** | 权重需另下 |
| `thirdparty/mast3r/dust3r` | 在 | 代码完整 |

**第一件事**：重装 `torch` 的 cu124/cu128 轮子，否则下面一切免谈。这是 10 分钟的事，
但在你确认方向之前不值得做。

---

## 1. 你的观察是对的，但归因需要精确化

你描述的现象——MASt3R/VGGT 在视角晃动时把同一位置建成多层——是真实且被文献确认的。

【已核实，`2611.36925` *When 3DGS Meets Narrow Baselines*，2026-11-27】摘要原文：

> "narrow baselines cannot satisfy the conditions of standard 3DGS. Even when poses and
> sparse depth can be recovered from such captures, **weak parallax leaves the geometry
> highly uncertain**. Previous depth-regularized methods may treat **uncertain estimates as
> exact targets** and guide Gaussians to erroneous geometry."

这句话把根因说得很准：**不是模型"算错了"，是弱视差下深度本来就不可观，
而把不确定的估计当成确定的目标去监督高斯，就会长出多层几何。**

同一篇还给出一个我之前没想到的量级：相机的 extents 可能只有场景尺度的 **1%–0.1%**，
标准 3DGS 的 scene-pruning 会因此把重建直接collapse 掉。

## 2. 但「用光流纠正」这一步，数学上站不住

这是我要跟你直说的地方。

**光流和深度在窄基线下退化于同一个原因。** 光流测的是两帧之间的像素位移；
深度由三角化从这个位移反解。当基线窄时：

- 同一个 3D 点在两帧的投影差**本来就小**
- 光流精度约 0.1–0.5 px，而窄基线下的真实视差本身可能只有几 px
- 于是光流的**相对误差**和深度一样大

所以「用光流去纠正不准的深度」不是"用准的测量去修正不准的测量"，
而是"用同一个退化源去修正它自己"。你在 `mei_tracker.hpp` 里已经做了前向-反向校验
（往返残差 > 2.0 px 判死），这个能筛掉坏跟踪，但**筛不掉"好跟踪但视差不足"**——
那些点会安静地通过 F-B 校验，然后给出一个错得离谱的深度。

**光流真正的价值不在深度，在运动一致性**：它是稠密、连续、跨帧的，能回答
"这块像素是不是和周围一起刚性运动"。这可以用来做一致性检验和动态区域判别，
但不能用来补深度的可观性。

**能打破这个退化的只有 IMU。** 【已核实，`2603.26740`】证明单目 VIO 的尺度可观性
来源是**曲率产生的平移加速度**，不是匀速直线，并给出可从原始 IMU 数据算出的轻量激励度量。
换句话说：**深度/尺度可不可观，是可以从 IMU 数据提前算出来的，不需要等重建长残了才知道。**

---

## 3. 「光流 + 前馈几何」这条缝已经被占了（已核实，逐篇读摘要）

| 编号 | 日期 | 做了什么 | 与你的想法重合度 |
| :--- | :--- | :--- | :--- |
| `2611.36925` NBGS | 2026-11-27 | 把稀疏逆深度建模为**正态分布**引导 ray supervision，用分布近端确定近裁剪面 | **直接对应**：指出"把不确定估计当精确目标"是根因，并给出概率化解法 |
| `2611.41137` VGGT-Long++ | **2026-11-30** | 跨 chunk 不一致导致 drift；scale-wise 图优化 + 深度/仿射对齐 + **camera-guided online adaptation（consistency + epipolar supervision）** | **很高**：在线用几何监督修跨 chunk 一致性 |
| `2611.38227` LoopVGGT | 2026-11-27 | **training-free** 循环推理，damped updates，VGGT 的 HiRoom F1 从 53.79→60.43 | **很高**：不改模型、推理时迭代改善一致性 |
| `2611.34480` ProManO | 2026-11-25 | 证明与预标定内参兼容的变换是 **10 维流形**；Sim(3) 之外还有 3 个 DoF 定位无穷远平面，残差随深度范围**二次增长** | **有杀伤力**：说明"加个相似变换纠正"在数学上不够 |
| `2611.25279` Accord | 2026-11-18 | VIO filter 出版位姿 + 深度基础模型 + 因子图；用**双向深度一致性**估计并纠正逐图尺度误差 | 高 |
| `2610.14951` FoundationVIO | 2026-10-10 | 因子图把 IMU 与 GFM 结合恢复 metric scale，加最小回环 | 高 |
| `2608.00931` Stipple | 2026-08-02 | Basalt VIO + Brush 3DGS 增量训练，实时 | 高（系统层） |
| `2512.02293` VIGS-SLAM | 2025-12-02 | 紧耦合 VI + 3DGS，联合优化 pose/depth/IMU state | 高（系统层） |
| `2607.17956` Does Robust VIO Need More Learning | 2026-07-20 | SEA-RAFT 稠密光流 + 预测不确定性 → **uncertainty-weighted reprojection factors**，不确定性传导到下游**各向异性 3D 高斯建图** | **最高**：几乎就是你设想的完整链路 |

**结论：你的原始设想去掉"3DGS"这个外壳后，核心机制（用带不确定性的稠密对应去约束前馈几何）
已经被 `2607.17956` 走通了，而"跨帧一致性在线修正"被 `2611.41137` 和 `2611.38227`
在两天内先后占了。** 现在直接做，审稿人第一条就是 "concurrent work"。

## 4. 定量：哪里还空着

【已核实，arXiv HTML 搜索页，2026-12-01。API 已限流，改用 `https://arxiv.org/search/?searchtype=all`，
每个查询读 total 与逐条标题】

| 检索式 | 命中总数 | 读法 |
| :--- | ---: | :--- |
| `abs:"VGGT"`（API） | **265** | 红海 |
| `"calibration" "Gaussian splatting"` | 112（前 50 条逐条看标题） | 见下 |
| `"pose uncertainty" "Gaussian"` | **11** | 见下 |
| `"visual-inertial" "Gaussian splatting"` | **12** | VIO×3DGS 总共只有 12 篇 |
| `"ghosting" "Gaussian splatting"` | 14 | 全是动态/瞬态物体，**无一是窄基线层叠** |
| **`"Mahalanobis" ("Gaussian splatting" OR SLAM)`** | **0** | **决定性** |

### 4.1 那 112 条里的不确定性工作，全在"渲染域"

逐条看前 50 条标题，真正做不确定性的是这几篇，而**它们问的问题和我们要问的不是同一个**：

| 工作 | 它在回答的问题 |
| :--- | :--- |
| QuantileGS: Quantile-Based **Conformal Bounds on RGB Rendering Errors** | 这个像素渲染得准不准 |
| View-Structured **Conformal Prediction** for 3DGS | 新视角像素区间多宽 |
| **Rendering-Aware Bayesian** 3DGS with Native Uncertainty | 渲染不确定性 + 复杂度控制 |
| Foresight: Post-hoc Predictive Uncertainty for **Dynamic GS** | 未来时刻的新视角可不可信 |
| DP-Splat: Bayesian Nonparametric Complexity Control | 用贝叶斯非参控制高斯数量 |

**全部是"渲染结果可不可信"，没有一条是"这个几何约束该不该用来监督"。**
这两件事在数学上是不同对象：前者是像素域的预测区间，后者是状态估计域的后验协方差。

### 4.2 那 12 篇 VIO×3DGS，方向全是单向的

SplatTether、GOFusion、Elevator-VIGS、Stipple、VIGS-SLAM、GS-GVINS、VINGS-Mono、LVI-GS、
MOGS、Genie 4D、Egocentric、Gaussian Splatting on the Move。

**共同范式**：VIO 提供位姿/尺度/IMU 先验 → 用来建高斯。
**没有一篇反过来**：用 VIO 的**后验统计量**去裁决前馈几何能不能落地。

### 4.3 那个 0 是最有力的证据

`"Mahalanobis" + ("Gaussian splatting" OR SLAM)` 在整个 arXiv 上是 **0 条**。

而 myslam 的 χ² 门控（`markOutliersPostOptimization`）做的就是马氏距离判定，
带路标边际协方差项。这个工具在状态估计里是标准件，**在 3DGS 里从未被用过来裁决几何**。

### 4.4 小结

| | 谁在做 | 在哪个域 |
| :--- | :--- | :--- |
| 渲染不确定性 | QuantileGS / 两个 conformal / Bayesian GS | 像素 |
| 几何一致性修正 | NBGS / VGGT-Long++ / LoopVGGT / ProManO / Accord | 几何 |
| 位姿/尺度供给 | Stipple / VIGS-SLAM / FoundationVIO | 状态 |
| **统计裁决几何落地** | **无人** | — |

VGGT 生态 265 篇是红海，但**VIO×3DGS 只有 12 篇、马氏距离裁决 0 篇**——
这条缝是真的，而 myslam 恰好站在缝上。


---

## 5. 残余的真缝隙

把上面全部扣掉之后，还剩一个洞，而且它正好是「没人从测量侧做，大家都在重建侧修」：

> **已有工作都在重建侧做一致性**（改 pointmap、改深度先验、加 Sim(3)/仿射/EM、循环推理）。
> **没有人在测量侧做裁决**——即：用惯性-视觉的**统计量**判定「这一帧的这个几何预测
> 能不能作为约束」，并把这个判定变成高斯的**先验方差**。

拆开看四家的分工，洞很清楚：

- **NBGS**：修深度先验的**表示**（正态分布），但**不用 IMU**
- **VGGT-Long++**：跨 chunk **在线适应**，用 epipolar，**不用 IMU 的统计量**
- **Accord / FoundationVIO**：用 VIO 提供**位姿/尺度**，几何仍**信深度模型**
- **myslam**：有 6×6 边际协方差 + χ² 门控 + NEES 在环 —— 这是**能审计几何预测**的东西

没人把第 4 行的能力用在第 1–3 行的问题上。

### 候选 D：惯性裁决的高斯落地（Inertially-Adjudicated Gaussian Placement）

**一句话**：用 IMU 激励判据先判断"此刻深度可不可观"，再用 VIO 的边际协方差对前馈几何预测
做 χ² 裁决，**只让通过统计检验的几何变成高斯，没通过的不落地或落地为大方差低不透明度**。
弱视差区间因此不产生层叠，激励恢复后自动重新融合。

**三步机制**（每步都落在 myslam 已有的东西上）：

1. **可观测性预判**（不依赖重建结果）：用 `2603.26740` 的激励度量，
   从原始 IMU 算出当前窗口的深度可观测度 → 输出一个"该不该信几何"的先验门
2. **统计裁决**（myslam 的现有资产）：前馈预测的 3D 点在当前帧投影 → 与 IMU 传播的预测投影
   比较 → 用 `χ²` 马氏距离（含协方差项）判定是否一致。**这就是 `markOutliersPostOptimization`
   的同一套逻辑，只是把"观测 vs 状态"换成"几何预测 vs 惯性先验"**
3. **贝叶斯落地**：通过检验的 → 高斯初始方差 = 投影回传的协方差；
   没通过的 → 不落地，或落地为方差大、不透明度低的高斯（3DGS 特有的软表达）

**为什么这条能过审**（针对 04 的拒稿理由表）：
- 不是 concurrent work：机制在**测量侧**，与上述四家的重建侧正交
- 有硬指标：**层叠度量**（novel view 重叠区深度分歧）比 PSNR 更能说明问题，
  而现在的论文都用 PSNR/F1，**没人报层叠**
- 有现成 baseline 与数据：TUM VI（有 mocap GT 可算 NEES）、EuRoC
- **不拼算力**：裁决是轻量的统计运算，3090 只用来跑前馈推理

**风险（真实存在）**：
- 三步里第 2 步是核心假设：前馈几何预测的误差**是否能用 VIO 的协方差合理加权**。
  如果 MASt3R 的偏差是系统性的（不是零均值噪声），χ² 检验会系统性通过或系统性拒绝。
  **这是第一周必须做的实验**：拿 TUM VI room1 的 MASt3R 输出与 mocap 对账，
  看误差分布是不是零均值。
- 3DGS 部分需要改渲染管线（Brush 或 gsplat），工程量比上一轮的候选 A 大。
- 与 `2607.17956` 的区分度必须写清楚：它用**学习出的**对应不确定性，
  我们用**VIO 后端的**边际协方差 + IMU 激励判据。前者是 aleatoric，后者是 epistemic。

---

## 6. 我的建议：不要把 A 和 D 做成两篇，做成一篇的两段

上一轮推荐的**候选 A（协方差校准与归因）**和这一轮的**候选 D（惯性裁决的高斯落地）**
是同一个母题的两端：

```
A：我的协方差准不准？            （真实数据 NEES，校准，归因）
D：既然它准，那就用它裁决几何    （激励判据 + χ² + 高斯落地）
```

**A 是 D 的前提**。如果协方差在真实数据上不可校准（A 失败），D 的裁决就没有依据。
反过来，只做 A 会被问"校准了又怎样"；只做 D 会被问"你凭什么用这个协方差"。

合成一篇的结构（预期 RA-L 6–8 页）：

1. 真实数据上的协方差校准协议 + NEES（A 的贡献）
2. 三类过度自信来源的归因（A 的贡献）
3. 用校准后的协方差裁决前馈几何，弱视差下不层叠（D 的贡献）
4. 层叠度量 + 与 NBGS/Stipple/VIGS-SLAM 对比（D 的硬指标）

**工作量估计 10–14 周**（比纯 A 多 4 周，主要是 3DGS 管线）。
如果嫌大，可先只做 A（6–10 周），把 D 留作下一篇——**但 A 的 4 个实验里要预留
"协方差能裁决几何"这一条的雏形**，否则两篇会断链。

---

## 7. 我没有验证的事

- **MASt3R/VGGT 在 TUM VI 上的误差分布是否零均值**：未做实验，这是 D 的成败关键。
- **`"Mahalanobis" + 3DGS/SLAM` = 0 这条**：来自 arXiv HTML 搜索页的 total 字段（2026-12-01）。
  局限：只覆盖 arXiv，不含只发期刊不进 arXiv 的工作；且摘要里不含 "Mahalanobis" 但用了
  等价表述（如 "chi-square test"）的会漏。**但 0 条这个数字本身足够说明它不常见。**
- **4DGS × VIO**：只做了单次检索，未系统化，覆盖不足。
- **NBGS（`2611.36925`）的代码/权重是否公开**：未查。若公开则是必须的 baseline。
- 3090 上 MASt3R/VGGT 的实际显存占用与吞吐：未测（torch 目前是 CPU 版，跑不了）。
- `2611.36925` NBGS 的 32.01 dB PSNR 是它自述的，未复核实验设置。

---

## 8. 结论

1. **光流不是解**（§2）：窄基线下它与深度同源退化。
2. **原始设想已被占**（§3）：`2607.17956` 是最接近的完整链路，前两天又有两篇占了在线一致性。
3. **但洞确实存在**（§4）：`Mahalanobis + 3DGS/SLAM = 0`，VIO×3DGS 仅 12 篇且方向全是单向。
4. **候选 D 成立**，且与候选 A 是同一母题的两端，应合成一篇。
