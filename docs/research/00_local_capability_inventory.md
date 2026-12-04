# myslam 本地能力盘点（论文选题用）

本文件只描述**仓库里实际存在的代码能力**，不含外部前沿信息。用作后续"外部前沿 ×
本地能力"匹配的基准。行号会随重构漂移，以函数名/类名为准。

## 1. 结构性资产（别人不容易复制的部分）

### 1.1 端到端的不确定性链路

不是"算了协方差但只打印"，而是四段串联：

1. **产出**：`IncrementalFixedLagSmoother::marginalCovariance` → `StepResult::poseCovariance`
   与 `KeyframeState::poseCovariance`，6×6 切线序（前 3 旋转、后 3 平移），
   `publishCovariance` 可关。拿不到时是 `std::nullopt`，不伪装成零矩阵。
   （`src/adapters/gtsam/fixed_lag_estimator.hpp`，`queryPoseCovariance`）
2. **验证**：`VioBenchmark` 用位姿协方差平移块算 NEES，理论期望 3，仿真实测 1.23。
   （`src/app/benchmark.hpp`）
3. **消费于门控**：χ² 门控用马氏距离 `rᵀ(HPHᵀ + H_lP_lH_lᵀ + σ²I)⁻¹r`，带路标边际
   协方差项，分开处理 NEW 与已跟踪观测，并有"低残差短路"避免每次取贝叶斯树回代。
   （`markOutliersPostOptimization`）
4. **消费于诊断**：`HealthMonitor` 用偏置范数、速度、活跃特征数 + 分类滞回计数。

**这一点在开源 VIO 里不常见**：VINS-Mono/Fusion 用固定像素阈值判外点且不出口协方差；
ORB-SLAM3 无协方差出口。多数系统的"不确定性"停留在 IMU 预积分噪声传播，没有
"后端边际协方差 → 在线判定 → 可被 NEES 检验"的闭环。

### 1.2 恢复语义是数据，不是分支

`RecoveryAction{NONE, RESET_ESTIMATOR, RESET_PIPELINE, RELOCALIZE}` 由**估计器**在
`StepResult` 里声明，编排层只执行（`VioPipeline::gateRecovery` 还会按健康状态再裁决一次，
例如"视觉退化不触发坐标系重建"）。坐标系连续性、关键帧号连续性、`imuWindow_` 保留与否
都有明确规定与文档（`docs/architecture/flow.md` · 恢复与重建）。

意义：**降级/恢复策略是可替换、可 A/B、可度量的对象**，而不是散落在 `if` 里的硬编码。

### 1.3 可复现的双路径实验台

- 仿真路径：解析轨迹 + 100×5 环形路标布局 + 真值 + RMSE/NEES，可作为 `myslam_sim_gate`
  测试门禁。
- 回放路径：TUM VI（equidistant 鱼眼、真实 200 Hz IMU）、SubT Handheld1、rosbag2 共用
  同一条编排，`ReplayRunner` 只统计。
- 评估：ATE（SE3 对齐）、RPE（固定段长，含旋转分量）、按弧长分段（`splitByArcLength`）、
  Markdown/LaTeX 行输出（`toMarkdownRow` / `toLatexRow`）便于拼表。

### 1.4 估计器的可替换性

`IEstimator` + 工厂注册表，已有 GTSAM 固定滞后与纯 IMU 航位推算两套并列实现，
同一条流水线可以 A/B。这使"后端策略对比"成为配置项而不是分支合并难题。

### 1.5 分层由机器强制

`scripts/check_layers.py` 的 `LAYER_RULES` + CMake 分层目标，跨层 include 直接测试失败。
新算法可以放在自己的层里而不污染 `domain`。

## 2. 已知缺口（README「限制」自述 + 代码核查）

| 缺口 | 现状 | 论文含义 |
| :--- | :--- | :--- |
| 位置识别 | `IPlaceRecognizer` 只有契约，无参考实现 | 跨会话/多地图方向必须先补 |
| 地图持久化 | 位姿图在内存，进程结束即丢 | 长期建图/地图维护方向的门槛 |
| 跨地图连边 | 回环检测器按 map 过滤候选，不给两坐标系连边 | 漂移被抑制而非消除 |
| 时间偏移估计 | `vio.timeOffsetSeconds` 是常量 | 在线时标定是现成缺口 |
| 动态初始化 | 只做线性解，高速运动下尺度/重力近退化（实测 0.045 vs 真值 1.6 m/s） | 尺度可观测性分析的现成素材 |
| 逆深度噪声 | `inverseDepthAngularSigma` 是仿真标定值 0.09 | 跨平台需重标 |
| 多相机/深度融合 | 契约有预留字段，未实现 | 多传感器一致性方向 |
| 窗口管理 | 固定 `slidingWindowLag=1.6s` + `maxSlidingWindowSize=8` | 自适应窗口是空白 |
| 门控阈值 | 全部为手工常量（`chi2Multiplier=5.0` 等） | 统计化/自适应门控是空白 |
| 关键帧判据 | 固定像素视差 + 共视率 + 时间保底 | 信息量驱动判据是空白 |
| 仿真器外观 | 纯几何点特征，无纹理/光照/动态物体 | 视觉层面的受控退化实验需外部数据 |

## 3. 资源约束（推断，需用户确认）

- 单机 + GPU 工作站，无自研机器人平台（README 中数据均来自公开数据集与 rosbag）。
- 已有 `myrosbag2_2026_07_25` 一类自采数据（`scripts/run_rosbag.sh` 默认包）。
- C++26 + GTSAM + OpenCV（submodule），编译成本较高。

## 4. 结论式判断（本地视角，待外部调查校正）

项目的比较优势**不在**"把 ATE 再压低 10%"，而在于：

1. 不确定性是**可检验**的（NEES 在环），这是绝大多数开源 VIO 不具备的；
2. 失败/降级是**契约化的一等公民**，可以被替换、消融、度量；
3. 实验台**可复现**（仿真有真值、真实数据有门禁、评估有标准输出格式）。

因此最匹配的论文形态是 **systems / methodology**，贡献点在"可靠性语义与统计保证"，
而不是"新因子刷精度"。这一判断需要外部调查（尤其 04_publishability.md 与
03_open_problems.md）来确认是否成立。
