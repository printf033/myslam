# 开源与工业界前沿

> 调查日期：2026-12-01。方法：GitHub Releases/Commits Atom feed 与 GitHub REST API 直接读取仓库元数据、官方文档页抓取、arXiv API 检索论文元数据（标题/日期/摘要）。
> 标注约定：**【事实】** = 本次抓取到的一手数据；**【共识】** = 领域内广泛写入教科书/原论文、本次未逐条复核的背景知识；**【推断】** = 我的判断，非资料原文。
> 未取得一手资料的条目一律写「未验证」，不填版本号、日期或链接。

## 1. 项目逐一画像（表格）

| 项目（仓库） | 后端范式 | 前端 | 多地图 / 多会话 | 鲁棒性与失败恢复 | 边缘端实时性 | 活跃度（GitHub API 读取，2026-12-01） |
|---|---|---|---|---|---|---|
| **VINS-Mono** `HKUST-Aerial-Robotics/VINS-Mono` | 滑动窗口 + 边缘化（因子图，Ceres）【共识】 | 单目 Shi-Tomasi 角点 + KLT 光流，紧耦合 IMU 预积分【共识】 | 无（单会话）；仅重定位【共识】 | 有 IMU 初始化（视觉-SfM + 对齐）、失败后重初始化；无地图持久化【共识】 | CPU 实时，单线程前端 + 优化线程【共识】 | 6091★，最后 push 2024-08-14，**无 release**，293 open issues【事实】 |
| **VINS-Fusion** `HKUST-Aerial-Robotics/VINS-Fusion` | 同上 + 多传感器（双目/双目+IMU/GPS）【共识】 | 稀疏角点光流；支持双目、GPS 融合【共识】 | 无【共识】 | 支持 GPS 融合以抑制漂移；回环依赖外部（位姿图从 VINS-Mono 系继承）【共识】 | CPU 实时【共识】 | 4803★，最后 push **2024-05-23**，**无 release**，214 open issues【事实】 |
| **ORB-SLAM3** `UZ-SLAMLab/ORB_SLAM3` | 双后端：局部 BA（滑动窗口）+ 全局 BA / 位姿图（g2o）【共识】 | ORB 特征 + DBoW2 词袋；单目/双目/RGB-D ± IMU【共识】 | **Atlas 多地图**：跟踪失败后新建 sub-map，回环时 map merging【共识】 | 公认最强的「失败恢复」开源实现：Atlas + 多地图重定位【共识】 | CPU 实时，但初始化与重定位开销大【共识】 | 9282★，最后 push **2024-07-24**，最后 release **v1.0-release 2021-12-22**，575 open issues【事实】 |
| **Basalt** `VladyslavUsenko/basalt` | 滑动窗口因子图（自研非线性优化）+ 视觉惯性联合【共识】 | **直接法**（patch 光度误差）稀疏双目/单目，含 VIO 与 mapping 分离模式【共识】 | 无多会话；含 `basalt_mapping`（离线建图/标定）【共识】 | 依赖良好标定与光度一致性；无重定位/回环工程化【推断】 | 主打 CPU 实时、低延迟，有 ARM 侧使用报告【共识】 | 1045★，最后 push **2026-03-22**，0 open issues，tag `0.1.7`（最新 release 页无条目，仅 tag）【事实】 |
| **OpenVINS** `rpng/open_vins` | **MSCKF 滤波**（EKF，滑动窗口状态 + 特征 clone）【共识】 | 稀疏特征（FAST/ORB 可配）+ 零速/静态初始化；`ov_plane`、`ov_eval` 等模块化包【共识】 | 无（研究向，多相机/多 IMU 支持优于同类）【共识】 | 有 zero-velocity update、动态初始化、可注入失效检测；**无回环**（依赖外部）【共识】 | 极轻量、嵌入式友好（Raspberry Pi/Jetson 上常见）【共识】 | 3208★，最后 commit **2025-11-30**，release `v2.7` **2023-06-20**，78 open issues【事实】 |
| **Kimera / Kimera-VIO** `MIT-SPARK/Kimera`、`Kimera-VIO` | 因子图（GTSAM）VIO + 语义 mesh + 回环（DPG 位姿图）【共识】 | 稀疏特征（GFTT/ORB）+ 光流；**语义标注**（Mask-RCNN）建 mesh【共识】 | 单会话；`Kimera-Multi` 做多机器人分布式【共识】 | 有鲁棒性后端（outlier re-check、DParallax）【共识】 | 桌面 GPU 为主，Jetson 可用但重【共识】 | 主仓 `Kimera` 2149★，最后 push **2021-01-30**（已冻结）；`Kimera-VIO` 1941★，最后 push **2026-08-06**，release `v5.0` **2019-12-28**，53 open issues【事实】 |
| **Kimera-Multi** `MIT-SPARK/Kimera-Multi` | 分布式因子图：机器人间 DOPT（分布式优化）+ 鲁棒 GPS/回环【共识】 | 继承 Kimera-VIO 前端【共识】 | **多机器人**（非多会话）【共识】 | 面向通信受限与错误回环（robust cost）【共识】 | 每机实时，全局优化异步【共识】 | 421★，最后 push **2025-01-28**，11 open issues【事实】 |
| **Hydra** `MIT-SPARK/Hydra` | 场景图（3D scene graph）+ 后端优化，面向「空间 AI」而非纯里程计【共识】 | 稀疏特征 + 语义/物体层【共识】 | 场景图可持久化【共识】 | — | 桌面 ROS 为主【推断】 | 有 2026 年活动 tag（`exp/pennovation_2026`，feed 更新 **2026-11-22**）【事实】 |
| **OKVIS2 / OKVIS2-X** `ethz-asl/okvis_ros`（OKVIS 一代）、OKVIS2 仓库地址 | 关键帧 + 滑动窗口因子图（Ceres），标定参数在线估计【共识】 | 稀疏特征（BRISK/自定义）+ 多相机；OKVIS2-X 加入**稠密 depth / LiDAR / GNSS**【事实：arXiv 2510.04612】 | 大场景可扩展（论文标题即 "Scalable"）【事实】 | 关键帧 + 回环（OKVIS2 主贡献）【事实：arXiv 2202.09199】 | 论文声称 realtime【事实】 | OKVIS2 仓库 `ethz-asl/okvis2` 本次探测 **HTTP 404**（可能迁移或转私有）**未验证**；`ethz-asl/okvis_ros` 200；`ethz-asl/maplab` 200【事实】 |
| **ROVIO** `ethz-asl/rovio` | **迭代 EKF（IEKF）滤波**，把路标参数化在**单位球面**（bearing）上【共识】 | 图像 patch（光度）直接法，稀疏多级 patch【共识】 | 无 | 无回环、无重定位；对 IMU 激励与标定敏感【共识】 | 设计目标就是手机级 ARM 实时（PTAM 系血脉）【共识】 | release feed 最后更新 **2016-03-02**（tag `initial`），最后 commit **2024-01-10**【事实】→ 工程上已停滞 |
| **SVO / SVO Pro** `uzh-rpg/rpg_svo_pro_open` | 位姿-结构分离的半直接法（稀疏直接对齐 + 少量地图点）【共识】 | 半直接：FAST 角点 + 直接法位姿 + 重投影 BA；SVO Pro 扩展双目/IMU/深度滤波【共识】 | 无 | 极快但对纯旋转/大光照变化脆弱；无回环【共识】 | 单核 CPU 数百 fps（嵌入式/无人机常用）【共识】 | `uzh-rpg/rpg_svo_pro_open` 200（注意：`uzh-rpg/svo_pro_open` 为 404，正确路径是前者）【事实】；活跃度未取到（API 限流），**未验证** |
| **SVIn2 → SVIn** `sharminrahman/SVIn2` | 紧耦合**声呐-视觉-惯性-深度**因子图（基于 okvis_ros 改造）+ DBoW2 位姿图回环【事实：README】 | 稀疏特征 + 声呐测距 + 深度【事实】 | 无【事实推断】 | 水下低纹理/浑浊场景，靠声呐补几何【事实：README 描述 "Underwater navigation"】 | 水下机器人板载（ROS Kinetic）【事实：README】 | **官方声明「本仓库不再维护」**，迁移到 `AutonomousFieldRoboticsLab/SVIn`（200）【事实】 |
| **MASt3R-SLAM**（新，学习式稠密） `princeton-vl/MASt3R-SLAM` | 稠密点图（pointmap）匹配 + 二阶全局优化 + 回环图【事实：arXiv 2412.12392】 | **学习式两视图 3D 重建先验**（MASt3R），无需固定/参数化相机模型【事实】 | 无（离线式 demo 为主）【推断】 | 依赖大模型先验，理论上"in-the-wild"鲁棒；但无 IMU【事实：摘要未提 IMU】 | 需要 GPU，「实时」为论文声称【事实】 | 仓库 200；README 在 `main` 分支 404（默认分支非 main），活跃度**未验证** |

**一句话总结工程取向**：
- **滤波器阵营**（MSCKF/IEKF）：OpenVINS、ROVIO —— 状态维数可控、可解释、极省算力，但地图只服务当前窗口，无持久化、无回环。
- **因子图阵营**（滑动窗口 BA + 全局优化）：VINS 系、ORB-SLAM3、OKVIS2、Kimera、Basalt —— 精度上限高、易加传感器与回环，代价是工程复杂度与内存。
- **学习式前端/稠密先验阵营**（2024 起）：MASt3R-SLAM、深度基础模型 + VIO 混合（Accord）—— 把「几何初始化」交给大模型，VIO 只负责 metric 尺度与运动先验【事实：arXiv 2611.25279 摘要】。

## 2. 2024-2026 工程进展

以下每条都带可核对的日期/编号；未标 **【事实】** 的都是推断。

**开源侧（仓库/版本）**
- **Isaac ROS + cuVSLAM 进入季度发布节奏**：`isaac_ros_visual_slam` 的 release 序列（GitHub Releases feed，读取于 2026-12-01）为 4.0.0（2025-11-14）、4.1.0（2026-02-03）、4.2.0（2026-02-20）、4.3.0（2026-03-24）、4.4.0（2026-05-01）、4.5.0（2026-07-07）、4.6.0（2026-08-19）、5.0.0（2026-09-22）、**5.1.0（2026-11-18）**；`isaac_ros_nvblox` 同步到 5.1.0（2026-11-18）【事实】。
- **cuVSLAM 在文档里已独立成包**：文档导航出现 `isaac_ros_cuvslam`（原 `isaac_ros_visual_slam` 页面改为指向它），页面写明 "Source code available on GitHub"，并暴露 `visual_slam/vis/pose_graph_nodes`、`pose_graph_edges`、`localizer*` 等 topic —— 说明**位姿图回环 + 基于先验地图的全局重定位**是官方功能，而非插件【事实，页面：`nvidia-isaac-ros.github.io/repositories_and_packages/isaac_ros_visual_slam/isaac_ros_cuvslam/index.html`】。
- **Isaac ROS 同代新增 `cuVGL`（Visual Global Localization）**，与 cuVSLAM 并列在文档目录中，并有 "cuVGL Map Creation / Localization with cuVGL" 教程【事实，文档目录】。这对应工业界「先建图、再定位」的部署范式，而不是跑一次 SLAM 就完事。
- **Isaac ROS 支持分割掩码喂给 VSLAM**（教程 "Isaac ROS Visual SLAM with Segmentation Masks"）+ 多相机 RealSense（"Tutorial for Multi-camera Visual SLAM"）【事实，文档目录】。→ 动态物体处理在工业 API 里已经退化为「外部给 mask」的接口问题。
- **OKVIS2-X（ETH）2025-10-06**：arXiv 2510.04612，标题即说明取向——"Configurable with Dense Depth or LiDAR, and GNSS"，且在同一个框架里做**稠密体积占据地图**（"we advocate using dense volumetric map representations"）【事实，arXiv 摘要】。
- **MASt3R-SLAM 2024-12-16**：arXiv 2412.12392，把 MASt3R 两视图重建先验做成实时单目稠密 SLAM，含 pointmap matching、回环图与二阶全局优化【事实】。
- **Accord 2026-11-18**（arXiv 2611.25279）：VIO 滤波器出 metric 位姿 → 深度基础模型在关键帧窗口出稠密深度 → 因子图融合子图。这是「**VIO 保尺度、FM 保稠密**」的典型分工【事实】。
- **sqrtVINS / 360 视觉惯性（Hilti-Trimble SLAM Challenge 2026 参赛报告，2026-11-16，arXiv 2611.20568）**：前端 = √VINS + SuperPoint + ELSED 线段 + LightGlue，后端 = GTSAM 紧耦合因子图 + SALAD 全局描述子。→ **经典 VIO 前端被换成学习式特征/匹配，后端不变**【事实】。
- **AirLeg 2026-11-24**（arXiv 2611.32523）：视觉-惯性-**腿部里程计**（VIL）自监督 SLAM，面向四足/人形，用视觉与本体感觉互教【事实】。
- **Voxel-SLAM**（LiDAR-Inertial，arXiv 2410.08935，仓库 `HKU-MARS/Voxel-SLAM`，release feed 更新至 2026-12-01）：五模块（初始化/里程计/局部建图/回环/全局建图）+ **多会话回环**。虽是 LiDAR 系，但其「短/中/长期 + 多地图数据关联」分层是 VIO 侧值得抄的工程结构【事实（README 原文 + 日期）】。
- **老项目冻结信号（数据驱动）**【事实】：ORB-SLAM3 最后 release 停在 2021-12-22，最后 push 2024-07-24；VINS-Fusion 最后 push 2024-05-23、VINS-Mono 2024-08-14，且两者**从未发 release**；SVIn2 官方 README 写明 "no longer maintained" 并迁往 `AutonomousFieldRoboticsLab/SVIn`；ROVIO 的 release feed 最后一次更新是 2016-03-02。
- **仍然活着的三个「老字号」**【事实】：OpenVINS（最后 commit 2025-11-30，release v2.7 仍是 2023-06-20）、Basalt（最后 push 2026-03-22，tag 0.1.7）、Kimera-VIO（最后 push 2026-08-06，release 仍 v5.0 / 2019-12-28）。→ 三者的「活跃」体现在 commit 与 issue 维护，**版本号体系基本停摆**，这对想 pin 版本复现的学生是坑。

**工业侧（仅公开资料）**
- NVIDIA：见上，季度 release + cuVSLAM/cuVGL/nvblox 三件套，文档自称 "Pinpoint, 250 fps, ROS 2 Localization with vSLAM on Jetson"（网络研讨会标题）【事实，文档页】。
- Apple / Meta / DJI / Skydio / Waymo / 宇树 / 华为 / 小米：本次未取得可引用的一手技术文档或版本号。Apple visionOS 文档站可访问（HTTP 200），Meta 旧 tracking 文档 URL 返回 404（已迁移）【事实：抓取状态码】；但**具体 tracking 管线、版本号、内部架构均未验证**，本报告不做陈述。

## 3. 工业在做 · 学术未充分论文化（论文机会）

每条格式：**工业现状（依据）→ 学术缺口 → 可发表角度**。除标注外均为**【推断】**。

1. **「先建图—再定位」的两段式部署**（cuVGL 与 cuVSLAM 并列、cuVGL 有独立的 Map Creation 教程【事实】）。
   学术几乎全在写「SLAM 跑一遍出轨迹」。缺口：**地图资产的生命周期管理**——跨天/跨光照的地图版本、地图增量更新、定位时的地图选择与置信度。可做：*map maintenance as a first-class problem*，含地图老化的量化指标。
2. **动态物体交给上游分割**（Isaac ROS 有 "Visual SLAM with Segmentation Masks" 教程【事实】）。
   学术界仍大量写「用语义先验剔除动态点」的方法论文；工业实际接口是「你给我 mask，我保证不崩」。缺口：**mask 有错/有延迟/只有部分类别时的鲁棒性契约**（漏检率 vs 定位漂移的定量关系）。这是可量化的系统论文，不是又一篇 mask-RCNN 拼接。
3. **多相机与异构传感器融合的标定运维**（多 RealSense 视觉 SLAM 教程、cuVSLAM 支持多相机【事实】；OKVIS2-X 支持 depth/LiDAR/GNSS【事实】）。
   缺口：**在役标定漂移**（温度、跌落、装配公差）的在线检测与自动降级。学术界假设标定一次性精确，工业界每周都在重标。
4. **失败恢复的产品化定义**：不是「重定位成功」，而是「在 N 秒内给出可信的位姿或明确说不可信」（Isaac ROS 有 `localizer` 相关可视化 topic 与置信度输出【事实：topic 列表含 localizer_observations_cloud 等】；具体语义未验证）。
   缺口：**不确定度校准（calibration of covariance）**的评价体系与数据集。现有 benchmark 只比 ATE，不比「协方差是否诚实」。这是我认为最值得做的方向之一：工程界天天用协方差做融合，却没人系统验证它。
5. **实时性预算的显式化**：Isaac ROS 以 GPU 提特征/匹配换 CPU 预算，Voxel-SLAM 以分层数据关联换全局一致性【事实/README】。
   缺口：**端到端 worst-case 时延与抖动的可证明界**（不是平均 fps）。工业界（无人机避障、AR 重投影）真正会 fail 的是 p99 抖动。
6. **多会话 / 多机器人地图合并的工程权衡**（ORB-SLAM3 Atlas【共识】、Kimera-Multi 分布式 DOPT【共识】、Voxel-SLAM 多会话回环【事实：README】）。
   缺口：**带宽/存储受限下的地图抽象层级选择**（传描述子？传子图？传语义？）。少见有人给「通信预算 → 精度」的曲线。
7. **学习式前端 + 经典后端的组合已被竞赛采用**（Hilti-Trimble 2026 参赛系统用 SuperPoint/ELSED/LightGlue + GTSAM【事实：arXiv 2611.20568】）。
   缺口：**学习式特征在嵌入式 NPU 上的确定性时延与失效模式**（不是精度，而是「什么时候突然全错」）。工程界急需「可回退的前端」。
8. **腿足机器人的 VIL**（AirLeg 2026-11【事实】）：工业（宇树/波士顿动力类平台）真实需求是「视觉+IMU+关节编码器」，学术界 VIO 论文大多仍只写 IMU+相机。缺口：**接触状态不确定时的可观性分析**。
9. **水下/浑浊/低纹理场景的传感器替代**（SVIn2 用声呐 + 深度补视觉【事实：README】）。
   缺口：**跨介质（空气↔水）的标定与尺度突变**处理；这类场景论文少、工业需求真实（水下巡检）。
10. **确定性复现**：老项目 release 停摆（ORB-SLAM3 2021-12、VINS 无 release、ROVIO 2016【事实】），工业界要 pin 版本、要可审计的构建。
    缺口：**SLAM 系统的可复现性工程**（容器化、硬件时钟行为、非确定性调度的量化）——这类「工程论文」在 ICRA/ICRA-adjacent 的 workshop 与 journal 有位置，且对求职极有说服力。

## 4. 公认短板

**证据强度说明**：open issues 数量为本次 GitHub API 一手读取【事实】；**issue 正文/标题未逐条抓取**（GitHub issue 列表为 JS 渲染，本次抓取只拿到导航骨架，失败）——因此下表的「反复出现的问题」是【共识】+【推断】，不是 issue 文本统计。这一点必须如实标注，否则就是编造。

| 项目 | open issues（2026-12-01）【事实】 | 公开短板（性质） |
|---|---|---|
| ORB-SLAM3 | **575** | 单目 **尺度不可观 + 尺度漂移**（原论文自述单目为 up-to-scale）【共识】；IMU 初始化对激励要求高、静止启动差【共识】；`Atlas` 多地图在快速运动/强旋转下易丢【推断】；代码基于旧 C++/OpenCV/Pangolin 依赖，编译与版本兼容是 issue 高发区【推断，与「2021 年后无 release」一致】 |
| VINS-Mono / VINS-Fusion | 293 / 214 | **初始化脆弱**（需要足够视差与 IMU 激励，纯旋转/悬停场景失败）【共识】；**时间同步**（相机-IMU 时延 `td` 在线估计，估计失败则整条轨迹漂）【共识】；回环/重定位弱于 ORB-SLAM3（依赖外部位姿图）【共识】；长期无 release，依赖 ROS1，新平台移植是主要 issue 来源【推断】 |
| OpenVINS | 78 | **无回环、无全局地图**（设计取舍）【共识】；MSCKF 对**特征跟踪质量与标定**敏感（外参/时延误差直接进滤波）【共识】；滤波一致性（协方差过自信）是长期理论短板【共识】 |
| Basalt | 0（几乎无 issue 积压）【事实】 | **直接法对光照/曝光变化敏感**、需光度标定【共识】；无回环/重定位工程化、无多会话【推断】；生态小、文档少，二次开发门槛高【推断】 |
| Kimera-VIO / Kimera | 53 / 2 | 依赖 GPU 语义前端，**算力重**【共识】；主仓 `Kimera` 2021 后冻结，模块版本碎片化【事实+推断】；mesh/语义地图与 VIO 耦合紧，剥离困难【推断】 |
| OKVIS2 / OKVIS2-X | 未验证（仓库 404） | 多传感器可配置带来**标定组合爆炸**【推断】；稠密体积地图内存开销【推断，与论文自述 "scalable" 形成张力】 |
| ROVIO | 未验证 | 无回环、无重定位【共识】；patch 光度法在**低纹理/大光照变化**下退化【共识】；代码停在 2016 年代际【事实：release feed】 |
| SVIn2 | 未验证 | 已停止维护、依赖 ROS Kinetic/Ubuntu 16.04【事实：README】；声呐-视觉时空标定复杂【推断】 |
| Isaac ROS / cuVSLAM | 未验证 | 生态锁定（Jetson/GPU、ROS 2 版本强绑定，4.x→5.x 迁移是已知成本）【推断】；仅 stereo/RGBD + 可选 IMU，**不支持纯单目 rollout**（文档："uses one or more stereo cameras and optionally an IMU"）【事实】；闭源构件与开源包混布（文档称 source on GitHub，但具体 license 未验证） |

**跨项目高频共性问题（领域级）**：
- **尺度**：单目 VIO 尺度靠 IMU 激励可观；一旦静止/匀速，尺度缓慢漂移，回环也救不回 metric 一致性【共识】。
- **时间同步**：相机-IMU 硬件同步缺失时，几乎所有系统都退化为「在线估 td」，估计不稳 → 轨迹缓慢弯曲【共识】。
- **初始化**：VINS 系视觉-SfM 初始化 vs ORB-SLAM3 的惯性初始化，都在「慢启动 / 纯旋转 / 悬停」失败【共识】。
- **回环误匹配**：DBoW2 类外观回环在重复纹理（走廊、货架、瓷砖）误匹配，Atlas 会把错误 sub-map 合并【共识】。
- **动态物体**：几乎所有开源 VIO 都假设静态世界；工业界用分割 mask 绕过（Isaac ROS 教程）【事实+共识】。
- **低纹理/低光**：直接法与光流法同时失效；这是水下（SVIn2）与夜间无人机场景的主因【共识】。

## 5. 来源清单

全部访问于 **2026-12-01**。

**GitHub 仓库元数据（GitHub REST API `/repos`、`/releases`、`/tags`，与 `releases.atom`/`commits.atom` feed）**
1. https://api.github.com/repos/UZ-SLAMLab/ORB_SLAM3（9282★，push 2024-07-24，575 open issues，release v1.0-release 2021-12-22）
2. https://github.com/UZ-SLAMLab/ORB_SLAM3/releases
3. https://api.github.com/repos/HKUST-Aerial-Robotics/VINS-Fusion（4803★，push 2024-05-23，214 issues，无 release）
4. https://api.github.com/repos/HKUST-Aerial-Robotics/VINS-Mono（6091★，push 2024-08-14，293 issues，无 release）
5. https://api.github.com/repos/rpng/open_vins（3208★，push 2025-11-30，78 issues，release v2.7 2023-06-20）
6. https://api.github.com/repos/VladyslavUsenko/basalt（1045★，push 2026-03-22，tags 0.1.5/0.1.6/0.1.7）
7. https://api.github.com/repos/MIT-SPARK/Kimera（2149★，push 2021-01-30）
8. https://api.github.com/repos/MIT-SPARK/Kimera-VIO（1941★，push 2026-08-06，release v5.0 2019-12-28）
9. https://api.github.com/repos/MIT-SPARK/Kimera-Multi（421★，push 2025-01-28，11 issues）
10. https://github.com/MIT-SPARK/Hydra/releases（tag `exp/pennovation_2026`，feed 更新 2026-11-22）
11. https://github.com/ethz-asl/rovio/releases（最后条目 `initial`，2016-03-02）；https://github.com/ethz-asl/rovio/commits.atom（2024-01-10）
12. https://github.com/ethz-asl/okvis2 → **HTTP 404**（未验证当前地址）；https://github.com/ethz-asl/okvis_ros → 200；https://github.com/uzh-rpg/rpg_svo_pro_open → 200（`uzh-rpg/svo_pro_open` 为 404）
13. https://github.com/sharminrahman/SVIn2（README：不再维护，迁移至 https://github.com/AutonomousFieldRoboticsLab/SVIn）
14. https://github.com/HKU-MARS/Voxel-SLAM（README 五模块 + 多会话回环；release feed 更新至 2026-12-01）
15. https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_visual_slam/releases（5.1.0 2026-11-18 / 5.0.0 2026-09-22 / 4.6.0 2026-08-19 / 4.5.0 2026-07-07 / 4.4.0 2026-05-01 / 4.3.0 2026-03-24 / 4.2.0 2026-02-20 / 4.1.0 2026-02-03 / 4.0.0 2025-11-14）
16. https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_nvblox/releases（5.1.0 2026-11-18）
17. https://github.com/princeton-vl/DROID-SLAM → 200；https://github.com/princeton-vl/MASt3R-SLAM → 200（`main` 分支 README 404）

**官方文档**
18. https://nvidia-isaac-ros.github.io/releases/index.html（版本导航 release-2.1 … release-5.1；目录含 cuVSLAM、cuVGL、nvblox、FoundationStereo、Segmentation）
19. https://nvidia-isaac-ros.github.io/repositories_and_packages/isaac_ros_visual_slam/index.html（"uses one or more stereo cameras and optionally an IMU"；"Pinpoint, 250 fps, ROS 2 Localization with vSLAM on Jetson"；分割掩码与多相机教程）
20. https://nvidia-isaac-ros.github.io/repositories_and_packages/isaac_ros_visual_slam/isaac_ros_cuvslam/index.html（"Source code available on GitHub"；`visual_slam/vis/pose_graph_nodes|pose_graph_edges|localizer*` topic 列表）
21. https://developer.apple.com/documentation/visionos/ （HTTP 200；**内容未解析，未验证**）
22. https://developers.meta.com/horizon/documentation/unity/unity-tracking/ （HTTP 404，已迁移；**未验证**）

**论文（arXiv API 元数据：标题/日期/摘要）**
23. OKVIS2 — arXiv:2202.09199，"OKVIS2: Realtime Scalable Visual-Inertial SLAM with Loop Closure"，2022-02-18
24. OKVIS2-X — arXiv:2510.04612，"OKVIS2-X: Open Keyframe-based Visual-Inertial SLAM Configurable with Dense Depth or LiDAR, and GNSS"，2025-10-06
25. MASt3R-SLAM — arXiv:2412.12392，"MASt3R-SLAM: Real-Time Dense SLAM with 3D Reconstruction Priors"，2024-12-16
26. Accord — arXiv:2611.25279，"Accord: Universal Online Metric Localization and Dense Mapping from one Camera and an IMU"，2026-11-18
27. sqrtVINS 360 VI SLAM（Hilti-Trimble 2026 参赛）— arXiv:2611.20568，2026-11-16
28. AirLeg — arXiv:2611.32523，"AirLeg: A Robust and Accurate Self-Supervised Visual-Inertial-Leg SLAM System"，2026-11-24
29. Voxel-SLAM — arXiv:2410.08935（经仓库 README 引用）
30. AirVO — arXiv:2212.07595，"AirVO: An Illumination-Robust Point-Line Visual Odometry"，2022-12-15

**未验证 / 本次失败的抓取（如实记录）**
- GitHub issue 列表正文（JS 渲染，仅取到导航骨架）→ 第 4 节的 issue 归因为共识/推断。
- GitHub REST API 在第 15 次调用后触发未认证限流（60 req/h，`remaining: 0`，reset 约在 2026-12-01 当小时内）→ SVO Pro、Hydra、MASt3R-SLAM、OKVIS2 的 star 数与精确 issue 数缺失。
- Apple visionOS / Meta Quest 的 tracking 架构、DJI / 华为 / 小米 / 宇树 / Skydio / Boston Dynamics / Waymo 的公开定位栈：**未验证**，本报告不做任何具体陈述。
- cuVSLAM 的 license 与开源边界（哪些 .so 闭源）：**未验证**。
