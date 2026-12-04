# myslam

C++26 视觉惯性里程计（VIO）。契约归项目所有，估计器只是可替换的插件：`src/domain/` 定义
位姿、观测、关键帧、相机模型与估计器端口，不依赖任何第三方估计器或视觉库——GTSAM 与
OpenCV 只出现在 `adapters` / `frontend_cv`，这一层只链接 Eigen、线程库与 mylog；GTSAM 的
`IncrementalFixedLagSmoother` 是参考后端，位于 `src/adapters/`，与一套纯 IMU 航位推算后端
并列，跑哪一个由配置键决定。

- **语言标准**：C++26（CMake 强制）
- **依赖**：GTSAM 4.3、mylog、OpenCV 4.x、MASt3R（后两者仅数据集回放工具需要）
- **配置**：每套数据源一份 Lua 文件，算法参数集中在里面；回放脚本另保留少量覆盖开关
  （见[配置](#配置)）

![architecture](docs/architecture_zh.svg)

## 快速开始

```bash
# 依赖（Ubuntu）
sudo apt-get install -y git build-essential g++-14 cmake ninja-build pkgconf \
    libtbb-dev libboost-all-dev libeigen3-dev libluajit-5.1-dev

# 构建（首次会编译 GTSAM）。需要 CMake ≥ 3.20 与支持 C++26 的编译器：
# Ubuntu 24.04 的 build-essential 给的是 g++-13，不接受 -std=c++26，
# 所以显式把 CXX 指向 g++-14（CI 也是这么做的）。
git clone --recursive <repo-url> myslam && cd myslam
CXX=g++-14 cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build build -j"$(nproc)"
ctest --test-dir build --output-on-failure

# 仿真：5 秒合成轨迹（IMU 200 Hz / 相机 20 Hz），结束时给出与真值对比的 RMSE
./build/bin/1_visual_inertial_odometry

# 数据集回放：Debug + ASan 下每次关键帧优化要数十秒，因此另建 Release 树。
# 这一段开始需要 OpenCV：装系统包（sudo apt-get install -y libopencv-dev），
# 或追加 -DMYSLAM_USE_BUNDLED_OPENCV=ON 改用 thirdparty/opencv。
CXX=g++-14 cmake -B build-release -G Ninja -DCMAKE_BUILD_TYPE=Release -DMYSLAM_SANITIZE=OFF \
      -DMYSLAM_BUILD_TESTS=OFF -DMYSLAM_BUILD_DATASET_TOOLS=ON
cmake --build build-release --target 2_subt_dataset -j"$(nproc)"
./scripts/run_subt.sh --no-build
```

核心层不依赖 OpenCV 与 MASt3R，最小构建只需这两个 submodule（工作树检出体积合计
约 228 MB）：`git submodule update --init thirdparty/gtsam thirdparty/mylog`。

### 数据集

仿真不需要任何数据。数据集回放要求数据放在仓库同级的 `data/` 下（`DATA_ROOT`
可覆盖），三个回放脚本各自的默认位置如下：

```
data/
├── tumvi/dataset-room1_512_16/mav0/    # TUM VI，scripts/run_tum.sh
├── Handheld1_Folder/                   # SubT，config/subt_handheld1.lua 的 sequence.root
└── rosbag2_2026_07_25-19_05_21/        # rosbag2（.db3），scripts/run_rosbag.sh
```

数据不随仓库分发。目标目录缺失时，脚本会列出它在 `DATA_ROOT` 下找到的可用目录，
而不是静默跑空。TUM VI 序列从 TUM 官网下载后解压到 `data/tumvi/`，子目录名保持
`dataset-room1_512_16`（内含 `mav0/`）。

## 仓库结构

```
myslam/
├── CMakeLists.txt          # 顶层构建、版本单一来源（project(VERSION)）、格式目标
├── config/                 # Lua 运行时配置：config.lua（仿真/通用）、subt_handheld1.lua、tum_vi.lua
├── src/
│   ├── domain/             # 契约与值类型：位姿、观测、端口、配置、初始化、时间同步
│   ├── adapters/           # 估计器实现：gtsam 固定滞后、纯 IMU
│   ├── frontend/           # 图像 → 观测（GFTT + 金字塔 LK）
│   │                       #   拆成两个目标：myslam_frontend（接口层，只依赖 domain）
│   │                       #   与 myslam_frontend_cv（OpenCV 光流实现，回放/可视化用）
│   ├── sensor/             # 数据来源：仿真器、数据集读取、标定文件
│   ├── pipeline/           # 编排核心，只依赖 domain
│   ├── app/                # 两个入口：VioBenchmark（有真值，打分）、ReplayRunner（只统计，可选在线回环）
│   ├── viz/                # 窗口、去畸变图、可交互 3D 点云（cloud_view）、观察者实现
│   ├── common/ config/     # 非算法数据、Lua 解析、生效配置摘要
│   ├── vio.hpp             # 聚合头
│   ├── log_config.hpp      # mylog 日志级别与文件输出封装（logger/fileManager 两节）
│   └── myslam.hpp.in       # 版本头模板，构建时由 project(VERSION) 生成 myslam.hpp
├── examples/               # 1_visual_inertial_odometry / 3_rosbag_inspect（不受 OpenCV 门控）
│                           #   2_subt_dataset / 3_rosbag_vio / 5_loop_closure /
│                           #   6_tumvi / 7_outlier_audit（需 MYSLAM_BUILD_DATASET_TOOLS=ON）
├── tests/                  # test_vio / test_intrinsics_file / test_mav0_dataset / test_pose_graph（无条件）
│                           #   条件注册：test_lua_config 与 test_sim_gate（需 Lua）、test_loop_closure
│                           #   与 test_dynamic_init（需 OpenCV，随 MYSLAM_BUILD_DATASET_TOOLS 开）；
│                           #   另有 check_layers.py 分层检查
├── docs/                   # 架构图、ADR、本文档
├── scripts/                # run_subt.sh / run_rosbag.sh / run_tum.sh / plot_tum.py /
│                           #   check_layers.py / mast3r_intrinsics.py / mast3r_depth.py /
│                           #   gen_architecture_svg.py / setup-hooks.sh（安装 pre-commit 钩子）
└── thirdparty/             # gtsam / mylog / opencv / mast3r（submodule）
```

依赖方向由 CMake 分层目标与 `scripts/check_layers.py` 双向强制：

```
domain ← common ← config / sensor
domain ← frontend / adapters / pipeline ← app ← viz
```

具体以 `scripts/check_layers.py` 的 `LAYER_RULES` 为准：`domain` 不依赖任何实现层；
`config` 与 `sensor` 可依赖 `common`；`frontend`/`adapters`/`pipeline` 只允许依赖
`domain`；`app` 可以依赖上述各层；`viz` 可依赖 `app` 与 `common`/`domain`。

`myslam::pipeline` 既不链接 GTSAM 也不链接 OpenCV。八个可替换端口及其实现见
[实现流程 · 经过多少种类](docs/architecture/flow.md#经过多少种类)，端口清单与注入语义
统一在[架构](#架构)一节说明。

## 架构

一次观测从数据源到估计器要穿过一批可替换组件。每阶段的判定顺序、状态机、恢复
语义与失败模式属于实现细节，见 [实现流程](docs/architecture/flow.md)。

**两条路径**：

- **仿真路径** `VioBenchmark`：合成 IMU 与相机观测，有真值，结束时给出与真值
  对比的 RMSE 和一致性指标，是精度门禁 `myslam_sim_gate` 的载体。
- **回放路径** `ReplayRunner`：SubT / rosbag2 / TUM VI 共用同一条
  回放管道，只有统计、没有真值，除非数据集自带 groundtruth。在线回环检测
  （`frontend::OrbLoopDetector`）就在这条路径里装配。

**分层**：`domain`（契约）→ `common`/`config`/`sensor`/`frontend`/`adapters`/`pipeline`
→ `app` → `viz`，依赖方向由 `scripts/check_layers.py` 强制，详见
[仓库结构](#仓库结构) 与 [实现流程 · 启动与装配](docs/architecture/flow.md#启动与装配)。

**八个可替换端口**：`IEstimator` / `IObservationExtractor` / `ICameraModel` /
`IStatePropagator` / `ISensorSource` / `IDynamicInitializer` / `IPoseGraph` /
`IPlaceRecognizer`。后两个是可选注入：不注入时流水线照常工作，只是没有位姿图修正
与重定位。`IPoseGraph` 只是“修正往哪写”的容器，修正量来自回放层装配的
`frontend::OrbLoopDetector`（见[限制](#限制)）。各端口的实现种类见
[实现流程 · 经过多少种类](docs/architecture/flow.md#经过多少种类)。

## 构建选项

| 选项 | 默认 | 说明 |
| :--- | :--- | :--- |
| `MYSLAM_BUILD_EXAMPLES` | 顶层构建时 `ON` | 构建示例程序 |
| `MYSLAM_BUILD_TESTS` | 顶层构建时 `ON` | 构建测试 |
| `MYSLAM_BUILD_DATASET_TOOLS` | `OFF` | 构建 OpenCV 数据集回放工具 |
| `MYSLAM_USE_BUNDLED_OPENCV` | `OFF` | 用 `thirdparty/opencv` 替代系统 OpenCV |
| `MYSLAM_SANITIZE` | 顶层构建时 `ON` | 启用 ASan / UBSan（Release 需显式关闭） |
| `MYSLAM_ENABLE_LUA` | `ON` | Lua 配置支持；缺 LuaJIT 时自动降级为 `OFF` |

通过 `add_subdirectory` 引入时，除 `MYSLAM_ENABLE_LUA`（固定默认 `ON`）外，以上选项默认全为
`OFF`。

版本字符串只在 `project(VERSION ...)` 出现一次，`configure_file` 写入
`<build>/src/generated/myslam.hpp`，运行时通过 `myslam::kVersion` 读取。

## 配置

运行时配置统一为 Lua 文件，配置期整目录复制到 `build/config/`。有几组数据源就给几份配置文件，一一对应：

| 文件 | 用途 |
| :--- | :--- |
| `config/config.lua` | 仿真 / 通用默认（不含任何特定数据集的参数），rosbag 与仿真入口的默认配置 |
| `config/subt_handheld1.lua` | SubT Handheld1 回放（`scripts/run_subt.sh` 默认） |
| `config/tum_vi.lua` | TUM VI 回放（`scripts/run_tum.sh` 默认，equidistant cam0） |

每份文件含四个节（字段可省略，省略即保留内置默认值）：

- **`vio`** → `PipelineConfig`：相机模型与内参、外参、IMU 噪声、Huber 阈值、关键帧判据、
  滑动窗口、初始化判据、健康门限、先验强度
- **`system`** → `SystemConfig`：相机步长、运行时长、RMSE 验收门限、初始化超时
- **`dataset`** → 回放专用：序列位置、内参来源、相机-IMU 外参、MASt3R 选项、回放范围、可视化
  （`config.lua` 只包含与数据源无关的回放/可视化默认，序列位置、标定与外参在各数据源文件里）
- **`logger` / `fileManager`** → mylog：级别、缓冲、滚动

解析规则：

- 脚本跑在未注册标准库的裸 `lua_State` 中（`io`/`os`/`package`/`debug` 不可用），
  并设有 5000 万条指令的预算
- 校验全部通过后才写回 `ProjectConfig`；失败时调用方的配置保持不变
- 调参类字段越界会被钳位并告警；硬前提（焦距、虚拟针孔缩放、画幅）直接拒绝
- 节内未注册的键逐个报告；跨字段约束（关键帧间隔、重投影门限的相对顺序、
  相机/IMU 速率关系）一并校验

IMU 采样步长不是配置项，由 `vio.imuRateHz` 派生：`SystemConfig::imuDtFrom(rateHz)`。

SubT 回放脚本 `run_subt.sh` 不再接受调参用命令行覆盖，只保留 `--config FILE` 等开关：

```bash
./scripts/run_subt.sh                      # 构建并回放 config/subt_handheld1.lua
./scripts/run_subt.sh --no-build           # 跳过构建
./scripts/run_subt.sh --plot               # 回放结束后绘制轨迹
./scripts/run_subt.sh --config config/tum_vi.lua   # 换一份配置
```

消融实验先复制一份 Lua 再改（`cp config/subt_handheld1.lua config/ablation_no_gravity.lua`，
再改 `vio.gravityAlignment = false`），而不是拼命令行覆盖项。
`dataset.sequence.root` 等相对路径按仓库根解析，因此请在仓库根目录运行。

rosbag2（.db3）数据集走同一条回放管道，一键脚本为 `scripts/run_rosbag.sh`：

```bash
./scripts/run_rosbag.sh                     # 默认 07_25 包，构建并跑 VIO（带实时窗口）
./scripts/run_rosbag.sh /path/to/xxx.db3    # 指定 bag（目录或 .db3）
./scripts/run_rosbag.sh --inspect           # 只做数据体检（topic/IMU/相机/参考轨迹）
./scripts/run_rosbag.sh --max-frames 100 --plot
./scripts/run_rosbag.sh --no-show --video out.avi   # 不开窗口，只录像
./scripts/run_rosbag.sh --playback-rate 2          # 两倍速
./scripts/run_rosbag.sh --topic /camera/left/image_raw/compressed --fx 800 --fy 800
```

实时可视化默认跟随 `dataset.viz`（`config/config.lua` 与各数据源配置里 `showWindow = true`）：左侧原始图、中间
去畸变图与特征点、**右侧可交互三维点云**，底部状态栏与轨迹小地图，按 `q`/`ESC` 退出。
可用 `--show`/`--no-show` 强制开关；窗口不可用（无 `DISPLAY`）时自动降级为无输出而不报错。

三维面板（`src/viz/cloud_view.hpp`）是纯软件光栅化，不引入 OpenGL/imgui 依赖：

- **左键拖拽**旋转、**右键拖拽**平移、`+`/`-` 缩放、`r` 重置取景（滚轮后端支持时也可缩放）
- 点云按 `mapId` 上色，`RESET_PIPELINE` 之后的新世代一眼可辨；轨迹红、当前相机段黄
- 路标**按 id 去重后累积**：`IEstimator::snapshot()` 只给当前滑动窗口内的点（通常几十到几百个），
  不累积就永远看不出建图。累积口径与导出 PLY 一致
- 跟踪丢失时面板**不清空**——恰恰是这种时刻最需要看见地图长什么样
- 开关与宽度：`dataset.viz.show3d`（默认 `true`）、`dataset.viz.view3dWidth`（默认 520）

rosbag 的内参优先级为「命令行 > bag 内 camera_info > Lua 配置」；bag 没有 `camera_info` 时
必须显式给出 `--fx/--fy/--cx/--cy`（按针孔模型解释，图像宽高自动取自首帧），否则图像
尺寸与标定不符会直接终止而不是静默跑偏。数据根目录用 `DATA_ROOT` 覆盖（默认 `../data`）。

> **数据源**：`config/tum_vi.lua` 配的是 **TUM VI Benchmark**（cam0 官方标定 +
> 真实 200 Hz 六轴 IMU，取自 `data/tumvi/dataset-room1_512_16`）。TUM VI 走 ASL
> 的 `mav0` 布局，由 `src/sensor/mav0_dataset.hpp` 读取；入口是
> `examples/6_tumvi.cpp`，`scripts/run_tum.sh` 已指向它。

## TUM VI Benchmark

```bash
./scripts/run_tum.sh                              # 默认 room1，141 s，全量
./scripts/run_tum.sh --inspect                    # 数据体检
./scripts/run_tum.sh --max-frames 300             # 先跑 15 s 试水
DATA_ROOT=/data ./scripts/run_tum.sh /path/to/dataset-room2_512_16
```

三点与常规针孔 VIO 不同，都已在启动时打印：

- **真实陀螺仪**：`imu0/data.csv` 是 200 Hz 实测角速度 + 加速度，不是仿真出的
  旋转通道；同一口径下的 ATE/RPE 可与其它 VIO 的公开数字对照。
- **equidistant 鱼眼，不预矫正**：cam0 是 Kannala-Brandt 模型，由
  `domain::EquidistantCameraModel` 直接消费原始像素。虚拟针孔由配置里的
  `pinholeScale` 控制（room1 取 0.5，对应入射角约 69.5°）。
- **图像是 512×512 16 位灰度**：OpenCV 按 `IMREAD_GRAYSCALE` 线性缩放到 8 位。

精度参考（room1_512_16，Release，`config/tum_vi.lua`，全量 2821 帧；这组数字来自
开发机的一次运行，未记录 CPU 型号与 commit，重跑会有差异）：

| 指标 | 数值 |
| :--- | ---: |
| ATE RMSE（SE3 对齐） | **0.598 m** |
| ATE 中位数 | 0.388 m |
| 旋转 RMSE | 7.48° |
| RPE RMSE（段长 1 m） | 0.104 m |

真值路径 146.8 m，ATE 0.6 m 即约 0.4% 的路径长度。残余误差可能来自固定滞后
窗口（1.6 s / 8 关键帧）长时间巡游后的累积漂移，以及 `pinholeScale` 裁掉边缘
视场后可用于约束的观测变少；两者各自的贡献还没做消融。

## 测试

```bash
ctest --test-dir build --output-on-failure
```

测试不是 gtest，而是自带的 `g_checks` / `g_failures` 计数式断言：每个用例累计检查数，
进程末尾统一打印、失败则返回非零。

| 测试 | 覆盖 |
| :--- | :--- |
| `myslam_test` | 公开 API 可用、产出关键帧、RMSE 达标；契约自持（注入的估计器在 `reset` 后仍存在、缺工厂时明确失败、未知估计器名不静默回退）；双后端 A/B；时间同步；MEI 投影往返；地图世代（`reset` 换代而旧地图存活）、恢复门控（视觉退化不重建、丢失宽限、`RELOCALIZE` 不降级）、位姿图登记与优化调用、共视数不借用旧基线、无位姿图时世代计数仍前进、配置摘要分组完整性 |
| `myslam_pose_graph_test` | 位姿图契约与 gtsam 实现：幂等、悬空边被拒、25 cm 漂移被压到 1 mm、锚点不动、双地图互不污染、版本号只在内容变化时前进、累积航向误差被修正、非有限位姿被拒绝（含四元数分量） |
| `myslam_config_test` | 解析、钳位、交叉校验、未知键、四元数归一化、失败路径、日志节生效、默认配置自洽 |
| `myslam_intrinsics_test` | 内参文件：焦距落到虚拟针孔、畸变从基线继承、旧式 `fx` 字段被拒、主点回退与畸形输入被拒 |
| `myslam_mav0_test` | mav0 读取器（TUM VI / EuRoC）：时间相对化不丢亚微秒精度、mocap0 四元数列序为 `wxyz`、缺 mocap0 时真值为空但不报错 |
| `myslam_loop_closure_test` | 回环约束构建与相对性：配置到检测器的映射不漏字段、约束只在单处定义、约束对整体刚体变换不变（需 OpenCV，`MYSLAM_BUILD_DATASET_TOOLS=ON` 时注册） |
| `myslam_layer_check` | 分层依赖方向，任何跨层 `#include` 直接失败 |
| `myslam_sim_gate` | 从 `config/config.lua` 加载真实配置跑完整仿真，用 `isAcceptable` + `isConsistent` 决定退出码（端到端精度与一致性门禁） |
| `myslam_dynamic_init_test` | 动态初始化：观测充分时能解出有限状态、零偏留给后端、观测不足时明确失败（需 OpenCV，`MYSLAM_BUILD_DATASET_TOOLS=ON` 时注册） |
| `myslam_cloud_view_test` | 三维视图的交互契约：空场景也给定尺寸底板、点云确实被画出、拖拽改变视角、松键后不旋转、`+` 被消费而 `q` 不被消费、点云增长后自动重取景（需 OpenCV，`MYSLAM_BUILD_DATASET_TOOLS=ON` 时注册） |

CI（`.github/workflows/ci.yml`）在 Ubuntu + `g++-14` 上跑格式检查、构建与测试。CI 未开启
`MYSLAM_BUILD_DATASET_TOOLS`，因此上表 10 个测试目标里 `myslam_loop_closure_test`、
`myslam_dynamic_init_test` 与 `myslam_cloud_view_test` 不在覆盖范围内，其余 7 个都跑。CI 固定 `clang-format` 23.1.3；
提交钩子只要求 clang-format ≥ LLVM 10，不校验版本，本地请自行对齐。

一致性检验与门控、估计质量的几道门、分段耗时、路标参数化与初始化，见
[实现流程 · 一致性与统计门控](docs/architecture/flow.md#一致性与统计门控)。

## 限制

- 回环检测已实现（ORB 外观索引 + PnP 几何验证，`frontend::OrbLoopDetector`），只在
  app 层装配（回放路径 `ReplayRunner` 与离线示例 `5_loop_closure`），需要 OpenCV 与
  位姿图同时可用；`config/subt_handheld1.lua` 默认开启，其余配置默认关闭。验证通过的
  约束以关键帧间相对位姿写入位姿图并立即优化。修正落在位姿图节点上：回放结束后用
  修正后的节点位姿重写轨迹与点云导出，但当前固定滞后窗口的状态不回灌，所以窗口内的
  里程计输出仍是未修正的轨迹。
  **位置识别 / 跨地图重定位**仍无参考实现：`IPlaceRecognizer` 只有契约（见 ADR 0002），
  `RELOCALIZE` 在没有注入识别器时不会被假装执行
- 长期一致性只到**位姿图**为止：关键帧位姿在整段历史上自洽，但图上没有任何跨地图
  的边（回环检测器内部按 map 过滤候选，不会给两个坐标系连边），因此漂移被抑制而不是
  被消除。短序列上它不产生修正（`optimize()` 返回 false），这是正确行为而非缺陷
- 无地图持久化：位姿图在内存里，进程结束即丢；路标仍随边缘化窗口回收
- 出厂适配器只有单目 + IMU；契约已带可选相机系射线与单观测噪声，但多相机与深度融合未实现
- `TimeSynchronizer` 处理偏移、断档与乱序，不估计相机-IMU 时间偏移（`vio.timeOffsetSeconds` 是常量）
- 动态初始化是**实验性**的：只做线性解，模型假设窗口内近似匀速。低速、
  共视充分的序列（TUM 手持）可用；高速运动下视觉基线变大、共视迅速减少，PnP 与
  尺度求解退化，速度会被显著低估（内置仿真轨迹实测 0.045 m/s 对真值 1.6 m/s——
  该窗口内尺度与重力方向接近退化，残差几乎相同的一组解可以给出数倍不同的尺度）。
  默认关闭，作为默认路径前需要非线性精化
- 逆深度的 `inverseDepthAngularSigma` 是仿真标定值（0.09），换平台需重标
- 每取一次边际协方差就是一次贝叶斯树回代（约 1 ms）。路标协方差只在残差超过
  `chi2ShortCircuitRatio × maxReprojectionError` 时才取（默认 1.0），位姿协方差
  则每个关键帧固定取一次（开发机上约 8 ms，约占单帧后端 35 ms 的 23%）。后者用
  `publishCovariance = false` 可整体关闭，代价是 NEES 与 χ² 门控同时失效
- 无 `install()` / `export()` 规则，`myslam` 是 INTERFACE 目标
- 配置只在启动时加载一次，无热重载
- 日志写到当前工作目录，而非项目管理的位置
- 若存在遮蔽系统 `libfontconfig` 的前缀（如 conda），数据集工具会在运行期报
  `undefined symbol: FcConfigSetDefaultSubstitute`；用
  `LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu` 绕过

源码索引（时序阶段 → 文件:行号）见 [实现流程 · 源码索引](docs/architecture/flow.md#源码索引)。

## 设计决策

- [ADR 0001：ports and adapters 与自持契约](docs/adr/0001-ports-and-adapters.md)
  —— 为什么契约放在 `domain/`、两个端口刻意**不**承诺什么、重构暴露的两个真实缺陷
  （首帧基线丢失、把两帧各自的相机系射线当视差）
- [ADR 0002：地图世代、位姿图与位置识别](docs/adr/0002-map-identity-and-pose-graph.md)
  —— 为什么 `reset()` 不再丢弃历史而是切换地图世代、视觉退化为什么不能触发坐标系
  重建、位姿图为什么用批量 LM 且必须跨重建存活、位置识别为什么只定契约
- [ADR 0003：外点标记可撤销](docs/adr/0003-outlier-revival.md)
  —— 被剔除的观测能否借 mocap 真值复核后救回来。结论是**已实施、实测无效**：
  TUM VI room1 上 173 次标记只有 1 次能撤销，撤销机制的价值因此被证伪

## 工程约定

规范照搬 `thirdparty/mylog`，完整声明见 `.codewhale/instructions.md`。

- C++26，4 空格缩进，Allman 大括号，120 列
- 类型 `CamelCase`；函数与局部变量 `camelBack`；成员私有/保护加 `_` 后缀
- 常量 `k` 前缀 + `CamelCase`；枚举与宏 `UPPER_CASE`；命名空间 `lower_case`
- 构建开关前缀 `MYSLAM_*`；测试目标 `myslam_test`；输出到 `build/bin`
- 注释用 Doxygen；提交前必须通过 clang-format（`cmake --build build --target format`）

## 维护这份文档

两个文件分工如下：

- `README.md`（本文件）：对外入口——怎么构建、怎么跑、精度多少、有哪些限制。
- [`docs/architecture/flow.md`](docs/architecture/flow.md)：实现细节——每阶段的判定
  顺序、状态机、恢复语义、失败模式，以及源码索引。

改接口、默认值或精度数字时同步本文件；改实现时序、状态机或门控时同步 flow.md。

`docs/architecture/flow.md` 里的时序图是 Mermaid `sequenceDiagram`，GitHub / VS Code / Typora
直接渲染。
`;` 在 sequenceDiagram 里是语句分隔符，会切断消息文本——消息正文里不要出现半角分号。
改动后可用真实解析器校验（`mermaid.parse`），不要只检查 `alt`/`end` 配对。
flow.md 源码索引里的行号会随重构漂移，以函数名为准（`grep -n "函数名" src/...`）。
