# 稠密深度面板（MASt3R）

> 给稀疏特征点 VIO 的回放窗口加一栏稠密几何。2026-12-02。

## 它解决什么

`CloudView` 只能画几百个路标。场景长什么样，从稀疏点看不出来。而 myslam
本身不产生稠密深度——它是特征点 VIO，没有深度图这个中间量。

MASt3R 补上这一块：它从两张图预测密集点图，深度就是点图的 z 分量。

**边界很重要**：这些深度图**只用于显示，从不回灌估计器**。原因是 MASt3R
的输出是逐对图相对尺度的，与 VIO 的世界尺度对不齐；把它塞进状态估计会引入
一个系统性偏差。所以深度图缺失、过期、甚至完全错误，都不会改变任何一个位姿。

## 两阶段，为什么不实时

实测 RTX 3090 上 MASt3R 单对图 **0.38–0.55 s**，而相机是 20 Hz（50 ms/帧）。
同步调用会卡死回放或丢帧。所以拆成两步：

```
scripts/mast3r_depth.py  →  深度图 + index.csv  →  6_tumvi 回放时叠加
```

这和仓库里 `mast3r_intrinsics.py` 是同一个模式：Python 离线算，C++ 读文件。

## 用法

### 最省事：直接跑脚本

```bash
./scripts/run_tum.sh
```

**深度图会自动生成**（首次约 1 分钟），存在 `build-release/dense_depth/<序列名>/`，
之后复用。不需要改任何配置。

关掉：`./scripts/run_tum.sh --no-dense`
调密：`DENSE_STRIDE=20 ./scripts/run_tum.sh`
换 conda 环境：`DENSE_ENV=myenv ./scripts/run_tum.sh`

### 手动两步

```bash
# 1. 生成深度图（需要 CUDA 的 torch；仓库已有 conda env: mast3r）
conda run -n mast3r python scripts/mast3r_depth.py \
    --sequence /path/to/mav0 \
    --output /tmp/dense_full --stride 40

# 2. 配置 dataset.viz.denseDepthPath = "/tmp/dense_full"，然后回放
./build-release/bin/6_tumvi /path/to/mav0 --config <配置> --video out.avi
```

### 非 mav0 数据集（SubT 等）

`--sequence` 只认 mav0 布局。其它目录用 `--image-dir` + 时间戳：

```bash
conda run -n mast3r python scripts/mast3r_depth.py \
    --image-dir  /path/to/cam_0 \
    --timestamps /path/to/timestamps.txt \
    --output /tmp/dense_subt --stride 20
```

没有时间戳文件时用 `--fps <帧率>` 兜底。时间戳必须是**相对首帧**的纳秒，
与 C++ 侧的 `cameraTime` 同一基准。

`run_subt.sh` / `run_rosbag.sh` 不自动生成深度图（格式因数据集而异），
但可以用 `--dense-dir <目录>` 直接接上已经生成好的。

`--stride` 决定采样密度。stride=40 在 TUM VI（20 Hz）上是每 2 秒一对，
141 秒序列要 70 对、约 46 秒。想更密就调小，时间是线性的。

## 界面

四栏，从左到右：

```
raw fisheye │ undistorted │ 稀疏 3D（稀疏+稠密点） │ MASt3R 深度
```

3D 面板里两类点用颜色区分：

- **橙色**：VIO 的稀疏路标（估计器的状态变量）
- **蓝色**：MASt3R 深度反投影的稠密点（外部模型的预测）

状态栏第二行同时显示 `pts N  dense M  dist D`——两个数必须都能看到，混在
一起会误以为它们同等可信。第四行显示 `dense scale X.XXX (N lm)  +K pts`，
依次是尺度值、参与定标的路标数、**本帧新插入的点数**。

`+K pts` 为 0 有两种情况：视角没动（全被体素去重），或已经撞到
`denseMaxPoints` 上限。

## 累积还是单帧

默认**跨帧累积**：走遍的场景会留在面板里，不只是当前视角那一块。

```lua
denseAccumulate = true,   -- 累积（能看到整个走过的地方）
-- denseAccumulate = false,  -- 单帧：只有当前这张深度图的点，锐利但只覆盖当前视角
```

实测同一时刻两种模式的差别（TUM VI room1，frame 230）：

| 模式 | 点数 | 覆盖范围 | 表面质量 |
|---|---:|---|---|
| 累积 | 58540 | 走遍的整个扇面 | 有薄层（见下） |
| 单帧 | 16384 | 只有当前视角 | 锐利 |

累积模式用**体素去重**（`denseVoxelSize`，默认 0.15 m）控制内存：相邻帧的
深度图大量重叠，不去重的话同一片墙面会被反复插入几十次。

### 累积的已知失真：薄层

累积点云的表面有厚度，不是一层皮。原因有两个，都是真的：

1. **每张深度图的尺度基准独立。** `mast3r_depth.py` 每对图单独推理，
   所以每张深度图的相对尺度互不相干，只能逐帧用 VIO 路标在线定标。
   定标误差直接变成点的位置误差。
2. **尺度在长序列上单调漂移。** TUM VI room1 实测 0.436 → 0.728。
   超过 `denseScaleResetRatio`（默认 15%）就清空重建，但两次清空之间
   累积的点仍有系统偏差。

想更干净：调大 `denseVoxelSize`（0.2–0.3），代价是细节变少。
想看真实覆盖：保持默认。

深度栏右上角始终显示 `+X.XXs`，是这张深度图与当前帧的时间差。**这个数字必须
露出来**——深度图总是滞后于当前帧（因为它是离线预计算的），藏起来会让人误以为
它是实时的。超过 `denseDepthMaxAge`（默认 2 秒）就显示 `stale` 而不是拿旧图顶替。

## 两个踩过的坑（都会让结果静默错误）

**1. TUM VI 是 16 位灰度图。**
`PIL.Image.convert('RGB')` 会把 `I;16` 直接裁剪到 0–255，整张图变成纯白。
MASt3R 拿纯白图像"重建"出来的是一块 6 cm 的疙瘩——深度全在 0.66 m，看起来
还挺合理，不查值域根本发现不了。脚本里用 1%–99% 分位拉伸转 8 位，深度才回到
1.4–5.2 m。

**2. 时间戳基准不一致。**
mav0 的文件名是绝对纳秒，而 C++ 回放器的 `cameraTime` 是**相对序列首帧**的秒数。
用绝对微秒去匹配会永远显示 `stale`。脚本输出的 `ts_usec` 已经减去首帧。

## 点云反投影：尺度必须在线估计

这是整个功能里唯一不平凡的部分。

MASt3R 的深度是**逐对图相对尺度**，和 VIO 的世界尺度不是一个。直接反投影
再乘位姿，点云会整体缩放到错误的绝对大小——看起来"有形状"，但和稀疏路标
对不齐。而"对不对得上"恰恰是这个面板唯一想让人看见的东西。

估计办法是**在图像域直接比值，不对齐点云**：对每个 VIO 路标，变换到该帧相机系
得到真实深度 `z_vio`，再到深度图上取同一像素的 MASt3R 深度 `z_mast3r`，
比值取中位数就是尺度。

这样不需要迭代、不需要点云配准，只依赖「同一像素的两种深度读数」。路标少于
`denseScaleMinSamples`（默认 15）时整层不画——给一个猜的尺度，画出来的东西比
不画更容易误导。

实测 TUM VI room1 上尺度在 0.45–0.53 之间漂移，取决于此刻有多少路标参与定标。

## 配置项

| 键 | 默认 | 说明 |
|---|---|---|
| `dataset.viz.denseDepthPath` | `""` | 深度图目录，空则关闭面板 |
| `dataset.viz.viewDepthWidth` | 260 | 面板宽度（像素），正方形 |
| `dataset.viz.denseDepthMaxAge` | 2.0 | 与当前帧的最大时间差（秒） |
| `dataset.viz.showDensePointsInCloud` | true | 是否反投影成点云叠进 3D 面板 |
| `dataset.viz.densePointStep` | 4 | 每 N 像素取一个点（1 = 全分辨率） |
| `dataset.viz.denseScaleMinSamples` | 15 | 尺度定标所需最少路标数 |
| `dataset.viz.denseScaleSmoothing` | 0.3 | 尺度低通系数（0 = 冻结） |
| `dataset.viz.denseAccumulate` | true | 累积还是只显示当前帧 |
| `dataset.viz.denseVoxelSize` | 0.15 | 体素去重边长（米） |
| `dataset.viz.denseMaxPoints` | 120000 | 累积点数上限 |
| `dataset.viz.denseScaleResetRatio` | 0.15 | 尺度漂移超过该比例清空重建 |

三个配置（`config.lua` / `tum_vi.lua` / `subt_handheld1.lua`）都有这组字段，
默认 `denseDepthPath = ""`（关闭）。`run_tum.sh` 用临时配置注入路径，
不改动受版本控制的配置文件。

反投影需要**真实的相机-IMU 外参**。三个回放入口（`6_tumvi` / `2_subt_dataset` /
`3_rosbag_vio`）都已把 `PipelineConfig` 传给 `ReplayObserver`，所以都能用。

## 文件

- `scripts/mast3r_depth.py` — 深度导出
- `src/viz/dense_depth_view.hpp` — 按时间戳索引 + turbo 上色 + 原始深度出口
- `src/viz/cloud_view.hpp` — 3D 面板的稠密点绘制层
- `src/viz/replay_observer.hpp` — 尺度估计与反投影
- `src/viz/visualizer.hpp` — 画布拼接（最右一栏）
- `src/viz/replay_observer.hpp` — 加载与逐帧渲染

## 未做的 / 已知失真

- **深度图与当前帧差一个 stride**。深度图是配对图中第二张的视角，画面显示的是
  当前帧。`+X.XXs` 标注就是这个差。场景静止时看不出，快速运动时蓝色点云会明显
  偏离橙色路标——这是真实局限，不是 bug。
- **反投影用深度图时刻的位姿**（已改）：在快照的关键帧里找时间最接近该深度图的
  那一帧，而不是用当前帧。深度图最多滞后 2 秒，用当前位姿去投会让整片点云
  按运动量整体偏移，而画面上只表现为"有点糊"，不会报错。
- **尺度会漂**。实测 0.45–0.53。低通能压抖但不解决系统性问题：路标本身的深度
  误差会直接进尺度估计。
- **未接实时**。想做实时需要 IPC + 丢帧策略，当前是离线两遍。
- **稠密点不写 z-buffer**，稀疏路标始终画在上面。这是刻意的：`路标对不对得上`
  这个观察比稠密点的遮挡关系重要得多。
