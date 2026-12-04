#pragma once

/**
 * @file dataset_config.hpp
 * @brief 数据集回放的纯数据配置与统计结构（不含 OpenCV 依赖）。
 *
 * 这些结构之所以从各自实现文件中抽离，是为了让不依赖 OpenCV 的代码
 * （例如 @c src/lua_config.hpp 的配置解析）能够引用它们而不把 OpenCV
 * 变成必选依赖：@c MYSLAM_BUILD_DATASET_TOOLS 默认为 OFF，此时项目根本
 * 不会 @c find_package(OpenCV)。
 *
 * 约束：本文件只允许依赖标准库，任何 @c cv:: 类型都必须留在实现头中。
 */

#include "domain/camera_intrinsics.hpp"
#include "domain/types.hpp"
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>

namespace myslam::dataset
{

    /**
     * @brief 数据集相机内参
     *
     * 类型统一为 @c myslam::camera::CameraIntrinsics（见 @c camera_model.hpp），
     * 针孔与 MEI 由 @c model 字段区分。保留 @c MeiIntrinsics 这个名字，因为回放
     * 流水线、配置解析与测试都按它命名，改名没有收益。
     */
    using MeiIntrinsics = camera::CameraIntrinsics;

    /**
     * @brief 内参的来源
     *
     * 三者互斥：@c CONFIG 直接用 @c dataset.intrinsics 的数值，@c FILE 从外部
     * 标定文件读，@c MAST3R 从图像估计。把「从哪来」与「值是什么」分成两个
     * 字段，回放器就不必再猜用户是不是忘了填 @c --fx。
     */
    enum class IntrinsicsSource : std::uint8_t
    {
        CONFIG, ///< 使用 @c dataset.intrinsics 里的数值
        FILE,   ///< 从 @c dataset.intrinsics.file 指定的标定文件读取
        MAST3R, ///< 调用 MASt3R 从图像估计（结果带缓存）
    };

    [[nodiscard]] inline std::string_view intrinsicsSourceName(IntrinsicsSource source) noexcept
    {
        switch (source)
        {
        case IntrinsicsSource::CONFIG:
            return "config";
        case IntrinsicsSource::FILE:
            return "file";
        case IntrinsicsSource::MAST3R:
            return "mast3r";
        }
        return "unknown";
    }

    /**
     * @brief 回放序列的位置
     *
     * @c root 是序列根目录，其余三个是**相对 root 的路径**。相对路径统一由
     * @c resolve* 拼接，调用点不再各自做字符串拼接——那是漏掉某一条路径的
     * 经典来源。写成绝对路径时原样使用，便于把配置指向别处的序列。
     */
    struct SequenceConfig
    {
        std::filesystem::path root;
        std::filesystem::path cameraDir{"cam_0"};                ///< 帧图像目录
        std::filesystem::path imuFile{"imu/imu_data.csv"};       ///< IMU CSV
        std::filesystem::path stampFile{"cam_0/timestamps.txt"}; ///< 相机时间戳

        [[nodiscard]] std::filesystem::path resolveCameraDir() const
        {
            return cameraDir.is_absolute() ? cameraDir : root / cameraDir;
        }
        [[nodiscard]] std::filesystem::path resolveImuFile() const
        {
            return imuFile.is_absolute() ? imuFile : root / imuFile;
        }
        [[nodiscard]] std::filesystem::path resolveStampFile() const
        {
            return stampFile.is_absolute() ? stampFile : root / stampFile;
        }
        [[nodiscard]] bool configured() const noexcept { return !root.empty(); }
    };

    /**
     * @brief MASt3R 内参估计选项
     *
     * 整组参数只在 @c dataset.intrinsics.source = "mast3r" 时被读取；其它来源
     * 下配置了也不报错，避免切换来源时被迫删字段。
     */
    struct Mast3rConfig
    {
        std::string python;          ///< Python 解释器，空则 MYSLAM_PYTHON 或 python3
        std::string weights;         ///< 权重路径，空则用脚本内置候选
        int pairs{6};                ///< 参与估计的图像对数
        std::string device{"auto"};  ///< auto / cpu / cuda
        std::filesystem::path cache; ///< 缓存文件，空则 <序列根>/mast3r_intrinsics.txt
        bool force{false};           ///< 忽略已有缓存，强制重算
    };

    /**
     * @brief 可视化配置
     */
    struct VisualizationConfig
    {
        bool showWindow{false};          ///< 打开实时窗口
        std::filesystem::path videoPath; ///< 视频输出路径，空则不写
        /// 是否在画面右侧并排显示 MEI 去畸变后的虚拟针孔图像。
        /// 该图与跟踪器输出的特征像素坐标同源，能直观看出鱼眼畸变被拉直的效果。
        bool showUndistorted{true};
        int displayStride{1};      ///< 每多少帧渲染一次（1=每帧）
        int panelHeight{180};      ///< 底部状态栏高度（像素）
        int trailMaxPoints{20000}; ///< 轨迹小地图保留的最大点数
        /// 视频帧率。0 = 跟随序列的实际相机频率（回放时从时间戳估算），
        /// 非 0 = 使用该值。以前这里恒为 20 并被回放器无条件覆盖，配置永远不生效。
        int videoFps{0};
        /// 播放倍速：0 = 不限速（离线全速，约 100+ 帧/秒）；
        /// 1 = 按相机时间戳实时播放；2 = 两倍速。仅作用于实时窗口。
        double playbackRate{0.0};
        /// 是否在画布右侧打开可交互的三维点云视图。
        /// 与 showUndistorted 独立：两者都开时，中间是图像对照、右侧是 3D。
        /// 3D 面板是纯软件渲染（viz/cloud_view.hpp），不引入 OpenGL/imgui 依赖。
        bool show3d{true};
        /// 3D 面板宽度（像素）。高度跟随图像区，不单独配置。
        int view3dWidth{520};
        /**
         * @brief 稠密深度图目录（`mast3r_depth.py` 的输出）；空则关闭该面板
         *
         * myslam 本身只产生稀疏路标，深度图来自离线跑的 MASt3R。这里只做
         * 显示：深度图从不回灌估计器，缺失或过期都不影响任何位姿。
         */
        std::filesystem::path denseDepthPath{};
        /// 深度面板宽度（像素）。高度跟随 3D 面板。
        int viewDepthWidth{260};
        /// 深度图与当前帧的最大时间差（秒）；超过则显示 "stale" 而不是旧图
        double denseDepthMaxAge{2.0};
        /**
         * @brief 是否把 MASt3R 深度反投影成点云叠进 3D 面板
         *
         * 反投影需要相机-IMU 外参，所以只有调用方传了 @c PipelineConfig 时才生效。
         * 尺度由「同一像素处 VIO 路标深度 / MASt3R 深度」的中位数在线估计。
         */
        bool showDensePointsInCloud{true};
        /// 反投影时每隔多少像素取一个样本（1 = 全分辨率，太密；4 = 1/16 点数）
        int densePointStep{4};
        /// 尺度估计所需的最少路标样本数；不足则不画
        int denseScaleMinSamples{15};
        /// 尺度低通系数（0 = 不更新，1 = 完全采用当帧估计）
        double denseScaleSmoothing{0.3};
        /**
         * @brief 稠密点云是否累积（true）还是只显示当前帧（false）
         *
         * 累积时用体素去重：相邻帧的深度图有大量重叠，不去重会让同一点被
         * 反复插入几十次，内存涨得比画面上多出来的信息快得多。
         */
        bool denseAccumulate{true};
        /**
         * @brief 体素边长（米）
         *
         * 这个参数决定"同一块表面允许多少个点"。取太小会让 MASt3R 的
         * 逐帧噪声全部保留下来：同一面墙在不同帧被投到相差几厘米的位置，
         * 累积起来就是一层毛刺，看起来像几何崩了，其实是噪声没被合并。
         * 0.08 m 在室内场景下既保留了形状，又把噪声压住了。
         */
        double denseVoxelSize{0.15};
        /// 累积点数上限，超过后停止插入（不影响已有内容的显示）
        int denseMaxPoints{120000};
        /**
         * @brief 尺度变化超过该比例时清空重建
         *
         * 尺度是逐帧估计的，漂移意味着同一物理点在不同时刻会被反投影到
         * 不同位置。不处理的话点云会"糊"成两层壳，看起来像几何退化，
         * 实际是尺度不一致。宁可清空重来，也不要留下一片错的累积。
         */
        double denseScaleResetRatio{0.15};
    };

    /**
     * @brief 数据集回放配置
     */
    struct DatasetRunConfig
    {
        std::filesystem::path outputTum; ///< 关键帧轨迹输出（TUM 格式），空则不写
        int startFrame{0};               ///< 从第几帧开始回放
        int maxFrames{0};                ///< 最多处理的图像帧数，0 表示全部
        int stride{1};                   ///< 每隔多少帧取一帧
        int maxFeatures{200};            ///< 每帧特征数上限
        double maxDuration{0.0};         ///< 最长回放时长 (s)，0 表示不限
        std::filesystem::path plyPath;   ///< 路标/轨迹点云导出路径，空则不写
        /// 实时可视化配置（窗口与视频）。回放器本身不读它：编排层据此构造
        /// @c viz/ReplayObserver 并通过 @c IRunObserver 注入，回放器不含 viz 类型。
        VisualizationConfig viz;
        /// IMU 断档判定倍数（Lua 键 @c dataset.replay.maxImuGapFactor）。
        ///
        /// 这是历史配置入口：解析后会被搬到 `domain::ImuConfig::maxGapFactor`，
        /// 由 `TimeSynchronizer` 统一消费，保证阈值只有一个真值来源。
        double maxImuGapFactor{10.0};
    };

    /**
     * @brief 数据集回放的完整输入：序列位置、内参来源、估计选项
     *
     * 与 @c DatasetRunConfig 分开：前者回答「数据与标定从哪来」，后者回答
     * 「怎么跑、写到哪里」。回放器只消费 @c DatasetRunConfig，数据加载与
     * 内参解析发生在编排层，两者不必共享一个结构。
     */
    struct DatasetInputConfig
    {
        SequenceConfig sequence{};
        IntrinsicsSource intrinsicsSource{IntrinsicsSource::CONFIG};
        std::filesystem::path intrinsicsFile; ///< source == FILE 时使用
        Mast3rConfig mast3r{};
        /// 回放专用的相机-IMU 外参。未配置时沿用 @c vio.extrinsic；
        /// 配置了则覆盖它。每条序列的安装方式不同，把外参写进流水线配置
        /// 会逼着换序列时改算法参数，所以给它一个独立的回放入口。
        bool hasExtrinsic{false};
        domain::Pose extrinsic{};
    };

    /**
     * @brief 回放结果统计
     */
    struct DatasetRunReport
    {
        std::size_t framesProcessed{0};
        std::size_t keyframes{0};
        std::size_t imuSamples{0};
        std::size_t resets{0};
        /// 后端在求解失败后完成局部恢复（重建平滑器但保留坐标系）的关键帧数。
        /// 这些帧不产出新位姿，但轨迹坐标保持连续 —— 与 @c resets 有本质区别：
        /// @c resets 会让坐标系归零，本字段代表的失败不会。
        std::size_t recoveredFrames{0};
        bool initialized{false};
        double elapsedSeconds{0.0};
        /// 实际回放到的时间跨度 (s)。中途退出时是已处理进度，不是序列总长。
        double durationSeconds{0.0};
        /// 视觉观测中断（图像变暗/遮挡/无纹理）期间的关键帧数。这些帧不重建
        /// 流水线，坐标系保持连续，仅靠 IMU 维持轨迹 —— 与 @c resets 无关。
        std::size_t visualOutageFrames{0};
        /// 视觉中断告警是否已上报（只在首次中断时打一条，避免刷屏）
        bool visualOutageReported{false};
        /// 处理过的流水线段数。每段因 IMU 断档或优化失败而重建，各自从局部
        /// 原点重新初始化，坐标系互不相同，轨迹不可跨段直接拼接。
        std::size_t segments{0};
        /// 各段关键帧数之和与跨段累积的关键帧列表不一致时，以本字段为准
        std::size_t trajectorySamples{0};
        /// 在线回环：通过几何验证并写入位姿图的约束数
        std::size_t loopsAccepted{0};
        /// 在线回环触发位姿图修正（至少一次 optimize 改写历史位姿）的次数
        std::size_t loopsCorrected{0};
        /// 回放结束时导出的轨迹是否已用位姿图修正后的位姿覆写
        bool correctedTrajectory{false};
        /// 被位姿图拒绝的回环边数（跨地图或重复边）
        std::size_t loopEdgesRejected{0};
        /// 位姿图优化次数（每次采纳闭环后一轮）
        std::size_t loopOptimizations{0};
        /// 位姿图优化累计耗时 (s)：覆盖全历史，是长序列上的主要开销
        double loopOptimizeSeconds{0.0};
        /// 因索引上限被淘汰的历史关键帧数（> 0 表示更早历史已不可检索）
        std::size_t loopIndexEvicted{0};
    };

} // namespace myslam::dataset
