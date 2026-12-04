/**
 * @file 6_tumvi.cpp
 * @brief TUM VI Benchmark（ASL mav0 布局）回放并输出 ATE。
 *
 * 本文件是全项目唯一带**真实 IMU** 的回放入口：TUM VI 每条约 200 Hz 六轴
 * 陀螺仪 + 加速度计，角速度是测量值而非从真值反推。因此这里的 ATE / RPE
 * 可以直接当作标准 VIO 的精度数字。
 *
 * @par 不做图像预矫正
 *
 * TUM VI cam0 是 equidistant（Kannala-Brandt）鱼眼，本项目现在已经把它实现为
 * 一个独立的 @c ICameraModel。于是前端直接把原始像素反解成射线，不需要
 * OpenCV 的 remap 预矫正——既省一次重采样，也保留边缘视场。虚拟针孔由
 * @c pinholeScale 在配置里控制，只影响喂给后端的那一层。
 *
 * 用法: 6_tumvi <序列目录> [选项]
 *   --config FILE         Lua 配置（默认 config/tum_vi.lua）
 *   --out FILE.tum        轨迹输出路径
 *   --start-frame N       起始帧
 *   --max-frames N        最多处理多少帧（0 = 全部）
 *   --stride N            每隔多少帧取一帧
 *   --max-features N      每帧特征数上限
 *   --max-duration S      最长回放时长（秒）
 *   --max-time-diff S     真值时间关联阈值（默认 0.02）
 *   --no-show / --show    实时窗口开关
 *   --inspect             只打印数据摘要
 */

#include "app/replay.hpp"
#include "app/trajectory_eval.hpp"
#include "config/lua_config.hpp"
#include "domain/camera_intrinsics.hpp"
#include "domain/config.hpp"
#include "domain/types.hpp"
#include "logger.hpp"
#include "sensor/mav0_dataset.hpp"
#include "viz/replay_observer.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <optional>
#include <string>
#include <vector>

namespace
{

    using myslam::dataset::ImuRecord;
    using myslam::dataset::Mav0Sequence;
    using myslam::domain::GroundTruthPose;

    /**
     * @brief Mav0Sequence → 顺序回放源
     *
     * 这里**不做图像预矫正**：equidistant 模型自己消费原始像素。16 位灰度
     * PNG 由 OpenCV 按 @c IMREAD_GRAYSCALE 线性缩放到 8 位（内部即 >>8），
     * 保持相对亮度关系。
     */
    class Mav0ReplaySource final : public myslam::dataset::IReplaySource
    {
    public:
        explicit Mav0ReplaySource(const Mav0Sequence &sequence)
            : sequence_(sequence)
        {
        }

        [[nodiscard]] const std::vector<double> &stamps() const override { return sequence_.stamps(); }
        [[nodiscard]] const std::vector<ImuRecord> &imu() const override { return sequence_.imu(); }

        [[nodiscard]] cv::Mat loadGray(std::size_t frameIndex) const override
        {
            return cv::imread(sequence_.imagePath(frameIndex), cv::IMREAD_GRAYSCALE);
        }

    private:
        const Mav0Sequence &sequence_;
    };

    void printUsage()
    {
        std::fprintf(stderr, "用法: 6_tumvi <序列目录> [选项]\n"
                             "  --config FILE       Lua 配置（默认 config/tum_vi.lua）\n"
                             "  --out FILE.tum      轨迹输出路径\n"
                             "  --start-frame N     起始帧\n"
                             "  --max-frames N      最多处理帧数（0 = 全部）\n"
                             "  --stride N          帧间隔\n"
                             "  --max-features N    每帧特征数上限\n"
                             "  --max-duration S    最长回放时长（秒）\n"
                             "  --max-time-diff S   真值关联阈值（默认 0.02）\n"
                             "  --no-show / --show  实时窗口开关\n"
                             "  --video FILE        把画面编码写入视频（无需 DISPLAY）\n"
                             "  --video-fps N       视频帧率\n"
                             "  --inspect           只打印数据摘要\n");
    }

    void inspect(const Mav0Sequence &sequence)
    {
        std::printf("\n================ mav0 数据体检 ================\n");
        std::printf("序列目录   : %s\n", sequence.root().string().c_str());
        std::printf("mav0 目录  : %s\n", sequence.mav0Dir().string().c_str());
        std::printf("图像       : %zu 帧, %.2f s, %.2f Hz\n", sequence.size(),
                    sequence.stamps().empty() ? 0.0 : sequence.stamps().back() - sequence.stamps().front(),
                    sequence.estimateCameraRate());
        std::printf("IMU        : %zu 条, %.2f Hz\n", sequence.imu().size(), sequence.estimateImuRate());
        std::printf("真值       : %zu 条\n", sequence.groundTruth().size());
        std::printf("IMU 性质   : %s\n", sequence.imuSyntheticGyro() ? "gyro 由真值差分合成" : "真实陀螺仪测量");
        if (!sequence.imu().empty())
        {
            const auto &first = sequence.imu().front();
            std::printf("首条 IMU   : |gyro|=%.4f rad/s  |accel|=%.3f m/s^2\n", first.gyro.norm(), first.accel.norm());
        }
        if (!sequence.groundTruth().empty())
        {
            double path = 0.0;
            const auto &gt = sequence.groundTruth();
            for (std::size_t i = 1; i < gt.size(); ++i)
            {
                path += (gt[i].position - gt[i - 1].position).norm();
            }
            std::printf("真值路径   : %.2f m（%zu 点）\n", path, gt.size());
        }
        std::printf("===============================================\n\n");
    }

} // namespace

int main(int argc, char **argv)
{
    if (argc < 2)
    {
        printUsage();
        return 2;
    }

    std::filesystem::path sequencePath;
    std::filesystem::path configPath = "config/tum_vi.lua";
    std::filesystem::path outTum;
    int startFrame = 0;
    int maxFrames = 0;
    int stride = 0;
    int maxFeatures = 0;
    double maxDuration = 0.0;
    double maxTimeDiff = 0.02;
    std::optional<bool> forceShow;
    std::string videoPath;
    int videoFps = -1;
    bool doInspect = false;

    for (int i = 1; i < argc; ++i)
    {
        const std::string arg(argv[i]);
        const auto needValue = [&](const char *name) -> const char *
        {
            if (i + 1 >= argc)
            {
                std::fprintf(stderr, "[error] %s 缺少参数值\n", name);
                std::exit(2);
            }
            return argv[++i];
        };

        if (arg == "--config")
        {
            configPath = needValue("--config");
        }
        else if (arg == "--out")
        {
            outTum = needValue("--out");
        }
        else if (arg == "--start-frame")
        {
            startFrame = std::atoi(needValue("--start-frame"));
        }
        else if (arg == "--max-frames")
        {
            maxFrames = std::atoi(needValue("--max-frames"));
        }
        else if (arg == "--stride")
        {
            stride = std::atoi(needValue("--stride"));
        }
        else if (arg == "--max-features")
        {
            maxFeatures = std::atoi(needValue("--max-features"));
        }
        else if (arg == "--max-duration")
        {
            maxDuration = std::atof(needValue("--max-duration"));
        }
        else if (arg == "--max-time-diff")
        {
            maxTimeDiff = std::atof(needValue("--max-time-diff"));
        }
        else if (arg == "--show")
        {
            forceShow = true;
        }
        else if (arg == "--no-show")
        {
            forceShow = false;
        }
        else if (arg == "--video")
        {
            videoPath = needValue("--video");
        }
        else if (arg == "--video-fps")
        {
            videoFps = std::atoi(needValue("--video-fps"));
        }
        else if (arg == "--inspect")
        {
            doInspect = true;
        }
        else if (arg == "-h" || arg == "--help")
        {
            printUsage();
            return 0;
        }
        else if (!arg.empty() && arg.front() == '-')
        {
            std::fprintf(stderr, "[error] 未知参数: %s\n", arg.c_str());
            printUsage();
            return 2;
        }
        else if (sequencePath.empty())
        {
            sequencePath = arg;
        }
        else
        {
            std::fprintf(stderr, "[error] 只能指定一个序列目录\n");
            return 2;
        }
    }

    if (sequencePath.empty())
    {
        printUsage();
        return 2;
    }

    Mav0Sequence sequence(sequencePath);
    if (const auto rc = sequence.load(); !rc)
    {
        std::fprintf(stderr, "[error] %s\n", rc.error().message.c_str());
        return 1;
    }
    if (sequence.size() == 0 || sequence.imu().empty())
    {
        std::fprintf(stderr, "[error] 序列没有图像或 IMU\n");
        return 1;
    }
    if (doInspect)
    {
        inspect(sequence);
        return 0;
    }

    // ---------------------------------------------------------------------
    // Lua 配置
    // ---------------------------------------------------------------------
    myslam::config::ProjectConfig project;
    if (!std::filesystem::is_regular_file(configPath))
    {
        std::fprintf(stderr, "[error] 找不到配置文件: %s\n", configPath.string().c_str());
        return 1;
    }
    if (const auto loaded = myslam::config::load(configPath, project, /*applyLogging=*/false); !loaded)
    {
        std::fprintf(stderr, "[error] 配置加载失败: %s\n", loaded.error().message.c_str());
        return 1;
    }

    myslam::camera::CameraIntrinsics intrinsics = project.intrinsics;
    (void)intrinsics.normalizeForModel();
    if (!intrinsics.isValid())
    {
        std::fprintf(stderr, "[error] 内参非法（fx/fy/画幅/pinholeScale）\n");
        return 1;
    }
    if (intrinsics.imageWidth != 0 && static_cast<std::size_t>(intrinsics.imageWidth) != 0)
    {
        // 画幅由配置决定；这里只提示不一致，不强制覆盖（TUM VI 有 512 与 1024 两版）
        mylog::info("[配置] 按配置内参 {}x{} 运行", intrinsics.imageWidth, intrinsics.imageHeight);
    }

    myslam::domain::PipelineConfig vioConfig = project.vio;
    vioConfig.camera.intrinsics = intrinsics;

    myslam::dataset::DatasetRunConfig runConfig = project.replay;
    if (!outTum.empty())
    {
        runConfig.outputTum = outTum;
    }
    runConfig.plyPath.clear();
    runConfig.startFrame = startFrame >= 0 ? startFrame : 0;
    runConfig.maxFrames = maxFrames >= 0 ? maxFrames : 0;
    runConfig.maxDuration = maxDuration >= 0.0 ? maxDuration : 0.0;
    if (stride > 0)
    {
        runConfig.stride = stride;
    }
    if (maxFeatures > 0)
    {
        runConfig.maxFeatures = maxFeatures;
    }
    if (forceShow)
    {
        runConfig.viz.showWindow = *forceShow;
    }
    if (!videoPath.empty())
    {
        runConfig.viz.videoPath = videoPath;
    }
    if (videoFps > 0)
    {
        runConfig.viz.videoFps = videoFps;
    }
    if (runConfig.viz.showWindow && runConfig.viz.playbackRate <= 0.0)
    {
        runConfig.viz.playbackRate = 1.0;
    }
    if (runConfig.viz.videoFps <= 0)
    {
        const double rate = sequence.estimateCameraRate();
        if (rate > 0.0)
        {
            runConfig.viz.videoFps = static_cast<int>(std::lround(rate));
        }
    }
    if (runConfig.outputTum.empty())
    {
        runConfig.outputTum = std::filesystem::path(sequence.root().filename().string() + ".tum");
    }
    if (const auto parent = runConfig.outputTum.parent_path(); !parent.empty())
    {
        std::error_code ec;
        std::filesystem::create_directories(parent, ec);
    }

    std::printf("序列         : %s\n", sequence.root().string().c_str());
    std::printf("图像         : %zu 帧, %.2f Hz\n", sequence.size(), sequence.estimateCameraRate());
    std::printf("IMU          : %zu 条, %.2f Hz（真实陀螺仪）\n", sequence.imu().size(), sequence.estimateImuRate());
    std::printf("真值         : %zu 条（用于 ATE）\n", sequence.groundTruth().size());
    std::printf("内参         : %s  fx=%.2f fy=%.2f cx=%.2f cy=%.2f  %dx%d  scale=%.2f\n",
                std::string(myslam::camera::cameraModelName(intrinsics.model)).c_str(), intrinsics.fx, intrinsics.fy,
                intrinsics.cx, intrinsics.cy, intrinsics.imageWidth, intrinsics.imageHeight, intrinsics.pinholeScale);
    std::printf("估计器       : %s\n", vioConfig.estimator.name.c_str());

    const Mav0ReplaySource source(sequence);
    std::unique_ptr<myslam::vio::IRunObserver> observer;
    if (runConfig.viz.showWindow || !runConfig.viz.videoPath.empty())
    {
        myslam::vio::VioPipeline probe(vioConfig);
        // 传 vioConfig 才能拿到真实的相机-IMU 外参：反投影稠密深度时
        // body 位姿必须复合它才能变成相机位姿，用默认外参会让点云整体歪掉。
        observer = std::make_unique<myslam::viz::ReplayObserver>(runConfig.viz, intrinsics, probe.observationModel(),
                                                                 sequence.groundTruth(), &vioConfig);
    }

    myslam::dataset::ReplayRunner runner(vioConfig, intrinsics, runConfig, std::move(observer),
                                         project.system.timingCsvPath);
    const myslam::dataset::DatasetRunReport report = runner.run(source);

    std::printf("\n===== 回放结果 =====\n");
    std::printf("处理帧 %zu  关键帧 %zu  轨迹点 %zu  IMU 样本 %zu\n", report.framesProcessed, report.keyframes,
                report.trajectorySamples, report.imuSamples);
    std::printf("初始化 %s  回放时长 %.1f s  墙钟 %.1f s\n", report.initialized ? "成功" : "未完成",
                report.durationSeconds, report.elapsedSeconds);
    if (report.segments > 1)
    {
        std::printf("流水线重建 %zu 次（段边界接续，段内独立累积漂移）\n", report.resets);
    }

    // ---------------------------------------------------------------------
    // ATE / RPE
    // ---------------------------------------------------------------------
    if (!runConfig.outputTum.empty())
    {
        std::printf("轨迹已写入 %s\n", runConfig.outputTum.string().c_str());
        const auto track = myslam::app::loadTumTrajectory(runConfig.outputTum);
        if (!track)
        {
            std::printf("[评估] 无法读取轨迹: %s\n", track.error().c_str());
        }
        else if (track->size() < 3)
        {
            std::printf("[评估] 轨迹点不足 3 个，跳过 ATE\n");
        }
        else if (sequence.groundTruth().size() < 3)
        {
            std::printf("[评估] 序列无真值，跳过 ATE\n");
        }
        else
        {
            const std::string label = runConfig.outputTum.stem().string();
            const myslam::app::AteMetrics ate = myslam::app::evaluateAte(*track, sequence.groundTruth(), maxTimeDiff);
            std::printf("\n===== 绝对轨迹误差（SE3 对齐，无尺度）=====\n");
            std::printf("关联点对 %zu / %zu（阈值 %.3f s）\n", ate.matched, track->size(), maxTimeDiff);
            if (ate.matched < 3)
            {
                std::printf("关联不足，无法计算 ATE\n");
            }
            else
            {
                std::printf("RMSE %.3f m   中位数 %.3f m   均值 %.3f m   最大 %.3f m\n", ate.rmse, ate.median, ate.mean,
                            ate.max);
                if (ate.rotationSamples > 0)
                {
                    std::printf("旋转 RMSE %.3f°   最大 %.3f°（%zu 个样本）\n", ate.rotationRmse, ate.rotationMax,
                                ate.rotationSamples);
                }
                const myslam::app::RpeMetrics rpe =
                    myslam::app::evaluateRpe(*track, sequence.groundTruth(), maxTimeDiff, 1.0);
                if (rpe.pairs > 0)
                {
                    std::printf("\n===== 相对位姿误差（段长 %.2f m）=====\n", rpe.segmentLength);
                    std::printf("有效段数 %zu   RMSE %.4f m   均值 %.4f m   最大 %.4f m\n", rpe.pairs, rpe.rmse,
                                rpe.mean, rpe.max);
                    if (rpe.rotationPairs > 0)
                    {
                        std::printf("相对旋转 RMSE %.3f°   最大 %.3f°（%zu 段）\n", rpe.rotationRmse, rpe.rotationMax,
                                    rpe.rotationPairs);
                    }
                }
                std::printf("\n%s", std::string(myslam::app::markdownHeader()).c_str());
                std::printf("%s", myslam::app::toMarkdownRow(label, ate, rpe).c_str());
            }
        }
    }

    return report.initialized ? 0 : 1;
}
