#pragma once

/**
 * @file replay.hpp
 * @brief 真实记录回放：IMU 时间同步、断档检测、特征提取与轨迹导出。
 *
 * @par 与 benchmark 的分界
 *
 * 真实记录没有真值，本类不做 RMSE 评估，只统计处理规模与状态。
 *
 * @par 时间同步已经迁出
 *
 * 重构前零阶保持、断档检测与积分截断手写在主循环里，无法单测。现在它们
 * 属于 @c domain::TimeSynchronizer；本类只负责把样本推给它、按结果驱动
 * 流水线。断档时丢弃本批切片并重建段——绝不把跨断层的积分送进估计器。
 */

#include "adapters/gtsam/pose_graph.hpp"
#include "adapters/register_builtin.hpp"
#include "app/loop_closure.hpp"
#include "app/run_observer.hpp"
#include "app/trajectory_eval.hpp"
#include "common/config_summary.hpp"
#include "common/dataset_config.hpp"
#include "common/ply_export.hpp"
#include "domain/camera_model.hpp"
#include "domain/config.hpp"
#include "domain/ports.hpp"
#include "domain/pose_graph.hpp"
#include "domain/status.hpp"
#include "domain/time_synchronizer.hpp"
#include "domain/types.hpp"
#include "frontend/mei_tracker.hpp"
#include "frontend/orb_loop_detector.hpp"
#include "frontend/visual_initializer.hpp"
#include "logger.hpp"
#include "pipeline/pipeline.hpp"
#include "sensor/subt_dataset.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <opencv2/imgcodecs.hpp>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace myslam::dataset
{

    /**
     * @brief 顺序回放源接口：把「一段已录制的序列」抽象成回放器可消费的输入
     *
     * 回放管道按时间顺序遍历整段数据，需要「全部帧时间戳 + 全部 IMU + 按索引取灰度图」
     * 这三件事。它与 @c domain::ISensorSource 的查询式接口（@c imuAt / @c frameAt）
     * 语义不同：查询式接口无法表达单调推进，每帧都要重新二分查找。两者并存，
     * 各自服务于自己的消费方——批量回放走本接口，仿真/在线查询走 ISensorSource。
     *
     * 回放器因此不必认识任何具体的数据集布局：SubtSequence、rosbag2、TUM 或
     * 仿真导出的序列都可以实现本接口。
     */
    class IReplaySource
    {
    public:
        virtual ~IReplaySource() = default;

        /// 各帧相对时间戳（秒，升序）
        [[nodiscard]] virtual const std::vector<double> &stamps() const = 0;

        /// 全部 IMU 记录（按时间升序，时间已相对化）
        [[nodiscard]] virtual const std::vector<ImuRecord> &imu() const = 0;

        /// 读取第 frameIndex 帧并转成 8 位灰度图；失败返回空 Mat
        [[nodiscard]] virtual cv::Mat loadGray(std::size_t frameIndex) const = 0;
    };

    /**
     * @brief SubtSequence 的默认回放适配：保留原有「路径 + imread」行为
     */
    struct SubtSequenceSource final : IReplaySource
    {
        explicit SubtSequenceSource(const SubtSequence &sequence)
            : sequence(sequence)
        {
        }

        [[nodiscard]] const std::vector<double> &stamps() const override { return sequence.stamps(); }
        [[nodiscard]] const std::vector<ImuRecord> &imu() const override { return sequence.imu(); }
        [[nodiscard]] cv::Mat loadGray(std::size_t frameIndex) const override
        {
            return cv::imread(sequence.imagePath(frameIndex), cv::IMREAD_GRAYSCALE);
        }

        const SubtSequence &sequence;
    };

    /**
     * @brief 数据集回放器
     */
    /**
     * @brief 按配置构造动态初始化器
     *
     * 只在 @c initialization.dynamicEnabled 时返回实现：回放路径已经链接了
     * OpenCV，注入它的代价只是多一个对象；但默认关闭，因为静止初始化只要
     * 成立就更准。
     *
     * 放在命名空间作用域而不是 @c run() 内部：@c Segment 是 run() 的局部
     * 结构体，C++ 不允许在函数体内定义函数，helper 必须在这一层。
     */
    [[nodiscard]] inline std::unique_ptr<domain::IDynamicInitializer>
    makeDynamicInitializer(const domain::PipelineConfig &config, const MeiIntrinsics &intrinsics)
    {
        if (!config.initialization.dynamicEnabled)
        {
            return nullptr;
        }
        return std::make_unique<vio::VisualImuInitializer>(config.initialization, config.imu, intrinsics,
                                                           config.camera.bodyPSensor.orientation);
    }

    class ReplayRunner
    {
    public:
        /**
         * 不接收 @c domain::SystemConfig：相机步长、运行时长与验收门限都描述
         * 仿真与打分，回放由序列时间戳驱动，一个都不读。此前它被存成成员却
         * 从未使用，属于"看起来依赖"而非真实依赖。
         */
        /**
         * @param timingCsvPath 分段耗时 CSV 的落盘路径；空表示只写日志。
         *        排在 @c factory 之前是刻意的：所有入口都需要它，而注入工厂
         *        只在测试里用。反过来排会让每个入口都得显式写一个 `{}` 占位，
         *        而「因为要写占位符所以干脆不传」正是它此前从未生效的原因。
         */
        ReplayRunner(const domain::PipelineConfig &config, const MeiIntrinsics &intrinsics,
                     const DatasetRunConfig &runConfig, std::unique_ptr<vio::IRunObserver> observer = nullptr,
                     std::string timingCsvPath = {}, domain::EstimatorFactory factory = {})
            : config_(config),
              // 初始化顺序与成员声明一致（config_ → timingCsvPath_ → intrinsics_
              // → runConfig_ → observer_ → factory_），否则 -Wreorder。
              timingCsvPath_(std::move(timingCsvPath)),
              intrinsics_(intrinsics),
              runConfig_(runConfig),
              observer_(std::move(observer)),
              factory_(std::move(factory))
        {
            adapters::registerBuiltinEstimators();
        }

        DatasetRunReport run(const SubtSequence &sequence)
        {
            const SubtSequenceSource source(sequence);
            return run(source);
        }

        /**
         * @brief 回放任意实现 @c IReplaySource 的序列
         */
        DatasetRunReport run(const IReplaySource &source)
        {
            const auto wallStart = std::chrono::steady_clock::now();

            /**
             * @brief 一段连续可积分的回放会话
             */
            struct Segment
            {
                Segment(const domain::PipelineConfig &config, const MeiIntrinsics &intrinsics, int maxFeatures,
                        const domain::EstimatorFactory &factory, const std::shared_ptr<domain::IPoseGraph> &poseGraph)
                    : pipeline(config, factory, makeDynamicInitializer(config, intrinsics), poseGraph),
                      sync(config.imu),
                      tracker(intrinsics, domain::makeCameraModel(intrinsics), pipeline.observationModel(),
                              config.vision, maxFeatures)
                {
                    // 相机时间戳与 IMU 时间戳的固定偏移：由同步器统一扣除，
                    // 而不是在每个调用点手工加减（那样必然会漏掉某一条路径）。
                    sync.setTimeOffset(config.camera.timeOffsetSeconds);
                }

                vio::VioPipeline pipeline;
                domain::TimeSynchronizer sync;
                vio::MeiFeatureTracker tracker;

                /// 观测模型由估计器声明，可视化也必须用它，否则右半画面
                /// 与特征点会处于两套像素语义
                [[nodiscard]] std::shared_ptr<const domain::ICameraModel> observationModel() const
                {
                    return pipeline.observationModel();
                }
            };

            domain::KeyframeId keyframeId = 0;

            // 位姿图跨段存活：一段丢失重建后，新流水线接着往同一张图里写。
            // 每段各建一张图会让「长期轨迹」只剩最后一段，多地图就退化成了
            // 多次互不相干的单地图运行。
            const std::shared_ptr<domain::IPoseGraph> poseGraph =
                config_.map.poseGraphEnabled ? std::make_shared<adapters::GtsamPoseGraph>() : nullptr;

            std::optional<Segment> segment;
            segment.emplace(config_, intrinsics_, runConfig_.maxFeatures, factory_, poseGraph);

            // 在线回环检测器：**跨段保留**索引。
            //
            // 段重建只更换估计器与坐标系，图像内容与外观索引仍然有效；
            // 跨地图的候选由检测器内部的 map 过滤挡掉，不会把两个坐标系的
            // 位姿混进同一条边。检测器需要 OpenCV，因此只在回放入口可用。
            std::unique_ptr<frontend::OrbLoopDetector> loopDetector;
            if (config_.loopClosure.enabled && poseGraph)
            {
                const frontend::LoopDetectorConfig detectorConfig =
                    frontend::makeLoopDetectorConfig(config_.loopClosure);
                loopDetector = std::make_unique<frontend::OrbLoopDetector>(domain::makeCameraModel(intrinsics_),
                                                                           config_.camera.bodyPSensor, detectorConfig);
                mylog::info("[回环] 在线检测已启用：半径 {:.1f}m，时间隔断 {:.1f}s，内点下限 {}，单帧最多 {} 条",
                            detectorConfig.searchRadiusMeters, detectorConfig.minTimeGapSeconds,
                            detectorConfig.minInliers, config_.loopClosure.maxConstraints);
            }
            else if (config_.loopClosure.enabled)
            {
                mylog::warn("[回环] 配置要求在线检测，但位姿图未启用/未注入；回环约束无处可写，已跳过");
            }

            std::ofstream tum;
            if (!runConfig_.outputTum.empty())
            {
                tum.open(runConfig_.outputTum);
                if (!tum)
                {
                    mylog::warn("无法写入轨迹文件: {}", runConfig_.outputTum.string());
                }
            }

            DatasetRunReport report;

            /**
             * @brief 成功产出位姿的关键帧记录
             *
             * 回放的 TUM 是流式逐帧写的，而位姿图修正发生在之后。回放结束时
             * 用这些记录把已被修正的位姿重写回文件，主输出才是闭环后的轨迹，
             * 而不是只修了内部容器、文件仍是原始漂移轨迹。
             */
            struct TrajectoryPoint
            {
                double timestamp{0.0};
                domain::MapId map{0};
                domain::KeyframeId keyframeId{0};
                domain::Pose pose{};
                std::size_t segment{0};
            };
            std::vector<TrajectoryPoint> trajectoryPoints;

            // 在线回环：把一个成功关键帧索引进外观索引，并把验证通过的约束
            // 写回位姿图、立即优化。约束的 relative 语义与 PoseGraphEdge 一致
            // （from.pose^-1 * to.pose），可直接写入，无需再换算。
            auto detectLoopClosure =
                [&](const cv::Mat &gray, domain::KeyframeId id, double timestamp, const domain::Pose &pose)
            {
                if (!loopDetector || !poseGraph)
                {
                    return;
                }
                const domain::MapId mapId = segment->pipeline.mapInfo().activeMap;
                const std::size_t mapPoints = loopDetector->addKeyframe(gray, id, mapId, timestamp, pose);
                if (mapPoints == 0)
                {
                    // 该帧无法提供 3D 地图点，既不能作为回环目标，也无力验证
                    // 别人；计数保留在内层统计里，这里只留一行可追溯的痕迹。
                    mylog::debug("[回环] 关键帧 #{} 三角化未产出地图点，跳过检索", id);
                    return;
                }
                for (const frontend::LoopConstraint &loop : loopDetector->query(config_.loopClosure.maxConstraints))
                {
                    const domain::PoseGraphEdge edge = app::makeLoopEdge(loop, mapId, *loopDetector);
                    if (!poseGraph->addEdge(edge))
                    {
                        // 跨地图或重复边：必须计数，否则「没有回环」与「回环
                        // 写不进去」在日志里是同一个样子。
                        ++report.loopEdgesRejected;
                        mylog::warn("[回环] 闭环 #{} → #{} 无法写入位姿图（跨地图或重复边），已丢弃", loop.from,
                                    loop.to);
                        continue;
                    }
                    ++report.loopsAccepted;
                    mylog::info("[回环] 采纳闭环 #{} → #{}（内点 {}），已写入位姿图", loop.from, loop.to, loop.inliers);
                    // 优化覆盖全历史，是唯一「随序列增长」的开销，单独计时。
                    const auto optimizeStart = std::chrono::steady_clock::now();
                    const bool corrected = poseGraph->optimize();
                    report.loopOptimizeSeconds +=
                        std::chrono::duration<double>(std::chrono::steady_clock::now() - optimizeStart).count();
                    ++report.loopOptimizations;
                    if (corrected)
                    {
                        ++report.loopsCorrected;
                        mylog::info("[回环] 位姿图已用该约束修正历史位姿（{} 节点，{} 边）", poseGraph->nodes().size(),
                                    poseGraph->edgeCount());
                    }
                }
            };

            if (!segment->pipeline.valid())
            {
                // 装配失败（未知估计器名、模型不支持）时套用整套序列毫无意义：
                // 每帧只会重复一条「观测模型为空」然后静默推进时间轴。
                mylog::error("[回放] 流水线装配失败，终止回放: {}", segment->pipeline.error());
                return report;
            }

            report.segments = 1;
            const bool rendering = observer_ != nullptr && observer_->active();

            // 回放入口没有 SystemConfig：时长由序列决定，传默认值会打印出
            // 「时长=5s」这种与事实不符的数字。因此不输出运行时段。
            {
                for (const auto &line : common::summarizeConfigLines(config_, std::nullopt))
                {
                    mylog::info("[生效配置] {}", line);
                }
            }
            std::vector<domain::Vec3> exportedLandmarks;
            std::vector<domain::Vec3> exportedTrajectory;

            auto accumulatePoints =
                [](const Segment &current, std::vector<domain::Vec3> &landmarks, std::vector<domain::Vec3> &trajectory)
            {
                const domain::EstimateSnapshot snapshot = current.pipeline.snapshot();
                for (const domain::LandmarkEstimate &landmark : snapshot.landmarks)
                {
                    landmarks.push_back(landmark.position);
                }
                for (const domain::KeyframeState &keyframe : snapshot.keyframes)
                {
                    trajectory.push_back(keyframe.pose.position);
                }
            };

            /// @return false 表示重建失败，调用方应终止回放
            auto restartSegment = [&](double cameraTime) -> bool
            {
                accumulatePoints(*segment, exportedLandmarks, exportedTrajectory);
                // emplace 会销毁旧 segment：它的耗时统计必须先并入总账，
                // 否则多段回放只留下最后一段的数字。
                accumulatedTimings_.merge(segment->pipeline.timings());
                // emplace 会销毁旧 segment，必须先把终态取出来。只有真正跟踪过
                // 的段才有可继承的先验；初始化未完成的段回到从原点重来的行为。
                std::optional<domain::KinematicState> previousState;
                if (segment->pipeline.state() == domain::SystemState::TRACKING_OK)
                {
                    previousState = segment->pipeline.latestState();
                }
                // 新段的流水线从 mapInfo 的默认值（activeMap = 0）开始。
                // 这里必须显式决定它属于哪一代：
                //   - 有终态可接续 → 坐标系连续，继承上一段的地图号，
                //     否则段边界的共视边会因两端不属于同一 map 而被拒绝；
                //   - 没有终态（从原点重来）→ 坐标系作废，必须递增世代号，
                //     否则两套互不相关的坐标系会被位姿图当成同一张图，
                //     相对位姿全部错配，位置识别的跨地图过滤也同时失效。
                const domain::MapId previousMap = segment->pipeline.mapInfo().activeMap;
                // 位姿图跨段共享：上面那个 poseGraph 变量必须传进去，
                // 否则每段各建一张图，长期轨迹只剩最后一段。
                segment.emplace(config_, intrinsics_, runConfig_.maxFeatures, factory_, poseGraph);
                if (!segment->pipeline.valid())
                {
                    mylog::error("[回放] 重建后的流水线无效，终止回放: {}", segment->pipeline.error());
                    return false;
                }
                const domain::MapId nextMap = vio::generationAfterRebuild(previousMap, previousState.has_value());
                if (previousState)
                {
                    segment->pipeline.inheritMapGeneration(nextMap, /*hasAnchor=*/true);
                }
                else
                {
                    // 新流水线的 activeMap 默认是 0，直接调用 beginNewMapGeneration()
                    // 只会得到 1，与上一段无关：两次「无终态重建」会把两套互不相关的
                    // 坐标系都命名成 map 1，位姿图的 (map,id) 键与跨地图过滤同时失效。
                    // 世代号必须由上一段单调递增（generationAfterRebuild 统一了这条规则）。
                    segment->pipeline.inheritMapGeneration(nextMap, /*hasAnchor=*/false);
                }
                // 新段从断裂处继续，而不是回到原点：否则轨迹在段边界跳回
                // (0,0,0)，导出的 TUM 与点云都不是一条连续轨迹。
                if (previousState)
                {
                    segment->pipeline.setInitialStateHint(*previousState);
                    mylog::info("[回放] 新段从上一段终态继续: t=({:.3f}, {:.3f}, {:.3f})",
                                previousState->pose.position.x(), previousState->pose.position.y(),
                                previousState->pose.position.z());
                }
                // 必须传原始相机时刻：同步器内部扣除 timeOffsetSeconds。
                segment->sync.resetToCameraTime(cameraTime);
                ++report.resets;
                ++report.segments;
                writeTumSegment(tum, report.segments, cameraTime);
                return true;
            };

            const auto &stamps = source.stamps();
            const auto &imu = source.imu();
            const std::size_t firstFrame =
                runConfig_.startFrame > 0 ? static_cast<std::size_t>(runConfig_.startFrame) : 0;

            std::size_t imuCursor = 0;
            if (firstFrame < stamps.size())
            {
                // 从**对齐后**的首帧时刻定位：offset > 0 时所需样本落在相机时刻之前，
                // 用原始时刻做上界会把它们全部跳过，缓冲前沿永远追不上截断点。
                const double startAligned =
                    segment->sync.alignedTimeOf(stamps[firstFrame] + config_.camera.exposureSeconds * 0.5);
                auto it = std::upper_bound(imu.cbegin(), imu.cend(), startAligned,
                                           [](double t, const ImuRecord &record) { return t < record.timestamp; });
                if (it != imu.cbegin())
                {
                    --it;
                }
                imuCursor = static_cast<std::size_t>(it - imu.cbegin());
            }

            double lastProcessedTime = 0.0;

            for (std::size_t frameIndex = firstFrame; frameIndex < stamps.size(); frameIndex += stride())
            {
                if (runConfig_.maxFrames > 0 &&
                    report.framesProcessed >= static_cast<std::size_t>(runConfig_.maxFrames))
                {
                    break;
                }
                // 图像内容对应曝光中点：触发时刻 + exposure/2。默认
                // exposureSeconds = 0 时与旧行为一致。
                const double cameraTime = stamps[frameIndex] + config_.camera.exposureSeconds * 0.5;
                if (runConfig_.maxDuration > 0.0 && cameraTime - stamps.front() > runConfig_.maxDuration)
                {
                    break;
                }

                // 推样本上界取**对齐后**的相机时刻：advanceTo() 截断到那里。
                // 只用原始 cameraTime 会让 offset ≠ 0 时缓冲覆盖不到截断点
                // （offset > 0 前沿落后、offset < 0 永远到不了），两侧都会静默丢积分。
                const double pushUntil = segment->sync.alignedTimeOf(cameraTime);
                while (imuCursor < imu.size() && imu[imuCursor].timestamp <= pushUntil)
                {
                    segment->sync.push(
                        domain::ImuSample{imu[imuCursor].timestamp, imu[imuCursor].accel, imu[imuCursor].gyro});
                    ++imuCursor;
                }

                const domain::SyncResult synced = segment->sync.advanceTo(cameraTime);
                if (synced.gapDetected)
                {
                    mylog::warn("[回放] IMU 断档 {:.3f}s (t={:.4f}s)，重建流水线并重新初始化（第 {} 段）",
                                synced.gapSeconds, cameraTime, report.segments + 1);
                    if (!restartSegment(cameraTime))
                    {
                        break;
                    }
                }
                else
                {
                    for (const domain::ImuSlice &slice : synced.slices)
                    {
                        segment->pipeline.feedImu(slice);
                        ++report.imuSamples;
                    }
                }

                cv::Mat gray = source.loadGray(frameIndex);
                if (gray.empty())
                {
                    mylog::warn("图像读取失败，跳过第 {} 帧（回放源）", frameIndex);
                    continue;
                }
                if (gray.cols != intrinsics_.imageWidth || gray.rows != intrinsics_.imageHeight)
                {
                    mylog::error("[回放] 图像尺寸 {}x{} 与配置的 {}x{} 不一致，终止回放", gray.cols, gray.rows,
                                 intrinsics_.imageWidth, intrinsics_.imageHeight);
                    report.durationSeconds = cameraTime - stamps.front();
                    report.elapsedSeconds =
                        std::chrono::duration<double>(std::chrono::steady_clock::now() - wallStart).count();
                    return report;
                }

                domain::ImageView imageView;
                imageView.data = gray.data;
                imageView.width = gray.cols;
                imageView.height = gray.rows;
                imageView.stride = static_cast<int>(gray.step);
                imageView.format = domain::PixelFormat::GRAY8;

                domain::Frame frame;
                frame.index = static_cast<int>(frameIndex);
                frame.timestamp = cameraTime;
                frame.image = imageView;
                if (!segment->tracker.extract(imageView, static_cast<int>(frameIndex), cameraTime, frame.observations))
                {
                    mylog::warn("[回放] 第 {} 帧特征提取失败，跳过", frameIndex);
                    continue;
                }

                ++report.framesProcessed;
                lastProcessedTime = cameraTime;

                if (rendering)
                {
                    vio::FrameObservation observation;
                    observation.frameIndex = frameIndex;
                    observation.cameraTime = cameraTime;
                    observation.gray = &gray;
                    observation.frame = &frame;
                    observation.stateName = domain::systemStateName(segment->pipeline.state());
                    observation.imuSamples = report.imuSamples;
                    observation.resets = report.resets;
                    observation.keyframeId = keyframeId;

                    // 三维视图需要当前地图。快照在这里取一次：它是上一帧末尾的状态，
                    // 对实时显示而言滞后一帧不可见；但如果不给，3D 面板只能一直空着。
                    // 代价是每帧一次 vector 拷贝，故只在真正跟踪后取。
                    domain::EstimateSnapshot frameSnapshot;
                    if (segment->pipeline.tracking())
                    {
                        frameSnapshot = segment->pipeline.snapshot();
                        observation.snapshot = &frameSnapshot;
                    }

                    observer_->onFrame(observation);
                    if (observer_->quitRequested())
                    {
                        break;
                    }
                }

                if (!segment->pipeline.tracking())
                {
                    const vio::InitOutcome init = segment->pipeline.stepInitialization(keyframeId, frame, cameraTime);
                    if (init.aligned)
                    {
                        mylog::info("[回放] 重力对齐完成{}，注入首帧先验",
                                    init.relaxed ? "（超时放宽为非静止对齐）" : "");
                    }
                    if (init.tracking && init.initialPose)
                    {
                        report.initialized = true;
                        writeTum(tum, cameraTime, *init.initialPose);
                        trajectoryPoints.push_back({cameraTime, segment->pipeline.mapInfo().activeMap, keyframeId,
                                                    *init.initialPose, report.segments});
                        ++report.trajectorySamples;
                        if (observer_)
                        {
                            observer_->onPose(*init.initialPose);
                        }
                        detectLoopClosure(gray, keyframeId, cameraTime, *init.initialPose);
                        ++keyframeId;
                    }
                    continue;
                }

                const vio::FrameOutcome outcome =
                    segment->pipeline.processFrame(keyframeId, frame, cameraTime, /*requireImuSinceLastKeyframe=*/true);

                if (outcome.kind == vio::FrameOutcome::Kind::KEYFRAME_FAILED)
                {
                    mylog::warn("[回放] 关键帧 #{} 优化失败 ({})，处置: {}", keyframeId, outcome.failureReason,
                                outcome.recovery == domain::RecoveryAction::RESET_PIPELINE ? "重建段"
                                                                                           : "估计器建议动作");
                    if (outcome.recovery == domain::RecoveryAction::RESET_PIPELINE)
                    {
                        if (!restartSegment(cameraTime))
                        {
                            break;
                        }
                    }
                    else
                    {
                        segment->pipeline.reset(outcome.recovery);
                    }
                    continue;
                }

                if (outcome.kind == vio::FrameOutcome::Kind::KEYFRAME_SKIPPED)
                {
                    mylog::debug("[回放] 跳过关键帧 #{} t={:.4f}s: 无可用 IMU 区间", keyframeId, cameraTime);
                    continue;
                }

                if (outcome.kind == vio::FrameOutcome::Kind::KEYFRAME_RECOVERED)
                {
                    mylog::warn("[回放] 关键帧 #{} 已由估计器局部恢复，本帧不出位姿（坐标保持连续）", keyframeId);
                    ++report.recoveredFrames;
                    continue;
                }

                if (outcome.producedPose())
                {
                    const domain::Pose pose = *outcome.pose;
                    writeTum(tum, cameraTime, pose);
                    trajectoryPoints.push_back(
                        {cameraTime, segment->pipeline.mapInfo().activeMap, keyframeId, pose, report.segments});
                    ++report.trajectorySamples;
                    if (observer_)
                    {
                        observer_->onPose(pose);
                    }
                    detectLoopClosure(gray, keyframeId, cameraTime, pose);
                    ++keyframeId;

                    // 视觉中断（变暗/遮挡）不应重建坐标系：下一帧图像依旧是黑的，
                    // 重建只会让坐标系反复归零。估计器用 recovery=NONE 表达这一点。
                    if (!outcome.health.isHealthy && outcome.health.degradation == domain::Degradation::VISUAL)
                    {
                        if (!report.visualOutageReported)
                        {
                            mylog::warn("[回放] 视觉观测中断 ({})，保持当前坐标系并等待恢复",
                                        outcome.health.alertMessage);
                            report.visualOutageReported = true;
                        }
                        ++report.visualOutageFrames;
                    }
                    else if (!outcome.health.isHealthy && outcome.recovery == domain::RecoveryAction::RESET_PIPELINE)
                    {
                        mylog::error("[回放] 惯性状态退化 ({}), 重置 VIO 系统", outcome.health.alertMessage);
                        if (!restartSegment(cameraTime))
                        {
                            break;
                        }
                    }
                }
                else if (!outcome.decision.isKeyframe)
                {
                    mylog::debug("[回放] 跳过非关键帧 #{}: {}", keyframeId, outcome.decision.reason);
                }
            }

            report.keyframes = static_cast<std::size_t>(keyframeId);

            // 位姿图节点位姿快照：轨迹重写与点云导出共用同一份。
            // 每帧都去遍历全图会让导出变成 O(n²)。
            std::map<std::pair<domain::MapId, domain::KeyframeId>, domain::Pose> corrected;
            if (poseGraph)
            {
                for (const domain::PoseGraphNode &node : poseGraph->nodes())
                {
                    corrected.emplace(std::pair{node.map, node.id}, node.pose);
                }
            }
            auto correctedPoseOf = [&corrected](domain::MapId map, domain::KeyframeId id) -> const domain::Pose *
            {
                const auto it = corrected.find({map, id});
                return it == corrected.end() ? nullptr : &it->second;
            };

            // 位姿图修正回写：流式写出的 TUM 还是估计器原始位姿。定期优化
            // 或回环优化改写了历史节点位姿之后，主输出必须跟着改，否则就会
            // 「回环跑过了，但轨迹还是漂的」。只有确实有节点被修正时才重写，
            // 避免每次回放都无谓地重写整份文件。
            if (poseGraph && !trajectoryPoints.empty() && tum.is_open())
            {
                bool changed = false;
                for (const TrajectoryPoint &point : trajectoryPoints)
                {
                    const auto it = corrected.find({point.map, point.keyframeId});
                    if (it != corrected.end() &&
                        ((it->second.position - point.pose.position).norm() > 1e-6 ||
                         it->second.orientation.angularDistance(point.pose.orientation) > 1e-6))
                    {
                        changed = true;
                        break;
                    }
                }
                if (changed)
                {
                    tum.close();
                    std::ofstream rewritten(runConfig_.outputTum, std::ios::trunc);
                    if (rewritten)
                    {
                        // 段边界注释与在线写出时一致：首段不写，后续段才分段。
                        std::size_t currentSegment = trajectoryPoints.front().segment;
                        for (const TrajectoryPoint &point : trajectoryPoints)
                        {
                            if (point.segment != currentSegment)
                            {
                                currentSegment = point.segment;
                                writeTumSegment(rewritten, currentSegment, point.timestamp);
                            }
                            const domain::Pose *correctedPose = correctedPoseOf(point.map, point.keyframeId);
                            writeTum(rewritten, point.timestamp, correctedPose ? *correctedPose : point.pose);
                        }
                        report.correctedTrajectory = true;
                        mylog::info("[回放] 轨迹已用位姿图修正后的位姿重写: {}（{} 个关键帧）",
                                    runConfig_.outputTum.string(), trajectoryPoints.size());
                    }
                    else
                    {
                        mylog::warn("[回放] 无法重写修正轨迹文件: {}", runConfig_.outputTum.string());
                    }
                }
            }
            const domain::EstimatorDiagnostics diagnostics = segment->pipeline.diagnostics();
            if (!runConfig_.plyPath.empty() && segment)
            {
                accumulatePoints(*segment, exportedLandmarks, exportedTrajectory);
                if (report.correctedTrajectory)
                {
                    // 路标活在估计器世界系，位姿图修正只改关键帧位姿，二者
                    // 之间没有可用的逐帧变换能同时套用。代之以修正后的轨迹
                    // 点重写，路标保持原位并在日志里说明——把两套坐标硬凑在
                    // 一个点云里，比明确告警更糟。
                    exportedTrajectory.clear();
                    exportedTrajectory.reserve(trajectoryPoints.size());
                    for (const TrajectoryPoint &point : trajectoryPoints)
                    {
                        const domain::Pose *correctedPose = correctedPoseOf(point.map, point.keyframeId);
                        exportedTrajectory.push_back((correctedPose ? *correctedPose : point.pose).position);
                    }
                    mylog::warn("点云轨迹已用修正后位姿重写；路标仍处于未修正的估计器世界系，"
                                "两者不再严格一致（回环只修正关键帧位姿）");
                }
                if (const auto written = io::writePly(runConfig_.plyPath, exportedLandmarks, exportedTrajectory);
                    written)
                {
                    mylog::info("点云已导出: {} ({} 个路标, {} 个轨迹点)", runConfig_.plyPath.string(),
                                exportedLandmarks.size(), exportedTrajectory.size());
                }
                else
                {
                    mylog::warn("点云导出失败: {}", written.error().message);
                }
            }

            report.durationSeconds =
                (stamps.empty() || lastProcessedTime <= stamps.front()) ? 0.0 : lastProcessedTime - stamps.front();
            report.elapsedSeconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - wallStart).count();

            mylog::info("================================================================================");
            if (segment.has_value())
            {
                accumulatedTimings_.merge(segment->pipeline.timings());
            }
            if (loopDetector)
            {
                report.loopIndexEvicted = loopDetector->evictedKeyframes();
                if (report.loopIndexEvicted > 0)
                {
                    mylog::warn("[回环] 索引超过上限，已淘汰最早的 {} 帧；更早的历史不再参与检索",
                                report.loopIndexEvicted);
                }
                // 回环不是「跑了就有结果」：必须能从日志区分「没有候选」
                // 与「候选被几何门控拒绝」，否则调参数只能靠猜。
                const frontend::OrbLoopDetector::RejectionStats &st = loopDetector->rejectionStats();
                mylog::info("[回环] 索引 {} 帧，验证 {} 次 → 匹配不足 {} / 内点不足 {} / 非有限 {} / "
                            "偏离VIO {} / 非重访 {} / 采纳 {}",
                            loopDetector->keyframeCount(), st.verified, st.tooFewMatches, st.lowInliers, st.nonFinite,
                            st.badCorrection, st.notCoincident, st.accepted);
                std::vector<int> histogram = st.inlierHistogram;
                if (!histogram.empty())
                {
                    std::sort(histogram.begin(), histogram.end());
                    const std::size_t n = histogram.size();
                    mylog::info("[回环] RANSAC 内点数 P50={} P90={} 最大={}（共 {} 次求解，门限 {}）", histogram[n / 2],
                                histogram[std::min(n - 1, n * 9 / 10)], histogram.back(), n,
                                config_.loopClosure.minInliers);
                }
            }
            writeTimings();
            mylog::info("📊 数据集回放完成: 处理 {} 帧, 关键帧 {}, IMU {} 条, 初始化 {}", report.framesProcessed,
                        report.keyframes, report.imuSamples, report.initialized ? "成功" : "未完成");
            mylog::info("   回放时长 {:.2f} s (序列总长 {:.2f} s), 墙钟耗时 {:.2f} s", report.durationSeconds,
                        stamps.empty() ? 0.0 : stamps.back() - stamps.front(), report.elapsedSeconds);
            if (report.visualOutageFrames > 0)
            {
                mylog::warn("   其中 {} 个关键帧处于视觉观测中断，坐标系未重建；该段轨迹由 IMU 维持",
                            report.visualOutageFrames);
                if (diagnostics.zuptCount > 0)
                {
                    mylog::warn("   零速更新生效 {} 次（视觉失明 + IMU 判静止时把速度约束为 0）",
                                diagnostics.zuptCount);
                }
            }
            if (report.recoveredFrames > 0)
            {
                mylog::warn("   其中 {} 个关键帧因线性系统不定而做了局部恢复：坐标系保持连续，但这些帧不产出新位姿",
                            report.recoveredFrames);
            }
            if (report.segments > 1)
            {
                mylog::warn("   流水线被重建 {} 次：段边界的位置/姿态由上段终态接续，不会跳回原点；", report.resets);
                mylog::warn("   但每段仍是独立初始化（零偏重估、路标重建），段内漂移各自累积，轨迹不是严格全局一致");
            }
            mylog::info("================================================================================");
            return report;
        }

    private:
        [[nodiscard]] int stride() const { return runConfig_.stride > 0 ? runConfig_.stride : 1; }

        static void writeTumSegment(std::ofstream &stream, std::size_t segment, double timestamp)
        {
            if (!stream.is_open())
            {
                return;
            }
            stream << "# segment " << segment << " begins at t=" << timestamp << " (独立初始化，起点接续上一段终态)"
                   << "\n";
        }

        static void writeTum(std::ofstream &stream, double timestamp, const domain::Pose &pose)
        {
            if (!stream.is_open())
            {
                return;
            }
            app::writeTumLine(stream, timestamp, pose);
        }

        /// 把分段耗时写到 CSV（空则不写）。失败只告警：计时是观测设施。
        void writeTimings() const
        {
            if (timingCsvPath_.empty() || accumulatedTimings_.empty())
            {
                return;
            }
            std::ofstream out(timingCsvPath_);
            if (!out)
            {
                mylog::warn("[耗时] 无法写入 {}；分段耗时: {}", timingCsvPath_, accumulatedTimings_.summary());
                return;
            }
            out << domain::StageTimings::csvHeader() << accumulatedTimings_.toCsv();
            mylog::info("[耗时] 分段耗时已写入 {}: {}", timingCsvPath_, accumulatedTimings_.summary());
        }

        domain::PipelineConfig config_;
        std::string timingCsvPath_;
        domain::StageTimings accumulatedTimings_;
        MeiIntrinsics intrinsics_;
        DatasetRunConfig runConfig_;
        std::unique_ptr<vio::IRunObserver> observer_;
        domain::EstimatorFactory factory_;
    };

} // namespace myslam::dataset
