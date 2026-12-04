#pragma once

/**
 * @file replay_observer.hpp
 * @brief 回放可视化观察者：把 @c DatasetVisualizer 与去畸变图接到回放器上。
 *
 * 回放器不认识任何 viz 类型；窗口、视频与并排去畸变图的全部细节都收敛在
 * 本文件。想关掉可视化时不构造本对象即可。
 */

#include "app/run_observer.hpp"
#include "app/trajectory_eval.hpp"
#include "domain/camera_model.hpp"
#include "domain/types.hpp"
#include "viz/fisheye_undistort.hpp"
#include "viz/visualizer.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <memory>
#include <string>
#include <string_view>
#include <unordered_set>
#include <vector>

namespace myslam::viz
{

    /**
     * @brief 实时窗口 / 视频输出 / 去畸变对照图的观察者实现
     */
    class ReplayObserver final : public vio::IRunObserver
    {
    public:
        /**
         * @param targetModel 流水线实际消费的观测模型。可视化必须与算法使用
         *        同一个模型，否则去畸变面板与特征点会落在两套像素语义上
         *        （例如估计器选了虚拟针孔、可视化却按原始 equidistant 画）。
         * @param groundTruth 可选真值轨迹（世界系）。给了就在轨迹小地图上叠一条
         *        蓝线。真值系与估计系差一个刚体变换，本类用已收集的点做
         *        Umeyama 对齐后再画；不足 3 对点时先不画。
         */
        ReplayObserver(const dataset::VisualizationConfig &config, const camera::CameraIntrinsics &intrinsics,
                       std::shared_ptr<const domain::ICameraModel> targetModel,
                       std::vector<domain::GroundTruthPose> groundTruth = {},
                       const domain::PipelineConfig *vioConfig = nullptr)
            : config_(config),
              visualizer_(config),
              intrinsics_(intrinsics),
              vioConfig_(vioConfig),
              sourceModel_(domain::makeCameraModel(intrinsics)),
              targetModel_(targetModel ? std::move(targetModel) : domain::makeVirtualPinholeModel(intrinsics)),
              trailLimit_(static_cast<std::size_t>(std::max(1, config.trailMaxPoints))),
              groundTruth_(std::move(groundTruth))
        {
            if (!config.denseDepthPath.empty())
            {
                // 深度面板是纯显示资源：加载失败只降级为「没有这一栏」，
                // 绝不因为深度图缺失而拒绝启动回放。
                DenseDepthConfig dcfg = denseDepth_.config();
                if (config.viewDepthWidth > 0)
                {
                    dcfg.width = config.viewDepthWidth;
                    dcfg.height = config.viewDepthWidth; // 深度图是正方形的
                }
                denseDepth_ = DenseDepthView(dcfg);
                if (const std::size_t loaded = denseDepth_.load(config.denseDepthPath); loaded > 0)
                {
                    mylog::info("[可视化] 稠密深度面板: {} 张深度图（{}）", loaded, config.denseDepthPath.string());
                }
                else
                {
                    mylog::warn("[可视化] 深度目录为空或不可读: {}，深度面板关闭", config.denseDepthPath.string());
                }
            }

            if (visualizer_.active() && config_.showUndistorted)
            {
                undistorter_ = std::make_unique<FisheyeUndistorter>(sourceModel_, targetModel_);
                // 标题与日志都从模型自己报的名字拼出来：配置换成 equidistant 时，
                // 这里就不该再说 "MEI"。
                mylog::info("[可视化] 去畸变对照图: {}，目标画幅映射覆盖率 {:.1f}%", undistorter_->caption(),
                            100.0 * undistorter_->validRatio());
            }
        }

        [[nodiscard]] bool active() const override { return visualizer_.active(); }

        void onFrame(const vio::FrameObservation &observation) override
        {
            if (!visualizer_.active() || observation.gray == nullptr || observation.frame == nullptr)
            {
                return;
            }
            // onPose 在本帧之后才被调用，它需要这一个时刻给轨迹点打时间戳
            lastCameraTime_ = observation.cameraTime;

            char line1[160];
            std::snprintf(line1, sizeof(line1), "frame %zu  t=%.2fs  feat=%zu  kf=%d", observation.frameIndex,
                          observation.cameraTime, observation.frame->observations.size(), observation.keyframeId);
            char line2[160];
            std::snprintf(line2, sizeof(line2), "state=%.*s  imu=%zu  resets=%zu",
                          static_cast<int>(observation.stateName.size()), observation.stateName.data(),
                          observation.imuSamples, observation.resets);
            const std::string line3 = "ESC/q to quit";

            cv::Mat undistortedImage;
            if (undistorter_)
            {
                undistortedImage = undistorter_->apply(*observation.gray);
            }

            // 三维视图内容：从快照并入累积地图。
            // 缓存留在成员里，因为 CloudView::Scene 只持 span，指向的容器必须活到渲染之后。
            //
            // 注意：跟踪丢失时回放器不再提供 snapshot（pipeline.tracking() 为假），
            // 但已经累积的历史地图仍然有效——恰恰是这种时刻最需要看见它。
            // 所以判据是「累积内容非空」而不是「本帧有快照」。
            if (observation.snapshot != nullptr)
            {
                accumulateScene3d(*observation.snapshot);
                if (config_.showDensePointsInCloud)
                {
                    rebuildDensePoints(*observation.snapshot, observation.cameraTime);
                }
            }
            // 稠密点每帧整体替换，挂在持久 scene 上：Scene 只持 span，
            // 容器必须活到 render 之后。
            scene3d_.densePoints = densePoints_;
            const CloudView::Scene *scene3d = (scenePoints_.empty() && densePoints_.empty()) ? nullptr : &scene3d_;

            // 尺度是这一层可信度的唯一凭据：由多少个路标定标、当前值多少，
            // 都必须露出来。看不到尺度就没法判断稠密点云是"对上了"还是
            // "恰好差不多"。放在 rebuild 之后构造，避免显示滞后一帧的值。
            std::string line4 = "dense: uncalibrated";
            if (denseScaleValid_)
            {
                // 同时给出尺度与「本帧新增 + 累积总数」：新增为 0 说明这一帧
                // 全被体素去重了（视角没动），累积数停滞则说明走到了上限。
                char scaleText[160];
                std::snprintf(scaleText, sizeof(scaleText), "dense scale %.3f (%zu lm)  +%zu pts", denseScale_,
                              denseScaleSamples_, denseLastInserted_);
                line4 = scaleText;
            }

            cv::Mat depthPanel;
            if (!denseDepth_.empty())
            {
                depthPanel = denseDepth_.render(observation.cameraTime, config_.denseDepthMaxAge);
            }

            visualizer_.update(*observation.gray, *observation.frame, toXy(trail_), {line1, line2, line3, line4},
                               observation.cameraTime, undistorter_ ? &undistortedImage : nullptr,
                               undistorter_ ? &undistorter_->sourceValidMask() : nullptr, &truthAligned_,
                               undistorter_ ? std::string_view(undistorter_->caption()) : std::string_view{}, scene3d,
                               depthPanel.empty() ? nullptr : &depthPanel);
        }

        void onPose(const domain::Pose &pose) override
        {
            if (!visualizer_.active())
            {
                return;
            }
            if (trail_.size() >= trailLimit_)
            {
                const std::size_t drop = std::max<std::size_t>(1, trailLimit_ / 4);
                trail_.erase(trail_.begin(), trail_.begin() + static_cast<std::ptrdiff_t>(drop));
            }
            trail_.push_back(TrailSample{pose.position.x(), pose.position.y(), lastCameraTime_});
            rebuildAlignedGroundTruth();
        }

        [[nodiscard]] bool quitRequested() const override { return visualizer_.shouldQuit(); }

    private:
        /// 一个带时间戳的轨迹点：小地图只用 XY，时间用于与真值配对
        struct TrailSample
        {
            double x{0.0};
            double y{0.0};
            double timestamp{0.0};
        };

        /**
         * @brief 把估计器快照并入三维视图的累积地图
         *
         * @par 为什么必须累积
         *
         * @c IEstimator::snapshot 只给**当前滑动窗口**内的路标：固定滞后平滑把
         * 退出窗口的路标边缘化掉了，所以某一帧的快照通常只有几十到几百个点。
         * 直接画快照，3D 面板永远是一小撮点，看不出"建图"。
         *
         * 因此这里按 id 去重后累积：同一路标在窗口内被反复报告，只收一次；
         * 窗口滑走后它仍留在图上。这与 @c replay.hpp 导出 PLY 时累积
         * @c exportedLandmarks 的口径一致。
         *
         * 代价是点云不再与"当前地图"严格同步（被边缘化或判为外点的历史点不会消失）。
         * 对实时观察可以接受，写论文的图请用离线导出，那里口径更严。
         */
        /**
         * @brief 体素键：把世界坐标量化到固定边长的小格
         *
         * 每轴 21 位（±104 万格）。0.04 m 时覆盖 ±41 km，任何室内/园区
         * 场景都够；超出范围的点哈希到边界，最坏结果是少去重几个点，
         * 不会崩也不会串到别处。
         */
        [[nodiscard]] static std::uint64_t voxelKey(const domain::Vec3 &point, double size) noexcept
        {
            constexpr long long kHalf = 1LL << 20;
            constexpr long long kMask = (1LL << 21) - 1;
            const auto quantise = [&](double value) -> long long
            {
                const long long index = static_cast<long long>(std::floor(value / size));
                return std::clamp(index + kHalf, 0LL, kMask);
            };
            const auto ix = quantise(point.x());
            const auto iy = quantise(point.y());
            const auto iz = quantise(point.z());
            return (static_cast<std::uint64_t>(ix) << 42U) | (static_cast<std::uint64_t>(iy) << 21U) |
                   static_cast<std::uint64_t>(iz);
        }

        /// 清空累积（尺度漂移、地图重建、开关切换时调用）
        void clearDenseAccumulation()
        {
            densePoints_.clear();
            denseVoxels_.clear();
            denseAccumulatedScaleValid_ = false;
            denseLastInserted_ = 0;
        }

        /**
         * @brief 用 MASt3R 深度图生成世界系稠密点
         *
         * @par 尺度为什么必须估计
         *
         * MASt3R 的深度是**逐对图相对尺度**：它和 VIO 的世界尺度不是同一个。
         * 直接反投影再乘位姿，点云会整体缩放到错误的绝对大小——看起来"有形状"
         * 但和稀疏路标对不齐，而这个错位恰恰是本面板唯一想让人看见的东西。
         *
         * 估计办法是在图像域直接比值，不比点云：对每个 VIO 路标，把它变换到
         * 该帧相机系得到真实深度 z_vio，再到深度图上取同一像素的 MASt3R 深度
         * z_mast3r，二者之比就是尺度。比值取中位数，个别错配不至于带偏。
         *
         * 这样得到的尺度只依赖「同一像素的两种深度读数」，不依赖任何点云
         * 对齐算法，也不需要迭代。
         *
         * @param snapshot 当前快照（提供路标与位姿）
         * @param cameraTime 当前帧时刻
         * @return 是否更新了稠密点
         */
        bool rebuildDensePoints(const domain::EstimateSnapshot &snapshot, double cameraTime)
        {
            if (denseDepth_.empty() || !config_.showDensePointsInCloud || vioConfig_ == nullptr)
            {
                return false;
            }
            const auto raw = denseDepth_.fetchRaw(cameraTime, config_.denseDepthMaxAge);
            if (!raw.has_value())
            {
                return false;
            }

            // 位姿必须取**深度图自己那一刻**的关键帧，不是当前帧。
            //
            // 深度图最多滞后 denseDepthMaxAge 秒。用当前位姿去投 2 秒前的
            // 深度，等于把一段运动误差直接乘进去：相机动了 0.5 m，整片点云
            // 就偏 0.5 m，而画面看上去只是"有点糊"，不会有任何报错。
            // 这也是尺度估计抖动的直接原因——比值两边的时刻对不上。
            const domain::KeyframeState *best = nullptr;
            double bestDelta = std::numeric_limits<double>::infinity();
            for (const domain::KeyframeState &keyframe : snapshot.keyframes)
            {
                const double delta = std::abs(keyframe.timestamp - raw->timestampSeconds);
                if (delta < bestDelta)
                {
                    bestDelta = delta;
                    best = &keyframe;
                }
            }
            if (best == nullptr)
            {
                return false;
            }
            const domain::Pose &bodyPose = best->pose;
            const domain::Pose cameraPose = bodyPose * vioConfig_->camera.bodyPSensor;
            const Eigen::Matrix3d rotation = cameraPose.rotation();

            const int width = raw->width;
            const int height = raw->height;
            if (width <= 0 || height <= 0)
            {
                return false;
            }
            auto depthAt = [&](int u, int v) -> double
            {
                if (u < 0 || u >= width || v < 0 || v >= height)
                {
                    return 0.0;
                }
                return static_cast<double>(raw->millimetres[static_cast<std::size_t>(v) * width + u]) * 1e-3;
            };

            // ---- 尺度估计 ----
            std::vector<double> ratios;
            ratios.reserve(snapshot.landmarks.size());
            for (const domain::LandmarkEstimate &landmark : snapshot.landmarks)
            {
                const domain::Vec3 pointCamera = rotation.transpose() * (landmark.position - cameraPose.position);
                if (pointCamera.z() < vioConfig_->vision.minLandmarkDepth ||
                    pointCamera.z() > vioConfig_->vision.maxLandmarkDepth)
                {
                    continue;
                }
                // 必须用**源**模型：深度图是 MASt3R 对原始图像（cam_0/*.png）
                // 逐像素算出来的，像素坐标语义是原始鱼眼像素。用 target（虚拟
                // 针孔，pinholeScale=0.4）会把同一个 3D 点投到完全不同的像素上：
                // 这份 subt 标定下 30° 离轴差 20 px、45° 差 70 px、60° 已越出画幅。
                // 后果是查到的深度属于错误的像素——尺度估计被边缘点污染，
                // 而画面看上去只是「点云有点糊」，不报任何错。
                const auto uv = sourceModel_->project(pointCamera);
                if (!uv.has_value())
                {
                    continue;
                }
                const double observed =
                    depthAt(static_cast<int>(std::lround(uv->x())), static_cast<int>(std::lround(uv->y())));
                if (observed <= 1e-3)
                {
                    continue;
                }
                ratios.push_back(pointCamera.z() / observed);
            }

            double scale = denseScale_;
            if (ratios.size() >= static_cast<std::size_t>(std::max(1, config_.denseScaleMinSamples)))
            {
                const auto mid = ratios.begin() + static_cast<std::ptrdiff_t>(ratios.size() / 2);
                std::nth_element(ratios.begin(), mid, ratios.end());
                const double median = *mid;
                if (std::isfinite(median) && median > 1e-6)
                {
                    // 一阶低通：单帧的尺度估计抖动会让人以为点云在"呼吸"
                    const double alpha = std::clamp(config_.denseScaleSmoothing, 0.0, 1.0);
                    scale = denseScaleValid_ ? (1.0 - alpha) * denseScale_ + alpha * median : median;
                    denseScale_ = scale;
                    denseScaleValid_ = true;
                    denseScaleSamples_ = ratios.size();
                }
            }
            if (!denseScaleValid_)
            {
                // 没有足够的路标来定标就不画：给一个猜的尺度，画出来的东西
                // 比不画更容易误导。
                return false;
            }

            // ---- 尺度漂移检查 ----
            //
            // 尺度是逐帧估的，一旦漂移，同一物理点会被投到不同位置，累积
            // 起来就是两层糊在一起的壳——看起来像几何坏了，其实是尺度不一致。
            // 与其留一片错的累积，不如清空重来。
            if (denseAccumulatedScaleValid_ && config_.denseScaleResetRatio > 0.0)
            {
                const double drift = std::abs(scale - denseAccumulatedScale_) / std::max(1e-9, denseAccumulatedScale_);
                if (drift > config_.denseScaleResetRatio)
                {
                    mylog::debug("[稠密点云] 尺度从 {:.3f} 漂到 {:.3f}（{:.1f}% > {:.1f}%），清空重建",
                                 denseAccumulatedScale_, scale, 100.0 * drift, 100.0 * config_.denseScaleResetRatio);
                    clearDenseAccumulation();
                }
            }

            // ---- 反投影 ----
            if (!config_.denseAccumulate)
            {
                densePoints_.clear();
                denseVoxels_.clear();
            }
            denseAccumulatedScale_ = scale;
            denseAccumulatedScaleValid_ = true;

            const double maxDepth = vioConfig_->vision.maxLandmarkDepth * scale;
            const int step = std::max(1, config_.densePointStep);
            const double voxel = std::max(1e-3, config_.denseVoxelSize);
            const auto maxPoints = static_cast<std::size_t>(std::max(1, config_.denseMaxPoints));
            std::size_t inserted = 0;

            for (int v = 0; v < height; v += step)
            {
                for (int u = 0; u < width; u += step)
                {
                    if (densePoints_.size() >= maxPoints)
                    {
                        break;
                    }
                    const double depth = depthAt(u, v) * scale;
                    if (!(depth > 1e-3) || depth > maxDepth)
                    {
                        continue;
                    }
                    // 同理必须用源模型反投影：像素 (u,v) 是深度图的坐标，
                    // 也就是原始图像坐标。
                    const auto ray = sourceModel_->unproject(domain::Vec2(u, v));
                    if (!ray.has_value())
                    {
                        continue;
                    }
                    // 深度图存的是沿光轴的 z 深度，而 unproject 的射线不一定
                    // 是 z=1：针孔模型返回 (x,y,1)，MEI/等距模型返回单位球射线。
                    // 直接乘 depth 在鱼眼下会把「深度」当成「距离」，离轴越远
                    // 偏差越大（subt 配置下 30° 处约 20 px 量级）。统一按
                    // 「把 z 抬高到 depth」缩放。
                    const double rayZ = ray->z();
                    if (!(std::abs(rayZ) > 1e-9))
                    {
                        continue;
                    }
                    const domain::Vec3 pointCamera = (*ray) * (depth / rayZ);
                    const domain::Vec3 pointWorld = rotation * pointCamera + cameraPose.position;
                    if (!pointWorld.allFinite())
                    {
                        continue;
                    }
                    // 体素去重只在累积模式下有意义：单帧模式每帧整体替换，
                    // 不存在跨帧重复，去重只会把当前这一帧的细节削掉。
                    if (config_.denseAccumulate)
                    {
                        const std::uint64_t key = voxelKey(pointWorld, voxel);
                        if (!denseVoxels_.insert(key).second)
                        {
                            continue;
                        }
                    }
                    densePoints_.emplace_back(static_cast<float>(pointWorld.x()), static_cast<float>(pointWorld.y()),
                                              static_cast<float>(pointWorld.z()));
                    ++inserted;
                }
            }
            denseDepthAge_ = raw->ageSeconds;
            denseLastInserted_ = inserted;
            return !densePoints_.empty();
        }

        void accumulateScene3d(const domain::EstimateSnapshot &snapshot)
        {
            bool grew = false;
            for (const domain::LandmarkEstimate &landmark : snapshot.landmarks)
            {
                const domain::Vec3 &p = landmark.position;
                if (!p.allFinite())
                {
                    continue;
                }
                // 跨地图的 id 会重号，key 必须带 mapId
                const std::uint64_t key =
                    (static_cast<std::uint64_t>(landmark.mapId) << 32U) | static_cast<std::uint64_t>(landmark.id);
                if (!seenLandmarks_.insert(key).second)
                {
                    continue;
                }
                if (scenePoints_.size() == kMaxScenePoints)
                {
                    continue;
                }
                scenePoints_.emplace_back(static_cast<float>(p.x()), static_cast<float>(p.y()),
                                          static_cast<float>(p.z()));
                sceneMapIds_.push_back(static_cast<int>(landmark.mapId));
                grew = true;
            }

            for (const domain::KeyframeState &keyframe : snapshot.keyframes)
            {
                const domain::Vec3 &p = keyframe.pose.position;
                if (!p.allFinite())
                {
                    continue;
                }
                const std::uint64_t key =
                    (static_cast<std::uint64_t>(keyframe.mapId) << 32U) | static_cast<std::uint64_t>(keyframe.id);
                if (!seenKeyframes_.insert(key).second)
                {
                    continue;
                }
                sceneTrajectory_.emplace_back(static_cast<float>(p.x()), static_cast<float>(p.y()),
                                              static_cast<float>(p.z()));
                grew = true;
            }

            if (!grew && scene3d_.points.size() == scenePoints_.size())
            {
                return; // 无新增，复用上一次的 span，省一次重绑
            }

            scene3d_.points = scenePoints_;
            scene3d_.pointMapIds = sceneMapIds_;
            scene3d_.trajectory = sceneTrajectory_;
            scene3d_.hasCamera = sceneTrajectory_.size() >= 2;
            if (scene3d_.hasCamera)
            {
                scene3d_.cameraSegment[0] = sceneTrajectory_[sceneTrajectory_.size() - 2];
                scene3d_.cameraSegment[1] = sceneTrajectory_.back();
            }
        }

        /// 抽出纯 XY 供绘制使用
        static std::vector<domain::Vec2> toXy(const std::vector<TrailSample> &samples)
        {
            std::vector<domain::Vec2> out;
            out.reserve(samples.size());
            for (const auto &sample : samples)
            {
                out.emplace_back(sample.x, sample.y);
            }
            return out;
        }

        /**
         * @brief 把真值轨迹对齐到估计坐标系，供小地图叠画
         *
         * 估计系以「初始化时刻的 IMU 位姿」为原点并经重力对齐，真值系是动捕系，
         * 两者差一个刚体变换。不对齐就叠上去，两条线会隔开几十米，共用的缩放
         * 范围也会被拉坏。
         *
         * 对齐复用 @c app::estimateAlignment（与 ATE 评估同一份实现），方向是
         * 「真值 -> 估计」：返回的 R,t 满足 est ≈ R*ref + t。已配对的点不足 3 个时
         * 无法定解，清空真值轨迹、不画蓝线。
         */
        void rebuildAlignedGroundTruth()
        {
            truthAligned_.clear();
            if (groundTruth_.size() < 3 || trail_.size() < 3)
            {
                return;
            }

            // 按时间把估计点与真值配对（阈值与 ATE 一致地取 20 ms）。
            // 注意 groundTruth_ 的 timestamp 与 trail_ 的 timestamp 同源
            // （都以相机首帧为原点），否则这里会配不到点。
            constexpr double kMaxDiff = 0.02;
            std::vector<domain::Vec3> estPoints;
            std::vector<domain::Vec3> refPoints;
            estPoints.reserve(trail_.size());
            refPoints.reserve(trail_.size());
            for (const auto &sample : trail_)
            {
                const auto it =
                    std::lower_bound(groundTruth_.begin(), groundTruth_.end(), sample.timestamp,
                                     [](const domain::GroundTruthPose &pose, double t) { return pose.timestamp < t; });
                const domain::GroundTruthPose *best = nullptr;
                double bestDiff = kMaxDiff;
                if (it != groundTruth_.end() && std::abs(it->timestamp - sample.timestamp) <= bestDiff)
                {
                    best = &*it;
                    bestDiff = std::abs(it->timestamp - sample.timestamp);
                }
                if (it != groundTruth_.begin())
                {
                    const auto prev = std::prev(it);
                    if (const double diff = std::abs(prev->timestamp - sample.timestamp); diff <= bestDiff)
                    {
                        best = &*prev;
                    }
                }
                if (best != nullptr)
                {
                    estPoints.emplace_back(sample.x, sample.y, 0.0);
                    refPoints.emplace_back(best->position.x(), best->position.y(), 0.0);
                }
            }
            if (estPoints.size() < 3)
            {
                return;
            }

            // 参数顺序：要的是 ref -> est，所以 reference 位置传估计点。
            const auto alignment = app::estimateAlignment(refPoints, estPoints);
            if (!alignment.has_value())
            {
                return;
            }

            // 只取到当前时刻为止的真值，避免画布上出现「尚未走过」的轨迹
            truthAligned_.reserve(groundTruth_.size());
            for (const auto &pose : groundTruth_)
            {
                if (pose.timestamp > lastCameraTime_)
                {
                    break;
                }
                const domain::Vec3 mapped =
                    alignment->rotation * domain::Vec3(pose.position.x(), pose.position.y(), 0.0) +
                    alignment->translation;
                truthAligned_.emplace_back(mapped.x(), mapped.y());
            }
            if (truthAligned_.size() < 2)
            {
                truthAligned_.clear();
            }
        }

        dataset::VisualizationConfig config_;
        DatasetVisualizer visualizer_;
        camera::CameraIntrinsics intrinsics_;
        std::shared_ptr<const domain::ICameraModel> sourceModel_;
        std::shared_ptr<const domain::ICameraModel> targetModel_;
        std::unique_ptr<FisheyeUndistorter> undistorter_;
        std::vector<TrailSample> trail_;
        std::size_t trailLimit_;
        std::vector<domain::GroundTruthPose> groundTruth_;
        /// MASt3R 离线导出的稠密深度；空目录时为未加载状态
        DenseDepthView denseDepth_{};
        /**
         * @brief VIO 配置，用于取相机-IMU 外参与深度门限
         *
         * 只读且不拥有：调用方保证它活过本对象（两者都在回放入口的栈上）。
         * 为空时稠密点云反投影禁用——没有真实外参，任何反投影都会把点放到
         * 错误的朝向，画出来比不画更糟。
         */
        const domain::PipelineConfig *vioConfig_{nullptr};
        /// 稠密点（世界系），由 MASt3R 深度反投影而来，跨帧累积
        std::vector<cv::Point3f> densePoints_{};
        /// 已占用的体素，用于跨帧去重
        std::unordered_set<std::uint64_t> denseVoxels_{};
        /// 累积时用的尺度；与当前估计差异过大就清空重建
        double denseAccumulatedScale_{1.0};
        bool denseAccumulatedScaleValid_{false};
        /// 最近一帧新插入的点数（诊断用：为 0 说明这一帧全被去重了）
        std::size_t denseLastInserted_{0};
        /// MASt3R 深度与 VIO 世界尺度的比值；未标定前不画
        double denseScale_{1.0};
        bool denseScaleValid_{false};
        std::size_t denseScaleSamples_{0};
        double denseDepthAge_{0.0};
        /// 三维视图的累积内容；Scene 只持 span，容器必须活得比 Scene 长
        static constexpr std::size_t kMaxScenePoints = 400000;
        CloudView::Scene scene3d_{};
        std::vector<cv::Point3f> scenePoints_;
        std::vector<int> sceneMapIds_;
        std::vector<cv::Point3f> sceneTrajectory_;
        /// (mapId << 32 | id)，用于累积时去重
        std::unordered_set<std::uint64_t> seenLandmarks_;
        std::unordered_set<std::uint64_t> seenKeyframes_;
        std::vector<domain::Vec2> truthAligned_;
        double lastCameraTime_{0.0};
    };

} // namespace myslam::viz
