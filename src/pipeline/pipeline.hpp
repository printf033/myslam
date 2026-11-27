#pragma once

/**
 * @file pipeline.hpp
 * @brief 与传感器来源、估计器实现都无关的 VIO 流水线核心。
 *
 * @par 依赖面
 *
 * 本文件只包含 @c domain/。它不认识 gtsam、OpenCV、gtsam 的 @c Values，
 * 也不认识任何具体估计器或数据源。估计器由工厂按配置名创建，重建时复用
 * 同一个工厂——注入的实现不会被 @c reset 静默换掉。
 *
 * @par 职责边界
 *
 * 属于本类：初始化状态机、关键帧决策、IMU 窗口归属、调用估计器、执行
 * 估计器建议的恢复动作。
 * 不属于本类：IMU/相机时间同步（由 @c TimeSynchronizer 或调用方的固定
 * 步长循环负责）、图像读取与特征提取、可视化、轨迹导出。
 *
 * @par 错误处理
 *
 * 本类不抛异常。估计器内部必须截住第三方异常并转成 @c StepResult；本类
 * 只根据 @c status / @c recovery 决定下一步，不猜「失败就该重建」。
 */

#include "domain/camera_model.hpp"
#include "domain/config.hpp"
#include "domain/initializer.hpp"
#include "domain/keyframe_selector.hpp"
#include "domain/place_recognition.hpp"
#include "domain/ports.hpp"
#include "domain/pose_graph.hpp"
#include "domain/propagator.hpp"
#include "domain/registry.hpp"
#include "domain/stage_timings.hpp"
#include "domain/status.hpp"
#include "domain/types.hpp"
#include "logger.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <format>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace myslam::vio
{

    /**
     * @brief 初始化阶段单帧推进的结果
     */
    struct InitOutcome
    {
        bool aligned{false};
        bool tracking{false};
        bool relaxed{false};
        /// 本次对齐来自动态（运动起始）初始化，而不是静止检测
        bool dynamic{false};
        std::optional<domain::Pose> initialPose;
    };

    /**
     * @brief 追踪阶段单帧处理的结果
     */
    struct FrameOutcome
    {
        enum class Kind
        {
            NOT_TRACKING,
            IGNORED,
            KEYFRAME_SKIPPED,
            KEYFRAME_OPTIMIZED,
            KEYFRAME_RECOVERED,
            KEYFRAME_FAILED,
        };

        Kind kind{Kind::NOT_TRACKING};
        domain::KeyframeDecision decision{};
        std::optional<domain::Pose> pose;
        /// 本帧位姿边际协方差（仅 @c KEYFRAME_OPTIMIZED 时有值）
        domain::PoseCovariance poseCovariance{};
        domain::HealthReport health{};
        /// 估计器建议的恢复动作；编排层据此决定是否重建，而不是一律重置
        domain::RecoveryAction recovery{domain::RecoveryAction::NONE};
        std::string failureReason;

        [[nodiscard]] bool producedPose() const noexcept
        {
            return kind == Kind::KEYFRAME_OPTIMIZED && pose.has_value();
        }
    };

    /**
     * @brief 传感器无关、估计器无关的 VIO 流水线
     */
    class VioPipeline
    {
    public:
        /**
         * @brief 用工厂按配置创建估计器
         *
         * 不接收 @c SystemConfig：相机采样步长、运行时长与验收门限都是编排层
         * 的口径，流水线一个都不消费。此前它作为成员被存下来却从未读取——
         * 这种"看起来依赖"比显式不依赖更容易误导后续修改。
         *
         * @param config 分组后的算法配置
         * @param factory 估计器工厂；为空时按 @c config.estimator.name 查询注册表
         */
        explicit VioPipeline(const domain::PipelineConfig &config, domain::EstimatorFactory factory = {},
                             std::unique_ptr<domain::IDynamicInitializer> dynamicInitializer = nullptr,
                             std::shared_ptr<domain::IPoseGraph> poseGraph = nullptr,
                             std::shared_ptr<domain::IPlaceRecognizer> placeRecognizer = nullptr)
            : config_(config),
              factory_(factory ? std::move(factory) : registryFactory()),
              initializer_(config.initialization, config.imu),
              selector_(config.vision),
              propagator_(config.imu),
              dynamicInitializer_(std::move(dynamicInitializer)),
              poseGraph_(std::move(poseGraph)),
              placeRecognizer_(std::move(placeRecognizer))
        {
            if (dynamicInitializer_ && !config_.initialization.dynamicEnabled)
            {
                // 注入了实现却忘了开开关是最容易发生的一种「静默不生效」：
                // 明确告警一次，而不是让它一声不响地永远不被调用。
                mylog::warn("[流水线] 传入了动态初始化器，但 initialization.dynamicEnabled = false，它不会被调用");
            }
            std::expected<domain::EstimatorBundle, std::string> bundle =
                std::unexpected(std::string("估计器工厂未执行"));
            try
            {
                bundle = factory_(config_);
            }
            catch (const std::exception &error)
            {
                error_ = std::string("估计器工厂抛出异常: ") + error.what();
                mylog::error("[流水线] {}", error_);
                return;
            }
            if (!bundle)
            {
                error_ = bundle.error();
                mylog::error("[流水线] 估计器装配失败: {}", error_);
                return;
            }
            if (!adoptBundle(std::move(*bundle)))
            {
                return;
            }
            mylog::debug("[流水线] 估计器={}, 观测模型={}", estimator_->name(), model_->name());
        }

        /**
         * @brief 注入估计器实例，并保留工厂用于重建
         *
         * @param estimator 估计器实现，不得为空
         * @param observationModel 该估计器消费的观测模型，不得为空
         * @param factory 重建工厂；为空时 @c reset 会明确失败而不是换回默认实现
         */
        VioPipeline(const domain::PipelineConfig &config, std::unique_ptr<domain::IEstimator> estimator,
                    std::shared_ptr<const domain::ICameraModel> observationModel, domain::EstimatorFactory factory = {},
                    std::unique_ptr<domain::IDynamicInitializer> dynamicInitializer = nullptr,
                    std::shared_ptr<domain::IPoseGraph> poseGraph = nullptr,
                    std::shared_ptr<domain::IPlaceRecognizer> placeRecognizer = nullptr)
            : config_(config),
              factory_(std::move(factory)),
              initializer_(config.initialization, config.imu),
              selector_(config.vision),
              propagator_(config.imu),
              // 初始化顺序必须与成员声明顺序一致（estimator_ → model_ →
              // dynamicInitializer_）；否则 -Wreorder 告警，且一旦有人给
              // 这些成员加上互相依赖的初始化表达式，真实顺序就会与书写顺序不符。
              estimator_(std::move(estimator)),
              model_(std::move(observationModel)),
              dynamicInitializer_(std::move(dynamicInitializer)),
              poseGraph_(std::move(poseGraph)),
              placeRecognizer_(std::move(placeRecognizer))
        {
            if (estimator_ != nullptr)
            {
                // 注入路径同样要把当前地图告知估计器：否则快照里的 mapId
                // 恒为 0，第一次切换地图之后新旧两代无法区分。
                estimator_->setActiveMap(mapInfo_.activeMap);
            }
            if (!estimator_ || !model_)
            {
                error_ = "注入的估计器或观测模型为空";
                mylog::error("[流水线] {}", error_);
                estimator_.reset();
                model_.reset();
            }
        }

        /// 估计器与观测模型都必须存在；缺一个就让流水线明确无效
        [[nodiscard]] bool valid() const noexcept { return estimator_ != nullptr && model_ != nullptr; }

        [[nodiscard]] const std::string &error() const noexcept { return error_; }

        /// 高层是否处于追踪状态
        [[nodiscard]] bool tracking() const noexcept { return tracking_; }

        /**
         * @brief 本次运行的分段耗时（只读）
         *
         * 由流水线在阶段边界累计；编排层负责写文件/打日志。计时器本身
         * 不参与任何算法分支。
         */
        [[nodiscard]] const domain::StageTimings &timings() const noexcept { return timings_; }

        /// 状态机（初始化阶段由本类维护，追踪后固定为 TRACKING_OK）
        [[nodiscard]] domain::SystemState state() const noexcept
        {
            if (!valid())
            {
                return domain::SystemState::UNINITIALIZED;
            }
            if (tracking_)
            {
                return domain::SystemState::TRACKING_OK;
            }
            return initializer_.state();
        }

        /**
         * @brief 喂入一条带步长的 IMU 测量
         *
         * 初始化阶段只进入采样窗口；追踪阶段累积到「上一个成功关键帧以来」的
         * IMU 窗口（随下一个关键帧交给估计器），并同时驱动高频外推。
         */
        std::optional<domain::KinematicState> feedImu(const domain::ImuSlice &slice)
        {
            if (!tracking_)
            {
                initializer_.feedImu(slice.sample);
                // 动态初始化需要覆盖整个窗口的 IMU，而不只是最后几秒的统计量。
                // 按时间裁掉窗口之外的样本，避免长时间无法初始化时无界增长。
                if (dynamicInitializer_ && config_.initialization.dynamicEnabled)
                {
                    initImu_.push_back(slice);
                    const double windowStart =
                        slice.sample.timestamp - config_.initialization.dynamicWindowSeconds - 0.5;
                    const auto firstKept =
                        std::find_if(initImu_.begin(), initImu_.end(), [windowStart](const domain::ImuSlice &slice)
                                     { return slice.sample.timestamp >= windowStart; });
                    initImu_.erase(initImu_.begin(), firstKept);
                }
                return std::nullopt;
            }

            imuWindow_.push_back(slice);
            noteImuWindowPressure();
            const domain::StageTimings::Scoped propagationTimer(timings_, domain::TimingStage::kPropagation);
            return propagator_.propagate(slice);
        }

        /**
         * @brief 初始化阶段推进一帧
         */
        InitOutcome stepInitialization(domain::KeyframeId keyframeId, const domain::Frame &frame, double timestamp)
        {
            const domain::StageTimings::Scoped initializationTimer(timings_, domain::TimingStage::kInitialization);
            InitOutcome outcome;
            if (!valid())
            {
                return outcome;
            }

            if (initializer_.state() == domain::SystemState::UNINITIALIZED ||
                initializer_.state() == domain::SystemState::STATIONARY_COLLECTING)
            {
                domain::Pose alignedPose;
                domain::Bias alignedBias;

                if (!config_.initialization.gravityAlignment)
                {
                    outcome.aligned = initializer_.skipGravityAlignment(
                        alignedPose, alignedBias, config_.ablationInitialPose(),
                        static_cast<std::size_t>(std::max(1, config_.initialization.minSamples)));
                }
                else
                {
                    if (config_.initialization.timeoutSeconds > 0.0)
                    {
                        if (initDeadline_ < 0.0)
                        {
                            initDeadline_ = timestamp + config_.initialization.timeoutSeconds;
                        }
                        outcome.relaxed = timestamp >= initDeadline_;
                    }
                    outcome.aligned = initializer_.tryGravityAlignment(alignedPose, alignedBias, !outcome.relaxed);
                }
            }

            // 静止路径失败时尝试动态初始化。顺序是刻意的：静止初始化只要
            // 成立就比动态更准（零速度是硬约束），所以永远先试它。动态路径
            // 每次多花一次几何求解，只在「确实静不下来」时才付出这个代价。
            if (initializer_.state() != domain::SystemState::GRAVITY_ALIGNED && config_.initialization.dynamicEnabled &&
                dynamicInitializer_ != nullptr)
            {
                domain::Keyframe probe;
                probe.id = keyframeId;
                probe.timestamp = timestamp;
                probe.observations = frame.observations;
                initFrames_.push_back(std::move(probe));

                // 只保留窗口内的帧：长窗口会让线性系统病态，也会拖慢每帧
                // 一次的重试成本。上限取「配置帧数 + 少量余量」。
                const auto maxFrames =
                    static_cast<std::size_t>(std::max(4, config_.initialization.dynamicPoseCount + 4));
                while (initFrames_.size() > maxFrames)
                {
                    initFrames_.erase(initFrames_.begin());
                }
                while (!initFrames_.empty() &&
                       timestamp - initFrames_.front().timestamp > config_.initialization.dynamicWindowSeconds)
                {
                    initFrames_.erase(initFrames_.begin());
                }

                if (initFrames_.size() >= 4)
                {
                    const domain::DynamicInitResult dynamic = dynamicInitializer_->tryInitialize(initFrames_, initImu_);
                    if (dynamic.success)
                    {
                        dynamicInitialState_ = dynamic.state;
                        dynamicInitialCovariance_ = dynamic.poseCovariance;
                        initializer_.setState(domain::SystemState::GRAVITY_ALIGNED);
                        outcome.aligned = true;
                        outcome.dynamic = true;
                        mylog::info("[流水线] 采用动态初始化结果（{}），跳过静止对齐", dynamic.detail);
                    }
                    else
                    {
                        mylog::debug("[流水线] 动态初始化未完成: {}", dynamic.detail);
                    }
                }
            }

            if (initializer_.state() != domain::SystemState::GRAVITY_ALIGNED)
            {
                return outcome;
            }

            domain::KinematicState initialState;
            initialState.timestamp = timestamp;
            if (initialHint_)
            {
                // 重建后从上一段断裂处继续。否则每段都从原点重新出发，
                // 轨迹在段边界跳回 (0,0,0)，下游拿到的是碎片而非一条轨迹。
                // 位置与速度都取上一段的终态；零偏仍用本段重新对齐的结果，
                // 因为跨段沿用旧零偏会把上一段的误差带入新段。
                initialState.pose = initialHint_->pose;
                initialState.velocity = initialHint_->velocity;
            }
            else
            {
                initialState.pose = initializer_.alignedPose();
                initialState.pose.position.z() = config_.initialization.initialHeightMeters;
                // 默认零，适用于静止起始；运动起始的序列由配置注入真值速度。
                initialState.velocity = config_.initialization.initialVelocity;
            }
            initialState.bias = initializer_.alignedBias();

            // 动态初始化给出的姿态、速度、零偏覆盖上面那套默认值：它已经
            // 从观测中解出了运动状态，再叠一个「零速度」假设等于把它扔掉。
            if (!initialHint_ && dynamicInitialState_.has_value())
            {
                initialState.pose = dynamicInitialState_->pose;
                initialState.pose.position.z() = config_.initialization.initialHeightMeters;
                initialState.velocity = dynamicInitialState_->velocity;
                initialState.bias = dynamicInitialState_->bias;
            }

            // 初始位姿协方差：这是「估计器知不知道自己有多不确定」的第一个
            // 出口。缺它的时候，整个初始化阶段都不存在任何一致性验收。
            //
            // 静止路径的 roll/pitch 由样本统计导出；航向绕重力不可观，
            // 必须显式给大。位置是人为锚定的世界系原点，取配置的固定值。
            domain::PoseCovariance initialCovariance;
            if (config_.estimator.initialCovarianceFromInit && !initialHint_)
            {
                if (dynamicInitialState_.has_value())
                {
                    initialCovariance = dynamicInitialCovariance_;
                }
                else
                {
                    // 航向不可观：静止初始化对它没有任何信息，给一个
                    // 明确很大的值，而不是拿 roll/pitch 的精度冒充。
                    constexpr double kYawSigmaRad = 0.5;
                    const double tiltSigma = initializer_.alignedTiltSigma();
                    const double positionSigma = config_.estimator.initialPoseSigma;
                    domain::Mat6 covariance = domain::Mat6::Zero();
                    covariance(0, 0) = tiltSigma * tiltSigma;
                    covariance(1, 1) = tiltSigma * tiltSigma;
                    covariance(2, 2) = kYawSigmaRad * kYawSigmaRad;
                    covariance(3, 3) = positionSigma * positionSigma;
                    covariance(4, 4) = positionSigma * positionSigma;
                    covariance(5, 5) = positionSigma * positionSigma;
                    initialCovariance = covariance;
                }
            }

            domain::Keyframe firstKeyframe;
            firstKeyframe.id = keyframeId;
            firstKeyframe.timestamp = timestamp;
            firstKeyframe.observations = frame.observations;
            firstKeyframe.image = frame.image;

            // 首关键帧退化门控：观测太少或全部挤在图像中心附近时，三角化
            // 病态（深度不可观），初始化后视觉约束不足。保持 GRAVITY_ALIGNED
            // 等下一帧重试，而不是带病启动。
            {
                const auto &obs = frame.observations;
                if (static_cast<int>(obs.size()) < config_.initialization.minInitObservations)
                {
                    mylog::debug("[流水线] 初始化门控：观测数 {} < {}，延迟初始化", obs.size(),
                                 config_.initialization.minInitObservations);
                    return outcome;
                }

                // 射线最大夹角：优先用前端已算好的 normalized，缺失时用相机模型反投影
                std::vector<domain::Vec3> rays;
                rays.reserve(obs.size());
                for (const auto &o : obs)
                {
                    if (o.normalized.has_value())
                    {
                        rays.push_back(*o.normalized);
                    }
                    else if (auto ray = model_->unproject(o.uv))
                    {
                        rays.push_back(*ray);
                    }
                }

                double maxSpreadRad = 0.0;
                for (std::size_t i = 0; i < rays.size(); ++i)
                {
                    for (std::size_t j = i + 1; j < rays.size(); ++j)
                    {
                        const double cosAngle =
                            std::clamp(rays[i].dot(rays[j]) / (rays[i].norm() * rays[j].norm()), -1.0, 1.0);
                        maxSpreadRad = std::max(maxSpreadRad, std::acos(cosAngle));
                    }
                }

                const double minSpreadRad = config_.initialization.minInitSpreadDeg * std::numbers::pi / 180.0;
                if (maxSpreadRad < minSpreadRad)
                {
                    mylog::debug("[流水线] 初始化门控：射线最大夹角 {:.2f}° < {:.2f}°，延迟初始化",
                                 maxSpreadRad * 180.0 / std::numbers::pi, config_.initialization.minInitSpreadDeg);
                    return outcome;
                }
            }

            bool initialized = false;
            try
            {
                initialized = estimator_->initialize(firstKeyframe, initialState, initialCovariance);
            }
            catch (const std::exception &error)
            {
                mylog::error("[流水线] 估计器初始化抛出异常: {}（保持 GRAVITY_ALIGNED 等待重试）", error.what());
                return outcome;
            }

            if (!initialized)
            {
                mylog::warn("[流水线] 首帧先验注入失败，保持 GRAVITY_ALIGNED 等待下一帧重试");
                return outcome;
            }

            propagator_.reset(initialState);
            // 首帧也要进位姿图：它是这张地图的 gauge 锚点，也是下一条边的
            // 起点。若只登记后续帧，第一条边会因为 from 节点不存在而被丢弃。
            registerPoseGraphNode(firstKeyframe, initialState, initialCovariance);
            lastPoseGraphObservations_ = firstKeyframe.observations;
            lastState_ = initialState;
            lastKeyframeId_ = keyframeId;
            lastKeyframeObservations_ = frame.observations;
            lastKeyframeTimestamp_ = timestamp;
            clearImuWindow();
            tracking_ = true;
            // 先验只用于本次启动；后续若再次重置，由 reset() 重新采集当前状态。
            initialHint_.reset();

            outcome.tracking = true;
            outcome.initialPose = initialState.pose;
            return outcome;
        }

        /**
         * @brief 追踪阶段处理一帧
         *
         * @param keyframeId 本帧若成为关键帧时写入的编号
         * @param frame 当前帧（含观测与可选图像）
         * @param timestamp 当前时刻 (s)
         * @param requireImuSinceLastKeyframe 是否要求自上个成功关键帧以来至少
         *        有一条 IMU。真实序列存在采集空洞，缺失时估计器无法构建
         *        预积分因子，应跳过本帧。
         */
        FrameOutcome processFrame(domain::KeyframeId keyframeId, const domain::Frame &frame, double timestamp,
                                  bool requireImuSinceLastKeyframe = false)
        {
            FrameOutcome outcome;

            if (!valid() || !tracking_)
            {
                outcome.kind = FrameOutcome::Kind::NOT_TRACKING;
                return outcome;
            }

            if (imuWindowOverdue_)
            {
                // IMU 窗口已超过保留时限：再拖下去要么丢积分前缀（破坏
                // 「窗口覆盖自上个关键帧以来」的契约，预积分区间与关键帧
                // 时间戳错位），要么无界增长。强制插一个关键帧把这段区间
                // 完整交给估计器消费掉。视觉中断时这一帧可以没有观测——
                // 只有 IMU 因子也是有效的一步。
                outcome.decision = {true, "IMU 窗口到达保留时限，强制插入关键帧以完整消费积分区间", 0.0, 1.0};
            }
            else
            {
                outcome.decision = selector_.evaluate(frame, lastKeyframeObservations_, lastKeyframeTimestamp_);
            }
            if (!outcome.decision.isKeyframe)
            {
                outcome.kind = FrameOutcome::Kind::IGNORED;
                return outcome;
            }

            if (requireImuSinceLastKeyframe && imuWindow_.empty())
            {
                outcome.kind = FrameOutcome::Kind::KEYFRAME_SKIPPED;
                return outcome;
            }

            domain::Keyframe keyframe;
            keyframe.id = keyframeId;
            keyframe.timestamp = timestamp;
            keyframe.observations = frame.observations;
            keyframe.image = frame.image;

            domain::StepResult result;
            try
            {
                {
                    const domain::StageTimings::Scoped estimatorTimer(timings_, domain::TimingStage::kEstimator);
                    result = estimator_->addKeyframe(keyframe, imuWindow_);
                }
            }
            catch (const std::exception &error)
            {
                // 契约要求适配器自己截住第三方异常，但"契约要求"不是机制。
                // 任何穿过来的异常在这里转成失败 + 重建，否则它会一路穿到
                // 编排层之外 terminate 整个进程（旧实现在两层都做了兜底）。
                result.status = domain::StepStatus::FAILED;
                result.recovery = domain::RecoveryAction::RESET_PIPELINE;
                result.detail = std::string("估计器抛出异常: ") + error.what();
                mylog::error("[流水线] {}", result.detail);
            }
            outcome.health = result.health;
            outcome.recovery = result.recovery;

            switch (result.status)
            {
            case domain::StepStatus::OK:
                if (!result.state)
                {
                    outcome.kind = FrameOutcome::Kind::KEYFRAME_FAILED;
                    outcome.failureReason = "估计器返回 OK 但未给出状态";
                    outcome.recovery = gateRecovery(domain::RecoveryAction::RESET_PIPELINE, result.health, timestamp);
                    return outcome;
                }
                {
                    // 位姿图计时独立成段：它是唯一「随时间增长」的阶段
                    // （每次优化覆盖全历史），混在 estimator 里会让
                    // 「哪一段在变慢」变成猜谜。
                    const domain::StageTimings::Scoped poseGraphTimer(timings_, domain::TimingStage::kPoseGraph);
                    registerPoseGraphNode(keyframe, *result.state, result.poseCovariance);
                    registerPoseGraphEdge(keyframe, *result.state);
                }
                // 位姿图专用基线：无条件跟随本帧更新。@c lastKeyframeObservations_
                // 在空观测关键帧时会被刻意保留，那份保留是为关键帧决策器服务
                // 的；拿它算共视会让「从」端点与观测对不上。
                lastPoseGraphObservations_ = frame.observations;
                propagator_.reset(*result.state);
                lastState_ = *result.state;
                lastKeyframeId_ = keyframeId;
                // 空观测的关键帧不能覆盖基线：它会抹掉"上一次能比对的特征
                // 集合"，让视觉恢复后既无共视率也无视差可算。保留旧基线，
                // 恢复帧与它比较时共视率自然为 0，从而触发关键帧。
                if (!frame.observations.empty())
                {
                    lastKeyframeObservations_ = frame.observations;
                }
                lastKeyframeTimestamp_ = timestamp;
                clearImuWindow();
                consecutiveLocalRebuilds_ = 0;
                // 成功的一帧取消丢失计时：宽限是「连续失败」的容忍，而不是
                // 「累计失败次数」的预算。否则长时间运行里零星的单帧失败会
                // 累积到超时，在图像其实一直正常的情况下把坐标系切成两段。
                lostSince_ = -1.0;
                visualOutageWarned_ = false;
                graceWarned_ = false;
                outcome.pose = result.state->pose;
                outcome.poseCovariance = result.poseCovariance;
                outcome.kind = FrameOutcome::Kind::KEYFRAME_OPTIMIZED;
                return outcome;

            case domain::StepStatus::RECOVERED:
                // 估计器已局部恢复：坐标系连续，但本帧不产出位姿。
                // 刻意不更新上一关键帧基线，让下一次三角化的基线更长。
                lostSince_ = -1.0;
                visualOutageWarned_ = false;
                graceWarned_ = false;
                outcome.kind = FrameOutcome::Kind::KEYFRAME_RECOVERED;
                return outcome;

            case domain::StepStatus::SKIPPED:
                outcome.kind = FrameOutcome::Kind::KEYFRAME_SKIPPED;
                return outcome;

            case domain::StepStatus::FAILED:
                outcome.kind = FrameOutcome::Kind::KEYFRAME_FAILED;
                outcome.failureReason = result.detail;
                outcome.recovery = gateRecovery(result.recovery, result.health, timestamp);
                return outcome;
            }

            outcome.kind = FrameOutcome::Kind::KEYFRAME_FAILED;
            outcome.failureReason = "估计器返回了未知状态";
            return outcome;
        }

        /**
         * @brief 执行估计器建议的恢复动作
         *
         * @param action 动作；@c NONE 与 @c RELOCALIZE 不由本类处理
         */
        /**
         * @brief 注入重建后的初始状态先验（位置 + 速度）
         *
         * 段重建时调用：新段从上一段的终态继续，保证输出的轨迹在时间轴上
         * 连续。不调用时保持旧行为（首次初始化从原点出发）。
         */
        void setInitialStateHint(const domain::KinematicState &state) { initialHint_ = state; }

        /// 清除初始状态先验（回到「从原点开始」的行为）
        void clearInitialStateHint() { initialHint_.reset(); }

        void reset(domain::RecoveryAction action = domain::RecoveryAction::RESET_PIPELINE)
        {
            if (action == domain::RecoveryAction::NONE || action == domain::RecoveryAction::RELOCALIZE)
            {
                return;
            }

            // 就地重置也会回到未初始化状态，必须先把当前状态记下来作为重启先验，
            // 否则这条恢复路径同样会把轨迹拉回原点。
            if (lastState_)
            {
                initialHint_ = *lastState_;
            }

            if (action == domain::RecoveryAction::RESET_ESTIMATOR && factory_ && lastState_)
            {
                if (tryRebuildEstimatorInPlace())
                {
                    return;
                }
                mylog::warn("[流水线] 估计器局部重建失败，退回完整重置");
            }

            initializer_.resetSamples();
            propagator_ = domain::StatePropagator(config_.imu);
            clearImuWindow();
            initFrames_.clear();
            initImu_.clear();
            dynamicInitialState_.reset();
            dynamicInitialCovariance_.reset();
            if (dynamicInitializer_)
            {
                dynamicInitializer_->reset();
            }
            lastKeyframeObservations_.clear();
            lastKeyframeTimestamp_ = -1.0;
            lastState_.reset();
            tracking_ = false;
            initDeadline_ = -1.0;
            consecutiveLocalRebuilds_ = 0;
            ++resets_;

            // 完整重置意味着坐标系作废：这是「新一代」的开始，而不是历史的
            // 终结。旧地图的节点留在位姿图里——它仍然是一段可信的轨迹，
            // 重定位可以回来接上它。旧实现把两者混为一件事（reset 即丢弃），
            // 于是 RELOCALIZE 没有任何东西可以定位到。
            beginNewMapGeneration();
            visualOutageWarned_ = false;
            graceWarned_ = false;
            keyframesSinceOptimize_ = 0;
            lostSince_ = -1.0;

            if (!factory_)
            {
                error_ = "重建失败：未提供估计器工厂（拒绝静默回退到默认实现）";
                mylog::error("[流水线] {}", error_);
                estimator_.reset();
                model_.reset();
                return;
            }

            try
            {
                auto bundle = factory_(config_);
                if (!bundle)
                {
                    error_ = bundle.error();
                    mylog::error("[流水线] 重建估计器失败: {}", error_);
                    estimator_.reset();
                    model_.reset();
                    return;
                }
                if (adoptBundle(std::move(*bundle)))
                {
                    error_.clear();
                }
            }
            catch (const std::exception &error)
            {
                error_ = std::string("重建时工厂抛出异常: ") + error.what();
                mylog::error("[流水线] {}", error_);
                estimator_.reset();
                model_.reset();
            }
        }

        /**
         * @brief 开始新的地图世代（坐标系作废）
         *
         * 完整重置意味着旧坐标系不再可信：这是「新一代」的开始，而不是历史
         * 的终结。旧地图的节点留在位姿图里——它仍然是一段可信的轨迹。
         *
         * 世代号必须**单调递增**：新段若沿用旧段的地图号，位姿图会把两套
         * 互不相关的坐标系当成同一张图，共视边与回环边的相对位姿全部错配；
         * 位置识别器的跨地图过滤（`candidate.map != current.map`）也会失效。
         */
        void beginNewMapGeneration()
        {
            ++mapInfo_.activeMap;
            // mapCount 是世代口径，与是否注入位姿图无关：未注入位姿图时两张
            // 地图跑完，旧实现仍然报告 mapCount = 1。
            mapInfo_.mapCount = static_cast<std::size_t>(mapInfo_.activeMap) + 1;
            ++mapInfo_.revision;
            hasNodeInCurrentMap_ = false;
            if (estimator_)
            {
                estimator_->setActiveMap(mapInfo_.activeMap);
            }
        }

        /**
         * @brief 继承上一段的地图世代（坐标系连续的重建）
         *
         * 段重建时若新段从旧段终态接续，两段活在同一套世界系里：它们的节点
         * 必须落在**同一张地图**，否则段边界处的共视边会因为端点不属于同一
         * map 而被位姿图拒绝，长期一致性在每次重建处断开。
         *
         * @param map 要继承的地图世代号
         * @param hasAnchor 该世代是否已经登记过位姿图锚点
         */
        void inheritMapGeneration(domain::MapId map, bool hasAnchor)
        {
            mapInfo_.activeMap = map;
            mapInfo_.mapCount = std::max(mapInfo_.mapCount, static_cast<std::size_t>(map) + 1);
            ++mapInfo_.revision;
            hasNodeInCurrentMap_ = hasAnchor;
            if (estimator_)
            {
                estimator_->setActiveMap(mapInfo_.activeMap);
            }
        }

        [[nodiscard]] std::size_t resets() const noexcept { return resets_; }
        [[nodiscard]] std::size_t imuSamplesSinceLastKeyframe() const noexcept { return imuWindow_.size(); }
        [[nodiscard]] bool hasLastKeyframe() const noexcept { return lastKeyframeTimestamp_ >= 0.0; }

        /// 观测模型：编排层构造前端时必须使用同一个实例
        [[nodiscard]] std::shared_ptr<const domain::ICameraModel> observationModel() const noexcept { return model_; }

        /**
         * @brief 当前估计器；无效流水线返回 @c nullptr
         *
         * 返回指针而不是引用：装配失败后流水线仍然存在，任何"解引用即认为
         * 一定有效"的接口都会变成 UB 入口。调用方必须先判空（或先查
         * @c valid()）。
         */
        [[nodiscard]] const domain::IEstimator *estimator() const noexcept { return estimator_.get(); }

        [[nodiscard]] domain::KinematicState latestState() const
        {
            return lastState_.value_or(domain::KinematicState{});
        }

        [[nodiscard]] domain::HealthReport health() const
        {
            return estimator_ ? estimator_->health() : domain::HealthReport{};
        }

        [[nodiscard]] domain::EstimateSnapshot snapshot() const
        {
            return estimator_ ? estimator_->snapshot() : domain::EstimateSnapshot{};
        }

        [[nodiscard]] domain::EstimatorDiagnostics diagnostics() const
        {
            return estimator_ ? estimator_->diagnostics() : domain::EstimatorDiagnostics{};
        }

        /**
         * @brief 地图世代信息
         *
         * @c activeMap 与 @c mapCount 都是「世代」口径：@c activeMap 从 0 单调
         * 递增，@c mapCount = activeMap + 1。二者都不依赖位姿图是否在场——
         * 旧实现拿 `max(自身, poseGraph_->mapCount())` 兜底，于是未注入位姿图时
         * 两张地图跑完 @c mapCount 仍然是 1。
         *
         * 为什么不用位姿图的 `mapCount()`：那个量是「**有节点**的地图数」，
         * 与「经历过多少世代」不是一回事。重建后立刻结束的运行会产生一个
         * 没有节点的世代，两者必然不等。把它们折叠进同一个字段会让「到底
         * 断过几次」变成一个猜不出来的数。
         *
         * @c revision 是地图内容版本：登记新节点/新边、估计器就地重建、切换
         * 世代、位姿图修正历史位姿都会让它前进。
         */
        [[nodiscard]] domain::MapInfo mapInfo() const { return mapInfo_; }

        /// 位姿图（可能为空指针；调用方必须判空）
        [[nodiscard]] const domain::IPoseGraph *poseGraph() const noexcept { return poseGraph_.get(); }

        /// 位置识别器（可能为空；为空时 @c RELOCALIZE 不被执行）
        [[nodiscard]] const domain::IPlaceRecognizer *placeRecognizer() const noexcept
        {
            return placeRecognizer_.get();
        }

        /**
         * @brief 全历史长期轨迹（按地图分成段输出）
         *
         * 与 @c snapshot() 的区别是覆盖面：快照来自估计器，只覆盖固定滞后
         * 窗口；这里是位姿图，覆盖自本次运行开始的所有关键帧，包括已经被
         * 边缘化掉的那些。不同地图的位姿不在同一个坐标系里，因此返回值
         * 里每一段都带自己的 @c map，调用方不得把它们直接相减。
         */
        [[nodiscard]] std::vector<domain::PoseGraphNode> longTermTrajectory() const
        {
            return poseGraph_ ? poseGraph_->nodes() : std::vector<domain::PoseGraphNode>{};
        }

    private:
        /// 就地重建的连续上限：超过即放弃坐标系连续性
        static constexpr std::size_t kMaxConsecutiveLocalRebuilds = 3;

        /**
         * @brief 把一个成功关键帧登记为位姿图节点
         *
         * 每张地图的第一个节点不带协方差（作为 gauge 锚点），其余节点带上
         * 估计器给出的绝对协方差。位姿图的任务不是重新估计绝对位姿，而是
         * 让相对关系自洽；给锚点一个可漂移的协方差只会让整段轨迹跟着漂。
         */
        void registerPoseGraphNode(const domain::Keyframe &keyframe, const domain::KinematicState &state,
                                   const domain::PoseCovariance &covariance)
        {
            if (!poseGraph_ || !config_.map.poseGraphEnabled)
            {
                return;
            }

            domain::PoseGraphNode node;
            node.map = mapInfo_.activeMap;
            node.id = keyframe.id;
            node.timestamp = keyframe.timestamp;
            node.pose = state.pose;
            // 每张地图的首个节点是 gauge 锚点：**刻意**丢弃调用方给的首帧
            // 协方差。锚点若可漂，整段轨迹会跟着漂，而位姿图的任务是让相对
            // 关系自洽、不是重新估计绝对位姿。协方差仍然有用——它被首帧的
            // 视觉因子消费，只是不该进这张图。
            node.covariance = hasNodeInCurrentMap_ ? covariance : domain::PoseCovariance{};
            if (poseGraph_->addNode(node))
            {
                // 地图内容真的变了：版本号必须前进。否则外部消费者靠
                // revision 判断「快照是否过期」时会漏掉后续所有关键帧——
                // 它只在重建/优化时前进，而正常追踪并不重建。
                ++mapInfo_.revision;
            }
            hasNodeInCurrentMap_ = true;
        }

        /**
         * @brief 在当前帧与上一个成功关键帧之间登记一条共视边
         *
         * 必须在更新 @c lastState_ / @c lastKeyframeId_ 之前调用：它读的正是
         * 那两个「上一条边」的端点。
         */
        void registerPoseGraphEdge(const domain::Keyframe &keyframe, const domain::KinematicState &state)
        {
            if (!poseGraph_ || !config_.map.poseGraphEnabled || !lastState_ || !hasLastKeyframe())
            {
                return;
            }

            domain::PoseGraphEdge edge;
            edge.map = mapInfo_.activeMap;
            edge.from = lastKeyframeId_;
            edge.to = keyframe.id;
            edge.relative = lastState_->pose.inverse() * state.pose;
            // **不能**用 @c lastKeyframeObservations_ 算共视：那份基线在「空观测
            // 关键帧」时会刻意保留更早的一帧（给关键帧决策器用），而这条边的
            // 端点 `from` 是那个空帧。拿旧基线与新帧求交会得出一个虚高的共视数，
            // 而实际上两帧之间一个共同特征都没有——边被赋予它不配有的信息量。
            edge.sharedObservations = countSharedObservations(lastPoseGraphObservations_, keyframe.observations);
            // 共视越多，相对位姿越可信。标准差按 1/sqrt(n) 收缩（方差按 1/n），
            // 这是独立观测平均的基本关系；不用线性 1/n 是因为那会让共视 200 个点
            // 的边获得比绝对位姿还小两个量级的方差，把整张图钉死在一条边上。
            // 共视 0 时按 n=1 处理：这条边只剩位姿观测本身的约束（纯 IMU 那段），
            // 它具有最大的方差，而不是被当成无效。
            const double scale = 1.0 / std::sqrt(static_cast<double>(std::max(1, edge.sharedObservations)));
            edge.covariance = domain::defaultRelativeCovariance() * (scale * scale);
            if (!poseGraph_->addEdge(edge))
            {
                return;
            }
            ++mapInfo_.revision;
            ++keyframesSinceOptimize_;
            const int interval = config_.map.poseGraphOptimizeInterval;
            if (interval > 0 && keyframesSinceOptimize_ >= static_cast<std::size_t>(interval))
            {
                keyframesSinceOptimize_ = 0;
                if (poseGraph_->optimize())
                {
                    ++mapInfo_.revision;
                    mylog::info("[流水线] 位姿图修正了历史位姿（{} 个节点，{} 条边）", poseGraph_->nodes().size(),
                                poseGraph_->edgeCount());
                }
            }
        }

        /**
         * @brief 把估计器的恢复建议变成「本次真的该执行什么」
         *
         * 三件事在这里发生，都是契约层表达不了、必须由编排层判断的：
         *   1. 视觉退化不重建坐标系——下一帧图像依旧，重建只会反复归零；
         *   2. 丢失宽限——连续失败不足 @c lostGraceSeconds 时保持坐标系；
         *   3. @c RELOCALIZE 没有识别器时明确不执行，而不是静默换成重建。
         */
        [[nodiscard]] domain::RecoveryAction gateRecovery(domain::RecoveryAction requested,
                                                          const domain::HealthReport &health, double timestamp)
        {
            if (requested == domain::RecoveryAction::NONE)
            {
                return requested;
            }

            if (requested == domain::RecoveryAction::RELOCALIZE)
            {
                if (!placeRecognizer_)
                {
                    // 没有识别器就没有「可以重定位到的历史」。把它换成重建
                    // 等于把 RELOCALIZE 静默降级成它本来要避免的那件事。
                    mylog::warn("[流水线] 估计器请求重定位，但未注入位置识别器；保持坐标系继续追踪");
                    return domain::RecoveryAction::NONE;
                }
                return requested;
            }

            if (requested == domain::RecoveryAction::RESET_ESTIMATOR)
            {
                // 就地重建保留坐标系，代价只有一次重建，不需要宽限。
                //
                // 但仍然清掉两条告警位：估计器从「视觉退化」改口成「我自己
                // 有问题」是一个新事件，后续再退化时应当重新告警一次。
                visualOutageWarned_ = false;
                graceWarned_ = false;
                return requested;
            }

            // 以下都是 RESET_PIPELINE。
            if (health.degradation == domain::Degradation::VISUAL)
            {
                // 外部观测退化：重建坐标系对「图像是黑的」毫无作用，只会让
                // 已经在累积的轨迹反复归零。只有估计器内部失稳才值得重建。
                //
                // 告警只打一次：视觉中断会持续几十帧，每帧一条会让日志被同一条
                // 信息填满，真正的新事件反而看不见。编排层在失败路径上还会再打
                // 一条 error，所以这里的重复只会放大噪音。
                lostSince_ = -1.0;
                graceWarned_ = false;
                if (!visualOutageWarned_)
                {
                    mylog::warn("[流水线] 视觉退化请求重建，拒绝：重建不会让下一帧图像变好（{}）；"
                                "后续同类请求不再重复告警",
                                health.alertMessage);
                    visualOutageWarned_ = true;
                }
                return domain::RecoveryAction::NONE;
            }
            visualOutageWarned_ = false;

            if (config_.map.lostGraceSeconds > 0.0)
            {
                if (lostSince_ < 0.0)
                {
                    lostSince_ = timestamp;
                    graceWarned_ = false;
                }
                const double lost = timestamp - lostSince_;
                if (lost < config_.map.lostGraceSeconds)
                {
                    // 同样只告警一次：宽限期内可能连续失败几十帧，逐帧告警会
                    // 把「正在等待」变成日志噪音。
                    if (!graceWarned_)
                    {
                        mylog::warn("[流水线] 丢入宽限，保持坐标系继续尝试（窗口 {:.2f}s）",
                                    config_.map.lostGraceSeconds);
                        graceWarned_ = true;
                    }
                    return domain::RecoveryAction::NONE;
                }
                mylog::info("[流水线] 丢失 {:.2f}s 超过宽限，执行坐标系重建", lost);
            }

            graceWarned_ = false;

            lostSince_ = -1.0;
            return requested;
        }

        /// 两帧观测的共视特征数（按跨帧 ID 求交）
        [[nodiscard]] static int countSharedObservations(const std::vector<domain::Observation> &previous,
                                                         const std::vector<domain::Observation> &current)
        {
            if (previous.empty() || current.empty())
            {
                return 0;
            }
            std::unordered_set<domain::FeatureId> ids;
            ids.reserve(previous.size());
            for (const auto &observation : previous)
            {
                ids.insert(observation.id);
            }
            int shared = 0;
            for (const auto &observation : current)
            {
                if (ids.contains(observation.id))
                {
                    ++shared;
                }
            }
            return shared;
        }

        /**
         * @brief 接管工厂产出，校验完整性
         *
         * 注册表内部会校验，但 @c VioPipeline 也接受任意调用方工厂；一条
         * 返回 @c {nullptr, model} 的工厂若不被拦下，下一行 @c name() 就会
         * 空解引用。
         */
        bool adoptBundle(domain::EstimatorBundle bundle)
        {
            if (!bundle.estimator || !bundle.observationModel)
            {
                error_ = "工厂返回了不完整的 bundle（估计器或观测模型为空）";
                mylog::error("[流水线] {}", error_);
                estimator_.reset();
                model_.reset();
                return false;
            }
            estimator_ = std::move(bundle.estimator);
            model_ = std::move(bundle.observationModel);
            // 适配器需要知道自己服务的是哪一代坐标系，否则快照里的 mapId
            // 恒为 0，多地图时新旧两代的位姿无法区分。
            estimator_->setActiveMap(mapInfo_.activeMap);
            return true;
        }

        /**
         * @brief 标记 IMU 窗口是否已超过保留时限
         *
         * **不能**丢弃窗口前缀来限内存：估计器把整段窗口当作「自上个关键帧
         * 以来的 IMU」消费（预积分 + CombinedImuFactor），丢前缀会让积分
         * 时长与关键帧时间戳错位，产生一个静默的错误先验。
         *
         * 正确做法是反向施压：窗口超时限就要求下一帧必须成为关键帧，把
         * 整段区间完整交出去。静止或视觉中断导致长时间无关键帧时，
         * 内存只在到达时限前增长，然后被一次强制关键帧清空。
         */
        void noteImuWindowPressure()
        {
            if (imuWindow_.empty())
            {
                return;
            }
            const double keepSeconds = std::max(4.0 * config_.estimator.slidingWindowLag,
                                                config_.imu.maxGapFactor / std::max(1.0, config_.imu.rateHz));
            const double span = imuWindow_.back().sample.timestamp - imuWindow_.front().sample.timestamp;
            if (span > keepSeconds)
            {
                if (!imuWindowOverdue_)
                {
                    mylog::warn("[流水线] IMU 窗口已达 {:.2f}s（上限 {:.2f}s）仍无关键帧，强制下一帧插入", span,
                                keepSeconds);
                }
                imuWindowOverdue_ = true;
            }
        }

        void clearImuWindow()
        {
            imuWindow_.clear();
            imuWindowOverdue_ = false;
        }

        /**
         * @brief 用工厂重建估计器并以当前状态重新初始化（坐标系连续）
         *
         * 与完整重置的区别：保留关键帧编号、观测基线与外推基线。所有失败
         * 路径都返回 @c false 交给调用方退回完整重置，不抛异常。
         */
        bool tryRebuildEstimatorInPlace()
        {
            try
            {
                auto bundle = factory_(config_);
                if (!bundle)
                {
                    mylog::warn("[流水线] 局部重建失败: {}", bundle.error());
                    return false;
                }
                if (!bundle->estimator || !bundle->observationModel)
                {
                    mylog::warn("[流水线] 局部重建的工厂产出不完整（估计器或观测模型为空）");
                    return false;
                }
                // 只在同一种观测模型下替换：前端（例如回放的特征跟踪器）持有
                // model_ 这个 shared_ptr，换参数不同但同名的模型同样会让
                // 「产生观测的模型」与「消费观测的模型」悄悄错开。
                if (bundle->observationModel->name() != model_->name())
                {
                    mylog::warn("[流水线] 局部重建产出了不同的观测模型 ({} -> {})，退回完整重置", model_->name(),
                                bundle->observationModel->name());
                    return false;
                }

                domain::Keyframe anchor;
                anchor.id = lastKeyframeId_;
                anchor.timestamp = lastState_->timestamp;
                anchor.observations = lastKeyframeObservations_;
                if (!bundle->estimator->initialize(anchor, *lastState_))
                {
                    return false;
                }

                estimator_ = std::move(bundle->estimator);
                propagator_.reset(*lastState_);
                // **刻意保留** imuWindow_：新估计器锚定在 lastState_（上一个
                // 成功关键帧）初始化，它还没有消费这段区间。若在此清空，
                // 下一个关键帧只会拿到「重建之后」的尾段切片，而预积分因子
                // 却声称覆盖「锚点 -> 新关键帧」——积分时长与关键帧时间间隔
                // 错位，正是 trimImuWindow 那版实现被移除的原因。
                // 新估计器每次 integrate() 都会重建 pim_，因此重复交付不会
                // 造成重复积分。imuWindowOverdue_ 也一并保留，让这段区间尽快
                // 在下一次相机帧被消费掉。
                ++consecutiveLocalRebuilds_;
                ++mapInfo_.revision;
                if (consecutiveLocalRebuilds_ > kMaxConsecutiveLocalRebuilds)
                {
                    // 重建后仍持续失败：保留窗口的代价（无界增长 + 每帧完整求解）
                    // 已经超过坐标系连续性的收益。退回完整重置，让调用方重新
                    // 初始化；调用方据 resets() 仍能看到这一段被重启过。
                    mylog::error("[流水线] 连续就地重建 {} 次仍失败，放弃坐标系连续性，改为完整重置",
                                 consecutiveLocalRebuilds_);
                    return false;
                }
                ++resets_;
                mylog::info("[流水线] 估计器已局部重建，坐标系保持连续（锚点 KF #{}，保留 {} 条待积分 IMU）",
                            lastKeyframeId_, imuWindow_.size());
                return true;
            }
            catch (const std::exception &error)
            {
                mylog::warn("[流水线] 局部重建抛出异常: {}", error.what());
                return false;
            }
        }

        /// 默认工厂：按配置里的名字查询注册表
        [[nodiscard]] static domain::EstimatorFactory registryFactory()
        {
            return [](const domain::PipelineConfig &config)
            { return domain::EstimatorRegistry::instance().create(config.estimator.name, config); };
        }

        domain::PipelineConfig config_;
        domain::EstimatorFactory factory_;

        domain::Initializer initializer_;
        domain::KeyframeSelector selector_;
        domain::StatePropagator propagator_;

        std::unique_ptr<domain::IEstimator> estimator_;
        domain::StageTimings timings_;
        std::shared_ptr<const domain::ICameraModel> model_;
        /// 动态初始化实现（可为空）；只在 initialization.dynamicEnabled 时被调用
        std::unique_ptr<domain::IDynamicInitializer> dynamicInitializer_;
        /// 长期一致性容器（可为空；为空时只靠估计器窗口）
        ///
        /// 用 @c shared_ptr 而不是 @c unique_ptr：位姿图与位置识别索引都
        /// 必须**跨流水线重建存活**。丢失后重开地图时，新流水线要接着往
        /// 同一张图里写，而不是从零开始——后者会让「多地图」退化成「多次
        /// 单地图运行」。所有权留在调用方，流水线只借用。
        std::shared_ptr<domain::IPoseGraph> poseGraph_;
        /// 位置识别器（可为空；为空时 @c RELOCALIZE 不可执行）
        std::shared_ptr<domain::IPlaceRecognizer> placeRecognizer_;
        /// 地图世代记账：@c revision 由本类递增，@c mapCount 与位姿图取大
        domain::MapInfo mapInfo_{};
        /// 当前地图是否已经有锚点节点
        bool hasNodeInCurrentMap_{false};
        /// 自上次位姿图优化以来的关键帧数
        std::size_t keyframesSinceOptimize_{0};
        /// 连续丢失的起始时刻；< 0 表示未在丢失中
        double lostSince_{-1.0};
        /// 初始化窗口内缓存的观测帧（只存观测，图像视图会失效）
        std::vector<domain::Keyframe> initFrames_;
        /// 初始化窗口内的 IMU 切片
        ///
        /// 用 vector 而不是 deque：动态初始化端口接收 span，需要连续存储。
        /// 裁剪导致的内存搬移发生在初始化阶段（每帧一次、窗口几十条），
        /// 与追踪阶段的热路径无关。
        std::vector<domain::ImuSlice> initImu_;
        /// 动态初始化给出的初始状态；一旦置位就覆盖默认的零速度假设
        std::optional<domain::KinematicState> dynamicInitialState_;
        domain::PoseCovariance dynamicInitialCovariance_;

        std::vector<domain::ImuSlice> imuWindow_;
        /// IMU 窗口已超过保留时限：下一帧必须成为关键帧
        bool imuWindowOverdue_{false};
        /// 自上次成功关键帧以来连续就地重建的次数。
        ///
        /// 就地重建保留窗口（正确性所需），但如果重建后每帧都继续失败，
        /// 窗口就会按 IMU 速率无界增长，并且每帧都做一次完整求解。超过上限
        /// 后退化为完整重置：坐标系不得不作废，但内存与算力被封顶。
        std::size_t consecutiveLocalRebuilds_{0};
        std::vector<domain::Observation> lastKeyframeObservations_;
        /// 位姿图专用的「上一个关键帧观测」：无条件跟随每一帧更新
        ///
        /// 与 @c lastKeyframeObservations_ 分开是必需的：后者在空观测关键帧时
        /// 会被刻意保留（关键帧决策需要一条可比的基线），而共视数必须量的是
        /// 「这条边的两个端点之间」的真实重叠。
        std::vector<domain::Observation> lastPoseGraphObservations_;
        /// 视觉退化已告警过（限流用，避免中断期间每帧一条）
        bool visualOutageWarned_{false};
        /// 已进入丢失宽限并告警过（限流用）
        bool graceWarned_{false};
        double lastKeyframeTimestamp_{-1.0};
        domain::KeyframeId lastKeyframeId_{0};
        std::optional<domain::KinematicState> lastState_;

        /// 重建后的起点：只对「下一次初始化」生效，初始化成功后清空
        std::optional<domain::KinematicState> initialHint_;
        double initDeadline_{-1.0};
        bool tracking_{false};
        std::size_t resets_{0};
        std::string error_;
    };

} // namespace myslam::vio
