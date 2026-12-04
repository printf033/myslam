#pragma once

/**
 * @file imu_only_estimator.hpp
 * @brief 纯 IMU 航位推算后端：注册表的第二个实现，用于验证可替换性。
 *
 * 它不做任何视觉约束——视觉观测只被计数用于诊断。存在的意义不是精度，而是
 * 证明「换后端不改流水线」在类型与构建层面都成立：同一份 @c VioPipeline、
 * 同一个 @c domain::ISensorSource，只把 @c estimator.name 从 @c gtsam_fixed_lag 换成
 * @c imu_only，整个程序仍能编译、初始化、产出轨迹。
 *
 * 它也是 A/B 的基线：当某个新优化器表现异常时，切换到本实现可以立刻区分
 * 「估计器的问题」与「数据/时间同步的问题」。
 */

#include "domain/camera_model.hpp"
#include "domain/config.hpp"
#include "domain/health_monitor.hpp"
#include "domain/ports.hpp"
#include "domain/propagator.hpp"
#include "domain/status.hpp"
#include "domain/types.hpp"
#include "logger.hpp"
#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <span>
#include <string_view>

namespace myslam::adapters
{

    /**
     * @brief 欧拉积分 + 零偏补偿的 IMU 航位推算
     */
    class ImuOnlyEstimator final : public domain::IEstimator
    {
    public:
        explicit ImuOnlyEstimator(const domain::PipelineConfig &config)
            // 复用领域层的高频外推器：此前本类自己写了一份欧拉积分
            // （R←R⊗Exp(ωdt)、a_w=R(a−ba)+g、p += v dt + ½a dt²），与
            // domain::StatePropagator 逐行相同。两份公式一旦需要修正
            // （例如时间戳语义、步长异常处理），必然只改一处。
            : propagator_(config.imu),
              healthMonitor_(config.health)
        {
        }

        [[nodiscard]] std::string_view name() const noexcept override { return "imu_only"; }

        [[nodiscard]] domain::MapId activeMap() const noexcept override { return activeMap_; }

        void setActiveMap(domain::MapId map) noexcept override { activeMap_ = map; }

        bool initialize(const domain::Keyframe &firstKeyframe, const domain::KinematicState &initialState,
                        const domain::PoseCovariance &initialCovariance = {}) override
        {
            // 纯 IMU 航位推算不作协方差传播，先验协方差对它没有意义，
            // 显式忽略而不是默默接受一个永远不会被用的值。
            (void)initialCovariance;
            state_ = initialState;
            propagator_.reset(initialState);
            firstKeyframeId_ = firstKeyframe.id;
            keyframeCount_ = 1;
            history_.clear();
            history_.push_back({firstKeyframe.id, initialState.timestamp, initialState.pose, std::nullopt, activeMap_});
            healthMonitor_.reset();
            return true;
        }

        domain::StepResult addKeyframe(const domain::Keyframe &keyframe, std::span<const domain::ImuSlice> imu) override
        {
            domain::StepResult result;

            if (imu.empty())
            {
                result.status = domain::StepStatus::SKIPPED;
                result.detail = "没有 IMU 数据可供积分";
                return result;
            }

            for (const domain::ImuSlice &slice : imu)
            {
                state_ = propagator_.propagate(slice);
            }

            ++keyframeCount_;
            visualObservations_ = keyframe.observations.size();
            if (keyframeCount_ % 20 == 0)
            {
                mylog::debug("[IMU-only] KF #{}: 积分 {} 条 IMU，纯惯性外推，视觉观测 {} 个（未参与约束）", keyframe.id,
                             imu.size(), visualObservations_);
            }

            // 健康上报：纯航位推的误差按 t²/t³ 增长，但「速度跳变」「零偏发散」
            // 这类硬失败仍然有意义。视觉观测本就不参与约束，因此把活跃特征数
            // 当成「不受限」传给诊断器——用 visualObservations_ 会因为视觉天然
            // 不被使用而永远报降级。
            lastHealth_ = healthMonitor_.inspect(state_, std::numeric_limits<std::size_t>::max());

            history_.push_back({keyframe.id, state_.timestamp, state_.pose, std::nullopt, activeMap_});
            while (history_.size() > kMaxHistoryKeyframes)
            {
                history_.pop_front();
            }

            result.status = domain::StepStatus::OK;
            result.recovery = domain::RecoveryAction::NONE;
            result.state = state_;
            result.health = lastHealth_;
            return result;
        }

        [[nodiscard]] domain::KinematicState latestState() const override { return state_; }

        [[nodiscard]] domain::HealthReport health() const override { return lastHealth_; }

        /**
         * @brief 快照：本后端实际拥有的每当键帧
         *
         * 旧实现恒返回 `{firstKeyframeId_, state_.timestamp, state_.pose}`：
         * id 与位姿/时间不匹配，同一个 id 被反复报告。导出轨迹与时间关联
         * 因此全部落空，A/B 对比时这条基线在结构上是不可评估的。
         */
        [[nodiscard]] domain::EstimateSnapshot snapshot() const override
        {
            domain::EstimateSnapshot snapshot;
            snapshot.keyframes.assign(history_.begin(), history_.end());
            return snapshot;
        }

        [[nodiscard]] domain::EstimatorDiagnostics diagnostics() const override { return {0, 0, 0, 0}; }

    private:
        /// 快照保留的关键帧上限：纯航位推没有滑动窗口，必须自己截断
        static constexpr std::size_t kMaxHistoryKeyframes = 2000;

        domain::StatePropagator propagator_;
        domain::HealthMonitor healthMonitor_;
        domain::HealthReport lastHealth_{};
        /// 每当键帧的快照（id、时间、位姿三者严格对应）
        std::deque<domain::KeyframeState> history_;
        domain::KinematicState state_{};
        domain::KeyframeId firstKeyframeId_{0};
        std::size_t keyframeCount_{0};
        std::size_t visualObservations_{0};
        /// 当前地图编号：由编排层通过 @c setActiveMap 设定
        domain::MapId activeMap_{0};
    };

} // namespace myslam::adapters
