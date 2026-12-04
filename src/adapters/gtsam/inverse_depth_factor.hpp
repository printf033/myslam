#pragma once

/**
 * @file inverse_depth_factor.hpp
 * @brief 锚定逆深度路标的投影因子。
 *
 * @par 为什么要另一个投影因子
 *
 * @c gtsam::GenericProjectionFactor 把路标参数化成世界系 3D 点，配一个各向同性
 * 先验。在「远、慢、小基线」的观测条件下，深度的不确定性沿视线方向拉伸成
 * 一个很长的椭球，而各向同性先验会把这个椭球硬压成球——于是点被拽到一个
 * 错误的距离上，重投影残差随之变大，门控再把它当外点剔掉。
 *
 * 逆深度参数化把「深度的不确定」变成「逆深度的一个分量」，于是：
 *   - 远点（rho → 0）在数值上是良态的，不会出现 1/z 发散；
 *   - 深度的不确定性可以独立于横向位置表达，先验不必强行拉平它；
 *   - 观测欠定时，退化方向沿视线而不是沿某个笛卡尔轴。
 *
 * @par 锚定的含义
 *
 * 路标参数存在**锚点相机的归一化平面**上：@c (u, v, rho)，其中
 * @c rho = 1/depth。锚点位姿在三角化时刻固定下来，不进入优化。代价是锚点
 * 自身的误差被固化；在固定滞后窗口（秒级）里这个代价远小于收益，而窗口
 * 之外的变量本来就会被边缘化。
 *
 * @par 为什么用数值雅可比
 *
 * 解析雅可比要穿过「逆深度 → 锚点相机系 → 世界系 → 当前相机系 → 像素」
 * 四层复合，还要乘上 bodyPSensor 外参。符号写错不会报错，只会让优化在
 * 错误的方向上收敛。数值微分的代价是每个观测多算 18 次投影，在几十个
 * 观测的量级上可以接受。
 */

#include <algorithm>
#include <cmath>
#include <functional>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/geometry/Cal3_S2.h>
#include <gtsam/geometry/Point2.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>
#include <memory>

namespace myslam::adapters
{

    /**
     * @brief 锚定逆深度投影因子：X(pose) × L(u, v, rho) -> 像素
     */
    class InverseDepthProjectionFactor final : public ::gtsam::NoiseModelFactor2<::gtsam::Pose3, ::gtsam::Vector3>
    {
    public:
        using Base = ::gtsam::NoiseModelFactor2<::gtsam::Pose3, ::gtsam::Vector3>;

        /**
         * @param poseKey 关键帧位姿（World ← Body）
         * @param landmarkKey 路标（u, v, rho）
         * @param measured 像素观测
         * @param model 观测噪声（可含鲁棒核）
         * @param bodyPSensor 相机相对机身的固定外参
         * @param anchorPose 锚点时刻的相机位姿（World ← Camera），固定不入优化
         * @param K 针孔标定
         */
        InverseDepthProjectionFactor(::gtsam::Key poseKey, ::gtsam::Key landmarkKey, const ::gtsam::Point2 &measured,
                                     const ::gtsam::SharedNoiseModel &model, const ::gtsam::Pose3 &bodyPSensor,
                                     const ::gtsam::Pose3 &anchorPose, ::gtsam::Cal3_S2::shared_ptr K)
            : Base(model, poseKey, landmarkKey),
              bodyPSensor_(bodyPSensor),
              anchorPose_(anchorPose),
              K_(std::move(K)),
              measured_(measured)
        {
        }

        [[nodiscard]] ::gtsam::NonlinearFactor::shared_ptr clone() const override
        {
            return std::make_shared<InverseDepthProjectionFactor>(*this);
        }

        /**
         * @brief 把逆深度参数还原成世界系点（供门控与导出使用）
         *
         * 与 evaluateError 用同一套公式，因此门控看到的点就是优化器看到的点。
         */
        [[nodiscard]] ::gtsam::Point3 worldPoint(const ::gtsam::Vector3 &inverseDepth) const
        {
            const double rho = softInverseDepth(inverseDepth(2));
            const ::gtsam::Point3 inAnchor(inverseDepth(0) / rho, inverseDepth(1) / rho, 1.0 / rho);
            return anchorPose_.transformFrom(inAnchor);
        }

        /**
         * @brief 逆深度的软下界（处处可导）
         *
         * @c max(rho, eps) 在 rho = eps 处有一个硬拐点：两侧导数为 1 与 0，
         * 二阶信息（以及依赖差分的求解器）在拐点附近会看到突变；rho 远小于
         * eps 时函数完全平坦，数值上等同于「参数被冻结」。
         *
         * @c 0.5·(rho + sqrt(rho² + 4ε²)) 处处可导：rho >> ε 时 ≈ rho，
         * rho <= 0 时仍给出正深度，且 @c d(rho_eff)/d(rho) >= 0.5。
         *
         * 需要说明的是：rho <= 0 对应「点被推到无穷远」，此时点在世界系里
         * 的位置发散，重投影对 rho 的敏感度本来就会趋于 0（无穷远点不受平移
         * 影响）。这层软下界解决的是**函数形态**（连续、无硬平台），不是
         * 「让无穷远点重新可观测」——后者需要视觉观测本身提供基线。
         */
        [[nodiscard]] static double softInverseDepth(double rho) noexcept
        {
            constexpr double kEpsilon = 1e-6;
            return 0.5 * (rho + std::sqrt(rho * rho + 4.0 * kEpsilon * kEpsilon));
        }

        [[nodiscard]] ::gtsam::Vector evaluateError(const ::gtsam::Pose3 &tWb, const ::gtsam::Vector3 &inverseDepth,
                                                    ::gtsam::OptionalMatrixType H1 = nullptr,
                                                    ::gtsam::OptionalMatrixType H2 = nullptr) const override
        {
            // 点在相机后方时返回**有界**大残差并置零雅可比，与 gtsam
            // `GenericProjectionFactor` 的 cheirality 分支同构。
            //
            // 旧实现用 `max(z, 1e-6)`：z < 0 时残差被推到 `fx·x·1e6`（≈1e9 px）、
            // 雅可比同量级。Huber 把它降权到 ~1e-9，但**行范数仍是 1e4–1e8**，
            // 进 iSAM2 的 Cholesky 分解会显著恶化条件数（其余因子都是 O(1)–O(10)）。
            const ::gtsam::Point3 ptW = worldPoint(inverseDepth);
            const ::gtsam::Pose3 tWc = tWb.compose(bodyPSensor_);
            const ::gtsam::Point3 ptC = tWc.transformTo(ptW);
            if (!(ptC.z() > kMinDepth) || !ptC.allFinite())
            {
                if (H1)
                {
                    *H1 = Eigen::MatrixXd::Zero(2, 6);
                }
                if (H2)
                {
                    *H2 = Eigen::MatrixXd::Zero(2, 3);
                }
                return ::gtsam::Vector2::Constant(2.0 * K_->fx());
            }

            const std::function<::gtsam::Vector(const ::gtsam::Pose3 &, const ::gtsam::Vector3 &)> errorFunction =
                [this](const ::gtsam::Pose3 &pose, const ::gtsam::Vector3 &landmark) -> ::gtsam::Vector
            { return this->project(pose, landmark); };

            if (H1)
            {
                *H1 = ::gtsam::numericalDerivative21(errorFunction, tWb, inverseDepth);
            }
            if (H2)
            {
                *H2 = ::gtsam::numericalDerivative22(errorFunction, tWb, inverseDepth);
            }
            return project(tWb, inverseDepth);
        }

        /// 逆深度下界：低于它视为「点在相机后方」，由 evaluateError 的 cheirality 分支处理
        static constexpr double kMinInverseDepth = 1e-6;
        /// 相机前方的最小深度 (m)：低于它时重投影无意义
        static constexpr double kMinDepth = 1e-6;

    private:
        [[nodiscard]] ::gtsam::Vector project(const ::gtsam::Pose3 &tWb, const ::gtsam::Vector3 &inverseDepth) const
        {
            const ::gtsam::Point3 ptW = worldPoint(inverseDepth);
            const ::gtsam::Pose3 tWc = tWb.compose(bodyPSensor_);
            const ::gtsam::Point3 ptC = tWc.transformTo(ptW);

            // z 已在 evaluateError 里做过 cheirality 判定，这里只需保留一个
            // 数值下限防止除零（正常路径下不会触及）。
            const double z = std::max(ptC.z(), kMinDepth);
            const ::gtsam::Vector2 predicted(K_->fx() * ptC.x() / z + K_->px(), K_->fy() * ptC.y() / z + K_->py());
            return predicted - measured_;
        }

        ::gtsam::Pose3 bodyPSensor_;
        ::gtsam::Pose3 anchorPose_;
        ::gtsam::Cal3_S2::shared_ptr K_;
        ::gtsam::Point2 measured_;
    };

} // namespace myslam::adapters
