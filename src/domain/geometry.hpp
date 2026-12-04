#pragma once

/**
 * @file geometry.hpp
 * @brief 与具体后端无关的几何小工具。
 *
 * 放在 domain 层的理由：这些量（射线方向、基线角）是**世界系 → 相机系**
 * 约定的一部分，任何后端都必须用同一套定义。一旦各自手写，R 与 Rᵀ 写反
 * 不会报错，只会让门控在错误的方向上工作。
 */

#include "domain/types.hpp"
#include <cmath>
#include <numbers>

namespace myslam::domain
{

    /**
     * @brief 把相机系方向转到世界系
     *
     * @param tWc World ← Camera 位姿
     * @param cameraRay 相机系方向（不必归一化）
     *
     * 注意是左乘 @c orientation，不是它的共轭：相机系到世界系是正向旋转。
     * 写成 @c unrotate（共轭）会把方向转到「世界→相机」，基线角随之变成补角，
     * 纯旋转场景会算出非零基线，反倒把深度不可观的退化对放行。
     */
    [[nodiscard]] inline Vec3 worldRayDirection(const Pose &tWc, const Vec3 &cameraRay) noexcept
    {
        return (tWc.orientation * cameraRay).normalized();
    }

    /**
     * @brief 两条射线方向的世界系张角 (deg)
     *
     * 纯旋转（相机中心不动）时两射线平行，返回值趋近 0——这正是三角化
     * 「深度不可观」的判据。`dot` 值钳到 [-1,1] 再取 `acos`，避免数值误差
     * 让 `acos` 返回 NaN。
     */
    [[nodiscard]] inline double angleBetweenDeg(const Vec3 &dir1, const Vec3 &dir2) noexcept
    {
        return std::acos(std::clamp(dir1.normalized().dot(dir2.normalized()), -1.0, 1.0)) * 180.0 / std::numbers::pi;
    }

    /**
     * @brief 两条射线方向的夹角是否足以三角化
     *
     * `cos` 在 [0,π] 单调递减：夹角越大 ⇒ `dot` 越小。「夹角 ≥ 阈值」等价于
     * `dot ≤ cos(阈值)`。反过来判断（`dot < cos`）会把真实视差全丢掉，只留下
     * 纯旋转的退化对——这是回环三角化曾经出现过的一处符号错误。
     */
    [[nodiscard]] inline bool hasSufficientParallax(const Vec3 &dir1, const Vec3 &dir2, double minAngleRad) noexcept
    {
        return dir1.normalized().dot(dir2.normalized()) <= std::cos(minAngleRad);
    }

} // namespace myslam::domain
