#pragma once

/**
 * @file outlier_revival.hpp
 * @brief 外点标记的撤销判定：把「标记」从终态改回待观察。
 *
 * @par 为什么需要撤销
 *
 * 被标记为外点的路标不再参与因子构建，因此它的三维坐标从此冻结。若当初的
 * 标记是错的——弱视差下深度尚未收敛、瞬时遮挡、χ² 因协方差偏小而误杀——
 * 这个错误没有自愈路径：路标既不被优化，也不被重新检验，只能等它随窗口
 * 滑出被删除。χ² 门控的本意是「拒绝当前不可信的观测」，不是「永久否定
 * 一个路标」；撤销机制补的正是这个缺口。
 *
 * @par 为什么判定独立于估计器
 *
 * 规则本身不含任何几何或 GTSAM 概念，只有「连续多少次残差回落到门限内」。
 * 抽成领域层的纯逻辑后可以逐条喂残差序列做单元测试——否则这条路径只能
 * 靠真实数据里的偶发误杀来覆盖，而那种覆盖既不可复现也不可归因。
 *
 * @par 不对称性
 *
 * 标记要求连续 @c outlierStreakThreshold 帧超限（默认 3），撤销要求更多帧
 * （默认 6）自洽。这种不对称是刻意的：错误标记的代价是永久丢点，而反复
 * 翻转会让路标在「建因子 / 不建因子」之间抖动，破坏优化的可预测性。撤销
 * 慢一点没有代价——路标本来就在多等几帧。
 *
 * @par 边界行为
 *
 * - 阈值 <= 0：关闭撤销，@c observe 恒返回 false，也不记录任何计数。
 * - 残差 <= @c reviveLimit：计数 +1，达到阈值即撤销。
 * - 残差 >= @c clearLimit：计数清零。这是唯一真正的反向证据。
 * - 残差落在两者之间（滞留带宽）：既不加分也不清零。没有这个死区，
 *   残差在单一门限附近抖动的路标会在「标记 / 撤销」之间形成极限环。
 * - 残差非有限（投影失败 / 深度越界）：同滞留带宽，不得惩罚。几何暂时
 *   不可投影不是「证据反向」，用清零去惩罚它会让可恢复的路标反复归零。
 *
 * 约束：只依赖领域类型。
 */

#include "domain/types.hpp"
#include <cmath>
#include <unordered_map>

namespace myslam::domain
{

    /**
     * @brief 按连续帧累计「残差回落」证据的撤销判定器
     */
    class OutlierRevival
    {
    public:
        explicit OutlierRevival(int streakThreshold = 6) noexcept
            : threshold_(streakThreshold)
        {
        }

        /**
         * @brief 喂入一次观测残差，返回该路标是否应被撤销外点标记
         *
         * @param id          路标编号
         * @param residualPx  优化后的重投影残差（像素）
         * @param reviveLimit 撤销门限：残差小于等于它才算「自洽」
         * @param clearLimit  清零门限：残差大于等于它才推翻已有证据
         * @return true 表示证据已足够，调用方应清除该路标的外点标记
         */
        bool observe(LandmarkId id, double residualPx, double reviveLimit, double clearLimit)
        {
            if (threshold_ <= 0 || !std::isfinite(residualPx))
            {
                return false;
            }
            if (residualPx >= clearLimit)
            {
                streaks_.erase(id);
                return false;
            }
            if (residualPx > reviveLimit)
            {
                // 滞留带宽：既不加速撤销，也不惩罚。这里不清零是刻意的。
                return false;
            }

            int &streak = streaks_[id];
            ++streak;
            if (streak < threshold_)
            {
                return false;
            }
            streaks_.erase(id);
            return true;
        }

        /// 路标被边缘化删除或标记被清除时，丢弃它的累计证据
        void forget(LandmarkId id) noexcept { streaks_.erase(id); }

        void reset() noexcept { streaks_.clear(); }

        [[nodiscard]] int streak(LandmarkId id) const
        {
            const auto it = streaks_.find(id);
            return it == streaks_.end() ? 0 : it->second;
        }

        [[nodiscard]] int threshold() const noexcept { return threshold_; }
        /// 当前正在累积证据的路标数（诊断用）
        [[nodiscard]] std::size_t trackedCount() const noexcept { return streaks_.size(); }

    private:
        int threshold_{6};
        std::unordered_map<LandmarkId, int> streaks_;
    };

} // namespace myslam::domain
