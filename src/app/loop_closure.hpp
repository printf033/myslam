#pragma once

/**
 * @file loop_closure.hpp
 * @brief 回环约束到领域位姿图边的唯一转换点。
 *
 * @par 为什么单独成文件
 *
 * 在线回放与离线示例都要把 @c frontend::LoopConstraint 包装成
 * @c domain::PoseGraphEdge。两处各写一遍会在 @c loopClosure 标记、协方差
 * 口径、@c sharedObservations 语义上慢慢分叉，而分叉不会让任何断言失败：
 * 位姿图仍然能优化，只是回环边的权重悄悄变了。把转换收在这里，语义只有
 * 一处定义。
 *
 * 约束本身是**两关键帧之间的相对位姿**（检测器在候选帧机体系里解 PnP 得到），
 * 不依赖任何世界系绝对坐标——因此位姿图如何修正历史节点，都不会让这条边
 * 失去意义。
 */

#include "domain/pose_graph.hpp"
#include "domain/types.hpp"
#include "frontend/orb_loop_detector.hpp"

namespace myslam::app
{

    /**
     * @brief 把一条通过几何验证的回环约束包装成位姿图边
     *
     * @param loop    检测器输出的相对约束（from → to）
     * @param map     约束所属地图世代；两端节点必须都在这一张地图里
     * @param detector 协方差来源：按 PnP 内点数折算
     */
    [[nodiscard]] inline domain::PoseGraphEdge makeLoopEdge(const frontend::LoopConstraint &loop, domain::MapId map,
                                                            const frontend::OrbLoopDetector &detector)
    {
        domain::PoseGraphEdge edge;
        edge.map = map;
        edge.from = loop.from;
        edge.to = loop.to;
        edge.relative = loop.relative;
        edge.covariance = detector.loopCovariance(loop.inliers);
        edge.sharedObservations = loop.inliers;
        edge.loopClosure = true;
        return edge;
    }

} // namespace myslam::app
