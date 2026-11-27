/**
 * @file test_loop_closure.cpp
 * @brief 回环约束的构建与相对性回归测试。
 *
 * 与 @c test_pose_graph 分开的理由：本文件需要 OpenCV（检测器配置）与
 * gtsam 适配器（位姿图）同时在场，链接 @c myslam::replay。它盯住三件事：
 *   - 领域配置到检测器配置的映射不漏字段；
 *   - 回环约束到边只在一处定义（在线与离线共用），字段语义不分叉；
 *   - 约束表达的是**两关键帧之间的相对位姿**，对整体刚体变换不变——
 *     位姿图修正历史位姿不会让它失效。
 */

#include "adapters/gtsam/pose_graph.hpp"
#include "adapters/register_builtin.hpp"
#include "app/loop_closure.hpp"
#include "domain/camera_model.hpp"
#include "domain/config.hpp"
#include "domain/types.hpp"
#include "frontend/orb_loop_detector.hpp"
#include "pipeline/pipeline.hpp"
#include <cmath>
#include <cstdio>

namespace
{

    int g_checks = 0;
    int g_failures = 0;

    void expectTrue(bool condition, const char *what)
    {
        ++g_checks;
        if (!condition)
        {
            ++g_failures;
            std::fprintf(stderr, "FAIL: %s\n", what);
        }
    }

    myslam::domain::Pose makePose(double x, double y, double z)
    {
        myslam::domain::Pose pose;
        pose.position = myslam::domain::Vec3(x, y, z);
        return pose;
    }

    myslam::domain::Pose rigidTransform(double x, double y, double z, double yaw)
    {
        myslam::domain::Pose pose;
        pose.position = myslam::domain::Vec3(x, y, z);
        pose.orientation = Eigen::Quaterniond(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));
        return pose;
    }

    /// 建一条 0..n-1 的链并加一条 from=n-1 到 0 的回环边，返回优化后的位姿
    std::vector<myslam::domain::Pose> buildAndOptimize(const std::vector<myslam::domain::Pose> &nodes,
                                                       const myslam::domain::Pose &loopRelative)
    {
        myslam::adapters::GtsamPoseGraph graph;
        for (std::size_t i = 0; i < nodes.size(); ++i)
        {
            myslam::domain::PoseGraphNode node;
            node.map = 0;
            node.id = static_cast<myslam::domain::KeyframeId>(i);
            node.pose = nodes[i];
            node.covariance = i == 0 ? myslam::domain::PoseCovariance{} : myslam::domain::Mat6::Identity();
            graph.addNode(node);
            if (i > 0)
            {
                myslam::domain::PoseGraphEdge edge;
                edge.map = 0;
                edge.from = static_cast<myslam::domain::KeyframeId>(i - 1);
                edge.to = static_cast<myslam::domain::KeyframeId>(i);
                edge.relative = nodes[i - 1].inverse() * nodes[i];
                edge.covariance = myslam::domain::defaultRelativeCovariance();
                edge.sharedObservations = 50;
                graph.addEdge(edge);
            }
        }
        myslam::domain::PoseGraphEdge loop;
        loop.map = 0;
        loop.from = static_cast<myslam::domain::KeyframeId>(nodes.size() - 1);
        loop.to = 0;
        loop.relative = loopRelative;
        loop.covariance = myslam::domain::defaultRelativeCovariance() * 1e-3;
        loop.sharedObservations = 200;
        loop.loopClosure = true;
        graph.addEdge(loop);
        graph.optimize();

        std::vector<myslam::domain::Pose> out;
        out.reserve(graph.nodes().size());
        for (const auto &node : graph.nodes())
        {
            out.push_back(node.pose);
        }
        return out;
    }

} // namespace

int main()
{
    using namespace myslam;

    // ------------------------------------------------------------------
    // 领域配置 -> 检测器配置：每个字段都必须真的搬过去
    // ------------------------------------------------------------------
    {
        domain::LoopClosureConfig config;
        config.enabled = true;
        config.featuresPerFrame = 1234;
        config.searchRadiusMeters = 7.5;
        config.minTimeGapSeconds = 11.0;
        config.minInliers = 22;
        config.maxReprojectionPx = 3.5;
        config.maxIndexedKeyframes = 777;

        const frontend::LoopDetectorConfig mapped = frontend::makeLoopDetectorConfig(config);
        expectTrue(mapped.featuresPerFrame == 1234, "featuresPerFrame is carried over");
        expectTrue(std::abs(mapped.searchRadiusMeters - 7.5) < 1e-12, "searchRadiusMeters is carried over");
        expectTrue(std::abs(mapped.minTimeGapSeconds - 11.0) < 1e-12, "minTimeGapSeconds is carried over");
        expectTrue(mapped.minInliers == 22, "minInliers is carried over");
        expectTrue(std::abs(mapped.maxReprojectionPx - 3.5) < 1e-12, "maxReprojectionPx is carried over");
        expectTrue(mapped.maxIndexedKeyframes == 777, "maxIndexedKeyframes is carried over");
    }

    // ------------------------------------------------------------------
    // 回环约束 -> 位姿图边：字段语义只在一处定义
    // ------------------------------------------------------------------
    {
        const camera::CameraIntrinsics intrinsics;
        const auto model = domain::makeCameraModel(intrinsics);
        const frontend::OrbLoopDetector detector(model, domain::Pose{}, frontend::LoopDetectorConfig{});

        frontend::LoopConstraint loop;
        loop.from = 3;
        loop.to = 9;
        loop.inliers = 40;
        loop.relative = makePose(0.5, -0.25, 0.1);

        const domain::PoseGraphEdge edge = app::makeLoopEdge(loop, /*map=*/2, detector);
        expectTrue(edge.map == 2, "the edge keeps the requested map generation");
        expectTrue(edge.from == 3 && edge.to == 9, "the edge keeps the constraint endpoints");
        expectTrue(edge.loopClosure, "loop edges are marked as loop closures");
        expectTrue(edge.sharedObservations == 40, "inliers become shared observations");
        expectTrue((edge.relative.position - loop.relative.position).norm() < 1e-12,
                   "the relative pose is copied verbatim");
        expectTrue((edge.covariance - detector.loopCovariance(40)).norm() < 1e-12,
                   "the covariance comes from the detector's inlier-scaled model");
    }

    // ------------------------------------------------------------------
    // 相对约束对整体刚体变换不变：位姿图修正历史位姿不会让它失效
    //
    // 同一组相对观测、同一条回环边，把全部节点位姿整体乘一个刚体 T，
    // 优化结果应该只差同一个 T。若约束偷偷依赖了世界系绝对位姿，
    // 这一条会立刻失败。
    // ------------------------------------------------------------------
    {
        const std::vector<domain::Pose> nodes = {makePose(0.0, 0.0, 0.0), makePose(10.0, 0.0, 0.0),
                                                 makePose(10.0, 10.0, 0.0), makePose(0.0, 2.0, 0.0)};
        const domain::Pose loopRelative; // 真值：回到起点

        const std::vector<domain::Pose> plain = buildAndOptimize(nodes, loopRelative);

        const domain::Pose frame = rigidTransform(100.0, -50.0, 7.0, 1.1);
        std::vector<domain::Pose> moved;
        moved.reserve(nodes.size());
        for (const domain::Pose &pose : nodes)
        {
            moved.push_back(frame * pose);
        }
        const std::vector<domain::Pose> movedOptimized = buildAndOptimize(moved, loopRelative);

        expectTrue(plain.size() == movedOptimized.size() && plain.size() == nodes.size(),
                   "both graphs keep every node");
        double worst = 0.0;
        for (std::size_t i = 0; i < plain.size() && i < movedOptimized.size(); ++i)
        {
            const domain::Pose recovered = frame.inverse() * movedOptimized[i];
            worst = std::max(worst, (recovered.position - plain[i].position).norm());
            worst = std::max(worst, recovered.orientation.angularDistance(plain[i].orientation));
        }
        expectTrue(worst < 1e-9, "the same relative loop constraint is invariant to a global rigid transform");

        // 并且这条回环确实起了作用：闭合误差被压下去
        const double closure = (plain.back().position - plain.front().position).norm();
        expectTrue(closure < 0.5, "the loop constraint still closes the path after the transform");
    }

    // ------------------------------------------------------------------
    // 地图世代：作废重建必须递增，连续重建必须继承
    //
    // 新段的流水线从 activeMap = 0 开始。若作废重建不递增，两套互不相关的
    // 坐标系会共用同一个 map 号，位姿图把它们的相对位姿当成同一张图来约束。
    // ------------------------------------------------------------------
    {
        adapters::registerBuiltinEstimators();
        domain::PipelineConfig config;
        config.estimator.name = "imu_only";
        config.map.poseGraphEnabled = false;

        vio::VioPipeline pipeline(config);
        expectTrue(pipeline.valid(), "a stub pipeline assembles for the generation test");
        expectTrue(pipeline.mapInfo().activeMap == 0, "a fresh pipeline starts in map generation 0");

        pipeline.beginNewMapGeneration();
        expectTrue(pipeline.mapInfo().activeMap == 1, "discarding the frame of reference bumps the generation");
        expectTrue(pipeline.mapInfo().mapCount == 2, "the map count follows the generation");

        pipeline.inheritMapGeneration(0, /*hasAnchor=*/true);
        expectTrue(pipeline.mapInfo().activeMap == 0, "a continuous restart inherits the previous generation");
        expectTrue(pipeline.mapInfo().mapCount == 2, "inheriting does not shrink the recorded map count");
    }

    std::printf("checks=%d failures=%d\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
