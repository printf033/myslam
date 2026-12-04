/**
 * @file 7_outlier_audit.cpp
 * @brief 外点标记审计：用 mocap 真值复核每一次「这个观测不可信」的判定。
 *
 * @par 这个工具回答什么问题
 *
 * VIO 的外点剔除是一次不可复核的决策：系统断定某个观测不可信并把它剔除，
 * 但没有任何机制回头验证这个断定是否正确。外点没有标签，所以这个错误率
 * 从来不被测量——它不是被忽略了，而是**无法测量**。
 *
 * 带 mocap 的数据集把这个能力还给我们：同一时刻有一条独立于估计器的真值
 * 位姿。用它重新投影被剔除的观测，如果残差仍然很小，那次剔除就是错的。
 *
 * @par 为什么必须在 C++ 里做
 *
 * 重投影必须用**与估计器完全相同**的相机模型。TUM VI 的 cam0 是等距鱼眼，
 * 用针孔近似会让残差整体偏移几个像素，而这个偏移正好与被审计的量同量级。
 * 因此这里复用 @c domain::makeCameraModel 与同一份内参，而不是在 Python 里
 * 重写一遍投影。
 *
 * @par 三个判定档位
 *
 * 输出按三档划分，对应三种处置：
 * - @c r_gt < reviveLimit（默认 4 px）：明确误标。撤销机制如果生效，
 *   这些路标本该被救回来。这一档的大小直接衡量撤销机制的价值。
 * - @c reviveLimit <= r_gt < softLimit（默认 8 px）：边界。撤销机制救不回来，
 *   但剔除本身也谈不上错。
 * - @c r_gt >= softLimit：剔除合理。
 *
 * @par 坐标系的处理
 *
 * 路标坐标与估计位姿都在**估计坐标系**里。真值位姿在 mocap 坐标系里，两者
 * 差一个刚体变换。这里用估计轨迹与真值轨迹做 Umeyama 对齐（不估尺度），
 * 再把真值位姿搬到估计坐标系——与 ATE 评估用的是同一套对齐约定，所以两边
 * 的口径一致。
 *
 * 用法：
 *   7_outlier_audit <序列目录> --config config/tum_vi.lua \
 *                   --traj build-release/tumvi_room1.tum --audit /tmp/audit/room1.csv
 */

#include "app/trajectory_eval.hpp"
#include "config/lua_config.hpp"
#include "domain/camera_model.hpp"
#include "domain/config.hpp"
#include "domain/types.hpp"
#include "logger.hpp"
#include "sensor/mav0_dataset.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <format>
#include <fstream>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace
{

    using myslam::domain::Mat3;
    using myslam::domain::Pose;
    using myslam::domain::Vec2;
    using myslam::domain::Vec3;

    /// 一次外点标记的决策现场
    struct AuditEvent
    {
        double timestamp{0.0};
        std::size_t landmarkId{0};
        Vec2 uv{};
        Pose bodyPose{};
        Vec3 landmarkWorld{};
        double residualPx{0.0};
        double frameMedianPx{0.0};
        std::string path;
    };

    /// 估计轨迹上的一个采样（时间戳 + 体位姿）
    struct TrajectoryPose
    {
        double timestamp{0.0};
        Pose pose{};
    };

    /// 一条被审计记录的结果
    struct AuditedEvent
    {
        AuditEvent event;
        double residualGt{0.0};
        bool hadGtPose{false};
    };

    [[nodiscard]] std::vector<std::string> splitCsv(const std::string &line)
    {
        std::vector<std::string> fields;
        std::string field;
        std::istringstream stream(line);
        while (std::getline(stream, field, ','))
        {
            fields.push_back(field);
        }
        return fields;
    }

    /**
     * @brief 读审计 CSV
     *
     * 以 # 开头的行是元信息（外参、门限），这里跳过——审计工具自己从配置拿
     * 内参，从序列拿真值，不依赖 CSV 自述的任何数值，避免「用被测者的话给自己
     * 作证」。表头行以 t 开头，同样跳过。
     */
    [[nodiscard]] std::vector<AuditEvent> loadAuditCsv(const std::string &path, std::string &error)
    {
        std::vector<AuditEvent> events;
        std::ifstream in(path);
        if (!in)
        {
            error = std::format("无法打开审计文件: {}", path);
            return events;
        }

        std::string line;
        while (std::getline(in, line))
        {
            if (line.empty() || line[0] == '#' || line[0] == 't')
            {
                continue;
            }
            const std::vector<std::string> f = splitCsv(line);
            // 旧格式 16 列：...,residual,path
            // 新格式 17 列：...,residual,frame_median,path
            if (f.size() < 16)
            {
                continue;
            }
            try
            {
                AuditEvent event;
                event.timestamp = std::stod(f[0]);
                event.landmarkId = static_cast<std::size_t>(std::stoull(f[1]));
                event.uv = Vec2(std::stod(f[2]), std::stod(f[3]));
                const double px = std::stod(f[4]);
                const double py = std::stod(f[5]);
                const double pz = std::stod(f[6]);
                Eigen::Quaterniond quat(std::stod(f[10]), std::stod(f[7]), std::stod(f[8]), std::stod(f[9]));
                quat.normalize();
                event.bodyPose.orientation = quat;
                event.bodyPose.position = Vec3(px, py, pz);
                event.landmarkWorld = Vec3(std::stod(f[11]), std::stod(f[12]), std::stod(f[13]));
                event.residualPx = std::stod(f[14]);
                if (f.size() >= 17)
                {
                    event.frameMedianPx = std::stod(f[15]);
                    event.path = f[16];
                }
                else
                {
                    event.path = f[15];
                }
                if (!event.path.empty() && event.path.back() == '\r')
                {
                    event.path.pop_back();
                }
                events.push_back(event);
            }
            catch (const std::exception &)
            {
                // 坏行直接跳过：审计工具宁可少一条样本，也不猜。
            }
        }
        return events;
    }

    /// 读 TUM 轨迹（8 列：t, px,py,pz, qx,qy,qz,qw）
    [[nodiscard]] std::vector<TrajectoryPose> loadTumTrajectory(const std::string &path, std::string &error)
    {
        std::vector<TrajectoryPose> poses;
        std::ifstream in(path);
        if (!in)
        {
            error = std::format("无法打开轨迹文件: {}", path);
            return poses;
        }
        std::string line;
        while (std::getline(in, line))
        {
            if (line.empty() || line[0] == '#')
            {
                continue;
            }
            std::istringstream stream(line);
            double t = 0.0;
            double px = 0.0;
            double py = 0.0;
            double pz = 0.0;
            double qx = 0.0;
            double qy = 0.0;
            double qz = 0.0;
            double qw = 1.0;
            if (!(stream >> t >> px >> py >> pz >> qx >> qy >> qz >> qw))
            {
                continue;
            }
            TrajectoryPose pose;
            pose.timestamp = t;
            pose.pose.position = Vec3(px, py, pz);
            pose.pose.orientation = Eigen::Quaterniond(qw, qx, qy, qz).normalized();
            poses.push_back(pose);
        }
        std::stable_sort(poses.begin(), poses.end(),
                         [](const TrajectoryPose &a, const TrajectoryPose &b) { return a.timestamp < b.timestamp; });
        return poses;
    }

    /// 在按时间戳排序的容器里找最近样本；超过容差返回 nullopt
    template <typename T>
    [[nodiscard]] const T *nearestByTimestamp(const std::vector<T> &items, double stamp, double tolerance)
    {
        if (items.empty())
        {
            return nullptr;
        }
        const auto it = std::lower_bound(items.begin(), items.end(), stamp,
                                         [](const T &item, double value) { return item.timestamp < value; });
        const T *best = nullptr;
        double bestDiff = tolerance;
        if (it != items.end())
        {
            const double diff = std::abs(it->timestamp - stamp);
            if (diff <= bestDiff)
            {
                best = &*it;
                bestDiff = diff;
            }
        }
        if (it != items.begin())
        {
            const auto prev = std::prev(it);
            const double diff = std::abs(prev->timestamp - stamp);
            if (diff <= bestDiff)
            {
                best = &*prev;
            }
        }
        return best;
    }

    [[nodiscard]] double quantile(std::vector<double> values, double q)
    {
        if (values.empty())
        {
            return 0.0;
        }
        std::sort(values.begin(), values.end());
        const double idx = std::clamp(q, 0.0, 1.0) * static_cast<double>(values.size() - 1);
        const auto lo = static_cast<std::size_t>(std::floor(idx));
        const auto hi = static_cast<std::size_t>(std::ceil(idx));
        if (lo == hi)
        {
            return values[lo];
        }
        const double w = idx - static_cast<double>(lo);
        return values[lo] * (1.0 - w) + values[hi] * w;
    }

} // namespace

int main(int argc, char **argv)
{
    std::string sequenceDir;
    std::string configPath = "config/tum_vi.lua";
    std::string trajPath;
    std::string auditPath;
    double associationTolerance = 0.02;

    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        auto next = [&]() -> std::string { return i + 1 < argc ? argv[++i] : std::string{}; };
        if (arg == "--config")
        {
            configPath = next();
        }
        else if (arg == "--traj")
        {
            trajPath = next();
        }
        else if (arg == "--audit")
        {
            auditPath = next();
        }
        else if (arg == "--max-time-diff")
        {
            associationTolerance = std::stod(next());
        }
        else if (arg.rfind("--", 0) == 0)
        {
            std::fprintf(stderr, "[error] 未知选项: %s\n", arg.c_str());
            return 2;
        }
        else
        {
            sequenceDir = arg;
        }
    }

    if (sequenceDir.empty() || trajPath.empty() || auditPath.empty())
    {
        std::fprintf(stderr, "用法: 7_outlier_audit <序列目录> --traj <est.tum> --audit <audit.csv> "
                             "[--config FILE] [--max-time-diff 0.02]\n");
        return 2;
    }

    myslam::config::ProjectConfig project;
    if (const auto loaded = myslam::config::load(configPath, project, /*applyLogging=*/false); !loaded)
    {
        std::fprintf(stderr, "[error] 配置加载失败: %s\n", loaded.error().message.c_str());
        return 1;
    }

    myslam::camera::CameraIntrinsics intrinsics = project.intrinsics;
    (void)intrinsics.normalizeForModel();
    if (!intrinsics.isValid())
    {
        std::fprintf(stderr, "[error] 内参非法\n");
        return 1;
    }
    // 必须用与估计器完全相同的模型：后端只接受针孔重投影，因此注册表给
    // FixedLagEstimator 的是「虚拟针孔」（`makeVirtualPinholeModel`），
    // 而不是鱼眼原模型。用原模型会让每一次重投影都系统性偏移几十像素，
    // 那种偏移会被误读成「标记错误」。
    const std::shared_ptr<const myslam::domain::ICameraModel> camera =
        myslam::domain::makeVirtualPinholeModel(intrinsics);
    if (!camera)
    {
        std::fprintf(stderr, "[error] 无法构造相机模型\n");
        return 1;
    }

    std::string error;
    std::vector<AuditEvent> events = loadAuditCsv(auditPath, error);
    if (events.empty())
    {
        std::fprintf(stderr, "[error] %s\n", error.empty() ? "审计文件为空" : error.c_str());
        return 1;
    }
    std::vector<TrajectoryPose> trajectory = loadTumTrajectory(trajPath, error);
    if (trajectory.empty())
    {
        std::fprintf(stderr, "[error] 轨迹为空: %s\n", error.c_str());
        return 1;
    }

    myslam::dataset::Mav0Sequence sequence(sequenceDir);
    if (const auto loaded = sequence.load(); !loaded)
    {
        std::fprintf(stderr, "[error] 序列加载失败: %s\n", loaded.error().message.c_str());
        return 1;
    }
    const auto &groundTruth = sequence.groundTruth();
    if (groundTruth.empty())
    {
        std::fprintf(stderr, "[error] 序列没有真值，无法审计\n");
        return 1;
    }

    // ---- 对齐：估计轨迹 <-> 真值轨迹 --------------------------------------
    // 按时间戳关联两边的位置，求刚体变换使估计轨迹落到真值轨迹上。
    // 之后把真值位姿搬到估计坐标系，用 T_align^{-1}。
    std::vector<Vec3> estPoints;
    std::vector<Vec3> refPoints;
    for (const TrajectoryPose &pose : trajectory)
    {
        const auto *gt = nearestByTimestamp(groundTruth, pose.timestamp, associationTolerance);
        if (gt == nullptr)
        {
            continue;
        }
        estPoints.push_back(pose.pose.position);
        refPoints.push_back(gt->position);
    }
    if (estPoints.size() < 3)
    {
        std::fprintf(stderr, "[error] 可用于对齐的关联点只有 %zu 个（需要 >= 3）\n", estPoints.size());
        return 1;
    }
    const auto alignment = myslam::app::estimateAlignment(estPoints, refPoints);
    if (!alignment.has_value())
    {
        std::fprintf(stderr, "[error] 轨迹对齐失败\n");
        return 1;
    }
    // alignment 满足 ref ≈ R·est + t，所以 est ≈ Rᵀ(ref - t)。
    const Mat3 rotationInverse = alignment->rotation.transpose();
    const Vec3 translationInverse = -rotationInverse * alignment->translation;

    // ---- 逐事件审计 ------------------------------------------------------
    const Pose bodyPSensor = project.vio.camera.bodyPSensor;
    const double softLimit = project.vio.vision.maxReprojectionError;
    const double reviveLimit = project.vio.vision.outlierRevivalRatio * softLimit;
    // 估计器在算残差前会先过一遍深度门限：越界的点直接判为几何无效，
    // 残差留作 +inf 并被硬门限标记。审计必须复现同一个检查，否则会把
    // 「深度越界」错当成「重投影超限」，两者的语义完全不同。
    const double minDepth = project.vio.vision.minLandmarkDepth;
    const double maxDepth = project.vio.vision.maxLandmarkDepth;

    std::vector<AuditedEvent> audited;
    audited.reserve(events.size());
    std::vector<AuditEvent> outlierCountByDepth;
    std::size_t missingGt = 0;

    for (const AuditEvent &event : events)
    {
        const auto *gt = nearestByTimestamp(groundTruth, event.timestamp, associationTolerance);
        if (gt == nullptr)
        {
            ++missingGt;
            continue;
        }

        // 真值位姿搬到估计坐标系（与路标、估计位姿同一坐标系）
        Pose gtInEst;
        gtInEst.orientation = Eigen::Quaterniond(rotationInverse * gt->orientation.toRotationMatrix());
        gtInEst.orientation.normalize();
        gtInEst.position = rotationInverse * gt->position + translationInverse;

        // 相机位姿 = 体位姿 ∘ 外参；路标转到相机系再投影。
        const Pose cameraPose = gtInEst * bodyPSensor;
        const Vec3 pointInCamera = cameraPose.orientation.conjugate() * (event.landmarkWorld - cameraPose.position);
        if (pointInCamera.z() < minDepth || pointInCamera.z() > maxDepth)
        {
            // 真值位姿下同样越界：这是「深度无效」类标记，不是重投影超限。
            // 单独计数，不混进残差统计。
            outlierCountByDepth.push_back(event);
            continue;
        }
        const auto projected = camera->project(pointInCamera);
        if (!projected.has_value())
        {
            // 真值位姿下投不到像平面（深度越界或视场外）：这条观测在真值下
            // 本就不可见，无法用残差判其对错，单列计数而不是算作合理剔除。
            continue;
        }

        AuditedEvent result;
        result.event = event;
        result.residualGt = (*projected - event.uv).norm();
        result.hadGtPose = true;
        audited.push_back(result);
    }

    if (audited.empty())
    {
        std::fprintf(stderr, "[error] 没有一条事件能完成真值复核（关联失败 %zu 条）\n", missingGt);
        return 1;
    }

    // ---- 统计 ------------------------------------------------------------
    std::vector<double> residualsGt;
    residualsGt.reserve(audited.size());
    std::size_t mislabel = 0;   // r_gt < reviveLimit
    std::size_t borderline = 0; // reviveLimit <= r_gt < softLimit
    std::size_t justified = 0;  // r_gt >= softLimit
    std::size_t hardTotal = 0;
    std::size_t hardMislabel = 0;
    std::size_t softTotal = 0;
    std::size_t softMislabel = 0;
    std::vector<double> acceptedResidualGt;

    for (const AuditedEvent &item : audited)
    {
        residualsGt.push_back(item.residualGt);
        const bool isAccepted = item.event.path == "accepted";
        if (isAccepted)
        {
            acceptedResidualGt.push_back(item.residualGt);
            continue;
        }
        const bool isHard = item.event.path == "hard";
        if (isHard)
        {
            ++hardTotal;
        }
        else
        {
            ++softTotal;
        }

        if (item.residualGt < reviveLimit)
        {
            ++mislabel;
            if (isHard)
            {
                ++hardMislabel;
            }
            else
            {
                ++softMislabel;
            }
        }
        else if (item.residualGt < softLimit)
        {
            ++borderline;
        }
        else
        {
            ++justified;
        }
    }

    const std::size_t markedCount = mislabel + borderline + justified;
    const double total = static_cast<double>(markedCount);
    std::printf("===== 外点标记审计 =====\n");
    std::printf("序列          : %s\n", sequenceDir.c_str());
    std::printf("真值          : %zu 条 (mocap)\n", groundTruth.size());
    std::printf("相机模型      : %s (与估计器一致的虚拟针孔)\n", std::string(camera->name()).c_str());
    std::printf("对齐关联点    : %zu\n", estPoints.size());
    std::printf("门限          : 撤销 %.2f px / 软 %.2f px\n", reviveLimit, softLimit);
    std::printf("审计事件      : %zu (关联失败 %zu, 深度无效 %zu, 真值下投影失败 %zu)\n", audited.size(), missingGt,
                outlierCountByDepth.size(), events.size() - audited.size() - missingGt - outlierCountByDepth.size());
    std::printf("深度无效标记  : %zu 条（真值位姿下同样越界，非重投影超限）\n", outlierCountByDepth.size());
    std::printf("\n----- 判定分布 -----\n");
    std::printf("明确误标 r_gt < %.2f px : %zu (%.1f%%)\n", reviveLimit, mislabel, 100.0 * mislabel / total);
    std::printf("边界     %.2f-%.2f px  : %zu (%.1f%%)\n", reviveLimit, softLimit, borderline,
                100.0 * borderline / total);
    std::printf("合理剔除 r_gt >= %.2f px: %zu (%.1f%%)\n", softLimit, justified, 100.0 * justified / total);
    std::printf("\n----- 分路径 -----\n");
    std::printf("hard 门限: %zu 次, 其中明确误标 %zu (%.1f%%)\n", hardTotal, hardMislabel,
                hardTotal ? 100.0 * hardMislabel / hardTotal : 0.0);
    std::printf("soft 门限: %zu 次, 其中明确误标 %zu (%.1f%%)\n", softTotal, softMislabel,
                softTotal ? 100.0 * softMislabel / softTotal : 0.0);
    std::printf("\n----- 真值残差分布 (px) -----\n");
    std::printf("min %.2f  p25 %.2f  median %.2f  p75 %.2f  p90 %.2f  max %.2f\n", quantile(residualsGt, 0.0),
                quantile(residualsGt, 0.25), quantile(residualsGt, 0.5), quantile(residualsGt, 0.75),
                quantile(residualsGt, 0.9), quantile(residualsGt, 1.0));
    // 自洽性检验：用记录下来的估计位姿重新投影，必须能复现当时记的残差。
    // 复现不了说明工具本身的坐标系/投影链有错，后面的所有统计都不成立。
    std::size_t selfCheckOk = 0;
    double maxSelfCheckError = 0.0;
    for (const AuditedEvent &item : audited)
    {
        const Pose cameraPose = item.event.bodyPose * bodyPSensor;
        const Vec3 pointInCamera =
            cameraPose.orientation.conjugate() * (item.event.landmarkWorld - cameraPose.position);
        const auto projected = camera->project(pointInCamera);
        if (!projected.has_value() || !std::isfinite(item.event.residualPx))
        {
            continue;
        }
        const double reproduced = (*projected - item.event.uv).norm();
        const double diff = std::abs(reproduced - item.event.residualPx);
        maxSelfCheckError = std::max(maxSelfCheckError, diff);
        if (diff < 0.01)
        {
            ++selfCheckOk;
        }
    }
    if (!audited.empty())
    {
        const AuditedEvent &dbgItem = audited.front();
        const Pose cameraPose = dbgItem.event.bodyPose * bodyPSensor;
        const Vec3 pCam = cameraPose.orientation.conjugate() * (dbgItem.event.landmarkWorld - cameraPose.position);
        const auto proj = camera->project(pCam);
        std::printf("\n[DBG] body pos=(%.4f,%.4f,%.4f) q=(%.4f,%.4f,%.4f,%.4f)\n", dbgItem.event.bodyPose.position.x(),
                    dbgItem.event.bodyPose.position.y(), dbgItem.event.bodyPose.position.z(),
                    dbgItem.event.bodyPose.orientation.w(), dbgItem.event.bodyPose.orientation.x(),
                    dbgItem.event.bodyPose.orientation.y(), dbgItem.event.bodyPose.orientation.z());
        std::printf("[DBG] lm=(%.4f,%.4f,%.4f) bodyPSensor pos=(%.4f,%.4f,%.4f)\n", dbgItem.event.landmarkWorld.x(),
                    dbgItem.event.landmarkWorld.y(), dbgItem.event.landmarkWorld.z(), bodyPSensor.position.x(),
                    bodyPSensor.position.y(), bodyPSensor.position.z());
        std::printf("[DBG] pCam=(%.4f,%.4f,%.4f) recorded_uv=(%.2f,%.2f) recorded_resid=%.3f\n", pCam.x(), pCam.y(),
                    pCam.z(), dbgItem.event.uv.x(), dbgItem.event.uv.y(), dbgItem.event.residualPx);
        if (proj)
        {
            std::printf("[DBG] reprojected=(%.2f,%.2f) resid=%.3f\n", proj->x(), proj->y(),
                        (*proj - dbgItem.event.uv).norm());
        }
        else
        {
            std::printf("[DBG] reproject FAILED\n");
        }
    }

    std::printf("\n----- 自洽性检验（估计位姿复现记录残差）-----\n");
    std::printf("复现成功 %zu / %zu, 最大偏差 %.4f px\n", selfCheckOk, audited.size(), maxSelfCheckError);

    std::printf("\n----- 估计残差 vs 真值残差 -----\n");
    std::vector<double> estResiduals;
    estResiduals.reserve(audited.size());
    for (const AuditedEvent &item : audited)
    {
        estResiduals.push_back(item.event.residualPx);
    }
    std::printf("估计残差 median %.2f px, 真值残差 median %.2f px\n", quantile(estResiduals, 0.5),
                quantile(residualsGt, 0.5));

    // ---- 帧内相对残差：不需要真值就能算的判别力 ----
    // 每个观测的残差除以同帧所有观测的中位数。>1 表示比同帧典型观测更差。
    // 这个量可以推广到任何数据集，不依赖 mocap。
    std::vector<double> markedRelative;
    std::vector<double> acceptedRelative;
    double frameMedianSumMarked = 0.0;
    double frameMedianSumAccepted = 0.0;
    std::size_t frameMedianCount = 0;
    for (const AuditedEvent &item : audited)
    {
        const double median = item.event.frameMedianPx;
        if (!(median > 1e-6))
        {
            continue;
        }
        const double relative = item.event.residualPx / median;
        if (!std::isfinite(relative))
        {
            continue;
        }
        frameMedianSumMarked += median;
        ++frameMedianCount;
        if (item.event.path == "accepted")
        {
            acceptedRelative.push_back(relative);
            frameMedianSumAccepted += median;
        }
        else
        {
            markedRelative.push_back(relative);
        }
    }
    if (!markedRelative.empty())
    {
        std::printf("\n----- 帧内相对残差（不需要真值）-----\n");
        std::printf("平均帧内中位数 %.2f px（共 %zu 帧次）\n",
                    frameMedianCount > 0 ? frameMedianSumMarked / static_cast<double>(frameMedianCount) : 0.0,
                    frameMedianCount);
        std::printf("被标记组 相对残差 median %.2fx  p90 %.2fx\n", quantile(markedRelative, 0.5),
                    quantile(markedRelative, 0.9));
        if (!acceptedRelative.empty())
        {
            std::printf("对照组   相对残差 median %.2fx  p90 %.2fx\n", quantile(acceptedRelative, 0.5),
                        quantile(acceptedRelative, 0.9));
        }
        std::size_t markedAbove2x = 0;
        for (const double r : markedRelative)
        {
            if (r > 2.0)
            {
                ++markedAbove2x;
            }
        }
        std::printf("被标记组中 相对残差 > 2x 的占比: %zu/%zu (%.1f%%)\n", markedAbove2x, markedRelative.size(),
                    100.0 * static_cast<double>(markedAbove2x) / static_cast<double>(markedRelative.size()));
    }

    // ---- 交叉表：真值判定 × 帧内相对残差分档 ----
    // 这是整个协议的核心检验：如果 FRR 与真值误标不相关，那它作为
    // 「不依赖真值的替代指标」就毫无意义。
    if (!markedRelative.empty())
    {
        std::printf("\n----- 交叉表：真值判定 × FRR -----\n");
        std::printf("%-12s %8s %8s %8s %8s\n", "真值档位", "n", "FRR<2x", "2-10x", ">=10x");
        const char *names[3] = {"明确误标", "边界", "合理剔除"};
        for (int tier = 0; tier < 3; ++tier)
        {
            std::size_t n = 0;
            std::size_t below2 = 0;
            std::size_t mid = 0;
            std::size_t high = 0;
            for (const AuditedEvent &item : audited)
            {
                if (item.event.path == "accepted" || !(item.event.frameMedianPx > 1e-6))
                {
                    continue;
                }
                const int itemTier = item.residualGt < reviveLimit ? 0 : (item.residualGt < softLimit ? 1 : 2);
                if (itemTier != tier)
                {
                    continue;
                }
                ++n;
                const double frr = item.event.residualPx / item.event.frameMedianPx;
                if (!std::isfinite(frr))
                {
                    continue;
                }
                if (frr < 2.0)
                {
                    ++below2;
                }
                else if (frr < 10.0)
                {
                    ++mid;
                }
                else
                {
                    ++high;
                }
            }
            if (n > 0)
            {
                std::printf("%-12s %8zu %8zu %8zu %8zu\n", names[tier], n, below2, mid, high);
            }
        }

        // 单列每一条明确误标的现场，供人工核对（样本极少，必须逐条看）。
        std::printf("\n----- 明确误标逐条明细 -----\n");
        for (const AuditedEvent &item : audited)
        {
            if (item.event.path == "accepted" || item.residualGt >= reviveLimit)
            {
                continue;
            }
            const double frr = item.event.frameMedianPx > 1e-6 ? item.event.residualPx / item.event.frameMedianPx : 0.0;
            std::printf("t=%.3f id=%zu 估计残差=%.2f 真值残差=%.2f 帧内中位数=%.2f FRR=%.1fx bias=%.1f\n",
                        item.event.timestamp, item.event.landmarkId, item.event.residualPx, item.residualGt,
                        item.event.frameMedianPx, frr, item.residualGt - item.event.residualPx);
        }
    }

    if (!acceptedResidualGt.empty())
    {
        std::printf("\n----- 对照组：被接受的观测（未被剔除）-----\n");
        std::printf("样本 %zu\n", acceptedResidualGt.size());
        std::printf("真值残差 min %.2f  p25 %.2f  median %.2f  p75 %.2f  p90 %.2f  max %.2f\n",
                    quantile(acceptedResidualGt, 0.0), quantile(acceptedResidualGt, 0.25),
                    quantile(acceptedResidualGt, 0.5), quantile(acceptedResidualGt, 0.75),
                    quantile(acceptedResidualGt, 0.9), quantile(acceptedResidualGt, 1.0));
        std::size_t acceptedBelowSoft = 0;
        std::size_t acceptedBelowRevive = 0;
        for (const double r : acceptedResidualGt)
        {
            if (r < softLimit)
            {
                ++acceptedBelowSoft;
            }
            if (r < reviveLimit)
            {
                ++acceptedBelowRevive;
            }
        }
        std::printf("其中 r_gt < %.2f px: %zu (%.1f%%)   r_gt < %.2f px: %zu (%.1f%%)\n", reviveLimit,
                    acceptedBelowRevive, 100.0 * acceptedBelowRevive / acceptedResidualGt.size(), softLimit,
                    acceptedBelowSoft, 100.0 * acceptedBelowSoft / acceptedResidualGt.size());

        // 分离度：被标记组的中位数 vs 对照组的中位数。若两者接近，
        // 说明门控并没有把「真值下也坏」的观测挑出来，剔除是随机的。
        std::vector<double> markedResiduals;
        for (const AuditedEvent &item : audited)
        {
            if (item.event.path != "accepted")
            {
                markedResiduals.push_back(item.residualGt);
            }
        }
        const double markedMedian = quantile(markedResiduals, 0.5);
        const double acceptedMedian = quantile(acceptedResidualGt, 0.5);
        std::printf("\n----- 分离度 -----\n");
        std::printf("被标记组 median %.2f px, 对照组 median %.2f px, 比值 %.2fx\n", markedMedian, acceptedMedian,
                    acceptedMedian > 1e-9 ? markedMedian / acceptedMedian : 0.0);
    }
    return 0;
}
