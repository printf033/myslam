/**
 * @file test_mav0_dataset.cpp
 * @brief mav0 读取器（TUM VI / EuRoC 共用布局）的解析测试。
 *
 * 不依赖任何下载数据：每个用例在临时目录里写一份最小 mav0 布局，测完即删。
 * 钉住的是容易静默出错的三处：
 *
 *   - **时间相对化**：原点是相机首帧，且先在 int64 纳秒域相减再转 double。
 *     TUM VI 的时间戳是 1.52e18 ns，直接转秒会丢掉亚微秒精度。
 *   - **四元数列序**：mav0 的 mocap0 是 `q_w q_x q_y q_z`，而 TUM 轨迹文件
 *     写的是 `qx qy qz qw`。读反了姿态全错，但数值本身合法，不会报错——
 *     只能靠单位四元数与已知旋转来钉。
 *   - **缺失真值非致命**：没有 mocap0 的序列应当加载成功、真值为空，
 *     而不是整体失败。
 */

#include "sensor/mav0_dataset.hpp"
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>

namespace
{

    int g_failures = 0;
    int g_checks = 0;

    void expectTrue(bool condition, const char *what)
    {
        ++g_checks;
        if (!condition)
        {
            ++g_failures;
            std::printf("FAIL: %s\n", what);
        }
    }

    void expectNear(double actual, double expected, double tolerance, const char *what)
    {
        expectTrue(std::abs(actual - expected) <= tolerance, what);
    }

    /// 写一行到文件（自动建父目录）
    void appendLine(const std::filesystem::path &path, const std::string &line)
    {
        std::filesystem::create_directories(path.parent_path());
        std::ofstream out(path, std::ios::app);
        out << line << "\n";
    }

    /**
     * @brief 在临时目录里构造一份 mav0 布局
     *
     * 时间戳从 1.52e18 ns 起（与 TUM VI 同量级），验证不发生 double 精度丢失：
     * IMU 间隔 5 ms = 5_000_000 ns，若用 double 存绝对值，这个间隔会被舍入。
     */
    std::filesystem::path makeFixture(bool withMocap)
    {
        const auto root = std::filesystem::temp_directory_path() / "myslam_mav0_fixture";
        std::filesystem::remove_all(root);

        constexpr std::int64_t kBase = 1'520'530'308'000'000'000LL;

        // cam0：20 Hz，3 帧
        appendLine(root / "mav0" / "cam0" / "data.csv", "#timestamp [ns],filename");
        for (int i = 0; i < 3; ++i)
        {
            const std::int64_t ts = kBase + static_cast<std::int64_t>(i) * 50'000'000LL;
            appendLine(root / "mav0" / "cam0" / "data.csv", std::to_string(ts) + "," + std::to_string(ts) + ".png");
        }

        // imu0：200 Hz，6 条，起点比相机早 5 ms——真实序列里 IMU 是自由跑的，
        // 采样点几乎不会恰好与帧触发对齐。这也顺便钉住“相对化不做偏移校正”：
        // 首条 IMU 的相对时间必须是负值。
        appendLine(root / "mav0" / "imu0" / "data.csv", "#timestamp [ns],w_x,w_y,w_z,a_x,a_y,a_z");
        for (int i = 0; i < 6; ++i)
        {
            const std::int64_t ts = kBase - 5'000'000LL + static_cast<std::int64_t>(i) * 5'000'000LL;
            appendLine(root / "mav0" / "imu0" / "data.csv", std::to_string(ts) + ",0.1,-0.2,0.3,0.0,0.0,9.81");
        }

        if (withMocap)
        {
            // mocap0：列序是 q_w q_x q_y q_z。这里用绕 Z 轴 90° 的旋转：
            //   q = (cos45°, 0, 0, sin45°) = (0.7071, 0, 0, 0.7071)
            // 若读取器把列序当成 qx qy qz qw，会读成 (w=0, x=0, y=0.7071, z=0.7071)，
            // 那是绕某个斜轴的旋转，按它算出来的 Z 轴朝向会完全不同。
            appendLine(root / "mav0" / "mocap0" / "data.csv", "#timestamp [ns],p_x,p_y,p_z,q_w,q_x,q_y,q_z");
            constexpr std::int64_t kMocapBase = kBase + 1'000'000LL;
            for (int i = 0; i < 3; ++i)
            {
                const std::int64_t ts = kMocapBase + static_cast<std::int64_t>(i) * 10'000'000LL;
                appendLine(root / "mav0" / "mocap0" / "data.csv",
                           std::to_string(ts) + "," + std::to_string(static_cast<double>(i)) + ",0.0,1.0," +
                               "0.7071067811865476,0.0,0.0,0.7071067811865476");
            }
        }
        return root;
    }

    /// 时间戳精度：相对化后的间隔必须等于原纳秒间隔，不能被 double 吃掉
    void checkTimeRelative()
    {
        const auto root = makeFixture(true);
        myslam::dataset::Mav0Sequence sequence(root);
        const auto rc = sequence.load();
        expectTrue(static_cast<bool>(rc), "fixture 加载成功");
        if (!rc)
        {
            std::filesystem::remove_all(root);
            return;
        }

        expectTrue(sequence.size() == 3, "相机帧数为 3");
        expectTrue(sequence.imu().size() == 6, "IMU 样本数为 6");
        if (sequence.stamps().size() >= 2)
        {
            expectNear(sequence.stamps().front(), 0.0, 1e-12, "首帧时间戳相对化为 0");
            // 50 ms 间隔，若在 double 的 1.52e9 秒量级上做减法会损失约 1e-7 s；
            // 先在 int64 域相减再转 double 才能保住 1e-12 量级。
            expectNear(sequence.stamps()[1] - sequence.stamps()[0], 0.05, 1e-12, "相机间隔精确为 50 ms");
        }
        if (sequence.imu().size() >= 2)
        {
            expectNear(sequence.imu()[1].timestamp - sequence.imu()[0].timestamp, 0.005, 1e-12, "IMU 间隔精确为 5 ms");
        }
        // 首条 IMU 早于首帧相机，时间戳应为负值——相对化没有做偏移校正
        if (!sequence.imu().empty())
        {
            expectTrue(sequence.imu().front().timestamp < 0.0, "首条 IMU 相对时间为负（早于相机首帧）");
            expectNear(sequence.imu().front().accel.z(), 9.81, 1e-9, "加速度解析正确");
            expectNear(sequence.imu().front().gyro.y(), -0.2, 1e-9, "陀螺解析正确");
        }
        expectTrue(!sequence.imuSyntheticGyro(), "mav0 的 gyro 标记为真实测量");
        std::filesystem::remove_all(root);
    }

    /// 四元数列序：q_w 在前，且读出来是单位四元数 + 正确的旋转
    void checkQuaternionOrder()
    {
        const auto root = makeFixture(true);
        myslam::dataset::Mav0Sequence sequence(root);
        const auto rc = sequence.load();
        if (!rc)
        {
            expectTrue(false, "fixture（含 mocap）加载成功");
            std::filesystem::remove_all(root);
            return;
        }

        expectTrue(sequence.groundTruth().size() == 3, "真值条数为 3");
        if (!sequence.groundTruth().empty())
        {
            const auto &pose = sequence.groundTruth().front();
            const double norm = pose.orientation.norm();
            expectNear(norm, 1.0, 1e-9, "真值四元数为单位四元数");
            // 绕 Z 轴 90°：把 (1,0,0) 转到 (0,1,0)
            const Eigen::Vector3d rotated = pose.orientation * Eigen::Vector3d(1.0, 0.0, 0.0);
            expectNear(rotated.x(), 0.0, 1e-9, "绕 Z 旋转后 x 分量为 0");
            expectNear(rotated.y(), 1.0, 1e-9, "绕 Z 旋转后 y 分量为 1（列序正确）");
            expectNear(rotated.z(), 0.0, 1e-9, "绕 Z 旋转后 z 分量为 0");
        }
        std::filesystem::remove_all(root);
    }

    /// 没有 mocap0 时应当加载成功、真值为空
    void checkOptionalGroundTruth()
    {
        const auto root = makeFixture(false);
        myslam::dataset::Mav0Sequence sequence(root);
        const auto rc = sequence.load();
        expectTrue(static_cast<bool>(rc), "无 mocap0 的序列加载成功");
        expectTrue(sequence.groundTruth().empty(), "无 mocap0 时真值为空");
        std::filesystem::remove_all(root);
    }

    /// 同时接受 <seq>/mav0 与 <seq> 两种入参；图像路径要拼上 data/
    void checkRootResolution()
    {
        const auto root = makeFixture(false);
        myslam::dataset::Mav0Sequence nested(root / "mav0");
        const auto rc = nested.load();
        expectTrue(static_cast<bool>(rc), "入参直接指向 mav0 也可以加载");
        if (rc)
        {
            const std::string path = nested.imagePath(0);
            expectTrue(path.find("/mav0/cam0/data/") != std::string::npos,
                       "图像路径包含 cam0/data/（mav0 的真实布局）");
        }
        std::filesystem::remove_all(root);
    }

    /// 缺文件时返回具体错误而不是崩溃
    void checkMissingFiles()
    {
        const auto root = std::filesystem::temp_directory_path() / "myslam_mav0_missing";
        std::filesystem::remove_all(root);
        std::filesystem::create_directories(root / "mav0" / "cam0");
        myslam::dataset::Mav0Sequence sequence(root);
        const auto rc = sequence.load();
        expectTrue(!rc, "缺 cam0/data.csv 时加载失败");
        if (!rc)
        {
            expectTrue(!rc.error().message.empty(), "失败原因非空");
        }
        std::filesystem::remove_all(root);
    }

    /**
     * @brief IMU 列序：陀螺在前 / 加速度在前都要正确归属
     *
     * 官方 TUM VI 的表头是 `#timestamp, w_RS_S_x, ..., a_RS_S_x, ...`，
     * 但由镜像 bag 抽出的 CSV 存在相反的列序。按固定下标读取会把重力
     * 当角速度——数值本身合法，初始化会直接发散，没有任何断言会失败。
     */
    void appendImuFixture(const std::filesystem::path &root, bool accelFirst)
    {
        constexpr std::int64_t kBase = 1'520'530'308'000'000'000LL;
        appendLine(root / "mav0" / "cam0" / "data.csv", "#timestamp [ns],filename");
        appendLine(root / "mav0" / "cam0" / "data.csv", std::to_string(kBase) + "," + std::to_string(kBase) + ".png");

        const std::string header = accelFirst
                                       ? "#timestamp [ns],a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2],"
                                         "w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1]"
                                       : "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],"
                                         "a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]";
        appendLine(root / "mav0" / "imu0" / "data.csv", header);
        // 可区分的数值：角速度在 0.1 量级，加速度是重力。
        const std::string accel = "0.11,0.22,9.81";
        const std::string gyro = "0.13,-0.24,0.35";
        for (int i = 0; i < 4; ++i)
        {
            const std::int64_t ts = kBase + static_cast<std::int64_t>(i) * 5'000'000LL;
            appendLine(root / "mav0" / "imu0" / "data.csv",
                       std::to_string(ts) + "," + (accelFirst ? accel + "," + gyro : gyro + "," + accel));
        }
    }

    void checkImuColumnOrder()
    {
        for (const bool accelFirst : {false, true})
        {
            const auto root = std::filesystem::temp_directory_path() /
                              (accelFirst ? "myslam_mav0_imu_accel_first" : "myslam_mav0_imu_gyro_first");
            std::filesystem::remove_all(root);
            appendImuFixture(root, accelFirst);

            myslam::dataset::Mav0Sequence sequence(root);
            const auto rc = sequence.load();
            expectTrue(static_cast<bool>(rc), "IMU 列序用例加载成功");
            if (rc && !sequence.imu().empty())
            {
                const auto &record = sequence.imu().front();
                expectNear(record.gyro.x(), 0.13, 1e-9, "角速度按表头定位（x）");
                expectNear(record.gyro.y(), -0.24, 1e-9, "角速度按表头定位（y）");
                expectNear(record.accel.z(), 9.81, 1e-9, "加速度按表头定位（z）");
            }
            std::filesystem::remove_all(root);
        }

        // 没有表头且列序相反：任何静态解析都会读错，只能靠 |a| ≈ g 拦住。
        // 这里验证它确实**明确失败**，而不是静默产生一条零偏 9.81 的 IMU 流。
        const auto root = std::filesystem::temp_directory_path() / "myslam_mav0_imu_no_header";
        std::filesystem::remove_all(root);
        constexpr std::int64_t kBase = 1'520'530'308'000'000'000LL;
        appendLine(root / "mav0" / "cam0" / "data.csv", "#timestamp [ns],filename");
        appendLine(root / "mav0" / "cam0" / "data.csv", std::to_string(kBase) + "," + std::to_string(kBase) + ".png");
        for (int i = 0; i < 4; ++i)
        {
            const std::int64_t ts = kBase + static_cast<std::int64_t>(i) * 5'000'000LL;
            // 加速度在前、无表头
            appendLine(root / "mav0" / "imu0" / "data.csv", std::to_string(ts) + ",0.11,0.22,9.81,0.13,-0.24,0.35");
        }
        myslam::dataset::Mav0Sequence sequence(root);
        const auto rc = sequence.load();
        expectTrue(!rc, "无表头且列序相反时加载失败（|a| 校验拦住）");
        std::filesystem::remove_all(root);
    }

} // namespace

int main()
{
    checkTimeRelative();
    checkImuColumnOrder();
    checkQuaternionOrder();
    checkOptionalGroundTruth();
    checkRootResolution();
    checkMissingFiles();

    if (g_failures == 0)
    {
        std::printf("OK: %d checks passed\n", g_checks);
        return 0;
    }
    std::printf("FAILED: %d / %d checks\n", g_failures, g_checks);
    return 1;
}
