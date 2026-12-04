#pragma once

/**
 * @file mav0_dataset.hpp
 * @brief ASL mav0 格式数据集读取：TUM VI 与 EuRoC MAV 共用同一套布局。
 *
 * @par 与 rosbag / SubT 的区别
 *
 * mav0 的 IMU 是**真实测量**（200 Hz 六轴角速度与加速度），不做任何从真值
 * 反推的合成，因此由此算出的 ATE 可以当作标准 VIO 的精度结论：
 *
 * @code
 * dataset-room1_512_16/
 *   mav0/
 *     cam0/data.csv        # timestamp [ns],filename
 *     cam0/data/*.png
 *     cam1/data.csv
 *     imu0/data.csv        # timestamp,w_x,w_y,w_z,a_x,a_y,a_z   (200 Hz，真实陀螺)
 *     mocap0/data.csv      # timestamp,p_x,p_y,p_z,q_w,q_x,q_y,q_z (动捕真值)
 *   dso/camchain.yaml      # 相机-IMU 标定（本读取器不消费，由 lua 配置录入）
 * @endcode
 *
 * @par 时间基准
 *
 * 以**相机首帧**为原点，先在 int64 纳秒域相减再转 double，避免 1.69e9
 * 量级的 Unix 秒在 double 下丢掉亚微秒精度。TUM VI / EuRoC 的相机与 IMU
 * 是硬件同步的，所以两者共用一个原点无需补偿。
 *
 * @par 真值
 *
 * @c mocap0 是动捕系统给出的位姿，四元数顺序为 **(w, x, y, z)**，与 TUM
 * 轨迹文件（`t x y z qx qy qz qw`）的列序相反，这里按 mav0 的列序解析。
 * 不是每条序列都带 mocap0：缺失时 @c groundTruth 为空，ATE 评估自行跳过。
 */

#include "domain/types.hpp"
#include "logger.hpp"
#include "sensor/subt_dataset.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <filesystem>
#include <format>
#include <fstream>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace myslam::dataset
{

    /**
     * @brief mav0 布局的序列读取器（TUM VI / EuRoC）
     *
     * 只做文本索引与 CSV 解析，不碰图像解码（sensor 层不依赖 OpenCV）；
     * @c imagePath 返回路径，由调用方决定怎么读。
     */
    class Mav0Sequence
    {
    public:
        /**
         * @param root 序列根目录。可以指向含 @c mav0/ 的序列目录，也可以直接
         *             指向 @c mav0/ 本身——两者都在 @c load 时探测。
         */
        explicit Mav0Sequence(std::filesystem::path root)
            : root_(std::move(root))
        {
        }

        /// 相机子目录名。TUM VI 与 EuRoC 都用 cam0；留作扩展（双目改 cam1）
        void setCameraStream(std::string name) { cameraDir_ = std::move(name); }

        /**
         * @brief 加载全部索引
         * @return 成功时无值；文件缺失或格式错误时返回具体原因
         */
        std::expected<void, DatasetError> load()
        {
            if (!std::filesystem::is_directory(root_))
            {
                return fail(std::format("序列目录不存在: {}", root_.string()));
            }
            // 两种入参约定都接受：<seq>/mav0 或 <seq>
            base_ = std::filesystem::is_directory(root_ / "mav0") ? root_ / "mav0" : root_;
            if (!std::filesystem::is_directory(base_ / cameraDir_))
            {
                return fail(std::format("找不到相机目录: {}", (base_ / cameraDir_).string()));
            }

            if (const auto rc = loadCamera(); !rc)
            {
                return rc;
            }
            if (const auto rc = loadImu(); !rc)
            {
                return rc;
            }
            // 真值是可选的：没有 mocap0 的序列只能做无参考回放
            if (!loadMocap())
            {
                mylog::warn("[数据加载] {} 没有可用的 mocap0，ATE 评估将被跳过", root_.filename().string());
            }

            mylog::info("[数据加载] mav0 {}: 图像 {} 帧, IMU {} 条, 真值 {} 条, 时长 {:.2f} s",
                        root_.filename().string(), stamps_.size(), imu_.size(), groundTruth_.size(),
                        stamps_.empty() ? 0.0 : stamps_.back() - stamps_.front());
            mylog::info("[数据加载] IMU 频率≈{:.1f} Hz（真实陀螺仪）, 相机频率≈{:.1f} Hz", estimateImuRate(),
                        estimateCameraRate());
            return {};
        }

        /// 图像帧数
        [[nodiscard]] std::size_t size() const { return stamps_.size(); }

        /// 各帧相对时间戳（秒，升序）
        [[nodiscard]] const std::vector<double> &stamps() const { return stamps_; }

        /// 全部 IMU 记录（时间已相对化；gyro 为真实测量）
        [[nodiscard]] const std::vector<ImuRecord> &imu() const { return imu_; }

        /// 真值轨迹（时间已相对化）；序列无 mocap0 时为空
        [[nodiscard]] const std::vector<domain::GroundTruthPose> &groundTruth() const { return groundTruth_; }

        /// 第 index 帧图像路径（mav0 布局：@c cam0/data/<file>）
        [[nodiscard]] std::string imagePath(std::size_t index) const
        {
            return (base_ / cameraDir_ / "data" / camFiles_[index]).string();
        }

        /// 是否为真值差分合成的 gyro。mav0 的数据源一律是真实陀螺仪
        [[nodiscard]] bool imuSyntheticGyro() const { return false; }

        /// IMU 平均频率 (Hz)；样本不足返回 0
        [[nodiscard]] double estimateImuRate() const
        {
            if (imu_.size() < 2)
            {
                return 0.0;
            }
            const double span = imu_.back().timestamp - imu_.front().timestamp;
            return span > 0.0 ? static_cast<double>(imu_.size() - 1) / span : 0.0;
        }

        /// 相机平均帧率 (Hz)；样本不足返回 0
        [[nodiscard]] double estimateCameraRate() const
        {
            if (stamps_.size() < 2)
            {
                return 0.0;
            }
            const double span = stamps_.back() - stamps_.front();
            return span > 0.0 ? static_cast<double>(stamps_.size() - 1) / span : 0.0;
        }

        /// 序列根目录（入参原样）
        [[nodiscard]] const std::filesystem::path &root() const { return root_; }

        /// 实际使用的 mav0 目录
        [[nodiscard]] const std::filesystem::path &mav0Dir() const { return base_; }

    private:
        /// 去掉首尾空格
        static std::string_view trim(std::string_view text)
        {
            while (!text.empty() && (text.front() == ' ' || text.front() == '\t' || text.front() == '\r'))
            {
                text.remove_prefix(1);
            }
            while (!text.empty() && (text.back() == ' ' || text.back() == '\t' || text.back() == '\r'))
            {
                text.remove_suffix(1);
            }
            return text;
        }

        /// 逗号分隔，最多取 @p limit 个字段（多余的忽略）
        static std::vector<std::string_view> splitCsv(std::string_view line, std::size_t limit)
        {
            std::vector<std::string_view> out;
            out.reserve(limit);
            std::size_t begin = 0;
            while (out.size() < limit)
            {
                const std::size_t end = line.find(',', begin);
                const std::size_t stop = (end == std::string_view::npos) ? line.size() : end;
                out.push_back(trim(line.substr(begin, stop - begin)));
                if (end == std::string_view::npos)
                {
                    break;
                }
                begin = end + 1;
            }
            return out;
        }

        static bool parseDouble(std::string_view text, double &out)
        {
            const auto [parsed, ec] = std::from_chars(text.data(), text.data() + text.size(), out);
            return ec == std::errc{} && parsed == text.data() + text.size() && std::isfinite(out);
        }

        static bool parseInt64(std::string_view text, std::int64_t &out)
        {
            const auto [parsed, ec] = std::from_chars(text.data(), text.data() + text.size(), out);
            return ec == std::errc{} && parsed == text.data() + text.size();
        }

        [[nodiscard]] double relativeSeconds(std::int64_t ns) const
        {
            return static_cast<double>(ns - originNs_) * 1e-9;
        }

        static std::expected<void, DatasetError> fail(std::string message)
        {
            mylog::error("{}", message);
            return std::unexpected(DatasetError{std::move(message)});
        }

        /// 打开 CSV 并逐行喂给回调；注释行与空行跳过
        template <typename Fn>
        static bool forEachRow(const std::filesystem::path &path, Fn &&fn)
        {
            std::ifstream in(path);
            if (!in)
            {
                return false;
            }
            std::string line;
            while (std::getline(in, line))
            {
                if (line.empty() || line.front() == '#')
                {
                    continue;
                }
                fn(std::string_view(line));
            }
            return true;
        }

        std::expected<void, DatasetError> loadCamera()
        {
            const auto csv = base_ / cameraDir_ / "data.csv";
            std::vector<std::int64_t> ns;
            std::vector<std::string> files;
            const bool opened = forEachRow(csv,
                                           [&](std::string_view line)
                                           {
                                               const auto cols = splitCsv(line, 2);
                                               std::int64_t stamp = 0;
                                               if (cols.size() < 2 || !parseInt64(cols[0], stamp) || cols[1].empty())
                                               {
                                                   return;
                                               }
                                               ns.push_back(stamp);
                                               files.push_back(std::string(cols[1]));
                                           });
            if (!opened)
            {
                return fail(std::format("无法打开相机索引: {}", csv.string()));
            }
            if (ns.empty())
            {
                return fail(std::format("相机索引为空: {}", csv.string()));
            }

            // 以首帧为时间原点：后续 stamps / imu / GT 全部相对它
            originNs_ = ns.front();
            stamps_.reserve(ns.size());
            for (const std::int64_t stamp : ns)
            {
                stamps_.push_back(relativeSeconds(stamp));
            }
            camFiles_ = std::move(files);
            return {};
        }

        /**
         * @brief IMU CSV 的列布局
         *
         * 官方 TUM VI 的 imu0/data.csv 表头是
         * `#timestamp [ns], w_RS_S_x, ..., a_RS_S_x, ...`（陀螺在前、加速度在后），
         * 但手工转换/镜像过的 bag 抽出的 CSV 存在**相反的列序**
         * （`a_x, a_y, a_z, w_x, w_y, w_z`）。按固定下标读取会把重力当角速度，
         * 而这种错误不会让任何断言失败——只会让初始化立刻发散。
         *
         * 因此先按表头名字定位；表头缺失或名字不匹配时退回官方布局，
         * 再由 @c validateImuMagnitudes 用 `|accel| ≈ g` 做最后一道校验。
         */
        struct ImuColumns
        {
            std::size_t gyro{1};
            std::size_t accel{4};
            bool fromHeader{false};
        };

        [[nodiscard]] static std::optional<std::size_t> findColumn(const std::vector<std::string> &names,
                                                                   std::string_view needle)
        {
            for (std::size_t i = 0; i < names.size(); ++i)
            {
                if (names[i].find(needle) != std::string::npos)
                {
                    return i;
                }
            }
            return std::nullopt;
        }

        [[nodiscard]] static ImuColumns detectImuColumns(const std::filesystem::path &csv)
        {
            ImuColumns columns;
            std::ifstream in(csv);
            std::string header;
            if (!in || !std::getline(in, header))
            {
                return columns;
            }
            if (header.empty() || header.front() != '#')
            {
                return columns; // 无表头：退回官方布局
            }
            std::vector<std::string> names;
            for (const auto &field : splitCsv(header, header.size()))
            {
                names.emplace_back(field);
            }
            // 陀螺：w_RS_S_x / wx / gyro_x 都可能出现；加速度：a_RS_S_x / ax / accel_x
            const auto gyroX = findColumn(names, "w_RS_S_x");
            const auto accelX = findColumn(names, "a_RS_S_x");
            if (gyroX.has_value() && accelX.has_value())
            {
                columns.gyro = *gyroX;
                columns.accel = *accelX;
                columns.fromHeader = true;
            }
            return columns;
        }

        /// `|accel|` 的中位数必须接近重力：这是「列序读反」的唯一通用证据
        [[nodiscard]] std::optional<std::string> validateImuMagnitudes() const
        {
            if (imu_.empty())
            {
                return std::string("IMU 为空");
            }
            std::vector<double> norms;
            norms.reserve(imu_.size());
            for (const auto &record : imu_)
            {
                norms.push_back(record.accel.norm());
            }
            const auto mid = norms.begin() + static_cast<std::ptrdiff_t>(norms.size() / 2);
            std::nth_element(norms.begin(), mid, norms.end());
            const double median = *mid;
            // 手持运动下 |a| 只在重力附近小幅波动；把区间放宽到 [5, 15] 既能
            // 抓住「重力被当角速度」这类量级错误，又不会误判剧烈运动段。
            if (!(median > 5.0 && median < 15.0))
            {
                return std::format("IMU 加速度中位模长 {:.3f} m/s^2 不在 [5, 15]：列序或单位可能不对"
                                   "（表头定位{}）",
                                   median, imuColumns_.fromHeader ? "成功" : "失败，使用默认布局");
            }
            return std::nullopt;
        }

        std::expected<void, DatasetError> loadImu()
        {
            const auto csv = base_ / "imu0" / "data.csv";
            imuColumns_ = detectImuColumns(csv);
            const std::size_t gyroColumn = imuColumns_.gyro;
            const std::size_t accelColumn = imuColumns_.accel;
            const bool opened =
                forEachRow(csv,
                           [&](std::string_view line)
                           {
                               const auto cols = splitCsv(line, std::max(gyroColumn, accelColumn) + 3);
                               if (cols.size() <= std::max(gyroColumn, accelColumn) + 2)
                               {
                                   return;
                               }
                               std::int64_t stamp = 0;
                               double w[3]{};
                               double a[3]{};
                               if (!parseInt64(cols[0], stamp))
                               {
                                   return;
                               }
                               for (int i = 0; i < 3; ++i)
                               {
                                   if (!parseDouble(cols[gyroColumn + static_cast<std::size_t>(i)], w[i]) ||
                                       !parseDouble(cols[accelColumn + static_cast<std::size_t>(i)], a[i]))
                                   {
                                       return;
                                   }
                               }
                               ImuRecord record;
                               record.timestamp = relativeSeconds(stamp);
                               record.gyro = domain::Vec3(w[0], w[1], w[2]);
                               record.accel = domain::Vec3(a[0], a[1], a[2]);
                               imu_.push_back(record);
                           });
            if (!opened)
            {
                return fail(std::format("无法打开 IMU 索引: {}", csv.string()));
            }
            if (imu_.empty())
            {
                return fail(std::format("IMU 索引为空: {}", csv.string()));
            }
            if (const auto problem = validateImuMagnitudes(); problem.has_value())
            {
                return fail(std::format("{}: {}", *problem, csv.string()));
            }
            // 硬件同步不等于严格有序：按时间排序后再交给同步器
            std::stable_sort(imu_.begin(), imu_.end(),
                             [](const ImuRecord &lhs, const ImuRecord &rhs) { return lhs.timestamp < rhs.timestamp; });
            return {};
        }

        /// 读取 mocap0；不存在时返回 false（非致命）
        bool loadMocap()
        {
            const auto csv = base_ / "mocap0" / "data.csv";
            const bool opened = forEachRow(csv,
                                           [&](std::string_view line)
                                           {
                                               const auto cols = splitCsv(line, 8);
                                               if (cols.size() < 8)
                                               {
                                                   return;
                                               }
                                               std::int64_t stamp = 0;
                                               double p[3]{};
                                               double q[4]{};
                                               if (!parseInt64(cols[0], stamp))
                                               {
                                                   return;
                                               }
                                               for (int i = 0; i < 3; ++i)
                                               {
                                                   if (!parseDouble(cols[1 + i], p[i]))
                                                   {
                                                       return;
                                                   }
                                               }
                                               // mav0 的列序是 q_w, q_x, q_y, q_z
                                               for (int i = 0; i < 4; ++i)
                                               {
                                                   if (!parseDouble(cols[4 + i], q[i]))
                                                   {
                                                       return;
                                                   }
                                               }
                                               Eigen::Quaterniond orientation(q[0], q[1], q[2], q[3]);
                                               if (!orientation.coeffs().allFinite() || orientation.norm() < 1e-9)
                                               {
                                                   return;
                                               }
                                               orientation.normalize();

                                               domain::GroundTruthPose pose;
                                               pose.timestamp = relativeSeconds(stamp);
                                               pose.position = domain::Vec3(p[0], p[1], p[2]);
                                               pose.orientation = orientation;
                                               groundTruth_.push_back(pose);
                                           });
            if (!opened || groundTruth_.empty())
            {
                groundTruth_.clear();
                return false;
            }
            std::stable_sort(groundTruth_.begin(), groundTruth_.end(),
                             [](const domain::GroundTruthPose &lhs, const domain::GroundTruthPose &rhs)
                             { return lhs.timestamp < rhs.timestamp; });
            return true;
        }

        std::filesystem::path root_;
        std::filesystem::path base_;
        std::string cameraDir_{"cam0"};
        std::int64_t originNs_{0};
        std::vector<double> stamps_;
        std::vector<std::string> camFiles_;
        std::vector<ImuRecord> imu_;
        /// 本次加载所用的 IMU 列布局（表头定位结果）
        ImuColumns imuColumns_{};
        std::vector<domain::GroundTruthPose> groundTruth_;
    };

} // namespace myslam::dataset
