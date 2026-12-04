#pragma once

/**
 * @file subt_dataset.hpp
 * @brief SubT-MRS 数据集读取：IMU CSV、相机时间戳与图像索引。
 *
 * 数据布局（与 MASt3R-Fusion 的 Handheld1_Folder 一致）：
 * @code
 * Handheld1_Folder/
 *   cam_0/
 *     0.png, 1.png, ...
 *     timestamps.txt   # 每行一个纳秒时间戳
 *   imu/
 *     imu_data.csv     # timestamp, q_x, q_y, q_z, q_w, ang_vel_{x,y,z}, lin_acc_{x,y,z}
 * @endcode
 *
 * 所有时间戳在内部统一换算为相对序列首帧的秒数，并先在 int64 域内相减再转
 * double，避免纳秒级绝对时间戳在 double 下丢失有效位。
 */

#include "domain/types.hpp"
#include "logger.hpp"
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
     * @brief 一条 IMU 原始记录（时间已相对化）
     */
    struct ImuRecord
    {
        double timestamp{0.0};                     // 相对秒
        domain::Vec3 gyro = domain::Vec3::Zero();  // 角速度 (rad/s)
        domain::Vec3 accel = domain::Vec3::Zero(); // 比力 (m/s^2)
    };

    /**
     * @brief 序列加载失败的具体原因
     */
    struct DatasetError
    {
        std::string message; ///< 面向使用者的说明
    };

    /**
     * @brief SubT 序列读取器：负责加载时间戳与 IMU，并按序号定位图像
     */
    class SubtSequence
    {
    public:
        SubtSequence(std::filesystem::path cameraDir, std::filesystem::path imuCsv, std::filesystem::path stampFile)
            : cameraDir_(std::move(cameraDir)),
              imuCsv_(std::move(imuCsv)),
              stampFile_(std::move(stampFile))
        {
        }

        /**
         * @brief 加载全部元数据
         * @return 成功时无值；目录/文件缺失或格式错误时返回具体原因
         */
        std::expected<void, DatasetError> load()
        {
            if (!std::filesystem::is_directory(cameraDir_))
            {
                const std::string message = std::format("相机图像目录不存在: {}", cameraDir_.string());
                mylog::error("{}", message);
                return std::unexpected(DatasetError{message});
            }
            if (const auto stamps = loadStamps(); !stamps)
            {
                return std::unexpected(stamps.error());
            }
            if (const auto imu = loadImu(); !imu)
            {
                return std::unexpected(imu.error());
            }
            if (stampsNs_.empty() || imuNs_.empty())
            {
                const std::string message =
                    std::format("时间戳或 IMU 数据为空: stamps={}, imu={}", stampsNs_.size(), imuNs_.size());
                mylog::error("{}", message);
                return std::unexpected(DatasetError{message});
            }

            // 相对化：int64 域先减原点，再换算到秒，避免 1.68e18 ns 的精度损失
            originNs_ = std::min(stampsNs_.front(), imuNs_.front());
            stamps_.reserve(stampsNs_.size());
            for (const std::int64_t ns : stampsNs_)
            {
                stamps_.push_back(static_cast<double>(ns - originNs_) * 1e-9);
            }
            for (std::size_t i = 0; i < imuNs_.size(); ++i)
            {
                imu_[i].timestamp = static_cast<double>(imuNs_[i] - originNs_) * 1e-9;
            }

            mylog::info("[数据加载] 图像 {} 帧, IMU {} 条, 时长 {:.2f} s", stamps_.size(), imu_.size(),
                        stamps_.back() - stamps_.front());
            mylog::info("[数据加载] IMU 平均频率 {:.1f} Hz, 图像平均频率 {:.1f} Hz", estimateImuRate(),
                        estimateCameraRate());
            if (imu_[0].timestamp > stamps_.front())
            {
                mylog::warn("[数据加载] 首条 IMU 晚于首帧图像 {:.3f} s，初始化阶段可能缺少惯性数据",
                            imu_[0].timestamp - stamps_.front());
            }
            return {};
        }

        /**
         * @brief 图像帧数
         */
        std::size_t size() const { return stamps_.size(); }

        /**
         * @brief 各帧相对时间戳（秒，升序）
         */
        const std::vector<double> &stamps() const { return stamps_; }

        /**
         * @brief 全部 IMU 记录（按时间升序，时间已相对化）
         */
        const std::vector<ImuRecord> &imu() const { return imu_; }

        /**
         * @brief 第 index 帧图像的路径（cam_0/<index>.png）
         */
        std::string imagePath(std::size_t index) const
        {
            return (cameraDir_ / (std::to_string(index) + ".png")).string();
        }

        /**
         * @brief 由首尾时间戳估计的 IMU 平均频率 (Hz)；样本不足 2 条时返回 0
         */
        double estimateImuRate() const
        {
            if (imu_.size() < 2)
            {
                return 0.0;
            }
            const double span = imu_.back().timestamp - imu_.front().timestamp;
            return span > 0.0 ? static_cast<double>(imu_.size() - 1) / span : 0.0;
        }

        /**
         * @brief 由首尾时间戳估计的相机平均帧率 (Hz)；样本不足 2 帧时返回 0
         */
        double estimateCameraRate() const
        {
            if (stamps_.size() < 2)
            {
                return 0.0;
            }
            const double span = stamps_.back() - stamps_.front();
            return span > 0.0 ? static_cast<double>(stamps_.size() - 1) / span : 0.0;
        }

    private:
        std::expected<void, DatasetError> loadStamps()
        {
            std::ifstream in(stampFile_);
            if (!in)
            {
                const std::string message = std::format("无法打开时间戳文件: {}", stampFile_.string());
                mylog::error("{}", message);
                return std::unexpected(DatasetError{message});
            }
            std::string line;
            while (std::getline(in, line))
            {
                if (line.empty())
                {
                    continue;
                }
                // 与 IMU CSV 不同，时间戳是序列的时间基准，坏行不能静默跳过。
                // 必须先 trim：CRLF 文件的每行末尾带 '\r'，不裁掉会让
                // from_chars 停在 '\r' 上，整个文件被误判为「格式错误」。
                const std::string_view trimmed = trim(line);
                if (trimmed.empty())
                {
                    continue;
                }
                std::int64_t value = 0;
                if (!parseInt64(trimmed, value))
                {
                    const std::string message = std::format("时间戳格式错误: '{}'", line);
                    mylog::error("{}", message);
                    return std::unexpected(DatasetError{message});
                }
                stampsNs_.push_back(value);
            }
            if (stampsNs_.empty())
            {
                const std::string message = std::format("时间戳文件为空: {}", stampFile_.string());
                mylog::error("{}", message);
                return std::unexpected(DatasetError{message});
            }
            return {};
        }

        std::expected<void, DatasetError> loadImu()
        {
            std::ifstream in(imuCsv_);
            if (!in)
            {
                const std::string message = std::format("无法打开 IMU 文件: {}", imuCsv_.string());
                mylog::error("{}", message);
                return std::unexpected(DatasetError{message});
            }
            std::string line;
            if (!std::getline(in, line))
            {
                const std::string message = std::format("IMU 文件为空: {}", imuCsv_.string());
                mylog::error("{}", message);
                return std::unexpected(DatasetError{message});
            }
            imu_.reserve(200000);
            imuNs_.reserve(200000);
            // 上面读掉的那一行未必是表头：无表头文件会让它成为第一条样本。
            // 判定依据是「首字段能否解析为整数」，而不是「是否含字母」——
            // 科学计数法的数据行（1.5e-3）同样含字母，用后者会把第一条样本
            // 误当表头丢掉。
            const std::size_t firstComma = line.find(',');
            const std::string_view firstField =
                trim(std::string_view(line).substr(0, firstComma == std::string::npos ? line.size() : firstComma));
            std::int64_t probeStamp = 0;
            const bool hasHeaderLine = !parseInt64(firstField, probeStamp);
            bool pendingFirstLine = !hasHeaderLine;
            std::size_t badRows = 0;
            while (true)
            {
                if (!pendingFirstLine && !std::getline(in, line))
                {
                    break;
                }
                pendingFirstLine = false;
                if (line.empty())
                {
                    continue;
                }
                // 列: timestamp, qx, qy, qz, qw, wx, wy, wz, ax, ay, az
                std::string_view view(line);
                const std::size_t comma = view.find(',');
                std::int64_t stamp = 0;
                // 时间戳必须直接从文本解析成 int64：先落 double 再转换时，
                // 1.68e18 的 ulp 是 256 ns，精度在「int64 域相减」之前就丢了，
                // 文件头承诺的亚微秒精度因此落空。
                if (comma == std::string_view::npos || !parseInt64(trim(view.substr(0, comma)), stamp))
                {
                    ++badRows;
                    continue;
                }
                double fields[11] = {};
                if (!parseCsv(view.substr(comma + 1), fields + 1, 10))
                {
                    ++badRows;
                    continue; // 跳过坏行，避免单行异常中断整段序列
                }
                imuNs_.push_back(stamp);
                ImuRecord record;
                record.gyro = domain::Vec3(fields[5], fields[6], fields[7]);
                record.accel = domain::Vec3(fields[8], fields[9], fields[10]);
                imu_.push_back(record);
            }
            if (badRows > 0)
            {
                mylog::warn("[SubT] IMU 文件有 {} 行无法解析（已跳过，共 {} 行有效）", badRows, imu_.size());
            }
            if (imu_.empty())
            {
                const std::string message = std::format("IMU 文件无有效数据行: {}", imuCsv_.string());
                mylog::error("{}", message);
                return std::unexpected(DatasetError{message});
            }
            if (const auto problem = validateImuMagnitudes(); problem.has_value())
            {
                const std::string message = std::format("{}: {}", *problem, imuCsv_.string());
                mylog::error("{}", message);
                return std::unexpected(DatasetError{message});
            }
            return {};
        }

        /// 去掉首尾空白（CRLF 文件的每行末字段会带 '\r'）
        [[nodiscard]] static std::string_view trim(std::string_view text)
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

        /// 整数需要直接解析：纳秒时间戳转 double 会丢掉亚微秒精度
        [[nodiscard]] static bool parseInt64(std::string_view text, std::int64_t &out)
        {
            if (text.empty())
            {
                return false;
            }
            const auto [parsed, ec] = std::from_chars(text.data(), text.data() + text.size(), out);
            return ec == std::errc{} && parsed == text.data() + text.size();
        }

        /// `|accel|` 中位数必须接近重力：这是「列序或单位读错」的唯一通用证据
        [[nodiscard]] std::optional<std::string> validateImuMagnitudes() const
        {
            std::vector<double> norms;
            norms.reserve(imu_.size());
            for (const auto &record : imu_)
            {
                norms.push_back(record.accel.norm());
            }
            if (norms.empty())
            {
                return std::string("IMU 为空");
            }
            const auto mid = norms.begin() + static_cast<std::ptrdiff_t>(norms.size() / 2);
            std::nth_element(norms.begin(), mid, norms.end());
            const double median = *mid;
            if (!(median > 5.0 && median < 15.0))
            {
                return std::format("IMU 加速度中位模长 {:.3f} m/s^2 不在 [5, 15]：列序或单位可能不对", median);
            }
            return std::nullopt;
        }

        /**
         * @brief 解析固定列数的逗号分隔行
         *
         * 使用 std::from_chars 而非 std::stod：后者以异常报告解析失败，
         * 会把"跳过一行坏数据"这种常规分支变成异常路径。from_chars 不分配、
         * 不抛异常，且不依赖 locale（stod 受全局 locale 影响）。
         *
         * @param line     待解析的整行
         * @param out      输出数组，长度至少 expected
         * @param expected 期望字段数
         * @return 字段数不足或有字段无法解析为有限数值时返回 false
         */
        static bool parseCsv(std::string_view line, double *out, int expected)
        {
            std::size_t begin = 0;
            int count = 0;
            while (count < expected)
            {
                const std::size_t end = line.find(',', begin);
                const std::size_t length = (end == std::string_view::npos ? line.size() : end) - begin;
                const char *first = line.data() + begin;
                const char *last = first + length;

                // 字段级 trim：CRLF 文件的每个行末字段都带 '\r'，
                // from_chars 会停在它上面导致整行解析失败。
                while (first < last && (*first == ' ' || *first == '\t' || *first == '\r'))
                {
                    ++first;
                }
                while (last > first && (*(last - 1) == ' ' || *(last - 1) == '\t' || *(last - 1) == '\r'))
                {
                    --last;
                }

                double value = 0.0;
                const auto [parsed, ec] = std::from_chars(first, last, value);
                if (ec != std::errc{} || parsed != last || !std::isfinite(value))
                {
                    return false;
                }
                out[count] = value;
                ++count;

                if (end == std::string_view::npos)
                {
                    break;
                }
                begin = end + 1;
            }
            return count == expected;
        }

        std::filesystem::path cameraDir_;
        std::filesystem::path imuCsv_;
        std::filesystem::path stampFile_;

        std::vector<std::int64_t> stampsNs_;
        std::vector<std::int64_t> imuNs_;
        std::vector<double> stamps_;
        std::vector<ImuRecord> imu_;
        std::int64_t originNs_{0};
    };

} // namespace myslam::dataset
