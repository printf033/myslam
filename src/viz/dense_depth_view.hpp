#pragma once

/**
 * @file dense_depth_view.hpp
 * @brief 稠密深度面板：把 MASt3R 导出的深度图按时间戳对齐到回放画面上。
 *
 * @par 为什么需要它
 *
 * myslam 是稀疏特征点 VIO，`CloudView` 能画的只有几百个路标。想要看到
 * 「场景长什么样」，需要稠密几何，而估计器本身不产生它。
 *
 * `scripts/mast3r_depth.py` 离线跑 MASt3R，把每对关键帧的深度图写成
 * 16-bit PNG。本类负责在读回放时按时间戳取出对应那一张，上色后并进画布。
 *
 * @par 边界：只用于显示
 *
 * 这些深度图**从不回灌估计器**。MASt3R 的输出是逐对图相对尺度的，与 VIO
 * 的世界尺度对不齐；把它塞进状态估计只会引入一个系统性偏差。这里刻意只
 * 做「看一眼」的功能，保证深度图缺失或过期时不会改变任何一个位姿。
 *
 * @par 为什么用 uint16 毫米
 *
 * OpenCV 用 `IMREAD_UNCHANGED` 直接读成 CV_16U，不需要自定义浮点加载器，
 * 而 0.5 mm 的量化误差远小于 MASt3R 本身的度量精度。0 表示无效像素。
 *
 * 约束：只依赖 OpenCV 与标准库。
 */

#include "logger.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace myslam::viz
{

    /**
     * @brief 深度面板的渲染规格
     */
    struct DenseDepthConfig
    {
        int width{260};
        int height{260};
        /// 上色范围（毫米）。0 表示按每张图的实际分位数自适应。
        double minMillimetres{0.0};
        double maxMillimetres{0.0};
        /// 自适应时使用的分位（0.02 = 去掉最暗/最亮的 2%）
        double lowPercentile{0.02};
        double highPercentile{0.98};
    };

    /**
     * @brief 按时间戳索引的稠密深度图集合
     */
    class DenseDepthView
    {
    public:
        explicit DenseDepthView(const DenseDepthConfig &config = {})
            : config_(config)
        {
        }

        /**
         * @brief 加载 `mast3r_depth.py` 写出的目录
         *
         * @param directory 含 index.csv 与 depth/ 的目录
         * @return 成功加载的条目数；0 表示目录无效或为空
         */
        std::size_t load(const std::filesystem::path &directory)
        {
            entries_.clear();
            directory_ = directory;
            if (directory.empty())
            {
                return 0;
            }
            const std::filesystem::path index = directory / "index.csv";
            std::ifstream in(index);
            if (!in)
            {
                return 0;
            }

            std::string line;
            // 跳过表头：第一行是字段名，不是数据
            std::getline(in, line);
            while (std::getline(in, line))
            {
                if (line.empty() || line[0] == '#')
                {
                    continue;
                }
                std::istringstream stream(line);
                std::string tsText;
                std::string imageName;
                std::string depthName;
                std::string confText;
                if (!std::getline(stream, tsText, ','))
                {
                    continue;
                }
                if (!std::getline(stream, imageName, ','))
                {
                    continue;
                }
                if (!std::getline(stream, depthName, ','))
                {
                    continue;
                }
                std::getline(stream, confText, ',');
                try
                {
                    Entry entry;
                    entry.timestampMicroseconds = std::stoll(tsText);
                    entry.depthPath = directory / "depth" / depthName;
                    if (tsText == "-1" || !std::filesystem::exists(entry.depthPath))
                    {
                        continue;
                    }
                    entries_.push_back(std::move(entry));
                }
                catch (const std::exception &)
                {
                    // 坏行跳过：宁可少一张图，也不猜时间戳
                }
            }

            std::sort(entries_.begin(), entries_.end(),
                      [](const Entry &a, const Entry &b) { return a.timestampMicroseconds < b.timestampMicroseconds; });
            cacheIndex_ = kNoCache;
            return entries_.size();
        }

        /**
         * @brief 一张深度图的原始数据（未上色）
         *
         * 反投影需要毫米数值本身，不是上色后的 BGR，所以单独开一个出口，
         * 由调用方做几何转换。缓存与上色互不干扰。
         */
        struct RawFrame
        {
            std::vector<std::uint16_t> millimetres{}; ///< 行优先，0 = 无效
            int width{0};
            int height{0};
            double ageSeconds{0.0};       ///< 与请求时刻的差，恒 >= 0
            double timestampSeconds{0.0}; ///< 这张深度图自己的时刻（绝对秒）
        };

        /**
         * @brief 取与给定时刻最接近的深度图原始数据
         * @return 无数据、超出 maxAge、读取失败时返回 nullopt
         */
        [[nodiscard]] std::optional<RawFrame> fetchRaw(double timestampSeconds, double maxAgeSeconds) const
        {
            if (entries_.empty())
            {
                return std::nullopt;
            }
            const auto target = static_cast<long long>(std::llround(timestampSeconds * 1e6));
            const std::size_t best = nearestIndex(target);
            if (best == kNoCache)
            {
                return std::nullopt;
            }
            const long long ageMicros = std::llabs(entries_[best].timestampMicroseconds - target);
            if (ageMicros > static_cast<long long>(maxAgeSeconds * 1e6))
            {
                return std::nullopt;
            }

            const cv::Mat raw = cv::imread(entries_[best].depthPath.string(), cv::IMREAD_UNCHANGED);
            if (raw.empty())
            {
                return std::nullopt;
            }
            RawFrame frame;
            frame.width = raw.cols;
            frame.height = raw.rows;
            frame.ageSeconds = static_cast<double>(ageMicros) * 1e-6;
            frame.timestampSeconds = static_cast<double>(entries_[best].timestampMicroseconds) * 1e-6;
            frame.millimetres.resize(static_cast<std::size_t>(raw.cols) * static_cast<std::size_t>(raw.rows));
            for (int y = 0; y < raw.rows; ++y)
            {
                auto *dst = frame.millimetres.data() + static_cast<std::size_t>(y) * static_cast<std::size_t>(raw.cols);
                if (raw.type() == CV_16U)
                {
                    const auto *src = raw.ptr<unsigned short>(y);
                    std::copy(src, src + raw.cols, dst);
                }
                else
                {
                    const auto *src = raw.ptr<unsigned char>(y);
                    for (int x = 0; x < raw.cols; ++x)
                    {
                        dst[x] = static_cast<std::uint16_t>(src[x]) * 256U;
                    }
                }
            }
            return frame;
        }

        [[nodiscard]] bool empty() const noexcept { return entries_.empty(); }
        [[nodiscard]] std::size_t size() const noexcept { return entries_.size(); }
        [[nodiscard]] const DenseDepthConfig &config() const noexcept { return config_; }

        /**
         * @brief 渲染与给定时刻最接近的深度图
         *
         * @param timestampSeconds 绝对相机时间（与数据集时间戳同一基准）
         * @return config().height × config().width 的 BGR 图；无数据时返回提示底板
         */
        [[nodiscard]] cv::Mat render(double timestampSeconds, double maxAgeSeconds = 2.0)
        {
            cv::Mat canvas(config_.height, config_.width, CV_8UC3, cv::Scalar(26, 24, 22));
            if (entries_.empty())
            {
                drawHint(canvas, "depth: no data");
                return canvas;
            }

            const auto target = static_cast<long long>(std::llround(timestampSeconds * 1e6));
            const std::size_t best = nearestIndex(target);
            if (best == kNoCache)
            {
                drawHint(canvas, "depth: out of range");
                return canvas;
            }

            const long long ageMicros = std::llabs(entries_[best].timestampMicroseconds - target);
            if (ageMicros > static_cast<long long>(maxAgeSeconds * 1e6))
            {
                drawHint(canvas, "depth: stale");
                return canvas;
            }

            if (best != cacheIndex_)
            {
                if (!loadDepth(best))
                {
                    drawHint(canvas, "depth: read failed");
                    return canvas;
                }
                cacheIndex_ = best;
            }

            colourise();
            cv::resize(coloured_, coloured_, cv::Size(config_.width, config_.height), 0.0, 0.0, cv::INTER_NEAREST);
            cv::Mat out = coloured_.clone();

            // 角标：显示的是哪一刻的深度，以及它与当前帧差多少。
            // 数字必须露出来——深度图是滞后几帧的，藏起来会让人以为它是实时的。
            char label[96];
            std::snprintf(label, sizeof(label), "MASt3R depth  +%.2fs", static_cast<double>(ageMicros) * 1e-6);
            cv::putText(out, label, cv::Point(6, 16), cv::FONT_HERSHEY_SIMPLEX, 0.40, cv::Scalar(20, 20, 20), 2);
            cv::putText(out, label, cv::Point(6, 16), cv::FONT_HERSHEY_SIMPLEX, 0.40, cv::Scalar(230, 230, 230), 1);
            return out;
        }

    private:
        struct Entry
        {
            long long timestampMicroseconds{0};
            std::filesystem::path depthPath;
        };

        static constexpr std::size_t kNoCache = static_cast<std::size_t>(-1);

        /**
         * @brief 二分找时间上最近的条目
         *
         * 深度图只覆盖采样出的关键帧，所以「最近」不等于「同一帧」：命中后
         * 调用方还要检查时间差，过期的不画。
         */
        [[nodiscard]] std::size_t nearestIndex(long long targetMicros) const
        {
            if (entries_.empty())
            {
                return kNoCache;
            }
            const auto it =
                std::lower_bound(entries_.begin(), entries_.end(), targetMicros, [](const Entry &entry, long long value)
                                 { return entry.timestampMicroseconds < value; });
            if (it == entries_.begin())
            {
                return 0;
            }
            if (it == entries_.end())
            {
                return entries_.size() - 1;
            }
            const auto prev = std::prev(it);
            const long long dNext = std::llabs(it->timestampMicroseconds - targetMicros);
            const long long dPrev = std::llabs(prev->timestampMicroseconds - targetMicros);
            return dNext < dPrev ? static_cast<std::size_t>(std::distance(entries_.begin(), it))
                                 : static_cast<std::size_t>(std::distance(entries_.begin(), prev));
        }

        bool loadDepth(std::size_t index)
        {
            // IMREAD_UNCHANGED 是必须的：默认的 IMREAD_COLOR 会把 16 位
            // 深度图当图像做 gamma/色深转换，毫米数值直接被改写。
            depth_ = cv::imread(entries_[index].depthPath.string(), cv::IMREAD_UNCHANGED);
            if (depth_.empty())
            {
                return false;
            }
            // 多通道（例如 16 位三通道 PNG）不能按单通道解释：下面的
            // colourise() 按单通道写入，会把交错的多通道数据当成深度值，
            // 画面变成垃圾而不报错。明确拒绝而不是静默产出错图。
            if (depth_.channels() != 1)
            {
                mylog::warn("[深度面板] {} 有 {} 个通道，只接受单通道深度图", entries_[index].depthPath.string(),
                            depth_.channels());
                return false;
            }
            if (depth_.type() == CV_8U)
            {
                // 与 fetchRaw 的降级路径保持同一口径：8 位值视为高字节
                // （×256），而不是直接当成毫米。两处不一致时，同一张图会
                // 在实时路径与重建路径下给出相差 256 倍的深度。
                depth_.convertTo(depth_, CV_16U, 256.0);
            }
            else if (depth_.type() != CV_16U)
            {
                depth_.convertTo(depth_, CV_16U);
            }
            return true;
        }

        /// 16 位毫米 -> 伪彩色 BGR；0 视为无效，涂成深色
        void colourise()
        {
            double lo = config_.minMillimetres;
            double hi = config_.maxMillimetres;
            if (!(hi > lo))
            {
                std::vector<unsigned short> valid;
                valid.reserve(static_cast<std::size_t>(depth_.total()) / 4 + 1);
                // 抽样统计：全分辨率排序在 512x512 上每帧几毫秒，仍是纯浪费
                constexpr int kStep = 4;
                for (int y = 0; y < depth_.rows; y += kStep)
                {
                    const auto *row = depth_.ptr<unsigned short>(y);
                    for (int x = 0; x < depth_.cols; x += kStep)
                    {
                        const unsigned short v = row[x];
                        if (v > 0)
                        {
                            valid.push_back(v);
                        }
                    }
                }
                if (valid.empty())
                {
                    coloured_ = cv::Mat::zeros(depth_.size(), CV_8UC3);
                    return;
                }
                const auto lowIt =
                    valid.begin() + static_cast<std::ptrdiff_t>(config_.lowPercentile * (valid.size() - 1));
                const auto highIt =
                    valid.begin() + static_cast<std::ptrdiff_t>(config_.highPercentile * (valid.size() - 1));
                std::nth_element(valid.begin(), lowIt, valid.end());
                const double low = *lowIt;
                std::nth_element(valid.begin(), highIt, valid.end());
                const double high = *highIt;
                lo = low;
                hi = high > low ? high : low + 1.0;
            }

            const double span = std::max(1.0, hi - lo);
            cv::Mat gray8(depth_.size(), CV_8U);
            for (int y = 0; y < depth_.rows; ++y)
            {
                const auto *src = depth_.ptr<unsigned short>(y);
                auto *dst = gray8.ptr<unsigned char>(y);
                for (int x = 0; x < depth_.cols; ++x)
                {
                    const unsigned short v = src[x];
                    if (v == 0)
                    {
                        dst[x] = 0;
                        continue;
                    }
                    const double t = std::clamp((static_cast<double>(v) - lo) / span, 0.0, 1.0);
                    dst[x] = static_cast<unsigned char>(std::lround(t * 254.0) + 1);
                }
            }
            cv::applyColorMap(gray8, coloured_, cv::COLORMAP_TURBO);
            // 无效像素回到近黑，免得它们被 turbo 的最低端染成深蓝而看起来像"近"
            for (int y = 0; y < depth_.rows; ++y)
            {
                const auto *src = depth_.ptr<unsigned short>(y);
                auto *dst = coloured_.ptr<cv::Vec3b>(y);
                for (int x = 0; x < depth_.cols; ++x)
                {
                    if (src[x] == 0)
                    {
                        dst[x] = cv::Vec3b(24, 22, 20);
                    }
                }
            }
        }

        static void drawHint(cv::Mat &canvas, const char *text)
        {
            cv::putText(canvas, text, cv::Point(10, canvas.rows / 2), cv::FONT_HERSHEY_SIMPLEX, 0.45,
                        cv::Scalar(150, 150, 150), 1);
        }

        DenseDepthConfig config_{};
        std::filesystem::path directory_{};
        std::vector<Entry> entries_;
        std::size_t cacheIndex_{kNoCache};
        cv::Mat depth_{};
        cv::Mat coloured_{};
    };

} // namespace myslam::viz
