#pragma once

/**
 * @file cloud_view.hpp
 * @brief 可交互的三维点云视图：把估计器的路标与轨迹画成实时 3D 面板。
 *
 * @par 为什么自己做软件渲染而不是引 OpenGL/imgui
 *
 * 现有回放窗口是 @c cv::imshow 同步阻塞的一张画布，交互靠 @c cv::waitKey(1)。
 * 引入 OpenGL 需要自己的事件泵与上下文，会和这套生命周期打架；而 MASt3R-SLAM
 * 那种 imgui 方案还要新依赖。
 *
 * 本类的做法是：透视投影 + z-buffer 全用 @c cv::Mat 的内存直接写，
 * 输出一张 BGR 图，@c DatasetVisualizer 把它 @c hconcat 到画布右侧即可。
 * 代价是没有硬件抗锯齿，收益是零新依赖、与现有窗口同生共死、鼠标交互
 * 直接走 @c cv::setMouseCallback。
 *
 * @par 交互
 *
 * - 左键拖拽：绕竖直轴/俯仰旋转
 * - 右键拖拽：平移观察中心
 * - 滚轮（后端支持时）：缩放；不支持时用 @c +/@c - 键
 * - @c r 键：重置视角到自动取景
 *
 * 约束：只依赖 OpenCV 与标准库。
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <numbers>
#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp> // cv::EVENT_* 鼠标事件常量
#include <opencv2/imgproc.hpp>
#include <span>
#include <string>
#include <vector>

namespace myslam::viz
{

    /**
     * @brief 三维面板的尺寸与渲染预算
     *
     * 放在命名空间层而不是嵌套在 @c CloudView 里：作为构造函数的默认实参时，
     * 嵌套类型的默认成员初始化器在类定义完成前还不可见（GCC 会直接报错）。
     */
    struct CloudViewConfig
    {
        int width{520};
        int height{480};
        double fovDegrees{50.0};
        /// 每帧最多画多少点（超出均匀抽样）。3D 面板只是看趋势，不必全画。
        std::size_t maxPoints{180000};
        /// 点的像素边长，1 表示一个像素
        int pointSize{2};
    };

    /**
     * @brief 三维点云面板：透视投影 + z-buffer，输出 BGR 图像
     */
    class CloudView
    {
    public:
        using ViewConfig = CloudViewConfig;

        explicit CloudView(ViewConfig config = {})
            : config_(config),
              distance_(6.0)
        {
        }

        [[nodiscard]] const ViewConfig &config() const noexcept { return config_; }

        /**
         * @brief 鼠标事件入口，直接接到 @c cv::setMouseCallback
         *
         * @param event  OpenCV 鼠标事件
         * @param x      @c EVENT_LBUTTONDOWN 时为按下点，拖拽时为当前位置
         * @param y      同上
         * @param flags  拖拽时携带 @c cv::EVENT_FLAG_LBUTTON 等
         */
        void onMouse(int event, int x, int y, int flags)
        {
            const bool leftDown = (flags & cv::EVENT_FLAG_LBUTTON) != 0;
            const bool rightDown = (flags & cv::EVENT_FLAG_RBUTTON) != 0;

            switch (event)
            {
            case cv::EVENT_LBUTTONDOWN:
            case cv::EVENT_RBUTTONDOWN:
                dragging_ = true;
                lastX_ = x;
                lastY_ = y;
                return;
            case cv::EVENT_LBUTTONUP:
            case cv::EVENT_RBUTTONUP:
                dragging_ = false;
                return;
            case cv::EVENT_MOUSEMOVE:
                break;
            case cv::EVENT_MOUSEWHEEL:
                // delta 在 flags 的高 16 位，正为向上滚
                {
                    const int delta = cv::getMouseWheelDelta(flags);
                    distance_ = std::clamp(distance_ * (delta > 0 ? 0.9 : 1.1), 0.05, 5000.0);
                }
                return;
            default:
                return;
            }

            if (!dragging_ || (!leftDown && !rightDown))
            {
                dragging_ = false;
                return;
            }

            const int dx = x - lastX_;
            const int dy = y - lastY_;
            lastX_ = x;
            lastY_ = y;

            if (rightDown || (leftDown && (flags & cv::EVENT_FLAG_CTRLKEY) != 0))
            {
                // 平移：按当前视距换算，屏幕上拖多少像素就移动多少
                const double scale = distance_ * 0.0018;
                center_ += right_ * (-dx * scale) + upView_ * (dy * scale);
            }
            else if (leftDown)
            {
                yaw_ += static_cast<double>(dx) * 0.008;
                pitch_ = std::clamp(pitch_ + static_cast<double>(dy) * 0.008, -1.45, 1.45);
            }
        }

        /**
         * @brief 键盘入口（在 @c cv::waitKey 的返回值上调用）
         * @return true 表示该键被本视图消费
         */
        bool onKey(int key)
        {
            switch (key)
            {
            case '+':
            case '=':
                distance_ = std::max(0.05, distance_ * 0.85);
                return true;
            case '-':
            case '_':
                distance_ *= 1.18;
                return true;
            case 'r':
            case 'R':
                requestedFit_ = true;
                return true;
            default:
                return false;
            }
        }

        /**
         * @brief 一帧要画的三维内容
         *
         * 全部是世界系坐标，与估计器输出的地图一致；@c mapId 不同的点用不同颜色，
         * 这样 @c RESET_PIPELINE 之后的新世代一眼可辨。
         */
        struct Scene
        {
            std::span<const cv::Point3f> points{};
            std::span<const int> pointMapIds{};
            /**
             * @brief 稠密点（如 MASt3R 深度反投影），世界系
             *
             * 与 @c points 分开而不是合并：两者的来源与可信度不同（稀疏点
             * 是估计器的状态变量，稠密点是外部模型的预测），混在一个
             * span 里就没法用颜色区分，也看不出两者是否对得上。
             */
            std::span<const cv::Point3f> densePoints{};
            std::span<const cv::Point3f> trajectory{};
            /// 当前相机位置（世界系），为空时不画
            std::array<cv::Point3f, 2> cameraSegment{};
            bool hasCamera{false};
            cv::Mat currentImage{}; ///< 可选：画在角落的当前帧缩略图
            std::vector<std::string> statusLines{};
        };

        /**
         * @brief 渲染一帧面板
         * @param scene 世界系几何
         * @return @c config().height × @c config().width 的 BGR 图；无内容时返回深色底板
         */
        [[nodiscard]] cv::Mat render(const Scene &scene)
        {
            const int w = config_.width;
            const int h = config_.height;
            cv::Mat canvas(h, w, CV_8UC3, cv::Scalar(28, 26, 24));

            if (scene.points.empty() && scene.densePoints.empty())
            {
                drawHint(canvas, "3D: waiting for map points");
                return canvas;
            }

            // 自动取景：首次、用户按 r、或点云规模翻倍时重算。
            //
            // 为什么需要"翻倍时重算"：第一帧往往只有十几个点，按那时定下的视距，
            // 后面几百个点会全部挤出画面或缩成一点。回放是渐进的，取景必须跟着长。
            if (requestedFit_ || scene.points.size() > fittedCount_ * 2U)
            {
                fitTo(scene.points);
                fittedCount_ = std::max<std::size_t>(scene.points.size(), 1);
                requestedFit_ = false;
            }

            // 相机基：由 yaw/pitch 定方向，eye = center + distance * dir
            const double cp = std::cos(pitch_);
            const cv::Point3f dir(static_cast<float>(cp * std::sin(yaw_)), static_cast<float>(std::sin(pitch_)),
                                  static_cast<float>(cp * std::cos(yaw_)));
            const cv::Point3f eye = center_ + dir * static_cast<float>(distance_);

            cv::Point3f forward = center_ - eye;
            const double fn = std::sqrt(forward.x * forward.x + forward.y * forward.y + forward.z * forward.z);
            if (fn < 1e-9)
            {
                drawHint(canvas, "3D: degenerate view");
                return canvas;
            }
            forward = forward / static_cast<float>(fn);
            // 世界 z 朝上（重力对齐后），故 up 取 (0,0,1) 与之叉乘
            cv::Point3f up(0.0F, 0.0F, 1.0F);
            cv::Point3f right = cross(forward, up);
            if (norm(right) < 1e-6F)
            {
                right = cv::Point3f(1.0F, 0.0F, 0.0F);
            }
            right = right / norm(right);
            const cv::Point3f camUp = cross(right, forward);

            right_ = right;
            upView_ = camUp;

            const double focal = 0.5 * static_cast<double>(h) / std::tan(config_.fovDegrees * std::numbers::pi / 360.0);
            const cv::Point2f principal(static_cast<float>(w) * 0.5F, static_cast<float>(h) * 0.5F);

            // z-buffer：每像素记录最近的深度
            std::vector<float> zbuf(static_cast<std::size_t>(w) * static_cast<std::size_t>(h),
                                    std::numeric_limits<float>::infinity());

            // 地面参考网格：pitch 变化时才有空间感
            drawGroundGrid(canvas, eye, forward, right, camUp, focal, principal, zbuf);

            // ---- 点云 ----
            const std::size_t total = scene.points.size();
            const std::size_t stride = std::max<std::size_t>(1, total / std::max<std::size_t>(1, config_.maxPoints));
            const int half = std::max(0, config_.pointSize / 2);

            for (std::size_t k = 0; k < total; k += stride)
            {
                const cv::Point3f &p = scene.points[k];
                const cv::Point3f rel = p - eye;
                const float zc = dot(rel, forward);
                if (zc < 0.02F)
                {
                    continue;
                }
                const float u = static_cast<float>(focal) * dot(rel, right) / zc + principal.x;
                const float v = -static_cast<float>(focal) * dot(rel, camUp) / zc + principal.y;
                if (u < -1.0F || u >= static_cast<float>(w) + 1.0F || v < -1.0F || v >= static_cast<float>(h) + 1.0F)
                {
                    continue;
                }

                // 越远越暗：没有光照，用深度做明暗，层次才看得出来
                const double near = std::max(0.15, distance_ * 0.15);
                const double far = std::max(near + 1e-6, distance_ * 2.4);
                const double t = std::clamp((static_cast<double>(zc) - near) / (far - near), 0.0, 1.0);
                const double shade = 1.0 - 0.55 * t;

                const int mapId = (k < scene.pointMapIds.size()) ? scene.pointMapIds[k] : 0;
                cv::Scalar color = mapColor(mapId);
                color *= shade;

                const int ui = static_cast<int>(std::lround(u));
                const int vi = static_cast<int>(std::lround(v));
                for (int dy = -half; dy <= half; ++dy)
                {
                    const int yy = vi + dy;
                    if (yy < 0 || yy >= h)
                    {
                        continue;
                    }
                    std::uint8_t *row = canvas.ptr<std::uint8_t>(yy);
                    float *zrow = zbuf.data() + static_cast<std::size_t>(yy) * static_cast<std::size_t>(w);
                    for (int dx = -half; dx <= half; ++dx)
                    {
                        const int xx = ui + dx;
                        if (xx < 0 || xx >= w)
                        {
                            continue;
                        }
                        if (zc >= zrow[xx])
                        {
                            continue;
                        }
                        zrow[xx] = zc;
                        std::uint8_t *px = row + static_cast<std::size_t>(xx) * 3U;
                        px[0] = static_cast<std::uint8_t>(std::clamp(color[0], 0.0, 255.0));
                        px[1] = static_cast<std::uint8_t>(std::clamp(color[1], 0.0, 255.0));
                        px[2] = static_cast<std::uint8_t>(std::clamp(color[2], 0.0, 255.0));
                    }
                }
            }

            // ---- 稠密点（外部模型预测，与稀疏路标分开着色）----
            //
            // 单像素、不参与 maxPoints 抽样：稠密点的价值就在于「密」，
            // 抽样到几百个就退化成和稀疏点一样，看不出形状。代价是这层
            // 绘制比稀疏层慢，所以只在淡青色上画一层，不透明度由颜色本身
            // 控制（与背景混色），不做 alpha 混合。
            if (!scene.densePoints.empty())
            {
                const std::size_t denseTotal = scene.densePoints.size();
                const std::size_t denseStride =
                    std::max<std::size_t>(1, denseTotal / std::max<std::size_t>(1, config_.maxPoints * 4U));
                for (std::size_t k = 0; k < denseTotal; k += denseStride)
                {
                    const cv::Point3f rel = scene.densePoints[k] - eye;
                    const float zc = dot(rel, forward);
                    if (zc < 0.02F)
                    {
                        continue;
                    }
                    const float u = static_cast<float>(focal) * dot(rel, right) / zc + principal.x;
                    const float v = -static_cast<float>(focal) * dot(rel, camUp) / zc + principal.y;
                    const int ui = static_cast<int>(std::lround(u));
                    const int vi = static_cast<int>(std::lround(v));
                    if (ui < 0 || ui >= w || vi < 0 || vi >= h)
                    {
                        continue;
                    }
                    float *zrow = zbuf.data() + static_cast<std::size_t>(vi) * static_cast<std::size_t>(w);
                    if (zc >= zrow[ui])
                    {
                        continue;
                    }
                    // 不写 z-buffer：稠密点只作底衬，稀疏路标必须能盖在它上面，
                    // 否则「路标对不对得上」这个最重要的观察就被挡住了。
                    std::uint8_t *px = canvas.ptr<std::uint8_t>(vi) + static_cast<std::size_t>(ui) * 3U;
                    px[0] = static_cast<std::uint8_t>(200);
                    px[1] = static_cast<std::uint8_t>(150);
                    px[2] = static_cast<std::uint8_t>(40);
                }
            }

            // ---- 轨迹 ----
            drawPolyline3d(canvas, scene.trajectory, eye, forward, right, camUp, focal, principal, zbuf,
                           cv::Scalar(60, 60, 235), 2);

            // ---- 当前相机 ----
            if (scene.hasCamera)
            {
                drawPolyline3d(canvas, scene.cameraSegment, eye, forward, right, camUp, focal, principal, zbuf,
                               cv::Scalar(80, 235, 255), 2);
            }

            drawAxes(canvas);
            drawStatus(canvas, scene);

            if (!scene.currentImage.empty())
            {
                drawInset(canvas, scene.currentImage);
            }
            return canvas;
        }

        /// 把视角重置为「下次 render 时自动取景」
        void requestFit() noexcept { requestedFit_ = true; }

    private:
        static cv::Point3f cross(const cv::Point3f &a, const cv::Point3f &b) noexcept
        {
            return cv::Point3f(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
        }

        static float dot(const cv::Point3f &a, const cv::Point3f &b) noexcept
        {
            return a.x * b.x + a.y * b.y + a.z * b.z;
        }

        static float norm(const cv::Point3f &a) noexcept { return std::sqrt(dot(a, a)); }

        /**
         * @brief 按点云包围盒自动取景
         *
         * 取 90 分位半径而不是最大半径：边缘的几个离群点不该决定整体缩放。
         */
        void fitTo(std::span<const cv::Point3f> points)
        {
            double sx = 0.0;
            double sy = 0.0;
            double sz = 0.0;
            std::size_t n = 0;
            for (const cv::Point3f &p : points)
            {
                if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
                {
                    continue;
                }
                sx += p.x;
                sy += p.y;
                sz += p.z;
                ++n;
            }
            if (n == 0)
            {
                return;
            }
            const cv::Point3f c(static_cast<float>(sx / static_cast<double>(n)),
                                static_cast<float>(sy / static_cast<double>(n)),
                                static_cast<float>(sz / static_cast<double>(n)));
            std::vector<float> radii;
            radii.reserve(n);
            for (const cv::Point3f &p : points)
            {
                if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
                {
                    continue;
                }
                radii.push_back(norm(p - c));
            }
            if (radii.empty())
            {
                return;
            }
            const auto mid = radii.begin() + static_cast<std::ptrdiff_t>(radii.size() * 95 / 100);
            std::nth_element(radii.begin(), mid, radii.end());
            const float radius = std::max(*mid, 1e-3F);
            center_ = c;
            distance_ = static_cast<double>(radius) * 2.2;
            pitch_ = 0.55;
        }

        /// 按地图世代取色：新世代换个色相，RESET_PIPELINE 之后一眼可辨
        static cv::Scalar mapColor(int mapId) noexcept
        {
            static constexpr double kTable[6][3] = {
                {0.42, 0.78, 0.98}, // 蓝
                {0.55, 0.90, 0.60}, // 绿
                {0.98, 0.80, 0.45}, // 橙
                {0.90, 0.60, 0.95}, // 紫
                {0.60, 0.95, 0.95}, // 青
                {0.95, 0.70, 0.70}, // 粉
            };
            const int idx = ((mapId % 6) + 6) % 6;
            return cv::Scalar(255.0 * kTable[idx][0], 255.0 * kTable[idx][1], 255.0 * kTable[idx][2]);
        }

        /// 地面网格：给没有光照的线框一个空间参考
        void drawGroundGrid(cv::Mat &canvas, const cv::Point3f &eye, const cv::Point3f &forward,
                            const cv::Point3f &right, const cv::Point3f &camUp, double focal,
                            const cv::Point2f &principal, std::vector<float> &zbuf) const
        {
            const double span = std::max(1.0, distance_ * 1.6);
            const double step = span / 8.0;
            const int steps = 8;
            std::vector<cv::Point3f> segs;
            segs.reserve(static_cast<std::size_t>(4 * (steps + 1) * 2));
            for (int i = -steps; i <= steps; ++i)
            {
                const double o = i * step;
                segs.emplace_back(center_.x + static_cast<float>(o), center_.y - static_cast<float>(span), 0.0F);
                segs.emplace_back(center_.x + static_cast<float>(o), center_.y + static_cast<float>(span), 0.0F);
                segs.emplace_back(center_.x - static_cast<float>(span), center_.y + static_cast<float>(o), 0.0F);
                segs.emplace_back(center_.x + static_cast<float>(span), center_.y + static_cast<float>(o), 0.0F);
            }
            // 网格画在点云之前、用一半的 zbuffer 权重：它只是参考线，不该遮挡点
            drawPolyline3d(canvas, segs, eye, forward, right, camUp, focal, principal, zbuf, cv::Scalar(72, 70, 68), 1,
                           /*writeDepth=*/false);
        }

        /**
         * @brief 把世界系折线投影成屏幕线并画出来
         *
         * @param writeDepth 网格这类参考线写 false，避免把点云的深度挡掉
         */
        void drawPolyline3d(cv::Mat &canvas, std::span<const cv::Point3f> pts, const cv::Point3f &eye,
                            const cv::Point3f &forward, const cv::Point3f &right, const cv::Point3f &camUp,
                            double focal, const cv::Point2f &principal, std::vector<float> &zbuf,
                            const cv::Scalar &color, int thickness, bool writeDepth = true) const
        {
            const int w = canvas.cols;
            const int h = canvas.rows;
            cv::Point prev;
            bool hasPrev = false;
            for (const cv::Point3f &p : pts)
            {
                const cv::Point3f rel = p - eye;
                const float zc = dot(rel, forward);
                if (zc < 0.02F)
                {
                    hasPrev = false;
                    continue;
                }
                const double u = focal * static_cast<double>(dot(rel, right)) / zc + principal.x;
                const double v = -focal * static_cast<double>(dot(rel, camUp)) / zc + principal.y;
                const cv::Point cur(static_cast<int>(std::lround(u)), static_cast<int>(std::lround(v)));
                if (hasPrev && thickness > 1)
                {
                    // 粗线时逐段画，段间自动连线；z 只用于遮挡判断
                    if (writeDepth)
                    {
                        const float zcPrev = zc;
                        const cv::Point midp((prev.x + cur.x) / 2, (prev.y + cur.y) / 2);
                        if (midp.x >= 0 && midp.x < w && midp.y >= 0 && midp.y < h)
                        {
                            zbuf[static_cast<std::size_t>(midp.y) * static_cast<std::size_t>(w) +
                                 static_cast<std::size_t>(midp.x)] =
                                std::min(zbuf[static_cast<std::size_t>(midp.y) * static_cast<std::size_t>(w) +
                                              static_cast<std::size_t>(midp.x)],
                                         zcPrev * 0.999F);
                        }
                    }
                    cv::line(canvas, prev, cur, color, thickness, cv::LINE_AA);
                }
                else if (!hasPrev)
                {
                    cv::circle(canvas, cur, thickness, color, cv::FILLED, cv::LINE_AA);
                }
                prev = cur;
                hasPrev = true;
            }
        }

        void drawAxes(cv::Mat &canvas) const
        {
            // 左下角罗盘：告诉用户当前 yaw 大致多少
            const int ox = 46;
            const int oy = canvas.rows - 46;
            const int len = 26;
            const double sx = std::sin(yaw_) * len;
            const double sy = std::cos(yaw_) * len;
            cv::line(canvas, cv::Point(ox, oy), cv::Point(ox - static_cast<int>(sx), oy - static_cast<int>(sy)),
                     cv::Scalar(120, 200, 255), 2, cv::LINE_AA);
            cv::circle(canvas, cv::Point(ox, oy), 3, cv::Scalar(200, 200, 200), cv::FILLED);
            cv::putText(canvas, "N",
                        cv::Point(ox - static_cast<int>(sx * 1.3) - 4, oy - static_cast<int>(sy * 1.3) + 4),
                        cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(160, 160, 160), 1, cv::LINE_AA);
        }

        void drawStatus(cv::Mat &canvas, const Scene &scene) const
        {
            // 文字底色：稠密点云的密度足以让白色文字完全读不出来，而这一栏
            // 的每一个数字都是判断「稠密层可不可信」的依据，读不出来等于没有。
            const int stripHeight = 22 + 18 * (1 + static_cast<int>(scene.statusLines.size())) + 6;
            cv::Mat overlay = canvas(cv::Rect(0, 0, canvas.cols, std::min(stripHeight, canvas.rows)));
            overlay.convertTo(overlay, -1, 0.25, 0.0);

            int y = 20;
            cv::putText(canvas, "3D  drag:rotate  right:pan  +/-:zoom  r:fit", cv::Point(10, y),
                        cv::FONT_HERSHEY_SIMPLEX, 0.38, cv::Scalar(170, 170, 170), 1, cv::LINE_AA);
            y += 18;
            char line[160];
            if (scene.densePoints.empty())
            {
                std::snprintf(line, sizeof(line), "pts %zu  dist %.2f", scene.points.size(), distance_);
            }
            else
            {
                // 两个数必须同时露出来：稀疏点是估计器的状态，稠密点是外部
                // 模型的预测，混在一起看会误以为它们同等可信。
                std::snprintf(line, sizeof(line), "pts %zu  dense %zu  dist %.2f", scene.points.size(),
                              scene.densePoints.size(), distance_);
            }
            cv::putText(canvas, line, cv::Point(10, y), cv::FONT_HERSHEY_SIMPLEX, 0.38, cv::Scalar(200, 200, 200), 1,
                        cv::LINE_AA);
            y += 18;
            for (const std::string &s : scene.statusLines)
            {
                if (y > canvas.rows - 90)
                {
                    break;
                }
                cv::putText(canvas, s, cv::Point(10, y), cv::FONT_HERSHEY_SIMPLEX, 0.38, cv::Scalar(190, 220, 190), 1,
                            cv::LINE_AA);
                y += 17;
            }
        }

        void drawInset(cv::Mat &canvas, const cv::Mat &image) const
        {
            const int insetW = std::max(80, canvas.cols / 4);
            const double scale = static_cast<double>(insetW) / static_cast<double>(image.cols);
            cv::Mat small;
            cv::resize(image, small, cv::Size(), scale, scale, cv::INTER_AREA);
            if (small.channels() == 1)
            {
                cv::cvtColor(small, small, cv::COLOR_GRAY2BGR);
            }
            const int x = canvas.cols - small.cols - 8;
            const int y = canvas.rows - small.rows - 8;
            if (x < 0 || y < 0)
            {
                return;
            }
            small.copyTo(canvas(cv::Rect(x, y, small.cols, small.rows)));
            cv::rectangle(canvas, cv::Rect(x - 1, y - 1, small.cols + 2, small.rows + 2), cv::Scalar(110, 110, 110), 1);
        }

        static void drawHint(cv::Mat &canvas, const char *text)
        {
            cv::putText(canvas, text, cv::Point(14, canvas.rows / 2), cv::FONT_HERSHEY_SIMPLEX, 0.5,
                        cv::Scalar(140, 140, 140), 1, cv::LINE_AA);
        }

        ViewConfig config_{};
        double yaw_{0.7};
        double pitch_{0.55};
        double distance_{6.0};
        cv::Point3f center_{0.0F, 0.0F, 0.0F};
        cv::Point3f right_{1.0F, 0.0F, 0.0F};
        cv::Point3f upView_{0.0F, 0.0F, 1.0F};
        bool dragging_{false};
        int lastX_{0};
        int lastY_{0};
        bool requestedFit_{true};
        /// 上次取景时的点数，用于判断点云是否已显著增长
        std::size_t fittedCount_{0};
    };

} // namespace myslam::viz
