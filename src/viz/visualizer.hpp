#pragma once

/**
 * @file visualizer.hpp
 * @brief 数据集回放的实时可视化：特征跟踪画面、轨迹小地图与状态叠加。
 *
 * 两种输出可同时使用：
 *   - `showWindow`：OpenCV 窗口实时显示（需要 DISPLAY，按 q/ESC 退出）；
 *   - `videoPath`：把同样画面编码写入视频文件，便于回看与分享。
 *
 * 画面布局：上方左半是原始鱼眼图（叠加原始像素坐标的特征点与有效视场
 * 轮廓），右半是同一帧经去畸变后的目标画幅图像（叠加跟踪器实际使用的
 * 目标像素坐标）；下方为状态栏：左侧是轨迹小地图（世界系 XY，黄=估计、
 * 蓝=真值），右侧是运行状态文字。颜色约定：绿色=跨帧跟踪成功，橙色=本帧新增。
 *
 * 两侧必须使用各自的像素坐标：跟踪器输出的 uv 是虚拟针孔坐标，直接画在
 * 鱼眼原图上会系统性偏移，看起来像跟踪错乱。
 */

#include "common/dataset_config.hpp"
#include "domain/ports.hpp"
#include "domain/types.hpp"
#include "logger.hpp"
#include "viz/cloud_view.hpp"
#include "viz/dense_depth_view.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <filesystem>
#include <opencv2/core.hpp>
#include <opencv2/core/utils/logger.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <string>
#include <string_view>
// std::this_thread::sleep_for 用于按时间戳节流；不可依赖 OpenCV 头间接引入。
#include <thread>
#include <utility>
#include <vector>

namespace myslam::viz
{

    /**
     * @brief 回放可视化器
     */
    class DatasetVisualizer
    {
    public:
        explicit DatasetVisualizer(const dataset::VisualizationConfig &config)
            : config_(config),
              cloudView_(makeViewConfig(config))
        {
            active_ = config_.showWindow || !config_.videoPath.empty();
            if (!active_)
            {
                return;
            }
            if (config_.showWindow)
            {
                try
                {
                    cv::namedWindow(kWindowName, cv::WINDOW_NORMAL);
                    cv::resizeWindow(kWindowName, 720, 720);
                    if (config_.show3d)
                    {
                        // userdata 带回本对象：cv::setMouseCallback 只收裸函数指针，
                        // 捕获式 lambda 转不过去。
                        cv::setMouseCallback(kWindowName, &DatasetVisualizer::onMouseThunk, this);
                    }
                }
                catch (const cv::Exception &error)
                {
                    // 无 DISPLAY（SSH/容器）时窗口后端不可用：降级为纯视频/无输出。
                    // 错误信息统一走 mylog（项目规范）：此处已进入回放阶段，
                    // 日志系统早已初始化，不存在“日志不可用”的情况。
                    mylog::warn("[可视化] 无法创建窗口（{}），已关闭实时显示", error.what());
                    config_.showWindow = false;
                    active_ = !config_.videoPath.empty();
                }
            }
            if (!config_.videoPath.empty() && config_.videoPath.has_parent_path())
            {
                std::error_code ec;
                std::filesystem::create_directories(config_.videoPath.parent_path(), ec);
            }
        }

        ~DatasetVisualizer()
        {
            if (writer_.isOpened())
            {
                writer_.release();
            }
            if (config_.showWindow)
            {
                cv::destroyWindow(kWindowName);
            }
        }

        DatasetVisualizer(const DatasetVisualizer &) = delete;
        DatasetVisualizer &operator=(const DatasetVisualizer &) = delete;

        /**
         * @brief 是否有可用输出（窗口或视频）；两者都关闭时渲染全部跳过
         */
        bool active() const { return active_; }

        /**
         * @brief 用户是否请求退出（窗口按键或 Ctrl-C）
         */
        bool shouldQuit() const { return quit_; }

        /**
         * @brief 渲染一帧
         *
         * @param gray 原始灰度图
         * @param frame 该帧的特征观测（uv 为目标模型像素）
         * @param trail 世界系 XY 轨迹点（关键帧位姿）
         * @param statusLines 状态栏文字（英文，OpenCV 不支持中文渲染）
         * @param cameraTime 该帧的相机时间戳（秒），用于按真实节奏节流
         * @param undistorted 可选：同一帧的去畸变图像（目标画幅）
         * @param sourceMask 可选：原图有效视场掩码（CV_8UC1），描出真正参与约束的像素范围
         * @param groundTruth 可选：真值轨迹 XY，**必须已对齐到估计坐标系**。
         *        调用方负责 Umeyama 对齐：真值在世界系（动捕系），估计轨迹在
         *        初始化时刻的 IMU 系，两者差一个刚体变换。不对齐就叠上去，
         *        两条线会隔几十米，画布缩放也会被拉坏。
         * @param undistortedCaption 可选：右半图的标题。留空则用 "undistorted"。
         *        标题必须由调用方从相机模型的名字拼出来，不能写死模型名。
         * @param scene3d 可选：三维点云内容。非空且 @c config_.show3d 为真时，
         *        在画布右侧拼一块可交互 3D 面板；为空时布局与以前完全一致。
         *        点云坐标是世界系（与 traj 同一坐标系）。
         */
        void update(const cv::Mat &gray, const domain::Frame &frame, const std::vector<domain::Vec2> &trail,
                    const std::vector<std::string> &statusLines, double cameraTime,
                    const cv::Mat *undistorted = nullptr, const cv::Mat *sourceMask = nullptr,
                    const std::vector<domain::Vec2> *groundTruth = nullptr, std::string_view undistortedCaption = {},
                    const CloudView::Scene *scene3d = nullptr, const cv::Mat *denseDepth = nullptr)
        {
            if (!active_ || quit_)
            {
                return;
            }
            if (skipCounter_++ % std::max(1, config_.displayStride) != 0)
            {
                return;
            }

            cv::Mat canvas = buildCanvas(gray, frame, trail, statusLines, undistorted, sourceMask, groundTruth,
                                         undistortedCaption, scene3d, denseDepth);
            if (canvas.empty())
            {
                return;
            }

            if (!config_.videoPath.empty())
            {
                if (!writerTried_)
                {
                    writerTried_ = true;
                    openWriter(cv::Size(canvas.cols, canvas.rows));
                }
                // 画幅变化时必须重开：OpenCV 的 VideoWriter 不接受尺寸改变，
                // 会抛 -215 断言失败而不是丢弃该帧。
                if (writerSize_ != canvas.size())
                {
                    if (writer_.isOpened())
                    {
                        writer_.release();
                    }
                    writerSize_ = canvas.size();
                    openWriter(canvas.size());
                }
                if (writer_.isOpened())
                {
                    writer_.write(canvas);
                }
            }

            if (config_.showWindow)
            {
                // 并排布局后画幅变宽，构造时的固定窗口尺寸会把画面压扁。
                // 首次拿到真实画幅后按比例缩放到目标宽度（不超过 1600 px）。
                if (!windowSized_)
                {
                    windowSized_ = true;
                    const int targetWidth = std::min(1600, canvas.cols);
                    const double scale = static_cast<double>(targetWidth) / static_cast<double>(canvas.cols);
                    cv::resizeWindow(kWindowName, targetWidth,
                                     static_cast<int>(std::lround(static_cast<double>(canvas.rows) * scale)));
                }
                cv::imshow(kWindowName, canvas);
                const int key = cv::waitKey(1);
                if (key == 27 || key == 'q' || key == 'Q')
                {
                    quit_ = true;
                }
                else if (config_.show3d && key >= 0)
                {
                    // 3D 视图的视图控制键；不消费的键继续往下走（目前无其它用途）
                    (void)cloudView_.onKey(key);
                }

                // 按相机时间戳节流：playbackRate <= 0 表示不限速（离线全速）。
                // 处理慢于目标速率时不做任何等待，天然退化为全速播放。
                if (config_.playbackRate > 0.0)
                {
                    const auto now = std::chrono::steady_clock::now();
                    if (!timingStarted_)
                    {
                        timingStarted_ = true;
                        baseCameraTime_ = cameraTime;
                        baseWallTime_ = now;
                    }
                    else
                    {
                        const double targetSeconds = (cameraTime - baseCameraTime_) / config_.playbackRate;
                        const double elapsedSeconds = std::chrono::duration<double>(now - baseWallTime_).count();
                        if (targetSeconds > elapsedSeconds)
                        {
                            std::this_thread::sleep_for(std::chrono::duration<double>(targetSeconds - elapsedSeconds));
                        }
                    }
                }
                // 不依赖 WND_PROP_VISIBLE：部分 GTK 后端在首帧尚未映射窗口时返回 0，
                // 会误判为用户关闭窗口而立即退出。仅通过按键或 Ctrl-C 结束。
            }
        }

    private:
        inline static constexpr const char *kWindowName = "myslam VIO replay";

        /// 由可视化配置构造 3D 面板的尺寸参数
        static CloudView::ViewConfig makeViewConfig(const dataset::VisualizationConfig &config)
        {
            CloudView::ViewConfig view;
            view.width = std::max(120, config.view3dWidth);
            return view;
        }

        /**
         * @brief OpenCV 鼠标回调的静态转发
         *
         * @c cv::setMouseCallback 只接受函数指针，不带捕获的 lambda 转不过去。
         * @c userdata 已经是本对象指针，不再需要额外的静态实例指针。
         */
        static void onMouseThunk(int event, int x, int y, int flags, void *userdata)
        {
            auto *self = static_cast<DatasetVisualizer *>(userdata);
            if (self == nullptr)
            {
                return;
            }
            self->cloudView_.onMouse(event, x, y, flags);
        }

        /**
         * @brief 按可用编码器依次尝试打开视频文件
         *
         * 不同 OpenCV 构建启用的后端不同：mp4v 在部分发行版上不可用，
         * 因此回退到 AVI/MJPG（无损帧序列，文件较大但兼容性最好）。
         */
        void openWriter(const cv::Size &size)
        {
            const std::string path = config_.videoPath.string();
            const std::string ext = config_.videoPath.extension().string();
            const double fps = static_cast<double>(std::max(1, config_.videoFps));

            std::vector<std::pair<std::string, int>> candidates;
            if (ext == ".avi")
            {
                candidates.emplace_back(path, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
            }
            else
            {
                candidates.emplace_back(path, cv::VideoWriter::fourcc('m', 'p', '4', 'v'));
                candidates.emplace_back(path, cv::VideoWriter::fourcc('a', 'v', 'c', '1'));
                // 注意：不能对 config_.videoPath 调 replace_extension——
                // 那是破坏性修改成员，回退一次之后配置里的路径就被永久改成 .avi，
                // 后续日志与报告都会指向错误文件名。
                std::filesystem::path fallback = config_.videoPath;
                fallback.replace_extension(".avi");
                candidates.emplace_back(fallback.string(), cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
            }

            // 编码器探测会产生大量 OpenCV 内部报错，临时静音
            const auto previousLogLevel = cv::utils::logging::getLogLevel();
            cv::utils::logging::setLogLevel(cv::utils::logging::LOG_LEVEL_SILENT);
            for (const auto &[file, codec] : candidates)
            {
                if (writer_.open(file, codec, fps, size))
                {
                    cv::utils::logging::setLogLevel(previousLogLevel);
                    if (file != path)
                    {
                        mylog::warn("[可视化] {} 不可用，已回退写入 {}", path, file);
                    }
                    return;
                }
                writer_.release();
            }
            cv::utils::logging::setLogLevel(previousLogLevel);
            mylog::error("[可视化] 无法打开视频文件 {}：当前 OpenCV 构建没有可用的编码器", path);
        }

        /**
         * @brief 组装一帧完整画面：上方原图/去畸变图并排，下方轨迹小地图 + 状态栏
         * @return 拼好的画布；输入为空时返回空 Mat
         */
        cv::Mat buildCanvas(const cv::Mat &gray, const domain::Frame &frame, const std::vector<domain::Vec2> &trail,
                            const std::vector<std::string> &statusLines, const cv::Mat *undistorted,
                            const cv::Mat *sourceMask, const std::vector<domain::Vec2> *groundTruth,
                            std::string_view undistortedCaption, const CloudView::Scene *scene3d,
                            const cv::Mat *denseDepth)
        {
            if (gray.empty())
            {
                return {};
            }
            cv::Mat left = toBgr(gray);
            if (sourceMask != nullptr && !sourceMask->empty())
            {
                drawMaskOutline(left, *sourceMask);
            }
            // 原图这一侧用原始鱼眼像素，坐标才对得上
            drawFeatures(left, frame, /*useSourcePixel=*/true);
            drawCaption(left, "raw fisheye");

            cv::Mat top = left;
            if (undistorted != nullptr && !undistorted->empty())
            {
                cv::Mat right = toBgr(*undistorted);
                if (right.size() != left.size())
                {
                    cv::resize(right, right, left.size(), 0.0, 0.0, cv::INTER_LINEAR);
                }
                // 矫正图这一侧用目标像素（即跟踪器输出的 uv）
                drawFeatures(right, frame, /*useSourcePixel=*/false);
                drawCaption(right,
                            undistortedCaption.empty() ? std::string("undistorted") : std::string(undistortedCaption));
                cv::hconcat(left, right, top);
                // 中缝分隔线
                cv::line(top, cv::Point(left.cols, 0), cv::Point(left.cols, top.rows - 1), cv::Scalar(70, 70, 70), 2);
            }

            // 右侧三维面板：高度跟随图像区，宽度由配置固定。
            //
            // 即使还没有点云也要画（显示提示文字），否则画布宽度会在地图点出现的
            // 那一刻突变——视频写入器已经按旧尺寸打开，cv::VideoWriter::write 会
            // 直接抛断言失败。布局恒定比"省一块空白"重要得多。
            if (config_.show3d)
            {
                CloudView::Scene scene = scene3d != nullptr ? *scene3d : CloudView::Scene{};
                scene.currentImage = gray;
                CloudView::ViewConfig vcfg = cloudView_.config();
                vcfg.width = std::max(120, config_.view3dWidth);
                vcfg.height = std::max(120, top.rows);

                // 高度不匹配时重建：ViewConfig 只在构造时生效，这里显式对齐帧尺寸。
                if (vcfg.height != cloudView_.config().height || vcfg.width != cloudView_.config().width)
                {
                    cloudView_ = CloudView(vcfg);
                }
                cv::Mat panel3d = cloudView_.render(scene);
                if (panel3d.rows != top.rows)
                {
                    cv::resize(panel3d, panel3d, cv::Size(panel3d.cols, top.rows), 0.0, 0.0, cv::INTER_NEAREST);
                }
                cv::Mat merged;
                cv::hconcat(top, panel3d, merged);
                cv::line(merged, cv::Point(top.cols, 0), cv::Point(top.cols, merged.rows - 1), cv::Scalar(70, 70, 70),
                         2);
                top = merged;
            }

            // 稠密深度面板：MASt3R 的离线输出，只用于显示。
            // 放在最右侧并垂直居中，高度固定由 DenseDepthView 决定。
            if (denseDepth != nullptr && !denseDepth->empty())
            {
                cv::Mat depthPanel = *denseDepth;
                if (depthPanel.rows != top.rows)
                {
                    // 不拉伸到整列高度：深度图是正方形的，拉长会歪曲几何直觉。
                    // 上下补底色再拼，保持像素纵横比。
                    const int padTop = std::max(0, (top.rows - depthPanel.rows) / 2);
                    cv::Mat framed = cv::Mat::zeros(top.rows, depthPanel.cols, CV_8UC3);
                    framed.setTo(cv::Scalar(26, 24, 22));
                    depthPanel.copyTo(
                        framed(cv::Rect(0, padTop, depthPanel.cols, std::min(depthPanel.rows, top.rows - padTop))));
                    depthPanel = framed;
                }
                cv::Mat merged;
                cv::hconcat(top, depthPanel, merged);
                cv::line(merged, cv::Point(top.cols, 0), cv::Point(top.cols, merged.rows - 1), cv::Scalar(70, 70, 70),
                         2);
                top = merged;
            }

            // panelHeight 为 0 时 panel 是空 Mat，后续 rectangle/vconcat 会断言失败。
            // 配置层已把下界提到 1，这里对直接构造 VisualizationConfig 的调用方兜底。
            const int panelHeight = std::max(1, config_.panelHeight);
            cv::Mat panel = cv::Mat::zeros(panelHeight, top.cols, CV_8UC3);
            drawTrail(panel, trail, groundTruth);
            drawStatus(panel, statusLines);

            cv::Mat canvas;
            cv::vconcat(top, panel, canvas);
            return canvas;
        }

        /**
         * @brief 灰度图转 BGR；已是彩色则克隆后原样返回
         */
        static cv::Mat toBgr(const cv::Mat &image)
        {
            if (image.channels() == 1)
            {
                cv::Mat bgr;
                cv::cvtColor(image, bgr, cv::COLOR_GRAY2BGR);
                return bgr;
            }
            return image.clone();
        }

        /// 画特征点：原图侧用 @c sourcePixel，去畸变侧用 @c uv
        void drawFeatures(cv::Mat &image, const domain::Frame &frame, bool useSourcePixel) const
        {
            for (const domain::Observation &observation : frame.observations)
            {
                // 跟踪成功=绿色，新增=橙色
                const cv::Scalar color =
                    observation.kind == domain::ObservationKind::NEW ? cv::Scalar(0, 165, 255) : cv::Scalar(0, 255, 0);
                const domain::Vec2 point =
                    useSourcePixel && observation.sourcePixel ? *observation.sourcePixel : observation.uv;
                cv::circle(image, cv::Point(cvRound(point.x()), cvRound(point.y())), 3, color, 1, cv::LINE_AA);
            }
        }

        /**
         * @brief 描出原图上能映射进目标画幅的区域
         *
         * 鱼眼视场远大于虚拟针孔画幅，外围像素不参与任何后端约束。掩码在一次
         * 回放里恒定，轮廓只算一次；每帧 findContours 纯属浪费。
         */
        void drawMaskOutline(cv::Mat &image, const cv::Mat &mask)
        {
            if (mask.size() != image.size() || mask.type() != CV_8UC1)
            {
                return;
            }
            if (!maskContoursReady_ || maskContoursSize_ != mask.size())
            {
                maskContours_.clear();
                cv::findContours(mask.clone(), maskContours_, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
                maskContoursSize_ = mask.size();
                maskContoursReady_ = true;
            }
            cv::drawContours(image, maskContours_, -1, cv::Scalar(255, 255, 0), 1, cv::LINE_AA);
        }

        /**
         * @brief 在画面左上角写字幕（黑底描边 + 白字）
         */
        static void drawCaption(cv::Mat &image, const std::string &text)
        {
            // 先黑底描边再写白字：图像亮暗都能看清，且不遮住下方特征点
            const cv::Point origin(8, 20);
            cv::putText(image, text, origin, cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 0), 3, cv::LINE_AA);
            cv::putText(image, text, origin, cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(235, 235, 235), 1, cv::LINE_AA);
        }

        /**
         * @brief 在面板左侧画轨迹小地图（世界系 XY，含比例尺；起点绿、当前红）
         *
         * 估计轨迹黄色、真值蓝色。两者**共用同一缩放范围**——各自算范围会让
         * 两条线错位，看上去像两个独立的小地图。因此范围必须同时包含两组点。
         *
         * 绘制顺序是先真值后估计：估计轨迹保持在最上层（它是主角），真值在
         * 偏离处露出蓝色。完全重合时看到黄色，意味着对齐良好。
         */
        void drawTrail(cv::Mat &panel, const std::vector<domain::Vec2> &trail,
                       const std::vector<domain::Vec2> *groundTruth) const
        {
            const int size = std::min(panel.rows, panel.cols);
            const cv::Rect roi(0, 0, size, size);
            cv::rectangle(panel, roi, cv::Scalar(40, 40, 40), 1);

            if (trail.empty())
            {
                cv::putText(panel, "no trajectory yet", cv::Point(10, size / 2), cv::FONT_HERSHEY_SIMPLEX, 0.45,
                            cv::Scalar(140, 140, 140), 1, cv::LINE_AA);
                return;
            }

            double minX = 0.0, maxX = 0.0, minY = 0.0, maxY = 0.0;
            const auto expand = [&](const std::vector<domain::Vec2> &points)
            {
                for (const auto &p : points)
                {
                    minX = std::min(minX, p.x());
                    maxX = std::max(maxX, p.x());
                    minY = std::min(minY, p.y());
                    maxY = std::max(maxY, p.y());
                }
            };
            expand(trail);
            if (groundTruth != nullptr)
            {
                expand(*groundTruth);
            }

            const double spanX = std::max(maxX - minX, 1.0);
            const double spanY = std::max(maxY - minY, 1.0);
            const double span = std::max(spanX, spanY) * 1.1;
            const double cx = (minX + maxX) * 0.5;
            const double cy = (minY + maxY) * 0.5;
            const int margin = 12;

            auto project = [&](const domain::Vec2 &p)
            {
                const double u = (p.x() - cx) / span + 0.5;
                const double v = (p.y() - cy) / span + 0.5;
                return cv::Point(margin + static_cast<int>(u * (size - 2 * margin)),
                                 size - margin - static_cast<int>(v * (size - 2 * margin)));
            };

            // 真值：蓝色，先画，让估计轨迹压在上面
            if (groundTruth != nullptr && groundTruth->size() >= 2)
            {
                for (std::size_t i = 1; i < groundTruth->size(); ++i)
                {
                    cv::line(panel, project((*groundTruth)[i - 1]), project((*groundTruth)[i]), cv::Scalar(255, 100, 0),
                             1, cv::LINE_AA);
                }
            }

            for (std::size_t i = 1; i < trail.size(); ++i)
            {
                cv::line(panel, project(trail[i - 1]), project(trail[i]), cv::Scalar(0, 255, 255), 1, cv::LINE_AA);
            }
            if (groundTruth != nullptr && !groundTruth->empty())
            {
                cv::circle(panel, project(groundTruth->back()), 2, cv::Scalar(255, 100, 0), cv::FILLED, cv::LINE_AA);
            }
            cv::circle(panel, project(trail.front()), 3, cv::Scalar(0, 255, 0), cv::FILLED, cv::LINE_AA);
            cv::circle(panel, project(trail.back()), 3, cv::Scalar(0, 0, 255), cv::FILLED, cv::LINE_AA);

            char scale[64];
            std::snprintf(scale, sizeof(scale), "%.1f m", span);
            cv::putText(panel, scale, cv::Point(6, size - 6), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(160, 160, 160),
                        1, cv::LINE_AA);
        }

        /**
         * @brief 在面板右侧逐行写状态文字，超出面板高度时截断
         */
        void drawStatus(cv::Mat &panel, const std::vector<std::string> &statusLines) const
        {
            const int size = std::min(panel.rows, panel.cols);
            int y = 22;
            for (const auto &line : statusLines)
            {
                cv::putText(panel, line, cv::Point(size + 10, y), cv::FONT_HERSHEY_SIMPLEX, 0.45,
                            cv::Scalar(230, 230, 230), 1, cv::LINE_AA);
                y += 20;
                if (y > panel.rows - 6)
                {
                    break;
                }
            }
            cv::putText(panel, "green: tracked  orange: new  yellow: est  blue: GT",
                        cv::Point(size + 10, panel.rows - 10), cv::FONT_HERSHEY_SIMPLEX, 0.36,
                        cv::Scalar(140, 140, 140), 1, cv::LINE_AA);
        }

        dataset::VisualizationConfig config_;
        CloudView cloudView_;
        bool active_{false};
        bool quit_{false};
        std::size_t skipCounter_{0};
        bool writerTried_{false};
        cv::Size writerSize_{};
        bool windowSized_{false};
        bool timingStarted_{false};
        double baseCameraTime_{0.0};
        std::chrono::steady_clock::time_point baseWallTime_{};
        cv::VideoWriter writer_;
        /// 有效视场轮廓缓存：掩码在整段回放内恒定，只需算一次
        bool maskContoursReady_{false};
        cv::Size maskContoursSize_{};
        std::vector<std::vector<cv::Point>> maskContours_;
    };

} // namespace myslam::viz
