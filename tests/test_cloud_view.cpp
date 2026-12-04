/**
 * @file test_cloud_view.cpp
 * @brief 三维点云视图的交互与渲染契约。
 *
 * 这些断言钉住的是「用户能看见什么、拖动能改变什么」，不是像素级外观：
 * 外观会随配色调整，交互语义不该跟着漂。
 */

#include "viz/cloud_view.hpp"
#include <cmath>
#include <cstdio>
#include <opencv2/core.hpp>
#include <vector>

namespace
{

    int g_checks = 0;
    int g_failures = 0;

    void check(bool condition, const char *what)
    {
        ++g_checks;
        if (!condition)
        {
            ++g_failures;
            std::printf("FAIL: %s\n", what);
        }
    }

    /// 生成一团测试点云：避免随机数，保证可复现
    std::vector<cv::Point3f> makeCloud(int n = 500)
    {
        std::vector<cv::Point3f> pts;
        pts.reserve(static_cast<std::size_t>(n));
        for (int i = 0; i < n; ++i)
        {
            const float t = static_cast<float>(i) / static_cast<float>(n);
            pts.emplace_back(std::sin(t * 20.0F) * 1.5F, std::cos(t * 13.0F) * 1.5F, t * 2.0F);
        }
        return pts;
    }

    /// 统计非背景像素：背景是 (28,26,24)
    int litPixels(const cv::Mat &img)
    {
        int count = 0;
        for (int y = 0; y < img.rows; ++y)
        {
            const auto *row = img.ptr<std::uint8_t>(y);
            for (int x = 0; x < img.cols; ++x)
            {
                const std::uint8_t *px = row + static_cast<std::ptrdiff_t>(x) * 3;
                if (px[0] != 28 || px[1] != 26 || px[2] != 24)
                {
                    ++count;
                }
            }
        }
        return count;
    }

} // namespace

int main()
{
    // ---- 1. 空场景也要给出定尺寸底板，否则 hconcat 会因尺寸不一致失败 ----
    {
        myslam::viz::CloudView view(myslam::viz::CloudViewConfig{.width = 320, .height = 240});
        const cv::Mat img = view.render(myslam::viz::CloudView::Scene{});
        check(img.cols == 320 && img.rows == 240, "空场景输出尺寸等于配置");
        check(img.type() == CV_8UC3, "输出是 BGR 三通道");
    }

    // ---- 2. 有点云时确实画出了东西 ----
    {
        myslam::viz::CloudView view(myslam::viz::CloudViewConfig{.width = 400, .height = 300});
        const auto pts = makeCloud();
        myslam::viz::CloudView::Scene scene;
        scene.points = pts;
        const cv::Mat img = view.render(scene);
        check(img.cols == 400 && img.rows == 300, "有内容时尺寸不变");
        check(litPixels(img) > 1000, "点云被画到了画布上");
    }

    // ---- 3. 同一场景两次渲染结果一致（视角无隐藏状态漂移）----
    {
        myslam::viz::CloudView view(myslam::viz::CloudViewConfig{.width = 300, .height = 220});
        const auto pts = makeCloud();
        myslam::viz::CloudView::Scene scene;
        scene.points = pts;
        const cv::Mat a = view.render(scene);
        const cv::Mat b = view.render(scene);
        check(cv::norm(a, b, cv::NORM_INF) == 0.0, "同一场景连续两次渲染逐像素相同");
    }

    // ---- 4. 左键拖拽改变视角：渲染结果必须变 ----
    {
        myslam::viz::CloudView view(myslam::viz::CloudViewConfig{.width = 300, .height = 220});
        const auto pts = makeCloud();
        myslam::viz::CloudView::Scene scene;
        scene.points = pts;
        const cv::Mat before = view.render(scene);

        view.onMouse(cv::EVENT_LBUTTONDOWN, 100, 100, cv::EVENT_FLAG_LBUTTON);
        view.onMouse(cv::EVENT_MOUSEMOVE, 160, 130, cv::EVENT_FLAG_LBUTTON);
        view.onMouse(cv::EVENT_LBUTTONUP, 160, 130, 0);
        const cv::Mat after = view.render(scene);

        check(cv::norm(before, after, cv::NORM_INF) > 0.0, "左键拖拽改变了画面");
    }

    // ---- 5. 松开按键后移动鼠标不再旋转 ----
    {
        myslam::viz::CloudView view(myslam::viz::CloudViewConfig{.width = 300, .height = 220});
        const auto pts = makeCloud();
        myslam::viz::CloudView::Scene scene;
        scene.points = pts;
        (void)view.render(scene);

        view.onMouse(cv::EVENT_LBUTTONDOWN, 100, 100, cv::EVENT_FLAG_LBUTTON);
        view.onMouse(cv::EVENT_LBUTTONUP, 100, 100, 0);
        const cv::Mat a = view.render(scene);
        view.onMouse(cv::EVENT_MOUSEMOVE, 200, 180, 0); // 无按键
        const cv::Mat b = view.render(scene);

        check(cv::norm(a, b, cv::NORM_INF) == 0.0, "未按键时的鼠标移动不改变视角");
    }

    // ---- 6. 键盘缩放键被消费，且画面随之变化 ----
    {
        myslam::viz::CloudView view(myslam::viz::CloudViewConfig{.width = 300, .height = 220});
        const auto pts = makeCloud();
        myslam::viz::CloudView::Scene scene;
        scene.points = pts;
        const cv::Mat before = view.render(scene);

        const bool consumed = view.onKey('+');
        check(consumed, "'+' 被视图消费");
        const cv::Mat after = view.render(scene);
        check(cv::norm(before, after, cv::NORM_INF) > 0.0, "缩放改变了画面");

        check(!view.onKey('q'), "'q' 不被视图消费（留给退出逻辑）");
    }

    // ---- 7. 点云增长到两倍时自动重取景：远处的点不该被挤出画面 ----
    {
        myslam::viz::CloudView view(myslam::viz::CloudViewConfig{.width = 320, .height = 240});
        std::vector<cv::Point3f> small;
        for (int i = 0; i < 20; ++i)
        {
            small.emplace_back(static_cast<float>(i) * 0.01F, 0.0F, 0.0F);
        }
        myslam::viz::CloudView::Scene s1;
        s1.points = small;
        const cv::Mat first = view.render(s1);
        check(litPixels(first) > 0, "小点云可见");

        // 规模翻倍并扩展到 50 米外
        std::vector<cv::Point3f> grown = small;
        for (int i = 0; i < 40; ++i)
        {
            grown.emplace_back(static_cast<float>(i) * 1.2F, 0.5F, 0.3F);
        }
        myslam::viz::CloudView::Scene s2;
        s2.points = grown;
        const cv::Mat second = view.render(s2);
        check(litPixels(second) > litPixels(first) / 2, "点云扩张后没有被整体挤出画面");
    }

    std::printf("\n%d 项检查，%d 项失败\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
