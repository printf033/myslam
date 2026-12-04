#pragma once

/**
 * @file camera_intrinsics.hpp
 * @brief 统一的相机内参描述：同一套数据既能表达针孔相机，也能表达 MEI 鱼眼相机。
 *
 * 全项目只有这一份相机内参定义。它属于领域层：配置解析、数据集读取、
 * 前端去畸变与后端重投影共用同一份结构，避免「后端针孔内参」与「前端
 * 标定」各存一份、靠调用点手工同步。
 *
 * @par 为什么同时保留投影参数与虚拟针孔参数
 *
 * MEI 相机可用两种模型消费：
 *   - @c MeiCameraModel：真实 MEI 投影（全向视场，供支持它的后端）；
 *   - @c VirtualPinholeModel：把视场收窄到等效针孔（@c pinholeScale），
 *     供只接受针孔重投影的后端（如 gtsam 的 @c Cal3_S2 因子）。
 *
 * 因此本结构同时描述这两组量，由装配层按估计器能力选择模型。调用方不再
 * 自己乘 @c pinholeScale —— 那是模型的选择，而不是内参的算术。
 *
 * 约束：本文件只依赖标准库。
 */

#include <cmath>
#include <cstdint>
#include <optional>
#include <string_view>

namespace myslam::camera
{

    /**
     * @brief 支持的相机投影模型
     */
    enum class CameraModel : std::uint8_t
    {
        PINHOLE,     ///< 针孔模型：只用 fx / fy / cx / cy
        MEI,         ///< Unified (MEI) 全向模型：额外用 xi、径向/切向畸变与虚拟针孔缩放
        EQUIDISTANT, ///< Kannala-Brandt 等距投影（常见鱼眼标定）：用 k1..k4 的 theta 多项式
    };

    /**
     * @brief 相机内参（针孔 / MEI / equidistant 共用）
     *
     * 默认值是 640x480、fx=fy=460 的针孔仿真内参。真实标定必须显式给出，
     * 不要依赖默认值。
     *
     * @par 畸变字段按模型分工
     *
     * - @c k1 / @c k2 / @c p1 / @c p2：MEI 的径向 + 切向畸变。
     * - @c k1 / @c k2 / @c k3 / @c k4：equidistant 的 theta 多项式系数。
     *
     * 两组重叠在 @c k1 / @c k2 上，但**语义不同**：MEI 把它们乘在
     * 归一化平面坐标 r 上，equidistant 把它们乘在入射角 theta 上。同一个
     * 数值放进同一个槽位会被两类模型解读成不同的东西——切换模型时
     * 必须连系数一起换，不能只改 @c model。
     */
    struct CameraIntrinsics
    {
        CameraModel model{CameraModel::PINHOLE};

        /// 投影参数：针孔下即 fx / fy / cx / cy；MEI 下为球面投影参数；equidistant 下即 f
        double fx{460.0};
        double fy{460.0};
        double cx{320.0};
        double cy{240.0};

        /// MEI 专有：镜面参数；equidistant 与针孔模型下忽略
        double xi{0.0};

        /// MEI 径向 (k1, k2) 与切向 (p1, p2) 畸变；equidistant 下 k1 / k2 改作 theta 多项式的前两项
        double k1{0.0};
        double k2{0.0};
        double p1{0.0};
        double p2{0.0};

        /// equidistant 专有：theta 多项式的 3、4 次项；MEI 与针孔模型下忽略
        double k3{0.0};
        double k4{0.0};

        /// 鱼眼类模型的虚拟针孔焦距缩放；针孔模型下恒按 1.0 处理
        double pinholeScale{1.0};

        int imageWidth{640};
        int imageHeight{480};

        [[nodiscard]] bool isMei() const noexcept { return model == CameraModel::MEI; }

        [[nodiscard]] bool isEquidistant() const noexcept { return model == CameraModel::EQUIDISTANT; }

        /**
         * @brief 是否为超出针孔视场的鱼眼类模型
         *
         * MEI 与 equidistant 都以「入射角」而非「斜率」描述视场，能表达
         * 超过 90° 半视场；因此两者都需要叠一层虚拟针孔才能被只认
         * @c Cal3_S2 的后端消费。
         */
        [[nodiscard]] bool isFisheye() const noexcept { return isMei() || isEquidistant(); }

        /// 等效虚拟针孔缩放：针孔模型为 1，鱼眼类模型为 pinholeScale
        [[nodiscard]] double virtualPinholeScale() const noexcept { return isFisheye() ? pinholeScale : 1.0; }

        [[nodiscard]] double pinholeFx() const noexcept { return fx * virtualPinholeScale(); }
        [[nodiscard]] double pinholeFy() const noexcept { return fy * virtualPinholeScale(); }
        [[nodiscard]] double pinholeCx() const noexcept { return cx; }
        [[nodiscard]] double pinholeCy() const noexcept { return cy; }

        /**
         * @brief 几何有效性检查
         *
         * 校验「必须为正」的量：焦距、画幅、以及鱼眼类模型的虚拟针孔缩放。
         * cx/cy 允许落在画幅之外（弱标定与裁剪后的序列都可能如此），
         * 畸变系数可以是任意实数，因此不在这里判。
         *
         * @c xi 单独要求非负有限：MEI 前向公式 @c denom = xi*|P| + z 的几何意义是
         * 「镜面到光心的距离（以焦距归一化）」，负值会把相机前方的点整体推到
         * @c denom <= 0 的半空间（Unified 模型的标准定义域是 xi ∈ [0,1]，但
         * 真实鱼眼标定常给出略大于 1 的值，因此这里只拒绝负值与非有限值）。
         */
        [[nodiscard]] bool isValid() const noexcept
        {
            if (!(fx > 0.0) || !(fy > 0.0) || imageWidth <= 0 || imageHeight <= 0)
            {
                return false;
            }
            if (isFisheye() && !(pinholeScale > 0.0))
            {
                return false;
            }
            if (isMei() && (!std::isfinite(xi) || xi < 0.0))
            {
                return false;
            }
            return true;
        }

        /**
         * @brief 把与模型相悖的参数归一化，使调用方无需按模型分支
         *
         * 非 MEI 模型下 @c xi 必须为 0，否则 MEI 公式会把边缘像素当作鱼眼反解。
         *
         * @c k1 / @c k2 / @c p1 / @c p2 / @c k3 / @c k4 **不在这里清零**：它们只在
         * 具体鱼眼模型里参与几何，切回原模型时仍需保留整份标定。
         * 这并不意味着针孔模型会应用它们——@c PinholeCameraModel **要求输入
         * 图像已预矫正**，见该类文档。
         *
         * @return true 表示确实改动了取值（调用方可据此提示使用者）
         */
        [[nodiscard]] bool normalizeForModel() noexcept
        {
            if (isMei() || xi == 0.0)
            {
                return false;
            }
            xi = 0.0;
            return true;
        }
    };

    /// 模型名（配置文件与诊断日志共用）
    [[nodiscard]] constexpr std::string_view cameraModelName(CameraModel model) noexcept
    {
        switch (model)
        {
        case CameraModel::MEI:
            return "mei";
        case CameraModel::EQUIDISTANT:
            return "equidistant";
        case CameraModel::PINHOLE:
        default:
            return "pinhole";
        }
    }

    /// 由配置文本解析模型名；大小写不敏感，未知取值返回 @c std::nullopt
    [[nodiscard]] constexpr std::optional<CameraModel> parseCameraModel(std::string_view text) noexcept
    {
        auto equalsIgnoreCase = [](std::string_view lhs, std::string_view rhs) constexpr
        {
            if (lhs.size() != rhs.size())
            {
                return false;
            }
            for (std::size_t i = 0; i < lhs.size(); ++i)
            {
                const char c = lhs[i];
                const char lower = (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
                if (lower != rhs[i])
                {
                    return false;
                }
            }
            return true;
        };
        if (equalsIgnoreCase(text, "pinhole"))
        {
            return CameraModel::PINHOLE;
        }
        if (equalsIgnoreCase(text, "mei"))
        {
            return CameraModel::MEI;
        }
        if (equalsIgnoreCase(text, "equidistant"))
        {
            return CameraModel::EQUIDISTANT;
        }
        return std::nullopt;
    }

} // namespace myslam::camera
