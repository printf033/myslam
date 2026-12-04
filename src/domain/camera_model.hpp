#pragma once

/**
 * @file camera_model.hpp
 * @brief 相机投影模型端口：像素 ↔ 相机系射线的唯一权威实现。
 *
 * @par 为什么合并成一个对象
 *
 * 重构前同一套相机数学散在三处：@c camera_model.hpp 负责焦距缩放，
 * @c mei_tracker.hpp 负责 MEI 反投影，@c projection_model.hpp 负责 gtsam
 * 标定。三者各自假设「后端是针孔」，任何一处改动都要在三处同步。
 *
 * 现在：模型自己回答投影与反投影，前端用源模型把原始像素变成射线、再用
 * 目标模型把射线变成观测像素；后端只拿到像素与它信任的模型。谁也不再
 * 假设视场缩放常数。
 *
 * @par 与 gtsam 的关系
 *
 * 本层完全不认识 gtsam。适配器通过能力接口 @c IPinholeCalibration 向模型
 * 索取针孔参数（再由适配器自己构造 @c Cal3_S2）；不提供该能力的模型
 * （例如真实 MEI）会在装配期被明确拒绝，而不是在运行期产生错误的雅可比。
 */

#include "domain/camera_intrinsics.hpp"
#include "domain/types.hpp"
#include <cmath>
#include <memory>
#include <numbers>
#include <optional>
#include <string_view>

namespace myslam::domain
{

    /**
     * @brief 相机投影模型
     *
     * 所有坐标都在相机坐标系内，与机身/世界系无关：外参由调用方先用
     * @c Pose::transformTo 处理，模型不持有任何位姿。
     */
    class ICameraModel
    {
    public:
        virtual ~ICameraModel() = default;

        /// 模型名（诊断日志与配置回显用）
        [[nodiscard]] virtual std::string_view name() const noexcept = 0;

        /**
         * @brief 相机系点 -> 像素
         *
         * @return 像素坐标；点在相机后方或投影不可逆时返回 @c std::nullopt。
         *         用 @c std::optional 而不是抛异常：门控逻辑本来就要把
         *         「点跑到相机后面」当成常态分支处理。
         */
        [[nodiscard]] virtual std::optional<Vec2> project(const Vec3 &pointCamera) const = 0;

        /// 像素 -> 相机系归一化射线（方向向量，长度不保证为 1）
        [[nodiscard]] virtual std::optional<Vec3> unproject(const Vec2 &uv) const = 0;

        /// 等效焦距（像素/弧度）：用于把像素阈值换算成角度阈值
        [[nodiscard]] virtual double focalLengthPx() const noexcept = 0;

        [[nodiscard]] virtual Vec2 principalPoint() const noexcept = 0;
        [[nodiscard]] virtual int imageWidth() const noexcept = 0;
        [[nodiscard]] virtual int imageHeight() const noexcept = 0;
    };

    /**
     * @brief 可选能力：向需要针孔标定的适配器（gtsam @c Cal3_S2）暴露参数
     *
     * 能力查询而不是具体类型：适配器 @c dynamic_cast 到本接口即可，不必认识
     * @c PinholeCameraModel 这个具体类。真实 MEI 模型不实现它，于是「把 MEI
     * 直接喂给只认针孔的优化器」会在装配期被明确拒绝。
     */
    class IPinholeCalibration
    {
    public:
        virtual ~IPinholeCalibration() = default;

        [[nodiscard]] virtual double fx() const noexcept = 0;
        [[nodiscard]] virtual double fy() const noexcept = 0;
        [[nodiscard]] virtual Vec2 principalPoint() const noexcept = 0;
    };

    /**
     * @brief 针孔模型（也用于 MEI 去畸变后的等效虚拟针孔）
     *
     * @warning **本模型不实现 radtan 畸变，要求输入图像已预矫正。**
     * @c CameraIntrinsics 里的 @c k1 / @c k2 / @c p1 / @c p2 在这里**不参与
     * 任何几何计算**，@c project 与 @c unproject 都是纯针孔映射。
     *
     * 带畸变的针孔相机必须先矫正（例如 TUM 路径的 @c initUndistortRectifyMap
     * + @c remap），再交给本模型；否则图像边缘的重投影误差可达几十像素，
     * 而且不会报任何错——前端会把畸变的像素当成理想针孔像素使用。
     *
     * 需要直接消费未矫正图像并自己处理畸变时，用 @c MeiCameraModel。
     */
    class PinholeCameraModel final : public ICameraModel, public IPinholeCalibration
    {
    public:
        explicit PinholeCameraModel(const camera::CameraIntrinsics &intrinsics)
            : fx_(intrinsics.pinholeFx()),
              fy_(intrinsics.pinholeFy()),
              cx_(intrinsics.pinholeCx()),
              cy_(intrinsics.pinholeCy()),
              width_(intrinsics.imageWidth),
              height_(intrinsics.imageHeight),
              virtual_(intrinsics.isFisheye())
        {
        }

        [[nodiscard]] std::string_view name() const noexcept override
        {
            return virtual_ ? "pinhole(virtual, de-warped)" : "pinhole";
        }

        [[nodiscard]] std::optional<Vec2> project(const Vec3 &pointCamera) const override
        {
            const double z = pointCamera.z();
            if (!(z > 1e-9) || !pointCamera.allFinite())
            {
                return std::nullopt;
            }
            const Vec2 uv(fx_ * pointCamera.x() / z + cx_, fy_ * pointCamera.y() / z + cy_);
            if (!uv.allFinite())
            {
                return std::nullopt;
            }
            return uv;
        }

        [[nodiscard]] std::optional<Vec3> unproject(const Vec2 &uv) const override
        {
            // 与 MeiCameraModel 对称：契约说「投影不可逆时返回 nullopt」，
            // 而 fx/fy 为 0 或像素含 NaN 时这里会产出 inf/NaN，且 has_value()
            // 仍为真——调用方（如前端的 mapPixel）只判 !ray，毒值会继续传播。
            if (!uv.allFinite() || !(fx_ > 0.0) || !(fy_ > 0.0))
            {
                return std::nullopt;
            }
            const Vec3 ray((uv.x() - cx_) / fx_, (uv.y() - cy_) / fy_, 1.0);
            if (!ray.allFinite())
            {
                return std::nullopt;
            }
            return ray;
        }

        [[nodiscard]] double focalLengthPx() const noexcept override { return 0.5 * (fx_ + fy_); }
        [[nodiscard]] Vec2 principalPoint() const noexcept override { return Vec2(cx_, cy_); }
        [[nodiscard]] int imageWidth() const noexcept override { return width_; }
        [[nodiscard]] int imageHeight() const noexcept override { return height_; }

        [[nodiscard]] double fx() const noexcept override { return fx_; }
        [[nodiscard]] double fy() const noexcept override { return fy_; }

    private:
        double fx_;
        double fy_;
        double cx_;
        double cy_;
        int width_;
        int height_;
        bool virtual_;
    };

    /**
     * @brief MEI（Mei & Rives）全向模型，含径向/切向畸变
     *
     * 正向：射线 -> 球面归一化 -> radtan 畸变 -> 像素。
     * 反向：像素 -> 迭代去畸变 -> 球面归一化 -> 射线。
     *
     * 供直接支持全向重投影的后端使用。只接受针孔标定的适配器（例如 gtsam
     * 的 @c Cal3_S2 因子）不会接受本模型，装配期即可发现。
     */
    class MeiCameraModel final : public ICameraModel
    {
    public:
        explicit MeiCameraModel(const camera::CameraIntrinsics &intrinsics)
            : fx_(intrinsics.fx),
              fy_(intrinsics.fy),
              cx_(intrinsics.cx),
              cy_(intrinsics.cy),
              xi_(intrinsics.xi),
              k1_(intrinsics.k1),
              k2_(intrinsics.k2),
              p1_(intrinsics.p1),
              p2_(intrinsics.p2),
              width_(intrinsics.imageWidth),
              height_(intrinsics.imageHeight)
        {
        }

        [[nodiscard]] std::string_view name() const noexcept override { return "mei"; }

        [[nodiscard]] std::optional<Vec2> project(const Vec3 &pointCamera) const override
        {
            // 无穷远输入会让 norm 与 denom 同时变成 inf，x/denom 给 0，
            // 于是返回 (cx, cy) 一个「合法」像素——把「点不可投影」的信息
            // 完全抹掉。退化三角化的深度很容易到 inf，必须在这里拦住。
            if (!pointCamera.allFinite())
            {
                return std::nullopt;
            }
            const double norm = pointCamera.norm();
            if (!(norm > 1e-9))
            {
                return std::nullopt;
            }
            // 球面投影：denom = xi * |P| + z。denom <= 0 表示射线超出视场。
            const double denom = xi_ * norm + pointCamera.z();
            if (!(denom > 1e-9))
            {
                return std::nullopt;
            }
            double mx = pointCamera.x() / denom;
            double my = pointCamera.y() / denom;

            const double r2 = mx * mx + my * my;
            const double radial = 1.0 + k1_ * r2 + k2_ * r2 * r2;
            const double dx = 2.0 * p1_ * mx * my + p2_ * (r2 + 2.0 * mx * mx);
            const double dy = p1_ * (r2 + 2.0 * my * my) + 2.0 * p2_ * mx * my;
            mx = mx * radial + dx;
            my = my * radial + dy;

            const Vec2 uv(fx_ * mx + cx_, fy_ * my + cy_);
            if (!std::isfinite(uv.x()) || !std::isfinite(uv.y()))
            {
                return std::nullopt;
            }
            return uv;
        }

        [[nodiscard]] std::optional<Vec3> unproject(const Vec2 &uv) const override
        {
            const double xd = (uv.x() - cx_) / fx_;
            const double yd = (uv.y() - cy_) / fy_;
            if (!std::isfinite(xd) || !std::isfinite(yd))
            {
                return std::nullopt;
            }

            double x = xd;
            double y = yd;
            // 迭代是否收敛必须显式记录：契约说「投影不可逆时返回 nullopt」，
            // 而 10 次迭代用尽或雅可比奇异都不是「解出来了」。旧实现 break 之后
            // 照样按当前 (x, y) 提升到球面，返回一个 has_value() 为真、却不是解的
            // 射线——调用方只判 has_value()，毒值会一路传播。
            bool converged = false;
            for (int iteration = 0; iteration < 20; ++iteration)
            {
                const double r2 = x * x + y * y;
                const double radial = 1.0 + k1_ * r2 + k2_ * r2 * r2;
                const double dx = 2.0 * p1_ * x * y + p2_ * (r2 + 2.0 * x * x);
                const double dy = p1_ * (r2 + 2.0 * y * y) + 2.0 * p2_ * x * y;
                const double ex = x * radial + dx - xd;
                const double ey = y * radial + dy - yd;

                // 2x2 雅可比（radtan 导数）
                const double j00 = radial + 2.0 * k1_ * x * x + 4.0 * k2_ * r2 * x * x + 2.0 * p1_ * y + 6.0 * p2_ * x;
                const double j01 = 2.0 * k1_ * x * y + 4.0 * k2_ * r2 * x * y + 2.0 * p1_ * x + 2.0 * p2_ * y;
                const double j10 = j01;
                const double j11 = radial + 2.0 * k1_ * y * y + 4.0 * k2_ * r2 * y * y + 6.0 * p1_ * y + 2.0 * p2_ * x;

                const double det = j00 * j11 - j01 * j10;
                if (std::abs(det) < 1e-12)
                {
                    return std::nullopt;
                }
                x -= (j11 * ex - j01 * ey) / det;
                y -= (-j10 * ex + j00 * ey) / det;
                if (!std::isfinite(x) || !std::isfinite(y))
                {
                    return std::nullopt;
                }
                if (std::abs(ex) + std::abs(ey) < 1e-12)
                {
                    converged = true;
                    break;
                }
            }
            if (!converged)
            {
                return std::nullopt;
            }

            const double r2 = x * x + y * y;
            // ξ > 1 时 1 + (1-ξ²)r² 的实数域是 r ≤ 1/√(ξ²-1)；超出即「像元在模型
            // 定义域之外」。把它钳成 0 会得到一条 z < 0 的假射线，必须拒绝。
            const double radicand = 1.0 + (1.0 - xi_ * xi_) * r2;
            if (!(radicand > 0.0))
            {
                return std::nullopt;
            }
            const double d = std::sqrt(radicand);
            const double scale = (xi_ + d) / (1.0 + r2);
            const Vec3 ray(scale * x, scale * y, scale - xi_);
            if (!ray.allFinite())
            {
                return std::nullopt;
            }
            return ray;
        }

        /**
         * @brief 等效焦距（像素/弧度）
         *
         * 统一（MEI）模型的近轴映射是 @c m(θ) = sinθ/(ξ + cosθ)，因此
         * @c dm/dθ|₀ = 1/(1+ξ)：像素/弧度是 @c f/(1+ξ)，不是 @c f。
         * 直接返回 @c f 会把 MEI 当成 ξ=0 的针孔，ξ=1.58 时换算偏大 2.58 倍，
         * 所有「像素阈值 → 角度阈值」的调用方都随之失效。
         */
        [[nodiscard]] double focalLengthPx() const noexcept override { return 0.5 * (fx_ + fy_) / (1.0 + xi_); }
        [[nodiscard]] Vec2 principalPoint() const noexcept override { return Vec2(cx_, cy_); }
        [[nodiscard]] int imageWidth() const noexcept override { return width_; }
        [[nodiscard]] int imageHeight() const noexcept override { return height_; }

    private:
        double fx_;
        double fy_;
        double cx_;
        double cy_;
        double xi_;
        double k1_;
        double k2_;
        double p1_;
        double p2_;
        int width_;
        int height_;
    };

    /**
     * @brief Kannala-Brandt 等距投影模型（常见鱼眼标定格式）
     *
     * TUM VI、EuRoC 自带的 camchain.yaml 以及 OpenCV 的 @c cv::fisheye 都用它。
     * 与 MEI 同属「以入射角描述视场」的鱼眼类模型，参数族不同：
     *
     * @code
     * theta   = atan2(sqrt(x^2 + y^2), z)          // 入射角，可超过 90°
     * theta_d = theta * (1 + k1*theta^2 + k2*theta^4 + k3*theta^6 + k4*theta^8)
     * u = fx * theta_d * x/r + cx,  v = fy * theta_d * y/r + cy
     * @endcode
     *
     * @par 与针孔的区别
     *
     * 针孔把像素半径映射到 @c tan(theta)，theta -> 90° 时发散，物理上做不到大视场；
     * 本模型映射到 @c theta（近似线性，”等距“即此意），可以描述远超 180° 的相机。
     * **不能把 k1..k4 填进针孔的 radtan 槽位**：两者数值相同但语义不同，
     * 混用会让边缘像素静默偏几十度。
     *
     * @warning 本类**不**实现 @c IPinholeCalibration。只认针孔重投影的后端
     * （gtsam @c Cal3_S2）必须改用 @c makeVirtualPinholeModel 叠一层虚拟针孔，
     * 否则会在装配期被拒绝。
     */
    class EquidistantCameraModel final : public ICameraModel
    {
    public:
        explicit EquidistantCameraModel(const camera::CameraIntrinsics &intrinsics)
            : fx_(intrinsics.fx),
              fy_(intrinsics.fy),
              cx_(intrinsics.cx),
              cy_(intrinsics.cy),
              k1_(intrinsics.k1),
              k2_(intrinsics.k2),
              k3_(intrinsics.k3),
              k4_(intrinsics.k4),
              width_(intrinsics.imageWidth),
              height_(intrinsics.imageHeight)
        {
        }

        [[nodiscard]] std::string_view name() const noexcept override { return "equidistant"; }

        [[nodiscard]] std::optional<Vec2> project(const Vec3 &pointCamera) const override
        {
            if (!pointCamera.allFinite())
            {
                return std::nullopt;
            }
            const double rxy = std::hypot(pointCamera.x(), pointCamera.y());
            // 单位向量的 atan2(rxy, z) 就是入射角；用 atan2 而不是 atan(r/z)，
            // 后者在 z -> 0（90° 入射）时丢精度、在 z < 0 时给出错误的半平面。
            const double theta = std::atan2(rxy, pointCamera.z());
            // 光轴正后方（rxy≈0 且 z<0）时 atan2 给出 π、方向本身不可定义；
            // 若不拦住，下面的 scale 会取 0 把它投到主点，产出一个「合法」
            // 却完全错误的像素。
            if (rxy <= 1e-12 && pointCamera.z() <= 0.0)
            {
                return std::nullopt;
            }
            if (!(theta >= 0.0) || !std::isfinite(theta))
            {
                return std::nullopt;
            }
            const double theta2 = theta * theta;
            const double thetaD = theta * (1.0 + k1_ * theta2 + k2_ * theta2 * theta2 + k3_ * theta2 * theta2 * theta2 +
                                           k4_ * theta2 * theta2 * theta2 * theta2);
            if (!std::isfinite(thetaD))
            {
                return std::nullopt;
            }
            // 光轴上 rxy = 0，方向不可定义；极限是主点
            const double scale = rxy > 1e-12 ? thetaD / rxy : 0.0;
            const Vec2 uv(fx_ * scale * pointCamera.x() + cx_, fy_ * scale * pointCamera.y() + cy_);
            if (!std::isfinite(uv.x()) || !std::isfinite(uv.y()))
            {
                return std::nullopt;
            }
            return uv;
        }

        [[nodiscard]] std::optional<Vec3> unproject(const Vec2 &uv) const override
        {
            const double mx = (uv.x() - cx_) / fx_;
            const double my = (uv.y() - cy_) / fy_;
            if (!std::isfinite(mx) || !std::isfinite(my))
            {
                return std::nullopt;
            }
            const double rd = std::hypot(mx, my);
            if (rd < 1e-12)
            {
                return Vec3(0.0, 0.0, 1.0);
            }

            // theta_d(theta) 在 theta ∈ [0, pi) 上对合理系数单调递增，用二分反解。
            // Newton 对 k4 外推段可能振荡，二分只要求单调性，代价是多几次求值。
            if (rd > thetaD(std::numbers::pi) || !std::isfinite(rd))
            {
                return std::nullopt;
            }
            double lo = 0.0;
            double hi = std::numbers::pi;
            for (int i = 0; i < 60; ++i)
            {
                const double mid = 0.5 * (lo + hi);
                if (thetaD(mid) < rd)
                {
                    lo = mid;
                }
                else
                {
                    hi = mid;
                }
            }
            const double theta = 0.5 * (lo + hi);
            const double s = std::sin(theta);
            const double c = std::cos(theta);
            // 像素面内方向归一化后抬到单位球面
            const Vec3 ray(s * mx / rd, s * my / rd, c);
            if (!ray.allFinite())
            {
                return std::nullopt;
            }
            return ray;
        }

        [[nodiscard]] double focalLengthPx() const noexcept override { return 0.5 * (fx_ + fy_); }
        [[nodiscard]] Vec2 principalPoint() const noexcept override { return Vec2(cx_, cy_); }
        [[nodiscard]] int imageWidth() const noexcept override { return width_; }
        [[nodiscard]] int imageHeight() const noexcept override { return height_; }

    private:
        /// theta_d(theta)：等距投影的像素半径（单位：归一化像素 = r/f）
        [[nodiscard]] double thetaD(double theta) const noexcept
        {
            const double t2 = theta * theta;
            return theta * (1.0 + k1_ * t2 + k2_ * t2 * t2 + k3_ * t2 * t2 * t2 + k4_ * t2 * t2 * t2 * t2);
        }

        double fx_;
        double fy_;
        double cx_;
        double cy_;
        double k1_;
        double k2_;
        double k3_;
        double k4_;
        int width_;
        int height_;
    };

    /**
     * @brief 由内参构造与相机种类一致的模型
     *
     * 这是领域层唯一按相机种类分支的地方。前端与后端都只拿接口。
     */
    [[nodiscard]] inline std::shared_ptr<const ICameraModel> makeCameraModel(const camera::CameraIntrinsics &intrinsics)
    {
        switch (intrinsics.model)
        {
        case camera::CameraModel::MEI:
            return std::make_shared<MeiCameraModel>(intrinsics);
        case camera::CameraModel::EQUIDISTANT:
            return std::make_shared<EquidistantCameraModel>(intrinsics);
        case camera::CameraModel::PINHOLE:
        default:
            return std::make_shared<PinholeCameraModel>(intrinsics);
        }
    }

    /**
     * @brief 构造 MEI 去畸变后的等效虚拟针孔模型
     *
     * 供只接受针孔重投影的后端使用；也用于前端把观测落到虚拟针孔像素。
     * 对针孔内参它直接返回普通针孔模型。
     */
    [[nodiscard]] inline std::shared_ptr<const ICameraModel>
    makeVirtualPinholeModel(const camera::CameraIntrinsics &intrinsics)
    {
        return std::make_shared<PinholeCameraModel>(intrinsics);
    }

} // namespace myslam::domain
