#pragma once

/**
 * @file simulator_options.hpp
 * @brief 仿真器（@c VioSimulator）独享的参数集。
 *
 * 只保留仿真真正读取的字段：相机内外参、三项噪声、采样率与重力。配置
 * 镜像到本结构的映射放在这里，而不是流水线装配层——后者不该依赖传感器层。
 */

#include "domain/camera_intrinsics.hpp"
#include "domain/config.hpp"
#include "domain/types.hpp"

namespace myslam::vio
{

    /**
     * @brief 仿真器参数：几何、噪声与采样率
     */
    struct SimulatorOptions
    {
        camera::CameraIntrinsics intrinsics{};
        domain::Pose bodyPSensor = domain::defaultBodyPSensor();
        double accelNoiseSigma{0.0057};
        double gyroNoiseSigma{3.6e-4};
        double pixelNoiseSigma{1.0};
        double imuRateHz{200.0};
        double gravityMagnitude{9.81};
        /// 仿真器注入的真实（非估计的）IMU 零偏。默认值与历史行为一致；
        /// 置为非零可以让回归测试断言估计器解出的零偏方向与大小。
        domain::Vec3 accelBias{0.04, -0.03, 0.02};
        domain::Vec3 gyroBias{0.003, -0.002, 0.001};
    };

    /// 配置镜像 -> 仿真器参数
    [[nodiscard]] inline SimulatorOptions makeSimulatorOptions(const domain::PipelineConfig &config)
    {
        SimulatorOptions options;
        options.intrinsics = config.camera.intrinsics;
        options.bodyPSensor = config.camera.bodyPSensor;
        options.accelNoiseSigma = config.imu.accelNoiseSigma;
        options.gyroNoiseSigma = config.imu.gyroNoiseSigma;
        options.pixelNoiseSigma = config.vision.pixelNoiseSigma;
        options.imuRateHz = config.imu.rateHz;
        options.gravityMagnitude = config.imu.gravityMagnitude;
        return options;
    }

} // namespace myslam::vio
