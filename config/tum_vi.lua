-- myslam 运行期配置：TUM VI Benchmark（cam0 + IMU0）数据源专用
--
-- 由 myslam::config::load("config/tum_vi.lua", cfg) 载入：
--   * vio 节 -> 相机内参、外参、IMU 噪声与算法参数
--   * system 节 -> myslam::vio::SystemConfig
--   * dataset 节 -> 序列位置、回放专用内参/外参与回放选项
--   * logger / fileManager 两节 -> 交给子库 mylog 应用
--
-- 本文件对应 data/tumvi/dataset-room1_512_16，原始标定取自该序列自带的
-- dso/camchain.yaml（cam0 的 T_cam_imu、intrinsics、distortion_coeffs）与
-- dso/imu_config.yaml（Allan 实测 + Kalibr 惯例的“膨胀”噪声）。C++ 源码中
-- 不保留任何该数据集的默认值。
--
-- ============================================================================
-- 为什么选 TUM VI
-- ============================================================================
-- TUM VI 每条约 200 Hz 的真实 6 轴 IMU：本序列实测 28122 条 / 141.0 s =
-- 199.4 Hz，角速度是**测量值**而非从真值姿态差分合成。因此由此算出的
-- ATE / RPE 可以当作标准 VIO 的精度数字。
--
-- 动捕真值在序列首尾以 ~117 Hz 提供，中段由视觉惯性桥接，因此中段误差里
-- 含有数据提供方自己的滑窗估计成分，读 ATE 时要把这段口径记住。
--
-- ============================================================================
-- 两处与常规针孔不同的处理
-- ============================================================================
-- 1. 相机模型。TUM VI cam0 是 **equidistant（Kannala-Brandt）** 鱼眼，由
--    domain::EquidistantCameraModel 直接消费原始像素，不做预矫正。
--    theta_d = theta * (1 + k1*theta^2 + k2*theta^4 + k3*theta^6 + k4*theta^8)。
--    不要把这些系数塞进 radtan 的 k1/k2 槽位：两个参数族不同，不能互相换算，
--    那样会让去畸变管线按错误的几何重映射，误差静默变大。
--
-- 2. 图像是 512x512 **16 位灰度** PNG，不是 8 位 RGB。OpenCV 按
--    IMREAD_GRAYSCALE 线性缩放到 8 位。
--
-- 安全说明：脚本在未注册标准库的裸 lua_State 中执行，io / os / package /
-- debug 均不可用，配置脚本无法读写文件或启动进程。字段类型不符会被忽略，
-- 数值越界会被钳位，拼错的字段名会在 stderr 上点名。
--
-- 全部字段都可省略：省略即沿用代码内置默认值，因此本文件同时充当默认值清单。

-- =============================================================================
-- 视觉惯性参数
-- =============================================================================
vio = {
    -- 估计器（后端）注册名：选哪个实现由这里决定，流水线一行不改。
    --   gtsam_fixed_lag  紧耦合固定滞后平滑（参考实现，只接受针孔重投影）
    --   imu_only         纯 IMU 航位推算（可替换性验证与 A/B 基线）
    -- 未知名字在装配期报错，不会静默回退到默认实现。
    estimator = "gtsam_fixed_lag",

    -- 相机模型：pinhole（针孔）、mei（统一全向）或 equidistant（Kannala-Brandt 鱼眼）。
    -- gtsam_fixed_lag 折算为虚拟针孔：鱼眼类模型（mei / equidistant）叠一层
    -- 缩放针孔，供只接受 Cal3_S2 的后端。
    model = "equidistant",

    -- 相机内参（TUM VI cam0 官方标定，dso/camchain.yaml，512x512）
    fx = 190.97847715128717,
    fy = 190.9733070521226,
    cx = 254.93170605935475,
    cy = 256.8974428996504,
    imageWidth = 512,
    imageHeight = 512,

    -- 畸变：TUM VI cam0 的 equidistant 系数（dso/camchain.yaml）。
    -- 映射关系 theta_d = theta*(1 + k1*theta^2 + k2*theta^4 + k3*theta^6 + k4*theta^8)，
    -- 其中 theta 是入射角。本序列 f=190.98、cx≈254.93，图像角点处
    -- r/f ≈ 1.90 > pi/2，确证超过 180° 视场，针孔模型表达不了。
    xi = 0.0, -- MEI 专有；equidistant 下不参与几何
    k1 = 0.0034823894022493434,
    k2 = 0.0007150348452162257,
    k3 = -0.0020532361418706202,
    k4 = 0.00020293673591811182,
    p1 = 0.0, -- MEI 专有切向畸变；equidistant 下不参与几何
    p2 = 0.0,
    -- 虚拟针孔焦距缩放（鱼眼类模型专用）：虚拟焦距 = fx * scale。
    -- 取值由“想覆盖多大入射角”决定：tan(theta_max) = min(cx,cy)/(fx*scale)。
    --   scale = 1.0 -> theta_max ≈ 53°（不缩放，无重采样，但只用到中心区）
    --   scale = 0.5 -> theta_max ≈ 69.5°（本值，覆盖大部分有效视场）
    --   scale = 0.3 -> theta_max ≈ 77°
    -- 越小覆盖越宽，但虚拟像素密度降得越低；前端会丢弃落在虚拟画幅外的射线。
    pinholeScale = 0.5,

    -- 相机相对 IMU 的外参 tBc（Camera in Body frame）
    -- 取自 dso/camchain.yaml 的 cam0.T_cam_imu（4x4），旋转已转四元数，
    -- 回转校验误差 7.7e-16。body 系即 IMU 系。
    extrinsic = {
        quaternion = { w = -0.007688510750625, x = -0.013355443369657, y = -0.694796521648944, z = 0.719041245297768 },
        translation = { x = 0.047279882249144, y = -0.047443232143367, z = -0.068199960506630 },
    },

    -- IMU 噪声特性（连续时间噪声密度，200 Hz 下样本标准差 = sigma / sqrt(dt)）
    -- 取自 dso/imu_config.yaml 的“膨胀”值（白噪声 x2、零偏随机游走 x10），
    -- 原作者说明这是配合 Kalibr 相机-IMU 标定能用的保守上界。Allan 原始值
    -- 更低：accel 0.0014 / 8.6e-5，gyro 8.0e-5 / 2.2e-6。
    accelNoiseSigma = 0.0028, -- 加速度计白噪声 (m/s^2 / sqrt(Hz))
    gyroNoiseSigma = 0.00016, -- 陀螺仪白噪声 (rad/s / sqrt(Hz))
    accelBiasRw = 0.00086,    -- 加速度计零偏随机游走 (m/s^3 / sqrt(Hz))
    gyroBiasRw = 0.000022,    -- 陀螺仪零偏随机游走 (rad/s^2 / sqrt(Hz))
    integrationNoise = 1e-8,  -- 数值积分不确定度
    imuRateHz = 200.0,        -- IMU 采样率 (Hz)，本序列实测 199.4 Hz

    -- 重力常数
    gravityMagnitude = 9.81, -- 重力加速度模长 (m/s^2)

    -- 相机-IMU 时间偏移 (s)：正值表示相机时间戳比 IMU 晚。TUM VI 是硬件同步，
    -- 官方已对齐，故为 0。由回放的时间同步器统一扣除；目前不做在线估计。
    timeOffsetSeconds = 0.0,

    -- 曝光时长 (s)：图像内容对应曝光中点（触发时刻 + exposure/2）。
    -- TUM VI 提供光度标定（含曝光时间），但本序列包里未随附，保持 0 即不修正。
    exposureSeconds = 0.0,

    -- 初始化阶段是否做静止检测与重力粗对齐。设为 false 即消融实验：不估初始
    -- 姿态与零偏（初始姿态取单位阵、零偏置零），世界系 z 轴不再与真实重力对
    -- 齐，轨迹会整体倾斜，用于量化“对齐这一步”的贡献。与 --gravity-alignment off 等价。
    gravityAlignment = true,

    -- 消融用：人为把初始姿态弄歪，测量后端能不能拉回来（需 gravityAlignment = false）。
    -- 倾斜量绕世界系水平轴旋转，方位角决定轴的方向（0 = 绕 +X，即抬头/低头；
    -- 90 = 绕 +Y，即左右侧倾）。与 --initial-tilt / --initial-tilt-azimuth 等价。
    -- 注意：开启重力对齐时本项被忽略，因为对齐会估出真实姿态并覆盖它。
    initialTiltDeg = 0.0,
    initialTiltAzimuthDeg = 0.0,

    -- 视觉观测噪声与鲁棒核
    pixelNoiseSigma = 1.0,             -- 特征点重投影高斯噪声 (像素)
    -- Huber 阈值作用在**白化残差的模**上，像素因子是 2 维：
    -- 2 维 95% 分位 = sqrt(chi2_2(0.95)) = 2.448。
    -- （1.345 是 1 维的 95% 常数，用到 2 维上只覆盖 59.5%，会过度降权。）
    huberLossDelta = 2.448,            -- Huber 损失阈值（2 维白化残差模）
    maxReprojectionError = 8.0,        -- 优化后外点软门限 (像素)
    maxReprojectionErrorHard = 15.0,   -- 优化后外点硬门限 (像素)，应不严于软门限
    maxReprojectionErrorPreopt = 50.0, -- 预优化预门控宽门限 (像素)，应最宽松
    outlierStreakThreshold = 3,        -- 软门限连续超限多少帧后标记为外点
    postOptOutlierMarking = true,      -- 诊断开关：优化后是否永久标记外点
    preoptTemporaryRejection = true,   -- 诊断开关：预优化是否临时拒绝超限观测

    -- 外点标记审计：把每次标记的决策现场写到 CSV，离线用 mocap 真值复核。
    -- 空字符串 = 关闭。估计器只负责记录，判定正确性由离线脚本负责。
    outlierAuditPath = "",
    -- 审计对照组：每帧额外记录多少个「被接受」的观测。0 = 关闭。
    -- 没有对照组就无法区分「门控有效」与「审计工具坏了」。
    outlierAuditAcceptedPerFrame = 0,
    -- 外点标记可撤销：被标记路标连续 N 帧残差回落到撤销门限内即恢复优化
    outlierRevivalStreakThreshold = 6,
    outlierRevivalRatio = 0.5,         -- 撤销门限 = ratio × maxReprojectionError

    -- 关键帧选取策略
    minParallaxPx = 20.0,              -- 触发关键帧的平均视差阈值 (像素)
    minTrackingRatio = 0.65,           -- 触发关键帧的特征留存率下限，取值 [0, 1]
    minKeyframeInterval = 0.15,        -- 两次关键帧的最小时间间隔 (s)
    maxKeyframeInterval = 0.45,        -- 强制插入关键帧的最大时间间隔 (s)
    minTriangulationParallaxPx = 3.0,  -- 三角化所需最小视差 (像素)
    landmarkGateWarmupObs = 4,         -- 新路标门控保护期（观测次数）
    -- 有效路标的相机系深度区间 (m)。TUM VI room1 是室内房间，深度上限收到 20 m。
    minLandmarkDepth = 0.3,            -- 深度下限，低于此值（含相机后方）视为几何无效
    maxLandmarkDepth = 20.0,           -- 深度上限
    minVisualFactorsForHealth = 5,     -- 视觉因子低于此值视为视觉失去约束能力
    zuptWindowSeconds = 0.5,           -- 零速更新的静止检测窗口 (s)
    zuptVelocitySigma = 0.02,          -- 零速更新的速度先验标准差 (m/s)
    extraSmootherIterations = 1,       -- 每个关键帧的额外平滑迭代次数

    -- 滑动窗口
    maxSlidingWindowSize = 8, -- 滑动窗口内最大关键帧数
    slidingWindowLag = 1.6,   -- 固定滞后平滑窗口时长 (s)

    -- 初始化判据：原为硬编码（40 样本 / 2 秒窗口），现可做消融
    initializerMinSamples = 40,     -- 判定所需最少 IMU 样本数
    initializerWindowSeconds = 2.0, -- 静止采样窗口时长 (s)，超出丢弃最旧样本
    minInitObservations = 15,       -- 首关键帧退化门控：有效观测数下限
    minInitSpreadDeg = 3.0,         -- 首关键帧退化门控：射线最大夹角下限 (deg)

    -- 健康监控阈值：原为硬编码，现可随平台/噪声量级调整
    healthMaxAccelBiasNorm = 1.0,      -- 加速度计零偏模长上限 (m/s^2)
    healthMaxGyroBiasNorm = 0.15,      -- 陀螺仪零偏模长上限 (rad/s)
    healthMaxSpeed = 20.0,             -- 系统速度上限 (m/s)
    healthMinActiveFeatures = 5,       -- 视觉观测数下限
    healthAlertStreakThreshold = 3,    -- 连续异常多少帧才降级

    -- 先验强度（标准差，m）：
    -- landmarkPriorSigma 是两视图三角化的软正则项，过强会压制多视图观测；
    -- recovery* 是局部恢复时以锚点重建平滑器的弱约束。
    initialPoseSigma = 0.05,
    initialVelSigma = 0.1,
    initialBiasSigma = 0.05,
    landmarkPriorSigma = 1.0,
    recoveryPoseSigma = 0.1,
    recoveryVelSigma = 0.2,
    recoveryBiasSigma = 0.1,

    -- 在线回环。room1 是单房间序列，全程有共视，不构成时间隔断后的重访，
    -- 默认关闭；需要验证回环链路时再打开并调小时间隔断。
    loopClosureEnabled = false,
    loopFeaturesPerFrame = 2000,
    loopSearchRadiusMeters = 22.0,
    loopMinTimeGapSeconds = 60.0,
    loopMinInliers = 15,
    loopMaxReprojectionPx = 6.0,
    loopMaxConstraints = 1,
    loopMaxIndexedKeyframes = 20000, -- 索引保留上限：超限淘汰最早条目（约 130KB/帧）
}

-- =============================================================================
-- 运行时序与验收门限
-- 注意：IMU 采样步长 = 1 / vio.imuRateHz，不是可配项。
-- 回放路径下这些是仿真/门限参数，序列实际时长由数据决定（room1 = 141.0 s）。
-- =============================================================================
system = {
    cameraDt = 0.050,     -- 相机采样步长 (s)，对应 20 Hz，须不小于 IMU 采样步长
    totalDuration = 5.0,  -- 仿真运行时长 (s)，回放路径不生效
    rmseThreshold = 0.20, -- 平移 RMSE 验收门限 (m)
    initTimeout = 2.0,    -- 初始化超时 (s)：超时后放宽静止检测，避免从运动状态开始时卡死
    -- 初始化写入的世界系高度 (m)：世界系原点取初始 IMU 位置，水平面由重力对齐确定，
    -- 高度是自由平移量，需要初值才能与仿真真值逐帧比较。
    initialHeightMeters = 1.0,
}

-- =============================================================================
-- 数据集回放（本节为纯数据，不需要 OpenCV 即可解析）
-- =============================================================================
dataset = {
    -- -------------------------------------------------------------------------
    -- 序列位置（相对仓库根目录；也可以写绝对路径）
    --
    -- 约定在仓库根目录运行，相对路径都按当前工作目录解析。
    -- 换一条序列只改 root。
    -- 注意：目录内必须是 ASL 的 mav0 布局（cam0/ + imu0/ + mocap0/），
    -- 由 src/sensor/mav0_dataset.hpp 读取。
    -- -------------------------------------------------------------------------
    sequence = {
        root = "../data/tumvi/dataset-room1_512_16/mav0",
    },

    -- -------------------------------------------------------------------------
    -- 相机内参
    --
    -- source 决定下面的数值字段是否真的生效：
    --   "config"  直接使用本节数值（默认）
    --   "file"    从 file 指定的标定文件读取（本节数值作为缺失字段的基线）
    --   "mast3r"  用 MASt3R 从图像估计焦距（缓存复用，见 mast3r 节）
    -- -------------------------------------------------------------------------
    intrinsics = {
        source = "config",
        file = "",

        model = "equidistant",
        fx = 190.97847715128717,
        fy = 190.9733070521226,
        cx = 254.93170605935475,
        cy = 256.8974428996504,
        xi = 0.0,
        k1 = 0.0034823894022493434,
        k2 = 0.0007150348452162257,
        k3 = -0.0020532361418706202,
        k4 = 0.00020293673591811182,
        p1 = 0.0,
        p2 = 0.0,
        pinholeScale = 0.5,
        imageWidth = 512,
        imageHeight = 512,
    },

    -- -------------------------------------------------------------------------
    -- 回放专用相机-IMU 外参：T_imu_cam，相机在 IMU 系下的位姿。
    --
    -- 不写这一节就沿用 vio.extrinsic。这里显式写一遍，让「回放读哪份外参」
    -- 不依赖 vio 节是否被改动。
    -- -------------------------------------------------------------------------
    extrinsic = {
        quaternion = { w = -0.007688510750625, x = -0.013355443369657, y = -0.694796521648944, z = 0.719041245297768 },
        translation = { x = 0.047279882249144, y = -0.047443232143367, z = -0.068199960506630 },
    },

    -- -------------------------------------------------------------------------
    -- MASt3R 内参估计选项（仅 intrinsics.source = "mast3r" 时使用）
    -- TUM VI 带官方标定，正常不需要这一节；保留字段以便按需开启。
    -- -------------------------------------------------------------------------
    mast3r = {
        python = "",     -- 空 = 环境变量 MYSLAM_PYTHON，再退回 python3
        weights = "",    -- 空 = 脚本内置候选或环境变量 MAST3R_WEIGHTS
        pairs = 6,       -- 参与估计的图像对数 [1, 128]
        device = "auto", -- auto / cpu / cuda
        cache = "",      -- 空 = <sequence.root>/mast3r_intrinsics.txt
        force = false,   -- true = 忽略已有缓存重新估计
    },

    -- -------------------------------------------------------------------------
    -- 回放范围与输出
    -- -------------------------------------------------------------------------
    replay = {
        outputTum = "build-release/tumvi_room1.tum", -- 关键帧轨迹输出（TUM 格式），空串 = 不写
        plyPath = "",      -- 路标/轨迹点云导出路径，空串 = 不导出
        startFrame = 0,    -- room1 无前段空洞，从第 0 帧开始
        maxFrames = 0,     -- 最多处理的图像帧数，0 = 全部（2821 帧）
        stride = 1,        -- 每隔多少帧取一帧，最小 1
        maxFeatures = 200, -- 每帧特征数上限
        maxDuration = 0.0, -- 最长回放时长 (s)，0 = 不限
        -- IMU 断档判定倍数：相邻间隔超过 maxImuGapFactor / vio.imuRateHz 即视为断层。
        -- 200 Hz 下默认 10 倍 = 50 ms；断档处不跨缺口积分，并重建流水线重新初始化。
        maxImuGapFactor = 10.0,
    },

    -- 实时可视化（需要 OpenCV highgui；两者都关闭时不做渲染）
    viz = {
        showWindow = true, -- 打开实时窗口（需要 DISPLAY）
        videoPath = "",     -- 视频输出路径，空则不写
        -- 画面右侧并排显示 MEI 去畸变后的虚拟针孔图像（与特征点坐标系一致），
        -- 关掉可省掉每帧一次 remap，只看原始鱼眼图
        showUndistorted = true,
        displayStride = 1,  -- 每多少帧渲染一次
        panelHeight = 180,  -- 底部状态栏高度（像素）
        trailMaxPoints = 20000, -- 轨迹小地图保留的最大点数
        videoFps = 0,           -- 0 = 跟随序列的相机频率；非 0 = 固定帧率
        playbackRate = 0.0,     -- 0 = 不限速；1 = 实时；2 = 两倍速

        -- MASt3R 稠密深度面板：scripts/mast3r_depth.py 的输出目录。
        -- 空 = 关闭。这是离线预计算的显示资源，不进估计器。
        denseDepthPath = "",
        viewDepthWidth = 260,   -- 深度面板宽度（正方形，高度同宽）
        denseDepthMaxAge = 2.0, -- 深度图与当前帧的最大时间差（秒），超过显示 stale
        -- 把深度反投影成点云叠进 3D 面板。尺度由「同像素 VIO 路标深度 /
        -- MASt3R 深度」的中位数在线估计；路标样本不足时整层不画。
        showDensePointsInCloud = true,
        densePointStep = 4,       -- 每 4 像素取一个点（1 = 全分辨率，太密）
        denseScaleMinSamples = 15, -- 尺度估计最少路标数
        denseScaleSmoothing = 0.3, -- 尺度低通系数
        -- 稠密点累积：true = 跨帧累积（能看到走遍的整个场景，但表面有厚度）；
        -- false = 只显示当前这一张深度图反投影的点（干净，只有当前视角）
        denseAccumulate = true,
        denseVoxelSize = 0.15,    -- 体素去重边长（米）；越大越干净、细节越少
        denseMaxPoints = 120000,  -- 累积上限，达到后停止插入
        denseScaleResetRatio = 0.15, -- 尺度变化超过该比例就清空重建
    },
}

-- =============================================================================
-- 日志（由 mylog 解析，本程序不重复实现）
-- =============================================================================
logger = {
    -- 低于该级别的日志被直接丢弃
    -- Options: "trace" | "debug" | "info" | "warn" | "error" | "fatal"
    suppressLevel = "info",

    -- true 时级别标签带 ANSI 颜色；只适合终端，写文件请用 false
    stdoutVivid = false,

    -- 是否转义控制字符（含 ESC / \x7f），阻断日志注入伪造 ANSI 序列
    escapeControlChars = true,

    -- 时间戳用 UTC（true）还是本地时间（false）
    timestampUtc = false,

    -- 单条日志字节上限，合法区间 [64 B, 64 MiB]
    maxLogLength = 1024 * 1024, -- 1 MiB

    -- FATAL 触发后的系统动作
    -- "none" 适合常驻服务与测试；"exit" 正常退出；"abort" 崩溃转储
    fatalAction = "none",
}

fileManager = {
    -- 每线程私有写缓冲（字节），0 = 关闭并退回「全局锁 + 共享缓冲」
    threadBufferCapacity = 64 * 1024, -- 64 KiB

    -- 共享写缓冲（字节）
    fileBufferCapacity = 128 * 1024, -- 128 KiB

    -- 单个日志文件上限（字节），超过即滚动，合法区间 [1 KiB, 64 GiB]
    fileCapacity = 100 * 1024 * 1024, -- 100 MiB

    -- 距上次写盘超过该毫秒数就 flush，合法区间 [0, 24h]
    intervalFlushFile_ms = 30 * 1000, -- 30s

    -- 保留的日志文件数上限，0 = 不清理
    maxFiles = 5,
}
