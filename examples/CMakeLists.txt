function(gen_bin name)
    add_executable(${name} ${name}.cpp)
    target_link_libraries(${name} PRIVATE myslam::myslam myslam::myslam_sanitized)
    # Lua 配置支持可选：关闭 MYSLAM_ENABLE_LUA 时 myslam_lua 目标不存在
    if(TARGET myslam::myslam_lua)
        target_link_libraries(${name} PRIVATE myslam::myslam_lua)
    endif()
endfunction()

gen_bin(1_visual_inertial_odometry)

# rosbag2 数据集检查：只依赖 sensor 层（SQLite + CDR 解码），不链接 OpenCV，
# 因此不受 MYSLAM_BUILD_DATASET_TOOLS 门控。
gen_bin(3_rosbag_inspect)

# SubT 数据集回放依赖 OpenCV（图像解码、角点检测与光流），默认不构建，
# 需要时以 -DMYSLAM_BUILD_DATASET_TOOLS=ON 显式开启。OpenCV 的两种来源
# （系统包 / thirdparty/opencv 子模块）由 thirdparty 的 myslam::opencv 统一封装。
if(MYSLAM_BUILD_DATASET_TOOLS)
    add_executable(2_subt_dataset 2_subt_dataset.cpp)
    target_link_libraries(2_subt_dataset PRIVATE
        myslam::myslam
        myslam::replay
        myslam::frontend_cv
        myslam::viz
        myslam::myslam_sanitized
    )
    # 可选 Lua 配置支持（与 gen_bin 生成的示例一致）
    if(TARGET myslam::myslam_lua)
        target_link_libraries(2_subt_dataset PRIVATE myslam::myslam_lua)
    endif()

    # --init mast3r 需要调用仓库内的内参估计脚本。把绝对路径编进去，
    # 避免二进制在其它工作目录下运行时找不到 scripts/。
    target_compile_definitions(2_subt_dataset PRIVATE
        MYSLAM_MAST3R_SCRIPT="${PROJECT_SOURCE_DIR}/scripts/mast3r_intrinsics.py")

    # rosbag2 数据集跑 VIO：需要 OpenCV 解码 JPEG / 原始像素，走 ReplayRunner
    # 的同一条回放管道（数据源实现 IReplaySource）。
    add_executable(3_rosbag_vio 3_rosbag_vio.cpp)
    target_link_libraries(3_rosbag_vio PRIVATE
        myslam::myslam
        myslam::replay
        myslam::frontend_cv
        myslam::viz
        myslam::myslam_sanitized
    )
    if(TARGET myslam::myslam_lua)
        target_link_libraries(3_rosbag_vio PRIVATE myslam::myslam_lua)
    endif()

    # 离线回环闭环验证：用已有轨迹 + 原序列图像，检验回环能否把三圈拉齐。
    # 它是诊断工具而不是主流程：不改变 VIO 输出，只回答「回环这条路上限在哪」。
    add_executable(5_loop_closure 5_loop_closure.cpp)
    target_link_libraries(5_loop_closure PRIVATE
        myslam::myslam
        myslam::replay
        myslam::frontend_cv
        myslam::myslam_sanitized
    )
    if(TARGET myslam::myslam_lua)
        target_link_libraries(5_loop_closure PRIVATE myslam::myslam_lua)
    endif()

    # TUM VI Benchmark（mav0 布局，孪生 EuRoC）：真实 200 Hz 六轴 IMU，
    # ATE 可直接当作标准 VIO 精度；cam0 是 equidistant 鱼眼，由专门的
    # ICameraModel 直接消费原始像素，不做预矫正。
    add_executable(6_tumvi 6_tumvi.cpp)
    target_link_libraries(6_tumvi PRIVATE
        myslam::myslam
        myslam::replay
        myslam::frontend_cv
        myslam::viz
        myslam::myslam_sanitized
    )
    if(TARGET myslam::myslam_lua)
        target_link_libraries(6_tumvi PRIVATE myslam::myslam_lua)
    endif()

    # 外点标记审计：用 mocap 真值复核每一次剔除判定。只读数据，不跑估计器。
    add_executable(7_outlier_audit 7_outlier_audit.cpp)
    target_link_libraries(7_outlier_audit PRIVATE
        myslam::myslam
        myslam::frontend_cv
        myslam::myslam_sanitized
    )
    if(TARGET myslam::myslam_lua)
        target_link_libraries(7_outlier_audit PRIVATE myslam::myslam_lua)
    endif()
endif()
