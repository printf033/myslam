#!/bin/bash
#
# 在 SubT-MRS 数据集上回放 myslam VIO。
#
# 运行时配置全部在 config/subt_handheld1.lua（见文件里的 dataset 一节）：
#   序列目录、内参来源、回放起止帧、轨迹/点云输出、可视化开关、算法参数。
# 本脚本只负责「构建 + 启动」，不再提供与 Lua 字段一一对应的一套命令行参数
# ——那套参数每加一个字段都要改三处，而且漏传时配置会被静默地当成默认值。
#
# 示例：
#   scripts/run_subt.sh                       # 构建并回放（用 config/subt_handheld1.lua）
#   scripts/run_subt.sh --no-build            # 跳过构建，直接运行已有二进制
#   scripts/run_subt.sh --config config/ablation_no_gravity.lua   # 换一份配置
#   scripts/run_subt.sh --plot                # 回放结束后画轨迹图
#   scripts/run_subt.sh --no-dense            # 关掉 MASt3R 稠密深度面板（只出三栏）
#   OPENCV_BUNDLED=1 scripts/run_subt.sh      # 用 thirdparty/opencv 子模块构建 OpenCV
#   BUILD_DIR=build scripts/run_subt.sh       # 换构建目录
#
# MASt3R 稠密深度面板（3D 视图里的蓝点 + 最右一栏深度热力图）
#   ---------------------------------------------------------------
# 默认开启，行为与 run_tum.sh 一致：深度图不存在时首次会先生成到
# build-release/dense_depth/<序列名>/，之后直接复用。生成需要 CUDA 的 torch，
# 脚本优先用 conda 的 mast3r 环境（DENSE_ENV 可换）。
#
# 生成量按回放起点裁剪：从 dataset.replay.startFrame 开始按 DENSE_STRIDE
# 采样，而不是从序列第 0 帧——Handheld1 从第 2300 帧起回放，前面的深度图
# 生成出来永远用不到。
#
# 消融实验请复制一份 lua 再改（例如 vio.gravityAlignment = false），
# 不要指望脚本帮你拼命令行覆盖项。
#
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${BUILD_DIR:-$ROOT/build-release}"
BUILD_TYPE="${BUILD_TYPE:-Release}"
JOBS="${JOBS:-$(nproc)}"
# 1 = 从 thirdparty/opencv 子模块构建 OpenCV（默认用系统包）
OPENCV_BUNDLED="${OPENCV_BUNDLED:-0}"
DENSE_DIR_OPT=""
CONFIG="${MYSLAM_CONFIG:-$ROOT/config/subt_handheld1.lua}"
DO_BUILD=1
PLOT=0
# MASt3R 稠密深度面板：默认开启，与 run_tum.sh 同一套行为。
# 深度图是离线预计算资源，目录存在就复用；--no-dense 关闭。
DO_DENSE=1
DENSE_ENV="${DENSE_ENV:-mast3r}"
DENSE_STRIDE="${DENSE_STRIDE:-40}"

usage() {
    sed -n '2,17p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
    cat <<'EOF'

可选参数:
  --config FILE      使用指定的 Lua 配置（默认 config/subt_handheld1.lua）
  --plot             回放结束后用 matplotlib 画轨迹图（读配置里的输出路径）
  --no-build         跳过配置与编译，直接运行已有二进制
  --no-dense         关掉 MASt3R 稠密深度面板（默认开启并自动生成）
  --dense-dir DIR    直接指定已有的深度图目录（跳过自动生成）
  --dense-stride N   深度图采样间隔，越小越密越慢（默认 40）
  -h, --help         显示本帮助

构建相关用环境变量控制:
  BUILD_DIR          CMake 构建目录（默认 ./build-release）
  BUILD_TYPE         Release（默认）或 Debug
  JOBS               并行编译任务数（默认 nproc）
  OPENCV_BUNDLED     1 = 从 thirdparty/opencv 构建 OpenCV
  DENSE_ENV          跑 MASt3R 的 conda 环境名（默认 mast3r）
  DENSE_STRIDE       深度图采样间隔（默认 40）

所有运行时参数（序列路径、起止帧、输出、可视化、算法）都在 Lua 配置里。
EOF
}

while [ $# -gt 0 ]; do
    case "$1" in
        --config)   CONFIG="$2"; shift 2 ;;
        --plot)     PLOT=1; shift ;;
        --no-build) DO_BUILD=0; shift ;;
        --no-dense) DO_DENSE=0; shift ;;
        --dense-dir) DENSE_DIR_OPT="$2"; shift 2 ;;
        --dense-stride) DENSE_STRIDE="$2"; shift 2 ;;
        -h|--help)  usage; exit 0 ;;
        *) echo "未知参数: $1（运行时配置请写进 $(basename "$CONFIG")）" >&2; usage >&2; exit 2 ;;
    esac
done

if [ ! -f "$CONFIG" ]; then
    echo "❌ 配置文件不存在: $CONFIG" >&2
    exit 1
fi

if [ "$DO_BUILD" -eq 1 ]; then
    echo "==> 配置 CMake ($BUILD_TYPE, MYSLAM_BUILD_DATASET_TOOLS=ON)"
    configure_flags=(
        -B "$BUILD_DIR" -G Ninja
        -DCMAKE_BUILD_TYPE="$BUILD_TYPE"
        -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
        -DMYSLAM_BUILD_TESTS=OFF
        -DMYSLAM_BUILD_EXAMPLES=ON
        -DMYSLAM_BUILD_DATASET_TOOLS=ON
    )
    if [ "$BUILD_TYPE" = "Release" ]; then
        configure_flags+=(-DMYSLAM_SANITIZE=OFF)
    fi
    if [ "$OPENCV_BUNDLED" = "1" ]; then
        configure_flags+=(-DMYSLAM_USE_BUNDLED_OPENCV=ON)
    fi
    cmake "${configure_flags[@]}"

    echo "==> 构建 2_subt_dataset（首次会编译 GTSAM，可能耗时十几分钟）"
    cmake --build "$BUILD_DIR" --target 2_subt_dataset -j"$JOBS"
fi

BIN="$BUILD_DIR/bin/2_subt_dataset"
if [ ! -x "$BIN" ]; then
    echo "❌ 未找到可执行文件: $BIN（去掉 --no-build 先构建）" >&2
    exit 1
fi

# --no-build 最容易踩的坑：二进制还在，但源码已经改过（或者在别的构建目录
# 里构建过新版本），于是看到的是旧界面。这里把「谁比谁新」变成机制：
# 只要 src/ 或 examples/ 下有源文件比二进制新，就明确拒绝并提示重建。
if [ "$DO_BUILD" -eq 0 ]; then
    stale=$(find "$ROOT/src" "$ROOT/examples" -type f \( -name '*.hpp' -o -name '*.cpp' \) \
                -newer "$BIN" -print -quit 2>/dev/null)
    if [ -n "$stale" ]; then
        echo "❌ --no-build 指定的二进制已过期:" >&2
        echo "     二进制: $BIN ($(date -r "$BIN" '+%Y-%m-%d %H:%M'))" >&2
        echo "     较新的源码: ${stale#$ROOT/}" >&2
        echo "   → 去掉 --no-build 重新构建，或换 BUILD_DIR 指向已构建的目录。" >&2
        exit 1
    fi
fi

# 相对路径（含 lua 里的 dataset.sequence.root）按仓库根解析
cd "$ROOT"
echo "==> 回放配置: $CONFIG"

# 从 lua 里取单行 `key = "value"` / `key = N` 的取值。
lua_value() {
    sed -n "s/^[[:space:]]*$1[[:space:]]*=[[:space:]]*\"\([^\"]*\)\".*/\1/p" "$CONFIG" | head -1
}
lua_int() {
    sed -n "s/^[[:space:]]*$1[[:space:]]*=[[:space:]]*\([-0-9][0-9]*\).*/\1/p" "$CONFIG" | head -1
}

# ---- MASt3R 稠密深度图：没有就先生成（与 run_tum.sh 同一套行为）----
# 这一步是「跑一下就能看到四栏界面」的关键：没有深度图时 3D 面板只有
# 几百个 VIO 路标，第三栏不会出现稠密重建，最右的深度热力图整栏缺席。
DENSE_DIR_INJECT=""
if [ -n "$DENSE_DIR_OPT" ]; then
    DENSE_DIR_INJECT="$DENSE_DIR_OPT"
elif [ "$DO_DENSE" -eq 1 ]; then
    SEQ_ROOT="$(lua_value root)"
    CAM_DIR="$(lua_value cameraDir)"
    STAMP_FILE="$(lua_value stampFile)"
    START_FRAME="$(lua_int startFrame)"
    CAM_DIR="${CAM_DIR:-cam_0}"
    STAMP_FILE="${STAMP_FILE:-$CAM_DIR/timestamps.txt}"
    START_FRAME="${START_FRAME:-0}"
    if [ -z "$SEQ_ROOT" ]; then
        echo "⚠️  配置里没有 dataset.sequence.root，稠密深度面板跳过" >&2
    elif [ ! -d "$SEQ_ROOT/$CAM_DIR" ]; then
        echo "⚠️  图像目录不存在: $SEQ_ROOT/$CAM_DIR，稠密深度面板跳过" >&2
    else
        SEQ_NAME="$(basename "$SEQ_ROOT")"
        GEN_DIR="$BUILD_DIR/dense_depth/$SEQ_NAME"
        if [ ! -s "$GEN_DIR/index.csv" ]; then
            echo "==> 生成 MASt3R 稠密深度图（首次较慢，之后复用）"
            echo "    序列: $SEQ_NAME  从第 $START_FRAME 帧起  每 $DENSE_STRIDE 帧"
            echo "    → $GEN_DIR"
            PYTHON_BIN=""
            if command -v conda >/dev/null 2>&1; then
                PYTHON_BIN="$(conda run -n "$DENSE_ENV" which python 2>/dev/null || true)"
            fi
            if [ -z "$PYTHON_BIN" ]; then
                PYTHON_BIN="$(command -v python3 || true)"
            fi
            if [ -z "$PYTHON_BIN" ]; then
                echo "⚠️  找不到可用的 python，稠密深度面板跳过" >&2
            elif ! "$PYTHON_BIN" "$ROOT/scripts/mast3r_depth.py" \
                    --image-dir "$SEQ_ROOT/$CAM_DIR" \
                    --timestamps "$SEQ_ROOT/$STAMP_FILE" \
                    --output "$GEN_DIR" \
                    --stride "$DENSE_STRIDE" \
                    --start-frame "$START_FRAME"; then
                echo "⚠️  深度图生成失败，稠密深度面板跳过（其余功能不受影响）" >&2
            fi
        fi
        if [ -s "$GEN_DIR/index.csv" ]; then
            DENSE_DIR_INJECT="$GEN_DIR"
        fi
    fi
fi

# 用临时配置注入路径，不动受版本控制的配置：每条序列的深度目录都不同
EFFECTIVE_CONFIG="$CONFIG"
if [ -n "$DENSE_DIR_INJECT" ]; then
    EFFECTIVE_CONFIG="$BUILD_DIR/dense_tmp.lua"
    ABS_DENSE_DIR="$(cd "$DENSE_DIR_INJECT" && pwd 2>/dev/null || echo "$DENSE_DIR_INJECT")"
    sed "s|^\([[:space:]]*denseDepthPath[[:space:]]*=[[:space:]]*\)\".*\"|\1\"$ABS_DENSE_DIR\"|" \
        "$CONFIG" > "$EFFECTIVE_CONFIG"
    if ! grep -q "denseDepthPath = \"$ABS_DENSE_DIR\"" "$EFFECTIVE_CONFIG"; then
        echo "⚠️  无法把 denseDepthPath 注入配置，稠密深度面板跳过" >&2
        EFFECTIVE_CONFIG="$CONFIG"
    else
        echo "    稠密深度图: $ABS_DENSE_DIR"
    fi
fi
"$BIN" --config "$EFFECTIVE_CONFIG"

if [ "$PLOT" -eq 1 ]; then
    # 从 lua 里取输出路径：单行 `key = "value"` 写法，与 config.lua 的约定一致
    TUM="$(lua_value outputTum)"
    PLY="$(lua_value plyPath)"
    if [ -z "$TUM" ]; then
        echo "⚠️  配置里 dataset.replay.outputTum 为空，没有可绘制的轨迹" >&2
        exit 0
    fi
    if [ ! -f "$TUM" ]; then
        echo "⚠️  轨迹文件不存在: $TUM（回放是否未完成初始化？）" >&2
        exit 0
    fi
    echo "==> 绘制轨迹图"
    plot_args=("$TUM" --save "${TUM%.tum}.png")
    [ -n "$PLY" ] && plot_args+=(--ply "$PLY")
    python3 "$ROOT/scripts/plot_tum.py" "${plot_args[@]}"
fi
