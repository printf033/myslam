#!/bin/bash
#
# 一键在 TUM VI Benchmark 上回放 myslam VIO，并输出与真值的轨迹误差（ATE）。
#
# 与 run_subt.sh / run_rosbag.sh 同一套约定：默认构建 Release、用
# config/tum_vi.lua 的 vio.* 参数，脚本只负责「构建 + 启动」。
#
# TUM VI 的独特之处是**真实 200 Hz 六轴 IMU + 动捕真值**：角速度是测量值，
# 不是从真值姿态反推的，所以这里的 ATE 可以当作标准 VIO 的精度数字。
#
# 数据布局是 ASL 的 mav0（cam0/data.csv + cam0/data/*.png、imu0/data.csv、
# mocap0/data.csv），由 src/sensor/mav0_dataset.hpp 读取；入口是
# examples/6_tumvi.cpp。cam0 是 equidistant 鱼眼，由 ICameraModel 直接消费
# 原始像素，不做预矫正。
#
# 示例：
#   scripts/run_tum.sh                                  # 默认 TUM VI room1
#   scripts/run_tum.sh /path/to/dataset-room2_512_16/mav0
#   scripts/run_tum.sh --inspect                        # 只做数据体检
#   scripts/run_tum.sh --max-frames 100 --plot          # 跑 100 帧并画轨迹
#   scripts/run_tum.sh --no-build                       # 跳过构建
#   scripts/run_tum.sh --no-dense                       # 关掉 MASt3R 稠密深度面板
#   DATA_ROOT=/data scripts/run_tum.sh                  # 换数据根目录
#
# MASt3R 稠密深度面板（3D 视图里的蓝点 + 最右一栏深度图）
#   ---------------------------------------------------------------
# 默认开启。深度图由 scripts/mast3r_depth.py 离线预计算：首次运行会在
# build-release/dense_depth/<序列名>/ 下生成（141 秒序列约 1 分钟），
# 之后直接复用。生成需要 CUDA 的 torch，脚本优先用 conda 的 mast3r 环境。
#
# 关掉它：--no-dense。换环境：DENSE_ENV=<conda env 名>。
#
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${BUILD_DIR:-$ROOT/build-release}"
BUILD_TYPE="${BUILD_TYPE:-Release}"
JOBS="${JOBS:-$(nproc)}"
OPENCV_BUNDLED="${OPENCV_BUNDLED:-0}"
DATA_ROOT="${MYSLAM_DATA_ROOT:-$ROOT/../data}"
CONFIG="${MYSLAM_CONFIG:-$ROOT/config/tum_vi.lua}"
DEFAULT_SEQUENCE="$DATA_ROOT/tumvi/dataset-room1_512_16/mav0"

# MASt3R 稠密深度面板：默认开启，--no-dense 关闭
DO_DENSE=1
DENSE_ENV="${DENSE_ENV:-mast3r}"
DENSE_STRIDE="${DENSE_STRIDE:-40}"

MODE=vio
DO_BUILD=1
PLOT=0
OUT=""
SEQUENCE=""
PASSTHRU=()

usage() {
    sed -n '2,20p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
    cat <<'EOF'

可选参数:
  --inspect           只运行数据体检，不跑 VIO
  --config FILE       使用指定的 Lua 配置（默认 config/tum_vi.lua）
  --out FILE.tum      轨迹输出（默认 <BUILD_DIR>/tum_<序列名>.tum）
  --plot              回放结束后用 matplotlib 画轨迹图
  --no-build          跳过配置与编译，直接运行已有二进制
  -h, --help          显示本帮助

以下参数原样透传给 VIO 程序:
  --start-frame N  --max-frames N  --stride N  --max-features N  --max-duration S
  --max-time-diff S   真值关联阈值（默认 0.02，与 TUM 官方一致）
  --show / --no-show  开/关实时窗口
  --video FILE  --video-fps N

内参不走命令行：TUM VI 用 cam0 的官方标定，需要改用针孔模型时
在 Lua 配置里改 vio.camera。

构建相关用环境变量控制:
  BUILD_DIR          CMake 构建目录（默认 ./build-release）
  DENSE_ENV          跑 MASt3R 的 conda 环境名（默认 mast3r）
  DENSE_STRIDE       深度图采样间隔（默认 40，越小越密越慢）
  BUILD_TYPE         Release（默认）或 Debug
  JOBS               并行编译任务数（默认 nproc）
  OPENCV_BUNDLED     1 = 从 thirdparty/opencv 构建 OpenCV
  DATA_ROOT          数据根目录（默认 ../data，相对仓库根）
EOF
}

# 需要取值的透传参数（必须是 6_tumvi 实际会解析的开关）
is_passthru_with_value() {
    case "$1" in
        --start-frame|--max-frames|--stride|--max-features|--max-duration|--max-time-diff|--video|--video-fps)
            return 0 ;;
        *) return 1 ;;
    esac
}

# 无值的透传开关
is_passthru_flag() {
    case "$1" in
        --show|--no-show)
            return 0 ;;
        *) return 1 ;;
    esac
}

while [ $# -gt 0 ]; do
    case "$1" in
        --inspect)  MODE=inspect; shift ;;
        --config)   CONFIG="$2"; shift 2 ;;
        --out)      OUT="$2"; shift 2 ;;
        --plot)     PLOT=1; shift ;;
        --no-build) DO_BUILD=0; shift ;;
        --no-dense) DO_DENSE=0; shift ;;
        --dense-stride) DENSE_STRIDE="$2"; shift 2 ;;
        -h|--help)  usage; exit 0 ;;
        -*)
            if is_passthru_with_value "$1"; then
                if [ $# -lt 2 ]; then
                    echo "❌ $1 缺少参数值" >&2
                    exit 2
                fi
                PASSTHRU+=("$1" "$2")
                shift 2
            elif is_passthru_flag "$1"; then
                PASSTHRU+=("$1")
                shift
            else
                echo "未知参数: $1" >&2
                usage >&2
                exit 2
            fi
            ;;
        *)
            if [ -n "$SEQUENCE" ]; then
                echo "❌ 只能指定一个序列目录（已给出 $SEQUENCE）" >&2
                exit 2
            fi
            SEQUENCE="$1"
            shift
            ;;
    esac
done

if [ -z "$SEQUENCE" ]; then
    SEQUENCE="$DEFAULT_SEQUENCE"
fi
if [ ! -d "$SEQUENCE" ]; then
    echo "❌ 序列目录不存在: $SEQUENCE" >&2
    echo "   可用序列:" >&2
    ls -d "$DATA_ROOT"/tumvi/*/ 2>/dev/null | sed 's/^/     /' >&2 || true
    exit 1
fi
SEQUENCE="$(cd "$SEQUENCE" && pwd)"

if [ "$MODE" = "vio" ] && [ ! -f "$CONFIG" ]; then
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

    echo "==> 构建 6_tumvi（首次会编译 GTSAM，可能耗时十几分钟）"
    cmake --build "$BUILD_DIR" --target 6_tumvi -j"$JOBS"
fi

BIN="$BUILD_DIR/bin/6_tumvi"
if [ ! -x "$BIN" ]; then
    echo "❌ 未找到可执行文件: $BIN（去掉 --no-build 先构建）" >&2
    exit 1
fi

# 相对路径（lua 里的 dataset.* 与轨迹输出）按仓库根解析
cd "$ROOT"

if [ "$MODE" = "inspect" ]; then
    echo "==> 数据体检: $SEQUENCE"
    "$BIN" "$SEQUENCE" --inspect
    exit 0
fi

if [ -z "$OUT" ]; then
    # 用序列目录名而不是末级目录名：mav0 结尾会得到 tumvi_mav0.tum，
    # 多条序列都叫这个名字，无法区分。
    OUT="$BUILD_DIR/tumvi_$(basename "$(dirname "$SEQUENCE")").tum"
fi
mkdir -p "$(dirname "$OUT")"

# ---- MASt3R 稠密深度图：不存在就先生成 ----
# 这一步是「跑一下就能看到新界面」的关键。深度图生成要一分钟左右，
# 所以只在目录缺失时跑，之后直接复用。
EFFECTIVE_CONFIG="$CONFIG"
if [ "$DO_DENSE" -eq 1 ]; then
    SEQ_NAME="$(basename "$(dirname "$SEQUENCE")")"
    DENSE_DIR="$BUILD_DIR/dense_depth/$SEQ_NAME"
    if [ ! -s "$DENSE_DIR/index.csv" ]; then
        echo "==> 生成 MASt3R 稠密深度图（首次需要 1-2 分钟）"
        echo "    序列: $SEQ_NAME  →  $DENSE_DIR"
        PYTHON_BIN=""
        if command -v conda >/dev/null 2>&1; then
            PYTHON_BIN="$(conda run -n "$DENSE_ENV" which python 2>/dev/null || true)"
        fi
        if [ -z "$PYTHON_BIN" ]; then
            PYTHON_BIN="$(command -v python3 || true)"
        fi
        if [ -z "$PYTHON_BIN" ]; then
            echo "⚠️  找不到可用的 python，稠密深度面板跳过" >&2
            DO_DENSE=0
        else
            if ! "$PYTHON_BIN" "$ROOT/scripts/mast3r_depth.py" \
                    --sequence "$SEQUENCE" --output "$DENSE_DIR" --stride "$DENSE_STRIDE"; then
                echo "⚠️  深度图生成失败，稠密深度面板跳过（其余功能不受影响）" >&2
                DO_DENSE=0
            fi
        fi
    fi

    if [ "$DO_DENSE" -eq 1 ] && [ -s "$DENSE_DIR/index.csv" ]; then
        # 用临时配置注入路径，不动仓库里的 config/tum_vi.lua：
        # 每个人、每条序列的深度目录都不同，写进受版本控制的配置只会互相覆盖。
        EFFECTIVE_CONFIG="$BUILD_DIR/tum_vi_dense.lua"
        sed "s|^\\([[:space:]]*denseDepthPath[[:space:]]*=[[:space:]]*\\)\".*\"|\\1\"$DENSE_DIR\"|" \
            "$CONFIG" > "$EFFECTIVE_CONFIG"
        if ! grep -q "denseDepthPath = \"$DENSE_DIR\"" "$EFFECTIVE_CONFIG"; then
            echo "⚠️  无法把 denseDepthPath 注入配置，稠密深度面板跳过" >&2
            EFFECTIVE_CONFIG="$CONFIG"
        fi
    fi
fi

echo "==> VIO 回放: $SEQUENCE"
echo "    配置: $EFFECTIVE_CONFIG"
echo "    轨迹: $OUT"
"$BIN" "$SEQUENCE" --config "$EFFECTIVE_CONFIG" --out "$OUT" ${PASSTHRU[@]+"${PASSTHRU[@]}"}

if [ "$PLOT" -eq 1 ]; then
    if [ ! -s "$OUT" ]; then
        echo "⚠️  轨迹文件为空: $OUT（回放是否未完成初始化？）" >&2
        exit 0
    fi
    echo "==> 绘制轨迹图"
    python3 "$ROOT/scripts/plot_tum.py" "$OUT" --save "${OUT%.tum}.png"
fi
