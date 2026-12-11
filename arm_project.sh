#!/bin/bash
# ==========================================
# 真机/仿真双套构建入口
#   ./arm_project.sh            # 不传参数：交给 CMake 按编译机架构自动选
#   ./arm_project.sh real       # 强制真机（ARM）：ENABLE_SHOVEL_GRIP_ROS2=OFF
#   ./arm_project.sh sim        # 强制仿真（x86）：ENABLE_SHOVEL_GRIP_ROS2=ON
# ==========================================
set -euo pipefail

SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)

# 1. 依赖脚本路径（相对）
DEP_SCRIPT="${SCRIPT_DIR}/../hc_motion_control/arm_build.sh"

# 2. 工程目录（相对）
PROJECT_ROOT="${SCRIPT_DIR}/arm_action"

# 3. 模式参数（可选）
MODE="${1:-auto}"

echo "==================== 开始下游工程构建 ===================="

# ------------------------------------------------
# 1. 执行依赖脚本
# ------------------------------------------------
echo "🔨 [1/3] 正在执行依赖脚本 (arm_build.sh)..."

if [ ! -f "${DEP_SCRIPT}" ]; then
    echo "❌ 错误：找不到依赖脚本 ${DEP_SCRIPT}"
    exit 1
fi

chmod +x "${DEP_SCRIPT}"
bash "${DEP_SCRIPT}"

# ------------------------------------------------
# 2. 决定 CMake 开关
# ------------------------------------------------
ARCH="$(uname -m)"
echo "🏗️ [2/3] 架构=${ARCH} 模式=${MODE}"

CMAKE_ARGS=()
case "${MODE}" in
  auto)
    # 交给 CMake 内部按架构默认（x86→ros2 开，aarch64→关）
    ;;
  real)
    CMAKE_ARGS+=(-DENABLE_SHOVEL_GRIP_ROS2=OFF)
    ;;
  sim)
    CMAKE_ARGS+=(-DENABLE_SHOVEL_GRIP_ROS2=ON)
    ;;
  *)
    echo "❌ 未知模式: ${MODE} (可用: real | sim | auto)"
    exit 1
    ;;
esac

# ------------------------------------------------
# 3. 编译新工程
# ------------------------------------------------
BUILD_DIR="${PROJECT_ROOT}/build"

echo "🔧 [3/3] 正在编译新工程..."

if [ ! -d "${PROJECT_ROOT}" ]; then
    echo "❌ 错误：找不到工程目录 ${PROJECT_ROOT}"
    exit 1
fi

mkdir -p "${BUILD_DIR}"
cd "${BUILD_DIR}" || exit 1

echo "   执行 CMake..."
cmake "${PROJECT_ROOT}" "${CMAKE_ARGS[@]}"

echo "   执行 Make..."
make -j"$(nproc)"

echo "✅ 编译成功！"
echo "可执行文件位于${BUILD_DIR}"
echo "==================== 编译完成 ===================="
echo "提示：运行期真机/仿真由 GlobalConfig 的 shovel_grip_backend(serial|ros2) 决定，"
echo "     可用 DUALARM_CONFIG 环境变量指定仿真 yaml(global_config_tianji_sim.yaml)。"
