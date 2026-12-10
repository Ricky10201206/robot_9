#!/bin/bash
set -euo pipefail

# 固定编译入口：
#   ./build_BodyControl.sh          # 自动：x86 默认 sim，ARM/aarch64 默认 ec
#   ./build_BodyControl.sh ec       # EtherCAT 真机（需要 Necro/ethercat-cpp）
#   ./build_BodyControl.sh sim      # 仿真
#
# 输出统一放在 build/，不再使用 build-ec / build-sim 两个目录。
# 说明：ec/sim 是两套不同的 CMake 配置（COMM_BACKEND 和编译宏不同），
# 共用一个 build 目录时必须重新 configure；本脚本每次删除 build 后重建，保证干净。

ROOT_DIR="$(cd "$(dirname "$0")" && pwd)"
cd "$ROOT_DIR"

ARCH="$(uname -m)"
DEFAULT_MODE="sim"
if [ "$ARCH" = "aarch64" ] || [ "$ARCH" = "arm64" ]; then
  DEFAULT_MODE="ec"
fi
MODE="${1:-$DEFAULT_MODE}"

case "$MODE" in
  ec|sim)
    ;;
  *)
    echo "未知模式: $MODE (只支持 ec | sim)"
    exit 1
    ;;
esac

if [ -d "build" ]; then
  echo "删除旧的 build 目录..."
  rm -rf build
fi
mkdir -p build

echo "===== 编译 JointDriver，模式=${MODE} ====="
cmake -S "$ROOT_DIR" -B "$ROOT_DIR/build" -DCOMM_BACKEND="$MODE"
cmake --build "$ROOT_DIR/build" -j"$(nproc)"

echo
echo "===== 编译完成！模式=${MODE} ====="
echo "产物目录: ${ROOT_DIR}/build"
echo "Redis 程序: ${ROOT_DIR}/build/test_redis"
echo "如 systemd 仍指向 build-ec/examples/joint_driver_redis，请改为 build/test_redis。"

if [ -d "build-ec" ] || [ -d "build-sim" ]; then
  echo
  echo "提示: 检测到旧的 build-ec / build-sim 目录（旧的手工配置产物）。"
  echo "      本脚本只使用 build/；确认新产物可用、systemd 路径已切到 build/ 后，可手动删除旧目录。"
fi
