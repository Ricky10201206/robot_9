#!/bin/bash

# ===================== 配置区 =====================
# 使用环境变量，如果未设置则使用默认值
PROJECT_NAME="Calibration"
ARM_LIBS=(
    /home/niic/Programs/Calibration/TianjiSDK/libs/arm64/libKine.so
    /home/niic/Programs/Calibration/TianjiSDK/libs/arm64/libMarvinSDK.so
)
WS_DIR="/home/niic/Projects/${PROJECT_NAME}"
TIMESTAMP=$(date +%Y%m%d_%H%M%S)
PACKAGE_NAME="${PROJECT_NAME}_aarch64_${TIMESTAMP}.zip"

# 🚀 核心：使用 CPU 核心数编译（自动获取，拉满速度）
CORES=$(nproc)
# ===================================================

cd "${WS_DIR}" || { echo "❌ 进入工作空间失败"; exit 1; }

# ===================== 清理旧构建文件 =====================
echo "====================================="
echo "🗑️  清理 ${PROJECT_NAME} 编译残留: build"
echo "====================================="
rm -rf build
# ============================================================

echo "====================================="
echo "🚀 编译"
echo "====================================="

mkdir build && cd build
qmake ../${PROJECT_NAME}.pro -spec linux-g++ CONFIG+=release
make -j

if [ $? -ne 0 ]; then
    echo "❌ 编译失败"
    exit 1
fi

echo "✅ 编译完成"
echo ""

echo "====================================="
echo "📦 开始打包 ${PROJECT_NAME} 文件"
echo "====================================="

# 打包库文件和共享资源
cd "${WS_DIR}/build/"
zip -j "${WS_DIR}/${PACKAGE_NAME}" "./${PROJECT_NAME}" "${ARM_LIBS[@]}"
# zip -j "${WS_DIR}/${PACKAGE_NAME}" ./${PROJECT_NAME}

echo "✅ 完成！压缩包：${PACKAGE_NAME}"
echo "📁 位置：${WS_DIR}/${PACKAGE_NAME}"
