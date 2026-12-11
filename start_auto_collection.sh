#!/bin/bash
# start_auto_collection.sh

# 设置必要的环境变量
export LD_LIBRARY_PATH=/home/niic/Programs/CameraDriver/AngstrongSDK/libs:$LD_LIBRARY_PATH
export LD_LIBRARY_PATH=/home/niic/Programs/CameraDriver/BerxelSDK/libs:$LD_LIBRARY_PATH
export LD_LIBRARY_PATH=/home/niic/Programs/OpenCV4/lib:$LD_LIBRARY_PATH

# 切换到程序目录
cd /home/niic/Projects/DataCollection

# 输出环境信息
echo "当前目录: $(pwd)"
echo "LD_LIBRARY_PATH: $LD_LIBRARY_PATH"
echo "正在启动程序..."

# 运行程序并捕获输出
./AutoCollection 2>&1 | tee /tmp/autocollection.log

# 程序退出后显示退出码
exit_code=$?
echo "程序退出，代码: $exit_code"
echo "按任意键关闭..."
read -n 1
