cmake_minimum_required(VERSION 3.10)
project(arm_move_demo)

# 设置C++标准
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 设置构建类型
set(CMAKE_BUILD_TYPE Debug)

# 查找hiredis库
find_package(PkgConfig REQUIRED)
pkg_check_modules(HIREDIS REQUIRED hiredis)

# 查找Eigen3库
find_package(Eigen3 REQUIRED)

# 添加nlohmann/json
# find_package(nlohmann_json 3.11.2 QUIET)
find_package(nlohmann_json REQUIRED)

find_package(spdlog REQUIRED)

# Projects 与 Programs 同级：
#   .../Projects/DualArmControl/arm_action
#   .../Programs/DualArmControl/ArmLib
# 相对关系：arm_action → DualArmControl → Projects → (同级) Programs
set(ARMLIB_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../Programs/DualArmControl/ArmLib")
set(PROTOBUF_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../Programs/libprotobuf")

# 设置SDK路径（相对路径，不依赖 $HOME/Programs）
set(SDK_DIR "${ARMLIB_ROOT}/JakaSDK")

# 检测当前架构：先判架构，再据此决定 ROS2 铲子插件默认值
#   x86_64   仿真机：默认编 ROS2 插件
#   aarch64  真机工控机：默认不编
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|amd64|AMD64")
    set(ARCH_X86 TRUE)
    set(_DEFAULT_SHOVEL_GRIP_ROS2 ON)
    set(JAKA_SDK_INCLUDE "${ARMLIB_ROOT}/JakaSDK/x86/inc")
    set(JAKA_SDK_LIB_DIR "${ARMLIB_ROOT}/JakaSDK/x86/out/shared")
    set(JAKA_SDK_LIB "jakaAPI_2_3_0_7")  # 不带lib前缀和.so后缀
    # x86 JAKA(NEEDED: libprotobuf.so.32) 运行时依赖；真机 ARM JAKA 无此需求
    set(PROTOBUF_LIB_DIR "${PROTOBUF_ROOT}")
    set(PROTOBUF_LIB "${PROTOBUF_LIB_DIR}/libprotobuf.so.32")
    if(NOT EXISTS "${PROTOBUF_LIB}")
        message(FATAL_ERROR
            "x86 JAKA requires ${PROTOBUF_LIB} (ELF NEEDED libprotobuf.so.32)")
    endif()
    message(STATUS "Using x86 JAKA SDK at ${JAKA_SDK_LIB_DIR}")
    message(STATUS "x86 protobuf: ${PROTOBUF_LIB}")
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64|ARM64")
    set(ARCH_ARM TRUE)
    set(_DEFAULT_SHOVEL_GRIP_ROS2 OFF)
    set(JAKA_SDK_INCLUDE "${ARMLIB_ROOT}/JakaSDK/ARM/inc_of_c")
    set(JAKA_SDK_INCLUDE "${ARMLIB_ROOT}/JakaSDK/ARM/inc_of_c++")
    set(JAKA_SDK_LIB_DIR "${ARMLIB_ROOT}/JakaSDK/ARM/out/shared")
    set(JAKA_SDK_LIB "jakaAPI_2_3_0_12")  # 以libjakaAPI.so为主
    set(PROTOBUF_LIB_DIR "")
    set(PROTOBUF_LIB "")
    message(STATUS "Using ARM JAKA SDK at ${JAKA_SDK_LIB_DIR}")
else()
    message(FATAL_ERROR "Unknown architecture: ${CMAKE_SYSTEM_PROCESSOR}")
endif()

# 铲子 ROS2 传输插件（仿真）。默认值随架构：x86=ON, ARM=OFF。
# 如需交叉验证可用 -DENABLE_SHOVEL_GRIP_ROS2=ON/OFF 覆盖。
option(ENABLE_SHOVEL_GRIP_ROS2 "Build ROS2 shovel grip transport plugin"
       ${_DEFAULT_SHOVEL_GRIP_ROS2})
find_package(rclcpp QUIET)
find_package(std_msgs QUIET)
set(SHOVEL_GRIP_ROS2_OK OFF)
if(ENABLE_SHOVEL_GRIP_ROS2)
  if(rclcpp_FOUND AND std_msgs_FOUND)
    set(SHOVEL_GRIP_ROS2_OK ON)
    message(STATUS "Shovel grip ROS2 plugin: ON")
  else()
    message(WARNING "ENABLE_SHOVEL_GRIP_ROS2=ON but rclcpp/std_msgs not found; ros2 backend unavailable at runtime")
  endif()
else()
  message(STATUS "Shovel grip ROS2 plugin: OFF (serial only)")
endif()

# =============== hc_robot_SDK（相对路径，与 arm_build 部署位置一致） ===============
set(HC_ROBOT_SDK_DIR "${ARMLIB_ROOT}/HcRobotSDK")

# 检查路径是否存在（增强健壮性）
if(NOT EXISTS "${HC_ROBOT_SDK_DIR}")
    message(FATAL_ERROR "hc_robot_SDK not found at ${HC_ROBOT_SDK_DIR}")
endif()

set(HC_ROBOT_INCLUDE_DIRS  ${HC_ROBOT_SDK_DIR}/include)
set(HC_ROBOT_LIB_DIR      ${HC_ROBOT_SDK_DIR}/lib)
# 明确列出所有需要链接的库（不带 lib 前缀和 .so 后缀）
set(HC_ROBOT_LIBS Kine MarvinSDK tianji_robot motion_control mobidual libplaco)

# 自研运动库头文件（RKD/RMP/placo）；与 arm_build 部署的 .so 配套
set(MOBIDUAL_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../hc_motion_control/mobidual")
set(MOBIDUAL_INCLUDE_DIR "${MOBIDUAL_ROOT}/lib/include")
if(NOT EXISTS "${MOBIDUAL_INCLUDE_DIR}/motion_control/rmp.hpp")
  set(MOBIDUAL_INCLUDE_DIR "${MOBIDUAL_ROOT}/include")
endif()

# 包含目录
include_directories(
    ${HIREDIS_INCLUDE_DIRS}
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/src/common
    ${CMAKE_CURRENT_SOURCE_DIR}/src/global_config
    ${CMAKE_CURRENT_SOURCE_DIR}/src/robot_control
    ${CMAKE_CURRENT_SOURCE_DIR}/src/robot_control/chc_common
    # ${CMAKE_CURRENT_SOURCE_DIR}/ArmLib/JakaSDK
    # ${CMAKE_CURRENT_SOURCE_DIR}/ArmLib/JakaSDK/inc
    ${SDK_DIR}    # 添加SDK根目录，因为有些头文件在这里
    ${EIGEN3_INCLUDE_DIR}  # 添加Eigen3的包含路径
    ${JAKA_SDK_INCLUDE}
    ${HC_ROBOT_INCLUDE_DIRS}
    ${MOBIDUAL_INCLUDE_DIR}
    ${MOBIDUAL_INCLUDE_DIR}/motion_control
)

# 链接目录
set(_ARM_LINK_DIRS
    ${SDK_DIR}/out/shared
    ${SDK_DIR}/out/shared/${CMAKE_BUILD_TYPE}
    ${JAKA_SDK_LIB_DIR}
    ${HC_ROBOT_LIB_DIR}
)
if(PROTOBUF_LIB_DIR)
  list(APPEND _ARM_LINK_DIRS ${PROTOBUF_LIB_DIR})
endif()
link_directories(${_ARM_LINK_DIRS})

# 臂机器人后端插件：tianji_real（真机）/ tianji_sim（仿真）。
# 仿真实现复用 hc_motion_control/HC_ROBOT 的 tianji_sim_robot + HCRobotSimJointAPI
#（ROS2 topic 与 Isaac/joint_sim 桥接），不链接完整 libtianji_sim，避免与
# libtianji_robot 的 utils/ArmRobotFactory 符号冲突。
#   x86_64 仿真机：默认 ON；aarch64 真机：默认 OFF（可用 -DENABLE_ARM_SIM_PLUGIN=ON 覆盖）
if(ARCH_X86)
  set(_DEFAULT_ARM_SIM_PLUGIN ON)
else()
  set(_DEFAULT_ARM_SIM_PLUGIN OFF)
endif()
option(ENABLE_ARM_SIM_PLUGIN "Build Tianji sim arm plugin (ROS2/Isaac)"
       ${_DEFAULT_ARM_SIM_PLUGIN})

# 相对路径：DualArmControl 与 hc_motion_control 同级
set(HC_ROBOT_SRC_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../hc_motion_control/HC_ROBOT"
    CACHE PATH "hc_motion_control/HC_ROBOT source root for tianji_sim")

find_package(sensor_msgs QUIET)
set(ARM_SIM_OK OFF)
if(ENABLE_ARM_SIM_PLUGIN)
  if(rclcpp_FOUND AND sensor_msgs_FOUND AND EXISTS "${HC_ROBOT_SRC_DIR}/src/tianji_sim_robot.cpp")
    set(ARM_SIM_OK ON)
    message(STATUS "Tianji sim arm plugin: ON (sources from ${HC_ROBOT_SRC_DIR})")
  else()
    message(WARNING
      "ENABLE_ARM_SIM_PLUGIN=ON but rclcpp/sensor_msgs missing or HC_ROBOT_SRC_DIR invalid "
      "(${HC_ROBOT_SRC_DIR}); tianji_sim backend unavailable")
  endif()
else()
  message(STATUS "Tianji sim arm plugin: OFF (real only)")
endif()

set(ARM_PLUGIN_SOURCES
    src/robot_control/arm_plugin/robot_arm_factory.cpp
    src/robot_control/arm_plugin/TianjiRealArmPlugin.cpp)
if(ARM_SIM_OK)
  list(APPEND ARM_PLUGIN_SOURCES
      src/robot_control/arm_plugin/TianjiSimArmPlugin.cpp
      ${HC_ROBOT_SRC_DIR}/src/HCRobotSimJointAPI.cpp
      ${HC_ROBOT_SRC_DIR}/src/tianji_motion_context.cpp
      ${HC_ROBOT_SRC_DIR}/src/tianji_sim_robot.cpp)
endif()

# 添加可执行文件
set(ARM_MOVE_DEMO_SOURCES
    src/main.cpp
    src/SignalHandler.cpp
    src/redis/RedisClient.cpp
    src/task_manager/TaskManager.cpp
    src/task/MoveTask.cpp
    src/task/ActionTask.cpp
    src/status/AgvStatus.cpp
    src/robot_control/robot_control.cpp
    src/robot_control/arm_control/tianji_arm_action.cpp
    src/robot_control/arm_control/jaka_arm_action.cpp
	  src/robot_control/pid_control/RelPushBox.cpp
	  src/robot_control/pid_control/matrix_checker.cpp
    src/robot_control/points_calculation/chc_common.cpp
    src/robot_control/points_calculation/pose_primitives.cpp
    src/robot_control/common_code/auxiliary_tools.cpp
    src/robot_control/common_code/math_utils.cpp
    ${SDK_DIR}/common.cpp
    ${SDK_DIR}/timespec.cpp
    ${ARM_PLUGIN_SOURCES}
)

add_executable(arm_move_demo ${ARM_MOVE_DEMO_SOURCES})
# RPATH：可执行文件自动找到 JAKA / HcRobotSDK /（x86）protobuf
set(_ARM_RPATH "${JAKA_SDK_LIB_DIR}:${HC_ROBOT_LIB_DIR}")
if(PROTOBUF_LIB_DIR)
  set(_ARM_RPATH "${PROTOBUF_LIB_DIR}:${_ARM_RPATH}")
endif()
set_target_properties(arm_move_demo PROPERTIES
    BUILD_RPATH "${_ARM_RPATH}"
    INSTALL_RPATH "${_ARM_RPATH}"
)

# 链接库（统一使用PRIVATE关键字）
target_link_libraries(arm_move_demo PRIVATE
    ${HIREDIS_LIBRARIES}
    yaml-cpp
    ${JAKA_SDK_LIB}
    ${HC_ROBOT_LIBS}
    pthread
    Eigen3::Eigen
    nlohmann_json::nlohmann_json
    spdlog::spdlog
)
# x86：JAKA 声明 NEEDED libprotobuf.so.32；默认 --as-needed 会丢掉未引用库，必须强制保留
if(ARCH_X86)
  target_link_libraries(arm_move_demo PRIVATE
      -Wl,--no-as-needed
      "${PROTOBUF_LIB}"
      -Wl,--as-needed
  )
endif()
if(SHOVEL_GRIP_ROS2_OK)
  target_include_directories(arm_move_demo PRIVATE
      ${rclcpp_INCLUDE_DIRS}
      ${std_msgs_INCLUDE_DIRS})
  target_link_libraries(arm_move_demo PRIVATE
      ${rclcpp_LIBRARIES}
      ${std_msgs_LIBRARIES})
  # 与源码 #ifdef ENABLE_SHOVEL_GRIP_ROS2 对齐（旧名 ENABLE_SIM_GRIP_ROS2 已废弃）
  target_compile_definitions(arm_move_demo PRIVATE ENABLE_SHOVEL_GRIP_ROS2)
endif()
if(ARM_SIM_OK)
  target_include_directories(arm_move_demo PRIVATE
      ${HC_ROBOT_SRC_DIR}/include
      ${MOBIDUAL_INCLUDE_DIR}
      ${MOBIDUAL_INCLUDE_DIR}/motion_control
      ${rclcpp_INCLUDE_DIRS}
      ${sensor_msgs_INCLUDE_DIRS})
  target_link_libraries(arm_move_demo PRIVATE
      ${rclcpp_LIBRARIES}
      ${sensor_msgs_LIBRARIES})
  target_compile_definitions(arm_move_demo PRIVATE
      HC_ROBOT_CONFIG_DIR="${HC_ROBOT_SDK_DIR}/config")
endif()
# 添加编译选项
target_compile_options(arm_move_demo PRIVATE -Wall -Wextra)
