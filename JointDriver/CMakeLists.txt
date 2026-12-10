cmake_minimum_required(VERSION 3.15)
project(JointDriver VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 编译选项
option(USE_NLOPT "Enable SQP IK solver (requires nlopt)" OFF)
option(BUILD_SHARED_LIBS "Build shared library" ON)

set(COMM_BACKEND "ec" CACHE STRING "ec | can | sim")

# 查找依赖
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
# Ubuntu 22.04 的 yaml-cpp 0.7.0 只导出 `yaml-cpp` 目标，不导出 `yaml-cpp::yaml-cpp`。
if(NOT TARGET yaml-cpp::yaml-cpp)
    if(TARGET yaml-cpp)
        add_library(yaml-cpp::yaml-cpp ALIAS yaml-cpp)
    else()
        message(FATAL_ERROR "yaml-cpp target not found (expected yaml-cpp or yaml-cpp::yaml-cpp)")
    endif()
endif()
find_package(Threads REQUIRED)
find_package(fmt REQUIRED)
find_package(spdlog REQUIRED)

set(JOINT_DRIVER_SOURCES
    src/robot.cpp
    src/robot_manager.cpp
    src/common/config.cpp
    src/motion/kinematics.cpp
    # src/motion/kinematics_dls.cpp
    src/motion/trajectory.cpp
    src/utils/pose3d.cpp
)

if(COMM_BACKEND STREQUAL "ec")
    find_package(
        ethercat-cpp
        PATHS
        "${CMAKE_CURRENT_SOURCE_DIR}/third_party/EC"
        NO_DEFAULT_PATH
        NO_CMAKE_FIND_ROOT_PATH
    )
    # find_package(ethercat-cpp REQUIRED
    #     PATHS "$ENV{ETHERCAT_LIBRARY}" "/usr/necro" NO_DEFAULT_PATH)
    if(NOT TARGET ethercat-cpp::ethercat-cpp)
        message(FATAL_ERROR
            "ethercat-cpp target not found. EC 后端需要 third_party/EC 的 ethercat-cpp 和 Necro SDK；"
            "当前机器请用 -DCOMM_BACKEND=sim，或安装 Necro/ethercat-cpp 后再编译 ec。")
    endif()
    list(APPEND JOINT_DRIVER_SOURCES
        src/communication/ethercat_adapter.cpp
        src/communication/ethercat/power.cpp)
    set(JOINT_DRIVER_COMM_LIB ethercat-cpp::ethercat-cpp)
    set(JOINT_DRIVER_COMM_DEF JOINT_DRIVER_USE_ETHERCAT)
elseif(COMM_BACKEND STREQUAL "can")
    # list(APPEND JOINT_DRIVER_SOURCES src/communication/can_adapter.cpp)
    set(JOINT_DRIVER_COMM_LIB "")
    set(JOINT_DRIVER_COMM_DEF JOINT_DRIVER_USE_CAN)
elseif(COMM_BACKEND STREQUAL "sim")
    list(APPEND JOINT_DRIVER_SOURCES src/communication/sim_adapter.cpp)
    set(JOINT_DRIVER_COMM_LIB "")
    set(JOINT_DRIVER_COMM_DEF JOINT_DRIVER_USE_SIM)
else()
    message(FATAL_ERROR "COMM_BACKEND must be ec | can | sim")
endif()

if(USE_NLOPT)
    find_package(nlopt REQUIRED)
    list(APPEND JOINT_DRIVER_SOURCES src/motion/kinematics_sqp.cpp)
endif()

# 创建核心库
add_library(joint_driver ${JOINT_DRIVER_SOURCES})

target_include_directories(joint_driver
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src
)

target_compile_definitions(joint_driver PUBLIC ${JOINT_DRIVER_COMM_DEF})
if(USE_NLOPT)
    target_compile_definitions(joint_driver PUBLIC JOINT_DRIVER_USE_NLOPT)
endif()

target_link_libraries(joint_driver
    Eigen3::Eigen
    yaml-cpp::yaml-cpp
    fmt::fmt
    spdlog::spdlog
    Threads::Threads
    ${JOINT_DRIVER_COMM_LIB}
)

if(USE_NLOPT)
    target_link_libraries(joint_driver nlopt)
endif()

# 设置输出目录
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)

# 示例
add_subdirectory(examples)