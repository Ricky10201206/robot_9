# examples/CMakeLists.txt

# Basic examples (link to library, no extra dependencies)
add_executable(basic_movej 01_basic_movej.cpp)
target_link_libraries(basic_movej joint_driver)
target_include_directories(basic_movej PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../include)

add_executable(custom_config 02_custom_config.cpp)
target_link_libraries(custom_config joint_driver)
target_include_directories(custom_config PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../include)

# Redis bridge example (requires hiredis and redis++)
find_package(nlohmann_json REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(HIREDIS REQUIRED hiredis)
find_path(REDIS_PLUS_PLUS_INCLUDE_DIR NAMES sw/redis++/redis++.h)
find_library(REDIS_PLUS_PLUS_LIBRARY NAMES redis++)

# joint_driver_redis
add_executable(joint_driver_redis
    redis_bridge/main.cpp
    redis_bridge/redis_bridge.cpp
    redis_bridge/command_parser.cpp
    redis_bridge/rediswrapper.cpp
)

target_link_libraries(joint_driver_redis
    ${HIREDIS_LIBRARIES}
    ${REDIS_PLUS_PLUS_LIBRARY}
    joint_driver
    nlohmann_json::nlohmann_json
    yaml-cpp::yaml-cpp
)

target_include_directories(joint_driver_redis PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/redis_bridge
    ${HIREDIS_INCLUDE_DIRS}
    ${REDIS_PLUS_PLUS_INCLUDE_DIR}
)

# send_redis
add_executable(send_redis
    redis_bridge/send_redis.cpp
    redis_bridge/rediswrapper.cpp
)

target_link_libraries(send_redis
    ${HIREDIS_LIBRARIES}
    ${REDIS_PLUS_PLUS_LIBRARY}
    nlohmann_json::nlohmann_json
)

target_include_directories(send_redis PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/redis_bridge
    ${HIREDIS_INCLUDE_DIRS}
    ${REDIS_PLUS_PLUS_INCLUDE_DIR}
)