cmake_minimum_required(VERSION 3.5)
project(joint_step_test)

# 设置C++标准
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 设置SDK路径
set(AUBO_SDK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/aubo_sdk-0.24.1-rc.3")

# 包含SDK头文件
include_directories(
    ${AUBO_SDK_DIR}/include
)

# 链接SDK库文件路径
link_directories(
    ${AUBO_SDK_DIR}/lib
)

# 添加可执行文件
add_executable(joint_step_test 
    step_test/joint_step_test.cpp
)

# 链接库
target_link_libraries(joint_step_test
    aubo_sdk
    pthread
)

# 添加正弦波跟踪测试可执行文件
add_executable(joint_sine_test 
    sine_test/joint_sine_test.cpp
)

# 链接库
target_link_libraries(joint_sine_test
    aubo_sdk
    pthread
)

# 添加简易关节测试可执行文件
add_executable(joint_simple_test 
    simple_test/joint_simple_test.cpp
)

# 链接库
target_link_libraries(joint_simple_test
    aubo_sdk
    pthread
)

# 设置输出目录
set(EXECUTABLE_OUTPUT_PATH ${CMAKE_CURRENT_SOURCE_DIR}/bin)

# 安装规则
install(TARGETS joint_step_test joint_sine_test joint_simple_test
    RUNTIME DESTINATION bin
)

# 添加调试信息
message(STATUS "AUBO SDK Directory: ${AUBO_SDK_DIR}")
message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")
