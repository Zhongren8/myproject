cmake_minimum_required(VERSION 3.5)
project(aubo_servo_test)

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

# 添加伺服阶跃响应测试可执行文件
add_executable(servo_step_test 
    servo_step_test/servo_step_test.cpp
)

# 链接库
target_link_libraries(servo_step_test
    aubo_sdk
    pthread
)

# 添加正弦波伺服跟踪测试可执行文件
add_executable(servo_sine_test 
    servo_sine_test/servo_sine_test.cpp
)

# 链接库
target_link_libraries(servo_sine_test
    aubo_sdk
    pthread
)

# 设置输出目录
set(EXECUTABLE_OUTPUT_PATH ${CMAKE_CURRENT_SOURCE_DIR}/bin)

# 安装规则
install(TARGETS servo_step_test servo_sine_test
    RUNTIME DESTINATION bin
)

# 添加调试信息
message(STATUS "AUBO SDK Directory: ${AUBO_SDK_DIR}")
message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")
