cmake_minimum_required(VERSION 3.8)
project(aubo_i10_moveit_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_visual_tools REQUIRED)
find_package(moveit_core REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# 包含头文件目录
include_directories(include)

# 编译共享库
add_library(aimoga_aubo_i10 SHARED
  src/aimoga_aubo_i10.cpp
)
ament_target_dependencies(aimoga_aubo_i10
  rclcpp
  moveit_ros_planning_interface
  moveit_core
  geometry_msgs
)

# 编译MoveIt2控制节点
add_executable(basic_control src/basic_control.cpp)
target_link_libraries(basic_control aimoga_aubo_i10)
ament_target_dependencies(basic_control
  rclcpp
  moveit_ros_planning_interface
  moveit_visual_tools
  moveit_core
  geometry_msgs
  tf2
  tf2_geometry_msgs
)

# 编译轨迹跟随节点
add_executable(trajectory_following src/trajectory_following.cpp)
target_link_libraries(trajectory_following aimoga_aubo_i10)
ament_target_dependencies(trajectory_following
  rclcpp
  moveit_ros_planning_interface
  moveit_visual_tools
  moveit_core
  geometry_msgs
  tf2
  tf2_geometry_msgs
)

# 安装可执行文件和库
install(TARGETS
  aimoga_aubo_i10
  basic_control
  trajectory_following
  DESTINATION lib/${PROJECT_NAME}
)

# 安装头文件
install(DIRECTORY include/
  DESTINATION include
)

# 安装launch文件
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
