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
find_package(moveit_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(control_msgs REQUIRED)

# 包含头文件目录
include_directories(include)

# 编译MoveIt2控制节点
add_executable(moveit_control_node src/moveit_control_node.cpp)
ament_target_dependencies(moveit_control_node
  rclcpp
  moveit_ros_planning_interface
  moveit_visual_tools
  moveit_core
  moveit_msgs
  geometry_msgs
  std_msgs
  sensor_msgs
  trajectory_msgs
  control_msgs
)

# 编译MoveIt2测试节点 - 执行预定义运动
add_executable(moveit_test_motion src/moveit_test_motion.cpp)
ament_target_dependencies(moveit_test_motion
  rclcpp
  moveit_ros_planning_interface
  moveit_visual_tools
  moveit_core
  geometry_msgs
)

# 安装可执行文件
install(TARGETS
  moveit_control_node
  moveit_test_motion
  DESTINATION lib/${PROJECT_NAME}
)

# 安装launch文件
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# 安装配置文件
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
