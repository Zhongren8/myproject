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
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# 编译MoveIt2控制节点
add_executable(basic_control src/basic_control.cpp)
ament_target_dependencies(basic_control
  rclcpp
  moveit_ros_planning_interface
  moveit_core
  geometry_msgs
  tf2
  tf2_geometry_msgs
)

# 编译轨迹跟随节点
add_executable(trajectory_following src/trajectory_following.cpp)
ament_target_dependencies(trajectory_following
  rclcpp
  moveit_ros_planning_interface
  moveit_visual_tools
  moveit_core
  geometry_msgs
  nav_msgs
  std_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

# 编译场景设置节点
add_executable(scene_setup_node src/scene_setup_node.cpp)
ament_target_dependencies(scene_setup_node
  rclcpp
  moveit_ros_planning_interface
  moveit_core
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

# 编译轨迹跟随与分析节点（带数据记录功能）
add_executable(trajectory_following_with_analysis src/trajectory_following_with_analysis.cpp)
ament_target_dependencies(trajectory_following_with_analysis
  rclcpp
  moveit_ros_planning_interface
  moveit_visual_tools
  moveit_core
  geometry_msgs
  nav_msgs
  std_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

# 安装可执行文件
install(TARGETS
  basic_control
  trajectory_following
  scene_setup_node
  trajectory_following_with_analysis
  DESTINATION lib/${PROJECT_NAME}
)

# 安装launch文件
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# 安装config文件
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

# Python脚本已移至 /home/xuhongwei/AUBO_i10/trajectory/scripts
# 不再从这里安装

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
