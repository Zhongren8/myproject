cmake_minimum_required(VERSION 3.8)
project(chery_paint_ros2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# C++17 required for BehaviorTree.CPP
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_visual_tools REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(chery_paint_msg REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(mecheye_ros_interface REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io visualization filters)
find_package(pcl_conversions REQUIRED)

# 头文件目录
include_directories(include ${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

# ============================================================================
# 行为树库
# ============================================================================
add_library(paint_behaviors SHARED
  src/behaviors/move_to_named_pose.cpp
  src/behaviors/execute_paint_trajectory.cpp
  src/behaviors/get_paint_trajectory.cpp
  src/behaviors/calculate_paint_trajectory.cpp
  src/behaviors/toggle_trajectory_recording.cpp
  src/behaviors/toggle_point_cloud_trajectory_publisher.cpp
  src/behaviors/wait_seconds.cpp
  src/behaviors/capture_point_cloud.cpp
  src/behaviors/capture_color_image.cpp
  src/behaviors/save_point_cloud.cpp
  src/behaviors/read_trajectory_from_file.cpp
  src/behaviors/register_behaviors.cpp
  src/moveit_interface.cpp
)
target_link_libraries(paint_behaviors ${PCL_LIBRARIES})
ament_target_dependencies(paint_behaviors
  rclcpp
  rclcpp_action
  std_msgs
  geometry_msgs
  sensor_msgs
  moveit_ros_planning_interface
  moveit_core
  moveit_visual_tools
  tf2
  tf2_ros
  tf2_geometry_msgs
  tf2_sensor_msgs
  behaviortree_cpp
  chery_paint_msg
  mecheye_ros_interface
  pcl_conversions
  cv_bridge
  OpenCV
)

# ============================================================================
# 行为树管理节点
# ============================================================================
add_executable(paint_bt_node
  src/paint_bt_node.cpp
)
target_link_libraries(paint_bt_node paint_behaviors)
ament_target_dependencies(paint_bt_node
  rclcpp
  rclcpp_action
  std_msgs
  geometry_msgs
  moveit_ros_planning_interface
  moveit_core
  tf2
  tf2_ros
  tf2_geometry_msgs
  behaviortree_cpp
  chery_paint_msg
  ament_index_cpp
)

# ============================================================================
# 场景设置与轨迹记录节点
# ============================================================================
add_executable(scene_trajectory_node
  src/scene_trajectory_node.cpp
)
ament_target_dependencies(scene_trajectory_node
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  shape_msgs
  moveit_msgs
  moveit_ros_planning_interface
  tf2
  tf2_ros
  tf2_geometry_msgs
  chery_paint_msg
)

# ============================================================================
# 轨迹服务节点
# ============================================================================
add_executable(trajectory_server_node
  src/trajectory_server_node.cpp
)
ament_target_dependencies(trajectory_server_node
  rclcpp
  geometry_msgs
  tf2
  tf2_geometry_msgs
  chery_paint_msg
  ament_index_cpp
)

# ============================================================================
# 相机自动拍照节点
# ============================================================================
add_executable(camera_capture_node src/camera_capture_node.cpp)
ament_target_dependencies(camera_capture_node
  rclcpp
  sensor_msgs
  mecheye_ros_interface
)

# ============================================================================
# 图像采集工具
# ============================================================================
add_executable(image_collector src/image_collector.cpp)
ament_target_dependencies(image_collector
  rclcpp
  sensor_msgs
  cv_bridge
)
target_link_libraries(image_collector ${OpenCV_LIBS})

# ============================================================================
# 点云和轨迹持续发布节点
# ============================================================================
add_executable(point_cloud_trajectory_pub_node src/point_cloud_trajectory_pub_node.cpp)
ament_target_dependencies(point_cloud_trajectory_pub_node
  rclcpp
  sensor_msgs
  geometry_msgs
  nav_msgs
  chery_paint_msg
)

# ============================================================================
# 轨迹保存节点
# ============================================================================
add_executable(trajectory_saver_node src/trajectory_saver_node.cpp)
ament_target_dependencies(trajectory_saver_node
  rclcpp
  nav_msgs
  geometry_msgs
  tf2
  tf2_ros
  chery_paint_msg
)

# ============================================================================
# 安装
# ============================================================================
install(TARGETS paint_behaviors
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS 
  paint_bt_node 
  scene_trajectory_node 
  trajectory_server_node
  camera_capture_node
  image_collector
  point_cloud_trajectory_pub_node
  trajectory_saver_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY tasks/
  DESTINATION share/${PROJECT_NAME}/tasks
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
