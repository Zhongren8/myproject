#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
AUBO i10 MoveIt2控制节点启动文件

本启动文件启动我们的C++控制节点。
官方的MoveIt2环境应该通过以下命令分别启动：

【完整的3终端启动流程】

终端1: 启动ROS2 Control + 虚拟硬件（仿真模式）
  ros2 launch aubo_ros2_driver aubo_control.launch.py \\
      aubo_type:=aubo_i10 \\
      use_fake_hardware:=true \\
      launch_rviz:=true

终端2: 启动MoveIt2规划服务
  ros2 launch aubo_moveit_config aubo_moveit.launch.py \\
      aubo_type:=aubo_i10

终端3: 启动本控制节点
  ros2 launch aubo_i10_moveit_control demo.launch.py

【说明】
- 第1步启动虚拟机械臂硬件接口（fake_hardware），发布关节状态
- 第2步启动MoveIt2规划和RViz可视化
- 第3步启动我们的控制节点（交互式或自动测试）

【真实机械臂模式】
如果要连接真实机械臂，第1步改为：
  ros2 launch aubo_ros2_driver aubo_control.launch.py \\
      aubo_type:=aubo_i10 \\
      robot_ip:=<机械臂IP> \\
      use_fake_hardware:=false \\
      launch_rviz:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    # 声明启动参数
    declared_arguments = []

    declared_arguments.append(
        DeclareLaunchArgument(
            "control_node_only",
            default_value="false",
            description="仅启动控制节点（不启动测试节点）",
        )
    )

    control_node_only = LaunchConfiguration("control_node_only")

    # 启动我们的MoveIt控制节点
    moveit_control_node = Node(
        package="aubo_i10_moveit_control",
        executable="moveit_control_node",
        name="moveit_control_node",
        output="screen",
    )

    # 启动测试运动节点
    moveit_test_motion_node = Node(
        package="aubo_i10_moveit_control",
        executable="moveit_test_motion",
        name="moveit_test_motion",
        output="screen",
    )

    # 根据参数选择启动哪些节点
    nodes_to_start = [moveit_control_node]

    return LaunchDescription(declared_arguments + nodes_to_start)
