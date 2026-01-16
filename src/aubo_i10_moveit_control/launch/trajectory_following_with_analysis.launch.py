#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
AUBO i10 轨迹跟踪精度分析启动文件

【功能说明】
本启动文件用于启动带数据记录功能的轨迹跟随节点，用于分析轨迹跟踪精度

【使用方法】
终端1: 启动MoveIt控制环境（IP已硬编码为192.168.1.60）
  ros2 launch aubo_i10_moveit_control aubo_moveit_control.launch.py

终端2: 启动轨迹跟随分析节点
  ros2 launch aubo_i10_moveit_control trajectory_following_with_analysis.launch.py

终端3: 等待轨迹执行完成后，绘制分析图
  ros2 run aubo_i10_moveit_control plot_trajectory_analysis.py /home/xuhongwei/AUBO_i10/trajectory/trajectory_data.csv

【说明】
- 当前跟踪轨迹: trajectory_radians_mirror.csv (镜像轨迹)
- 节点会自动记录实际轨迹数据（xyz + roll/pitch/yaw）
- 数据保存到 /home/xuhongwei/AUBO_i10/trajectory/tracking_data_<timestamp>.csv
- robot_description 从 /robot_description topic 自动获取（robot_state_publisher 发布）
- robot_description_semantic 从文件加载（因为没有节点发布它）
"""

from launch import LaunchDescription
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # robot_description 会从 /robot_description topic 自动获取
    # 只需要加载 robot_description_semantic（没有被发布为 topic）
    robot_description_semantic_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [
                    FindPackageShare("aubo_moveit_config"),
                    "config",
                    "aubo_robot.srdf",
                ]
            ),
        ]
    )
    robot_description_semantic = {
        "robot_description_semantic": ParameterValue(
            robot_description_semantic_content, value_type=str
        )
    }

    # 加载关节位姿配置
    joint_positions_yaml = PathJoinSubstitution(
        [FindPackageShare("aubo_i10_moveit_control"), "config", "aubo_i10.yaml"]
    )

    # 启动轨迹跟随与分析节点
    trajectory_following_with_analysis_node = Node(
        package="aubo_i10_moveit_control",
        executable="trajectory_following_with_analysis",
        name="trajectory_following_with_analysis_node",
        output="screen",
        parameters=[
            robot_description_semantic,  # 只加载 semantic，description 从 topic 获取
            joint_positions_yaml,  # 关节位姿配置
        ],
    )

    return LaunchDescription([trajectory_following_with_analysis_node])
