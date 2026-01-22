#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
paint_system.launch.py - AUBO i10 喷漆系统主启动文件

启动完整的喷漆系统，包括：
- pytrees_node: 行为树任务管理节点
- 配置参数加载
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # 声明参数
    declared_arguments = []
    
    declared_arguments.append(
        DeclareLaunchArgument(
            "csv_file",
            default_value="/home/xuhongwei/AUBO_i10/trajectory/trajectory_radians.csv",
            description="喷漆轨迹CSV文件路径",
        )
    )
    
    declared_arguments.append(
        DeclareLaunchArgument(
            "csv_file_mirror",
            default_value="/home/xuhongwei/AUBO_i10/trajectory/trajectory_radians_mirror.csv",
            description="镜像喷漆轨迹CSV文件路径",
        )
    )
    
    declared_arguments.append(
        DeclareLaunchArgument(
            "cartesian_speed",
            default_value="0.05",
            description="笛卡尔空间运动速度 (m/s)",
        )
    )
    
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_mirror",
            default_value="false",
            description="是否使用镜像轨迹",
        )
    )

    # 获取配置
    csv_file = LaunchConfiguration("csv_file")
    csv_file_mirror = LaunchConfiguration("csv_file_mirror")
    cartesian_speed = LaunchConfiguration("cartesian_speed")
    use_mirror = LaunchConfiguration("use_mirror")

    # 配置文件路径
    config_file = PathJoinSubstitution(
        [FindPackageShare("chery_paint_bring_up"), "config", "paint_config.yaml"]
    )

    # pytrees_node 节点
    pytrees_node = Node(
        package="chery_paint_ros2",
        executable="pytrees_node",
        name="pytrees_node",
        output="screen",
        parameters=[
            config_file,
            {
                "trajectory.csv_file": csv_file,
                "trajectory.csv_file_mirror": csv_file_mirror,
                "trajectory.cartesian_speed": cartesian_speed,
                "trajectory.use_mirror": use_mirror,
            },
        ],
    )

    return LaunchDescription(
        declared_arguments + [pytrees_node]
    )
