#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
场景轨迹记录节点独立启动文件

用于手动启动和调试 scene_trajectory_node
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os
import yaml


def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_file_path, "r") as file:
            return yaml.safe_load(file)
    except EnvironmentError:
        return None


def generate_launch_description():
    # 加载系统配置文件
    system_config = load_yaml("chery_paint_bring_up", "config/system_config.yaml")
    
    # 加载轨迹记录配置
    scene_trajectory_config = {}
    if system_config:
        scene_trajectory_config = system_config.get("/**", {}).get("ros__parameters", {}).get("scene_trajectory", {})
    
    trajectory_record_frame_default = scene_trajectory_config.get("trajectory_record_frame", "gripper_top")
    recording_rate_default = scene_trajectory_config.get("recording_rate", 50.0)
    
    # 声明启动参数
    declared_arguments = []
    
    declared_arguments.append(
        DeclareLaunchArgument(
            "trajectory_record_frame",
            default_value=trajectory_record_frame_default,
            description="记录轨迹的坐标系",
        )
    )
    
    declared_arguments.append(
        DeclareLaunchArgument(
            "recording_rate",
            default_value=str(recording_rate_default),
            description="轨迹记录频率（Hz）",
        )
    )
    
    # 获取参数
    trajectory_record_frame = LaunchConfiguration("trajectory_record_frame")
    recording_rate = LaunchConfiguration("recording_rate")
    
    # 轨迹保存节点
    system_config_file = PathJoinSubstitution(
        [FindPackageShare("chery_paint_bring_up"), "config", "system_config.yaml"]
    )
    trajectory_saver_node = Node(
        package="chery_paint_ros2",
        executable="trajectory_saver_node",
        name="trajectory_saver_node",
        output="screen",
        parameters=[system_config_file],
    )
    
    # 场景设置与轨迹记录节点
    scene_trajectory_node = Node(
        package="chery_paint_ros2",
        executable="scene_trajectory_node",
        name="scene_trajectory_node",
        output="screen",
        parameters=[{
            "trajectory_record_frame": trajectory_record_frame,
            "recording_rate": recording_rate,
        }],
    )
    
    nodes_to_start = [
        trajectory_saver_node,
        scene_trajectory_node,
    ]
    
    return LaunchDescription(declared_arguments + nodes_to_start)
