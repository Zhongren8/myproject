#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
AUBO i10 MoveIt2控制节点启动文件

本启动文件启动我们的C++控制节点。

【推荐启动方式】

终端1: 启动完整仿真环境
  ros2 launch aubo_i10_moveit_control aubo_moveit_sim.launch.py aubo_type:=aubo_i10

终端2: 启动本控制节点
  ros2 launch aubo_i10_moveit_control demo.launch.py

【说明】
- 控制节点会自动连接到已启动的MoveGroup
- 需要robot_description和robot_description_semantic参数
- 这些参数由aubo_moveit_sim.launch.py提供
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue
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
    # 声明启动参数
    declared_arguments = []
    
    declared_arguments.append(
        DeclareLaunchArgument(
            "aubo_type",
            default_value="aubo_i10",
            description="机器人型号",
        )
    )

    aubo_type = LaunchConfiguration("aubo_type")

    # Robot Description (需要传递给控制节点)
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [FindPackageShare("aubo_description"), "urdf/xacro/inc/", "aubo_ros2.xacro"]
            ),
            " ",
            "prefix:=",
            '""',
            " ",
            "use_fake_hardware:=true",
            " ",
            "fake_sensor_commands:=false",
            " ",
            "robot_ip:=192.168.1.100",
            " ",
            "aubo_type:=",
            aubo_type,
            " ",
        ]
    )
    robot_description = {"robot_description": robot_description_content}

    # Robot Description Semantic (SRDF)
    robot_description_semantic_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [FindPackageShare("aubo_moveit_config"), "config", "aubo_robot.srdf"]
            ),
        ]
    )
    robot_description_semantic = {
        "robot_description_semantic": ParameterValue(robot_description_semantic_content, value_type=str)
    }

    # Kinematics
    kinematics_yaml = load_yaml("aubo_moveit_config", "config/kinematics.yaml")

    # Joint Limits
    joint_limits_yaml = {
        "robot_description_planning": load_yaml("aubo_moveit_config", "config/joint_limits.yaml")
    }

    # 启动我们的MoveIt控制节点
    moveit_control_node = Node(
        package="aubo_i10_moveit_control",
        executable="moveit_control_node",
        name="moveit_control_node",
        output="screen",
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            joint_limits_yaml,
        ],
    )

    # 启动测试运动节点
    moveit_test_motion_node = Node(
        package="aubo_i10_moveit_control",
        executable="moveit_test_motion",
        name="moveit_test_motion",
        output="screen",
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            joint_limits_yaml,
        ],
    )

    nodes_to_start = [moveit_control_node]

    return LaunchDescription(declared_arguments + nodes_to_start)
