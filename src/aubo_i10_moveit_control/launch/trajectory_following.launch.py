#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
AUBO i10 笛卡尔空间轨迹跟随演示启动文件

【功能说明】
本启动文件用于启动轨迹跟随节点，演示机械臂沿椭圆弧运动

【使用方法】
终端1: 启动MoveIt仿真环境
  ros2 launch aubo_i10_moveit_control aubo_moveit_sim.launch.py aubo_type:=aubo_i10

终端2: 启动轨迹跟随节点
  ros2 launch aubo_i10_moveit_control trajectory_following.launch.py

或指定机器人型号:
  ros2 launch aubo_i10_moveit_control trajectory_following.launch.py aubo_type:=aubo_i10

【参数说明】
- aubo_type: 机器人型号（默认: aubo_i10）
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
    """加载YAML配置文件"""
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_file_path, "r") as file:
            return yaml.safe_load(file)
    except EnvironmentError:
        return None


def generate_launch_description():
    # ====================================================================
    # 声明启动参数
    # ====================================================================
    declared_arguments = []

    declared_arguments.append(
        DeclareLaunchArgument(
            "aubo_type",
            default_value="aubo_i10",
            description="机器人型号 (aubo_i5, aubo_i10, aubo_i20等)",
        )
    )

    aubo_type = LaunchConfiguration("aubo_type")

    # ====================================================================
    # Robot Description (URDF)
    # ====================================================================
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [
                    FindPackageShare("aubo_description"),
                    "urdf/xacro/inc/",
                    "aubo_ros2.xacro",
                ]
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

    # ====================================================================
    # Robot Description Semantic (SRDF)
    # ====================================================================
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
        "robot_description_semantic": ParameterValue(
            robot_description_semantic_content, value_type=str
        )
    }

    # ====================================================================
    # Kinematics Configuration
    # ====================================================================
    kinematics_yaml = load_yaml("aubo_moveit_config", "config/kinematics.yaml")

    # ====================================================================
    # Joint Limits Configuration
    # ====================================================================
    joint_limits_yaml = {
        "robot_description_planning": load_yaml(
            "aubo_moveit_config", "config/joint_limits.yaml"
        )
    }

    # ====================================================================
    # 启动轨迹跟随节点
    # ====================================================================
    trajectory_following_node = Node(
        package="aubo_i10_moveit_control",
        executable="trajectory_following",
        name="trajectory_following_node",
        output="screen",
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            joint_limits_yaml,
        ],
    )

    # ====================================================================
    # 组合所有节点
    # ====================================================================
    nodes_to_start = [trajectory_following_node]

    return LaunchDescription(declared_arguments + nodes_to_start)
