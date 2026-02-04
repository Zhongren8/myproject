#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
bt_node.launch.py - AUBO i10 喷漆任务行为树节点启动文件

启动C++实现的喷漆行为树管理节点，提供基于BehaviorTree.CPP的喷漆任务控制。

【前置条件】
必须先启动机器人控制环境：
  ros2 launch chery_paint_bring_up system.launch.py

【使用方法】
终端1: 启动机器人控制环境
  ros2 launch chery_paint_bring_up system.launch.py

终端2: 启动喷漆行为树节点
  ros2 launch chery_paint_bring_up bt_node.launch.py

终端3: 发送喷漆命令
  ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand "{command: 'paint'}"
  ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand "{command: 'paint_loop'}"
  ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand "{command: 'reset'}"
  ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand "{command: 'test'}"
  ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand "{command: 'stop'}"

【命令说明】
- paint: 执行单次喷漆任务（预喷漆→轨迹跟随→回Home）
- paint_loop: 循环执行喷漆任务
- reset: 复位到Home位姿
- test: 执行位姿测试任务（Home→PrePaint→Safe→Home）
- stop: 停止当前任务

【轨迹服务】
轨迹服务节点会自动启动，提供 /get_paint_trajectory 服务。
轨迹名称在 paint_task.xml 中配置。
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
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
    # 获取配置文件路径
    config_dir = os.path.join(
        get_package_share_directory('chery_paint_bring_up'),
        'config'
    )
    task_config_file = os.path.join(config_dir, 'task_config.yaml')
    
    # 启动参数
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="是否使用仿真时间"
    )
    
    aubo_type_arg = DeclareLaunchArgument(
        "aubo_type",
        default_value="aubo_i10",
        description="机器人型号"
    )
    
    # 获取参数
    aubo_type = LaunchConfiguration("aubo_type")
    
    # Robot Description (URDF) - 从参数服务器获取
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
            "use_fake_hardware:=false",
            " ",
            "fake_sensor_commands:=false",
            " ",
            "robot_ip:=192.168.3.60",
            " ",
            "aubo_type:=",
            aubo_type,
            " ",
        ]
    )
    robot_description = {"robot_description": ParameterValue(robot_description_content, value_type=str)}
    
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
        "robot_description_semantic": ParameterValue(
            robot_description_semantic_content, value_type=str
        )
    }
    
    # Kinematics
    kinematics_yaml = load_yaml("aubo_moveit_config", "config/kinematics.yaml")
    
    # Joint Limits
    joint_limits_yaml = {
        "robot_description_planning": load_yaml(
            "aubo_moveit_config", "config/joint_limits.yaml"
        )
    }
    
    # 轨迹服务节点
    trajectory_server_node = Node(
        package="chery_paint_ros2",
        executable="trajectory_server_node",
        name="trajectory_server_node",
        output="screen",
        parameters=[
            task_config_file,
            {"use_sim_time": LaunchConfiguration("use_sim_time")},
        ],
        emulate_tty=True,
    )
    
    # C++行为树节点
    paint_bt_node = Node(
        package="chery_paint_ros2",
        executable="paint_bt_node",
        name="paint_bt_node",
        output="screen",
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            joint_limits_yaml,
            task_config_file,
            {"use_sim_time": LaunchConfiguration("use_sim_time")},
        ],
        emulate_tty=True,
    )
    
    return LaunchDescription([
        use_sim_time_arg,
        aubo_type_arg,
        # trajectory_server_node,
        paint_bt_node,
    ])
