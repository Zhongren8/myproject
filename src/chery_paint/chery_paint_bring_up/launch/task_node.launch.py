#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
task_node.launch.py - AUBO i10 喷漆任务行为树节点启动文件

启动喷漆行为树管理节点，提供基于行为树的喷漆任务控制。

【前置条件】
必须先启动机器人控制环境：
  ros2 launch chery_paint_bring_up system.launch.py

【使用方法】
终端1: 启动机器人控制环境
  ros2 launch chery_paint_bring_up system.launch.py

终端2: 启动喷漆行为树节点
  ros2 launch chery_paint_bring_up task_node.launch.py

终端3: 发送喷漆命令
  ros2 service call /pytrees_node/send_command chery_paint_msg/srv/SendCommand "{command: 'paint'}"
  ros2 service call /pytrees_node/send_command chery_paint_msg/srv/SendCommand "{command: 'paint_loop'}"
  ros2 service call /pytrees_node/send_command chery_paint_msg/srv/SendCommand "{command: 'reset'}"
  ros2 service call /pytrees_node/send_command chery_paint_msg/srv/SendCommand "{command: 'test'}"
  ros2 service call /pytrees_node/send_command chery_paint_msg/srv/SendCommand "{command: 'stop'}"

【命令说明】
- paint: 执行单次喷漆任务（预喷漆→轨迹跟随→回Home）
- paint_loop: 循环执行喷漆任务
- reset: 复位到Home位姿
- test: 执行位姿测试任务（Home→PrePaint→Safe→Home）
- stop: 停止当前任务
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    # 获取包路径
    pkg_chery_paint_bring_up = get_package_share_directory("chery_paint_bring_up")
    
    # 任务配置文件路径（从chery_paint_bring_up/config读取）
    config_file = os.path.join(pkg_chery_paint_bring_up, "config", "task_config.yaml")
    
    # 启动参数
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="是否使用仿真时间"
    )
    
    # 行为树节点
    pytrees_node = Node(
        package="chery_paint_ros2",
        executable="pytrees_node",
        name="pytrees_node",
        output="screen",
        parameters=[
            config_file,
            {"use_sim_time": LaunchConfiguration("use_sim_time")},
        ],
        emulate_tty=True,
    )
    
    return LaunchDescription([
        use_sim_time_arg,
        pytrees_node,
    ])
