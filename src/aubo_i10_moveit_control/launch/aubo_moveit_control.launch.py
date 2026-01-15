#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
AUBO i10 MoveIt2实体机械臂完整启动文件

本文件合并了ROS2 Control和MoveIt2的启动，提供一键启动完整控制环境。

【功能】
- 启动ROS2 Control节点（连接实体机械臂）
- 启动Joint State Broadcaster
- 启动Joint Trajectory Controller
- 启动Robot State Publisher
- 启动MoveGroup规划服务
- 启动RViz可视化

【使用方法】
终端1: 启动完整控制环境（默认aubo_i10，IP已硬编码为192.168.1.60）
  ros2 launch aubo_i10_moveit_control aubo_moveit_control.launch.py

终端2: 启动控制节点
  ros2 launch aubo_i10_moveit_control basic_control.launch.py        # 基础控制演示
  ros2 launch aubo_i10_moveit_control trajectory_following.launch.py # 轨迹跟随演示

【参数】
- aubo_type: 机器人型号（默认: aubo_i10，可选: aubo_i5, aubo_i20等）
- use_fake_hardware: 使用虚拟硬件（默认: false，实体机械臂模式）
- robot_ip: 实体机器人IP地址（默认: 192.168.1.60，已硬编码）
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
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
    # 声明参数
    declared_arguments = []

    declared_arguments.append(
        DeclareLaunchArgument(
            "aubo_type",
            default_value="aubo_i10",
            description="机器人型号",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "use_fake_hardware",
            default_value="false",
            description="使用虚拟硬件进行仿真（false表示连接实体机械臂）",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "robot_ip",
            default_value="192.168.1.60",
            description="实体机器人IP地址（已硬编码为192.168.1.60）",
        )
    )

    # 获取参数
    aubo_type = LaunchConfiguration("aubo_type")
    use_fake_hardware = LaunchConfiguration("use_fake_hardware")
    robot_ip = LaunchConfiguration("robot_ip")

    # ============ 第一部分：ROS2 Control ============

    # Robot Description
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
            "use_fake_hardware:=",
            use_fake_hardware,
            " ",
            "fake_sensor_commands:=false",
            " ",
            "robot_ip:=",
            robot_ip,
            " ",
            "aubo_type:=",
            aubo_type,
            " ",
        ]
    )
    robot_description = {"robot_description": robot_description_content}

    # Robot controllers
    robot_controllers = PathJoinSubstitution(
        [FindPackageShare("aubo_ros2_driver"), "config", "aubo_controllers.yaml"]
    )

    # ROS2 Control Node
    control_node = Node(
        package="aubo_ros2_driver",
        executable="aubo_ros2_control_node",
        parameters=[robot_description, robot_controllers],
        output="both",
    )

    # Robot State Publisher
    robot_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[robot_description],
    )

    # Joint State Broadcaster (延迟启动，等待control_node就绪)
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",  # 增加超时时间到60秒
        ],
    )

    # Joint Trajectory Controller (延迟启动，等待control_node就绪)
    joint_trajectory_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_trajectory_controller",
            "-c",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",  # 增加超时时间到60秒
        ],
    )

    # ============ 第二部分：MoveIt2 ============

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

    # Planning Pipeline
    ompl_planning_pipeline_config = {
        "move_group": {
            "planning_plugin": "ompl_interface/OMPLPlanner",
            "request_adapters": """default_planner_request_adapters/AddTimeOptimalParameterization default_planner_request_adapters/ResolveConstraintFrames default_planner_request_adapters/FixWorkspaceBounds default_planner_request_adapters/FixStartStateBounds default_planner_request_adapters/FixStartStateCollision default_planner_request_adapters/FixStartStatePathConstraints""",
            "start_state_max_bounds_error": 0.1,
            "sample_duration": 0.005,
        }
    }
    ompl_planning_yaml = load_yaml("aubo_moveit_config", "config/ompl_planning.yaml")
    ompl_planning_pipeline_config["move_group"].update(ompl_planning_yaml)

    # Trajectory Execution
    moveit_simple_controllers_yaml = load_yaml(
        "aubo_moveit_config", "config/moveit_controllers.yaml"
    )
    moveit_controllers = {
        "moveit_simple_controller_manager": moveit_simple_controllers_yaml,
        "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager",
    }

    trajectory_execution = {
        "moveit_manage_controllers": False,
        "trajectory_execution.allowed_execution_duration_scaling": 1.2,
        "trajectory_execution.allowed_goal_duration_margin": 0.5,
        "trajectory_execution.allowed_start_tolerance": 0.01,
    }

    planning_scene_monitor_parameters = {
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
        "planning_scene_monitor_options": {
            "name": "planning_scene_monitor",
            "robot_description": "robot_description",
            "joint_state_topic": "/joint_states",
            "attached_collision_object_topic": "/move_group/planning_scene_monitor",
            "publish_planning_scene_topic": "/move_group/publish_planning_scene",
            "monitored_planning_scene_topic": "/move_group/monitored_planning_scene",
            "wait_for_initial_state_timeout": 60.0,  # 增加到60秒，确保等待joint_states
        },
    }

    # MoveGroup Node
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            ompl_planning_pipeline_config,
            trajectory_execution,
            moveit_controllers,
            planning_scene_monitor_parameters,
            joint_limits_yaml,
        ],
    )

    # RViz with MoveIt
    rviz_config_file = PathJoinSubstitution(
        [FindPackageShare("aubo_moveit_config"), "config", "view_robot.rviz"]
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
        parameters=[
            robot_description,
            robot_description_semantic,
            ompl_planning_pipeline_config,
            kinematics_yaml,
            joint_limits_yaml,
        ],
    )

    # Static TF
    static_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_transform_publisher",
        output="log",
        arguments=["0.0", "0.0", "0.0", "0.0", "0.0", "0.0", "world", "base_link"],
    )

    # 场景设置节点（添加障碍物）
    scene_setup_node = Node(
        package="aubo_i10_moveit_control",
        executable="scene_setup_node",
        name="scene_setup_node",
        output="screen",
    )

    # 延迟启动控制器spawners（给control_node足够的初始化时间）
    delayed_joint_state_broadcaster = TimerAction(
        period=12.0,  # control_node启动后12秒再spawn broadcaster（增加到12秒）
        actions=[joint_state_broadcaster_spawner],
    )

    # 在joint_state_broadcaster之后启动joint_trajectory_controller
    delayed_joint_trajectory_controller = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=joint_state_broadcaster_spawner,
            on_start=[
                TimerAction(
                    period=5.0,  # broadcaster启动后5秒（增加到5秒）
                    actions=[joint_trajectory_controller_spawner],
                )
            ],
        )
    )

    # 延迟启动MoveGroup（给控制器足够启动时间，确保joint_states已发布）
    delayed_move_group = TimerAction(
        period=30.0,  # 增加到30秒：control_node(0s) -> broadcaster(12s) -> controller(17s) -> movegroup(30s)
        actions=[move_group_node],
    )

    # 当MoveGroup启动后，再启动场景设置（事件驱动）
    scene_setup_after_move_group = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=move_group_node,
            on_start=[
                TimerAction(
                    period=8.0,  # MoveGroup启动后8秒（增加等待时间，确保MoveGroup完全就绪）
                    actions=[scene_setup_node],
                )
            ],
        )
    )

    # 当MoveGroup启动后，再启动RViz
    rviz_after_move_group = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=move_group_node,
            on_start=[
                TimerAction(
                    period=5.0,  # MoveGroup启动后5秒（增加等待时间）
                    actions=[rviz_node],
                )
            ],
        )
    )

    nodes_to_start = [
        # ROS2 Control相关（按顺序启动）
        control_node,                           # 0s: 立即启动
        robot_state_pub_node,                   # 0s: 立即启动
        static_tf_node,                         # 0s: 立即启动
        # 控制器（延迟启动，等待control_node就绪）
        delayed_joint_state_broadcaster,        # 12s: 等待control_node初始化（增加到12秒）
        delayed_joint_trajectory_controller,    # 17s: 等待broadcaster就绪
        # MoveIt2相关（延迟启动，确保控制器已就绪）
        delayed_move_group,                     # 30s: 确保joint_states已发布（增加到30秒）
        # 事件驱动启动（在MoveGroup启动后）
        scene_setup_after_move_group,           # 38s: MoveGroup完全就绪后
        rviz_after_move_group,                  # 35s: MoveGroup基本就绪后
    ]

    return LaunchDescription(declared_arguments + nodes_to_start)
