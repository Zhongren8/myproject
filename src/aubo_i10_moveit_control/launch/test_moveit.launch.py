#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="使用仿真时间",
        )
    )

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)]
    )


def launch_setup(context, *args, **kwargs):
    # 获取包路径
    aubo_i10_moveit_control_path = get_package_share_directory(
        "aubo_i10_moveit_control"
    )
    aubo_description_path = get_package_share_directory("aubo_description")

    # 加载URDF
    robot_description_path = os.path.join(
        aubo_description_path, "urdf", "aubo_i10.urdf"
    )
    with open(robot_description_path, "r") as file:
        robot_description_content = file.read()

    robot_description = {"robot_description": robot_description_content}

    # 加载SRDF
    robot_description_semantic_path = os.path.join(
        aubo_i10_moveit_control_path, "config", "aubo_i10.srdf"
    )
    with open(robot_description_semantic_path, "r") as file:
        robot_description_semantic_content = file.read()

    robot_description_semantic = {
        "robot_description_semantic": robot_description_semantic_content
    }

    # 运动学配置
    kinematics_yaml_path = os.path.join(
        aubo_i10_moveit_control_path, "config", "kinematics.yaml"
    )
    with open(kinematics_yaml_path, "r") as file:
        kinematics_yaml = file.read()

    robot_description_kinematics = {"robot_description_kinematics": kinematics_yaml}

    # OMPL规划配置
    ompl_planning_yaml_path = os.path.join(
        aubo_i10_moveit_control_path, "config", "ompl_planning.yaml"
    )

    # 关节限制配置
    joint_limits_yaml_path = os.path.join(
        aubo_i10_moveit_control_path, "config", "joint_limits.yaml"
    )

    # MoveIt控制器配置
    moveit_controllers_yaml_path = os.path.join(
        aubo_i10_moveit_control_path, "config", "moveit_controllers.yaml"
    )

    # ROS2控制器配置
    ros2_controllers_yaml_path = os.path.join(
        aubo_i10_moveit_control_path, "config", "ros2_controllers.yaml"
    )

    # 规划管道配置
    planning_pipelines_config = {
        "planning_pipelines": ["ompl"],
        "ompl": {
            "planning_plugin": "ompl_interface/OMPLPlanner",
        },
    }

    # Move Group参数
    move_group_params = [
        robot_description,
        robot_description_semantic,
        robot_description_kinematics,
        ompl_planning_yaml_path,
        joint_limits_yaml_path,
        planning_pipelines_config,
    ]

    # Robot State Publisher
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[robot_description],
    )

    # Joint State Publisher
    joint_state_publisher_node = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        parameters=[
            {"source_list": ["joint_trajectory_controller/joint_trajectory"]},
        ],
    )

    # Move Group节点
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        name="move_group",
        output="screen",
        parameters=move_group_params + [moveit_controllers_yaml_path],
    )

    # RViz2
    rviz_config_file = PathJoinSubstitution(
        [FindPackageShare("aubo_i10_moveit_control"), "config", "moveit.rviz"]
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config_file],
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            planning_pipelines_config,
        ],
    )

    # ROS2 Control节点
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, ros2_controllers_yaml_path],
        output="screen",
    )

    # 加载控制器
    load_joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
        ],
    )

    load_joint_trajectory_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_trajectory_controller",
            "--controller-manager",
            "/controller_manager",
        ],
    )

    # MoveIt测试运动节点 - 延迟启动
    moveit_test_motion_node = TimerAction(
        period=5.0,
        actions=[
            Node(
                package="aubo_i10_moveit_control",
                executable="moveit_test_motion",
                name="moveit_test_motion",
                output="screen",
                parameters=[
                    robot_description,
                    robot_description_semantic,
                    robot_description_kinematics,
                    planning_pipelines_config,
                ],
            )
        ],
    )

    nodes_to_start = [
        robot_state_publisher_node,
        joint_state_publisher_node,
        ros2_control_node,
        load_joint_state_broadcaster,
        load_joint_trajectory_controller,
        move_group_node,
        rviz_node,
        moveit_test_motion_node,
    ]

    return nodes_to_start
