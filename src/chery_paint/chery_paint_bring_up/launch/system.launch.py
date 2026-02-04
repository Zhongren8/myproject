#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
AUBO i10 MoveIt2实体机械臂完整启动文件 - 奇瑞喷漆项目

本文件合并了ROS2 Control和MoveIt2的启动，提供一键启动完整控制环境。

【功能】
- 启动ROS2 Control节点（连接实体机械臂）
- 启动Joint State Broadcaster
- 启动Joint Trajectory Controller
- 启动Robot State Publisher
- 启动MoveGroup规划服务
- 启动RViz可视化
- 启动场景设置（障碍物）
- 启动Mech-Eye 3D相机节点
- 发布手眼标定TF变换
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
import launch.conditions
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
    if system_config is None:
        robot_ip_default = "192.168.3.60"  # 备用默认值
    else:
        robot_ip_default = system_config.get("/**", {}).get("ros__parameters", {}).get("system", {}).get("robot_ip", "192.168.3.60")
    
    # 加载相机配置
    camera_config = {}
    if system_config:
        camera_config = system_config.get("/**", {}).get("ros__parameters", {}).get("camera", {})
    
    camera_ip_default = camera_config.get("camera_ip", "192.168.3.203")
    save_file_default = camera_config.get("save_file", False)
    use_external_intri_default = camera_config.get("use_external_intri", False)
    fx_default = camera_config.get("fx", 0.0)
    fy_default = camera_config.get("fy", 0.0)
    cx_default = camera_config.get("cx", 0.0)
    cy_default = camera_config.get("cy", 0.0)
    
    # 加载轨迹记录配置
    scene_trajectory_config = {}
    if system_config:
        scene_trajectory_config = system_config.get("/**", {}).get("ros__parameters", {}).get("scene_trajectory", {})
    
    trajectory_record_frame_default = scene_trajectory_config.get("trajectory_record_frame", "ee_link")
    recording_rate_default = scene_trajectory_config.get("recording_rate", 50.0)
    
    # 加载轨迹保存配置
    trajectory_saver_config = {}
    if system_config:
        trajectory_saver_config = system_config.get("/**", {}).get("ros__parameters", {}).get("trajectory_saver", {})
    
    base_save_dir_default = trajectory_saver_config.get("base_save_dir", "/home/xuhongwei/AUBO_i10/trajectory")
    
    # 加载手眼标定结果
    handeye_config = load_yaml("chery_paint_bring_up", "config/handeye_result.yaml")
    
    # 获取手眼标定参数
    transform = {}
    camera_frame = "mechmind_camera"
    ee_frame = "ee_link"
    if handeye_config:
        calib = handeye_config.get("handeye_calibration", {})
        transform = calib.get("transform", {})
        frames = calib.get("frames", {})
        camera_frame = frames.get("camera_frame", "mechmind_camera")
        ee_frame = frames.get("end_effector_frame", "ee_link")
    
    # 加载TCP到夹爪标定结果
    tcp_gripper_config = load_yaml("chery_paint_bring_up", "config/tcp_to_gripper.yaml")
    
    # 获取TCP到夹爪标定参数
    gripper_transform = {}
    tcp_frame = "wrist3_Link"
    gripper_frame = "gripper_top"
    if tcp_gripper_config:
        tcp_calib = tcp_gripper_config.get("tcp_to_gripper", {})
        gripper_transform = tcp_calib.get("transform", {})
        gripper_frames = tcp_calib.get("frames", {})
        tcp_frame = gripper_frames.get("tcp_frame", "wrist3_Link")
        gripper_frame = gripper_frames.get("gripper_frame", "gripper_top")
    
    # 声明启动参数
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
            default_value=robot_ip_default,
            description="实体机器人IP地址（从config/system_config.yaml读取）",
        )
    )
    
    declared_arguments.append(
        DeclareLaunchArgument(
            "camera_ip",
            default_value=camera_ip_default,
            description="Mech-Eye相机IP地址",
        )
    )
    
    declared_arguments.append(
        DeclareLaunchArgument(
            "enable_camera",
            default_value="true",
            description="是否启动相机节点",
        )
    )

    # 获取参数
    aubo_type = LaunchConfiguration("aubo_type")
    use_fake_hardware = LaunchConfiguration("use_fake_hardware")
    robot_ip = LaunchConfiguration("robot_ip")
    camera_ip = LaunchConfiguration("camera_ip")
    enable_camera = LaunchConfiguration("enable_camera")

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
    robot_description = {"robot_description": ParameterValue(robot_description_content, value_type=str)}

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
    
    # ============ 第三部分：Mech-Eye 3D相机 ============
    
    # 相机节点
    camera_node = Node(
        package="mecheye_ros_interface",
        executable="start",
        name="mechmind_camera",
        output="screen",
        parameters=[{
            "camera_ip": camera_ip,
            "save_file": save_file_default,
            "use_external_intri": use_external_intri_default,
            "fx": fx_default,
            "fy": fy_default,
            "u": cx_default,
            "v": cy_default,
        }],
        condition=launch.conditions.IfCondition(enable_camera),
    )
    
    # TF 静态变换：相机坐标系到末端执行器坐标系（使用手眼标定结果）
    # Eye-in-Hand: 相机安装在机器人末端，相机坐标系相对于ee_link的变换
    translation = transform.get("translation", {"x": 0, "y": 0, "z": 0})
    rotation = transform.get("rotation", {"x": 0, "y": 0, "z": 0, "w": 1})
    
    camera_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="camera_to_ee_tf",
        arguments=[
            # 位置 (x, y, z)
            str(translation.get("x", 0)),
            str(translation.get("y", 0)),
            str(translation.get("z", 0)),
            # 旋转四元数 (qx, qy, qz, qw)
            str(rotation.get("x", 0)),
            str(rotation.get("y", 0)),
            str(rotation.get("z", 0)),
            str(rotation.get("w", 1)),
            # 父坐标系（末端执行器）-> 子坐标系（相机）
            ee_frame,
            camera_frame
        ],
        condition=launch.conditions.IfCondition(enable_camera),
    )
    
    # TF 静态变换：法兰坐标系到夹爪坐标系（使用TCP标定结果 + 工具偏移量）
    # TCP Offset: 夹爪相对于机器人法兰的变换
    gripper_translation = gripper_transform.get("translation", {"x": 0, "y": 0, "z": 0})
    gripper_rotation = gripper_transform.get("rotation", {"x": 0, "y": 0, "z": 0, "w": 1})
    
    # 获取工具偏移量（在标定数据基础上的额外偏移）
    tool_offset = {}
    if tcp_gripper_config:
        tool_offset = tcp_gripper_config.get("tcp_to_gripper", {}).get("tool_offset", {"x": 0, "y": 0, "z": 0})
    
    # 计算最终位置 = 标定位置 + 工具偏移量
    final_x = gripper_translation.get("x", 0) + tool_offset.get("x", 0)
    final_y = gripper_translation.get("y", 0) + tool_offset.get("y", 0)
    final_z = gripper_translation.get("z", 0) + tool_offset.get("z", 0)
    
    gripper_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="tcp_to_gripper_tf",
        arguments=[
            # 位置 (x, y, z) = 标定数据 + 工具偏移量
            str(final_x),
            str(final_y),
            str(final_z),
            # 旋转四元数 (qx, qy, qz, qw) - 使用标定数据的旋转
            str(gripper_rotation.get("x", 0)),
            str(gripper_rotation.get("y", 0)),
            str(gripper_rotation.get("z", 0)),
            str(gripper_rotation.get("w", 1)),
            # 父坐标系（法兰）-> 子坐标系（夹爪）
            tcp_frame,
            gripper_frame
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

    # 场景设置与轨迹记录节点
    scene_trajectory_node = Node(
        package="chery_paint_ros2",
        executable="scene_trajectory_node",
        name="scene_trajectory_node",
        output="screen",
        parameters=[{
            "trajectory_record_frame": trajectory_record_frame_default,
            "recording_rate": recording_rate_default,
        }],
    )

    # 轨迹保存节点
    trajectory_saver_node = Node(
        package="chery_paint_ros2",
        executable="trajectory_saver_node",
        name="trajectory_saver_node",
        output="screen",
        parameters=[{
            "base_save_dir": base_save_dir_default,
        }],
    )

    # 点云和轨迹持续发布节点
    point_cloud_trajectory_pub_node = Node(
        package="chery_paint_ros2",
        executable="point_cloud_trajectory_pub_node",
        name="point_cloud_trajectory_publisher",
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

    # 当MoveGroup启动后，再启动场景与轨迹节点（事件驱动）
    scene_trajectory_after_move_group = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=move_group_node,
            on_start=[
                TimerAction(
                    period=8.0,  # MoveGroup启动后8秒（增加等待时间，确保MoveGroup完全就绪）
                    actions=[scene_trajectory_node],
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
        # TF相关（立即启动）
        gripper_tf_node,                        # 0s: 立即发布TCP到夹爪TF
        camera_node,                            # 0s: 立即启动相机
        camera_tf_node,                         # 0s: 立即发布手眼标定TF
        # 点云和轨迹发布节点（立即启动）
        point_cloud_trajectory_pub_node,        # 0s: 立即启动，等待服务调用
        trajectory_saver_node,                  # 0s: 立即启动轨迹保存服务
        # 控制器（延迟启动，等待control_node就绪）
        delayed_joint_state_broadcaster,        # 12s: 等待control_node初始化（增加到12秒）
        delayed_joint_trajectory_controller,    # 17s: 等待broadcaster就绪
        # MoveIt2相关（延迟启动，确保控制器已就绪）
        delayed_move_group,                     # 30s: 确保joint_states已发布（增加到30秒）
        # 事件驱动启动（在MoveGroup启动后）
        scene_trajectory_after_move_group,      # 38s: MoveGroup完全就绪后
        rviz_after_move_group,                  # 35s: MoveGroup基本就绪后
    ]

    return LaunchDescription(declared_arguments + nodes_to_start)
