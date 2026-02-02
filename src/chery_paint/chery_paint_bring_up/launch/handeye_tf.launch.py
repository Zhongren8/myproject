#!/usr/bin/env python3
"""
手眼标定TF发布 Launch文件
用于独立发布相机到末端执行器的静态TF变换
方便调试手眼标定参数，无需重启整个系统
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import yaml


def load_yaml(package_name, file_path):
    """加载YAML文件"""
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    
    try:
        with open(absolute_file_path, 'r') as file:
            return yaml.safe_load(file)
    except EnvironmentError:
        return None


def generate_launch_description():
    # 加载手眼标定结果
    handeye_config = load_yaml("chery_paint_bring_up", "config/handeye_result.yaml")
    
    # 获取手眼标定参数
    transform = {}
    camera_frame = "mechmind_camera"
    ee_frame = "wrist3_Link"
    
    if handeye_config:
        calib = handeye_config.get("handeye_calibration", {})
        transform = calib.get("transform", {})
        frames = calib.get("frames", {})
        camera_frame = frames.get("camera_frame", "mechmind_camera")
        ee_frame = frames.get("end_effector_frame", "wrist3_Link")
    
    # 获取平移和旋转参数
    translation = transform.get("translation", {"x": 0, "y": 0, "z": 0})
    rotation = transform.get("rotation", {"x": 0, "y": 0, "z": 0, "w": 1})
    
    print("=" * 60)
    print("手眼标定TF参数:")
    print(f"  父坐标系: {ee_frame}")
    print(f"  子坐标系: {camera_frame}")
    print(f"  平移: x={translation.get('x', 0):.6f}, y={translation.get('y', 0):.6f}, z={translation.get('z', 0):.6f}")
    print(f"  旋转: x={rotation.get('x', 0):.6f}, y={rotation.get('y', 0):.6f}, z={rotation.get('z', 0):.6f}, w={rotation.get('w', 1):.6f}")
    print("=" * 60)
    
    # TF 静态变换：相机坐标系到末端执行器坐标系
    camera_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="handeye_tf_publisher",
        output="screen",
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
    )

    return LaunchDescription([
        camera_tf_node,
    ])
