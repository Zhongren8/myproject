#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Mech-Eye 相机测试启动文件

独立测试相机功能，包含：
1. Mech-Eye 官方ROS驱动节点
2. 相机自动拍照节点（5Hz）
3. 手眼标定TF发布

使用方法：
    ros2 launch chery_paint_bring_up camera_test.launch.py
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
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
    # 加载系统配置
    system_config = load_yaml("chery_paint_bring_up", "config/system_config.yaml")
    
    # 获取相机配置
    camera_config = {}
    camera_capture_config = {}
    if system_config:
        params = system_config.get("/**", {}).get("ros__parameters", {})
        camera_config = params.get("camera", {})
        camera_capture_config = params.get("camera_capture", {})
    
    camera_ip_default = camera_config.get("camera_ip", "192.168.3.203")
    save_file_default = camera_config.get("save_file", False)
    use_external_intri_default = camera_config.get("use_external_intri", False)
    fx_default = camera_config.get("fx", 0.0)
    fy_default = camera_config.get("fy", 0.0)
    cx_default = camera_config.get("cx", 0.0)
    cy_default = camera_config.get("cy", 0.0)
    
    # 获取拍照节点配置
    max_rate_default = str(camera_capture_config.get("max_rate", 10.0))
    enable_color_default = "true" if camera_capture_config.get("enable_color_image", True) else "false"
    enable_depth_default = "true" if camera_capture_config.get("enable_depth_map", True) else "false"
    enable_point_cloud_default = "true" if camera_capture_config.get("enable_textured_point_cloud", True) else "false"
    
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
    
    # 声明启动参数
    declared_arguments = [
        DeclareLaunchArgument(
            "camera_ip",
            default_value=camera_ip_default,
            description="Mech-Eye相机IP地址"
        ),
        DeclareLaunchArgument(
            "max_rate",
            default_value=max_rate_default,
            description="相机最高拍照频率（Hz），阻塞式循环调用"
        ),
        DeclareLaunchArgument(
            "enable_color_image",
            default_value=enable_color_default,
            description="是否采集彩色图像"
        ),
        DeclareLaunchArgument(
            "enable_depth_map",
            default_value=enable_depth_default,
            description="是否采集深度图"
        ),
        DeclareLaunchArgument(
            "enable_textured_point_cloud",
            default_value=enable_point_cloud_default,
            description="是否采集纹理点云"
        ),
    ]
    
    # 获取启动配置
    camera_ip = LaunchConfiguration("camera_ip")
    max_rate = LaunchConfiguration("max_rate")
    enable_color_image = LaunchConfiguration("enable_color_image")
    enable_depth_map = LaunchConfiguration("enable_depth_map")
    enable_textured_point_cloud = LaunchConfiguration("enable_textured_point_cloud")
    
    # 1. Mech-Eye 相机驱动节点
    camera_driver_node = Node(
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
        }]
    )
    
    # 2. 相机自动拍照节点（阻塞式循环）
    camera_capture_node = Node(
        package="chery_paint_ros2",
        executable="camera_capture_node",
        name="camera_capture_node",
        output="screen",
        parameters=[{
            "max_rate": max_rate,
            "enable_color_image": enable_color_image,
            "enable_depth_map": enable_depth_map,
            "enable_textured_point_cloud": enable_textured_point_cloud,
        }]
    )
    
    # 3. TF 静态变换：相机坐标系到末端执行器坐标系（使用手眼标定结果）
    translation = transform.get("translation", {"x": 0, "y": 0, "z": 0})
    rotation = transform.get("rotation", {"x": 0, "y": 0, "z": 0, "w": 1})
    
    camera_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="camera_to_ee_tf",
        arguments=[
            str(translation.get("x", 0)),
            str(translation.get("y", 0)),
            str(translation.get("z", 0)),
            str(rotation.get("x", 0)),
            str(rotation.get("y", 0)),
            str(rotation.get("z", 0)),
            str(rotation.get("w", 1)),
            ee_frame,
            camera_frame
        ]
    )
    
    return LaunchDescription(
        declared_arguments + [
            camera_driver_node,
            camera_capture_node,
            camera_tf_node,
        ]
    )
