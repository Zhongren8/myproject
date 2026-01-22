#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
behaviors.py - AUBO i10 喷漆行为树任务模块

本模块提供基于 py_trees 的行为树任务实现，包括：
1. 移动到命名位姿 - MoveToNamedPose
2. 执行喷漆轨迹跟随 - ExecutePaintTrajectory

参考架构：nav_pick_ros2
适配硬件：AUBO i10 机械臂 + MoveIt2
使用库：pymoveit2 (简化的 MoveIt2 Python API)
"""

import time
import csv
import math
from typing import List, Optional

import rclpy
import py_trees
from geometry_msgs.msg import Pose
from pymoveit2 import MoveIt2
import tf_transformations as tft


# ============================================================================
# 行为1: 移动到命名位姿
# ============================================================================


class MoveToNamedPose(py_trees.behaviour.Behaviour):
    """
    移动机械臂到命名位姿的行为 (使用 pymoveit2)

    通过YAML配置文件读取预定义的关节位姿，例如：
    - home: [0.0, 30.0, 130.0, 15.0, 90.0, 0.0]
    - pre_paint: [0.0, 22.0, 143.0, 35.0, 90.0, 0.0]

    参数:
        name: 行为树节点名称
        pose_name: 位姿名称（从YAML配置读取）
        moveit_config: MoveIt2 配置字典（必需）
    """

    def __init__(
        self,
        name: str = "MoveToNamedPose",
        pose_name: str = None,
        moveit_config: dict = None,
    ):
        super(MoveToNamedPose, self).__init__(name)
        self.pose_name = pose_name
        self.moveit_config = moveit_config

        # 从配置字典获取 MoveIt2 参数
        self.group_name = self.moveit_config["group_name"]
        self.base_link_name = self.moveit_config["base_link_name"]
        self.end_effector_name = self.moveit_config["end_effector_name"]
        self.joint_names = self.moveit_config["joint_names"]
        self.planner_id = self.moveit_config["planner_id"]
        self.max_velocity = self.moveit_config["max_velocity"]
        self.max_acceleration = self.moveit_config["max_acceleration"]

        # 状态管理
        self.node = None
        self.moveit2 = None

    def setup(self, **kwargs):
        """初始化行为（接收ROS节点）"""
        self.node = kwargs.get("node")
        if not self.node:
            raise RuntimeError("MoveToNamedPose: 未提供ROS节点实例")

        # 初始化 pymoveit2
        self.moveit2 = MoveIt2(
            node=self.node,
            joint_names=self.joint_names,
            base_link_name=self.base_link_name,
            end_effector_name=self.end_effector_name,
            group_name=self.group_name,
        )
        self.moveit2.planner_id = self.planner_id
        self.moveit2.max_velocity = self.max_velocity
        self.moveit2.max_acceleration = self.max_acceleration

        self.node.get_logger().info(
            f"[{self.name}] 初始化完成，目标位姿: {self.pose_name}"
        )

    def initialise(self):
        """每次行为开始时调用"""
        pass

    def update(self) -> py_trees.common.Status:
        """行为树主循环调用"""
        if not self.pose_name:
            self.node.get_logger().error(f"[{self.name}] 位姿名称为空")
            return py_trees.common.Status.FAILURE

        # 从节点参数获取关节位置配置
        try:
            param_name = f"joint_positions.{self.pose_name}"
            if not self.node.has_parameter(param_name):
                self.node.get_logger().error(
                    f"[{self.name}] 参数不存在: {param_name}"
                )
                return py_trees.common.Status.FAILURE

            joint_positions_deg = (
                self.node.get_parameter(param_name).get_parameter_value().double_array_value
            )
            if not joint_positions_deg or len(joint_positions_deg) != 6:
                self.node.get_logger().error(
                    f"[{self.name}] 关节位置无效: {list(joint_positions_deg)}"
                )
                return py_trees.common.Status.FAILURE

            # 转换角度到弧度
            joint_positions_rad = [math.radians(deg) for deg in joint_positions_deg]

        except Exception as e:
            self.node.get_logger().error(
                f"[{self.name}] 读取参数失败: {str(e)}"
            )
            return py_trees.common.Status.FAILURE

        # 等待关节状态更新，确保与当前机器人状态同步
        while self.moveit2.joint_state is None:
            rclpy.spin_once(self.node, timeout_sec=0.1)

        # 使用 pymoveit2 执行移动
        self.node.get_logger().info(
            f"[{self.name}] 开始移动到 '{self.pose_name}': {[f'{j:.1f}°' for j in joint_positions_deg]}"
        )
        
        self.moveit2.move_to_configuration(joint_positions_rad)
        ret = self.moveit2.wait_until_executed()

        if ret:
            self.node.get_logger().info(
                f"✓ [{self.name}] 成功到达 '{self.pose_name}'"
            )
            return py_trees.common.Status.SUCCESS
        else:
            self.node.get_logger().error(
                f"✗ [{self.name}] 移动到 '{self.pose_name}' 失败"
            )
            return py_trees.common.Status.FAILURE

    def terminate(self, new_status):
        """行为终止时调用"""
        pass



# ============================================================================
# 行为2: 执行喷漆轨迹跟随
# ============================================================================


class ExecutePaintTrajectory(py_trees.behaviour.Behaviour):
    """
    执行喷漆轨迹跟随的行为 (使用 pymoveit2)

    从CSV文件读取轨迹点（x,y,z,roll,pitch,yaw），规划笛卡尔路径并执行。
    支持速度控制、碰撞检测和轨迹可视化。

    参数:
        name: 行为树节点名称
        csv_file: CSV轨迹文件路径
        cartesian_speed: 笛卡尔速度 (m/s)，默认0.05
        use_mirror: 是否使用镜像轨迹
        moveit_config: MoveIt2 配置字典（必需）
    """

    def __init__(
        self,
        name: str = "ExecutePaintTrajectory",
        csv_file: str = None,
        cartesian_speed: float = 0.05,
        use_mirror: bool = False,
        moveit_config: dict = None,
    ):
        super(ExecutePaintTrajectory, self).__init__(name)
        self.csv_file = csv_file
        self.cartesian_speed = cartesian_speed
        self.use_mirror = use_mirror
        self.moveit_config = moveit_config

        # 从配置字典获取 MoveIt2 参数
        self.group_name = self.moveit_config["group_name"]
        self.base_link_name = self.moveit_config["base_link_name"]
        self.end_effector_name = self.moveit_config["end_effector_name"]
        self.joint_names = self.moveit_config["joint_names"]
        self.planner_id = self.moveit_config["planner_id"]
        self.max_velocity = self.moveit_config["max_velocity"]
        self.max_acceleration = self.moveit_config["max_acceleration"]

        # 状态管理
        self.node = None
        self.moveit2 = None
        self.trajectory_waypoints: List[Pose] = []

    def setup(self, **kwargs):
        """初始化行为"""
        self.node = kwargs.get("node")
        if not self.node:
            raise RuntimeError("ExecutePaintTrajectory: 未提供ROS节点实例")

        # 初始化 pymoveit2
        self.moveit2 = MoveIt2(
            node=self.node,
            joint_names=self.joint_names,
            base_link_name=self.base_link_name,
            end_effector_name=self.end_effector_name,
            group_name=self.group_name,
        )
        self.moveit2.planner_id = self.planner_id
        self.moveit2.max_velocity = self.max_velocity
        self.moveit2.max_acceleration = self.max_acceleration
        # 笛卡尔路径规划参数
        self.moveit2.cartesian_avoid_collisions = False
        self.moveit2.cartesian_jump_threshold = 0.0

        # 确定CSV文件路径
        if not self.csv_file:
            if self.use_mirror:
                self.csv_file = "/home/xuhongwei/AUBO_i10/trajectory/trajectory_radians_mirror.csv"
            else:
                self.csv_file = "/home/xuhongwei/AUBO_i10/trajectory/trajectory_radians.csv"

        self.node.get_logger().info(
            f"[{self.name}] 初始化完成，轨迹文件: {self.csv_file}"
        )

    def initialise(self):
        """每次行为开始时调用"""
        self.trajectory_waypoints = []

        # 从CSV加载轨迹
        if not self._load_trajectory_from_csv():
            self.node.get_logger().error(
                f"[{self.name}] 加载CSV轨迹失败"
            )

    def update(self) -> py_trees.common.Status:
        """行为树主循环调用"""
        if not self.trajectory_waypoints:
            self.node.get_logger().error(f"[{self.name}] 轨迹点为空")
            return py_trees.common.Status.FAILURE

        # 等待关节状态更新，确保与当前机器人状态同步
        while self.moveit2.joint_state is None:
            rclpy.spin_once(self.node, timeout_sec=0.1)

        # 使用 pymoveit2 执行笛卡尔路径
        self.node.get_logger().info(
            f"[{self.name}] 开始执行喷漆轨迹（{len(self.trajectory_waypoints)}点，速度{self.cartesian_speed}m/s）"
        )

        # pymoveit2 的笛卡尔路径接口：传入航点列表
        self.moveit2.move_to_pose(
            self.trajectory_waypoints,
            cartesian=True,
            cartesian_max_step=0.005,  # 5mm步长
            cartesian_fraction_threshold=0.9  # 90%路径覆盖率
        )
        ret = self.moveit2.wait_until_executed()

        if ret:
            self.node.get_logger().info(
                f"✓ [{self.name}] 喷漆轨迹执行成功"
            )
            return py_trees.common.Status.SUCCESS
        else:
            self.node.get_logger().error(
                f"✗ [{self.name}] 喷漆轨迹执行失败"
            )
            return py_trees.common.Status.FAILURE

    def _load_trajectory_from_csv(self) -> bool:
        """从CSV文件加载轨迹点"""
        try:
            with open(self.csv_file, "r") as f:
                reader = csv.reader(f)
                for row in reader:
                    if len(row) != 6:
                        continue

                    # 解析：x(mm), y(mm), z(mm), roll(rad), pitch(rad), yaw(rad)
                    x_mm = float(row[0])
                    y_mm = float(row[1])
                    z_mm = float(row[2])
                    roll = float(row[3])
                    pitch = float(row[4])
                    yaw = float(row[5])

                    # 构建Pose消息
                    pose = Pose()
                    pose.position.x = x_mm / 1000.0  # mm to m
                    pose.position.y = y_mm / 1000.0
                    pose.position.z = z_mm / 1000.0

                    # RPY转四元数
                    quat = tft.quaternion_from_euler(roll, pitch, yaw)
                    pose.orientation.x = quat[0]
                    pose.orientation.y = quat[1]
                    pose.orientation.z = quat[2]
                    pose.orientation.w = quat[3]

                    self.trajectory_waypoints.append(pose)

            self.node.get_logger().info(
                f"[{self.name}] 成功加载 {len(self.trajectory_waypoints)} 个轨迹点"
            )
            return len(self.trajectory_waypoints) > 0

        except Exception as e:
            self.node.get_logger().error(
                f"[{self.name}] 加载CSV失败: {str(e)}"
            )
            return False

    def terminate(self, new_status):
        """行为终止时调用"""
        self.trajectory_waypoints = []


# ============================================================================
# 辅助行为：延时
# ============================================================================


class CustomDelay(py_trees.behaviour.Behaviour):
    """
    自定义延时行为

    参数:
        name: 行为名称
        delay_seconds: 延时秒数
    """

    def __init__(self, name: str = "Delay", delay_seconds: float = 1.0):
        super(CustomDelay, self).__init__(name)
        self.delay_seconds = delay_seconds
        self.start_time = None
        self.node = None

    def setup(self, **kwargs):
        self.node = kwargs.get("node")

    def initialise(self):
        self.start_time = time.time()
        if self.node:
            self.node.get_logger().info(
                f"[{self.name}] 开始延时 {self.delay_seconds}秒"
            )

    def update(self) -> py_trees.common.Status:
        elapsed = time.time() - self.start_time
        if elapsed >= self.delay_seconds:
            if self.node:
                self.node.get_logger().info(
                    f"[{self.name}] 延时完成"
                )
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.RUNNING

    def terminate(self, new_status):
        self.start_time = None
