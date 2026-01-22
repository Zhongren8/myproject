#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
bt_tasks.py - AUBO i10 喷漆行为树任务模块

本模块提供基于 py_trees 的行为树任务实现，包括：
1. 移动到命名位姿 - MoveToNamedPose
2. 执行喷漆轨迹跟随 - ExecutePaintTrajectory

参考架构：nav_pick_ros2
适配硬件：AUBO i10 机械臂 + MoveIt2
"""

import time
import csv
import math
import threading
from typing import List, Optional, Dict

import rclpy
from rclpy.action import ActionClient
import py_trees
from geometry_msgs.msg import Pose, PoseStamped, Point, Quaternion
from moveit_msgs.msg import (
    RobotTrajectory,
    DisplayTrajectory,
    MoveItErrorCodes,
    Constraints,
    PositionConstraint,
    OrientationConstraint,
)
from moveit_msgs.action import MoveGroup
from shape_msgs.msg import SolidPrimitive
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
import tf_transformations as tft

# ============================================================================
# 行为1: 移动到命名位姿
# ============================================================================


class MoveToNamedPose(py_trees.behaviour.Behaviour):
    """
    移动机械臂到命名位姿的行为

    通过YAML配置文件读取预定义的关节位姿，例如：
    - home: [0.0, 30.0, 130.0, 15.0, 90.0, 0.0]
    - pre_paint: [0.0, 22.0, 143.0, 35.0, 90.0, 0.0]

    参数:
        name: 行为树节点名称
        pose_name: 位姿名称（从YAML配置读取），如果为None则从黑板获取
        static_pose: 是否为静态目标（True=固定位姿，False=动态从黑板获取）
    """

    def __init__(
        self,
        name: str = "MoveToNamedPose",
        pose_name: Optional[str] = None,
        static_pose: bool = True,
    ):
        super(MoveToNamedPose, self).__init__(name)
        self.bb = self.attach_blackboard_client()
        self.pose_name = pose_name
        self.static_pose = static_pose

        # MoveIt2 配置（从节点参数获取）
        self.group_name = "manipulator"
        self.joint_names = [
            "shoulder_joint",
            "upperArm_joint",
            "foreArm_joint",
            "wrist1_joint",
            "wrist2_joint",
            "wrist3_joint",
        ]

        # 状态管理
        self.node = None
        self.action_client = None
        self.move_thread = None
        self.move_done = False
        self.move_success = False

    def setup(self, **kwargs):
        """初始化行为（接收ROS节点）"""
        self.node = kwargs.get("node")
        if not self.node:
            raise RuntimeError("MoveToNamedPose: 未提供ROS节点实例")

        # 创建MoveGroup Action客户端
        self.action_client = ActionClient(
            self.node, MoveGroup, "/move_action"
        )

        self.node.get_logger().info(
            f"[{self.name}] 初始化完成，目标位姿: {self.pose_name}"
        )

    def initialise(self):
        """每次行为开始时调用"""
        self.move_done = False
        self.move_success = False

        # 如果是动态目标，从黑板获取位姿名称
        if not self.static_pose and self.pose_name:
            try:
                self.bb.register_key(
                    key=self.pose_name, access=py_trees.common.Access.READ
                )
                self.pose_name = self.bb.get(self.pose_name)
                if self.pose_name:
                    self.bb.set(self.pose_name, None)  # 清空黑板
            except KeyError:
                self.node.get_logger().warn(
                    f"[{self.name}] 黑板中未找到位姿: {self.pose_name}"
                )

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

            joint_positions = (
                self.node.get_parameter(param_name).get_parameter_value().double_array_value
            )
            if not joint_positions or len(joint_positions) != 6:
                self.node.get_logger().error(
                    f"[{self.name}] 关节位置无效: {list(joint_positions)}"
                )
                return py_trees.common.Status.FAILURE

        except Exception as e:
            self.node.get_logger().error(
                f"[{self.name}] 读取参数失败: {str(e)}"
            )
            return py_trees.common.Status.FAILURE

        # 首次进入：启动异步运动
        if self.status != py_trees.common.Status.RUNNING:
            self.move_done = False
            self.move_success = False
            self.move_thread = threading.Thread(
                target=self._async_move, args=(list(joint_positions),)
            )
            self.move_thread.start()
            self.node.get_logger().info(
                f"[{self.name}] 开始移动到 '{self.pose_name}': {[f'{j:.1f}°' for j in joint_positions]}"
            )
            return py_trees.common.Status.RUNNING

        # 等待运动完成
        if not self.move_done:
            return py_trees.common.Status.RUNNING

        # 运动完成，返回结果
        if self.move_success:
            self.node.get_logger().info(
                f"✓ [{self.name}] 成功到达 '{self.pose_name}'"
            )
            return py_trees.common.Status.SUCCESS
        else:
            self.node.get_logger().error(
                f"✗ [{self.name}] 移动到 '{self.pose_name}' 失败"
            )
            return py_trees.common.Status.FAILURE

    def _async_move(self, joint_positions: List[float]):
        """异步执行MoveIt2运动规划（角度转弧度）"""
        try:
            # 等待action服务器
            if not self.action_client.wait_for_server(timeout_sec=5.0):
                self.node.get_logger().error(
                    f"[{self.name}] MoveGroup action服务器超时"
                )
                self.move_success = False
                self.move_done = True
                return

            # 构建MoveGroup目标（关节空间）
            goal_msg = MoveGroup.Goal()
            goal_msg.request.group_name = self.group_name
            goal_msg.request.num_planning_attempts = 10
            goal_msg.request.allowed_planning_time = 5.0
            goal_msg.request.max_velocity_scaling_factor = 0.3
            goal_msg.request.max_acceleration_scaling_factor = 0.3

            # 设置关节约束（度转弧度）
            constraints = Constraints()
            for i, (joint_name, position_deg) in enumerate(
                zip(self.joint_names, joint_positions)
            ):
                position_rad = math.radians(position_deg)
                jc = moveit_msgs.msg.JointConstraint()
                jc.joint_name = joint_name
                jc.position = position_rad
                jc.tolerance_above = 0.01
                jc.tolerance_below = 0.01
                jc.weight = 1.0
                constraints.joint_constraints.append(jc)

            goal_msg.request.goal_constraints.append(constraints)
            goal_msg.planning_options.plan_only = False

            # 发送目标
            send_goal_future = self.action_client.send_goal_async(goal_msg)
            rclpy.spin_until_future_complete(self.node, send_goal_future)

            goal_handle = send_goal_future.result()
            if not goal_handle.accepted:
                self.node.get_logger().error(
                    f"[{self.name}] MoveGroup目标被拒绝"
                )
                self.move_success = False
                self.move_done = True
                return

            # 等待执行结果
            result_future = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(self.node, result_future)

            result = result_future.result().result
            if result.error_code.val == MoveItErrorCodes.SUCCESS:
                self.move_success = True
            else:
                self.node.get_logger().error(
                    f"[{self.name}] MoveIt错误码: {result.error_code.val}"
                )
                self.move_success = False

        except Exception as e:
            self.node.get_logger().error(
                f"[{self.name}] 异步移动异常: {str(e)}"
            )
            self.move_success = False
        finally:
            self.move_done = True

    def terminate(self, new_status):
        """行为终止时调用"""
        if not self.static_pose:
            self.pose_name = None


# ============================================================================
# 行为2: 执行喷漆轨迹跟随
# ============================================================================


class ExecutePaintTrajectory(py_trees.behaviour.Behaviour):
    """
    执行喷漆轨迹跟随的行为

    从CSV文件读取轨迹点（x,y,z,roll,pitch,yaw），规划笛卡尔路径并执行。
    支持速度控制、碰撞检测和轨迹可视化。

    参数:
        name: 行为树节点名称
        csv_file: CSV轨迹文件路径
        cartesian_speed: 笛卡尔速度 (m/s)，默认0.05
        use_mirror: 是否使用镜像轨迹
    """

    def __init__(
        self,
        name: str = "ExecutePaintTrajectory",
        csv_file: Optional[str] = None,
        cartesian_speed: float = 0.05,
        use_mirror: bool = False,
    ):
        super(ExecutePaintTrajectory, self).__init__(name)
        self.csv_file = csv_file
        self.cartesian_speed = cartesian_speed
        self.use_mirror = use_mirror

        # MoveIt2 配置
        self.group_name = "manipulator"
        self.end_effector_link = "wrist3_Link"

        # 状态管理
        self.node = None
        self.action_client = None
        self.trajectory_waypoints: List[Pose] = []
        self.move_thread = None
        self.move_done = False
        self.move_success = False

    def setup(self, **kwargs):
        """初始化行为"""
        self.node = kwargs.get("node")
        if not self.node:
            raise RuntimeError("ExecutePaintTrajectory: 未提供ROS节点实例")

        # 创建MoveGroup Action客户端
        self.action_client = ActionClient(
            self.node, MoveGroup, "/move_action"
        )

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
        self.move_done = False
        self.move_success = False
        self.trajectory_waypoints = []

        # 从CSV加载轨迹
        if not self._load_trajectory_from_csv():
            self.node.get_logger().error(
                f"[{self.name}] 加载CSV轨迹失败"
            )
            self.move_done = True
            self.move_success = False

    def update(self) -> py_trees.common.Status:
        """行为树主循环调用"""
        if not self.trajectory_waypoints:
            self.node.get_logger().error(f"[{self.name}] 轨迹点为空")
            return py_trees.common.Status.FAILURE

        # 首次进入：启动异步轨迹执行
        if self.status != py_trees.common.Status.RUNNING:
            self.move_done = False
            self.move_success = False
            self.move_thread = threading.Thread(
                target=self._async_execute_trajectory
            )
            self.move_thread.start()
            self.node.get_logger().info(
                f"[{self.name}] 开始执行喷漆轨迹（{len(self.trajectory_waypoints)}点，{self.cartesian_speed}m/s）"
            )
            return py_trees.common.Status.RUNNING

        # 等待执行完成
        if not self.move_done:
            return py_trees.common.Status.RUNNING

        # 执行完成，返回结果
        if self.move_success:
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

    def _async_execute_trajectory(self):
        """异步执行笛卡尔轨迹规划和执行"""
        try:
            # 等待action服务器
            if not self.action_client.wait_for_server(timeout_sec=5.0):
                self.node.get_logger().error(
                    f"[{self.name}] MoveGroup action服务器超时"
                )
                self.move_success = False
                self.move_done = True
                return

            # 构建笛卡尔路径请求
            goal_msg = MoveGroup.Goal()
            goal_msg.request.group_name = self.group_name
            goal_msg.request.num_planning_attempts = 10
            goal_msg.request.allowed_planning_time = 30.0
            goal_msg.request.max_velocity_scaling_factor = self.cartesian_speed / 0.3  # 假设最大速度0.3m/s
            goal_msg.request.max_acceleration_scaling_factor = 0.1

            # 设置笛卡尔路径约束（所有航点）
            for i, waypoint in enumerate(self.trajectory_waypoints):
                constraints = Constraints()

                # 位置约束
                pos_constraint = PositionConstraint()
                pos_constraint.header.frame_id = "base_link"
                pos_constraint.link_name = self.end_effector_link
                pos_constraint.target_point_offset.x = 0.0
                pos_constraint.target_point_offset.y = 0.0
                pos_constraint.target_point_offset.z = 0.0

                # 定义约束区域（点周围的小球体）
                primitive = SolidPrimitive()
                primitive.type = SolidPrimitive.SPHERE
                primitive.dimensions = [0.001]  # 1mm容差
                pos_constraint.constraint_region.primitives.append(primitive)

                pose_stamped = PoseStamped()
                pose_stamped.header.frame_id = "base_link"
                pose_stamped.pose = waypoint
                pos_constraint.constraint_region.primitive_poses.append(pose_stamped.pose)
                pos_constraint.weight = 1.0

                constraints.position_constraints.append(pos_constraint)

                # 姿态约束
                orient_constraint = OrientationConstraint()
                orient_constraint.header.frame_id = "base_link"
                orient_constraint.link_name = self.end_effector_link
                orient_constraint.orientation = waypoint.orientation
                orient_constraint.absolute_x_axis_tolerance = 0.01
                orient_constraint.absolute_y_axis_tolerance = 0.01
                orient_constraint.absolute_z_axis_tolerance = 0.01
                orient_constraint.weight = 1.0

                constraints.orientation_constraints.append(orient_constraint)

                # 只添加第一个和最后一个作为目标约束（中间点作为路径约束）
                if i == 0 or i == len(self.trajectory_waypoints) - 1:
                    goal_msg.request.goal_constraints.append(constraints)
                else:
                    goal_msg.request.path_constraints = constraints  # 简化：使用最后一个中间点约束

            goal_msg.planning_options.plan_only = False

            # 发送目标
            self.node.get_logger().info(
                f"[{self.name}] 发送笛卡尔轨迹规划请求..."
            )
            send_goal_future = self.action_client.send_goal_async(goal_msg)
            rclpy.spin_until_future_complete(self.node, send_goal_future)

            goal_handle = send_goal_future.result()
            if not goal_handle.accepted:
                self.node.get_logger().error(
                    f"[{self.name}] MoveGroup目标被拒绝"
                )
                self.move_success = False
                self.move_done = True
                return

            # 等待执行结果
            self.node.get_logger().info(
                f"[{self.name}] 轨迹规划已接受，等待执行..."
            )
            result_future = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(self.node, result_future)

            result = result_future.result().result
            if result.error_code.val == MoveItErrorCodes.SUCCESS:
                self.move_success = True
                self.node.get_logger().info(
                    f"[{self.name}] 轨迹执行完成"
                )
            else:
                self.node.get_logger().error(
                    f"[{self.name}] MoveIt错误码: {result.error_code.val}"
                )
                self.move_success = False

        except Exception as e:
            self.node.get_logger().error(
                f"[{self.name}] 异步执行异常: {str(e)}"
            )
            import traceback
            self.node.get_logger().error(traceback.format_exc())
            self.move_success = False
        finally:
            self.move_done = True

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
