#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
paint_node.py - AUBO i10 喷漆主控制节点

基于 py_trees 行为树框架的喷漆任务管理节点。
提供服务接口控制喷漆流程，支持单次喷漆和循环喷漆模式。

服务接口:
  ~/send_command (std_srvs/srv/SetBool)
    - data: true  = 开始喷漆
    - data: false = 停止任务

发布话题:
  /paint_status (std_msgs/msg/String) - 当前任务状态
"""

import sys
import time
import rclpy
from rclpy.node import Node
import py_trees
from std_srvs.srv import SetBool
from std_msgs.msg import String

from chery_paint_ros2.bt_tasks import (
    MoveToNamedPose,
    ExecutePaintTrajectory,
    CustomDelay,
)


class PaintManager(Node):
    def __init__(self):
        super().__init__("paint_node")

        self.get_logger().info("=" * 60)
        self.get_logger().info("AUBO i10 喷漆系统启动中...")
        self.get_logger().info("=" * 60)

        # 声明参数
        self._declare_parameters()

        # 加载配置
        self._load_config()

        # 状态管理
        self.running = False
        self.current_task = None
        self.loop_mode = False
        self.paint_count = 0

        # 创建服务
        self.cmd_service = self.create_service(
            SetBool, "~/send_command", self._send_command_callback
        )

        # 创建状态发布器
        self.status_publisher = self.create_publisher(
            String, "/paint_status", 10
        )

        # 初始化行为树
        self.get_logger().info("初始化行为树...")
        py_trees.logging.level = py_trees.logging.Level.INFO
        self.tree = py_trees.trees.BehaviourTree(self._create_root_tree())
        self.tree.add_pre_tick_handler(self._pre_tick_handler)
        self.tree.add_post_tick_handler(self._post_tick_handler)

        # 初始化黑板
        self._init_blackboard()

        self.get_logger().info("✓ AUBO i10 喷漆系统初始化完成")
        self.get_logger().info("等待命令... (调用 ~/send_command 服务)")
        self.get_logger().info("=" * 60)

    def _declare_parameters(self):
        """声明ROS参数"""
        # 关节位姿
        self.declare_parameter("joint_positions.home", [0.0] * 6)
        self.declare_parameter("joint_positions.pre_paint", [0.0] * 6)
        self.declare_parameter("joint_positions.safe_pose", [0.0] * 6)
        self.declare_parameter("joint_positions.reset_pose", [0.0] * 6)

        # 轨迹配置
        self.declare_parameter(
            "trajectory.csv_file",
            "/home/xuhongwei/AUBO_i10/trajectory/trajectory_radians.csv",
        )
        self.declare_parameter(
            "trajectory.csv_file_mirror",
            "/home/xuhongwei/AUBO_i10/trajectory/trajectory_radians_mirror.csv",
        )
        self.declare_parameter("trajectory.cartesian_speed", 0.05)
        self.declare_parameter("trajectory.use_mirror", False)

    def _load_config(self):
        """加载配置参数"""
        self.csv_file = (
            self.get_parameter("trajectory.csv_file")
            .get_parameter_value()
            .string_value
        )
        self.cartesian_speed = (
            self.get_parameter("trajectory.cartesian_speed")
            .get_parameter_value()
            .double_value
        )
        self.use_mirror = (
            self.get_parameter("trajectory.use_mirror")
            .get_parameter_value()
            .bool_value
        )
        
        # 硬编码的配置参数
        self.tick_rate = 20  # Hz

        self.get_logger().info(f"  轨迹文件: {self.csv_file}")
        self.get_logger().info(f"  笛卡尔速度: {self.cartesian_speed} m/s")
        self.get_logger().info(f"  Tick频率: {self.tick_rate} Hz")

    def _init_blackboard(self):
        """初始化行为树黑板"""
        self.blackboard = py_trees.blackboard.Client(name="PaintManager")
        self.blackboard.register_key(
            key="paint_count", access=py_trees.common.Access.WRITE
        )
        self.blackboard.register_key(
            key="current_task", access=py_trees.common.Access.WRITE
        )
        self.blackboard.set("paint_count", 0)
        self.blackboard.set("current_task", "idle")

    def _create_root_tree(self) -> py_trees.behaviour.Behaviour:
        """
        创建行为树根节点

        根节点 (Selector)
        └── 空任务（永远返回RUNNING，等待动态插入子任务）
        """
        root = py_trees.composites.Selector(
            name="PaintRoot", memory=False
        )

        # 添加一个空的Running行为，保持树活跃
        idle = py_trees.behaviours.Running(name="Idle")
        root.add_child(idle)

        return root

    def _create_paint_task(self) -> py_trees.behaviour.Behaviour:
        """
        创建喷漆任务树

        喷漆任务 (Sequence)
        ├── 1. 移动到预喷漆位姿 (pre_paint)
        ├── 2. 延时1秒（稳定）
        ├── 3. 执行喷漆轨迹跟随
        ├── 4. 延时1秒（完成）
        └── 5. 移动到安全位姿 (safe_pose)
        """
        paint_sequence = py_trees.composites.Sequence(
            name="PaintTask", memory=True
        )

        # 步骤1: 移动到预喷漆位姿
        move_to_pre = MoveToNamedPose(
            name="1.MoveToPre", pose_name="pre_paint", static_pose=True
        )
        paint_sequence.add_child(move_to_pre)

        # 步骤2: 延时稳定
        delay_1 = CustomDelay(name="2.Stabilize", delay_seconds=1.0)
        paint_sequence.add_child(delay_1)

        # 步骤3: 执行喷漆轨迹
        execute_paint = ExecutePaintTrajectory(
            name="3.ExecutePaint",
            csv_file=self.csv_file,
            cartesian_speed=self.cartesian_speed,
            use_mirror=self.use_mirror,
        )
        paint_sequence.add_child(execute_paint)

        # 步骤4: 延时完成
        delay_2 = CustomDelay(name="4.Complete", delay_seconds=1.0)
        paint_sequence.add_child(delay_2)

        # 步骤5: 移动到安全位姿
        move_to_safe = MoveToNamedPose(
            name="5.MoveToSafe", pose_name="safe_pose", static_pose=True
        )
        paint_sequence.add_child(move_to_safe)

        return paint_sequence

    def _create_reset_task(self) -> py_trees.behaviour.Behaviour:
        """
        创建复位任务树

        复位任务 (Sequence)
        └── 移动到Home位姿
        """
        reset_sequence = py_trees.composites.Sequence(
            name="ResetTask", memory=True
        )

        move_to_home = MoveToNamedPose(
            name="MoveToHome", pose_name="home", static_pose=True
        )
        reset_sequence.add_child(move_to_home)

        return reset_sequence

    def _pre_tick_handler(self, tree: py_trees.trees.BehaviourTree):
        """行为树Tick前处理"""
        # 如果有新任务命令，插入任务
        if self.running and self.current_task is None:
            self.get_logger().info("=" * 60)
            self.get_logger().info("创建新喷漆任务...")
            task = self._create_paint_task()

            # 为所有行为设置节点引用
            def setup_node(behaviour):
                if hasattr(behaviour, "setup"):
                    behaviour.setup(node=self)
                if hasattr(behaviour, "children"):
                    for child in behaviour.children:
                        setup_node(child)

            setup_node(task)

            # 插入到根节点
            tree.insert_subtree(task, tree.root.id, 0)
            self.current_task = task
            self.get_logger().info(f"✓ 任务 '{task.name}' 已插入行为树")
            self.get_logger().info("=" * 60)

    def _post_tick_handler(self, tree: py_trees.trees.BehaviourTree):
        """行为树Tick后处理"""
        if not self.running or not self.current_task:
            return

        # 获取任务状态
        task = tree.root.children[0]  # 第一个子节点是当前任务

        if task.status == py_trees.common.Status.SUCCESS:
            self.paint_count += 1
            self.get_logger().info("=" * 60)
            self.get_logger().info(
                f"✓ 喷漆任务完成！累计: {self.paint_count}次"
            )
            self.get_logger().info("=" * 60)

            # 从树中移除完成的任务
            tree.prune_subtree(task.id)

            if self.loop_mode:
                # 循环模式：继续下一次
                time.sleep(2.0)
                self.current_task = None
                self.get_logger().info(
                    f"🔄 循环模式：准备开始第 {self.paint_count + 1} 次喷漆"
                )
            else:
                # 单次模式：停止
                self.running = False
                self.current_task = None
                self.get_logger().info("单次喷漆完成，停止运行")

        elif task.status == py_trees.common.Status.FAILURE:
            self.get_logger().error("=" * 60)
            self.get_logger().error("✗ 喷漆任务失败")
            self.get_logger().error("=" * 60)

            # 从树中移除失败的任务
            tree.prune_subtree(task.id)
            self.running = False
            self.current_task = None

    def _send_command_callback(self, request, response):
        """服务回调：接收喷漆命令"""
        if request.data:
            # 开始喷漆
            if self.running:
                response.success = False
                response.message = "任务已在运行中"
            else:
                self.running = True
                self.current_task = None
                self.loop_mode = False  # 默认单次模式
                response.success = True
                response.message = "喷漆任务已启动"
                self.get_logger().info("📋 收到喷漆命令：启动")
        else:
            # 停止任务
            if self.running:
                self.running = False
                response.success = True
                response.message = "任务已停止"
                self.get_logger().warn("⏹ 收到停止命令")
            else:
                response.success = False
                response.message = "没有运行中的任务"

        return response

    def run(self):
        """主运行循环"""
        period_ms = 1000.0 / self.tick_rate
        last_tick_time = time.time()

        self.get_logger().info(f"主循环启动（{self.tick_rate} Hz）")

        try:
            while rclpy.ok():
                start_time = time.time()

                # 处理ROS回调
                rclpy.spin_once(self, timeout_sec=0.001)

                # Tick行为树
                current_time = time.time()
                if current_time - last_tick_time >= period_ms / 1000.0:
                    self.tree.tick()
                    last_tick_time = current_time

                    # 发布状态
                    status_msg = String()
                    if self.running:
                        status_msg.data = "running"
                    else:
                        status_msg.data = "idle"
                    self.status_publisher.publish(status_msg)

                # 再次处理ROS回调
                rclpy.spin_once(self, timeout_sec=0.001)

                # 睡眠保持频率
                elapsed = time.time() - start_time
                sleep_time = max(0.001, (period_ms / 1000.0) - elapsed)
                time.sleep(sleep_time)

        except KeyboardInterrupt:
            self.get_logger().info("收到中断信号 (Ctrl+C)")
        finally:
            self.get_logger().info("清理资源...")
            self.tree.shutdown()
            self.get_logger().info("Paint Node 已关闭")


def main(args=None):
    print("初始化 ROS2...")
    rclpy.init(args=args)

    try:
        paint_manager = PaintManager()
        paint_manager.run()
    except Exception as e:
        print(f"启动失败: {str(e)}")
        import traceback
        traceback.print_exc()
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
