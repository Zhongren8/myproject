#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
pytrees_node.py - AUBO i10 喷漆行为树管理节点

基于 py_trees 行为树框架的喷漆任务管理节点。
接收命令，动态创建行为树任务，任务执行完成后自动从树中删除。

服务接口:
  ~/send_command (nav_pick_msg/srv/SendCommand)
    - command: "paint"      = 执行单次喷漆任务
    - command: "paint_loop" = 循环执行喷漆任务
    - command: "reset"      = 复位到Home位姿
    - command: "test"       = 执行位姿测试任务
    - command: "stop"       = 停止当前任务

发布话题:
  /paint_status (std_msgs/msg/String) - 当前任务状态
"""

import sys
import time
import rclpy
from rclpy.node import Node
import py_trees
from std_msgs.msg import String

# 导入服务接口
from chery_paint_msg.srv import SendCommand

from chery_paint_ros2.tasks import (
    create_paint_task,
    create_reset_task,
    create_test_task,
)


class PaintTaskManager(Node):
    def __init__(self):
        super().__init__("pytrees_node")

        # 启动日志
        self.get_logger().info("=" * 60)
        self.get_logger().info("AUBO i10 喷漆任务管理节点启动中...")
        self.get_logger().info("=" * 60)

        # 声明参数
        self._declare_parameters()

        # 加载配置
        self._load_config()

        # 状态管理
        self.running = False
        self.cmd = None
        self.current_job = None
        self.loop = False
        self.loop_count = 0
        self.shutdown_requested = False

        # 创建服务
        self.cmd_service = self.create_service(
            SendCommand, "~/send_command", self.send_command_callback
        )

        # 创建状态发布器
        self.status_publisher = self.create_publisher(
            String, "/paint_status", 10
        )

        # 初始化行为树
        self.get_logger().info("初始化行为树...")
        py_trees.logging.level = py_trees.logging.Level.INFO
        self.tree = py_trees.trees.BehaviourTree(self.create_root_tree())
        self.snapshot_visitor = py_trees.visitors.SnapshotVisitor()
        self.tree.visitors.append(self.snapshot_visitor)
        self.tree.add_pre_tick_handler(self.pre_tick_handler)
        self.tree.add_post_tick_handler(self.post_tick_handler)

        # 初始化黑板
        self.init_blackboard()

        self.get_logger().info("✓ AUBO i10 喷漆任务管理节点初始化完成")
        self.get_logger().info("等待命令... (调用 ~/send_command 服务)")
        self.get_logger().info("=" * 60)

    def _declare_parameters(self):
        """声明ROS参数"""
        # MoveIt2 配置
        self.declare_parameter("moveit.group_name", "aubo_i10")
        self.declare_parameter("moveit.base_link_name", "base_link")
        self.declare_parameter("moveit.end_effector_name", "wrist3_Link")
        self.declare_parameter(
            "moveit.joint_names",
            ["shoulder_joint", "upperArm_joint", "foreArm_joint",
             "wrist1_joint", "wrist2_joint", "wrist3_joint"],
        )
        self.declare_parameter("moveit.planner_id", "RRTConnectkConfigDefault")
        self.declare_parameter("moveit.max_velocity", 1.0)
        self.declare_parameter("moveit.max_acceleration", 1.0)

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
        # MoveIt2 配置
        self.moveit_config = {
            "group_name": (
                self.get_parameter("moveit.group_name")
                .get_parameter_value()
                .string_value
            ),
            "base_link_name": (
                self.get_parameter("moveit.base_link_name")
                .get_parameter_value()
                .string_value
            ),
            "end_effector_name": (
                self.get_parameter("moveit.end_effector_name")
                .get_parameter_value()
                .string_value
            ),
            "joint_names": (
                self.get_parameter("moveit.joint_names")
                .get_parameter_value()
                .string_array_value
            ),
            "planner_id": (
                self.get_parameter("moveit.planner_id")
                .get_parameter_value()
                .string_value
            ),
            "max_velocity": (
                self.get_parameter("moveit.max_velocity")
                .get_parameter_value()
                .double_value
            ),
            "max_acceleration": (
                self.get_parameter("moveit.max_acceleration")
                .get_parameter_value()
                .double_value
            ),
        }

        # 轨迹配置
        self.csv_file = (
            self.get_parameter("trajectory.csv_file")
            .get_parameter_value()
            .string_value
        )
        self.csv_file_mirror = (
            self.get_parameter("trajectory.csv_file_mirror")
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

        self.get_logger().info(f"配置参数:")
        self.get_logger().info(f"  MoveIt2组名: {self.moveit_config['group_name']}")
        self.get_logger().info(f"  基座坐标系: {self.moveit_config['base_link_name']}")
        self.get_logger().info(f"  末端执行器: {self.moveit_config['end_effector_name']}")
        self.get_logger().info(f"  规划器ID: {self.moveit_config['planner_id']}")
        self.get_logger().info(f"  最大速度: {self.moveit_config['max_velocity']}")
        self.get_logger().info(f"  最大加速度: {self.moveit_config['max_acceleration']}")
        self.get_logger().info(f"  轨迹文件: {self.csv_file}")
        self.get_logger().info(f"  镜像轨迹文件: {self.csv_file_mirror}")
        self.get_logger().info(f"  笛卡尔速度: {self.cartesian_speed} m/s")
        self.get_logger().info(f"  使用镜像: {self.use_mirror}")
        self.get_logger().info(f"  Tick频率: {self.tick_rate} Hz")

    def init_blackboard(self):
        """初始化行为树黑板共享变量"""
        self.blackboard = py_trees.blackboard.Client(name="PaintTaskManager")
        self.blackboard.register_key(
            key="paint_count", access=py_trees.common.Access.WRITE
        )
        self.blackboard.register_key(
            key="current_task", access=py_trees.common.Access.WRITE
        )
        self.blackboard.register_key(
            key="task_status", access=py_trees.common.Access.WRITE
        )

        # 初始化变量
        self.blackboard.set("paint_count", 0)
        self.blackboard.set("current_task", "idle")
        self.blackboard.set("task_status", "idle")

    def setup(self, timeout):
        """设置行为树"""
        try:
            self.tree.setup(timeout=timeout)
        except Exception as e:
            self.get_logger().error(
                f"行为树设置失败，退出 [{str(e)}]"
            )
            self.tree.shutdown()
            rclpy.try_shutdown()
            sys.exit(1)
        except KeyboardInterrupt:
            self.get_logger().error("行为树设置被中断")
            self.tree.shutdown()
            rclpy.try_shutdown()
            sys.exit(1)

    def pre_tick_handler(self, tree: py_trees.trees.BehaviourTree):
        """行为树Tick前处理 - 动态插入任务"""
        # 如果没有命令或命令是停止，直接返回
        if not self.cmd or self.cmd == "stop":
            return

        # 如果当前没有任务，创建新任务
        if self.current_job is None:
            self.get_logger().info(f"创建新任务: '{self.cmd}'")
            self.current_job = self.create_work_tree(self.cmd)

            if not self.current_job:
                self.get_logger().error(
                    f"无法为命令 '{self.cmd}' 创建任务"
                )
                self.cmd = None
                self.running = False
                self.current_job = None
                return

            try:
                self.get_logger().info("设置行为树节点...")

                # 为行为树中的所有行为调用setup方法，传递node参数
                def setup_behaviour_with_node(behaviour):
                    if hasattr(behaviour, "setup"):
                        behaviour.setup(node=self)
                    # 递归处理子节点
                    if hasattr(behaviour, "children"):
                        for child in behaviour.children:
                            setup_behaviour_with_node(child)

                setup_behaviour_with_node(self.current_job)
                self.get_logger().info("行为树设置完成")

            except Exception as e:
                self.get_logger().error(
                    f"行为树设置失败，退出 [{str(e)}]"
                )
                self.cmd = None
                self.running = False
                self.current_job = None
                return

            # 将任务插入到根节点的第一个位置（Idle前面）
            tree.insert_subtree(self.current_job, tree.root.id, 0)
            self.get_logger().info(
                f"✓ 任务 '{self.current_job.name}' 已插入行为树"
            )
            self.cmd = None
            return

    def post_tick_handler(self, tree: py_trees.trees.BehaviourTree):
        """行为树Tick后处理 - 处理任务完成/失败，自动删除"""
        if not self.running:
            return

        # 获取当前任务（根节点的倒数第二个子节点）
        job = tree.root.children[-2]

        if job.status == py_trees.common.Status.RUNNING:
            # 任务运行中，只接受stop命令
            if self.cmd == "stop":
                self.get_logger().warn(f"⏹ 停止任务: {job.name}")
                tree.prune_subtree(job.id)
                self.cmd = None
                self.running = False
                self.current_job = None
                self.blackboard.set("task_status", "stopped")
                return

        elif job.status == py_trees.common.Status.SUCCESS:
            # 任务成功完成
            paint_count = self.blackboard.get("paint_count")
            paint_count += 1
            self.blackboard.set("paint_count", paint_count)

            self.get_logger().info("=" * 60)
            self.get_logger().info(f"✓ 任务成功完成: {job.name}")
            self.get_logger().info(f"  累计喷漆次数: {paint_count}")
            self.get_logger().info("=" * 60)

            if self.loop and self.cmd is None:
                # 循环模式：继续下一次
                time.sleep(1.0)  # 等待1秒再继续下一次循环
                self.loop_count += 1
                self.get_logger().info(
                    f"🔄 循环模式 - 开始第 {self.loop_count + 1} 次循环: {job.name}"
                )
                # 不删除任务，不重置状态，让任务重新执行
            else:
                # 单次模式或收到新命令：清理任务
                self.get_logger().info(f"清理完成的任务: {job.name}")
                self.loop = False
                tree.prune_subtree(job.id)
                self.cmd = None
                self.running = False
                self.current_job = None
                self.blackboard.set("task_status", "completed")

        elif job.status == py_trees.common.Status.FAILURE:
            # 任务失败
            self.get_logger().error("=" * 60)
            self.get_logger().error(f"✗ 任务失败: {job.name}")
            if self.loop_count > 0:
                self.get_logger().info(
                    f"  在失败前完成了 {self.loop_count} 次循环"
                )
            self.get_logger().error("=" * 60)

            self.loop = False
            tree.prune_subtree(job.id)
            self.cmd = None
            self.running = False
            self.current_job = None
            self.blackboard.set("task_status", "failed")

        elif tree.root.status == py_trees.common.Status.FAILURE:
            # 根节点失败
            self.get_logger().error(f"✗ 根节点失败，任务: {job.name}")
            tree.prune_subtree(job.id)
            self.cmd = None
            self.running = False
            self.current_job = None
            self.blackboard.set("task_status", "root_failed")

    def create_root_tree(self):
        """创建根行为树"""
        root = py_trees.composites.Selector("PaintRoot", memory=False)
        idle = py_trees.behaviours.Running(name="Idle")
        root.add_children(children=[idle])
        return root

    def create_work_tree(self, cmd):
        """根据命令创建工作任务树"""
        self.get_logger().info(f"为命令 '{cmd}' 创建任务树...")

        if cmd == "paint":
            self.get_logger().info("创建单次喷漆任务...")
            self.loop = False
            return create_paint_task(
                csv_file=self.csv_file,
                moveit_config=self.moveit_config,
                cartesian_speed=self.cartesian_speed,
                use_mirror=self.use_mirror,
            )

        elif cmd == "paint_loop":
            self.get_logger().info("创建循环喷漆任务...")
            self.loop = True
            self.loop_count = 0
            return create_paint_task(
                csv_file=self.csv_file,
                moveit_config=self.moveit_config,
                cartesian_speed=self.cartesian_speed,
                use_mirror=self.use_mirror,
            )

        elif cmd == "reset":
            self.get_logger().info("创建复位任务...")
            self.loop = False
            return create_reset_task(moveit_config=self.moveit_config)

        elif cmd == "test":
            self.get_logger().info("创建测试任务...")
            self.loop = False
            return create_test_task(moveit_config=self.moveit_config)

        else:
            self.get_logger().error(f"不支持的命令: '{cmd}'")
            return None

    def send_command_callback(self, request, response):
        """服务回调函数 - 接收命令"""
        self.get_logger().info("=" * 60)
        self.get_logger().info(f"收到命令: '{request.command}'")

        # 处理stop命令
        if request.command == "stop":
            self.get_logger().info("处理停止命令...")
            self.cmd = request.command
            response.success = True
            response.message = "停止命令已接收"
            self.get_logger().info("停止命令处理完成")
            self.get_logger().info("=" * 60)
            return response

        # 检查空命令
        if request.command == "":
            self.get_logger().warning("收到空命令")
            response.success = False
            response.message = "命令不能为空"
            self.get_logger().info("=" * 60)
            return response

        # 处理任务命令
        if self.running:
            self.get_logger().info(
                f"任务正在运行中，命令 '{request.command}' 将排队执行"
            )
            self.cmd = request.command
            response.success = True
            response.message = "任务正在运行，新命令将在当前任务完成后执行"
        else:
            self.get_logger().info(
                f"开始执行命令: '{request.command}'"
            )
            self.cmd = request.command
            self.running = True
            response.success = True
            response.message = f"命令 '{request.command}' 已接收，开始执行"

        self.get_logger().info("=" * 60)
        return response

    def shutdown_gracefully(self):
        """优雅关闭方法"""
        self.shutdown_requested = True
        if hasattr(self, "tree") and self.tree:
            try:
                self.tree.shutdown()
            except:
                pass


def main():
    """主函数"""
    print("初始化 ROS2...")
    rclpy.init()

    print("创建 PaintTaskManager 实例...")
    try:
        paint_manager = PaintTaskManager()
        print("PaintTaskManager 创建成功")
    except Exception as e:
        print(f"创建 PaintTaskManager 失败: {str(e)}")
        print("可能的原因:")
        print("- MoveIt2 未运行 (plan_kinematic_path 服务不可用)")
        print("- 配置文件缺失")
        print("正在关闭...")
        rclpy.shutdown()
        return

    print("设置行为树...")
    try:
        paint_manager.setup(15)
        paint_manager.get_logger().info("喷漆节点设置完成")
    except Exception as e:
        paint_manager.get_logger().error(f"喷漆节点设置失败: {str(e)}")
        rclpy.shutdown()
        return

    paint_manager.get_logger().info(
        "喷漆节点就绪 - 可用命令: paint, paint_loop, reset, test, stop"
    )

    # 主循环参数
    period_ms = 1000.0 / paint_manager.tick_rate
    last_tick_time = time.time()
    start_time_main = time.time()

    try:
        while rclpy.ok() and not paint_manager.shutdown_requested:
            start_time = time.time()

            # 优先处理 ROS2 事件
            rclpy.spin_once(paint_manager, timeout_sec=0.001)

            # 控制行为树tick的频率
            current_time = time.time()
            if current_time - last_tick_time >= period_ms / 1000.0:
                paint_manager.tree.tick()
                last_tick_time = current_time

                # 发布状态
                status_msg = String()
                if paint_manager.running:
                    status_msg.data = "running"
                else:
                    status_msg.data = "idle"
                paint_manager.status_publisher.publish(status_msg)

            # 再次处理ROS事件，确保服务请求能及时响应
            rclpy.spin_once(paint_manager, timeout_sec=0.001)

            # 睡眠以维持循环频率
            elapsed_time = time.time() - start_time
            sleep_time = max(0.001, (period_ms / 1000.0) - elapsed_time)
            time.sleep(sleep_time)

    except KeyboardInterrupt:
        print("收到中断信号 (Ctrl+C)")
        print("正在关闭喷漆节点...")
    except Exception as e:
        print(f"主循环发生意外错误: {str(e)}")
    finally:
        total_runtime = time.time() - start_time_main
        print(f"喷漆节点运行了 {total_runtime:.2f} 秒")
        print("清理资源...")

        # 先清理行为树
        try:
            paint_manager.tree.shutdown()
        except:
            pass

        # 然后关闭ROS2
        try:
            rclpy.try_shutdown()
        except:
            pass

        print("喷漆节点关闭完成")


if __name__ == "__main__":
    main()
