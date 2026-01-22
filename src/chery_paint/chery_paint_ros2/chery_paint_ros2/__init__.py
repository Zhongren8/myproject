"""
AUBO i10 喷漆控制包 - chery_paint_ros2

本包提供基于 py_trees 行为树框架的机器人喷漆控制功能。

模块结构:
    behaviors.py - 基础行为定义（原子操作）
    tasks.py - 任务定义（行为组合）
    scripts/paint_node.py - ROS2主控制节点
"""

__version__ = "1.0.0"

from .behaviors import MoveToNamedPose, ExecutePaintTrajectory, CustomDelay
from .tasks import (
    create_paint_task,
    create_reset_task,
    create_test_task,
    create_safe_paint_task,
    setup_task_node,
)

__all__ = [
    # Behaviors
    "MoveToNamedPose",
    "ExecutePaintTrajectory",
    "CustomDelay",
    # Tasks
    "create_paint_task",
    "create_reset_task",
    "create_test_task",
    "create_safe_paint_task",
    "setup_task_node",
]
