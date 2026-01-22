#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
tasks.py - 喷漆任务定义模块

本模块定义由基础行为组成的复合任务，包括：
1. 喷漆任务 - create_paint_task()
2. 复位任务 - create_reset_task()
3. 测试任务 - create_test_task()

任务使用 py_trees 的 Sequence 和 Selector 组合器来编排行为流程。
"""

import py_trees
from typing import Optional

from chery_paint_ros2.behaviors import (
    MoveToNamedPose,
    ExecutePaintTrajectory,
    CustomDelay,
)


# ============================================================================
# 任务1: 喷漆任务
# ============================================================================

def create_paint_task(
    csv_file: str,
    cartesian_speed: float = 0.05,
    use_mirror: bool = False,
) -> py_trees.behaviour.Behaviour:
    """
    创建喷漆任务树

    任务流程:
        1. 移动到预喷漆位姿 (pre_paint)
        2. 延时1秒稳定
        3. 执行喷漆轨迹跟随
        4. 延时1秒完成
        5. 移动到Home位姿

    参数:
        csv_file: CSV轨迹文件路径
        cartesian_speed: 笛卡尔速度 (m/s)
        use_mirror: 是否使用镜像轨迹

    返回:
        py_trees.behaviour.Behaviour: 喷漆任务树根节点
    """
    paint_sequence = py_trees.composites.Sequence(
        name="PaintTask", memory=True
    )

    # 步骤1: 移动到预喷漆位姿
    move_to_pre = MoveToNamedPose(
        name="1.MoveToPre",
        pose_name="pre_paint",
        static_pose=True
    )
    paint_sequence.add_child(move_to_pre)

    # 步骤2: 延时稳定
    delay_1 = CustomDelay(name="2.Stabilize", delay_seconds=1.0)
    paint_sequence.add_child(delay_1)

    # 步骤3: 执行喷漆轨迹
    execute_paint = ExecutePaintTrajectory(
        name="3.ExecutePaint",
        csv_file=csv_file,
        cartesian_speed=cartesian_speed,
        use_mirror=use_mirror,
    )
    paint_sequence.add_child(execute_paint)

    # 步骤4: 延时完成
    delay_2 = CustomDelay(name="4.Complete", delay_seconds=1.0)
    paint_sequence.add_child(delay_2)

    # 步骤5: 移动到Home位姿
    move_to_home = MoveToNamedPose(
        name="5.MoveToHome",
        pose_name="home",
        static_pose=True
    )
    paint_sequence.add_child(move_to_home)

    return paint_sequence


# ============================================================================
# 任务2: 复位任务
# ============================================================================

def create_reset_task() -> py_trees.behaviour.Behaviour:
    """
    创建复位任务树

    任务流程:
        1. 移动到Home位姿

    返回:
        py_trees.behaviour.Behaviour: 复位任务树根节点
    """
    reset_sequence = py_trees.composites.Sequence(
        name="ResetTask", memory=True
    )

    move_to_home = MoveToNamedPose(
        name="MoveToHome",
        pose_name="home",
        static_pose=True
    )
    reset_sequence.add_child(move_to_home)

    return reset_sequence


# ============================================================================
# 任务3: 测试任务
# ============================================================================

def create_test_task() -> py_trees.behaviour.Behaviour:
    """
    创建测试任务树

    任务流程:
        1. 移动到Home位姿
        2. 延时2秒
        3. 移动到Pre Paint位姿
        4. 延时2秒
        5. 移动到Safe位姿
        6. 延时2秒
        7. 返回Home位姿

    返回:
        py_trees.behaviour.Behaviour: 测试任务树根节点
    """
    test_sequence = py_trees.composites.Sequence(
        name="TestTask", memory=True
    )

    # 步骤1: Home
    move_to_home_1 = MoveToNamedPose(
        name="1.Home",
        pose_name="home",
        static_pose=True
    )
    test_sequence.add_child(move_to_home_1)

    # 步骤2: 延时
    delay_1 = CustomDelay(name="2.Delay", delay_seconds=2.0)
    test_sequence.add_child(delay_1)

    # 步骤3: Pre Paint
    move_to_pre = MoveToNamedPose(
        name="3.PrePaint",
        pose_name="pre_paint",
        static_pose=True
    )
    test_sequence.add_child(move_to_pre)

    # 步骤4: 延时
    delay_2 = CustomDelay(name="4.Delay", delay_seconds=2.0)
    test_sequence.add_child(delay_2)

    # 步骤5: Safe
    move_to_safe = MoveToNamedPose(
        name="5.Safe",
        pose_name="safe_pose",
        static_pose=True
    )
    test_sequence.add_child(move_to_safe)

    # 步骤6: 延时
    delay_3 = CustomDelay(name="6.Delay", delay_seconds=2.0)
    test_sequence.add_child(delay_3)

    # 步骤7: 返回Home
    move_to_home_2 = MoveToNamedPose(
        name="7.ReturnHome",
        pose_name="home",
        static_pose=True
    )
    test_sequence.add_child(move_to_home_2)

    return test_sequence


# ============================================================================
# 任务4: 喷漆任务（带安全检查）
# ============================================================================

def create_safe_paint_task(
    csv_file: str,
    cartesian_speed: float = 0.05,
    use_mirror: bool = False,
) -> py_trees.behaviour.Behaviour:
    """
    创建带安全检查的喷漆任务树

    任务流程:
        1. 移动到Safe位姿（安全起始点）
        2. 延时1秒
        3. 移动到Pre Paint位姿
        4. 延时1秒稳定
        5. 执行喷漆轨迹跟随
        6. 延时1秒完成
        7. 移动到Safe位姿（安全结束点）
        8. 移动到Home位姿

    参数:
        csv_file: CSV轨迹文件路径
        cartesian_speed: 笛卡尔速度 (m/s)
        use_mirror: 是否使用镜像轨迹

    返回:
        py_trees.behaviour.Behaviour: 安全喷漆任务树根节点
    """
    safe_paint_sequence = py_trees.composites.Sequence(
        name="SafePaintTask", memory=True
    )

    # 步骤1: 移动到安全位姿
    move_to_safe_1 = MoveToNamedPose(
        name="1.MoveToSafe",
        pose_name="safe_pose",
        static_pose=True
    )
    safe_paint_sequence.add_child(move_to_safe_1)

    # 步骤2: 延时
    delay_1 = CustomDelay(name="2.SafeDelay", delay_seconds=1.0)
    safe_paint_sequence.add_child(delay_1)

    # 步骤3: 移动到预喷漆位姿
    move_to_pre = MoveToNamedPose(
        name="3.MoveToPre",
        pose_name="pre_paint",
        static_pose=True
    )
    safe_paint_sequence.add_child(move_to_pre)

    # 步骤4: 延时稳定
    delay_2 = CustomDelay(name="4.Stabilize", delay_seconds=1.0)
    safe_paint_sequence.add_child(delay_2)

    # 步骤5: 执行喷漆轨迹
    execute_paint = ExecutePaintTrajectory(
        name="5.ExecutePaint",
        csv_file=csv_file,
        cartesian_speed=cartesian_speed,
        use_mirror=use_mirror,
    )
    safe_paint_sequence.add_child(execute_paint)

    # 步骤6: 延时完成
    delay_3 = CustomDelay(name="6.Complete", delay_seconds=1.0)
    safe_paint_sequence.add_child(delay_3)

    # 步骤7: 返回安全位姿
    move_to_safe_2 = MoveToNamedPose(
        name="7.ReturnToSafe",
        pose_name="safe_pose",
        static_pose=True
    )
    safe_paint_sequence.add_child(move_to_safe_2)

    # 步骤8: 移动到Home位姿
    move_to_home = MoveToNamedPose(
        name="8.MoveToHome",
        pose_name="home",
        static_pose=True
    )
    safe_paint_sequence.add_child(move_to_home)

    return safe_paint_sequence


# ============================================================================
# 辅助函数：为任务树设置节点引用
# ============================================================================

def setup_task_node(task: py_trees.behaviour.Behaviour, node):
    """
    递归为任务树中的所有行为设置ROS节点引用

    参数:
        task: 任务树根节点
        node: ROS2节点实例
    """
    if hasattr(task, "setup"):
        task.setup(node=node)
    
    if hasattr(task, "children"):
        for child in task.children:
            setup_task_node(child, node)
