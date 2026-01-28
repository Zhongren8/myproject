# MoveIt2 与行为树集成调试经验总结

**日期**: 2026年1月28日  
**项目**: AUBO i10 喷漆机器人行为树控制系统  
**问题持续时间**: 数天  

---

## 问题概述

在将 MoveIt2 的 `MoveGroupInterface` 集成到 BehaviorTree.CPP 行为树节点时，遇到了一系列棘手的问题，主要表现为：

```
[ERROR] Failed to fetch current robot state
[moveit_ros.current_state_monitor]: Didn't receive robot state (joint angles) 
with recent timestamp within X seconds. Requested time XXX, but latest received 
state has time 0.000000.
```

---

## 问题一：SRDF 机器人名称不匹配

### 症状
```
Could not find the 'aubo_i5_robot' joint group in the robot model
```

### 原因
`aubo_robot.srdf` 文件中的机器人名称与 `robot_description` 中的名称不一致。

### 解决方案
修改 `aubo_ros2_driver/aubo_moveit_config/config/aubo_robot.srdf`:
```xml
<!-- 错误 -->
<robot name="aubo_i5_robot">

<!-- 正确 -->
<robot name="aubo_robot">
```

---

## 问题二：CurrentStateMonitor 无法接收 joint_states

### 症状
- `latest received state has time 0.000000`
- MoveGroupInterface 的私有节点订阅了 `/joint_states`，但回调从未被触发
- 直接使用 `node->create_subscription()` 订阅同一话题却能正常接收

### 根本原因
**Executor 没有处理 MoveGroupInterface 的私有节点！**

MoveGroupInterface 在内部创建了一个私有节点（名为 `node_name_private_XXXXX`），这个私有节点有自己的订阅（CurrentStateMonitor）。但如果只把用户节点添加到 executor，私有节点的回调永远不会被处理。

### 错误代码
```cpp
// ❌ 错误：只添加了用户节点，MoveGroupInterface 的私有节点没有被 spin
auto node = std::make_shared<PaintBTNode>();
rclcpp::executors::MultiThreadedExecutor executor;
executor.add_node(node);

std::this_thread::sleep_for(std::chrono::seconds(1));
node->initMoveIt();  // 这里创建 MoveGroupInterface

executor.spin();  // 私有节点的回调不会被处理！
```

### 正确代码
```cpp
// ✅ 正确：在创建 MoveGroupInterface 之前启动 executor
auto node = std::make_shared<PaintBTNode>();

rclcpp::executors::MultiThreadedExecutor executor;
executor.add_node(node);

// 先启动 spin 线程
std::thread spin_thread([&executor]() {
    executor.spin();
});

// 等待 executor 开始运行
std::this_thread::sleep_for(std::chrono::seconds(1));

// 然后再创建 MoveGroupInterface
node->initMoveIt();

spin_thread.join();
```

### 关键洞察
参考 `aubo_i10_moveit_control/src/trajectory_following.cpp` 的做法：
```cpp
auto node = std::make_shared<rclcpp::Node>("trajectory_following_node", ...);
auto move_group = std::make_shared<MoveGroupInterface>(node, "manipulator");

// executor 在 MoveGroupInterface 创建后立即启动
rclcpp::executors::SingleThreadedExecutor executor;
executor.add_node(node);
std::thread spin_thread([&executor]() { executor.spin(); });
```

---

## 问题三：getCurrentState() 超时导致规划极慢

### 症状
- 笛卡尔轨迹规划需要 10-20 秒
- 实际计算只需 0.3 秒，但 `getCurrentState(10.0)` 等待了整整 10 秒

### 原因
`getCurrentState(timeout)` 会等待接收到时间戳足够新的 joint_states 消息。如果在规划期间没有新消息到达，它会一直等待直到超时。

### 错误代码
```cpp
// ❌ 错误：每次都等待新的状态，很慢
auto current_state = move_group_->getCurrentState(10.0);  // 可能等待 10 秒！
if (current_state) {
    move_group_->setStartState(*current_state);
}
```

### 正确代码
```cpp
// ✅ 正确：使用缓存的当前状态，不等待
move_group_->setStartStateToCurrentState();
```

### 对于 RobotTrajectory 转换
```cpp
// ❌ 错误：调用 getCurrentState() 会触发等待
rt.setRobotTrajectoryMsg(*move_group_->getCurrentState(), trajectory);

// ✅ 正确：从轨迹第一个点构建参考状态
moveit::core::RobotState reference_state(move_group_->getRobotModel());
reference_state.setToDefaultValues();
if (!trajectory.joint_trajectory.points.empty()) {
    const auto& first_point = trajectory.joint_trajectory.points[0];
    for (size_t i = 0; i < trajectory.joint_trajectory.joint_names.size(); ++i) {
        reference_state.setJointPositions(
            trajectory.joint_trajectory.joint_names[i], 
            &first_point.positions[i]);
    }
}
rt.setRobotTrajectoryMsg(reference_state, trajectory);
```

---

## 问题四：不必要的互斥锁

### 症状
即使去掉了 `getCurrentState(timeout)` 的调用，消息接收仍然有问题。

### 原因
行为树的行为是顺序执行的，不存在竞争 MoveIt 资源的情况。但代码中的 `std::mutex` 可能与 MoveGroupInterface 内部的同步机制产生冲突。

### 解决方案
移除所有不必要的锁：
```cpp
// ❌ 移除
std::lock_guard<std::mutex> lock(moveit_mutex_);

// ✅ 行为树顺序执行，不需要锁
```

---

## 最终工作代码结构

### paint_bt_node.cpp main()
```cpp
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<PaintBTNode>();

    // 1. 创建 executor 并添加节点
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    
    // 2. 在创建 MoveGroupInterface 之前就启动 spin 线程
    std::thread spin_thread([&executor]() {
        executor.spin();
    });

    // 3. 等待 executor 开始运行
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 4. 初始化 MoveIt2
    node->initMoveIt();

    // 5. 等待 shutdown
    spin_thread.join();

    rclcpp::shutdown();
    return 0;
}
```

### moveit_interface.cpp 关键函数
```cpp
bool MoveItInterface::planCartesianTrajectoryWithVelocityModulation(...)
{
    // 使用缓存状态，不等待
    move_group_->setStartStateToCurrentState();

    double fraction = move_group_->computeCartesianPath(
        waypoints, 0.01, 0.0, trajectory, true);

    if (fraction < 0.9) {
        return false;
    }

    // 从轨迹构建参考状态
    robot_trajectory::RobotTrajectory rt(move_group_->getRobotModel(), group_name_);
    moveit::core::RobotState reference_state(move_group_->getRobotModel());
    reference_state.setToDefaultValues();
    // ... 从 trajectory 第一个点设置关节位置 ...
    rt.setRobotTrajectoryMsg(reference_state, trajectory);

    // 速度调制处理 ...
    
    return true;
}
```

---

## 调试技巧

### 1. 检查话题订阅者
```bash
ros2 topic info /joint_states -v
```
确认 MoveGroupInterface 的私有节点确实订阅了话题。

### 2. 检查消息发布频率
```bash
ros2 topic hz /joint_states
```
确认 joint_states 正常发布（通常 100-200 Hz）。

### 3. 编写测试程序验证
创建独立的测试程序，分步验证：
1. 直接订阅 joint_states 是否能收到
2. MoveGroupInterface 创建是否成功
3. getCurrentState() 是否能获取状态

### 4. 对比工作正常的代码
参考 `trajectory_following.cpp` 等已验证可用的代码，对比初始化顺序和 executor 使用方式。

---

## 经验教训

1. **MoveGroupInterface 有自己的私有节点** - 必须确保 executor 能处理它
2. **先启动 spin，再创建 MoveGroupInterface** - 顺序很重要
3. **避免使用 `getCurrentState(timeout)`** - 使用 `setStartStateToCurrentState()` 代替
4. **行为树顺序执行不需要锁** - 减少不必要的同步开销
5. **参考官方示例和已验证的代码** - 这是最可靠的学习方式

---

## 相关文件

- `/src/chery_paint/chery_paint_ros2/src/paint_bt_node.cpp` - 行为树主节点
- `/src/chery_paint/chery_paint_ros2/src/moveit_interface.cpp` - MoveIt 接口封装
- `/src/aubo_i10_moveit_control/src/trajectory_following.cpp` - 参考实现
- `/src/aubo_ros2_driver/aubo_moveit_config/config/aubo_robot.srdf` - SRDF 配置

---

## 参考资料

- [MoveIt2 MoveGroupInterface 文档](https://moveit.picknik.ai/main/doc/examples/move_group_interface/move_group_interface_tutorial.html)
- [ROS2 Executor 概念](https://docs.ros.org/en/humble/Concepts/About-Executors.html)
- [BehaviorTree.CPP 官方文档](https://www.behaviortree.dev/)
