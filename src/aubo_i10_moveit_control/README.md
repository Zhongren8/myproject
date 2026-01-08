# AUBO i10 MoveIt2 机械臂仿真控制包

这是一个基于**MoveIt2**框架的AUBO i10机械臂仿真控制包，完全使用C++实现，提供完整的运动规划和控制功能。

## 🎯 功能特性

- ✅ 基于MoveIt2的运动规划框架
- ✅ 支持关节空间运动规划
- ✅ 支持笛卡尔空间运动规划
- ✅ 支持笛卡尔路径规划
- ✅ 集成ROS2 Control框架
- ✅ RViz可视化支持
- ✅ OMPL运动规划器集成
- ✅ 纯C++实现

## 📦 软件依赖

本包已经帮你安装了以下依赖：

- ROS2 Humble
- MoveIt2
- ROS2 Control
- ROS2 Controllers
- OMPL (Open Motion Planning Library)
- 相关插件和工具

## 📁 包结构

```
aubo_i10_moveit_control/
├── CMakeLists.txt
├── package.xml
├── README.md
├── src/
│   ├── moveit_control_node.cpp       # MoveIt2控制节点
│   └── moveit_test_motion.cpp        # 测试运动节点
├── config/
│   ├── aubo_i10.srdf                 # 机器人语义描述
│   ├── joint_limits.yaml             # 关节限制
│   ├── kinematics.yaml               # 运动学配置
│   ├── ompl_planning.yaml            # OMPL规划器配置
│   ├── moveit_controllers.yaml       # MoveIt控制器配置
│   ├── ros2_controllers.yaml         # ROS2控制器配置
│   └── moveit.rviz                   # RViz配置
└── launch/
    ├── moveit_demo.launch.py         # MoveIt演示启动文件
    └── test_moveit.launch.py         # 自动测试启动文件
```

## 🚀 编译

```bash
cd /home/xuhongwei/AUBO_i10
colcon build --packages-select aubo_i10_moveit_control aubo_description
source install/setup.bash
```

## 🎮 使用方法

### 方法1: 启动MoveIt演示（交互式）

```bash
source install/setup.bash
ros2 launch aubo_i10_moveit_control moveit_demo.launch.py
```

这将启动：
- Robot State Publisher（机器人状态发布）
- Joint State Publisher（关节状态发布）
- ROS2 Control节点（仿真硬件接口）
- Joint State Broadcaster（关节状态广播）
- Joint Trajectory Controller（关节轨迹控制器）
- MoveIt Move Group节点（运动规划核心）
- RViz2可视化

在RViz中可以交互式地规划和执行运动。

### 方法2: 启动自动测试序列

```bash
source install/setup.bash
ros2 launch aubo_i10_moveit_control test_moveit.launch.py
```

这将启动所有基础节点，并自动执行一系列预定义的测试运动：
1. 移动到Home位置
2. 关节空间运动测试
3. 笛卡尔空间运动测试
4. 笛卡尔路径规划测试（画正方形）
5. 返回Home位置

## 💻 编程接口

### C++ MoveIt接口示例

基于`moveit_control_node.cpp`，你可以在自己的代码中使用以下接口：

```cpp
#include <moveit/move_group_interface/move_group_interface.h>

// 创建MoveGroup接口
auto move_group = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
    node, "aubo_manipulator");

// 移动到命名位置
move_group->setNamedTarget("home");
move_group->move();

// 移动到指定关节位置
std::vector<double> joint_positions = {0.0, -0.5, 0.5, -0.5, 0.5, 0.0};
move_group->setJointValueTarget(joint_positions);
move_group->move();

// 移动到笛卡尔位置
geometry_msgs::msg::Pose target_pose;
target_pose.position.x = 0.3;
target_pose.position.y = 0.2;
target_pose.position.z = 0.5;
target_pose.orientation.w = 1.0;
move_group->setPoseTarget(target_pose);
move_group->move();

// 笛卡尔路径规划
std::vector<geometry_msgs::msg::Pose> waypoints;
// ... 添加路径点
moveit_msgs::msg::RobotTrajectory trajectory;
double fraction = move_group->computeCartesianPath(
    waypoints, 0.01, 0.0, trajectory);
```

## 🔧 配置说明

### SRDF配置 (aubo_i10.srdf)
- 定义了`aubo_manipulator`规划组
- 定义了命名位置：`home`、`up`
- 配置了碰撞检测对

### 运动学配置 (kinematics.yaml)
- 使用KDL运动学求解器
- 配置了求解器超时和精度参数

### OMPL配置 (ompl_planning.yaml)
- 支持多种规划器：RRT、RRTConnect、RRTstar等
- 默认使用RRTConnect规划器

## 📊 支持的规划方式

1. **关节空间规划**
   - 直接指定关节角度
   - 快速高效

2. **笛卡尔空间规划**
   - 指定末端位姿
   - 自动进行逆运动学求解

3. **笛卡尔路径规划**
   - 沿指定路径点移动
   - 适合需要精确路径的任务

4. **命名位置**
   - 预定义的关节配置
   - 快速到达常用位置

## 🎯 预定义位置

在SRDF中定义的命名位置：

- **home**: 全零位置（所有关节角度为0）
- **up**: 竖直向上姿态

你可以使用以下命令移动到这些位置：
```cpp
move_group->setNamedTarget("home");
move_group->move();
```

## 🐛 故障排除

### 问题1: MoveGroup启动失败
**解决方法**:
```bash
# 检查SRDF和URDF是否正确
ros2 param get /move_group robot_description
ros2 param get /move_group robot_description_semantic
```

### 问题2: 运动学求解失败
**原因**: 目标位姿可能超出工作空间或不可达
**解决方法**:
- 检查目标位置是否在机器人工作空间内
- 调整运动学求解器超时时间
- 尝试不同的初始关节配置

### 问题3: 规划失败
**解决方法**:
- 增加规划时间：`move_group->setPlanningTime(10.0)`
- 尝试不同的规划器
- 检查是否存在碰撞

### 问题4: 控制器连接失败
**解决方法**:
```bash
# 检查控制器状态
ros2 control list_controllers

# 重新加载控制器
ros2 control load_controller joint_trajectory_controller
ros2 control set_controller_state joint_trajectory_controller start
```

## 📝 扩展开发

### 添加自定义运动

编辑`src/moveit_test_motion.cpp`或创建新的节点：

```cpp
#include <moveit/move_group_interface/move_group_interface.h>

// 在你的节点中
auto move_group = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
    node, "aubo_manipulator");

// 添加你的运动逻辑
// ...
```

### 添加新的命名位置

编辑`config/aubo_i10.srdf`：

```xml
<group_state name="my_position" group="aubo_manipulator">
  <joint name="shoulder_joint" value="0.5"/>
  <joint name="upperArm_joint" value="-1.0"/>
  <!-- ... 其他关节 -->
</group_state>
```

### 调整规划参数

编辑`config/ompl_planning.yaml`以调整规划器参数。

## 📚 参考资源

- [MoveIt2官方文档](https://moveit.picknik.ai/humble/index.html)
- [ROS2 Control文档](https://control.ros.org/)
- [OMPL文档](https://ompl.kavrakilab.org/)

## 🔍 常用命令

```bash
# 查看话题列表
ros2 topic list

# 查看MoveGroup状态
ros2 topic echo /move_group/status

# 查看关节状态
ros2 topic echo /joint_states

# 查看可用的规划组
ros2 param get /move_group planning_plugin

# 查看控制器列表
ros2 control list_controllers
```

## 📖 MoveIt2核心概念

- **Planning Group**: 规划组，定义一组需要协同运动的关节
- **End Effector**: 末端执行器，机器人手臂末端
- **Planning Scene**: 规划场景，包含机器人和环境的完整描述
- **Motion Planner**: 运动规划器，计算从起点到终点的路径
- **Trajectory**: 轨迹，包含时间戳的一系列关节位置

## 🎓 学习建议

1. **先运行演示**: 使用`moveit_demo.launch.py`熟悉MoveIt界面
2. **查看测试代码**: 研究`moveit_test_motion.cpp`了解API用法
3. **修改测试**: 修改测试运动，实验不同的运动方式
4. **创建自己的节点**: 基于示例创建自己的机械臂控制程序

## 📄 许可证

Apache-2.0

## 👤 作者

xuhongwei

---

**祝你使用愉快！如有问题，请查看MoveIt2官方文档或提交Issue。**
