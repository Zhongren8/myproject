# AUBO i10 MoveIt2 机械臂控制包

> 基于 MoveIt2 框架的 AUBO i10 机械臂控制包，纯C++实现，支持实体机械臂控制

---

## 📦 功能特性

- ✅ 基于 MoveIt2 的运动规划
- ✅ 关节空间运动规划
- ✅ 笛卡尔空间路径规划
- ✅ 流水式循环执行
- ✅ RViz 实时可视化
- ✅ 实体机械臂连接支持（IP: 192.168.1.60）
- ✅ 椭圆弧轨迹跟随演示

---

## 📁 包结构

```
aubo_i10_moveit_control/
├── CMakeLists.txt
├── package.xml
├── README.md
├── launch/
│   ├── aubo_moveit_control.launch.py  # 完整控制环境启动
│   ├── basic_control.launch.py        # 基础控制演示
│   └── trajectory_following.launch.py # 轨迹跟随演示
└── src/
    ├── basic_control.cpp              # 基础控制节点
    └── trajectory_following.cpp       # 轨迹跟随节点
```

---

## 🚀 快速开始

### 1. 编译功能包

```bash
cd ~/AUBO_i10
colcon build --packages-select aubo_i10_moveit_control
source install/setup.bash
```

### 2. 启动控制环境（终端1）

```bash
# IP已硬编码为192.168.1.60，无需传参
ros2 launch aubo_i10_moveit_control aubo_moveit_control.launch.py
```

**这将启动**：
- 🔌 ROS2 Control Node（连接实体机械臂）
- 📡 Joint State Broadcaster
- 🎮 Joint Trajectory Controller  
- 🤖 Robot State Publisher
- 🧠 MoveGroup（运动规划服务）
- 📊 RViz2（可视化界面）
- 🔗 TF Static Publisher

### 3. 启动控制节点（终端2）

#### 方式A：基础控制演示

```bash
ros2 launch aubo_i10_moveit_control basic_control.launch.py
```

**演示内容**：循环执行5个步骤
1. 回到初始位姿 (`home`)
2. 关节空间移动
3. 笛卡尔空间移动
4. 末端进刀（沿Z轴向下10cm）
5. 末端退刀（沿Z轴向上10cm）

#### 方式B：轨迹跟随演示（椭圆弧）

```bash
ros2 launch aubo_i10_moveit_control trajectory_following.launch.py
```

**演示内容**：
- 椭圆弧轨迹运动（30个路径点）
- 长半轴：8cm，短半轴：5cm
- 角度范围：0° ~ 270°
- 平滑的笛卡尔路径插值

---

## 📝 节点说明

### basic_control_node

**功能**：简单的流水式控制演示

**特点**：
- 使用 while 循环自动执行任务
- 无复杂的定时器和类结构
- 包含可视化和日志输出
- 按 Ctrl+C 退出

**核心代码示例**：
```cpp
// 创建节点和MoveGroup
auto node = rclcpp::Node::make_shared("basic_control_node");
auto move_group = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
    node, "manipulator");

// 设置规划参数
move_group->setPlanningTime(10.0);
move_group->setMaxVelocityScalingFactor(0.5);
move_group->setMaxAccelerationScalingFactor(0.5);

// 执行运动
move_group->setNamedTarget("home");
bool success = move_group->move();
```

### trajectory_following_node

**功能**：笛卡尔空间轨迹跟随演示

**特点**：
- 椭圆弧轨迹生成
- 笛卡尔路径规划
- 路径完成度检查
- 可视化轨迹预览

**核心代码示例**：
```cpp
// 生成椭圆弧路径点
std::vector<geometry_msgs::msg::Pose> waypoints;
for (int i = 0; i < num_points; ++i) {
    double angle = start_angle + i * angle_step;
    geometry_msgs::msg::Pose pose = current_pose;
    pose.position.x = center_x + a * cos(angle);
    pose.position.y = center_y + b * sin(angle);
    waypoints.push_back(pose);
}

// 计算笛卡尔路径
moveit_msgs::msg::RobotTrajectory trajectory;
double fraction = move_group->computeCartesianPath(
    waypoints, 0.005, 0.0, trajectory);

// 执行轨迹
if (fraction > 0.95) {
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    plan.trajectory_ = trajectory;
    move_group->execute(plan);
}
```

---

## 🔧 依赖关系

### 核心依赖

```xml
<depend>rclcpp</depend>
<depend>moveit_ros_planning_interface</depend>
<depend>moveit_visual_tools</depend>
<depend>geometry_msgs</depend>
<depend>std_msgs</depend>
```

### 外部依赖

- `aubo_description` - 机器人URDF模型
- `aubo_moveit_config` - MoveIt2配置文件
- `aubo_ros2_driver` - 硬件驱动

---

## 💡 开发指南

### 代码架构

本包采用**简洁的流水式设计**：
- ✅ 全局变量存储 MoveGroup 和可视化工具
- ✅ 独立函数实现各类运动功能  
- ✅ main 函数中直接使用 while 循环执行
- ✅ 无继承、无定时器、无复杂结构

**适合场景**：
- 学习 MoveIt2 基础
- 快速原型开发
- 简单任务自动化

### 添加新的控制节点

#### 1. 创建源文件

```bash
cd ~/AUBO_i10/src/aubo_i10_moveit_control/src
touch my_control_node.cpp
```

#### 2. 编写控制逻辑

```cpp
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("my_control_node");
    auto move_group = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
        node, "manipulator");
    
    // 你的控制逻辑
    move_group->setNamedTarget("home");
    move_group->move();
    
    rclcpp::shutdown();
    return 0;
}
```

#### 3. 更新 CMakeLists.txt

```cmake
add_executable(my_control_node src/my_control_node.cpp)
ament_target_dependencies(my_control_node 
    rclcpp 
    moveit_ros_planning_interface
)
install(TARGETS my_control_node DESTINATION lib/${PROJECT_NAME})
```

#### 4. 创建 Launch 文件

```python
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='aubo_i10_moveit_control',
            executable='my_control_node',
            output='screen',
        )
    ])
```

---

## 🎓 学习资源

### MoveIt2 核心概念

1. **MoveGroup Interface**: 运动规划的主要接口
2. **Planning Scene**: 碰撞检测和环境建模
3. **Motion Planning**: OMPL规划器配置
4. **Trajectory Execution**: 轨迹执行和控制器接口

### 推荐学习路径

1. 先运行 `basic_control.launch.py`，理解基本流程
2. 阅读 `src/basic_control.cpp` 源码
3. 修改代码，尝试不同的运动
4. 学习 `trajectory_following.cpp` 的笛卡尔规划
5. 开发自己的控制节点

### 重要参数说明

```cpp
// 规划时间（秒）
move_group->setPlanningTime(10.0);

// 速度缩放系数（0.0 ~ 1.0）
move_group->setMaxVelocityScalingFactor(0.5);

// 加速度缩放系数（0.0 ~ 1.0）
move_group->setMaxAccelerationScalingFactor(0.5);

// 目标位置容差（米）
move_group->setGoalPositionTolerance(0.001);

// 目标姿态容差（弧度）
move_group->setGoalOrientationTolerance(0.01);
```

---

## 🔍 调试技巧

### 查看规划结果

```cpp
moveit::planning_interface::MoveGroupInterface::Plan plan;
bool success = (move_group->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
if (success) {
    RCLCPP_INFO(node->get_logger(), "Planning succeeded!");
    move_group->execute(plan);
} else {
    RCLCPP_ERROR(node->get_logger(), "Planning failed!");
}
```

### 打印机械臂状态

```cpp
// 当前关节角度
auto joint_values = move_group->getCurrentJointValues();
for (size_t i = 0; i < joint_values.size(); ++i) {
    RCLCPP_INFO(node->get_logger(), "Joint %zu: %f", i, joint_values[i]);
}

// 当前末端位姿
auto current_pose = move_group->getCurrentPose().pose;
RCLCPP_INFO(node->get_logger(), "Position: [%f, %f, %f]",
    current_pose.position.x, current_pose.position.y, current_pose.position.z);
```

### 可视化调试

在RViz中：
1. 显示 Planning Scene（碰撞对象）
2. 显示 Motion Planning（规划路径）
3. 显示 Robot State（机械臂状态）
4. 使用 Interactive Markers 测试目标位置

---

## 📊 性能优化

### 提高规划成功率

```cpp
// 增加规划时间
move_group->setPlanningTime(15.0);

// 增加规划尝试次数
move_group->setNumPlanningAttempts(10);

// 使用不同的规划器
move_group->setPlannerId("RRTConnect");
```

### 提高执行速度

```cpp
// 提高速度（注意安全！）
move_group->setMaxVelocityScalingFactor(0.8);
move_group->setMaxAccelerationScalingFactor(0.8);

// 减少路径点数量（笛卡尔路径）
double eef_step = 0.01;  // 增大步长
```

---

## 🐛 常见问题

### 1. 规划失败

**原因**：目标位置不可达或存在碰撞

**解决**：
- 检查目标位置是否在工作空间内
- 增加规划时间和尝试次数
- 检查RViz中的碰撞信息

### 2. 机械臂不动

**原因**：控制器未连接或未激活

**解决**：
```bash
# 检查控制器状态
ros2 control list_controllers

# 应该看到：
# joint_trajectory_controller[active]
# joint_state_broadcaster[active]
```

### 3. 编译错误

**原因**：缺少依赖

**解决**：
```bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select aubo_i10_moveit_control
```

---

## 🔗 相关链接

- **父项目README**: [../../README.md](../../README.md)
- **MoveIt2文档**: https://moveit.picknik.ai/humble/
- **官方AUBO驱动**: `../aubo_ros2_driver/`

---

**维护者**: AUBO Robotics Team  
**最后更新**: 2026年1月12日
