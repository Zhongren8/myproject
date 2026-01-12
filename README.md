# AUBO i10 机械臂MoveIt2控制工作空间

> 基于 ROS2 Humble 和 MoveIt2 的 AUBO i10 机械臂完整控制解决方案

这是一个面向实体机械臂的专业控制工作空间，整合了官方AUBO ROS2驱动包和自定义MoveIt2控制功能。

**核心特性：**
- 🤖 支持 AUBO 全系列机械臂（i5/i7/i10/i20等）
- 🎯 基于 MoveIt2 的高级运动规划
- 🔌 一键启动，IP已配置（192.168.1.60）
- 📊 实时可视化与监控
- 🚀 即插即用的控制示例

---

## 🚀 快速开始

### 启动机械臂控制

```bash
# 终端1：启动控制环境（IP已硬编码为192.168.1.60）
cd /home/xuhongwei/AUBO_i10 && source install/setup.bash
ros2 launch aubo_i10_moveit_control aubo_moveit_control.launch.py

# 终端2：启动控制示例
cd /home/xuhongwei/AUBO_i10 && source install/setup.bash
ros2 launch aubo_i10_moveit_control basic_control.launch.py
```

⚠️ **启动前检查清单：**
1. ✅ 机械臂已上电
2. ✅ 网络连接正常（`ping 192.168.1.60` 能通）
3. ✅ 机械臂处于安全位置
4. ✅ 已执行 `source install/setup.bash`

---

## 📁 工作空间结构

```
AUBO_i10/
├── src/
│   ├── aubo_ros2_driver/              # 官方AUBO ROS2驱动包
│   │   ├── aubo_description/          # 机器人URDF模型
│   │   ├── aubo_moveit_config/        # MoveIt2配置（SRDF、运动学等）
│   │   ├── aubo_msgs/                 # 消息定义
│   │   ├── aubo_dashboard_msgs/       # 仪表板消息
│   │   └── aubo_ros2_driver/          # 驱动核心
│   │
│   └── aubo_i10_moveit_control/       # 🌟 自定义MoveIt2控制包
│       ├── src/
│       │   ├── basic_control.cpp          # 基础控制演示节点
│       │   └── trajectory_following.cpp   # 轨迹跟随节点（椭圆弧）
│       ├── launch/
│       │   ├── aubo_moveit_control.launch.py  # 完整控制环境启动
│       │   ├── basic_control.launch.py        # 基础控制启动
│       │   └── trajectory_following.launch.py # 轨迹跟随启动
│       ├── package.xml
│       └── CMakeLists.txt
│
├── build/                             # 编译输出
├── install/                           # 安装目录
└── log/                               # 日志文件
```

---

## 🎯 功能特性

### 官方驱动包功能
- ✅ AUBO全系列机械臂的URDF模型
- ✅ 完整的MoveIt2配置（SRDF、运动学、规划器）
- ✅ ROS2控制器集成（Joint Trajectory Controller）
- ✅ 硬件接口支持（实体机械臂通信）
- ✅ 仪表板服务（机械臂状态查询）

### 自定义控制包功能
- ✅ 基于MoveIt2的纯C++实现
- ✅ 关节空间运动规划
- ✅ 笛卡尔空间运动（椭圆弧轨迹跟随）
- ✅ 一键启动完整控制环境
- ✅ 循环运动演示（关节+笛卡尔+末端轴移动）
- ✅ 实时可视化（RViz + MoveIt）
- ✅ 支持实体机械臂控制

---

## 📋 详细使用说明

### 环境要求

- **操作系统**: Ubuntu 22.04
- **ROS版本**: ROS2 Humble
- **MoveIt版本**: MoveIt2 v2.5.0+
- **硬件**: AUBO i10 机械臂
- **网络**: 机械臂IP需配置为 192.168.1.60

### 1. 编译工作空间

```bash
cd /home/xuhongwei/AUBO_i10
colcon build
source install/setup.bash
```

### 2. 启动实体机械臂控制

#### 方式一：基础控制演示（推荐入门）

```bash
# 终端1：启动控制环境
ros2 launch aubo_i10_moveit_control aubo_moveit_control.launch.py

# 终端2：启动基础控制
ros2 launch aubo_i10_moveit_control basic_control.launch.py
```

**演示内容：**
1. 移动到 home 位置
2. 关节空间运动
3. 笛卡尔空间移动
4. 末端工具沿Z轴进刀（-10cm）
5. 末端工具沿Z轴退刀（+10cm）
6. 循环执行

#### 方式二：轨迹跟随演示（高级）

```bash
# 终端1：启动控制环境
ros2 launch aubo_i10_moveit_control aubo_moveit_control.launch.py

# 终端2：启动轨迹跟随
ros2 launch aubo_i10_moveit_control trajectory_following.launch.py
```

**演示内容：**
- 椭圆弧轨迹运动（30个路径点）
- 长半轴：8cm，短半轴：5cm
- 角度范围：0° ~ 270°

### 3. 使用其他型号机械臂

```bash
# 使用 aubo_i5
ros2 launch aubo_i10_moveit_control aubo_moveit_control.launch.py aubo_type:=aubo_i5

# 使用 aubo_i20  
ros2 launch aubo_i10_moveit_control aubo_moveit_control.launch.py aubo_type:=aubo_i20
```

### 4. 修改机械臂IP地址

如需修改IP，请编辑以下文件：

[`src/aubo_i10_moveit_control/launch/aubo_moveit_control.launch.py`](src/aubo_i10_moveit_control/launch/aubo_moveit_control.launch.py)

找到第77行，修改 `default_value`:
```python
DeclareLaunchArgument(
    "robot_ip",
    default_value="192.168.1.60",  # 修改此处
    description="实体机器人IP地址",
)
```

---

## 💻 编程接口示例

### 基本运动控制

```cpp
#include <moveit/move_group_interface/move_group_interface.h>

auto node = rclcpp::Node::make_shared("my_control_node");
auto move_group = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
    node, "manipulator");

// 1. 移动到预定义位置
move_group->setNamedTarget("home");
move_group->move();

// 2. 设置关节角度
std::vector<double> joint_values = {0.5, -1.0, 1.5, 0.0, 1.57, 0.0};
move_group->setJointValueTarget(joint_values);
move_group->move();

// 3. 设置末端执行器位姿
geometry_msgs::msg::Pose target_pose;
target_pose.position.x = 0.4;
target_pose.position.y = 0.0;
target_pose.position.z = 0.5;
target_pose.orientation.w = 1.0;
move_group->setPoseTarget(target_pose);
move_group->move();
```

### 笛卡尔路径规划

```cpp
std::vector<geometry_msgs::msg::Pose> waypoints;
// 生成路径点...
for (int i = 0; i < num_points; ++i) {
    geometry_msgs::msg::Pose pose;
    pose.position.x = center_x + radius * cos(angle);
    pose.position.y = center_y + radius * sin(angle);
    pose.position.z = center_z;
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

**可用规划组**：`manipulator`  
**预定义位置**：`home`, `up`

详细API文档：[aubo_i10_moveit_control/README.md](src/aubo_i10_moveit_control/README.md)

---

## 🔧 常用命令

### 编译相关

```bash
# 编译所有包
colcon build

# 编译指定包
colcon build --packages-select aubo_i10_moveit_control

# 清理编译缓存
rm -rf build install log

# 加载环境变量
source install/setup.bash
```

### 调试命令

```bash
# 查看话题列表
ros2 topic list

# 查看关节状态
ros2 topic echo /joint_states

# 查看MoveGroup状态
ros2 topic echo /move_group/status

# 查看控制器列表
ros2 control list_controllers

# 查看硬件接口
ros2 control list_hardware_interfaces

# 查看TF树
ros2 run tf2_tools view_frames

# 测试网络连接
ping 192.168.1.60
```

---

## 🐛 常见问题

### 1. 无法连接机械臂

**问题**：启动后报错 "Failed to connect to robot"

**解决方案**：
- 检查机械臂是否上电
- 检查网络连接：`ping 192.168.1.60`
- 检查防火墙设置
- 确认IP地址是否正确

### 2. MoveIt规划失败

**问题**：运动规划失败，机械臂不动

**解决方案**：
- 检查目标位置是否在工作空间内
- 检查是否存在碰撞
- 增加规划时间：`move_group->setPlanningTime(10.0);`
- 查看RViz中的错误信息

### 3. 编译错误

**问题**：编译时找不到某些包

**解决方案**：
```bash
# 安装依赖
sudo apt update
sudo apt install ros-humble-moveit ros-humble-moveit-visual-tools

# 更新rosdep
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

---

## 📚 参考资料

- **MoveIt2官方文档**: https://moveit.picknik.ai/humble/
- **ROS2官方文档**: https://docs.ros.org/en/humble/
- **AUBO SDK文档**: https://docs.aubo-robotics.cn/
- **项目仓库**: `/home/xuhongwei/AUBO_i10`

---

## 📝 开发说明

### 项目状态

✅ 实体机械臂控制已配置完成  
✅ IP地址已硬编码为 192.168.1.60  
✅ 基础控制和轨迹跟随功能已实现  

### 贡献指南

详见各子包的README文档

---

## 📄 许可证

本项目使用官方AUBO驱动包，请遵守相关许可协议。

---

**最后更新**: 2026年1月12日
