# AUBO i10 机械臂 MoveIt2 控制工作空间

> 基于 ROS2 Humble 和 MoveIt2 的 AUBO i10 机械臂控制解决方案

**核心特性：**
- 🤖 支持 AUBO 全系列机械臂（i5/i7/i10/i20等）
- 🎯 MoveIt2 高级运动规划（TRRT 算法）
- 🧱 自动场景管理（桌面、墙壁障碍物）
- � 精确速度控制（关节速度级别）
- 📊 实时可视化（RViz）

---

## 🚀 快速开始

### 完整启动流程

```bash
# 启动完整控制环境（包含机械臂、MoveGroup、障碍物、RViz）
cd /home/xuhongwei/AUBO_i10 && source install/setup.bash
ros2 launch aubo_i10_moveit_control aubo_moveit_control.launch.py
```

**自动启动的节点：**
1. ✅ ROS2 Control（连接机械臂 192.168.1.60）
2. ✅ MoveGroup（TRRT 规划器）
3. ✅ Scene Setup（桌面和墙壁障碍物）
4. ✅ RViz 可视化

### 运行控制示例

```bash
# 新终端：基础控制演示
ros2 launch aubo_i10_moveit_control basic_control.launch.py

# 或：CSV轨迹跟随演示
ros2 launch aubo_i10_moveit_control trajectory_following.launch.py

# 或：轨迹跟踪精度分析（记录实际轨迹数据）
ros2 launch aubo_i10_moveit_control trajectory_following_with_analysis.launch.py
```

---

## 📊 轨迹跟随功能

### CSV文件格式
**文件位置：**
- 原始轨迹: `trajectory/trajectory_radians.csv`
- 镜像轨迹: `trajectory/trajectory_radians_mirror.csv`

**格式：** 每行6个值（x,y,z,roll,pitch,yaw）
- **xyz坐标**：毫米（mm）
- **rpy姿态**：弧度（rad）
- **示例点数**：645个

### 速度控制
**方法：** 手动时间戳计算
- 直接重新计算轨迹中每个点的时间戳和速度
- 设置关节速度为 **0.1 rad/s**（约为最大速度的3%）
- 确保匀速运动（加速度设为0）

**调整速度：** 修改 [trajectory_following.cpp](src/aubo_i10_moveit_control/src/trajectory_following.cpp#L269) 中的 `joint_speed` 参数
```cpp
double joint_speed = 0.1;  // rad/s，可调整：0.05=更慢，0.2=更快
```

### 执行流程
1. ✅ 自动加载CSV文件中的轨迹点
2. ✅ 在RViz中显示轨迹路径（绿色线条）
3. ✅ 规划到起点后，等待点击RViz面板中的"Next"按钮
4. ✅ 笛卡尔路径规划完成，在RViz中可视化
5. ✅ 再次点击"Next"按钮后开始执行

⚠️ **启动前检查：**
- ✅ 机械臂已上电并连接到 192.168.1.60
- ✅ 机械臂处于安全位置
- ✅ 已执行 `source install/setup.bash`

### 轨迹分析工具

**1. 滑动窗口误差分析**
```bash
# 采集轨迹数据
ros2 launch aubo_i10_moveit_control trajectory_following_with_analysis.launch.py

# 分析误差（自动对齐+统计）
python3 trajectory/scripts/sliding_window_analysis.py
```

**输出：**
- 5张分析图表（3D对比、误差曲线、姿态误差等）
- 匹配结果CSV文件
- 终端统计摘要

**2. 3D轨迹可视化**
```bash
python3 trajectory/scripts/visualize_trajectories_3d.py
```

**输出：**
- 原始轨迹 vs 镜像轨迹 3D对比图
- 支持鼠标拖拽旋转视角

---

## 📁 工作空间结构

```
AUBO_i10/
├── src/
│   ├── aubo_ros2_driver/              # 官方 AUBO ROS2 驱动包
│   │   ├── aubo_description/          # URDF 模型
│   │   ├── aubo_moveit_config/        # MoveIt2 配置
│   │   └── aubo_ros2_driver/          # 驱动核心
│   │
│   └── aubo_i10_moveit_control/       # 🌟 MoveIt2 控制包
│       ├── src/
│       │   ├── scene_setup_node.cpp       # 场景设置（障碍物）
│       │   ├── basic_control.cpp          # 基础控制演示
│       │   └── trajectory_following.cpp   # CSV轨迹跟随（含速度控制）
│       ├── launch/
│       │   └── aubo_moveit_control.launch.py  # 一键启动
│       └── CMakeLists.txt
│
├── trajectory/                        # 轨迹数据文件
│   ├── trajectory_radians.csv         # 645个原始轨迹点
│   ├── trajectory_radians_mirror.csv  # 645个镜像轨迹点
│   └── scripts/
│       ├── sliding_window_analysis.py     # 滑动窗口误差分析
│       └── visualize_trajectories_3d.py   # 3D轨迹可视化
├── build/                             # 编译输出
├── install/                           # 安装目录
└── log/                               # 日志
```

---

## 🎯 控制示例说明

### 1. Basic Control（基础控制）

**演示内容：**
1. 关节空间运动
2. 笛卡尔空间移动
3. 沿末端坐标系 Z 轴进刀（-10cm）
4. 沿末端坐标系 Z 轴退刀（+10cm）

### 2. Trajectory Following（轨迹跟随）

**核心功能：**
- 从CSV文件加载轨迹点
- 固定末端姿态（垂直向下）
- **精确速度控制**（0.1 rad/s关节速度）
- RViz可视化和交互确认

**速度控制实现：**
```cpp
// 重新计算轨迹时间戳和速度
void setManualTrajectoryTiming(trajectory, max_joint_speed, node);
```
- 完全重写轨迹点的时间戳
- 设置每个点的速度字段（velocities）
- 设置加速度为0（匀速运动）
- 最后一个点速度设为0（停止）

---

## 💻 编程接口

### 基本运动控制

```cpp
#include <moveit/move_group_interface/move_group_interface.h>

// 创建节点和 MoveGroup
auto node = rclcpp::Node::make_shared("control_node");
auto move_group = std::make_shared<MoveGroupInterface>(node, "manipulator");

// 关节空间运动
std::vector<double> joint_values = {0.0, -0.5, 1.0, 0.0, 1.57, 0.0};
move_group->setJointValueTarget(joint_values);
move_group->move();

// 笛卡尔空间运动
geometry_msgs::msg::Pose target;
target.position.x = 0.4;
target.position.y = 0.0;
target.position.z = 0.5;
target.orientation.w = 1.0;
move_group->setPoseTarget(target);
move_group->move();
```

### 笛卡尔路径规划（带速度控制）

```cpp
// 计算笛卡尔路径
std::vector<geometry_msgs::msg::Pose> waypoints;
// ... 添加路径点 ...

moveit_msgs::msg::RobotTrajectory trajectory;
double fraction = move_group->computeCartesianPath(
    waypoints, 0.01, 0.0, trajectory);

// 应用速度控制
double joint_speed = 0.1;  // rad/s
setManualTrajectoryTiming(trajectory, joint_speed, node);

// 执行轨迹
if (fraction > 0.95) {
    MoveGroupInterface::Plan plan;
    plan.trajectory_ = trajectory;
    move_group->execute(plan);
}
```

---  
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

# 查看规划场景信息（障碍物）
ros2 topic echo /monitored_planning_scene

# 查看末端轨迹（由scene_setup_node发布）
ros2 topic echo /ee_trajectory

# 查看控制器列表
ros2 control list_controllers

# 查看硬件接口
ros2 control list_hardware_interfaces

# 查看TF树
ros2 run tf2_tools view_frames

# 测试机械臂网络连接
ping 192.168.1.60

# 单独测试场景配置节点
ros2 run aubo_i10_moveit_control scene_setup_node
```

---

## 🐛 常见问题

### 1. 无法连接机械臂

**问题**：启动后报错 "Failed to connect to robot"

**解决方案**：
- 检查机械臂是否上电并进入就绪状态
- 检查网络连接：`ping 192.168.1.60`
- 检查防火墙设置：`sudo ufw status`
- 确认IP地址配置正确（当前硬编码为 192.168.1.60）

### 2. MoveIt规划失败

**问题**：运动规划失败，机械臂不动

**解决方案**：
- **检查障碍物**：在RViz中确认 scene_setup_node 已成功添加桌子和墙壁
- **检查目标位置**：确保不在障碍物内部或工作空间外
- **增加规划时间**：TRRT算法默认10秒，可在代码中调整
- **查看RViz错误信息**：Motion Planning面板会显示详细失败原因
- **检查关节限位**：确保目标不超出关节运动范围

### 3. 场景障碍物未显示

**问题**：RViz中看不到桌子和墙壁

**解决方案**：
```bash
# 检查scene_setup_node是否运行
ros2 node list | grep scene_setup

# 查看场景话题
ros2 topic echo /monitored_planning_scene --once

# 重启场景配置节点
ros2 run aubo_i10_moveit_control scene_setup_node
```

### 4. 编译错误

**问题**：编译时找不到某些包

**解决方案**：
```bash
# 安装MoveIt2依赖
sudo apt update
sudo apt install ros-humble-moveit \
                 ros-humble-moveit-visual-tools \
                 ros-humble-moveit-ros-planning-interface

# 更新依赖
rosdep update
rosdep install --from-paths src --ignore-src -r -y

# 清理后重新编译
rm -rf build/ install/ log/
colcon build
```

---

## 📚 参考资料

- **MoveIt2官方文档**: https://moveit.picknik.ai/humble/
- **MoveIt2 TRRT规划器**: https://moveit.picknik.ai/humble/doc/examples/motion_planning_api/motion_planning_api_tutorial.html
- **ROS2官方文档**: https://docs.ros.org/en/humble/
- **AUBO SDK文档**: https://docs.aubo-robotics.cn/
- **PlanningScene文档**: https://moveit.picknik.ai/humble/doc/examples/planning_scene/planning_scene_tutorial.html

---

## 📝 开发说明

### 架构设计原则

本项目采用**最小化封装**原则：
1. **环境配置在Launch层**：障碍物、规划器、超时等参数由launch文件和scene_setup_node统一管理
2. **控制逻辑用标准API**：业务代码直接使用MoveIt2原生接口，无需自定义封装
3. **关注点分离**：场景配置（scene_setup_node）与运动控制（basic_control等）分离

### 项目状态

✅ 实体机械臂控制（IP: 192.168.1.60）  
✅ TRRT规划算法（配置文件级别设置）  
✅ 碰撞场景管理（桌子1m×2m + 后墙x=-1.2m）  
✅ 基础控制和轨迹跟随功能  
✅ 简化架构（环境配置分离，直接用MoveIt2 API）

### 配置层次说明

| 配置项 | 配置位置 | 说明 |
|--------|----------|------|
| **障碍物** | `scene_setup_node.cpp` | 桌子、墙壁等固定障碍物 |
| **规划器** | `ompl_planning.yaml` | 默认TRRT，适合障碍物环境 |
| **规划超时** | `launch文件` | MoveGroup参数（10秒） |
| **速度限制** | `控制程序` | 各程序根据需求设置 |

### 添加新控制程序

1. 创建新的cpp文件到 `src/`
2. 直接使用MoveIt2 API（无需设置规划器）：
   ```cpp
   auto node = std::make_shared<rclcpp::Node>("my_control");
   auto move_group = std::make_shared<MoveGroupInterface>(node, "manipulator");
   // 自动使用配置文件中的TRRT规划器
   move_group->setMaxVelocityScalingFactor(0.1);
   // 开始你的控制逻辑
   ```
3. 在CMakeLists.txt添加可执行文件
4. 编译运行

### 贡献指南

详见各子包的README文档

---

## 📄 许可证

本项目使用官方AUBO驱动包，请遵守相关许可协议。

---

**最后更新**: 2026年1月16日
