# AUBO i10 机械臂 MoveIt2 控制工作空间

> 基于 ROS2 Humble 和 MoveIt2 的 AUBO i10 机械臂控制解决方案

**核心特性：**
- 🤖 支持 AUBO 全系列机械臂（i5/i7/i10/i20等）
- 🎯 MoveIt2 高级运动规划（TRRT 算法）
- 🧱 自动场景管理（桌面、墙壁障碍物）
- ⚡ 精确速度控制（关节速度级别）
- 📊 实时可视化（RViz）
- 📈 轨迹跟踪分析（位置与姿态误差分析）
- 🌳 **C++ BehaviorTree.CPP 喷漆系统**（Groot2 可视化 + 多线程架构）
- 📷 **Mech-Eye 3D 相机集成**（点云/深度/彩色图像 + 手眼标定）
- 🔧 **NICP点云配准**（自动计算喷漆轨迹）
- 🎯 **TCP工具偏移**（灵活调整末端工具位置）
- 🌐 **WiFi/有线网络自适应控制**（动态调整控制频率）
- 📝 **末端轨迹自动记录**（CSV格式，含位姿数据）

---

## 💻 系统要求

### 操作系统
- **Ubuntu 22.04 LTS** (Jammy Jellyfish)
- Linux Kernel 5.15+

### ROS2 版本
- **ROS2 Humble Hawksbill**

---

## 📦 依赖安装

### 1. 系统依赖包

```bash
# 更新包列表
sudo apt update

# ROS2 Humble 基础组件
sudo apt install -y \
    ros-humble-desktop \
    ros-humble-ros-base \
    ros-humble-ros2-control \
    ros-humble-ros2-controllers \
    ros-humble-controller-manager \
    ros-humble-joint-state-publisher \
    ros-humble-joint-state-publisher-gui \
    ros-humble-robot-state-publisher \
    ros-humble-xacro

# MoveIt2 核心
sudo apt install -y \
    ros-humble-moveit \
    ros-humble-moveit-ros-planning-interface \
    ros-humble-moveit-core \
    ros-humble-moveit-visual-tools \
    ros-humble-moveit-planners \
    ros-humble-moveit-simple-controller-manager

# TF2 变换库
sudo apt install -y \
    ros-humble-tf2 \
    ros-humble-tf2-ros \
    ros-humble-tf2-geometry-msgs \
    ros-humble-tf2-eigen

# 行为树框架
sudo apt install -y \
    ros-humble-behaviortree-cpp-v3

# 图像处理和点云处理
sudo apt install -y \
    ros-humble-cv-bridge \
    ros-humble-image-transport \
    ros-humble-sensor-msgs \
    libopencv-dev \
    python3-opencv

# PCL点云库（用于点云处理）
sudo apt install -y \
    libpcl-dev \
    ros-humble-pcl-conversions \
    ros-humble-pcl-ros

# 可视化工具
sudo apt install -y \
    ros-humble-rviz2 \
    ros-humble-rqt \
    ros-humble-rqt-common-plugins

# 构建工具
sudo apt install -y \
    python3-colcon-common-extensions \
    python3-rosdep \
    python3-vcstool \
    git \
    cmake \
    build-essential

# Python 依赖（用于轨迹分析）
sudo apt install -y \
    python3-pip \
    python3-numpy \
    python3-matplotlib \
    python3-pandas \
    python3-scipy

# 网络工具（用于机器人连接测试）
sudo apt install -y \
    net-tools \
    iputils-ping \
    curl
```

### 2. Mech-Eye 3D 相机 SDK

```bash
# 安装 Mech-Eye SDK 2.5.4+（必需）
# 1. 从梅卡曼德官网下载 Mech-Eye SDK
#    https://www.mech-mind.com/download/

# 2. 安装SDK（根据官方文档）
sudo dpkg -i MechEye-2.5.4-Linux-x86_64.deb

# 3. 验证安装
ls /opt/mech-mind/mech-eye-sdk/
```

### 3. Groot2（行为树可视化工具 - 可选）

```bash
# 下载 Groot2
# 地址: https://www.behaviortree.dev/groot/

# 解压并运行（无需安装）
chmod +x Groot2
./Groot2
```

### 4. rosdep 初始化（如果首次安装ROS2）

```bash
# 初始化 rosdep
sudo rosdep init
rosdep update

# 安装工作空间依赖
cd /home/xuhongwei/AUBO_i10
rosdep install --from-paths src --ignore-src -r -y
```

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
ros2 run aubo_i10_moveit_control basic_control

# 或：CSV轨迹跟随演示
ros2 launch aubo_i10_moveit_control trajectory_following.launch.py

# 或：轨迹跟踪精度分析（记录实际轨迹数据）
ros2 launch aubo_i10_moveit_control trajectory_following_with_analysis.launch.py
```

### 运行喷漆系统（C++ BehaviorTree.CPP 架构 + Mech-Eye 相机）

```bash
# 终端1: 一键启动完整系统（机器人 + MoveIt2 + Mech-Eye 相机）
ros2 launch chery_paint_bring_up system.launch.py

# 可选：禁用相机启动
ros2 launch chery_paint_bring_up system.launch.py enable_camera:=false

# 终端2: 启动行为树喷漆节点（包含轨迹服务节点）
ros2 launch chery_paint_bring_up bt_node.launch.py

# 终端3: 发送喷漆命令
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand "{command: 'paint'}"

# 手动控制轨迹记录（可选，喷漆任务会自动记录）
ros2 service call /trajectory_control chery_paint_msg/srv/SendCommand "{command: 'start'}"   # 开始记录
ros2 service call /trajectory_control chery_paint_msg/srv/SendCommand "{command: 'stop'}"    # 停止记录
ros2 service call /trajectory_control chery_paint_msg/srv/SendCommand "{command: 'save_to_file'}"  # 保存到文件
ros2 service call /trajectory_control chery_paint_msg/srv/SendCommand "{command: 'reset'}"   # 重置轨迹

# 查看相机话题
ros2 topic list | grep mechmind

# 点云数据采集（带可视化预览和用户确认）
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand "{command: 'capture_point_cloud'}"

# 循环采集点云（每轮等待用户确认）
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand "{command: 'capture_point_cloud -l -v'}"

# 可选：启用 Groot2 实时监控（需 Groot2 PRO）
# 1. 修改 chery_paint_bring_up/config/task_config.yaml
#    设置: groot_monitoring: true
# 2. 重新启动 bt_node
# 3. 在 Groot2 中连接到 localhost:1667
```

**核心特性**:
- 🚀 C++ BehaviorTree.CPP 实现（高性能）
- 📊 Groot2 实时可视化监控
- 🧵 MultiThreadedExecutor 多线程架构
- 📁 XML 定义的行为树（易于修改）
- 🔌 服务通信架构（轨迹服务器 + 行为树客户端）
- ⚡ 可配置速度参数（cartesian_speed）
- 📷 Mech-Eye 3D 相机集成（点云/深度/彩色图像）
- 🔗 手眼标定TF自动发布（Eye-in-Hand）
- 📝 **末端轨迹记录**（自动记录并保存到CSV）
- 🎯 **点云数据采集**（自动TF转换 + 可视化预览 + 用户确认）

详细文档：[src/chery_paint/README.md](src/chery_paint/README.md)

---

## 📷 点云数据采集

### 功能概述
系统集成 Mech-Eye 3D 相机，支持自动化点云数据采集，包括坐标转换、可视化预览和文件保存。

### 采集流程
1. **移动到拍照位置**: 机械臂自动移动到预定义的左右拍照位姿
2. **触发相机拍照**: 调用相机服务获取点云数据
3. **坐标系转换**: 自动将点云从相机坐标系 (`mechmind_camera`) 转换到机械臂坐标系 (`base_link`)
4. **可视化预览**: PCL Visualizer 全屏显示左右点云（俯视视角，并排布局）
5. **用户确认**: 查看点云质量后决定是否保存
6. **保存文件**: 保存为 PCD 格式到时间戳命名的文件夹

### 使用示例

```bash
# 单次采集（带可视化预览和用户确认）
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand \
  "{command: 'capture_point_cloud'}"

# 循环采集（无需每次确认）
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand \
  "{command: 'capture_point_cloud -l'}"

# 循环采集 + 用户确认模式
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand \
  "{command: 'capture_point_cloud -l -v'}"
# 提示: 按 Enter/y 继续 | 按 q 退出
```

### 数据保存格式

**保存路径**: `/home/xuhongwei/AUBO_i10/point_cloud_data/`

**文件结构**:
```
point_cloud_data/
├── 20260202_143052/          # 时间戳文件夹 (YYYYMMDD_HHMMSS)
│   ├── left.pcd              # 左侧点云（base_link坐标系）
│   └── right.pcd             # 右侧点云（base_link坐标系）
├── 20260202_145821/
│   ├── left.pcd
│   └── right.pcd
└── ...
```

**文件格式**:
- **格式**: PCL PCD 二进制格式（压缩）
- **坐标系**: base_link（机械臂基座标系）
- **数据**: XYZ 坐标 + RGB 颜色
- **典型大小**: 约 20-30 MB/文件

### 核心特性

- ✅ **自动 TF 转换**: 点云自动从相机坐标系转换到机械臂坐标系
- ✅ **严格验证**: TF 转换失败则任务失败，确保数据质量
- ✅ **可视化预览**: 全屏 PCL Visualizer，俯视视角，左右并排显示
- ✅ **用户确认**: 预览后决定是否保存，避免保存无效数据
- ✅ **循环支持**: 支持单次/循环/循环+确认三种模式
- ✅ **时间戳管理**: 自动创建带时间戳的文件夹，便于数据追溯

### 前置条件

1. ✅ Mech-Eye 相机已启动并发布点云话题 (`/mechmind/point_cloud`)
2. ✅ TF 树完整（包含 `mechmind_camera` → `base_link` 变换）
3. ✅ 命名位姿已配置（`point_cloud_capture_left`, `point_cloud_capture_right`）
4. ✅ 保存目录可写权限

---

## 📊 轨迹跟随功能

### CSV文件格式
**文件位置：**
- 原始轨迹: `trajectory/trajectory_radians.csv`
- 镜像轨迹: `trajectory/trajectory_radians_mirror.csv`

**格式：** 每行6个值（x,y,z,roll,pitch,yaw）
- **xyz坐标**：毫米（mm）
- **rpy姿态**：弧度（rad）
- **示例行**：`477.916742,-166.917097,272.791589,3.069469,-0.067424,0.036130`
- **轨迹点数**：645个

### 实验数据记录
工作空间包含多次实验的轨迹跟踪数据：
- `trajectory/01161418/` - 2026年1月16日14:18实验数据
- `trajectory/01161451_mirror/` - 2026年1月16日14:51镜像轨迹实验
- `trajectory/01191423/` - 2026年1月19日14:23实验数据
- `trajectory/01191423_mirror/` - 2026年1月19日14:59镜像轨迹实验

每个目录包含：
- `expected_trajectory.csv` - 期望轨迹（位姿）
- `actual_trajectory.csv` - 实际执行轨迹（位姿）
- 误差分析图表（PNG格式）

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

**0. 喷漆任务自动记录**

喷漆行为树任务会**自动记录末端轨迹**并保存到文件：
```bash
# 执行喷漆任务（自动记录轨迹）
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand "{command: 'paint'}"

# 轨迹自动保存到: /home/xuhongwei/AUBO_i10/trajectory/<MMDDHHmm>/tracking_data_<timestamp>.csv
# 格式: timestamp,x,y,z,roll,pitch,yaw
# - timestamp: 原始ROS时间戳（秒）
# - x,y,z: 位置（米）
# - roll,pitch,yaw: 姿态（弧度）
```

**手动控制轨迹记录服务：**
```bash
# 开始记录（50Hz采样）
ros2 service call /trajectory_control chery_paint_msg/srv/SendCommand "{command: 'start'}"

# 停止记录
ros2 service call /trajectory_control chery_paint_msg/srv/SendCommand "{command: 'stop'}"

# 保存到CSV文件
ros2 service call /trajectory_control chery_paint_msg/srv/SendCommand "{command: 'save_to_file'}"

# 清空轨迹数据
ros2 service call /trajectory_control chery_paint_msg/srv/SendCommand "{command: 'reset'}"
```

**1. 滑动窗口误差分析**
```bash
# 采集轨迹数据（执行轨迹时自动记录期望值与实际值）
ros2 launch aubo_i10_moveit_control trajectory_following_with_analysis.launch.py

# 分析误差（自动对齐+统计）
cd /home/xuhongwei/AUBO_i10/trajectory/scripts
python3 sliding_window_analysis.py
```

**输出：**
- 5张分析图表（3D对比、位置误差曲线、姿态误差曲线等）
- 匹配结果CSV文件（包含对齐后的期望与实际轨迹）
- 终端统计摘要（均值、标准差、最大误差等）

**2. 误差分布分析**
```bash
python3 analyze_error_distribution.py
```

**输出：**
- 误差分布直方图
- 统计特性分析

**3. 3D轨迹可视化**
```bash
python3 visualize_trajectories_3d.py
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
│   │   ├── aubo_ros2_driver/          # 驱动核心
│   │   ├── aubo_msgs/                 # 消息定义
│   │   ├── aubo_dashboard_msgs/       # 仪表板消息
│   │   ├── aubo_gazebo/               # Gazebo 仿真
│   │   └── ros_joints_plan/           # 关节规划
│   │
│   └── aubo_i10_moveit_control/       # 🌟 MoveIt2 控制包
│       ├── src/
│       │   ├── scene_setup_node.cpp               # 场景设置（障碍物）
│       │   ├── basic_control.cpp                  # 基础控制演示
│       │   ├── trajectory_following.cpp           # CSV轨迹跟随
│       │   └── trajectory_following_with_analysis.cpp  # 轨迹跟随+数据记录
│       ├── launch/
│       │   ├── aubo_moveit_control.launch.py      # 一键启动（全套环境）
│       │   ├── trajectory_following.launch.py     # 轨迹跟随启动
│       │   └── trajectory_following_with_analysis.launch.py  # 带分析启动
│       ├── config/
│       │   └── aubo_i10.yaml                      # 机械臂配置
│       └── CMakeLists.txt
│
│   └── chery_paint/                   # 🎨 BehaviorTree.CPP 喷漆系统
│       ├── chery_paint_ros2/          # C++ 行为树实现（核心）
│       │   ├── src/
│       │   │   ├── paint_bt_node.cpp              # 行为树管理节点（多线程）
│       │   │   ├── moveit_interface.cpp           # MoveIt2 封装（线程安全）
│       │   │   ├── scene_trajectory_node.cpp      # 场景设置与轨迹记录
│       │   │   ├── trajectory_server_node.cpp     # 轨迹服务器节点（加载CSV）
│       │   │   └── behaviors/                     # 行为节点实现
│       │   │       ├── move_to_named_pose.cpp
│       │   │       ├── get_paint_trajectory.cpp   # 轨迹服务客户端
│       │   │       ├── execute_paint_trajectory.cpp
│       │   │       ├── delay_action.cpp
│       │   │       └── register_behaviors.cpp
│       │   ├── include/chery_paint_ros2/
│       │   │   ├── behaviors.hpp                  # 行为基类定义
│       │   │   └── moveit_interface.hpp           # MoveIt2 接口类
│       │   ├── tasks/                         # XML 行为树任务定义
│       │   │   ├── paint_task.xml                 # 喷漆任务
│       │   │   ├── reset_task.xml                 # 复位任务
│       │   │   ├── test_task.xml                  # 测试任务
│       │   │   └── tree_nodes_model.xml           # Groot2 节点模型
│       │   ├── CMakeLists.txt
│       │   └── package.xml
│       ├── chery_paint_msg/           # 消息/服务定义
│       │   └── srv/
│       │       ├── SendCommand.srv                # 命令服务
│       │       └── GetPaintTrajectory.srv         # 轨迹服务
│       └── chery_paint_bring_up/      # 启动文件
│           ├── launch/
│           │   ├── system.launch.py               # 系统环境启动（包含相机）
│           │   ├── bt_node.launch.py              # 行为树+轨迹服务节点启动
│           │   └── test_moveit_basic.launch.py
│           └── config/
│               ├── system_config.yaml             # 系统配置（包含相机）
│               ├── task_config.yaml               # 任务配置（轨迹路径+Groot2）
│               └── handeye_result.yaml            # 手眼标定结果
│
├── trajectory/                        # 轨迹数据与分析
│   ├── trajectory_radians.csv         # 645点原始轨迹（xyz-mm, rpy-rad）
│   ├── trajectory_radians_mirror.csv  # 645点镜像轨迹
│   ├── 01161418/                      # 实验数据（2026-01-16 14:18）
│   ├── 01161451_mirror/               # 实验数据（镜像）
│   ├── 01191423/                      # 实验数据（2026-01-19 14:23）
│   ├── 01191423_mirror/               # 实验数据（镜像）
│   └── scripts/
│       ├── sliding_window_analysis.py     # 滑动窗口误差分析
│       ├── analyze_error_distribution.py  # 误差分布分析
│       └── visualize_trajectories_3d.py   # 3D轨迹可视化
│
├── references/                        # 参考项目
│   ├── easy_handeye2/                 # 手眼标定
│   ├── nav_-pick/                     # 导航与抓取
│   └── moveit2_handeye_calib/         # MoveIt2手眼标定
│
├── build/                             # 编译输出
├── install/                           # 安装目录
├── log/                               # 日志（包含大量构建历史）
├── 目前.txt                           # 当前状态笔记
└── README.md                          # 本文档
```

---

## 🎯 控制示例说明

### 1. Scene Setup Node（场景配置节点）

**功能：**
- 自动添加桌面障碍物（1m×2m）
- 添加后墙障碍物（x=-1.2m）
- 发布末端轨迹到 `/ee_trajectory` 话题
- 由 `aubo_moveit_control.launch.py` 自动启动

### 2. Basic Control（基础控制）

**演示内容：**
1. 关节空间运动
2. 笛卡尔空间移动
3. 沿末端坐标系 Z 轴进刀（-10cm）
4. 沿末端坐标系 Z 轴退刀（+10cm）

**使用方法：**
```bash
ros2 run aubo_i10_moveit_control basic_control
```

### 3. Trajectory Following（轨迹跟随）

**核心功能：**
- 从CSV文件加载轨迹点（xyz坐标+rpy姿态）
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

### 4. Trajectory Following with Analysis（轨迹跟随+分析）

**功能增强：**
- 在执行轨迹的同时记录实际轨迹数据
- 记录内容：期望位姿（xyz+rpy）+ 实际位姿（xyz+rpy）
- 数据保存为CSV格式，便于后续分析
- 支持多次实验对比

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

# 查看末端轨迹（由scene_trajectory_node发布）
ros2 topic echo /ee_trajectory

# 查看控制器列表
ros2 control list_controllers

# 查看硬件接口
ros2 control list_hardware_interfaces

# 查看TF树
ros2 run tf2_tools view_frames

# 测试机械臂网络连接
ping 192.168.1.60

# 单独测试场景与轨迹节点
ros2 run chery_paint_ros2 scene_trajectory_node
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
- **检查障碖物**：在RViz中确认 scene_trajectory_node 已成功添加桌子和墙壁
- **检查目标位置**：确保不在障碍物内部或工作空间外
- **增加规划时间**：TRRT算法默认10秒，可在代码中调整
- **查看RViz错误信息**：Motion Planning面板会显示详细失败原因
- **检查关节限位**：确保目标不超出关节运动范围

### 3. 场景障碍物未显示

**问题**：RViz中看不到桌子和墙壁

**解决方案**：
```bash
# 检查scene_trajectory_node是否运行
ros2 node list | grep scene_trajectory

# 查看场景话题
ros2 topic echo /monitored_planning_scene --once

# 重启场景与轨迹节点
ros2 run chery_paint_ros2 scene_trajectory_node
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
1. **环境配置在Launch层**：障碖物、规划器、超时等参数由launch文件和scene_trajectory_node统一管理
2. **控制逻辑用标准API**：业务代码直接使用MoveIt2原生接口，无需自定义封装
3. **关注点分离**：场景配置与轨迹记录（scene_trajectory_node）与运动控制（basic_control等）分离

### 项目状态

✅ 实体机械臂控制（IP: 192.168.1.60）  
✅ TRRT规划算法（配置文件级别设置）  
✅ 碰撞场景管理（桌子1m×2m + 后墙x=-1.2m）  
✅ 基础控制和轨迹跟随功能  
✅ 轨迹跟踪精度分析（位姿误差记录与分析）  
✅ 简化架构（环境配置分离，直接用MoveIt2 API）  
✅ 多次实验数据记录（01161418, 01161451_mirror, 01191423, 01191423_mirror）

### 配置层次说明

| 配置项 | 配置位置 | 说明 |
|--------|----------|------|
| **障碖物** | `scene_trajectory_node.cpp` | 桌子、墙壁等固定障碖物 |
| **规划器** | `ompl_planning.yaml` | 默认TRRT，适合障碍物环境 |
| **规划超时** | `launch文件` | MoveGroup参数（10秒） |
| **速度限制** | `控制程序` | 各程序根据需求设置 |
| **机械臂IP** | `aubo_i10.yaml` | 当前配置为192.168.1.60 |

### 添加新控制程序

1. 创建新的cpp文件到 `src/aubo_i10_moveit_control/src/`
2. 直接使用MoveIt2 API（无需设置规划器）：
   ```cpp
   auto node = std::make_shared<rclcpp::Node>("my_control");
   auto move_group = std::make_shared<MoveGroupInterface>(node, "manipulator");
   // 自动使用配置文件中的TRRT规划器
   move_group->setMaxVelocityScalingFactor(0.1);
   // 开始你的控制逻辑
   ```
3. 在 `CMakeLists.txt` 添加可执行文件：
   ```cmake
   add_executable(my_control src/my_control.cpp)
   ament_target_dependencies(my_control rclcpp moveit_ros_planning_interface)
   install(TARGETS my_control DESTINATION lib/${PROJECT_NAME})
   ```
4. 编译运行：
   ```bash
   colcon build --packages-select aubo_i10_moveit_control
   source install/setup.bash
   ros2 run aubo_i10_moveit_control my_control
   ```

### 贡献指南

详见各子包的README文档

---

## 📄 许可证

本项目使用官方AUBO驱动包，请遵守相关许可协议。

---

**最后更新**: 2026年1月29日

**关键改进记录：**
- 2026-01-29: 📷 集成 Mech-Eye 3D 相机系统，实现手眼标定TF自动发布，一键启动完整系统
- 2026-01-28: 🔌 实现服务通信架构（GetPaintTrajectory 服务），优化代码结构，添加可配置速度参数
- 2026-01-28: ♻️ 重构喷漆系统为 C++ BehaviorTree.CPP 架构，添加 Groot2 支持和多线程设计
- 2026-01-27: 🐛 修复 CurrentStateMonitor 问题（executor 启动顺序）、移除不必要的锁
- 2026-01-22: 📝 更新README，补充实验数据记录、分析工具详情和完整项目结构
- 2026-01-19: 📊 添加误差分布分析工具，完成多次镜像轨迹实验
- 2026-01-16: 📈 实现轨迹跟踪分析功能，记录位姿误差数据
- 2026-01-14: ✅ 完成基础控制与轨迹跟随功能
- 2026-01-12: 🎯 初始化项目，配置TRRT规划器和场景管理
