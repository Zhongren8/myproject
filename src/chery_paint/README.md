# Chery Paint - AUBO i10 喷漆系统

> 基于 C++ BehaviorTree.CPP 的 AUBO i10 MoveIt2 喷漆控制系统

---

## 📦 系统概述

本系统采用 **C++ 行为树架构** (BehaviorTree.CPP) 实现 AUBO i10 机械臂的喷漆控制，直接调用 MoveIt2 原生接口，提供高性能、高精度的轨迹控制。集成 **Mech-Eye 3D 相机**，支持视觉引导的喷漆作业。

### 🏛️ 架构特点

- **服务通信模式**: 轨迹服务器 (trajectory_server_node) 负责加载CSV轨迹，通过 GetPaintTrajectory 服务提供给行为树
- **行为树客户端**: GetPaintTrajectory 行为节点调用服务，获取轨迹并存入黑板
- **执行节点**: ExecutePaintTrajectory 从黑板获取轨迹并执行，支持可配置速度
- **相机集成**: Mech-Eye 3D 相机自动发布点云、深度图和彩色图像，支持手眼标定TF变换

### �📦 包组成

| 包名 | 类型 | 功能 |
|------|------|------|
| **chery_paint_ros2** | ament_cmake | **C++ 行为树实现（核心）** |
| **chery_paint_msg** | ament_cmake | 消息和服务定义 |
| **chery_paint_bring_up** | ament_cmake | 启动文件和系统配置 |

---

## ⭐ 核心特性

- 🚀 **高性能**: C++ 实现，直接调用 MoveIt2 原生接口
- 🎯 **精确控制**: 完整的速度调制和轨迹平滑
- 🛡️ **工业级**: BehaviorTree.CPP 框架 + 线程安全设计
- 🔄 **动态任务管理**: XML定义的行为树，支持单次/循环执行
- 📊 **可视化**: 支持 Groot2 实时监控（需 Groot2 PRO）
- 📡 **服务接口**: SendCommand 服务控制
- 🧵 **多线程架构**: MultiThreadedExecutor + 独立 MoveIt 线程
- 🔌 **服务通信**: GetPaintTrajectory 服务提供轨迹数据
- ⚡ **可配置速度**: cartesian_speed 参数支持动态调节
- 📷 **视觉系统**: Mech-Eye 3D 相机集成，实时点云/深度/彩色图像
- 📝 **轨迹记录**: 末端轨迹自动记录（7种控制命令）
- 🌐 **网络自适应**: WiFi模式下自动降低控制频率避免抖动
- 👁️ **点云感知**: 支持相机触发拍照和点云数据获取

---

## 💻 系统要求

### 硬件要求
- **机械臂**: AUBO i10（或兼容型号）
- **相机**: Mech-Mind Mech-Eye 3D 相机（末端安装）
- **网络**: 千兆有线网络（推荐）或 WiFi（配置网络模式）
- **计算平台**: x86_64 架构，建议 8GB+ 内存

### 软件要求
- **OS**: Ubuntu 22.04 LTS
- **ROS2**: Humble Hawksbill
- **Mech-Eye SDK**: 2.5.4+

---

## 📦 依赖安装

### 1. 系统依赖包

> **注意**: 详细的系统依赖安装请参考根目录 [README.md](/home/xuhongwei/AUBO_i10/README.md#-系统依赖安装)

**快速安装命令** (Ubuntu 22.04):

```bash
# ROS2 Humble 基础组件
sudo apt install -y \
    ros-humble-desktop \
    ros-humble-ros2-control \
    ros-humble-ros2-controllers \
    ros-humble-controller-manager

# MoveIt2 核心
sudo apt install -y \
    ros-humble-moveit \
    ros-humble-moveit-ros-planning-interface \
    ros-humble-moveit-core \
    ros-humble-moveit-visual-tools \
    ros-humble-moveit-planners

# 行为树框架
sudo apt install -y \
    ros-humble-behaviortree-cpp-v3

# 图像和点云处理
sudo apt install -y \
    ros-humble-cv-bridge \
    ros-humble-sensor-msgs \
    ros-humble-pcl-conversions \
    libopencv-dev \
    libpcl-dev

# TF2 变换库
sudo apt install -y \
    ros-humble-tf2 \
    ros-humble-tf2-ros \
    ros-humble-tf2-geometry-msgs

# Python 依赖（轨迹分析）
pip3 install numpy pandas matplotlib scipy

# 网络工具
sudo apt install -y net-tools iputils-ping
```

### 2. Mech-Eye SDK

```bash
# 1. 从梅卡曼德官网下载 Mech-Eye SDK 2.5.4+
#    https://www.mech-mind.com/download/

# 2. 安装 SDK
sudo dpkg -i MechEye-2.5.4-Linux-x86_64.deb

# 3. 验证安装
ls /opt/mech-mind/mech-eye-sdk/
```

### 3. Groot2（可选 - 行为树可视化）

```bash
# 下载 Groot2
# https://www.behaviortree.dev/groot/

# 运行（无需安装）
chmod +x Groot2
./Groot2
```

---

## 🏗️ 编译系统

```bash
cd /home/xuhongwei/AUBO_i10

# 编译所有 chery_paint 包
colcon build --packages-select \
    chery_paint_msg \
    chery_paint_ros2 \
    chery_paint_bring_up

# 刷新环境
source install/setup.bash
```

---

## 🚀 快速启动

```bash
# 编译
colcon build --packages-select chery_paint_msg chery_paint_ros2 chery_paint_bring_up
source install/setup.bash

# 一键启动整个系统（包含机器人、相机、行为树）
# 终端1: 启动机器人控制环境 + Mech-Eye 相机
ros2 launch chery_paint_bring_up system.launch.py

# 终端2: 启动行为树节点
ros2 launch chery_paint_bring_up bt_node.launch.py

# 终端3: 发送命令
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand "{command: 'paint'}"
```

---

## 🏗️ 架构设计

```
chery_paint_ros2/
├── src/
│   ├── paint_bt_node.cpp                 # 行为树管理节点
│   │   - MultiThreadedExecutor 支持
│   │   - 行为树加载与执行
│   │   - SendCommand 服务
│   │   - Groot2 实时监控
│   │
│   ├── trajectory_server_node.cpp        # 轨迹服务器节点
│   │   - 加载 CSV 轨迹文件
│   │   - GetPaintTrajectory 服务
│   │   - 轨迹数据缓存
│   │
│   ├── moveit_interface.cpp              # MoveIt2 封装接口
│   │   - 线程安全设计
│   │   - 命名位姿移动
│   │   - 笛卡尔轨迹规划与执行
│   │   - 速度调制
│   │
│   ├── scene_trajectory_node.cpp         # 场景设置与轨迹记录节点
│   │
│   └── [Mech-Eye Camera]                 # 相机集成（外部包）
│       - mecheye_ros_interface           # Mech-Eye ROS2 接口
│       - 点云/深度/彩色图像发布
│       - 手眼标定TF变换
│   │
│   └── behaviors/                        # 行为节点实现
│       ├── move_to_named_pose.cpp        # 移动到命名位姿
│       ├── get_paint_trajectory.cpp      # 轨迹服务客户端
│       ├── execute_paint_trajectory.cpp  # 执行喷漆轨迹
│       ├── delay_action.cpp              # 延时行为
│       └── register_behaviors.cpp        # 行为注册工厂
│
├── tasks/                                # XML 行为树任务定义
│   ├── paint_task.xml                    # 喷漆任务
│   ├── reset_task.xml                    # 复位任务
│   ├── test_task.xml                     # 测试任务
│   └── tree_nodes_model.xml              # Groot2 节点模型
│
└── include/chery_paint_ros2/
    ├── behaviors.hpp                     # 行为基类定义
    └── moveit_interface.hpp              # MoveIt2 接口类
```

### ✨ 核心特性

- 🌳 **行为树架构**: 基于 `BehaviorTree.CPP` 的模块化任务管理
- 🔄 **XML定义**: 使用 XML 定义行为树，易于修改和扩展
- 🤖 **MoveIt2 集成**: 支持关节空间和笛卡尔空间运动规划
- 📍 **命名位姿**: 预定义位姿配置（home, pre_paint, safe_pose等）
- 🎨 **轨迹跟随**: CSV轨迹文件加载和笛卡尔路径执行
- 🔁 **循环执行**: 支持单次和循环喷漆模式
- 🛡️ **独立消息包**: 完全独立的服务接口定义
- 🧵 **线程安全**: MultiThreadedExecutor + 独立 MoveIt 线程设计

---

## 🚀 快速开始

### 1. 安装依赖

```bash
# ROS2 核心依赖
sudo apt install -y \
    ros-humble-behaviortree-cpp-v3 \
    ros-humble-moveit \
    ros-humble-moveit-ros-planning-interface

# Mech-Eye SDK（必需 - 用于相机控制）
# 下载并安装 Mech-Eye SDK 2.5.4
# 编译 mecheye_ros2_interface 包

# Groot2（可选 - 用于行为树可视化）
# 下载地址: https://www.behaviortree.dev/groot/
```

### 2. 编译系统

```bash
cd /home/xuhongwei/AUBO_i10

# 编译所有chery_paint包
colcon build --packages-select chery_paint_msg chery_paint_ros2 chery_paint_bring_up

# 刷新环境
source install/setup.bash
```

### 3. 启动系统

**一键启动（推荐）：**

```bash
# 终端1: 启动完整机器人系统（ROS2 Control + MoveIt2 + RViz + Mech-Eye 相机）
ros2 launch chery_paint_bring_up system.launch.py

# 可选：禁用相机启动
ros2 launch chery_paint_bring_up system.launch.py enable_camera:=false

# 终端2: 启动喷漆行为树节点
ros2 launch chery_paint_bring_up bt_node.launch.py
```

### 4. 发送控制命令

```bash
# 终端3: 发送命令

# 启动单次喷漆任务（不带轨迹记录）
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand \
  "{command: 'paint'}"

# 启动单次喷漆任务（带轨迹记录）
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand \
  "{command: 'paint_with_recording'}"

# 启动循环喷漆任务
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand \
  "{command: 'paint_loop'}"

# 复位到Home位姿
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand \
  "{command: 'reset'}"

# 执行测试任务
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand \
  "{command: 'test'}"

# 停止当前任务
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand \
  "{command: 'stop'}"
```

### 5. Groot2 可视化监控（可选）

```bash
# 1. 启用 Groot2 监控（修改配置）
# 编辑: chery_paint_bring_up/config/task_config.yaml
# 设置: groot_monitoring: true

# 2. 启动行为树节点
ros2 launch chery_paint_bring_up bt_node.launch.py

# 3. 打开 Groot2 连接到 localhost:1667
# 实时查看行为树执行状态
```

---

## 📋 任务定义（XML格式）

### 1. 标准喷漆任务 (paint) - 不带轨迹记录

**文件**: `tasks/paint_task.xml`

```xml
<root BTCPP_format="4">
  <BehaviorTree ID="PaintTask">
    <Sequence>
      <!-- 1. 移动到预喷漆位姿 -->
      <MoveToNamedPose pose_name="pre_paint" velocity_scale="0.1" acceleration_scale="0.1"/>
      
      <!-- 2. 等待稳定 -->
      <WaitSeconds delay_seconds="1.0"/>
      
      <!-- 3. 通过服务获取轨迹（输出到黑板的 paint_waypoints） -->
      <GetPaintTrajectory 
          trajectory_name="trajectory_radians_plus30cm" 
          timeout="10.0"
          waypoints="{paint_waypoints}"/>
      
      <!-- 4. 执行喷漆轨迹（从黑板获取轨迹点） -->
      <ExecutePaintTrajectory 
          waypoints="{paint_waypoints}"
          cartesian_speed="0.05"/>
      
      <!-- 5. 等待稳定 -->
      <WaitSeconds delay_seconds="1.0"/>
      
      <!-- 6. 返回Home位姿 -->
      <MoveToNamedPose pose_name="home" velocity_scale="0.1" acceleration_scale="0.1"/>
    </Sequence>
  </BehaviorTree>
</root>
```

**执行流程**：
```
PaintTask (Sequence)
├── 1. MoveToNamedPose    - 移动到预喷漆位姿 (pre_paint)
├── 2. WaitSeconds        - 延时1秒稳定
├── 3. GetPaintTrajectory - 通过服务获取轨迹数据
├── 4. ExecutePaintTraj   - 执行喷漆轨迹跟随
├── 5. WaitSeconds        - 延时1秒完成
└── 6. MoveToNamedPose    - 移动到Home位姿
```

### 2. 喷漆任务（带轨迹记录） (paint_with_recording)

**文件**: `tasks/paint_with_recording.xml`

```xml
<root BTCPP_format="4">
  <BehaviorTree ID="PaintWithRecording">
    <Sequence>
      <!-- 1. 移动到预喷漆位姿 -->
      <MoveToNamedPose pose_name="pre_paint" velocity_scale="0.1" acceleration_scale="0.1"/>
      
      <!-- 2. 等待稳定 -->
      <WaitSeconds delay_seconds="1.0"/>
      
      <!-- 3. 通过服务获取轨迹（输出到黑板的 paint_waypoints） -->
      <GetPaintTrajectory 
          trajectory_name="trajectory_radians_plus30cm" 
          timeout="10.0"
          waypoints="{paint_waypoints}"/>
      
      <!-- 4. 清空旧数据并开始轨迹记录 -->
      <ToggleTrajectoryRecording command="start_with_reset" timeout="5.0"/>
      
      <!-- 5. 执行喷漆轨迹（从黑板获取轨迹点） -->
      <ExecutePaintTrajectory 
          waypoints="{paint_waypoints}"
          cartesian_speed="0.05"/>
      
      <!-- 6. 停止记录、保存到文件并清空 -->
      <ToggleTrajectoryRecording command="stop_save_and_reset" timeout="5.0"/>
      
      <!-- 7. 等待稳定 -->
      <WaitSeconds delay_seconds="1.0"/>
      
      <!-- 8. 返回Home位姿 -->
      <MoveToNamedPose pose_name="home" velocity_scale="0.1" acceleration_scale="0.1"/>
    </Sequence>
  </BehaviorTree>
</root>
```

**执行流程**：
```
PaintWithRecording (Sequence)
├── 1. MoveToNamedPose             - 移动到预喷漆位姿 (pre_paint)
├── 2. WaitSeconds                 - 延时1秒稳定
├── 3. GetPaintTrajectory          - 通过服务获取轨迹数据
├── 4. ToggleTrajectoryRecording   - 清空旧数据并开始记录末端轨迹
├── 5. ExecutePaintTraj            - 执行喷漆轨迹跟随
├── 6. ToggleTrajectoryRecording   - 停止记录、保存到文件并清空
├── 7. WaitSeconds                 - 延时1秒完成
└── 8. MoveToNamedPose             - 移动到Home位姿
```

### 3. 复位任务 (reset)

**文件**: `tasks/reset_task.xml`

```xml
<root main_tree_to_execute="ResetTask">
  <BehaviorTree ID="ResetTask">
    <Sequence name="reset_sequence">
      <MoveToNamedPose name="move_to_home" pose_name="home"/>
    </Sequence>
  </BehaviorTree>
</root>
```

### 3. 测试任务 (test)

**文件**: `tasks/test_task.xml`

依次访问各个位姿进行系统测试：

```
TestTask (Sequence)
├── 1. MoveToNamedPose    - 移动到Home
├── 2. Delay              - 延时2秒
├── 3. MoveToNamedPose    - 移动到Pre Paint
├── 4. Delay              - 延时2秒
├── 5. MoveToNamedPose    - 移动到Safe
├── 6. Delay              - 延时2秒
└── 7. MoveToNamedPose    - 返回Home
```

### 4. 点云采集任务 (capture_point_cloud)

**文件**: `tasks/point_cloud_capture.xml`

**功能**: 自动采集左右两侧点云数据，转换到机械臂坐标系，可视化预览后保存到本地文件

**执行流程**:
```
PointCloudCaptureTask (Sequence)
├── 1. MoveToNamedPose           - 移动到左侧拍照位姿 (point_cloud_capture_left)
├── 2. CapturePointCloud         - 触发相机拍照并获取点云
│   └── 自动TF转换: mechmind_camera → base_link（等待3秒）
├── 3. MoveToNamedPose           - 移动到右侧拍照位姿 (point_cloud_capture_right)
├── 4. CapturePointCloud         - 触发相机拍照并获取点云
│   └── 自动TF转换: mechmind_camera → base_link（等待3秒）
└── 5. SavePointCloud            - 可视化预览并保存点云
    ├── 弹出PCL Visualizer窗口（左右并排显示，俯视视角，全屏）
    ├── 用户关闭窗口后等待输入确认
    ├── Enter/y → 保存到时间戳文件夹 (YYYYMMDD_HHMMSS/)
    └── 其他输入 → 取消保存，返回失败
```

**使用示例**:

**单次采集**（用户确认后保存）：
```bash
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand \
  "{command: 'capture_point_cloud'}"
```

**循环采集**（多次采集）：
```bash
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand \
  "{command: 'capture_point_cloud -l'}"
```

**循环采集 + 用户确认**（每轮循环后等待用户确认）：
```bash
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand \
  "{command: 'capture_point_cloud -l -v'}"

# 每轮完成后提示：
# "按 Enter 或输入 'y' 继续下一轮 / 输入 'q' 退出循环:"
# - Enter/y → 继续下一轮
# - q/quit/exit → 退出循环
# - 其他输入 → 提示错误并重新等待
```

**点云保存位置**:
```
/home/xuhongwei/AUBO_i10/point_cloud_data/
├── 20260202_143052/          # 时间戳文件夹 (YYYYMMDD_HHMMSS)
│   ├── left.pcd              # 左侧点云（base_link坐标系）
│   └── right.pcd             # 右侧点云（base_link坐标系）
├── 20260202_143215/
│   ├── left.pcd
│   └── right.pcd
└── ...
```

**文件格式**: PCL PCD 二进制格式（包含 XYZ + RGB 信息）

**可视化窗口操作**:
- **鼠标左键拖动**: 旋转视角
- **鼠标滚轮**: 缩放
- **鼠标中键拖动**: 平移
- **关闭窗口**: 进入保存确认环节

**核心特性**:
- ✅ **自动TF转换**: 点云自动从相机坐标系转换到机械臂 base_link 坐标系
- ✅ **严格TF验证**: 必须成功转换才能继续，转换失败则任务失败
- ✅ **可视化预览**: PCL Visualizer 左右并排显示，俯视视角，全屏模式
- ✅ **用户确认**: 查看点云质量后决定是否保存
- ✅ **循环支持**: 支持单次/循环/循环+确认三种模式
- ✅ **时间戳命名**: 自动创建带时间戳的文件夹，数据追溯方便

**前置条件**:
1. ✅ Mech-Eye 相机已启动并发布点云话题
2. ✅ TF树完整（包含 mechmind_camera → base_link 变换）
3. ✅ 命名位姿已配置（point_cloud_capture_left, point_cloud_capture_right）
4. ✅ 保存目录可写

---

## 🧩 基础行为节点说明

### 1. MoveToNamedPose

**功能**: 移动机械臂到预定义的命名位姿

**参数**:
- `pose_name` (string): 位姿名称（home, pre_paint, safe_pose等）
- `velocity_scale` (double): 速度缩放因子 (0.0-1.0)
- `acceleration_scale` (double): 加速度缩放因子 (0.0-1.0)

**实现**: `src/behaviors/move_to_named_pose.cpp`

### 2. GetPaintTrajectory

**功能**: 通过服务请求获取喷漆轨迹数据

**参数**:
- `trajectory_name` (string): 轨迹名称（在 task_config.yaml 中配置）
- `timeout` (double): 服务调用超时时间（秒）
- `waypoints` (output): 输出的轨迹点数组（存入黑板）

**实现**: `src/behaviors/get_paint_trajectory.cpp`

**工作流程**:
1. 调用 `/trajectory_server/get_paint_trajectory` 服务
2. 服务器从配置的CSV文件加载轨迹
3. 轨迹数据返回并存入黑板
4. 后续行为从黑板读取轨迹

### 3. ExecutePaintTrajectory

**功能**: 从黑板获取轨迹并执行笛卡尔路径跟随

**参数**:
- `waypoints` (input): 轨迹点数组（从黑板获取）
- `cartesian_speed` (double): 笛卡尔速度 (m/s)，默认0.05

**实现**: `src/behaviors/execute_paint_trajectory.cpp`

**关键功能**:
- 笛卡尔路径规划
- 速度调制（转弯减速）
- 自动添加退出点（z轴+10cm）
- 异步执行

### 4. ToggleTrajectoryRecording

**功能**: 控制末端轨迹记录（开始/停止/重置/保存）

**参数**:
- `command` (string): 控制命令（详见下表）
- `timeout` (double): 服务超时时间（秒），默认5.0

**实现**: `src/behaviors/toggle_trajectory_recording.cpp`

**支持的命令**:
| 命令 | 功能 | 适用场景 |
|------|------|---------|
| `start` | 开始记录（不清空已有数据） | 间断记录、继续记录 |
| `stop` | 停止记录（保留数据） | 暂停记录 |
| `reset` | 清空数据（不影响记录状态） | 单独清空 |
| `start_with_reset` | 先清空后开始记录 | 新的完整记录 |
| `stop_with_reset` | 先停止后清空 | 记录完成并清理 |
| `save_to_file` | 保存当前轨迹到文件 | 保存记录结果 |
| `stop_save_and_reset` | 停止→保存→清空（一步完成） | 标准单次记录流程 |

**保存格式**: 
- 路径: `/home/xuhongwei/AUBO_i10/trajectory/<MMDDHHmm>/tracking_data_<timestamp>.csv`
- CSV表头: `timestamp,x,y,z,roll,pitch,yaw`
- 采样频率: 50Hz
- 时间戳: 原始ROS时间（秒）
- 位置: 米(m)
- 姿态: 弧度(rad)

**使用示例**:

**标准单次记录**（推荐）：
```xml
<!-- 清空旧数据并开始记录 -->
<ToggleTrajectoryRecording command="start_with_reset" timeout="5.0"/>
<!-- 执行轨迹... -->
<!-- 停止、保存、清空（一步完成） -->
<ToggleTrajectoryRecording command="stop_save_and_reset" timeout="5.0"/>
```

**间断记录**（多段拼接）：
```xml
<!-- 第一段：清空并开始 -->
<ToggleTrajectoryRecording command="start_with_reset" timeout="5.0"/>
<!-- 执行第一段轨迹... -->
<!-- 暂停记录（保留数据） -->
<ToggleTrajectoryRecording command="stop" timeout="5.0"/>
<!-- ...其他操作... -->
<!-- 继续记录（拼接到已有数据） -->
<ToggleTrajectoryRecording command="start" timeout="5.0"/>
<!-- 执行第二段轨迹... -->
<!-- 停止、保存、清空 -->
<ToggleTrajectoryRecording command="stop_save_and_reset" timeout="5.0"/>
```

### 5. CapturePointCloud

**功能**: 触发 Mech-Eye 相机拍照并获取点云数据，自动转换到机械臂坐标系

**参数**:
- `point_cloud` (output): 输出的点云数据（存入黑板）

**实现**: `src/behaviors/capture_point_cloud.cpp`

**工作流程**:
1. 调用 `/capture_textured_point_cloud` 服务触发相机拍照
2. 订阅 `/mechmind/point_cloud` 话题等待新点云数据
3. **自动 TF 转换**: 使用 tf2 将点云从 `mechmind_camera` 坐标系转换到 `base_link`
4. 等待 TF 变换最多 **3 秒**
5. 转换成功 → 点云数据存入黑板
6. 转换失败 → 返回 FAILURE，不输出点云

**关键特性**:
- ✅ **严格 TF 验证**: 必须成功转换到 base_link，否则失败
- ✅ **3秒等待**: 给予充足时间等待 TF 树更新
- ✅ **坐标系转换**: 点云自动转换到机械臂坐标系，便于后续处理
- ✅ **时间戳同步**: 确保获取的点云是拍照请求后的最新数据

**日志输出示例**:
```
[CapturePointCloud] 接收到新点云数据: 307200 个点 (23.44 KB), 原始坐标系: mechmind_camera
[CapturePointCloud] ✓ 点云已转换到 base_link 坐标系
[CapturePointCloud] ✓ 点云获取成功
```

**错误处理**:
```
[CapturePointCloud] 无法找到 mechmind_camera 到 base_link 的坐标变换（等待3秒超时），点云采集失败
→ 返回 FAILURE
```

### 6. SavePointCloud

**功能**: 可视化预览左右点云，用户确认后保存到本地 PCD 文件

**参数**:
- `left_point_cloud` (input): 左侧点云数据（从黑板获取）
- `right_point_cloud` (input): 右侧点云数据（从黑板获取）
- `save_directory` (string): 保存根目录，默认 `/home/xuhongwei/AUBO_i10/point_cloud_data`

**实现**: `src/behaviors/save_point_cloud.cpp`

**工作流程**:
1. 从黑板读取左右两个点云数据
2. **弹出 PCL Visualizer 可视化窗口**:
   - 左右并排显示（双视口布局）
   - 俯视视角（从上往下看）
   - 全屏显示
   - 支持鼠标交互（旋转/缩放/平移）
3. 用户关闭窗口后，终端等待输入：
   - 输入 `Enter` 或 `y` → 保存点云
   - 输入其他内容 → 取消保存，返回 FAILURE
4. 保存到时间戳文件夹：`YYYYMMDD_HHMMSS/`
5. 文件名：`left.pcd`, `right.pcd`

**可视化窗口特性**:
- **布局**: 左右分屏显示左右点云
- **视角**: 默认俯视（从上往下看）
- **模式**: 全屏显示，占满整个窗口
- **颜色**: 保留原始 RGB 颜色信息
- **坐标系**: 显示坐标轴辅助判断方向

**保存格式**:
- **格式**: PCL PCD 二进制格式（压缩）
- **内容**: XYZ 坐标 + RGB 颜色
- **坐标系**: base_link（机械臂坐标系）
- **命名**: `left.pcd`, `right.pcd`

**文件结构**:
```
/home/xuhongwei/AUBO_i10/point_cloud_data/
├── 20260202_143052/
│   ├── left.pcd      # 307200 个点，23.44 MB
│   └── right.pcd     # 307200 个点，23.44 MB
└── 20260202_145821/
    ├── left.pcd
    └── right.pcd
```

**用户交互示例**:
```
==============================================
显示点云预览（左侧和右侧）
左侧点云: 307200 个点
右侧点云: 307200 个点
==============================================

关闭可视化窗口后，将等待您的输入...

[用户关闭窗口]

==============================================
是否保存这两个点云？
  - 按 Enter 或输入 'y' 保存
  - 输入其他内容取消保存
==============================================
请输入: [用户输入]

→ Enter/y → ✓ 用户确认保存
→ 其他    → ✗ 用户取消保存（输入: 'n'）
```

### 7. CalculatePaintTrajectory

**功能**: 基于NICP点云配准算法计算喷漆轨迹（调用NICP可执行文件）

**参数**:
- `left_point_cloud` (input): 左侧相机采集的点云
- `right_point_cloud` (input): 右侧相机采集的点云  
- `waypoints` (output): 计算出的喷漆轨迹点数组
- `timeout` (double): 计算超时时间（秒），默认 30.0

**实现**: `src/behaviors/calculate_paint_trajectory.cpp`

**工作原理**:
1. **合并点云**: 将左右两个点云合并为实际工件点云
2. **NICP配准**: 调用NICP算法将模板点云配准到实际点云，得到变换矩阵
3. **轨迹转换**: 使用变换矩阵将基准轨迹转换为实际喷漆轨迹
4. **输出结果**: 转换后的轨迹点数组（geometry_msgs::Pose[]）

**关键特性**:
- ✅ **调用原始算法**: 直接调用NICP编译好的可执行文件，保证算法原始性
- ✅ **自动清理**: 计算完成后自动删除所有中间文件
- ✅ **ROS参数化**: 模板点云和轨迹文件路径可在配置文件中修改
- ✅ **异步执行**: 后台计算，不阻塞行为树主线程

**配置参数** (在 `task_config.yaml` 中):
```yaml
nicp:
  template_cloud: "/path/to/glass_1.csv"           # 模板点云文件
  template_trajectory: "/path/to/trajectory_rad.csv"  # 基准轨迹文件
  max_iterations: 100      # NICP最大迭代次数
  normal_weight: 0.5       # 法向量权重 (0-1)
```

**使用示例**:
```xml
<!-- 采集左侧点云 -->
<MoveToNamedPose pose_name="point_cloud_capture_left"/>
<CapturePointCloud point_cloud="{left_point_cloud}"/>

<!-- 采集右侧点云 -->
<MoveToNamedPose pose_name="point_cloud_capture_right"/>
<CapturePointCloud point_cloud="{right_point_cloud}"/>

<!-- 计算喷漆轨迹（30秒超时） -->
<CalculatePaintTrajectory 
    left_point_cloud="{left_point_cloud}"
    right_point_cloud="{right_point_cloud}"
    waypoints="{paint_waypoints}"
    timeout="30.0"/>

<!-- 执行计算出的轨迹 -->
<ExecutePaintTrajectory waypoints="{paint_waypoints}" cartesian_speed="0.05"/>
```

**依赖项**:
- NICP包必须已编译: `/home/xuhongwei/AUBO_i10/src/NICP/build/nicp`
- 模板点云和轨迹文件必须存在

**间断记录**（多段拼接）：
```xml
<!-- 第一段：清空并开始 -->
<ToggleTrajectoryRecording command="start_with_reset" timeout="5.0"/>
<!-- 执行第一段轨迹... -->
<ToggleTrajectoryRecording command="stop" timeout="5.0"/>

<!-- 调整位置... -->

<!-- 第二段：继续记录（不清空） -->
<ToggleTrajectoryRecording command="start" timeout="5.0"/>
<!-- 执行第二段轨迹... -->
<ToggleTrajectoryRecording command="stop" timeout="5.0"/>

<!-- 保存所有段 -->
<ToggleTrajectoryRecording command="save_to_file" timeout="5.0"/>
```

### 5. WaitSeconds

**功能**: 延时行为，用于位姿稳定或流程控制

**参数**:
- `delay_seconds` (double): 延时秒数

**实现**: `src/behaviors/delay_action.cpp`

---

## ⚙️ 配置文件

### system_config.yaml

位置: `chery_paint_bring_up/config/system_config.yaml`

```yaml
/**:
  ros__parameters:
    # 机器人配置
    robot_ip: "192.168.1.60"
    robot_port: 8899
    
    # MoveIt配置
    group_name: "manipulator"
    end_effector_link: "wrist3_Link"
    
    # Mech-Eye 相机配置
    camera:
      camera_ip: "192.168.3.203"
      save_file: false
      use_external_intri: false
      fx: 1727.4641
      fy: 1727.4587
      cx: 1223.9207
      cy: 1023.9995
```

### task_config.yaml

位置: `chery_paint_bring_up/config/task_config.yaml`

```yaml
/**:
  ros__parameters:
    # 轨迹配置
    trajectory_file_path: "/home/xuhongwei/AUBO_i10/trajectory"

    # ========== NICP 点云配准配置 ==========
    nicp:
      template_cloud: "/home/xuhongwei/AUBO_i10/src/NICP/data/glass_1.csv"
      template_trajectory: "/home/xuhongwei/AUBO_i10/src/NICP/data/trajectory_rad.csv"
      max_iterations: 100      # NICP最大迭代次数
      normal_weight: 0.5       # 法向量权重 (0-1)
    
    # 轨迹名称到文件的映射
    trajectory_files:
      trajectory_radians: "trajectory_radians.csv"
      trajectory_radians_mirror: "trajectory_radians_mirror.csv"
      trajectory_radians_plus30cm: "trajectory_radians_plus30cm.csv"
      
    # 默认轨迹参数
    cartesian_speed: 0.05  # m/s
      
    # 行为树配置
    behavior_tree:
      tick_rate: 10  # Hz
      groot_monitoring: false  # 启用 Groot2 实时监控
      groot_port: 1667
      
    # 任务配置
    tasks:
      paint:
        tree_file: "tasks/paint_task.xml"
        loop: false
      paint_loop:
        tree_file: "tasks/paint_task.xml"
        loop: true
      reset:
        tree_file: "tasks/reset_task.xml"
        loop: false
      test:
        tree_file: "tasks/test_task.xml"
        loop: false
```

### tcp_to_gripper.yaml

位置: `chery_paint_bring_up/config/tcp_to_gripper.yaml`

**功能**: TCP（法兰）到夹爪坐标系的标定数据和偏移量配置

```yaml
tcp_to_gripper:
  # 坐标系定义
  frames:
    tcp_frame: "wrist3_Link"        # 机器人法兰坐标系
    gripper_frame: "gripper_top"    # 夹爪坐标系
  
  # 标定数据（固定值，由标定程序生成）
  transform:
    translation:
      x: 0.0
      y: 0.05118   # 51.18mm
      z: 0.19158   # 191.58mm
    rotation:
      x: 0.0
      y: 0.0
      z: 0.0
      w: 1.0
  
  # 工具偏移量（可调整，用于微调抓取点）
  tool_offset:
    x: 0.0
    y: 0.0
    z: -0.05  # -50mm 向下偏移
```

**说明**:
- **transform**: 标定数据，由标定程序测量得到，**不要手动修改**
- **tool_offset**: 在标定数据基础上的额外偏移，用于微调抓取点位置
- **最终TF**: `发布位置 = transform.translation + tool_offset`
- **示例**: 标定z=0.19158m，偏移z=-0.05m，最终发布z=0.14158m

**使用场景**:
- 更换不同高度的夹爪工具
- 调整抓取点位置而不需要重新标定
- 快速测试不同工具偏移效果

---

## 🔌 服务接口

### 1. SendCommand 服务

**包**: `chery_paint_msg`

**定义** (srv/SendCommand.srv):
```
# 请求字段
string command    # 命令字符串

---

# 响应字段
bool success      # 命令是否成功接收
string message    # 响应消息
```

**支持的命令**:
| 命令 | 功能 | 循环模式 |
|------|------|----------|
| `paint` | 执行单次喷漆任务 | ❌ |
| `paint_loop` | 循环执行喷漆任务 | ✅ |
| `reset` | 复位到Home位姿 | ❌ |
| `test` | 执行位姿测试任务 | ❌ |
| `stop` | 停止当前任务 | N/A |

**调用示例**:
```bash
# 请求
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand \
  "{command: 'paint'}"

# 响应
success: True
message: "Command 'paint' accepted and executing."
```

### 2. GetPaintTrajectory 服务

**包**: `chery_paint_msg`

**定义** (srv/GetPaintTrajectory.srv):
```
# 请求字段
string trajectory_name    # 轨迹名称（在 task_config.yaml 中配置）

---

# 响应字段
bool success              # 是否成功加载轨迹
string message            # 响应消息
geometry_msgs/Pose[] waypoints  # 轨迹点数组
```

**服务端**: `trajectory_server_node`
- 从配置的CSV文件加载轨迹
- 支持多个命名轨迹
- 缓存已加载的轨迹

**客户端**: `GetPaintTrajectory` 行为节点
- 在行为树中调用服务
- 将轨迹数据存入黑板
- 支持超时配置

---

## 🔄 核心组件说明

### paint_bt_node

**节点**: `paint_bt_node`  
**包**: `chery_paint_ros2`  
**文件**: `src/paint_bt_node.cpp`

#### 核心功能

1. **多线程架构**:
   ```cpp
   // MultiThreadedExecutor 用于处理回调
   executor_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
   
   // 独立线程运行 executor
   executor_thread_ = std::thread([this]() {
     executor_->spin();
   });
   
   // 主线程运行行为树 tick
   while (rclcpp::ok()) {
     tree_.tickRoot();
     rate.sleep();
   }
   ```

2. **行为树加载**:
   ```cpp
   // 从 XML 文件加载行为树
   BT::Tree tree = factory.createTreeFromFile(tree_file);
   
   // 设置黑板变量（全局参数）
   tree.rootBlackboard()->set("moveit_interface", moveit_interface_);
   tree.rootBlackboard()->set("node", node_);
   ```

3. **SendCommand 服务**:
   - 接收命令并加载对应的 XML 任务文件
   - 支持循环模式切换
   - 任务完成后自动停止或重新加载

4. **Groot2 监控支持**:
   ```cpp
   // 启用 Groot2 实时监控
   BT::PublisherZMQ publisher_zmq(tree, 10, 1667);
   ```

### trajectory_server_node

**节点**: `trajectory_server`  
**包**: `chery_paint_ros2`  
**文件**: `src/trajectory_server_node.cpp`

#### 核心功能

1. **轨迹文件管理**:
   - 从 `task_config.yaml` 读取轨迹文件映射
   - 支持多个命名轨迹
   - CSV格式: x,y,z,roll,pitch,yaw（xyz为毫米，rpy为弧度）

2. **GetPaintTrajectory 服务**:
   ```cpp
   // 提供轨迹获取服务
   service_ = create_service<GetPaintTrajectory>(
       "/trajectory_server/get_paint_trajectory",
       callback);
   ```

3. **缓存机制**:
   - 缓存已加载的轨迹，避免重复读取
   - 支持动态更新轨迹配置

### MoveItInterface

**文件**: `src/moveit_interface.cpp`  
**头文件**: `include/chery_paint_ros2/moveit_interface.hpp`

#### 核心功能

1. **线程安全设计**:
   ```cpp
   // 必须在 MultiThreadedExecutor spin 之后初始化
   void initMoveIt() {
     move_group_ = std::make_shared<MoveGroupInterface>(node_, "manipulator");
     move_group_->startStateMonitor();
     move_group_->setStartStateToCurrentState();
   }
   ```

2. **命名位姿移动**:
   ```cpp
   bool moveToNamedPose(const std::string& pose_name,
                       double velocity_scale = 0.1,
                       double acceleration_scale = 0.1);
   ```

3. **笛卡尔轨迹执行**:
   ```cpp
   // 规划笛卡尔路径
   double computeCartesianPath(
       const std::vector<geometry_msgs::msg::Pose>& waypoints,
       moveit_msgs::msg::RobotTrajectory& trajectory);
   
   // 应用速度调制
   void applyTimeParameterization(
       moveit_msgs::msg::RobotTrajectory& trajectory,
       double cartesian_speed);
   
   // 执行轨迹
   bool executeTrajectory(
       const moveit_msgs::msg::RobotTrajectory& trajectory);
   ```

---

## 📊 话题和服务

### 发布话题

| 话题 | 类型 | 频率 | 说明 |
|------|------|------|------|
| `/behavior_tree_status` | std_msgs/String | 10Hz | 行为树状态 |
| `/current_task` | std_msgs/String | 10Hz | 当前任务名称 |

### 订阅话题

| 话题 | 类型 | 说明 |
|------|------|------|
| `/joint_states` | sensor_msgs/JointState | 关节状态（通过 MoveIt）|

### 提供服务

| 服务 | 类型 | 说明 |
|------|------|------|
| `~/send_command` | chery_paint_msg/SendCommand | 接收控制命令 |
| `/trajectory_control` | chery_paint_msg/SendCommand | 轨迹记录控制 |

### 调用服务

| 服务 | 类型 | 说明 |
|------|------|------|
| (MoveIt Action) | moveit_msgs/MoveGroup | MoveIt2运动规划 |

---

## 🛠️ 开发指南

### 添加新行为节点

1. 在 `src/behaviors/` 中创建新的行为类：

```cpp
// my_new_behavior.cpp
#include "chery_paint_ros2/behaviors.hpp"

class MyNewBehavior : public BT::SyncActionNode {
public:
  MyNewBehavior(const std::string& name, 
                const BT::NodeConfiguration& config,
                std::shared_ptr<MoveItInterface> moveit_interface)
    : BT::SyncActionNode(name, config),
      moveit_interface_(moveit_interface) {}

  static BT::PortsList providedPorts() {
    return {
      BT::InputPort<double>("param1"),
      BT::InputPort<std::string>("param2")
    };
  }

  BT::NodeStatus tick() override {
    // 获取输入参数
    auto param1 = getInput<double>("param1");
    auto param2 = getInput<std::string>("param2");
    
    // 执行行为逻辑
    RCLCPP_INFO(moveit_interface_->getNode()->get_logger(),
                "Executing MyNewBehavior");
    
    // ... 实现逻辑 ...
    
    return BT::NodeStatus::SUCCESS;
  }

private:
  std::shared_ptr<MoveItInterface> moveit_interface_;
};
```

2. 在 `register_behaviors.cpp` 中注册新行为：

```cpp
void registerBehaviors(BT::BehaviorTreeFactory& factory,
                      std::shared_ptr<MoveItInterface> moveit_interface) {
  // 注册已有行为
  factory.registerNodeType<MoveToNamedPose>("MoveToNamedPose", moveit_interface);
  // ...
  
  // 注册新行为
  factory.registerNodeType<MyNewBehavior>("MyNewBehavior", moveit_interface);
}
```

3. 在 `CMakeLists.txt` 中添加源文件：

```cmake
add_library(paint_behaviors SHARED
  src/behaviors/move_to_named_pose.cpp
  src/behaviors/execute_paint_trajectory.cpp
  src/behaviors/delay_action.cpp
  src/behaviors/my_new_behavior.cpp  # 新增
  src/behaviors/register_behaviors.cpp
)
```

### 添加新任务（XML）

在 `tasks/` 目录中创建新的 XML 文件：

```xml
<!-- my_custom_task.xml -->
<root main_tree_to_execute="MyCustomTask">
  <BehaviorTree ID="MyCustomTask">
    <Sequence name="custom_sequence">
      <MoveToNamedPose name="step1" pose_name="home"/>
      <Delay name="step2" delay_seconds="1.0"/>
      <MyNewBehavior name="step3" param1="10.5" param2="test"/>
      <MoveToNamedPose name="step4" pose_name="home"/>
    </Sequence>
  </BehaviorTree>
</root>
```

### 添加新命令

在 `paint_bt_node.cpp` 的 `sendCommandCallback` 方法中添加：

```cpp
void sendCommandCallback(
    const std::shared_ptr<chery_paint_msg::srv::SendCommand::Request> request,
    std::shared_ptr<chery_paint_msg::srv::SendCommand::Response> response) {
  
  std::string command = request->command;
  
  if (command == "my_custom") {
    current_task_file_ = "tasks/my_custom_task.xml";
    loop_mode_ = false;
    loadAndStartTask();
    response->success = true;
    response->message = "Custom task started.";
  }
  // ... 其他命令 ...
}
```

### Groot2 节点模型

如果添加了新行为，更新 `tasks/tree_nodes_model.xml`：

```xml
<TreeNodesModel>
  <!-- 已有节点 -->
  <Action ID="MoveToNamedPose">
    <input_port name="pose_name" default="home">Target pose name</input_port>
  </Action>
  
  <!-- 新节点 -->
  <Action ID="MyNewBehavior">
    <input_port name="param1" default="0.0">Parameter 1</input_port>
    <input_port name="param2" default="">Parameter 2</input_port>
  </Action>
</TreeNodesModel>
```

---

## 📁 文件结构

```
chery_paint/
├── README.md                           # 本文件
│
├── chery_paint_msg/                    # 消息和服务定义包
│   ├── CMakeLists.txt
│   ├── package.xml
│   └── srv/
│       ├── SendCommand.srv             # 命令服务定义
│       └── GetPaintTrajectory.srv      # 轨迹服务定义
│
├── chery_paint_ros2/                   # 核心功能包（C++）
│   ├── src/
│   │   ├── paint_bt_node.cpp           # 行为树管理节点
│   │   ├── trajectory_server_node.cpp  # 轨迹服务器节点
│   │   ├── moveit_interface.cpp        # MoveIt2 封装接口
│   │   ├── scene_trajectory_node.cpp   # 场景设置与轨迹记录节点
│   │   └── behaviors/                  # 行为节点实现
│   │       ├── move_to_named_pose.cpp
│   │       ├── get_paint_trajectory.cpp
│   │       ├── execute_paint_trajectory.cpp
│   │       ├── delay_action.cpp
│   │       └── register_behaviors.cpp  # 行为注册工厂
│   ├── include/chery_paint_ros2/
│   │   ├── behaviors.hpp               # 行为基类定义
│   │   └── moveit_interface.hpp        # MoveIt2 接口类
│   ├── tasks/                          # XML 行为树任务定义
│   │   ├── paint_task.xml
│   │   ├── reset_task.xml
│   │   ├── test_task.xml
│   │   └── tree_nodes_model.xml        # Groot2 节点模型
│   ├── CMakeLists.txt
│   └── package.xml
│
└── chery_paint_bring_up/               # 启动文件包
    ├── launch/
    │   ├── system.launch.py            # 系统环境启动（包含相机）
    │   ├── bt_node.launch.py           # 行为树+轨迹服务节点启动
    │   └── test_moveit_basic.launch.py # MoveIt基础测试
    ├── config/
    │   ├── system_config.yaml          # 系统配置（包含相机配置）
    │   ├── task_config.yaml            # 任务配置（轨迹映射）
    │   └── handeye_result.yaml         # 手眼标定结果
    ├── CMakeLists.txt
    └── package.xml
```

---

## 🐛 故障排查

### 问题1: 编译失败

**错误**: `Could not find BehaviorTree.CPP`

**解决**:
```bash
# 安装 BehaviorTree.CPP
sudo apt install ros-humble-behaviortree-cpp-v3

# 或从源码编译
cd /tmp
git clone https://github.com/BehaviorTree/BehaviorTree.CPP.git
cd BehaviorTree.CPP
mkdir build && cd build
cmake .. -DCMAKE_INSTALL_PREFIX=/usr/local
make && sudo make install
```

### 问题2: CurrentStateMonitor 未接收 joint_states

**错误**: `Failed to fetch current robot state` 或 `Receiving time: 0.000000`

**原因**: Executor 必须在创建 MoveGroupInterface 之前启动

**解决**: 已在代码中修复
```cpp
// 正确顺序（paint_bt_node.cpp）
executor_->add_node(node_);
executor_thread_ = std::thread([this]() {
  executor_->spin();  // 先启动 executor
});

std::this_thread::sleep_for(std::chrono::milliseconds(500));
moveit_interface_->initMoveIt();  // 后创建 MoveGroupInterface
```

### 问题3: MoveIt2规划失败

**错误**: `PLANNING FAILED! Could not find plan to goal`

**检查**:
1. MoveIt2控制环境是否正常启动
2. 目标位姿是否可达
3. 关节限位是否合理
4. 是否有碰撞

**调试**:
```bash
# 查看MoveIt2 RViz可视化
ros2 launch chery_paint_bring_up system.launch.py

# 查看planning scene
ros2 topic echo /monitored_planning_scene
```

### 问题4: 轨迹跟随失败

**错误**: `ExecutePaintTrajectory returned FAILURE`

**检查**:
1. CSV文件路径是否正确
2. CSV格式是否正确（6列：x,y,z,roll,pitch,yaw）
3. 轨迹点是否在工作空间内

**调试**:
```bash
# 检查CSV文件
head -n 5 /home/xuhongwei/AUBO_i10/trajectory/trajectory_radians.csv

# 检查文件权限
ls -l /home/xuhongwei/AUBO_i10/trajectory/*.csv
```

### 问题5: Groot2 无法连接

**错误**: Groot2 显示 "Connection Failed"

**检查**:
1. `task_config.yaml` 中 `groot_monitoring: true`
2. 防火墙是否允许端口 1667
3. paint_bt_node 是否正常运行

**解决**:
```bash
# 检查端口占用
netstat -tuln | grep 1667

# 临时关闭防火墙测试
sudo ufw disable
```

### 问题6: 循环模式无法停止

**解决**:
```bash
# 发送stop命令
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand \
  "{command: 'stop'}"

# 或直接终止节点
pkill -9 paint_bt_node
```

---

## 📝 更新日志

### Version 2.1.0 (2026-01-29)

#### 新增功能
- 📷 **相机集成**: 集成 Mech-Eye 3D 相机系统
- 🔗 **手眼标定**: 自动加载标定参数并发布TF变换
- 🚀 **一键启动**: system.launch.py 统一启动机器人和相机
- 🎛️ **相机控制**: enable_camera 参数支持灵活启用/禁用相机
- 📊 **视觉数据流**: 点云、深度图、彩色图像实时发布

### Version 2.0.0 (2026-01-28)

#### 重大变更
- ♻️ **架构重构**: 从 Python (py_trees) 迁移到 C++ (BehaviorTree.CPP)
- ♻️ **XML定义**: 行为树使用 XML 定义，替代 Python 代码
- 🧵 **多线程架构**: MultiThreadedExecutor + 独立 MoveIt 线程
- 🛡️ **线程安全**: MoveGroupInterface 必须在 executor spin 后初始化
- 🔌 **服务架构**: 实现 GetPaintTrajectory 服务通信模式

#### 新增功能
- ✅ **Groot2 支持**: 实时行为树可视化监控
- ✅ **性能优化**: C++ 实现，显著提升执行效率
- ✅ **配置分离**: system_config.yaml + task_config.yaml
- ✅ **场景与轨迹节点**: scene_trajectory_node.cpp（场景设置+轨迹记录）
- ✅ **轨迹服务器**: trajectory_server_node 提供轨迹数据
- ✅ **可配置速度**: cartesian_speed 参数支持动态调节

#### Bug修复
- 🐛 修复 CurrentStateMonitor 不接收 joint_states 问题（executor 启动顺序）
- 🐛 修复 `getCurrentState(timeout)` 导致的 10 秒延迟（改用 `setStartStateToCurrentState()`）
- 🐛 移除不必要的 mutex 锁（行为树顺序执行）
- 🐛 移除重复的 CSV 加载代码，采用服务模式

#### 性能改进
- ⚡ 轨迹规划时间：从 10+ 秒降至 0.28 秒
- ⚡ 完整任务执行：645 个轨迹点，约 54 秒完成
- ⚡ C++ 实现相比 Python 提升约 3-5 倍性能

#### 文件清理
- 🗑️ 删除所有测试文件（test_qos.cpp, test_moveit_basic.cpp 等）
- 🗑️ 删除 Python 相关依赖（py_trees, pymoveit2）

---

## 📞 技术支持

### 调试日志

启用详细日志输出：

```bash
# 设置日志级别
export RCUTILS_CONSOLE_OUTPUT_FORMAT="[{severity}] [{name}]: {message}"
export RCUTILS_LOGGING_USE_STDOUT=1

# 启动时启用 DEBUG 日志
ros2 launch chery_paint_bring_up bt_node.launch.py --log-level DEBUG
```

### 关键调试命令

```bash
# 查看节点列表
ros2 node list

# 查看服务列表
ros2 service list

# 查看话题列表
ros2 topic list

# 实时查看行为树状态
ros2 topic echo /behavior_tree_status

# 查看 MoveIt 规划场景
ros2 topic echo /monitored_planning_scene

# 测试服务调用
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand \
  "{command: 'test'}"
```

---

## 📞 联系方式

- **维护者**: xuhongwei
- **项目路径**: `/home/xuhongwei/AUBO_i10/src/chery_paint`
- **工作空间**: `/home/xuhongwei/AUBO_i10`

---

## 📄 许可证

Apache-2.0 License

---

**最后更新**: 2026年1月29日

**关键特性**:
- ✅ C++ BehaviorTree.CPP 架构
- ✅ XML 行为树定义
- ✅ 多线程 MoveIt2 集成
- ✅ Groot2 实时监控
- ✅ 服务通信架构（轨迹服务器 + 行为树客户端）
- ✅ 可配置速度参数
- ✅ Mech-Eye 3D 相机集成（点云/深度/彩色图像）
- ✅ 手眼标定TF变换自动发布
- ✅ 一键启动完整系统
- ✅ 生产就绪，无测试代码
