# AUBO i10 机械臂 MoveIt2 控制工作空间

基于 ROS2 Humble 和 MoveIt2 的 AUBO i10 机械臂控制解决方案

---

## 💻 系统要求

- Ubuntu 22.04 LTS
- ROS2 Humble Hawksbill
- MoveIt2
- Mech-Eye SDK 2.5.4+

---

## 📦 依赖安装

```bash
# ROS2 Humble 基础组件
sudo apt install -y \
ros-humble-desktop \
ros-humble-ros2-control \
ros-humble-ros2-controllers \
ros-humble-controller-manager

# MoveIt2
sudo apt install -y \
ros-humble-moveit \
ros-humble-moveit-ros-planning-interface \
ros-humble-moveit-planners

# 行为树框架
sudo apt install -y ros-humble-behaviortree-cpp-v3

# 图像和点云处理
sudo apt install -y \
ros-humble-cv-bridge \
ros-humble-pcl-conversions \
libopencv-dev \
libpcl-dev

# TF2变换库
sudo apt install -y \
ros-humble-tf2 \
ros-humble-tf2-ros \
ros-humble-tf2-geometry-msgs

# Python依赖
pip3 install numpy pandas matplotlib scipy

# Mech-Eye SDK
# 下载地址: https://www.mech-mind.com/download/
sudo dpkg -i MechEye-2.5.4-Linux-x86_64.deb
```

---

## 🚀 快速启动

### 喷漆系统（BehaviorTree.CPP）

```bash
# 编译
cd /home/xuhongwei/AUBO_i10
colcon build --packages-select chery_paint_msg chery_paint_ros2 chery_paint_bring_up
source install/setup.bash

# 终端1: 启动机器人 + MoveIt2 + 相机
ros2 launch chery_paint_bring_up system.launch.py

# 终端2: 启动行为树节点
ros2 launch chery_paint_bring_up bt_node.launch.py

# 终端3: 发送喷漆命令
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand "{command: 'paint'}"
```

**可用命令**：
- `paint` - 单次喷漆（自动记录轨迹）
- `reset` - 返回Home位姿
- `test` - 执行测试任务
- `stop` - 停止当前任务
- `capture_point_cloud` - 采集双视角点云
- `calculate_trajectory` - 点云配准计算喷漆轨迹

详细文档：[src/chery_paint/README.md](src/chery_paint/README.md)

---

## 📁 工作空间结构

```
AUBO_i10/
├── src/
│   ├── aubo_ros2_driver/              # AUBO官方驱动
│   │   ├── aubo_description/          # URDF模型
│   │   ├── aubo_moveit_config/        # MoveIt2配置
│   │   └── aubo_ros2_driver/          # 驱动核心
│   │
│   ├── chery_paint/                   # 喷漆系统
│   │   ├── chery_paint_ros2/          # C++行为树实现
│   │   ├── chery_paint_msg/           # 服务定义
│   │   └── chery_paint_bring_up/      # 启动配置
│   │
│   └── mecheye_ros2_interface/        # Mech-Eye相机接口
│
├── trajectory/                        # 轨迹数据
│   ├── trajectory_radians.csv         # 原始轨迹
│   ├── <MMDDHHmm>/                   # 记录的轨迹
│   └── scripts/                       # 分析脚本
│
├── point_cloud_data/                  # 点云数据
│   └── <timestamp>/                  # 采集的点云
│
└── README.md                          # 本文档
```

---

## 🎯 核心功能

### 喷漆系统（BehaviorTree.CPP）
- C++行为树架构，高性能任务执行
- XML定义任务，支持Groot2可视化
- 笛卡尔轨迹跟随，支持速度调制
- 末端轨迹自动记录（50Hz，CSV格式）

### 视觉系统（Mech-Eye 3D相机）
- 点云自动采集和坐标转换
- 手眼标定TF自动发布
- 可视化预览和用户确认
- PCD格式保存（含RGB颜色）

### 轨迹计算（NICP点云配准）
- 自动点云配准
- 法向量估计和插值
- 轨迹平滑处理
- 避障路径规划

---

## 📝 轨迹记录

喷漆任务自动记录末端轨迹：
- **采样率**: 50Hz
- **保存路径**: `/home/xuhongwei/AUBO_i10/trajectory/<MMDDHHmm>/tracking_data_<timestamp>.csv`
- **格式**: `timestamp,x,y,z,roll,pitch,yaw`

手动控制：
```bash
ros2 service call /trajectory_control chery_paint_msg/srv/SendCommand "{command: 'start'}"
ros2 service call /trajectory_control chery_paint_msg/srv/SendCommand "{command: 'stop'}"
ros2 service call /trajectory_control chery_paint_msg/srv/SendCommand "{command: 'save_to_file'}"
```

---

## 📷 点云采集

采集流程：
1. 移动到左右拍照位姿
2. 触发相机采集点云
3. 自动TF转换到base_link坐标系
4. 可视化预览
5. 用户确认后保存PCD文件

保存路径：`/home/xuhongwei/AUBO_i10/point_cloud_data/<timestamp>/`
- `left_point_cloud.pcd` - 左侧点云
- `right_point_cloud.pcd` - 右侧点云
- `left_image.png` - 左侧彩色图像
- `right_image.png` - 右侧彩色图像

---

## 🔧 配置文件

### 机器人配置
- **IP地址**: 192.168.1.60
- **控制频率**: 50Hz（WiFi）/ 100Hz（有线）
- **命名位姿**: home, pre_paint, safe_pose 等

### 相机配置
- **型号**: Mech-Mind Mech-Eye
- **安装方式**: Eye-in-Hand（末端安装）
- **手眼标定**: `chery_paint_bring_up/config/handeye_result.yaml`

### 行为树配置
- **任务文件**: `chery_paint_ros2/tasks/*.xml`
- **Groot2监控**: `chery_paint_bring_up/config/task_config.yaml`

---

## 📊 数据分析

轨迹分析脚本位于 `trajectory/scripts/`：
- `sliding_window_analysis.py` - 滑动窗口误差分析
- `analyze_error_distribution.py` - 误差分布分析
- `visualize_trajectories_3d.py` - 3D轨迹可视化

---

## ⚠️ 注意事项

1. 确保机械臂已上电并连接到 192.168.1.60
2. 启动前检查机械臂处于安全位置
3. WiFi模式下自动降低控制频率避免抖动
4. 点云采集需要相机话题正常发布
5. TF树必须包含 mechmind_camera → base_link 变换
