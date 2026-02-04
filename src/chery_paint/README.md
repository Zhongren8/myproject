# Chery Paint - AUBO i10 喷漆系统

基于 BehaviorTree.CPP 的 AUBO i10 机械臂喷漆控制系统，集成 Mech-Eye 3D 相机支持视觉引导作业。

---

## 📦 系统架构

### 核心组件

- **行为树节点** (paint_bt_node): 任务管理和执行协调
- **轨迹服务器** (trajectory_server_node): CSV轨迹加载和服务
- **MoveIt接口** (moveit_interface): 运动规划和执行封装
- **场景管理** (scene_trajectory_node): 碰撞对象和轨迹记录
- **相机集成** (mecheye_ros_interface): 点云采集和TF变换

### 功能特性

- C++ BehaviorTree.CPP 实现高性能任务执行
- XML定义行为树，支持Groot2可视化（需PRO版）
- 服务通信架构：轨迹服务器 + 行为树客户端
- 笛卡尔轨迹跟随，支持速度调制
- 末端轨迹自动记录（50Hz采样，CSV格式）
- 点云自动采集（TF转换 + 可视化预览）

---

## 🚀 快速启动

### 编译

```bash
cd /home/xuhongwei/AUBO_i10
colcon build --packages-select chery_paint_msg chery_paint_ros2 chery_paint_bring_up
source install/setup.bash
```

### 启动系统

```bash
# 终端1: 启动机器人 + MoveIt2 + 相机
ros2 launch chery_paint_bring_up system.launch.py

# 终端2: 启动行为树节点
ros2 launch chery_paint_bring_up bt_node.launch.py

# 终端3: 发送喷漆命令
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand "{command: 'paint'}"
```

### 禁用相机启动

```bash
ros2 launch chery_paint_bring_up system.launch.py enable_camera:=false
```

---

## 📋 可用命令

| 命令 | 功能 |
|------|------|
| `paint` | 单次喷漆（自动记录轨迹） |
| `reset` | 返回Home位姿 |
| `test` | 执行测试任务 |
| `stop` | 停止当前任务 |
| `capture_point_cloud` | 采集双视角点云 |
| `calculate_trajectory` | 点云配准计算喷漆轨迹 |

---

## 📂 目录结构

```
chery_paint/
├── chery_paint_ros2/          # C++核心实现
│   ├── src/
│   │   ├── paint_bt_node.cpp              # 行为树管理节点
│   │   ├── trajectory_server_node.cpp     # 轨迹服务器
│   │   ├── moveit_interface.cpp           # MoveIt2封装
│   │   ├── scene_trajectory_node.cpp      # 场景和轨迹记录
│   │   ├── camera_capture_node.cpp        # 相机循环采集
│   │   ├── point_cloud_trajectory_pub_node.cpp  # 点云轨迹发布
│   │   └── behaviors/                     # 行为节点实现
│   ├── tasks/                             # XML行为树定义
│   │   ├── paint.xml
│   │   ├── reset.xml
│   │   ├── capture_point_cloud.xml
│   │   └── calculate_paint_trajectory.xml
│   └── include/
├── chery_paint_msg/           # 服务定义
│   └── srv/
│       ├── SendCommand.srv
│       └── GetPaintTrajectory.srv
└── chery_paint_bring_up/      # 启动配置
├── launch/
│   ├── system.launch.py
│   └── bt_node.launch.py
└── config/
├── system_config.yaml
├── task_config.yaml
└── handeye_result.yaml
```

---

## 🎯 行为节点

| 行为 | 功能 |
|------|------|
| MoveToNamedPose | 移动到命名位姿 |
| GetPaintTrajectory | 从轨迹服务器获取轨迹 |
| ExecutePaintTrajectory | 执行喷漆轨迹（支持速度设置） |
| CalculatePaintTrajectory | NICP点云配准计算轨迹 |
| CapturePointCloud | 采集点云并转换坐标系 |
| CaptureColorImage | 采集彩色图像 |
| SavePointCloud | 保存点云到PCD文件 |
| ToggleTrajectoryRecording | 控制轨迹记录 |
| WaitSeconds | 延时操作 |

---

## 📝 轨迹记录

### 自动记录

喷漆任务自动记录末端轨迹并保存：
- **采样率**: 50Hz
- **保存路径**: `/home/xuhongwei/AUBO_i10/trajectory/<MMDDHHmm>/tracking_data_<timestamp>.csv`
- **格式**: `timestamp,x,y,z,roll,pitch,yaw`

### 手动控制

```bash
# 开始记录
ros2 service call /trajectory_control chery_paint_msg/srv/SendCommand "{command: 'start'}"

# 停止记录
ros2 service call /trajectory_control chery_paint_msg/srv/SendCommand "{command: 'stop'}"

# 保存到文件
ros2 service call /trajectory_control chery_paint_msg/srv/SendCommand "{command: 'save_to_file'}"

# 清空数据
ros2 service call /trajectory_control chery_paint_msg/srv/SendCommand "{command: 'reset'}"
```

---

## 📷 点云采集

### 功能说明

1. 移动到左右拍照位姿
2. 触发相机采集点云
3. 自动TF转换到base_link坐标系
4. 可视化预览
5. 用户确认后保存PCD文件

### 保存格式

**路径**: `/home/xuhongwei/AUBO_i10/point_cloud_data/<timestamp>/`
- `left_point_cloud.pcd` - 左侧点云
- `right_point_cloud.pcd` - 右侧点云
- `left_image.png` - 左侧彩色图像
- `right_image.png` - 右侧彩色图像

---

## 🔧 配置文件

### system_config.yaml
- 机器人IP和控制参数
- 相机启动配置
- TF变换参数

### task_config.yaml
- 轨迹文件路径
- Groot2监控端口
- 行为树任务文件

### handeye_result.yaml
- 手眼标定结果
- 相机-法兰变换矩阵

---

## 💻 依赖要求

- Ubuntu 22.04 LTS
- ROS2 Humble
- MoveIt2
- BehaviorTree.CPP (ros-humble-behaviortree-cpp-v3)
- Mech-Eye SDK 2.5.4+
- PCL, OpenCV, TF2

详细依赖安装参见根目录 [README.md](../../README.md)

---

## 📊 Groot2可视化

1. 编辑 `config/task_config.yaml`，设置 `groot_monitoring: true`
2. 启动行为树节点
3. 打开Groot2，连接到 `localhost:1667`
4. 实时查看行为树执行状态（需Groot2 PRO版本）
