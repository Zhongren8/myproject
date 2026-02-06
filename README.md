# AUBO i10 机械臂视觉引导喷漆系统

基于 ROS2 Humble 和 MoveIt2 的 AUBO i10 机械臂控制解决方案，集成 Mech-Eye 3D 视觉系统和 NICP 点云配准算法，实现高精度自适应喷涂作业。

---

## 🌟 项目特色

### 核心技术

- **BehaviorTree.CPP架构**: C++行为树实现模块化任务控制，支持Groot2实时监控
- **MoveIt2运动规划**: 笛卡尔轨迹跟随 + 碰撞检测 + 关节空间规划
- **NICP点云配准**: 基于法向量的ICP算法，实现亚厘米级精度
- **6项指标验证**: 全面验证轨迹质量（中心偏移、方向、位置、姿态等）
- **自动重试机制**: 验证失败自动重试（最多5次），确保作业可靠性
- **双轨迹记录**: 同时记录目标轨迹和实际轨迹，支持精度分析

### 系统优势

- **高精度**: 轨迹跟踪精度 < 3mm，姿态误差 < 2°
- **自适应**: 点云配准自动适应工件位姿变化
- **可视化**: RViz实时显示点云、轨迹、碰撞对象
- **易维护**: XML定义任务流程，无需重新编译即可修改
- **完整分析**: Python脚本提供轨迹精度统计和可视化

---

## 💻 系统要求

- **操作系统**: Ubuntu 22.04 LTS
- **ROS 版本**: ROS2 Humble Hawksbill
- **硬件**: AUBO i10 机械臂 + Mech-Eye 3D 相机
- **网络**: 千兆以太网（推荐）或 WiFi
- **存储**: 至少 20GB 可用空间（含依赖和数据）

---

## 📦 完整依赖安装

### 1. ROS2 Humble 基础组件

```bash
# ROS2 核心（如果尚未安装）
sudo apt update
sudo apt install -y software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install -y curl gnupg lsb-release
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(source /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update
sudo apt install -y ros-humble-desktop

# ROS2 控制器
sudo apt install -y \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-controller-manager \
  ros-humble-joint-state-publisher \
  ros-humble-joint-state-publisher-gui \
  ros-humble-robot-state-publisher
```

### 2. MoveIt2 运动规划

```bash
sudo apt install -y \
  ros-humble-moveit \
  ros-humble-moveit-ros-planning-interface \
  ros-humble-moveit-planners \
  ros-humble-moveit-ros-visualization \
  ros-humble-moveit-simple-controller-manager \
  ros-humble-pilz-industrial-motion-planner
```

### 3. 行为树框架

```bash
sudo apt install -y ros-humble-behaviortree-cpp-v3
```

### 4. TF2 变换库

```bash
sudo apt install -y \
  ros-humble-tf2 \
  ros-humble-tf2-ros \
  ros-humble-tf2-geometry-msgs \
  ros-humble-tf2-eigen
```

### 5. 图像和点云处理

```bash
# PCL (点云库)
sudo apt install -y \
  ros-humble-pcl-conversions \
  ros-humble-pcl-ros \
  libpcl-dev

# OpenCV
sudo apt install -y \
  ros-humble-cv-bridge \
  ros-humble-image-transport \
  libopencv-dev

# Eigen3
sudo apt install -y libeigen3-dev
```

### 6. Python 依赖

```bash
# Python3 基础
sudo apt install -y \
  python3-pip \
  python3-colcon-common-extensions \
  python3-rosdep

# 数据分析库
pip3 install --user numpy pandas matplotlib scipy
```

### 7. Mech-Eye SDK

从官网下载并安装 Mech-Mind Mech-Eye SDK：

```bash
# 下载地址: https://www.mech-mind.com/download/
# 选择版本: Mech-Eye SDK 2.5.4 或更高版本

# 安装
sudo dpkg -i MechEye-2.5.4-Linux-x86_64.deb

# 验证安装
mecheye-cli --version
```

### 8. NICP 点云配准

```bash
cd /home/xuhongwei/AUBO_i10/src/NICP
mkdir -p build && cd build
cmake ..
make -j$(nproc)

# 验证编译
./nicp --help
```

### 9. rosdep 初始化

```bash
sudo rosdep init
rosdep update
cd /home/xuhongwei/AUBO_i10
rosdep install --from-paths src --ignore-src -r -y
```

---

## 🚀 快速启动

### 编译工作空间

```bash
cd /home/xuhongwei/AUBO_i10
colcon build --packages-select \
  chery_paint_msg \
  chery_paint_ros2 \
  chery_paint_bring_up \
  aubo_description \
  aubo_moveit_config \
  mecheye_ros_interface

source install/setup.bash
```

### 启动喷漆系统

**完整系统（机器人 + MoveIt2 + 相机）**：

```bash
# 终端1: 启动机器人驱动、MoveIt2和相机
ros2 launch chery_paint_bring_up system.launch.py

# 等待系统初始化完成（约10秒）

# 终端2: 启动行为树节点
ros2 launch chery_paint_bring_up bt_node.launch.py

# 等待看到 "✓ 初始化完成，等待命令..." 后继续

# 终端3: 发送喷漆命令
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand "{command: 'paint'}"
```

### 可用命令

| 命令 | 功能 | 说明 |
|------|------|------|
| `paint` | 执行喷漆任务 | 完整流程：点云采集→轨迹计算→执行喷涂 |
| `reset` | 返回Home位姿 | 机械臂回到安全位置 |
| `capture_point_cloud` | 采集点云 | 双视角采集并保存PCD文件 |
| `calculate_trajectory` | 计算轨迹 | 使用已有点云计算喷漆轨迹 |
| `stop` | 停止任务 | 紧急停止当前执行的任务 |

**示例**：

```bash
# 采集点云
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand "{command: 'capture_point_cloud'}"

# 停止任务
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand "{command: 'stop'}"
```

### 禁用相机启动

如果不需要点云采集功能（仅测试运动）：

```bash
ros2 launch chery_paint_bring_up system.launch.py enable_camera:=false
```

详细使用说明参见：[src/chery_paint/README.md](src/chery_paint/README.md)

---

## 📁 工作空间结构

```
AUBO_i10/
├── src/                                    # 源代码
│   ├── chery_paint/                        # 喷漆系统（主项目）
│   │   ├── chery_paint_ros2/              # C++核心实现
│   │   │   ├── src/                       # 节点和行为实现
│   │   │   │   ├── paint_bt_node.cpp      # 行为树管理节点
│   │   │   │   ├── behaviors/             # 12个行为节点
│   │   │   │   │   ├── calculate_paint_trajectory.cpp  # NICP轨迹计算+验证
│   │   │   │   │   ├── execute_paint_trajectory.cpp    # 笛卡尔轨迹跟随
│   │   │   │   │   ├── capture_point_cloud.cpp         # 点云采集
│   │   │   │   │   └── ...
│   │   │   │   ├── scene_trajectory_node.cpp  # 场景管理+轨迹记录
│   │   │   │   ├── trajectory_server_node.cpp # 轨迹服务器
│   │   │   │   └── moveit_interface.cpp   # MoveIt2封装
│   │   │   ├── tasks/                     # XML行为树定义
│   │   │   │   ├── paint.xml             # 喷漆主任务
│   │   │   │   └── point_cloud_capture.xml
│   │   │   └── include/                   # 头文件
│   │   ├── chery_paint_msg/               # ROS2服务定义
│   │   └── chery_paint_bring_up/          # 启动和配置
│   │       ├── launch/                    # Launch文件
│   │       ├── config/                    # 配置YAML
│   │       │   ├── task_config.yaml       # 任务配置（位姿、NICP参数）
│   │       │   ├── system_config.yaml     # 系统配置（机器人IP、相机）
│   │       │   ├── handeye_result.yaml    # 手眼标定结果
│   │       │   └── tcp_to_gripper.yaml    # TCP变换
│   │       └── ideal_waypoints/           # 理想参考轨迹
│   │           └── pull_up_10cm_gripper_top_target_trajectory.csv
│   │
│   ├── aubo_ros2_driver/                  # AUBO官方驱动
│   │   ├── aubo_description/              # URDF机器人模型
│   │   ├── aubo_moveit_config/            # MoveIt2配置（SRDF、控制器）
│   │   ├── aubo_ros2_driver/              # 机器人驱动核心
│   │   ├── aubo_msgs/                     # AUBO消息定义
│   │   └── aubo_dashboard_msgs/           # 仪表盘消息
│   │
│   ├── mecheye_ros2_interface/            # Mech-Eye 3D相机接口
│   │   ├── src/                           # 相机节点实现
│   │   ├── srv/                           # 相机服务定义
│   │   └── launch/                        # 相机启动文件
│   │
│   └── NICP/                              # 点云配准（独立项目）
│       ├── build/                         # 编译输出
│       │   ├── nicp                       # 配准可执行文件
│       │   └── transform_trajectory       # 轨迹变换工具
│       └── data/                          # 模板数据
│           ├── glass_1.csv                # 模板点云
│           └── trajectory_rad.csv         # 基准轨迹
│
├── trajectory/                            # 轨迹数据（自动生成）
│   ├── <HHMMSS>_gripper_top_target_trajectory.csv    # 目标轨迹
│   ├── <HHMMSS>_gripper_top_actual_trajectory.csv    # 实际轨迹
│   ├── scripts/                           # 分析脚本
│   │   └── sliding_window_analysis.py     # 精度分析
│   └── analysis_<timestamp>/              # 分析结果
│       ├── position_errors.png
│       ├── orientation_errors.png
│       └── analysis_results.csv
│
├── point_cloud_data/                      # 点云数据（自动生成）
│   └── <timestamp>/
│       ├── left_point_cloud.pcd           # 左侧点云（base_link坐标系）
│       ├── right_point_cloud.pcd          # 右侧点云
│       ├── left_image.png                 # 左侧RGB图像
│       └── right_image.png                # 右侧RGB图像
│
├── build/                                 # Colcon编译输出
├── install/                               # 安装目录
├── log/                                   # 日志文件
│
├── analyze_latest_trajectory.sh           # 自动轨迹分析脚本
└── README.md                              # 本文档
```

---

## 🎯 核心功能详解

### 1. 行为树任务控制

**架构**: BehaviorTree.CPP v3
- C++实现，20Hz tick定时器驱动
- XML定义任务流程，支持Groot2实时监控
- 支持Retry/Fallback/Sequence/ForceSuccess等控制节点
- 黑板机制共享数据（MoveIt接口、点云、轨迹等）

**主要任务流程（paint.xml）**：
```
1. 清零可视化并开始发布
2. 移动到Home位姿
3. [Retry 最多5次]
   a. 移动到左侧拍照位姿 → 等待稳定 → 采集左侧点云
   b. 移动到右侧拍照位姿 → 等待稳定 → 采集右侧点云
   c. NICP点云配准计算轨迹 + 6项验证
4. 移动到预喷漆位姿
5. 开始轨迹记录
6. 执行喷漆轨迹（笛卡尔跟随）
7. 停止并保存轨迹记录
8. 返回Home位姿
```

**失败处理**：任何步骤失败时停止记录并返回Home

### 2. NICP点云配准与轨迹计算

**配准流程**：
1. 合并左右双视角点云（base_link坐标系）
2. 转换为纯XYZ格式（单位mm）
3. 调用NICP可执行文件：
   ```bash
   OMP_NUM_THREADS=<cpu_cores> nicp \
     --source template_cloud.csv \
     --target actual_cloud.txt \
     --output aligned_cloud.txt \
     -i 100 -w 0.5
   ```
4. 提取4×4转换矩阵
5. 变换基准轨迹到实际坐标系
6. 6项指标验证轨迹质量

**验证指标**：
- 中心偏移 (< 16cm)
- 方向偏差 (< 30°)
- 平均位置偏差 (< 15cm)
- 位置标准差 (< 3cm，检测一致性)
- 平均姿态偏差 (< 20°)
- 最大姿态偏差 (< 30°，检测翻转)

验证失败触发重试，最多5次。

### 3. 视觉系统（Mech-Eye 3D相机）

**特性**：
- Eye-in-Hand安装（相机固定在末端）
- 手眼标定自动发布TF变换
- 纹理点云采集（包含RGB颜色）
- 双视角覆盖（左右位姿40%重叠）

**TF变换链**：
```
base_link → gripper_top → gripper_tcp → mechmind_camera
     ↑          ↑              ↑                  ↑
  (固定)   (MoveIt2)      (静态TF)        (手眼标定)
```

**点云采集步骤**：
1. 移动到左侧拍照位姿
2. 调用相机服务 `/mecheye_ros_interface/capture_textured_point_cloud`
3. TF自动转换到base_link坐标系
4. 重复右侧
5. 发布到RViz可视化
6. 保存PCD文件（PointXYZRGB格式）

### 4. MoveIt2运动规划与执行

**规划器**: RRTConnect（默认）
**执行方式**：
- 关节空间运动（MoveToNamedPose）：快速点对点移动
- 笛卡尔空间运动（ExecutePaintTrajectory）：精确路径跟随

**安全机制**：
- 碰撞检测（桌面等障碍物自动添加）
- 速度/加速度缩放（0.05-0.8可调）
- 轨迹抬高功能（测试模式）
- 奇异位形避免

**碰撞对象**：
- 桌面：2.0m × 1.2m，旋转45°
- 中心：(-0.283, -0.919, -0.10)

### 5. 轨迹记录与精度分析

**实时记录**：
- 采样频率：50 Hz
- 记录坐标系：gripper_top（可配置）
- 数据格式：CSV（timestamp,x,y,z,roll,pitch,yaw）

**双轨迹对比**：
- target: 目标轨迹（计算或加载的理想路径）
- actual: 实际轨迹（通过TF实时查询）

**滑动窗口分析**：
```bash
cd /home/xuhongwei/AUBO_i10
./analyze_latest_trajectory.sh
```

分析指标：
- 位置误差：均值、标准差、最大值（mm）
- 姿态误差：均值、标准差、最大值（度）
- 时间序列曲线
- 误差分布直方图
- 3D轨迹对比图

典型精度：
- 位置误差：均值 < 5mm，标准差 < 2mm
- 姿态误差：均值 < 2°，标准差 < 1°

---

## 📝 轨迹数据管理

### 自动记录

喷漆任务自动记录双轨迹：

**1. Target轨迹**（目标轨迹）
- 来源：计算或加载的理想路径
- 文件名：`<HHMMSS>_<frame_name>_target_trajectory.csv`
- 生成时机：ExecutePaintTrajectory行为开始时

**2. Actual轨迹**（实际轨迹）
- 来源：机械臂实时位姿（TF查询）
- 文件名：`<HHMMSS>_<frame_name>_actual_trajectory.csv`
- 采样频率：50 Hz
- 记录范围：轨迹记录服务的start到stop区间

**CSV格式**（无表头）：
```csv
timestamp,x,y,z,roll,pitch,yaw
1706845823.456789,0.12345,-0.67890,0.45678,0.001234,-0.002345,1.570796
...
```
- 位置单位：米
- 姿态单位：弧度（ZYX欧拉角）
- 坐标系：base_link

### 手动控制

通过服务控制轨迹记录：

```bash
# 开始记录
ros2 service call /trajectory_control chery_paint_msg/srv/SendCommand "{command: 'start'}"

# 停止记录
ros2 service call /trajectory_control chery_paint_msg/srv/SendCommand "{command: 'stop'}"

# 保存到文件
ros2 service call /trajectory_control chery_paint_msg/srv/SendCommand "{command: 'save_to_file'}"

# 清空缓存
ros2 service call /trajectory_control chery_paint_msg/srv/SendCommand "{command: 'reset'}"
```

### 精度分析

**自动分析脚本**：

```bash
cd /home/xuhongwei/AUBO_i10
./analyze_latest_trajectory.sh
```

功能：
- 查找最新的target轨迹
- 在2分钟窗口内匹配actual轨迹
- 调用Python分析脚本
- 生成完整报告和可视化

**手动分析**：

```bash
cd /home/xuhongwei/AUBO_i10/trajectory/scripts
python3 sliding_window_analysis.py \
  --ideal ../201056_gripper_top_target_trajectory.csv \
  --actual ../201152_gripper_top_actual_trajectory.csv \
  --output ../analysis_160930
```

**输出文件**：
```
analysis_<timestamp>/
├── analysis_results.csv              # 逐点误差数据
├── position_errors.png               # 位置误差曲线
├── orientation_errors.png            # 姿态误差曲线
├── error_distribution.png            # 误差分布直方图
└── trajectory_comparison_3d.png      # 3D轨迹对比
```

### 服务调用示例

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
- **IP地址**: 192.168.3.60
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

1. 确保机械臂已上电并连接到 192.168.3.60
2. 启动前检查机械臂处于安全位置
3. WiFi模式下自动降低控制频率避免抖动
4. 点云采集需要相机话题正常发布
5. TF树必须包含 mechmind_camera → base_link 变换
---