# Chery Paint - AUBO i10 喷漆系统

基于 BehaviorTree.CPP 的 AUBO i10 机械臂视觉引导喷漆控制系统，集成 Mech-Eye 3D 相机和 NICP 点云配准算法，实现高精度自适应喷涂作业。

---

## 📦 系统架构

### 核心组件

- **paint_bt_node**: 行为树管理节点，任务调度和执行协调
- **trajectory_server_node**: 轨迹服务器，提供CSV轨迹加载服务
- **scene_trajectory_node**: 场景管理和轨迹记录（50Hz采样）
- **point_cloud_trajectory_pub_node**: 点云与轨迹可视化发布节点
- **camera_capture_node**: 相机循环采集节点（开发调试用）
- **moveit_interface**: MoveIt2 运动规划和执行封装
- **mecheye_ros_interface**: Mech-Eye 3D 相机接口（独立package）
- **NICP**: 点云配准和轨迹转换（外部可执行文件）

### 核心技术特性

#### 行为树架构（BehaviorTree.CPP v3）
- C++ 实现，高性能实时任务执行
- XML 定义任务流程，支持 Groot2 实时可视化监控
- 支持 Retry/Fallback/Sequence 等控制结构
- 黑板机制共享数据（MoveIt接口、点云、轨迹等）
- 定时器驱动（20Hz tick），解决死锁问题

#### 视觉引导系统
- **双视角点云采集**：左右两个位姿采集，全方位覆盖
- **TF自动转换**：点云从相机坐标系自动转换到 base_link
- **NICP点云配准**：基于法向量的迭代最近点算法
- **轨迹验证机制**：6项指标全面验证计算轨迹质量
- **自动重试**：验证失败时最多重试5次

#### 运动控制
- 笛卡尔轨迹跟随（MoveIt2 compute_cartesian_path）
- 速度调制（转弯减速，默认 0.05 m/s）
- 末端执行器坐标系可配置（默认 gripper_top）
- 碰撞检测（桌面等碰撞对象自动添加）
- 轨迹安全抬高功能（测试模式）

#### 轨迹记录与分析
- **实时记录**：50Hz 采样末端位姿
- **自动保存**：按时间戳分类（格式：`MMDDHHmm/`）
- **双轨迹对比**：target（目标）+ actual（实际）
- **精度分析**：滑动窗口匹配算法，计算位置和姿态误差
- **可视化工具**：3D轨迹对比、误差分布图

---

## 🚀 快速启动

### 前置条件

确保已完成以下准备：
1. 机械臂已上电并连接到 `192.168.3.60`
2. Mech-Eye 相机已连接并上电
3. 已完成手眼标定（`handeye_result.yaml` 配置完成）
4. 已编译工作空间（`colcon build`）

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

---

## 📋 可用命令

通过服务 `/paint_bt_node/send_command` 发送命令：

| 命令 | 功能 | 说明 |
|------|------|------|
| `paint` | 单次喷漆 | 完整流程：采集点云→计算轨迹→执行喷涂→记录轨迹 |
| `stop` | 停止当前任务 | 紧急停止（调用 haltTree()） |
| `capture_point_cloud` | 采集双视角点云 | 左右位姿采集→TF转换→可视化预览→保存PCD |
| `capture_point_cloud -l` | 循环采集点云 | 每次采集后等待用户确认继续 |

**命令示例**：
```bash
# 执行喷漆任务
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand "{command: 'paint'}"

# 采集点云
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand "{command: 'capture_point_cloud'}"

# 停止任务
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand "{command: 'stop'}"
```

---

## 📂 目录结构

```
chery_paint/
├── chery_paint_ros2/                   # C++ 核心实现
│   ├── src/
│   │   ├── paint_bt_node.cpp                      # 行为树管理节点
│   │   ├── trajectory_server_node.cpp             # 轨迹服务器
│   │   ├── moveit_interface.cpp                   # MoveIt2 封装
│   │   ├── scene_trajectory_node.cpp              # 场景和轨迹记录
│   │   ├── point_cloud_trajectory_pub_node.cpp    # 点云轨迹可视化发布
│   │   ├── camera_capture_node.cpp                # 相机循环采集（调试用）
│   │   ├── trajectory_saver_node.cpp              # 轨迹保存服务
│   │   ├── image_collector.cpp                    # 图像采集节点
│   │   └── behaviors/                             # 行为节点实现
│   │       ├── calculate_paint_trajectory.cpp     # 计算轨迹（NICP调用+验证）
│   │       ├── execute_paint_trajectory.cpp       # 执行轨迹（笛卡尔跟随）
│   │       ├── get_paint_trajectory.cpp           # 获取轨迹（服务调用）
│   │       ├── move_to_named_pose.cpp             # 移动到命名位姿
│   │       ├── capture_point_cloud.cpp            # 采集点云
│   │       ├── capture_color_image.cpp            # 采集彩色图像
│   │       ├── save_point_cloud.cpp               # 保存点云到PCD
│   │       ├── toggle_trajectory_recording.cpp    # 轨迹记录控制
│   │       ├── toggle_point_cloud_trajectory_publisher.cpp  # 可视化控制
│   │       ├── read_trajectory_from_file.cpp      # 从文件读取轨迹
│   │       ├── wait_seconds.cpp                   # 延时行为
│   │       └── register_behaviors.cpp             # 行为注册
│   ├── tasks/                                     # XML 行为树定义
│   │   ├── paint.xml                              # 喷漆任务（主流程）
│   │   ├── paint_test.xml                         # 测试任务
│   │   ├── point_cloud_capture.xml                # 点云采集任务
│   │   ├── obstacle_avoidance_test.xml            # 避障测试
│   │   └── tree_nodes_model.xml                   # 节点模型（Groot2）
│   ├── include/chery_paint_ros2/
│   │   ├── behaviors.hpp                          # 行为节点头文件
│   │   └── moveit_interface.hpp                   # MoveIt接口头文件
│   ├── CMakeLists.txt
│   └── package.xml
│
├── chery_paint_msg/                    # 服务定义
│   └── srv/
│       ├── SendCommand.srv                        # 命令服务
│       ├── GetPaintTrajectory.srv                 # 获取轨迹服务
│       ├── PublishPointCloud.srv                  # 发布点云服务
│       ├── PublishTrajectory.srv                  # 发布轨迹服务
│       └── SaveTrajectory.srv                     # 保存轨迹服务
│
└── chery_paint_bring_up/               # 启动配置
    ├── launch/
    │   ├── system.launch.py                       # 系统启动（机器人+MoveIt2+相机）
    │   └── bt_node.launch.py                      # 行为树节点启动
    ├── config/
    │   ├── system_config.yaml                     # 系统配置（机器人IP、相机等）
    │   ├── task_config.yaml                       # 任务配置（位姿、路径、NICP参数）
    │   ├── handeye_result.yaml                    # 手眼标定结果
    │   └── tcp_to_gripper.yaml                    # TCP到gripper变换
    ├── ideal_waypoints/
    │   └── pull_up_10cm_gripper_top_target_trajectory.csv  # 理想参考轨迹
    ├── CMakeLists.txt
    └── package.xml
```
---

## 🔍 轨迹验证机制

### 验证策略

为确保点云配准质量，系统对计算出的轨迹进行**6项全面验证**，与理想参考轨迹对比。

#### 理想参考轨迹
- 路径: `chery_paint_bring_up/ideal_waypoints/pull_up_10cm_gripper_top_target_trajectory.csv`
- 格式: `timestamp,x,y,z,roll,pitch,yaw` (CSV无表头，单位米和弧度)
- 点数: 645 个路点
- 来源: 实际手动示教或仿真生成的标准轨迹

### 验证指标

| 指标 | 说明 | 阈值 | 用途 |
|------|------|------|------|
| **中心偏移** | 轨迹几何中心的欧氏距离 | < 16 cm | 检测整体位置偏移 |
| **方向偏差** | 前10个点形成的主方向角度差 | < 30° | 检测轨迹朝向错误 |
| **平均位置偏差** | 逐点位置误差的均值 | < 15 cm | 评估整体跟踪精度 |
| **位置标准差** | 逐点位置误差的标准差 | < 3 cm | 检测轨迹一致性 |
| **平均姿态偏差** | 四元数夹角的均值 | < 20° | 评估姿态跟踪精度 |
| **最大姿态偏差** | 四元数夹角的最大值 | < 30° | 检测姿态翻转 |

### 验证流程

```cpp
bool validateAgainstIdealTrajectory(const vector<Pose>& waypoints)
{
    // 1. 加载理想轨迹
    vector<Pose> ideal_waypoints = loadIdealTrajectory();
    
    // 2. 计算中心偏移
    Point calc_center = computeCenter(waypoints);
    Point ideal_center = computeCenter(ideal_waypoints);
    double center_offset = distance(calc_center, ideal_center);
    
    // 3. 计算方向偏差（前10个点）
    double calc_angle = atan2(waypoints[9].y - waypoints[0].y, 
                               waypoints[9].x - waypoints[0].x);
    double ideal_angle = atan2(ideal_waypoints[9].y - ideal_waypoints[0].y, 
                                ideal_waypoints[9].x - ideal_waypoints[0].x);
    double angle_diff_deg = abs(calc_angle - ideal_angle) * 180 / PI;
    
    // 4. 逐点位置偏差统计
    double sum_error = 0, sum_error_sq = 0;
    for (size_t i = 0; i < min(waypoints.size(), ideal_waypoints.size()); i++) {
        double error = distance(waypoints[i], ideal_waypoints[i]);
        sum_error += error;
        sum_error_sq += error * error;
    }
    double avg_position_error = sum_error / count;
    double std_position_error = sqrt(variance);
    
    // 5. 姿态偏差统计（采样评估）
    double sum_orientation_diff = 0, max_orientation_diff = 0;
    for (size_t i = 0; i < waypoints.size(); i += sample_step) {
        double dot = quaternionDot(waypoints[i].orientation, 
                                    ideal_waypoints[i].orientation);
        double angle_deg = 2 * acos(abs(dot)) * 180 / PI;
        sum_orientation_diff += angle_deg;
        max_orientation_diff = max(max_orientation_diff, angle_deg);
    }
    double avg_orientation_diff = sum_orientation_diff / sample_count;
    
    // 6. 验证所有阈值
    bool passed = (center_offset < 0.16 &&
                   angle_diff_deg < 30.0 &&
                   avg_position_error < 0.15 &&
                   std_position_error < 0.03 &&
                   avg_orientation_diff < 20.0 &&
                   max_orientation_diff < 30.0);
    
    return passed;
}
```

### 输出示例

```
========== 轨迹验证指标 ==========
中心偏移:           8.2cm (阈值: <16cm)
方向偏差:           12.5度 (阈值: <30度)
逐点位置偏差平均:   6.7cm (阈值: <15cm)
位置偏差标准差:     1.8cm (阈值: <3cm)
平均姿态偏差:       8.3度 (阈值: <20度)
最大姿态偏差:       15.7度 (阈值: <30度)
================================
✓ 轨迹验证通过，所有指标符合要求
```

### 失败处理

- **验证失败**: 返回 `FAILURE`，触发行为树的 `Retry` 节点
- **最大重试次数**: 5 次（配置于 `paint.xml`）
- **重试逻辑**: 重新采集点云 → 重新计算轨迹 → 重新验证
- **可视化**: 即使验证失败，轨迹仍会发布到 RViz 供人工检查
- **日志记录**: 所有指标和失败原因记录到控制台

### 阈值调整

阈值基于实际测试数据优化，如需调整：

1. 修改 [calculate_paint_trajectory.cpp](chery_paint_ros2/src/behaviors/calculate_paint_trajectory.cpp#L683-L716)
2. 重新编译：`colcon build --packages-select chery_paint_ros2`
3. 测试验证新阈值

**调整建议**：
- 位置偏差相关（center_offset, avg_position_error）: 与点云质量和配准精度相关
- 姿态偏差相关（avg/max_orientation）: 与法向量估计精度相关
- 标准差（std_position_error）: 与轨迹平滑度相关



---

## 🎯 行为节点详解

系统包含 12 个行为节点，分为运动控制、数据获取、轨迹处理和辅助功能四大类：

### 运动控制类

#### MoveToNamedPose
移动到预定义的命名位姿（关节空间运动）

**功能**：
- 从 ROS 参数读取命名位姿的关节角度
- 使用 MoveIt2 规划并执行关节空间轨迹
- 支持速度和加速度缩放

**端口**：
- 输入: `pose_name` (string) - 位姿名称（如"home", "pre_paint"）
- 输入: `velocity_scale` (double, 默认0.1) - 速度缩放系数
- 输入: `acceleration_scale` (double, 默认0.1) - 加速度缩放系数

**预定义位姿**（配置于 `task_config.yaml`）：
- `home`: 安全位置（-76.55°, 53.96°, 119.14°, -23.54°, 90.20°, -33.60°）
- `pre_paint`: 喷涂预备位置
- `point_cloud_capture_left`: 左侧点云采集位置
- `point_cloud_capture_right`: 右侧点云采集位置

#### ExecutePaintTrajectory
执行喷漆轨迹（笛卡尔空间运动）

**功能**：
- 从黑板获取轨迹点数组
- 使用 MoveIt2 的 `computeCartesianPath` 规划笛卡尔路径
- 速度调制（转弯减速）
- 支持轨迹安全抬高（测试模式）
- 自动发布目标轨迹用于可视化
- 调用轨迹保存服务记录目标轨迹

**端口**：
- 输入: `waypoints` (vector<Pose>) - 轨迹点数组（base_link坐标系）
- 输入: `cartesian_speed` (double, 默认0.05) - 笛卡尔速度 (m/s)

**坐标系说明**：
- 输入轨迹点在 `base_link` 坐标系下
- 表示末端执行器（配置的 `end_effector_frame`）的目标位姿
- MoveIt2 自动处理末端执行器与关节之间的运动学

### 数据获取类

#### CapturePointCloud
采集点云数据

**功能**：
- 调用 Mech-Eye 相机服务采集纹理点云
- 自动 TF 转换到 base_link 坐标系
- 输出到黑板供后续行为使用

**端口**：
- 输出: `point_cloud` (PointCloud2::SharedPtr) - 点云数据

**TF 变换链**：
```
mechmind_camera → wrist3_link → base_link
```

#### CaptureColorImage
采集彩色图像

**功能**：
- 调用 Mech-Eye 相机服务采集 RGB 图像
- 用于质量检查或调试

**端口**：
- 输出: `color_image` (Image::SharedPtr) - RGB图像

#### GetPaintTrajectory
从轨迹服务器获取预定义轨迹

**功能**：
- 通过服务从 trajectory_server_node 加载 CSV 轨迹文件
- 将轨迹数据输出到黑板

**端口**：
- 输入: `trajectory_name` (string) - 轨迹文件名（不含.csv）
- 输入: `timeout` (double, 默认5.0) - 服务超时时间
- 输出: `waypoints` (vector<Pose>) - 轨迹点数组

### 轨迹处理类

#### CalculatePaintTrajectory
使用 NICP 点云配准计算喷漆轨迹

**功能**：
- 接收左右双视角点云
- 合并点云并转换为 NICP 格式（纯XYZ，单位mm）
- 调用 NICP 可执行文件进行点云配准
- 使用转换矩阵变换基准轨迹
- **6项指标验证轨迹质量**
- 发布点云和轨迹供 RViz 可视化
- 验证失败时触发重试（最多5次）

**NICP 配准流程**：
```
1. 读取模板点云（glass_1.csv）和基准轨迹（trajectory_rad.csv）
2. 合并左右点云 → 保存为 actual_cloud_xyz.txt
3. 执行 NICP 配准：nicp --source template --target actual
4. 获取转换矩阵：glass_transform_matrix.txt（4×4）
5. 变换轨迹：transform_trajectory --matrix M --input base_traj --output result
6. 读取结果轨迹并验证质量
```

**验证指标**（阈值参见下文"轨迹验证机制"）：
- 中心偏移 (< 16cm)
- 方向偏差 (< 30°)
- 逐点位置偏差平均 (< 15cm)
- 位置偏差标准差 (< 3cm)
- 平均姿态偏差 (< 20°)
- 最大姿态偏差 (< 30°)

**端口**：
- 输入: `left_point_cloud` (PointCloud2::SharedPtr)
- 输入: `right_point_cloud` (PointCloud2::SharedPtr)
- 输入: `timeout` (double, 默认30.0) - 计算超时时间
- 输出: `waypoints` (vector<Pose>) - 计算出的轨迹点

**配置参数**（`task_config.yaml`）：
```yaml
nicp:
  template_cloud: "/path/to/glass_1.csv"
  template_trajectory: "/path/to/trajectory_rad.csv"
  max_iterations: 100
  normal_weight: 0.5
```

**异步执行**：
- 使用 `std::async` 在后台线程执行配准
- 主线程检查超时和完成状态
- 返回 RUNNING 状态直到计算完成

#### ReadTrajectoryFromFile
从CSV文件读取轨迹（开发调试用）

**功能**：
- 直接从文件系统读取 CSV 轨迹文件
- 用于测试固定轨迹

**端口**：
- 输入: `file_path` (string) - CSV 文件完整路径
- 输出: `waypoints` (vector<Pose>)

### 辅助功能类

#### SavePointCloud
保存点云到PCD文件

**功能**：
- 将点云数据保存为 PCL PCD 格式
- 自动按时间戳创建目录

**端口**：
- 输入: `point_cloud` (PointCloud2::SharedPtr)
- 输入: `file_path` (string) - 保存路径

**保存路径**：
```
/home/xuhongwei/AUBO_i10/point_cloud_data/<timestamp>/
├── left_point_cloud.pcd
├── right_point_cloud.pcd
├── left_image.png
└── right_image.png
```

#### ToggleTrajectoryRecording
控制轨迹记录

**功能**：
- 通过服务控制 scene_trajectory_node 的记录状态
- 支持开始、停止、保存、清零操作

**端口**：
- 输入: `command` (string) - 控制命令
  - `"start"`: 开始记录
  - `"stop"`: 停止记录
  - `"save_to_file"`: 保存到文件
  - `"reset"`: 清空缓存
  - `"start_with_reset"`: 清零后开始
  - `"stop_with_reset"`: 停止并清零
- 输入: `timeout` (double, 默认2.0)

#### TogglePointCloudTrajectoryPublisher
控制可视化发布

**功能**：
- 控制 point_cloud_trajectory_pub_node 的发布状态
- 用于 RViz 可视化开关

**端口**：
- 输入: `command` (string) - `"start"` / `"stop"` / `"start_with_reset"`
- 输入: `timeout` (double, 默认2.0)

#### WaitSeconds
延时行为

**功能**：
- 同步阻塞延时
- 用于等待机械臂稳定或传感器准备

**端口**：
- 输入: `delay_seconds` (double) - 延时秒数

---

## 📝 轨迹记录与分析

### 自动记录

喷漆任务自动记录末端轨迹并保存，无需手动操作。

**记录参数**：
- **采样率**: 50 Hz
- **记录坐标系**: `gripper_top` (可配置)
- **数据格式**: CSV（无表头）
- **字段**: `timestamp,x,y,z,roll,pitch,yaw`
  - 位置单位: 米
  - 姿态单位: 弧度
  - 时间戳: UNIX 时间（秒）

**双轨迹记录**：
系统自动记录两种轨迹用于对比：
1. **target 轨迹**: 目标轨迹（由 ExecutePaintTrajectory 保存）
   - 文件名: `<HHMMSS>_<frame_name>_target_trajectory.csv`
   - 来源: 计算或加载的理想轨迹点
   
2. **actual 轨迹**: 实际执行轨迹（由 scene_trajectory_node 记录）
   - 文件名: `<HHMMSS>_<frame_name>_actual_trajectory.csv`
   - 来源: 机械臂实时位姿（通过 TF 查询）

**保存路径**：
```
/home/xuhongwei/AUBO_i10/trajectory/
├── 201056_gripper_top_target_trajectory.csv
├── 201152_gripper_top_actual_trajectory.csv
└── analysis_160930/
    ├── position_errors.png
    ├── orientation_errors.png
    └── analysis_results.csv
```

### 手动控制

如需手动控制轨迹记录：

```bash
# 开始记录
ros2 service call /trajectory_control chery_paint_msg/srv/SendCommand "{command: 'start'}"

# 停止记录
ros2 service call /trajectory_control chery_paint_msg/srv/SendCommand "{command: 'stop'}"

# 保存到文件
ros2 service call /trajectory_control chery_paint_msg/srv/SendCommand "{command: 'save_to_file'}"

# 清空缓存数据
ros2 service call /trajectory_control chery_paint_msg/srv/SendCommand "{command: 'reset'}"

# 清零后开始
ros2 service call /trajectory_control chery_paint_msg/srv/SendCommand "{command: 'start_with_reset'}"
```

### 轨迹分析工具

#### 自动分析脚本

使用自动脚本快速分析最新的轨迹对：

```bash
cd /home/xuhongwei/AUBO_i10
./analyze_latest_trajectory.sh
```

**功能**：
- 自动查找最新的 target 轨迹文件
- 在2分钟时间窗口内匹配对应的 actual 轨迹
- 调用滑动窗口分析脚本生成完整报告

#### 滑动窗口分析

Python 分析脚本实现精确的轨迹对比：

```bash
cd /home/xuhongwei/AUBO_i10/trajectory/scripts
python3 sliding_window_analysis.py \
  --ideal ../201056_gripper_top_target_trajectory.csv \
  --actual ../201152_gripper_top_actual_trajectory.csv \
  --output ../analysis_160930 \
  --search-window 300 \
  --stabilization-offset 0
```

**参数说明**：
- `--ideal`: 理想（目标）轨迹文件
- `--actual`: 实际执行轨迹文件
- `--output`: 分析结果输出目录
- `--search-window`: 起点搜索窗口大小（默认300点）
- `--stabilization-offset`: 稳定化偏移（跳过过渡段）

**分析方法**：
1. **起点对齐**: 在实际轨迹前N个点中搜索最接近理想起点的位置
2. **滑动窗口匹配**: 对每个实际点，在理想轨迹的窗口内找到最近点
3. **误差计算**: 
   - 位置误差: 欧氏距离 (mm)
   - 姿态误差: 四元数角度差 (度)
4. **统计分析**: 
   - 均值、标准差、最大值、最小值
   - 误差分布直方图
   - 时间序列曲线

**输出文件**：
```
analysis_<timestamp>/
├── analysis_results.csv              # 逐点误差数据
├── position_errors.png               # 位置误差曲线
├── orientation_errors.png            # 姿态误差曲线
├── error_distribution.png            # 误差分布直方图
└── trajectory_comparison_3d.png      # 3D轨迹对比图
```

**结果示例**：
```
============================================================
轨迹分析完成
============================================================
分析区间: 实际轨迹 [150, 950] vs 理想轨迹 [0, 645]
平均位置误差: 3.42 mm (标准差: 1.87 mm)
最大位置误差: 8.76 mm
平均姿态误差: 1.25 度 (标准差: 0.63 度)
最大姿态误差: 3.18 度
结果已保存到: /home/xuhongwei/AUBO_i10/trajectory/analysis_160930
```

### CSV 格式说明

所有轨迹文件采用统一的CSV格式（**无表头**）：

```csv
1706845823.456789,0.12345,-0.67890,0.45678,0.001234,-0.002345,1.570796
1706845823.476789,0.12346,-0.67889,0.45679,0.001235,-0.002344,1.570797
...
```

**字段说明**：
1. `timestamp`: UNIX时间戳（秒，double）
2. `x`: X坐标（米，double）
3. `y`: Y坐标（米，double）
4. `z`: Z坐标（米，double）
5. `roll`: Roll角（弧度，double）
6. `pitch`: Pitch角（弧度，double）
7. `yaw`: Yaw角（弧度，double）

**注意事项**：
- 文件无表头行，直接从数据开始
- 使用逗号分隔
- 坐标系为 `base_link`
- 姿态为欧拉角（ZYX顺序）



---

## 📷 点云采集

### 采集流程

完整的双视角点云采集流程：

```
1. 移动到左侧拍照位姿 (point_cloud_capture_left)
2. 等待机械臂稳定 (0.5秒)
3. 触发相机采集左侧纹理点云
4. TF 自动转换: mechmind_camera → base_link
5. 移动到右侧拍照位姿 (point_cloud_capture_right)
6. 等待机械臂稳定 (0.5秒)
7. 触发相机采集右侧纹理点云
8. TF 自动转换: mechmind_camera → base_link
9. 可视化预览（RViz查看双视角点云）
10. 保存PCD文件和彩色图像
```

### 采集命令

```bash
# 单次采集
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand "{command: 'capture_point_cloud'}"

# 循环采集（每次采集后等待用户确认）
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand "{command: 'capture_point_cloud -l'}"
```

### TF 变换链

点云采集依赖完整的 TF 变换树：

```
base_link (固定基座)
  └─ wrist3_link (机械臂末端，通过 MoveIt2 实时更新)
        └─ mechmind_camera (通过 handeye_result.yaml 静态变换)
```

**变换文件**：
- `handeye_result.yaml`: 相机到 wrist3_link 的手眼标定结果

### 保存格式

**保存路径**: `/home/xuhongwei/AUBO_i10/point_cloud_data/<timestamp>/`

**文件列表**:
```
point_cloud_data/
└── 20240203_153045/
    ├── left_point_cloud.pcd      # 左侧点云（base_link坐标系，含RGB）
    ├── right_point_cloud.pcd     # 右侧点云（base_link坐标系，含RGB）
    ├── left_image.png            # 左侧彩色图像
    └── right_image.png           # 右侧彩色图像
```

**PCD 格式**:
- 格式: PCL Binary PCD
- 点类型: `PointXYZRGB` (位置+颜色)
- 坐标系: `base_link`
- 单位: 米

### RViz 可视化

启动系统后，在 RViz 中添加以下 Display：

1. **PointCloud2**
   - Topic: `/published_point_cloud`
   - 固定坐标系: `base_link`
   - 用途: 查看降采样后的合并点云

2. **Path**
   - Topic: `/published_trajectory`
   - 颜色: 红色
   - 用途: 查看计算出的目标轨迹

3. **Path**
   - Topic: `/published_trajectory_pull_up`
   - 颜色: 绿色
   - 用途: 查看抬高后的执行轨迹（测试模式）

4. **Path**
   - Topic: `/recorded_trajectory`
   - 颜色: 蓝色
   - 用途: 查看实时记录的实际轨迹

### 点云质量要求

为确保 NICP 配准精度，点云应满足：

- **点数**: 左右点云各 > 10,000 点
- **密度**: 工件表面无明显空洞
- **重叠度**: 左右视角重叠区域 > 40%
- **噪声**: 无明显的离群点（相机内部已过滤）
- **光照**: 避免强反光或阴影

**常见问题**：
- 点云稀疏 → 调整相机曝光时间
- 空洞过多 → 调整拍照位姿或增加视角
- 配准失败 → 检查模板点云是否与实际工件匹配



---

## 🔧 配置文件详解

### system_config.yaml

系统级配置（机器人、相机、网络）

```yaml
/**:
  ros__parameters:
    # 机器人连接
    robot_ip: "192.168.1.60"         # AUBO机械臂IP
    control_frequency: 50.0           # 控制频率（WiFi=50Hz, 有线=100Hz）
    
    # 相机配置
    enable_camera: true               # 是否启动相机节点
    camera_name: "Mech-Eye"          # 相机设备名
    
    # TF静态变换
    tcp_to_gripper:                   # TCP到gripper_top的偏移
      translation: [0.0, 0.0, 0.12]  # [x, y, z] 单位米
      rotation: [0.0, 0.0, 0.0, 1.0] # [x, y, z, w] 四元数
    
    # MoveIt参数
    moveit:
      planning_time: 5.0
      num_planning_attempts: 10
```

### task_config.yaml

任务配置（位姿、轨迹、NICP参数）

```yaml
/**:
  ros__parameters:
    # ===== MoveIt2 配置 =====
    moveit:
      group_name: "aubo_i10"         # 规划组名称
      base_link_frame: "base_link"
      end_effector_frame: "gripper_top"  # 末端执行器坐标系
      joint_names: ["shoulder_joint", "upperArm_joint", "foreArm_joint", 
                    "wrist1_joint", "wrist2_joint", "wrist3_joint"]
      planner_id: "RRTConnectkConfigDefault"
      max_velocity: 1.0               # 最大速度缩放
      max_acceleration: 1.0           # 最大加速度缩放
    
    # ===== 预定义关节位姿（单位：度）=====
    joint_positions:
      home: [-76.55, 53.96, 119.14, -23.54, 90.20, -33.60]
      pre_paint: [-67.14, 12.22, 101.30, 0.71, 91.15, -23.12]
      point_cloud_capture_left: [-32.28, 14.47, 73.50, -30.56, 89.79, 12.64]
      point_cloud_capture_right: [-57.46, 9.18, 70.13, -28.61, 90.04, -12.53]
    
    # ===== 轨迹文件路径 =====
    trajectory_file_path: "/home/xuhongwei/AUBO_i10/trajectory"
    
    # ===== NICP 点云配准配置 =====
    nicp:
      template_cloud: "/home/xuhongwei/AUBO_i10/src/NICP/data/glass_1.csv"
      template_trajectory: "/home/xuhongwei/AUBO_i10/src/NICP/data/trajectory_rad.csv"
      max_iterations: 100             # NICP最大迭代次数
      normal_weight: 0.5              # 法向量权重 (0-1)
    
    # ===== 行为树配置 =====
    # 开发模式：bt_xml_dir 指向源码目录（修改XML立即生效）
    # 生产模式：bt_xml_dir 留空（使用install目录，需重新编译）
    bt_xml_dir: "/home/xuhongwei/AUBO_i10/src/chery_paint/chery_paint_ros2/tasks"
    
    # ===== Groot2 可视化监控 =====
    groot_monitoring: true            # 启用Groot2实时监控
    groot_publisher_port: 1667        # Groot2连接端口
    
    # ===== 轨迹执行行为配置 =====
    trajectory_execute_behavior:
      trajectory_pull_up: 0.10        # 轨迹Z轴抬高（米，测试安全用）
    
    # ===== 轨迹记录配置 =====
    trajectory_record_frame: "gripper_top"  # 记录哪个坐标系的位姿
```

**关键参数说明**：

- `end_effector_frame`: 末端执行器坐标系，必须与 URDF 中定义的 link 匹配
- `joint_positions`: 关节角度单位为**度**，系统自动转换为弧度
- `trajectory_pull_up`: 测试时可抬高轨迹避免碰撞（0表示禁用）
- `bt_xml_dir`: 留空则使用 `install/` 目录（需编译），指定路径可实现即改即用

### handeye_result.yaml

手眼标定结果（相机到TCP的变换）

```yaml
/**:
  ros__parameters:
    camera_in_end_effector:
      translation:
        x: 0.0123
        y: -0.0456
        z: 0.0789
      rotation:
        x: 0.0
        y: 0.0
        z: 0.0
        w: 1.0
```

**生成方法**：
1. 使用 MoveIt2 Calibration 或 Easy Handeye 进行手眼标定
2. 保存标定结果到此文件
3. 系统启动时自动发布静态 TF

### tcp_to_gripper.yaml

wrist3_link 到 gripper_top 的静态变换

```yaml
/**:
  ros__parameters:
    tcp_to_gripper_top:
      translation:
        x: 0.0
        y: 0.0
        z: 0.12
      rotation:
        x: 0.0
        y: 0.0
        z: 0.0
        w: 1.0
```

**用途**：
- TCP (Tool Center Point): 工具中心点
- gripper_top: 抓手顶部坐标系（用于轨迹规划）
- 通过此文件定义两者的固定偏移


---

## 💻 依赖要求

### 系统环境

- **操作系统**: Ubuntu 22.04 LTS
- **ROS 版本**: ROS2 Humble Hawksbill
- **编译器**: GCC 11+ (支持 C++17)
- **CMake**: 3.16+

### ROS2 依赖

```bash
# ROS2 核心
sudo apt install -y ros-humble-desktop

# MoveIt2
sudo apt install -y \
  ros-humble-moveit \
  ros-humble-moveit-ros-planning-interface \
  ros-humble-moveit-planners

# 行为树框架
sudo apt install -y ros-humble-behaviortree-cpp-v3

# 控制器
sudo apt install -y \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-controller-manager

# TF2和消息类型
sudo apt install -y \
  ros-humble-tf2 \
  ros-humble-tf2-ros \
  ros-humble-tf2-geometry-msgs

# 点云和图像处理
sudo apt install -y \
  ros-humble-pcl-conversions \
  ros-humble-cv-bridge
```

### 系统库

```bash
# PCL (点云库)
sudo apt install -y libpcl-dev

# OpenCV
sudo apt install -y libopencv-dev

# Eigen3
sudo apt install -y libeigen3-dev
```

### Python 依赖

```bash
pip3 install numpy pandas matplotlib scipy
```

### Mech-Eye SDK

从官网下载并安装：[https://www.mech-mind.com/download/](https://www.mech-mind.com/download/)

```bash
sudo dpkg -i MechEye-2.5.4-Linux-x86_64.deb
```

### NICP 点云配准

```bash
cd /home/xuhongwei/AUBO_i10/src/NICP
mkdir -p build && cd build
cmake ..
make -j$(nproc)
```

**注意**: NICP 是独立的 C++ 项目，不使用 ROS2，通过可执行文件调用。

详细依赖安装参见根目录 [README.md](../../README.md)

---

## 📊 Groot2 可视化

### 功能说明

Groot2 是 BehaviorTree.CPP 的官方可视化工具，支持：
- 实时监控行为树执行状态
- 查看节点执行顺序和返回值
- 调试行为树逻辑
- 查看黑板变量

### 启用步骤

1. **编辑配置文件** `config/task_config.yaml`：
   ```yaml
   groot_monitoring: true
   groot_publisher_port: 1667
   ```

2. **启动行为树节点**：
   ```bash
   ros2 launch chery_paint_bring_up bt_node.launch.py
   ```
   
   输出应包含：
   ```
   [paint_bt_node]: Groot2 Publisher 已启动（端口 1667）
   ```

3. **打开 Groot2**（需 PRO 版本）：
   - 下载: [https://www.behaviortree.dev/groot](https://www.behaviortree.dev/groot)
   - 点击 "Monitor" → "Connect"
   - 输入连接信息：
     - Host: `localhost`
     - Port: `1667`
   - 点击 "Connect"

4. **实时监控**：
   - 发送命令后，Groot2 中会实时显示节点执行状态
   - 绿色：SUCCESS
   - 红色：FAILURE
   - 黄色：RUNNING
   - 灰色：IDLE

### 导出行为树模型

系统启动时自动生成 `tree_nodes_model.xml`，包含所有注册的行为节点定义：

```bash
# 查看生成的模型文件
cat /home/xuhongwei/AUBO_i10/src/chery_paint/chery_paint_ros2/tasks/tree_nodes_model.xml
```

此文件可导入 Groot2 用于离线编辑行为树 XML。

### 调试技巧

- **查看黑板**: 在 Groot2 中展开节点查看输入/输出端口
- **暂停执行**: 使用 `stop` 命令暂停当前任务
- **日志配合**: 结合终端日志输出理解节点行为
- **重试观察**: 观察 Retry 节点的重试次数和逻辑

**注意**: Groot2 免费版仅支持离线编辑，实时监控功能需要 PRO 版本。