# AUBO i10 MoveIt Control Package

AUBO i10 机械臂 MoveIt2 控制包，提供基础控制、轨迹跟随和轨迹跟踪精度分析功能。

## 功能模块

### 1. 基础控制节点 (basic_control)
基本的 MoveIt2 控制演示节点。

**使用方法：**
```bash
# 终端1: 启动MoveIt控制环境
ros2 launch aubo_i10_moveit_control aubo_moveit_control.launch.py

# 终端2: 启动基础控制节点
ros2 run aubo_i10_moveit_control basic_control
```

### 2. 轨迹跟随节点 (trajectory_following)
从CSV文件读取轨迹数据并执行，支持速度控制。

**CSV文件格式：**
- 文件路径: `/home/xuhongwei/AUBO_i10/trajectory/trajectory_radians.csv`
- 格式: `joint0,joint1,joint2,joint3,joint4,joint5` (单位: 弧度)
- 示例: `0.0,0.5,-1.2,0.0,0.0,0.0`

**使用方法：**
```bash
# 终端1: 启动MoveIt控制环境
ros2 launch aubo_i10_moveit_control aubo_moveit_control.launch.py

# 终端2: 启动轨迹跟随节点
ros2 launch aubo_i10_moveit_control trajectory_following.launch.py
```

**速度控制说明：**

本节点采用手动时间戳计算方法控制轨迹执行速度，核心代码为 `setManualTrajectoryTiming()` 函数。

关键参数：
- `max_joint_speed`: 最大关节速度 (rad/s)，默认 0.1 rad/s
- 调整方法: 修改 `trajectory_following.cpp` 第41行

工作原理：
1. 计算相邻轨迹点之间各关节的距离
2. 找出移动距离最大的关节
3. 根据设定速度计算到达该点所需时间: `time = distance / speed`
4. 为每个关节计算相应速度: `velocity[j] = distance[j] / time`
5. 设置加速度为0（匀速运动）

示例：
```cpp
// 设置关节最大速度为 0.1 rad/s (约 5.7°/s)
double max_joint_speed = 0.1;  // 可调整此值改变速度

// 速度参考（AUBO i10 关节速度限制约 3.15-3.2 rad/s）
// 0.05 rad/s - 极慢 (~2.8°/s, ~1.6% 最大速度)
// 0.1 rad/s  - 很慢 (~5.7°/s, ~3% 最大速度)  ← 当前设置
// 0.2 rad/s  - 慢   (~11.5°/s, ~6% 最大速度)
// 0.5 rad/s  - 中等 (~28.6°/s, ~15% 最大速度)
// 1.0 rad/s  - 较快 (~57°/s, ~30% 最大速度)
```

### 3. 轨迹跟踪精度分析节点 (trajectory_following_with_analysis)
带数据记录功能的笛卡尔轨迹跟随节点，用于分析轨迹跟踪精度。

**核心特性：**
- 从CSV读取笛卡尔轨迹（xyz + roll/pitch/yaw）
- 高精度笛卡尔规划（2mm步长）
- 实时记录末端实际位置和姿态（通过TF读取ee_link）
- 支持原始轨迹和镜像轨迹切换
- 导出CSV格式数据用于后续分析

**使用方法：**
```bash
# 终端1: 启动MoveIt控制环境
ros2 launch aubo_i10_moveit_control aubo_moveit_control.launch.py

# 终端2: 启动轨迹跟随分析节点
ros2 launch aubo_i10_moveit_control trajectory_following_with_analysis.launch.py

# 终端3: 等待轨迹执行完成后，运行滑动窗口分析
python3 /home/xuhongwei/AUBO_i10/trajectory/scripts/sliding_window_analysis.py
```

**轨迹文件支持：**
- 原始轨迹: `/home/xuhongwei/AUBO_i10/trajectory/trajectory_radians.csv`
- 镜像轨迹: `/home/xuhongwei/AUBO_i10/trajectory/trajectory_radians_mirror.csv`
- 切换方法: 修改 `trajectory_following_with_analysis.cpp` 中的 `csv_path` 变量

**CSV输入格式（毫米+弧度）：**
```
x,y,z,roll,pitch,yaw
521.2,-166.5,272.6,3.14159,0.0,0.0
...
```

**输出数据格式：**

CSV文件保存在 `/home/xuhongwei/AUBO_i10/trajectory/tracking_data_<timestamp>.csv`，包含以下列：
- `timestamp`: 时间戳 (秒)
- `x, y, z`: 实际末端位置 (米)
- `roll, pitch, yaw`: 实际末端姿态 (弧度)

**关键参数：**
- 笛卡尔步长: 0.002 (2mm)
- 速度缩放: 0.3 (30%最大速度)
- 加速度缩放: 0.3
- 数据采集频率: 50Hz
- 末端坐标系: `ee_link` (MoveIt规划末端)

**重要说明：**
- TF采集使用 `ee_link` 而非 `wrist3_Link`，确保与MoveIt规划末端一致
- `ee_link` 和 `wrist3_Link` 坐标系yaw角相差90°
- 建议使用滑动窗口分析脚本进行误差分析

## 轨迹分析工具

### 1. 滑动窗口误差分析 (sliding_window_analysis.py)
自动对齐理想轨迹和实际轨迹，计算跟踪误差。

**功能：**
- 自动识别轨迹起点，裁剪pre_paint移动段
- 滑动窗口匹配算法，自动对齐理想轨迹和实际轨迹
- 计算位置误差（X/Y/Z）和姿态误差（Roll/Pitch/Yaw）
- 生成5张分析图表
- 导出匹配结果CSV

**使用方法：**
```bash
# 使用脚本内置默认路径
python3 /home/xuhongwei/AUBO_i10/trajectory/scripts/sliding_window_analysis.py

# 或指定文件路径
python3 /home/xuhongwei/AUBO_i10/trajectory/scripts/sliding_window_analysis.py \
  /path/to/ideal.csv \
  /path/to/actual.csv \
  [window_size]
```

**输出图表：**
1. `3d_trajectory_comparison.png`: 3D轨迹对比（理想vs实际）
2. `sliding_window_errors.png`: 滑动窗口误差曲线
3. `trajectory_comparison.png`: XYZ分量对比
4. `matching_distribution.png`: 匹配点分布
5. `orientation_errors.png`: 姿态误差（Roll/Pitch/Yaw）

**窗口大小自适应：**
- 默认: 理想轨迹点数的15%
- 建议范围: 50-150个点
- 可通过第3个参数手动指定

### 2. 3D轨迹可视化 (visualize_trajectories_3d.py)
并排显示原始轨迹和镜像轨迹的3D对比图。

**功能：**
- 左侧显示原始轨迹（蓝色）
- 右侧显示镜像轨迹（橙红色）
- 标记起点（绿色）和终点（红色）
- 支持鼠标拖拽旋转3D视图

**使用方法：**
```bash
python3 /home/xuhongwei/AUBO_i10/trajectory/scripts/visualize_trajectories_3d.py
```

**Python依赖：**
```bash
pip install pandas matplotlib numpy
```

## 一键启动

**aubo_moveit_control.launch.py** - 一键启动完整MoveIt控制环境

此启动文件会自动启动以下所有必需节点：
- robot_state_publisher (发布机器人描述)
- joint_state_broadcaster (关节状态广播)
- joint_trajectory_controller (轨迹控制器)
- move_group (MoveIt运动规划)
- RViz2 (可视化界面)

**参数：**
- `robot_ip`: AUBO机器人IP地址 (默认: "192.168.1.60")
- `use_fake_hardware`: 是否使用仿真硬件 (默认: false)

**使用方法：**
```bash
# 使用默认IP (192.168.1.60)
ros2 launch aubo_i10_moveit_control aubo_moveit_control.launch.py

# 指定IP地址
ros2 launch aubo_i10_moveit_control aubo_moveit_control.launch.py robot_ip:=192.168.1.100

# 使用仿真模式
ros2 launch aubo_i10_moveit_control aubo_moveit_control.launch.py use_fake_hardware:=true
```

**注意事项：**
- 启动时间较长（约30-40秒），因为控制器加载需要时间
- 必须等待所有节点完全启动后才能运行控制节点
- 建议观察终端输出，确认所有节点启动完成

## 目录结构

```
aubo_i10_moveit_control/
├── CMakeLists.txt
├── package.xml
├── README.md
├── launch/
│   ├── aubo_moveit_control.launch.py          # 一键启动文件
│   ├── trajectory_following.launch.py          # 轨迹跟随启动文件
│   └── trajectory_following_with_analysis.launch.py  # 精度分析启动文件
├── src/
│   ├── basic_control.cpp                       # 基础控制节点
│   ├── trajectory_following.cpp                # 轨迹跟随节点
│   ├── trajectory_following_with_analysis.cpp  # 笛卡尔轨迹跟踪+数据采集
│   └── scene_setup_node.cpp                    # 场景设置节点
├── config/
│   └── aubo_i10.yaml                          # 通用参数配置
└── ../../trajectory/scripts/                   # 轨迹分析脚本
    ├── sliding_window_analysis.py              # 滑动窗口误差分析
    └── visualize_trajectories_3d.py            # 3D轨迹可视化对比
```

## 依赖项

- ROS2 Humble
- MoveIt2
- aubo_ros2_driver
- aubo_description
- aubo_moveit_config

## 编译

```bash
cd ~/AUBO_i10
colcon build --packages-select aubo_i10_moveit_control
source install/setup.bash
```

## 故障排除

### 1. move_group启动失败
**症状：** move_group节点崩溃或超时

**原因：** 控制器加载速度慢，move_group启动过早

**解决：** aubo_moveit_control.launch.py 已经包含足够的延迟，如果仍然失败，可以进一步增加延迟时间

### 2. 速度控制不生效
**症状：** 机械臂运行速度很快，忽略速度设置

**原因：** MoveIt的 `setMaxVelocityScalingFactor()` 对 `computeCartesianPath()` 无效

**解决：** 本包采用手动时间戳计算方法，已解决此问题。调整速度请修改 `trajectory_following.cpp` 中的 `max_joint_speed` 变量

### 3. 轨迹跟踪误差大
**症状：** 实际轨迹与期望轨迹偏差明显

**排查方法：** 使用轨迹分析节点记录数据并使用滑动窗口分析
```bash
ros2 launch aubo_i10_moveit_control trajectory_following_with_analysis.launch.py
python3 /home/xuhongwei/AUBO_i10/trajectory/scripts/sliding_window_analysis.py
```

**常见原因：**
- 笛卡尔步长太大（建议2mm）
- 速度/加速度设置过高（建议30%）
- 末端坐标系不一致（TF应读取ee_link而非wrist3_Link）

### 4. Yaw角相差90度
**症状：** 记录的yaw角与期望值相差约90度

**原因：** `wrist3_Link` 和 `ee_link` 坐标系定义不同，yaw角相差90°

**解决：** 确保TF读取使用 `ee_link`（MoveIt规划末端）
```cpp
// 正确方式
auto transform = tf_buffer_->lookupTransform(
    "base_link", "ee_link", tf2::TimePointZero);

// 错误方式（会导致yaw偏差90°）
auto transform = tf_buffer_->lookupTransform(
    "base_link", "wrist3_Link", tf2::TimePointZero);
```

## 许可证

本项目遵循与 AUBO ROS2 Driver 相同的许可证。

## 维护者

徐洪伟 (xuhongwei)
