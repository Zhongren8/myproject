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
带数据记录功能的轨迹跟随节点，用于分析轨迹跟踪精度。

**功能：**
- 记录期望轨迹和实际轨迹数据
- 计算位置误差
- 记录速度数据
- 导出CSV格式数据用于后续分析

**使用方法：**
```bash
# 终端1: 启动MoveIt控制环境
ros2 launch aubo_i10_moveit_control aubo_moveit_control.launch.py

# 终端2: 启动轨迹跟随分析节点
ros2 launch aubo_i10_moveit_control trajectory_following_with_analysis.launch.py

# 终端3: 等待轨迹执行完成后，绘制分析图
ros2 run aubo_i10_moveit_control plot_trajectory_analysis.py /home/xuhongwei/AUBO_i10/trajectory/trajectory_data.csv
```

**输出数据格式：**

CSV文件保存在 `/home/xuhongwei/AUBO_i10/trajectory/trajectory_data.csv`，包含以下列：
- `timestamp`: 时间戳 (秒)
- `desired_joint0-5`: 期望关节位置 (弧度)
- `actual_joint0-5`: 实际关节位置 (弧度)
- `error_joint0-5`: 位置误差 (弧度)
- `desired_vel0-5`: 期望关节速度 (rad/s)
- `actual_vel0-5`: 实际关节速度 (rad/s)

**分析图表：**

绘图脚本会生成以下4张图表：
1. `position_errors.png`: 各关节位置跟踪误差（带统计信息：平均误差、最大误差、RMS误差）
2. `velocities.png`: 期望速度vs实际速度对比
3. `accelerations.png`: 加速度对比（数值微分计算）
4. `error_statistics.png`: 误差统计柱状图（平均、最大、RMS、标准差）

所有图表自动保存在轨迹文件所在目录，并在终端打印统计摘要。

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
│   ├── trajectory_following_with_analysis.cpp  # 精度分析节点
│   └── scene_setup_node.cpp                    # 场景设置节点
└── scripts/
    └── plot_trajectory_analysis.py             # 轨迹分析绘图脚本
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

**排查方法：** 使用轨迹分析节点记录数据并绘图分析
```bash
ros2 launch aubo_i10_moveit_control trajectory_following_with_analysis.launch.py
ros2 run aubo_i10_moveit_control plot_trajectory_analysis.py /home/xuhongwei/AUBO_i10/trajectory/trajectory_data.csv
```

## 许可证

本项目遵循与 AUBO ROS2 Driver 相同的许可证。

## 维护者

徐洪伟 (xuhongwei)
