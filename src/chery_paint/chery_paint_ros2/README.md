# Chery Paint ROS2 - AUBO i10 C++ 行为树喷漆系统

> 基于 BehaviorTree.CPP 和 MoveIt2 原生接口的高性能喷漆控制系统

---

## 📦 概述

本包使用 C++ 实现行为树喷漆控制系统，直接调用 MoveIt2 原生接口，提供更好的性能和更精确的轨迹控制。

### ✨ 核心特性

- 🌳 **BehaviorTree.CPP**: 工业级 C++ 行为树框架
- 🤖 **MoveIt2 原生接口**: 直接使用 MoveGroupInterface，无中间层
- ⚡ **高性能**: C++ 实现，低延迟响应
- 🎯 **精确速度控制**: 转弯减速 + 高斯平滑
- 🔄 **动态任务管理**: 支持单次/循环执行
- 📡 **服务接口**: 与 Python 版本完全兼容

---

## 🚀 快速开始

### 1. 编译

```bash
cd /home/xuhongwei/AUBO_i10

# 编译包
colcon build --packages-select chery_paint_msg chery_paint_ros2

# 刷新环境
source install/setup.bash
```

### 2. 启动

#### 方式一：分步启动（推荐调试时使用）

```bash
# 终端1: 启动 MoveIt2 控制环境
ros2 launch aubo_i10_moveit_control aubo_moveit_control.launch.py

# 终端2: 启动行为树节点
ros2 launch chery_paint_bring_up paint_system.launch.py
```

#### 方式二：一键启动

```bash
# 启动完整系统（MoveIt2 + 行为树节点）
ros2 launch chery_paint_bring_up paint_system.launch.py
```

### 3. 发送命令

```bash
# 单次喷漆
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand "{command: 'paint'}"

# 循环喷漆
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand "{command: 'paint_loop'}"

# 复位到 Home
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand "{command: 'reset'}"

# 测试位姿切换
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand "{command: 'test'}"

# 停止当前任务
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand "{command: 'stop'}"
```

---

## 📁 包结构

```
chery_paint_cpp/
├── include/chery_paint_cpp/
│   ├── behaviors.hpp        # 行为定义头文件
│   └── moveit_interface.hpp # MoveIt2 接口封装
├── src/
│   ├── behaviors/
│   │   ├── move_to_named_pose.cpp      # 移动到命名位姿
│   │   ├── execute_paint_trajectory.cpp # 执行喷漆轨迹
│   │   └── delay_behavior.cpp          # 延时行为
│   ├── moveit_interface.cpp # MoveIt2 接口实现
│   └── paint_bt_node.cpp    # 主节点
├── config/
│   └── paint_config.yaml    # 配置文件
├── launch/
│   ├── paint_bt.launch.py   # 单独启动节点
│   └── paint_system.launch.py # 完整系统启动
├── CMakeLists.txt
└── package.xml
```

---

## 🎯 行为树结构

### 喷漆任务 (PaintTask)

```
Sequence
├── MoveToNamedPose (pre_paint)
├── Delay (1.0s)
├── ExecutePaintTrajectory
├── Delay (1.0s)
└── MoveToNamedPose (home)
```

### 复位任务 (ResetTask)

```
Sequence
└── MoveToNamedPose (home)
```

### 测试任务 (TestTask)

```
Sequence
├── MoveToNamedPose (home)
├── Delay (2.0s)
├── MoveToNamedPose (pre_paint)
├── Delay (2.0s)
└── MoveToNamedPose (home)
```

---

## ⚙️ 配置参数

编辑 [config/paint_config.yaml](config/paint_config.yaml):

```yaml
joint_positions:
  home: [0.0, 30.0, 130.0, 15.0, 90.0, 0.0]        # 单位：度
  pre_paint: [0.0, 22.0, 143.0, 35.0, 90.0, 0.0]

trajectory:
  csv_file: "/home/xuhongwei/AUBO_i10/trajectory/trajectory_radians.csv"
  csv_file_mirror: "/home/xuhongwei/AUBO_i10/trajectory/trajectory_radians_mirror.csv"
  cartesian_speed: 0.05          # m/s
  use_mirror: false
  enable_velocity_modulation: true
  smooth_window: 40
```

---

## 🔧 服务接口

| 服务名 | 类型 | 描述 |
|--------|------|------|
| `~/send_command` | `chery_paint_msg/srv/SendCommand` | 发送任务命令 |

| 命令 | 描述 |
|------|------|
| `paint` | 单次喷漆任务 |
| `paint_loop` | 循环喷漆任务 |
| `reset` | 复位到 Home 位姿 |
| `test` | 测试位姿切换 |
| `stop` | 停止当前任务 |

---

## 📡 话题

| 话题名 | 类型 | 描述 |
|--------|------|------|
| `/paint_status` | `std_msgs/msg/String` | 任务状态 |

---

## 🆚 与 Python 版本对比

| 特性 | Python (chery_paint_ros2) | C++ (chery_paint_cpp) |
|------|---------------------------|------------------------|
| 行为树框架 | py_trees | BehaviorTree.CPP |
| MoveIt2 接口 | pymoveit2 (简化封装) | MoveGroupInterface (原生) |
| 性能 | 一般 | 高 |
| 轨迹精度 | 依赖 pymoveit2 | 完全控制 |
| 服务接口 | ✅ 相同 | ✅ 相同 |
| 命令兼容 | ✅ | ✅ |

---

## 🎨 Groot2 可视化

本系统集成了 **Groot2** 实时行为树可视化支持，可在运行时监控行为树的执行状态。

### ✨ 功能特性

- 🔍 **实时监控**: 查看当前行为树节点的执行状态
- 📊 **黑板数据**: 监控共享数据（MoveIt接口、节点状态等）
- 🎯 **节点高亮**: 正在执行的节点高亮显示
- 📝 **节点模型**: 自动导出节点定义供 Groot2 IDE 使用

### 📦 前置要求

需要安装 **Groot2 PRO** 版本（支持实时监控功能）：

```bash
# 下载安装包
wget https://www.behaviortree.dev/groot

# 或从官网下载
# https://www.behaviortree.dev/groot
```

> **注意**: 免费版 Groot2 仅支持静态 XML 查看，实时监控需要 PRO 版本。

### ⚙️ 启用 Groot2 监控

编辑配置文件 [config/task_config.yaml](config/task_config.yaml)：

```yaml
# Groot2 实时监控配置
groot_monitoring: true      # 启用/禁用监控
groot_port: 1667           # 监控端口（默认1667）
```

### 🚀 使用步骤

#### 1. 启动带监控的行为树节点

```bash
# 方式一：使用配置文件启动
ros2 launch chery_paint_bring_up paint_system.launch.py

# 方式二：命令行覆盖参数
ros2 run chery_paint_ros2 paint_bt_node --ros-args \
  -p groot_monitoring:=true \
  -p groot_port:=1667
```

启动后会看到提示信息：
```
✓ Groot2监控已启动，端口: 1667
  请在Groot2中连接到 localhost:1667
```

#### 2. 连接 Groot2

1. 启动 Groot2 应用程序
2. 点击 **"Connect"** 或 **"Monitor"**
3. 输入连接信息：
   - **Host**: `localhost`
   - **Port**: `1667`
4. 点击 **"Connect"**

#### 3. 导入节点模型（可选）

首次使用时，为获得完整的节点信息显示：

1. 在 Groot2 中点击 **"Load TreeNodes Model"**
2. 选择自动生成的模型文件：
   ```
   /home/xuhongwei/AUBO_i10/install/chery_paint_ros2/share/chery_paint_ros2/behaviors/tree_nodes_model.xml
   ```

此文件包含所有自定义行为节点的定义（输入/输出端口、描述等）。

#### 4. 执行任务并监控

```bash
# 发送喷漆命令
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand "{command: 'paint'}"
```

在 Groot2 中将实时看到：
- ✅ **SUCCESS**: 成功完成的节点（绿色）
- ⏳ **RUNNING**: 正在执行的节点（黄色高亮）
- ❌ **FAILURE**: 失败的节点（红色）
- ⏸️ **IDLE**: 未执行的节点（灰色）

### 🔧 高级配置

#### 自定义监控端口

如果端口 `1667` 被占用，可更改为其他端口：

```yaml
# config/task_config.yaml
groot_port: 1668  # 使用自定义端口
```

或通过命令行：
```bash
ros2 run chery_paint_ros2 paint_bt_node --ros-args -p groot_port:=1668
```

#### 开发模式 vs 生产模式

| 模式 | groot_monitoring | 说明 |
|------|------------------|------|
| **开发模式** | `true` | 启用实时监控，便于调试和验证行为树逻辑 |
| **生产模式** | `false` | 禁用监控，减少网络开销，提升性能 |

### 📊 可监控的信息

通过 Groot2 可以看到：

1. **树结构**: 完整的行为树层级关系
2. **节点状态**: 每个节点的实时执行状态
3. **黑板数据** (Blackboard):
   - `moveit_interface`: MoveIt2接口对象
   - `node`: ROS2节点对象
4. **执行流程**: 节点执行顺序和路径

### 🐛 故障排除

#### Groot2 无法连接

1. **检查端口**: 确保端口未被占用
   ```bash
   netstat -tuln | grep 1667
   ```

2. **检查监控是否启用**:
   ```bash
   ros2 param get /paint_bt_node groot_monitoring
   # 应返回: Boolean value is: True
   ```

3. **检查防火墙**: 确保本地端口开放
   ```bash
   sudo ufw allow 1667/tcp
   ```

#### 节点显示为"Unknown"

需要导入 `tree_nodes_model.xml` 节点模型文件（参见上面"导入节点模型"步骤）。

#### 提示"Groot2 PRO required"

实时监控功能需要 Groot2 PRO 版本，免费版仅支持静态 XML 查看。

---

## 🔍 故障排除

### 1. 编译错误：找不到 behaviortree_cpp

```bash
sudo apt install ros-humble-behaviortree-cpp
```

### 2. 运行时错误：MoveIt2 未启动

确保先启动 MoveIt2 控制环境：
```bash
ros2 launch aubo_i10_moveit_control aubo_moveit_control.launch.py
```

### 3. 服务调用失败

检查节点是否正常运行：
```bash
ros2 node list | grep paint_bt_node
ros2 service list | grep send_command
```

---

## 📝 开发说明

### 添加新行为

1. 在 [include/chery_paint_cpp/behaviors.hpp](include/chery_paint_cpp/behaviors.hpp) 中声明行为类
2. 在 `src/behaviors/` 中实现行为
3. 在 `registerBehaviors()` 函数中注册
4. 在 `paint_bt_node.cpp` 的 XML 中使用

### 添加新任务

在 `paint_bt_node.cpp` 的 `createBehaviorTreeXML()` 中添加新的行为树 XML。

---

## 📜 许可证

Apache-2.0
