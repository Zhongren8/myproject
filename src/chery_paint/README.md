# Chery Paint - AUBO i10 喷漆系统

> 基于 C++ 行为树架构的 AUBO i10 MoveIt2 喷漆控制系统

---

## 📦 系统概述

本系统采用 **C++ 行为树架构** 实现 AUBO i10 机械臂的喷漆控制，直接调用 MoveIt2 原生接口，提供高性能、高精度的轨迹控制。

### 📦 包组成

| 包名 | 类型 | 功能 |
|------|------|------|
| **chery_paint_ros2** | ament_cmake | **C++ 行为树实现（核心）** |
| **chery_paint_msg** | ament_cmake | 消息和服务定义 |
| **chery_paint_bring_up** | ament_cmake | 启动文件和系统配置 |

---

## ⭐ 核心特性

- 🚀 **高性能**: 直接调用 MoveIt2 原生接口
- 🎯 **精确控制**: 完整的速度调制和轨迹平滑
- 🛡️ **工业级**: BehaviorTree.CPP 框架
- 🔄 **动态任务管理**: 支持单次/循环执行
- 📡 **服务接口**: SendCommand 服务控制

### 快速启动

```bash
# 编译
colcon build --packages-select chery_paint_msg chery_paint_ros2
source install/setup.bash

# 启动（方式一：一键启动）
ros2 launch chery_paint_bring_up paint_system.launch.py

# 启动（方式二：分步启动）
# 终端1: MoveIt2
ros2 launch aubo_i10_moveit_control aubo_moveit_control.launch.py
# 终端2: 行为树节点
ros2 launch chery_paint_bring_up paint_system.launch.py

# 发送命令
ros2 service call /paint_bt_node/send_command chery_paint_msg/srv/SendCommand "{command: 'paint'}"
```

详细文档请查看 [chery_paint_ros2/README.md](chery_paint_ros2/README.md)

---

### 🏗️ 架构设计

```
chery_paint_ros2/
├── behaviors.py        # 基础行为定义（原子操作）
│   ├── MoveToNamedPose       - 移动到命名位姿
│   ├── ExecutePaintTrajectory - 执行喷漆轨迹
│   └── CustomDelay           - 延时行为
│
├── tasks.py            # 任务定义（行为组合）
│   ├── create_paint_task()      - 标准喷漆任务
│   ├── create_reset_task()      - 复位任务
│   ├── create_test_task()       - 位姿测试任务
│   └── create_safe_paint_task() - 带安全检查的喷漆任务
│
└── scripts/
    └── pytrees_node.py  # 行为树管理节点
        - 动态任务插入/删除
        - 命令接收与处理
        - 循环模式支持
```

### ✨ 核心特性

- 🌳 **行为树架构**: 基于 `py_trees` 的模块化任务管理
- 🔄 **动态任务管理**: 任务执行完成后自动从树中删除
- 🤖 **MoveIt2 集成**: 支持关节空间和笛卡尔空间运动规划
- 📍 **命名位姿**: 预定义位姿配置（home, pre_paint, safe_pose等）
- 🎨 **轨迹跟随**: CSV轨迹文件加载和笛卡尔路径执行
- 🔁 **循环执行**: 支持单次和循环喷漆模式
- 🛡️ **独立消息包**: 完全独立的服务接口定义

---

## 🚀 快速开始

### 1. 安装依赖

```bash
# ROS2 核心依赖
sudo apt install -y \
    ros-humble-py-trees \
    ros-humble-py-trees-ros-interfaces \
    ros-humble-py-trees-ros \
    ros-humble-moveit \
    ros-humble-moveit-ros-planning-interface

# Python依赖
pip3 install py_trees

# 安装 pymoveit2（Python MoveIt2 接口）
cd /home/xuhongwei/AUBO_i10/src/chery_paint
git clone https://github.com/AndrejOrsula/pymoveit2.git
cd /home/xuhongwei/AUBO_i10
colcon build --packages-select pymoveit2
source install/setup.bash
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

#### 方式一：完整启动（推荐）

```bash
# 启动MoveIt2和喷漆节点
ros2 launch chery_paint_bring_up paint_system.launch.py
```

#### 方式二：分步启动

```bash
# 终端1: 启动MoveIt2控制环境
ros2 launch aubo_i10_moveit_control aubo_moveit_control.launch.py

# 终端2: 启动喷漆节点
ros2 launch chery_paint_bring_up paint_system.launch.py
```

### 4. 发送控制命令

```bash
# 启动单次喷漆任务
ros2 service call /pytrees_node/send_command chery_paint_msg/srv/SendCommand \
  "{command: 'paint'}"

# 启动循环喷漆任务
ros2 service call /pytrees_node/send_command chery_paint_msg/srv/SendCommand \
  "{command: 'paint_loop'}"

# 复位到Home位姿
ros2 service call /pytrees_node/send_command chery_paint_msg/srv/SendCommand \
  "{command: 'reset'}"

# 执行测试任务
ros2 service call /pytrees_node/send_command chery_paint_msg/srv/SendCommand \
  "{command: 'test'}"

# 停止当前任务
ros2 service call /pytrees_node/send_command chery_paint_msg/srv/SendCommand \
  "{command: 'stop'}"
```

---

## 📋 任务定义

### 1. 标准喷漆任务 (paint)

```
PaintTask (Sequence)
├── 1. MoveToPre      - 移动到预喷漆位姿 (pre_paint)
├── 2. Stabilize      - 延时1秒稳定
├── 3. ExecutePaint   - 执行喷漆轨迹跟随
├── 4. Complete       - 延时1秒完成
└── 5. MoveToHome     - 移动到Home位姿
```

**代码示例** (tasks.py):
```python
def create_paint_task(csv_file, cartesian_speed=0.05, use_mirror=False):
    sequence = py_trees.composites.Sequence("PaintTask", memory=True)
    sequence.add_child(MoveToNamedPose("1.MoveToPre", pose_name="pre_paint"))
    sequence.add_child(CustomDelay("2.Stabilize", delay_seconds=1.0))
    sequence.add_child(ExecutePaintTrajectory("3.ExecutePaint", csv_file, cartesian_speed, use_mirror))
    sequence.add_child(CustomDelay("4.Complete", delay_seconds=1.0))
    sequence.add_child(MoveToNamedPose("5.MoveToHome", pose_name="home"))
    return sequence
```

### 2. 安全喷漆任务 (paint_safe)

增加了安全位姿作为起点和终点：

```
SafePaintTask (Sequence)
├── 1. MoveToSafe     - 移动到安全位姿
├── 2. SafeDelay      - 延时1秒
├── 3. MoveToPre      - 移动到预喷漆位姿
├── 4. Stabilize      - 延时1秒稳定
├── 5. ExecutePaint   - 执行喷漆轨迹跟随
├── 6. Complete       - 延时1秒完成
├── 7. ReturnToSafe   - 返回安全位姿
└── 8. MoveToHome     - 移动到Home位姿
```

### 3. 测试任务 (test)

依次访问各个位姿进行系统测试：

```
TestTask (Sequence)
├── 1. Home           - 移动到Home
├── 2. Delay          - 延时2秒
├── 3. PrePaint       - 移动到Pre Paint
├── 4. Delay          - 延时2秒
├── 5. Safe           - 移动到Safe
├── 6. Delay          - 延时2秒
└── 7. ReturnHome     - 返回Home
```

---

## 🧩 基础行为说明

### 1. MoveToNamedPose

**功能**: 移动机械臂到预定义的命名位姿

**参数**:
- `pose_name` (str): 位姿名称（home, pre_paint, safe_pose等）
- `static_pose` (bool): 是否为静态目标

**实现** (behaviors.py):
```python
class MoveToNamedPose(py_trees.behaviour.Behaviour):
    def __init__(self, name, pose_name, static_pose=True):
        super().__init__(name=name)
        self.pose_name = pose_name
        self.static_pose = static_pose
        # MoveIt2规划参数（硬编码）
        self.group_name = "manipulator"
        self.end_effector_link = "wrist3_Link"
```

### 2. ExecutePaintTrajectory

**功能**: 从CSV文件加载轨迹并执行笛卡尔路径跟随

**参数**:
- `csv_file` (str): CSV轨迹文件路径
- `cartesian_speed` (float): 笛卡尔速度 (m/s)，默认0.05
- `use_mirror` (bool): 是否使用镜像轨迹

**CSV格式** (x,y,z,roll,pitch,yaw):
```csv
477.916742,-166.917097,272.791589,3.069469,-0.067424,0.036130
479.916888,-166.844764,272.927245,3.068815,-0.067927,0.036168
481.917033,-166.772447,273.062912,3.068160,-0.068429,0.036206
```
- xyz: 毫米（自动转换为米）
- rpy: 弧度

### 3. CustomDelay

**功能**: 延时行为，用于位姿稳定或流程控制

**参数**:
- `delay_seconds` (float): 延时秒数

---

## ⚙️ 配置文件

### paint_config.yaml

位置: `chery_paint_bring_up/config/paint_config.yaml`

```yaml
/**:
  ros__parameters:
    # 轨迹配置
    trajectory:
      csv_file: "/home/xuhongwei/AUBO_i10/trajectory/trajectory_radians.csv"
      csv_file_mirror: "/home/xuhongwei/AUBO_i10/trajectory/trajectory_radians_mirror.csv"
      cartesian_speed: 0.05
      use_mirror: false
```

### 硬编码参数

以下参数在代码中硬编码（behaviors.py, pytrees_node.py）：

```python
# MoveIt2参数
group_name = "manipulator"          # 规划组名称
end_effector_link = "wrist3_Link"   # 末端执行器链接

# 行为树参数
tick_rate = 20  # Hz - 行为树更新频率
```

---

## 🔌 服务接口

### SendCommand 服务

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
| `paint_safe` | 执行带安全检查的喷漆任务 | ❌ |
| `reset` | 复位到Home位姿 | ❌ |
| `test` | 执行位姿测试任务 | ❌ |
| `stop` | 停止当前任务 | N/A |

**调用示例**:
```bash
# 请求
ros2 service call /pytrees_node/send_command chery_paint_msg/srv/SendCommand \
  "{command: 'paint'}"

# 响应
success: True
message: "命令 'paint' 已接收，开始执行"
```

---

## 🔄 行为树管理节点

### pytrees_node

**节点**: `pytrees_node`  
**包**: `chery_paint_ros2`  
**文件**: `scripts/pytrees_node.py`

#### 核心功能

1. **动态任务插入** (pre_tick_handler):
   - 接收命令后创建对应的任务树
   - 递归设置所有行为的节点引用
   - 插入到根节点的第一个位置

2. **自动任务清理** (post_tick_handler):
   - 检测任务状态（SUCCESS/FAILURE/RUNNING）
   - 任务完成后自动从树中删除 (prune_subtree)
   - 循环模式自动重启任务

3. **黑板状态管理**:
   ```python
   blackboard.set("paint_count", count)     # 喷漆次数
   blackboard.set("current_task", name)     # 当前任务名称
   blackboard.set("task_status", status)    # 任务状态
   ```

#### 主循环

```python
# 20Hz tick频率
period_ms = 1000.0 / 20  # 50ms

while rclpy.ok():
    # 处理ROS回调
    rclpy.spin_once(paint_manager, timeout_sec=0.001)
    
    # Tick行为树
    if current_time - last_tick_time >= period_ms / 1000.0:
        paint_manager.tree.tick()
        last_tick_time = current_time
    
    # 发布状态
    status_publisher.publish(status_msg)
    
    # 睡眠保持频率
    time.sleep(sleep_time)
```

---

## 📊 话题和服务

### 发布话题

| 话题 | 类型 | 频率 | 说明 |
|------|------|------|------|
| `/paint_status` | std_msgs/String | 20Hz | 任务状态 (idle/running) |

### 订阅话题

无（通过MoveIt2 Action与规划器通信）

### 提供服务

| 服务 | 类型 | 说明 |
|------|------|------|
| `~/send_command` | chery_paint_msg/SendCommand | 接收控制命令 |

### 调用服务

| 服务 | 类型 | 说明 |
|------|------|------|
| `/move_action` | moveit_msgs/MoveGroup | MoveIt2运动规划 |

---

## 🛠️ 开发指南

### 添加新行为

1. 在 `behaviors.py` 中定义新的行为类：

```python
class MyNewBehavior(py_trees.behaviour.Behaviour):
    def __init__(self, name, param1, param2):
        super().__init__(name=name)
        self.param1 = param1
        self.param2 = param2
        self.node = None
    
    def setup(self, node):
        self.node = node
    
    def initialise(self):
        # 任务开始时初始化
        pass
    
    def update(self):
        # 每次tick时执行
        # 返回: SUCCESS, FAILURE, RUNNING
        return py_trees.common.Status.SUCCESS
    
    def terminate(self, new_status):
        # 任务结束时清理
        pass
```

2. 在 `__init__.py` 中导出：

```python
from .behaviors import MyNewBehavior
__all__ = ["MyNewBehavior", ...]
```

### 添加新任务

在 `tasks.py` 中定义任务组合函数：

```python
def create_my_task(param1, param2):
    """创建自定义任务"""
    sequence = py_trees.composites.Sequence("MyTask", memory=True)
    
    # 添加行为
    sequence.add_child(MoveToNamedPose("Step1", "home"))
    sequence.add_child(MyNewBehavior("Step2", param1, param2))
    sequence.add_child(CustomDelay("Step3", 1.0))
    
    return sequence
```

### 添加新命令

在 `pytrees_node.py` 的 `create_work_tree()` 方法中添加：

```python
def create_work_tree(self, cmd):
    if cmd == "my_command":
        self.get_logger().info("创建自定义任务...")
        self.loop = False
        return create_my_task(param1, param2)
    # ... 其他命令
```

---

## 📁 文件结构

```
chery_paint/
├── README.md                    # 本文件
│
├── chery_paint_msg/             # 消息和服务定义包
│   ├── CMakeLists.txt
│   ├── package.xml
│   └── srv/
│       └── SendCommand.srv      # 命令服务定义
│
├── chery_paint_ros2/            # 核心功能包
│   ├── chery_paint_ros2/
│   │   ├── __init__.py
│   │   ├── behaviors.py         # 基础行为定义
│   │   ├── tasks.py             # 任务组合定义
│   │   └── scripts/
│   │       └── pytrees_node.py  # 行为树管理节点
│   ├── config/
│   │   └── paint_config.yaml    # 配置文件
│   ├── setup.py
│   └── package.xml
│
└── chery_paint_bring_up/        # 启动文件包
    ├── launch/
    │   └── paint_system.launch.py  # 系统启动文件
    ├── config/
    │   └── paint_config.yaml       # 系统配置
    ├── CMakeLists.txt
    └── package.xml
```

---

## 🐛 故障排查

### 问题1: 编译时 franka 包报错

**错误**: `franka_gripper` 或 `franka_hardware` 编译失败

**原因**: 这些包来自 pymoveit2 的示例代码，不是必需的

**解决**:
```bash
# 只编译需要的包，跳过 franka
cd /home/xuhongwei/AUBO_i10
colcon build --packages-select pymoveit2 chery_paint_msg chery_paint_ros2 chery_paint_bring_up
source install/setup.bash
```

### 问题2: 节点无法启动

**错误**: `ModuleNotFoundError: No module named 'chery_paint_msg'`

**解决**:
```bash
cd /home/xuhongwei/AUBO_i10
colcon build --packages-select chery_paint_msg
source install/setup.bash
```

### 问题2: MoveIt2规划失败

**错误**: `PLANNING FAILED! Could not find plan to goal`

**检查**:
1. MoveIt2控制环境是否正常启动
2. 目标位姿是否可达
3. 关节限位是否合理

**调试**:
```bash
# 查看MoveIt2 RViz可视化
ros2 launch aubo_i10_moveit_control aubo_moveit_control.launch.py
```

### 问题3: 轨迹跟随失败

**错误**: `ExecutePaintTrajectory returned FAILURE`

**检查**:
1. CSV文件路径是否正确
2. CSV格式是否正确（6列：x,y,z,roll,pitch,yaw）
3. 轨迹点是否在工作空间内

**调试**:
```bash
# 检查CSV文件
head /home/xuhongwei/AUBO_i10/trajectory/trajectory_radians.csv
```

### 问题4: 循环模式无法停止

**解决**:
```bash
# 发送stop命令
ros2 service call /pytrees_node/send_command chery_paint_msg/srv/SendCommand \
  "{command: 'stop'}"
```

---

## 📝 更新日志

### Version 1.0.0 (2026-01-22)

#### 新增
- ✅ 创建 `chery_paint_msg` 包 - 独立的服务定义
- ✅ `pytrees_node.py` - 动态任务管理节点
- ✅ `tasks.py` - 任务组合定义模块
- ✅ `behaviors.py` - 基础行为定义模块
- ✅ `chery_paint_bring_up` 包 - 系统启动和配置

#### 改进
- ✅ 架构分离：behaviors（原子操作）+ tasks（任务组合）+ pytrees_node（管理）
- ✅ 动态任务管理：任务完成后自动删除
- ✅ 循环模式支持：`paint_loop` 命令
- ✅ 完全独立：不依赖外部包（除MoveIt2）

#### 硬编码参数
- MoveIt2: `group_name="manipulator"`, `end_effector_link="wrist3_Link"`
- 行为树: `tick_rate=20Hz`

---

## 📞 联系方式

- **维护者**: xuhongwei
- **邮箱**: xuhongwei@example.com
- **项目路径**: `/home/xuhongwei/AUBO_i10/src/chery_paint`

---

## 📄 许可证

Apache-2.0 License
