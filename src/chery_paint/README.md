# Chery Paint - AUBO i10 喷漆系统

> 基于 py_trees 行为树架构的 AUBO i10 MoveIt2 喷漆控制系统

---

## 📦 系统概述

本系统将原有的 C++ MoveIt2 控制系统迁移到 Python 行为树架构，提供更灵活的任务调度和状态管理。系统由两个ROS2包组成：

### 📦 包组成

| 包名 | 类型 | 功能 |
|------|------|------|
| **chery_paint_ros2** | ament_python | 核心功能包：行为树任务、控制节点、配置 |
| **chery_paint_bring_up** | ament_python | 启动包：launch文件、系统集成 |

### ✨ 核心特性

- 🌳 **行为树架构**: 基于 `py_trees` 的模块化任务管理
- 🤖 **MoveIt2 集成**: 支持关节空间和笛卡尔空间运动规划
- 📍 **命名位姿**: YAML配置预定义位姿（home, pre_paint, safe_pose等）
- 🎨 **轨迹跟随**: CSV轨迹文件加载和笛卡尔路径执行
- 🔄 **安装依赖

```bash
# ROS2 依赖
sudo apt install -y \
    ros-humble-py-trees \
    ros-humble-py-trees-ros-interfaces \
    ros-humble-py-trees-ros \
    3. 启动系统

#### 方式一：完整启动（推荐）

```bash
# 一键启动MoveIt2 + 喷漆节点
ros2 launch chery_paint_bring_up paint_full.launch.py
```

#### 方式二：分步启动

```bash
# 终端1: 启动MoveIt2控制环境
ros2 launch aubo_i10_moveit_control aubo_moveit_control.launch.py

# 终端2: 启动喷漆节点
ros2 launch chery_paint_bring_up paint.launch.py
```

### 4. 控制喷漆

```bash
# 方式1: 服务调用
ros2 service call /paint_node/send_command std_srvs/srv/SetBool "{data: true}"

# 方式2: 命令行工具（如果实现）
ros2 run chery_paint_bring_up paint_control --start
colcon build --packages-select chery_paint_ros2
source install/setup.bash
```

### 2. 启动MoveIt2环境

```bash
# 终端1: 启动MoveIt2控制环境
ros2 launch aubo_i10_moveit_control aubo_moveit_control.launch.py
```

### 3. 启动喷漆节点

```bash
# 终端2: 启动行为树喷漆节点（使用chery_paint_bring_up包的launch文件）
ros2 launch chery_paint_bring_up paint.launch.py
```

### 4. 发送喷漆命令

```bash
# 终端3: 启动喷漆任务
ros2 service call /paint_node/send_command std_srvs/srv/SetBool "{data: true}"

# 停止任务
ros2 service call /paint_node/send_command std_srvs/srv/SetBool "{data: false}"
```

---

## 📋 行为树任务

### 喷漆任务流程

```
PaintTask (Sequence)
├── 1. MoveToPre      - 移动到预喷漆位姿
├── 2. Stabilize      - 延时1秒稳定
├── 3. ExecutePaint   - 执行喷漆轨迹跟随
├── 4. Complete       - 延时1秒完成
└── 5. MoveToSafe     - 移动到安全位姿
```

### 行为类说明

#### 1. MoveToNamedPose
**功能**: 移动机械臂到YAML配置的命名位姿

**参数**:
- `pose_name`: 位姿名称（home, pre_paint, safe_pose等）
- `static_pose`: 是否为静态目标（True=固定，False=从黑板读取）

**配置示例** (`config/paint_config.yaml`):
```yaml
joint_positions:
  home: [0.0, 30.0, 130.0, 15.0, 90.0, 0.0]        # 初始位姿
  pre_paint: [0.0, 22.0, 143.0, 35.0, 90.0, 0.0]   # 预喷漆位姿
  safe_pose: [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]      # 安全位姿
```

#### 2. ExecutePaintTrajectory
**功能**: 从CSV文件加载轨迹并执行笛卡尔路径跟随

**参数**:
- `csv_file`: CSV轨迹文件路径
- `cartesian_speed`: 笛卡尔速度（m/s），默认0.05
- `use_mirror`: 是否使用镜像轨迹

**CSV格式** (x,y,z,roll,pitch,yaw):
```
477.916742,-166.917097,272.791589,3.069469,-0.067424,0.036130
479.916888,-166.844764,272.927245,3.068815,-0.067927,0.036168
```
- xyz: 毫米
- rpy: 弧度

#### 3. CustomDelay
**功能**: 延时行为

**参数**:
- `delay_seconds`: 延时秒数

---

## ⚙️ 配置文件

### paint_config.yaml

```yaml
/**:
  ros__parameters:
    # 预定义关节位姿（度）
    joint_positions:
      home: [0.0, 30.0, 130.0, 15.0, 90.0, 0.0]
      pre_paint: [0.0, 22.0, 143.0, 35.0, 90.0, 0.0]
      safe_pose: [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]

    # 轨迹配置
    trajectory:
      csv_file: "/home/xuhongwei/AUBO_i10/trajectory/trajectory_radians.csv"
      cartesian_speed: 0.05  # m/s
      use_mirror: false

    # 注意：MoveIt和行为树配置已硬编码到代码中
    # - group_name: "manipulator"
    # 系统架构

```
chery_paint/                              # 喷漆系统根目录
├── README.md                             # 本文档（系统总览）
│
├── chery_paint_ros2/                     # 核心功能包
│   ├── chery_paint_ros2/                 # Python模块
│   │   ├── __init__.py
│   │   ├── bt_tasks.py                   # 行为树任务定义
│   │   │   ├── MoveToNamedPose           # 移动到命名位姿行为
│   │   │   ├── ExecutePaintTrajectory    # 执行喷漆轨迹行为
│   │   │   └── CustomDelay               # 延时行为
│   │   └── scripts/
│   │       ├── __init__.py
│   │       └── paint_node.py             # 主控制节点
│   ├── config/
│   │   └── paint_config.yaml             # 系统配置文件
│   ├── resource/
│   │   └── chery_paint_ros2              # ROS2资源标记
│   ├── package.xml                       # 包描述
│   ├── setup.py                          # 安装脚本
│   ├── setup.cfg                         # 安装配置
│   └── CHANGELOG.md                      # 变更日志
│
└── chery_paint_bring_up/                 # 启动包
    ├── launch/
    │   ├── paint.launch.py               # 喷漆节点启动
    │   └── paint_full.launch.py          # 完整系统启动（MoveIt2+喷漆）
    ├── config/
    │   └── (可选的启动配置)
    ├── package.xml                       # 包描述
    └── setup.py                          # 安装脚本
```

### 包职责分工

| 包 | 职责 | 主要内容 |
|---|------|----------|
| **chery_paint_ros2** | 核心功能 | 行为树任务、控制逻辑、配置文件 |
| **chery_paint_bring_up** | 系统集成 | Launch文件、参数管理、节点编排 | ├── bt_tasks.py              # 行为树任务定义
│   └── scripts/
│       ├── __init__.py
│       └── paint_node.py        # 主控制节点
├── config/
│   └── paint_config.yaml        # 配置文件
├── launch/
│   └── paint.launch.py          # 启动文件
├── resource/
│   └── chery_paint_ros2
├── package.xml
├── resource/
│   └── chery_paint_ros2
├── package.xml
├── setup.py
├── setup.cfg
└── README.md

注意：launch文件位于 chery_paint_bring_up 包中

### ROS2 依赖
```bash
sudo apt install -y \
    ros-humble-py-trees \
    ro节点状态
```bash
# 查看所有节点
ros2 node list

# 查看paint_node详细信息
ros2 node info /paint_node

# 查看行为树日志（详细状态转换）
ros2 launch chery_paint_bring_up paint.launch.py
```

### 检查MoveIt2连接
```bash
# 确认 move_action 服务可用
ros2 action list | grep move_action

# 查看MoveGroup服务
ros2 service list | grep move_group
指南

### 添加新行为

1. **创建行为类** - 在 `chery_paint_ros2/bt_tasks.py` 中：
   ```python
   class MyNewBehavior(py_trees.behaviour.Behaviour):
       def __init__(self, name="MyBehavior", **kwargs):
           super().__init__(name)
           # 初始化参数
       
       def setup(self, **kwargs):
           self.node = kwargs.get("node")
           # 设置ROS2资源
   ❓ 常见问题

### Q1: 编译失败提示找不到py_trees
```bash
# 解决方案：安装依赖
sudo apt install ros-humble-py-trees ros-humble-py-trees-ros
pip3 install py_trees
```

### Q2: 启动后没有反应
```bash
# 检查MoveIt2是否运行
ros2 node list | grep move_group

# 检查机械臂连接
ping 192.168.1.60  # 假设机械臂IP

# 查看节点日志
ros2 launch chery_paint_bring_up paint.launch.py --log-level debug
```

### Q3: 如何修改喷漆速度？
编辑 `config/paint_config.yaml`：
```yaml
trajectory:
  cartesian_speed: 0.08  # 修改此值（m/s）
```

### Q4: 如何添加新的命名位姿？
编辑 `config/paint_config.yaml`：
```yaml
joint_positions:
  my_new_pose: [0.0, 45.0, 90.0, 0.0, 45.0, 0.0]
```

### Q5: 行为树执行失败怎么办？
1. 查看日志找到失败的行为节点
2. 检查该行为的前置条件（如位姿是否可达）
3. 使用 `--log-level debug` 获取详细信息
4. 检查 `/paint_status` 话题的状态消息

---

## 🔗 相关文档

- **MoveIt2官方文档**: https://moveit.picknik.ai/humble/
- **py_trees文档**: https://py-trees.readthedocs.io/
- **AUBO SDK文档**: https://docs.aubo-robotics.cn/
- **ROS2 Humble文档**: https://docs.ros.org/en/humble/

---

## 📄 许可证

Apache-2.0

---

## 📞 支持与维护

- **维护者**: xuhongwei
- **最后更新**: 2026年1月22日
- **版本**: v1.0.1
- **ROS2版本**: Humble
- **Python版本**: 3.10+

---

## 🎯 TODO

- [ ] 添加循环喷漆模式
- [ ] 实现碰撞检测和自动恢复
- [ ] 添加轨迹记录和回放功能
- [ ] 开发RViz可视化插件
- [ ] 性能优化和速度提升
- [ ] 添加单元测试和集成测试
       def terminate(self, new_status):
           # 清理资源
           pass
   ```

2. **集成到任务树** - 在 `paint_node.py` 中：
   ```python
   def _create_paint_task(self):
       paint_sequence = py_trees.composites.Sequence(...)
       my_behavior = MyNewBehavior(name="MyStep")
       paint_sequence.add_child(my_behavior)
       return paint_sequence
   ```

### 修改任务流程

编辑 `chery_paint_ros2/scripts/paint_node.py` 中的 `_create_paint_task()` 方法：
```python
def _create_paint_task(self):
    # 修改任务顺序或添加新步骤
    paint_sequence = py_trees.composites.Sequence(name="PaintTask")
    paint_sequence.add_child(step1)
    paint_sequence.add_child(step2)
    # ... 添加更多步骤
    return paint_sequence
```

### 添加新Launch文件

在 `chery_paint_bring_up/launch/` 中创建新launch文件：
```python
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='chery_paint_ros2',
            executable='paint_node',
            name='paint_node',
            parameters=[...],
        ),
    ])
```

### 修改配置参数

编辑 `chery_paint_ros2/config/paint_config.yaml`：
```yaml
/**:
  ros__parameters:
    joint_positions:
      new_pose: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]  # 添加新位姿
    trajectory:
      new_param: value  # 添加新参数
```
ros2 topic list

# 查看所有服务
ros2 service list

# 实时查看TF树
ros2 run tf2_tools view_frames
```

### 行为树可视化（可选）
```bash
# 安装py_trees_ros_viewer（如果需要图形化调试）
pip3 install py_trees_ros_viewer

# 启动可视化工具
py-trees-tree-viewer--------|
| **语言** | C++ | Python |
| **架构** | 顺序执行 | 行为树状态机 |
| **扩展性** | 需重新编译 | 动态配置 |
| **可读性** | 中等 | 高（树状结构清晰） |
| **调试** | GDB | 行为树可视化 |
| **性能** | 高 | 中（Python开销） |

---

## 🐛 调试技巧

### 查看行为树日志
```bash
# 行为树会输出详细的状态转换日志
ros2 launch chery_paint_bring_up paint.launch.py
```

### 检查MoveIt连接
```bash
# 确认 move_action 服务可用
ros2 action list | grep move_action
```

### 监控任务状态
```bash
ros2 topic echo /paint_status
```

---

## 📝 开发说明

### 添加新行为

1. 在 `bt_tasks.py` 中创建新的 `py_trees.behaviour.Behaviour` 子类
2. 实现 `setup()`, `initialise()`, `update()`, `terminate()` 方法
3. 在 `paint_node.py` 的任务树中使用新行为

### 修改任务流程

编辑 `paint_node.py` 中的 `_create_paint_task()` 方法，调整行为树结构。

---

## 📄 许可证

Apache-2.0

---

**最后更新**: 2026年1月22日  
**版本**: v1.0.0  
**维护者**: xuhongwei
