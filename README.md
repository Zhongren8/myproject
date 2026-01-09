# AUBO i10 机械臂仿真控制工作空间

这是一个基于ROS2 Humble和MoveIt2的AUBO i10机械臂仿真控制工作空间，包含官方驱动包和自定义的MoveIt2控制包。

## 🚀 快速实验

### 基础控制演示
```bash
# 终端1：启动仿真环境
cd /home/xuhongwei/AUBO_i10 && source install/setup.bash
ros2 launch aubo_i10_moveit_control aubo_moveit_sim.launch.py

# 终端2：启动基础控制
cd /home/xuhongwei/AUBO_i10 && source install/setup.bash
ros2 launch aubo_i10_moveit_control basic_control.launch.py
```

### 轨迹跟随演示（椭圆弧）
```bash
# 终端1：启动仿真环境
cd /home/xuhongwei/AUBO_i10 && source install/setup.bash
ros2 launch aubo_i10_moveit_control aubo_moveit_sim.launch.py

# 终端2：启动轨迹跟随
cd /home/xuhongwei/AUBO_i10 && source install/setup.bash
ros2 launch aubo_i10_moveit_control trajectory_following.launch.py
```

## 📁 工作空间结构

```
AUBO_i10/
├── src/
│   ├── aubo_ros2_driver/          # 官方AUBO ROS2驱动包
│   │   ├── aubo_description/      # 机器人URDF模型
│   │   ├── aubo_moveit_config/    # MoveIt2配置（SRDF、运动学等）
│   │   ├── aubo_msgs/             # 消息定义
│   │   ├── aubo_dashboard_msgs/   # 仪表板消息
│   │   └── aubo_ros2_driver/      # 驱动核心
│   │
│   └── aubo_i10_moveit_control/   # 自定义MoveIt2控制包 ⭐
│       ├── src/
│       │   ├── basic_control.cpp          # 基础控制演示节点
│       │   └── trajectory_following.cpp   # 轨迹跟随节点（椭圆弧）
│       ├── launch/
│       │   ├── aubo_moveit_sim.launch.py      # 仿真环境启动
│       │   ├── basic_control.launch.py        # 基础控制启动
│       │   └── trajectory_following.launch.py # 轨迹跟随启动
│       ├── package.xml
│       └── CMakeLists.txt
│
├── build/                         # 编译输出
├── install/                       # 安装目录
└── log/                          # 日志文件
```

## 🎯 功能特性

### 官方驱动包功能
- ✅ AUBO全系列机械臂的URDF模型
- ✅ 完整的MoveIt2配置（SRDF、运动学、规划器）
- ✅ ROS2控制器集成
- ✅ 硬件接口支持

### 自定义控制包功能
- ✅ 基于MoveIt2的纯C++实现
- ✅ 关节空间运动规划
- ✅ 笛卡尔空间运动（椭圆弧轨迹跟随）
- ✅ 一键启动完整仿真环境
- ✅ 循环运动演示（关节+笛卡尔+末端轴移动）
- ✅ 自动化测试场景

## � 详细使用说明

### 前置条件

- Ubuntu 22.04
- ROS2 Humble
- MoveIt2 (v2.5.0+)

### 1. 编译工作空间

```bash
cd /home/xuhongwei/AUBO_i10
colcon build
source install/setup.bash
```

### 2. 启动仿真环境

#### 🎯 推荐方式：一键启动（默认aubo_i10）⭐

**终端1 - 启动完整仿真环境**：
```bash
cd /home/xuhongwei/AUBO_i10
source install/setup.bash
ros2 launch aubo_i10_moveit_control aubo_moveit_sim.launch.py
```

这将自动启动：
- ✅ ROS2 Control Node（fake hardware模式）
- ✅ Joint State Broadcaster（发布关节状态）
- ✅ Joint Trajectory Controller（执行轨迹）
- ✅ Robot State Publisher（发布TF）
- ✅ MoveGroup（运动规划服务）
- ✅ RViz（带MoveIt插件的可视化界面）
- ✅ Static TF Publisher

**终端2 - 选择一个控制节点**：
```bash
source install/setup.bash
# 方式A：基础控制演示（循环运动）
ros2 launch aubo_i10_moveit_control basic_control.launch.py

# 方式B：轨迹跟随演示（椭圆弧）
ros2 launch aubo_i10_moveit_control trajectory_following.launch.py
```指定其他机器人型号

如需使用其他型号（如aubo_i5、aubo_i20等）：
```bash
# 终端1
ros2 launch aubo_i10_moveit_control aubo_moveit_sim.launch.py aubo_type:=aubo_i5

# 终端2
ros2 launch aubo_i10_moveit_control basic_control.launch.py aubo_type:=aubo_i5
```

#### 连接真实机械臂

如果要连接真实机械臂：
```bash
# 终端1
ros2 launch aubo_i10_moveit_control aubo_moveit_sim.launch.py \
    use_fake_hardware:=false \
    robot_ip:=<机械臂IP地址>

# 终端2
ros2 launch aubo_i10_moveit_control basic_control.launch.py
```

### 3. 功能演示说明

#### 演示A：基础控制（循环运动）

自动执行以下动作序列：
1. 移动到命名位置（home）
2. 关节空间移动
3. 笛卡尔空间移动（直线路径）
4. 沿末端坐标系Z轴进刀（-10cm）
5. 沿末端坐标系Z轴退刀（+10cm）
6. 循环执行

#### 演示B：轨迹跟随（椭圆弧）

自动执行以下步骤：
1. 记录初始位置
2. 移动到轨迹起点
3. 沿椭圆弧轨迹运动（30个路径点）
   - 长半轴：8cm
   - 短半轴：5cm
   - 角度范围：0° ~ 270°
4. 返回初始位置

自动执行6个测试场景，演示所有运动规划功能。

## 💻 编程示例

### 基本使用

```cpp
#include <moveit/move_group_interface/move_group_interface.h>

// 创建MoveGroup对象
auto move_group = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
    node, "manipulator");

// 1. 移动到预定义位置
move_group->setNamedTarget("home");
move_group->move();

// 2. 设置关节角度
std::vector<double> joint_values = {0.5, -1.0, 1.5, 0.0, 1.57, 0.0};
move_group->setJointValueTarget(joint_values);
move_group->move();

// 3. 设置末端执行器位姿
geometry_msgs::msg::Pose target_pose;
target_pose.position.x = 0.4;
target_pose.position.y = 0.0;
target_pose.position.z = 0.5;
target_pose.orientation.w = 1.0;
move_group->setPoseTarget(target_pose);
move_group->move();
```

### 可用的规划组和位置

- **规划组**: `manipulator`
- **预定义位置**: `home`, `up`

详细API文档请查看 [aubo_i10_moveit_control/README.md](src/aubo_i10_moveit_control/README.md)

## 🔧 常用命令
推荐的2终端启动流程（使用合并launch）
### 编译相关
```bash
# 编译所有包
cd /home/xuhongwei/AUBO_i10
colcon build

# 编译指定包
colcon build --packages-select aubo_i10_moveit_control

# 清理编译缓存
rm -rf build install log

# 加载环境变量
### 笛卡尔轨迹跟随

```cpp
// 生成椭圆弧轨迹
std::vector<geometry_msgs::msg::Pose> waypoints;
for (int i = 0; i < num_points; ++i) {
    double angle = start_angle + i * angle_step;
    geometry_msgs::msg::Pose pose;
    pose.position.x = center_x + a * cos(angle);
    pose.position.y = center_y + b * sin(angle);
    pose.position.z = center_z;
    waypoints.push_back(pose);
}

// 执行笛卡尔路径
moveit_msgs::msg::RobotTrajectory trajectory;
double fraction = move_group->computeCartesianPath(
    waypoints, 0.005, 0.0, trajectory);
if (fraction > 0.95) {
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    plan.trajectory_ = trajectory;
    move_group->execute(plan);
}
```
```

### 调试命令
```bash
# 查看话题列表
ros2 topic list

# 查看关节状态（应该有数据）
ros2 topic echo /joint_states

# 查看MoveGroup状态
ros2 topic echo /move_group/status

# 查看控制器列表
ros2 control list_controllers

# 查看控制器状态（应该显示active）
ros2 control list_hardware_interfaces

# 查看TF树
ros2 run tf2_tools view_frames

# 查看计算图
rqt_graph
```

### 快速启动命令
```bash
# 一键启动仿真（推荐）
ros2 launch aubo_i10_moveit_control aubo_moveit_sim.launch.py aubo_type:=aubo_i10

# 启动控制节点
ros2 launch aubo_i10_moveit_control demo.launch.py

# 或者单独运行某个节点
ros2 run aubo_i10_moveit_control moveit_control_node
ros2 run aubo_i10_moveit_control moveit_test_motionh.py)
└─> 启动虚拟机械臂硬件接口
    └─> 发布 /joint_states
    └─> 启动 joint_trajectory_controller

终端2: MoveIt2 + RViz (aubo_moveit.launch.py)
└─> 启动运动规划服务
    └─> 订阅 /joint_states
    └─> 连接控制器执行轨迹
，默认aubo_i10）
ros2 launch aubo_i10_moveit_control aubo_moveit_sim.launch.py

# 启动基础控制演示
ros2 launch aubo_i10_moveit_control basic_control.launch.py

# 启动轨迹跟随演示
ros2 launch aubo_i10_moveit_control trajectory_following.launch.py
```
ros2 control list_controllers

# 查看控制器状态（应该显示active）
ros2 control list_hardware_interfaces
```

## 📊 启动流程说明

### 完整的3终端启动流程

```
终端1: ROS2 Control (fake_hardware)
└─> 启动虚拟机械臂硬件接口
    └─> 发布 /joint_states
    └─> 启动 joint_trajectory_controller

终端2: MoveIt2 + RViz
└─> 启动运动规划服务
    └─> 订阅 /joint_states
    └─> 连接控制器执行轨迹

终端3: 自定义控制节点
└─> 调用MoveIt2 API
    └─> 发送运动规划请求
    └─> 通过控制器执行轨迹
```

## 🐛 故障排除

### 问题1：编译失败

```bash
# 清理后重新编译
rm -rf build install log
colcon build
```

### 问题2：MoveGroup报错 "Didn't receive robot state"

**原因**：没有启动ROS2 Control节点或fake_hardware配置错误

**解决方法**：
1. 确保先启动了`aubo_control.launch.py`（带`use_fake_hardware:=true`参数）
2. 检查`/joint_states`话题是否有数据：`ros2 topic echo /joint_states`
3. 确保已修复URDF中的fake_hardware配置（已在官方包中启用）

### 问题3：URDF和SRDF名称不匹配错误

**错误信息**：`Semantic description is not specified for the same robot as the URDF`

**说明**：这是警告信息，不影响功能。官方包的URDF和SRDF中robot名称略有差异，但MoveIt2可以正常工作。

### 问题4：运动规划失败

- 确保目标位置在工作空间内
- 尝试使用关节空间规划而非笛卡尔空间
- 增加规划时间：`move_group->setPlanningTime(15.0)`
- 检查是否存在碰撞

### 问题5：fake_hardware不工作

**解决方法**：已在官方包中修复，确保重新编译：
```bash
cd /home/xuhongwei/AUBO_i10
colcon build --packages-select aubo_description
source install/setup.bash
```

## 📝 重要修复说明

### 官方包修复记录

为了支持仿真模式，对官方包进行了以下修复：

**文件**: `aubo_description/urdf/xacro/inc/aubo.ros2_control.xacro`

- 启用了fake_hardware配置（第7-17行）
- 将`fake_components/GenericSystem`改为`mock_components/GenericSystem`
- 添加了条件判断：`<xacro:if>`和`<xacro:unless>`

修复前（被注释）：
```xml
<!-- xacro:if value="${use_fake_hardware}">
  <plugin>fake_components/GenericSystem</plugin>
  ...
</xacro:if -->
```

修复后：
```xml
<xacro:if value="${use_fake_hardware}">
  <plugin>mock_components/GenericSystem</plugin>
  <param name="fake_sensor_commands">false</param>
  <param name="state_following_offset">0.0</param>
</xacro:if>
<xacro:unless value="${use_fake_hardware}">
  <plugin>aubo_driver/AuboHardwareInterface</plugin>
  <param name="robot_ip">${robot_ip}</param>
</xacro:unless>
```

## 📚 文档资源

- **详细使用文档**: [aubo_i10_moveit_control/README.md](src/aubo_i10_moveit_control/README.md)
- **MoveIt2官方文档**: https://moveit.picknik.ai/humble/
- **ROS2官方文档**: https://docs.ros.org/en/humble/
- **AUBO官方**: https://www.aubo-robotics.com/

## 📊 包信息

| 包名 | 版本 | 描述 |
|------|------|------|
| aubo_i10_moveit_control | 1.0.0 | MoveIt2控制节点 |
| aubo_description | - | 机器人模型 |
| aubo_moveit_config | - | MoveIt2配置 |

## 🎓 学习建议

1. **先在RViz中实验**: 启动MoveIt后，在RViz的MotionPlanning插件中手动测试运动
2. **阅读示例代码**: 查看 `moveit_control_node.cpp` 和 `moveit_test_motion.cpp`
3. **理解官方配置**: 查看 `aubo_moveit_config` 中的SRDF和配置文件
4. **创建自己的节点**: 基于示例代码扩展自己的功能
5. **查阅官方文档**: 参考MoveIt2和ROS2的官方文档

## 📝 架构说明

```
┌─────────────────────────────────┐
│   自定义C++控制节点             │
│  (moveit_control_node)          │
│  - MoveIt2 API调用             │
│  - 运动命令处理                 │
└────────────┬────────────────────┘
             │
             ▼
┌─────────────────────────────────┐
│   官方MoveGroup                 │
│  (aubo_moveit_config)           │
│  - 运动规划                     │
│  - 运动学求解                   │
│  - 碰撞检测                     │
└────────────┬────────────────────┘
             │
             ▼
┌─────────────────────────────────┐
│   ROS2 Control                  │
│  - 轨迹执行                     │
│  - 关节控制                     │
└─────────────────────────────────┘
```

## 📄 许可证

本工作空间包含：
- AUBO官方驱动包（遵循官方许可证）
- 自定义MoveIt2控制包（遵循官方许可证）

## 👨‍💻 维护9日

**状态**: ✅ 编译通过，可正常使用

## 🎯 可用演示节点

| 节点名称 | 功能描述 | 启动命令 |
|---------|---------|---------|
| basic_control | 基础控制演示（循环运动） | `ros2 launch aubo_i10_moveit_control basic_control.launch.py` |
| trajectory_following | 椭圆弧轨迹跟随 | `ros2 launch aubo_i10_moveit_control trajectory_following.launch.py` |It2框架开发。

---

**最后更新**: 2026年1月8日

**状态**: ✅ 编译通过，可正常使用
