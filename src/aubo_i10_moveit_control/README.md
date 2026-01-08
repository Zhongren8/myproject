# AUBO i10 MoveIt2 机械臂仿真控制包

这是一个基于**MoveIt2**框架的AUBO i10机械臂仿真控制包，完全使用C++实现。本包只包含MoveIt2控制节点的实现，所有的机器人模型描述、运动学配置等都直接使用官方的`aubo_description`和`aubo_moveit_config`包。

## 🎯 核心特性

- ✅ 基于MoveIt2的运动规划框架
- ✅ 支持关节空间运动规划
- ✅ 支持笛卡尔空间运动规划  
- ✅ 支持笛卡尔路径规划
- ✅ 纯C++实现，易于扩展
- ✅ 直接调用MoveIt2 API
- ✅ 包含交互式控制和自动化测试示例

## 📦 软件依赖

本包依赖于以下官方包：

- `aubo_description` - 机器人URDF模型
- `aubo_moveit_config` - MoveIt2配置（SRDF、运动学、规划器配置等）
- `moveit_ros_planning_interface` - MoveIt2核心接口
- `moveit_visual_tools` - 可视化工具

## 📁 包结构

```
aubo_i10_moveit_control/
├── CMakeLists.txt                    # 编译配置
├── package.xml                       # 包信息和依赖声明
├── README.md                         # 本文件
├── launch/
│   └── demo.launch.py               # 启动控制节点
└── src/
    ├── moveit_control_node.cpp       # 交互式控制节点
    └── moveit_test_motion.cpp        # 自动化测试节点
```

## 🚀 使用方法

### 前置条件

确保已安装ROS2 Humble和MoveIt2（v2.5.0+）。

### 3步使用流程

#### 第1步：编译本包

```bash
cd ~/AUBO_i10
colcon build --packages-select aubo_i10_moveit_control
source install/setup.bash
```

#### 第2步：启动官方MoveIt2配置（终端1）

```bash
ros2 launch aubo_moveit_config aubo_moveit.launch.py aubo_type:=aubo_i10
```

这将启动：
- RViz可视化工具
- MoveGroup规划服务
- ROS2 Controllers
- 所有必要的参数服务器

#### 第3步：启动我们的控制节点（终端2）

**方式A - 交互式控制**:
```bash
ros2 run aubo_i10_moveit_control moveit_control_node
```

此节点提供交互式菜单，可以：
- 移动到预定义位置（"home" 或 "up"）
- 直接指定关节角度
- 指定末端执行器目标位姿（位置+姿态）
- 执行笛卡尔路径规划

**方式B - 自动化测试**:
```bash
ros2 run aubo_i10_moveit_control moveit_test_motion
```

此节点自动执行6个测试场景：
1. 移动到"home"位置
2. 移动到"up"位置  
3. 关节空间运动
4. 末端执行器到达目标点
5. 笛卡尔路径规划
6. 完整循环运动

## 💻 编程接口

### 基本使用模板

```cpp
#include <moveit/move_group_interface/move_group_interface.h>

// 创建MoveGroup对象（对应SRDF中的规划组）
auto move_group = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
    node, "manipulator");  // 规划组名：manipulator

// 方式1: 移动到预定义位置
move_group->setNamedTarget("home");
move_group->move();

// 方式2: 设置关节目标
std::vector<double> joint_targets = {0.5, -1.0, 1.5, 0.0, 1.57, 0.0};
move_group->setJointValueTarget(joint_targets);
move_group->move();

// 方式3: 设置末端执行器目标位姿
geometry_msgs::msg::Pose target_pose;
target_pose.position.x = 0.4;
target_pose.position.y = 0.0;
target_pose.position.z = 0.5;
target_pose.orientation.w = 1.0;
move_group->setPoseTarget(target_pose);
move_group->move();

// 方式4: 获取规划但不执行
auto plan = move_group->plan();
if (plan.error_code_.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
    move_group->execute(plan.trajectory_);
}
```

### 关键参数说明

| 参数 | 说明 | 默认值 |
|------|------|--------|
| `manipulator` | 规划组名（来自SRDF） | - |
| `"home"` | 预定义位置1 | - |
| `"up"` | 预定义位置2 | - |
| `planning_time` | 规划超时时间(秒) | 5.0 |

### 可用的预定义位置（命名姿态）

这些位置定义在官方的`aubo_robot.srdf`中：

```
- "home": 所有关节为0 (复位位置)
- "up": 预定义的上升位置
```

## 📊 工作原理

```
┌─────────────────────────────────────────┐
│  我们的C++节点 (moveit_control_node)   │
│  - 调用MoveIt2 API                     │
│  - 执行运动规划                        │
│  - 发送轨迹命令                        │
└────────────────┬──────────────────────┘
                 │
                 ▼
┌─────────────────────────────────────────┐
│     官方MoveGroup (aubo_moveit_config)  │
│     - 加载URDF、SRDF                   │
│     - 运动学求解                       │
│     - 碰撞检测                         │
│     - 规划器（OMPL）                   │
└────────────────┬──────────────────────┘
                 │
                 ▼
┌─────────────────────────────────────────┐
│     ROS2 Control & Controllers          │
│     - 执行轨迹                         │
│     - 发送关节命令                     │
└─────────────────────────────────────────┘
```

## 🐛 故障排除

### 问题1: MoveGroup找不到规划组

**错误信息**: `Could not find planning group 'manipulator'`

**解决方法**:
```bash
# 检查SRDF中的规划组名称
grep 'group name' ~/AUBO_i10/src/aubo_ros2_driver/aubo_moveit_config/config/aubo_robot.srdf

# 确保使用正确的规划组名称（默认是 "manipulator"）
```

### 问题2: 连接超时

**错误信息**: `Waiting for MoveGroup to come online`

**原因**: MoveGroup还没有启动

**解决方法**: 确保已运行第2步的官方MoveIt启动命令

### 问题3: 运动学求解失败

**原因**: 目标位置可能超出工作空间或初始配置不合理

**解决方法**: 
- 使用关节空间规划而不是笛卡尔空间
- 调整目标位置使其在工作空间内
- 尝试不同的初始位置

### 问题4: 规划失败

**原因**: 起点或终点可能存在碰撞，或规划时间不足

**解决方法**:
- 增加规划时间：`move_group->setPlanningTime(15.0)`
- 使用关节空间而不是笛卡尔空间
- 检查是否存在碰撞
- 尝试调整目标位置

### 问题5: 编译warning

**警告**: `variable 'link_names' set but not used`

**说明**: 这是示例代码中的无害警告，不影响功能

## 📚 常用命令

```bash
# 查看话题列表
ros2 topic list

# 查看MoveGroup状态
ros2 topic echo /move_group/status

# 查看关节状态
ros2 topic echo /joint_states

# 查看可用的规划组
ros2 param get /move_group planning_groups

# 查看控制器列表
ros2 control list_controllers

# 查看RViz信息
ros2 param list | grep rviz
```

## 🎓 学习建议

1. **了解官方配置**: 先查看`aubo_moveit_config`中的SRDF和配置文件
2. **在RViz中调试**: 启动MoveIt后，在RViz的MotionPlanning插件中手动测试运动
3. **阅读示例代码**: 理解`moveit_control_node.cpp`和`moveit_test_motion.cpp`中的API用法
4. **创建自己的节点**: 基于示例创建特定任务的控制节点
5. **参考官方文档**: 
   - [MoveIt2官方文档](https://moveit.picknik.ai/humble/index.html)
   - [ROS2官方文档](https://docs.ros.org/en/humble/)

## 📖 文件说明

### src/moveit_control_node.cpp

交互式控制节点，提供以下功能：
- 移动到预定义位置
- 设置关节角度后运动
- 设置末端执行器目标位姿
- 执行笛卡尔路径规划

### src/moveit_test_motion.cpp

自动化测试节点，连续执行6个测试场景来验证MoveIt2的各项功能。

## 📝 扩展开发

### 创建自己的控制节点

以`moveit_control_node.cpp`为模板：

```cpp
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>

class MyControlNode : public rclcpp::Node {
public:
    MyControlNode() : Node("my_control_node") {
        move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
            this, "manipulator");
    }
    
    void executeMotion() {
        // 你的控制逻辑
        move_group_->setNamedTarget("home");
        move_group_->move();
    }

private:
    std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
};
```

### 添加新的运动函数

在`package.xml`中添加依赖后，在CMakeLists.txt中编译新节点：

```cmake
add_executable(my_node src/my_node.cpp)
ament_target_dependencies(my_node rclcpp moveit_ros_planning_interface)
install(TARGETS my_node DESTINATION lib/${PROJECT_NAME})
```

## 🔗 相关资源

- **官方AUBO驱动包**: `~/AUBO_i10/src/aubo_ros2_driver/`
- **MoveIt2官方文档**: https://moveit.picknik.ai/humble/index.html
- **ROS2官方文档**: https://docs.ros.org/en/humble/
- **OMPL规划库**: https://ompl.kavrakilab.org/

## 📄 许可证

本包遵循AUBO官方驱动包的许可证。

## 👨‍💻 开发者

基于AUBO ROS2驱动框架和MoveIt2框架开发。
