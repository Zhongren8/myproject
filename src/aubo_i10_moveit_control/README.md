# AUBO i10 MoveIt2 机械臂仿真控制包

基于 **MoveIt2** 框架的 AUBO i10 机械臂仿真控制包，纯 C++ 实现。

## 📦 功能特性

- ✅ 基于 MoveIt2 的运动规划
- ✅ 关节空间运动规划
- ✅ 笛卡尔空间路径规划
- ✅ 简单的流水式循环执行
- ✅ RViz 可视化支持

## 📁 包结构

```
aubo_i10_moveit_control/
├── CMakeLists.txt
├── package.xml
├── README.md
├── launch/
│   └── aubo_moveit_sim.launch.py    # 完整仿真环境启动
└── src/
    └── moveit_control_node.cpp       # 控制节点（流水式循环执行）
```

## 🚀 使用方法

### 1. 编译功能包

```bash
cd ~/AUBO_i10
colcon build --packages-select aubo_i10_moveit_control
source install/setup.bash
```

### 2. 启动 MoveIt2 仿真环境（终端1）

```bash
ros2 launch aubo_i10_moveit_control aubo_moveit_sim.launch.py aubo_type:=aubo_i10
```

这将启动：
- RViz 可视化
- MoveGroup 规划服务
- ROS2 Controllers
- Robot State Publisher

### 3. 启动控制节点（终端2）

```bash
ros2 launch aubo_i10_moveit_control moveit_control.launch.py
```

控制节点将自动循环执行以下5个步骤：
1. 回到初始位姿 (home)
2. 关节空间移动
3. 笛卡尔空间移动
4. 末端进刀（沿Z轴向下）
5. 末端退刀（沿Z轴向上）

## 📝 节点说明

**moveit_control_node** - 简单的流水式控制节点
- 使用 while 循环自动执行任务
- 无复杂的定时器和类结构
- 包含可视化和日志输出
- 按 Ctrl+C 退出

## 🔧 依赖关系

- `aubo_description` - 机器人 URDF 模型
- `aubo_moveit_config` - MoveIt2 配置
- `moveit_ros_planning_interface` - MoveIt2 核心接口
- `moveit_visual_tools` - 可视化工具

## 💡 代码说明

控制节点采用简洁的流水式设计：
- 全局变量存储 MoveGroup 和可视化工具
- 独立函数实现各类运动功能
- main 函数中直接使用 while 循环执行
- 无继承、无定时器、无复杂结构

适合学习和快速原型开发。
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
