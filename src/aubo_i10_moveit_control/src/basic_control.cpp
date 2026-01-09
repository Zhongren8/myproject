#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit_visual_tools/moveit_visual_tools.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// 全局变量
std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group;
std::shared_ptr<moveit_visual_tools::MoveItVisualTools> visual_tools;
std::shared_ptr<rclcpp::Node> node;

// 可视化规划结果
void visualizePlan(const moveit::planning_interface::MoveGroupInterface::Plan &plan)
{
    if (visual_tools)
    {
        visual_tools->deleteAllMarkers();
        visual_tools->publishTrajectoryLine(
            plan.trajectory_,
            move_group->getRobotModel()->getJointModelGroup(move_group->getName()));
        visual_tools->trigger();
    }
}

// 沿末端坐标系Z轴移动
geometry_msgs::msg::Pose moveAlongToolZ(const geometry_msgs::msg::Pose &current_pose, double distance)
{
    // 将四元数转换为旋转矩阵
    tf2::Quaternion q(
        current_pose.orientation.x,
        current_pose.orientation.y,
        current_pose.orientation.z,
        current_pose.orientation.w);

    tf2::Matrix3x3 rotation_matrix(q);

    // 获取末端坐标系的Z轴方向（旋转矩阵的第三列）
    tf2::Vector3 tool_z_axis = rotation_matrix.getColumn(2);

    // 沿末端Z轴移动
    geometry_msgs::msg::Pose target_pose = current_pose;
    target_pose.position.x += tool_z_axis.x() * distance;
    target_pose.position.y += tool_z_axis.y() * distance;
    target_pose.position.z += tool_z_axis.z() * distance;

    return target_pose;
}

// 移动到命名位置
bool moveToNamedTarget(const std::string &target_name)
{
    RCLCPP_INFO(node->get_logger(), "→ 移动到命名位置: %s", target_name.c_str());
    move_group->setNamedTarget(target_name);

    moveit::planning_interface::MoveGroupInterface::Plan plan;
    bool success = (move_group->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);

    if (success)
    {
        visualizePlan(plan);
        move_group->execute(plan);
        RCLCPP_INFO(node->get_logger(), "✓ 移动完成");
        return true;
    }

    RCLCPP_ERROR(node->get_logger(), "✗ 规划失败");
    return false;
}

// 移动到指定关节位置
bool moveToJointPositions(const std::vector<double> &joint_positions)
{
    RCLCPP_INFO(node->get_logger(), "→ 移动到指定关节位置");
    move_group->setJointValueTarget(joint_positions);

    moveit::planning_interface::MoveGroupInterface::Plan plan;
    bool success = (move_group->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);

    if (success)
    {
        visualizePlan(plan);
        move_group->execute(plan);
        RCLCPP_INFO(node->get_logger(), "✓ 移动完成");
        return true;
    }

    RCLCPP_ERROR(node->get_logger(), "✗ 规划失败");
    return false;
}

// 执行笛卡尔路径
bool executeCartesianPath(const std::vector<geometry_msgs::msg::Pose> &waypoints)
{
    RCLCPP_INFO(node->get_logger(), "→ 规划笛卡尔路径 (%zu 个路径点)", waypoints.size());

    moveit_msgs::msg::RobotTrajectory trajectory;
    double fraction = move_group->computeCartesianPath(waypoints, 0.01, 0.0, trajectory);

    RCLCPP_INFO(node->get_logger(), "→ 路径规划完成度: %.1f%%", fraction * 100.0);

    if (fraction > 0.99)
    {
        moveit::planning_interface::MoveGroupInterface::Plan plan;
        plan.trajectory_ = trajectory;
        move_group->execute(plan);
        RCLCPP_INFO(node->get_logger(), "✓ 路径执行完成");
        return true;
    }

    RCLCPP_WARN(node->get_logger(), "✗ 路径规划不完整，取消执行");
    return false;
}

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    // 创建节点
    node = std::make_shared<rclcpp::Node>("moveit_control_node");
    RCLCPP_INFO(node->get_logger(), "MoveIt2 控制节点启动...");

    // 等待MoveGroup服务就绪
    std::this_thread::sleep_for(std::chrono::seconds(2));

    // 初始化MoveGroup接口
    move_group = std::make_shared<moveit::planning_interface::MoveGroupInterface>(node, "manipulator");
    move_group->setPlanningTime(10.0);
    move_group->setMaxVelocityScalingFactor(0.3);
    move_group->setMaxAccelerationScalingFactor(0.3);

    // 初始化可视化工具
    visual_tools = std::make_shared<moveit_visual_tools::MoveItVisualTools>(
        node, "base_link", "moveit_visual_markers", move_group->getRobotModel());
    visual_tools->deleteAllMarkers();
    visual_tools->loadRemoteControl();

    RCLCPP_INFO(node->get_logger(), "======== 机器人信息 ========");
    RCLCPP_INFO(node->get_logger(), "规划组: %s", move_group->getName().c_str());
    RCLCPP_INFO(node->get_logger(), "参考坐标系: %s", move_group->getPlanningFrame().c_str());
    RCLCPP_INFO(node->get_logger(), "末端执行器: %s", move_group->getEndEffectorLink().c_str());
    RCLCPP_INFO(node->get_logger(), "============================\n");

    // 启动后台spin线程
    std::thread spin_thread([&]()
                            { rclcpp::spin(node); });

    // 等待一下确保一切就绪
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 流水式循环执行
    int cycle_count = 0;
    while (rclcpp::ok())
    {
        cycle_count++;
        RCLCPP_INFO(node->get_logger(), "\n======== 第 %d 次循环 ========", cycle_count);

        // 步骤1: 回到初始位姿
        RCLCPP_INFO(node->get_logger(), "[步骤1/5] 回到初始位姿 (home)");
        if (!moveToNamedTarget("home"))
        {
            RCLCPP_ERROR(node->get_logger(), "回到初始位姿失败");
            continue;
        }
        std::this_thread::sleep_for(std::chrono::seconds(1));

        // 步骤2: 关节空间移动
        RCLCPP_INFO(node->get_logger(), "[步骤2/5] 关节空间移动");
        std::vector<double> joint_positions = move_group->getCurrentJointValues();
        if (joint_positions.size() >= 6)
        {
            joint_positions[0] += 0.5;
            joint_positions[1] -= 0.3;
            joint_positions[2] += 0.4;
        }
        if (!moveToJointPositions(joint_positions))
        {
            RCLCPP_ERROR(node->get_logger(), "关节空间移动失败");
            continue;
        }
        std::this_thread::sleep_for(std::chrono::seconds(1));

        // 步骤3: 笛卡尔空间移动
        RCLCPP_INFO(node->get_logger(), "[步骤3/5] 笛卡尔空间移动");
        geometry_msgs::msg::Pose current_pose = move_group->getCurrentPose().pose;
        std::vector<geometry_msgs::msg::Pose> waypoints1;
        geometry_msgs::msg::Pose target_pose = current_pose;
        target_pose.position.x += 0.1;
        waypoints1.push_back(target_pose);
        target_pose.position.y += 0.1;
        waypoints1.push_back(target_pose);
        if (!executeCartesianPath(waypoints1))
        {
            RCLCPP_ERROR(node->get_logger(), "笛卡尔空间移动失败");
            continue;
        }
        std::this_thread::sleep_for(std::chrono::seconds(1));

        // 步骤4: 末端进刀（沿末端坐标系Z轴向前 -10cm）
        RCLCPP_INFO(node->get_logger(), "[步骤4/5] 末端进刀（沿末端坐标系Z轴）");
        current_pose = move_group->getCurrentPose().pose;
        std::vector<geometry_msgs::msg::Pose> waypoints2;
        target_pose = moveAlongToolZ(current_pose, -0.10); // 沿末端Z轴负方向移动10cm
        waypoints2.push_back(target_pose);
        if (!executeCartesianPath(waypoints2))
        {
            RCLCPP_ERROR(node->get_logger(), "末端进刀失败");
            continue;
        }
        std::this_thread::sleep_for(std::chrono::seconds(1));

        // 步骤5: 末端退刀（沿末端坐标系Z轴向后 +10cm）
        RCLCPP_INFO(node->get_logger(), "[步骤5/5] 末端退刀（沿末端坐标系Z轴）");
        current_pose = move_group->getCurrentPose().pose;
        std::vector<geometry_msgs::msg::Pose> waypoints3;
        target_pose = moveAlongToolZ(current_pose, 0.10); // 沿末端Z轴正方向移动10cm
        waypoints3.push_back(target_pose);
        if (!executeCartesianPath(waypoints3))
        {
            RCLCPP_ERROR(node->get_logger(), "末端退刀失败");
            continue;
        }
        std::this_thread::sleep_for(std::chrono::seconds(1));

        RCLCPP_INFO(node->get_logger(), "======== 第 %d 次循环完成 ========\n", cycle_count);
        std::this_thread::sleep_for(std::chrono::seconds(2));
    }

    rclcpp::shutdown();
    spin_thread.join();
    return 0;
}
