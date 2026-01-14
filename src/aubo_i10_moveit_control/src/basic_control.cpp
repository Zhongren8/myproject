#include <memory>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

using moveit::planning_interface::MoveGroupInterface;

// 沿末端坐标系Z轴移动
geometry_msgs::msg::Pose moveAlongToolZ(const geometry_msgs::msg::Pose &current_pose, double distance)
{
    tf2::Quaternion q(
        current_pose.orientation.x,
        current_pose.orientation.y,
        current_pose.orientation.z,
        current_pose.orientation.w);

    tf2::Matrix3x3 rotation_matrix(q);
    tf2::Vector3 tool_z_axis = rotation_matrix.getColumn(2);

    geometry_msgs::msg::Pose target_pose = current_pose;
    target_pose.position.x += tool_z_axis.x() * distance;
    target_pose.position.y += tool_z_axis.y() * distance;
    target_pose.position.z += tool_z_axis.z() * distance;

    return target_pose;
}

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<rclcpp::Node>("moveit_control_node");
    RCLCPP_INFO(node->get_logger(), "MoveIt2 控制节点启动...");

    // 创建 MoveGroupInterface (使用配置文件中的默认规划器: TRRT)
    auto move_group = std::make_shared<MoveGroupInterface>(node, "manipulator");

    // 设置速度和加速度
    move_group->setMaxVelocityScalingFactor(0.05);
    move_group->setMaxAccelerationScalingFactor(0.05);

    RCLCPP_INFO(node->get_logger(), "✓ MoveGroup 初始化完成");
    RCLCPP_INFO(node->get_logger(), "  规划器: %s", move_group->getPlannerId().c_str());
    RCLCPP_INFO(node->get_logger(), "  末端: %s", move_group->getEndEffectorLink().c_str());

    // 启动后台spin线程
    std::thread spin_thread([&]()
                            { rclcpp::spin(node); });

    // 步骤1: 关节空间移动
    RCLCPP_INFO(node->get_logger(), "[步骤1/4] 关节空间移动");
    std::vector<double> joint_positions = move_group->getCurrentJointValues();
    if (joint_positions.size() >= 6)
    {
        joint_positions[0] += 0.5;
        joint_positions[1] -= 0.3;
        joint_positions[2] += 0.4;
    }

    move_group->setJointValueTarget(joint_positions);
    MoveGroupInterface::Plan plan;
    bool success = (move_group->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
    if (success)
    {
        move_group->execute(plan);
        RCLCPP_INFO(node->get_logger(), "✓ 关节移动完成");
    }
    else
    {
        RCLCPP_ERROR(node->get_logger(), "✗ 规划失败");
    }
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 步骤2: 笛卡尔空间移动
    RCLCPP_INFO(node->get_logger(), "[步骤2/4] 笛卡尔空间移动");
    geometry_msgs::msg::Pose current_pose = move_group->getCurrentPose().pose;
    std::vector<geometry_msgs::msg::Pose> waypoints1;
    geometry_msgs::msg::Pose target_pose = current_pose;
    target_pose.position.x += 0.1;
    waypoints1.push_back(target_pose);
    target_pose.position.y += 0.1;
    waypoints1.push_back(target_pose);

    moveit_msgs::msg::RobotTrajectory trajectory;
    double fraction = move_group->computeCartesianPath(waypoints1, 0.01, 0.0, trajectory);
    if (fraction > 0.99)
    {
        MoveGroupInterface::Plan cart_plan;
        cart_plan.trajectory_ = trajectory;
        move_group->execute(cart_plan);
        RCLCPP_INFO(node->get_logger(), "✓ 笛卡尔移动完成");
    }
    else
    {
        RCLCPP_WARN(node->get_logger(), "✗ 路径规划不完整 (%.1f%%)", fraction * 100.0);
    }
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 步骤3: 末端进刀
    RCLCPP_INFO(node->get_logger(), "[步骤3/4] 末端进刀（沿末端坐标系Z轴）");
    current_pose = move_group->getCurrentPose().pose;
    std::vector<geometry_msgs::msg::Pose> waypoints2;
    target_pose = moveAlongToolZ(current_pose, -0.10);
    waypoints2.push_back(target_pose);

    fraction = move_group->computeCartesianPath(waypoints2, 0.01, 0.0, trajectory);
    if (fraction > 0.99)
    {
        MoveGroupInterface::Plan cart_plan;
        cart_plan.trajectory_ = trajectory;
        move_group->execute(cart_plan);
        RCLCPP_INFO(node->get_logger(), "✓ 进刀完成");
    }
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 步骤4: 末端退刀
    RCLCPP_INFO(node->get_logger(), "[步骤4/4] 末端退刀（沿末端坐标系Z轴）");
    current_pose = move_group->getCurrentPose().pose;
    std::vector<geometry_msgs::msg::Pose> waypoints3;
    target_pose = moveAlongToolZ(current_pose, 0.10);
    waypoints3.push_back(target_pose);

    fraction = move_group->computeCartesianPath(waypoints3, 0.01, 0.0, trajectory);
    if (fraction > 0.99)
    {
        MoveGroupInterface::Plan cart_plan;
        cart_plan.trajectory_ = trajectory;
        move_group->execute(cart_plan);
        RCLCPP_INFO(node->get_logger(), "✓ 退刀完成");
    }
    std::this_thread::sleep_for(std::chrono::seconds(1));

    RCLCPP_INFO(node->get_logger(), "所有移动步骤完成！");

    rclcpp::shutdown();
    if (spin_thread.joinable())
    {
        spin_thread.join();
    }
    return 0;
}
