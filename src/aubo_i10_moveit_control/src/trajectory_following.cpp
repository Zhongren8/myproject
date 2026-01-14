/**
 * @file trajectory_following.cpp
 * @brief 笛卡尔空间轨迹跟随节点 - 让机械臂沿椭圆弧运动
 */

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <cmath>
#include <memory>
#include <thread>

using moveit::planning_interface::MoveGroupInterface;

/**
 * @brief 生成椭圆弧形状的PoseArray
 */
geometry_msgs::msg::PoseArray generateEllipseArcTrajectory(
    rclcpp::Node::SharedPtr node,
    const geometry_msgs::msg::Pose &center_pose,
    double major_axis,
    double minor_axis,
    int num_points,
    double start_angle = 0.0,
    double end_angle = 2 * M_PI)
{
    geometry_msgs::msg::PoseArray pose_array;
    pose_array.header.frame_id = "base_link";
    pose_array.header.stamp = node->now();

    // 定义Z轴向下的四元数
    tf2::Quaternion q_down;
    q_down.setRPY(M_PI, 0.0, 0.0);
    geometry_msgs::msg::Quaternion z_down_orientation = tf2::toMsg(q_down);

    // 生成椭圆弧上的离散点
    for (int i = 0; i < num_points; ++i)
    {
        double angle = start_angle + (end_angle - start_angle) * i / (num_points - 1);
        double x = major_axis * cos(angle);
        double y = minor_axis * sin(angle);

        geometry_msgs::msg::Pose pose;
        pose.position.x = center_pose.position.x + x;
        pose.position.y = center_pose.position.y + y;
        pose.position.z = center_pose.position.z;
        pose.orientation = z_down_orientation;

        pose_array.poses.push_back(pose);
    }

    return pose_array;
}

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    // 创建节点
    auto node = std::make_shared<rclcpp::Node>("trajectory_following_node");
    RCLCPP_INFO(node->get_logger(), "[步骤1/5] 椭圆轨迹跟随节点启动...");

    // 创建 MoveGroupInterface (使用配置文件中的默认规划器: TRRT)
    auto move_group = std::make_shared<MoveGroupInterface>(node, "manipulator");

    // 设置速度和加速度
    move_group->setMaxVelocityScalingFactor(0.05);
    move_group->setMaxAccelerationScalingFactor(0.05);

    RCLCPP_INFO(node->get_logger(), "✓ MoveGroup 初始化完成");

    // 创建executor用于非阻塞spin
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spin_thread([&executor]()
                            { executor.spin(); });

    // 步骤2: 读取末端当前位姿作为椭圆中心
    RCLCPP_INFO(node->get_logger(), "[步骤2/5] 读取末端当前位姿作为椭圆中心");
    geometry_msgs::msg::Pose current_pose = move_group->getCurrentPose().pose;
    RCLCPP_INFO(node->get_logger(), "当前末端位置: [%.3f, %.3f, %.3f]",
                current_pose.position.x,
                current_pose.position.y,
                current_pose.position.z);
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 步骤3: 生成以当前位置为中心的椭圆轨迹
    RCLCPP_INFO(node->get_logger(), "[步骤3/5] 生成以当前位置为中心的椭圆轨迹");
    double major_axis = 0.15;
    double minor_axis = 0.10;
    int num_points = 50;
    geometry_msgs::msg::PoseArray ellipse_poses = generateEllipseArcTrajectory(
        node, current_pose, major_axis, minor_axis, num_points);
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 步骤4: 执行笛卡尔轨迹
    RCLCPP_INFO(node->get_logger(), "[步骤4/5] 执行笛卡尔椭圆轨迹");
    std::vector<geometry_msgs::msg::Pose> waypoints(ellipse_poses.poses.begin(), ellipse_poses.poses.end());

    moveit_msgs::msg::RobotTrajectory trajectory;
    double fraction = move_group->computeCartesianPath(waypoints, 0.01, 0.0, trajectory);
    RCLCPP_INFO(node->get_logger(), "路径规划完成度: %.1f%%", fraction * 100.0);

    if (fraction > 0.99)
    {
        MoveGroupInterface::Plan plan;
        plan.trajectory_ = trajectory;
        move_group->execute(plan);
        RCLCPP_INFO(node->get_logger(), "✓ 椭圆轨迹执行完成");
    }
    else
    {
        RCLCPP_ERROR(node->get_logger(), "✗ 笛卡尔轨迹规划不完整");
    }
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 步骤5: 返回初始位置
    RCLCPP_INFO(node->get_logger(), "[步骤5/5] 返回初始位置");
    std::vector<geometry_msgs::msg::Pose> return_waypoints;
    return_waypoints.push_back(current_pose);

    fraction = move_group->computeCartesianPath(return_waypoints, 0.01, 0.0, trajectory);
    if (fraction > 0.99)
    {
        MoveGroupInterface::Plan plan;
        plan.trajectory_ = trajectory;
        move_group->execute(plan);
        RCLCPP_INFO(node->get_logger(), "✓ 返回初始位置完成");
    }

    RCLCPP_INFO(node->get_logger(), "椭圆轨迹跟随完成！");

    // 正确关闭
    executor.cancel();
    if (spin_thread.joinable())
    {
        spin_thread.join();
    }

    rclcpp::shutdown();
    RCLCPP_INFO(node->get_logger(), "✓ 节点已正常退出");
    return 0;
}
