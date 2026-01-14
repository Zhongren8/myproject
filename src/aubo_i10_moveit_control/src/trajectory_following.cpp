/**
 * @file trajectory_following.cpp
 * @brief 笛卡尔空间轨迹跟随节点 - 让机械臂沿椭圆弧运动
 */

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <cmath>
#include <memory>
#include <thread>
#include <atomic>
#include <mutex>

using moveit::planning_interface::MoveGroupInterface;

// 全局变量
std::shared_ptr<rclcpp::Node> node;
std::shared_ptr<MoveGroupInterface> move_group;
rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_publisher;
rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr current_pose_publisher;
std::shared_ptr<tf2_ros::Buffer> tf_buffer;
std::shared_ptr<tf2_ros::TransformListener> tf_listener;

// 线程控制变量
std::atomic<bool> keep_publishing{true};
std::atomic<int> publish_count{0};
std::mutex tf_mutex;
nav_msgs::msg::Path ee_trajectory_path;
std::mutex path_mutex;

/**
 * @brief 生成椭圆弧形状的PoseArray
 */
geometry_msgs::msg::PoseArray generateEllipseArcTrajectory(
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

/**
 * @brief 后台线程：持续发布计划路径和实时路径
 */
void trajectorybPublishingThread()
{
    rclcpp::Rate rate(10);
    while (keep_publishing && rclcpp::ok())
    {
        publish_count++;
        rate.sleep();
    }
}

/**
 * @brief 后台线程：定时采集末端当前位姿并发布
 */
void currentPosePublishingThread()
{
    rclcpp::Rate rate(20);
    while (keep_publishing && rclcpp::ok())
    {
        try
        {
            std::lock_guard<std::mutex> lock(tf_mutex);
            geometry_msgs::msg::TransformStamped transformStamped =
                tf_buffer->lookupTransform("base_link", "Link6", tf2::TimePointZero, tf2::durationFromSec(0.1));

            geometry_msgs::msg::PoseStamped current_pose_stamped;
            current_pose_stamped.header = transformStamped.header;
            current_pose_stamped.pose.position.x = transformStamped.transform.translation.x;
            current_pose_stamped.pose.position.y = transformStamped.transform.translation.y;
            current_pose_stamped.pose.position.z = transformStamped.transform.translation.z;
            current_pose_stamped.pose.orientation = transformStamped.transform.rotation;

            nav_msgs::msg::Path current_path;
            current_path.header.frame_id = "base_link";
            current_path.header.stamp = node->now();
            current_path.poses.push_back(current_pose_stamped);
            current_pose_publisher->publish(current_path);

            // 累积到轨迹
            {
                std::lock_guard<std::mutex> path_lock(path_mutex);
                ee_trajectory_path.poses.push_back(current_pose_stamped);
                ee_trajectory_path.header.stamp = node->now();
            }
        }
        catch (const tf2::TransformException &ex)
        {
            // 忽略TF错误
        }

        rate.sleep();
    }
}

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    // 创建节点
    node = std::make_shared<rclcpp::Node>("trajectory_following_node");
    RCLCPP_INFO(node->get_logger(), "[步骤1/5] 椭圆轨迹跟随节点启动...");

    // 创建 MoveGroupInterface (使用配置文件中的默认规划器: TRRT)
    auto move_group = std::make_shared<MoveGroupInterface>(node, "manipulator");

    // 设置速度和加速度
    move_group->setMaxVelocityScalingFactor(0.05);
    move_group->setMaxAccelerationScalingFactor(0.05);

    RCLCPP_INFO(node->get_logger(), "✓ MoveGroup 初始化完成");

    // 创建发布者
    path_publisher = node->create_publisher<nav_msgs::msg::Path>("planned_trajectory", 10);
    current_pose_publisher = node->create_publisher<nav_msgs::msg::Path>("current_pose_path", 10);

    // 初始化TF监听器
    tf_buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer);

    // 初始化末端累积轨迹
    ee_trajectory_path.header.frame_id = "base_link";

    // 创建executor用于非阻塞spin
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spin_thread([&executor]()
                            { executor.spin(); });

    // 启动轨迹发布线程
    std::thread trajectory_publish_thread(trajectorybPublishingThread);
    std::thread current_pose_thread(currentPosePublishingThread);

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
        current_pose, major_axis, minor_axis, num_points);

    nav_msgs::msg::Path trajectory_path;
    trajectory_path.header.frame_id = "base_link";
    trajectory_path.header.stamp = node->now();
    for (const auto &pose : ellipse_poses.poses)
    {
        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header = trajectory_path.header;
        pose_stamped.pose = pose;
        trajectory_path.poses.push_back(pose_stamped);
    }
    path_publisher->publish(trajectory_path);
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

    // 正确关闭所有线程
    keep_publishing = false;

    if (trajectory_publish_thread.joinable())
    {
        trajectory_publish_thread.join();
    }
    if (current_pose_thread.joinable())
    {
        current_pose_thread.join();
    }

    executor.cancel();
    if (spin_thread.joinable())
    {
        spin_thread.join();
    }

    rclcpp::shutdown();
    RCLCPP_INFO(node->get_logger(), "✓ 节点已正常退出");
    return 0;
}
