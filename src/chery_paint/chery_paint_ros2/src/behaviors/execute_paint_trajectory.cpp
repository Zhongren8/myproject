/**
 * @file execute_paint_trajectory.cpp
 * @brief 执行喷漆轨迹的行为实现
 * 
 * 从黑板获取轨迹点（通过 GetPaintTrajectory 行为获取），
 * 规划笛卡尔路径并执行，支持速度调制（转弯减速）。
 * 
 * 注意：轨迹点是针对 gripper_top 坐标系的，但 MoveIt 使用 wrist3_Link，
 * 因此需要通过 TF 转换将目标点转换到 wrist3_Link 坐标系。
 */

#include "chery_paint_ros2/behaviors.hpp"
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

ExecutePaintTrajectory::ExecutePaintTrajectory(const std::string &name, const BT::NodeConfig &config)
    : BT::StatefulActionNode(name, config), execution_started_(false)
{
}

BT::PortsList ExecutePaintTrajectory::providedPorts()
{
    return {
        BT::InputPort<std::vector<geometry_msgs::msg::Pose>>("waypoints", "轨迹点数组（从黑板获取）"),
        BT::InputPort<double>("cartesian_speed", 0.05, "笛卡尔速度 (m/s)"),
    };
}

BT::NodeStatus ExecutePaintTrajectory::onStart()
{
    // 从黑板获取接口
    auto moveit_interface = config().blackboard->get<MoveItInterface::Ptr>("moveit_interface");
    auto node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");

    if (!moveit_interface || !node)
    {
        throw BT::RuntimeError("ExecutePaintTrajectory: 黑板中缺少 moveit_interface 或 node");
    }

    // 从黑板获取配置的末端执行器坐标系
    std::string end_effector_frame = config().blackboard->get<std::string>("end_effector_frame");
    RCLCPP_INFO(node->get_logger(), "[%s] 使用末端执行器坐标系: %s", name().c_str(), end_effector_frame.c_str());

    // 从黑板获取轨迹点（针对 end_effector_frame 坐标系）
    auto waypoints_input = getInput<std::vector<geometry_msgs::msg::Pose>>("waypoints");
    if (!waypoints_input || waypoints_input.value().empty())
    {
        RCLCPP_ERROR(node->get_logger(), "[%s] 缺少轨迹数据：waypoints 为空", name().c_str());
        return BT::NodeStatus::FAILURE;
    }
    
    auto target_waypoints = waypoints_input.value();
    RCLCPP_INFO(node->get_logger(), "[%s] 获取轨迹，共 %zu 个点（%s 坐标系）", 
                name().c_str(), target_waypoints.size(), end_effector_frame.c_str());

    // 获取从 end_effector_frame 到 wrist3_Link 的静态变换
    tf2_ros::Buffer tf_buffer(node->get_clock());
    tf2_ros::TransformListener tf_listener(tf_buffer);
    
    geometry_msgs::msg::TransformStamped target_to_wrist;
    try {
        // 等待 TF 变换可用
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        target_to_wrist = tf_buffer.lookupTransform(
            "wrist3_Link", end_effector_frame, 
            tf2::TimePointZero, 
            tf2::durationFromSec(1.0));
        
        RCLCPP_INFO(node->get_logger(), "[%s] 获取到 %s -> wrist3_Link 变换: [%.3f, %.3f, %.3f]",
                   name().c_str(),
                   end_effector_frame.c_str(),
                   target_to_wrist.transform.translation.x,
                   target_to_wrist.transform.translation.y,
                   target_to_wrist.transform.translation.z);
    }
    catch (const tf2::TransformException& ex) {
        RCLCPP_ERROR(node->get_logger(), "[%s] 无法获取 TF 变换: %s", name().c_str(), ex.what());
        return BT::NodeStatus::FAILURE;
    }

    // 将轨迹点从 end_effector_frame 坐标系转换到 wrist3_Link 坐标系
    waypoints_.clear();
    waypoints_.reserve(target_waypoints.size());
    
    for (const auto& target_pose : target_waypoints) {
        geometry_msgs::msg::PoseStamped target_pose_stamped;
        target_pose_stamped.header.frame_id = end_effector_frame;
        target_pose_stamped.pose = target_pose;
        
        geometry_msgs::msg::PoseStamped wrist_pose_stamped;
        tf2::doTransform(target_pose_stamped, wrist_pose_stamped, target_to_wrist);
        
        waypoints_.push_back(wrist_pose_stamped.pose);
    }
    
    RCLCPP_INFO(node->get_logger(), "[%s] 已将轨迹从 %s 转换到 wrist3_Link 坐标系", name().c_str(), end_effector_frame.c_str());

    // 获取速度参数
    double cartesian_speed = getInput<double>("cartesian_speed").value_or(0.05);
    RCLCPP_INFO(node->get_logger(), "[%s] 笛卡尔速度: %.3f m/s", 
                name().c_str(), cartesian_speed);

    // 添加退出点（z轴+10cm）
    geometry_msgs::msg::Pose exit_pose = waypoints_.back();
    exit_pose.position.z += 0.1;
    waypoints_.push_back(exit_pose);
    RCLCPP_INFO(node->get_logger(), "[%s] 添加退出点，共 %zu 个轨迹点", 
                name().c_str(), waypoints_.size());

    // 确保 MoveIt 使用当前状态作为起始状态（避免奇怪的规划）
    RCLCPP_INFO(node->get_logger(), "[%s] 刷新机械臂当前状态...", name().c_str());
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    moveit_interface->getMoveGroup()->setStartStateToCurrentState();
    RCLCPP_INFO(node->get_logger(), "[%s] ✓ 已将开始状态设置为当前状态", name().c_str());

    // 规划轨迹（带速度调制）
    moveit_msgs::msg::RobotTrajectory trajectory;
    bool plan_success = moveit_interface->planCartesianTrajectoryWithVelocityModulation(
        waypoints_,
        cartesian_speed,
        trajectory,
        40); // smooth_window

    if (!plan_success)
    {
        RCLCPP_ERROR(node->get_logger(), "[%s] 轨迹规划失败", name().c_str());
        return BT::NodeStatus::FAILURE;
    }

    RCLCPP_INFO(node->get_logger(), "[%s] 轨迹规划成功，开始执行...", name().c_str());

    // 启动异步执行
    execution_started_ = true;
    execution_future_ = std::async(std::launch::async,
                                   [moveit_interface, trajectory]()
                                   {
                                       return moveit_interface->executeTrajectory(trajectory);
                                   });

    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus ExecutePaintTrajectory::onRunning()
{
    if (!execution_started_)
    {
        return BT::NodeStatus::FAILURE;
    }

    // 检查执行状态
    if (execution_future_.wait_for(std::chrono::milliseconds(10)) == std::future_status::ready)
    {
        bool success = execution_future_.get();
        execution_started_ = false;
        waypoints_.clear();

        auto node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
        if (success)
        {
            RCLCPP_INFO(node->get_logger(), "✓ [%s] 喷漆轨迹执行成功", name().c_str());
            return BT::NodeStatus::SUCCESS;
        }
        else
        {
            RCLCPP_ERROR(node->get_logger(), "✗ [%s] 喷漆轨迹执行失败", name().c_str());
            return BT::NodeStatus::FAILURE;
        }
    }

    return BT::NodeStatus::RUNNING;
}

void ExecutePaintTrajectory::onHalted()
{
    auto node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    RCLCPP_WARN(node->get_logger(), "[%s] 行为被中止", name().c_str());

    // 停止机械臂
    auto moveit_interface = config().blackboard->get<MoveItInterface::Ptr>("moveit_interface");
    if (moveit_interface)
    {
        moveit_interface->getMoveGroup()->stop();
    }

    execution_started_ = false;
    waypoints_.clear();
}
