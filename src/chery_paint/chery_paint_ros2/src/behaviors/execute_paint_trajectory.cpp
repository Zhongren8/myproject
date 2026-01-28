/**
 * @file execute_paint_trajectory.cpp
 * @brief 执行喷漆轨迹的行为实现
 * 
 * 支持两种方式获取轨迹：
 * 1. 从黑板获取轨迹点（优先，通过 GetPaintTrajectory 行为获取）
 * 2. 从CSV文件加载轨迹点（兼容旧方式）
 */

#include "chery_paint_ros2/behaviors.hpp"

ExecutePaintTrajectory::ExecutePaintTrajectory(const std::string &name, const BT::NodeConfig &config)
    : BT::StatefulActionNode(name, config), execution_started_(false)
{
}

BT::PortsList ExecutePaintTrajectory::providedPorts()
{
    return {
        BT::InputPort<std::vector<geometry_msgs::msg::Pose>>("waypoints", "轨迹点数组（从黑板获取，优先）"),
        BT::InputPort<std::string>("csv_file", "", "CSV轨迹文件路径（备选）"),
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

    waypoints_.clear();
    
    // 方式1：尝试从黑板获取轨迹点（优先）
    auto waypoints_input = getInput<std::vector<geometry_msgs::msg::Pose>>("waypoints");
    if (waypoints_input && !waypoints_input.value().empty())
    {
        waypoints_ = waypoints_input.value();
        RCLCPP_INFO(node->get_logger(), "[%s] 从黑板获取轨迹，共 %zu 个点", 
                    name().c_str(), waypoints_.size());
    }
    else
    {
        // 方式2：从CSV文件加载轨迹（兼容旧方式）
        auto csv_file = getInput<std::string>("csv_file");
        if (!csv_file || csv_file.value().empty())
        {
            RCLCPP_ERROR(node->get_logger(), 
                        "[%s] 缺少轨迹数据：未提供 waypoints 或 csv_file", 
                        name().c_str());
            return BT::NodeStatus::FAILURE;
        }
        
        csv_file_ = csv_file.value();
        RCLCPP_INFO(node->get_logger(), "[%s] 从CSV文件加载轨迹: %s", 
                    name().c_str(), csv_file_.c_str());
        
        waypoints_ = moveit_interface->loadTrajectoryFromCSV(csv_file_);
    }
    
    if (waypoints_.empty())
    {
        RCLCPP_ERROR(node->get_logger(), "[%s] 轨迹加载失败或为空", name().c_str());
        return BT::NodeStatus::FAILURE;
    }

    // 添加退出点（z轴+10cm）
    geometry_msgs::msg::Pose exit_pose = waypoints_.back();
    exit_pose.position.z += 0.1;
    waypoints_.push_back(exit_pose);
    RCLCPP_INFO(node->get_logger(), "[%s] 添加退出点，共%zu个轨迹点", 
                name().c_str(), waypoints_.size());

    // 规划轨迹（带速度调制）
    moveit_msgs::msg::RobotTrajectory trajectory;
    bool plan_success = moveit_interface->planCartesianTrajectoryWithVelocityModulation(
        waypoints_,
        0.05, // cartesian_speed: 0.05 m/s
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
