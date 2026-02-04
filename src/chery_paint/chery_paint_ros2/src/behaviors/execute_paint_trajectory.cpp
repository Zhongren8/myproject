/**
 * @file execute_paint_trajectory.cpp
 * @brief 执行喷漆轨迹的行为实现
 * 
 * 从黑板获取轨迹点（通过 CalculatePaintTrajectory 行为计算得到），
 * 规划笛卡尔路径并执行，支持速度调制（转弯减速）。
 * 
 * 坐标系说明：
 * - 输入的轨迹点是在 base_link 坐标系下的位姿，表示末端执行器的目标位姿
 * - 使用 MoveIt2 的 setEndEffectorLink() 设置末端执行器坐标系
 * - MoveIt2 会自动处理末端执行器与关节之间的运动学
 */

#include "chery_paint_ros2/behaviors.hpp"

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

    // 从黑板获取轨迹点（在 base_link 坐标系下，表示 end_effector_frame 的目标位姿）
    auto waypoints_input = getInput<std::vector<geometry_msgs::msg::Pose>>("waypoints");
    if (!waypoints_input || waypoints_input.value().empty())
    {
        RCLCPP_ERROR(node->get_logger(), "[%s] 缺少轨迹数据：waypoints 为空", name().c_str());
        return BT::NodeStatus::FAILURE;
    }
    
    waypoints_ = waypoints_input.value();
    RCLCPP_INFO(node->get_logger(), "[%s] 获取轨迹，共 %zu 个点（%s 坐标系）", 
                name().c_str(), waypoints_.size(), end_effector_frame.c_str());

    // 读取轨迹调整参数（用于测试安全）
    double trajectory_pull_up = node->get_parameter("trajectory_execute_behavior.trajectory_pull_up").as_double();
    double trajectory_y_offset = node->get_parameter("trajectory_execute_behavior.trajectory_y_offset").as_double();
    double max_reach_distance = node->get_parameter("trajectory_execute_behavior.max_reach_distance").as_double();
    
    // 应用轨迹调整
    bool has_adjustment = false;
    std::string adjustment_info;
    
    if (std::abs(trajectory_pull_up) > 0.001) {
        adjustment_info += "Z轴抬高: " + std::to_string(trajectory_pull_up) + "m ";
        has_adjustment = true;
    }
    if (std::abs(trajectory_y_offset) > 0.001) {
        adjustment_info += "Y轴偏移: " + std::to_string(trajectory_y_offset) + "m ";
        has_adjustment = true;
    }
    
    // 应用调整并检查工作空间
    size_t out_of_reach_count = 0;
    double max_dist_found = 0.0;
    
    for (auto& pose : waypoints_) {
        // 应用Z轴抬高
        pose.position.z += trajectory_pull_up;
        // 应用Y轴偏移（正值使轨迹向机械臂方向移动，即Y值增加）
        pose.position.y += trajectory_y_offset;
        
        // 检查水平距离
        double dist = std::sqrt(pose.position.x * pose.position.x + 
                               pose.position.y * pose.position.y);
        if (dist > max_dist_found) max_dist_found = dist;
        if (dist > max_reach_distance) out_of_reach_count++;
    }
    
    if (has_adjustment) {
        RCLCPP_WARN(node->get_logger(), "[%s] ⚠ 轨迹调整: %s", 
                    name().c_str(), adjustment_info.c_str());
    }
    
    // 报告工作空间检查结果
    RCLCPP_INFO(node->get_logger(), "[%s] 轨迹水平距离: 最大 %.3f m (限制: %.3f m)",
                name().c_str(), max_dist_found, max_reach_distance);
    
    if (out_of_reach_count > 0) {
        RCLCPP_WARN(node->get_logger(), "[%s] ⚠ 警告: %zu 个点 (%.1f%%) 可能超出工作空间！",
                    name().c_str(), out_of_reach_count, 
                    100.0 * out_of_reach_count / waypoints_.size());
        RCLCPP_WARN(node->get_logger(), "[%s]   建议增加 trajectory_y_offset 参数值",
                    name().c_str());
    }
    
    // 发送轨迹到发布节点用于可视化（无论是否抬高都发布）
    auto publish_client = node->create_client<chery_paint_msg::srv::PublishTrajectory>(
        "publish_trajectory_pull_up");
    
    if (publish_client->wait_for_service(std::chrono::milliseconds(500))) {
        // 构建 Path 消息
        nav_msgs::msg::Path path_msg;
        path_msg.header.frame_id = "base_link";
        path_msg.header.stamp = node->now();
        
        for (const auto& pose : waypoints_) {
            geometry_msgs::msg::PoseStamped pose_stamped;
            pose_stamped.header = path_msg.header;
            pose_stamped.pose = pose;
            path_msg.poses.push_back(pose_stamped);
        }
        
        // 调用服务
        auto request = std::make_shared<chery_paint_msg::srv::PublishTrajectory::Request>();
        request->trajectory = path_msg;
        
        auto result = publish_client->async_send_request(request);
        RCLCPP_INFO(node->get_logger(), "[%s] 已发送轨迹用于可视化（抬高: %.3f m）", 
                    name().c_str(), trajectory_pull_up);
    } else {
        RCLCPP_WARN(node->get_logger(), "[%s] 发布服务 publish_trajectory_pull_up 不可用", 
                    name().c_str());
    }

    // 使用 MoveIt2 原生接口设置末端执行器坐标系
    // 保存原始末端执行器，用于稍后恢复
    original_end_effector_ = moveit_interface->getMoveGroup()->getEndEffectorLink();
    RCLCPP_INFO(node->get_logger(), "[%s] 原始末端执行器: %s", name().c_str(), original_end_effector_.c_str());
    
    // 设置新的末端执行器坐标系
    moveit_interface->getMoveGroup()->setEndEffectorLink(end_effector_frame);
    RCLCPP_INFO(node->get_logger(), "[%s] 已将末端执行器设置为: %s", 
                name().c_str(), moveit_interface->getMoveGroup()->getEndEffectorLink().c_str());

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
        auto moveit_interface = config().blackboard->get<MoveItInterface::Ptr>("moveit_interface");
        
        // 恢复原始末端执行器
        if (moveit_interface && !original_end_effector_.empty())
        {
            moveit_interface->getMoveGroup()->setEndEffectorLink(original_end_effector_);
            RCLCPP_INFO(node->get_logger(), "[%s] 已恢复末端执行器为: %s", 
                        name().c_str(), original_end_effector_.c_str());
        }
        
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
        
        // 恢复原始末端执行器
        if (!original_end_effector_.empty())
        {
            moveit_interface->getMoveGroup()->setEndEffectorLink(original_end_effector_);
            RCLCPP_INFO(node->get_logger(), "[%s] 已恢复末端执行器为: %s", 
                        name().c_str(), original_end_effector_.c_str());
        }
    }

    execution_started_ = false;
    waypoints_.clear();
}
