/**
 * @file execute_paint_trajectory.cpp
 * @brief 执行喷漆轨迹的行为实现
 */

#include "chery_paint_ros2/behaviors.hpp"

namespace chery_paint_ros2
{

    ExecutePaintTrajectory::ExecutePaintTrajectory(const std::string &name, const BT::NodeConfig &config)
        : BT::StatefulActionNode(name, config), cartesian_speed_(0.05), enable_velocity_modulation_(true), smooth_window_(40), execution_started_(false)
    {
    }

    BT::PortsList ExecutePaintTrajectory::providedPorts()
    {
        return {
            BT::InputPort<std::string>("csv_file", "CSV轨迹文件路径"),
            BT::InputPort<double>("cartesian_speed", 0.05, "笛卡尔速度 (m/s)"),
            BT::InputPort<bool>("enable_velocity_modulation", true, "是否启用速度调制"),
            BT::InputPort<int>("smooth_window", 40, "平滑窗口大小"),
        };
    }

    BT::NodeStatus ExecutePaintTrajectory::onStart()
    {
        // 获取端口参数
        auto csv_file = getInput<std::string>("csv_file");
        if (!csv_file)
        {
            throw BT::RuntimeError("ExecutePaintTrajectory: 缺少必需参数 'csv_file'");
        }
        csv_file_ = csv_file.value();
        cartesian_speed_ = getInput<double>("cartesian_speed").value_or(0.05);
        enable_velocity_modulation_ = getInput<bool>("enable_velocity_modulation").value_or(true);
        smooth_window_ = getInput<int>("smooth_window").value_or(40);

        // 从黑板获取接口
        auto moveit_interface = config().blackboard->get<MoveItInterface::Ptr>("moveit_interface");
        auto node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");

        if (!moveit_interface || !node)
        {
            throw BT::RuntimeError("ExecutePaintTrajectory: 黑板中缺少 moveit_interface 或 node");
        }

        RCLCPP_INFO(node->get_logger(), "[%s] 加载轨迹文件: %s", name().c_str(), csv_file_.c_str());
        RCLCPP_INFO(node->get_logger(), "[%s] 速度: %.3fm/s, 速度调制: %s, 平滑窗口: %d",
                    name().c_str(), cartesian_speed_,
                    enable_velocity_modulation_ ? "启用" : "禁用",
                    smooth_window_);

        // 加载轨迹
        waypoints_ = moveit_interface->loadTrajectoryFromCSV(csv_file_);
        if (waypoints_.empty())
        {
            RCLCPP_ERROR(node->get_logger(), "[%s] 轨迹加载失败或为空", name().c_str());
            return BT::NodeStatus::FAILURE;
        }

        // 添加退出点（z轴+10cm）
        geometry_msgs::msg::Pose exit_pose = waypoints_.back();
        exit_pose.position.z += 0.1;
        waypoints_.push_back(exit_pose);
        RCLCPP_INFO(node->get_logger(), "[%s] 添加退出点，共%zu个轨迹点", name().c_str(), waypoints_.size());

        // 启动异步执行
        execution_started_ = true;
        execution_future_ = std::async(std::launch::async,
                                       [moveit_interface, this]()
                                       {
                                           return moveit_interface->executeCartesianPath(
                                               waypoints_,
                                               cartesian_speed_,
                                               enable_velocity_modulation_,
                                               smooth_window_);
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

} // namespace chery_paint_ros2
