/**
 * @file move_to_named_pose.cpp
 * @brief 移动到命名位姿的行为实现
 */

#include "chery_paint_ros2/behaviors.hpp"
#include <cmath>

namespace chery_paint_ros2
{

    MoveToNamedPose::MoveToNamedPose(const std::string &name, const BT::NodeConfig &config)
        : BT::StatefulActionNode(name, config), execution_started_(false)
    {
    }

    BT::PortsList MoveToNamedPose::providedPorts()
    {
        return {
            BT::InputPort<std::string>("pose_name", "目标位姿名称"),
            BT::InputPort<double>("velocity_scale", 0.1, "速度缩放因子"),
            BT::InputPort<double>("acceleration_scale", 0.1, "加速度缩放因子"),
        };
    }

    BT::NodeStatus MoveToNamedPose::onStart()
    {
        // 获取端口参数
        auto pose_name = getInput<std::string>("pose_name");
        if (!pose_name)
        {
            throw BT::RuntimeError("MoveToNamedPose: 缺少必需参数 'pose_name'");
        }
        pose_name_ = pose_name.value();

        // 从黑板获取 MoveItInterface 和 Node
        auto moveit_interface = config().blackboard->get<MoveItInterface::Ptr>("moveit_interface");
        auto node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");

        if (!moveit_interface || !node)
        {
            throw BT::RuntimeError("MoveToNamedPose: 黑板中缺少 moveit_interface 或 node");
        }

        // 从参数服务器获取关节位置
        std::string param_name = "joint_positions." + pose_name_;
        if (!node->has_parameter(param_name))
        {
            RCLCPP_ERROR(node->get_logger(), "[%s] 参数不存在: %s", name().c_str(), param_name.c_str());
            return BT::NodeStatus::FAILURE;
        }

        auto joint_positions_deg = node->get_parameter(param_name).as_double_array();
        if (joint_positions_deg.size() != 6)
        {
            RCLCPP_ERROR(node->get_logger(), "[%s] 关节位置数量错误", name().c_str());
            return BT::NodeStatus::FAILURE;
        }

        // 度转弧度
        target_joint_positions_.clear();
        for (auto deg : joint_positions_deg)
        {
            target_joint_positions_.push_back(deg * M_PI / 180.0);
        }

        RCLCPP_INFO(node->get_logger(), "[%s] 开始移动到 '%s': [%.1f°, %.1f°, %.1f°, %.1f°, %.1f°, %.1f°]",
                    name().c_str(), pose_name_.c_str(),
                    joint_positions_deg[0], joint_positions_deg[1], joint_positions_deg[2],
                    joint_positions_deg[3], joint_positions_deg[4], joint_positions_deg[5]);

        // 获取速度缩放因子
        double velocity_scale = getInput<double>("velocity_scale").value_or(0.1);
        double acceleration_scale = getInput<double>("acceleration_scale").value_or(0.1);

        // 启动异步执行
        execution_started_ = true;
        execution_future_ = std::async(std::launch::async, [moveit_interface, this, velocity_scale, acceleration_scale]()
                                       { return moveit_interface->moveToJointPosition(target_joint_positions_, velocity_scale, acceleration_scale); });

        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus MoveToNamedPose::onRunning()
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

            auto node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
            if (success)
            {
                RCLCPP_INFO(node->get_logger(), "✓ [%s] 成功到达 '%s'", name().c_str(), pose_name_.c_str());
                return BT::NodeStatus::SUCCESS;
            }
            else
            {
                RCLCPP_ERROR(node->get_logger(), "✗ [%s] 移动到 '%s' 失败", name().c_str(), pose_name_.c_str());
                return BT::NodeStatus::FAILURE;
            }
        }

        return BT::NodeStatus::RUNNING;
    }

    void MoveToNamedPose::onHalted()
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
    }

} // namespace chery_paint_ros2
