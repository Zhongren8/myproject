/**
 * @file delay_behavior.cpp
 * @brief 延时行为实现
 */

#include "chery_paint_ros2/behaviors.hpp"

namespace chery_paint_ros2
{

    DelayBehavior::DelayBehavior(const std::string &name, const BT::NodeConfig &config)
        : BT::StatefulActionNode(name, config), delay_seconds_(1.0)
    {
    }

    BT::PortsList DelayBehavior::providedPorts()
    {
        return {
            BT::InputPort<double>("delay_seconds", 1.0, "延时秒数"),
        };
    }

    BT::NodeStatus DelayBehavior::onStart()
    {
        delay_seconds_ = getInput<double>("delay_seconds").value_or(1.0);
        start_time_ = std::chrono::steady_clock::now();

        auto node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
        if (node)
        {
            RCLCPP_INFO(node->get_logger(), "[%s] 开始延时 %.1f秒", name().c_str(), delay_seconds_);
        }

        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus DelayBehavior::onRunning()
    {
        auto elapsed = std::chrono::steady_clock::now() - start_time_;
        double elapsed_seconds = std::chrono::duration<double>(elapsed).count();

        if (elapsed_seconds >= delay_seconds_)
        {
            auto node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
            if (node)
            {
                RCLCPP_INFO(node->get_logger(), "[%s] 延时完成", name().c_str());
            }
            return BT::NodeStatus::SUCCESS;
        }

        return BT::NodeStatus::RUNNING;
    }

    void DelayBehavior::onHalted()
    {
        auto node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
        if (node)
        {
            RCLCPP_WARN(node->get_logger(), "[%s] 延时被中止", name().c_str());
        }
    }

    // ============================================================================
    // 注册行为到工厂
    // ============================================================================

    void registerBehaviors(BT::BehaviorTreeFactory &factory)
    {
        factory.registerNodeType<MoveToNamedPose>("MoveToNamedPose");
        factory.registerNodeType<ExecutePaintTrajectory>("ExecutePaintTrajectory");
        factory.registerNodeType<DelayBehavior>("Delay");
    }

} // namespace chery_paint_ros2
