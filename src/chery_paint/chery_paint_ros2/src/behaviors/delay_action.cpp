/**
 * @file delay_action.cpp
 * @brief 延时动作实现（命名为DelayAction避免与内置Delay冲突）
 */

#include "chery_paint_ros2/behaviors.hpp"

DelayAction::DelayAction(const std::string &name, const BT::NodeConfig &config)
    : BT::StatefulActionNode(name, config), delay_seconds_(1.0)
{
}

BT::PortsList DelayAction::providedPorts()
{
    return {
        BT::InputPort<double>("delay_seconds", 1.0, "延时秒数"),
    };
}

BT::NodeStatus DelayAction::onStart()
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

BT::NodeStatus DelayAction::onRunning()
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

void DelayAction::onHalted()
{
    auto node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    if (node)
    {
        RCLCPP_WARN(node->get_logger(), "[%s] 延时被中止", name().c_str());
    }
}
