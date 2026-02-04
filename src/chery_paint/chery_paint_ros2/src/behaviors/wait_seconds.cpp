/**
 * @file wait_seconds.cpp
 * @brief 延时动作实现（在XML中使用WaitSeconds）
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
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus DelayAction::onRunning()
{
    auto elapsed = std::chrono::steady_clock::now() - start_time_;
    double elapsed_seconds = std::chrono::duration<double>(elapsed).count();

    if (elapsed_seconds >= delay_seconds_)
    {
        return BT::NodeStatus::SUCCESS;
    }

    return BT::NodeStatus::RUNNING;
}

void DelayAction::onHalted()
{
}
