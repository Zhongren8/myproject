/**
 * @file toggle_point_cloud_trajectory_publisher.cpp
 * @brief 可视化发布控制行为 - 通过服务控制点云和轨迹发布节点的发布行为
 * 
 * 该行为向点云和轨迹发布节点发送控制命令（start/stop/reset/start_with_reset/stop_with_reset），
 * 控制可视化数据的发布、停止和重置。
 */

#include "chery_paint_ros2/behaviors.hpp"
#include "chery_paint_msg/srv/send_command.hpp"

#include <rclcpp/rclcpp.hpp>
#include <chrono>

using namespace std::chrono_literals;

namespace chery_paint
{

ToggleVisualizationPublishing::ToggleVisualizationPublishing(
    const std::string& name,
    const BT::NodeConfig& config,
    rclcpp::Node::SharedPtr node)
    : BT::StatefulActionNode(name, config)
    , node_(node)
    , service_timeout_(5.0)
{
    // 创建服务客户端
    client_ = node_->create_client<chery_paint_msg::srv::SendCommand>(
        "point_cloud_trajectory_publisher/send_command");
    
    RCLCPP_INFO(node_->get_logger(), 
               "[ToggleVisualizationPublishing] 行为节点已初始化");
}

BT::PortsList ToggleVisualizationPublishing::providedPorts()
{
    return {
        BT::InputPort<std::string>("command", "控制命令（start/stop/reset/start_with_reset/stop_with_reset）"),
        BT::InputPort<double>("timeout", 5.0, "服务超时时间（秒）")
    };
}

BT::NodeStatus ToggleVisualizationPublishing::onStart()
{
    // 获取输入参数
    auto command = getInput<std::string>("command");
    if (!command) {
        RCLCPP_ERROR(node_->get_logger(), 
                    "[ToggleVisualizationPublishing] 缺少 command 参数");
        return BT::NodeStatus::FAILURE;
    }
    command_ = command.value();
    
    // 验证命令有效性
    if (command_ != "start" && command_ != "stop" && command_ != "reset" && 
        command_ != "start_with_reset" && command_ != "stop_with_reset") {
        RCLCPP_ERROR(node_->get_logger(), 
                    "[ToggleVisualizationPublishing] 无效命令: %s（支持: start/stop/reset/start_with_reset/stop_with_reset）",
                    command_.c_str());
        return BT::NodeStatus::FAILURE;
    }
    
    // 获取超时参数
    auto timeout = getInput<double>("timeout");
    if (timeout) {
        service_timeout_ = timeout.value();
    }
    
    RCLCPP_INFO(node_->get_logger(), 
               "[ToggleVisualizationPublishing] 发送命令: %s (超时: %.1fs)",
               command_.c_str(), service_timeout_);
    
    // 检查服务是否可用
    if (!client_->wait_for_service(std::chrono::duration<double>(service_timeout_))) {
        RCLCPP_WARN(node_->get_logger(), 
                   "[ToggleVisualizationPublishing] 可视化发布服务不可用，等待中...");
    }
    
    // 创建请求
    auto request = std::make_shared<chery_paint_msg::srv::SendCommand::Request>();
    request->command = command_;
    
    // 发送异步请求
    auto future_and_request_id = client_->async_send_request(request);
    future_result_ = future_and_request_id.future.share();
    request_time_ = std::chrono::steady_clock::now();
    
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus ToggleVisualizationPublishing::onRunning()
{
    // 检查超时
    auto elapsed = std::chrono::steady_clock::now() - request_time_;
    if (elapsed > std::chrono::duration<double>(service_timeout_)) {
        RCLCPP_ERROR(node_->get_logger(), 
                    "[ToggleVisualizationPublishing] 服务请求超时");
        return BT::NodeStatus::FAILURE;
    }
    
    // 检查结果是否就绪
    auto status = future_result_.wait_for(std::chrono::milliseconds(10));
    
    if (status == std::future_status::ready) {
        try {
            auto response = future_result_.get();
            
            if (response->success) {
                RCLCPP_INFO(node_->get_logger(), 
                           "[ToggleVisualizationPublishing] ✓ %s", 
                           response->message.c_str());
                return BT::NodeStatus::SUCCESS;
            } else {
                RCLCPP_ERROR(node_->get_logger(), 
                            "[ToggleVisualizationPublishing] ✗ %s", 
                            response->message.c_str());
                return BT::NodeStatus::FAILURE;
            }
        } catch (const std::exception &e) {
            RCLCPP_ERROR(node_->get_logger(), 
                        "[ToggleVisualizationPublishing] 异常: %s", e.what());
            return BT::NodeStatus::FAILURE;
        }
    }
    
    return BT::NodeStatus::RUNNING;
}

void ToggleVisualizationPublishing::onHalted()
{
    RCLCPP_WARN(node_->get_logger(), 
               "[ToggleVisualizationPublishing] 命令 '%s' 被中止",
               command_.c_str());
}

}  // namespace chery_paint
