/**
 * @file get_paint_trajectory.cpp
 * @brief 获取喷漆轨迹行为 - 通过服务获取轨迹并存入黑板
 * 
 * 该行为向轨迹服务节点请求指定名称的轨迹，
 * 获取成功后将轨迹点存储到黑板供后续行为使用。
 */

#include "chery_paint_ros2/behaviors.hpp"
#include "chery_paint_msg/srv/get_paint_trajectory.hpp"

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <chrono>

using namespace std::chrono_literals;

namespace chery_paint
{

GetPaintTrajectory::GetPaintTrajectory(
    const std::string& name,
    const BT::NodeConfig& config,
    rclcpp::Node::SharedPtr node)
    : BT::StatefulActionNode(name, config)
    , node_(node)
    , service_timeout_(5.0)
{
    // 创建服务客户端
    client_ = node_->create_client<chery_paint_msg::srv::GetPaintTrajectory>(
        "get_paint_trajectory");
    
    RCLCPP_INFO(node_->get_logger(), 
               "[GetPaintTrajectory] 行为节点已初始化");
}

BT::PortsList GetPaintTrajectory::providedPorts()
{
    return {
        BT::InputPort<std::string>("trajectory_name", "轨迹名称（不含.csv后缀）"),
        BT::InputPort<double>("timeout", 5.0, "服务超时时间（秒）"),
        BT::OutputPort<std::vector<geometry_msgs::msg::Pose>>("waypoints", "轨迹点数组")
    };
}

BT::NodeStatus GetPaintTrajectory::onStart()
{
    // 获取输入参数
    auto trajectory_name = getInput<std::string>("trajectory_name");
    if (!trajectory_name) {
        RCLCPP_ERROR(node_->get_logger(), 
                    "[GetPaintTrajectory] 缺少 trajectory_name 参数");
        return BT::NodeStatus::FAILURE;
    }
    trajectory_name_ = trajectory_name.value();
    
    // 获取超时参数
    auto timeout = getInput<double>("timeout");
    if (timeout) {
        service_timeout_ = timeout.value();
    }
    
    RCLCPP_INFO(node_->get_logger(), 
               "[GetPaintTrajectory] 请求轨迹: %s (超时: %.1fs)",
               trajectory_name_.c_str(), service_timeout_);
    
    // 检查服务是否可用
    if (!client_->wait_for_service(std::chrono::duration<double>(1.0))) {
        RCLCPP_WARN(node_->get_logger(), 
                   "[GetPaintTrajectory] 轨迹服务不可用，等待中...");
    }
    
    // 创建请求
    auto request = std::make_shared<chery_paint_msg::srv::GetPaintTrajectory::Request>();
    request->trajectory_name = trajectory_name_;
    
    // 发送异步请求
    auto future_and_request_id = client_->async_send_request(request);
    future_result_ = future_and_request_id.future.share();
    request_time_ = std::chrono::steady_clock::now();
    
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus GetPaintTrajectory::onRunning()
{
    // 检查超时
    auto elapsed = std::chrono::steady_clock::now() - request_time_;
    if (elapsed > std::chrono::duration<double>(service_timeout_)) {
        RCLCPP_ERROR(node_->get_logger(), 
                    "[GetPaintTrajectory] 服务请求超时");
        return BT::NodeStatus::FAILURE;
    }
    
    // 检查结果是否就绪
    auto status = future_result_.wait_for(std::chrono::milliseconds(10));
    
    if (status == std::future_status::ready) {
        try {
            auto response = future_result_.get();
            
            if (response->success) {
                RCLCPP_INFO(node_->get_logger(), 
                           "[GetPaintTrajectory] ✓ %s", 
                           response->message.c_str());
                
                // 将轨迹存入黑板
                setOutput("waypoints", response->waypoints);
                
                RCLCPP_INFO(node_->get_logger(), 
                           "[GetPaintTrajectory] 已将 %zu 个点存入黑板",
                           response->waypoints.size());
                
                return BT::NodeStatus::SUCCESS;
            } else {
                RCLCPP_ERROR(node_->get_logger(), 
                            "[GetPaintTrajectory] ✗ %s", 
                            response->message.c_str());
                return BT::NodeStatus::FAILURE;
            }
        } catch (const std::exception& e) {
            RCLCPP_ERROR(node_->get_logger(), 
                        "[GetPaintTrajectory] 服务调用异常: %s", e.what());
            return BT::NodeStatus::FAILURE;
        }
    }
    
    // 继续等待
    return BT::NodeStatus::RUNNING;
}

void GetPaintTrajectory::onHalted()
{
    RCLCPP_WARN(node_->get_logger(), 
               "[GetPaintTrajectory] 行为被中止");
}

}  // namespace chery_paint
