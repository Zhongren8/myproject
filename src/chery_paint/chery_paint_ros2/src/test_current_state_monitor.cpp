/**
 * @file test_current_state_monitor.cpp
 * @brief 最小化测试 CurrentStateMonitor 能否接收 joint_states
 */

#include <rclcpp/rclcpp.hpp>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/planning_scene_monitor/current_state_monitor.h>
#include <sensor_msgs/msg/joint_state.hpp>

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("test_current_state_monitor");
    
    RCLCPP_INFO(node->get_logger(), "=== CurrentStateMonitor 测试 ===\n");
    
    // 测试1: 直接订阅 joint_states（作为对照）
    RCLCPP_INFO(node->get_logger(), "[Test 1] 直接订阅 /joint_states...");
    int direct_count = 0;
    auto direct_sub = node->create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", 10,
        [&](const sensor_msgs::msg::JointState::SharedPtr msg) {
            if (direct_count == 0) {
                RCLCPP_INFO(node->get_logger(), "✓ [直接订阅] 首次接收! 时间戳: %.6f", 
                    msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9);
            }
            direct_count++;
        });
    
    // 测试2: 使用 CurrentStateMonitor
    RCLCPP_INFO(node->get_logger(), "[Test 2] 使用 CurrentStateMonitor...");
    
    auto robot_model_loader = std::make_shared<robot_model_loader::RobotModelLoader>(node);
    auto robot_model = robot_model_loader->getModel();
    
    if (!robot_model) {
        RCLCPP_ERROR(node->get_logger(), "✗ 无法加载 robot model");
        return 1;
    }
    
    RCLCPP_INFO(node->get_logger(), "✓ Robot model 加载成功");
    
    auto current_state_monitor = std::make_shared<planning_scene_monitor::CurrentStateMonitor>(
        node, robot_model, "current_state_monitor");
    
    current_state_monitor->startStateMonitor("/joint_states");
    RCLCPP_INFO(node->get_logger(), "✓ CurrentStateMonitor 已启动，监听 /joint_states");
    
    // 等待并检查
    auto start_time = std::chrono::steady_clock::now();
    bool got_state = false;
    
    while (rclcpp::ok() && 
           std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time).count() < 10.0)
    {
        rclcpp::spin_some(node);
        
        auto current_state = current_state_monitor->getCurrentState();
        if (current_state && !got_state) {
            got_state = true;
            RCLCPP_INFO(node->get_logger(), "✓ [CurrentStateMonitor] 成功获取机器人状态!");
            
            std::vector<double> positions;
            current_state->copyJointGroupPositions("manipulator", positions);
            RCLCPP_INFO(node->get_logger(), "  关节数: %zu", positions.size());
        }
        
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    
    // 结果统计
    RCLCPP_INFO(node->get_logger(), "\n=== 测试结果 ===");
    RCLCPP_INFO(node->get_logger(), "[直接订阅] 收到消息数: %d %s", 
        direct_count, direct_count > 0 ? "✓" : "✗");
    RCLCPP_INFO(node->get_logger(), "[CurrentStateMonitor] %s", 
        got_state ? "✓ 成功接收" : "✗ 未接收到状态");
    
    rclcpp::shutdown();
    return got_state ? 0 : 1;
}
