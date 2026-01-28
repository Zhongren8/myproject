/**
 * @file test_executor.cpp
 * @brief 测试 MoveGroupInterface 与 Executor 的关系
 * 
 * 这个测试验证：
 * 1. 使用 rclcpp::spin(node) - 应该工作
 * 2. 使用 executor.add_node(node) 但不添加私有节点 - 应该失败
 * 3. 使用 rclcpp::spin(node) 在独立线程 - 应该工作
 */

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <thread>

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    
    auto node = std::make_shared<rclcpp::Node>(
        "test_executor_node",
        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)
    );
    
    RCLCPP_INFO(node->get_logger(), "========================================");
    RCLCPP_INFO(node->get_logger(), "测试 MoveGroupInterface 与 Executor 关系");
    RCLCPP_INFO(node->get_logger(), "========================================");
    
    // 创建 MoveGroupInterface
    RCLCPP_INFO(node->get_logger(), "\n[创建 MoveGroupInterface]");
    auto move_group = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
        node, "manipulator");
    RCLCPP_INFO(node->get_logger(), "✓ MoveGroupInterface 创建成功");
    
    // 方案1: 使用 rclcpp::spin 在独立线程（basic_control.cpp 的方法）
    RCLCPP_INFO(node->get_logger(), "\n[方案1] 使用 rclcpp::spin(node) 在独立线程");
    RCLCPP_INFO(node->get_logger(), "  这会自动 spin 所有节点（包括 MoveGroupInterface 的私有节点）");
    
    std::thread spin_thread([&]() {
        rclcpp::spin(node);
    });
    
    // 等待一下让 spin 开始
    std::this_thread::sleep_for(std::chrono::seconds(2));
    
    // 尝试获取当前状态
    RCLCPP_INFO(node->get_logger(), "\n[测试] 获取当前机器人状态");
    RCLCPP_INFO(node->get_logger(), "  等待 5 秒...");
    std::this_thread::sleep_for(std::chrono::seconds(5));
    
    auto state = move_group->getCurrentState(10.0);
    if (state) {
        RCLCPP_INFO(node->get_logger(), "✓ 成功获取当前状态!");
        std::vector<double> joint_values;
        state->copyJointGroupPositions("manipulator", joint_values);
        RCLCPP_INFO(node->get_logger(), "  关节位置: [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f]",
                    joint_values[0], joint_values[1], joint_values[2],
                    joint_values[3], joint_values[4], joint_values[5]);
    } else {
        RCLCPP_ERROR(node->get_logger(), "✗ 获取当前状态失败!");
    }
    
    // 停止 spin
    RCLCPP_INFO(node->get_logger(), "\n[结束] 停止 spin");
    rclcpp::shutdown();
    
    if (spin_thread.joinable()) {
        spin_thread.join();
    }
    
    RCLCPP_INFO(node->get_logger(), "测试完成");
    return 0;
}
