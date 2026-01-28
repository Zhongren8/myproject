/**
 * @file test_moveit_basic.cpp
 * @brief 逐步测试 MoveIt 基础功能
 */

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <sensor_msgs/msg/joint_state.hpp>

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("test_moveit_basic");
    
    RCLCPP_INFO(node->get_logger(), "=== MoveIt 基础功能测试 ===\n");
    
    // 测试1: 直接订阅 joint_states
    RCLCPP_INFO(node->get_logger(), "[步骤 1] 测试直接订阅 /joint_states");
    bool received_joint_states = false;
    auto sub = node->create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", 10,
        [&](const sensor_msgs::msg::JointState::SharedPtr msg) {
            if (!received_joint_states) {
                received_joint_states = true;
                RCLCPP_INFO(node->get_logger(), "  ✓ 成功接收 joint_states");
                RCLCPP_INFO(node->get_logger(), "    时间戳: %d.%09d", 
                    msg->header.stamp.sec, msg->header.stamp.nanosec);
                RCLCPP_INFO(node->get_logger(), "    关节数: %zu", msg->name.size());
            }
        });
    
    // 等待2秒接收消息
    auto start = std::chrono::steady_clock::now();
    while (!received_joint_states && 
           std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() < 2.0) {
        rclcpp::spin_some(node);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    
    if (!received_joint_states) {
        RCLCPP_ERROR(node->get_logger(), "  ✗ 未能接收到 joint_states!");
        return 1;
    }
    
    // 测试2: 创建 MoveGroupInterface
    RCLCPP_INFO(node->get_logger(), "\n[步骤 2] 创建 MoveGroupInterface");
    try {
        auto move_group = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
            node, "manipulator");
        RCLCPP_INFO(node->get_logger(), "  ✓ MoveGroupInterface 创建成功");
        RCLCPP_INFO(node->get_logger(), "    规划组: %s", move_group->getName().c_str());
        
        // 测试3: 获取当前状态（不等待）
        RCLCPP_INFO(node->get_logger(), "\n[步骤 3] 立即获取当前状态（无等待）");
        auto state1 = move_group->getCurrentState(0.1);
        if (state1) {
            RCLCPP_INFO(node->get_logger(), "  ✓ 立即获取成功");
        } else {
            RCLCPP_WARN(node->get_logger(), "  ✗ 立即获取失败（预期行为）");
        }
        
        // 测试4: 等待后获取当前状态
        RCLCPP_INFO(node->get_logger(), "\n[步骤 4] 等待后获取当前状态");
        RCLCPP_INFO(node->get_logger(), "  等待 5 秒（MoveGroupInterface 内部会自动 spin）...");
        
        // 注意：MoveGroupInterface 内部使用独立的 spinner，
        // 所以它的 CurrentStateMonitor 会自动在后台接收消息
        std::this_thread::sleep_for(std::chrono::seconds(5));
        
        auto state2 = move_group->getCurrentState(10.0);
        if (state2) {
            RCLCPP_INFO(node->get_logger(), "  ✓ 等待后获取成功");
            
            std::vector<double> joint_values;
            state2->copyJointGroupPositions("manipulator", joint_values);
            RCLCPP_INFO(node->get_logger(), "    当前关节位置:");
            for (size_t i = 0; i < joint_values.size(); ++i) {
                RCLCPP_INFO(node->get_logger(), "      Joint %zu: %.4f rad (%.2f°)", 
                    i, joint_values[i], joint_values[i] * 180.0 / M_PI);
            }
        } else {
            RCLCPP_ERROR(node->get_logger(), "  ✗ 等待后仍然失败");
            return 1;
        }
        
        // 测试5: 多次获取状态
        RCLCPP_INFO(node->get_logger(), "\n[步骤 5] 连续获取当前状态（5次）");
        int success_count = 0;
        for (int i = 0; i < 5; ++i) {
            rclcpp::spin_some(node);
            auto state = move_group->getCurrentState(1.0);
            if (state) {
                success_count++;
                RCLCPP_INFO(node->get_logger(), "  第 %d 次: ✓", i + 1);
            } else {
                RCLCPP_WARN(node->get_logger(), "  第 %d 次: ✗", i + 1);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        RCLCPP_INFO(node->get_logger(), "  成功率: %d/5", success_count);
        
        // 测试6: 获取当前关节位置（快捷方法）
        RCLCPP_INFO(node->get_logger(), "\n[步骤 6] 使用 getCurrentJointValues()");
        auto current_joint_values = move_group->getCurrentJointValues();
        RCLCPP_INFO(node->get_logger(), "  ✓ 成功获取 %zu 个关节值", current_joint_values.size());
        
        RCLCPP_INFO(node->get_logger(), "\n=== 所有测试完成 ===");
        
    } catch (const std::exception& e) {
        RCLCPP_ERROR(node->get_logger(), "  ✗ 异常: %s", e.what());
        return 1;
    }
    
    rclcpp::shutdown();
    return 0;
}
