/**
 * @file behaviors.hpp
 * @brief 行为树行为定义 - 基于 BehaviorTree.CPP
 *
 * 包含三个核心行为：
 * 1. MoveToNamedPose - 移动到命名位姿
 * 2. ExecutePaintTrajectory - 执行喷漆轨迹
 * 3. DelayBehavior - 延时行为
 */

#pragma once

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/bt_factory.h>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>

#include "chery_paint_ros2/moveit_interface.hpp"

#include <string>
#include <vector>
#include <memory>
#include <chrono>

namespace chery_paint_ros2
{

    // ============================================================================
    // 行为1: 移动到命名位姿
    // ============================================================================

    /**
     * @brief 移动到命名位姿的行为
     *
     * 从ROS参数服务器读取预定义的关节位姿，执行关节空间运动。
     *
     * 输入端口:
     *   - pose_name: 位姿名称 (如 "home", "pre_paint")
     *
     * 黑板变量:
     *   - moveit_interface: MoveItInterface::Ptr
     *   - node: rclcpp::Node::SharedPtr
     */
    class MoveToNamedPose : public BT::StatefulActionNode
    {
    public:
        MoveToNamedPose(const std::string &name, const BT::NodeConfig &config);

        static BT::PortsList providedPorts();

        BT::NodeStatus onStart() override;
        BT::NodeStatus onRunning() override;
        void onHalted() override;

    private:
        std::string pose_name_;
        std::vector<double> target_joint_positions_;
        bool execution_started_;
        std::future<bool> execution_future_;
    };

    // ============================================================================
    // 行为2: 执行喷漆轨迹
    // ============================================================================

    /**
     * @brief 执行喷漆轨迹的行为
     *
     * 从CSV文件加载轨迹点，规划笛卡尔路径并执行。
     * 支持速度调制（转弯减速）和退出点添加。
     *
     * 输入端口:
     *   - csv_file: CSV轨迹文件路径
     *   - cartesian_speed: 笛卡尔速度 (m/s)，默认0.05
     *   - enable_velocity_modulation: 是否启用速度调制，默认true
     *   - smooth_window: 平滑窗口大小，默认40
     *
     * 黑板变量:
     *   - moveit_interface: MoveItInterface::Ptr
     *   - node: rclcpp::Node::SharedPtr
     */
    class ExecutePaintTrajectory : public BT::StatefulActionNode
    {
    public:
        ExecutePaintTrajectory(const std::string &name, const BT::NodeConfig &config);

        static BT::PortsList providedPorts();

        BT::NodeStatus onStart() override;
        BT::NodeStatus onRunning() override;
        void onHalted() override;

    private:
        std::string csv_file_;
        double cartesian_speed_;
        bool enable_velocity_modulation_;
        int smooth_window_;
        std::vector<geometry_msgs::msg::Pose> waypoints_;
        bool execution_started_;
        std::future<bool> execution_future_;
    };

    // ============================================================================
    // 行为3: 延时行为
    // ============================================================================

    /**
     * @brief 延时行为
     *
     * 输入端口:
     *   - delay_seconds: 延时秒数
     */
    class DelayBehavior : public BT::StatefulActionNode
    {
    public:
        DelayBehavior(const std::string &name, const BT::NodeConfig &config);

        static BT::PortsList providedPorts();

        BT::NodeStatus onStart() override;
        BT::NodeStatus onRunning() override;
        void onHalted() override;

    private:
        double delay_seconds_;
        std::chrono::steady_clock::time_point start_time_;
    };

    // ============================================================================
    // 注册行为到工厂
    // ============================================================================

    /**
     * @brief 注册所有行为到BehaviorTree工厂
     * @param factory BehaviorTree工厂引用
     */
    void registerBehaviors(BT::BehaviorTreeFactory &factory);

} // namespace chery_paint_ros2
