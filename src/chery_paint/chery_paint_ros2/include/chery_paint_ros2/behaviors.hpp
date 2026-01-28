/**
 * @file behaviors.hpp
 * @brief 行为树行为定义 - 基于 BehaviorTree.CPP
 *
 * 包含四个核心行为：
 * 1. MoveToNamedPose - 移动到命名位姿
 * 2. GetPaintTrajectory - 获取喷漆轨迹（通过服务）
 * 3. ExecutePaintTrajectory - 执行喷漆轨迹
 * 4. DelayAction - 延时动作（XML中注册为WaitSeconds）
 */

#pragma once

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/bt_factory.h>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>

#include "chery_paint_ros2/moveit_interface.hpp"
#include "chery_paint_msg/srv/get_paint_trajectory.hpp"

#include <string>
#include <vector>
#include <memory>
#include <chrono>
#include <future>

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
// 行为2: 获取喷漆轨迹（通过服务）
// ============================================================================

namespace chery_paint
{

/**
 * @brief 获取喷漆轨迹的行为
 *
 * 通过服务调用从轨迹服务节点获取轨迹数据，存入黑板供后续行为使用。
 *
 * 输入端口:
 *   - trajectory_name: 轨迹名称（不含.csv后缀）
 *   - timeout: 服务超时时间（秒），默认5.0
 *
 * 输出端口:
 *   - waypoints: 轨迹点数组
 */
class GetPaintTrajectory : public BT::StatefulActionNode
{
public:
    GetPaintTrajectory(const std::string &name, 
                       const BT::NodeConfig &config,
                       rclcpp::Node::SharedPtr node);

    static BT::PortsList providedPorts();

    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;

private:
    rclcpp::Node::SharedPtr node_;
    rclcpp::Client<chery_paint_msg::srv::GetPaintTrajectory>::SharedPtr client_;
    std::string trajectory_name_;
    double service_timeout_;
    std::chrono::steady_clock::time_point request_time_;
    std::shared_future<chery_paint_msg::srv::GetPaintTrajectory::Response::SharedPtr> future_result_;
};

}  // namespace chery_paint

// ============================================================================
// 行为3: 执行喷漆轨迹
// ============================================================================

/**
 * @brief 执行喷漆轨迹的行为
 *
 * 支持两种方式获取轨迹：
 * 1. 从黑板获取轨迹点（优先，通过 GetPaintTrajectory 行为获取）
 * 2. 从CSV文件加载轨迹点（兼容旧方式）
 * 
 * 规划笛卡尔路径并执行，支持速度调制（转弯减速）和退出点添加。
 *
 * 输入端口:
 *   - waypoints: 轨迹点数组（从黑板获取，优先级高）
 *   - csv_file: CSV轨迹文件路径（备选）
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
    std::vector<geometry_msgs::msg::Pose> waypoints_;
    bool execution_started_;
    std::future<bool> execution_future_;
};

// ============================================================================
// 行为4: 延时动作
// ============================================================================

/**
 * @brief 延时动作（注册为WaitSeconds避免与内置Delay冲突）
 *
 * 输入端口:
 *   - delay_seconds: 延时秒数
 */
class DelayAction : public BT::StatefulActionNode
{
public:
    DelayAction(const std::string &name, const BT::NodeConfig &config);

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
 * @brief 注册所有行为到BehaviorTree工厂（不包括需要ROS节点的行为）
 * @param factory BehaviorTree工厂引用
 */
void registerBehaviors(BT::BehaviorTreeFactory &factory);

/**
 * @brief 注册所有行为到BehaviorTree工厂（包括需要ROS节点的行为）
 * @param factory BehaviorTree工厂引用
 * @param node ROS节点指针
 */
void registerBehaviorsWithNode(BT::BehaviorTreeFactory &factory, rclcpp::Node::SharedPtr node);

