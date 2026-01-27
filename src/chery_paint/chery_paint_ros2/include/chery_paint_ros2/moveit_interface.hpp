/**
 * @file moveit_interface.hpp
 * @brief MoveIt2 接口封装 - 提供统一的运动规划和执行接口
 *
 * 该类封装 MoveIt2 的 MoveGroupInterface，提供：
 * 1. 关节空间运动 (moveToJointPosition)
 * 2. 笛卡尔空间轨迹跟随 (executeCartesianPath)
 * 3. 速度调制的平滑轨迹规划
 */

#pragma once

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <geometry_msgs/msg/pose.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <Eigen/Geometry>

#include <vector>
#include <string>
#include <memory>
#include <fstream>
#include <sstream>
#include <cmath>
#include <algorithm>
#include <numeric>
#include <mutex>

/**
 * @brief MoveIt2 运动接口封装类
 */
class MoveItInterface
{
public:
    using Ptr = std::shared_ptr<MoveItInterface>;

    /**
     * @brief 构造函数
     * @param node ROS2 节点
     * @param group_name 规划组名称 (默认: "manipulator")
     */
    MoveItInterface(rclcpp::Node::SharedPtr node, const std::string &group_name = "manipulator");

    /**
     * @brief 析构函数
     */
    ~MoveItInterface() = default;

    /**
     * @brief 移动到关节位置
     * @param joint_positions 目标关节位置 (弧度)
     * @param velocity_scale 速度缩放因子 (0.0-1.0)
     * @param acceleration_scale 加速度缩放因子 (0.0-1.0)
     * @return true 成功, false 失败
     */
    bool moveToJointPosition(
        const std::vector<double> &joint_positions,
        double velocity_scale = 0.1,
        double acceleration_scale = 0.1);

    /**
     * @brief 计算笛卡尔路径（仅规划，不执行）
     * @param waypoints 路径点序列
     * @param trajectory 输出的轨迹
     * @param eef_step 末端步长 (m)
     * @param jump_threshold 关节跳跃阈值
     * @return 规划成功的路径比例 (0.0-1.0)
     */
    double computeCartesianPath(
        const std::vector<geometry_msgs::msg::Pose> &waypoints,
        moveit_msgs::msg::RobotTrajectory &trajectory,
        double eef_step = 0.01,
        double jump_threshold = 0.0);

    /**
     * @brief 执行已规划的轨迹
     * @param trajectory 要执行的轨迹
     * @return true 成功, false 失败
     */
    bool executeTrajectory(const moveit_msgs::msg::RobotTrajectory &trajectory);

    /**
     * @brief 规划带速度调制的笛卡尔轨迹
     * @param waypoints 路径点序列
     * @param desired_cart_vel 期望笛卡尔速度 (m/s)
     * @param trajectory 输出的轨迹
     * @param smooth_window 平滑窗口大小
     * @return true 成功, false 失败
     */
    bool planCartesianTrajectoryWithVelocityModulation(
        const std::vector<geometry_msgs::msg::Pose> &waypoints,
        double desired_cart_vel,
        moveit_msgs::msg::RobotTrajectory &trajectory,
        int smooth_window = 40);

    /**
     * @brief 从CSV文件加载轨迹
     * @param csv_path CSV文件路径 (格式: x,y,z,roll,pitch,yaw，单位: mm和弧度)
     * @return 位姿数组
     */
    std::vector<geometry_msgs::msg::Pose> loadTrajectoryFromCSV(const std::string &csv_path);

    /**
     * @brief 获取当前末端位姿
     * @return 当前末端位姿
     */
    geometry_msgs::msg::Pose getCurrentPose();

    /**
     * @brief 更新当前状态
     */
    void updateCurrentState();

    /**
     * @brief 获取MoveGroupInterface指针
     */
    std::shared_ptr<moveit::planning_interface::MoveGroupInterface> getMoveGroup() { return move_group_; }

    /**
     * @brief 获取节点指针
     */
    rclcpp::Node::SharedPtr getNode() { return node_; }

    /**
     * @brief 配置避障参数
     */
    void configureCollisionAvoidance();

    /**
     * @brief 刷新规划场景（重新获取障碍物信息）
     */
    void refreshPlanningScene();

private:
    rclcpp::Node::SharedPtr node_;
    std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
    moveit::planning_interface::PlanningSceneInterface planning_scene_interface_;
    std::string group_name_;

    // 线程安全保护
    mutable std::mutex moveit_mutex_;
};
