/**
 * @file trajectory_following.cpp
 * @brief 极简CSV轨迹跟随：读取CSV → 移动到起点 → 直接规划整条笛卡尔路径并执行
 */

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include <memory>
#include <thread>
#include <cmath>

using moveit::planning_interface::MoveGroupInterface;

// 简单unwrap，消除角度跳变
void unwrapAngles(std::vector<double> &angles)
{
    if (angles.size() < 2)
        return;

    for (size_t i = 1; i < angles.size(); i++)
    {
        double diff = angles[i] - angles[i - 1];
        while (diff > M_PI)
        {
            angles[i] -= 2.0 * M_PI;
            diff = angles[i] - angles[i - 1];
        }
        while (diff < -M_PI)
        {
            angles[i] += 2.0 * M_PI;
            diff = angles[i] - angles[i - 1];
        }
    }
}

/**
 * @brief 从CSV文件读取轨迹点 (格式: x,y,z,roll,pitch,yaw)
 * @param csv_path CSV文件路径
 * @return 位姿数组，如果读取失败返回空数组
 */
std::vector<geometry_msgs::msg::Pose> loadTrajectoryFromCSV(
    const std::string &csv_path,
    rclcpp::Node::SharedPtr node)
{
    std::vector<geometry_msgs::msg::Pose> poses;
    std::ifstream file(csv_path);

    if (!file.is_open())
    {
        RCLCPP_ERROR(node->get_logger(), "无法打开CSV文件: %s", csv_path.c_str());
        return poses;
    }

    // 临时存储所有轨迹点的RPY值
    std::vector<double> roll_values, pitch_values, yaw_values;
    std::vector<std::array<double, 3>> positions; // x, y, z

    std::string line;
    int line_count = 0;
    while (std::getline(file, line))
    {
        line_count++;
        std::stringstream ss(line);
        std::string item;
        std::vector<double> values;

        // 解析逗号分隔的值
        while (std::getline(ss, item, ','))
        {
            try
            {
                values.push_back(std::stod(item));
            }
            catch (const std::exception &e)
            {
                RCLCPP_WARN(node->get_logger(), "第%d行解析错误: %s", line_count, e.what());
                break;
            }
        }

        // 检查是否有完整的6个值 (x, y, z, roll, pitch, yaw)
        if (values.size() >= 6)
        {
            // CSV中位置单位是mm，转换为m
            positions.push_back({values[0] / 1000.0, values[1] / 1000.0, values[2] / 1000.0});

            // CSV中RPY单位已经是弧度，暂存
            roll_values.push_back(values[3]);
            pitch_values.push_back(values[4]);
            yaw_values.push_back(values[5]);
        }
        else if (values.size() >= 3)
        {
            // 兼容只有xyz的旧格式
            positions.push_back({values[0] / 1000.0, values[1] / 1000.0, values[2] / 1000.0});

            // 使用默认姿态：末端竖直向下
            roll_values.push_back(M_PI);
            pitch_values.push_back(0.0);
            yaw_values.push_back(0.0);

            RCLCPP_WARN(node->get_logger(), "第%d行缺少RPY数据，使用默认姿态", line_count);
        }
        else
        {
            RCLCPP_WARN(node->get_logger(), "第%d行数据格式不正确 (至少需要3个值)", line_count);
        }
    }
    file.close();

    if (positions.empty())
    {
        RCLCPP_ERROR(node->get_logger(), "未能从CSV读取任何有效数据点");
        return poses;
    }

    // 对RPY角度进行unwrap处理，消除周期性跳变
    RCLCPP_INFO(node->get_logger(), "对RPY角度进行连续化处理（unwrap）...");
    unwrapAngles(roll_values);
    unwrapAngles(pitch_values);
    unwrapAngles(yaw_values);

    // 统计角度变化
    double max_roll_change = 0.0, max_pitch_change = 0.0, max_yaw_change = 0.0;
    for (size_t i = 1; i < roll_values.size(); i++)
    {
        max_roll_change = std::max(max_roll_change, std::abs(roll_values[i] - roll_values[i - 1]));
        max_pitch_change = std::max(max_pitch_change, std::abs(pitch_values[i] - pitch_values[i - 1]));
        max_yaw_change = std::max(max_yaw_change, std::abs(yaw_values[i] - yaw_values[i - 1]));
    }

    RCLCPP_INFO(node->get_logger(), "  最大角度变化 - Roll: %.2f°, Pitch: %.2f°, Yaw: %.2f°",
                max_roll_change * 180.0 / M_PI,
                max_pitch_change * 180.0 / M_PI,
                max_yaw_change * 180.0 / M_PI);

    // 构建位姿数组
    for (size_t i = 0; i < positions.size(); i++)
    {
        geometry_msgs::msg::Pose pose;

        pose.position.x = positions[i][0];
        pose.position.y = positions[i][1];
        pose.position.z = positions[i][2];

        // 将unwrap后的RPY转换为四元数
        tf2::Quaternion q;
        q.setRPY(roll_values[i], pitch_values[i], yaw_values[i]);
        pose.orientation = tf2::toMsg(q);

        poses.push_back(pose);
    }

    RCLCPP_INFO(node->get_logger(), "✓ 成功从CSV加载 %zu 个轨迹点（包含完整位姿）", poses.size());
    return poses;
}

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    // 创建节点与MoveGroup
    auto node = std::make_shared<rclcpp::Node>("trajectory_following_node");
    auto move_group = std::make_shared<MoveGroupInterface>(node, "manipulator");

    // executor负责spin
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spin_thread([&executor]()
                            { executor.spin(); });

    // 读取CSV
    std::string csv_path = "/home/xuhongwei/AUBO_i10/trajectory/trajectory_radians.csv";
    RCLCPP_INFO(node->get_logger(), "读取CSV: %s", csv_path.c_str());
    std::vector<geometry_msgs::msg::Pose> waypoints = loadTrajectoryFromCSV(csv_path, node);
    if (waypoints.empty())
    {
        RCLCPP_ERROR(node->get_logger(), "CSV为空，退出");
        executor.cancel();
        if (spin_thread.joinable())
            spin_thread.join();
        rclcpp::shutdown();
        return 1;
    }

    // 移动到首点（使用规划器）
    RCLCPP_INFO(node->get_logger(), "规划移动到起点...");
    move_group->setPoseTarget(waypoints.front());
    moveit::planning_interface::MoveGroupInterface::Plan start_plan;
    auto plan_result = move_group->plan(start_plan);
    if (plan_result != moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_ERROR(node->get_logger(), "起点规划失败");
        executor.cancel();
        if (spin_thread.joinable())
            spin_thread.join();
        rclcpp::shutdown();
        return 1;
    }
    RCLCPP_INFO(node->get_logger(), "执行移动到起点...");
    auto execute_result = move_group->execute(start_plan);
    if (execute_result != moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_ERROR(node->get_logger(), "起点移动执行失败");
        executor.cancel();
        if (spin_thread.joinable())
            spin_thread.join();
        rclcpp::shutdown();
        return 1;
    }
    RCLCPP_INFO(node->get_logger(), "✓ 已到达起点");

    // 规划整条笛卡尔轨迹
    RCLCPP_INFO(node->get_logger(), "开始规划笛卡尔轨迹（共%zu个点）...", waypoints.size());
    moveit_msgs::msg::RobotTrajectory trajectory;
    move_group->setStartStateToCurrentState();
    double fraction = move_group->computeCartesianPath(
        waypoints,
        0.01, // 1cm步长
        0.0,  // 禁用跳跃检测
        trajectory);

    RCLCPP_INFO(node->get_logger(), "笛卡尔规划完成度: %.1f%%", fraction * 100.0);
    if (fraction < 0.95)
    {
        RCLCPP_ERROR(node->get_logger(), "笛卡尔规划不足（需要≥95%%），退出");
        executor.cancel();
        if (spin_thread.joinable())
            spin_thread.join();
        rclcpp::shutdown();
        return 1;
    }

    MoveGroupInterface::Plan cart_plan;
    cart_plan.trajectory_ = trajectory;

    RCLCPP_INFO(node->get_logger(), "执行整条笛卡尔轨迹...");
    auto cart_execute_result = move_group->execute(cart_plan);
    if (cart_execute_result != moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_ERROR(node->get_logger(), "轨迹执行失败");
        executor.cancel();
        if (spin_thread.joinable())
            spin_thread.join();
        rclcpp::shutdown();
        return 1;
    }
    RCLCPP_INFO(node->get_logger(), "✓ 轨迹执行完成");

    executor.cancel();
    if (spin_thread.joinable())
        spin_thread.join();
    rclcpp::shutdown();
    return 0;
}
