/**
 * @file trajectory_following.cpp
 * @brief 笛卡尔空间轨迹跟随节点 - 从CSV文件读取轨迹点，可视化后等待确认执行
 */

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit_visual_tools/moveit_visual_tools.h>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <std_msgs/msg/bool.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include <memory>
#include <thread>
#include <atomic>
#include <cmath>

using moveit::planning_interface::MoveGroupInterface;
namespace rvt = rviz_visual_tools;

/**
 * @brief 重新计算轨迹时间戳和速度以控制执行速度
 * @param trajectory 输入/输出的轨迹消息
 * @param max_joint_speed 最大关节速度 (rad/s)
 * @param node 用于日志输出（可选）
 */
void setManualTrajectoryTiming(
    moveit_msgs::msg::RobotTrajectory &trajectory,
    double max_joint_speed,
    rclcpp::Node::SharedPtr node = nullptr)
{
    if (trajectory.joint_trajectory.points.empty())
        return;

    auto &points = trajectory.joint_trajectory.points;
    size_t num_joints = trajectory.joint_trajectory.joint_names.size();

    // 第一个点：时间为0，速度为0
    points[0].time_from_start = rclcpp::Duration::from_seconds(0.0);
    points[0].velocities.assign(num_joints, 0.0);
    points[0].accelerations.assign(num_joints, 0.0);

    double accumulated_time = 0.0;

    // 为每个点计算时间戳和速度
    for (size_t i = 1; i < points.size(); i++)
    {
        auto &prev_point = points[i - 1];
        auto &curr_point = points[i];

        // 计算每个关节移动距离，找出需要最长时间的关节
        double max_time_needed = 0.0;
        std::vector<double> joint_distances(num_joints);

        for (size_t j = 0; j < num_joints; j++)
        {
            joint_distances[j] = curr_point.positions[j] - prev_point.positions[j];
            double time_needed = std::abs(joint_distances[j]) / max_joint_speed;
            max_time_needed = std::max(max_time_needed, time_needed);
        }

        // 确保最小时间间隔
        max_time_needed = std::max(max_time_needed, 0.02); // 至少20ms

        // 累加时间
        accumulated_time += max_time_needed;
        curr_point.time_from_start = rclcpp::Duration::from_seconds(accumulated_time);

        // 计算每个关节的速度
        curr_point.velocities.resize(num_joints);
        curr_point.accelerations.resize(num_joints);

        for (size_t j = 0; j < num_joints; j++)
        {
            curr_point.velocities[j] = joint_distances[j] / max_time_needed;
            curr_point.accelerations[j] = 0.0; // 匀速运动
        }
    }

    // 最后一个点速度设为0
    if (points.size() > 1)
    {
        points.back().velocities.assign(num_joints, 0.0);
        points.back().accelerations.assign(num_joints, 0.0);
    }

    // 打印总时间信息
    if (node)
    {
        RCLCPP_INFO(node->get_logger(), "  轨迹点数: %zu, 总时间: %.1f秒 (%.1f分钟)",
                    points.size(), accumulated_time, accumulated_time / 60.0);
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

        // 检查是否至少有3个值 (x, y, z)，忽略姿态
        if (values.size() >= 3)
        {
            geometry_msgs::msg::Pose pose;

            // CSV中单位是mm，转换为m
            pose.position.x = values[0] / 1000.0;
            pose.position.y = values[1] / 1000.0;
            pose.position.z = values[2] / 1000.0;

            // 固定姿态：末端竖直向下
            // roll=π, pitch=0, yaw=0 表示末端竖直向下
            tf2::Quaternion q;
            q.setRPY(M_PI, 0.0, 0.0);
            pose.orientation = tf2::toMsg(q);

            poses.push_back(pose);
        }
        else
        {
            RCLCPP_WARN(node->get_logger(), "第%d行数据格式不正确 (至少需要3个值)", line_count);
        }
    }

    file.close();
    RCLCPP_INFO(node->get_logger(), "成功从CSV加载 %zu 个轨迹点", poses.size());
    return poses;
}

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    // 创建节点
    auto node = std::make_shared<rclcpp::Node>("trajectory_following_node");
    RCLCPP_INFO(node->get_logger(), "[步骤1/5] CSV轨迹跟随节点启动...");

    // 创建 MoveGroupInterface (使用配置文件中的默认规划器: TRRT)
    auto move_group = std::make_shared<MoveGroupInterface>(node, "manipulator");

    RCLCPP_INFO(node->get_logger(), "✓ MoveGroup 初始化完成");

    // 创建MoveItVisualTools用于在RViz中显示轨迹
    moveit_visual_tools::MoveItVisualTools visual_tools(
        node, "base_link", "trajectory_visualization",
        move_group->getRobotModel());

    visual_tools.deleteAllMarkers();
    visual_tools.loadRemoteControl(); // 加载RViz面板控制（Next按钮）

    // 创建executor用于非阻塞spin
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spin_thread([&executor]()
                            { executor.spin(); });

    // 步骤2: 从CSV文件加载轨迹
    RCLCPP_INFO(node->get_logger(), "[步骤2/5] 从CSV文件加载轨迹 (仅使用xyz坐标)");
    std::string csv_path = "/home/xuhongwei/AUBO_i10/trajectory/trajectory_radians.csv";
    std::vector<geometry_msgs::msg::Pose> waypoints = loadTrajectoryFromCSV(csv_path, node);

    if (waypoints.empty())
    {
        RCLCPP_ERROR(node->get_logger(), "✗ 未能加载任何轨迹点，退出");
        executor.cancel();
        if (spin_thread.joinable())
            spin_thread.join();
        rclcpp::shutdown();
        return 1;
    }

    RCLCPP_INFO(node->get_logger(), "✓ 加载了 %zu 个轨迹点", waypoints.size());
    RCLCPP_INFO(node->get_logger(), "  首点: [%.3f, %.3f, %.3f]m",
                waypoints.front().position.x,
                waypoints.front().position.y,
                waypoints.front().position.z);
    RCLCPP_INFO(node->get_logger(), "  末点: [%.3f, %.3f, %.3f]m",
                waypoints.back().position.x,
                waypoints.back().position.y,
                waypoints.back().position.z);

    // 在RViz中显示轨迹路径点
    visual_tools.publishPath(waypoints, rvt::LIME_GREEN, rvt::SMALL);
    visual_tools.trigger();
    std::this_thread::sleep_for(std::chrono::seconds(2));

    // 步骤3: 移动到轨迹起点（使用笛卡尔路径规划）
    RCLCPP_INFO(node->get_logger(), "[步骤3/5] 移动到轨迹起点");

    // 获取当前末端执行器位姿
    geometry_msgs::msg::PoseStamped current_pose_stamped = move_group->getCurrentPose();
    geometry_msgs::msg::Pose current_pose = current_pose_stamped.pose;

    RCLCPP_INFO(node->get_logger(), "当前位姿: [%.3f, %.3f, %.3f]m",
                current_pose.position.x, current_pose.position.y, current_pose.position.z);
    RCLCPP_INFO(node->get_logger(), "目标位姿: [%.3f, %.3f, %.3f]m",
                waypoints[0].position.x, waypoints[0].position.y, waypoints[0].position.z);

    // 创建从当前位姿到起点的笛卡尔路径
    std::vector<geometry_msgs::msg::Pose> approach_waypoints;
    approach_waypoints.push_back(current_pose);
    approach_waypoints.push_back(waypoints[0]);

    // 使用笛卡尔路径规划
    moveit_msgs::msg::RobotTrajectory approach_trajectory;
    move_group->setStartStateToCurrentState();

    double fraction = move_group->computeCartesianPath(
        approach_waypoints,
        0.01, // 1cm步长
        0.0,  // 禁用跳跃检测
        approach_trajectory);

    if (fraction < 0.99)
    {
        RCLCPP_ERROR(node->get_logger(), "✗ 笛卡尔路径规划失败 (完成度: %.1f%%)，退出", fraction * 100.0);
        executor.cancel();
        if (spin_thread.joinable())
            spin_thread.join();
        rclcpp::shutdown();
        return 1;
    }

    // 笛卡尔路径规划成功
    RCLCPP_INFO(node->get_logger(), "✓ 笛卡尔路径规划成功 (完成度: %.1f%%)", fraction * 100.0);

    // 使用手动时间戳计算，关节速度0.1 rad/s（非常慢）
    // 最大关节速度约3.15 rad/s，0.1意味着约3%的速度
    double joint_speed = 0.1; // rad/s - 关节速度
    setManualTrajectoryTiming(approach_trajectory, joint_speed, node);
    RCLCPP_INFO(node->get_logger(), "✓ 应用手动时间戳计算（关节速度: %.2f rad/s）", joint_speed);

    // 将轨迹转换为Plan格式
    MoveGroupInterface::Plan start_plan;
    start_plan.trajectory_ = approach_trajectory;

    // 在RViz中显示起点移动轨迹
    visual_tools.publishTrajectoryLine(start_plan.trajectory_,
                                       move_group->getCurrentState()->getJointModelGroup("manipulator"));
    visual_tools.trigger();

    RCLCPP_INFO(node->get_logger(), "按RViz中的 'Next' 按钮执行移动到起点...");
    visual_tools.prompt("按 Next 移动到轨迹起点");

    move_group->execute(start_plan);
    RCLCPP_INFO(node->get_logger(), "✓ 已到达轨迹起点");

    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 步骤4: 规划笛卡尔轨迹
    RCLCPP_INFO(node->get_logger(), "[步骤4/5] 规划CSV轨迹 (共%zu个点)", waypoints.size());

    moveit_msgs::msg::RobotTrajectory trajectory;

    double eef_step = 0.01; // 10mm步长
    double jump_threshold = 0.0;

    double trajectory_fraction = move_group->computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory);
    RCLCPP_INFO(node->get_logger(), "笛卡尔路径规划完成度: %.1f%%", trajectory_fraction * 100.0);

    if (trajectory_fraction > 0.95) // 允许95%以上即可
    {
        // 使用手动时间戳计算，关节速度0.1 rad/s（非常慢）
        // 最大关节速度约3.15 rad/s，0.1意味着约3%的速度
        double joint_speed = 0.1; // rad/s - 关节速度
        setManualTrajectoryTiming(trajectory, joint_speed, node);
        RCLCPP_INFO(node->get_logger(), "✓ 应用手动时间戳计算（关节速度: %.2f rad/s）", joint_speed);

        // 将轨迹转换为Plan格式
        MoveGroupInterface::Plan plan;
        plan.trajectory_ = trajectory;

        // 在RViz中显示规划的轨迹（包含动画）
        RCLCPP_INFO(node->get_logger(), "在RViz中显示规划轨迹...");
        visual_tools.deleteAllMarkers();
        visual_tools.publishTrajectoryLine(plan.trajectory_,
                                           move_group->getCurrentState()->getJointModelGroup("manipulator"));
        visual_tools.trigger();

        std::this_thread::sleep_for(std::chrono::seconds(2));

        // 步骤5: 等待用户确认后执行
        RCLCPP_INFO(node->get_logger(), "[步骤5/5] 等待确认执行");
        RCLCPP_INFO(node->get_logger(), "═══════════════════════════════════════");
        RCLCPP_INFO(node->get_logger(), "  轨迹已在RViz中显示");
        RCLCPP_INFO(node->get_logger(), "  按RViz面板中的 'Next' 按钮开始执行");
        RCLCPP_INFO(node->get_logger(), "═══════════════════════════════════════");

        visual_tools.prompt("确认执行轨迹请按 Next");

        RCLCPP_INFO(node->get_logger(), "开始执行轨迹...");
        auto result = move_group->execute(plan);

        if (result == moveit::core::MoveItErrorCode::SUCCESS)
        {
            RCLCPP_INFO(node->get_logger(), "✓ CSV轨迹执行完成！");
            visual_tools.publishText(Eigen::Isometry3d::Identity(), "轨迹执行成功",
                                     rvt::GREEN, rvt::XLARGE);
            visual_tools.trigger();
        }
        else
        {
            RCLCPP_ERROR(node->get_logger(), "✗ 轨迹执行失败");
            visual_tools.publishText(Eigen::Isometry3d::Identity(), "轨迹执行失败",
                                     rvt::RED, rvt::XLARGE);
            visual_tools.trigger();
        }
    }
    else
    {
        RCLCPP_ERROR(node->get_logger(), "✗ 笛卡尔轨迹规划不完整 (%.1f%%)，无法执行", trajectory_fraction * 100.0);
        visual_tools.publishText(Eigen::Isometry3d::Identity(),
                                 "轨迹规划失败: " + std::to_string(trajectory_fraction * 100.0) + "%",
                                 rvt::RED, rvt::XLARGE);
        visual_tools.trigger();
    }

    RCLCPP_INFO(node->get_logger(), "CSV轨迹跟随任务完成！");

    // 正确关闭
    executor.cancel();
    if (spin_thread.joinable())
    {
        spin_thread.join();
    }

    rclcpp::shutdown();
    RCLCPP_INFO(node->get_logger(), "✓ 节点已正常退出");
    return 0;
}
