/**
 * @file trajectory_following.cpp
 * @brief 极简CSV轨迹跟随：读取CSV → 移动到起点 → 直接规划整条笛卡尔路径并执行
 */

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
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

    // 直接使用原始角度，不进行unwrap处理
    RCLCPP_INFO(node->get_logger(), "使用原始欧拉角转换为四元数...");

    // 构建位姿数组
    for (size_t i = 0; i < positions.size(); i++)
    {
        geometry_msgs::msg::Pose pose;

        pose.position.x = positions[i][0];
        pose.position.y = positions[i][1];
        pose.position.z = positions[i][2];

        // 直接将RPY转换为四元数
        tf2::Quaternion q;
        q.setRPY(roll_values[i], pitch_values[i], yaw_values[i]);
        pose.orientation = tf2::toMsg(q);

        poses.push_back(pose);
    }

    RCLCPP_INFO(node->get_logger(), "✓ 成功从 CSV 加载 %zu 个轨迹点", poses.size());
    return poses;
}

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    // 创建节点与MoveGroup
    auto node = std::make_shared<rclcpp::Node>("trajectory_following_node",
                                               rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
    auto move_group = std::make_shared<MoveGroupInterface>(node, "manipulator");

    // 创建PlanningSceneInterface以获取障碍物信息
    moveit::planning_interface::PlanningSceneInterface planning_scene_interface;

    // 获取当前障碍物列表
    auto known_objects = planning_scene_interface.getKnownObjectNames();
    RCLCPP_INFO(node->get_logger(), "检测到 %zu 个障碍物", known_objects.size());
    for (const auto &obj : known_objects)
    {
        RCLCPP_INFO(node->get_logger(), "  - %s", obj.c_str());
    }

    // executor负责spin
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spin_thread([&executor]()
                            { executor.spin(); });

    // 步骤1: 读取CSV轨迹
    std::string csv_path = "/home/xuhongwei/AUBO_i10/trajectory/trajectory_radians_mirror.csv";
    RCLCPP_INFO(node->get_logger(), "[步骤1/5] 读取CSV轨迹: %s", csv_path.c_str());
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

    // 读取关节位姿参数（度转弧度）
    std::vector<double> home_position, pre_paint_position;
    try
    {
        auto home_degrees = node->get_parameter("joint_positions.home").as_double_array();
        auto pre_paint_degrees = node->get_parameter("joint_positions.pre_paint").as_double_array();

        for (auto deg : home_degrees)
        {
            home_position.push_back(deg * M_PI / 180.0);
        }
        for (auto deg : pre_paint_degrees)
        {
            pre_paint_position.push_back(deg * M_PI / 180.0);
        }

        RCLCPP_INFO(node->get_logger(), "✓ 成功加载关节位姿参数");
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR(node->get_logger(), "无法读取关节位姿参数: %s", e.what());
        executor.cancel();
        if (spin_thread.joinable())
            spin_thread.join();
        rclcpp::shutdown();
        return 1;
    }

    // 步骤2: 移动到home位姿
    RCLCPP_INFO(node->get_logger(), "[步骤2/5] 移动到HOME位姿");
    move_group->setJointValueTarget(home_position);
    move_group->move();

    // 步骤3: 移动到pre_paint位姿
    RCLCPP_INFO(node->get_logger(), "[步骤3/5] 移动到PRE_PAINT位姿");
    move_group->setJointValueTarget(pre_paint_position);
    move_group->move();

    // 步骤4: 执行笛卡尔轨迹跟随
    RCLCPP_INFO(node->get_logger(), "[步骤4/5] 执行笛卡尔轨迹跟随");

    // 规划整条笛卡尔轨迹（带碰撞检测）
    RCLCPP_INFO(node->get_logger(), "开始规划笛卡尔轨迹（共%zu个点）...", waypoints.size());
    moveit_msgs::msg::RobotTrajectory trajectory;
    move_group->setStartStateToCurrentState();

    // 使用带碰撞检测的版本：最后两个参数分别是 path_constraints 和 check_collisions
    double fraction = move_group->computeCartesianPath(
        waypoints,
        0.002, // 2mm步长（高精度）
        0.0,   // 禁用跳跃检测
        trajectory,
        true); // 启用碰撞检测！

    RCLCPP_INFO(node->get_logger(), "笛卡尔规划完成度: %.1f%% (已启用碰撞检测)", fraction * 100.0);

    MoveGroupInterface::Plan cart_plan;
    cart_plan.trajectory_ = trajectory;

    // 设置速度和加速度为30%（提高精度）
    move_group->setMaxVelocityScalingFactor(0.3);
    move_group->setMaxAccelerationScalingFactor(0.3);
    RCLCPP_INFO(node->get_logger(), "开始执行轨迹（速度: 30%%, 加速度: 30%%)...");

    move_group->execute(cart_plan);
    RCLCPP_INFO(node->get_logger(), "✓ 轨迹执行完成");

    // 步骤5: 返回home位姿
    RCLCPP_INFO(node->get_logger(), "[步骤5/5] 返回HOME位姿");
    move_group->setJointValueTarget(home_position);
    move_group->move();

    RCLCPP_INFO(node->get_logger(), "\n═══════════════════════════════════════");
    RCLCPP_INFO(node->get_logger(), "  ✓ 所有任务完成！");
    RCLCPP_INFO(node->get_logger(), "═══════════════════════════════════════");

    executor.cancel();
    if (spin_thread.joinable())
        spin_thread.join();
    rclcpp::shutdown();
    return 0;
}
