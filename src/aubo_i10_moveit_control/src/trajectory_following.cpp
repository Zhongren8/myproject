/**
 * @file trajectory_following.cpp
 * @brief 笛卡尔空间轨迹跟随节点 - 让机械臂沿椭圆弧运动
 *
 * 功能说明：
 * 1. 定义一个椭圆弧形状的PoseArray轨迹
 * 2. 使用MoveIt2的computeCartesianPath进行轨迹规划
 * 3. 执行轨迹，让机械臂末端依次经过各个点
 * 4. 完成后返回初始位置
 */

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <cmath>
#include <memory>
#include <thread>

using moveit::planning_interface::MoveGroupInterface;

// 全局变量
std::shared_ptr<rclcpp::Node> node;
std::shared_ptr<MoveGroupInterface> move_group;

/**
 * @brief 生成椭圆弧形状的PoseArray
 *
 * @param center_x 椭圆中心X坐标
 * @param center_y 椭圆中心Y坐标
 * @param center_z 椭圆中心Z坐标
 * @param a 椭圆长半轴（X方向）
 * @param b 椭圆短半轴（Y方向）
 * @param num_points 采样点数量
 * @param start_angle 起始角度（弧度）
 * @param end_angle 结束角度（弧度）
 * @return geometry_msgs::msg::PoseArray
 */
geometry_msgs::msg::PoseArray generateEllipseArc(
    double center_x, double center_y, double center_z,
    double a, double b,
    int num_points,
    double start_angle, double end_angle)
{
    geometry_msgs::msg::PoseArray pose_array;
    pose_array.header.frame_id = "base_link";
    pose_array.header.stamp = node->now();

    // 生成椭圆弧上的点
    double angle_step = (end_angle - start_angle) / (num_points - 1);

    for (int i = 0; i < num_points; ++i)
    {
        double angle = start_angle + i * angle_step;

        geometry_msgs::msg::Pose pose;

        // 椭圆参数方程
        pose.position.x = center_x + a * cos(angle);
        pose.position.y = center_y + b * sin(angle);
        pose.position.z = center_z;

        // 设置姿态：让末端法向始终指向下方（-Z方向）
        // 这里使用固定姿态，也可以根据轨迹切线方向调整
        tf2::Quaternion orientation;
        orientation.setRPY(M_PI, 0, 0); // Roll=180°, Pitch=0, Yaw=0
        pose.orientation = tf2::toMsg(orientation);

        pose_array.poses.push_back(pose);
    }

    RCLCPP_INFO(node->get_logger(), "✓ 生成椭圆弧轨迹: %zu 个点", pose_array.poses.size());
    RCLCPP_INFO(node->get_logger(), "  中心: (%.3f, %.3f, %.3f)", center_x, center_y, center_z);
    RCLCPP_INFO(node->get_logger(), "  长半轴: %.3f m, 短半轴: %.3f m", a, b);
    RCLCPP_INFO(node->get_logger(), "  角度范围: %.1f° ~ %.1f°",
                start_angle * 180.0 / M_PI, end_angle * 180.0 / M_PI);

    return pose_array;
}

/**
 * @brief 执行笛卡尔轨迹
 *
 * @param waypoints 路径点序列
 * @param eef_step 末端步长（米）
 * @param jump_threshold 跳跃阈值
 * @return true 执行成功
 * @return false 执行失败
 */
bool executeCartesianTrajectory(
    const std::vector<geometry_msgs::msg::Pose> &waypoints,
    double eef_step = 0.01,
    double jump_threshold = 0.0)
{
    RCLCPP_INFO(node->get_logger(), "→ 开始笛卡尔轨迹规划 (%zu 个路径点)", waypoints.size());

    // 计算笛卡尔路径
    moveit_msgs::msg::RobotTrajectory trajectory;
    double fraction = move_group->computeCartesianPath(
        waypoints,
        eef_step,       // 末端执行器步长
        jump_threshold, // 跳跃阈值（0表示禁用）
        trajectory);

    RCLCPP_INFO(node->get_logger(), "→ 轨迹规划完成度: %.1f%%", fraction * 100.0);

    // 只有当轨迹完成度接近100%时才执行
    if (fraction > 0.95)
    {
        // 设置速度和加速度缩放因子
        move_group->setMaxVelocityScalingFactor(0.3);     // 30%最大速度
        move_group->setMaxAccelerationScalingFactor(0.3); // 30%最大加速度

        moveit::planning_interface::MoveGroupInterface::Plan plan;
        plan.trajectory_ = trajectory;

        auto result = move_group->execute(plan);

        if (result == moveit::core::MoveItErrorCode::SUCCESS)
        {
            RCLCPP_INFO(node->get_logger(), "✓ 轨迹执行成功");
            return true;
        }
        else
        {
            RCLCPP_ERROR(node->get_logger(), "✗ 轨迹执行失败，错误码: %d", result.val);
            return false;
        }
    }
    else
    {
        RCLCPP_WARN(node->get_logger(), "✗ 轨迹规划不完整 (%.1f%%)，取消执行", fraction * 100.0);
        RCLCPP_WARN(node->get_logger(), "  建议: 增加路径点数量或减小步长");
        return false;
    }
}

/**
 * @brief 移动到指定姿态
 *
 * @param target_pose 目标姿态
 * @return true 成功
 * @return false 失败
 */
bool moveToPose(const geometry_msgs::msg::Pose &target_pose)
{
    move_group->setPoseTarget(target_pose);

    moveit::planning_interface::MoveGroupInterface::Plan plan;
    auto result = move_group->plan(plan);

    if (result == moveit::core::MoveItErrorCode::SUCCESS)
    {
        move_group->execute(plan);
        RCLCPP_INFO(node->get_logger(), "✓ 移动到目标位置成功");
        return true;
    }
    else
    {
        RCLCPP_ERROR(node->get_logger(), "✗ 规划失败");
        return false;
    }
}

/**
 * @brief 保存当前位置
 */
geometry_msgs::msg::Pose getCurrentPose()
{
    return move_group->getCurrentPose().pose;
}

/**
 * @brief 打印位姿信息
 */
void printPose(const geometry_msgs::msg::Pose &pose, const std::string &name)
{
    RCLCPP_INFO(node->get_logger(), "%s: pos=(%.3f, %.3f, %.3f), ori=(%.3f, %.3f, %.3f, %.3f)",
                name.c_str(),
                pose.position.x, pose.position.y, pose.position.z,
                pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w);
}

int main(int argc, char **argv)
{
    // 初始化ROS2
    rclcpp::init(argc, argv);

    // 创建节点
    node = std::make_shared<rclcpp::Node>(
        "trajectory_following_node",
        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

    // 在单独的线程中处理ROS2回调
    std::thread spin_thread([&]()
                            { rclcpp::spin(node); });

    // 创建MoveGroupInterface
    RCLCPP_INFO(node->get_logger(), "========================================");
    RCLCPP_INFO(node->get_logger(), "  笛卡尔空间轨迹跟随演示");
    RCLCPP_INFO(node->get_logger(), "========================================");

    move_group = std::make_shared<MoveGroupInterface>(node, "manipulator");

    // 设置规划参数
    move_group->setPlanningTime(10.0);
    move_group->setNumPlanningAttempts(10);
    move_group->setMaxVelocityScalingFactor(0.3);
    move_group->setMaxAccelerationScalingFactor(0.3);

    RCLCPP_INFO(node->get_logger(), "✓ MoveGroupInterface 初始化完成");
    RCLCPP_INFO(node->get_logger(), "  规划组: %s", move_group->getName().c_str());
    RCLCPP_INFO(node->get_logger(), "  末端执行器: %s", move_group->getEndEffectorLink().c_str());

    std::this_thread::sleep_for(std::chrono::seconds(2));

    // ============================================================
    // 主流程
    // ============================================================

    // 1. 保存初始位置
    RCLCPP_INFO(node->get_logger(), "\n[步骤 1/5] 记录初始位置");
    geometry_msgs::msg::Pose initial_pose = getCurrentPose();
    printPose(initial_pose, "初始位置");
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 2. 生成椭圆弧轨迹
    RCLCPP_INFO(node->get_logger(), "\n[步骤 2/5] 生成椭圆弧轨迹");

    // 椭圆弧参数（在XY平面内，Z固定）
    double center_x = 0.0;         // 椭圆中心X
    double center_y = -0.1;        // 椭圆中心Y
    double center_z = 0.7;         // 椭圆中心Z（固定0.6m）
    double a = 0.20;               // 长半轴 20cm（0.4m直径）
    double b = 0.10;               // 短半轴 10cm
    int num_points = 40;           // 轨迹点数量
    double start_angle = 0.0;      // 起始角度 0°
    double end_angle = M_PI * 2.0; // 结束角度 360°

    // 自定义姿态：末端朝下（Z轴朝下）
    tf2::Quaternion orientation;
    orientation.setRPY(M_PI, 0, 0); // Roll=180°，末端朝下
    geometry_msgs::msg::Quaternion fixed_orientation = tf2::toMsg(orientation);

    // 生成椭圆弧轨迹（在XY平面）
    geometry_msgs::msg::PoseArray ellipse_trajectory;
    ellipse_trajectory.header.frame_id = "base_link";
    ellipse_trajectory.header.stamp = node->now();

    double angle_step = (end_angle - start_angle) / (num_points - 1);
    for (int i = 0; i < num_points; ++i)
    {
        double angle = start_angle + i * angle_step;
        geometry_msgs::msg::Pose pose;

        // 椭圆参数方程（在XY平面）
        pose.position.x = center_x + a * cos(angle);
        pose.position.y = center_y + b * sin(angle);
        pose.position.z = center_z; // Z坐标固定为0.6m

        // 保持末端朝下的姿态
        pose.orientation = fixed_orientation;

        ellipse_trajectory.poses.push_back(pose);
    }

    RCLCPP_INFO(node->get_logger(), "✓ 生成椭圆轨迹: %zu 个点（XY平面，Z=%.2fm）", ellipse_trajectory.poses.size(), center_z);
    RCLCPP_INFO(node->get_logger(), "  中心: (%.3f, %.3f, %.3f)", center_x, center_y, center_z);
    RCLCPP_INFO(node->get_logger(), "  长轴: %.2f m, 短轴: %.2f m", a * 2, b * 2);

    // 3. 移动到轨迹第一个点的上方
    RCLCPP_INFO(node->get_logger(), "\n[步骤 3/5] 移动到轨迹起点上方");
    if (ellipse_trajectory.poses.empty())
    {
        RCLCPP_ERROR(node->get_logger(), "椭圆弧轨迹为空，程序退出");
        rclcpp::shutdown();
        spin_thread.join();
        return -1;
    }

    geometry_msgs::msg::Pose approach_pose = ellipse_trajectory.poses[0];
    approach_pose.position.z += 0.05; // 在第一个点上方5cm（保持姿态不变）
    printPose(approach_pose, "起点上方位置");

    if (!moveToPose(approach_pose))
    {
        RCLCPP_ERROR(node->get_logger(), "移动到起点上方失败");
    }
    else
    {
        RCLCPP_INFO(node->get_logger(), "✓ 已到达起点上方");
    }
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 4. 执行椭圆弧轨迹
    RCLCPP_INFO(node->get_logger(), "\n[步骤 4/5] 执行椭圆弧轨迹跟随");

    // 将PoseArray转换为vector<Pose>用于执行
    std::vector<geometry_msgs::msg::Pose> waypoints(
        ellipse_trajectory.poses.begin(),
        ellipse_trajectory.poses.end());

    // 执行轨迹
    if (!executeCartesianTrajectory(waypoints, 0.01, 0.0))
    {
        RCLCPP_ERROR(node->get_logger(), "椭圆弧轨迹执行失败");
    }
    else
    {
        RCLCPP_INFO(node->get_logger(), "✓ 椭圆弧轨迹执行成功");
    }
    std::this_thread::sleep_for(std::chrono::seconds(2));

    // 5. 返回初始位置
    RCLCPP_INFO(node->get_logger(), "\n[步骤 5/5] 返回初始位置");
    if (!moveToPose(initial_pose))
    {
        RCLCPP_ERROR(node->get_logger(), "返回初始位置失败");
    }
    else
    {
        RCLCPP_INFO(node->get_logger(), "✓ 已返回初始位置");
    }

    RCLCPP_INFO(node->get_logger(), "\n========================================");
    RCLCPP_INFO(node->get_logger(), "  轨迹跟随演示完成！");
    RCLCPP_INFO(node->get_logger(), "========================================\n");

    // 关闭ROS2
    rclcpp::shutdown();
    spin_thread.join();

    return 0;
}
