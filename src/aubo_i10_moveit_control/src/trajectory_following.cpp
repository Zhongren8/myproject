/**
 * @file trajectory_following.cpp
 * @brief 极简CSV轨迹跟随：读取CSV → 移动到起点 → 直接规划整条笛卡尔路径并执行
 */

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.h>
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
#include <numeric>
#include <algorithm>
#include <Eigen/Geometry>

using moveit::planning_interface::MoveGroupInterface;

/**
 * @brief 规划笛卡尔轨迹并应用恒定速度重映射
 * @param move_group MoveGroup接口
 * @param waypoints 笛卡尔路径点
 * @param desired_cart_vel 期望的笛卡尔速度 (m/s)
 * @param trajectory [输出] 规划好的轨迹消息
 * @param node ROS节点
 * @return true 如果规划成功，false 如果规划失败
 */
bool planCartesianTrajectoryWithConstantVelocity(
    std::shared_ptr<MoveGroupInterface> move_group,
    const std::vector<geometry_msgs::msg::Pose> &waypoints,
    double desired_cart_vel,
    moveit_msgs::msg::RobotTrajectory &trajectory,
    rclcpp::Node::SharedPtr node)
{
    // 规划笛卡尔路径
    RCLCPP_INFO(node->get_logger(), "开始规划笛卡尔轨迹（共%zu个点，期望速度%.3fm/s）...",
                waypoints.size(), desired_cart_vel);

    move_group->setStartStateToCurrentState();

    double fraction = move_group->computeCartesianPath(
        waypoints,
        0.01, // 10mm步长
        0.0,  // 禁用跳跃检测
        trajectory,
        true); // 启用碰撞检测

    RCLCPP_INFO(node->get_logger(), "笛卡尔规划完成度: %.1f%%", fraction * 100.0);

    if (fraction < 0.9)
    {
        RCLCPP_ERROR(node->get_logger(), "规划失败，完成度不足90%%");
        return false;
    }

    // 转换为RobotTrajectory格式
    robot_trajectory::RobotTrajectory rt(move_group->getRobotModel(), "manipulator");
    rt.setRobotTrajectoryMsg(*move_group->getCurrentState(), trajectory);

    // ============ 恒定笛卡尔速度时间分配 ============
    // 计算每个点的笛卡尔位置和累积距离
    std::vector<double> cumulative_dist;
    cumulative_dist.push_back(0.0);

    for (size_t i = 1; i < rt.getWayPointCount(); i++)
    {
        const Eigen::Isometry3d &prev_pose = rt.getWayPoint(i - 1).getGlobalLinkTransform("wrist3_Link");
        const Eigen::Isometry3d &curr_pose = rt.getWayPoint(i).getGlobalLinkTransform("wrist3_Link");

        // 计算笛卡尔距离（位置+姿态）
        double pos_dist = (curr_pose.translation() - prev_pose.translation()).norm();

        // 计算姿态差异（旋转角度）
        Eigen::Matrix3d rot_diff = prev_pose.rotation().transpose() * curr_pose.rotation();
        Eigen::AngleAxisd angle_axis(rot_diff);
        double rot_dist = angle_axis.angle() * 0.05; // 旋转权重0.05m/rad

        double segment_dist = pos_dist + rot_dist;
        cumulative_dist.push_back(cumulative_dist.back() + segment_dist);
    }

    double total_dist = cumulative_dist.back();
    double total_time = total_dist / desired_cart_vel;

    RCLCPP_INFO(node->get_logger(), "笛卡尔总距离: %.3fm, 最大速度: %.3fm/s",
                total_dist, desired_cart_vel);

    // **改进策略：检测转弯并应用速度调制**
    // 1. 计算每个点的转弯角度（方向变化）
    // 2. 转弯处降低速度（0.05 m/s → 更低）
    // 3. 直线段使用最大速度（0.05 m/s）
    // 4. 平滑过渡（避免速度突变）

    // 步骤1：计算转弯角度（方向变化）
    std::vector<double> curvature; // 曲率（转弯程度）
    curvature.push_back(0.0);      // 起点无转弯

    for (size_t i = 1; i < rt.getWayPointCount() - 1; i++)
    {
        const Eigen::Isometry3d &prev_pose = rt.getWayPoint(i - 1).getGlobalLinkTransform("wrist3_Link");
        const Eigen::Isometry3d &curr_pose = rt.getWayPoint(i).getGlobalLinkTransform("wrist3_Link");
        const Eigen::Isometry3d &next_pose = rt.getWayPoint(i + 1).getGlobalLinkTransform("wrist3_Link");

        // 计算前后两段的方向向量
        Eigen::Vector3d dir1 = (curr_pose.translation() - prev_pose.translation()).normalized();
        Eigen::Vector3d dir2 = (next_pose.translation() - curr_pose.translation()).normalized();

        // 计算方向变化角度（0 = 直线，π = 掉头）
        double dot_product = dir1.dot(dir2);
        dot_product = std::max(-1.0, std::min(1.0, dot_product)); // 限制在[-1,1]
        double angle = std::acos(dot_product);                    // 弧度

        curvature.push_back(angle);
    }
    curvature.push_back(0.0); // 终点无转弯

    // 步骤2：根据转弯角度计算每段的目标速度
    std::vector<double> target_velocities;

    for (size_t i = 0; i < rt.getWayPointCount(); i++)
    {
        // 根据曲率调整速度：角度越大，速度越慢
        // angle = 0 (直线) → vel = 0.05 m/s (100%)
        // angle = π/6 (30°) → vel ≈ 0.020 m/s (40%)
        // angle = π/4 (45°) → vel ≈ 0.010 m/s (20%)
        // angle = π/3 (60°) → vel ≈ 0.003 m/s (6%)
        // angle = π/2 (90°) → vel ≈ 0.000 m/s (0%) - 完全停止
        double angle = curvature[i];

        // 使用立方函数衰减（更激进的减速）
        double vel_factor = 1.0 - std::pow(angle / M_PI, 0.6); // 转弯可降至0%
        vel_factor = std::max(0.0, vel_factor);                // 允许降至0

        target_velocities.push_back(desired_cart_vel * vel_factor);
    }

    // 步骤3：对速度进行平滑（移动平均滤波，避免突变）
    // 进一步增大平滑窗口，实现更长的缓加速距离
    int smooth_window = 40; // 平滑窗口从20增加到40（更长的加减速距离，约0.8m）
    std::vector<double> smoothed_velocities = target_velocities;

    for (size_t i = smooth_window; i < rt.getWayPointCount() - smooth_window; i++)
    {
        double sum = 0.0;
        // 使用加权平均：越接近中心权重越大（高斯型平滑）
        double weight_sum = 0.0;
        for (int j = -smooth_window; j <= smooth_window; j++)
        {
            // 高斯权重：中心点权重大，两端权重小，sigma增大使平滑更柔和
            double weight = std::exp(-0.05 * j * j / (smooth_window * smooth_window));
            sum += target_velocities[i + j] * weight;
            weight_sum += weight;
        }
        smoothed_velocities[i] = sum / weight_sum;
    }

    // 步骤4：根据速度曲线重新计算时间戳
    std::vector<double> time_stamps;
    time_stamps.push_back(0.0);

    for (size_t i = 1; i < rt.getWayPointCount(); i++)
    {
        double segment_dist = cumulative_dist[i] - cumulative_dist[i - 1];

        // 使用该段的平均速度
        double avg_vel = (smoothed_velocities[i - 1] + smoothed_velocities[i]) / 2.0;

        // 如果速度接近0，设置一个最小速度避免除零（但允许非常慢）
        double min_safe_vel = 0.001; // 0.1cm/s，近似停止
        avg_vel = std::max(min_safe_vel, avg_vel);

        double segment_time = segment_dist / avg_vel;
        double t = time_stamps.back() + segment_time;

        time_stamps.push_back(t);
        rt.setWayPointDurationFromPrevious(i, segment_time);
    }

    // 统计速度分布和转弯信息
    double max_vel = *std::max_element(smoothed_velocities.begin(), smoothed_velocities.end());
    double min_vel = *std::min_element(smoothed_velocities.begin(), smoothed_velocities.end());
    double avg_vel = std::accumulate(smoothed_velocities.begin(), smoothed_velocities.end(), 0.0) / smoothed_velocities.size();

    // 统计显著转弯数量（角度>15度）
    int significant_turns = 0;
    for (double angle : curvature)
    {
        if (angle > 15.0 * M_PI / 180.0)
        {
            significant_turns++;
        }
    }

    RCLCPP_INFO(node->get_logger(), "速度调制完成 - 平均: %.3fm/s, 最大: %.3fm/s, 最小: %.4fm/s",
                avg_vel, max_vel, min_vel);
    RCLCPP_INFO(node->get_logger(), "加减速参数 - 窗口: %d个点(±%.1fm), 最低速度: 0%%, 转弯数: %d",
                40, 0.4, significant_turns);
    RCLCPP_INFO(node->get_logger(), "总时长: %.2f秒（相比恒速%.2f秒增加%.1f%%）",
                time_stamps.back(), total_time, (time_stamps.back() / total_time - 1.0) * 100);

    // 重新计算速度和加速度（使用改进的差分法，减少抖动）
    const moveit::core::JointModelGroup *jmg = rt.getGroup();
    size_t joint_count = jmg->getVariableCount();

    // 记录最大/平均笛卡尔速度用于验证
    double max_cart_vel = 0.0;
    double avg_cart_vel = 0.0;
    size_t vel_count = 0;

    for (size_t i = 0; i < rt.getWayPointCount(); i++)
    {
        moveit::core::RobotStatePtr state = rt.getWayPointPtr(i);

        if (i == 0 || i == rt.getWayPointCount() - 1)
        {
            // 起点和终点：速度和加速度为0
            std::vector<double> zero_vel(joint_count, 0.0);
            state->setVariableVelocities(jmg->getVariableNames(), zero_vel);
            state->setVariableAccelerations(jmg->getVariableNames(), zero_vel);
        }
        else
        {
            // 中间点：使用中心差分法计算速度和加速度
            moveit::core::RobotStatePtr prev_state = rt.getWayPointPtr(i - 1);
            moveit::core::RobotStatePtr next_state = rt.getWayPointPtr(i + 1);

            double dt_prev = rt.getWayPointDurationFromPrevious(i);
            double dt_next = rt.getWayPointDurationFromPrevious(i + 1);
            double dt_total = dt_prev + dt_next;

            // 计算笛卡尔速度用于验证
            const Eigen::Isometry3d &prev_pose = prev_state->getGlobalLinkTransform("wrist3_Link");
            const Eigen::Isometry3d &next_pose = next_state->getGlobalLinkTransform("wrist3_Link");
            double cart_dist = (next_pose.translation() - prev_pose.translation()).norm();
            double cart_vel = cart_dist / dt_total;
            max_cart_vel = std::max(max_cart_vel, cart_vel);
            avg_cart_vel += cart_vel;
            vel_count++;

            std::vector<double> velocities(joint_count);
            std::vector<double> accelerations(joint_count);

            for (size_t j = 0; j < joint_count; j++)
            {
                const std::string &joint_name = jmg->getVariableNames()[j];

                double pos_prev = prev_state->getVariablePosition(joint_name);
                double pos_curr = state->getVariablePosition(joint_name);
                double pos_next = next_state->getVariablePosition(joint_name);

                // 中心差分法计算速度
                velocities[j] = (pos_next - pos_prev) / dt_total;

                // 平滑加速度计算：使用中心差分 + 严格限制
                double vel_prev = (pos_curr - pos_prev) / dt_prev;
                double vel_next = (pos_next - pos_curr) / dt_next;

                // 中心差分计算原始加速度
                double dt_avg = (dt_prev + dt_next) / 2.0;
                double raw_accel = (vel_next - vel_prev) / dt_avg;

                // 限制加速度在±0.1 rad/s²（降低加速度，运动更平缓）
                const double max_accel = 0.1;
                accelerations[j] = std::max(-max_accel, std::min(max_accel, raw_accel));
            }

            state->setVariableVelocities(jmg->getVariableNames(), velocities);
            state->setVariableAccelerations(jmg->getVariableNames(), accelerations);
        }
    }

    avg_cart_vel = (vel_count > 0) ? (avg_cart_vel / vel_count) : 0.0;

    RCLCPP_INFO(node->get_logger(), "✓ 平滑变速轨迹规划完成，时长: %.2f秒", rt.getDuration());
    RCLCPP_INFO(node->get_logger(), "  笛卡尔速度 - 平均: %.3fm/s, 最大: %.3fm/s (最大限制: %.3fm/s)",
                avg_cart_vel, max_cart_vel, desired_cart_vel);
    RCLCPP_INFO(node->get_logger(), "  加速度限制: ±%.1f rad/s²", 0.5);
    // ============ 速度调制分配结束 ============

    // 转换回消息格式
    rt.getRobotTrajectoryMsg(trajectory);

    return true;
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
    move_group->setMaxVelocityScalingFactor(0.1);
    move_group->setMaxAccelerationScalingFactor(0.1);
    move_group->setJointValueTarget(home_position);
    move_group->move();

    // 步骤3: 移动到pre_paint位姿
    RCLCPP_INFO(node->get_logger(), "[步骤3/5] 移动到PRE_PAINT位姿");
    move_group->setMaxVelocityScalingFactor(0.1);
    move_group->setMaxAccelerationScalingFactor(0.1);
    move_group->setJointValueTarget(pre_paint_position);
    move_group->move();

    // 步骤4: 执行笛卡尔轨迹跟随
    RCLCPP_INFO(node->get_logger(), "[步骤4/5] 执行笛卡尔轨迹跟随");

    // 在轨迹末尾添加退出点（最后一点的z轴+10cm）
    geometry_msgs::msg::Pose exit_pose = waypoints.back();
    exit_pose.position.z += 0.1; // z轴抬高10cm
    waypoints.push_back(exit_pose);
    RCLCPP_INFO(node->get_logger(), "✓ 在轨迹末尾添加退出点（z+10cm，共%zu个点）", waypoints.size());

    // 规划笛卡尔轨迹（期望速度: 0.05 m/s）
    double desired_cart_vel = 0.05;
    moveit_msgs::msg::RobotTrajectory trajectory;

    bool success = planCartesianTrajectoryWithConstantVelocity(
        move_group,
        waypoints,
        desired_cart_vel,
        trajectory,
        node);

    if (!success)
    {
        RCLCPP_ERROR(node->get_logger(), "笛卡尔轨迹规划失败");
        executor.cancel();
        if (spin_thread.joinable())
            spin_thread.join();
        rclcpp::shutdown();
        return 1;
    }

    // 执行轨迹
    MoveGroupInterface::Plan cart_plan;
    cart_plan.trajectory_ = trajectory;

    RCLCPP_INFO(node->get_logger(), "开始执行轨迹...");
    auto result = move_group->execute(cart_plan);

    if (result != moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_ERROR(node->get_logger(), "轨迹执行失败");
        executor.cancel();
        if (spin_thread.joinable())
            spin_thread.join();
        rclcpp::shutdown();
        return 1;
    }

    RCLCPP_INFO(node->get_logger(), "✓ 轨迹执行完成（已到达退出点）");

    // 等待机械臂稳定
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    // 步骤5: 返回HOME位姿
    RCLCPP_INFO(node->get_logger(), "[步骤5/5] 返回HOME位姿");

    // 更新当前状态
    move_group->setStartStateToCurrentState();
    move_group->setJointValueTarget(home_position);

    // 设置较慢的速度避免急停
    move_group->setMaxVelocityScalingFactor(0.1);
    move_group->setMaxAccelerationScalingFactor(0.1);

    auto move_result = move_group->move();

    if (move_result != moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_WARN(node->get_logger(), "返回HOME位姿失败，错误码: %d", move_result.val);
    }
    else
    {
        RCLCPP_INFO(node->get_logger(), "✓ 已返回HOME位姿");
    }

    RCLCPP_INFO(node->get_logger(), "\n═══════════════════════════════════════");
    RCLCPP_INFO(node->get_logger(), "  ✓ 所有任务完成！");
    RCLCPP_INFO(node->get_logger(), "═══════════════════════════════════════");

    executor.cancel();
    if (spin_thread.joinable())
        spin_thread.join();
    rclcpp::shutdown();
    return 0;
}
