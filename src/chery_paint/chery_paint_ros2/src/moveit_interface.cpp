/**
 * @file moveit_interface.cpp
 * @brief MoveIt2 接口封装实现
 */

#include "chery_paint_ros2/moveit_interface.hpp"

MoveItInterface::MoveItInterface(rclcpp::Node::SharedPtr node, const std::string &group_name)
    : node_(node), group_name_(group_name)
{
    // 初始化 MoveGroupInterface
    move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(node_, group_name_);

    // 等待CurrentStateMonitor就绪（最多等待5秒）
    auto start_time = std::chrono::steady_clock::now();
    bool state_received = false;
    
    while (!state_received &&
           std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time).count() < 5.0)
    {
        auto state = move_group_->getCurrentState(1.0);
        if (state) {
            state_received = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    if (!state_received)
    {
        RCLCPP_ERROR(node_->get_logger(), "✗ 无法获取机器人状态");
    }

    // 配置避障参数
    configureCollisionAvoidance();

    // 获取当前障碍物（刷新规划场景）
    refreshPlanningScene();
    
    RCLCPP_INFO(node_->get_logger(), "MoveIt接口已初始化，规划组: %s", group_name_.c_str());
}

bool MoveItInterface::moveToJointPosition(
    const std::vector<double> &joint_positions,
    double velocity_scale,
    double acceleration_scale)
{
    if (joint_positions.size() != 6)
    {
        RCLCPP_ERROR(node_->get_logger(), "关节位置数量错误: 期望6个，实际%zu个", joint_positions.size());
        return false;
    }

    // 等待状态更新并刷新当前状态（避免状态偏差）
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    move_group_->setStartStateToCurrentState();

    // 设置速度和加速度缩放因子
    move_group_->setMaxVelocityScalingFactor(velocity_scale);
    move_group_->setMaxAccelerationScalingFactor(acceleration_scale);

    // 设置目标关节位置
    move_group_->setJointValueTarget(joint_positions);

    // 设置规划时间和尝试次数
    move_group_->setPlanningTime(10.0);
    move_group_->setNumPlanningAttempts(10);

    // 执行运动
    auto result = move_group_->move();

    if (result == moveit::core::MoveItErrorCode::SUCCESS)
    {
        return true;
    }
    else
    {
        RCLCPP_ERROR(node_->get_logger(), "✗ 关节运动失败，错误码: %d", result.val);
        return false;
    }
}

double MoveItInterface::computeCartesianPath(
    const std::vector<geometry_msgs::msg::Pose> &waypoints,
    moveit_msgs::msg::RobotTrajectory &trajectory,
    double eef_step,
    double jump_threshold)
{
    if (waypoints.empty())
    {
        RCLCPP_ERROR(node_->get_logger(), "路径点为空");
        return 0.0;
    }

    // 使用当前缓存的状态作为起始状态
    move_group_->setStartStateToCurrentState();

    // 计算笛卡尔路径
    double fraction = move_group_->computeCartesianPath(
        waypoints, eef_step, jump_threshold, trajectory, true);

    return fraction;
}

bool MoveItInterface::executeTrajectory(const moveit_msgs::msg::RobotTrajectory &trajectory)
{
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    plan.trajectory_ = trajectory;

    auto result = move_group_->execute(plan);

    if (result == moveit::core::MoveItErrorCode::SUCCESS)
    {
        return true;
    }
    else
    {
        RCLCPP_ERROR(node_->get_logger(), "✗ 轨迹执行失败，错误码: %d", result.val);
        return false;
    }
}

bool MoveItInterface::planCartesianTrajectoryWithVelocityModulation(
    const std::vector<geometry_msgs::msg::Pose> &waypoints,
    double desired_cart_vel,
    moveit_msgs::msg::RobotTrajectory &trajectory,
    int smooth_window)
{
    // 使用当前缓存的状态作为起始状态
    move_group_->setStartStateToCurrentState();

    double fraction = move_group_->computeCartesianPath(
        waypoints, 0.01, 0.0, trajectory, true);
    
    // 如果规划失败
    if (fraction < 0.9) {
        RCLCPP_ERROR(node_->get_logger(), "笛卡尔路径规划失败，完成度: %.1f%%", fraction * 100.0);
        return false;
    }

    // 转换为 RobotTrajectory 格式
    // 从轨迹第一个点获取关节位置作为起始状态
    robot_trajectory::RobotTrajectory rt(move_group_->getRobotModel(), group_name_);
    moveit::core::RobotState reference_state(move_group_->getRobotModel());
    reference_state.setToDefaultValues();
    if (!trajectory.joint_trajectory.points.empty()) {
        const auto& first_point = trajectory.joint_trajectory.points[0];
        for (size_t i = 0; i < trajectory.joint_trajectory.joint_names.size() && i < first_point.positions.size(); ++i) {
            reference_state.setJointPositions(trajectory.joint_trajectory.joint_names[i], &first_point.positions[i]);
        }
    }
    rt.setRobotTrajectoryMsg(reference_state, trajectory);

    // ============ 恒定笛卡尔速度时间分配 ============
    std::vector<double> cumulative_dist;
    cumulative_dist.push_back(0.0);

    // 获取当前设置的末端执行器链接
    std::string end_effector_link = move_group_->getEndEffectorLink();
    RCLCPP_DEBUG(node_->get_logger(), "使用末端执行器: %s 计算速度", end_effector_link.c_str());

    for (size_t i = 1; i < rt.getWayPointCount(); i++)
    {
        const Eigen::Isometry3d &prev_pose = rt.getWayPoint(i - 1).getGlobalLinkTransform(end_effector_link);
        const Eigen::Isometry3d &curr_pose = rt.getWayPoint(i).getGlobalLinkTransform(end_effector_link);

        double pos_dist = (curr_pose.translation() - prev_pose.translation()).norm();

        Eigen::Matrix3d rot_diff = prev_pose.rotation().transpose() * curr_pose.rotation();
        Eigen::AngleAxisd angle_axis(rot_diff);
        double rot_dist = angle_axis.angle() * 0.05;

        double segment_dist = pos_dist + rot_dist;
        cumulative_dist.push_back(cumulative_dist.back() + segment_dist);
    }

    double total_dist = cumulative_dist.back();

    // 计算曲率
    std::vector<double> curvature;
    curvature.push_back(0.0);

    for (size_t i = 1; i < rt.getWayPointCount() - 1; i++)
    {
        const Eigen::Isometry3d &prev_pose = rt.getWayPoint(i - 1).getGlobalLinkTransform("wrist3_Link");
        const Eigen::Isometry3d &curr_pose = rt.getWayPoint(i).getGlobalLinkTransform("wrist3_Link");
        const Eigen::Isometry3d &next_pose = rt.getWayPoint(i + 1).getGlobalLinkTransform("wrist3_Link");

        Eigen::Vector3d dir1 = (curr_pose.translation() - prev_pose.translation()).normalized();
        Eigen::Vector3d dir2 = (next_pose.translation() - curr_pose.translation()).normalized();

        double dot_product = dir1.dot(dir2);
        dot_product = std::max(-1.0, std::min(1.0, dot_product));
        double angle = std::acos(dot_product);

        curvature.push_back(angle);
    }
    curvature.push_back(0.0);

    // 计算目标速度
    std::vector<double> target_velocities;
    for (size_t i = 0; i < rt.getWayPointCount(); i++)
    {
        double angle = curvature[i];
        double vel_factor = 1.0 - std::pow(angle / M_PI, 0.6);
        vel_factor = std::max(0.0, vel_factor);
        target_velocities.push_back(desired_cart_vel * vel_factor);
    }

    // 平滑速度
    std::vector<double> smoothed_velocities = target_velocities;
    for (size_t i = static_cast<size_t>(smooth_window); i < rt.getWayPointCount() - static_cast<size_t>(smooth_window); i++)
    {
        double sum = 0.0;
        double weight_sum = 0.0;
        for (int j = -smooth_window; j <= smooth_window; j++)
        {
            double weight = std::exp(-0.05 * j * j / (smooth_window * smooth_window));
            sum += target_velocities[i + j] * weight;
            weight_sum += weight;
        }
        smoothed_velocities[i] = sum / weight_sum;
    }

    // 计算时间戳
    std::vector<double> time_stamps;
    time_stamps.push_back(0.0);

    for (size_t i = 1; i < rt.getWayPointCount(); i++)
    {
        double segment_dist = cumulative_dist[i] - cumulative_dist[i - 1];
        double avg_vel = (smoothed_velocities[i - 1] + smoothed_velocities[i]) / 2.0;
        double min_safe_vel = 0.001;
        avg_vel = std::max(min_safe_vel, avg_vel);

        double segment_time = segment_dist / avg_vel;
        time_stamps.push_back(time_stamps.back() + segment_time);
        rt.setWayPointDurationFromPrevious(i, segment_time);
    }

    // 统计
    double max_vel = *std::max_element(smoothed_velocities.begin(), smoothed_velocities.end());
    double avg_vel = std::accumulate(smoothed_velocities.begin(), smoothed_velocities.end(), 0.0) / smoothed_velocities.size();

    int significant_turns = 0;
    for (double angle : curvature)
    {
        if (angle > 15.0 * M_PI / 180.0)
        {
            significant_turns++;
        }
    }

    RCLCPP_INFO(node_->get_logger(), "✓ 轨迹规划完成 (%.2fs, %zu点, %.3fm/s)", 
                rt.getDuration(), rt.getWayPointCount(), avg_vel);

    rt.getRobotTrajectoryMsg(trajectory);
    const moveit::core::JointModelGroup *jmg = rt.getGroup();
    size_t joint_count = jmg->getVariableCount();

    for (size_t i = 0; i < rt.getWayPointCount(); i++)
    {
        moveit::core::RobotStatePtr state = rt.getWayPointPtr(i);

        if (i == 0 || i == rt.getWayPointCount() - 1)
        {
            std::vector<double> zero_vel(joint_count, 0.0);
            state->setVariableVelocities(jmg->getVariableNames(), zero_vel);
            state->setVariableAccelerations(jmg->getVariableNames(), zero_vel);
        }
        else
        {
            moveit::core::RobotStatePtr prev_state = rt.getWayPointPtr(i - 1);
            moveit::core::RobotStatePtr next_state = rt.getWayPointPtr(i + 1);

            double dt_prev = rt.getWayPointDurationFromPrevious(i);
            double dt_next = rt.getWayPointDurationFromPrevious(i + 1);
            double dt_total = dt_prev + dt_next;

            std::vector<double> velocities(joint_count);
            std::vector<double> accelerations(joint_count);

            for (size_t j = 0; j < joint_count; j++)
            {
                const std::string &joint_name = jmg->getVariableNames()[j];

                double pos_prev = prev_state->getVariablePosition(joint_name);
                double pos_curr = state->getVariablePosition(joint_name);
                double pos_next = next_state->getVariablePosition(joint_name);

                velocities[j] = (pos_next - pos_prev) / dt_total;

                double vel_prev = (pos_curr - pos_prev) / dt_prev;
                double vel_next = (pos_next - pos_curr) / dt_next;
                double dt_avg = (dt_prev + dt_next) / 2.0;
                double raw_accel = (vel_next - vel_prev) / dt_avg;

                const double max_accel = 0.1;
                accelerations[j] = std::max(-max_accel, std::min(max_accel, raw_accel));
            }

            state->setVariableVelocities(jmg->getVariableNames(), velocities);
            state->setVariableAccelerations(jmg->getVariableNames(), accelerations);
        }
    }

    rt.getRobotTrajectoryMsg(trajectory);
    return true;
}

geometry_msgs::msg::Pose MoveItInterface::getCurrentPose()
{
    return move_group_->getCurrentPose().pose;
}

void MoveItInterface::updateCurrentState()
{
    // 使用当前缓存的状态作为起始状态
    move_group_->setStartStateToCurrentState();
}

void MoveItInterface::configureCollisionAvoidance()
{
    // 启用碰撞检测
    move_group_->setPlanningTime(10.0);
    move_group_->allowReplanning(true);
    move_group_->setNumPlanningAttempts(10);
    move_group_->setGoalPositionTolerance(0.001);
    move_group_->setGoalOrientationTolerance(0.01);
    move_group_->setGoalJointTolerance(0.05);
    move_group_->setWorkspace(-2.0, -2.0, -2.0, 2.0, 2.0, 2.0);
}

void MoveItInterface::refreshPlanningScene()
{
    // 获取当前场景中的所有障碍物（静默刷新，不输出日志）
    auto known_objects = planning_scene_interface_.getKnownObjectNames();
}
