/**
 * @file trajectory_following_with_analysis.cpp
 * @brief 轨迹跟随 + 数据记录：记录位置(xyz)和姿态(rpy)的期望值与实际值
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
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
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

// 数据点：实际位置+姿态
struct DataPoint
{
    double timestamp;
    double x, y, z;
    double roll, pitch, yaw;
};

// 数据记录器
class DataRecorder
{
public:
    DataRecorder(rclcpp::Node::SharedPtr node) : node_(node), recording_(false)
    {
        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    }

    void start()
    {
        recording_ = true;
        start_time_ = node_->now();
        data_points_.clear();
    }

    void stop() { recording_ = false; }

    void recordActualPose()
    {
        if (!recording_)
            return;

        try
        {
            auto transform = tf_buffer_->lookupTransform(
                "base_link", "ee_link", tf2::TimePointZero);

            DataPoint point;
            point.timestamp = (node_->now() - start_time_).seconds();

            // 位置
            point.x = transform.transform.translation.x;
            point.y = transform.transform.translation.y;
            point.z = transform.transform.translation.z;

            // 姿态：四元数转RPY
            tf2::Quaternion q(
                transform.transform.rotation.x,
                transform.transform.rotation.y,
                transform.transform.rotation.z,
                transform.transform.rotation.w);
            tf2::Matrix3x3 m(q);
            m.getRPY(point.roll, point.pitch, point.yaw);

            data_points_.push_back(point);
        }
        catch (tf2::TransformException &ex)
        {
        }
    }

    void saveToCSV(const std::string &filename)
    {
        std::ofstream file(filename);
        if (!file.is_open())
        {
            RCLCPP_ERROR(node_->get_logger(), "无法创建文件: %s", filename.c_str());
            return;
        }

        // 表头
        file << "timestamp,x,y,z,roll,pitch,yaw\n";

        // 数据
        for (const auto &p : data_points_)
        {
            file << p.timestamp << ","
                 << p.x << "," << p.y << "," << p.z << ","
                 << p.roll << "," << p.pitch << "," << p.yaw << "\n";
        }

        file.close();
        RCLCPP_INFO(node_->get_logger(), "✓ 数据已保存: %s (%zu个点)", filename.c_str(), data_points_.size());
    }

private:
    rclcpp::Node::SharedPtr node_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    bool recording_;
    rclcpp::Time start_time_;
    std::vector<DataPoint> data_points_;
};

/**
 * @brief 规划笛卡尔轨迹并应用转弯减速的速度调制
 * @param move_group MoveGroup接口
 * @param waypoints 笛卡尔路径点
 * @param desired_cart_vel 期望的最大笛卡尔速度 (m/s)
 * @param trajectory [输出] 规划好的轨迹消息
 * @param node ROS节点
 * @return true 如果规划成功，false 如果规划失败
 */
bool planCartesianTrajectoryWithVelocityModulation(
    std::shared_ptr<MoveGroupInterface> move_group,
    const std::vector<geometry_msgs::msg::Pose> &waypoints,
    double desired_cart_vel,
    moveit_msgs::msg::RobotTrajectory &trajectory,
    rclcpp::Node::SharedPtr node)
{
    // 规划笛卡尔路径
    RCLCPP_INFO(node->get_logger(), "开始规划笛卡尔轨迹（共%zu个点，最大速度%.3fm/s）...",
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

    // 计算每个点的笛卡尔位置和累积距离
    std::vector<double> cumulative_dist;
    cumulative_dist.push_back(0.0);

    for (size_t i = 1; i < rt.getWayPointCount(); i++)
    {
        const Eigen::Isometry3d &prev_pose = rt.getWayPoint(i - 1).getGlobalLinkTransform("wrist3_Link");
        const Eigen::Isometry3d &curr_pose = rt.getWayPoint(i).getGlobalLinkTransform("wrist3_Link");

        double pos_dist = (curr_pose.translation() - prev_pose.translation()).norm();
        Eigen::Matrix3d rot_diff = prev_pose.rotation().transpose() * curr_pose.rotation();
        Eigen::AngleAxisd angle_axis(rot_diff);
        double rot_dist = angle_axis.angle() * 0.05;

        double segment_dist = pos_dist + rot_dist;
        cumulative_dist.push_back(cumulative_dist.back() + segment_dist);
    }

    double total_dist = cumulative_dist.back();
    double total_time = total_dist / desired_cart_vel;

    RCLCPP_INFO(node->get_logger(), "笛卡尔总距离: %.3fm, 最大速度: %.3fm/s",
                total_dist, desired_cart_vel);

    // 步骤1：计算转弯角度（方向变化）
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

    // 步骤2：根据转弯角度计算目标速度
    std::vector<double> target_velocities;

    for (size_t i = 0; i < rt.getWayPointCount(); i++)
    {
        double angle = curvature[i];
        double vel_factor = 1.0 - std::pow(angle / M_PI, 0.6);
        vel_factor = std::max(0.0, vel_factor);

        target_velocities.push_back(desired_cart_vel * vel_factor);
    }

    // 步骤3：高斯平滑
    int smooth_window = 40;
    std::vector<double> smoothed_velocities = target_velocities;

    for (size_t i = smooth_window; i < rt.getWayPointCount() - smooth_window; i++)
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

    // 步骤4：根据速度曲线重新计算时间戳
    std::vector<double> time_stamps;
    time_stamps.push_back(0.0);

    for (size_t i = 1; i < rt.getWayPointCount(); i++)
    {
        double segment_dist = cumulative_dist[i] - cumulative_dist[i - 1];
        double avg_vel = (smoothed_velocities[i - 1] + smoothed_velocities[i]) / 2.0;
        double min_safe_vel = 0.001;
        avg_vel = std::max(min_safe_vel, avg_vel);

        double segment_time = segment_dist / avg_vel;
        double t = time_stamps.back() + segment_time;

        time_stamps.push_back(t);
        rt.setWayPointDurationFromPrevious(i, segment_time);
    }

    // 统计信息
    double max_vel = *std::max_element(smoothed_velocities.begin(), smoothed_velocities.end());
    double min_vel = *std::min_element(smoothed_velocities.begin(), smoothed_velocities.end());
    double avg_vel = std::accumulate(smoothed_velocities.begin(), smoothed_velocities.end(), 0.0) / smoothed_velocities.size();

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

    // 重新计算速度和加速度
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

                const double max_accel = 0.5;
                accelerations[j] = std::max(-max_accel, std::min(max_accel, raw_accel));
            }

            state->setVariableVelocities(jmg->getVariableNames(), velocities);
            state->setVariableAccelerations(jmg->getVariableNames(), accelerations);
        }
    }

    RCLCPP_INFO(node->get_logger(), "✓ 平滑变速轨迹规划完成，时长: %.2f秒", rt.getDuration());
    RCLCPP_INFO(node->get_logger(), "  加速度限制: ±%.1f rad/s²", 0.5);

    // 转换回消息格式
    rt.getRobotTrajectoryMsg(trajectory);

    return true;
}

// CSV加载（复制自trajectory_following.cpp）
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

    std::vector<double> roll_values, pitch_values, yaw_values;
    std::vector<std::array<double, 3>> positions;

    std::string line;
    int line_count = 0;
    while (std::getline(file, line))
    {
        line_count++;
        std::stringstream ss(line);
        std::string item;
        std::vector<double> values;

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

        if (values.size() >= 6)
        {
            positions.push_back({values[0] / 1000.0, values[1] / 1000.0, values[2] / 1000.0});
            roll_values.push_back(values[3]);
            pitch_values.push_back(values[4]);
            yaw_values.push_back(values[5]);
        }
        else if (values.size() >= 3)
        {
            positions.push_back({values[0] / 1000.0, values[1] / 1000.0, values[2] / 1000.0});
            roll_values.push_back(M_PI);
            pitch_values.push_back(0.0);
            yaw_values.push_back(0.0);
        }
    }
    file.close();

    if (positions.empty())
    {
        RCLCPP_ERROR(node->get_logger(), "未能从CSV读取任何有效数据点");
        return poses;
    }

    // 直接使用原始角度，不进行unwrap处理

    for (size_t i = 0; i < positions.size(); i++)
    {
        geometry_msgs::msg::Pose pose;
        pose.position.x = positions[i][0];
        pose.position.y = positions[i][1];
        pose.position.z = positions[i][2];

        tf2::Quaternion q;
        q.setRPY(roll_values[i], pitch_values[i], yaw_values[i]);
        pose.orientation = tf2::toMsg(q);

        poses.push_back(pose);
    }

    RCLCPP_INFO(node->get_logger(), "✓ 成功从CSV加载 %zu 个轨迹点", poses.size());
    return poses;
}

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<rclcpp::Node>("trajectory_following_with_analysis",
                                               rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
    auto move_group = std::make_shared<MoveGroupInterface>(node, "manipulator");

    moveit::planning_interface::PlanningSceneInterface planning_scene_interface;

    RCLCPP_INFO(node->get_logger(), "等待planning scene初始化...");
    std::this_thread::sleep_for(std::chrono::seconds(1));

    auto known_objects = planning_scene_interface.getKnownObjectNames();
    RCLCPP_INFO(node->get_logger(), "检测到 %zu 个障碍物", known_objects.size());

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spin_thread([&executor]()
                            { executor.spin(); });

    // 创建数据记录器
    DataRecorder recorder(node);

    // 步骤1: 读取CSV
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

    // 读取关节位姿参数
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

    // 步骤4: 执行笛卡尔轨迹跟随（带数据记录）
    RCLCPP_INFO(node->get_logger(), "[步骤4/5] 执行笛卡尔轨迹跟随");

    // 在轨迹末尾添加退出点（最后一点的z轴+10cm）
    geometry_msgs::msg::Pose exit_pose = waypoints.back();
    exit_pose.position.z += 0.1; // z轴抬高10cm
    waypoints.push_back(exit_pose);
    RCLCPP_INFO(node->get_logger(), "✓ 在轨迹末尾添加退出点（z+10cm，共%zu个点）", waypoints.size());

    // 规划笛卡尔轨迹（期望速度: 0.05 m/s）
    double desired_cart_vel = 0.05;
    moveit_msgs::msg::RobotTrajectory trajectory;

    bool success = planCartesianTrajectoryWithVelocityModulation(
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

    // 执行轨迹（带数据记录）
    MoveGroupInterface::Plan cart_plan;
    cart_plan.trajectory_ = trajectory;

    // 开始记录
    recorder.start();

    // 启动记录线程（50Hz采样）
    std::atomic<bool> keep_recording(true);
    std::thread record_thread([&]()
                              {
        while (keep_recording) {
            recorder.recordActualPose();
            std::this_thread::sleep_for(std::chrono::milliseconds(20)); // 50Hz
        } });

    // 执行轨迹
    RCLCPP_INFO(node->get_logger(), "开始执行轨迹...");
    auto start_time = node->now();
    auto result = move_group->execute(cart_plan);
    auto end_time = node->now();

    // 停止记录
    keep_recording = false;
    if (record_thread.joinable())
        record_thread.join();
    recorder.stop();

    if (result != moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_ERROR(node->get_logger(), "轨迹执行失败");
        executor.cancel();
        if (spin_thread.joinable())
            spin_thread.join();
        rclcpp::shutdown();
        return 1;
    }

    double duration = (end_time - start_time).seconds();
    RCLCPP_INFO(node->get_logger(), "✓ 轨迹执行完成（已到达退出点，耗时: %.2f秒）", duration);

    // 保存实际执行轨迹数据
    std::string output_file = "/home/xuhongwei/AUBO_i10/trajectory/trajectory_actual_" +
                              std::to_string(std::time(nullptr)) + ".csv";
    recorder.saveToCSV(output_file);
    RCLCPP_INFO(node->get_logger(), "✓ 实际轨迹已保存: %s", output_file.c_str());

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
