/**
 * @file trajectory_following_with_analysis.cpp
 * @brief 末端位置轨迹跟踪精度分析节点
 *
 * 功能：
 * 1. 从CSV文件读取末端位置轨迹 (x, y, z, roll, pitch, yaw)
 * 2. 执行轨迹跟踪（暂只使用xyz位置）
 * 3. 实时记录期望位置和实际位置（通过TF）
 * 4. 计算位置误差
 * 5. 导出数据用于精度分析
 */

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit_visual_tools/moveit_visual_tools.h>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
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

// 末端位置数据点 - 只记录xyz位置
struct EndEffectorDataPoint
{
    double timestamp;
    // 期望位置 (米)
    double desired_x, desired_y, desired_z;
    // 实际位置 (米)
    double actual_x, actual_y, actual_z;
    // 位置误差
    double error_x, error_y, error_z;
    double error_distance; // 欧氏距离误差
};

// 轨迹数据记录器 - 使用TF获取实际末端位置
class TrajectoryRecorder
{
public:
    TrajectoryRecorder(rclcpp::Node::SharedPtr node) : node_(node)
    {
        // 创建TF2缓冲区和监听器
        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
        RCLCPP_INFO(node_->get_logger(), "✓ 轨迹记录器初始化完成");
    }

    void startRecording()
    {
        recording_ = true;
        start_time_ = node_->now();
        data_points_.clear();
        RCLCPP_INFO(node_->get_logger(), "开始记录末端位置数据...");
    }

    void stopRecording()
    {
        recording_ = false;
        RCLCPP_INFO(node_->get_logger(), "停止记录，共记录 %zu 个数据点", data_points_.size());
    }

    void recordPoint(double desired_x, double desired_y, double desired_z)
    {
        if (!recording_)
            return;

        EndEffectorDataPoint point;
        point.timestamp = (node_->now() - start_time_).seconds();
        point.desired_x = desired_x;
        point.desired_y = desired_y;
        point.desired_z = desired_z;

        // 获取实际末端位置（从TF）
        try
        {
            auto transform = tf_buffer_->lookupTransform(
                "base_link", "wrist3_Link", tf2::TimePointZero);

            point.actual_x = transform.transform.translation.x;
            point.actual_y = transform.transform.translation.y;
            point.actual_z = transform.transform.translation.z;

            // 计算误差
            point.error_x = point.actual_x - point.desired_x;
            point.error_y = point.actual_y - point.desired_y;
            point.error_z = point.actual_z - point.desired_z;
            point.error_distance = std::sqrt(
                point.error_x * point.error_x +
                point.error_y * point.error_y +
                point.error_z * point.error_z);

            data_points_.push_back(point);
        }
        catch (tf2::TransformException &ex)
        {
            if (data_points_.size() % 50 == 0)
            {
                RCLCPP_WARN(node_->get_logger(), "TF查询失败: %s", ex.what());
            }
        }
    }

    // 只记录实际位置（期望位置后续从CSV插值获取）
    void recordActualPosition()
    {
        if (!recording_)
            return;

        EndEffectorDataPoint point;
        point.timestamp = (node_->now() - start_time_).seconds();

        // 获取实际末端位置（从TF）
        try
        {
            auto transform = tf_buffer_->lookupTransform(
                "base_link", "wrist3_Link", tf2::TimePointZero);

            point.actual_x = transform.transform.translation.x;
            point.actual_y = transform.transform.translation.y;
            point.actual_z = transform.transform.translation.z;

            // 期望位置和误差稍后计算
            point.desired_x = 0.0;
            point.desired_y = 0.0;
            point.desired_z = 0.0;
            point.error_x = 0.0;
            point.error_y = 0.0;
            point.error_z = 0.0;
            point.error_distance = 0.0;

            data_points_.push_back(point);
        }
        catch (tf2::TransformException &ex)
        {
            if (data_points_.size() % 50 == 0)
            {
                RCLCPP_WARN(node_->get_logger(), "TF查询失败: %s", ex.what());
            }
        }
    }

    // 从原始CSV轨迹插值计算期望位置
    void calculateDesiredPositions(const std::vector<geometry_msgs::msg::Pose> &original_waypoints,
                                   double total_duration)
    {
        if (data_points_.empty() || original_waypoints.empty())
        {
            RCLCPP_WARN(node_->get_logger(), "数据点或轨迹点为空，无法计算期望位置");
            return;
        }

        RCLCPP_INFO(node_->get_logger(), "从%zu个原始轨迹点插值计算期望位置...", original_waypoints.size());

        // 为每个记录点插值计算期望位置
        for (auto &point : data_points_)
        {
            // 根据时间戳计算在轨迹中的位置（0.0 - 1.0）
            double progress = point.timestamp / total_duration;
            progress = std::min(1.0, std::max(0.0, progress));

            // 计算插值索引
            double float_index = progress * (original_waypoints.size() - 1);
            size_t index = static_cast<size_t>(float_index);
            double fraction = float_index - index;

            // 边界检查
            if (index >= original_waypoints.size() - 1)
            {
                index = original_waypoints.size() - 2;
                fraction = 1.0;
            }

            // 线性插值
            const auto &p1 = original_waypoints[index].position;
            const auto &p2 = original_waypoints[index + 1].position;

            point.desired_x = p1.x + fraction * (p2.x - p1.x);
            point.desired_y = p1.y + fraction * (p2.y - p1.y);
            point.desired_z = p1.z + fraction * (p2.z - p1.z);

            // 计算误差
            point.error_x = point.actual_x - point.desired_x;
            point.error_y = point.actual_y - point.desired_y;
            point.error_z = point.actual_z - point.desired_z;
            point.error_distance = std::sqrt(
                point.error_x * point.error_x +
                point.error_y * point.error_y +
                point.error_z * point.error_z);
        }

        RCLCPP_INFO(node_->get_logger(), "✓ 期望位置插值计算完成");
    }

    void saveToCSV(const std::string &filename)
    {
        std::ofstream file(filename);
        if (!file.is_open())
        {
            RCLCPP_ERROR(node_->get_logger(), "无法创建文件: %s", filename.c_str());
            return;
        }

        // 写入表头
        file << "timestamp,desired_x,desired_y,desired_z,";
        file << "actual_x,actual_y,actual_z,";
        file << "error_x,error_y,error_z,error_distance\n";

        // 写入数据
        for (const auto &point : data_points_)
        {
            file << point.timestamp << ","
                 << point.desired_x << "," << point.desired_y << "," << point.desired_z << ","
                 << point.actual_x << "," << point.actual_y << "," << point.actual_z << ","
                 << point.error_x << "," << point.error_y << "," << point.error_z << ","
                 << point.error_distance << "\n";
        }

        file.close();
        RCLCPP_INFO(node_->get_logger(), "✓ 数据已保存到: %s", filename.c_str());

        // 打印统计信息
        if (!data_points_.empty())
        {
            double sum_error = 0.0, max_error = 0.0;
            for (const auto &p : data_points_)
            {
                sum_error += p.error_distance;
                max_error = std::max(max_error, p.error_distance);
            }
            double avg_error = sum_error / data_points_.size();

            RCLCPP_INFO(node_->get_logger(), "位置跟踪误差统计:");
            RCLCPP_INFO(node_->get_logger(), "  平均误差: %.4f m (%.2f mm)", avg_error, avg_error * 1000);
            RCLCPP_INFO(node_->get_logger(), "  最大误差: %.4f m (%.2f mm)", max_error, max_error * 1000);
        }
    }

private:
    rclcpp::Node::SharedPtr node_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    bool recording_ = false;
    rclcpp::Time start_time_;
    std::vector<EndEffectorDataPoint> data_points_;
};

/**
 * @brief 从CSV文件读取末端位置轨迹
 * CSV格式: x,y,z,roll,pitch,yaw (x/y/z单位:毫米, r/p/y单位:弧度)
 * 暂时只使用xyz位置
 */
std::vector<geometry_msgs::msg::Pose> loadTrajectoryFromCSV(
    const std::string &csv_path,
    rclcpp::Node::SharedPtr node)
{
    std::vector<geometry_msgs::msg::Pose> poses;
    std::ifstream file(csv_path);

    if (!file.is_open())
    {
        RCLCPP_ERROR(node->get_logger(), "✗ 无法打开CSV文件: %s", csv_path.c_str());
        return poses;
    }

    std::string line;
    int line_num = 0;

    while (std::getline(file, line))
    {
        line_num++;

        // 跳过空行和注释
        if (line.empty() || line[0] == '#')
            continue;

        std::stringstream ss(line);
        std::string cell;
        std::vector<double> values;

        while (std::getline(ss, cell, ','))
        {
            try
            {
                values.push_back(std::stod(cell));
            }
            catch (const std::exception &e)
            {
                RCLCPP_WARN(node->get_logger(), "第%d行解析失败: %s", line_num, e.what());
                values.clear();
                break;
            }
        }

        // CSV格式：x,y,z,roll,pitch,yaw，至少需要6个值
        if (values.size() >= 6)
        {
            geometry_msgs::msg::Pose pose;

            // 位置（CSV中单位是毫米，转换为米）
            pose.position.x = values[0] / 1000.0;
            pose.position.y = values[1] / 1000.0;
            pose.position.z = values[2] / 1000.0;

            // 固定姿态：末端竖直向下（不使用CSV中的姿态角）
            // roll=π, pitch=0, yaw=0 表示末端竖直向下
            tf2::Quaternion q;
            q.setRPY(M_PI, 0.0, 0.0);
            pose.orientation = tf2::toMsg(q);

            poses.push_back(pose);
        }
        else if (values.size() >= 3)
        {
            // 兼容只有xyz的旧格式
            geometry_msgs::msg::Pose pose;
            // CSV中单位是毫米，转换为米
            pose.position.x = values[0] / 1000.0;
            pose.position.y = values[1] / 1000.0;
            pose.position.z = values[2] / 1000.0;

            // 默认姿态：竖直向下
            tf2::Quaternion q;
            q.setRPY(M_PI, 0.0, 0.0);
            pose.orientation = tf2::toMsg(q);

            poses.push_back(pose);
        }
    }

    file.close();
    RCLCPP_INFO(node->get_logger(), "✓ 从CSV加载了 %zu 个末端位置", poses.size());

    return poses;
}

/**
 * @brief 重新计算轨迹时间戳以控制执行速度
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

    // 第一个点
    points[0].time_from_start = rclcpp::Duration::from_seconds(0.0);
    points[0].velocities.assign(num_joints, 0.0);
    points[0].accelerations.assign(num_joints, 0.0);

    double accumulated_time = 0.0;

    // 后续点
    for (size_t i = 1; i < points.size(); i++)
    {
        auto &prev_point = points[i - 1];
        auto &curr_point = points[i];

        double max_time_needed = 0.0;
        std::vector<double> joint_distances(num_joints);

        for (size_t j = 0; j < num_joints; j++)
        {
            joint_distances[j] = curr_point.positions[j] - prev_point.positions[j];
            double time_needed = std::abs(joint_distances[j]) / max_joint_speed;
            max_time_needed = std::max(max_time_needed, time_needed);
        }

        max_time_needed = std::max(max_time_needed, 0.02);
        accumulated_time += max_time_needed;
        curr_point.time_from_start = rclcpp::Duration::from_seconds(accumulated_time);

        curr_point.velocities.resize(num_joints);
        curr_point.accelerations.resize(num_joints);

        for (size_t j = 0; j < num_joints; j++)
        {
            curr_point.velocities[j] = joint_distances[j] / max_time_needed;
            curr_point.accelerations[j] = 0.0;
        }
    }

    // 最后一点速度为0
    if (points.size() > 1)
    {
        points.back().velocities.assign(num_joints, 0.0);
        points.back().accelerations.assign(num_joints, 0.0);
    }

    if (node)
    {
        RCLCPP_INFO(node->get_logger(), "  轨迹点数: %zu, 总时间: %.1f秒 (%.1f分钟)",
                    points.size(), accumulated_time, accumulated_time / 60.0);
    }
}

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("trajectory_following_with_analysis");

    // 创建executor用于非阻塞spin
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spin_thread([&executor]()
                            { executor.spin(); });

    // 创建MoveGroupInterface
    auto move_group = std::make_shared<MoveGroupInterface>(node, "manipulator");
    move_group->setPlanningTime(10.0);
    move_group->setNumPlanningAttempts(10);

    RCLCPP_INFO(node->get_logger(), "========================================");
    RCLCPP_INFO(node->get_logger(), "末端位置轨迹跟踪精度分析");
    RCLCPP_INFO(node->get_logger(), "========================================");
    RCLCPP_INFO(node->get_logger(), "规划组: %s", move_group->getName().c_str());
    RCLCPP_INFO(node->get_logger(), "参考坐标系: %s", move_group->getPlanningFrame().c_str());
    RCLCPP_INFO(node->get_logger(), "末端坐标系: %s", move_group->getEndEffectorLink().c_str());

    // 创建MoveItVisualTools用于在RViz中可视化和交互控制
    moveit_visual_tools::MoveItVisualTools visual_tools(
        node, "base_link", "trajectory_analysis_visualization",
        move_group->getRobotModel());

    visual_tools.deleteAllMarkers();
    visual_tools.loadRemoteControl(); // 加载RViz面板控制（Next按钮）
    RCLCPP_INFO(node->get_logger(), "✓ RViz可视化工具已加载");

    // 创建轨迹记录器
    auto recorder = std::make_shared<TrajectoryRecorder>(node);

    // 加载CSV轨迹
    std::string csv_path = "/home/xuhongwei/AUBO_i10/trajectory/trajectory_radians.csv";
    RCLCPP_INFO(node->get_logger(), "\n[步骤1/5] 加载轨迹文件: %s", csv_path.c_str());

    auto waypoints = loadTrajectoryFromCSV(csv_path, node);
    if (waypoints.empty())
    {
        RCLCPP_ERROR(node->get_logger(), "✗ 轨迹为空，退出");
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
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 移动到起始点
    RCLCPP_INFO(node->get_logger(), "\n[步骤2/5] 移动到轨迹起始点");

    // 获取当前位姿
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

    moveit_msgs::msg::RobotTrajectory approach_trajectory;
    move_group->setStartStateToCurrentState();

    double fraction = move_group->computeCartesianPath(
        approach_waypoints, 0.01, 0.0, approach_trajectory);

    if (fraction < 0.99)
    {
        RCLCPP_ERROR(node->get_logger(), "✗ 笛卡尔路径规划失败 (完成度: %.1f%%)", fraction * 100.0);
        executor.cancel();
        if (spin_thread.joinable())
            spin_thread.join();
        rclcpp::shutdown();
        return 1;
    }

    RCLCPP_INFO(node->get_logger(), "✓ 笛卡尔路径规划成功 (完成度: %.1f%%)", fraction * 100.0);

    double max_joint_speed = 0.1; // rad/s
    setManualTrajectoryTiming(approach_trajectory, max_joint_speed, node);

    MoveGroupInterface::Plan start_plan;
    start_plan.trajectory_ = approach_trajectory;

    // 在RViz中显示起点移动轨迹
    visual_tools.publishTrajectoryLine(start_plan.trajectory_,
                                       move_group->getCurrentState()->getJointModelGroup("manipulator"));
    visual_tools.trigger();

    RCLCPP_INFO(node->get_logger(), "按RViz中的 'Next' 按钮移动到起点...");
    visual_tools.prompt("按 Next 移动到轨迹起点");

    move_group->execute(start_plan);
    RCLCPP_INFO(node->get_logger(), "✓ 已到达起始点");
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 规划笛卡尔路径
    RCLCPP_INFO(node->get_logger(), "\n[步骤3/5] 规划笛卡尔轨迹 (共%zu个点)", waypoints.size());
    moveit_msgs::msg::RobotTrajectory trajectory;
    const double eef_step = 0.01; // 10mm步长
    const double jump_threshold = 0.0;

    double trajectory_fraction = move_group->computeCartesianPath(
        waypoints, eef_step, jump_threshold, trajectory);

    RCLCPP_INFO(node->get_logger(), "✓ 笛卡尔路径规划完成: %.2f%%", trajectory_fraction * 100.0);

    if (trajectory_fraction < 0.95)
    {
        RCLCPP_ERROR(node->get_logger(), "✗ 笛卡尔轨迹规划不完整 (%.1f%%)，无法执行", trajectory_fraction * 100.0);
        visual_tools.publishText(Eigen::Isometry3d::Identity(),
                                 "轨迹规划失败: " + std::to_string(trajectory_fraction * 100.0) + "%",
                                 rvt::RED, rvt::XLARGE);
        visual_tools.trigger();
        executor.cancel();
        if (spin_thread.joinable())
            spin_thread.join();
        rclcpp::shutdown();
        return 1;
    }

    // 设置轨迹速度
    RCLCPP_INFO(node->get_logger(), "\n[步骤4/5] 设置轨迹执行速度");
    setManualTrajectoryTiming(trajectory, max_joint_speed, node);

    MoveGroupInterface::Plan plan;
    plan.trajectory_ = trajectory;

    // 在RViz中显示规划的轨迹
    RCLCPP_INFO(node->get_logger(), "在RViz中显示规划轨迹...");
    visual_tools.deleteAllMarkers();
    visual_tools.publishPath(waypoints, rvt::LIME_GREEN, rvt::SMALL);
    visual_tools.publishTrajectoryLine(plan.trajectory_,
                                       move_group->getCurrentState()->getJointModelGroup("manipulator"));
    visual_tools.trigger();

    std::this_thread::sleep_for(std::chrono::seconds(2));

    // 开始记录
    RCLCPP_INFO(node->get_logger(), "\n[步骤5/5] 执行轨迹并记录数据");
    RCLCPP_INFO(node->get_logger(), "========================================");
    RCLCPP_INFO(node->get_logger(), "  轨迹已在RViz中显示");
    RCLCPP_INFO(node->get_logger(), "  按RViz面板中的 'Next' 按钮开始执行并记录");
    RCLCPP_INFO(node->get_logger(), "========================================");

    visual_tools.prompt("确认执行并记录数据请按 Next");

    recorder->startRecording();

    // 启动记录线程 - 只记录实际位置（50Hz）
    std::atomic<bool> should_stop(false);
    std::thread recording_thread([&]()
                                 {
        auto rate = rclcpp::Rate(50);  // 50Hz记录频率
        
        while (!should_stop && rclcpp::ok()) {
            recorder->recordActualPosition();  // 只记录实际位置
            rate.sleep();
        } });

    // 执行轨迹
    RCLCPP_INFO(node->get_logger(), "开始执行轨迹...");
    auto result = move_group->execute(plan);

    // 停止记录
    should_stop = true;
    if (recording_thread.joinable())
    {
        recording_thread.join();
    }

    recorder->stopRecording();

    // 计算期望位置（从原始轨迹插值）
    double total_duration = trajectory.joint_trajectory.points.back().time_from_start.sec +
                            trajectory.joint_trajectory.points.back().time_from_start.nanosec * 1e-9;
    recorder->calculateDesiredPositions(waypoints, total_duration);

    // 保存数据
    std::string output_path = "/home/xuhongwei/AUBO_i10/trajectory/trajectory_data.csv";

    if (result == moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_INFO(node->get_logger(), "✓ 轨迹执行完成！");

        RCLCPP_INFO(node->get_logger(), "\n保存分析数据到: %s", output_path.c_str());
        recorder->saveToCSV(output_path);

        visual_tools.publishText(Eigen::Isometry3d::Identity(), "轨迹执行成功，数据已保存",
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

    RCLCPP_INFO(node->get_logger(), "\n========================================");
    RCLCPP_INFO(node->get_logger(), "轨迹跟踪完成！");
    RCLCPP_INFO(node->get_logger(), "请运行以下命令生成分析图表:");
    RCLCPP_INFO(node->get_logger(), "  ros2 run aubo_i10_moveit_control plot_trajectory_analysis.py %s", output_path.c_str());
    RCLCPP_INFO(node->get_logger(), "========================================");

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
