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
    std::string csv_path = "/home/xuhongwei/AUBO_i10/trajectory/trajectory_radians.csv";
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

    // 步骤2: 移动到home
    RCLCPP_INFO(node->get_logger(), "[步骤2/5] 移动到HOME位姿");
    move_group->setJointValueTarget(home_position);
    move_group->move();

    // 步骤3: 移动到pre_paint
    RCLCPP_INFO(node->get_logger(), "[步骤3/5] 移动到PRE_PAINT位姿");
    move_group->setJointValueTarget(pre_paint_position);
    move_group->move();

    // 步骤4: 执行轨迹跟随 + 数据记录
    RCLCPP_INFO(node->get_logger(), "[步骤4/5] 执行笛卡尔轨迹跟随（带数据记录）");

    // 规划轨迹
    RCLCPP_INFO(node->get_logger(), "开始规划笛卡尔轨迹（共%zu个点）...", waypoints.size());
    moveit_msgs::msg::RobotTrajectory trajectory;
    move_group->setStartStateToCurrentState();

    double fraction = move_group->computeCartesianPath(
        waypoints,
        0.002, // 2mm步长
        0.0,
        trajectory,
        true);

    RCLCPP_INFO(node->get_logger(), "笛卡尔规划完成度: %.1f%%", fraction * 100.0);

    // 重要：对笛卡尔轨迹重新进行时间参数化，应用速度/加速度限制
    RCLCPP_INFO(node->get_logger(), "开始重新时间参数化（速度30%）...");

    // 创建RobotTrajectory对象
    robot_trajectory::RobotTrajectory rt(move_group->getRobotModel(), "manipulator");
    rt.setRobotTrajectoryMsg(*move_group->getCurrentState(), trajectory);

    // 使用时间最优轨迹生成器，应用速度和加速度缩放
    trajectory_processing::TimeOptimalTrajectoryGeneration totg;
    bool success = totg.computeTimeStamps(
        rt,
        0.3, // 速度缩放因子 (30%)
        0.3  // 加速度缩放因子 (30%)
    );

    if (!success)
    {
        RCLCPP_WARN(node->get_logger(), "时间参数化失败，使用原始轨迹");
    }
    else
    {
        RCLCPP_INFO(node->get_logger(), "✓ 时间参数化完成");
        // 将重新参数化的轨迹转回消息格式
        rt.getRobotTrajectoryMsg(trajectory);
    }

    MoveGroupInterface::Plan cart_plan;
    cart_plan.trajectory_ = trajectory;

    // 开始记录
    recorder.start();

    // 启动记录线程
    std::atomic<bool> keep_recording(true);
    std::thread record_thread([&]()
                              {
        while (keep_recording) {
            recorder.recordActualPose();
            std::this_thread::sleep_for(std::chrono::milliseconds(20)); // 50Hz
        } });

    // 执行轨迹
    auto start_time = node->now();
    move_group->execute(cart_plan);
    auto end_time = node->now();
    double duration = (end_time - start_time).seconds();

    // 停止记录
    keep_recording = false;
    if (record_thread.joinable())
        record_thread.join();
    recorder.stop();

    RCLCPP_INFO(node->get_logger(), "✓ 轨迹执行完成 (耗时: %.2f秒)", duration);

    // 保存数据
    std::string output_file = "/home/xuhongwei/AUBO_i10/trajectory/tracking_data_" +
                              std::to_string(std::time(nullptr)) + ".csv";
    recorder.saveToCSV(output_file);

    // 步骤5: 返回home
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
