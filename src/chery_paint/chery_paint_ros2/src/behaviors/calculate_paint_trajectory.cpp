/**
 * @file calculate_paint_trajectory.cpp
 * @brief 计算喷漆轨迹行为 - 调用NICP可执行文件
 * 
 * 该行为通过调用NICP包的可执行文件进行点云配准和轨迹转换：
 * 1. 将PointCloud2转换为CSV文件
 * 2. 调用 nicp 可执行文件进行点云配准（使用所有CPU核心）
 * 3. 调用 transform_trajectory 可执行文件转换基准轨迹
 * 4. 读取转换后的轨迹并输出waypoints
 * 
 * 注意：本文件不重写NICP算法，只调用已编译的可执行文件，保证算法的原始性。
 */

#include "chery_paint_ros2/behaviors.hpp"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <fstream>
#include <sstream>
#include <cstdlib>
#include <filesystem>
#include <cmath>
#include <array>
#include <memory>
#include <thread>

namespace chery_paint
{

// ============================================================================
// 构造函数
// ============================================================================

CalculatePaintTrajectory::CalculatePaintTrajectory(
    const std::string &name, 
    const BT::NodeConfig &config,
    rclcpp::Node::SharedPtr node)
    : BT::StatefulActionNode(name, config)
    , node_(node)
    , timeout_(30.0)
    , computation_started_(false)
{
    RCLCPP_INFO(node_->get_logger(), 
               "[CalculatePaintTrajectory] 行为节点已初始化（调用NICP可执行文件模式）");
}

// ============================================================================
// 端口定义
// ============================================================================

BT::PortsList CalculatePaintTrajectory::providedPorts()
{
    return {
        BT::InputPort<sensor_msgs::msg::PointCloud2::SharedPtr>(
            "left_point_cloud", "左侧点云数据"),
        BT::InputPort<sensor_msgs::msg::PointCloud2::SharedPtr>(
            "right_point_cloud", "右侧点云数据"),
        BT::InputPort<double>("timeout", 30.0, "计算超时时间（秒）"),
        BT::OutputPort<std::vector<geometry_msgs::msg::Pose>>(
            "waypoints", "计算出的轨迹点数组"),
    };
}

// ============================================================================
// 行为状态处理
// ============================================================================

BT::NodeStatus CalculatePaintTrajectory::onStart()
{
    // 获取超时参数
    auto timeout = getInput<double>("timeout");
    if (timeout) {
        timeout_ = timeout.value();
    }
    
    // 获取左侧点云
    auto left_cloud = getInput<sensor_msgs::msg::PointCloud2::SharedPtr>("left_point_cloud");
    if (!left_cloud || !left_cloud.value()) {
        RCLCPP_ERROR(node_->get_logger(), 
                    "[CalculatePaintTrajectory] 缺少左侧点云数据");
        return BT::NodeStatus::FAILURE;
    }
    
    // 获取右侧点云
    auto right_cloud = getInput<sensor_msgs::msg::PointCloud2::SharedPtr>("right_point_cloud");
    if (!right_cloud || !right_cloud.value()) {
        RCLCPP_ERROR(node_->get_logger(), 
                    "[CalculatePaintTrajectory] 缺少右侧点云数据");
        return BT::NodeStatus::FAILURE;
    }
    
    RCLCPP_INFO(node_->get_logger(), 
               "[CalculatePaintTrajectory] 开始计算轨迹...");
    
    // 记录开始时间
    start_time_ = std::chrono::steady_clock::now();
    computed_waypoints_.clear();
    
    // 创建服务客户端（发送给持续发布节点）
    if (!cloud_client_)
    {
        cloud_client_ = node_->create_client<chery_paint_msg::srv::PublishPointCloud>(
            "publish_point_cloud");
    }
    if (!trajectory_client_)
    {
        trajectory_client_ = node_->create_client<chery_paint_msg::srv::PublishTrajectory>(
            "publish_trajectory");
    }
    
    // 启动异步计算
    computation_started_ = true;
    compute_future_ = std::async(std::launch::async, 
        [this, left_cloud, right_cloud]() {
            sensor_msgs::msg::PointCloud2::SharedPtr temp_cloud;
            bool success = computeTrajectoryFromPointClouds(
                left_cloud.value(), 
                right_cloud.value(), 
                computed_waypoints_,
                temp_cloud);
            if (success && temp_cloud) {
                // 通过服务发送降采样点云到持续发布节点
                auto request = std::make_shared<chery_paint_msg::srv::PublishPointCloud::Request>();
                request->cloud = *temp_cloud;
                
                auto future = cloud_client_->async_send_request(request);
                future.wait_for(std::chrono::seconds(1));
            }
            return success;
        });
    
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus CalculatePaintTrajectory::onRunning()
{
    if (!computation_started_) {
        return BT::NodeStatus::FAILURE;
    }
    
    // 检查超时
    auto elapsed = std::chrono::steady_clock::now() - start_time_;
    double elapsed_seconds = std::chrono::duration<double>(elapsed).count();
    
    if (elapsed_seconds > timeout_) {
        RCLCPP_ERROR(node_->get_logger(), 
                    "[CalculatePaintTrajectory] 计算超时（%.1fs）", timeout_);
        computation_started_ = false;
        return BT::NodeStatus::FAILURE;
    }
    
    // 检查计算是否完成
    if (compute_future_.wait_for(std::chrono::milliseconds(10)) == std::future_status::ready) {
        bool success = compute_future_.get();
        computation_started_ = false;
        
        // 不管验证是否通过，只要有路点就发布（用于RViz可视化）
        if (!computed_waypoints_.empty()) {
            // 输出轨迹点到黑板
            setOutput("waypoints", computed_waypoints_);
            
            // 构建完整轨迹消息并通过服务发送到持续发布节点（不做降采样，发送原始数据）
            nav_msgs::msg::Path trajectory_msg;
            trajectory_msg.header.frame_id = "base_link";
            trajectory_msg.header.stamp = node_->now();
            
            for (const auto& pose : computed_waypoints_) {
                geometry_msgs::msg::PoseStamped pose_stamped;
                pose_stamped.header = trajectory_msg.header;
                pose_stamped.pose = pose;
                trajectory_msg.poses.push_back(pose_stamped);
            }
            
            auto request = std::make_shared<chery_paint_msg::srv::PublishTrajectory::Request>();
            request->trajectory = trajectory_msg;
            
            auto future = trajectory_client_->async_send_request(request);
            future.wait_for(std::chrono::seconds(1));
            
            if (success) {
                RCLCPP_INFO(node_->get_logger(), 
                           "[CalculatePaintTrajectory] ✓ 计算完成，共 %zu 个轨迹点（耗时 %.2fs）",
                           computed_waypoints_.size(), elapsed_seconds);
                return BT::NodeStatus::SUCCESS;
            } else {
                RCLCPP_WARN(node_->get_logger(), 
                           "[CalculatePaintTrajectory] ⚠️ 验证失败但已发布 %zu 个路点到RViz（耗时 %.2fs）",
                           computed_waypoints_.size(), elapsed_seconds);
                return BT::NodeStatus::FAILURE;
            }
        } else {
            RCLCPP_ERROR(node_->get_logger(), 
                        "[CalculatePaintTrajectory] ✗ 轨迹计算失败");
            return BT::NodeStatus::FAILURE;
        }
    }
    
    return BT::NodeStatus::RUNNING;
}

void CalculatePaintTrajectory::onHalted()
{
    RCLCPP_WARN(node_->get_logger(), 
               "[CalculatePaintTrajectory] 计算被中止");
    computation_started_ = false;
}

// ============================================================================
// 辅助函数：执行命令并获取输出
// ============================================================================

static std::string executeCommand(const std::string& cmd) 
{
    std::array<char, 256> buffer;
    std::string result;
    std::unique_ptr<FILE, decltype(&pclose)> pipe(popen(cmd.c_str(), "r"), pclose);
    
    if (!pipe) {
        return "ERROR: popen() failed";
    }
    
    while (fgets(buffer.data(), buffer.size(), pipe.get()) != nullptr) {
        result += buffer.data();
    }
    
    return result;
}

// ============================================================================
// 核心计算函数：调用NICP可执行文件
// ============================================================================

bool CalculatePaintTrajectory::computeTrajectoryFromPointClouds(
    const sensor_msgs::msg::PointCloud2::SharedPtr& left_cloud,
    const sensor_msgs::msg::PointCloud2::SharedPtr& right_cloud,
    std::vector<geometry_msgs::msg::Pose>& waypoints,
    sensor_msgs::msg::PointCloud2::SharedPtr& downsampled_cloud_out)
{
    // 轨迹验证状态标志
    bool trajectory_valid = true;
    
    // ========== 从ROS参数获取路径配置 ==========
    std::string template_cloud = node_->get_parameter("nicp.template_cloud").as_string();
    std::string base_trajectory = node_->get_parameter("nicp.template_trajectory").as_string();
    int max_iterations = node_->get_parameter("nicp.max_iterations").as_int();
    double normal_weight = node_->get_parameter("nicp.normal_weight").as_double();
    
    const std::string nicp_dir = "/home/xuhongwei/AUBO_i10/src/NICP";
    const std::string nicp_exe = nicp_dir + "/build/nicp";
    const std::string transform_exe = nicp_dir + "/build/transform_trajectory";
    const std::string temp_dir = "/home/xuhongwei/AUBO_i10/temp";
    
    // 创建时间戳子目录
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    std::tm tm = *std::localtime(&time_t);
    char timestamp[32];
    std::strftime(timestamp, sizeof(timestamp), "%Y%m%d_%H%M%S", &tm);
    std::string session_dir = temp_dir + "/" + std::string(timestamp);
    std::filesystem::create_directories(session_dir);
    
    // 检查可执行文件是否存在
    if (!std::filesystem::exists(nicp_exe)) {
        RCLCPP_ERROR(node_->get_logger(), "NICP可执行文件不存在: %s", nicp_exe.c_str());
        RCLCPP_ERROR(node_->get_logger(), "请先编译NICP: cd %s && mkdir -p build && cd build && cmake .. && make", nicp_dir.c_str());
        return false;
    }
    
    if (!std::filesystem::exists(transform_exe)) {
        RCLCPP_ERROR(node_->get_logger(), "transform_trajectory可执行文件不存在: %s", transform_exe.c_str());
        return false;
    }
    
    if (!std::filesystem::exists(template_cloud)) {
        RCLCPP_ERROR(node_->get_logger(), "模板点云文件不存在: %s", template_cloud.c_str());
        return false;
    }
    
    // 创建临时目录
    std::filesystem::create_directories(session_dir);
    
    const std::string output_aligned = session_dir + "/aligned_cloud.txt";
    const std::string transformed_trajectory = session_dir + "/trajectory_transformed.csv";
    
    // 转换左点云（包含RGB颜色）
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr left_pcl(new pcl::PointCloud<pcl::PointXYZRGB>);
    pcl::fromROSMsg(*left_cloud, *left_pcl);
    
    // 转换右点云（包含RGB颜色）
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr right_pcl(new pcl::PointCloud<pcl::PointXYZRGB>);
    pcl::fromROSMsg(*right_cloud, *right_pcl);
    
    // 合并点云并发布降采样版本用于RViz可视化
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr merged_pcl(new pcl::PointCloud<pcl::PointXYZRGB>);
    *merged_pcl = *left_pcl + *right_pcl;
    
    // 降采样：每100个点保留1个
    sensor_msgs::msg::PointCloud2 merged_cloud_msg;
    pcl::toROSMsg(*merged_pcl, merged_cloud_msg);
    merged_cloud_msg.header.frame_id = "base_link";
    merged_cloud_msg.header.stamp = rclcpp::Clock().now();
    
    auto downsampled_cloud = std::make_shared<sensor_msgs::msg::PointCloud2>();
    downsampled_cloud->header = merged_cloud_msg.header;
    downsampled_cloud->height = 1;
    downsampled_cloud->is_dense = merged_cloud_msg.is_dense;
    downsampled_cloud->is_bigendian = merged_cloud_msg.is_bigendian;
    downsampled_cloud->fields = merged_cloud_msg.fields;
    downsampled_cloud->point_step = merged_cloud_msg.point_step;
    
    const size_t downsample_rate = 100;
    size_t original_point_count = merged_cloud_msg.width * merged_cloud_msg.height;
    size_t downsampled_point_count = (original_point_count + downsample_rate - 1) / downsample_rate;
    
    downsampled_cloud->width = downsampled_point_count;
    downsampled_cloud->row_step = downsampled_cloud->point_step * downsampled_cloud->width;
    downsampled_cloud->data.reserve(downsampled_cloud->row_step);
    
    for (size_t i = 0; i < original_point_count; i += downsample_rate)
    {
        size_t byte_offset = i * merged_cloud_msg.point_step;
        downsampled_cloud->data.insert(
            downsampled_cloud->data.end(),
            merged_cloud_msg.data.begin() + byte_offset,
            merged_cloud_msg.data.begin() + byte_offset + merged_cloud_msg.point_step
        );
    }
    
    // 同时保存纯XYZ版本供NICP使用（NICP不支持RGB）
    const std::string actual_cloud_xyz = session_dir + "/actual_cloud_xyz.txt";
    std::ofstream xyz_file(actual_cloud_xyz);
    if (!xyz_file.is_open()) {
        RCLCPP_ERROR(node_->get_logger(), "无法创建文件: %s", actual_cloud_xyz.c_str());
        return false;
    }
    
    int valid_points = 0;
    // 保存纯XYZ数据
    for (const auto& point : left_pcl->points) {
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
            continue;
        }
        xyz_file << (point.x * 1000.0) << " " 
                << (point.y * 1000.0) << " " 
                << (point.z * 1000.0) << "\n";
        valid_points++;
    }
    
    for (const auto& point : right_pcl->points) {
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
            continue;
        }
        xyz_file << (point.x * 1000.0) << " " 
                << (point.y * 1000.0) << " " 
                << (point.z * 1000.0) << "\n";
        valid_points++;
    }
    
    xyz_file.close();
    
    if (valid_points == 0) {
        RCLCPP_ERROR(node_->get_logger(), "合并后的点云为空");
        return false;
    }
    
    // 获取CPU核心数（用于NICP并行计算）
    unsigned int num_threads = std::thread::hardware_concurrency();
    if (num_threads == 0) num_threads = 4;  // 备用默认值
    
    // ========== 步骤2: 调用NICP进行点云配准（使用所有CPU核心）==========
    std::ostringstream nicp_cmd;
    nicp_cmd << "cd " << nicp_dir << "/build && "
             << "OMP_NUM_THREADS=" << num_threads << " "  // 设置OpenMP线程数以充分利用CPU核心
             << "./nicp"
             << " --source " << template_cloud
             << " --target " << actual_cloud_xyz
             << " --output " << output_aligned
             << " -i " << max_iterations
             << " -w " << normal_weight
             << " 2>&1";
    
    std::string nicp_output = executeCommand(nicp_cmd.str());
    
    // NICP会根据source文件名生成 {source_name}_transform_matrix.txt
    // source是glass_1.csv，NICP会去掉_1后缀，生成glass_transform_matrix.txt
    std::string transform_matrix_file;
    std::string session_matrix = session_dir + "/glass_transform_matrix.txt";
    
    // 检查outcomes目录（NICP默认输出位置）
    std::string outcomes_matrix = nicp_dir + "/outcomes/glass_transform_matrix.txt";
    
    if (std::filesystem::exists(outcomes_matrix)) {
        // 复制矩阵文件到session目录
        std::filesystem::copy_file(outcomes_matrix, session_matrix, 
                                   std::filesystem::copy_options::overwrite_existing);
        transform_matrix_file = session_matrix;
    } else {
        RCLCPP_ERROR(node_->get_logger(), "未找到转换矩阵文件");
        RCLCPP_ERROR(node_->get_logger(), "  检查路径: %s", outcomes_matrix.c_str());
        return false;
    }
    
    // ========== 步骤3: 调用transform_trajectory转换基准轨迹 ==========
    if (!std::filesystem::exists(base_trajectory)) {
        RCLCPP_ERROR(node_->get_logger(), "基准轨迹文件不存在: %s", base_trajectory.c_str());
        return false;
    }
    
    std::ostringstream transform_cmd;
    transform_cmd << transform_exe
                  << " --matrix " << transform_matrix_file
                  << " --input " << base_trajectory
                  << " --output " << transformed_trajectory
                  << " 2>&1";
    
    std::string transform_output = executeCommand(transform_cmd.str());
    
    if (!std::filesystem::exists(transformed_trajectory)) {
        RCLCPP_ERROR(node_->get_logger(), "转换后的轨迹文件未生成: %s", transformed_trajectory.c_str());
        return false;
    }
    
    // ========== 步骤4: 读取转换后的轨迹，转换为geometry_msgs::Pose数组 ==========
    
    std::ifstream traj_file(transformed_trajectory);
    if (!traj_file.is_open()) {
        RCLCPP_ERROR(node_->get_logger(), "无法打开轨迹文件: %s", transformed_trajectory.c_str());
        return false;
    }
    
    waypoints.clear();
    std::string line;
    int line_count = 0;
    
    while (std::getline(traj_file, line)) {
        if (line.empty() || line[0] == '#') continue;  // 跳过空行和注释
        
        // 替换逗号为空格
        std::replace(line.begin(), line.end(), ',', ' ');
        
        std::istringstream iss(line);
        double x, y, z, rx, ry, rz;
        
        if (!(iss >> x >> y >> z >> rx >> ry >> rz)) {
            continue;  // 跳过格式错误的行
        }
        
        // 创建Pose消息
        geometry_msgs::msg::Pose pose;
        
        // 位置：轨迹文件单位是毫米，转换为米
        pose.position.x = x / 1000.0;
        pose.position.y = y / 1000.0;
        pose.position.z = z / 1000.0;
        
        // 姿态：欧拉角转四元数（rx, ry, rz是弧度，ZYX顺序）
        double cx = std::cos(rx / 2.0);
        double sx = std::sin(rx / 2.0);
        double cy = std::cos(ry / 2.0);
        double sy = std::sin(ry / 2.0);
        double cz = std::cos(rz / 2.0);
        double sz = std::sin(rz / 2.0);
        
        // ZYX顺序的四元数
        pose.orientation.w = cx * cy * cz + sx * sy * sz;
        pose.orientation.x = sx * cy * cz - cx * sy * sz;
        pose.orientation.y = cx * sy * cz + sx * cy * sz;
        pose.orientation.z = cx * cy * sz - sx * sy * cz;
        
        waypoints.push_back(pose);
        line_count++;
    }
    
    traj_file.close();
    
    if (waypoints.empty()) {
        RCLCPP_ERROR(node_->get_logger(), "轨迹文件为空或格式错误");
        return false;
    }
    
    // 验证计算出的轨迹与理想轨迹的偏差（记录失败状态）
    trajectory_valid = validateAgainstIdealTrajectory(waypoints);
    if (!trajectory_valid) {
        RCLCPP_WARN(node_->get_logger(), "⚠️  计算的轨迹与理想轨迹偏差较大（将发布路点但返回失败以触发重试）");
    }

    
    // 保留关键中间文件用于调试
    // 输出降采样点云供持续发布
    downsampled_cloud_out = downsampled_cloud;
    
    // 清理所有中间文件
    try {
        if (std::filesystem::exists(session_dir)) {
            std::filesystem::remove_all(session_dir);
        }
        std::string outcomes_matrix = nicp_dir + "/outcomes/glass_transform_matrix.txt";
        if (std::filesystem::exists(outcomes_matrix)) {
            std::filesystem::remove(outcomes_matrix);
        }
    } catch (const std::filesystem::filesystem_error& e) {
        // 忽略清理错误
    }
    
    // 如果轨迹验证失败，返回失败以触发重试（但路点已经保留，会被发布）
    if (!trajectory_valid) {
        RCLCPP_ERROR(node_->get_logger(), "❌ 轨迹验证失败，返回失败以触发重试机制");
        return false;
    }
    
    return true;
}

/**
 * @brief 验证计算轨迹与理想轨迹的偏差
 */
bool CalculatePaintTrajectory::validateAgainstIdealTrajectory(
    const std::vector<geometry_msgs::msg::Pose>& waypoints)
{
    const std::string ideal_trajectory_file = "/home/xuhongwei/AUBO_i10/src/chery_paint/chery_paint_bring_up/ideal_waypoints/pull_up_10cm_gripper_top_target_trajectory.csv";
    
    // 读取理想轨迹
    std::ifstream file(ideal_trajectory_file);
    if (!file.is_open()) {
        RCLCPP_WARN(node_->get_logger(), "无法打开理想轨迹文件: %s，跳过验证", ideal_trajectory_file.c_str());
        return true;  // 文件不存在时不阻止执行
    }
    
    std::vector<geometry_msgs::msg::Pose> ideal_waypoints;
    std::string line;
    
    while (std::getline(file, line)) {
        if (line.empty() || line[0] == '#') continue;
        
        std::replace(line.begin(), line.end(), ',', ' ');
        std::istringstream iss(line);
        double timestamp, x, y, z, roll, pitch, yaw;
        
        if (!(iss >> timestamp >> x >> y >> z >> roll >> pitch >> yaw)) {
            continue;
        }
        
        geometry_msgs::msg::Pose pose;
        pose.position.x = x;
        pose.position.y = y;
        pose.position.z = z;
        
        // 欧拉角转四元数
        double cr = std::cos(roll / 2.0);
        double sr = std::sin(roll / 2.0);
        double cp = std::cos(pitch / 2.0);
        double sp = std::sin(pitch / 2.0);
        double cy = std::cos(yaw / 2.0);
        double sy = std::sin(yaw / 2.0);
        
        pose.orientation.w = cr * cp * cy + sr * sp * sy;
        pose.orientation.x = sr * cp * cy - cr * sp * sy;
        pose.orientation.y = cr * sp * cy + sr * cp * sy;
        pose.orientation.z = cr * cp * sy - sr * sp * cy;
        
        ideal_waypoints.push_back(pose);
    }
    file.close();
    
    if (ideal_waypoints.empty()) {
        RCLCPP_WARN(node_->get_logger(), "理想轨迹文件为空，跳过验证");
        return true;
    }
    
    if (waypoints.empty()) {
        RCLCPP_ERROR(node_->get_logger(), "计算轨迹为空，验证失败");
        return false;
    }
    
    RCLCPP_INFO(node_->get_logger(), "开始验证轨迹 (计算: %zu点, 理想: %zu点)", 
               waypoints.size(), ideal_waypoints.size());
    
    // 1. 计算轨迹中心点偏差
    geometry_msgs::msg::Point calc_center;
    calc_center.x = 0; calc_center.y = 0; calc_center.z = 0;
    geometry_msgs::msg::Point ideal_center;
    ideal_center.x = 0; ideal_center.y = 0; ideal_center.z = 0;
    
    for (const auto& wp : waypoints) {
        calc_center.x += wp.position.x;
        calc_center.y += wp.position.y;
        calc_center.z += wp.position.z;
    }
    calc_center.x /= waypoints.size();
    calc_center.y /= waypoints.size();
    calc_center.z /= waypoints.size();
    
    for (const auto& wp : ideal_waypoints) {
        ideal_center.x += wp.position.x;
        ideal_center.y += wp.position.y;
        ideal_center.z += wp.position.z;
    }
    ideal_center.x /= ideal_waypoints.size();
    ideal_center.y /= ideal_waypoints.size();
    ideal_center.z /= ideal_waypoints.size();
    
    double center_offset = std::sqrt(
        std::pow(calc_center.x - ideal_center.x, 2) +
        std::pow(calc_center.y - ideal_center.y, 2) +
        std::pow(calc_center.z - ideal_center.z, 2)
    );
    
    // 2. 检查轨迹方向（使用前几个点计算主方向）
    if (waypoints.size() < 10 || ideal_waypoints.size() < 10) {
        RCLCPP_WARN(node_->get_logger(), "轨迹点数过少，仅输出已有指标");
        // 继续计算其他指标，不直接返回
    }
    
    // 计算计算轨迹的主方向（前10个点或全部点）
    double angle_diff_deg = 0.0;
    if (waypoints.size() >= 10 && ideal_waypoints.size() >= 10) {
        double calc_dx = waypoints[9].position.x - waypoints[0].position.x;
        double calc_dy = waypoints[9].position.y - waypoints[0].position.y;
        double calc_angle = std::atan2(calc_dy, calc_dx);
        
        // 计算理想轨迹的主方向
        double ideal_dx = ideal_waypoints[9].position.x - ideal_waypoints[0].position.x;
        double ideal_dy = ideal_waypoints[9].position.y - ideal_waypoints[0].position.y;
        double ideal_angle = std::atan2(ideal_dy, ideal_dx);
        
        // 计算角度差
        double angle_diff = std::abs(calc_angle - ideal_angle);
        // 归一化到[-π, π]
        while (angle_diff > M_PI) angle_diff -= 2 * M_PI;
        while (angle_diff < -M_PI) angle_diff += 2 * M_PI;
        angle_diff = std::abs(angle_diff);
        
        angle_diff_deg = angle_diff * 180.0 / M_PI;
    } else {
        angle_diff_deg = 0.0;  // 点数不足，设为0
    }
    
    // 3. 检查逐点位置偏差（平均值和标准差）
    double sum_position_error = 0.0;
    double sum_position_error_sq = 0.0;
    size_t match_count = std::min(waypoints.size(), ideal_waypoints.size());
    
    for (size_t i = 0; i < match_count; i++) {
        double dx = waypoints[i].position.x - ideal_waypoints[i].position.x;
        double dy = waypoints[i].position.y - ideal_waypoints[i].position.y;
        double dz = waypoints[i].position.z - ideal_waypoints[i].position.z;
        double error = std::sqrt(dx*dx + dy*dy + dz*dz);
        
        sum_position_error += error;
        sum_position_error_sq += error * error;
    }
    
    double avg_position_error = sum_position_error / match_count;
    double variance = (sum_position_error_sq / match_count) - (avg_position_error * avg_position_error);
    double std_position_error = std::sqrt(std::max(0.0, variance));
    
    // 4. 检查姿态偏差（平均值）
    size_t sample_step = std::max(size_t(1), std::min(waypoints.size(), ideal_waypoints.size()) / 10);
    double max_orientation_diff = 0.0;
    double sum_orientation_diff = 0.0;
    size_t orientation_sample_count = 0;
    
    for (size_t i = 0; i < std::min(waypoints.size(), ideal_waypoints.size()); i += sample_step) {
        // 计算四元数点积（表示相似度）
        const auto& q1 = waypoints[i].orientation;
        const auto& q2 = ideal_waypoints[i].orientation;
        
        double dot = q1.w * q2.w + q1.x * q2.x + q1.y * q2.y + q1.z * q2.z;
        dot = std::min(1.0, std::max(-1.0, std::abs(dot)));  // 钳制到[-1,1]
        
        double angle_rad = 2.0 * std::acos(dot);
        double angle_deg = angle_rad * 180.0 / M_PI;
        
        sum_orientation_diff += angle_deg;
        orientation_sample_count++;
        
        if (angle_deg > max_orientation_diff) {
            max_orientation_diff = angle_deg;
        }
    }
    
    double avg_orientation_diff = sum_orientation_diff / orientation_sample_count;
    
    // ========== 输出所有指标 ==========
    RCLCPP_INFO(node_->get_logger(), "========== 轨迹验证指标 ==========");
    RCLCPP_INFO(node_->get_logger(), "中心偏移:           %.1fcm (阈值: <16cm)", center_offset * 100.0);
    RCLCPP_INFO(node_->get_logger(), "方向偏差:           %.1f度 (阈值: <30度)", angle_diff_deg);
    RCLCPP_INFO(node_->get_logger(), "逐点位置偏差平均:   %.1fcm (阈值: <15cm)", avg_position_error * 100.0);
    RCLCPP_INFO(node_->get_logger(), "位置偏差标准差:     %.1fcm (阈值: <5cm)", std_position_error * 100.0);
    RCLCPP_INFO(node_->get_logger(), "平均姿态偏差:       %.1f度 (阈值: <20度)", avg_orientation_diff);
    RCLCPP_INFO(node_->get_logger(), "最大姿态偏差:       %.1f度 (阈值: <30度)", max_orientation_diff);
    RCLCPP_INFO(node_->get_logger(), "================================");
    
    // 验证阈值：
    // - 中心偏移 < 16cm
    // - 方向偏差 < 30度
    // - 平均位置偏差 < 15cm
    // - 位置标准差 < 5cm（确保一致性）
    // - 平均姿态偏差 < 20度
    // - 最大姿态偏差 < 30度
    
    bool validation_passed = true;
    std::string failed_reasons;
    
    if (center_offset > 0.16) {
        RCLCPP_ERROR(node_->get_logger(), "❌ 中心偏移过大 (%.1fcm > 16cm)", center_offset * 100.0);
        validation_passed = false;
        failed_reasons += " [中心偏移]";
    }
    
    if (angle_diff_deg > 30.0) {
        RCLCPP_ERROR(node_->get_logger(), "❌ 方向偏差过大 (%.1f度 > 30度)", angle_diff_deg);
        validation_passed = false;
        failed_reasons += " [方向偏差]";
    }
    
    if (avg_position_error > 0.15) {
        RCLCPP_ERROR(node_->get_logger(), "❌ 平均位置偏差过大 (%.1fcm > 15cm)", 
                    avg_position_error * 100.0);
        validation_passed = false;
        failed_reasons += " [位置偏差]";
    }
    
    if (std_position_error > 0.05) {
        RCLCPP_ERROR(node_->get_logger(), "❌ 位置偏差标准差过大 (%.1fcm > 5cm)，轨迹不一致", 
                    std_position_error * 100.0);
        validation_passed = false;
        failed_reasons += " [标准差]";
    }
    
    if (avg_orientation_diff > 20.0) {
        RCLCPP_ERROR(node_->get_logger(), "❌ 平均姿态偏差过大 (%.1f度 > 20度)", 
                    avg_orientation_diff);
        validation_passed = false;
        failed_reasons += " [平均姿态]";
    }
    
    if (max_orientation_diff > 30.0) {
        RCLCPP_ERROR(node_->get_logger(), "❌ 最大姿态偏差过大 (%.1f度 > 30度)，可能发生翻转", 
                    max_orientation_diff);
        validation_passed = false;
        failed_reasons += " [最大姿态]";
    }
    
    if (validation_passed) {
        RCLCPP_INFO(node_->get_logger(), "✓ 轨迹验证通过，所有指标符合要求");
    } else {
        RCLCPP_WARN(node_->get_logger(), "⚠️  轨迹验证失败，失败项:%s", failed_reasons.c_str());
    }
    
    return validation_passed;
}

}  // namespace chery_paint

