/**
 * @file calculate_paint_trajectory.cpp
 * @brief 计算喷漆轨迹行为 - 调用NICP可执行文件
 * 
 * 该行为通过调用NICP包的可执行文件进行点云配准和轨迹转换：
 * 1. 将PointCloud2转换为CSV文件（并行化处理）
 * 2. 调用 nicp 可执行文件进行点云配准（使用所有CPU核心）
 * 3. 调用 transform_trajectory 可执行文件转换基准轨迹
 * 4. 读取转换后的轨迹并输出waypoints（并行化解析）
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
#include <vector>
#include <mutex>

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
        
        if (success && !computed_waypoints_.empty()) {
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
            
            RCLCPP_INFO(node_->get_logger(), 
                       "[CalculatePaintTrajectory] ✓ 计算完成，共 %zu 个轨迹点（耗时 %.2fs）",
                       computed_waypoints_.size(), elapsed_seconds);
            
            return BT::NodeStatus::SUCCESS;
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
    
    // 获取CPU核心数
    unsigned int num_threads = std::thread::hardware_concurrency();
    if (num_threads == 0) num_threads = 4;  // 备用默认值
    
    // ========== 步骤2: 调用NICP进行点云配准（使用所有CPU核心）==========
    std::ostringstream nicp_cmd;
    nicp_cmd << "cd " << nicp_dir << "/build && "
             << "OMP_NUM_THREADS=" << num_threads << " "  // 设置OpenMP线程数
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
    
    // ========== 步骤4: 读取转换后的轨迹，转换为geometry_msgs::Pose数组（并行化）==========
    
    std::ifstream traj_file(transformed_trajectory);
    if (!traj_file.is_open()) {
        RCLCPP_ERROR(node_->get_logger(), "无法打开轨迹文件: %s", transformed_trajectory.c_str());
        return false;
    }
    
    // 先读取所有行
    std::vector<std::string> lines;
    std::string line;
    while (std::getline(traj_file, line)) {
        if (!line.empty() && line[0] != '#') {
            lines.push_back(line);
        }
    }
    traj_file.close();
    
    if (lines.empty()) {
        RCLCPP_ERROR(node_->get_logger(), "轨迹文件为空或格式错误");
        return false;
    }
    
    // 并行解析轨迹点
    waypoints.resize(lines.size());
    std::vector<bool> valid_flags(lines.size(), false);
    
    // 使用所有CPU核心并行处理
    auto parse_line = [&](size_t idx) {
        std::string line_copy = lines[idx];
        std::replace(line_copy.begin(), line_copy.end(), ',', ' ');
        
        std::istringstream iss(line_copy);
        double x, y, z, rx, ry, rz;
        
        if (!(iss >> x >> y >> z >> rx >> ry >> rz)) {
            return;  // 格式错误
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
        
        waypoints[idx] = pose;
        valid_flags[idx] = true;
    };
    
    // 创建线程池进行并行处理
    std::vector<std::thread> threads;
    size_t chunk_size = (lines.size() + num_threads - 1) / num_threads;
    
    for (unsigned int t = 0; t < num_threads; ++t) {
        size_t start_idx = t * chunk_size;
        size_t end_idx = std::min(start_idx + chunk_size, lines.size());
        
        if (start_idx >= lines.size()) break;
        
        threads.emplace_back([&, start_idx, end_idx]() {
            for (size_t i = start_idx; i < end_idx; ++i) {
                parse_line(i);
            }
        });
    }
    
    // 等待所有线程完成
    for (auto& thread : threads) {
        thread.join();
    }
    
    // 移除无效的点
    std::vector<geometry_msgs::msg::Pose> valid_waypoints;
    for (size_t i = 0; i < waypoints.size(); ++i) {
        if (valid_flags[i]) {
            valid_waypoints.push_back(waypoints[i]);
        }
    }
    waypoints = std::move(valid_waypoints);
    
    if (waypoints.empty()) {
        RCLCPP_ERROR(node_->get_logger(), "轨迹文件为空或格式错误");
        return false;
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
    
    return true;
}

}  // namespace chery_paint

