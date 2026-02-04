/**
 * @file calculate_paint_trajectory.cpp
 * @brief 计算喷漆轨迹行为 - 调用NICP可执行文件
 * 
 * 该行为通过调用NICP包的可执行文件进行点云配准和轨迹转换：
 * 1. 将PointCloud2转换为CSV文件
 * 2. 调用 nicp 可执行文件进行点云配准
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
               "[CalculatePaintTrajectory] 开始计算轨迹（超时: %.1fs）", timeout_);
    RCLCPP_INFO(node_->get_logger(), 
               "  左侧点云: %d 点, 右侧点云: %d 点",
               left_cloud.value()->width * left_cloud.value()->height,
               right_cloud.value()->width * right_cloud.value()->height);
    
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
                if (future.wait_for(std::chrono::seconds(1)) == std::future_status::ready) {
                    auto response = future.get();
                    if (response->success) {
                        RCLCPP_INFO(node_->get_logger(), 
                                   "[CalculatePaintTrajectory] ✓ %s", response->message.c_str());
                    }
                } else {
                    RCLCPP_WARN(node_->get_logger(), 
                               "[CalculatePaintTrajectory] 发送点云服务超时");
                }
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
            if (future.wait_for(std::chrono::seconds(1)) == std::future_status::ready) {
                auto response = future.get();
                if (response->success) {
                    RCLCPP_INFO(node_->get_logger(), 
                               "[CalculatePaintTrajectory] ✓ %s", response->message.c_str());
                }
            } else {
                RCLCPP_WARN(node_->get_logger(), 
                           "[CalculatePaintTrajectory] 发送轨迹服务超时");
            }
            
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
    
    RCLCPP_INFO(node_->get_logger(), "  保存目录: %s", session_dir.c_str());
    
    const std::string output_aligned = session_dir + "/aligned_cloud.txt";
    const std::string transformed_trajectory = session_dir + "/trajectory_transformed.csv";
    
    // ========== 步骤1: 保存并合并左右点云 ==========
    RCLCPP_INFO(node_->get_logger(), "  [1/5] 保存并合并左右点云...");
    
    // 转换左点云（包含RGB颜色）
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr left_pcl(new pcl::PointCloud<pcl::PointXYZRGB>);
    pcl::fromROSMsg(*left_cloud, *left_pcl);
    
    // 转换右点云（包含RGB颜色）
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr right_pcl(new pcl::PointCloud<pcl::PointXYZRGB>);
    pcl::fromROSMsg(*right_cloud, *right_pcl);
    
    RCLCPP_INFO(node_->get_logger(), "    左点云: %zu 点, 右点云: %zu 点", 
               left_pcl->size(), right_pcl->size());
    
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
    
    RCLCPP_INFO(node_->get_logger(), 
               "    合并点云已降采样 (原始: %zu 点, 降采样: %zu 点)", 
               original_point_count, downsampled_point_count);
    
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
    RCLCPP_INFO(node_->get_logger(), "    纯XYZ点云已保存 (供NICP使用): %s (%d 点)", 
               actual_cloud_xyz.c_str(), valid_points);
    
    if (valid_points == 0) {
        RCLCPP_ERROR(node_->get_logger(), "合并后的点云为空");
        return false;
    }
    
    // ========== 步骤2: 调用NICP进行点云配准 ==========
    // source = 模板点云 (glass_1.csv)
    // target = 实际点云 (合并的左右点云，仅XYZ)
    // 配准后得到：模板 → 实际 的变换矩阵
    RCLCPP_INFO(node_->get_logger(), "  [2/5] 调用NICP进行点云配准...");
    RCLCPP_INFO(node_->get_logger(), "    source(模板): %s", template_cloud.c_str());
    RCLCPP_INFO(node_->get_logger(), "    target(实际XYZ): %s", actual_cloud_xyz.c_str());
    
    // NICP使用相对路径 ../outcomes/ 保存矩阵，所以需要从build目录运行
    std::ostringstream nicp_cmd;
    nicp_cmd << "cd " << nicp_dir << "/build && "
             << "./nicp"
             << " --source " << template_cloud
             << " --target " << actual_cloud_xyz  // 使用纯XYZ版本
             << " --output " << output_aligned
             << " -i " << max_iterations
             << " -w " << normal_weight
             << " 2>&1";
    
    RCLCPP_INFO(node_->get_logger(), "    执行命令: %s", nicp_cmd.str().c_str());
    
    std::string nicp_output = executeCommand(nicp_cmd.str());
    RCLCPP_INFO(node_->get_logger(), "    NICP输出:\n%s", nicp_output.c_str());
    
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
        RCLCPP_INFO(node_->get_logger(), "    找到转换矩阵并复制到: %s", session_matrix.c_str());
    } else {
        RCLCPP_ERROR(node_->get_logger(), "未找到转换矩阵文件");
        RCLCPP_ERROR(node_->get_logger(), "  检查路径: %s", outcomes_matrix.c_str());
        return false;
    }
    
    // ========== 步骤3: 调用transform_trajectory转换基准轨迹 ==========
    RCLCPP_INFO(node_->get_logger(), "  [3/5] 调用transform_trajectory转换轨迹...");
    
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
    
    RCLCPP_INFO(node_->get_logger(), "    执行命令: %s", transform_cmd.str().c_str());
    
    std::string transform_output = executeCommand(transform_cmd.str());
    RCLCPP_INFO(node_->get_logger(), "    transform_trajectory输出:\n%s", transform_output.c_str());
    
    if (!std::filesystem::exists(transformed_trajectory)) {
        RCLCPP_ERROR(node_->get_logger(), "转换后的轨迹文件未生成: %s", transformed_trajectory.c_str());
        return false;
    }
    
    // ========== 步骤4: 读取转换后的轨迹，转换为geometry_msgs::Pose数组 ==========
    RCLCPP_INFO(node_->get_logger(), "  [4/5] 读取轨迹并转换为Pose数组...");
    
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
    
    RCLCPP_INFO(node_->get_logger(), "    成功读取 %zu 个轨迹点", waypoints.size());
    
    // 打印前3个和后3个轨迹点用于调试
    if (waypoints.size() >= 3) {
        RCLCPP_INFO(node_->get_logger(), "    前3个轨迹点:");
        for (int i = 0; i < 3; i++) {
            RCLCPP_INFO(node_->get_logger(), "      [%d] pos=(%.3f, %.3f, %.3f)", 
                       i, waypoints[i].position.x, waypoints[i].position.y, waypoints[i].position.z);
        }
        RCLCPP_INFO(node_->get_logger(), "    后3个轨迹点:");
        for (size_t i = waypoints.size() - 3; i < waypoints.size(); i++) {
            RCLCPP_INFO(node_->get_logger(), "      [%zu] pos=(%.3f, %.3f, %.3f)", 
                       i, waypoints[i].position.x, waypoints[i].position.y, waypoints[i].position.z);
        }
    }
    
    // 保留关键中间文件用于调试
    // 输出降采样点云供持续发布
    downsampled_cloud_out = downsampled_cloud;
    
    // ========== 步骤5: 删除所有中间文件 ==========
    RCLCPP_INFO(node_->get_logger(), "  [5/5] 清理临时文件...");
    
    try {
        // 删除整个会话目录及其所有内容
        if (std::filesystem::exists(session_dir)) {
            std::filesystem::remove_all(session_dir);
            RCLCPP_INFO(node_->get_logger(), "    ✓ 已删除临时目录: %s", session_dir.c_str());
        }
        
        // 同时清理NICP的outcomes目录中的矩阵文件
        std::string outcomes_matrix = nicp_dir + "/outcomes/glass_transform_matrix.txt";
        if (std::filesystem::exists(outcomes_matrix)) {
            std::filesystem::remove(outcomes_matrix);
            RCLCPP_INFO(node_->get_logger(), "    ✓ 已删除NICP输出文件: %s", outcomes_matrix.c_str());
        }
        
    } catch (const std::filesystem::filesystem_error& e) {
        RCLCPP_WARN(node_->get_logger(), "清理临时文件时出错: %s", e.what());
        // 不影响主流程，继续返回成功
    }
    
    return true;
}

}  // namespace chery_paint

