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
    
    // 启动异步计算
    computation_started_ = true;
    compute_future_ = std::async(std::launch::async, 
        [this, left_cloud, right_cloud]() {
            return computeTrajectoryFromPointClouds(
                left_cloud.value(), 
                right_cloud.value(), 
                computed_waypoints_);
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
    std::vector<geometry_msgs::msg::Pose>& waypoints)
{
    // ========== 从ROS参数获取路径配置 ==========
    std::string template_cloud = node_->get_parameter("nicp.template_cloud").as_string();
    std::string base_trajectory = node_->get_parameter("nicp.template_trajectory").as_string();
    int max_iterations = node_->get_parameter("nicp.max_iterations").as_int();
    double normal_weight = node_->get_parameter("nicp.normal_weight").as_double();
    
    const std::string nicp_dir = "/home/xuhongwei/AUBO_i10/src/NICP";
    const std::string nicp_exe = nicp_dir + "/build/nicp";
    const std::string transform_exe = nicp_dir + "/build/transform_trajectory";
    const std::string temp_dir = "/tmp/chery_paint_trajectory";
    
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
    std::filesystem::create_directories(temp_dir);
    
    const std::string actual_cloud_file = temp_dir + "/actual_cloud.txt";  // 合并后的实际点云
    const std::string output_aligned = temp_dir + "/aligned_cloud.txt";
    const std::string transformed_trajectory = temp_dir + "/trajectory_transformed.csv";
    
    // ========== 步骤1: 合并左右点云为实际点云 ==========
    RCLCPP_INFO(node_->get_logger(), "  [1/4] 合并左右点云为实际点云...");
    
    // 转换左点云
    pcl::PointCloud<pcl::PointXYZ>::Ptr left_pcl(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*left_cloud, *left_pcl);
    
    // 转换右点云
    pcl::PointCloud<pcl::PointXYZ>::Ptr right_pcl(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*right_cloud, *right_pcl);
    
    RCLCPP_INFO(node_->get_logger(), "    左点云: %zu 点, 右点云: %zu 点", 
               left_pcl->size(), right_pcl->size());
    
    // 合并点云并保存为NICP格式
    std::ofstream file(actual_cloud_file);
    if (!file.is_open()) {
        RCLCPP_ERROR(node_->get_logger(), "无法创建文件: %s", actual_cloud_file.c_str());
        return false;
    }
    
    int valid_points = 0;
    
    // 保存左点云
    for (const auto& point : left_pcl->points) {
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
            continue;
        }
        // ROS点云单位是米，NICP使用毫米
        file << (point.x * 1000.0) << " " 
             << (point.y * 1000.0) << " " 
             << (point.z * 1000.0) << "\n";
        valid_points++;
    }
    
    // 保存右点云
    for (const auto& point : right_pcl->points) {
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
            continue;
        }
        file << (point.x * 1000.0) << " " 
             << (point.y * 1000.0) << " " 
             << (point.z * 1000.0) << "\n";
        valid_points++;
    }
    
    file.close();
    RCLCPP_INFO(node_->get_logger(), "    合并后共 %d 个有效点，已保存到 %s", 
               valid_points, actual_cloud_file.c_str());
    
    if (valid_points == 0) {
        RCLCPP_ERROR(node_->get_logger(), "合并后的点云为空");
        return false;
    }
    
    // ========== 步骤2: 调用NICP进行点云配准 ==========
    // source = 模板点云 (glass_1.csv)
    // target = 实际点云 (合并的左右点云)
    // 配准后得到：模板 → 实际 的变换矩阵
    RCLCPP_INFO(node_->get_logger(), "  [2/4] 调用NICP进行点云配准...");
    RCLCPP_INFO(node_->get_logger(), "    source(模板): %s", template_cloud.c_str());
    RCLCPP_INFO(node_->get_logger(), "    target(实际): %s", actual_cloud_file.c_str());
    
    std::ostringstream nicp_cmd;
    nicp_cmd << nicp_exe
             << " --source " << template_cloud
             << " --target " << actual_cloud_file
             << " --output " << output_aligned
             << " -i " << max_iterations
             << " -w " << normal_weight
             << " 2>&1";
    
    RCLCPP_INFO(node_->get_logger(), "    执行命令: %s", nicp_cmd.str().c_str());
    
    std::string nicp_output = executeCommand(nicp_cmd.str());
    RCLCPP_INFO(node_->get_logger(), "    NICP输出:\n%s", nicp_output.c_str());
    
    // NICP会根据source文件名生成 {source_name}_transform_matrix.txt
    // source是glass_1.csv，所以输出是 glass_1_transform_matrix.txt
    std::string transform_matrix_file;
    
    // 检查outcomes目录（NICP默认输出位置）
    std::string outcomes_matrix = nicp_dir + "/outcomes/glass_1_transform_matrix.txt";
    std::string temp_matrix = temp_dir + "/glass_1_transform_matrix.txt";
    
    if (std::filesystem::exists(outcomes_matrix)) {
        transform_matrix_file = outcomes_matrix;
    } else if (std::filesystem::exists(temp_matrix)) {
        transform_matrix_file = temp_matrix;
    }
    
    if (transform_matrix_file.empty() || !std::filesystem::exists(transform_matrix_file)) {
        RCLCPP_ERROR(node_->get_logger(), "未找到转换矩阵文件");
        RCLCPP_ERROR(node_->get_logger(), "  检查路径1: %s", temp_matrix.c_str());
        RCLCPP_ERROR(node_->get_logger(), "  检查路径2: %s/outcomes/", nicp_dir.c_str());
        return false;
    }
    
    RCLCPP_INFO(node_->get_logger(), "    找到转换矩阵: %s", transform_matrix_file.c_str());
    
    // ========== 步骤3: 调用transform_trajectory转换基准轨迹 ==========
    RCLCPP_INFO(node_->get_logger(), "  [3/4] 调用transform_trajectory转换轨迹...");
    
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
    RCLCPP_INFO(node_->get_logger(), "  [4/4] 读取轨迹并转换为Pose数组...");
    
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
    
    // ========== 清理中间文件 ==========
    RCLCPP_INFO(node_->get_logger(), "  [清理] 删除中间文件...");
    try {
        // 删除合并的点云文件
        if (std::filesystem::exists(actual_cloud_file)) {
            std::filesystem::remove(actual_cloud_file);
            RCLCPP_DEBUG(node_->get_logger(), "    已删除: %s", actual_cloud_file.c_str());
        }
        
        // 删除配准输出文件
        if (std::filesystem::exists(output_aligned)) {
            std::filesystem::remove(output_aligned);
            RCLCPP_DEBUG(node_->get_logger(), "    已删除: %s", output_aligned.c_str());
        }
        
        // 删除转换矩阵文件
        if (!transform_matrix_file.empty() && std::filesystem::exists(transform_matrix_file)) {
            std::filesystem::remove(transform_matrix_file);
            RCLCPP_DEBUG(node_->get_logger(), "    已删除: %s", transform_matrix_file.c_str());
        }
        
        // 删除转换后的轨迹文件
        if (std::filesystem::exists(transformed_trajectory)) {
            std::filesystem::remove(transformed_trajectory);
            RCLCPP_DEBUG(node_->get_logger(), "    已删除: %s", transformed_trajectory.c_str());
        }
        
        RCLCPP_INFO(node_->get_logger(), "  ✓ 中间文件已清理");
    } catch (const std::exception& e) {
        RCLCPP_WARN(node_->get_logger(), "清理中间文件时出错: %s", e.what());
    }
    
    return true;
}

}  // namespace chery_paint
