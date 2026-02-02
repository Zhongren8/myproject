/**
 * @file save_point_cloud.cpp
 * @brief 保存点云和彩色图像到本地文件的行为实现
 * 
 * 功能：
 * 1. 从黑板读取两个点云数据（左、右）和两个彩色图像（左、右）
 * 2. 创建以日期时间命名的文件夹
 * 3. 保存点云为 PCD 文件（left_point_cloud.pcd, right_point_cloud.pcd）
 * 4. 保存彩色图像为 PNG 文件（left_image.png, right_image.png）
 */

#include "chery_paint_ros2/behaviors.hpp"
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/visualization/pcl_visualizer.h>
#include <pcl/filters/uniform_sampling.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <sys/stat.h>
#include <sys/types.h>
#include <iomanip>
#include <sstream>
#include <filesystem>
#include <iostream>
#include <algorithm>
#include <thread>
#include <atomic>
#include <chrono>

SavePointCloud::SavePointCloud(const std::string &name, const BT::NodeConfig &config)
    : BT::SyncActionNode(name, config)
{
}

BT::PortsList SavePointCloud::providedPorts()
{
    return {
        BT::InputPort<sensor_msgs::msg::PointCloud2::SharedPtr>("left_point_cloud", "左侧点云数据"),
        BT::InputPort<sensor_msgs::msg::PointCloud2::SharedPtr>("right_point_cloud", "右侧点云数据"),
        BT::InputPort<sensor_msgs::msg::Image::SharedPtr>("left_color_image", "左侧彩色图像"),
        BT::InputPort<sensor_msgs::msg::Image::SharedPtr>("right_color_image", "右侧彩色图像"),
        BT::InputPort<std::string>("save_directory", "保存目录路径", "/home/xuhongwei/AUBO_i10/point_cloud_data"),
    };
}

std::string SavePointCloud::generateTimestampFolder(const std::string &base_dir)
{
    // 获取当前时间
    auto now = std::chrono::system_clock::now();
    auto time_t_now = std::chrono::system_clock::to_time_t(now);
    struct tm *tm_now = std::localtime(&time_t_now);

    // 格式化为 YYYYMMDD_HHMMSS
    std::ostringstream oss;
    oss << base_dir << "/"
        << std::setfill('0')
        << std::setw(4) << (tm_now->tm_year + 1900)
        << std::setw(2) << (tm_now->tm_mon + 1)
        << std::setw(2) << tm_now->tm_mday
        << "_"
        << std::setw(2) << tm_now->tm_hour
        << std::setw(2) << tm_now->tm_min
        << std::setw(2) << tm_now->tm_sec;

    return oss.str();
}

bool SavePointCloud::createDirectory(const std::string &path)
{
    try
    {
        std::filesystem::create_directories(path);
        return true;
    }
    catch (const std::exception &e)
    {
        return false;
    }
}

bool SavePointCloud::savePointCloudToPCD(
    const sensor_msgs::msg::PointCloud2::SharedPtr &cloud_msg,
    const std::string &filename)
{
    if (!cloud_msg)
    {
        return false;
    }

    // 转换 ROS2 PointCloud2 为 PCL PointCloud
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr pcl_cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
    pcl::fromROSMsg(*cloud_msg, *pcl_cloud);

    // 保存为 PCD 文件（ASCII格式，兼容性更好）
    if (pcl::io::savePCDFileASCII(filename, *pcl_cloud) == -1)
    {
        return false;
    }

    return true;
}

bool SavePointCloud::saveColorImageToPNG(
    const sensor_msgs::msg::Image::SharedPtr &image_msg,
    const std::string &filename)
{
    if (!image_msg)
    {
        return false;
    }

    try
    {
        // 转换 ROS2 Image 为 OpenCV Mat
        cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(image_msg, sensor_msgs::image_encodings::BGR8);
        
        // 保存为 PNG 文件
        if (!cv::imwrite(filename, cv_ptr->image))
        {
            return false;
        }
        
        return true;
    }
    catch (const cv_bridge::Exception &e)
    {
        return false;
    }
}

bool SavePointCloud::visualizeAndConfirm(
    const sensor_msgs::msg::PointCloud2::SharedPtr &left_cloud_msg,
    const sensor_msgs::msg::PointCloud2::SharedPtr &right_cloud_msg,
    const rclcpp::Node::SharedPtr &node)
{
    // 转换为 PCL 点云
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr left_cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr right_cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
    
    pcl::fromROSMsg(*left_cloud_msg, *left_cloud);
    pcl::fromROSMsg(*right_cloud_msg, *right_cloud);

    RCLCPP_INFO(node->get_logger(), "==============================================");
    RCLCPP_INFO(node->get_logger(), "显示点云预览（合并显示）");
    RCLCPP_INFO(node->get_logger(), "左侧点云: %zu 个点", left_cloud->size());
    RCLCPP_INFO(node->get_logger(), "右侧点云: %zu 个点", right_cloud->size());
    RCLCPP_INFO(node->get_logger(), "==============================================");

    // 合并左右点云用于显示
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr merged_cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
    *merged_cloud = *left_cloud + *right_cloud;

    RCLCPP_INFO(node->get_logger(), "合并后点云: %zu 个点", merged_cloud->size());

    // ========== 保存临时文件用于显示 ==========
    std::string temp_pcd = "/tmp/temp_merged_pointcloud.pcd";
    RCLCPP_INFO(node->get_logger(), "保存临时文件用于可视化...");
    
    if (pcl::io::savePCDFileBinary(temp_pcd, *merged_cloud) == -1)
    {
        RCLCPP_ERROR(node->get_logger(), "保存临时PCD文件失败");
        return false;
    }

    // ========== 调用Python脚本显示点云（阻塞等待用户关闭窗口）==========
    std::string python_script = "/home/xuhongwei/AUBO_i10/src/chery_paint/chery_paint_ros2/scripts/view_and_verify_pcd.py";
    std::string command = "python3 " + python_script + " " + temp_pcd;
    
    RCLCPP_INFO(node->get_logger(), "打开点云可视化窗口...");
    int result = system(command.c_str());
    
    // 删除临时文件
    std::filesystem::remove(temp_pcd);
    
    // 根据Python脚本的退出码判断用户选择
    // 退出码0表示保存，其他值表示取消
    if (result == 0)
    {
        RCLCPP_INFO(node->get_logger(), "✓ 用户确认保存");
        return true;
    }
    else
    {
        RCLCPP_WARN(node->get_logger(), "✗ 用户取消保存");
        return false;
    }
}

BT::NodeStatus SavePointCloud::tick()
{
    // 从黑板获取ROS节点
    auto node_input = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    if (!node_input)
    {
        throw BT::RuntimeError("SavePointCloud: 黑板中缺少 node");
    }
    auto node = node_input;

    // 获取保存目录
    std::string base_dir;
    if (!getInput("save_directory", base_dir))
    {
        base_dir = "/home/xuhongwei/AUBO_i10/point_cloud_data";
    }

    // 获取左侧点云
    auto left_cloud_opt = getInput<sensor_msgs::msg::PointCloud2::SharedPtr>("left_point_cloud");
    if (!left_cloud_opt)
    {
        RCLCPP_ERROR(node->get_logger(), 
                    "[%s] 未找到左侧点云数据", 
                    this->name().c_str());
        return BT::NodeStatus::FAILURE;
    }
    auto left_cloud = left_cloud_opt.value();

    // 获取右侧点云
    auto right_cloud_opt = getInput<sensor_msgs::msg::PointCloud2::SharedPtr>("right_point_cloud");
    if (!right_cloud_opt)
    {
        RCLCPP_ERROR(node->get_logger(), 
                    "[%s] 未找到右侧点云数据", 
                    this->name().c_str());
        return BT::NodeStatus::FAILURE;
    }
    auto right_cloud = right_cloud_opt.value();

    // 获取左侧彩色图像
    auto left_image_opt = getInput<sensor_msgs::msg::Image::SharedPtr>("left_color_image");
    if (!left_image_opt)
    {
        RCLCPP_ERROR(node->get_logger(), 
                    "[%s] 未找到左侧彩色图像数据", 
                    this->name().c_str());
        return BT::NodeStatus::FAILURE;
    }
    auto left_image = left_image_opt.value();

    // 获取右侧彩色图像
    auto right_image_opt = getInput<sensor_msgs::msg::Image::SharedPtr>("right_color_image");
    if (!right_image_opt)
    {
        RCLCPP_ERROR(node->get_logger(), 
                    "[%s] 未找到右侧彩色图像数据", 
                    this->name().c_str());
        return BT::NodeStatus::FAILURE;
    }
    auto right_image = right_image_opt.value();

    // ========== 显示点云并等待用户确认 ==========
    RCLCPP_INFO(node->get_logger(), 
               "[%s] 显示点云预览...", 
               this->name().c_str());
    
    bool user_confirmed = visualizeAndConfirm(left_cloud, right_cloud, node);
    
    if (!user_confirmed)
    {
        RCLCPP_WARN(node->get_logger(), 
                   "[%s] 用户取消保存，行为失败", 
                   this->name().c_str());
        return BT::NodeStatus::FAILURE;
    }

    // ========== 用户确认后，开始保存 ==========

    // 生成时间戳文件夹
    std::string timestamp_folder = generateTimestampFolder(base_dir);
    
    RCLCPP_INFO(node->get_logger(), 
               "[%s] 创建保存目录: %s", 
               this->name().c_str(),
               timestamp_folder.c_str());

    // 创建目录
    if (!createDirectory(timestamp_folder))
    {
        RCLCPP_ERROR(node->get_logger(), 
                    "[%s] 创建目录失败: %s", 
                    this->name().c_str(),
                    timestamp_folder.c_str());
        return BT::NodeStatus::FAILURE;
    }

    // 保存左侧点云
    std::string left_pcd_filename = timestamp_folder + "/left_point_cloud.pcd";
    RCLCPP_INFO(node->get_logger(), 
               "[%s] 保存左侧点云: %s", 
               this->name().c_str(),
               left_pcd_filename.c_str());
    
    if (!savePointCloudToPCD(left_cloud, left_pcd_filename))
    {
        RCLCPP_ERROR(node->get_logger(), 
                    "[%s] 保存左侧点云失败", 
                    this->name().c_str());
        return BT::NodeStatus::FAILURE;
    }

    // 保存右侧点云
    std::string right_pcd_filename = timestamp_folder + "/right_point_cloud.pcd";
    RCLCPP_INFO(node->get_logger(), 
               "[%s] 保存右侧点云: %s", 
               this->name().c_str(),
               right_pcd_filename.c_str());
    
    if (!savePointCloudToPCD(right_cloud, right_pcd_filename))
    {
        RCLCPP_ERROR(node->get_logger(), 
                    "[%s] 保存右侧点云失败", 
                    this->name().c_str());
        return BT::NodeStatus::FAILURE;
    }

    // 保存左侧彩色图像
    std::string left_image_filename = timestamp_folder + "/left_image.png";
    RCLCPP_INFO(node->get_logger(), 
               "[%s] 保存左侧彩色图像: %s", 
               this->name().c_str(),
               left_image_filename.c_str());
    
    if (!saveColorImageToPNG(left_image, left_image_filename))
    {
        RCLCPP_ERROR(node->get_logger(), 
                    "[%s] 保存左侧彩色图像失败", 
                    this->name().c_str());
        return BT::NodeStatus::FAILURE;
    }

    // 保存右侧彩色图像
    std::string right_image_filename = timestamp_folder + "/right_image.png";
    RCLCPP_INFO(node->get_logger(), 
               "[%s] 保存右侧彩色图像: %s", 
               this->name().c_str(),
               right_image_filename.c_str());
    
    if (!saveColorImageToPNG(right_image, right_image_filename))
    {
        RCLCPP_ERROR(node->get_logger(), 
                    "[%s] 保存右侧彩色图像失败", 
                    this->name().c_str());
        return BT::NodeStatus::FAILURE;
    }

    // 统计信息
    int left_points = left_cloud->width * left_cloud->height;
    int right_points = right_cloud->width * right_cloud->height;
    double left_size_mb = left_cloud->data.size() / (1024.0 * 1024.0);
    double right_size_mb = right_cloud->data.size() / (1024.0 * 1024.0);

    RCLCPP_INFO(node->get_logger(), 
               "[%s] ✓ 点云和彩色图像保存成功！", 
               this->name().c_str());
    RCLCPP_INFO(node->get_logger(), 
               "  左侧点云: %d 个点 (%.2f MB) | 彩色图像: %dx%d", 
               left_points, left_size_mb, left_image->width, left_image->height);
    RCLCPP_INFO(node->get_logger(), 
               "  右侧点云: %d 个点 (%.2f MB) | 彩色图像: %dx%d", 
               right_points, right_size_mb, right_image->width, right_image->height);
    RCLCPP_INFO(node->get_logger(), 
               "  目录: %s", 
               timestamp_folder.c_str());

    return BT::NodeStatus::SUCCESS;
}
